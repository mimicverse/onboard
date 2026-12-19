// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Wave C2 structural regression tests for pure-Rust `sim-hald`:
//! - `ARCH-HWI-03`: discriminated `HelloOutcome` (`Accepted(HelloSessionBinding)` / `Rejected`).
//! - `ARCH-OBS-05`: single engine-loop reset commit & explicit `reset_world_objects` rejection.
//! - `ARCH-X-07`: `SetSkillMode` optional `armed_reflex_skill_id` / `expected_generation`.
//! - `ARCH-OBS-12`: lock-free `GetScene`/`GetAsset`/`ListPoses`/`GetPoses` reads via immutable `Arc<WorldSnapshot>`.

#![forbid(unsafe_code)]

use std::{
    collections::BTreeSet,
    env, fs, process,
    sync::{Arc, Mutex, mpsc},
    thread,
};

use onboard_hardware_sdk::{
    clock::monotonic_ns,
    hal_rt::{
        HAL_RT_PROTOCOL_VERSION, HelloOutcome, HelloReq, MAX_BODY_JOINTS, MAX_GIMBAL_AXES,
        PeerRole, VALID_BODY_JOINT_MASK, VALID_GIMBAL_AXIS_MASK,
    },
    release::ActiveRelease,
};
use onboard_sim_engine::{ControlAck, EngineTickSnapshot, FleetStatus};
use onboard_sim_hald::{
    hal_rt_server::{SimHalConfig, SimHalCore},
    sim_world::{
        SimWorldRequest, StaticWorldAssets, WorldControlChannel, WorldControlCmd,
        WorldControlReply, WorldControlTask, WorldMode, WorldState, default_tick_snapshot,
        dispatch_world_request,
    },
    worker_loop::{EventWake, commit_reset_into_world},
};

fn sample_cfg() -> SimHalConfig {
    SimHalConfig {
        active_release: ActiveRelease {
            revision: 1,
            platform_digest: [0x11; 32],
            catalog_digest: [0x22; 32],
            approval_digest: [0x33; 32],
            catalog_generation: 5,
        },
        period_ns: 20_000_000,
        body_joint_count: MAX_BODY_JOINTS,
        gimbal_axis_count: MAX_GIMBAL_AXES,
        gimbal_present_mask: VALID_GIMBAL_AXIS_MASK,
        body_limits_rad: Some([(-std::f32::consts::PI, std::f32::consts::PI); MAX_BODY_JOINTS]),
        gimbal_limits_rad: Some([(-std::f32::consts::PI, std::f32::consts::PI); MAX_GIMBAL_AXES]),
        gimbal_home_rad: [0.0; MAX_GIMBAL_AXES],
        allowed_core_uid: None,
        allowed_emergency_uid: None,
        require_clear_boot_inhibit: false,
    }
}

#[test]
fn arch_hwi_03_hello_resp_verify_against_accepted_and_rejected_outcomes() {
    let cfg = sample_cfg();
    let mut hal = SimHalCore::new(777, cfg.clone());
    let req = HelloReq {
        protocol_version: HAL_RT_PROTOCOL_VERSION,
        role: PeerRole::ControlCore,
        client_boot_id: 99,
        requested_capabilities: cfg.capabilities(),
        platform_digest: cfg.active_release.platform_digest,
        approval_digest: cfg.active_release.approval_digest,
        catalog_generation: cfg.active_release.catalog_generation,
    };
    let ok = hal.handle_hello(&req);
    let session = ok.verify_against(&req).expect("accepted hello verifies");
    assert_eq!(session.hal_boot_id, 777);
    assert_eq!(session.connection_epoch, 1);
    assert_eq!(session.catalog_generation, 5);

    let mut bad_ver = req;
    bad_ver.protocol_version = HAL_RT_PROTOCOL_VERSION + 1;
    let rej_ver = hal.handle_hello(&bad_ver);
    assert_eq!(rej_ver.outcome, HelloOutcome::REJECT_VERSION);
    assert!(rej_ver.outcome.session().is_none());
}

#[test]
fn arch_obs_05_single_engine_reset_commit_and_explicit_reset_world_objects_rejection() {
    let mut assets = StaticWorldAssets::empty(None);
    assets.allowed_poses = BTreeSet::from(["stand".to_owned()]);
    let world = Arc::new(WorldState::with_static_assets(
        WorldMode::InteractiveSandbox,
        Arc::new(assets),
    ));
    world.with_interaction(|i| {
        i.owner_token = Some("tok-1".to_owned());
        i.selected_body_id = Some(2);
        i.clamped_force_n = [5.0, 0.0, 0.0];
    });
    let _ = world.publish_snapshot(
        Arc::new(EngineTickSnapshot {
            fleet_status: FleetStatus::Ready,
            fleet_payload: Some(
                serde_json::json!({"enabled": true, "status": "ready", "robot_count": 2}),
            ),
            ..default_tick_snapshot()
        }),
        false,
    );

    let reset_snap = Arc::new(EngineTickSnapshot {
        step: 0,
        sampled_ns: 5_000,
        world_epoch: 2,
        state_revision: 4,
        body_valid_mask: VALID_BODY_JOINT_MASK,
        gimbal_valid_mask: VALID_GIMBAL_AXIS_MASK,
        body_poses: vec![0.0, 0.0, 0.45, 1.0, 0.0, 0.0, 0.0],
        diagnostic_contacts: vec![[0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 10.0]],
        supply_voltage_mv: 12_000,
        body_torque_mask: 0,
        gimbal_stopped: true,
        fleet_status: FleetStatus::Ready,
        fleet_payload: Some(
            serde_json::json!({"enabled": true, "status": "ready", "robot_count": 2}),
        ),
        ..default_tick_snapshot()
    });
    let summary = commit_reset_into_world(&world, reset_snap);
    assert_eq!(summary.world_epoch, 2);
    assert!((summary.root_z_m - 0.45).abs() < 1e-9);
    let snap = world.snapshot();
    assert_eq!(snap.world_epoch, 2);
    assert!(snap.active_pushes.is_empty());
    assert_eq!(snap.fleet_payload.as_ref().unwrap()["status"], "ready");
    assert!(!world.perturb_active());
    world.with_interaction(|i| {
        assert!(i.owner_token.is_none());
        assert!(i.selected_body_id.is_none());
        assert_eq!(i.clamped_force_n, [0.0; 3]);
    });

    // Unimplemented `reset_world_objects` MUST fail cleanly without drifting `world_epoch`.
    let core = Arc::new(Mutex::new(SimHalCore::new(1, sample_cfg())));
    let (tx, _rx) = mpsc::sync_channel::<WorldControlTask>(4);
    let ctl = WorldControlChannel::new(core, tx, Arc::new(EventWake::new()));
    let resp = dispatch_world_request(
        &world,
        SimWorldRequest::Interact {
            sequence: 1,
            world_epoch: 2,
            owner_generation: 0,
            owner_token: None,
            action: serde_json::json!({ "kind": "reset_world_objects" }),
        },
        &ctl,
    );
    assert!(!resp.ok);
    assert_eq!(resp.code.as_deref(), Some("UnsupportedOperation"));
    assert!(resp.error.as_deref().is_some_and(|e| !e.is_empty()));
    assert_eq!(world.world_epoch(), 2);
}

#[test]
fn arch_x07_set_skill_mode_forwards_optional_armed_reflex_and_expected_generation() {
    let legacy: SimWorldRequest =
        serde_json::from_str(r#"{"op":"set_skill_mode","skill_id":"stand","slot0_only":false}"#)
            .expect("legacy SetSkillMode JSON");
    assert!(matches!(
        legacy,
        SimWorldRequest::SetSkillMode {
            armed_reflex_skill_id: None,
            expected_generation: None,
            ..
        }
    ));

    let ext: SimWorldRequest = serde_json::from_str(
        r#"{"op":"set_skill_mode","skill_id":"stand","armed_reflex_skill_id":"fall_protection","expected_generation":7}"#,
    )
    .expect("extended SetSkillMode JSON");

    let world = Arc::new(WorldState::new(WorldMode::Canonical, None));
    let core = Arc::new(Mutex::new(SimHalCore::new(1, sample_cfg())));
    let (tx, rx) = mpsc::sync_channel::<WorldControlTask>(4);
    let captured = Arc::new(Mutex::new(None::<(String, Option<String>, Option<u64>)>));
    let cap_clone = Arc::clone(&captured);
    let handle = thread::spawn(move || {
        while let Ok(task) = rx.recv() {
            if let WorldControlCmd::SetSkillMode {
                skill_id,
                armed_reflex_skill_id,
                expected_generation,
                ..
            } = task.cmd
            {
                *cap_clone.lock().unwrap() =
                    Some((skill_id, armed_reflex_skill_id, expected_generation));
                let _ = task.reply_tx.send(Ok(WorldControlReply::Ack));
            }
        }
    });
    let ctl = WorldControlChannel::new(core, tx, Arc::new(EventWake::new()));

    let resp = dispatch_world_request(&world, ext, &ctl);
    assert!(resp.ok);
    assert_eq!(
        resp.payload.as_ref().unwrap()["armed_reflex_skill_id"],
        "fall_protection"
    );
    assert_eq!(
        *captured.lock().unwrap(),
        Some((
            "stand".to_owned(),
            Some("fall_protection".to_owned()),
            Some(7)
        ))
    );

    let bad_armed = dispatch_world_request(
        &world,
        SimWorldRequest::SetSkillMode {
            skill_id: "stand".into(),
            slot0_only: false,
            sim_test_active: None,
            armed_reflex_skill_id: Some("   ".into()),
            expected_generation: None,
        },
        &ctl,
    );
    assert!(!bad_armed.ok);
    assert_eq!(bad_armed.code.as_deref(), Some("InvalidArmedReflexSkillId"));

    let bad_gen = dispatch_world_request(
        &world,
        SimWorldRequest::SetSkillMode {
            skill_id: "stand".into(),
            slot0_only: false,
            sim_test_active: None,
            armed_reflex_skill_id: None,
            expected_generation: Some(0),
        },
        &ctl,
    );
    assert!(!bad_gen.ok);
    assert_eq!(bad_gen.code.as_deref(), Some("InvalidExpectedGeneration"));

    drop(ctl);
    handle.join().expect("join");
}

#[test]
fn arch_obs_12_in_process_control_ack_and_lock_free_reads() {
    let ack = ControlAck {
        world_epoch: 4,
        active_mode: Some("stand".into()),
        armed_reflex_skill_id: Some("fall_protection".into()),
        ..Default::default()
    };
    assert_eq!(ack.world_epoch, 4);
    assert_eq!(
        ack.armed_reflex_skill_id.as_deref(),
        Some("fall_protection")
    );

    let tmp_dir = env::temp_dir().join(format!(
        "sim-hald-wave-c2-lockfree-{}-{}",
        process::id(),
        monotonic_ns()
    ));
    let assets_dir = tmp_dir.join("assets");
    fs::create_dir_all(&assets_dir).expect("mkdir assets");
    let asset_hex = "a".repeat(64);
    let asset_rel = format!("assets/{asset_hex}.bin");
    fs::write(tmp_dir.join(&asset_rel), b"meshbytes").expect("write asset");
    fs::write(
        tmp_dir.join("world-scene.json"),
        serde_json::json!({ "scene_name": "lockfree_arena", "bodies": [] }).to_string(),
    )
    .expect("write scene");

    let mut static_assets = StaticWorldAssets::empty(Some(tmp_dir.clone()));
    static_assets.allowed_poses = BTreeSet::from(["stand".to_owned()]);
    static_assets.robot_mass_kg = 12.5;
    let world = Arc::new(WorldState::with_static_assets(
        WorldMode::Canonical,
        Arc::new(static_assets),
    ));
    // Prove GetScene does 0 disk reads after boot by deleting world-scene.json immediately!
    let _ = fs::remove_file(tmp_dir.join("world-scene.json"));
    let core = Arc::new(Mutex::new(SimHalCore::new(1, sample_cfg())));
    let (tx, _rx) = mpsc::sync_channel::<WorldControlTask>(4);
    let ctl = WorldControlChannel::new(core, tx, Arc::new(EventWake::new()));

    // Even while `interaction` mutex is held, GetScene / GetAsset / ListPoses / GetPoses complete lock-free!
    world.with_interaction(|_| {
        let scene_resp = dispatch_world_request(&world, SimWorldRequest::GetScene, &ctl);
        assert!(scene_resp.ok);
        assert_eq!(
            scene_resp.payload.as_ref().unwrap()["scene_name"],
            "lockfree_arena"
        );
        assert_eq!(scene_resp.payload.as_ref().unwrap()["robot_mass_kg"], 12.5);

        let asset_resp = dispatch_world_request(
            &world,
            SimWorldRequest::GetAsset {
                asset: asset_rel.clone(),
            },
            &ctl,
        );
        assert!(asset_resp.ok);
        assert_eq!(asset_resp.payload.as_ref().unwrap()["bytes_len"], 9);

        let poses_resp = dispatch_world_request(&world, SimWorldRequest::ListPoses, &ctl);
        assert!(poses_resp.ok);
        assert_eq!(
            poses_resp.payload.as_ref().unwrap()["allowed_poses"],
            serde_json::json!(["stand"])
        );

        let live_poses = dispatch_world_request(&world, SimWorldRequest::GetPoses, &ctl);
        assert!(live_poses.ok);
    });
    let _ = fs::remove_dir_all(&tmp_dir);
}
