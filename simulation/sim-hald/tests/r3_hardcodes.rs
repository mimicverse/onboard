// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Round 3 hardcode elimination regression tests for pure-Rust `sim-hald`
//! (`R3-09`, `R3-21`, `R3-24`, `R3-30`, `R3-32`).

#![forbid(unsafe_code)]

use std::{
    collections::BTreeSet,
    env, fs, process,
    sync::{Arc, Mutex, mpsc},
};

use onboard_hardware_sdk::{
    hal_rt::{
        GimbalCmdKind, GimbalCmdOutcome, GimbalFrame, HAL_CAP_GIMBAL, HAL_RT_PROTOCOL_VERSION,
        HelloReq, MAX_BODY_JOINTS, MAX_GIMBAL_AXES, OutputHeader, PeerRole, VALID_BODY_JOINT_MASK,
    },
    release::ActiveRelease,
};
use onboard_sim_engine::{EngineTickSnapshot, FleetStatus, WorldReadyMetadata};
use onboard_sim_hald::{
    hal_rt_plant::validate_ready_metadata,
    hal_rt_server::{SimHalConfig, SimHalCore},
    sim_world::{
        DRAG_FORCE_SCALE_N, MAX_PERTURB_FORCE_N, SimWorldRequest, WorldControlChannel, WorldMode,
        WorldState, default_tick_snapshot, dispatch_world_request,
    },
    worker_loop::{EventWake, commit_reset_into_world},
};

fn test_release() -> ActiveRelease {
    ActiveRelease {
        revision: 1,
        platform_digest: [0x11; 32],
        catalog_digest: [0x22; 32],
        approval_digest: [0x33; 32],
        catalog_generation: 1,
    }
}

fn pitch_only_ready_meta(root_body_id: usize) -> WorldReadyMetadata {
    WorldReadyMetadata {
        world_mode: "canonical".into(),
        effective_world_sha256: "a".repeat(64),
        mjb_sha256: "b".repeat(64),
        layout_sha256: "c".repeat(64),
        robot_root_body_id: root_body_id,
        canonical_poses: vec!["home".into()],
        period_ns: 20_000_000,
        body_joint_names: vec!["j0".into(), "j1".into()],
        head_axis_count: 1,
        head_axis_roles: vec!["pitch".into()],
        gimbal_present_mask: 0b010,
        robot_mass_kg: 3.5,
        simulation_tests: serde_json::json!({}),
        continuous_capabilities: serde_json::json!([]),
        body_limits_rad: vec![(-1.0, 1.0), (-1.0, 1.0)],
        gimbal_limits_rad: vec![(-0.5, 0.5)],
        gimbal_home_rad: vec![0.1],
    }
}

fn pitch_only_snapshot(
    sampled_ns: u64,
    imu_sample_start_ns: Option<u64>,
    gimbal_valid_mask: u8,
) -> EngineTickSnapshot {
    EngineTickSnapshot {
        step: 2,
        sampled_ns,
        imu_sample_start_ns,
        world_epoch: 1,
        state_revision: 2,
        time_s: 0.04,
        body_valid_mask: VALID_BODY_JOINT_MASK,
        gimbal_q: [0.0, 0.1, 0.0],
        gimbal_valid_mask,
        body_poses: vec![
            1.0, 0.0, 0.2, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.65, 1.0, 0.0, 0.0, 0.0,
        ],
        supply_voltage_mv: 12_000,
        body_torque_mask: 0,
        gimbal_stopped: true,
        fleet_status: FleetStatus::Disabled,
        ..default_tick_snapshot()
    }
}

#[test]
fn r3_21_sparse_pitch_only_gimbal_ready_mask_and_target_validation() {
    let ready = pitch_only_ready_meta(2);
    let info = validate_ready_metadata(&ready).expect("validate sparse pitch-only ready");
    assert_eq!(info.head_axis_count, 1);
    assert_eq!(info.gimbal_present_mask, 0b010);
    assert_eq!(info.robot_root_body_id, 2);
    assert_eq!(
        info.gimbal_limits_rad,
        Some([(0.0, 0.0), (-0.5, 0.5), (0.0, 0.0)])
    );
    assert_eq!(info.gimbal_home_rad, [0.0, 0.1, 0.0]);

    let mut bad_mask = pitch_only_ready_meta(1);
    bad_mask.gimbal_present_mask = 0b110;
    assert!(validate_ready_metadata(&bad_mask).is_err());

    let mut bad_limits = pitch_only_ready_meta(1);
    bad_limits.gimbal_limits_rad = vec![(0.5, 0.5)];
    assert!(validate_ready_metadata(&bad_limits).is_err());

    let mut hal = SimHalCore::new(77, SimHalConfig::from_verified_release(test_release()));
    hal.hydrate_from_ready(&ready).expect("hydrate");
    assert_eq!(hal.config.gimbal_expected_mask(), 0b010);
    assert_ne!(hal.config.capabilities() & HAL_CAP_GIMBAL, 0);

    let hello = hal.handle_hello(&HelloReq {
        protocol_version: HAL_RT_PROTOCOL_VERSION,
        role: PeerRole::ControlCore,
        client_boot_id: 9,
        requested_capabilities: hal.config.capabilities(),
        platform_digest: hal.config.active_release.platform_digest,
        approval_digest: hal.config.active_release.approval_digest,
        catalog_generation: hal.config.active_release.catalog_generation,
    });
    let conn_epoch = hello.outcome.session().expect("accepted").connection_epoch;
    let init_snap = pitch_only_snapshot(10_000_000, Some(10_000_000), 0b010);
    hal.apply_engine_snapshot(&init_snap);
    assert_eq!(hal.guard.unconfirmed_mask, 0);
    assert_eq!(hal.gimbal.valid_mask, 0b010);
    assert!((hal.gimbal.position_rad[1] - 0.1).abs() < 1e-6);

    let mut missing_pitch = init_snap.clone();
    missing_pitch.gimbal_valid_mask = 0;
    hal.apply_engine_snapshot(&missing_pitch);
    assert_eq!(hal.guard.unconfirmed_mask, 1u32 << (MAX_BODY_JOINTS + 1));

    hal.apply_engine_snapshot(&init_snap);
    let t0 = 50_000_000u64;
    assert!(hal.admit_gimbal(
        &GimbalFrame {
            header: OutputHeader {
                connection_epoch: conn_epoch,
                generation: 1,
                slot: 1,
                adopt_by_ns: t0 + 20_000_000,
            },
            cmd: GimbalCmdKind::Home,
            target_rad: [0.0; 3],
        },
        t0,
    ));

    // Absent yaw=0.9 / roll=-0.9 must NOT fail validation when present pitch=0.25 is in [-0.5, 0.5]!
    assert!(hal.admit_gimbal(
        &GimbalFrame {
            header: OutputHeader {
                connection_epoch: conn_epoch,
                generation: 1,
                slot: 2,
                adopt_by_ns: t0 + 20_000_000,
            },
            cmd: GimbalCmdKind::Move,
            target_rad: [0.9, 0.25, -0.9],
        },
        t0 + 1_000_000,
    ));
    assert_eq!(hal.gimbal.cmd_outcome, GimbalCmdOutcome::Accepted);
    assert!((hal.gimbal.commanded_rad[1] - 0.25).abs() < 1e-6);
    assert_eq!(hal.gimbal.commanded_rad[0], 0.0);
    assert_eq!(hal.gimbal.commanded_rad[2], 0.0);

    assert!(!hal.admit_gimbal(
        &GimbalFrame {
            header: OutputHeader {
                connection_epoch: conn_epoch,
                generation: 1,
                slot: 3,
                adopt_by_ns: t0 + 20_000_000,
            },
            cmd: GimbalCmdKind::Move,
            target_rad: [0.0, 0.8, 0.0],
        },
        t0 + 2_000_000,
    ));
}

#[test]
fn r3_09_and_r3_24_dynamic_robot_root_body_id_in_world_state_and_ready() {
    assert!(validate_ready_metadata(&pitch_only_ready_meta(0)).is_err());

    let tmp_dir = env::temp_dir().join(format!("sim-hald-r3-root-{}", process::id()));
    let _ = fs::remove_dir_all(&tmp_dir);
    fs::create_dir_all(&tmp_dir).expect("create tempdir");
    fs::write(
        tmp_dir.join("world-scene.json"),
        serde_json::json!({
            "robot_root_body_id": 2,
            "bodies": [
                {"id": 1, "name": "static_table", "is_interactable": false},
                {"id": 2, "name": "robot_pelvis", "is_interactable": true}
            ]
        })
        .to_string(),
    )
    .expect("write world-scene.json");

    let world = Arc::new(WorldState::new(WorldMode::Canonical, Some(tmp_dir.clone())));
    let _ = fs::remove_dir_all(&tmp_dir);
    assert_eq!(world.static_assets().robot_root_body_id, 2);

    let mut snap = pitch_only_snapshot(10_000_000, None, 0b010);
    snap.world_epoch = 2;
    snap.step = 10;
    snap.body_poses = vec![
        1.0, 0.0, 0.15, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.65, 1.0, 0.0, 0.0, 0.0,
    ];
    let summary = commit_reset_into_world(&world, Arc::new(snap));
    assert!((summary.root_z_m - 0.65).abs() < 1e-9);
}

#[test]
fn r3_30_imu_sample_window_honors_engine_timestamp_without_fake_1ms_offset() {
    let mut cfg = SimHalConfig::from_verified_release(test_release());
    cfg.gimbal_present_mask = 0b010;
    let mut hal = SimHalCore::new(88, cfg);

    hal.apply_engine_snapshot(&pitch_only_snapshot(55_000_000, None, 0b010));
    assert_eq!(hal.imu.sample_start_ns, 55_000_000);
    assert_eq!(hal.imu.sample_end_ns, 55_000_000);
    assert!(hal.snapshot_state().validate());

    hal.apply_engine_snapshot(&pitch_only_snapshot(60_000_000, Some(58_000_000), 0b010));
    assert_eq!(hal.imu.sample_start_ns, 58_000_000);
    assert_eq!(hal.imu.sample_end_ns, 60_000_000);
    assert!(hal.snapshot_state().validate());
}

#[test]
fn r3_32_drag_force_scale_constant_and_bounded_override() {
    assert!((DRAG_FORCE_SCALE_N - 120.0).abs() < 1e-9);
    let state = Arc::new(WorldState::new(WorldMode::InteractiveSandbox, None));
    state.with_interaction(|i| {
        i.interactable_body_ids = Some(BTreeSet::from([2]));
    });
    let core = Arc::new(Mutex::new(SimHalCore::new(
        1,
        SimHalConfig::from_verified_release(test_release()),
    )));
    let (tx, _rx) = mpsc::sync_channel(4);
    let ctl = WorldControlChannel::new(core, tx, Arc::new(EventWake::new()));

    let acq = dispatch_world_request(
        &state,
        SimWorldRequest::Interact {
            sequence: 1,
            world_epoch: 1,
            owner_generation: 0,
            owner_token: None,
            action: serde_json::json!({"kind": "acquire_owner"}),
        },
        &ctl,
    );
    let sel = dispatch_world_request(
        &state,
        SimWorldRequest::Interact {
            sequence: 2,
            world_epoch: 1,
            owner_generation: acq.owner_generation.unwrap(),
            owner_token: acq.owner_token.clone(),
            action: serde_json::json!({"kind": "select", "body_id": 2}),
        },
        &ctl,
    );
    assert!(sel.ok);

    let mv = dispatch_world_request(
        &state,
        SimWorldRequest::Interact {
            sequence: 3,
            world_epoch: 1,
            owner_generation: acq.owner_generation.unwrap(),
            owner_token: acq.owner_token,
            action: serde_json::json!({
                "kind": "move_perturb",
                "action_type": "move_h",
                "reldx": 0.1,
                "reldy": 0.0,
                "drag_force_scale_n": 50.0,
            }),
        },
        &ctl,
    );
    assert!(mv.ok);
    let fx = mv.payload.unwrap()["clamped_force_n"][0].as_f64().unwrap();
    assert!((fx - 5.0).abs() < 1e-6);
    assert!(fx <= MAX_PERTURB_FORCE_N);
    let _ = MAX_GIMBAL_AXES;
}
