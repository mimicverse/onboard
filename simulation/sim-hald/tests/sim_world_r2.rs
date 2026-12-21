// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! `sim-world.sock` RPC, zero-thread-churn non-HOL-blocking server, sandbox interaction, and SSOT timeout tests.

#![forbid(unsafe_code)]

use std::{
    collections::BTreeSet,
    io::{BufRead, BufReader, Write},
    os::unix::net::UnixStream,
    sync::{
        Arc, Barrier, Mutex,
        atomic::{AtomicBool, Ordering},
        mpsc,
    },
    thread,
    time::Duration,
};

use onboard_hardware_sdk::{
    clock::monotonic_ns,
    hal_rt::{MAX_BODY_JOINTS, VALID_BODY_JOINT_MASK, VALID_GIMBAL_AXIS_MASK},
    release::ActiveRelease,
};
use onboard_sim_engine::{EngineTickSnapshot, FleetStatus};
use onboard_sim_hald::{
    CHANNEL_CONTROL_TIMEOUT, CHANNEL_MULTI_ROBOT_TIMEOUT, CHANNEL_OUTER_MARGIN,
    ENGINE_CONTROL_TIMEOUT, ENGINE_MULTI_ROBOT_TIMEOUT, MIN_CONTROL_PERIOD_NS,
    hal_rt_server::{HeldActuation, SimHalConfig, SimHalCore},
    sim_world::{
        self, MAX_PERTURB_TORQUE_NM, SimWorldRequest, StaticWorldAssets, WorldControlChannel,
        WorldControlCmd, WorldControlReply, WorldControlTask, WorldMode, WorldState,
        default_tick_snapshot, dispatch_world_request, spawn_world_socket_server,
    },
    worker_loop::{EventWake, commit_reset_into_world},
};

fn test_cfg() -> SimHalConfig {
    SimHalConfig::from_verified_release(ActiveRelease {
        revision: 1,
        platform_digest: [0x11; 32],
        catalog_digest: [0x22; 32],
        approval_digest: [0x33; 32],
        catalog_generation: 1,
    })
}

fn interact_req(
    sequence: u64,
    world_epoch: u64,
    owner_generation: u64,
    owner_token: Option<String>,
    action: serde_json::Value,
) -> SimWorldRequest {
    SimWorldRequest::Interact {
        sequence,
        world_epoch,
        owner_generation,
        owner_token,
        action,
    }
}

#[test]
fn r2_14_channel_timeout_budgets_exceed_inner_engine_budgets() {
    assert_eq!(MIN_CONTROL_PERIOD_NS, 1_000_000);
    assert!(CHANNEL_CONTROL_TIMEOUT >= ENGINE_CONTROL_TIMEOUT + CHANNEL_OUTER_MARGIN);
    assert!(CHANNEL_MULTI_ROBOT_TIMEOUT >= ENGINE_MULTI_ROBOT_TIMEOUT + CHANNEL_OUTER_MARGIN);
}

#[test]
fn r2_13_sim_world_rejects_unsupported_rotate_mode_cleanly() {
    let state = Arc::new(WorldState::new(WorldMode::InteractiveSandbox, None));
    state.sync_world_epoch(3);
    state.with_interaction(|i| {
        i.interactable_body_ids = Some(BTreeSet::from([1]));
    });
    let core = Arc::new(Mutex::new(SimHalCore::new(1, test_cfg())));
    let (tx, _rx) = mpsc::sync_channel(4);
    let ctl = WorldControlChannel::new(core, tx, Arc::new(EventWake::new()));

    let acq = dispatch_world_request(
        &state,
        interact_req(
            1,
            3,
            0,
            None,
            serde_json::json!({ "kind": "acquire_owner" }),
        ),
        &ctl,
    );
    assert!(acq.ok);
    let resp = dispatch_world_request(
        &state,
        interact_req(
            2,
            3,
            acq.owner_generation.unwrap(),
            acq.owner_token,
            serde_json::json!({ "kind": "select", "body_id": 1, "mode": "rotate" }),
        ),
        &ctl,
    );
    assert!(!resp.ok);
    assert_eq!(resp.code.as_deref(), Some("UnsupportedInteractionMode"));
}

#[test]
fn world_dispatch_canonical_sandbox_reset_pose_set_skill_mode_and_non_hol_server() {
    let mut static_assets = StaticWorldAssets::empty(None);
    static_assets.allowed_poses =
        BTreeSet::from(["demo_pose_a".to_owned(), "demo_pose_b".to_owned()]);
    let world = Arc::new(WorldState::with_static_assets(
        WorldMode::Canonical,
        Arc::new(static_assets),
    ));

    let core = Arc::new(Mutex::new(SimHalCore::new(9, test_cfg())));
    let worker_wake = Arc::new(EventWake::new());
    let (cmd_tx, cmd_rx) = mpsc::sync_channel::<WorldControlTask>(8);
    let world_for_reset = Arc::clone(&world);
    let mode_log = Arc::new(Mutex::new(Vec::<String>::new()));
    let mode_cb = Arc::clone(&mode_log);
    let mr_started = Arc::new(Barrier::new(2));
    let mr_release = Arc::new(Barrier::new(2));
    let mr_started_bg = Arc::clone(&mr_started);
    let mr_release_bg = Arc::clone(&mr_release);

    let worker_thread = thread::spawn(move || {
        while let Ok(task) = cmd_rx.recv() {
            match task.cmd {
                WorldControlCmd::ResetPose {
                    expected_world_epoch,
                    ..
                } => {
                    assert_eq!(world_for_reset.world_epoch(), expected_world_epoch);
                    let snap = EngineTickSnapshot {
                        step: 9,
                        sampled_ns: 1000,
                        world_epoch: expected_world_epoch + 1,
                        state_revision: 1,
                        time_s: 0.02,
                        body_valid_mask: VALID_BODY_JOINT_MASK,
                        gimbal_valid_mask: VALID_GIMBAL_AXIS_MASK,
                        body_poses: vec![0.0, 0.0, 0.42, 1.0, 0.0, 0.0, 0.0],
                        supply_voltage_mv: 12_000,
                        fleet_status: FleetStatus::Disabled,
                        ..default_tick_snapshot()
                    };
                    let summary = commit_reset_into_world(&world_for_reset, Arc::new(snap));
                    let _ = task
                        .reply_tx
                        .send(Ok(WorldControlReply::ResetPose(summary)));
                }
                WorldControlCmd::SetSkillMode { skill_id, .. } => {
                    mode_cb.lock().unwrap().push(skill_id);
                    let _ = task.reply_tx.send(Ok(WorldControlReply::Ack));
                }
                WorldControlCmd::ClearSkillMode { .. } => {
                    mode_cb.lock().unwrap().push("<cleared>".to_owned());
                    let snap = EngineTickSnapshot {
                        fleet_status: FleetStatus::Ready,
                        fleet_payload: Some(serde_json::json!({
                            "enabled": true,
                            "status": "ready",
                            "mode": "idle",
                            "active_skill": null,
                        })),
                        skill_eval: None,
                        ..default_tick_snapshot()
                    };
                    let _ = world_for_reset.publish_snapshot(Arc::new(snap), false);
                    let _ = task.reply_tx.send(Ok(WorldControlReply::Ack));
                }
                WorldControlCmd::SetSkillInput { .. }
                | WorldControlCmd::ApplyDisturbance { .. }
                | WorldControlCmd::SetSimTestActive { .. } => {
                    let _ = task.reply_tx.send(Ok(WorldControlReply::Ack));
                }
                WorldControlCmd::SetMultiRobot { .. } => {
                    mr_started_bg.wait();
                    mr_release_bg.wait();
                    let snap =
                        world_for_reset.publish_snapshot(Arc::new(default_tick_snapshot()), false);
                    let _ = task.reply_tx.send(Ok(WorldControlReply::MultiRobot(snap)));
                }
            }
        }
    });
    let ctl = WorldControlChannel::new(Arc::clone(&core), cmd_tx, worker_wake);

    assert_eq!(
        dispatch_world_request(
            &world,
            interact_req(
                1,
                1,
                0,
                None,
                serde_json::json!({ "kind": "acquire_owner" })
            ),
            &ctl,
        )
        .code
        .as_deref(),
        Some("CanonicalModeForbidsInteraction")
    );
    assert!(dispatch_world_request(&world, SimWorldRequest::ListPoses, &ctl).ok);
    assert_eq!(
        dispatch_world_request(
            &world,
            SimWorldRequest::ResetPose {
                skill_id: "unknown".into(),
                slot0_only: false,
            },
            &ctl,
        )
        .code
        .as_deref(),
        Some("UnknownSkillPose")
    );
    core.lock().unwrap().actuation.arm(HeldActuation {
        generation: 1,
        active_mask: 1,
        target_rad: [0.0; MAX_BODY_JOINTS],
        kp_scale: [1.0; MAX_BODY_JOINTS],
        kd_scale: [1.0; MAX_BODY_JOINTS],
    });
    assert_eq!(
        dispatch_world_request(
            &world,
            SimWorldRequest::ResetPose {
                skill_id: "demo_pose_a".into(),
                slot0_only: false,
            },
            &ctl,
        )
        .code
        .as_deref(),
        Some("Busy")
    );
    core.lock().unwrap().actuation.disarm();
    let ok_reset = dispatch_world_request(
        &world,
        SimWorldRequest::ResetPose {
            skill_id: "demo_pose_a".into(),
            slot0_only: false,
        },
        &ctl,
    );
    assert!(ok_reset.ok && ok_reset.world_epoch == Some(2));
    let ok_default_reset = dispatch_world_request(
        &world,
        SimWorldRequest::ResetPose {
            skill_id: String::new(),
            slot0_only: false,
        },
        &ctl,
    );
    assert!(ok_default_reset.ok && ok_default_reset.world_epoch == Some(3));

    let ok_mode = dispatch_world_request(
        &world,
        SimWorldRequest::SetSkillMode {
            skill_id: "bipedal_to_quadrupedal".into(),
            slot0_only: false,
            sim_test_active: None,
            armed_reflex_skill_id: None,
            expected_generation: None,
        },
        &ctl,
    );
    assert!(ok_mode.ok);
    assert_eq!(
        mode_log.lock().unwrap().as_slice(),
        &["bipedal_to_quadrupedal"]
    );

    // Non-HOL-blocking sim-world.sock test: GetPoses runs inline on accept thread while
    // SetMultiRobot blocks on the single dedicated control worker thread (0 threads spawned/RPC!).
    let sock_path = std::env::temp_dir().join(format!(
        "sim-world-nonhol-{}-{}.sock",
        std::process::id(),
        monotonic_ns()
    ));
    let shutdown = Arc::new(AtomicBool::new(false));
    let srv = spawn_world_socket_server(
        &sock_path,
        Arc::clone(&world),
        Arc::clone(&shutdown),
        ctl.clone(),
    )
    .expect("spawn world sock");
    let sock_mr = sock_path.clone();
    let mr_client = thread::spawn(move || {
        let mut s = UnixStream::connect(&sock_mr).expect("connect mr");
        s.write_all(b"{\"op\":\"set_multi_robot\",\"enabled\":true}\n")
            .expect("write mr");
        let mut line = String::new();
        BufReader::new(s).read_line(&mut line).expect("read mr");
        serde_json::from_str::<serde_json::Value>(&line).expect("json mr")
    });
    mr_started.wait();

    let mut fast = UnixStream::connect(&sock_path).expect("connect poses");
    fast.set_read_timeout(Some(Duration::from_millis(500)))
        .expect("timeout");
    fast.write_all(b"{\"op\":\"get_poses\"}\n")
        .expect("write poses");
    let mut poses_line = String::new();
    BufReader::new(fast)
        .read_line(&mut poses_line)
        .expect("GetPoses must not HOL-block behind SetMultiRobot");
    let poses_json: serde_json::Value = serde_json::from_str(&poses_line).expect("json poses");
    assert_eq!(poses_json["ok"], true);

    mr_release.wait();
    assert_eq!(mr_client.join().expect("mr client")["ok"], true);

    // Empty skill_id on SetSkillMode continues failing closed with InvalidSkillId, while explicit
    // `{"op":"clear_skill_mode"}` succeeds over sim-world.sock and reverts active_skill to null.
    let mut bad_mode = UnixStream::connect(&sock_path).expect("connect bad mode");
    bad_mode
        .write_all(b"{\"op\":\"set_skill_mode\",\"skill_id\":\"\"}\n")
        .expect("write empty skill_id");
    let mut bad_line = String::new();
    BufReader::new(bad_mode)
        .read_line(&mut bad_line)
        .expect("read bad mode");
    let bad_json: serde_json::Value = serde_json::from_str(&bad_line).expect("json bad mode");
    assert_eq!(bad_json["ok"], false);
    assert_eq!(bad_json["code"], "InvalidSkillId");

    let mut clear_s = UnixStream::connect(&sock_path).expect("connect clear");
    clear_s
        .write_all(b"{\"op\":\"clear_skill_mode\"}\n")
        .expect("write clear_skill_mode");
    let mut clear_line = String::new();
    BufReader::new(clear_s)
        .read_line(&mut clear_line)
        .expect("read clear_skill_mode");
    let clear_json: serde_json::Value = serde_json::from_str(&clear_line).expect("json clear");
    assert_eq!(clear_json["ok"], true);
    assert!(clear_json["payload"]["skill_id"].is_null());

    let mut clear_s0 = UnixStream::connect(&sock_path).expect("connect clear slot0");
    clear_s0
        .write_all(b"{\"op\":\"clear_skill_mode\",\"slot0_only\":true}\n")
        .expect("write clear_skill_mode slot0");
    let mut clear_s0_line = String::new();
    BufReader::new(clear_s0)
        .read_line(&mut clear_s0_line)
        .expect("read clear_skill_mode slot0");
    let clear_s0_json: serde_json::Value =
        serde_json::from_str(&clear_s0_line).expect("json clear slot0");
    assert_eq!(clear_s0_json["ok"], true);
    assert_eq!(
        mode_log.lock().unwrap().as_slice(),
        &["bipedal_to_quadrupedal", "<cleared>", "<cleared>"]
    );
    let after_clear = dispatch_world_request(&world, SimWorldRequest::GetPoses, &ctl);
    assert!(after_clear.ok);
    assert!(after_clear.payload.as_ref().unwrap()["fleet"]["active_skill"].is_null());
    assert!(
        after_clear
            .payload
            .as_ref()
            .unwrap()
            .get("skill_eval")
            .is_none()
    );

    // P0-4 bounded request size regression: > 64 KiB payload without newline must NOT OOM and
    // must fail cleanly with RequestTooLarge.
    let mut big = UnixStream::connect(&sock_path).expect("connect big");
    big.set_read_timeout(Some(Duration::from_secs(2)))
        .expect("timeout");
    let oversized = vec![b'a'; 70 * 1024];
    let _ = big.write_all(&oversized);
    let _ = big.shutdown(std::net::Shutdown::Write);
    let mut big_line = String::new();
    BufReader::new(big)
        .read_line(&mut big_line)
        .expect("read RequestTooLarge");
    let big_json: serde_json::Value = serde_json::from_str(&big_line).expect("json big");
    assert_eq!(big_json["ok"], false);
    assert_eq!(big_json["code"], "RequestTooLarge");

    shutdown.store(true, Ordering::Release);
    srv.join().expect("world server join");

    // Sandbox clamping check
    let sb = Arc::new(WorldState::new(WorldMode::InteractiveSandbox, None));
    sb.with_interaction(|i| {
        assert!(!i.is_body_interactable(27));
        i.interactable_body_ids = Some(BTreeSet::from([27u32]));
        let (f, t) = i
            .apply_clamped_perturbation([500.0, 0.0, 0.0], [MAX_PERTURB_TORQUE_NM * 2.0, 0.0, 0.0]);
        assert!((f[0] - sim_world::MAX_PERTURB_FORCE_N).abs() < 1e-6);
        assert!((t[0] - MAX_PERTURB_TORQUE_NM).abs() < 1e-6);
        let (nf, nt) =
            i.apply_clamped_perturbation([f64::NAN, 1.0, 0.0], [f64::INFINITY, 0.0, 0.0]);
        assert_eq!((nf, nt), ([0.0; 3], [0.0; 3]));
    });
    let acq = dispatch_world_request(
        &sb,
        interact_req(
            1,
            1,
            0,
            None,
            serde_json::json!({ "kind": "acquire_owner" }),
        ),
        &ctl,
    );
    assert!(acq.ok);
    let sel = dispatch_world_request(
        &sb,
        interact_req(
            2,
            1,
            acq.owner_generation.unwrap(),
            acq.owner_token,
            serde_json::json!({ "kind": "select", "body_id": 27 }),
        ),
        &ctl,
    );
    assert!(sel.ok && sel.body_id == Some(27));
    drop(ctl);
    worker_thread.join().expect("worker_thread join");
}
