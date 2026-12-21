// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Simulation-only scene asset validation and reset-pose orchestration integration tests.

use std::{
    io::{BufRead, BufReader, Write},
    os::unix::net::UnixListener,
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, AtomicUsize, Ordering},
        mpsc,
    },
    time::Duration,
};

use http::StatusCode;
use onboard_hardware_sdk::{hal_rt::GimbalRunState, transport::SeqPacketStream};
use onboard_robot_control_sdk::{
    ControlErrorCode, ControlRequest, ControlResponse, GimbalCommandKind, MotionMode, MotionPhase,
    SkillChannelValue, TerminationReason, read_frame, write_frame,
};
use serde_json::{Value, json};
use tempfile::TempDir;

use onboard_robot_app::{
    ingress::snapshot::build_sse_snapshot_json,
    safety::{authority::MotionDomain, estop::DirectEStopClient},
    simulation::{SceneGateway, ScenePostAction, world::is_valid_asset_filename},
    tasks::{
        ExitKind,
        sim_test::{StartedEpisodeMotion, start_simulation_test},
    },
};

use crate::harness::{
    TestCtxOptions, build_demo_skill_catalog, build_test_ctx, make_base_platform_info,
    make_base_snapshot, post_http_req, raw_http_request, spawn_test_http_server,
};

#[test]
fn sim_world_asset_filename_validation_rejects_traversal_and_bad_names() {
    let valid = format!("{}.bin", "a0".repeat(32));
    assert!(is_valid_asset_filename(&valid));
    assert!(!is_valid_asset_filename("../etc/passwd"));
    assert!(!is_valid_asset_filename("short.bin"));
    assert!(!is_valid_asset_filename(&format!(
        "{}.bin",
        "A0".repeat(32)
    )));
    assert!(!is_valid_asset_filename(&format!(
        "{}.json",
        "a0".repeat(32)
    )));
}

#[tokio::test]
async fn simulation_reset_pose_auto_deenergizes_body_and_gimbal_and_snapshot_uses_snake_case() {
    let dir = TempDir::new().expect("tmp");
    let core_sock = dir.path().join("control.sock");
    let sim_world_sock = dir.path().join("sim-world.sock");
    let core_listener = UnixListener::bind(&core_sock).expect("bind core sock");
    let world_listener = UnixListener::bind(&sim_world_sock).expect("bind sim-world sock");

    let body_cancelled = Arc::new(AtomicBool::new(false));
    let gimbal_stopped_flag = Arc::new(AtomicBool::new(false));
    let bc_srv = Arc::clone(&body_cancelled);
    let gs_srv = Arc::clone(&gimbal_stopped_flag);

    let core_thread = std::thread::spawn(move || {
        for _ in 0..4 {
            let Ok((mut stream, _)) = core_listener.accept() else {
                break;
            };
            let bc = Arc::clone(&bc_srv);
            let gs = Arc::clone(&gs_srv);
            std::thread::spawn(move || {
                for _ in 0..24 {
                    let Ok(req) = read_frame::<ControlRequest, _>(&mut stream) else {
                        break;
                    };
                    let req = match req {
                        ControlRequest::Fenced { request, .. } => *request,
                        other => other,
                    };
                    let resp = match req {
                        ControlRequest::GetPlatformInfo => {
                            ControlResponse::PlatformInfo(Box::new(make_base_platform_info(42, 0)))
                        }
                        ControlRequest::GetSnapshot => {
                            let body_off = bc.load(Ordering::Acquire);
                            let gimbal_off = gs.load(Ordering::Acquire);
                            let mut snap = make_base_snapshot(
                                42,
                                7,
                                if body_off {
                                    MotionMode::Standby
                                } else {
                                    MotionMode::Policy
                                },
                                if body_off {
                                    MotionPhase::Idle
                                } else {
                                    MotionPhase::HoldSettled
                                },
                            );
                            snap.slot = 100;
                            snap.termination_reason = if body_off {
                                TerminationReason::Released
                            } else {
                                TerminationReason::None
                            };
                            snap.active_policy_id = (!body_off).then(|| "bipedal_walk".into());
                            snap.joint_valid_mask = 1;
                            snap.joint_torque_on_mask = if body_off { 0 } else { 1 };
                            snap.gimbal_generation = 3;
                            snap.gimbal_run_state = if gimbal_off {
                                GimbalRunState::Stopped
                            } else {
                                GimbalRunState::Running
                            };
                            snap.gimbal_stop_confirmed = gimbal_off;
                            ControlResponse::Snapshot(Box::new(snap))
                        }
                        ControlRequest::Release { .. } => {
                            bc.store(true, Ordering::Release);
                            ControlResponse::Accepted { generation: 8 }
                        }
                        ControlRequest::GimbalControl(spec)
                            if spec.cmd == GimbalCommandKind::Stop =>
                        {
                            gs.store(true, Ordering::Release);
                            ControlResponse::GimbalAccepted {
                                gimbal_generation: 4,
                            }
                        }
                        other => panic!("unexpected core request: {other:?}"),
                    };
                    if write_frame(&mut stream, &resp).is_err() {
                        break;
                    }
                }
            });
        }
    });

    let bc_world = Arc::clone(&body_cancelled);
    let gs_world = Arc::clone(&gimbal_stopped_flag);
    let world_thread = std::thread::spawn(move || {
        for _ in 0..8 {
            let Ok((mut stream, _)) = world_listener.accept() else {
                break;
            };
            let mut line = String::new();
            let mut reader = BufReader::new(stream.try_clone().expect("clone"));
            if reader.read_line(&mut line).unwrap_or(0) == 0 {
                break;
            }
            let req: Value = serde_json::from_str(line.trim()).expect("parse sim-world req");
            let resp = match req.get("op").and_then(Value::as_str) {
                Some("get_poses") => {
                    json!({ "ok": true, "world_epoch": 1, "frame_seq": 1, "payload": { "body_poses": [] } })
                }
                Some("reset_pose") => {
                    assert!(
                        bc_world.load(Ordering::Acquire) && gs_world.load(Ordering::Acquire),
                        "reset_pose must only be invoked after body AND gimbal are de-energized"
                    );
                    json!({
                        "ok": true,
                        "world_epoch": 2,
                        "frame_seq": 2,
                        "payload": { "skill_id": req["skill_id"], "root_z_m": 0.0012 }
                    })
                }
                other => panic!("unexpected sim-world op: {other:?}"),
            };
            let mut out = serde_json::to_string(&resp).unwrap();
            out.push('\n');
            stream
                .write_all(out.as_bytes())
                .expect("write sim-world resp");
        }
    });

    let (app_hal, _peer) = SeqPacketStream::pair().expect("pair");
    let mut opts = TestCtxOptions::minimal(DirectEStopClient::from_stream(app_hal).expect("estop"));
    opts.instance_id = "test-sim-reset";
    opts.control_socket = Some(core_sock);
    opts.scene = SceneGateway::from_socket(sim_world_sock);
    let ctx = build_test_ctx(&dir, opts);

    // Verify snapshot emits canonical snake_case enum values (hold_settled, not holdsettled).
    let _ = ctx.sampler.refresh();
    let snap_before = build_sse_snapshot_json(&ctx);
    assert_eq!(snap_before["motion_phase"], "hold_settled");
    assert_eq!(snap_before["active_skill"]["state"], "hold_settled");

    let addr = spawn_test_http_server(Arc::clone(&ctx)).await;
    let payload = r#"{"preset_id":"prone_to_quadrupedal"}"#;
    let req = post_http_req(
        addr,
        "/api/simulation/reset-pose",
        &format!("Origin: http://{addr}\r\nContent-Type: application/json\r\n"),
        payload,
    );
    let raw = raw_http_request(addr, &req).await;
    assert!(raw.starts_with("HTTP/1.1 200 OK"), "reset-pose resp={raw}");
    assert!(
        raw.contains(r#""ok":true"#) && raw.contains(r#""skill_id":"prone_to_quadrupedal""#),
        "unexpected reset-pose body={raw}"
    );
    assert!(body_cancelled.load(Ordering::Acquire));
    assert!(gimbal_stopped_flag.load(Ordering::Acquire));

    let _ = ctx.sampler.refresh();
    let snap_after = build_sse_snapshot_json(&ctx);
    assert_eq!(snap_after["termination_reason"], "released");

    drop(core_thread);
    drop(world_thread);
}

#[tokio::test]
async fn r1_x10_skill_start_switches_sim_world_actuation_mode_before_start_policy() {
    let dir = TempDir::new().expect("tmp");
    let core_sock = dir.path().join("control.sock");
    let sim_world_sock = dir.path().join("sim-world.sock");
    let core_listener = UnixListener::bind(&core_sock).expect("bind core sock");
    let world_listener = UnixListener::bind(&sim_world_sock).expect("bind sim-world sock");

    // Single idempotent set_skill_mode runs after Core accepts StartPolicy.
    let mode_set = Arc::new(AtomicBool::new(false));
    let ms_world = Arc::clone(&mode_set);
    let world_thread = std::thread::spawn(move || {
        while !ms_world.load(Ordering::Acquire) {
            let Ok((mut stream, _)) = world_listener.accept() else {
                break;
            };
            let mut line = String::new();
            let mut reader = BufReader::new(stream.try_clone().expect("clone"));
            if reader.read_line(&mut line).unwrap_or(0) == 0 {
                continue;
            }
            let req: Value = serde_json::from_str(line.trim()).expect("parse world req");
            let resp = match req["op"].as_str() {
                Some("get_scene") => json!({
                    "ok": true,
                    "world_epoch": 1,
                    "frame_seq": 1,
                    "payload": { "world_mode": "interactive_sandbox" }
                }),
                Some("set_skill_mode") => {
                    assert_eq!(req["skill_id"], "quadrupedal_walk");
                    ms_world.store(true, Ordering::Release);
                    json!({ "ok": true, "world_epoch": 1, "frame_seq": 1, "payload": { "skill_id": "quadrupedal_walk" } })
                }
                other => panic!("unexpected sim-world op: {other:?}"),
            };
            let mut out = serde_json::to_string(&resp).unwrap();
            out.push('\n');
            stream.write_all(out.as_bytes()).expect("write world resp");
        }
    });

    let core_thread = std::thread::spawn(move || {
        let mut started = false;
        while !started {
            let Ok((mut stream, _)) = core_listener.accept() else {
                break;
            };
            loop {
                let Ok(req) = read_frame::<ControlRequest, _>(&mut stream) else {
                    break;
                };
                let req = match req {
                    ControlRequest::Fenced { request, .. } => *request,
                    other => other,
                };
                let resp = match req {
                    ControlRequest::GetPlatformInfo => {
                        ControlResponse::PlatformInfo(Box::new(make_base_platform_info(9, 0)))
                    }
                    ControlRequest::GetSnapshot => ControlResponse::Snapshot(Box::new(
                        make_base_snapshot(9, 1, MotionMode::Standby, MotionPhase::Idle),
                    )),
                    ControlRequest::StartPolicy { spec, .. } => {
                        assert_eq!(spec.policy_id, "quadrupedal_walk");
                        started = true;
                        ControlResponse::Accepted { generation: 2 }
                    }
                    other => panic!("unexpected core request: {other:?}"),
                };
                write_frame(&mut stream, &resp).expect("write core resp");
                if started {
                    break;
                }
            }
        }
    });

    let (app_hal, _peer) = SeqPacketStream::pair().expect("pair");
    let mut opts = TestCtxOptions::minimal(DirectEStopClient::from_stream(app_hal).expect("estop"));
    opts.control_socket = Some(core_sock);
    opts.skill_catalog = Some(build_demo_skill_catalog());
    opts.scene = SceneGateway::from_socket(sim_world_sock);
    let ctx = build_test_ctx(&dir, opts);
    let addr = spawn_test_http_server(ctx).await;

    let req = post_http_req(
        addr,
        "/api/skills/start",
        &format!("Origin: http://{addr}\r\nContent-Type: application/json\r\n"),
        r#"{"skill_id":"quadrupedal_walk"}"#,
    );
    let resp = raw_http_request(addr, &req).await;
    assert!(
        resp.starts_with("HTTP/1.1 200 OK") && resp.contains(r#""skill_id":"quadrupedal_walk""#),
        "expected 200 skill start, got: {resp}"
    );
    world_thread.join().expect("world join");
    core_thread.join().expect("core join");
}

#[test]
fn multi_robot_write_through_updates_pose_cache_fences_stale_refresh_and_propagates_errors() {
    let dir = TempDir::new().expect("tmp");
    let sim_world_sock = dir.path().join("sim-world-multi.sock");
    let listener = UnixListener::bind(&sim_world_sock).expect("bind sim-world sock");

    let (stale_entered_tx, stale_entered_rx) = mpsc::channel::<()>();
    let (stale_release_tx, stale_release_rx) = mpsc::channel::<()>();
    let stale_release_rx = Arc::new(Mutex::new(stale_release_rx));
    let get_poses_calls = Arc::new(AtomicUsize::new(0));
    let set_multi_calls = Arc::new(AtomicUsize::new(0));
    let forwarded_inputs: Arc<Mutex<Vec<Value>>> = Arc::new(Mutex::new(Vec::new()));
    let stop_srv = Arc::new(AtomicBool::new(false));

    let gp_srv = Arc::clone(&get_poses_calls);
    let sm_srv = Arc::clone(&set_multi_calls);
    let fi_srv = Arc::clone(&forwarded_inputs);
    let stop_flag = Arc::clone(&stop_srv);
    listener.set_nonblocking(true).expect("nonblocking");

    let srv = std::thread::spawn(move || {
        let mut workers = Vec::new();
        while !stop_flag.load(Ordering::Acquire) {
            let stream = match listener.accept() {
                Ok((s, _)) => s,
                Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                    std::thread::sleep(Duration::from_millis(5));
                    continue;
                }
                Err(_) => break,
            };
            let _ = stream.set_nonblocking(false);
            let gp = Arc::clone(&gp_srv);
            let sm = Arc::clone(&sm_srv);
            let fi = Arc::clone(&fi_srv);
            let entered_tx = stale_entered_tx.clone();
            let release_rx = Arc::clone(&stale_release_rx);
            workers.push(std::thread::spawn(move || {
                let mut stream = stream;
                let mut line = String::new();
                let mut reader = BufReader::new(stream.try_clone().expect("clone"));
                if reader.read_line(&mut line).unwrap_or(0) == 0 {
                    return;
                }
                let req: Value = serde_json::from_str(line.trim()).expect("parse world req");
                let resp = match req["op"].as_str() {
                    Some("get_poses") => {
                        let call_no = gp.fetch_add(1, Ordering::AcqRel) + 1;
                        if call_no == 2 {
                            let _ = entered_tx.send(());
                            let _ = release_rx
                                .lock()
                                .expect("rx lock")
                                .recv_timeout(Duration::from_secs(5));
                        }
                        json!({
                            "ok": true,
                            "world_epoch": 1,
                            "frame_seq": call_no,
                            "payload": {
                                "body_poses": [1.0, 2.0],
                                "multi_robot_enabled": false,
                            }
                        })
                    }
                    Some("set_multi_robot") => {
                        let call_no = sm.fetch_add(1, Ordering::AcqRel) + 1;
                        let enabled = req["enabled"].as_bool().unwrap_or(false);
                        match call_no {
                            1 => {
                                assert!(enabled);
                                json!({
                                    "ok": true,
                                    "world_epoch": 7,
                                    "frame_seq": 99,
                                    "payload": {
                                        "enabled": true,
                                        "fleet": { "enabled": true, "count": 4 }
                                    }
                                })
                            }
                            2 => {
                                assert!(!enabled);
                                json!({
                                    "ok": true,
                                    "world_epoch": 7,
                                    "frame_seq": 100,
                                    "payload": {
                                        "enabled": false,
                                        "fleet": null
                                    }
                                })
                            }
                            _ => json!({
                                "ok": false,
                                "code": "MultiRobotSpawnFailed"
                            }),
                        }
                    }
                    Some("set_skill_input") => {
                        fi.lock().expect("fi lock").push(req["channels"].clone());
                        json!({ "ok": true, "world_epoch": 7, "frame_seq": 99 })
                    }
                    other => panic!("unexpected op: {other:?}"),
                };
                let mut out = serde_json::to_string(&resp).unwrap();
                out.push('\n');
                let _ = stream.write_all(out.as_bytes());
            }));
        }
        for w in workers {
            let _ = w.join();
        }
    });

    let gw = Arc::new(SceneGateway::from_socket(sim_world_sock));

    // 1. Seed pose cache with initial single-robot frame.
    gw.refresh_poses();
    let initial = gw.attach_cached_poses(json!({}));
    assert_eq!(initial["multi_robot_enabled"], json!(false));
    assert_eq!(initial["body_poses"], json!([1.0, 2.0]));
    assert!(initial.get("fleet").is_none());

    // 2. Start a stale background refresh_poses() that pauses inside get_poses(enabled=false).
    let gw_stale = Arc::clone(&gw);
    let stale_refresh = std::thread::spawn(move || gw_stale.refresh_poses());
    stale_entered_rx
        .recv_timeout(Duration::from_secs(3))
        .expect("stale get_poses entered");

    // 3. Enable multi-robot: must write through immediately before HTTP 200 returns.
    let (status, body) = gw
        .dispatch_post_action(ScenePostAction::WorldMultiRobot, json!({ "enabled": true }))
        .expect("dispatch multi-robot enable");
    assert_eq!(status, StatusCode::OK);
    assert_eq!(body["ok"], json!(true));

    let after_enable = gw.attach_cached_poses(json!({}));
    assert_eq!(after_enable["world_epoch"], json!(7));
    assert_eq!(after_enable["frame_seq"], json!(99));
    assert_eq!(after_enable["multi_robot_enabled"], json!(true));
    assert_eq!(
        after_enable["fleet"],
        json!({ "enabled": true, "count": 4 })
    );
    assert_eq!(after_enable["body_poses"], json!([1.0, 2.0]));

    // 4. Release the in-flight stale refresh_poses() and verify it cannot clobber the write-through.
    stale_release_tx.send(()).expect("release stale");
    stale_refresh.join().expect("join stale refresh");
    let after_stale = gw.attach_cached_poses(json!({}));
    assert_eq!(after_stale["multi_robot_enabled"], json!(true));
    assert_eq!(after_stale["fleet"], json!({ "enabled": true, "count": 4 }));

    // 5. multi_robot_active must already be true so skill inputs forward to the fleet.
    gw.set_skill_input(&[SkillChannelValue {
        channel_id: "vx".into(),
        value_ticks: 120,
    }]);
    assert_eq!(
        *forwarded_inputs.lock().expect("fi"),
        vec![json!({ "vx": 120 })]
    );

    // 6. Disabling clears cached fleet and sets multi_robot_enabled=false immediately.
    let (status, _) = gw
        .dispatch_post_action(
            ScenePostAction::WorldMultiRobot,
            json!({ "enabled": false }),
        )
        .expect("dispatch multi-robot disable");
    assert_eq!(status, StatusCode::OK);
    let after_disable = gw.attach_cached_poses(json!({}));
    assert_eq!(after_disable["multi_robot_enabled"], json!(false));
    assert!(after_disable.get("fleet").is_none());

    // 7. Failure from sim-hald propagates error string alongside 503 status.
    let (err_status, err_body) = gw
        .dispatch_post_action(ScenePostAction::WorldMultiRobot, json!({ "enabled": true }))
        .expect("dispatch multi-robot failure");
    assert_eq!(err_status, StatusCode::SERVICE_UNAVAILABLE);
    assert_eq!(err_body["ok"], json!(false));
    assert_eq!(err_body["error"], json!("MultiRobotSpawnFailed"));

    stop_srv.store(true, Ordering::Release);
    srv.join().expect("join mock server");
}

#[test]
fn sim_test_never_fabricates_active_skill_or_generation_and_untargeted_exit_stops_cleanly() {
    let dir = TempDir::new().expect("tmp");
    let core_sock = dir.path().join("control-sim-test.sock");
    let sim_world_sock = dir.path().join("sim-world-sim-test.sock");
    let core_listener = UnixListener::bind(&core_sock).expect("bind core sock");
    let world_listener = UnixListener::bind(&sim_world_sock).expect("bind sim-world sock");
    core_listener.set_nonblocking(true).expect("nb core");
    world_listener.set_nonblocking(true).expect("nb world");

    type RecordedExit = (&'static str, Option<u64>);
    let stop_srv = Arc::new(AtomicBool::new(false));
    let recorded_exits: Arc<Mutex<Vec<RecordedExit>>> = Arc::new(Mutex::new(Vec::new()));
    let sim_test_active_events: Arc<Mutex<Vec<bool>>> = Arc::new(Mutex::new(Vec::new()));

    let stop_core = Arc::clone(&stop_srv);
    let exits_srv = Arc::clone(&recorded_exits);
    let core_thread = std::thread::spawn(move || {
        let mut workers = Vec::new();
        while !stop_core.load(Ordering::Acquire) {
            let stream = match core_listener.accept() {
                Ok((s, _)) => s,
                Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                    std::thread::sleep(Duration::from_millis(5));
                    continue;
                }
                Err(_) => break,
            };
            let _ = stream.set_nonblocking(false);
            let _ = stream.set_read_timeout(Some(Duration::from_millis(200)));
            let exits = Arc::clone(&exits_srv);
            let stop_w = Arc::clone(&stop_core);
            workers.push(std::thread::spawn(move || {
                let mut stream = stream;
                while !stop_w.load(Ordering::Acquire) {
                    let req = match read_frame::<ControlRequest, _>(&mut stream) {
                        Ok(ControlRequest::Fenced { request, .. }) => *request,
                        Ok(r) => r,
                        Err(_) => break,
                    };
                    let resp = match req {
                        ControlRequest::GetPlatformInfo => {
                            ControlResponse::PlatformInfo(Box::new(make_base_platform_info(77, 0)))
                        }
                        ControlRequest::GetSnapshot => {
                            let mut snap =
                                make_base_snapshot(77, 11, MotionMode::Policy, MotionPhase::Active);
                            snap.active_policy_id = Some("bipedal_walk".into());
                            ControlResponse::Snapshot(Box::new(snap))
                        }
                        ControlRequest::Stop {
                            expected_generation,
                        } => {
                            exits
                                .lock()
                                .expect("exits lock")
                                .push(("stop", expected_generation));
                            ControlResponse::Accepted { generation: 11 }
                        }
                        ControlRequest::Release {
                            expected_generation,
                        } => {
                            exits
                                .lock()
                                .expect("exits lock")
                                .push(("release", expected_generation));
                            ControlResponse::Accepted { generation: 12 }
                        }
                        ControlRequest::UpdatePolicyInput { .. } => {
                            ControlResponse::Accepted { generation: 11 }
                        }
                        other => panic!("unexpected core request: {other:?}"),
                    };
                    if write_frame(&mut stream, &resp).is_err() {
                        break;
                    }
                }
            }));
        }
        for w in workers {
            let _ = w.join();
        }
    });

    let stop_world = Arc::clone(&stop_srv);
    let active_events_srv = Arc::clone(&sim_test_active_events);
    let world_thread = std::thread::spawn(move || {
        while !stop_world.load(Ordering::Acquire) {
            let mut stream = match world_listener.accept() {
                Ok((s, _)) => s,
                Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                    std::thread::sleep(Duration::from_millis(5));
                    continue;
                }
                Err(_) => break,
            };
            let _ = stream.set_nonblocking(false);
            let mut line = String::new();
            let mut reader = BufReader::new(stream.try_clone().expect("clone"));
            if reader.read_line(&mut line).unwrap_or(0) == 0 {
                continue;
            }
            let req: Value = serde_json::from_str(line.trim()).expect("parse world req");
            let resp = match req["op"].as_str() {
                Some("get_scene") => json!({
                    "ok": true,
                    "world_epoch": 1,
                    "frame_seq": 1,
                    "payload": {
                        "robot_mass_kg": 4.2,
                        "continuous_capabilities": [],
                        "simulation_tests": {
                            "quadrupedal_walk": {
                                "episode": {
                                    "observe_settled_s": 0.5,
                                    "observe_timeout_s": 0.5,
                                    "protect_timeout_s": 1.0,
                                    "auto_reset": true
                                },
                                "scenarios": [{
                                    "kind": "standing_disturbance",
                                    "weight": 1.0,
                                    "delay_s": [60.0, 60.0],
                                    "duration_s": [0.05, 0.05],
                                    "impulse_weight_ratio": [0.2, 0.2],
                                    "retry_delay_s": [0.1, 0.1]
                                }]
                            }
                        }
                    }
                }),
                Some("set_sim_test_active") => {
                    if let Some(flag) = req["active"].as_bool() {
                        active_events_srv.lock().expect("events lock").push(flag);
                    }
                    json!({ "ok": true, "world_epoch": 1, "frame_seq": 2 })
                }
                Some("get_poses") => json!({
                    "ok": true,
                    "world_epoch": 1,
                    "frame_seq": 2,
                    "payload": { "body_poses": [], "multi_robot_enabled": false }
                }),
                other => panic!("unexpected sim-world op: {other:?}"),
            };
            let mut out = serde_json::to_string(&resp).unwrap();
            out.push('\n');
            let _ = stream.write_all(out.as_bytes());
        }
    });

    let (app_hal, _peer) = SeqPacketStream::pair().expect("pair");
    let mut opts = TestCtxOptions::minimal(DirectEStopClient::from_stream(app_hal).expect("estop"));
    opts.control_socket = Some(core_sock);
    opts.skill_catalog = Some(build_demo_skill_catalog());
    opts.scene = SceneGateway::from_socket(sim_world_sock);
    let ctx = build_test_ctx(&dir, opts);
    let _ = ctx.sampler.refresh();

    let permit = ctx
        .claim_operator_permit(MotionDomain::Body)
        .expect("operator permit");
    let start_sim = || {
        let init = StartedEpisodeMotion {
            boot_id: 77,
            generation: 11,
            reflex_trigger_seq: 0,
        };
        let ep = ctx.tasks.sim_test_cancel_epoch();
        start_simulation_test(
            &ctx.tasks,
            "quadrupedal_walk".into(),
            permit.clone(),
            init,
            ep,
        )
    };

    assert!(start_sim(), "simulation_test must start");

    // 1. attach_cached_poses + attach_sim_test_status MUST preserve Core's real active_skill and NEVER fabricate one.
    let with_core_skill = ctx
        .tasks
        .attach_sim_test_status(ctx.scene.attach_cached_poses(json!({
            "active_skill": {
                "skill_id": "bipedal_walk",
                "state": "active",
                "generation": 11,
                "termination_reason": "none"
            }
        })));
    assert_eq!(
        with_core_skill["active_skill"]["skill_id"],
        json!("bipedal_walk")
    );
    assert_eq!(with_core_skill["active_skill"]["generation"], json!(11));
    assert_eq!(with_core_skill["sim_test"]["active"], json!(true));
    assert_eq!(
        with_core_skill["sim_test"]["skill_id"],
        json!("quadrupedal_walk")
    );
    assert!(
        with_core_skill["sim_test"].get("generation").is_none(),
        "sim_test JSON must not publish a fake generation field"
    );
    assert!(
        with_core_skill["sim_test"]
            .get("core_active_skill")
            .is_none(),
        "sim_test JSON must not nest core_active_skill"
    );

    let with_null_skill = ctx.tasks.attach_sim_test_status(
        ctx.scene
            .attach_cached_poses(json!({ "active_skill": null })),
    );
    assert!(
        with_null_skill["active_skill"].is_null(),
        "attach_cached_poses must NEVER synthesize active_skill when Core is idle"
    );
    assert_eq!(with_null_skill["sim_test"]["active"], json!(true));

    let sse = build_sse_snapshot_json(&ctx);
    assert_eq!(sse["active_skill"]["skill_id"], json!("bipedal_walk"));
    assert_eq!(sse["active_skill"]["generation"], json!(11));
    assert_eq!(sse["sim_test"]["skill_id"], json!("quadrupedal_walk"));
    assert!(sse["sim_test"].get("generation").is_none());

    // 2. Targeted exit with mismatched generation still strictly rejects with StaleGeneration.
    let stale_resp = ctx
        .tasks
        .execute_skill_exit_targeted(ExitKind::Stop, Some(999))
        .expect("stale exit call");
    assert!(matches!(
        stale_resp,
        ControlResponse::Rejected {
            code: ControlErrorCode::StaleGeneration,
            current_generation: 11,
            ..
        }
    ));

    // 3. Re-arm sim_test and verify untargeted Stop (Some(0)) & Release (None) stop cleanly.
    assert!(start_sim());
    let stop_resp = ctx
        .tasks
        .execute_skill_exit_targeted(ExitKind::Stop, Some(0))
        .expect("untargeted stop");
    assert_eq!(stop_resp, ControlResponse::Accepted { generation: 11 });
    assert!(
        ctx.tasks
            .attach_sim_test_status(ctx.scene.attach_cached_poses(json!({})))
            .get("sim_test")
            .is_none(),
        "sim_test must be cleared after untargeted exit"
    );

    assert!(start_sim());
    let release_resp = ctx
        .tasks
        .execute_skill_exit_targeted(ExitKind::Release, None)
        .expect("untargeted release");
    assert_eq!(release_resp, ControlResponse::Accepted { generation: 12 });
    assert!(
        ctx.tasks
            .attach_sim_test_status(ctx.scene.attach_cached_poses(json!({})))
            .get("sim_test")
            .is_none()
    );
    assert_eq!(
        *recorded_exits.lock().expect("exits"),
        vec![("stop", None), ("release", None)]
    );
    let wait_notify = std::time::Instant::now();
    while wait_notify.elapsed() < Duration::from_millis(300)
        && !sim_test_active_events
            .lock()
            .expect("events")
            .contains(&false)
    {
        std::thread::sleep(Duration::from_millis(5));
    }
    assert!(
        sim_test_active_events
            .lock()
            .expect("events")
            .contains(&false),
        "cancel must notify sim-world set_sim_test_active(false)"
    );

    stop_srv.store(true, Ordering::Release);
    core_thread.join().expect("join core");
    world_thread.join().expect("join world");
}
