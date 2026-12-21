// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Round 4 closure regression tests for `robot-app` (`R4-OB-01`, `R4-X01`, `R4-X05`, `R4-X06`,
//! `R4-X07`, `R4-X14`, `R4-X15`, `R4-X17`, `R4-X18`, `R4-X19`, `R4-OB-16`, `R4-OB-17`, `R4-OB-18`).

use std::{
    fs,
    os::unix::net::UnixListener as StdUnixListener,
    sync::{
        Arc,
        atomic::{AtomicBool, AtomicUsize, Ordering},
    },
    time::{Duration, Instant},
};

use onboard_hardware_sdk::{
    clock::monotonic_ns,
    hal_media::{
        CapturePolicyAck, CapturePolicyOutcome, HAL_MEDIA_PROTOCOL_VERSION, HalMediaChannel,
        HalMediaFrame, MEDIA_CAP_VIDEO_MJPG, MediaHelloOutcome, MediaHelloResp,
        MediaSessionBinding, PURPOSE_WEB_PREVIEW,
    },
    hal_rt::{
        DeviceEpoch, DeviceGuardSnapshot, DeviceState, ESTOP_REASON_OPERATOR, GimbalFeedback,
        GimbalRunState, HAL_RT_PROTOCOL_VERSION, HalRtChannel, HalRtFrame, HelloOutcome, HelloResp,
        HelloSessionBinding, JointFeedback, MAX_BODY_JOINTS, PeerRole,
    },
    transport::SeqPacketListener,
};
use onboard_robot_control_sdk::{
    ControlRequest, ControlResponse, MotionMode, MotionPhase, PlatformInfo, PlatformJointInfo,
    read_frame, write_frame,
};
use serde_json::json;
use tempfile::TempDir;

use onboard_robot_app::{
    bootstrap::AppArgs,
    ingress::snapshot::build_sse_snapshot_json,
    media::MediaStreamPatch,
    motion::{project_body_state, project_gimbal_commands, project_safety_gate},
    ports::RobotTopology,
    recording::{
        ActiveMcapSession, MCAP_SCHEMA_VERSION_V060, RecordingProvenance, TelemetrySampleRecord,
        inspect_and_validate_v060_mcap,
    },
    safety::estop::{DirectEStopClient, MotionGate},
};

use crate::harness::{
    TestCtxOptions, armed_test_estop, build_demo_skill_catalog, build_test_ctx, make_base_snapshot,
    post_http_req, raw_http_request, spawn_test_http_server, test_topology,
};

#[tokio::test]
async fn r4_ob01_unconfigured_hal_socket_fail_closed_and_read_only_mode() {
    // 1. DirectEStopClient::disconnected(None) MUST fail closed unconditionally.
    let uncfg = DirectEStopClient::disconnected(None);
    assert_eq!(uncfg.motion_gate(), MotionGate::EmergencyUnavailable);
    assert!(!uncfg.motion_gate().is_ready());
    assert!(!uncfg.is_latched_locally());

    // 2. CLI safety validation rejects --control-socket without --hal-socket unless --read-only.
    let bad_args =
        AppArgs::parse_from_iter(["--control-socket", "/tmp/control.sock"]).expect("parse");
    assert!(bad_args.validate_safety_config().is_err());

    let ro_args =
        AppArgs::parse_from_iter(["--control-socket", "/tmp/control.sock", "--read-only"])
            .expect("parse ro");
    assert!(ro_args.validate_safety_config().is_ok());

    // 3. HTTP --read-only blocks motion writes (403 read_only_mode) while keeping GET/estop/stop reachable.
    let dir = TempDir::new().expect("tmp");
    let (estop_client, _peer) = armed_test_estop();
    let mut opts = TestCtxOptions::minimal(estop_client);
    opts.read_only = true;
    opts.skill_catalog = Some(build_demo_skill_catalog());
    let ctx = build_test_ctx(&dir, opts);
    let addr = spawn_test_http_server(ctx).await;

    for (path, body) in [
        (
            "/api/control/manual/jog",
            r#"{"joint":"joint_0","target_rad":0.1}"#,
        ),
        ("/api/skills/start", r#"{"skill_id":"quadrupedal_walk"}"#),
        ("/api/estop/clear", r#"{"expected_estop_epoch":1}"#),
        (
            "/api/control/gimbal",
            r#"{"cmd":"move","yaw_deg":1.0,"pitch_deg":0.0,"roll_deg":0.0}"#,
        ),
    ] {
        let resp = raw_http_request(
            addr,
            &post_http_req(addr, path, "Content-Type: application/json\r\n", body),
        )
        .await;
        assert!(
            resp.starts_with("HTTP/1.1 403") && resp.contains("read_only_mode"),
            "{path} must return 403 read_only_mode, got: {resp}"
        );
    }

    // E-Stop trip MUST remain reachable in --read-only mode!
    let estop_resp = raw_http_request(
        addr,
        &post_http_req(
            addr,
            "/api/estop/trip",
            "Content-Type: application/json\r\n",
            "{}",
        ),
    )
    .await;
    assert!(
        (estop_resp.starts_with("HTTP/1.1 200") || estop_resp.starts_with("HTTP/1.1 202"))
            && estop_resp.contains(r#""requested":true"#),
        "estop trip must stay reachable in --read-only mode, got: {estop_resp}"
    );
}

#[tokio::test]
async fn r4_x01_x06_persistent_estop_liveness_probe_reconnect_retry_and_core_defense() {
    let dir = TempDir::new().expect("tmp");
    let hal_sock = dir.path().join("hal-rt.sock");
    let core_sock = dir.path().join("control.sock");
    let hal_listener = SeqPacketListener::bind(&hal_sock, 0o600).expect("bind hal");
    let core_listener = StdUnixListener::bind(&core_sock).expect("bind core");

    let core_saw_estop = Arc::new(AtomicBool::new(false));
    let core_flag = Arc::clone(&core_saw_estop);
    let core_srv = std::thread::spawn(move || {
        if let Ok((mut s, _)) = core_listener.accept()
            && let Ok(ControlRequest::EmergencyStop { trip_id, .. }) = read_frame(&mut s)
        {
            assert!(trip_id > 0);
            core_flag.store(true, Ordering::Release);
            let _ = write_frame(&mut s, &ControlResponse::Accepted { generation: 1 });
        }
    });

    let hal_sock_srv = hal_sock.clone();
    let server_phase = Arc::new(AtomicUsize::new(0));
    let phase_srv = Arc::clone(&server_phase);
    let hal_srv = std::thread::spawn(move || {
        // Session 1: accept handshake, wait briefly, then crash HAL (drop both socket & listener)!
        let s1 = hal_listener.accept().expect("accept 1");
        let mut ch1 = HalRtChannel::new(s1);
        let HalRtFrame::HelloReq(req1) = ch1.recv_frame().expect("hello1") else {
            panic!("expected HelloReq");
        };
        assert_eq!(req1.role, PeerRole::EmergencyOnly);
        ch1.send_frame(&HalRtFrame::HelloResp(HelloResp {
            protocol_version: HAL_RT_PROTOCOL_VERSION,
            role: PeerRole::EmergencyOnly,
            client_boot_id: req1.client_boot_id,
            outcome: HelloOutcome::Accepted(HelloSessionBinding {
                hal_boot_id: 901,
                connection_epoch: 1,
                capabilities: req1.requested_capabilities,
                platform_digest: [0; 32],
                approval_digest: [0; 32],
                catalog_generation: 0,
            }),
        }))
        .expect("hello resp 1");
        phase_srv.store(1, Ordering::Release);
        std::thread::sleep(Duration::from_millis(25));
        drop(ch1);
        drop(hal_listener);
        let _ = fs::remove_file(&hal_sock_srv);

        // Simulate HAL down for 200 ms so liveness probe catches disconnect and trip queues offline!
        std::thread::sleep(Duration::from_millis(200));

        // Session 2: HAL restarts (re-binds socket), receives retried EmergencyTrip, emits Phase 1 & 2!
        let hal_listener2 = SeqPacketListener::bind(&hal_sock_srv, 0o600).expect("rebind hal");
        let s2 = hal_listener2.accept().expect("accept 2");
        let mut ch2 = HalRtChannel::new(s2);
        let HalRtFrame::HelloReq(req2) = ch2.recv_frame().expect("hello2") else {
            panic!("expected HelloReq 2");
        };
        ch2.send_frame(&HalRtFrame::HelloResp(HelloResp {
            protocol_version: HAL_RT_PROTOCOL_VERSION,
            role: PeerRole::EmergencyOnly,
            client_boot_id: req2.client_boot_id,
            outcome: HelloOutcome::Accepted(HelloSessionBinding {
                hal_boot_id: 901,
                connection_epoch: 2,
                capabilities: req2.requested_capabilities,
                platform_digest: [0; 32],
                approval_digest: [0; 32],
                catalog_generation: 0,
            }),
        }))
        .expect("hello resp 2");
        let HalRtFrame::EmergencyTrip(trip) = ch2.recv_frame().expect("retried trip") else {
            panic!("expected retried EmergencyTrip");
        };
        // Phase 1: receipt with unconfirmed_mask != 0
        let mut p1 = DeviceState {
            epoch: DeviceEpoch {
                hal_boot_id: 901,
                connection_epoch: 2,
            },
            slot: 1,
            body: JointFeedback::ZERO,
            imu: Default::default(),
            gimbal: GimbalFeedback {
                run_state: GimbalRunState::Running,
                stop_confirmed: false,
                ..Default::default()
            },
            safety: DeviceGuardSnapshot {
                estop_epoch: 2,
                estop_latched: true,
                output_inhibited: true,
                boot_inhibited: false,
                last_estop_trip_id: trip.trip_id,
                unconfirmed_mask: 0b11,
                ..Default::default()
            },
            output: Default::default(),
        };
        ch2.send_frame(&HalRtFrame::DeviceState(p1))
            .expect("phase1");
        // Phase 2: physical stop confirmed
        p1.safety.unconfirmed_mask = 0;
        p1.gimbal.run_state = GimbalRunState::Stopped;
        p1.gimbal.stop_confirmed = true;
        ch2.send_frame(&HalRtFrame::DeviceState(p1))
            .expect("phase2");
        phase_srv.store(2, Ordering::Release);
        std::thread::sleep(Duration::from_millis(80));
    });

    let estop = DirectEStopClient::connect_preestablished(&hal_sock, None).expect("connect hal");
    assert_eq!(estop.motion_gate(), MotionGate::Ready);

    // Wait for idle 50 ms liveness probe to detect server close proactively!
    let probe_deadline = Instant::now() + Duration::from_millis(250);
    while estop.motion_gate() == MotionGate::Ready && Instant::now() < probe_deadline {
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
    assert_eq!(
        estop.motion_gate(),
        MotionGate::EmergencyUnavailable,
        "idle liveness probe must raise EmergencyUnavailable on dead HAL socket"
    );

    let mut opts = TestCtxOptions::minimal(estop);
    opts.control_socket = Some(core_sock);
    let ctx = build_test_ctx(&dir, opts);
    let addr = spawn_test_http_server(Arc::clone(&ctx)).await;

    // Trigger HTTP /api/estop/trip while HAL is offline -> honestly returns 503 requested_unconfirmed
    // AND spawns defense-in-depth Core E-Stop while persistent worker keeps retrying HAL!
    let resp = raw_http_request(
        addr,
        &post_http_req(
            addr,
            "/api/estop/trip",
            "Content-Type: application/json\r\n",
            "{}",
        ),
    )
    .await;
    assert!(
        resp.starts_with("HTTP/1.1 503") && resp.contains(r#""requested":true"#),
        "offline trip must honestly return 503 requested_unconfirmed, got: {resp}"
    );

    // Wait for persistent retry worker to reconnect and receive Phase 2 confirmation!
    let confirm_deadline = Instant::now() + Duration::from_secs(2);
    while ctx.estop.has_unconfirmed_trip() && Instant::now() < confirm_deadline {
        tokio::time::sleep(Duration::from_millis(15)).await;
    }
    assert!(
        !ctx.estop.has_unconfirmed_trip() && ctx.estop.is_latched_locally(),
        "persistent-intent E-Stop worker must retry across reconnect until hardware confirms"
    );
    hal_srv.join().expect("hal srv");
    core_srv.join().expect("core srv");
    assert!(
        core_saw_estop.load(Ordering::Acquire),
        "HTTP /api/estop/trip must also send defense-in-depth ControlRequest::EmergencyStop to Core"
    );
}

#[tokio::test]
async fn r4_x07_single_flight_clear_rejects_concurrent_and_intervening_trip() {
    let (estop, _peer) = armed_test_estop();
    let guard1 = estop.begin_clear().expect("first clear guard");
    assert!(
        estop.begin_clear().is_err(),
        "concurrent Clear must be rejected while single-flight ClearGuard is active"
    );

    // Intervening E-Stop trip while Clear is in-flight MUST prevent complete_cleared from unlatching!
    let _ = estop.trip_and_wait(ESTOP_REASON_OPERATOR).await;
    assert!(guard1.complete_cleared().is_err());
    assert!(
        estop.is_latched_locally(),
        "latched_locally MUST remain true after intervening E-Stop"
    );

    let (estop2, _peer2) = armed_test_estop();
    let guard2 = estop2.begin_clear().expect("clear guard 2");
    assert!(guard2.complete_cleared().is_ok());
    assert!(!estop2.is_latched_locally());
}

#[tokio::test]
async fn r4_x05_x14_core_topology_binding_start_intent_platform_digest_and_fail_fast_limits() {
    let dir = TempDir::new().expect("tmp");
    let topo_path = dir.path().join("topology.json");
    let limits_path = dir.path().join("limits.json");
    fs::write(
        &topo_path,
        serde_json::to_string(&json!({
            "control_hz": 50,
            "joints": [
                { "assembly_index": 0, "name": "hip_l", "domain": "body" },
                { "assembly_index": 1, "name": "knee_l", "domain": "body" },
                { "assembly_index": 2, "name": "head_yaw", "domain": "gimbal", "role": "yaw" }
            ]
        }))
        .unwrap(),
    )
    .unwrap();
    fs::write(
        &limits_path,
        serde_json::to_string(&json!({
            "body_joints": [
                { "joint": "hip_l", "min_rad": -0.5, "max_rad": 0.5 },
                { "joint": "knee_l", "min_rad": -0.4, "max_rad": 0.4 }
            ],
            "gimbal": {
                "yaw_deg": [-35.0, 35.0]
            }
        }))
        .unwrap(),
    )
    .unwrap();
    let topo = RobotTopology::load(Some(&topo_path), Some(&limits_path)).expect("load topo");
    let topo_sha = topo.topology_sha256.expect("topo sha");
    let lim_sha = topo.limits_sha256.expect("limits sha");

    let core_sock = dir.path().join("control.sock");
    let core_listener = StdUnixListener::bind(&core_sock).expect("bind core");
    let mismatch_mode = Arc::new(AtomicBool::new(true));
    let mm_srv = Arc::clone(&mismatch_mode);
    let captured_platform_digest = Arc::new(std::sync::Mutex::new(None::<[u8; 32]>));
    let cap_srv = Arc::clone(&captured_platform_digest);
    let core_stop = Arc::new(AtomicBool::new(false));
    let stop_srv = Arc::clone(&core_stop);
    core_listener.set_nonblocking(true).unwrap();

    let core_thread = std::thread::spawn(move || {
        while !stop_srv.load(Ordering::Acquire) {
            match core_listener.accept() {
                Ok((mut s, _)) => {
                    let stop_conn = Arc::clone(&stop_srv);
                    let mm_conn = Arc::clone(&mm_srv);
                    let cap_conn = Arc::clone(&cap_srv);
                    std::thread::spawn(move || {
                        let _ = s.set_read_timeout(Some(Duration::from_millis(50)));
                        while !stop_conn.load(Ordering::Acquire) {
                            match read_frame::<ControlRequest, _>(&mut s).map(|r| match r {
                                ControlRequest::Fenced { request, .. } => *request,
                                other => other,
                            }) {
                                Ok(ControlRequest::GetSnapshot) => {
                                    let boot_id = if mm_conn.load(Ordering::Acquire) {
                                        707
                                    } else {
                                        708
                                    };
                                    let snap = make_base_snapshot(
                                        boot_id,
                                        1,
                                        MotionMode::Standby,
                                        MotionPhase::Idle,
                                    );
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Snapshot(Box::new(snap)),
                                    );
                                }
                                Ok(ControlRequest::GetPlatformInfo) => {
                                    let mismatch = mm_conn.load(Ordering::Acquire);
                                    let boot_id = if mismatch { 707 } else { 708 };
                                    let info = PlatformInfo {
                                        boot_id,
                                        hal_boot_id: boot_id,
                                        hal_capabilities: 0,
                                        control_period_ns: 20_000_000,
                                        active_release:
                                            onboard_hardware_sdk::release::ActiveRelease {
                                                revision: 1,
                                                platform_digest: [0x5A; 32],
                                                catalog_digest: [0x22; 32],
                                                approval_digest: [0xAA; 32],
                                                catalog_generation: 2,
                                            },
                                        topology_sha256: if mismatch {
                                            [0xEE; 32]
                                        } else {
                                            topo_sha
                                        },
                                        calibration_sha256: [0x33; 32],
                                        resolved_limits_sha256: lim_sha,
                                        body_joints: vec![
                                            PlatformJointInfo {
                                                assembly_index: 0,
                                                name: "hip_l".into(),
                                                min_rad: Some(-0.5),
                                                max_rad: Some(0.5),
                                            },
                                            PlatformJointInfo {
                                                assembly_index: 1,
                                                name: "knee_l".into(),
                                                min_rad: Some(-0.4),
                                                max_rad: Some(0.4),
                                            },
                                        ],
                                        policies: vec![],
                                    };
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::PlatformInfo(Box::new(info)),
                                    );
                                }
                                Ok(ControlRequest::StartManual { intent, .. }) => {
                                    *cap_conn.lock().unwrap() = Some(intent.platform_digest);
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Accepted { generation: 2 },
                                    );
                                }
                                Ok(_) => {
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Accepted { generation: 2 },
                                    );
                                }
                                Err(e)
                                    if matches!(
                                        e.kind(),
                                        std::io::ErrorKind::WouldBlock
                                            | std::io::ErrorKind::TimedOut
                                    ) => {}
                                Err(_) => break,
                            }
                        }
                    });
                }
                Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                    std::thread::sleep(Duration::from_millis(5));
                }
                Err(_) => break,
            }
        }
    });

    let (estop_client, _peer) = armed_test_estop();
    let mut opts = TestCtxOptions::minimal(estop_client);
    opts.control_socket = Some(core_sock);
    opts.topology = Some(topo);
    let ctx = build_test_ctx(&dir, opts);
    let addr = spawn_test_http_server(Arc::clone(&ctx)).await;

    // 1. Out-of-limits body jog MUST fail fast with 400 joint_target_out_of_limits BEFORE Core!
    let ool_body = raw_http_request(
        addr,
        &post_http_req(
            addr,
            "/api/control/manual/jog",
            "Content-Type: application/json\r\n",
            r#"{"joint":"hip_l","target_rad":0.95}"#,
        ),
    )
    .await;
    assert!(
        ool_body.starts_with("HTTP/1.1 400") && ool_body.contains("joint_target_out_of_limits"),
        "expected 400 joint_target_out_of_limits, got: {ool_body}"
    );

    // 2a. R3-01: Undeclared gimbal axis input on a 1-axis (yaw-only) topology MUST fail closed with 400 undeclared_gimbal_axis!
    let undecl_gimbal = raw_http_request(
        addr,
        &post_http_req(
            addr,
            "/api/control/gimbal",
            "Content-Type: application/json\r\n",
            r#"{"cmd":"move","yaw_deg":10.0,"pitch_deg":0.0,"roll_deg":0.0}"#,
        ),
    )
    .await;
    assert!(
        undecl_gimbal.starts_with("HTTP/1.1 400")
            && undecl_gimbal.contains("undeclared_gimbal_axis"),
        "expected 400 undeclared_gimbal_axis, got: {undecl_gimbal}"
    );

    // 2b. Out-of-limits gimbal move on declared yaw axis MUST fail fast with 400 gimbal_target_out_of_limits!
    let ool_gimbal = raw_http_request(
        addr,
        &post_http_req(
            addr,
            "/api/control/gimbal",
            "Content-Type: application/json\r\n",
            r#"{"cmd":"move","yaw_deg":80.0}"#,
        ),
    )
    .await;
    assert!(
        ool_gimbal.starts_with("HTTP/1.1 400")
            && ool_gimbal.contains("gimbal_target_out_of_limits"),
        "expected 400 gimbal_target_out_of_limits, got: {ool_gimbal}"
    );

    // 3. Topology SHA-256 mismatch MUST fail closed with 409 topology_binding_mismatch!
    let mismatch_resp = raw_http_request(
        addr,
        &post_http_req(
            addr,
            "/api/control/manual/jog",
            "Content-Type: application/json\r\n",
            r#"{"joint":"hip_l","target_rad":0.2}"#,
        ),
    )
    .await;
    assert!(
        mismatch_resp.starts_with("HTTP/1.1 409")
            && mismatch_resp.contains("topology_binding_mismatch"),
        "expected 409 topology_binding_mismatch, got: {mismatch_resp}"
    );

    // 4. Matching topology + limits succeeds (simulated Core reboot with new boot_id=708) and stamps StartIntent.platform_digest!
    mismatch_mode.store(false, Ordering::Release);
    let ok_resp = raw_http_request(
        addr,
        &post_http_req(
            addr,
            "/api/control/manual/jog",
            "Content-Type: application/json\r\n",
            r#"{"joint":"hip_l","target_rad":0.2}"#,
        ),
    )
    .await;
    assert!(
        ok_resp.starts_with("HTTP/1.1 200"),
        "expected 200, got: {ok_resp}"
    );
    assert_eq!(*captured_platform_digest.lock().unwrap(), Some([0x5A; 32]));

    core_stop.store(true, Ordering::Release);
    core_thread.join().expect("core thread");
}

#[test]
fn r4_x18_x19_backend_ssot_safety_and_gimbal_command_projection() {
    let mut snap = make_base_snapshot(1, 1, MotionMode::Standby, MotionPhase::Idle);
    snap.safety.estop_epoch = 3;
    snap.safety.boot_inhibited = false;
    snap.safety.unconfirmed_mask = 0;
    snap.safety.fault_mask = 0;

    // 1. Hardware output_inhibited blocks motion_allowed and exposes clear_required/clear_allowed!
    snap.safety.output_inhibited = true;
    let s_inh = project_safety_gate(Some(&snap), false, MotionGate::Ready);
    assert!(!s_inh.motion_allowed);
    assert!(s_inh.hardware_inhibited);
    assert_eq!(s_inh.inhibit_reason, "output_inhibited");
    assert!(s_inh.clear_required && s_inh.clear_allowed);

    // 2. Healthy stopped gimbal -> can_home & can_calibrate reachable; can_move false until running!
    snap.safety.output_inhibited = false;
    snap.gimbal_run_state = GimbalRunState::Stopped;
    snap.gimbal_stop_confirmed = true;
    let s_ok = project_safety_gate(Some(&snap), false, MotionGate::Ready);
    assert!(s_ok.motion_allowed && !s_ok.hardware_inhibited);
    let gc_stopped = project_gimbal_commands(Some(&snap), false, &s_ok);
    assert!(gc_stopped.can_home && gc_stopped.can_calibrate);
    assert!(!gc_stopped.can_move);

    // 3. Healthy running gimbal -> can_move && can_stop!
    snap.gimbal_run_state = GimbalRunState::Running;
    snap.gimbal_stop_confirmed = false;
    let gc_running = project_gimbal_commands(Some(&snap), false, &s_ok);
    assert!(gc_running.can_move && gc_running.can_stop);

    // 4. Stale / disconnected -> can_stop ALWAYS true, project_body_state mirrors SSOT!
    let gc_stale = project_gimbal_commands(Some(&snap), true, &s_ok);
    assert!(gc_stale.can_stop && !gc_stale.can_move);
    let topo = test_topology();
    let body_proj = project_body_state(
        &topo,
        Some(&snap),
        None,
        false,
        MotionGate::Ready,
        monotonic_ns(),
    );
    assert_eq!(body_proj["safety"]["motion_allowed"], json!(true));
    assert_eq!(body_proj["gimbal"]["commands"]["can_move"], json!(true));
}

#[test]
fn r4_x17_media_service_live_policy_never_replays_revoked_stream_on_reconnect() {
    let dir = TempDir::new().expect("tmp");
    let media_sock = dir.path().join("media-r4-x17.sock");
    let listener = SeqPacketListener::bind(&media_sock, 0o600).expect("bind media");
    let digest = [0x77u8; 32];

    let second_conn_saw_enable = Arc::new(AtomicBool::new(false));
    let saw_srv = Arc::clone(&second_conn_saw_enable);
    let accept_count = Arc::new(AtomicUsize::new(0));
    let acc_srv = Arc::clone(&accept_count);

    let srv = std::thread::spawn(move || {
        // Connection 1: handshake + accept initial enable policy, then drop socket on fetch!
        let s1 = listener.accept().expect("accept 1");
        acc_srv.fetch_add(1, Ordering::AcqRel);
        let mut ch1 = HalMediaChannel::new(s1);
        let HalMediaFrame::HelloReq(h1) = ch1.recv_frame().expect("h1") else {
            panic!("expected HelloReq 1");
        };
        ch1.send_frame(&HalMediaFrame::HelloResp(MediaHelloResp {
            protocol_version: HAL_MEDIA_PROTOCOL_VERSION,
            client_boot_id: h1.client_boot_id,
            outcome: MediaHelloOutcome::Accepted(MediaSessionBinding {
                media_boot_id: 50,
                connection_epoch: 1,
                capabilities: MEDIA_CAP_VIDEO_MJPG,
                platform_digest: digest,
            }),
        }))
        .expect("resp 1");
        let HalMediaFrame::SetCapturePolicy(p1) = ch1.recv_frame().expect("p1") else {
            panic!("expected SetCapturePolicy 1");
        };
        ch1.send_frame(&HalMediaFrame::CapturePolicyAck(CapturePolicyAck {
            capture_gen: p1.capture_gen,
            purpose_mask: p1.purpose_mask,
            outcome: CapturePolicyOutcome::Applied,
        }))
        .expect("ack 1");
        // Drop connection 1 abruptly so next fetch hits transport error!
        drop(ch1);

        // Wait briefly for any reconnect (if revoke beat reconnect, zero enable policy arrives).
        let _ = listener.set_nonblocking(true);
        let deadline = Instant::now() + Duration::from_millis(200);
        while Instant::now() < deadline {
            if let Ok(s2) = listener.accept() {
                acc_srv.fetch_add(1, Ordering::AcqRel);
                let mut ch2 = HalMediaChannel::new(s2);
                if let Ok(HalMediaFrame::HelloReq(h2)) = ch2.recv_frame() {
                    let _ = ch2.send_frame(&HalMediaFrame::HelloResp(MediaHelloResp {
                        protocol_version: HAL_MEDIA_PROTOCOL_VERSION,
                        client_boot_id: h2.client_boot_id,
                        outcome: MediaHelloOutcome::Accepted(MediaSessionBinding {
                            media_boot_id: 50,
                            connection_epoch: 2,
                            capabilities: MEDIA_CAP_VIDEO_MJPG,
                            platform_digest: digest,
                        }),
                    }));
                    let _ = ch2
                        .transport()
                        .set_read_timeout(Some(Duration::from_millis(100)));
                    if let Ok(HalMediaFrame::SetCapturePolicy(p2)) = ch2.recv_frame()
                        && (p2.purpose_mask & PURPOSE_WEB_PREVIEW) != 0
                    {
                        saw_srv.store(true, Ordering::Release);
                    }
                }
                break;
            }
            std::thread::sleep(Duration::from_millis(10));
        }
    });

    let (estop_client, _peer) = armed_test_estop();
    let mut opts = TestCtxOptions::minimal(estop_client);
    opts.media_socket = Some(media_sock);
    let ctx = build_test_ctx(&dir, opts);

    let _ = ctx.media.patch_streams(
        digest,
        MediaStreamPatch {
            web_preview: Some(true),
            ..Default::default()
        },
    );
    // Revoke immediately before any reconnect replay can happen!
    let _ = ctx.media.patch_streams(
        digest,
        MediaStreamPatch {
            web_preview: Some(false),
            ..Default::default()
        },
    );
    assert!(ctx.media.fetch_authorized_snapshot(digest, false).is_err());
    srv.join().expect("srv");
    assert!(
        !second_conn_saw_enable.load(Ordering::Acquire),
        "R4-X17: MediaPort MUST NEVER replay revoked WEB_PREVIEW policy after reconnect!"
    );
}

#[test]
fn r4_ob16_mcap_clean_tail_drain_and_drop_invalidates_torque_off_proof() {
    let dir = TempDir::new().expect("tmp");
    let prov = RecordingProvenance {
        schema_version: MCAP_SCHEMA_VERSION_V060.into(),
        session_id: "r4_ob16_drain".into(),
        boot_id: 1,
        binding: "body-gen-1-boot-1".into(),
        gimbal_binding: "gimbal-gen-1".into(),
        platform_digest_hex: "11".repeat(32),
        body_joints: vec!["j0".into(), "j1".into()],
        approval_digest_hex: "aa".repeat(32),
        catalog_generation: 2,
        torque_off_at_start: true,
    };

    // 1. Burst 50 telemetry frames and finish(true) IMMEDIATELY with zero sleep -> ALL 50 drained!
    let sess = ActiveMcapSession::start(dir.path(), prov.clone()).expect("start");
    for i in 1..=50u64 {
        assert!(sess.try_push_telemetry(TelemetrySampleRecord {
            boot_id: 1,
            original_sample_ns: 1_000_000_000 + i * 20_000_000,
            slot: i,
            generation: 1,
            torque_on_mask: 0,
            unconfirmed_mask: 0,
            ready_off: true,
            joint_valid_mask: 0b11,
            position_rad: [0.0; MAX_BODY_JOINTS],
            velocity_rad_per_s: [0.0; MAX_BODY_JOINTS],
            gimbal_position_rad: [0.0; 3],
            gimbal_stopped: true,
            gimbal_stop_confirmed: true,
            gimbal_sample_ns: 1_000_000_000 + i * 20_000_000,
            gimbal_valid_mask: 0b111,
            gimbal_commanded_rad: [0.0; 3],
            gimbal_uncertainty_rad: [0.0; 3],
            gimbal_fault_code: 0,
            imu_valid: true,
            imu_projected_gravity: [0.0, 0.0, -1.0],
            imu_angular_velocity_rad_per_s: [0.0; 3],
        }));
    }
    let summary = sess.finish(true).expect("finish clean");
    assert_eq!(summary.close_status, "clean");
    assert_eq!(summary.telemetry_accepted, 50);
    assert_eq!(summary.telemetry_written, 50);
    assert_eq!(summary.telemetry_dropped, 0);
    assert!(summary.torque_off_proof);
    let (validated, _digests, wps) =
        inspect_and_validate_v060_mcap(&summary.file_path, true).expect("playback valid");
    assert_eq!(wps.len(), 50);
    assert_eq!(validated.telemetry_dropped, 0);
    assert!(validated.torque_off_proof);

    // 2. Dropping telemetry on queue overflow invalidates torque_off_proof AND fails playback preflight!
    let mut prov_drop = prov;
    prov_drop.session_id = "r4_ob16_drop".into();
    let sess2 = ActiveMcapSession::start(dir.path(), prov_drop).expect("start 2");
    let mut saw_drop = false;
    for i in 1..=3000u64 {
        let ok = sess2.try_push_telemetry(TelemetrySampleRecord {
            boot_id: 1,
            original_sample_ns: 2_000_000_000 + i * 20_000_000,
            slot: i,
            generation: 1,
            torque_on_mask: 0,
            unconfirmed_mask: 0,
            ready_off: true,
            joint_valid_mask: 0b11,
            position_rad: [0.0; MAX_BODY_JOINTS],
            velocity_rad_per_s: [0.0; MAX_BODY_JOINTS],
            gimbal_position_rad: [0.0; 3],
            gimbal_stopped: true,
            gimbal_stop_confirmed: true,
            gimbal_sample_ns: 2_000_000_000 + i * 20_000_000,
            gimbal_valid_mask: 0b111,
            gimbal_commanded_rad: [0.0; 3],
            gimbal_uncertainty_rad: [0.0; 3],
            gimbal_fault_code: 0,
            imu_valid: true,
            imu_projected_gravity: [0.0, 0.0, -1.0],
            imu_angular_velocity_rad_per_s: [0.0; 3],
        });
        if !ok {
            saw_drop = true;
            break;
        }
    }
    let summary2 = sess2.finish(true).expect("finish 2");
    if saw_drop {
        assert!(summary2.telemetry_dropped > 0);
        assert!(
            !summary2.torque_off_proof,
            "dropped telemetry MUST invalidate torque_off_proof!"
        );
        assert!(
            inspect_and_validate_v060_mcap(&summary2.file_path, true).is_err(),
            "playback preflight MUST reject archives with telemetry_dropped > 0!"
        );
    }
}

#[test]
fn r4_ob17_nonblocking_sse_snapshot() {
    let dir = TempDir::new().expect("tmp");
    let slow_core_sock = dir.path().join("slow-core.sock");
    let slow_media_sock = dir.path().join("slow-media.sock");
    let _core_l = StdUnixListener::bind(&slow_core_sock).expect("bind slow core");
    let _media_l = SeqPacketListener::bind(&slow_media_sock, 0o600).expect("bind slow media");

    let (estop_client, _peer) = armed_test_estop();
    let mut opts = TestCtxOptions::minimal(estop_client);
    opts.control_socket = Some(slow_core_sock);
    opts.media_socket = Some(slow_media_sock);
    let ctx = build_test_ctx(&dir, opts);

    let t0 = Instant::now();
    let snap = build_sse_snapshot_json(&ctx);
    assert!(
        t0.elapsed() < Duration::from_millis(50),
        "R4-OB-17: build_sse_snapshot_json MUST NEVER block on Core/Media IPC (took {:?})",
        t0.elapsed()
    );
    assert_eq!(snap["core_connected"], json!(false));
    assert_eq!(snap["safety"]["motion_allowed"], json!(false));
}
