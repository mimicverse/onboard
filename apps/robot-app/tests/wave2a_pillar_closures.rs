// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Wave 2A regression tests covering:
//! - Latent Bugs #1..#5 in Layer-0 `AuthorityGate` and Layer-3 `TaskExecutor`
//! - Part B.4 `/api/events` SSE `agent_status` + `agent_reply` multiplexing (monotonic `reply_seq`)
//! - Part C.1 & C.2 `ai_vision_gen` isolation, uniform `/agent/*` session headers, and fresh `/agent/state` cache
//! - Part D grouped multi-line `robot-app --help` usage text (Zero-Sim clean)

use std::{
    os::unix::net::UnixListener as StdUnixListener,
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, AtomicUsize, Ordering},
    },
    time::Duration,
};

use hyper::{server::conn::http1, service::service_fn};
use hyper_util::rt::TokioIo;
use onboard_hardware_sdk::{
    clock::monotonic_ns,
    hal_rt::{DeviceGuardSnapshot, GimbalRunState, MAX_BODY_JOINTS, MAX_GIMBAL_AXES},
    release::ActiveRelease,
    transport::SeqPacketStream,
};
use onboard_robot_control_sdk::{
    ControlErrorCode, ControlRequest, ControlResponse, GimbalCommandKind, MotionMode, MotionPhase,
    MotionSnapshot, PlatformInfo, TerminationReason, read_frame, write_frame,
};
use tempfile::TempDir;
use tokio::{
    io::{AsyncReadExt, AsyncWriteExt},
    net::{TcpListener, TcpStream, UnixStream},
};

use onboard_robot_app::{
    agent::{AgentReplyEvent, spawn_agent_uds_server},
    bootstrap::{AppArgs, AppContext, AppContextConfig},
    ingress::routes,
    media::MediaStreamPatch,
    motion::{JointEncoderDiag, JointPositionStatus, project_body_state_with_period},
    ports::{GimbalAxisSpec, JointLimit, RobotTopology},
    safety::{
        authority::{AuthorityGate, MotionDomain},
        estop::{DirectEStopClient, MotionGate},
    },
    simulation::SceneGateway,
    voice::VoiceSessionConfig,
};

fn make_snapshot(
    boot_id: u128,
    authority_epoch: u64,
    reflex_seq: u64,
    slot: u64,
) -> MotionSnapshot {
    MotionSnapshot {
        boot_id,
        hal_boot_id: 0xAA,
        connection_epoch: 1,
        authority_epoch,
        generation: 1,
        gimbal_generation: 1,
        mode: MotionMode::Standby,
        phase: MotionPhase::Idle,
        termination_reason: TerminationReason::None,
        reflex_armed: false,
        reflex_active: false,
        reflex_trigger_seq: reflex_seq,
        slot,
        sampled_at_ns: monotonic_ns(),
        active_policy_id: None,
        safety: DeviceGuardSnapshot::default(),
        joint_valid_mask: 0b1,
        joint_position_invalid_mask: 0,
        joint_torque_on_mask: 0,
        joint_fault_mask: 0,
        joint_position_rad: [0.0; MAX_BODY_JOINTS],
        joint_velocity_rad_per_s: [0.0; MAX_BODY_JOINTS],
        joint_raw_position_word: [0; MAX_BODY_JOINTS],
        gimbal_position_rad: [0.0; MAX_GIMBAL_AXES],
        gimbal_commanded_rad: [0.0; MAX_GIMBAL_AXES],
        gimbal_uncertainty_rad: [0.0; MAX_GIMBAL_AXES],
        gimbal_run_state: GimbalRunState::Stopped,
        gimbal_stop_confirmed: true,
        gimbal_sample_ns: monotonic_ns(),
        gimbal_valid_mask: 0b11,
        gimbal_fault_code: 0,
        gimbal_calibrated_mask: 0b11,
        imu_valid: true,
        imu_projected_gravity: [0.0, 0.0, -1.0],
        imu_angular_velocity_rad_per_s: [0.0; 3],
        imu_orientation_wxyz: None,
        pressure: None,
        touch: None,
        rt_timing: None,
        body_electrical: None,
        joint_bus_voltage_mv: Vec::new(),
        joint_temperature_c: Vec::new(),
        joint_current_ma: Vec::new(),
        ready_off: true,
    }
}

fn two_axis_topology() -> RobotTopology {
    RobotTopology {
        trusted: true,
        body_joint_names: vec!["j0".into()],
        body_limits: vec![Some(JointLimit {
            min_rad: -1.0,
            max_rad: 1.0,
        })],
        gimbal_axes: [
            Some(GimbalAxisSpec {
                name: "head_yaw".into(),
                role: "yaw".into(),
                min_rad: Some(-0.5),
                max_rad: Some(0.5),
            }),
            Some(GimbalAxisSpec {
                name: "head_pitch".into(),
                role: "pitch".into(),
                min_rad: Some(-0.5),
                max_rad: Some(0.5),
            }),
            None,
        ],
        control_hz: 50,
        topology_sha256: None,
        limits_sha256: None,
        electrical_limits: None,
    }
}

fn build_ctx(
    dir: &TempDir,
    control_socket: Option<std::path::PathBuf>,
) -> (Arc<AppContext>, SeqPacketStream) {
    let (estop_app, estop_peer) = SeqPacketStream::pair().expect("estop pair");
    let ctx = AppContext::build(AppContextConfig {
        instance_id: "wave2a-inst-1".into(),
        estop: DirectEStopClient::from_stream(estop_app).expect("estop"),
        control_socket,
        expected_core_uid: None,
        media_socket: None,
        expected_media_uid: None,
        relay_socket: None,
        active_release_path: None,
        skill_catalog: None,
        topology: two_axis_topology(),
        robot_preview: None,
        recordings_dir: dir.path().join("rec"),
        voice_config: VoiceSessionConfig::default(),
        scene: SceneGateway::disabled(),
        read_only: false,
    });
    (ctx, estop_peer)
}

#[test]
fn latent_bugs_1_2_4_exact_reflex_delta_core_restart_and_single_estop_bump() {
    let gate = AuthorityGate::new();
    let _ = gate.observe_core_snapshot(&make_snapshot(100, 1, 0, 1));

    // Bug #1: simultaneous reflex_delta = 1 AND external takeover (auth_delta = 2 > reflex_delta = 1)
    // MUST bump lease_epoch and revoke SimulationRun + Operator permits!
    #[cfg(feature = "simulation")]
    {
        let op_permit = gate
            .claim_operator_permit(MotionDomain::Body, || Ok(1))
            .expect("operator permit");
        let cancel = Arc::new(AtomicBool::new(false));
        let sim_permit = op_permit.into_simulation_run_permit(Arc::clone(&cancel));
        assert!(gate.verify_permit(&sim_permit).is_ok());

        let simultaneous = make_snapshot(100, 3, 1, 2);
        let effects = gate.observe_core_snapshot(&simultaneous);
        assert!(effects.revoked_automatic);
        assert_eq!(
            gate.verify_permit(&sim_permit),
            Err("simulation_safety_epoch_changed"),
            "Bug #1: auth_delta > reflex_delta MUST revoke SimulationRun even when reflex_delta > 0"
        );
        assert!(gate.verify_permit(&op_permit).is_err());
    }
    #[cfg(not(feature = "simulation"))]
    {
        let op_permit = gate
            .claim_operator_permit(MotionDomain::Body, || Ok(1))
            .expect("operator permit");
        let simultaneous = make_snapshot(100, 3, 1, 2);
        let effects = gate.observe_core_snapshot(&simultaneous);
        assert!(effects.revoked_automatic);
        assert!(gate.verify_permit(&op_permit).is_err());
    }

    // Bug #2: Core restart (boot_id changes 100 -> 200) MUST bump lease_epoch AND agent_epoch,
    // revoking in-flight Operator permits!
    let op_permit_b2 = gate
        .claim_operator_permit(MotionDomain::Body, || Ok(3))
        .expect("operator permit before restart");
    let ep_before_restart = gate.control_epoch();
    let _ = gate.observe_core_snapshot(&make_snapshot(200, 1, 0, 1));
    assert!(
        gate.control_epoch() > ep_before_restart,
        "Bug #2: core restart must advance agent_epoch"
    );
    assert!(
        gate.verify_permit(&op_permit_b2).is_err(),
        "Bug #2: core restart must revoke in-flight Operator permit"
    );

    // Bug #4: on_estop bumps agent_epoch cleanly ONCE (never double-bump!).
    let ep_before_estop = gate.control_epoch();
    let ep_after_estop = gate.on_estop();
    assert_eq!(
        ep_after_estop,
        ep_before_estop + 1,
        "Bug #4: on_estop must bump control_epoch cleanly ONCE"
    );
}

#[test]
fn latent_bugs_3_and_5_operator_gimbal_stop_commits_takeover_and_indeterminate_freezes_domain() {
    let dir = TempDir::new().expect("tmp");
    let core_sock = dir.path().join("control.sock");
    let listener = StdUnixListener::bind(&core_sock).expect("bind");
    listener.set_nonblocking(true).expect("nb");
    let stop = Arc::new(AtomicBool::new(false));
    let stop_c = Arc::clone(&stop);
    let seen = Arc::new(Mutex::new(Vec::<String>::new()));
    let seen_c = Arc::clone(&seen);
    let return_indeterminate = Arc::new(AtomicBool::new(false));
    let ind_c = Arc::clone(&return_indeterminate);
    let auth_epoch = Arc::new(std::sync::atomic::AtomicU64::new(1));
    let ae_c = Arc::clone(&auth_epoch);

    let srv = std::thread::spawn(move || {
        while !stop_c.load(Ordering::Acquire) {
            match listener.accept() {
                Ok((mut s, _)) => {
                    let _ = s.set_read_timeout(Some(Duration::from_millis(200)));
                    let seen_inner = Arc::clone(&seen_c);
                    let ind_inner = Arc::clone(&ind_c);
                    let ae_inner = Arc::clone(&ae_c);
                    let stop_inner = Arc::clone(&stop_c);
                    std::thread::spawn(move || {
                        while !stop_inner.load(Ordering::Acquire) {
                            let req = match read_frame::<ControlRequest, _>(&mut s) {
                                Ok(r) => r,
                                Err(e)
                                    if matches!(
                                        e.kind(),
                                        std::io::ErrorKind::WouldBlock
                                            | std::io::ErrorKind::TimedOut
                                    ) =>
                                {
                                    continue;
                                }
                                Err(_) => break,
                            };
                            let inner = match req {
                                ControlRequest::Fenced { request, .. } => *request,
                                other => other,
                            };
                            let resp = match inner {
                                ControlRequest::GetSnapshot => {
                                    let ae = ae_inner.load(Ordering::Acquire);
                                    ControlResponse::Snapshot(Box::new(make_snapshot(77, ae, 0, 1)))
                                }
                                ControlRequest::GetPlatformInfo => {
                                    ControlResponse::PlatformInfo(Box::new(PlatformInfo {
                                        boot_id: 77,
                                        hal_boot_id: 0xAA,
                                        hal_capabilities: 0,
                                        control_period_ns: 20_000_000,
                                        topology_sha256: [0u8; 32],
                                        calibration_sha256: [0u8; 32],
                                        resolved_limits_sha256: [0u8; 32],
                                        active_release: ActiveRelease {
                                            revision: 1,
                                            platform_digest: [0x11; 32],
                                            catalog_digest: [0x22; 32],
                                            approval_digest: [0x33; 32],
                                            catalog_generation: 1,
                                        },
                                        body_joints: vec![],
                                        policies: vec![],
                                    }))
                                }
                                ControlRequest::TakeAuthority { .. } => {
                                    seen_inner.lock().unwrap().push("TakeAuthority".into());
                                    ae_inner.store(2, Ordering::Release);
                                    ControlResponse::AuthorityTaken {
                                        authority_epoch: 2,
                                        generation: 1,
                                        gimbal_generation: 1,
                                    }
                                }
                                ControlRequest::GimbalControl(spec) => {
                                    if spec.cmd == GimbalCommandKind::Stop {
                                        seen_inner.lock().unwrap().push("GimbalStop".into());
                                        ControlResponse::GimbalAccepted {
                                            gimbal_generation: 2,
                                        }
                                    } else if ind_inner.load(Ordering::Acquire) {
                                        ControlResponse::Rejected {
                                            code: ControlErrorCode::Indeterminate,
                                            message: "rt link uncertain".into(),
                                            current_generation: 2,
                                        }
                                    } else {
                                        ControlResponse::GimbalAccepted {
                                            gimbal_generation: 2,
                                        }
                                    }
                                }
                                _ => ControlResponse::Accepted { generation: 1 },
                            };
                            if write_frame(&mut s, &resp).is_err() {
                                break;
                            }
                        }
                    });
                }
                Err(_) => std::thread::sleep(Duration::from_millis(5)),
            }
        }
    });

    let (ctx, _peer) = build_ctx(&dir, Some(core_sock));
    let _ = ctx.sampler.refresh();

    // Bug #3: Attach Agent, take Agent ownership, then invoke Operator Gimbal Stop ->
    // MUST invoke Core TakeAuthority and commit OperatorPending -> Operator!
    let (_sid, _rx) = ctx
        .agent_hub
        .attach_agent_host("rev-1", false, 0, 0, "b77", "wave2a-inst-1");
    let ep = ctx.authority.control_epoch();
    let _agent_permit = ctx
        .authority
        .authorize_agent_permit(ep, MotionDomain::Gimbal, "exec-1".into())
        .expect("agent permit");
    assert_eq!(ctx.authority.status().owner, "agent");

    let tx = ctx.tasks.execute_operator_gimbal_stop(None);
    assert!(tx.outcome.is_admitted());
    assert_eq!(
        ctx.authority.status().owner,
        "operator",
        "Bug #3: operator gimbal stop must commit Core TakeAuthority -> Operator"
    );
    assert_eq!(ctx.authority.authority_epoch(), 2);
    let log = seen.lock().unwrap().clone();
    assert_eq!(log, vec!["TakeAuthority", "GimbalStop"]);

    // Bug #5: Indeterminate from Core during ordinary Operator gimbal move MUST automatically
    // freeze MotionDomain::Gimbal via centralized TaskExecutor::call_guarded_ordinary!
    return_indeterminate.store(true, Ordering::Release);
    let op_permit = ctx
        .claim_operator_permit(MotionDomain::Gimbal)
        .expect("operator gimbal permit");
    assert!(!ctx.authority.is_domain_frozen(MotionDomain::Gimbal));
    let res = ctx.tasks.execute_gimbal_command(
        GimbalCommandKind::Home,
        [0.0, 0.0, 0.0],
        None,
        &op_permit,
    );
    assert!(matches!(
        res,
        Ok(ControlResponse::Rejected {
            code: ControlErrorCode::Indeterminate,
            ..
        })
    ));
    assert!(
        ctx.authority.is_domain_frozen(MotionDomain::Gimbal),
        "Bug #5: Core Indeterminate MUST automatically freeze permit.domain"
    );

    stop.store(true, Ordering::Release);
    let _ = srv.join();
}

#[tokio::test]
async fn part_b4_api_events_multiplexes_agent_status_and_monotonic_agent_reply() {
    let dir = TempDir::new().expect("tmp");
    let (ctx, _peer) = build_ctx(&dir, None);

    // Seed one reply before /api/events connects so initial `event: agent_status` carries it.
    let ep = ctx.authority.control_epoch();
    let r1 = ctx
        .agent_hub
        .ingest_reply(AgentReplyEvent {
            reply_seq: 0,
            turn_id: "turn-1".into(),
            control_epoch: ep,
            kind: "final".into(),
            text: "First reply".into(),
            speech_text: None,
            done: true,
            ts_ns: monotonic_ns(),
        })
        .expect("ingest reply 1");
    assert_eq!(r1.reply_seq, 1);

    let listener = TcpListener::bind("127.0.0.1:0").await.expect("bind");
    let addr = listener.local_addr().expect("addr");
    let srv_ctx = Arc::clone(&ctx);
    tokio::spawn(async move {
        while let Ok((stream, peer)) = listener.accept().await {
            let c = Arc::clone(&srv_ctx);
            tokio::spawn(async move {
                let io = TokioIo::new(stream);
                let _ = http1::Builder::new()
                    .serve_connection(
                        io,
                        service_fn(move |r| routes::handle_http(Arc::clone(&c), r, peer)),
                    )
                    .await;
            });
        }
    });

    let mut tcp = TcpStream::connect(addr).await.expect("connect");
    tcp.write_all(
        format!("GET /api/events HTTP/1.1\r\nHost: {addr}\r\nAccept: text/event-stream\r\n\r\n")
            .as_bytes(),
    )
    .await
    .unwrap();

    // Read initial agent_status frame, then ingest reply 2 and verify live `event: agent_reply` arrives!
    let mut buf = String::new();
    let mut tmp = [0u8; 4096];
    let deadline = tokio::time::Instant::now() + Duration::from_secs(2);
    let mut sent_second = false;
    while tokio::time::Instant::now() < deadline {
        if let Ok(Ok(n)) =
            tokio::time::timeout(Duration::from_millis(100), tcp.read(&mut tmp)).await
        {
            if n == 0 {
                break;
            }
            buf.push_str(&String::from_utf8_lossy(&tmp[..n]));
        }
        if !sent_second && buf.contains("event: agent_status") {
            sent_second = true;
            let r2 = ctx
                .agent_hub
                .ingest_reply(AgentReplyEvent {
                    reply_seq: 0,
                    turn_id: "turn-2".into(),
                    control_epoch: ep,
                    kind: "final".into(),
                    text: "Second live reply".into(),
                    speech_text: None,
                    done: true,
                    ts_ns: monotonic_ns(),
                })
                .expect("ingest reply 2");
            assert_eq!(r2.reply_seq, 2);
        }
        if buf.contains("event: agent_reply") && buf.contains("Second live reply") {
            break;
        }
    }
    assert!(
        buf.contains("event: agent_status") && buf.contains("First reply"),
        "expected initial agent_status on /api/events, got:\n{buf}"
    );
    assert!(
        buf.contains("event: agent_reply")
            && buf.contains("Second live reply")
            && buf.contains("\"reply_seq\":2"),
        "expected live agent_reply with monotonic reply_seq on /api/events, got:\n{buf}"
    );
}

#[tokio::test]
async fn part_c_ai_vision_gen_isolation_uniform_headers_and_fresh_agent_state_cache() {
    let dir = TempDir::new().expect("tmp");
    let core_sock = dir.path().join("control.sock");
    let listener = StdUnixListener::bind(&core_sock).expect("bind");
    listener.set_nonblocking(true).expect("nb");
    let stop = Arc::new(AtomicBool::new(false));
    let stop_c = Arc::clone(&stop);
    let snapshot_calls = Arc::new(AtomicUsize::new(0));
    let snap_c = Arc::clone(&snapshot_calls);

    let srv = std::thread::spawn(move || {
        while !stop_c.load(Ordering::Acquire) {
            match listener.accept() {
                Ok((mut s, _)) => {
                    let _ = s.set_read_timeout(Some(Duration::from_millis(200)));
                    let sc = Arc::clone(&snap_c);
                    let stop_inner = Arc::clone(&stop_c);
                    std::thread::spawn(move || {
                        while !stop_inner.load(Ordering::Acquire) {
                            let req = match read_frame::<ControlRequest, _>(&mut s) {
                                Ok(r) => r,
                                Err(_) => break,
                            };
                            let resp = match req {
                                ControlRequest::GetSnapshot => {
                                    sc.fetch_add(1, Ordering::AcqRel);
                                    ControlResponse::Snapshot(Box::new(make_snapshot(88, 1, 0, 1)))
                                }
                                ControlRequest::GetPlatformInfo => {
                                    ControlResponse::PlatformInfo(Box::new(PlatformInfo {
                                        boot_id: 88,
                                        hal_boot_id: 0xAA,
                                        hal_capabilities: 0,
                                        control_period_ns: 20_000_000,
                                        topology_sha256: [0u8; 32],
                                        calibration_sha256: [0u8; 32],
                                        resolved_limits_sha256: [0u8; 32],
                                        active_release: ActiveRelease {
                                            revision: 1,
                                            platform_digest: [0x11; 32],
                                            catalog_digest: [0x22; 32],
                                            approval_digest: [0x33; 32],
                                            catalog_generation: 1,
                                        },
                                        body_joints: vec![],
                                        policies: vec![],
                                    }))
                                }
                                _ => ControlResponse::Accepted { generation: 1 },
                            };
                            if write_frame(&mut s, &resp).is_err() {
                                break;
                            }
                        }
                    });
                }
                Err(_) => std::thread::sleep(Duration::from_millis(5)),
            }
        }
    });

    let (ctx, _peer) = build_ctx(&dir, Some(core_sock));

    // 1. ai_vision_gen MUST stay invariant on web_preview/recorder toggles and bump ONLY on ai_vision!
    let p1 = ctx.media.patch_streams(
        [0x11; 32],
        MediaStreamPatch {
            web_preview: Some(true),
            ..Default::default()
        },
    );
    assert_eq!(p1.media_streams.ai_vision_gen, 0);
    assert!(p1.media_streams.camera_gen >= 1);

    let p2 = ctx.media.patch_streams(
        [0x11; 32],
        MediaStreamPatch {
            ai_vision: Some(true),
            ..Default::default()
        },
    );
    assert_eq!(p2.media_streams.ai_vision_gen, 1);

    let p3 = ctx.media.patch_streams(
        [0x11; 32],
        MediaStreamPatch {
            web_preview: Some(false),
            recorder: Some(true),
            ..Default::default()
        },
    );
    assert_eq!(
        p3.media_streams.ai_vision_gen, 1,
        "toggling web_preview/recorder MUST NOT bump ai_vision_gen"
    );
    assert!(p3.media_streams.camera_gen > p2.media_streams.camera_gen);

    // 2. Uniform session headers on /agent/capabilities and /agent/state + cached /agent/state!
    let agent_sock = dir.path().join("agent.sock");
    spawn_agent_uds_server(ctx.agent_server_deps(), agent_sock.clone(), None)
        .expect("spawn agent uds");
    tokio::time::sleep(Duration::from_millis(25)).await;

    let mut s1 = UnixStream::connect(&agent_sock).await.expect("connect uds");
    s1.write_all(b"GET /agent/state HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n")
        .await
        .unwrap();
    let mut raw1 = String::new();
    s1.read_to_string(&mut raw1).await.unwrap();
    let low1 = raw1.to_ascii_lowercase();
    assert!(low1.contains("x-app-instance: wave2a-inst-1"), "raw={raw1}");
    assert!(low1.contains("x-boot-id:"), "raw={raw1}");
    assert!(low1.contains("x-control-epoch:"), "raw={raw1}");
    assert!(low1.contains("x-vision-gen: 1"), "raw={raw1}");

    let calls_after_first = snapshot_calls.load(Ordering::Acquire);
    // Immediate second GET /agent/state within 2 * control_period_ns (40ms) MUST hit fresh cache!
    let mut s2 = UnixStream::connect(&agent_sock)
        .await
        .expect("connect uds 2");
    s2.write_all(b"GET /agent/state HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n")
        .await
        .unwrap();
    let mut raw2 = String::new();
    s2.read_to_string(&mut raw2).await.unwrap();
    assert!(raw2.starts_with("HTTP/1.1 200 OK"));
    assert_eq!(
        snapshot_calls.load(Ordering::Acquire),
        calls_after_first,
        "fresh GET /agent/state must be served from cache without extra Core RPC"
    );

    stop.store(true, Ordering::Release);
    let _ = srv.join();
}

#[test]
fn part_d_help_text_is_grouped_multiline_and_zero_sim_clean() {
    let help = AppArgs::help_text();
    assert!(help.starts_with("Usage: robot-app [OPTIONS]\n"));
    assert!(help.contains("Server:"));
    assert!(help.contains("Sockets:"));
    assert!(help.contains("--agent-socket"));
    assert!(help.contains("-V, --version"));
    assert!(help.contains("-h, --help"));
    #[cfg(feature = "simulation")]
    assert!(help.contains("--sim-world-socket"));
    #[cfg(not(feature = "simulation"))]
    assert!(
        !help.contains("--sim-world-socket") && !help.to_ascii_lowercase().contains("simulation"),
        "Zero-Sim --no-default-features help_text must contain zero simulation strings"
    );
}

#[test]
fn encoder_diag_distinguishes_wrap_from_uart_comm_loss_and_healthy_joints() {
    let mut topo = two_axis_topology();
    topo.body_joint_names = vec![
        "left_hip_pitch_joint".into(),
        "right_ankle_pitch_joint".into(),
        "left_knee_pitch_joint".into(),
    ];
    let now = monotonic_ns();
    let mut snap = make_snapshot(0xEE, 1, 0, 12);
    snap.sampled_at_ns = now;
    snap.gimbal_sample_ns = now;
    // Joint 0: healthy valid (valid_mask bit 0 = 1)
    // Joint 1: encoder wrap (valid_mask bit 1 = 0, position_invalid_mask bit 1 = 1, raw = 6306)
    // Joint 2: UART comm loss (valid_mask bit 2 = 0, position_invalid_mask bit 2 = 0)
    snap.joint_valid_mask = 0b001;
    snap.joint_position_invalid_mask = 0b010;
    snap.joint_position_rad[0] = 0.5;
    snap.joint_position_rad[1] = 1.23; // Must NEVER be projected when valid_mask bit is 0!
    snap.joint_raw_position_word[1] = 6306;

    // 1. Leaf encoder_diag classification & structured diagnostics
    let d0 = JointEncoderDiag::from_snapshot(&topo, &snap, 0, false);
    assert_eq!(d0.status, JointPositionStatus::Valid);
    assert!(!d0.position_invalid);
    assert_eq!(d0.raw_position_word, None);

    let d1 = JointEncoderDiag::from_snapshot(&topo, &snap, 1, false);
    assert_eq!(d1.status, JointPositionStatus::EncoderWrap);
    assert!(d1.position_invalid);
    assert_eq!(d1.raw_position_word, Some(6306));
    assert!(d1.operator_status.contains("Encoder wrap"));
    assert!(d1.operator_status.contains("6306"));
    assert!(d1.operator_status.contains("0x18A2"));

    let d2 = JointEncoderDiag::from_snapshot(&topo, &snap, 2, false);
    assert_eq!(d2.status, JointPositionStatus::CommLoss);
    assert!(!d2.position_invalid);
    assert_eq!(d2.raw_position_word, None);
    assert!(d2.operator_status.contains("UART communication loss"));

    // Policy-entry missing-joint reasons distinguish wrap from UART offline.
    assert_eq!(
        d1.status.missing_reason(&d1.name, 6306),
        "right_ankle_pitch_joint encoder wrap (raw 6306)"
    );
    assert_eq!(
        d2.status.missing_reason(&d2.name, 0),
        "left_knee_pitch_joint offline"
    );

    // 2. collect_wrapped returns ONLY wrapped joints (and empty when stale).
    let wrapped = JointEncoderDiag::collect_wrapped(&topo, &snap, false);
    assert_eq!(wrapped.len(), 1);
    assert_eq!(wrapped[0], d1);
    assert!(JointEncoderDiag::collect_wrapped(&topo, &snap, true).is_empty());

    // 3. Per-joint JSON attachment distinguishes wrapped vs UART loss vs healthy vs stale.
    let mut j0 = serde_json::Map::new();
    assert_eq!(
        JointPositionStatus::classify(&snap, 0, false).attach_json(&mut j0, &snap, 0),
        JointPositionStatus::Valid
    );
    assert_eq!(j0["position_invalid"], false);
    assert_eq!(j0["position_status"], "valid");
    assert!(!j0.contains_key("raw_position_word"));

    let mut j1 = serde_json::Map::new();
    assert_eq!(
        JointPositionStatus::classify(&snap, 1, false).attach_json(&mut j1, &snap, 1),
        JointPositionStatus::EncoderWrap
    );
    assert_eq!(j1["position_invalid"], true);
    assert_eq!(j1["position_status"], "encoder_wrap");
    assert_eq!(j1["raw_position_word"], 6306);
    assert!(j1["encoder_status"].as_str().unwrap().contains("6306"));

    let mut j2 = serde_json::Map::new();
    assert_eq!(
        JointPositionStatus::classify(&snap, 2, false).attach_json(&mut j2, &snap, 2),
        JointPositionStatus::CommLoss
    );
    assert_eq!(j2["position_invalid"], false);
    assert_eq!(j2["position_status"], "comm_loss");
    assert!(!j2.contains_key("raw_position_word"));

    let mut j1_stale = serde_json::Map::new();
    assert_eq!(
        JointPositionStatus::classify(&snap, 1, true).attach_json(&mut j1_stale, &snap, 1),
        JointPositionStatus::Stale
    );
    assert_eq!(j1_stale["position_invalid"], false);
    assert_eq!(j1_stale["position_status"], "stale");
    assert!(!j1_stale.contains_key("raw_position_word"));

    // 4. projection.rs project_body_state_with_period surfaces wrapped diagnostics & NEVER fabricates position!
    let projected = project_body_state_with_period(
        &topo,
        Some(20_000_000),
        Some(&snap),
        None,
        false,
        MotionGate::Ready,
        now,
    );
    assert_eq!(projected["joints"]["measured_count"], 1);
    assert_eq!(projected["joints"]["quality"], "partial");
    assert!(projected["joints"]["positions_deg"]["left_hip_pitch_joint"].is_number());
    assert!(projected["joints"]["positions_deg"]["right_ankle_pitch_joint"].is_null());
    assert!(projected["joints"]["positions_deg"]["left_knee_pitch_joint"].is_null());
    let inv = projected["joints"]["position_invalid_joints"]
        .as_array()
        .expect("position_invalid_joints array");
    assert_eq!(inv.len(), 1);
    assert_eq!(inv[0]["name"], "right_ankle_pitch_joint");
    assert_eq!(inv[0]["position_invalid"], true);
    assert_eq!(inv[0]["raw_position_word"], 6306);
}
