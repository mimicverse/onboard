// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Wave 0-2 SSOT, target-domain qualification, gimbal validity, H.264 preview, and console instance
//! contract tests for `onboard-robot-app`.

use std::{
    fs,
    net::SocketAddr,
    sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    },
    time::Duration,
};

use http::StatusCode;
use hyper::{server::conn::http1, service::service_fn};
use hyper_util::rt::TokioIo;
use onboard_hardware_sdk::{
    clock::monotonic_ns,
    hal_media::{
        CapturePolicyAck, CapturePolicyOutcome, HAL_MEDIA_PROTOCOL_VERSION, HalMediaChannel,
        HalMediaFrame, MEDIA_CAP_VIDEO_H264, MEDIA_CODEC_H264, MediaFrameHeader, MediaHelloOutcome,
        MediaHelloResp, MediaSessionBinding,
    },
    hal_rt::{DeviceGuardSnapshot, MAX_BODY_JOINTS},
    release::ActiveRelease,
    transport::SeqPacketListener,
};
use onboard_robot_app::{
    bootstrap::{AppContext, AppContextConfig},
    ingress::{routes::handle_http, snapshot::build_sse_snapshot_json},
    motion::TelemetrySampler,
    ports::{CorePort, RobotTopology},
    recording::RecorderHandle,
    safety::estop::DirectEStopClient,
    simulation::SceneGateway,
    tasks::TaskExecutor,
    voice::VoiceSessionConfig,
};
use onboard_robot_control_sdk::{
    ControlRequest, ControlResponse, MotionMode, MotionPhase, MotionSnapshot, TerminationReason,
    read_frame, write_frame,
};
use onboard_skill_sdk::RuntimeSkillCatalog;
use tempfile::TempDir;
use tokio::{
    io::{AsyncReadExt, AsyncWriteExt},
    net::{TcpListener, TcpStream},
};

#[path = "common/mod.rs"]
mod skill_fixture;

async fn spawn_server(ctx: Arc<AppContext>) -> SocketAddr {
    let listener = TcpListener::bind("127.0.0.1:0").await.expect("bind");
    let addr = listener.local_addr().expect("addr");
    tokio::spawn(async move {
        loop {
            let Ok((stream, peer)) = listener.accept().await else {
                break;
            };
            let c = Arc::clone(&ctx);
            tokio::spawn(async move {
                let io = TokioIo::new(stream);
                let svc = service_fn(move |req| handle_http(Arc::clone(&c), req, peer));
                let _ = http1::Builder::new().serve_connection(io, svc).await;
            });
        }
    });
    addr
}

async fn raw_http(addr: SocketAddr, req: &str) -> String {
    let mut s = TcpStream::connect(addr).await.expect("connect");
    s.write_all(req.as_bytes()).await.expect("write");
    let mut buf = Vec::new();
    let _ = tokio::time::timeout(Duration::from_secs(2), s.read_to_end(&mut buf)).await;
    String::from_utf8_lossy(&buf).into_owned()
}

fn build_sim_only_catalog() -> RuntimeSkillCatalog {
    skill_fixture::build_skill_catalog(&[skill_fixture::SkillFixtureSpec::sim_only_walk()], 1)
}

#[tokio::test]
async fn wave0_untrusted_topology_rejects_manual_jog_and_supports_dynamic_dof() {
    let dir = TempDir::new().expect("tmp");
    let untrusted = RobotTopology::load(None, None).expect("untrusted empty");
    assert!(!untrusted.trusted);
    assert!(untrusted.body_joint_names.is_empty());
    assert!(untrusted.resolve_body_joint_index("joint_0").is_none());

    // Dynamic non-23-DOF topology (12 body joints + 2 gimbal axes) loads cleanly.
    let topo_12 = dir.path().join("topo-12.json");
    let mut joints = Vec::new();
    for i in 0..12 {
        joints.push(serde_json::json!({
            "assembly_index": i,
            "name": format!("leg_joint_{i}"),
            "domain": "body",
            "min_rad": -1.5,
            "max_rad": 1.5,
        }));
    }
    joints.push(serde_json::json!({ "assembly_index": 12, "name": "pan_joint", "domain": "gimbal", "role": "yaw" }));
    joints.push(serde_json::json!({ "assembly_index": 13, "name": "tilt_joint", "domain": "gimbal", "role": "pitch" }));
    fs::write(
        &topo_12,
        serde_json::to_string(&serde_json::json!({ "control_hz": 100, "joints": joints })).unwrap(),
    )
    .expect("write topo");
    let parsed_12 = RobotTopology::load(Some(&topo_12), None).expect("load 12-dof");
    assert!(parsed_12.trusted);
    assert_eq!(parsed_12.body_joint_names.len(), 12);
    assert_eq!(parsed_12.gimbal_axis_count(), 2);
    assert_eq!(parsed_12.control_hz, 100);
    assert_eq!(parsed_12.resolve_body_joint_index("leg_joint_5"), Some(5));

    // R1-X03: Reject swapped assembly_index, missing domain, duplicate names, and model action_joints fallback.
    let bad_cases = [
        (
            "swapped-index.json",
            serde_json::json!({
                "joints": [
                    { "assembly_index": 1, "name": "j1", "domain": "body" },
                    { "assembly_index": 0, "name": "j0", "domain": "body" }
                ]
            }),
        ),
        (
            "missing-domain.json",
            serde_json::json!({
                "joints": [
                    { "assembly_index": 0, "name": "j0" }
                ]
            }),
        ),
        (
            "duplicate-name.json",
            serde_json::json!({
                "joints": [
                    { "assembly_index": 0, "name": "j0", "domain": "body" },
                    { "assembly_index": 1, "name": "j0", "domain": "gimbal", "role": "yaw" }
                ]
            }),
        ),
        (
            "partial-index.json",
            serde_json::json!({
                "joints": [
                    { "assembly_index": 0, "name": "j0", "domain": "body" },
                    { "name": "j1", "domain": "body" }
                ]
            }),
        ),
        (
            "action-joints-only.json",
            serde_json::json!({
                "action_joints": ["j0", "j1"]
            }),
        ),
    ];
    for (fname, payload) in bad_cases {
        let bad_path = dir.path().join(fname);
        fs::write(&bad_path, serde_json::to_string(&payload).unwrap()).expect("write bad topo");
        assert!(
            RobotTopology::load(Some(&bad_path), None).is_err(),
            "R1-X03: {fname} must fail closed"
        );
    }

    let (estop_app, _estop_peer) =
        onboard_hardware_sdk::transport::SeqPacketStream::pair().expect("pair");
    // HTTP manual jog fails closed with 409 untrusted_topology when --topology is absent!
    let ctx = AppContext::build(AppContextConfig {
        instance_id: "inst-untrusted".into(),
        estop: DirectEStopClient::from_stream(estop_app).expect("estop"),
        control_socket: None,
        expected_core_uid: None,
        media_socket: None,
        expected_media_uid: None,
        relay_socket: None,
        active_release_path: None,
        skill_catalog: None,
        topology: untrusted,
        robot_preview: None,
        recordings_dir: dir.path().join("rec"),
        voice_config: VoiceSessionConfig::default(),
        scene: SceneGateway::disabled(),
        read_only: false,
    });
    let addr = spawn_server(ctx).await;
    let body = r#"{"joint":"joint_0","target_rad":0.1}"#;
    let resp = raw_http(
        addr,
        &format!(
            "POST /api/control/manual/jog HTTP/1.1\r\nHost: {addr}\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{body}",
            body.len()
        ),
    )
    .await;
    assert!(
        resp.starts_with("HTTP/1.1 409") && resp.contains("untrusted_topology"),
        "expected 409 untrusted_topology, got: {resp}"
    );
    let r_bad_gimbal = raw_http(
        addr,
        &format!(
            "POST /api/control/gimbal HTTP/1.1\r\nHost: {addr}\r\nContent-Type: application/json\r\nContent-Length: 29\r\nConnection: close\r\n\r\n{{\"cmd\":\"move\",\"yaw_deg\":12.5}}"
        ),
    )
    .await;
    assert!(
        r_bad_gimbal.starts_with("HTTP/1.1 409") && r_bad_gimbal.contains("untrusted_topology"),
        "R3-01: gimbal move without trusted topology must fail closed with 409 untrusted_topology, got: {r_bad_gimbal}"
    );
}

#[test]
fn wave0_skill_start_delegates_policy_domain_admission_to_robot_core() {
    let catalog = Arc::new(build_sim_only_catalog());
    let recorder = Arc::new(RecorderHandle::new());
    let core = CorePort::new(None, None);
    let safety_core = core.new_independent();
    let sampler = Arc::new(TelemetrySampler::new(core.clone(), recorder));
    let (estop_app, _estop_peer) =
        onboard_hardware_sdk::transport::SeqPacketStream::pair().expect("pair");
    let estop = Arc::new(DirectEStopClient::from_stream(estop_app).expect("estop"));
    let topo = Arc::new(skill_fixture::test_topology());

    // `robot-core` is the single authoritative policy-domain admission gate; `robot-app` does not
    // duplicate board_motion_allowed rejection at ingress and reaches the core-unavailable check.
    let exec = TaskExecutor::new(
        core,
        safety_core,
        sampler,
        estop,
        Arc::new(onboard_robot_app::safety::authority::AuthorityGate::new()),
        topo,
        Arc::new(SceneGateway::disabled()),
        Some(catalog),
        false,
    );
    let err = exec
        .freeze_skill_start_at_ingress("sim_only_walk")
        .err()
        .expect("no mock core");
    assert_eq!(err.status(), StatusCode::SERVICE_UNAVAILABLE);
}

#[tokio::test]
async fn wave0_gimbal_feedback_semantics_h264_preview_and_console_instance_mismatch() {
    let dir = TempDir::new().expect("tmp");
    let core_sock = dir.path().join("control.sock");
    let media_sock = dir.path().join("hal-media.sock");
    let core_listener = std::os::unix::net::UnixListener::bind(&core_sock).expect("bind core");
    let media_listener = SeqPacketListener::bind(&media_sock, 0o600).expect("bind media");

    let stop_core = Arc::new(AtomicBool::new(false));
    let stop_core_srv = Arc::clone(&stop_core);
    let _ = core_listener.set_nonblocking(true);
    let core_srv = std::thread::spawn(move || {
        while !stop_core_srv.load(Ordering::Acquire) {
            let mut stream = match core_listener.accept() {
                Ok((s, _)) => s,
                Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                    std::thread::sleep(Duration::from_millis(5));
                    continue;
                }
                Err(_) => break,
            };
            let _ = stream.set_read_timeout(Some(Duration::from_millis(200)));
            let Ok(req) = read_frame::<ControlRequest, _>(&mut stream) else {
                continue;
            };
            match req {
                ControlRequest::GetPlatformInfo => {
                    let info = onboard_robot_control_sdk::PlatformInfo {
                        boot_id: 9,
                        hal_boot_id: 9,
                        hal_capabilities: 0,
                        active_release: ActiveRelease {
                            revision: 1,
                            platform_digest: [0x11; 32],
                            catalog_digest: [0x22; 32],
                            approval_digest: [0x33; 32],
                            catalog_generation: 1,
                        },
                        topology_sha256: [0u8; 32],
                        calibration_sha256: [0u8; 32],
                        resolved_limits_sha256: [0u8; 32],
                        control_period_ns: 20_000_000,
                        body_joints: vec![],
                        policies: vec![],
                    };
                    let _ =
                        write_frame(&mut stream, &ControlResponse::PlatformInfo(Box::new(info)));
                }
                _ => {
                    let snap = MotionSnapshot {
                        boot_id: 9,
                        hal_boot_id: 9,
                        connection_epoch: 1,
                        authority_epoch: 1,
                        generation: 1,
                        gimbal_generation: 2,
                        mode: MotionMode::Standby,
                        phase: MotionPhase::Idle,
                        termination_reason: TerminationReason::None,
                        reflex_armed: false,
                        reflex_active: false,
                        reflex_trigger_seq: 0,
                        slot: 42,
                        sampled_at_ns: monotonic_ns(),
                        active_policy_id: None,
                        safety: DeviceGuardSnapshot::default(),
                        joint_valid_mask: 0b11,
                        joint_position_invalid_mask: 0,
                        joint_torque_on_mask: 0,
                        joint_fault_mask: 0,
                        joint_position_rad: [0.0; MAX_BODY_JOINTS],
                        joint_velocity_rad_per_s: [0.0; MAX_BODY_JOINTS],
                        joint_raw_position_word: [0; MAX_BODY_JOINTS],
                        gimbal_position_rad: [0.25, 0.0, 0.0],
                        gimbal_commanded_rad: [0.25, 0.35, 0.0],
                        gimbal_uncertainty_rad: [0.01, 0.15, 0.0],
                        gimbal_run_state: onboard_hardware_sdk::hal_rt::GimbalRunState::Fault,
                        gimbal_stop_confirmed: false,
                        gimbal_sample_ns: monotonic_ns().saturating_sub(150_000_000),
                        gimbal_valid_mask: 0b001,
                        gimbal_fault_code: 29,
                        gimbal_calibrated_mask: 0,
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
                        ready_off: false,
                    };
                    let _ = write_frame(&mut stream, &ControlResponse::Snapshot(Box::new(snap)));
                }
            }
        }
    });

    let h264_bytes = vec![0x00, 0x00, 0x00, 0x01, 0x67];
    let media_srv = std::thread::spawn(move || {
        let stream = media_listener.accept().expect("accept media");
        let _ = stream.set_read_timeout(Some(Duration::from_secs(3)));
        let mut ch = HalMediaChannel::new(stream);
        let HalMediaFrame::HelloReq(hello) = ch.recv_frame().expect("hello") else {
            panic!("expected HelloReq");
        };
        ch.send_frame(&HalMediaFrame::HelloResp(MediaHelloResp {
            protocol_version: HAL_MEDIA_PROTOCOL_VERSION,
            client_boot_id: hello.client_boot_id,
            outcome: MediaHelloOutcome::Accepted(MediaSessionBinding {
                media_boot_id: 11,
                connection_epoch: 1,
                capabilities: MEDIA_CAP_VIDEO_H264,
                platform_digest: hello.platform_digest,
            }),
        }))
        .expect("hello resp");
        let mut seq = 1u64;
        while let Ok(frame) = ch.recv_frame() {
            if let HalMediaFrame::SetCapturePolicy(pol) = frame {
                if ch
                    .send_frame(&HalMediaFrame::CapturePolicyAck(CapturePolicyAck {
                        capture_gen: pol.capture_gen,
                        purpose_mask: pol.purpose_mask,
                        outcome: CapturePolicyOutcome::Applied,
                    }))
                    .is_err()
                {
                    break;
                }
                if pol.purpose_mask != 0 {
                    let hdr = MediaFrameHeader::video(
                        pol.capture_gen,
                        seq,
                        monotonic_ns(),
                        MEDIA_CODEC_H264,
                        1280,
                        720,
                        h264_bytes.len() as u32,
                    )
                    .expect("video hdr");
                    seq += 1;
                    if ch.send_media_frame(&hdr, &h264_bytes).is_err() {
                        break;
                    }
                }
            }
        }
    });

    let ctx = AppContext::build(AppContextConfig {
        instance_id: "inst-live-v060".into(),
        estop: DirectEStopClient::disconnected(None),
        control_socket: Some(core_sock),
        expected_core_uid: None,
        media_socket: Some(media_sock),
        expected_media_uid: None,
        relay_socket: None,
        active_release_path: None,
        skill_catalog: None,
        topology: skill_fixture::test_topology_with_body(vec!["j0".into(), "j1".into()]),
        robot_preview: None,
        recordings_dir: dir.path().join("rec"),
        voice_config: VoiceSessionConfig::default(),
        scene: SceneGateway::disabled(),
        read_only: false,
    });

    // 1. Prime sampler & media cache, then
    //    verify non-blocking snapshot preserves exact gimbal_valid_mask, independent staleness,
    //    2-joint count, and topology SSOT without top-level duplicates!
    let _ = ctx.sampler.refresh();
    ctx.media
        .refresh_capabilities_and_health(ctx.resolved_platform_digest());
    let snap_json = build_sse_snapshot_json(&ctx);
    assert!(snap_json.get("control_hz").is_none());
    assert!(snap_json.get("gimbal_axes").is_none());
    assert!(snap_json.get("gimbal_axis_joints").is_none());
    assert_eq!(snap_json["topology"]["control_hz"], 50);
    assert!(snap_json["topology"]["gimbal_axes"].is_array());
    assert_eq!(snap_json["joints"].as_array().unwrap().len(), 2);
    assert_eq!(snap_json["joint_valid_mask"], 0b11);
    assert_eq!(snap_json["stale"], false);
    assert_eq!(snap_json["gimbal"]["stale"], true);
    assert!(snap_json["gimbal"]["sample_ns"].as_u64().unwrap() > 0);
    assert_eq!(snap_json["gimbal"]["valid_mask"], 1);
    assert_eq!(snap_json["gimbal"]["fault_code"], 29);
    assert_eq!(snap_json["gimbal"]["run_state"], "fault");
    assert_eq!(
        snap_json["gimbal"]["axis_modes"],
        serde_json::json!(["measured", "command_only", "unknown"])
    );

    // Enable web_preview stream on MediaService so H.264 frames are authorized.
    ctx.media
        .update_streams([0x11; 32], true, false, false, false, false);

    let addr = spawn_server(Arc::clone(&ctx)).await;

    // 2. `/api/media/camera` returns honest 204 + X-Camera-Format: H264 for preview worker,
    //    while `/api/media/camera/snapshot` still fails closed with 415 unsupported_snapshot_codec!
    let r_preview = raw_http(
        addr,
        &format!("GET /api/media/camera HTTP/1.1\r\nHost: {addr}\r\nConnection: close\r\n\r\n"),
    )
    .await;
    assert!(
        r_preview.starts_with("HTTP/1.1 204")
            && r_preview
                .to_ascii_lowercase()
                .contains("x-camera-format: h264")
            && r_preview
                .to_ascii_lowercase()
                .contains("x-camera-width: 1280"),
        "expected 204 H264 preview headers, got: {r_preview}"
    );
    let r_snap = raw_http(
        addr,
        &format!(
            "GET /api/media/camera/snapshot HTTP/1.1\r\nHost: {addr}\r\nConnection: close\r\n\r\n"
        ),
    )
    .await;
    assert!(
        r_snap.starts_with("HTTP/1.1 415") && r_snap.contains("unsupported_snapshot_codec"),
        "expected 415 on snapshot endpoint for H264, got: {r_snap}"
    );

    // 3. Stale X-Console-Instance emits X-Console-Changed: true, and SSE emits console_changed: true!
    let r_stale_http = raw_http(
        addr,
        &format!(
            "GET /api/skills/catalog HTTP/1.1\r\nHost: {addr}\r\nX-Console-Instance: old-instance\r\nConnection: close\r\n\r\n"
        ),
    )
    .await;
    assert!(
        r_stale_http
            .to_ascii_lowercase()
            .contains("x-console-changed: true"),
        "missing X-Console-Changed header: {r_stale_http}"
    );
    let r_stale_sse = raw_http(
        addr,
        &format!(
            "GET /api/events?instance=old-instance HTTP/1.1\r\nHost: {addr}\r\nConnection: close\r\n\r\n"
        ),
    )
    .await;
    assert!(
        r_stale_sse.contains(r#""console_changed":true"#),
        "missing SSE console_changed payload: {r_stale_sse}"
    );

    drop(ctx);
    stop_core.store(true, Ordering::Release);
    let _ = core_srv.join();
    let _ = media_srv.join();
}
