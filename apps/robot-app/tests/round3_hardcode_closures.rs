// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Round 3 Hardcode Elimination regression tests covering `R3-01`..`R3-17`.

#[path = "common/mod.rs"]
mod skill_fixture;

use std::{
    fs,
    net::SocketAddr,
    os::unix::net::UnixListener as StdUnixListener,
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, AtomicU64, Ordering},
    },
    time::Duration,
};

use hyper::{server::conn::http1, service::service_fn};
use hyper_util::rt::TokioIo;
use onboard_hardware_sdk::{
    clock::monotonic_ns,
    hal_media::{
        CapturePolicyAck, CapturePolicyOutcome, HAL_MEDIA_PROTOCOL_VERSION, HalMediaChannel,
        HalMediaFrame, MEDIA_CAP_VIDEO_MJPG, MEDIA_CODEC_MJPEG, MediaFrameHeader,
        MediaHelloOutcome, MediaHelloResp, MediaSessionBinding,
    },
    hal_rt::{DeviceGuardSnapshot, GimbalRunState, MAX_BODY_JOINTS, MAX_GIMBAL_AXES},
    release::{ActiveRelease, persist_active_release},
    transport::{SeqPacketListener, SeqPacketStream},
};
use onboard_realtime_wire::{
    FRAME_CLIENT_JSON, FRAME_SERVER_JSON, STREAM_MAX_FRAME_BYTES, STREAM_VERSION,
    StreamFrameDecoder, encode_stream_header,
};
use onboard_robot_control_sdk::{
    ControlRequest, ControlResponse, GimbalCommandKind, MotionMode, MotionPhase, MotionSnapshot,
    PlatformInfo, TerminationReason, read_frame, write_frame,
};
use onboard_skill_sdk::{ExecutionModel, StopBehaviorKind};
use serde_json::{Value, json};
use tempfile::TempDir;
use tokio::{
    io::{AsyncReadExt, AsyncWriteExt},
    net::{TcpListener, TcpStream, UnixListener, UnixStream},
};
use tokio_tungstenite::tungstenite::protocol::Role;

use onboard_robot_app::{
    agent::{build_capabilities_payload, spawn_agent_uds_server},
    bootstrap::{AppContext, AppContextConfig},
    ingress::routes,
    media::{MediaStreamPatch, RobotPreview},
    motion::{gimbal_axis_modes, gimbal_axis_observations, gimbal_state_quality},
    ports::{GimbalAxisSpec, JointLimit, RobotTopology},
    safety::estop::DirectEStopClient,
    simulation::SceneGateway,
    tasks::{
        MANUAL_GAIN_SCALE_DEFAULT, MANUAL_GAIN_SCALE_MAX, MANUAL_GAIN_SCALE_MIN,
        SkillInterfaceSummary, VoiceSkillSummary, validate_manual_gain_scale,
    },
    voice::{
        SessionUpdateOptions, UpstreamRealtimeError, VOICE_CONFIRM_MIN_WINDOW,
        VOICE_CONFIRM_PERIOD_MULT, VoiceSessionConfig, build_dynamic_instructions,
        build_dynamic_session_update, classify_upstream_realtime_error, compile_voice_tools,
        encode_vision_append_event, waypoint_dispatch_timeout_for_period_ns,
    },
};

fn armed_estop() -> (DirectEStopClient, SeqPacketStream) {
    let (app_end, peer) = SeqPacketStream::pair().expect("seqpacket pair");
    (
        DirectEStopClient::from_stream(app_end).expect("estop"),
        peer,
    )
}

fn base_snapshot() -> MotionSnapshot {
    MotionSnapshot {
        boot_id: 0xAA,
        hal_boot_id: 0xBB,
        connection_epoch: 1,
        authority_epoch: 1,
        generation: 1,
        gimbal_generation: 1,
        mode: MotionMode::Standby,
        phase: MotionPhase::Idle,
        termination_reason: TerminationReason::None,
        reflex_armed: false,
        reflex_active: false,
        reflex_trigger_seq: 0,
        slot: 1,
        sampled_at_ns: monotonic_ns(),
        active_policy_id: None,
        safety: DeviceGuardSnapshot::default(),
        joint_valid_mask: 0,
        joint_position_invalid_mask: 0,
        joint_torque_on_mask: 0,
        joint_fault_mask: 0,
        joint_position_rad: [0.0; MAX_BODY_JOINTS],
        joint_velocity_rad_per_s: [0.0; MAX_BODY_JOINTS],
        joint_raw_position_word: [0; MAX_BODY_JOINTS],
        gimbal_position_rad: [0.0; MAX_GIMBAL_AXES],
        gimbal_commanded_rad: [0.0; MAX_GIMBAL_AXES],
        gimbal_uncertainty_rad: [0.0; MAX_GIMBAL_AXES],
        gimbal_run_state: GimbalRunState::Running,
        gimbal_stop_confirmed: false,
        gimbal_sample_ns: monotonic_ns(),
        gimbal_valid_mask: 0b111,
        gimbal_fault_code: 0,
        gimbal_calibrated_mask: 0b111,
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

async fn spawn_http(ctx: Arc<AppContext>) -> SocketAddr {
    let listener = TcpListener::bind("127.0.0.1:0").await.expect("bind");
    let addr = listener.local_addr().expect("addr");
    tokio::spawn(async move {
        while let Ok((stream, peer_addr)) = listener.accept().await {
            let c = Arc::clone(&ctx);
            tokio::spawn(async move {
                let io = TokioIo::new(stream);
                let svc =
                    service_fn(move |req| routes::handle_http(Arc::clone(&c), req, peer_addr));
                let _ = http1::Builder::new()
                    .serve_connection(io, svc)
                    .with_upgrades()
                    .await;
            });
        }
    });
    addr
}

async fn post_json_raw(addr: SocketAddr, path: &str, body: &str) -> String {
    let mut stream = TcpStream::connect(addr).await.expect("connect");
    let raw = format!(
        "POST {path} HTTP/1.1\r\nHost: {addr}\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{body}",
        body.len()
    );
    stream.write_all(raw.as_bytes()).await.expect("write");
    let mut buf = Vec::new();
    stream.read_to_end(&mut buf).await.expect("read");
    String::from_utf8_lossy(&buf).into_owned()
}

#[tokio::test]
async fn r3_01_gimbal_http_resolves_declared_axes_rejects_undeclared_and_keeps_stop_reachable() {
    let dir = TempDir::new().expect("tempdir");
    let core_sock = dir.path().join("core.sock");
    let listener = StdUnixListener::bind(&core_sock).expect("bind core");
    listener.set_nonblocking(true).expect("nb");
    let stop_flag = Arc::new(AtomicBool::new(false));
    let stop_srv = Arc::clone(&stop_flag);
    let stop_count = Arc::new(AtomicU64::new(0));
    let stop_c = Arc::clone(&stop_count);
    let last_move = Arc::new(Mutex::new(None::<[f32; MAX_GIMBAL_AXES]>));
    let move_c = Arc::clone(&last_move);

    let srv = std::thread::spawn(move || {
        while !stop_srv.load(Ordering::Acquire) {
            match listener.accept() {
                Ok((mut s, _)) => {
                    let _ = s.set_read_timeout(Some(Duration::from_millis(50)));
                    let st = Arc::clone(&stop_srv);
                    let sc = Arc::clone(&stop_c);
                    let mc = Arc::clone(&move_c);
                    std::thread::spawn(move || {
                        while !st.load(Ordering::Acquire) {
                            match read_frame::<ControlRequest, _>(&mut s).map(|r| match r {
                                ControlRequest::Fenced { request, .. } => *request,
                                other => other,
                            }) {
                                Ok(ControlRequest::GetPlatformInfo) => {
                                    let info = PlatformInfo {
                                        boot_id: 0xAA,
                                        hal_boot_id: 0xBB,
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
                                    };
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::PlatformInfo(Box::new(info)),
                                    );
                                }
                                Ok(ControlRequest::GetSnapshot) => {
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Snapshot(Box::new(base_snapshot())),
                                    );
                                }
                                Ok(ControlRequest::GimbalControl(spec)) => {
                                    if spec.cmd == GimbalCommandKind::Stop {
                                        sc.fetch_add(1, Ordering::AcqRel);
                                    } else if spec.cmd == GimbalCommandKind::Move {
                                        *mc.lock().unwrap() = Some(spec.target_rad);
                                    }
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::GimbalAccepted {
                                            gimbal_generation: 2,
                                        },
                                    );
                                }
                                Ok(_) => {
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Accepted { generation: 1 },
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

    // 1. Trusted topology with ZERO gimbal axes: Move rejected (409), Stop stays reachable (200).
    let (estop_no_g, _peer1) = armed_estop();
    let no_gimbal = RobotTopology {
        trusted: true,
        body_joint_names: vec!["j0".into()],
        body_limits: vec![Some(JointLimit {
            min_rad: -1.0,
            max_rad: 1.0,
        })],
        gimbal_axes: [None, None, None],
        control_hz: 50,
        topology_sha256: None,
        limits_sha256: None,
        electrical_limits: None,
    };
    let ctx_no_g = AppContext::build(AppContextConfig {
        instance_id: "r3-01-no-gimbal".into(),
        estop: estop_no_g,
        control_socket: Some(core_sock.clone()),
        expected_core_uid: None,
        media_socket: None,
        expected_media_uid: None,
        relay_socket: None,
        active_release_path: None,
        skill_catalog: None,
        topology: no_gimbal,
        robot_preview: None,
        recordings_dir: dir.path().join("rec1"),
        voice_config: VoiceSessionConfig::default(),
        scene: SceneGateway::disabled(),
        read_only: false,
    });
    let addr1 = spawn_http(ctx_no_g).await;
    let r_move_nog = post_json_raw(
        addr1,
        "/api/control/gimbal",
        r#"{"cmd":"move","yaw_deg":5.0}"#,
    )
    .await;
    assert!(
        r_move_nog.starts_with("HTTP/1.1 409") && r_move_nog.contains("gimbal_not_configured"),
        "Move without declared gimbal axes must fail closed, got: {r_move_nog}"
    );
    let r_stop_nog = post_json_raw(addr1, "/api/control/gimbal", r#"{"cmd":"stop"}"#).await;
    assert!(
        r_stop_nog.starts_with("HTTP/1.1 200"),
        "Unconditional Stop must stay reachable without gimbal topology, got: {r_stop_nog}"
    );
    assert_eq!(stop_count.load(Ordering::Acquire), 1);

    // 2. Trusted 2-axis topology (yaw + pitch only): rejects undeclared roll_deg & missing pitch_deg,
    //    accepts yaw_deg + pitch_deg and writes exact slots [0, 1] with slot 2 = 0.0.
    let (estop_2ax, _peer2) = armed_estop();
    let two_axis = RobotTopology {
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
    };
    let ctx_2ax = AppContext::build(AppContextConfig {
        instance_id: "r3-01-two-axis".into(),
        estop: estop_2ax,
        control_socket: Some(core_sock),
        expected_core_uid: None,
        media_socket: None,
        expected_media_uid: None,
        relay_socket: None,
        active_release_path: None,
        skill_catalog: None,
        topology: two_axis,
        robot_preview: None,
        recordings_dir: dir.path().join("rec2"),
        voice_config: VoiceSessionConfig::default(),
        scene: SceneGateway::disabled(),
        read_only: false,
    });
    let addr2 = spawn_http(ctx_2ax).await;

    let r_undecl = post_json_raw(
        addr2,
        "/api/control/gimbal",
        r#"{"cmd":"move","yaw_deg":5.0,"pitch_deg":5.0,"roll_deg":1.0}"#,
    )
    .await;
    assert!(
        r_undecl.starts_with("HTTP/1.1 400") && r_undecl.contains("undeclared_gimbal_axis"),
        "Undeclared roll_deg must be rejected, got: {r_undecl}"
    );

    // Partial-axis HTTP moves (`yaw_deg` or `targets_deg: { yaw }`) share `resolve_gimbal_target_rad`
    // and resolve omitted pitch cleanly from fresh live telemetry (`0.0 rad`).
    let r_partial = post_json_raw(
        addr2,
        "/api/control/gimbal",
        r#"{"cmd":"move","yaw_deg":5.0}"#,
    )
    .await;
    assert!(
        r_partial.starts_with("HTTP/1.1 200"),
        "Partial-axis move with fresh gimbal telemetry must succeed, got: {r_partial}"
    );
    let sent_partial = last_move.lock().unwrap().expect("captured partial move");
    assert!((sent_partial[0] - 5.0f32.to_radians()).abs() < 1e-5);
    assert!((sent_partial[1] - 0.0).abs() < 1e-5);

    let r_partial_map = post_json_raw(
        addr2,
        "/api/control/gimbal",
        r#"{"cmd":"move","targets_deg":{"yaw":6.0}}"#,
    )
    .await;
    assert!(
        r_partial_map.starts_with("HTTP/1.1 200"),
        "Partial-axis targets_deg map must succeed, got: {r_partial_map}"
    );
    let sent_map = last_move.lock().unwrap().expect("captured map move");
    assert!((sent_map[0] - 6.0f32.to_radians()).abs() < 1e-5);
    assert!((sent_map[1] - 0.0).abs() < 1e-5);

    // Legacy positional array payload is purged and MUST be rejected with 400 Bad Request.
    let r_array = post_json_raw(
        addr2,
        "/api/control/gimbal",
        r#"{"cmd":"move","targets_deg":[8.0,-4.0]}"#,
    )
    .await;
    assert!(
        r_array.starts_with("HTTP/1.1 400"),
        "Purged positional targets_deg array must fail with 400, got: {r_array}"
    );
    // Canonical named targets_deg map with all declared axes succeeds.
    let r_full_map = post_json_raw(
        addr2,
        "/api/control/gimbal",
        r#"{"cmd":"move","targets_deg":{"yaw":8.0,"pitch":-4.0}}"#,
    )
    .await;
    assert!(
        r_full_map.starts_with("HTTP/1.1 200"),
        "Canonical named targets_deg map must succeed, got: {r_full_map}"
    );
    let sent_full = last_move.lock().unwrap().expect("captured full map move");
    assert!((sent_full[0] - 8.0f32.to_radians()).abs() < 1e-5);
    assert!((sent_full[1] - (-4.0f32).to_radians()).abs() < 1e-5);

    let r_ok = post_json_raw(
        addr2,
        "/api/control/gimbal",
        r#"{"cmd":"move","yaw_deg":10.0,"pitch_deg":-5.0}"#,
    )
    .await;
    assert!(
        r_ok.starts_with("HTTP/1.1 200"),
        "Valid declared 2-axis move must succeed, got: {r_ok}"
    );
    let sent = last_move.lock().unwrap().expect("captured gimbal move");
    assert!((sent[0] - 10.0f32.to_radians()).abs() < 1e-5);
    assert!((sent[1] - (-5.0f32).to_radians()).abs() < 1e-5);
    assert_eq!(sent[2], 0.0);

    // 3. R3-11: Manual body jog rejects kp_scale > MANUAL_GAIN_SCALE_MAX via shared policy.
    let r_bad_gain = post_json_raw(
        addr2,
        "/api/control/manual/jog",
        r#"{"joint":"j0","target_rad":0.1,"kp_scale":1.5}"#,
    )
    .await;
    assert!(
        r_bad_gain.starts_with("HTTP/1.1 400") && r_bad_gain.contains("invalid_gain_scale"),
        "R3-11: kp_scale > 1.0 must be rejected across HTTP ingress, got: {r_bad_gain}"
    );

    stop_flag.store(true, Ordering::Release);
    let _ = srv.join();
}

#[test]
fn r3_02_03_04_08_capabilities_kinematics_camera_mount_and_gimbal_obs() {
    let dir = TempDir::new().expect("tempdir");
    fs::create_dir_all(dir.path().join("urdf")).unwrap();
    fs::create_dir_all(dir.path().join("meshes")).unwrap();
    fs::write(
        dir.path().join("urdf/robot.urdf"),
        br#"<robot name="r">
          <joint name="mapped_urdf_j0" type="continuous">
            <parent link="base"/>
            <child link="link0"/>
            <origin xyz="0 0 0" rpy="0 0 0"/>
            <axis xyz="0 0 1"/>
          </joint>
          <joint name="front_sensor_mount" type="fixed">
            <parent link="head_link"/>
            <child link="rgb_optical_link"/>
            <origin xyz="0.05 0.0 0.01" rpy="0 0 0"/>
          </joint>
          <joint name="heuristic_camera_joint" type="fixed">
            <parent link="wrong_link"/>
            <child link="wrong_camera_link"/>
            <origin xyz="9 9 9" rpy="0 0 0"/>
          </joint>
        </robot>"#,
    )
    .unwrap();
    fs::write(dir.path().join("meshes/part.stl"), b"mesh").unwrap();
    let manifest_path = dir.path().join("robot-preview.json");
    fs::write(
        &manifest_path,
        serde_json::to_string(&json!({
            "urdf": "urdf/robot.urdf",
            "meshes": ["meshes/part.stl"],
            "binding": "test-r3",
            "joints": {
                "j0": { "name": "mapped_urdf_j0", "direction": -1, "offset_rad": 0.25 }
            },
            "camera_mount": {
                "joint_name": "front_sensor_mount",
                "optical_frame": "+Z_forward_+X_right_+Y_down"
            }
        }))
        .unwrap(),
    )
    .unwrap();
    let preview = RobotPreview::open(&manifest_path).expect("open preview");

    let topo = RobotTopology {
        trusted: true,
        body_joint_names: vec!["j0".into(), "j1_unmapped".into()],
        body_limits: vec![
            Some(JointLimit {
                min_rad: -1.0,
                max_rad: 1.0,
            }),
            Some(JointLimit {
                min_rad: -1.0,
                max_rad: 1.0,
            }),
        ],
        gimbal_axes: [
            Some(GimbalAxisSpec {
                name: "g_yaw".into(),
                role: "yaw".into(),
                min_rad: Some(-0.5),
                max_rad: Some(0.5),
            }),
            None,
            None,
        ],
        control_hz: 50,
        topology_sha256: None,
        limits_sha256: None,
        electrical_limits: None,
    };
    let catalog = skill_fixture::build_skill_catalog(
        &[skill_fixture::SkillFixtureSpec::qualified_walk(
            "cont_skill",
            "Continuous Skill",
        )],
        1,
    );
    let (estop, _peer) = armed_estop();
    let ctx = AppContext::build(AppContextConfig {
        instance_id: "r3-caps".into(),
        estop,
        control_socket: None,
        expected_core_uid: None,
        media_socket: None,
        expected_media_uid: None,
        relay_socket: None,
        active_release_path: None,
        skill_catalog: Some(catalog),
        topology: topo.clone(),
        robot_preview: Some(Arc::new(preview)),
        recordings_dir: dir.path().join("rec"),
        voice_config: VoiceSessionConfig::default(),
        scene: SceneGateway::disabled(),
        read_only: false,
    });

    let (_rev, caps) = build_capabilities_payload(&ctx.agent_server_deps(), None);

    // R3-02: Explicit manifest camera_mount takes precedence over URDF heuristic.
    assert_eq!(caps["camera_mount"]["source"], "manifest");
    assert_eq!(
        caps["camera_mount"]["mount"]["joint_name"],
        "front_sensor_mount"
    );
    assert_eq!(caps["camera_mount"]["mount"]["parent_link"], "head_link");
    assert_eq!(
        caps["camera_mount"]["mount"]["optical_frame"],
        "+Z_forward_+X_right_+Y_down"
    );

    // R3-03: Mapped joint is calibrated; unmapped joints emit null + kinematics_known=false.
    let joints = caps["kinematics"]["joints"].as_array().unwrap();
    let j0 = joints.iter().find(|j| j["name"] == "j0").unwrap();
    assert_eq!(j0["kinematics_known"], json!(true));
    assert_eq!(j0["direction"], json!(-1));
    assert_eq!(j0["offset_rad"], json!(0.25));
    assert_eq!(j0["type"], json!("continuous"));

    let j1 = joints.iter().find(|j| j["name"] == "j1_unmapped").unwrap();
    assert_eq!(j1["kinematics_known"], json!(false));
    assert_eq!(j1["direction"], Value::Null);
    assert_eq!(j1["offset_rad"], Value::Null);
    assert_eq!(j1["type"], Value::Null);
    assert_eq!(j1["urdf_joint"], Value::Null);

    let g_yaw = joints.iter().find(|j| j["name"] == "g_yaw").unwrap();
    assert_eq!(g_yaw["kinematics_known"], json!(false));
    assert_eq!(g_yaw["direction"], Value::Null);
    assert_eq!(g_yaw["offset_rad"], Value::Null);
    assert_eq!(g_yaw["type"], Value::Null);

    // R3-08: Agent tool descriptions stay neutral (zero locomotion / standing HoldSettled bias).
    let tools_text = caps["tools"].to_string();
    assert!(
        !tools_text.contains("locomotion") && !tools_text.contains("standing HoldSettled"),
        "R3-08: tool descriptions must stay neutral, got: {tools_text}"
    );
    assert!(tools_text.contains("hold_settled"));

    // R3-04: gimbal_state_quality aggregates strictly over declared axes ("unknown" when empty).
    let snap = base_snapshot();
    let obs = gimbal_axis_observations(0b001, &[0.1, 0.0, 0.0], &[0.0; 3], &[0.0; 3]);
    assert_eq!(
        gimbal_axis_modes(0b001, &[0.1, 0.0, 0.0], &[0.0; 3], &[0.0; 3]),
        ["measured", "unknown", "unknown"]
    );
    let empty_gimbal_topo = RobotTopology::untrusted_empty();
    assert_eq!(
        gimbal_state_quality(&empty_gimbal_topo, &snap, false, &obs),
        "unknown",
        "R3-04: no declared gimbal axes must yield unknown, never measured"
    );
    let pitch_only_topo = RobotTopology {
        gimbal_axes: [
            None,
            Some(GimbalAxisSpec {
                name: "head_pitch".into(),
                role: "pitch".into(),
                min_rad: None,
                max_rad: None,
            }),
            None,
        ],
        ..topo
    };
    assert_eq!(
        gimbal_state_quality(&pitch_only_topo, &snap, false, &obs),
        "unknown",
        "R3-04: measured undeclared slot 0 must not mark pitch-only topology as measured"
    );
}

#[tokio::test]
async fn r3_05_camera_jpeg_omits_skew_header_when_body_sample_ns_is_zero() {
    let dir = TempDir::new().expect("tempdir");
    let media_sock = dir.path().join("media.sock");
    let agent_sock = dir.path().join("agent.sock");
    let media_listener = SeqPacketListener::bind(&media_sock, 0o600).expect("bind media");
    let jpeg_bytes = vec![0xFF, 0xD8, 0xFF, 0xE0, 0x00, 0x10, 0xFF, 0xD9];

    let jpeg_srv = jpeg_bytes.clone();
    std::thread::spawn(move || {
        let Ok(stream) = media_listener.accept() else {
            return;
        };
        let mut chan = HalMediaChannel::new(stream);
        let Ok(HalMediaFrame::HelloReq(req)) = chan.recv_frame() else {
            return;
        };
        let _ = chan.send_frame(&HalMediaFrame::HelloResp(MediaHelloResp {
            protocol_version: HAL_MEDIA_PROTOCOL_VERSION,
            client_boot_id: req.client_boot_id,
            outcome: MediaHelloOutcome::Accepted(MediaSessionBinding {
                media_boot_id: 1,
                connection_epoch: 1,
                capabilities: MEDIA_CAP_VIDEO_MJPG,
                platform_digest: req.platform_digest,
            }),
        }));
        let mut seq = 1u64;
        while let Ok(frame) = chan.recv_frame() {
            if let HalMediaFrame::SetCapturePolicy(pol) = frame {
                let _ = chan.send_frame(&HalMediaFrame::CapturePolicyAck(CapturePolicyAck {
                    capture_gen: pol.capture_gen,
                    purpose_mask: pol.purpose_mask,
                    outcome: CapturePolicyOutcome::Applied,
                }));
                if pol.purpose_mask != 0
                    && let Ok(hdr) = MediaFrameHeader::video(
                        pol.capture_gen,
                        seq,
                        monotonic_ns().saturating_sub(5_000_000),
                        MEDIA_CODEC_MJPEG,
                        64,
                        48,
                        jpeg_srv.len() as u32,
                    )
                {
                    let _ = chan.send_media_frame(&hdr, &jpeg_srv);
                    seq += 1;
                }
            }
        }
    });

    let release_path = dir.path().join("active-release.bin");
    let release = ActiveRelease {
        revision: 1,
        platform_digest: [0x22; 32],
        catalog_digest: [0x33; 32],
        approval_digest: [0x44; 32],
        catalog_generation: 1,
    };
    persist_active_release(&release_path, &release).expect("persist release");

    let (estop, _peer) = armed_estop();
    let ctx = AppContext::build(AppContextConfig {
        instance_id: "r3-05".into(),
        estop,
        control_socket: None,
        expected_core_uid: None,
        media_socket: Some(media_sock),
        expected_media_uid: None,
        relay_socket: None,
        active_release_path: Some(release_path),
        skill_catalog: None,
        topology: skill_fixture::test_topology(),
        robot_preview: None,
        recordings_dir: dir.path().join("rec"),
        voice_config: VoiceSessionConfig::default(),
        scene: SceneGateway::disabled(),
        read_only: false,
    });
    let _ = ctx.media.patch_streams(
        release.platform_digest,
        MediaStreamPatch {
            ai_vision: Some(true),
            ..Default::default()
        },
    );
    spawn_agent_uds_server(ctx.agent_server_deps(), agent_sock.clone(), None).expect("spawn agent");
    tokio::time::sleep(Duration::from_millis(25)).await;

    // Without cached body telemetry (`body_sample_ns == 0`), `X-Skew-Ms` MUST be omitted!
    let mut s = UnixStream::connect(&agent_sock).await.expect("connect uds");
    s.write_all(b"GET /agent/camera.jpg HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n")
        .await
        .expect("write");
    let mut raw = Vec::new();
    s.read_to_end(&mut raw).await.expect("read");
    let head_end = raw
        .windows(4)
        .position(|w| w == b"\r\n\r\n")
        .expect("http headers");
    let headers = String::from_utf8_lossy(&raw[..head_end]).to_ascii_lowercase();
    assert!(headers.starts_with("http/1.1 200"), "got: {headers}");
    assert!(
        !headers.contains("x-skew-ms:"),
        "R3-05: X-Skew-Ms must be omitted when body_sample_ns == 0, got: {headers}"
    );
}

#[test]
fn r3_06_07_10_11_16_17_voice_prompt_contracts_errors_gains_and_vision_framing() {
    // R3-06 & R3-07: Finite-only skill catalog, camera disabled, no pose presets ->
    // prompt MUST NOT mention unregistered `skill_set_input`, `camera_snapshot`, or `reset_pose`!
    let finite_skill = VoiceSkillSummary {
        skill_id: "finite_step".into(),
        display_name: "Finite Step".into(),
        description: "One-shot transition".into(),
        entry_pose: Some("pose_a".into()),
        receiver_skill_id: Some("cont_b".into()),
        interface: SkillInterfaceSummary {
            execution_model: ExecutionModel::FiniteProgram,
            stop_behavior: StopBehaviorKind::CancelOnly,
            supports_set_input: false,
            channels: vec![],
            ..Default::default()
        },
    };
    let topo = skill_fixture::test_topology();
    let cfg = VoiceSessionConfig::default();
    let opts = SessionUpdateOptions {
        ai_vision_enabled: false,
        jpeg_snapshot_supported: false,
        speaker_enabled: true,
        active_skill_id: None,
        available_pose_presets: vec![],
    };
    let tools = compile_voice_tools(std::slice::from_ref(&finite_skill), &topo, &opts, &cfg);
    assert!(tools.iter().all(|t| t["name"] != "skill_set_input"));
    assert!(tools.iter().all(|t| t["name"] != "camera_snapshot"));
    assert!(tools.iter().all(|t| t["name"] != "reset_pose"));

    let instructions =
        build_dynamic_instructions(std::slice::from_ref(&finite_skill), &topo, &opts);
    assert!(
        !instructions.contains("skill_set_input"),
        "R3-06: unregistered skill_set_input leaked into prompt: {instructions}"
    );
    assert!(
        !instructions.contains("camera_snapshot"),
        "R3-06: unregistered camera_snapshot leaked into prompt: {instructions}"
    );
    assert!(
        !instructions.contains("reset_pose"),
        "R3-06: unregistered reset_pose leaked into prompt: {instructions}"
    );
    assert!(instructions.contains("stop: cancel_only"));
    assert!(!instructions.contains("ops:"));

    // R3-07: skill_stop description derived neutrally from stop_behavior.
    let stop_tool = tools.iter().find(|t| t["name"] == "skill_stop").unwrap();
    assert!(
        !stop_tool["description"]
            .as_str()
            .unwrap()
            .contains("stop_behavior is not cancel_only")
    );

    // R3-11: motor_control schema bounds match centralized constants.
    let motor_tool = tools.iter().find(|t| t["name"] == "motor_control").unwrap();
    assert_eq!(
        motor_tool["parameters"]["properties"]["kp_scale"]["minimum"],
        json!(f64::from(MANUAL_GAIN_SCALE_MIN))
    );
    assert_eq!(
        motor_tool["parameters"]["properties"]["kp_scale"]["maximum"],
        json!(f64::from(MANUAL_GAIN_SCALE_MAX))
    );
    assert!(validate_manual_gain_scale(MANUAL_GAIN_SCALE_DEFAULT));
    assert!(!validate_manual_gain_scale(MANUAL_GAIN_SCALE_MAX + 0.01));
    assert!(!validate_manual_gain_scale(-0.01));

    // R3-10: structured upstream error codes classified before legacy prose fallback.
    let structured_img = json!({ "type": "error", "error": { "code": "image_before_audio" } });
    assert_eq!(
        classify_upstream_realtime_error(&structured_img, "localized error"),
        UpstreamRealtimeError::ImageBeforeAudio
    );
    let structured_cid =
        json!({ "type": "error", "error": { "param": "call_id", "call_id": "call_99" } });
    assert_eq!(
        classify_upstream_realtime_error(&structured_cid, "localized error"),
        UpstreamRealtimeError::UnknownFunctionCallId("call_99")
    );
    let legacy_cid = json!({ "type": "error", "error": { "param": "call_id" } });
    assert_eq!(
        classify_upstream_realtime_error(&legacy_cid, "Unknown function call id: call_42."),
        UpstreamRealtimeError::UnknownFunctionCallId("call_42")
    );

    // R3-16: confirmation window derived from effective control period & named constants.
    assert_eq!(
        waypoint_dispatch_timeout_for_period_ns(20_000_000),
        VOICE_CONFIRM_MIN_WINDOW
    );
    assert_eq!(
        waypoint_dispatch_timeout_for_period_ns(50_000_000),
        Duration::from_millis(50 * VOICE_CONFIRM_PERIOD_MULT)
    );

    // R3-17: exact serialized frame size check against STREAM_MAX_FRAME_BYTES.
    let event_id = "event_console_snapshot_image_1";
    let empty_len = encode_vision_append_event(event_id, "").unwrap().len();
    let exact_fit_b64 = "A".repeat(STREAM_MAX_FRAME_BYTES - empty_len);
    let encoded = encode_vision_append_event(event_id, &exact_fit_b64).expect("exact fit");
    assert_eq!(encoded.len(), STREAM_MAX_FRAME_BYTES);
    let one_over_b64 = "A".repeat(STREAM_MAX_FRAME_BYTES - empty_len + 1);
    assert_eq!(
        encode_vision_append_event(event_id, &one_over_b64).unwrap_err(),
        "image_frame_too_large"
    );

    let update = build_dynamic_session_update(&[finite_skill], &topo, &opts, &cfg);
    assert!(
        !update["session"]["instructions"]
            .as_str()
            .unwrap()
            .contains("skill_set_input")
    );
}

#[tokio::test]
async fn r3_09_voice_wait_timeout_reports_observed_state_or_unknown_never_fabricated() {
    let dir = TempDir::new().expect("tempdir");
    let core_sock = dir.path().join("core.sock");
    let relay_sock = dir.path().join("relay.sock");
    let core_listener = StdUnixListener::bind(&core_sock).expect("bind core");
    core_listener.set_nonblocking(true).expect("nb");
    let relay_listener = UnixListener::bind(&relay_sock).expect("bind relay");

    let stale_mode = Arc::new(AtomicBool::new(false));
    let stale_srv = Arc::clone(&stale_mode);
    let stop_flag = Arc::new(AtomicBool::new(false));
    let stop_srv = Arc::clone(&stop_flag);
    let active_gen = Arc::new(AtomicU64::new(1));
    let gen_srv = Arc::clone(&active_gen);

    let core_srv = std::thread::spawn(move || {
        while !stop_srv.load(Ordering::Acquire) {
            match core_listener.accept() {
                Ok((mut s, _)) => {
                    let _ = s.set_read_timeout(Some(Duration::from_millis(50)));
                    let st = Arc::clone(&stop_srv);
                    let sm = Arc::clone(&stale_srv);
                    let gs = Arc::clone(&gen_srv);
                    std::thread::spawn(move || {
                        while !st.load(Ordering::Acquire) {
                            match read_frame::<ControlRequest, _>(&mut s).map(|r| match r {
                                ControlRequest::Fenced { request, .. } => *request,
                                other => other,
                            }) {
                                Ok(ControlRequest::GetPlatformInfo) => {
                                    let info = PlatformInfo {
                                        boot_id: 0xAA,
                                        hal_boot_id: 0xBB,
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
                                    };
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::PlatformInfo(Box::new(info)),
                                    );
                                }
                                Ok(ControlRequest::GetSnapshot) => {
                                    let mut snap = base_snapshot();
                                    snap.mode = MotionMode::Policy;
                                    snap.phase = MotionPhase::Active;
                                    snap.termination_reason = TerminationReason::None;
                                    snap.generation = gs.load(Ordering::Acquire);
                                    snap.active_policy_id = Some("finite_a".into());
                                    if sm.load(Ordering::Acquire) {
                                        snap.sampled_at_ns = 0;
                                    }
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Snapshot(Box::new(snap)),
                                    );
                                }
                                Ok(ControlRequest::StartPolicy { .. }) => {
                                    let next_g = gs.fetch_add(1, Ordering::AcqRel) + 1;
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Accepted { generation: next_g },
                                    );
                                }
                                Ok(_) => {
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Accepted {
                                            generation: gs.load(Ordering::Acquire),
                                        },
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

    let finite_spec =
        skill_fixture::SkillFixtureSpec::finite_transition("finite_a", "Finite A", "pose_a", "b");
    let catalog = skill_fixture::build_skill_catalog(&[finite_spec], 1);
    let (estop, _peer) = armed_estop();
    let ctx = AppContext::build(AppContextConfig {
        instance_id: "r3-09".into(),
        estop,
        control_socket: Some(core_sock),
        expected_core_uid: None,
        media_socket: None,
        expected_media_uid: None,
        relay_socket: Some(relay_sock),
        active_release_path: None,
        skill_catalog: Some(catalog),
        topology: skill_fixture::test_topology(),
        robot_preview: None,
        recordings_dir: dir.path().join("rec"),
        voice_config: VoiceSessionConfig {
            max_wait_for_completion: Duration::from_millis(80),
            ..VoiceSessionConfig::default()
        },
        scene: SceneGateway::disabled(),
        read_only: false,
    });
    let addr = spawn_http(ctx).await;

    let stale_relay = Arc::clone(&stale_mode);
    let (done_tx, done_rx) = tokio::sync::oneshot::channel::<(Value, Value)>();
    tokio::spawn(async move {
        let (mut sock, _) = relay_listener.accept().await.expect("accept");
        let mut ver = [0u8; 8];
        sock.read_exact(&mut ver).await.expect("ver");
        assert_eq!(&ver, STREAM_VERSION);
        let mut dec = StreamFrameDecoder::new();
        let mut buf = [0u8; 8192];
        // Wait for initial session.update
        loop {
            let n = sock.read(&mut buf).await.expect("read");
            dec.push(&buf[..n]);
            let mut got = false;
            while let Some((k, p)) = dec.next_frame().expect("dec") {
                if k == FRAME_CLIENT_JSON
                    && serde_json::from_slice::<Value>(&p)
                        .ok()
                        .and_then(|v| v.get("type").and_then(Value::as_str).map(str::to_owned))
                        .as_deref()
                        == Some("session.update")
                {
                    got = true;
                }
            }
            if got {
                break;
            }
        }
        for ev in [
            json!({ "type": "session.created" }),
            json!({ "type": "session.updated" }),
        ] {
            let bytes = serde_json::to_vec(&ev).unwrap();
            let hdr = encode_stream_header(FRAME_SERVER_JSON, bytes.len()).unwrap();
            sock.write_all(&hdr).await.unwrap();
            sock.write_all(&bytes).await.unwrap();
        }

        // Case 1: Fresh matching snapshot at timeout -> phase="active", termination_reason="none"
        stale_relay.store(false, Ordering::Release);
        for ev in [
            json!({ "type": "input_audio_buffer.committed", "item_id": "t1" }),
            json!({ "type": "response.created", "response": { "id": "r1" } }),
            json!({
                "type": "response.function_call_arguments.done",
                "response_id": "r1",
                "call_id": "c_fresh",
                "name": "skill_start",
                "arguments": "{\"skill_id\":\"finite_a\",\"wait_for_completion\":true}"
            }),
            json!({ "type": "response.done", "response": { "id": "r1", "status": "completed" } }),
        ] {
            let bytes = serde_json::to_vec(&ev).unwrap();
            let hdr = encode_stream_header(FRAME_SERVER_JSON, bytes.len()).unwrap();
            sock.write_all(&hdr).await.unwrap();
            sock.write_all(&bytes).await.unwrap();
        }
        let mut out_fresh = Value::Null;
        while out_fresh.is_null() {
            let n = sock.read(&mut buf).await.unwrap();
            dec.push(&buf[..n]);
            while let Some((k, p)) = dec.next_frame().unwrap() {
                if k == FRAME_CLIENT_JSON
                    && let Ok(v) = serde_json::from_slice::<Value>(&p)
                    && v.pointer("/item/call_id").and_then(Value::as_str) == Some("c_fresh")
                {
                    out_fresh =
                        serde_json::from_str(v.pointer("/item/output").unwrap().as_str().unwrap())
                            .unwrap();
                }
            }
        }

        // Case 2: Stale snapshot (`sampled_at_ns == 0`) at timeout -> phase="unknown", termination_reason="unknown"
        stale_relay.store(true, Ordering::Release);
        for ev in [
            json!({ "type": "input_audio_buffer.committed", "item_id": "t2" }),
            json!({ "type": "response.created", "response": { "id": "r2" } }),
            json!({
                "type": "response.function_call_arguments.done",
                "response_id": "r2",
                "call_id": "c_stale",
                "name": "skill_start",
                "arguments": "{\"skill_id\":\"finite_a\",\"wait_for_completion\":true}"
            }),
            json!({ "type": "response.done", "response": { "id": "r2", "status": "completed" } }),
        ] {
            let bytes = serde_json::to_vec(&ev).unwrap();
            let hdr = encode_stream_header(FRAME_SERVER_JSON, bytes.len()).unwrap();
            sock.write_all(&hdr).await.unwrap();
            sock.write_all(&bytes).await.unwrap();
        }
        let mut out_stale = Value::Null;
        while out_stale.is_null() {
            let n = sock.read(&mut buf).await.unwrap();
            dec.push(&buf[..n]);
            while let Some((k, p)) = dec.next_frame().unwrap() {
                if k == FRAME_CLIENT_JSON
                    && let Ok(v) = serde_json::from_slice::<Value>(&p)
                    && v.pointer("/item/call_id").and_then(Value::as_str) == Some("c_stale")
                {
                    out_stale =
                        serde_json::from_str(v.pointer("/item/output").unwrap().as_str().unwrap())
                            .unwrap();
                }
            }
        }
        let _ = done_tx.send((out_fresh, out_stale));
    });

    // Connect voice WS to drive the session
    let mut tcp = TcpStream::connect(addr).await.expect("connect ws");
    let key = "dGhlIHNhbXBsZSBub25jZQ==";
    let req = format!(
        "GET /api/voice/ws HTTP/1.1\r\nHost: {addr}\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\nOrigin: http://{addr}\r\n\r\n"
    );
    tcp.write_all(req.as_bytes()).await.expect("ws upgrade");
    let mut resp_buf = vec![0u8; 1024];
    let n = tcp.read(&mut resp_buf).await.expect("ws resp");
    assert!(
        String::from_utf8_lossy(&resp_buf[..n]).starts_with("HTTP/1.1 101"),
        "expected 101 Switching Protocols"
    );
    let _ws = tokio_tungstenite::WebSocketStream::from_raw_socket(tcp, Role::Client, None).await;

    let (out_fresh, out_stale) = tokio::time::timeout(Duration::from_secs(5), done_rx)
        .await
        .expect("timeout waiting for voice outcomes")
        .expect("recv");

    assert_eq!(out_fresh["completed"], json!(false));
    assert_eq!(out_fresh["timed_out"], json!(true));
    assert_eq!(out_fresh["phase"], json!("active"));
    assert_eq!(
        out_fresh["termination_reason"],
        json!("none"),
        "R3-09: fresh matching snapshot must report real termination_reason ('none'), never fabricated 'timeout'"
    );

    assert_eq!(out_stale["completed"], json!(false));
    assert_eq!(out_stale["timed_out"], json!(true));
    assert_eq!(
        out_stale["phase"],
        json!("unknown"),
        "R3-09: stale snapshot at timeout must report phase='unknown', got: {out_stale}"
    );
    assert_eq!(
        out_stale["termination_reason"],
        json!("unknown"),
        "R3-09: stale snapshot at timeout must report termination_reason='unknown', got: {out_stale}"
    );

    stop_flag.store(true, Ordering::Release);
    let _ = core_srv.join();
}

#[test]
fn project_imu_propagates_normalized_3d_orientation_and_nulls_stale() {
    let mut snap = base_snapshot();
    snap.imu_valid = true;
    snap.imu_projected_gravity = [0.0, 0.0, -1.0];
    snap.imu_orientation_wxyz = Some([2.0, 0.0, 0.0, 2.0]);

    let fresh = onboard_robot_app::motion::project_imu(&snap, false);
    assert_eq!(fresh["valid"], json!(true));
    let q = fresh["orientation_wxyz"]
        .as_array()
        .expect("fresh IMU must expose normalized orientation_wxyz");
    assert_eq!(q.len(), 4);
    assert!((q[0].as_f64().unwrap() - std::f64::consts::FRAC_1_SQRT_2).abs() < 1e-6);
    assert!(q[1].as_f64().unwrap().abs() < 1e-6);
    assert!(q[2].as_f64().unwrap().abs() < 1e-6);
    assert!((q[3].as_f64().unwrap() - std::f64::consts::FRAC_1_SQRT_2).abs() < 1e-6);

    let stale = onboard_robot_app::motion::project_imu(&snap, true);
    assert_eq!(stale["valid"], json!(false));
    assert!(stale["orientation_wxyz"].is_null());

    snap.imu_orientation_wxyz = Some([0.0, 0.0, 0.0, 0.0]);
    let zero_q = onboard_robot_app::motion::project_imu(&snap, false);
    assert_eq!(zero_q["valid"], json!(true));
    assert!(zero_q["orientation_wxyz"].is_null());
}
