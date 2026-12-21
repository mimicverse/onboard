// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Onboard v0.7.0 Embodied Agent UDS (`HTTP/1.1 + SSE over agent.sock`) end-to-end gates:
//! - G2: Zero-hardcode URDF kinematics, URDF camera_mount, tactile_mounts, voice_visible skills,
//!   raw binary JPEG `/agent/camera.jpg` + privacy revocation.
//! - G3: `request_id` idempotency & conflict, `control_epoch` & `capability_revision` fencing,
//!   Core `Fenced` + `deadman_ttl_ms` forwarding, `unknown` domain freeze & `stop_motion` clear,
//!   operator takeover (`TakeAuthority`) & `read_only_operator_active` until explicit release.
//! - G4: `SO_PEERCRED` unauthorized UID rejection & single-active SSE host supersession.
//! - G5: Zero-wait `/agent/estop` (<10ms local latch) + standalone Web text `/api/agent/turn` + `/agent/reply`.

use std::{
    fs,
    os::unix::net::UnixListener as StdUnixListener,
    path::Path,
    sync::{
        Arc, Mutex,
        atomic::{AtomicU64, Ordering},
    },
    thread,
    time::{Duration, Instant},
};

use onboard_hardware_sdk::{
    clock::monotonic_ns,
    hal_media::{
        CapturePolicyAck, CapturePolicyOutcome, HAL_MEDIA_PROTOCOL_VERSION, HalMediaChannel,
        HalMediaFrame, MEDIA_CAP_VIDEO_MJPG, MEDIA_CODEC_MJPEG, MediaFrameHeader,
        MediaHelloOutcome, MediaHelloResp, MediaSessionBinding,
    },
    hal_rt::{
        DeviceGuardSnapshot, GimbalRunState, HAL_CAP_BODY_JOINTS, HAL_CAP_GIMBAL, MAX_BODY_JOINTS,
    },
    release::ActiveRelease,
    transport::{SeqPacketListener, SeqPacketStream},
};
use onboard_robot_app::{
    agent::spawn_agent_uds_server,
    bootstrap::{AppContext, AppContextConfig},
    media::RobotPreview,
    ports::RobotTopology,
    safety::estop::DirectEStopClient,
    simulation::SceneGateway,
    voice::VoiceSessionConfig,
};
use onboard_robot_control_sdk::{
    ControlErrorCode, ControlRequest, ControlResponse, MotionMode, MotionPhase, MotionSnapshot,
    PlatformInfo, PlatformJointInfo, TerminationReason, read_frame, write_frame,
};
use serde_json::{Value, json};
use tempfile::TempDir;
use tokio::{
    io::{AsyncReadExt, AsyncWriteExt},
    net::UnixStream,
};

#[path = "common/mod.rs"]
mod skill_fixture;

const TEST_BOOT_ID: u128 = 0x1122_3344_5566_7788_99aa_bbcc_ddee_ff01;
const TEST_HAL_BOOT_ID: u128 = 0xaabb_ccdd_eeff_0011_2233_4455_6677_8899;

async fn uds_http(sock: &Path, raw_req: &str) -> (u16, String, Vec<u8>) {
    let mut stream = UnixStream::connect(sock).await.expect("connect agent.sock");
    stream.write_all(raw_req.as_bytes()).await.expect("write");
    let mut buf = Vec::new();
    let _ = tokio::time::timeout(Duration::from_secs(3), stream.read_to_end(&mut buf)).await;
    let split = buf
        .windows(4)
        .position(|w| w == b"\r\n\r\n")
        .expect("valid HTTP response");
    let head = String::from_utf8_lossy(&buf[..split]).into_owned();
    let status = head
        .lines()
        .next()
        .and_then(|l| l.split_whitespace().nth(1))
        .and_then(|s| s.parse::<u16>().ok())
        .unwrap_or(0);
    let body = buf[split + 4..].to_vec();
    (status, head, body)
}

async fn uds_get_json(sock: &Path, path: &str) -> (u16, Value) {
    let req = format!("GET {path} HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n");
    let (status, _head, body) = uds_http(sock, &req).await;
    let val = serde_json::from_slice(&body).unwrap_or(Value::Null);
    (status, val)
}

async fn uds_post_json(sock: &Path, path: &str, payload: &Value) -> (u16, Value) {
    let bytes = serde_json::to_vec(payload).expect("serialize");
    let req = format!(
        "POST {path} HTTP/1.1\r\nHost: localhost\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{}",
        bytes.len(),
        String::from_utf8_lossy(&bytes)
    );
    let (status, _head, body) = uds_http(sock, &req).await;
    let val = serde_json::from_slice(&body).unwrap_or(Value::Null);
    (status, val)
}

fn spawn_mock_core(
    sock: &Path,
    topo: &RobotTopology,
    release: ActiveRelease,
    indeterminate_next: Arc<std::sync::atomic::AtomicBool>,
) -> Arc<Mutex<Vec<ControlRequest>>> {
    let listener = StdUnixListener::bind(sock).expect("bind mock core");
    let recorded = Arc::new(Mutex::new(Vec::new()));
    let recorded_srv = Arc::clone(&recorded);
    let topo_sha = topo.topology_sha256.unwrap_or([0x11; 32]);
    let lim_sha = topo.limits_sha256.unwrap_or([0x22; 32]);
    let joints: Vec<PlatformJointInfo> = topo
        .body_joint_names
        .iter()
        .enumerate()
        .map(|(i, n)| PlatformJointInfo {
            assembly_index: i as u16,
            name: n.clone(),
            min_rad: Some(-1.5),
            max_rad: Some(1.5),
        })
        .collect();
    let auth_epoch = Arc::new(AtomicU64::new(1));
    let gen_counter = Arc::new(AtomicU64::new(1));

    let active_policy: Arc<Mutex<Option<String>>> = Arc::new(Mutex::new(None));
    let mode_phase: Arc<Mutex<(MotionMode, MotionPhase)>> =
        Arc::new(Mutex::new((MotionMode::Standby, MotionPhase::Idle)));

    thread::spawn(move || {
        for stream_res in listener.incoming() {
            let Ok(mut stream) = stream_res else {
                break;
            };
            let recorded_c = Arc::clone(&recorded_srv);
            let joints_c = joints.clone();
            let auth_epoch_c = Arc::clone(&auth_epoch);
            let gen_counter_c = Arc::clone(&gen_counter);
            let indeterminate_c = Arc::clone(&indeterminate_next);
            let active_policy_c = Arc::clone(&active_policy);
            let mode_phase_c = Arc::clone(&mode_phase);
            thread::spawn(move || {
                while let Ok(req) = read_frame::<ControlRequest, _>(&mut stream) {
                    recorded_c.lock().unwrap().push(req.clone());
                    let resp = match req {
                        ControlRequest::GetPlatformInfo => {
                            ControlResponse::PlatformInfo(Box::new(PlatformInfo {
                                boot_id: TEST_BOOT_ID,
                                hal_boot_id: TEST_HAL_BOOT_ID,
                                hal_capabilities: HAL_CAP_BODY_JOINTS | HAL_CAP_GIMBAL,
                                active_release: release,
                                topology_sha256: topo_sha,
                                calibration_sha256: [0x33; 32],
                                resolved_limits_sha256: lim_sha,
                                control_period_ns: 20_000_000,
                                body_joints: joints_c.clone(),
                                policies: Vec::new(),
                            }))
                        }
                        ControlRequest::GetSnapshot => {
                            let mut safety = DeviceGuardSnapshot::fail_closed();
                            safety.estop_latched = false;
                            safety.output_inhibited = false;
                            safety.boot_inhibited = false;
                            safety.unconfirmed_mask = 0;
                            safety.valid_until_ns = monotonic_ns() + 100_000_000;
                            let (mode, phase) = *mode_phase_c.lock().unwrap();
                            let active_policy_id = active_policy_c.lock().unwrap().clone();
                            ControlResponse::Snapshot(Box::new(MotionSnapshot {
                                boot_id: TEST_BOOT_ID,
                                hal_boot_id: TEST_HAL_BOOT_ID,
                                connection_epoch: 1,
                                authority_epoch: auth_epoch_c.load(Ordering::Acquire),
                                generation: gen_counter_c.load(Ordering::Acquire),
                                gimbal_generation: 1,
                                mode,
                                phase,
                                termination_reason: TerminationReason::None,
                                reflex_armed: false,
                                reflex_active: false,
                                reflex_trigger_seq: 0,
                                slot: 10,
                                sampled_at_ns: monotonic_ns(),
                                active_policy_id,
                                safety,
                                joint_valid_mask: 0x3,
                                joint_position_invalid_mask: 0,
                                joint_torque_on_mask: 0,
                                joint_fault_mask: 0,
                                joint_position_rad: [0.0; MAX_BODY_JOINTS],
                                joint_velocity_rad_per_s: [0.0; MAX_BODY_JOINTS],
                                joint_raw_position_word: [0; MAX_BODY_JOINTS],
                                gimbal_position_rad: [0.0; 3],
                                gimbal_commanded_rad: [0.0; 3],
                                gimbal_uncertainty_rad: [0.0; 3],
                                gimbal_run_state: GimbalRunState::Stopped,
                                gimbal_stop_confirmed: true,
                                gimbal_sample_ns: monotonic_ns(),
                                gimbal_valid_mask: 0x7,
                                gimbal_fault_code: 0,
                                gimbal_calibrated_mask: 0x7,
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
                                ready_off: mode == MotionMode::Standby,
                            }))
                        }
                        ControlRequest::TakeAuthority { .. } => {
                            let ep = auth_epoch_c.fetch_add(1, Ordering::AcqRel) + 1;
                            ControlResponse::AuthorityTaken {
                                authority_epoch: ep,
                                generation: gen_counter_c.load(Ordering::Acquire),
                                gimbal_generation: 1,
                            }
                        }
                        ControlRequest::Fenced {
                            expected_authority_epoch,
                            request,
                        } => {
                            let live_ep = auth_epoch_c.load(Ordering::Acquire);
                            if expected_authority_epoch != live_ep {
                                ControlResponse::Rejected {
                                    code: ControlErrorCode::AuthorityEpochMismatch,
                                    message: format!(
                                        "stale epoch {expected_authority_epoch} != {live_ep}"
                                    ),
                                    current_generation: gen_counter_c.load(Ordering::Acquire),
                                }
                            } else if indeterminate_c.swap(false, Ordering::AcqRel) {
                                ControlResponse::Rejected {
                                    code: ControlErrorCode::Indeterminate,
                                    message: "rt mailbox busy".into(),
                                    current_generation: gen_counter_c.load(Ordering::Acquire),
                                }
                            } else {
                                match *request {
                                    ControlRequest::StartPolicy { spec, .. } => {
                                        let g = gen_counter_c.fetch_add(1, Ordering::AcqRel) + 1;
                                        *active_policy_c.lock().unwrap() = Some(spec.policy_id);
                                        *mode_phase_c.lock().unwrap() =
                                            (MotionMode::Policy, MotionPhase::Active);
                                        ControlResponse::Accepted { generation: g }
                                    }
                                    ControlRequest::Stop { .. } => {
                                        let g = gen_counter_c.fetch_add(1, Ordering::AcqRel) + 1;
                                        mode_phase_c.lock().unwrap().1 = MotionPhase::HoldSettled;
                                        ControlResponse::Accepted { generation: g }
                                    }
                                    _ => ControlResponse::Accepted {
                                        generation: gen_counter_c.load(Ordering::Acquire),
                                    },
                                }
                            }
                        }
                        _ => ControlResponse::Accepted {
                            generation: gen_counter_c.load(Ordering::Acquire),
                        },
                    };
                    if write_frame(&mut stream, &resp).is_err() {
                        break;
                    }
                }
            });
        }
    });
    recorded
}

fn spawn_mock_media_jpeg(sock: &Path) {
    let listener = SeqPacketListener::bind(sock, 0o600).expect("bind mock media");
    thread::spawn(move || {
        let Ok(stream) = listener.accept() else {
            return;
        };
        let mut ch = HalMediaChannel::new(stream);
        let Ok(HalMediaFrame::HelloReq(hello)) = ch.recv_frame() else {
            return;
        };
        let _ = ch.send_frame(&HalMediaFrame::HelloResp(MediaHelloResp {
            protocol_version: HAL_MEDIA_PROTOCOL_VERSION,
            client_boot_id: hello.client_boot_id,
            outcome: MediaHelloOutcome::Accepted(MediaSessionBinding {
                media_boot_id: 11,
                connection_epoch: 1,
                capabilities: MEDIA_CAP_VIDEO_MJPG,
                platform_digest: hello.platform_digest,
            }),
        }));
        let mut seq = 1u64;
        let jpeg = vec![0xFF, 0xD8, 0xFF, 0xE0, 0x00, 0x02, 0xFF, 0xD9];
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
                if pol.purpose_mask != 0
                    && let Ok(hdr) = MediaFrameHeader::video(
                        pol.capture_gen,
                        seq,
                        monotonic_ns().saturating_sub(5_000_000),
                        MEDIA_CODEC_MJPEG,
                        16,
                        16,
                        jpeg.len() as u32,
                    )
                {
                    seq += 1;
                    let _ = ch.send_media_frame(&hdr, &jpeg);
                }
            }
        }
    });
}

#[tokio::test]
async fn v070_uds_capabilities_camera_fencing_idempotency_freeze_estop_and_peercred() {
    let dir = TempDir::new().expect("tmp");

    // 1. Authoritative topology + limits + URDF with camera fixed joint + tactile_mounts.
    let topo_path = dir.path().join("topology.json");
    fs::write(
        &topo_path,
        serde_json::to_string(&json!({
            "control_hz": 50,
            "joints": [
                { "assembly_index": 0, "name": "left_hip_pitch_joint", "domain": "body", "min_rad": -1.5, "max_rad": 1.5 },
                { "assembly_index": 1, "name": "right_hip_pitch_joint", "domain": "body", "min_rad": -1.5, "max_rad": 1.5 },
                { "assembly_index": 2, "name": "head_yaw_joint", "domain": "gimbal", "role": "yaw" }
            ]
        }))
        .unwrap(),
    )
    .unwrap();
    let limits_path = dir.path().join("limits.json");
    fs::write(
        &limits_path,
        serde_json::to_string(&json!({
            "body_joints": [
                { "joint": "left_hip_pitch_joint", "min_rad": -1.5, "max_rad": 1.5 },
                { "joint": "right_hip_pitch_joint", "min_rad": -1.5, "max_rad": 1.5 }
            ],
            "gimbal": { "yaw_deg": [-30.0, 30.0] }
        }))
        .unwrap(),
    )
    .unwrap();
    let topo = RobotTopology::load(Some(&topo_path), Some(&limits_path)).unwrap();

    fs::create_dir_all(dir.path().join("preview/urdf")).unwrap();
    fs::create_dir_all(dir.path().join("preview/meshes")).unwrap();
    fs::write(
        dir.path().join("preview/urdf/robot.urdf"),
        br#"<robot name="demo_robot">
  <joint name="left_hip_pitch_joint" type="revolute">
    <parent link="pelvis_link"/><child link="left_thigh_link"/>
    <origin xyz="0.0 0.08 -0.05" rpy="0 0 0"/><axis xyz="0 1 0"/>
  </joint>
  <joint name="head_camera_fixed_joint" type="fixed">
    <parent link="head_roll_link"/><child link="head_camera_optical"/>
    <origin xyz="0.05 0.0 0.02" rpy="-1.5708 0 -1.5708"/>
  </joint>
</robot>"#,
    )
    .unwrap();
    fs::write(dir.path().join("preview/meshes/body.stl"), b"stl").unwrap();
    let preview_manifest = dir.path().join("preview/robot-preview.json");
    fs::write(
        &preview_manifest,
        serde_json::to_string(&json!({
            "urdf": "urdf/robot.urdf",
            "meshes": ["meshes/body.stl"],
            "binding": "demo_robot",
            "joints": {
                "left_hip_pitch_joint": { "name": "left_hip_pitch_joint", "direction": 1, "offset_rad": 0.0 }
            },
            "tactile_mounts": [{
                "id": "chest-touch",
                "label": "Chest Touch",
                "kind": "touch",
                "mount_link": "base_link",
                "mount_face": "+X",
                "bit_offset": 0,
                "layout": [[0, 1], [2, 3]]
            }]
        }))
        .unwrap(),
    )
    .unwrap();
    let preview = Arc::new(RobotPreview::open(&preview_manifest).unwrap());

    let catalog =
        skill_fixture::build_skill_catalog(&[skill_fixture::SkillFixtureSpec::sim_only_walk()], 1);
    let release = ActiveRelease {
        revision: 1,
        platform_digest: [0x44; 32],
        catalog_digest: [0x55; 32],
        approval_digest: [0x66; 32],
        catalog_generation: 1,
    };

    let core_sock = dir.path().join("control.sock");
    let media_sock = dir.path().join("hal-media.sock");
    let agent_sock = dir.path().join("agent.sock");
    let indeterminate_flag = Arc::new(std::sync::atomic::AtomicBool::new(false));
    let recorded_core =
        spawn_mock_core(&core_sock, &topo, release, Arc::clone(&indeterminate_flag));
    spawn_mock_media_jpeg(&media_sock);

    let (estop_app, _estop_hal_peer) = SeqPacketStream::pair().expect("estop pair");
    let ctx = AppContext::build(AppContextConfig {
        instance_id: "test-v070".into(),
        estop: DirectEStopClient::from_stream(estop_app).expect("armed estop"),
        control_socket: Some(core_sock),
        expected_core_uid: None,
        media_socket: Some(media_sock),
        expected_media_uid: None,
        relay_socket: None,
        active_release_path: None,
        skill_catalog: Some(catalog),
        topology: topo,
        robot_preview: Some(preview),
        recordings_dir: dir.path().join("rec"),
        voice_config: VoiceSessionConfig::default(),
        scene: SceneGateway::disabled(),
        read_only: false,
    });
    let agent_deps = ctx.agent_server_deps();
    spawn_agent_uds_server(Arc::clone(&agent_deps), agent_sock.clone(), None)
        .expect("spawn agent UDS");
    tokio::time::sleep(Duration::from_millis(30)).await;

    // --- G2: Capabilities SSOT (URDF kinematics + camera_mount + tactile_mounts + dynamic skills) ---
    let (st_cap, caps) = uds_get_json(&agent_sock, "/agent/capabilities").await;
    assert_eq!(st_cap, 200);
    let cap_rev = caps["capability_revision"].as_str().unwrap().to_owned();
    assert!(!cap_rev.is_empty());
    let snap_for_rev = ctx.sampler.cached();
    assert_eq!(
        onboard_robot_app::agent::capability_revision(&agent_deps, snap_for_rev.as_ref()),
        cap_rev,
        "lightweight capability_revision() must match build_capabilities_payload().0 byte-for-byte"
    );
    assert_eq!(
        onboard_robot_app::agent::capability_revision(&agent_deps, None),
        onboard_robot_app::agent::build_capabilities_payload(&agent_deps, None).0,
        "lightweight capability_revision() must match with None snapshot"
    );
    assert_eq!(caps["camera_mount"]["source"], "urdf");
    assert_eq!(
        caps["camera_mount"]["mount"]["parent_link"],
        "head_roll_link"
    );
    assert_eq!(caps["tactile_mounts"][0]["id"], "chest-touch");
    assert_eq!(caps["skills"][0]["skill_id"], "sim_only_walk");
    assert_eq!(caps["skills"][0]["deadman_ttl_ms"], 5000);
    let tool_names: Vec<&str> = caps["tools"]
        .as_array()
        .unwrap()
        .iter()
        .filter_map(|t| t["name"].as_str())
        .collect();
    assert!(tool_names.contains(&"start_skill"));
    assert!(tool_names.contains(&"stop_motion"));
    assert!(tool_names.contains(&"emergency_stop"));
    assert!(
        !tool_names.contains(&"reset_pose"),
        "Agent contract must not expose reset_pose"
    );
    assert!(
        !tool_names.contains(&"motor_control"),
        "Agent contract must not expose raw motor jog"
    );

    // --- G2: Camera privacy gate + raw JPEG ---
    let (st_cam_off, _) = uds_get_json(&agent_sock, "/agent/camera.jpg").await;
    assert_eq!(st_cam_off, 403, "ai_vision disabled must return 403");
    let _ = ctx.media.patch_streams(
        release.platform_digest,
        onboard_robot_app::media::MediaStreamPatch {
            ai_vision: Some(true),
            ..Default::default()
        },
    );
    let (st_cam_on, cam_head, cam_body) = uds_http(
        &agent_sock,
        "GET /agent/camera.jpg HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n",
    )
    .await;
    assert_eq!(st_cam_on, 200);
    assert!(
        cam_head
            .to_ascii_lowercase()
            .contains("content-type: image/jpeg")
    );
    assert!(cam_head.to_ascii_lowercase().contains("x-skew-ms:"));
    assert_eq!(
        &cam_body[..2],
        &[0xFF, 0xD8],
        "must return raw binary JPEG, never Base64"
    );

    // --- G4: Single-active SSE host + user_turn ---
    async fn connect_sse_connected(sock: &Path) -> UnixStream {
        let mut s = UnixStream::connect(sock).await.expect("sse connect");
        s.write_all(b"GET /agent/events HTTP/1.1\r\nHost: localhost\r\n\r\n")
            .await
            .unwrap();
        let (mut text, mut buf, dl) = (
            String::new(),
            [0u8; 2048],
            Instant::now() + Duration::from_secs(2),
        );
        while !text.contains("event: connected") && Instant::now() < dl {
            let n = tokio::time::timeout(Duration::from_secs(1), s.read(&mut buf))
                .await
                .unwrap()
                .unwrap();
            assert!(n > 0, "sse closed before connected");
            text.push_str(&String::from_utf8_lossy(&buf[..n]));
        }
        assert!(text.contains("event: connected"));
        s
    }
    let _sse1 = connect_sse_connected(&agent_sock).await;
    let ep_after_sse1 = ctx.authority.control_epoch();
    // Opening sse2 must bump control_epoch and close sse1!
    let _sse2 = connect_sse_connected(&agent_sock).await;
    let ep_live = ctx.authority.control_epoch();
    assert!(ep_live > ep_after_sse1);

    // --- G3: Action fencing + Fenced Core StartPolicy with deadman_ttl_ms + idempotency ---
    let (st_act, act_resp) = uds_post_json(
        &agent_sock,
        "/agent/actions",
        &json!({
            "request_id": "req-walk-1",
            "turn_id": "turn-1",
            "expected_control_epoch": ep_live,
            "expected_capability_revision": cap_rev,
            "tool": "start_skill",
            "args": { "skill_id": "sim_only_walk" }
        }),
    )
    .await;
    assert_eq!(st_act, 200, "start_skill response: {act_resp}");
    assert_eq!(act_resp["status"], "admitted");
    // Verify mock Core received ControlRequest::Fenced wrapping StartPolicy with deadman_ttl_ms!
    let saw_fenced_walk = recorded_core.lock().unwrap().iter().any(|r| {
        matches!(
            r,
            ControlRequest::Fenced { request, .. }
                if matches!(
                    request.as_ref(),
                    ControlRequest::StartPolicy { spec, .. }
                        if spec.policy_id == "sim_only_walk" && spec.deadman_ttl_ms == Some(5000)
                )
        )
    });
    assert!(
        saw_fenced_walk,
        "Agent start_skill must wrap in Fenced + arm deadman_ttl_ms"
    );

    // Exact replay returns cached response; conflicting args returns 409 request_id_conflict.
    let (st_replay, replay_resp) = uds_post_json(
        &agent_sock,
        "/agent/actions",
        &json!({
            "request_id": "req-walk-1",
            "turn_id": "turn-1",
            "expected_control_epoch": ep_live,
            "expected_capability_revision": cap_rev,
            "tool": "start_skill",
            "args": { "skill_id": "sim_only_walk" }
        }),
    )
    .await;
    assert_eq!(st_replay, 200);
    assert_eq!(replay_resp["execution_id"], act_resp["execution_id"]);

    let (st_conflict, conflict_resp) = uds_post_json(
        &agent_sock,
        "/agent/actions",
        &json!({
            "request_id": "req-walk-1",
            "turn_id": "turn-1",
            "expected_control_epoch": ep_live,
            "expected_capability_revision": cap_rev,
            "tool": "stop_motion",
            "args": {}
        }),
    )
    .await;
    assert_eq!(st_conflict, 409);
    assert_eq!(conflict_resp["code"], "request_id_conflict");

    // --- G3: Indeterminate Core reply freezes domain until explicit stop_motion ---
    indeterminate_flag.store(true, Ordering::Release);
    let (st_unk, unk_resp) = uds_post_json(
        &agent_sock,
        "/agent/actions",
        &json!({
            "request_id": "req-walk-2",
            "turn_id": "turn-1",
            "expected_control_epoch": ep_live,
            "expected_capability_revision": cap_rev,
            "tool": "start_skill",
            "args": { "skill_id": "sim_only_walk" }
        }),
    )
    .await;
    assert_eq!(st_unk, 504);
    assert_eq!(unk_resp["status"], "unknown");

    // Exact replay of a 504 indeterminate request_id MUST preserve HTTP 504 (P1-03), never 200!
    let (st_unk_replay, unk_replay) = uds_post_json(
        &agent_sock,
        "/agent/actions",
        &json!({
            "request_id": "req-walk-2",
            "turn_id": "turn-1",
            "expected_control_epoch": ep_live,
            "expected_capability_revision": cap_rev,
            "tool": "start_skill",
            "args": { "skill_id": "sim_only_walk" }
        }),
    )
    .await;
    assert_eq!(
        st_unk_replay, 504,
        "idempotent replay must preserve original 504 status: {unk_replay}"
    );
    assert_eq!(unk_replay["status"], "unknown");

    let (st_frozen, frozen_resp) = uds_post_json(
        &agent_sock,
        "/agent/actions",
        &json!({
            "request_id": "req-walk-3",
            "turn_id": "turn-1",
            "expected_control_epoch": ep_live,
            "expected_capability_revision": cap_rev,
            "tool": "start_skill",
            "args": { "skill_id": "sim_only_walk" }
        }),
    )
    .await;
    assert_eq!(st_frozen, 409);
    assert_eq!(frozen_resp["code"], "domain_frozen_unknown");

    // Explicit stop_motion succeeds and clears body unknown freeze!
    let (st_stop, stop_resp) = uds_post_json(
        &agent_sock,
        "/agent/actions",
        &json!({
            "request_id": "req-stop-1",
            "turn_id": "turn-1",
            "expected_control_epoch": ep_live,
            "expected_capability_revision": cap_rev,
            "tool": "stop_motion",
            "args": { "domain": "body" }
        }),
    )
    .await;
    assert_eq!(st_stop, 200);
    assert_eq!(stop_resp["status"], "completed");
    assert!(!ctx.authority.status().body_unknown_frozen);

    // --- G3: Operator takeover invokes TakeAuthority & keeps turns read_only until release ---
    ctx.claim_operator_authority()
        .expect("claim operator authority");
    let saw_take_auth = recorded_core
        .lock()
        .unwrap()
        .iter()
        .any(|r| matches!(r, ControlRequest::TakeAuthority { .. }));
    assert!(
        saw_take_auth,
        "claim_operator_authority must invoke Core TakeAuthority"
    );
    let (_, ep_op, mode_op) = ctx
        .agent_hub
        .enqueue_user_turn("web_text", "what is your pose?")
        .expect("enqueue turn during operator");
    assert_eq!(mode_op, "read_only_operator_active");
    let (st_op_block, op_block) = uds_post_json(
        &agent_sock,
        "/agent/actions",
        &json!({
            "request_id": "req-while-op",
            "turn_id": "turn-2",
            "expected_control_epoch": ep_op,
            "expected_capability_revision": cap_rev,
            "tool": "start_skill",
            "args": { "skill_id": "sim_only_walk" }
        }),
    )
    .await;
    assert_eq!(st_op_block, 409);
    assert_eq!(op_block["code"], "owner_operator_active");

    // Release operator -> Agent can act again!
    let released = ctx.authority.release_operator();
    assert_eq!(released.owner, "idle");

    // --- G5: POST /agent/reply epoch check + POST /agent/estop <10ms local latch ---
    let (st_stale_rep, stale_rep) = uds_post_json(
        &agent_sock,
        "/agent/reply",
        &json!({
            "turn_id": "turn-old",
            "control_epoch": 1,
            "text": "stale",
            "done": true
        }),
    )
    .await;
    assert_eq!(st_stale_rep, 200);
    assert_eq!(stale_rep["dropped"], true);

    let cur_ep = ctx.authority.control_epoch();
    let (st_ok_rep, ok_rep) = uds_post_json(
        &agent_sock,
        "/agent/reply",
        &json!({
            "turn_id": "turn-live",
            "control_epoch": cur_ep,
            "text": "Standing safely.",
            "done": true
        }),
    )
    .await;
    assert_eq!(st_ok_rep, 200);
    assert_eq!(ok_rep["accepted"], true);
    assert_eq!(
        ctx.agent_hub.recent_replies().last().unwrap().text,
        "Standing safely."
    );

    // --- G5: Slow-body POST /agent/estop latches locally BEFORE body arrives (P0-06) ---
    {
        let mut slow = UnixStream::connect(&agent_sock).await.expect("slow estop");
        let slow_body = br#"{"reason":"delayed_body_estop"}"#;
        let head = format!(
            "POST /agent/estop HTTP/1.1\r\nHost: localhost\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",
            slow_body.len()
        );
        slow.write_all(head.as_bytes()).await.unwrap();
        let wait_latch = Instant::now();
        while !ctx.estop.is_latched_locally() && wait_latch.elapsed() < Duration::from_millis(150) {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        assert!(
            ctx.estop.is_latched_locally(),
            "POST /agent/estop must latch locally on header dispatch before body arrives"
        );
        assert!(
            wait_latch.elapsed() < Duration::from_millis(50),
            "local estop latch took {:?}",
            wait_latch.elapsed()
        );
        slow.write_all(slow_body).await.unwrap();
        let mut raw = Vec::new();
        let _ = tokio::time::timeout(Duration::from_secs(2), slow.read_to_end(&mut raw)).await;
        let split = raw
            .windows(4)
            .position(|w| w == b"\r\n\r\n")
            .expect("http resp");
        let estop_resp: Value = serde_json::from_slice(&raw[split + 4..]).unwrap();
        assert_eq!(estop_resp["latched_locally"], true);
        let req_ns = estop_resp["requested_ns"].as_u64().unwrap();
        let lat_ns = estop_resp["latched_ns"].as_u64().unwrap();
        assert!(
            lat_ns.saturating_sub(req_ns) < 10_000_000,
            "latched_ns - requested_ns must be <10ms, got {}ns",
            lat_ns.saturating_sub(req_ns)
        );
    }

    // --- P1-01: Dropping SSE stream revokes control_epoch & rejects stale-epoch actions ---
    let ep_before_drop = ctx.authority.control_epoch();
    drop(_sse2);
    let drop_dl = Instant::now() + Duration::from_secs(2);
    while ctx.authority.is_agent_connected() && Instant::now() < drop_dl {
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
    assert!(
        !ctx.authority.is_agent_connected(),
        "SSE drop must detach agent host"
    );
    assert!(
        ctx.authority.control_epoch() > ep_before_drop,
        "SSE disconnect must bump control_epoch"
    );
    let (st_disc, disc_resp) = uds_post_json(
        &agent_sock,
        "/agent/actions",
        &json!({
            "request_id": "req-after-sse-drop",
            "turn_id": "turn-stale",
            "expected_control_epoch": ep_before_drop,
            "expected_capability_revision": cap_rev,
            "tool": "start_skill",
            "args": { "skill_id": "sim_only_walk" }
        }),
    )
    .await;
    assert_eq!(st_disc, 409);
    assert_eq!(disc_resp["code"], "agent_host_disconnected");

    // --- G4: SO_PEERCRED rejects mismatched UID ---
    let denied_sock = dir.path().join("agent-denied.sock");
    spawn_agent_uds_server(
        ctx.agent_server_deps(),
        denied_sock.clone(),
        Some(u32::MAX - 1),
    )
    .expect("spawn denied UDS");
    tokio::time::sleep(Duration::from_millis(20)).await;
    let mut denied_stream = UnixStream::connect(&denied_sock).await.expect("connect");
    let _ = denied_stream
        .write_all(b"GET /agent/state HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n")
        .await;
    let mut denied_buf = Vec::new();
    let _ = tokio::time::timeout(
        Duration::from_millis(250),
        denied_stream.read_to_end(&mut denied_buf),
    )
    .await;
    assert!(
        denied_buf.is_empty(),
        "mismatched SO_PEERCRED UID must receive 0 bytes and immediate disconnect"
    );
}

#[tokio::test]
async fn v070_thin_voice_supervisor_and_standalone_web_agent_routes() {
    let su = onboard_robot_app::voice::build_thin_supervisor_session_update(
        &onboard_robot_app::voice::SessionUpdateOptions {
            speaker_enabled: true,
            ..Default::default()
        },
        &VoiceSessionConfig::default(),
    );
    let names: Vec<&str> = su["session"]["tools"]
        .as_array()
        .expect("tools array")
        .iter()
        .filter_map(|t| t["name"].as_str())
        .collect();
    assert_eq!(
        names,
        vec!["emergency_stop", "stop_motion", "delegate_robot_task"],
        "thin Chat-Supervisor voice frontend must expose strictly 3 tools"
    );

    // Standalone Web text Agent routes must work with relay_socket: None.
    let dir = TempDir::new().expect("tmp");
    let (estop_app, _estop_peer) = SeqPacketStream::pair().expect("estop pair");
    let ctx = AppContext::build(AppContextConfig {
        instance_id: "test-web-agent".into(),
        estop: DirectEStopClient::from_stream(estop_app).expect("estop"),
        control_socket: None,
        expected_core_uid: None,
        media_socket: None,
        expected_media_uid: None,
        relay_socket: None,
        active_release_path: None,
        skill_catalog: None,
        topology: RobotTopology::untrusted_empty(),
        robot_preview: None,
        recordings_dir: dir.path().join("rec"),
        voice_config: VoiceSessionConfig::default(),
        scene: SceneGateway::disabled(),
        read_only: false,
    });
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let srv_ctx = Arc::clone(&ctx);
    tokio::spawn(async move {
        while let Ok((stream, peer)) = listener.accept().await {
            let c = Arc::clone(&srv_ctx);
            tokio::spawn(async move {
                let io = hyper_util::rt::TokioIo::new(stream);
                let _ = hyper::server::conn::http1::Builder::new()
                    .serve_connection(
                        io,
                        hyper::service::service_fn(move |r| {
                            onboard_robot_app::ingress::routes::handle_http(Arc::clone(&c), r, peer)
                        }),
                    )
                    .await;
            });
        }
    });

    // Register a connected SSE session so /api/agent/turn can accept a turn without Realtime relay.
    let (_sid, _rx) = ctx.agent_hub.attach_agent_host(
        "rev-test",
        false,
        0,
        0,
        "00000000000000000000000000000000",
        "test-web-agent",
    );
    let mut tcp = tokio::net::TcpStream::connect(addr).await.unwrap();
    let body = r#"{"text":"check posture"}"#;
    let req = format!(
        "POST /api/agent/turn HTTP/1.1\r\nHost: {addr}\r\nOrigin: http://{addr}\r\n\
         Authorization: Bearer 0123456789abcdef0123456789abcdef\r\n\
         Content-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{body}",
        body.len()
    );
    tcp.write_all(req.as_bytes()).await.unwrap();
    let mut raw = String::new();
    tcp.read_to_string(&mut raw).await.unwrap();
    assert!(
        raw.starts_with("HTTP/1.1 202 Accepted")
            && raw.contains(r#""ok":true"#)
            && raw.contains(r#""owner_mode":"agent_motion""#),
        "standalone /api/agent/turn failed without Realtime relay: {raw}"
    );
}

#[test]
fn v070_p0_stop_classification_takeover_pending_and_voice_authority_gate() {
    use onboard_robot_app::{
        agent::AgentSessionHub,
        safety::{
            authority::{AuthorityGate, MotionDomain},
            stop_outcome::{
                BodyStopMode, StopOutcomeKind, classify_body_stop_core, classify_gimbal_stop_core,
            },
        },
    };

    // P0-01: Rejected & Indeterminate stop MUST NEVER report confirmed stopped.
    let rej_body = ControlResponse::Rejected {
        code: ControlErrorCode::StopNotAuthorized,
        message: "cancel_only skill".into(),
        current_generation: 3,
    };
    let out_rej = classify_body_stop_core(BodyStopMode::Stop, &rej_body, None);
    assert!(!out_rej.is_admitted() && !out_rej.is_confirmed_stopped());
    assert_eq!(out_rej.kind, StopOutcomeKind::Rejected);

    let indet_body = ControlResponse::Rejected {
        code: ControlErrorCode::Indeterminate,
        message: "rt timeout".into(),
        current_generation: 3,
    };
    let out_ind = classify_body_stop_core(BodyStopMode::Stop, &indet_body, None);
    assert!(!out_ind.is_admitted() && !out_ind.is_confirmed_stopped() && out_ind.is_unknown());
    assert_eq!(out_ind.kind, StopOutcomeKind::Unknown);

    let acc_body = ControlResponse::Accepted { generation: 4 };
    let mut stopping_snap = MotionSnapshot {
        boot_id: TEST_BOOT_ID,
        hal_boot_id: TEST_HAL_BOOT_ID,
        connection_epoch: 1,
        authority_epoch: 1,
        generation: 4,
        gimbal_generation: 2,
        mode: MotionMode::Policy,
        phase: MotionPhase::Stopping,
        termination_reason: TerminationReason::None,
        reflex_armed: false,
        reflex_active: false,
        reflex_trigger_seq: 0,
        slot: 12,
        sampled_at_ns: monotonic_ns(),
        active_policy_id: Some("walk".into()),
        safety: DeviceGuardSnapshot::fail_closed(),
        joint_valid_mask: 0x3,
        joint_position_invalid_mask: 0,
        joint_torque_on_mask: 0x3,
        joint_fault_mask: 0,
        joint_position_rad: [0.0; MAX_BODY_JOINTS],
        joint_velocity_rad_per_s: [0.0; MAX_BODY_JOINTS],
        joint_raw_position_word: [0; MAX_BODY_JOINTS],
        gimbal_position_rad: [0.0; 3],
        gimbal_commanded_rad: [0.0; 3],
        gimbal_uncertainty_rad: [0.0; 3],
        gimbal_run_state: GimbalRunState::Homing,
        gimbal_stop_confirmed: false,
        gimbal_sample_ns: monotonic_ns(),
        gimbal_valid_mask: 0x7,
        gimbal_fault_code: 0,
        gimbal_calibrated_mask: 0x7,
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
    let out_stopping = classify_body_stop_core(BodyStopMode::Stop, &acc_body, Some(&stopping_snap));
    assert!(out_stopping.is_admitted() && !out_stopping.is_confirmed_stopped());
    assert_eq!(out_stopping.kind, StopOutcomeKind::AdmittedStopping);

    let acc_gimbal = ControlResponse::GimbalAccepted {
        gimbal_generation: 3,
    };
    let g_stopping = classify_gimbal_stop_core(&acc_gimbal, Some(&stopping_snap));
    assert!(g_stopping.is_admitted() && !g_stopping.is_confirmed_stopped());
    assert_eq!(g_stopping.kind, StopOutcomeKind::AdmittedStopping);

    stopping_snap.phase = MotionPhase::HoldSettled;
    stopping_snap.gimbal_run_state = GimbalRunState::Stopped;
    stopping_snap.gimbal_stop_confirmed = true;
    assert!(
        classify_body_stop_core(BodyStopMode::Stop, &acc_body, Some(&stopping_snap))
            .is_confirmed_stopped()
    );
    // R2-04: Stale gimbal_generation (2 != 3) MUST NOT confirm stop for generation 3.
    assert!(!classify_gimbal_stop_core(&acc_gimbal, Some(&stopping_snap)).is_confirmed_stopped());
    stopping_snap.gimbal_generation = 3;
    stopping_snap.gimbal_stop_confirmed = false;
    // R2-04: Stopped without gimbal_stop_confirmed MUST NOT confirm stop (&& not ||).
    assert!(!classify_gimbal_stop_core(&acc_gimbal, Some(&stopping_snap)).is_confirmed_stopped());
    stopping_snap.gimbal_stop_confirmed = true;
    assert!(classify_gimbal_stop_core(&acc_gimbal, Some(&stopping_snap)).is_confirmed_stopped());

    // P0-04 + P0-05: Failed Core TakeAuthority stays OperatorPending, preserves freezes,
    // blocks automated Voice/Agent writes, and commits Operator ONLY once Core confirms.
    let gate = Arc::new(AuthorityGate::new());
    let hub = AgentSessionHub::new(Arc::clone(&gate));
    let (sid, _rx) = hub.attach_agent_host("rev-1", false, 0, 0, "boot1", "inst1");
    gate.mark_domain_unknown(MotionDomain::Body);
    let err = gate.claim_operator(|| Err("core timeout".into()));
    assert!(err.is_err());
    let st = gate.status();
    assert_eq!(st.owner, "operator_takeover_pending");
    assert!(
        st.body_unknown_frozen,
        "failed takeover must preserve domain freeze"
    );
    let voice_fence = || {
        onboard_robot_app::safety::authority::CancellationFence::from_flag(
            Arc::new(std::sync::atomic::AtomicBool::new(false)),
            "turn_interrupted",
        )
    };
    assert!(
        gate.authorize_voice_permit(1, MotionDomain::Gimbal, voice_fence())
            .is_err(),
        "OperatorPending must block standalone Voice writes"
    );

    // P1-21: Bare TakeAuthority commits Operator but MUST NOT clear domain unknown freeze!
    let new_ep = gate
        .claim_operator(|| Ok(2))
        .expect("retry takeover succeeds");
    assert_eq!(new_ep, 2);
    let st2 = gate.status();
    assert_eq!(st2.owner, "operator");
    assert!(
        st2.body_unknown_frozen,
        "P1-21: bare TakeAuthority must NOT clear domain freeze"
    );
    // Freeze clears ONLY via explicit confirmed physical stop token for that domain.
    let body_tok = gate.capture_domain_freeze_token(MotionDomain::Body);
    assert!(gate.try_clear_domain_unknown_versioned(body_tok, TEST_BOOT_ID));
    assert!(!gate.status().body_unknown_frozen);
    hub.detach_agent_host(sid);
    assert!(
        gate.authorize_voice_permit(1, MotionDomain::Body, voice_fence())
            .is_err(),
        "Owner::Operator must persistently block standalone Voice writes until release"
    );
    gate.release_operator();
    let permit = gate
        .authorize_voice_permit(1, MotionDomain::Body, voice_fence())
        .expect("standalone voice authorized after operator release");
    assert_eq!(gate.verify_and_resolve_fence(&permit), Ok(2));
    assert_eq!(gate.status().owner, "voice");
}
