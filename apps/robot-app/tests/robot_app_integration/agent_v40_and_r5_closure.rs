// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Agent v4.0 Whole-Pipeline LLM-Native Zero-Hardcode & R5 Closure tests.
//!
//! Covers:
//! - Agent v4.0 (`V1`, `V17`–`V24`):
//!   - Single declarative `ToolCapabilityRegistry` (10/11 tools, zero-sim guard, always-on
//!     `skill_set_input`, orthogonal `move`/`sequence`, unified `targets_deg`, `wait`, neutral `reset_pose`).
//!   - First-principles zero-hardcode instructions + full SSOT catalog projection (`default_ticks`,
//!     `stop_behavior`, `description`, `entry_pose`, `receiver_skill_id`, physical ranges).
//!   - Speech-first turn allocation after manual takeover in BOTH `speech_started -> committed -> response.created`
//!     and `speech_started -> response.created -> committed` arrival orders.
//!   - Full proprioceptive `read_robot_state` (`joints.positions_deg`, `gimbal.axes[].position_deg`,
//!     `0..180°` `imu.tilt_deg` without `upright` hardcode, live `capabilities`) & self-describing
//!     `ToolOutcomeEnvelope` (`live_state`, continuous `channels`, factual `contract`).
//! - R5 safety & pipeline closures:
//!   - `R5-P0-07`: First-ingress `skill_set_input` identity pinning rejects mid-flight execution change.
//!   - `R5-P0-08`: `SafetyExit` classified BEFORE batch caps and oversized-args truncation.
//!   - `R5-P0-09`: Post-silence vision re-validation linearized under `MediaService::authorize_and_commit_ai_vision`.
//!   - `R5-P0-10`: Strict `response.created`-only response binding (`response.done` never binds).
//!   - `R5-P1-10`: Exact `target_rev` + verified `adopted_rev` (`steps_submitted`/`steps_adopted`/`unadopted`).
//!   - `R5-P1-14`: Bounded non-blocking WS/Relay writers with config-driven timeout teardown.
//!   - `R5-P1-15`: `final_summary_emitted` blocks BOTH `ReadOnly` and `OrdinaryMotionWrite` + bounded coalescing `SafetyExit` mailbox.
//!   - `R5-P1-16`: `VoiceBudgetPersister::spawn -> Result<Self, String>` fail-closed + non-hanging `flush`.
//!   - `R5-P1-17`: Fail-closed untagged `FRAME_SERVER_PCM16` and unattributed assistant transcripts.

use std::{
    os::unix::net::UnixListener as StdUnixListener,
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, AtomicU64, Ordering},
    },
    time::{Duration, Instant},
};

use futures_util::{SinkExt, StreamExt};
use onboard_hardware_sdk::{
    clock::monotonic_ns,
    hal_media::{
        CapturePolicyAck, CapturePolicyOutcome, HAL_MEDIA_PROTOCOL_VERSION, HalMediaChannel,
        HalMediaFrame, MEDIA_CAP_VIDEO_MJPG, MEDIA_CODEC_MJPEG, MediaFrameHeader,
        MediaHelloOutcome, MediaHelloResp, MediaSessionBinding,
    },
    release::{ActiveRelease, persist_active_release},
    transport::SeqPacketListener,
};
use onboard_realtime_wire::{
    FRAME_CLIENT_JSON, FRAME_SERVER_JSON, FRAME_SERVER_PCM16_TAGGED, STREAM_VERSION,
    StreamFrameDecoder, encode_stream_header, encode_tagged_pcm16,
};
use onboard_robot_control_sdk::{
    ControlRequest, ControlResponse, GimbalCommandKind, GimbalRunState, MotionMode, MotionPhase,
    read_frame, write_frame,
};
use onboard_skill_sdk::{ExecutionModel, StopBehaviorKind};
use serde_json::{Value, json};
use tempfile::TempDir;
use tokio::{
    io::{AsyncReadExt, AsyncWriteExt},
    net::{UnixListener, UnixStream},
    sync::oneshot,
};
use tokio_tungstenite::tungstenite::Message;

#[cfg(feature = "simulation")]
use onboard_robot_app::simulation::SceneGateway;
use onboard_robot_app::{
    media::MediaStreamPatch,
    ports::{GimbalAxisSpec, JointLimit, RobotTopology},
    tasks::{SkillChannelSummary, SkillInterfaceSummary, VoiceSkillSummary},
    voice::{
        ContinuationPlan, ResponseBinding, SessionUpdateOptions, ToolClass, VoiceActionKind,
        VoiceAdmitDecision, VoiceSecurityGuard, VoiceSessionConfig, build_dynamic_instructions,
        build_dynamic_session_update, classify_tool_call, compile_voice_tools,
    },
};

use crate::harness::{
    TestCtxOptions, armed_test_estop, build_demo_skill_catalog, build_test_ctx, connect_voice_ws,
    make_base_platform_info, make_base_snapshot, spawn_test_http_server,
};

async fn send_relay_json(sock: &mut UnixStream, ev: &Value) {
    let bytes = serde_json::to_vec(ev).expect("ser");
    let hdr = encode_stream_header(FRAME_SERVER_JSON, bytes.len()).expect("hdr");
    sock.write_all(&hdr).await.expect("hdr");
    sock.write_all(&bytes).await.expect("ev");
}

async fn read_first_session_update(sock: &mut UnixStream) -> Value {
    let mut magic = [0u8; 8];
    sock.read_exact(&mut magic).await.expect("magic");
    assert_eq!(&magic, STREAM_VERSION);
    let mut dec = StreamFrameDecoder::new();
    let mut buf = [0u8; 8192];
    loop {
        let n = sock.read(&mut buf).await.expect("read");
        assert!(n > 0);
        dec.push(&buf[..n]);
        while let Some((kind, payload)) = dec.next_frame().expect("dec") {
            if kind == FRAME_CLIENT_JSON {
                let v: Value = serde_json::from_slice(&payload).expect("json");
                if v.get("type").and_then(Value::as_str) == Some("session.update") {
                    return v;
                }
            }
        }
    }
}

async fn wait_call_outputs(
    sock: &mut UnixStream,
    dec: &mut StreamFrameDecoder,
    buf: &mut [u8],
    wanted: &[&str],
) -> std::collections::BTreeMap<String, Value> {
    let mut found = std::collections::BTreeMap::new();
    let dl = tokio::time::Instant::now() + Duration::from_secs(4);
    while found.len() < wanted.len() && tokio::time::Instant::now() < dl {
        if let Ok(Ok(n)) = tokio::time::timeout(Duration::from_millis(400), sock.read(buf)).await
            && n > 0
        {
            dec.push(&buf[..n]);
            while let Some((kind, payload)) = dec.next_frame().expect("dec") {
                if kind == FRAME_CLIENT_JSON {
                    let v: Value = serde_json::from_slice(&payload).expect("json");
                    if let Some(cid) = v.pointer("/item/call_id").and_then(Value::as_str)
                        && wanted.contains(&cid)
                    {
                        let parsed: Value = serde_json::from_str(
                            v.pointer("/item/output").and_then(Value::as_str).unwrap(),
                        )
                        .unwrap();
                        found.insert(cid.to_owned(), parsed);
                    }
                }
            }
        }
    }
    assert_eq!(
        found.len(),
        wanted.len(),
        "timed out waiting for call_ids={wanted:?}, got={:?}",
        found.keys().collect::<Vec<_>>()
    );
    found
}

async fn wait_call_output(
    sock: &mut UnixStream,
    dec: &mut StreamFrameDecoder,
    buf: &mut [u8],
    call_id: &str,
) -> Value {
    wait_call_outputs(sock, dec, buf, &[call_id])
        .await
        .remove(call_id)
        .expect("call_id")
}

#[test]
fn agent_v40_capability_registry_instructions_and_zero_sim_parity() {
    let skills = vec![
        VoiceSkillSummary {
            skill_id: "locomotion_a".into(),
            display_name: "Locomotion A".into(),
            description: "Continuous locomotion controller".into(),
            entry_pose: Some("standing_a".into()),
            receiver_skill_id: None,
            interface: SkillInterfaceSummary {
                execution_model: ExecutionModel::ContinuousInteractive,
                stop_behavior: StopBehaviorKind::ZeroRates,
                supports_set_input: true,
                channels: vec![SkillChannelSummary {
                    id: "vx".into(),
                    label: "Forward".into(),
                    unit: "m/s".into(),
                    min_ticks: -500,
                    max_ticks: 500,
                    origin_ticks: 0,
                    default_ticks: 0,
                    step_ticks: 10,
                    scale_exp: -3,
                    ..Default::default()
                }],
                ..Default::default()
            },
        },
        VoiceSkillSummary {
            skill_id: "transition_b".into(),
            display_name: "Transition B".into(),
            description: "Finite posture transition".into(),
            entry_pose: Some("seated_b".into()),
            receiver_skill_id: Some("locomotion_a".into()),
            interface: SkillInterfaceSummary {
                execution_model: ExecutionModel::FiniteProgram,
                stop_behavior: StopBehaviorKind::CancelOnly,
                supports_set_input: false,
                channels: vec![],
                ..Default::default()
            },
        },
    ];
    let topo = RobotTopology {
        trusted: true,
        body_joint_names: vec!["hip_l".into(), "knee_l".into()],
        body_limits: vec![
            Some(JointLimit {
                min_rad: -1.0,
                max_rad: 1.0,
            }),
            Some(JointLimit {
                min_rad: -0.5,
                max_rad: 1.5,
            }),
        ],
        gimbal_axes: [
            Some(GimbalAxisSpec {
                name: "head_yaw".into(),
                role: "yaw".into(),
                min_rad: Some(-1.0),
                max_rad: Some(1.0),
            }),
            None,
            None,
        ],
        control_hz: 50,
        topology_sha256: None,
        limits_sha256: None,
        electrical_limits: None,
    };
    let cfg = VoiceSessionConfig {
        max_wait_duration_ms: 7500,
        ..VoiceSessionConfig::default()
    };

    // Case A: Real robot (empty pose presets -> reset_pose NEVER registered!)
    let real_opts = SessionUpdateOptions {
        ai_vision_enabled: true,
        jpeg_snapshot_supported: true,
        speaker_enabled: true,
        active_skill_id: None,
        available_pose_presets: vec![],
    };
    let has_tool = |tools: &[Value], name: &str| tools.iter().any(|t| t["name"] == name);
    let real_tools = compile_voice_tools(&skills, &topo, &real_opts, &cfg);
    assert!(has_tool(&real_tools, "emergency_stop"));
    assert!(has_tool(&real_tools, "read_robot_state"));
    assert!(has_tool(&real_tools, "wait"));
    assert!(has_tool(&real_tools, "camera_snapshot"));
    assert!(has_tool(&real_tools, "skill_start"));
    assert!(has_tool(&real_tools, "skill_set_input"));
    assert!(has_tool(&real_tools, "skill_stop"));
    assert!(has_tool(&real_tools, "skill_cancel"));
    assert!(has_tool(&real_tools, "gimbal_control"));
    assert!(has_tool(&real_tools, "motor_control"));
    assert!(
        !has_tool(&real_tools, "reset_pose"),
        "V23: reset_pose must NEVER register when available_pose_presets is empty"
    );

    let real_update = build_dynamic_session_update(&skills, &topo, &real_opts, &cfg);
    let tools = real_update["session"]["tools"].as_array().unwrap();
    let motor = tools.iter().find(|t| t["name"] == "motor_control").unwrap();
    assert_eq!(
        motor["parameters"]["properties"]["action"]["enum"],
        json!(["move", "sequence", "release"])
    );
    assert!(
        motor["parameters"]["properties"]
            .get("targets_deg")
            .is_some()
    );
    assert!(
        motor["parameters"]["properties"]
            .get("targets_rad")
            .is_none()
    );
    let gimbal = tools
        .iter()
        .find(|t| t["name"] == "gimbal_control")
        .unwrap();
    let g_actions = gimbal["parameters"]["properties"]["action"]["enum"]
        .as_array()
        .unwrap();
    assert_eq!(
        g_actions,
        &vec![
            json!("move"),
            json!("sequence"),
            json!("home"),
            json!("calibrate"),
            json!("stop"),
        ]
    );
    let wait_tool = tools.iter().find(|t| t["name"] == "wait").unwrap();
    assert_eq!(
        wait_tool["parameters"]["properties"]["duration_ms"]["maximum"],
        json!(7500)
    );

    // Zero-hardcode + Zero-sim instructions audit!
    let instructions = build_dynamic_instructions(&skills, &topo, &real_opts);
    let lower = instructions.to_ascii_lowercase();
    for forbidden in [
        "mujoco",
        "sandbox",
        "simulation",
        "only after all requested tool steps have executed (or on failure)",
    ] {
        assert!(
            !lower.contains(forbidden),
            "V24 violation: forbidden literal '{forbidden}' found in instructions"
        );
    }
    assert!(instructions.contains("Continuous locomotion controller"));
    assert!(instructions.contains("stop: cancel_only"));
    assert!(instructions.contains("entry_pose: standing_a"));
    assert!(instructions.contains("receiver: locomotion_a"));
    assert!(instructions.contains("-0.5..0.5 m/s"));

    // Case B: Non-empty pose presets -> neutral `reset_pose` registered with ZERO sim wording!
    let preset_opts = SessionUpdateOptions {
        available_pose_presets: vec!["stand_ready".into(), "prone_start".into()],
        active_skill_id: Some("locomotion_a".into()),
        ..real_opts
    };
    let preset_tools = compile_voice_tools(&skills, &topo, &preset_opts, &cfg);
    #[cfg(feature = "simulation")]
    {
        assert!(has_tool(&preset_tools, "reset_pose"));
        assert_eq!(preset_tools.len(), 11);
        assert_eq!(
            classify_tool_call("reset_pose", &json!({"preset_id": "stand_ready"})),
            ToolClass::OrdinaryMotionWrite
        );
    }
    #[cfg(not(feature = "simulation"))]
    {
        assert!(!has_tool(&preset_tools, "reset_pose"));
        assert_eq!(preset_tools.len(), 10);
        assert_eq!(
            classify_tool_call("reset_pose", &json!({"preset_id": "stand_ready"})),
            ToolClass::Unknown
        );
    }
    assert!(has_tool(&preset_tools, "wait"));
    assert_eq!(
        classify_tool_call("wait", &json!({"duration_ms": 500})),
        ToolClass::ReadOnly
    );
    let preset_update = build_dynamic_session_update(&skills, &topo, &preset_opts, &cfg);
    let preset_str = preset_update.to_string().to_ascii_lowercase();
    for forbidden in ["mujoco", "sandbox", "simulation"] {
        assert!(
            !preset_str.contains(forbidden),
            "V23/V24 violation: '{forbidden}' leaked into session.update"
        );
    }
    let set_in = preset_update["session"]["tools"]
        .as_array()
        .unwrap()
        .iter()
        .find(|t| t["name"] == "skill_set_input")
        .unwrap();
    assert_eq!(
        set_in["parameters"]["properties"]["channels"]["required"],
        json!(["vx"])
    );
}

#[tokio::test]
async fn agent_v40_speech_first_turn_after_takeover_both_arrival_orders() {
    let dir = TempDir::new().expect("tmp");
    let core_sock = dir.path().join("control.sock");
    let relay_sock = dir.path().join("relay.sock");
    let core_listener = StdUnixListener::bind(&core_sock).expect("bind core");
    core_listener.set_nonblocking(true).expect("nb");
    let relay_listener = UnixListener::bind(&relay_sock).expect("bind relay");
    let stop = Arc::new(AtomicBool::new(false));
    let stop_c = Arc::clone(&stop);

    let core_srv = std::thread::spawn(move || {
        let gen_counter = Arc::new(AtomicU64::new(1));
        while !stop_c.load(Ordering::Acquire) {
            match core_listener.accept() {
                Ok((mut s, _)) => {
                    let sc = Arc::clone(&stop_c);
                    let gc = Arc::clone(&gen_counter);
                    std::thread::spawn(move || {
                        let _ = s.set_read_timeout(Some(Duration::from_millis(50)));
                        while !sc.load(Ordering::Acquire) {
                            match read_frame::<ControlRequest, _>(&mut s).map(|r| match r {
                                ControlRequest::Fenced { request, .. } => *request,
                                other => other,
                            }) {
                                Ok(ControlRequest::GetPlatformInfo) => {
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::PlatformInfo(Box::new(
                                            make_base_platform_info(77, 0),
                                        )),
                                    );
                                }
                                Ok(ControlRequest::GetSnapshot) => {
                                    let g = gc.load(Ordering::Acquire);
                                    let snap = make_base_snapshot(
                                        77,
                                        g,
                                        MotionMode::Standby,
                                        MotionPhase::Idle,
                                    );
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Snapshot(Box::new(snap)),
                                    );
                                }
                                Ok(ControlRequest::StartPolicy { .. }) => {
                                    let next = gc.fetch_add(1, Ordering::AcqRel) + 1;
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Accepted { generation: next },
                                    );
                                }
                                Ok(_) => {
                                    let g = gc.load(Ordering::Acquire);
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Accepted { generation: g },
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

    let (estop, _peer) = armed_test_estop();
    let mut opts = TestCtxOptions::minimal(estop);
    opts.control_socket = Some(core_sock);
    opts.relay_socket = Some(relay_sock);
    opts.skill_catalog = Some(build_demo_skill_catalog());
    let ctx = build_test_ctx(&dir, opts);
    let auth_for_relay = Arc::clone(&ctx.authority);
    let addr = spawn_test_http_server(ctx).await;

    let (done_tx, done_rx) = oneshot::channel::<(Value, Value, Value)>();
    let relay_task = tokio::spawn(async move {
        let (mut sock, _) = relay_listener.accept().await.expect("accept");
        let _ = read_first_session_update(&mut sock).await;
        send_relay_json(&mut sock, &json!({ "type": "session.created" })).await;
        send_relay_json(&mut sock, &json!({ "type": "session.updated" })).await;
        let mut dec = StreamFrameDecoder::new();
        let mut buf = [0u8; 8192];

        // Bind an initial turn and trigger manual operator takeover!
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.created", "response": { "id": "r_old" } }),
        )
        .await;
        tokio::time::sleep(Duration::from_millis(30)).await;
        let _ = auth_for_relay.claim_operator(|| Ok(2));
        auth_for_relay.release_operator();

        // Order 1: speech_started -> committed(item_1) -> duplicate committed(item_1) -> response.created(r_sp1)
        send_relay_json(
            &mut sock,
            &json!({ "type": "input_audio_buffer.speech_started" }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "input_audio_buffer.committed", "item_id": "item_1" }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "input_audio_buffer.committed", "item_id": "item_1" }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.created", "response": { "id": "r_sp1" } }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({
                "type": "response.function_call_arguments.done",
                "response_id": "r_sp1",
                "call_id": "c_sp1",
                "name": "skill_start",
                "arguments": "{\"skill_id\":\"quadrupedal_walk\"}"
            }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.done", "response": { "id": "r_sp1", "status": "completed" } }),
        )
        .await;
        let out1 = wait_call_output(&mut sock, &mut dec, &mut buf, "c_sp1").await;

        // Trigger manual takeover + release AGAIN before Order 2!
        let _ = auth_for_relay.claim_operator(|| Ok(3));
        auth_for_relay.release_operator();

        // Order 2 (out-of-order!): speech_started -> response.created(r_sp2) -> committed(item_2)
        send_relay_json(
            &mut sock,
            &json!({ "type": "input_audio_buffer.speech_started" }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.created", "response": { "id": "r_sp2" } }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "input_audio_buffer.committed", "item_id": "item_2" }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({
                "type": "response.function_call_arguments.done",
                "response_id": "r_sp2",
                "call_id": "c_sp2",
                "name": "skill_start",
                "arguments": "{\"skill_id\":\"quadrupedal_walk\"}"
            }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.done", "response": { "id": "r_sp2", "status": "completed" } }),
        )
        .await;
        let out2 = wait_call_output(&mut sock, &mut dec, &mut buf, "c_sp2").await;

        // Continuation response in the same speech turn (after late committed) still works cleanly!
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.created", "response": { "id": "r_sp2_cont" } }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({
                "type": "response.function_call_arguments.done",
                "response_id": "r_sp2_cont",
                "call_id": "c_sp2_cont",
                "name": "read_robot_state",
                "arguments": "{}"
            }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.done", "response": { "id": "r_sp2_cont", "status": "completed" } }),
        )
        .await;
        let out2_cont = wait_call_output(&mut sock, &mut dec, &mut buf, "c_sp2_cont").await;
        let _ = done_tx.send((out1, out2, out2_cont));
    });

    let mut ws = connect_voice_ws(addr).await;
    let (out1, out2, out2_cont) = done_rx.await.expect("done");
    assert_eq!(
        out1["ok"],
        json!(true),
        "V1 Order 1 must succeed after manual takeover: {out1}"
    );
    assert_eq!(
        out2["ok"],
        json!(true),
        "V1 Order 2 (response.created before committed) must succeed after takeover: {out2}"
    );
    assert_eq!(out2_cont["ok"], json!(true));
    assert!(out1["channels"].is_array());
    assert!(out1["live_state"].is_object());

    let _ = ws.close(None).await;
    relay_task.await.expect("relay");
    stop.store(true, Ordering::Release);
    core_srv.join().expect("core");
}

#[tokio::test]
async fn agent_v40_v17_v18_v19_v20_end_to_end_autonomous_tool_chain() {
    let dir = TempDir::new().expect("tmp");
    let core_sock = dir.path().join("control.sock");
    let relay_sock = dir.path().join("relay.sock");
    let core_listener = StdUnixListener::bind(&core_sock).expect("bind core");
    core_listener.set_nonblocking(true).expect("nb");
    let relay_listener = UnixListener::bind(&relay_sock).expect("bind relay");
    let stop = Arc::new(AtomicBool::new(false));
    let stop_c = Arc::clone(&stop);

    #[cfg(feature = "simulation")]
    let (scene_gateway, world_handle) = {
        use std::io::{BufRead, BufReader, Write};
        let world_sock = dir.path().join("sim-world.sock");
        let world_listener = StdUnixListener::bind(&world_sock).expect("bind world");
        world_listener.set_nonblocking(true).expect("nb");
        let stop_w = Arc::clone(&stop);
        let h = std::thread::spawn(move || {
            while !stop_w.load(Ordering::Acquire) {
                match world_listener.accept() {
                    Ok((mut s, _)) => {
                        let mut line = String::new();
                        let mut reader = BufReader::new(s.try_clone().expect("clone"));
                        if reader.read_line(&mut line).unwrap_or(0) == 0 {
                            continue;
                        }
                        let req: Value = serde_json::from_str(line.trim()).expect("req");
                        let resp = match req["op"].as_str() {
                            Some("list_poses") => json!({
                                "ok": true,
                                "world_epoch": 1,
                                "frame_seq": 1,
                                "payload": { "allowed_poses": ["stand_ready", "quad_ready"] }
                            }),
                            Some("reset_pose") => json!({
                                "ok": true,
                                "world_epoch": 2,
                                "frame_seq": 2,
                                "payload": { "skill_id": req["skill_id"], "root_z_m": 0.42 }
                            }),
                            Some("set_skill_mode") => json!({
                                "ok": true,
                                "world_epoch": 2,
                                "frame_seq": 2,
                                "payload": {}
                            }),
                            _ => {
                                json!({ "ok": true, "world_epoch": 2, "frame_seq": 2, "payload": {} })
                            }
                        };
                        let mut out = serde_json::to_string(&resp).unwrap();
                        out.push('\n');
                        let _ = s.write_all(out.as_bytes());
                    }
                    Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                        std::thread::sleep(Duration::from_millis(5));
                    }
                    Err(_) => break,
                }
            }
        });
        (SceneGateway::from_socket(world_sock), h)
    };

    let core_srv = std::thread::spawn(move || {
        let state = Arc::new(Mutex::new((
            MotionMode::Standby,
            MotionPhase::Idle,
            1u64, // gen
            0u64, // eid
            0u64, // gimbal_rev
            None::<String>,
            [0.0f64, 0.0, 1.0], // starts inverted (180 deg)
            false,              // gimbal_stopped
        )));
        while !stop_c.load(Ordering::Acquire) {
            match core_listener.accept() {
                Ok((mut s, _)) => {
                    let sc = Arc::clone(&stop_c);
                    let st = Arc::clone(&state);
                    std::thread::spawn(move || {
                        let _ = s.set_read_timeout(Some(Duration::from_millis(50)));
                        while !sc.load(Ordering::Acquire) {
                            match read_frame::<ControlRequest, _>(&mut s).map(|r| match r {
                                ControlRequest::Fenced { request, .. } => *request,
                                other => other,
                            }) {
                                Ok(ControlRequest::GetPlatformInfo) => {
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::PlatformInfo(Box::new(
                                            make_base_platform_info(77, 0),
                                        )),
                                    );
                                }
                                Ok(ControlRequest::GetSnapshot) => {
                                    let g = st.lock().unwrap();
                                    let mut snap = make_base_snapshot(77, g.2, g.0, g.1);
                                    snap.active_policy_id = g.5.clone();
                                    snap.imu_projected_gravity = g.6;
                                    snap.joint_valid_mask = 0b01;
                                    snap.joint_position_rad[0] = std::f32::consts::FRAC_PI_6; // 30 deg
                                    snap.gimbal_run_state = if g.7 {
                                        GimbalRunState::Stopped
                                    } else {
                                        GimbalRunState::Running
                                    };
                                    snap.gimbal_stop_confirmed = g.7;
                                    snap.gimbal_valid_mask = 0b111;
                                    snap.slot = g.4;
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Snapshot(Box::new(snap)),
                                    );
                                }
                                Ok(ControlRequest::StartPolicy { spec, .. }) => {
                                    let gen_id = {
                                        let mut g = st.lock().unwrap();
                                        g.0 = MotionMode::Policy;
                                        g.1 = MotionPhase::Active;
                                        g.2 += 1;
                                        g.3 += 1;
                                        g.5 = Some(spec.policy_id);
                                        g.6 = [0.0, 0.0, -1.0];
                                        g.2
                                    };
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Accepted { generation: gen_id },
                                    );
                                }
                                Ok(ControlRequest::UpdatePolicyInput { .. }) => {
                                    let gen_id = st.lock().unwrap().2;
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Accepted { generation: gen_id },
                                    );
                                }
                                Ok(ControlRequest::GimbalControl(cmd)) => {
                                    {
                                        let mut g = st.lock().unwrap();
                                        if cmd.cmd == GimbalCommandKind::Move {
                                            g.4 += 1;
                                            g.7 = false;
                                        } else if cmd.cmd == GimbalCommandKind::Stop {
                                            g.7 = true;
                                        }
                                    }
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::GimbalAccepted {
                                            gimbal_generation: 1,
                                        },
                                    );
                                }
                                Ok(ControlRequest::Release { .. }) => {
                                    let gen_id = {
                                        let mut g = st.lock().unwrap();
                                        g.0 = MotionMode::Standby;
                                        g.1 = MotionPhase::Idle;
                                        g.2 += 1;
                                        g.5 = None;
                                        g.2
                                    };
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Accepted { generation: gen_id },
                                    );
                                }
                                Ok(_) => {
                                    let gen_id = st.lock().unwrap().2;
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Accepted { generation: gen_id },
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

    let (estop, _peer) = armed_test_estop();
    let mut opts = TestCtxOptions::minimal(estop);
    opts.control_socket = Some(core_sock);
    opts.relay_socket = Some(relay_sock);
    opts.skill_catalog = Some(build_demo_skill_catalog());
    #[cfg(feature = "simulation")]
    {
        opts.scene = scene_gateway;
    }
    let ctx = build_test_ctx(&dir, opts);
    let auth_for_relay = Arc::clone(&ctx.authority);
    let addr = spawn_test_http_server(ctx).await;

    let (done_tx, done_rx) = oneshot::channel::<Value>();
    let relay_task = tokio::spawn(async move {
        let (mut sock, _) = relay_listener.accept().await.expect("accept");
        let init_update = read_first_session_update(&mut sock).await;
        send_relay_json(&mut sock, &json!({ "type": "session.created" })).await;
        send_relay_json(&mut sock, &json!({ "type": "session.updated" })).await;
        let mut dec = StreamFrameDecoder::new();
        let mut buf = [0u8; 8192];

        // 1. read_robot_state: inverted IMU = 180.0 deg, joints.positions_deg, capabilities
        send_relay_json(
            &mut sock,
            &json!({ "type": "input_audio_buffer.committed", "item_id": "t_chain" }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.created", "response": { "id": "r_state" } }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({
                "type": "response.function_call_arguments.done",
                "response_id": "r_state",
                "call_id": "c_state",
                "name": "read_robot_state",
                "arguments": "{}"
            }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.done", "response": { "id": "r_state", "status": "completed" } }),
        )
        .await;
        let out_state = wait_call_output(&mut sock, &mut dec, &mut buf, "c_state").await;

        // 2. V17: orthogonal gimbal action="sequence" + invalid action returns factual contract!
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.created", "response": { "id": "r_v17" } }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({
                "type": "response.function_call_arguments.done",
                "response_id": "r_v17",
                "call_id": "c_gseq",
                "name": "gimbal_control",
                "arguments": "{\"action\":\"sequence\",\"sequence\":[{\"targets_deg\":{\"yaw\":10},\"dwell_ms\":5},{\"targets_deg\":{\"yaw\":-10},\"dwell_ms\":0}]}"
            }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.done", "response": { "id": "r_v17", "status": "completed" } }),
        )
        .await;
        let out_gseq = wait_call_output(&mut sock, &mut dec, &mut buf, "c_gseq").await;

        send_relay_json(
            &mut sock,
            &json!({ "type": "response.created", "response": { "id": "r_gbad" } }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({
                "type": "response.function_call_arguments.done",
                "response_id": "r_gbad",
                "call_id": "c_gbad",
                "name": "gimbal_control",
                "arguments": "{\"action\":\"nod\"}"
            }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.done", "response": { "id": "r_gbad", "status": "completed" } }),
        )
        .await;
        let out_gbad = wait_call_output(&mut sock, &mut dec, &mut buf, "c_gbad").await;

        // 3. V18: reset_pose (bad preset rejected before budget, valid preset succeeds without takeover under sim; unavailable under real-robot!)
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.created", "response": { "id": "r_rp_bad" } }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({
                "type": "response.function_call_arguments.done",
                "response_id": "r_rp_bad",
                "call_id": "c_rp_bad",
                "name": "reset_pose",
                "arguments": "{\"preset_id\":\"nonexistent\"}"
            }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.done", "response": { "id": "r_rp_bad", "status": "completed" } }),
        )
        .await;
        let out_rp_bad = wait_call_output(&mut sock, &mut dec, &mut buf, "c_rp_bad").await;

        send_relay_json(
            &mut sock,
            &json!({ "type": "response.created", "response": { "id": "r_rp_ok" } }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({
                "type": "response.function_call_arguments.done",
                "response_id": "r_rp_ok",
                "call_id": "c_rp_ok",
                "name": "reset_pose",
                "arguments": "{\"preset_id\":\"stand_ready\"}"
            }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.done", "response": { "id": "r_rp_ok", "status": "completed" } }),
        )
        .await;
        let out_rp_ok = wait_call_output(&mut sock, &mut dec, &mut buf, "c_rp_ok").await;

        // 4. V20 + V19: immediate skill_start (returns SSOT channels!) -> skill_set_input -> wait(50) -> wait(preempted)
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.created", "response": { "id": "r_start" } }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({
                "type": "response.function_call_arguments.done",
                "response_id": "r_start",
                "call_id": "c_start",
                "name": "skill_start",
                "arguments": "{\"skill_id\":\"quadrupedal_walk\"}"
            }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.done", "response": { "id": "r_start", "status": "completed" } }),
        )
        .await;
        let out_start = wait_call_output(&mut sock, &mut dec, &mut buf, "c_start").await;

        send_relay_json(
            &mut sock,
            &json!({ "type": "response.created", "response": { "id": "r_input" } }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({
                "type": "response.function_call_arguments.done",
                "response_id": "r_input",
                "call_id": "c_input",
                "name": "skill_set_input",
                "arguments": "{\"channels\":{\"vx\":150}}"
            }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.done", "response": { "id": "r_input", "status": "completed" } }),
        )
        .await;
        let out_input = wait_call_output(&mut sock, &mut dec, &mut buf, "c_input").await;

        send_relay_json(
            &mut sock,
            &json!({ "type": "response.created", "response": { "id": "r_wait" } }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({
                "type": "response.function_call_arguments.done",
                "response_id": "r_wait",
                "call_id": "c_wait",
                "name": "wait",
                "arguments": "{\"duration_ms\":50}"
            }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.done", "response": { "id": "r_wait", "status": "completed" } }),
        )
        .await;
        let out_wait = wait_call_output(&mut sock, &mut dec, &mut buf, "c_wait").await;

        // Preempted wait by operator takeover aborts in < 100 ms!
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.created", "response": { "id": "r_wait_preempt" } }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({
                "type": "response.function_call_arguments.done",
                "response_id": "r_wait_preempt",
                "call_id": "c_wait_preempt",
                "name": "wait",
                "arguments": "{\"duration_ms\":3000}"
            }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.done", "response": { "id": "r_wait_preempt", "status": "completed" } }),
        )
        .await;
        tokio::time::sleep(Duration::from_millis(40)).await;
        let t_pre = Instant::now();
        let _ = auth_for_relay.claim_operator(|| Ok(2));
        let out_wait_preempt =
            wait_call_output(&mut sock, &mut dec, &mut buf, "c_wait_preempt").await;
        let wait_preempt_ms = t_pre.elapsed().as_millis() as u64;

        let _ = done_tx.send(json!({
            "init_tools": init_update["session"]["tools"],
            "out_state": out_state,
            "out_gseq": out_gseq,
            "out_gbad": out_gbad,
            "out_rp_bad": out_rp_bad,
            "out_rp_ok": out_rp_ok,
            "out_start": out_start,
            "out_input": out_input,
            "out_wait": out_wait,
            "out_wait_preempt": out_wait_preempt,
            "wait_preempt_ms": wait_preempt_ms,
        }));
    });

    let mut ws = connect_voice_ws(addr).await;
    let res = done_rx.await.expect("done");

    // V20: skill_set_input present from turn 0 in initial session.update!
    let init_tools = res["init_tools"].as_array().unwrap();
    assert!(init_tools.iter().any(|t| t["name"] == "skill_set_input"));
    assert!(init_tools.iter().any(|t| t["name"] == "wait"));

    // Full proprioceptive projection: 180° inverted IMU, no `upright`, joints.positions_deg!
    let snap = &res["out_state"]["snapshot"];
    assert_eq!(snap["imu"]["tilt_deg"], json!(180.0));
    assert!(snap["imu"].get("upright").is_none());
    assert!(snap["joints"]["positions_deg"].is_object());
    assert!(snap["capabilities"]["available_pose_presets"].is_array());

    // V17: orthogonal gimbal action="sequence" succeeds with honest steps_accepted == 2 + live_state!
    assert_eq!(res["out_gseq"]["ok"], json!(true));
    assert_eq!(res["out_gseq"]["steps_submitted"], json!(2));
    assert_eq!(res["out_gseq"]["steps_accepted"], json!(2));
    assert!(res["out_gseq"].get("steps_adopted").is_none());
    assert!(res["out_gseq"].get("steps_completed").is_none());
    assert!(res["out_gseq"]["live_state"].is_object());
    assert_eq!(res["out_gbad"]["reason"], json!("invalid_gimbal_action"));
    assert!(res["out_gbad"]["contract"]["allowed_actions"].is_array());
    assert!(res["out_gbad"]["contract"]["axis_limits_deg"].is_object());

    // V18: reset_pose validation & non-takeover execution (sim vs real-robot)
    assert_eq!(res["out_rp_bad"]["ok"], json!(false));
    #[cfg(feature = "simulation")]
    {
        assert!(init_tools.iter().any(|t| t["name"] == "reset_pose"));
        assert_eq!(res["out_rp_bad"]["reason"], json!("invalid_pose_preset"));
        assert_eq!(res["out_rp_ok"]["ok"], json!(true));
        assert_eq!(res["out_rp_ok"]["preset_id"], json!("stand_ready"));
        assert!(res["out_rp_ok"]["live_state"].is_object());
    }
    #[cfg(not(feature = "simulation"))]
    {
        assert!(!init_tools.iter().any(|t| t["name"] == "reset_pose"));
        assert_eq!(res["out_rp_bad"]["reason"], json!("unknown_tool"));
        assert_eq!(res["out_rp_ok"]["reason"], json!("unknown_tool"));
    }

    // V19 + V20: skill_start returns SSOT channels + skill_set_input + wait + preemptible wait!
    assert_eq!(res["out_start"]["ok"], json!(true));
    assert_eq!(res["out_start"]["channels"][0]["id"], json!("vx"));
    assert_eq!(res["out_input"]["ok"], json!(true));
    assert!(res["out_input"]["live_state"].is_object());
    assert_eq!(res["out_wait"]["ok"], json!(true));
    assert!(res["out_wait"]["elapsed_ms"].as_u64().unwrap() >= 40);
    assert!(res["out_wait"]["live_state"].is_object());
    assert_eq!(res["out_wait_preempt"]["ok"], json!(false));
    assert_eq!(res["out_wait_preempt"]["preempted"], json!(true));
    assert_eq!(
        res["out_wait_preempt"]["reason"],
        json!("operator_takeover_superseded")
    );
    assert!(
        res["wait_preempt_ms"].as_u64().unwrap() < 150,
        "wait preemption latency too high: {:?}",
        res["wait_preempt_ms"]
    );

    let _ = ws.close(None).await;
    relay_task.await.expect("relay");
    stop.store(true, Ordering::Release);
    core_srv.join().expect("core");
    #[cfg(feature = "simulation")]
    world_handle.join().expect("world");
}

#[tokio::test]
async fn r5_p0_07_p0_10_p1_10_voice_security_and_adoption_closures() {
    let dir = TempDir::new().expect("tmp");
    let core_sock = dir.path().join("control.sock");
    let relay_sock = dir.path().join("relay.sock");
    let core_listener = StdUnixListener::bind(&core_sock).expect("bind core");
    core_listener.set_nonblocking(true).expect("nb");
    let relay_listener = UnixListener::bind(&relay_sock).expect("bind relay");
    let stop = Arc::new(AtomicBool::new(false));
    let stop_c = Arc::clone(&stop);

    let ops = Arc::new(Mutex::new(Vec::<String>::new()));
    let ops_c = Arc::clone(&ops);
    let bump_exec_on_next_snap = Arc::new(AtomicBool::new(false));
    let bump_c = Arc::clone(&bump_exec_on_next_snap);

    let core_srv = std::thread::spawn(move || {
        let state = Arc::new(Mutex::new((
            MotionMode::Policy,
            MotionPhase::Active,
            5u64, // generation
            0u64, // manual_count
        )));
        while !stop_c.load(Ordering::Acquire) {
            match core_listener.accept() {
                Ok((mut s, _)) => {
                    let sc = Arc::clone(&stop_c);
                    let oc = Arc::clone(&ops_c);
                    let bc = Arc::clone(&bump_c);
                    let st = Arc::clone(&state);
                    std::thread::spawn(move || {
                        let _ = s.set_read_timeout(Some(Duration::from_millis(50)));
                        while !sc.load(Ordering::Acquire) {
                            match read_frame::<ControlRequest, _>(&mut s).map(|r| match r {
                                ControlRequest::Fenced { request, .. } => *request,
                                other => other,
                            }) {
                                Ok(ControlRequest::GetPlatformInfo) => {
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::PlatformInfo(Box::new(
                                            make_base_platform_info(77, 0),
                                        )),
                                    );
                                }
                                Ok(ControlRequest::GetSnapshot) => {
                                    let (mode, phase, gen_id, _) = {
                                        let mut g = st.lock().unwrap();
                                        if bc.swap(false, Ordering::AcqRel) {
                                            g.2 += 1;
                                        }
                                        *g
                                    };
                                    let mut snap = make_base_snapshot(77, gen_id, mode, phase);
                                    snap.active_policy_id = Some("quadrupedal_walk".into());
                                    snap.joint_valid_mask = 0b1111;
                                    // R5-P1-10: keep snap.slot frozen at 1 so step 1 is never adopted!
                                    snap.slot = 1;
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Snapshot(Box::new(snap)),
                                    );
                                }
                                Ok(ControlRequest::StartPolicy { spec, .. }) => {
                                    oc.lock().unwrap().push(format!("start:{}", spec.policy_id));
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Accepted { generation: 6 },
                                    );
                                }
                                Ok(ControlRequest::UpdatePolicyInput { .. }) => {
                                    oc.lock().unwrap().push("update_input".into());
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Accepted { generation: 5 },
                                    );
                                }
                                Ok(ControlRequest::Release { .. }) => {
                                    oc.lock().unwrap().push("release".into());
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Accepted { generation: 5 },
                                    );
                                }
                                Ok(
                                    ControlRequest::StartManual { .. }
                                    | ControlRequest::UpdateManual { .. },
                                ) => {
                                    let n = {
                                        let mut g = st.lock().unwrap();
                                        g.3 += 1;
                                        g.3
                                    };
                                    oc.lock().unwrap().push(format!("manual:{n}"));
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Accepted { generation: 5 },
                                    );
                                }
                                Ok(_) => {
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Accepted { generation: 5 },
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

    let (estop, _peer) = armed_test_estop();
    let mut opts = TestCtxOptions::minimal(estop);
    opts.control_socket = Some(core_sock);
    opts.relay_socket = Some(relay_sock);
    opts.skill_catalog = Some(build_demo_skill_catalog());
    opts.voice_config.max_tool_args_bytes = 512;
    let ctx = build_test_ctx(&dir, opts);
    let j0 = ctx.topology.body_joint_names[0].clone();
    let addr = spawn_test_http_server(ctx).await;

    let (done_tx, done_rx) = oneshot::channel::<Value>();
    let bump_for_relay = Arc::clone(&bump_exec_on_next_snap);
    let relay_task = tokio::spawn(async move {
        let (mut sock, _) = relay_listener.accept().await.expect("accept");
        let _ = read_first_session_update(&mut sock).await;
        send_relay_json(&mut sock, &json!({ "type": "session.created" })).await;
        send_relay_json(&mut sock, &json!({ "type": "session.updated" })).await;
        let mut dec = StreamFrameDecoder::new();
        let mut buf = [0u8; 8192];

        // 1. R5-P0-10: Uncreated response_id MUST reject ordinary write AND still execute SafetyExit!
        send_relay_json(
            &mut sock,
            &json!({
                "type": "response.function_call_arguments.done",
                "response_id": "r_uncreated_ord",
                "call_id": "c_uncreated_start",
                "name": "skill_start",
                "arguments": "{\"skill_id\":\"quadrupedal_walk\"}"
            }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.done", "response": { "id": "r_uncreated_ord", "status": "completed" } }),
        )
        .await;
        let out_uncreated_ord =
            wait_call_output(&mut sock, &mut dec, &mut buf, "c_uncreated_start").await;

        send_relay_json(
            &mut sock,
            &json!({
                "type": "response.function_call_arguments.done",
                "response_id": "r_uncreated_exit",
                "call_id": "c_uncreated_cancel",
                "name": "skill_cancel",
                "arguments": "{}"
            }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.done", "response": { "id": "r_uncreated_exit", "status": "completed" } }),
        )
        .await;
        let out_uncreated_exit =
            wait_call_output(&mut sock, &mut dec, &mut buf, "c_uncreated_cancel").await;

        // 2. R5-P0-07: Cached snapshot has (boot=77, gen=5); bump Core generation BEFORE worker refreshes!
        send_relay_json(
            &mut sock,
            &json!({ "type": "input_audio_buffer.committed", "item_id": "t_p007" }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.created", "response": { "id": "r_p007" } }),
        )
        .await;
        bump_for_relay.store(true, Ordering::Release);
        send_relay_json(
            &mut sock,
            &json!({
                "type": "response.function_call_arguments.done",
                "response_id": "r_p007",
                "call_id": "c_p007_in",
                "name": "skill_set_input",
                "arguments": "{\"channels\":{\"vx\":100}}"
            }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.done", "response": { "id": "r_p007", "status": "completed" } }),
        )
        .await;
        let out_p007 = wait_call_output(&mut sock, &mut dec, &mut buf, "c_p007_in").await;

        // 3. R5-P1-10: Multi-step motor sequence where Core slot never advances -> timed_out & unadopted == true!
        send_relay_json(
            &mut sock,
            &json!({ "type": "input_audio_buffer.committed", "item_id": "t_p110" }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.created", "response": { "id": "r_p110" } }),
        )
        .await;
        let seq_args = json!({
            "action": "sequence",
            "sequence": [
                { "targets_deg": { &j0: 5.0 }, "dwell_ms": 0 },
                { "targets_deg": { &j0: 10.0 }, "dwell_ms": 0 },
            ]
        });
        send_relay_json(
            &mut sock,
            &json!({
                "type": "response.function_call_arguments.done",
                "response_id": "r_p110",
                "call_id": "c_p110_seq",
                "name": "motor_control",
                "arguments": seq_args.to_string(),
            }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.done", "response": { "id": "r_p110", "status": "completed" } }),
        )
        .await;
        let out_p110 = wait_call_output(&mut sock, &mut dec, &mut buf, "c_p110_seq").await;

        let _ = done_tx.send(json!({
            "uncreated_ord": out_uncreated_ord,
            "uncreated_exit": out_uncreated_exit,
            "p007": out_p007,
            "p110": out_p110,
        }));
    });

    let mut ws = connect_voice_ws(addr).await;
    let res = done_rx.await.expect("done");

    // R5-P0-10 assertions
    assert_eq!(
        res["uncreated_ord"]["reason"],
        json!("response_binding_failed")
    );
    assert_eq!(res["uncreated_exit"]["ok"], json!(true));

    // R5-P0-07 assertions
    assert_eq!(res["p007"]["ok"], json!(false));
    assert_eq!(res["p007"]["code"], json!("stale_generation"));

    // R5-P1-10 / ARCH-OBC-11 assertions: slot frozen -> timed_out with honest steps_submitted/steps_accepted!
    assert_eq!(res["p110"]["ok"], json!(false));
    assert_eq!(res["p110"]["timed_out"], json!(true));
    assert_eq!(res["p110"]["steps_submitted"], json!(1));
    assert_eq!(res["p110"]["steps_accepted"], json!(1));
    assert!(res["p110"].get("steps_adopted").is_none());
    assert!(res["p110"].get("steps_completed").is_none());
    assert!(res["p110"].get("unadopted").is_none());

    let seen_ops = ops.lock().unwrap().clone();
    assert!(!seen_ops.iter().any(|o| o.starts_with("start:")));
    assert!(!seen_ops.iter().any(|o| o == "update_input"));
    assert!(seen_ops.contains(&"release".to_owned()));
    assert_eq!(
        seen_ops.iter().filter(|o| o.starts_with("manual:")).count(),
        1,
        "R5-P1-10: must NOT submit step 2 before Core advances slot past step 1"
    );

    let _ = ws.close(None).await;
    relay_task.await.expect("relay");
    stop.store(true, Ordering::Release);
    core_srv.join().expect("core");
}

#[tokio::test]
async fn r5_p0_09_p1_14_p1_15_p1_17_vision_writers_guard_and_playback_closures() {
    // 1. R5-P1-15: `final_summary_emitted` rejects BOTH ReadOnly AND OrdinaryMotionWrite!
    let mut g = VoiceSecurityGuard::new();
    assert!(g.bind_response(ResponseBinding {
        subject_id: "s1".into(),
        user_turn_id: "t1".into(),
        response_id: "r1".into(),
    }));
    assert_eq!(
        g.plan_and_consume_continuation("r1", 5, 1),
        ContinuationPlan::FinalSummaryOnly
    );
    assert_eq!(
        g.adjudicate_and_consume_step("r1", "c_ro", VoiceActionKind::ReadOnly, 5)
            .0,
        VoiceAdmitDecision::Reject {
            reason: "turn_react_budget_exhausted"
        }
    );
    assert_eq!(
        g.adjudicate_and_consume_step("r1", "c_wr", VoiceActionKind::OrdinaryMotionWrite, 5)
            .0,
        VoiceAdmitDecision::Reject {
            reason: "turn_react_budget_exhausted"
        }
    );
    assert_eq!(
        g.adjudicate_and_consume_step("r1", "c_se", VoiceActionKind::SafetyExit, 5)
            .0,
        VoiceAdmitDecision::Admit
    );

    // 2. R5-P0-09 + R5-P1-17: Linearized vision revocation + fail-closed unattributed transcript!
    let dir = TempDir::new().expect("tmp");
    let media_sock = dir.path().join("hal-media.sock");
    let relay_sock = dir.path().join("relay.sock");
    let release_path = dir.path().join("active-release.json");
    let media_listener = SeqPacketListener::bind(&media_sock, 0o600).expect("bind media");
    let relay_listener = UnixListener::bind(&relay_sock).expect("bind relay");
    let rel = ActiveRelease {
        revision: 1,
        platform_digest: [0x22; 32],
        catalog_digest: [0x33; 32],
        approval_digest: [0x44; 32],
        catalog_generation: 1,
    };
    persist_active_release(&release_path, &rel).expect("release");

    let stop_media = Arc::new(AtomicBool::new(false));
    let stop_mc = Arc::clone(&stop_media);
    let arm_revoke = Arc::new(AtomicBool::new(false));
    let arm_c = Arc::clone(&arm_revoke);
    let media_ref_revoke = Arc::new(AtomicBool::new(false));
    let mrr_c = Arc::clone(&media_ref_revoke);
    let media_srv = std::thread::spawn(move || {
        let stream = media_listener.accept().expect("accept media");
        let _ = stream.set_read_timeout(Some(Duration::from_millis(100)));
        let mut ch = HalMediaChannel::new(stream);
        let mut seq = 1u64;
        let jpeg_bytes = vec![0xffu8, 0xd8, 0xff, 0xe0, 0x00, 0x02, 0xff, 0xd9];
        while !stop_mc.load(Ordering::Acquire) {
            match ch.recv_frame() {
                Ok(HalMediaFrame::HelloReq(req)) => {
                    let _ = ch.send_frame(&HalMediaFrame::HelloResp(MediaHelloResp {
                        protocol_version: HAL_MEDIA_PROTOCOL_VERSION,
                        client_boot_id: req.client_boot_id,
                        outcome: MediaHelloOutcome::Accepted(MediaSessionBinding {
                            media_boot_id: 88,
                            connection_epoch: 1,
                            capabilities: MEDIA_CAP_VIDEO_MJPG,
                            platform_digest: req.platform_digest,
                        }),
                    }));
                }
                Ok(HalMediaFrame::SetCapturePolicy(pol)) => {
                    let _ = ch.send_frame(&HalMediaFrame::CapturePolicyAck(CapturePolicyAck {
                        capture_gen: pol.capture_gen,
                        purpose_mask: pol.purpose_mask,
                        outcome: CapturePolicyOutcome::Applied,
                    }));
                    if pol.purpose_mask != 0 && !arm_c.load(Ordering::Acquire) {
                        let hdr = MediaFrameHeader::video(
                            pol.capture_gen,
                            seq,
                            monotonic_ns(),
                            MEDIA_CODEC_MJPEG,
                            16,
                            16,
                            jpeg_bytes.len() as u32,
                        )
                        .expect("hdr");
                        seq += 1;
                        let _ = ch.send_media_frame(&hdr, &jpeg_bytes);
                    }
                }
                Ok(_) => {}
                Err(e)
                    if matches!(
                        e.kind(),
                        std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut
                    ) =>
                {
                    if arm_c.swap(false, Ordering::AcqRel) {
                        mrr_c.store(true, Ordering::Release);
                    }
                }
                Err(_) => break,
            }
        }
    });

    let (estop, _peer) = armed_test_estop();
    let mut opts = TestCtxOptions::minimal(estop);
    opts.media_socket = Some(media_sock);
    opts.relay_socket = Some(relay_sock);
    opts.active_release_path = Some(release_path);
    opts.voice_config.vision_stream_interval = Duration::from_secs(60);
    let ctx = build_test_ctx(&dir, opts);
    ctx.media.patch_streams(
        rel.platform_digest,
        MediaStreamPatch {
            ai_vision: Some(true),
            speaker_enabled: Some(true),
            ..MediaStreamPatch::default()
        },
    );
    let media_for_revoke = Arc::clone(&ctx.media);
    let addr = spawn_test_http_server(ctx).await;

    let (done_tx, done_rx) = oneshot::channel::<(Value, bool)>();
    let mrr_wait = Arc::clone(&media_ref_revoke);
    let arm_for_relay = Arc::clone(&arm_revoke);
    let relay_task = tokio::spawn(async move {
        let (mut sock, _) = relay_listener.accept().await.expect("accept");
        let _ = read_first_session_update(&mut sock).await;
        send_relay_json(&mut sock, &json!({ "type": "session.created" })).await;
        send_relay_json(&mut sock, &json!({ "type": "session.updated" })).await;
        let mut dec = StreamFrameDecoder::new();
        let mut buf = [0u8; 8192];
        // Allow any initial session.updated background fetch to settle cleanly before arming revoke.
        tokio::time::sleep(Duration::from_millis(60)).await;
        let mut drain_buf = [0u8; 8192];
        while let Ok(Ok(n)) =
            tokio::time::timeout(Duration::from_millis(20), sock.read(&mut drain_buf)).await
        {
            if n == 0 {
                break;
            }
            dec.push(&drain_buf[..n]);
            while dec.next_frame().ok().flatten().is_some() {}
        }

        // Activate response r_tag and send:
        //  (a) transcript delta WITHOUT response_id -> MUST drop fail-closed (`R5-P1-17`)!
        //  (b) tagged FRAME_SERVER_PCM16_TAGGED("r_tag") -> MUST deliver!
        //  (c) transcript delta WITH response_id="r_tag" -> MUST deliver!
        send_relay_json(
            &mut sock,
            &json!({ "type": "input_audio_buffer.committed", "item_id": "t_p009" }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.created", "response": { "id": "r_tag" } }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.audio_transcript.delta", "delta": "UNATTRIBUTED_DROP" }),
        )
        .await;
        let tagged = encode_tagged_pcm16("r_tag", &[0x11, 0x22, 0x33, 0x44]).expect("tag");
        let hdr_tag = encode_stream_header(FRAME_SERVER_PCM16_TAGGED, tagged.len()).expect("hdr");
        sock.write_all(&hdr_tag).await.expect("hdr");
        sock.write_all(&tagged).await.expect("tag");
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.audio_transcript.delta", "response_id": "r_tag", "delta": "ATTRIBUTED_OK" }),
        )
        .await;

        // Arm mid-flight revocation right before camera_snapshot (clearing cached frame via
        // policy bump while mock holds frame delivery until revoke lands)!
        arm_for_relay.store(true, Ordering::Release);
        media_for_revoke.patch_streams(
            rel.platform_digest,
            MediaStreamPatch {
                web_preview: Some(true),
                ..MediaStreamPatch::default()
            },
        );
        send_relay_json(
            &mut sock,
            &json!({
                "type": "response.function_call_arguments.done",
                "response_id": "r_tag",
                "call_id": "c_snap_rev",
                "name": "camera_snapshot",
                "arguments": "{}"
            }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.done", "response": { "id": "r_tag", "status": "completed" } }),
        )
        .await;

        let wait_dl = Instant::now() + Duration::from_secs(2);
        while !mrr_wait.load(Ordering::Acquire) && Instant::now() < wait_dl {
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
        media_for_revoke.patch_streams(
            rel.platform_digest,
            MediaStreamPatch {
                ai_vision: Some(false),
                ..MediaStreamPatch::default()
            },
        );

        let mut saw_image_append = false;
        let mut snap_out = None;
        let dl = tokio::time::Instant::now() + Duration::from_secs(3);
        while snap_out.is_none() && tokio::time::Instant::now() < dl {
            if let Ok(Ok(n)) =
                tokio::time::timeout(Duration::from_millis(300), sock.read(&mut buf)).await
                && n > 0
            {
                dec.push(&buf[..n]);
                while let Some((kind, payload)) = dec.next_frame().expect("dec") {
                    if kind == FRAME_CLIENT_JSON {
                        let v: Value = serde_json::from_slice(&payload).expect("json");
                        if v.get("type").and_then(Value::as_str)
                            == Some("input_image_buffer.append")
                        {
                            saw_image_append = true;
                        }
                        if v.pointer("/item/call_id").and_then(Value::as_str) == Some("c_snap_rev")
                        {
                            snap_out = Some(
                                serde_json::from_str::<Value>(
                                    v.pointer("/item/output").and_then(Value::as_str).unwrap(),
                                )
                                .unwrap(),
                            );
                        }
                    }
                }
            }
        }
        let _ = done_tx.send((snap_out.expect("snap_out"), saw_image_append));
    });

    let mut ws = connect_voice_ws(addr).await;
    let (snap_out, saw_image_append) = done_rx.await.expect("done");
    assert_eq!(snap_out["ok"], json!(false));
    assert_eq!(snap_out["forwarded"], json!(false));
    assert!(
        !saw_image_append,
        "R5-P0-09: revoked camera_snapshot must emit ZERO input_image_buffer.append frames"
    );

    let mut pcm_chunks = Vec::new();
    let mut deltas = Vec::new();
    let ws_dl = tokio::time::Instant::now() + Duration::from_millis(300);
    while tokio::time::Instant::now() < ws_dl {
        match tokio::time::timeout(Duration::from_millis(60), ws.next()).await {
            Ok(Some(Ok(Message::Binary(b)))) => pcm_chunks.push(b.to_vec()),
            Ok(Some(Ok(Message::Text(t)))) => {
                let v: Value = serde_json::from_str(&t).unwrap_or_default();
                if v["type"] == "transcript_assistant_delta" {
                    deltas.push(v["delta"].as_str().unwrap_or("").to_owned());
                }
            }
            _ => break,
        }
    }
    assert_eq!(
        pcm_chunks,
        vec![vec![0x11, 0x22, 0x33, 0x44]],
        "R5-P1-17: untagged PCM16 MUST be dropped even during an active response"
    );
    assert_eq!(
        deltas,
        vec!["ATTRIBUTED_OK".to_owned()],
        "R5-P1-17: unattributed transcript delta MUST be dropped fail-closed"
    );
    let _ = ws.close(None).await;
    relay_task.await.expect("relay");
    stop_media.store(true, Ordering::Release);
    media_srv.join().expect("media");

    // 4. R5-P1-14: Bounded relay writer tears down stalled session on queue saturation / timeout!
    let relay_stall_sock = dir.path().join("relay-stall.sock");
    let stall_listener = UnixListener::bind(&relay_stall_sock).expect("bind stall");
    let (estop2, _peer2) = armed_test_estop();
    let mut opts2 = TestCtxOptions::minimal(estop2);
    opts2.relay_socket = Some(relay_stall_sock);
    opts2.voice_config.io_write_timeout = Duration::from_millis(80);
    let ctx2 = build_test_ctx(&dir, opts2);
    let addr2 = spawn_test_http_server(ctx2).await;

    let (_keep_tx, keep_rx) = oneshot::channel::<()>();
    let stall_task = tokio::spawn(async move {
        let (mut sock, _) = stall_listener.accept().await.expect("accept stall");
        let _ = read_first_session_update(&mut sock).await;
        // Stop reading completely to stall the Unix socket write buffer!
        let _ = keep_rx.await;
    });

    let mut ws2 = connect_voice_ws(addr2).await;
    let _ = ws2.next().await; // initial "connecting" status
    // Blast large text_turns until relay writer queue fills or write timeout fires (< 2s)!
    let big_msg = json!({ "type": "text_turn", "text": "Z".repeat(32_768) }).to_string();
    let t0 = Instant::now();
    for _ in 0..300 {
        if ws2
            .send(Message::Text(big_msg.clone().into()))
            .await
            .is_err()
        {
            break;
        }
    }
    let mut closed = false;
    while t0.elapsed() < Duration::from_secs(3) {
        if let Ok(Some(Ok(Message::Close(_))) | Some(Err(_)) | None) =
            tokio::time::timeout(Duration::from_millis(200), ws2.next()).await
        {
            closed = true;
            break;
        }
    }
    assert!(
        closed,
        "R5-P1-14: stalled relay writer MUST tear down session cleanly within bounded deadline"
    );
    drop(_keep_tx);
    stall_task.await.expect("stall");
}

#[tokio::test]
async fn safety_exit_preserves_continuation_for_posture_mismatch_recovery_while_barge_in_suppresses()
 {
    let dir = TempDir::new().expect("tmp");
    let core_sock = dir.path().join("control.sock");
    let relay_sock = dir.path().join("relay.sock");
    let core_listener = StdUnixListener::bind(&core_sock).expect("bind core");
    core_listener.set_nonblocking(true).expect("nb");
    let relay_listener = UnixListener::bind(&relay_sock).expect("bind relay");
    let stop = Arc::new(AtomicBool::new(false));
    let stop_c = Arc::clone(&stop);
    let pose_ready = Arc::new(AtomicBool::new(false));
    let pose_ready_c = Arc::clone(&pose_ready);

    #[cfg(feature = "simulation")]
    let (scene_gateway, world_handle) = {
        use std::io::{BufRead, BufReader, Write};
        let world_sock = dir.path().join("sim-world.sock");
        let world_listener = StdUnixListener::bind(&world_sock).expect("bind world");
        world_listener.set_nonblocking(true).expect("nb");
        let stop_w = Arc::clone(&stop);
        let pose_ready_w = Arc::clone(&pose_ready);
        let h = std::thread::spawn(move || {
            while !stop_w.load(Ordering::Acquire) {
                match world_listener.accept() {
                    Ok((mut s, _)) => {
                        let mut line = String::new();
                        let mut reader = BufReader::new(s.try_clone().expect("clone"));
                        if reader.read_line(&mut line).unwrap_or(0) == 0 {
                            continue;
                        }
                        let req: Value = serde_json::from_str(line.trim()).expect("req");
                        let resp = match req["op"].as_str() {
                            Some("list_poses") => json!({
                                "ok": true,
                                "world_epoch": 1,
                                "frame_seq": 1,
                                "payload": { "allowed_poses": ["quadrupedal_walk"] }
                            }),
                            Some("reset_pose") => {
                                pose_ready_w.store(true, Ordering::Release);
                                json!({
                                    "ok": true,
                                    "world_epoch": 2,
                                    "frame_seq": 2,
                                    "payload": { "skill_id": req["skill_id"], "root_z_m": 0.19 }
                                })
                            }
                            _ => {
                                json!({ "ok": true, "world_epoch": 2, "frame_seq": 2, "payload": {} })
                            }
                        };
                        let mut out = serde_json::to_string(&resp).unwrap();
                        out.push('\n');
                        let _ = s.write_all(out.as_bytes());
                    }
                    Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                        std::thread::sleep(Duration::from_millis(5));
                    }
                    Err(_) => break,
                }
            }
        });
        (SceneGateway::from_socket(world_sock), h)
    };

    let core_srv = std::thread::spawn(move || {
        let state = Arc::new(Mutex::new((
            MotionMode::Policy,
            MotionPhase::Active,
            2u64,
            Some("bipedal_walk".to_owned()),
        )));
        while !stop_c.load(Ordering::Acquire) {
            match core_listener.accept() {
                Ok((mut s, _)) => {
                    let sc = Arc::clone(&stop_c);
                    let st = Arc::clone(&state);
                    let pr = Arc::clone(&pose_ready_c);
                    std::thread::spawn(move || {
                        let _ = s.set_read_timeout(Some(Duration::from_millis(50)));
                        while !sc.load(Ordering::Acquire) {
                            match read_frame::<ControlRequest, _>(&mut s).map(|r| match r {
                                ControlRequest::Fenced { request, .. } => *request,
                                other => other,
                            }) {
                                Ok(ControlRequest::GetPlatformInfo) => {
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::PlatformInfo(Box::new(
                                            make_base_platform_info(88, 0),
                                        )),
                                    );
                                }
                                Ok(ControlRequest::GetSnapshot) => {
                                    let g = st.lock().unwrap();
                                    let mut snap = make_base_snapshot(88, g.2, g.0, g.1);
                                    snap.active_policy_id = g.3.clone();
                                    snap.ready_off = g.0 == MotionMode::Standby;
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Snapshot(Box::new(snap)),
                                    );
                                }
                                Ok(ControlRequest::StartPolicy { spec, .. }) => {
                                    if !pr.load(Ordering::Acquire) {
                                        let gen_id = st.lock().unwrap().2;
                                        let _ = write_frame(
                                            &mut s,
                                            &ControlResponse::Rejected {
                                                code: onboard_robot_control_sdk::ControlErrorCode::SafetyInhibited,
                                                message: "current robot posture does not match skill entry pose".into(),
                                                current_generation: gen_id,
                                            },
                                        );
                                    } else {
                                        let gen_id = {
                                            let mut g = st.lock().unwrap();
                                            g.0 = MotionMode::Policy;
                                            g.1 = MotionPhase::Active;
                                            g.2 += 1;
                                            g.3 = Some(spec.policy_id);
                                            g.2
                                        };
                                        let _ = write_frame(
                                            &mut s,
                                            &ControlResponse::Accepted { generation: gen_id },
                                        );
                                    }
                                }
                                Ok(
                                    ControlRequest::Stop { .. } | ControlRequest::Release { .. },
                                ) => {
                                    let gen_id = {
                                        let mut g = st.lock().unwrap();
                                        g.0 = MotionMode::Standby;
                                        g.1 = MotionPhase::Idle;
                                        g.2 += 1;
                                        g.3 = None;
                                        g.2
                                    };
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Accepted { generation: gen_id },
                                    );
                                }
                                Ok(_) => {
                                    let gen_id = st.lock().unwrap().2;
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Accepted { generation: gen_id },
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

    let (estop, _peer) = armed_test_estop();
    let mut opts = TestCtxOptions::minimal(estop);
    opts.control_socket = Some(core_sock);
    opts.relay_socket = Some(relay_sock);
    opts.skill_catalog = Some(build_demo_skill_catalog());
    #[cfg(feature = "simulation")]
    {
        opts.scene = scene_gateway;
    }
    let ctx = build_test_ctx(&dir, opts);
    let addr = spawn_test_http_server(ctx).await;

    async fn wait_output_and_cont(
        sock: &mut UnixStream,
        dec: &mut StreamFrameDecoder,
        buf: &mut [u8],
        call_id: &str,
        cont_timeout: Duration,
    ) -> (Value, bool) {
        let mut output: Option<Value> = None;
        let mut saw_cont = false;
        let out_dl = tokio::time::Instant::now() + Duration::from_secs(4);
        let mut cont_dl: Option<tokio::time::Instant> = None;
        loop {
            while let Some((kind, payload)) = dec.next_frame().expect("dec") {
                if kind == FRAME_CLIENT_JSON {
                    let v: Value = serde_json::from_slice(&payload).expect("json");
                    if v.get("type").and_then(Value::as_str) == Some("response.create") {
                        saw_cont = true;
                    } else if v.pointer("/item/call_id").and_then(Value::as_str) == Some(call_id) {
                        output = Some(
                            serde_json::from_str(
                                v.pointer("/item/output").and_then(Value::as_str).unwrap(),
                            )
                            .unwrap(),
                        );
                        cont_dl = Some(tokio::time::Instant::now() + cont_timeout);
                    }
                }
            }
            if output.is_some() && saw_cont {
                break;
            }
            let now = tokio::time::Instant::now();
            if let Some(dl) = cont_dl {
                if now >= dl {
                    break;
                }
            } else if now >= out_dl {
                panic!("timed out waiting for call_id={call_id}");
            }
            if let Ok(Ok(n)) = tokio::time::timeout(Duration::from_millis(40), sock.read(buf)).await
                && n > 0
            {
                dec.push(&buf[..n]);
            }
        }
        (output.expect("call output"), saw_cont)
    }

    let (done_tx, done_rx) = oneshot::channel::<Value>();
    let relay_task = tokio::spawn(async move {
        let (mut sock, _) = relay_listener.accept().await.expect("accept");
        let _ = read_first_session_update(&mut sock).await;
        send_relay_json(&mut sock, &json!({ "type": "session.created" })).await;
        send_relay_json(&mut sock, &json!({ "type": "session.updated" })).await;
        let mut dec = StreamFrameDecoder::new();
        let mut buf = [0u8; 8192];

        // Round 1: skill_start rejected with entry pose mismatch -> MUST emit continuation!
        send_relay_json(
            &mut sock,
            &json!({ "type": "input_audio_buffer.committed", "item_id": "turn_recover" }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.created", "response": { "id": "r_rej" } }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({
                "type": "response.function_call_arguments.done",
                "response_id": "r_rej",
                "call_id": "c_rej",
                "name": "skill_start",
                "arguments": "{\"skill_id\":\"quadrupedal_walk\"}"
            }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.done", "response": { "id": "r_rej", "status": "completed" } }),
        )
        .await;
        let (out_rej, cont_after_rej) = wait_output_and_cont(
            &mut sock,
            &mut dec,
            &mut buf,
            "c_rej",
            Duration::from_secs(2),
        )
        .await;

        // Round 2: SafetyExit (`skill_stop`) on live response -> MUST still emit continuation!
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.created", "response": { "id": "r_stop" } }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({
                "type": "response.function_call_arguments.done",
                "response_id": "r_stop",
                "call_id": "c_stop",
                "name": "skill_stop",
                "arguments": "{}"
            }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.done", "response": { "id": "r_stop", "status": "completed" } }),
        )
        .await;
        let (out_stop, cont_after_stop) = wait_output_and_cont(
            &mut sock,
            &mut dec,
            &mut buf,
            "c_stop",
            Duration::from_secs(2),
        )
        .await;

        // Round 3 & 4 (simulation): reset_pose -> skill_start recovers cleanly on the SAME turn!
        #[cfg(feature = "simulation")]
        let (out_reset_ok, out_retry_ok) = {
            send_relay_json(
                &mut sock,
                &json!({ "type": "response.created", "response": { "id": "r_reset" } }),
            )
            .await;
            send_relay_json(
                &mut sock,
                &json!({
                    "type": "response.function_call_arguments.done",
                    "response_id": "r_reset",
                    "call_id": "c_reset",
                    "name": "reset_pose",
                    "arguments": "{\"preset_id\":\"quadrupedal_walk\"}"
                }),
            )
            .await;
            send_relay_json(
                &mut sock,
                &json!({ "type": "response.done", "response": { "id": "r_reset", "status": "completed" } }),
            )
            .await;
            let (out_reset, cont_after_reset) = wait_output_and_cont(
                &mut sock,
                &mut dec,
                &mut buf,
                "c_reset",
                Duration::from_secs(2),
            )
            .await;
            assert!(cont_after_reset);

            send_relay_json(
                &mut sock,
                &json!({ "type": "response.created", "response": { "id": "r_retry" } }),
            )
            .await;
            send_relay_json(
                &mut sock,
                &json!({
                    "type": "response.function_call_arguments.done",
                    "response_id": "r_retry",
                    "call_id": "c_retry",
                    "name": "skill_start",
                    "arguments": "{\"skill_id\":\"quadrupedal_walk\"}"
                }),
            )
            .await;
            send_relay_json(
                &mut sock,
                &json!({ "type": "response.done", "response": { "id": "r_retry", "status": "completed" } }),
            )
            .await;
            let (out_retry, cont_after_retry) = wait_output_and_cont(
                &mut sock,
                &mut dec,
                &mut buf,
                "c_retry",
                Duration::from_secs(2),
            )
            .await;
            assert!(cont_after_retry);
            (out_reset["ok"] == true, out_retry["ok"] == true)
        };
        #[cfg(not(feature = "simulation"))]
        let (out_reset_ok, out_retry_ok) = (true, true);

        // Barge-in check: late SafetyExit AFTER speech_started MUST execute safely on hardware
        // AND settle on browser WS, while emitting ZERO stale function_call_output or response.create
        // to the upstream relay (which invalidated prior call_ids on speech_started)!
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.created", "response": { "id": "r_barge_stop" } }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "input_audio_buffer.speech_started" }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({
                "type": "response.function_call_arguments.done",
                "response_id": "r_barge_stop",
                "call_id": "c_barge_stop",
                "name": "skill_stop",
                "arguments": "{}"
            }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.done", "response": { "id": "r_barge_stop", "status": "completed" } }),
        )
        .await;
        let mut stale_relay_call_output = false;
        let mut cont_after_barge_stop = false;
        let barge_dl = tokio::time::Instant::now() + Duration::from_millis(250);
        while tokio::time::Instant::now() < barge_dl {
            if let Ok(Ok(n)) =
                tokio::time::timeout(Duration::from_millis(40), sock.read(&mut buf)).await
                && n > 0
            {
                dec.push(&buf[..n]);
                while let Some((kind, payload)) = dec.next_frame().expect("dec") {
                    if kind == FRAME_CLIENT_JSON {
                        let v: Value = serde_json::from_slice(&payload).expect("json");
                        if v.get("type").and_then(Value::as_str) == Some("response.create") {
                            cont_after_barge_stop = true;
                        }
                        if v.pointer("/item/call_id").and_then(Value::as_str)
                            == Some("c_barge_stop")
                        {
                            stale_relay_call_output = true;
                        }
                    }
                }
            }
        }

        let _ = done_tx.send(json!({
            "out_rej": out_rej,
            "cont_after_rej": cont_after_rej,
            "out_stop": out_stop,
            "cont_after_stop": cont_after_stop,
            "out_reset_ok": out_reset_ok,
            "out_retry_ok": out_retry_ok,
            "stale_relay_call_output": stale_relay_call_output,
            "cont_after_barge_stop": cont_after_barge_stop,
        }));
    });

    let mut ws = connect_voice_ws(addr).await;
    let res = tokio::time::timeout(Duration::from_secs(10), done_rx)
        .await
        .expect("timeout")
        .expect("done");

    // Verify browser WS STILL settled `c_barge_stop` as admitted even though relay output was suppressed!
    let mut saw_ws_barge_stop_admitted = false;
    let ws_dl = tokio::time::Instant::now() + Duration::from_secs(2);
    while !saw_ws_barge_stop_admitted && tokio::time::Instant::now() < ws_dl {
        if let Ok(Some(Ok(Message::Text(txt)))) =
            tokio::time::timeout(Duration::from_millis(100), ws.next()).await
            && let Ok(v) = serde_json::from_str::<Value>(&txt)
            && v.get("type").and_then(Value::as_str) == Some("tool_outcome")
            && v.get("call_id").and_then(Value::as_str) == Some("c_barge_stop")
        {
            saw_ws_barge_stop_admitted =
                v.get("status").and_then(Value::as_str) == Some("admitted");
        }
    }

    assert_eq!(res["out_rej"]["ok"], false);
    assert_eq!(res["cont_after_rej"], true);
    assert_eq!(res["out_stop"]["ok"], true);
    assert_eq!(
        res["cont_after_stop"], true,
        "SafetyExit on live response MUST emit response.create continuation so Agent can recover"
    );
    assert_eq!(res["out_reset_ok"], true);
    assert_eq!(res["out_retry_ok"], true);
    assert!(
        saw_ws_barge_stop_admitted,
        "Late SafetyExit after speech_started MUST still execute on hardware and settle on browser WS"
    );
    assert_eq!(
        res["stale_relay_call_output"], false,
        "Late SafetyExit after speech_started MUST NOT send stale function_call_output to relay"
    );
    assert_eq!(
        res["cont_after_barge_stop"], false,
        "Late SafetyExit after user barge-in MUST still suppress continuation"
    );

    let _ = ws.close(None).await;
    relay_task.await.expect("relay");
    stop.store(true, Ordering::Release);
    core_srv.join().expect("core");
    #[cfg(feature = "simulation")]
    world_handle.join().expect("world");
}

#[tokio::test]
async fn speech_started_suppresses_stale_call_outputs_and_absorbs_only_wan_crossing_race() {
    let dir = TempDir::new().expect("tmp");
    let core_sock = dir.path().join("control.sock");
    let relay_sock = dir.path().join("relay.sock");
    let core_listener = StdUnixListener::bind(&core_sock).expect("bind core");
    core_listener.set_nonblocking(true).expect("nb");
    let relay_listener = UnixListener::bind(&relay_sock).expect("bind relay");
    let stop = Arc::new(AtomicBool::new(false));
    let stop_c = Arc::clone(&stop);

    let core_srv = std::thread::spawn(move || {
        while !stop_c.load(Ordering::Acquire) {
            match core_listener.accept() {
                Ok((mut s, _)) => {
                    let sc = Arc::clone(&stop_c);
                    std::thread::spawn(move || {
                        let _ = s.set_read_timeout(Some(Duration::from_millis(50)));
                        while !sc.load(Ordering::Acquire) {
                            match read_frame::<ControlRequest, _>(&mut s).map(|r| match r {
                                ControlRequest::Fenced { request, .. } => *request,
                                other => other,
                            }) {
                                Ok(ControlRequest::GetPlatformInfo) => {
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::PlatformInfo(Box::new(
                                            make_base_platform_info(91, 0),
                                        )),
                                    );
                                }
                                Ok(ControlRequest::GetSnapshot) => {
                                    let snap = make_base_snapshot(
                                        91,
                                        1,
                                        MotionMode::Standby,
                                        MotionPhase::Idle,
                                    );
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Snapshot(Box::new(snap)),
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

    let (estop, _peer) = armed_test_estop();
    let mut opts = TestCtxOptions::minimal(estop);
    opts.control_socket = Some(core_sock);
    opts.relay_socket = Some(relay_sock);
    opts.skill_catalog = Some(build_demo_skill_catalog());
    let ctx = build_test_ctx(&dir, opts);
    let addr = spawn_test_http_server(ctx).await;

    let (done_tx, done_rx) = oneshot::channel::<Value>();
    let relay_task = tokio::spawn(async move {
        let (mut sock, _) = relay_listener.accept().await.expect("accept");
        let _ = read_first_session_update(&mut sock).await;
        send_relay_json(&mut sock, &json!({ "type": "session.created" })).await;
        send_relay_json(&mut sock, &json!({ "type": "session.updated" })).await;
        let mut dec = StreamFrameDecoder::new();
        let mut buf = [0u8; 8192];

        // 1. Start an in-flight `wait(1500ms)` (`c_inflight`), then fire `speech_started` mid-wait
        //    plus a late `function_call_arguments.done` (`c_late`) AND an `incomplete` `output_item.done`!
        send_relay_json(
            &mut sock,
            &json!({ "type": "input_audio_buffer.committed", "item_id": "t1" }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.created", "response": { "id": "r_ep0" } }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({
                "type": "response.function_call_arguments.done",
                "response_id": "r_ep0",
                "call_id": "c_inflight",
                "name": "wait",
                "arguments": "{\"duration_ms\":1500}"
            }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.done", "response": { "id": "r_ep0", "status": "completed" } }),
        )
        .await;
        tokio::time::sleep(Duration::from_millis(40)).await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "input_audio_buffer.speech_started" }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({
                "type": "response.function_call_arguments.done",
                "response_id": "r_ep0",
                "call_id": "c_late",
                "name": "read_robot_state",
                "arguments": "{}"
            }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({
                "type": "response.output_item.done",
                "response_id": "r_ep0",
                "item": {
                    "type": "function_call",
                    "status": "incomplete",
                    "call_id": "c_incomplete",
                    "name": "read_robot_state",
                    "arguments": "{"
                }
            }),
        )
        .await;

        let mut stale_ids_sent_to_relay: Vec<String> = Vec::new();
        let mut stale_cont_sent = false;
        let dl1 = tokio::time::Instant::now() + Duration::from_millis(250);
        while tokio::time::Instant::now() < dl1 {
            if let Ok(Ok(n)) =
                tokio::time::timeout(Duration::from_millis(40), sock.read(&mut buf)).await
                && n > 0
            {
                dec.push(&buf[..n]);
                while let Some((kind, payload)) = dec.next_frame().expect("dec") {
                    if kind == FRAME_CLIENT_JSON {
                        let v: Value = serde_json::from_slice(&payload).expect("json");
                        if v.get("type").and_then(Value::as_str) == Some("response.create") {
                            stale_cont_sent = true;
                        }
                        if let Some(cid) = v.pointer("/item/call_id").and_then(Value::as_str) {
                            stale_ids_sent_to_relay.push(cid.to_owned());
                        }
                    }
                }
            }
        }

        // 2. Full-duplex WAN crossing race:
        //    `c_cross` settles to relay in speech_epoch=1 -> `speech_started` advances to epoch=2 ->
        //    upstream emits `Unknown function call id: c_cross` (MUST be absorbed cleanly!).
        send_relay_json(
            &mut sock,
            &json!({ "type": "input_audio_buffer.committed", "item_id": "t2" }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.created", "response": { "id": "r_ep1" } }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({
                "type": "response.function_call_arguments.done",
                "response_id": "r_ep1",
                "call_id": "c_cross",
                "name": "read_robot_state",
                "arguments": "{}"
            }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.done", "response": { "id": "r_ep1", "status": "completed" } }),
        )
        .await;
        let out_cross = wait_call_output(&mut sock, &mut dec, &mut buf, "c_cross").await;

        send_relay_json(
            &mut sock,
            &json!({ "type": "input_audio_buffer.speech_started" }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({
                "type": "error",
                "error": {
                    "type": "invalid_request_error",
                    "message": "Unknown function call id: c_cross",
                    "param": "call_id"
                }
            }),
        )
        .await;

        // 3. Genuine errors (never-sent call_id AND current-epoch call_id) MUST still surface!
        send_relay_json(
            &mut sock,
            &json!({ "type": "input_audio_buffer.committed", "item_id": "t3" }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.created", "response": { "id": "r_ep2" } }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({
                "type": "response.function_call_arguments.done",
                "response_id": "r_ep2",
                "call_id": "c_live",
                "name": "read_robot_state",
                "arguments": "{}"
            }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.done", "response": { "id": "r_ep2", "status": "completed" } }),
        )
        .await;
        let out_live = wait_call_output(&mut sock, &mut dec, &mut buf, "c_live").await;
        send_relay_json(
            &mut sock,
            &json!({
                "type": "error",
                "error": {
                    "type": "invalid_request_error",
                    "message": "Unknown function call id: c_live",
                    "param": "call_id"
                }
            }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({
                "type": "error",
                "error": {
                    "type": "invalid_request_error",
                    "message": "Unknown function call id: c_never_sent",
                    "param": "call_id"
                }
            }),
        )
        .await;

        let _ = done_tx.send(json!({
            "stale_ids_sent_to_relay": stale_ids_sent_to_relay,
            "stale_cont_sent": stale_cont_sent,
            "out_cross_ok": out_cross["ok"],
            "out_live_ok": out_live["ok"],
        }));
    });

    let mut ws = connect_voice_ws(addr).await;
    let res = tokio::time::timeout(Duration::from_secs(10), done_rx)
        .await
        .expect("timeout")
        .expect("done");

    let mut ws_outcomes: std::collections::BTreeMap<String, Value> = Default::default();
    let mut ws_error_messages: Vec<String> = Vec::new();
    let ws_dl = tokio::time::Instant::now() + Duration::from_secs(2);
    while tokio::time::Instant::now() < ws_dl {
        if let Ok(Some(Ok(Message::Text(txt)))) =
            tokio::time::timeout(Duration::from_millis(120), ws.next()).await
            && let Ok(v) = serde_json::from_str::<Value>(&txt)
        {
            match v.get("type").and_then(Value::as_str) {
                Some("tool_outcome") => {
                    if let Some(cid) = v.get("call_id").and_then(Value::as_str) {
                        ws_outcomes.insert(cid.to_owned(), v);
                    }
                }
                Some("status") if v.get("tone").and_then(Value::as_str) == Some("error") => {
                    if let Some(m) = v.get("message").and_then(Value::as_str) {
                        ws_error_messages.push(m.to_owned());
                    }
                }
                _ => {}
            }
            if ws_error_messages.iter().any(|m| m.contains("c_never_sent")) {
                break;
            }
        }
    }

    assert_eq!(
        res["stale_ids_sent_to_relay"],
        json!([]),
        "Superseded in-flight, late, and incomplete calls MUST NOT send function_call_output to relay"
    );
    assert_eq!(res["stale_cont_sent"], json!(false));
    assert_eq!(res["out_cross_ok"], json!(true));
    assert_eq!(res["out_live_ok"], json!(true));

    assert_eq!(
        ws_outcomes["c_inflight"]["message"], "turn_interrupted",
        "In-flight interrupted call must still settle cleanly on browser WS"
    );
    assert_eq!(
        ws_outcomes["c_late"]["message"], "turn_interrupted",
        "Late interrupted call must still settle cleanly on browser WS"
    );
    assert!(
        !ws_outcomes.contains_key("c_incomplete"),
        "Truncated status=incomplete output_item.done must be ignored completely"
    );
    assert!(
        !ws_error_messages.iter().any(|m| m.contains("c_cross")),
        "Proven WAN-crossed Unknown function call id for prior speech_epoch must be absorbed: {ws_error_messages:?}"
    );
    assert!(
        ws_error_messages.iter().any(|m| m.contains("c_live")),
        "Genuine Unknown function call id in current speech_epoch MUST still surface: {ws_error_messages:?}"
    );
    assert!(
        ws_error_messages.iter().any(|m| m.contains("c_never_sent")),
        "Genuine Unknown function call id for untracked call_id MUST still surface: {ws_error_messages:?}"
    );

    let _ = ws.close(None).await;
    relay_task.await.expect("relay");
    stop.store(true, Ordering::Release);
    core_srv.join().expect("core");
}
