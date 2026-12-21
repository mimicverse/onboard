// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Voice session schema, security guard, WebSocket-to-relay bridge, and AI vision tests.

use std::time::Duration;

use base64::Engine as _;
use futures_util::{SinkExt, StreamExt};
use onboard_hardware_sdk::{
    clock::monotonic_ns,
    hal_media::{
        CapturePolicyAck, CapturePolicyOutcome, HAL_MEDIA_PROTOCOL_VERSION, HalMediaChannel,
        HalMediaFrame, MEDIA_CAP_VIDEO_MJPG, MEDIA_CODEC_MJPEG, MediaFrameHeader,
        MediaHelloOutcome, MediaHelloResp, MediaSessionBinding,
    },
    hal_rt::{ESTOP_REASON_VOICE, HalRtChannel, HalRtFrame},
    release::{ActiveRelease, persist_active_release},
    transport::{SeqPacketListener, SeqPacketStream},
};
use onboard_realtime_wire::{
    AUDIO_CHUNK_DURATION_MS, AUDIO_INPUT_CHUNK_BYTES, FRAME_CLIENT_JSON, FRAME_CLIENT_PCM16,
    FRAME_SERVER_JSON, STREAM_VERSION, StreamFrameDecoder, encode_stream_header,
};
use onboard_skill_sdk::{ExecutionModel, StopBehaviorKind};
use serde_json::{Value, json};
use tempfile::TempDir;
use tokio::{
    io::{AsyncReadExt, AsyncWriteExt},
    net::UnixListener,
    sync::oneshot,
};

use onboard_robot_app::{
    safety::estop::DirectEStopClient,
    tasks::{SkillChannelSummary, SkillInterfaceSummary, VoiceSkillSummary},
    voice::{
        ResponseBinding, SessionUpdateOptions, VoiceActionKind, VoiceAdmitDecision,
        VoiceSecurityGuard, VoiceSessionConfig, build_dynamic_session_update,
    },
};

use crate::harness::{
    TestCtxOptions, build_demo_skill_catalog, build_test_ctx, connect_voice_ws,
    spawn_test_http_server, test_topology,
};

#[test]
fn hc81_voice_skill_set_input_scopes_strictly_to_active_skill() {
    let skills = vec![
        VoiceSkillSummary {
            skill_id: "quadrupedal_walk".into(),
            display_name: "Quadrupedal Walk".into(),
            description: "Quad walk".into(),
            entry_pose: None,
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
            skill_id: "bipedal_walk".into(),
            display_name: "Bipedal Walk".into(),
            description: "Biped walk".into(),
            entry_pose: None,
            receiver_skill_id: None,
            interface: SkillInterfaceSummary {
                execution_model: ExecutionModel::ContinuousInteractive,
                stop_behavior: StopBehaviorKind::ZeroRates,
                supports_set_input: true,
                channels: vec![SkillChannelSummary {
                    id: "vx".into(),
                    label: "Biped Forward".into(),
                    unit: "m/s".into(),
                    min_ticks: -300,
                    max_ticks: 300,
                    origin_ticks: 0,
                    default_ticks: 0,
                    step_ticks: 10,
                    scale_exp: -3,
                    ..Default::default()
                }],
                ..Default::default()
            },
        },
    ];

    let topology = test_topology();
    let cfg = VoiceSessionConfig::default();
    let idle =
        build_dynamic_session_update(&skills, &topology, &SessionUpdateOptions::default(), &cfg);
    let idle_tools = idle["session"]["tools"].as_array().expect("tools");
    // Agent v4.0 (V20): `skill_set_input` is ALWAYS registered when any catalog skill declares
    // continuous channels (open integer object while Standby), eliminating the 400 ms blindfold!
    let idle_set_input = idle_tools
        .iter()
        .find(|t| t["name"] == "skill_set_input")
        .expect("skill_set_input always registered when continuous skills exist");
    assert_eq!(
        idle_set_input["parameters"]["properties"]["channels"]["additionalProperties"]["type"],
        json!("integer")
    );

    let active = build_dynamic_session_update(
        &skills,
        &topology,
        &SessionUpdateOptions {
            active_skill_id: Some("bipedal_walk".into()),
            ..SessionUpdateOptions::default()
        },
        &cfg,
    );
    let set_input = active["session"]["tools"]
        .as_array()
        .expect("tools")
        .iter()
        .find(|t| t["name"] == "skill_set_input")
        .expect("skill_set_input present for active skill");
    assert_eq!(
        set_input["parameters"]["properties"]["channels"]["properties"]["vx"]["maximum"],
        json!(300)
    );
    assert!(
        set_input["parameters"]["properties"]
            .get("hold_duration_ms")
            .is_none()
    );
}

#[test]
fn counterexample_voice_single_write_cross_response_and_takeover_supersession() {
    let mut guard = VoiceSecurityGuard::new();

    assert!(guard.bind_response(ResponseBinding {
        subject_id: "subj-A".into(),
        user_turn_id: "turn-1".into(),
        response_id: "resp-1".into(),
    }));
    assert!(!guard.bind_response(ResponseBinding {
        subject_id: "subj-A".into(),
        user_turn_id: "turn-2".into(),
        response_id: "resp-1".into(),
    }));
    assert_eq!(
        guard.adjudicate_and_consume("resp-1", "call-1", VoiceActionKind::OrdinaryMotionWrite),
        VoiceAdmitDecision::Admit
    );

    assert!(guard.bind_response(ResponseBinding {
        subject_id: "subj-A".into(),
        user_turn_id: "turn-1".into(),
        response_id: "resp-2".into(),
    }));
    assert_eq!(
        guard.adjudicate_and_consume("resp-2", "call-2", VoiceActionKind::OrdinaryMotionWrite),
        VoiceAdmitDecision::Reject {
            reason: "turn_write_budget_exhausted"
        }
    );

    assert!(guard.bind_response(ResponseBinding {
        subject_id: "subj-A".into(),
        user_turn_id: "turn-2".into(),
        response_id: "resp-4".into(),
    }));
    guard.cancel_response("resp-4");
    assert_eq!(
        guard.adjudicate_and_consume("resp-4", "call-4", VoiceActionKind::OrdinaryMotionWrite),
        VoiceAdmitDecision::Reject {
            reason: "turn_interrupted"
        }
    );
    assert_eq!(
        guard.adjudicate_and_consume("resp-4", "c-stop", VoiceActionKind::SafetyExit),
        VoiceAdmitDecision::Admit
    );
    assert_eq!(
        guard.adjudicate_and_consume("resp-4", "c-estop", VoiceActionKind::EmergencyStop),
        VoiceAdmitDecision::Admit
    );
}

#[tokio::test]
async fn p0_1_voice_ws_bridges_relay_enforces_single_write_budget_and_estop_bypass() {
    let dir = TempDir::new().expect("tmp");
    let relay_sock = dir.path().join("relay.sock");
    let relay_listener = UnixListener::bind(&relay_sock).expect("bind mock relay");

    let (app_hal, hal_peer) = SeqPacketStream::pair().expect("hal pair");
    hal_peer
        .set_read_timeout(Some(Duration::from_secs(2)))
        .expect("timeout");
    let mut opts = TestCtxOptions::minimal(DirectEStopClient::from_stream(app_hal).expect("estop"));
    opts.relay_socket = Some(relay_sock);
    opts.skill_catalog = Some(build_demo_skill_catalog());
    let ctx = build_test_ctx(&dir, opts);
    let addr = spawn_test_http_server(ctx).await;

    let (relay_release_tx, relay_release_rx) = oneshot::channel::<()>();
    let relay_task = tokio::spawn(async move {
        let (mut sock, _) = relay_listener.accept().await.expect("accept relay");
        let mut magic = [0u8; 8];
        sock.read_exact(&mut magic).await.expect("read ONBRTS04");
        assert_eq!(&magic, STREAM_VERSION);

        let mut dec = StreamFrameDecoder::new();
        let mut buf = [0u8; 4096];
        let mut saw_session_update = false;
        let mut saw_response_create = false;
        while !saw_response_create {
            let n = sock.read(&mut buf).await.expect("read client frame");
            assert!(n > 0);
            dec.push(&buf[..n]);
            while let Some((kind, payload)) = dec.next_frame().expect("decode") {
                if kind == FRAME_CLIENT_JSON {
                    let v: Value = serde_json::from_slice(&payload).expect("json");
                    if v.get("type").and_then(Value::as_str) == Some("session.update") {
                        saw_session_update = true;
                    }
                    if v.get("type").and_then(Value::as_str) == Some("response.create") {
                        saw_response_create = true;
                    }
                }
            }
        }
        assert!(saw_session_update);

        let events = [
            json!({ "type": "response.created", "response": { "id": "resp-ws-1" } }),
            json!({
                "type": "response.function_call_arguments.done",
                "response_id": "resp-ws-1",
                "call_id": "call-write-1",
                "name": "skill_start",
                "arguments": "{\"skill_id\":\"quadrupedal_walk\"}"
            }),
            json!({
                "type": "response.function_call_arguments.done",
                "response_id": "resp-ws-1",
                "call_id": "call-write-2",
                "name": "skill_start",
                "arguments": "{\"skill_id\":\"quadrupedal_walk\"}"
            }),
            json!({
                "type": "response.function_call_arguments.done",
                "response_id": "resp-ws-1",
                "call_id": "call-estop-1",
                "name": "emergency_stop",
                "arguments": "{}"
            }),
        ];
        for ev in events {
            let bytes = serde_json::to_vec(&ev).expect("ser");
            let hdr = encode_stream_header(FRAME_SERVER_JSON, bytes.len()).expect("hdr");
            sock.write_all(&hdr).await.expect("write hdr");
            sock.write_all(&bytes).await.expect("write payload");
        }
        // Keep the mock relay stream open until the test finishes observing tool outcomes.
        let _ = relay_release_rx.await;
    });

    let mut ws = connect_voice_ws(addr).await;
    let first = ws.next().await.expect("status").expect("ok");
    let first_json: Value = serde_json::from_str(first.to_text().expect("txt")).expect("json");
    assert_eq!(first_json["type"], "status");
    assert_eq!(
        first_json["audio"]["chunk_duration_ms"],
        json!(AUDIO_CHUNK_DURATION_MS)
    );
    assert_eq!(
        first_json["audio"]["input_chunk_bytes"],
        json!(AUDIO_INPUT_CHUNK_BYTES)
    );

    ws.send(tokio_tungstenite::tungstenite::Message::Text(
        json!({ "type": "text_turn", "text": "walk then stop" })
            .to_string()
            .into(),
    ))
    .await
    .expect("send text_turn");

    let mut outcomes: Vec<Value> = Vec::new();
    let deadline = tokio::time::Instant::now() + Duration::from_secs(3);
    while outcomes.len() < 3 && tokio::time::Instant::now() < deadline {
        if let Ok(Some(Ok(msg))) = tokio::time::timeout(Duration::from_secs(1), ws.next()).await
            && let Ok(txt) = msg.to_text()
            && let Ok(val) = serde_json::from_str::<Value>(txt)
            && val.get("type").and_then(Value::as_str) == Some("tool_outcome")
        {
            outcomes.push(val);
        }
    }
    assert_eq!(outcomes.len(), 3, "expected 3 tool_outcome events");
    let estop_ev = outcomes
        .iter()
        .find(|v| v["name"] == "emergency_stop")
        .expect("emergency_stop outcome");
    assert_eq!(estop_ev["status"], "dispatched");
    let rejected_starts: Vec<&Value> = outcomes
        .iter()
        .filter(|v| v["name"] == "skill_start")
        .collect();
    assert_eq!(rejected_starts.len(), 2);
    for ev in rejected_starts {
        assert_eq!(ev["status"], "rejected");
    }

    let mut hal_chan = HalRtChannel::new(hal_peer);
    let estop_frame = hal_chan.recv_frame().expect("direct HAL EmergencyTrip");
    assert!(matches!(
        estop_frame,
        HalRtFrame::EmergencyTrip(t) if t.reason_code == ESTOP_REASON_VOICE
    ));

    let _ = ws.close(None).await;
    let _ = relay_release_tx.send(());
    relay_task.await.expect("relay task");
}

#[tokio::test]
async fn ai_vision_streams_input_image_buffer_append_and_snapshot_continuation() {
    let dir = TempDir::new().expect("tmp");
    let media_sock = dir.path().join("hal-media.sock");
    let relay_sock = dir.path().join("relay.sock");
    let media_listener = SeqPacketListener::bind(&media_sock, 0o600).expect("bind hal-media");
    let relay_listener = UnixListener::bind(&relay_sock).expect("bind mock relay");

    let valid_jpeg: Vec<u8> = vec![0xff, 0xd8, 0xff, 0xe0, 0x00, 0x10, 0x4a, 0x46, 0xff, 0xd9];
    let expected_b64 = base64::engine::general_purpose::STANDARD.encode(&valid_jpeg);
    let jpeg_clone = valid_jpeg.clone();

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
                media_boot_id: 77,
                connection_epoch: 1,
                capabilities: MEDIA_CAP_VIDEO_MJPG,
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
                        MEDIA_CODEC_MJPEG,
                        320,
                        240,
                        jpeg_clone.len() as u32,
                    )
                    .expect("video hdr");
                    seq += 1;
                    if ch.send_media_frame(&hdr, &jpeg_clone).is_err() {
                        break;
                    }
                }
            }
        }
    });

    let release_path = dir.path().join("active-release.bin");
    persist_active_release(
        &release_path,
        &ActiveRelease {
            revision: 1,
            platform_digest: [0x42; 32],
            catalog_digest: [0x22; 32],
            approval_digest: [0xAA; 32],
            catalog_generation: 1,
        },
    )
    .expect("save active release");
    let mut opts = TestCtxOptions::minimal(DirectEStopClient::disconnected(None));
    opts.instance_id = "test-vision";
    opts.media_socket = Some(media_sock);
    opts.relay_socket = Some(relay_sock);
    opts.active_release_path = Some(release_path);
    let ctx = build_test_ctx(&dir, opts);
    // Enable ai_vision stream before connecting Agent WebSocket.
    ctx.media
        .update_streams([0x42; 32], false, true, false, false, false);
    let addr = spawn_test_http_server(ctx).await;

    let expected_b64_clone = expected_b64.clone();
    let relay_task = tokio::spawn(async move {
        let (mut sock, _) = relay_listener.accept().await.expect("accept relay");
        let mut magic = [0u8; 8];
        sock.read_exact(&mut magic).await.expect("read ONBRTS04");
        assert_eq!(&magic, STREAM_VERSION);

        // Read initial session.update and send session.created so voice ws becomes live.
        let mut dec = StreamFrameDecoder::new();
        let mut buf = [0u8; 8192];
        let mut saw_update = false;
        while !saw_update {
            let n = sock.read(&mut buf).await.expect("read");
            dec.push(&buf[..n]);
            while let Some((kind, payload)) = dec.next_frame().expect("decode") {
                if kind == FRAME_CLIENT_JSON {
                    let v: Value = serde_json::from_slice(&payload).expect("json");
                    if v.get("type").and_then(Value::as_str) == Some("session.update") {
                        assert!(
                            v.pointer("/session/instructions")
                                .and_then(Value::as_str)
                                .is_some_and(|s| s
                                    .contains("Live head-camera frames are streamed")
                                    && !s.contains("input_image_buffer.append")),
                            "session instructions must advertise live vision stream without protocol leaks"
                        );
                        saw_update = true;
                    }
                }
            }
        }
        for ev in [
            json!({ "type": "session.created" }),
            json!({ "type": "session.updated" }),
        ] {
            let bytes = serde_json::to_vec(&ev).expect("ser");
            let hdr = encode_stream_header(FRAME_SERVER_JSON, bytes.len()).expect("hdr");
            sock.write_all(&hdr).await.expect("hdr");
            sock.write_all(&bytes).await.expect("ev");
        }

        // 1. Expect silent PCM16 audio prime before automatic live image frame.
        let mut saw_audio_prime = false;
        let mut saw_stream_image = false;
        let deadline = tokio::time::Instant::now() + Duration::from_secs(3);
        while !saw_stream_image && tokio::time::Instant::now() < deadline {
            if let Ok(Ok(n)) =
                tokio::time::timeout(Duration::from_secs(1), sock.read(&mut buf)).await
                && n > 0
            {
                dec.push(&buf[..n]);
                while let Some((kind, payload)) = dec.next_frame().expect("decode") {
                    if kind == FRAME_CLIENT_PCM16 {
                        assert_eq!(payload.len(), AUDIO_INPUT_CHUNK_BYTES);
                        assert!(payload.iter().all(|&b| b == 0));
                        saw_audio_prime = true;
                    } else if kind == FRAME_CLIENT_JSON {
                        let v: Value = serde_json::from_slice(&payload).expect("json");
                        if v.get("type").and_then(Value::as_str)
                            == Some("input_image_buffer.append")
                            && v.get("event_id")
                                .and_then(Value::as_str)
                                .is_some_and(|id| id.starts_with("event_console_stream_image_"))
                        {
                            assert!(
                                saw_audio_prime,
                                "audio prime FRAME_CLIENT_PCM16 must precede first input_image_buffer.append"
                            );
                            assert_eq!(v["image"], expected_b64_clone);
                            saw_stream_image = true;
                        }
                    }
                }
            }
        }
        assert!(
            saw_audio_prime && saw_stream_image,
            "ai_vision must prime audio before streaming input_image_buffer.append JPEG frame"
        );

        // 2. Trigger camera_snapshot tool call and expect snapshot upload + compact output + continuation.
        for ev in [
            json!({ "type": "response.created", "response": { "id": "resp-vis-1" } }),
            json!({
                "type": "response.function_call_arguments.done",
                "response_id": "resp-vis-1",
                "call_id": "call-snap-1",
                "name": "camera_snapshot",
                "arguments": "{}"
            }),
            json!({ "type": "response.done", "response": { "id": "resp-vis-1", "status": "completed" } }),
        ] {
            let bytes = serde_json::to_vec(&ev).expect("ser");
            let hdr = encode_stream_header(FRAME_SERVER_JSON, bytes.len()).expect("hdr");
            sock.write_all(&hdr).await.expect("hdr");
            sock.write_all(&bytes).await.expect("ev");
        }

        let mut saw_snap_image = false;
        let mut saw_tool_output = false;
        let mut saw_cont_response = false;
        let deadline2 = tokio::time::Instant::now() + Duration::from_secs(3);
        while !(saw_snap_image && saw_tool_output && saw_cont_response)
            && tokio::time::Instant::now() < deadline2
        {
            if let Ok(Ok(n)) =
                tokio::time::timeout(Duration::from_secs(1), sock.read(&mut buf)).await
                && n > 0
            {
                dec.push(&buf[..n]);
                while let Some((kind, payload)) = dec.next_frame().expect("decode") {
                    if kind == FRAME_CLIENT_JSON {
                        let v: Value = serde_json::from_slice(&payload).expect("json");
                        match v.get("type").and_then(Value::as_str) {
                            Some("input_image_buffer.append")
                                if v.get("event_id").and_then(Value::as_str).is_some_and(
                                    |id| id.starts_with("event_console_snapshot_image_"),
                                ) =>
                            {
                                assert_eq!(v["image"], expected_b64_clone);
                                saw_snap_image = true;
                            }
                            Some("conversation.item.create")
                                if v.pointer("/item/type").and_then(Value::as_str)
                                    == Some("function_call_output") =>
                            {
                                let out = v
                                    .pointer("/item/output")
                                    .and_then(Value::as_str)
                                    .unwrap_or("");
                                assert!(out.contains("\"captured\":true"));
                                assert!(out.contains("\"forwarded\":true"));
                                assert!(out.contains("\"server_confirmed\":false"));
                                assert!(!out.contains("jpeg_base64"));
                                saw_tool_output = true;
                            }
                            Some("response.create")
                                if v.pointer("/response/tool_choice").is_none() =>
                            {
                                saw_cont_response = true;
                            }
                            _ => {}
                        }
                    }
                }
            }
        }
        assert!(
            saw_snap_image,
            "camera_snapshot must push input_image_buffer.append"
        );
        assert!(
            saw_tool_output,
            "camera_snapshot must emit compact metadata output"
        );
        assert!(
            saw_cont_response,
            "camera_snapshot must trigger response.create(tool_choice=none)"
        );
    });

    let mut ws = connect_voice_ws(addr).await;
    relay_task.await.expect("relay task");
    let _ = ws.close(None).await;
    drop(media_srv);
}

#[tokio::test]
async fn voice_ws_preserves_pre_live_relay_error_on_eof() {
    let dir = TempDir::new().expect("tempdir");
    let relay_sock = dir.path().join("relay-err.sock");
    let relay_listener = UnixListener::bind(&relay_sock).expect("bind relay");
    let mut opts = TestCtxOptions::minimal(DirectEStopClient::disconnected(None));
    opts.instance_id = "test-relay-err";
    opts.relay_socket = Some(relay_sock);
    let ctx = build_test_ctx(&dir, opts);
    let addr = spawn_test_http_server(ctx).await;

    let relay_task = tokio::spawn(async move {
        let (mut sock, _) = relay_listener.accept().await.expect("accept relay");
        let mut magic = [0u8; 8];
        sock.read_exact(&mut magic).await.expect("read ONBRTS04");
        assert_eq!(&magic, STREAM_VERSION);
        let err_frame = json!({
            "type": "error",
            "error": {
                "message": "upstream WSS connect failed: HTTP error: 401 Unauthorized"
            }
        });
        let bytes = serde_json::to_vec(&err_frame).expect("ser");
        let hdr = encode_stream_header(FRAME_SERVER_JSON, bytes.len()).expect("hdr");
        sock.write_all(&hdr).await.expect("hdr");
        sock.write_all(&bytes).await.expect("err");
        drop(sock);
    });

    let mut ws = connect_voice_ws(addr).await;
    let mut offline_msg = None;
    let mut offline_tone = None;
    let deadline = tokio::time::Instant::now() + Duration::from_secs(3);
    while tokio::time::Instant::now() < deadline {
        match tokio::time::timeout(Duration::from_millis(500), ws.next()).await {
            Ok(Some(Ok(tokio_tungstenite::tungstenite::Message::Text(text)))) => {
                if let Ok(v) = serde_json::from_str::<Value>(&text)
                    && v.get("type").and_then(Value::as_str) == Some("status")
                    && v.get("state").and_then(Value::as_str) == Some("offline")
                {
                    offline_msg = v.get("message").and_then(Value::as_str).map(str::to_owned);
                    offline_tone = v.get("tone").and_then(Value::as_str).map(str::to_owned);
                    break;
                }
            }
            Ok(None) => break,
            _ => {}
        }
    }
    relay_task.await.expect("relay task");
    assert_eq!(offline_tone.as_deref(), Some("error"));
    assert_eq!(
        offline_msg.as_deref(),
        Some("upstream WSS connect failed: HTTP error: 401 Unauthorized"),
        "pre-live relay EOF must preserve the real upstream error instead of masking it"
    );
}
