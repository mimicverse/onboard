// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Adversarial verification matrix (`V1`–`V10`) plus Round 2 `R2-X01`, `R2-X09`, and `R2-OB-01`
//! regression tests for `onboard-robot-app`.

use std::{
    collections::BTreeMap,
    sync::{
        Arc, Mutex,
        atomic::{AtomicUsize, Ordering},
    },
    time::Duration,
};

use futures_util::{SinkExt, StreamExt};
use onboard_hardware_sdk::{
    clock::monotonic_ns,
    hal_media::{
        CapturePolicyAck, CapturePolicyOutcome, FlushPlaybackResp, HAL_MEDIA_PROTOCOL_VERSION,
        HalMediaChannel, HalMediaFrame, MEDIA_CAP_AEC_FLUSH, MEDIA_CAP_VIDEO_MJPG,
        MEDIA_CODEC_MJPEG, MediaFrameHeader, MediaHelloOutcome, MediaHelloResp,
        MediaSessionBinding,
    },
    release::{ActiveRelease, persist_active_release},
    transport::SeqPacketListener,
};
use onboard_realtime_wire::{
    AUDIO_INPUT_CHUNK_BYTES, FRAME_CLIENT_JSON, FRAME_CLIENT_PCM16, FRAME_SERVER_JSON,
    STREAM_VERSION, StreamFrameDecoder, encode_stream_header,
};
use onboard_robot_control_sdk::{
    ControlRequest, ControlResponse, MotionMode, MotionPhase, read_frame, write_frame,
};
use serde_json::{Value, json};
use tempfile::TempDir;
use tokio::{
    io::{AsyncReadExt, AsyncWriteExt},
    net::{TcpStream, UnixListener, UnixStream},
    sync::oneshot,
};
use tokio_tungstenite::{WebSocketStream, tungstenite::Message};

use onboard_robot_app::{
    safety::{authority::MotionDomain, estop::DirectEStopClient},
    tasks::SkillInputTarget,
    voice::VoiceSessionConfig,
};

use crate::harness::{
    TestCtxOptions, armed_test_estop, build_demo_skill_catalog, build_test_ctx, connect_voice_ws,
    make_base_platform_info, make_base_snapshot, post_http_req, raw_http_request, skill_fixture,
    spawn_test_http_server,
};

async fn send_relay_event(sock: &mut UnixStream, ev: &Value) {
    let bytes = serde_json::to_vec(ev).expect("ser");
    let hdr = encode_stream_header(FRAME_SERVER_JSON, bytes.len()).expect("hdr");
    sock.write_all(&hdr).await.expect("hdr");
    sock.write_all(&bytes).await.expect("payload");
}

async fn read_relay_until_session_update(
    sock: &mut UnixStream,
    dec: &mut StreamFrameDecoder,
) -> Value {
    let mut buf = [0u8; 8192];
    let deadline = tokio::time::Instant::now() + Duration::from_secs(3);
    while tokio::time::Instant::now() < deadline {
        let n = tokio::time::timeout(Duration::from_secs(1), sock.read(&mut buf))
            .await
            .expect("read timeout")
            .expect("read");
        assert!(n > 0);
        dec.push(&buf[..n]);
        while let Some((kind, payload)) = dec.next_frame().expect("decode") {
            if kind == FRAME_CLIENT_JSON {
                let v: Value = serde_json::from_slice(&payload).expect("json");
                if v.get("type").and_then(Value::as_str) == Some("session.update") {
                    return v;
                }
            }
        }
    }
    panic!("timed out waiting for session.update");
}

async fn collect_ws_tool_outcomes(
    ws: &mut WebSocketStream<TcpStream>,
    expected: usize,
) -> Vec<Value> {
    let mut outcomes = Vec::new();
    let deadline = tokio::time::Instant::now() + Duration::from_secs(3);
    while outcomes.len() < expected && tokio::time::Instant::now() < deadline {
        if let Ok(Some(Ok(msg))) = tokio::time::timeout(Duration::from_millis(500), ws.next()).await
            && let Ok(txt) = msg.to_text()
            && let Ok(val) = serde_json::from_str::<Value>(txt)
            && val.get("type").and_then(Value::as_str) == Some("tool_outcome")
        {
            outcomes.push(val);
        }
    }
    outcomes
}

type MockCoreHandles = (
    Arc<Mutex<Vec<String>>>,
    Arc<AtomicUsize>,
    Arc<std::sync::atomic::AtomicBool>,
    std::thread::JoinHandle<()>,
);

fn spawn_mock_core_server(
    sock_path: std::path::PathBuf,
    initial_snap: onboard_robot_control_sdk::MotionSnapshot,
    catalog_generation: u64,
) -> MockCoreHandles {
    let listener = std::os::unix::net::UnixListener::bind(&sock_path).expect("bind core");
    listener.set_nonblocking(true).expect("nonblocking");
    let log = Arc::new(Mutex::new(Vec::<String>::new()));
    let snap_count = Arc::new(AtomicUsize::new(0));
    let stop = Arc::new(std::sync::atomic::AtomicBool::new(false));
    let log_c = Arc::clone(&log);
    let snap_c = Arc::clone(&snap_count);
    let stop_c = Arc::clone(&stop);

    let handle = std::thread::spawn(move || {
        let cur_snap = Arc::new(Mutex::new(initial_snap));
        while !stop_c.load(Ordering::Acquire) {
            match listener.accept() {
                Ok((mut stream, _)) => {
                    let stop_conn = Arc::clone(&stop_c);
                    let snap_conn = Arc::clone(&snap_c);
                    let log_conn = Arc::clone(&log_c);
                    let state_conn = Arc::clone(&cur_snap);
                    std::thread::spawn(move || {
                        let _ = stream.set_read_timeout(Some(Duration::from_millis(50)));
                        while !stop_conn.load(Ordering::Acquire) {
                            match read_frame::<ControlRequest, _>(&mut stream) {
                                Ok(req) => {
                                    let resp = {
                                        let mut cur = state_conn.lock().unwrap();
                                        let inner = match req {
                                            ControlRequest::Fenced { request, .. } => *request,
                                            other => other,
                                        };
                                        match inner {
                                            ControlRequest::GetPlatformInfo => {
                                                let mut info =
                                                    make_base_platform_info(cur.boot_id, 0);
                                                info.active_release.catalog_generation =
                                                    catalog_generation;
                                                ControlResponse::PlatformInfo(Box::new(info))
                                            }
                                            ControlRequest::GetSnapshot => {
                                                snap_conn.fetch_add(1, Ordering::AcqRel);
                                                cur.sampled_at_ns = monotonic_ns();
                                                ControlResponse::Snapshot(Box::new(cur.clone()))
                                            }
                                            ControlRequest::StartPolicy { spec, .. } => {
                                                log_conn
                                                    .lock()
                                                    .unwrap()
                                                    .push(format!("start:{}", spec.policy_id));
                                                cur.generation += 1;
                                                cur.mode = MotionMode::Policy;
                                                cur.phase = MotionPhase::Active;
                                                cur.active_policy_id = Some(spec.policy_id);
                                                ControlResponse::Accepted {
                                                    generation: cur.generation,
                                                }
                                            }
                                            ControlRequest::Stop { .. } => {
                                                log_conn.lock().unwrap().push("stop".into());
                                                cur.generation += 1;
                                                cur.phase = MotionPhase::Stopping;
                                                ControlResponse::Accepted {
                                                    generation: cur.generation,
                                                }
                                            }
                                            ControlRequest::Release { .. } => {
                                                log_conn.lock().unwrap().push("release".into());
                                                cur.generation += 1;
                                                cur.mode = MotionMode::Standby;
                                                cur.phase = MotionPhase::Idle;
                                                cur.active_policy_id = None;
                                                ControlResponse::Accepted {
                                                    generation: cur.generation,
                                                }
                                            }
                                            ControlRequest::UpdatePolicyInput { .. } => {
                                                log_conn.lock().unwrap().push("input".into());
                                                ControlResponse::Accepted {
                                                    generation: cur.generation,
                                                }
                                            }
                                            ControlRequest::TakeAuthority { .. } => {
                                                ControlResponse::AuthorityTaken {
                                                    authority_epoch: 2,
                                                    generation: cur.generation,
                                                    gimbal_generation: cur.gimbal_generation,
                                                }
                                            }
                                            _ => ControlResponse::Accepted {
                                                generation: cur.generation,
                                            },
                                        }
                                    };
                                    if write_frame(&mut stream, &resp).is_err() {
                                        break;
                                    }
                                }
                                Err(e)
                                    if e.kind() == std::io::ErrorKind::WouldBlock
                                        || e.kind() == std::io::ErrorKind::TimedOut =>
                                {
                                    continue;
                                }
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
    (log, snap_count, stop, handle)
}

#[tokio::test]
async fn v1_v2_v3_turn_identity_manual_takeover_and_boot_nonce_isolation() {
    let dir = TempDir::new().expect("tmp");
    let core_sock = dir.path().join("control.sock");
    let relay_sock = dir.path().join("relay.sock");
    let relay_listener = UnixListener::bind(&relay_sock).expect("bind relay");
    let (core_log, _, core_stop, core_handle) = spawn_mock_core_server(
        core_sock.clone(),
        make_base_snapshot(77, 1, MotionMode::Standby, MotionPhase::Idle),
        2,
    );

    let catalog = skill_fixture::build_skill_catalog(
        &[
            skill_fixture::SkillFixtureSpec::qualified_walk("quadrupedal_walk", "Quadrupedal Walk"),
            skill_fixture::SkillFixtureSpec::qualified_walk("bipedal_walk", "Bipedal Walk"),
        ],
        2,
    );
    let (estop_client, _estop_peer) = armed_test_estop();
    let mut opts = TestCtxOptions::minimal(estop_client);
    opts.control_socket = Some(core_sock);
    opts.relay_socket = Some(relay_sock);
    opts.skill_catalog = Some(catalog);
    let ctx = build_test_ctx(&dir, opts);
    let addr = spawn_test_http_server(Arc::clone(&ctx)).await;

    let (gate_v1_tx, gate_v1_rx) = oneshot::channel::<()>();
    let (gate_v3_tx, gate_v3_rx) = oneshot::channel::<()>();
    let (done_tx, done_rx) = oneshot::channel::<()>();
    let relay_task = tokio::spawn(async move {
        let (mut sock, _) = relay_listener.accept().await.expect("accept");
        let mut magic = [0u8; 8];
        sock.read_exact(&mut magic).await.expect("magic");
        assert_eq!(&magic, STREAM_VERSION);
        let mut dec = StreamFrameDecoder::new();
        let _ = read_relay_until_session_update(&mut sock, &mut dec).await;
        send_relay_event(&mut sock, &json!({ "type": "session.created" })).await;
        send_relay_event(&mut sock, &json!({ "type": "session.updated" })).await;

        // V2: fresh boot-nonce session executes cleanly despite historical voice-session-1 takeover.
        for ev in [
            json!({ "type": "input_audio_buffer.committed", "item_id": "item-v2" }),
            json!({ "type": "response.created", "response": { "id": "resp-v2" } }),
            json!({
                "type": "response.function_call_arguments.done",
                "response_id": "resp-v2",
                "call_id": "call-v2",
                "name": "skill_start",
                "arguments": "{\"skill_id\":\"quadrupedal_walk\"}"
            }),
            json!({ "type": "response.done", "response": { "id": "resp-v2", "status": "completed" } }),
        ] {
            send_relay_event(&mut sock, &ev).await;
        }
        let _ = gate_v1_rx.await;

        // V1: manual operator takeover happened BEFORE this voice turn; ASR transcription arrives
        // late AFTER response.created and must NOT invalidate the turn or cause takeover error!
        for ev in [
            json!({ "type": "input_audio_buffer.committed", "item_id": "item-v1" }),
            json!({ "type": "response.created", "response": { "id": "resp-v1" } }),
            json!({
                "type": "conversation.item.input_audio_transcription.completed",
                "item_id": "item-v1",
                "transcript": "switch to bipedal walk"
            }),
            json!({
                "type": "response.function_call_arguments.done",
                "response_id": "resp-v1",
                "call_id": "call-v1",
                "name": "skill_start",
                "arguments": "{\"skill_id\":\"bipedal_walk\"}"
            }),
            json!({ "type": "response.done", "response": { "id": "resp-v1", "status": "completed" } }),
        ] {
            send_relay_event(&mut sock, &ev).await;
        }

        // V3: bind response BEFORE operator takeover, then deliver function_call + response.done.
        send_relay_event(
            &mut sock,
            &json!({ "type": "input_audio_buffer.committed", "item_id": "item-v3" }),
        )
        .await;
        send_relay_event(
            &mut sock,
            &json!({ "type": "response.created", "response": { "id": "resp-v3" } }),
        )
        .await;
        let _ = gate_v3_rx.await;
        for ev in [
            json!({
                "type": "response.function_call_arguments.done",
                "response_id": "resp-v3",
                "call_id": "call-v3",
                "name": "skill_start",
                "arguments": "{\"skill_id\":\"quadrupedal_walk\"}"
            }),
            json!({ "type": "response.done", "response": { "id": "resp-v3", "status": "completed" } }),
        ] {
            send_relay_event(&mut sock, &ev).await;
        }
        let _ = done_rx.await;
    });

    let mut ws = connect_voice_ws(addr).await;
    let out_v2 = collect_ws_tool_outcomes(&mut ws, 1).await;
    assert_eq!(out_v2[0]["call_id"], "call-v2");
    assert_eq!(out_v2[0]["status"], "admitted", "V2 must execute cleanly");

    // V1: simulate manual operator takeover + release BEFORE the next voice utterance.
    let _ = ctx.authority.claim_operator(|| Ok(2));
    ctx.authority.release_operator();
    let _ = gate_v1_tx.send(());

    let out_v1 = collect_ws_tool_outcomes(&mut ws, 1).await;
    assert_eq!(out_v1[0]["call_id"], "call-v1");
    assert_eq!(
        out_v1[0]["status"], "admitted",
        "V1 new voice turn after manual takeover+release must succeed, got: {}",
        out_v1[0]
    );

    // Wait briefly for resp-v3 assistant_turn_start, then trigger mid-flight operator takeover (V3).
    let deadline = tokio::time::Instant::now() + Duration::from_secs(2);
    while tokio::time::Instant::now() < deadline {
        if let Ok(Some(Ok(msg))) = tokio::time::timeout(Duration::from_millis(300), ws.next()).await
            && let Ok(txt) = msg.to_text()
            && txt.contains("assistant_turn_start")
        {
            break;
        }
    }
    let stale_permit = ctx
        .claim_operator_permit(MotionDomain::Body)
        .expect("operator permit");
    let _ = gate_v3_tx.send(());

    let out_v3 = collect_ws_tool_outcomes(&mut ws, 1).await;
    assert_eq!(out_v3[0]["call_id"], "call-v3");
    assert_eq!(out_v3[0]["status"], "rejected");
    assert_eq!(out_v3[0]["message"], "owner_operator_active");

    // V3 extra check: skill_set_input also honors revoked permit fail-closed!
    ctx.authority.release_operator();
    let mut ch = BTreeMap::new();
    ch.insert("vx".into(), 200);
    let stale_err = ctx
        .tasks
        .execute_skill_input(
            &ch,
            SkillInputTarget::OperatorDynamic {
                expected_generation: None,
            },
            &stale_permit,
        )
        .unwrap_err();
    assert_eq!(stale_err.status(), http::StatusCode::CONFLICT);

    let recorded = core_log.lock().unwrap().clone();
    assert_eq!(
        recorded,
        vec![
            "start:quadrupedal_walk".to_string(),
            "start:bipedal_walk".to_string()
        ],
        "V3 superseded write must NEVER reach robot-core"
    );

    let _ = done_tx.send(());
    let _ = ws.close(None).await;
    relay_task.await.expect("relay");
    core_stop.store(true, Ordering::Release);
    core_handle.join().expect("core");
}

#[tokio::test]
async fn v4_immediate_safety_exit_and_dual_event_dedup() {
    let dir = TempDir::new().expect("tmp");
    let core_sock = dir.path().join("control.sock");
    let relay_sock = dir.path().join("relay.sock");
    let relay_listener = UnixListener::bind(&relay_sock).expect("bind relay");
    let (core_log, _, core_stop, core_handle) = spawn_mock_core_server(
        core_sock.clone(),
        make_base_snapshot(77, 1, MotionMode::Standby, MotionPhase::Idle),
        2,
    );

    let mut opts = TestCtxOptions::minimal(DirectEStopClient::disconnected(None));
    opts.control_socket = Some(core_sock);
    opts.relay_socket = Some(relay_sock);
    opts.skill_catalog = Some(build_demo_skill_catalog());
    let ctx = build_test_ctx(&dir, opts);
    let addr = spawn_test_http_server(ctx).await;

    let (done_tx, done_rx) = oneshot::channel::<()>();
    let relay_task = tokio::spawn(async move {
        let (mut sock, _) = relay_listener.accept().await.expect("accept");
        let mut magic = [0u8; 8];
        sock.read_exact(&mut magic).await.expect("magic");
        let mut dec = StreamFrameDecoder::new();
        let _ = read_relay_until_session_update(&mut sock, &mut dec).await;
        send_relay_event(&mut sock, &json!({ "type": "session.created" })).await;
        send_relay_event(&mut sock, &json!({ "type": "session.updated" })).await;

        // V4: skill_stop + duplicate output_item.done execute ONCE immediately on receipt,
        // bumping cancel epoch so a concurrent skill_start is preempted!
        for ev in [
            json!({ "type": "input_audio_buffer.committed", "item_id": "turn-v4" }),
            json!({ "type": "response.created", "response": { "id": "resp-v4" } }),
            json!({
                "type": "response.function_call_arguments.done",
                "response_id": "resp-v4",
                "call_id": "c-stop",
                "name": "skill_stop",
                "arguments": "{}"
            }),
            json!({
                "type": "response.output_item.done",
                "response_id": "resp-v4",
                "item": {
                    "type": "function_call",
                    "call_id": "c-stop",
                    "name": "skill_stop",
                    "arguments": "{}"
                }
            }),
            json!({
                "type": "response.function_call_arguments.done",
                "response_id": "resp-v4",
                "call_id": "c-start",
                "name": "skill_start",
                "arguments": "{\"skill_id\":\"quadrupedal_walk\"}"
            }),
            json!({ "type": "response.done", "response": { "id": "resp-v4", "status": "completed" } }),
        ] {
            send_relay_event(&mut sock, &ev).await;
        }
        let _ = done_rx.await;
    });

    let mut ws = connect_voice_ws(addr).await;
    let outcomes = collect_ws_tool_outcomes(&mut ws, 2).await;
    assert_eq!(outcomes.len(), 2, "both unique call_ids must settle once");
    let by_id: BTreeMap<String, &Value> = outcomes
        .iter()
        .map(|o| (o["call_id"].as_str().unwrap().to_owned(), o))
        .collect();
    assert_eq!(by_id["c-stop"]["status"], "admitted");
    assert_eq!(by_id["c-start"]["status"], "rejected");
    assert_eq!(by_id["c-start"]["message"], "turn_interrupted");
    assert_eq!(core_log.lock().unwrap().as_slice(), &["stop".to_string()]);

    let _ = done_tx.send(());
    let _ = ws.close(None).await;
    relay_task.await.expect("relay");
    core_stop.store(true, Ordering::Release);
    core_handle.join().expect("core");
}

#[tokio::test]
async fn v7_read_robot_state_stale_gimbal_pwm_and_invalid_imu_honesty() {
    let dir = TempDir::new().expect("tmp");
    let core_sock = dir.path().join("control.sock");
    let relay_sock = dir.path().join("relay.sock");
    let relay_listener = UnixListener::bind(&relay_sock).expect("bind relay");

    let mut snap = make_base_snapshot(999, 3, MotionMode::Standby, MotionPhase::Idle);
    snap.gimbal_sample_ns = monotonic_ns().saturating_sub(250_000_000);
    snap.gimbal_valid_mask = 0b001;
    snap.gimbal_position_rad = [0.25, 0.0, 0.0];
    snap.gimbal_commanded_rad = [0.25, 0.35, 0.0];
    snap.gimbal_uncertainty_rad = [0.01, 0.15, 0.0];
    snap.imu_valid = false;
    let (_, _, core_stop, core_handle) = spawn_mock_core_server(core_sock.clone(), snap, 2);

    let mut opts = TestCtxOptions::minimal(DirectEStopClient::disconnected(None));
    opts.control_socket = Some(core_sock);
    opts.relay_socket = Some(relay_sock);
    let ctx = build_test_ctx(&dir, opts);
    let addr = spawn_test_http_server(ctx).await;

    let (out_tx, out_rx) = oneshot::channel::<Value>();
    let relay_task = tokio::spawn(async move {
        let (mut sock, _) = relay_listener.accept().await.expect("accept");
        let mut magic = [0u8; 8];
        sock.read_exact(&mut magic).await.expect("magic");
        let mut dec = StreamFrameDecoder::new();
        let _ = read_relay_until_session_update(&mut sock, &mut dec).await;
        send_relay_event(&mut sock, &json!({ "type": "session.created" })).await;
        send_relay_event(&mut sock, &json!({ "type": "session.updated" })).await;
        for ev in [
            json!({ "type": "response.created", "response": { "id": "resp-v7" } }),
            json!({
                "type": "response.function_call_arguments.done",
                "response_id": "resp-v7",
                "call_id": "c-read",
                "name": "read_robot_state",
                "arguments": "{}"
            }),
            json!({ "type": "response.done", "response": { "id": "resp-v7", "status": "completed" } }),
        ] {
            send_relay_event(&mut sock, &ev).await;
        }
        let mut buf = [0u8; 8192];
        let mut saw_output = None;
        let mut saw_cont = false;
        let deadline = tokio::time::Instant::now() + Duration::from_secs(3);
        while !(saw_output.is_some() && saw_cont) && tokio::time::Instant::now() < deadline {
            if let Ok(Ok(n)) =
                tokio::time::timeout(Duration::from_millis(500), sock.read(&mut buf)).await
                && n > 0
            {
                dec.push(&buf[..n]);
                while let Some((kind, payload)) = dec.next_frame().expect("dec") {
                    if kind == FRAME_CLIENT_JSON {
                        let v: Value = serde_json::from_slice(&payload).expect("json");
                        if v.pointer("/item/type").and_then(Value::as_str)
                            == Some("function_call_output")
                        {
                            let raw = v.pointer("/item/output").and_then(Value::as_str).unwrap();
                            saw_output = Some(serde_json::from_str::<Value>(raw).unwrap());
                        }
                        if v.get("type").and_then(Value::as_str) == Some("response.create")
                            && v.pointer("/response/tool_choice").is_none()
                        {
                            saw_cont = true;
                        }
                    }
                }
            }
        }
        assert!(saw_cont, "read-only tool batch must trigger continuation");
        let _ = out_tx.send(saw_output.expect("function_call_output"));
    });

    let mut ws = connect_voice_ws(addr).await;
    let payload = out_rx.await.expect("v7 payload");
    assert_eq!(payload["ok"], json!(true));
    let snap_out = &payload["snapshot"];
    assert_eq!(snap_out["imu"]["quality"], json!("unknown"));
    assert!(snap_out["imu"]["tilt_deg"].is_null());
    assert!(snap_out["imu"].get("upright").is_none());
    assert_eq!(snap_out["gimbal"]["quality"], json!("stale"));
    for axis in snap_out["gimbal"]["axes"].as_array().expect("axes") {
        assert!(
            axis["position_deg"].is_null(),
            "stale gimbal axis must NEVER emit 0.0: {axis}"
        );
        assert_eq!(axis["quality"], json!("stale"));
    }
    assert!(
        !payload.to_string().contains("boot_id"),
        "read_robot_state must not leak boot_id"
    );

    let _ = ws.close(None).await;
    relay_task.await.expect("relay");
    core_stop.store(true, Ordering::Release);
    core_handle.join().expect("core");
}

#[tokio::test]
async fn v8_v9_v10_av_sync_barge_in_aec_flush_and_stale_frame_rejection() {
    let dir = TempDir::new().expect("tmp");
    let media_sock = dir.path().join("hal-media.sock");
    let relay_sock = dir.path().join("relay.sock");
    let media_listener = SeqPacketListener::bind(&media_sock, 0o600).expect("bind media");
    let relay_listener = UnixListener::bind(&relay_sock).expect("bind relay");

    let flush_count = Arc::new(AtomicUsize::new(0));
    let flush_c = Arc::clone(&flush_count);
    let send_stale_frame = Arc::new(std::sync::atomic::AtomicBool::new(false));
    let stale_c = Arc::clone(&send_stale_frame);
    let stale_sent = Arc::new(AtomicUsize::new(0));
    let stale_sent_c = Arc::clone(&stale_sent);
    let valid_jpeg: Vec<u8> = vec![0xff, 0xd8, 0xff, 0xe0, 0x00, 0x10, 0x4a, 0x46, 0xff, 0xd9];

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
                media_boot_id: 55,
                connection_epoch: 1,
                capabilities: MEDIA_CAP_VIDEO_MJPG | MEDIA_CAP_AEC_FLUSH,
                platform_digest: hello.platform_digest,
            }),
        }))
        .expect("hello resp");
        let _ = ch
            .transport()
            .set_read_timeout(Some(Duration::from_millis(15)));
        let mut seq = 1u64;
        let mut active_gen = 0u64;
        let mut active_mask = 0u8;
        loop {
            match ch.recv_frame() {
                Ok(HalMediaFrame::SetCapturePolicy(pol)) => {
                    active_gen = pol.capture_gen;
                    active_mask = pol.purpose_mask;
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
                }
                Ok(HalMediaFrame::FlushPlaybackReq(req)) => {
                    flush_c.fetch_add(1, Ordering::AcqRel);
                    let _ = ch.send_frame(&HalMediaFrame::FlushPlaybackResp(FlushPlaybackResp {
                        flushed_gen: req.flush_gen,
                        request_accepted: true,
                        hardware_stopped: true,
                        aec_reference_cleared: true,
                    }));
                }
                Ok(_) => {}
                Err(e)
                    if matches!(
                        e.kind(),
                        std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut
                    ) => {}
                Err(_) => break,
            }
            if active_mask != 0 {
                let is_stale = stale_c.load(Ordering::Acquire);
                let captured_at_ns = if is_stale {
                    monotonic_ns().saturating_sub(5_000_000_000)
                } else {
                    monotonic_ns()
                };
                let hdr = MediaFrameHeader::video(
                    active_gen,
                    seq,
                    captured_at_ns,
                    MEDIA_CODEC_MJPEG,
                    320,
                    240,
                    valid_jpeg.len() as u32,
                )
                .expect("video hdr");
                seq += 1;
                if ch.send_media_frame(&hdr, &valid_jpeg).is_err() {
                    break;
                }
                if is_stale {
                    stale_sent_c.fetch_add(1, Ordering::AcqRel);
                }
            }
        }
    });

    let release_path = dir.path().join("active-release.bin");
    persist_active_release(
        &release_path,
        &ActiveRelease {
            revision: 1,
            platform_digest: [0x55; 32],
            catalog_digest: [0x22; 32],
            approval_digest: [0xAA; 32],
            catalog_generation: 1,
        },
    )
    .expect("persist release");

    let mut opts = TestCtxOptions::minimal(DirectEStopClient::disconnected(None));
    opts.media_socket = Some(media_sock);
    opts.relay_socket = Some(relay_sock);
    opts.active_release_path = Some(release_path);
    opts.voice_config = VoiceSessionConfig {
        vision_stream_interval: Duration::from_millis(80),
        vision_max_frame_age: Duration::from_millis(500),
        ..VoiceSessionConfig::default()
    };
    let ctx = build_test_ctx(&dir, opts);
    // Enable BOTH ai_vision AND mic_enabled so V8 tests live-mic silence-prime skip!
    ctx.media
        .update_streams([0x55; 32], false, true, false, true, true);
    let addr = spawn_test_http_server(Arc::clone(&ctx)).await;

    let (v8_go_tx, v8_go_rx) = oneshot::channel::<()>();
    let (v10_go_tx, v10_go_rx) = oneshot::channel::<()>();
    let (done_tx, done_rx) = oneshot::channel::<()>();
    let relay_task = tokio::spawn(async move {
        let (mut sock, _) = relay_listener.accept().await.expect("accept");
        let mut magic = [0u8; 8];
        sock.read_exact(&mut magic).await.expect("magic");
        let mut dec = StreamFrameDecoder::new();
        let _ = read_relay_until_session_update(&mut sock, &mut dec).await;

        // V8: send ONLY session.created (NOT session.updated yet) -> zero premature image!
        send_relay_event(&mut sock, &json!({ "type": "session.created" })).await;
        let mut buf = [0u8; 8192];
        let wait_end = tokio::time::Instant::now() + Duration::from_millis(160);
        while tokio::time::Instant::now() < wait_end {
            if let Ok(Ok(n)) =
                tokio::time::timeout(Duration::from_millis(40), sock.read(&mut buf)).await
                && n > 0
            {
                dec.push(&buf[..n]);
                while let Some((kind, payload)) = dec.next_frame().expect("dec") {
                    if kind == FRAME_CLIENT_JSON {
                        let v: Value = serde_json::from_slice(&payload).unwrap();
                        assert_ne!(
                            v.get("type").and_then(Value::as_str),
                            Some("input_image_buffer.append"),
                            "V8: must NOT append image before session.updated"
                        );
                    }
                }
            }
        }

        // Now send session.updated: with mic_enabled=true and Empty audio, must NOT inject silence!
        send_relay_event(&mut sock, &json!({ "type": "session.updated" })).await;
        let wait_end2 = tokio::time::Instant::now() + Duration::from_millis(140);
        while tokio::time::Instant::now() < wait_end2 {
            if let Ok(Ok(n)) =
                tokio::time::timeout(Duration::from_millis(40), sock.read(&mut buf)).await
                && n > 0
            {
                dec.push(&buf[..n]);
                while let Some((kind, payload)) = dec.next_frame().expect("dec") {
                    assert_ne!(
                        kind, FRAME_CLIENT_PCM16,
                        "V8: live mic mode must NOT inject synthetic silence prime"
                    );
                    if kind == FRAME_CLIENT_JSON {
                        let v: Value = serde_json::from_slice(&payload).unwrap();
                        assert_ne!(
                            v.get("type").and_then(Value::as_str),
                            Some("input_image_buffer.append")
                        );
                    }
                }
            }
        }

        // V9: speech_started triggers barge_in_stop_audio + hal-media AEC flush!
        send_relay_event(
            &mut sock,
            &json!({ "type": "input_audio_buffer.speech_started" }),
        )
        .await;
        // V8: simulated WAN race error recovers silently without browser error banner!
        send_relay_event(
            &mut sock,
            &json!({
                "type": "error",
                "error": { "message": "Error append image before append audio." }
            }),
        )
        .await;
        let _ = v8_go_rx.await;

        // V10: trigger camera_snapshot while mock hal-media serves 5s stale frame!
        let _ = v10_go_rx.await;
        for ev in [
            json!({ "type": "response.created", "response": { "id": "resp-v10" } }),
            json!({
                "type": "response.function_call_arguments.done",
                "response_id": "resp-v10",
                "call_id": "c-stale-snap",
                "name": "camera_snapshot",
                "arguments": "{}"
            }),
            json!({ "type": "response.done", "response": { "id": "resp-v10", "status": "completed" } }),
        ] {
            send_relay_event(&mut sock, &ev).await;
        }
        let _ = done_rx.await;
    });

    let mut ws = connect_voice_ws(addr).await;
    // Wait for barge_in_stop_audio and verify ZERO error status banner from WAN sync race!
    let mut saw_barge_in = false;
    let deadline = tokio::time::Instant::now() + Duration::from_secs(3);
    while !saw_barge_in && tokio::time::Instant::now() < deadline {
        if let Ok(Some(Ok(msg))) = tokio::time::timeout(Duration::from_millis(500), ws.next()).await
            && let Ok(txt) = msg.to_text()
            && let Ok(v) = serde_json::from_str::<Value>(txt)
        {
            if v.get("type").and_then(Value::as_str) == Some("barge_in_stop_audio") {
                saw_barge_in = true;
            }
            if v.get("type").and_then(Value::as_str) == Some("status") {
                assert_ne!(
                    v.get("tone").and_then(Value::as_str),
                    Some("error"),
                    "V8 WAN race error must NOT emit browser error banner: {v}"
                );
            }
        }
    }
    assert!(saw_barge_in, "V9 must emit barge_in_stop_audio");

    // Wait briefly for spawned AEC flush on mock hal-media.
    let flush_deadline = tokio::time::Instant::now() + Duration::from_secs(2);
    while flush_count.load(Ordering::Acquire) == 0 && tokio::time::Instant::now() < flush_deadline {
        tokio::time::sleep(Duration::from_millis(15)).await;
    }
    assert!(
        flush_count.load(Ordering::Acquire) >= 1,
        "V9 must invoke FlushPlaybackReq when MEDIA_CAP_AEC_FLUSH is supported"
    );

    // Send a real mic PCM frame (to test real mic path) then switch mock media to stale frames for V10.
    ws.send(Message::Binary(vec![1u8; AUDIO_INPUT_CHUNK_BYTES].into()))
        .await
        .expect("send mic");
    let _ = v8_go_tx.send(());
    send_stale_frame.store(true, Ordering::Release);
    let stale_wait = tokio::time::Instant::now() + Duration::from_secs(2);
    while stale_sent.load(Ordering::Acquire) == 0 && tokio::time::Instant::now() < stale_wait {
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
    let _ = v10_go_tx.send(());

    let outcomes = collect_ws_tool_outcomes(&mut ws, 1).await;
    assert_eq!(outcomes[0]["call_id"], "c-stale-snap");
    assert_eq!(outcomes[0]["status"], "rejected");
    assert_eq!(
        outcomes[0]["message"], "stale_camera_frame",
        "V10 must fail closed on stale camera frame, got: {}",
        outcomes[0]
    );

    let _ = done_tx.send(());
    let _ = ws.close(None).await;
    relay_task.await.expect("relay");
    drop(media_srv);
}

#[tokio::test]
async fn r2_ob01_catalog_mismatch_latch_and_r2_x01_x09_gates() {
    let dir = TempDir::new().expect("tmp");
    let core_sock = dir.path().join("control.sock");
    let relay_sock = dir.path().join("relay.sock");
    let relay_listener = UnixListener::bind(&relay_sock).expect("bind relay");

    // Live robot-core reports catalog_generation = 9 while loaded catalog has generation = 2 (R2-OB-01).
    let snap = make_base_snapshot(77, 1, MotionMode::Standby, MotionPhase::Idle);
    let (core_log, snap_count, core_stop, core_handle) =
        spawn_mock_core_server(core_sock.clone(), snap, 9);

    let (estop_client, _estop_peer) = armed_test_estop();
    let mut opts = TestCtxOptions::minimal(estop_client);
    opts.control_socket = Some(core_sock);
    opts.relay_socket = Some(relay_sock);
    opts.skill_catalog = Some(build_demo_skill_catalog());
    opts.voice_config = VoiceSessionConfig {
        sync_interval: Duration::from_millis(40),
        ..VoiceSessionConfig::default()
    };
    let ctx = build_test_ctx(&dir, opts);
    ctx.spawn_background_loops();
    let addr = spawn_test_http_server(Arc::clone(&ctx)).await;

    // Seed sampler cache so live catalog_generation=9 is immediately visible.
    let _ = ctx.sampler.refresh();

    // R2-X09: ClearEStop receiving unexpected legacy ControlResponse::Accepted MUST fail closed (502)!
    let r_clear = raw_http_request(
        addr,
        &post_http_req(
            addr,
            "/api/estop/clear",
            "Content-Type: application/json\r\n",
            r#"{"expected_estop_epoch":0}"#,
        ),
    )
    .await;
    assert!(
        r_clear.starts_with("HTTP/1.1 502") && r_clear.contains("estop_clear_unconfirmed"),
        "R2-X09: legacy Accepted on ClearEStop must return 502 estop_clear_unconfirmed, got: {r_clear}"
    );

    // R2-X01: Connect 2 concurrent SSE clients -> BOTH receive frames from ONE shared publisher!
    let mut sse1 = TcpStream::connect(addr).await.expect("sse1");
    let mut sse2 = TcpStream::connect(addr).await.expect("sse2");
    let sse_req = format!("GET /api/events HTTP/1.1\r\nHost: {addr}\r\n\r\n");
    sse1.write_all(sse_req.as_bytes()).await.unwrap();
    sse2.write_all(sse_req.as_bytes()).await.unwrap();
    let count_before = snap_count.load(Ordering::Acquire);
    let mut buf1 = vec![0u8; 8192];
    let mut buf2 = vec![0u8; 8192];
    let mut seen1 = 0usize;
    let mut seen2 = 0usize;
    let sse_deadline = tokio::time::Instant::now() + Duration::from_millis(350);
    while (seen1 < 3 || seen2 < 3) && tokio::time::Instant::now() < sse_deadline {
        if let Ok(Ok(n)) =
            tokio::time::timeout(Duration::from_millis(40), sse1.read(&mut buf1)).await
            && n > 0
        {
            seen1 += String::from_utf8_lossy(&buf1[..n])
                .matches("event: snapshot")
                .count();
        }
        if let Ok(Ok(n)) =
            tokio::time::timeout(Duration::from_millis(40), sse2.read(&mut buf2)).await
            && n > 0
        {
            seen2 += String::from_utf8_lossy(&buf2[..n])
                .matches("event: snapshot")
                .count();
        }
    }
    drop(sse1);
    drop(sse2);
    let delta_rpcs = snap_count
        .load(Ordering::Acquire)
        .saturating_sub(count_before);
    assert!(
        seen1 >= 2 && seen2 >= 2,
        "both SSE clients must receive live snapshots (seen1={seen1}, seen2={seen2})"
    );
    assert!(
        delta_rpcs < (seen1 + seen2),
        "R2-X01 shared publisher must avoid per-client GetSnapshot duplication (rpcs={delta_rpcs}, total_frames={})",
        seen1 + seen2
    );

    // R2-OB-01: Voice session latches catalog_mismatch once, pauses ordinary skill writes, allows read_robot_state!
    let (go_tx, go_rx) = oneshot::channel::<()>();
    let (done_tx, done_rx) = oneshot::channel::<()>();
    let relay_task = tokio::spawn(async move {
        let (mut sock, _) = relay_listener.accept().await.expect("accept");
        let mut magic = [0u8; 8];
        sock.read_exact(&mut magic).await.expect("magic");
        let mut dec = StreamFrameDecoder::new();
        let _ = read_relay_until_session_update(&mut sock, &mut dec).await;
        send_relay_event(&mut sock, &json!({ "type": "session.created" })).await;
        send_relay_event(&mut sock, &json!({ "type": "session.updated" })).await;
        let _ = go_rx.await;
        for ev in [
            json!({ "type": "response.created", "response": { "id": "resp-cat" } }),
            json!({
                "type": "response.function_call_arguments.done",
                "response_id": "resp-cat",
                "call_id": "c-blocked-skill",
                "name": "skill_start",
                "arguments": "{\"skill_id\":\"quadrupedal_walk\"}"
            }),
            json!({
                "type": "response.function_call_arguments.done",
                "response_id": "resp-cat",
                "call_id": "c-allowed-read",
                "name": "read_robot_state",
                "arguments": "{}"
            }),
            json!({ "type": "response.done", "response": { "id": "resp-cat", "status": "completed" } }),
        ] {
            send_relay_event(&mut sock, &ev).await;
        }
        let _ = done_rx.await;
    });

    let mut ws = connect_voice_ws(addr).await;
    let mut warn_count = 0usize;
    let warn_deadline = tokio::time::Instant::now() + Duration::from_secs(2);
    while warn_count == 0 && tokio::time::Instant::now() < warn_deadline {
        if let Ok(Some(Ok(msg))) = tokio::time::timeout(Duration::from_millis(200), ws.next()).await
            && let Ok(txt) = msg.to_text()
            && let Ok(v) = serde_json::from_str::<Value>(txt)
            && v.get("type").and_then(Value::as_str) == Some("status")
            && v.get("tone").and_then(Value::as_str) == Some("warn")
            && v.get("message")
                .and_then(Value::as_str)
                .is_some_and(|m| m.contains("catalog generation changed"))
        {
            warn_count += 1;
        }
    }
    assert_eq!(
        warn_count, 1,
        "R2-OB-01 must emit structured warn on catalog mismatch"
    );
    let _ = go_tx.send(());

    let outcomes = collect_ws_tool_outcomes(&mut ws, 2).await;
    let by_id: BTreeMap<String, &Value> = outcomes
        .iter()
        .map(|o| (o["call_id"].as_str().unwrap().to_owned(), o))
        .collect();
    assert_eq!(by_id["c-blocked-skill"]["status"], "rejected");
    assert_eq!(
        by_id["c-blocked-skill"]["message"],
        "catalog_generation_mismatch"
    );
    assert_eq!(by_id["c-allowed-read"]["status"], "admitted");
    assert!(
        core_log.lock().unwrap().is_empty(),
        "ordinary skill write must not reach robot-core during catalog mismatch"
    );

    let _ = done_tx.send(());
    let _ = ws.close(None).await;
    relay_task.await.expect("relay");
    core_stop.store(true, Ordering::Release);
    core_handle.join().expect("core");
}
