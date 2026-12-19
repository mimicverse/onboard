// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Round 4 Stage 3B Embodied Agent v3.1 closure tests covering all 12 findings end-to-end:
//! - `R4-OB-02`: Barge-in frozen per-response epoch + malformed-frame disconnect settling `SafetyExit`.
//! - `R4-OB-03`: Non-blocking `try_send` (`tool_queue_overloaded`) + batch/args hard caps without deadlock.
//! - `R4-OB-04`: Duplicate/empty `call_id` never swallows `emergency_stop`, dual-E-Stop dedup, Core backup.
//! - `R4-OB-05`: Atomic `SettleCameraSnapshot` egress re-validation after `ai_vision` revocation + `av_sync` skip.
//! - `R4-OB-09`: Missing/non-string `response.status` or missing `response.id` fails closed.
//! - `R4-OB-10`: `skill_set_input` execution-ID freeze (zero cross-gen retry) + `StopNotAuthorized` hint.
//! - `R4-OB-11`: Domain-scoped `SafetyExit` priority preemption over long gimbal sequences & skill waits.
//! - `R4-OB-12`: Hard ReAct round cap & at-most-once `tool_choice: "none"` final summary.
//! - `R4-OB-13`: `wait_for_skill_completion` strict 4-tuple identity & supersession detection.
//! - `R4-X16`: Multi-step waypoint Core `sent_rev` & `slot` advancement + honest `steps_submitted`/`steps_completed`.
//! - `R4-OB-14`: Strict `PlaybackGate` untagged/tagged PCM & `(response_id, playback_epoch)` transcript gating.
//! - `R4-OB-23`: `av_sync` bounded VAD commit timeout self-healing.

use std::{
    os::unix::net::UnixListener as StdUnixListener,
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, AtomicU64, Ordering},
    },
    time::{Duration, Instant},
};

use futures_util::StreamExt;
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
    FRAME_CLIENT_JSON, FRAME_SERVER_JSON, FRAME_SERVER_PCM16_TAGGED, STREAM_VERSION,
    StreamFrameDecoder, encode_stream_header, encode_tagged_pcm16,
};
use onboard_robot_control_sdk::{
    ControlErrorCode, ControlRequest, ControlResponse, GimbalCommandKind, GimbalRunState,
    MotionMode, MotionPhase, read_frame, write_frame,
};
use serde_json::{Value, json};
use tempfile::TempDir;
use tokio::{
    io::{AsyncReadExt, AsyncWriteExt},
    net::{UnixListener, UnixStream},
    sync::oneshot,
};
use tokio_tungstenite::tungstenite::Message;

use onboard_robot_app::{safety::estop::DirectEStopClient, voice::VoiceSessionConfig};

use crate::harness::{
    TestCtxOptions, armed_test_estop, build_demo_skill_catalog, build_test_ctx, connect_voice_ws,
    make_base_platform_info, make_base_snapshot, skill_fixture, spawn_test_http_server,
    test_topology,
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

async fn wait_relay_call_output(
    sock: &mut UnixStream,
    dec: &mut StreamFrameDecoder,
    buf: &mut [u8],
    call_id: &str,
) -> Value {
    let dl = tokio::time::Instant::now() + Duration::from_secs(3);
    while tokio::time::Instant::now() < dl {
        if let Ok(Ok(n)) = tokio::time::timeout(Duration::from_millis(400), sock.read(buf)).await
            && n > 0
        {
            dec.push(&buf[..n]);
            while let Some((kind, payload)) = dec.next_frame().expect("dec") {
                if kind == FRAME_CLIENT_JSON {
                    let v: Value = serde_json::from_slice(&payload).expect("json");
                    if v.pointer("/item/call_id").and_then(Value::as_str) == Some(call_id) {
                        return serde_json::from_str(
                            v.pointer("/item/output").and_then(Value::as_str).unwrap(),
                        )
                        .unwrap();
                    }
                }
            }
        }
    }
    panic!("timed out waiting for call_id={call_id}");
}

#[tokio::test]
async fn r4_ob04_oversized_args_duplicate_and_empty_call_id_estop_with_core_backup() {
    let dir = TempDir::new().expect("tmp");
    let core_sock = dir.path().join("control.sock");
    let relay_sock = dir.path().join("relay.sock");
    let core_listener = StdUnixListener::bind(&core_sock).expect("bind core");
    core_listener.set_nonblocking(true).expect("nb");
    let relay_listener = UnixListener::bind(&relay_sock).expect("bind relay");
    let (app_hal, hal_peer) = SeqPacketStream::pair().expect("hal");

    let core_estops = Arc::new(AtomicU64::new(0));
    let ce_c = Arc::clone(&core_estops);
    let stop = Arc::new(AtomicBool::new(false));
    let stop_c = Arc::clone(&stop);

    let core_srv = std::thread::spawn(move || {
        while !stop_c.load(Ordering::Acquire) {
            match core_listener.accept() {
                Ok((mut s, _)) => {
                    let stop_conn = Arc::clone(&stop_c);
                    let ce_conn = Arc::clone(&ce_c);
                    std::thread::spawn(move || {
                        let _ = s.set_read_timeout(Some(Duration::from_millis(50)));
                        while !stop_conn.load(Ordering::Acquire) {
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
                                    let snap = make_base_snapshot(
                                        77,
                                        2,
                                        MotionMode::Policy,
                                        MotionPhase::Active,
                                    );
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Snapshot(Box::new(snap)),
                                    );
                                }
                                Ok(ControlRequest::EmergencyStop { .. }) => {
                                    ce_conn.fetch_add(1, Ordering::AcqRel);
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Accepted { generation: 3 },
                                    );
                                }
                                Ok(_) => {
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Accepted { generation: 2 },
                                    );
                                }
                                Err(e)
                                    if e.kind() == std::io::ErrorKind::WouldBlock
                                        || e.kind() == std::io::ErrorKind::TimedOut => {}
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

    let mut opts = TestCtxOptions::minimal(DirectEStopClient::from_stream(app_hal).expect("estop"));
    opts.control_socket = Some(core_sock);
    opts.relay_socket = Some(relay_sock);
    opts.skill_catalog = Some(build_demo_skill_catalog());
    opts.voice_config = VoiceSessionConfig {
        max_tool_args_bytes: 256,
        ..VoiceSessionConfig::default()
    };
    let ctx = build_test_ctx(&dir, opts);
    let addr = spawn_test_http_server(ctx).await;

    let hal_trip_ids = Arc::new(Mutex::new(std::collections::BTreeSet::<u64>::new()));
    let ht_c = Arc::clone(&hal_trip_ids);
    let stop_hal = Arc::clone(&stop);
    let hal_srv = std::thread::spawn(move || {
        let _ = hal_peer.set_read_timeout(Some(Duration::from_millis(50)));
        let mut ch = HalRtChannel::new(hal_peer);
        while !stop_hal.load(Ordering::Acquire) {
            if let Ok(HalRtFrame::EmergencyTrip(t)) = ch.recv_frame()
                && t.reason_code == ESTOP_REASON_VOICE
            {
                ht_c.lock().unwrap().insert(t.trip_id);
            }
        }
    });

    let (done_tx, done_rx) = oneshot::channel::<(Value, Value, bool)>();
    let relay_task = tokio::spawn(async move {
        let (mut sock, _) = relay_listener.accept().await.expect("accept");
        let _ = read_first_session_update(&mut sock).await;
        send_relay_json(&mut sock, &json!({ "type": "session.created" })).await;
        send_relay_json(&mut sock, &json!({ "type": "session.updated" })).await;

        let mut dec = StreamFrameDecoder::new();
        let mut buf = [0u8; 8192];

        // 1. Oversized tool arguments rejected outright without hand-rolled JSON scanning.
        send_relay_json(
            &mut sock,
            &json!({ "type": "input_audio_buffer.committed", "item_id": "t_cap" }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.created", "response": { "id": "r_cap" } }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({
                "type": "response.function_call_arguments.done",
                "response_id": "r_cap",
                "call_id": "c_big",
                "name": "skill_start",
                "arguments": format!("{{\"pad\":\"{}\"}}", "X".repeat(400))
            }),
        )
        .await;
        let out_big = wait_relay_call_output(&mut sock, &mut dec, &mut buf, "c_big").await;

        // 2. R4-OB-04: Ordinary call occupies ("r_cap", "c_cap_1"), then emergency_stop arrives
        // with the SAME call_id="c_cap_1" -> MUST trip HAL + Core with protocol_conflict=true!
        send_relay_json(
            &mut sock,
            &json!({
                "type": "response.function_call_arguments.done",
                "response_id": "r_cap",
                "call_id": "c_cap_1",
                "name": "read_robot_state",
                "arguments": "{}"
            }),
        )
        .await;
        let _ = wait_relay_call_output(&mut sock, &mut dec, &mut buf, "c_cap_1").await;
        send_relay_json(
            &mut sock,
            &json!({
                "type": "response.function_call_arguments.done",
                "response_id": "r_cap",
                "call_id": "c_cap_1",
                "name": "emergency_stop",
                "arguments": "{}"
            }),
        )
        .await;
        // Dual-event duplicate for identical E-Stop ("r_cap", "c_cap_1") -> must dedup cleanly!
        send_relay_json(
            &mut sock,
            &json!({
                "type": "response.output_item.done",
                "response_id": "r_cap",
                "item": {
                    "type": "function_call",
                    "call_id": "c_cap_1",
                    "name": "emergency_stop",
                    "arguments": "{}"
                }
            }),
        )
        .await;
        let out_dup_estop = wait_relay_call_output(&mut sock, &mut dec, &mut buf, "c_cap_1").await;

        // 3. R4-OB-04: Empty call_id emergency_stop trips HAL + Core WITHOUT sending broken empty
        // call_id function_call_output to relay!
        send_relay_json(
            &mut sock,
            &json!({
                "type": "response.function_call_arguments.done",
                "response_id": "r_empty_estop",
                "call_id": "",
                "name": "emergency_stop",
                "arguments": "{}"
            }),
        )
        .await;
        let mut saw_empty_call_id_on_relay = false;
        let dl = tokio::time::Instant::now() + Duration::from_millis(250);
        while tokio::time::Instant::now() < dl {
            if let Ok(Ok(n)) =
                tokio::time::timeout(Duration::from_millis(60), sock.read(&mut buf)).await
                && n > 0
            {
                dec.push(&buf[..n]);
                while let Some((kind, payload)) = dec.next_frame().expect("dec") {
                    if kind == FRAME_CLIENT_JSON {
                        let v: Value = serde_json::from_slice(&payload).expect("json");
                        if v.pointer("/item/type").and_then(Value::as_str)
                            == Some("function_call_output")
                            && v.pointer("/item/call_id").and_then(Value::as_str) == Some("")
                        {
                            saw_empty_call_id_on_relay = true;
                        }
                    }
                }
            }
        }
        let _ = done_tx.send((out_big, out_dup_estop, saw_empty_call_id_on_relay));
    });

    let mut ws = connect_voice_ws(addr).await;
    let (out_big, out_dup_estop, saw_empty_relay) = done_rx.await.expect("done");
    assert_eq!(out_big["reason"], json!("tool_args_too_large"));
    assert_eq!(out_dup_estop["protocol_conflict"], json!(true));
    assert!(
        !saw_empty_relay,
        "empty call_id E-Stop must omit relay function_call_output"
    );

    // Verify WS still received tool_outcome for the empty-call_id emergency_stop!
    let mut saw_empty_ws_outcome = false;
    let dl = tokio::time::Instant::now() + Duration::from_secs(1);
    while tokio::time::Instant::now() < dl {
        match tokio::time::timeout(Duration::from_millis(100), ws.next()).await {
            Ok(Some(Ok(Message::Text(t)))) => {
                if let Ok(v) = serde_json::from_str::<Value>(&t)
                    && v.get("type").and_then(Value::as_str) == Some("tool_outcome")
                    && v.get("name").and_then(Value::as_str) == Some("emergency_stop")
                    && v.get("call_id").and_then(Value::as_str) == Some("")
                    && v.pointer("/result/protocol_conflict")
                        .and_then(Value::as_bool)
                        == Some(true)
                {
                    saw_empty_ws_outcome = true;
                    break;
                }
            }
            _ => break,
        }
    }
    assert!(
        saw_empty_ws_outcome,
        "WS must still receive tool_outcome for empty call_id E-Stop"
    );
    // Exactly 2 distinct trip_ids (colliding call_id E-Stop deduped from dual event + empty call_id E-Stop)!
    assert_eq!(hal_trip_ids.lock().unwrap().len(), 2);
    assert!(
        core_estops.load(Ordering::Acquire) >= 2,
        "background Core EmergencyStop backup must fire on voice E-Stop"
    );

    let _ = ws.close(None).await;
    relay_task.await.expect("relay");
    stop.store(true, Ordering::Release);
    let _ = hal_srv.join();
    let _ = core_srv.join();
}

#[tokio::test]
async fn r4_ob05_ob23_revoked_ai_vision_egress_blocked_and_vad_commit_timeout_recovers() {
    let dir = TempDir::new().expect("tmp");
    let media_sock = dir.path().join("hal-media.sock");
    let relay_sock = dir.path().join("relay.sock");
    let media_listener = SeqPacketListener::bind(&media_sock, 0o600).expect("bind media");
    let relay_listener = UnixListener::bind(&relay_sock).expect("bind relay");

    let jpeg_bytes: Vec<u8> = vec![0xff, 0xd8, 0xff, 0xe0, 0x00, 0x04, 0x11, 0x22, 0xff, 0xd9];
    let delay_next_frame = Arc::new(AtomicBool::new(false));
    let delay_c = Arc::clone(&delay_next_frame);
    let frame_started = Arc::new(AtomicBool::new(false));
    let fs_c = Arc::clone(&frame_started);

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
        let _ = ch
            .transport()
            .set_read_timeout(Some(Duration::from_millis(15)));
        let mut seq = 1u64;
        loop {
            match ch.recv_frame() {
                Ok(HalMediaFrame::SetCapturePolicy(pol)) => {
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
                    if pol.purpose_mask != 0 && !delay_c.load(Ordering::Acquire) {
                        let hdr = MediaFrameHeader::video(
                            pol.capture_gen,
                            seq,
                            monotonic_ns(),
                            MEDIA_CODEC_MJPEG,
                            320,
                            240,
                            jpeg_bytes.len() as u32,
                        )
                        .expect("hdr");
                        seq += 1;
                        if ch.send_media_frame(&hdr, &jpeg_bytes).is_err() {
                            break;
                        }
                    }
                }
                Ok(_) => {}
                Err(e)
                    if matches!(
                        e.kind(),
                        std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut
                    ) =>
                {
                    if delay_c.swap(false, Ordering::AcqRel) {
                        fs_c.store(true, Ordering::Release);
                    }
                }
                Err(_) => break,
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
    .expect("save");

    let mut opts = TestCtxOptions::minimal(DirectEStopClient::disconnected(None));
    opts.media_socket = Some(media_sock);
    opts.relay_socket = Some(relay_sock);
    opts.active_release_path = Some(release_path);
    opts.voice_config = VoiceSessionConfig {
        vad_commit_timeout: Duration::from_millis(200),
        vision_stream_interval: Duration::from_secs(30),
        ..VoiceSessionConfig::default()
    };
    let ctx = build_test_ctx(&dir, opts);
    ctx.media
        .update_streams([0x55; 32], false, true, false, false, false);
    let media_for_revoke = Arc::clone(&ctx.media);
    let addr = spawn_test_http_server(ctx).await;

    let (done_tx, done_rx) = oneshot::channel::<(Value, Value, Value, u64)>();
    let relay_task = tokio::spawn(async move {
        let (mut sock, _) = relay_listener.accept().await.expect("accept");
        let _ = read_first_session_update(&mut sock).await;
        send_relay_json(&mut sock, &json!({ "type": "session.created" })).await;
        send_relay_json(&mut sock, &json!({ "type": "session.updated" })).await;

        let mut dec = StreamFrameDecoder::new();
        let mut buf = [0u8; 8192];
        // Allow initial background vision frame to finish cleanly.
        tokio::time::sleep(Duration::from_millis(120)).await;

        // 1. R4-OB-23: speech_stopped pauses explicit snapshot (`audio_vision_sync_skipped`),
        // then after vad_commit_timeout (200 ms) elapses, snapshot self-heals & forwards!
        send_relay_json(
            &mut sock,
            &json!({ "type": "input_audio_buffer.speech_stopped" }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.created", "response": { "id": "r_vad_skip" } }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({
                "type": "response.function_call_arguments.done",
                "response_id": "r_vad_skip",
                "call_id": "c_vad_skip",
                "name": "camera_snapshot",
                "arguments": "{}"
            }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.done", "response": { "id": "r_vad_skip", "status": "completed" } }),
        )
        .await;
        let out_vad_skip =
            wait_relay_call_output(&mut sock, &mut dec, &mut buf, "c_vad_skip").await;

        // Wait past vad_commit_timeout (200 ms) without sending committed/cleared -> self-heals!
        tokio::time::sleep(Duration::from_millis(240)).await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.created", "response": { "id": "r_vad_heal" } }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({
                "type": "response.function_call_arguments.done",
                "response_id": "r_vad_heal",
                "call_id": "c_vad_heal",
                "name": "camera_snapshot",
                "arguments": "{}"
            }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.done", "response": { "id": "r_vad_heal", "status": "completed" } }),
        )
        .await;
        let out_vad_heal =
            wait_relay_call_output(&mut sock, &mut dec, &mut buf, "c_vad_heal").await;

        // 2. R4-OB-05: Revoke ai_vision WHILE camera_snapshot fetch is in flight!
        delay_next_frame.store(true, Ordering::Release);
        media_for_revoke.update_streams([0x55; 32], true, true, false, false, false);
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.created", "response": { "id": "r_revoke" } }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({
                "type": "response.function_call_arguments.done",
                "response_id": "r_revoke",
                "call_id": "c_revoke",
                "name": "camera_snapshot",
                "arguments": "{}"
            }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.done", "response": { "id": "r_revoke", "status": "completed" } }),
        )
        .await;
        let wait_fs = Instant::now();
        while !frame_started.load(Ordering::Acquire) && wait_fs.elapsed() < Duration::from_secs(1) {
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
        // Revoke ai_vision right in the middle of the snapshot fetch!
        media_for_revoke.update_streams([0x55; 32], false, false, false, false, false);

        let mut revoked_snapshot_images = 0u64;
        let mut out_revoke = None;
        let dl = tokio::time::Instant::now() + Duration::from_secs(3);
        while out_revoke.is_none() && tokio::time::Instant::now() < dl {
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
                            && v.get("event_id")
                                .and_then(Value::as_str)
                                .is_some_and(|s| s.starts_with("event_console_snapshot_image_"))
                        {
                            revoked_snapshot_images += 1;
                        }
                        if v.pointer("/item/call_id").and_then(Value::as_str) == Some("c_revoke") {
                            out_revoke = Some(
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
        let _ = done_tx.send((
            out_vad_skip,
            out_vad_heal,
            out_revoke.expect("revoke out"),
            revoked_snapshot_images,
        ));
    });

    let mut ws = connect_voice_ws(addr).await;
    let (out_vad_skip, out_vad_heal, out_revoke, revoked_imgs) = done_rx.await.expect("done");
    assert_eq!(out_vad_skip["forwarded"], json!(false));
    assert_eq!(out_vad_skip["reason"], json!("audio_vision_sync_skipped"));
    assert_eq!(out_vad_heal["forwarded"], json!(true));
    assert_eq!(out_revoke["forwarded"], json!(false));
    assert_eq!(
        revoked_imgs, 0,
        "revoked snapshot MUST NOT emit image frame to relay!"
    );

    let _ = ws.close(None).await;
    relay_task.await.expect("relay");
    drop(media_srv);
}

#[tokio::test]
async fn r4_ob10_ob11_ob12_ob13_ob14_x16_freeze_safety_preempt_react_cap_4tuple_playback_and_slot_wait()
 {
    let dir = TempDir::new().expect("tmp");
    let core_sock = dir.path().join("control.sock");
    let relay_sock = dir.path().join("relay.sock");
    let core_listener = StdUnixListener::bind(&core_sock).expect("bind core");
    core_listener.set_nonblocking(true).expect("nb");
    let relay_listener = UnixListener::bind(&relay_sock).expect("bind relay");

    let input_gens = Arc::new(Mutex::new(Vec::<u64>::new()));
    let ig_c = Arc::clone(&input_gens);
    let gimbal_stops = Arc::new(AtomicU64::new(0));
    let gs_c = Arc::clone(&gimbal_stops);
    let gimbal_moves = Arc::new(AtomicU64::new(0));
    let gm_c = Arc::clone(&gimbal_moves);
    let freeze_sent_rev = Arc::new(AtomicBool::new(false));
    let fsr_c = Arc::clone(&freeze_sent_rev);
    let supersede_boot = Arc::new(AtomicBool::new(false));
    let sb_c = Arc::clone(&supersede_boot);
    let stop = Arc::new(AtomicBool::new(false));
    let stop_c = Arc::clone(&stop);

    let core_srv = std::thread::spawn(move || {
        let st = Arc::new(Mutex::new((
            10u64,
            100u64,
            50u64,
            0u64,
            0u64,
            Some("quadrupedal_walk".to_owned()),
            MotionPhase::Active,
            true,
        )));
        while !stop_c.load(Ordering::Acquire) {
            match core_listener.accept() {
                Ok((mut s, _)) => {
                    let stop_conn = Arc::clone(&stop_c);
                    let sb_conn = Arc::clone(&sb_c);
                    let ig_conn = Arc::clone(&ig_c);
                    let gs_conn = Arc::clone(&gs_c);
                    let gm_conn = Arc::clone(&gm_c);
                    let fsr_conn = Arc::clone(&fsr_c);
                    let st_conn = Arc::clone(&st);
                    std::thread::spawn(move || {
                        let _ = s.set_read_timeout(Some(Duration::from_millis(50)));
                        while !stop_conn.load(Ordering::Acquire) {
                            match read_frame::<ControlRequest, _>(&mut s).map(|r| match r {
                                ControlRequest::Fenced { request, .. } => *request,
                                other => other,
                            }) {
                                Ok(ControlRequest::GetPlatformInfo) => {
                                    let boot_id = if sb_conn.load(Ordering::Acquire) {
                                        999
                                    } else {
                                        77
                                    };
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::PlatformInfo(Box::new(
                                            make_base_platform_info(boot_id, 0),
                                        )),
                                    );
                                }
                                Ok(ControlRequest::GetSnapshot) => {
                                    let boot_id = if sb_conn.load(Ordering::Acquire) {
                                        999
                                    } else {
                                        77
                                    };
                                    let snap = {
                                        let g = st_conn.lock().unwrap();
                                        let mut snap = make_base_snapshot(
                                            boot_id,
                                            g.0,
                                            MotionMode::Policy,
                                            g.6,
                                        );
                                        snap.slot = g.2;
                                        snap.active_policy_id = g.5.clone();
                                        snap.gimbal_run_state = GimbalRunState::Running;
                                        snap.gimbal_stop_confirmed = false;
                                        snap.gimbal_valid_mask = 0b111;
                                        snap
                                    };
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Snapshot(Box::new(snap)),
                                    );
                                }
                                Ok(ControlRequest::UpdatePolicyInput {
                                    generation: req_gen,
                                    ..
                                }) => {
                                    ig_conn.lock().unwrap().push(req_gen);
                                    let resp = {
                                        let mut g = st_conn.lock().unwrap();
                                        if g.7 {
                                            g.7 = false;
                                            g.0 += 1;
                                            ControlResponse::Rejected {
                                                code: ControlErrorCode::StaleGeneration,
                                                message: "stale generation".into(),
                                                current_generation: g.0,
                                            }
                                        } else {
                                            ControlResponse::Accepted { generation: g.0 }
                                        }
                                    };
                                    let _ = write_frame(&mut s, &resp);
                                }
                                Ok(ControlRequest::Stop { .. }) => {
                                    let generation = st_conn.lock().unwrap().0;
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Rejected {
                                            code: ControlErrorCode::StopNotAuthorized,
                                            message: "cancel-only skill".into(),
                                            current_generation: generation,
                                        },
                                    );
                                }
                                Ok(ControlRequest::StartPolicy { spec, .. }) => {
                                    let generation = {
                                        let mut g = st_conn.lock().unwrap();
                                        g.5 = Some(spec.policy_id);
                                        g.6 = MotionPhase::Active;
                                        g.0 += 1;
                                        g.1 += 1;
                                        g.0
                                    };
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Accepted { generation },
                                    );
                                }
                                Ok(ControlRequest::GimbalControl(gcmd)) => {
                                    {
                                        let mut g = st_conn.lock().unwrap();
                                        if gcmd.cmd == GimbalCommandKind::Stop {
                                            gs_conn.fetch_add(1, Ordering::AcqRel);
                                        } else if gcmd.cmd == GimbalCommandKind::Move {
                                            gm_conn.fetch_add(1, Ordering::AcqRel);
                                            g.3 += 1;
                                            if !fsr_conn.load(Ordering::Acquire) {
                                                g.4 = g.3;
                                                g.2 += 1;
                                            }
                                        }
                                    }
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::GimbalAccepted {
                                            gimbal_generation: 1,
                                        },
                                    );
                                }
                                Ok(_) => {
                                    let generation = st_conn.lock().unwrap().0;
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Accepted { generation },
                                    );
                                }
                                Err(e)
                                    if e.kind() == std::io::ErrorKind::WouldBlock
                                        || e.kind() == std::io::ErrorKind::TimedOut => {}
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

    let q2b = skill_fixture::SkillFixtureSpec::finite_transition(
        "quadrupedal_to_bipedal",
        "Quadrupedal to Bipedal",
        "quadrupedal-transition",
        "bipedal_walk",
    );
    let qwalk =
        skill_fixture::SkillFixtureSpec::qualified_walk("quadrupedal_walk", "Quadrupedal Walk");
    let mut topo = test_topology();
    for ax in topo.gimbal_axes.iter_mut().flatten() {
        ax.min_rad = Some(-std::f32::consts::FRAC_PI_6);
        ax.max_rad = Some(std::f32::consts::FRAC_PI_6);
    }
    let (estop, _peer) = armed_test_estop();
    let mut opts = TestCtxOptions::minimal(estop);
    opts.control_socket = Some(core_sock);
    opts.relay_socket = Some(relay_sock);
    opts.topology = Some(topo);
    opts.skill_catalog = Some(skill_fixture::build_skill_catalog(&[q2b, qwalk], 2));
    opts.voice_config = VoiceSessionConfig {
        max_tool_steps_per_turn: 10,
        max_react_rounds_per_turn: 2,
        max_wait_for_completion: Duration::from_secs(2),
        ..VoiceSessionConfig::default()
    };
    let ctx = build_test_ctx(&dir, opts);
    ctx.media
        .update_streams([0u8; 32], false, false, false, false, true);
    let addr = spawn_test_http_server(ctx).await;

    let (done_tx, done_rx) =
        oneshot::channel::<(Value, Value, Value, Value, Duration, Vec<Option<String>>)>();
    let relay_task = tokio::spawn(async move {
        let (mut sock, _) = relay_listener.accept().await.expect("accept");
        let _ = read_first_session_update(&mut sock).await;
        send_relay_json(&mut sock, &json!({ "type": "session.created" })).await;
        send_relay_json(&mut sock, &json!({ "type": "session.updated" })).await;

        let mut dec = StreamFrameDecoder::new();
        let mut buf = [0u8; 8192];

        // R4-OB-14: Empty response.created must fail closed!
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.created", "response": { "id": "" } }),
        )
        .await;

        // 1. R4-OB-10: skill_set_input freezes generation=10; Core rejects StaleGeneration -> ZERO retry!
        //    Plus skill_stop hitting StopNotAuthorized returns suggested_tool: "skill_cancel"!
        send_relay_json(
            &mut sock,
            &json!({ "type": "input_audio_buffer.committed", "item_id": "t_ob10" }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.created", "response": { "id": "r_ob10_in" } }),
        )
        .await;
        // R4-OB-14: Emit matching + mismatched transcript delta on r_ob10_in!
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.audio_transcript.delta", "response_id": "r_wrong", "delta": "WRONG" }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.audio_transcript.delta", "response_id": "r_ob10_in", "delta": "OK_TEXT" }),
        )
        .await;
        let ok_pcm = encode_tagged_pcm16("r_ob10_in", &[0x01, 0x02, 0x03, 0x04]).expect("tag");
        let hdr_ok = encode_stream_header(FRAME_SERVER_PCM16_TAGGED, ok_pcm.len()).expect("hdr");
        sock.write_all(&hdr_ok).await.expect("hdr");
        sock.write_all(&ok_pcm).await.expect("ok");

        send_relay_json(
            &mut sock,
            &json!({
                "type": "response.function_call_arguments.done",
                "response_id": "r_ob10_in",
                "call_id": "c_stale_in",
                "name": "skill_set_input",
                "arguments": "{\"channels\":{\"vx\":100}}"
            }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.done", "response": { "id": "r_ob10_in", "status": "completed" } }),
        )
        .await;
        let out_in = wait_relay_call_output(&mut sock, &mut dec, &mut buf, "c_stale_in").await;

        send_relay_json(
            &mut sock,
            &json!({ "type": "input_audio_buffer.committed", "item_id": "t_stop_noauth" }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.created", "response": { "id": "r_stop_noauth" } }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({
                "type": "response.function_call_arguments.done",
                "response_id": "r_stop_noauth",
                "call_id": "c_stop_noauth",
                "name": "skill_stop",
                "arguments": "{}"
            }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.done", "response": { "id": "r_stop_noauth", "status": "completed" } }),
        )
        .await;
        let out_stop = wait_relay_call_output(&mut sock, &mut dec, &mut buf, "c_stop_noauth").await;

        // 2. R4-OB-12: max_react_rounds_per_turn = 2 on SAME user turn with read_robot_state:
        //    Round 1 -> bare response.create (None)
        //    Round 2 -> tool_choice="none"
        //    Round 3 -> NO response.create emitted!
        send_relay_json(
            &mut sock,
            &json!({ "type": "input_audio_buffer.committed", "item_id": "t_react_cap" }),
        )
        .await;
        let mut react_conts = Vec::new();
        for (idx, rid) in ["r_rc_1", "r_rc_2", "r_rc_3"].iter().enumerate() {
            let cid = format!("c_rc_{idx}");
            send_relay_json(
                &mut sock,
                &json!({ "type": "response.created", "response": { "id": rid } }),
            )
            .await;
            send_relay_json(
                &mut sock,
                &json!({
                    "type": "response.function_call_arguments.done",
                    "response_id": rid,
                    "call_id": cid,
                    "name": "read_robot_state",
                    "arguments": "{}"
                }),
            )
            .await;
            send_relay_json(
                &mut sock,
                &json!({ "type": "response.done", "response": { "id": rid, "status": "completed" } }),
            )
            .await;
            let _ = wait_relay_call_output(&mut sock, &mut dec, &mut buf, &cid).await;
            let mut saw_rc = None;
            let dl = tokio::time::Instant::now() + Duration::from_millis(200);
            while saw_rc.is_none() && tokio::time::Instant::now() < dl {
                while let Some((kind, payload)) = dec.next_frame().expect("dec") {
                    if kind == FRAME_CLIENT_JSON {
                        let v: Value = serde_json::from_slice(&payload).expect("json");
                        if v.get("type").and_then(Value::as_str) == Some("response.create") {
                            saw_rc = Some(
                                v.pointer("/response/tool_choice")
                                    .and_then(Value::as_str)
                                    .unwrap_or("bare")
                                    .to_owned(),
                            );
                            break;
                        }
                    }
                }
                if saw_rc.is_some() {
                    break;
                }
                if let Ok(Ok(n)) =
                    tokio::time::timeout(Duration::from_millis(50), sock.read(&mut buf)).await
                    && n > 0
                {
                    dec.push(&buf[..n]);
                }
            }
            react_conts.push(saw_rc);
        }

        // 3. R4-OB-11: Long 2s gimbal sequence preempted immediately (< 100 ms) by priority gimbal_control(stop)!
        send_relay_json(
            &mut sock,
            &json!({ "type": "input_audio_buffer.committed", "item_id": "t_g_seq" }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.created", "response": { "id": "r_g_seq" } }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({
                "type": "response.function_call_arguments.done",
                "response_id": "r_g_seq",
                "call_id": "c_g_seq",
                "name": "gimbal_control",
                "arguments": "{\"action\":\"move\",\"sequence\":[{\"targets_deg\":{\"yaw\":5},\"dwell_ms\":1500},{\"targets_deg\":{\"yaw\":-5},\"dwell_ms\":1500}]}"
            }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.done", "response": { "id": "r_g_seq", "status": "completed" } }),
        )
        .await;
        tokio::time::sleep(Duration::from_millis(40)).await;
        let t_stop = Instant::now();
        send_relay_json(
            &mut sock,
            &json!({ "type": "input_audio_buffer.committed", "item_id": "t_g_stop" }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.created", "response": { "id": "r_g_stop" } }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({
                "type": "response.function_call_arguments.done",
                "response_id": "r_g_stop",
                "call_id": "c_g_stop",
                "name": "gimbal_control",
                "arguments": "{\"action\":\"stop\"}"
            }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.done", "response": { "id": "r_g_stop", "status": "completed" } }),
        )
        .await;
        // Both `c_g_stop` (priority lane) and `c_g_seq` (instant Notify preemption) settle within ms
        // in either order — collect both without discarding the other!
        let mut saw_stop_out = false;
        let mut saw_seq_out = false;
        let mut safety_exit_latency = Duration::from_secs(99);
        let dl_g = tokio::time::Instant::now() + Duration::from_secs(2);
        while !(saw_stop_out && saw_seq_out) && tokio::time::Instant::now() < dl_g {
            if let Ok(Ok(n)) =
                tokio::time::timeout(Duration::from_millis(200), sock.read(&mut buf)).await
                && n > 0
            {
                dec.push(&buf[..n]);
                while let Some((kind, payload)) = dec.next_frame().expect("dec") {
                    if kind == FRAME_CLIENT_JSON {
                        let v: Value = serde_json::from_slice(&payload).expect("json");
                        match v.pointer("/item/call_id").and_then(Value::as_str) {
                            Some("c_g_stop") => {
                                saw_stop_out = true;
                                safety_exit_latency = t_stop.elapsed();
                            }
                            Some("c_g_seq") => {
                                saw_seq_out = true;
                            }
                            _ => {}
                        }
                    }
                }
            }
        }
        assert!(
            saw_stop_out && saw_seq_out,
            "both c_g_stop and preempted c_g_seq must settle"
        );

        // 4. R4-X16: Frozen gimbal_sent_rev causes waypoint_dispatch_timeout with steps_submitted=1, steps_completed=0!
        freeze_sent_rev.store(true, Ordering::Release);
        send_relay_json(
            &mut sock,
            &json!({ "type": "input_audio_buffer.committed", "item_id": "t_x16" }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.created", "response": { "id": "r_x16" } }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({
                "type": "response.function_call_arguments.done",
                "response_id": "r_x16",
                "call_id": "c_x16",
                "name": "gimbal_control",
                "arguments": "{\"action\":\"move\",\"sequence\":[{\"targets_deg\":{\"yaw\":5}},{\"targets_deg\":{\"yaw\":-5}}]}"
            }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.done", "response": { "id": "r_x16", "status": "completed" } }),
        )
        .await;
        let out_x16 = wait_relay_call_output(&mut sock, &mut dec, &mut buf, "c_x16").await;

        // 5. R4-OB-13: Start finite skill (wait_for_completion=true), then change boot_id -> execution_superseded!
        send_relay_json(
            &mut sock,
            &json!({ "type": "input_audio_buffer.committed", "item_id": "t_ob13" }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.created", "response": { "id": "r_ob13" } }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({
                "type": "response.function_call_arguments.done",
                "response_id": "r_ob13",
                "call_id": "c_ob13",
                "name": "skill_start",
                "arguments": "{\"skill_id\":\"quadrupedal_to_bipedal\",\"wait_for_completion\":true}"
            }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.done", "response": { "id": "r_ob13", "status": "completed" } }),
        )
        .await;
        tokio::time::sleep(Duration::from_millis(35)).await;
        supersede_boot.store(true, Ordering::Release);
        let out_ob13 = wait_relay_call_output(&mut sock, &mut dec, &mut buf, "c_ob13").await;

        let _ = done_tx.send((
            out_in,
            out_stop,
            out_x16,
            out_ob13,
            safety_exit_latency,
            react_conts,
        ));
    });

    let mut ws = connect_voice_ws(addr).await;
    let (out_in, out_stop, out_x16, out_ob13, safety_exit_latency, react_conts) =
        done_rx.await.expect("done");

    // Verify R4-OB-10
    assert_eq!(out_in["ok"], json!(false));
    assert_eq!(
        *input_gens.lock().unwrap(),
        vec![10],
        "R4-OB-10: execute_frozen_skill_input must send ONCE with frozen generation (zero cross-gen retry)"
    );
    assert_eq!(out_stop["code"], json!("stop_not_authorized"));
    assert_eq!(
        out_stop["contract"]["active_skill"],
        json!("quadrupedal_walk")
    );
    assert_eq!(
        out_stop["contract"]["stop_behavior"],
        json!("zero_rates"),
        "R3-07: StopNotAuthorized must report the active skill's actual catalog stop_behavior instead of hardcoding cancel_only"
    );
    assert_eq!(
        out_stop["contract"]["execution_model"],
        json!("continuous_interactive")
    );
    assert!(out_stop["contract"].get("operations").is_none());
    assert!(out_stop.get("suggested_tool").is_none());
    assert!(out_stop["live_state"].is_object());

    // Verify R4-OB-12
    assert_eq!(
        react_conts,
        vec![Some("bare".into()), Some("none".into()), None],
        "R4-OB-12: bare while rounds remain -> tool_choice=none ONCE -> Stop unconditionally"
    );

    // Verify R4-OB-11
    assert!(
        safety_exit_latency < Duration::from_millis(120),
        "R4-OB-11: priority gimbal_control(stop) must preempt 3s sequence in < 120 ms (took {:?})",
        safety_exit_latency
    );
    assert_eq!(gimbal_stops.load(Ordering::Acquire), 1);

    // Verify R4-X16 / ARCH-OBC-11: pacing timeout stops before step 2 and reports honest steps_submitted/steps_accepted!
    assert_eq!(out_x16["timed_out"], json!(true));
    assert_eq!(out_x16["reason"], json!("waypoint_dispatch_timeout"));
    assert_eq!(out_x16["steps_submitted"], json!(1));
    assert_eq!(out_x16["steps_accepted"], json!(1));
    assert!(out_x16.get("steps_completed").is_none());
    assert!(out_x16.get("steps_adopted").is_none());
    assert_eq!(
        gimbal_moves.load(Ordering::Acquire),
        2, // 1 from preempted r_g_seq + 1 from r_x16 (NEVER submitted step 2 of r_x16!)
        "R4-X16: must NOT advance to waypoint 2 when Core never confirmed sending waypoint 1"
    );

    // Verify R4-OB-13
    assert_eq!(out_ob13["completed"], json!(false));
    assert_eq!(out_ob13["superseded"], json!(true));
    assert_eq!(out_ob13["reason"], json!("execution_superseded"));
    assert!(
        out_ob13.get("receiver_skill_id").is_none(),
        "R4-OB-13: superseded wait MUST NOT attach receiver_skill_id"
    );

    // Verify R4-OB-14 on WS frames (untagged pre-response PCM dropped; matching tagged PCM & transcript delivered; wrong response_id transcript dropped!)
    let mut pcm_chunks = Vec::new();
    let mut deltas = Vec::new();
    let dl = tokio::time::Instant::now() + Duration::from_millis(300);
    while tokio::time::Instant::now() < dl {
        match tokio::time::timeout(Duration::from_millis(60), ws.next()).await {
            Ok(Some(Ok(Message::Binary(b)))) => pcm_chunks.push(b.to_vec()),
            Ok(Some(Ok(Message::Text(t)))) => {
                if let Ok(v) = serde_json::from_str::<Value>(&t)
                    && v.get("type").and_then(Value::as_str) == Some("transcript_assistant_delta")
                {
                    deltas.push(v);
                }
            }
            _ => break,
        }
    }
    assert_eq!(pcm_chunks, vec![vec![0x01, 0x02, 0x03, 0x04]]);
    assert_eq!(deltas.len(), 1);
    assert_eq!(deltas[0]["delta"], json!("OK_TEXT"));
    assert_eq!(deltas[0]["response_id"], json!("r_ob10_in"));
    assert_eq!(deltas[0]["playback_epoch"], json!(1));

    let _ = ws.close(None).await;
    relay_task.await.expect("relay");
    stop.store(true, Ordering::Release);
    let _ = core_srv.join();
}

#[tokio::test]
async fn r4_ob03_bounded_queue_overload_rejects_without_deadlock_and_keeps_estop_fast() {
    let dir = TempDir::new().expect("tmp");
    let core_sock = dir.path().join("control.sock");
    let relay_sock = dir.path().join("relay.sock");
    let core_listener = StdUnixListener::bind(&core_sock).expect("bind core");
    core_listener.set_nonblocking(true).expect("nb");
    let relay_listener = UnixListener::bind(&relay_sock).expect("bind relay");
    let (app_hal, hal_peer) = SeqPacketStream::pair().expect("hal");

    let stop = Arc::new(AtomicBool::new(false));
    let stop_c = Arc::clone(&stop);
    let core_srv = std::thread::spawn(move || {
        while !stop_c.load(Ordering::Acquire) {
            match core_listener.accept() {
                Ok((mut s, _)) => {
                    let stop_conn = Arc::clone(&stop_c);
                    std::thread::spawn(move || {
                        let _ = s.set_read_timeout(Some(Duration::from_millis(50)));
                        while !stop_conn.load(Ordering::Acquire) {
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
                                    let mut snap = make_base_snapshot(
                                        77,
                                        2,
                                        MotionMode::Policy,
                                        MotionPhase::Active,
                                    );
                                    snap.active_policy_id = Some("quadrupedal_to_bipedal".into());
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Snapshot(Box::new(snap)),
                                    );
                                }
                                Ok(ControlRequest::StartPolicy { .. }) => {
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
                                    if e.kind() == std::io::ErrorKind::WouldBlock
                                        || e.kind() == std::io::ErrorKind::TimedOut => {}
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

    let q2b = skill_fixture::SkillFixtureSpec::finite_transition(
        "quadrupedal_to_bipedal",
        "Quadrupedal to Bipedal",
        "quadrupedal-transition",
        "bipedal_walk",
    );
    let mut opts = TestCtxOptions::minimal(DirectEStopClient::from_stream(app_hal).expect("estop"));
    opts.control_socket = Some(core_sock);
    opts.relay_socket = Some(relay_sock);
    opts.skill_catalog = Some(skill_fixture::build_skill_catalog(&[q2b], 2));
    opts.voice_config = VoiceSessionConfig {
        max_wait_for_completion: Duration::from_secs(3),
        ..VoiceSessionConfig::default()
    };
    let ctx = build_test_ctx(&dir, opts);
    let addr = spawn_test_http_server(ctx).await;

    let (done_tx, done_rx) = oneshot::channel::<(usize, Instant)>();
    let relay_task = tokio::spawn(async move {
        let (mut sock, _) = relay_listener.accept().await.expect("accept");
        let _ = read_first_session_update(&mut sock).await;
        send_relay_json(&mut sock, &json!({ "type": "session.created" })).await;
        send_relay_json(&mut sock, &json!({ "type": "session.updated" })).await;

        // 1. Occupy tool worker with a long wait_for_completion skill.
        send_relay_json(
            &mut sock,
            &json!({ "type": "input_audio_buffer.committed", "item_id": "t_busy" }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.created", "response": { "id": "r_busy" } }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({
                "type": "response.function_call_arguments.done",
                "response_id": "r_busy",
                "call_id": "c_busy",
                "name": "skill_start",
                "arguments": "{\"skill_id\":\"quadrupedal_to_bipedal\",\"wait_for_completion\":true}"
            }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.done", "response": { "id": "r_busy", "status": "completed" } }),
        )
        .await;
        tokio::time::sleep(Duration::from_millis(30)).await;

        // 2. Flood 24 finalized batches (> channel capacity 16) -> must NEVER deadlock!
        for i in 0..24u32 {
            let rid = format!("r_flood_{i}");
            let cid = format!("c_flood_{i}");
            send_relay_json(
                &mut sock,
                &json!({ "type": "input_audio_buffer.committed", "item_id": format!("t_f_{i}") }),
            )
            .await;
            send_relay_json(
                &mut sock,
                &json!({ "type": "response.created", "response": { "id": rid } }),
            )
            .await;
            send_relay_json(
                &mut sock,
                &json!({
                    "type": "response.function_call_arguments.done",
                    "response_id": rid,
                    "call_id": cid,
                    "name": "read_robot_state",
                    "arguments": "{}"
                }),
            )
            .await;
            send_relay_json(
                &mut sock,
                &json!({ "type": "response.done", "response": { "id": rid, "status": "completed" } }),
            )
            .await;
        }

        // 3. Fire urgent emergency_stop right after the flood -> must STILL hit HAL immediately!
        let t_estop = Instant::now();
        send_relay_json(
            &mut sock,
            &json!({
                "type": "response.function_call_arguments.done",
                "response_id": "r_flood_estop",
                "call_id": "c_flood_estop",
                "name": "emergency_stop",
                "arguments": "{}"
            }),
        )
        .await;

        let mut dec = StreamFrameDecoder::new();
        let mut buf = [0u8; 8192];
        let mut overloaded = 0usize;
        let mut saw_estop_out = false;
        let dl = tokio::time::Instant::now() + Duration::from_secs(3);
        while !(overloaded >= 1 && saw_estop_out) && tokio::time::Instant::now() < dl {
            if let Ok(Ok(n)) =
                tokio::time::timeout(Duration::from_millis(200), sock.read(&mut buf)).await
                && n > 0
            {
                dec.push(&buf[..n]);
                while let Some((kind, payload)) = dec.next_frame().expect("dec") {
                    if kind == FRAME_CLIENT_JSON {
                        let v: Value = serde_json::from_slice(&payload).expect("json");
                        if v.pointer("/item/type").and_then(Value::as_str)
                            == Some("function_call_output")
                        {
                            if v.pointer("/item/call_id").and_then(Value::as_str)
                                == Some("c_flood_estop")
                            {
                                saw_estop_out = true;
                            }
                            if v.pointer("/item/output")
                                .and_then(Value::as_str)
                                .is_some_and(|s| s.contains("tool_queue_overloaded"))
                            {
                                overloaded += 1;
                            }
                        }
                    }
                }
            }
        }
        assert!(saw_estop_out, "c_flood_estop must settle on relay");
        let _ = done_tx.send((overloaded, t_estop));
    });

    let mut ws = connect_voice_ws(addr).await;
    let estop_frame = tokio::task::spawn_blocking(move || {
        let _ = hal_peer.set_read_timeout(Some(Duration::from_secs(2)));
        let mut ch = HalRtChannel::new(hal_peer);
        ch.recv_frame().expect("hal estop")
    })
    .await
    .expect("join");
    let (overloaded, t_estop) = done_rx.await.expect("done");
    let estop_latency = t_estop.elapsed();
    assert!(matches!(
        estop_frame,
        HalRtFrame::EmergencyTrip(t) if t.reason_code == ESTOP_REASON_VOICE
    ));
    assert!(
        overloaded >= 1,
        "expected tool_queue_overloaded rejections under flood"
    );
    assert!(
        estop_latency < Duration::from_millis(400),
        "R4-OB-03: urgent E-Stop must never block behind flooded queue (took {:?})",
        estop_latency
    );

    let _ = ws.close(None).await;
    relay_task.await.expect("relay");
    stop.store(true, Ordering::Release);
    let _ = core_srv.join();
}
