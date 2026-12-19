// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Browser Voice WebSocket <-> stateless `onboard-realtime-relay` (`ONBRTS04`) session loop.

use std::{
    sync::{
        Arc, Mutex,
        atomic::{AtomicU64, Ordering},
    },
    time::Duration,
};

use futures_util::{SinkExt, StreamExt};
use onboard_realtime_wire::{
    AUDIO_CHANNELS, AUDIO_INPUT_SAMPLE_RATE_HZ, FRAME_CLIENT_JSON, STREAM_VERSION,
    StreamFrameDecoder, encode_stream_header,
};
use serde_json::Value;
use tokio::{
    io::{AsyncReadExt, AsyncWriteExt},
    net::UnixStream,
    sync::mpsc,
};
use tokio_tungstenite::{
    WebSocketStream,
    tungstenite::{Message, protocol::Role},
};

use crate::{
    media::MediaStreamPatch,
    ports::CapturedAudioChunk,
    safety::authority::AuthorityGate,
    tasks::{VoiceCatalogSnapshot, VoiceSkillSummary},
};

use super::{
    av_sync::AudioVisionSyncStateMachine,
    capabilities::SessionUpdateOptions,
    config::{VoiceSessionDeps, VoiceStatusTone},
    guard::VoiceSecurityGuard,
    io_writers::{MediaEnqueueError, OnboardPlaybackSink, RelayWriterHandle, WsWriterHandle},
    schema::{build_dynamic_session_update, build_thin_supervisor_session_update},
    session::{SessionChannels, VoiceSession},
    state::{CancelGuard, CancelSignal, VoiceSessionState, current_session_options, status_event},
    tools::{SessionInbound, ToolWorkerJob, ToolWorkerOutcome, execute_single_admitted_call},
};

static VOICE_SESSION_SEQ: AtomicU64 = AtomicU64::new(0);
const TOOL_QUEUE_CAPACITY: usize = 16;
const SESSION_INBOUND_CAPACITY: usize = 128;
const MAX_RELAY_FRAMES_PER_TURN: usize = 32;
const ONBOARD_AUDIO_POLL_INTERVAL: Duration = Duration::from_millis(20);

/// RAII guard releasing standalone `AuthorityOwner::Voice { session_id, .. }` on session exit.
struct VoiceAuthorityReleaseGuard {
    authority: Arc<AuthorityGate>,
    session_id: u64,
}

impl Drop for VoiceAuthorityReleaseGuard {
    fn drop(&mut self) {
        self.authority.release_voice_session(self.session_id);
    }
}

async fn write_relay_frame(relay: &mut UnixStream, kind: u8, payload: &[u8]) -> bool {
    let Some(hdr) = encode_stream_header(kind, payload.len()) else {
        return false;
    };
    relay.write_all(&hdr).await.is_ok() && relay.write_all(payload).await.is_ok()
}

async fn send_ws_json<S>(ws: &mut WebSocketStream<S>, payload: &Value) -> bool
where
    S: tokio::io::AsyncRead + tokio::io::AsyncWrite + Unpin,
{
    let text = serde_json::to_string(payload).unwrap_or_else(|_| "{}".into());
    ws.send(Message::Text(text.into())).await.is_ok()
}

fn spawn_tool_worker(
    deps: VoiceSessionDeps,
    guard: Arc<Mutex<VoiceSecurityGuard>>,
    voice_skills: Vec<VoiceSkillSummary>,
    cancel: CancelSignal,
    session_tx: mpsc::Sender<SessionInbound>,
) -> mpsc::Sender<ToolWorkerJob> {
    let (job_tx, mut job_rx) = mpsc::channel::<ToolWorkerJob>(TOOL_QUEUE_CAPACITY);
    tokio::spawn(async move {
        while let Some(job) = job_rx.recv().await {
            let expected_epoch = job
                .response
                .as_ref()
                .map_or_else(|| cancel.epoch(), |h| h.frozen_cancel_epoch);
            let result = execute_single_admitted_call(
                &deps,
                &guard,
                job.session_id,
                &voice_skills,
                &job.available_pose_presets,
                job.response.as_deref(),
                &job.call,
                job.pinned_input,
                &cancel,
            )
            .await;
            if session_tx
                .send(SessionInbound::ToolOutcome(ToolWorkerOutcome {
                    call: job.call,
                    result,
                    expected_epoch,
                    speech_epoch: job.speech_epoch,
                }))
                .await
                .is_err()
            {
                break;
            }
        }
    });
    job_tx
}

struct BootstrappedRelay {
    relay: UnixStream,
    catalog: VoiceCatalogSnapshot,
    opts: SessionUpdateOptions,
    audio_json: Value,
    onboard_mic: bool,
    onboard_speaker: bool,
}

async fn bootstrap_voice_relay<S>(
    deps: &VoiceSessionDeps,
    ws: &mut WebSocketStream<S>,
) -> Option<BootstrappedRelay>
where
    S: tokio::io::AsyncRead + tokio::io::AsyncWrite + Unpin + Send + 'static,
{
    let Some(relay_path) = deps.relay_socket.clone() else {
        let _ = send_ws_json(
            ws,
            &status_event(
                Some("offline"),
                VoiceStatusTone::Warn,
                "Voice relay not configured (start onboard-realtime-relay)",
                None,
            ),
        )
        .await;
        return None;
    };

    let relay_res = tokio::time::timeout(
        deps.config.relay_connect_timeout,
        UnixStream::connect(&relay_path),
    )
    .await;
    let mut relay = match relay_res {
        Ok(Ok(stream)) => stream,
        Ok(Err(e)) => {
            let _ = send_ws_json(
                ws,
                &status_event(
                    Some("offline"),
                    VoiceStatusTone::Warn,
                    &format!("Voice relay unavailable ({e})"),
                    None,
                ),
            )
            .await;
            return None;
        }
        Err(_) => {
            let _ = send_ws_json(
                ws,
                &status_event(
                    Some("offline"),
                    VoiceStatusTone::Warn,
                    "Voice relay connection timed out",
                    None,
                ),
            )
            .await;
            return None;
        }
    };

    let deps_init = deps.clone();
    let Ok((catalog, opts, onboard_mic, onboard_speaker)) =
        tokio::task::spawn_blocking(move || {
            let catalog = deps_init.tasks.discover_voice_catalog();
            let opts = current_session_options(&deps_init);
            let digest = deps_init.resolved_platform_digest();
            let onboard_mic = deps_init.media.supports_onboard_audio_capture(digest);
            let onboard_speaker = deps_init.media.supports_onboard_audio_playback(digest);
            if onboard_mic {
                let _ = deps_init
                    .media
                    .patch_streams(digest, MediaStreamPatch::default());
                deps_init.media.clear_captured_audio();
            }
            (catalog, opts, onboard_mic, onboard_speaker)
        })
        .await
    else {
        return None;
    };

    let mut audio_json = deps.config.audio_config().to_wire_json();
    if let Some(obj) = audio_json.as_object_mut() {
        obj.insert(
            "input_route".into(),
            Value::String(if onboard_mic { "onboard" } else { "browser" }.into()),
        );
        obj.insert(
            "output_route".into(),
            Value::String(
                if onboard_speaker {
                    "onboard"
                } else {
                    "browser"
                }
                .into(),
            ),
        );
    }
    let session_update = if deps.authority.is_agent_connected() {
        build_thin_supervisor_session_update(&opts, &deps.config)
    } else {
        build_dynamic_session_update(&catalog.skills, deps.topology.as_ref(), &opts, &deps.config)
    };
    let update_bytes = serde_json::to_vec(&session_update).unwrap_or_default();
    if relay.write_all(STREAM_VERSION).await.is_err()
        || !write_relay_frame(&mut relay, FRAME_CLIENT_JSON, &update_bytes).await
    {
        let _ = send_ws_json(
            ws,
            &status_event(
                Some("offline"),
                VoiceStatusTone::Error,
                "Failed sending session configuration to voice relay",
                None,
            ),
        )
        .await;
        return None;
    }

    let _ = send_ws_json(
        ws,
        &status_event(
            Some("connecting"),
            VoiceStatusTone::Info,
            "Connecting to voice relay…",
            Some(&audio_json),
        ),
    )
    .await;
    Some(BootstrappedRelay {
        relay,
        catalog,
        opts,
        audio_json,
        onboard_mic,
        onboard_speaker,
    })
}

enum DrainStatus {
    Drained,
    MoreBuffered,
    Broken,
}

fn drain_relay_frames(
    session: &mut VoiceSession,
    ws: &WsWriterHandle,
    relay: &RelayWriterHandle,
    decoder: &mut StreamFrameDecoder,
) -> DrainStatus {
    for _ in 0..MAX_RELAY_FRAMES_PER_TURN {
        match decoder.next_frame() {
            Ok(Some((ft, payload))) => {
                if !session.handle_relay_frame(ws, relay, ft, payload) {
                    return DrainStatus::Broken;
                }
            }
            Ok(None) => return DrainStatus::Drained,
            Err(_) => return DrainStatus::Broken,
        }
    }
    DrainStatus::MoreBuffered
}

pub async fn run_voice_ws_session<S>(deps: VoiceSessionDeps, io: S)
where
    S: tokio::io::AsyncRead + tokio::io::AsyncWrite + Unpin + Send + 'static,
{
    let mut ws = WebSocketStream::from_raw_socket(io, Role::Server, None).await;
    let Some(BootstrappedRelay {
        relay,
        catalog,
        opts,
        audio_json,
        onboard_mic,
        onboard_speaker,
    }) = bootstrap_voice_relay(&deps, &mut ws).await
    else {
        let _ = tokio::time::timeout(deps.config.io_write_timeout, ws.close(None)).await;
        return;
    };

    let session_id = VOICE_SESSION_SEQ.fetch_add(1, Ordering::AcqRel) + 1;
    let _authority_release = VoiceAuthorityReleaseGuard {
        authority: Arc::clone(&deps.authority),
        session_id,
    };
    let sync_interval = deps.config.sync_interval;
    let vision_interval = deps.config.vision_stream_interval;
    let io_timeout = deps.config.io_write_timeout;

    let mut av_sync = AudioVisionSyncStateMachine::new();
    av_sync.on_session_update_sent();
    let cancel = CancelSignal::new();
    let _cancel_guard = CancelGuard::new(cancel.clone());

    let audio_cfg = deps.config.audio_config();
    let onboard_playback = onboard_speaker.then(|| OnboardPlaybackSink {
        media: Arc::clone(&deps.media),
        sampler: Arc::clone(&deps.sampler),
        sample_rate_hz: audio_cfg.output_sample_rate,
        channels: audio_cfg.channels as u8,
    });

    let (ws_sink, mut ws_read) = ws.split();
    let (mut relay_read, relay_write) = relay.into_split();
    let (ws_writer, mut ws_writer_task) =
        WsWriterHandle::spawn(ws_sink, io_timeout, cancel.clone(), onboard_playback);
    let (relay_writer, mut relay_writer_task) =
        RelayWriterHandle::spawn(relay_write, deps.clone(), cancel.clone());
    let session_state = VoiceSessionState::new(session_id);
    let session_guard = session_state.guard();
    let (session_tx, mut session_rx) = mpsc::channel::<SessionInbound>(SESSION_INBOUND_CAPACITY);
    let tool_tx = spawn_tool_worker(
        deps.clone(),
        session_guard,
        catalog.skills.clone(),
        cancel.clone(),
        session_tx.clone(),
    );

    let mut reply_rx = deps.agent_hub.subscribe_replies();
    let mut session = VoiceSession::new(
        deps,
        session_state,
        catalog,
        opts,
        audio_json,
        av_sync,
        cancel,
        SessionChannels {
            tool_tx,
            session_tx,
        },
    );

    let mut decoder = StreamFrameDecoder::new();
    let mut relay_buf = [0u8; 8192];
    let mut relay_decoder_has_more = false;
    let mut sync_tick = tokio::time::interval(sync_interval);
    sync_tick.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
    let mut vision_tick = tokio::time::interval(vision_interval);
    vision_tick.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
    let mut audio_poll_tick = tokio::time::interval(ONBOARD_AUDIO_POLL_INTERVAL);
    audio_poll_tick.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
    let mut audio_poll_task: Option<tokio::task::JoinHandle<Vec<CapturedAudioChunk>>> = None;

    'session: loop {
        let has_vision_task = session.vision_task.is_some();
        let has_sync_task = session.sync_task.is_some();

        tokio::select! {
            biased;
            _ = &mut ws_writer_task => break 'session,
            _ = &mut relay_writer_task => break 'session,
            read_res = relay_read.read(&mut relay_buf), if !relay_decoder_has_more => {
                match read_res {
                    Ok(0) | Err(_) => {
                        let (tone, msg) = if let Some(err) =
                            (!session.relay_live).then_some(session.last_relay_error.as_deref()).flatten()
                        {
                            (VoiceStatusTone::Error, err)
                        } else if session.relay_live {
                            (VoiceStatusTone::Warn, "Voice session closed by upstream")
                        } else {
                            (
                                VoiceStatusTone::Warn,
                                "Voice relay unavailable · Verify Realtime relay endpoint and credentials",
                            )
                        };
                        let _ = ws_writer.try_send_json(&status_event(
                            Some("offline"),
                            tone,
                            msg,
                            None,
                        ));
                        break 'session;
                    }
                    Ok(n) => {
                        decoder.push(&relay_buf[..n]);
                        match drain_relay_frames(&mut session, &ws_writer, &relay_writer, &mut decoder) {
                            DrainStatus::Drained => relay_decoder_has_more = false,
                            DrainStatus::MoreBuffered => relay_decoder_has_more = true,
                            DrainStatus::Broken => break 'session,
                        }
                    }
                }
            }
            Some(inbound) = session_rx.recv() => {
                if !session.handle_inbound(&ws_writer, &relay_writer, inbound) {
                    break 'session;
                }
            }
            reply_res = reply_rx.recv(), if session.thin_supervisor_mode => {
                if let Ok(reply) = reply_res
                    && !session.handle_agent_reply(&ws_writer, &relay_writer, reply)
                {
                    break 'session;
                }
            }
            _ = tokio::task::yield_now(), if relay_decoder_has_more => {
                match drain_relay_frames(&mut session, &ws_writer, &relay_writer, &mut decoder) {
                    DrainStatus::Drained => relay_decoder_has_more = false,
                    DrainStatus::MoreBuffered => relay_decoder_has_more = true,
                    DrainStatus::Broken => break 'session,
                }
            }
            ws_msg = ws_read.next() => {
                match ws_msg {
                    Some(Ok(Message::Text(text))) => {
                        if !session.handle_browser_text(&ws_writer, &relay_writer, text.as_str()) {
                            break 'session;
                        }
                    }
                    Some(Ok(Message::Binary(pcm))) => {
                        if !onboard_mic && session.deps.media.streams().mic_enabled {
                            match relay_writer.try_send_client_pcm(pcm.to_vec()) {
                                Ok(()) => session.av_sync.on_mic_pcm_sent(),
                                Err(MediaEnqueueError::QueueFull) => {}
                                Err(MediaEnqueueError::Closed) => break 'session,
                            }
                        }
                    }
                    Some(Ok(Message::Ping(p))) => {
                        if !ws_writer.try_send_pong(p) {
                            break 'session;
                        }
                    }
                    Some(Ok(Message::Close(_))) | Some(Err(_)) | None => break 'session,
                    Some(Ok(_)) => {}
                }
            }
            vision_res = async {
                session.vision_task.as_mut().expect("checked").await
            }, if has_vision_task => {
                session.vision_task = None;
                if !session.handle_vision_fetch_result(&relay_writer, vision_res.ok().flatten()) {
                    break 'session;
                }
            }
            sync_res = async {
                session.sync_task.as_mut().expect("checked").await
            }, if has_sync_task => {
                session.sync_task = None;
                if !session.apply_refreshed_session_options(&ws_writer, &relay_writer, sync_res.ok()) {
                    break 'session;
                }
            }
            audio_res = async {
                audio_poll_task.as_mut().expect("checked").await
            }, if audio_poll_task.is_some() => {
                audio_poll_task = None;
                if session.relay_live
                    && let Some(live_gen) = session.deps.media.confirmed_audio_capture_gen()
                    && let Ok(chunks) = audio_res
                {
                    for chunk in chunks {
                        if chunk.capture_gen != live_gen
                            || chunk.sample_rate_hz != AUDIO_INPUT_SAMPLE_RATE_HZ
                            || u16::from(chunk.channels) != AUDIO_CHANNELS
                        {
                            continue;
                        }
                        match relay_writer.try_send_client_pcm(chunk.pcm) {
                            Ok(()) => session.av_sync.on_mic_pcm_sent(),
                            Err(MediaEnqueueError::QueueFull) => {}
                            Err(MediaEnqueueError::Closed) => break 'session,
                        }
                    }
                }
            }
            _ = audio_poll_tick.tick(), if onboard_mic && audio_poll_task.is_none() && session.relay_live && session.deps.media.streams().mic_enabled => {
                let media = Arc::clone(&session.deps.media);
                let sampler = Arc::clone(&session.deps.sampler);
                audio_poll_task = Some(tokio::task::spawn_blocking(move || {
                    let digest = sampler.resolved_platform_digest();
                    if digest == [0u8; 32] {
                        Vec::new()
                    } else {
                        media.poll_captured_audio(digest)
                    }
                }));
            }
            _ = sync_tick.tick() => {
                if !session.handle_sync_tick() {
                    break 'session;
                }
            }
            _ = vision_tick.tick(), if session.vision_streaming_ready() => {
                session.trigger_background_vision_fetch();
            }
        }
    }
    ws_writer.try_send_close();
}
