// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Validated MJPEG vision capture and linearized relay emission with truthful wire-level
//! write/drop reporting: never marks a frame `forwarded: true` or updates
//! `last_vision_push` until the Relay writer task confirms actual socket write completion.

use std::sync::{
    Arc, Mutex,
    atomic::{AtomicU32, Ordering},
};

use base64::Engine as _;
use onboard_hardware_sdk::clock::monotonic_ns;
use onboard_realtime_wire::{AUDIO_INPUT_CHUNK_BYTES, STREAM_MAX_FRAME_BYTES};
use serde_json::{Value, json};
use tokio::task::JoinHandle;

use crate::media::AiVisionJpegError;

use super::{
    av_sync::{AudioVisionSyncStateMachine, VisionPushPlan, is_frame_fresh},
    capabilities::ToolCall,
    config::VoiceSessionDeps,
    guard::{VoiceActionKind, VoiceAdmitDecision, VoiceSecurityGuard},
    io_writers::{MediaEnqueueError, RelayWriterHandle, VisionWriteResult},
    state::CancelSignal,
};

pub(super) const STREAM_IMAGE_EVENT_PREFIX: &str = "event_console_stream_image_";
pub(super) const SNAPSHOT_IMAGE_EVENT_PREFIX: &str = "event_console_snapshot_image_";

const SILENT_AUDIO_PRIME_PCM16: [u8; AUDIO_INPUT_CHUNK_BYTES] = [0u8; AUDIO_INPUT_CHUNK_BYTES];
static VISION_EVENT_SEQ: AtomicU32 = AtomicU32::new(0);

#[derive(Debug)]
pub(super) enum VisionEmitOutcome {
    /// Queued onto the Relay writer; completion will be delivered directly via callback.
    Queued,
    Revoked(&'static str),
    WriteFailed,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub(super) struct AuthorizedVisionFrame {
    pub payload_bytes: Vec<u8>,
    pub capture_gen: u64,
    pub captured_at_ns: u64,
    pub width: u16,
    pub height: u16,
    pub cancel_epoch: u64,
}

/// Asynchronous wire-confirmed settlement of an explicit `camera_snapshot` tool call.
pub(super) struct CameraSnapshotSettlement {
    pub call: ToolCall,
    pub speech_epoch: u64,
    pub status: &'static str,
    pub payload: Value,
    pub write_failed: bool,
}

/// Immediate or wire-deferred resolution of `camera_snapshot`.
pub(super) enum CameraSnapshotResolution {
    Immediate {
        status: &'static str,
        payload: Value,
        write_failed: bool,
    },
    Queued,
}

/// Serializes one `input_image_buffer.append` event once and checks exact wire size against
/// `STREAM_MAX_FRAME_BYTES` without fixed overhead guessing.
pub fn encode_vision_append_event(
    event_id: &str,
    image_b64: &str,
) -> std::result::Result<Vec<u8>, &'static str> {
    let ev = json!({
        "event_id": event_id,
        "type": "input_image_buffer.append",
        "image": image_b64,
    });
    let bytes = serde_json::to_vec(&ev).map_err(|_| "image_frame_encode_failed")?;
    if bytes.len() > STREAM_MAX_FRAME_BYTES {
        return Err("image_frame_too_large");
    }
    Ok(bytes)
}

#[allow(clippy::too_many_arguments)]
pub(super) fn snapshot_outcome_payload(
    frame: &AuthorizedVisionFrame,
    remaining_steps: u32,
    ok: bool,
    forwarded: bool,
    delivery_state: &'static str,
    reason: Option<&str>,
    audio_buffer_epoch: Option<u64>,
) -> serde_json::Value {
    let mut obj = serde_json::Map::new();
    obj.insert("ok".into(), json!(ok));
    obj.insert("captured".into(), json!(true));
    obj.insert("forwarded".into(), json!(forwarded));
    obj.insert("delivery_state".into(), json!(delivery_state));
    if let Some(r) = reason {
        obj.insert("reason".into(), json!(r));
    }
    if let Some(ep) = audio_buffer_epoch {
        obj.insert("server_confirmed".into(), json!(false));
        obj.insert("audio_buffer_epoch".into(), json!(ep));
    }
    obj.insert("capture_gen".into(), json!(frame.capture_gen));
    obj.insert("width".into(), json!(frame.width));
    obj.insert("height".into(), json!(frame.height));
    obj.insert("codec".into(), json!("mjpeg"));
    obj.insert("remaining_steps".into(), json!(remaining_steps));
    serde_json::Value::Object(obj)
}

/// Converts a wire-level [`VisionWriteResult`] into a truthful `camera_snapshot` settlement:
/// `forwarded: true` and `delivery_state: "written"` ONLY on [`VisionWriteResult::Written`].
pub(super) fn finalize_camera_write_result(
    result: VisionWriteResult,
    meta: &AuthorizedVisionFrame,
    remaining_steps: u32,
    audio_buffer_epoch: u64,
) -> (&'static str, Value, bool) {
    match result {
        VisionWriteResult::Written => (
            "admitted",
            snapshot_outcome_payload(
                meta,
                remaining_steps,
                true,
                true,
                "written",
                None,
                Some(audio_buffer_epoch),
            ),
            false,
        ),
        VisionWriteResult::Dropped(reason) => (
            "rejected",
            snapshot_outcome_payload(
                meta,
                remaining_steps,
                false,
                false,
                "dropped",
                Some(reason),
                None,
            ),
            false,
        ),
        VisionWriteResult::WriteFailed => (
            "rejected",
            snapshot_outcome_payload(
                meta,
                remaining_steps,
                false,
                false,
                "write_failed",
                Some("relay_write_failed"),
                None,
            ),
            true,
        ),
    }
}

/// Check 1 (capture & decode): fetches one `ai_vision`-authorized MJPEG frame off-reactor
/// via [`crate::media::MediaService::fetch_validated_ai_vision_jpeg`] and checks wire size.
pub(super) async fn fetch_validated_vision_frame(
    deps: &VoiceSessionDeps,
    prefix: &'static str,
    cancel_epoch: u64,
) -> Result<AuthorizedVisionFrame, AiVisionJpegError> {
    let media = Arc::clone(&deps.media);
    let platform_digest = deps.resolved_platform_digest();
    let max_age_ns = deps
        .config
        .vision_max_frame_age
        .as_nanos()
        .min(u64::MAX as u128) as u64;
    let frame = tokio::task::spawn_blocking(move || {
        media.fetch_validated_ai_vision_jpeg(platform_digest, max_age_ns)
    })
    .await
    .map_err(|e| AiVisionJpegError::Unavailable(e.to_string()))??;
    let image_b64 = base64::engine::general_purpose::STANDARD.encode(&frame.payload);
    let seq = VISION_EVENT_SEQ
        .fetch_add(1, Ordering::Relaxed)
        .wrapping_add(1);
    let event_id = format!("{prefix}{seq}");
    let payload_bytes = encode_vision_append_event(&event_id, &image_b64)
        .map_err(|reason| AiVisionJpegError::Unavailable(reason.into()))?;
    Ok(AuthorizedVisionFrame {
        payload_bytes,
        capture_gen: frame.capture_gen,
        captured_at_ns: frame.captured_at_ns,
        width: frame.width,
        height: frame.height,
        cancel_epoch,
    })
}

/// Check 2 (pre-queue): optionally primes silence anchor, then enqueues the frame onto
/// [`RelayWriterHandle`] linearized under `MediaService::authorize_and_commit_ai_vision`,
/// invoking `on_complete(result, post_prime_audio_buffer_epoch)` directly from the writer task.
#[allow(clippy::too_many_arguments)]
pub(super) fn emit_vision_frame_to_relay(
    deps: &VoiceSessionDeps,
    relay_writer: &RelayWriterHandle,
    av_sync: &mut AudioVisionSyncStateMachine,
    plan: VisionPushPlan,
    frame: AuthorizedVisionFrame,
    cancel: &CancelSignal,
    is_explicit_snapshot: bool,
    on_complete: impl FnOnce(VisionWriteResult, u64) + Send + 'static,
) -> VisionEmitOutcome {
    match plan {
        VisionPushPlan::Skip => return VisionEmitOutcome::Revoked("audio_vision_sync_skipped"),
        VisionPushPlan::PrimeSilenceThenSend => {
            match relay_writer
                .try_send_silence_prime(SILENT_AUDIO_PRIME_PCM16.to_vec(), is_explicit_snapshot)
            {
                Ok(()) => av_sync.on_silence_prime_sent(),
                Err(MediaEnqueueError::QueueFull) => {
                    return VisionEmitOutcome::Revoked("relay_media_queue_full");
                }
                Err(MediaEnqueueError::Closed) => return VisionEmitOutcome::WriteFailed,
            }
        }
        VisionPushPlan::SendDirectly => {}
    }

    let bytes = frame.payload_bytes;
    let audio_buffer_epoch = av_sync.audio_buffer_epoch();

    match deps
        .media
        .authorize_and_commit_ai_vision(frame.capture_gen, || {
            if cancel.is_cancelled(frame.cancel_epoch) {
                return Err("turn_interrupted");
            }
            if !is_frame_fresh(
                frame.captured_at_ns,
                monotonic_ns(),
                deps.config.vision_max_frame_age,
            ) {
                return Err("stale_camera_frame");
            }
            match relay_writer.try_send_vision_frame(
                bytes,
                frame.capture_gen,
                frame.captured_at_ns,
                frame.cancel_epoch,
                is_explicit_snapshot,
                move |res| on_complete(res, audio_buffer_epoch),
            ) {
                Ok(()) => Ok(()),
                Err(MediaEnqueueError::QueueFull) => Err("relay_media_queue_full"),
                Err(MediaEnqueueError::Closed) => Err("relay_write_failed"),
            }
        }) {
        Ok(Ok(())) => VisionEmitOutcome::Queued,
        Ok(Err("relay_write_failed")) => VisionEmitOutcome::WriteFailed,
        Ok(Err(reason)) | Err(reason) => VisionEmitOutcome::Revoked(reason),
    }
}

/// Resolves an explicit `camera_snapshot` frame into either an immediate rejection/skip or a
/// wire-deferred completion delivered directly via `on_settle`.
#[allow(clippy::too_many_arguments)]
pub(super) fn resolve_camera_snapshot_settlement(
    deps: &VoiceSessionDeps,
    relay: &RelayWriterHandle,
    av_sync: &mut AudioVisionSyncStateMachine,
    cancel: &CancelSignal,
    call: ToolCall,
    speech_epoch: u64,
    frame: AuthorizedVisionFrame,
    remaining_steps: u32,
    expected_epoch: u64,
    on_settle: impl FnOnce(CameraSnapshotSettlement) + Send + 'static,
) -> CameraSnapshotResolution {
    let meta = AuthorizedVisionFrame {
        payload_bytes: Vec::new(),
        capture_gen: frame.capture_gen,
        captured_at_ns: frame.captured_at_ns,
        width: frame.width,
        height: frame.height,
        cancel_epoch: frame.cancel_epoch,
    };
    if cancel.is_cancelled(expected_epoch) {
        return CameraSnapshotResolution::Immediate {
            status: "rejected",
            payload: snapshot_outcome_payload(
                &meta,
                remaining_steps,
                false,
                false,
                "dropped",
                Some("turn_interrupted"),
                None,
            ),
            write_failed: false,
        };
    }
    let plan = av_sync.plan_explicit_snapshot_push_at(
        deps.media.streams().mic_enabled,
        monotonic_ns(),
        deps.config.vad_commit_timeout,
    );
    if plan == VisionPushPlan::Skip {
        let ep = av_sync.audio_buffer_epoch();
        return CameraSnapshotResolution::Immediate {
            status: "admitted",
            payload: snapshot_outcome_payload(
                &meta,
                remaining_steps,
                true,
                false,
                "skipped",
                Some("audio_vision_sync_skipped"),
                Some(ep),
            ),
            write_failed: false,
        };
    }
    let meta_cb = meta.clone();
    match emit_vision_frame_to_relay(
        deps,
        relay,
        av_sync,
        plan,
        frame,
        cancel,
        true,
        move |write_res, audio_buffer_epoch| {
            let (status, payload, write_failed) = finalize_camera_write_result(
                write_res,
                &meta_cb,
                remaining_steps,
                audio_buffer_epoch,
            );
            on_settle(CameraSnapshotSettlement {
                call,
                speech_epoch,
                status,
                payload,
                write_failed,
            });
        },
    ) {
        VisionEmitOutcome::Queued => CameraSnapshotResolution::Queued,
        VisionEmitOutcome::Revoked(reason) => CameraSnapshotResolution::Immediate {
            status: "rejected",
            payload: snapshot_outcome_payload(
                &meta,
                remaining_steps,
                false,
                false,
                "dropped",
                Some(reason),
                None,
            ),
            write_failed: false,
        },
        VisionEmitOutcome::WriteFailed => CameraSnapshotResolution::Immediate {
            status: "rejected",
            payload: snapshot_outcome_payload(
                &meta,
                remaining_steps,
                false,
                false,
                "write_failed",
                Some("relay_write_failed"),
                None,
            ),
            write_failed: true,
        },
    }
}

/// Spawns a non-blocking background vision fetch if streaming is ready and audio-vision sync permits.
pub(super) fn maybe_spawn_background_vision_fetch(
    deps: &VoiceSessionDeps,
    av_sync: &mut AudioVisionSyncStateMachine,
    cancel: &CancelSignal,
    streaming_ready: bool,
    vision_task: &mut Option<JoinHandle<Option<AuthorizedVisionFrame>>>,
) {
    if vision_task.is_some() {
        return;
    }
    if av_sync.plan_background_vision_push_at(
        streaming_ready,
        deps.media.streams().mic_enabled,
        monotonic_ns(),
        deps.config.vad_commit_timeout,
    ) == VisionPushPlan::Skip
    {
        return;
    }
    let deps_c = deps.clone();
    let cancel_epoch = cancel.epoch();
    *vision_task = Some(tokio::spawn(async move {
        fetch_validated_vision_frame(&deps_c, STREAM_IMAGE_EVENT_PREFIX, cancel_epoch)
            .await
            .ok()
    }));
}

/// Enqueues a fetched background vision frame and delivers its real [`VisionWriteResult`] directly
/// via `on_result` so `last_vision_push` ONLY advances after actual socket write,
/// with ZERO per-frame `tokio::spawn`.
#[allow(clippy::too_many_arguments)]
pub(super) fn commit_background_vision_frame(
    deps: &VoiceSessionDeps,
    relay: &RelayWriterHandle,
    av_sync: &mut AudioVisionSyncStateMachine,
    cancel: &CancelSignal,
    streaming_ready: bool,
    frame_opt: Option<AuthorizedVisionFrame>,
    on_result: impl FnOnce(VisionWriteResult) + Send + 'static,
) -> bool {
    let Some(frame) = frame_opt else {
        return true;
    };
    let plan = av_sync.plan_background_vision_push_at(
        streaming_ready,
        deps.media.streams().mic_enabled,
        monotonic_ns(),
        deps.config.vad_commit_timeout,
    );
    if plan == VisionPushPlan::Skip {
        return true;
    }
    match emit_vision_frame_to_relay(
        deps,
        relay,
        av_sync,
        plan,
        frame,
        cancel,
        false,
        move |res, _| on_result(res),
    ) {
        VisionEmitOutcome::Queued | VisionEmitOutcome::Revoked(_) => true,
        VisionEmitOutcome::WriteFailed => false,
    }
}

/// Fetches a validated camera snapshot off-reactor for atomic main-loop settlement.
pub(super) async fn fetch_camera_snapshot_for_settlement(
    deps: &VoiceSessionDeps,
    guard: &Mutex<VoiceSecurityGuard>,
    response_id: &str,
    call_id: &str,
    cancel_epoch: u64,
) -> Result<(AuthorizedVisionFrame, u32), Value> {
    let remaining_steps = match guard.lock() {
        Ok(mut vg) => {
            let (decision, rem) = vg.adjudicate_and_consume_step(
                response_id,
                call_id,
                VoiceActionKind::ReadOnly,
                deps.config.max_tool_steps_per_turn,
            );
            match decision {
                VoiceAdmitDecision::Admit => rem,
                VoiceAdmitDecision::Reject { reason } => {
                    return Err(json!({
                        "ok": false,
                        "captured": false,
                        "forwarded": false,
                        "delivery_state": "rejected",
                        "reason": reason,
                    }));
                }
            }
        }
        Err(_) => {
            return Err(json!({
                "ok": false,
                "captured": false,
                "forwarded": false,
                "delivery_state": "rejected",
                "reason": "voice_guard_poisoned",
            }));
        }
    };
    if !deps.media.streams().ai_vision_allowed() {
        return Err(json!({
            "ok": false,
            "captured": false,
            "forwarded": false,
            "delivery_state": "rejected",
            "reason": "ai_vision_disabled",
            "remaining_steps": remaining_steps,
        }));
    }
    match fetch_validated_vision_frame(deps, SNAPSHOT_IMAGE_EVENT_PREFIX, cancel_epoch).await {
        Ok(frame) => Ok((frame, remaining_steps)),
        Err(err) => {
            let reason = match err {
                AiVisionJpegError::StreamDisabled { .. } => "ai_vision_disabled".to_owned(),
                AiVisionJpegError::CaptureGenMismatch { .. } => "capture_gen_mismatch".to_owned(),
                AiVisionJpegError::NonJpegCodec => "unsupported_camera_codec".to_owned(),
                AiVisionJpegError::InvalidJpegPayload => "invalid_jpeg_payload".to_owned(),
                AiVisionJpegError::InvalidTimestamp | AiVisionJpegError::StaleFrame { .. } => {
                    "stale_camera_frame".to_owned()
                }
                AiVisionJpegError::Unavailable(msg) => msg,
            };
            Err(json!({
                "ok": false,
                "captured": false,
                "forwarded": false,
                "delivery_state": "rejected",
                "reason": reason,
                "remaining_steps": remaining_steps,
            }))
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_meta() -> AuthorizedVisionFrame {
        AuthorizedVisionFrame {
            payload_bytes: b"{}".to_vec(),
            capture_gen: 7,
            captured_at_ns: monotonic_ns(),
            width: 320,
            height: 240,
            cancel_epoch: 1,
        }
    }

    #[test]
    fn arch_obc_13_finalize_camera_write_result_reports_truthful_delivery_state() {
        let meta = sample_meta();

        let (st_ok, pay_ok, fail_ok) =
            finalize_camera_write_result(VisionWriteResult::Written, &meta, 3, 2);
        assert_eq!(st_ok, "admitted");
        assert!(!fail_ok);
        assert_eq!(pay_ok["ok"], json!(true));
        assert_eq!(pay_ok["forwarded"], json!(true));
        assert_eq!(pay_ok["delivery_state"], json!("written"));
        assert_eq!(pay_ok["capture_gen"], json!(7));

        let (st_drop, pay_drop, fail_drop) = finalize_camera_write_result(
            VisionWriteResult::Dropped("turn_interrupted"),
            &meta,
            3,
            2,
        );
        assert_eq!(st_drop, "rejected");
        assert!(!fail_drop);
        assert_eq!(pay_drop["ok"], json!(false));
        assert_eq!(pay_drop["forwarded"], json!(false));
        assert_eq!(pay_drop["delivery_state"], json!("dropped"));
        assert_eq!(pay_drop["reason"], json!("turn_interrupted"));

        let (st_err, pay_err, fail_err) =
            finalize_camera_write_result(VisionWriteResult::WriteFailed, &meta, 3, 2);
        assert_eq!(st_err, "rejected");
        assert!(fail_err);
        assert_eq!(pay_err["ok"], json!(false));
        assert_eq!(pay_err["forwarded"], json!(false));
        assert_eq!(pay_err["delivery_state"], json!("write_failed"));
        assert_eq!(pay_err["reason"], json!("relay_write_failed"));
    }
}
