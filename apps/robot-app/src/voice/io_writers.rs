// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Bounded non-blocking two-tier WS & Relay writers with timeout enforcement, final pre-wire
//! vision authorization linearized under `MediaService::authorize_and_commit_ai_vision`, and
//! truthful socket-write outcome reporting (`VisionWriteResult`).

use std::{sync::Arc, time::Duration};

use futures_util::{SinkExt, stream::SplitSink};
use onboard_hardware_sdk::clock::monotonic_ns;
use onboard_realtime_wire::{FRAME_CLIENT_JSON, FRAME_CLIENT_PCM16, encode_stream_header};
use serde_json::Value;
use tokio::{io::AsyncWriteExt, net::unix::OwnedWriteHalf, sync::mpsc, task::JoinHandle};
use tokio_tungstenite::{WebSocketStream, tungstenite::Message};

use crate::{media::MediaService, motion::TelemetrySampler};

use super::{av_sync::is_frame_fresh, config::VoiceSessionDeps, state::CancelSignal};

const PRIO_CAPACITY: usize = 128;
const MEDIA_CAPACITY: usize = 64;
const ONBOARD_PLAYBACK_CAPACITY: usize = 512;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(super) enum MediaEnqueueError {
    QueueFull,
    Closed,
}

/// Truthful wire-level outcome produced by the Relay writer task after final pre-wire
/// authorization and actual socket write.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(super) enum VisionWriteResult {
    Written,
    Dropped(&'static str),
    WriteFailed,
}

#[derive(Clone)]
pub(super) struct OnboardPlaybackSink {
    pub media: Arc<MediaService>,
    pub sampler: Arc<TelemetrySampler>,
    pub sample_rate_hz: u32,
    pub channels: u8,
}

#[derive(Clone)]
pub(super) struct WsWriterHandle {
    prio_tx: mpsc::Sender<Message>,
    media_tx: mpsc::Sender<Message>,
    onboard_audio_tx: Option<mpsc::Sender<(u64, Vec<u8>)>>,
    cancel: CancelSignal,
}

impl WsWriterHandle {
    pub fn spawn<S>(
        mut ws_sink: SplitSink<WebSocketStream<S>, Message>,
        write_timeout: Duration,
        cancel: CancelSignal,
        onboard_playback: Option<OnboardPlaybackSink>,
    ) -> (Self, JoinHandle<()>)
    where
        S: tokio::io::AsyncRead + tokio::io::AsyncWrite + Unpin + Send + 'static,
    {
        let (prio_tx, mut prio_rx) = mpsc::channel::<Message>(PRIO_CAPACITY);
        let (media_tx, mut media_rx) = mpsc::channel::<Message>(MEDIA_CAPACITY);
        let sig = cancel.clone();

        let onboard_audio_tx = onboard_playback.map(|sink| {
            let (tx, mut rx) = mpsc::channel::<(u64, Vec<u8>)>(ONBOARD_PLAYBACK_CAPACITY);
            let playback_cancel = cancel.clone();
            tokio::spawn(async move {
                while let Some((epoch, pcm)) = rx.recv().await {
                    if playback_cancel.is_cancelled(epoch) || !sink.media.streams().speaker_enabled
                    {
                        continue;
                    }
                    let media = Arc::clone(&sink.media);
                    let sampler = Arc::clone(&sink.sampler);
                    let rate = sink.sample_rate_hz;
                    let ch = sink.channels;
                    let _ = tokio::task::spawn_blocking(move || {
                        let digest = sampler.resolved_platform_digest();
                        if digest != [0u8; 32] {
                            let _ = media.send_playback_audio(digest, rate, ch, &pcm);
                        }
                    })
                    .await;
                }
            });
            tx
        });

        let task = tokio::spawn(async move {
            loop {
                let msg = tokio::select! {
                    biased;
                    Some(m) = prio_rx.recv() => m,
                    Some(m) = media_rx.recv() => m,
                    else => break,
                };
                let is_close = matches!(msg, Message::Close(_));
                match tokio::time::timeout(write_timeout, ws_sink.send(msg)).await {
                    Ok(Ok(())) if is_close => break,
                    Ok(Ok(())) => {}
                    Ok(Err(_)) | Err(_) => {
                        sig.bump();
                        break;
                    }
                }
            }
        });

        (
            Self {
                prio_tx,
                media_tx,
                onboard_audio_tx,
                cancel,
            },
            task,
        )
    }

    pub fn try_send_json(&self, payload: &Value) -> bool {
        let text = serde_json::to_string(payload).unwrap_or_else(|_| "{}".into());
        if self.prio_tx.try_send(Message::Text(text.into())).is_ok() {
            true
        } else {
            self.cancel.bump();
            false
        }
    }

    pub fn try_send_pong(&self, payload: impl Into<tokio_tungstenite::tungstenite::Bytes>) -> bool {
        if self.prio_tx.try_send(Message::Pong(payload.into())).is_ok() {
            true
        } else {
            self.cancel.bump();
            false
        }
    }

    pub fn try_send_media_pcm(&self, pcm: Vec<u8>) -> bool {
        if let Some(tx) = &self.onboard_audio_tx {
            let epoch = self.cancel.epoch();
            return match tx.try_send((epoch, pcm)) {
                Ok(()) | Err(mpsc::error::TrySendError::Full(_)) => true,
                Err(mpsc::error::TrySendError::Closed(_)) => false,
            };
        }
        match self.media_tx.try_send(Message::Binary(pcm.into())) {
            Ok(()) | Err(mpsc::error::TrySendError::Full(_)) => true,
            Err(mpsc::error::TrySendError::Closed(_)) => false,
        }
    }

    pub fn try_send_close(&self) {
        let _ = self.prio_tx.try_send(Message::Close(None));
    }
}

struct VisionCompleteCallback(Option<Box<dyn FnOnce(VisionWriteResult) + Send + 'static>>);

impl VisionCompleteCallback {
    fn new(f: impl FnOnce(VisionWriteResult) + Send + 'static) -> Self {
        Self(Some(Box::new(f)))
    }

    fn complete(mut self, result: VisionWriteResult) {
        if let Some(cb) = self.0.take() {
            cb(result);
        }
    }

    fn disarm(&mut self) {
        self.0 = None;
    }
}

impl Drop for VisionCompleteCallback {
    fn drop(&mut self) {
        if let Some(cb) = self.0.take() {
            cb(VisionWriteResult::WriteFailed);
        }
    }
}

struct PendingVisionFrame {
    payload: Vec<u8>,
    capture_gen: u64,
    captured_at_ns: u64,
    cancel_epoch: u64,
    on_complete: VisionCompleteCallback,
}

enum RelayItem {
    Json(Vec<u8>),
    Pcm16(Vec<u8>),
    Vision(PendingVisionFrame),
}

#[derive(Clone)]
pub(super) struct RelayWriterHandle {
    prio_tx: mpsc::Sender<RelayItem>,
    media_tx: mpsc::Sender<RelayItem>,
    cancel: CancelSignal,
}

impl RelayWriterHandle {
    pub fn spawn(
        mut relay_write: OwnedWriteHalf,
        deps: VoiceSessionDeps,
        cancel: CancelSignal,
    ) -> (Self, JoinHandle<()>) {
        let (prio_tx, mut prio_rx) = mpsc::channel::<RelayItem>(PRIO_CAPACITY);
        let (media_tx, mut media_rx) = mpsc::channel::<RelayItem>(MEDIA_CAPACITY);
        let sig = cancel.clone();
        let timeout = deps.config.io_write_timeout;

        let task = tokio::spawn(async move {
            loop {
                let (item, is_prio) = tokio::select! {
                    biased;
                    Some(p) = prio_rx.recv() => (p, true),
                    Some(m) = media_rx.recv() => (m, false),
                    else => break,
                };
                let ok = match item {
                    RelayItem::Json(bytes) => {
                        write_frame(&mut relay_write, FRAME_CLIENT_JSON, &bytes, timeout).await
                    }
                    RelayItem::Pcm16(bytes) => {
                        write_frame(&mut relay_write, FRAME_CLIENT_PCM16, &bytes, timeout).await
                    }
                    RelayItem::Vision(v) => {
                        // Drain queued mic PCM ahead of explicit snapshots so audio priming stays ordered.
                        // Report explicit Dropped outcome for any superseded background vision frames.
                        let mut ok = true;
                        if is_prio {
                            for _ in 0..MEDIA_CAPACITY {
                                match media_rx.try_recv() {
                                    Ok(RelayItem::Pcm16(pcm)) => {
                                        ok = write_frame(
                                            &mut relay_write,
                                            FRAME_CLIENT_PCM16,
                                            &pcm,
                                            timeout,
                                        )
                                        .await;
                                        if !ok {
                                            break;
                                        }
                                    }
                                    Ok(RelayItem::Vision(superseded)) => {
                                        superseded.on_complete.complete(
                                            VisionWriteResult::Dropped(
                                                "superseded_by_priority_snapshot",
                                            ),
                                        );
                                    }
                                    Ok(RelayItem::Json(_)) => {}
                                    Err(_) => break,
                                }
                            }
                        }
                        if !ok {
                            v.on_complete.complete(VisionWriteResult::WriteFailed);
                            false
                        } else {
                            match verify_vision_pre_wire(&deps, &sig, &v) {
                                Ok(()) => {
                                    if write_frame(
                                        &mut relay_write,
                                        FRAME_CLIENT_JSON,
                                        &v.payload,
                                        timeout,
                                    )
                                    .await
                                    {
                                        v.on_complete.complete(VisionWriteResult::Written);
                                        true
                                    } else {
                                        v.on_complete.complete(VisionWriteResult::WriteFailed);
                                        false
                                    }
                                }
                                Err(reason) => {
                                    v.on_complete.complete(VisionWriteResult::Dropped(reason));
                                    true
                                }
                            }
                        }
                    }
                };
                if !ok {
                    sig.bump();
                    break;
                }
            }
        });

        (
            Self {
                prio_tx,
                media_tx,
                cancel,
            },
            task,
        )
    }

    pub fn try_send_json(&self, payload: &Value) -> bool {
        let bytes = serde_json::to_vec(payload).unwrap_or_default();
        if self.prio_tx.try_send(RelayItem::Json(bytes)).is_ok() {
            true
        } else {
            self.cancel.bump();
            false
        }
    }

    pub fn try_send_client_pcm(&self, pcm: Vec<u8>) -> Result<(), MediaEnqueueError> {
        map_try_send(self.media_tx.try_send(RelayItem::Pcm16(pcm)))
    }

    pub fn try_send_silence_prime(
        &self,
        pcm: Vec<u8>,
        is_explicit_snapshot: bool,
    ) -> Result<(), MediaEnqueueError> {
        let tx = if is_explicit_snapshot {
            &self.prio_tx
        } else {
            &self.media_tx
        };
        map_try_send(tx.try_send(RelayItem::Pcm16(pcm)))
    }

    /// Enqueues a vision frame and invokes `on_complete` strictly AFTER the Relay writer task
    /// executes final pre-wire checks and socket I/O — zero per-frame spawn.
    pub fn try_send_vision_frame(
        &self,
        payload: Vec<u8>,
        capture_gen: u64,
        captured_at_ns: u64,
        cancel_epoch: u64,
        is_explicit_snapshot: bool,
        on_complete: impl FnOnce(VisionWriteResult) + Send + 'static,
    ) -> Result<(), MediaEnqueueError> {
        let item = RelayItem::Vision(PendingVisionFrame {
            payload,
            capture_gen,
            captured_at_ns,
            cancel_epoch,
            on_complete: VisionCompleteCallback::new(on_complete),
        });
        let tx = if is_explicit_snapshot {
            &self.prio_tx
        } else {
            &self.media_tx
        };
        match tx.try_send(item) {
            Ok(()) => Ok(()),
            Err(mpsc::error::TrySendError::Full(RelayItem::Vision(mut v))) => {
                v.on_complete.disarm();
                Err(MediaEnqueueError::QueueFull)
            }
            Err(mpsc::error::TrySendError::Closed(RelayItem::Vision(mut v))) => {
                v.on_complete.disarm();
                Err(MediaEnqueueError::Closed)
            }
            Err(mpsc::error::TrySendError::Full(_)) => Err(MediaEnqueueError::QueueFull),
            Err(mpsc::error::TrySendError::Closed(_)) => Err(MediaEnqueueError::Closed),
        }
    }
}

fn map_try_send<T>(res: Result<(), mpsc::error::TrySendError<T>>) -> Result<(), MediaEnqueueError> {
    match res {
        Ok(()) => Ok(()),
        Err(mpsc::error::TrySendError::Full(_)) => Err(MediaEnqueueError::QueueFull),
        Err(mpsc::error::TrySendError::Closed(_)) => Err(MediaEnqueueError::Closed),
    }
}

/// Final pre-wire re-verification linearized under `MediaService::state` lock, preserving the
/// exact revocation reason for truthful [`VisionWriteResult::Dropped`] reporting.
fn verify_vision_pre_wire(
    deps: &VoiceSessionDeps,
    cancel: &CancelSignal,
    v: &PendingVisionFrame,
) -> Result<(), &'static str> {
    match deps
        .media
        .authorize_and_commit_ai_vision(v.capture_gen, || {
            if cancel.is_cancelled(v.cancel_epoch) {
                return Err("turn_interrupted");
            }
            if !is_frame_fresh(
                v.captured_at_ns,
                monotonic_ns(),
                deps.config.vision_max_frame_age,
            ) {
                return Err("stale_camera_frame");
            }
            Ok(())
        }) {
        Ok(Ok(())) => Ok(()),
        Ok(Err(reason)) | Err(reason) => Err(reason),
    }
}

async fn write_frame(
    relay_write: &mut OwnedWriteHalf,
    kind: u8,
    payload: &[u8],
    timeout: Duration,
) -> bool {
    let Some(hdr) = encode_stream_header(kind, payload.len()) else {
        return false;
    };
    matches!(
        tokio::time::timeout(timeout, async {
            relay_write.write_all(&hdr).await?;
            relay_write.write_all(payload).await
        })
        .await,
        Ok(Ok(()))
    )
}
