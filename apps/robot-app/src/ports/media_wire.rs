// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Wire framing, session dialing, unsolicited draining, and typed errors for `hal-media.sock`.

use std::{
    collections::VecDeque,
    fmt, io,
    path::Path,
    sync::Mutex,
    time::{Duration, Instant},
};

use anyhow::{Context, Result, anyhow, bail, ensure};
use bytes::Bytes;
use onboard_hardware_sdk::{
    clock::monotonic_ns,
    hal_media::{
        CapturePolicyAck, FlushPlaybackResp, HAL_MEDIA_PROTOCOL_VERSION, HalMediaChannel,
        HalMediaFrame, HostHealth, MAX_MEDIA_PAYLOAD_BYTES, MEDIA_CODEC_PCM_S16LE,
        MediaFrameHeader, MediaHelloReq, MediaKind, SetCapturePolicy, media_reject_reason_label,
    },
    transport::{PeerCredentialTransport, SeqPacketStream},
};

use crate::lock_unpoisoned;

pub(super) const MEDIA_READ_TIMEOUT: Duration = Duration::from_secs(1);
pub(super) const MEDIA_WRITE_TIMEOUT: Duration = Duration::from_millis(250);
pub(super) const MEDIA_DRAIN_READ_TIMEOUT: Duration = Duration::from_millis(250);
/// Maximum unsolicited frames drained per media RPC loop alongside monotonic deadlines.
pub(super) const MEDIA_DRAIN_MAX_FRAMES: usize = 64;
/// Maximum frames drained during non-blocking unsolicited drain so 30fps streams reach the live tail.
pub(super) const MEDIA_NONBLOCK_DRAIN_MAX_FRAMES: usize = 256;
pub(super) const AUDIO_CAPTURE_QUEUE_CAPACITY: usize = 32;

/// Captured onboard PCM16 audio chunk tagged with its HAL `capture_gen` and wire format.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct CapturedAudioChunk {
    pub capture_gen: u64,
    pub sample_rate_hz: u32,
    pub channels: u8,
    pub pcm: Vec<u8>,
}

pub(super) type AudioCaptureQueue = Mutex<VecDeque<CapturedAudioChunk>>;
pub(super) type LatestVideoSlot = Mutex<Option<MediaSnapshotFrame>>;

pub(super) fn push_captured_audio(
    queue: &AudioCaptureQueue,
    capture_gen: u64,
    sample_rate_hz: u32,
    channels: u8,
    pcm: Vec<u8>,
) {
    if pcm.is_empty() {
        return;
    }
    let mut q = lock_unpoisoned(queue);
    while q.len() >= AUDIO_CAPTURE_QUEUE_CAPACITY {
        q.pop_front();
    }
    q.push_back(CapturedAudioChunk {
        capture_gen,
        sample_rate_hz,
        channels,
        pcm,
    });
}

fn store_latest_video(slot: &LatestVideoSlot, frame: MediaSnapshotFrame) {
    let mut guard = lock_unpoisoned(slot);
    let replace = match guard.as_ref() {
        None => true,
        Some(prev) => {
            frame.capture_gen > prev.capture_gen
                || (frame.capture_gen == prev.capture_gen
                    && (frame.source_seq >= prev.source_seq
                        || frame.captured_at_ns >= prev.captured_at_ns))
        }
    };
    if replace {
        *guard = Some(frame);
    }
}

fn consume_unsolicited_media_frame(
    channel: &mut HalMediaChannel<SeqPacketStream>,
    hdr: &MediaFrameHeader,
    audio_rx: &AudioCaptureQueue,
    latest_video: &LatestVideoSlot,
) -> io::Result<()> {
    if hdr.payload_len == 0 {
        return Ok(());
    }
    if hdr.kind == MediaKind::CaptureAudio
        && hdr.codec == MEDIA_CODEC_PCM_S16LE
        && hdr.payload_len <= MAX_MEDIA_PAYLOAD_BYTES
    {
        let pcm = channel.recv_media_payload(MAX_MEDIA_PAYLOAD_BYTES as usize)?;
        push_captured_audio(
            audio_rx,
            hdr.capture_gen,
            hdr.sample_rate_hz,
            hdr.channels,
            pcm,
        );
        Ok(())
    } else if hdr.kind == MediaKind::VideoFrame && hdr.payload_len <= MAX_MEDIA_PAYLOAD_BYTES {
        let payload = channel.recv_media_payload(MAX_MEDIA_PAYLOAD_BYTES as usize)?;
        if !payload.is_empty() && payload.len() == hdr.payload_len as usize {
            store_latest_video(
                latest_video,
                MediaSnapshotFrame {
                    capture_gen: hdr.capture_gen,
                    source_seq: hdr.source_seq,
                    captured_at_ns: hdr.captured_at_ns,
                    codec: hdr.codec,
                    width: hdr.width,
                    height: hdr.height,
                    payload: Bytes::from(payload),
                },
            );
        }
        Ok(())
    } else {
        channel.discard_media_payload()
    }
}

/// Validated live camera frame received over `hal-media.sock`.
#[derive(Clone, Debug)]
pub struct MediaSnapshotFrame {
    pub capture_gen: u64,
    pub source_seq: u64,
    pub captured_at_ns: u64,
    pub codec: u16,
    pub width: u16,
    pub height: u16,
    pub payload: Bytes,
}

/// Typed `MediaPort` failure separating transport disconnects from policy rejection and `NoFrame`.
#[derive(Debug)]
pub enum MediaPortError {
    NotConfigured,
    UnsupportedCapability(String),
    PolicyRejected {
        capture_gen: u64,
        reason_code: u8,
        label: &'static str,
    },
    PolicySuperseded {
        expected_gen: u64,
        live_gen: u64,
        live_mask: u8,
    },
    NoFrame(String),
    InvalidFrame(String),
    Transport(anyhow::Error),
}

impl MediaPortError {
    pub fn is_transport(&self) -> bool {
        matches!(self, Self::Transport(_))
    }
}

impl fmt::Display for MediaPortError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NotConfigured => write!(f, "media socket not configured"),
            Self::UnsupportedCapability(msg) | Self::NoFrame(msg) | Self::InvalidFrame(msg) => {
                write!(f, "{msg}")
            }
            Self::PolicyRejected {
                capture_gen,
                reason_code,
                label,
            } => write!(
                f,
                "media capture policy rejected for gen={capture_gen} (code={reason_code} label={label})"
            ),
            Self::PolicySuperseded {
                expected_gen,
                live_gen,
                live_mask,
            } => write!(
                f,
                "media capture policy superseded before wire send (expected_gen={expected_gen}, live_gen={live_gen}, live_mask=0x{live_mask:x})"
            ),
            Self::Transport(err) => write!(f, "{err}"),
        }
    }
}

impl std::error::Error for MediaPortError {}

/// Connection-bound `hal_media` session identity negotiated during `MediaHello`.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct MediaSessionId {
    pub media_boot_id: u128,
    pub connection_epoch: u64,
}

/// Daemon-confirmed capture policy strictly bound to one [`MediaSessionId`].
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct ConfirmedMediaPolicy {
    pub session_id: MediaSessionId,
    pub capture_gen: u64,
    pub purpose_mask: u8,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(super) struct CachedCapabilities {
    pub(super) platform_digest: [u8; 32],
    pub(super) capabilities: u64,
}

/// Connection-bound HAL capture policy state shared by control plane, video fetch, and audio poll.
#[derive(Clone, Debug, Default, Eq, PartialEq)]
pub struct MediaSessionPolicyState {
    pub active_session: Option<MediaSessionId>,
    pub confirmed: Option<ConfirmedMediaPolicy>,
    pub last_error: Option<String>,
}

/// Unified lock-coherent metadata cache owned by `MediaPort`.
#[derive(Clone, Debug, Default)]
pub(super) struct MediaMetadataCache {
    pub(super) cached_capabilities: Option<CachedCapabilities>,
    pub(super) policy_state: MediaSessionPolicyState,
    pub(super) latest_health: Option<HostHealth>,
}

pub(super) struct ConnectedSession {
    pub(super) channel: HalMediaChannel<SeqPacketStream>,
    pub(super) session_id: MediaSessionId,
    pub(super) capabilities: u64,
    pub(super) platform_digest: [u8; 32],
}

struct ReadTimeoutGuard<'a> {
    channel: &'a mut HalMediaChannel<SeqPacketStream>,
    restore: Duration,
}

impl Drop for ReadTimeoutGuard<'_> {
    fn drop(&mut self) {
        let _ = self
            .channel
            .transport()
            .set_read_timeout(Some(self.restore));
    }
}

pub(super) fn dial_media_session(
    path: &Path,
    expected_uid: Option<u32>,
    client_boot_id: u128,
    platform_digest: [u8; 32],
) -> Result<ConnectedSession> {
    let stream =
        SeqPacketStream::connect(path).with_context(|| format!("connect {}", path.display()))?;
    if let Some(uid) = expected_uid {
        stream
            .verify_peer_uid(uid)
            .with_context(|| format!("media daemon peer UID mismatch on {}", path.display()))?;
    }
    stream.set_read_timeout(Some(MEDIA_READ_TIMEOUT))?;
    stream.set_write_timeout(Some(MEDIA_WRITE_TIMEOUT))?;
    let mut channel = HalMediaChannel::new(stream);
    let req = MediaHelloReq {
        protocol_version: HAL_MEDIA_PROTOCOL_VERSION,
        client_boot_id: client_boot_id.max(1),
        requested_capabilities: 0,
        platform_digest,
    };
    channel.send_frame(&HalMediaFrame::HelloReq(req))?;
    match channel.recv_frame()? {
        HalMediaFrame::HelloResp(resp) => {
            let binding = match resp.verify_against(&req) {
                Ok(binding) => binding,
                Err(reason) => {
                    let code = resp.outcome.reject_reason().map_or(0, |c| c.get());
                    let label = media_reject_reason_label(code);
                    bail!("hal-media Hello rejected ({reason}; code={code} label={label})");
                }
            };
            Ok(ConnectedSession {
                channel,
                session_id: MediaSessionId {
                    media_boot_id: binding.media_boot_id,
                    connection_epoch: binding.connection_epoch,
                },
                capabilities: binding.capabilities,
                platform_digest,
            })
        }
        _ => bail!("unexpected frame during hal-media handshake"),
    }
}

pub(super) fn drain_pending_unsolicited(
    channel: &mut HalMediaChannel<SeqPacketStream>,
    metadata: &Mutex<MediaMetadataCache>,
    audio_rx: &AudioCaptureQueue,
    latest_video: &LatestVideoSlot,
) -> Result<()> {
    if channel.is_poisoned() {
        bail!("media channel poisoned");
    }
    if channel.transport().set_nonblocking(true).is_err() {
        return Ok(());
    }
    let mut drain_err = None;
    let deadline = Instant::now() + MEDIA_DRAIN_READ_TIMEOUT;
    for _ in 0..MEDIA_NONBLOCK_DRAIN_MAX_FRAMES {
        if Instant::now() >= deadline {
            break;
        }
        match channel.recv_frame() {
            Ok(HalMediaFrame::HostHealth(health)) => {
                lock_unpoisoned(metadata).latest_health = Some(health);
            }
            Ok(HalMediaFrame::MediaFrameHeader(hdr)) if hdr.payload_len > 0 => {
                let _ = channel.transport().set_nonblocking(false);
                if let Err(e) =
                    consume_unsolicited_media_frame(channel, &hdr, audio_rx, latest_video)
                {
                    drain_err =
                        Some(anyhow::Error::new(e).context("consume unsolicited media payload"));
                    break;
                }
                if channel.transport().set_nonblocking(true).is_err() {
                    break;
                }
            }
            Ok(_) => {}
            Err(e)
                if matches!(
                    e.kind(),
                    io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut
                ) =>
            {
                break;
            }
            Err(e) => {
                drain_err =
                    Some(anyhow::Error::new(e).context("drain unsolicited hal-media frame"));
                break;
            }
        }
    }
    let _ = channel.transport().set_nonblocking(false);
    if let Some(err) = drain_err {
        return Err(err);
    }
    ensure!(
        !channel.is_poisoned(),
        "media channel poisoned during unsolicited drain"
    );
    Ok(())
}

enum ReadStep<T> {
    Done(T),
    Continue,
}

/// Shared bounded response reader that drains unsolicited `HostHealth`, `CaptureAudio`, and
/// streaming `VideoFrame` payloads (saving latest video + audio chunks without discarding them)
/// under ONE `ReadTimeoutGuard` + deadline loop.
#[allow(clippy::too_many_arguments)]
fn read_response_draining_unsolicited<T, E>(
    channel: &mut HalMediaChannel<SeqPacketStream>,
    metadata: &Mutex<MediaMetadataCache>,
    audio_rx: &AudioCaptureQueue,
    latest_video: &LatestVideoSlot,
    map_io_err: impl Fn(io::Error) -> E,
    on_would_block: impl FnOnce(io::Error) -> E,
    on_deadline_expired: impl FnOnce() -> E,
    mut on_frame: impl FnMut(HalMediaFrame) -> std::result::Result<ReadStep<T>, E>,
) -> std::result::Result<T, E> {
    let deadline = Instant::now() + MEDIA_READ_TIMEOUT;
    let guard = ReadTimeoutGuard {
        channel,
        restore: MEDIA_READ_TIMEOUT,
    };
    for _ in 0..MEDIA_DRAIN_MAX_FRAMES {
        let Some(remaining) = deadline.checked_duration_since(Instant::now()) else {
            break;
        };
        if remaining.is_zero() {
            break;
        }
        let _ = guard.channel.transport().set_read_timeout(Some(remaining));
        let frame = match guard.channel.recv_frame() {
            Ok(f) => f,
            Err(e)
                if matches!(
                    e.kind(),
                    io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut
                ) =>
            {
                return Err(on_would_block(e));
            }
            Err(e) => return Err(map_io_err(e)),
        };
        match frame {
            HalMediaFrame::HostHealth(health) => {
                lock_unpoisoned(metadata).latest_health = Some(health);
            }
            HalMediaFrame::MediaFrameHeader(hdr) => {
                if hdr.payload_len > 0 {
                    consume_unsolicited_media_frame(guard.channel, &hdr, audio_rx, latest_video)
                        .map_err(&map_io_err)?;
                }
            }
            other => match on_frame(other)? {
                ReadStep::Done(val) => return Ok(val),
                ReadStep::Continue => {}
            },
        }
    }
    Err(on_deadline_expired())
}

pub(super) fn send_policy_and_await_ack(
    channel: &mut HalMediaChannel<SeqPacketStream>,
    capture_gen: u64,
    purpose_mask: u8,
    metadata: &Mutex<MediaMetadataCache>,
    audio_rx: &AudioCaptureQueue,
    latest_video: &LatestVideoSlot,
) -> std::result::Result<CapturePolicyAck, MediaPortError> {
    drain_pending_unsolicited(channel, metadata, audio_rx, latest_video)
        .map_err(MediaPortError::Transport)?;
    channel
        .send_frame(&HalMediaFrame::SetCapturePolicy(SetCapturePolicy {
            capture_gen,
            purpose_mask,
        }))
        .map_err(|e| MediaPortError::Transport(e.into()))?;
    read_response_draining_unsolicited(
        channel,
        metadata,
        audio_rx,
        latest_video,
        |e| MediaPortError::Transport(e.into()),
        |e| MediaPortError::Transport(e.into()),
        || {
            MediaPortError::Transport(anyhow!(
                "timed out awaiting CapturePolicyAck for capture_gen={capture_gen}"
            ))
        },
        |frame| match frame {
            HalMediaFrame::CapturePolicyAck(ack) if ack.capture_gen == capture_gen => {
                Ok(ReadStep::Done(ack))
            }
            HalMediaFrame::CapturePolicyAck(_) => Ok(ReadStep::Continue),
            _ => Err(MediaPortError::Transport(anyhow!(
                "unexpected frame awaiting capture policy acknowledgement"
            ))),
        },
    )
}

pub(super) struct PlaybackAudioFrame<'a> {
    pub capture_gen: u64,
    pub source_seq: u64,
    pub sample_rate_hz: u32,
    pub channels: u8,
    pub pcm: &'a [u8],
}

pub(super) fn send_playback_audio_frame(
    channel: &mut HalMediaChannel<SeqPacketStream>,
    frame: &PlaybackAudioFrame<'_>,
    metadata: &Mutex<MediaMetadataCache>,
    audio_rx: &AudioCaptureQueue,
    latest_video: &LatestVideoSlot,
) -> std::result::Result<(), MediaPortError> {
    let frame_bytes = usize::from(frame.channels).saturating_mul(2);
    if frame.pcm.is_empty() || frame_bytes == 0 {
        return Ok(());
    }
    let aligned_len = frame.pcm.len() - (frame.pcm.len() % frame_bytes);
    if aligned_len == 0 {
        return Ok(());
    }
    drain_pending_unsolicited(channel, metadata, audio_rx, latest_video)
        .map_err(MediaPortError::Transport)?;
    let max_chunk = (MAX_MEDIA_PAYLOAD_BYTES as usize / frame_bytes) * frame_bytes;
    let mut seq = frame.source_seq;
    for chunk in frame.pcm[..aligned_len].chunks(max_chunk.max(frame_bytes)) {
        let hdr = MediaFrameHeader::playback_audio(
            frame.capture_gen,
            seq,
            monotonic_ns(),
            MEDIA_CODEC_PCM_S16LE,
            frame.sample_rate_hz,
            frame.channels,
            chunk.len() as u32,
        )
        .map_err(|e| MediaPortError::InvalidFrame(e.into()))?;
        channel
            .send_media_frame(&hdr, chunk)
            .map_err(|e| MediaPortError::Transport(e.into()))?;
        seq = seq.saturating_add(1);
    }
    Ok(())
}

pub(super) fn read_flush_reply(
    channel: &mut HalMediaChannel<SeqPacketStream>,
    expected_flush_gen: u64,
    metadata: &Mutex<MediaMetadataCache>,
    audio_rx: &AudioCaptureQueue,
    latest_video: &LatestVideoSlot,
) -> Result<FlushPlaybackResp> {
    read_response_draining_unsolicited(
        channel,
        metadata,
        audio_rx,
        latest_video,
        anyhow::Error::new,
        anyhow::Error::new,
        || anyhow!("timed out awaiting FlushPlaybackResp"),
        |frame| match frame {
            HalMediaFrame::FlushPlaybackResp(resp) => {
                ensure!(
                    resp.flushed_gen == expected_flush_gen,
                    "FlushPlaybackResp flushed_gen {} != expected {expected_flush_gen}",
                    resp.flushed_gen
                );
                Ok(ReadStep::Done(resp))
            }
            _ => bail!("unexpected frame during playback flush"),
        },
    )
}
