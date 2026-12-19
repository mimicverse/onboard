// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Single long-lived `hal-media.sock` session with live-policy privacy guarantees, streaming
//! unsolicited `VideoFrame` consumption (zero camera HOL blocking of audio/flush), reconnect
//! generation-advance hook, and lock-free/non-blocking cached capability & `HostHealth`
//! getters.

use std::{
    collections::VecDeque,
    path::PathBuf,
    sync::{
        Arc, Mutex, OnceLock,
        atomic::{AtomicU64, Ordering},
    },
    thread,
    time::{Duration, Instant},
};

use onboard_hardware_sdk::{
    clock::monotonic_ns,
    hal_media::{
        CapturePolicyAck, CapturePolicyOutcome, FlushPlaybackReq, HalMediaFrame, HostHealth,
        MEDIA_CAP_AEC_FLUSH, MEDIA_CAP_AUDIO_CAPTURE, MEDIA_CAP_AUDIO_PLAYBACK,
        MEDIA_CAP_VIDEO_MJPG, PURPOSE_MONITOR_AUDIO, VIDEO_CAP_MASK, VIDEO_PURPOSE_MASK,
        capture_policy_reject_reason_label,
    },
};

use crate::lock_unpoisoned;

use super::media_wire::{
    AudioCaptureQueue, CachedCapabilities, ConnectedSession, LatestVideoSlot,
    MEDIA_DRAIN_READ_TIMEOUT, MediaMetadataCache, PlaybackAudioFrame, dial_media_session,
    drain_pending_unsolicited, read_flush_reply, send_playback_audio_frame,
    send_policy_and_await_ack,
};
pub use super::media_wire::{
    CapturedAudioChunk, ConfirmedMediaPolicy, MediaPortError, MediaSessionId,
    MediaSessionPolicyState, MediaSnapshotFrame,
};

static NEXT_MEDIA_CLIENT_SEQ: AtomicU64 = AtomicU64::new(1);
/// Short sleep outside `self.session` mutex while awaiting the first streaming frame so
/// `FlushPlayback`, `PlaybackAudio`, and mic capture never HOL-block behind camera waits.
const VIDEO_WAIT_SLICE: Duration = Duration::from_millis(5);

type ReconnectHook = Arc<dyn Fn(MediaSessionId) + Send + Sync>;

/// Honest three-stage audio playback flush outcome.
#[derive(Clone, Debug)]
pub struct FlushPlaybackOutcome {
    pub ok: bool,
    pub flushed_gen: u64,
    pub request_accepted: bool,
    pub hardware_stopped: bool,
    pub aec_reference_cleared: bool,
    pub error: Option<String>,
}

impl FlushPlaybackOutcome {
    pub fn failed(error: impl Into<String>) -> Self {
        Self {
            ok: false,
            flushed_gen: 0,
            request_accepted: false,
            hardware_stopped: false,
            aec_reference_cleared: false,
            error: Some(error.into()),
        }
    }
}

/// Persistent negotiated `hal-media.sock` client port.
pub struct MediaPort {
    socket_path: Option<PathBuf>,
    expected_uid: Option<u32>,
    client_boot_id: u128,
    session: Mutex<Option<ConnectedSession>>,
    metadata: Mutex<MediaMetadataCache>,
    audio_capture_queue: AudioCaptureQueue,
    latest_video: LatestVideoSlot,
    playback_seq: AtomicU64,
    on_session_connected: OnceLock<ReconnectHook>,
}

impl MediaPort {
    pub fn new(socket_path: Option<PathBuf>, expected_uid: Option<u32>) -> Self {
        let seq = NEXT_MEDIA_CLIENT_SEQ.fetch_add(1, Ordering::Relaxed);
        let hi = u128::from((u64::from(std::process::id()) << 32) ^ seq) << 64;
        let lo = u128::from(monotonic_ns()).max(1);
        Self {
            socket_path,
            expected_uid,
            client_boot_id: (hi | lo).max(1),
            session: Mutex::new(None),
            metadata: Mutex::new(MediaMetadataCache::default()),
            audio_capture_queue: Mutex::new(VecDeque::new()),
            latest_video: Mutex::new(None),
            playback_seq: AtomicU64::new(0),
            on_session_connected: OnceLock::new(),
        }
    }

    /// Registers a single callback invoked whenever `MediaPort` establishes a new `hal-media.sock`
    /// session (used by `MediaService` to advance `camera_gen` on reconnect before re-sending
    /// `SetCapturePolicy`, preventing `REJECT_STALE_GENERATION` on real-hardware HAL media daemons).
    pub fn set_reconnect_hook(&self, hook: ReconnectHook) {
        let _ = self.on_session_connected.set(hook);
    }

    pub fn policy_state(&self) -> MediaSessionPolicyState {
        lock_unpoisoned(&self.metadata).policy_state.clone()
    }

    fn has_confirmed_policy(
        &self,
        session_id: MediaSessionId,
        capture_gen: u64,
        purpose_mask: u8,
    ) -> bool {
        lock_unpoisoned(&self.metadata)
            .policy_state
            .confirmed
            .is_some_and(|c| {
                c.session_id == session_id
                    && c.capture_gen == capture_gen
                    && c.purpose_mask == purpose_mask
            })
    }

    fn commit_policy_ack(
        &self,
        session_id: MediaSessionId,
        requested_gen: u64,
        requested_mask: u8,
        ack: &CapturePolicyAck,
    ) {
        let retain = {
            let mut meta = lock_unpoisoned(&self.metadata);
            let ps = &mut meta.policy_state;
            ps.active_session = Some(session_id);
            match ack.outcome {
                CapturePolicyOutcome::Applied => {
                    ps.confirmed = Some(ConfirmedMediaPolicy {
                        session_id,
                        capture_gen: ack.capture_gen,
                        purpose_mask: ack.purpose_mask,
                    });
                    if ack.capture_gen == requested_gen && ack.purpose_mask == requested_mask {
                        ps.last_error = None;
                    } else {
                        ps.last_error = Some(format!(
                            "capture policy mismatch (effective_gen={} effective_mask=0x{:x})",
                            ack.capture_gen, ack.purpose_mask
                        ));
                    }
                    Some((
                        (ack.purpose_mask & PURPOSE_MONITOR_AUDIO) != 0,
                        (ack.purpose_mask & VIDEO_PURPOSE_MASK) != 0,
                        ack.capture_gen,
                    ))
                }
                CapturePolicyOutcome::Rejected(code) => {
                    let label = capture_policy_reject_reason_label(code.get());
                    ps.last_error = Some(format!("capture policy rejected ({label})"));
                    if ps.confirmed.is_some_and(|c| {
                        c.session_id != session_id || c.purpose_mask != ack.purpose_mask
                    }) {
                        ps.confirmed = None;
                    }
                    None
                }
            }
        };
        if let Some((keep_audio, keep_video, capture_gen)) = retain {
            if keep_audio {
                self.retain_captured_audio_for_gen(capture_gen);
            } else {
                self.clear_captured_audio();
            }
            if keep_video {
                self.retain_cached_video_for_gen(capture_gen);
            } else {
                self.clear_cached_video();
            }
        }
    }

    fn record_policy_error(&self, err: &MediaPortError) {
        if !matches!(err, MediaPortError::PolicySuperseded { .. }) {
            lock_unpoisoned(&self.metadata).policy_state.last_error = Some(err.to_string());
        }
    }

    pub fn is_configured(&self) -> bool {
        self.socket_path.is_some()
    }

    pub fn latest_health_cached(&self) -> Option<HostHealth> {
        self.metadata.try_lock().ok().and_then(|g| g.latest_health)
    }

    pub fn cached_capabilities_nonblocking(&self, platform_digest: [u8; 32]) -> Option<u64> {
        self.metadata
            .try_lock()
            .ok()
            .and_then(|g| g.cached_capabilities)
            .filter(|c| c.platform_digest == platform_digest)
            .map(|c| c.capabilities)
    }

    pub fn latest_health(&self) -> Option<HostHealth> {
        if let Ok(mut guard) = self.session.try_lock() {
            let poisoned = guard.as_mut().is_some_and(|conn| {
                drain_pending_unsolicited(
                    &mut conn.channel,
                    &self.metadata,
                    &self.audio_capture_queue,
                    &self.latest_video,
                )
                .is_err()
                    || conn.channel.is_poisoned()
            });
            if poisoned {
                self.invalidate_session(&mut guard);
            }
        }
        lock_unpoisoned(&self.metadata).latest_health
    }

    pub fn refresh_capabilities_and_health(&self, platform_digest: [u8; 32]) -> u64 {
        let caps = self.negotiated_capabilities(platform_digest);
        let _ = self.latest_health();
        caps
    }

    pub fn negotiated_capabilities(&self, platform_digest: [u8; 32]) -> u64 {
        if let Some(cached) = lock_unpoisoned(&self.metadata).cached_capabilities
            && cached.platform_digest == platform_digest
        {
            return cached.capabilities;
        }
        let mut guard = lock_unpoisoned(&self.session);
        match self.ensure_connected(&mut guard, platform_digest) {
            Ok(conn) => conn.capabilities,
            Err(_) => 0,
        }
    }

    pub fn supports_mjpeg(&self, platform_digest: [u8; 32]) -> bool {
        (self.negotiated_capabilities(platform_digest) & MEDIA_CAP_VIDEO_MJPG) != 0
    }

    pub fn supports_aec_flush(&self, platform_digest: [u8; 32]) -> bool {
        (self.negotiated_capabilities(platform_digest) & MEDIA_CAP_AEC_FLUSH) != 0
    }

    pub fn supports_audio_capture(&self, platform_digest: [u8; 32]) -> bool {
        (self.negotiated_capabilities(platform_digest) & MEDIA_CAP_AUDIO_CAPTURE) != 0
    }

    pub fn supports_audio_playback(&self, platform_digest: [u8; 32]) -> bool {
        (self.negotiated_capabilities(platform_digest) & MEDIA_CAP_AUDIO_PLAYBACK) != 0
    }

    pub fn clear_captured_audio(&self) {
        lock_unpoisoned(&self.audio_capture_queue).clear();
    }

    pub fn retain_captured_audio_for_gen(&self, live_capture_gen: u64) {
        lock_unpoisoned(&self.audio_capture_queue)
            .retain(|chunk| chunk.capture_gen == live_capture_gen);
    }

    pub fn clear_cached_video(&self) {
        *lock_unpoisoned(&self.latest_video) = None;
    }

    fn retain_cached_video_for_gen(&self, live_capture_gen: u64) {
        let mut guard = lock_unpoisoned(&self.latest_video);
        if guard
            .as_ref()
            .is_some_and(|f| f.capture_gen != live_capture_gen)
        {
            *guard = None;
        }
    }

    fn cached_video_for_gen(&self, capture_gen: u64) -> Option<MediaSnapshotFrame> {
        lock_unpoisoned(&self.latest_video)
            .as_ref()
            .filter(|f| capture_gen == 0 || f.capture_gen == capture_gen)
            .cloned()
    }

    /// Drains pending unsolicited `CaptureAudio` frames from `hal-media.sock` and returns
    /// all queued `capture_gen`-tagged PCM16 chunks in arrival order. If the session reconnected
    /// or has not confirmed the requested live policy on this `(media_boot_id, connection_epoch)`,
    /// re-applies `SetCapturePolicy` and awaits `CapturePolicyAck` before draining.
    pub fn poll_captured_audio_live<F>(
        &self,
        platform_digest: [u8; 32],
        live_policy: F,
    ) -> Vec<CapturedAudioChunk>
    where
        F: Fn() -> (u64, u8),
    {
        if self.socket_path.is_none() || platform_digest == [0u8; 32] {
            self.clear_captured_audio();
            return Vec::new();
        }
        let (req_gen, req_mask) = live_policy();
        if (req_mask & PURPOSE_MONITOR_AUDIO) == 0 {
            self.clear_captured_audio();
            return Vec::new();
        }
        let res = self.with_session_retry(
            platform_digest,
            || {
                let (live_gen, live_mask) = live_policy();
                if (live_mask & PURPOSE_MONITOR_AUDIO) == 0 {
                    return Err(MediaPortError::PolicySuperseded {
                        expected_gen: req_gen,
                        live_gen,
                        live_mask,
                    });
                }
                Ok((live_gen, live_mask))
            },
            |conn, gen_id, mask| {
                if (conn.capabilities & MEDIA_CAP_AUDIO_CAPTURE) == 0 {
                    return Err(MediaPortError::UnsupportedCapability(
                        "media daemon does not support onboard audio capture".into(),
                    ));
                }
                if !self.has_confirmed_policy(conn.session_id, gen_id, mask) {
                    let ack = send_policy_and_await_ack(
                        &mut conn.channel,
                        gen_id,
                        mask,
                        &self.metadata,
                        &self.audio_capture_queue,
                        &self.latest_video,
                    )?;
                    self.commit_policy_ack(conn.session_id, gen_id, mask, &ack);
                    if !self.has_confirmed_policy(conn.session_id, gen_id, mask) {
                        return Ok(Vec::new());
                    }
                }
                drain_pending_unsolicited(
                    &mut conn.channel,
                    &self.metadata,
                    &self.audio_capture_queue,
                    &self.latest_video,
                )
                .map_err(MediaPortError::Transport)?;
                let (post_gen, post_mask) = live_policy();
                if post_gen != gen_id || (post_mask & PURPOSE_MONITOR_AUDIO) == 0 {
                    self.clear_captured_audio();
                    return Ok(Vec::new());
                }
                Ok(lock_unpoisoned(&self.audio_capture_queue)
                    .drain(..)
                    .filter(|c| c.capture_gen == gen_id)
                    .collect())
            },
        );
        match res {
            Ok(chunks) => chunks,
            Err(err) => {
                if !matches!(
                    err,
                    MediaPortError::PolicySuperseded { .. }
                        | MediaPortError::UnsupportedCapability(_)
                ) {
                    self.record_policy_error(&err);
                }
                self.clear_captured_audio();
                Vec::new()
            }
        }
    }

    /// Transmits PCM16 playback audio frames to the onboard media daemon speaker path.
    pub fn send_playback_audio(
        &self,
        platform_digest: [u8; 32],
        capture_gen: u64,
        sample_rate_hz: u32,
        channels: u8,
        pcm: &[u8],
    ) -> Result<(), MediaPortError> {
        self.with_session_retry(
            platform_digest,
            || Ok((capture_gen, 0)),
            |conn, gen_id, _| {
                if (conn.capabilities & MEDIA_CAP_AUDIO_PLAYBACK) == 0 {
                    return Err(MediaPortError::UnsupportedCapability(
                        "media daemon does not support onboard audio playback".into(),
                    ));
                }
                let seq = self.playback_seq.fetch_add(1, Ordering::Relaxed) + 1;
                send_playback_audio_frame(
                    &mut conn.channel,
                    &PlaybackAudioFrame {
                        capture_gen: gen_id,
                        source_seq: seq,
                        sample_rate_hz,
                        channels,
                        pcm,
                    },
                    &self.metadata,
                    &self.audio_capture_queue,
                    &self.latest_video,
                )
            },
        )
    }

    /// Runs `op` on the persistent session with one transparent reconnect retry ONLY on
    /// transport error or channel poison — never on `PolicyRejected`, `PolicySuperseded`,
    /// `NoFrame`, or `InvalidFrame`. Re-runs `pre_check` AFTER `ensure_connected` on both
    /// initial and retry attempts so reconnect-induced `capture_gen` advances are picked up.
    fn with_session_retry<T, P, F>(
        &self,
        platform_digest: [u8; 32],
        mut pre_check: P,
        mut op: F,
    ) -> Result<T, MediaPortError>
    where
        P: FnMut() -> Result<(u64, u8), MediaPortError>,
        F: FnMut(&mut ConnectedSession, u64, u8) -> Result<T, MediaPortError>,
    {
        let _ = pre_check()?;
        let mut guard = lock_unpoisoned(&self.session);
        let (first, poisoned) = {
            let conn = self.ensure_connected(&mut guard, platform_digest)?;
            let (gen_id, mask) = pre_check()?;
            let res = op(conn, gen_id, mask);
            (res, conn.channel.is_poisoned())
        };
        match first {
            Ok(val) => {
                if poisoned {
                    self.invalidate_session(&mut guard);
                }
                Ok(val)
            }
            Err(first_err) if !first_err.is_transport() && !poisoned => Err(first_err),
            Err(first_err) => {
                self.invalidate_session(&mut guard);
                let _ = pre_check()?;
                let (second, poisoned2) = {
                    let conn = self
                        .ensure_connected(&mut guard, platform_digest)
                        .map_err(|_| first_err)?;
                    let (gen_id, mask) = pre_check()?;
                    let res = op(conn, gen_id, mask);
                    (res, conn.channel.is_poisoned())
                };
                if poisoned2 || second.as_ref().is_err_and(MediaPortError::is_transport) {
                    self.invalidate_session(&mut guard);
                }
                second
            }
        }
    }

    /// Pushes `SetCapturePolicy` validating `pre_check()` right before every wire write
    /// (including after reconnect hooks), committing the ACK to connection-bound policy state.
    pub(crate) fn push_capture_policy_checked<P>(
        &self,
        platform_digest: [u8; 32],
        pre_check: P,
    ) -> Result<CapturePolicyAck, MediaPortError>
    where
        P: FnMut() -> Result<(u64, u8), MediaPortError>,
    {
        let res = self.with_session_retry(platform_digest, pre_check, |conn, gen_id, mask| {
            let ack = send_policy_and_await_ack(
                &mut conn.channel,
                gen_id,
                mask,
                &self.metadata,
                &self.audio_capture_queue,
                &self.latest_video,
            )?;
            self.commit_policy_ack(conn.session_id, gen_id, mask, &ack);
            Ok(ack)
        });
        if let Err(ref err) = res {
            self.record_policy_error(err);
        }
        res
    }

    /// Pushes `SetCapturePolicy` verifying `live_policy()` still matches `(expected_gen, expected_mask)`
    /// right before every wire write (including reconnect retries), committing the ACK to the single
    /// connection-bound policy state.
    pub fn push_capture_policy_live<F>(
        &self,
        platform_digest: [u8; 32],
        expected_gen: u64,
        expected_mask: u8,
        live_policy: F,
    ) -> Result<CapturePolicyAck, MediaPortError>
    where
        F: Fn() -> (u64, u8),
    {
        self.push_capture_policy_checked(platform_digest, || {
            let (live_gen, live_mask) = live_policy();
            if live_gen != expected_gen || live_mask != expected_mask {
                return Err(MediaPortError::PolicySuperseded {
                    expected_gen,
                    live_gen,
                    live_mask,
                });
            }
            Ok((live_gen, live_mask))
        })
    }

    /// Consumes the latest validated streaming `VideoFrame` for the confirmed policy without
    /// re-sending `SetCapturePolicy` per frame or HOL-blocking `FlushPlayback`/`PlaybackAudio`
    /// across frame waits. Sends `SetCapturePolicy` strictly when policy is not yet confirmed
    /// on the current session (e.g. initial enable or after reconnect).
    pub(crate) fn fetch_video_frame_checked<P>(
        &self,
        platform_digest: [u8; 32],
        mut pre_check: P,
    ) -> Result<MediaSnapshotFrame, MediaPortError>
    where
        P: FnMut() -> Result<(u64, u8), MediaPortError>,
    {
        let deadline = Instant::now() + MEDIA_DRAIN_READ_TIMEOUT;
        let mut first_pass = true;
        loop {
            let poll_res: Result<(Option<MediaSnapshotFrame>, u64), MediaPortError> = self
                .with_session_retry(platform_digest, &mut pre_check, |conn, gen_id, mask| {
                    if (conn.capabilities & VIDEO_CAP_MASK) == 0 {
                        return Err(MediaPortError::UnsupportedCapability(
                            "media daemon advertises no supported video capture capability".into(),
                        ));
                    }
                    if !self.has_confirmed_policy(conn.session_id, gen_id, mask) {
                        let ack = send_policy_and_await_ack(
                            &mut conn.channel,
                            gen_id,
                            mask,
                            &self.metadata,
                            &self.audio_capture_queue,
                            &self.latest_video,
                        )?;
                        self.commit_policy_ack(conn.session_id, gen_id, mask, &ack);
                        if let CapturePolicyOutcome::Rejected(code) = ack.outcome
                            && ack.capture_gen == gen_id
                        {
                            return Err(MediaPortError::PolicyRejected {
                                capture_gen: gen_id,
                                reason_code: code.get(),
                                label: capture_policy_reject_reason_label(code.get()),
                            });
                        }
                    }
                    drain_pending_unsolicited(
                        &mut conn.channel,
                        &self.metadata,
                        &self.audio_capture_queue,
                        &self.latest_video,
                    )
                    .map_err(MediaPortError::Transport)?;
                    Ok((self.cached_video_for_gen(gen_id), gen_id))
                });
            match poll_res {
                Ok((Some(frame), _)) => return Ok(frame),
                Ok((None, _)) => {
                    let now = Instant::now();
                    if now >= deadline {
                        return Err(MediaPortError::NoFrame(
                            "media daemon returned no camera frame (capture disabled or pending)"
                                .into(),
                        ));
                    }
                    let sleep_for = deadline
                        .saturating_duration_since(now)
                        .min(VIDEO_WAIT_SLICE);
                    if !first_pass {
                        thread::sleep(sleep_for);
                    } else {
                        first_pass = false;
                        thread::sleep(sleep_for);
                    }
                }
                Err(err) => {
                    if matches!(err, MediaPortError::Transport(_)) {
                        self.record_policy_error(&err);
                    }
                    return Err(err);
                }
            }
        }
    }

    /// Fetches one validated video frame verifying `live_policy()` before every wire send and
    /// committing any received `CapturePolicyAck` into the single connection-bound policy state.
    pub fn fetch_video_frame_live<F>(
        &self,
        platform_digest: [u8; 32],
        expected_gen: u64,
        required_purpose: u8,
        live_policy: F,
    ) -> Result<MediaSnapshotFrame, MediaPortError>
    where
        F: Fn() -> (u64, u8),
    {
        self.fetch_video_frame_checked(platform_digest, || {
            let (live_gen, live_mask) = live_policy();
            if live_gen != expected_gen
                || (required_purpose != 0 && (live_mask & required_purpose) == 0)
            {
                return Err(MediaPortError::PolicySuperseded {
                    expected_gen,
                    live_gen,
                    live_mask,
                });
            }
            Ok((live_gen, live_mask))
        })
    }

    /// Sends `FlushPlaybackReq` over the persistent session and verifies `flushed_gen`.
    pub fn flush_playback(
        &self,
        platform_digest: [u8; 32],
        flush_gen: u64,
    ) -> FlushPlaybackOutcome {
        if self.socket_path.is_none() {
            return FlushPlaybackOutcome::failed("media daemon socket not configured");
        }
        let mut guard = lock_unpoisoned(&self.session);
        let conn = match self.ensure_connected(&mut guard, platform_digest) {
            Ok(c) => c,
            Err(e) => return FlushPlaybackOutcome::failed(e.to_string()),
        };
        if (conn.capabilities & MEDIA_CAP_AEC_FLUSH) == 0 {
            return FlushPlaybackOutcome::failed(
                "media daemon does not support AEC playback flush",
            );
        }
        if let Err(e) = drain_pending_unsolicited(
            &mut conn.channel,
            &self.metadata,
            &self.audio_capture_queue,
            &self.latest_video,
        ) {
            self.invalidate_session(&mut guard);
            return FlushPlaybackOutcome::failed(format!(
                "media channel desynced before flush: {e}"
            ));
        }
        if let Err(e) =
            conn.channel
                .send_frame(&HalMediaFrame::FlushPlaybackReq(FlushPlaybackReq {
                    flush_gen,
                }))
        {
            self.invalidate_session(&mut guard);
            return FlushPlaybackOutcome::failed(format!("flush send failed: {e}"));
        }
        match read_flush_reply(
            &mut conn.channel,
            flush_gen,
            &self.metadata,
            &self.audio_capture_queue,
            &self.latest_video,
        ) {
            Ok(resp) => {
                if conn.channel.is_poisoned() {
                    self.invalidate_session(&mut guard);
                }
                FlushPlaybackOutcome {
                    ok: resp.is_fully_flushed(),
                    flushed_gen: resp.flushed_gen,
                    request_accepted: resp.request_accepted,
                    hardware_stopped: resp.hardware_stopped,
                    aec_reference_cleared: resp.aec_reference_cleared,
                    error: (!resp.is_fully_flushed()).then(|| "media flush incomplete".to_owned()),
                }
            }
            Err(e) => {
                self.invalidate_session(&mut guard);
                FlushPlaybackOutcome::failed(e.to_string())
            }
        }
    }

    fn invalidate_session(&self, slot: &mut Option<ConnectedSession>) {
        *slot = None;
        {
            let mut meta = lock_unpoisoned(&self.metadata);
            meta.cached_capabilities = None;
            meta.policy_state.active_session = None;
            meta.policy_state.confirmed = None;
        }
        lock_unpoisoned(&self.audio_capture_queue).clear();
        *lock_unpoisoned(&self.latest_video) = None;
    }

    fn ensure_connected<'a>(
        &self,
        slot: &'a mut Option<ConnectedSession>,
        platform_digest: [u8; 32],
    ) -> Result<&'a mut ConnectedSession, MediaPortError> {
        if let Some(existing) = slot.take() {
            if existing.platform_digest == platform_digest && !existing.channel.is_poisoned() {
                return Ok(slot.insert(existing));
            }
            self.invalidate_session(slot);
        }
        let Some(path) = &self.socket_path else {
            return Err(MediaPortError::NotConfigured);
        };
        let connected = dial_media_session(
            path,
            self.expected_uid,
            self.client_boot_id,
            platform_digest,
        )
        .map_err(MediaPortError::Transport)?;
        let session_id = connected.session_id;
        {
            let mut meta = lock_unpoisoned(&self.metadata);
            meta.cached_capabilities = Some(CachedCapabilities {
                platform_digest,
                capabilities: connected.capabilities,
            });
            meta.policy_state.active_session = Some(session_id);
            meta.policy_state.confirmed = None;
        }
        if let Some(hook) = self.on_session_connected.get() {
            hook(session_id);
        }
        Ok(slot.insert(connected))
    }
}
