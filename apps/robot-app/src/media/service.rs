// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Stream-toggle media orchestration over the single persistent `MediaPort`.
//!
//! Owns the 4-way privacy gate (`web_preview`, `ai_vision`, `recorder`, mic/speaker),
//! linearized `authorize_and_commit_ai_vision`, reconnect `capture_gen` advancement,
//! non-blocking cached capabilities/health, and background recorder camera ingest.

use std::{
    sync::{
        Arc, Mutex,
        atomic::{AtomicU64, Ordering},
    },
    time::{Duration, Instant},
};

use onboard_hardware_sdk::{
    clock::monotonic_ns,
    hal_media::{
        HostHealth, MEDIA_CAP_AEC_FLUSH, MEDIA_CAP_AUDIO_CAPTURE, MEDIA_CAP_AUDIO_PLAYBACK,
        MEDIA_CAP_HOST_HEALTH, MEDIA_CAP_VIDEO_MJPG, MEDIA_CODEC_MJPEG, PURPOSE_AI_VISION,
        PURPOSE_MONITOR_AUDIO, PURPOSE_RECORDER, PURPOSE_WEB_PREVIEW, VIDEO_CAP_MASK,
    },
};
use tokio::sync::watch;

use crate::{
    lock_unpoisoned,
    motion::SseBroadcastHub,
    ports::{
        CapturedAudioChunk, FlushPlaybackOutcome, MediaPort, MediaPortError, MediaSessionId,
        MediaSessionPolicyState, MediaSnapshotFrame,
    },
    recording::{MediaSampleRecord, RecorderHandle},
};

use super::types::purpose_label;
pub use super::types::{
    AiVisionJpegError, DEFAULT_AI_VISION_MAX_AGE_NS, FrameFreshnessError,
    MediaCapabilitiesSnapshot, MediaPolicyStatus, MediaStreamPatch, MediaStreamToggles,
    MediaStreamUpdateResult, SnapshotFetchError, check_frame_freshness,
};

/// Target camera frame pull interval for background MCAP recording (~15 Hz).
pub const RECORDER_TICK_INTERVAL: Duration = Duration::from_millis(66);
/// Background refresh interval for negotiated media capabilities and host health.
pub const MEDIA_HEALTH_REFRESH_INTERVAL: Duration = Duration::from_millis(500);

#[derive(Clone, Debug, Default)]
struct MediaStreamsState {
    requested: MediaStreamToggles,
    toggle_rev: u64,
    audio_capture_supported: bool,
    last_observed_media_session: Option<MediaSessionId>,
}

impl MediaStreamsState {
    fn policy_status(
        &self,
        port_configured: bool,
        obs: &MediaSessionPolicyState,
    ) -> MediaPolicyStatus {
        let req_mask = self
            .requested
            .hal_purpose_mask_with_audio(self.audio_capture_supported);
        if !port_configured {
            let confirmed = self.requested.camera_gen == 0 && req_mask == 0;
            return MediaPolicyStatus {
                requested_purpose_mask: req_mask,
                requested_camera_gen: self.requested.camera_gen,
                effective_purpose_mask: 0,
                effective_camera_gen: 0,
                pending: false,
                confirmed,
                error: None,
            };
        }
        let active_confirmed = obs
            .confirmed
            .filter(|c| obs.active_session == Some(c.session_id));
        let (effective_camera_gen, effective_purpose_mask) = match active_confirmed {
            Some(c) => (c.capture_gen, c.purpose_mask),
            None => (0, 0),
        };
        let matches_requested = active_confirmed.is_some_and(|c| {
            c.capture_gen == self.requested.camera_gen && c.purpose_mask == req_mask
        });
        let default_off_unpushed =
            self.requested.camera_gen == 0 && req_mask == 0 && obs.last_error.is_none();
        let confirmed = (matches_requested && obs.last_error.is_none()) || default_off_unpushed;
        MediaPolicyStatus {
            requested_purpose_mask: req_mask,
            requested_camera_gen: self.requested.camera_gen,
            effective_purpose_mask,
            effective_camera_gen,
            pending: !confirmed,
            confirmed,
            error: obs.last_error.clone(),
        }
    }
}

/// Cohesive owner of media stream toggles + long-lived `MediaPort` session.
pub struct MediaService {
    port: MediaPort,
    state: Arc<Mutex<MediaStreamsState>>,
    recorder: Arc<RecorderHandle>,
    flush_seq: AtomicU64,
    wake_tx: watch::Sender<u64>,
}

impl MediaService {
    pub fn new(port: MediaPort, recorder: Arc<RecorderHandle>) -> Self {
        let (wake_tx, _rx) = watch::channel(0u64);
        let state = Arc::new(Mutex::new(MediaStreamsState::default()));
        // Whenever `MediaPort` reconnects to a new `(media_boot_id, connection_epoch)`
        // session after a prior session existed, advance `camera_gen` (+ `ai_vision_gen` when
        // enabled) BEFORE re-sending `SetCapturePolicy` so `HWI::CapturePolicyGate` never
        // rejects same-gen widening with `REJECT_STALE_GENERATION`.
        let hook_state = Arc::clone(&state);
        port.set_reconnect_hook(Arc::new(move |sess: MediaSessionId| {
            let mut st = lock_unpoisoned(&hook_state);
            if let Some(prev) = st.last_observed_media_session
                && prev != sess
            {
                let live_mask = st
                    .requested
                    .hal_purpose_mask_with_audio(st.audio_capture_supported);
                if st.requested.camera_gen > 0 || live_mask != 0 {
                    st.requested.camera_gen = st.requested.camera_gen.saturating_add(1);
                }
                if st.requested.ai_vision {
                    st.requested.ai_vision_gen = st.requested.ai_vision_gen.saturating_add(1);
                }
            }
            st.last_observed_media_session = Some(sess);
        }));
        Self {
            port,
            state,
            recorder,
            flush_seq: AtomicU64::new(0),
            wake_tx,
        }
    }

    pub fn wake(&self) {
        self.wake_tx.send_modify(|v| *v = v.wrapping_add(1));
    }

    /// Atomically verifies live `ai_vision` authorization and matching `capture_gen` under
    /// `self.state` mutex (linearized with [`Self::patch_streams`]) and runs non-blocking `f`.
    pub fn authorize_and_commit_ai_vision<T, F>(
        &self,
        capture_gen: u64,
        f: F,
    ) -> std::result::Result<T, &'static str>
    where
        F: FnOnce() -> T,
    {
        let st = lock_unpoisoned(&self.state);
        if !st.requested.ai_vision_allowed() {
            return Err("ai_vision_disabled");
        }
        if st.requested.camera_gen != capture_gen {
            return Err("capture_gen_mismatch");
        }
        Ok(f())
    }

    pub fn is_configured(&self) -> bool {
        self.port.is_configured()
    }

    pub fn streams(&self) -> MediaStreamToggles {
        lock_unpoisoned(&self.state).requested
    }

    pub fn policy_status(&self) -> MediaPolicyStatus {
        let st = lock_unpoisoned(&self.state).clone();
        let obs = self.port.policy_state();
        st.policy_status(self.port.is_configured(), &obs)
    }

    pub fn latest_health(&self) -> Option<HostHealth> {
        self.port.latest_health()
    }

    pub fn latest_health_cached(&self) -> Option<HostHealth> {
        self.port.latest_health_cached()
    }

    pub fn cached_capabilities_nonblocking(
        &self,
        platform_digest: [u8; 32],
    ) -> MediaCapabilitiesSnapshot {
        if !self.port.is_configured() {
            return MediaCapabilitiesSnapshot::default();
        }
        let caps = self
            .port
            .cached_capabilities_nonblocking(platform_digest)
            .unwrap_or(0);
        MediaCapabilitiesSnapshot {
            video: (caps & VIDEO_CAP_MASK) != 0,
            snapshot: (caps & MEDIA_CAP_VIDEO_MJPG) != 0,
            audio: (caps
                & (MEDIA_CAP_AUDIO_CAPTURE | MEDIA_CAP_AUDIO_PLAYBACK | MEDIA_CAP_AEC_FLUSH))
                != 0,
            host_health: (caps & MEDIA_CAP_HOST_HEALTH) != 0,
        }
    }

    pub fn refresh_capabilities_and_health(&self, platform_digest: [u8; 32]) {
        if self.port.is_configured() && platform_digest != [0u8; 32] {
            let _ = self.port.refresh_capabilities_and_health(platform_digest);
        }
    }

    pub fn supports_jpeg_snapshot(&self, platform_digest: [u8; 32]) -> bool {
        self.port.supports_mjpeg(platform_digest)
    }

    pub fn supports_aec_flush(&self, platform_digest: [u8; 32]) -> bool {
        self.port.supports_aec_flush(platform_digest)
    }

    pub fn supports_onboard_audio_capture(&self, platform_digest: [u8; 32]) -> bool {
        self.port.is_configured()
            && platform_digest != [0u8; 32]
            && self.port.supports_audio_capture(platform_digest)
    }

    pub fn supports_onboard_audio_playback(&self, platform_digest: [u8; 32]) -> bool {
        self.port.is_configured()
            && platform_digest != [0u8; 32]
            && self.port.supports_audio_playback(platform_digest)
    }

    pub fn clear_captured_audio(&self) {
        self.port.clear_captured_audio();
    }

    /// Returns the daemon-confirmed `capture_gen` strictly when onboard microphone capture is
    /// enabled and confirmed active on the CURRENT `(media_boot_id, connection_epoch)` session,
    /// else `None`.
    pub fn confirmed_audio_capture_gen(&self) -> Option<u64> {
        let st = lock_unpoisoned(&self.state).clone();
        let obs = self.port.policy_state();
        let active = obs
            .confirmed
            .filter(|c| obs.active_session == Some(c.session_id))?;
        let confirmed = st.requested.mic_enabled
            && st.audio_capture_supported
            && obs.last_error.is_none()
            && active.capture_gen == st.requested.camera_gen
            && (active.purpose_mask & PURPOSE_MONITOR_AUDIO) != 0;
        confirmed.then_some(active.capture_gen)
    }

    pub fn poll_captured_audio(&self, platform_digest: [u8; 32]) -> Vec<CapturedAudioChunk> {
        let mic_enabled = lock_unpoisoned(&self.state).requested.mic_enabled;
        if !mic_enabled {
            self.port.clear_captured_audio();
            return Vec::new();
        }
        let supported = self.supports_onboard_audio_capture(platform_digest);
        {
            let mut st = lock_unpoisoned(&self.state);
            st.audio_capture_supported = supported;
            if !st.requested.mic_enabled || !supported {
                self.port.clear_captured_audio();
                return Vec::new();
            }
        }
        self.port
            .poll_captured_audio_live(platform_digest, || self.live_policy_snapshot())
    }

    pub fn send_playback_audio(
        &self,
        platform_digest: [u8; 32],
        sample_rate_hz: u32,
        channels: u8,
        pcm: &[u8],
    ) -> std::result::Result<(), MediaPortError> {
        let streams = self.streams();
        if !streams.speaker_enabled {
            return Ok(());
        }
        self.port.send_playback_audio(
            platform_digest,
            streams.camera_gen,
            sample_rate_hz,
            channels,
            pcm,
        )
    }

    fn live_policy_snapshot(&self) -> (u64, u8) {
        let st = lock_unpoisoned(&self.state);
        (
            st.requested.camera_gen,
            st.requested
                .hal_purpose_mask_with_audio(st.audio_capture_supported),
        )
    }

    /// Atomically merges optional toggle fields under ONE lock, pushes `SetCapturePolicy`
    /// outside the lock, and tracks daemon-confirmed `effective` vs local `requested` state.
    pub fn patch_streams(
        &self,
        platform_digest: [u8; 32],
        patch: MediaStreamPatch,
    ) -> MediaStreamUpdateResult {
        let audio_capture_supported = self.supports_onboard_audio_capture(platform_digest);
        let (expected_rev, expected_mask) = {
            let mut st = lock_unpoisoned(&self.state);
            let cur = st.requested;
            let prev_mask = cur.hal_purpose_mask_with_audio(st.audio_capture_supported);
            st.audio_capture_supported = audio_capture_supported;
            st.requested.update(
                patch.web_preview.unwrap_or(cur.web_preview),
                patch.ai_vision.unwrap_or(cur.ai_vision),
                patch.recorder.unwrap_or(cur.recorder),
                patch.mic_enabled.unwrap_or(cur.mic_enabled),
                patch.speaker_enabled.unwrap_or(cur.speaker_enabled),
            );
            let next_mask = st
                .requested
                .hal_purpose_mask_with_audio(audio_capture_supported);
            if audio_capture_supported
                && next_mask != prev_mask
                && st.requested.camera_gen == cur.camera_gen
            {
                st.requested.camera_gen = st.requested.camera_gen.saturating_add(1);
            }
            if st.requested.camera_gen != cur.camera_gen || next_mask != prev_mask {
                st.toggle_rev = st.toggle_rev.saturating_add(1);
                self.port.clear_cached_video();
            }
            if !st.requested.mic_enabled {
                self.port.clear_captured_audio();
            }
            (st.toggle_rev, next_mask)
        };

        if self.port.is_configured() {
            let _ = self.port.push_capture_policy_checked(platform_digest, || {
                let st = lock_unpoisoned(&self.state);
                let live_mask = st
                    .requested
                    .hal_purpose_mask_with_audio(st.audio_capture_supported);
                if st.toggle_rev != expected_rev || live_mask != expected_mask {
                    return Err(MediaPortError::PolicySuperseded {
                        expected_gen: expected_rev,
                        live_gen: st.requested.camera_gen,
                        live_mask,
                    });
                }
                Ok((st.requested.camera_gen, live_mask))
            });
        }

        let obs = self.port.policy_state();
        let st = lock_unpoisoned(&self.state).clone();
        self.wake();
        MediaStreamUpdateResult {
            media_streams: st.requested,
            policy: st.policy_status(self.port.is_configured(), &obs),
        }
    }

    pub fn update_streams(
        &self,
        platform_digest: [u8; 32],
        web_preview: bool,
        ai_vision: bool,
        recorder: bool,
        mic_enabled: bool,
        speaker_enabled: bool,
    ) -> MediaStreamToggles {
        self.patch_streams(
            platform_digest,
            MediaStreamPatch {
                web_preview: Some(web_preview),
                ai_vision: Some(ai_vision),
                recorder: Some(recorder),
                mic_enabled: Some(mic_enabled),
                speaker_enabled: Some(speaker_enabled),
            },
        )
        .media_streams
    }

    fn fetch_for_purpose(
        &self,
        platform_digest: [u8; 32],
        purpose: u8,
    ) -> std::result::Result<MediaSnapshotFrame, SnapshotFetchError> {
        let label = purpose_label(purpose);
        let (start_rev, start_gen) = {
            let st = lock_unpoisoned(&self.state);
            if !st.requested.allows_purpose(purpose) {
                return Err(SnapshotFetchError::StreamDisabled {
                    purpose: label,
                    camera_gen: st.requested.camera_gen,
                });
            }
            (st.toggle_rev, st.requested.camera_gen)
        };
        let frame = self
            .port
            .fetch_video_frame_checked(platform_digest, || {
                let st = lock_unpoisoned(&self.state);
                let live_mask = st
                    .requested
                    .hal_purpose_mask_with_audio(st.audio_capture_supported);
                if st.toggle_rev != start_rev || !st.requested.allows_purpose(purpose) {
                    return Err(MediaPortError::PolicySuperseded {
                        expected_gen: start_gen,
                        live_gen: st.requested.camera_gen,
                        live_mask,
                    });
                }
                Ok((st.requested.camera_gen, live_mask))
            })
            .map_err(|e| match e {
                MediaPortError::PolicySuperseded { live_gen, .. } => {
                    let cur = self.streams();
                    if !cur.allows_purpose(purpose) {
                        SnapshotFetchError::StreamDisabled {
                            purpose: label,
                            camera_gen: cur.camera_gen,
                        }
                    } else {
                        SnapshotFetchError::CaptureGenMismatch {
                            frame_capture_gen: start_gen,
                            current_camera_gen: live_gen,
                        }
                    }
                }
                other => SnapshotFetchError::Unavailable(other.to_string()),
            })?;
        let fresh = self.streams();
        if !fresh.allows_purpose(purpose) {
            return Err(SnapshotFetchError::StreamDisabled {
                purpose: label,
                camera_gen: fresh.camera_gen,
            });
        }
        if fresh.camera_gen > 0 && frame.capture_gen != fresh.camera_gen {
            return Err(SnapshotFetchError::CaptureGenMismatch {
                frame_capture_gen: frame.capture_gen,
                current_camera_gen: fresh.camera_gen,
            });
        }
        if fresh.recorder {
            let _ = self
                .recorder
                .try_push_media_if_recording_camera(|| MediaSampleRecord {
                    captured_at_ns: frame.captured_at_ns,
                    capture_gen: frame.capture_gen,
                    source_seq: frame.source_seq,
                    codec: frame.codec,
                    width: frame.width,
                    height: frame.height,
                    payload: frame.payload.clone(),
                });
        }
        Ok(frame)
    }

    pub fn fetch_authorized_snapshot(
        &self,
        platform_digest: [u8; 32],
        purpose_ai: bool,
    ) -> std::result::Result<MediaSnapshotFrame, SnapshotFetchError> {
        let purpose = if purpose_ai {
            PURPOSE_AI_VISION
        } else {
            PURPOSE_WEB_PREVIEW
        };
        self.fetch_for_purpose(platform_digest, purpose)
    }

    /// Single authoritative AI-vision JPEG fetch & validator shared by Agent UDS and Realtime Voice:
    /// enforces live `ai_vision_allowed`, matching `capture_gen`, `MEDIA_CODEC_MJPEG`, JPEG SOI/EOI
    /// framing (`FF D8 FF ... FF D9`), and strict monotonic freshness (`<= max_age_ns`).
    pub fn fetch_validated_ai_vision_jpeg(
        &self,
        platform_digest: [u8; 32],
        max_age_ns: u64,
    ) -> std::result::Result<MediaSnapshotFrame, AiVisionJpegError> {
        let streams = self.streams();
        if !streams.ai_vision_allowed() {
            return Err(AiVisionJpegError::StreamDisabled {
                purpose: "ai_vision",
                ai_vision_gen: streams.ai_vision_gen,
                camera_gen: streams.camera_gen,
            });
        }
        let frame = self
            .fetch_authorized_snapshot(platform_digest, true)
            .map_err(|err| match err {
                SnapshotFetchError::StreamDisabled {
                    purpose,
                    camera_gen,
                } => AiVisionJpegError::StreamDisabled {
                    purpose,
                    ai_vision_gen: self.streams().ai_vision_gen,
                    camera_gen,
                },
                SnapshotFetchError::CaptureGenMismatch {
                    frame_capture_gen,
                    current_camera_gen,
                } => AiVisionJpegError::CaptureGenMismatch {
                    frame_capture_gen,
                    current_camera_gen,
                },
                SnapshotFetchError::Unavailable(msg) => AiVisionJpegError::Unavailable(msg),
            })?;
        if frame.codec != MEDIA_CODEC_MJPEG {
            return Err(AiVisionJpegError::NonJpegCodec);
        }
        if frame.payload.len() < 4
            || !frame.payload.starts_with(&[0xff, 0xd8, 0xff])
            || !frame.payload.ends_with(&[0xff, 0xd9])
        {
            return Err(AiVisionJpegError::InvalidJpegPayload);
        }
        match check_frame_freshness(frame.captured_at_ns, monotonic_ns(), max_age_ns) {
            Ok(_) => Ok(frame),
            Err(FrameFreshnessError::InvalidTimestamp) => Err(AiVisionJpegError::InvalidTimestamp),
            Err(FrameFreshnessError::Stale { age_ns }) => {
                Err(AiVisionJpegError::StaleFrame { age_ns, max_age_ns })
            }
        }
    }

    pub fn ingest_recorder_camera_frame(
        &self,
        platform_digest: [u8; 32],
    ) -> std::result::Result<bool, SnapshotFetchError> {
        if !self.recorder.records_camera() {
            return Ok(false);
        }
        self.fetch_for_purpose(platform_digest, PURPOSE_RECORDER)?;
        Ok(true)
    }

    /// Unified background media loop refreshing capabilities/health for SSE and pulling
    /// ~15 Hz camera frames when camera MCAP recording is active. Parks with 0 Hz wakeups
    /// while idle and wakes immediately when SSE, media streams, `platform_digest`, or
    /// camera recording activates. Never dials `hal-media.sock` while `digest == [0u8; 32]`.
    pub fn spawn_background_media_loop<F>(
        self: &Arc<Self>,
        sse_hub: Arc<SseBroadcastHub>,
        mut shutdown_rx: watch::Receiver<bool>,
        resolve_platform_digest: F,
    ) where
        F: Fn() -> [u8; 32] + Send + Sync + 'static,
    {
        if !self.is_configured() {
            return;
        }
        let weak_self = Arc::downgrade(self);
        let resolver = Arc::new(resolve_platform_digest);
        let mut sse_wake = sse_hub.subscribe_wake();
        let mut media_wake = self.wake_tx.subscribe();
        let mut rec_wake = self.recorder.subscribe_wake();
        tokio::spawn(async move {
            let mut ticker = tokio::time::interval(RECORDER_TICK_INTERVAL);
            ticker.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
            let mut last_caps_refresh: Option<Instant> = None;
            loop {
                if *shutdown_rx.borrow() {
                    break;
                }
                let Some(media) = weak_self.upgrade() else {
                    break;
                };
                let is_recording_camera = |m: &MediaService| {
                    m.streams().allows_purpose(PURPOSE_RECORDER) && m.recorder.records_camera()
                };
                let has_sse = sse_hub.subscriber_count() > 0;
                let recording_camera = is_recording_camera(&media);
                if !has_sse && !recording_camera {
                    last_caps_refresh = None;
                    let _ = sse_wake.borrow_and_update();
                    let _ = media_wake.borrow_and_update();
                    let _ = rec_wake.borrow_and_update();
                    let still_idle =
                        sse_hub.subscriber_count() == 0 && !is_recording_camera(&media);
                    drop(media);
                    if still_idle {
                        if *shutdown_rx.borrow() {
                            break;
                        }
                        tokio::select! {
                            _ = shutdown_rx.changed() => break,
                            res = sse_wake.changed() => { if res.is_err() { break; } }
                            res = media_wake.changed() => { if res.is_err() { break; } }
                            res = rec_wake.changed() => { if res.is_err() { break; } }
                        }
                    }
                    ticker.reset();
                    continue;
                }
                let need_caps = has_sse
                    && last_caps_refresh
                        .is_none_or(|t| t.elapsed() >= MEDIA_HEALTH_REFRESH_INTERVAL);
                if need_caps || recording_camera {
                    let digest = resolver();
                    if digest != [0u8; 32] {
                        if need_caps {
                            last_caps_refresh = Some(Instant::now());
                        }
                        let m = Arc::clone(&media);
                        let mut work = tokio::task::spawn_blocking(move || {
                            if need_caps {
                                m.refresh_capabilities_and_health(digest);
                            }
                            if recording_camera {
                                let _ = m.ingest_recorder_camera_frame(digest);
                            }
                        });
                        tokio::select! {
                            _ = shutdown_rx.changed() => break,
                            _ = &mut work => {}
                        }
                    }
                }
                if !recording_camera {
                    let _ = media_wake.borrow_and_update();
                    let _ = rec_wake.borrow_and_update();
                    let _ = sse_wake.borrow_and_update();
                    let now_rec = is_recording_camera(&media);
                    drop(media);
                    if !now_rec {
                        if *shutdown_rx.borrow() {
                            break;
                        }
                        let sleep_dur = last_caps_refresh
                            .map(|t| MEDIA_HEALTH_REFRESH_INTERVAL.saturating_sub(t.elapsed()))
                            .unwrap_or(MEDIA_HEALTH_REFRESH_INTERVAL);
                        tokio::select! {
                            _ = shutdown_rx.changed() => break,
                            _ = tokio::time::sleep(sleep_dur) => {}
                            res = media_wake.changed() => { if res.is_err() { break; } }
                            res = rec_wake.changed() => { if res.is_err() { break; } }
                            res = sse_wake.changed() => { if res.is_err() { break; } }
                        }
                        ticker.reset();
                    }
                } else {
                    drop(media);
                    if *shutdown_rx.borrow() {
                        break;
                    }
                    tokio::select! {
                        _ = shutdown_rx.changed() => break,
                        _ = ticker.tick() => {}
                    }
                }
            }
        });
    }

    pub fn flush_playback(&self, platform_digest: [u8; 32]) -> FlushPlaybackOutcome {
        let flush_gen = self.flush_seq.fetch_add(1, Ordering::AcqRel) + 1;
        self.port.flush_playback(platform_digest, flush_gen)
    }
}
