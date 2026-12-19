// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Pure `AudioVisionSyncStateMachine` eliminating upstream
//! `"Error append image before append audio."` races, live-mic VAD silence pollution,
//! premature pre-`session.updated` image pushes, stale snapshot acceptance, and stuck
//! `awaiting_vad_commit` states when upstream never emits `committed`/`cleared`.

use std::time::Duration;

use serde_json::Value;

use crate::media::check_frame_freshness;

/// Upstream audio buffer temporal anchor state tracked by `robot-app`.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub enum AudioBufferState {
    #[default]
    Empty,
    PrimedByMic,
    PrimedBySilence,
}

/// Deterministic action planned for an outbound vision frame.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum VisionPushPlan {
    /// Do not send a vision frame on this tick.
    Skip,
    /// Upstream audio buffer is already primed; send `input_image_buffer.append` directly.
    SendDirectly,
    /// Send one wire-derived silence PCM16 anchor chunk first, then `input_image_buffer.append`.
    PrimeSilenceThenSend,
}

/// Pure audio-vision synchronization state machine (ZERO I/O, unified for both background
/// vision streaming and explicit `camera_snapshot`).
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct AudioVisionSyncStateMachine {
    session_updated: bool,
    audio_state: AudioBufferState,
    vad_commit_since_ns: Option<u64>,
    audio_buffer_epoch: u64,
}

impl AudioVisionSyncStateMachine {
    pub const fn new() -> Self {
        Self {
            session_updated: false,
            audio_state: AudioBufferState::Empty,
            vad_commit_since_ns: None,
            audio_buffer_epoch: 0,
        }
    }

    pub const fn is_session_updated(&self) -> bool {
        self.session_updated
    }

    pub const fn audio_state(&self) -> AudioBufferState {
        self.audio_state
    }

    pub fn is_awaiting_vad_commit_at(&self, now_ns: u64, timeout: Duration) -> bool {
        let Some(since) = self.vad_commit_since_ns else {
            return false;
        };
        let timeout_ns = u64::try_from(timeout.as_nanos()).unwrap_or(u64::MAX);
        now_ns.saturating_sub(since) < timeout_ns
    }

    pub const fn audio_buffer_epoch(&self) -> u64 {
        self.audio_buffer_epoch
    }

    /// Invoked whenever `session.update` is sent to the upstream realtime endpoint.
    pub fn on_session_update_sent(&mut self) {
        self.session_updated = false;
    }

    /// Invoked when upstream confirms configuration via `session.updated`.
    pub fn on_session_updated(&mut self) {
        self.session_updated = true;
    }

    /// Invoked after forwarding a real live microphone PCM16 frame to the relay.
    pub fn on_mic_pcm_sent(&mut self) {
        self.audio_state = AudioBufferState::PrimedByMic;
    }

    /// Invoked after sending one synthetic wire-derived silence anchor frame.
    pub fn on_silence_prime_sent(&mut self) {
        self.audio_state = AudioBufferState::PrimedBySilence;
    }

    /// Server-VAD detected new user speech: clears any prior stale VAD commit wait.
    pub fn on_speech_started(&mut self) {
        self.vad_commit_since_ns = None;
    }

    /// Server-VAD detected end of speech: pause vision pushes until buffer commit completes
    /// or `vad_commit_timeout` expires.
    pub fn on_speech_stopped_at(&mut self, now_ns: u64) {
        self.vad_commit_since_ns = Some(now_ns.max(1));
        self.audio_state = AudioBufferState::Empty;
    }

    /// Upstream committed or cleared the audio input buffer.
    pub fn on_audio_buffer_committed_or_cleared(&mut self) {
        self.vad_commit_since_ns = None;
        self.audio_state = AudioBufferState::Empty;
        self.audio_buffer_epoch = self.audio_buffer_epoch.saturating_add(1);
    }

    /// Upstream completed a response; clear any synthetic silence prime since some servers
    /// implicitly consume/reset the silent audio anchor at `response.done` without emitting
    /// `input_audio_buffer.cleared` (never touches live microphone priming).
    pub fn on_response_done(&mut self) {
        if self.audio_state == AudioBufferState::PrimedBySilence {
            self.audio_state = AudioBufferState::Empty;
        }
    }

    /// Self-heals transient WAN race errors without surfacing a sticky warning banner.
    pub fn on_append_image_before_audio_error(&mut self) {
        self.audio_state = AudioBufferState::Empty;
        self.audio_buffer_epoch = self.audio_buffer_epoch.saturating_add(1);
    }

    /// Plans a periodic background vision frame push at monotonic timestamp `now_ns`:
    /// - Clears a stuck `vad_commit_since_ns` automatically once `vad_commit_timeout` elapses.
    /// - When `mic_enabled == true` and buffer is `Empty`, skips cleanly (NEVER injects synthetic
    ///   silence into a live microphone VAD stream).
    /// - When `!mic_enabled` and buffer is `Empty`, primes one silence chunk then sends image.
    pub fn plan_background_vision_push_at(
        &mut self,
        ai_vision_ready: bool,
        mic_enabled: bool,
        now_ns: u64,
        vad_commit_timeout: Duration,
    ) -> VisionPushPlan {
        if let Some(since) = self.vad_commit_since_ns {
            let timeout_ns = u64::try_from(vad_commit_timeout.as_nanos()).unwrap_or(u64::MAX);
            if now_ns.saturating_sub(since) >= timeout_ns {
                self.vad_commit_since_ns = None;
            } else {
                return VisionPushPlan::Skip;
            }
        }
        if !ai_vision_ready || !self.session_updated {
            return VisionPushPlan::Skip;
        }
        match (self.audio_state, mic_enabled) {
            (AudioBufferState::PrimedByMic | AudioBufferState::PrimedBySilence, _) => {
                VisionPushPlan::SendDirectly
            }
            (AudioBufferState::Empty, true) => VisionPushPlan::Skip,
            (AudioBufferState::Empty, false) => VisionPushPlan::PrimeSilenceThenSend,
        }
    }

    /// Plans an explicit operator/model `camera_snapshot` tool upload using the EXACT SAME
    /// `session_updated`, `vad_commit_since_ns` timeout, and live-mic rules.
    pub fn plan_explicit_snapshot_push_at(
        &mut self,
        mic_enabled: bool,
        now_ns: u64,
        vad_commit_timeout: Duration,
    ) -> VisionPushPlan {
        self.plan_background_vision_push_at(true, mic_enabled, now_ns, vad_commit_timeout)
    }
}

/// Structured classification of upstream Realtime protocol errors.
/// Prefers structured `error.code` / `error.param` / `error.call_id` fields before falling back
/// to isolated legacy vendor error text matching.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum UpstreamRealtimeError<'a> {
    ImageBeforeAudio,
    UnknownFunctionCallId(&'a str),
    Other,
}

/// Classifies an upstream Realtime `error` event into a typed [`UpstreamRealtimeError`].
pub fn classify_upstream_realtime_error<'a>(
    ev: &'a Value,
    msg: &'a str,
) -> UpstreamRealtimeError<'a> {
    let err_obj = ev.get("error");
    let code = err_obj
        .and_then(|e| e.get("code"))
        .and_then(Value::as_str)
        .map(str::trim);
    let param = err_obj
        .and_then(|e| e.get("param"))
        .and_then(Value::as_str)
        .map(str::trim);

    if matches!(
        code,
        Some("image_before_audio" | "append_image_before_audio")
    ) {
        return UpstreamRealtimeError::ImageBeforeAudio;
    }
    if param.is_none_or(|p| p == "call_id")
        && let Some(cid) = err_obj
            .and_then(|e| e.get("call_id"))
            .and_then(Value::as_str)
            .map(str::trim)
            .filter(|s| !s.is_empty())
    {
        return UpstreamRealtimeError::UnknownFunctionCallId(cid);
    }

    classify_legacy_vendor_error_text(param, msg)
}

/// Isolated compatibility fallback for upstream Realtime providers that emit uncoded prose errors.
fn classify_legacy_vendor_error_text<'a>(
    param: Option<&str>,
    msg: &'a str,
) -> UpstreamRealtimeError<'a> {
    if msg
        .to_ascii_lowercase()
        .contains("append image before append audio")
    {
        return UpstreamRealtimeError::ImageBeforeAudio;
    }
    if param.is_none_or(|p| p == "call_id")
        && let Some(rest) = msg
            .trim()
            .strip_prefix("Unknown function call id:")
            .map(|s| s.trim().trim_end_matches('.'))
            .filter(|s| !s.is_empty())
    {
        return UpstreamRealtimeError::UnknownFunctionCallId(rest);
    }
    UpstreamRealtimeError::Other
}

/// Case-insensitive matcher for upstream `"append image before append audio"` WAN race errors.
pub fn is_append_image_before_audio_error(msg: &str) -> bool {
    matches!(
        classify_legacy_vendor_error_text(None, msg),
        UpstreamRealtimeError::ImageBeforeAudio
    )
}

/// Fail-closed freshness gate delegating to `media::check_frame_freshness`:
/// rejects `captured_at_ns == 0`, future timestamps (`captured_at_ns > now_ns`), and age `> max_age`.
pub fn is_frame_fresh(captured_at_ns: u64, now_ns: u64, max_age: Duration) -> bool {
    let max_age_ns = u64::try_from(max_age.as_nanos()).unwrap_or(u64::MAX);
    check_frame_freshness(captured_at_ns, now_ns, max_age_ns).is_ok()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn v8_r4_ob23_gates_vad_commit_timeout_and_speech_started_self_heal() {
        let mut sm = AudioVisionSyncStateMachine::new();
        let timeout = Duration::from_millis(3000);
        let t0 = 10_000_000_000u64;

        sm.on_session_update_sent();
        assert_eq!(
            sm.plan_background_vision_push_at(true, false, t0, timeout),
            VisionPushPlan::Skip
        );

        sm.on_session_updated();
        assert_eq!(
            sm.plan_background_vision_push_at(true, false, t0, timeout),
            VisionPushPlan::PrimeSilenceThenSend
        );
        sm.on_silence_prime_sent();
        assert_eq!(
            sm.plan_background_vision_push_at(true, false, t0, timeout),
            VisionPushPlan::SendDirectly
        );

        assert!(is_append_image_before_audio_error(
            "Error append image before append audio."
        ));
        sm.on_append_image_before_audio_error();
        assert_eq!(sm.audio_state(), AudioBufferState::Empty);

        // Live mic + empty -> skip (no synthetic silence).
        assert_eq!(
            sm.plan_background_vision_push_at(true, true, t0, timeout),
            VisionPushPlan::Skip
        );
        sm.on_mic_pcm_sent();
        assert_eq!(
            sm.plan_background_vision_push_at(true, true, t0, timeout),
            VisionPushPlan::SendDirectly
        );

        // speech_stopped pauses BOTH background and explicit snapshot until commit or timeout.
        sm.on_speech_stopped_at(t0);
        assert!(sm.is_awaiting_vad_commit_at(t0 + 1_000_000_000, timeout));
        assert_eq!(
            sm.plan_background_vision_push_at(true, false, t0 + 1_000_000_000, timeout),
            VisionPushPlan::Skip
        );
        assert_eq!(
            sm.plan_explicit_snapshot_push_at(false, t0 + 2_999_000_000, timeout),
            VisionPushPlan::Skip
        );

        // Once vad_commit_timeout elapses without committed/cleared, state self-heals!
        assert!(!sm.is_awaiting_vad_commit_at(t0 + 3_000_000_000, timeout));
        assert_eq!(
            sm.plan_background_vision_push_at(true, false, t0 + 3_000_000_000, timeout),
            VisionPushPlan::PrimeSilenceThenSend
        );

        // New speech_started also clears a pending VAD commit wait immediately!
        sm.on_speech_stopped_at(t0 + 4_000_000_000);
        assert!(sm.is_awaiting_vad_commit_at(t0 + 4_100_000_000, timeout));
        sm.on_speech_started();
        assert!(!sm.is_awaiting_vad_commit_at(t0 + 4_100_000_000, timeout));
    }

    #[test]
    fn v10_frame_age_gate_rejects_zero_future_and_expired_frames() {
        let max_age = Duration::from_millis(2000);
        assert!(!is_frame_fresh(0, 5_000_000_000, max_age));
        assert!(!is_frame_fresh(5_000_000_001, 5_000_000_000, max_age));
        assert!(is_frame_fresh(3_500_000_000, 5_000_000_000, max_age));
        assert!(!is_frame_fresh(2_999_999_999, 5_000_000_000, max_age));
    }

    #[test]
    fn response_done_clears_silence_prime_without_disturbing_live_mic() {
        let mut sm = AudioVisionSyncStateMachine::new();
        sm.on_session_updated();
        sm.on_silence_prime_sent();
        assert_eq!(sm.audio_state(), AudioBufferState::PrimedBySilence);
        sm.on_response_done();
        assert_eq!(sm.audio_state(), AudioBufferState::Empty);

        sm.on_mic_pcm_sent();
        assert_eq!(sm.audio_state(), AudioBufferState::PrimedByMic);
        sm.on_response_done();
        assert_eq!(sm.audio_state(), AudioBufferState::PrimedByMic);
    }
}
