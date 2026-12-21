// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Data types, freshness predicate, and toggle/policy models for Layer-3 media orchestration.

use onboard_hardware_sdk::hal_media::{
    PURPOSE_AI_VISION, PURPOSE_MONITOR_AUDIO, PURPOSE_RECORDER, PURPOSE_WEB_PREVIEW,
};
use serde::{Deserialize, Serialize};

/// Shared SSOT maximum age for AI vision camera frames (2 seconds in nanoseconds).
pub const DEFAULT_AI_VISION_MAX_AGE_NS: u64 = 2_000_000_000;

/// Failure classification returned by [`check_frame_freshness`].
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum FrameFreshnessError {
    /// Timestamp is zero or strictly in the future (`captured_at_ns > now_ns`).
    InvalidTimestamp,
    /// Frame age strictly exceeds `max_age_ns`.
    Stale { age_ns: u64 },
}

/// Single authoritative AI vision frame freshness gate shared by Agent UDS and Realtime Voice.
/// Rejects `captured_at_ns == 0`, future timestamps (`captured_at_ns > now_ns`), and stale frames.
pub const fn check_frame_freshness(
    captured_at_ns: u64,
    now_ns: u64,
    max_age_ns: u64,
) -> std::result::Result<u64, FrameFreshnessError> {
    if captured_at_ns == 0 || captured_at_ns > now_ns {
        return Err(FrameFreshnessError::InvalidTimestamp);
    }
    let age_ns = now_ns - captured_at_ns;
    if age_ns > max_age_ns {
        return Err(FrameFreshnessError::Stale { age_ns });
    }
    Ok(age_ns)
}

/// Non-blocking snapshot of real negotiated media daemon capabilities for SSE.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq, Serialize)]
pub struct MediaCapabilitiesSnapshot {
    pub video: bool,
    pub snapshot: bool,
    pub audio: bool,
    pub host_health: bool,
}

/// Operator-controlled media stream toggles (`web_preview`, `ai_vision`, `recorder`, mic, speaker).
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq, Serialize, Deserialize)]
pub struct MediaStreamToggles {
    pub web_preview: bool,
    pub ai_vision: bool,
    pub recorder: bool,
    pub mic_enabled: bool,
    pub speaker_enabled: bool,
    pub camera_gen: u64,
    pub ai_vision_gen: u64,
}

impl MediaStreamToggles {
    pub fn update(
        &mut self,
        web_preview: bool,
        ai_vision: bool,
        recorder: bool,
        mic_enabled: bool,
        speaker_enabled: bool,
    ) -> u64 {
        if self.ai_vision != ai_vision {
            self.ai_vision_gen = self.ai_vision_gen.saturating_add(1);
        }
        if self.web_preview != web_preview
            || self.ai_vision != ai_vision
            || self.recorder != recorder
        {
            self.camera_gen = self.camera_gen.saturating_add(1);
        }
        self.web_preview = web_preview;
        self.ai_vision = ai_vision;
        self.recorder = recorder;
        self.mic_enabled = mic_enabled;
        self.speaker_enabled = speaker_enabled;
        self.camera_gen
    }

    pub const fn hal_purpose_mask(&self) -> u8 {
        let mut mask = 0u8;
        if self.web_preview {
            mask |= PURPOSE_WEB_PREVIEW;
        }
        if self.ai_vision {
            mask |= PURPOSE_AI_VISION;
        }
        if self.recorder {
            mask |= PURPOSE_RECORDER;
        }
        mask
    }

    pub const fn hal_purpose_mask_with_audio(&self, include_audio_capture: bool) -> u8 {
        let mut mask = self.hal_purpose_mask();
        if include_audio_capture && self.mic_enabled {
            mask |= PURPOSE_MONITOR_AUDIO;
        }
        mask
    }

    pub const fn allows_purpose(&self, purpose: u8) -> bool {
        match purpose {
            PURPOSE_WEB_PREVIEW => self.web_preview,
            PURPOSE_AI_VISION => self.ai_vision && self.camera_gen > 0,
            PURPOSE_RECORDER => self.recorder && self.camera_gen > 0,
            _ => false,
        }
    }

    /// Single authoritative AI vision authorization predicate delegating to
    /// [`Self::allows_purpose`]`(PURPOSE_AI_VISION)`.
    pub const fn ai_vision_allowed(&self) -> bool {
        self.allows_purpose(PURPOSE_AI_VISION)
    }
}

/// Atomic partial patch for operator media toggles.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq, Deserialize)]
pub struct MediaStreamPatch {
    #[serde(default)]
    pub web_preview: Option<bool>,
    #[serde(default)]
    pub ai_vision: Option<bool>,
    #[serde(default)]
    pub recorder: Option<bool>,
    #[serde(default)]
    pub mic_enabled: Option<bool>,
    #[serde(default)]
    pub speaker_enabled: Option<bool>,
}

/// Separation of requested vs daemon-confirmed capture policy state.
#[derive(Clone, Debug, Default, Eq, PartialEq, Serialize)]
pub struct MediaPolicyStatus {
    pub requested_purpose_mask: u8,
    pub requested_camera_gen: u64,
    pub effective_purpose_mask: u8,
    pub effective_camera_gen: u64,
    pub pending: bool,
    pub confirmed: bool,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub error: Option<String>,
}

#[derive(Clone, Debug, Eq, PartialEq, Serialize)]
pub struct MediaStreamUpdateResult {
    pub media_streams: MediaStreamToggles,
    pub policy: MediaPolicyStatus,
}

#[derive(Debug)]
pub enum SnapshotFetchError {
    StreamDisabled {
        purpose: &'static str,
        camera_gen: u64,
    },
    CaptureGenMismatch {
        frame_capture_gen: u64,
        current_camera_gen: u64,
    },
    Unavailable(String),
}

/// Unified validation failure returned by [`crate::media::MediaService::fetch_validated_ai_vision_jpeg`]
/// shared by both Agent UDS (`/agent/camera.jpg`) and Realtime Voice (`voice/vision.rs`).
#[derive(Debug)]
pub enum AiVisionJpegError {
    StreamDisabled {
        purpose: &'static str,
        ai_vision_gen: u64,
        camera_gen: u64,
    },
    CaptureGenMismatch {
        frame_capture_gen: u64,
        current_camera_gen: u64,
    },
    NonJpegCodec,
    InvalidJpegPayload,
    InvalidTimestamp,
    StaleFrame {
        age_ns: u64,
        max_age_ns: u64,
    },
    Unavailable(String),
}

pub(crate) fn purpose_label(purpose: u8) -> &'static str {
    match purpose {
        PURPOSE_AI_VISION => "ai_vision",
        PURPOSE_RECORDER => "recorder",
        _ => "web_preview",
    }
}
