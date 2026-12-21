// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Injected `VoiceSessionConfig`, `VoiceStatusTone`, wire-derived `SessionAudioConfig`,
//! and process-unique `subject_id` helper.

use std::{
    env,
    path::PathBuf,
    sync::{Arc, OnceLock},
    time::Duration,
};

use onboard_hardware_sdk::clock::monotonic_ns;
use onboard_realtime_wire::{
    AUDIO_CHANNELS, AUDIO_CHUNK_DURATION_MS, AUDIO_ENCODING, AUDIO_INPUT_SAMPLE_RATE_HZ,
    AUDIO_OUTPUT_SAMPLE_RATE_HZ, AUDIO_SAMPLE_FORMAT, pcm16_chunk_bytes,
};
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};

use crate::{
    agent::hub::AgentSessionHub,
    media::{DEFAULT_AI_VISION_MAX_AGE_NS, MediaService},
    motion::TelemetrySampler,
    ports::RobotTopology,
    safety::{authority::AuthorityGate, estop::DirectEStopClient},
    tasks::TaskExecutor,
};

/// Narrow Layer 0..3.5 dependency bundle for one voice WebSocket session (zero `AppContext` coupling;
/// per-session `VoiceSecurityGuard` lives inside `VoiceSessionState` rather than globally).
#[derive(Clone)]
pub struct VoiceSessionDeps {
    pub relay_socket: Option<PathBuf>,
    pub estop: Arc<DirectEStopClient>,
    pub authority: Arc<AuthorityGate>,
    pub agent_hub: Arc<AgentSessionHub>,
    pub sampler: Arc<TelemetrySampler>,
    pub tasks: Arc<TaskExecutor>,
    pub media: Arc<MediaService>,
    pub topology: Arc<RobotTopology>,
    pub config: VoiceSessionConfig,
}

impl VoiceSessionDeps {
    pub fn resolved_platform_digest(&self) -> [u8; 32] {
        self.sampler.resolved_platform_digest()
    }
}

const DEFAULT_VOICE_NAME: &str = "Tina";

/// Explicit status severity emitted by backend voice WS status events.
#[derive(Clone, Copy, Debug, Eq, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum VoiceStatusTone {
    Info,
    Warn,
    Error,
}

impl VoiceStatusTone {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Info => "info",
            Self::Warn => "warn",
            Self::Error => "error",
        }
    }
}

/// Wire-derived Realtime Voice audio pipeline parameters + injected output voice name.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct SessionAudioConfig {
    pub input_sample_rate: u32,
    pub output_sample_rate: u32,
    pub channels: u16,
    pub sample_format: &'static str,
    pub encoding: &'static str,
    pub chunk_duration_ms: u32,
    pub input_chunk_bytes: usize,
    pub voice: String,
}

impl SessionAudioConfig {
    pub fn from_voice_name(voice_name: impl Into<String>) -> Self {
        let raw = voice_name.into();
        let voice = if raw.trim().is_empty() {
            DEFAULT_VOICE_NAME.to_owned()
        } else {
            raw.trim().to_owned()
        };
        Self {
            input_sample_rate: AUDIO_INPUT_SAMPLE_RATE_HZ,
            output_sample_rate: AUDIO_OUTPUT_SAMPLE_RATE_HZ,
            channels: AUDIO_CHANNELS,
            sample_format: AUDIO_SAMPLE_FORMAT,
            encoding: AUDIO_ENCODING,
            chunk_duration_ms: AUDIO_CHUNK_DURATION_MS,
            input_chunk_bytes: pcm16_chunk_bytes(
                AUDIO_INPUT_SAMPLE_RATE_HZ,
                AUDIO_CHANNELS,
                AUDIO_CHUNK_DURATION_MS,
            ),
            voice,
        }
    }

    pub fn to_wire_json(&self) -> Value {
        json!({
            "input_sample_rate": self.input_sample_rate,
            "output_sample_rate": self.output_sample_rate,
            "channels": self.channels,
            "sample_format": self.sample_format,
            "encoding": self.encoding,
            "chunk_duration_ms": self.chunk_duration_ms,
            "input_chunk_bytes": self.input_chunk_bytes,
        })
    }
}

/// Lean injected configuration struct for Realtime Voice sessions.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct VoiceSessionConfig {
    pub voice_name: String,
    pub vision_stream_interval: Duration,
    pub vision_fresh_threshold: Duration,
    pub vision_max_frame_age: Duration,
    pub sync_interval: Duration,
    pub relay_connect_timeout: Duration,
    pub max_tool_steps_per_turn: u32,
    pub max_react_rounds_per_turn: u32,
    pub max_sequence_steps: usize,
    pub max_sequence_dwell_ms: u64,
    pub max_wait_duration_ms: u64,
    pub max_wait_for_completion: Duration,
    pub max_tool_args_bytes: usize,
    pub vad_commit_timeout: Duration,
    pub io_write_timeout: Duration,
}

impl Default for VoiceSessionConfig {
    fn default() -> Self {
        Self {
            voice_name: DEFAULT_VOICE_NAME.to_owned(),
            vision_stream_interval: Duration::from_millis(1000),
            vision_fresh_threshold: Duration::from_millis(300),
            vision_max_frame_age: Duration::from_nanos(DEFAULT_AI_VISION_MAX_AGE_NS),
            sync_interval: Duration::from_millis(400),
            relay_connect_timeout: Duration::from_millis(2000),
            max_tool_steps_per_turn: 12,
            max_react_rounds_per_turn: 24,
            max_sequence_steps: 12,
            max_sequence_dwell_ms: 2000,
            max_wait_duration_ms: 10_000,
            max_wait_for_completion: Duration::from_millis(15_000),
            max_tool_args_bytes: 16_384,
            vad_commit_timeout: Duration::from_millis(3000),
            io_write_timeout: Duration::from_millis(2000),
        }
    }
}

impl VoiceSessionConfig {
    /// Builds [`VoiceSessionConfig`] with minimal operator environment overrides.
    pub fn from_env() -> Self {
        let mut cfg = Self::default();
        if let Ok(v) = env::var("ONBOARD_VOICE_NAME")
            && !v.trim().is_empty()
        {
            cfg.voice_name = v.trim().to_owned();
        }
        if let Some(ms) = parse_env_u64("ONBOARD_VISION_STREAM_INTERVAL_MS", 100, 30_000) {
            cfg.vision_stream_interval = Duration::from_millis(ms);
        }
        if let Some(steps) = parse_env_u64("ONBOARD_AGENT_MAX_TOOL_STEPS", 1, 64) {
            cfg.max_tool_steps_per_turn = steps as u32;
        }
        if let Some(rounds) = parse_env_u64("ONBOARD_AGENT_MAX_REACT_ROUNDS", 1, 128) {
            cfg.max_react_rounds_per_turn = rounds as u32;
        }
        cfg
    }

    pub fn audio_config(&self) -> SessionAudioConfig {
        SessionAudioConfig::from_voice_name(self.voice_name.clone())
    }
}

fn parse_env_u64(key: &str, min_val: u64, max_val: u64) -> Option<u64> {
    let parsed = env::var(key).ok()?.trim().parse::<u64>().ok()?;
    Some(parsed.clamp(min_val, max_val))
}

static PROCESS_BOOT_NONCE: OnceLock<u64> = OnceLock::new();

pub fn process_boot_nonce_hex() -> String {
    let nonce = *PROCESS_BOOT_NONCE.get_or_init(|| {
        let mut bytes = [0u8; 8];
        if getrandom::fill(&mut bytes).is_ok() {
            let v = u64::from_le_bytes(bytes);
            if v != 0 {
                return v;
            }
        }
        monotonic_ns().wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ u64::from(std::process::id())
    });
    format!("{nonce:016x}")
}

pub fn make_session_subject_id(session_seq: u64) -> String {
    format!("voice-{}-{session_seq}", process_boot_nonce_hex())
}
