// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Layer 3.5 Realtime Voice domain (zero-hardcode SSOT declarative capability
//! registry, unified response lifecycle state, typed permits, wire-confirmed vision sync,
//! tagged-only playback gating, and Qwen3.8 Omni Realtime bridge).

pub mod av_sync;
pub mod capabilities;
pub mod config;
mod direct_tools;
mod envelope;
pub mod guard;
mod io_writers;
pub mod schema;
mod session;
mod skill_tools;
pub mod state;
mod supervisor;
pub mod tools;
mod vision;
pub mod ws;

pub use av_sync::{
    AudioBufferState, AudioVisionSyncStateMachine, UpstreamRealtimeError, VisionPushPlan,
    classify_upstream_realtime_error, is_append_image_before_audio_error, is_frame_fresh,
};
pub use capabilities::{
    SessionUpdateOptions, ToolCall, ToolClass, classify_tool_call, compile_voice_tools,
};
pub use config::{
    SessionAudioConfig, VoiceSessionConfig, VoiceSessionDeps, VoiceStatusTone,
    make_session_subject_id, process_boot_nonce_hex,
};
pub use guard::{
    ContinuationPlan, ResponseBinding, TurnKey, VoiceActionKind, VoiceAdmitDecision,
    VoiceSecurityGuard,
};
pub use schema::{
    build_dynamic_instructions, build_dynamic_session_update, build_thin_supervisor_session_update,
};
pub use state::{
    CancelGuard, CancelSignal, PinnedPolicyExecution, ResponseHandle, VOICE_CONFIRM_MIN_WINDOW,
    VOICE_CONFIRM_PERIOD_MULT, VoiceSessionState, waypoint_dispatch_timeout_for_period_ns,
};
pub use vision::encode_vision_append_event;
pub use ws::run_voice_ws_session;
