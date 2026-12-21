// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Pure Voice `ToolOutcomeEnvelope`, contract builders, live-state projection wrappers,
//! and session option refresh helpers (`voice/envelope.rs`).

use std::{
    sync::{Arc, Mutex},
    time::Duration,
};

use onboard_hardware_sdk::clock::monotonic_ns;
use onboard_robot_control_sdk::{MotionMode, MotionPhase, MotionSnapshot};
use serde_json::{Value, json};

use crate::{
    motion::{effective_control_period_ns, project_live_state_summary_with_period},
    tasks::VoiceSkillSummary,
};

use super::{
    capabilities::{
        SessionUpdateOptions, allowed_gimbal_actions, allowed_motor_actions, body_joint_limits_deg,
        format_channels_contract, gimbal_axis_limits_deg,
    },
    config::{VoiceSessionDeps, VoiceStatusTone},
    guard::{VoiceActionKind, VoiceAdmitDecision, VoiceSecurityGuard},
};

/// Core-derived active policy execution identity captured at enqueue time.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct PinnedPolicyExecution {
    pub boot_id: u128,
    pub generation: u64,
    pub skill_id: String,
}

pub const VOICE_CONFIRM_PERIOD_MULT: u64 = 4;
pub const VOICE_CONFIRM_MIN_WINDOW: Duration = Duration::from_millis(120);

pub fn waypoint_dispatch_timeout_for_period_ns(control_period_ns: u64) -> Duration {
    Duration::from_nanos(control_period_ns.saturating_mul(VOICE_CONFIRM_PERIOD_MULT))
        .max(VOICE_CONFIRM_MIN_WINDOW)
}

pub fn waypoint_dispatch_timeout(control_hz: u32) -> Duration {
    waypoint_dispatch_timeout_for_period_ns(effective_control_period_ns(None, control_hz))
}

/// Standard rejected tool outcome payload with cached `live_state`.
pub fn reject_reason(deps: &VoiceSessionDeps, reason: &str) -> (&'static str, Value) {
    (
        "rejected",
        json!({ "ok": false, "reason": reason, "live_state": project_cached_live_state(deps) }),
    )
}

/// Rejected tool outcome payload with optional `reason`, `error`, and `contract`, plus cached `live_state`.
pub fn reject_with_contract(
    deps: &VoiceSessionDeps,
    reason: Option<&str>,
    error: Option<&str>,
    contract: Option<Value>,
) -> (&'static str, Value) {
    let mut obj = serde_json::Map::new();
    obj.insert("ok".into(), json!(false));
    if let Some(r) = reason {
        obj.insert("reason".into(), json!(r));
    }
    if let Some(e) = error {
        obj.insert("error".into(), json!(e));
    }
    if let Some(c) = contract {
        obj.insert("contract".into(), c);
    }
    obj.insert("live_state".into(), project_cached_live_state(deps));
    ("rejected", Value::Object(obj))
}

pub fn current_session_options(deps: &VoiceSessionDeps) -> SessionUpdateOptions {
    let streams = deps.media.streams();
    let ai_vision = streams.ai_vision_allowed();
    let jpeg_supported = ai_vision
        && deps
            .media
            .supports_jpeg_snapshot(deps.resolved_platform_digest());
    let cached = deps.sampler.cached().or_else(|| deps.sampler.refresh());
    let active_skill_id = cached.as_ref().and_then(active_policy_id_from_snapshot);
    SessionUpdateOptions {
        ai_vision_enabled: ai_vision,
        jpeg_snapshot_supported: jpeg_supported,
        speaker_enabled: streams.speaker_enabled,
        active_skill_id,
        available_pose_presets: deps.tasks.available_pose_presets(),
    }
}

pub fn status_event(
    state: Option<&str>,
    tone: VoiceStatusTone,
    message: &str,
    audio: Option<&Value>,
) -> Value {
    let mut obj = serde_json::Map::new();
    obj.insert("type".into(), json!("status"));
    if let Some(st) = state {
        obj.insert("state".into(), json!(st));
    }
    obj.insert("tone".into(), json!(tone.as_str()));
    obj.insert("message".into(), json!(message));
    if let Some(a) = audio {
        obj.insert("audio".into(), a.clone());
    }
    Value::Object(obj)
}

pub fn spawn_async_aec_flush(deps: &VoiceSessionDeps) {
    if !deps.media.is_configured() {
        return;
    }
    let media = Arc::clone(&deps.media);
    let digest = deps.resolved_platform_digest();
    tokio::task::spawn_blocking(move || {
        if media.supports_aec_flush(digest) {
            let outcome = media.flush_playback(digest);
            if !outcome.ok || !outcome.hardware_stopped || !outcome.aec_reference_cleared {
                eprintln!(
                    "robot-app voice: playback flush unconfirmed (ok={}, hw_stopped={}, aec_cleared={}, err={:?})",
                    outcome.ok,
                    outcome.hardware_stopped,
                    outcome.aec_reference_cleared,
                    outcome.error
                );
            }
        }
    });
}

/// Consumes one bounded write step from the session's `VoiceSecurityGuard`.
pub fn consume_ordinary_write_budget(
    guard: &Mutex<VoiceSecurityGuard>,
    max_tool_steps_per_turn: u32,
    response_id: &str,
    call_id: &str,
) -> Result<u32, &'static str> {
    let Ok(mut vg) = guard.lock() else {
        return Err("voice_guard_poisoned");
    };
    let (decision, remaining) = vg.adjudicate_and_consume_step(
        response_id,
        call_id,
        VoiceActionKind::OrdinaryMotionWrite,
        max_tool_steps_per_turn,
    );
    match decision {
        VoiceAdmitDecision::Admit => Ok(remaining),
        VoiceAdmitDecision::Reject { reason } => Err(reason),
    }
}

pub fn project_live_state_for_snapshot(
    deps: &VoiceSessionDeps,
    snap_opt: Option<&MotionSnapshot>,
) -> Value {
    let platform_period_ns = deps
        .sampler
        .cached_platform_info()
        .map(|p| p.control_period_ns);
    project_live_state_summary_with_period(
        deps.topology.as_ref(),
        platform_period_ns,
        snap_opt,
        deps.estop.is_latched_locally(),
        deps.estop.motion_gate(),
        monotonic_ns(),
    )
}

pub fn project_cached_live_state(deps: &VoiceSessionDeps) -> Value {
    let snap = deps.sampler.cached();
    project_live_state_for_snapshot(deps, snap.as_ref())
}

pub fn attach_live_state(payload: &mut Value, deps: &VoiceSessionDeps) {
    if let Some(obj) = payload.as_object_mut() {
        obj.insert("live_state".into(), project_cached_live_state(deps));
    }
}

pub fn active_policy_id_from_snapshot(snap: &MotionSnapshot) -> Option<String> {
    (snap.mode == MotionMode::Policy && snap.phase != MotionPhase::Idle)
        .then(|| snap.active_policy_id.clone())
        .flatten()
}

pub fn cached_active_skill_id(deps: &VoiceSessionDeps) -> Option<String> {
    deps.sampler
        .cached()
        .as_ref()
        .and_then(active_policy_id_from_snapshot)
}

/// Captures Core's live `(boot_id, generation, skill_id)` at Voice tool enqueue time so
/// `skill_set_input` never silently rebinds across generations.
pub fn cached_active_policy_execution(deps: &VoiceSessionDeps) -> Option<PinnedPolicyExecution> {
    let snap = deps.sampler.cached()?;
    if snap.mode != MotionMode::Policy || snap.phase != MotionPhase::Active || snap.generation == 0
    {
        return None;
    }
    let skill_id = snap.active_policy_id?;
    Some(PinnedPolicyExecution {
        boot_id: snap.boot_id,
        generation: snap.generation,
        skill_id,
    })
}

pub fn skill_start_contract(
    voice_skills: &[VoiceSkillSummary],
    skill_id: &str,
    available_pose_presets: &[String],
) -> Value {
    if let Some(s) = voice_skills.iter().find(|s| s.skill_id == skill_id) {
        json!({
            "skill_id": s.skill_id,
            "required_entry_pose": s.entry_pose,
            "stop_behavior": s.stop_behavior.as_str(),
            "execution_model": s.execution_model.as_str(),
            "available_pose_presets": available_pose_presets,
        })
    } else {
        let available_skills: Vec<&str> =
            voice_skills.iter().map(|s| s.skill_id.as_str()).collect();
        json!({
            "skill_id": skill_id,
            "required_entry_pose": Value::Null,
            "stop_behavior": Value::Null,
            "execution_model": Value::Null,
            "available_skills": available_skills,
            "available_pose_presets": available_pose_presets,
        })
    }
}

pub fn skill_input_contract(deps: &VoiceSessionDeps, voice_skills: &[VoiceSkillSummary]) -> Value {
    let active_skill = cached_active_skill_id(deps);
    let channels = active_skill
        .as_deref()
        .and_then(|id| voice_skills.iter().find(|s| s.skill_id == id))
        .map(|s| format_channels_contract(&s.channels))
        .unwrap_or_default();
    json!({ "active_skill": active_skill, "channels": channels })
}

pub fn gimbal_contract(deps: &VoiceSessionDeps) -> Value {
    json!({
        "allowed_actions": allowed_gimbal_actions(),
        "axis_limits_deg": gimbal_axis_limits_deg(&deps.topology),
    })
}

pub fn motor_contract(deps: &VoiceSessionDeps) -> Value {
    json!({
        "allowed_actions": allowed_motor_actions(),
        "joint_limits_deg": body_joint_limits_deg(&deps.topology),
    })
}
