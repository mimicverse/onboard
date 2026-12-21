// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Thin Chat-Supervisor spoken summary scheduler, guarded `delegate_robot_task`
//! adjudication, and asynchronous `SafetyExit` settlement envelopes (`voice/supervisor.rs`).

use serde_json::{Value, json};

use crate::{agent::hub::AgentReplyEvent, ports::RobotTopology, tasks::VoiceSkillSummary};

use super::{
    capabilities::{SessionUpdateOptions, ToolCall},
    config::{VoiceSessionConfig, VoiceSessionDeps},
    guard::{ContinuationPlan, VoiceActionKind, VoiceAdmitDecision},
    io_writers::{RelayWriterHandle, WsWriterHandle},
    schema::{build_dynamic_session_update, build_thin_supervisor_session_update},
    state::{CancelSignal, ResponseHandle, VoiceSessionState},
};

pub(super) fn emit_continuation_plan(
    relay: &RelayWriterHandle,
    plan: ContinuationPlan,
) -> (bool, bool) {
    match plan {
        ContinuationPlan::ContinueWithTools => (
            relay.try_send_json(&json!({ "type": "response.create" })),
            true,
        ),
        ContinuationPlan::FinalSummaryOnly => (
            relay.try_send_json(&json!({
                "type": "response.create",
                "response": { "tool_choice": "none" },
            })),
            true,
        ),
        ContinuationPlan::Stop => (true, false),
    }
}

pub(super) fn extract_response_id(ev: &Value) -> Option<&str> {
    ev.get("response")
        .and_then(|r| r.get("id"))
        .or_else(|| ev.get("response_id"))
        .and_then(Value::as_str)
}

pub(super) fn extract_upstream_error_message(ev: &Value) -> String {
    ev.get("error")
        .and_then(|e| e.get("message").or(Some(e)))
        .and_then(|v| v.as_str().map(str::to_owned))
        .unwrap_or_else(|| "Upstream realtime error".into())
}

pub(super) fn project_relay_transcript_event(
    ev_type: &str,
    ev: &Value,
    state: &VoiceSessionState,
) -> Option<Value> {
    match ev_type {
        "conversation.item.input_audio_transcription.completed" => {
            let text = ev.get("transcript").and_then(Value::as_str)?.trim();
            (!text.is_empty()).then(|| json!({ "type": "transcript_user", "text": text }))
        }
        "response.audio_transcript.delta" | "response.text.delta" => {
            let delta = ev.get("delta").and_then(Value::as_str)?;
            if delta.is_empty() {
                return None;
            }
            let rid = ev.get("response_id").and_then(Value::as_str);
            let (verified_rid, epoch) = state.filter_transcript_event(rid)?;
            Some(json!({
                "type": "transcript_assistant_delta",
                "response_id": verified_rid,
                "playback_epoch": epoch,
                "delta": delta,
            }))
        }
        "response.audio_transcript.done" | "response.text.done" => {
            let text = ev
                .get("transcript")
                .or_else(|| ev.get("text"))
                .and_then(Value::as_str)?
                .trim();
            if text.is_empty() {
                return None;
            }
            let rid = ev.get("response_id").and_then(Value::as_str);
            let (verified_rid, epoch) = state.filter_transcript_event(rid)?;
            Some(json!({
                "type": "transcript_assistant",
                "response_id": verified_rid,
                "playback_epoch": epoch,
                "text": text,
            }))
        }
        _ => None,
    }
}

pub(super) fn catalog_generation_diverged(
    deps: &VoiceSessionDeps,
    expected_catalog_generation: u64,
) -> bool {
    let live_cat_gen = deps
        .sampler
        .cached()
        .and_then(|s| deps.sampler.active_release_for(s.boot_id))
        .map(|r| r.catalog_generation)
        .unwrap_or(expected_catalog_generation);
    live_cat_gen != 0
        && expected_catalog_generation != 0
        && live_cat_gen != expected_catalog_generation
}

pub(super) fn parse_browser_text_turn(raw: &str) -> Option<String> {
    let msg: Value = serde_json::from_str(raw).ok()?;
    if msg.get("type").and_then(Value::as_str) != Some("text_turn") {
        return None;
    }
    let text = msg.get("text").and_then(Value::as_str)?.trim();
    (!text.is_empty()).then(|| text.to_owned())
}

pub(super) fn send_user_text_turn_to_relay(relay: &RelayWriterHandle, text: &str) -> bool {
    let item_ev = json!({
        "type": "conversation.item.create",
        "item": {
            "type": "message",
            "role": "user",
            "content": [{ "type": "input_text", "text": text }],
        }
    });
    relay.try_send_json(&item_ev) && relay.try_send_json(&json!({ "type": "response.create" }))
}

pub(super) fn build_session_update_for_mode(
    thin_supervisor_mode: bool,
    skills: &[VoiceSkillSummary],
    topology: &RobotTopology,
    opts: &SessionUpdateOptions,
    config: &VoiceSessionConfig,
) -> Value {
    if thin_supervisor_mode {
        build_thin_supervisor_session_update(opts, config)
    } else {
        build_dynamic_session_update(skills, topology, opts, config)
    }
}

/// Result produced asynchronously by a spawned `SafetyExit` or `EmergencyStop` task so
/// `drain_relay_frames` never blocks waiting on slow Core/HAL RPCs.
pub(super) struct SafetyExitOutcome {
    pub call: ToolCall,
    pub status: &'static str,
    pub payload: Value,
    pub speech_epoch: u64,
    pub is_estop: bool,
}

/// Single serial Realtime `response.create` scheduler preventing concurrent response collisions.
#[derive(Clone, Debug, Default)]
pub(super) enum SpeechScheduler {
    #[default]
    Idle,
    Busy {
        pending: Option<(u64, String)>,
    },
}

impl SpeechScheduler {
    pub fn on_response_created(&mut self) {
        if matches!(self, Self::Idle) {
            *self = Self::Busy { pending: None };
        }
    }

    pub fn clear_pending(&mut self) {
        if let Self::Busy { pending } = self {
            *pending = None;
        }
    }

    pub fn reset_idle(&mut self) {
        *self = Self::Idle;
    }

    pub fn handle_agent_reply(
        &mut self,
        deps: &VoiceSessionDeps,
        state: &VoiceSessionState,
        relay_live: bool,
        ws: &WsWriterHandle,
        relay: &RelayWriterHandle,
        reply: AgentReplyEvent,
    ) -> bool {
        if reply.control_epoch != deps.authority.control_epoch() {
            return true;
        }
        let epoch = state.playback_epoch();
        if !reply.done {
            if !reply.text.is_empty() {
                return ws.try_send_json(&json!({
                    "type": "transcript_assistant_delta",
                    "response_id": reply.turn_id,
                    "reply_seq": reply.reply_seq,
                    "playback_epoch": epoch,
                    "delta": reply.text,
                }));
            }
            return true;
        }
        if !reply.text.trim().is_empty()
            && !ws.try_send_json(&json!({
                "type": "transcript_assistant",
                "response_id": reply.turn_id,
                "reply_seq": reply.reply_seq,
                "playback_epoch": epoch,
                "text": reply.text,
            }))
        {
            return false;
        }
        let speech = reply
            .speech_text
            .as_deref()
            .unwrap_or(&reply.text)
            .trim()
            .to_owned();
        if speech.is_empty() || !relay_live || !deps.media.streams().speaker_enabled {
            return true;
        }
        match self {
            Self::Idle => {
                *self = Self::Busy { pending: None };
                dispatch_speech_summary(relay, &speech)
            }
            Self::Busy { pending } => {
                *pending = Some((reply.control_epoch, speech));
                true
            }
        }
    }

    pub fn on_response_done_no_continuation(
        &mut self,
        deps: &VoiceSessionDeps,
        relay: &RelayWriterHandle,
    ) -> bool {
        let next_speech = match self {
            Self::Busy { pending } => pending.take(),
            Self::Idle => None,
        };
        if let Some((ep, speech)) = next_speech
            && ep == deps.authority.control_epoch()
        {
            *self = Self::Busy { pending: None };
            return dispatch_speech_summary(relay, &speech);
        }
        *self = Self::Idle;
        true
    }
}

fn dispatch_speech_summary(relay: &RelayWriterHandle, speech: &str) -> bool {
    let item_ev = json!({
        "type": "conversation.item.create",
        "item": {
            "type": "message",
            "role": "user",
            "content": [{
                "type": "input_text",
                "text": format!("[Embodied planner update — read concisely to user]: {speech}"),
            }],
        }
    });
    let resp_ev = json!({
        "type": "response.create",
        "response": { "tool_choice": "none" },
    });
    relay.try_send_json(&item_ev) && relay.try_send_json(&resp_ev)
}

/// Guarded Thin Chat-Supervisor delegation: enforces unified [`ResponseHandle`] liveness,
/// response binding, speech epoch, and per-session `VoiceSecurityGuard` adjudication BEFORE enqueuing.
pub(super) fn adjudicate_and_delegate_robot_task(
    deps: &VoiceSessionDeps,
    state: &VoiceSessionState,
    cancel: &CancelSignal,
    call: &ToolCall,
    response: Option<&ResponseHandle>,
    call_speech_epoch: u64,
) -> (&'static str, Value) {
    let rid = call.response_id.as_str();
    let Some(handle) = response else {
        return (
            "rejected",
            json!({ "ok": false, "reason": "response_binding_failed" }),
        );
    };
    if rid.is_empty() || !state.is_response_bound(rid) {
        return (
            "rejected",
            json!({ "ok": false, "reason": "response_binding_failed" }),
        );
    }
    if let Err(reason) = handle.verify_executable(cancel) {
        return ("rejected", json!({ "ok": false, "reason": reason }));
    }
    if call_speech_epoch != state.speech_epoch() {
        return (
            "rejected",
            json!({ "ok": false, "reason": "stale_speech_epoch" }),
        );
    }
    let session_guard = state.guard();
    let admit = session_guard.lock().map(|mut vg| {
        vg.adjudicate_and_consume_step(
            rid,
            &call.call_id,
            VoiceActionKind::ReadOnly,
            deps.config.max_tool_steps_per_turn,
        )
        .0
    });
    match admit {
        Ok(VoiceAdmitDecision::Admit) => {}
        Ok(VoiceAdmitDecision::Reject { reason }) => {
            return ("rejected", json!({ "ok": false, "reason": reason }));
        }
        Err(_) => {
            return (
                "rejected",
                json!({ "ok": false, "reason": "voice_guard_poisoned" }),
            );
        }
    }
    let intent = call
        .args
        .get("intent")
        .and_then(Value::as_str)
        .unwrap_or("")
        .trim();
    match deps.agent_hub.enqueue_user_turn("voice", intent) {
        Ok((turn_id, control_epoch, owner_mode)) => (
            "admitted",
            json!({
                "ok": true,
                "accepted": true,
                "turn_id": turn_id,
                "control_epoch": control_epoch,
                "owner_mode": owner_mode,
            }),
        ),
        Err(reason) => ("rejected", json!({ "ok": false, "reason": reason })),
    }
}
