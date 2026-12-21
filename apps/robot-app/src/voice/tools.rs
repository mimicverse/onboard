// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Guarded Realtime Voice tool parsing, settlement, zero-wait `emergency_stop`,
//! transactional `SafetyExit` via shared [`crate::tasks::TaskExecutor::execute_stop_scope`],
//! and sequential tool dispatch with live [`ResponseHandle`] re-validation.

use std::sync::{Arc, Mutex};

use onboard_hardware_sdk::hal_rt::ESTOP_REASON_VOICE;
use onboard_robot_control_sdk::{ControlErrorCode, ControlResponse};
use serde_json::{Value, json};
use tokio::sync::mpsc;

use crate::{
    http_common::control_error_code_str,
    safety::{
        authority::{MotionDomain, StopScope},
        estop::PendingAsyncTrip,
    },
    tasks::{EmergencyStopOrigin, ExitKind, VoiceSkillSummary},
};

#[cfg(feature = "simulation")]
use super::skill_tools::handle_voice_reset_pose;
use super::{
    capabilities::ToolCall,
    config::VoiceSessionDeps,
    direct_tools::{handle_voice_gimbal_control, handle_voice_motor_control},
    guard::{VoiceActionKind, VoiceSecurityGuard},
    io_writers::{RelayWriterHandle, VisionWriteResult, WsWriterHandle},
    skill_tools::{
        handle_read_robot_state, handle_voice_skill_input, handle_voice_skill_start,
        handle_voice_wait,
    },
    state::{
        CancelSignal, PinnedPolicyExecution, ResponseHandle, active_policy_id_from_snapshot,
        cached_active_skill_id, project_cached_live_state,
    },
    supervisor::SafetyExitOutcome,
    vision::{
        AuthorizedVisionFrame, CameraSnapshotSettlement, fetch_camera_snapshot_for_settlement,
    },
};

pub(super) struct ToolWorkerJob {
    pub session_id: u64,
    pub call: ToolCall,
    pub response: Option<Arc<ResponseHandle>>,
    pub pinned_input: Option<PinnedPolicyExecution>,
    pub available_pose_presets: Vec<String>,
    pub speech_epoch: u64,
}

pub(super) struct ToolWorkerOutcome {
    pub call: ToolCall,
    pub result: ToolExecutionResult,
    pub expected_epoch: u64,
    pub speech_epoch: u64,
}

/// Unified asynchronous inbound events delivered back to the Voice WS session loop.
pub(super) enum SessionInbound {
    ToolOutcome(ToolWorkerOutcome),
    SafetyExit(SafetyExitOutcome),
    CameraSnapshot(CameraSnapshotSettlement),
    BackgroundVisionWrite(VisionWriteResult),
}

pub(super) fn send_inbound_nonblocking(tx: &mpsc::Sender<SessionInbound>, msg: SessionInbound) {
    if let Err(mpsc::error::TrySendError::Full(unsent)) = tx.try_send(msg) {
        let tx_c = tx.clone();
        tokio::spawn(async move {
            let _ = tx_c.send(unsent).await;
        });
    }
}

/// Result produced by executing one admitted call in the sequential tool worker.
pub(super) enum ToolExecutionResult {
    Settled {
        status: &'static str,
        payload: Value,
    },
    SettleCameraSnapshot {
        frame: AuthorizedVisionFrame,
        remaining_steps: u32,
    },
}

/// Parses a `response.function_call_arguments.done` (or `response.output_item.done` function_call)
/// event cleanly, rejecting oversized arguments (`> max_args_bytes`) outright.
pub(super) fn parse_tool_call_event(
    ev: &Value,
    active_response_id: Option<&str>,
    max_args_bytes: usize,
) -> Option<Result<ToolCall, (ToolCall, &'static str)>> {
    let ev_type = ev.get("type").and_then(Value::as_str)?;
    let (name, call_id, raw_args, ev_rid) = match ev_type {
        "response.function_call_arguments.done" => (
            ev.get("name").and_then(Value::as_str).unwrap_or("").trim(),
            ev.get("call_id")
                .and_then(Value::as_str)
                .unwrap_or("")
                .trim(),
            ev.get("arguments").and_then(Value::as_str).unwrap_or("{}"),
            ev.get("response_id").and_then(Value::as_str),
        ),
        "response.output_item.done" => {
            let item = ev.get("item")?;
            if item.get("type").and_then(Value::as_str) != Some("function_call") {
                return None;
            }
            if item.get("status").and_then(Value::as_str) == Some("incomplete") {
                return None;
            }
            (
                item.get("name")
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .trim(),
                item.get("call_id")
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .trim(),
                item.get("arguments")
                    .and_then(Value::as_str)
                    .unwrap_or("{}"),
                ev.get("response_id").and_then(Value::as_str),
            )
        }
        _ => return None,
    };

    if name.is_empty() {
        return None;
    }
    let response_id = ev_rid
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .or(active_response_id)
        .unwrap_or("")
        .to_owned();
    let stub = ToolCall {
        response_id,
        call_id: call_id.to_owned(),
        name: name.to_owned(),
        args: Value::Object(Default::default()),
    };

    // `emergency_stop` requires no arguments and always bypasses argument parsing/size limits.
    if name == "emergency_stop" {
        return Some(Ok(stub));
    }
    if call_id.is_empty() {
        return Some(Err((stub, "missing_call_id")));
    }
    if raw_args.len() > max_args_bytes {
        return Some(Err((stub, "tool_args_too_large")));
    }
    let trimmed = raw_args.trim();
    let parsed: Value = if trimmed.is_empty() {
        json!({})
    } else {
        match serde_json::from_str::<Value>(trimmed) {
            Ok(v) if v.is_object() => v,
            _ => return Some(Err((stub, "invalid_tool_arguments"))),
        }
    };
    Some(Ok(ToolCall {
        args: parsed,
        ..stub
    }))
}

pub(super) fn build_tool_action_ws_event(call: &ToolCall) -> Value {
    let seq_len = call
        .args
        .get("sequence")
        .and_then(Value::as_array)
        .map(Vec::len);
    json!({
        "type": "tool_action",
        "response_id": call.response_id,
        "call_id": call.call_id,
        "name": call.name,
        "motion": {
            "kind": call.name,
            "skill_id": call.args.get("skill_id").and_then(Value::as_str),
            "wait_for_completion": call.args.get("wait_for_completion").and_then(Value::as_bool),
            "channels": call.args.get("channels"),
            "action": call.args.get("action").and_then(Value::as_str),
            "targets_deg": call.args.get("targets_deg"),
            "sequence_steps": seq_len,
            "preset_id": call.args.get("preset_id").and_then(Value::as_str),
            "duration_ms": call.args.get("duration_ms").and_then(Value::as_u64),
        },
    })
}

pub(super) fn build_tool_outcome_ws_event(
    call: &ToolCall,
    status_str: &str,
    outcome_payload: &Value,
) -> Value {
    let msg_summary = outcome_payload
        .get("reason")
        .or_else(|| outcome_payload.get("error"))
        .and_then(Value::as_str)
        .unwrap_or(status_str);
    json!({
        "type": "tool_outcome",
        "response_id": call.response_id,
        "call_id": call.call_id,
        "name": call.name,
        "status": status_str,
        "message": msg_summary,
        "result": outcome_payload,
    })
}

pub(super) fn emit_tool_settlement(
    ws: &WsWriterHandle,
    relay: &RelayWriterHandle,
    call: &ToolCall,
    status_str: &str,
    outcome_payload: &Value,
    forward_to_relay: bool,
) -> bool {
    if !ws.try_send_json(&build_tool_outcome_ws_event(
        call,
        status_str,
        outcome_payload,
    )) {
        return false;
    }
    if !forward_to_relay || call.call_id.is_empty() {
        return true;
    }
    relay.try_send_json(&json!({
        "type": "conversation.item.create",
        "item": {
            "type": "function_call_output",
            "call_id": call.call_id,
            "output": serde_json::to_string(outcome_payload).unwrap_or_else(|_| "{}".into()),
        }
    }))
}

/// Synchronously latches hardware-first E-Stop (<10 us), starts backup Core trip,
/// and spawns async HAL receipt settlement off the relay-drain loop.
pub(super) fn latch_and_spawn_estop_settlement(
    deps: &VoiceSessionDeps,
    guard: &Mutex<VoiceSecurityGuard>,
    tx: &mpsc::Sender<SessionInbound>,
    call: ToolCall,
    speech_epoch: u64,
    protocol_conflict: bool,
) {
    let pending = latch_immediate_estop_now(deps, guard, &call);
    let deps_c = deps.clone();
    let tx_c = tx.clone();
    tokio::spawn(async move {
        let (status, payload) = finish_immediate_estop(&deps_c, pending, protocol_conflict).await;
        let _ = tx_c
            .send(SessionInbound::SafetyExit(SafetyExitOutcome {
                call,
                status,
                payload,
                speech_epoch,
                is_estop: true,
            }))
            .await;
    });
}

/// Spawns a non-blocking `SafetyExit` task off the relay-drain loop.
pub(super) fn spawn_safety_exit_settlement(
    deps: &VoiceSessionDeps,
    guard: Arc<Mutex<VoiceSecurityGuard>>,
    tx: &mpsc::Sender<SessionInbound>,
    call: ToolCall,
    speech_epoch: u64,
) {
    let deps_c = deps.clone();
    let tx_c = tx.clone();
    tokio::spawn(async move {
        let (status, payload) = execute_safety_exit_call(&deps_c, &guard, &call).await;
        let _ = tx_c
            .send(SessionInbound::SafetyExit(SafetyExitOutcome {
                call,
                status,
                payload,
                speech_epoch,
                is_estop: false,
            }))
            .await;
    });
}

fn latch_immediate_estop_now(
    deps: &VoiceSessionDeps,
    guard: &Mutex<VoiceSecurityGuard>,
    call: &ToolCall,
) -> PendingAsyncTrip {
    let trip = deps
        .tasks
        .begin_emergency_stop(ESTOP_REASON_VOICE, EmergencyStopOrigin::Voice);
    if let Ok(mut vg) = guard.lock() {
        let _ = vg.adjudicate_and_consume_step(
            &call.response_id,
            &call.call_id,
            VoiceActionKind::EmergencyStop,
            deps.config.max_tool_steps_per_turn,
        );
    }
    trip.pending
}

pub(super) async fn finish_immediate_estop(
    deps: &VoiceSessionDeps,
    pending: PendingAsyncTrip,
    protocol_conflict: bool,
) -> (&'static str, Value) {
    let receipt = pending.wait().await;
    let status_str = if receipt.hal_confirmed {
        "confirmed"
    } else if receipt.dispatched {
        "dispatched"
    } else {
        "requested_unconfirmed"
    };
    let mut outcome_payload = json!({
        "ok": receipt.hal_confirmed || receipt.dispatched,
        "status": status_str,
        "detailed_status": receipt.detailed_status_label(),
        "requested": receipt.requested,
        "dispatched": receipt.dispatched,
        "hal_confirmed": receipt.hal_confirmed,
        "confirmation_unknown": receipt.confirmation_unknown,
        "motion_gate": deps.estop.motion_gate(),
        "trip_id": receipt.trip_id,
        "live_state": project_cached_live_state(deps),
    });
    if protocol_conflict && let Some(obj) = outcome_payload.as_object_mut() {
        obj.insert("protocol_conflict".into(), json!(true));
    }
    (status_str, outcome_payload)
}

/// Executes a priority `SafetyExit` (`stop_motion`, `skill_stop`, `skill_cancel`,
/// `motor_control(release)`, `gimbal_control(stop)`) via unified `TaskExecutor` stop primitives
/// with per-domain versioned unknown-freeze tokens.
pub(super) async fn execute_safety_exit_call(
    deps: &VoiceSessionDeps,
    guard: &Mutex<VoiceSecurityGuard>,
    call: &ToolCall,
) -> (&'static str, Value) {
    let remaining = guard
        .lock()
        .map(|mut vg| {
            vg.adjudicate_and_consume_step(
                &call.response_id,
                &call.call_id,
                VoiceActionKind::SafetyExit,
                deps.config.max_tool_steps_per_turn,
            )
            .1
        })
        .unwrap_or(0);
    match call.name.as_str() {
        "stop_motion" => execute_stop_motion(deps, &call.args, remaining).await,
        "gimbal_control" => execute_gimbal_stop(deps, remaining).await,
        "skill_stop" => execute_body_exit(deps, ExitKind::Stop, remaining).await,
        _ => execute_body_exit(deps, ExitKind::Release, remaining).await,
    }
}

async fn execute_stop_motion(
    deps: &VoiceSessionDeps,
    args: &Value,
    remaining: u32,
) -> (&'static str, Value) {
    let raw_domain = match args.get("domain") {
        None | Some(Value::Null) => None,
        Some(Value::String(s)) => Some(s.as_str()),
        Some(_) => {
            return (
                "rejected",
                json!({
                    "ok": false,
                    "code": "invalid_domain",
                    "error": "stop_motion domain must be one of: body, gimbal, all",
                    "live_state": project_cached_live_state(deps),
                    "remaining_steps": remaining,
                }),
            );
        }
    };
    let scope = match StopScope::parse_optional(raw_domain) {
        Ok(d) => d,
        Err(msg) => {
            return (
                "rejected",
                json!({
                    "ok": false,
                    "code": "invalid_domain",
                    "error": msg,
                    "live_state": project_cached_live_state(deps),
                    "remaining_steps": remaining,
                }),
            );
        }
    };
    let tasks = Arc::clone(&deps.tasks);
    let stop_res =
        tokio::task::spawn_blocking(move || tasks.execute_stop_scope(scope, None, None, false))
            .await;

    let Ok(res) = stop_res else {
        if scope.includes(MotionDomain::Body) {
            deps.authority.mark_domain_unknown(MotionDomain::Body);
        }
        if scope.includes(MotionDomain::Gimbal) {
            deps.authority.mark_domain_unknown(MotionDomain::Gimbal);
        }
        return (
            "rejected",
            json!({
                "ok": false,
                "stopped": false,
                "domain": scope.as_str(),
                "body_status": scope.includes(MotionDomain::Body).then_some("error"),
                "body_stopped": scope.includes(MotionDomain::Body).then_some(false),
                "gimbal_status": scope.includes(MotionDomain::Gimbal).then_some("error"),
                "gimbal_stopped": scope.includes(MotionDomain::Gimbal).then_some(false),
                "error": "stop task aborted unexpectedly",
                "live_state": project_cached_live_state(deps),
                "remaining_steps": remaining,
            }),
        );
    };

    let admitted = res.all_admitted();
    let stopped = res.all_confirmed_stopped();
    let mut errors = serde_json::Map::new();
    if let Some(e) = res.body.as_ref().and_then(|b| b.error.as_deref()) {
        errors.insert("body".into(), json!(e));
    }
    if let Some(e) = res.gimbal.as_ref().and_then(|g| g.error.as_deref()) {
        errors.insert("gimbal".into(), json!(e));
    }
    let live_state = project_cached_live_state(deps);
    let mut payload = json!({
        "ok": admitted,
        "stopped": stopped,
        "domain": scope.as_str(),
        "body_status": res.body.as_ref().map(|b| b.outcome.voice_status()),
        "body_stopped": res.body.as_ref().map(|b| b.outcome.is_confirmed_stopped()),
        "gimbal_status": res.gimbal.as_ref().map(|g| g.outcome.voice_status()),
        "gimbal_stopped": res.gimbal.as_ref().map(|g| g.outcome.is_confirmed_stopped()),
        "live_state": live_state,
        "remaining_steps": remaining,
    });
    if !errors.is_empty()
        && let Some(obj) = payload.as_object_mut()
    {
        obj.insert("errors".into(), Value::Object(errors));
    }
    (if admitted { "admitted" } else { "rejected" }, payload)
}

async fn execute_gimbal_stop(deps: &VoiceSessionDeps, remaining: u32) -> (&'static str, Value) {
    let tasks = Arc::clone(&deps.tasks);
    let tx_res =
        tokio::task::spawn_blocking(move || tasks.execute_gimbal_stop_transaction(None, false))
            .await;
    let tx = match tx_res {
        Ok(t) => t,
        Err(e) => {
            deps.authority.mark_domain_unknown(MotionDomain::Gimbal);
            return (
                "rejected",
                json!({
                    "ok": false,
                    "code": "join_error",
                    "gimbal_status": "error",
                    "gimbal_stopped": false,
                    "error": e.to_string(),
                    "live_state": project_cached_live_state(deps),
                    "remaining_steps": remaining,
                }),
            );
        }
    };
    let live_state = project_cached_live_state(deps);
    let status = tx.outcome.voice_status();
    let admitted = tx.outcome.is_admitted();
    let stopped = tx.outcome.is_confirmed_stopped();
    match tx.raw_response {
        Some(ControlResponse::Rejected { code, message, .. }) => (
            "rejected",
            json!({
                "ok": false,
                "code": control_error_code_str(code),
                "gimbal_status": status,
                "gimbal_stopped": false,
                "error": message,
                "live_state": live_state,
                "remaining_steps": remaining,
            }),
        ),
        Some(_) if admitted => (
            "admitted",
            json!({
                "ok": true,
                "action": "stop",
                "gimbal_status": status,
                "gimbal_stopped": stopped,
                "live_state": live_state,
                "remaining_steps": remaining,
            }),
        ),
        _ => (
            "rejected",
            json!({
                "ok": false,
                "code": tx.code,
                "gimbal_status": status,
                "gimbal_stopped": false,
                "error": tx.error,
                "live_state": live_state,
                "remaining_steps": remaining,
            }),
        ),
    }
}

async fn execute_body_exit(
    deps: &VoiceSessionDeps,
    kind: ExitKind,
    remaining: u32,
) -> (&'static str, Value) {
    let tasks = Arc::clone(&deps.tasks);
    let tx_res = tokio::task::spawn_blocking(move || {
        tasks.execute_body_stop_transaction(kind, None, None, false)
    })
    .await;
    let tx = match tx_res {
        Ok(t) => t,
        Err(e) => {
            deps.authority.mark_domain_unknown(MotionDomain::Body);
            return (
                "rejected",
                json!({
                    "ok": false,
                    "body_status": "error",
                    "body_stopped": false,
                    "error": e.to_string(),
                    "live_state": project_cached_live_state(deps),
                    "remaining_steps": remaining,
                }),
            );
        }
    };
    let live_state = project_cached_live_state(deps);
    let status = tx.outcome.voice_status();
    let admitted = tx.outcome.is_admitted();
    let stopped = tx.outcome.is_confirmed_stopped();
    match tx.raw_response {
        Some(ControlResponse::Rejected {
            code: ControlErrorCode::StopNotAuthorized,
            message,
            ..
        }) if kind == ExitKind::Stop => {
            let active_skill = tx
                .post_stop_snapshot
                .as_ref()
                .and_then(active_policy_id_from_snapshot)
                .or_else(|| cached_active_skill_id(deps));
            let iface = active_skill
                .as_deref()
                .and_then(|id| deps.tasks.skill_interface_summary(id));
            let stop_behavior = iface.as_ref().map(|i| i.stop_behavior.as_str());
            let execution_model = iface.as_ref().map(|i| i.execution_model.as_str());
            (
                "rejected",
                json!({
                    "ok": false,
                    "code": "stop_not_authorized",
                    "body_status": "rejected",
                    "body_stopped": false,
                    "error": message,
                    "contract": {
                        "active_skill": active_skill,
                        "execution_model": execution_model,
                        "stop_behavior": stop_behavior,
                    },
                    "live_state": live_state,
                    "remaining_steps": remaining,
                }),
            )
        }
        Some(ControlResponse::Rejected { code, message, .. }) => (
            "rejected",
            json!({
                "ok": false,
                "code": control_error_code_str(code),
                "body_status": status,
                "body_stopped": false,
                "error": message,
                "live_state": live_state,
                "remaining_steps": remaining,
            }),
        ),
        Some(_) if admitted => (
            "admitted",
            json!({
                "ok": true,
                "body_status": status,
                "body_stopped": stopped,
                "live_state": live_state,
                "remaining_steps": remaining,
            }),
        ),
        _ => (
            "rejected",
            json!({
                "ok": false,
                "body_status": status,
                "body_stopped": false,
                "error": tx.error,
                "live_state": live_state,
                "remaining_steps": remaining,
            }),
        ),
    }
}

/// Executes one admitted ordinary or read-only tool call in the sequential worker,
/// re-validating live [`ResponseHandle`] binding & cancellation immediately prior to execution.
#[allow(clippy::too_many_arguments)]
pub(super) async fn execute_single_admitted_call(
    deps: &VoiceSessionDeps,
    guard: &Mutex<VoiceSecurityGuard>,
    session_id: u64,
    voice_skills: &[VoiceSkillSummary],
    available_pose_presets: &[String],
    response: Option<&ResponseHandle>,
    call: &ToolCall,
    pinned_input: Option<PinnedPolicyExecution>,
    cancel: &CancelSignal,
) -> ToolExecutionResult {
    let Some(handle) = response else {
        return ToolExecutionResult::Settled {
            status: "rejected",
            payload: json!({
                "ok": false,
                "reason": "response_binding_failed",
                "live_state": project_cached_live_state(deps),
            }),
        };
    };
    if let Err(reason) = handle.verify_executable(cancel) {
        return ToolExecutionResult::Settled {
            status: "rejected",
            payload: json!({
                "ok": false,
                "reason": reason,
                "live_state": project_cached_live_state(deps),
            }),
        };
    }
    if call.name == "camera_snapshot" {
        return match fetch_camera_snapshot_for_settlement(
            deps,
            guard,
            &call.response_id,
            &call.call_id,
            handle.frozen_cancel_epoch,
        )
        .await
        {
            Ok((frame, remaining_steps)) => ToolExecutionResult::SettleCameraSnapshot {
                frame,
                remaining_steps,
            },
            Err(payload) => ToolExecutionResult::Settled {
                status: "rejected",
                payload,
            },
        };
    }
    let (status, payload) = match call.name.as_str() {
        "read_robot_state" => handle_read_robot_state(deps, guard, voice_skills, call).await,
        "wait" => handle_voice_wait(deps, guard, call, handle, cancel).await,
        "skill_start" => {
            handle_voice_skill_start(
                deps,
                guard,
                session_id,
                voice_skills,
                available_pose_presets,
                call,
                handle,
                cancel,
            )
            .await
        }
        "skill_set_input" => {
            handle_voice_skill_input(
                deps,
                guard,
                session_id,
                voice_skills,
                call,
                pinned_input,
                handle,
                cancel,
            )
            .await
        }
        "gimbal_control" => {
            handle_voice_gimbal_control(deps, guard, session_id, call, handle, cancel).await
        }
        "motor_control" => {
            handle_voice_motor_control(deps, guard, session_id, call, handle, cancel).await
        }
        #[cfg(feature = "simulation")]
        "reset_pose" => {
            handle_voice_reset_pose(deps, guard, session_id, call, handle, cancel).await
        }
        _ => ("rejected", json!({ "ok": false, "reason": "unknown_tool" })),
    };
    ToolExecutionResult::Settled { status, payload }
}
