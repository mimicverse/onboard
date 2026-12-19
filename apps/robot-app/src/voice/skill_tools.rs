// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Guarded voice skill lifecycle and state/sensing tools (`skill_start`, `skill_set_input`,
//! `read_robot_state`, `wait`, `reset_pose`) enforced via typed [`MotionWritePermit`],
//! strict enqueue-time `(boot_id, generation, skill_id)` binding,
//! and explicit [`SkillStartOutcome`].

use std::{
    collections::BTreeMap,
    sync::{Arc, Mutex},
    time::{Duration, Instant},
};

use http::StatusCode;
use onboard_hardware_sdk::clock::monotonic_ns;
use onboard_robot_control_sdk::{
    ControlResponse, MotionMode, MotionPhase, MotionSnapshot, TerminationReason,
};
use serde_json::{Value, json};

use crate::{
    http_common::control_error_code_str,
    motion::{
        compute_staleness_with_period, project_body_state_with_period, serialize_enum_snake_case,
    },
    safety::authority::{DEFAULT_CONTINUOUS_DEADMAN_TTL_MS, MotionDomain, MotionWritePermit},
    tasks::{
        CompensatedReleaseOutcome, SceneFailurePolicy, SkillInputTarget, TaskError,
        VoiceSkillSummary,
    },
};

use super::{
    capabilities::{ToolCall, format_channels_contract},
    config::VoiceSessionDeps,
    guard::{VoiceActionKind, VoiceAdmitDecision, VoiceSecurityGuard},
    state::{
        CancelSignal, PinnedPolicyExecution, ResponseHandle, attach_live_state, check_preemption,
        preemptible_dwell, project_cached_live_state, project_live_state_for_snapshot,
        reject_reason, reject_with_contract, run_voice_motion_write, skill_input_contract,
        skill_start_contract,
    },
};

const COMPLETION_POLL_SLICE: Duration = Duration::from_millis(25);

#[derive(Clone, Debug, Eq, PartialEq)]
struct StartedExecution {
    boot_id: u128,
    generation: u64,
    skill_id: String,
}

fn consume_read_only_step(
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
        VoiceActionKind::ReadOnly,
        max_tool_steps_per_turn,
    );
    match decision {
        VoiceAdmitDecision::Admit => Ok(remaining),
        VoiceAdmitDecision::Reject { reason } => Err(reason),
    }
}

/// Validates, freezes, starts, and optionally waits for completion of an approved skill.
#[allow(clippy::too_many_arguments)]
pub(super) async fn handle_voice_skill_start(
    deps: &VoiceSessionDeps,
    guard: &Mutex<VoiceSecurityGuard>,
    session_id: u64,
    voice_skills: &[VoiceSkillSummary],
    available_pose_presets: &[String],
    call: &ToolCall,
    response: &ResponseHandle,
    cancel: &CancelSignal,
) -> (&'static str, Value) {
    let skill_id = call
        .args
        .get("skill_id")
        .and_then(Value::as_str)
        .unwrap_or("")
        .to_owned();
    let skill_id_ref = skill_id.as_str();
    let reject_start = |code: Option<&str>, msg: Option<&str>| {
        reject_with_contract(
            deps,
            code,
            msg,
            Some(skill_start_contract(
                voice_skills,
                skill_id_ref,
                available_pose_presets,
            )),
        )
    };
    run_voice_motion_write(
        deps,
        guard,
        session_id,
        MotionDomain::Body,
        &call.response_id,
        &call.call_id,
        response,
        cancel,
        || {
            Some(skill_start_contract(
                voice_skills,
                skill_id_ref,
                available_pose_presets,
            ))
        },
        || async {
            let Some(summary) = voice_skills.iter().find(|s| s.skill_id == skill_id_ref) else {
                return Err(reject_start(Some("skill_not_voice_visible"), None));
            };
            if !summary.automated_start_allowed() {
                return Err(reject_start(
                    Some("skill_model_not_allowed"),
                    Some("skill execution_model is not allowed for voice start"),
                ));
            }
            let is_finite = deps.tasks.skill_is_finite_program(skill_id_ref);
            let wait_for_completion = call
                .args
                .get("wait_for_completion")
                .and_then(Value::as_bool)
                .unwrap_or(is_finite);

            let tasks_for_freeze = Arc::clone(&deps.tasks);
            let sid_freeze = skill_id_ref.to_owned();
            let mut frozen_launch = match tokio::task::spawn_blocking(move || {
                tasks_for_freeze.freeze_skill_start_at_ingress(&sid_freeze)
            })
            .await
            {
                Ok(Ok(l)) => l,
                Ok(Err(err)) => return Err(reject_start(err.code(), Some(err.message()))),
                Err(e) => return Err(reject_start(None, Some(&e.to_string()))),
            };
            if summary.requires_deadman_lease() {
                frozen_launch.spec.deadman_ttl_ms = Some(DEFAULT_CONTINUOUS_DEADMAN_TTL_MS);
            }
            Ok((summary, wait_for_completion, frozen_launch))
        },
        |(summary, wait_for_completion, frozen_launch), permit, remaining_steps| async move {
            let tasks = Arc::clone(&deps.tasks);
            let start_permit = permit.clone();
            let res = tokio::task::spawn_blocking(move || {
                tasks.execute_frozen_skill_start(
                    frozen_launch,
                    &start_permit,
                    SceneFailurePolicy::WarnAndContinue,
                    true,
                )
            })
            .await
            .unwrap_or_else(|e| {
                Err(TaskError::Status(
                    StatusCode::INTERNAL_SERVER_ERROR,
                    e.to_string(),
                ))
            });

            let start_outcome = match res {
                Ok(o) => o,
                Err(err) => {
                    let mut rej = json!({
                        "ok": false,
                        "error": err.message(),
                        "contract": skill_start_contract(voice_skills, skill_id_ref, available_pose_presets),
                        "live_state": project_cached_live_state(deps),
                        "remaining_steps": remaining_steps,
                    });
                    if let Some(code) = err.code()
                        && let Some(obj) = rej.as_object_mut()
                    {
                        obj.insert("code".into(), json!(code));
                    }
                    return ("rejected", rej);
                }
            };

            let mut payload = start_outcome.to_json();
            if start_outcome.superseded_after_accept {
                if let Some(obj) = payload.as_object_mut() {
                    obj.insert("ok".into(), json!(false));
                    let code = if start_outcome
                        .compensation
                        .as_ref()
                        .is_some_and(CompensatedReleaseOutcome::is_unknown)
                    {
                        "superseded_compensation_indeterminate"
                    } else {
                        "superseded_during_launch"
                    };
                    obj.insert("code".into(), json!(code));
                    obj.insert("remaining_steps".into(), json!(remaining_steps));
                }
                attach_live_state(&mut payload, deps);
                return ("rejected", payload);
            }
            if wait_for_completion {
                let expected = StartedExecution {
                    boot_id: start_outcome.boot_id,
                    generation: start_outcome.generation,
                    skill_id: skill_id_ref.to_owned(),
                };
                let wait_outcome =
                    wait_for_skill_completion(deps, &expected, &permit, response, cancel).await;
                if let (Some(obj), Some(wobj)) =
                    (payload.as_object_mut(), wait_outcome.as_object())
                {
                    for (k, v) in wobj {
                        obj.insert(k.clone(), v.clone());
                    }
                    if obj.get("completed").and_then(Value::as_bool) == Some(true)
                        && let Some(recv) = summary.receiver_skill_id.as_deref()
                    {
                        obj.insert("receiver_skill_id".into(), json!(recv));
                    }
                }
            }

            if let Some(obj) = payload.as_object_mut() {
                if !summary.channels.is_empty() {
                    obj.insert(
                        "channels".into(),
                        json!(format_channels_contract(&summary.channels)),
                    );
                }
                obj.insert("remaining_steps".into(), json!(remaining_steps));
            }
            attach_live_state(&mut payload, deps);
            ("admitted", payload)
        },
    )
    .await
}

fn is_matching_execution(snap: &MotionSnapshot, expected: &StartedExecution) -> bool {
    snap.boot_id == expected.boot_id
        && expected.generation != 0
        && snap.generation == expected.generation
        && snap.active_policy_id.as_deref() == Some(expected.skill_id.as_str())
}

fn build_wait_timeout_outcome(
    deps: &VoiceSessionDeps,
    expected: &StartedExecution,
    latest_snap: Option<&MotionSnapshot>,
) -> Value {
    let cached = latest_snap
        .is_none()
        .then(|| deps.sampler.cached())
        .flatten();
    let period_ns = deps
        .sampler
        .effective_control_period_ns(deps.topology.control_hz);
    let fresh_matching = latest_snap.or(cached.as_ref()).filter(|snap| {
        is_matching_execution(snap, expected)
            && !compute_staleness_with_period(period_ns, snap, monotonic_ns()).0
    });
    match fresh_matching {
        Some(snap) => json!({
            "completed": false,
            "timed_out": true,
            "phase": serialize_enum_snake_case(snap.phase),
            "mode": serialize_enum_snake_case(snap.mode),
            "termination_reason": serialize_enum_snake_case(snap.termination_reason),
        }),
        None => json!({
            "completed": false,
            "timed_out": true,
            "phase": "unknown",
            "termination_reason": "unknown",
        }),
    }
}

async fn wait_for_skill_completion(
    deps: &VoiceSessionDeps,
    expected: &StartedExecution,
    permit: &MotionWritePermit,
    response: &ResponseHandle,
    cancel: &CancelSignal,
) -> Value {
    let deadline = Instant::now() + deps.config.max_wait_for_completion;
    let mut last_snap: Option<MotionSnapshot> = None;
    loop {
        let notified = cancel.notified();
        tokio::pin!(notified);
        notified.as_mut().enable();
        if let Err(reason) = check_preemption(deps, Some(permit), None, response, cancel) {
            return json!({ "completed": false, "preempted": true, "reason": reason });
        }
        let now = Instant::now();
        if now >= deadline {
            return build_wait_timeout_outcome(deps, expected, last_snap.as_ref());
        }
        let remaining = deadline.saturating_duration_since(now);
        let sampler = Arc::clone(&deps.sampler);
        let refresh_res = tokio::select! {
            biased;
            _ = &mut notified => {
                if let Err(reason) = check_preemption(deps, Some(permit), None, response, cancel) {
                    return json!({ "completed": false, "preempted": true, "reason": reason });
                }
                continue;
            }
            res = tokio::time::timeout(remaining, tokio::task::spawn_blocking(move || sampler.refresh())) => res,
        };
        let snap_opt = match refresh_res {
            Ok(Ok(s)) => s,
            Ok(Err(_)) => None,
            Err(_) => return build_wait_timeout_outcome(deps, expected, last_snap.as_ref()),
        };
        if let Err(reason) = check_preemption(deps, None, None, response, cancel) {
            return json!({ "completed": false, "preempted": true, "reason": reason });
        }
        if let Some(snap) = snap_opt {
            if !is_matching_execution(&snap, expected) {
                return json!({
                    "completed": false,
                    "superseded": true,
                    "reason": "execution_superseded",
                    "phase": serialize_enum_snake_case(snap.phase),
                    "mode": serialize_enum_snake_case(snap.mode),
                    "active_skill": snap.active_policy_id,
                    "termination_reason": serialize_enum_snake_case(snap.termination_reason),
                });
            }
            if let Err(reason) = deps.authority.verify_permit(permit) {
                return json!({ "completed": false, "preempted": true, "reason": reason });
            }
            if !(snap.mode == MotionMode::Policy && snap.phase == MotionPhase::Active) {
                let completed = snap.phase == MotionPhase::Completed
                    && snap.termination_reason == TerminationReason::Completed;
                return json!({
                    "completed": completed,
                    "phase": serialize_enum_snake_case(snap.phase),
                    "mode": serialize_enum_snake_case(snap.mode),
                    "active_skill": snap.active_policy_id,
                    "termination_reason": serialize_enum_snake_case(snap.termination_reason),
                });
            }
            last_snap = Some(snap);
        } else if let Err(reason) = deps.authority.verify_permit(permit) {
            return json!({ "completed": false, "preempted": true, "reason": reason });
        }

        let after = Instant::now();
        if after >= deadline {
            return build_wait_timeout_outcome(deps, expected, last_snap.as_ref());
        }
        let sleep_step = (deadline - after).min(COMPLETION_POLL_SLICE);
        let notified2 = cancel.notified();
        tokio::pin!(notified2);
        notified2.as_mut().enable();
        if let Err(reason) = check_preemption(deps, Some(permit), None, response, cancel) {
            return json!({ "completed": false, "preempted": true, "reason": reason });
        }
        tokio::select! {
            biased;
            _ = &mut notified2 => {}
            _ = tokio::time::sleep(sleep_step) => {}
        }
    }
}

/// Validates and executes live `skill_set_input` strictly bound to enqueue-time
/// `(boot_id, generation, skill_id)` via typed [`MotionWritePermit`].
#[allow(clippy::too_many_arguments)]
pub(super) async fn handle_voice_skill_input(
    deps: &VoiceSessionDeps,
    guard: &Mutex<VoiceSecurityGuard>,
    session_id: u64,
    voice_skills: &[VoiceSkillSummary],
    call: &ToolCall,
    pinned_input: Option<PinnedPolicyExecution>,
    response: &ResponseHandle,
    cancel: &CancelSignal,
) -> (&'static str, Value) {
    let reject_input = |code: Option<&str>, msg: Option<&str>| {
        reject_with_contract(
            deps,
            code,
            msg,
            Some(skill_input_contract(deps, voice_skills)),
        )
    };
    run_voice_motion_write(
        deps,
        guard,
        session_id,
        MotionDomain::Body,
        &call.response_id,
        &call.call_id,
        response,
        cancel,
        || Some(skill_input_contract(deps, voice_skills)),
        || async {
            let Some(ch_obj) = call.args.get("channels").and_then(Value::as_object) else {
                return Err(reject_input(Some("missing_channels"), None));
            };
            if ch_obj.is_empty() {
                return Err(reject_input(Some("empty_channels"), None));
            }
            let mut channels = BTreeMap::new();
            for (k, v) in ch_obj {
                let Some(ticks) = v.as_i64() else {
                    return Err(reject_input(Some("channel_ticks_must_be_integer"), None));
                };
                channels.insert(k.clone(), ticks);
            }
            // Strict enqueue-time binding: never silently bind onto a later start.
            let Some(pinned) = pinned_input else {
                return Err(reject_input(
                    Some("skill_not_active"),
                    Some("no active policy skill was bound when skill_set_input was enqueued"),
                ));
            };
            let target = SkillInputTarget::Pinned {
                boot_id: Some(pinned.boot_id),
                generation: pinned.generation,
                skill_id: Some(pinned.skill_id),
            };
            let tasks = Arc::clone(&deps.tasks);
            match tokio::task::spawn_blocking(move || tasks.prepare_skill_input(&channels, &target))
                .await
            {
                Ok(Ok(prepared)) => Ok(prepared),
                Ok(Err(err)) => Err((
                    "rejected",
                    json!({
                        "ok": false,
                        "code": err.code().unwrap_or("skill_input_rejected"),
                        "error": err.message(),
                        "contract": skill_input_contract(deps, voice_skills),
                        "live_state": project_cached_live_state(deps),
                    }),
                )),
                Err(e) => Err(reject_input(Some("join_error"), Some(&e.to_string()))),
            }
        },
        |(snap, input), permit, remaining_steps| async move {
            let tasks = Arc::clone(&deps.tasks);
            let res = tokio::task::spawn_blocking(move || {
                tasks.submit_validated_skill_input(&snap, input, &permit)
            })
            .await
            .unwrap_or_else(|e| {
                Err(TaskError::coded(
                    StatusCode::INTERNAL_SERVER_ERROR,
                    "join_error",
                    e.to_string(),
                ))
            });
            match res {
                Ok(ControlResponse::Rejected { code, message, .. }) => (
                    "rejected",
                    json!({
                        "ok": false,
                        "code": control_error_code_str(code),
                        "error": message,
                        "contract": skill_input_contract(deps, voice_skills),
                        "live_state": project_cached_live_state(deps),
                        "remaining_steps": remaining_steps,
                    }),
                ),
                Ok(_) => (
                    "admitted",
                    json!({
                        "ok": true,
                        "live_state": project_cached_live_state(deps),
                        "remaining_steps": remaining_steps,
                    }),
                ),
                Err(err) => (
                    "rejected",
                    json!({
                        "ok": false,
                        "code": err.code().unwrap_or("skill_input_rejected"),
                        "error": err.message(),
                        "contract": skill_input_contract(deps, voice_skills),
                        "live_state": project_cached_live_state(deps),
                        "remaining_steps": remaining_steps,
                    }),
                ),
            }
        },
    )
    .await
}

/// Executes read-only `read_robot_state` returning full telemetry in degrees + capabilities.
pub(super) async fn handle_read_robot_state(
    deps: &VoiceSessionDeps,
    guard: &Mutex<VoiceSecurityGuard>,
    voice_skills: &[VoiceSkillSummary],
    call: &ToolCall,
) -> (&'static str, Value) {
    let remaining_steps = match consume_read_only_step(
        guard,
        deps.config.max_tool_steps_per_turn,
        &call.response_id,
        &call.call_id,
    ) {
        Ok(rem) => rem,
        Err(reason) => return reject_reason(deps, reason),
    };
    let sampler = Arc::clone(&deps.sampler);
    let media = Arc::clone(&deps.media);
    let tasks = Arc::clone(&deps.tasks);
    let (snap_opt, health_opt, available_pose_presets) = tokio::task::spawn_blocking(move || {
        (
            sampler.refresh(),
            media.latest_health(),
            tasks.available_pose_presets(),
        )
    })
    .await
    .unwrap_or((None, None, Vec::new()));
    let platform_period_ns = deps
        .sampler
        .cached_platform_info()
        .map(|p| p.control_period_ns);
    let mut snapshot = project_body_state_with_period(
        deps.topology.as_ref(),
        platform_period_ns,
        snap_opt.as_ref(),
        health_opt.as_ref(),
        deps.estop.is_latched_locally(),
        deps.estop.motion_gate(),
        monotonic_ns(),
    );
    let skills_json: Vec<Value> = voice_skills
        .iter()
        .map(|s| {
            json!({
                "skill_id": s.skill_id,
                "display_name": s.display_name,
                "description": s.description,
                "execution_model": s.execution_model.as_str(),
                "stop_behavior": s.stop_behavior.as_str(),
                "entry_pose": s.entry_pose,
                "receiver_skill_id": s.receiver_skill_id,
                "channels": format_channels_contract(&s.channels),
            })
        })
        .collect();
    if let Some(obj) = snapshot.as_object_mut() {
        obj.insert(
            "capabilities".into(),
            json!({
                "skills": skills_json,
                "available_pose_presets": available_pose_presets,
                "media_streams": deps.media.streams(),
            }),
        );
    }
    (
        "admitted",
        json!({
            "ok": true,
            "snapshot": snapshot,
            "remaining_steps": remaining_steps,
        }),
    )
}

/// Preemptible `wait(duration_ms)` returning fresh `live_state` (read-only, zero write steps).
pub(super) async fn handle_voice_wait(
    deps: &VoiceSessionDeps,
    guard: &Mutex<VoiceSecurityGuard>,
    call: &ToolCall,
    response: &ResponseHandle,
    cancel: &CancelSignal,
) -> (&'static str, Value) {
    let Some(duration_ms) = call.args.get("duration_ms").and_then(Value::as_u64) else {
        return reject_with_contract(
            deps,
            Some("missing_or_invalid_duration_ms"),
            None,
            Some(json!({ "max_wait_duration_ms": deps.config.max_wait_duration_ms })),
        );
    };
    if duration_ms > deps.config.max_wait_duration_ms {
        return reject_with_contract(
            deps,
            Some("duration_ms_exceeds_limit"),
            None,
            Some(json!({ "max_wait_duration_ms": deps.config.max_wait_duration_ms })),
        );
    }
    let remaining_steps = match consume_read_only_step(
        guard,
        deps.config.max_tool_steps_per_turn,
        &call.response_id,
        &call.call_id,
    ) {
        Ok(rem) => rem,
        Err(reason) => return reject_reason(deps, reason),
    };
    let started_control_epoch = deps.authority.control_epoch();
    let started = Instant::now();
    if let Err(reason) = preemptible_dwell(
        deps,
        duration_ms,
        None,
        Some(started_control_epoch),
        response,
        cancel,
    )
    .await
    {
        return (
            "rejected",
            json!({
                "ok": false,
                "preempted": true,
                "reason": reason,
                "elapsed_ms": started.elapsed().as_millis() as u64,
                "live_state": project_cached_live_state(deps),
                "remaining_steps": remaining_steps,
            }),
        );
    }
    let sampler = Arc::clone(&deps.sampler);
    let fresh = tokio::task::spawn_blocking(move || sampler.refresh())
        .await
        .ok()
        .flatten();
    (
        "admitted",
        json!({
            "ok": true,
            "elapsed_ms": started.elapsed().as_millis() as u64,
            "live_state": project_live_state_for_snapshot(deps, fresh.as_ref()),
            "remaining_steps": remaining_steps,
        }),
    )
}

/// Neutral `reset_pose` available strictly when `feature = "simulation"` and
/// `available_pose_presets()` is non-empty.
#[cfg(feature = "simulation")]
pub(super) async fn handle_voice_reset_pose(
    deps: &VoiceSessionDeps,
    guard: &Mutex<VoiceSecurityGuard>,
    session_id: u64,
    call: &ToolCall,
    response: &ResponseHandle,
    cancel: &CancelSignal,
) -> (&'static str, Value) {
    run_voice_motion_write(
        deps,
        guard,
        session_id,
        MotionDomain::Body,
        &call.response_id,
        &call.call_id,
        response,
        cancel,
        || None,
        || async {
            let tasks_for_presets = Arc::clone(&deps.tasks);
            let presets =
                tokio::task::spawn_blocking(move || tasks_for_presets.available_pose_presets())
                    .await
                    .unwrap_or_default();
            if presets.is_empty() {
                return Err(reject_with_contract(
                    deps,
                    Some("pose_reset_unavailable"),
                    None,
                    Some(json!({ "available_pose_presets": [] })),
                ));
            }
            let preset_id = call
                .args
                .get("preset_id")
                .and_then(Value::as_str)
                .unwrap_or("")
                .trim()
                .to_owned();
            if preset_id.is_empty() || !presets.iter().any(|p| p == &preset_id) {
                return Err(reject_with_contract(
                    deps,
                    Some("invalid_pose_preset"),
                    None,
                    Some(json!({ "available_pose_presets": presets })),
                ));
            }
            Ok((presets, preset_id))
        },
        |(presets, preset_id), permit, remaining_steps| async move {
            let tasks = Arc::clone(&deps.tasks);
            let pid = preset_id.clone();
            let res = tokio::task::spawn_blocking(move || tasks.execute_pose_reset(&pid, &permit))
                .await
                .unwrap_or_else(|e| {
                    Err((
                        StatusCode::INTERNAL_SERVER_ERROR,
                        json!({ "ok": false, "error": e.to_string() }),
                    ))
                });
            match res {
                Ok(mut payload) => {
                    if let Some(obj) = payload.as_object_mut() {
                        obj.insert("ok".into(), json!(true));
                        obj.insert("preset_id".into(), json!(preset_id));
                        obj.insert("remaining_steps".into(), json!(remaining_steps));
                    }
                    attach_live_state(&mut payload, deps);
                    ("admitted", payload)
                }
                Err((_, mut err_payload)) => {
                    if let Some(obj) = err_payload.as_object_mut() {
                        obj.insert("ok".into(), json!(false));
                        obj.insert("preset_id".into(), json!(preset_id));
                        obj.insert(
                            "contract".into(),
                            json!({ "available_pose_presets": presets }),
                        );
                        obj.insert("remaining_steps".into(), json!(remaining_steps));
                    }
                    attach_live_state(&mut err_payload, deps);
                    ("rejected", err_payload)
                }
            }
        },
    )
    .await
}
