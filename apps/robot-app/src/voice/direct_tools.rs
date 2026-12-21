// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Guarded direct-actuation voice tools (`gimbal_control` and `motor_control`)
//! authorized via typed [`MotionWritePermit`] and reporting
//! strictly evidence-backed `steps_submitted` / `steps_accepted` without synthetic adoption
//! or completion claims.

use std::{
    sync::{Arc, Mutex},
    time::{Duration, Instant},
};

use http::StatusCode;
use onboard_hardware_sdk::clock::monotonic_ns;
use onboard_robot_control_sdk::{ControlResponse, GimbalCommandKind, MAX_GIMBAL_AXES};
use serde_json::{Value, json};

use crate::{
    motion::{compute_staleness_with_period, resolve_gimbal_axis_rad},
    safety::authority::{MotionDomain, MotionWritePermit},
    tasks::{
        MANUAL_GAIN_SCALE_DEFAULT, MANUAL_GAIN_SCALE_MAX, MANUAL_GAIN_SCALE_MIN, TaskError,
        validate_manual_gain_scale,
    },
};

use super::{
    capabilities::ToolCall,
    config::VoiceSessionDeps,
    guard::VoiceSecurityGuard,
    state::{
        CancelSignal, ResponseHandle, attach_live_state, check_preemption, gimbal_contract,
        motor_contract, preemptible_dwell, project_cached_live_state, reject_reason,
        reject_with_contract, run_voice_motion_write, waypoint_dispatch_timeout_for_period_ns,
    },
};

const PACING_POLL_SLICE: Duration = Duration::from_millis(10);

struct WaypointStep<T> {
    target: T,
    dwell_ms: u64,
}

/// Validates and executes `gimbal_control` (`home`, `calibrate`, `move`, `sequence`).
/// Note: `action == "stop"` is handled as an immediate safety exit.
pub(super) async fn handle_voice_gimbal_control(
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
        MotionDomain::Gimbal,
        &call.response_id,
        &call.call_id,
        response,
        cancel,
        || Some(gimbal_contract(deps)),
        || async {
            if !deps.topology.has_gimbal() {
                return Err(reject_reason(deps, "gimbal_not_configured"));
            }
            let action = call
                .args
                .get("action")
                .and_then(Value::as_str)
                .unwrap_or("");
            let (cmd, require_sequence) = match action {
                "move" => (GimbalCommandKind::Move, false),
                "sequence" => (GimbalCommandKind::Move, true),
                "home" => (GimbalCommandKind::Home, false),
                "calibrate" => (GimbalCommandKind::Calibrate, false),
                _ => {
                    return Err(reject_with_contract(
                        deps,
                        Some("invalid_gimbal_action"),
                        None,
                        Some(gimbal_contract(deps)),
                    ));
                }
            };
            let waypoints =
                match resolve_gimbal_waypoints(deps, cmd, require_sequence, &call.args).await {
                    Ok(wp) => wp,
                    Err(mut err_val) => {
                        if let Some(obj) = err_val.as_object_mut() {
                            obj.insert("contract".into(), gimbal_contract(deps));
                            obj.insert("live_state".into(), project_cached_live_state(deps));
                        }
                        return Err(("rejected", err_val));
                    }
                };
            Ok((action.to_owned(), cmd, waypoints))
        },
        |(action, cmd, waypoints), permit, remaining_steps| async move {
            run_waypoint_sequence(
                deps,
                &action,
                waypoints,
                &permit,
                remaining_steps,
                response,
                cancel,
                |target_rad, deps_c, step_permit| async move {
                    let tasks = Arc::clone(&deps_c.tasks);
                    let res = tokio::task::spawn_blocking(move || {
                        tasks.execute_gimbal_command(cmd, target_rad, None, &step_permit)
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
                        Ok(ControlResponse::GimbalAccepted { gimbal_generation }) => Ok(json!({
                            "ok": true,
                            "generation": gimbal_generation,
                            "gimbal_generation": gimbal_generation,
                        })),
                        Ok(ControlResponse::Accepted { generation }) => Ok(json!({
                            "ok": true,
                            "generation": generation,
                            "gimbal_generation": generation,
                        })),
                        Ok(ControlResponse::Rejected { message, .. }) => Err((None, message)),
                        Ok(_) => Err((
                            Some("unexpected_core_reply"),
                            "unexpected reply from robot-core for gimbal control".into(),
                        )),
                        Err(err) => Err((err.code(), err.message().to_owned())),
                    }
                },
            )
            .await
        },
    )
    .await
}

/// Validates and executes `motor_control` (`action == "move" | "sequence"`).
/// Note: `action == "release"` is handled as an immediate safety exit.
pub(super) async fn handle_voice_motor_control(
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
        || Some(motor_contract(deps)),
        || async {
            if !deps.topology.trusted || deps.topology.body_joint_names.is_empty() {
                return Err(reject_reason(deps, "untrusted_topology"));
            }
            let action = call
                .args
                .get("action")
                .and_then(Value::as_str)
                .unwrap_or("");
            let require_sequence = match action {
                "move" => false,
                "sequence" => true,
                _ => {
                    return Err(reject_with_contract(
                        deps,
                        Some("invalid_motor_action"),
                        None,
                        Some(motor_contract(deps)),
                    ));
                }
            };
            let (kp_scale, kd_scale) = match (
                parse_unit_gain(call.args.get("kp_scale")),
                parse_unit_gain(call.args.get("kd_scale")),
            ) {
                (Ok(kp), Ok(kd)) => (kp, kd),
                _ => {
                    return Err(reject_with_contract(
                        deps,
                        Some("invalid_gain_scale"),
                        None,
                        Some(motor_contract(deps)),
                    ));
                }
            };
            let waypoints = match resolve_motor_waypoints(deps, require_sequence, &call.args) {
                Ok(wp) => wp,
                Err(mut err_val) => {
                    if let Some(obj) = err_val.as_object_mut() {
                        obj.insert("contract".into(), motor_contract(deps));
                        obj.insert("live_state".into(), project_cached_live_state(deps));
                    }
                    return Err(("rejected", err_val));
                }
            };
            Ok((action.to_owned(), kp_scale, kd_scale, waypoints))
        },
        |(action, kp_scale, kd_scale, waypoints), permit, remaining_steps| async move {
            run_waypoint_sequence(
                deps,
                &action,
                waypoints,
                &permit,
                remaining_steps,
                response,
                cancel,
                |targets, deps_c, step_permit| async move {
                    let tasks = Arc::clone(&deps_c.tasks);
                    let res = tokio::task::spawn_blocking(move || {
                        tasks.execute_manual_targets(&targets, kp_scale, kd_scale, &step_permit)
                    })
                    .await
                    .unwrap_or_else(|e| {
                        Err(TaskError::Status(
                            StatusCode::INTERNAL_SERVER_ERROR,
                            e.to_string(),
                        ))
                    });
                    match res {
                        Ok(v) => Ok(v),
                        Err(err) => Err((err.code(), err.message().to_owned())),
                    }
                },
            )
            .await
        },
    )
    .await
}

/// Unified waypoint runner shared by gimbal & motor moves/sequences.
///
/// Reports ONLY evidence-backed `steps_submitted` and `steps_accepted` (never fabricating
/// `steps_adopted` or `steps_completed` from global control-loop slot ticks). Global slot
/// advancement is used solely as send pacing between multi-step waypoints.
#[allow(clippy::too_many_arguments)]
async fn run_waypoint_sequence<T, F, Fut>(
    deps: &VoiceSessionDeps,
    action: &str,
    waypoints: Vec<WaypointStep<T>>,
    permit: &MotionWritePermit,
    remaining_steps: u32,
    response: &ResponseHandle,
    cancel: &CancelSignal,
    mut submit_step: F,
) -> (&'static str, Value)
where
    F: FnMut(T, VoiceSessionDeps, MotionWritePermit) -> Fut,
    Fut: std::future::Future<Output = Result<Value, (Option<&'static str>, String)>>,
{
    let total_steps = waypoints.len();
    let mut steps_submitted = 0usize;
    let mut steps_accepted = 0usize;
    let mut last_payload = json!({ "ok": true });

    for (idx, wp) in waypoints.into_iter().enumerate() {
        if let Err(reason) = check_preemption(deps, Some(permit), None, response, cancel) {
            return seq_rejected_preempted(
                deps,
                reason,
                steps_submitted,
                steps_accepted,
                total_steps,
                remaining_steps,
            );
        }
        let sent_slot = deps.sampler.cached().map_or(0, |s| s.slot);
        steps_submitted += 1;
        match submit_step(wp.target, deps.clone(), permit.clone()).await {
            Ok(v) => {
                steps_accepted += 1;
                last_payload = v;
            }
            Err((code, msg)) => {
                let mut payload = json!({
                    "ok": false,
                    "error": msg,
                    "steps_submitted": steps_submitted,
                    "steps_accepted": steps_accepted,
                    "total_steps": total_steps,
                    "remaining_steps": remaining_steps,
                    "live_state": project_cached_live_state(deps),
                });
                if let (Some(c), Some(obj)) = (code, payload.as_object_mut()) {
                    obj.insert("code".into(), json!(c));
                }
                return ("rejected", payload);
            }
        }

        // Control-loop slot pacing between multi-step submissions (does NOT fabricate adoption).
        let is_last = idx + 1 == total_steps;
        if total_steps > 1
            && !is_last
            && let Err(reason) =
                wait_for_pacing_tick(deps, sent_slot, permit, response, cancel).await
        {
            return seq_rejected_preempted(
                deps,
                reason,
                steps_submitted,
                steps_accepted,
                total_steps,
                remaining_steps,
            );
        }

        if wp.dwell_ms > 0
            && let Err(reason) =
                preemptible_dwell(deps, wp.dwell_ms, Some(permit), None, response, cancel).await
        {
            return seq_rejected_preempted(
                deps,
                reason,
                steps_submitted,
                steps_accepted,
                total_steps,
                remaining_steps,
            );
        }
    }

    if let Some(obj) = last_payload.as_object_mut() {
        obj.insert("action".into(), json!(action));
        obj.insert("remaining_steps".into(), json!(remaining_steps));
        if total_steps > 1 {
            obj.insert("steps_submitted".into(), json!(steps_submitted));
            obj.insert("steps_accepted".into(), json!(steps_accepted));
            obj.insert("total_steps".into(), json!(total_steps));
        }
    }
    attach_live_state(&mut last_payload, deps);
    ("admitted", last_payload)
}

async fn wait_for_pacing_tick(
    deps: &VoiceSessionDeps,
    sent_slot: u64,
    permit: &MotionWritePermit,
    response: &ResponseHandle,
    cancel: &CancelSignal,
) -> Result<(), &'static str> {
    check_preemption(deps, Some(permit), None, response, cancel)?;
    if deps.sampler.cached().is_some_and(|s| s.slot > sent_slot) {
        return Ok(());
    }
    let control_period_ns = deps
        .sampler
        .effective_control_period_ns(deps.topology.control_hz);
    let deadline = Instant::now() + waypoint_dispatch_timeout_for_period_ns(control_period_ns);
    loop {
        let notified = cancel.notified();
        tokio::pin!(notified);
        notified.as_mut().enable();
        check_preemption(deps, Some(permit), None, response, cancel)?;
        let now = Instant::now();
        if now >= deadline {
            return Err("waypoint_dispatch_timeout");
        }
        let sampler = Arc::clone(&deps.sampler);
        let refresh = tokio::select! {
            biased;
            _ = &mut notified => {
                check_preemption(deps, Some(permit), None, response, cancel)?;
                continue;
            }
            res = tokio::time::timeout(deadline - now, tokio::task::spawn_blocking(move || sampler.refresh())) => res,
        };
        check_preemption(deps, Some(permit), None, response, cancel)?;
        match refresh {
            Ok(Ok(Some(snap))) if snap.slot > sent_slot => return Ok(()),
            Err(_) => return Err("waypoint_dispatch_timeout"),
            _ => {}
        }
        let after = Instant::now();
        if after >= deadline {
            return Err("waypoint_dispatch_timeout");
        }
        let notified2 = cancel.notified();
        tokio::pin!(notified2);
        notified2.as_mut().enable();
        tokio::select! {
            biased;
            _ = &mut notified2 => {}
            _ = tokio::time::sleep((deadline - after).min(PACING_POLL_SLICE)) => {}
        }
    }
}

fn seq_rejected_preempted(
    deps: &VoiceSessionDeps,
    reason: &str,
    steps_submitted: usize,
    steps_accepted: usize,
    total_steps: usize,
    remaining_steps: u32,
) -> (&'static str, Value) {
    let key = if reason == "waypoint_dispatch_timeout" {
        "timed_out"
    } else {
        "preempted"
    };
    (
        "rejected",
        json!({
            "ok": false,
            key: true,
            "reason": reason,
            "steps_submitted": steps_submitted,
            "steps_accepted": steps_accepted,
            "total_steps": total_steps,
            "remaining_steps": remaining_steps,
            "live_state": project_cached_live_state(deps),
        }),
    )
}

fn parse_dwell_ms(
    step_obj: &serde_json::Map<String, Value>,
    max_dwell_ms: u64,
) -> Result<u64, Value> {
    match step_obj.get("dwell_ms") {
        None | Some(Value::Null) => Ok(0),
        Some(v) => match v.as_u64() {
            Some(ms) if ms <= max_dwell_ms => Ok(ms),
            _ => Err(json!({
                "ok": false,
                "reason": "invalid_sequence_dwell_ms",
                "max_dwell_ms": max_dwell_ms,
            })),
        },
    }
}

fn parse_gimbal_targets_map(
    deps: &VoiceSessionDeps,
    targets_obj: &serde_json::Map<String, Value>,
) -> Result<[Option<f32>; MAX_GIMBAL_AXES], Value> {
    if targets_obj.is_empty() {
        return Err(json!({ "ok": false, "reason": "empty_gimbal_targets" }));
    }
    let mut partial_deg = [None; MAX_GIMBAL_AXES];
    for (key, val) in targets_obj {
        let Some((axis_id, _)) = deps.topology.resolve_gimbal_axis_slot(key) else {
            return Err(json!({ "ok": false, "reason": "unknown_gimbal_axis", "axis": key }));
        };
        let Some(deg_f64) = val.as_f64() else {
            return Err(json!({ "ok": false, "reason": "invalid_gimbal_target" }));
        };
        partial_deg[axis_id.slot()] = Some(deg_f64 as f32);
    }
    let (validated_rad, _) = deps
        .tasks
        .validate_gimbal_axes_deg(partial_deg)
        .map_err(|err| {
            json!({
                "ok": false,
                "reason": err.code().unwrap_or("invalid_gimbal_target"),
                "error": err.message(),
            })
        })?;
    Ok(validated_rad)
}

fn parse_waypoint_steps<T>(
    deps: &VoiceSessionDeps,
    domain: &str,
    require_sequence: bool,
    args: &Value,
    mut parse_targets: impl FnMut(&serde_json::Map<String, Value>) -> Result<T, Value>,
) -> Result<Vec<WaypointStep<T>>, Value> {
    let has_single = args.get("targets_deg").is_some_and(|v| !v.is_null());
    let has_seq = args.get("sequence").is_some_and(|v| !v.is_null());
    if has_single && has_seq {
        return Err(
            json!({ "ok": false, "reason": format!("ambiguous_{domain}_targets_and_sequence") }),
        );
    }
    if require_sequence && !has_seq {
        return Err(json!({ "ok": false, "reason": format!("missing_{domain}_sequence") }));
    }
    let mut waypoints = Vec::new();
    if has_seq {
        let Some(arr) = args.get("sequence").and_then(Value::as_array) else {
            return Err(json!({ "ok": false, "reason": format!("invalid_{domain}_sequence") }));
        };
        if arr.is_empty() || arr.len() > deps.config.max_sequence_steps {
            return Err(json!({
                "ok": false,
                "reason": format!("{domain}_sequence_length_invalid"),
                "max_steps": deps.config.max_sequence_steps,
            }));
        }
        for step in arr {
            let Some(step_obj) = step.as_object() else {
                return Err(
                    json!({ "ok": false, "reason": format!("invalid_{domain}_sequence_step") }),
                );
            };
            let Some(targets_obj) = step_obj.get("targets_deg").and_then(Value::as_object) else {
                return Err(json!({ "ok": false, "reason": format!("missing_{domain}_targets") }));
            };
            waypoints.push(WaypointStep {
                target: parse_targets(targets_obj)?,
                dwell_ms: parse_dwell_ms(step_obj, deps.config.max_sequence_dwell_ms)?,
            });
        }
    } else {
        let Some(targets_obj) = args.get("targets_deg").and_then(Value::as_object) else {
            return Err(json!({ "ok": false, "reason": format!("missing_{domain}_targets") }));
        };
        waypoints.push(WaypointStep {
            target: parse_targets(targets_obj)?,
            dwell_ms: 0,
        });
    }
    Ok(waypoints)
}

async fn resolve_gimbal_waypoints(
    deps: &VoiceSessionDeps,
    cmd: GimbalCommandKind,
    require_sequence: bool,
    args: &Value,
) -> Result<Vec<WaypointStep<[f32; MAX_GIMBAL_AXES]>>, Value> {
    if cmd != GimbalCommandKind::Move {
        return Ok(vec![WaypointStep {
            target: [0.0; MAX_GIMBAL_AXES],
            dwell_ms: 0,
        }]);
    }
    let parsed_steps = parse_waypoint_steps(deps, "gimbal", require_sequence, args, |obj| {
        parse_gimbal_targets_map(deps, obj)
    })?;

    let sampler = Arc::clone(&deps.sampler);
    let snap = tokio::task::spawn_blocking(move || sampler.refresh())
        .await
        .ok()
        .flatten()
        .ok_or_else(|| json!({ "ok": false, "reason": "core_unavailable" }))?;
    if snap.safety.estop_latched {
        return Err(json!({ "ok": false, "reason": "estop_latched" }));
    }
    let control_period_ns = deps
        .sampler
        .effective_control_period_ns(deps.topology.control_hz);
    if compute_staleness_with_period(control_period_ns, &snap, monotonic_ns()).1 {
        return Err(json!({ "ok": false, "reason": "gimbal_telemetry_stale" }));
    }
    if snap.gimbal_stopped() {
        return Err(json!({
            "ok": false,
            "reason": "gimbal_stopped",
            "error": "gimbal is stopped; call gimbal_control with action='home' first",
        }));
    }

    let mut base = [None; MAX_GIMBAL_AXES];
    for (axis_id, _) in deps.topology.gimbal_axis_slots() {
        let slot = axis_id.slot();
        base[slot] = resolve_gimbal_axis_rad(&snap, slot);
    }
    let mut out = Vec::with_capacity(parsed_steps.len());
    for step in parsed_steps {
        let resolved = deps
            .tasks
            .resolve_gimbal_rad_step(step.target, &mut base)
            .map_err(|err| {
                json!({
                    "ok": false,
                    "reason": err.code().unwrap_or("invalid_gimbal_target"),
                    "error": err.message(),
                })
            })?;
        out.push(WaypointStep {
            target: resolved,
            dwell_ms: step.dwell_ms,
        });
    }
    Ok(out)
}

fn validate_motor_targets_deg_map(
    deps: &VoiceSessionDeps,
    targets_obj: &serde_json::Map<String, Value>,
) -> Result<Vec<(usize, f32)>, Value> {
    if targets_obj.is_empty() {
        return Err(json!({ "ok": false, "reason": "empty_motor_targets" }));
    }
    let mut parsed_deg = Vec::with_capacity(targets_obj.len());
    for (joint_name, val) in targets_obj {
        let Some(deg_f64) = val.as_f64() else {
            return Err(
                json!({ "ok": false, "reason": "invalid_joint_target", "joint": joint_name }),
            );
        };
        parsed_deg.push((joint_name.as_str(), deg_f64));
    }
    deps.tasks
        .validate_manual_targets_deg(parsed_deg)
        .map_err(|err| {
            json!({
                "ok": false,
                "reason": err.code().unwrap_or("invalid_joint_target"),
                "error": err.message(),
            })
        })
}

type MotorWaypointStep = WaypointStep<Vec<(usize, f32)>>;

fn resolve_motor_waypoints(
    deps: &VoiceSessionDeps,
    require_sequence: bool,
    args: &Value,
) -> Result<Vec<MotorWaypointStep>, Value> {
    parse_waypoint_steps(deps, "motor", require_sequence, args, |obj| {
        validate_motor_targets_deg_map(deps, obj)
    })
}

fn parse_unit_gain(val: Option<&Value>) -> Result<f32, ()> {
    let min = f64::from(MANUAL_GAIN_SCALE_MIN);
    let max = f64::from(MANUAL_GAIN_SCALE_MAX);
    match val {
        None => Ok(MANUAL_GAIN_SCALE_DEFAULT),
        Some(v) => match v.as_f64() {
            Some(f)
                if f.is_finite()
                    && (min..=max).contains(&f)
                    && validate_manual_gain_scale(f as f32) =>
            {
                Ok(f as f32)
            }
            _ => Err(()),
        },
    }
}
