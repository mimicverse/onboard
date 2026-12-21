// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Fenced, atomically idempotent Agent action execution for `POST /agent/actions` over UDS.
//! Strictly acyclic: depends only on `http_common`, `super::{hub, capabilities, common, stop}`.

use std::{collections::BTreeMap, sync::Arc};

use http::{Request, Response, StatusCode};
use hyper::body::Incoming;
use onboard_hardware_sdk::hal_rt::MAX_GIMBAL_AXES;
use onboard_robot_control_sdk::{ControlErrorCode, ControlResponse, GimbalCommandKind};
use serde::Deserialize;
use serde_json::{Value, json};

use crate::{
    http_common::{
        AppBody, control_error_code_str, control_error_to_status, humanize_reason_code,
        json_response, read_json_body, spawn_blocking_http,
    },
    safety::authority::{MotionDomain, MotionWritePermit, StopScope},
    tasks::{CompensatedReleaseOutcome, SceneFailurePolicy, SkillInputTarget, TaskError},
};

use super::{
    capabilities::{
        AgentTool, DEFAULT_CONTINUOUS_DEADMAN_TTL_MS, MAX_CONTINUOUS_DEADMAN_TTL_MS,
        MIN_CONTINUOUS_DEADMAN_TTL_MS, agent_tool_availability, capability_revision_cached,
    },
    common::{build_live_state_json, finalize_agent_estop_response, latch_agent_estop_now},
    hub::{AgentServerDeps, AgentSessionHub, IdempotencyReservation},
    stop::{ActionOutcome, run_agent_gimbal_stop, run_agent_stop_motion},
};

#[derive(Deserialize)]
struct AgentActionRequest {
    request_id: String,
    turn_id: String,
    expected_control_epoch: u64,
    expected_capability_revision: String,
    tool: String,
    #[serde(default)]
    args: Value,
}

struct IdempotencyGuard<'a> {
    hub: &'a AgentSessionHub,
    request_id: String,
    completed: bool,
}

impl<'a> IdempotencyGuard<'a> {
    fn complete(mut self, status: StatusCode, body: Value) {
        self.completed = true;
        self.hub
            .complete_idempotency(&self.request_id, status.as_u16(), body);
    }
}

impl Drop for IdempotencyGuard<'_> {
    fn drop(&mut self) {
        if !self.completed {
            self.hub.cancel_idempotency_reservation(&self.request_id);
        }
    }
}

fn task_err_to_outcome(err: TaskError, fallback_code: &'static str) -> ActionOutcome {
    if err.is_indeterminate() {
        ActionOutcome::unknown(err.code().unwrap_or("command_indeterminate"), err.message())
    } else {
        ActionOutcome::rejected(
            err.status(),
            err.code().unwrap_or(fallback_code),
            err.message(),
        )
    }
}

pub(super) async fn handle_actions(
    ctx: Arc<AgentServerDeps>,
    req: Request<Incoming>,
) -> Response<AppBody> {
    let Ok(body) = read_json_body::<AgentActionRequest>(req).await else {
        return json_response(
            StatusCode::BAD_REQUEST,
            &json!({ "ok": false, "code": "invalid_json", "error": "invalid action JSON" }),
        );
    };
    if body.request_id.trim().is_empty() || body.tool.trim().is_empty() {
        return json_response(
            StatusCode::BAD_REQUEST,
            &json!({ "ok": false, "code": "invalid_request", "error": "request_id and tool are required" }),
        );
    }
    if AgentTool::parse(&body.tool) == Some(AgentTool::EmergencyStop) {
        let latched = latch_agent_estop_now(&ctx);
        let reason = body
            .args
            .get("reason")
            .and_then(Value::as_str)
            .unwrap_or("agent_emergency_stop")
            .to_owned();
        return finalize_agent_estop_response(ctx, latched, reason);
    }

    spawn_blocking_http(move || execute_agent_action_blocking(ctx.as_ref(), body)).await
}

enum OrdinaryTool {
    StartSkill,
    UpdateSkillInput,
    GimbalControl,
}

enum StopTool {
    StopMotion(StopScope),
    GimbalStop,
}

enum ToolTarget {
    Ordinary(MotionDomain, OrdinaryTool),
    Stop(StopTool),
}

fn classify_tool_target(tool: AgentTool, args: &Value) -> Result<ToolTarget, String> {
    match tool {
        AgentTool::StartSkill => Ok(ToolTarget::Ordinary(
            MotionDomain::Body,
            OrdinaryTool::StartSkill,
        )),
        AgentTool::UpdateSkillInput => Ok(ToolTarget::Ordinary(
            MotionDomain::Body,
            OrdinaryTool::UpdateSkillInput,
        )),
        AgentTool::GimbalControl => {
            if args.get("cmd").and_then(Value::as_str) == Some("stop") {
                Ok(ToolTarget::Stop(StopTool::GimbalStop))
            } else {
                Ok(ToolTarget::Ordinary(
                    MotionDomain::Gimbal,
                    OrdinaryTool::GimbalControl,
                ))
            }
        }
        AgentTool::StopMotion => {
            let raw_opt = match args.get("domain") {
                None | Some(Value::Null) => None,
                Some(Value::String(s)) => Some(s.as_str()),
                Some(_) => {
                    return Err("stop_motion domain must be one of: body, gimbal, all".into());
                }
            };
            Ok(ToolTarget::Stop(StopTool::StopMotion(
                StopScope::parse_optional(raw_opt)?,
            )))
        }
        AgentTool::EmergencyStop => {
            unreachable!("emergency_stop is intercepted directly in handle_actions")
        }
    }
}

fn execute_agent_action_blocking(
    ctx: &AgentServerDeps,
    body: AgentActionRequest,
) -> Response<AppBody> {
    let hub = ctx.agent_hub.as_ref();
    let args_fp = serde_json::to_string(&body.args).unwrap_or_default();
    match hub.reserve_idempotency(&body.request_id, &body.tool, &args_fp) {
        IdempotencyReservation::Replay(raw_status, cached) => {
            let status = StatusCode::from_u16(raw_status).unwrap_or(StatusCode::OK);
            return json_response(status, &cached);
        }
        IdempotencyReservation::InFlight => {
            return json_response(
                StatusCode::CONFLICT,
                &json!({
                    "ok": false,
                    "status": "rejected",
                    "code": "request_in_flight",
                    "error": "request_id is currently executing; retry after completion",
                }),
            );
        }
        IdempotencyReservation::Conflict => {
            return json_response(
                StatusCode::CONFLICT,
                &json!({
                    "ok": false,
                    "status": "rejected",
                    "code": "request_id_conflict",
                    "error": "request_id was already used with a different tool or arguments",
                }),
            );
        }
        IdempotencyReservation::Fresh => {}
    }

    let idem_guard = IdempotencyGuard {
        hub,
        request_id: body.request_id.clone(),
        completed: false,
    };

    let snap_before = ctx.sampler.cached().or_else(|| ctx.sampler.refresh());
    let live_rev = capability_revision_cached(ctx, snap_before.as_ref());
    if body.expected_capability_revision != *live_rev {
        return json_response(
            StatusCode::CONFLICT,
            &json!({
                "ok": false,
                "status": "rejected",
                "code": "capability_revision_mismatch",
                "error": "robot capabilities changed; refresh capabilities before retrying",
                "expected_capability_revision": body.expected_capability_revision,
                "live_capability_revision": live_rev.as_ref(),
                "live_state": build_live_state_json(ctx, snap_before.as_ref()),
            }),
        );
    }

    let Some(tool) = AgentTool::parse(&body.tool) else {
        return json_response(
            StatusCode::BAD_REQUEST,
            &json!({
                "ok": false,
                "status": "rejected",
                "code": "unknown_tool",
                "error": format!("tool '{}' is not supported", body.tool),
                "live_state": build_live_state_json(ctx, snap_before.as_ref()),
            }),
        );
    };

    let target = match classify_tool_target(tool, &body.args) {
        Ok(t) => t,
        Err(msg) => {
            return json_response(
                StatusCode::BAD_REQUEST,
                &json!({
                    "ok": false,
                    "status": "rejected",
                    "code": "invalid_domain",
                    "error": msg,
                    "live_state": build_live_state_json(ctx, snap_before.as_ref()),
                }),
            );
        }
    };

    let is_stop = matches!(target, ToolTarget::Stop(_));
    if !is_stop && !tool.is_available(agent_tool_availability(ctx)) {
        return json_response(
            StatusCode::FORBIDDEN,
            &json!({
                "ok": false,
                "status": "rejected",
                "code": "tool_unavailable",
                "error": format!("tool '{}' is unavailable under current robot capabilities", tool.as_str()),
                "live_state": build_live_state_json(ctx, snap_before.as_ref()),
            }),
        );
    }

    let execution_id = hub.next_execution_id();

    let outcome = match target {
        ToolTarget::Stop(stop_tool) => {
            let expected_authority_epoch = match ctx
                .authority
                .authorize_agent_stop(body.expected_control_epoch)
            {
                Ok(ep) => ep,
                Err((code, msg)) => {
                    return json_response(
                        StatusCode::CONFLICT,
                        &json!({
                            "ok": false,
                            "status": "rejected",
                            "code": code,
                            "error": msg,
                            "live_state": build_live_state_json(ctx, snap_before.as_ref()),
                        }),
                    );
                }
            };
            match stop_tool {
                StopTool::StopMotion(scope) => {
                    run_agent_stop_motion(ctx, &body.args, scope, expected_authority_epoch)
                }
                StopTool::GimbalStop => run_agent_gimbal_stop(ctx),
            }
        }
        ToolTarget::Ordinary(domain, ordinary_tool) => {
            let turn_fence = hub.turn_cancellation_fence(&body.turn_id);
            let permit = match ctx.authority.authorize_agent_permit_with_fence(
                body.expected_control_epoch,
                domain,
                execution_id.clone(),
                Some(turn_fence),
            ) {
                Ok(p) => p,
                Err((code, msg)) => {
                    return json_response(
                        StatusCode::CONFLICT,
                        &json!({
                            "ok": false,
                            "status": "rejected",
                            "code": code,
                            "error": msg,
                            "live_state": build_live_state_json(ctx, snap_before.as_ref()),
                        }),
                    );
                }
            };
            match ordinary_tool {
                OrdinaryTool::StartSkill => run_agent_start_skill(ctx, &body.args, &permit),
                OrdinaryTool::UpdateSkillInput => run_agent_update_input(ctx, &body.args, &permit),
                OrdinaryTool::GimbalControl => run_agent_gimbal(ctx, &body.args, &permit),
            }
        }
    };

    let snap_after = ctx.sampler.cached();
    let live_state = build_live_state_json(ctx, snap_after.as_ref());
    let resp_json = json!({
        "ok": matches!(outcome.status, "admitted" | "completed"),
        "execution_id": execution_id,
        "request_id": body.request_id,
        "turn_id": body.turn_id,
        "tool": body.tool,
        "status": outcome.status,
        "code": outcome.code,
        "error": outcome.error,
        "generation": outcome.generation,
        "details": outcome.details,
        "live_state": live_state,
    });

    idem_guard.complete(outcome.http_status, resp_json.clone());
    json_response(outcome.http_status, &resp_json)
}

fn run_agent_start_skill(
    ctx: &AgentServerDeps,
    args: &Value,
    permit: &MotionWritePermit,
) -> ActionOutcome {
    let Some(skill_id) = args.get("skill_id").and_then(Value::as_str).map(str::trim) else {
        return ActionOutcome::rejected(
            StatusCode::BAD_REQUEST,
            "missing_skill_id",
            "start_skill requires skill_id",
        );
    };
    let is_approved = ctx
        .tasks
        .catalog()
        .and_then(|c| c.get(skill_id))
        .and_then(|b| b.entry.metadata.as_ref())
        .is_some_and(|m| m.voice_visible);
    if !is_approved {
        return ActionOutcome::rejected(
            StatusCode::FORBIDDEN,
            "skill_not_agent_visible",
            format!("skill '{skill_id}' is not approved for agent execution"),
        );
    }

    let summary = ctx.tasks.skill_interface_summary(skill_id);
    if !summary
        .as_ref()
        .is_some_and(|s| s.automated_start_allowed())
    {
        return ActionOutcome::rejected(
            StatusCode::FORBIDDEN,
            "skill_model_not_allowed",
            format!("skill '{skill_id}' execution model is not allowed for agent start"),
        );
    }

    let mut launch = match ctx.tasks.freeze_skill_start_at_ingress(skill_id) {
        Ok(l) => l,
        Err(err) => return task_err_to_outcome(err, "start_rejected"),
    };
    let ttl_ms = args
        .get("deadman_ttl_ms")
        .and_then(Value::as_u64)
        .and_then(|v| u32::try_from(v).ok())
        .map(|v| v.clamp(MIN_CONTINUOUS_DEADMAN_TTL_MS, MAX_CONTINUOUS_DEADMAN_TTL_MS))
        .unwrap_or(DEFAULT_CONTINUOUS_DEADMAN_TTL_MS);
    if summary.is_some_and(|s| s.requires_deadman_lease) {
        launch.spec.deadman_ttl_ms = Some(ttl_ms);
    }

    match ctx.tasks.execute_frozen_skill_start(
        launch,
        permit,
        SceneFailurePolicy::WarnAndContinue,
        true,
    ) {
        Ok(start_out) if start_out.superseded_after_accept => {
            let mut details = serde_json::Map::new();
            details.insert("superseded_after_accept".into(), json!(true));
            details.insert(
                "compensated_release_sent".into(),
                json!(start_out.compensated_release_sent),
            );
            let is_unknown = start_out
                .compensation
                .as_ref()
                .is_some_and(CompensatedReleaseOutcome::is_unknown);
            if let Some(comp) = start_out.compensation.as_ref() {
                details.insert("compensation_status".into(), json!(comp.status_str()));
                if let Some(err) = comp.error_message() {
                    details.insert("compensation_error".into(), json!(err));
                }
            }
            if let Some(warn) = start_out.scene_warning {
                details.insert("scene_warning".into(), json!(warn));
            }
            let mut out = if is_unknown {
                ActionOutcome::unknown(
                    "superseded_compensation_indeterminate",
                    start_out
                        .compensation
                        .as_ref()
                        .and_then(CompensatedReleaseOutcome::error_message)
                        .unwrap_or_else(|| "compensating release outcome indeterminate".into()),
                )
            } else {
                ActionOutcome::rejected(
                    StatusCode::CONFLICT,
                    "superseded_during_launch",
                    humanize_reason_code("superseded_during_launch"),
                )
            };
            out.generation = Some(start_out.generation);
            out.details = Value::Object(details);
            out
        }
        Ok(start_out) => {
            let mut out = ActionOutcome::admitted(Some(start_out.generation));
            if let Some(warn) = start_out.scene_warning {
                out.details = json!({ "scene_warning": warn });
            }
            out
        }
        Err(err) => task_err_to_outcome(err, "start_rejected"),
    }
}

fn run_agent_update_input(
    ctx: &AgentServerDeps,
    args: &Value,
    permit: &MotionWritePermit,
) -> ActionOutcome {
    let Some(expected_gen) = args
        .get("expected_generation")
        .and_then(Value::as_u64)
        .filter(|&g| g > 0)
    else {
        return ActionOutcome::rejected(
            StatusCode::BAD_REQUEST,
            "missing_expected_generation",
            "update_skill_input requires a positive integer expected_generation",
        );
    };
    let Some(ch_obj) = args.get("channels").and_then(Value::as_object) else {
        return ActionOutcome::rejected(
            StatusCode::BAD_REQUEST,
            "missing_channels",
            "update_skill_input requires an integer channels object",
        );
    };
    let mut channels = BTreeMap::new();
    for (k, v) in ch_obj {
        let Some(ticks) = v.as_i64() else {
            return ActionOutcome::rejected(
                StatusCode::BAD_REQUEST,
                "invalid_channel_value",
                format!("channel '{k}' must be an integer tick value"),
            );
        };
        channels.insert(k.clone(), ticks);
    }
    match ctx.tasks.execute_skill_input(
        &channels,
        SkillInputTarget::Pinned {
            boot_id: None,
            generation: expected_gen,
            skill_id: None,
        },
        permit,
    ) {
        Ok(ControlResponse::Accepted { generation }) => {
            // P1-22: Re-verify turn_seq / cancellation fence after Core accepts before returning success.
            if let Err(reason) = ctx.authority.verify_and_resolve_fence(permit) {
                let mut out = ActionOutcome::rejected(
                    StatusCode::CONFLICT,
                    reason,
                    humanize_reason_code(reason),
                );
                out.generation = Some(generation);
                out.details = json!({ "superseded_after_accept": true });
                return out;
            }
            ActionOutcome::completed(Some(generation))
        }
        Ok(ControlResponse::Rejected {
            code: ControlErrorCode::Indeterminate,
            message,
            ..
        }) => ActionOutcome::unknown("core_indeterminate", message),
        Ok(ControlResponse::Rejected { code, message, .. }) => ActionOutcome::rejected(
            control_error_to_status(code),
            control_error_code_str(code),
            message,
        ),
        Ok(_) => ActionOutcome::rejected(
            StatusCode::BAD_GATEWAY,
            "unexpected_core_reply",
            "unexpected reply from robot-core for skill input update",
        ),
        Err(err) => task_err_to_outcome(err, "skill_input_rejected"),
    }
}

fn run_agent_gimbal(
    ctx: &AgentServerDeps,
    args: &Value,
    permit: &MotionWritePermit,
) -> ActionOutcome {
    let cmd = match args.get("cmd").and_then(Value::as_str) {
        Some("home") => GimbalCommandKind::Home,
        Some("move") => GimbalCommandKind::Move,
        _ => {
            return ActionOutcome::rejected(
                StatusCode::BAD_REQUEST,
                "invalid_gimbal_cmd",
                "gimbal_control cmd must be 'home', 'move', or 'stop'",
            );
        }
    };

    let target_rad = if cmd == GimbalCommandKind::Move {
        let mut partial_deg = [None; MAX_GIMBAL_AXES];
        for (axis_id, axis) in ctx.topology.gimbal_axis_slots() {
            let slot = axis_id.slot();
            let key = format!("{}_deg", axis.role);
            if let Some(raw) = args.get(&key) {
                let Some(val) = raw.as_f64().filter(|v| v.is_finite()) else {
                    return ActionOutcome::rejected(
                        StatusCode::BAD_REQUEST,
                        "invalid_gimbal_target",
                        format!("{key} must be a finite number"),
                    );
                };
                partial_deg[slot] = Some(val as f32);
            }
        }
        match ctx.tasks.resolve_gimbal_target_rad(partial_deg, None) {
            Ok(rad) => rad,
            Err(err) => return task_err_to_outcome(err, "invalid_gimbal_target"),
        }
    } else {
        [0.0; MAX_GIMBAL_AXES]
    };

    match ctx
        .tasks
        .execute_gimbal_command(cmd, target_rad, None, permit)
    {
        Ok(ControlResponse::GimbalAccepted { gimbal_generation })
        | Ok(ControlResponse::Accepted {
            generation: gimbal_generation,
        }) => {
            // P1-22: Re-verify turn_seq / cancellation fence after gimbal acceptance; compensate with stop if superseded.
            if let Err(reason) = ctx.authority.verify_and_resolve_fence(permit) {
                let stop_tx = ctx
                    .tasks
                    .execute_gimbal_stop_transaction(Some(gimbal_generation), false);
                let mut out = if stop_tx.outcome.is_unknown() {
                    ActionOutcome::unknown(
                        "superseded_compensation_indeterminate",
                        stop_tx.error.unwrap_or_else(|| {
                            "compensating gimbal stop outcome indeterminate".into()
                        }),
                    )
                } else {
                    ActionOutcome::rejected(
                        StatusCode::CONFLICT,
                        reason,
                        humanize_reason_code(reason),
                    )
                };
                out.generation = Some(gimbal_generation);
                out.details = json!({
                    "superseded_after_accept": true,
                    "compensated_stop_confirmed": stop_tx.outcome.is_confirmed_stopped(),
                    "compensation_status": stop_tx.outcome.voice_status(),
                });
                return out;
            }
            ActionOutcome::admitted(Some(gimbal_generation))
        }
        Ok(ControlResponse::Rejected {
            code: ControlErrorCode::Indeterminate,
            message,
            ..
        }) => ActionOutcome::unknown("core_indeterminate", message),
        Ok(ControlResponse::Rejected { code, message, .. }) => ActionOutcome::rejected(
            control_error_to_status(code),
            control_error_code_str(code),
            message,
        ),
        Ok(_) => ActionOutcome::rejected(
            StatusCode::BAD_GATEWAY,
            "unexpected_core_reply",
            "unexpected reply from robot-core for gimbal control",
        ),
        Err(err) => task_err_to_outcome(err, "gimbal_command_rejected"),
    }
}
