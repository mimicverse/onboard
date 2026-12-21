// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Thin HTTP adapter for head gimbal control (`POST /api/control/gimbal`), delegating
//! directly to [`crate::tasks::TaskExecutor::resolve_gimbal_target_rad`],
//! [`crate::tasks::TaskExecutor::execute_gimbal_command`], and
//! [`crate::tasks::TaskExecutor::execute_operator_gimbal_stop`].

use std::sync::Arc;

use http::{Request, Response, StatusCode};
use hyper::body::Incoming;
use onboard_hardware_sdk::hal_rt::{GimbalAxis, MAX_GIMBAL_AXES};
use onboard_robot_control_sdk::{ControlResponse, GimbalCommandKind};
use serde::Deserialize;
use serde_json::json;

use crate::{
    bootstrap::AppContext,
    http_common::{
        AppBody, READ_ONLY_ERROR, core_response_to_http, humanize_reason_code, json_response,
        motion_gate_err_to_http, read_json_body, spawn_blocking_http,
    },
    ports::RobotTopology,
    safety::authority::MotionDomain,
};

use std::collections::BTreeMap;

#[derive(Deserialize)]
struct GimbalBody {
    cmd: String,
    #[serde(default)]
    yaw_deg: Option<f32>,
    #[serde(default)]
    pitch_deg: Option<f32>,
    #[serde(default)]
    roll_deg: Option<f32>,
    #[serde(default)]
    targets_deg: Option<BTreeMap<String, Option<f64>>>,
    expected_gimbal_generation: Option<u64>,
}

fn parse_move_axes_deg(
    topology: &RobotTopology,
    body: &GimbalBody,
) -> Result<[Option<f32>; MAX_GIMBAL_AXES], (StatusCode, &'static str, String)> {
    let mut partial = [None; MAX_GIMBAL_AXES];

    // 1. Canonical named-axis degree map (`targets_deg: { "yaw": 10 }`).
    if let Some(map) = body.targets_deg.as_ref() {
        for (raw_key, val_opt) in map {
            let Some(val) = *val_opt else {
                continue;
            };
            let key = raw_key.strip_suffix("_deg").unwrap_or(raw_key);
            let Some((axis, _)) = topology.resolve_gimbal_axis_slot(key) else {
                return Err((
                    StatusCode::BAD_REQUEST,
                    "undeclared_gimbal_axis",
                    format!("gimbal axis '{raw_key}' is not declared in topology"),
                ));
            };
            let deg = val as f32;
            if !deg.is_finite() {
                return Err((
                    StatusCode::BAD_REQUEST,
                    "invalid_gimbal_target",
                    format!("gimbal {}_deg must be finite", axis.as_str()),
                ));
            }
            partial[axis.slot()] = Some(deg);
        }
    }

    // 2. Top-level partial-axis degree fields (`yaw_deg`, `pitch_deg`, `roll_deg`).
    let top_level = [
        (GimbalAxis::Yaw, body.yaw_deg),
        (GimbalAxis::Pitch, body.pitch_deg),
        (GimbalAxis::Roll, body.roll_deg),
    ];
    for (axis, opt_deg) in top_level {
        let Some(deg) = opt_deg else {
            continue;
        };
        let Some((resolved_axis, _)) = topology.resolve_gimbal_axis_slot(axis.as_str()) else {
            return Err((
                StatusCode::BAD_REQUEST,
                "undeclared_gimbal_axis",
                format!(
                    "gimbal axis '{}' is not declared in topology",
                    axis.as_str()
                ),
            ));
        };
        if !deg.is_finite() {
            return Err((
                StatusCode::BAD_REQUEST,
                "invalid_gimbal_target",
                format!("gimbal {}_deg must be finite", resolved_axis.as_str()),
            ));
        }
        partial[resolved_axis.slot()] = Some(deg);
    }

    if partial.iter().all(Option::is_none) {
        return Err((
            StatusCode::BAD_REQUEST,
            "empty_gimbal_targets",
            "gimbal move requires at least one declared axis target".into(),
        ));
    }

    Ok(partial)
}

pub async fn handle_gimbal(ctx: Arc<AppContext>, req: Request<Incoming>) -> Response<AppBody> {
    let Ok(body) = read_json_body::<GimbalBody>(req).await else {
        return json_response(
            StatusCode::BAD_REQUEST,
            &json!({ "ok": false, "code": "invalid_json", "error": "invalid JSON" }),
        );
    };
    let cmd = match body.cmd.as_str() {
        "stop" => GimbalCommandKind::Stop,
        "home" => GimbalCommandKind::Home,
        "calibrate" => GimbalCommandKind::Calibrate,
        "move" => GimbalCommandKind::Move,
        other => {
            return json_response(
                StatusCode::BAD_REQUEST,
                &json!({
                    "ok": false,
                    "code": "unknown_gimbal_cmd",
                    "cmd": other,
                    "error": format!("unknown gimbal command '{other}'"),
                }),
            );
        }
    };
    if cmd != GimbalCommandKind::Stop {
        if ctx.read_only {
            return json_response(
                StatusCode::FORBIDDEN,
                &json!({
                    "ok": false,
                    "code": "read_only_mode",
                    "error": READ_ONLY_ERROR,
                }),
            );
        }
        let gate = ctx.estop.motion_gate();
        if !gate.is_ready() {
            return motion_gate_err_to_http(gate);
        }
        if !ctx.topology.trusted {
            return json_response(
                StatusCode::CONFLICT,
                &json!({
                    "ok": false,
                    "code": "untrusted_topology",
                    "error": "gimbal motion requires a trusted robot topology",
                }),
            );
        }
        if !ctx.topology.has_gimbal() {
            return json_response(
                StatusCode::CONFLICT,
                &json!({
                    "ok": false,
                    "code": "gimbal_not_configured",
                    "error": "no gimbal axes are declared in robot topology",
                }),
            );
        }
    }

    let partial_move_deg = if cmd == GimbalCommandKind::Move {
        match parse_move_axes_deg(&ctx.topology, &body) {
            Ok(axes) => Some(axes),
            Err((status, code, error)) => {
                return json_response(
                    status,
                    &json!({ "ok": false, "code": code, "error": error }),
                );
            }
        }
    } else {
        if cmd != GimbalCommandKind::Stop
            && [body.yaw_deg, body.pitch_deg, body.roll_deg]
                .into_iter()
                .flatten()
                .any(|v| !v.is_finite())
        {
            return json_response(
                StatusCode::BAD_REQUEST,
                &json!({
                    "ok": false,
                    "code": "invalid_gimbal_target",
                    "error": "gimbal angles must be finite",
                }),
            );
        }
        None
    };

    let expected_gen = body.expected_gimbal_generation;
    spawn_blocking_http(move || {
        if cmd == GimbalCommandKind::Stop {
            // Non-blocking safety exit: commits Core takeover when
            // transitioning out of Agent/Voice control and sends Gimbal Stop over `safety_core`.
            // P1-20: Propagate physical gimbal stop confirmation honestly (`stop_confirmed`, `status`).
            let tx = ctx.tasks.execute_operator_gimbal_stop(expected_gen);
            let status_str = tx.outcome.voice_status();
            let stop_confirmed = tx.outcome.is_confirmed_stopped();
            return match tx.raw_response {
                Some(ControlResponse::GimbalAccepted { gimbal_generation }) => json_response(
                    StatusCode::OK,
                    &json!({
                        "ok": true,
                        "status": status_str,
                        "stop_confirmed": stop_confirmed,
                        "gimbal_generation": gimbal_generation,
                    }),
                ),
                Some(ControlResponse::Accepted { generation }) => json_response(
                    StatusCode::OK,
                    &json!({
                        "ok": true,
                        "status": status_str,
                        "stop_confirmed": stop_confirmed,
                        "gimbal_generation": generation,
                    }),
                ),
                Some(other) => core_response_to_http(other),
                None => json_response(
                    tx.http_status,
                    &json!({
                        "ok": false,
                        "status": status_str,
                        "stop_confirmed": false,
                        "code": tx.code.unwrap_or_else(|| "core_rpc_failed".into()),
                        "error": tx.error.unwrap_or_else(|| "gimbal stop failed".into()),
                    }),
                ),
            };
        }

        // P1-11: Claim operator permit (`TakeAuthority`) BEFORE resolving target/generation,
        // then rebase `expected_gimbal_generation` onto the post-takeover generation ONLY when
        // Core `TakeAuthority` actually executed (advancing Core `authority_epoch` & gimbal_generation).
        let prev_auth_epoch = ctx.authority.active_core_fence_epoch();
        let prev_gimbal_gen = ctx.sampler.cached().map(|s| s.gimbal_generation);
        let mut permit = match ctx.claim_operator_permit(MotionDomain::Gimbal) {
            Ok(p) => p,
            Err((code, error)) => {
                return json_response(
                    StatusCode::SERVICE_UNAVAILABLE,
                    &json!({ "ok": false, "code": code, "error": error }),
                );
            }
        };
        let core_takeover_ran = ctx.authority.active_core_fence_epoch() > prev_auth_epoch;
        let mut effective_gen = expected_gen;
        if core_takeover_ran {
            if let (Some(client_gen), Some(known_gen)) = (expected_gen, prev_gimbal_gen)
                && client_gen != known_gen
            {
                return json_response(
                    StatusCode::CONFLICT,
                    &json!({
                        "ok": false,
                        "code": "stale_generation",
                        "error": humanize_reason_code("stale_generation"),
                    }),
                );
            }
            if let Some(post_snap) = ctx.sampler.refresh() {
                effective_gen = Some(post_snap.gimbal_generation);
                if let Err(reason) = ctx
                    .authority
                    .sync_operator_permit_core_fence(&mut permit, post_snap.boot_id)
                {
                    return json_response(
                        StatusCode::CONFLICT,
                        &json!({
                            "ok": false,
                            "code": reason,
                            "error": humanize_reason_code(reason),
                        }),
                    );
                }
            }
        }
        let target_rad = if let Some(partial_deg) = partial_move_deg {
            let rad = match ctx.tasks.resolve_gimbal_target_rad(partial_deg, None) {
                Ok(rad) => rad,
                Err(err) => return err.into_http_response(),
            };
            let observed_boot = ctx.sampler.cached().map_or(0, |s| s.boot_id);
            if let Err(reason) = ctx
                .authority
                .sync_operator_permit_core_fence(&mut permit, observed_boot)
            {
                return json_response(
                    StatusCode::CONFLICT,
                    &json!({
                        "ok": false,
                        "code": reason,
                        "error": humanize_reason_code(reason),
                    }),
                );
            }
            rad
        } else {
            [0.0; MAX_GIMBAL_AXES]
        };
        match ctx
            .tasks
            .execute_gimbal_command(cmd, target_rad, effective_gen, &permit)
        {
            Ok(ControlResponse::GimbalAccepted { gimbal_generation }) => json_response(
                StatusCode::OK,
                &json!({
                    "ok": true,
                    "status": "accepted",
                    "gimbal_generation": gimbal_generation,
                }),
            ),
            Ok(ControlResponse::Accepted { generation }) => json_response(
                StatusCode::OK,
                &json!({
                    "ok": true,
                    "status": "accepted",
                    "gimbal_generation": generation,
                }),
            ),
            Ok(other) => core_response_to_http(other),
            Err(err) => err.into_http_response(),
        }
    })
    .await
}
