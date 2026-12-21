// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Direct E-Stop, thin manual joint jog (delegating to `TaskExecutor::execute_manual_targets`),
//! and simulation-only pose-reset HTTP endpoints.

use std::sync::Arc;

use http::{Request, Response, StatusCode};
use hyper::body::Incoming;
use onboard_hardware_sdk::hal_rt::ESTOP_REASON_OPERATOR;
use onboard_robot_control_sdk::ControlRequest;
use serde::Deserialize;
use serde_json::json;

use crate::{
    bootstrap::AppContext,
    http_common::{
        AppBody, core_call_err_to_http, core_response_to_http, humanize_reason_code, json_response,
        motion_gate_err_to_http, read_json_body, spawn_blocking_http,
    },
    safety::{authority::MotionDomain, estop::ClearEStopOutcome},
    tasks::{EmergencyStopOrigin, MANUAL_GAIN_SCALE_DEFAULT},
};

pub use crate::safety::estop::verify_clear_estop_snapshot;

pub async fn handle_estop_trip(ctx: Arc<AppContext>) -> Response<AppBody> {
    let trip = ctx
        .tasks
        .begin_emergency_stop(ESTOP_REASON_OPERATOR, EmergencyStopOrigin::OperatorHttp);

    let receipt = trip.pending.wait().await;
    let http_status = if receipt.hal_confirmed {
        StatusCode::OK
    } else if receipt.dispatched {
        StatusCode::ACCEPTED
    } else {
        StatusCode::SERVICE_UNAVAILABLE
    };
    json_response(
        http_status,
        &json!({
            "ok": receipt.hal_confirmed,
            "status": receipt.status_label(),
            "detailed_status": receipt.detailed_status_label(),
            "requested": receipt.requested,
            "dispatched": receipt.dispatched,
            "hal_confirmed": receipt.hal_confirmed,
            "confirmation_unknown": receipt.confirmation_unknown,
            "motion_gate": ctx.estop.motion_gate(),
            "estop_epoch": receipt.estop_epoch,
            "trip_id": receipt.trip_id,
            "latch_latency_ns": receipt.latch_latency_ns,
            "dispatch_latency_ns": receipt.dispatch_latency_ns,
            "confirm_latency_ns": receipt.confirm_latency_ns,
        }),
    )
}

pub async fn handle_estop_clear(ctx: Arc<AppContext>, req: Request<Incoming>) -> Response<AppBody> {
    #[derive(Deserialize)]
    struct ClearBody {
        expected_estop_epoch: u64,
    }
    let Ok(body) = read_json_body::<ClearBody>(req).await else {
        return json_response(
            StatusCode::BAD_REQUEST,
            &json!({ "ok": false, "code": "invalid_json", "error": "invalid JSON" }),
        );
    };
    let expected_epoch = body.expected_estop_epoch;
    spawn_blocking_http(move || clear_estop_blocking(&ctx, expected_epoch)).await
}

fn clear_estop_blocking(ctx: &AppContext, expected_estop_epoch: u64) -> Response<AppBody> {
    let before_snap = ctx
        .sampler
        .cached()
        .or_else(|| ctx.sampler.refresh_via(&ctx.safety_core));
    match ctx.estop.execute_clear_transaction(
        expected_estop_epoch,
        before_snap,
        |epoch| {
            ctx.core.call(&ControlRequest::ClearEStop {
                expected_estop_epoch: epoch,
            })
        },
        |snap| ctx.sampler.ingest_snapshot(snap),
        || ctx.sampler.refresh_via(&ctx.safety_core),
        || {
            let _ = ctx.sampler.refresh();
        },
    ) {
        ClearEStopOutcome::Cleared { snap, reconciled } => {
            let mut body = json!({
                "ok": true,
                "status": "cleared",
                "estop_epoch": snap.safety.estop_epoch,
                "clear_ack_seq": snap.safety.clear_ack_seq,
                "estop_latched": false,
                "motion_gate": ctx.estop.motion_gate(),
            });
            if reconciled && let Some(obj) = body.as_object_mut() {
                obj.insert("reconciled".into(), json!(true));
            }
            json_response(StatusCode::OK, &body)
        }
        ClearEStopOutcome::ChannelUnavailable => motion_gate_err_to_http(ctx.estop.motion_gate()),
        ClearEStopOutcome::Rejected { code, snap: None } => json_response(
            StatusCode::CONFLICT,
            &json!({
                "ok": false,
                "code": code,
                "error": humanize_reason_code(code),
                "motion_gate": ctx.estop.motion_gate(),
            }),
        ),
        ClearEStopOutcome::Rejected {
            code,
            snap: Some(snap),
        } => json_response(
            StatusCode::CONFLICT,
            &json!({
                "ok": false,
                "code": code,
                "error": humanize_reason_code(code),
                "inhibit_reason": snap.inhibit_reason().as_str(),
                "estop_latched": snap.safety.estop_latched,
                "estop_epoch": snap.safety.estop_epoch,
                "clear_ack_seq": snap.safety.clear_ack_seq,
                "clear_reject_code": snap.safety.clear_reject_code,
                "fault_mask": snap.safety.fault_mask,
                "live_fault_mask": snap.joint_fault_mask,
                "latched_fault_mask": snap.safety.fault_mask & !snap.joint_fault_mask,
                "unconfirmed_mask": snap.safety.unconfirmed_mask,
                "motion_gate": ctx.estop.motion_gate(),
            }),
        ),
        ClearEStopOutcome::UnconfirmedAccepted => json_response(
            StatusCode::BAD_GATEWAY,
            &json!({
                "ok": false,
                "code": "estop_clear_unconfirmed",
                "error": "robot-core did not return a confirmed state snapshot after clearing emergency stop",
            }),
        ),
        ClearEStopOutcome::CoreResponse(other) => core_response_to_http(other),
        ClearEStopOutcome::CoreError(e) => core_call_err_to_http(&e),
    }
}

/// Thin HTTP adapter delegating manual joint jog directly to `TaskExecutor::execute_manual_targets`.
pub async fn handle_manual_jog(ctx: Arc<AppContext>, req: Request<Incoming>) -> Response<AppBody> {
    // P0-06: Capture stop/release epoch as the VERY FIRST action at HTTP ingress (BEFORE
    // awaiting HTTP body read) so any concurrent Release/Stop/E-Stop completing while the
    // request body streams or waits in the queue rejects this request with 409 (never StartManual).
    let ingress_stop_epoch = ctx.authority.capture_body_stop_epoch();
    #[derive(Deserialize)]
    struct JogBody {
        joint: String,
        target_rad: f32,
        kp_scale: Option<f32>,
        kd_scale: Option<f32>,
    }
    let Ok(body) = read_json_body::<JogBody>(req).await else {
        return json_response(
            StatusCode::BAD_REQUEST,
            &json!({ "ok": false, "code": "invalid_json", "error": "invalid JSON" }),
        );
    };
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
                "error": "manual joint motion requires a trusted robot topology",
            }),
        );
    }
    let Some(joint_idx) = ctx.topology.resolve_body_joint_index(&body.joint) else {
        return json_response(
            StatusCode::BAD_REQUEST,
            &json!({
                "ok": false,
                "code": "unknown_joint",
                "error": format!("unknown or non-body joint '{}'", body.joint),
            }),
        );
    };
    let kp_scale = body.kp_scale.unwrap_or(MANUAL_GAIN_SCALE_DEFAULT);
    let kd_scale = body.kd_scale.unwrap_or(MANUAL_GAIN_SCALE_DEFAULT);
    let target_rad = body.target_rad;
    spawn_blocking_http(move || {
        match ctx.tasks.execute_manual_targets_for_operator(
            &[(joint_idx, target_rad)],
            kp_scale,
            kd_scale,
            ingress_stop_epoch,
            || ctx.claim_operator_permit(MotionDomain::Body),
        ) {
            Ok(mut payload) => {
                if let Some(obj) = payload.as_object_mut() {
                    obj.insert("joint_index".into(), json!(joint_idx));
                }
                json_response(StatusCode::OK, &payload)
            }
            Err(err) => err.into_http_response(),
        }
    })
    .await
}

#[cfg(feature = "simulation")]
pub async fn handle_pose_reset(ctx: Arc<AppContext>, req: Request<Incoming>) -> Response<AppBody> {
    #[derive(Deserialize)]
    struct PoseResetBody {
        preset_id: String,
    }
    let Ok(body) = read_json_body::<PoseResetBody>(req).await else {
        return json_response(
            StatusCode::BAD_REQUEST,
            &json!({ "ok": false, "code": "invalid_json", "error": "invalid JSON" }),
        );
    };
    let preset_id = body.preset_id.trim().to_owned();
    if preset_id.is_empty() {
        return json_response(
            StatusCode::BAD_REQUEST,
            &json!({ "ok": false, "code": "missing_preset_id", "error": "preset_id is required" }),
        );
    }
    spawn_blocking_http(move || {
        let permit = match ctx.claim_operator_permit(MotionDomain::Body) {
            Ok(p) => p,
            Err((code, error)) => {
                return json_response(
                    StatusCode::SERVICE_UNAVAILABLE,
                    &json!({ "ok": false, "code": code, "error": error }),
                );
            }
        };
        match ctx.tasks.execute_pose_reset(&preset_id, &permit) {
            Ok(val) => json_response(StatusCode::OK, &val),
            Err((status, err_body)) => json_response(status, &err_body),
        }
    })
    .await
}
