// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Layer 2 shared HTTP/1.1 body, JSON/HTML builders, canonical `robot-core` status mapping,
//! and bounded JSON reader shared acyclically by both `agent` and `ingress`.

use std::{
    convert::Infallible,
    pin::Pin,
    task::{Context, Poll},
};

use anyhow::{Result, bail};
use bytes::Bytes;
use http::{HeaderValue, Request, Response, StatusCode, header};
use http_body_util::BodyExt;
use hyper::body::{Body, Frame, Incoming};
use onboard_hardware_sdk::clock::monotonic_ns;
use onboard_robot_control_sdk::{ControlErrorCode, ControlResponse};
use serde::Deserialize;
use serde_json::{Value, json};

use crate::{ports::CoreCallError, safety::estop::MotionGate};

/// Single centralized error message for read-only mode across HTTP, tasks, and agent ingress.
pub const READ_ONLY_ERROR: &str = "robot-app is in read-only mode; motion writes are disabled";

/// Human-readable error prose for internal cancellation/authority reason slugs (machine `"code"`
/// stays unchanged while `"error"` presents clean lowercase prose).
pub fn humanize_reason_code(code: &str) -> &'static str {
    match code {
        "read_only_mode" => READ_ONLY_ERROR,
        "estop_latched" | "estop_latched_locally" => {
            "emergency stop is latched; clear emergency stop before sending motion commands"
        }
        "estop_channel_unavailable" => "hardware emergency stop channel is unavailable",
        "estop_clear_in_progress" | "clear_already_in_progress" => {
            "emergency stop clear is already in progress"
        }
        "estop_clear_rejected" => "hardware rejected emergency stop clear",
        "estop_clear_uncorrelated" => {
            "emergency stop clear was not confirmed by a fresh hardware acknowledgement"
        }
        "estop_trip_unconfirmed" => "emergency stop trip has not been confirmed by hardware yet",
        "estop_re_tripped" => {
            "emergency stop re-tripped while clearing; verify hardware state before retrying"
        }
        "estop_still_latched" => "emergency stop is still latched on hardware",
        "no_pending_clear_transaction" => "no emergency stop clear transaction is in progress",
        "estop_clear_hal_boot_mismatch" => {
            "hardware restarted during emergency stop clear; retry with fresh state"
        }
        "estop_clear_epoch_mismatch" => {
            "emergency stop epoch changed during clear; retry with fresh state"
        }
        "stale_estop_snapshot" => {
            "emergency stop clear returned a stale or retired-boot snapshot; retry with fresh state"
        }
        "superseded_by_stop_or_release" => {
            "manual motion request was superseded by a concurrent stop or release"
        }
        "owner_operator_active" => "human operator currently holds physical control",
        "owner_agent_active" => "agent currently holds physical control",
        "domain_frozen_unknown" => {
            "motion domain is frozen after an indeterminate robot-core outcome; stop motion or clear as operator first"
        }
        "operator_authority_released" => "operator physical control was released",
        "operator_takeover_superseded" => "superseded by human operator takeover",
        "control_epoch_mismatch" => "control epoch changed; retry with fresh state",
        "authority_epoch_mismatch" => "robot-core authority epoch changed; retry with fresh state",
        "agent_host_disconnected" => "agent host is not connected",
        "agent_host_connected" => "agent host is connected; standalone voice writes are disabled",
        "voice_authority_revoked" => "voice motion control was revoked",
        "simulation_run_cancelled" => "scenario run was cancelled",
        "simulation_safety_epoch_changed" => "scenario run was superseded by a safety event",
        "superseded_during_launch" => "motion start was superseded before arming completed",
        "core_boot_or_topology_changed" => {
            "robot-core restarted or topology changed during the request"
        }
        "stale_generation" => "active motion generation changed before the command was sent",
        "empty_turn_text" => "message text cannot be empty",
        "agent_sse_backpressure" => "agent event queue is full; try again shortly",
        "turn_interrupted" => "voice turn was interrupted",
        "turn_superseded" => "agent turn was superseded by a newer user turn",
        "estop_preempted_turn" => "voice turn was preempted by emergency stop",
        "cross_origin_forbidden" => "cross-origin requests are not allowed",
        _ => "request could not be completed",
    }
}

/// Maps `ControlErrorCode` to a clean snake_case machine code without Rust `Debug` formatting.
pub const fn control_error_code_str(code: ControlErrorCode) -> &'static str {
    match code {
        ControlErrorCode::InvalidRequest => "invalid_request",
        ControlErrorCode::OutOfLimits => "out_of_limits",
        ControlErrorCode::UnauthorizedRole => "unauthorized_role",
        ControlErrorCode::PolicyNotFound => "policy_not_found",
        ControlErrorCode::PlaybackHandleNotFound => "playback_handle_not_found",
        ControlErrorCode::InternalError => "internal_error",
        ControlErrorCode::Timeout => "timeout",
        ControlErrorCode::Indeterminate => "core_indeterminate",
        ControlErrorCode::StaleGeneration => "stale_generation",
        ControlErrorCode::AuthorityEpochMismatch => "authority_epoch_mismatch",
        ControlErrorCode::SequenceViolation => "sequence_violation",
        ControlErrorCode::HoldSettledRevival => "hold_settled_revival",
        ControlErrorCode::StopNotAuthorized => "stop_not_authorized",
        ControlErrorCode::SafetyInhibited => "safety_inhibited",
        ControlErrorCode::ReleaseMismatch => "release_mismatch",
    }
}

/// Unified HTTP response body supporting both single-buffer responses and true streaming SSE.
pub enum AppBody {
    Once(Option<Bytes>),
    Stream(tokio::sync::mpsc::Receiver<Bytes>),
}

impl AppBody {
    pub fn from_bytes(b: Bytes) -> Self {
        Self::Once(Some(b))
    }

    pub fn empty() -> Self {
        Self::Once(None)
    }
}

impl Body for AppBody {
    type Data = Bytes;
    type Error = Infallible;

    fn poll_frame(
        mut self: Pin<&mut Self>,
        cx: &mut Context<'_>,
    ) -> Poll<Option<std::result::Result<Frame<Self::Data>, Self::Error>>> {
        match &mut *self {
            Self::Once(slot) => Poll::Ready(slot.take().map(|b| Ok(Frame::data(b)))),
            Self::Stream(rx) => match rx.poll_recv(cx) {
                Poll::Ready(Some(chunk)) => Poll::Ready(Some(Ok(Frame::data(chunk)))),
                Poll::Ready(None) => Poll::Ready(None),
                Poll::Pending => Poll::Pending,
            },
        }
    }

    fn is_end_stream(&self) -> bool {
        matches!(self, Self::Once(None))
    }

    fn size_hint(&self) -> hyper::body::SizeHint {
        match self {
            Self::Once(Some(b)) => hyper::body::SizeHint::with_exact(b.len() as u64),
            Self::Once(None) => hyper::body::SizeHint::with_exact(0),
            Self::Stream(_) => hyper::body::SizeHint::default(),
        }
    }
}

pub fn json_response(status: StatusCode, body: &Value) -> Response<AppBody> {
    let bytes = serde_json::to_vec(body).unwrap_or_else(|_| b"{}".to_vec());
    let mut resp = Response::new(AppBody::from_bytes(Bytes::from(bytes)));
    *resp.status_mut() = status;
    resp.headers_mut().insert(
        header::CONTENT_TYPE,
        HeaderValue::from_static("application/json; charset=utf-8"),
    );
    if let Ok(hv) = HeaderValue::from_str(&monotonic_ns().to_string()) {
        resp.headers_mut().insert("X-Monotonic-Ns", hv);
    }
    resp
}

pub fn html_response(html: String) -> Response<AppBody> {
    let mut resp = Response::new(AppBody::from_bytes(Bytes::from(html)));
    resp.headers_mut().insert(
        header::CONTENT_TYPE,
        HeaderValue::from_static("text/html; charset=utf-8"),
    );
    resp.headers_mut()
        .insert(header::CACHE_CONTROL, HeaderValue::from_static("no-store"));
    resp
}

pub fn sse_response(body: AppBody) -> Response<AppBody> {
    let mut resp = Response::new(body);
    resp.headers_mut().insert(
        header::CONTENT_TYPE,
        HeaderValue::from_static("text/event-stream; charset=utf-8"),
    );
    resp.headers_mut()
        .insert(header::CACHE_CONTROL, HeaderValue::from_static("no-cache"));
    resp.headers_mut()
        .insert("X-Accel-Buffering", HeaderValue::from_static("no"));
    resp
}

pub async fn spawn_blocking_http<F>(f: F) -> Response<AppBody>
where
    F: FnOnce() -> Response<AppBody> + Send + 'static,
{
    tokio::task::spawn_blocking(f).await.unwrap_or_else(|e| {
        json_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            &json!({ "ok": false, "error": e.to_string() }),
        )
    })
}

/// Canonical `robot-core` `ControlErrorCode -> HTTP StatusCode` mapping shared across ingress.
pub const fn control_error_to_status(code: ControlErrorCode) -> StatusCode {
    match code {
        ControlErrorCode::InvalidRequest | ControlErrorCode::OutOfLimits => StatusCode::BAD_REQUEST,
        ControlErrorCode::UnauthorizedRole => StatusCode::FORBIDDEN,
        ControlErrorCode::PolicyNotFound | ControlErrorCode::PlaybackHandleNotFound => {
            StatusCode::NOT_FOUND
        }
        ControlErrorCode::InternalError => StatusCode::INTERNAL_SERVER_ERROR,
        ControlErrorCode::Timeout | ControlErrorCode::Indeterminate => StatusCode::GATEWAY_TIMEOUT,
        ControlErrorCode::StaleGeneration
        | ControlErrorCode::AuthorityEpochMismatch
        | ControlErrorCode::SequenceViolation
        | ControlErrorCode::HoldSettledRevival
        | ControlErrorCode::StopNotAuthorized
        | ControlErrorCode::SafetyInhibited
        | ControlErrorCode::ReleaseMismatch => StatusCode::CONFLICT,
    }
}

/// Maps a non-ready [`MotionGate`] to an honest HTTP 409 Conflict JSON response.
pub fn motion_gate_err_to_http(gate: MotionGate) -> Response<AppBody> {
    json_response(
        StatusCode::CONFLICT,
        &json!({
            "ok": false,
            "code": gate.as_code(),
            "motion_gate": gate,
            "error": gate.as_reason(),
        }),
    )
}

/// Maps a structured [`CoreCallError`] to HTTP, preserving `Cancelled` (`409`) and
/// `Indeterminate` (`504`) semantics.
pub fn core_call_err_to_http(err: &CoreCallError) -> Response<AppBody> {
    match err {
        CoreCallError::Cancelled(code) => json_response(
            StatusCode::CONFLICT,
            &json!({
                "ok": false,
                "code": code,
                "error": humanize_reason_code(code),
            }),
        ),
        CoreCallError::Indeterminate(_) => json_response(
            StatusCode::GATEWAY_TIMEOUT,
            &json!({
                "ok": false,
                "code": "command_indeterminate",
                "indeterminate": true,
                "error": err.to_string(),
            }),
        ),
        CoreCallError::NotConfigured | CoreCallError::Transport(_) => json_response(
            StatusCode::BAD_GATEWAY,
            &json!({ "ok": false, "error": err.to_string() }),
        ),
    }
}

/// Maps `robot-core` `ControlResponse` to HTTP status/JSON, ensuring `Rejected` never returns 200.
pub fn core_response_to_http(resp: ControlResponse) -> Response<AppBody> {
    match resp {
        ControlResponse::Rejected {
            code,
            message,
            current_generation,
        } => json_response(
            control_error_to_status(code),
            &json!({
                "ok": false,
                "code": control_error_code_str(code),
                "reason": message,
                "error": message,
                "current_generation": current_generation,
            }),
        ),
        other => json_response(StatusCode::OK, &json!({ "ok": true, "response": other })),
    }
}

pub async fn read_json_body<T: for<'de> Deserialize<'de>>(req: Request<Incoming>) -> Result<T> {
    let collected = req.into_body().collect().await?.to_bytes();
    if collected.len() > 256 * 1024 {
        bail!("HTTP body exceeds 256 KiB limit");
    }
    Ok(serde_json::from_slice(&collected)?)
}

/// Reads an optional JSON request body: returns `Ok(T::default())` ONLY when the body is empty
/// (or ASCII whitespace); malformed JSON, I/O errors, or oversized payloads fail closed (P1-24).
pub async fn read_optional_json_body<T: Default + for<'de> Deserialize<'de>>(
    req: Request<Incoming>,
) -> Result<T> {
    let collected = req.into_body().collect().await?.to_bytes();
    if collected.len() > 256 * 1024 {
        bail!("HTTP body exceeds 256 KiB limit");
    }
    if collected.iter().all(u8::is_ascii_whitespace) {
        return Ok(T::default());
    }
    Ok(serde_json::from_slice(&collected)?)
}
