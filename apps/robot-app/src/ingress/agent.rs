// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Layer 5 standalone Web text Agent HTTP routes (zero Realtime relay dependency).

use std::sync::Arc;

use http::{Request, Response, StatusCode};
use hyper::body::Incoming;
use serde::Deserialize;
use serde_json::json;

use crate::{
    bootstrap::AppContext,
    http_common::{AppBody, humanize_reason_code, json_response, read_json_body},
};

pub async fn handle_web_agent_turn(
    ctx: Arc<AppContext>,
    req: Request<Incoming>,
) -> Response<AppBody> {
    #[derive(Deserialize)]
    struct TurnBody {
        text: String,
    }
    let Ok(body) = read_json_body::<TurnBody>(req).await else {
        return json_response(
            StatusCode::BAD_REQUEST,
            &json!({ "ok": false, "code": "invalid_json", "error": "invalid JSON" }),
        );
    };
    match ctx.agent_hub.enqueue_user_turn("web_text", &body.text) {
        Ok((turn_id, control_epoch, owner_mode)) => json_response(
            StatusCode::ACCEPTED,
            &json!({
                "ok": true,
                "turn_id": turn_id,
                "control_epoch": control_epoch,
                "owner_mode": owner_mode,
            }),
        ),
        Err(code) => {
            let status = if code == "empty_turn_text" {
                StatusCode::BAD_REQUEST
            } else {
                StatusCode::SERVICE_UNAVAILABLE
            };
            json_response(
                status,
                &json!({ "ok": false, "code": code, "error": humanize_reason_code(code) }),
            )
        }
    }
}

pub fn handle_web_agent_release_operator(ctx: &AppContext) -> Response<AppBody> {
    let authority = ctx.authority.release_operator();
    json_response(
        StatusCode::OK,
        &json!({ "ok": true, "authority": authority }),
    )
}
