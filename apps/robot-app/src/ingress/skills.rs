// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! HTTP skill catalog (direct in-process `onboard-skill-sdk` SSOT) and start/input/exit handlers.

use std::{collections::BTreeMap, sync::Arc};

use http::{Request, Response, StatusCode};
use hyper::body::Incoming;
use onboard_robot_control_sdk::ControlResponse;
use serde::Deserialize;
use serde_json::{Map, Value, json};

use crate::{
    bootstrap::AppContext,
    http_common::{
        AppBody, core_response_to_http, humanize_reason_code, json_response,
        motion_gate_err_to_http, read_json_body, read_optional_json_body, spawn_blocking_http,
    },
    safety::authority::MotionDomain,
    tasks::{
        CompensatedReleaseOutcome, ExitKind, SceneFailurePolicy, SkillInputTarget,
        SkillInterfaceSummary,
    },
};

pub fn handle_catalog_get(ctx: &Arc<AppContext>) -> Response<AppBody> {
    let Some(catalog) = ctx.tasks.catalog() else {
        return json_response(
            StatusCode::SERVICE_UNAVAILABLE,
            &json!({
                "ok": false,
                "code": "skill_catalog_unconfigured",
                "skills": [],
                "error": "skill catalog is not configured",
            }),
        );
    };
    let preloaded_policies = ctx
        .sampler
        .cached_platform_info()
        .map(|info| info.policies)
        .filter(|policies| !policies.is_empty());
    let skills: Vec<Value> = catalog
        .skills()
        .values()
        .filter(|bundle| {
            preloaded_policies
                .as_ref()
                .is_none_or(|policies| policies.iter().any(|p| p.policy_id == bundle.skill_id()))
        })
        .map(|bundle| {
            let id = bundle.entry.identity.as_ref();
            let meta = bundle.entry.metadata.as_ref();
            let iface = SkillInterfaceSummary::from_bundle(bundle).map(|summary| {
                let channels: Vec<Value> = summary
                    .channels
                    .iter()
                    .map(|ch| {
                        let mut hotkeys = Map::new();
                        if let Some(inc) = ch.hotkey_inc.as_deref() {
                            hotkeys.insert("inc".into(), json!(inc));
                        }
                        if let Some(dec) = ch.hotkey_dec.as_deref() {
                            hotkeys.insert("dec".into(), json!(dec));
                        }
                        let mut ch_json = json!({
                            "id": ch.id,
                            "label": ch.label,
                            "unit": ch.unit,
                            "dynamics": ch.dynamics.as_str(),
                            "reference_frame": ch.reference_frame,
                            "scale_exp": ch.scale_exp,
                            "min_ticks": ch.min_ticks,
                            "max_ticks": ch.max_ticks,
                            "origin_ticks": ch.origin_ticks,
                            "default_ticks": ch.default_ticks,
                            "step_ticks": ch.step_ticks,
                            "ui_step_ticks": ch.ui_step_ticks,
                        });
                        if !hotkeys.is_empty()
                            && let Some(obj) = ch_json.as_object_mut()
                        {
                            obj.insert("hotkeys".into(), Value::Object(hotkeys));
                        }
                        ch_json
                    })
                    .collect();
                json!({
                    "execution_model": summary.execution_model.as_str(),
                    "stop_behavior": summary.stop_behavior.as_str(),
                    "arm_safety_reflex": summary.arm_safety_reflex,
                    "channels": channels,
                })
            });
            let warnings: Vec<Value> = meta
                .map(|m| {
                    m.required_warnings
                        .iter()
                        .map(|w| json!({ "id": w.id, "text": w.text }))
                        .collect()
                })
                .unwrap_or_default();
            let policy = bundle.entry.policy.as_ref();
            let entry_pose = policy
                .and_then(|p| p.entry_pose.as_ref())
                .map(|ep| ep.pose_id.as_str());
            let receiver_skill_id = policy.and_then(|p| p.receiver_skill_id.as_deref());
            json!({
                "skill_id": bundle.skill_id(),
                "version": id.map_or("", |i| i.version.as_str()),
                "display_name": meta.map_or(bundle.skill_id(), |m| m.display_name.as_str()),
                "description": meta.map_or("", |m| m.description.as_str()),
                "operating_scope": id.map_or("", |i| i.operating_scope.as_str()),
                "board_motion_allowed": bundle.verification.board_motion_allowed,
                "physical_effect_passed": bundle.verification.physical_effect_passed,
                "maturity": meta.map_or("stable", |m| m.maturity.as_str()),
                "experimental": meta.is_some_and(|m| m.experimental),
                "voice_visible": meta.is_some_and(|m| m.voice_visible),
                "entry_pose": entry_pose,
                "receiver_skill_id": receiver_skill_id,
                "warnings": warnings,
                "interface": iface,
            })
        })
        .collect();
    let release = json!({
        "catalog_generation": catalog.catalog_generation(),
    });
    json_response(
        StatusCode::OK,
        &json!({ "ok": true, "release": release, "skills": skills }),
    )
}

pub async fn handle_prepare_pose(
    ctx: Arc<AppContext>,
    req: Request<Incoming>,
) -> Response<AppBody> {
    #[derive(Deserialize)]
    struct PrepareBody {
        skill_id: String,
    }
    let Ok(body) = read_json_body::<PrepareBody>(req).await else {
        return json_response(
            StatusCode::BAD_REQUEST,
            &json!({ "ok": false, "code": "invalid_json", "error": "invalid JSON" }),
        );
    };
    let gate = ctx.estop.motion_gate();
    if !gate.is_ready() {
        return motion_gate_err_to_http(gate);
    }
    let skill_id = body.skill_id;
    if skill_id.trim().is_empty() {
        return json_response(
            StatusCode::BAD_REQUEST,
            &json!({ "ok": false, "code": "missing_skill_id", "error": "missing skill_id" }),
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
        match ctx.tasks.execute_prepare_policy_pose(&skill_id, &permit) {
            Ok(payload) => json_response(StatusCode::OK, &payload),
            Err(err) => err.into_http_response(),
        }
    })
    .await
}

pub async fn handle_skill_start(ctx: Arc<AppContext>, req: Request<Incoming>) -> Response<AppBody> {
    #[derive(Deserialize)]
    struct StartBody {
        skill_id: String,
    }
    let Ok(body) = read_json_body::<StartBody>(req).await else {
        return json_response(
            StatusCode::BAD_REQUEST,
            &json!({ "ok": false, "code": "invalid_json", "error": "invalid JSON" }),
        );
    };
    let gate = ctx.estop.motion_gate();
    if !gate.is_ready() {
        return motion_gate_err_to_http(gate);
    }
    let skill_id = body.skill_id;
    // P1: Validate non-empty & catalog-known skill_id fail-fast BEFORE taking authority (`TakeAuthority`).
    if let Err(err) = ctx.tasks.validate_known_skill_id(&skill_id) {
        return err.into_http_response();
    }
    spawn_blocking_http(move || {
        // so `expected_generation` binds to the post-takeover generation.
        let mut permit = match ctx.claim_operator_permit(MotionDomain::Body) {
            Ok(p) => p,
            Err((code, error)) => {
                return json_response(
                    StatusCode::SERVICE_UNAVAILABLE,
                    &json!({ "ok": false, "code": code, "error": error }),
                );
            }
        };
        let launch = match ctx.tasks.freeze_skill_start_at_ingress(&skill_id) {
            Ok(l) => l,
            Err(err) => return err.into_http_response(),
        };
        if let Err(reason) = ctx
            .authority
            .sync_operator_permit_core_fence(&mut permit, launch.frozen_intent.expected_boot_id)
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
        match ctx.tasks.execute_frozen_skill_start(
            launch,
            &permit,
            SceneFailurePolicy::FailClosed,
            true,
        ) {
            Ok(outcome) if outcome.superseded_after_accept => {
                let comp_unknown = outcome
                    .compensation
                    .as_ref()
                    .is_some_and(CompensatedReleaseOutcome::is_unknown);
                let status = if comp_unknown {
                    StatusCode::GATEWAY_TIMEOUT
                } else {
                    StatusCode::CONFLICT
                };
                let code = if comp_unknown {
                    "superseded_compensation_indeterminate"
                } else {
                    "superseded_during_launch"
                };
                json_response(
                    status,
                    &json!({
                        "ok": false,
                        "code": code,
                        "error": outcome
                            .compensation
                            .as_ref()
                            .and_then(CompensatedReleaseOutcome::error_message)
                            .unwrap_or_else(|| humanize_reason_code("superseded_during_launch").into()),
                        "skill_id": outcome.skill_id,
                        "generation": outcome.generation,
                        "superseded_after_accept": true,
                        "compensated_release_sent": outcome.compensated_release_sent,
                        "compensation_status": outcome.compensation.as_ref().map(CompensatedReleaseOutcome::status_str),
                    }),
                )
            }
            Ok(outcome) => json_response(StatusCode::OK, &outcome.to_json()),
            Err(err) => err.into_http_response(),
        }
    })
    .await
}

pub async fn handle_skill_input(ctx: Arc<AppContext>, req: Request<Incoming>) -> Response<AppBody> {
    #[derive(Deserialize)]
    struct InputBody {
        channels: BTreeMap<String, i64>,
        #[serde(default)]
        generation: Option<u64>,
    }
    let Ok(body) = read_json_body::<InputBody>(req).await else {
        return json_response(
            StatusCode::BAD_REQUEST,
            &json!({ "ok": false, "code": "invalid_json", "error": "invalid JSON" }),
        );
    };
    let gate = ctx.estop.motion_gate();
    if !gate.is_ready() {
        return motion_gate_err_to_http(gate);
    }
    let expected_generation = body.generation;
    let channels = body.channels;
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
        match ctx.tasks.execute_skill_input(
            &channels,
            SkillInputTarget::OperatorDynamic {
                expected_generation,
            },
            &permit,
        ) {
            Ok(resp) => core_response_to_http(resp),
            Err(err) => err.into_http_response(),
        }
    })
    .await
}

pub async fn handle_skill_exit(
    ctx: Arc<AppContext>,
    req: Request<Incoming>,
    kind: ExitKind,
) -> Response<AppBody> {
    #[derive(Default, Deserialize)]
    struct ExitBody {
        #[serde(default)]
        generation: Option<u64>,
    }
    // P1-24: Reject malformed JSON fail-closed with 400 Bad Request; NEVER fall back to global Release.
    let Ok(body) = read_optional_json_body::<ExitBody>(req).await else {
        return json_response(
            StatusCode::BAD_REQUEST,
            &json!({ "ok": false, "code": "invalid_json", "error": "invalid JSON" }),
        );
    };
    let expected_generation = body.generation;
    // P0-06: Fence queued pre-Release manual slider requests immediately at HTTP ingress.
    let _ = ctx.authority.fence_body_stop();
    spawn_blocking_http(move || {
        let tx = ctx
            .tasks
            .execute_operator_body_exit(kind, expected_generation);
        match tx.raw_response {
            Some(resp @ ControlResponse::Accepted { generation }) => json_response(
                StatusCode::OK,
                &json!({
                    "ok": true,
                    "status": tx.outcome.voice_status(),
                    "stop_confirmed": tx.outcome.is_confirmed_stopped(),
                    "generation": generation,
                    "response": resp,
                }),
            ),
            Some(other) => core_response_to_http(other),
            None => json_response(
                tx.http_status,
                &json!({
                    "ok": false,
                    "status": tx.outcome.voice_status(),
                    "stop_confirmed": false,
                    "code": tx.code.unwrap_or_else(|| "core_rpc_failed".into()),
                    "error": tx.error.unwrap_or_else(|| "body exit failed".into()),
                }),
            ),
        }
    })
    .await
}
