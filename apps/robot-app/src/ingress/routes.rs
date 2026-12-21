// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Top-level HTTP router, same-origin enforcement, static assets,
//! and `/favicon.ico` (`204`), with zero scattered simulation cfg gates.

use std::{convert::Infallible, net::SocketAddr, sync::Arc};

use bytes::Bytes;
use http::{HeaderMap, HeaderValue, Method, Request, Response, StatusCode, header};
use hyper::body::Incoming;
use hyper_util::rt::TokioIo;
#[cfg(feature = "simulation")]
use serde_json::Value;
use serde_json::json;
use tokio_tungstenite::tungstenite::handshake::derive_accept_key;

#[cfg(feature = "simulation")]
use crate::http_common::read_json_body;
#[cfg(feature = "simulation")]
use crate::simulation::{SceneGetOutcome, SceneGetRoute, ScenePostAction};
use crate::{
    bootstrap::AppContext,
    http_common::{
        AppBody, READ_ONLY_ERROR, html_response, humanize_reason_code, json_response,
        spawn_blocking_http,
    },
    tasks::ExitKind,
    voice::run_voice_ws_session,
};

use super::{
    agent::{handle_web_agent_release_operator, handle_web_agent_turn},
    assets, control, events, gimbal,
    media::{self, CameraRouteMode},
    recorder, setup, skills,
};

const APP_VERSION: &str = concat!("v", env!("CARGO_PKG_VERSION"));

fn console_instance_mismatched(headers: &HeaderMap, current_instance: &str) -> bool {
    headers
        .get("X-Console-Instance")
        .and_then(|v| v.to_str().ok())
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .is_some_and(|client_id| client_id != current_instance)
}

fn attach_instance_headers(
    mut resp: Response<AppBody>,
    instance_id: &str,
    changed: bool,
) -> Response<AppBody> {
    if let Ok(hv) = HeaderValue::from_str(instance_id) {
        resp.headers_mut().insert("X-Console-Instance", hv);
    }
    if changed {
        resp.headers_mut()
            .insert("X-Console-Changed", HeaderValue::from_static("true"));
    }
    resp
}

/// Checks that any `Origin` header matches the request `Host` header (case-insensitive host[:port]).
pub fn check_same_origin(headers: &HeaderMap) -> bool {
    let Some(origin_val) = headers.get(header::ORIGIN) else {
        return true;
    };
    let Ok(origin) = origin_val.to_str() else {
        return false;
    };
    let Some(host_val) = headers.get(header::HOST) else {
        return false;
    };
    let Ok(host) = host_val.to_str() else {
        return false;
    };
    let origin_host = origin
        .strip_prefix("http://")
        .or_else(|| origin.strip_prefix("https://"))
        .map(|rest| rest.split('/').next().unwrap_or(""));
    match origin_host {
        Some(oh) if !oh.is_empty() => oh.eq_ignore_ascii_case(host.trim()),
        _ => false,
    }
}

fn cross_origin_response() -> Response<AppBody> {
    json_response(
        StatusCode::FORBIDDEN,
        &json!({
            "ok": false,
            "code": "cross_origin_forbidden",
            "error": humanize_reason_code("cross_origin_forbidden"),
        }),
    )
}

fn read_only_response() -> Response<AppBody> {
    json_response(
        StatusCode::FORBIDDEN,
        &json!({
            "ok": false,
            "code": "read_only_mode",
            "error": READ_ONLY_ERROR,
        }),
    )
}

fn not_found_response() -> Response<AppBody> {
    json_response(
        StatusCode::NOT_FOUND,
        &json!({ "ok": false, "error": "not found" }),
    )
}

pub async fn handle_http(
    ctx: Arc<AppContext>,
    req: Request<Incoming>,
    _peer_addr: SocketAddr,
) -> std::result::Result<Response<AppBody>, Infallible> {
    let instance_changed = console_instance_mismatched(req.headers(), &ctx.instance_id);
    let instance_id = ctx.instance_id.clone();
    let resp = dispatch_http(ctx, req).await;
    Ok(attach_instance_headers(
        resp,
        &instance_id,
        instance_changed,
    ))
}

async fn dispatch_http(ctx: Arc<AppContext>, req: Request<Incoming>) -> Response<AppBody> {
    let method = req.method().clone();
    let path = req.uri().path().to_owned();
    let query = req.uri().query().unwrap_or("").to_owned();

    if method == Method::GET {
        return handle_get_or_ws(ctx, req, &path, &query).await;
    }
    if matches!(method, Method::POST | Method::PUT | Method::DELETE)
        && !check_same_origin(req.headers())
    {
        return cross_origin_response();
    }
    if method == Method::POST {
        return handle_post_route(ctx, req, &path).await;
    }
    not_found_response()
}

async fn handle_get_or_ws(
    ctx: Arc<AppContext>,
    req: Request<Incoming>,
    path: &str,
    query: &str,
) -> Response<AppBody> {
    if path == "/api/voice/ws" {
        return handle_voice_ws(ctx, req);
    }
    match path {
        "/" | "/index.html" => html_response(assets::render_index_html(
            &ctx.instance_id,
            ctx.scene.backend_label(),
            APP_VERSION,
            ctx.scene.has_world(),
        )),
        "/setup" => html_response(assets::render_setup_html(
            &ctx.instance_id,
            ctx.scene.backend_label(),
            APP_VERSION,
        )),
        "/favicon.ico" => {
            let mut resp = Response::new(AppBody::empty());
            *resp.status_mut() = StatusCode::NO_CONTENT;
            resp
        }
        "/api/events" => events::handle_events_sse(ctx, query).await,
        "/api/media/camera" => {
            media::handle_camera_snapshot_get(ctx, CameraRouteMode::Preview, query.to_owned()).await
        }
        "/api/media/camera/snapshot" => {
            media::handle_camera_snapshot_get(ctx, CameraRouteMode::Snapshot, query.to_owned())
                .await
        }
        "/api/skills/catalog" => skills::handle_catalog_get(&ctx),
        _ => handle_static_or_scene_get(ctx, path.to_owned()).await,
    }
}

async fn handle_static_or_scene_get(ctx: Arc<AppContext>, path: String) -> Response<AppBody> {
    if let Some(asset) = assets::lookup_static_asset(&path) {
        let mut resp = Response::new(AppBody::from_bytes(Bytes::from_static(asset.body)));
        resp.headers_mut().insert(
            header::CONTENT_TYPE,
            HeaderValue::from_static(asset.content_type),
        );
        let cache = if path.starts_with("/vendor/") {
            "public, max-age=31536000, immutable"
        } else {
            "no-store"
        };
        resp.headers_mut()
            .insert(header::CACHE_CONTROL, HeaderValue::from_static(cache));
        return resp;
    }
    if let Some(rel) = path.strip_prefix("/api/media/robot/")
        && let Some(preview) = ctx.robot_preview.as_ref()
    {
        if rel == "manifest" {
            let mut resp = Response::new(AppBody::from_bytes(preview.manifest_bytes()));
            resp.headers_mut().insert(
                header::CONTENT_TYPE,
                HeaderValue::from_static("application/json; charset=utf-8"),
            );
            resp.headers_mut()
                .insert(header::CACHE_CONTROL, HeaderValue::from_static("no-store"));
            return resp;
        }
        let preview_owned = Arc::clone(preview);
        let rel_owned = rel.to_owned();
        return spawn_blocking_http(move || {
            if let Some((bytes, kind)) = preview_owned.read_asset(&rel_owned) {
                let mut resp = Response::new(AppBody::from_bytes(bytes));
                resp.headers_mut().insert(
                    header::CONTENT_TYPE,
                    HeaderValue::from_static(kind.content_type()),
                );
                resp.headers_mut().insert(
                    header::CACHE_CONTROL,
                    HeaderValue::from_static("public, max-age=31536000, immutable"),
                );
                return resp;
            }
            not_found_response()
        })
        .await;
    }
    #[cfg(feature = "simulation")]
    {
        let is_world_scene = path == "/api/simulation/world/scene";
        let asset_name = path
            .strip_prefix("/api/simulation/world/assets/")
            .map(str::to_owned);
        if is_world_scene || asset_name.is_some() {
            return spawn_blocking_http(move || {
                let route = if is_world_scene {
                    SceneGetRoute::WorldScene
                } else {
                    SceneGetRoute::WorldAsset(asset_name.as_deref().unwrap_or(""))
                };
                if let Some(scene_out) = ctx.scene.dispatch_get_route(route) {
                    return match scene_out {
                        SceneGetOutcome::Json(status, val) => json_response(status, &val),
                        SceneGetOutcome::OctetStream(bytes) => {
                            let mut resp = Response::new(AppBody::from_bytes(Bytes::from(bytes)));
                            resp.headers_mut().insert(
                                header::CONTENT_TYPE,
                                HeaderValue::from_static("application/octet-stream"),
                            );
                            resp.headers_mut().insert(
                                header::CACHE_CONTROL,
                                HeaderValue::from_static("public, max-age=31536000, immutable"),
                            );
                            resp
                        }
                    };
                }
                not_found_response()
            })
            .await;
        }
    }
    not_found_response()
}

/// Upgrades a same-origin `GET /api/voice/ws` request to a WebSocket session.
pub fn handle_voice_ws(ctx: Arc<AppContext>, req: Request<Incoming>) -> Response<AppBody> {
    if !check_same_origin(req.headers()) {
        return cross_origin_response();
    }
    let Some(ws_key) = req
        .headers()
        .get(header::SEC_WEBSOCKET_KEY)
        .and_then(|v| v.to_str().ok())
        .map(str::to_owned)
    else {
        return json_response(
            StatusCode::BAD_REQUEST,
            &json!({ "ok": false, "error": "missing Sec-WebSocket-Key header" }),
        );
    };
    let accept_key = derive_accept_key(ws_key.as_bytes());
    let deps = ctx.voice_session_deps();
    tokio::spawn(async move {
        if let Ok(upgraded) = hyper::upgrade::on(req).await {
            run_voice_ws_session(deps, TokioIo::new(upgraded)).await;
        }
    });

    let mut resp = Response::new(AppBody::empty());
    *resp.status_mut() = StatusCode::SWITCHING_PROTOCOLS;
    resp.headers_mut()
        .insert(header::UPGRADE, HeaderValue::from_static("websocket"));
    resp.headers_mut()
        .insert(header::CONNECTION, HeaderValue::from_static("Upgrade"));
    if let Ok(hv) = HeaderValue::from_str(&accept_key) {
        resp.headers_mut().insert(header::SEC_WEBSOCKET_ACCEPT, hv);
    }
    resp
}

/// Single typed POST route table uniting path matching, typed mode selection,
/// and exhaustive `--read-only` enforcement.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum PostRoute {
    EstopTrip,
    EstopClear,
    SkillPreparePose,
    SkillStart,
    SkillInput,
    SkillExit(ExitKind),
    ManualJog,
    Gimbal,
    #[cfg(feature = "simulation")]
    SimResetPose,
    MediaStreams,
    MediaFlushPlayback,
    RecorderStart,
    RecorderStop,
    RecorderInspect {
        prepare_core: bool,
    },
    RecorderStartPlayback,
    SetupSelftest,
    SetupImuCheck,
    AgentTurn,
    AgentReleaseOperator,
    #[cfg(feature = "simulation")]
    SimAction(ScenePostAction),
}

impl PostRoute {
    fn parse(path: &str) -> Option<Self> {
        match path {
            "/api/estop/trip" => Some(Self::EstopTrip),
            "/api/estop/clear" => Some(Self::EstopClear),
            "/api/skills/prepare-pose" => Some(Self::SkillPreparePose),
            "/api/skills/start" => Some(Self::SkillStart),
            "/api/skills/input" => Some(Self::SkillInput),
            "/api/skills/stop" => Some(Self::SkillExit(ExitKind::Stop)),
            "/api/control/release" => Some(Self::SkillExit(ExitKind::Release)),
            "/api/control/manual/jog" => Some(Self::ManualJog),
            "/api/control/gimbal" => Some(Self::Gimbal),
            #[cfg(feature = "simulation")]
            "/api/simulation/reset-pose" => Some(Self::SimResetPose),
            "/api/media/streams" => Some(Self::MediaStreams),
            "/api/media/flush-playback" => Some(Self::MediaFlushPlayback),
            "/api/recorder/start" => Some(Self::RecorderStart),
            "/api/recorder/stop" => Some(Self::RecorderStop),
            "/api/recorder/inspect" => Some(Self::RecorderInspect {
                prepare_core: false,
            }),
            "/api/recorder/prepare-playback" => Some(Self::RecorderInspect { prepare_core: true }),
            "/api/recorder/start-playback" => Some(Self::RecorderStartPlayback),
            "/api/setup/selftest" => Some(Self::SetupSelftest),
            "/api/setup/imu-check" => Some(Self::SetupImuCheck),
            "/api/agent/turn" => Some(Self::AgentTurn),
            "/api/agent/release-operator" => Some(Self::AgentReleaseOperator),
            #[cfg(feature = "simulation")]
            "/api/simulation/world/interact" => {
                Some(Self::SimAction(ScenePostAction::WorldInteract))
            }
            #[cfg(feature = "simulation")]
            "/api/simulation/world/multi-robot" => {
                Some(Self::SimAction(ScenePostAction::WorldMultiRobot))
            }
            _ => None,
        }
    }

    const fn blocked_in_read_only(self) -> bool {
        match self {
            Self::EstopClear
            | Self::SkillPreparePose
            | Self::SkillStart
            | Self::SkillInput
            | Self::ManualJog
            | Self::RecorderStartPlayback => true,
            #[cfg(feature = "simulation")]
            Self::SimResetPose | Self::SimAction(_) => true,
            Self::EstopTrip
            | Self::SkillExit(_)
            | Self::Gimbal
            | Self::MediaStreams
            | Self::MediaFlushPlayback
            | Self::RecorderStart
            | Self::RecorderStop
            | Self::RecorderInspect { .. }
            | Self::SetupSelftest
            | Self::SetupImuCheck
            | Self::AgentTurn
            | Self::AgentReleaseOperator => false,
        }
    }
}

async fn handle_post_route(
    ctx: Arc<AppContext>,
    req: Request<Incoming>,
    path: &str,
) -> Response<AppBody> {
    let Some(route) = PostRoute::parse(path) else {
        return not_found_response();
    };
    if ctx.read_only && route.blocked_in_read_only() {
        return read_only_response();
    }
    match route {
        PostRoute::EstopTrip => control::handle_estop_trip(ctx).await,
        PostRoute::EstopClear => control::handle_estop_clear(ctx, req).await,
        PostRoute::SkillPreparePose => skills::handle_prepare_pose(ctx, req).await,
        PostRoute::SkillStart => skills::handle_skill_start(ctx, req).await,
        PostRoute::SkillInput => skills::handle_skill_input(ctx, req).await,
        PostRoute::SkillExit(kind) => skills::handle_skill_exit(ctx, req, kind).await,
        PostRoute::ManualJog => control::handle_manual_jog(ctx, req).await,
        PostRoute::Gimbal => gimbal::handle_gimbal(ctx, req).await,
        #[cfg(feature = "simulation")]
        PostRoute::SimResetPose => control::handle_pose_reset(ctx, req).await,
        PostRoute::MediaStreams => media::handle_media_streams(ctx, req).await,
        PostRoute::MediaFlushPlayback => media::handle_flush_playback(ctx).await,
        PostRoute::RecorderStart => recorder::handle_recorder_start(ctx, req).await,
        PostRoute::RecorderStop => recorder::handle_recorder_stop(ctx).await,
        PostRoute::RecorderInspect { prepare_core } => {
            recorder::handle_recorder_inspect_or_prepare(ctx, req, prepare_core).await
        }
        PostRoute::RecorderStartPlayback => recorder::handle_start_playback(ctx, req).await,
        PostRoute::SetupSelftest => setup::handle_selftest(ctx).await,
        PostRoute::SetupImuCheck => setup::handle_imu_check(ctx).await,
        PostRoute::AgentTurn => handle_web_agent_turn(ctx, req).await,
        PostRoute::AgentReleaseOperator => handle_web_agent_release_operator(&ctx),
        #[cfg(feature = "simulation")]
        PostRoute::SimAction(action) => {
            let body = read_json_body::<Value>(req).await.unwrap_or(Value::Null);
            spawn_blocking_http(move || {
                if let Some((status, val)) = ctx.scene.dispatch_post_action(action, body) {
                    return json_response(status, &val);
                }
                not_found_response()
            })
            .await
        }
    }
}
