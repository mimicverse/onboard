// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Standard `HTTP/1.1 + SSE over UDS` server (`/run/onboard-app/agent.sock` + `SO_PEERCRED`).
//! Strictly acyclic: imports only `http_common` and `super::{hub, actions, capabilities, common}`.
//!
//! Attaches uniform session headers (`X-App-Instance`, `X-Boot-Id`, `X-Control-Epoch`,
//! `X-Vision-Gen`) to EVERY `/agent/*` response and serves `GET /agent/state` from fresh
//! cached telemetry (`< 2 * control_period_ns`), falling back to `refresh()` only when cold/stale.

use std::{
    convert::Infallible,
    fs,
    os::unix::fs::{MetadataExt, PermissionsExt},
    path::{Path, PathBuf},
    sync::Arc,
    time::Duration,
};

use anyhow::{Context, Result, ensure};
use bytes::Bytes;
use http::{HeaderValue, Method, Request, Response, StatusCode, header};
use hyper::{body::Incoming, server::conn::http1, service::service_fn};
use hyper_util::rt::TokioIo;
use onboard_hardware_sdk::{clock::monotonic_ns, transport::is_forbidden_unix_socket_path};
use serde::Deserialize;
use serde_json::json;
use tokio::net::UnixListener;

use crate::{
    http_common::{AppBody, json_response, read_json_body, spawn_blocking_http, sse_response},
    media::{AiVisionJpegError, DEFAULT_AI_VISION_MAX_AGE_NS},
};

use super::{
    actions::handle_actions,
    capabilities::{build_capabilities_payload, capability_revision_cached},
    common::{build_live_state_json, finalize_agent_estop_response, latch_agent_estop_now},
    hub::{AgentReplyEvent, AgentServerDeps},
};

/// Single authoritative `/agent/*` UDS HTTP route table.
pub const AGENT_ROUTE_CAPABILITIES: &str = "/agent/capabilities";
pub const AGENT_ROUTE_STATE: &str = "/agent/state";
pub const AGENT_ROUTE_CAMERA_JPEG: &str = "/agent/camera.jpg";
pub const AGENT_ROUTE_ACTIONS: &str = "/agent/actions";
pub const AGENT_ROUTE_ESTOP: &str = "/agent/estop";
pub const AGENT_ROUTE_EVENTS: &str = "/agent/events";
pub const AGENT_ROUTE_REPLY: &str = "/agent/reply";

pub const AGENT_ROUTES: &[(&str, &str)] = &[
    ("GET", AGENT_ROUTE_CAPABILITIES),
    ("GET", AGENT_ROUTE_STATE),
    ("GET", AGENT_ROUTE_CAMERA_JPEG),
    ("POST", AGENT_ROUTE_ACTIONS),
    ("POST", AGENT_ROUTE_ESTOP),
    ("GET", AGENT_ROUTE_EVENTS),
    ("POST", AGENT_ROUTE_REPLY),
];

const ESTOP_OPTIONAL_BODY_TIMEOUT_MS: u64 = 25;
const SSE_SEND_TIMEOUT_SECS: u64 = 2;

/// Returns the current process effective UID safely without `unsafe` libc calls.
fn current_process_uid() -> Result<u32> {
    Ok(fs::metadata("/proc/self")
        .context("read /proc/self metadata for default SO_PEERCRED UID")?
        .uid())
}

/// Binds the UDS HTTP/1.1 + SSE server at `socket_path` (`0660`) enforcing `SO_PEERCRED` UID.
pub fn spawn_agent_uds_server(
    ctx: Arc<AgentServerDeps>,
    socket_path: PathBuf,
    expected_agent_uid: Option<u32>,
) -> Result<()> {
    let allowed_uid = match expected_agent_uid {
        Some(uid) => uid,
        None => current_process_uid()?,
    };
    bind_and_spawn_agent_uds(ctx, &socket_path, allowed_uid)
}

fn bind_and_spawn_agent_uds(
    ctx: Arc<AgentServerDeps>,
    socket_path: &Path,
    allowed_uid: u32,
) -> Result<()> {
    let raw_socket_path = socket_path.to_string_lossy();
    ensure!(
        !is_forbidden_unix_socket_path(&raw_socket_path),
        "agent UDS socket path must not reference /dev/*: {}",
        socket_path.display()
    );
    if let Some(parent) = socket_path.parent()
        && !parent.as_os_str().is_empty()
    {
        fs::create_dir_all(parent)
            .with_context(|| format!("create parent dir for {}", socket_path.display()))?;
    }
    if socket_path.exists() {
        let _ = fs::remove_file(socket_path);
    }
    let listener = UnixListener::bind(socket_path)
        .with_context(|| format!("bind agent UDS {}", socket_path.display()))?;
    fs::set_permissions(socket_path, fs::Permissions::from_mode(0o660))
        .with_context(|| format!("chmod 0660 {}", socket_path.display()))?;

    let weak_ctx = Arc::downgrade(&ctx);
    let sock_display = socket_path.display().to_string();
    tokio::spawn(async move {
        loop {
            let Ok((stream, _addr)) = listener.accept().await else {
                break;
            };
            let Some(app) = weak_ctx.upgrade() else {
                break;
            };
            let peer_uid = stream.peer_cred().ok().map(|c| c.uid());
            if peer_uid != Some(allowed_uid) {
                eprintln!(
                    "robot-app: rejected unauthorized agent.sock connection on {sock_display} (peer_uid={peer_uid:?}, expected={allowed_uid})"
                );
                continue;
            }
            tokio::spawn(async move {
                let io = TokioIo::new(stream);
                let svc = service_fn(move |req| handle_uds_http(Arc::clone(&app), req));
                let _ = http1::Builder::new().serve_connection(io, svc).await;
            });
        }
    });
    Ok(())
}

/// Attaches uniform session metadata headers (`X-App-Instance`, `X-Boot-Id`, `X-Control-Epoch`,
/// `X-Vision-Gen`) to EVERY `/agent/*` response.
fn attach_session_headers(ctx: &AgentServerDeps, resp: &mut Response<AppBody>) {
    let headers = resp.headers_mut();
    if let Ok(v) = HeaderValue::from_str(&ctx.instance_id) {
        headers.insert("X-App-Instance", v);
    }
    let boot_hex = ctx
        .sampler
        .cached()
        .filter(|s| s.boot_id != 0)
        .map(|s| format!("{:032x}", s.boot_id))
        .unwrap_or_default();
    if let Ok(v) = HeaderValue::from_str(&boot_hex) {
        headers.insert("X-Boot-Id", v);
    }
    if let Ok(v) = HeaderValue::from_str(&ctx.authority.control_epoch().to_string()) {
        headers.insert("X-Control-Epoch", v);
    }
    if let Ok(v) = HeaderValue::from_str(&ctx.media.streams().ai_vision_gen.to_string()) {
        headers.insert("X-Vision-Gen", v);
    }
}

async fn handle_uds_http(
    ctx: Arc<AgentServerDeps>,
    req: Request<Incoming>,
) -> std::result::Result<Response<AppBody>, Infallible> {
    let method = req.method().clone();
    let path = req.uri().path().to_owned();
    let header_ctx = Arc::clone(&ctx);
    let mut resp = match (method, path.as_str()) {
        (Method::GET, AGENT_ROUTE_CAPABILITIES) => handle_capabilities(ctx).await,
        (Method::GET, AGENT_ROUTE_STATE) => handle_state(ctx).await,
        (Method::GET, AGENT_ROUTE_CAMERA_JPEG) => handle_camera_jpeg(ctx).await,
        (Method::POST, AGENT_ROUTE_ACTIONS) => handle_actions(ctx, req).await,
        (Method::POST, AGENT_ROUTE_ESTOP) => handle_agent_estop(ctx, req).await,
        (Method::GET, AGENT_ROUTE_EVENTS) => handle_agent_events_sse(ctx).await,
        (Method::POST, AGENT_ROUTE_REPLY) => handle_agent_reply(ctx, req).await,
        _ => json_response(
            StatusCode::NOT_FOUND,
            &json!({ "ok": false, "code": "not_found", "error": "unknown /agent endpoint" }),
        ),
    };
    attach_session_headers(header_ctx.as_ref(), &mut resp);
    Ok(resp)
}

async fn handle_capabilities(ctx: Arc<AgentServerDeps>) -> Response<AppBody> {
    spawn_blocking_http(move || {
        let snap = ctx.sampler.cached().or_else(|| ctx.sampler.refresh());
        let (_rev, payload) = build_capabilities_payload(ctx.as_ref(), snap.as_ref());
        json_response(StatusCode::OK, &payload)
    })
    .await
}

async fn handle_state(ctx: Arc<AgentServerDeps>) -> Response<AppBody> {
    spawn_blocking_http(move || {
        let control_period_ns = ctx
            .sampler
            .effective_control_period_ns(ctx.topology.control_hz);
        let max_age_ns = control_period_ns.saturating_mul(2);
        let snap = ctx.sampler.cached_fresh_or_refresh(max_age_ns);
        let state = build_live_state_json(ctx.as_ref(), snap.as_ref());
        json_response(StatusCode::OK, &state)
    })
    .await
}

async fn handle_camera_jpeg(ctx: Arc<AgentServerDeps>) -> Response<AppBody> {
    spawn_blocking_http(move || {
        let media = ctx.media.as_ref();
        let digest = ctx.resolved_platform_digest();
        let frame = match media.fetch_validated_ai_vision_jpeg(digest, DEFAULT_AI_VISION_MAX_AGE_NS)
        {
            Ok(f) => f,
            Err(AiVisionJpegError::StreamDisabled {
                purpose,
                ai_vision_gen,
                camera_gen,
            }) => {
                return json_response(
                    StatusCode::FORBIDDEN,
                    &json!({
                        "ok": false,
                        "code": "ai_vision_disabled",
                        "purpose": purpose,
                        "ai_vision_gen": ai_vision_gen,
                        "camera_gen": camera_gen,
                        "error": "AI vision stream is disabled",
                    }),
                );
            }
            Err(AiVisionJpegError::CaptureGenMismatch {
                frame_capture_gen,
                current_camera_gen,
            }) => {
                return json_response(
                    StatusCode::FORBIDDEN,
                    &json!({
                        "ok": false,
                        "code": "camera_gen_mismatch",
                        "frame_capture_gen": frame_capture_gen,
                        "current_camera_gen": current_camera_gen,
                        "error": "camera capture generation was superseded",
                    }),
                );
            }
            Err(AiVisionJpegError::NonJpegCodec) => {
                return json_response(
                    StatusCode::UNSUPPORTED_MEDIA_TYPE,
                    &json!({
                        "ok": false,
                        "code": "non_jpeg_camera_frame",
                        "error": "camera frame is not MJPEG/JPEG",
                    }),
                );
            }
            Err(AiVisionJpegError::InvalidJpegPayload) => {
                return json_response(
                    StatusCode::UNSUPPORTED_MEDIA_TYPE,
                    &json!({
                        "ok": false,
                        "code": "invalid_jpeg_payload",
                        "error": "camera frame payload is not a valid JPEG",
                    }),
                );
            }
            Err(AiVisionJpegError::InvalidTimestamp) => {
                return json_response(
                    StatusCode::SERVICE_UNAVAILABLE,
                    &json!({
                        "ok": false,
                        "code": "invalid_camera_timestamp",
                        "error": "camera frame timestamp is zero or in the future",
                    }),
                );
            }
            Err(AiVisionJpegError::StaleFrame { age_ns, max_age_ns }) => {
                return json_response(
                    StatusCode::SERVICE_UNAVAILABLE,
                    &json!({
                        "ok": false,
                        "code": "stale_camera_frame",
                        "error": format!(
                            "camera frame age {} ms exceeds {} ms limit",
                            age_ns / 1_000_000,
                            max_age_ns / 1_000_000
                        ),
                    }),
                );
            }
            Err(AiVisionJpegError::Unavailable(msg)) => {
                return json_response(
                    StatusCode::SERVICE_UNAVAILABLE,
                    &json!({
                        "ok": false,
                        "code": "camera_unavailable",
                        "error": msg,
                    }),
                );
            }
        };

        let body_sample_ns = ctx.sampler.cached().map_or(0, |s| s.sampled_at_ns);
        let skew_ms = (body_sample_ns > 0)
            .then(|| (frame.captured_at_ns.abs_diff(body_sample_ns) as f64) / 1_000_000.0);

        // Final linearized privacy gate right before building the outgoing JPEG response,
        // binding strictly to the returned frame's actual `capture_gen`.
        if let Err(reason) = media.authorize_and_commit_ai_vision(frame.capture_gen, || ()) {
            return json_response(
                StatusCode::FORBIDDEN,
                &json!({
                    "ok": false,
                    "code": reason,
                    "frame_capture_gen": frame.capture_gen,
                    "error": "AI vision authorization was revoked or superseded before response",
                }),
            );
        }

        let mut resp = Response::new(AppBody::from_bytes(frame.payload));
        resp.headers_mut()
            .insert(header::CONTENT_TYPE, HeaderValue::from_static("image/jpeg"));
        resp.headers_mut()
            .insert(header::CACHE_CONTROL, HeaderValue::from_static("no-store"));
        if let Ok(v) = HeaderValue::from_str(&frame.capture_gen.to_string()) {
            resp.headers_mut().insert("X-Camera-Gen", v);
        }
        if let Ok(v) = HeaderValue::from_str(&frame.source_seq.to_string()) {
            resp.headers_mut().insert("X-Frame-Seq", v);
        }
        if let Ok(v) = HeaderValue::from_str(&frame.captured_at_ns.to_string()) {
            resp.headers_mut().insert("X-Frame-Ts-Ns", v);
        }
        if let Ok(v) = HeaderValue::from_str(&body_sample_ns.to_string()) {
            resp.headers_mut().insert("X-Body-Sample-Ns", v);
        }
        if let Some(skew) = skew_ms
            && let Ok(v) = HeaderValue::from_str(&format!("{skew:.2}"))
        {
            resp.headers_mut().insert("X-Skew-Ms", v);
        }
        resp
    })
    .await
}

/// Zero-wait E-Stop route: latches local E-Stop & spawns Core backup IMMEDIATELY on route match
/// BEFORE awaiting any optional JSON body `reason` (bounded 25 ms read purely for telemetry).
async fn handle_agent_estop(
    ctx: Arc<AgentServerDeps>,
    req: Request<Incoming>,
) -> Response<AppBody> {
    let latched = latch_agent_estop_now(&ctx);
    #[derive(Default, Deserialize)]
    struct EstopBody {
        #[serde(default)]
        reason: Option<String>,
    }
    let reason = tokio::time::timeout(
        Duration::from_millis(ESTOP_OPTIONAL_BODY_TIMEOUT_MS),
        read_json_body::<EstopBody>(req),
    )
    .await
    .ok()
    .and_then(Result::ok)
    .and_then(|b| b.reason)
    .unwrap_or_else(|| "agent_emergency_stop".into());
    finalize_agent_estop_response(ctx, latched, reason)
}

struct AgentSseDetachGuard {
    ctx: Arc<AgentServerDeps>,
    session_id: u64,
}

impl Drop for AgentSseDetachGuard {
    fn drop(&mut self) {
        self.ctx.agent_hub.detach_agent_host(self.session_id);
    }
}

async fn handle_agent_events_sse(ctx: Arc<AgentServerDeps>) -> Response<AppBody> {
    let ctx_cap = Arc::clone(&ctx);
    let (cap_rev, ai_vision_allowed, ai_vision_gen, camera_gen, boot_id_hex) =
        tokio::task::spawn_blocking(move || {
            let snap = ctx_cap
                .sampler
                .cached()
                .or_else(|| ctx_cap.sampler.refresh());
            let rev = capability_revision_cached(ctx_cap.as_ref(), snap.as_ref());
            let streams = ctx_cap.media.streams();
            let boot_hex = snap
                .as_ref()
                .filter(|s| s.boot_id != 0)
                .map(|s| format!("{:032x}", s.boot_id))
                .unwrap_or_default();
            (
                rev,
                streams.ai_vision_allowed(),
                streams.ai_vision_gen,
                streams.camera_gen,
                boot_hex,
            )
        })
        .await
        .unwrap_or_else(|_| (Arc::from(""), false, 0, 0, String::new()));

    let (session_id, body_tx, mut disc_rx, body_rx) = ctx.agent_hub.attach_agent_host_stream(
        &cap_rev,
        ai_vision_allowed,
        ai_vision_gen,
        camera_gen,
        &boot_id_hex,
        &ctx.instance_id,
    );
    ctx.sampler.wake_recorder();

    let guard_ctx = Arc::clone(&ctx);
    tokio::spawn(async move {
        let _detach = AgentSseDetachGuard {
            ctx: guard_ctx,
            session_id,
        };
        let mut keepalive = tokio::time::interval_at(
            tokio::time::Instant::now() + Duration::from_secs(1),
            Duration::from_secs(1),
        );
        keepalive.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Delay);
        let send_limit = Duration::from_secs(SSE_SEND_TIMEOUT_SECS);
        loop {
            tokio::select! {
                _ = body_tx.closed() => break,
                _ = &mut disc_rx => break,
                _ = keepalive.tick() => {
                    if !matches!(
                        tokio::time::timeout(send_limit, body_tx.send(Bytes::from_static(b": keepalive\n\n"))).await,
                        Ok(Ok(()))
                    ) {
                        break;
                    }
                }
            }
        }
    });

    sse_response(AppBody::Stream(body_rx))
}

#[derive(Deserialize)]
struct AgentReplyRequest {
    turn_id: String,
    control_epoch: u64,
    #[serde(default = "default_reply_kind")]
    kind: String,
    #[serde(default)]
    text: String,
    #[serde(default)]
    speech_text: Option<String>,
    #[serde(default)]
    done: bool,
}

fn default_reply_kind() -> String {
    "final".into()
}

async fn handle_agent_reply(
    ctx: Arc<AgentServerDeps>,
    req: Request<Incoming>,
) -> Response<AppBody> {
    let Ok(body) = read_json_body::<AgentReplyRequest>(req).await else {
        return json_response(
            StatusCode::BAD_REQUEST,
            &json!({ "ok": false, "code": "invalid_json", "error": "invalid reply JSON" }),
        );
    };
    let reply = AgentReplyEvent {
        reply_seq: 0,
        turn_id: body.turn_id,
        control_epoch: body.control_epoch,
        kind: body.kind,
        text: body.text,
        speech_text: body.speech_text,
        done: body.done,
        ts_ns: monotonic_ns(),
    };
    let stamped = ctx.agent_hub.ingest_reply(reply);
    let accepted = stamped.is_some();
    json_response(
        StatusCode::OK,
        &json!({
            "ok": true,
            "accepted": accepted,
            "dropped": !accepted,
            "reply_seq": stamped.map(|r| r.reply_seq),
            "reason": (!accepted).then_some("stale_control_epoch"),
        }),
    )
}
