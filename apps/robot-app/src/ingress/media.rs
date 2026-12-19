// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Camera snapshot, honest codec MIME reporting, stream enable/disable toggles,
//! and honest playback flush endpoints.

use std::sync::Arc;

use http::{HeaderValue, Request, Response, StatusCode, header};
use hyper::body::Incoming;
use onboard_hardware_sdk::hal_media::{
    MEDIA_CODEC_H264, MEDIA_CODEC_HEVC, MEDIA_CODEC_MJPEG, MEDIA_CODEC_RAW_NV12,
};
use serde_json::json;

use crate::{
    bootstrap::AppContext,
    http_common::{AppBody, json_response, read_json_body, spawn_blocking_http},
    media::{MediaStreamPatch, SnapshotFetchError},
    ports::MediaSnapshotFrame,
};

fn attach_camera_headers(
    resp: &mut Response<AppBody>,
    frame: &MediaSnapshotFrame,
    format_label: &'static str,
) {
    resp.headers_mut()
        .insert(header::CACHE_CONTROL, HeaderValue::from_static("no-store"));
    if let Ok(v) = HeaderValue::from_str(&frame.capture_gen.to_string()) {
        resp.headers_mut().insert("X-Camera-Capture-Gen", v);
    }
    if let Ok(v) = HeaderValue::from_str(&frame.source_seq.to_string()) {
        resp.headers_mut().insert("X-Camera-Sequence", v);
    }
    if let Ok(v) = HeaderValue::from_str(&frame.captured_at_ns.to_string()) {
        resp.headers_mut().insert("X-Camera-Received-Ns", v);
    }
    if let Ok(v) = HeaderValue::from_str(&frame.width.to_string()) {
        resp.headers_mut().insert("X-Camera-Width", v);
    }
    if let Ok(v) = HeaderValue::from_str(&frame.height.to_string()) {
        resp.headers_mut().insert("X-Camera-Height", v);
    }
    resp.headers_mut()
        .insert("X-Camera-Format", HeaderValue::from_static(format_label));
    resp.headers_mut()
        .insert("X-Camera-Binding", HeaderValue::from_static("live"));
}

fn codec_metadata(codec: u16) -> Option<(&'static str, &'static str)> {
    match codec {
        MEDIA_CODEC_MJPEG => Some(("image/jpeg", "MJPEG")),
        MEDIA_CODEC_H264 => Some(("video/h264", "H264")),
        MEDIA_CODEC_HEVC => Some(("video/hevc", "HEVC")),
        MEDIA_CODEC_RAW_NV12 => Some(("application/octet-stream", "NV12")),
        _ => None,
    }
}

/// Typed camera HTTP endpoint mode passed directly from `ingress/routes.rs`.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CameraRouteMode {
    Preview,
    Snapshot,
}

pub async fn handle_camera_snapshot_get(
    ctx: Arc<AppContext>,
    mode: CameraRouteMode,
    query: String,
) -> Response<AppBody> {
    spawn_blocking_http(move || camera_snapshot_blocking(&ctx, mode, &query)).await
}

fn camera_snapshot_blocking(
    ctx: &AppContext,
    mode: CameraRouteMode,
    query: &str,
) -> Response<AppBody> {
    let purpose_ai = query.contains("purpose=ai_vision");
    let allow_raw_codec = query.contains("raw=1");
    let preview_route = mode == CameraRouteMode::Preview;
    let platform_digest = ctx.resolved_platform_digest();

    match ctx
        .media
        .fetch_authorized_snapshot(platform_digest, purpose_ai)
    {
        Ok(frame) => {
            let Some((mime, format_label)) = codec_metadata(frame.codec) else {
                return json_response(
                    StatusCode::UNSUPPORTED_MEDIA_TYPE,
                    &json!({
                        "ok": false,
                        "code": "unknown_media_codec",
                        "codec": frame.codec,
                        "error": format!("unsupported camera codec {}", frame.codec),
                    }),
                );
            };
            // On the browser preview route (`/api/media/camera`), NV12 decodes
            // directly in camera-worker.js and H.264/HEVC return honest 204 metadata headers
            // (matching camera-worker.js's 204+format handshake) unless `?raw=1` asks for raw
            // bitstream bytes. `/api/media/camera/snapshot` stays strictly MJPEG unless `?raw=1`!
            if preview_route
                && !allow_raw_codec
                && matches!(frame.codec, MEDIA_CODEC_H264 | MEDIA_CODEC_HEVC)
            {
                let mut resp = Response::new(AppBody::empty());
                *resp.status_mut() = StatusCode::NO_CONTENT;
                attach_camera_headers(&mut resp, &frame, format_label);
                return resp;
            }
            let nv12_preview_ok = preview_route && frame.codec == MEDIA_CODEC_RAW_NV12;
            // Never label H.264/HEVC/NV12 bytes as image/jpeg on the snapshot endpoint.
            if frame.codec != MEDIA_CODEC_MJPEG && !allow_raw_codec && !nv12_preview_ok {
                return json_response(
                    StatusCode::UNSUPPORTED_MEDIA_TYPE,
                    &json!({
                        "ok": false,
                        "code": "unsupported_snapshot_codec",
                        "codec": format_label,
                        "mime": mime,
                        "error": format!("camera stream codec is {format_label}, not MJPEG (pass ?raw=1 for raw stream bytes)"),
                    }),
                );
            }
            let mut resp = Response::new(AppBody::empty());
            resp.headers_mut()
                .insert(header::CONTENT_TYPE, HeaderValue::from_static(mime));
            attach_camera_headers(&mut resp, &frame, format_label);
            *resp.body_mut() = AppBody::from_bytes(frame.payload);
            resp
        }
        Err(SnapshotFetchError::StreamDisabled {
            purpose,
            camera_gen,
        }) => json_response(
            StatusCode::FORBIDDEN,
            &json!({
                "ok": false,
                "code": "stream_disabled",
                "error": "camera stream is not enabled",
                "purpose": purpose,
                "camera_gen": camera_gen,
            }),
        ),
        Err(SnapshotFetchError::CaptureGenMismatch {
            frame_capture_gen,
            current_camera_gen,
        }) => json_response(
            StatusCode::FORBIDDEN,
            &json!({
                "ok": false,
                "code": "camera_gen_mismatch",
                "error": "camera frame belongs to a superseded stream generation",
                "frame_capture_gen": frame_capture_gen,
                "current_camera_gen": current_camera_gen,
            }),
        ),
        Err(SnapshotFetchError::Unavailable(e)) => json_response(
            StatusCode::SERVICE_UNAVAILABLE,
            &json!({ "ok": false, "error": e }),
        ),
    }
}

pub async fn handle_media_streams(
    ctx: Arc<AppContext>,
    req: Request<Incoming>,
) -> Response<AppBody> {
    let Ok(patch) = read_json_body::<MediaStreamPatch>(req).await else {
        return json_response(
            StatusCode::BAD_REQUEST,
            &json!({ "ok": false, "code": "invalid_json", "error": "invalid JSON" }),
        );
    };
    let platform_digest = ctx.resolved_platform_digest();
    spawn_blocking_http(move || {
        let prev = ctx.media.streams();
        let outcome = ctx.media.patch_streams(platform_digest, patch);
        let next = outcome.media_streams;
        if prev.ai_vision != next.ai_vision || prev.ai_vision_gen != next.ai_vision_gen {
            ctx.agent_hub.push_vision_changed(
                next.ai_vision_allowed(),
                next.ai_vision_gen,
                next.camera_gen,
                "media_streams_updated",
            );
        }
        json_response(
            StatusCode::OK,
            &json!({
                "ok": true,
                "media_streams": outcome.media_streams,
                "media_policy": outcome.policy,
                "policy_confirmed": outcome.policy.confirmed,
            }),
        )
    })
    .await
}

pub async fn handle_flush_playback(ctx: Arc<AppContext>) -> Response<AppBody> {
    spawn_blocking_http(move || {
        let outcome = ctx.media.flush_playback(ctx.resolved_platform_digest());
        let status = if outcome.ok {
            StatusCode::OK
        } else {
            StatusCode::SERVICE_UNAVAILABLE
        };
        json_response(
            status,
            &json!({
                "ok": outcome.ok,
                "flushed_gen": outcome.flushed_gen,
                "request_accepted": outcome.request_accepted,
                "hardware_stopped": outcome.hardware_stopped,
                "aec_reference_cleared": outcome.aec_reference_cleared,
                "error": outcome.error,
            }),
        )
    })
    .await
}
