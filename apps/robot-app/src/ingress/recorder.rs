// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Non-blocking `v0.6.0` MCAP recorder and strict playback endpoints.

use std::{collections::BTreeSet, path::PathBuf, sync::Arc};

use http::{Request, Response, StatusCode};
use hyper::body::Incoming;
use onboard_hardware_sdk::{
    clock::monotonic_ns,
    hex::format_hex_32,
    release::{ActiveRelease, has_core_release_binding},
};
use onboard_robot_control_sdk::{ControlRequest, ControlResponse};
use serde::Deserialize;
use serde_json::json;

use crate::{
    bootstrap::AppContext,
    http_common::{
        AppBody, core_call_err_to_http, core_response_to_http, json_response,
        motion_gate_err_to_http, read_json_body, spawn_blocking_http,
    },
    motion::{ReleaseResolveError, ReleaseSource},
    recording::{
        ActiveMcapSession, MCAP_SCHEMA_VERSION_V060, RECORDER_CHANNELS, RecordingProvenance,
        inspect_and_validate_v060_mcap, is_sample_torque_off,
    },
    safety::authority::MotionDomain,
};

fn verify_core_binding_http(
    ctx: &AppContext,
    snap: &onboard_robot_control_sdk::MotionSnapshot,
) -> std::result::Result<(), Response<AppBody>> {
    let platform_info = ctx.sampler.platform_info_for(snap.boot_id);
    if let Err(msg) = ctx
        .topology
        .verify_core_binding(snap, platform_info.as_ref())
    {
        return Err(json_response(
            StatusCode::CONFLICT,
            &json!({
                "ok": false,
                "code": "topology_binding_mismatch",
                "error": msg,
            }),
        ));
    }
    Ok(())
}

fn is_valid_session_id(sid: &str) -> bool {
    !sid.is_empty()
        && sid.len() <= 128
        && !sid.starts_with('.')
        && !sid.contains("..")
        && sid
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || matches!(b, b'.' | b'_' | b'-'))
}

pub async fn handle_recorder_start(
    ctx: Arc<AppContext>,
    req: Request<Incoming>,
) -> Response<AppBody> {
    #[derive(Deserialize)]
    struct RecStart {
        session_id: Option<String>,
        tracks: Option<Vec<String>>,
    }
    let body = read_json_body::<RecStart>(req).await.unwrap_or(RecStart {
        session_id: None,
        tracks: None,
    });
    if !ctx.topology.trusted || ctx.topology.body_joint_names.is_empty() {
        return json_response(
            StatusCode::CONFLICT,
            &json!({
                "ok": false,
                "code": "untrusted_topology",
                "error": "recording requires a trusted robot topology",
            }),
        );
    }
    let sid = match body.session_id.filter(|s| !s.trim().is_empty()) {
        Some(raw) => {
            if !is_valid_session_id(&raw) {
                return json_response(
                    StatusCode::BAD_REQUEST,
                    &json!({
                        "ok": false,
                        "code": "invalid_session_id",
                        "error": "session_id must match [A-Za-z0-9._-]+ and must not start with '.' or contain '..'",
                    }),
                );
            }
            raw
        }
        None => format!("rec-{}", monotonic_ns() / 1_000_000),
    };
    let tracks_opt = body.tracks;
    spawn_blocking_http(move || start_recorder_blocking(&ctx, sid, tracks_opt)).await
}

fn resolve_verified_recorder_release(
    ctx: &AppContext,
    boot_id: u128,
) -> std::result::Result<ActiveRelease, Response<AppBody>> {
    let resolved = match ctx.sampler.resolve_release_for(boot_id) {
        Ok(r) if r.source != ReleaseSource::DiskFallback || ctx.active_release_path.is_none() => r,
        Ok(_) | Err(ReleaseResolveError::Unavailable) => {
            return Err(json_response(
                StatusCode::SERVICE_UNAVAILABLE,
                &json!({
                    "ok": false,
                    "code": "missing_release_provenance",
                    "error": "active release platform_digest / approval_digest / catalog_generation unavailable",
                }),
            ));
        }
        Err(ReleaseResolveError::CoreDiskMismatch { .. }) => {
            return Err(json_response(
                StatusCode::CONFLICT,
                &json!({
                    "ok": false,
                    "code": "active_release_mismatch",
                    "error": "persisted active release disagrees with live robot-core release",
                }),
            ));
        }
        Err(ReleaseResolveError::DiskUnreadable(e)) => {
            return Err(json_response(
                StatusCode::SERVICE_UNAVAILABLE,
                &json!({
                    "ok": false,
                    "code": "active_release_unreadable",
                    "error": format!("persisted active release unreadable: {e}"),
                }),
            ));
        }
    };
    let rel = resolved.release;
    if !has_core_release_binding(
        &rel.platform_digest,
        &rel.approval_digest,
        rel.catalog_generation,
    ) {
        return Err(json_response(
            StatusCode::SERVICE_UNAVAILABLE,
            &json!({
                "ok": false,
                "code": "missing_release_provenance",
                "error": "active release platform_digest / approval_digest / catalog_generation unavailable",
            }),
        ));
    }
    Ok(rel)
}

fn start_recorder_blocking(
    ctx: &AppContext,
    sid: String,
    tracks_opt: Option<Vec<String>>,
) -> Response<AppBody> {
    // Fail closed when live telemetry snapshot is unavailable (never assume torque-off).
    let Some(snap) = ctx.sampler.refresh() else {
        return json_response(
            StatusCode::SERVICE_UNAVAILABLE,
            &json!({
                "ok": false,
                "code": "core_unavailable",
                "error": "cannot verify torque-off provenance without live robot-core snapshot",
            }),
        );
    };
    if let Err(resp) = verify_core_binding_http(ctx, &snap) {
        return resp;
    }

    let rel = match resolve_verified_recorder_release(ctx, snap.boot_id) {
        Ok(rel) => rel,
        Err(resp) => return resp,
    };

    let requested_tracks: BTreeSet<String> = match tracks_opt {
        Some(list) => list.into_iter().collect(),
        None => {
            let streams = ctx.media.streams();
            RECORDER_CHANNELS
                .iter()
                .filter(|c| c.required || (c.stream_toggle == Some("recorder") && streams.recorder))
                .map(|c| c.id.to_owned())
                .collect()
        }
    };

    let torque_off = is_sample_torque_off(
        snap.joint_torque_on_mask,
        snap.safety.unconfirmed_mask,
        snap.ready_off,
        snap.gimbal_stopped(),
        snap.gimbal_stop_confirmed,
    );
    let prov = RecordingProvenance {
        schema_version: MCAP_SCHEMA_VERSION_V060.into(),
        session_id: sid.clone(),
        boot_id: snap.boot_id,
        binding: format!("body-gen-{}-boot-{:032x}", snap.generation, snap.boot_id),
        gimbal_binding: format!("gimbal-gen-{}", snap.gimbal_generation),
        platform_digest_hex: format_hex_32(&rel.platform_digest),
        body_joints: ctx.topology.body_joint_names.clone(),
        approval_digest_hex: format_hex_32(&rel.approval_digest),
        catalog_generation: rel.catalog_generation,
        torque_off_at_start: torque_off,
    };

    // Reserve `Idle -> Starting` under brief lock (RAII rollback on error/panic) and
    // run all disk/thread I/O in `start_with_tracks` COMPLETELY outside the recorder mutex!
    let start_guard = match ctx.recorder.try_begin_start() {
        Ok(g) => g,
        Err(msg) => {
            return json_response(StatusCode::CONFLICT, &json!({ "ok": false, "error": msg }));
        }
    };
    match ActiveMcapSession::start_with_tracks(&ctx.recordings_dir, prov, requested_tracks) {
        Ok(sess) => {
            let path = sess.file_path.clone();
            let selected = sess.selected_tracks();
            start_guard.commit(sess);
            ctx.sampler.wake_recorder();
            json_response(
                StatusCode::OK,
                &json!({
                    "ok": true,
                    "session_id": sid,
                    "file_path": path,
                    "schema_version": MCAP_SCHEMA_VERSION_V060,
                    "torque_off_at_start": torque_off,
                    "selected_tracks": selected,
                }),
            )
        }
        Err(e) => {
            drop(start_guard);
            json_response(
                StatusCode::BAD_REQUEST,
                &json!({ "ok": false, "error": e.to_string() }),
            )
        }
    }
}

pub async fn handle_recorder_stop(ctx: Arc<AppContext>) -> Response<AppBody> {
    spawn_blocking_http(move || {
        let stop_guard = match ctx.recorder.begin_stop() {
            Ok(g) => g,
            Err(msg) => {
                return json_response(StatusCode::CONFLICT, &json!({ "ok": false, "error": msg }));
            }
        };
        match stop_guard.finish(true) {
            Ok(summary) => {
                json_response(StatusCode::OK, &json!({ "ok": true, "summary": summary }))
            }
            Err(e) => json_response(
                StatusCode::INTERNAL_SERVER_ERROR,
                &json!({ "ok": false, "error": e.to_string() }),
            ),
        }
    })
    .await
}

pub async fn handle_recorder_inspect_or_prepare(
    ctx: Arc<AppContext>,
    req: Request<Incoming>,
    prepare_core: bool,
) -> Response<AppBody> {
    #[derive(Deserialize)]
    struct InspectBody {
        path: Option<String>,
        session_id: Option<String>,
    }
    let Ok(body) = read_json_body::<InspectBody>(req).await else {
        return json_response(
            StatusCode::BAD_REQUEST,
            &json!({ "ok": false, "code": "invalid_json", "error": "invalid JSON" }),
        );
    };
    let target_path = if let Some(p) = body.path.filter(|s| !s.trim().is_empty()) {
        PathBuf::from(p)
    } else if let Some(sid) = body.session_id.filter(|s| !s.trim().is_empty()) {
        if !is_valid_session_id(&sid) {
            return json_response(
                StatusCode::BAD_REQUEST,
                &json!({ "ok": false, "code": "invalid_session_id", "error": "invalid session_id" }),
            );
        }
        ctx.recordings_dir.join(format!("{sid}.mcap"))
    } else {
        return json_response(
            StatusCode::BAD_REQUEST,
            &json!({ "ok": false, "error": "missing path or session_id" }),
        );
    };
    spawn_blocking_http(move || inspect_or_prepare_blocking(&ctx, &target_path, prepare_core)).await
}

fn inspect_or_prepare_blocking(
    ctx: &AppContext,
    target_path: &std::path::Path,
    prepare_core: bool,
) -> Response<AppBody> {
    let Ok(canonical_recordings_dir) = std::fs::canonicalize(&ctx.recordings_dir) else {
        return json_response(
            StatusCode::BAD_REQUEST,
            &json!({
                "ok": false,
                "code": "invalid_recording_path",
                "error": "recordings directory does not exist",
            }),
        );
    };
    let candidate = if target_path.is_absolute() {
        target_path.to_path_buf()
    } else {
        ctx.recordings_dir.join(target_path)
    };
    let Ok(canonical_target) = std::fs::canonicalize(&candidate) else {
        return json_response(
            StatusCode::BAD_REQUEST,
            &json!({
                "ok": false,
                "code": "invalid_recording_path",
                "error": "recording path does not exist or is inaccessible",
            }),
        );
    };
    if !canonical_target.starts_with(&canonical_recordings_dir)
        || !canonical_target.is_file()
        || canonical_target.extension().and_then(|e| e.to_str()) != Some("mcap")
    {
        return json_response(
            StatusCode::FORBIDDEN,
            &json!({
                "ok": false,
                "code": "invalid_recording_path",
                "error": "recording path must be a regular .mcap file inside the recordings directory",
            }),
        );
    }
    match inspect_and_validate_v060_mcap(&canonical_target, prepare_core) {
        Ok((archive, digests, waypoints)) => {
            if !prepare_core {
                return json_response(StatusCode::OK, &json!({ "ok": true, "archive": archive }));
            }
            if !ctx.topology.trusted {
                return json_response(
                    StatusCode::CONFLICT,
                    &json!({
                        "ok": false,
                        "code": "untrusted_topology",
                        "error": "playback preparation requires a trusted robot topology",
                    }),
                );
            }
            if archive.body_joints != ctx.topology.body_joint_names {
                return json_response(
                    StatusCode::CONFLICT,
                    &json!({
                        "ok": false,
                        "code": "playback_topology_mismatch",
                        "error": "archive body_joints order does not match active robot topology",
                    }),
                );
            }
            let Some(snap) = ctx.sampler.refresh() else {
                return json_response(
                    StatusCode::SERVICE_UNAVAILABLE,
                    &json!({
                        "ok": false,
                        "code": "core_unavailable",
                        "error": "robot-core unavailable",
                    }),
                );
            };
            if let Err(resp) = verify_core_binding_http(ctx, &snap) {
                return resp;
            }
            let core_release = match resolve_verified_recorder_release(ctx, snap.boot_id) {
                Ok(rel) => rel,
                Err(resp) => return resp,
            };
            if digests.platform_digest != core_release.platform_digest
                || digests.approval_digest != core_release.approval_digest
                || archive.catalog_generation != core_release.catalog_generation
            {
                return json_response(
                    StatusCode::CONFLICT,
                    &json!({
                        "ok": false,
                        "code": "playback_release_mismatch",
                        "error": "archive platform_digest / approval_digest / catalog_generation does not match active release",
                    }),
                );
            }
            let prep_req = ControlRequest::PreparePlayback {
                platform_digest: digests.platform_digest,
                approval_digest: digests.approval_digest,
                catalog_generation: archive.catalog_generation,
                waypoints,
                kp_scale: None,
                kd_scale: None,
            }
            .fenced(ctx.authority.active_core_fence_epoch());
            match ctx.core.call(&prep_req) {
                Ok(ControlResponse::PlaybackPrepared {
                    boot_id,
                    handle_id,
                    waypoint_count,
                    trajectory_digest,
                }) => json_response(
                    StatusCode::OK,
                    &json!({
                        "ok": true,
                        "boot_id": format!("{boot_id:032x}"),
                        "handle_id": handle_id,
                        "waypoint_count": waypoint_count,
                        "trajectory_digest": trajectory_digest,
                        "archive": archive,
                    }),
                ),
                Ok(other) => core_response_to_http(other),
                Err(e) => core_call_err_to_http(&e),
            }
        }
        Err(e) => json_response(
            StatusCode::UNPROCESSABLE_ENTITY,
            &json!({ "ok": false, "error": e.to_string() }),
        ),
    }
}

pub async fn handle_start_playback(
    ctx: Arc<AppContext>,
    req: Request<Incoming>,
) -> Response<AppBody> {
    #[derive(Deserialize)]
    struct PlayBody {
        handle_id: u64,
        boot_id: String,
        trajectory_digest: String,
    }
    let Ok(body) = read_json_body::<PlayBody>(req).await else {
        return json_response(
            StatusCode::BAD_REQUEST,
            &json!({ "ok": false, "code": "invalid_json", "error": "invalid JSON" }),
        );
    };
    let boot_hex = body.boot_id.trim();
    let expected_boot_id =
        if boot_hex.len() == 32 && boot_hex.bytes().all(|b| b.is_ascii_hexdigit()) {
            u128::from_str_radix(boot_hex, 16).unwrap_or(0)
        } else {
            0
        };
    let digest = body.trajectory_digest.trim().to_ascii_lowercase();
    if expected_boot_id == 0
        || digest.len() != 64
        || !digest
            .bytes()
            .all(|b| matches!(b, b'0'..=b'9' | b'a'..=b'f'))
    {
        return json_response(
            StatusCode::BAD_REQUEST,
            &json!({
                "ok": false,
                "code": "invalid_playback_identity",
                "error": "start-playback requires valid 32-hex boot_id and 64-hex trajectory_digest",
            }),
        );
    }
    let gate = ctx.estop.motion_gate();
    if !gate.is_ready() {
        return motion_gate_err_to_http(gate);
    }
    let handle_id = body.handle_id;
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
        match ctx
            .tasks
            .execute_start_playback(expected_boot_id, handle_id, digest, &permit)
        {
            Ok(generation) => json_response(
                StatusCode::OK,
                &json!({
                    "ok": true,
                    "generation": generation,
                }),
            ),
            Err(err) => err.into_http_response(),
        }
    })
    .await
}
