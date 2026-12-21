// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Shared topology-paced SSE fan-out (`GET /api/events`) using a single snapshot publisher
//! and zero-copy immutable [`Bytes`] broadcast.

use std::{sync::Arc, time::Duration};

use bytes::Bytes;
use http::{HeaderValue, Response};
use serde_json::json;

use crate::{
    bootstrap::AppContext,
    http_common::{AppBody, sse_response},
    motion::{SseBroadcastHub, UI_TELEMETRY_MAX_HZ},
};

use super::snapshot::{build_sse_snapshot_bytes, build_sse_snapshot_json};

/// RAII Drop guard guaranteeing `publisher_started` is always released on exit or panic.
struct PublisherDropGuard {
    hub: Arc<SseBroadcastHub>,
}

impl Drop for PublisherDropGuard {
    fn drop(&mut self) {
        self.hub.publish(None);
        self.hub.release_publisher();
    }
}

/// Ensures the single shared SSE snapshot publisher task is running for `ctx`.
///
/// The publisher holds only a `Weak<AppContext>` so it exits cleanly on shutdown, samples
/// `robot-core` + optional desktop poses ONCE per topology tick regardless of SSE client count,
/// renders the SSE frame ONCE into shared immutable `Bytes`, and parks with zero polling whenever
/// `subscriber_count() == 0`.
fn ensure_sse_publisher(ctx: &Arc<AppContext>) {
    if !ctx.sse_hub.try_claim_publisher() {
        return;
    }
    let weak_ctx = Arc::downgrade(ctx);
    let hub = Arc::clone(&ctx.sse_hub);
    let mut snap_rx = ctx.sampler.subscribe_snapshot();
    let mut shutdown_rx = ctx.subscribe_shutdown();
    // Cap Web UI SSE broadcast to UI_TELEMETRY_MAX_HZ (25 Hz) while synchronizing each emit to
    // fresh 50 Hz Core sampler commits so snapshots never sit stale across an independent clock.
    let control_hz = ctx.topology.control_hz.max(1);
    let control_period = Duration::from_nanos(1_000_000_000u64 / u64::from(control_hz));
    let sse_hz = control_hz.clamp(1, UI_TELEMETRY_MAX_HZ);
    let sse_period = Duration::from_nanos(1_000_000_000u64 / u64::from(sse_hz));
    let min_gap = sse_period.saturating_sub(control_period / 2);
    tokio::spawn(async move {
        let _guard = PublisherDropGuard {
            hub: Arc::clone(&hub),
        };
        let mut wake_rx = hub.subscribe_wake();
        let mut was_idle = true;
        loop {
            if *shutdown_rx.borrow() {
                break;
            }
            if hub.subscriber_count() == 0 {
                was_idle = true;
                hub.publish(None);
                // Snapshot wake generation BEFORE re-checking subscriber_count().
                let _ = wake_rx.borrow_and_update();
                if hub.subscriber_count() == 0 {
                    if *shutdown_rx.borrow() {
                        break;
                    }
                    tokio::select! {
                        _ = shutdown_rx.changed() => break,
                        res = wake_rx.changed() => {
                            if res.is_err() {
                                break;
                            }
                        }
                    }
                }
                continue;
            }
            let Some(app) = weak_ctx.upgrade() else {
                break;
            };
            if hub.subscriber_count() == 0 {
                continue;
            }
            if was_idle {
                was_idle = false;
                let prime_app = Arc::clone(&app);
                let prime_max_age_ns = control_period.as_nanos() as u64;
                let mut prime_task = tokio::task::spawn_blocking(move || {
                    let _ = prime_app.sampler.cached_fresh_or_refresh(prime_max_age_ns);
                    let digest = prime_app.resolved_platform_digest();
                    if digest != [0u8; 32] {
                        prime_app.media.refresh_capabilities_and_health(digest);
                    }
                    prime_app.scene.refresh_poses();
                });
                tokio::select! {
                    _ = shutdown_rx.changed() => break,
                    _ = &mut prime_task => {}
                }
                if *shutdown_rx.borrow() || hub.subscriber_count() == 0 {
                    continue;
                }
            }
            // build_sse_snapshot_bytes reads purely cached sampler/media/scene state
            // with zero blocking IPC (the single Core TelemetrySampler owns Core cadence).
            let _ = snap_rx.borrow_and_update();
            let bytes = build_sse_snapshot_bytes(&app);
            drop(app);
            hub.publish(Some(bytes));
            if *shutdown_rx.borrow() {
                break;
            }
            if !min_gap.is_zero() {
                tokio::select! {
                    _ = shutdown_rx.changed() => break,
                    _ = tokio::time::sleep(min_gap) => {}
                }
                if *shutdown_rx.borrow() || hub.subscriber_count() == 0 {
                    continue;
                }
                let _ = snap_rx.borrow_and_update();
            }
            tokio::select! {
                _ = shutdown_rx.changed() => break,
                res = snap_rx.changed() => {
                    if res.is_err() {
                        break;
                    }
                }
                _ = tokio::time::sleep(sse_period) => {}
            }
        }
    });
}

pub async fn handle_events_sse(ctx: Arc<AppContext>, query: &str) -> Response<AppBody> {
    // Publish console_changed immediately if client instance mismatches server.
    let client_instance = query.split('&').find_map(|kv| kv.strip_prefix("instance="));
    if let Some(inst) = client_instance
        && !inst.is_empty()
        && inst != ctx.instance_id
    {
        let payload = json!({
            "console_changed": true,
            "instance_id": ctx.instance_id,
        });
        let sse = format!("event: snapshot\ndata: {payload}\n\n");
        let mut resp = sse_response(AppBody::from_bytes(Bytes::from(sse)));
        resp.headers_mut()
            .insert("X-Console-Changed", HeaderValue::from_static("true"));
        return resp;
    }

    let one_shot = query
        .split('&')
        .any(|kv| kv == "once=1" || kv == "once=true");
    if one_shot {
        // Offload synchronous Core/Media/Scene cache priming off the Tokio worker pool.
        let sse = tokio::task::spawn_blocking(move || {
            let _ = ctx.sampler.refresh();
            let digest = ctx.resolved_platform_digest();
            ctx.media.refresh_capabilities_and_health(digest);
            ctx.scene.refresh_poses();
            let snap = build_sse_snapshot_json(&ctx);
            format!("event: snapshot\ndata: {snap}\n\n")
        })
        .await
        .unwrap_or_else(|e| {
            format!(
                "event: snapshot\ndata: {}\n\n",
                json!({ "ok": false, "error": e.to_string() })
            )
        });
        return sse_response(AppBody::from_bytes(Bytes::from(sse)));
    }

    let mut rx = ctx.sse_hub.subscribe();
    let mut reply_rx = ctx.agent_hub.subscribe_replies();
    let initial_replies = ctx.agent_hub.recent_replies();
    let agent_connected = ctx.authority.is_agent_connected();
    let last_initial_reply_seq = initial_replies.last().map_or(0, |r| r.reply_seq);
    ensure_sse_publisher(&ctx);
    ctx.sse_hub.wake();

    let (tx, body_rx) = tokio::sync::mpsc::channel::<Bytes>(16);
    tokio::spawn(async move {
        let initial = rx.borrow_and_update().clone();
        if let Some(chunk) = initial
            && tx.send(chunk).await.is_err()
        {
            return;
        }
        if !initial_replies.is_empty() || agent_connected {
            let status_payload = json!({ "recent_replies": initial_replies });
            let frame = format!("event: agent_status\ndata: {status_payload}\n\n");
            if tx.send(Bytes::from(frame)).await.is_err() {
                return;
            }
        }
        let mut replies_open = true;
        loop {
            tokio::select! {
                _ = tx.closed() => break,
                res = rx.changed() => {
                    if res.is_err() {
                        break;
                    }
                    let next = rx.borrow_and_update().clone();
                    if let Some(chunk) = next
                        && tx.send(chunk).await.is_err()
                    {
                        break;
                    }
                }
                res = reply_rx.recv(), if replies_open => match res {
                    Ok(reply) => {
                        if reply.reply_seq <= last_initial_reply_seq {
                            continue;
                        }
                        let data = serde_json::to_string(&reply).unwrap_or_else(|_| "{}".into());
                        let frame = format!("event: agent_reply\ndata: {data}\n\n");
                        if tx.send(Bytes::from(frame)).await.is_err() {
                            break;
                        }
                    }
                    Err(tokio::sync::broadcast::error::RecvError::Lagged(_)) => continue,
                    Err(tokio::sync::broadcast::error::RecvError::Closed) => {
                        replies_open = false;
                    }
                }
            }
        }
    });
    sse_response(AppBody::Stream(body_rx))
}
