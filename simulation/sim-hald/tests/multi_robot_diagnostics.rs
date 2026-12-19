// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Regression tests for structured engine diagnostics (`code` + `error`) and
//! multi-robot `WorldState` coherence across `loading`, `ready`, `failed`, and `disabled`.

#![forbid(unsafe_code)]

use std::{
    sync::{Arc, Mutex, mpsc},
    thread,
};

use onboard_hardware_sdk::release::ActiveRelease;
use onboard_sim_engine::{EngineTickSnapshot, FleetStatus};
use onboard_sim_hald::{
    hal_rt_server::{SimHalConfig, SimHalCore},
    sim_world::{
        SimWorldRequest, WorldControlChannel, WorldControlCmd, WorldControlError,
        WorldControlReply, WorldControlTask, WorldMode, WorldState, default_tick_snapshot,
        dispatch_world_request,
    },
    worker_loop::EventWake,
};

fn fleet_snap(status: FleetStatus, payload: Option<serde_json::Value>) -> Arc<EngineTickSnapshot> {
    Arc::new(EngineTickSnapshot {
        fleet_status: status,
        fleet_payload: payload,
        ..default_tick_snapshot()
    })
}

fn test_channel(
    handler: impl FnOnce(mpsc::Receiver<WorldControlTask>) + Send + 'static,
) -> (WorldControlChannel, thread::JoinHandle<()>) {
    let cfg = SimHalConfig::from_verified_release(ActiveRelease {
        revision: 1,
        platform_digest: [0x11; 32],
        catalog_digest: [0x22; 32],
        approval_digest: [0x33; 32],
        catalog_generation: 1,
    });
    let core = Arc::new(Mutex::new(SimHalCore::new(1, cfg)));
    let (tx, rx) = mpsc::sync_channel::<WorldControlTask>(8);
    let wake = Arc::new(EventWake::new());
    let handle = thread::spawn(move || handler(rx));
    (WorldControlChannel::new(core, tx, wake), handle)
}

#[test]
fn set_multi_robot_propagates_code_and_error_detail_and_keeps_world_state_coherent() {
    let world = Arc::new(WorldState::new(WorldMode::InteractiveSandbox, None));
    let world_bg = Arc::clone(&world);
    let (ctl, worker_thread) = test_channel(move |rx| {
        let mut call_idx = 0usize;
        while let Ok(task) = rx.recv() {
            if let WorldControlCmd::SetMultiRobot { enabled } = task.cmd {
                call_idx += 1;
                match (call_idx, enabled) {
                    (1, true) => {
                        let _ = task.reply_tx.send(Err(WorldControlError::with_detail(
                            "MultiRobotUnavailable",
                            "onnxruntime shared library missing",
                        )));
                    }
                    (2, true) => {
                        let snap = world_bg.publish_snapshot(
                            fleet_snap(
                                FleetStatus::Loading,
                                Some(serde_json::json!({
                                    "enabled": false,
                                    "status": "loading",
                                    "error": null,
                                })),
                            ),
                            false,
                        );
                        let _ = task.reply_tx.send(Ok(WorldControlReply::MultiRobot(snap)));
                    }
                    (3, true) => {
                        let snap = world_bg.publish_snapshot(
                            fleet_snap(
                                FleetStatus::Failed,
                                Some(serde_json::json!({
                                    "enabled": false,
                                    "status": "failed",
                                    "error": "async compile failed",
                                })),
                            ),
                            false,
                        );
                        let _ = task.reply_tx.send(Ok(WorldControlReply::MultiRobot(snap)));
                    }
                    (_, false) => {
                        let snap = world_bg
                            .publish_snapshot(fleet_snap(FleetStatus::Disabled, None), false);
                        let _ = task.reply_tx.send(Ok(WorldControlReply::MultiRobot(snap)));
                    }
                    _ => {
                        let snap = world_bg.publish_snapshot(
                            fleet_snap(
                                FleetStatus::Ready,
                                Some(serde_json::json!({
                                    "enabled": true,
                                    "status": "ready",
                                    "error": null,
                                    "robot_count": 6,
                                })),
                            ),
                            false,
                        );
                        let _ = task.reply_tx.send(Ok(WorldControlReply::MultiRobot(snap)));
                    }
                }
            }
        }
    });

    // 1. Engine error preserves BOTH `code` and `error` in serialized JSON.
    let err_resp = dispatch_world_request(
        &world,
        SimWorldRequest::SetMultiRobot { enabled: true },
        &ctl,
    );
    assert!(!err_resp.ok);
    let err_json = serde_json::to_value(&err_resp).expect("serialize err resp");
    assert_eq!(err_json["code"], "MultiRobotUnavailable");
    assert_eq!(err_json["error"], "onnxruntime shared library missing");
    assert!(!world.snapshot().fleet_status.is_active_or_loading());

    // 2. Loading keeps `multi_robot_enabled: true` and exposes `fleet.status == "loading"`.
    let loading_resp = dispatch_world_request(
        &world,
        SimWorldRequest::SetMultiRobot { enabled: true },
        &ctl,
    );
    assert!(loading_resp.ok);
    assert_eq!(loading_resp.payload.as_ref().unwrap()["enabled"], true);
    assert_eq!(
        loading_resp.payload.as_ref().unwrap()["fleet"]["status"],
        "loading"
    );
    let poses_loading = dispatch_world_request(&world, SimWorldRequest::GetPoses, &ctl);
    assert_eq!(
        poses_loading.payload.as_ref().unwrap()["multi_robot_enabled"],
        true
    );
    assert_eq!(
        poses_loading.payload.as_ref().unwrap()["fleet"]["status"],
        "loading"
    );

    // 3. Async/immediate failure sets `multi_robot_enabled: false` while surfacing `fleet.status == "failed"`.
    let failed_resp = dispatch_world_request(
        &world,
        SimWorldRequest::SetMultiRobot { enabled: true },
        &ctl,
    );
    assert!(failed_resp.ok);
    assert_eq!(failed_resp.payload.as_ref().unwrap()["enabled"], false);
    assert_eq!(
        failed_resp.payload.as_ref().unwrap()["fleet"]["status"],
        "failed"
    );
    let poses_failed = dispatch_world_request(&world, SimWorldRequest::GetPoses, &ctl);
    assert_eq!(
        poses_failed.payload.as_ref().unwrap()["multi_robot_enabled"],
        false
    );
    assert_eq!(
        poses_failed.payload.as_ref().unwrap()["fleet"]["error"],
        "async compile failed"
    );

    // 4. Ready transitions cleanly; async failure snapshot updates WorldState coherently.
    let ready_resp = dispatch_world_request(
        &world,
        SimWorldRequest::SetMultiRobot { enabled: true },
        &ctl,
    );
    assert!(ready_resp.ok);
    assert_eq!(ready_resp.payload.as_ref().unwrap()["enabled"], true);
    assert_eq!(
        ready_resp.payload.as_ref().unwrap()["fleet"]["status"],
        "ready"
    );

    let _ = world.publish_snapshot(
        fleet_snap(
            FleetStatus::Failed,
            Some(serde_json::json!({
                "enabled": false,
                "status": "failed",
                "error": "worker thread crashed",
            })),
        ),
        false,
    );
    let after_fail = world.snapshot();
    assert!(!after_fail.fleet_status.is_active_or_loading());
    assert_eq!(after_fail.fleet_status, FleetStatus::Failed);
    assert_eq!(
        after_fail.fleet_payload.as_ref().unwrap()["error"],
        "worker thread crashed"
    );

    // 5. Explicit disable clears multi_robot_enabled and fleet_payload completely.
    let off_resp = dispatch_world_request(
        &world,
        SimWorldRequest::SetMultiRobot { enabled: false },
        &ctl,
    );
    assert!(off_resp.ok);
    assert_eq!(off_resp.payload.as_ref().unwrap()["enabled"], false);
    assert!(off_resp.payload.as_ref().unwrap()["fleet"].is_null());
    let poses_off = dispatch_world_request(&world, SimWorldRequest::GetPoses, &ctl);
    assert_eq!(
        poses_off.payload.as_ref().unwrap()["multi_robot_enabled"],
        false
    );
    assert!(poses_off.payload.as_ref().unwrap().get("fleet").is_none());

    drop(ctl);
    worker_thread.join().expect("worker join");
}
