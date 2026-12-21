// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Dedicated 50 Hz in-process `WorldEngine` physics loop, single-channel command execution,
//! and live Req `0x04` `PoseSocketServer` publication.

use std::{
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, Ordering},
        mpsc,
    },
    thread,
    time::Duration,
};

use onboard_hardware_sdk::{clock::monotonic_ns, hal_rt::MAX_BODY_JOINTS};
use onboard_sim_engine::{EngineTickSnapshot, FleetStatus, Slot0StepCommand, WorldEngine};
use onboard_sim_mujoco::PoseSocketServer;

use crate::{
    hal_rt_types::SimHalCore,
    lock_unpoisoned,
    sim_world_state::{
        ResetPoseSummary, WorldControlCmd, WorldControlError, WorldControlReply, WorldControlTask,
        WorldState, robot_root_z_m,
    },
};

pub use crate::peer_server::{EventWake, PeerRuntimeCtx, serve_peer};

/// Publishes the compact Req `0x04` binary pose snapshot to `pose.sock` when enabled.
pub fn publish_pose_snapshot(pose_server: Option<&PoseSocketServer>, snap: &EngineTickSnapshot) {
    if let Some(srv) = pose_server {
        let p = &snap.pose_snapshot;
        let _ = srv.publish_snapshot(p.sampled_at_ns, &p.qpos, &p.mocap_pos, &p.mocap_quat);
    }
}

/// Atomically commits a complete reset snapshot into [`WorldState`] (called in the engine loop).
pub fn commit_reset_into_world(
    world: &Arc<WorldState>,
    snap: Arc<EngineTickSnapshot>,
) -> ResetPoseSummary {
    let committed = world.publish_snapshot(snap, true);
    ResetPoseSummary {
        world_epoch: committed.world_epoch,
        frame_seq: committed.step,
        root_z_m: robot_root_z_m(&committed, world.static_assets().robot_root_body_id),
    }
}

/// Drains pending [`WorldControlTask`] commands before each tick, re-checking deadline,
/// cancellation, energization, and `world_epoch` before executing directly on [`WorldEngine`].
pub fn drain_control_commands(
    engine: &mut WorldEngine,
    pose_server: Option<&PoseSocketServer>,
    core: &Arc<Mutex<SimHalCore>>,
    world: &Arc<WorldState>,
    rx: &mpsc::Receiver<WorldControlTask>,
    slot_wake: &Arc<EventWake>,
) {
    while let Ok(task) = rx.try_recv() {
        let now = monotonic_ns();
        let timeout_code = task.cmd.timeout_code();
        if task.cancelled.load(Ordering::Acquire) || now >= task.deadline_ns {
            let _ = task
                .reply_tx
                .send(Err(WorldControlError::code(timeout_code)));
            continue;
        }
        let outcome = execute_control_cmd(engine, pose_server, core, world, slot_wake, task.cmd);
        let _ = task.reply_tx.send(outcome);
    }
}

fn execute_control_cmd(
    engine: &mut WorldEngine,
    pose_server: Option<&PoseSocketServer>,
    core: &Arc<Mutex<SimHalCore>>,
    world: &Arc<WorldState>,
    slot_wake: &Arc<EventWake>,
    cmd: WorldControlCmd,
) -> std::result::Result<WorldControlReply, WorldControlError> {
    match cmd {
        WorldControlCmd::ResetPose {
            skill_id,
            slot0_only,
            expected_world_epoch,
        } => {
            if lock_unpoisoned(core).is_energized() {
                return Err(WorldControlError::code("Busy"));
            }
            if world.world_epoch() != expected_world_epoch {
                return Err(WorldControlError::code("EpochMismatch"));
            }
            let snap = Arc::new(engine.reset_pose(&skill_id, slot0_only).map_err(|e| {
                WorldControlError::with_detail("ResetPoseFailed", format!("{e:#}"))
            })?);
            lock_unpoisoned(core).apply_engine_reset(&snap);
            slot_wake.notify();
            let summary = commit_reset_into_world(world, Arc::clone(&snap));
            publish_pose_snapshot(pose_server, &snap);
            Ok(WorldControlReply::ResetPose(summary))
        }
        WorldControlCmd::SetSkillMode {
            skill_id,
            slot0_only,
            sim_test_active,
            armed_reflex_skill_id,
            expected_generation,
            expected_world_epoch,
        } => {
            if world.world_epoch() != expected_world_epoch {
                return Err(WorldControlError::code("EpochMismatch"));
            }
            let ack = engine
                .set_skill_mode(
                    &skill_id,
                    slot0_only,
                    sim_test_active,
                    armed_reflex_skill_id.as_deref(),
                    expected_generation,
                )
                .map_err(|e| {
                    WorldControlError::with_detail("SetSkillModeFailed", format!("{e:#}"))
                })?;
            world.sync_world_epoch(ack.world_epoch);
            Ok(WorldControlReply::Ack)
        }
        WorldControlCmd::ClearSkillMode {
            slot0_only,
            expected_world_epoch,
        } => {
            if world.world_epoch() != expected_world_epoch {
                return Err(WorldControlError::code("EpochMismatch"));
            }
            let ack = engine.clear_skill_mode(slot0_only).map_err(|e| {
                WorldControlError::with_detail("ClearSkillModeFailed", format!("{e:#}"))
            })?;
            world.sync_world_epoch(ack.world_epoch);
            let snap = Arc::new(engine.snapshot());
            let _ = world.publish_snapshot(snap, false);
            Ok(WorldControlReply::Ack)
        }
        WorldControlCmd::SetSkillInput { channels } => {
            let ack = engine.set_skill_input(&channels);
            world.sync_world_epoch(ack.world_epoch);
            Ok(WorldControlReply::Ack)
        }
        WorldControlCmd::SetMultiRobot { enabled } => {
            let snap = Arc::new(engine.set_multi_robot(enabled, None).map_err(|e| {
                WorldControlError::with_detail("MultiRobotUnavailable", format!("{e:#}"))
            })?);
            world.sync_protected_body_ids(engine.protected_body_ids());
            let committed = world.publish_snapshot(Arc::clone(&snap), false);
            publish_pose_snapshot(pose_server, &committed);
            Ok(WorldControlReply::MultiRobot(committed))
        }
        WorldControlCmd::ApplyDisturbance {
            force_n,
            duration_ms,
        } => {
            let ack = engine
                .apply_disturbance(force_n, duration_ms)
                .map_err(|e| {
                    WorldControlError::with_detail("ApplyDisturbanceFailed", format!("{e:#}"))
                })?;
            world.sync_world_epoch(ack.world_epoch);
            Ok(WorldControlReply::Ack)
        }
        WorldControlCmd::SetSimTestActive { active } => {
            let ack = engine.set_sim_test_active(active);
            world.sync_world_epoch(ack.world_epoch);
            Ok(WorldControlReply::Ack)
        }
    }
}

/// Runtime wiring passed to [`spawn_engine_thread`].
pub struct EngineLoopConfig {
    pub engine: WorldEngine,
    pub pose_server: Option<PoseSocketServer>,
    pub core: Arc<Mutex<SimHalCore>>,
    pub world: Arc<WorldState>,
    pub stop: Arc<AtomicBool>,
    pub slot_wake: Arc<EventWake>,
    pub worker_wake: Arc<EventWake>,
    pub cmd_rx: mpsc::Receiver<WorldControlTask>,
    pub tick_period_ns: u64,
}

/// Spawns the dedicated in-process `WorldEngine` physics loop thread with strict deadline polling,
/// domain-selective physical stop confirmation, and zero lock contention across MuJoCo stepping.
pub fn spawn_engine_thread(cfg: EngineLoopConfig) -> thread::JoinHandle<()> {
    let EngineLoopConfig {
        mut engine,
        pose_server,
        core,
        world,
        stop,
        slot_wake,
        worker_wake,
        cmd_rx,
        tick_period_ns,
    } = cfg;
    thread::Builder::new()
        .name("sim-engine-50hz".to_owned())
        .spawn(move || {
            let mut next_tick_ns = monotonic_ns();
            let mut seen_wake = worker_wake.current();
            let mut last_inhibited = false;
            let mut last_fleet_status = FleetStatus::Disabled;

            while !stop.load(Ordering::Relaxed) {
                loop {
                    drain_control_commands(
                        &mut engine,
                        pose_server.as_ref(),
                        &core,
                        &world,
                        &cmd_rx,
                        &slot_wake,
                    );
                    let now = monotonic_ns().max(1);
                    let (
                        need_body_disable,
                        need_head_disable,
                        target_body_stop,
                        target_gimbal_stop,
                        earliest_lease,
                    ) = {
                        let mut g = lock_unpoisoned(&core);
                        let _ = g.poll_deadlines(now);
                        let _ = g.adopt_pending_actuation(now);
                        let inh = g.is_global_inhibited();
                        let need_body = (inh && !last_inhibited) || g.has_pending_body_stop();
                        let need_head = (inh && !last_inhibited) || g.has_pending_gimbal_stop();
                        last_inhibited = inh;
                        (
                            need_body,
                            need_head,
                            g.body_stop_seq,
                            g.gimbal_stop_seq,
                            g.earliest_active_lease_deadline(),
                        )
                    };
                    if need_body_disable || need_head_disable {
                        let snap = Arc::new(engine.disable_domains(
                            need_body_disable,
                            need_head_disable,
                            last_inhibited,
                        ));
                        {
                            let mut g = lock_unpoisoned(&core);
                            let applied_body = if need_body_disable {
                                target_body_stop
                            } else {
                                g.confirmed_body_stop_seq
                            };
                            let applied_gimbal = if need_head_disable {
                                target_gimbal_stop
                            } else {
                                g.confirmed_gimbal_stop_seq
                            };
                            g.apply_engine_snapshot_with_stop_seqs(
                                &snap,
                                applied_body,
                                applied_gimbal,
                            );
                        }
                        slot_wake.notify();
                        if snap.fleet_status != last_fleet_status {
                            last_fleet_status = snap.fleet_status;
                            world.sync_protected_body_ids(engine.protected_body_ids());
                        }
                        let _ = world.publish_snapshot(Arc::clone(&snap), false);
                        publish_pose_snapshot(pose_server.as_ref(), &snap);
                    }
                    if now >= next_tick_ns || stop.load(Ordering::Relaxed) {
                        break;
                    }
                    let wake_at = if earliest_lease > now && earliest_lease < next_tick_ns {
                        earliest_lease
                    } else {
                        next_tick_ns
                    };
                    let rem_ns = wake_at.saturating_sub(now);
                    seen_wake = worker_wake.wait_since(seen_wake, Duration::from_nanos(rem_ns));
                }
                if stop.load(Ordering::Relaxed) {
                    break;
                }

                let tick_start = monotonic_ns().max(1);
                let (
                    global_disable,
                    target_body_stop,
                    target_gimbal_stop,
                    body_generation,
                    torque_mask,
                    target_rad,
                    kp_scale,
                    kd_scale,
                    gimbal_stopped,
                    gimbal_target,
                ) = {
                    let mut g = lock_unpoisoned(&core);
                    let _ = g.poll_deadlines(tick_start);
                    let _ = g.adopt_pending_actuation(tick_start);
                    let inh = g.is_global_inhibited();
                    last_inhibited = inh;
                    let global_disable = inh
                        && (g.body.torque_on_mask != 0
                            || !g.gimbal.is_stopped()
                            || g.has_pending_stop_confirmation());
                    let active_held = (!inh && !g.has_pending_body_stop())
                        .then(|| g.actuation.held().copied())
                        .flatten();
                    let (
                        effective_torque_mask,
                        active_body_generation,
                        target_rad,
                        kp_scale,
                        kd_scale,
                    ) = match active_held {
                        Some(h) if h.active_mask != 0 => (
                            h.active_mask,
                            (h.generation > 0).then_some(h.generation),
                            h.target_rad,
                            h.kp_scale,
                            h.kd_scale,
                        ),
                        _ => (
                            0,
                            None,
                            g.body.position_rad,
                            [1.0; MAX_BODY_JOINTS],
                            [1.0; MAX_BODY_JOINTS],
                        ),
                    };
                    let effective_gimbal_stopped =
                        inh || g.gimbal.is_stopped() || g.has_pending_gimbal_stop();
                    (
                        global_disable,
                        g.body_stop_seq,
                        g.gimbal_stop_seq,
                        active_body_generation,
                        effective_torque_mask,
                        target_rad,
                        kp_scale,
                        kd_scale,
                        effective_gimbal_stopped,
                        g.gimbal.commanded_rad,
                    )
                };
                let (perturb_body, perturb_force) = world.sample_perturbation(tick_start);
                let step_res = if global_disable {
                    Ok(engine.disable_domains(true, true, true))
                } else {
                    let cmd = Slot0StepCommand {
                        generation: body_generation,
                        torque_on_mask: torque_mask,
                        target_rad,
                        kp_scale,
                        kd_scale,
                        gimbal_stopped,
                        gimbal_target_rad: gimbal_target,
                        perturb_body_id: perturb_body,
                        perturb_force_n: perturb_force,
                        perturb_torque_nm: [0.0; 3],
                        perturb_duration_ms: None,
                    };
                    engine.tick(&cmd)
                };
                match step_res {
                    Ok(snap_raw) => {
                        let snap = Arc::new(snap_raw);
                        {
                            let mut g = lock_unpoisoned(&core);
                            let applied_body = if global_disable || torque_mask == 0 {
                                target_body_stop
                            } else {
                                g.confirmed_body_stop_seq
                            };
                            let applied_gimbal = if global_disable || gimbal_stopped {
                                target_gimbal_stop
                            } else {
                                g.confirmed_gimbal_stop_seq
                            };
                            g.apply_engine_snapshot_with_stop_seqs(
                                &snap,
                                applied_body,
                                applied_gimbal,
                            );
                        }
                        slot_wake.notify();
                        if snap.fleet_status != last_fleet_status {
                            last_fleet_status = snap.fleet_status;
                            world.sync_protected_body_ids(engine.protected_body_ids());
                        }
                        let _ = world.publish_snapshot(Arc::clone(&snap), false);
                        publish_pose_snapshot(pose_server.as_ref(), &snap);
                    }
                    Err(err) => {
                        eprintln!("[sim-hald] physics tick fault: {err:#}");
                        let mut g = lock_unpoisoned(&core);
                        let _ = g.inhibit_and_stop_all(monotonic_ns().max(1));
                        drop(g);
                        slot_wake.notify();
                    }
                }

                let next_phase = next_tick_ns.saturating_add(tick_period_ns);
                let after = monotonic_ns();
                const OVERRUN_MIN_GAP_NS: u64 = 2_000_000;
                next_tick_ns = if after >= next_phase {
                    after.saturating_add(OVERRUN_MIN_GAP_NS)
                } else {
                    next_phase
                };
            }
            engine.close();
        })
        .expect("spawn sim-engine-50hz thread")
}
