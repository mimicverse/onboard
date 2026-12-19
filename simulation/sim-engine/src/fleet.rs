// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Typed multi-robot fleet lifecycle (`FleetLifecycle`) and companion tick scheduling.
//!
//! Collapses multi-robot state and shared-world ownership into ONE algebraic state machine
//! (`Disabled | Loading | Failed | Ready`) so status strings and attachment invariants cannot diverge.

use std::{
    collections::BTreeMap,
    sync::{Arc, Mutex},
    thread::{self, JoinHandle},
};

use anyhow::{Context, Result};
use onboard_robot_control_sdk::SkillChannelValue;
use onboard_sim_mujoco::{MJ_NEQDATA, MjData, MjModel, MujocoRuntime};
use onboard_sim_scenario::Rng64;
use serde_json::{Value, json};

pub use crate::fleet_assets::*;
use crate::{
    companion::CompanionPhase,
    compiler::compile_shared_multi_robot_model,
    compiler_spec::{ContactModeParams, apply_mode_contacts, find_model_backlash_joints},
    contracts::{FleetStatus, FleetTargetState, PhysicsGrid, RobotTopology},
    policy_catalog::SharedPolicyCatalog,
    robot_slice::{CompanionObsScratch, RobotSlice, SliceActuationCtx, SlotDriver},
    skill_eval::{EpisodeOutcome, SkillSuccessTracker},
};

enum AsyncFleetOutcome {
    Pending,
    Ready(Box<SharedFleetAssets>),
    Failed(String),
}

/// In-flight background compile job owned by [`FleetLifecycle::Loading`].
pub struct AsyncFleetJob {
    handle: Option<JoinHandle<()>>,
    outcome: Arc<Mutex<AsyncFleetOutcome>>,
}

impl AsyncFleetJob {
    fn join(&mut self) {
        if let Some(h) = self.handle.take() {
            let _ = h.join();
        }
    }
}

impl Drop for AsyncFleetJob {
    fn drop(&mut self) {
        self.join();
    }
}

/// Single algebraic source of truth for multi-robot fleet lifecycle and shared-world ownership.
pub enum FleetLifecycle {
    Disabled,
    Loading(AsyncFleetJob),
    Failed { error: String },
    Ready(Box<AttachedFleet>),
}

/// Manages multi-robot fleet lifecycle, background compile cache, and companion orchestration.
pub struct FleetManager {
    pub lifecycle: FleetLifecycle,
    pub robot_count: usize,
    pub step_count: u64,
    seed: u64,
    pub slot0_rng: Rng64,
    pub robot_body_ids: Vec<usize>,
    cache: BTreeMap<String, SharedFleetAssets>,
    obs_scratch: CompanionObsScratch,
}

/// Bundled read-only context passed into [`FleetManager::pre_tick`].
#[derive(Clone, Copy)]
pub struct FleetPreTickCtx<'a> {
    pub slot0: &'a RobotSlice,
    pub default_pose: DefaultPoseRef<'a>,
    pub target_state: &'a FleetTargetState,
    pub active_mode: Option<&'a str>,
    pub topo: &'a RobotTopology,
    pub grid: PhysicsGrid,
    pub phys: SliceActuationCtx<'a>,
}

impl FleetManager {
    pub fn new(robot_body_ids: Vec<usize>, robot_count: usize, seed: u64) -> Self {
        Self {
            lifecycle: FleetLifecycle::Disabled,
            robot_count,
            step_count: 0,
            seed,
            slot0_rng: Rng64::new(seed ^ 0x517cc1b727220a95),
            robot_body_ids,
            cache: BTreeMap::new(),
            obs_scratch: CompanionObsScratch::default(),
        }
    }

    pub fn status(&self) -> FleetStatus {
        match &self.lifecycle {
            FleetLifecycle::Disabled => FleetStatus::Disabled,
            FleetLifecycle::Loading(_) => FleetStatus::Loading,
            FleetLifecycle::Failed { .. } => FleetStatus::Failed,
            FleetLifecycle::Ready(_) => FleetStatus::Ready,
        }
    }

    pub fn error_message(&self) -> Option<&str> {
        match &self.lifecycle {
            FleetLifecycle::Failed { error } => Some(error.as_str()),
            _ => None,
        }
    }

    pub fn is_attached(&self) -> bool {
        matches!(self.lifecycle, FleetLifecycle::Ready(_))
    }

    pub fn is_loading(&self) -> bool {
        matches!(self.lifecycle, FleetLifecycle::Loading(_))
    }

    pub fn attached(&self) -> Option<&AttachedFleet> {
        match &self.lifecycle {
            FleetLifecycle::Ready(f) => Some(f),
            _ => None,
        }
    }

    pub fn attached_mut(&mut self) -> Option<&mut AttachedFleet> {
        match &mut self.lifecycle {
            FleetLifecycle::Ready(f) => Some(f),
            _ => None,
        }
    }

    /// Stops any in-flight compile job and drops any attached shared world.
    pub fn shutdown(&mut self) {
        if let FleetLifecycle::Loading(mut job) =
            std::mem::replace(&mut self.lifecycle, FleetLifecycle::Disabled)
        {
            job.join();
        }
    }

    /// Enables multi-robot mode, attaching immediately if cached or compiling off-thread otherwise.
    pub fn request_enable(
        &mut self,
        compile_params: FleetCompileParams,
        attach_ctx: FleetAttachContext<'_>,
    ) -> Result<Option<usize>> {
        self.robot_count = compile_params.robot_count;
        if let Some(cached) = self.cache.get(&compile_params.cache_key) {
            let attached = build_attached_fleet(cached, attach_ctx, self.seed)?;
            let nv = attached.model.nv();
            self.lifecycle = FleetLifecycle::Ready(Box::new(attached));
            return Ok(Some(nv));
        }

        self.shutdown();
        let outcome = Arc::new(Mutex::new(AsyncFleetOutcome::Pending));
        let outcome_bg = Arc::clone(&outcome);
        let handle = thread::Builder::new()
            .name("sim-fleet-compile".to_owned())
            .spawn(move || {
                let res = compile_shared_fleet_assets(&compile_params);
                let mut g = outcome_bg.lock().unwrap_or_else(|e| e.into_inner());
                *g = match res {
                    Ok(assets) => AsyncFleetOutcome::Ready(Box::new(assets)),
                    Err(err) => AsyncFleetOutcome::Failed(format!("{err:#}")),
                };
            })
            .context("spawn background multi-robot compile thread")?;
        self.lifecycle = FleetLifecycle::Loading(AsyncFleetJob {
            handle: Some(handle),
            outcome,
        });
        Ok(None)
    }

    /// Polls any in-flight background compile job and attaches cleanly once ready.
    ///
    /// Returns `Ok(Some(shared_nv))` on transition to [`FleetLifecycle::Ready`].
    pub fn poll_async_attach(
        &mut self,
        attach_ctx: FleetAttachContext<'_>,
    ) -> Result<Option<usize>> {
        let state = match &self.lifecycle {
            FleetLifecycle::Loading(job) => {
                let mut g = job.outcome.lock().unwrap_or_else(|e| e.into_inner());
                match &*g {
                    AsyncFleetOutcome::Pending => return Ok(None),
                    AsyncFleetOutcome::Ready(_) | AsyncFleetOutcome::Failed(_) => {
                        std::mem::replace(&mut *g, AsyncFleetOutcome::Pending)
                    }
                }
            }
            _ => return Ok(None),
        };
        self.shutdown();
        match state {
            AsyncFleetOutcome::Pending => Ok(None),
            AsyncFleetOutcome::Failed(error) => {
                self.lifecycle = FleetLifecycle::Failed { error };
                Ok(None)
            }
            AsyncFleetOutcome::Ready(assets) => {
                match build_attached_fleet(&assets, attach_ctx, self.seed) {
                    Ok(attached) => {
                        let nv = attached.model.nv();
                        self.cache.insert(assets.cache_key.clone(), *assets);
                        self.lifecycle = FleetLifecycle::Ready(Box::new(attached));
                        Ok(Some(nv))
                    }
                    Err(err) => {
                        self.lifecycle = FleetLifecycle::Failed {
                            error: format!("{err:#}"),
                        };
                        Ok(None)
                    }
                }
            }
        }
    }

    /// Detaches the shared world, copying Slot 0 state seamlessly back into `single_model`/`single_data`.
    pub fn detach(
        &mut self,
        single_model: &mut MjModel,
        single_data: &mut MjData,
        slot0: &mut RobotSlice,
        body_joint_names: &[String],
    ) -> Result<()> {
        let prev = std::mem::replace(&mut self.lifecycle, FleetLifecycle::Disabled);
        match prev {
            FleetLifecycle::Ready(attached) => {
                let snq = single_model.nq();
                let snv = single_model.nv();
                let snu = single_model.nu();
                let sneq = single_model.neq();
                single_data
                    .qpos_mut()
                    .copy_from_slice(&attached.data.qpos()[..snq]);
                single_data
                    .qvel_mut()
                    .copy_from_slice(&attached.data.qvel()[..snv]);
                single_data
                    .ctrl_mut()
                    .copy_from_slice(&attached.data.ctrl()[..snu]);
                single_data
                    .eq_active_mut()
                    .copy_from_slice(&attached.data.eq_active()[..sneq]);
                single_model
                    .eq_data_mut()
                    .copy_from_slice(&attached.model.eq_data()[..sneq * MJ_NEQDATA]);
                let backlash_slot0 = find_model_backlash_joints(single_model, body_joint_names, "");
                slot0.actuator = slot0
                    .actuator
                    .rebind_preserving_state(single_model, &backlash_slot0)?;
                single_data.forward(single_model);
            }
            FleetLifecycle::Loading(mut job) => {
                job.join();
            }
            FleetLifecycle::Disabled | FleetLifecycle::Failed { .. } => {}
        }
        Ok(())
    }

    /// Resets every companion slice to match a canonical reset pose.
    pub fn sync_reset_pose(
        &mut self,
        slot0: &RobotSlice,
        mode_id: Option<&str>,
        pose_qpos: &[f64],
        phys: SliceActuationCtx<'_>,
    ) {
        let FleetLifecycle::Ready(ref mut attached) = self.lifecycle else {
            return;
        };
        attached.mode = FleetMode::Idle;
        attached.applied_skill_id = None;
        reset_companions_to_pose(attached, slot0, mode_id, pose_qpos, phys);
    }

    /// Synchronously compiles and attaches an N-robot shared world with a pre-built catalog.
    pub fn attach_with_catalog(
        &mut self,
        runtime: &MujocoRuntime,
        robot_count: usize,
        catalog: Arc<SharedPolicyCatalog>,
        attach_ctx: FleetAttachContext<'_>,
    ) -> Result<usize> {
        self.shutdown();
        let template_model =
            compile_shared_multi_robot_model(runtime, attach_ctx.assembly, robot_count)?;
        let arena = extract_arena_geometry(
            attach_ctx.single_model,
            &attach_ctx.topo.robot_body_ids,
            attach_ctx.slot0.root_body_id,
        );
        let assets = SharedFleetAssets {
            cache_key: format!("in-memory:{robot_count}"),
            robot_count,
            template_model,
            catalog,
            arena,
        };
        self.robot_count = robot_count;
        let attached = build_attached_fleet(&assets, attach_ctx, self.seed)?;
        let nv = attached.model.nv();
        self.lifecycle = FleetLifecycle::Ready(Box::new(attached));
        Ok(nv)
    }

    /// Clears companion active skill mode and returns all companions to [`CompanionPhase::Idle`].
    pub fn clear_skill_mode(&mut self) {
        let FleetLifecycle::Ready(ref mut attached) = self.lifecycle else {
            return;
        };
        attached.mode = FleetMode::Idle;
        attached.applied_skill_id = None;
        for comp in attached.companions.iter_mut() {
            if let SlotDriver::Companion(ref mut b) = comp.driver {
                b.clear_policy();
                b.phase = CompanionPhase::Idle;
            }
            comp.disturb_active_this_tick = false;
            comp.last_tick_disturb_force = None;
        }
    }

    /// Clears companion episode tracking and disturbance flags when `sim_test_active` stops,
    /// preventing already-finalized/aborted companion episodes from re-syncing on later ticks.
    pub fn clear_companion_episode_tracking(&mut self) {
        let FleetLifecycle::Ready(ref mut attached) = self.lifecycle else {
            return;
        };
        for comp in attached.companions.iter_mut() {
            if let SlotDriver::Companion(ref mut b) = comp.driver {
                b.episode_stage = None;
                b.pending_episode_outcome = None;
                b.last_reflex_outcome = None;
                if b.phase == CompanionPhase::Observe {
                    b.phase = CompanionPhase::Idle;
                }
            }
            comp.disturb_active_this_tick = false;
            comp.last_tick_disturb_force = None;
        }
    }

    /// Runs companion policy inference BEFORE the shared 200 Hz physics substep loop.
    pub fn pre_tick(&mut self, ctx: FleetPreTickCtx<'_>) -> Result<()> {
        let FleetLifecycle::Ready(ref mut attached) = self.lifecycle else {
            return Ok(());
        };
        let (slot0, target_state, phys) = (ctx.slot0, ctx.target_state, ctx.phys);
        sync_target_state_to_live_inputs(attached, target_state);

        let energized = !slot0.is_body_all_off();
        let keep_active =
            energized || (target_state.sim_test_active && target_state.active_skill_id.is_some());
        if !keep_active {
            if attached.mode != FleetMode::Idle {
                attached.mode = FleetMode::Idle;
                for comp in attached.companions.iter_mut() {
                    if let SlotDriver::Companion(ref mut b) = comp.driver {
                        b.clear_policy();
                        b.phase = CompanionPhase::Idle;
                    }
                    comp.disturb_active_this_tick = false;
                    comp.last_tick_disturb_force = None;
                }
            }
            let slot0_eq = slot0.own_eq_active(&attached.data);
            for comp in attached.companions.iter_mut() {
                comp.body_off.fill(true);
                comp.head_off.fill(true);
                comp.disturb_active_this_tick = false;
                comp.last_tick_disturb_force = None;
                comp.set_own_eq(&mut attached.model, &mut attached.data, slot0_eq, None);
            }
            attached.pre_tick_mode = Some(FleetMode::Idle);
            return Ok(());
        }

        enter_active_mode(
            attached,
            slot0,
            ctx.default_pose,
            target_state,
            ctx.active_mode,
            phys,
        )?;
        attached.pre_tick_mode = Some(attached.mode.clone());
        let catalog = Arc::clone(&attached.catalog);

        match attached.mode.clone() {
            FleetMode::Reflex => {
                for comp in attached.companions.iter_mut() {
                    if let Some(action) = comp.run_companion_reflex_pre(
                        &attached.data,
                        ctx.topo,
                        ctx.grid,
                        &mut self.obs_scratch,
                    ) {
                        comp.apply_companion_step_action(
                            &action,
                            Some(&catalog),
                            &mut attached.model,
                            phys,
                        )?;
                    }
                }
            }
            FleetMode::Continuous(ref sid) => {
                let cmd = attached
                    .live_input_by_skill
                    .get(sid)
                    .cloned()
                    .unwrap_or_default();
                for comp in attached.companions.iter_mut() {
                    if let Some(action) = comp.run_companion_continuous_pre(
                        &attached.data,
                        &cmd,
                        ctx.topo,
                        ctx.grid,
                        &mut self.obs_scratch,
                    ) {
                        comp.apply_companion_step_action(
                            &action,
                            Some(&catalog),
                            &mut attached.model,
                            phys,
                        )?;
                    }
                }
            }
            FleetMode::Mirror => {
                let kp_regs = &slot0.actuator.core.kp_gain;
                let kd_regs = &slot0.actuator.core.kd_gain;
                for comp in attached.companions.iter_mut() {
                    comp.body_off.copy_from_slice(&slot0.body_off);
                    comp.head_off.copy_from_slice(&slot0.head_off);
                    comp.body_target.copy_from_slice(&slot0.body_target);
                    comp.head_target.copy_from_slice(&slot0.head_target);
                    comp.actuator.set_gains(kp_regs, kd_regs)?;
                    comp.disturb_active_this_tick = false;
                    comp.last_tick_disturb_force = None;
                }
            }
            FleetMode::Idle => {}
        }
        Ok(())
    }

    /// Advances companion episode completion (finalizing scoring BEFORE respawn) right after
    /// the 200 Hz substep loop.
    pub fn post_tick(
        &mut self,
        default_pose: DefaultPoseRef<'_>,
        phys: SliceActuationCtx<'_>,
        skill_eval: &mut SkillSuccessTracker,
    ) -> Result<()> {
        let FleetLifecycle::Ready(ref mut attached) = self.lifecycle else {
            return Ok(());
        };
        let catalog = Arc::clone(&attached.catalog);
        let arena = ArenaSpawnCtx {
            robot_root_ids: &attached.robot_root_ids,
            world_prop_body_ids: &attached.world_prop_body_ids,
        };
        let mut any_respawned = false;
        match attached.pre_tick_mode.clone() {
            Some(FleetMode::Reflex) => {
                for comp in attached.companions.iter_mut() {
                    let prev_attempts = match &comp.driver {
                        SlotDriver::Companion(b) => b.push_attempts,
                        SlotDriver::ExternalHal => 0,
                    };
                    let finished_outcome = match &mut comp.driver {
                        SlotDriver::Companion(b) => b.step_reflex_post(),
                        SlotDriver::ExternalHal => None,
                    };
                    if let Some(outcome) = finished_outcome {
                        // Finalize episode scoring BEFORE respawning the companion so the final
                        // physics substep's evidence is preserved identically to Slot 0.
                        skill_eval.finalize_episode(comp.slot_idx, outcome);
                        start_companion_reflex_episode(
                            comp,
                            &catalog,
                            arena,
                            (&mut attached.model, &mut attached.data),
                            default_pose,
                            phys,
                        )?;
                        any_respawned = true;
                    } else if let SlotDriver::Companion(ref mut b) = comp.driver {
                        if let Some(
                            pending @ (EpisodeOutcome::Recovered | EpisodeOutcome::Braced),
                        ) = b.pending_episode_outcome
                        {
                            skill_eval.record_outcome(comp.slot_idx, pending);
                        }
                        if b.push_attempts != prev_attempts && b.push_force != [0.0; 3] {
                            let force = b.push_force;
                            let mut rng = b.rng.split();
                            comp.sample_push_point(&attached.data, force, &mut rng);
                            comp.disturb_force = force;
                        }
                    }
                }
            }
            Some(FleetMode::Continuous(ref sid)) => {
                let cmd = attached
                    .live_input_by_skill
                    .get(sid)
                    .cloned()
                    .unwrap_or_default();
                for comp in attached.companions.iter_mut() {
                    let qpos = attached.data.qpos();
                    let pos_xy = (qpos[comp.root_qpos_adr], qpos[comp.root_qpos_adr + 1]);
                    let root_z = qpos[comp.root_qpos_adr + 2];
                    let restart_sid = match &mut comp.driver {
                        SlotDriver::Companion(b) => b.step_continuous_post(pos_xy, root_z),
                        SlotDriver::ExternalHal => None,
                    };
                    if let Some(restart_id) = restart_sid {
                        start_companion_continuous(
                            comp,
                            &catalog,
                            &restart_id,
                            &cmd,
                            arena,
                            (&mut attached.model, &mut attached.data),
                            phys,
                        )?;
                        any_respawned = true;
                    }
                }
            }
            _ => {}
        }
        if any_respawned {
            attached.data.forward(&attached.model);
            for comp in attached.companions.iter_mut() {
                comp.actuator
                    .prime_controller(&attached.data, &comp.body_target)?;
            }
        }
        self.step_count = self.step_count.saturating_add(1);
        Ok(())
    }

    /// Read-only per-robot pose & status JSON frame matching Web UI (`None` when disabled).
    pub fn render_payload_if_active(
        &self,
        fallback_data: &MjData,
        target_state: &FleetTargetState,
    ) -> Option<Value> {
        let status = self.status();
        if status == FleetStatus::Disabled {
            return None;
        }
        let attached = self.attached();
        let data = attached.map_or(fallback_data, |a| &a.data);
        let total_robots = attached.map_or(1, |a| a.all_robot_body_ids.len());
        let (xpos, xquat) = (data.xpos(), data.xquat());
        let mut poses = Vec::with_capacity(total_robots * self.robot_body_ids.len() * 7);
        let r4 = |v: f64| (v * 10_000.0).round() / 10_000.0;
        let body_groups: Vec<&[usize]> = match attached {
            Some(a) => a.all_robot_body_ids.iter().map(Vec::as_slice).collect(),
            None => vec![self.robot_body_ids.as_slice()],
        };
        for bids in body_groups {
            for &bid in bids {
                let (p, q) = (bid * 3, bid * 4);
                poses.extend_from_slice(&[
                    r4(xpos[p]),
                    r4(xpos[p + 1]),
                    r4(xpos[p + 2]),
                    r4(xquat[q]),
                    r4(xquat[q + 1]),
                    r4(xquat[q + 2]),
                    r4(xquat[q + 3]),
                ]);
            }
        }
        let mut walking =
            usize::from(attached.is_some_and(|a| matches!(a.mode, FleetMode::Continuous(_))));
        let (mut protecting, mut pushing) = (0usize, 0usize);
        if let Some(a) = attached {
            for comp in &a.companions {
                if let SlotDriver::Companion(ref brain) = comp.driver {
                    match brain.phase {
                        CompanionPhase::Protecting(_) => protecting += 1,
                        CompanionPhase::Continuous => walking += 1,
                        CompanionPhase::Upright if brain.active_skill_id.is_some() => walking += 1,
                        _ => {}
                    }
                }
                pushing += usize::from(comp.last_tick_disturb_force.is_some());
            }
        }
        Some(json!({
            "enabled": attached.is_some(),
            "status": status.as_str(),
            "error": self.error_message(),
            "robot_count": total_robots,
            "robot_body_ids": self.robot_body_ids,
            "mode": attached.map_or_else(|| status.as_str().to_owned(), |a| a.mode.label()),
            "active_skill": target_state.active_skill_id,
            "walking_count": walking,
            "protecting_count": protecting,
            "pushing_count": pushing,
            "step": self.step_count,
            "poses": poses,
        }))
    }
}

fn sync_target_state_to_live_inputs(attached: &mut AttachedFleet, target_state: &FleetTargetState) {
    let Some(ref sid) = target_state.active_skill_id else {
        attached.applied_skill_id = None;
        attached.applied_input_epoch = target_state.input_epoch;
        return;
    };
    let skill_changed = attached.applied_skill_id.as_deref() != Some(sid.as_str());
    if !skill_changed && attached.applied_input_epoch == target_state.input_epoch {
        return;
    }
    if let Some(bundle) = attached.catalog.continuous_skills.get(sid) {
        if skill_changed {
            attached
                .live_input_by_skill
                .insert(sid.clone(), bundle.default_input.clone());
        }
        if !target_state.live_input_ticks.is_empty() {
            let entry = attached
                .live_input_by_skill
                .entry(sid.clone())
                .or_insert_with(|| bundle.default_input.clone());
            for ch in &bundle.capability.channels {
                if let Some(&ticks) = target_state.live_input_ticks.get(&ch.id) {
                    let clamped = ticks.clamp(ch.min_ticks, ch.max_ticks);
                    if let Some(existing) =
                        entry.channels.iter_mut().find(|c| c.channel_id == ch.id)
                    {
                        existing.value_ticks = clamped;
                    } else {
                        entry.channels.push(SkillChannelValue {
                            channel_id: ch.id.clone(),
                            value_ticks: clamped,
                        });
                    }
                }
            }
            entry
                .channels
                .sort_by(|a, b| a.channel_id.cmp(&b.channel_id));
        }
    }
    attached.applied_skill_id = Some(sid.clone());
    attached.applied_input_epoch = target_state.input_epoch;
}

fn enter_active_mode(
    attached: &mut AttachedFleet,
    slot0: &RobotSlice,
    default_pose: DefaultPoseRef<'_>,
    target_state: &FleetTargetState,
    active_mode: Option<&str>,
    phys: SliceActuationCtx<'_>,
) -> Result<()> {
    let catalog = Arc::clone(&attached.catalog);
    let sid = target_state
        .active_skill_id
        .as_deref()
        .or_else(|| (!slot0.is_body_all_off()).then_some(active_mode).flatten());
    let arena = ArenaSpawnCtx {
        robot_root_ids: &attached.robot_root_ids,
        world_prop_body_ids: &attached.world_prop_body_ids,
    };

    if let Some(ref reflex) = catalog.reflex
        && sid == Some(reflex.skill_id.as_str())
    {
        if attached.mode != FleetMode::Reflex {
            attached.mode = FleetMode::Reflex;
            for comp in attached.companions.iter_mut() {
                start_companion_reflex_episode(
                    comp,
                    &catalog,
                    arena,
                    (&mut attached.model, &mut attached.data),
                    default_pose,
                    phys,
                )?;
            }
            attached.data.forward(&attached.model);
            for comp in attached.companions.iter_mut() {
                comp.actuator
                    .prime_controller(&attached.data, &comp.body_target)?;
            }
        }
        return Ok(());
    }

    if let Some(skill_id) = sid
        && catalog.continuous_skills.contains_key(skill_id)
    {
        let target_mode = FleetMode::Continuous(skill_id.to_owned());
        if attached.mode != target_mode {
            attached.mode = target_mode;
            let cmd = attached
                .live_input_by_skill
                .get(skill_id)
                .cloned()
                .unwrap_or_default();
            for comp in attached.companions.iter_mut() {
                start_companion_continuous(
                    comp,
                    &catalog,
                    skill_id,
                    &cmd,
                    arena,
                    (&mut attached.model, &mut attached.data),
                    phys,
                )?;
            }
            attached.data.forward(&attached.model);
            for comp in attached.companions.iter_mut() {
                comp.actuator
                    .prime_controller(&attached.data, &comp.body_target)?;
            }
        }
        return Ok(());
    }

    if attached.mode != FleetMode::Mirror {
        attached.mode = FleetMode::Mirror;
        let vin = slot0.actuator.supply_voltage_v();
        let delay = slot0.delay_steps;
        for comp in attached.companions.iter_mut() {
            if let SlotDriver::Companion(ref mut b) = comp.driver {
                b.clear_policy();
                b.phase = CompanionPhase::Mirror;
            }
            comp.disturb_active_this_tick = false;
            comp.last_tick_disturb_force = None;
            comp.set_own_eq(&mut attached.model, &mut attached.data, false, None);
            apply_mode_contacts(
                &mut attached.model,
                &ContactModeParams {
                    mode_actuation: phys.mode_actuation,
                    base_support_geoms: phys.base_support_geoms,
                    base_ccd_iterations: phys.base_ccd_iterations,
                    base_multi_ccd: phys.base_multi_ccd,
                    mode_id: sid,
                    ccd_override: None,
                    multi_ccd_override: None,
                    geom_prefix: &comp.prefix,
                },
            );
            comp.actuator.set_supply_voltage(&mut attached.model, vin)?;
            comp.actuator.reset();
            comp.body_target.copy_from_slice(&slot0.body_target);
            comp.reset_target_queue(delay, &slot0.body_target);
            comp.actuator
                .prime_controller(&attached.data, &comp.body_target)?;
        }
    }
    Ok(())
}
