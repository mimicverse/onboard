// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Unified pure-Rust MuJoCo 4.0.1 simulation world engine (`WorldEngine`).
//!
//! Runs single-robot and N-robot shared-world physics uniformly via `active_world_ref` /
//! `active_world_mut` over [`RobotSlice`] (`SlotDriver::ExternalHal` + `SlotDriver::Companion`).

use std::{collections::BTreeMap, path::PathBuf, sync::Arc};

use anyhow::{Context, Result, bail};
use onboard_sim_mujoco::{MjData, MjModel, MujocoRuntime};
use serde_json::Value;

use crate::{
    actuator::ActuatorParameters,
    compiler::ModelAssemblyInputs,
    compiler_spec::{ContactModeParams, apply_mode_contacts},
    config::{
        ControlAck, EngineTickSnapshot, Slot0StepCommand, WorldEngineConfig, WorldReadyMetadata,
    },
    contracts::{FleetTargetState, MAX_MULTI_ROBOT_COUNT, PhysicsGrid, RobotTopology},
    disturbance::InteractionEngine,
    fleet::{
        DefaultPoseRef, FleetAttachContext, FleetCompileParams, FleetManager, FleetPreTickCtx,
    },
    gimbal::HeadAxisParams,
    policy_catalog::SharedPolicyCatalog,
    robot_slice::{RobotSlice, SpawnPose},
    skill_eval::{EpisodeOutcome, SkillSuccessTracker},
    slot0_eval::{ReflexSettleContract, Slot0ReflexStepObs, Slot0ReflexTracker},
    world_engine_init::{
        DEFAULT_POSE_KEY, SnapshotInputs, SubstepEvalArgs, WorldArtifactIdentity, active_world_mut,
        active_world_ref, apply_slot0_command, build_tick_snapshot, clear_slot0_disturbance,
        initialize_world_engine, phys_ctx, run_physics_substeps, validate_disturbance_pulse,
    },
};

macro_rules! fleet_attach_ctx {
    ($self:expr) => {
        FleetAttachContext {
            single_model: &$self.single_model,
            single_data: &$self.single_data,
            slot0: &mut $self.slot0,
            active_mode: $self.active_mode.as_deref(),
            topo: &$self.topo,
            grid: $self.grid,
            head_params: $self.head_params.as_deref(),
            actuator_params: &$self.actuator_params,
            assembly: &$self.assembly,
            phys: phys_ctx(&$self.assembly, $self.grid.substeps),
        }
    };
}

/// Authoritative in-process pure-Rust MuJoCo simulation world engine.
pub struct WorldEngine {
    runtime: MujocoRuntime,
    config: WorldEngineConfig,
    assembly: ModelAssemblyInputs,
    actuator_params: ActuatorParameters,
    topo: RobotTopology,
    grid: PhysicsGrid,
    head_params: Option<Vec<HeadAxisParams>>,
    identity: WorldArtifactIdentity,
    simulation_tests: Value,
    continuous_capabilities: Value,

    single_model: MjModel,
    single_data: MjData,

    slot0: RobotSlice,
    interaction: InteractionEngine,
    skill_eval: SkillSuccessTracker,
    reflex_settle_contracts: BTreeMap<String, ReflexSettleContract>,
    slot0_reflex: Slot0ReflexTracker,
    fleet: FleetManager,
    target_state: FleetTargetState,
    friction_by_dof: Vec<f64>,

    reset_poses: BTreeMap<String, Vec<f64>>,
    canonical_pose_names: Vec<String>,
    active_mode: Option<String>,
    armed_reflex_skill_id: Option<String>,
    bound_generation: Option<u64>,
    slot0_disturb_ticks_rem: u64,
    step: u64,
    state_revision: u64,
}

impl WorldEngine {
    /// Initializes and verifies a sealed simulation world from [`WorldEngineConfig`].
    pub fn new(runtime: MujocoRuntime, config: WorldEngineConfig) -> Result<Self> {
        let init = initialize_world_engine(runtime, config)?;
        let initial_baseline_z = init.assembly.xyz[2];
        Ok(Self {
            runtime: init.runtime,
            config: init.config,
            assembly: init.assembly,
            actuator_params: init.actuator_params,
            topo: init.topo,
            grid: init.grid,
            head_params: init.head_params,
            identity: init.identity,
            simulation_tests: init.simulation_tests,
            continuous_capabilities: init.continuous_capabilities,
            single_model: init.single_model,
            single_data: init.single_data,
            slot0: init.slot0,
            interaction: init.interaction,
            skill_eval: init.skill_eval,
            reflex_settle_contracts: init.reflex_settle_contracts,
            slot0_reflex: Slot0ReflexTracker {
                baseline_z: Some(initial_baseline_z),
                ..Slot0ReflexTracker::default()
            },
            fleet: init.fleet,
            target_state: FleetTargetState::default(),
            friction_by_dof: init.friction_by_dof,
            reset_poses: init.reset_poses,
            canonical_pose_names: init.canonical_pose_names,
            active_mode: None,
            armed_reflex_skill_id: None,
            bound_generation: None,
            slot0_disturb_ticks_rem: 0,
            step: 0,
            state_revision: 0,
        })
    }

    /// Returns static ready-time world, topology, limits, and skill-test metadata.
    pub fn ready_metadata(&self) -> WorldReadyMetadata {
        WorldReadyMetadata {
            world_mode: self.identity.world_mode.clone(),
            effective_world_sha256: self.identity.effective_world_sha256.clone(),
            mjb_sha256: self.identity.mjb_sha256.clone(),
            layout_sha256: self.identity.layout_sha256.clone(),
            robot_root_body_id: self.slot0.root_body_id,
            canonical_poses: self.canonical_pose_names.clone(),
            period_ns: self.grid.period_ns,
            body_joint_names: self.topo.body_joint_names.clone(),
            head_axis_count: self.topo.head_joint_names.len(),
            head_axis_roles: self.topo.head_axis_roles.clone(),
            gimbal_present_mask: self.topo.gimbal_present_mask,
            robot_mass_kg: self.topo.robot_mass_kg,
            simulation_tests: self.simulation_tests.clone(),
            continuous_capabilities: self.continuous_capabilities.clone(),
            body_limits_rad: self.topo.body_limits_rad.clone(),
            gimbal_limits_rad: self.topo.gimbal_limits_rad.clone(),
            gimbal_home_rad: self.topo.gimbal_home_rad.clone(),
        }
    }

    /// Returns the already-verified `world-scene.json` document loaded or compiled at boot.
    pub fn scene_doc(&self) -> Option<&Value> {
        self.identity.scene_doc.as_ref()
    }

    pub fn is_multi_robot_attached(&self) -> bool {
        self.fleet.is_attached()
    }

    pub fn physics_dt(&self) -> f64 {
        self.grid.physics_dt
    }

    fn base_multi_ccd(&self) -> bool {
        self.assembly.scene.simulation.multi_ccd.unwrap_or(false)
    }

    /// Returns the authoritative set of body IDs protected from interactive sandbox drag wrenches
    /// (world body 0, Slot 0 robot bodies, and all currently attached companion robot bodies).
    pub fn protected_body_ids(&self) -> &std::collections::BTreeSet<usize> {
        &self.interaction.protected_body_ids
    }

    fn sync_interaction_protected_bodies(&mut self) {
        self.interaction.protected_body_ids.clear();
        self.interaction.protected_body_ids.insert(0);
        for &bid in &self.topo.robot_body_ids {
            self.interaction.protected_body_ids.insert(bid);
        }
        if let Some(attached) = self.fleet.attached() {
            for comp in &attached.companions {
                for &bid in &comp.body_ids {
                    self.interaction.protected_body_ids.insert(bid);
                }
            }
        }
    }

    /// Validates, clamps, and arms a direct sandbox wrench via [`InteractionEngine`]
    /// (protecting world body `0`, Slot 0, and any attached multi-robot companions).
    pub fn validate_and_set_direct_wrench(
        &mut self,
        body_id: usize,
        force_n: [f64; 3],
        torque_nm: [f64; 3],
        duration_ms: u32,
    ) -> Result<([f64; 3], [f64; 3])> {
        let world = active_world_ref(&self.fleet, &self.single_model, &self.single_data);
        self.interaction
            .set_direct_wrench(world.model, body_id, force_n, torque_nm, duration_ms)
    }

    /// Clears any active interactive sandbox direct wrench immediately.
    pub fn clear_direct_wrench(&mut self) {
        let world = active_world_mut(
            &mut self.fleet,
            &mut self.single_model,
            &mut self.single_data,
        );
        self.interaction.clear_interaction_forces(world.data);
    }

    fn apply_slot0_mode_actuation(&mut self, mode_id: Option<&str>) -> Result<()> {
        let base_multi = self.base_multi_ccd();
        let substeps = self.grid.substeps;
        let base_vin = self.actuator_params.supply_voltage_v;
        let mcfg = mode_id.and_then(|m| self.assembly.scenario.mode_actuation.get(m));
        let vin = mcfg
            .and_then(|c| c.get("vin"))
            .and_then(Value::as_f64)
            .unwrap_or(base_vin);
        let delay = mcfg
            .and_then(|c| c.get("delay_steps"))
            .and_then(Value::as_u64)
            .map(|v| (v as usize).min(substeps))
            .unwrap_or(self.assembly.scenario.actuation_delay_steps);

        let world = active_world_mut(
            &mut self.fleet,
            &mut self.single_model,
            &mut self.single_data,
        );
        apply_mode_contacts(
            world.model,
            &ContactModeParams {
                mode_actuation: &self.assembly.scenario.mode_actuation,
                base_support_geoms: &self.assembly.scenario.support_geoms,
                base_ccd_iterations: self.assembly.scene.simulation.ccd_iterations,
                base_multi_ccd: base_multi,
                mode_id,
                ccd_override: None,
                multi_ccd_override: None,
                geom_prefix: "",
            },
        );
        self.slot0.actuator.set_supply_voltage(world.model, vin)?;
        self.slot0.reset_target_queue_to_current(delay);
        self.active_mode = mode_id.map(str::to_owned);
        Ok(())
    }

    /// Reads the current full telemetry + visual + Req-0x04 snapshot without stepping physics.
    pub fn snapshot(&self) -> EngineTickSnapshot {
        let world = active_world_ref(&self.fleet, &self.single_model, &self.single_data);
        build_tick_snapshot(SnapshotInputs {
            world,
            single_data: &self.single_data,
            slot0: &self.slot0,
            topo: &self.topo,
            fleet: &self.fleet,
            target_state: &self.target_state,
            skill_eval: &self.skill_eval,
            world_epoch: self.interaction.world_epoch,
            step: self.step,
            state_revision: self.state_revision,
        })
    }

    /// Explicitly latches an outcome (`Recovered`, `Braced`, `NotTriggered`, `Aborted`) on Slot 0's
    /// active episode before observe-window completion or `Release`.
    pub fn record_slot0_reflex_outcome(&mut self, outcome: EpisodeOutcome) {
        self.skill_eval.record_outcome(0, outcome);
    }

    /// Explicitly finalizes Slot 0's active episode before reset or `Release`.
    pub fn finalize_slot0_episode(&mut self, outcome: EpisodeOutcome) {
        self.skill_eval.finalize_episode(0, outcome);
        self.slot0_reflex.clear_trigger();
    }

    /// Aborts Slot 0's active episode without counting it in the completed denominator.
    pub fn abort_slot0_episode(&mut self) {
        self.skill_eval.abort_episode(0);
        self.slot0_reflex.clear_trigger();
    }

    /// Returns the latest `skill_eval` summary JSON (if a skill with criteria is active).
    pub fn skill_eval_snapshot(&self) -> Option<Value> {
        self.skill_eval.snapshot()
    }

    /// Advances the simulation by one 50 Hz control tick (`decimation` MuJoCo substeps).
    pub fn tick(&mut self, cmd: &Slot0StepCommand) -> Result<EngineTickSnapshot> {
        if cmd.torque_on_mask != 0
            && let Some(cmd_gen) = cmd.generation.filter(|&g| g > 0)
        {
            match self.bound_generation {
                None => self.bound_generation = Some(cmd_gen),
                Some(bound) if bound != cmd_gen => {
                    if let Some(armed) = self.armed_reflex_skill_id.take() {
                        self.apply_slot0_mode_actuation(Some(&armed))?;
                        self.skill_eval.select_skill(Some(&armed));
                        let world =
                            active_world_ref(&self.fleet, &self.single_model, &self.single_data);
                        let rz = world.data.qpos()[self.slot0.root_qpos_adr + 2];
                        let bz = self.slot0_reflex.baseline_z.unwrap_or(rz);
                        self.skill_eval.mark_triggered(0, Some(bz));
                        let contract = self.reflex_settle_contracts.get(&armed).cloned();
                        self.slot0_reflex.on_triggered(cmd_gen, self.step, contract);
                    }
                    self.bound_generation = Some(cmd_gen);
                }
                _ => {}
            }
        } else if cmd.torque_on_mask == 0 {
            if !self.slot0.is_body_all_off() {
                self.slot0_reflex.on_body_deenergizing(&mut self.skill_eval);
            }
            self.bound_generation = None;
        }

        {
            let world = active_world_mut(
                &mut self.fleet,
                &mut self.single_model,
                &mut self.single_data,
            );
            apply_slot0_command(
                &mut self.slot0,
                &mut self.interaction,
                world.model,
                world.data,
                &self.topo,
                cmd,
            )?;
        }

        if self.fleet.is_loading() {
            let attach_ctx = fleet_attach_ctx!(self);
            if let Some(shared_nv) = self.fleet.poll_async_attach(attach_ctx)? {
                self.friction_by_dof.resize(shared_nv, 0.0);
                self.sync_interaction_protected_bodies();
            }
        }

        if self.slot0_disturb_ticks_rem > 0 {
            self.slot0.disturb_active_this_tick = true;
            self.slot0.last_tick_disturb_force = Some(self.slot0.disturb_force);
        } else {
            self.slot0.disturb_active_this_tick = false;
            self.slot0.last_tick_disturb_force = None;
        }

        let default_pose = DefaultPoseRef {
            home: self.assembly.home.as_slice(),
            xyz: self.assembly.xyz,
            quat: self.assembly.quat,
        };
        let phys = phys_ctx(&self.assembly, self.grid.substeps);
        self.fleet.pre_tick(FleetPreTickCtx {
            slot0: &self.slot0,
            default_pose,
            target_state: &self.target_state,
            active_mode: self.active_mode.as_deref(),
            topo: &self.topo,
            grid: self.grid,
            phys,
        })?;

        {
            let world = active_world_ref(&self.fleet, &self.single_model, &self.single_data);
            if !world.companions.is_empty() {
                let mut views = Vec::with_capacity(world.companions.len());
                for comp in world.companions {
                    views.push(comp.eval_view());
                }
                self.skill_eval.sync_companion_lifecycle(&views, world.data);
            }
            let qpos = world.data.qpos();
            let qvel = world.data.qvel();
            let a = self.slot0.root_qpos_adr;
            let d = self.slot0.root_dof_adr;
            let body_q: Vec<f64> = self.slot0.body_pos_ids.iter().map(|&i| qpos[i]).collect();
            let head_q: Vec<f64> = self.slot0.head_pos_ids.iter().map(|&i| qpos[i]).collect();
            let step_obs = Slot0ReflexStepObs {
                cmd_generation: cmd.generation,
                body_all_off: self.slot0.is_body_all_off(),
                step: self.step,
                root_quat_wxyz: [qpos[a + 3], qpos[a + 4], qpos[a + 5], qpos[a + 6]],
                root_ang_vel: [qvel[d + 3], qvel[d + 4], qvel[d + 5]],
                body_q: &body_q,
                head_q: &head_q,
            };
            self.slot0_reflex
                .observe_reflex_step(&mut self.skill_eval, &step_obs);
        }

        {
            let world = active_world_mut(
                &mut self.fleet,
                &mut self.single_model,
                &mut self.single_data,
            );
            let mut eval_args = SubstepEvalArgs {
                skill_eval: &mut self.skill_eval,
                body_limits: &self.topo.body_limits_rad,
                head_limits: &self.topo.gimbal_limits_rad,
            };
            run_physics_substeps(
                world,
                &mut self.slot0,
                &mut self.interaction,
                &mut self.friction_by_dof,
                self.grid.substeps,
                &mut eval_args,
            )?;
        }
        self.fleet
            .post_tick(default_pose, phys, &mut self.skill_eval)?;

        if self.slot0_disturb_ticks_rem > 0 {
            self.slot0_disturb_ticks_rem -= 1;
            if self.slot0_disturb_ticks_rem == 0 {
                self.slot0.disturb_force = [0.0; 3];
            }
        }
        self.step = self.step.saturating_add(1);
        self.state_revision = self.state_revision.saturating_add(1);
        Ok(self.snapshot())
    }

    /// Disables body and/or head actuator torque immediately (and clears wrenches on global stop).
    pub fn disable_domains(
        &mut self,
        disable_body: bool,
        disable_head: bool,
        global_stop: bool,
    ) -> EngineTickSnapshot {
        if disable_body {
            if !global_stop {
                self.slot0_reflex.on_body_deenergizing(&mut self.skill_eval);
            }
            self.bound_generation = None;
            self.slot0.body_off.fill(true);
            let world = active_world_mut(
                &mut self.fleet,
                &mut self.single_model,
                &mut self.single_data,
            );
            let ctrl = world.data.ctrl_mut();
            for &cid in &self.slot0.body_ctrl_ids {
                ctrl[cid] = 0.0;
            }
        }
        if disable_head {
            self.slot0.head_off.fill(true);
            self.slot0.head_adopted = false;
            let world = active_world_mut(
                &mut self.fleet,
                &mut self.single_model,
                &mut self.single_data,
            );
            let ctrl = world.data.ctrl_mut();
            for &cid in &self.slot0.head_ctrl_ids {
                ctrl[cid] = 0.0;
            }
        }
        if global_stop {
            let world = active_world_mut(
                &mut self.fleet,
                &mut self.single_model,
                &mut self.single_data,
            );
            self.interaction.clear_interaction_forces(world.data);
            clear_slot0_disturbance(&mut self.slot0, &mut self.slot0_disturb_ticks_rem);
            if disable_body {
                self.target_state.clear_all();
                self.armed_reflex_skill_id = None;
                self.slot0_reflex
                    .reset_episode(self.slot0_reflex.baseline_z);
                self.skill_eval.clear();
            }
        }
        self.state_revision = self.state_revision.saturating_add(1);
        self.snapshot()
    }

    /// Resets the simulation world and places Slot 0 (and companions) at a sealed canonical pose
    /// when `!slot0_only`, or resets ONLY Slot 0 in place when `slot0_only` (multi-robot episode cycling).
    pub fn reset_pose(&mut self, skill_id: &str, slot0_only: bool) -> Result<EngineTickSnapshot> {
        let key = if skill_id.trim().is_empty() {
            DEFAULT_POSE_KEY
        } else {
            skill_id.trim()
        };
        let pose_qpos = self
            .reset_poses
            .get(key)
            .cloned()
            .with_context(|| format!("Unknown canonical pose {skill_id:?}"))?;

        // Finalize any still-open Slot 0 episode BEFORE resetting world physics / state.
        if slot0_only {
            self.slot0_reflex
                .finalize_before_reset(&mut self.skill_eval, self.slot0.is_body_all_off());
        }
        {
            let world = active_world_mut(
                &mut self.fleet,
                &mut self.single_model,
                &mut self.single_data,
            );
            if !slot0_only {
                // Full MuJoCo world reset: restores ALL sandbox props (freejoints, velocities,
                // contacts, solver warmstarts, controls, external wrenches, and simulation time).
                world.data.reset(world.model);
            }
            self.interaction.clear_interaction_forces(world.data);
            self.interaction.reset_impulse_budget();
        }
        clear_slot0_disturbance(&mut self.slot0, &mut self.slot0_disturb_ticks_rem);
        self.bound_generation = None;
        if !slot0_only {
            self.armed_reflex_skill_id = None;
            self.skill_eval.clear();
        }

        let a = self.slot0.root_qpos_adr;
        let xyz = [pose_qpos[a], pose_qpos[a + 1], pose_qpos[a + 2]];
        let quat = [
            pose_qpos[a + 3],
            pose_qpos[a + 4],
            pose_qpos[a + 5],
            pose_qpos[a + 6],
        ];
        let q_body: Vec<f64> = self
            .slot0
            .body_pos_ids
            .iter()
            .map(|&idx| pose_qpos[idx])
            .collect();

        {
            let world = active_world_mut(
                &mut self.fleet,
                &mut self.single_model,
                &mut self.single_data,
            );
            self.slot0.spawn_pose_in_place(
                world.model,
                world.data,
                SpawnPose {
                    q_body: &q_body,
                    xyz,
                    base_quat: quat,
                    yaw: 0.0,
                    hold_eq: true,
                    spawn_xy: (xyz[0], xyz[1]),
                    forward: true,
                },
            );
            self.slot0.body_off.fill(true);
            self.slot0.head_off.fill(true);
        }
        let mode_opt = (key != DEFAULT_POSE_KEY).then_some(key);
        if !slot0_only {
            self.target_state.clear_all();
            let phys = phys_ctx(&self.assembly, self.grid.substeps);
            self.fleet
                .sync_reset_pose(&self.slot0, mode_opt, &pose_qpos, phys);
        }

        self.apply_slot0_mode_actuation(mode_opt)?;
        self.interaction.world_epoch = self.interaction.world_epoch.saturating_add(1);
        self.slot0_reflex.reset_episode(Some(xyz[2]));
        self.state_revision = self.state_revision.saturating_add(1);
        Ok(self.snapshot())
    }

    fn control_ack(&self, applied_force_n: Option<[f64; 3]>) -> ControlAck {
        ControlAck {
            world_epoch: self.interaction.world_epoch,
            active_mode: self.active_mode.clone(),
            armed_reflex_skill_id: self.armed_reflex_skill_id.clone(),
            input_epoch: Some(self.target_state.input_epoch),
            sim_test_active: Some(self.target_state.sim_test_active),
            applied_force_n,
        }
    }

    /// Switches active skill actuation/contact mode, reflex generation arming, and fleet skill target.
    pub fn set_skill_mode(
        &mut self,
        skill_id: &str,
        slot0_only: bool,
        sim_test_active: Option<bool>,
        armed_reflex_skill_id: Option<&str>,
        expected_generation: Option<u64>,
    ) -> Result<ControlAck> {
        let trimmed = skill_id.trim();
        let mode_opt = (!trimmed.is_empty()).then_some(trimmed);
        self.apply_slot0_mode_actuation(mode_opt)?;

        let armed = armed_reflex_skill_id
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .map(str::to_owned);
        self.bound_generation = expected_generation;
        if sim_test_active == Some(false) && self.target_state.sim_test_active {
            clear_slot0_disturbance(&mut self.slot0, &mut self.slot0_disturb_ticks_rem);
            self.skill_eval.stop_all_episodes();
            self.slot0_reflex.clear_trigger();
            self.fleet.clear_companion_episode_tracking();
        }
        if !slot0_only {
            self.armed_reflex_skill_id = armed;
            self.target_state
                .set_skill(mode_opt.map(str::to_owned), sim_test_active);
            self.skill_eval
                .select_skill(self.armed_reflex_skill_id.as_deref().or(mode_opt));
        } else {
            if let Some(active) = sim_test_active {
                self.target_state.set_sim_test(active);
            }
            if let Some(a) = armed {
                self.armed_reflex_skill_id = Some(a);
                self.skill_eval
                    .select_skill(self.armed_reflex_skill_id.as_deref());
            }
        }
        Ok(self.control_ack(None))
    }

    /// Reverts a staged or active skill mode cleanly back to neutral (`active_skill: null`),
    /// aborting any in-flight sim-test tracking and clearing companion policy state when `!slot0_only`.
    pub fn clear_skill_mode(&mut self, slot0_only: bool) -> Result<ControlAck> {
        self.apply_slot0_mode_actuation(None)?;
        self.bound_generation = None;
        self.armed_reflex_skill_id = None;
        clear_slot0_disturbance(&mut self.slot0, &mut self.slot0_disturb_ticks_rem);
        self.slot0_reflex.clear_trigger();
        if slot0_only {
            self.skill_eval.abort_episode(0);
        } else {
            self.skill_eval.clear();
            self.target_state.clear_all();
            self.fleet.clear_skill_mode();
        }
        self.state_revision = self.state_revision.saturating_add(1);
        Ok(self.control_ack(None))
    }

    /// Attaches an N-robot shared world synchronously using a pre-constructed [`SharedPolicyCatalog`].
    pub fn attach_fleet_with_catalog(
        &mut self,
        robot_count: usize,
        catalog: Arc<SharedPolicyCatalog>,
    ) -> Result<EngineTickSnapshot> {
        let count = robot_count.clamp(2, MAX_MULTI_ROBOT_COUNT);
        if self.fleet.is_attached() {
            self.fleet.detach(
                &mut self.single_model,
                &mut self.single_data,
                &mut self.slot0,
                &self.topo.body_joint_names,
            )?;
            self.sync_interaction_protected_bodies();
        }
        let attach_ctx = fleet_attach_ctx!(self);
        let nv = self
            .fleet
            .attach_with_catalog(&self.runtime, count, catalog, attach_ctx)?;
        self.friction_by_dof.resize(nv, 0.0);
        self.sync_interaction_protected_bodies();
        self.state_revision = self.state_revision.saturating_add(1);
        Ok(self.snapshot())
    }

    /// Updates live integer-tick command channels propagated to multi-robot companions.
    pub fn set_skill_input(&mut self, channels: &BTreeMap<String, i64>) -> ControlAck {
        self.target_state.set_input(channels);
        self.control_ack(None)
    }

    /// Enables or disables shared N-robot multi-robot fleet mode.
    pub fn set_multi_robot(
        &mut self,
        enabled: bool,
        robot_count: Option<usize>,
    ) -> Result<EngineTickSnapshot> {
        if !enabled {
            self.skill_eval.abort_companion_episodes();
            self.fleet.detach(
                &mut self.single_model,
                &mut self.single_data,
                &mut self.slot0,
                &self.topo.body_joint_names,
            )?;
            self.friction_by_dof.resize(self.single_model.nv(), 0.0);
            self.sync_interaction_protected_bodies();
            self.state_revision = self.state_revision.saturating_add(1);
            return Ok(self.snapshot());
        }

        let target_count = robot_count
            .unwrap_or(self.config.multi_robot_count)
            .clamp(2, MAX_MULTI_ROBOT_COUNT);
        if (self.fleet.is_attached() || self.fleet.is_loading())
            && self.fleet.robot_count == target_count
        {
            return Ok(self.snapshot());
        }
        if self.fleet.is_attached() {
            self.fleet.detach(
                &mut self.single_model,
                &mut self.single_data,
                &mut self.slot0,
                &self.topo.body_joint_names,
            )?;
            self.sync_interaction_protected_bodies();
        }

        let skills_dir = match (&self.config.skills_dir, &self.config.simulation_bundle) {
            (Some(dir), _) => dir.clone(),
            (None, Some(_)) => PathBuf::from("."),
            (None, None) => bail!("skills_dir not configured for multi-robot simulation"),
        };
        let cat_gen = self
            .config
            .simulation_bundle
            .as_ref()
            .map_or(0, |b| b.catalog_generation);
        let cache_key = format!("{target_count}:{}:{cat_gen}", skills_dir.to_string_lossy());
        let compile_params = FleetCompileParams {
            runtime: self.runtime.clone(),
            assembly: self.assembly.clone(),
            robot_count: target_count,
            skills_dir,
            ort_library_path: self.config.ort_library_path.clone(),
            simulation_bundle: self.config.simulation_bundle.clone(),
            topo: self.topo.clone(),
            base_vin: self.actuator_params.supply_voltage_v,
            base_ccd_iterations: self.assembly.scene.simulation.ccd_iterations,
            base_multi_ccd: self.base_multi_ccd(),
            cache_key,
        };
        let attach_ctx = fleet_attach_ctx!(self);
        if let Some(shared_nv) = self.fleet.request_enable(compile_params, attach_ctx)? {
            self.friction_by_dof.resize(shared_nv, 0.0);
            self.sync_interaction_protected_bodies();
        }
        self.state_revision = self.state_revision.saturating_add(1);
        Ok(self.snapshot())
    }

    /// Applies a bounded world-frame disturbance pulse onto Slot 0's windward torso surface.
    pub fn apply_disturbance(&mut self, force_n: [f64; 3], duration_ms: u32) -> Result<ControlAck> {
        let (applied, ticks) =
            validate_disturbance_pulse(force_n, duration_ms, self.grid.period_s)?;
        let mut rng = self.fleet.slot0_rng.split();
        let world = active_world_ref(&self.fleet, &self.single_model, &self.single_data);
        self.slot0.sample_push_point(world.data, applied, &mut rng);
        let rz = world.data.qpos()[self.slot0.root_qpos_adr + 2];
        let bz = self.slot0_reflex.baseline_z.unwrap_or(rz);
        self.slot0.disturb_force = applied;
        self.slot0_disturb_ticks_rem = ticks;
        self.skill_eval.mark_pushed(0, Some(bz));
        Ok(self.control_ack(Some(applied)))
    }

    /// Updates declarative `sim_test_active` flag (keeps companions active during Slot 0 resets).
    pub fn set_sim_test_active(&mut self, active: bool) -> ControlAck {
        if !active {
            clear_slot0_disturbance(&mut self.slot0, &mut self.slot0_disturb_ticks_rem);
            self.skill_eval.stop_all_episodes();
            self.slot0_reflex.clear_trigger();
            self.fleet.clear_companion_episode_tracking();
        }
        self.target_state.set_sim_test(active);
        self.control_ack(None)
    }

    /// Explicitly stops any background fleet compile thread and releases shared-world resources.
    pub fn close(&mut self) {
        self.fleet.shutdown();
    }
}

impl Drop for WorldEngine {
    fn drop(&mut self) {
        self.close();
    }
}
