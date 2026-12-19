// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Startup verification, cold-compilation fallback, and topology binding for [`crate::world_engine::WorldEngine`].
//!
//! Loads `Scene` and optional `WorldBundle` ONCE and consumes `VerifiedWorldArtifact.model`,
//! `robot_body_ids`, and `scene_doc` directly without re-loading `model.mjb` from disk.

use std::collections::{BTreeMap, BTreeSet};

use anyhow::{Context, Result, bail, ensure};
use onboard_hardware_sdk::{
    clock::monotonic_ns,
    hal_rt::{MAX_BODY_JOINTS, MAX_GIMBAL_AXES},
};
use onboard_sim_mujoco::{MjData, MjModel, MujocoRuntime, ObjType, PoseSnapshot};
use serde_json::Value;

use crate::{
    actuator::{
        ActuatorParameters, accumulate_friction_by_dof, configure_actuator,
        load_actuator_parameters,
    },
    compiler::{
        EnsureWorldArtifactRequest, ModelAssemblyInputs, assemble_world_model,
        ensure_world_artifact,
    },
    config::{EngineTickSnapshot, Slot0StepCommand, WorldEngineConfig},
    contracts::{
        FleetTargetState, PhysicsGrid, RobotTopology, gimbal_plant_to_hal_slots,
        gimbal_present_mask_for_roles, infer_head_axis_roles, quantize_gain_register,
        quat_rotate_inverse, resolve_mjmodel_joint_limit_rad,
    },
    disturbance::{InteractionEngine, MAX_DIRECT_FORCE_N},
    fleet::{FleetLifecycle, FleetManager, compute_robot_mass_kg},
    gimbal::HeadAxisParams,
    policy_catalog::discover_skill_test_metadata,
    robot_slice::{RobotSlice, SliceActuationCtx, SliceBindSpec, SlotDriver},
    scene_assets::{load_initial_pose, read_scene},
    skill_eval::{SkillSuccessTracker, extract_criteria_by_skill},
    slot0_eval::{ReflexSettleContract, extract_reflex_settle_contracts},
    world_bundle::load_world_bundle,
    world_scene::{compute_effective_world_sha256, compute_mjb_sha256},
};

pub(crate) const DEFAULT_POSE_KEY: &str = "__default__";
const ZERO_HEX64: &str = "0000000000000000000000000000000000000000000000000000000000000000";
const MAX_DIAGNOSTIC_CONTACTS: usize = 64;

pub(crate) struct ActiveWorldRef<'a> {
    pub model: &'a MjModel,
    pub data: &'a MjData,
    pub companions: &'a [RobotSlice],
}

pub(crate) struct ActiveWorldMut<'a> {
    pub model: &'a mut MjModel,
    pub data: &'a mut MjData,
    pub companions: &'a mut [RobotSlice],
}

pub(crate) fn active_world_ref<'a>(
    fleet: &'a FleetManager,
    single_model: &'a MjModel,
    single_data: &'a MjData,
) -> ActiveWorldRef<'a> {
    match &fleet.lifecycle {
        FleetLifecycle::Ready(a) => ActiveWorldRef {
            model: &a.model,
            data: &a.data,
            companions: a.companions.as_slice(),
        },
        _ => ActiveWorldRef {
            model: single_model,
            data: single_data,
            companions: &[],
        },
    }
}

pub(crate) fn active_world_mut<'a>(
    fleet: &'a mut FleetManager,
    single_model: &'a mut MjModel,
    single_data: &'a mut MjData,
) -> ActiveWorldMut<'a> {
    match &mut fleet.lifecycle {
        FleetLifecycle::Ready(a) => ActiveWorldMut {
            model: &mut a.model,
            data: &mut a.data,
            companions: a.companions.as_mut_slice(),
        },
        _ => ActiveWorldMut {
            model: single_model,
            data: single_data,
            companions: &mut [],
        },
    }
}

pub(crate) fn phys_ctx(assembly: &ModelAssemblyInputs, substeps: usize) -> SliceActuationCtx<'_> {
    SliceActuationCtx {
        mode_actuation: &assembly.scenario.mode_actuation,
        base_support_geoms: &assembly.scenario.support_geoms,
        base_ccd_iterations: assembly.scene.simulation.ccd_iterations,
        base_multi_ccd: assembly.scene.simulation.multi_ccd.unwrap_or(false),
        substeps,
    }
}

/// Static artifact identity digests resolved at startup.
pub(crate) struct WorldArtifactIdentity {
    pub world_mode: String,
    pub effective_world_sha256: String,
    pub mjb_sha256: String,
    pub layout_sha256: String,
    pub scene_doc: Option<Value>,
}

/// Verified startup components handed directly into `WorldEngine`.
pub(crate) struct WorldEngineInit {
    pub runtime: MujocoRuntime,
    pub config: WorldEngineConfig,
    pub assembly: ModelAssemblyInputs,
    pub actuator_params: ActuatorParameters,
    pub topo: RobotTopology,
    pub grid: PhysicsGrid,
    pub head_params: Option<Vec<HeadAxisParams>>,
    pub identity: WorldArtifactIdentity,
    pub simulation_tests: Value,
    pub continuous_capabilities: Value,
    pub single_model: MjModel,
    pub single_data: MjData,
    pub slot0: RobotSlice,
    pub interaction: InteractionEngine,
    pub skill_eval: SkillSuccessTracker,
    pub reflex_settle_contracts: BTreeMap<String, ReflexSettleContract>,
    pub fleet: FleetManager,
    pub friction_by_dof: Vec<f64>,
    pub reset_poses: BTreeMap<String, Vec<f64>>,
    pub canonical_pose_names: Vec<String>,
}

pub(crate) fn initialize_world_engine(
    runtime: MujocoRuntime,
    mut config: WorldEngineConfig,
) -> Result<WorldEngineInit> {
    config.validate()?;
    let scene = read_scene(&config.scene_path, &config.scene_sha256)?;
    let initial_pose =
        load_initial_pose(&config.pose_path, &config.pose_sha256, &scene.joint_order)?;
    config.scenario.validate(scene.simulation.decimation)?;

    let world_bundle = match config.world_overlay.as_ref() {
        Some(ov) => Some(load_world_bundle(
            &ov.bundle_dir,
            ov.manifest_sha256.as_deref(),
        )?),
        None => None,
    };

    let assembly = ModelAssemblyInputs {
        scene: scene.clone(),
        scenario: config.scenario.clone(),
        home: initial_pose.home.clone(),
        xyz: initial_pose.xyz,
        quat: initial_pose.quat,
        head_config: config.head.clone(),
        world_bundle: world_bundle.clone(),
        camera_mount: config.camera_mount.clone(),
    };

    let canonical_binding = config
        .canonical_policy_binding_sha256
        .as_deref()
        .unwrap_or(ZERO_HEX64);

    let (mut single_model, identity, robot_body_ids, explicit_root_body_id) =
        if let Some(ref artifact_dir) = config.world_artifact_dir {
            let reset_list: Vec<(String, std::path::PathBuf, String)> = config
                .canonical_poses
                .iter()
                .map(|(k, r)| (k.clone(), r.path.clone(), r.sha256.clone()))
                .collect();
            let (verified, _cfg_sha) = ensure_world_artifact(
                &runtime,
                &EnsureWorldArtifactRequest {
                    artifact_dir,
                    world_mode: &config.world_mode,
                    scene: &scene,
                    scene_sha256: &config.scene_sha256,
                    period_ns: config.period_ns,
                    scenario: &config.scenario,
                    initial_pose: &initial_pose,
                    initial_pose_sha256: &config.pose_sha256,
                    reset_poses: &reset_list,
                    head_config: config.head.as_ref(),
                    world_overlay: config.world_overlay.as_ref(),
                    world_bundle: world_bundle.as_ref(),
                    camera_mount: config.camera_mount.as_ref(),
                    canonical_policy_binding_sha256: canonical_binding,
                    expected_config_sha256: config.config_sha256.as_deref(),
                },
            )?;
            let r_bids: Vec<usize> = verified.robot_body_ids.into_iter().collect();
            (
                verified.model,
                WorldArtifactIdentity {
                    world_mode: config.world_mode.clone(),
                    effective_world_sha256: verified.effective_world_sha256,
                    mjb_sha256: verified.mjb_sha256,
                    layout_sha256: verified.layout_sha256,
                    scene_doc: Some(verified.scene_doc),
                },
                r_bids,
                verified.robot_root_body_id,
            )
        } else {
            let compiled = assemble_world_model(&runtime, &assembly)?;
            let mjb_bytes = compiled.model.save_mjb_bytes()?;
            let mjb_sha = compute_mjb_sha256(&mjb_bytes);
            let eff_sha = compute_effective_world_sha256(
                &config.world_mode,
                &config.scene_sha256,
                &compiled.world_bundle_sha256,
                &compiled.camera_mount_sha256,
                &compiled.layout_sha256,
                &mjb_sha,
            )?;
            let root_id = compiled.model.jnt_bodyid()[compiled.base_joint_id] as usize;
            (
                compiled.model,
                WorldArtifactIdentity {
                    world_mode: config.world_mode.clone(),
                    effective_world_sha256: eff_sha,
                    mjb_sha256: mjb_sha,
                    layout_sha256: compiled.layout_sha256,
                    scene_doc: None,
                },
                compiled.robot_body_ids.into_iter().collect::<Vec<_>>(),
                Some(root_id),
            )
        };

    let substeps = scene.simulation.decimation;
    let physics_dt = scene.simulation.physics_dt;
    let model_dt = single_model.option().timestep;
    ensure!(
        (model_dt - physics_dt).abs() <= 1e-12,
        "Compiled model timestep ({model_dt}) != scene physics_dt ({physics_dt})"
    );
    let expected_period_ns = ((substeps as f64) * physics_dt * 1e9).round() as u64;
    ensure!(
        expected_period_ns.abs_diff(config.period_ns) <= 1_000,
        "Configured period_ns ({}) does not match decimation * physics_dt ({expected_period_ns})",
        config.period_ns
    );
    let grid = PhysicsGrid {
        substeps,
        physics_dt,
        period_ns: config.period_ns,
        period_s: (config.period_ns as f64) * 1e-9,
    };

    let body_joint_names = scene.joint_order.clone();
    let head_joint_names = if config.head.is_some() {
        scene.simulation.gimbal_joints.clone()
    } else {
        Vec::new()
    };
    let head_axis_roles = if !head_joint_names.is_empty() {
        infer_head_axis_roles(
            &head_joint_names,
            scene.simulation.gimbal_axis_roles.as_ref(),
            true,
        )?
    } else {
        Vec::new()
    };
    let head_hal_slots = gimbal_plant_to_hal_slots(&head_axis_roles)?;
    let gimbal_present_mask = gimbal_present_mask_for_roles(&head_axis_roles)?;

    let body_limits_rad: Vec<(f64, f64)> = body_joint_names
        .iter()
        .map(|n| resolve_mjmodel_joint_limit_rad(&single_model, n, None, true))
        .collect::<Result<_>>()?;
    let (head_params, gimbal_limits_rad, gimbal_home_rad) =
        if let (Some(hc), false) = (config.head.as_ref(), head_axis_roles.is_empty()) {
            let mut params = Vec::with_capacity(head_axis_roles.len());
            let mut limits = Vec::with_capacity(head_axis_roles.len());
            let mut homes = Vec::with_capacity(head_axis_roles.len());
            for (idx, role) in head_axis_roles.iter().enumerate() {
                let axis_cfg = hc
                    .axes
                    .get(role)
                    .with_context(|| format!("Head config missing axis {role:?}"))?;
                let lim = resolve_mjmodel_joint_limit_rad(
                    &single_model,
                    &head_joint_names[idx],
                    Some(axis_cfg.range_rad),
                    false,
                )?;
                params.push(HeadAxisParams {
                    home_rad: axis_cfg.home_rad,
                    kp: axis_cfg.kp_nm_per_rad,
                    kd: axis_cfg.kd_nm_s_per_rad,
                    max_torque: axis_cfg.max_torque_nm,
                    max_speed: axis_cfg.max_speed_rad_s,
                });
                limits.push(lim);
                homes.push(axis_cfg.home_rad);
            }
            (Some(params), limits, homes)
        } else {
            (None, Vec::new(), Vec::new())
        };

    let base_params = load_actuator_parameters(&scene.actuator_parameters)?;
    let actuator_params = configure_actuator(&base_params, &config.scenario.actuator)?;

    let root_body_id = explicit_root_body_id
        .or_else(|| robot_body_ids.first().copied())
        .unwrap_or(1);
    let base_body_name = single_model
        .id2name(ObjType::Body, root_body_id)
        .context("Robot root body missing name in MjModel")?
        .to_owned();
    let robot_body_set: BTreeSet<usize> = robot_body_ids.iter().copied().collect();
    let robot_mass_kg = compute_robot_mass_kg(&single_model, &robot_body_set);

    let topo = RobotTopology {
        base_body_name,
        robot_root_body_id: root_body_id,
        robot_body_ids: robot_body_ids.clone(),
        body_joint_names,
        head_joint_names,
        head_axis_roles,
        head_hal_slots,
        gimbal_present_mask,
        body_limits_rad,
        gimbal_limits_rad,
        gimbal_home_rad,
        robot_mass_kg,
        single_nbody: single_model.nbody(),
        single_nq: single_model.nq(),
        single_nmocap: single_model.nmocap(),
    };

    let mut slot0 = RobotSlice::bind(
        SliceBindSpec {
            slot_idx: 0,
            prefix: "",
            topo: &topo,
            head_params: head_params.as_deref(),
            actuator_params: actuator_params.clone(),
            base_delay_steps: config.scenario.actuation_delay_steps,
        },
        &mut single_model,
        SlotDriver::ExternalHal,
    )?;

    let mut single_data = MjData::new(&single_model)?;
    slot0.spawn_pose_in_place(
        &mut single_model,
        &mut single_data,
        crate::robot_slice::SpawnPose {
            q_body: &initial_pose.home,
            xyz: initial_pose.xyz,
            base_quat: initial_pose.quat,
            yaw: 0.0,
            hold_eq: true,
            spawn_xy: (initial_pose.xyz[0], initial_pose.xyz[1]),
            forward: true,
        },
    );
    slot0.body_off.fill(true);
    slot0.head_off.fill(true);

    let mut reset_poses = BTreeMap::new();
    let default_qpos = single_data.qpos().to_vec();
    reset_poses.insert(DEFAULT_POSE_KEY.to_owned(), default_qpos.clone());

    let mut canonical_pose_names = Vec::new();
    for (skill_id, pose_ref) in &config.canonical_poses {
        let p = load_initial_pose(&pose_ref.path, &pose_ref.sha256, &scene.joint_order)
            .with_context(|| format!("load canonical pose for {skill_id:?}"))?;
        let mut q = default_qpos.clone();
        q[slot0.root_qpos_adr..slot0.root_qpos_adr + 3].copy_from_slice(&p.xyz);
        q[slot0.root_qpos_adr + 3..slot0.root_qpos_adr + 7].copy_from_slice(&p.quat);
        for (&adr, &val) in slot0.body_pos_ids.iter().zip(&p.home) {
            q[adr] = val;
        }
        for (&adr, &val) in slot0.head_pos_ids.iter().zip(&topo.gimbal_home_rad) {
            q[adr] = val;
        }
        for &adr in &slot0.backlash_pos_ids {
            q[adr] = 0.0;
        }
        reset_poses.insert(skill_id.clone(), q);
        canonical_pose_names.push(skill_id.clone());
    }

    let mut protected = robot_body_set;
    protected.insert(0);
    let interaction = InteractionEngine::new(config.interaction_enabled, protected);

    let (simulation_tests, continuous_capabilities) = discover_skill_test_metadata(
        config.simulation_bundle.as_ref(),
        config.skills_dir.as_deref(),
    );
    let criteria = extract_criteria_by_skill(config.simulation_bundle.as_ref().map(|b| &b.skills));
    let reflex_settle_contracts = extract_reflex_settle_contracts(
        config.simulation_bundle.as_ref().map(|b| &b.skills),
        &topo.body_joint_names,
        &topo.head_joint_names,
    );
    let skill_eval = SkillSuccessTracker::new(criteria);

    let seed = monotonic_ns() ^ 0x9e37_79b9_7f4a_7c15;
    let fleet = FleetManager::new(robot_body_ids, config.multi_robot_count, seed);
    let friction_by_dof = vec![0.0; single_model.nv()];

    Ok(WorldEngineInit {
        runtime,
        config,
        assembly,
        actuator_params,
        topo,
        grid,
        head_params,
        identity,
        simulation_tests,
        continuous_capabilities,
        single_model,
        single_data,
        slot0,
        interaction,
        skill_eval,
        reflex_settle_contracts,
        fleet,
        friction_by_dof,
        reset_poses,
        canonical_pose_names,
    })
}

pub(crate) fn clear_slot0_disturbance(slot0: &mut RobotSlice, ticks_rem: &mut u64) {
    *ticks_rem = 0;
    slot0.disturb_force = [0.0; 3];
    slot0.disturb_active_this_tick = false;
    slot0.last_tick_disturb_force = None;
}

pub(crate) struct SubstepEvalArgs<'a> {
    pub skill_eval: &'a mut SkillSuccessTracker,
    pub body_limits: &'a [(f64, f64)],
    pub head_limits: &'a [(f64, f64)],
}

fn sample_slots_substep(
    model: &MjModel,
    data: &MjData,
    slot0: &RobotSlice,
    companions: &[RobotSlice],
    eval: &mut SubstepEvalArgs<'_>,
) {
    if !eval.skill_eval.has_active_episodes() {
        return;
    }
    let mut views = Vec::with_capacity(1 + companions.len());
    views.push(slot0.eval_view());
    for comp in companions {
        views.push(comp.eval_view());
    }
    eval.skill_eval
        .sample_substep(model, data, &views, eval.body_limits, eval.head_limits);
}

pub(crate) fn run_physics_substeps(
    world: ActiveWorldMut<'_>,
    slot0: &mut RobotSlice,
    interaction: &mut InteractionEngine,
    friction_by_dof: &mut Vec<f64>,
    substeps: usize,
    eval: &mut SubstepEvalArgs<'_>,
) -> Result<()> {
    let ActiveWorldMut {
        model,
        data,
        companions,
    } = world;
    if friction_by_dof.len() != model.nv() {
        friction_by_dof.resize(model.nv(), 0.0);
    }
    for _ in 0..substeps {
        accumulate_friction_by_dof(data, friction_by_dof);
        interaction.apply_substep_forces(model, data);
        slot0.apply_substep_control(model, data, friction_by_dof)?;
        for comp in companions.iter_mut() {
            comp.apply_substep_control(model, data, friction_by_dof)?;
        }
        data.step(model);
        sample_slots_substep(model, data, slot0, companions, eval);
    }
    data.xfrc_applied_mut().fill(0.0);
    data.forward(model);
    sample_slots_substep(model, data, slot0, companions, eval);
    Ok(())
}

pub(crate) fn apply_slot0_command(
    slot0: &mut RobotSlice,
    interaction: &mut InteractionEngine,
    model: &mut MjModel,
    data: &mut MjData,
    topo: &RobotTopology,
    cmd: &Slot0StepCommand,
) -> Result<()> {
    let n_body = topo.body_joint_names.len().min(MAX_BODY_JOINTS);
    let mut kp_regs = [0i64; MAX_BODY_JOINTS];
    let mut kd_regs = [0i64; MAX_BODY_JOINTS];
    let (kp_base, kd_base) = (slot0.actuator.kp_base(), slot0.actuator.kd_base());
    for i in 0..n_body {
        slot0.body_off[i] = ((cmd.torque_on_mask >> i) & 1) == 0;
        let tgt = f64::from(cmd.target_rad[i]);
        if tgt.is_finite() {
            slot0.body_target[i] = tgt;
        }
        kp_regs[i] = i64::from(quantize_gain_register(kp_base, f64::from(cmd.kp_scale[i])));
        kd_regs[i] = i64::from(quantize_gain_register(kd_base, f64::from(cmd.kd_scale[i])));
    }
    slot0
        .actuator
        .set_gains(&kp_regs[..n_body], &kd_regs[..n_body])?;
    if !slot0.is_body_all_off() {
        slot0.set_own_eq(model, data, false, None);
    }
    slot0.head_off.fill(cmd.gimbal_stopped);
    slot0.head_adopted = !cmd.gimbal_stopped;
    for (p_idx, &hal_slot) in topo.head_hal_slots.iter().enumerate() {
        if hal_slot < MAX_GIMBAL_AXES && p_idx < slot0.head_target.len() {
            let t = f64::from(cmd.gimbal_target_rad[hal_slot]);
            if t.is_finite() {
                slot0.head_target[p_idx] = t;
            }
        }
    }
    let has_wrench = cmd.perturb_force_n.iter().any(|v| v.abs() > 1e-6)
        || cmd.perturb_torque_nm.iter().any(|v| v.abs() > 1e-6);
    if let Some(bid) = cmd.perturb_body_id
        && has_wrench
    {
        let _ = interaction.set_direct_wrench(
            model,
            bid as usize,
            cmd.perturb_force_n,
            cmd.perturb_torque_nm,
            cmd.perturb_duration_ms.unwrap_or(200),
        );
    } else {
        interaction.clear_interaction_forces(data);
    }
    Ok(())
}

pub(crate) fn validate_disturbance_pulse(
    force_n: [f64; 3],
    duration_ms: u32,
    period_s: f64,
) -> Result<([f64; 3], u64)> {
    ensure!(
        force_n.iter().all(|v| v.is_finite()),
        "Disturbance force must be finite"
    );
    ensure!(
        (1..=5_000).contains(&duration_ms),
        "Disturbance duration_ms must be in 1..=5000"
    );
    let mag = (force_n[0] * force_n[0] + force_n[1] * force_n[1] + force_n[2] * force_n[2]).sqrt();
    if mag <= 1e-9 {
        bail!("Disturbance force magnitude must be non-zero");
    }
    let applied = if mag > MAX_DIRECT_FORCE_N {
        let s = MAX_DIRECT_FORCE_N / mag;
        [force_n[0] * s, force_n[1] * s, force_n[2] * s]
    } else {
        force_n
    };
    let ticks = ((f64::from(duration_ms) * 1e-3) / period_s)
        .round()
        .max(1.0) as u64;
    Ok((applied, ticks))
}

pub(crate) struct SnapshotInputs<'a> {
    pub world: ActiveWorldRef<'a>,
    pub single_data: &'a MjData,
    pub slot0: &'a RobotSlice,
    pub topo: &'a RobotTopology,
    pub fleet: &'a FleetManager,
    pub target_state: &'a FleetTargetState,
    pub skill_eval: &'a SkillSuccessTracker,
    pub world_epoch: u64,
    pub step: u64,
    pub state_revision: u64,
}

pub(crate) fn build_tick_snapshot(inp: SnapshotInputs<'_>) -> EngineTickSnapshot {
    let data = inp.world.data;
    let mut body_q = [0.0f32; MAX_BODY_JOINTS];
    let mut body_qd = [0.0f32; MAX_BODY_JOINTS];
    let n_body = inp.topo.body_joint_names.len().min(MAX_BODY_JOINTS);
    inp.slot0.actuator.read_encoder_feedback_f32(
        data,
        &mut body_q[..n_body],
        &mut body_qd[..n_body],
    );
    let (mut body_valid_mask, mut body_torque_mask) = (0u32, 0u32);
    for i in 0..n_body {
        body_valid_mask |= 1u32 << i;
        if !inp.slot0.body_off[i] {
            body_torque_mask |= 1u32 << i;
        }
    }
    let (qpos, qvel) = (data.qpos(), data.qvel());
    let mut gimbal_q = [0.0f32; MAX_GIMBAL_AXES];
    for (idx, &hal_slot) in inp.topo.head_hal_slots.iter().enumerate() {
        if hal_slot < MAX_GIMBAL_AXES && idx < inp.slot0.head_pos_ids.len() {
            gimbal_q[hal_slot] = qpos[inp.slot0.head_pos_ids[idx]] as f32;
        }
    }
    let a = inp.slot0.root_qpos_adr;
    let d = inp.slot0.root_dof_adr;
    let rq = [qpos[a + 3], qpos[a + 4], qpos[a + 5], qpos[a + 6]];
    let av = [qvel[d + 3] as f32, qvel[d + 4] as f32, qvel[d + 5] as f32];
    let pg = quat_rotate_inverse(rq, [0.0, 0.0, -1.0]);

    let (xpos, xquat) = (data.xpos(), data.xquat());
    let mut body_poses = Vec::with_capacity(inp.topo.single_nbody.saturating_sub(1) * 7);
    for b in 1..inp.topo.single_nbody {
        let (p, q) = (b * 3, b * 4);
        body_poses.extend_from_slice(&[
            xpos[p],
            xpos[p + 1],
            xpos[p + 2],
            xquat[q],
            xquat[q + 1],
            xquat[q + 2],
            xquat[q + 3],
        ]);
    }
    let ncon = data.ncon().min(MAX_DIAGNOSTIC_CONTACTS);
    let mut diagnostic_contacts = Vec::with_capacity(ncon);
    for idx in 0..ncon {
        if let Some(c) = data.contact(idx) {
            let fn_raw = data
                .contact_force(inp.world.model, idx)
                .map_or(0.0, |f| f[0]);
            let fn_clamped = if fn_raw.is_finite() {
                fn_raw.max(0.0)
            } else {
                0.0
            };
            diagnostic_contacts.push([
                c.pos[0], c.pos[1], c.pos[2], c.frame[0], c.frame[1], c.frame[2], fn_clamped,
            ]);
        }
    }
    let mut active_pushes = Vec::new();
    if let Some(p) = inp.slot0.active_push(data) {
        active_pushes.push(p.to_json());
    }
    for comp in inp.world.companions {
        if let Some(p) = comp.active_push(data) {
            active_pushes.push(p.to_json());
        }
    }
    let fleet_payload = inp
        .fleet
        .render_payload_if_active(inp.single_data, inp.target_state);
    let skill_eval = inp.skill_eval.snapshot();
    let pose_qpos = qpos[..inp.topo.single_nq].to_vec();
    let pose_mocap_pos = data.mocap_pos()[..inp.topo.single_nmocap * 3].to_vec();
    let pose_mocap_quat = data.mocap_quat()[..inp.topo.single_nmocap * 4].to_vec();
    let sampled_ns = monotonic_ns().max(1);
    EngineTickSnapshot {
        step: inp.step,
        sampled_ns,
        imu_sample_start_ns: Some(sampled_ns),
        world_epoch: inp.world_epoch,
        state_revision: inp.state_revision,
        time_s: data.time(),
        body_q,
        body_qd,
        body_valid_mask,
        gimbal_q,
        gimbal_valid_mask: inp.topo.gimbal_present_mask,
        angular_velocity_rad_s: av,
        projected_gravity: [pg[0] as f32, pg[1] as f32, pg[2] as f32],
        orientation_xyzw: [rq[1] as f32, rq[2] as f32, rq[3] as f32, rq[0] as f32],
        body_poses,
        diagnostic_contacts,
        supply_voltage_mv: (inp.slot0.actuator.supply_voltage_v() * 1000.0)
            .round()
            .clamp(0.0, 65535.0) as u16,
        body_torque_mask,
        gimbal_stopped: inp.slot0.is_head_all_off(),
        fleet_status: inp.fleet.status(),
        fleet_payload,
        active_pushes,
        skill_eval,
        pose_snapshot: PoseSnapshot {
            sampled_at_ns: sampled_ns,
            qpos: pose_qpos,
            mocap_pos: pose_mocap_pos,
            mocap_quat: pose_mocap_quat,
        },
    }
}
