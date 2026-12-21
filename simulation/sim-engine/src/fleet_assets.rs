// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Open-arena placement, multi-robot asset compilation, shared-world assembly, and payload rendering.

use std::{
    collections::{BTreeMap, BTreeSet},
    f64::consts::TAU,
    path::PathBuf,
    sync::Arc,
};

use anyhow::{Context, Result};
use onboard_robot_control_sdk::SkillInput;
use onboard_sim_mujoco::{GeomType, MJ_NEQDATA, MjData, MjModel, MujocoRuntime, ObjType};
use onboard_sim_scenario::Rng64;

use crate::{
    actuator::ActuatorParameters,
    companion::{CompanionBrain, CompanionConfig, CompanionPhase},
    compiler::{ModelAssemblyInputs, compile_shared_multi_robot_model},
    compiler_spec::{ContactModeParams, apply_mode_contacts, find_model_backlash_joints},
    config::SimulationBundle,
    contracts::{
        DEFAULT_ARENA_FLOOR_HALF_M, EXACT_SPAWN_RING_FACTORS, LIVE_ROBOT_SEP_RADIUS_FACTOR,
        MIN_ROBOT_MASS_KG, MIN_ROBOT_RADIUS_M, PROP_CLEARANCE_M, PhysicsGrid,
        ROBOT_SEP_RADIUS_FACTOR, RobotTopology,
    },
    gimbal::HeadAxisParams,
    policy_catalog::{PolicyBindTopology, SharedPolicyCatalog},
    robot_slice::{RobotSlice, SliceActuationCtx, SliceBindSpec, SlotDriver, SpawnPose},
};

/// Derived physical arena metrics extracted purely from compiled `MjModel`.
#[derive(Clone, Debug)]
pub struct ArenaGeometry {
    pub robot_mass_kg: f64,
    pub robot_radius: f64,
    pub world_prop_body_ids: Vec<(usize, f64)>,
}

/// Active multi-robot companion operating mode.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum FleetMode {
    Idle,
    Mirror,
    Continuous(String),
    Reflex,
}

impl FleetMode {
    pub fn label(&self) -> String {
        match self {
            Self::Idle => "idle".to_owned(),
            Self::Mirror => "mirror".to_owned(),
            Self::Continuous(sid) => format!("continuous:{sid}"),
            Self::Reflex => "reflex".to_owned(),
        }
    }
}

/// Reusable compiled shared-world model and warmed ONNX policy catalog cached across toggles.
pub struct SharedFleetAssets {
    pub cache_key: String,
    pub robot_count: usize,
    pub template_model: MjModel,
    pub catalog: Arc<SharedPolicyCatalog>,
    pub arena: ArenaGeometry,
}

/// Owned inputs sent to the background compile thread when Slot 0 is energized.
pub struct FleetCompileParams {
    pub runtime: MujocoRuntime,
    pub assembly: ModelAssemblyInputs,
    pub robot_count: usize,
    pub skills_dir: PathBuf,
    pub ort_library_path: Option<PathBuf>,
    pub simulation_bundle: Option<SimulationBundle>,
    pub topo: RobotTopology,
    pub base_vin: f64,
    pub base_ccd_iterations: i32,
    pub base_multi_ccd: bool,
    pub cache_key: String,
}

/// Parameters required to attach a compiled [`SharedFleetAssets`] onto the active world.
pub struct FleetAttachContext<'a> {
    pub single_model: &'a MjModel,
    pub single_data: &'a MjData,
    pub slot0: &'a mut RobotSlice,
    pub active_mode: Option<&'a str>,
    pub topo: &'a RobotTopology,
    pub grid: PhysicsGrid,
    pub head_params: Option<&'a [HeadAxisParams]>,
    pub actuator_params: &'a ActuatorParameters,
    pub assembly: &'a ModelAssemblyInputs,
    pub phys: SliceActuationCtx<'a>,
}

/// Complete attached N-robot shared world owned inside [`crate::fleet::FleetLifecycle::Ready`].
pub struct AttachedFleet {
    pub robot_count: usize,
    pub model: MjModel,
    pub data: MjData,
    pub companions: Vec<RobotSlice>,
    pub mode: FleetMode,
    pub pre_tick_mode: Option<FleetMode>,
    pub robot_root_ids: Vec<usize>,
    pub all_robot_body_ids: Vec<Vec<usize>>,
    pub world_prop_body_ids: Vec<(usize, f64)>,
    pub catalog: Arc<SharedPolicyCatalog>,
    pub live_input_by_skill: BTreeMap<String, SkillInput>,
    pub applied_input_epoch: u64,
    pub applied_skill_id: Option<String>,
}

/// Default canonical pose triple passed across companion episode helpers.
#[derive(Clone, Copy)]
pub struct DefaultPoseRef<'a> {
    pub home: &'a [f64],
    pub xyz: [f64; 3],
    pub quat: [f64; 4],
}

/// Shared arena obstacle context for collision-free companion spawning.
#[derive(Clone, Copy)]
pub struct ArenaSpawnCtx<'a> {
    pub robot_root_ids: &'a [usize],
    pub world_prop_body_ids: &'a [(usize, f64)],
}

struct ScannedArenaGeoms {
    robot_radius: f64,
    floor_half: f64,
    prop_radii: BTreeMap<usize, f64>,
    prop_xy: Vec<(f64, f64, f64)>,
}

fn scan_arena_geoms(
    model: &MjModel,
    robot_body_ids: &[usize],
    root_id: usize,
) -> ScannedArenaGeoms {
    let rb_set: BTreeSet<usize> = robot_body_ids.iter().copied().collect();
    let body_pos = model.body_pos();
    let root_pos = if root_id < model.nbody() {
        [
            body_pos[root_id * 3],
            body_pos[root_id * 3 + 1],
            body_pos[root_id * 3 + 2],
        ]
    } else {
        [0.0; 3]
    };
    let mut robot_radius = 0.0f64;
    let mut floor_half = DEFAULT_ARENA_FLOOR_HALF_M;
    let mut prop_radii: BTreeMap<usize, f64> = BTreeMap::new();
    let mut prop_xy = Vec::new();
    let plane_ty = GeomType::Plane as i32;
    let (g_bid, g_rb, g_ty, g_sz, g_ct, g_ca) = (
        model.geom_bodyid(),
        model.geom_rbound(),
        model.geom_type(),
        model.geom_size(),
        model.geom_contype(),
        model.geom_conaffinity(),
    );
    for g in 0..model.ngeom() {
        let (b, rbound) = (g_bid[g] as usize, g_rb[g]);
        if b == 0 {
            if g_ty[g] == plane_ty {
                let (sx, sy) = (g_sz[g * 3], g_sz[g * 3 + 1]);
                if sx > 0.5 && sy > 0.5 {
                    floor_half = sx.min(sy);
                }
            }
            continue;
        }
        if rb_set.contains(&b) {
            let (dx, dy, dz) = (
                body_pos[b * 3] - root_pos[0],
                body_pos[b * 3 + 1] - root_pos[1],
                body_pos[b * 3 + 2] - root_pos[2],
            );
            robot_radius = robot_radius.max((dx * dx + dy * dy + dz * dz).sqrt() + rbound);
        } else {
            prop_xy.push((
                body_pos[b * 3],
                body_pos[b * 3 + 1],
                rbound.max(PROP_CLEARANCE_M),
            ));
            if g_ct[g] != 0 || g_ca[g] != 0 {
                let entry = prop_radii.entry(b).or_insert(0.12);
                *entry = (*entry).max(rbound);
            }
        }
    }
    ScannedArenaGeoms {
        robot_radius: robot_radius.max(MIN_ROBOT_RADIUS_M),
        floor_half,
        prop_radii,
        prop_xy,
    }
}

/// Extracts total robot mass, horizontal bounding radius, and dynamic/static prop radii from `MjModel`.
pub fn extract_arena_geometry(
    single_model: &MjModel,
    robot_body_ids: &[usize],
    robot_root_body_id: usize,
) -> ArenaGeometry {
    let root_id = if robot_root_body_id > 0 && robot_root_body_id < single_model.nbody() {
        robot_root_body_id
    } else {
        1.min(single_model.nbody().saturating_sub(1))
    };
    let body_mass = single_model.body_mass();
    let mass_sum: f64 = robot_body_ids
        .iter()
        .filter(|&&b| b < single_model.nbody())
        .map(|&b| body_mass[b])
        .filter(|m| m.is_finite() && *m > 0.0)
        .sum();
    let scan = scan_arena_geoms(single_model, robot_body_ids, root_id);
    ArenaGeometry {
        robot_mass_kg: mass_sum.max(MIN_ROBOT_MASS_KG),
        robot_radius: scan.robot_radius,
        world_prop_body_ids: scan.prop_radii.into_iter().collect(),
    }
}

/// Computes total robot mass in kg rounded to 4 decimals.
pub fn compute_robot_mass_kg(model: &MjModel, robot_body_ids: &BTreeSet<usize>) -> f64 {
    let body_mass = model.body_mass();
    let total: f64 = robot_body_ids
        .iter()
        .filter(|&&b| b < model.nbody())
        .map(|&b| body_mass[b])
        .filter(|m| m.is_finite() && *m > 0.0)
        .sum();
    (total * 10_000.0).round() / 10_000.0
}

/// Places `companion_count` robots across the open floor via Poisson-disk sampling.
pub fn sample_open_arena_positions(
    model: &MjModel,
    robot_body_ids: &[usize],
    companion_count: usize,
    rng: &mut Rng64,
    reserve_origin: bool,
    robot_root_body_id: Option<usize>,
) -> (Vec<(f64, f64)>, f64) {
    let root_id = robot_root_body_id
        .filter(|&id| id > 0 && id < model.nbody())
        .unwrap_or_else(|| robot_body_ids.iter().copied().min().unwrap_or(1));
    let scan = scan_arena_geoms(model, robot_body_ids, root_id);
    let robot_radius = scan.robot_radius;
    let min_sep = ROBOT_SEP_RADIUS_FACTOR * robot_radius;
    let total = companion_count + usize::from(reserve_origin);
    let spread_radius = (scan.floor_half - 1.5 * min_sep)
        .max(min_sep)
        .min((1.18 * min_sep * (total as f64).sqrt()).max(1.6));

    let mut placed: Vec<(f64, f64)> = Vec::with_capacity(companion_count);
    let mut occupied: Vec<(f64, f64)> = if reserve_origin {
        vec![(0.0, 0.0)]
    } else {
        Vec::new()
    };
    for _ in 0..(companion_count * 500) {
        if placed.len() >= companion_count {
            break;
        }
        let (r, ang) = (spread_radius * rng.unit().sqrt(), rng.range(0.0, TAU));
        let (x, y) = (r * ang.cos(), r * ang.sin());
        if occupied
            .iter()
            .any(|&(px, py)| (x - px).hypot(y - py) < min_sep)
            || scan.prop_xy.iter().any(|&(ox, oy, orad)| {
                (x - ox).hypot(y - oy) < robot_radius + orad + PROP_CLEARANCE_M
            })
        {
            continue;
        }
        placed.push((x, y));
        occupied.push((x, y));
    }
    let (mut angle, mut rad) = (0.35f64, min_sep * 1.05);
    while placed.len() < companion_count {
        let (x, y) = (rad * angle.cos(), rad * angle.sin());
        if occupied
            .iter()
            .all(|&(px, py)| (x - px).hypot(y - py) >= min_sep * 0.85)
        {
            placed.push((x, y));
            occupied.push((x, y));
        }
        angle += 0.9;
        rad += 0.06 * min_sep;
    }
    (placed, spread_radius)
}

/// Finds a collision-free `(x, y)` for a companion slice in the live shared world.
pub(crate) fn pick_clear_spawn_xy(
    comp: &mut RobotSlice,
    data: &MjData,
    arena: ArenaSpawnCtx<'_>,
) -> (f64, f64) {
    let SlotDriver::Companion(ref mut brain) = comp.driver else {
        return (0.0, 0.0);
    };
    let xpos = data.xpos();
    let other_robots: Vec<(f64, f64)> = arena
        .robot_root_ids
        .iter()
        .copied()
        .filter(|&r| r != comp.root_body_id)
        .map(|r| (xpos[r * 3], xpos[r * 3 + 1]))
        .collect();
    let live_props: Vec<(f64, f64, f64)> = arena
        .world_prop_body_ids
        .iter()
        .map(|&(b, rad)| (xpos[b * 3], xpos[b * 3 + 1], rad))
        .collect();
    let robot_radius = brain.robot_radius;
    let min_robot_sep = LIVE_ROBOT_SEP_RADIUS_FACTOR * robot_radius;

    let is_clear = |x: f64, y: f64| -> bool {
        !other_robots
            .iter()
            .any(|&(rx, ry)| (x - rx).hypot(y - ry) < min_robot_sep)
            && !live_props.iter().any(|&(px, py, prad)| {
                (x - px).hypot(y - py) < robot_radius + prad + PROP_CLEARANCE_M
            })
    };

    if is_clear(brain.origin_xy.0, brain.origin_xy.1) {
        return brain.origin_xy;
    }
    for _ in 0..250 {
        let r = brain.spread_radius * brain.rng.unit().sqrt();
        let ang = brain.rng.range(0.0, TAU);
        let cx = r * ang.cos();
        let cy = r * ang.sin();
        if is_clear(cx, cy) {
            return (cx, cy);
        }
    }
    for factor in EXACT_SPAWN_RING_FACTORS {
        let ring = factor * robot_radius;
        for k in 0..16 {
            let ang = (TAU * f64::from(k)) / 16.0;
            let cx = brain.origin_xy.0 + ring * ang.cos();
            let cy = brain.origin_xy.1 + ring * ang.sin();
            if is_clear(cx, cy) {
                return (cx, cy);
            }
        }
    }
    brain.origin_xy
}

/// Compiles ONE shared N-robot `MjModel`, loads shared `SkillPolicy`/`ReflexPolicy`, and extracts arena geometry.
pub fn compile_shared_fleet_assets(params: &FleetCompileParams) -> Result<SharedFleetAssets> {
    let shared_model =
        compile_shared_multi_robot_model(&params.runtime, &params.assembly, params.robot_count)?;
    let arena = extract_arena_geometry(
        &shared_model,
        &params.topo.robot_body_ids,
        params.topo.robot_root_body_id,
    );
    let bind_topo = PolicyBindTopology {
        body_joint_names: &params.topo.body_joint_names,
        body_limits_rad: &params.topo.body_limits_rad,
        head_joint_names: &params.topo.head_joint_names,
        head_limits_rad: &params.topo.gimbal_limits_rad,
        head_hal_slots: &params.topo.head_hal_slots,
        head_present_mask: params.topo.gimbal_present_mask,
        base_vin: params.base_vin,
        base_ccd_iterations: params.base_ccd_iterations,
        base_multi_ccd: params.base_multi_ccd,
    };
    let catalog = if let Some(ref ort_path) = params.ort_library_path {
        SharedPolicyCatalog::load(
            ort_path,
            &params.skills_dir,
            params.simulation_bundle.as_ref(),
            &bind_topo,
        )
        .context("load multi-robot SharedPolicyCatalog")?
    } else {
        SharedPolicyCatalog {
            reflex: None,
            continuous_skills: BTreeMap::new(),
            capabilities: Vec::new(),
        }
    };
    Ok(SharedFleetAssets {
        cache_key: params.cache_key.clone(),
        robot_count: params.robot_count,
        template_model: shared_model,
        catalog: Arc::new(catalog),
        arena,
    })
}

fn apply_slice_mode_contacts(
    model: &mut MjModel,
    phys: SliceActuationCtx<'_>,
    mode_id: Option<&str>,
    geom_prefix: &str,
) {
    apply_mode_contacts(
        model,
        &ContactModeParams {
            mode_actuation: phys.mode_actuation,
            base_support_geoms: phys.base_support_geoms,
            base_ccd_iterations: phys.base_ccd_iterations,
            base_multi_ccd: phys.base_multi_ccd,
            mode_id,
            ccd_override: None,
            multi_ccd_override: None,
            geom_prefix,
        },
    );
}

/// Builds and validates a complete [`AttachedFleet`] before mutating `FleetManager`.
pub fn build_attached_fleet(
    assets: &SharedFleetAssets,
    ctx: FleetAttachContext<'_>,
    seed: u64,
) -> Result<AttachedFleet> {
    let mut model = assets.template_model.try_clone()?;
    let mut data = MjData::new(&model)?;
    let (snq, snv, snu, sneq) = (
        ctx.single_model.nq(),
        ctx.single_model.nv(),
        ctx.single_model.nu(),
        ctx.single_model.neq(),
    );
    data.qpos_mut()[..snq].copy_from_slice(ctx.single_data.qpos());
    data.qvel_mut()[..snv].copy_from_slice(ctx.single_data.qvel());
    data.ctrl_mut()[..snu].copy_from_slice(ctx.single_data.ctrl());
    data.eq_active_mut()[..sneq].copy_from_slice(ctx.single_data.eq_active());
    model.eq_data_mut()[..sneq * MJ_NEQDATA]
        .copy_from_slice(&ctx.single_model.eq_data()[..sneq * MJ_NEQDATA]);

    let single_opt = ctx.single_model.option();
    let mut opt = model.option();
    opt.ccd_iterations = opt.ccd_iterations.max(single_opt.ccd_iterations);
    opt.disableflags = single_opt.disableflags;
    model.set_option(&opt);
    apply_slice_mode_contacts(&mut model, ctx.phys, ctx.active_mode, "");

    // Rebind Slot 0's actuator locally so a failure while binding companions leaves `ctx.slot0` untouched.
    let backlash_slot0 = find_model_backlash_joints(&model, &ctx.topo.body_joint_names, "");
    let rebound_slot0_actuator = ctx
        .slot0
        .actuator
        .rebind_preserving_state(&mut model, &backlash_slot0)?;

    let companion_count = assets.robot_count - 1;
    let mut root_rng = Rng64::new(seed);
    let mut arena_rng = root_rng.split();
    let _slot0_rng_placeholder = root_rng.split();
    let (origins, spread_radius) = sample_open_arena_positions(
        ctx.single_model,
        &ctx.topo.robot_body_ids,
        companion_count,
        &mut arena_rng,
        true,
        Some(ctx.slot0.root_body_id),
    );
    let (base_kp, base_kd) = (
        rebound_slot0_actuator.kp_base(),
        rebound_slot0_actuator.kd_base(),
    );
    let mut companions = Vec::with_capacity(companion_count);
    for (i, origin_xy) in origins.into_iter().enumerate() {
        let slot_idx = i + 1;
        let prefix = format!("r{slot_idx}_");
        let brain = CompanionBrain::new(CompanionConfig {
            catalog: Arc::clone(&assets.catalog),
            origin_xy,
            spread_radius,
            robot_radius: assets.arena.robot_radius,
            robot_mass_kg: ctx.topo.robot_mass_kg,
            period_s: ctx.grid.period_s,
            body_joint_count: ctx.topo.body_joint_names.len(),
            head_present_mask: ctx.topo.gimbal_present_mask,
            base_kp,
            base_kd,
            rng: root_rng.split(),
        })?;
        companions.push(RobotSlice::bind(
            SliceBindSpec {
                slot_idx,
                prefix: &prefix,
                topo: ctx.topo,
                head_params: ctx.head_params,
                actuator_params: ctx.actuator_params.clone(),
                base_delay_steps: ctx.assembly.scenario.actuation_delay_steps,
            },
            &mut model,
            SlotDriver::Companion(Box::new(brain)),
        )?);
    }

    let slot0_eq = ctx.slot0.own_eq_active(&data);
    let ref_q: Vec<f64> = data.qpos()[..snq].to_vec();
    let a = ctx.slot0.root_qpos_adr;
    let root_xyz = [ref_q[a], ref_q[a + 1], ref_q[a + 2]];
    let root_quat = [ref_q[a + 3], ref_q[a + 4], ref_q[a + 5], ref_q[a + 6]];
    let q_body: Vec<f64> = ctx
        .slot0
        .body_pos_ids
        .iter()
        .map(|&idx| ref_q[idx])
        .collect();
    for comp in &mut companions {
        let origin_xy = match &comp.driver {
            SlotDriver::Companion(b) => b.origin_xy,
            SlotDriver::ExternalHal => (0.0, 0.0),
        };
        apply_slice_mode_contacts(&mut model, ctx.phys, ctx.active_mode, &comp.prefix);
        comp.spawn_pose_in_place(
            &mut model,
            &mut data,
            SpawnPose {
                q_body: &q_body,
                xyz: root_xyz,
                base_quat: root_quat,
                yaw: 0.0,
                hold_eq: slot0_eq,
                spawn_xy: origin_xy,
                forward: false,
            },
        );
        comp.body_off.fill(true);
        comp.head_off.fill(true);
    }
    data.forward(&model);

    let slot0_root = model
        .name2id(ObjType::Body, &ctx.topo.base_body_name)
        .unwrap_or(ctx.slot0.root_body_id);
    // Entire fleet build succeeded: commit rebound Slot 0 actuator transactionally.
    ctx.slot0.actuator = rebound_slot0_actuator;
    Ok(AttachedFleet {
        robot_count: assets.robot_count,
        model,
        data,
        robot_root_ids: std::iter::once(slot0_root)
            .chain(companions.iter().map(|c| c.root_body_id))
            .collect(),
        all_robot_body_ids: std::iter::once(ctx.topo.robot_body_ids.clone())
            .chain(companions.iter().map(|c| c.body_ids.clone()))
            .collect(),
        companions,
        mode: FleetMode::Idle,
        pre_tick_mode: None,
        world_prop_body_ids: assets.arena.world_prop_body_ids.clone(),
        catalog: Arc::clone(&assets.catalog),
        live_input_by_skill: assets
            .catalog
            .continuous_skills
            .iter()
            .map(|(k, v)| (k.clone(), v.default_input.clone()))
            .collect(),
        applied_input_epoch: 0,
        applied_skill_id: None,
    })
}

/// Spawns a companion into a continuous locomotion skill with collision-free arena placement.
pub(crate) fn start_companion_continuous(
    comp: &mut RobotSlice,
    catalog: &SharedPolicyCatalog,
    skill_id: &str,
    live_input: &SkillInput,
    arena: ArenaSpawnCtx<'_>,
    world: (&mut MjModel, &mut MjData),
    phys: SliceActuationCtx<'_>,
) -> Result<()> {
    let Some(bundle) = catalog.continuous_skills.get(skill_id) else {
        return Ok(());
    };
    let (model, data) = world;
    let spawn_xy = pick_clear_spawn_xy(comp, data, arena);
    let yaw = match &mut comp.driver {
        SlotDriver::Companion(b) => {
            b.bind_continuous_policy(skill_id, live_input.clone())?;
            b.phase = CompanionPhase::Continuous;
            b.tick_in_phase = 0;
            b.yaw
        }
        SlotDriver::ExternalHal => 0.0,
    };
    comp.spawn_pose_in_place(
        model,
        data,
        SpawnPose {
            q_body: &bundle.entry_q,
            xyz: bundle.entry_xyz,
            base_quat: bundle.entry_quat,
            yaw,
            hold_eq: false,
            spawn_xy,
            forward: false,
        },
    );
    comp.apply_actuation_profile(model, phys, Some(skill_id), &bundle.actuation, true)?;
    comp.body_off.fill(false);
    comp.head_off.fill(true);
    comp.head_adopted = false;
    Ok(())
}

/// Spawns a companion into a declarative safety-reflex test episode (standing or walking).
pub(crate) fn start_companion_reflex_episode(
    comp: &mut RobotSlice,
    catalog: &SharedPolicyCatalog,
    arena: ArenaSpawnCtx<'_>,
    world: (&mut MjModel, &mut MjData),
    default_pose: DefaultPoseRef<'_>,
    phys: SliceActuationCtx<'_>,
) -> Result<()> {
    let Some(ref rx) = catalog.reflex else {
        return Ok(());
    };
    let (model, data) = world;
    let spawn_xy = pick_clear_spawn_xy(comp, data, arena);
    let (matched_skill_id, yaw, push_force) = match &mut comp.driver {
        SlotDriver::Companion(b) => {
            let sid = b.prepare_reflex_episode_plan(rx.simulation_test.as_ref());
            (sid, b.yaw, b.push_force)
        }
        SlotDriver::ExternalHal => (None, 0.0, [0.0; 3]),
    };
    let (q_body, xyz, quat, mode_id, profile, use_gains) = if let Some(ref sid) = matched_skill_id
        && let Some(bundle) = catalog.continuous_skills.get(sid)
    {
        (
            bundle.entry_q.as_slice(),
            bundle.entry_xyz,
            bundle.entry_quat,
            Some(sid.as_str()),
            &bundle.actuation,
            true,
        )
    } else {
        (
            default_pose.home,
            default_pose.xyz,
            default_pose.quat,
            Some(rx.skill_id.as_str()),
            &rx.actuation,
            false,
        )
    };
    comp.spawn_pose_in_place(
        model,
        data,
        SpawnPose {
            q_body,
            xyz,
            base_quat: quat,
            yaw,
            hold_eq: false,
            spawn_xy,
            forward: false,
        },
    );
    comp.apply_actuation_profile(model, phys, mode_id, profile, use_gains)?;
    comp.body_off.fill(false);
    comp.head_off.fill(true);
    comp.head_adopted = false;
    if push_force != [0.0; 3] {
        if let SlotDriver::Companion(ref mut b) = comp.driver {
            let mut rng = b.rng.split();
            comp.sample_push_point(data, push_force, &mut rng);
        }
        comp.disturb_force = push_force;
    }
    Ok(())
}

/// Resets every companion slice in an [`AttachedFleet`] to a canonical `pose_qpos`.
pub(crate) fn reset_companions_to_pose(
    attached: &mut AttachedFleet,
    slot0: &RobotSlice,
    mode_id: Option<&str>,
    pose_qpos: &[f64],
    phys: SliceActuationCtx<'_>,
) {
    let a = slot0.root_qpos_adr;
    let xyz = [pose_qpos[a], pose_qpos[a + 1], pose_qpos[a + 2]];
    let quat = [
        pose_qpos[a + 3],
        pose_qpos[a + 4],
        pose_qpos[a + 5],
        pose_qpos[a + 6],
    ];
    let q_body: Vec<f64> = slot0
        .body_pos_ids
        .iter()
        .map(|&idx| pose_qpos[idx])
        .collect();
    let arena = ArenaSpawnCtx {
        robot_root_ids: &attached.robot_root_ids,
        world_prop_body_ids: &attached.world_prop_body_ids,
    };
    for comp in attached.companions.iter_mut() {
        let spawn_xy = pick_clear_spawn_xy(comp, &attached.data, arena);
        apply_slice_mode_contacts(&mut attached.model, phys, mode_id, &comp.prefix);
        comp.spawn_pose_in_place(
            &mut attached.model,
            &mut attached.data,
            SpawnPose {
                q_body: &q_body,
                xyz,
                base_quat: quat,
                yaw: 0.0,
                hold_eq: true,
                spawn_xy,
                forward: false,
            },
        );
        comp.body_off.fill(true);
        comp.head_off.fill(true);
        if let SlotDriver::Companion(ref mut b) = comp.driver {
            b.clear_policy();
            b.phase = CompanionPhase::Idle;
        }
    }
    attached.data.forward(&attached.model);
}
