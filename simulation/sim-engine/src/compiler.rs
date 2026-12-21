// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! World compilation, shared N-robot model assembly, collision validation, and artifact verification.

use std::{
    collections::BTreeSet,
    fs,
    path::{Path, PathBuf},
};

use anyhow::{Context, Result, ensure};
use onboard_sim_mujoco::{JointType, MjData, MjModel, MujocoRuntime, ObjType, WarningType};
use serde_json::{Value, json};

pub use crate::compiler_spec::*;
use crate::{
    config::{CameraMountConfig, ScenarioConfig, WorldOverlayConfig},
    contracts::{
        MAX_TOTAL_BODIES, MAX_TOTAL_NQ, MAX_WORLD_NMOCAP, STAND_WELD_NAME, WORLD_ASSEMBLY_VERSION,
        canonical_json_sha256, infer_head_axis_roles, read_regular_nofollow, write_atomic,
    },
    gimbal::HeadConfig,
    scene_assets::{InitialPose, Scene, load_initial_pose},
    world_bundle::WorldBundle,
    world_scene::{
        SceneExtractInput, compute_active_safe_mocap, compute_camera_mount_sha256,
        compute_effective_world_sha256, compute_layout_sha256, compute_mjb_sha256,
        extract_scene_json, save_and_verify_hermetic_mjb,
    },
};

/// Output of single-robot world compilation.
pub struct CompiledWorld {
    pub model: MjModel,
    pub base_joint_id: usize,
    pub stand_eq_id: usize,
    pub robot_body_ids: BTreeSet<usize>,
    pub robot_geom_ids: BTreeSet<usize>,
    pub world_body_ids: BTreeSet<usize>,
    pub world_geom_ids: BTreeSet<usize>,
    pub active_safe_mocap: Vec<bool>,
    pub layout_sha256: String,
    pub camera_mount_sha256: String,
    pub world_bundle_sha256: String,
}

/// Verified disk/compiled world artifact carrying the live `MjModel` and cached `world-scene.json`.
pub struct VerifiedWorldArtifact {
    pub model: MjModel,
    pub scene_doc: Value,
    pub world_mode: String,
    pub scene_sha256: String,
    pub world_bundle_sha256: String,
    pub camera_mount_sha256: String,
    pub config_sha256: Option<String>,
    pub layout_sha256: String,
    pub mjb_sha256: String,
    pub effective_world_sha256: String,
    pub canonical_policy_binding_sha256: String,
    pub active_safe_mocap: Vec<bool>,
    pub robot_root_body_id: Option<usize>,
    pub robot_body_ids: BTreeSet<usize>,
}

/// Inputs for [`compute_compile_config_sha256`].
pub struct CompileConfigDigestRequest<'a> {
    pub world_mode: &'a str,
    pub scene_sha256: &'a str,
    pub period_ns: u64,
    pub scenario: &'a ScenarioConfig,
    pub initial_pose_sha256: &'a str,
    pub reset_poses: &'a [(String, PathBuf, String)],
    pub head_config: Option<&'a HeadConfig>,
    pub world_overlay: Option<&'a WorldOverlayConfig>,
    pub camera_mount: Option<&'a CameraMountConfig>,
    pub canonical_policy_binding_sha256: &'a str,
}

/// Inputs for [`compile_world`] using already-loaded `Scene`, `InitialPose`, and optional `WorldBundle`.
pub struct CompileWorldRequest<'a> {
    pub config_sha256: &'a str,
    pub world_mode: &'a str,
    pub scene: &'a Scene,
    pub scene_sha256: &'a str,
    pub period_ns: u64,
    pub scenario: &'a ScenarioConfig,
    pub initial_pose: &'a InitialPose,
    pub reset_poses: &'a [(String, PathBuf, String)],
    pub head_config: Option<&'a HeadConfig>,
    pub world_bundle: Option<&'a WorldBundle>,
    pub camera_mount: Option<&'a CameraMountConfig>,
    pub canonical_policy_binding_sha256: &'a str,
    pub out_dir: &'a Path,
}

/// Inputs for [`verify_world_artifact`].
pub struct VerifyWorldArtifactRequest<'a> {
    pub artifact_dir: &'a Path,
    pub expected_world_mode: &'a str,
    pub expected_scene_sha256: &'a str,
    pub expected_world_bundle_sha256: &'a str,
    pub expected_camera_mount_sha256: &'a str,
    pub expected_canonical_policy_binding_sha256: &'a str,
    pub expected_config_sha256: Option<&'a str>,
}

/// Inputs for [`ensure_world_artifact`] (shared verify-or-compile entry point).
pub struct EnsureWorldArtifactRequest<'a> {
    pub artifact_dir: &'a Path,
    pub world_mode: &'a str,
    pub scene: &'a Scene,
    pub scene_sha256: &'a str,
    pub period_ns: u64,
    pub scenario: &'a ScenarioConfig,
    pub initial_pose: &'a InitialPose,
    pub initial_pose_sha256: &'a str,
    pub reset_poses: &'a [(String, PathBuf, String)],
    pub head_config: Option<&'a HeadConfig>,
    pub world_overlay: Option<&'a WorldOverlayConfig>,
    pub world_bundle: Option<&'a WorldBundle>,
    pub camera_mount: Option<&'a CameraMountConfig>,
    pub canonical_policy_binding_sha256: &'a str,
    pub expected_config_sha256: Option<&'a str>,
}

struct PoseCheckCtx<'a> {
    root_qpos_adr: usize,
    stand_eq_id: usize,
    body_pos_ids: &'a [usize],
    head_pos_ids: &'a [usize],
    head_home: Option<&'a [f64]>,
    robot_geom_ids: &'a BTreeSet<usize>,
    world_geom_ids: &'a BTreeSet<usize>,
    protected_static_geom_ids: &'a BTreeSet<usize>,
}

/// Assembles robot-first `MjSpec`, attaches optional camera/overlay, and compiles `MjModel`.
pub fn assemble_world_model(
    runtime: &MujocoRuntime,
    inputs: &ModelAssemblyInputs,
) -> Result<CompiledWorld> {
    let mut built = build_robot0_spec(runtime, inputs)?;
    inputs
        .scene
        .prune_fixed_joints(&mut built.spec, inputs.head_config.is_some())?;

    let robot_body_count = 1 + built.robot_body_names.len();
    let robot_geom_count = 1 + built.robot_geom_names.len();
    let model = built.spec.compile()?;
    ensure!(
        model.nbody().saturating_sub(robot_body_count) <= MAX_WORLD_BODIES
            && model.nbody() <= MAX_TOTAL_BODIES,
        "Compiled model violated post-compile limit: body cap"
    );
    ensure!(
        model.ngeom().saturating_sub(robot_geom_count) <= MAX_WORLD_GEOMS,
        "Compiled model violated post-compile limit: world geom cap"
    );
    ensure!(
        model.nq().saturating_sub(built.robot_nq) <= MAX_WORLD_NQ && model.nq() <= MAX_TOTAL_NQ,
        "Compiled model violated post-compile limit: qpos cap"
    );
    ensure!(
        model.nmocap() <= MAX_WORLD_NMOCAP
            && model.nlight() <= MAX_WORLD_LIGHTS
            && model.nsite().saturating_sub(built.robot_site_count) <= MAX_WORLD_SITES
            && model.ncam().saturating_sub(built.robot_cam_count) <= MAX_WORLD_CAMERAS
            && model.neq().saturating_sub(built.robot_eq_count) <= MAX_WORLD_EQUALITIES
            && model.ntendon() == 0
            && model.nflex() == 0
            && model.nskin() == 0,
        "Compiled model violated post-compile resource limits"
    );

    let (mut robot_body_ids, mut world_body_ids) = (BTreeSet::new(), BTreeSet::new());
    for b in 1..model.nbody() {
        let bname = model.id2name(ObjType::Body, b).unwrap_or("");
        if built.robot_body_names.contains(bname) {
            robot_body_ids.insert(b);
        } else {
            world_body_ids.insert(b);
        }
    }
    let floor_id = model.name2id(ObjType::Geom, "floor");
    let (mut robot_geom_ids, mut world_geom_ids) = (BTreeSet::new(), BTreeSet::new());
    for g in 0..model.ngeom() {
        let bid = model.geom_bodyid()[g] as usize;
        if robot_body_ids.contains(&bid) {
            robot_geom_ids.insert(g);
        } else if Some(g) != floor_id {
            world_geom_ids.insert(g);
        }
    }

    let base_joint_id = (!built.base_joint_name.is_empty())
        .then(|| model.name2id(ObjType::Joint, &built.base_joint_name))
        .flatten()
        .or_else(|| {
            (0..model.njnt()).find(|&j| {
                model.jnt_type()[j] == JointType::Free as i32
                    && robot_body_ids.contains(&(model.jnt_bodyid()[j] as usize))
            })
        })
        .context("Compiled MjModel missing base freejoint")?;
    let stand_eq_id = model
        .name2id(ObjType::Equality, STAND_WELD_NAME)
        .context("Compiled MjModel missing stand weld equality")?;

    let layout_sha256 = compute_layout_sha256(&model)?;
    let cam_val = inputs
        .camera_mount
        .as_ref()
        .map(serde_json::to_value)
        .transpose()?;
    let camera_mount_sha256 = compute_camera_mount_sha256(cam_val.as_ref())?;
    let world_bundle_sha256 = inputs
        .world_bundle
        .as_ref()
        .map_or_else(|| "bare".to_owned(), |b| b.bundle_sha256.clone());

    Ok(CompiledWorld {
        active_safe_mocap: compute_active_safe_mocap(&model),
        model,
        base_joint_id,
        stand_eq_id,
        robot_body_ids,
        robot_geom_ids,
        world_body_ids,
        world_geom_ids,
        layout_sha256,
        camera_mount_sha256,
        world_bundle_sha256,
    })
}

/// Compiles ONE shared MuJoCo `MjModel` containing Robot 0, world overlay, and `r1_..r{N-1}_`.
pub fn compile_shared_multi_robot_model(
    runtime: &MujocoRuntime,
    inputs: &ModelAssemblyInputs,
    robot_count: usize,
) -> Result<MjModel> {
    ensure!(
        robot_count >= 2,
        "shared multi-robot world requires robot_count >= 2"
    );
    let head_names: &[String] = if inputs.head_config.is_some() {
        &inputs.scene.simulation.gimbal_joints
    } else {
        &[]
    };
    let has_overlay = inputs.world_bundle.is_some();
    let self_collision = inputs.scenario.self_collision;
    let mut spec = build_robot0_spec(runtime, inputs)?.spec;

    let support: BTreeSet<&str> = inputs
        .scenario
        .support_geoms
        .iter()
        .map(String::as_str)
        .collect();
    let floor_fric = inputs.scene.simulation.floor_friction;
    let companion_affinity = FLOOR_BIT
        | if self_collision { ROBOT_BIT } else { 0 }
        | if has_overlay { WORLD_BIT } else { 0 };

    // Build and configure ONE companion base `MjSpec` once, then clone it for `r1_..r{N-1}_`
    // instead of re-parsing MJCF XML and copying mesh buffers `N-1` times.
    let mut companion_template =
        inputs
            .scene
            .build_spec_unpruned(runtime, inputs.head_config.is_some(), false)?;
    for g in companion_template.geoms() {
        let mut a = companion_template.geom_attrs(g)?;
        if a.contype != 0 || a.conaffinity != 0 {
            let gname = companion_template.element_name(companion_template.geom_element(g)?)?;
            a.contype = ROBOT_BIT;
            a.conaffinity = companion_affinity;
            if support.contains(gname.as_str()) {
                a.condim = 3;
                a.priority = 1;
                a.friction = floor_fric;
            } else {
                a.condim = 1;
            }
            companion_template.set_geom_attrs(g, &a)?;
        }
    }
    let rjnt = find_single_free_joint(&companion_template)?;
    let _ = configure_robot_actuation_spec(&mut companion_template, inputs, rjnt, head_names)?;
    inputs
        .scene
        .prune_fixed_joints(&mut companion_template, inputs.head_config.is_some())?;

    for idx in 1..robot_count {
        let rspec = companion_template.try_clone()?;
        let wb = spec.worldbody()?;
        let frame = spec.add_frame(wb, None)?;
        spec.attach_spec(frame, &rspec, &format!("r{idx}_"), "")?;
    }
    inputs
        .scene
        .prune_fixed_joints(&mut spec, inputs.head_config.is_some())?;
    spec.compile()
}

fn validate_pose_collision_free(
    model: &mut MjModel,
    ctx: &PoseCheckCtx<'_>,
    home: &[f64],
    xyz: [f64; 3],
    quat: [f64; 4],
    label: &str,
) -> Result<()> {
    if ctx.world_geom_ids.is_empty() {
        return Ok(());
    }
    let mut trial = MjData::new(model)?;
    let eq_off = ctx.stand_eq_id * 12 + 3;
    let mut saved_eq = [0.0f64; 7];
    saved_eq.copy_from_slice(&model.eq_data()[eq_off..eq_off + 7]);

    {
        let qpos = trial.qpos_mut();
        qpos[ctx.root_qpos_adr..ctx.root_qpos_adr + 3].copy_from_slice(&xyz);
        qpos[ctx.root_qpos_adr + 3..ctx.root_qpos_adr + 7].copy_from_slice(&quat);
        for (&adr, &val) in ctx.body_pos_ids.iter().zip(home) {
            qpos[adr] = val;
        }
        if let Some(hh) = ctx.head_home {
            for (&adr, &val) in ctx.head_pos_ids.iter().zip(hh) {
                qpos[adr] = val;
            }
        }
        trial.qvel_mut().fill(0.0);
    }
    let root_slice = [xyz[0], xyz[1], xyz[2], quat[0], quat[1], quat[2], quat[3]];
    model.eq_data_mut()[eq_off..eq_off + 7].copy_from_slice(&root_slice);
    trial.forward(model);
    model.eq_data_mut()[eq_off..eq_off + 7].copy_from_slice(&saved_eq);

    ensure!(
        trial.qpos().iter().all(|v| v.is_finite())
            && trial.qvel().iter().all(|v| v.is_finite())
            && trial.xpos().iter().all(|v| v.is_finite())
            && trial.xquat().iter().all(|v| v.is_finite()),
        "Non-finite MuJoCo state in {label}"
    );
    ensure!(
        trial.warning_number(WarningType::ContactFull) == 0
            && trial.warning_number(WarningType::CnstrFull) == 0,
        "MuJoCo contact/constraint overflow in {label}"
    );
    for idx in 0..trial.ncon() {
        let Some(c) = trial.contact(idx) else {
            continue;
        };
        if c.geom1 < 0 || c.geom2 < 0 {
            continue;
        }
        let (g1, g2) = (c.geom1 as usize, c.geom2 as usize);
        let world_vs_protected = (ctx.world_geom_ids.contains(&g1)
            && (ctx.robot_geom_ids.contains(&g2) || ctx.protected_static_geom_ids.contains(&g2)))
            || (ctx.world_geom_ids.contains(&g2)
                && (ctx.robot_geom_ids.contains(&g1)
                    || ctx.protected_static_geom_ids.contains(&g1)));
        ensure!(
            !(world_vs_protected && c.dist < PENETRATION_TOL_M),
            "World penetration detected in {label}: geom {g1} vs {g2} dist={:.6}m",
            c.dist
        );
    }
    Ok(())
}

/// Computes canonical SHA-256 over EVERY compilation input affecting `model.mjb` / `world-scene.json`.
pub fn compute_compile_config_sha256(req: &CompileConfigDigestRequest<'_>) -> Result<String> {
    let mut sorted_resets: Vec<(&str, &str)> = req
        .reset_poses
        .iter()
        .map(|(sid, _, dig)| (sid.as_str(), dig.as_str()))
        .collect();
    sorted_resets.sort_unstable();
    let cam_val = req
        .camera_mount
        .map(serde_json::to_value)
        .transpose()?
        .unwrap_or(Value::Null);
    let cam_sha = compute_camera_mount_sha256((!cam_val.is_null()).then_some(&cam_val))?;
    let payload = json!({
        "assembly_version": WORLD_ASSEMBLY_VERSION,
        "world_mode": req.world_mode,
        "scene_sha256": req.scene_sha256,
        "period_ns": req.period_ns,
        "scenario": serde_json::to_value(req.scenario)?,
        "initial_pose_sha256": req.initial_pose_sha256,
        "reset_poses": sorted_resets,
        "head_config": req.head_config.map(serde_json::to_value).transpose()?.unwrap_or(Value::Null),
        "world_overlay": req.world_overlay.map(serde_json::to_value).transpose()?.unwrap_or(Value::Null),
        "camera_mount_sha256": cam_sha,
        "canonical_policy_binding_sha256": req.canonical_policy_binding_sha256,
    });
    canonical_json_sha256(b"world-compile-config:v1\0", &payload)
}

/// Cold-compiles `model.mjb`, checks all poses for penetration, writes `world-scene.json`,
/// and returns [`VerifiedWorldArtifact`] directly using the verified reloaded `MjModel`.
pub fn compile_world(
    runtime: &MujocoRuntime,
    req: &CompileWorldRequest<'_>,
) -> Result<VerifiedWorldArtifact> {
    ensure!(
        req.world_mode == "canonical" || req.world_mode == "interactive_sandbox",
        "Unsupported world_mode: {:?}",
        req.world_mode
    );
    ensure!(
        !(req.world_mode == "canonical" && req.world_bundle.is_some()),
        "canonical world_mode forbids world_overlay"
    );

    let (timestep_ns, _) = req.scene.physics_grid(req.period_ns)?;
    let head_names: Vec<String> = if req.head_config.is_some() {
        req.scene.simulation.gimbal_joints.clone()
    } else {
        Vec::new()
    };
    let eff_roles = req
        .scene
        .simulation
        .gimbal_axis_roles
        .as_ref()
        .or_else(|| req.head_config.and_then(|h| h.axis_roles.as_ref()));
    let head_roles = infer_head_axis_roles(&head_names, eff_roles, true)?;
    let head_home: Option<Vec<f64>> = req.head_config.and_then(|hc| {
        (!head_roles.is_empty()).then(|| head_roles.iter().map(|r| hc.axes[r].home_rad).collect())
    });

    let assembly = ModelAssemblyInputs {
        scene: req.scene.clone(),
        scenario: req.scenario.clone(),
        home: req.initial_pose.home.clone(),
        xyz: req.initial_pose.xyz,
        quat: req.initial_pose.quat,
        head_config: req.head_config.cloned(),
        world_bundle: req.world_bundle.cloned(),
        camera_mount: req.camera_mount.cloned(),
    };
    let mut compiled = assemble_world_model(runtime, &assembly)?;
    let model_dt_ns = (compiled.model.option().timestep * 1_000_000_000.0).round() as u64;
    ensure!(
        model_dt_ns == timestep_ns,
        "Compiled MuJoCo model timestep ({model_dt_ns}ns) differs from frozen physics grid ({timestep_ns}ns)"
    );

    let root_qpos_adr = compiled.model.jnt_qposadr()[compiled.base_joint_id] as usize;
    let qpos_adrs = |names: &[String]| -> Vec<usize> {
        names
            .iter()
            .map(|n| {
                let jid = compiled.model.name2id(ObjType::Joint, n).unwrap();
                compiled.model.jnt_qposadr()[jid] as usize
            })
            .collect()
    };
    let body_pos_ids = qpos_adrs(&req.scene.joint_order);
    let head_pos_ids = qpos_adrs(&head_names);
    let mut protected_static = BTreeSet::new();
    if let Some(fid) = compiled.model.name2id(ObjType::Geom, "floor") {
        protected_static.insert(fid);
    }
    for g in 0..compiled.model.ngeom() {
        let b = compiled.model.geom_bodyid()[g] as usize;
        if b == 0
            || (compiled.world_body_ids.contains(&b)
                && compiled.model.body_weldid()[b] == 0
                && compiled.model.body_mocapid()[b] < 0)
        {
            protected_static.insert(g);
        }
    }
    let check_ctx = PoseCheckCtx {
        root_qpos_adr,
        stand_eq_id: compiled.stand_eq_id,
        body_pos_ids: &body_pos_ids,
        head_pos_ids: &head_pos_ids,
        head_home: head_home.as_deref(),
        robot_geom_ids: &compiled.robot_geom_ids,
        world_geom_ids: &compiled.world_geom_ids,
        protected_static_geom_ids: &protected_static,
    };
    validate_pose_collision_free(
        &mut compiled.model,
        &check_ctx,
        &req.initial_pose.home,
        req.initial_pose.xyz,
        req.initial_pose.quat,
        "initial_pose",
    )?;
    for (sid, rpath, rdig) in req.reset_poses {
        let rp = load_initial_pose(rpath, rdig, &req.scene.joint_order)?;
        validate_pose_collision_free(
            &mut compiled.model,
            &check_ctx,
            &rp.home,
            rp.xyz,
            rp.quat,
            &format!("reset_pose[{sid}]"),
        )?;
    }

    fs::create_dir_all(req.out_dir)?;
    let (mjb_bytes, verified_model) = save_and_verify_hermetic_mjb(
        &compiled.model,
        &req.out_dir.join("model.mjb"),
        &compiled.layout_sha256,
    )?;
    let mjb_sha256 = compute_mjb_sha256(&mjb_bytes);
    let effective_world_sha256 = compute_effective_world_sha256(
        req.world_mode,
        req.scene_sha256,
        &compiled.world_bundle_sha256,
        &compiled.camera_mount_sha256,
        &compiled.layout_sha256,
        &mjb_sha256,
    )?;
    let robot_root_body_id = compiled.model.jnt_bodyid()[compiled.base_joint_id] as usize;
    let (scene_doc, _files_manifest) = extract_scene_json(SceneExtractInput {
        model: &verified_model,
        robot_body_ids: &compiled.robot_body_ids,
        world_body_ids: &compiled.world_body_ids,
        active_safe_mocap: &compiled.active_safe_mocap,
        layout_sha256: &compiled.layout_sha256,
        camera_mount_sha256: &compiled.camera_mount_sha256,
        world_bundle_sha256: &compiled.world_bundle_sha256,
        world_mode: req.world_mode,
        scene_sha256: req.scene_sha256,
        mjb_sha256: &mjb_sha256,
        effective_world_sha256: &effective_world_sha256,
        canonical_policy_binding_sha256: req.canonical_policy_binding_sha256,
        out_dir: req.out_dir,
        config_sha256: Some(req.config_sha256),
        robot_root_body_id: Some(robot_root_body_id),
    })?;
    let mut scene_bytes = serde_json::to_vec_pretty(&scene_doc)?;
    scene_bytes.push(b'\n');
    write_atomic(&req.out_dir.join("world-scene.json"), &scene_bytes)?;

    Ok(VerifiedWorldArtifact {
        model: verified_model,
        scene_doc,
        world_mode: req.world_mode.to_owned(),
        scene_sha256: req.scene_sha256.to_owned(),
        world_bundle_sha256: compiled.world_bundle_sha256,
        camera_mount_sha256: compiled.camera_mount_sha256,
        config_sha256: Some(req.config_sha256.to_owned()),
        layout_sha256: compiled.layout_sha256,
        mjb_sha256,
        effective_world_sha256,
        canonical_policy_binding_sha256: req.canonical_policy_binding_sha256.to_owned(),
        active_safe_mocap: compiled.active_safe_mocap,
        robot_root_body_id: Some(robot_root_body_id),
        robot_body_ids: compiled.robot_body_ids,
    })
}

/// Fail-closed disk verifier for published `model.mjb` + `world-scene.json`.
pub fn verify_world_artifact(
    runtime: &MujocoRuntime,
    req: &VerifyWorldArtifactRequest<'_>,
) -> Result<VerifiedWorldArtifact> {
    let scene_bytes =
        read_regular_nofollow(&req.artifact_dir.join("world-scene.json"), 64 * 1024 * 1024)?;
    let mjb_bytes = read_regular_nofollow(&req.artifact_dir.join("model.mjb"), 128 * 1024 * 1024)?;

    let scene_doc: Value = serde_json::from_slice(&scene_bytes)?;
    ensure!(
        scene_doc.get("assembly_version").and_then(Value::as_str) == Some(WORLD_ASSEMBLY_VERSION)
            && scene_doc.get("world_mode").and_then(Value::as_str) == Some(req.expected_world_mode),
        "world-scene.json assembly_version or world_mode mismatch"
    );

    let actual_mjb_sha = compute_mjb_sha256(&mjb_bytes);
    let model = MjModel::from_mjb_bytes(runtime, &mjb_bytes)?;
    let actual_layout_sha = compute_layout_sha256(&model)?;
    let recomputed_safe_mocap = compute_active_safe_mocap(&model);

    let digests = scene_doc
        .get("digests")
        .and_then(Value::as_object)
        .context("world-scene.json missing digests")?;
    let expected_effective = compute_effective_world_sha256(
        req.expected_world_mode,
        req.expected_scene_sha256,
        req.expected_world_bundle_sha256,
        req.expected_camera_mount_sha256,
        &actual_layout_sha,
        &actual_mjb_sha,
    )?;

    let dig_str = |k: &str| digests.get(k).and_then(Value::as_str);
    ensure!(
        dig_str("mjb_sha256") == Some(actual_mjb_sha.as_str()),
        "mjb_sha256 mismatch"
    );
    ensure!(
        scene_doc
            .pointer("/files/model.mjb")
            .and_then(Value::as_str)
            == Some(actual_mjb_sha.as_str()),
        "files.model.mjb mismatch"
    );
    ensure!(
        dig_str("layout_sha256") == Some(actual_layout_sha.as_str()),
        "layout_sha256 mismatch"
    );
    ensure!(
        dig_str("scene_sha256") == Some(req.expected_scene_sha256),
        "scene_sha256 mismatch"
    );
    ensure!(
        dig_str("world_bundle_sha256") == Some(req.expected_world_bundle_sha256),
        "world_bundle_sha256 mismatch"
    );
    ensure!(
        dig_str("camera_mount_sha256") == Some(req.expected_camera_mount_sha256),
        "camera_mount_sha256 mismatch"
    );
    ensure!(
        dig_str("canonical_policy_binding_sha256")
            == Some(req.expected_canonical_policy_binding_sha256),
        "canonical_policy_binding_sha256 mismatch"
    );
    ensure!(
        dig_str("effective_world_sha256") == Some(expected_effective.as_str()),
        "effective_world_sha256 mismatch"
    );
    let doc_mocap: Vec<bool> = scene_doc
        .get("active_safe_mocap")
        .and_then(Value::as_array)
        .map(|arr| arr.iter().filter_map(Value::as_bool).collect())
        .unwrap_or_default();
    ensure!(
        doc_mocap == recomputed_safe_mocap,
        "active_safe_mocap mismatch"
    );
    if let Some(exp_cfg) = req.expected_config_sha256 {
        ensure!(
            dig_str("config_sha256") == Some(exp_cfg),
            "config_sha256 mismatch"
        );
    }

    let config_sha256 = dig_str("config_sha256").map(str::to_owned);
    let robot_body_ids: BTreeSet<usize> = scene_doc
        .get("bodies")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter(|b| b.get("is_robot").and_then(Value::as_bool) == Some(true))
        .filter_map(|b| b.get("id").and_then(Value::as_u64).map(|v| v as usize))
        .collect();
    let robot_root_body_id = scene_doc
        .get("robot_root_body_id")
        .and_then(Value::as_u64)
        .map(|v| v as usize);

    Ok(VerifiedWorldArtifact {
        model,
        scene_doc,
        world_mode: req.expected_world_mode.to_owned(),
        scene_sha256: req.expected_scene_sha256.to_owned(),
        world_bundle_sha256: req.expected_world_bundle_sha256.to_owned(),
        camera_mount_sha256: req.expected_camera_mount_sha256.to_owned(),
        config_sha256,
        layout_sha256: actual_layout_sha,
        mjb_sha256: actual_mjb_sha,
        effective_world_sha256: expected_effective,
        canonical_policy_binding_sha256: req.expected_canonical_policy_binding_sha256.to_owned(),
        active_safe_mocap: recomputed_safe_mocap,
        robot_root_body_id,
        robot_body_ids,
    })
}

/// Verifies a cached world artifact on disk or cold-compiles it once, returning both
/// the verified artifact and the canonical `config_sha256`.
pub fn ensure_world_artifact(
    runtime: &MujocoRuntime,
    req: &EnsureWorldArtifactRequest<'_>,
) -> Result<(VerifiedWorldArtifact, String)> {
    let world_bundle_sha = req
        .world_bundle
        .map_or_else(|| "bare".to_owned(), |b| b.bundle_sha256.clone());
    let cam_val = req.camera_mount.map(serde_json::to_value).transpose()?;
    let cam_sha = compute_camera_mount_sha256(cam_val.as_ref())?;
    let cfg_sha = match req.expected_config_sha256 {
        Some(s) => s.to_owned(),
        None => compute_compile_config_sha256(&CompileConfigDigestRequest {
            world_mode: req.world_mode,
            scene_sha256: req.scene_sha256,
            period_ns: req.period_ns,
            scenario: req.scenario,
            initial_pose_sha256: req.initial_pose_sha256,
            reset_poses: req.reset_poses,
            head_config: req.head_config,
            world_overlay: req.world_overlay,
            camera_mount: req.camera_mount,
            canonical_policy_binding_sha256: req.canonical_policy_binding_sha256,
        })?,
    };
    let artifact = match verify_world_artifact(
        runtime,
        &VerifyWorldArtifactRequest {
            artifact_dir: req.artifact_dir,
            expected_world_mode: req.world_mode,
            expected_scene_sha256: req.scene_sha256,
            expected_world_bundle_sha256: &world_bundle_sha,
            expected_camera_mount_sha256: &cam_sha,
            expected_canonical_policy_binding_sha256: req.canonical_policy_binding_sha256,
            expected_config_sha256: req.expected_config_sha256.or(Some(cfg_sha.as_str())),
        },
    ) {
        Ok(v) => v,
        Err(_) => compile_world(
            runtime,
            &CompileWorldRequest {
                config_sha256: &cfg_sha,
                world_mode: req.world_mode,
                scene: req.scene,
                scene_sha256: req.scene_sha256,
                period_ns: req.period_ns,
                scenario: req.scenario,
                initial_pose: req.initial_pose,
                reset_poses: req.reset_poses,
                head_config: req.head_config,
                world_bundle: req.world_bundle,
                camera_mount: req.camera_mount,
                canonical_policy_binding_sha256: req.canonical_policy_binding_sha256,
                out_dir: req.artifact_dir,
            },
        )?,
    };
    Ok((artifact, cfg_sha))
}
