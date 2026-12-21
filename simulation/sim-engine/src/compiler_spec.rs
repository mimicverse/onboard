// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Programmatic `MjSpec` assembly helpers shared by single-robot and multi-robot world compilers.

use std::collections::{BTreeMap, BTreeSet};

use anyhow::{Context, Result, ensure};
use onboard_sim_mujoco::{
    EqType, JointType, Limited, MjModel, MjSpec, MujocoRuntime, ObjType, Orientation, SpecBody,
    SpecEquality, SpecJoint, TrnType, disable_bit,
};
use serde_json::Value;

use crate::{
    actuator::{configure_actuator, load_actuator_parameters},
    config::{CameraMountConfig, ScenarioConfig},
    contracts::{
        DEFAULT_BACKLASH_ARMATURE, DEFAULT_BACKLASH_DAMPING, DEFAULT_BACKLASH_SOLIMP_LIMIT,
        DEFAULT_BACKLASH_SOLREF_LIMIT, STAND_JOINT_EQ_PREFIX, STAND_WELD_NAME,
        passive_backlash_joint_name,
    },
    gimbal::{HeadConfig, add_head_actuators},
    scene_assets::Scene,
    world_bundle::WorldBundle,
};

pub const MAX_WORLD_BODIES: usize = 64;
pub const MAX_WORLD_GEOMS: usize = 256;
pub const MAX_WORLD_NQ: usize = 256;
pub const MAX_WORLD_LIGHTS: usize = 8;
pub const MAX_WORLD_SITES: usize = 64;
pub const MAX_WORLD_CAMERAS: usize = 4;
pub const MAX_WORLD_EQUALITIES: usize = 32;
pub const MAX_DECODED_TEX_BYTES: usize = 16 * 1024 * 1024;
pub const MAX_MESH_FACES: usize = 100_000;
pub const MAX_EXPANDED_GPU_FLOATS: usize = 3_000_000;
pub const MAX_HFIELD_SAMPLES: usize = 262_144;

pub const FLOOR_BIT: i32 = 1;
pub const ROBOT_BIT: i32 = 2;
pub const WORLD_BIT: i32 = 4;
pub const PENETRATION_TOL_M: f64 = -1e-4;

/// Shared assembly inputs reused by single-robot startup and multi-robot shared-world compilation.
#[derive(Clone, Debug)]
pub struct ModelAssemblyInputs {
    pub scene: Scene,
    pub scenario: ScenarioConfig,
    pub home: Vec<f64>,
    pub xyz: [f64; 3],
    pub quat: [f64; 4],
    pub head_config: Option<HeadConfig>,
    pub world_bundle: Option<WorldBundle>,
    pub camera_mount: Option<CameraMountConfig>,
}

pub(crate) struct Robot0SpecBuild {
    pub spec: MjSpec,
    pub base_joint_name: String,
    pub robot_body_names: BTreeSet<String>,
    pub robot_geom_names: BTreeSet<String>,
    pub robot_site_count: usize,
    pub robot_cam_count: usize,
    pub robot_eq_count: usize,
    pub robot_nq: usize,
}

/// Configures robot geom contact masks and support-geom friction/priority on `spec`.
pub fn configure_robot_contacts(
    spec: &mut MjSpec,
    support_geoms: &[String],
    self_collision: bool,
    has_overlay: bool,
) -> Result<()> {
    ensure!(
        !support_geoms.is_empty(),
        "Scenario contact settings are invalid"
    );
    let floor = spec.find_geom("floor").context("spec missing floor geom")?;
    let floor_attrs = spec.geom_attrs(floor)?;

    let mut active = BTreeMap::new();
    for g in spec.geoms() {
        let name = spec.element_name(spec.geom_element(g)?)?;
        let attrs = spec.geom_attrs(g)?;
        if name != "floor" && (attrs.contype != 0 || attrs.conaffinity != 0) {
            active.insert(name, g);
        }
    }
    for s in support_geoms {
        ensure!(
            active.contains_key(s),
            "Scenario support geometry is absent or inactive: {s:?}"
        );
    }

    if has_overlay {
        let mut fa = floor_attrs;
        fa.contype = FLOOR_BIT;
        fa.conaffinity = ROBOT_BIT | WORLD_BIT;
        spec.set_geom_attrs(floor, &fa)?;
        let robot_affinity = FLOOR_BIT | WORLD_BIT | if self_collision { ROBOT_BIT } else { 0 };
        for &g in active.values() {
            let mut a = spec.geom_attrs(g)?;
            a.contype = ROBOT_BIT;
            a.conaffinity = robot_affinity;
            a.condim = 1;
            spec.set_geom_attrs(g, &a)?;
        }
    } else {
        let affinity = if self_collision { 3 } else { 1 };
        for &g in active.values() {
            let mut a = spec.geom_attrs(g)?;
            a.conaffinity = affinity;
            a.condim = 1;
            spec.set_geom_attrs(g, &a)?;
        }
    }
    for name in support_geoms {
        let g = active[name];
        let mut a = spec.geom_attrs(g)?;
        a.condim = 3;
        a.priority = floor_attrs.priority + 1;
        a.friction = floor_attrs.friction;
        spec.set_geom_attrs(g, &a)?;
    }
    Ok(())
}

/// Adds armature inertia and optional `passive_{joint}_backlash` hinge joints onto `spec`.
pub fn add_backlash_joints(
    spec: &mut MjSpec,
    body_joints: &[String],
    extra_inertia: f64,
    backlash_rad: f64,
    backlash_dynamics: Option<&Value>,
) -> Result<()> {
    let dyn_obj = backlash_dynamics.and_then(Value::as_object);
    let damping = dyn_obj
        .and_then(|m| m.get("damping"))
        .and_then(Value::as_f64)
        .unwrap_or(DEFAULT_BACKLASH_DAMPING);
    let armature = dyn_obj
        .and_then(|m| m.get("armature"))
        .and_then(Value::as_f64)
        .unwrap_or(DEFAULT_BACKLASH_ARMATURE);
    let solref = dyn_obj
        .and_then(|m| m.get("solref_limit"))
        .and_then(Value::as_array)
        .filter(|a| a.len() == 2)
        .and_then(|a| Some([a[0].as_f64()?, a[1].as_f64()?]))
        .unwrap_or(DEFAULT_BACKLASH_SOLREF_LIMIT);
    let solimp = dyn_obj
        .and_then(|m| m.get("solimp_limit"))
        .and_then(Value::as_array)
        .filter(|a| a.len() == 5)
        .and_then(|a| {
            Some([
                a[0].as_f64()?,
                a[1].as_f64()?,
                a[2].as_f64()?,
                a[3].as_f64()?,
                a[4].as_f64()?,
            ])
        })
        .unwrap_or(DEFAULT_BACKLASH_SOLIMP_LIMIT);

    for name in body_joints {
        let j = spec
            .find_joint(name)
            .with_context(|| format!("Body joint {name:?} missing in spec"))?;
        let mut jattrs = spec.joint_attrs(j)?;
        jattrs.armature += extra_inertia;
        spec.set_joint_attrs(j, &jattrs)?;
        if backlash_rad > 0.0 {
            let jelem = spec.joint_element(j)?;
            let body: SpecBody = spec
                .element_parent(jelem)?
                .with_context(|| format!("Body joint {name:?} missing parent body"))?;
            let bj = spec.add_joint(body)?;
            let bjelem = spec.joint_element(bj)?;
            spec.set_element_name(bjelem, &passive_backlash_joint_name(name, ""))?;
            let mut battrs = spec.joint_attrs(bj)?;
            battrs.jnt_type = JointType::Hinge as i32;
            battrs.axis = jattrs.axis;
            battrs.pos = jattrs.pos;
            battrs.limited = Limited::True as i32;
            battrs.range = [-backlash_rad, backlash_rad];
            battrs.damping[0] = damping;
            battrs.armature = armature;
            battrs.solref_limit = solref;
            battrs.solimp_limit = solimp;
            spec.set_joint_attrs(bj, &battrs)?;
        }
    }
    Ok(())
}

/// Adds unit-gear force-limited motor actuators for all `body_joints`.
pub fn add_body_actuators(
    spec: &mut MjSpec,
    body_joints: &[String],
    stall_torque_nm: f64,
) -> Result<()> {
    for name in body_joints {
        let act = spec.add_actuator()?;
        let aelem = spec.actuator_element(act)?;
        spec.set_element_name(aelem, name)?;
        spec.set_actuator_target(act, name)?;
        let mut attrs = spec.actuator_attrs(act)?;
        attrs.trntype = TrnType::Joint as i32;
        attrs.gear = [1.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        attrs.forcelimited = Limited::True as i32;
        attrs.forcerange = [-stall_torque_nm, stall_torque_nm];
        spec.set_actuator_attrs(act, &attrs)?;
        spec.set_actuator_to_motor(act)?;
    }
    Ok(())
}

/// Adds stand weld equality (`__rc_stand_weld`) and per-joint stand hold equalities.
pub fn add_stand_weld(
    spec: &mut MjSpec,
    xyz: [f64; 3],
    quat: [f64; 4],
    base_joint: SpecJoint,
    body_joints: &[String],
    home: &[f64],
    name: &str,
) -> Result<(String, SpecEquality)> {
    let jelem = spec.joint_element(base_joint)?;
    let base_body_handle = spec
        .element_parent(jelem)?
        .context("base freejoint missing parent body")?;
    let base_body = spec.element_name(spec.body_element(base_body_handle)?)?;

    let eq = spec.add_equality()?;
    let eq_elem = spec.equality_element(eq)?;
    spec.set_element_name(eq_elem, name)?;
    spec.set_equality_names(eq, Some("world"), Some(&base_body))?;
    let mut eattrs = spec.equality_attrs(eq)?;
    eattrs.eq_type = EqType::Weld as i32;
    eattrs.objtype = ObjType::Body as i32;
    eattrs.active = 1;
    eattrs.data[0..3].copy_from_slice(&[0.0, 0.0, 0.0]);
    eattrs.data[3..6].copy_from_slice(&xyz);
    eattrs.data[6..10].copy_from_slice(&quat);
    spec.set_equality_attrs(eq, &eattrs)?;

    for (idx, jname) in body_joints.iter().enumerate() {
        let jeq = spec.add_equality()?;
        let jeq_elem = spec.equality_element(jeq)?;
        spec.set_element_name(jeq_elem, &format!("{STAND_JOINT_EQ_PREFIX}{jname}"))?;
        spec.set_equality_names(jeq, Some(jname), None)?;
        let mut jattrs = spec.equality_attrs(jeq)?;
        jattrs.eq_type = EqType::Joint as i32;
        jattrs.objtype = ObjType::Joint as i32;
        jattrs.active = 1;
        jattrs.data = [0.0; 12];
        if idx < home.len() {
            jattrs.data[0] = home[idx];
        }
        spec.set_equality_attrs(jeq, &jattrs)?;
    }
    Ok((base_body, eq))
}

fn apply_camera_mount(spec: &mut MjSpec, cam: &CameraMountConfig) -> Result<()> {
    let parent = if cam.parent_body == "world" {
        spec.worldbody()?
    } else {
        spec.find_body(&cam.parent_body)
            .with_context(|| format!("camera_mount parent_body {:?} not found", cam.parent_body))?
    };
    let handle = spec.add_camera(parent)?;
    let celem = spec.camera_element(handle)?;
    spec.set_element_name(celem, &cam.name)?;
    let mut cattrs = spec.camera_attrs(handle)?;
    cattrs.pos = cam.position_m;
    cattrs.xyaxes = cam.xyaxes;
    cattrs.alt_type = Orientation::XyAxes as i32;
    cattrs.fovy = cam.vertical_fov_deg;
    spec.set_camera_attrs(handle, &cattrs)?;
    Ok(())
}

fn check_overlay_asset_caps(overlay_model: &MjModel) -> Result<()> {
    ensure!(
        overlay_model.tex_data().len() <= MAX_DECODED_TEX_BYTES,
        "World overlay decoded textures exceed cap"
    );
    let mesh_faces: usize = overlay_model
        .mesh_facenum()
        .iter()
        .map(|&n| n.max(0) as usize)
        .sum();
    ensure!(
        mesh_faces <= MAX_MESH_FACES && mesh_faces.saturating_mul(24) <= MAX_EXPANDED_GPU_FLOATS,
        "World overlay meshes exceed cap"
    );
    let hfield_samples: usize = (0..overlay_model.nhfield())
        .map(|i| {
            (overlay_model.hfield_nrow()[i].max(0) as usize)
                .saturating_mul(overlay_model.hfield_ncol()[i].max(0) as usize)
        })
        .sum();
    ensure!(
        hfield_samples <= MAX_HFIELD_SAMPLES,
        "World overlay hfields exceed cap"
    );
    Ok(())
}

fn attach_world_overlay(
    runtime: &MujocoRuntime,
    spec: &mut MjSpec,
    bundle: &WorldBundle,
) -> Result<()> {
    let mut overlay_spec =
        MjSpec::from_xml_string(runtime, &bundle.mjcf_xml, Some(&bundle.assets))?;
    let overlay_model = overlay_spec.compile()?;
    check_overlay_asset_caps(&overlay_model)?;
    for g in overlay_spec.geoms() {
        let mut attrs = overlay_spec.geom_attrs(g)?;
        if attrs.contype != 0 || attrs.conaffinity != 0 {
            attrs.contype = WORLD_BIT;
            attrs.conaffinity = FLOOR_BIT | ROBOT_BIT | WORLD_BIT;
            overlay_spec.set_geom_attrs(g, &attrs)?;
        }
    }
    let wb = spec.worldbody()?;
    let frame = spec.add_frame(wb, None)?;
    spec.attach_spec(frame, &overlay_spec, "world/", "")?;
    if let Some(ref floor_mat) = bundle.floor_material {
        let floor = spec.find_geom("floor").context("floor geom missing")?;
        spec.set_geom_material(floor, &format!("world/{floor_mat}"))?;
    }
    Ok(())
}

pub(crate) fn find_single_free_joint(spec: &MjSpec) -> Result<SpecJoint> {
    let free: Vec<SpecJoint> = spec
        .joints()
        .into_iter()
        .filter(|&j| {
            spec.joint_attrs(j)
                .is_ok_and(|a| a.jnt_type == JointType::Free as i32)
        })
        .collect();
    ensure!(
        free.len() == 1,
        "Robot scene requires exactly one floating base freejoint"
    );
    Ok(free[0])
}

pub(crate) fn configure_robot_actuation_spec(
    spec: &mut MjSpec,
    inputs: &ModelAssemblyInputs,
    base_joint: SpecJoint,
    head_names: &[String],
) -> Result<SpecEquality> {
    let base_params = load_actuator_parameters(&inputs.scene.actuator_parameters)?;
    let motor = configure_actuator(&base_params, &inputs.scenario.actuator)?;
    let backlash_rad = inputs.scene.simulation.backlash_rad.unwrap_or(0.0);
    let backlash_dyn = inputs.scenario.backlash_dynamics.as_ref().or(inputs
        .scene
        .simulation
        .backlash_dynamics
        .as_ref());
    add_backlash_joints(
        spec,
        &inputs.scene.joint_order,
        motor.extra_inertia(),
        backlash_rad,
        backlash_dyn,
    )?;
    add_body_actuators(
        spec,
        &inputs.scene.joint_order,
        motor.nominal_stall_torque_nm(),
    )?;
    if let Some(ref hc) = inputs.head_config {
        add_head_actuators(
            spec,
            head_names,
            hc,
            inputs.scene.simulation.gimbal_axis_roles.as_ref(),
        )?;
    }
    let (_, stand) = add_stand_weld(
        spec,
        inputs.xyz,
        inputs.quat,
        base_joint,
        &inputs.scene.joint_order,
        &inputs.home,
        STAND_WELD_NAME,
    )?;
    Ok(stand)
}

/// Shared Robot-0 + camera + world-overlay spec builder used by single-robot and multi-robot compilers.
pub(crate) fn build_robot0_spec(
    runtime: &MujocoRuntime,
    inputs: &ModelAssemblyInputs,
) -> Result<Robot0SpecBuild> {
    let head_names: &[String] = if inputs.head_config.is_some() {
        &inputs.scene.simulation.gimbal_joints
    } else {
        &[]
    };
    let mut spec = inputs
        .scene
        .build_spec_unpruned(runtime, inputs.head_config.is_some(), true)?;
    let base_joint = find_single_free_joint(&spec)?;
    let base_joint_name = spec.element_name(spec.joint_element(base_joint)?)?;

    let mut robot_body_names = BTreeSet::new();
    for b in spec.bodies() {
        let name = spec.element_name(spec.body_element(b)?)?;
        if name != "world" {
            robot_body_names.insert(name);
        }
    }
    let mut robot_geom_names = BTreeSet::new();
    for g in spec.geoms() {
        let name = spec.element_name(spec.geom_element(g)?)?;
        if name != "floor" {
            robot_geom_names.insert(name);
        }
    }
    let robot_site_count = spec.elements(ObjType::Site).len();
    let mut robot_cam_count = spec.cameras().len();

    configure_robot_contacts(
        &mut spec,
        &inputs.scenario.support_geoms,
        inputs.scenario.self_collision,
        inputs.world_bundle.is_some(),
    )?;
    let _stand = configure_robot_actuation_spec(&mut spec, inputs, base_joint, head_names)?;

    let robot_eq_count = spec.equalities().len();
    let non_free_jnts = spec
        .joints()
        .into_iter()
        .filter(|&j| {
            spec.joint_attrs(j)
                .is_ok_and(|a| a.jnt_type != JointType::Free as i32)
        })
        .count();
    let pruned_jnts = inputs.scene.simulation.fixed_joints.len()
        + if inputs.head_config.is_some() {
            0
        } else {
            inputs.scene.simulation.gimbal_joints.len()
        };
    let robot_nq = 7 + non_free_jnts.saturating_sub(pruned_jnts);

    if let Some(ref cam) = inputs.camera_mount {
        apply_camera_mount(&mut spec, cam)?;
        robot_cam_count += 1;
    }
    if let Some(ref bundle) = inputs.world_bundle {
        attach_world_overlay(runtime, &mut spec, bundle)?;
    }

    Ok(Robot0SpecBuild {
        spec,
        base_joint_name,
        robot_body_names,
        robot_geom_names,
        robot_site_count,
        robot_cam_count,
        robot_eq_count,
        robot_nq,
    })
}

/// Parameters for [`apply_mode_contacts`].
#[derive(Clone, Copy)]
pub struct ContactModeParams<'a> {
    pub mode_actuation: &'a BTreeMap<String, Value>,
    pub base_support_geoms: &'a [String],
    pub base_ccd_iterations: i32,
    pub base_multi_ccd: bool,
    pub mode_id: Option<&'a str>,
    pub ccd_override: Option<i32>,
    pub multi_ccd_override: Option<bool>,
    pub geom_prefix: &'a str,
}

/// Maps each prefixed body joint name (`{prefix}{name}`) to its compiled passive backlash joint.
pub fn find_model_backlash_joints(
    model: &MjModel,
    joint_names: &[String],
    prefix: &str,
) -> BTreeMap<String, String> {
    let mut out = BTreeMap::new();
    for raw_name in joint_names {
        let bname = passive_backlash_joint_name(raw_name, prefix);
        if model.name2id(ObjType::Joint, &bname).is_some() {
            out.insert(format!("{prefix}{raw_name}"), bname);
        }
    }
    out
}

/// Collects the union of base and per-mode declared support geometry names.
pub fn collect_declared_support_geoms(
    base_support_geoms: &[String],
    mode_actuation: &BTreeMap<String, Value>,
    extra: &BTreeSet<String>,
) -> BTreeSet<String> {
    let mut all: BTreeSet<String> = base_support_geoms.iter().cloned().collect();
    all.extend(extra.iter().cloned());
    for mcfg in mode_actuation.values() {
        for g in mcfg
            .get("contacts")
            .and_then(|c| c.get("support_geoms"))
            .and_then(Value::as_array)
            .into_iter()
            .flatten()
            .filter_map(Value::as_str)
        {
            all.insert(g.to_owned());
        }
    }
    all
}

/// Projects `floor` contact friction/priority/condim onto active support geoms (single & multi-robot).
pub fn apply_support_geom_contacts(
    model: &mut MjModel,
    active_support_geoms: &BTreeSet<String>,
    all_declared_support_geoms: &BTreeSet<String>,
    geom_prefix: &str,
) {
    let Some(floor_id) = model.name2id(ObjType::Geom, "floor") else {
        return;
    };
    let f_prio = model.geom_priority()[floor_id];
    let f_fric = [
        model.geom_friction()[floor_id * 3],
        model.geom_friction()[floor_id * 3 + 1],
        model.geom_friction()[floor_id * 3 + 2],
    ];
    for gname in all_declared_support_geoms {
        let Some(gid) = model.name2id(ObjType::Geom, &format!("{geom_prefix}{gname}")) else {
            continue;
        };
        if active_support_geoms.contains(gname) {
            model.geom_condim_mut()[gid] = 3;
            model.geom_priority_mut()[gid] = f_prio + 1;
            model.geom_friction_mut()[gid * 3..gid * 3 + 3].copy_from_slice(&f_fric);
        } else {
            model.geom_condim_mut()[gid] = 1;
            model.geom_priority_mut()[gid] = 0;
        }
    }
}

/// Applies per-mode contact solver (`ccd_iterations`, `multi_ccd`) and support-geom contact properties.
pub fn apply_mode_contacts(model: &mut MjModel, params: &ContactModeParams<'_>) {
    let contacts = params
        .mode_id
        .and_then(|m| params.mode_actuation.get(m))
        .and_then(|cfg| cfg.get("contacts"))
        .and_then(Value::as_object);
    let eff_ccd = params
        .ccd_override
        .or_else(|| {
            contacts
                .and_then(|c| c.get("ccd_iterations"))
                .and_then(Value::as_i64)
                .and_then(|v| i32::try_from(v).ok())
        })
        .unwrap_or(params.base_ccd_iterations);
    let eff_multi = params
        .multi_ccd_override
        .or_else(|| {
            contacts
                .and_then(|c| c.get("multi_ccd"))
                .and_then(Value::as_bool)
        })
        .unwrap_or(params.base_multi_ccd);

    let mut opt = model.option();
    if params.geom_prefix.is_empty() {
        opt.ccd_iterations = eff_ccd;
        if eff_multi {
            opt.disableflags &= !disable_bit::MULTICCD;
        } else {
            opt.disableflags |= disable_bit::MULTICCD;
        }
    } else {
        opt.ccd_iterations = opt.ccd_iterations.max(eff_ccd);
        if eff_multi {
            opt.disableflags &= !disable_bit::MULTICCD;
        }
    }
    model.set_option(&opt);

    let active_support: BTreeSet<String> = contacts
        .and_then(|c| c.get("support_geoms"))
        .and_then(Value::as_array)
        .map(|arr| {
            arr.iter()
                .filter_map(Value::as_str)
                .map(str::to_owned)
                .collect()
        })
        .unwrap_or_else(|| params.base_support_geoms.iter().cloned().collect());
    let all_declared = collect_declared_support_geoms(
        params.base_support_geoms,
        params.mode_actuation,
        &active_support,
    );
    apply_support_geom_contacts(model, &active_support, &all_declared, params.geom_prefix);
}
