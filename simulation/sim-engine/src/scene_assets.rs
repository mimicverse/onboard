// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Sealed simulation `scene.json` verification, `roxmltree` MJCF/URDF mesh inventory checks,
//! canonical pose loading, `MjSpec` assembly, and per-mode support-geom contact projection.

use std::{
    collections::{BTreeMap, BTreeSet},
    fs,
    path::Path,
};

use anyhow::{Context, Result, bail, ensure};
use onboard_sim_mujoco::{GeomType, Integrator, JointType, MjSpec, MujocoRuntime, disable_bit};
use serde::Deserialize;
use serde_json::Value;

use crate::contracts::{
    ExplicitAxisRoles, SIM_MAX_GIMBAL_AXES, is_hex64, read_regular_nofollow, resolve_physics_grid,
    sha256_hex,
};

const MANIFEST_NAME: &str = "scene.json";
const URDF_PATH: &str = "urdf/robot.urdf";
const MJCF_PATH: &str = "mjcf/robot.xml";
const ACTUATOR_PARAMETERS_PATH: &str = "actuator/parameters.json";
const VISUAL_DIR: &str = "meshes/visual";
const COLLISION_DIR: &str = "mjcf/collision";
const MAX_SCENE_FILE_BYTES: u64 = 64 * 1024 * 1024;

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct SceneManifestDto {
    schema_version: u64,
    id: String,
    source: BTreeMap<String, Value>,
    simulation: SceneSimulationDto,
    joint_order: Vec<String>,
    assets: SceneAssetsDto,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct SceneSimulationDto {
    physics_dt: f64,
    decimation: u64,
    integrator: String,
    iterations: u64,
    ls_iterations: u64,
    ccd_iterations: u64,
    fixed_joints: Vec<String>,
    floor_friction: [f64; 3],
    #[serde(default)]
    gimbal_joints: Option<Vec<String>>,
    #[serde(default)]
    gimbal_axis_roles: Option<ExplicitAxisRoles>,
    #[serde(default)]
    body_joint_backlash_rad: Option<f64>,
    #[serde(default)]
    backlash_rad: Option<f64>,
    #[serde(default)]
    backlash_dynamics: Option<Value>,
    #[serde(default)]
    multi_ccd: Option<bool>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct SceneAssetRefDto {
    path: String,
    sha256: String,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct SceneAssetsDto {
    urdf: SceneAssetRefDto,
    mjcf: SceneAssetRefDto,
    actuator_parameters: SceneAssetRefDto,
    visual_meshes: Vec<SceneAssetRefDto>,
    #[serde(default)]
    collision_meshes: Option<Vec<SceneAssetRefDto>>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct InitialPoseDto {
    joint_positions_rad: BTreeMap<String, f64>,
    root_position_m: [f64; 3],
    root_orientation_wxyz: [f64; 4],
}

/// Validated `simulation` section from `scene.json`.
#[derive(Clone, Debug)]
pub struct SceneSimulationConfig {
    pub physics_dt: f64,
    pub decimation: usize,
    pub integrator: Integrator,
    pub iterations: i32,
    pub ls_iterations: i32,
    pub ccd_iterations: i32,
    pub fixed_joints: Vec<String>,
    pub gimbal_joints: Vec<String>,
    pub gimbal_axis_roles: Option<ExplicitAxisRoles>,
    pub floor_friction: [f64; 3],
    pub backlash_rad: Option<f64>,
    pub backlash_dynamics: Option<Value>,
    pub multi_ccd: Option<bool>,
}

/// Verified immutable simulation scene (`scene.json` + MJCF + URDF + meshes + actuator parameters).
#[derive(Clone, Debug)]
pub struct Scene {
    pub joint_order: Vec<String>,
    pub simulation: SceneSimulationConfig,
    pub actuator_parameters: Value,
    files: BTreeMap<String, Vec<u8>>,
}

/// Verified frozen robot pose (`joint_positions_rad`, `root_position_m`, unit `root_orientation_wxyz`).
#[derive(Clone, Debug)]
pub struct InitialPose {
    pub joint_order: Vec<String>,
    pub home: Vec<f64>,
    pub xyz: [f64; 3],
    pub quat: [f64; 4],
}

fn resolve_backlash_pair(a: Option<f64>, b: Option<f64>) -> Result<Option<f64>> {
    let mut found = Vec::new();
    for (key, val) in [("body_joint_backlash_rad", a), ("backlash_rad", b)] {
        if let Some(v) = val {
            ensure!(
                v.is_finite() && v >= 0.0,
                "Scene simulation.{key} must be finite >= 0"
            );
            found.push(v);
        }
    }
    ensure!(
        found.len() < 2 || (found[0] - found[1]).abs() <= 1e-12,
        "Scene simulation declares conflicting body_joint_backlash_rad and backlash_rad"
    );
    Ok(found.first().copied())
}

fn is_valid_scene_id(s: &str) -> bool {
    let b = s.as_bytes();
    !b.is_empty()
        && matches!(b[0], b'a'..=b'z' | b'0'..=b'9')
        && b.iter()
            .all(|&c| matches!(c, b'a'..=b'z' | b'0'..=b'9' | b'.' | b'_' | b'-'))
}

fn validate_unique_names(names: Vec<String>, required: bool) -> Result<Vec<String>> {
    ensure!(
        !required || !names.is_empty(),
        "Scene joints require distinct nonempty names"
    );
    let mut seen = BTreeSet::new();
    for name in &names {
        ensure!(
            !name.is_empty() && name.trim() == name,
            "Scene joints require distinct nonempty names"
        );
        ensure!(
            seen.insert(name.as_str()),
            "Duplicate joint name in scene: {name:?}"
        );
    }
    Ok(names)
}

fn scan_scene_dir(root: &Path, dir: &Path, files: &mut BTreeSet<String>) -> Result<()> {
    for entry in fs::read_dir(dir).with_context(|| format!("read_dir {}", dir.display()))? {
        let path = entry?.path();
        let ft = fs::symlink_metadata(&path)?.file_type();
        ensure!(
            !ft.is_symlink() && (ft.is_file() || ft.is_dir()),
            "Scene directory forbids symlinks and special files: {}",
            path.display()
        );
        if ft.is_dir() {
            scan_scene_dir(root, &path, files)?;
        } else {
            let rel = path
                .strip_prefix(root)
                .context("strip scene root")?
                .to_str()
                .context("scene filename must be UTF-8")?
                .replace('\\', "/");
            files.insert(rel);
        }
    }
    Ok(())
}

/// Reads and cryptographically verifies a release `scene.json` and its full asset closure.
pub fn read_scene(path: impl AsRef<Path>, expected_sha256: &str) -> Result<Scene> {
    let path = path.as_ref();
    ensure!(
        path.file_name().and_then(|n| n.to_str()) == Some(MANIFEST_NAME),
        "Scene manifest must use the canonical path: scene.json"
    );
    let root = path
        .parent()
        .context("Scene manifest missing parent directory")?;
    let parent_ft = fs::symlink_metadata(root)?.file_type();
    ensure!(
        !parent_ft.is_symlink() && parent_ft.is_dir(),
        "Scene manifest parent must be a real directory"
    );
    let manifest_bytes = read_regular_nofollow(path, MAX_SCENE_FILE_BYTES)?;
    ensure!(
        sha256_hex(&manifest_bytes) == expected_sha256,
        "Scene asset digest mismatch: {MANIFEST_NAME}"
    );
    let record: SceneManifestDto =
        serde_json::from_slice(&manifest_bytes).context("parse scene.json manifest")?;
    ensure!(
        record.schema_version == 1,
        "Invalid scene manifest schema_version"
    );
    ensure!(
        is_valid_scene_id(&record.id),
        "Invalid scene manifest id: {:?}",
        record.id
    );
    ensure!(!record.source.is_empty(), "Invalid scene manifest source");

    let sim = record.simulation;
    let joint_order = validate_unique_names(record.joint_order, true)?;
    let fixed_joints = validate_unique_names(sim.fixed_joints, false)?;
    let gimbal_joints = match sim.gimbal_joints {
        Some(v) => validate_unique_names(v, true)?,
        None => Vec::new(),
    };
    let mut all_joints = BTreeSet::new();
    for name in joint_order
        .iter()
        .chain(&fixed_joints)
        .chain(&gimbal_joints)
    {
        ensure!(
            all_joints.insert(name.as_str()),
            "Scene joints overlap across joint_order/fixed_joints/gimbal_joints"
        );
    }
    ensure!(
        gimbal_joints.len() <= SIM_MAX_GIMBAL_AXES,
        "Scene gimbal_joints exceeds SIM_MAX_GIMBAL_AXES"
    );
    ensure!(
        sim.physics_dt.is_finite() && sim.physics_dt > 0.0,
        "Invalid scene physics_dt"
    );
    ensure!(sim.decimation > 0, "Invalid scene decimation");
    let integrator = match sim.integrator.as_str() {
        "euler" => Integrator::Euler,
        "implicitfast" => Integrator::ImplicitFast,
        other => bail!("Invalid scene integrator: {other:?}"),
    };
    let iterations = i32::try_from(sim.iterations).context("Invalid scene iterations")?;
    let ls_iterations = i32::try_from(sim.ls_iterations).context("Invalid scene ls_iterations")?;
    let ccd_iterations =
        i32::try_from(sim.ccd_iterations).context("Invalid scene ccd_iterations")?;
    ensure!(
        sim.floor_friction
            .iter()
            .all(|v| v.is_finite() && *v >= 0.0),
        "Invalid scene floor_friction"
    );
    let backlash_rad = resolve_backlash_pair(sim.body_joint_backlash_rad, sim.backlash_rad)?;

    let mut items = BTreeMap::new();
    for (asset, expected_path) in [
        (&record.assets.urdf, URDF_PATH),
        (&record.assets.mjcf, MJCF_PATH),
        (&record.assets.actuator_parameters, ACTUATOR_PARAMETERS_PATH),
    ] {
        ensure!(
            is_hex64(&asset.sha256),
            "Scene assets require a relative path and SHA-256"
        );
        ensure!(
            asset.path == expected_path,
            "Scene asset must use the canonical path: {expected_path}"
        );
        items.insert(asset.path.clone(), asset.sha256.clone());
    }

    let mut meshes = Vec::new();
    let mut mesh_basenames = BTreeSet::new();
    for (key, raw_list, dir_prefix, ext) in [
        (
            "visual_meshes",
            Some(&record.assets.visual_meshes),
            VISUAL_DIR,
            ".stl",
        ),
        (
            "collision_meshes",
            record.assets.collision_meshes.as_ref(),
            COLLISION_DIR,
            ".obj",
        ),
    ] {
        for entry in raw_list.into_iter().flatten() {
            ensure!(
                is_hex64(&entry.sha256),
                "Scene assets require a relative path and SHA-256"
            );
            let (parent, fname) = entry
                .path
                .rsplit_once('/')
                .with_context(|| format!("Invalid scene {key} path: {:?}", entry.path))?;
            ensure!(
                parent == dir_prefix && fname.ends_with(ext) && !fname.contains('\\'),
                "Invalid scene {key} path: {:?}",
                entry.path
            );
            ensure!(
                mesh_basenames.insert(fname.to_owned()),
                "Scene mesh basenames must be unique (duplicate: {fname:?})"
            );
            meshes.push(entry.path.clone());
            items.insert(entry.path.clone(), entry.sha256.clone());
        }
    }

    let mut actual_files = BTreeSet::new();
    scan_scene_dir(root, root, &mut actual_files)?;
    let mut expected_files: BTreeSet<String> = items.keys().cloned().collect();
    expected_files.insert(MANIFEST_NAME.to_owned());
    ensure!(
        actual_files == expected_files,
        "Scene directory does not match its manifest inventory"
    );

    let mut files = BTreeMap::new();
    for (member, digest) in &items {
        let data = read_regular_nofollow(&root.join(member), MAX_SCENE_FILE_BYTES)?;
        ensure!(
            sha256_hex(&data) == *digest,
            "Scene asset digest mismatch: {member}"
        );
        files.insert(member.clone(), data);
    }

    let declared_mesh_set: BTreeSet<String> = meshes.into_iter().collect();
    let mut referenced = mjcf_meshes(&files[MJCF_PATH])?;
    referenced.extend(urdf_meshes(&files[URDF_PATH])?);
    ensure!(
        declared_mesh_set == referenced,
        "Scene mesh inventory does not match the MJCF and URDF"
    );

    let actuator_parameters: Value = serde_json::from_slice(&files[ACTUATOR_PARAMETERS_PATH])
        .context("Invalid scene actuator parameters")?;
    ensure!(
        actuator_parameters.is_object(),
        "Invalid scene actuator parameters"
    );
    files.insert(MANIFEST_NAME.to_owned(), manifest_bytes);

    Ok(Scene {
        joint_order,
        simulation: SceneSimulationConfig {
            physics_dt: sim.physics_dt,
            decimation: sim.decimation as usize,
            integrator,
            iterations,
            ls_iterations,
            ccd_iterations,
            fixed_joints,
            gimbal_joints,
            gimbal_axis_roles: sim.gimbal_axis_roles,
            floor_friction: sim.floor_friction,
            backlash_rad,
            backlash_dynamics: sim.backlash_dynamics,
            multi_ccd: sim.multi_ccd,
        },
        actuator_parameters,
        files,
    })
}

impl Scene {
    /// Returns the already-verified raw `mjcf/robot.xml` bytes stored in memory.
    pub fn mjcf_bytes(&self) -> &[u8] {
        &self.files[MJCF_PATH]
    }

    /// Returns the already-verified raw `scene.json` bytes stored in memory.
    pub fn manifest_bytes(&self) -> &[u8] {
        &self.files[MANIFEST_NAME]
    }

    /// Builds the robot `MjSpec` placed on the flat reference plane (matches `Scene.spec()`).
    pub fn build_spec(&self, runtime: &MujocoRuntime, enable_gimbal: bool) -> Result<MjSpec> {
        let mut spec = self.build_spec_unpruned(runtime, enable_gimbal, true)?;
        self.prune_fixed_joints(&mut spec, enable_gimbal)?;
        Ok(spec)
    }

    /// Builds the robot `MjSpec` before deleting fixed/unused joints.
    pub(crate) fn build_spec_unpruned(
        &self,
        runtime: &MujocoRuntime,
        enable_gimbal: bool,
        add_floor: bool,
    ) -> Result<MjSpec> {
        let mut meshes = BTreeMap::new();
        for (member, data) in &self.files {
            if let Some((parent, base)) = member.rsplit_once('/')
                && (parent == VISUAL_DIR || parent == COLLISION_DIR)
            {
                meshes.insert(base.to_owned(), data.clone());
            }
        }
        let mjcf_xml = std::str::from_utf8(&self.files[MJCF_PATH])
            .context("Scene MJCF must be valid UTF-8")?;
        let mut spec = MjSpec::from_xml_string(runtime, mjcf_xml, Some(&meshes))?;

        let mut hinges = BTreeSet::new();
        for j in spec.joints() {
            if spec.joint_attrs(j)?.jnt_type == JointType::Hinge as i32 {
                hinges.insert(spec.element_name(spec.joint_element(j)?)?);
            }
        }
        let expected_hinges: BTreeSet<String> = self
            .joint_order
            .iter()
            .chain(&self.simulation.fixed_joints)
            .chain(&self.simulation.gimbal_joints)
            .cloned()
            .collect();
        ensure!(
            hinges == expected_hinges,
            "Scene joint layout does not match the MJCF"
        );
        ensure!(
            !enable_gimbal || !self.simulation.gimbal_joints.is_empty(),
            "The scene has no declared gimbal joints"
        );

        for geom in spec.geoms() {
            let mut attrs = spec.geom_attrs(geom)?;
            if attrs.contype != 0 || attrs.conaffinity != 0 {
                attrs.contype = 2;
                attrs.conaffinity = 1;
                spec.set_geom_attrs(geom, &attrs)?;
            }
        }
        if add_floor {
            let wb = spec.worldbody()?;
            let floor = spec.add_geom(wb)?;
            spec.set_element_name(spec.geom_element(floor)?, "floor")?;
            let mut fattrs = spec.geom_attrs(floor)?;
            fattrs.geom_type = GeomType::Plane as i32;
            fattrs.size = [0.0, 0.0, 0.05];
            fattrs.friction = self.simulation.floor_friction;
            fattrs.contype = 1;
            fattrs.conaffinity = 2;
            spec.set_geom_attrs(floor, &fattrs)?;
        }

        let mut opt = spec.option();
        let [gx, gy, gz] = opt.gravity;
        ensure!(
            gx == 0.0 && gy == 0.0 && gz.is_finite() && gz < 0.0,
            "Simulation requires vertical downward gravity"
        );
        opt.timestep = self.simulation.physics_dt;
        opt.integrator = self.simulation.integrator as i32;
        opt.iterations = self.simulation.iterations;
        opt.ls_iterations = self.simulation.ls_iterations;
        opt.ccd_iterations = self.simulation.ccd_iterations;
        if let Some(multi_ccd) = self.simulation.multi_ccd {
            if multi_ccd {
                opt.disableflags &= !disable_bit::MULTICCD;
            } else {
                opt.disableflags |= disable_bit::MULTICCD;
            }
        }
        spec.set_option(&opt);
        Ok(spec)
    }

    /// Removes declared fixed joints (and gimbal joints when disabled) right before compile/attach.
    pub(crate) fn prune_fixed_joints(&self, spec: &mut MjSpec, enable_gimbal: bool) -> Result<()> {
        let iter = self.simulation.fixed_joints.iter().chain(
            if enable_gimbal {
                &[][..]
            } else {
                &self.simulation.gimbal_joints[..]
            }
            .iter(),
        );
        for name in iter {
            let j = spec
                .find_joint(name)
                .with_context(|| format!("Scene joint missing from MJCF: {name}"))?;
            let elem = spec.joint_element(j)?;
            spec.delete_element(elem)?;
        }
        Ok(())
    }

    pub fn physics_grid(&self, period_ns: u64) -> Result<(u64, usize)> {
        let (ts, sub, _) = resolve_physics_grid(
            self.simulation.physics_dt,
            self.simulation.decimation,
            Some(period_ns),
        )?;
        Ok((ts, sub))
    }
}

/// Validates and normalizes root translation and quaternion `[w, x, y, z]`.
pub fn normalize_root_pose(xyz: [f64; 3], quat: [f64; 4]) -> Result<([f64; 3], [f64; 4])> {
    let norm =
        (quat[0] * quat[0] + quat[1] * quat[1] + quat[2] * quat[2] + quat[3] * quat[3]).sqrt();
    ensure!(
        xyz.iter().all(|v| v.is_finite())
            && quat.iter().all(|v| v.is_finite())
            && norm.is_finite()
            && norm > 0.0,
        "An initial pose requires a finite translation and nonzero quaternion"
    );
    Ok((
        xyz,
        [
            quat[0] / norm,
            quat[1] / norm,
            quat[2] / norm,
            quat[3] / norm,
        ],
    ))
}

/// Loads and verifies a canonical frozen robot pose JSON against `digest` and `joints`.
pub fn load_initial_pose(
    path: impl AsRef<Path>,
    digest: &str,
    joints: &[String],
) -> Result<InitialPose> {
    let raw = read_regular_nofollow(path.as_ref(), MAX_SCENE_FILE_BYTES)?;
    ensure!(
        sha256_hex(&raw) == digest,
        "The simulation initial pose input SHA-256 differs from the Profile"
    );
    let dto: InitialPoseDto = serde_json::from_slice(&raw).context("Invalid frozen pose JSON")?;
    ensure!(
        dto.joint_positions_rad.len() == joints.len()
            && joints
                .iter()
                .all(|j| dto.joint_positions_rad.contains_key(j)),
        "A frozen pose must define the complete scene body"
    );
    let mut home = Vec::with_capacity(joints.len());
    for name in joints {
        let v = dto.joint_positions_rad[name];
        ensure!(
            v.is_finite(),
            "A frozen pose requires numeric joint positions"
        );
        home.push(v);
    }
    let (xyz, quat) = normalize_root_pose(dto.root_position_m, dto.root_orientation_wxyz)?;
    Ok(InitialPose {
        joint_order: joints.to_vec(),
        home,
        xyz,
        quat,
    })
}

// --- XML Mesh Inventory & Mode Contact Projection ---

fn posix_normpath(raw: &str) -> String {
    let mut stack: Vec<&str> = Vec::new();
    for seg in raw.split('/') {
        match seg {
            "" | "." => {}
            ".." => {
                if stack.last().is_some_and(|&top| top != "..") {
                    stack.pop();
                } else {
                    stack.push("..");
                }
            }
            other => stack.push(other),
        }
    }
    if stack.is_empty() {
        ".".to_owned()
    } else {
        stack.join("/")
    }
}

/// Extracts and validates the exact set of mesh paths referenced in `mjcf/robot.xml`.
pub fn mjcf_meshes(mjcf: &[u8]) -> Result<BTreeSet<String>> {
    let xml = std::str::from_utf8(mjcf).context("Scene MJCF must be valid UTF-8")?;
    let doc = roxmltree::Document::parse(xml).context("Invalid scene MJCF XML")?;
    let root = doc.root_element();
    ensure!(
        root.tag_name().name() == "mujoco",
        "Invalid scene MJCF root"
    );

    let declared_meshes: Vec<_> = root
        .children()
        .filter(|n| n.is_element() && n.tag_name().name() == "asset")
        .flat_map(|asset| {
            asset
                .children()
                .filter(|n| n.is_element() && n.tag_name().name() == "mesh")
                .map(|m| m.id())
        })
        .collect();
    let external_nodes: Vec<_> = doc
        .descendants()
        .filter(|n| {
            n.is_element() && (n.attribute("file").is_some() || n.tag_name().name() == "include")
        })
        .map(|n| n.id())
        .collect();
    ensure!(
        !declared_meshes.is_empty() && external_nodes == declared_meshes,
        "Scene MJCF requires external files to be declared meshes"
    );

    let directory = root
        .children()
        .find(|n| n.is_element() && n.tag_name().name() == "compiler")
        .and_then(|c| c.attribute("meshdir").or_else(|| c.attribute("assetdir")))
        .unwrap_or("");
    ensure!(
        !directory.contains('\\') && !directory.starts_with('/'),
        "Scene MJCF meshdir must be a relative POSIX path"
    );

    let mut members = BTreeSet::new();
    for node_id in declared_meshes {
        let file = doc
            .get_node(node_id)
            .context("missing mesh node")?
            .attribute("file")
            .context("Scene MJCF mesh missing file attribute")?;
        ensure!(
            !file.contains('\\') && !file.starts_with('/'),
            "Scene MJCF mesh paths must be relative POSIX paths"
        );
        let joined = if directory.is_empty() {
            format!("mjcf/{file}")
        } else {
            format!("mjcf/{directory}/{file}")
        };
        let norm = posix_normpath(&joined);
        ensure!(
            members.insert(norm.clone()),
            "Scene MJCF requires distinct mesh files (duplicate: {norm})"
        );
    }
    Ok(members)
}

/// Extracts and validates the exact set of visual mesh paths referenced in `urdf/robot.urdf`.
pub fn urdf_meshes(urdf: &[u8]) -> Result<BTreeSet<String>> {
    let xml = std::str::from_utf8(urdf).context("Scene URDF must be valid UTF-8")?;
    let doc = roxmltree::Document::parse(xml).context("Invalid scene URDF XML")?;
    ensure!(
        doc.root_element().tag_name().name() == "robot",
        "Invalid scene URDF root"
    );

    let mut names = BTreeSet::new();
    for node in doc
        .descendants()
        .filter(|n| n.is_element() && n.tag_name().name() == "mesh")
    {
        let file = node
            .attribute("filename")
            .context("Scene URDF mesh has no filename")?;
        let fname = file.rsplit('/').next().unwrap_or("");
        let member = format!("{VISUAL_DIR}/{fname}");
        ensure!(
            file == format!("../{member}") && !fname.contains('\\') && !fname.is_empty(),
            "Scene URDF requires relative visual mesh paths: {file:?}"
        );
        names.insert(member);
    }
    Ok(names)
}
