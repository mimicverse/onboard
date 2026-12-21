// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Layer-2a scene context parsing, authoritative MuJoCo joint-limit compilation,
//! resolved topology & limits builders, and canonical SHA-256 config digests.

use std::{
    collections::{BTreeMap, BTreeSet},
    env, fs,
    path::{Path, PathBuf},
};

use anyhow::{Context, Result, bail, ensure};
use onboard_sim_engine::{
    Scene,
    contracts::{
        CANONICAL_HAL_GIMBAL_AXES, ExplicitAxisRoles, MIN_CONTROL_PERIOD_NS, infer_head_axis_roles,
        is_valid_hex64, resolve_physics_grid, sha256_hex,
    },
};
use onboard_sim_mujoco::MjModel;
use serde_json::{Map, Value, json};

use crate::contracts::{
    ResolvedHeadConfig, canonical_json_sha256_domain, extract_model_joint_limits,
    parse_mjcf_xml_metadata, parse_mjcf_xml_metadata_str, resolve_explicit_range_rad,
    resolve_head_config_value,
};

/// Single-parse bundle of `scene.json` + MJCF discovery metadata + compiled model joint ranges.
#[derive(Clone, Debug, Default)]
pub struct SceneContext {
    pub path: Option<PathBuf>,
    pub doc: Option<Map<String, Value>>,
    pub sha256_hex: Option<String>,
    pub geom_names: Vec<String>,
    pub declared_joints: BTreeSet<String>,
    pub explicitly_unlimited: BTreeSet<String>,
    pub joint_ranges: Option<BTreeMap<String, (f64, f64)>>,
    pub unranged_joints: BTreeSet<String>,
    pub has_head_roll: bool,
    pub has_head_camera: bool,
}

impl SceneContext {
    /// Builds [`SceneContext`] directly from an already-verified [`Scene`] in memory (0 extra disk reads).
    pub fn from_verified_scene(path: PathBuf, scene: &Scene) -> Self {
        let raw_bytes = scene.manifest_bytes();
        let scene_sha = sha256_hex(raw_bytes);
        let doc = serde_json::from_slice::<Value>(raw_bytes)
            .ok()
            .and_then(|v| v.as_object().cloned());
        let meta = std::str::from_utf8(scene.mjcf_bytes())
            .map(parse_mjcf_xml_metadata_str)
            .unwrap_or_default();
        Self {
            path: Some(path),
            doc,
            sha256_hex: Some(scene_sha),
            geom_names: meta.geom_names,
            declared_joints: meta.declared_joints,
            explicitly_unlimited: meta.explicitly_unlimited,
            joint_ranges: None,
            unranged_joints: BTreeSet::new(),
            has_head_roll: meta.has_head_roll,
            has_head_camera: meta.has_head_camera,
        }
    }

    /// Extracts authoritative joint limits from an already-compiled `MjModel` (zero recompile).
    pub fn populate_joint_limits_from_model(&mut self, model: &MjModel) -> Result<()> {
        let ranges = extract_model_joint_limits(model, &self.explicitly_unlimited)?;
        self.unranged_joints = self
            .declared_joints
            .iter()
            .filter(|j| !ranges.contains_key(*j))
            .cloned()
            .collect();
        self.joint_ranges = Some(ranges);
        Ok(())
    }
}

/// Normalizes a path lexically without dereferencing symlinks.
pub fn absolute_no_follow(path: &Path) -> PathBuf {
    if path.is_absolute() {
        path.to_path_buf()
    } else if let Ok(cwd) = env::current_dir() {
        cwd.join(path)
    } else {
        path.to_path_buf()
    }
}

/// Resolves a path cleanly (`canonicalize` if it exists, else absolute lexical path).
pub fn resolve_existing_or_abs(path: &Path) -> PathBuf {
    fs::canonicalize(path).unwrap_or_else(|_| absolute_no_follow(path))
}

fn resolve_rel_path(raw: &str, base_dir: Option<&Path>) -> PathBuf {
    let p = PathBuf::from(raw);
    if !p.is_absolute()
        && let Some(base) = base_dir
    {
        return base.join(p);
    }
    p
}

/// Reads `scene.json` and lightweight MJCF XML discovery metadata without compiling MuJoCo.
pub fn load_scene_context(
    mujoco_doc: Option<&Map<String, Value>>,
    base_dir: Option<&Path>,
) -> Result<SceneContext> {
    let Some(raw_scene) = mujoco_doc
        .and_then(|d| d.get("scene_path"))
        .and_then(Value::as_str)
        .map(str::trim)
        .filter(|s| !s.is_empty())
    else {
        return Ok(SceneContext::default());
    };
    let sp = resolve_rel_path(raw_scene, base_dir);
    if !sp.is_file() {
        return Ok(SceneContext::default());
    }
    let Ok(raw_bytes) = fs::read(&sp) else {
        return Ok(SceneContext::default());
    };
    let scene_sha = sha256_hex(&raw_bytes);
    let Ok(Value::Object(loaded)) = serde_json::from_slice::<Value>(&raw_bytes) else {
        return Ok(SceneContext {
            path: Some(sp),
            sha256_hex: Some(scene_sha),
            ..SceneContext::default()
        });
    };
    let mjcf_rel = match loaded
        .get("assets")
        .and_then(Value::as_object)
        .and_then(|a| a.get("mjcf"))
    {
        Some(Value::Object(obj)) => obj.get("path").and_then(Value::as_str),
        Some(Value::String(s)) => Some(s.as_str()),
        _ => None,
    };
    let meta = match mjcf_rel.filter(|s| !s.is_empty()) {
        Some(rel_str) => {
            let scene_dir = sp.parent().unwrap_or_else(|| Path::new("."));
            let xml_path = resolve_existing_or_abs(&scene_dir.join(rel_str));
            if xml_path.is_file() {
                parse_mjcf_xml_metadata(&xml_path)
            } else {
                Default::default()
            }
        }
        None => Default::default(),
    };
    Ok(SceneContext {
        path: Some(sp),
        doc: Some(loaded),
        sha256_hex: Some(scene_sha),
        geom_names: meta.geom_names,
        declared_joints: meta.declared_joints,
        explicitly_unlimited: meta.explicitly_unlimited,
        joint_ranges: None,
        unranged_joints: BTreeSet::new(),
        has_head_roll: meta.has_head_roll,
        has_head_camera: meta.has_head_camera,
    })
}

/// Loads `simulation/inputs/head-actuators.json` if present under `repo_root`.
pub fn load_default_head_actuators(repo_root: &Path) -> Result<Option<Map<String, Value>>> {
    let head_path = repo_root
        .join("simulation")
        .join("inputs")
        .join("head-actuators.json");
    if !head_path.is_file() {
        return Ok(None);
    }
    let raw = fs::read(&head_path)
        .with_context(|| format!("read default head actuators {}", head_path.display()))?;
    let parsed: Value = serde_json::from_slice(&raw)
        .with_context(|| format!("parse default head actuators {}", head_path.display()))?;
    Ok(parsed.as_object().cloned())
}

/// Single-source head actuator resolution honoring `false`/`null`/`{}`, file paths, and inline dicts.
pub fn resolve_head_config(
    mujoco_doc: Option<&Map<String, Value>>,
    base_dir: Option<&Path>,
    default_head_doc: Option<&Map<String, Value>>,
) -> Result<ResolvedHeadConfig> {
    resolve_head_config_value(mujoco_doc, base_dir, default_head_doc)
}

fn hash_explicit_file(
    candidate: Option<&Value>,
    base_dir: Option<&Path>,
    label: &str,
) -> Result<Option<String>> {
    let Some(val) = candidate.filter(|v| !v.is_null()) else {
        return Ok(None);
    };
    let raw = val
        .as_str()
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .with_context(|| format!("{label} must be a non-empty path string"))?;
    let p = resolve_rel_path(raw, base_dir);
    ensure!(
        p.is_file(),
        "explicit {label} file not found: {}",
        p.display()
    );
    let bytes = fs::read(&p).with_context(|| format!("read {label} at {}", p.display()))?;
    Ok(Some(sha256_hex(&bytes)))
}

fn verify_digest_override(
    override_hex: Option<&str>,
    computed: String,
    label: &str,
) -> Result<String> {
    let Some(ov) = override_hex else {
        return Ok(computed);
    };
    ensure!(
        is_valid_hex64(ov),
        "{label} override must be 64 non-zero lowercase hex characters"
    );
    ensure!(
        ov == computed,
        "{label} override ({ov}) disagrees with computed digest ({computed})"
    );
    Ok(computed)
}

/// Inputs to [`compute_real_config_digests`].
#[derive(Default)]
pub struct DigestInputs<'a> {
    pub joint_names: &'a [String],
    pub mujoco_config_path: Option<&'a Path>,
    pub mujoco_config_doc: Option<&'a Map<String, Value>>,
    pub head_doc: Option<&'a Map<String, Value>>,
    pub resolved_topology_path: Option<&'a Path>,
    pub resolved_limits_path: Option<&'a Path>,
    pub resolved_topology_sha256: Option<&'a str>,
    pub resolved_limits_sha256: Option<&'a str>,
    pub topology_override: Option<&'a str>,
    pub calibration_override: Option<&'a str>,
    pub resolved_limits_override: Option<&'a str>,
    pub scene_ctx: Option<&'a SceneContext>,
    pub effective_head_pair: Option<ResolvedHeadConfig>,
}

/// Computes real SHA-256 digests for `(topology, calibration, resolved_limits)`.
pub fn compute_real_config_digests(inputs: DigestInputs<'_>) -> Result<(String, String, String)> {
    let base_dir = inputs.mujoco_config_path.and_then(Path::parent);
    let empty_cfg = Map::new();
    let cfg = inputs.mujoco_config_doc.unwrap_or(&empty_cfg);
    let actuator = cfg
        .get("scenario")
        .and_then(Value::as_object)
        .and_then(|s| s.get("actuator"))
        .and_then(Value::as_object)
        .cloned()
        .unwrap_or_default();

    let (effective_head, head_sha) = match inputs.effective_head_pair {
        Some(pair) => pair,
        None => resolve_head_config(Some(cfg), base_dir, inputs.head_doc)?,
    };

    let scene_path_raw = cfg.get("scene_path");
    let cached_scene_sha = inputs.scene_ctx.and_then(|c| c.sha256_hex.as_deref());
    let scene_sha = if let Some(decl) = cfg
        .get("scene_sha256")
        .and_then(Value::as_str)
        .filter(|s| is_valid_hex64(s))
    {
        if let Some(sp_raw) = scene_path_raw
            .and_then(Value::as_str)
            .map(str::trim)
            .filter(|s| !s.is_empty())
        {
            let actual = match cached_scene_sha {
                Some(s) => Some(s.to_owned()),
                None => {
                    let sp = resolve_rel_path(sp_raw, base_dir);
                    sp.is_file()
                        .then(|| fs::read(&sp).ok().map(|b| sha256_hex(&b)))
                        .flatten()
                }
            };
            if let Some(act) = actual {
                ensure!(
                    act == decl,
                    "scene_path SHA-256 ({act}) differs from scene_sha256 ({decl})"
                );
            }
        }
        decl.to_owned()
    } else if scene_path_raw.is_some_and(|v| !v.is_null()) {
        match cached_scene_sha {
            Some(s) => s.to_owned(),
            None => hash_explicit_file(scene_path_raw, base_dir, "scene_path")?.unwrap_or_default(),
        }
    } else {
        String::new()
    };

    let resolved_topo_hash = match inputs.resolved_topology_sha256 {
        Some(pre) => Some(pre.to_owned()),
        None => inputs
            .resolved_topology_path
            .filter(|p| p.is_file())
            .map(|p| fs::read(p).map(|b| sha256_hex(&b)))
            .transpose()?,
    };
    let computed_topo = match resolved_topo_hash {
        Some(h) => h,
        None => match hash_explicit_file(cfg.get("topology_path"), base_dir, "topology_path")? {
            Some(h) => h,
            None => canonical_json_sha256_domain(
                "onboard-topology-v1",
                &json!({
                    "joint_names": inputs.joint_names,
                    "scene_path": cfg.get("scene_path").and_then(Value::as_str).unwrap_or(""),
                    "scene_sha256": scene_sha,
                }),
            )?,
        },
    };

    let head_json = effective_head
        .as_ref()
        .map(|m| Value::Object(m.clone()))
        .unwrap_or(Value::Null);
    let computed_cal =
        match hash_explicit_file(cfg.get("calibration_path"), base_dir, "calibration_path")? {
            Some(h) => h,
            None => canonical_json_sha256_domain(
                "onboard-calibration-v1",
                &json!({
                    "actuator": Value::Object(actuator.clone()),
                    "head": head_json,
                    "head_sha256": head_sha,
                    "scene_sha256": scene_sha,
                }),
            )?,
        };

    let limits_raw = cfg
        .get("resolved_limits_path")
        .filter(|v| !v.is_null())
        .or_else(|| cfg.get("limits_path").filter(|v| !v.is_null()));
    let mat_limits_hash = match inputs.resolved_limits_sha256 {
        Some(pre) => Some(pre.to_owned()),
        None => inputs
            .resolved_limits_path
            .filter(|p| p.is_file())
            .map(|p| fs::read(p).map(|b| sha256_hex(&b)))
            .transpose()?,
    };
    let computed_limits = match mat_limits_hash {
        Some(h) => h,
        None => match hash_explicit_file(limits_raw, base_dir, "resolved_limits_path")? {
            Some(h) => h,
            None => canonical_json_sha256_domain(
                "onboard-limits-v1",
                &json!({
                    "joint_names": inputs.joint_names,
                    "actuator": Value::Object(actuator),
                    "head": head_json,
                    "head_sha256": head_sha,
                    "scene_sha256": scene_sha,
                }),
            )?,
        },
    };

    Ok((
        verify_digest_override(inputs.topology_override, computed_topo, "topology_sha256")?,
        verify_digest_override(
            inputs.calibration_override,
            computed_cal,
            "calibration_sha256",
        )?,
        verify_digest_override(
            inputs.resolved_limits_override,
            computed_limits,
            "resolved_limits_sha256",
        )?,
    ))
}

/// Extracts `joint_order` from `scene.json`.
pub fn resolve_scene_joint_order(
    mujoco_doc: Option<&Map<String, Value>>,
    base_dir: Option<&Path>,
    scene_doc: Option<&Map<String, Value>>,
) -> Result<Vec<String>> {
    let owned_ctx;
    let loaded = match scene_doc {
        Some(d) => Some(d),
        None => {
            owned_ctx = load_scene_context(mujoco_doc, base_dir)?;
            owned_ctx.doc.as_ref()
        }
    };
    let Some(arr) = loaded
        .and_then(|d| d.get("joint_order"))
        .and_then(Value::as_array)
        .filter(|a| !a.is_empty())
    else {
        return Ok(Vec::new());
    };
    Ok(arr
        .iter()
        .filter_map(Value::as_str)
        .map(str::to_owned)
        .collect())
}

/// Resolves and cross-checks `period_ns` from `mujoco_doc` and `scene.json` physics grid.
pub fn resolve_effective_period_ns(
    mujoco_doc: Option<&Map<String, Value>>,
    base_dir: Option<&Path>,
    scene_doc: Option<&Map<String, Value>>,
) -> Result<Option<u64>> {
    let Some(cfg) = mujoco_doc else {
        return Ok(None);
    };
    let explicit_period = match cfg.get("period_ns").filter(|v| !v.is_null()) {
        Some(raw) => {
            let v = raw
                .as_u64()
                .filter(|&p| p >= MIN_CONTROL_PERIOD_NS)
                .with_context(|| {
                    format!(
                        "mujoco config period_ns must be an int >= {MIN_CONTROL_PERIOD_NS}, got {raw}"
                    )
                })?;
            Some(v)
        }
        None => None,
    };
    let owned_ctx;
    let loaded = match scene_doc {
        Some(d) => Some(d),
        None => {
            owned_ctx = load_scene_context(Some(cfg), base_dir)?;
            owned_ctx.doc.as_ref()
        }
    };
    let sim_meta = loaded
        .and_then(|d| d.get("simulation"))
        .and_then(Value::as_object);
    let scene_period = if let Some(sm) = sim_meta
        && (sm.contains_key("physics_dt") || sm.contains_key("decimation"))
    {
        let dt = sm.get("physics_dt").and_then(Value::as_f64).context(
            "simulation.physics_dt must be numeric when scene simulation timing is declared",
        )?;
        let dec = sm
            .get("decimation")
            .and_then(Value::as_u64)
            .and_then(|v| usize::try_from(v).ok())
            .context("simulation.decimation must be a positive integer when scene simulation timing is declared")?;
        let (_, _, eff) = resolve_physics_grid(dt, dec, None)?;
        Some(eff)
    } else {
        None
    };

    if let (Some(ep), Some(sp)) = (explicit_period, scene_period) {
        ensure!(
            ep == sp,
            "mujoco config period_ns ({ep}) conflicts with scene physics_dt*decimation ({sp})"
        );
    }
    Ok(explicit_period.or(scene_period))
}

/// Bundled inputs to [`build_resolved_topology`].
pub struct TopologyBuildRequest<'a> {
    pub mujoco_doc: Option<&'a Map<String, Value>>,
    pub fallback_joint_names: &'a [String],
    pub repo_root: &'a Path,
    pub period_ns: Option<u64>,
    pub base_dir: Option<&'a Path>,
    pub scene_ctx: Option<&'a SceneContext>,
    pub head_cfg: Option<&'a Map<String, Value>>,
    pub head_cfg_provided: bool,
}

/// Builds `resolved-topology.json` from compiled MuJoCo joint limits and head config.
pub fn build_resolved_topology(
    req: TopologyBuildRequest<'_>,
) -> Result<Option<Map<String, Value>>> {
    let TopologyBuildRequest {
        mujoco_doc,
        fallback_joint_names,
        repo_root,
        period_ns,
        base_dir,
        scene_ctx,
        head_cfg,
        head_cfg_provided,
    } = req;
    let owned_ctx;
    let ctx = match scene_ctx {
        Some(c) => c,
        None => {
            owned_ctx = load_scene_context(mujoco_doc, base_dir)?;
            &owned_ctx
        }
    };
    let empty_scene = Map::new();
    let scene_doc = ctx.doc.as_ref().unwrap_or(&empty_scene);
    let has_mjcf = scene_doc
        .get("assets")
        .and_then(Value::as_object)
        .and_then(|a| a.get("mjcf"))
        .is_some_and(|v| match v {
            Value::String(s) => !s.is_empty(),
            Value::Object(m) => !m.is_empty(),
            _ => false,
        });
    if has_mjcf && ctx.joint_ranges.is_none() {
        bail!("MJCF joint limits require MuJoCo compilation; XML fallback is forbidden");
    }
    let empty_ranges = BTreeMap::new();
    let mjcf_ranges = ctx.joint_ranges.as_ref().unwrap_or(&empty_ranges);

    let body_names: Vec<String> = match scene_doc
        .get("joint_order")
        .and_then(Value::as_array)
        .filter(|a| !a.is_empty())
    {
        Some(arr) => arr
            .iter()
            .filter_map(Value::as_str)
            .map(str::to_owned)
            .collect(),
        None => fallback_joint_names.to_vec(),
    };
    if body_names.is_empty() {
        return Ok(None);
    }

    let eff_period_ns = match period_ns {
        Some(p) => Some(p),
        None => resolve_effective_period_ns(mujoco_doc, base_dir, Some(scene_doc))?,
    };
    let control_hz: u64 = match eff_period_ns {
        Some(p) if p > 0 => ((1_000_000_000.0 / (p as f64)).round() as u64).max(1),
        _ => 50,
    };

    let mut joints: Vec<Value> = Vec::with_capacity(body_names.len() + 3);
    for (idx, name) in body_names.iter().enumerate() {
        ensure!(
            !ctx.unranged_joints.contains(name),
            "Body joint {name:?} in MJCF has no valid limit range and is not declared limited='false'"
        );
        let mut entry = Map::new();
        entry.insert("name".to_owned(), json!(name));
        entry.insert("domain".to_owned(), json!("body"));
        entry.insert("assembly_index".to_owned(), json!(idx));
        if let Some(&(lo, hi)) = mjcf_ranges.get(name) {
            entry.insert("min_rad".to_owned(), json!(lo));
            entry.insert("max_rad".to_owned(), json!(hi));
        }
        joints.push(Value::Object(entry));
    }

    let owned_head;
    let effective_head: Option<&Map<String, Value>> = if head_cfg_provided {
        head_cfg
    } else {
        let def_head = load_default_head_actuators(repo_root)?;
        owned_head = resolve_head_config(mujoco_doc, base_dir, def_head.as_ref())?.0;
        owned_head.as_ref()
    };
    let sim_meta = scene_doc.get("simulation").and_then(Value::as_object);
    let gimbal_names: Vec<String> = if effective_head.is_some()
        && let Some(arr) = sim_meta
            .and_then(|s| s.get("gimbal_joints"))
            .and_then(Value::as_array)
            .filter(|a| !a.is_empty())
    {
        arr.iter()
            .filter_map(Value::as_str)
            .map(str::to_owned)
            .collect()
    } else {
        Vec::new()
    };

    let explicit_roles_val = sim_meta
        .and_then(|s| s.get("gimbal_axis_roles"))
        .filter(|v| !v.is_null())
        .or_else(|| {
            effective_head
                .and_then(|h| h.get("axis_roles"))
                .filter(|v| !v.is_null())
        });
    let explicit_roles = match explicit_roles_val {
        Some(v) => ExplicitAxisRoles::from_json(v)?,
        None => None,
    };
    let gimbal_roles = infer_head_axis_roles(&gimbal_names, explicit_roles.as_ref(), true)?;

    for (g_offset, (gname, role)) in gimbal_names.iter().zip(&gimbal_roles).enumerate() {
        let slot = CANONICAL_HAL_GIMBAL_AXES
            .iter()
            .position(|&a| a == role.as_str())
            .with_context(|| format!("Unknown gimbal axis role: {role:?}"))?;
        let explicit_rng = effective_head
            .and_then(|h| h.get(role.as_str()))
            .and_then(Value::as_object)
            .and_then(|ax| resolve_explicit_range_rad(ax.get("range_rad")));
        let mjcf_rng = mjcf_ranges.get(gname).copied();
        let (lo, hi) = match (explicit_rng, mjcf_rng) {
            (Some([elo, ehi]), Some((mlo, mhi))) => {
                let lo = elo.max(mlo);
                let hi = ehi.min(mhi);
                ensure!(
                    lo < hi,
                    "Gimbal axis {gname:?} explicit range conflicts with MJCF limits"
                );
                (lo, hi)
            }
            (Some([elo, ehi]), None) => (elo, ehi),
            (None, Some(r)) => r,
            (None, None) => {
                bail!("Missing verified joint limit range for gimbal axis {gname:?}");
            }
        };
        let mut g_entry = Map::new();
        g_entry.insert("name".to_owned(), json!(gname));
        g_entry.insert("domain".to_owned(), json!("gimbal"));
        g_entry.insert(
            "assembly_index".to_owned(),
            json!(body_names.len() + g_offset),
        );
        g_entry.insert("role".to_owned(), json!(role));
        g_entry.insert("slot".to_owned(), json!(slot));
        g_entry.insert("min_rad".to_owned(), json!(lo));
        g_entry.insert("max_rad".to_owned(), json!(hi));
        joints.push(Value::Object(g_entry));
    }

    let mut out = Map::new();
    out.insert("schema_version".to_owned(), json!(1));
    out.insert("control_hz".to_owned(), json!(control_hz));
    out.insert("total_joints".to_owned(), json!(joints.len()));
    out.insert("body_joints_count".to_owned(), json!(body_names.len()));
    out.insert("gimbal_joints_count".to_owned(), json!(gimbal_names.len()));
    out.insert("joints".to_owned(), Value::Array(joints));
    if let Some(sha) = mujoco_doc
        .and_then(|d| d.get("scene_sha256"))
        .and_then(Value::as_str)
        .filter(|s| is_valid_hex64(s))
    {
        out.insert("scene_sha256".to_owned(), json!(sha));
    }
    Ok(Some(out))
}

fn round_6(v: f64) -> f64 {
    (v * 1_000_000.0).round() / 1_000_000.0
}

/// Builds `resolved-limits.json` from `resolved-topology.json`.
pub fn build_resolved_limits(topo_doc: Option<&Map<String, Value>>) -> Option<Map<String, Value>> {
    let joints = topo_doc?.get("joints")?.as_array()?;
    let mut body_joints = Vec::new();
    let mut gimbal = Map::new();

    for item in joints {
        let Some(entry) = item.as_object() else {
            continue;
        };
        let Some(lo) = entry.get("min_rad").and_then(Value::as_f64) else {
            continue;
        };
        let Some(hi) = entry.get("max_rad").and_then(Value::as_f64) else {
            continue;
        };
        if !(lo.is_finite() && hi.is_finite() && lo < hi) {
            continue;
        }
        match entry.get("domain").and_then(Value::as_str) {
            Some("body") => {
                if let (Some(name), Some(idx)) = (
                    entry.get("name").and_then(Value::as_str),
                    entry.get("assembly_index").and_then(Value::as_u64),
                ) {
                    body_joints.push(json!({
                        "joint": name,
                        "assembly_index": idx,
                        "min_rad": lo,
                        "max_rad": hi,
                    }));
                }
            }
            Some("gimbal") => {
                if let Some(role) = entry
                    .get("role")
                    .and_then(Value::as_str)
                    .filter(|s| !s.is_empty())
                {
                    gimbal.insert(
                        format!("{role}_deg"),
                        json!([round_6(lo.to_degrees()), round_6(hi.to_degrees())]),
                    );
                }
            }
            _ => {}
        }
    }
    if body_joints.is_empty() {
        return None;
    }
    let mut out = Map::new();
    out.insert("schema_version".to_owned(), json!(1));
    out.insert("body_joints".to_owned(), Value::Array(body_joints));
    if !gimbal.is_empty() {
        out.insert("gimbal".to_owned(), Value::Object(gimbal));
    }
    Some(out)
}
