// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Layer-0 launcher contracts, cryptographic digest helpers, timing budget policy,
//! `roxmltree` MJCF discovery metadata, and in-process MuJoCo 4.0.1 joint-limit compilation.

use std::{
    collections::{BTreeMap, BTreeSet},
    fs,
    path::{Component, Path, PathBuf},
};

use anyhow::{Context, Result, bail, ensure};
use onboard_hardware_sdk::release::encode_platform_digest_preimage;
use onboard_sim_engine::contracts::{
    DEFAULT_CAMERA_NAME, DEFAULT_CONTROL_PERIOD_NS, canonical_json_sha256, is_valid_hex64,
    read_regular_nofollow, resolve_mjmodel_joint_limit_rad, sha256_hex,
    verify_file_sha256_nofollow,
};
use onboard_sim_mujoco::{JointType, MjModel, ObjType};
use serde_json::{Map, Value, json};
use sha2::{Digest, Sha256};

// --- Socket & Policy Constants ---

pub const SOCKET_HAL_RT: &str = "hal-rt.sock";
pub const SOCKET_HAL_MEDIA: &str = "hal-media.sock";
pub const SOCKET_SIM_WORLD: &str = "sim-world.sock";
pub const SOCKET_POSE: &str = "pose.sock";
pub const SOCKET_CONTROL: &str = "control.sock";
pub const SOCKET_RELAY: &str = "relay.sock";
pub const SOCKET_AGENT: &str = "agent.sock";

pub const MIN_ADOPT_MARGIN_NS: u64 = 1_000_000;
pub const ADOPT_MARGIN_RATIO: f64 = 0.05;
pub const MIN_ADOPT_BUDGET_NS: u64 = 1_000_000;
pub const MIN_INFERENCE_BUDGET_NS: u64 = 500_000;
pub const INFERENCE_TO_ADOPT_RATIO: f64 = 0.75;

pub const MAX_SKILL_MEMBER_BYTES: u64 = 256 * 1024 * 1024;
pub const MAX_MANIFEST_JSON_BYTES: u64 = 16 * 1024 * 1024;

pub const FALLBACK_INITIAL_POSE_FILENAMES: &[&str] = &[
    "initial-pose.json",
    "home.json",
    "default.json",
    "bipedal-home.json",
];

/// Default sandbox actuator configuration used only when a scene omits `default_actuator`.
pub fn default_sandbox_actuator() -> Value {
    json!({
        "d_period_seconds": 0.01,
        "deadzone_counts": 0,
        "kd_gain": 160.0,
        "kp_gain": 48.0,
        "startup_pwm_counts": 0,
        "vin": 8.2,
    })
}

/// Default head camera mount used only when a scene has `head_roll_link` and no camera.
pub fn default_head_camera_mount() -> Value {
    json!({
        "name": "head_camera",
        "parent_body": "head_roll_link",
        "position_m": [0.0, 0.02, 0.04],
        "xyaxes": [-1.0, 0.0, 0.0, 0.0, 1.0, 0.0],
        "vertical_fov_deg": 62.0,
    })
}

/// Returns the current Linux effective UID via safe `onboard_sim_mujoco::current_uid`.
pub fn current_uid() -> Result<u32> {
    Ok(onboard_sim_mujoco::current_uid())
}

/// Encodes arbitrary bytes as lowercase hexadecimal.
pub fn encode_hex(bytes: &[u8]) -> String {
    let mut out = String::with_capacity(bytes.len() * 2);
    for &b in bytes {
        use std::fmt::Write as _;
        let _ = write!(&mut out, "{b:02x}");
    }
    out
}

/// Decodes a non-zero 64-char lowercase hexadecimal SHA-256 string into `[u8; 32]`.
pub fn decode_hex32(hex: &str, label: &str) -> Result<[u8; 32]> {
    ensure!(
        is_valid_hex64(hex),
        "{label} must be 64 non-zero lowercase hex characters"
    );
    let bytes = hex.as_bytes();
    let mut out = [0u8; 32];
    for i in 0..32 {
        let hi = hex_nibble(bytes[i * 2])?;
        let lo = hex_nibble(bytes[i * 2 + 1])?;
        out[i] = (hi << 4) | lo;
    }
    Ok(out)
}

fn hex_nibble(b: u8) -> Result<u8> {
    match b {
        b'0'..=b'9' => Ok(b - b'0'),
        b'a'..=b'f' => Ok(b - b'a' + 10),
        _ => bail!("invalid lowercase hex byte: 0x{b:02x}"),
    }
}

/// Computes `SHA-256("<domain>:" || compact_sorted_json(payload))`.
pub fn canonical_json_sha256_domain(domain: &str, payload: &Value) -> Result<String> {
    let prefix = format!("{domain}:");
    canonical_json_sha256(prefix.as_bytes(), payload)
}

/// Computes the canonical v2 `ActiveRelease.platform_digest` matching `HWI::release`.
pub fn compute_platform_digest_v2(
    topology_sha256_hex: &str,
    calibration_sha256_hex: &str,
    resolved_limits_sha256_hex: &str,
    period_ns: u64,
) -> Result<[u8; 32]> {
    ensure!(period_ns > 0, "period_ns must be positive, got {period_ns}");
    let topo = decode_hex32(topology_sha256_hex, "topology_sha256")?;
    let cal = decode_hex32(calibration_sha256_hex, "calibration_sha256")?;
    let lim = decode_hex32(resolved_limits_sha256_hex, "resolved_limits_sha256")?;
    let preimage = encode_platform_digest_preimage(&topo, &cal, &lim, period_ns);
    let digest = Sha256::digest(preimage);
    let mut out = [0u8; 32];
    out.copy_from_slice(&digest);
    Ok(out)
}

/// Resolves effective MuJoCo camera name from `camera_mount.name` or default `head_camera`.
pub fn resolve_camera_mount_name(mujoco_doc: Option<&Map<String, Value>>) -> String {
    if let Some(doc) = mujoco_doc
        && let Some(cam) = doc.get("camera_mount").and_then(Value::as_object)
        && let Some(raw) = cam.get("name").and_then(Value::as_str)
    {
        let trimmed = raw.trim();
        if !trimmed.is_empty() {
            return trimmed.to_owned();
        }
    }
    DEFAULT_CAMERA_NAME.to_owned()
}

/// Validates and extracts a strict `[lo, hi]` radian range override.
pub fn resolve_explicit_range_rad(val: Option<&Value>) -> Option<[f64; 2]> {
    let arr = val?.as_array()?;
    if arr.len() != 2 {
        return None;
    }
    let lo = arr[0].as_f64()?;
    let hi = arr[1].as_f64()?;
    if lo.is_finite() && hi.is_finite() && lo < hi {
        Some([lo, hi])
    } else {
        None
    }
}

/// Optional resolved head actuator object paired with its canonical SHA-256 hex digest.
pub type ResolvedHeadConfig = (Option<Map<String, Value>>, Option<String>);

/// Unified head actuator resolution honoring `false`/`null`/`{}`, file paths, and inline dicts.
pub fn resolve_head_config_value(
    mujoco_doc: Option<&Map<String, Value>>,
    base_dir: Option<&Path>,
    default_head_doc: Option<&Map<String, Value>>,
) -> Result<ResolvedHeadConfig> {
    if let Some(doc) = mujoco_doc
        && let Some(val) = doc.get("head")
    {
        return match val {
            Value::Bool(false) | Value::Null => Ok((None, None)),
            Value::String(raw_path) => {
                let trimmed = raw_path.trim();
                ensure!(
                    !trimmed.is_empty(),
                    "mujoco config 'head' path string must not be empty"
                );
                let mut p = PathBuf::from(trimmed);
                if !p.is_absolute()
                    && let Some(base) = base_dir
                {
                    p = base.join(p);
                }
                ensure!(
                    p.is_file(),
                    "head actuators file not found: {}",
                    p.display()
                );
                let raw = fs::read(&p)
                    .with_context(|| format!("read head actuators file {}", p.display()))?;
                let parsed: Value = serde_json::from_slice(&raw)
                    .with_context(|| format!("parse head actuators JSON {}", p.display()))?;
                let obj = parsed
                    .as_object()
                    .with_context(|| {
                        format!(
                            "head actuators file {} must contain a JSON object",
                            p.display()
                        )
                    })?
                    .clone();
                if obj.is_empty() {
                    Ok((None, None))
                } else {
                    Ok((Some(obj), Some(sha256_hex(&raw))))
                }
            }
            Value::Object(obj) => {
                if obj.is_empty() {
                    Ok((None, None))
                } else {
                    let digest = canonical_json_sha256_domain(
                        "onboard-head-v1",
                        &Value::Object(obj.clone()),
                    )?;
                    Ok((Some(obj.clone()), Some(digest)))
                }
            }
            _ => bail!("mujoco config 'head' must be a dict, file path string, or false/null"),
        };
    }
    if let Some(def) = default_head_doc
        && !def.is_empty()
    {
        let digest = canonical_json_sha256_domain("onboard-head-v1", &Value::Object(def.clone()))?;
        return Ok((Some(def.clone()), Some(digest)));
    }
    Ok((None, None))
}

/// Derives and strictly validates `0 < inference_budget_ns < adopt_budget_ns <= period_ns`.
pub fn resolve_control_timing_budgets(
    period_ns: u64,
    existing_timing: Option<&Map<String, Value>>,
) -> Result<Map<String, Value>> {
    ensure!(period_ns > 0, "period_ns must be positive, got {period_ns}");
    let mut out = existing_timing.cloned().unwrap_or_default();
    out.insert("period_ns".to_owned(), json!(period_ns));

    let raw_adopt = out.get("adopt_budget_ns").filter(|v| !v.is_null());
    let raw_infer = out.get("inference_budget_ns").filter(|v| !v.is_null());

    let compute_margin = |p: u64| -> u64 {
        let scaled = ((p as f64) * ADOPT_MARGIN_RATIO).round();
        let scaled_u64 = if scaled.is_finite() && scaled >= 0.0 {
            scaled as u64
        } else {
            0
        };
        MIN_ADOPT_MARGIN_NS.max(scaled_u64)
    };

    if raw_adopt.is_some() || raw_infer.is_some() {
        let adopt_ns: u64 = match raw_adopt {
            Some(v) => v
                .as_u64()
                .context("adopt_budget_ns must be a non-negative integer")?,
            None => period_ns.saturating_sub(compute_margin(period_ns)),
        };
        let infer_ns: u64 = match raw_infer {
            Some(v) => v
                .as_u64()
                .context("inference_budget_ns must be a non-negative integer")?,
            None => ((adopt_ns as f64) * INFERENCE_TO_ADOPT_RATIO) as u64,
        };
        ensure!(
            infer_ns > 0 && infer_ns < adopt_ns && adopt_ns <= period_ns,
            "Invalid timing budgets for period_ns={period_ns}: require 0 < inference_budget_ns ({infer_ns}) < adopt_budget_ns ({adopt_ns}) <= period_ns"
        );
        out.insert("adopt_budget_ns".to_owned(), json!(adopt_ns));
        out.insert("inference_budget_ns".to_owned(), json!(infer_ns));
        return Ok(out);
    }

    if period_ns == DEFAULT_CONTROL_PERIOD_NS {
        return Ok(out);
    }

    let adopt_ns = period_ns.saturating_sub(compute_margin(period_ns));
    let infer_ns = ((adopt_ns as f64) * INFERENCE_TO_ADOPT_RATIO) as u64;
    ensure!(
        adopt_ns >= MIN_ADOPT_BUDGET_NS
            && infer_ns >= MIN_INFERENCE_BUDGET_NS
            && infer_ns < adopt_ns
            && adopt_ns <= period_ns,
        "Control period {period_ns}ns cannot satisfy feasible timing budgets (adopt={adopt_ns}ns, inference={infer_ns}ns)"
    );
    out.insert("adopt_budget_ns".to_owned(), json!(adopt_ns));
    out.insert("inference_budget_ns".to_owned(), json!(infer_ns));
    Ok(out)
}

// --- Lightweight Non-Limit MJCF XML Discovery + Authoritative MuJoCo Limit Compilation ---

/// Non-limit structural metadata parsed via `roxmltree` from an MJCF document.
#[derive(Clone, Debug, Default)]
pub struct MjcfXmlMetadata {
    pub geom_names: Vec<String>,
    pub declared_joints: BTreeSet<String>,
    pub explicitly_unlimited: BTreeSet<String>,
    pub has_head_roll: bool,
    pub has_head_camera: bool,
}

/// Parses geom names, declared 1-DOF joints, unlimited markers, and head/camera markers from an
/// in-memory MJCF XML string in a SINGLE `roxmltree::Document` pass.
pub fn parse_mjcf_xml_metadata_str(xml_text: &str) -> MjcfXmlMetadata {
    let Ok(doc) = roxmltree::Document::parse(xml_text) else {
        return MjcfXmlMetadata::default();
    };
    let mut unlimited_classes = BTreeSet::new();
    for def in doc
        .descendants()
        .filter(|n| n.is_element() && n.tag_name().name() == "default")
    {
        let cls = def.attribute("class").unwrap_or("").trim();
        if cls.is_empty() {
            continue;
        }
        let has_unlimited_joint = def
            .children()
            .find(|c| c.is_element() && c.tag_name().name() == "joint")
            .and_then(|j| j.attribute("limited"))
            .is_some_and(|v| v.trim().eq_ignore_ascii_case("false"));
        if has_unlimited_joint {
            unlimited_classes.insert(cls.to_owned());
        }
    }

    let mut meta = MjcfXmlMetadata::default();
    for node in doc.descendants().filter(|n| n.is_element()) {
        let tag = node.tag_name().name();
        let name = node.attribute("name").unwrap_or("").trim();
        if tag == "geom" && !name.is_empty() {
            meta.geom_names.push(name.to_owned());
        } else if tag == "joint" && !name.is_empty() {
            let jtype = node
                .attribute("type")
                .unwrap_or("hinge")
                .trim()
                .to_ascii_lowercase();
            if jtype != "free" && jtype != "ball" {
                meta.declared_joints.insert(name.to_owned());
            }
            let lim_attr = node.attribute("limited").unwrap_or("").trim();
            if lim_attr.eq_ignore_ascii_case("false")
                || (lim_attr.is_empty()
                    && node
                        .attribute("class")
                        .map(str::trim)
                        .is_some_and(|cls| unlimited_classes.contains(cls)))
            {
                meta.explicitly_unlimited.insert(name.to_owned());
            }
        } else if tag == "body" && name == "head_roll_link" {
            meta.has_head_roll = true;
        } else if tag == "camera" && !name.is_empty() {
            meta.has_head_camera = true;
        }
    }
    meta
}

/// Parses geom names, declared 1-DOF joints, unlimited markers, and head/camera markers from MJCF.
pub fn parse_mjcf_xml_metadata(xml_path: &Path) -> MjcfXmlMetadata {
    let Ok(xml_text) = fs::read_to_string(xml_path) else {
        return MjcfXmlMetadata::default();
    };
    parse_mjcf_xml_metadata_str(&xml_text)
}

/// Collects joint names explicitly declaring `limited="false"` (directly or via `<default class>`).
pub fn xml_explicitly_unlimited_joints(xml_text: &str) -> BTreeSet<String> {
    parse_mjcf_xml_metadata_str(xml_text).explicitly_unlimited
}

/// Extracts exact authoritative joint limits from an already-compiled MuJoCo 4.0.1 [`MjModel`].
///
/// Reuses the single `MjModel` produced by `compile_world` / `verify_world_artifact` so `sim-launch`
/// never performs a second throwaway MJCF compilation.
pub fn extract_model_joint_limits(
    model: &MjModel,
    explicitly_unlimited: &BTreeSet<String>,
) -> Result<BTreeMap<String, (f64, f64)>> {
    let mut ranges = BTreeMap::new();
    let free_type = JointType::Free as i32;
    let ball_type = JointType::Ball as i32;
    let jnt_types = model.jnt_type();
    let jnt_limited = model.jnt_limited();
    for jid in 0..model.njnt() {
        let jt = jnt_types[jid];
        if jt == free_type || jt == ball_type {
            continue;
        }
        let Some(jname) = model.id2name(ObjType::Joint, jid) else {
            continue;
        };
        let is_unlimited = explicitly_unlimited.contains(jname);
        if jnt_limited[jid] != 0 || is_unlimited {
            let lim = resolve_mjmodel_joint_limit_rad(model, jname, None, is_unlimited)?;
            ranges.insert(jname.to_owned(), lim);
        }
    }
    Ok(ranges)
}

// --- Safe Skill Manifest & Member Resolution (Zero Symlinks / Zero Traversal) ---

pub fn is_symlink_path(path: &Path) -> bool {
    fs::symlink_metadata(path)
        .map(|m| m.file_type().is_symlink())
        .unwrap_or(false)
}

pub fn resolve_bundles_root(skills_dir: &Path) -> Result<PathBuf> {
    let nested = skills_dir.join("skills");
    ensure!(
        !is_symlink_path(&nested),
        "symlink forbidden for skills/ subdirectory: {}",
        nested.display()
    );
    Ok(if nested.is_dir() {
        nested
    } else {
        skills_dir.to_path_buf()
    })
}

/// Locates authoritative `control-manifest.json` fail-closed (no symlinks, no dual ambiguity).
pub fn locate_control_manifest(skills_dir: &Path) -> Result<Option<PathBuf>> {
    if is_symlink_path(skills_dir) || !skills_dir.is_dir() {
        return Ok(None);
    }
    let root_mf = skills_dir.join("control-manifest.json");
    ensure!(
        !is_symlink_path(&root_mf),
        "symlink control-manifest.json is forbidden: {}",
        root_mf.display()
    );
    let skills_sub = skills_dir.join("skills");
    ensure!(
        !is_symlink_path(&skills_sub),
        "symlink forbidden for skills/ subdirectory: {}",
        skills_sub.display()
    );
    let sub_mf = skills_sub
        .is_dir()
        .then(|| skills_sub.join("control-manifest.json"));
    if let Some(ref p) = sub_mf {
        ensure!(
            !is_symlink_path(p),
            "symlink control-manifest.json is forbidden: {}",
            p.display()
        );
    }
    let root_exists = root_mf.is_file();
    let sub_exists = sub_mf.as_ref().is_some_and(|p| p.is_file());
    ensure!(
        !(root_exists && sub_exists),
        "ambiguous control-manifest.json: present in both catalog root and skills/ subdirectory"
    );
    if root_exists {
        return Ok(Some(root_mf));
    }
    if sub_exists {
        return Ok(sub_mf);
    }
    if skills_dir.file_name().and_then(|n| n.to_str()) == Some("skills")
        && let Some(parent) = skills_dir.parent()
    {
        let parent_mf = parent.join("control-manifest.json");
        ensure!(
            !is_symlink_path(&parent_mf),
            "symlink control-manifest.json is forbidden: {}",
            parent_mf.display()
        );
        if parent_mf.is_file() {
            return Ok(Some(parent_mf));
        }
    }
    Ok(None)
}

/// Resolves a relative manifest member path safely (no absolute paths, `..`, or symlinks).
pub fn resolve_manifest_member(
    rel_path: &str,
    manifest_dir: &Path,
    skills_dir: &Path,
) -> Result<PathBuf> {
    let p = Path::new(rel_path);
    ensure!(
        !p.components().any(|c| matches!(c, Component::ParentDir)),
        "manifest member path forbids '..' traversal: {rel_path:?}"
    );
    ensure!(
        !p.is_absolute(),
        "control-manifest forbids absolute member path: {rel_path:?}"
    );
    let direct = manifest_dir.join(p);
    ensure!(
        !is_symlink_path(&direct),
        "control-manifest forbids symlink member: {}",
        direct.display()
    );
    if direct.is_file() {
        return fs::canonicalize(&direct)
            .with_context(|| format!("canonicalize manifest member {}", direct.display()));
    }
    if manifest_dir == skills_dir
        && skills_dir.file_name().and_then(|n| n.to_str()) == Some("skills")
        && rel_path.starts_with("skills/")
        && let Some(parent) = skills_dir.parent()
    {
        let alt = parent.join(p);
        ensure!(
            !is_symlink_path(&alt),
            "control-manifest forbids symlink member: {}",
            alt.display()
        );
        if alt.is_file() {
            return fs::canonicalize(&alt)
                .with_context(|| format!("canonicalize manifest member {}", alt.display()));
        }
    }
    bail!("control-manifest member missing at {}", direct.display())
}

/// Resolves `<skill_id>` directory consistently across nested (`skills/<id>`) and flat layouts.
pub fn resolve_skill_dir(
    skill_id: &str,
    manifest_dir: &Path,
    skills_dir: &Path,
) -> Result<PathBuf> {
    ensure!(
        !skill_id.is_empty()
            && !skill_id.contains('/')
            && !skill_id.contains('\\')
            && skill_id != "."
            && skill_id != "..",
        "invalid skill_id: {skill_id:?}"
    );
    let bundles_root = resolve_bundles_root(skills_dir)?;
    let mut candidates = vec![bundles_root.join(skill_id)];
    for cand in [
        manifest_dir.join("skills").join(skill_id),
        manifest_dir.join(skill_id),
    ] {
        if !candidates.contains(&cand) {
            candidates.push(cand);
        }
    }
    for cand in candidates {
        ensure!(
            !is_symlink_path(&cand),
            "skill directory must not be a symlink: {}",
            cand.display()
        );
        if cand.is_dir() {
            return Ok(cand);
        }
    }
    bail!(
        "skill directory for {skill_id:?} not found under {}",
        skills_dir.display()
    )
}

/// Verifies a regular non-symlink file against `expected_hex` via `O_NOFOLLOW`.
pub fn verify_file_sha256(path: &Path, expected_hex: &str, label: &str) -> Result<Vec<u8>> {
    verify_file_sha256_nofollow(path, expected_hex, label, MAX_SKILL_MEMBER_BYTES)
}

/// Resolves explicit declarative `initial_pose` from env, `scene.json`, or asset manifests.
pub fn resolve_declared_initial_pose(
    root: &Path,
    scene_path: &Path,
    env_pose_path: Option<&Path>,
) -> Result<Option<PathBuf>> {
    if let Some(env_p) = env_pose_path
        && env_p.is_file()
    {
        return Ok(Some(
            fs::canonicalize(env_p).unwrap_or_else(|_| env_p.to_path_buf()),
        ));
    }
    for mf_path in [
        scene_path.to_path_buf(),
        root.join("asset-manifest.json"),
        root.join("manifest.json"),
    ] {
        if !mf_path.is_file() {
            continue;
        }
        let Ok(raw) = read_regular_nofollow(&mf_path, MAX_MANIFEST_JSON_BYTES) else {
            continue;
        };
        let Ok(Value::Object(doc)) = serde_json::from_slice::<Value>(&raw) else {
            continue;
        };
        let raw_pose = doc
            .get("initial_pose")
            .or_else(|| doc.get("assets").and_then(|a| a.get("initial_pose")))
            .or_else(|| doc.get("simulation").and_then(|s| s.get("initial_pose")));
        let Some(entry) = raw_pose else {
            continue;
        };
        let (rel, expected_sha) = match entry {
            Value::String(s) => (s.trim(), None),
            Value::Object(obj) => (
                obj.get("path")
                    .and_then(Value::as_str)
                    .map(str::trim)
                    .unwrap_or(""),
                obj.get("sha256").and_then(Value::as_str),
            ),
            _ => ("", None),
        };
        if rel.is_empty() {
            continue;
        }
        let bases: Vec<&Path> = [mf_path.parent(), Some(root)]
            .into_iter()
            .flatten()
            .collect();
        for base in bases {
            let p = Path::new(rel);
            let cand = if p.is_absolute() {
                p.to_path_buf()
            } else {
                base.join(p)
            };
            if cand.is_file() && !is_symlink_path(&cand) {
                if let Some(exp) = expected_sha {
                    let bytes = read_regular_nofollow(&cand, MAX_MANIFEST_JSON_BYTES)?;
                    let actual = sha256_hex(&bytes);
                    ensure!(
                        actual == exp,
                        "initial_pose SHA-256 ({actual}) differs from manifest ({exp})"
                    );
                }
                return Ok(Some(fs::canonicalize(&cand).unwrap_or(cand)));
            }
        }
    }
    Ok(None)
}
