// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Layer-0 leaf constants, shared value objects (`FleetStatus`, `RobotTopology`, `PhysicsGrid`),
//! cryptographic helpers, quaternion math, gimbal role mapping, and hermetic `O_NOFOLLOW` I/O.

use std::{
    collections::{BTreeMap, BTreeSet},
    f64::consts::PI,
    fs::{self, OpenOptions},
    io::Read,
    os::unix::fs::OpenOptionsExt,
    path::Path,
    sync::atomic::{AtomicU64, Ordering},
};

static ATOMIC_WRITE_SEQ: AtomicU64 = AtomicU64::new(0);

use anyhow::{Context, Result, bail, ensure};
use onboard_hardware_sdk::hal_rt::{MAX_BODY_JOINTS, MAX_GIMBAL_AXES};
use onboard_sim_mujoco::{MjModel, ObjType};
use serde::{Deserialize, Deserializer, Serialize};
use serde_json::Value;
use sha2::{Digest, Sha256};

// --- Capacity & Schema Constants (aligned 1:1 with web/sim/world-scene-parse.js) ---

pub const SIM_MAX_BODY_JOINTS: usize = MAX_BODY_JOINTS;
pub const SIM_MAX_GIMBAL_AXES: usize = MAX_GIMBAL_AXES;
pub const MIN_CONTROL_PERIOD_NS: u64 = 1_000_000;
pub const DEFAULT_CONTROL_PERIOD_NS: u64 = 20_000_000;

pub const WORLD_SCHEMA_VERSION: u32 = 1;
pub const WORLD_ASSEMBLY_VERSION: &str = "mujoco-world-v1";
pub const MAX_TOTAL_BODIES: usize = 92;
pub const MAX_TOTAL_NQ: usize = 320;
pub const MAX_WORLD_NMOCAP: usize = 16;
pub const DEFAULT_CAMERA_NAME: &str = "head_camera";

pub const CONTINUOUS_JOINT_RANGE_RAD: (f64, f64) = (-PI, PI);
pub const CANONICAL_HAL_GIMBAL_AXES: [&str; 3] = ["yaw", "pitch", "roll"];

pub const MAX_DISTURBANCE_FORCE_N: f64 = 40.0;
pub const MAX_DISTURBANCE_DURATION_MS: u32 = 500;
pub const DEFAULT_DISTURBANCE_DURATION_MS: u32 = 100;

pub const DEFAULT_MULTI_ROBOT_COUNT: usize = 6;
pub const MAX_MULTI_ROBOT_COUNT: usize = 16;

pub const DEFAULT_DIRECT_WRENCH_HOLD_MS: u32 = 40;
pub const MIN_DIRECT_WRENCH_HOLD_PERIODS: u32 = 2;
pub const MAX_DIRECT_WRENCH_DURATION_MS: u32 = 250;

pub const DEFAULT_BACKLASH_DAMPING: f64 = 0.01;
pub const DEFAULT_BACKLASH_ARMATURE: f64 = 0.001;
pub const DEFAULT_BACKLASH_SOLREF_LIMIT: [f64; 2] = [0.01, 1.0];
pub const DEFAULT_BACKLASH_SOLIMP_LIMIT: [f64; 5] = [0.95, 0.999, 0.0001, 0.5, 2.0];

pub const DEFAULT_ARENA_FLOOR_HALF_M: f64 = 4.0;
pub const MIN_ROBOT_RADIUS_M: f64 = 0.25;
pub const MIN_ROBOT_MASS_KG: f64 = 0.5;
pub const ROBOT_SEP_RADIUS_FACTOR: f64 = 2.6;
pub const LIVE_ROBOT_SEP_RADIUS_FACTOR: f64 = 2.15;
pub const PROP_CLEARANCE_M: f64 = 0.15;
pub const EXACT_SPAWN_RING_FACTORS: [f64; 5] = [1.3, 2.15, 3.0, 3.85, 5.0];

pub const STAND_WELD_NAME: &str = "__rc_stand_weld";
pub const STAND_JOINT_EQ_PREFIX: &str = "__rc_stand_jnt_";

/// Canonical multi-robot fleet lifecycle state shared across `sim-engine`, `sim-hald`, and Web UI.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum FleetStatus {
    #[default]
    Disabled,
    Loading,
    Ready,
    Failed,
}

impl FleetStatus {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Disabled => "disabled",
            Self::Loading => "loading",
            Self::Ready => "ready",
            Self::Failed => "failed",
        }
    }

    pub const fn is_active_or_loading(self) -> bool {
        matches!(self, Self::Ready | Self::Loading)
    }
}

/// Immutable robot joint, gimbal, mass, and single-robot dimension topology derived at boot.
#[derive(Clone, Debug)]
pub struct RobotTopology {
    pub base_body_name: String,
    pub robot_root_body_id: usize,
    pub robot_body_ids: Vec<usize>,
    pub body_joint_names: Vec<String>,
    pub head_joint_names: Vec<String>,
    pub head_axis_roles: Vec<String>,
    pub head_hal_slots: Vec<usize>,
    pub gimbal_present_mask: u8,
    pub body_limits_rad: Vec<(f64, f64)>,
    pub gimbal_limits_rad: Vec<(f64, f64)>,
    pub gimbal_home_rad: Vec<f64>,
    pub robot_mass_kg: f64,
    pub single_nbody: usize,
    pub single_nq: usize,
    pub single_nmocap: usize,
}

/// Immutable integer-nanosecond simulation timing grid.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PhysicsGrid {
    pub substeps: usize,
    pub physics_dt: f64,
    pub period_ns: u64,
    pub period_s: f64,
}

/// Lowercase 64-char hex SHA-256 digest of `bytes`.
pub fn sha256_hex(bytes: &[u8]) -> String {
    let mut hasher = Sha256::new();
    hasher.update(bytes);
    let digest = hasher.finalize();
    let mut hex = String::with_capacity(64);
    for b in digest {
        use std::fmt::Write as _;
        let _ = write!(&mut hex, "{b:02x}");
    }
    hex
}

/// Returns `true` when `s` is 64 lowercase hex chars and not all zeros.
pub fn is_valid_hex64(s: &str) -> bool {
    s.len() == 64
        && s.bytes().all(|b| matches!(b, b'0'..=b'9' | b'a'..=b'f'))
        && s.bytes().any(|b| b != b'0')
}

/// Returns `true` when `s` is 64 lowercase hex chars (including all zeros).
pub fn is_hex64(s: &str) -> bool {
    s.len() == 64 && s.bytes().all(|b| matches!(b, b'0'..=b'9' | b'a'..=b'f'))
}

/// Rejects non-finite numbers and normalizes `-0.0` to `+0.0`.
pub fn normalize_f64(v: f64) -> Result<f64> {
    ensure!(v.is_finite(), "Non-finite floating point value: {v}");
    Ok(if v == 0.0 { 0.0 } else { v })
}

/// Computes `SHA-256(prefix || compact_sorted_json(value))`.
pub fn canonical_json_sha256(prefix: &[u8], value: &Value) -> Result<String> {
    let encoded = serde_json::to_vec(value).context("canonical JSON serialization failed")?;
    let mut hasher = Sha256::new();
    hasher.update(prefix);
    hasher.update(&encoded);
    let digest = hasher.finalize();
    let mut hex = String::with_capacity(64);
    for b in digest {
        use std::fmt::Write as _;
        let _ = write!(&mut hex, "{b:02x}");
    }
    Ok(hex)
}

/// Single SSOT naming formula for synthetic passive backlash hinge joints.
pub fn passive_backlash_joint_name(joint_name: &str, prefix: &str) -> String {
    format!("{prefix}passive_{joint_name}_backlash")
}

/// Atomically writes `bytes` to `path` via a sibling `.tmp.<pid>.<seq>` file and `fs::rename`.
pub fn write_atomic(path: &Path, bytes: &[u8]) -> Result<()> {
    if let Some(parent) = path.parent()
        && !parent.as_os_str().is_empty()
    {
        fs::create_dir_all(parent)
            .with_context(|| format!("create parent dir {}", parent.display()))?;
    }
    let fname = path
        .file_name()
        .and_then(|n| n.to_str())
        .unwrap_or("artifact");
    let seq = ATOMIC_WRITE_SEQ.fetch_add(1, Ordering::Relaxed);
    let tmp = path.with_file_name(format!("{fname}.tmp.{}.{seq}", std::process::id()));
    if let Err(err) = fs::write(&tmp, bytes) {
        let _ = fs::remove_file(&tmp);
        return Err(err).with_context(|| format!("write temp file {}", tmp.display()));
    }
    if let Err(err) = fs::rename(&tmp, path) {
        let _ = fs::remove_file(&tmp);
        return Err(err).with_context(|| format!("rename {} -> {}", tmp.display(), path.display()));
    }
    Ok(())
}

/// Safe `O_NOFOLLOW` regular-file reader bounded by `max_bytes` (zero `unsafe`).
pub fn read_regular_nofollow(path: &Path, max_bytes: u64) -> Result<Vec<u8>> {
    let meta = fs::symlink_metadata(path)
        .with_context(|| format!("stat regular file {}", path.display()))?;
    ensure!(
        !meta.file_type().is_symlink(),
        "Symlink forbidden: {}",
        path.display()
    );
    ensure!(
        meta.file_type().is_file(),
        "Expected regular file: {}",
        path.display()
    );
    let file = OpenOptions::new()
        .read(true)
        .custom_flags(libc::O_NOFOLLOW)
        .open(path)
        .with_context(|| format!("open O_NOFOLLOW {}", path.display()))?;
    let fmeta = file
        .metadata()
        .with_context(|| format!("fstat {}", path.display()))?;
    ensure!(
        fmeta.file_type().is_file(),
        "Opened path is not a regular file: {}",
        path.display()
    );
    ensure!(
        fmeta.len() <= max_bytes,
        "File {} exceeds byte cap ({} > {})",
        path.display(),
        fmeta.len(),
        max_bytes
    );
    let mut buf = Vec::with_capacity(fmeta.len().min(max_bytes) as usize);
    let mut limited = file.take(max_bytes.saturating_add(1));
    limited
        .read_to_end(&mut buf)
        .with_context(|| format!("read {}", path.display()))?;
    ensure!(
        buf.len() as u64 <= max_bytes,
        "File {} exceeded byte cap while reading",
        path.display()
    );
    Ok(buf)
}

/// Reads a regular non-symlink file via `O_NOFOLLOW` and verifies its SHA-256 hex digest.
pub fn verify_file_sha256_nofollow(
    path: &Path,
    expected_hex: &str,
    label: &str,
    max_bytes: u64,
) -> Result<Vec<u8>> {
    ensure!(
        is_valid_hex64(expected_hex),
        "{label} requires valid 64-hex SHA-256, got {expected_hex:?}"
    );
    let raw = read_regular_nofollow(path, max_bytes)
        .with_context(|| format!("read {label} at {}", path.display()))?;
    let actual = sha256_hex(&raw);
    ensure!(
        actual == expected_hex,
        "{label} SHA-256 ({actual}) differs from expected ({expected_hex})"
    );
    Ok(raw)
}

/// Validates exact integer-nanosecond physics grid `(timestep_ns, substeps, effective_period_ns)`.
pub fn resolve_physics_grid(
    physics_dt: f64,
    decimation: usize,
    period_ns: Option<u64>,
) -> Result<(u64, usize, u64)> {
    ensure!(
        physics_dt.is_finite() && physics_dt > 0.0 && decimation > 0,
        "The Control period does not match the frozen physics grid"
    );
    let raw_ns = physics_dt * 1_000_000_000.0;
    let rounded = raw_ns.round();
    ensure!(
        rounded.is_finite() && rounded > 0.0 && (raw_ns - rounded).abs() <= 1e-3,
        "The Control period does not match the frozen physics grid"
    );
    let timestep_ns = rounded as u64;
    let effective_period_ns = timestep_ns
        .checked_mul(decimation as u64)
        .context("physics grid period overflow")?;
    ensure!(
        effective_period_ns >= MIN_CONTROL_PERIOD_NS,
        "Effective control period {effective_period_ns}ns is below minimum {MIN_CONTROL_PERIOD_NS}ns"
    );
    if let Some(req) = period_ns {
        ensure!(
            req == effective_period_ns,
            "The Control period ({req}ns) does not match the frozen physics grid ({effective_period_ns}ns)"
        );
    }
    Ok((timestep_ns, decimation, effective_period_ns))
}

/// Quantizes `base_gain * scale` with f32 half-away-from-zero matching `robot-core`.
pub fn quantize_gain_register(base_gain: i32, scale: f64) -> i32 {
    if !scale.is_finite() || scale < 0.0 {
        return 0;
    }
    let product = f64::from((base_gain as f32) * (scale as f32));
    if !product.is_finite() || product <= 0.0 {
        return 0;
    }
    ((product + 0.5).floor() as i32).clamp(0, 254)
}

/// Quantizes an absolute register value (`0..=254`) with f32 half-away-from-zero,
/// independent of `kp_base`/`kd_base` (which may be `0`).
pub fn quantize_direct_gain_register(val: f64) -> i64 {
    if !val.is_finite() || val <= 0.0 {
        return 0;
    }
    ((val as f32 + 0.5).floor() as i64).clamp(0, 254)
}

/// Rotates 3-vector `vec` by the inverse of quaternion `q_wxyz`.
pub fn quat_rotate_inverse(q_wxyz: [f64; 4], vec: [f64; 3]) -> [f64; 3] {
    let [w, x, y, z] = q_wxyz;
    let norm = (w * w + x * x + y * y + z * z).sqrt();
    let (w, x, y, z) = if norm.is_finite() && norm > 1e-12 {
        (w / norm, x / norm, y / norm, z / norm)
    } else {
        (1.0, 0.0, 0.0, 0.0)
    };
    let [vx, vy, vz] = vec;
    let s = 2.0 * w * w - 1.0;
    let cx = y * vz - z * vy;
    let cy = z * vx - x * vz;
    let cz = x * vy - y * vx;
    let dot2 = 2.0 * (x * vx + y * vy + z * vz);
    [
        vx * s - cx * (2.0 * w) + x * dot2,
        vy * s - cy * (2.0 * w) + y * dot2,
        vz * s - cz * (2.0 * w) + z * dot2,
    ]
}

/// Pure yaw quaternion `[w, x, y, z]`.
pub fn yaw_quat_wxyz(yaw: f64) -> [f64; 4] {
    let half = 0.5 * yaw;
    [half.cos(), 0.0, 0.0, half.sin()]
}

/// Hamilton product of two `[w, x, y, z]` quaternions.
pub fn quat_mul_wxyz(a: [f64; 4], b: [f64; 4]) -> [f64; 4] {
    let [aw, ax, ay, az] = a;
    let [bw, bx, by, bz] = b;
    [
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    ]
}

/// Optional explicit gimbal axis-role declaration (either `{joint_name: role}` or positional list).
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(untagged)]
pub enum ExplicitAxisRoles {
    Map(BTreeMap<String, String>),
    Seq(Vec<String>),
}

impl ExplicitAxisRoles {
    pub fn from_json(val: &Value) -> Result<Option<Self>> {
        if val.is_null() {
            return Ok(None);
        }
        serde_json::from_value::<Self>(val.clone())
            .map(Some)
            .context("axis_roles must be a JSON object of strings, string array, or null")
    }
}

/// Resolves each head gimbal joint name to its explicit axis role (`yaw` / `pitch` / `roll`).
pub fn infer_head_axis_roles(
    names: &[String],
    explicit_roles: Option<&ExplicitAxisRoles>,
    allow_sparse: bool,
) -> Result<Vec<String>> {
    if names.is_empty() {
        return Ok(Vec::new());
    }
    ensure!(
        names.len() <= CANONICAL_HAL_GIMBAL_AXES.len()
            && (allow_sparse
                || explicit_roles.is_some()
                || names.len() == CANONICAL_HAL_GIMBAL_AXES.len()),
        "Expected {} head gimbal joints, got {}",
        CANONICAL_HAL_GIMBAL_AXES.len(),
        names.len()
    );
    if let Some(explicit) = explicit_roles {
        let roles: Vec<String> = match explicit {
            ExplicitAxisRoles::Map(m) => names
                .iter()
                .map(|raw| {
                    m.get(raw)
                        .map(|s| s.trim().to_ascii_lowercase())
                        .unwrap_or_default()
                })
                .collect(),
            ExplicitAxisRoles::Seq(seq) => {
                ensure!(
                    seq.len() == names.len(),
                    "explicit_roles length ({}) must match head gimbal joints ({})",
                    seq.len(),
                    names.len()
                );
                seq.iter().map(|s| s.trim().to_ascii_lowercase()).collect()
            }
        };
        let mut seen = BTreeSet::new();
        for (raw, role) in names.iter().zip(&roles) {
            ensure!(
                CANONICAL_HAL_GIMBAL_AXES.contains(&role.as_str()),
                "Invalid explicit head axis role {role:?} for joint {raw:?}"
            );
            ensure!(
                seen.insert(role.clone()),
                "Duplicate explicit head axis roles: {roles:?}"
            );
        }
        return Ok(roles);
    }

    let mut inferred = Vec::with_capacity(names.len());
    let mut seen = BTreeSet::new();
    for raw in names {
        ensure!(
            !raw.trim().is_empty(),
            "Invalid empty head gimbal joint name"
        );
        let lower = raw.to_ascii_lowercase();
        let matches: Vec<&str> = CANONICAL_HAL_GIMBAL_AXES
            .iter()
            .copied()
            .filter(|axis| lower.contains(axis))
            .collect();
        ensure!(
            matches.len() == 1,
            "Ambiguous or unnamed head gimbal joint {raw:?}: must declare yaw, pitch, or roll"
        );
        let role = matches[0].to_owned();
        ensure!(
            seen.insert(role.clone()),
            "Head gimbal joints must form a unique yaw/pitch/roll set, got {names:?}"
        );
        inferred.push(role);
    }
    if !allow_sparse {
        ensure!(
            seen.len() == CANONICAL_HAL_GIMBAL_AXES.len(),
            "Head gimbal joints must form a unique yaw/pitch/roll set, got {names:?}"
        );
    }
    Ok(inferred)
}

/// Maps each plant gimbal axis index to its canonical HAL slot (`0=yaw, 1=pitch, 2=roll`).
pub fn gimbal_plant_to_hal_slots(roles: &[String]) -> Result<Vec<usize>> {
    let mut slots = Vec::with_capacity(roles.len());
    for role in roles {
        let pos = CANONICAL_HAL_GIMBAL_AXES
            .iter()
            .position(|&a| a == role.as_str())
            .with_context(|| format!("Unknown gimbal axis role: {role:?}"))?;
        slots.push(pos);
    }
    Ok(slots)
}

/// Returns canonical 3-bit HAL gimbal presence mask (`yaw=1<<0, pitch=1<<1, roll=1<<2`).
pub fn gimbal_present_mask_for_roles(roles: &[String]) -> Result<u8> {
    let mut mask = 0u8;
    for slot in gimbal_plant_to_hal_slots(roles)? {
        mask |= 1u8 << slot;
    }
    Ok(mask)
}

/// Single SSOT joint-limit resolver from optional explicit override and compiled `MjModel`.
pub fn resolve_mjmodel_joint_limit_rad(
    model: &MjModel,
    joint_name: &str,
    explicit_range_rad: Option<[f64; 2]>,
    allow_unlimited: bool,
) -> Result<(f64, f64)> {
    let explicit =
        explicit_range_rad.filter(|[lo, hi]| lo.is_finite() && hi.is_finite() && lo < hi);
    let jid = model
        .name2id(ObjType::Joint, joint_name)
        .with_context(|| format!("Joint {joint_name:?} absent from compiled MjModel"))?;
    if model.jnt_limited()[jid] != 0 {
        let lo_m = model.jnt_range()[jid * 2];
        let hi_m = model.jnt_range()[jid * 2 + 1];
        ensure!(
            lo_m.is_finite() && hi_m.is_finite() && lo_m < hi_m,
            "Limited joint {joint_name:?} has invalid range [{lo_m}, {hi_m}] in MjModel"
        );
        if let Some([elo, ehi]) = explicit {
            let lo = elo.max(lo_m);
            let hi = ehi.min(hi_m);
            ensure!(
                lo < hi,
                "Explicit range [{elo}, {ehi}] for joint {joint_name:?} does not intersect [{lo_m}, {hi_m}]"
            );
            return Ok((lo, hi));
        }
        return Ok((lo_m, hi_m));
    }
    if let Some([elo, ehi]) = explicit {
        return Ok((elo, ehi));
    }
    if allow_unlimited {
        return Ok(CONTINUOUS_JOINT_RANGE_RAD);
    }
    bail!("Joint {joint_name:?} has no finite limit range in compiled MjModel")
}

/// Normalized skill entry pose shared across scene metadata and companion loading.
#[derive(Clone, Debug, PartialEq)]
pub struct NormalizedEntryPose {
    pub joint_positions_rad: BTreeMap<String, f64>,
    pub root_position_m: [f64; 3],
    pub root_orientation_wxyz: [f64; 4],
    pub projected_gravity: [f64; 3],
}

/// Normalizes both canonical (`root_position_m` + `root_orientation_wxyz`) and pitch/height poses.
pub fn normalize_entry_pose(doc: &Value) -> Option<NormalizedEntryPose> {
    let obj = doc.as_object()?;
    let raw_joints = obj.get("joint_positions_rad")?.as_object()?;
    let mut joint_positions_rad = BTreeMap::new();
    for (k, v) in raw_joints {
        let fv = v.as_f64()?;
        if !fv.is_finite() {
            return None;
        }
        joint_positions_rad.insert(k.clone(), fv);
    }
    let (pos, quat) = if let (Some(rp), Some(rq)) = (
        obj.get("root_position_m").and_then(Value::as_array),
        obj.get("root_orientation_wxyz").and_then(Value::as_array),
    ) {
        if rp.len() != 3 || rq.len() != 4 {
            return None;
        }
        let pos = [rp[0].as_f64()?, rp[1].as_f64()?, rp[2].as_f64()?];
        let quat = [
            rq[0].as_f64()?,
            rq[1].as_f64()?,
            rq[2].as_f64()?,
            rq[3].as_f64()?,
        ];
        if !pos.iter().all(|x| x.is_finite()) || !quat.iter().all(|x| x.is_finite()) {
            return None;
        }
        (pos, quat)
    } else if let (Some(pitch), Some(height)) = (
        obj.get("pitch_rad").and_then(Value::as_f64),
        obj.get("target_height_m").and_then(Value::as_f64),
    ) {
        if !pitch.is_finite() || !height.is_finite() {
            return None;
        }
        let half = 0.5 * pitch;
        ([0.0, 0.0, height], [half.cos(), 0.0, half.sin(), 0.0])
    } else {
        return None;
    };

    let qnorm =
        (quat[0] * quat[0] + quat[1] * quat[1] + quat[2] * quat[2] + quat[3] * quat[3]).sqrt();
    if !qnorm.is_finite() || qnorm <= 1e-12 {
        return None;
    }
    let unit_quat = [
        quat[0] / qnorm,
        quat[1] / qnorm,
        quat[2] / qnorm,
        quat[3] / qnorm,
    ];
    let projected_gravity = if let Some(pg) = obj.get("projected_gravity").and_then(Value::as_array)
        && pg.len() == 3
    {
        let arr = [pg[0].as_f64()?, pg[1].as_f64()?, pg[2].as_f64()?];
        if !arr.iter().all(|x| x.is_finite()) {
            return None;
        }
        arr
    } else {
        quat_rotate_inverse(unit_quat, [0.0, 0.0, -1.0])
    };
    Some(NormalizedEntryPose {
        joint_positions_rad,
        root_position_m: pos,
        root_orientation_wxyz: unit_quat,
        projected_gravity,
    })
}

/// Authoritative multi-robot target state shared across control ops and tick boundaries.
#[derive(Clone, Debug, Default)]
pub struct FleetTargetState {
    pub active_skill_id: Option<String>,
    pub sim_test_active: bool,
    pub live_input_ticks: BTreeMap<String, i64>,
    pub input_epoch: u64,
}

impl FleetTargetState {
    pub fn set_skill(&mut self, skill_id: Option<String>, sim_test_active: Option<bool>) {
        if skill_id != self.active_skill_id {
            self.live_input_ticks.clear();
            self.input_epoch = self.input_epoch.saturating_add(1);
        }
        self.active_skill_id = skill_id;
        if let Some(active) = sim_test_active {
            self.sim_test_active = active;
        }
    }

    pub fn set_sim_test(&mut self, active: bool) {
        self.sim_test_active = active;
    }

    pub fn set_input(&mut self, channel_ticks: &BTreeMap<String, i64>) {
        if self.active_skill_id.is_none() {
            return;
        }
        for (k, &v) in channel_ticks {
            self.live_input_ticks.insert(k.clone(), v);
        }
        self.input_epoch = self.input_epoch.saturating_add(1);
    }

    pub fn clear_all(&mut self) {
        self.active_skill_id = None;
        self.sim_test_active = false;
        self.live_input_ticks.clear();
        self.input_epoch = self.input_epoch.saturating_add(1);
    }
}

fn de_opt_whole_i64<'de, D: Deserializer<'de>>(
    de: D,
) -> std::result::Result<Option<i64>, D::Error> {
    let Some(v) = Option::<f64>::deserialize(de)? else {
        return Ok(None);
    };
    let r = v.round();
    if v.is_finite() && (v - r).abs() <= 1e-9 {
        Ok(Some(r as i64))
    } else {
        Err(serde::de::Error::custom(format!(
            "expected integer, got {v}"
        )))
    }
}

/// Optional per-mode overrides applied to base `ActuatorParameters`.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ActuatorOverrides {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub vin: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub kp_gain: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub kd_gain: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub d_period_seconds: Option<f64>,
    #[serde(
        default,
        deserialize_with = "de_opt_whole_i64",
        skip_serializing_if = "Option::is_none"
    )]
    pub deadzone_counts: Option<i64>,
    #[serde(
        default,
        deserialize_with = "de_opt_whole_i64",
        skip_serializing_if = "Option::is_none"
    )]
    pub startup_pwm_counts: Option<i64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub vin_drop_gain: Option<f64>,
    #[serde(default, rename = "vin_min", skip_serializing_if = "Option::is_none")]
    pub vin_min_v: Option<f64>,
}

impl ActuatorOverrides {
    /// Validates all optional numeric bounds (shared by scenario validation and actuator setup).
    pub fn validate_optional_fields(&self) -> Result<()> {
        for (name, val) in [
            ("vin", self.vin),
            ("d_period_seconds", self.d_period_seconds),
            ("vin_min", self.vin_min_v),
        ] {
            if let Some(v) = val {
                ensure!(
                    v.is_finite() && v > 0.0,
                    "Actuator parameter {name:?} must be finite > 0"
                );
            }
        }
        for (name, val) in [("kp_gain", self.kp_gain), ("kd_gain", self.kd_gain)] {
            if let Some(v) = val {
                ensure!(v.is_finite(), "Actuator parameter {name:?} must be finite");
            }
        }
        if let Some(v) = self.vin_drop_gain {
            ensure!(
                v.is_finite() && v >= 0.0,
                "Actuator parameter \"vin_drop_gain\" must be finite >= 0"
            );
        }
        if let Some(v) = self.deadzone_counts {
            ensure!((0..=255).contains(&v), "deadzone_counts out of 0..=255");
        }
        if let Some(v) = self.startup_pwm_counts {
            ensure!((0..=254).contains(&v), "startup_pwm_counts out of 0..=254");
        }
        Ok(())
    }

    /// Validates scenario-level overrides (requiring positive finite `vin`).
    pub fn validate_for_scenario(&self) -> Result<()> {
        ensure!(
            self.vin.is_some(),
            "The actuator supply voltage must be specified"
        );
        self.validate_optional_fields()
    }
}
