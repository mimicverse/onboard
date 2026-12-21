// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Real-hardware board release sealing (`onboard-deploy seal-release`): computes cryptographic
//! `ActiveRelease` (`active-release.bin`) and generates `TargetDomain::Board` `robot-core.json`
//! from verified `topology.json`, `limits.json`, calibration data, and `.skill` catalog.

use std::{
    collections::{BTreeMap, BTreeSet},
    fs::{self, File},
    io::Write,
    path::{Path, PathBuf},
    sync::atomic::{AtomicU64, Ordering},
};

use anyhow::{Context, Result, bail, ensure};
use onboard_hardware_sdk::{
    hex::{format_hex_32, parse_hex_32},
    release::{ActiveRelease, encode_platform_digest_preimage, persist_active_release},
};
use onboard_robot_control_sdk::{
    CONTROL_PERIOD_NS, CoreConfig, DEFAULT_ADOPT_BUDGET_NS, DEFAULT_INFERENCE_BUDGET_NS,
    KernelTimingConfig, TargetDomain, TopologyLoadOptions, compute_approval_digest_v1,
    load_verified_topology_and_limits, topology_body_mask,
};
use onboard_skill_sdk::{
    LoadedSkillCatalog, MANIFEST_MEMBER, MAX_BUNDLE_BYTES, SkillBundle, VERIFICATION_MEMBER,
    load_skill_catalog,
};
use serde::Serialize;
use serde_json::{Map, Value};

use crate::{
    seal_policy::{MAX_MANIFEST_BYTES, project_board_policies, read_regular_bounded, sha256_bytes},
    sync_dir,
};

static ATOMIC_JSON_SEQ: AtomicU64 = AtomicU64::new(0);
const MAX_CALIBRATION_BYTES: u64 = 16 * 1024 * 1024;

/// Configuration for sealing a real-hardware `TargetDomain::Board` release.
#[derive(Clone, Debug)]
pub struct SealReleaseConfig {
    pub topology_path: PathBuf,
    pub limits_path: PathBuf,
    pub calibration_path: PathBuf,
    /// Optional precomputed 32-byte `calibration_sha256` from the HAL daemon's `--check-config`
    /// output; when set, overrides hashing `calibration_path` (which may be empty).
    pub calibration_sha256: Option<[u8; 32]>,
    pub skills_dir: PathBuf,
    /// Optional explicit `control-manifest.json` path overriding `<skills_dir>/control-manifest.json`.
    pub control_manifest_path: Option<PathBuf>,
    pub revision: u64,
    pub catalog_generation: Option<u64>,
    pub approval_digest: Option<[u8; 32]>,
    pub output_release_path: PathBuf,
    pub output_core_config_path: PathBuf,
    pub control_period_ns: Option<u64>,
    pub hal_rt_socket: PathBuf,
    pub control_socket: PathBuf,
    pub runtime_active_release_path: PathBuf,
    pub runtime_topology_path: Option<PathBuf>,
    pub runtime_limits_path: Option<PathBuf>,
    pub runtime_skills_dir: Option<PathBuf>,
    pub app_uid: Option<u32>,
    pub app_user: Option<String>,
    pub hal_uid: Option<u32>,
    pub hal_user: Option<String>,
    pub ort_library_path: Option<PathBuf>,
    pub base_kp_gain: Option<f64>,
    pub base_kd_gain: Option<f64>,
    /// Explicit bench/board-trial override allowing passing policies without `.skill`
    /// `board_motion_allowed` approval, cryptographically separated via a trial `approval_digest`.
    pub allow_board_trial: bool,
    /// Optional per-skill opt-in allowing specific skills that did not pass formal verification /
    /// physical-effect checks during an explicit `--allow-board-trial` seal.
    pub allow_unverified_skills: BTreeSet<String>,
}

impl SealReleaseConfig {
    pub fn board_defaults(
        topology_path: PathBuf,
        limits_path: PathBuf,
        calibration_path: PathBuf,
        skills_dir: PathBuf,
        revision: u64,
        output_release_path: PathBuf,
        output_core_config_path: PathBuf,
    ) -> Self {
        Self {
            topology_path,
            limits_path,
            calibration_path,
            calibration_sha256: None,
            skills_dir,
            control_manifest_path: None,
            revision,
            catalog_generation: None,
            approval_digest: None,
            output_release_path,
            output_core_config_path,
            control_period_ns: None,
            hal_rt_socket: PathBuf::from("/run/onboard-hal/hal-rt.sock"),
            control_socket: PathBuf::from("/run/onboard-core/control.sock"),
            runtime_active_release_path: PathBuf::from("/var/lib/onboard/active-release.bin"),
            runtime_topology_path: None,
            runtime_limits_path: None,
            runtime_skills_dir: None,
            app_uid: None,
            app_user: Some("onboard-app".into()),
            hal_uid: None,
            hal_user: Some("onboard-hal".into()),
            ort_library_path: None,
            base_kp_gain: None,
            base_kd_gain: None,
            allow_board_trial: false,
            allow_unverified_skills: BTreeSet::new(),
        }
    }
}

/// Structured summary returned by [`seal_board_release`].
#[derive(Clone, Debug, Eq, PartialEq, Serialize)]
pub struct SealReleaseOutcome {
    pub ok: bool,
    pub revision: u64,
    pub catalog_generation: u64,
    pub platform_digest: String,
    pub catalog_digest: String,
    pub approval_digest: String,
    pub output_release_path: String,
    pub output_core_config_path: String,
    pub joint_count: usize,
    pub enable_gimbal: bool,
    pub policy_count: usize,
    pub trial_override: bool,
    pub manifest_approval_digest: Option<String>,
}

fn write_atomic_json(path: &Path, bytes: &[u8]) -> Result<()> {
    let parent = path
        .parent()
        .filter(|p| !p.as_os_str().is_empty())
        .unwrap_or_else(|| Path::new("."));
    fs::create_dir_all(parent).with_context(|| format!("create {}", parent.display()))?;
    let seq = ATOMIC_JSON_SEQ.fetch_add(1, Ordering::Relaxed);
    let base = path
        .file_name()
        .and_then(|n| n.to_str())
        .unwrap_or("robot-core.json");
    let tmp = parent.join(format!(".{base}.tmp.{}.{seq}", std::process::id()));
    let mut file = File::create(&tmp).with_context(|| format!("create {}", tmp.display()))?;
    file.write_all(bytes)
        .with_context(|| format!("write {}", tmp.display()))?;
    file.sync_all()
        .with_context(|| format!("fsync {}", tmp.display()))?;
    drop(file);
    if let Err(err) = fs::rename(&tmp, path) {
        let _ = fs::remove_file(&tmp);
        return Err(err).with_context(|| format!("rename {} -> {}", tmp.display(), path.display()));
    }
    sync_dir(parent)
}

fn extract_base_gains_from_limits(limits_bytes: &[u8]) -> (Option<f64>, Option<f64>) {
    let Ok(val) = serde_json::from_slice::<Value>(limits_bytes) else {
        return (None, None);
    };
    let Some(obj) = val.as_object() else {
        return (None, None);
    };
    let pick = |direct: &str, nested: &str| -> Option<f64> {
        obj.get(direct)
            .or_else(|| obj.get("actuation").and_then(|a| a.get(nested)))
            .and_then(Value::as_f64)
            .filter(|v| v.is_finite() && *v >= 0.0)
    };
    let uniform_joint_gain = |field: &str| -> Option<f64> {
        let arr = obj.get("body_joints").and_then(Value::as_array)?;
        if arr.is_empty() {
            return None;
        }
        let mut first: Option<f64> = None;
        for item in arr {
            let v = item
                .get(field)
                .and_then(Value::as_f64)
                .filter(|v| v.is_finite() && *v >= 0.0)?;
            match first {
                None => first = Some(v),
                Some(prev) if (prev - v).abs() <= 1e-9 => {}
                Some(_) => return None,
            }
        }
        first
    };
    (
        pick("base_kp_gain", "kp_gain").or_else(|| uniform_joint_gain("base_kp")),
        pick("base_kd_gain", "kd_gain").or_else(|| uniform_joint_gain("base_kd")),
    )
}

fn find_unpacked_skill_dir(skills_dir: &Path, skill_id: &str) -> Option<PathBuf> {
    for root in [skills_dir.to_path_buf(), skills_dir.join("skills")] {
        let candidate = root.join(skill_id);
        if candidate.is_dir() {
            return Some(candidate);
        }
    }
    None
}

fn verify_unpacked_member_if_present(
    skill_id: &str,
    skill_dir: &Path,
    member_name: &str,
    expected_bytes: &[u8],
) -> Result<()> {
    let unpacked = skill_dir.join(member_name);
    let Ok(meta) = fs::symlink_metadata(&unpacked) else {
        return Ok(());
    };
    ensure!(
        meta.file_type().is_file(),
        "skill {skill_id:?}: unpacked {member_name} must be a regular non-symlink file: {}",
        unpacked.display()
    );
    let actual_bytes = read_regular_bounded(&unpacked, MAX_BUNDLE_BYTES as u64, member_name)?;
    let expected_sha = sha256_bytes(expected_bytes);
    let actual_sha = sha256_bytes(&actual_bytes);
    ensure!(
        actual_sha == expected_sha,
        "skill {skill_id:?}: unpacked {member_name} SHA-256 ({}) disagrees with verified .skill archive ({})",
        format_hex_32(&actual_sha),
        format_hex_32(&expected_sha),
    );
    Ok(())
}

fn verify_and_load_skill_profiles(
    skills_dir: &Path,
    catalog: &LoadedSkillCatalog,
) -> Result<BTreeMap<String, Map<String, Value>>> {
    let mut profiles = BTreeMap::new();
    for (sid, bundle) in catalog.skills() {
        verify_and_extract_bundle_profile(skills_dir, sid, bundle, &mut profiles)?;
    }
    Ok(profiles)
}

fn verify_and_extract_bundle_profile(
    skills_dir: &Path,
    sid: &str,
    bundle: &SkillBundle,
    profiles: &mut BTreeMap<String, Map<String, Value>>,
) -> Result<()> {
    let unpacked_dir = find_unpacked_skill_dir(skills_dir, sid);
    if let Some(ref sdir) = unpacked_dir {
        for (member_name, expected_bytes) in &bundle.artifacts {
            verify_unpacked_member_if_present(sid, sdir, member_name, expected_bytes)?;
        }
        verify_unpacked_member_if_present(sid, sdir, MANIFEST_MEMBER, &bundle.manifest_raw_bytes)?;
        verify_unpacked_member_if_present(
            sid,
            sdir,
            VERIFICATION_MEMBER,
            &bundle.verification_raw_bytes,
        )?;
    }
    if let Some(prof_bytes) = bundle.artifacts.get("control_profile.json") {
        if let Some(policy) = bundle.entry.policy.as_ref() {
            let expected_dig: [u8; 32] = policy
                .control_profile_digest
                .as_slice()
                .try_into()
                .map_err(|_| {
                    anyhow::anyhow!("skill {sid:?}: invalid control_profile_digest in manifest.pb")
                })?;
            let actual_dig = sha256_bytes(prof_bytes);
            ensure!(
                actual_dig == expected_dig,
                "skill {sid:?}: archived control_profile.json SHA-256 ({}) disagrees with manifest.pb control_profile_digest ({})",
                format_hex_32(&actual_dig),
                format_hex_32(&expected_dig),
            );
        }
        let parsed: Value = serde_json::from_slice(prof_bytes)
            .with_context(|| format!("parse verified control_profile.json for {sid:?}"))?;
        let obj = parsed.as_object().with_context(|| {
            format!("skill {sid:?}: control_profile.json must be a JSON object")
        })?;
        profiles.insert(sid.to_owned(), obj.clone());
    } else if let Some(ref sdir) = unpacked_dir {
        let shadow = sdir.join("control_profile.json");
        if fs::symlink_metadata(&shadow).is_ok() {
            bail!(
                "skill {sid:?}: unauthenticated unpacked control_profile.json present without matching .skill archive member ({})",
                shadow.display()
            );
        }
    }
    Ok(())
}

fn verify_factory_release_metadata(
    skills_dir: &Path,
    manifest_path: &Path,
    manifest_bytes: &[u8],
    manifest_gen: u64,
    catalog: &LoadedSkillCatalog,
    allow_board_trial: bool,
) -> Result<()> {
    let manifest_dir = manifest_path.parent().unwrap_or(skills_dir);
    let manifest_sha = format_hex_32(&sha256_bytes(manifest_bytes));
    let catalog_hex = format_hex_32(&catalog.catalog_digest());

    // Cross-verify adjacent `release-approval-fragment.json` when present.
    for dir in [manifest_dir, skills_dir] {
        let frag_path = dir.join("release-approval-fragment.json");
        if fs::symlink_metadata(&frag_path).is_err() {
            continue;
        }
        let raw = read_regular_bounded(
            &frag_path,
            MAX_MANIFEST_BYTES,
            "release-approval-fragment.json",
        )?;
        let parsed: Value = serde_json::from_slice(&raw)
            .with_context(|| format!("parse {}", frag_path.display()))?;
        let doc = parsed
            .as_object()
            .with_context(|| format!("{} must be a JSON object", frag_path.display()))?;
        if let Some(decl_cat) = doc.get("catalog_digest").and_then(Value::as_str) {
            ensure!(
                decl_cat == catalog_hex,
                "{} catalog_digest ({decl_cat}) disagrees with verified skill catalog ({catalog_hex})",
                frag_path.display()
            );
        }
        if !allow_board_trial {
            ensure!(
                doc.get("board_motion_allowed").and_then(Value::as_bool) == Some(true),
                "{} does not grant board_motion_allowed=true (use --allow-board-trial only for explicit board trials)",
                frag_path.display()
            );
        }
        break;
    }

    // Cross-verify `library-release-*.json` manifests when present.
    let mut dirs = vec![skills_dir];
    if manifest_dir != skills_dir {
        dirs.push(manifest_dir);
    }
    for dir in dirs {
        let Ok(rd) = fs::read_dir(dir) else {
            continue;
        };
        let mut entries: Vec<PathBuf> = rd.filter_map(|e| e.ok().map(|de| de.path())).collect();
        entries.sort();
        for rel_path in entries {
            let Some(name) = rel_path.file_name().and_then(|n| n.to_str()) else {
                continue;
            };
            if !(name.starts_with("library-release-") && name.ends_with(".json")) {
                continue;
            }
            let raw = read_regular_bounded(&rel_path, MAX_MANIFEST_BYTES, name)?;
            let parsed: Value = serde_json::from_slice(&raw)
                .with_context(|| format!("parse {}", rel_path.display()))?;
            let doc = parsed
                .as_object()
                .with_context(|| format!("{} must be a JSON object", rel_path.display()))?;
            if let Some(decl_lib) = doc.get("library_pb_sha256").and_then(Value::as_str)
                && !decl_lib.is_empty()
            {
                let actual = catalog
                    .library_pb_digest()
                    .map(|d| format_hex_32(&d))
                    .unwrap_or_else(|| catalog_hex.clone());
                ensure!(
                    decl_lib == actual,
                    "{} library_pb_sha256 ({decl_lib}) disagrees with verified library.pb ({actual})",
                    rel_path.display()
                );
            }
            if !allow_board_trial {
                if let Some(decl_mf) = doc.get("control_manifest_sha256").and_then(Value::as_str) {
                    ensure!(
                        decl_mf == manifest_sha,
                        "{} control_manifest_sha256 ({decl_mf}) disagrees with control-manifest.json ({manifest_sha})",
                        rel_path.display()
                    );
                }
                if let Some(decl_gen) = doc.get("catalog_generation").and_then(Value::as_u64) {
                    ensure!(
                        decl_gen == manifest_gen,
                        "{} catalog_generation ({decl_gen}) disagrees with control-manifest.json ({manifest_gen})",
                        rel_path.display()
                    );
                }
            }
            if let Some(skills_arr) = doc.get("skills").and_then(Value::as_array) {
                for item in skills_arr {
                    let Some(obj) = item.as_object() else {
                        continue;
                    };
                    let sid = obj.get("skill_id").and_then(Value::as_str).unwrap_or("");
                    if let Some(bundle) = catalog.get(sid)
                        && let Some(decl_entry) = obj.get("entry_digest").and_then(Value::as_str)
                    {
                        let decl = parse_hex_32(decl_entry).map_err(|_| {
                            anyhow::anyhow!(
                                "{} has invalid entry_digest for {sid:?}",
                                rel_path.display()
                            )
                        })?;
                        ensure!(
                            decl == bundle.entry_digest,
                            "{} entry_digest for {sid:?} disagrees with verified .skill archive",
                            rel_path.display()
                        );
                    }
                }
            }
        }
    }
    Ok(())
}

fn locate_control_manifest(skills_dir: &Path) -> Option<PathBuf> {
    let direct = skills_dir.join("control-manifest.json");
    if direct.is_file() {
        return Some(direct);
    }
    let nested = skills_dir.join("skills").join("control-manifest.json");
    if nested.is_file() {
        return Some(nested);
    }
    None
}

fn derive_timing(
    period_ns: u64,
    profiles: &BTreeMap<String, Map<String, Value>>,
) -> Result<KernelTimingConfig> {
    ensure!(period_ns > 0, "control_period_ns must be positive");
    let (adopt_budget_ns, inference_budget_ns) = if period_ns == CONTROL_PERIOD_NS {
        (DEFAULT_ADOPT_BUDGET_NS, DEFAULT_INFERENCE_BUDGET_NS)
    } else {
        let adopt = period_ns.saturating_sub((period_ns / 20).max(1)).max(2);
        let infer = ((adopt * 3) / 4).max(1).min(adopt - 1);
        (adopt, infer)
    };
    let mut timing = KernelTimingConfig {
        period_ns,
        inference_budget_ns,
        adopt_budget_ns,
        ..KernelTimingConfig::default()
    };
    let mut max_vel: Option<f32> = None;
    let mut max_confirm_ms: Option<u32> = None;
    for prof in profiles.values() {
        let Some(prot) = prof.get("protection").and_then(Value::as_object) else {
            continue;
        };
        if let Some(vel) = prot
            .get("stop_settling_velocity_rad_per_s")
            .and_then(Value::as_f64)
            .filter(|v| v.is_finite() && *v > 0.0)
        {
            let v = vel as f32;
            max_vel = Some(max_vel.map_or(v, |cur| cur.max(v)));
        }
        if let Some(ms) = prot
            .get("settled_confirm_ms")
            .and_then(Value::as_u64)
            .and_then(|v| u32::try_from(v).ok())
            .filter(|&v| v > 0)
        {
            max_confirm_ms = Some(max_confirm_ms.map_or(ms, |cur| cur.max(ms)));
        }
    }
    if let Some(v) = max_vel {
        timing.settle_velocity_threshold_rad_per_s = v;
    }
    if let Some(ms) = max_confirm_ms {
        timing.settle_timeout_ms = ms;
    }
    timing.validate().context("validate KernelTimingConfig")?;
    Ok(timing)
}

/// Seals a real-hardware `TargetDomain::Board` release, atomically writing both
/// `active-release.bin` and `/etc/onboard/robot-core.json` (or configured output paths).
pub fn seal_board_release(cfg: &SealReleaseConfig) -> Result<SealReleaseOutcome> {
    ensure!(cfg.revision >= 1, "release revision must be >= 1");
    let resolved = load_verified_topology_and_limits(
        &cfg.topology_path,
        Some(&cfg.limits_path),
        TopologyLoadOptions {
            require_body_limits: true,
            ..TopologyLoadOptions::default()
        },
    )
    .context("validate topology.json and limits.json")?;
    let limits_bytes = read_regular_bounded(&cfg.limits_path, MAX_MANIFEST_BYTES, "limits.json")?;
    let limits_sha = resolved
        .limits_sha256
        .unwrap_or_else(|| sha256_bytes(&limits_bytes));
    let calibration_sha = match cfg.calibration_sha256 {
        Some(digest) => {
            ensure!(digest != [0u8; 32], "calibration_sha256 must be non-zero");
            digest
        }
        None => {
            let cal_bytes = read_regular_bounded(
                &cfg.calibration_path,
                MAX_CALIBRATION_BYTES,
                "calibration file",
            )?;
            sha256_bytes(&cal_bytes)
        }
    };

    let (limits_kp, limits_kd) = extract_base_gains_from_limits(&limits_bytes);
    let base_kp = cfg.base_kp_gain.or(limits_kp);
    let base_kd = cfg.base_kd_gain.or(limits_kd);

    let period_ns = cfg.control_period_ns.unwrap_or_else(|| {
        if resolved.control_hz > 0 {
            1_000_000_000u64 / u64::from(resolved.control_hz)
        } else {
            CONTROL_PERIOD_NS
        }
    });
    let preimage = encode_platform_digest_preimage(
        &resolved.topology_sha256,
        &calibration_sha,
        &limits_sha,
        period_ns,
    );
    let platform_digest = sha256_bytes(&preimage);

    let catalog = load_skill_catalog(&cfg.skills_dir).with_context(|| {
        format!(
            "load verified skill catalog from {}",
            cfg.skills_dir.display()
        )
    })?;
    let catalog_digest = catalog.catalog_digest();
    let profiles = verify_and_load_skill_profiles(&cfg.skills_dir, &catalog)?;
    let timing = derive_timing(period_ns, &profiles)?;
    let joint_names = resolved.body_joint_names();
    let allowed_body_mask = topology_body_mask(joint_names.len());
    let runtime_skills_dir = cfg
        .runtime_skills_dir
        .as_deref()
        .unwrap_or(cfg.skills_dir.as_path());

    let manifest_opt = match cfg.control_manifest_path.as_ref() {
        Some(explicit) => {
            ensure!(
                explicit.is_file(),
                "explicit control_manifest_path not found: {}",
                explicit.display()
            );
            Some(explicit.clone())
        }
        None => locate_control_manifest(&cfg.skills_dir),
    };
    let (policies, manifest_approval_digest, catalog_generation) =
        if let Some(manifest_path) = manifest_opt {
            let manifest_raw =
                read_regular_bounded(&manifest_path, MAX_MANIFEST_BYTES, "control-manifest.json")?;
            let (pols, manifest_approval, manifest_gen) = project_board_policies(
                &manifest_path,
                &cfg.skills_dir,
                runtime_skills_dir,
                &catalog,
                &profiles,
                base_kp,
                base_kd,
                allowed_body_mask,
                cfg.allow_board_trial,
                &cfg.allow_unverified_skills,
            )?;
            ensure!(
                manifest_approval != [0u8; 32],
                "control-manifest.json approval_digest_sha256 must be non-zero"
            );
            verify_factory_release_metadata(
                &cfg.skills_dir,
                &manifest_path,
                &manifest_raw,
                manifest_gen,
                &catalog,
                cfg.allow_board_trial,
            )?;
            (
                pols,
                Some(format_hex_32(&manifest_approval)),
                cfg.catalog_generation.unwrap_or(manifest_gen),
            )
        } else {
            ensure!(
                cfg.allow_unverified_skills.is_empty(),
                "--allow-unverified-skill requires a control-manifest.json"
            );
            (Vec::new(), None, cfg.catalog_generation.unwrap_or(1))
        };
    ensure!(catalog_generation >= 1, "catalog_generation must be >= 1");
    let approval_digest = compute_approval_digest_v1(
        &platform_digest,
        &catalog_digest,
        &timing,
        &policies,
        cfg.allow_board_trial,
    )
    .context("compute canonical v1 approval_digest")?;
    if let Some(expected_approval) = cfg.approval_digest {
        ensure!(
            expected_approval == approval_digest,
            "explicit approval_digest ({}) disagrees with canonical v1 policy approval_digest ({})",
            format_hex_32(&expected_approval),
            format_hex_32(&approval_digest),
        );
    }
    ensure!(
        approval_digest != [0u8; 32],
        "sealed approval_digest must be non-zero"
    );

    let active_release = ActiveRelease {
        revision: cfg.revision,
        platform_digest,
        catalog_digest,
        approval_digest,
        catalog_generation,
    };

    let core_config = CoreConfig {
        schema_version: 1,
        hal_rt_socket: cfg.hal_rt_socket.clone(),
        control_socket: cfg.control_socket.clone(),
        active_release_path: cfg.runtime_active_release_path.clone(),
        app_uid: cfg.app_uid,
        app_user: cfg.app_user.clone(),
        hal_uid: cfg.hal_uid,
        hal_user: cfg.hal_user.clone(),
        target_domain: TargetDomain::Board,
        enable_gimbal: resolved.gimbal.is_present(),
        require_rt_scheduling: true,
        timing,
        ort_library_path: cfg.ort_library_path.clone(),
        topology_path: cfg
            .runtime_topology_path
            .clone()
            .unwrap_or_else(|| cfg.topology_path.clone()),
        resolved_limits_path: Some(
            cfg.runtime_limits_path
                .clone()
                .unwrap_or_else(|| cfg.limits_path.clone()),
        ),
        joint_names: joint_names.clone(),
        topology_sha256: format_hex_32(&resolved.topology_sha256),
        calibration_sha256: format_hex_32(&calibration_sha),
        resolved_limits_sha256: format_hex_32(&limits_sha),
        approval_digest_sha256: format_hex_32(&active_release.approval_digest),
        trial_override: cfg.allow_board_trial,
        policies,
    };

    if let Some(parent) = cfg.output_release_path.parent()
        && !parent.as_os_str().is_empty()
    {
        fs::create_dir_all(parent)
            .with_context(|| format!("create parent dir {}", parent.display()))?;
    }
    persist_active_release(&cfg.output_release_path, &active_release).with_context(|| {
        format!(
            "write active-release.bin at {}",
            cfg.output_release_path.display()
        )
    })?;
    let core_json = serde_json::to_vec_pretty(&core_config).context("serialize CoreConfig")?;
    write_atomic_json(&cfg.output_core_config_path, &core_json)?;

    Ok(SealReleaseOutcome {
        ok: true,
        revision: active_release.revision,
        catalog_generation: active_release.catalog_generation,
        platform_digest: format_hex_32(&active_release.platform_digest),
        catalog_digest: format_hex_32(&active_release.catalog_digest),
        approval_digest: format_hex_32(&active_release.approval_digest),
        output_release_path: cfg.output_release_path.display().to_string(),
        output_core_config_path: cfg.output_core_config_path.display().to_string(),
        joint_count: joint_names.len(),
        enable_gimbal: core_config.enable_gimbal,
        policy_count: core_config.policies.len(),
        trial_override: cfg.allow_board_trial,
        manifest_approval_digest,
    })
}
