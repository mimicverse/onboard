// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Board policy manifest verification and projection helpers for [`crate::seal`].

use std::{
    collections::{BTreeMap, BTreeSet},
    fs,
    path::{Component, Path, PathBuf},
};

use anyhow::{Context, Result, bail, ensure};
use onboard_hardware_sdk::hex::parse_hex_32;
use onboard_robot_control_sdk::{DefaultActuationConfig, PolicyConfigEntry};
use onboard_skill_sdk::LoadedSkillCatalog;
use serde_json::{Map, Value, json};
use sha2::{Digest, Sha256};

pub(crate) const MAX_MANIFEST_BYTES: u64 = 4 * 1024 * 1024;

pub(crate) fn read_regular_bounded(path: &Path, max_bytes: u64, label: &str) -> Result<Vec<u8>> {
    let meta = fs::symlink_metadata(path)
        .with_context(|| format!("inspect {label} at {}", path.display()))?;
    ensure!(
        meta.file_type().is_file(),
        "{label} must be a regular file: {}",
        path.display()
    );
    ensure!(
        meta.len() <= max_bytes,
        "{label} exceeds {max_bytes} bytes ({}): {}",
        meta.len(),
        path.display()
    );
    fs::read(path).with_context(|| format!("read {label} at {}", path.display()))
}

pub(crate) fn sha256_bytes(bytes: &[u8]) -> [u8; 32] {
    Sha256::digest(bytes).into()
}

/// Policy keys permitted in `robot-core.json::policies[]` (matches `PolicyConfigEntry`).
const CORE_POLICY_KEYS: &[&str] = &[
    "policy_id",
    "model_path",
    "contract_path",
    "entry_digest_sha256",
    "model_sha256",
    "contract_sha256",
    "reference_sha256",
    "board_motion_allowed",
    "reference_path",
    "motion_contract",
    "traversal",
    "reference_limits",
    "phase_ramp_duration_ms",
    "tracking_angular_speed_rad_per_s",
    "channels",
    "stop_behavior",
    "entry_gate",
    "settling",
    "joint_mapping",
    "default_actuation",
    "safety_reflex",
];

/// Known release-manifest metadata fields excluded when projecting to `robot-core.json`.
const MANIFEST_ONLY_KEYS: &[&str] = &[
    "physical_effect_passed",
    "qualification_scope",
    "sim_load_allowed",
    "receiver_policy_id",
];

struct BundlePolicyDigests {
    model: [u8; 32],
    contract: [u8; 32],
    reference: Option<[u8; 32]>,
}

fn resolve_manifest_member(
    raw_rel: &str,
    manifest_dir: &Path,
    skills_dir: &Path,
) -> Result<(PathBuf, PathBuf)> {
    let rel = Path::new(raw_rel);
    ensure!(
        !rel.as_os_str().is_empty()
            && !rel.is_absolute()
            && rel.components().all(|c| matches!(c, Component::Normal(_))),
        "control-manifest member path must be clean relative: {raw_rel:?}"
    );
    let in_manifest = manifest_dir.join(rel);
    if in_manifest.is_file() {
        let rel_to_skills = in_manifest
            .strip_prefix(skills_dir)
            .unwrap_or(rel)
            .to_path_buf();
        return Ok((in_manifest, rel_to_skills));
    }
    let in_skills = skills_dir.join(rel);
    if in_skills.is_file() {
        return Ok((in_skills, rel.to_path_buf()));
    }
    bail!(
        "control-manifest member {raw_rel:?} not found under {}",
        skills_dir.display()
    )
}

fn scale_gain(label: &str, target: f64, base: Option<f64>) -> Result<f32> {
    if target == 0.0 {
        return Ok(0.0);
    }
    let Some(b) = base.filter(|&v| v > 0.0) else {
        bail!("cannot scale non-zero {label}={target} without positive base {label}");
    };
    let ratio = (target / b) as f32;
    ensure!(
        ratio.is_finite() && ratio >= 0.0,
        "computed {label} scale {ratio} is invalid"
    );
    Ok(ratio)
}

fn project_default_actuation(
    entry: &mut Map<String, Value>,
    sid: &str,
    profile: Option<&Map<String, Value>>,
    base_kp: Option<f64>,
    base_kd: Option<f64>,
) -> Result<()> {
    if entry.contains_key("default_actuation") || (base_kp.is_none() && base_kd.is_none()) {
        return Ok(());
    }
    let prof = profile.with_context(|| {
        format!("policy {sid:?} missing control_profile.json while base gains are configured")
    })?;
    let act = prof
        .get("actuation")
        .and_then(Value::as_object)
        .with_context(|| {
            format!("policy {sid:?} missing actuation object in control_profile.json")
        })?;
    let kp = act
        .get("kp_gain")
        .and_then(Value::as_f64)
        .filter(|v| v.is_finite() && *v >= 0.0)
        .with_context(|| format!("policy {sid:?} invalid actuation.kp_gain"))?;
    let kd = act
        .get("kd_gain")
        .and_then(Value::as_f64)
        .filter(|v| v.is_finite() && *v >= 0.0)
        .with_context(|| format!("policy {sid:?} invalid actuation.kd_gain"))?;
    let default_act = DefaultActuationConfig {
        active_mask: None,
        kp_scale: Some(scale_gain("kp_gain", kp, base_kp)?),
        kd_scale: Some(scale_gain("kd_gain", kd, base_kd)?),
    };
    entry.insert("default_actuation".into(), json!(default_act));
    Ok(())
}

fn verify_bundle_policy_artifacts(
    sid: &str,
    obj: &Map<String, Value>,
    catalog: &LoadedSkillCatalog,
    allow_board_trial: bool,
    allow_unverified_skills: &BTreeSet<String>,
) -> Result<BundlePolicyDigests> {
    let bundle = catalog
        .get(sid)
        .with_context(|| format!("policy {sid:?} is missing from verified .skill catalog"))?;
    bundle
        .verification
        .validate_for_entry(&bundle.entry_digest)
        .map_err(|e| anyhow::anyhow!("policy {sid:?} verification.pb invalid: {e}"))?;
    let entry_hex = obj
        .get("entry_digest_sha256")
        .and_then(Value::as_str)
        .with_context(|| format!("policy {sid:?} missing entry_digest_sha256"))?;
    let manifest_entry = parse_hex_32(entry_hex)
        .map_err(|_| anyhow::anyhow!("policy {sid:?} invalid entry_digest_sha256"))?;
    ensure!(
        manifest_entry == bundle.entry_digest,
        "policy {sid:?} entry_digest_sha256 disagrees with verified .skill bundle"
    );
    if !allow_board_trial {
        ensure!(
            bundle.verification.passed
                && bundle.verification.physical_effect_passed
                && bundle.verification.board_motion_allowed,
            "policy {sid:?} lacks verified board approval in .skill verification.pb (use --allow-board-trial only for explicit board trials)"
        );
    } else if !allow_unverified_skills.contains(sid) {
        ensure!(
            bundle.verification.passed && bundle.verification.physical_effect_passed,
            "policy {sid:?} failed formal verification or physical-effect evaluation in .skill verification.pb (pass --allow-unverified-skill {sid} to explicitly opt in during board trial)"
        );
    }
    let bp = bundle
        .entry
        .policy
        .as_ref()
        .with_context(|| format!("policy {sid:?} .skill bundle missing policy metadata"))?;
    let model: [u8; 32] = bp
        .model_artifact_ref
        .as_ref()
        .and_then(|r| <[u8; 32]>::try_from(r.sha256.as_slice()).ok())
        .with_context(|| format!("policy {sid:?} .skill bundle missing model sha256"))?;
    let contract: [u8; 32] = bp
        .policy_io_contract
        .as_ref()
        .and_then(|r| <[u8; 32]>::try_from(r.canonical_sha256.as_slice()).ok())
        .with_context(|| format!("policy {sid:?} .skill bundle missing contract sha256"))?;
    let reference = bp
        .reference_artifact_ref
        .as_ref()
        .and_then(|r| <[u8; 32]>::try_from(r.sha256.as_slice()).ok());
    Ok(BundlePolicyDigests {
        model,
        contract,
        reference,
    })
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn project_board_policies(
    manifest_path: &Path,
    skills_dir: &Path,
    runtime_skills_dir: &Path,
    catalog: &LoadedSkillCatalog,
    profiles: &BTreeMap<String, Map<String, Value>>,
    base_kp: Option<f64>,
    base_kd: Option<f64>,
    allowed_body_mask: u32,
    allow_board_trial: bool,
    allow_unverified_skills: &BTreeSet<String>,
) -> Result<(Vec<PolicyConfigEntry>, [u8; 32], u64)> {
    ensure!(
        allow_board_trial || allow_unverified_skills.is_empty(),
        "--allow-unverified-skill requires --allow-board-trial"
    );
    for sid in allow_unverified_skills {
        ensure!(
            catalog.get(sid).is_some(),
            "--allow-unverified-skill {sid:?} does not exist in verified .skill catalog"
        );
    }
    let raw = read_regular_bounded(manifest_path, MAX_MANIFEST_BYTES, "control-manifest.json")?;
    let parsed: Value = serde_json::from_slice(&raw)
        .with_context(|| format!("parse {}", manifest_path.display()))?;
    let doc = parsed
        .as_object()
        .with_context(|| format!("{} must be a JSON object", manifest_path.display()))?;
    let approval_hex = doc
        .get("approval_digest_sha256")
        .and_then(Value::as_str)
        .with_context(|| format!("{} missing approval_digest_sha256", manifest_path.display()))?;
    let approval_digest = parse_hex_32(approval_hex).map_err(|_| {
        anyhow::anyhow!("invalid approval_digest_sha256 hex in control-manifest.json")
    })?;
    let catalog_generation = doc
        .get("catalog_generation")
        .and_then(Value::as_u64)
        .filter(|&g| g >= 1)
        .with_context(|| {
            format!(
                "{} requires catalog_generation >= 1",
                manifest_path.display()
            )
        })?;
    let raw_policies = doc
        .get("policies")
        .and_then(Value::as_array)
        .with_context(|| format!("{} missing policies array", manifest_path.display()))?;

    let manifest_dir = manifest_path.parent().unwrap_or(skills_dir);
    let mut policies = Vec::with_capacity(raw_policies.len());
    for item in raw_policies {
        let obj = item
            .as_object()
            .context("control-manifest policy entry must be a JSON object")?;
        let sid = obj
            .get("policy_id")
            .and_then(Value::as_str)
            .filter(|s| !s.trim().is_empty())
            .context("control-manifest policy entry requires non-empty policy_id")?;
        let unknown: Vec<&String> = obj
            .keys()
            .filter(|k| {
                !CORE_POLICY_KEYS.contains(&k.as_str()) && !MANIFEST_ONLY_KEYS.contains(&k.as_str())
            })
            .collect();
        ensure!(
            unknown.is_empty(),
            "policy {sid:?} contains unknown control-manifest keys: {unknown:?}"
        );
        ensure!(
            obj.get("board_motion_allowed").and_then(Value::as_bool) == Some(true),
            "policy {sid:?} lacks board_motion_allowed=true required for board target domain"
        );
        let digests = verify_bundle_policy_artifacts(
            sid,
            obj,
            catalog,
            allow_board_trial,
            allow_unverified_skills,
        )?;
        let mut entry: Map<String, Value> = obj
            .iter()
            .filter(|(k, _)| CORE_POLICY_KEYS.contains(&k.as_str()))
            .map(|(k, v)| (k.clone(), v.clone()))
            .collect();
        for (path_key, sha_key, required, bundle_sha) in [
            ("model_path", "model_sha256", true, Some(digests.model)),
            (
                "contract_path",
                "contract_sha256",
                true,
                Some(digests.contract),
            ),
            (
                "reference_path",
                "reference_sha256",
                false,
                digests.reference,
            ),
        ] {
            if let Some(raw_rel) = entry
                .get(path_key)
                .and_then(Value::as_str)
                .map(str::to_owned)
            {
                let (disk_path, rel_to_skills) =
                    resolve_manifest_member(&raw_rel, manifest_dir, skills_dir)?;
                let expected_hex = entry
                    .get(sha_key)
                    .and_then(Value::as_str)
                    .with_context(|| format!("policy {sid:?} missing {sha_key}"))?;
                let expected_dig = parse_hex_32(expected_hex)
                    .map_err(|_| anyhow::anyhow!("policy {sid:?} invalid {sha_key}"))?;
                if let Some(verified_dig) = bundle_sha {
                    ensure!(
                        expected_dig == verified_dig,
                        "policy {sid:?} {sha_key} disagrees with verified .skill bundle"
                    );
                }
                let actual_dig = sha256_bytes(&fs::read(&disk_path).with_context(|| {
                    format!("read policy {sid:?} {path_key} at {}", disk_path.display())
                })?);
                ensure!(
                    actual_dig == expected_dig,
                    "policy {sid:?} {path_key} SHA-256 mismatch"
                );
                entry.insert(
                    path_key.into(),
                    Value::String(
                        runtime_skills_dir
                            .join(rel_to_skills)
                            .to_string_lossy()
                            .into_owned(),
                    ),
                );
            } else if required || bundle_sha.is_some() {
                bail!("policy {sid:?} missing required {path_key}");
            }
        }
        project_default_actuation(&mut entry, sid, profiles.get(sid), base_kp, base_kd)?;
        let typed: PolicyConfigEntry = serde_json::from_value(Value::Object(entry))
            .with_context(|| format!("validate PolicyConfigEntry for {sid:?}"))?;
        if let Some(act) = typed.default_actuation {
            act.validate_for_topology(allowed_body_mask)
                .with_context(|| format!("validate default_actuation for {sid:?}"))?;
        }
        policies.push(typed);
    }
    Ok((policies, approval_digest, catalog_generation))
}
