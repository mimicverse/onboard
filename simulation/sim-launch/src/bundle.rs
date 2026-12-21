// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Layer-1b single-pass `control-manifest.json` loading via typed `onboard-robot-control-sdk`
//! schemas (`PolicyConfigEntry`, `DefaultActuationConfig`), `onboard-skill-sdk` catalog
//! cross-verification, canonical pose collection, and immutable `simulation_bundle` construction.

use std::{
    collections::{BTreeMap, BTreeSet},
    fs,
    path::{Path, PathBuf},
};

use anyhow::{Context, Result, bail, ensure};
use onboard_robot_control_sdk::config::{DefaultActuationConfig, PolicyConfigEntry};
use onboard_sim_engine::contracts::{
    NormalizedEntryPose, is_valid_hex64, normalize_entry_pose, read_regular_nofollow, sha256_hex,
};
use onboard_skill_sdk::{
    MAX_BUNDLE_BYTES, compute_catalog_digest, load_skill_catalog, skill_archive_stem,
};
use serde_json::{Map, Value, json};

use crate::{
    bundle_archive::{
        encode_filtered_pose_bytes, load_json_object, load_skill_profiles, normalized_pose_to_json,
        sorted_dir_entries, verify_library_release_manifests, verify_unpacked_skill_against_bundle,
    },
    contracts::{
        MAX_MANIFEST_JSON_BYTES, encode_hex, is_symlink_path, locate_control_manifest,
        resolve_bundles_root, resolve_manifest_member, resolve_skill_dir, verify_file_sha256,
    },
};

/// Explicit release-manifest metadata excluded from `robot-core.json`; any OTHER unknown key
/// fails closed inside `onboard_robot_control_sdk::config::PolicyConfigEntry` (`deny_unknown_fields`).
const RELEASE_METADATA_ONLY_KEYS: &[&str] = &[
    "physical_effect_passed",
    "qualification_scope",
    "sim_load_allowed",
    "receiver_policy_id",
];

/// Canonical pose file reference (`path` + SHA-256 hex).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct CanonicalPoseEntry {
    pub path: PathBuf,
    pub sha256: String,
}

/// Verified `control-manifest.json` bundle tuple `(policies, approval_digest_sha256, catalog_generation)`.
pub type ControlManifestBundle = (Vec<PolicyConfigEntry>, String, u64);

/// Single-pass verified skills, normalized poses, digests, and immutable simulation projection.
#[derive(Clone, Debug)]
pub struct SkillsBundle {
    pub policies: Vec<PolicyConfigEntry>,
    pub joint_names: Vec<String>,
    pub catalog_digest: [u8; 32],
    pub canonical_poses: BTreeMap<String, CanonicalPoseEntry>,
    pub approval_digest_sha256: Option<String>,
    pub catalog_generation: Option<u64>,
    pub profiles: BTreeMap<String, Map<String, Value>>,
    pub control_manifest_sha256: Option<String>,
    pub simulation_bundle: Option<Value>,
}

fn scale_gain_independent(label: &str, target: f64, base: Option<f64>) -> Result<f32> {
    if target == 0.0 {
        return Ok(0.0);
    }
    let Some(b) = base.filter(|&v| v > 0.0) else {
        bail!("cannot express non-zero target {label}={target} from base {label}={base:?}");
    };
    Ok((target / b) as f32)
}

fn attach_actuation_from_profile(
    policy_entry: &mut PolicyConfigEntry,
    profile: Option<&Map<String, Value>>,
    base_kp_gain: Option<f64>,
    base_kd_gain: Option<f64>,
) -> Result<()> {
    if policy_entry.default_actuation.is_some()
        || (base_kp_gain.is_none() && base_kd_gain.is_none())
    {
        return Ok(());
    }
    let sid = policy_entry.policy_id.as_str();
    let prof = profile.with_context(|| format!("skill {sid:?} missing control_profile.json"))?;
    let act = prof
        .get("actuation")
        .and_then(Value::as_object)
        .with_context(|| format!("skill {sid:?} missing actuation in control_profile.json"))?;
    let kp = act
        .get("kp_gain")
        .and_then(Value::as_f64)
        .filter(|v| v.is_finite() && *v >= 0.0)
        .with_context(|| format!("skill {sid:?} has invalid kp_gain/kd_gain"))?;
    let kd = act
        .get("kd_gain")
        .and_then(Value::as_f64)
        .filter(|v| v.is_finite() && *v >= 0.0)
        .with_context(|| format!("skill {sid:?} has invalid kp_gain/kd_gain"))?;
    policy_entry.default_actuation = Some(DefaultActuationConfig {
        active_mask: None,
        kp_scale: Some(scale_gain_independent("kp_gain", kp, base_kp_gain)?),
        kd_scale: Some(scale_gain_independent("kd_gain", kd, base_kd_gain)?),
    });
    Ok(())
}

fn project_manifest_policy_entry(
    item: &Map<String, Value>,
    manifest_dir: &Path,
    skills_dir: &Path,
    profiles: &BTreeMap<String, Map<String, Value>>,
    base_kp_gain: Option<f64>,
    base_kd_gain: Option<f64>,
) -> Result<PolicyConfigEntry> {
    let sid = item
        .get("policy_id")
        .and_then(Value::as_str)
        .context("control-manifest policy entry requires string policy_id")?;
    ensure!(
        !sid.trim().is_empty(),
        "control-manifest policy_id must be non-empty"
    );
    if let Some(v) = item.get("physical_effect_passed") {
        ensure!(
            v.is_boolean(),
            "policy {sid:?} physical_effect_passed must be a bool"
        );
    }
    ensure!(
        item.get("board_motion_allowed")
            .is_some_and(Value::is_boolean),
        "policy {sid:?} requires boolean board_motion_allowed"
    );

    let mut filtered = Map::new();
    for (k, v) in item {
        if !RELEASE_METADATA_ONLY_KEYS.contains(&k.as_str()) {
            filtered.insert(k.clone(), v.clone());
        }
    }
    for path_key in ["model_path", "contract_path", "reference_path"] {
        if let Some(raw_rel) = filtered
            .get(path_key)
            .and_then(Value::as_str)
            .map(str::to_owned)
        {
            let resolved = resolve_manifest_member(&raw_rel, manifest_dir, skills_dir)?;
            filtered.insert(
                path_key.to_owned(),
                Value::String(resolved.to_string_lossy().into_owned()),
            );
        }
    }

    let mut entry: PolicyConfigEntry = serde_json::from_value(Value::Object(filtered))
        .with_context(|| {
            format!("policy {sid:?} failed typed PolicyConfigEntry schema validation")
        })?;

    ensure!(
        is_valid_hex64(&entry.model_sha256),
        "policy {sid:?} requires valid model_sha256"
    );
    let _ = verify_file_sha256(
        &entry.model_path,
        &entry.model_sha256,
        &format!("{sid}.model_path"),
    )?;
    ensure!(
        is_valid_hex64(&entry.contract_sha256),
        "policy {sid:?} requires valid contract_sha256"
    );
    let _ = verify_file_sha256(
        &entry.contract_path,
        &entry.contract_sha256,
        &format!("{sid}.contract_path"),
    )?;
    ensure!(
        is_valid_hex64(&entry.entry_digest_sha256),
        "policy {sid:?} requires valid entry_digest_sha256"
    );

    match (&entry.reference_path, &entry.reference_sha256) {
        (Some(rp), Some(dig)) => {
            ensure!(
                is_valid_hex64(dig),
                "policy {sid:?} requires valid reference_sha256"
            );
            let _ = verify_file_sha256(rp, dig, &format!("{sid}.reference_path"))?;
        }
        (Some(_), None) => bail!("policy {sid:?} requires valid reference_sha256"),
        (None, Some(_)) => bail!("policy {sid:?} sets reference_sha256 without reference_path"),
        (None, None) => {}
    }

    attach_actuation_from_profile(&mut entry, profiles.get(sid), base_kp_gain, base_kd_gain)?;
    Ok(entry)
}

/// Loads authoritative `control-manifest.json` `(policies, approval_digest_sha256, catalog_generation)`.
pub fn load_control_manifest_bundle(
    skills_dir: &Path,
    base_kp_gain: Option<f64>,
    base_kd_gain: Option<f64>,
    profiles: Option<&BTreeMap<String, Map<String, Value>>>,
) -> Result<Option<ControlManifestBundle>> {
    let Some(manifest_path) = locate_control_manifest(skills_dir)? else {
        return Ok(None);
    };
    let raw = read_regular_nofollow(&manifest_path, MAX_MANIFEST_JSON_BYTES)
        .with_context(|| format!("read control-manifest.json {}", manifest_path.display()))?;
    load_control_manifest_bundle_from_bytes(
        &manifest_path,
        &raw,
        skills_dir,
        base_kp_gain,
        base_kd_gain,
        profiles,
    )
    .map(Some)
}

fn load_control_manifest_bundle_from_bytes(
    manifest_path: &Path,
    raw: &[u8],
    skills_dir: &Path,
    base_kp_gain: Option<f64>,
    base_kd_gain: Option<f64>,
    profiles: Option<&BTreeMap<String, Map<String, Value>>>,
) -> Result<ControlManifestBundle> {
    let parsed: Value = serde_json::from_slice(raw)
        .with_context(|| format!("parse control-manifest.json {}", manifest_path.display()))?;
    let doc = parsed.as_object().with_context(|| {
        format!(
            "control-manifest.json at {} must be a JSON object",
            manifest_path.display()
        )
    })?;
    let raw_policies = doc
        .get("policies")
        .and_then(Value::as_array)
        .filter(|a| !a.is_empty())
        .with_context(|| {
            format!(
                "control-manifest.json at {} has no policies",
                manifest_path.display()
            )
        })?;
    let approval = doc
        .get("approval_digest_sha256")
        .and_then(Value::as_str)
        .filter(|s| is_valid_hex64(s))
        .with_context(|| {
            format!(
                "control-manifest.json at {} requires valid approval_digest_sha256",
                manifest_path.display()
            )
        })?
        .to_owned();
    let catalog_gen = doc
        .get("catalog_generation")
        .and_then(Value::as_u64)
        .filter(|&g| g >= 1)
        .with_context(|| {
            format!(
                "control-manifest.json at {} requires catalog_generation >= 1",
                manifest_path.display()
            )
        })?;

    let owned_profiles;
    let loaded_profiles = match profiles {
        Some(p) => p,
        None => {
            owned_profiles = load_skill_profiles(Some(skills_dir))?;
            &owned_profiles
        }
    };
    let manifest_dir = manifest_path.parent().unwrap_or(skills_dir);
    let mut resolved = Vec::with_capacity(raw_policies.len());
    for item in raw_policies {
        let obj = item
            .as_object()
            .with_context(|| format!("invalid policy entry in {}", manifest_path.display()))?;
        resolved.push(project_manifest_policy_entry(
            obj,
            manifest_dir,
            skills_dir,
            loaded_profiles,
            base_kp_gain,
            base_kd_gain,
        )?);
    }
    Ok((resolved, approval, catalog_gen))
}

type CollectedPosesAndJoints = (
    BTreeMap<String, CanonicalPoseEntry>,
    BTreeMap<String, NormalizedEntryPose>,
    Vec<String>,
);

fn collect_canonical_poses_and_joints(
    skills_dir: &Path,
    filtered_poses_dir: Option<&Path>,
    expected_skill_ids: &BTreeSet<String>,
) -> Result<CollectedPosesAndJoints> {
    let mut canonical_poses = BTreeMap::new();
    let mut normalized_poses = BTreeMap::new();
    let mut joint_names: Vec<String> = Vec::new();
    let bundles_root = resolve_bundles_root(skills_dir)?;

    for entry in sorted_dir_entries(&bundles_root)? {
        let Some(skill_id) = entry.file_name().and_then(|n| n.to_str()) else {
            continue;
        };
        if !entry.is_dir() || skill_id.starts_with('.') {
            continue;
        }
        ensure!(
            expected_skill_ids.contains(skill_id),
            "skills directory contains unapproved skill {skill_id:?}"
        );
        let pose_path = entry.join("entry_pose.json");
        ensure!(
            pose_path.is_file(),
            "skill {skill_id:?} missing entry_pose.json in {}",
            entry.display()
        );
        let pose_bytes = read_regular_nofollow(&pose_path, MAX_MANIFEST_JSON_BYTES)
            .with_context(|| format!("read entry_pose.json for {skill_id:?}"))?;
        let pose_val: Value = serde_json::from_slice(&pose_bytes)
            .with_context(|| format!("skill {skill_id:?} has invalid entry_pose.json"))?;
        let norm_pose = normalize_entry_pose(&pose_val)
            .with_context(|| format!("skill {skill_id:?} has invalid entry_pose.json"))?;
        let filtered = encode_filtered_pose_bytes(&norm_pose);
        if let Some(out_dir) = filtered_poses_dir {
            fs::create_dir_all(out_dir)?;
            let dst = out_dir.join(format!("{skill_id}.json"));
            fs::write(&dst, &filtered)?;
            canonical_poses.insert(
                skill_id.to_owned(),
                CanonicalPoseEntry {
                    path: fs::canonicalize(&dst).unwrap_or(dst),
                    sha256: sha256_hex(&filtered),
                },
            );
        } else {
            canonical_poses.insert(
                skill_id.to_owned(),
                CanonicalPoseEntry {
                    path: fs::canonicalize(&pose_path).unwrap_or(pose_path.clone()),
                    sha256: sha256_hex(&pose_bytes),
                },
            );
        }
        normalized_poses.insert(skill_id.to_owned(), norm_pose);

        if joint_names.is_empty()
            && let Some(order) = pose_val.get("joint_order").and_then(Value::as_array)
            && !order.is_empty()
        {
            joint_names = order
                .iter()
                .filter_map(Value::as_str)
                .map(str::to_owned)
                .collect();
        }
        if joint_names.is_empty() {
            for cname in ["policy_io_contract.json", "policy-contract.json"] {
                let cpath = entry.join(cname);
                if cpath.is_file()
                    && let Some(cdoc) = load_json_object(&cpath)
                {
                    let order = cdoc
                        .get("action_joints")
                        .and_then(Value::as_array)
                        .filter(|a| !a.is_empty())
                        .or_else(|| {
                            cdoc.get("position_joints")
                                .and_then(Value::as_array)
                                .filter(|a| !a.is_empty())
                        });
                    if let Some(arr) = order {
                        joint_names = arr
                            .iter()
                            .filter_map(Value::as_str)
                            .map(str::to_owned)
                            .collect();
                        break;
                    }
                }
            }
        }
    }

    let found_ids: BTreeSet<String> = canonical_poses.keys().cloned().collect();
    if found_ids != *expected_skill_ids {
        let missing: Vec<&String> = expected_skill_ids.difference(&found_ids).collect();
        let extra: Vec<&String> = found_ids.difference(expected_skill_ids).collect();
        bail!("canonical poses disagree with manifest (missing={missing:?}, extra={extra:?})");
    }

    Ok((canonical_poses, normalized_poses, joint_names))
}

fn build_simulation_bundle_projection(
    policies: &[PolicyConfigEntry],
    profiles: &BTreeMap<String, Map<String, Value>>,
    canonical_poses: &BTreeMap<String, CanonicalPoseEntry>,
    normalized_poses: &BTreeMap<String, NormalizedEntryPose>,
    catalog_generation: u64,
    approval_digest_sha256: &str,
    control_manifest_sha256: &str,
) -> Result<Value> {
    let mut skills_map = Map::new();
    for pol in policies {
        let sid = pol.policy_id.as_str();
        let prof = profiles.get(sid);
        let act = prof
            .and_then(|p| p.get("actuation"))
            .and_then(Value::as_object)
            .cloned()
            .unwrap_or_default();
        let sim_test = prof
            .and_then(|p| p.get("simulation_test"))
            .filter(|v| v.is_object())
            .cloned()
            .unwrap_or(Value::Null);
        let reflex = match pol.safety_reflex.as_ref() {
            Some(r) => serde_json::to_value(r)?,
            None => Value::Null,
        };
        let channels = match pol.channels.as_ref() {
            Some(ch) => serde_json::to_value(ch)?,
            None => json!([]),
        };
        let cpose = &canonical_poses[sid];
        let npose = &normalized_poses[sid];

        skills_map.insert(
            sid.to_owned(),
            json!({
                "skill_id": sid,
                "completion_kind": prof.and_then(|p| p.get("completion_kind")).and_then(Value::as_str).unwrap_or(""),
                "program_kind": prof.and_then(|p| p.get("program_kind")).and_then(Value::as_str).unwrap_or(""),
                "model_path": pol.model_path.to_string_lossy(),
                "model_sha256": pol.model_sha256,
                "contract_path": pol.contract_path.to_string_lossy(),
                "contract_sha256": pol.contract_sha256,
                "reference_path": pol.reference_path.as_ref().map(|p| p.to_string_lossy().into_owned()),
                "reference_sha256": pol.reference_sha256,
                "entry_pose": normalized_pose_to_json(npose),
                "canonical_pose_path": cpose.path.to_string_lossy(),
                "canonical_pose_sha256": cpose.sha256,
                "channels": channels,
                "actuation": Value::Object(act),
                "safety_reflex": reflex,
                "simulation_test": sim_test,
            }),
        );
    }

    Ok(json!({
        "schema_version": 1,
        "catalog_generation": catalog_generation,
        "approval_digest_sha256": approval_digest_sha256,
        "control_manifest_sha256": control_manifest_sha256,
        "skills": Value::Object(skills_map),
    }))
}

fn has_installed_skills_content(skills_dir: &Path) -> bool {
    let Ok(rd) = fs::read_dir(skills_dir) else {
        return false;
    };
    for entry in rd.flatten() {
        let name = entry.file_name();
        let Some(name_s) = name.to_str() else {
            return true;
        };
        if name_s.starts_with('.') {
            continue;
        }
        let path = entry.path();
        if name_s == "skills" && path.is_dir() && !is_symlink_path(&path) {
            if let Ok(sub_rd) = fs::read_dir(&path)
                && sub_rd
                    .flatten()
                    .any(|e| !e.file_name().to_str().is_some_and(|s| s.starts_with('.')))
            {
                return true;
            }
            continue;
        }
        return true;
    }
    false
}

/// Single-pass strict discovery & `onboard-skill-sdk`-verified immutable simulation bundle projection.
pub fn discover_skills_bundle(
    skills_dir: Option<&Path>,
    filtered_poses_dir: Option<&Path>,
    base_kp_gain: Option<f64>,
    base_kd_gain: Option<f64>,
) -> Result<SkillsBundle> {
    let empty_catalog_digest = compute_catalog_digest(&[]);
    let Some(dir) = skills_dir.filter(|p| p.is_dir() && has_installed_skills_content(p)) else {
        return Ok(SkillsBundle {
            policies: Vec::new(),
            joint_names: Vec::new(),
            catalog_digest: empty_catalog_digest,
            canonical_poses: BTreeMap::new(),
            approval_digest_sha256: None,
            catalog_generation: None,
            profiles: BTreeMap::new(),
            control_manifest_sha256: None,
            simulation_bundle: None,
        });
    };

    let manifest_path = locate_control_manifest(dir)?.with_context(|| {
        format!(
            "skills directory requires authoritative control-manifest.json in {}",
            dir.display()
        )
    })?;
    let manifest_raw = read_regular_nofollow(&manifest_path, MAX_MANIFEST_JSON_BYTES)?;
    let control_manifest_sha256 = sha256_hex(&manifest_raw);
    let manifest_dir = manifest_path.parent().unwrap_or(dir);

    // Load and cryptographically verify `library.pb` + all `.skill` bundles via `onboard-skill-sdk`.
    let catalog = load_skill_catalog(dir)
        .map_err(|e| anyhow::anyhow!("verify skill catalog {}: {e}", dir.display()))?;
    let sdk_digest = catalog.library_pb_digest().with_context(|| {
        format!(
            "skills directory requires authoritative library.pb in {}",
            dir.display()
        )
    })?;

    // Hash on-disk `.skill` archives (if present) for `library-release-*.json` binding checks,
    // and cross-verify any unpacked `<skill_id>/` member files against the verified SDK bundle.
    let bundles_root = resolve_bundles_root(dir)?;
    let mut archive_digests = BTreeMap::new();
    for path in sorted_dir_entries(&bundles_root)? {
        if path.is_file()
            && let Some(fname) = path.file_name().and_then(|n| n.to_str())
            && let Some(stem) = skill_archive_stem(fname)
        {
            let raw = read_regular_nofollow(&path, MAX_BUNDLE_BYTES as u64)
                .with_context(|| format!("read skill archive {}", path.display()))?;
            archive_digests.insert(stem.to_owned(), sha256_hex(&raw));
        }
    }
    for (sid, skill_bundle) in catalog.skills() {
        let sdir = resolve_skill_dir(sid, manifest_dir, dir)?;
        verify_unpacked_skill_against_bundle(sid, &sdir, skill_bundle)?;
    }

    let profiles = load_skill_profiles(Some(dir))?;
    let (policies, approval_hex, catalog_gen) = load_control_manifest_bundle_from_bytes(
        &manifest_path,
        &manifest_raw,
        dir,
        base_kp_gain,
        base_kd_gain,
        Some(&profiles),
    )?;

    let expected_ids: BTreeSet<String> = policies.iter().map(|p| p.policy_id.clone()).collect();
    // Cross-verify every policy `entry_digest_sha256` against the SDK-verified catalog entry,
    // and reject any unapproved skill bundle present in the catalog.
    for pol in &policies {
        let bundle = catalog.get(&pol.policy_id).with_context(|| {
            format!(
                "policy {:?} in control-manifest.json missing from verified skill catalog",
                pol.policy_id
            )
        })?;
        let actual_entry_hex = encode_hex(&bundle.entry_digest);
        ensure!(
            pol.entry_digest_sha256 == actual_entry_hex,
            "policy {:?} entry_digest_sha256 ({}) disagrees with verified skill catalog ({actual_entry_hex})",
            pol.policy_id,
            pol.entry_digest_sha256
        );
    }
    let extra_catalog: Vec<&String> = catalog
        .skills()
        .keys()
        .filter(|k| !expected_ids.contains(*k))
        .collect();
    ensure!(
        extra_catalog.is_empty(),
        "skills directory contains unapproved skill bundles: {extra_catalog:?}"
    );

    let (canonical_poses, normalized_poses, joint_names) =
        collect_canonical_poses_and_joints(dir, filtered_poses_dir, &expected_ids)?;

    verify_library_release_manifests(
        dir,
        manifest_dir,
        &control_manifest_sha256,
        catalog_gen,
        &encode_hex(&sdk_digest),
        &catalog,
        &archive_digests,
    )?;

    let sim_bundle = build_simulation_bundle_projection(
        &policies,
        &profiles,
        &canonical_poses,
        &normalized_poses,
        catalog_gen,
        &approval_hex,
        &control_manifest_sha256,
    )?;

    Ok(SkillsBundle {
        policies,
        joint_names,
        catalog_digest: sdk_digest,
        canonical_poses,
        approval_digest_sha256: Some(approval_hex),
        catalog_generation: Some(catalog_gen),
        profiles,
        control_manifest_sha256: Some(control_manifest_sha256),
        simulation_bundle: Some(sim_bundle),
    })
}
