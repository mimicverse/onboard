// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Layer-1a verified skill catalog integration (`onboard-skill-sdk`), unpacked-vs-bundle
//! tamper checks, `library-release-*.json` binding verification, pose normalization, and
//! profile timing/actuation extraction.

use std::{
    collections::{BTreeMap, BTreeSet},
    fs,
    path::{Path, PathBuf},
};

use anyhow::{Context, Result, ensure};
use onboard_robot_control_sdk::config::PolicyConfigEntry;
use onboard_sim_engine::contracts::{
    NormalizedEntryPose, normalize_entry_pose, read_regular_nofollow, sha256_hex,
};
use onboard_skill_sdk::{
    LoadedSkillCatalog, MANIFEST_MEMBER, MAX_BUNDLE_BYTES, SkillBundle, VERIFICATION_MEMBER,
    load_skill_catalog,
};
use serde_json::{Map, Value, json};

use crate::contracts::{
    MAX_MANIFEST_JSON_BYTES, encode_hex, is_symlink_path, resolve_bundles_root,
};

pub(crate) fn load_json_object(path: &Path) -> Option<Map<String, Value>> {
    let raw = fs::read(path).ok()?;
    let val: Value = serde_json::from_slice(&raw).ok()?;
    val.as_object().cloned()
}

pub(crate) fn sorted_dir_entries(dir: &Path) -> Result<Vec<PathBuf>> {
    let mut entries: Vec<PathBuf> = fs::read_dir(dir)
        .with_context(|| format!("read_dir {}", dir.display()))?
        .filter_map(|e| e.ok().map(|de| de.path()))
        .collect();
    entries.sort_by(|a, b| a.file_name().cmp(&b.file_name()));
    Ok(entries)
}

fn value_as_string(v: &Value) -> String {
    match v {
        Value::String(s) => s.clone(),
        other => other.to_string(),
    }
}

/// Verifies every member of an authoritative `onboard-skill-sdk` [`SkillBundle`] matches the
/// unpacked `<skill_id>/` directory on disk byte-for-byte (rejecting symlinks via `O_NOFOLLOW`).
pub fn verify_unpacked_skill_against_bundle(
    skill_id: &str,
    skill_dir: &Path,
    bundle: &SkillBundle,
) -> Result<()> {
    let check_member = |member_name: &str, expected_bytes: &[u8], required: bool| -> Result<()> {
        let unpacked = skill_dir.join(member_name);
        ensure!(
            !is_symlink_path(&unpacked),
            "{skill_id}: unpacked member must not be a symlink: {}",
            unpacked.display()
        );
        if !unpacked.is_file() {
            ensure!(
                !required,
                "{skill_id}: unpacked directory missing archive member {member_name:?} ({})",
                unpacked.display()
            );
            return Ok(());
        }
        let expected_sha = sha256_hex(expected_bytes);
        let unpacked_bytes = read_regular_nofollow(&unpacked, MAX_BUNDLE_BYTES as u64)
            .with_context(|| format!("{skill_id}: read unpacked {member_name}"))?;
        let actual_sha = sha256_hex(&unpacked_bytes);
        ensure!(
            actual_sha == expected_sha,
            "{skill_id}: unpacked {member_name} SHA-256 ({actual_sha}) disagrees with authoritative bundle ({expected_sha})"
        );
        Ok(())
    };

    for (member_name, expected_bytes) in &bundle.artifacts {
        check_member(member_name, expected_bytes, true)?;
    }
    check_member(MANIFEST_MEMBER, &bundle.manifest_raw_bytes, false)?;
    check_member(VERIFICATION_MEMBER, &bundle.verification_raw_bytes, false)?;
    Ok(())
}

/// Verifies optional `library-release-*.json` release manifests against `control-manifest.json`,
/// `library.pb`, and loaded [`LoadedSkillCatalog`] skill entries when present.
pub(crate) fn verify_library_release_manifests(
    skills_dir: &Path,
    manifest_dir: &Path,
    manifest_sha256: &str,
    catalog_gen: u64,
    sdk_digest_hex: &str,
    catalog: &LoadedSkillCatalog,
    archive_digests: &BTreeMap<String, String>,
) -> Result<()> {
    let mut dirs = vec![skills_dir];
    if manifest_dir != skills_dir {
        dirs.push(manifest_dir);
    }
    let mut candidates = Vec::new();
    for dir in dirs {
        for entry in sorted_dir_entries(dir)? {
            if let Some(name) = entry.file_name().and_then(|n| n.to_str())
                && name.starts_with("library-release-")
                && name.ends_with(".json")
            {
                candidates.push(entry);
            }
        }
    }
    for rel_path in candidates {
        let raw = read_regular_nofollow(&rel_path, MAX_MANIFEST_JSON_BYTES).with_context(|| {
            format!(
                "library-release manifest must be a regular non-symlink file: {}",
                rel_path.display()
            )
        })?;
        let parsed: Value = serde_json::from_slice(&raw)
            .with_context(|| format!("parse library-release manifest {}", rel_path.display()))?;
        let doc = parsed.as_object().with_context(|| {
            format!(
                "library-release manifest must be a JSON object: {}",
                rel_path.display()
            )
        })?;

        if let Some(decl_mf) = doc.get("control_manifest_sha256").filter(|v| !v.is_null()) {
            let decl_str = value_as_string(decl_mf);
            ensure!(
                decl_str == manifest_sha256,
                "control-manifest.json SHA-256 ({manifest_sha256}) disagrees with {} ({decl_str})",
                rel_path.display()
            );
        }
        if let Some(decl_gen) = doc.get("catalog_generation").filter(|v| !v.is_null()) {
            let g = decl_gen
                .as_u64()
                .context("library-release catalog_generation must be a non-negative integer")?;
            ensure!(
                g == catalog_gen,
                "control-manifest.json catalog_generation ({catalog_gen}) disagrees with {} ({g})",
                rel_path.display()
            );
        }
        let decl_lib = doc
            .get("library_pb_sha256")
            .filter(|v| !v.is_null() && v.as_str() != Some(""));
        if let Some(lib_val) = decl_lib {
            let lib_str = value_as_string(lib_val);
            ensure!(
                lib_str == sdk_digest_hex,
                "library.pb SHA-256 ({sdk_digest_hex}) disagrees with {} ({lib_str})",
                rel_path.display()
            );
        }
        if let Some(skills_arr) = doc.get("skills").and_then(Value::as_array) {
            for item in skills_arr {
                let Some(obj) = item.as_object() else {
                    continue;
                };
                let sid = obj
                    .get("skill_id")
                    .and_then(Value::as_str)
                    .map(str::trim)
                    .unwrap_or("");
                if let Some(bundle) = catalog.get(sid)
                    && let Some(decl_entry) = obj.get("entry_digest").filter(|v| !v.is_null())
                {
                    let decl_str = value_as_string(decl_entry);
                    let actual_entry = encode_hex(&bundle.entry_digest);
                    ensure!(
                        decl_str == actual_entry,
                        "{sid}: entry_digest ({actual_entry}) disagrees with {} ({decl_str})",
                        rel_path.display()
                    );
                }
                if let Some(actual_sha) = archive_digests.get(sid)
                    && let Some(decl_sha) = obj.get("bundle_sha256").filter(|v| !v.is_null())
                {
                    let decl_str = value_as_string(decl_sha);
                    ensure!(
                        decl_str == *actual_sha,
                        "{sid}: .skill archive SHA-256 ({actual_sha}) disagrees with {} ({decl_str})",
                        rel_path.display()
                    );
                }
            }
        }
    }
    Ok(())
}

/// Computes exact `SD/sdk` `library.pb` catalog digest via canonical `onboard_skill_sdk::load_skill_catalog`.
pub fn compute_sdk_catalog_digest(skills_dir: &Path) -> Result<Option<[u8; 32]>> {
    let catalog = load_skill_catalog(skills_dir)
        .map_err(|e| anyhow::anyhow!("verify skill catalog {}: {e}", skills_dir.display()))?;
    Ok(catalog.library_pb_digest())
}

/// Filters an `entry_pose.json` down to the exact 3 canonical keys required by simulation plant init.
pub fn filter_frozen_pose_bytes(raw_bytes: &[u8]) -> Option<Vec<u8>> {
    let val: Value = serde_json::from_slice(raw_bytes).ok()?;
    let norm = normalize_entry_pose(&val)?;
    Some(encode_filtered_pose_bytes(&norm))
}

pub(crate) fn encode_filtered_pose_bytes(norm: &NormalizedEntryPose) -> Vec<u8> {
    let obj = json!({
        "joint_positions_rad": norm.joint_positions_rad,
        "root_orientation_wxyz": norm.root_orientation_wxyz,
        "root_position_m": norm.root_position_m,
    });
    let mut bytes = serde_json::to_vec(&obj).unwrap_or_default();
    bytes.push(b'\n');
    bytes
}

pub(crate) fn normalized_pose_to_json(norm: &NormalizedEntryPose) -> Value {
    json!({
        "joint_positions_rad": norm.joint_positions_rad,
        "root_position_m": norm.root_position_m,
        "root_orientation_wxyz": norm.root_orientation_wxyz,
        "projected_gravity": norm.projected_gravity,
    })
}

/// Single-pass scan of `<skills>/<id>/control_profile.json` across the skills directory.
pub fn load_skill_profiles(
    skills_dir: Option<&Path>,
) -> Result<BTreeMap<String, Map<String, Value>>> {
    let Some(dir) = skills_dir.filter(|p| p.is_dir()) else {
        return Ok(BTreeMap::new());
    };
    let bundles_root = resolve_bundles_root(dir)?;
    if !bundles_root.is_dir() {
        return Ok(BTreeMap::new());
    }
    let mut profiles = BTreeMap::new();
    for entry in sorted_dir_entries(&bundles_root)? {
        let Some(name) = entry.file_name().and_then(|n| n.to_str()) else {
            continue;
        };
        if !entry.is_dir() || name.starts_with('.') {
            continue;
        }
        let prof_path = entry.join("control_profile.json");
        if prof_path.is_file()
            && let Some(doc) = load_json_object(&prof_path)
        {
            profiles.insert(name.to_owned(), doc);
        }
    }
    Ok(profiles)
}

fn dedup_preserve_order(items: impl IntoIterator<Item = String>) -> Vec<String> {
    let mut seen = BTreeSet::new();
    let mut out = Vec::new();
    for item in items {
        if seen.insert(item.clone()) {
            out.push(item);
        }
    }
    out
}

fn resolve_support_geoms(
    act: &Map<String, Value>,
    base_support_geoms: &[String],
    scene_geom_names: &[String],
    existing_contacts: Option<&Map<String, Value>>,
) -> Vec<String> {
    if let Some(arr) = act.get("support_geoms").and_then(Value::as_array)
        && !arr.is_empty()
    {
        return arr
            .iter()
            .filter_map(Value::as_str)
            .map(str::to_owned)
            .collect();
    }
    let hand_support = act.get("hand_support").and_then(Value::as_bool);
    if hand_support.is_none()
        && let Some(arr) = existing_contacts
            .and_then(|c| c.get("support_geoms"))
            .and_then(Value::as_array)
    {
        return arr
            .iter()
            .filter_map(Value::as_str)
            .map(str::to_owned)
            .collect();
    }
    let hand_unique = dedup_preserve_order(
        base_support_geoms
            .iter()
            .chain(scene_geom_names.iter())
            .filter(|g| {
                let lower = g.to_ascii_lowercase();
                (lower.contains("wrist") || lower.contains("hand")) && lower.ends_with("_col")
            })
            .cloned(),
    );
    let foot_only: Vec<String> = {
        let filtered: Vec<String> = base_support_geoms
            .iter()
            .filter(|g| !hand_unique.contains(*g))
            .cloned()
            .collect();
        if filtered.is_empty() {
            base_support_geoms.to_vec()
        } else {
            filtered
        }
    };
    match hand_support {
        Some(true) => {
            if hand_unique.is_empty() {
                base_support_geoms.to_vec()
            } else {
                dedup_preserve_order(foot_only.into_iter().chain(hand_unique))
            }
        }
        Some(false) => foot_only,
        None => base_support_geoms.to_vec(),
    }
}

/// Builds per-skill `mode_actuation` (`vin`, `delay_steps`, `contacts`) from cached profiles.
pub fn build_mode_actuation_from_skills(
    skills_dir: Option<&Path>,
    policies: &[PolicyConfigEntry],
    base_support_geoms: &[String],
    scene_geom_names: &[String],
    existing_mode_actuation: Option<&Map<String, Value>>,
    profiles: Option<&BTreeMap<String, Map<String, Value>>>,
) -> Result<Map<String, Value>> {
    if policies.is_empty() {
        return Ok(existing_mode_actuation.cloned().unwrap_or_default());
    }
    let owned_profiles;
    let loaded = match profiles {
        Some(p) => p,
        None => {
            owned_profiles = load_skill_profiles(skills_dir)?;
            &owned_profiles
        }
    };
    let mut out = Map::new();
    for pol in policies {
        let sid = pol.policy_id.as_str();
        let prof = loaded
            .get(sid)
            .with_context(|| format!("skill {sid:?} missing control_profile.json"))?;
        let act = prof
            .get("actuation")
            .and_then(Value::as_object)
            .with_context(|| format!("skill {sid:?} missing actuation object"))?;
        let prev = existing_mode_actuation
            .and_then(|m| m.get(sid))
            .and_then(Value::as_object);
        let prev_contacts = prev
            .and_then(|p| p.get("contacts"))
            .and_then(Value::as_object);

        let mut mode_cfg = Map::new();
        if let Some(et) = prev
            .and_then(|p| p.get("entry_targets_rad"))
            .filter(|v| v.is_object())
        {
            mode_cfg.insert("entry_targets_rad".to_owned(), et.clone());
        }
        let vin = act
            .get("voltage_v")
            .and_then(Value::as_f64)
            .filter(|v| v.is_finite() && *v > 0.0)
            .with_context(|| format!("skill {sid:?} requires positive actuation.voltage_v"))?;
        let delay = act
            .get("delay_steps")
            .and_then(Value::as_u64)
            .with_context(|| {
                format!("skill {sid:?} requires non-negative int actuation.delay_steps")
            })?;
        let ccd_iter = act
            .get("ccd_iterations")
            .and_then(Value::as_u64)
            .with_context(|| {
                format!("skill {sid:?} requires non-negative int actuation.ccd_iterations")
            })?;
        let multi_ccd = act
            .get("multi_ccd")
            .and_then(Value::as_bool)
            .with_context(|| format!("skill {sid:?} requires bool multi_ccd and hand_support"))?;
        let _hand_support = act
            .get("hand_support")
            .and_then(Value::as_bool)
            .with_context(|| format!("skill {sid:?} requires bool multi_ccd and hand_support"))?;

        mode_cfg.insert("vin".to_owned(), json!(vin));
        mode_cfg.insert("delay_steps".to_owned(), json!(delay));
        let mut contacts = Map::new();
        contacts.insert("ccd_iterations".to_owned(), json!(ccd_iter));
        contacts.insert("multi_ccd".to_owned(), json!(multi_ccd));
        let support =
            resolve_support_geoms(act, base_support_geoms, scene_geom_names, prev_contacts);
        if !support.is_empty() {
            contacts.insert("support_geoms".to_owned(), json!(support));
        }
        mode_cfg.insert("contacts".to_owned(), Value::Object(contacts));
        out.insert(sid.to_owned(), Value::Object(mode_cfg));
    }
    Ok(out)
}

/// Resolves and cross-checks `control_period_ms` across cached skill profiles.
pub fn extract_skill_period_ns(
    skills_dir: Option<&Path>,
    policy_ids: Option<&BTreeSet<String>>,
    profiles: Option<&BTreeMap<String, Map<String, Value>>>,
) -> Result<Option<u64>> {
    let owned_profiles;
    let loaded = match profiles {
        Some(p) => p,
        None => {
            owned_profiles = load_skill_profiles(skills_dir)?;
            &owned_profiles
        }
    };
    let mut resolved_ns: Option<u64> = None;
    for (sid, prof) in loaded {
        if let Some(filter) = policy_ids
            && !filter.contains(sid)
        {
            continue;
        }
        let timing = prof.get("timing").and_then(Value::as_object);
        let prot = prof.get("protection").and_then(Value::as_object);
        let period_ms = timing
            .and_then(|t| t.get("control_period_ms"))
            .or_else(|| prot.and_then(|p| p.get("control_period_ms")))
            .and_then(Value::as_u64)
            .filter(|&v| v > 0);
        if let Some(ms) = period_ms {
            let cand_ns = ms
                .checked_mul(1_000_000)
                .context("control_period_ms overflow")?;
            if let Some(prev) = resolved_ns {
                ensure!(
                    prev == cand_ns,
                    "skill {sid:?} control_period_ms ({ms}ms) conflicts with sibling ({}ms)",
                    prev / 1_000_000
                );
            }
            resolved_ns = Some(cand_ns);
        }
    }
    Ok(resolved_ns)
}

/// Derives `robot-core` `timing` overrides strictly from cached `control_profile.json` SSOT.
pub fn extract_timing_from_skills(
    skills_dir: Option<&Path>,
    profiles: Option<&BTreeMap<String, Map<String, Value>>>,
) -> Result<Option<Map<String, Value>>> {
    let owned_profiles;
    let loaded = match profiles {
        Some(p) => p,
        None => {
            owned_profiles = load_skill_profiles(skills_dir)?;
            &owned_profiles
        }
    };
    let mut max_vel: Option<f64> = None;
    let mut max_confirm_ms: Option<u64> = None;
    for prof in loaded.values() {
        let Some(prot) = prof.get("protection").and_then(Value::as_object) else {
            continue;
        };
        if let Some(vel) = prot
            .get("stop_settling_velocity_rad_per_s")
            .and_then(Value::as_f64)
            .filter(|v| v.is_finite() && *v > 0.0)
        {
            max_vel = Some(max_vel.map_or(vel, |cur| cur.max(vel)));
        }
        if let Some(ms) = prot
            .get("settled_confirm_ms")
            .and_then(Value::as_u64)
            .filter(|&v| v > 0)
        {
            max_confirm_ms = Some(max_confirm_ms.map_or(ms, |cur| cur.max(ms)));
        }
    }
    let mut timing = Map::new();
    if let Some(v) = max_vel {
        timing.insert("settle_velocity_threshold_rad_per_s".to_owned(), json!(v));
    }
    if let Some(ms) = max_confirm_ms {
        timing.insert("settle_timeout_ms".to_owned(), json!(ms));
    }
    Ok((!timing.is_empty()).then_some(timing))
}
