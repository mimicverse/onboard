// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Layer-3b runtime file materialization (`world-artifact/model.mjb`, `active-release.bin`,
//! `resolved-topology.json`, `resolved-limits.json`, typed `robot-core.json`, typed
//! `mujoco-worker.json`, and `relay-config.json`).
//!
//! Pre-compiles `world-artifact/` ONCE via `onboard_sim_engine::ensure_world_artifact` (reusing
//! warm cache when unchanged), extracts authoritative joint limits directly from that single
//! `MjModel`, hashes materialized topology/limits in memory without disk read-back, and
//! serializes strongly-typed `CoreConfig` (`onboard-robot-control-sdk`) and `WorldEngineConfig`.

use std::{
    collections::{BTreeMap, BTreeSet},
    fs,
    path::{Path, PathBuf},
};

use anyhow::{Context, Result, bail, ensure};
use onboard_hardware_sdk::release::{ActiveRelease, load_active_release, persist_active_release};
use onboard_robot_control_sdk::config::{
    CoreConfig, KernelTimingConfig, TargetDomain, compute_approval_digest_v1,
};
use onboard_sim_engine::{
    CanonicalPoseRef, EnsureWorldArtifactRequest, SimulationBundle, WorldEngineConfig,
    WorldOverlayConfig,
    contracts::{MAX_MULTI_ROBOT_COUNT, sha256_hex},
    ensure_world_artifact, load_initial_pose, load_world_bundle, read_scene,
};
use onboard_sim_mujoco::MujocoRuntime;
use serde::Serialize;
use serde_json::{Map, Value, json};

use crate::{
    bundle::{SkillsBundle, discover_skills_bundle},
    bundle_archive::{build_mode_actuation_from_skills, extract_timing_from_skills},
    contracts::{
        SOCKET_CONTROL, SOCKET_HAL_RT, SOCKET_POSE, SOCKET_RELAY, compute_platform_digest_v2,
        encode_hex, resolve_camera_mount_name, resolve_control_timing_budgets,
    },
    scene_topology::{
        DigestInputs, SceneContext, TopologyBuildRequest, build_resolved_limits,
        build_resolved_topology, compute_real_config_digests, load_default_head_actuators,
        load_scene_context, resolve_existing_or_abs, resolve_head_config,
        resolve_scene_joint_order,
    },
    stack::{MaterializedFiles, SimDesktopStack, path_str},
};

const ZERO_HEX64: &str = "0000000000000000000000000000000000000000000000000000000000000000";

fn encode_pretty_json_bytes<T: Serialize + ?Sized>(val: &T) -> Result<Vec<u8>> {
    let mut bytes = serde_json::to_vec_pretty(val)?;
    bytes.push(b'\n');
    Ok(bytes)
}

fn write_pretty_json<T: Serialize + ?Sized>(path: &Path, val: &T) -> Result<String> {
    let bytes = encode_pretty_json_bytes(val)?;
    fs::write(path, &bytes).with_context(|| format!("write JSON {}", path.display()))?;
    Ok(sha256_hex(&bytes))
}

fn resolve_input_path(path: &Path, base_dir: Option<&Path>) -> PathBuf {
    if !path.is_absolute()
        && let Some(base) = base_dir
    {
        return resolve_existing_or_abs(&base.join(path));
    }
    resolve_existing_or_abs(path)
}

/// Materializes all runtime configs, pre-compiled `world-artifact/`, and sealed `active-release.bin`.
pub fn materialize_runtime_bundle(stack: &SimDesktopStack) -> Result<(MaterializedFiles, u64)> {
    ensure!(
        matches!(
            stack.world_mode.as_str(),
            "canonical" | "interactive_sandbox"
        ),
        "unsupported world_mode {:?}: expected 'canonical' or 'interactive_sandbox'",
        stack.world_mode
    );
    if stack.world_overlay.is_some() {
        ensure!(
            stack.world_mode == "interactive_sandbox",
            "--world-overlay is only allowed when --world-mode interactive_sandbox"
        );
    }
    if let Some(count) = stack.multi_robot_count {
        ensure!(
            (2..=MAX_MULTI_ROBOT_COUNT).contains(&count),
            "multi_robot_count must be in 2..={MAX_MULTI_ROBOT_COUNT}, got {count}"
        );
    }

    fs::create_dir_all(&stack.run_dir)
        .with_context(|| format!("create run_dir {}", stack.run_dir.display()))?;
    fs::create_dir_all(stack.run_dir.join("recordings"))?;
    fs::create_dir_all(stack.run_dir.join("state"))?;

    let skills_dir = stack.resolved_skills_dir();
    if stack.skills_dir.is_none() {
        fs::create_dir_all(&skills_dir)?;
    }

    let mj_in = stack.load_mujoco_doc();
    let mj_base_dir = stack.mujoco_config.as_deref().and_then(Path::parent);
    let mut scene_ctx = match stack.cached_scene_ctx.as_ref() {
        Some(cached) => cached.clone(),
        None => load_scene_context(mj_in.as_ref(), mj_base_dir)?,
    };

    let mut base_kp_gain: Option<f64> = None;
    let mut base_kd_gain: Option<f64> = None;
    if let Some(act_in) = mj_in
        .as_ref()
        .and_then(|d| d.get("scenario"))
        .and_then(Value::as_object)
        .and_then(|s| s.get("actuator"))
        .and_then(Value::as_object)
    {
        if let Some(kp) = act_in
            .get("kp_gain")
            .and_then(Value::as_f64)
            .filter(|v| v.is_finite() && *v >= 0.0)
        {
            base_kp_gain = Some(kp);
        }
        if let Some(kd) = act_in
            .get("kd_gain")
            .and_then(Value::as_f64)
            .filter(|v| v.is_finite() && *v >= 0.0)
        {
            base_kd_gain = Some(kd);
        }
    }

    let filtered_poses_dir = stack.run_dir.join("poses");
    let bundle = discover_skills_bundle(
        Some(&skills_dir),
        Some(&filtered_poses_dir),
        base_kp_gain,
        base_kd_gain,
    )?;
    let policy_ids: Option<BTreeSet<String>> = (!bundle.policies.is_empty()).then(|| {
        bundle
            .policies
            .iter()
            .map(|p| p.policy_id.clone())
            .collect()
    });
    let eff_period_ns = stack.resolve_launch_period_ns(
        mj_in.as_ref(),
        Some(&skills_dir),
        policy_ids.as_ref(),
        scene_ctx.doc.as_ref(),
        Some(&bundle.profiles),
    )?;

    let repo_root = stack.resolved_repo_root();
    let default_head = load_default_head_actuators(&repo_root)?;
    let (effective_head, head_sha) =
        resolve_head_config(mj_in.as_ref(), mj_base_dir, default_head.as_ref())?;

    let scene_joints =
        resolve_scene_joint_order(mj_in.as_ref(), mj_base_dir, scene_ctx.doc.as_ref())?;
    let joint_names = if !scene_joints.is_empty() {
        scene_joints
    } else {
        bundle.joint_names.clone()
    };

    // Build typed WorldEngineConfig and ensure `world-artifact/` ONCE via shared sim-engine helper,
    // extracting exact joint limits straight from the single verified/compiled `MjModel`.
    let worker_cfg = build_and_precompile_world_config(PrecompileWorldArgs {
        stack,
        mj_in: mj_in.as_ref(),
        mj_base_dir,
        skills_dir: &skills_dir,
        bundle: &bundle,
        scene_ctx: &mut scene_ctx,
        eff_period_ns,
        effective_head: effective_head.as_ref(),
    })?;

    let topo_doc = build_resolved_topology(TopologyBuildRequest {
        mujoco_doc: mj_in.as_ref(),
        fallback_joint_names: &joint_names,
        repo_root: &repo_root,
        period_ns: Some(eff_period_ns),
        base_dir: mj_base_dir,
        scene_ctx: Some(&scene_ctx),
        head_cfg: effective_head.as_ref(),
        head_cfg_provided: true,
    })?;
    let topo_path = stack.run_dir.join("resolved-topology.json");
    let topo_written_sha = topo_doc
        .as_ref()
        .map(|td| write_pretty_json(&topo_path, td))
        .transpose()?;

    let limits_doc = build_resolved_limits(topo_doc.as_ref());
    let limits_path = stack.run_dir.join("resolved-limits.json");
    let limits_written_sha = limits_doc
        .as_ref()
        .map(|ld| write_pretty_json(&limits_path, ld))
        .transpose()?;

    // Pass in-memory SHA-256 directly (zero read-back from disk!).
    let (topo_sha, cal_sha, limits_sha) = compute_real_config_digests(DigestInputs {
        joint_names: &joint_names,
        mujoco_config_path: stack.mujoco_config.as_deref(),
        mujoco_config_doc: mj_in.as_ref(),
        head_doc: None,
        resolved_topology_path: None,
        resolved_limits_path: None,
        resolved_topology_sha256: topo_written_sha.as_deref(),
        resolved_limits_sha256: limits_written_sha.as_deref(),
        topology_override: stack.topology_sha256.as_deref(),
        calibration_override: stack.calibration_sha256.as_deref(),
        resolved_limits_override: stack.resolved_limits_sha256.as_deref(),
        scene_ctx: Some(&scene_ctx),
        effective_head_pair: Some((effective_head.clone(), head_sha)),
    })?;

    let active_rel_path = stack.resolved_active_release();
    let core_policies = bundle.policies;
    let trial_override = false;
    let uid = stack.effective_uid()?;
    let raw_timing = extract_timing_from_skills(Some(&skills_dir), Some(&bundle.profiles))?;
    let timing_map = resolve_control_timing_budgets(eff_period_ns, raw_timing.as_ref())?;
    let timing: KernelTimingConfig = serde_json::from_value(Value::Object(timing_map))
        .context("build typed KernelTimingConfig")?;
    timing
        .validate()
        .context("validate typed KernelTimingConfig")?;
    let platform_digest =
        compute_platform_digest_v2(&topo_sha, &cal_sha, &limits_sha, eff_period_ns)?;
    let expected_approval_digest = compute_approval_digest_v1(
        &platform_digest,
        &bundle.catalog_digest,
        &timing,
        &core_policies,
        trial_override,
    )
    .context("compute v1 approval digest for materialized robot-core policies")?;
    ensure!(
        expected_approval_digest != [0u8; 32],
        "active-release approval_digest must be non-zero"
    );

    let active_release_approval_digest = if stack.active_release.is_none()
        || !active_rel_path.is_file()
    {
        if let Some(parent) = active_rel_path.parent()
            && !parent.as_os_str().is_empty()
        {
            fs::create_dir_all(parent)?;
        }
        let release = ActiveRelease {
            revision: 1,
            platform_digest,
            catalog_digest: bundle.catalog_digest,
            approval_digest: expected_approval_digest,
            catalog_generation: bundle.catalog_generation.unwrap_or(1),
        };
        persist_active_release(&active_rel_path, &release)
            .with_context(|| format!("persist active release {}", active_rel_path.display()))?;
        release.approval_digest
    } else {
        let loaded = load_active_release(&active_rel_path)
            .with_context(|| format!("load active release {}", active_rel_path.display()))?;
        ensure!(
            loaded.platform_digest == platform_digest,
            "pre-existing active-release.bin platform_digest disagrees with materialized platform digest"
        );
        ensure!(
            loaded.catalog_digest == bundle.catalog_digest,
            "pre-existing active-release.bin catalog_digest disagrees with verified skill catalog digest"
        );
        let recomputed = compute_approval_digest_v1(
            &loaded.platform_digest,
            &loaded.catalog_digest,
            &timing,
            &core_policies,
            trial_override,
        )
        .context("recompute v1 approval digest against pre-existing active-release.bin")?;
        ensure!(
            loaded.approval_digest == recomputed
                && loaded.approval_digest == expected_approval_digest,
            "pre-existing active-release.bin approval_digest disagrees with compute_approval_digest_v1"
        );
        loaded.approval_digest
    };
    let approval_digest_sha256 = encode_hex(&active_release_approval_digest);

    let core_cfg = CoreConfig {
        schema_version: 1,
        hal_rt_socket: stack.socket_path(SOCKET_HAL_RT),
        control_socket: stack.socket_path(SOCKET_CONTROL),
        active_release_path: active_rel_path.clone(),
        app_uid: Some(uid),
        app_user: None,
        hal_uid: Some(uid),
        hal_user: None,
        target_domain: TargetDomain::Simulation,
        enable_gimbal: effective_head.is_some(),
        require_rt_scheduling: false,
        timing,
        ort_library_path: stack.ort_lib.clone(),
        topology_path: topo_doc
            .as_ref()
            .map(|_| topo_path.clone())
            .unwrap_or_default(),
        resolved_limits_path: limits_doc.as_ref().map(|_| limits_path.clone()),
        joint_names,
        topology_sha256: topo_sha,
        calibration_sha256: cal_sha,
        resolved_limits_sha256: limits_sha,
        approval_digest_sha256,
        trial_override,
        policies: core_policies,
    };

    let core_cfg_path = stack.run_dir.join("robot-core.json");
    let _ = write_pretty_json(&core_cfg_path, &core_cfg)?;

    let camera_name = worker_cfg
        .as_ref()
        .and_then(|c| c.camera_mount.as_ref())
        .map(|m| m.name.trim())
        .filter(|s| !s.is_empty())
        .map(str::to_owned)
        .unwrap_or_else(|| resolve_camera_mount_name(mj_in.as_ref()));

    let mujoco_worker_config = if let Some(ref cfg) = worker_cfg {
        let out_path = stack
            .resolved_mujoco_config()
            .context("mujoco worker config path unavailable")?;
        let _ = write_pretty_json(&out_path, cfg)?;
        Some(out_path)
    } else {
        None
    };

    let (relay_config, relay_creds_dir) = match write_relay_config(stack, uid)? {
        Some((cfg, creds)) => (Some(cfg), Some(creds)),
        None => (None, None),
    };

    Ok((
        MaterializedFiles {
            active_release: active_rel_path,
            robot_core_config: core_cfg_path,
            resolved_topology: topo_doc.map(|_| topo_path),
            resolved_limits: limits_doc.map(|_| limits_path),
            mujoco_worker_config,
            relay_config,
            relay_creds_dir,
            camera_name,
        },
        eff_period_ns,
    ))
}

struct PrecompileWorldArgs<'a> {
    stack: &'a SimDesktopStack,
    mj_in: Option<&'a Map<String, Value>>,
    mj_base_dir: Option<&'a Path>,
    skills_dir: &'a Path,
    bundle: &'a SkillsBundle,
    scene_ctx: &'a mut SceneContext,
    eff_period_ns: u64,
    effective_head: Option<&'a Map<String, Value>>,
}

fn build_and_precompile_world_config(
    args: PrecompileWorldArgs<'_>,
) -> Result<Option<WorldEngineConfig>> {
    let PrecompileWorldArgs {
        stack,
        mj_in,
        mj_base_dir,
        skills_dir,
        bundle,
        scene_ctx,
        eff_period_ns,
        effective_head,
    } = args;
    if !stack.has_mujoco_config() {
        return Ok(None);
    }
    let mut raw_obj = mj_in.cloned().with_context(|| {
        format!(
            "mujoco config missing or invalid: {:?}",
            stack.mujoco_config
        )
    })?;

    let has_canonical_override = raw_obj.get("canonical_poses").is_some_and(|v| match v {
        Value::Object(m) => !m.is_empty(),
        Value::Null => false,
        _ => true,
    });
    ensure!(
        !has_canonical_override,
        "canonical_poses overrides in mujoco_config are forbidden"
    );

    // Replace raw `head` (which may be a file path string or `false`) with the already-resolved head object or null.
    raw_obj.insert(
        "head".to_owned(),
        effective_head
            .cloned()
            .map(Value::Object)
            .unwrap_or(Value::Null),
    );
    raw_obj.remove("canonical_poses");

    let mut cfg: WorldEngineConfig = serde_json::from_value(Value::Object(raw_obj))
        .context("parse typed WorldEngineConfig from mujoco_config")?;

    cfg.scene_path = resolve_input_path(&cfg.scene_path, mj_base_dir);
    cfg.pose_path = resolve_input_path(&cfg.pose_path, mj_base_dir);
    cfg.world_artifact_dir = stack.resolved_world_artifact_dir();
    cfg.world_mode = stack.world_mode.clone();
    cfg.interaction_enabled = stack.world_mode == "interactive_sandbox";
    cfg.pose_socket = Some(stack.socket_path(SOCKET_POSE));
    cfg.period_ns = eff_period_ns;
    cfg.skills_dir = skills_dir
        .is_dir()
        .then(|| resolve_existing_or_abs(skills_dir));
    cfg.ort_library_path = stack.ort_lib.as_deref().map(resolve_existing_or_abs);
    if let Some(count) = stack.multi_robot_count {
        cfg.multi_robot_count = count;
    }

    let verified_world_bundle = if let Some(ref ov_dir) = stack.world_overlay {
        let verified = match stack.cached_world_bundle.as_ref() {
            Some(cached) if cached.root_dir == *ov_dir => cached.clone(),
            _ => load_world_bundle(ov_dir, None)
                .with_context(|| format!("verify --world-overlay {}", ov_dir.display()))?,
        };
        cfg.world_overlay = Some(WorldOverlayConfig {
            bundle_dir: verified.root_dir.clone(),
            manifest_sha256: Some(verified.bundle_sha256.clone()),
        });
        Some(verified)
    } else if let Some(ref ov) = cfg.world_overlay {
        let ov_dir = resolve_input_path(&ov.bundle_dir, mj_base_dir);
        let verified = match stack.cached_world_bundle.as_ref() {
            Some(cached)
                if cached.root_dir == ov_dir
                    && ov
                        .manifest_sha256
                        .as_deref()
                        .is_none_or(|exp| exp == cached.bundle_sha256) =>
            {
                cached.clone()
            }
            _ => load_world_bundle(&ov_dir, ov.manifest_sha256.as_deref())
                .with_context(|| format!("verify world_overlay {}", ov_dir.display()))?,
        };
        cfg.world_overlay = Some(WorldOverlayConfig {
            bundle_dir: verified.root_dir.clone(),
            manifest_sha256: Some(verified.bundle_sha256.clone()),
        });
        Some(verified)
    } else {
        None
    };

    let existing_ma: Map<String, Value> = cfg
        .scenario
        .mode_actuation
        .iter()
        .map(|(k, v)| (k.clone(), v.clone()))
        .collect();
    let merged_ma = build_mode_actuation_from_skills(
        Some(skills_dir),
        &bundle.policies,
        &cfg.scenario.support_geoms,
        &scene_ctx.geom_names,
        (!existing_ma.is_empty()).then_some(&existing_ma),
        Some(&bundle.profiles),
    )?;
    cfg.scenario.mode_actuation = merged_ma.into_iter().collect();

    cfg.canonical_poses = bundle
        .canonical_poses
        .iter()
        .map(|(sid, entry)| {
            (
                sid.clone(),
                CanonicalPoseRef {
                    path: entry.path.clone(),
                    sha256: entry.sha256.clone(),
                },
            )
        })
        .collect::<BTreeMap<_, _>>();

    cfg.simulation_bundle = bundle
        .simulation_bundle
        .as_ref()
        .map(|sb| serde_json::from_value::<SimulationBundle>(sb.clone()))
        .transpose()
        .context("convert SimulationBundle into typed WorldEngineConfig")?;

    cfg.validate()?;

    let scene = read_scene(&cfg.scene_path, &cfg.scene_sha256)
        .with_context(|| format!("verify scene {}", cfg.scene_path.display()))?;
    if scene_ctx.doc.is_none() {
        *scene_ctx = SceneContext::from_verified_scene(cfg.scene_path.clone(), &scene);
    }
    let initial_pose = load_initial_pose(&cfg.pose_path, &cfg.pose_sha256, &scene.joint_order)
        .with_context(|| format!("verify initial pose {}", cfg.pose_path.display()))?;
    cfg.scenario.validate(scene.simulation.decimation)?;

    let canonical_binding = cfg
        .canonical_policy_binding_sha256
        .as_deref()
        .unwrap_or(ZERO_HEX64);
    let reset_list: Vec<(String, PathBuf, String)> = cfg
        .canonical_poses
        .iter()
        .map(|(k, r)| (k.clone(), r.path.clone(), r.sha256.clone()))
        .collect();

    let runtime = MujocoRuntime::load_discovered(stack.mujoco_lib.as_deref()).context(
        "MuJoCo 4.0.1 is required to pre-compile world-artifact and extract joint limits",
    )?;
    let artifact_dir = cfg
        .world_artifact_dir
        .as_deref()
        .context("world_artifact_dir unavailable for pre-compilation")?;

    let (verified, cfg_sha) = ensure_world_artifact(
        &runtime,
        &EnsureWorldArtifactRequest {
            artifact_dir,
            world_mode: &cfg.world_mode,
            scene: &scene,
            scene_sha256: &cfg.scene_sha256,
            period_ns: cfg.period_ns,
            scenario: &cfg.scenario,
            initial_pose: &initial_pose,
            initial_pose_sha256: &cfg.pose_sha256,
            reset_poses: &reset_list,
            head_config: cfg.head.as_ref(),
            world_overlay: cfg.world_overlay.as_ref(),
            world_bundle: verified_world_bundle.as_ref(),
            camera_mount: cfg.camera_mount.as_ref(),
            canonical_policy_binding_sha256: canonical_binding,
            expected_config_sha256: None,
        },
    )?;
    cfg.config_sha256 = Some(cfg_sha);

    scene_ctx.populate_joint_limits_from_model(&verified.model)?;
    Ok(Some(cfg))
}

fn write_relay_config(stack: &SimDesktopStack, uid: u32) -> Result<Option<(PathBuf, PathBuf)>> {
    let Some((endpoint, creds_dir)) = stack.resolved_relay_settings() else {
        if stack.cloud_relay.is_some() {
            eprintln!(
                "[sim-launch] --cloud-relay skipped: provide both --realtime-endpoint and --realtime-credentials-dir"
            );
        }
        return Ok(None);
    };
    let cred_file = creds_dir.join("realtime-api-token");
    if !cred_file.is_file() {
        bail!(
            "cloud-relay requires existing credential file {}; refusing to synthesize test token",
            cred_file.display()
        );
    }
    let relay_cfg_path = stack.run_dir.join("relay-config.json");
    let relay_console_uid = stack.relay_console_uid.unwrap_or(uid);
    let _ = write_pretty_json(
        &relay_cfg_path,
        &json!({
            "version": 1,
            "socket": path_str(&stack.socket_path(SOCKET_RELAY)),
            "console_uid": relay_console_uid,
            "endpoint": endpoint,
            "credential_name": "realtime-api-token",
            "io_timeout_ms": 5000,
            "max_connections": 8,
        }),
    )?;
    Ok(Some((relay_cfg_path, creds_dir)))
}
