// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

#![forbid(unsafe_code)]

use std::{
    collections::BTreeMap,
    fs,
    os::unix::fs::symlink,
    path::{Path, PathBuf},
    time::Instant,
};

use onboard_hardware_sdk::release::{ACTIVE_RELEASE_WIRE_BYTES, load_active_release};
use onboard_robot_control_sdk::config::{CoreConfig, compute_approval_digest_v1};
use onboard_sim_engine::contracts::sha256_hex;
use onboard_sim_launch::{
    CliAction, DigestInputs, LaunchArgs, SimDesktopStack, TopologyBuildRequest,
    build_resolved_limits, build_resolved_topology, cleanup_stale_sockets,
    compute_platform_digest_v2, compute_real_config_digests, compute_sdk_catalog_digest,
    discover_mujoco_lib, discover_ort_lib, discover_skills_bundle, extract_model_joint_limits,
    filter_frozen_pose_bytes, load_scene_context, materialize_runtime_bundle,
    resolve_control_timing_budgets, resolve_effective_period_ns, run_stack, usage_text,
    version_text, xml_explicitly_unlimited_joints,
};
use onboard_sim_mujoco::{MjModel, MujocoRuntime, resolve_mujoco_lib_path};
use onboard_skill_sdk::{
    ArtifactRef, DeclarativePolicy, EntryMetadata, EntryPoseRef, LIBRARY_FORMAT_VERSION_V060,
    LibraryRelease, PolicyIoContractRef, SCOPE_DECLARATIVE_POLICY, SkillBundle, SkillContract,
    SkillEntry, SkillIdentity, VerificationReport, WorldIdentity, WorldMode,
    canonical_digest_bytes, canonical_encode_and_digest,
};
use serde_json::{Map, Value, json};
use tempfile::TempDir;

fn discovered_mujoco_lib() -> Option<PathBuf> {
    let p = resolve_mujoco_lib_path(None).ok()?;
    if p.is_file() { Some(p) } else { None }
}

fn write_file(path: &Path, bytes: &[u8]) {
    if let Some(parent) = path.parent() {
        fs::create_dir_all(parent).unwrap();
    }
    fs::write(path, bytes).unwrap();
}

fn hex_digest(bytes: &[u8; 32]) -> String {
    bytes.iter().map(|b| format!("{b:02x}")).collect()
}

fn sample_artifact(role: &str, path: &str, media_type: &str, bytes: &[u8]) -> ArtifactRef {
    ArtifactRef {
        role: role.into(),
        path: path.into(),
        media_type: media_type.into(),
        sha256: canonical_digest_bytes(bytes).to_vec(),
        size_bytes: bytes.len() as u64,
    }
}

fn make_minimal_skill_catalog(root: &Path, skill_id: &str, kd_gain: f64) -> Vec<u8> {
    let sdir = root.join("skills").join(skill_id);
    let model_bytes = b"fake-onnx-model-bytes";
    let contract_bytes = br#"{"action_joints":["hip_l","knee_l"],"position_joints":["hip_l","knee_l"],"velocity_joints":["hip_l","knee_l"]}"#;
    let pose_bytes = br#"{"joint_order":["hip_l","knee_l"],"joint_positions_rad":{"hip_l":0.1,"knee_l":-0.2},"root_position_m":[0.0,0.0,0.4],"root_orientation_wxyz":[1.0,0.0,0.0,0.0],"extra_ignored":123}"#;
    let profile_bytes = serde_json::to_vec_pretty(&json!({
        "completion_kind": "continuous",
        "program_kind": "policy_onnx",
        "timing": { "control_period_ms": 20 },
        "protection": {
            "stop_settling_velocity_rad_per_s": 0.25,
            "settled_confirm_ms": 350,
        },
        "actuation": {
            "kp_gain": 24.0,
            "kd_gain": kd_gain,
            "voltage_v": 8.4,
            "delay_steps": 1,
            "ccd_iterations": 50,
            "multi_ccd": true,
            "hand_support": false,
        }
    }))
    .unwrap();

    let entry = SkillEntry {
        identity: Some(SkillIdentity {
            publisher: "mimicverse.ai".into(),
            skill_id: skill_id.into(),
            version: "0.6.0".into(),
            operating_scope: SCOPE_DECLARATIVE_POLICY.into(),
        }),
        contract: Some(SkillContract {
            id: format!("{skill_id}.contract.v1"),
            version: "0.6.0".into(),
            ..SkillContract::default()
        }),
        metadata: Some(EntryMetadata {
            display_name: skill_id.into(),
            description: format!("Test skill {skill_id}"),
            maturity: "stable".into(),
            provenance: "unit-test".into(),
            ..EntryMetadata::default()
        }),
        evidence_contract: None,
        policy: Some(DeclarativePolicy {
            policy_io_contract: Some(PolicyIoContractRef {
                contract_id: format!("{skill_id}_io"),
                canonical_sha256: canonical_digest_bytes(contract_bytes).to_vec(),
                period_ms: 20,
                action_dim: 2,
                observation_dim: 8,
            }),
            entry_pose: Some(EntryPoseRef {
                pose_id: "default".into(),
                pose_sha256: canonical_digest_bytes(pose_bytes).to_vec(),
                joint_positions_rad: vec![0.1, -0.2],
            }),
            receiver_skill_id: None,
            control_profile_digest: canonical_digest_bytes(&profile_bytes).to_vec(),
            model_artifact_ref: Some(sample_artifact(
                "model_onnx",
                "model.onnx",
                "application/onnx",
                model_bytes,
            )),
            reference_artifact_ref: None,
            phase_ramp_duration_ms: 0,
            history_reset_slots: None,
            inference_latency_slots: None,
        }),
        artifacts: vec![
            sample_artifact(
                "policy_io_contract",
                "policy_io_contract.json",
                "application/json",
                contract_bytes,
            ),
            sample_artifact(
                "entry_pose",
                "entry_pose.json",
                "application/json",
                pose_bytes,
            ),
            sample_artifact(
                "control_profile",
                "control_profile.json",
                "application/json",
                &profile_bytes,
            ),
        ],
    };
    let (_, entry_digest) = canonical_encode_and_digest(&entry);
    let verification = VerificationReport {
        entry_digest: entry_digest.to_vec(),
        board_motion_allowed: true,
        test_evidence_sha256: vec![0x99; 32],
        passed: true,
        verifier_id: "unit-test-verifier".into(),
        verified_at_utc_ms: 1_700_000_000_000,
        verified_world: Some(WorldIdentity {
            mode: WorldMode::CanonicalSim as i32,
            effective_world_sha256: vec![0x44; 32],
        }),
        physical_effect_passed: true,
    };
    let mut artifacts = BTreeMap::new();
    artifacts.insert("model.onnx".into(), model_bytes.to_vec());
    artifacts.insert("policy_io_contract.json".into(), contract_bytes.to_vec());
    artifacts.insert("entry_pose.json".into(), pose_bytes.to_vec());
    artifacts.insert("control_profile.json".into(), profile_bytes);
    let bundle = SkillBundle::build(entry, verification, artifacts).unwrap();
    bundle.write_dir(&sdir).unwrap();

    let archive_path = root.join("skills").join(format!("{skill_id}.skill"));
    let archive_bytes = bundle.to_tar_bytes().unwrap();
    write_file(&archive_path, &archive_bytes);

    let lib = LibraryRelease {
        format_version: LIBRARY_FORMAT_VERSION_V060,
        publisher: "mimicverse.ai".into(),
        library: "unit-test".into(),
        version: "0.6.0".into(),
        entries: vec![bundle.entry.clone()],
        verifications: vec![bundle.verification.clone()],
    };
    let (lib_bytes, _) = canonical_encode_and_digest(&lib);
    write_file(&root.join("library.pb"), &lib_bytes);

    let entry_hex = hex_digest(&bundle.entry_digest);
    let manifest = json!({
        "catalog_generation": 7,
        "approval_digest_sha256": "a".repeat(64),
        "policies": [{
            "policy_id": skill_id,
            "model_path": format!("skills/{skill_id}/model.onnx"),
            "contract_path": format!("skills/{skill_id}/policy_io_contract.json"),
            "model_sha256": sha256_hex(model_bytes),
            "contract_sha256": sha256_hex(contract_bytes),
            "entry_digest_sha256": entry_hex,
            "board_motion_allowed": true,
            "physical_effect_passed": true,
            "qualification_scope": "sim_and_board",
            "sim_load_allowed": true,
        }]
    });
    let manifest_bytes = serde_json::to_vec_pretty(&manifest).unwrap();
    write_file(&root.join("control-manifest.json"), &manifest_bytes);

    let release = json!({
        "control_manifest_sha256": sha256_hex(&manifest_bytes),
        "catalog_generation": 7,
        "library_pb_sha256": sha256_hex(&lib_bytes),
        "skills": [{
            "skill_id": skill_id,
            "bundle_sha256": sha256_hex(&archive_bytes),
            "entry_digest": entry_hex,
        }]
    });
    write_file(
        &root.join("library-release-v0.6.0.json"),
        &serde_json::to_vec_pretty(&release).unwrap(),
    );
    lib_bytes
}

#[test]
fn cli_args_parse_flags_aliases_help_version_and_reject_invalid() {
    assert_eq!(
        LaunchArgs::parse_from_iter(["-h"]).unwrap(),
        CliAction::Help
    );
    assert_eq!(
        LaunchArgs::parse_from_iter(["--help"]).unwrap(),
        CliAction::Help
    );
    assert_eq!(
        LaunchArgs::parse_from_iter(["-V"]).unwrap(),
        CliAction::Version
    );
    assert!(usage_text().contains("--mujoco-lib"));
    assert!(usage_text().contains("--world-overlay"));
    assert!(version_text().starts_with("sim-launch "));

    let CliAction::Run(args) = LaunchArgs::parse_from_iter([
        "--run-dir",
        "/tmp/test-run",
        "--bind=127.0.0.1:19090",
        "--world-mode",
        "interactive_sandbox",
        "--mujoco-lib",
        "/opt/libmujoco.so.4.0.1",
        "--agent-llm-credentials-dir",
        "/tmp/llm-creds",
        "--agent-host-dir",
        "/tmp/agent-host",
        "--world-overlay",
        "/tmp/overlay",
        "--multi-robot-count",
        "8",
        "--read-only",
        "--print-plan",
    ])
    .unwrap() else {
        panic!("expected Run action");
    };
    assert_eq!(args.run_dir, PathBuf::from("/tmp/test-run"));
    assert_eq!(args.bind, "127.0.0.1:19090");
    assert_eq!(args.world_mode, "interactive_sandbox");
    assert_eq!(
        args.mujoco_lib,
        Some(PathBuf::from("/opt/libmujoco.so.4.0.1"))
    );
    assert_eq!(
        args.agent_host_credentials_dir,
        Some(PathBuf::from("/tmp/llm-creds"))
    );
    assert_eq!(args.agent_host_dir, Some(PathBuf::from("/tmp/agent-host")));
    assert_eq!(args.world_overlay, Some(PathBuf::from("/tmp/overlay")));
    assert_eq!(args.multi_robot_count, Some(8));
    assert!(args.read_only);
    assert!(args.print_plan);

    assert!(LaunchArgs::parse_from_iter(["--world-mode", "bogus"]).is_err());
    assert!(LaunchArgs::parse_from_iter(["--multi-robot-count", "1"]).is_err());
    assert!(LaunchArgs::parse_from_iter(["--multi-robot-count", "17"]).is_err());
    assert!(LaunchArgs::parse_from_iter(["--unknown-flag"]).is_err());
}

#[test]
fn print_plan_is_read_only_and_wires_mujoco_lib_and_optional_sidecars() {
    let tmp = TempDir::new().unwrap();
    let run_dir = tmp.path().join("plan-run");
    let fake_repo = tmp.path().join("repo");
    fs::create_dir_all(&fake_repo).unwrap();

    let mj_lib = tmp.path().join("libmujoco.so.4.0.1");
    write_file(&mj_lib, b"elf");
    let creds = tmp.path().join("relay-creds");
    write_file(&creds.join("realtime-api-token"), b"tok\n");
    let relay_bin = tmp.path().join("onboard-realtime-relay");
    write_file(&relay_bin, b"#!/bin/sh\n");

    let agent_dir = tmp.path().join("agent-host");
    write_file(&agent_dir.join("src/start.mjs"), b"console.log('ok');\n");
    let agent_cfg = tmp.path().join("agent-config.json");
    write_file(&agent_cfg, b"{}");
    let node_bin = tmp.path().join("node");
    write_file(&node_bin, b"#!/bin/sh\n");

    let CliAction::Run(args) = LaunchArgs::parse_from_iter([
        "--run-dir",
        run_dir.to_str().unwrap(),
        "--repo-root",
        fake_repo.to_str().unwrap(),
        "--mujoco-lib",
        mj_lib.to_str().unwrap(),
        "--cloud-relay",
        relay_bin.to_str().unwrap(),
        "--realtime-endpoint",
        "wss://example.invalid/realtime",
        "--realtime-credentials-dir",
        creds.to_str().unwrap(),
        "--agent-host-config",
        agent_cfg.to_str().unwrap(),
        "--agent-host-dir",
        agent_dir.to_str().unwrap(),
        "--node-bin",
        node_bin.to_str().unwrap(),
        "--read-only",
        "--print-plan",
    ])
    .unwrap() else {
        panic!("expected Run");
    };

    let stack = SimDesktopStack::from_launch_args(&args, &fake_repo).unwrap();
    let plan = stack.build_plan_json().unwrap();
    assert!(!run_dir.exists(), "--print-plan must not create run_dir");

    let procs = plan["processes"].as_array().unwrap();
    let names: Vec<&str> = procs.iter().map(|p| p["name"].as_str().unwrap()).collect();
    assert_eq!(
        names,
        vec![
            "sim-hald",
            "sim-mediad",
            "robot-core",
            "robot-app",
            "cloud-relay",
            "agent-host"
        ]
    );
    let hald_argv: Vec<&str> = procs[0]["argv"]
        .as_array()
        .unwrap()
        .iter()
        .map(|v| v.as_str().unwrap())
        .collect();
    assert!(hald_argv.contains(&"--mujoco-lib"));
    assert!(hald_argv.contains(&"--allowed-core-uid"));
    assert!(hald_argv.contains(&"--allowed-emergency-uid"));

    let media_argv: Vec<&str> = procs[1]["argv"]
        .as_array()
        .unwrap()
        .iter()
        .map(|v| v.as_str().unwrap())
        .collect();
    assert!(media_argv.contains(&"--allowed-uid"));

    let app_argv: Vec<&str> = procs[3]["argv"]
        .as_array()
        .unwrap()
        .iter()
        .map(|v| v.as_str().unwrap())
        .collect();
    assert!(app_argv.contains(&"--read-only"));
    assert!(app_argv.contains(&"--relay-socket"));
    assert!(app_argv.contains(&"--expected-hal-uid"));
    assert!(app_argv.contains(&"--expected-media-uid"));
    assert!(app_argv.contains(&"--expected-core-uid"));
    assert!(
        !app_argv.contains(&"--topology"),
        "must not pass --topology when resolved-topology.json is not materialized"
    );
    assert!(
        !app_argv.contains(&"--limits"),
        "must not pass --limits when resolved-limits.json is not materialized"
    );
}

#[test]
fn materialize_empty_stack_creates_obar_and_binds_period_digest() {
    let tmp = TempDir::new().unwrap();
    let run_dir = tmp.path().join("run");
    let repo_root = tmp.path().join("repo");
    fs::create_dir_all(&repo_root).unwrap();

    let CliAction::Run(args) = LaunchArgs::parse_from_iter([
        "--run-dir",
        run_dir.to_str().unwrap(),
        "--repo-root",
        repo_root.to_str().unwrap(),
    ])
    .unwrap() else {
        panic!("expected Run");
    };
    let stack = SimDesktopStack::from_launch_args(&args, &repo_root).unwrap();
    let (mat, period_ns) = materialize_runtime_bundle(&stack).unwrap();
    assert_eq!(period_ns, 20_000_000);

    let obar_bytes = fs::read(&mat.active_release).unwrap();
    assert_eq!(obar_bytes.len(), ACTIVE_RELEASE_WIRE_BYTES);
    let loaded = load_active_release(&mat.active_release).unwrap();
    assert_eq!(loaded.revision, 1);
    assert_eq!(loaded.catalog_generation, 1);
    assert!(!run_dir.join("state").join("operator.token").exists());

    let core_cfg: CoreConfig =
        serde_json::from_slice(&fs::read(&mat.robot_core_config).unwrap()).unwrap();
    let expected_p20 = compute_platform_digest_v2(
        &core_cfg.topology_sha256,
        &core_cfg.calibration_sha256,
        &core_cfg.resolved_limits_sha256,
        20_000_000,
    )
    .unwrap();
    let expected_p10 = compute_platform_digest_v2(
        &core_cfg.topology_sha256,
        &core_cfg.calibration_sha256,
        &core_cfg.resolved_limits_sha256,
        10_000_000,
    )
    .unwrap();
    let expected_approval = compute_approval_digest_v1(
        &loaded.platform_digest,
        &loaded.catalog_digest,
        &core_cfg.timing,
        &core_cfg.policies,
        false,
    )
    .unwrap();
    assert_eq!(loaded.platform_digest, expected_p20);
    assert_ne!(expected_p20, expected_p10);
    assert_eq!(loaded.approval_digest, expected_approval);
    assert!(!core_cfg.trial_override);
    assert_eq!(
        core_cfg.approval_digest_sha256,
        hex_digest(&loaded.approval_digest)
    );
}

#[test]
fn skill_bundle_archive_verification_and_fail_closed_tamper_guards() {
    let tmp = TempDir::new().unwrap();
    let catalog = tmp.path().join("catalog");
    let _ = make_minimal_skill_catalog(&catalog, "walk", 0.0);

    let poses_out = tmp.path().join("poses");
    let bundle =
        discover_skills_bundle(Some(&catalog), Some(&poses_out), Some(48.0), Some(160.0)).unwrap();
    assert_eq!(bundle.policies.len(), 1);
    assert_eq!(bundle.catalog_generation, Some(7));
    assert_eq!(bundle.joint_names, vec!["hip_l", "knee_l"]);
    let da = bundle.policies[0].default_actuation.unwrap();
    assert!((f64::from(da.kp_scale.unwrap()) - 0.5).abs() < 1e-6);
    assert_eq!(da.kd_scale.unwrap(), 0.0);
    let pol_json = serde_json::to_value(&bundle.policies[0]).unwrap();
    assert!(pol_json.get("qualification_scope").is_none());
    assert!(bundle.simulation_bundle.is_some());

    // Filtered frozen pose keeps strictly the 3 canonical keys.
    let raw_pose = fs::read(catalog.join("skills/walk/entry_pose.json")).unwrap();
    let filtered = filter_frozen_pose_bytes(&raw_pose).unwrap();
    let parsed_pose: Map<String, Value> = serde_json::from_slice(&filtered).unwrap();
    let keys: Vec<&String> = parsed_pose.keys().collect();
    assert_eq!(
        keys,
        vec![
            "joint_positions_rad",
            "root_orientation_wxyz",
            "root_position_m"
        ]
    );

    // Tampering library-release-v0.6.0.json must fail closed.
    let rel_path = catalog.join("library-release-v0.6.0.json");
    let orig_rel = fs::read(&rel_path).unwrap();
    let mut bad_rel: Value = serde_json::from_slice(&orig_rel).unwrap();
    bad_rel["control_manifest_sha256"] = json!("0".repeat(64));
    write_file(&rel_path, &serde_json::to_vec_pretty(&bad_rel).unwrap());
    assert!(discover_skills_bundle(Some(&catalog), None, Some(48.0), Some(160.0)).is_err());
    write_file(&rel_path, &orig_rel);

    // Tampering entry_digest_sha256 in control-manifest.json must fail closed against SDK catalog.
    let mf_path = catalog.join("control-manifest.json");
    let orig_mf = fs::read(&mf_path).unwrap();
    let mut bad_mf: Value = serde_json::from_slice(&orig_mf).unwrap();
    bad_mf["policies"][0]["entry_digest_sha256"] = json!("c".repeat(64));
    write_file(&mf_path, &serde_json::to_vec_pretty(&bad_mf).unwrap());
    let err = discover_skills_bundle(Some(&catalog), None, Some(48.0), Some(160.0)).unwrap_err();
    assert!(
        err.to_string()
            .contains("disagrees with verified skill catalog"),
        "unexpected error: {err:#}"
    );
    write_file(&mf_path, &orig_mf);

    // Tampering unpacked file must fail closed against authoritative `.skill` bundle.
    write_file(&catalog.join("skills/walk/model.onnx"), b"tampered-model");
    let err = discover_skills_bundle(Some(&catalog), None, Some(48.0), Some(160.0)).unwrap_err();
    assert!(
        err.to_string()
            .contains("disagrees with authoritative bundle"),
        "unexpected error: {err:#}"
    );
}

#[test]
fn skill_catalog_rejects_unknown_manifest_keys_dual_library_and_symlinks() {
    let tmp = TempDir::new().unwrap();
    let catalog = tmp.path().join("catalog");
    let lib_bytes = make_minimal_skill_catalog(&catalog, "stand", 160.0);

    // Dual library.pb ambiguity fails closed.
    write_file(&catalog.join("skills/library.pb"), b"dup");
    assert!(compute_sdk_catalog_digest(&catalog).is_err());
    fs::remove_file(catalog.join("skills/library.pb")).unwrap();
    assert!(compute_sdk_catalog_digest(&catalog).unwrap().is_some());

    // Symlink library.pb fails closed.
    let real_lib = tmp.path().join("real.pb");
    write_file(&real_lib, &lib_bytes);
    fs::remove_file(catalog.join("library.pb")).unwrap();
    symlink(&real_lib, catalog.join("library.pb")).unwrap();
    assert!(compute_sdk_catalog_digest(&catalog).is_err());
    fs::remove_file(catalog.join("library.pb")).unwrap();
    write_file(&catalog.join("library.pb"), &lib_bytes);

    // Unknown control-manifest key fails closed via typed PolicyConfigEntry (deny_unknown_fields).
    let mf_path = catalog.join("control-manifest.json");
    let mut mf: Value = serde_json::from_slice(&fs::read(&mf_path).unwrap()).unwrap();
    mf["policies"][0]["rogue_unknown_key"] = json!(true);
    write_file(&mf_path, &serde_json::to_vec_pretty(&mf).unwrap());
    let err = discover_skills_bundle(Some(&catalog), None, Some(48.0), Some(160.0)).unwrap_err();
    let msg = format!("{err:#}");
    assert!(
        msg.contains("rogue_unknown_key") || msg.contains("PolicyConfigEntry"),
        "unexpected error: {msg}"
    );
}

#[test]
fn canonical_mode_rejects_world_overlay_and_relay_rejects_missing_token() {
    let tmp = TempDir::new().unwrap();
    let run_dir = tmp.path().join("run");
    let repo_root = tmp.path().join("repo");
    let overlay_dir = tmp.path().join("overlay");
    fs::create_dir_all(&repo_root).unwrap();
    fs::create_dir_all(&overlay_dir).unwrap();

    let CliAction::Run(args) = LaunchArgs::parse_from_iter([
        "--run-dir",
        run_dir.to_str().unwrap(),
        "--repo-root",
        repo_root.to_str().unwrap(),
        "--world-mode",
        "canonical",
        "--world-overlay",
        overlay_dir.to_str().unwrap(),
    ])
    .unwrap() else {
        panic!("expected Run");
    };
    let stack = SimDesktopStack::from_launch_args(&args, &repo_root).unwrap();
    assert!(materialize_runtime_bundle(&stack).is_err());

    // Cloud relay refuses to synthesize a missing token.
    let empty_creds = tmp.path().join("empty-creds");
    fs::create_dir_all(&empty_creds).unwrap();
    let CliAction::Run(relay_args) = LaunchArgs::parse_from_iter([
        "--run-dir",
        run_dir.to_str().unwrap(),
        "--repo-root",
        repo_root.to_str().unwrap(),
        "--cloud-relay",
        "/bin/true",
        "--realtime-endpoint",
        "wss://example.invalid/rt",
        "--realtime-credentials-dir",
        empty_creds.to_str().unwrap(),
    ])
    .unwrap() else {
        panic!("expected Run");
    };
    let relay_stack = SimDesktopStack::from_launch_args(&relay_args, &repo_root).unwrap();
    let err = materialize_runtime_bundle(&relay_stack).unwrap_err();
    assert!(
        err.to_string()
            .contains("refusing to synthesize test token")
    );
}

#[test]
fn timing_budgets_period_conflicts_digests_and_discovery_helpers() {
    // Timing budgets for 100 Hz (10ms) derive valid adopt & inference budgets.
    let t10 = resolve_control_timing_budgets(10_000_000, None).unwrap();
    assert_eq!(t10["period_ns"], 10_000_000);
    let adopt = t10["adopt_budget_ns"].as_u64().unwrap();
    let infer = t10["inference_budget_ns"].as_u64().unwrap();
    assert!(infer > 0 && infer < adopt && adopt <= 10_000_000);

    // Invalid explicit budgets fail closed.
    let mut bad = Map::new();
    bad.insert("adopt_budget_ns".to_owned(), json!(5_000_000));
    bad.insert("inference_budget_ns".to_owned(), json!(6_000_000));
    assert!(resolve_control_timing_budgets(20_000_000, Some(&bad)).is_err());

    // Period mismatch between mujoco_doc and scene physics grid fails closed.
    let mut mj = Map::new();
    mj.insert("period_ns".to_owned(), json!(20_000_000));
    let mut scene = Map::new();
    scene.insert(
        "simulation".to_owned(),
        json!({ "physics_dt": 0.002, "decimation": 5 }),
    );
    assert!(resolve_effective_period_ns(Some(&mj), None, Some(&scene)).is_err());

    // Digest override mismatch fails closed.
    let joints = vec!["j0".to_owned()];
    let bad_hex = "f".repeat(64);
    assert!(
        compute_real_config_digests(DigestInputs {
            joint_names: &joints,
            topology_override: Some(&bad_hex),
            ..DigestInputs::default()
        })
        .is_err()
    );

    // Stale socket cleanup removes *.sock files without touching regular JSON files.
    let tmp = TempDir::new().unwrap();
    write_file(&tmp.path().join("hal-rt.sock"), b"");
    write_file(&tmp.path().join("keep.json"), b"{}");
    let removed = cleanup_stale_sockets(tmp.path());
    assert_eq!(removed.len(), 1);
    assert!(!tmp.path().join("hal-rt.sock").exists());
    assert!(tmp.path().join("keep.json").exists());

    // Co-located native library directory discovery finds libonnxruntime.so* next to libmujoco.so.4.0.1.
    let lib_dir = tmp.path().join("native-libs");
    let mj_so = lib_dir.join("libmujoco.so.4.0.1");
    let ort_so = lib_dir.join("libonnxruntime.so.1.22.0");
    write_file(&mj_so, b"");
    write_file(&ort_so, b"");
    let _ = discover_mujoco_lib();
    if std::env::var_os("ONBOARD_ORT_LIB").is_none() {
        let found_ort = discover_ort_lib(None, Some(&mj_so));
        assert_eq!(found_ort, Some(fs::canonicalize(&ort_so).unwrap()));
    }
}

#[test]
fn mujoco_compiled_joint_limits_degree_conversion_and_topology_limits_roundtrip() {
    let Some(mj_lib) = discovered_mujoco_lib() else {
        eprintln!("skipping live MuJoCo limit test: libmujoco.so.4.0.1 not configured");
        return;
    };
    let tmp = TempDir::new().unwrap();
    let xml_path = tmp.path().join("mjcf/robot.xml");
    let xml = r#"<mujoco model="lim_test">
  <compiler angle="degree"/>
  <worldbody>
    <body name="base" pos="0 0 0.5">
      <freejoint name="root"/>
      <geom type="sphere" size="0.05" mass="1.0"/>
      <body name="leg" pos="0 0 -0.1">
        <joint name="hip_pitch" type="hinge" axis="0 1 0" limited="true" range="-90 90"/>
        <geom type="capsule" fromto="0 0 0 0 0 -0.2" size="0.02" mass="0.5"/>
        <body name="wheel" pos="0 0 -0.2">
          <joint name="ankle_spin" type="hinge" axis="0 1 0" limited="false"/>
          <geom type="sphere" size="0.03" mass="0.2"/>
        </body>
      </body>
      <body name="head" pos="0 0 0.1">
        <joint name="head_yaw" type="hinge" axis="0 0 1" limited="true" range="-60 60"/>
        <geom type="sphere" size="0.03" mass="0.1"/>
      </body>
    </body>
  </worldbody>
</mujoco>"#;
    write_file(&xml_path, xml.as_bytes());

    let scene_path = tmp.path().join("scene.json");
    let scene_doc = json!({
        "joint_order": ["hip_pitch", "ankle_spin"],
        "assets": { "mjcf": { "path": "mjcf/robot.xml" } },
        "simulation": {
            "physics_dt": 0.002,
            "decimation": 10,
            "gimbal_joints": ["head_yaw"],
        }
    });
    write_file(&scene_path, &serde_json::to_vec_pretty(&scene_doc).unwrap());

    let rt = MujocoRuntime::load(&mj_lib).unwrap();
    let model = MjModel::from_xml_path(&rt, &xml_path).unwrap();
    let unlimited = xml_explicitly_unlimited_joints(xml);
    let ranges = extract_model_joint_limits(&model, &unlimited).unwrap();
    let (hlo, hhi) = ranges["hip_pitch"];
    assert!((hlo + std::f64::consts::FRAC_PI_2).abs() < 1e-6);
    assert!((hhi - std::f64::consts::FRAC_PI_2).abs() < 1e-6);
    assert_eq!(
        ranges["ankle_spin"],
        (-std::f64::consts::PI, std::f64::consts::PI)
    );

    let mut mj_cfg = Map::new();
    mj_cfg.insert("scene_path".to_owned(), json!(scene_path.to_string_lossy()));
    let mut scene_ctx = load_scene_context(Some(&mj_cfg), None).unwrap();
    scene_ctx.populate_joint_limits_from_model(&model).unwrap();
    let mut head_cfg = Map::new();
    head_cfg.insert("yaw".to_owned(), json!({ "range_rad": [-0.5, 0.5] }));
    let topo = build_resolved_topology(TopologyBuildRequest {
        mujoco_doc: Some(&mj_cfg),
        fallback_joint_names: &[],
        repo_root: tmp.path(),
        period_ns: Some(20_000_000),
        base_dir: None,
        scene_ctx: Some(&scene_ctx),
        head_cfg: Some(&head_cfg),
        head_cfg_provided: true,
    })
    .unwrap()
    .unwrap();
    assert_eq!(topo["control_hz"], 50);
    assert_eq!(topo["total_joints"], 3);
    assert_eq!(topo["body_joints_count"], 2);
    assert_eq!(topo["gimbal_joints_count"], 1);
    let limits = build_resolved_limits(Some(&topo)).unwrap();
    let body_joints = limits["body_joints"].as_array().unwrap();
    assert_eq!(body_joints.len(), 2);
    // Explicit yaw range [-0.5, 0.5] rad intersects MJCF [-60, 60] deg -> [-0.5, 0.5] rad -> ~[-28.64789, 28.64789] deg.
    let yaw_deg = limits["gimbal"]["yaw_deg"].as_array().unwrap();
    assert!((yaw_deg[0].as_f64().unwrap() + 28.64789).abs() < 1e-4);
    assert!((yaw_deg[1].as_f64().unwrap() - 28.64789).abs() < 1e-4);

    // Building topology without compiled model limits fails closed.
    let uncompiled_ctx = load_scene_context(Some(&mj_cfg), None).unwrap();
    assert!(
        build_resolved_topology(TopologyBuildRequest {
            mujoco_doc: Some(&mj_cfg),
            fallback_joint_names: &[],
            repo_root: tmp.path(),
            period_ns: Some(20_000_000),
            base_dir: None,
            scene_ctx: Some(&uncompiled_ctx),
            head_cfg: Some(&head_cfg),
            head_cfg_provided: true,
        })
        .is_err()
    );
}

#[test]
fn supervisor_aborts_promptly_when_required_daemon_exits_early() {
    let tmp = TempDir::new().unwrap();
    let run_dir = tmp.path().join("run-early-exit");
    let repo_root = tmp.path().join("repo");
    fs::create_dir_all(&repo_root).unwrap();

    let CliAction::Run(args) = LaunchArgs::parse_from_iter([
        "--run-dir",
        run_dir.to_str().unwrap(),
        "--repo-root",
        repo_root.to_str().unwrap(),
        "--sim-hald",
        "/bin/false",
        "--sim-mediad",
        "/bin/true",
        "--robot-core",
        "/bin/true",
        "--robot-app",
        "/bin/true",
    ])
    .unwrap() else {
        panic!("expected Run");
    };
    let stack = SimDesktopStack::from_launch_args(&args, &repo_root).unwrap();
    let t0 = Instant::now();
    let code = run_stack(&stack).unwrap();
    assert_ne!(code, 0, "early sim-hald failure must return non-zero code");
    assert!(
        t0.elapsed().as_secs() < 5,
        "supervisor must abort promptly instead of blocking 15s waiting for hal-rt.sock (elapsed={:?})",
        t0.elapsed()
    );
}
