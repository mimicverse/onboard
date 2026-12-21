// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Full end-to-end `sim-launch` materialization, single-compile pre-compilation, and warm-cache
//! `WorldEngine` boot verification.

#![forbid(unsafe_code)]

use std::{
    collections::BTreeMap,
    fs,
    path::{Path, PathBuf},
};

use onboard_hardware_sdk::release::{ActiveRelease, load_active_release, persist_active_release};
use onboard_robot_control_sdk::config::{CoreConfig, compute_approval_digest_v1};
use onboard_sim_engine::{WorldEngine, WorldEngineConfig, contracts::sha256_hex};
use onboard_sim_launch::{CliAction, LaunchArgs, SimDesktopStack, materialize_runtime_bundle};
use onboard_sim_mujoco::{MujocoRuntime, resolve_mujoco_lib_path};
use onboard_skill_sdk::{
    ArtifactRef, DeclarativePolicy, EntryMetadata, EntryPoseRef, LIBRARY_FORMAT_VERSION_V060,
    LibraryRelease, PolicyIoContractRef, SCOPE_DECLARATIVE_POLICY, SkillBundle, SkillContract,
    SkillEntry, SkillIdentity, VerificationReport, WorldIdentity, WorldMode,
    canonical_digest_bytes, canonical_encode_and_digest,
};
use serde_json::{Value, json};
use tempfile::TempDir;

fn write_file(path: &Path, bytes: &[u8]) {
    if let Some(parent) = path.parent() {
        fs::create_dir_all(parent).unwrap();
    }
    fs::write(path, bytes).unwrap();
}

fn minimal_binary_stl() -> Vec<u8> {
    let v0 = [0.0f32, 0.0, 0.0];
    let v1 = [0.05f32, 0.0, 0.0];
    let v2 = [0.0f32, 0.05, 0.0];
    let v3 = [0.0f32, 0.0, 0.05];
    let tris = [
        ([0.0, 0.0, -1.0], v0, v2, v1),
        ([0.0, -1.0, 0.0], v0, v1, v3),
        ([-1.0, 0.0, 0.0], v0, v3, v2),
        ([0.577, 0.577, 0.577], v1, v2, v3),
    ];
    let mut stl = vec![0u8; 80];
    stl.extend_from_slice(&(tris.len() as u32).to_le_bytes());
    for (n, a, b, c) in tris {
        for v in [n, a, b, c] {
            for f in v {
                stl.extend_from_slice(&f.to_le_bytes());
            }
        }
        stl.extend_from_slice(&0u16.to_le_bytes());
    }
    stl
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

fn make_skill_catalog(root: &Path, skill_id: &str) {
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
            "kd_gain": 0.0,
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
            description: format!("Integration skill {skill_id}"),
            maturity: "stable".into(),
            provenance: "integration-test".into(),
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
        verifier_id: "integration-verifier".into(),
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
        library: "integration-test".into(),
        version: "0.6.0".into(),
        entries: vec![bundle.entry.clone()],
        verifications: vec![bundle.verification.clone()],
    };
    let (lib_bytes, _) = canonical_encode_and_digest(&lib);
    write_file(&root.join("library.pb"), &lib_bytes);

    let entry_hex: String = bundle
        .entry_digest
        .iter()
        .map(|b| format!("{b:02x}"))
        .collect();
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
}

#[test]
fn interactive_sandbox_full_materialization_precompiles_once_and_hits_warm_cache() {
    let Some(mj_lib) = resolve_mujoco_lib_path(None).ok().filter(|p| p.is_file()) else {
        eprintln!("skipping full materialization test: libmujoco.so.4.0.1 not configured");
        return;
    };
    let tmp = TempDir::new().unwrap();
    let repo_root = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .unwrap()
        .parent()
        .unwrap()
        .to_path_buf();
    let overlay_dir = repo_root.join("simulation/worlds/studio-interactive");
    assert!(overlay_dir.join("world.json").is_file());

    let catalog = tmp.path().join("catalog");
    make_skill_catalog(&catalog, "walk");

    let stl_bytes = minimal_binary_stl();
    write_file(&tmp.path().join("scene/meshes/visual/box.stl"), &stl_bytes);

    let urdf_bytes = br#"<robot name="sandbox_test">
  <link name="base">
    <visual><geometry><mesh filename="../meshes/visual/box.stl"/></geometry></visual>
  </link>
  <link name="leg"/><link name="shin"/>
  <joint name="hip_l" type="revolute"><parent link="base"/><child link="leg"/><axis xyz="0 1 0"/><limit lower="-1.2" upper="1.2" effort="10" velocity="5"/></joint>
  <joint name="knee_l" type="revolute"><parent link="leg"/><child link="shin"/><axis xyz="0 1 0"/><limit lower="-1.5" upper="1.5" effort="10" velocity="5"/></joint>
</robot>"#;
    write_file(&tmp.path().join("scene/urdf/robot.urdf"), urdf_bytes);

    let act_bytes = serde_json::to_vec_pretty(&json!({
        "actuator": "sampled_pd_motor",
        "control_law": "sampled_pd_v1",
        "model": "stribeck_load_v1",
        "R": 1.6,
        "kt": 0.45,
        "armature": 0.004,
        "friction_base": 0.02,
        "friction_stribeck": 0.01,
        "friction_viscous": 0.005,
        "load_friction_motor": 0.0,
        "load_friction_external": 0.0,
        "load_friction_motor_stribeck": 0.0,
        "load_friction_external_stribeck": 0.0,
        "dtheta_stribeck": 0.1,
        "alpha": 2.0
    }))
    .unwrap();
    write_file(
        &tmp.path().join("scene/actuator/parameters.json"),
        &act_bytes,
    );

    let xml_path = tmp.path().join("scene/mjcf/robot.xml");
    let xml = r#"<mujoco model="sandbox_test">
  <compiler angle="radian" meshdir="../meshes/visual"/>
  <asset>
    <mesh name="box_mesh" file="box.stl"/>
  </asset>
  <worldbody>
    <body name="base" pos="0 0 0.4">
      <freejoint name="root"/>
      <geom name="base_vis" type="mesh" mesh="box_mesh" contype="0" conaffinity="0"/>
      <geom name="base_col" type="sphere" size="0.05" mass="1.0"/>
      <body name="leg" pos="0 0 -0.1">
        <joint name="hip_l" type="hinge" axis="0 1 0" limited="true" range="-1.2 1.2"/>
        <geom name="left_ankle_link_col" type="box" size="0.05 0.05 0.02" mass="0.3"/>
        <body name="shin" pos="0 0 -0.1">
          <joint name="knee_l" type="hinge" axis="0 1 0" limited="true" range="-1.5 1.5"/>
          <geom name="shin_col" type="box" size="0.03 0.03 0.05" mass="0.2"/>
        </body>
      </body>
    </body>
  </worldbody>
</mujoco>"#;
    write_file(&xml_path, xml.as_bytes());
    let scene_path = tmp.path().join("scene/scene.json");
    let scene_bytes = serde_json::to_vec_pretty(&json!({
        "schema_version": 1,
        "id": "sandbox-test",
        "source": { "kind": "unit_test" },
        "joint_order": ["hip_l", "knee_l"],
        "assets": {
            "urdf": { "path": "urdf/robot.urdf", "sha256": sha256_hex(urdf_bytes) },
            "mjcf": { "path": "mjcf/robot.xml", "sha256": sha256_hex(xml.as_bytes()) },
            "actuator_parameters": { "path": "actuator/parameters.json", "sha256": sha256_hex(&act_bytes) },
            "visual_meshes": [{ "path": "meshes/visual/box.stl", "sha256": sha256_hex(&stl_bytes) }]
        },
        "simulation": {
            "physics_dt": 0.002,
            "decimation": 10,
            "integrator": "implicitfast",
            "iterations": 50,
            "ls_iterations": 50,
            "ccd_iterations": 50,
            "floor_friction": [1.0, 0.005, 0.0001],
            "fixed_joints": []
        },
    }))
    .unwrap();
    write_file(&scene_path, &scene_bytes);

    let pose_path = tmp.path().join("pose.json");
    let pose_bytes = serde_json::to_vec_pretty(&json!({
        "joint_positions_rad": { "hip_l": 0.0, "knee_l": 0.0 },
        "root_position_m": [0.0, 0.0, 0.4],
        "root_orientation_wxyz": [1.0, 0.0, 0.0, 0.0],
    }))
    .unwrap();
    write_file(&pose_path, &pose_bytes);

    let mj_cfg_path = tmp.path().join("input-mujoco-config.json");
    write_file(
        &mj_cfg_path,
        &serde_json::to_vec_pretty(&json!({
            "scene_path": scene_path.to_string_lossy(),
            "scene_sha256": sha256_hex(&scene_bytes),
            "pose_path": pose_path.to_string_lossy(),
            "pose_sha256": sha256_hex(&pose_bytes),
            "head": false,
            "scenario": {
                "actuator": { "kp_gain": 48.0, "kd_gain": 160.0, "vin": 8.2 },
                "support_geoms": ["left_ankle_link_col"],
                "self_collision": true,
                "actuation_delay_steps": 0,
            }
        }))
        .unwrap(),
    );

    let run_dir = tmp.path().join("run");
    let CliAction::Run(args) = LaunchArgs::parse_from_iter([
        "--run-dir",
        run_dir.to_str().unwrap(),
        "--repo-root",
        repo_root.to_str().unwrap(),
        "--world-mode",
        "interactive_sandbox",
        "--world-overlay",
        overlay_dir.to_str().unwrap(),
        "--multi-robot-count",
        "4",
        "--skills-dir",
        catalog.to_str().unwrap(),
        "--mujoco-config",
        mj_cfg_path.to_str().unwrap(),
        "--mujoco-lib",
        mj_lib.to_str().unwrap(),
    ])
    .unwrap() else {
        panic!("expected Run");
    };
    let stack = SimDesktopStack::from_launch_args(&args, &repo_root).unwrap();
    let (mat, period_ns) = materialize_runtime_bundle(&stack).unwrap();
    assert_eq!(period_ns, 20_000_000);

    let worker_cfg_path = mat.mujoco_worker_config.as_ref().unwrap();
    let worker_doc: Value = serde_json::from_slice(&fs::read(worker_cfg_path).unwrap()).unwrap();
    assert_eq!(worker_doc["world_mode"], "interactive_sandbox");
    assert_eq!(worker_doc["interaction_enabled"], true);
    assert_eq!(worker_doc["multi_robot_count"], 4);
    assert!(worker_doc["head"].is_null());
    assert!(worker_doc["world_overlay"]["manifest_sha256"].is_string());
    assert!(worker_doc["config_sha256"].is_string());
    assert!(worker_doc.get("compiled_joint_limits_rad").is_none());
    assert!(worker_doc["canonical_poses"]["walk"]["sha256"].is_string());
    assert!(worker_doc["simulation_bundle"]["skills"]["walk"].is_object());
    assert_eq!(worker_doc["scenario"]["mode_actuation"]["walk"]["vin"], 8.4);

    // Pre-compiled world-artifact is ready on disk and boots WorldEngine via warm-cache hit!
    let mjb_path = run_dir.join("world-artifact/model.mjb");
    let scene_json_path = run_dir.join("world-artifact/world-scene.json");
    assert!(mjb_path.is_file() && scene_json_path.is_file());
    let mjb_mtime_before = fs::metadata(&mjb_path).unwrap().modified().unwrap();
    let typed_cfg = WorldEngineConfig::from_json_file(worker_cfg_path).unwrap();
    let engine = WorldEngine::new(MujocoRuntime::load(&mj_lib).unwrap(), typed_cfg).unwrap();
    assert!(engine.scene_doc().is_some());
    assert_eq!(
        fs::metadata(&mjb_path).unwrap().modified().unwrap(),
        mjb_mtime_before,
        "WorldEngine boot must hit warm cache without recompiling model.mjb"
    );

    // Process specs must NOT forward dead `--repo-root` to sim-hald or sim-mediad.
    let specs = stack.process_specs(Some(period_ns)).unwrap();
    for (name, argv) in &specs {
        if name == "sim-hald" || name == "sim-mediad" {
            assert!(
                !argv.iter().any(|a| a == "--repo-root"),
                "{name} still receives --repo-root"
            );
        }
    }

    let core_raw = fs::read(&mat.robot_core_config).unwrap();
    let core_doc: Value = serde_json::from_slice(&core_raw).unwrap();
    let core_typed: CoreConfig = serde_json::from_slice(&core_raw).unwrap();
    let loaded_release = load_active_release(&mat.active_release).unwrap();
    let expected_approval = compute_approval_digest_v1(
        &loaded_release.platform_digest,
        &loaded_release.catalog_digest,
        &core_typed.timing,
        &core_typed.policies,
        false,
    )
    .unwrap();
    let expected_approval_hex: String = expected_approval
        .iter()
        .map(|b| format!("{b:02x}"))
        .collect();
    assert_eq!(core_doc["enable_gimbal"], false);
    assert_eq!(core_doc["joint_names"], json!(["hip_l", "knee_l"]));
    assert_eq!(core_doc["timing"]["settle_timeout_ms"], 350);
    assert!(!core_typed.trial_override);
    assert_eq!(core_doc["trial_override"], false);
    assert_eq!(loaded_release.approval_digest, expected_approval);
    assert_eq!(core_typed.approval_digest_sha256, expected_approval_hex);

    // Pre-existing active-release.bin with tampered approval_digest MUST fail closed.
    let bad_rel_path = tmp.path().join("bad-active-release.bin");
    persist_active_release(
        &bad_rel_path,
        &ActiveRelease {
            approval_digest: [0xee; 32],
            ..loaded_release
        },
    )
    .unwrap();
    let CliAction::Run(bad_rel_args) = LaunchArgs::parse_from_iter([
        "--run-dir",
        tmp.path().join("run-bad-rel").to_str().unwrap(),
        "--repo-root",
        repo_root.to_str().unwrap(),
        "--skills-dir",
        catalog.to_str().unwrap(),
        "--mujoco-config",
        mj_cfg_path.to_str().unwrap(),
        "--mujoco-lib",
        mj_lib.to_str().unwrap(),
        "--active-release",
        bad_rel_path.to_str().unwrap(),
    ])
    .unwrap() else {
        panic!("expected Run");
    };
    let bad_rel_stack = SimDesktopStack::from_launch_args(&bad_rel_args, &repo_root).unwrap();
    let rel_err = materialize_runtime_bundle(&bad_rel_stack).unwrap_err();
    assert!(
        rel_err.to_string().contains("compute_approval_digest_v1"),
        "unexpected error: {rel_err:#}"
    );

    // Rejects canonical_poses overrides in input mujoco config.
    let bad_cfg_path = tmp.path().join("bad-mj.json");
    write_file(
        &bad_cfg_path,
        &serde_json::to_vec_pretty(&json!({
            "scene_path": scene_path.to_string_lossy(),
            "head": false,
            "canonical_poses": { "walk": { "path": pose_path.to_string_lossy() } },
        }))
        .unwrap(),
    );
    let CliAction::Run(bad_args) = LaunchArgs::parse_from_iter([
        "--run-dir",
        tmp.path().join("run-bad").to_str().unwrap(),
        "--repo-root",
        repo_root.to_str().unwrap(),
        "--skills-dir",
        catalog.to_str().unwrap(),
        "--mujoco-config",
        bad_cfg_path.to_str().unwrap(),
        "--mujoco-lib",
        mj_lib.to_str().unwrap(),
    ])
    .unwrap() else {
        panic!("expected Run");
    };
    let bad_stack = SimDesktopStack::from_launch_args(&bad_args, &repo_root).unwrap();
    let err = materialize_runtime_bundle(&bad_stack).unwrap_err();
    assert!(err.to_string().contains("canonical_poses overrides"));
}
