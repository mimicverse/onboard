// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Shared test skill catalog builder (`R2-OB-12`), keeping every verification flag explicit so
//! board-qualified vs sim-only adversarial assertions remain crystal clear at call sites.

#![allow(dead_code)]

use std::collections::BTreeMap;

use onboard_robot_app::ports::{GimbalAxisSpec, RobotTopology};
use onboard_robot_control_sdk::MAX_BODY_JOINTS;
use onboard_skill_sdk::{
    ArtifactRef, ChannelDynamics, ChannelSpec, ChannelUiHint, DeclarativePolicy, EntryMetadata,
    EntryPoseRef, ExecutionModel, LoadedSkillCatalog, PolicyIoContractRef, RuntimeSkillCatalog,
    SCOPE_DECLARATIVE_POLICY, SkillBundle, SkillContract, SkillEntry, SkillIdentity,
    SkillInterfaceSpec, StopBehaviorKind, VerificationReport, canonical_digest_bytes,
    canonical_encode_and_digest,
};

pub struct SkillFixtureSpec<'a> {
    pub skill_id: &'a str,
    pub display_name: &'a str,
    pub description: &'a str,
    pub model_bytes: &'a [u8],
    pub channel_min_ticks: i64,
    pub channel_max_ticks: i64,
    pub include_ui_hint: bool,
    pub board_motion_allowed: bool,
    pub physical_effect_passed: bool,
    pub passed: bool,
    pub experimental: bool,
    pub maturity: &'a str,
    pub execution_model: ExecutionModel,
    pub entry_pose_id: &'a str,
    pub receiver_skill_id: Option<&'a str>,
    pub extra_channel_id: Option<&'a str>,
    pub arm_safety_reflex: bool,
}

impl<'a> SkillFixtureSpec<'a> {
    pub fn qualified_walk(skill_id: &'a str, display_name: &'a str) -> Self {
        Self {
            skill_id,
            display_name,
            description: "Continuous four-legged walk",
            model_bytes: b"demo-onnx-model-v060",
            channel_min_ticks: -500,
            channel_max_ticks: 500,
            include_ui_hint: true,
            board_motion_allowed: true,
            physical_effect_passed: true,
            passed: true,
            experimental: false,
            maturity: "stable",
            execution_model: ExecutionModel::ContinuousInteractive,
            entry_pose_id: "stand",
            receiver_skill_id: None,
            extra_channel_id: None,
            arm_safety_reflex: false,
        }
    }

    pub fn finite_transition(
        skill_id: &'a str,
        display_name: &'a str,
        entry_pose_id: &'a str,
        receiver_skill_id: &'a str,
    ) -> Self {
        Self {
            skill_id,
            display_name,
            description: "Finite posture transition program",
            model_bytes: b"transition-onnx-v060",
            channel_min_ticks: 0,
            channel_max_ticks: 0,
            include_ui_hint: false,
            board_motion_allowed: true,
            physical_effect_passed: true,
            passed: true,
            experimental: false,
            maturity: "stable",
            execution_model: ExecutionModel::FiniteProgram,
            entry_pose_id,
            receiver_skill_id: Some(receiver_skill_id),
            extra_channel_id: None,
            arm_safety_reflex: false,
        }
    }

    pub fn sim_only_walk() -> Self {
        Self {
            skill_id: "sim_only_walk",
            display_name: "Sim Only Walk",
            description: "Simulation-qualified skill",
            model_bytes: b"sim-only-onnx-v060",
            channel_min_ticks: -300,
            channel_max_ticks: 300,
            include_ui_hint: false,
            board_motion_allowed: false,
            physical_effect_passed: false,
            passed: false,
            experimental: true,
            maturity: "experimental",
            execution_model: ExecutionModel::ContinuousInteractive,
            entry_pose_id: "stand",
            receiver_skill_id: None,
            extra_channel_id: None,
            arm_safety_reflex: false,
        }
    }
}

pub fn build_skill_bundle(spec: &SkillFixtureSpec<'_>) -> SkillBundle {
    let model_bytes = spec.model_bytes.to_vec();
    let model_sha = canonical_digest_bytes(&model_bytes).to_vec();
    let ui_hint = spec.include_ui_hint.then(|| ChannelUiHint {
        label: "Forward Speed".into(),
        ui_step_ticks: Some(50),
        hotkey_inc: Some("ArrowUp".into()),
        hotkey_dec: Some("ArrowDown".into()),
    });
    let entry = SkillEntry {
        identity: Some(SkillIdentity {
            publisher: "mimicverse".into(),
            skill_id: spec.skill_id.into(),
            version: "0.6.0".into(),
            operating_scope: SCOPE_DECLARATIVE_POLICY.into(),
        }),
        contract: Some(SkillContract {
            id: format!("{}_v1", spec.skill_id),
            version: "1".into(),
            target_type: None,
            observation_type: None,
            results: vec![],
            role: "locomotion".into(),
            max_sample_age_ms: 40,
            max_runtime_ms: 0,
            applicable_scenario: "flat_ground".into(),
            exit_condition: "operator_stop".into(),
            interface: Some(SkillInterfaceSpec {
                execution_model: spec.execution_model as i32,
                channels: if matches!(
                    spec.execution_model,
                    ExecutionModel::FiniteProgram | ExecutionModel::SafetyReflex
                ) {
                    vec![]
                } else {
                    let mut chs = vec![ChannelSpec {
                        id: "vx".into(),
                        scale_exp: -3,
                        min_ticks: spec.channel_min_ticks,
                        max_ticks: spec.channel_max_ticks,
                        origin_ticks: 0,
                        step_ticks: 10,
                        default_ticks: 100,
                        dynamics: ChannelDynamics::Rate as i32,
                        unit: "m/s".into(),
                        reference_frame: "base".into(),
                        ui_hint,
                    }];
                    if let Some(extra) = spec.extra_channel_id {
                        chs.push(ChannelSpec {
                            id: extra.into(),
                            scale_exp: -3,
                            min_ticks: spec.channel_min_ticks,
                            max_ticks: spec.channel_max_ticks,
                            origin_ticks: 0,
                            step_ticks: 10,
                            default_ticks: 0,
                            dynamics: ChannelDynamics::Rate as i32,
                            unit: "rad/s".into(),
                            reference_frame: "base".into(),
                            ui_hint: None,
                        });
                    }
                    chs
                },
                stop_behavior: if matches!(
                    spec.execution_model,
                    ExecutionModel::FiniteProgram | ExecutionModel::SafetyReflex
                ) {
                    StopBehaviorKind::CancelOnly as i32
                } else {
                    StopBehaviorKind::ZeroRates as i32
                },
                arm_safety_reflex: spec.arm_safety_reflex,
            }),
        }),
        metadata: Some(EntryMetadata {
            display_name: spec.display_name.into(),
            description: spec.description.into(),
            maturity: spec.maturity.into(),
            experimental: spec.experimental,
            voice_visible: true,
            required_warnings: vec![],
            provenance: "test".into(),
        }),
        evidence_contract: None,
        policy: Some(DeclarativePolicy {
            policy_io_contract: Some(PolicyIoContractRef {
                contract_id: format!("{}_io_v1", spec.skill_id),
                canonical_sha256: vec![0x33; 32],
                period_ms: 20,
                action_dim: 23,
                observation_dim: 78,
            }),
            entry_pose: Some(EntryPoseRef {
                pose_id: spec.entry_pose_id.into(),
                pose_sha256: vec![0x44; 32],
                joint_positions_rad: vec![0.0; 23],
            }),
            receiver_skill_id: spec.receiver_skill_id.map(str::to_owned),
            control_profile_digest: vec![0x55; 32],
            model_artifact_ref: Some(ArtifactRef {
                role: "policy_model".into(),
                path: "policy.onnx".into(),
                media_type: "application/octet-stream".into(),
                sha256: model_sha,
                size_bytes: model_bytes.len() as u64,
            }),
            reference_artifact_ref: None,
            phase_ramp_duration_ms: 200,
            history_reset_slots: None,
            inference_latency_slots: None,
        }),
        artifacts: vec![],
    };
    let (_, entry_digest) = canonical_encode_and_digest(&entry);
    let verification = VerificationReport {
        entry_digest: entry_digest.to_vec(),
        board_motion_allowed: spec.board_motion_allowed,
        test_evidence_sha256: vec![0x77; 32],
        passed: spec.passed,
        verifier_id: "test-verifier".into(),
        verified_at_utc_ms: 1_700_000_000_000,
        verified_world: None,
        physical_effect_passed: spec.physical_effect_passed,
    };
    let mut members = BTreeMap::new();
    members.insert("policy.onnx".into(), model_bytes);
    SkillBundle::build(entry, verification, members).expect("build test .skill bundle")
}

pub fn build_skill_catalog(
    specs: &[SkillFixtureSpec<'_>],
    catalog_generation: u64,
) -> RuntimeSkillCatalog {
    let bundles = specs.iter().map(build_skill_bundle).collect();
    LoadedSkillCatalog::from_bundles(bundles, None, None, catalog_generation)
        .expect("build test catalog")
        .into_runtime_catalog()
}

pub fn test_topology_with_body(body_joint_names: Vec<String>) -> RobotTopology {
    let len = body_joint_names.len();
    RobotTopology {
        trusted: true,
        body_joint_names,
        body_limits: vec![None; len],
        gimbal_axes: [
            Some(GimbalAxisSpec {
                name: "head_yaw_joint".to_owned(),
                role: "yaw".to_owned(),
                min_rad: None,
                max_rad: None,
            }),
            Some(GimbalAxisSpec {
                name: "head_pitch_joint".to_owned(),
                role: "pitch".to_owned(),
                min_rad: None,
                max_rad: None,
            }),
            Some(GimbalAxisSpec {
                name: "head_roll_joint".to_owned(),
                role: "roll".to_owned(),
                min_rad: None,
                max_rad: None,
            }),
        ],
        control_hz: 50,
        topology_sha256: None,
        limits_sha256: None,
        electrical_limits: None,
    }
}

pub fn test_topology() -> RobotTopology {
    test_topology_with_body((0..MAX_BODY_JOINTS).map(|i| format!("joint_{i}")).collect())
}
