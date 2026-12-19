// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Pure-Rust v0.6.0 isomorphic MuJoCo desktop simulation launcher (`onboard-sim-launch`).
//!
//! Strictly acyclic layered module hierarchy:
//! - Layer 0: `args`, `contracts`
//! - Layer 1: `bundle_archive`, `bundle`
//! - Layer 2: `scene_topology`, `discover`
//! - Layer 3: `stack`, `materialize`
//! - Layer 4: `supervisor`

#![forbid(unsafe_code)]

pub mod args;
pub mod bundle;
pub mod bundle_archive;
pub mod contracts;
pub mod discover;
pub mod materialize;
pub mod scene_topology;
pub mod stack;
pub mod supervisor;

pub use crate::{
    args::{CliAction, LaunchArgs, usage_text, version_text},
    bundle::{
        CanonicalPoseEntry, ControlManifestBundle, SkillsBundle, discover_skills_bundle,
        load_control_manifest_bundle,
    },
    bundle_archive::{
        build_mode_actuation_from_skills, compute_sdk_catalog_digest, extract_skill_period_ns,
        extract_timing_from_skills, filter_frozen_pose_bytes, load_skill_profiles,
        verify_unpacked_skill_against_bundle,
    },
    contracts::{
        MjcfXmlMetadata, ResolvedHeadConfig, SOCKET_AGENT, SOCKET_CONTROL, SOCKET_HAL_MEDIA,
        SOCKET_HAL_RT, SOCKET_POSE, SOCKET_RELAY, SOCKET_SIM_WORLD, canonical_json_sha256_domain,
        compute_platform_digest_v2, extract_model_joint_limits, locate_control_manifest,
        parse_mjcf_xml_metadata, parse_mjcf_xml_metadata_str, resolve_camera_mount_name,
        resolve_control_timing_budgets, resolve_head_config_value, resolve_manifest_member,
        verify_file_sha256, xml_explicitly_unlimited_joints,
    },
    discover::{
        DiscoveredMujocoConfig, cleanup_stale_sockets, default_repo_root, discover_mujoco_config,
        discover_mujoco_lib, discover_onboard_binary, discover_ort_lib, discover_relay_settings,
        discover_robot_core, discover_skills_dir, synthesize_default_mujoco_config,
    },
    materialize::materialize_runtime_bundle,
    scene_topology::{
        DigestInputs, SceneContext, TopologyBuildRequest, build_resolved_limits,
        build_resolved_topology, compute_real_config_digests, load_default_head_actuators,
        load_scene_context, resolve_effective_period_ns, resolve_head_config,
        resolve_scene_joint_order,
    },
    stack::{AgentHostLaunch, MaterializedFiles, SimDesktopStack},
    supervisor::{run_stack, wait_for_socket},
};
