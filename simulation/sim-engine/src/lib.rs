// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

#![forbid(unsafe_code)]

//! Pure-Rust MuJoCo 4.0.1 simulation engine (`onboard-sim-engine`).
//!
//! Strictly acyclic layered module hierarchy:
//! - Layer 0: `contracts`, `stillness`
//! - Layer 1: `actuator`, `gimbal`, `world_bundle`, `disturbance`, `skill_eval`,
//!   `scene_assets`, `world_scene`
//! - Layer 2: `config`
//! - Layer 3: `compiler_spec`, `compiler`, `policy_catalog`
//! - Layer 4: `companion`
//! - Layer 5: `robot_slice`
//! - Layer 6: `fleet_assets`, `fleet`
//! - Layer 7: `world_engine_init`, `world_engine`

pub mod actuator;
pub mod actuator_params;
pub mod companion;
pub mod compiler;
pub mod compiler_spec;
pub mod config;
pub mod contracts;
pub mod disturbance;
pub mod fleet;
pub mod fleet_assets;
pub mod gimbal;
pub mod policy_catalog;
pub mod robot_slice;
pub mod scene_assets;
pub mod skill_eval;
pub mod slot0_eval;
pub mod stillness;
pub mod world_bundle;
pub mod world_engine;
pub mod world_engine_init;
pub mod world_scene;

pub use crate::{
    actuator::{
        ActuatorLawStepOutput, ActuatorOverrides, ActuatorParameters, DriveJointFeedback,
        SampledPdCore, SampledPdDrive, SampledPdStepInput, accumulate_friction_by_dof,
        configure_actuator, load_actuator_parameters,
    },
    compiler::{
        CompileConfigDigestRequest, CompileWorldRequest, CompiledWorld, EnsureWorldArtifactRequest,
        ModelAssemblyInputs, VerifiedWorldArtifact, VerifyWorldArtifactRequest,
        assemble_world_model, compile_shared_multi_robot_model, compile_world,
        compute_compile_config_sha256, ensure_world_artifact, verify_world_artifact,
    },
    compiler_spec::{
        ContactModeParams, apply_mode_contacts, apply_support_geom_contacts,
        collect_declared_support_geoms, find_model_backlash_joints,
    },
    config::{
        CameraMountConfig, CanonicalPoseRef, ControlAck, EngineTickSnapshot, ScenarioConfig,
        SimulationBundle, Slot0StepCommand, WorldEngineConfig, WorldOverlayConfig,
        WorldReadyMetadata,
    },
    contracts::{FleetStatus, PhysicsGrid, RobotTopology},
    disturbance::{
        ActivePush, BodyLocalAabb, InteractionEngine, apply_point_force_ft, apply_point_force_xfrc,
        compute_body_local_aabb, format_active_push, sample_windward_surface_point_local,
    },
    fleet::{AttachedFleet, FleetLifecycle, FleetManager, FleetMode, SharedFleetAssets},
    gimbal::{HeadAxisConfig, HeadAxisParams, HeadConfig, HeadDrive},
    policy_catalog::{
        PolicyBindTopology, ReflexStepEvaluator, SharedContinuousSkill, SharedPolicyCatalog,
        SharedReflexSkill, SkillActuationProfile, discover_skill_test_metadata,
    },
    robot_slice::{RobotSlice, SlotDriver},
    scene_assets::{
        InitialPose, Scene, SceneSimulationConfig, load_initial_pose, mjcf_meshes, read_scene,
        urdf_meshes,
    },
    skill_eval::{
        CompanionEpisodeView, EpisodeOutcome, EpisodeStage, SkillSuccessCriteria,
        SkillSuccessTracker, SlotEvalView,
    },
    slot0_eval::ReflexSettleContract,
    stillness::{BODY_STILL_MAX_GAP_NS, BODY_STILL_RATE_RADPS, BodyStillnessTracker},
    world_bundle::{WorldBundle, load_world_bundle, validate_posix_relpath},
    world_engine::WorldEngine,
};
