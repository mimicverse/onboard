// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Layer 3 in-process skill catalog & execution orchestration backed directly by
//! `onboard-skill-sdk`.
//!
//! Strictly acyclic internal layering:
//! `catalog -> outcome -> exec -> {direct, input, stop, reset, skill_start, sim_test} -> prepare -> launch`.

pub mod catalog;
mod direct;
pub mod exec;
mod input;
mod launch;
pub mod outcome;
mod prepare;
#[cfg(feature = "simulation")]
mod reset;
#[cfg(feature = "simulation")]
pub mod sim_test;
mod skill_start;
pub mod stop;

pub use catalog::{
    SkillChannelSummary, SkillInterfaceSummary, VoiceCatalogSnapshot, VoiceSkillSummary,
    default_deadman_ttl_ms, requires_deadman_lease,
};
pub use direct::{
    MANUAL_GAIN_SCALE_DEFAULT, MANUAL_GAIN_SCALE_MAX, MANUAL_GAIN_SCALE_MIN,
    validate_manual_gain_scale,
};
pub use exec::{
    BodyMotionArmOutcome, CompensatedReleaseOutcome, EmergencyStopOrigin, EmergencyStopTrip,
    ExitKind, FrozenSkillLaunch, SceneFailurePolicy, SkillStartOutcome, TaskError, TaskExecutor,
};
pub use input::SkillInputTarget;
pub use stop::{DomainStopTransaction, ScopeStopResult};
