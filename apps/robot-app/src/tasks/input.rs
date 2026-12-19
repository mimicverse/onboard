// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Unified live skill input validation and submission (`execute_skill_input`).
//!
//! Derives active skill identity SOLELY from `robot-core`'s live `MotionSnapshot.active_policy_id`,
//! verifies typed [`MotionWritePermit`] inside the Core send lock,
//! freezes indeterminate outcomes uniformly via `call_guarded_ordinary`, and enforces strict
//! enqueue-time `(boot_id, generation, skill_id)` binding for automated Voice/Agent inputs.

use std::collections::BTreeMap;

use http::StatusCode;
use onboard_robot_control_sdk::{
    ControlErrorCode, ControlRequest, ControlResponse, MotionMode, MotionPhase, MotionSnapshot,
    SkillInput,
};
use onboard_skill_sdk::{ChannelValue, ChannelValues, RuntimeSkillCatalog};

use crate::{motion::serialize_enum_snake_case, safety::authority::MotionWritePermit};

use super::exec::{TaskError, TaskExecutor, channel_values_to_skill_input};

/// Explicit generation & identity binding target for [`TaskExecutor::execute_skill_input`].
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum SkillInputTarget {
    /// Automated callers (Agent / Voice): strictly pinned to the execution observed at enqueue
    /// time. Never silently rebinds on `StaleGeneration` or identity drift.
    Pinned {
        boot_id: Option<u128>,
        generation: u64,
        skill_id: Option<String>,
    },
    /// Interactive operator input: optionally pinned to UI's observed generation.
    OperatorDynamic { expected_generation: Option<u64> },
}

impl SkillInputTarget {
    fn is_pinned_generation(&self) -> bool {
        match self {
            Self::Pinned { .. } => true,
            Self::OperatorDynamic {
                expected_generation,
            } => expected_generation.is_some_and(|g| g != 0),
        }
    }
}

impl TaskExecutor {
    /// Validates a complete skill channel vector against `robot-core`'s live `active_policy_id`
    /// and submits `ControlRequest::UpdatePolicyInput` under `call_guarded_ordinary` verified
    /// against `permit`.
    pub fn execute_skill_input(
        &self,
        channels: &BTreeMap<String, i64>,
        target: SkillInputTarget,
        permit: &MotionWritePermit,
    ) -> std::result::Result<ControlResponse, TaskError> {
        self.preflight_motion(Some(permit))?;
        let Some(catalog) = self.catalog.as_deref() else {
            return Err(TaskError::coded(
                StatusCode::SERVICE_UNAVAILABLE,
                "skill_catalog_unconfigured",
                "skill catalog is not configured",
            ));
        };
        self.check_input_args(channels, &target)?;

        // Hot path: 1 RPC when cached snapshot is already Policy/Active and matches `target`.
        if let Some(cached) = self.sampler.cached()
            && cached.mode == MotionMode::Policy
            && cached.phase == MotionPhase::Active
        {
            let input =
                self.validate_skill_input_for_snapshot(catalog, &cached, channels, &target)?;
            let resp = self.submit_validated_skill_input(&cached, input, permit)?;
            if !matches!(
                resp,
                ControlResponse::Rejected {
                    code: ControlErrorCode::StaleGeneration,
                    ..
                }
            ) {
                return Ok(resp);
            }
            if target.is_pinned_generation() {
                let _ = self.sampler.refresh();
                return Ok(resp);
            }
        }

        let Some(snap) = self.sampler.refresh() else {
            return Err(TaskError::coded(
                StatusCode::SERVICE_UNAVAILABLE,
                "core_unavailable",
                "robot-core unavailable",
            ));
        };
        let input = self.validate_skill_input_for_snapshot(catalog, &snap, channels, &target)?;
        self.submit_validated_skill_input(&snap, input, permit)
    }

    /// Refreshes live Core telemetry ONCE and runs the single authoritative `SkillInput`
    /// identity/generation/channel validation without yet submitting (used by Voice to validate
    /// before consuming a write-step budget, eliminating duplicate checks and double refreshes).
    pub fn prepare_skill_input(
        &self,
        channels: &BTreeMap<String, i64>,
        target: &SkillInputTarget,
    ) -> std::result::Result<(MotionSnapshot, SkillInput), TaskError> {
        self.preflight_motion(None)?;
        let Some(catalog) = self.catalog.as_deref() else {
            return Err(TaskError::coded(
                StatusCode::SERVICE_UNAVAILABLE,
                "skill_catalog_unconfigured",
                "skill catalog is not configured",
            ));
        };
        self.check_input_args(channels, target)?;
        let Some(snap) = self.sampler.refresh() else {
            return Err(TaskError::coded(
                StatusCode::SERVICE_UNAVAILABLE,
                "core_unavailable",
                "robot-core unavailable",
            ));
        };
        let input = self.validate_skill_input_for_snapshot(catalog, &snap, channels, target)?;
        Ok((snap, input))
    }

    /// Submits a previously validated `(snap, input)` from [`Self::prepare_skill_input`] under
    /// `call_guarded_ordinary` with ZERO extra `sampler.refresh()`.
    pub fn submit_validated_skill_input(
        &self,
        snap: &MotionSnapshot,
        input: SkillInput,
        permit: &MotionWritePermit,
    ) -> std::result::Result<ControlResponse, TaskError> {
        self.preflight_motion(Some(permit))?;
        let scene_channels = input.channels.clone();
        let expected_boot_id = snap.boot_id;
        let generation = snap.generation;
        let seq = self.next_seq();
        let resp = self
            .call_guarded_ordinary(
                permit,
                None,
                expected_boot_id,
                true,
                || {
                    if let Some(live) = self.sampler.cached()
                        && (live.boot_id != expected_boot_id || live.generation != generation)
                    {
                        return Err("stale_generation");
                    }
                    Ok(())
                },
                |fence| {
                    ControlRequest::UpdatePolicyInput {
                        expected_boot_id,
                        generation,
                        sequence: seq,
                        input: input.clone(),
                    }
                    .fenced(fence)
                },
            )
            .map_err(|e| TaskError::from_core_call(&e))?;
        if matches!(resp, ControlResponse::Accepted { .. }) {
            self.scene.set_skill_input(&scene_channels);
        }
        Ok(resp)
    }

    fn check_input_args(
        &self,
        channels: &BTreeMap<String, i64>,
        target: &SkillInputTarget,
    ) -> std::result::Result<(), TaskError> {
        if channels.is_empty() {
            return Err(TaskError::coded(
                StatusCode::BAD_REQUEST,
                "empty_channels",
                "channels map must be non-empty",
            ));
        }
        if matches!(target, SkillInputTarget::Pinned { generation: 0, .. }) {
            return Err(TaskError::coded(
                StatusCode::BAD_REQUEST,
                "missing_expected_generation",
                "pinned skill input requires a positive generation",
            ));
        }
        Ok(())
    }

    fn validate_skill_input_for_snapshot(
        &self,
        catalog: &RuntimeSkillCatalog,
        snap: &MotionSnapshot,
        channels: &BTreeMap<String, i64>,
        target: &SkillInputTarget,
    ) -> std::result::Result<SkillInput, TaskError> {
        if snap.mode != MotionMode::Policy || snap.phase == MotionPhase::Idle {
            return Err(TaskError::coded(
                StatusCode::CONFLICT,
                "no_active_skill",
                "no active policy skill on robot-core",
            ));
        }
        if snap.phase != MotionPhase::Active {
            return Err(TaskError::coded(
                StatusCode::CONFLICT,
                "skill_not_active",
                format!(
                    "cannot update skill input while motion phase is {}",
                    serialize_enum_snake_case(snap.phase)
                ),
            ));
        }

        // Core owns active skill identity exclusively.
        let Some(skill_id) = snap.active_policy_id.as_deref() else {
            return Err(TaskError::coded(
                StatusCode::CONFLICT,
                "no_active_skill",
                "active skill identity unavailable from robot-core snapshot",
            ));
        };

        match target {
            SkillInputTarget::Pinned {
                boot_id,
                generation,
                skill_id: expected_skill_id,
            } => {
                if let Some(exp_boot) = *boot_id
                    && snap.boot_id != exp_boot
                {
                    return Err(TaskError::coded(
                        StatusCode::CONFLICT,
                        "core_boot_or_topology_changed",
                        "robot-core restarted since skill input was bound",
                    ));
                }
                if snap.generation != *generation {
                    return Err(TaskError::coded(
                        StatusCode::CONFLICT,
                        "stale_generation",
                        format!(
                            "skill generation {generation} is no longer active (live={})",
                            snap.generation
                        ),
                    ));
                }
                if let Some(exp_skill) = expected_skill_id.as_deref()
                    && skill_id != exp_skill
                {
                    return Err(TaskError::coded(
                        StatusCode::CONFLICT,
                        "skill_identity_mismatch",
                        format!("bound skill '{exp_skill}' differs from active skill '{skill_id}'"),
                    ));
                }
            }
            SkillInputTarget::OperatorDynamic {
                expected_generation,
            } => {
                if let Some(exp_gen) = expected_generation.filter(|&g| g != 0)
                    && snap.generation != exp_gen
                {
                    return Err(TaskError::coded(
                        StatusCode::CONFLICT,
                        "stale_generation",
                        format!(
                            "skill generation {exp_gen} is no longer active (live={})",
                            snap.generation
                        ),
                    ));
                }
            }
        }

        let Some(bundle) = catalog.get(skill_id) else {
            return Err(TaskError::coded(
                StatusCode::CONFLICT,
                "skill_not_in_catalog",
                format!("active skill '{skill_id}' is missing from the loaded catalog"),
            ));
        };
        let Some(iface) = bundle
            .entry
            .contract
            .as_ref()
            .and_then(|c| c.interface.as_ref())
        else {
            return Err(TaskError::coded(
                StatusCode::BAD_REQUEST,
                "skill_has_no_interface",
                format!("skill '{skill_id}' declares no interactive interface"),
            ));
        };
        if !iface.supports_set_input() {
            return Err(TaskError::coded(
                StatusCode::CONFLICT,
                "set_input_not_supported",
                format!("skill '{skill_id}' does not support live channel input"),
            ));
        }
        let cv = ChannelValues {
            values: channels
                .iter()
                .map(|(k, &v)| ChannelValue {
                    channel_id: k.clone(),
                    value_ticks: v,
                })
                .collect(),
        };
        let complete = iface.validate_complete_channel_values(&cv).map_err(|msg| {
            TaskError::coded(
                StatusCode::BAD_REQUEST,
                "channel_validation_failed",
                msg.to_owned(),
            )
        })?;
        Ok(channel_values_to_skill_input(
            complete.into_channel_values(),
        ))
    }
}
