// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Layer-3 frozen skill-start freezing and `StartPolicy` submission on [`TaskExecutor`].

use http::StatusCode;
use onboard_robot_control_sdk::{
    ControlRequest, ControlResponse, MotionSnapshot, PolicyLaunchSpec,
};

use crate::safety::authority::MotionWritePermit;
use crate::simulation::SceneSkillStageToken;

use super::exec::{
    BodyMotionArmOutcome, FrozenSkillLaunch, SceneFailurePolicy, SkillStartOutcome, TaskError,
    TaskExecutor, channel_values_to_skill_input,
};

impl TaskExecutor {
    /// Returns `true` iff the catalog declares a `SafetyReflex` skill AND `robot-core`
    /// has preloaded that policy on the live `PlatformInfo` for `boot_id`.
    pub fn has_preloaded_safety_reflex_for(&self, boot_id: u128) -> bool {
        let Some(reflex_id) = self.safety_reflex_skill_id() else {
            return false;
        };
        self.sampler
            .platform_info_for(boot_id)
            .is_some_and(|info| info.policies.iter().any(|p| p.policy_id == reflex_id))
    }

    /// Validates non-empty & catalog-known `skill_id` fail-fast BEFORE claiming operator authority.
    pub fn validate_known_skill_id(&self, skill_id: &str) -> std::result::Result<(), TaskError> {
        let trimmed = skill_id.trim();
        if trimmed.is_empty() {
            return Err(TaskError::coded(
                StatusCode::BAD_REQUEST,
                "empty_skill_id",
                "skill_id cannot be empty",
            ));
        }
        let Some(catalog) = self.catalog.as_deref() else {
            return Err(TaskError::coded(
                StatusCode::SERVICE_UNAVAILABLE,
                "skill_catalog_unconfigured",
                "skill catalog is not configured",
            ));
        };
        if catalog.get(trimmed).is_none() {
            return Err(TaskError::coded(
                StatusCode::NOT_FOUND,
                "unknown_skill",
                format!("unknown skill_id '{trimmed}'"),
            ));
        }
        Ok(())
    }

    /// Freezes `StartIntent`, `PolicyLaunchSpec` (with authoritative `default_channel_values`
    /// and `entry_digest`), and `body_launch_epoch` synchronously at first trusted ingress.
    pub fn freeze_skill_start_at_ingress(
        &self,
        skill_id: &str,
    ) -> std::result::Result<FrozenSkillLaunch, TaskError> {
        self.preflight_motion(None)?;
        self.validate_known_skill_id(skill_id)?;
        let trimmed = skill_id.trim();
        let bundle = self
            .catalog
            .as_deref()
            .and_then(|c| c.get(trimmed))
            .expect("validated skill_id must exist in catalog");

        let prepared = self.prepare_body_start_context()?;

        let iface = bundle
            .entry
            .contract
            .as_ref()
            .and_then(|c| c.interface.as_ref());
        let initial_input = iface
            .and_then(|i| i.default_channel_values())
            .map(channel_values_to_skill_input);
        let arm_safety_reflex = iface.is_some_and(|i| i.arm_safety_reflex)
            && self.has_preloaded_safety_reflex_for(prepared.intent.expected_boot_id);

        Ok(FrozenSkillLaunch {
            skill_id: trimmed.to_owned(),
            frozen_intent: prepared.intent,
            spec: PolicyLaunchSpec {
                policy_id: trimmed.to_owned(),
                entry_digest: bundle.entry_digest,
                initial_input,
                deadman_ttl_ms: None,
                arm_safety_reflex,
            },
            launch_epoch: prepared.launch_epoch,
        })
    }

    /// Executes a pre-frozen skill start against `robot-core` under a typed [`MotionWritePermit`],
    /// pre-staging `SetSkillMode` (with optional `armed_reflex_skill_id`) BEFORE `StartPolicy`.
    /// When `cancel_existing_sim_test` is `false` (simulation episode restart),
    /// does not cancel the running scenario orchestrator or re-stage `sim_test_active`.
    pub(super) fn execute_frozen_skill_start_inner(
        &self,
        launch: FrozenSkillLaunch,
        permit: &MotionWritePermit,
        scene_policy: SceneFailurePolicy,
        cancel_existing_sim_test: bool,
    ) -> std::result::Result<(SkillStartOutcome, Option<MotionSnapshot>, u64), TaskError> {
        self.preflight_motion(Some(permit))?;

        let expected_boot_id = launch.frozen_intent.expected_boot_id;
        let launch_epoch = launch.launch_epoch;
        if cancel_existing_sim_test {
            let _ = self.cancel_simulation_test();
        }
        let sim_cancel_epoch = self.sim_test_cancel_epoch();
        let initial_channels = launch
            .spec
            .initial_input
            .as_ref()
            .map(|i| i.channels.clone());

        let mut scene_warning = None;
        let mut staged_scene_token: Option<SceneSkillStageToken> = None;
        if cancel_existing_sim_test {
            let has_sim_test = self.has_simulation_test(&launch.skill_id);
            let armed_reflex_skill_id =
                if launch.spec.arm_safety_reflex || self.has_safety_reflex_test(&launch.skill_id) {
                    self.safety_reflex_skill_id()
                } else {
                    None
                };

            // Pre-stage desktop scene mode & armed reflex target BEFORE tick 0.
            match self.scene.stage_skill_mode_with_test(
                &launch.skill_id,
                Some(has_sim_test),
                armed_reflex_skill_id.as_deref(),
            ) {
                Ok(tok) => staged_scene_token = Some(tok),
                Err(msg) => match scene_policy {
                    SceneFailurePolicy::FailClosed => {
                        return Err(TaskError::Status(StatusCode::CONFLICT, msg));
                    }
                    SceneFailurePolicy::WarnAndContinue => {
                        scene_warning = Some(msg);
                    }
                },
            }
        }

        let intent = launch.frozen_intent;
        let spec = launch.spec;
        let resp = match self.call_guarded_ordinary(
            permit,
            Some(launch_epoch),
            expected_boot_id,
            false,
            || Ok(()),
            |fence| {
                ControlRequest::StartPolicy {
                    intent,
                    spec: spec.clone(),
                }
                .fenced(fence)
            },
        ) {
            Ok(resp) => resp,
            Err(e) => {
                if let Some(tok) = staged_scene_token.take() {
                    let _ = self.scene.revert_staged_skill_mode(tok);
                }
                return Err(TaskError::from_core_call(&e));
            }
        };

        match resp {
            ControlResponse::Accepted { generation } => {
                if let BodyMotionArmOutcome::SupersededAfterAccept { compensation, .. } =
                    self.arm_or_compensate_body_motion(launch_epoch, generation, permit)
                {
                    if let Some(tok) = staged_scene_token.take() {
                        let _ = self.scene.revert_staged_skill_mode(tok);
                    }
                    let compensated_release_sent = compensation.is_accepted();
                    return Ok((
                        SkillStartOutcome {
                            skill_id: launch.skill_id,
                            boot_id: expected_boot_id,
                            generation,
                            superseded_after_accept: true,
                            compensated_release_sent,
                            compensation: Some(compensation),
                            scene_warning,
                        },
                        None,
                        sim_cancel_epoch,
                    ));
                }
                if let Some(channels) = initial_channels.as_deref() {
                    self.scene.set_skill_input(channels);
                }
                let post_snap = self.sampler.refresh();
                Ok((
                    SkillStartOutcome {
                        skill_id: launch.skill_id,
                        boot_id: expected_boot_id,
                        generation,
                        superseded_after_accept: false,
                        compensated_release_sent: false,
                        compensation: None,
                        scene_warning,
                    },
                    post_snap,
                    sim_cancel_epoch,
                ))
            }
            ControlResponse::Rejected { code, message, .. } => {
                if let Some(tok) = staged_scene_token.take() {
                    self.scene.revert_staged_skill_mode(tok);
                }
                let _ = self.sampler.refresh();
                Err(TaskError::CoreRejected { code, message })
            }
            _ => {
                if let Some(tok) = staged_scene_token.take() {
                    self.scene.revert_staged_skill_mode(tok);
                }
                Err(TaskError::coded(
                    StatusCode::BAD_GATEWAY,
                    "unexpected_core_reply",
                    "unexpected reply from robot-core for skill start",
                ))
            }
        }
    }
}
