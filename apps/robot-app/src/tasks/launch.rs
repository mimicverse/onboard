// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Acyclic Layer-3 skill-start facade uniting `tasks::exec` with optional simulation test launch
//! (`#[cfg(feature = "simulation")] tasks::sim_test`) without sibling module cycles.

use std::sync::Arc;

use crate::safety::authority::MotionWritePermit;

use super::exec::{
    FrozenSkillLaunch, SceneFailurePolicy, SkillStartOutcome, TaskError, TaskExecutor,
};

impl TaskExecutor {
    /// Executes a pre-frozen skill start against `robot-core` under a typed [`MotionWritePermit`].
    ///
    /// Pass `start_sim_test = true` for normal operator/Agent/Voice launches (which pre-stages
    /// desktop scene mode and starts any declared simulation test runner), or `false` when
    /// launching inside an existing scenario runner without recursion.
    pub fn execute_frozen_skill_start(
        self: &Arc<Self>,
        launch: FrozenSkillLaunch,
        permit: &MotionWritePermit,
        scene_policy: SceneFailurePolicy,
        start_sim_test: bool,
    ) -> std::result::Result<SkillStartOutcome, TaskError> {
        let (outcome, post_snap, sim_cancel_epoch) =
            self.execute_frozen_skill_start_inner(launch, permit, scene_policy, start_sim_test)?;

        #[cfg(feature = "simulation")]
        if start_sim_test
            && !outcome.superseded_after_accept
            && self.has_simulation_test(&outcome.skill_id)
        {
            let initial_motion = super::sim_test::StartedEpisodeMotion {
                boot_id: outcome.boot_id,
                generation: outcome.generation,
                reflex_trigger_seq: post_snap
                    .as_ref()
                    .filter(|s| s.boot_id == outcome.boot_id)
                    .map_or(0, |s| s.reflex_trigger_seq),
            };
            let _ = super::sim_test::start_simulation_test(
                self,
                outcome.skill_id.clone(),
                permit.clone(),
                initial_motion,
                sim_cancel_epoch,
            );
        }
        #[cfg(not(feature = "simulation"))]
        let _ = (post_snap, sim_cancel_epoch);

        Ok(outcome)
    }
}
