// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Slot 0 safety-reflex lifecycle coordination over [`SkillSuccessTracker`].
//!
//! Ensures Slot 0 evaluates reflex recovery/brace using the exact validated [`ReflexSpec`] settle
//! contract shared with `onboard-robot-control-policy::FallReflexRuntime` (never fabricated
//! fallback posture thresholds or bare torque-on inference), and finalizes recovered, braced, and
//! untriggered episodes BEFORE `Release` / pose reset with identical denominator rules as
//! multi-robot companions.

use std::collections::BTreeMap;

use onboard_robot_control_sdk::ReflexSpec;
use serde_json::Value;

use crate::{
    contracts::quat_rotate_inverse,
    skill_eval::{EpisodeOutcome, EpisodeStage, SkillSuccessTracker},
};

/// Validated safety-reflex timing and upright-settle contract bound to the robot's joint topology.
///
/// Mirrors `onboard-robot-control-policy::FallReflexRuntime::step_episode_with` and
/// `ReflexConfig::upright_settled_now` exactly.
#[derive(Clone, Debug, PartialEq)]
pub struct ReflexSettleContract {
    pub max_slots: u64,
    pub gravity_target: [f64; 3],
    pub settle_start_slot: u64,
    pub settle_end_slot: u64,
    pub settle_consecutive_ticks: u32,
    pub max_tilt_rad: f64,
    pub max_gyro_rad_s: f64,
    pub max_joint_err_rad: f64,
    /// `(body_joint_idx, stand_ref_rad)` bound against `RobotTopology.body_joint_names`.
    pub body_stand_refs: Vec<(usize, f64)>,
    /// `(head_joint_idx, stand_ref_rad)` bound against `RobotTopology.head_joint_names`.
    pub head_stand_refs: Vec<(usize, f64)>,
}

impl ReflexSettleContract {
    /// Builds a validated [`ReflexSettleContract`] from a schema-valid [`ReflexSpec`] bound to
    /// platform body and head joint names. Returns `None` if validation fails or no body joint
    /// stand references bind.
    pub fn from_reflex_spec(
        spec: &ReflexSpec,
        body_joint_names: &[String],
        head_joint_names: &[String],
    ) -> Option<Self> {
        spec.validate().ok()?;
        let g = spec.arming.gravity_target;
        let g_norm = (g[0] * g[0] + g[1] * g[1] + g[2] * g[2]).sqrt();
        if !g_norm.is_finite() || g_norm < 1e-6 {
            return None;
        }
        let gravity_target = [g[0] / g_norm, g[1] / g_norm, g[2] / g_norm];

        let mut body_stand_refs = Vec::new();
        let mut head_stand_refs = Vec::new();
        for (jname, &ref_q) in &spec.settle.stand_reference_rad {
            if !ref_q.is_finite() {
                return None;
            }
            if let Some(bi) = body_joint_names.iter().position(|n| n == jname) {
                body_stand_refs.push((bi, ref_q));
            } else if let Some(hi) = head_joint_names.iter().position(|n| n == jname) {
                head_stand_refs.push((hi, ref_q));
            }
        }
        if body_stand_refs.is_empty() {
            return None;
        }
        Some(Self {
            max_slots: u64::from(spec.timing.max_slots),
            gravity_target,
            settle_start_slot: u64::from(spec.settle.window_start_slot),
            settle_end_slot: u64::from(spec.settle.window_end_slot),
            settle_consecutive_ticks: spec.settle.consecutive_ticks,
            max_tilt_rad: spec.settle.max_tilt_rad,
            max_gyro_rad_s: spec.settle.max_gyro_rad_s,
            max_joint_err_rad: spec.settle.max_joint_err_rad,
            body_stand_refs,
            head_stand_refs,
        })
    }

    /// Evaluates the exact upright-settled predicate shared with
    /// `onboard-robot-control-policy::ReflexConfig::upright_settled_now`.
    pub fn is_upright_settled(
        &self,
        root_quat_wxyz: [f64; 4],
        root_ang_vel: [f64; 3],
        body_q: &[f64],
        head_q: &[f64],
    ) -> bool {
        if !root_quat_wxyz.iter().all(|v| v.is_finite())
            || !root_ang_vel.iter().all(|v| v.is_finite())
        {
            return false;
        }
        let pg = quat_rotate_inverse(root_quat_wxyz, [0.0, 0.0, -1.0]);
        let pg_norm = (pg[0] * pg[0] + pg[1] * pg[1] + pg[2] * pg[2]).sqrt();
        if !pg_norm.is_finite() || pg_norm < 1e-6 {
            return false;
        }
        let dot = (pg[0] / pg_norm) * self.gravity_target[0]
            + (pg[1] / pg_norm) * self.gravity_target[1]
            + (pg[2] / pg_norm) * self.gravity_target[2];
        let tilt = dot.clamp(-1.0, 1.0).acos();
        let gyro_norm = (root_ang_vel[0] * root_ang_vel[0]
            + root_ang_vel[1] * root_ang_vel[1]
            + root_ang_vel[2] * root_ang_vel[2])
            .sqrt();
        if !tilt.is_finite()
            || !gyro_norm.is_finite()
            || tilt > self.max_tilt_rad
            || gyro_norm > self.max_gyro_rad_s
        {
            return false;
        }
        for &(bi, ref_q) in &self.body_stand_refs {
            let Some(&measured) = body_q.get(bi) else {
                return false;
            };
            if !measured.is_finite() || (measured - ref_q).abs() > self.max_joint_err_rad {
                return false;
            }
        }
        for &(hi, ref_q) in &self.head_stand_refs {
            let Some(&measured) = head_q.get(hi) else {
                return false;
            };
            if !measured.is_finite() || (measured - ref_q).abs() > self.max_joint_err_rad {
                return false;
            }
        }
        true
    }
}

/// Extracts validated `safety_reflex` contracts from a verified startup bundle bound to topology.
pub fn extract_reflex_settle_contracts(
    skills: Option<&BTreeMap<String, Value>>,
    body_joint_names: &[String],
    head_joint_names: &[String],
) -> BTreeMap<String, ReflexSettleContract> {
    let mut out = BTreeMap::new();
    let Some(skills) = skills else {
        return out;
    };
    for (sid, entry) in skills {
        let Some(raw_rx) = entry.get("safety_reflex").filter(|v| v.is_object()) else {
            continue;
        };
        let Ok(spec) = serde_json::from_value::<ReflexSpec>(raw_rx.clone()) else {
            continue;
        };
        if let Some(contract) =
            ReflexSettleContract::from_reflex_spec(&spec, body_joint_names, head_joint_names)
        {
            out.insert(sid.clone(), contract);
        }
    }
    out
}

/// Physical observation snapshot passed into [`Slot0ReflexTracker::observe_reflex_step`].
pub(crate) struct Slot0ReflexStepObs<'a> {
    pub cmd_generation: Option<u64>,
    pub body_all_off: bool,
    pub step: u64,
    pub root_quat_wxyz: [f64; 4],
    pub root_ang_vel: [f64; 3],
    pub body_q: &'a [f64],
    pub head_q: &'a [f64],
}

/// Slot 0 reflex episode tracking state owned by `WorldEngine`.
#[derive(Clone, Debug, Default)]
pub(crate) struct Slot0ReflexTracker {
    pub baseline_z: Option<f64>,
    pub triggered_generation: Option<u64>,
    pub triggered_step: Option<u64>,
    pub settle_contract: Option<ReflexSettleContract>,
    pub upright_streak: u32,
}

impl Slot0ReflexTracker {
    pub fn reset_episode(&mut self, baseline_z: Option<f64>) {
        self.baseline_z = baseline_z;
        self.clear_trigger();
    }

    pub fn clear_trigger(&mut self) {
        self.triggered_generation = None;
        self.triggered_step = None;
        self.settle_contract = None;
        self.upright_streak = 0;
    }

    pub fn on_triggered(
        &mut self,
        generation: u64,
        step: u64,
        contract: Option<ReflexSettleContract>,
    ) {
        self.triggered_generation = Some(generation);
        self.triggered_step = Some(step);
        self.settle_contract = contract;
        self.upright_streak = 0;
    }

    /// Evaluates one triggered Slot 0 reflex tick against the validated [`ReflexSettleContract`],
    /// mirroring `FallReflexRuntime::step_episode_with` (`UprightRecovered` vs `CompletedRelease`).
    ///
    /// Never infers recovery without a triggered episode and validated contract, and never infers
    /// recovery from bare energized duration past `max_slots`.
    pub fn observe_reflex_step(
        &mut self,
        skill_eval: &mut SkillSuccessTracker,
        obs: &Slot0ReflexStepObs<'_>,
    ) {
        if skill_eval.slot_stage(0) != Some(EpisodeStage::Triggered)
            || skill_eval.slot_pending_outcome(0).is_some()
            || obs.body_all_off
        {
            return;
        }
        let (Some(trig_gen), Some(trig_step), Some(contract)) = (
            self.triggered_generation,
            self.triggered_step,
            self.settle_contract.as_ref(),
        ) else {
            return;
        };
        if obs.cmd_generation != Some(trig_gen) {
            return;
        }
        let elapsed = obs.step.saturating_sub(trig_step);
        let window_expired = elapsed.saturating_add(1) >= contract.max_slots;
        let in_settle_window =
            elapsed >= contract.settle_start_slot && elapsed <= contract.settle_end_slot;
        let settled_now = contract.is_upright_settled(
            obs.root_quat_wxyz,
            obs.root_ang_vel,
            obs.body_q,
            obs.head_q,
        );
        self.upright_streak = if in_settle_window && settled_now {
            self.upright_streak.saturating_add(1)
        } else {
            0
        };
        if self.upright_streak >= contract.settle_consecutive_ticks {
            skill_eval.record_outcome(0, EpisodeOutcome::Recovered);
        } else if window_expired {
            skill_eval.record_outcome(0, EpisodeOutcome::Braced);
        }
    }

    /// Handles Slot 0 body de-energization (`Release` / `TorqueOff`) BEFORE torque drops:
    /// - Recovered or pushed-untriggered episodes finalize immediately before torque drops so
    ///   pre-reset `Release` never misclassifies recovery as `braced` or taints it via slumping.
    /// - Triggered episodes without recovery latch `Braced` and keep auditing through the observe
    ///   window until `reset_pose`.
    pub fn on_body_deenergizing(&mut self, skill_eval: &mut SkillSuccessTracker) {
        let Some(stage) = skill_eval.slot_stage(0) else {
            return;
        };
        match skill_eval.slot_pending_outcome(0) {
            Some(EpisodeOutcome::Recovered) => {
                skill_eval.finalize_episode(0, EpisodeOutcome::Recovered);
                self.clear_trigger();
            }
            Some(EpisodeOutcome::NotTriggered) => {
                skill_eval.finalize_episode(0, EpisodeOutcome::NotTriggered);
                self.clear_trigger();
            }
            Some(EpisodeOutcome::Braced) => {}
            Some(EpisodeOutcome::Aborted) => {
                skill_eval.abort_episode(0);
                self.clear_trigger();
            }
            None => match stage {
                EpisodeStage::Triggered => {
                    skill_eval.record_outcome(0, EpisodeOutcome::Braced);
                }
                EpisodeStage::Pushed => {
                    skill_eval.finalize_episode(0, EpisodeOutcome::NotTriggered);
                    self.clear_trigger();
                }
                EpisodeStage::Started => {
                    skill_eval.abort_episode(0);
                    self.clear_trigger();
                }
            },
        }
    }

    /// Finalizes or aborts any still-open Slot 0 episode right before a pose reset.
    ///
    /// Never infers `Recovered` from `!body_all_off`; an energized `Triggered` episode interrupted
    /// before settling or releasing is aborted without incrementing the completed denominator.
    pub fn finalize_before_reset(
        &mut self,
        skill_eval: &mut SkillSuccessTracker,
        body_all_off: bool,
    ) {
        let Some(stage) = skill_eval.slot_stage(0) else {
            return;
        };
        let outcome = if let Some(pending) = skill_eval.slot_pending_outcome(0) {
            pending
        } else {
            match stage {
                EpisodeStage::Triggered => {
                    if body_all_off {
                        EpisodeOutcome::Braced
                    } else {
                        EpisodeOutcome::Aborted
                    }
                }
                EpisodeStage::Pushed => EpisodeOutcome::NotTriggered,
                EpisodeStage::Started => EpisodeOutcome::Aborted,
            }
        };
        skill_eval.finalize_episode(0, outcome);
        self.clear_trigger();
    }
}
