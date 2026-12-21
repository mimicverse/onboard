// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Per-companion policy brain (`CompanionBrain`) driven by `onboard-robot-control-policy`.
//!
//! Uses shared `Arc<SkillPolicy>` / `Arc<ReflexPolicy>` from `policy_catalog` with per-slot
//! `Box<dyn PolicyState>` and `FallReflexRuntime`.

use std::{f64::consts::TAU, sync::Arc};

use anyhow::{Context, Result};
use onboard_hardware_sdk::hal_rt::{
    BodyObservation as HalBodyObservation, DeviceEpoch, DeviceGuardSnapshot, DeviceState,
    GimbalCmdOutcome, GimbalFeedback, GimbalRunState, JointFeedback as HalJointFeedback,
    MAX_BODY_JOINTS, MAX_GIMBAL_AXES, OutputEvidence,
};
use onboard_robot_control_policy::{
    DeviceJointFeedbackView, FallReflexRuntime, PolicyObservation, PolicyReference, PolicyState,
    ProtectingEpisode, ReflexStepDecision, body_observation_from_device,
};
use onboard_robot_control_sdk::SkillInput;
use onboard_sim_scenario::{
    ARENA_RETURN_MARGIN_M, Rng64, SimTestScenario, SimTestSpec, apply_arena_return_steering_ticks,
    is_push_retry_due, pick_scenario, sample_channel_ticks, sec_to_ticks,
};

pub use crate::policy_catalog::*;
use crate::{
    contracts::quantize_direct_gain_register,
    skill_eval::{EpisodeOutcome, EpisodeStage},
    stillness::{BODY_STILL_MAX_GAP_NS, BodyStillnessTracker},
};

/// Companion high-level operational phase.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum CompanionPhase {
    Idle,
    Upright,
    Protecting(ProtectingEpisode),
    Observe,
    Continuous,
    Mirror,
}

/// Live body/head sensor snapshot assembled once per tick for one companion.
pub struct CompanionObs<'a> {
    pub body_joint_names: &'a [String],
    pub body_q: &'a [f64],
    pub body_qd: &'a [f64],
    pub head_q: &'a [f64],
    pub head_hal_slots: &'a [usize],
    pub head_present_mask: u8,
    pub ang_vel: [f64; 3],
    pub proj_grav: [f64; 3],
    pub root_quat_wxyz: [f64; 4],
    pub pos_xy: (f64, f64),
    pub root_z: f64,
    pub body_target: &'a [f64],
    pub head_target: &'a [f64],
    pub body_energized: bool,
    pub head_adopted: bool,
    pub period_ns: u64,
}

/// Actions returned by [`CompanionBrain`] for the owning `RobotSlice` to apply on this tick.
#[derive(Clone, Debug, Default)]
pub struct CompanionStepAction {
    pub body_target: Option<Vec<f64>>,
    pub head_target: Option<Vec<f64>>,
    pub enable_head: bool,
    pub disable_all: bool,
    pub reset_gains: bool,
    pub switch_to_reflex_actuation: bool,
    pub apply_push: bool,
    pub push_force: [f64; 3],
}

/// Per-companion stateful brain running `SkillPolicy` + `FallReflexRuntime` synchronously.
pub struct CompanionBrain {
    pub catalog: Arc<SharedPolicyCatalog>,
    pub origin_xy: (f64, f64),
    pub spread_radius: f64,
    pub robot_radius: f64,
    pub robot_mass_kg: f64,
    pub period_s: f64,
    pub rng: Rng64,
    pub yaw: f64,
    pub phase: CompanionPhase,

    // Active continuous policy state (per-companion `Box<dyn PolicyState>` over shared `Arc<SkillPolicy>`)
    pub active_skill_id: Option<String>,
    policy_state: Option<Box<dyn PolicyState>>,
    policy_sequence: u64,
    policy_obs_buf: Vec<f64>,
    policy_out_pos: Vec<f64>,
    policy_out_raw: Vec<f64>,
    policy_prev_raw: Vec<f64>,
    has_prev_raw: bool,
    pub policy_input: SkillInput,

    // Safety-reflex state machine backed directly by `onboard-robot-control-policy::FallReflexRuntime`
    fall_reflex: Option<FallReflexRuntime>,
    imu_stillness: BodyStillnessTracker,
    sim_slot: u64,
    output_generation: u64,
    last_sent_slot: u64,
    last_sent_gen: u64,
    last_sent_mask: u32,

    // Declarative `simulation_test` disturbance & episode tracking
    pub active_test_spec: Option<SimTestSpec>,
    pub active_scenario: Option<SimTestScenario>,
    pub tick_in_phase: u64,
    pub walk_warmup_ticks: u64,
    pub push_start_tick: u64,
    pub push_end_tick: u64,
    pub push_attempts: u32,
    pub push_strength_scale: f64,
    pub push_force: [f64; 3],
    pub observe_ticks: u64,
    pub episodes_completed: u64,
    pub last_reflex_outcome: Option<&'static str>,
    pub episode_stage: Option<EpisodeStage>,
    pub pending_episode_outcome: Option<EpisodeOutcome>,
    pub episode_baseline_z: Option<f64>,
}

/// Startup parameters for one [`CompanionBrain`].
pub struct CompanionConfig {
    pub catalog: Arc<SharedPolicyCatalog>,
    pub origin_xy: (f64, f64),
    pub spread_radius: f64,
    pub robot_radius: f64,
    pub robot_mass_kg: f64,
    pub period_s: f64,
    pub body_joint_count: usize,
    pub head_present_mask: u8,
    pub base_kp: i32,
    pub base_kd: i32,
    pub rng: Rng64,
}

impl CompanionBrain {
    pub fn new(mut cfg: CompanionConfig) -> Result<Self> {
        let yaw = cfg.rng.range(0.0, TAU);
        let fall_reflex = if let Some(ref rx) = cfg.catalog.reflex {
            let kp_reg = quantize_direct_gain_register(rx.actuation.kp_gain) as f32;
            let kd_reg = quantize_direct_gain_register(rx.actuation.kd_gain) as f32;
            let mut preloaded = rx.preloaded_template.clone();
            preloaded.present_gimbal_mask = cfg.head_present_mask;
            preloaded.kp_scale = kp_reg / (cfg.base_kp.max(1) as f32);
            preloaded.kd_scale = kd_reg / (cfg.base_kd.max(1) as f32);
            Some(FallReflexRuntime::new(preloaded).context("init companion FallReflexRuntime")?)
        } else {
            None
        };

        Ok(Self {
            catalog: cfg.catalog,
            origin_xy: cfg.origin_xy,
            spread_radius: cfg.spread_radius,
            robot_radius: cfg.robot_radius,
            robot_mass_kg: cfg.robot_mass_kg,
            period_s: cfg.period_s,
            rng: cfg.rng,
            yaw,
            phase: CompanionPhase::Idle,
            active_skill_id: None,
            policy_state: None,
            policy_sequence: 0,
            policy_obs_buf: Vec::new(),
            policy_out_pos: vec![0.0; cfg.body_joint_count],
            policy_out_raw: vec![0.0; cfg.body_joint_count],
            policy_prev_raw: vec![0.0; cfg.body_joint_count],
            has_prev_raw: false,
            policy_input: SkillInput::default(),
            fall_reflex,
            imu_stillness: BodyStillnessTracker::default(),
            sim_slot: 0,
            output_generation: 1,
            last_sent_slot: 0,
            last_sent_gen: 0,
            last_sent_mask: 0,
            active_test_spec: None,
            active_scenario: None,
            tick_in_phase: 0,
            walk_warmup_ticks: 0,
            push_start_tick: 0,
            push_end_tick: 0,
            push_attempts: 0,
            push_strength_scale: 1.0,
            push_force: [0.0; 3],
            observe_ticks: 0,
            episodes_completed: 0,
            last_reflex_outcome: None,
            episode_stage: None,
            pending_episode_outcome: None,
            episode_baseline_z: None,
        })
    }

    /// Clears continuous body-stillness tracking (called on pose reset / episode restart).
    pub fn reset_stillness(&mut self) {
        self.imu_stillness.reset();
    }

    pub fn bind_continuous_policy(&mut self, skill_id: &str, input: SkillInput) -> Result<()> {
        self.imu_stillness.reset();
        let skill = self
            .catalog
            .continuous_skills
            .get(skill_id)
            .with_context(|| format!("unknown continuous skill {skill_id:?}"))?;
        let obs_words = skill.policy.snapshot_words();
        let act_words = skill.policy.action_width();
        self.active_skill_id = Some(skill_id.to_owned());
        self.policy_state = Some(skill.policy.new_state());
        self.policy_sequence = 0;
        self.policy_obs_buf.resize(obs_words, 0.0);
        self.policy_out_pos.resize(act_words, 0.0);
        self.policy_out_raw.resize(act_words, 0.0);
        self.policy_prev_raw.resize(act_words, 0.0);
        self.policy_prev_raw.fill(0.0);
        self.has_prev_raw = false;
        self.policy_input = input;
        Ok(())
    }

    pub fn clear_policy(&mut self) {
        self.imu_stillness.reset();
        self.active_skill_id = None;
        self.policy_state = None;
        self.policy_sequence = 0;
        self.has_prev_raw = false;
        self.active_test_spec = None;
        self.active_scenario = None;
        self.last_reflex_outcome = None;
        self.episode_stage = None;
        self.pending_episode_outcome = None;
        self.episode_baseline_z = None;
    }

    /// Selects a scenario and initializes a new reflex test episode.
    /// Returns `Some(locomotion_skill_id)` if the episode starts with a continuous capability skill.
    pub fn prepare_reflex_episode_plan(&mut self, spec: Option<&SimTestSpec>) -> Option<String> {
        self.yaw = self.rng.range(0.0, TAU);
        self.active_test_spec = spec.cloned();
        self.active_scenario = None;
        let mut matched_skill_id = None;

        if let Some(s) = spec {
            let picked = {
                let caps = &self.catalog.capabilities;
                pick_scenario(s, caps, &mut self.rng).ok().map(|(sc, cap)| {
                    let skill_and_input = cap.map(|c| {
                        let sampled = sample_channel_ticks(c, sc, &mut self.rng);
                        (c.skill_id.clone(), sampled)
                    });
                    (sc.clone(), skill_and_input)
                })
            };
            if let Some((sc, skill_and_input)) = picked {
                self.active_scenario = Some(sc);
                if let Some((sid, sampled_input)) = skill_and_input {
                    if self.bind_continuous_policy(&sid, sampled_input).is_ok() {
                        matched_skill_id = Some(sid);
                    }
                } else {
                    self.active_skill_id = None;
                    self.policy_state = None;
                }
            }
        } else {
            self.active_skill_id = None;
            self.policy_state = None;
        }

        if let Some(ref mut fr) = self.fall_reflex {
            fr.abort_rt();
        }
        self.imu_stillness.reset();
        self.output_generation = self.output_generation.saturating_add(1).max(1);
        self.last_sent_mask = 0;
        self.phase = CompanionPhase::Upright;
        self.tick_in_phase = 0;
        self.push_attempts = 0;
        self.push_strength_scale = 1.0;
        self.last_reflex_outcome = None;
        self.episode_stage = Some(EpisodeStage::Started);
        self.pending_episode_outcome = None;
        self.episode_baseline_z = None;

        let p_s = self
            .catalog
            .reflex
            .as_ref()
            .map_or(self.period_s, |r| r.period_s);
        let arm_ticks = self
            .catalog
            .reflex
            .as_ref()
            .map_or(10, |r| u64::from(r.spec.arming.stable_ticks));

        if let Some(sc) = self.active_scenario.clone() {
            let warmup_t = sec_to_ticks(sc.warmup_s, p_s, 0);
            self.walk_warmup_ticks = if matched_skill_id.is_some() {
                warmup_t.max(arm_ticks + 2)
            } else {
                0
            };
            let lo_t = sec_to_ticks(sc.delay_s.0, p_s, 1) as usize;
            let hi_t = (sec_to_ticks(sc.delay_s.1, p_s, 1) as usize).max(lo_t + 1);
            self.push_start_tick = self.walk_warmup_ticks + self.rng.range_usize(lo_t, hi_t) as u64;
            self.push_attempts = 1;
            self.schedule_push(&sc, self.push_strength_scale);
        } else {
            self.walk_warmup_ticks = 0;
            self.push_start_tick = u64::MAX / 2;
            self.push_end_tick = u64::MAX / 2;
            self.push_force = [0.0; 3];
        }
        matched_skill_id
    }

    fn schedule_push(&mut self, sc: &SimTestScenario, strength_scale: f64) {
        let p_s = self
            .catalog
            .reflex
            .as_ref()
            .map_or(self.period_s, |r| r.period_s);
        let dur_lo = sec_to_ticks(sc.duration_s.0, p_s, 1) as usize;
        let dur_hi = (sec_to_ticks(sc.duration_s.1, p_s, 1) as usize).max(dur_lo);
        let push_ticks = self.rng.range_usize(dur_lo, dur_hi) as u64;
        self.push_end_tick = self.push_start_tick.saturating_add(push_ticks);
        let push_angle = self.rng.range(0.0, TAU);
        let ratio = self
            .rng
            .range(sc.impulse_weight_ratio.0, sc.impulse_weight_ratio.1);
        let force_mag = (self.robot_mass_kg * ratio * strength_scale).min(sc.max_force_n);
        self.push_force = [
            force_mag * push_angle.cos(),
            force_mag * push_angle.sin(),
            0.0,
        ];
    }

    fn build_device_state(
        &mut self,
        obs: &CompanionObs<'_>,
        slot: u64,
        now_ns: u64,
    ) -> DeviceState {
        let n_body = obs.body_q.len().min(MAX_BODY_JOINTS);
        let mut pos = [0.0f32; MAX_BODY_JOINTS];
        let mut vel = [0.0f32; MAX_BODY_JOINTS];
        let mut body_valid_mask = 0u32;
        for i in 0..n_body {
            pos[i] = obs.body_q[i] as f32;
            vel[i] = obs.body_qd[i] as f32;
            if pos[i].is_finite() && vel[i].is_finite() {
                body_valid_mask |= 1u32 << i;
            }
        }
        let mut g_pos = [0.0f32; MAX_GIMBAL_AXES];
        let mut g_cmd = [0.0f32; MAX_GIMBAL_AXES];
        let mut g_valid = 0u8;
        for (p_idx, &hal_slot) in obs.head_hal_slots.iter().enumerate() {
            if hal_slot < MAX_GIMBAL_AXES && p_idx < obs.head_q.len() {
                let p = obs.head_q[p_idx] as f32;
                let t = obs.head_target.get(p_idx).copied().unwrap_or(0.0) as f32;
                g_pos[hal_slot] = p;
                g_cmd[hal_slot] = t;
                if p.is_finite() {
                    g_valid |= 1u8 << hal_slot;
                }
            }
        }
        let [qw, qx, qy, qz] = obs.root_quat_wxyz;
        let imu_valid = obs.ang_vel.iter().all(|v| v.is_finite())
            && obs.proj_grav.iter().all(|v| v.is_finite())
            && obs.root_quat_wxyz.iter().all(|v| v.is_finite());
        let max_gap_ns = BODY_STILL_MAX_GAP_NS.max(obs.period_ns.saturating_mul(4));
        let imu = if imu_valid {
            let sample_ns = now_ns.max(1);
            let still_since = self
                .imu_stillness
                .update(sample_ns, obs.ang_vel, max_gap_ns);
            HalBodyObservation {
                sample_start_ns: sample_ns,
                sample_end_ns: sample_ns,
                still_since_ns: if still_since <= sample_ns {
                    still_since
                } else {
                    0
                },
                valid: true,
                angular_velocity_rad_per_s: [
                    obs.ang_vel[0] as f32,
                    obs.ang_vel[1] as f32,
                    obs.ang_vel[2] as f32,
                ],
                projected_gravity: [
                    obs.proj_grav[0] as f32,
                    obs.proj_grav[1] as f32,
                    obs.proj_grav[2] as f32,
                ],
                orientation_xyzw: [qx as f32, qy as f32, qz as f32, qw as f32],
            }
        } else {
            self.imu_stillness.reset();
            HalBodyObservation::default()
        };
        DeviceState {
            epoch: DeviceEpoch {
                hal_boot_id: 1,
                connection_epoch: 1,
            },
            slot,
            body: HalJointFeedback {
                sample_ns: now_ns,
                valid_mask: body_valid_mask,
                position_invalid_mask: 0,
                torque_on_mask: if obs.body_energized {
                    body_valid_mask
                } else {
                    0
                },
                fault_mask: 0,
                position_rad: pos,
                velocity_rad_per_s: vel,
                bus_voltage_mv: [8200; MAX_BODY_JOINTS],
                temperature_c: [25; MAX_BODY_JOINTS],
                phase_current_ma: [0; MAX_BODY_JOINTS],
                raw_position_word: [0; MAX_BODY_JOINTS],
            },
            imu,
            gimbal: GimbalFeedback {
                sample_ns: now_ns,
                valid_mask: g_valid,
                fault_code: 0,
                position_rad: g_pos,
                commanded_rad: g_cmd,
                uncertainty_rad: [0.0; MAX_GIMBAL_AXES],
                run_state: if obs.head_adopted {
                    GimbalRunState::Running
                } else {
                    GimbalRunState::Stopped
                },
                stop_confirmed: !obs.head_adopted,
                calibrated_mask: obs.head_present_mask,
                cmd_slot: slot,
                cmd_outcome: GimbalCmdOutcome::Accepted,
            },
            safety: DeviceGuardSnapshot {
                valid_until_ns: now_ns.saturating_add(1_000_000_000),
                estop_epoch: 0,
                last_estop_trip_id: 0,
                clear_ack_seq: 1,
                clear_reject_code: 0,
                estop_latched: false,
                output_inhibited: !obs.body_energized,
                boot_inhibited: false,
                fault_mask: 0,
                unconfirmed_mask: 0,
            },
            output: OutputEvidence {
                slot: self.last_sent_slot,
                output_generation: self.last_sent_gen,
                sent_mask: self.last_sent_mask,
                verified_mask: self.last_sent_mask,
                unknown_mask: 0,
                dispatched_at_ns: now_ns,
            },
        }
    }

    fn eval_continuous_step(
        &mut self,
        obs: &CompanionObs<'_>,
        device: &DeviceState,
        warmup_zero: bool,
    ) -> Option<Vec<f64>> {
        let sid = self.active_skill_id.as_deref()?;
        let skill = self.catalog.continuous_skills.get(sid)?;
        let state = self.policy_state.as_mut()?;

        let eff_input = if warmup_zero {
            skill.origin_input.clone()
        } else {
            apply_arena_return_steering_ticks(
                &self.policy_input,
                &skill.capability.channels,
                obs.pos_xy,
                obs.root_quat_wxyz,
                self.spread_radius,
                ARENA_RETURN_MARGIN_M,
            )
        };
        let feedback = DeviceJointFeedbackView::new(obs.body_joint_names, device, obs.body_q.len());
        let body_obs = body_observation_from_device(device);
        let prev_act = self.has_prev_raw.then_some(self.policy_prev_raw.as_slice());
        let policy_obs = PolicyObservation {
            sequence: self.policy_sequence,
            reference: PolicyReference::SkillInput(&eff_input),
            feedback: &feedback,
            body: Some(body_obs),
            previous_action: prev_act,
            previous_targets_rad: obs.body_target,
            cutoff_ns: 0,
            deadline_ns: 0,
        };
        if state.advance(policy_obs, &mut self.policy_obs_buf).is_err() {
            return None;
        }
        if skill
            .policy
            .evaluate_direct(
                &self.policy_obs_buf,
                0,
                &mut self.policy_out_pos,
                &mut self.policy_out_raw,
            )
            .is_err()
        {
            return None;
        }
        self.policy_sequence = self.policy_sequence.saturating_add(1);
        self.policy_prev_raw.copy_from_slice(&self.policy_out_raw);
        self.has_prev_raw = true;
        Some(self.policy_out_pos.clone())
    }

    /// Runs one pre-tick step for continuous mode (`SkillPolicy`).
    pub fn step_continuous_pre(
        &mut self,
        obs: &CompanionObs<'_>,
        live_input: &SkillInput,
    ) -> CompanionStepAction {
        self.sim_slot = self.sim_slot.saturating_add(1);
        let now_ns = self.sim_slot.saturating_mul(obs.period_ns.max(1));
        self.policy_input = live_input.clone();
        let device = self.build_device_state(obs, self.sim_slot, now_ns);
        let mut action = CompanionStepAction::default();
        if let Some(targets) = self.eval_continuous_step(obs, &device, false) {
            action.body_target = Some(targets);
        }
        action
    }

    /// Checks arena bounds & fall floor after continuous tick; requests restart if needed.
    pub fn step_continuous_post(&mut self, pos_xy: (f64, f64), root_z: f64) -> Option<String> {
        self.tick_in_phase = self.tick_in_phase.saturating_add(1);
        let sid = self.active_skill_id.as_deref()?;
        let entry_z = self
            .catalog
            .continuous_skills
            .get(sid)
            .map_or(0.30, |s| s.entry_xyz[2]);
        let min_z = (entry_z * 0.25).clamp(0.01, 0.06);
        let reset_radius = self.spread_radius + (4.0 * self.robot_radius).max(2.2);
        if pos_xy.0.hypot(pos_xy.1) > reset_radius || root_z < min_z {
            return Some(sid.to_owned());
        }
        None
    }

    /// Runs one pre-tick step for safety-reflex mode (`FallReflexRuntime` + optional walking skill).
    pub fn step_reflex_pre(&mut self, obs: &CompanionObs<'_>) -> CompanionStepAction {
        self.sim_slot = self.sim_slot.saturating_add(1);
        let slot = self.sim_slot;
        let now_ns = slot.saturating_mul(obs.period_ns.max(1));
        let device = self.build_device_state(obs, slot, now_ns);
        let mut action = CompanionStepAction::default();

        match self.phase {
            CompanionPhase::Upright => {
                if self.episode_baseline_z.is_none() && obs.root_z.is_finite() && obs.root_z > 0.0 {
                    self.episode_baseline_z = Some(obs.root_z);
                }
                let triggered = self
                    .fall_reflex
                    .as_mut()
                    .and_then(|fr| fr.try_trigger_episode_rt(&device, now_ns, obs.body_energized));
                if let Some(episode) = triggered {
                    self.episode_stage = Some(EpisodeStage::Triggered);
                    action.switch_to_reflex_actuation = true;
                    self.phase =
                        self.run_protecting_step(episode, obs, &device, slot, now_ns, &mut action);
                } else {
                    let warmup_zero = self.tick_in_phase < self.walk_warmup_ticks;
                    if let Some(targets) = self.eval_continuous_step(obs, &device, warmup_zero) {
                        self.record_sent_body(slot, &targets);
                        action.body_target = Some(targets);
                    } else if obs.body_energized {
                        self.record_sent_body(slot, obs.body_target);
                    }
                    if self.tick_in_phase >= self.push_start_tick
                        && self.tick_in_phase < self.push_end_tick
                    {
                        if matches!(self.episode_stage, None | Some(EpisodeStage::Started)) {
                            self.episode_stage = Some(EpisodeStage::Pushed);
                        }
                        action.apply_push = true;
                        action.push_force = self.push_force;
                    }
                }
            }
            CompanionPhase::Protecting(episode) => {
                if let Some(ref mut fr) = self.fall_reflex {
                    fr.observe_active_episode_rt(&device, now_ns, &episode);
                }
                self.phase =
                    self.run_protecting_step(episode, obs, &device, slot, now_ns, &mut action);
            }
            _ => {}
        }
        action
    }

    fn record_sent_body(&mut self, slot: u64, targets: &[f64]) {
        let mut arr = [0.0f32; MAX_BODY_JOINTS];
        let mut mask = 0u32;
        for (i, &v) in targets.iter().take(MAX_BODY_JOINTS).enumerate() {
            arr[i] = v as f32;
            mask |= 1u32 << i;
        }
        if let Some(ref mut fr) = self.fall_reflex {
            fr.record_sent_body_rt(slot, self.output_generation, mask, &arr);
        }
        self.last_sent_slot = slot;
        self.last_sent_gen = self.output_generation;
        self.last_sent_mask = mask;
    }

    fn run_protecting_step(
        &mut self,
        mut episode: ProtectingEpisode,
        obs: &CompanionObs<'_>,
        device: &DeviceState,
        slot: u64,
        now_ns: u64,
        action: &mut CompanionStepAction,
    ) -> CompanionPhase {
        let (outcome, p_s) = {
            let Some(ref rx) = self.catalog.reflex else {
                return CompanionPhase::Protecting(episode);
            };
            let Some(ref mut fr) = self.fall_reflex else {
                return CompanionPhase::Protecting(episode);
            };
            let Ok(outcome) = fr.step_episode_with(
                &mut episode,
                device,
                now_ns,
                |snapshot, out_positions, out_raw| {
                    rx.evaluator
                        .evaluate_direct(snapshot, out_positions, out_raw)
                },
            ) else {
                return CompanionPhase::Protecting(episode);
            };
            (outcome, rx.period_s)
        };
        let n_body = obs.body_q.len();
        let mut next_body = obs.body_target.to_vec();
        for (i, dst) in next_body
            .iter_mut()
            .enumerate()
            .take(n_body.min(MAX_BODY_JOINTS))
        {
            if ((outcome.body_mask >> i) & 1) != 0 {
                *dst = f64::from(outcome.body_targets_rad[i]);
            }
        }
        if let Some(gimbal_ov) = outcome.gimbal_override {
            let mut next_head = obs.head_target.to_vec();
            for (p_idx, &hal_slot) in obs.head_hal_slots.iter().enumerate() {
                if hal_slot < MAX_GIMBAL_AXES && p_idx < next_head.len() {
                    next_head[p_idx] = f64::from(gimbal_ov.target_rad[hal_slot]);
                }
            }
            action.head_target = Some(next_head);
            action.enable_head = true;
        }
        action.body_target = Some(next_body.clone());
        self.record_sent_body(slot, &next_body);
        let obs_settled = self
            .active_test_spec
            .as_ref()
            .map_or(60, |s| sec_to_ticks(s.observe_settled_s, p_s, 1));
        let obs_timeout = self
            .active_test_spec
            .as_ref()
            .map_or(75, |s| sec_to_ticks(s.observe_timeout_s, p_s, 1));
        match outcome.decision {
            ReflexStepDecision::Active => CompanionPhase::Protecting(episode),
            ReflexStepDecision::UprightRecovered => {
                action.reset_gains = true;
                self.last_reflex_outcome = Some("recovered");
                self.pending_episode_outcome = Some(EpisodeOutcome::Recovered);
                self.tick_in_phase = 0;
                self.observe_ticks = obs_settled;
                CompanionPhase::Observe
            }
            ReflexStepDecision::CompletedRelease => {
                action.disable_all = true;
                self.last_reflex_outcome = Some("braced");
                self.pending_episode_outcome = Some(EpisodeOutcome::Braced);
                self.tick_in_phase = 0;
                self.observe_ticks = obs_timeout;
                CompanionPhase::Observe
            }
        }
    }

    /// Advances push retries and observe-window auto-reset after physics substeps.
    ///
    /// Returns `Some(outcome)` on the tick an episode finishes so the caller can finalize scoring
    /// BEFORE respawning the companion for the next episode.
    pub fn step_reflex_post(&mut self) -> Option<EpisodeOutcome> {
        let p_s = self
            .catalog
            .reflex
            .as_ref()
            .map_or(self.period_s, |r| r.period_s);
        match self.phase {
            CompanionPhase::Upright => {
                self.tick_in_phase = self.tick_in_phase.saturating_add(1);
                if let Some(sc) = self.active_scenario.clone()
                    && is_push_retry_due(
                        self.tick_in_phase,
                        self.push_start_tick,
                        self.push_end_tick,
                        sec_to_ticks(sc.retry_after_s, p_s, 1),
                    )
                {
                    if self.push_attempts < sc.max_push_attempts {
                        self.push_attempts += 1;
                        self.push_strength_scale *= sc.retry_scale;
                        let lo_r = sec_to_ticks(sc.retry_delay_s.0, p_s, 1) as usize;
                        let hi_r =
                            (sec_to_ticks(sc.retry_delay_s.1, p_s, 1) as usize).max(lo_r + 1);
                        self.push_start_tick =
                            self.tick_in_phase + self.rng.range_usize(lo_r, hi_r) as u64;
                        self.schedule_push(&sc, self.push_strength_scale);
                    } else {
                        let obs_timeout = self
                            .active_test_spec
                            .as_ref()
                            .map_or(75, |s| sec_to_ticks(s.observe_timeout_s, p_s, 1));
                        self.last_reflex_outcome = Some("not_triggered");
                        self.pending_episode_outcome = Some(EpisodeOutcome::NotTriggered);
                        self.phase = CompanionPhase::Observe;
                        self.tick_in_phase = 0;
                        self.observe_ticks = obs_timeout;
                    }
                }
                None
            }
            CompanionPhase::Observe => {
                self.tick_in_phase = self.tick_in_phase.saturating_add(1);
                if self
                    .active_test_spec
                    .as_ref()
                    .is_some_and(|s| s.auto_reset && self.tick_in_phase >= self.observe_ticks)
                {
                    self.episodes_completed = self.episodes_completed.saturating_add(1);
                    return Some(
                        self.pending_episode_outcome
                            .unwrap_or(EpisodeOutcome::NotTriggered),
                    );
                }
                None
            }
            _ => None,
        }
    }
}
