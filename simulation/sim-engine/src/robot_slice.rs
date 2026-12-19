// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Unified `RobotSlice` owning one robot's indices, actuator, gimbal, disturbance, and driver.
//!
//! Slot 0 uses `SlotDriver::ExternalHal`; Companions `1..N-1` use `SlotDriver::Companion`.
//! Every robot executes the exact same substep law.

use std::collections::BTreeMap;

use anyhow::{Context, Result};
use onboard_hardware_sdk::hal_rt::MAX_BODY_JOINTS;
use onboard_robot_control_sdk::SkillInput;
use onboard_sim_mujoco::{JointType, MjData, MjModel, ObjType};
use onboard_sim_scenario::Rng64;
use serde_json::Value;

use crate::{
    actuator::{ActuatorParameters, SampledPdDrive},
    companion::{CompanionBrain, CompanionObs, CompanionStepAction, SkillActuationProfile},
    compiler_spec::{ContactModeParams, apply_mode_contacts, find_model_backlash_joints},
    contracts::{
        PhysicsGrid, RobotTopology, STAND_JOINT_EQ_PREFIX, STAND_WELD_NAME,
        quantize_direct_gain_register, quat_mul_wxyz, quat_rotate_inverse, yaw_quat_wxyz,
    },
    disturbance::{
        ActivePush, BodyLocalAabb, apply_point_force_xfrc, compute_body_local_aabb,
        format_active_push, sample_windward_surface_point_local,
    },
    gimbal::{HeadAxisParams, HeadDrive},
    policy_catalog::SharedPolicyCatalog,
    skill_eval::{
        CompanionEpisodeView, EpisodeOutcome, SlotEvalView, resolve_joint_subtree_body_ids,
    },
};

/// Ownership discriminant for each robot in the unified world (`Slot 0` vs `Companions 1..N-1`).
pub enum SlotDriver {
    ExternalHal,
    Companion(Box<CompanionBrain>),
}

/// Parameters for binding one [`RobotSlice`] onto an `MjModel`.
pub struct SliceBindSpec<'a> {
    pub slot_idx: usize,
    pub prefix: &'a str,
    pub topo: &'a RobotTopology,
    pub head_params: Option<&'a [HeadAxisParams]>,
    pub actuator_params: ActuatorParameters,
    pub base_delay_steps: usize,
}

/// Target pose & spawn location applied by [`RobotSlice::spawn_pose_in_place`].
#[derive(Clone, Copy)]
pub struct SpawnPose<'a> {
    pub q_body: &'a [f64],
    pub xyz: [f64; 3],
    pub base_quat: [f64; 4],
    pub yaw: f64,
    pub hold_eq: bool,
    pub spawn_xy: (f64, f64),
    pub forward: bool,
}

/// Reusable scratch buffers for companion sensor observations (zero per-tick allocations).
#[derive(Default)]
pub struct CompanionObsScratch {
    pub q: Vec<f64>,
    pub qd: Vec<f64>,
    pub hq: Vec<f64>,
}

/// Shared contact/physics settings for [`RobotSlice::apply_actuation_profile`].
#[derive(Clone, Copy)]
pub struct SliceActuationCtx<'a> {
    pub mode_actuation: &'a BTreeMap<String, Value>,
    pub base_support_geoms: &'a [String],
    pub base_ccd_iterations: i32,
    pub base_multi_ccd: bool,
    pub substeps: usize,
}

/// Zero-allocation flat FIFO ring buffer for delayed body joint target vectors (`200 Hz` hot path).
#[derive(Clone, Debug)]
pub struct TargetRingBuffer {
    buf: Vec<f64>,
    width: usize,
    cap: usize,
    head: usize,
    len: usize,
}

impl TargetRingBuffer {
    pub fn new(cap: usize, width: usize) -> Self {
        let cap = cap.max(1);
        Self {
            buf: vec![0.0; cap * width],
            width,
            cap,
            head: 0,
            len: 0,
        }
    }

    pub fn reset(&mut self, delay_steps: usize, target: &[f64]) {
        self.cap = delay_steps + 1;
        self.width = target.len();
        self.buf.resize(self.cap * self.width, 0.0);
        for slot in 0..self.cap {
            let off = slot * self.width;
            self.buf[off..off + self.width].copy_from_slice(target);
        }
        self.head = 0;
        self.len = self.cap;
    }

    pub fn push_and_front<'a>(&'a mut self, target: &'a [f64]) -> &'a [f64] {
        let w = self.width;
        if w == 0 || self.cap == 0 || target.len() != w {
            return target;
        }
        if self.len >= self.cap {
            let off = self.head * w;
            self.buf[off..off + w].copy_from_slice(target);
            self.head = (self.head + 1) % self.cap;
        } else {
            let tail = (self.head + self.len) % self.cap;
            let off = tail * w;
            self.buf[off..off + w].copy_from_slice(target);
            self.len += 1;
        }
        let off = self.head * w;
        &self.buf[off..off + w]
    }
}

/// Unified physical slice for one robot inside the active `MjModel` + `MjData`.
pub struct RobotSlice {
    pub slot_idx: usize,
    pub prefix: String,
    pub root_body_id: usize,
    pub body_ids: Vec<usize>,
    pub gimbal_body_ids: Vec<usize>,
    pub root_qpos_adr: usize,
    pub root_dof_adr: usize,
    pub body_pos_ids: Vec<usize>,
    pub body_vel_ids: Vec<usize>,
    pub body_ctrl_ids: Vec<usize>,
    pub head_pos_ids: Vec<usize>,
    pub head_vel_ids: Vec<usize>,
    pub head_ctrl_ids: Vec<usize>,
    pub backlash_pos_ids: Vec<usize>,
    pub backlash_vel_ids: Vec<usize>,
    pub all_dof_ids: Vec<usize>,
    pub stand_eq_id: Option<usize>,
    pub stand_joint_eq_ids: Vec<Option<usize>>,

    pub actuator: SampledPdDrive,
    pub head_drive: Option<HeadDrive>,
    pub body_off: Vec<bool>,
    pub head_off: Vec<bool>,
    pub head_adopted: bool,
    pub body_target: Vec<f64>,
    pub head_target: Vec<f64>,
    pub head_home_rad: Vec<f64>,
    pub delay_steps: usize,
    pub target_queue: TargetRingBuffer,
    head_tau_scratch: Vec<f64>,
    head_q_scratch: Vec<f64>,
    head_dq_scratch: Vec<f64>,

    pub torso_local_aabb: BodyLocalAabb,
    pub disturb_force: [f64; 3],
    pub disturb_point_local: [f64; 3],
    pub disturb_active_this_tick: bool,
    pub last_tick_disturb_force: Option<[f64; 3]>,

    pub driver: SlotDriver,
}

struct SliceObsView<'a> {
    actuator: &'a SampledPdDrive,
    root_qpos_adr: usize,
    root_dof_adr: usize,
    head_pos_ids: &'a [usize],
    body_target: &'a [f64],
    head_target: &'a [f64],
    body_off: &'a [bool],
    head_adopted: bool,
}

/// Shared companion observation builder used by both reflex and continuous pre-tick paths.
fn build_companion_obs<'a>(
    view: SliceObsView<'a>,
    data: &MjData,
    topo: &'a RobotTopology,
    grid: PhysicsGrid,
    scratch: &'a mut CompanionObsScratch,
) -> CompanionObs<'a> {
    view.actuator
        .read_encoder_feedback_into(data, &mut scratch.q, &mut scratch.qd);
    let qpos = data.qpos();
    let qvel = data.qvel();
    scratch.hq.clear();
    for &adr in view.head_pos_ids {
        scratch.hq.push(qpos[adr]);
    }
    let rq = [
        qpos[view.root_qpos_adr + 3],
        qpos[view.root_qpos_adr + 4],
        qpos[view.root_qpos_adr + 5],
        qpos[view.root_qpos_adr + 6],
    ];
    CompanionObs {
        body_joint_names: &topo.body_joint_names,
        body_q: scratch.q.as_slice(),
        body_qd: scratch.qd.as_slice(),
        head_q: scratch.hq.as_slice(),
        head_hal_slots: &topo.head_hal_slots,
        head_present_mask: topo.gimbal_present_mask,
        ang_vel: [
            qvel[view.root_dof_adr + 3],
            qvel[view.root_dof_adr + 4],
            qvel[view.root_dof_adr + 5],
        ],
        proj_grav: quat_rotate_inverse(rq, [0.0, 0.0, -1.0]),
        root_quat_wxyz: rq,
        pos_xy: (qpos[view.root_qpos_adr], qpos[view.root_qpos_adr + 1]),
        root_z: qpos[view.root_qpos_adr + 2],
        body_target: view.body_target,
        head_target: view.head_target,
        body_energized: !view.body_off.iter().all(|&off| off),
        head_adopted: view.head_adopted,
        period_ns: grid.period_ns,
    }
}

impl RobotSlice {
    /// Binds a robot slice (`prefix == ""` for Slot 0, `"r{idx}_"` for companions) onto `model`.
    pub fn bind(spec: SliceBindSpec<'_>, model: &mut MjModel, driver: SlotDriver) -> Result<Self> {
        let prefix = spec.prefix;
        let topo = spec.topo;
        let root_name = format!("{prefix}{}", topo.base_body_name);
        let root_body_id = model
            .name2id(ObjType::Body, &root_name)
            .with_context(|| format!("Model missing robot root body {root_name:?}"))?;
        let body_ids: Vec<usize> = (1..model.nbody())
            .filter(|&b| model.body_rootid()[b] as usize == root_body_id)
            .collect();
        let base_jnt = model.body_jntadr()[root_body_id];
        anyhow::ensure!(
            base_jnt >= 0 && model.jnt_type()[base_jnt as usize] == JointType::Free as i32,
            "Robot root body {root_name:?} missing freejoint"
        );
        let root_qpos_adr = model.jnt_qposadr()[base_jnt as usize] as usize;
        let root_dof_adr = model.jnt_dofadr()[base_jnt as usize] as usize;

        let prefixed_body: Vec<String> = topo
            .body_joint_names
            .iter()
            .map(|n| format!("{prefix}{n}"))
            .collect();
        let prefixed_head: Vec<String> = topo
            .head_joint_names
            .iter()
            .map(|n| format!("{prefix}{n}"))
            .collect();
        let gimbal_body_ids: Vec<usize> = resolve_joint_subtree_body_ids(model, &prefixed_head)
            .into_iter()
            .collect();

        let body_pos_ids: Vec<usize> = prefixed_body
            .iter()
            .map(|n| {
                let jid = model
                    .name2id(ObjType::Joint, n)
                    .with_context(|| format!("Missing body joint {n:?}"))?;
                Ok(model.jnt_qposadr()[jid] as usize)
            })
            .collect::<Result<Vec<_>>>()?;
        let body_vel_ids: Vec<usize> = prefixed_body
            .iter()
            .map(|n| {
                let jid = model.name2id(ObjType::Joint, n).unwrap();
                model.jnt_dofadr()[jid] as usize
            })
            .collect();
        let body_ctrl_ids: Vec<usize> = prefixed_body
            .iter()
            .map(|n| {
                model
                    .name2id(ObjType::Actuator, n)
                    .with_context(|| format!("Missing body actuator {n:?}"))
            })
            .collect::<Result<Vec<_>>>()?;

        let head_pos_ids: Vec<usize> = prefixed_head
            .iter()
            .map(|n| {
                let jid = model
                    .name2id(ObjType::Joint, n)
                    .with_context(|| format!("Missing head joint {n:?}"))?;
                Ok(model.jnt_qposadr()[jid] as usize)
            })
            .collect::<Result<Vec<_>>>()?;
        let head_vel_ids: Vec<usize> = prefixed_head
            .iter()
            .map(|n| {
                let jid = model.name2id(ObjType::Joint, n).unwrap();
                model.jnt_dofadr()[jid] as usize
            })
            .collect();
        let head_ctrl_ids: Vec<usize> = prefixed_head
            .iter()
            .map(|n| {
                model
                    .name2id(ObjType::Actuator, n)
                    .with_context(|| format!("Missing head actuator {n:?}"))
            })
            .collect::<Result<Vec<_>>>()?;

        let backlash_map = find_model_backlash_joints(model, &topo.body_joint_names, prefix);
        let actuator = SampledPdDrive::bind(
            spec.actuator_params,
            prefixed_body,
            model,
            &backlash_map,
            true,
        )?;
        let backlash_pos_ids: Vec<usize> = actuator
            .backlash_qpos_ids()
            .iter()
            .copied()
            .flatten()
            .collect();
        let backlash_vel_ids: Vec<usize> = actuator
            .backlash_dof_ids()
            .iter()
            .copied()
            .flatten()
            .collect();

        let mut all_dof_ids = Vec::with_capacity(
            6 + body_vel_ids.len() + head_vel_ids.len() + backlash_vel_ids.len(),
        );
        for k in 0..6 {
            all_dof_ids.push(root_dof_adr + k);
        }
        all_dof_ids.extend_from_slice(&body_vel_ids);
        all_dof_ids.extend_from_slice(&head_vel_ids);
        all_dof_ids.extend_from_slice(&backlash_vel_ids);

        let stand_eq_id = model.name2id(ObjType::Equality, &format!("{prefix}{STAND_WELD_NAME}"));
        let stand_joint_eq_ids: Vec<Option<usize>> = topo
            .body_joint_names
            .iter()
            .map(|n| {
                model.name2id(
                    ObjType::Equality,
                    &format!("{prefix}{STAND_JOINT_EQ_PREFIX}{n}"),
                )
            })
            .collect();

        let head_drive = spec.head_params.and_then(|hp| {
            (!hp.is_empty()).then(|| HeadDrive::new(hp.to_vec(), model.option().timestep))
        });

        let torso_local_aabb = compute_body_local_aabb(model, root_body_id);
        let n_body = topo.body_joint_names.len();
        let n_head = topo.head_joint_names.len();
        Ok(Self {
            slot_idx: spec.slot_idx,
            prefix: prefix.to_owned(),
            root_body_id,
            body_ids,
            gimbal_body_ids,
            root_qpos_adr,
            root_dof_adr,
            body_pos_ids,
            body_vel_ids,
            body_ctrl_ids,
            head_pos_ids,
            head_vel_ids,
            head_ctrl_ids,
            backlash_pos_ids,
            backlash_vel_ids,
            all_dof_ids,
            stand_eq_id,
            stand_joint_eq_ids,
            actuator,
            head_drive,
            body_off: vec![true; n_body],
            head_off: vec![true; n_head],
            head_adopted: false,
            body_target: vec![0.0; n_body],
            head_target: topo.gimbal_home_rad.clone(),
            head_home_rad: topo.gimbal_home_rad.clone(),
            delay_steps: spec.base_delay_steps,
            target_queue: TargetRingBuffer::new(spec.base_delay_steps + 1, n_body),
            head_tau_scratch: vec![0.0; n_head],
            head_q_scratch: vec![0.0; n_head],
            head_dq_scratch: vec![0.0; n_head],
            torso_local_aabb,
            disturb_force: [0.0; 3],
            disturb_point_local: torso_local_aabb.center(),
            disturb_active_this_tick: false,
            last_tick_disturb_force: None,
            driver,
        })
    }

    pub fn is_body_all_off(&self) -> bool {
        self.body_off.iter().all(|&off| off)
    }

    pub fn is_head_all_off(&self) -> bool {
        self.head_off.iter().all(|&off| off)
    }

    pub fn own_eq_active(&self, data: &MjData) -> bool {
        self.stand_eq_id.is_some_and(|id| data.eq_active()[id] != 0)
    }

    pub fn set_own_eq(
        &self,
        model: &mut MjModel,
        data: &mut MjData,
        active: bool,
        q_body: Option<&[f64]>,
    ) {
        let flag = u8::from(active);
        if let Some(eq_id) = self.stand_eq_id {
            if active {
                let mut root7 = [0.0f64; 7];
                root7.copy_from_slice(&data.qpos()[self.root_qpos_adr..self.root_qpos_adr + 7]);
                model.eq_data_mut()[eq_id * 12 + 3..eq_id * 12 + 10].copy_from_slice(&root7);
            }
            data.eq_active_mut()[eq_id] = flag;
        }
        for (idx, &eq_opt) in self.stand_joint_eq_ids.iter().enumerate() {
            if let Some(eq_id) = eq_opt {
                if active
                    && let Some(qb) = q_body
                    && idx < qb.len()
                {
                    model.eq_data_mut()[eq_id * 12] = qb[idx];
                }
                data.eq_active_mut()[eq_id] = flag;
            }
        }
    }

    /// Resets the delay queue to `delay_steps + 1` copies of `target`.
    pub fn reset_target_queue(&mut self, delay_steps: usize, target: &[f64]) {
        self.delay_steps = delay_steps;
        self.target_queue.reset(delay_steps, target);
    }

    /// Resets the delay queue to `delay_steps + 1` copies of `self.body_target` without cloning.
    pub fn reset_target_queue_to_current(&mut self, delay_steps: usize) {
        self.delay_steps = delay_steps;
        self.target_queue.reset(delay_steps, &self.body_target);
    }

    /// Sets uniform quantized kp/kd registers directly (immune to `kd_base == 0`).
    pub fn set_uniform_gain_values(&mut self, kp_val: f64, kd_val: f64) -> Result<()> {
        let kp_q = quantize_direct_gain_register(kp_val);
        let kd_q = quantize_direct_gain_register(kd_val);
        let n = self.body_target.len();
        if n <= MAX_BODY_JOINTS {
            let kp_arr = [kp_q; MAX_BODY_JOINTS];
            let kd_arr = [kd_q; MAX_BODY_JOINTS];
            self.actuator.set_gains(&kp_arr[..n], &kd_arr[..n])
        } else {
            self.actuator.set_gains(&vec![kp_q; n], &vec![kd_q; n])
        }
    }

    /// Applies a skill's actuation + contact profile onto this robot slice.
    pub fn apply_actuation_profile(
        &mut self,
        model: &mut MjModel,
        ctx: SliceActuationCtx<'_>,
        mode_id: Option<&str>,
        profile: &SkillActuationProfile,
        use_gains: bool,
    ) -> Result<()> {
        apply_mode_contacts(
            model,
            &ContactModeParams {
                mode_actuation: ctx.mode_actuation,
                base_support_geoms: ctx.base_support_geoms,
                base_ccd_iterations: ctx.base_ccd_iterations,
                base_multi_ccd: ctx.base_multi_ccd,
                mode_id,
                ccd_override: Some(profile.ccd_iterations),
                multi_ccd_override: Some(profile.multi_ccd),
                geom_prefix: &self.prefix,
            },
        );
        self.actuator.set_supply_voltage(model, profile.voltage_v)?;
        if use_gains {
            self.set_uniform_gain_values(profile.kp_gain, profile.kd_gain)?;
        } else {
            self.actuator.reset_gains();
        }
        let clamped_delay = profile.delay_steps.min(ctx.substeps);
        self.reset_target_queue_to_current(clamped_delay);
        Ok(())
    }

    /// Spawns ONLY this robot slice into `data` without disturbing props or any other robot.
    pub fn spawn_pose_in_place(
        &mut self,
        model: &mut MjModel,
        data: &mut MjData,
        pose: SpawnPose<'_>,
    ) {
        let quat = quat_mul_wxyz(yaw_quat_wxyz(pose.yaw), pose.base_quat);
        {
            let qpos = data.qpos_mut();
            qpos[self.root_qpos_adr] = pose.spawn_xy.0;
            qpos[self.root_qpos_adr + 1] = pose.spawn_xy.1;
            qpos[self.root_qpos_adr + 2] = pose.xyz[2];
            qpos[self.root_qpos_adr + 3..self.root_qpos_adr + 7].copy_from_slice(&quat);
            for (&adr, &val) in self.body_pos_ids.iter().zip(pose.q_body) {
                qpos[adr] = val;
            }
            for (&adr, &val) in self.head_pos_ids.iter().zip(&self.head_home_rad) {
                qpos[adr] = val;
            }
            for &adr in &self.backlash_pos_ids {
                qpos[adr] = 0.0;
            }
        }
        {
            let qvel = data.qvel_mut();
            for &dof in &self.all_dof_ids {
                qvel[dof] = 0.0;
            }
        }
        {
            let warm = data.qacc_warmstart_mut();
            for &dof in &self.all_dof_ids {
                warm[dof] = 0.0;
            }
        }
        {
            let ctrl = data.ctrl_mut();
            for &cid in &self.body_ctrl_ids {
                ctrl[cid] = 0.0;
            }
            for &cid in &self.head_ctrl_ids {
                ctrl[cid] = 0.0;
            }
        }
        {
            let xfrc = data.xfrc_applied_mut();
            for &bid in &self.body_ids {
                let base = bid * 6;
                xfrc[base..base + 6].fill(0.0);
            }
        }
        self.set_own_eq(model, data, pose.hold_eq, Some(pose.q_body));
        if pose.forward {
            data.forward(model);
        }
        self.actuator.reset();
        self.body_target.copy_from_slice(pose.q_body);
        self.head_target.copy_from_slice(&self.head_home_rad);
        if let Some(ref mut hd) = self.head_drive {
            let qpos = data.qpos();
            let hq: Vec<f64> = self.head_pos_ids.iter().map(|&a| qpos[a]).collect();
            hd.reset_reference(&hq);
        }
        self.disturb_active_this_tick = false;
        self.last_tick_disturb_force = None;
        if let SlotDriver::Companion(ref mut brain) = self.driver {
            brain.reset_stillness();
        }
    }

    /// Samples a windward surface point on this robot's torso for an active push.
    pub fn sample_push_point(&mut self, data: &MjData, force: [f64; 3], rng: &mut Rng64) {
        let xmat: [f64; 9] = data.xmat()[self.root_body_id * 9..self.root_body_id * 9 + 9]
            .try_into()
            .expect("9 elements");
        self.disturb_point_local =
            sample_windward_surface_point_local(self.torso_local_aabb, force, xmat, rng, 0.85);
    }

    /// Unified 200 Hz substep control applied identically to Slot 0 AND Companions `1..N-1`.
    pub fn apply_substep_control(
        &mut self,
        model: &mut MjModel,
        data: &mut MjData,
        friction_by_dof: &[f64],
    ) -> Result<()> {
        let body_all_off = self.is_body_all_off();
        let delayed = self.target_queue.push_and_front(&self.body_target);

        if body_all_off {
            let ctrl = data.ctrl_mut();
            for &cid in &self.body_ctrl_ids {
                ctrl[cid] = 0.0;
            }
        } else {
            self.actuator
                .update(model, data, delayed, friction_by_dof, Some(&self.body_off))?;
        }

        let head_all_off = self.is_head_all_off();
        if let Some(ref mut hd) = self.head_drive
            && !self.head_ctrl_ids.is_empty()
        {
            if head_all_off {
                let ctrl = data.ctrl_mut();
                for &cid in &self.head_ctrl_ids {
                    ctrl[cid] = 0.0;
                }
            } else {
                {
                    let qpos = data.qpos();
                    let qvel = data.qvel();
                    for i in 0..self.head_pos_ids.len() {
                        self.head_q_scratch[i] = qpos[self.head_pos_ids[i]];
                        self.head_dq_scratch[i] = qvel[self.head_vel_ids[i]];
                    }
                }
                hd.update(
                    &self.head_target,
                    &self.head_off,
                    &self.head_q_scratch,
                    &self.head_dq_scratch,
                    &mut self.head_tau_scratch,
                );
                let ctrl = data.ctrl_mut();
                for i in 0..self.head_ctrl_ids.len() {
                    ctrl[self.head_ctrl_ids[i]] = if self.head_off[i] {
                        0.0
                    } else {
                        self.head_tau_scratch[i]
                    };
                }
            }
        }

        if self.disturb_active_this_tick {
            apply_point_force_xfrc(
                data,
                self.root_body_id,
                self.disturb_force,
                self.disturb_point_local,
            );
        }
        Ok(())
    }

    /// Reads sensor feedback via shared [`build_companion_obs`] and runs `CompanionBrain::step_reflex_pre`.
    pub fn run_companion_reflex_pre(
        &mut self,
        data: &MjData,
        topo: &RobotTopology,
        grid: PhysicsGrid,
        scratch: &mut CompanionObsScratch,
    ) -> Option<CompanionStepAction> {
        let SlotDriver::Companion(ref mut brain) = self.driver else {
            return None;
        };
        let obs = build_companion_obs(
            SliceObsView {
                actuator: &self.actuator,
                root_qpos_adr: self.root_qpos_adr,
                root_dof_adr: self.root_dof_adr,
                head_pos_ids: &self.head_pos_ids,
                body_target: &self.body_target,
                head_target: &self.head_target,
                body_off: &self.body_off,
                head_adopted: self.head_adopted,
            },
            data,
            topo,
            grid,
            scratch,
        );
        Some(brain.step_reflex_pre(&obs))
    }

    /// Reads sensor feedback via shared [`build_companion_obs`] and runs `CompanionBrain::step_continuous_pre`.
    pub fn run_companion_continuous_pre(
        &mut self,
        data: &MjData,
        live_input: &SkillInput,
        topo: &RobotTopology,
        grid: PhysicsGrid,
        scratch: &mut CompanionObsScratch,
    ) -> Option<CompanionStepAction> {
        let SlotDriver::Companion(ref mut brain) = self.driver else {
            return None;
        };
        let obs = build_companion_obs(
            SliceObsView {
                actuator: &self.actuator,
                root_qpos_adr: self.root_qpos_adr,
                root_dof_adr: self.root_dof_adr,
                head_pos_ids: &self.head_pos_ids,
                body_target: &self.body_target,
                head_target: &self.head_target,
                body_off: &self.body_off,
                head_adopted: self.head_adopted,
            },
            data,
            topo,
            grid,
            scratch,
        );
        Some(brain.step_continuous_pre(&obs, live_input))
    }

    /// Applies one tick's [`CompanionStepAction`] onto this companion slice.
    pub fn apply_companion_step_action(
        &mut self,
        action: &CompanionStepAction,
        catalog: Option<&SharedPolicyCatalog>,
        model: &mut MjModel,
        phys: SliceActuationCtx<'_>,
    ) -> Result<()> {
        if action.switch_to_reflex_actuation
            && let Some(rx) = catalog.and_then(|c| c.reflex.as_ref())
        {
            self.apply_actuation_profile(model, phys, Some(&rx.skill_id), &rx.actuation, true)?;
            self.body_off.fill(false);
        }
        if action.reset_gains {
            self.actuator.reset_gains();
        }
        if let Some(ref bt) = action.body_target {
            self.body_target.copy_from_slice(bt);
        }
        if let Some(ref ht) = action.head_target {
            for (dst, &src) in self.head_target.iter_mut().zip(ht) {
                *dst = src;
            }
        }
        if action.enable_head {
            self.head_off.fill(false);
            self.head_adopted = true;
        }
        if action.disable_all {
            self.body_off.fill(true);
            self.head_off.fill(true);
            self.head_adopted = false;
        }
        if action.apply_push && action.push_force != [0.0; 3] {
            self.disturb_force = action.push_force;
            self.disturb_active_this_tick = true;
            self.last_tick_disturb_force = Some(action.push_force);
        } else {
            self.disturb_active_this_tick = false;
            self.last_tick_disturb_force = None;
        }
        Ok(())
    }

    /// Formats the active push arrow for Web UI if a push occurred on the last tick.
    pub fn active_push(&self, data: &MjData) -> Option<ActivePush> {
        let force = self.last_tick_disturb_force?;
        Some(format_active_push(
            self.slot_idx,
            data,
            self.root_body_id,
            force,
            self.disturb_point_local,
        ))
    }

    /// Returns a mode-agnostic [`SlotEvalView`] for [`crate::skill_eval::SkillSuccessTracker`].
    pub fn eval_view(&self) -> SlotEvalView<'_> {
        let companion_episode = match &self.driver {
            SlotDriver::ExternalHal => None,
            SlotDriver::Companion(brain) => Some(CompanionEpisodeView {
                stage: brain.episode_stage,
                pending_outcome: brain
                    .pending_episode_outcome
                    .filter(|o| matches!(o, EpisodeOutcome::Recovered | EpisodeOutcome::Braced)),
                baseline_z: brain.episode_baseline_z,
            }),
        };
        SlotEvalView {
            slot_idx: self.slot_idx,
            body_ids: &self.body_ids,
            gimbal_body_ids: &self.gimbal_body_ids,
            body_pos_ids: &self.body_pos_ids,
            head_pos_ids: &self.head_pos_ids,
            root_qpos_adr: self.root_qpos_adr,
            companion_episode,
        }
    }
}
