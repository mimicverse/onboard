// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Unified first-principles sampled-PD DC motor, Stribeck friction law, and MuJoCo drive.
//!
//! Single zero-allocation physics kernel (`SampledPdCore::step_into`) shared by both
//! production `SampledPdDrive::update` and the `actuator_golden_vectors_v1.json` parity suite.

use std::collections::BTreeMap;

use anyhow::{Context, Result, ensure};
use onboard_sim_mujoco::{ConstraintType, MJ_NIMP, MJ_NREF, MjData, MjModel, ObjType, TrnType};

pub use crate::actuator_params::{
    ActuatorOverrides, ActuatorParameters, COUNTS_PER_RAD, D_SHIFT_DIV, DEFAULT_VIN_MIN_V,
    ENCODER_MAX, ENCODER_MIN, P_SHIFT_DIV, PWM_MAX, STIFF_SOLIMP, STIFF_SOLREF, configure_actuator,
    deadzone_error_counts, derivative_steps, load_actuator_parameters, quantize_encoder_counts,
    trunc_div, whole_gain_step, wrap_i32,
};

/// Motor and encoder-side feedback snapshot (backlash sum when passive backlash joints exist).
#[derive(Clone, Debug)]
pub struct DriveJointFeedback {
    pub motor_position: Vec<f64>,
    pub motor_velocity: Vec<f64>,
    pub encoder_position: Vec<f64>,
    pub encoder_velocity: Vec<f64>,
}

/// Borrowed inputs for one `actuator_law_v1` evaluation (zero heap allocations).
#[derive(Clone, Copy, Debug)]
pub struct SampledPdStepInput<'a> {
    pub target_rad: &'a [f64],
    pub motor_pos_rad: &'a [f64],
    pub backlash_pos_rad: Option<&'a [f64]>,
    pub motor_vel_rad_s: &'a [f64],
    pub prev_applied_torque_nm: &'a [f64],
    pub qfrc_constraint_nm: &'a [f64],
    pub qfrc_bias_nm: &'a [f64],
    pub friction_dof_efc_force_nm: &'a [f64],
    pub friction_scale: f64,
    pub clamp_effort_to_stall: bool,
}

/// Reusable output buffer for one sampled-PD + Stribeck step.
#[derive(Clone, Debug)]
pub struct ActuatorLawStepOutput {
    pub encoder_rad: Vec<f64>,
    pub v_supply_v: f64,
    pub pwm_counts: Vec<i64>,
    pub v_ctrl_v: Vec<f64>,
    pub torque_nm: Vec<f64>,
    pub current_a: Vec<f64>,
    pub prev_total_torque_nm: f64,
    pub ext_torque_nm: Vec<f64>,
    pub dof_frictionloss_nm: Vec<f64>,
    pub dof_damping_nm_s_per_rad: f64,
}

impl ActuatorLawStepOutput {
    pub fn zeros(n: usize) -> Self {
        Self {
            encoder_rad: vec![0.0; n],
            v_supply_v: 0.0,
            pwm_counts: vec![0; n],
            v_ctrl_v: vec![0.0; n],
            torque_nm: vec![0.0; n],
            current_a: vec![0.0; n],
            prev_total_torque_nm: 0.0,
            ext_torque_nm: vec![0.0; n],
            dof_frictionloss_nm: vec![0.0; n],
            dof_damping_nm_s_per_rad: 0.0,
        }
    }
}

/// Pure stateful sampled-PD + supply-sag + Stribeck friction engine (zero MuJoCo dependency).
#[derive(Clone, Debug)]
pub struct SampledPdCore {
    pub params: ActuatorParameters,
    pub count: usize,
    pub kp_base: i64,
    pub kd_base: i64,
    pub kp_gain: Vec<i64>,
    pub kd_gain: Vec<i64>,
    pub d_steps: usize,
    initialized: bool,
    prev_error: Vec<i64>,
    diff: Vec<i64>,
    scratch_err: Vec<i64>,
    pub d_counter: usize,
    pub fresh_after_reset: bool,
    pub prev_total_torque_nm: f64,
}

impl SampledPdCore {
    pub fn new(params: ActuatorParameters, count: usize, dt: f64) -> Result<Self> {
        let (kp_base, kd_base) = (params.kp_gain.round() as i64, params.kd_gain.round() as i64);
        let d_steps = derivative_steps(params.d_period_seconds, dt)?;
        Ok(Self {
            params,
            count,
            kp_base,
            kd_base,
            kp_gain: vec![kp_base; count],
            kd_gain: vec![kd_base; count],
            d_steps,
            initialized: false,
            prev_error: vec![0; count],
            diff: vec![0; count],
            scratch_err: vec![0; count],
            d_counter: 0,
            fresh_after_reset: true,
            prev_total_torque_nm: 0.0,
        })
    }

    pub fn reset(&mut self) {
        self.initialized = false;
        self.prev_error.fill(0);
        self.diff.fill(0);
        self.d_counter = 0;
        self.fresh_after_reset = true;
        self.prev_total_torque_nm = 0.0;
    }

    pub fn reset_gains(&mut self) {
        self.kp_gain.fill(self.kp_base);
        self.kd_gain.fill(self.kd_base);
    }

    pub fn set_gains(&mut self, kp: &[i64], kd: &[i64]) -> Result<()> {
        ensure!(
            kp.len() == self.count && kd.len() == self.count,
            "gain vector len mismatch"
        );
        ensure!(
            kp.iter().chain(kd).all(|v| (0..=254).contains(v)),
            "gain register out of 0..=254"
        );
        self.kp_gain.copy_from_slice(kp);
        self.kd_gain.copy_from_slice(kd);
        Ok(())
    }

    pub fn prime(&mut self, target_rad: &[f64], encoder_rad: &[f64]) -> Result<()> {
        ensure!(
            target_rad.len() == self.count && encoder_rad.len() == self.count,
            "prime len mismatch"
        );
        for i in 0..self.count {
            ensure!(target_rad[i].is_finite(), "Target positions must be finite");
            self.prev_error[i] =
                deadzone_error_counts(target_rad[i], encoder_rad[i], self.params.deadzone_counts);
        }
        self.diff.fill(0);
        self.initialized = true;
        self.d_counter = 0;
        Ok(())
    }

    /// Single zero-allocation `actuator_law_v1` kernel called by BOTH production and golden tests.
    pub fn step_into(
        &mut self,
        inp: &SampledPdStepInput<'_>,
        out: &mut ActuatorLawStepOutput,
    ) -> Result<()> {
        self.step_into_masked(inp, None, out)
    }

    /// Masked variant of [`Self::step_into`] where joints with `body_off[i] == true` output zero
    /// motor torque/current and do not distort `prev_total_torque_nm` supply sag.
    pub fn step_into_masked(
        &mut self,
        inp: &SampledPdStepInput<'_>,
        body_off: Option<&[bool]>,
        out: &mut ActuatorLawStepOutput,
    ) -> Result<()> {
        let n = self.count;
        let lens = [
            inp.target_rad.len(),
            inp.motor_pos_rad.len(),
            inp.motor_vel_rad_s.len(),
            inp.prev_applied_torque_nm.len(),
            inp.qfrc_constraint_nm.len(),
            inp.qfrc_bias_nm.len(),
            inp.friction_dof_efc_force_nm.len(),
            out.encoder_rad.len(),
            out.pwm_counts.len(),
            out.v_ctrl_v.len(),
            out.torque_nm.len(),
            out.current_a.len(),
            out.ext_torque_nm.len(),
            out.dof_frictionloss_nm.len(),
        ];
        ensure!(
            lens.iter().all(|&l| l == n)
                && inp.backlash_pos_rad.is_none_or(|b| b.len() == n)
                && body_off.is_none_or(|m| m.len() == n),
            "actuator step buffer length mismatch"
        );
        let p = &self.params;
        let v_supply = if p.vin_drop_gain > 0.0 {
            (p.supply_voltage_v - p.vin_drop_gain * self.prev_total_torque_nm).max(p.vin_min_v)
        } else {
            p.supply_voltage_v
        };
        for i in 0..n {
            ensure!(
                inp.target_rad[i].is_finite(),
                "Target positions must be finite"
            );
            let enc = inp.motor_pos_rad[i] + inp.backlash_pos_rad.map_or(0.0, |bl| bl[i]);
            out.encoder_rad[i] = enc;
            self.scratch_err[i] = deadzone_error_counts(inp.target_rad[i], enc, p.deadzone_counts);
        }
        if self.initialized {
            self.d_counter += 1;
            if self.d_counter >= self.d_steps {
                for i in 0..n {
                    self.diff[i] = wrap_i32(self.scratch_err[i] - self.prev_error[i]);
                    self.prev_error[i] = self.scratch_err[i];
                }
                self.d_counter = 0;
            }
        } else {
            self.prev_error.copy_from_slice(&self.scratch_err);
            self.diff.fill(0);
            self.initialized = true;
            self.d_counter = 0;
        }
        let kt_over_r = p.torque_constant_nm_per_a / p.resistance_ohm;
        let kt2_over_r = kt_over_r * p.torque_constant_nm_per_a;
        let stall = v_supply * kt_over_r;
        let inv_sb = 1.0 / p.stribeck_velocity_rad_s;
        let fresh = self.fresh_after_reset;
        self.fresh_after_reset = false;
        let mut total_abs_torque = 0.0;
        for i in 0..n {
            let disabled = body_off.is_some_and(|m| m[i]);
            let (pwm, v_ctrl, torque) = if disabled {
                (0, 0.0, 0.0)
            } else {
                let p_term =
                    trunc_div(wrap_i32(self.kp_gain[i] * self.scratch_err[i]), P_SHIFT_DIV);
                let d_term = trunc_div(wrap_i32(self.kd_gain[i] * self.diff[i]), D_SHIFT_DIV);
                let mut pwm = wrap_i32(p_term + d_term);
                if p.startup_pwm_counts > 0 {
                    pwm += pwm.signum() * p.startup_pwm_counts;
                }
                pwm = pwm.clamp(-PWM_MAX, PWM_MAX);
                let v_ctrl = v_supply * (pwm as f64 / PWM_MAX as f64);
                let mut torque = kt_over_r * v_ctrl - kt2_over_r * inp.motor_vel_rad_s[i];
                if inp.clamp_effort_to_stall {
                    torque = torque.clamp(-stall, stall);
                }
                total_abs_torque += torque.abs();
                (pwm, v_ctrl, torque)
            };
            let ext =
                inp.qfrc_constraint_nm[i] - inp.qfrc_bias_nm[i] - inp.friction_dof_efc_force_nm[i];
            let prev_app = if fresh {
                0.0
            } else {
                inp.prev_applied_torque_nm[i]
            };
            let stribeck = (-(inp.motor_vel_rad_s[i] * inv_sb)
                .abs()
                .powf(p.stribeck_exponent))
            .exp();
            let load_base =
                (ext * p.load_friction_external - prev_app * p.load_friction_motor).abs();
            let load_sb = (ext * p.load_friction_external_stribeck
                - prev_app * p.load_friction_motor_stribeck)
                .abs();
            out.pwm_counts[i] = pwm;
            out.v_ctrl_v[i] = v_ctrl;
            out.torque_nm[i] = torque;
            out.current_a[i] = torque / p.torque_constant_nm_per_a;
            out.ext_torque_nm[i] = ext;
            out.dof_frictionloss_nm[i] =
                (p.friction_base_nm + load_base + (p.friction_stribeck_nm + load_sb) * stribeck)
                    * inp.friction_scale;
        }
        self.prev_total_torque_nm = total_abs_torque;
        out.v_supply_v = v_supply;
        out.prev_total_torque_nm = total_abs_torque;
        out.dof_damping_nm_s_per_rad = p.friction_viscous_nm_s_per_rad;
        Ok(())
    }

    /// Convenience allocating wrapper over [`Self::step_into`] for golden-vector parity tests.
    pub fn step_law(&mut self, input: &SampledPdStepInput<'_>) -> Result<ActuatorLawStepOutput> {
        let mut out = ActuatorLawStepOutput::zeros(self.count);
        self.step_into(input, &mut out)?;
        Ok(out)
    }
}

/// Pre-accumulates `mjCNSTR_FRICTION_DOF` constraint forces by DOF once per substep across ALL robots.
pub fn accumulate_friction_by_dof(data: &MjData, out: &mut [f64]) {
    out.fill(0.0);
    let nefc = data.nefc();
    if nefc == 0 {
        return;
    }
    let (efc_type, efc_id, efc_force) = (data.efc_type(), data.efc_id(), data.efc_force());
    let fric_kind = ConstraintType::FrictionDof as i32;
    for i in 0..nefc {
        if efc_type[i] == fric_kind && efc_id[i] >= 0 && (efc_id[i] as usize) < out.len() {
            out[efc_id[i] as usize] += efc_force[i];
        }
    }
}

/// MuJoCo-bound sampled-PD drive for one robot slice (Slot 0 or Companion `1..N-1`).
#[derive(Clone, Debug)]
pub struct SampledPdDrive {
    pub joint_names: Vec<String>,
    pub core: SampledPdCore,
    qpos_ids: Vec<usize>,
    dof_ids: Vec<usize>,
    ctrl_ids: Vec<usize>,
    backlash_qpos: Vec<Option<usize>>,
    backlash_dof: Vec<Option<usize>>,
    has_backlash: bool,
    // Pre-allocated substep scratch buffers: [q, dq, backlash_q, prev_app, qfrc_c, qfrc_b, fric_efc].
    scratch_in: [Vec<f64>; 7],
    scratch_out: ActuatorLawStepOutput,
}

impl SampledPdDrive {
    pub fn bind(
        params: ActuatorParameters,
        joint_names: Vec<String>,
        model: &mut MjModel,
        backlash_joints: &BTreeMap<String, String>,
        stiff_frictionloss: bool,
    ) -> Result<Self> {
        let count = joint_names.len();
        let (mut qpos_ids, mut dof_ids, mut ctrl_ids) = (
            Vec::with_capacity(count),
            Vec::with_capacity(count),
            Vec::with_capacity(count),
        );
        let (mut backlash_qpos, mut backlash_dof) =
            (Vec::with_capacity(count), Vec::with_capacity(count));
        let mut has_backlash = false;
        for name in &joint_names {
            let jid = model
                .name2id(ObjType::Joint, name)
                .with_context(|| format!("Actuator joint {name:?} missing in MjModel"))?;
            let aid = model
                .name2id(ObjType::Actuator, name)
                .with_context(|| format!("Actuator {name:?} missing in MjModel"))?;
            let gear = &model.actuator_gear()[aid * 6..aid * 6 + 6];
            ensure!(
                model.actuator_trntype()[aid] == TrnType::Joint as i32
                    && model.actuator_trnid()[aid * 2] == jid as i32
                    && gear[0] == 1.0
                    && gear[1..].iter().all(|&g| g == 0.0)
                    && model.actuator_ctrllimited()[aid] == 0,
                "Actuator {name:?} must be a unit-gear torque motor without ctrl limits"
            );
            qpos_ids.push(model.jnt_qposadr()[jid] as usize);
            dof_ids.push(model.jnt_dofadr()[jid] as usize);
            ctrl_ids.push(aid);
            let bl = match backlash_joints.get(name) {
                Some(bname) => {
                    let bjid = model
                        .name2id(ObjType::Joint, bname)
                        .with_context(|| format!("Backlash joint {bname:?} missing"))?;
                    has_backlash = true;
                    (
                        Some(model.jnt_qposadr()[bjid] as usize),
                        Some(model.jnt_dofadr()[bjid] as usize),
                    )
                }
                None => (None, None),
            };
            backlash_qpos.push(bl.0);
            backlash_dof.push(bl.1);
        }
        let extra = params.extra_inertia();
        let viscous = params.friction_viscous_nm_s_per_rad;
        for &dof in &dof_ids {
            model.dof_armature_mut()[dof] = extra;
            model.dof_damping_mut()[dof] = viscous;
        }
        if stiff_frictionloss {
            let solref = model.dof_solref_mut();
            for &dof in &dof_ids {
                solref[dof * MJ_NREF..dof * MJ_NREF + MJ_NREF].copy_from_slice(&STIFF_SOLREF);
            }
            let solimp = model.dof_solimp_mut();
            for &dof in &dof_ids {
                solimp[dof * MJ_NIMP..dof * MJ_NIMP + MJ_NIMP].copy_from_slice(&STIFF_SOLIMP);
            }
        }
        let core = SampledPdCore::new(params, count, model.option().timestep)?;
        let drive = Self {
            joint_names,
            core,
            qpos_ids,
            dof_ids,
            ctrl_ids,
            backlash_qpos,
            backlash_dof,
            has_backlash,
            scratch_in: std::array::from_fn(|_| vec![0.0; count]),
            scratch_out: ActuatorLawStepOutput::zeros(count),
        };
        drive.sync_forcerange(model);
        Ok(drive)
    }

    /// Rebinds this drive onto a new `MjModel` while preserving gains, voltage, and PD state.
    pub fn rebind_preserving_state(
        &self,
        model: &mut MjModel,
        backlash_joints: &BTreeMap<String, String>,
    ) -> Result<Self> {
        let mut next = Self::bind(
            self.core.params.clone(),
            self.joint_names.clone(),
            model,
            backlash_joints,
            true,
        )?;
        next.core = self.core.clone();
        next.sync_forcerange(model);
        Ok(next)
    }

    fn sync_forcerange(&self, model: &mut MjModel) {
        let stall = self.core.params.nominal_stall_torque_nm();
        let fr = model.actuator_forcerange_mut();
        for &cid in &self.ctrl_ids {
            fr[cid * 2] = -stall;
            fr[cid * 2 + 1] = stall;
        }
    }

    pub fn has_backlash(&self) -> bool {
        self.has_backlash
    }
    pub fn backlash_qpos_ids(&self) -> &[Option<usize>] {
        &self.backlash_qpos
    }
    pub fn backlash_dof_ids(&self) -> &[Option<usize>] {
        &self.backlash_dof
    }
    pub fn supply_voltage_v(&self) -> f64 {
        self.core.params.supply_voltage_v
    }
    pub fn kp_base(&self) -> i32 {
        self.core.kp_base as i32
    }
    pub fn kd_base(&self) -> i32 {
        self.core.kd_base as i32
    }
    pub fn reset(&mut self) {
        self.core.reset();
    }
    pub fn reset_gains(&mut self) {
        self.core.reset_gains();
    }
    pub fn set_gains(&mut self, kp: &[i64], kd: &[i64]) -> Result<()> {
        self.core.set_gains(kp, kd)
    }
    pub fn last_step_output(&self) -> &ActuatorLawStepOutput {
        &self.scratch_out
    }

    pub fn set_supply_voltage(&mut self, model: &mut MjModel, vin: f64) -> Result<()> {
        self.core.params = configure_actuator(
            &self.core.params,
            &ActuatorOverrides {
                vin: Some(vin),
                ..Default::default()
            },
        )?;
        self.sync_forcerange(model);
        Ok(())
    }

    pub fn read_feedback(&self, data: &MjData) -> DriveJointFeedback {
        let (qpos, qvel, n) = (data.qpos(), data.qvel(), self.core.count);
        let (mut motor_position, mut motor_velocity) =
            (Vec::with_capacity(n), Vec::with_capacity(n));
        let (mut encoder_position, mut encoder_velocity) =
            (Vec::with_capacity(n), Vec::with_capacity(n));
        for i in 0..n {
            motor_position.push(qpos[self.qpos_ids[i]]);
            motor_velocity.push(qvel[self.dof_ids[i]]);
        }
        self.read_encoder_feedback_into(data, &mut encoder_position, &mut encoder_velocity);
        DriveJointFeedback {
            motor_position,
            motor_velocity,
            encoder_position,
            encoder_velocity,
        }
    }

    /// Zero-allocation encoder-side `(q, qd)` feedback reader reusing caller buffers.
    pub fn read_encoder_feedback_into(&self, data: &MjData, q: &mut Vec<f64>, qd: &mut Vec<f64>) {
        let (qpos, qvel, n) = (data.qpos(), data.qvel(), self.core.count);
        q.clear();
        qd.clear();
        for i in 0..n {
            let (mq, mdq) = (qpos[self.qpos_ids[i]], qvel[self.dof_ids[i]]);
            q.push(mq + self.backlash_qpos[i].map_or(0.0, |bi| qpos[bi]));
            qd.push(mdq + self.backlash_dof[i].map_or(0.0, |bi| qvel[bi]));
        }
    }

    /// Zero-allocation encoder-side `(q, qd)` feedback reader writing `f32` slices directly.
    pub fn read_encoder_feedback_f32(&self, data: &MjData, q_out: &mut [f32], qd_out: &mut [f32]) {
        let (qpos, qvel, n) = (
            data.qpos(),
            data.qvel(),
            self.core.count.min(q_out.len()).min(qd_out.len()),
        );
        for i in 0..n {
            let (mq, mdq) = (qpos[self.qpos_ids[i]], qvel[self.dof_ids[i]]);
            q_out[i] = (mq + self.backlash_qpos[i].map_or(0.0, |bi| qpos[bi])) as f32;
            qd_out[i] = (mdq + self.backlash_dof[i].map_or(0.0, |bi| qvel[bi])) as f32;
        }
    }

    pub fn prime_controller(&mut self, data: &MjData, target_position: &[f64]) -> Result<()> {
        let (qpos, n) = (data.qpos(), self.core.count);
        for i in 0..n {
            self.scratch_in[0][i] =
                qpos[self.qpos_ids[i]] + self.backlash_qpos[i].map_or(0.0, |bi| qpos[bi]);
        }
        self.core.prime(target_position, &self.scratch_in[0])
    }

    /// Zero-allocation hot-path substep actuator torque + Stribeck friction update.
    pub fn update(
        &mut self,
        model: &mut MjModel,
        data: &mut MjData,
        target_position: &[f64],
        friction_by_dof: &[f64],
        body_off: Option<&[bool]>,
    ) -> Result<()> {
        let n = self.core.count;
        ensure!(
            target_position.len() == n,
            "Target len {} != joint count {n}",
            target_position.len()
        );
        {
            let (qpos, qvel) = (data.qpos(), data.qvel());
            let (qfrc_act, qfrc_con, qfrc_bias) = (
                data.qfrc_actuator(),
                data.qfrc_constraint(),
                data.qfrc_bias(),
            );
            for i in 0..n {
                let dof = self.dof_ids[i];
                self.scratch_in[0][i] = qpos[self.qpos_ids[i]];
                self.scratch_in[1][i] = qvel[dof];
                if self.has_backlash {
                    self.scratch_in[2][i] = self.backlash_qpos[i].map_or(0.0, |bi| qpos[bi]);
                }
                self.scratch_in[3][i] = qfrc_act[dof];
                self.scratch_in[4][i] = qfrc_con[dof];
                self.scratch_in[5][i] = qfrc_bias[dof];
                self.scratch_in[6][i] = friction_by_dof[dof];
            }
        }
        let input = SampledPdStepInput {
            target_rad: target_position,
            motor_pos_rad: &self.scratch_in[0],
            backlash_pos_rad: self.has_backlash.then_some(self.scratch_in[2].as_slice()),
            motor_vel_rad_s: &self.scratch_in[1],
            prev_applied_torque_nm: &self.scratch_in[3],
            qfrc_constraint_nm: &self.scratch_in[4],
            qfrc_bias_nm: &self.scratch_in[5],
            friction_dof_efc_force_nm: &self.scratch_in[6],
            friction_scale: 1.0,
            clamp_effort_to_stall: true,
        };
        self.core
            .step_into_masked(&input, body_off, &mut self.scratch_out)?;
        let floss_mut = model.dof_frictionloss_mut();
        for (i, &dof) in self.dof_ids.iter().enumerate() {
            floss_mut[dof] = self.scratch_out.dof_frictionloss_nm[i];
        }
        let ctrl_mut = data.ctrl_mut();
        for (i, &cid) in self.ctrl_ids.iter().enumerate() {
            ctrl_mut[cid] = self.scratch_out.torque_nm[i];
        }
        Ok(())
    }
}
