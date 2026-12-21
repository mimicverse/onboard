// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Bounded rate-limited PD head gimbal actuators (`HeadDrive`).

use std::collections::BTreeMap;

use anyhow::{Context, Result, ensure};
use onboard_sim_mujoco::{JointType, Limited, MjSpec, TrnType};
use serde::{Deserialize, Serialize};

use crate::contracts::{CANONICAL_HAL_GIMBAL_AXES, ExplicitAxisRoles, infer_head_axis_roles};

/// Validated per-axis head gimbal actuator configuration.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct HeadAxisConfig {
    pub home_rad: f64,
    pub kp_nm_per_rad: f64,
    pub kd_nm_s_per_rad: f64,
    pub max_torque_nm: f64,
    pub max_speed_rad_s: f64,
    pub centering_stiffness_nm_per_rad: f64,
    pub passive_damping_nm_s_per_rad: f64,
    pub range_rad: [f64; 2],
}

impl HeadAxisConfig {
    pub fn validate(&self) -> Result<()> {
        let [lo, hi] = self.range_rad;
        let all_finite = [
            lo,
            hi,
            self.home_rad,
            self.kp_nm_per_rad,
            self.kd_nm_s_per_rad,
            self.max_torque_nm,
            self.max_speed_rad_s,
            self.centering_stiffness_nm_per_rad,
            self.passive_damping_nm_s_per_rad,
        ]
        .iter()
        .all(|v| v.is_finite());
        ensure!(
            all_finite
                && lo <= self.home_rad
                && self.home_rad <= hi
                && lo < hi
                && self.kp_nm_per_rad > 0.0
                && self.kd_nm_s_per_rad >= 0.0
                && self.max_torque_nm > 0.0
                && self.max_speed_rad_s > 0.0
                && self.centering_stiffness_nm_per_rad >= 0.0
                && self.passive_damping_nm_s_per_rad >= 0.0,
            "Head actuator axis limits/gains out of valid bounds"
        );
        Ok(())
    }
}

/// Validated `head-actuators.json` document (serializes 1:1 to `head-actuators.json`).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct HeadConfig {
    pub schema_version: u64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub axis_roles: Option<ExplicitAxisRoles>,
    #[serde(flatten)]
    pub axes: BTreeMap<String, HeadAxisConfig>,
}

impl HeadConfig {
    pub fn validate(&self) -> Result<()> {
        ensure!(
            self.schema_version == 1,
            "Invalid simulation head actuator schema_version"
        );
        ensure!(
            !self.axes.is_empty(),
            "Invalid simulation head actuator settings: no axes declared"
        );
        for (key, axis) in &self.axes {
            ensure!(
                CANONICAL_HAL_GIMBAL_AXES.contains(&key.as_str()),
                "Invalid simulation head actuator key: {key:?}"
            );
            axis.validate()?;
        }
        Ok(())
    }
}

/// Runtime parameters for one head gimbal axis.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HeadAxisParams {
    pub home_rad: f64,
    pub kp: f64,
    pub kd: f64,
    pub max_torque: f64,
    pub max_speed: f64,
}

/// Validates and attaches head gimbal torque motors, passive centering springs, and chain excludes.
pub fn add_head_actuators(
    spec: &mut MjSpec,
    names: &[String],
    config: &HeadConfig,
    explicit_roles: Option<&ExplicitAxisRoles>,
) -> Result<Vec<HeadAxisParams>> {
    let eff_roles = explicit_roles.or(config.axis_roles.as_ref());
    let roles = infer_head_axis_roles(names, eff_roles, true)?;
    ensure!(
        !roles.is_empty(),
        "Head actuator settings require at least one axis"
    );

    let mut params = Vec::with_capacity(names.len());
    let mut chain: Vec<String> = Vec::new();
    for (name, role) in names.iter().zip(&roles) {
        let axis_cfg = config
            .axes
            .get(role)
            .with_context(|| format!("Head config missing axis role {role:?}"))?;
        let joint = spec
            .find_joint(name)
            .with_context(|| format!("Head joint {name:?} missing in MjSpec"))?;
        let mut jattrs = spec.joint_attrs(joint)?;
        let jelem = spec.joint_element(joint)?;
        let body = spec
            .element_parent(jelem)?
            .context("Head joint missing owning body")?;
        let belem = spec.body_element(body)?;
        let body_name = spec.element_name(belem)?;
        let parent_body = spec
            .element_parent(belem)?
            .context("Head joint body missing parent")?;
        let parent_name = spec.element_name(spec.body_element(parent_body)?)?;
        let body_joints = spec.body_joints(body)?;
        let parent_has_free = spec.body_joints(parent_body)?.into_iter().any(|pj| {
            spec.joint_attrs(pj)
                .is_ok_and(|a| a.jnt_type == JointType::Free as i32)
        });
        ensure!(
            jattrs.jnt_type == JointType::Hinge as i32
                && body_joints.len() == 1
                && (chain.last().is_some_and(|last| *last == parent_name)
                    || (chain.is_empty() && parent_has_free)),
            "The scene must declare a hinge chain on the floating base for head gimbal"
        );
        let [lo, hi] = axis_cfg.range_rad;
        ensure!(
            jattrs.range[0] <= lo && hi <= jattrs.range[1],
            "Head actuator settings exceed the frozen model's limits for {name:?}"
        );
        jattrs.springref = axis_cfg.home_rad;
        jattrs.stiffness[0] = axis_cfg.centering_stiffness_nm_per_rad;
        jattrs.damping[0] = axis_cfg.passive_damping_nm_s_per_rad;
        spec.set_joint_attrs(joint, &jattrs)?;

        let act = spec.add_actuator()?;
        let aelem = spec.actuator_element(act)?;
        spec.set_element_name(aelem, name)?;
        spec.set_actuator_target(act, name)?;
        let mut aattrs = spec.actuator_attrs(act)?;
        aattrs.trntype = TrnType::Joint as i32;
        aattrs.gear = [1.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        aattrs.forcelimited = Limited::True as i32;
        aattrs.forcerange = [-axis_cfg.max_torque_nm, axis_cfg.max_torque_nm];
        spec.set_actuator_attrs(act, &aattrs)?;
        spec.set_actuator_to_motor(act)?;

        if chain.is_empty() {
            chain.push(parent_name);
        }
        for earlier in &chain[..chain.len().saturating_sub(1)] {
            spec.add_exclude(earlier, &body_name)?;
        }
        chain.push(body_name);

        params.push(HeadAxisParams {
            home_rad: axis_cfg.home_rad,
            kp: axis_cfg.kp_nm_per_rad,
            kd: axis_cfg.kd_nm_s_per_rad,
            max_torque: axis_cfg.max_torque_nm,
            max_speed: axis_cfg.max_speed_rad_s,
        });
    }
    Ok(params)
}

/// Rate-limited PD head gimbal controller.
#[derive(Clone, Debug)]
pub struct HeadDrive {
    pub reference: Vec<f64>,
    pub kp: Vec<f64>,
    pub kd: Vec<f64>,
    pub torque: Vec<f64>,
    pub step_limit: Vec<f64>,
}

impl HeadDrive {
    pub fn new(params: Vec<HeadAxisParams>, timestep: f64) -> Self {
        let reference = params.iter().map(|p| p.home_rad).collect();
        let kp = params.iter().map(|p| p.kp).collect();
        let kd = params.iter().map(|p| p.kd).collect();
        let torque = params.iter().map(|p| p.max_torque).collect();
        let step_limit = params.iter().map(|p| p.max_speed * timestep).collect();
        Self {
            reference,
            kp,
            kd,
            torque,
            step_limit,
        }
    }

    pub fn reset_reference(&mut self, positions: &[f64]) {
        for (dst, &src) in self.reference.iter_mut().zip(positions) {
            *dst = src;
        }
    }

    pub fn update(
        &mut self,
        targets: &[f64],
        off: &[bool],
        position: &[f64],
        velocity: &[f64],
        out_tau: &mut [f64],
    ) {
        let n = self.reference.len();
        for i in 0..n {
            if off[i] {
                self.reference[i] = position[i];
                out_tau[i] = 0.0;
            } else {
                let err = targets[i] - self.reference[i];
                let step = err.clamp(-self.step_limit[i], self.step_limit[i]);
                self.reference[i] += step;
                let tau = self.kp[i] * (self.reference[i] - position[i]) - self.kd[i] * velocity[i];
                out_tau[i] = tau.clamp(-self.torque[i], self.torque[i]);
            }
        }
    }
}
