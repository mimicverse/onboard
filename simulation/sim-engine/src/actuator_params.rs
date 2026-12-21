// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Electromechanical actuator parameter parsing, validation, and fixed-point encoder/PWM helpers.

use std::f64::consts::PI;

use anyhow::{Context, Result, ensure};
use onboard_sim_mujoco::{MJ_NIMP, MJ_NREF};
use serde::Deserialize;
use serde_json::Value;

pub use crate::contracts::ActuatorOverrides;

pub const COUNTS_PER_RAD: f64 = 4096.0 / (2.0 * PI);
pub const ENCODER_MIN: i64 = -32768;
pub const ENCODER_MAX: i64 = 32767;
pub const PWM_MAX: i64 = 1000;
pub const P_SHIFT_DIV: i64 = 4;
pub const D_SHIFT_DIV: i64 = 8;
pub const DEFAULT_VIN_MIN_V: f64 = 5.5;
pub const STIFF_SOLREF: [f64; MJ_NREF] = [-5.0e4, -2.0e2];
pub const STIFF_SOLIMP: [f64; MJ_NIMP] = [0.99, 0.9999, 0.001, 0.5, 2.0];

/// Identified electromechanical and friction constants for one actuator family.
#[derive(Clone, Debug, PartialEq)]
pub struct ActuatorParameters {
    pub resistance_ohm: f64,
    pub torque_constant_nm_per_a: f64,
    pub armature_kg_m2: f64,
    pub friction_base_nm: f64,
    pub friction_stribeck_nm: f64,
    pub friction_viscous_nm_s_per_rad: f64,
    pub load_friction_motor: f64,
    pub load_friction_external: f64,
    pub load_friction_motor_stribeck: f64,
    pub load_friction_external_stribeck: f64,
    pub stribeck_velocity_rad_s: f64,
    pub stribeck_exponent: f64,
    pub supply_voltage_v: f64,
    pub kp_gain: f64,
    pub kd_gain: f64,
    pub d_period_seconds: f64,
    pub deadzone_counts: i64,
    pub startup_pwm_counts: i64,
    pub vin_drop_gain: f64,
    pub vin_min_v: f64,
}

impl ActuatorParameters {
    pub fn nominal_stall_torque_nm(&self) -> f64 {
        self.supply_voltage_v * self.torque_constant_nm_per_a / self.resistance_ohm
    }
    pub fn extra_inertia(&self) -> f64 {
        self.armature_kg_m2
    }
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct ActuatorParametersDto {
    #[serde(rename = "R")]
    r: f64,
    kt: f64,
    armature: f64,
    friction_base: f64,
    friction_stribeck: f64,
    friction_viscous: f64,
    load_friction_motor: f64,
    load_friction_external: f64,
    load_friction_motor_stribeck: f64,
    load_friction_external_stribeck: f64,
    dtheta_stribeck: f64,
    alpha: f64,
    actuator: Option<String>,
    control_law: Option<String>,
    model: Option<String>,
    d_period_seconds: Option<f64>,
    deadzone_counts: Option<f64>,
    startup_pwm_counts: Option<f64>,
    vin_drop_gain: Option<f64>,
    vin_min: Option<f64>,
}

/// Quantizes radians to signed 16-bit multi-turn encoder counts using IEEE round-ties-even.
#[inline]
pub fn quantize_encoder_counts(rad: f64) -> i64 {
    (rad * COUNTS_PER_RAD)
        .round_ties_even()
        .clamp(ENCODER_MIN as f64, ENCODER_MAX as f64) as i64
}

/// Wraps an `i64` to signed 32-bit two's-complement arithmetic matching firmware `int32_t`.
#[inline]
pub const fn wrap_i32(value: i64) -> i64 {
    (value as i32) as i64
}

/// C-style integer division truncating strictly toward zero.
#[inline]
pub const fn trunc_div(value: i64, divisor: i64) -> i64 {
    value / divisor
}

/// Computes quantized encoder error counts with deadzone shrinkage.
#[inline]
pub fn deadzone_error_counts(target_rad: f64, position_rad: f64, deadzone: i64) -> i64 {
    let raw = quantize_encoder_counts(target_rad) - quantize_encoder_counts(position_rad);
    if deadzone <= 0 {
        raw
    } else if raw.abs() <= deadzone {
        0
    } else {
        raw - raw.signum() * deadzone
    }
}

fn check_nonneg(name: &str, f: f64) -> Result<f64> {
    ensure!(
        f.is_finite() && f >= 0.0,
        "Actuator parameter {name:?} must be finite >= 0"
    );
    Ok(f)
}

fn check_pos(name: &str, f: f64) -> Result<f64> {
    ensure!(
        f.is_finite() && f > 0.0,
        "Actuator parameter {name:?} must be finite > 0"
    );
    Ok(f)
}

pub fn whole_gain_step(name: &str, value: f64, upper: i64) -> Result<i64> {
    let r = value.round();
    ensure!(
        value.is_finite() && (value - r).abs() <= 1e-9 && r >= 0.0 && r <= upper as f64,
        "Actuator setting {name:?} must be an integer in 0..={upper}, got {value}"
    );
    Ok(r as i64)
}

pub fn derivative_steps(period_s: f64, dt: f64) -> Result<usize> {
    ensure!(
        period_s.is_finite() && period_s > 0.0 && dt.is_finite() && dt > 0.0,
        "Invalid d_period/dt"
    );
    let ratio = period_s / dt;
    let steps = ratio.round();
    let tol = (1e-9 * ratio.abs().max(steps.abs())).max(1e-12);
    ensure!(
        steps >= 1.0 && (ratio - steps).abs() <= tol,
        "d_period {period_s}s not multiple of dt={dt}s"
    );
    Ok(steps as usize)
}

/// Validates and parses neutral `actuator/parameters.json` into [`ActuatorParameters`].
pub fn load_actuator_parameters(data: &Value) -> Result<ActuatorParameters> {
    let d: ActuatorParametersDto =
        serde_json::from_value(data.clone()).context("Invalid actuator parameters JSON")?;
    ensure!(
        d.actuator
            .as_deref()
            .is_none_or(|v| v == "sampled_pd_motor"),
        "Unsupported actuator family"
    );
    ensure!(
        d.control_law
            .as_deref()
            .is_none_or(|v| v == "sampled_pd_v1"),
        "Unsupported control_law"
    );
    ensure!(
        d.model.as_deref().is_none_or(|v| v == "stribeck_load_v1"),
        "Unsupported friction model"
    );
    Ok(ActuatorParameters {
        resistance_ohm: check_pos("R", d.r)?,
        torque_constant_nm_per_a: check_pos("kt", d.kt)?,
        armature_kg_m2: check_nonneg("armature", d.armature)?,
        friction_base_nm: check_nonneg("friction_base", d.friction_base)?,
        friction_stribeck_nm: check_nonneg("friction_stribeck", d.friction_stribeck)?,
        friction_viscous_nm_s_per_rad: check_nonneg("friction_viscous", d.friction_viscous)?,
        load_friction_motor: check_nonneg("load_friction_motor", d.load_friction_motor)?,
        load_friction_external: check_nonneg("load_friction_external", d.load_friction_external)?,
        load_friction_motor_stribeck: check_nonneg(
            "load_friction_motor_stribeck",
            d.load_friction_motor_stribeck,
        )?,
        load_friction_external_stribeck: check_nonneg(
            "load_friction_external_stribeck",
            d.load_friction_external_stribeck,
        )?,
        stribeck_velocity_rad_s: check_pos("dtheta_stribeck", d.dtheta_stribeck)?,
        stribeck_exponent: check_pos("alpha", d.alpha)?,
        supply_voltage_v: 6.0,
        kp_gain: 32.0,
        kd_gain: 0.0,
        d_period_seconds: check_pos("d_period_seconds", d.d_period_seconds.unwrap_or(0.01))?,
        deadzone_counts: whole_gain_step("deadzone_counts", d.deadzone_counts.unwrap_or(0.0), 255)?,
        startup_pwm_counts: whole_gain_step(
            "startup_pwm_counts",
            d.startup_pwm_counts.unwrap_or(0.0),
            254,
        )?,
        vin_drop_gain: check_nonneg("vin_drop_gain", d.vin_drop_gain.unwrap_or(0.0))?,
        vin_min_v: check_pos("vin_min", d.vin_min.unwrap_or(DEFAULT_VIN_MIN_V))?,
    })
}

/// Returns a validated copy of `params` with `overrides` applied.
pub fn configure_actuator(
    params: &ActuatorParameters,
    ov: &ActuatorOverrides,
) -> Result<ActuatorParameters> {
    ov.validate_optional_fields()?;
    let mut out = params.clone();
    if let Some(v) = ov.vin {
        out.supply_voltage_v = v;
    }
    if let Some(kp) = ov.kp_gain {
        out.kp_gain = whole_gain_step("kp_gain", kp, 254)? as f64;
    }
    if let Some(kd) = ov.kd_gain {
        out.kd_gain = whole_gain_step("kd_gain", kd, 254)? as f64;
    }
    if let Some(dp) = ov.d_period_seconds {
        out.d_period_seconds = dp;
    }
    if let Some(dz) = ov.deadzone_counts {
        out.deadzone_counts = dz;
    }
    if let Some(sp) = ov.startup_pwm_counts {
        out.startup_pwm_counts = sp;
    }
    if let Some(dg) = ov.vin_drop_gain {
        out.vin_drop_gain = dg;
    }
    if let Some(vm) = ov.vin_min_v {
        out.vin_min_v = vm;
    }
    Ok(out)
}
