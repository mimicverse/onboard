// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Allocation-free gimbal observation quality (`AxisObservation`), SDK-backed fault/command
//! gating, and `PlatformInfo.control_period_ns` staleness derivation.

use onboard_hardware_sdk::hal_rt::{
    GIMBAL_FAULT_INITIALIZATION_LOCKED, GimbalFeedback, GimbalRunState, MAX_GIMBAL_AXES,
};
use onboard_robot_control_sdk::MotionSnapshot;
use serde::Serialize;

use crate::ports::RobotTopology;

/// Backend SSOT head-gimbal command availability projection (`Home / Calibrate / Move / Stop`).
#[derive(Clone, Copy, Debug, Eq, PartialEq, Serialize)]
pub struct ProjectedGimbalCommands {
    pub can_home: bool,
    pub can_calibrate: bool,
    pub can_move: bool,
    pub can_stop: bool,
}

/// Canonical observation quality of one gimbal axis (`measured` / `command_only` / `unknown`).
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum AxisQuality {
    Measured,
    CommandOnly,
    Unknown,
}

impl AxisQuality {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Measured => "measured",
            Self::CommandOnly => "command_only",
            Self::Unknown => "unknown",
        }
    }
}

/// Single authoritative per-slot gimbal axis observation shared by SSE, Agent, and Voice.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AxisObservation {
    pub quality: AxisQuality,
    pub position_rad: Option<f32>,
    pub commanded_rad: Option<f32>,
    pub uncertainty_rad: Option<f32>,
}

/// Projects a [`MotionSnapshot`]'s gimbal fields into the canonical hardware SDK [`GimbalFeedback`]
/// so fault and recovery predicates (`has_fault`, `calibration_recovery_allowed`,
/// `GIMBAL_FAULT_INITIALIZATION_LOCKED`) have a single source of truth.
pub const fn gimbal_feedback_from_snapshot(s: &MotionSnapshot) -> GimbalFeedback {
    GimbalFeedback {
        sample_ns: s.gimbal_sample_ns,
        valid_mask: s.gimbal_valid_mask,
        fault_code: s.gimbal_fault_code,
        position_rad: s.gimbal_position_rad,
        commanded_rad: s.gimbal_commanded_rad,
        uncertainty_rad: s.gimbal_uncertainty_rad,
        run_state: s.gimbal_run_state,
        stop_confirmed: s.gimbal_stop_confirmed,
        calibrated_mask: s.gimbal_calibrated_mask,
        cmd_slot: 0,
        cmd_outcome: onboard_hardware_sdk::hal_rt::GimbalCmdOutcome::None,
    }
}

/// Pure SSOT projection of legal gimbal commands (`Home / Calibrate / Move / Stop`),
/// delegating fault and calibration-recovery rules directly to `onboard-hardware-sdk`.
pub fn project_gimbal_commands_for_gate(
    snap_opt: Option<&MotionSnapshot>,
    gimbal_stale: bool,
    motion_allowed: bool,
) -> ProjectedGimbalCommands {
    let Some(s) = snap_opt else {
        return ProjectedGimbalCommands {
            can_home: false,
            can_calibrate: false,
            can_move: false,
            can_stop: true,
        };
    };

    let fb = gimbal_feedback_from_snapshot(s);
    debug_assert_eq!(
        fb.calibration_recovery_allowed(),
        fb.fault_code != GIMBAL_FAULT_INITIALIZATION_LOCKED
    );
    let busy = matches!(
        fb.run_state,
        GimbalRunState::Homing | GimbalRunState::Calibrating
    );
    let healthy = motion_allowed && !gimbal_stale && !fb.has_fault();
    let can_calibrate =
        motion_allowed && !gimbal_stale && !busy && fb.calibration_recovery_allowed();
    let stopped = fb.is_stopped();
    ProjectedGimbalCommands {
        can_home: healthy && !busy,
        can_calibrate,
        can_move: healthy && fb.is_running(),
        can_stop: !stopped || gimbal_stale,
    }
}

/// Minimum staleness threshold (60 ms) matching 3 control periods at 50 Hz.
const MIN_STALE_THRESHOLD_NS: u64 = 60_000_000;

/// Resolves effective control period in nanoseconds: prefers live `PlatformInfo.control_period_ns`
/// when positive, falling back explicitly to `fallback_control_hz` when offline.
pub const fn effective_control_period_ns(
    platform_control_period_ns: Option<u64>,
    fallback_control_hz: u32,
) -> u64 {
    match platform_control_period_ns {
        Some(ns) if ns > 0 => ns,
        _ => {
            let hz = if fallback_control_hz == 0 {
                1
            } else {
                fallback_control_hz
            };
            1_000_000_000u64 / (hz as u64)
        }
    }
}

/// Derives the authoritative telemetry staleness threshold strictly from `control_period_ns`:
/// `max(3 * control_period_ns, 60 ms)`.
pub const fn stale_threshold_ns_for_period(control_period_ns: u64) -> u64 {
    let three_periods = control_period_ns.saturating_mul(3);
    if three_periods > MIN_STALE_THRESHOLD_NS {
        three_periods
    } else {
        MIN_STALE_THRESHOLD_NS
    }
}

/// Derives the authoritative telemetry staleness threshold from offline `topology.control_hz`:
/// `max(3 * floor(1e9 / max(control_hz, 1)), 60 ms)`.
pub const fn stale_threshold_ns(control_hz: u32) -> u64 {
    stale_threshold_ns_for_period(effective_control_period_ns(None, control_hz))
}

/// Computes independent `(body_stale, gimbal_stale)` flags from `control_period_ns` and `now_ns`.
pub const fn compute_staleness_with_period(
    control_period_ns: u64,
    snap: &MotionSnapshot,
    now_ns: u64,
) -> (bool, bool) {
    let threshold = stale_threshold_ns_for_period(control_period_ns);
    let body_stale =
        snap.sampled_at_ns == 0 || now_ns.saturating_sub(snap.sampled_at_ns) > threshold;
    let gimbal_stale =
        snap.gimbal_sample_ns == 0 || now_ns.saturating_sub(snap.gimbal_sample_ns) > threshold;
    (body_stale, gimbal_stale)
}

/// Computes independent `(body_stale, gimbal_stale)` flags using offline `topology.control_hz`.
pub const fn compute_staleness(
    control_hz: u32,
    snap: &MotionSnapshot,
    now_ns: u64,
) -> (bool, bool) {
    compute_staleness_with_period(effective_control_period_ns(None, control_hz), snap, now_ns)
}

/// Computes fixed-slot `[AxisObservation; MAX_GIMBAL_AXES]` honestly classifying each axis as
/// `Measured`, `CommandOnly`, or `Unknown`.
pub fn gimbal_axis_observations(
    valid_mask: u8,
    position_rad: &[f32; MAX_GIMBAL_AXES],
    commanded_rad: &[f32; MAX_GIMBAL_AXES],
    uncertainty_rad: &[f32; MAX_GIMBAL_AXES],
) -> [AxisObservation; MAX_GIMBAL_AXES] {
    let mut out = [AxisObservation {
        quality: AxisQuality::Unknown,
        position_rad: None,
        commanded_rad: None,
        uncertainty_rad: None,
    }; MAX_GIMBAL_AXES];
    for (i, slot) in out.iter_mut().enumerate() {
        if (valid_mask & (1u8 << i)) != 0 && position_rad[i].is_finite() {
            *slot = AxisObservation {
                quality: AxisQuality::Measured,
                position_rad: Some(position_rad[i]),
                commanded_rad: commanded_rad[i].is_finite().then_some(commanded_rad[i]),
                uncertainty_rad: uncertainty_rad[i].is_finite().then_some(uncertainty_rad[i]),
            };
        } else if commanded_rad[i].is_finite()
            && uncertainty_rad[i].is_finite()
            && uncertainty_rad[i] > 0.0
        {
            *slot = AxisObservation {
                quality: AxisQuality::CommandOnly,
                position_rad: None,
                commanded_rad: Some(commanded_rad[i]),
                uncertainty_rad: Some(uncertainty_rad[i]),
            };
        }
    }
    out
}

/// Classifies each gimbal axis honestly as `"measured"`, `"command_only"`, or `"unknown"`.
pub fn gimbal_axis_modes(
    valid_mask: u8,
    position_rad: &[f32; MAX_GIMBAL_AXES],
    commanded_rad: &[f32; MAX_GIMBAL_AXES],
    uncertainty_rad: &[f32; MAX_GIMBAL_AXES],
) -> [&'static str; MAX_GIMBAL_AXES] {
    let obs = gimbal_axis_observations(valid_mask, position_rad, commanded_rad, uncertainty_rad);
    obs.map(|o| o.quality.as_str())
}

/// Derives aggregate gimbal observation state quality strictly from `gimbal_stale`,
/// `gimbal_run_state`, and declared-slot [`AxisObservation`]s.
/// Returns `"unknown"` when no gimbal axes are declared in `topology`.
pub fn gimbal_state_quality(
    topology: &RobotTopology,
    snap: &MotionSnapshot,
    gimbal_stale: bool,
    observations: &[AxisObservation; MAX_GIMBAL_AXES],
) -> &'static str {
    if gimbal_stale {
        return "stale";
    }
    if snap.gimbal_run_state == GimbalRunState::Unknown {
        return "unknown";
    }
    let mut any_measured = false;
    let mut any_command_only = false;
    for (axis, _) in topology.gimbal_axis_slots() {
        match observations[axis.slot()].quality {
            AxisQuality::Measured => any_measured = true,
            AxisQuality::CommandOnly => any_command_only = true,
            AxisQuality::Unknown => {}
        }
    }
    if any_measured {
        "measured"
    } else if any_command_only {
        "command_only"
    } else {
        "unknown"
    }
}

/// Resolves the honest current angle in radians for fixed HAL gimbal slot `slot` when fresh.
pub fn resolve_gimbal_axis_rad(snap: &MotionSnapshot, slot: usize) -> Option<f32> {
    if slot >= MAX_GIMBAL_AXES {
        return None;
    }
    let obs = gimbal_axis_observations(
        snap.gimbal_valid_mask,
        &snap.gimbal_position_rad,
        &snap.gimbal_commanded_rad,
        &snap.gimbal_uncertainty_rad,
    );
    match obs[slot].quality {
        AxisQuality::Measured => obs[slot].position_rad,
        AxisQuality::CommandOnly => obs[slot].commanded_rad,
        AxisQuality::Unknown => None,
    }
}
