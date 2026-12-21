// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! In-process `WorldEngine` snapshot application, ready hydration, two-phase physical stop confirmation,
//! and pose reset for `SimHalCore`.

use anyhow::{Result, ensure};
use onboard_hardware_sdk::hal_rt::{
    GimbalCmdOutcome, GimbalRunState, MAX_BODY_JOINTS, MAX_GIMBAL_AXES, VALID_ALL_AXES_MASK,
    VALID_BODY_JOINT_MASK, VALID_GIMBAL_AXIS_MASK,
};
use onboard_sim_engine::{
    BODY_STILL_MAX_GAP_NS, EngineTickSnapshot, WorldReadyMetadata,
    contracts::gimbal_plant_to_hal_slots,
};

use crate::{MIN_CONTROL_PERIOD_NS, hal_rt_types::SimHalCore};

/// Validated, fixed-slot HAL limits and metadata hydrated from [`WorldReadyMetadata`].
#[derive(Clone, Debug)]
pub struct ValidatedReadyLimits {
    pub period_ns: u64,
    pub body_joint_count: usize,
    pub head_axis_count: usize,
    pub gimbal_present_mask: u8,
    pub robot_root_body_id: usize,
    pub body_limits_rad: [(f32, f32); MAX_BODY_JOINTS],
    pub gimbal_limits_rad: Option<[(f32, f32); MAX_GIMBAL_AXES]>,
    pub gimbal_home_rad: [f32; MAX_GIMBAL_AXES],
}

/// Strictly validates [`WorldReadyMetadata`] and projects plant-ordered gimbal limits/homes
/// onto canonical 3-slot HAL `[yaw, pitch, roll]` indices.
pub fn validate_ready_metadata(ready: &WorldReadyMetadata) -> Result<ValidatedReadyLimits> {
    ensure!(
        ready.period_ns >= MIN_CONTROL_PERIOD_NS,
        "WorldEngine period_ns ({}) must be >= {MIN_CONTROL_PERIOD_NS}",
        ready.period_ns
    );
    ensure!(
        ready.robot_root_body_id >= 1,
        "WorldEngine robot_root_body_id must be >= 1"
    );
    let body_joint_count = ready.body_joint_names.len();
    ensure!(
        (1..=MAX_BODY_JOINTS).contains(&body_joint_count),
        "WorldEngine body_joint_names length ({body_joint_count}) must be in 1..={MAX_BODY_JOINTS}"
    );
    ensure!(
        ready.body_limits_rad.len() == body_joint_count,
        "WorldEngine body_limits_rad length ({}) != body_joint_count ({body_joint_count})",
        ready.body_limits_rad.len()
    );

    let mut body_limits_rad = [(0.0f32, 0.0f32); MAX_BODY_JOINTS];
    for (idx, &(lo, hi)) in ready.body_limits_rad.iter().enumerate() {
        ensure!(
            lo.is_finite() && hi.is_finite() && lo < hi,
            "WorldEngine body_limits_rad[{idx}] invalid: [{lo}, {hi}]"
        );
        body_limits_rad[idx] = (lo as f32, hi as f32);
    }

    let head_axis_count = ready.head_axis_count;
    ensure!(
        head_axis_count <= MAX_GIMBAL_AXES,
        "WorldEngine head_axis_count ({head_axis_count}) exceeds MAX_GIMBAL_AXES"
    );
    ensure!(
        (ready.gimbal_present_mask & !VALID_GIMBAL_AXIS_MASK) == 0,
        "WorldEngine gimbal_present_mask ({:#x}) sets invalid bits",
        ready.gimbal_present_mask
    );
    ensure!(
        ready.gimbal_present_mask.count_ones() as usize == head_axis_count,
        "WorldEngine gimbal_present_mask ({:#x}) popcount disagrees with head_axis_count ({head_axis_count})",
        ready.gimbal_present_mask
    );
    ensure!(
        ready.head_axis_roles.len() == head_axis_count,
        "WorldEngine head_axis_roles length ({}) != head_axis_count ({head_axis_count})",
        ready.head_axis_roles.len()
    );

    let mut gimbal_home_rad = [0.0f32; MAX_GIMBAL_AXES];
    let gimbal_limits_rad = if head_axis_count == 0 {
        None
    } else {
        ensure!(
            ready.gimbal_limits_rad.len() == head_axis_count,
            "WorldEngine gimbal_limits_rad length ({}) != head_axis_count ({head_axis_count})",
            ready.gimbal_limits_rad.len()
        );
        ensure!(
            ready.gimbal_home_rad.len() == head_axis_count,
            "WorldEngine gimbal_home_rad length ({}) != head_axis_count ({head_axis_count})",
            ready.gimbal_home_rad.len()
        );
        let hal_slots = gimbal_plant_to_hal_slots(&ready.head_axis_roles)?;
        let mut limits = [(0.0f32, 0.0f32); MAX_GIMBAL_AXES];
        for (plant_idx, &slot) in hal_slots.iter().enumerate() {
            ensure!(
                (ready.gimbal_present_mask & (1u8 << slot)) != 0,
                "WorldEngine role slot {slot} absent from gimbal_present_mask ({:#x})",
                ready.gimbal_present_mask
            );
            let (lo, hi) = ready.gimbal_limits_rad[plant_idx];
            ensure!(
                lo.is_finite() && hi.is_finite() && lo < hi,
                "WorldEngine gimbal_limits_rad[{plant_idx}] invalid: [{lo}, {hi}]"
            );
            let home = ready.gimbal_home_rad[plant_idx];
            ensure!(
                home.is_finite(),
                "WorldEngine gimbal_home_rad[{plant_idx}] must be finite"
            );
            limits[slot] = (lo as f32, hi as f32);
            gimbal_home_rad[slot] = home as f32;
        }
        Some(limits)
    };

    Ok(ValidatedReadyLimits {
        period_ns: ready.period_ns,
        body_joint_count,
        head_axis_count,
        gimbal_present_mask: ready.gimbal_present_mask,
        robot_root_body_id: ready.robot_root_body_id,
        body_limits_rad,
        gimbal_limits_rad,
        gimbal_home_rad,
    })
}

impl SimHalCore {
    /// Hydrates authoritative topology, limits, and period directly from [`WorldReadyMetadata`].
    pub fn hydrate_from_ready(
        &mut self,
        ready: &WorldReadyMetadata,
    ) -> Result<ValidatedReadyLimits> {
        let valid = validate_ready_metadata(ready)?;
        self.set_period_ns(valid.period_ns);
        self.worker_alive = true;
        self.config.body_joint_count = valid.body_joint_count;
        self.config.gimbal_axis_count = valid.head_axis_count;
        self.config.gimbal_present_mask = valid.gimbal_present_mask;
        self.config.body_limits_rad = Some(valid.body_limits_rad);
        self.config.gimbal_limits_rad = valid.gimbal_limits_rad;
        self.config.gimbal_home_rad = valid.gimbal_home_rad;
        Ok(valid)
    }

    /// Applies an in-process `WorldEngine` snapshot tagged with the current confirmed stop sequences.
    pub fn apply_engine_snapshot(&mut self, snap: &EngineTickSnapshot) {
        let body_seq = self.confirmed_body_stop_seq;
        let gimbal_seq = self.confirmed_gimbal_stop_seq;
        self.apply_engine_snapshot_with_stop_seqs(snap, body_seq, gimbal_seq);
    }

    /// Applies a real MuJoCo 4.0.1 step or disable snapshot tagged with independent
    /// `(applied_body_stop_seq, applied_gimbal_stop_seq)` watermarks.
    pub fn apply_engine_snapshot_with_stop_seqs(
        &mut self,
        snap: &EngineTickSnapshot,
        applied_body_stop_seq: u64,
        applied_gimbal_stop_seq: u64,
    ) {
        self.worker_alive = true;
        self.slot = self.slot.saturating_add(1).max(snap.step);

        let body_expected = self.config.body_expected_mask();
        let mut body_valid = 0u32;
        for i in 0..MAX_BODY_JOINTS {
            let bit = 1u32 << i;
            let axis_allowed = (body_expected & bit) != 0;
            let axis_claimed = (snap.body_valid_mask & bit) != 0;
            let p = snap.body_q[i];
            let v = snap.body_qd[i];
            if axis_allowed && axis_claimed && p.is_finite() && v.is_finite() {
                self.body.position_rad[i] = p;
                self.body.velocity_rad_per_s[i] = v;
                body_valid |= bit;
            } else {
                self.body.velocity_rad_per_s[i] = 0.0;
            }
        }
        self.body.valid_mask = body_valid & body_expected;
        self.body.position_invalid_mask = 0;
        self.body.raw_position_word = [0; MAX_BODY_JOINTS];
        self.body.torque_on_mask = snap.body_torque_mask & body_expected;

        if snap.supply_voltage_mv > 0 {
            self.body.bus_voltage_mv = [snap.supply_voltage_mv; MAX_BODY_JOINTS];
        }

        let gimbal_expected = self.config.gimbal_expected_mask();
        let mut gimbal_valid = 0u8;
        for i in 0..MAX_GIMBAL_AXES {
            let bit = 1u8 << i;
            let axis_allowed = (gimbal_expected & bit) != 0;
            let axis_claimed = (snap.gimbal_valid_mask & bit) != 0;
            let p = snap.gimbal_q[i];
            if axis_allowed && axis_claimed && p.is_finite() {
                self.gimbal.position_rad[i] = p;
                gimbal_valid |= bit;
            }
        }
        self.gimbal.valid_mask = gimbal_valid & gimbal_expected;

        let expected_axes = self.config.expected_axes_mask();
        let confirmed_axes = (self.body.valid_mask & VALID_BODY_JOINT_MASK)
            | (u32::from(self.gimbal.valid_mask) << MAX_BODY_JOINTS);
        let sensor_unconfirmed = (VALID_ALL_AXES_MASK & expected_axes) & !confirmed_axes;

        let gimbal_bits = u32::from(gimbal_expected) << MAX_BODY_JOINTS;
        if applied_body_stop_seq >= self.body_stop_seq && self.body.torque_on_mask == 0 {
            self.stop_unconfirmed_mask &= !body_expected;
            self.confirmed_body_stop_seq = self.confirmed_body_stop_seq.max(applied_body_stop_seq);
        }
        if applied_gimbal_stop_seq >= self.gimbal_stop_seq && snap.gimbal_stopped {
            self.stop_unconfirmed_mask &= !gimbal_bits;
            self.confirmed_gimbal_stop_seq =
                self.confirmed_gimbal_stop_seq.max(applied_gimbal_stop_seq);
        }
        self.guard.unconfirmed_mask = sensor_unconfirmed | self.stop_unconfirmed_mask;

        let sampled_ns = snap.sampled_ns.max(1);
        if self.last_world_epoch != 0 && snap.world_epoch != self.last_world_epoch {
            self.imu_stillness.reset();
        }
        self.last_world_epoch = snap.world_epoch;
        let imu_finite = snap.angular_velocity_rad_s.iter().all(|v| v.is_finite())
            && snap.projected_gravity.iter().all(|v| v.is_finite())
            && snap.orientation_xyzw.iter().all(|v| v.is_finite());
        if imu_finite {
            self.imu.angular_velocity_rad_per_s = snap.angular_velocity_rad_s;
            self.imu.projected_gravity = snap.projected_gravity;
            self.imu.orientation_xyzw = snap.orientation_xyzw;
        }
        self.imu.valid = imu_finite;
        if imu_finite {
            let start_ns = snap
                .imu_sample_start_ns
                .filter(|&ts| ts > 0 && ts <= sampled_ns)
                .unwrap_or(sampled_ns);
            self.imu.sample_start_ns = start_ns;
            self.imu.sample_end_ns = sampled_ns;
            let max_gap_ns = BODY_STILL_MAX_GAP_NS.max(self.max_lease_ns);
            let still_since =
                self.imu_stillness
                    .update_f32(sampled_ns, snap.angular_velocity_rad_s, max_gap_ns);
            self.imu.still_since_ns = if still_since <= sampled_ns {
                still_since
            } else {
                0
            };
        } else {
            self.imu_stillness.reset();
            self.imu.sample_start_ns = 0;
            self.imu.sample_end_ns = 0;
            self.imu.still_since_ns = 0;
        }
        self.body.sample_ns = if self.body.valid_mask != 0 {
            sampled_ns
        } else {
            0
        };
        self.gimbal.sample_ns = if self.gimbal.valid_mask != 0 {
            sampled_ns
        } else {
            0
        };

        if self.output.sent_mask != 0 && self.output.unknown_mask != 0 {
            let confirmed = self.output.sent_mask & self.body.torque_on_mask;
            self.output.verified_mask = confirmed;
            self.output.unknown_mask = self.output.sent_mask & !confirmed;
        } else if self.output.sent_mask == 0 && self.body.torque_on_mask == 0 {
            self.output.verified_mask = 0;
            self.output.unknown_mask = 0;
        }

        self.gimbal.stop_confirmed = self.gimbal.is_stopped()
            && snap.gimbal_stopped
            && (self.stop_unconfirmed_mask & gimbal_bits) == 0
            && self.confirmed_gimbal_stop_seq >= self.gimbal_stop_seq;
        if self.gimbal.stop_confirmed && self.gimbal.cmd_outcome == GimbalCmdOutcome::Pending {
            self.gimbal.cmd_outcome = GimbalCmdOutcome::Completed;
        }
    }

    /// Applies an authoritative MuJoCo pose-reset snapshot with body & gimbal de-energized.
    pub fn apply_engine_reset(&mut self, snap: &EngineTickSnapshot) {
        let body_seq = self.body_stop_seq;
        let gimbal_seq = self.gimbal_stop_seq;
        self.actuation.disarm();
        self.gimbal.run_state = GimbalRunState::Stopped;
        self.gimbal.stop_confirmed = false;
        self.imu_stillness.reset();
        self.apply_engine_snapshot_with_stop_seqs(snap, body_seq, gimbal_seq);
        self.imu_stillness.reset();
        self.imu.still_since_ns = 0;
        self.body.velocity_rad_per_s = [0.0; MAX_BODY_JOINTS];
        self.gimbal.commanded_rad = self.gimbal.position_rad;
    }
}
