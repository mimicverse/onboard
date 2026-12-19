// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Zero-allocation continuous body-stillness onset tracker (`BodyObservation.still_since_ns`)
//! achieving 100% sim/real parity with real-hardware HAL daemons.

/// Continuous body-stillness angular-rate threshold (`~2.0 deg/s`), matching real-hardware HAL daemons.
pub const BODY_STILL_RATE_RADPS: f64 = 0.035;
const BODY_STILL_RATE_SQ_F64: f64 = BODY_STILL_RATE_RADPS * BODY_STILL_RATE_RADPS;
const BODY_STILL_RATE_F32_AS_F64: f64 = (BODY_STILL_RATE_RADPS as f32) as f64;
const BODY_STILL_RATE_SQ_F32: f64 = BODY_STILL_RATE_F32_AS_F64 * BODY_STILL_RATE_F32_AS_F64;

/// Default maximum continuous stillness sample gap (`250 ms`), matching real-hardware HAL daemons.
pub const BODY_STILL_MAX_GAP_NS: u64 = 250_000_000;

/// Zero-allocation stack tracker computing continuous body-stillness onset (`still_since_ns`).
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct BodyStillnessTracker {
    still_since_ns: u64,
    last_sample_ns: u64,
}

impl BodyStillnessTracker {
    /// Clears stillness state (used on `reset_pose`, non-still motion, or invalid IMU).
    pub const fn reset(&mut self) {
        self.still_since_ns = 0;
        self.last_sample_ns = 0;
    }

    /// Updates continuous stillness from a body-frame angular velocity vector (`rad/s`, `f64`).
    pub fn update(
        &mut self,
        sample_end_ns: u64,
        angular_body: [f64; 3],
        maximum_gap_ns: u64,
    ) -> u64 {
        self.update_with_limit_sq(
            sample_end_ns,
            angular_body,
            BODY_STILL_RATE_SQ_F64,
            maximum_gap_ns,
        )
    }

    /// Updates continuous stillness from a wire-precision body-frame angular velocity vector (`f32`).
    pub fn update_f32(
        &mut self,
        sample_end_ns: u64,
        angular_body: [f32; 3],
        maximum_gap_ns: u64,
    ) -> u64 {
        self.update_with_limit_sq(
            sample_end_ns,
            [
                f64::from(angular_body[0]),
                f64::from(angular_body[1]),
                f64::from(angular_body[2]),
            ],
            BODY_STILL_RATE_SQ_F32,
            maximum_gap_ns,
        )
    }

    fn update_with_limit_sq(
        &mut self,
        sample_end_ns: u64,
        angular_body: [f64; 3],
        limit_sq: f64,
        maximum_gap_ns: u64,
    ) -> u64 {
        if sample_end_ns == 0 || !angular_body.iter().all(|v| v.is_finite()) {
            self.reset();
            return 0;
        }
        let speed_sq = angular_body[0] * angular_body[0]
            + angular_body[1] * angular_body[1]
            + angular_body[2] * angular_body[2];
        if !speed_sq.is_finite() || speed_sq > limit_sq {
            self.reset();
            return 0;
        }
        let continuous = self.still_since_ns > 0
            && sample_end_ns >= self.last_sample_ns
            && sample_end_ns - self.last_sample_ns <= maximum_gap_ns;
        if !continuous {
            self.still_since_ns = sample_end_ns;
        }
        self.last_sample_ns = sample_end_ns;
        self.still_since_ns
    }
}
