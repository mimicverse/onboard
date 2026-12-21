// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Smoothstep entry-pose trajectory builder for `TaskExecutor::execute_prepare_policy_pose`.

use http::StatusCode;
use onboard_robot_control_sdk::{
    ControlRequest, ControlResponse, MAX_BODY_JOINTS, MAX_PLAYBACK_WAYPOINTS, PlatformInfo,
    PlaybackWaypoint,
};
use serde_json::{Value, json};

use crate::safety::authority::MotionWritePermit;

use super::exec::{TaskError, TaskExecutor};

/// Pure Smoothstep trajectory generator (`p^2 * (3 - 2p)`, minimum 3.0s or peak joint rate
/// `<= 0.5 rad/s`), zero hardcoded joint names or indices.
fn build_smoothstep_prepare_waypoints(
    info: &PlatformInfo,
    topo_limits: &[Option<crate::ports::JointLimit>],
    active_mask: u32,
    measured_rad: &[f32; MAX_BODY_JOINTS],
    goal_rad: &[f32; MAX_BODY_JOINTS],
) -> std::result::Result<(Vec<PlaybackWaypoint>, u32, f64), TaskError> {
    const START_LIMIT_TOLERANCE_RAD: f32 = 0.05;
    const MIN_PREPARE_DURATION_S: f64 = 3.0;
    const MAX_PREPARE_PEAK_RAD_S: f64 = 0.5;
    const NEAR_GOAL_EPS_RAD: f64 = 1e-3;
    const NEAR_GOAL_DURATION_S: f64 = 0.2;

    let mut start = [0.0f32; MAX_BODY_JOINTS];
    let mut goal = [0.0f32; MAX_BODY_JOINTS];
    let mut max_disp = 0.0f64;

    for i in 0..MAX_BODY_JOINTS {
        if (active_mask & (1u32 << i)) == 0 {
            continue;
        }
        let joint_entry = info
            .body_joints
            .iter()
            .find(|j| usize::from(j.assembly_index) == i);
        let joint_label =
            joint_entry.map_or_else(|| format!("body joint #{i}"), |j| j.name.clone());
        let raw_start = measured_rad[i];
        let raw_goal = goal_rad[i];
        if !raw_start.is_finite() || !raw_goal.is_finite() {
            return Err(TaskError::Status(
                StatusCode::CONFLICT,
                format!("non-finite position on {joint_label}"),
            ));
        }
        let limits = joint_entry
            .and_then(|j| Some((j.min_rad? as f32, j.max_rad? as f32)))
            .or_else(|| {
                topo_limits
                    .get(i)
                    .and_then(|opt| opt.map(|l| (l.min_rad, l.max_rad)))
            });
        let clamped_start = if let Some((lo, hi)) = limits {
            let lo_deg = f64::from(lo).to_degrees();
            let hi_deg = f64::from(hi).to_degrees();
            if raw_goal < lo || raw_goal > hi {
                return Err(TaskError::Status(
                    StatusCode::UNPROCESSABLE_ENTITY,
                    format!(
                        "policy entry target {:.1} deg on {joint_label} exceeds physical limits [{lo_deg:.1}, {hi_deg:.1}] deg",
                        f64::from(raw_goal).to_degrees(),
                    ),
                ));
            }
            if raw_start < lo - START_LIMIT_TOLERANCE_RAD
                || raw_start > hi + START_LIMIT_TOLERANCE_RAD
            {
                return Err(TaskError::Status(
                    StatusCode::CONFLICT,
                    format!(
                        "measured position {:.1} deg on {joint_label} exceeds physical limits [{lo_deg:.1}, {hi_deg:.1}] deg",
                        f64::from(raw_start).to_degrees(),
                    ),
                ));
            }
            raw_start.clamp(lo, hi)
        } else {
            raw_start
        };
        start[i] = clamped_start;
        goal[i] = raw_goal;
        max_disp = max_disp.max((f64::from(raw_goal) - f64::from(clamped_start)).abs());
    }

    let period_ms = (info.control_period_ns / 1_000_000).clamp(1, 1_000) as u32;
    let duration_s = if max_disp <= NEAR_GOAL_EPS_RAD {
        NEAR_GOAL_DURATION_S
    } else {
        (1.5 * max_disp / MAX_PREPARE_PEAK_RAD_S).max(MIN_PREPARE_DURATION_S)
    };
    let steps = (((duration_s * 1000.0) / f64::from(period_ms))
        .ceil()
        .max(1.0) as usize)
        .min(MAX_PLAYBACK_WAYPOINTS - 1);
    let duration_ms = (steps as u32).saturating_mul(period_ms);

    let mut waypoints = Vec::with_capacity(steps + 1);
    for k in 0..=steps {
        let p = (k as f64) / (steps as f64);
        let alpha = p * p * (3.0 - 2.0 * p);
        let mut positions_rad = [0.0f32; MAX_BODY_JOINTS];
        for i in 0..MAX_BODY_JOINTS {
            if (active_mask & (1u32 << i)) == 0 {
                continue;
            }
            positions_rad[i] = if k == 0 {
                start[i]
            } else if k == steps {
                goal[i]
            } else {
                (f64::from(start[i]) + (f64::from(goal[i]) - f64::from(start[i])) * alpha) as f32
            };
        }
        waypoints.push(PlaybackWaypoint {
            elapsed_ms: (k as u32).saturating_mul(period_ms),
            joint_mask: active_mask,
            positions_rad,
        });
    }
    Ok((waypoints, duration_ms, max_disp))
}

impl TaskExecutor {
    /// Smoothly ramps all active body joints from live measured encoder positions to a preloaded
    /// policy's SSOT `entry_joint_positions_rad` verified against `permit`.
    pub fn execute_prepare_policy_pose(
        &self,
        skill_id: &str,
        permit: &MotionWritePermit,
    ) -> std::result::Result<Value, TaskError> {
        let skill_id = skill_id.trim();
        if skill_id.is_empty() {
            return Err(TaskError::coded(
                StatusCode::BAD_REQUEST,
                "missing_skill_id",
                "missing skill_id",
            ));
        }
        self.preflight_motion(Some(permit))?;
        let _ = self.cancel_simulation_test();

        let prepared = self.prepare_body_start_context()?;
        let Some(info) = prepared.platform_info else {
            return Err(TaskError::coded(
                StatusCode::SERVICE_UNAVAILABLE,
                "platform_info_unavailable",
                "platform metadata unavailable from robot-core",
            ));
        };
        let Some(policy) = info.policies.iter().find(|p| p.policy_id == skill_id) else {
            return Err(TaskError::coded(
                StatusCode::NOT_FOUND,
                "policy_not_found",
                format!("unknown preloaded policy '{skill_id}'"),
            ));
        };
        let Some(goal_rad) = policy.entry_joint_positions_rad else {
            return Err(TaskError::coded(
                StatusCode::UNPROCESSABLE_ENTITY,
                "missing_entry_pose",
                format!("policy '{skill_id}' does not declare an entry pose"),
            ));
        };
        let active_mask = policy.active_mask;
        if active_mask == 0 {
            return Err(TaskError::coded(
                StatusCode::UNPROCESSABLE_ENTITY,
                "empty_active_mask",
                format!("policy '{skill_id}' has an empty active joint mask"),
            ));
        }
        if (prepared.snap.joint_valid_mask & active_mask) != active_mask {
            return Err(TaskError::coded(
                StatusCode::CONFLICT,
                "joint_feedback_incomplete",
                "active body joint encoders must be valid before preparing pose",
            ));
        }

        let (waypoints, duration_ms, max_disp_rad) = build_smoothstep_prepare_waypoints(
            &info,
            &self.topology.body_limits,
            active_mask,
            &prepared.snap.joint_position_rad,
            &goal_rad,
        )?;

        let release = prepared.release;
        let expected_boot_id = prepared.snap.boot_id;
        let launch_epoch = prepared.launch_epoch;
        // Match the policy's declared operating stiffness (`default_kp_scale`, `default_kd_scale`)
        // so entering the skill has zero stiffness step at Tick 0.
        let prepare_kp_scale = policy.default_kp_scale;
        let kp_scale = Some(prepare_kp_scale);
        let kd_scale = Some(policy.default_kd_scale);
        let prep_resp = self
            .call_guarded_ordinary(
                permit,
                Some(launch_epoch),
                expected_boot_id,
                false,
                || Ok(()),
                |fence| {
                    ControlRequest::PreparePlayback {
                        platform_digest: release.platform_digest,
                        approval_digest: release.approval_digest,
                        catalog_generation: release.catalog_generation,
                        waypoints: waypoints.clone(),
                        kp_scale,
                        kd_scale,
                    }
                    .fenced(fence)
                },
            )
            .map_err(|e| TaskError::from_core_call(&e))?;

        let (prep_boot_id, handle_id, waypoint_count, trajectory_digest) = match prep_resp {
            ControlResponse::PlaybackPrepared {
                boot_id,
                handle_id,
                waypoint_count,
                trajectory_digest,
            } => (boot_id, handle_id, waypoint_count, trajectory_digest),
            ControlResponse::Rejected { code, message, .. } => {
                let _ = self.sampler.refresh();
                return Err(TaskError::CoreRejected { code, message });
            }
            _ => {
                return Err(TaskError::coded(
                    StatusCode::BAD_GATEWAY,
                    "unexpected_core_reply",
                    "unexpected reply from robot-core for playback preparation",
                ));
            }
        };
        if prep_boot_id != expected_boot_id {
            return Err(TaskError::coded(
                StatusCode::CONFLICT,
                "core_boot_or_topology_changed",
                "robot-core restarted during pose preparation",
            ));
        }

        let intent = prepared.intent;
        let expected_digest = trajectory_digest.clone();
        let generation = self.submit_direct_body_start(
            "playback start",
            launch_epoch,
            expected_boot_id,
            permit,
            move |fence| {
                ControlRequest::StartPlayback {
                    intent,
                    handle_id,
                    expected_trajectory_digest: expected_digest.clone(),
                }
                .fenced(fence)
            },
        )?;
        Ok(json!({
            "ok": true,
            "skill_id": skill_id,
            "generation": generation,
            "boot_id": format!("{prep_boot_id:032x}"),
            "handle_id": handle_id,
            "trajectory_digest": trajectory_digest,
            "waypoint_count": waypoint_count,
            "duration_ms": duration_ms,
            "max_displacement_rad": max_disp_rad,
            "kp_scale": prepare_kp_scale,
            "kd_scale": policy.default_kd_scale,
        }))
    }
}
