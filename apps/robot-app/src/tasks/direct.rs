// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Direct head-gimbal (`Home / Calibrate / Move`), shared gimbal partial-axis target resolution,
//! manual body-joint execution, prepared playback launch (`StartPlayback`), and entry-pose
//! preparation on [`TaskExecutor`] — single source of truth for HTTP, Agent, and Voice.

use http::StatusCode;
use onboard_hardware_sdk::clock::monotonic_ns;
use onboard_robot_control_sdk::{
    ControlRequest, ControlResponse, GimbalCommandKind, GimbalControlSpec, MAX_BODY_JOINTS,
    MAX_GIMBAL_AXES, ManualTarget, MotionMode, MotionPhase, MotionSnapshot,
};
use serde_json::{Value, json};

use crate::{
    http_common::humanize_reason_code,
    motion::{compute_staleness_with_period, resolve_gimbal_axis_rad},
    safety::authority::MotionWritePermit,
};

use super::exec::{BodyMotionArmOutcome, TaskError, TaskExecutor};

/// Shared manual joint PD gain scale bounds enforced across HTTP ingress, Voice schema,
/// Voice executor, and `TaskExecutor::execute_manual_targets`.
pub const MANUAL_GAIN_SCALE_MIN: f32 = 0.0;
pub const MANUAL_GAIN_SCALE_MAX: f32 = 1.0;
pub const MANUAL_GAIN_SCALE_DEFAULT: f32 = 1.0;

const ANGLE_BOUND_TOLERANCE_RAD: f32 = 1e-5;

/// Returns `true` iff `scale` is finite and within `[MANUAL_GAIN_SCALE_MIN, MANUAL_GAIN_SCALE_MAX]`.
pub fn validate_manual_gain_scale(scale: f32) -> bool {
    scale.is_finite() && (MANUAL_GAIN_SCALE_MIN..=MANUAL_GAIN_SCALE_MAX).contains(&scale)
}

impl TaskExecutor {
    /// Authoritative single validator converting partial gimbal degree targets into bounded radians
    /// (shared by HTTP ingress, Agent UDS, and Realtime Voice).
    pub fn validate_gimbal_axes_deg(
        &self,
        partial_axes_deg: [Option<f32>; MAX_GIMBAL_AXES],
    ) -> std::result::Result<([Option<f32>; MAX_GIMBAL_AXES], bool), TaskError> {
        let mut any_provided = false;
        let mut any_missing = false;
        let mut requested_rad = [None; MAX_GIMBAL_AXES];

        for (axis_id, spec) in self.topology.gimbal_axis_slots() {
            let slot = axis_id.slot();
            match partial_axes_deg[slot] {
                Some(deg) => {
                    if !deg.is_finite() {
                        return Err(TaskError::coded(
                            StatusCode::BAD_REQUEST,
                            "invalid_gimbal_target",
                            format!("gimbal {}_deg must be finite", axis_id.as_str()),
                        ));
                    }
                    let rad = deg.to_radians();
                    if !rad.is_finite() {
                        return Err(TaskError::coded(
                            StatusCode::BAD_REQUEST,
                            "invalid_gimbal_target",
                            format!("gimbal {}_deg must be finite", axis_id.as_str()),
                        ));
                    }
                    let bounded = if let (Some(lo), Some(hi)) = (spec.min_rad, spec.max_rad) {
                        if rad < lo - ANGLE_BOUND_TOLERANCE_RAD
                            || rad > hi + ANGLE_BOUND_TOLERANCE_RAD
                        {
                            return Err(TaskError::coded(
                                StatusCode::BAD_REQUEST,
                                "gimbal_target_out_of_limits",
                                format!(
                                    "gimbal {} target {:.3} rad exceeds physical limits [{lo:.3}, {hi:.3}]",
                                    spec.name, rad
                                ),
                            ));
                        }
                        rad.clamp(lo, hi)
                    } else {
                        rad
                    };
                    requested_rad[slot] = Some(bounded);
                    any_provided = true;
                }
                None => {
                    any_missing = true;
                }
            }
        }

        if !any_provided {
            return Err(TaskError::coded(
                StatusCode::BAD_REQUEST,
                "empty_gimbal_targets",
                "gimbal move requires at least one declared axis target",
            ));
        }

        Ok((requested_rad, any_missing))
    }

    /// Authoritative single validator converting body joint degree targets into bounded `(idx, rad)`
    /// pairs against topology limits (shared by Realtime Voice and manual body commands).
    pub fn validate_manual_targets_deg<'a>(
        &self,
        targets_deg: impl IntoIterator<Item = (&'a str, f64)>,
    ) -> std::result::Result<Vec<(usize, f32)>, TaskError> {
        let mut validated = Vec::new();
        for (joint_name, deg_f64) in targets_deg {
            let Some(idx) = self.topology.resolve_body_joint_index(joint_name) else {
                return Err(TaskError::coded(
                    StatusCode::BAD_REQUEST,
                    "unknown_joint",
                    format!("unknown or non-body joint '{joint_name}'"),
                ));
            };
            if !deg_f64.is_finite() {
                return Err(TaskError::coded(
                    StatusCode::BAD_REQUEST,
                    "invalid_joint_target",
                    format!("joint '{joint_name}' target must be finite"),
                ));
            }
            let rad = (deg_f64 as f32).to_radians();
            if !rad.is_finite() {
                return Err(TaskError::coded(
                    StatusCode::BAD_REQUEST,
                    "invalid_joint_target",
                    format!("joint '{joint_name}' target must be finite"),
                ));
            }
            let bounded = if let Some(lim) = self.topology.body_joint_limit(idx) {
                if rad < lim.min_rad - ANGLE_BOUND_TOLERANCE_RAD
                    || rad > lim.max_rad + ANGLE_BOUND_TOLERANCE_RAD
                {
                    return Err(TaskError::coded(
                        StatusCode::BAD_REQUEST,
                        "joint_target_out_of_limits",
                        format!(
                            "joint '{joint_name}' target {rad:.3} rad exceeds physical limits [{:.3}, {:.3}]",
                            lim.min_rad, lim.max_rad
                        ),
                    ));
                }
                rad.clamp(lim.min_rad, lim.max_rad)
            } else {
                rad
            };
            validated.push((idx, bounded));
        }
        if validated.is_empty() {
            return Err(TaskError::coded(
                StatusCode::BAD_REQUEST,
                "empty_motor_targets",
                "manual move requires at least one body joint target",
            ));
        }
        Ok(validated)
    }

    /// Shared gimbal partial-axis resolver using [`resolve_gimbal_axis_rad`] across HTTP,
    /// Agent, and Voice. Converts provided degree targets to bounded radians and fills any
    /// omitted declared axes strictly from fresh live telemetry, failing closed if telemetry
    /// is stale or an omitted axis has no honest position.
    pub fn resolve_gimbal_target_rad(
        &self,
        partial_axes_deg: [Option<f32>; MAX_GIMBAL_AXES],
        snap_opt: Option<&MotionSnapshot>,
    ) -> std::result::Result<[f32; MAX_GIMBAL_AXES], TaskError> {
        let (requested_rad, any_missing) = self.validate_gimbal_axes_deg(partial_axes_deg)?;

        let mut base = [None; MAX_GIMBAL_AXES];
        if any_missing {
            let owned_snap;
            let snap = match snap_opt {
                Some(s) => s,
                None => {
                    owned_snap = self.sampler.refresh();
                    let Some(ref s) = owned_snap else {
                        return Err(TaskError::coded(
                            StatusCode::SERVICE_UNAVAILABLE,
                            "core_unavailable",
                            "robot-core unavailable",
                        ));
                    };
                    s
                }
            };
            let period_ns = self
                .sampler
                .effective_control_period_ns(self.topology.control_hz);
            if compute_staleness_with_period(period_ns, snap, monotonic_ns()).1 {
                return Err(TaskError::coded(
                    StatusCode::BAD_REQUEST,
                    "gimbal_telemetry_stale",
                    "gimbal telemetry is stale; specify all declared axes explicitly",
                ));
            }
            for (axis_id, _) in self.topology.gimbal_axis_slots() {
                let slot = axis_id.slot();
                base[slot] = resolve_gimbal_axis_rad(snap, slot);
            }
        }

        self.resolve_gimbal_rad_step(requested_rad, &mut base)
    }

    /// Resolves one already-validated `[Option<f32>; MAX_GIMBAL_AXES]` radian step against a
    /// mutable carry-forward `base` vector (used by single moves and multi-step Voice sequences).
    pub fn resolve_gimbal_rad_step(
        &self,
        step_rad: [Option<f32>; MAX_GIMBAL_AXES],
        base: &mut [Option<f32>; MAX_GIMBAL_AXES],
    ) -> std::result::Result<[f32; MAX_GIMBAL_AXES], TaskError> {
        let mut target_rad = [0.0f32; MAX_GIMBAL_AXES];
        for (axis_id, spec) in self.topology.gimbal_axis_slots() {
            let slot = axis_id.slot();
            if let Some(val) = step_rad[slot] {
                target_rad[slot] = val;
                base[slot] = Some(val);
            } else if let Some(cur) = base[slot] {
                target_rad[slot] = cur;
            } else {
                return Err(TaskError::coded(
                    StatusCode::BAD_REQUEST,
                    "unknown_unmentioned_gimbal_axis",
                    format!(
                        "gimbal move omitted '{}' ({}) and no fresh position is available; specify all declared axes explicitly",
                        axis_id.as_str(),
                        spec.name
                    ),
                ));
            }
        }
        if let Err(msg) = self.topology.check_gimbal_target(target_rad) {
            return Err(TaskError::coded(
                StatusCode::BAD_REQUEST,
                "gimbal_target_out_of_limits",
                msg,
            ));
        }
        Ok(target_rad)
    }

    /// Executes a guarded ordinary head gimbal command (`Home / Calibrate / Move`) against
    /// `robot-core` verified against `permit`. Stops must route through
    /// [`Self::execute_gimbal_stop_transaction`] / [`Self::execute_operator_gimbal_stop`].
    pub fn execute_gimbal_command(
        &self,
        cmd: GimbalCommandKind,
        target_rad: [f32; MAX_GIMBAL_AXES],
        expected_gimbal_generation: Option<u64>,
        permit: &MotionWritePermit,
    ) -> std::result::Result<ControlResponse, TaskError> {
        if cmd == GimbalCommandKind::Stop {
            return Err(TaskError::coded(
                StatusCode::BAD_REQUEST,
                "invalid_gimbal_cmd",
                "gimbal stop must use the safety stop transaction",
            ));
        }
        self.preflight_motion(Some(permit))?;
        if cmd == GimbalCommandKind::Move
            && let Err(msg) = self.topology.check_gimbal_target(target_rad)
        {
            return Err(TaskError::coded(
                StatusCode::BAD_REQUEST,
                "gimbal_target_out_of_limits",
                msg,
            ));
        }

        // Hot path for continuous `Move` sliders uses cached snapshot when available.
        let snap = if cmd == GimbalCommandKind::Move {
            self.sampler.cached().or_else(|| self.sampler.refresh())
        } else {
            self.sampler.refresh()
        };

        let Some(ref s) = snap else {
            return Err(TaskError::coded(
                StatusCode::SERVICE_UNAVAILABLE,
                "core_unavailable",
                "robot-core unavailable",
            ));
        };
        if s.boot_id == 0 {
            return Err(TaskError::coded(
                StatusCode::CONFLICT,
                "core_boot_id_missing",
                "robot-core snapshot is missing a valid boot_id",
            ));
        }
        let platform_info = self.sampler.platform_info_for(s.boot_id);
        if let Err(msg) = self.topology.verify_core_binding(s, platform_info.as_ref()) {
            return Err(TaskError::coded(
                StatusCode::CONFLICT,
                "topology_binding_mismatch",
                msg,
            ));
        }
        let same_gen = expected_gimbal_generation.is_none_or(|g| g == s.gimbal_generation);
        if cmd == GimbalCommandKind::Move && same_gen && s.gimbal_stopped() {
            return Err(TaskError::coded(
                StatusCode::CONFLICT,
                "gimbal_stopped",
                "gimbal is not ready to move; home the gimbal first",
            ));
        }

        let expected_boot_id = s.boot_id;
        let gimbal_gen = expected_gimbal_generation.unwrap_or(s.gimbal_generation);
        let seq = self.next_seq();
        let resp = self
            .call_guarded_ordinary(
                permit,
                None,
                expected_boot_id,
                true,
                || Ok(()),
                |fence| {
                    ControlRequest::GimbalControl(GimbalControlSpec {
                        expected_boot_id,
                        expected_gimbal_generation: gimbal_gen,
                        sequence: seq,
                        cmd,
                        target_rad,
                    })
                    .fenced(fence)
                },
            )
            .map_err(|e| TaskError::from_core_call(&e))?;

        // Keep continuous Move at 1 RPC on success; refresh on transitions or Reject.
        let should_refresh = cmd != GimbalCommandKind::Move
            || !matches!(resp, ControlResponse::GimbalAccepted { .. });
        if should_refresh {
            let _ = self.sampler.refresh();
        }
        Ok(resp)
    }

    /// Executes pre-validated single- or multi-joint manual body positioning directly against
    /// `robot-core` with 1-RPC hot path, topology binding, physical limit checks, send-lock
    /// permit guarding, and `body_launch_epoch` CAS.
    pub fn execute_manual_targets(
        &self,
        targets: &[(usize, f32)],
        kp_scale: f32,
        kd_scale: f32,
        permit: &MotionWritePermit,
    ) -> std::result::Result<Value, TaskError> {
        self.execute_manual_targets_inner(
            targets,
            kp_scale,
            kd_scale,
            None,
            Some(permit),
            None::<fn() -> std::result::Result<MotionWritePermit, (&'static str, String)>>,
        )
    }

    /// HTTP operator entrypoint for manual targets: preserves the 0-`GetSnapshot` 1-RPC
    /// `UpdateManual` hot path when already in `Manual + Active`, and fences against concurrent
    /// `Release`/`Stop`/E-Stop via `ingress_stop_epoch` captured at HTTP ingress (P0-06).
    pub fn execute_manual_targets_for_operator<F>(
        &self,
        targets: &[(usize, f32)],
        kp_scale: f32,
        kd_scale: f32,
        ingress_stop_epoch: u64,
        claim_permit: F,
    ) -> std::result::Result<Value, TaskError>
    where
        F: FnOnce() -> std::result::Result<MotionWritePermit, (&'static str, String)>,
    {
        self.execute_manual_targets_inner(
            targets,
            kp_scale,
            kd_scale,
            Some(ingress_stop_epoch),
            None,
            Some(claim_permit),
        )
    }

    fn execute_manual_targets_inner<F>(
        &self,
        targets: &[(usize, f32)],
        kp_scale: f32,
        kd_scale: f32,
        ingress_stop_epoch: Option<u64>,
        existing_permit: Option<&MotionWritePermit>,
        mut claim_permit: Option<F>,
    ) -> std::result::Result<Value, TaskError>
    where
        F: FnOnce() -> std::result::Result<MotionWritePermit, (&'static str, String)>,
    {
        let check_ingress_stop = || -> std::result::Result<(), TaskError> {
            if let Some(ep) = ingress_stop_epoch
                && self.authority.capture_body_stop_epoch() != ep
            {
                return Err(TaskError::coded(
                    StatusCode::CONFLICT,
                    "superseded_by_stop_or_release",
                    humanize_reason_code("superseded_by_stop_or_release"),
                ));
            }
            Ok(())
        };
        check_ingress_stop()?;
        self.preflight_motion(existing_permit)?;
        if !validate_manual_gain_scale(kp_scale) || !validate_manual_gain_scale(kd_scale) {
            return Err(TaskError::coded(
                StatusCode::BAD_REQUEST,
                "invalid_gain_scale",
                format!(
                    "kp_scale and kd_scale must be finite within [{MANUAL_GAIN_SCALE_MIN}, {MANUAL_GAIN_SCALE_MAX}]"
                ),
            ));
        }
        if targets.is_empty() {
            return Err(TaskError::coded(
                StatusCode::BAD_REQUEST,
                "empty_manual_targets",
                "manual move requires at least one body joint target",
            ));
        }
        for &(idx, rad) in targets {
            if let Err(msg) = self.topology.check_body_joint_target(idx, rad) {
                return Err(TaskError::coded(
                    StatusCode::BAD_REQUEST,
                    "joint_target_out_of_limits",
                    msg,
                ));
            }
        }
        let mut owned_permit: Option<MotionWritePermit> = None;
        let resolve_permit = |owned: &mut Option<MotionWritePermit>,
                              claim: &mut Option<F>|
         -> std::result::Result<(), TaskError> {
            if existing_permit.is_some() || owned.is_some() {
                return Ok(());
            }
            if let Some(f) = claim.take() {
                let p = f().map_err(|(code, message)| {
                    TaskError::coded(StatusCode::SERVICE_UNAVAILABLE, code, message)
                })?;
                *owned = Some(p);
            }
            Ok(())
        };

        let _ = self.cancel_simulation_test();

        let build_target = |base: [f32; MAX_BODY_JOINTS]| {
            let mut positions = base;
            let mut mask = 0u32;
            for &(idx, rad) in targets {
                if idx < MAX_BODY_JOINTS {
                    mask |= 1u32 << idx;
                    positions[idx] = rad;
                }
            }
            ManualTarget {
                joint_mask: mask,
                target_rad: positions,
                kp_scale: [kp_scale; MAX_BODY_JOINTS],
                kd_scale: [kd_scale; MAX_BODY_JOINTS],
            }
        };

        // 1-RPC hot path when already in active Manual mode without pending takeover.
        if let Some(cached) = self.sampler.cached()
            && cached.mode == MotionMode::Manual
            && cached.phase == MotionPhase::Active
            && (existing_permit.is_some() || self.authority.status().owner == "operator")
        {
            let info = self.sampler.platform_info_for(cached.boot_id);
            if let Err(msg) = self.topology.verify_core_binding(&cached, info.as_ref()) {
                return Err(TaskError::coded(
                    StatusCode::CONFLICT,
                    "topology_binding_mismatch",
                    msg,
                ));
            }
            resolve_permit(&mut owned_permit, &mut claim_permit)?;
            let permit = existing_permit
                .or(owned_permit.as_ref())
                .expect("manual permit resolved");
            // P0-06: Stale UpdateManual returns 409 Conflict immediately; NEVER falls through to StartManual.
            return self.try_update_manual(
                cached.boot_id,
                cached.generation,
                build_target(cached.joint_position_rad),
                ingress_stop_epoch,
                permit,
            );
        }

        // P1-11: Claim operator permit (TakeAuthority) FIRST, then freeze StartIntent CAS
        // with post-takeover generation (without an extra cold GetSnapshot RPC).
        check_ingress_stop()?;
        if owned_permit.is_none() && existing_permit.is_none() {
            resolve_permit(&mut owned_permit, &mut claim_permit)?;
        }
        check_ingress_stop()?;
        let prepared = self.prepare_body_start_context()?;
        check_ingress_stop()?;
        if let Some(p) = owned_permit.as_mut()
            && let Err(reason) = self
                .authority
                .sync_operator_permit_core_fence(p, prepared.snap.boot_id)
        {
            return Err(TaskError::coded(
                StatusCode::CONFLICT,
                reason,
                humanize_reason_code(reason),
            ));
        }
        let permit = existing_permit
            .or(owned_permit.as_ref())
            .expect("manual permit resolved");

        if prepared.snap.mode == MotionMode::Manual && prepared.snap.phase == MotionPhase::Active {
            let res = self.try_update_manual(
                prepared.snap.boot_id,
                prepared.snap.generation,
                build_target(prepared.snap.joint_position_rad),
                ingress_stop_epoch,
                permit,
            )?;
            let _ = self.sampler.refresh();
            return Ok(res);
        }

        let intent = prepared.intent;
        let target = build_target(prepared.snap.joint_position_rad);
        let generation = self.submit_direct_body_start_fenced(
            "manual motion start",
            prepared.launch_epoch,
            ingress_stop_epoch,
            prepared.snap.boot_id,
            permit,
            move |fence| {
                ControlRequest::StartManual {
                    intent,
                    target: target.clone(),
                }
                .fenced(fence)
            },
        )?;
        Ok(json!({
            "ok": true,
            "generation": generation,
        }))
    }

    /// Starts a previously prepared playback handle through the unified body-start pipeline,
    /// enforcing `(expected_boot_id, handle_id, expected_trajectory_digest)` identity binding (P0-07).
    pub fn execute_start_playback(
        &self,
        expected_boot_id: u128,
        handle_id: u64,
        expected_trajectory_digest: String,
        permit: &MotionWritePermit,
    ) -> std::result::Result<u64, TaskError> {
        if expected_boot_id == 0 || expected_trajectory_digest.len() != 64 {
            return Err(TaskError::coded(
                StatusCode::BAD_REQUEST,
                "invalid_playback_identity",
                "start-playback requires valid boot_id and 64-hex trajectory_digest",
            ));
        }
        self.preflight_motion(Some(permit))?;
        let _ = self.cancel_simulation_test();
        let prepared = self.prepare_body_start_context()?;
        if prepared.snap.boot_id != expected_boot_id {
            return Err(TaskError::coded(
                StatusCode::CONFLICT,
                "core_boot_or_topology_changed",
                "robot-core restarted since playback handle was prepared; prepare playback again",
            ));
        }
        let intent = prepared.intent;
        self.submit_direct_body_start(
            "playback start",
            prepared.launch_epoch,
            prepared.snap.boot_id,
            permit,
            move |fence| {
                ControlRequest::StartPlayback {
                    intent,
                    handle_id,
                    expected_trajectory_digest: expected_trajectory_digest.clone(),
                }
                .fenced(fence)
            },
        )
    }

    pub(super) fn submit_direct_body_start(
        &self,
        label: &str,
        launch_epoch: u64,
        expected_boot_id: u128,
        permit: &MotionWritePermit,
        build_req: impl Fn(u64) -> ControlRequest,
    ) -> std::result::Result<u64, TaskError> {
        self.submit_direct_body_start_fenced(
            label,
            launch_epoch,
            None,
            expected_boot_id,
            permit,
            build_req,
        )
    }

    fn submit_direct_body_start_fenced(
        &self,
        label: &str,
        launch_epoch: u64,
        ingress_stop_epoch: Option<u64>,
        expected_boot_id: u128,
        permit: &MotionWritePermit,
        build_req: impl Fn(u64) -> ControlRequest,
    ) -> std::result::Result<u64, TaskError> {
        let resp = self
            .call_guarded_ordinary(
                permit,
                Some(launch_epoch),
                expected_boot_id,
                false,
                || {
                    if let Some(ep) = ingress_stop_epoch
                        && self.authority.capture_body_stop_epoch() != ep
                    {
                        return Err("superseded_by_stop_or_release");
                    }
                    Ok(())
                },
                build_req,
            )
            .map_err(|e| TaskError::from_core_call(&e))?;

        match resp {
            ControlResponse::Accepted { generation } => {
                if let BodyMotionArmOutcome::SupersededAfterAccept { compensation, .. } =
                    self.arm_or_compensate_body_motion(launch_epoch, generation, permit)
                {
                    if compensation.is_unknown() {
                        return Err(TaskError::coded(
                            StatusCode::GATEWAY_TIMEOUT,
                            "superseded_compensation_indeterminate",
                            compensation.error_message().unwrap_or_else(|| {
                                "compensating release outcome indeterminate".into()
                            }),
                        ));
                    }
                    return Err(TaskError::coded(
                        StatusCode::CONFLICT,
                        "superseded_during_launch",
                        humanize_reason_code("superseded_during_launch"),
                    ));
                }
                let _ = self.sampler.refresh();
                Ok(generation)
            }
            ControlResponse::Rejected { code, message, .. } => {
                let _ = self.sampler.refresh();
                Err(TaskError::CoreRejected { code, message })
            }
            _ => Err(TaskError::coded(
                StatusCode::BAD_GATEWAY,
                "unexpected_core_reply",
                format!("unexpected reply from robot-core for {label}"),
            )),
        }
    }

    fn try_update_manual(
        &self,
        expected_boot_id: u128,
        generation: u64,
        target: ManualTarget,
        ingress_stop_epoch: Option<u64>,
        permit: &MotionWritePermit,
    ) -> std::result::Result<Value, TaskError> {
        let seq = self.next_seq();
        let resp = self
            .call_guarded_ordinary(
                permit,
                None,
                expected_boot_id,
                false,
                || {
                    if let Some(ep) = ingress_stop_epoch
                        && self.authority.capture_body_stop_epoch() != ep
                    {
                        return Err("superseded_by_stop_or_release");
                    }
                    Ok(())
                },
                |fence| {
                    ControlRequest::UpdateManual {
                        expected_boot_id,
                        generation,
                        sequence: seq,
                        target: target.clone(),
                    }
                    .fenced(fence)
                },
            )
            .map_err(|e| TaskError::from_core_call(&e))?;
        match resp {
            ControlResponse::Accepted { generation } => Ok(json!({
                "ok": true,
                "generation": generation,
            })),
            ControlResponse::Rejected { code, message, .. } => {
                let _ = self.sampler.refresh();
                Err(TaskError::CoreRejected { code, message })
            }
            _ => Err(TaskError::coded(
                StatusCode::BAD_GATEWAY,
                "unexpected_core_reply",
                "unexpected reply from robot-core for manual motion update",
            )),
        }
    }
}
