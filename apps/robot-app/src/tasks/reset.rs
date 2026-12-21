// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Layer-3 safe torque-off + pose-reset orchestration on [`TaskExecutor`], sharing
//! [`TaskExecutor::wait_for_deenergize`] and freezing indeterminate domains.

use http::StatusCode;
use onboard_robot_control_sdk::{
    ControlErrorCode, ControlRequest, ControlResponse, GimbalCommandKind, GimbalControlSpec,
    MAX_GIMBAL_AXES,
};
use serde_json::{Value, json};

use crate::{
    http_common::{READ_ONLY_ERROR, humanize_reason_code},
    safety::authority::{MotionDomain, MotionWritePermit},
};

use super::exec::TaskExecutor;

impl TaskExecutor {
    /// Shared Layer 3 safe torque-off + pose reset orchestration verified uniformly against
    /// a typed [`MotionWritePermit`], freezing indeterminate domains.
    pub fn execute_pose_reset(
        &self,
        preset_id: &str,
        permit: &MotionWritePermit,
    ) -> std::result::Result<Value, (StatusCode, Value)> {
        if self.read_only {
            return Err((
                StatusCode::FORBIDDEN,
                json!({
                    "ok": false,
                    "code": "read_only_mode",
                    "error": READ_ONLY_ERROR,
                }),
            ));
        }
        let check_ready = |context: &str| -> std::result::Result<u64, (StatusCode, Value)> {
            let gate = self.estop.motion_gate();
            if !gate.is_ready() {
                return Err((
                    StatusCode::CONFLICT,
                    json!({
                        "ok": false,
                        "code": gate.as_code(),
                        "motion_gate": gate,
                        "error": gate.as_reason(),
                    }),
                ));
            }
            match self.authority.verify_and_resolve_fence(permit) {
                Ok(fence) => Ok(fence),
                Err(reason) => Err((
                    StatusCode::CONFLICT,
                    json!({
                        "ok": false,
                        "code": reason,
                        "error": format!("{context}: {}", humanize_reason_code(reason)),
                    }),
                )),
            }
        };
        let _ = check_ready("pose reset superseded before execution")?;
        let trimmed = preset_id.trim();

        let mut on_before_reset = || -> std::result::Result<(), (StatusCode, Value)> {
            let fence = check_ready("pose reset superseded before de-energizing")?;
            let _ = self.cancel_simulation_test();
            let _ = self.authority.fence_body_stop();
            self.scene.clear_staged_skill_mode();
            let Some(snap) = self.sampler.refresh() else {
                return Ok(());
            };
            if snap.safety.estop_latched {
                return Err((
                    StatusCode::CONFLICT,
                    json!({
                        "ok": false,
                        "code": "estop_latched",
                        "error": "clear emergency stop before resetting pose",
                    }),
                ));
            }
            if snap.ready_off && snap.gimbal_stopped() {
                return Ok(());
            }
            if !snap.ready_off {
                let rel = ControlRequest::Release {
                    expected_generation: None,
                }
                .fenced(fence);
                self.check_deenergize_call(MotionDomain::Body, self.safety_core.call(&rel))?;
            }
            if !snap.gimbal_stopped() {
                let gimbal_stop = ControlRequest::GimbalControl(GimbalControlSpec {
                    expected_boot_id: 0,
                    expected_gimbal_generation: snap.gimbal_generation,
                    sequence: self.next_seq(),
                    cmd: GimbalCommandKind::Stop,
                    target_rad: [0.0; MAX_GIMBAL_AXES],
                });
                self.check_deenergize_call(
                    MotionDomain::Gimbal,
                    self.safety_core.call(&gimbal_stop),
                )?;
            }
            self.wait_for_deenergize(
                true,
                || check_ready("pose reset superseded while waiting for torque off").map(|_| ()),
                || {
                    (
                        StatusCode::CONFLICT,
                        json!({
                            "ok": false,
                            "code": "estop_latched",
                            "error": "emergency stop latched while de-energizing before pose reset",
                        }),
                    )
                },
                || {
                    (
                        StatusCode::CONFLICT,
                        json!({
                            "ok": false,
                            "code": "deenergize_timeout",
                            "error": "timed out waiting for torque off before resetting pose",
                        }),
                    )
                },
            )
        };
        let mut on_after_reset = || {
            let _ = self.sampler.refresh();
        };
        self.scene
            .reset_pose_preset(trimmed, &mut on_before_reset, &mut on_after_reset)
    }

    fn check_deenergize_call(
        &self,
        domain: MotionDomain,
        res: std::result::Result<ControlResponse, crate::ports::CoreCallError>,
    ) -> std::result::Result<(), (StatusCode, Value)> {
        match res {
            Err(e) if e.is_indeterminate() => {
                self.authority.mark_domain_unknown(domain);
                Err((
                    StatusCode::GATEWAY_TIMEOUT,
                    json!({
                        "ok": false,
                        "code": "command_indeterminate",
                        "error": e.to_string(),
                    }),
                ))
            }
            Ok(ControlResponse::Rejected {
                code: ControlErrorCode::Indeterminate,
                message,
                ..
            }) => {
                self.authority.mark_domain_unknown(domain);
                Err((
                    StatusCode::GATEWAY_TIMEOUT,
                    json!({
                        "ok": false,
                        "code": "core_indeterminate",
                        "error": message,
                    }),
                ))
            }
            _ => Ok(()),
        }
    }
}
