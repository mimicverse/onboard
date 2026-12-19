// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Transactional safety exit & domain stop orchestration on [`TaskExecutor`].
//!
//! - Uses ONLY isolated `safety_core` (NEVER ordinary `self.core`) and non-blocking simulation
//!   cancellation.
//! - Executes atomic `ControlRequest::TakeAuthorityAndExit` for operator body exits and commits
//!   `OperatorPending` via `safety_core` `TakeAuthority` for operator gimbal stops.
//! - Provides ONE shared [`TaskExecutor::execute_stop_scope`] consumed by both Agent and Voice.
//! - Binds every stop transaction to a versioned [`crate::safety::authority::DomainFreezeToken`]
//!   and fresh post-stop readback snapshot.

use http::StatusCode;
use onboard_hardware_sdk::clock::monotonic_ns;
use onboard_robot_control_sdk::{
    ControlErrorCode, ControlRequest, ControlResponse, ExitAction, GimbalCommandKind,
    GimbalControlSpec, MAX_GIMBAL_AXES, MotionPhase, MotionSnapshot,
};

use crate::{
    http_common::{control_error_code_str, control_error_to_status},
    motion::compute_staleness_with_period,
    ports::CoreCallError,
    safety::{
        authority::{
            DomainFreezeToken, MotionDomain, MotionWritePermit, OperatorExitPlan, StopScope,
        },
        stop_outcome::{
            BodyStopMode, StopOutcome, StopOutcomeKind, apply_stop_outcome_versioned,
            classify_body_stop_core, classify_gimbal_stop_core, is_body_stop_confirmed,
            is_gimbal_stop_confirmed,
        },
    },
};

use super::exec::{BodyMotionArmOutcome, CompensatedReleaseOutcome, ExitKind, TaskExecutor};

const fn exit_kind_to_stop_mode(kind: ExitKind) -> BodyStopMode {
    match kind {
        ExitKind::Stop => BodyStopMode::Stop,
        ExitKind::Release => BodyStopMode::Release,
    }
}

/// Complete typed result of a transactional body or gimbal stop.
#[derive(Clone, Debug)]
pub struct DomainStopTransaction {
    pub outcome: StopOutcome,
    pub post_stop_snapshot: Option<MotionSnapshot>,
    pub unfreeze_committed: bool,
    pub http_status: StatusCode,
    pub code: Option<String>,
    pub error: Option<String>,
    pub raw_response: Option<ControlResponse>,
}

/// Combined result of [`TaskExecutor::execute_stop_scope`] across Body and/or Gimbal domains.
#[derive(Clone, Debug)]
pub struct ScopeStopResult {
    pub scope: StopScope,
    pub body: Option<DomainStopTransaction>,
    pub gimbal: Option<DomainStopTransaction>,
}

impl ScopeStopResult {
    pub fn all_admitted(&self) -> bool {
        self.body.as_ref().is_none_or(|tx| tx.outcome.is_admitted())
            && self
                .gimbal
                .as_ref()
                .is_none_or(|tx| tx.outcome.is_admitted())
    }

    pub fn all_confirmed_stopped(&self) -> bool {
        self.body
            .as_ref()
            .is_none_or(|tx| tx.outcome.is_confirmed_stopped())
            && self
                .gimbal
                .as_ref()
                .is_none_or(|tx| tx.outcome.is_confirmed_stopped())
    }

    pub fn primary_generation(&self) -> Option<u64> {
        self.body
            .as_ref()
            .and_then(|tx| tx.outcome.generation)
            .or_else(|| self.gimbal.as_ref().and_then(|tx| tx.outcome.generation))
    }
}

impl DomainStopTransaction {
    fn confirmed_idle(snap: MotionSnapshot) -> Self {
        Self {
            outcome: StopOutcome::confirmed_idle(),
            post_stop_snapshot: Some(snap),
            unfreeze_committed: false,
            http_status: StatusCode::OK,
            code: None,
            error: None,
            raw_response: None,
        }
    }

    fn from_core_response(
        resp: ControlResponse,
        outcome: StopOutcome,
        post_stop_snapshot: Option<MotionSnapshot>,
        unfreeze_committed: bool,
    ) -> Self {
        let (http_status, code, error) = match &resp {
            ControlResponse::Accepted { .. } | ControlResponse::GimbalAccepted { .. } => {
                (StatusCode::OK, None, None)
            }
            ControlResponse::Rejected { code, message, .. } => (
                control_error_to_status(*code),
                Some(control_error_code_str(*code).to_owned()),
                Some(message.clone()),
            ),
            _ => (
                StatusCode::BAD_GATEWAY,
                Some("unexpected_core_reply".into()),
                Some("unexpected reply from robot-core".into()),
            ),
        };
        Self {
            outcome,
            post_stop_snapshot,
            unfreeze_committed,
            http_status,
            code,
            error,
            raw_response: Some(resp),
        }
    }

    fn from_core_error(err: &CoreCallError, outcome: StopOutcome) -> Self {
        let (http_status, code) = if err.is_indeterminate() {
            (StatusCode::GATEWAY_TIMEOUT, "command_indeterminate")
        } else {
            (StatusCode::BAD_GATEWAY, "core_rpc_failed")
        };
        Self {
            outcome,
            post_stop_snapshot: None,
            unfreeze_committed: false,
            http_status,
            code: Some(code.into()),
            error: Some(err.to_string()),
            raw_response: None,
        }
    }
}

impl TaskExecutor {
    /// Executes `Stop` or `Release` directly on `robot-core` via isolated `safety_core`.
    pub fn execute_skill_exit(
        &self,
        kind: ExitKind,
    ) -> std::result::Result<ControlResponse, CoreCallError> {
        self.execute_skill_exit_targeted(kind, None)
    }

    /// Executes global (`None | Some(0)`) or generation-targeted (`Some(gen)`) `Stop` or `Release`.
    pub fn execute_skill_exit_targeted(
        &self,
        kind: ExitKind,
        expected_generation_opt: Option<u64>,
    ) -> std::result::Result<ControlResponse, CoreCallError> {
        self.execute_skill_exit_fenced(kind, expected_generation_opt, None)
            .map(|(resp, _)| resp)
    }

    /// Non-blocking human operator body exit returning full [`DomainStopTransaction`] evidence
    /// and clearing the Body unknown freeze ONLY when post-stop readback confirms physical stop.
    pub fn execute_operator_body_exit(
        &self,
        kind: ExitKind,
        expected_generation_opt: Option<u64>,
    ) -> DomainStopTransaction {
        let freeze_tok = self
            .authority
            .capture_domain_freeze_token(MotionDomain::Body);
        let _ = self.authority.fence_body_stop();
        self.scene.clear_staged_skill_mode();
        let _ = self.cancel_simulation_test();
        let mode = exit_kind_to_stop_mode(kind);
        match self.authority.prepare_operator_exit() {
            OperatorExitPlan::DirectExit { fence_epoch } => {
                let res = self.execute_skill_exit_fenced(
                    kind,
                    expected_generation_opt,
                    Some(fence_epoch),
                );
                self.finalize_stop_transaction(freeze_tok, res, |resp, snap| {
                    classify_body_stop_core(mode, resp, snap)
                })
            }
            OperatorExitPlan::AtomicTakeoverAndExit => {
                let targeted_gen = expected_generation_opt.filter(|&g| g != 0);
                let expected_boot_id = if targeted_gen.is_some() {
                    self.sampler.cached().map_or(0, |s| s.boot_id)
                } else {
                    0
                };
                let action = match kind {
                    ExitKind::Stop => ExitAction::Stop,
                    ExitKind::Release => ExitAction::Release,
                };
                let req = ControlRequest::TakeAuthorityAndExit {
                    expected_boot_id,
                    action,
                    expected_generation: targeted_gen,
                };
                let res = self.safety_core.call(&req).map(|resp| match resp {
                    ControlResponse::AuthorityTaken {
                        authority_epoch,
                        generation,
                        ..
                    } => {
                        self.authority.commit_operator_takeover(authority_epoch);
                        let post_snap = self.sampler.refresh_via(&self.safety_core);
                        (ControlResponse::Accepted { generation }, post_snap)
                    }
                    other => {
                        let post_snap = self.sampler.refresh_via(&self.safety_core);
                        (other, post_snap)
                    }
                });
                self.finalize_stop_transaction(freeze_tok, res, |resp, snap| {
                    classify_body_stop_core(mode, resp, snap)
                })
            }
        }
    }

    /// Shared post-acceptance `body_launch_epoch` CAS commit + honest targeted
    /// `Release { expected_generation }` compensation over isolated `safety_core` whenever a
    /// launch is superseded in flight (P1-23).
    pub fn arm_or_compensate_body_motion(
        &self,
        launch_epoch: u64,
        generation: u64,
        permit: &MotionWritePermit,
    ) -> BodyMotionArmOutcome {
        match self.authority.try_commit_body_launch(launch_epoch, permit) {
            Ok(()) => BodyMotionArmOutcome::Armed { generation },
            Err(rel_fence) => {
                let freeze_tok = self
                    .authority
                    .capture_domain_freeze_token(MotionDomain::Body);
                let rel = ControlRequest::Release {
                    expected_generation: Some(generation),
                }
                .fenced(rel_fence);
                let compensation = match self.safety_core.call(&rel) {
                    Ok(ControlResponse::Accepted {
                        generation: rel_gen,
                    }) => {
                        let post_snap = self.sampler.refresh_via(&self.safety_core);
                        let outcome = classify_body_stop_core(
                            BodyStopMode::Release,
                            &ControlResponse::Accepted {
                                generation: rel_gen,
                            },
                            post_snap.as_ref(),
                        );
                        let _ = apply_stop_outcome_versioned(
                            &self.authority,
                            freeze_tok,
                            outcome,
                            post_snap.as_ref().map(|s| s.boot_id),
                        );
                        CompensatedReleaseOutcome::Accepted {
                            generation: rel_gen,
                            stop_confirmed: outcome.is_confirmed_stopped(),
                        }
                    }
                    Ok(ControlResponse::Rejected {
                        code: ControlErrorCode::Indeterminate,
                        message,
                        ..
                    }) => {
                        self.authority.mark_domain_unknown(MotionDomain::Body);
                        let _ = self.sampler.refresh_via(&self.safety_core);
                        CompensatedReleaseOutcome::Indeterminate(message)
                    }
                    Ok(ControlResponse::Rejected { code, message, .. }) => {
                        let _ = self.sampler.refresh_via(&self.safety_core);
                        CompensatedReleaseOutcome::Rejected { code, message }
                    }
                    Ok(_) => {
                        self.authority.mark_domain_unknown(MotionDomain::Body);
                        let _ = self.sampler.refresh_via(&self.safety_core);
                        CompensatedReleaseOutcome::Indeterminate(
                            "unexpected robot-core reply to compensating release".into(),
                        )
                    }
                    Err(err) => {
                        self.authority.mark_domain_unknown(MotionDomain::Body);
                        if err.is_indeterminate() {
                            CompensatedReleaseOutcome::Indeterminate(err.to_string())
                        } else {
                            CompensatedReleaseOutcome::TransportError(err.to_string())
                        }
                    }
                };
                BodyMotionArmOutcome::SupersededAfterAccept {
                    generation,
                    compensation,
                }
            }
        }
    }

    /// Non-blocking human operator gimbal stop:
    /// NEVER discards `OperatorExitPlan::AtomicTakeoverAndExit` — commits Core `TakeAuthority`
    /// over isolated `safety_core` so `OperatorPending` transitions cleanly to `Operator` before
    /// executing the transactional gimbal stop (and still sends gimbal stop even if Core takeover
    /// fails so safety stops are never blocked).
    pub fn execute_operator_gimbal_stop(
        &self,
        expected_gimbal_generation: Option<u64>,
    ) -> DomainStopTransaction {
        match self.authority.prepare_operator_exit() {
            OperatorExitPlan::DirectExit { .. } => {
                self.execute_gimbal_stop_transaction(expected_gimbal_generation, false)
            }
            OperatorExitPlan::AtomicTakeoverAndExit => {
                let boot_id = self
                    .sampler
                    .cached()
                    .or_else(|| self.sampler.refresh_via(&self.safety_core))
                    .map_or(0, |s| s.boot_id);
                let mut effective_gen = expected_gimbal_generation;
                if boot_id != 0
                    && let Ok(ControlResponse::AuthorityTaken {
                        authority_epoch,
                        gimbal_generation,
                        ..
                    }) = self.safety_core.call(&ControlRequest::TakeAuthority {
                        expected_boot_id: boot_id,
                    })
                {
                    self.authority.commit_operator_takeover(authority_epoch);
                    effective_gen = Some(gimbal_generation);
                }
                self.execute_gimbal_stop_transaction(effective_gen, false)
            }
        }
    }

    /// Shared multi-domain stop orchestrator consumed by BOTH Agent (`stop_motion`) and Voice
    /// (`stop_motion`).
    pub fn execute_stop_scope(
        &self,
        scope: StopScope,
        expected_generation: Option<u64>,
        fence_epoch: Option<u64>,
        allow_idle_shortcut: bool,
    ) -> ScopeStopResult {
        let body = scope.includes(MotionDomain::Body).then(|| {
            self.execute_body_stop_transaction(
                ExitKind::Stop,
                expected_generation,
                fence_epoch,
                allow_idle_shortcut,
            )
        });
        let gimbal = scope
            .includes(MotionDomain::Gimbal)
            .then(|| self.execute_gimbal_stop_transaction(None, allow_idle_shortcut));
        ScopeStopResult {
            scope,
            body,
            gimbal,
        }
    }

    /// Executes `Stop` or `Release` optionally fenced by `expected_authority_epoch` over isolated
    /// `safety_core`, returning the response AND the single post-stop readback snapshot so
    /// [`Self::execute_body_stop_transaction`] avoids a duplicate Core IPC refresh.
    pub fn execute_skill_exit_fenced(
        &self,
        kind: ExitKind,
        expected_generation_opt: Option<u64>,
        expected_authority_epoch: Option<u64>,
    ) -> std::result::Result<(ControlResponse, Option<MotionSnapshot>), CoreCallError> {
        let _ = self.cancel_simulation_test();
        let targeted_gen = expected_generation_opt.filter(|&g| g != 0);
        let expected_generation = if let Some(target_gen) = targeted_gen {
            let Some(snap) = self.sampler.refresh_via(&self.safety_core) else {
                return Err(CoreCallError::Transport(anyhow::anyhow!(
                    "robot-core unavailable"
                )));
            };
            if snap.generation != target_gen || snap.phase == MotionPhase::Idle {
                let current_generation = snap.generation;
                return Ok((
                    ControlResponse::Rejected {
                        code: ControlErrorCode::StaleGeneration,
                        message: format!(
                            "generation {target_gen} is no longer active (live={current_generation})"
                        ),
                        current_generation,
                    },
                    Some(snap),
                ));
            }
            let _ = self.authority.fence_body_stop();
            self.scene.clear_staged_skill_mode();
            Some(snap.generation)
        } else {
            let _ = self.authority.fence_body_stop();
            self.scene.clear_staged_skill_mode();
            None
        };
        let inner = match kind {
            ExitKind::Stop => ControlRequest::Stop {
                expected_generation,
            },
            ExitKind::Release => ControlRequest::Release {
                expected_generation,
            },
        };
        let req = inner.fenced(self.effective_fence(expected_authority_epoch));
        let resp = self.safety_core.call(&req)?;
        let post_snap = self.sampler.refresh_via(&self.safety_core);
        Ok((resp, post_snap))
    }

    fn finalize_stop_transaction(
        &self,
        freeze_tok: DomainFreezeToken,
        call_res: std::result::Result<(ControlResponse, Option<MotionSnapshot>), CoreCallError>,
        classify: impl FnOnce(&ControlResponse, Option<&MotionSnapshot>) -> StopOutcome,
    ) -> DomainStopTransaction {
        match call_res {
            Ok((resp, post_snap)) => {
                let outcome = classify(&resp, post_snap.as_ref());
                let unfreeze_committed = apply_stop_outcome_versioned(
                    &self.authority,
                    freeze_tok,
                    outcome,
                    post_snap.as_ref().map(|s| s.boot_id),
                );
                DomainStopTransaction::from_core_response(
                    resp,
                    outcome,
                    post_snap,
                    unfreeze_committed,
                )
            }
            Err(err) => {
                let kind_out = if err.is_indeterminate() {
                    StopOutcomeKind::Unknown
                } else {
                    StopOutcomeKind::Error
                };
                let outcome = StopOutcome {
                    kind: kind_out,
                    generation: None,
                };
                let _ = apply_stop_outcome_versioned(&self.authority, freeze_tok, outcome, None);
                DomainStopTransaction::from_core_error(&err, outcome)
            }
        }
    }

    /// Executes a complete transactional body stop over isolated `safety_core` with versioned
    /// unknown-freeze token tracking and single fresh post-stop readback.
    pub fn execute_body_stop_transaction(
        &self,
        kind: ExitKind,
        explicit_target_gen: Option<u64>,
        fence_epoch: Option<u64>,
        allow_idle_shortcut: bool,
    ) -> DomainStopTransaction {
        let freeze_tok = self
            .authority
            .capture_domain_freeze_token(MotionDomain::Body);
        let _ = self.authority.fence_body_stop();
        self.scene.clear_staged_skill_mode();
        let _ = self.cancel_simulation_test();
        let targeted_gen = explicit_target_gen.filter(|&g| g != 0);

        let mode = exit_kind_to_stop_mode(kind);
        if allow_idle_shortcut
            && !freeze_tok.frozen
            && targeted_gen.is_none()
            && let Some(snap) = self.sampler.refresh_via(&self.safety_core)
        {
            let period_ns = self
                .sampler
                .effective_control_period_ns(self.topology.control_hz);
            let (body_stale, _) = compute_staleness_with_period(period_ns, &snap, monotonic_ns());
            if !body_stale && is_body_stop_confirmed(&snap, None, mode) {
                return DomainStopTransaction::confirmed_idle(snap);
            }
        }

        let res = self.execute_skill_exit_fenced(kind, targeted_gen, fence_epoch);
        self.finalize_stop_transaction(freeze_tok, res, |resp, snap| {
            classify_body_stop_core(mode, resp, snap)
        })
    }

    /// Executes a complete transactional gimbal stop over isolated `safety_core` with versioned
    /// unknown-freeze token tracking and fresh post-stop readback.
    pub fn execute_gimbal_stop_transaction(
        &self,
        expected_gimbal_generation: Option<u64>,
        allow_idle_shortcut: bool,
    ) -> DomainStopTransaction {
        let freeze_tok = self
            .authority
            .capture_domain_freeze_token(MotionDomain::Gimbal);
        let pre_snap = self.sampler.refresh_via(&self.safety_core);

        if allow_idle_shortcut
            && !freeze_tok.frozen
            && expected_gimbal_generation.is_none()
            && let Some(ref snap) = pre_snap
        {
            let period_ns = self
                .sampler
                .effective_control_period_ns(self.topology.control_hz);
            let (_, gimbal_stale) = compute_staleness_with_period(period_ns, snap, monotonic_ns());
            if !gimbal_stale && is_gimbal_stop_confirmed(snap, None) {
                return DomainStopTransaction::confirmed_idle(snap.clone());
            }
        }

        let gimbal_gen = expected_gimbal_generation
            .unwrap_or_else(|| pre_snap.as_ref().map_or(0, |s| s.gimbal_generation));
        let req = ControlRequest::GimbalControl(GimbalControlSpec {
            expected_boot_id: 0,
            expected_gimbal_generation: gimbal_gen,
            sequence: self.next_seq(),
            cmd: GimbalCommandKind::Stop,
            target_rad: [0.0; MAX_GIMBAL_AXES],
        });

        let res = self
            .safety_core
            .call(&req)
            .map(|resp| (resp, self.sampler.refresh_via(&self.safety_core)));
        self.finalize_stop_transaction(freeze_tok, res, classify_gimbal_stop_core)
    }
}
