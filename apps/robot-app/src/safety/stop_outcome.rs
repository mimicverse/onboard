// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Shared allocation-free `StopOutcome` classifier and single unknown-freeze transition helper
//! consumed by BOTH Agent UDS (`stop_motion`, `gimbal_control(stop)`) and Realtime Voice
//! (`stop_motion`, `gimbal_control(stop)`, `skill_stop`, `skill_cancel`).

use onboard_robot_control_sdk::{ControlErrorCode, ControlResponse, MotionPhase, MotionSnapshot};

use super::authority::{AuthorityGate, DomainFreezeToken, MotionDomain};

/// Allocation-free physical stop classification shared across every stop entry point.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum StopOutcomeKind {
    /// Domain was already physically idle/stopped before submitting a new stop command.
    ConfirmedIdle,
    /// Stop was accepted by Core AND post-command snapshot confirms physical stop for that generation.
    ConfirmedStopped,
    /// Stop was accepted by Core (`StopLatched` / `Stopping`), awaiting physical stop confirmation.
    AdmittedStopping,
    /// Stop was deterministically rejected (pre-wire or Core `Rejected` non-`Indeterminate`).
    Rejected,
    /// Outcome is indeterminate (`Indeterminate` / timeout) — domain MUST be frozen unknown.
    Unknown,
    /// Transport/RPC error after submission — domain MUST be frozen unknown.
    Error,
}

/// Zero-allocation stop classification carrying optional correlated Core generation.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct StopOutcome {
    pub kind: StopOutcomeKind,
    pub generation: Option<u64>,
}

impl StopOutcome {
    pub const fn confirmed_idle() -> Self {
        Self {
            kind: StopOutcomeKind::ConfirmedIdle,
            generation: None,
        }
    }

    pub const fn is_admitted(self) -> bool {
        matches!(
            self.kind,
            StopOutcomeKind::ConfirmedIdle
                | StopOutcomeKind::ConfirmedStopped
                | StopOutcomeKind::AdmittedStopping
        )
    }

    pub const fn is_confirmed_stopped(self) -> bool {
        matches!(
            self.kind,
            StopOutcomeKind::ConfirmedIdle | StopOutcomeKind::ConfirmedStopped
        )
    }

    pub const fn is_unknown(self) -> bool {
        matches!(self.kind, StopOutcomeKind::Unknown | StopOutcomeKind::Error)
    }

    pub const fn voice_status(self) -> &'static str {
        match self.kind {
            StopOutcomeKind::ConfirmedIdle | StopOutcomeKind::ConfirmedStopped => "stopped",
            StopOutcomeKind::AdmittedStopping => "stopping",
            StopOutcomeKind::Rejected => "rejected",
            StopOutcomeKind::Unknown => "unknown",
            StopOutcomeKind::Error => "error",
        }
    }
}

/// Distinguishes graceful body stop (torque-off OR `HoldSettled`) from immediate body torque
/// release (which strictly requires physical `ready_off && joint_torque_on_mask == 0`).
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum BodyStopMode {
    Stop,
    Release,
}

/// Returns true iff `snap` proves physical body stop for `expected_generation` under `mode`:
/// - `Release`: strictly requires `ready_off && joint_torque_on_mask == 0`.
/// - `Stop`: requires `(ready_off && joint_torque_on_mask == 0) || phase == HoldSettled`.
///
/// Bare `MotionPhase::Idle` without `ready_off && joint_torque_on_mask == 0` NEVER confirms stop.
pub const fn is_body_stop_confirmed(
    snap: &MotionSnapshot,
    expected_generation: Option<u64>,
    mode: BodyStopMode,
) -> bool {
    let gen_ok = match expected_generation {
        Some(g) if g != 0 => snap.generation == g,
        _ => true,
    };
    let torque_off = snap.ready_off && snap.joint_torque_on_mask == 0;
    let state_ok = match mode {
        BodyStopMode::Release => torque_off,
        BodyStopMode::Stop => torque_off || matches!(snap.phase, MotionPhase::HoldSettled),
    };
    gen_ok && state_ok
}

/// Returns true iff `snap` proves physical gimbal stop for `expected_gimbal_generation`
/// (`gimbal_stopped() && gimbal_stop_confirmed` AND matching generation when `Some(g > 0)`).
pub const fn is_gimbal_stop_confirmed(
    snap: &MotionSnapshot,
    expected_gimbal_generation: Option<u64>,
) -> bool {
    let gen_ok = match expected_gimbal_generation {
        Some(g) if g != 0 => snap.gimbal_generation == g,
        _ => true,
    };
    gen_ok && snap.gimbal_stopped() && snap.gimbal_stop_confirmed
}

/// Pure allocation-free classifier for a body `Stop`/`Release` Core response + post-call snapshot.
pub fn classify_body_stop_core(
    mode: BodyStopMode,
    resp: &ControlResponse,
    snap: Option<&MotionSnapshot>,
) -> StopOutcome {
    match resp {
        ControlResponse::Accepted { generation } => {
            let confirmed =
                snap.is_some_and(|s| is_body_stop_confirmed(s, Some(*generation), mode));
            StopOutcome {
                kind: if confirmed {
                    StopOutcomeKind::ConfirmedStopped
                } else {
                    StopOutcomeKind::AdmittedStopping
                },
                generation: Some(*generation),
            }
        }
        ControlResponse::Rejected {
            code: ControlErrorCode::Indeterminate,
            ..
        } => StopOutcome {
            kind: StopOutcomeKind::Unknown,
            generation: None,
        },
        ControlResponse::Rejected { .. } => StopOutcome {
            kind: StopOutcomeKind::Rejected,
            generation: None,
        },
        _ => StopOutcome {
            kind: StopOutcomeKind::Unknown,
            generation: None,
        },
    }
}

/// Pure allocation-free classifier for a gimbal `Stop` Core response + post-call snapshot.
/// Strictly requires BOTH `gimbal_stopped() && gimbal_stop_confirmed` with matching generation
/// before classifying as [`StopOutcomeKind::ConfirmedStopped`].
pub fn classify_gimbal_stop_core(
    resp: &ControlResponse,
    snap: Option<&MotionSnapshot>,
) -> StopOutcome {
    match resp {
        ControlResponse::GimbalAccepted { gimbal_generation } => {
            let confirmed =
                snap.is_some_and(|s| is_gimbal_stop_confirmed(s, Some(*gimbal_generation)));
            StopOutcome {
                kind: if confirmed {
                    StopOutcomeKind::ConfirmedStopped
                } else {
                    StopOutcomeKind::AdmittedStopping
                },
                generation: Some(*gimbal_generation),
            }
        }
        ControlResponse::Accepted { generation } => {
            let confirmed = snap.is_some_and(|s| is_gimbal_stop_confirmed(s, Some(*generation)));
            StopOutcome {
                kind: if confirmed {
                    StopOutcomeKind::ConfirmedStopped
                } else {
                    StopOutcomeKind::AdmittedStopping
                },
                generation: Some(*generation),
            }
        }
        ControlResponse::Rejected {
            code: ControlErrorCode::Indeterminate,
            ..
        } => StopOutcome {
            kind: StopOutcomeKind::Unknown,
            generation: None,
        },
        ControlResponse::Rejected { .. } => StopOutcome {
            kind: StopOutcomeKind::Rejected,
            generation: None,
        },
        _ => StopOutcome {
            kind: StopOutcomeKind::Unknown,
            generation: None,
        },
    }
}

/// Single authoritative versioned unknown-freeze transition function for every stop transaction.
///
/// Clears the per-domain unknown freeze ONLY when `outcome.is_confirmed_stopped()`, a valid
/// post-stop readback `boot_id` is supplied, AND `(core_boot_id, freeze_version)` matches
/// `freeze_token`. Marks unknown (advancing freeze version) on `Unknown`/`Error`.
pub fn apply_stop_outcome_versioned(
    authority: &AuthorityGate,
    freeze_token: DomainFreezeToken,
    outcome: StopOutcome,
    post_stop_boot_id: Option<u128>,
) -> bool {
    if outcome.is_confirmed_stopped() {
        let Some(boot_id) = post_stop_boot_id else {
            return false;
        };
        authority.try_clear_domain_unknown_versioned(freeze_token, boot_id)
    } else if outcome.is_unknown() {
        authority.mark_domain_unknown(freeze_token.domain);
        false
    } else {
        false
    }
}

/// Convenience helper for direct unit tests applying a stop outcome with current freeze token.
pub fn apply_stop_outcome_to_authority(
    authority: &AuthorityGate,
    domain: MotionDomain,
    outcome: StopOutcome,
) {
    let tok = authority.capture_domain_freeze_token(domain);
    let _ = apply_stop_outcome_versioned(authority, tok, outcome, Some(tok.core_boot_id));
}
