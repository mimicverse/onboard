// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Pure leaf authority types, split [`MotionDomain`] / [`StopScope`], unified
//! [`MotionWritePermit`] with [`CoreFenceMode`], versioned [`DomainFreezeToken`],
//! and SSOT deadman lease bounds shared by `safety::authority` and `safety::stop_outcome`.

use std::sync::{
    Arc,
    atomic::{AtomicBool, AtomicU64, Ordering},
};

use serde::Serialize;
use serde_json::Value;

/// Shared SSOT deadman lease bounds for continuous rate-stoppable skills (Voice & Agent UDS).
pub const DEFAULT_CONTINUOUS_DEADMAN_TTL_MS: u32 = 5_000;
pub const MIN_CONTINUOUS_DEADMAN_TTL_MS: u32 = 500;
pub const MAX_CONTINUOUS_DEADMAN_TTL_MS: u32 = 30_000;

/// Single physical authority owner tracked by Layer-0 [`crate::safety::authority::AuthorityGate`].
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ControlOwner {
    Idle,
    OperatorPending,
    Operator,
    Agent,
    Voice { session_id: u64 },
}

impl ControlOwner {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Idle => "idle",
            Self::OperatorPending => "operator_takeover_pending",
            Self::Operator => "operator",
            Self::Agent => "agent",
            Self::Voice { .. } => "voice",
        }
    }

    pub const fn is_operator(self) -> bool {
        matches!(self, Self::Operator)
    }

    pub const fn is_automated(self) -> bool {
        matches!(self, Self::Agent | Self::Voice { .. })
    }

    pub const fn blocks_automated_writes(self) -> bool {
        matches!(self, Self::Operator | Self::OperatorPending)
    }
}

/// Concrete physical motion domain (`Body` or `Gimbal`), used for permits and versioned freezes.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
#[repr(usize)]
pub enum MotionDomain {
    Body = 0,
    Gimbal = 1,
}

impl MotionDomain {
    pub const COUNT: usize = 2;

    pub const fn index(self) -> usize {
        self as usize
    }

    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Body => "body",
            Self::Gimbal => "gimbal",
        }
    }
}

/// Multi-domain stop scope accepted by `stop_motion` (`body`, `gimbal`, `all`).
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum StopScope {
    Body,
    Gimbal,
    All,
}

impl StopScope {
    /// Canonical schema-valid stop scope strings shared by JSON schemas and stop executors.
    pub const VALID_STRS: &'static [&'static str] = &["body", "gimbal", "all"];

    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Body => "body",
            Self::Gimbal => "gimbal",
            Self::All => "all",
        }
    }

    pub const fn includes(self, domain: MotionDomain) -> bool {
        matches!(
            (self, domain),
            (Self::All, _)
                | (Self::Body, MotionDomain::Body)
                | (Self::Gimbal, MotionDomain::Gimbal)
        )
    }

    /// Parses an optional `stop_motion` domain: `None => Ok(All)`, `Some(s)` trims and rejects
    /// unknown strings so Agent and Voice never silently widen unknown scopes.
    pub fn parse_optional(raw: Option<&str>) -> Result<Self, String> {
        match raw {
            None => Ok(Self::All),
            Some(s) => match s.trim() {
                "body" => Ok(Self::Body),
                "gimbal" => Ok(Self::Gimbal),
                "all" => Ok(Self::All),
                other => Err(format!(
                    "unknown stop_motion domain '{other}' (expected one of {})",
                    Self::VALID_STRS.join(", ")
                )),
            },
        }
    }
}

/// Typed source of an ordinary physical motion write permit.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum PermitSource {
    Operator,
    Agent,
    Voice {
        session_id: u64,
    },
    #[cfg(feature = "simulation")]
    SimulationRun,
}

/// Typed monotonic cancellation fence checked uniformly inside the Core send lock
/// alongside [`crate::safety::authority::AuthorityGate`], eliminating arbitrary `Fn() -> bool`
/// authorization closures.
#[derive(Clone, Debug)]
pub struct CancellationFence {
    epoch: Option<(Arc<AtomicU64>, u64)>,
    cancelled_flag: Option<Arc<AtomicBool>>,
    reason: &'static str,
}

impl CancellationFence {
    pub fn from_epoch_and_flag(
        epoch: Arc<AtomicU64>,
        expected_epoch: u64,
        cancelled_flag: Option<Arc<AtomicBool>>,
        reason: &'static str,
    ) -> Self {
        Self {
            epoch: Some((epoch, expected_epoch)),
            cancelled_flag,
            reason,
        }
    }

    pub fn from_flag(cancelled_flag: Arc<AtomicBool>, reason: &'static str) -> Self {
        Self {
            epoch: None,
            cancelled_flag: Some(cancelled_flag),
            reason,
        }
    }

    pub fn check(&self) -> Result<(), &'static str> {
        if let Some((ref ep, expected)) = self.epoch
            && ep.load(Ordering::Acquire) != expected
        {
            return Err(self.reason);
        }
        if self
            .cancelled_flag
            .as_ref()
            .is_some_and(|flag| flag.load(Ordering::Acquire))
        {
            return Err(self.reason);
        }
        Ok(())
    }
}

/// Explicit Core `expected_authority_epoch` fencing mode carried on every [`MotionWritePermit`].
#[derive(Clone, Debug)]
pub enum CoreFenceMode {
    /// Ordinary Operator / Agent / Voice permit pinned to Core's `(boot_id, authority_epoch)`.
    Pinned { boot_id: u128, authority_epoch: u64 },
    /// Simulation scenario runner permit that follows legitimate Core fall-reflex epoch advances
    /// while remaining bound to `lease_epoch` and an explicit cancellation flag.
    #[cfg(feature = "simulation")]
    FollowReflex { cancel: Arc<AtomicBool> },
}

/// Unified ordinary motion write permit issued by [`crate::safety::authority::AuthorityGate`]
/// and atomically verified + resolved into a Core fence epoch inside `TaskExecutor`'s Core send
/// lock before every wire write and reconnect retry.
#[derive(Clone, Debug)]
pub struct MotionWritePermit {
    pub source: PermitSource,
    pub domain: MotionDomain,
    pub lease_epoch: u64,
    pub agent_epoch: u64,
    pub cancellation_fence: Option<CancellationFence>,
    pub core_fence: CoreFenceMode,
    pub execution_id: Option<String>,
}

#[cfg(feature = "simulation")]
impl MotionWritePermit {
    /// Derives a child permit for a simulation run bound to the same `lease_epoch`
    /// with `CoreFenceMode::FollowReflex` and an explicit run cancellation flag.
    pub fn into_simulation_run_permit(&self, cancel: Arc<AtomicBool>) -> Self {
        Self {
            source: PermitSource::SimulationRun,
            domain: MotionDomain::Body,
            lease_epoch: self.lease_epoch,
            agent_epoch: self.agent_epoch,
            cancellation_fence: None,
            core_fence: CoreFenceMode::FollowReflex { cancel },
            execution_id: self.execution_id.clone(),
        }
    }
}

/// Versioned per-domain freeze token captured prior to a stop transaction so an older stop
/// confirmation can NEVER clear a newer unknown freeze.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct DomainFreezeToken {
    pub domain: MotionDomain,
    pub core_boot_id: u128,
    pub version: u64,
    pub frozen: bool,
}

/// Non-blocking operator exit plan returned by
/// [`crate::safety::authority::AuthorityGate::prepare_operator_exit`].
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum OperatorExitPlan {
    /// Already confirmed `ControlOwner::Operator` or clean `Idle`: exit directly over `safety_core`.
    DirectExit { fence_epoch: u64 },
    /// Automated controller, connected agent host, or pending takeover exists:
    /// local authority has already moved to `ControlOwner::OperatorPending` (revoking automated
    /// epochs) and caller must take Core authority over `safety_core`.
    AtomicTakeoverAndExit,
}

/// Side-effect summary reported by [`crate::safety::authority::AuthorityGate::observe_core_snapshot`].
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct SnapshotAuthorityEffects {
    pub revoked_automatic: bool,
}

/// Clean Layer-0 authority transition event emitted outside the `AuthorityGate` mutex
/// to Layer-3.5 `AgentSessionHub` so SSE/idempotency traffic never contends on safety locks.
#[derive(Clone, Debug)]
pub struct AuthorityTransitionEvent {
    pub control_epoch: u64,
    pub authority_epoch: u64,
    pub owner: &'static str,
    pub cause: &'static str,
    pub extra: Option<Value>,
}

/// Public snapshot of Layer-0 authority state serialized into `/api/events` and `/agent/state`.
#[derive(Clone, Debug, Serialize)]
pub struct AuthorityStatusSnapshot {
    pub owner: &'static str,
    pub control_epoch: u64,
    pub authority_epoch: u64,
    pub agent_connected: bool,
    pub body_unknown_frozen: bool,
    pub gimbal_unknown_frozen: bool,
    pub last_reflex_trigger_seq: u64,
}
