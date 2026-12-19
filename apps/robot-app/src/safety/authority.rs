// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Layer-0 pure, lock-minimal motion authority arbitrator (`AuthorityGate`).
//!
//! Owns ONLY 3 local epochs (`lease_epoch`, `agent_epoch`, `body_launch_epoch`), the Core ledger
//! mirror, and per-domain versioned unknown freezes. Emits clean [`AuthorityTransitionEvent`]s
//! outside its mutex to Layer-3.5 `AgentSessionHub` so SSE, reply history, and idempotency traffic
//! NEVER contend on the safety mutex.

use std::sync::{
    Arc, Mutex, OnceLock,
    atomic::{AtomicBool, Ordering},
};

use onboard_robot_control_sdk::MotionSnapshot;

use super::authority_state::AuthorityState;
pub use super::authority_types::{
    AuthorityStatusSnapshot, AuthorityTransitionEvent, CancellationFence, ControlOwner,
    CoreFenceMode, DEFAULT_CONTINUOUS_DEADMAN_TTL_MS, DomainFreezeToken,
    MAX_CONTINUOUS_DEADMAN_TTL_MS, MIN_CONTINUOUS_DEADMAN_TTL_MS, MotionDomain, MotionWritePermit,
    OperatorExitPlan, PermitSource, SnapshotAuthorityEffects, StopScope,
};
use crate::lock_unpoisoned;

type TransitionHook = Arc<dyn Fn(AuthorityTransitionEvent) + Send + Sync>;

/// Pure Layer-0 unified local motion authority gate shared by Web, Playback, Voice, and Agent UDS.
pub struct AuthorityGate {
    state: Mutex<AuthorityState>,
    takeover_lock: Mutex<()>,
    agent_connected: AtomicBool,
    on_transition: OnceLock<TransitionHook>,
}

impl Default for AuthorityGate {
    fn default() -> Self {
        Self::new()
    }
}

impl AuthorityGate {
    pub fn new() -> Self {
        Self {
            state: Mutex::new(AuthorityState::default()),
            takeover_lock: Mutex::new(()),
            agent_connected: AtomicBool::new(false),
            on_transition: OnceLock::new(),
        }
    }

    /// Registers a single transition observer (used by `AgentSessionHub`) invoked strictly
    /// AFTER dropping `self.state` mutex.
    pub fn set_transition_hook(&self, hook: TransitionHook) {
        let _ = self.on_transition.set(hook);
    }

    fn emit_transition(&self, event: AuthorityTransitionEvent) {
        if let Some(hook) = self.on_transition.get() {
            hook(event);
        }
    }

    pub fn is_agent_connected(&self) -> bool {
        self.agent_connected.load(Ordering::Acquire)
    }

    pub fn status(&self) -> AuthorityStatusSnapshot {
        lock_unpoisoned(&self.state).snapshot()
    }

    /// Returns the live automated-control epoch (exposed as `control_epoch` in APIs/headers).
    pub fn control_epoch(&self) -> u64 {
        lock_unpoisoned(&self.state).agent_epoch
    }

    pub fn authority_epoch(&self) -> u64 {
        lock_unpoisoned(&self.state).core.authority_epoch
    }

    pub fn lease_epoch(&self) -> u64 {
        lock_unpoisoned(&self.state).lease_epoch
    }

    pub fn active_core_fence_epoch(&self) -> u64 {
        lock_unpoisoned(&self.state).core.authority_epoch.max(1)
    }

    /// Captures the current monotonic body-launch CAS epoch prior to submitting a body start.
    pub fn capture_body_launch_epoch(&self) -> u64 {
        lock_unpoisoned(&self.state).body_launch_epoch
    }

    /// Captures the current monotonic body stop/release/E-Stop epoch at HTTP ingress (P0-06).
    pub fn capture_body_stop_epoch(&self) -> u64 {
        lock_unpoisoned(&self.state).body_stop_epoch
    }

    /// Advances `body_launch_epoch` so any in-flight body launch loses CAS and compensates.
    pub fn fence_body_launch(&self) -> u64 {
        let mut st = lock_unpoisoned(&self.state);
        st.body_launch_epoch = st.body_launch_epoch.saturating_add(1);
        st.body_launch_epoch
    }

    /// Advances BOTH `body_stop_epoch` and `body_launch_epoch` on every `Stop`, `Release`, or
    /// de-energizing pose reset so queued pre-Release manual slider requests cannot start new
    /// motion after `Release` (P0-06).
    pub fn fence_body_stop(&self) -> u64 {
        let mut st = lock_unpoisoned(&self.state);
        st.body_stop_epoch = st.body_stop_epoch.saturating_add(1);
        st.body_launch_epoch = st.body_launch_epoch.saturating_add(1);
        st.body_stop_epoch
    }

    /// Atomically verifies `permit` AND commits `body_launch_epoch` CAS after Core accepts a body
    /// launch; returns the mandatory Core fence epoch (`>= 1`) on mismatch for targeted `Release`
    /// compensation.
    pub fn try_commit_body_launch(
        &self,
        expected_launch_epoch: u64,
        permit: &MotionWritePermit,
    ) -> Result<(), u64> {
        let mut st = lock_unpoisoned(&self.state);
        let permit_ok = st.verify_and_resolve_fence(permit);
        if permit_ok.is_ok() && st.body_launch_epoch == expected_launch_epoch {
            st.body_launch_epoch = st.body_launch_epoch.saturating_add(1);
            return Ok(());
        }
        let fallback_fence = match permit.core_fence {
            CoreFenceMode::Pinned {
                authority_epoch, ..
            } => {
                if authority_epoch > 0 {
                    authority_epoch
                } else {
                    st.core.authority_epoch.max(1)
                }
            }
            #[cfg(feature = "simulation")]
            CoreFenceMode::FollowReflex { .. } => st.core.authority_epoch.max(1),
        };
        Err(fallback_fence)
    }

    /// Marks Agent UDS host connected for monotonic `session_id`, ignoring stale/reordered
    /// connects (`session_id <= last_connected_agent_session_id`), bumps automated epochs,
    /// clears prior automated owner, and returns `(control_epoch, authority_epoch, owner_str)`.
    pub fn on_agent_connected(&self, session_id: u64) -> (u64, u64, &'static str) {
        let mut st = lock_unpoisoned(&self.state);
        if session_id <= st.last_connected_agent_session_id {
            return (st.agent_epoch, st.core.authority_epoch, st.owner.as_str());
        }
        st.last_connected_agent_session_id = session_id;
        st.active_agent_session_id = Some(session_id);
        st.agent_connected = true;
        self.agent_connected.store(true, Ordering::Release);
        st.agent_epoch = st.agent_epoch.saturating_add(1);
        st.body_launch_epoch = st.body_launch_epoch.saturating_add(1);
        if st.owner.is_automated() {
            st.owner = ControlOwner::Idle;
            st.lease_epoch = st.lease_epoch.saturating_add(1);
        }
        (st.agent_epoch, st.core.authority_epoch, st.owner.as_str())
    }

    /// Marks Agent UDS host disconnected strictly when `session_id` matches the active session,
    /// preventing an old SSE detach from clobbering a freshly reconnected `agent-host`.
    pub fn on_agent_disconnected(&self, session_id: u64) {
        let mut st = lock_unpoisoned(&self.state);
        if st.active_agent_session_id != Some(session_id) {
            return;
        }
        st.active_agent_session_id = None;
        st.agent_connected = false;
        self.agent_connected.store(false, Ordering::Release);
        if matches!(st.owner, ControlOwner::Agent) {
            st.owner = ControlOwner::Idle;
            st.lease_epoch = st.lease_epoch.saturating_add(1);
        }
        st.agent_epoch = st.agent_epoch.saturating_add(1);
        st.body_launch_epoch = st.body_launch_epoch.saturating_add(1);
    }

    /// Claims physical authority for the human operator (fail-closed on Core `TakeAuthority` error).
    /// P1-21: Bare `TakeAuthority` NEVER clears per-domain unknown freezes; freezes clear ONLY
    /// after a confirmed physical stop of the affected domain.
    pub fn claim_operator(
        &self,
        take_core_authority: impl FnOnce() -> Result<u64, String>,
    ) -> Result<u64, (&'static str, String)> {
        {
            let st = lock_unpoisoned(&self.state);
            if st.owner.is_operator() {
                return Ok(st.core.authority_epoch);
            }
        }

        let _guard = lock_unpoisoned(&self.takeover_lock);
        let pending_ev = {
            let mut st = lock_unpoisoned(&self.state);
            if st.owner.is_operator() {
                return Ok(st.core.authority_epoch);
            }
            if !st.requires_core_takeover_fence() {
                st.owner = ControlOwner::Operator;
                st.lease_epoch = st.lease_epoch.saturating_add(1);
                st.agent_epoch = st.agent_epoch.saturating_add(1);
                st.body_launch_epoch = st.body_launch_epoch.saturating_add(1);
                return Ok(st.core.authority_epoch);
            }
            st.owner = ControlOwner::OperatorPending;
            st.lease_epoch = st.lease_epoch.saturating_add(1);
            st.agent_epoch = st.agent_epoch.saturating_add(1);
            st.body_launch_epoch = st.body_launch_epoch.saturating_add(1);
            st.make_transition("operator_takeover_pending", None)
        };
        self.emit_transition(pending_ev);

        match take_core_authority() {
            Ok(new_auth_epoch) => {
                let (auth_epoch, ev) = {
                    let mut st = lock_unpoisoned(&self.state);
                    st.owner = ControlOwner::Operator;
                    st.core.authority_epoch = st.core.authority_epoch.max(new_auth_epoch);
                    st.body_launch_epoch = st.body_launch_epoch.saturating_add(1);
                    (
                        st.core.authority_epoch,
                        st.make_transition("operator_takeover", None),
                    )
                };
                self.emit_transition(ev);
                Ok(auth_epoch)
            }
            Err(err) => Err(("take_authority_failed", err)),
        }
    }

    /// Claims operator authority and immediately issues a typed [`MotionWritePermit`] for `domain`.
    pub fn claim_operator_permit(
        &self,
        domain: MotionDomain,
        take_core_authority: impl FnOnce() -> Result<u64, String>,
    ) -> Result<MotionWritePermit, (&'static str, String)> {
        let _ = self.claim_operator(take_core_authority)?;
        let st = lock_unpoisoned(&self.state);
        if !st.owner.is_operator() {
            return Err((
                "operator_authority_released",
                "operator authority was released concurrently".into(),
            ));
        }
        if st.domain_is_frozen(domain) {
            return Err((
                "domain_frozen_unknown",
                "motion domain is frozen after an indeterminate robot-core outcome; stop or release this domain first".into(),
            ));
        }
        Ok(MotionWritePermit {
            source: PermitSource::Operator,
            domain,
            lease_epoch: st.lease_epoch,
            agent_epoch: st.agent_epoch,
            cancellation_fence: None,
            core_fence: CoreFenceMode::Pinned {
                boot_id: st.core.boot_id,
                authority_epoch: st.core.authority_epoch,
            },
            execution_id: None,
        })
    }

    /// Re-syncs an Operator permit's Core `(boot_id, authority_epoch)` when `prepare_body_start_context`
    /// observes a fresh Core boot BEFORE freezing `StartIntent`. Preserves strict `lease_epoch` checks
    /// on the same Core boot, owner/freeze invariants, and never applies to Agent/Voice permits.
    pub fn sync_operator_permit_core_fence(
        &self,
        permit: &mut MotionWritePermit,
        observed_boot_id: u128,
    ) -> Result<(), &'static str> {
        if permit.source != PermitSource::Operator {
            return Ok(());
        }
        let st = lock_unpoisoned(&self.state);
        if !st.owner.is_operator() {
            return Err("operator_authority_released");
        }
        if st.domain_is_frozen(permit.domain) {
            return Err("domain_frozen_unknown");
        }
        let prev_boot = match permit.core_fence {
            CoreFenceMode::Pinned { boot_id, .. } => boot_id,
            #[cfg(feature = "simulation")]
            CoreFenceMode::FollowReflex { .. } => return Ok(()),
        };
        if prev_boot == st.core.boot_id {
            if st.lease_epoch != permit.lease_epoch {
                return Err("operator_authority_released");
            }
            return Ok(());
        }
        if observed_boot_id != 0 && st.core.boot_id != observed_boot_id {
            return Err("core_boot_or_topology_changed");
        }
        permit.lease_epoch = st.lease_epoch;
        permit.agent_epoch = st.agent_epoch;
        permit.core_fence = CoreFenceMode::Pinned {
            boot_id: st.core.boot_id,
            authority_epoch: st.core.authority_epoch,
        };
        Ok(())
    }

    /// Non-blocking operator takeover preparation for safety exits.
    pub fn prepare_operator_exit(&self) -> OperatorExitPlan {
        let (plan, ev) = {
            let mut st = lock_unpoisoned(&self.state);
            if st.owner.is_operator() {
                (
                    OperatorExitPlan::DirectExit {
                        fence_epoch: st.core.authority_epoch.max(1),
                    },
                    None,
                )
            } else if !st.requires_core_takeover_fence() {
                st.owner = ControlOwner::Operator;
                st.lease_epoch = st.lease_epoch.saturating_add(1);
                st.agent_epoch = st.agent_epoch.saturating_add(1);
                st.body_launch_epoch = st.body_launch_epoch.saturating_add(1);
                (
                    OperatorExitPlan::DirectExit {
                        fence_epoch: st.core.authority_epoch.max(1),
                    },
                    None,
                )
            } else {
                st.owner = ControlOwner::OperatorPending;
                st.lease_epoch = st.lease_epoch.saturating_add(1);
                st.agent_epoch = st.agent_epoch.saturating_add(1);
                st.body_launch_epoch = st.body_launch_epoch.saturating_add(1);
                (
                    OperatorExitPlan::AtomicTakeoverAndExit,
                    Some(st.make_transition("operator_takeover_pending", None)),
                )
            }
        };
        if let Some(event) = ev {
            self.emit_transition(event);
        }
        plan
    }

    /// Commits `ControlOwner::Operator` after Core returns `AuthorityTaken` without clearing
    /// domain unknown freezes (freezes clear solely via confirmed physical stop readback).
    pub fn commit_operator_takeover(&self, new_auth_epoch: u64) {
        let ev = {
            let mut st = lock_unpoisoned(&self.state);
            if matches!(
                st.owner,
                ControlOwner::OperatorPending | ControlOwner::Operator
            ) {
                st.owner = ControlOwner::Operator;
                st.core.authority_epoch = st.core.authority_epoch.max(new_auth_epoch);
                st.body_launch_epoch = st.body_launch_epoch.saturating_add(1);
                Some(st.make_transition("operator_takeover", None))
            } else {
                None
            }
        };
        if let Some(event) = ev {
            self.emit_transition(event);
        }
    }

    pub fn release_operator(&self) -> AuthorityStatusSnapshot {
        let _guard = lock_unpoisoned(&self.takeover_lock);
        let (snap, ev) = {
            let mut st = lock_unpoisoned(&self.state);
            let ev = if st.owner.blocks_automated_writes() {
                st.owner = ControlOwner::Idle;
                st.lease_epoch = st.lease_epoch.saturating_add(1);
                st.agent_epoch = st.agent_epoch.saturating_add(1);
                st.body_launch_epoch = st.body_launch_epoch.saturating_add(1);
                Some(st.make_transition("operator_released", None))
            } else {
                None
            };
            (st.snapshot(), ev)
        };
        if let Some(event) = ev {
            self.emit_transition(event);
        }
        snap
    }

    pub fn release_voice_session(&self, session_id: u64) {
        let mut st = lock_unpoisoned(&self.state);
        if matches!(st.owner, ControlOwner::Voice { session_id: s } if s == session_id) {
            st.owner = ControlOwner::Idle;
            st.lease_epoch = st.lease_epoch.saturating_add(1);
            st.agent_epoch = st.agent_epoch.saturating_add(1);
            st.body_launch_epoch = st.body_launch_epoch.saturating_add(1);
        }
    }

    /// Revokes all active leases & automated control cleanly ONCE on emergency stop.
    pub fn on_estop(&self) -> u64 {
        let (ep, ev) = {
            let mut st = lock_unpoisoned(&self.state);
            if st.owner.is_automated() {
                st.owner = ControlOwner::Idle;
            }
            st.lease_epoch = st.lease_epoch.saturating_add(1);
            st.agent_epoch = st.agent_epoch.saturating_add(1);
            st.body_launch_epoch = st.body_launch_epoch.saturating_add(1);
            st.body_stop_epoch = st.body_stop_epoch.saturating_add(1);
            (st.agent_epoch, st.make_transition("estop", None))
        };
        self.emit_transition(ev);
        ep
    }

    pub fn observe_core_snapshot(&self, snap: &MotionSnapshot) -> SnapshotAuthorityEffects {
        let (effects, events) = lock_unpoisoned(&self.state).observe_core_snapshot(snap);
        for ev in events.into_iter().flatten() {
            self.emit_transition(ev);
        }
        effects
    }

    /// Authorizes an Agent stop action (`stop_motion` or `gimbal_control(stop)`), returning
    /// the live Core `authority_epoch` fence.
    pub fn authorize_agent_stop(
        &self,
        expected_control_epoch: u64,
    ) -> Result<u64, (&'static str, String)> {
        let mut st = lock_unpoisoned(&self.state);
        Self::validate_agent_locked(&mut st, expected_control_epoch, None, None)
    }

    /// Authorizes an ordinary Agent write action and returns a unified [`MotionWritePermit`].
    pub fn authorize_agent_permit(
        &self,
        expected_control_epoch: u64,
        domain: MotionDomain,
        execution_id: String,
    ) -> Result<MotionWritePermit, (&'static str, String)> {
        self.authorize_agent_permit_with_fence(expected_control_epoch, domain, execution_id, None)
    }

    /// Authorizes an ordinary Agent write action bound to an optional turn-sequence
    /// [`CancellationFence`] checked at the Rust `spawn_blocking` motion commit boundary (P1-22).
    pub fn authorize_agent_permit_with_fence(
        &self,
        expected_control_epoch: u64,
        domain: MotionDomain,
        execution_id: String,
        fence: Option<CancellationFence>,
    ) -> Result<MotionWritePermit, (&'static str, String)> {
        let mut st = lock_unpoisoned(&self.state);
        let auth_epoch = Self::validate_agent_locked(
            &mut st,
            expected_control_epoch,
            Some(domain),
            fence.as_ref(),
        )?;
        Ok(MotionWritePermit {
            source: PermitSource::Agent,
            domain,
            lease_epoch: st.lease_epoch,
            agent_epoch: st.agent_epoch,
            cancellation_fence: fence,
            core_fence: CoreFenceMode::Pinned {
                boot_id: st.core.boot_id,
                authority_epoch: auth_epoch,
            },
            execution_id: Some(execution_id),
        })
    }

    fn validate_agent_locked(
        st: &mut AuthorityState,
        expected_control_epoch: u64,
        check_freeze_domain: Option<MotionDomain>,
        fence: Option<&CancellationFence>,
    ) -> Result<u64, (&'static str, String)> {
        if !st.agent_connected {
            return Err((
                "agent_host_disconnected",
                "no active agent host session".into(),
            ));
        }
        if expected_control_epoch != st.agent_epoch {
            return Err((
                "control_epoch_mismatch",
                format!(
                    "expected control epoch {expected_control_epoch} does not match live epoch {}",
                    st.agent_epoch
                ),
            ));
        }
        if st.owner.blocks_automated_writes() {
            return Err((
                "owner_operator_active",
                "human operator currently holds physical control".into(),
            ));
        }
        if let Some(domain) = check_freeze_domain
            && st.domain_is_frozen(domain)
        {
            return Err((
                "domain_frozen_unknown",
                "motion domain is frozen after an indeterminate robot-core outcome; stop motion or clear as operator first".into(),
            ));
        }
        if let Some(f) = fence
            && let Err(reason) = f.check()
        {
            return Err((
                reason,
                "agent turn was superseded before motion execution".into(),
            ));
        }
        if matches!(st.owner, ControlOwner::Idle) {
            st.owner = ControlOwner::Agent;
        }
        Ok(st.core.authority_epoch)
    }

    /// Authorizes an ordinary standalone Voice write and returns a unified [`MotionWritePermit`].
    pub fn authorize_voice_permit(
        &self,
        session_id: u64,
        domain: MotionDomain,
        fence: CancellationFence,
    ) -> Result<MotionWritePermit, (&'static str, String)> {
        if let Err(reason) = fence.check() {
            return Err((reason, "voice turn was interrupted before execution".into()));
        }
        let mut st = lock_unpoisoned(&self.state);
        if st.agent_connected {
            return Err((
                "agent_host_connected",
                "agent host is connected; standalone voice writes are disabled".into(),
            ));
        }
        if st.owner.blocks_automated_writes() {
            return Err((
                "owner_operator_active",
                "human operator currently holds physical control".into(),
            ));
        }
        if matches!(st.owner, ControlOwner::Agent) {
            return Err((
                "owner_agent_active",
                "agent currently holds physical control".into(),
            ));
        }
        if st.domain_is_frozen(domain) {
            return Err((
                "domain_frozen_unknown",
                "motion domain is frozen after an indeterminate robot-core outcome; stop motion or clear as operator first"
                    .into(),
            ));
        }
        st.owner = ControlOwner::Voice { session_id };
        Ok(MotionWritePermit {
            source: PermitSource::Voice { session_id },
            domain,
            lease_epoch: st.lease_epoch,
            agent_epoch: st.agent_epoch,
            cancellation_fence: Some(fence),
            core_fence: CoreFenceMode::Pinned {
                boot_id: st.core.boot_id,
                authority_epoch: st.core.authority_epoch,
            },
            execution_id: None,
        })
    }

    /// Atomically verifies `permit` and resolves the mandatory Core `expected_authority_epoch` fence.
    pub fn verify_and_resolve_fence(
        &self,
        permit: &MotionWritePermit,
    ) -> Result<u64, &'static str> {
        lock_unpoisoned(&self.state).verify_and_resolve_fence(permit)
    }

    /// Verifies `permit` without returning the resolved Core fence epoch.
    pub fn verify_permit(&self, permit: &MotionWritePermit) -> Result<(), &'static str> {
        self.verify_and_resolve_fence(permit).map(|_| ())
    }

    pub fn is_domain_frozen(&self, domain: MotionDomain) -> bool {
        lock_unpoisoned(&self.state).domain_is_frozen(domain)
    }

    pub fn capture_domain_freeze_token(&self, domain: MotionDomain) -> DomainFreezeToken {
        lock_unpoisoned(&self.state).capture_domain_freeze_token(domain)
    }

    pub fn mark_domain_unknown(&self, domain: MotionDomain) {
        lock_unpoisoned(&self.state).mark_domain_unknown(domain);
    }

    pub fn try_clear_domain_unknown_versioned(
        &self,
        token: DomainFreezeToken,
        post_stop_boot_id: u128,
    ) -> bool {
        lock_unpoisoned(&self.state).try_clear_domain_unknown_versioned(token, post_stop_boot_id)
    }

    /// Snapshot of `(control_epoch, authority_epoch, owner_str, blocks_automated_writes)` for
    /// Layer-3.5 `AgentSessionHub` turn admission without duplicating owner rules.
    pub fn turn_dispatch_context(&self) -> (u64, u64, &'static str, bool) {
        let st = lock_unpoisoned(&self.state);
        (
            st.agent_epoch,
            st.core.authority_epoch,
            st.owner.as_str(),
            st.owner.blocks_automated_writes(),
        )
    }
}
