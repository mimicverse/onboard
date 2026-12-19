// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Pure Layer-0 `AuthorityState` (3 local coordinates + Core ledger mirror + per-domain freezes):
//! snapshot observation, atomic permit verification & Core fence resolution,
//! and versioned domain freezes.

#[cfg(feature = "simulation")]
use std::sync::atomic::Ordering;

use onboard_robot_control_sdk::MotionSnapshot;
use serde_json::{Value, json};

use super::authority_types::{
    AuthorityStatusSnapshot, AuthorityTransitionEvent, ControlOwner, CoreFenceMode,
    DomainFreezeToken, MotionDomain, MotionWritePermit, PermitSource, SnapshotAuthorityEffects,
};

#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub(super) struct DomainFreeze {
    pub frozen: bool,
    pub version: u64,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(super) struct CoreLedgerMirror {
    pub boot_id: u128,
    pub authority_epoch: u64,
    pub hal_observed: bool,
    pub last_hal_boot_id: u128,
    pub last_estop_epoch: u64,
    pub last_estop_latched: bool,
    pub last_reflex_trigger_seq: u64,
}

impl Default for CoreLedgerMirror {
    fn default() -> Self {
        Self {
            boot_id: 0,
            authority_epoch: 1,
            hal_observed: false,
            last_hal_boot_id: 0,
            last_estop_epoch: 0,
            last_estop_latched: false,
            last_reflex_trigger_seq: 0,
        }
    }
}

impl CoreLedgerMirror {
    pub(super) fn sync_hal_baseline(&mut self, snap: &MotionSnapshot) {
        if snap.hal_boot_id != 0 {
            self.hal_observed = true;
            self.last_hal_boot_id = snap.hal_boot_id;
        }
        self.last_estop_epoch = snap.safety.estop_epoch;
        self.last_estop_latched = snap.safety.estop_latched;
    }

    pub(super) fn observe_hal_estop_edge(
        &mut self,
        snap: &MotionSnapshot,
        owner_is_automated: bool,
    ) -> Option<&'static str> {
        if !self.hal_observed {
            self.hal_observed = true;
            self.last_hal_boot_id = snap.hal_boot_id;
            self.last_estop_epoch = snap.safety.estop_epoch;
            self.last_estop_latched = snap.safety.estop_latched;
            return (snap.safety.estop_latched
                && (snap.safety.estop_epoch > 0 || owner_is_automated))
                .then_some("hal_estop");
        }
        if snap.hal_boot_id != 0 {
            if self.last_hal_boot_id == 0 {
                self.last_hal_boot_id = snap.hal_boot_id;
            } else if snap.hal_boot_id != self.last_hal_boot_id {
                self.last_hal_boot_id = snap.hal_boot_id;
                self.last_estop_epoch = snap.safety.estop_epoch;
                self.last_estop_latched = snap.safety.estop_latched;
                return Some("hal_restarted");
            }
        }
        let edge = snap.safety.estop_epoch > self.last_estop_epoch
            || (!self.last_estop_latched && snap.safety.estop_latched);
        self.last_estop_epoch = self.last_estop_epoch.max(snap.safety.estop_epoch);
        self.last_estop_latched = snap.safety.estop_latched;
        edge.then_some("hal_estop")
    }
}

/// Collapsed 3-coordinate Layer-0 authority state (zero SSE, idempotency, or reply state).
pub(super) struct AuthorityState {
    pub owner: ControlOwner,
    /// Monotonic lease epoch bumped on operator claim/release, E-Stop, Core/HAL restart,
    /// and non-reflex external Core takeovers; NOT bumped by pure fall reflexes.
    pub lease_epoch: u64,
    /// Monotonic automated-control epoch (exposed externally as `control_epoch`).
    pub agent_epoch: u64,
    /// Monotonic body-launch CAS epoch replacing `MotionSessionStore`.
    pub body_launch_epoch: u64,
    /// Monotonic body stop/release/E-Stop epoch (P0-06): bumped on every `Stop`, `Release`,
    /// pose-reset de-energization, and E-Stop (never on operator takeover), fencing pre-Release
    /// queued manual slider requests from starting new motion after `Release`.
    pub body_stop_epoch: u64,
    pub agent_connected: bool,
    pub active_agent_session_id: Option<u64>,
    pub last_connected_agent_session_id: u64,
    pub core: CoreLedgerMirror,
    pub freezes: [DomainFreeze; MotionDomain::COUNT],
}

impl Default for AuthorityState {
    fn default() -> Self {
        Self {
            owner: ControlOwner::Idle,
            lease_epoch: 1,
            agent_epoch: 1,
            body_launch_epoch: 0,
            body_stop_epoch: 0,
            agent_connected: false,
            active_agent_session_id: None,
            last_connected_agent_session_id: 0,
            core: CoreLedgerMirror::default(),
            freezes: [DomainFreeze::default(); MotionDomain::COUNT],
        }
    }
}

impl AuthorityState {
    pub(super) fn snapshot(&self) -> AuthorityStatusSnapshot {
        AuthorityStatusSnapshot {
            owner: self.owner.as_str(),
            control_epoch: self.agent_epoch,
            authority_epoch: self.core.authority_epoch,
            agent_connected: self.agent_connected,
            body_unknown_frozen: self.freezes[MotionDomain::Body.index()].frozen,
            gimbal_unknown_frozen: self.freezes[MotionDomain::Gimbal.index()].frozen,
            last_reflex_trigger_seq: self.core.last_reflex_trigger_seq,
        }
    }

    pub(super) fn requires_core_takeover_fence(&self) -> bool {
        matches!(
            self.owner,
            ControlOwner::Agent | ControlOwner::Voice { .. } | ControlOwner::OperatorPending
        ) || self.agent_connected
    }

    pub(super) fn domain_is_frozen(&self, domain: MotionDomain) -> bool {
        self.freezes[domain.index()].frozen
    }

    pub(super) fn capture_domain_freeze_token(&self, domain: MotionDomain) -> DomainFreezeToken {
        let f = self.freezes[domain.index()];
        DomainFreezeToken {
            domain,
            core_boot_id: self.core.boot_id,
            version: f.version,
            frozen: f.frozen,
        }
    }

    pub(super) fn mark_domain_unknown(&mut self, domain: MotionDomain) {
        let f = &mut self.freezes[domain.index()];
        f.frozen = true;
        f.version = f.version.saturating_add(1);
    }

    pub(super) fn try_clear_domain_unknown_versioned(
        &mut self,
        token: DomainFreezeToken,
        post_stop_boot_id: u128,
    ) -> bool {
        if (self.core.boot_id != 0
            && post_stop_boot_id != 0
            && self.core.boot_id != post_stop_boot_id)
            || (token.core_boot_id != 0
                && post_stop_boot_id != 0
                && token.core_boot_id != post_stop_boot_id)
        {
            return false;
        }
        let f = &mut self.freezes[token.domain.index()];
        if f.version == token.version {
            f.frozen = false;
            true
        } else {
            false
        }
    }

    pub(super) fn make_transition(
        &self,
        cause: &'static str,
        extra: Option<Value>,
    ) -> AuthorityTransitionEvent {
        AuthorityTransitionEvent {
            control_epoch: self.agent_epoch,
            authority_epoch: self.core.authority_epoch,
            owner: self.owner.as_str(),
            cause,
            extra,
        }
    }

    /// Atomically verifies `freezes[domain]`, `lease_epoch`, `owner`, `agent_epoch`,
    /// `cancellation_fence`, and `core_fence`, returning the mandatory Core
    /// `expected_authority_epoch` fence (`>= 1`).
    pub(super) fn verify_and_resolve_fence(
        &self,
        permit: &MotionWritePermit,
    ) -> Result<u64, &'static str> {
        if let Some(ref fence) = permit.cancellation_fence {
            fence.check()?;
        }
        #[cfg(feature = "simulation")]
        if let CoreFenceMode::FollowReflex { ref cancel } = permit.core_fence
            && cancel.load(Ordering::Acquire)
        {
            return Err("simulation_run_cancelled");
        }
        if self.domain_is_frozen(permit.domain) {
            return Err("domain_frozen_unknown");
        }

        #[cfg(feature = "simulation")]
        if permit.source == PermitSource::SimulationRun {
            if self.lease_epoch != permit.lease_epoch {
                return Err("simulation_safety_epoch_changed");
            }
            return Ok(self.core.authority_epoch.max(1));
        }

        match permit.source {
            PermitSource::Operator => {
                if !self.owner.is_operator() {
                    return Err("operator_authority_released");
                }
                match permit.core_fence {
                    CoreFenceMode::Pinned { boot_id, .. } => {
                        if boot_id != 0 && self.core.boot_id != 0 && boot_id != self.core.boot_id {
                            return Err("core_boot_or_topology_changed");
                        }
                    }
                    #[cfg(feature = "simulation")]
                    CoreFenceMode::FollowReflex { .. } => {}
                }
                if self.lease_epoch != permit.lease_epoch {
                    return Err("operator_authority_released");
                }
            }
            PermitSource::Agent => {
                if !self.agent_connected {
                    return Err("agent_host_disconnected");
                }
                if self.owner.blocks_automated_writes() {
                    return Err("operator_takeover_superseded");
                }
                if self.lease_epoch != permit.lease_epoch || self.agent_epoch != permit.agent_epoch
                {
                    return Err("control_epoch_mismatch");
                }
            }
            PermitSource::Voice { session_id } => {
                if self.agent_connected {
                    return Err("agent_host_connected");
                }
                if self.owner.blocks_automated_writes() {
                    return Err("operator_takeover_superseded");
                }
                if self.lease_epoch != permit.lease_epoch || self.agent_epoch != permit.agent_epoch
                {
                    return Err("control_epoch_mismatch");
                }
                if !matches!(self.owner, ControlOwner::Voice { session_id: s } if s == session_id) {
                    return Err("voice_authority_revoked");
                }
            }
            #[cfg(feature = "simulation")]
            PermitSource::SimulationRun => unreachable!(),
        }

        match &permit.core_fence {
            CoreFenceMode::Pinned {
                boot_id,
                authority_epoch,
            } => {
                if *boot_id != 0 && self.core.boot_id != 0 && *boot_id != self.core.boot_id {
                    return Err("core_boot_or_topology_changed");
                }
                if *boot_id != 0 && *authority_epoch != self.core.authority_epoch {
                    return Err("authority_epoch_mismatch");
                }
                if *boot_id == 0
                    && *authority_epoch != 0
                    && *authority_epoch != self.core.authority_epoch
                {
                    return Err("authority_epoch_mismatch");
                }
                Ok(self.core.authority_epoch.max(*authority_epoch).max(1))
            }
            #[cfg(feature = "simulation")]
            CoreFenceMode::FollowReflex { .. } => Ok(self.core.authority_epoch.max(1)),
        }
    }

    pub(super) fn observe_core_snapshot(
        &mut self,
        snap: &MotionSnapshot,
    ) -> (
        SnapshotAuthorityEffects,
        [Option<AuthorityTransitionEvent>; 3],
    ) {
        let mut effects = SnapshotAuthorityEffects::default();
        let mut events: [Option<AuthorityTransitionEvent>; 3] = [None, None, None];
        let mut ev_idx = 0usize;
        let mut push_ev = |ev: AuthorityTransitionEvent| {
            if ev_idx < events.len() {
                events[ev_idx] = Some(ev);
                ev_idx += 1;
            }
        };

        let prev_auth_epoch = self.core.authority_epoch;
        let prev_reflex_seq = self.core.last_reflex_trigger_seq;
        let mut external_auth_takeover = false;

        if snap.boot_id != 0 {
            if self.core.boot_id == 0 {
                self.core.boot_id = snap.boot_id;
                self.core.authority_epoch = snap.authority_epoch.max(1);
                self.core.last_reflex_trigger_seq = snap.reflex_trigger_seq;
            } else if snap.boot_id != self.core.boot_id {
                // Core restart revokes BOTH automated AND in-flight Operator permits
                // via `lease_epoch` + `agent_epoch` + `body_launch_epoch`.
                self.core.boot_id = snap.boot_id;
                self.core.authority_epoch = snap.authority_epoch.max(1);
                self.core.last_reflex_trigger_seq = snap.reflex_trigger_seq;
                self.core.sync_hal_baseline(snap);
                if self.owner.is_automated() || matches!(self.owner, ControlOwner::OperatorPending)
                {
                    self.owner = ControlOwner::Idle;
                }
                self.lease_epoch = self.lease_epoch.saturating_add(1);
                self.agent_epoch = self.agent_epoch.saturating_add(1);
                self.body_launch_epoch = self.body_launch_epoch.saturating_add(1);
                effects.revoked_automatic = true;
                push_ev(self.make_transition(
                    "core_restarted",
                    Some(json!({ "boot_id": format!("{:032x}", snap.boot_id) })),
                ));
                return (effects, events);
            } else if snap.authority_epoch > prev_auth_epoch {
                // Compare exact `auth_delta` vs `reflex_delta` so an external takeover
                // arriving in the same snapshot as a fall reflex STILL revokes `lease_epoch`!
                self.core.authority_epoch = snap.authority_epoch;
                let auth_delta = snap.authority_epoch.saturating_sub(prev_auth_epoch);
                let reflex_delta = snap.reflex_trigger_seq.saturating_sub(prev_reflex_seq);
                if auth_delta > reflex_delta {
                    external_auth_takeover = true;
                }
            }
        } else if snap.authority_epoch > prev_auth_epoch {
            self.core.authority_epoch = snap.authority_epoch;
            let auth_delta = snap.authority_epoch.saturating_sub(prev_auth_epoch);
            let reflex_delta = snap.reflex_trigger_seq.saturating_sub(prev_reflex_seq);
            if auth_delta > reflex_delta {
                external_auth_takeover = true;
            }
        }

        if external_auth_takeover {
            if self.owner.is_automated() {
                self.owner = ControlOwner::Idle;
            }
            self.lease_epoch = self.lease_epoch.saturating_add(1);
            self.agent_epoch = self.agent_epoch.saturating_add(1);
            self.body_launch_epoch = self.body_launch_epoch.saturating_add(1);
            effects.revoked_automatic = true;
            if snap.reflex_trigger_seq <= self.core.last_reflex_trigger_seq {
                push_ev(self.make_transition("external_authority_takeover", None));
            }
        }

        let owner_is_auto = self.owner.is_automated();
        if let Some(cause) = self.core.observe_hal_estop_edge(snap, owner_is_auto) {
            if self.owner.is_automated() {
                self.owner = ControlOwner::Idle;
            }
            self.lease_epoch = self.lease_epoch.saturating_add(1);
            self.agent_epoch = self.agent_epoch.saturating_add(1);
            self.body_launch_epoch = self.body_launch_epoch.saturating_add(1);
            self.body_stop_epoch = self.body_stop_epoch.saturating_add(1);
            effects.revoked_automatic = true;
            push_ev(self.make_transition(
                cause,
                Some(json!({
                    "hal_boot_id": format!("{:032x}", snap.hal_boot_id),
                    "estop_epoch": snap.safety.estop_epoch,
                    "estop_latched": snap.safety.estop_latched,
                })),
            ));
        }

        if snap.reflex_trigger_seq > self.core.last_reflex_trigger_seq {
            self.core.last_reflex_trigger_seq = snap.reflex_trigger_seq;
            if self.owner.is_automated() {
                self.owner = ControlOwner::Idle;
            }
            if !external_auth_takeover {
                self.agent_epoch = self.agent_epoch.saturating_add(1);
                self.body_launch_epoch = self.body_launch_epoch.saturating_add(1);
            }
            effects.revoked_automatic = true;
            push_ev(self.make_transition(
                "fall_reflex",
                Some(json!({
                    "reflex_active": snap.reflex_active,
                    "reflex_trigger_seq": snap.reflex_trigger_seq,
                })),
            ));
        }

        (effects, events)
    }
}
