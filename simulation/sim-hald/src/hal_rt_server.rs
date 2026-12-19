// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Unified `hal_rt` v1 state machine for `sim-hald` aligned with the lean single-frame `HWI` contract.

use onboard_hardware_sdk::hal_rt::{
    ActuationFrame, ActuationMode, ClearEStop, EmergencyTrip, GimbalCmdKind, GimbalCmdOutcome,
    GimbalFrame, GimbalRunState, HAL_RT_PROTOCOL_VERSION, HalRtFrame, HelloOutcome, HelloReq,
    HelloResp, HelloSessionBinding, MAX_BODY_JOINTS, MAX_GIMBAL_AXES, OutputEvidence, PeerRole,
    RejectCode, VALID_BODY_JOINT_MASK,
};

pub use crate::hal_rt_types::{
    ActuationState, HeldActuation, SIM_EMERGENCY_CAPABILITIES, SIM_HAL_CAPABILITIES, SimHalConfig,
    SimHalCore,
};

impl SimHalCore {
    fn hello_accepted(
        &self,
        role: PeerRole,
        client_boot_id: u128,
        connection_epoch: u64,
        capabilities: u64,
    ) -> HelloResp {
        HelloResp {
            protocol_version: HAL_RT_PROTOCOL_VERSION,
            role,
            client_boot_id,
            outcome: HelloOutcome::Accepted(HelloSessionBinding {
                hal_boot_id: self.hal_boot_id,
                connection_epoch,
                capabilities,
                platform_digest: self.config.active_release.platform_digest,
                approval_digest: self.config.active_release.approval_digest,
                catalog_generation: self.config.active_release.catalog_generation,
            }),
        }
    }

    const fn hello_rejected(
        role: PeerRole,
        client_boot_id: u128,
        outcome: HelloOutcome,
    ) -> HelloResp {
        HelloResp {
            protocol_version: HAL_RT_PROTOCOL_VERSION,
            role,
            client_boot_id,
            outcome,
        }
    }

    /// Evaluates `HelloReq` without an explicit peer UID (for in-process unit tests when no UID
    /// allowlist is configured).
    pub fn handle_hello(&mut self, req: &HelloReq) -> HelloResp {
        self.handle_hello_with_peer_uid(req, None)
    }

    /// Evaluates `HelloReq` enforcing optional `SO_PEERCRED` UID allowlists, unique `ControlCore`
    /// and `EmergencyOnly` slots, capability subsets, release/config digests, and clean lease reset.
    pub fn handle_hello_with_peer_uid(
        &mut self,
        req: &HelloReq,
        peer_uid: Option<u32>,
    ) -> HelloResp {
        let caps = self.config.capabilities();
        let reject =
            |outcome: HelloOutcome| Self::hello_rejected(req.role, req.client_boot_id, outcome);

        if req.protocol_version != HAL_RT_PROTOCOL_VERSION {
            return reject(HelloOutcome::REJECT_VERSION);
        }

        if req.role == PeerRole::ControlCore {
            if let Some(expected_uid) = self.config.allowed_core_uid
                && peer_uid != Some(expected_uid)
            {
                return reject(HelloOutcome::REJECT_ROLE_DENIED);
            }
            if self.core_connected || self.actuation.is_armed() || !self.gimbal.is_stopped() {
                return reject(HelloOutcome::REJECT_PEER_BUSY);
            }
            if (req.requested_capabilities & !caps) != 0 {
                return reject(HelloOutcome::REJECT_CAPABILITY_MISSING);
            }
            let digests_match = req.platform_digest == self.config.active_release.platform_digest
                && req.approval_digest == self.config.active_release.approval_digest
                && req.catalog_generation == self.config.active_release.catalog_generation;
            if !digests_match {
                return reject(HelloOutcome::REJECT_DIGEST_MISMATCH);
            }
            self.connection_epoch = self.connection_epoch.saturating_add(1).max(1);
            self.core_connected = true;
            self.body_lease.reset_for_new_connection();
            self.gimbal_lease.reset_for_new_connection();
            self.actuation.disarm();
            self.gimbal.run_state = GimbalRunState::Stopped;
            self.gimbal.cmd_slot = 0;
            self.gimbal.cmd_outcome = GimbalCmdOutcome::None;
            if !self.config.require_clear_boot_inhibit {
                self.guard.boot_inhibited = false;
            }
            self.sync_guard_lease_deadline();
            return self.hello_accepted(
                PeerRole::ControlCore,
                req.client_boot_id,
                self.connection_epoch,
                caps,
            );
        }

        if let Some(expected_uid) = self.config.allowed_emergency_uid
            && peer_uid != Some(expected_uid)
        {
            return reject(HelloOutcome::REJECT_ROLE_DENIED);
        }
        let emergency_caps = self.config.emergency_capabilities();
        if (req.requested_capabilities & !emergency_caps) != 0 {
            return reject(HelloOutcome::REJECT_CAPABILITY_MISSING);
        }
        // Cap healthy active `EmergencyOnly` peers to 1 (matching real-hardware HAL daemons).
        if self.emergency_peers_connected >= 1 {
            return reject(HelloOutcome::REJECT_PEER_BUSY);
        }
        self.emergency_connection_epoch = self.emergency_connection_epoch.saturating_add(1).max(1);
        self.emergency_peers_connected = 1;
        self.hello_accepted(
            PeerRole::EmergencyOnly,
            req.client_boot_id,
            self.emergency_connection_epoch,
            emergency_caps,
        )
    }

    /// Handles an incoming `hal_rt` frame enforcing strict role isolation.
    pub fn handle_frame(
        &mut self,
        role: PeerRole,
        frame: HalRtFrame,
        now_ns: u64,
    ) -> Option<HalRtFrame> {
        match frame {
            HalRtFrame::HelloReq(req) => Some(HalRtFrame::HelloResp(self.handle_hello(&req))),
            HalRtFrame::EmergencyTrip(trip) => {
                let _ = self.latch_emergency_trip(trip, now_ns);
                let epoch = if role == PeerRole::EmergencyOnly {
                    self.emergency_connection_epoch.max(1)
                } else {
                    self.connection_epoch
                };
                Some(HalRtFrame::DeviceState(
                    self.snapshot_state_for_epoch(epoch),
                ))
            }
            _ if role == PeerRole::EmergencyOnly => Some(HalRtFrame::HelloResp(
                Self::hello_rejected(role, 1, HelloOutcome::REJECT_ROLE_DENIED),
            )),
            HalRtFrame::ActuationFrame(act) => {
                let _ = self.admit_actuation(&act, now_ns);
                None
            }
            HalRtFrame::GimbalFrame(gf) => {
                let _ = self.admit_gimbal(&gf, now_ns);
                None
            }
            HalRtFrame::ClearEStop(clear) => {
                self.apply_clear_estop(&clear);
                Some(HalRtFrame::DeviceState(self.snapshot_state()))
            }
            _ => None,
        }
    }

    /// Latches hardware E-Stop immediately and records a dual-domain stop sequence awaiting
    /// physical confirmation from the MuJoCo worker.
    ///
    /// Idempotent when `estop_latched && trip.trip_id != 0 && last_estop_trip_id == trip.trip_id`.
    /// Preserves any existing non-zero `last_estop_trip_id` when an internal `trip_id == 0` fault fires.
    pub fn latch_emergency_trip(&mut self, trip: EmergencyTrip, now_ns: u64) -> u64 {
        if self.guard.estop_latched
            && trip.trip_id != 0
            && self.guard.last_estop_trip_id == trip.trip_id
        {
            return self.body_stop_seq.max(self.gimbal_stop_seq);
        }
        self.guard.estop_latched = true;
        self.guard.estop_epoch = self.guard.estop_epoch.saturating_add(1).max(1);
        if trip.trip_id != 0 {
            self.guard.last_estop_trip_id = trip.trip_id;
        }
        self.inhibit_and_stop_all(now_ns)
    }

    fn check_clear_estop_preconditions(&self, clear: &ClearEStop) -> Result<(), RejectCode> {
        if clear.expected_estop_epoch == 0 || clear.expected_estop_epoch != self.guard.estop_epoch {
            return Err(RejectCode::EStopEpochMismatch);
        }
        if self.has_pending_stop_confirmation() {
            return Err(RejectCode::StopInFlight);
        }
        if self.guard.unconfirmed_mask != 0 {
            return Err(RejectCode::UnconfirmedAxesRemain);
        }
        if self.guard.fault_mask != 0 {
            return Err(RejectCode::HardwareFaultActive);
        }
        if self.actuation.is_armed()
            || self.body.torque_on_mask != 0
            || self.actuation.pending().is_some()
            || self.body_lease.is_energized()
            || self.gimbal_lease.is_energized()
        {
            return Err(RejectCode::ActuatorsStillEnergized);
        }
        if self.config.gimbal_expected_mask() != 0
            && (!self.gimbal.is_stopped() || !self.gimbal.stop_confirmed)
        {
            return Err(RejectCode::GimbalEvidenceInsufficient);
        }
        Ok(())
    }

    fn apply_clear_estop(&mut self, clear: &ClearEStop) {
        if let Err(code) = self.check_clear_estop_preconditions(clear) {
            self.guard.output_inhibited = true;
            self.clear_ack.record_rejected(code);
            self.guard.clear_ack_seq = self.clear_ack.seq;
            self.guard.clear_reject_code = self.clear_ack.reject_code;
            return;
        }
        self.guard.estop_latched = false;
        self.guard.last_estop_trip_id = 0;
        self.guard.boot_inhibited = false;
        self.guard.output_inhibited = false;
        self.clear_ack.record_accepted();
        self.guard.clear_ack_seq = self.clear_ack.seq;
        self.guard.clear_reject_code = self.clear_ack.reject_code;
    }

    /// Validates and stages a body `ActuationFrame` at receive time without prematurely renewing
    /// the body watchdog lease.
    pub fn admit_actuation(&mut self, act: &ActuationFrame, now_ns: u64) -> bool {
        let _ = self.poll_deadlines(now_ns);
        if !act.validate() {
            return false;
        }
        let h = &act.header;
        if h.connection_epoch != self.connection_epoch || self.connection_epoch == 0 {
            return false;
        }
        let allowed_body_mask = self.config.body_expected_mask();
        if (act.active_mask & !allowed_body_mask) != 0 {
            return false;
        }
        // Safety-exit TorqueOff must never be dropped on inhibits or expired adopt_by_ns.
        if act.mode == ActuationMode::TorqueOff {
            if self
                .body_lease
                .apply_orderly_stop(h.generation, h.slot)
                .is_err()
            {
                return false;
            }
            let already_confirmed_off = !self.actuation.is_armed()
                && self.actuation.pending().is_none()
                && self.body.torque_on_mask == 0
                && (self.stop_unconfirmed_mask & allowed_body_mask) == 0
                && !self.has_pending_body_stop();
            self.actuation.disarm();
            self.sync_guard_lease_deadline();
            if already_confirmed_off {
                self.output = OutputEvidence {
                    slot: h.slot,
                    output_generation: h.generation,
                    sent_mask: 0,
                    verified_mask: 0,
                    unknown_mask: 0,
                    dispatched_at_ns: now_ns,
                };
            } else {
                let _ = self.request_stop(true, false, false, h.slot, h.generation, now_ns);
            }
            return true;
        }
        if !self.guard.allows_energization() || self.has_pending_body_stop() {
            return false;
        }
        if self
            .body_lease
            .validate_ingress(h.generation, h.slot, now_ns, h.adopt_by_ns)
            .is_err()
        {
            return false;
        }
        if let Some(prev) = self.actuation.pending()
            && (h.generation < prev.header.generation
                || (h.generation == prev.header.generation && h.slot <= prev.header.slot))
        {
            return false;
        }
        if self.worker_alive && self.config.body_limits_rad.is_none() {
            return false;
        }
        for i in 0..MAX_BODY_JOINTS {
            if (act.active_mask & (1u32 << i)) == 0 {
                continue;
            }
            let pos = act.target_rad[i];
            let kp = act.kp_scale[i];
            let kd = act.kd_scale[i];
            if !pos.is_finite() || !kp.is_finite() || !kd.is_finite() || kp < 0.0 || kd < 0.0 {
                return false;
            }
            if let Some(limits) = self.config.body_limits_rad {
                let (lo, hi) = limits[i];
                if pos < lo || pos > hi {
                    return false;
                }
            }
        }
        self.actuation.stage_pending(*act);
        true
    }

    /// Consumes a staged `pending` actuation frame one-shot at the physical adoption point.
    pub fn adopt_pending_actuation(&mut self, now_ns: u64) -> bool {
        let _ = self.poll_deadlines(now_ns);
        if !self.guard.allows_energization() || self.has_pending_body_stop() {
            let was_active = self.actuation.is_armed() || self.body.torque_on_mask != 0;
            self.actuation.disarm();
            if was_active {
                self.body_lease.revoke();
                self.sync_guard_lease_deadline();
                let _ = self.request_stop(
                    true,
                    false,
                    false,
                    self.slot,
                    self.body_generation(),
                    now_ns,
                );
            }
            return false;
        }
        let Some(pending) = self.actuation.take_pending() else {
            return false;
        };
        let h = &pending.header;
        if h.connection_epoch != self.connection_epoch {
            return false;
        }
        if self
            .body_lease
            .validate_and_commit_actuation(
                h.generation,
                h.slot,
                now_ns,
                h.adopt_by_ns,
                self.max_lease_ns,
            )
            .is_err()
        {
            if let Some(held) = self.actuation.held().copied()
                && (h.generation > held.generation || !self.body_lease.is_energized())
            {
                self.body_lease.revoke();
                self.actuation.disarm();
                self.sync_guard_lease_deadline();
                if self.body.torque_on_mask != 0 || self.worker_alive {
                    let _ = self.request_stop(true, false, false, h.slot, held.generation, now_ns);
                }
            }
            return false;
        }

        let mask = pending.active_mask & VALID_BODY_JOINT_MASK;
        if !self.worker_alive {
            self.body.torque_on_mask = mask;
        }
        self.actuation.arm(HeldActuation {
            generation: h.generation,
            active_mask: mask,
            target_rad: pending.target_rad,
            kp_scale: pending.kp_scale,
            kd_scale: pending.kd_scale,
        });
        self.sync_guard_lease_deadline();

        let (verified_mask, unknown_mask) = if self.worker_alive {
            (0, mask)
        } else {
            (mask, 0)
        };
        self.output = OutputEvidence {
            slot: h.slot,
            output_generation: h.generation,
            sent_mask: mask,
            verified_mask,
            unknown_mask,
            dispatched_at_ns: now_ns,
        };
        true
    }

    /// Validates all gimbal preconditions before mutating lease state.
    ///
    /// Lean 5-opcode contract: `Stop`, `Home`, `Calibrate`, `Move`, `KeepAlive`.
    pub fn admit_gimbal(&mut self, gf: &GimbalFrame, now_ns: u64) -> bool {
        let _ = self.poll_deadlines(now_ns);
        if !gf.validate() {
            return false;
        }
        let h = &gf.header;
        if h.connection_epoch != self.connection_epoch || self.connection_epoch == 0 {
            return false;
        }
        if gf.cmd == GimbalCmdKind::Stop {
            if self
                .gimbal_lease
                .apply_orderly_stop(h.generation, h.slot)
                .is_err()
            {
                self.gimbal.cmd_slot = h.slot;
                self.gimbal.cmd_outcome = GimbalCmdOutcome::Rejected;
                return false;
            }
            let gimbal_bits = u32::from(self.config.gimbal_expected_mask()) << MAX_BODY_JOINTS;
            let already_confirmed_stopped = self.gimbal.is_stopped()
                && self.gimbal.stop_confirmed
                && (self.stop_unconfirmed_mask & gimbal_bits) == 0
                && !self.has_pending_gimbal_stop();
            self.sync_guard_lease_deadline();
            self.gimbal.cmd_slot = h.slot;
            if already_confirmed_stopped || !self.worker_alive {
                if !already_confirmed_stopped {
                    let _ = self.request_stop(
                        false,
                        true,
                        false,
                        h.slot,
                        self.body_generation(),
                        now_ns,
                    );
                }
                self.gimbal.cmd_outcome = GimbalCmdOutcome::Completed;
            } else {
                let _ =
                    self.request_stop(false, true, false, h.slot, self.body_generation(), now_ns);
                self.gimbal.cmd_outcome = GimbalCmdOutcome::Pending;
            }
            return true;
        }
        if !self.guard.allows_energization()
            || self.config.gimbal_expected_mask() == 0
            || self.has_pending_gimbal_stop()
        {
            if gf.cmd != GimbalCmdKind::KeepAlive {
                self.gimbal.cmd_slot = h.slot;
                self.gimbal.cmd_outcome = GimbalCmdOutcome::Rejected;
            }
            return false;
        }
        if gf.cmd == GimbalCmdKind::KeepAlive {
            if self.gimbal.is_stopped()
                || self
                    .gimbal_lease
                    .authorize_keep_alive(
                        h.generation,
                        h.slot,
                        now_ns,
                        h.adopt_by_ns,
                        self.max_lease_ns,
                    )
                    .is_err()
            {
                return false;
            }
            self.sync_guard_lease_deadline();
            return true;
        }
        if self
            .gimbal_lease
            .validate_ingress(h.generation, h.slot, now_ns, h.adopt_by_ns)
            .is_err()
        {
            self.gimbal.cmd_slot = h.slot;
            self.gimbal.cmd_outcome = GimbalCmdOutcome::Rejected;
            return false;
        }
        let precondition_ok = match gf.cmd {
            GimbalCmdKind::Home => self.imu.valid,
            GimbalCmdKind::Calibrate => true,
            GimbalCmdKind::Move => {
                self.gimbal.is_running() && self.validate_gimbal_targets(&gf.target_rad)
            }
            GimbalCmdKind::Stop | GimbalCmdKind::KeepAlive => unreachable!(),
        };
        if !precondition_ok {
            self.gimbal.cmd_slot = h.slot;
            self.gimbal.cmd_outcome = GimbalCmdOutcome::Rejected;
            return false;
        }

        let adopted = self.gimbal_lease.validate_and_commit_actuation(
            h.generation,
            h.slot,
            now_ns,
            h.adopt_by_ns,
            self.max_lease_ns,
        );
        debug_assert!(adopted.is_ok());
        self.sync_guard_lease_deadline();
        self.gimbal.cmd_slot = h.slot;
        self.gimbal.run_state = GimbalRunState::Running;
        self.gimbal.stop_confirmed = false;

        match gf.cmd {
            GimbalCmdKind::Home => {
                self.gimbal.commanded_rad = self.config.gimbal_home_rad;
                self.gimbal.cmd_outcome = GimbalCmdOutcome::Completed;
            }
            GimbalCmdKind::Calibrate => {
                self.gimbal.commanded_rad = self.config.gimbal_home_rad;
                self.gimbal.calibrated_mask = self.config.gimbal_expected_mask();
                self.gimbal.cmd_outcome = GimbalCmdOutcome::Completed;
            }
            GimbalCmdKind::Move => {
                let mask = self.config.gimbal_expected_mask();
                let mut filtered = self.config.gimbal_home_rad;
                for (i, slot_val) in filtered.iter_mut().enumerate().take(MAX_GIMBAL_AXES) {
                    if (mask & (1u8 << i)) != 0 {
                        *slot_val = gf.target_rad[i];
                    }
                }
                self.gimbal.commanded_rad = filtered;
                self.gimbal.cmd_outcome = GimbalCmdOutcome::Accepted;
            }
            GimbalCmdKind::Stop | GimbalCmdKind::KeepAlive => unreachable!(),
        }
        true
    }

    fn validate_gimbal_targets(&self, target_rad: &[f32; 3]) -> bool {
        if target_rad.iter().any(|v| !v.is_finite()) {
            return false;
        }
        let mask = self.config.gimbal_expected_mask();
        if mask == 0 {
            return false;
        }
        if self.worker_alive && self.config.gimbal_limits_rad.is_none() {
            return false;
        }
        if let Some(limits) = self.config.gimbal_limits_rad {
            for (i, &val) in target_rad.iter().enumerate() {
                if (mask & (1u8 << i)) == 0 {
                    continue;
                }
                let (lo, hi) = limits[i];
                if val < lo || val > hi {
                    return false;
                }
            }
        }
        true
    }

    /// Enforces independent body & gimbal watchdog lease deadlines (`now_ns >= deadline_ns`).
    pub fn poll_deadlines(&mut self, now_ns: u64) -> bool {
        let body_expired = self.body_lease.expire_if_due(now_ns).is_some();
        if body_expired {
            self.actuation.disarm();
        }
        let gimbal_expired = self.gimbal_lease.expire_if_due(now_ns).is_some();
        if body_expired || gimbal_expired {
            self.sync_guard_lease_deadline();
            let _ = self.request_stop(
                body_expired,
                gimbal_expired,
                false,
                self.slot,
                self.body_generation(),
                now_ns,
            );
            return true;
        }
        false
    }

    /// Fail-closed torque-off and generation fence when the active `ControlCore` peer disconnects.
    pub fn on_core_disconnected(&mut self, now_ns: u64) -> u64 {
        self.core_connected = false;
        self.inhibit_and_stop_all(now_ns)
    }

    /// Fail-closed full E-Stop latch when the last `EmergencyOnly` safety peer drops while energized.
    pub fn on_emergency_peer_disconnected(&mut self, now_ns: u64) -> bool {
        self.emergency_peers_connected = self.emergency_peers_connected.saturating_sub(1);
        if self.emergency_peers_connected == 0 && self.is_energized() {
            self.guard.estop_latched = true;
            self.guard.estop_epoch = self.guard.estop_epoch.saturating_add(1).max(1);
            let _ = self.inhibit_and_stop_all(now_ns);
            return true;
        }
        false
    }
}
