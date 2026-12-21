// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Isolated pre-established `EmergencyTrip`-only direct HAL client (`App -> HAL`).
//!
//! Guarantees:
//! - Fail-closed when unconfigured or disconnected (`MotionGate::EmergencyUnavailable`).
//! - Immediate local latch (`< 1 ms`) + dedicated OS thread retrying `EmergencyTrip`
//!   across reconnects until hardware confirms `last_estop_trip_id` and physical stop.
//! - Async-only confirmation via `tokio::sync::watch` (never blocks Tokio workers).
//! - Single-flight RAII [`ClearGuard`] fencing concurrent clears and intervening trips.

use std::{
    path::{Path, PathBuf},
    sync::{Arc, Mutex, atomic::Ordering},
    thread::{self, JoinHandle},
    time::Duration,
};

use anyhow::{Context, Result};
use onboard_hardware_sdk::{clock::monotonic_ns, hal_rt::HalRtChannel, transport::SeqPacketStream};
use onboard_robot_control_sdk::{ControlResponse, MotionSnapshot};
use serde::Serialize;
use tokio::sync::watch;

use crate::lock_unpoisoned;

pub use super::estop_worker::PendingClearTransaction;
use super::estop_worker::{
    ActiveEmergencyChannel, CONFIRM_POLL_TIMEOUT, DesiredTrip, EmergencySlot, TripProgress,
    WRITE_TIMEOUT, WorkerTripOutcome, dial_emergency_only, run_emergency_sender_thread,
};

const CALLER_WAIT_BUDGET: Duration = Duration::from_millis(120);

/// Unified application-level ordinary motion admission gate.
///
/// Safety exits (`Stop`/`Release`/`gimbal stop`) and `emergency_stop` remain independently
/// reachable regardless of gate state.
#[derive(Clone, Copy, Debug, Eq, PartialEq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum MotionGate {
    Ready,
    #[serde(rename = "estop_latched")]
    EStopLatched,
    EmergencyUnavailable,
}

impl MotionGate {
    pub const fn is_ready(self) -> bool {
        matches!(self, Self::Ready)
    }

    pub const fn as_code(self) -> &'static str {
        match self {
            Self::Ready => "ready",
            Self::EStopLatched => "estop_latched",
            Self::EmergencyUnavailable => "estop_channel_unavailable",
        }
    }

    pub const fn as_reason(self) -> &'static str {
        match self {
            Self::Ready => "motion gate ready",
            Self::EStopLatched => "emergency stop is latched or pending clear confirmation",
            Self::EmergencyUnavailable => {
                "direct HAL emergency channel unavailable; ordinary motion inhibited"
            }
        }
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct EStopTripReceipt {
    pub trip_id: u64,
    pub sent_at_ns: u64,
    pub latch_latency_ns: u64,
    pub dispatch_latency_ns: u64,
    pub confirm_latency_ns: u64,
    pub requested: bool,
    pub dispatched: bool,
    pub hal_confirmed: bool,
    pub confirmation_unknown: bool,
    pub estop_epoch: u64,
}

impl EStopTripReceipt {
    pub const fn status_label(&self) -> &'static str {
        if self.hal_confirmed {
            "confirmed"
        } else if self.dispatched {
            "dispatched"
        } else {
            "requested"
        }
    }

    pub const fn detailed_status_label(&self) -> &'static str {
        if self.hal_confirmed {
            "confirmed"
        } else if self.dispatched {
            if self.confirmation_unknown {
                "confirmation_unknown"
            } else {
                "dispatched"
            }
        } else {
            "requested_unconfirmed"
        }
    }
}

/// Authoritative fail-closed ClearEStop ACK verifier:
/// strictly requires hardware SDK `clear_accepted()` (`clear_ack_seq != 0 && clear_reject_code == 0`),
/// monotonic sequence correlation (`clear_ack_seq > prev_ack` within the same `boot_id`),
/// `estop_epoch >= expected_estop_epoch`, and `allows_energization()`.
pub fn verify_clear_estop_snapshot(
    snap: &MotionSnapshot,
    expected_estop_epoch: u64,
    before_boot_id: u128,
    before_clear_ack_seq: u64,
) -> std::result::Result<(), &'static str> {
    if snap.safety.clear_reject_code != 0 {
        return Err("estop_clear_rejected");
    }
    let prev_ack = if before_boot_id == snap.boot_id {
        before_clear_ack_seq
    } else {
        0
    };
    if !snap.safety.clear_accepted() || snap.safety.clear_ack_seq <= prev_ack {
        return Err("estop_clear_uncorrelated");
    }
    if !snap.safety.allows_energization() || snap.safety.estop_epoch < expected_estop_epoch {
        return Err("estop_still_latched");
    }
    Ok(())
}

/// Typed outcome of [`DirectEStopClient::execute_clear_transaction`] so HTTP ingress stays a thin adapter.
pub enum ClearEStopOutcome<E> {
    Cleared {
        snap: Box<MotionSnapshot>,
        reconciled: bool,
    },
    ChannelUnavailable,
    Rejected {
        code: &'static str,
        snap: Option<Box<MotionSnapshot>>,
    },
    UnconfirmedAccepted,
    CoreResponse(ControlResponse),
    CoreError(E),
}

/// RAII single-flight E-Stop Clear guard fencing concurrent clears and intervening trips.
pub struct ClearGuard<'a> {
    estop: &'a DirectEStopClient,
    observed_trip_gen: u64,
    armed: bool,
}

impl ClearGuard<'_> {
    /// Persists an unconfirmed Clear transaction baseline `(hal_boot_id, estop_epoch,
    /// local_trip_gen, ack_baseline)` prior to sending `ControlRequest::ClearEStop`.
    ///
    /// Preserves an existing matching transaction's original `ack_baseline` across operator
    /// retries so an intervening background snapshot cannot hide the ACK advance.
    pub fn record_clear_attempt(
        &self,
        hal_boot_id: u128,
        expected_estop_epoch: u64,
        ack_baseline: u64,
    ) {
        if hal_boot_id == 0 || expected_estop_epoch == 0 {
            return;
        }
        let mut st = lock_unpoisoned(&self.estop.slot.state);
        if st.local_trip_gen != self.observed_trip_gen {
            return;
        }
        let same_tx = st.pending_clear.is_some_and(|tx| {
            tx.hal_boot_id == hal_boot_id
                && tx.expected_estop_epoch == expected_estop_epoch
                && tx.local_trip_gen == self.observed_trip_gen
        });
        if !same_tx {
            st.pending_clear = Some(PendingClearTransaction {
                hal_boot_id,
                expected_estop_epoch,
                local_trip_gen: self.observed_trip_gen,
                ack_baseline,
            });
        }
    }

    /// Completes the clear transaction and releases `latched_locally` ONLY if no intervening
    /// trip occurred, no unconfirmed trip remains, and the `EmergencyOnly` channel is connected.
    pub fn complete_cleared(mut self) -> std::result::Result<(), &'static str> {
        self.armed = false;
        let mut st = lock_unpoisoned(&self.estop.slot.state);
        st.clear_in_progress = None;
        if st.local_trip_gen != self.observed_trip_gen {
            return Err("estop_re_tripped");
        }
        if st.has_unconfirmed_trip() {
            return Err("estop_trip_unconfirmed");
        }
        if st.unconfigured || !st.connected {
            return Err("estop_channel_unavailable");
        }
        st.latched_locally = false;
        st.pending_clear = None;
        Ok(())
    }

    /// Reconciles an explicit operator Clear retry when Core rejects `ClearEStop` because HAL
    /// already cleared on an earlier unconfirmed Clear attempt.
    ///
    /// Succeeds ONLY when ALL invariants hold simultaneously against a fresh Core snapshot:
    /// same `hal_boot_id`, matching `estop_epoch`, strictly advanced `clear_ack_seq` above the
    /// persisted `ack_baseline`, hardware `clear_accepted() && allows_energization() &&
    /// !clear_required()`, unchanged `local_trip_gen`, zero unconfirmed trips, and a live
    /// direct `EmergencyOnly` channel. Never auto-clears without an explicit operator retry.
    pub fn try_reconcile_cleared(
        mut self,
        fresh_snap: &MotionSnapshot,
        expected_estop_epoch: u64,
    ) -> std::result::Result<(), &'static str> {
        self.armed = false;
        let mut st = lock_unpoisoned(&self.estop.slot.state);
        st.clear_in_progress = None;
        if st.local_trip_gen != self.observed_trip_gen {
            return Err("estop_re_tripped");
        }
        if st.has_unconfirmed_trip() {
            return Err("estop_trip_unconfirmed");
        }
        if st.unconfigured || !st.connected {
            return Err("estop_channel_unavailable");
        }
        let Some(tx) = st.pending_clear else {
            return Err("no_pending_clear_transaction");
        };
        if tx.local_trip_gen != self.observed_trip_gen {
            return Err("estop_re_tripped");
        }
        if tx.hal_boot_id == 0 || fresh_snap.hal_boot_id != tx.hal_boot_id {
            return Err("estop_clear_hal_boot_mismatch");
        }
        if expected_estop_epoch == 0
            || tx.expected_estop_epoch != expected_estop_epoch
            || fresh_snap.safety.estop_epoch != expected_estop_epoch
        {
            return Err("estop_clear_epoch_mismatch");
        }
        if fresh_snap.safety.clear_reject_code != 0
            || !fresh_snap.safety.clear_accepted()
            || fresh_snap.safety.clear_ack_seq <= tx.ack_baseline
        {
            return Err("estop_clear_uncorrelated");
        }
        if fresh_snap.safety.estop_latched
            || fresh_snap.clear_required()
            || !fresh_snap.safety.allows_energization()
        {
            return Err("estop_still_latched");
        }
        st.latched_locally = false;
        st.pending_clear = None;
        Ok(())
    }
}

impl Drop for ClearGuard<'_> {
    fn drop(&mut self) {
        if self.armed {
            lock_unpoisoned(&self.estop.slot.state).clear_in_progress = None;
        }
    }
}

/// Async confirmation handle returned by [`DirectEStopClient::begin_trip_async`] after
/// immediate local latch.
pub struct PendingAsyncTrip {
    trip_id: u64,
    start_ns: u64,
    latch_latency_ns: u64,
    rx: Option<watch::Receiver<TripProgress>>,
}

impl PendingAsyncTrip {
    pub const fn trip_id(&self) -> u64 {
        self.trip_id
    }

    /// Awaits bounded HAL Phase 1/2 confirmation without blocking Tokio worker threads.
    pub async fn wait(self) -> EStopTripReceipt {
        let outcome = match self.rx {
            Some(mut rx) => {
                let target_id = self.trip_id;
                let fut = async move {
                    loop {
                        let cur = *rx.borrow_and_update();
                        if cur.trip_id >= target_id {
                            return cur.outcome;
                        }
                        if rx.changed().await.is_err() {
                            return WorkerTripOutcome::undispatched(
                                monotonic_ns().saturating_sub(self.start_ns),
                            );
                        }
                    }
                };
                tokio::time::timeout(CALLER_WAIT_BUDGET, fut)
                    .await
                    .unwrap_or_else(|_| {
                        WorkerTripOutcome::undispatched(
                            monotonic_ns().saturating_sub(self.start_ns),
                        )
                    })
            }
            None => WorkerTripOutcome::undispatched(monotonic_ns().saturating_sub(self.start_ns)),
        };
        EStopTripReceipt {
            trip_id: self.trip_id,
            sent_at_ns: self.start_ns,
            latch_latency_ns: self.latch_latency_ns,
            dispatch_latency_ns: outcome.dispatch_latency_ns,
            confirm_latency_ns: outcome.confirm_latency_ns,
            requested: true,
            dispatched: outcome.dispatched,
            hal_confirmed: outcome.hal_confirmed,
            confirmation_unknown: outcome.confirmation_unknown,
            estop_epoch: outcome.estop_epoch,
        }
    }
}

pub struct DirectEStopClient {
    socket_path: Option<PathBuf>,
    slot: Arc<EmergencySlot>,
    has_worker: bool,
    worker: Mutex<Option<JoinHandle<()>>>,
}

impl DirectEStopClient {
    /// Creates an unconditionally fail-closed client without an active socket.
    pub fn disconnected(socket_path: Option<PathBuf>) -> Self {
        let unconfigured = socket_path.is_none();
        Self {
            socket_path,
            slot: Arc::new(EmergencySlot::new(unconfigured, false)),
            has_worker: false,
            worker: Mutex::new(None),
        }
    }

    /// Pre-establishes the `EmergencyOnly` `SOCK_SEQPACKET` connection at startup (verifying
    /// optional `expected_hal_uid` via kernel `SO_PEERCRED`) and spawns the dedicated sender thread.
    pub fn connect_preestablished(
        socket_path: &Path,
        expected_hal_uid: Option<u32>,
    ) -> Result<Self> {
        let active = dial_emergency_only(socket_path, expected_hal_uid)?;
        Self::spawn_with_channel(Some(socket_path.to_path_buf()), expected_hal_uid, active)
    }

    /// Wraps an already-connected `SeqPacketStream` inside the dedicated sender thread
    /// (fail-closed `requires_gimbal_evidence = true` when handshake was not negotiated).
    pub fn from_stream(stream: SeqPacketStream) -> Result<Self> {
        let _ = stream.set_read_timeout(Some(CONFIRM_POLL_TIMEOUT));
        let _ = stream.set_write_timeout(Some(WRITE_TIMEOUT));
        Self::spawn_with_channel(
            None,
            None,
            ActiveEmergencyChannel {
                chan: HalRtChannel::new(stream),
                expected_epoch: None,
                requires_gimbal_evidence: true,
            },
        )
    }

    fn spawn_with_channel(
        socket_path: Option<PathBuf>,
        expected_hal_uid: Option<u32>,
        initial_channel: ActiveEmergencyChannel,
    ) -> Result<Self> {
        let slot = Arc::new(EmergencySlot::new(false, true));
        let worker_slot = Arc::clone(&slot);
        let worker_path = socket_path.clone();
        let handle = thread::Builder::new()
            .name("robot-app-estop".into())
            .spawn(move || {
                run_emergency_sender_thread(
                    worker_slot,
                    worker_path,
                    expected_hal_uid,
                    Some(initial_channel),
                );
            })
            .context("spawn dedicated emergency sender thread")?;
        Ok(Self {
            socket_path,
            slot,
            has_worker: true,
            worker: Mutex::new(Some(handle)),
        })
    }

    pub fn is_latched_locally(&self) -> bool {
        lock_unpoisoned(&self.slot.state).latched_locally
    }

    pub fn has_configured_socket(&self) -> bool {
        self.socket_path.is_some()
    }

    pub fn has_unconfirmed_trip(&self) -> bool {
        lock_unpoisoned(&self.slot.state).has_unconfirmed_trip()
    }

    pub fn is_armed_and_connected(&self) -> bool {
        let st = lock_unpoisoned(&self.slot.state);
        !st.unconfigured && st.connected
    }

    /// Unified ordinary-motion admission gate: never returns `Ready` without an armed,
    /// connected `EmergencyOnly` channel and zero local/pending E-Stop latches.
    pub fn motion_gate(&self) -> MotionGate {
        let st = lock_unpoisoned(&self.slot.state);
        if st.unconfigured || !st.connected {
            MotionGate::EmergencyUnavailable
        } else if st.latched_locally || st.has_unconfirmed_trip() || st.clear_in_progress.is_some()
        {
            MotionGate::EStopLatched
        } else {
            MotionGate::Ready
        }
    }

    /// Begins a single-flight E-Stop Clear transaction bound to the current `local_trip_gen`.
    pub fn begin_clear(&self) -> std::result::Result<ClearGuard<'_>, &'static str> {
        let mut st = lock_unpoisoned(&self.slot.state);
        if st.clear_in_progress.is_some() {
            return Err("clear_already_in_progress");
        }
        if st.unconfigured || !st.connected {
            return Err("estop_channel_unavailable");
        }
        if st.has_unconfirmed_trip() {
            return Err("estop_trip_unconfirmed");
        }
        let observed_trip_gen = st.local_trip_gen;
        st.clear_in_progress = Some(observed_trip_gen);
        Ok(ClearGuard {
            estop: self,
            observed_trip_gen,
            armed: true,
        })
    }

    /// Executes the complete single-flight ClearEStop transaction including retry reconciliation
    /// against an earlier unconfirmed Clear attempt, returning a typed [`ClearEStopOutcome`].
    pub fn execute_clear_transaction<E>(
        &self,
        expected_estop_epoch: u64,
        before_snap: Option<MotionSnapshot>,
        send_clear: impl FnOnce(u64) -> std::result::Result<ControlResponse, E>,
        ingest_snapshot: impl Fn(&MotionSnapshot) -> bool,
        refresh_safety_snapshot: impl FnOnce() -> Option<MotionSnapshot>,
        refresh_ordinary_snapshot: impl FnOnce(),
    ) -> ClearEStopOutcome<E> {
        let guard = match self.begin_clear() {
            Ok(g) => g,
            Err("estop_channel_unavailable") => return ClearEStopOutcome::ChannelUnavailable,
            Err(code) => return ClearEStopOutcome::Rejected { code, snap: None },
        };
        let before_clear_ack_seq = before_snap.as_ref().map_or(0, |b| b.safety.clear_ack_seq);
        let before_boot_id = before_snap.as_ref().map_or(0, |b| b.boot_id);
        let before_hal_boot_id = before_snap.as_ref().map_or(0, |b| b.hal_boot_id);
        guard.record_clear_attempt(
            before_hal_boot_id,
            expected_estop_epoch,
            before_clear_ack_seq,
        );

        match send_clear(expected_estop_epoch) {
            Ok(ControlResponse::Snapshot(snap)) => {
                // P1-25: NEVER accept a snapshot rejected by SnapshotCommitState as ClearEStop proof!
                if !ingest_snapshot(&snap) {
                    drop(guard);
                    return ClearEStopOutcome::Rejected {
                        code: "stale_estop_snapshot",
                        snap: Some(snap),
                    };
                }
                match verify_clear_estop_snapshot(
                    &snap,
                    expected_estop_epoch,
                    before_boot_id,
                    before_clear_ack_seq,
                ) {
                    Ok(()) => match guard.complete_cleared() {
                        Ok(()) => ClearEStopOutcome::Cleared {
                            snap,
                            reconciled: false,
                        },
                        Err("estop_channel_unavailable") => ClearEStopOutcome::ChannelUnavailable,
                        Err(code) => ClearEStopOutcome::Rejected {
                            code,
                            snap: Some(snap),
                        },
                    },
                    Err("estop_clear_uncorrelated") => {
                        match guard.try_reconcile_cleared(&snap, expected_estop_epoch) {
                            Ok(()) => ClearEStopOutcome::Cleared {
                                snap,
                                reconciled: true,
                            },
                            Err(_) => ClearEStopOutcome::Rejected {
                                code: "estop_clear_uncorrelated",
                                snap: Some(snap),
                            },
                        }
                    }
                    Err(code) => {
                        drop(guard);
                        ClearEStopOutcome::Rejected {
                            code,
                            snap: Some(snap),
                        }
                    }
                }
            }
            Ok(ControlResponse::Accepted { .. }) => {
                refresh_ordinary_snapshot();
                drop(guard);
                ClearEStopOutcome::UnconfirmedAccepted
            }
            Ok(other @ ControlResponse::Rejected { .. }) => {
                if let Some(fresh_snap) = refresh_safety_snapshot()
                    && guard
                        .try_reconcile_cleared(&fresh_snap, expected_estop_epoch)
                        .is_ok()
                {
                    return ClearEStopOutcome::Cleared {
                        snap: Box::new(fresh_snap),
                        reconciled: true,
                    };
                }
                ClearEStopOutcome::CoreResponse(other)
            }
            Ok(other) => {
                refresh_ordinary_snapshot();
                drop(guard);
                ClearEStopOutcome::CoreResponse(other)
            }
            Err(e) => {
                drop(guard);
                ClearEStopOutcome::CoreError(e)
            }
        }
    }

    /// Immediately latches locally (`< 1 ms`) and enqueues an async confirmation handle so
    /// callers can run parallel defense-in-depth cleanup before awaiting HAL confirmation.
    pub fn begin_trip_async(&self, reason_code: u16) -> PendingAsyncTrip {
        let start_ns = monotonic_ns();
        let rx = self.has_worker.then(|| self.slot.confirm_tx.subscribe());
        let mut st = lock_unpoisoned(&self.slot.state);
        st.latched_locally = true;
        st.local_trip_gen = st.local_trip_gen.saturating_add(1);
        st.pending_clear = None;
        st.trip_seq = st.trip_seq.saturating_add(1);
        let trip_id = st.trip_seq;
        let latch_latency_ns = monotonic_ns().saturating_sub(start_ns);
        if st.desired_trip.is_none_or(|cur| trip_id > cur.trip_id) {
            st.desired_trip = Some(DesiredTrip {
                trip_id,
                reason_code,
                sent_at_ns: start_ns,
            });
        }
        drop(st);
        self.slot.wake.notify_all();
        PendingAsyncTrip {
            trip_id,
            start_ns,
            latch_latency_ns,
            rx,
        }
    }

    /// Non-blocking async E-Stop trigger: latches immediately and awaits bounded HAL confirmation.
    pub async fn trip_and_wait(&self, reason_code: u16) -> EStopTripReceipt {
        self.begin_trip_async(reason_code).wait().await
    }
}

impl Drop for DirectEStopClient {
    fn drop(&mut self) {
        self.slot.shutdown.store(true, Ordering::Release);
        self.slot.wake.notify_all();
        if let Ok(mut w) = self.worker.lock()
            && let Some(handle) = w.take()
        {
            let _ = handle.join();
        }
    }
}
