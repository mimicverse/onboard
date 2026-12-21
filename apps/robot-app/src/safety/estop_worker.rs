// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Dedicated OS worker thread and persistent-intent state machine for direct HAL E-Stop.
//!
//! Guarantees:
//! - Bounded `50 ms` idle condvar wait + non-blocking socket liveness probe so dead/replaced
//!   `EmergencyOnly` channels immediately raise `MotionGate::EmergencyUnavailable`.
//! - Persistent `desired_trip` intent retried every `25 ms` across reconnects until hardware
//!   confirms `last_estop_trip_id == trip_id` and physical stop (reconnect NEVER discards
//!   `desired_trip` or clears `latched_locally`).
//! - Two-phase confirmation wait (`100 ms` total budget, `15 ms` polls) broadcasting completion
//!   via `tokio::sync::watch` without tearing down healthy sockets on timeout.

use std::{
    io,
    path::{Path, PathBuf},
    sync::{
        Arc, Condvar, Mutex,
        atomic::{AtomicBool, AtomicU64, Ordering},
    },
    time::Duration,
};

use anyhow::{Context, Result, bail};
use onboard_hardware_sdk::{
    clock::monotonic_ns,
    hal_rt::{
        DeviceEpoch, DeviceState, EmergencyTrip, HAL_CAP_EMERGENCY_DIRECT, HAL_CAP_GIMBAL,
        HAL_RT_PROTOCOL_VERSION, HalRtChannel, HalRtFrame, HelloReq, PeerRole,
    },
    transport::{PeerCredentialTransport, SeqPacketStream},
};
use tokio::sync::watch;

use crate::lock_unpoisoned;

static ESTOP_BOOT_SALT: AtomicU64 = AtomicU64::new(0);

fn seed_boot_trip_prefix() -> u64 {
    let salt = ESTOP_BOOT_SALT
        .fetch_add(1, Ordering::Relaxed)
        .wrapping_add(1);
    let mix = monotonic_ns().wrapping_mul(0x9E37_79B9_7F4A_7C15)
        ^ (u64::from(std::process::id()) << 16)
        ^ salt;
    ((mix & 0xFFFF_FFFF).max(1)) << 32
}

#[derive(Clone, Copy, Debug)]
pub(super) struct DesiredTrip {
    pub trip_id: u64,
    pub reason_code: u16,
    pub sent_at_ns: u64,
}

#[derive(Clone, Copy, Debug, Default)]
pub(super) struct WorkerTripOutcome {
    pub dispatched: bool,
    pub dispatch_latency_ns: u64,
    pub hal_confirmed: bool,
    pub confirmation_unknown: bool,
    pub confirm_latency_ns: u64,
    pub estop_epoch: u64,
}

impl WorkerTripOutcome {
    pub(super) const fn undispatched(dispatch_latency_ns: u64) -> Self {
        Self {
            dispatched: false,
            dispatch_latency_ns,
            hal_confirmed: false,
            confirmation_unknown: true,
            confirm_latency_ns: 0,
            estop_epoch: 0,
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub(super) struct TripProgress {
    pub trip_id: u64,
    pub outcome: WorkerTripOutcome,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct PendingClearTransaction {
    pub hal_boot_id: u128,
    pub expected_estop_epoch: u64,
    pub local_trip_gen: u64,
    pub ack_baseline: u64,
}

pub(super) struct SlotState {
    pub unconfigured: bool,
    pub connected: bool,
    pub latched_locally: bool,
    pub local_trip_gen: u64,
    pub trip_seq: u64,
    pub desired_trip: Option<DesiredTrip>,
    pub confirmed_trip_id: u64,
    pub clear_in_progress: Option<u64>,
    pub pending_clear: Option<PendingClearTransaction>,
}

impl SlotState {
    fn new(unconfigured: bool, connected: bool) -> Self {
        Self {
            unconfigured,
            connected,
            latched_locally: false,
            local_trip_gen: 0,
            trip_seq: seed_boot_trip_prefix(),
            desired_trip: None,
            confirmed_trip_id: 0,
            clear_in_progress: None,
            pending_clear: None,
        }
    }

    pub(super) fn has_unconfirmed_trip(&self) -> bool {
        self.desired_trip
            .is_some_and(|d| d.trip_id > self.confirmed_trip_id)
    }
}

pub(super) struct EmergencySlot {
    pub state: Mutex<SlotState>,
    pub wake: Condvar,
    pub shutdown: AtomicBool,
    pub confirm_tx: watch::Sender<TripProgress>,
}

impl EmergencySlot {
    pub(super) fn new(unconfigured: bool, connected: bool) -> Self {
        let (confirm_tx, _rx) = watch::channel(TripProgress::default());
        Self {
            state: Mutex::new(SlotState::new(unconfigured, connected)),
            wake: Condvar::new(),
            shutdown: AtomicBool::new(false),
            confirm_tx,
        }
    }
}

const CONFIRM_TOTAL_BUDGET_NS: u64 = 100_000_000;
pub(super) const CONFIRM_POLL_TIMEOUT: Duration = Duration::from_millis(15);
const LIVENESS_POLL_INTERVAL: Duration = Duration::from_millis(50);
const UNCONFIRMED_RETRY_INTERVAL: Duration = Duration::from_millis(25);
const MIN_RETRY_WAIT: Duration = Duration::from_millis(1);
const IDLE_RECONNECT_BACKOFF: Duration = Duration::from_millis(250);
pub(super) const WRITE_TIMEOUT: Duration = Duration::from_millis(5);

pub(super) struct ActiveEmergencyChannel {
    pub chan: HalRtChannel<SeqPacketStream>,
    pub expected_epoch: Option<DeviceEpoch>,
    pub requires_gimbal_evidence: bool,
}

enum FrameMatch {
    Unrelated,
    Phase1Receipt { estop_epoch: u64 },
    Phase2Confirmed { estop_epoch: u64 },
}

fn evaluate_estop_state(
    state: &DeviceState,
    expected_epoch: Option<DeviceEpoch>,
    trip_id: u64,
    requires_gimbal_evidence: bool,
) -> FrameMatch {
    let epoch_ok = expected_epoch.is_none_or(|ep| {
        state.epoch.hal_boot_id == ep.hal_boot_id
            && state.epoch.connection_epoch >= ep.connection_epoch
    });
    if !epoch_ok || state.safety.last_estop_trip_id != trip_id {
        return FrameMatch::Unrelated;
    }
    let gimbal_ok = if requires_gimbal_evidence {
        state.gimbal.is_stopped() && state.gimbal.stop_confirmed
    } else {
        state.gimbal.valid_mask == 0
    };
    if state.safety.estop_latched
        && state.body.torque_on_mask == 0
        && state.safety.unconfirmed_mask == 0
        && gimbal_ok
    {
        FrameMatch::Phase2Confirmed {
            estop_epoch: state.safety.estop_epoch,
        }
    } else if state.safety.estop_latched {
        FrameMatch::Phase1Receipt {
            estop_epoch: state.safety.estop_epoch,
        }
    } else {
        FrameMatch::Unrelated
    }
}

fn probe_channel_liveness(
    active: &mut ActiveEmergencyChannel,
    check_trip_id: Option<u64>,
) -> (bool, Option<u64>) {
    if active.chan.transport().set_nonblocking(true).is_err() {
        return (false, None);
    }
    let mut alive = true;
    let mut confirmed_epoch = None;
    for _ in 0..16 {
        match active.chan.recv_frame() {
            Ok(HalRtFrame::DeviceState(state)) => {
                if let Some(tid) = check_trip_id
                    && let FrameMatch::Phase2Confirmed { estop_epoch } = evaluate_estop_state(
                        &state,
                        active.expected_epoch,
                        tid,
                        active.requires_gimbal_evidence,
                    )
                {
                    confirmed_epoch = Some(estop_epoch);
                }
            }
            Ok(_) => {}
            Err(e) if e.kind() == io::ErrorKind::WouldBlock => break,
            Err(_) => {
                alive = false;
                break;
            }
        }
    }
    if active.chan.transport().set_nonblocking(false).is_err() {
        alive = false;
    }
    (alive, confirmed_epoch)
}

fn wait_for_pending_trip(
    slot: &EmergencySlot,
    has_channel: bool,
    has_socket_path: bool,
    last_retry_ns: u64,
    last_dispatched_trip_id: u64,
) -> Option<DesiredTrip> {
    let mut guard = lock_unpoisoned(&slot.state);
    let retry_interval_ns =
        u64::try_from(UNCONFIRMED_RETRY_INTERVAL.as_nanos()).unwrap_or(u64::MAX);
    let min_wait_ns = u64::try_from(MIN_RETRY_WAIT.as_nanos()).unwrap_or(1_000_000);
    loop {
        if slot.shutdown.load(Ordering::Acquire) {
            return None;
        }
        if let Some(desired) = guard.desired_trip
            && desired.trip_id > guard.confirmed_trip_id
        {
            let elapsed_ns = monotonic_ns().saturating_sub(last_retry_ns);
            if desired.trip_id > last_dispatched_trip_id || elapsed_ns >= retry_interval_ns {
                return Some(desired);
            }
            let rem_ns = retry_interval_ns.saturating_sub(elapsed_ns);
            let (g, _) = slot
                .wake
                .wait_timeout(guard, Duration::from_nanos(rem_ns.max(min_wait_ns)))
                .unwrap_or_else(|e| e.into_inner());
            guard = g;
            continue;
        }
        let wait_dur = if has_channel || !has_socket_path {
            LIVENESS_POLL_INTERVAL
        } else {
            IDLE_RECONNECT_BACKOFF
        };
        let (g, _) = slot
            .wake
            .wait_timeout(guard, wait_dur)
            .unwrap_or_else(|e| e.into_inner());
        guard = g;
        if slot.shutdown.load(Ordering::Acquire) {
            return None;
        }
        if let Some(desired) = guard.desired_trip
            && desired.trip_id > guard.confirmed_trip_id
        {
            return Some(desired);
        }
        return None;
    }
}

/// Sends `req` over `conn` and awaits two-phase HAL confirmation within `CONFIRM_TOTAL_BUDGET_NS`.
/// Returns `(outcome, drop_channel)` with zero heap allocations.
fn dispatch_and_confirm(
    conn: &mut ActiveEmergencyChannel,
    req: DesiredTrip,
    shutdown: &AtomicBool,
) -> (WorkerTripOutcome, bool) {
    let (alive, already_confirmed) = probe_channel_liveness(conn, Some(req.trip_id));
    if !alive {
        return (WorkerTripOutcome::undispatched(0), true);
    }
    if let Some(estop_epoch) = already_confirmed {
        return (
            WorkerTripOutcome {
                dispatched: true,
                dispatch_latency_ns: 0,
                hal_confirmed: true,
                confirmation_unknown: false,
                confirm_latency_ns: 0,
                estop_epoch,
            },
            false,
        );
    }

    let frame = HalRtFrame::EmergencyTrip(EmergencyTrip {
        trip_id: req.trip_id,
        reason_code: req.reason_code,
        sent_at_ns: req.sent_at_ns,
    });
    let send_t0 = monotonic_ns();
    if conn.chan.send_frame(&frame).is_err() {
        return (WorkerTripOutcome::undispatched(0), true);
    }
    let send_done = monotonic_ns();
    let dispatch_latency_ns = send_done.saturating_sub(send_t0);
    let _ = conn
        .chan
        .transport()
        .set_read_timeout(Some(CONFIRM_POLL_TIMEOUT));

    let mut phase1_epoch = 0u64;
    let mut drop_channel = false;
    while !shutdown.load(Ordering::Acquire) {
        match conn.chan.recv_frame() {
            Ok(HalRtFrame::DeviceState(state)) => {
                match evaluate_estop_state(
                    &state,
                    conn.expected_epoch,
                    req.trip_id,
                    conn.requires_gimbal_evidence,
                ) {
                    FrameMatch::Phase2Confirmed { estop_epoch } => {
                        return (
                            WorkerTripOutcome {
                                dispatched: true,
                                dispatch_latency_ns,
                                hal_confirmed: true,
                                confirmation_unknown: false,
                                confirm_latency_ns: monotonic_ns().saturating_sub(send_done),
                                estop_epoch,
                            },
                            false,
                        );
                    }
                    FrameMatch::Phase1Receipt { estop_epoch } => {
                        phase1_epoch = estop_epoch;
                    }
                    FrameMatch::Unrelated => {}
                }
            }
            Ok(_) => {}
            Err(e)
                if matches!(
                    e.kind(),
                    io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut
                ) => {}
            Err(_) => {
                drop_channel = true;
                break;
            }
        }
        if monotonic_ns().saturating_sub(send_done) >= CONFIRM_TOTAL_BUDGET_NS {
            break;
        }
    }

    (
        WorkerTripOutcome {
            dispatched: true,
            dispatch_latency_ns,
            hal_confirmed: false,
            confirmation_unknown: true,
            confirm_latency_ns: 0,
            estop_epoch: phase1_epoch,
        },
        drop_channel,
    )
}

pub(super) fn run_emergency_sender_thread(
    slot: Arc<EmergencySlot>,
    socket_path: Option<PathBuf>,
    expected_hal_uid: Option<u32>,
    mut active: Option<ActiveEmergencyChannel>,
) {
    let mut last_reconnect_attempt_ns = 0u64;
    let mut last_retry_ns = 0u64;
    let mut last_dispatched_trip_id = 0u64;

    loop {
        if slot.shutdown.load(Ordering::Acquire) {
            break;
        }

        let desired_opt = wait_for_pending_trip(
            &slot,
            active.is_some(),
            socket_path.is_some(),
            last_retry_ns,
            last_dispatched_trip_id,
        );
        if slot.shutdown.load(Ordering::Acquire) {
            break;
        }

        let Some(req) = desired_opt else {
            if let Some(conn) = active.as_mut() {
                let (alive, _) = probe_channel_liveness(conn, None);
                if !alive {
                    active = None;
                }
                lock_unpoisoned(&slot.state).connected = alive;
            } else if let Some(path) = &socket_path {
                let now = monotonic_ns();
                if now.saturating_sub(last_reconnect_attempt_ns)
                    >= IDLE_RECONNECT_BACKOFF.as_nanos() as u64
                {
                    last_reconnect_attempt_ns = now;
                    if let Ok(conn) = dial_emergency_only(path, expected_hal_uid) {
                        active = Some(conn);
                        lock_unpoisoned(&slot.state).connected = true;
                    }
                }
            }
            continue;
        };

        if active.is_none()
            && let Some(path) = &socket_path
        {
            let now = monotonic_ns();
            if now.saturating_sub(last_reconnect_attempt_ns)
                >= UNCONFIRMED_RETRY_INTERVAL.as_nanos() as u64
            {
                last_reconnect_attempt_ns = now;
                if let Ok(conn) = dial_emergency_only(path, expected_hal_uid) {
                    active = Some(conn);
                    lock_unpoisoned(&slot.state).connected = true;
                }
            }
        }

        let (outcome, drop_channel) = match active.as_mut() {
            Some(conn) => dispatch_and_confirm(conn, req, &slot.shutdown),
            None => (WorkerTripOutcome::undispatched(0), false),
        };

        if drop_channel {
            active = None;
        }
        last_retry_ns = monotonic_ns();
        last_dispatched_trip_id = last_dispatched_trip_id.max(req.trip_id);

        {
            let mut st = lock_unpoisoned(&slot.state);
            if drop_channel || active.is_none() {
                st.connected = false;
            } else if outcome.hal_confirmed {
                st.connected = true;
            }
            if outcome.hal_confirmed {
                st.confirmed_trip_id = st.confirmed_trip_id.max(req.trip_id);
                if st
                    .desired_trip
                    .is_some_and(|d| d.trip_id <= st.confirmed_trip_id)
                {
                    st.desired_trip = None;
                }
            }
        }
        let _ = slot.confirm_tx.send(TripProgress {
            trip_id: req.trip_id,
            outcome,
        });
    }
}

pub(super) fn dial_emergency_only(
    path: &Path,
    expected_hal_uid: Option<u32>,
) -> Result<ActiveEmergencyChannel> {
    let stream = SeqPacketStream::connect(path)
        .with_context(|| format!("connect direct EmergencyOnly socket {}", path.display()))?;
    if let Some(uid) = expected_hal_uid {
        stream
            .verify_peer_uid(uid)
            .with_context(|| format!("HAL peer UID mismatch on {}", path.display()))?;
    }
    stream.set_read_timeout(Some(CONFIRM_POLL_TIMEOUT))?;
    stream.set_write_timeout(Some(WRITE_TIMEOUT))?;
    let mut chan = HalRtChannel::new(stream);
    let req = HelloReq {
        protocol_version: HAL_RT_PROTOCOL_VERSION,
        role: PeerRole::EmergencyOnly,
        client_boot_id: u128::from(monotonic_ns()).max(1),
        requested_capabilities: HAL_CAP_EMERGENCY_DIRECT,
        platform_digest: [0u8; 32],
        approval_digest: [0u8; 32],
        catalog_generation: 0,
    };
    chan.send_frame(&HalRtFrame::HelloReq(req))?;
    match chan.recv_frame()? {
        HalRtFrame::HelloResp(resp) => {
            let binding = resp.verify_against(&req).map_err(|reason| {
                anyhow::anyhow!("hardware E-Stop handshake rejected: {reason}")
            })?;
            Ok(ActiveEmergencyChannel {
                chan,
                expected_epoch: Some(DeviceEpoch {
                    hal_boot_id: binding.hal_boot_id,
                    connection_epoch: binding.connection_epoch,
                }),
                requires_gimbal_evidence: (binding.capabilities & HAL_CAP_GIMBAL) != 0,
            })
        }
        _ => bail!("unexpected response during hardware E-Stop handshake"),
    }
}
