// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! `hal_rt` `SOCK_SEQPACKET` peer server and two-phase `EmergencyTrip` confirmation.

use std::{
    io,
    sync::{
        Arc, Condvar, Mutex,
        atomic::{AtomicBool, Ordering},
    },
    thread,
    time::{Duration, Instant},
};

use onboard_hardware_sdk::{
    clock::monotonic_ns,
    hal_rt::{HalRtChannel, HalRtFrame, PeerRole},
    transport::{FramedTransport, SeqPacketStream},
};

use crate::{hal_rt_types::SimHalCore, lock_unpoisoned};

const ESTOP_CONFIRM_WAIT_BUDGET: Duration = Duration::from_millis(80);

/// Thread-safe event notifier eliminating busy `SO_RCVTIMEO` / `thread::sleep` polling.
pub struct EventWake {
    seq: Mutex<u64>,
    cvar: Condvar,
}

impl Default for EventWake {
    fn default() -> Self {
        Self::new()
    }
}

impl EventWake {
    pub fn new() -> Self {
        Self {
            seq: Mutex::new(0),
            cvar: Condvar::new(),
        }
    }

    pub fn notify(&self) {
        let mut g = lock_unpoisoned(&self.seq);
        *g = g.saturating_add(1);
        self.cvar.notify_all();
    }

    pub fn current(&self) -> u64 {
        *lock_unpoisoned(&self.seq)
    }

    pub fn wait_since(&self, seen: u64, timeout: Duration) -> u64 {
        let g = lock_unpoisoned(&self.seq);
        if *g != seen {
            return *g;
        }
        let (guard, _) = self
            .cvar
            .wait_timeout_while(g, timeout, |cur| *cur == seen)
            .unwrap_or_else(|e| e.into_inner());
        *guard
    }
}

/// Safe `Arc<SeqPacketStream>` wrapper allowing full-duplex blocking reader + serialized publisher.
struct SharedSeqPacket(Arc<SeqPacketStream>);

impl FramedTransport for SharedSeqPacket {
    fn send_packet(&mut self, packet: &[u8]) -> io::Result<()> {
        self.0.send_packet(packet)
    }

    fn recv_packet(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        self.0.recv_packet(buf)
    }
}

type SharedTx = Arc<Mutex<HalRtChannel<SharedSeqPacket>>>;

#[derive(Clone)]
pub struct PeerRuntimeCtx {
    pub core: Arc<Mutex<SimHalCore>>,
    pub shutdown: Arc<AtomicBool>,
    pub slot_wake: Arc<EventWake>,
    pub worker_wake: Arc<EventWake>,
}

/// Publishes periodic `DeviceState` frames to `ControlCore`.
///
/// Strict lock order (`tx_mu -> core`, releasing `core` before `send_frame`) guarantees a stale
/// pre-E-Stop snapshot can never overtake a Phase-1/Phase-2 E-Stop reply on the wire.
fn spawn_control_core_publisher(
    tx_mu: SharedTx,
    ctx: PeerRuntimeCtx,
    peer_closed: Arc<AtomicBool>,
    initial_slot: u64,
) -> thread::JoinHandle<()> {
    thread::Builder::new()
        .name("sim-hal-tx".to_owned())
        .spawn(move || {
            let mut last_sent_slot = initial_slot;
            let mut seen_wake = ctx.slot_wake.current();

            while !ctx.shutdown.load(Ordering::Relaxed) && !peer_closed.load(Ordering::Acquire) {
                let state = {
                    let mut tx = lock_unpoisoned(&tx_mu);
                    let next = {
                        let guard = lock_unpoisoned(&ctx.core);
                        if guard.slot <= last_sent_slot {
                            None
                        } else {
                            last_sent_slot = guard.slot;
                            Some(guard.snapshot_state())
                        }
                    };
                    if let Some(st) = next {
                        if tx.send_frame(&HalRtFrame::DeviceState(st)).is_err() {
                            peer_closed.store(true, Ordering::Release);
                            break;
                        }
                        true
                    } else {
                        false
                    }
                };
                if !state {
                    seen_wake = ctx
                        .slot_wake
                        .wait_since(seen_wake, Duration::from_millis(100));
                }
            }
        })
        .expect("spawn sim-hal-tx thread")
}

/// Serves one `ControlCore` or `EmergencyOnly` `SOCK_SEQPACKET` peer.
pub fn serve_peer(stream: SeqPacketStream, ctx: PeerRuntimeCtx) {
    let _ = stream.set_read_timeout(Some(Duration::from_millis(250)));
    let _ = stream.set_write_timeout(Some(Duration::from_millis(20)));
    let peer_uid = stream.peer_uid().ok();
    let shared_stream = Arc::new(stream);
    let mut rx_chan = HalRtChannel::new(SharedSeqPacket(Arc::clone(&shared_stream)));
    let tx_mu: SharedTx = Arc::new(Mutex::new(HalRtChannel::new(SharedSeqPacket(Arc::clone(
        &shared_stream,
    )))));
    let mut role: Option<PeerRole> = None;
    let mut peer_conn_epoch: u64 = 0;
    let peer_closed = Arc::new(AtomicBool::new(false));
    let mut publisher: Option<thread::JoinHandle<()>> = None;

    while !ctx.shutdown.load(Ordering::Relaxed) && !peer_closed.load(Ordering::Acquire) {
        let frame = match rx_chan.recv_frame() {
            Ok(frame) => frame,
            Err(e)
                if matches!(
                    e.kind(),
                    io::ErrorKind::WouldBlock
                        | io::ErrorKind::TimedOut
                        | io::ErrorKind::Interrupted
                ) =>
            {
                continue;
            }
            Err(_) => break,
        };

        let now = monotonic_ns().max(1);
        match (role, frame) {
            (
                Some(PeerRole::ControlCore),
                f @ (HalRtFrame::ActuationFrame(_) | HalRtFrame::GimbalFrame(_)),
            ) => {
                let mut guard = lock_unpoisoned(&ctx.core);
                let _ = guard.handle_frame(PeerRole::ControlCore, f, now);
                drop(guard);
                ctx.worker_wake.notify();
            }
            (None, HalRtFrame::HelloReq(req)) => {
                // Lock order: tx_mu -> core -> release core -> send while holding tx_mu.
                let mut tx = lock_unpoisoned(&tx_mu);
                let mut guard = lock_unpoisoned(&ctx.core);
                let resp = guard.handle_hello_with_peer_uid(&req, peer_uid);
                let accepted_core = if let Some(session) = resp.outcome.session() {
                    role = Some(req.role);
                    peer_conn_epoch = session.connection_epoch;
                    (req.role == PeerRole::ControlCore)
                        .then(|| (guard.slot, HalRtFrame::DeviceState(guard.snapshot_state())))
                } else {
                    None
                };
                let rejected = resp.outcome.session().is_none();
                drop(guard);

                if tx.send_frame(&HalRtFrame::HelloResp(resp)).is_err() {
                    break;
                }
                if let Some((init_slot, init_state)) = accepted_core {
                    if tx.send_frame(&init_state).is_err() {
                        break;
                    }
                    drop(tx);
                    publisher = Some(spawn_control_core_publisher(
                        Arc::clone(&tx_mu),
                        ctx.clone(),
                        Arc::clone(&peer_closed),
                        init_slot,
                    ));
                } else if rejected {
                    break;
                }
            }
            (Some(_), HalRtFrame::EmergencyTrip(trip)) => {
                // Lock order: tx_mu -> core -> release core -> Phase-1 send under tx_mu.
                let mut tx = lock_unpoisoned(&tx_mu);
                let (phase1, pending_confirm) = {
                    let mut guard = lock_unpoisoned(&ctx.core);
                    let target_stop_seq = guard.latch_emergency_trip(trip, now);
                    let phase1 =
                        HalRtFrame::DeviceState(guard.snapshot_state_for_epoch(peer_conn_epoch));
                    let pending = guard.worker_alive.then_some(target_stop_seq);
                    (phase1, pending)
                };
                ctx.worker_wake.notify();
                let send_ok = tx.send_frame(&phase1).is_ok();
                drop(tx);
                if !send_ok {
                    break;
                }

                if let Some(target_stop_seq) = pending_confirm {
                    let deadline = Instant::now() + ESTOP_CONFIRM_WAIT_BUDGET;
                    let mut seen = ctx.slot_wake.current();
                    loop {
                        let confirmed = {
                            let g = lock_unpoisoned(&ctx.core);
                            g.confirmed_body_stop_seq >= target_stop_seq
                                && g.confirmed_gimbal_stop_seq >= target_stop_seq
                        };
                        if confirmed || Instant::now() >= deadline {
                            break;
                        }
                        let rem = deadline.saturating_duration_since(Instant::now());
                        seen = ctx
                            .slot_wake
                            .wait_since(seen, rem.min(Duration::from_millis(10)));
                    }
                    let mut tx = lock_unpoisoned(&tx_mu);
                    let phase2 =
                        lock_unpoisoned(&ctx.core).snapshot_state_for_epoch(peer_conn_epoch);
                    if tx.send_frame(&HalRtFrame::DeviceState(phase2)).is_err() {
                        break;
                    }
                }
            }
            (Some(r), f) => {
                let mut tx = lock_unpoisoned(&tx_mu);
                let reply = {
                    let mut guard = lock_unpoisoned(&ctx.core);
                    guard.handle_frame(r, f, now)
                };
                if let Some(resp) = reply
                    && tx.send_frame(&resp).is_err()
                {
                    break;
                }
            }
            (None, _) => break,
        }
    }

    peer_closed.store(true, Ordering::Release);
    ctx.slot_wake.notify();
    if let Some(handle) = publisher {
        let _ = handle.join();
    }
    match role {
        Some(PeerRole::ControlCore) => {
            let mut guard = lock_unpoisoned(&ctx.core);
            let _ = guard.on_core_disconnected(monotonic_ns());
            drop(guard);
            ctx.worker_wake.notify();
        }
        Some(PeerRole::EmergencyOnly) => {
            let mut guard = lock_unpoisoned(&ctx.core);
            let tripped = guard.on_emergency_peer_disconnected(monotonic_ns());
            drop(guard);
            if tripped {
                ctx.worker_wake.notify();
                ctx.slot_wake.notify();
            }
        }
        None => {}
    }
}
