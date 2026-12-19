// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Layer-3.5 `AgentSessionHub` extracted cleanly out of Layer-0 `AuthorityGate`:
//! owns the Agent UDS SSE transport channel, idempotency table, monotonic reply history &
//! broadcast fan-out, and turn/execution sequences so Agent transport traffic NEVER contends
//! on the Layer-0 safety authority mutex.

use std::{
    collections::VecDeque,
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, AtomicU64, Ordering},
    },
};

use bytes::Bytes;
use onboard_hardware_sdk::clock::monotonic_ns;
use serde::Serialize;
use serde_json::{Value, json};
use tokio::sync::{broadcast, mpsc, oneshot};

use crate::{
    lock_unpoisoned,
    media::{MediaService, RobotPreview},
    motion::TelemetrySampler,
    ports::RobotTopology,
    safety::{
        authority::{AuthorityGate, AuthorityTransitionEvent, CancellationFence},
        estop::DirectEStopClient,
    },
    tasks::TaskExecutor,
};

const MAX_IDEMPOTENCY_ENTRIES: usize = 128;
const MAX_REPLY_HISTORY: usize = 64;
const SSE_CHANNEL_CAPACITY: usize = 64;
const REPLY_BROADCAST_CAPACITY: usize = 64;

/// Concrete Layer-3.5 dependency bundle for the Agent UDS server (mirroring `VoiceSessionDeps`),
/// replacing the single-impl `AgentAppView` trait and keeping Layer-3.5 `agent` strictly acyclic
/// from Layer-4 `bootstrap`.
pub struct AgentServerDeps {
    pub instance_id: String,
    pub read_only: bool,
    pub estop: Arc<DirectEStopClient>,
    pub authority: Arc<AuthorityGate>,
    pub agent_hub: Arc<AgentSessionHub>,
    pub topology: Arc<RobotTopology>,
    pub sampler: Arc<TelemetrySampler>,
    pub tasks: Arc<TaskExecutor>,
    pub media: Arc<MediaService>,
    pub robot_preview: Option<Arc<RobotPreview>>,
    capability_rev_cache: Mutex<Option<(u128, u128, Arc<str>)>>,
}

impl AgentServerDeps {
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        instance_id: String,
        read_only: bool,
        estop: Arc<DirectEStopClient>,
        authority: Arc<AuthorityGate>,
        agent_hub: Arc<AgentSessionHub>,
        topology: Arc<RobotTopology>,
        sampler: Arc<TelemetrySampler>,
        tasks: Arc<TaskExecutor>,
        media: Arc<MediaService>,
        robot_preview: Option<Arc<RobotPreview>>,
    ) -> Self {
        Self {
            instance_id,
            read_only,
            estop,
            authority,
            agent_hub,
            topology,
            sampler,
            tasks,
            media,
            robot_preview,
            capability_rev_cache: Mutex::new(None),
        }
    }

    pub fn resolved_platform_digest(&self) -> [u8; 32] {
        self.sampler.resolved_platform_digest()
    }

    pub(crate) fn cached_capability_revision(
        &self,
        boot_id: u128,
        hal_boot_id: u128,
    ) -> Option<Arc<str>> {
        let guard = lock_unpoisoned(&self.capability_rev_cache);
        guard
            .as_ref()
            .filter(|(b, h, _)| *b == boot_id && *h == hal_boot_id)
            .map(|(_, _, rev)| Arc::clone(rev))
    }

    pub(crate) fn store_capability_revision(
        &self,
        boot_id: u128,
        hal_boot_id: u128,
        rev: Arc<str>,
    ) {
        *lock_unpoisoned(&self.capability_rev_cache) = Some((boot_id, hal_boot_id, rev));
    }
}

/// Agent reply event broadcast to both `/api/events` SSE (`event: agent_reply`)
/// and Realtime Voice Thin Chat-Supervisor.
#[derive(Clone, Debug, Serialize)]
pub struct AgentReplyEvent {
    pub reply_seq: u64,
    pub turn_id: String,
    pub control_epoch: u64,
    pub kind: String,
    pub text: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub speech_text: Option<String>,
    pub done: bool,
    pub ts_ns: u64,
}

pub enum IdempotencyReservation {
    Fresh,
    InFlight,
    Replay(u16, Value),
    Conflict,
}

#[derive(Clone, Debug)]
enum IdempotencyRecordState {
    InFlight,
    Completed { status: u16, response_json: Value },
}

#[derive(Clone, Debug)]
struct IdempotencyEntry {
    request_id: String,
    tool: String,
    args_fingerprint: String,
    state: IdempotencyRecordState,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum SsePushErr {
    Disconnected,
    Full,
}

#[derive(Default)]
struct IdempotencyTable {
    entries: VecDeque<IdempotencyEntry>,
}

impl IdempotencyTable {
    fn reserve(
        &mut self,
        request_id: &str,
        tool: &str,
        args_fingerprint: &str,
    ) -> IdempotencyReservation {
        for entry in &self.entries {
            if entry.request_id == request_id {
                if entry.tool != tool || entry.args_fingerprint != args_fingerprint {
                    return IdempotencyReservation::Conflict;
                }
                return match &entry.state {
                    IdempotencyRecordState::InFlight => IdempotencyReservation::InFlight,
                    IdempotencyRecordState::Completed {
                        status,
                        response_json,
                    } => IdempotencyReservation::Replay(*status, response_json.clone()),
                };
            }
        }
        if self.entries.len() >= MAX_IDEMPOTENCY_ENTRIES {
            self.entries.pop_front();
        }
        self.entries.push_back(IdempotencyEntry {
            request_id: request_id.to_owned(),
            tool: tool.to_owned(),
            args_fingerprint: args_fingerprint.to_owned(),
            state: IdempotencyRecordState::InFlight,
        });
        IdempotencyReservation::Fresh
    }

    fn complete(&mut self, request_id: &str, status: u16, response_json: Value) {
        if let Some(entry) = self
            .entries
            .iter_mut()
            .rev()
            .find(|e| e.request_id == request_id)
        {
            entry.state = IdempotencyRecordState::Completed {
                status,
                response_json,
            };
        }
    }

    fn cancel(&mut self, request_id: &str) {
        if let Some(pos) = self.entries.iter().rposition(|e| {
            e.request_id == request_id && matches!(e.state, IdempotencyRecordState::InFlight)
        }) {
            self.entries.remove(pos);
        }
    }
}

#[derive(Default)]
struct ReplyHistory {
    next_seq: u64,
    replies: VecDeque<AgentReplyEvent>,
}

impl ReplyHistory {
    fn push(&mut self, mut reply: AgentReplyEvent) -> AgentReplyEvent {
        self.next_seq = self.next_seq.saturating_add(1);
        reply.reply_seq = self.next_seq;
        if self.replies.len() >= MAX_REPLY_HISTORY {
            self.replies.pop_front();
        }
        self.replies.push_back(reply.clone());
        reply
    }

    fn recent(&self) -> Vec<AgentReplyEvent> {
        self.replies.iter().cloned().collect()
    }
}

#[derive(Default)]
struct AgentSseChannel {
    active_tx: Option<mpsc::Sender<Bytes>>,
    disconnect_tx: Option<oneshot::Sender<()>>,
    event_seq: u64,
}

impl AgentSseChannel {
    fn is_connected(&self) -> bool {
        self.active_tx.is_some()
    }

    fn attach(
        &mut self,
    ) -> (
        mpsc::Sender<Bytes>,
        oneshot::Receiver<()>,
        mpsc::Receiver<Bytes>,
    ) {
        let (tx, rx) = mpsc::channel::<Bytes>(SSE_CHANNEL_CAPACITY);
        let (disc_tx, disc_rx) = oneshot::channel::<()>();
        self.active_tx = Some(tx.clone());
        self.disconnect_tx = Some(disc_tx);
        (tx, disc_rx, rx)
    }

    fn clear(&mut self) {
        self.active_tx = None;
        self.disconnect_tx = None;
    }

    fn push(&mut self, event: &'static str, data: Value) -> Result<(), SsePushErr> {
        let Some(tx) = self.active_tx.as_ref() else {
            return Err(SsePushErr::Disconnected);
        };
        self.event_seq = self.event_seq.saturating_add(1);
        let frame = format!("id: {}\nevent: {event}\ndata: {data}\n\n", self.event_seq);
        match tx.try_send(Bytes::from(frame)) {
            Ok(()) => Ok(()),
            Err(mpsc::error::TrySendError::Full(_)) => Err(SsePushErr::Full),
            Err(mpsc::error::TrySendError::Closed(_)) => Err(SsePushErr::Disconnected),
        }
    }
}

#[derive(Default)]
struct SseSessionState {
    host_session_id: u64,
    turn_seq: u64,
    exec_seq: u64,
    sse: AgentSseChannel,
}

/// Thread-safe Layer-3.5 Agent session transport hub decoupled from Layer-0 `AuthorityGate`.
pub struct AgentSessionHub {
    authority: Arc<AuthorityGate>,
    next_host_session_id: AtomicU64,
    active_turn_seq: Arc<AtomicU64>,
    session: Mutex<SseSessionState>,
    idempotency: Mutex<IdempotencyTable>,
    replies: Mutex<ReplyHistory>,
    reply_tx: broadcast::Sender<AgentReplyEvent>,
}

impl AgentSessionHub {
    /// Creates an [`AgentSessionHub`] and wires Layer-0 `AuthorityGate` transitions to it
    /// via a weak reference (zero Arc cycle, zero mutex nesting).
    pub fn new(authority: Arc<AuthorityGate>) -> Arc<Self> {
        let (reply_tx, _) = broadcast::channel(REPLY_BROADCAST_CAPACITY);
        let hub = Arc::new(Self {
            authority: Arc::clone(&authority),
            next_host_session_id: AtomicU64::new(0),
            active_turn_seq: Arc::new(AtomicU64::new(0)),
            session: Mutex::new(SseSessionState::default()),
            idempotency: Mutex::new(IdempotencyTable::default()),
            replies: Mutex::new(ReplyHistory::default()),
            reply_tx,
        });
        let weak = Arc::downgrade(&hub);
        authority.set_transition_hook(Arc::new(move |ev: AuthorityTransitionEvent| {
            if let Some(live) = weak.upgrade() {
                live.on_authority_transition(ev);
            }
        }));
        hub
    }

    fn on_authority_transition(&self, ev: AuthorityTransitionEvent) {
        let mut payload = json!({
            "control_epoch": ev.control_epoch,
            "authority_epoch": ev.authority_epoch,
            "owner": ev.owner,
            "cause": ev.cause,
        });
        if let (Some(obj), Some(Value::Object(extra))) = (payload.as_object_mut(), ev.extra) {
            for (k, v) in extra {
                obj.insert(k, v);
            }
        }
        self.push_critical_sse("control_epoch_changed", payload);
    }

    pub fn host_session_id(&self) -> u64 {
        lock_unpoisoned(&self.session).host_session_id
    }

    pub fn is_connected(&self) -> bool {
        self.authority.is_agent_connected()
    }

    pub fn subscribe_replies(&self) -> broadcast::Receiver<AgentReplyEvent> {
        self.reply_tx.subscribe()
    }

    pub fn recent_replies(&self) -> Vec<AgentReplyEvent> {
        lock_unpoisoned(&self.replies).recent()
    }

    pub fn next_execution_id(&self) -> String {
        let mut st = lock_unpoisoned(&self.session);
        st.exec_seq = st.exec_seq.saturating_add(1);
        format!("exec-{}", st.exec_seq)
    }

    /// Builds a lock-free [`CancellationFence`] binding `turn_id` to the live monotonic
    /// `active_turn_seq`, checked both during permit admission (after owner/epoch checks) and
    /// inside `TaskExecutor`'s Core write lock (P1-22).
    pub fn turn_cancellation_fence(&self, turn_id: &str) -> CancellationFence {
        let live = self.active_turn_seq.load(Ordering::Acquire);
        if live == 0 {
            return CancellationFence::from_epoch_and_flag(
                Arc::clone(&self.active_turn_seq),
                0,
                None,
                "turn_superseded",
            );
        }
        let parsed = turn_id
            .trim()
            .strip_prefix("turn-")
            .and_then(|s| s.parse::<u64>().ok());
        if parsed != Some(live) {
            return CancellationFence::from_flag(
                Arc::new(AtomicBool::new(true)),
                "turn_superseded",
            );
        }
        CancellationFence::from_epoch_and_flag(
            Arc::clone(&self.active_turn_seq),
            live,
            None,
            "turn_superseded",
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn attach_agent_host_stream(
        &self,
        capability_revision: &str,
        ai_vision_allowed: bool,
        ai_vision_gen: u64,
        camera_gen: u64,
        boot_id: &str,
        instance_id: &str,
    ) -> (
        u64,
        mpsc::Sender<Bytes>,
        oneshot::Receiver<()>,
        mpsc::Receiver<Bytes>,
    ) {
        let session_id = self.next_host_session_id.fetch_add(1, Ordering::AcqRel) + 1;
        let (control_epoch, authority_epoch, owner) = self.authority.on_agent_connected(session_id);
        let mut st = lock_unpoisoned(&self.session);
        if session_id <= st.host_session_id {
            // Superseded by a newer concurrent attach: return an immediately-closing stream
            // without touching the active session or authority state.
            let (tx, rx) = mpsc::channel::<Bytes>(1);
            let (_disc_tx, disc_rx) = oneshot::channel::<()>();
            return (session_id, tx, disc_rx, rx);
        }
        st.host_session_id = session_id;
        let (tx, disc_rx, rx) = st.sse.attach();
        let connected_payload = json!({
            "host_session_id": format!("host-{session_id}"),
            "instance_id": instance_id,
            "boot_id": boot_id,
            "control_epoch": control_epoch,
            "authority_epoch": authority_epoch,
            "owner": owner,
            "capability_revision": capability_revision,
            "ai_vision_allowed": ai_vision_allowed,
            "ai_vision_gen": ai_vision_gen,
            "camera_gen": camera_gen,
        });
        let _ = st.sse.push("connected", connected_payload);
        (session_id, tx, disc_rx, rx)
    }

    #[allow(clippy::too_many_arguments)]
    pub fn attach_agent_host(
        &self,
        capability_revision: &str,
        ai_vision_allowed: bool,
        ai_vision_gen: u64,
        camera_gen: u64,
        boot_id: &str,
        instance_id: &str,
    ) -> (u64, mpsc::Receiver<Bytes>) {
        let (session_id, _tx, _disc, rx) = self.attach_agent_host_stream(
            capability_revision,
            ai_vision_allowed,
            ai_vision_gen,
            camera_gen,
            boot_id,
            instance_id,
        );
        (session_id, rx)
    }

    pub fn detach_agent_host(&self, session_id: u64) {
        let detached = {
            let mut st = lock_unpoisoned(&self.session);
            if st.host_session_id == session_id && st.sse.is_connected() {
                st.sse.clear();
                self.active_turn_seq.store(0, Ordering::Release);
                true
            } else {
                false
            }
        };
        if detached {
            self.authority.on_agent_disconnected(session_id);
        }
    }

    pub fn enqueue_user_turn(
        &self,
        source: &str,
        text: &str,
    ) -> Result<(String, u64, &'static str), &'static str> {
        let trimmed = text.trim();
        if trimmed.is_empty() {
            return Err("empty_turn_text");
        }
        let (control_epoch, authority_epoch, owner, blocks_automated) =
            self.authority.turn_dispatch_context();
        let owner_mode = if blocks_automated {
            "read_only_operator_active"
        } else {
            "agent_motion"
        };

        let result = {
            let mut st = lock_unpoisoned(&self.session);
            if !st.sse.is_connected() {
                return Err("agent_host_disconnected");
            }
            let next_turn_seq = st.turn_seq.saturating_add(1);
            let turn_id = format!("turn-{next_turn_seq}");
            let payload = json!({
                "turn_id": turn_id,
                "control_epoch": control_epoch,
                "authority_epoch": authority_epoch,
                "owner": owner,
                "owner_mode": owner_mode,
                "source": source,
                "prefer_speech": source == "voice",
                "text": trimmed,
                "ts_ns": monotonic_ns(),
            });
            match st.sse.push("user_turn", payload) {
                Ok(()) => {
                    st.turn_seq = next_turn_seq;
                    self.active_turn_seq.store(next_turn_seq, Ordering::Release);
                    Ok((turn_id, control_epoch, owner_mode))
                }
                Err(SsePushErr::Full) => Err(None),
                Err(SsePushErr::Disconnected) => {
                    let broken_id = st.host_session_id;
                    st.sse.clear();
                    self.active_turn_seq.store(0, Ordering::Release);
                    Err(Some(broken_id))
                }
            }
        };

        match result {
            Ok(ok) => Ok(ok),
            Err(None) => Err("agent_sse_backpressure"),
            Err(Some(broken_id)) => {
                self.authority.on_agent_disconnected(broken_id);
                Err("agent_host_disconnected")
            }
        }
    }

    pub fn reserve_idempotency(
        &self,
        request_id: &str,
        tool: &str,
        args_fingerprint: &str,
    ) -> IdempotencyReservation {
        lock_unpoisoned(&self.idempotency).reserve(request_id, tool, args_fingerprint)
    }

    pub fn complete_idempotency(&self, request_id: &str, status: u16, response_json: Value) {
        lock_unpoisoned(&self.idempotency).complete(request_id, status, response_json);
    }

    pub fn cancel_idempotency_reservation(&self, request_id: &str) {
        lock_unpoisoned(&self.idempotency).cancel(request_id);
    }

    /// Accepts a reply strictly matching the live `control_epoch`, assigns a monotonic
    /// `reply_seq`, stores it in bounded history, and broadcasts it to `/api/events` & Voice.
    pub fn ingest_reply(&self, reply: AgentReplyEvent) -> Option<AgentReplyEvent> {
        if reply.control_epoch != self.authority.control_epoch() {
            return None;
        }
        let stamped = lock_unpoisoned(&self.replies).push(reply);
        let _ = self.reply_tx.send(stamped.clone());
        Some(stamped)
    }

    pub fn push_capabilities_changed(
        &self,
        capability_revision: &str,
        ai_vision_allowed: bool,
        ai_vision_gen: u64,
        camera_gen: u64,
        cause: &str,
    ) {
        self.push_critical_sse(
            "capabilities_changed",
            json!({
                "capability_revision": capability_revision,
                "ai_vision_allowed": ai_vision_allowed,
                "ai_vision_gen": ai_vision_gen,
                "camera_gen": camera_gen,
                "cause": cause,
            }),
        );
    }

    pub fn push_vision_changed(
        &self,
        ai_vision_allowed: bool,
        ai_vision_gen: u64,
        camera_gen: u64,
        cause: &str,
    ) {
        self.push_critical_sse(
            "vision_changed",
            json!({
                "ai_vision_allowed": ai_vision_allowed,
                "ai_vision_gen": ai_vision_gen,
                "camera_gen": camera_gen,
                "cause": cause,
            }),
        );
    }

    pub fn push_estop_confirmed(&self, payload: Value) {
        self.push_critical_sse("estop_confirmed", payload);
    }

    fn push_critical_sse(&self, event: &'static str, data: Value) {
        let broken_session_id = {
            let mut st = lock_unpoisoned(&self.session);
            if !st.sse.is_connected() {
                return;
            }
            if st.sse.push(event, data).is_err() {
                let id = st.host_session_id;
                st.sse.clear();
                self.active_turn_seq.store(0, Ordering::Release);
                Some(id)
            } else {
                None
            }
        };
        if let Some(session_id) = broken_session_id {
            self.authority.on_agent_disconnected(session_id);
        }
    }
}
