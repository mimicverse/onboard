// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Single consolidated Voice session & per-response lifecycle state,
//! typed [`CancellationFence`] preemption, enqueue-time pinned
//! policy execution, and self-describing `ToolOutcomeEnvelope` builders.

use std::{
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, AtomicU64, Ordering},
    },
    time::{Duration, Instant},
};

use serde_json::Value;
use tokio::sync::Notify;

use crate::{
    lock_unpoisoned,
    safety::authority::{CancellationFence, MotionDomain, MotionWritePermit},
};

pub use super::envelope::{
    PinnedPolicyExecution, VOICE_CONFIRM_MIN_WINDOW, VOICE_CONFIRM_PERIOD_MULT,
    active_policy_id_from_snapshot, attach_live_state, cached_active_policy_execution,
    cached_active_skill_id, consume_ordinary_write_budget, current_session_options,
    gimbal_contract, motor_contract, project_cached_live_state, project_live_state_for_snapshot,
    reject_reason, reject_with_contract, skill_input_contract, skill_start_contract,
    spawn_async_aec_flush, status_event, waypoint_dispatch_timeout,
    waypoint_dispatch_timeout_for_period_ns,
};
use super::{
    config::{VoiceSessionConfig, VoiceSessionDeps, make_session_subject_id},
    guard::{BoundedFifoMap, ContinuationPlan, ResponseBinding, VoiceSecurityGuard},
};

const MAX_BOUNDED_IDS: usize = 128;
const PREEMPT_POLL_SLICE: Duration = Duration::from_millis(20);

/// Shared session cancellation epoch + instant async `Notify` wakeup.
#[derive(Clone, Default)]
pub struct CancelSignal {
    epoch: Arc<AtomicU64>,
    notify: Arc<Notify>,
}

impl CancelSignal {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn epoch(&self) -> u64 {
        self.epoch.load(Ordering::Acquire)
    }

    pub fn epoch_arc(&self) -> Arc<AtomicU64> {
        Arc::clone(&self.epoch)
    }

    pub fn bump(&self) -> u64 {
        let next = self.epoch.fetch_add(1, Ordering::AcqRel) + 1;
        self.notify.notify_waiters();
        next
    }

    /// Wakes async dwell/wait loops immediately without advancing the session-wide cancel epoch
    /// (used when a single response is cancelled via non-completed `response.done`).
    pub fn notify_waiters(&self) {
        self.notify.notify_waiters();
    }

    pub fn is_cancelled(&self, expected_epoch: u64) -> bool {
        self.epoch.load(Ordering::Acquire) != expected_epoch
    }

    pub fn notified(&self) -> tokio::sync::futures::Notified<'_> {
        self.notify.notified()
    }
}

/// RAII guard bumping `CancelSignal` on any exit from `run_voice_ws_session`.
pub struct CancelGuard(CancelSignal);

impl CancelGuard {
    pub fn new(signal: CancelSignal) -> Self {
        Self(signal)
    }
}

impl Drop for CancelGuard {
    fn drop(&mut self) {
        self.0.bump();
    }
}

/// Shared live handle to ONE Realtime response lifecycle record.
///
/// Held by both [`VoiceSessionState`] and queued/running tool worker jobs so `mark_cancelled()`
/// synchronously invalidates queued jobs AND any `MotionWritePermit` fence in flight.
#[derive(Debug)]
pub struct ResponseHandle {
    pub response_id: String,
    pub speech_epoch: u64,
    pub frozen_cancel_epoch: u64,
    bound: AtomicBool,
    cancelled: Arc<AtomicBool>,
    estop_triggered: AtomicBool,
}

impl ResponseHandle {
    pub fn new(
        response_id: String,
        speech_epoch: u64,
        frozen_cancel_epoch: u64,
        bound: bool,
    ) -> Self {
        Self {
            response_id,
            speech_epoch,
            frozen_cancel_epoch,
            bound: AtomicBool::new(bound),
            cancelled: Arc::new(AtomicBool::new(false)),
            estop_triggered: AtomicBool::new(false),
        }
    }

    pub fn is_bound(&self) -> bool {
        self.bound.load(Ordering::Acquire)
    }

    pub fn is_cancelled(&self) -> bool {
        self.cancelled.load(Ordering::Acquire)
    }

    pub fn is_estop_triggered(&self) -> bool {
        self.estop_triggered.load(Ordering::Acquire)
    }

    pub fn mark_cancelled(&self) {
        self.cancelled.store(true, Ordering::Release);
    }

    pub fn mark_estop(&self) {
        self.estop_triggered.store(true, Ordering::Release);
        self.cancelled.store(true, Ordering::Release);
    }

    /// Re-validates live binding, cancellation, E-Stop preemption, and session cancel epoch
    /// immediately before tool execution.
    pub fn verify_executable(&self, cancel: &CancelSignal) -> Result<(), &'static str> {
        if !self.is_bound() {
            return Err("response_binding_failed");
        }
        if self.is_estop_triggered() {
            return Err("estop_preempted_turn");
        }
        if self.is_cancelled() || cancel.is_cancelled(self.frozen_cancel_epoch) {
            return Err("turn_interrupted");
        }
        Ok(())
    }

    /// Builds a typed [`CancellationFence`] verified uniformly inside `TaskExecutor`'s Core send
    /// lock.
    pub fn cancellation_fence(&self, cancel: &CancelSignal) -> CancellationFence {
        CancellationFence::from_epoch_and_flag(
            cancel.epoch_arc(),
            self.frozen_cancel_epoch,
            Some(Arc::clone(&self.cancelled)),
            "turn_interrupted",
        )
    }
}

struct ResponseLifecycleEntry {
    handle: Arc<ResponseHandle>,
    in_flight: usize,
    any_settled: bool,
    done_received: bool,
    terminal: bool,
    continuation_epoch: u64,
}

/// Single consolidated per-session state owning response lifecycles from creation to settlement,
/// delegating terminal tombstones and call-ID deduplication solely to
/// [`VoiceSecurityGuard`].
pub struct VoiceSessionState {
    pub session_id: u64,
    pub subject_id: String,
    guard: Arc<Mutex<VoiceSecurityGuard>>,
    turn_seq: u64,
    speech_epoch: u64,
    pub current_turn_id: String,
    pending_speech_turn: bool,
    last_committed_item_id: Option<String>,
    playback_epoch: u64,
    audio_muted: bool,
    active_response_id: Option<String>,
    responses: BoundedFifoMap<String, ResponseLifecycleEntry>,
    recent_relay_call_outputs: BoundedFifoMap<String, u64>,
}

impl VoiceSessionState {
    pub fn new(session_id: u64) -> Self {
        Self {
            session_id,
            subject_id: make_session_subject_id(session_id),
            guard: Arc::new(Mutex::new(VoiceSecurityGuard::new())),
            turn_seq: 0,
            speech_epoch: 0,
            current_turn_id: "init-0".into(),
            pending_speech_turn: false,
            last_committed_item_id: None,
            playback_epoch: 0,
            audio_muted: true,
            active_response_id: None,
            responses: BoundedFifoMap::new(MAX_BOUNDED_IDS),
            recent_relay_call_outputs: BoundedFifoMap::new(MAX_BOUNDED_IDS),
        }
    }

    pub fn guard(&self) -> Arc<Mutex<VoiceSecurityGuard>> {
        Arc::clone(&self.guard)
    }

    pub fn active_response_id(&self) -> Option<&str> {
        self.active_response_id.as_deref()
    }

    pub const fn playback_epoch(&self) -> u64 {
        self.playback_epoch
    }

    pub fn speech_epoch(&self) -> u64 {
        self.speech_epoch
    }

    pub fn response_speech_epoch(&self, response_id: &str) -> u64 {
        let rid = response_id.trim();
        if rid.is_empty() {
            return if self.active_response_id.is_some() {
                self.speech_epoch
            } else {
                self.speech_epoch.saturating_sub(1)
            };
        }
        self.responses
            .get(rid)
            .map_or(self.speech_epoch, |e| e.handle.speech_epoch)
    }

    pub fn response_handle(&self, response_id: &str) -> Option<Arc<ResponseHandle>> {
        let rid = response_id.trim();
        if rid.is_empty() {
            return None;
        }
        self.responses.get(rid).map(|e| Arc::clone(&e.handle))
    }

    pub fn is_cancelled(&self, response_id: &str) -> bool {
        let rid = response_id.trim();
        if rid.is_empty() {
            return false;
        }
        self.responses
            .get(rid)
            .is_some_and(|e| e.terminal || e.handle.is_cancelled())
            || lock_unpoisoned(&self.guard).is_response_cancelled(rid)
    }

    pub fn is_terminal(&self, response_id: &str) -> bool {
        let rid = response_id.trim();
        !rid.is_empty()
            && (self.responses.get(rid).is_some_and(|e| e.terminal)
                || lock_unpoisoned(&self.guard).is_response_cancelled(rid))
    }

    pub fn record_relay_call_output(&mut self, call_id: &str, call_speech_epoch: u64) {
        let cid = call_id.trim();
        if !cid.is_empty() && !self.recent_relay_call_outputs.contains_key(cid) {
            let _ = self
                .recent_relay_call_outputs
                .insert(cid.to_owned(), call_speech_epoch);
        }
    }

    pub fn consume_superseded_relay_call_id(&mut self, call_id: &str) -> bool {
        let cid = call_id.trim();
        if cid.is_empty() {
            return false;
        }
        match self.recent_relay_call_outputs.get(cid).copied() {
            Some(sent_epoch) if sent_epoch < self.speech_epoch => {
                self.recent_relay_call_outputs.remove(cid);
                true
            }
            _ => false,
        }
    }

    pub fn record_call_once(&mut self, response_id: &str, call_id: &str) -> bool {
        lock_unpoisoned(&self.guard).record_call_once(response_id, call_id)
    }

    pub fn has_seen_call(&self, response_id: &str, call_id: &str) -> bool {
        lock_unpoisoned(&self.guard).has_seen_call(response_id, call_id)
    }

    pub fn record_estop_once(&mut self, response_id: &str, call_id: &str) -> bool {
        lock_unpoisoned(&self.guard).record_estop_once(response_id, call_id)
    }

    /// Synchronously marks `response_id` cancelled & terminal across BOTH `VoiceSessionState`,
    /// its live [`ResponseHandle`] (invalidating queued & in-flight tools), and this session's
    /// `VoiceSecurityGuard`.
    pub fn mark_cancelled(&mut self, response_id: &str, cancel: &CancelSignal) {
        let trimmed = response_id.trim();
        if trimmed.is_empty() {
            return;
        }
        if let Some(entry) = self.responses.get_mut(trimmed) {
            entry.handle.mark_cancelled();
            entry.terminal = true;
        }
        if self.active_response_id.as_deref() == Some(trimmed) {
            self.active_response_id = None;
            self.audio_muted = true;
        }
        lock_unpoisoned(&self.guard).cancel_response(trimmed);
        cancel.notify_waiters();
    }

    /// Cancels active response, mutes audio, and bumps `playback_epoch`.
    pub fn on_barge_in(&mut self, extra_response_id: Option<&str>, cancel: &CancelSignal) -> u64 {
        if let Some(active) = self.active_response_id.take() {
            self.mark_cancelled(&active, cancel);
        }
        if let Some(extra) = extra_response_id {
            self.mark_cancelled(extra, cancel);
        }
        self.playback_epoch = self.playback_epoch.saturating_add(1);
        self.audio_muted = true;
        self.playback_epoch
    }

    pub fn start_text_turn(&mut self) {
        self.turn_seq = self.turn_seq.saturating_add(1);
        self.current_turn_id = format!("text-{}", self.turn_seq);
        self.pending_speech_turn = false;
        self.last_committed_item_id = None;
    }

    pub fn start_audio_turn(&mut self) {
        self.turn_seq = self.turn_seq.saturating_add(1);
        self.speech_epoch = self.speech_epoch.saturating_add(1);
        self.current_turn_id = format!("audio-speech-{}", self.turn_seq);
        self.pending_speech_turn = true;
        self.last_committed_item_id = None;
    }

    pub fn advance_audio_committed(&mut self, item_id: Option<&str>) {
        let trimmed = item_id.map(str::trim).filter(|s| !s.is_empty());
        if let Some(id) = trimmed
            && self.last_committed_item_id.as_deref() == Some(id)
        {
            return;
        }
        if self.pending_speech_turn {
            self.pending_speech_turn = false;
            self.last_committed_item_id = trimmed.map(str::to_owned);
            return;
        }
        if let Some(id) = trimmed {
            self.last_committed_item_id = Some(id.to_owned());
            self.current_turn_id = format!("audio-{id}");
        } else {
            self.turn_seq = self.turn_seq.saturating_add(1);
            self.current_turn_id = format!("audio-{}", self.turn_seq);
            self.last_committed_item_id = None;
        }
    }

    /// Validates, binds in this session's `VoiceSecurityGuard`, and creates ONE unified lifecycle
    /// record for a `response.created` event. Terminal/cancelled IDs can NEVER be recreated.
    pub fn on_response_created(
        &mut self,
        raw_rid: Option<&str>,
        cancel_epoch: u64,
    ) -> Result<(String, u64), &'static str> {
        let id = raw_rid
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .ok_or("missing_response_id")?;
        if self.responses.get(id).is_some_and(|e| e.terminal) {
            return Err("cancelled_response_id");
        }
        if self.responses.contains_key(id) {
            return Err("duplicate_response_created");
        }
        let binding = ResponseBinding {
            subject_id: self.subject_id.clone(),
            user_turn_id: self.current_turn_id.clone(),
            response_id: id.to_owned(),
        };
        {
            let mut vg = lock_unpoisoned(&self.guard);
            if vg.is_response_cancelled(id) {
                return Err("cancelled_response_id");
            }
            if !vg.bind_response(binding) {
                return Err("response_binding_conflict");
            }
        }
        let handle = Arc::new(ResponseHandle::new(
            id.to_owned(),
            self.speech_epoch,
            cancel_epoch,
            true,
        ));
        self.responses.insert_no_evict(
            id.to_owned(),
            ResponseLifecycleEntry {
                handle,
                in_flight: 0,
                any_settled: false,
                done_received: false,
                terminal: false,
                continuation_epoch: cancel_epoch,
            },
        );
        self.responses
            .evict_oldest_matching(|e| e.terminal && e.in_flight == 0);
        self.playback_epoch = self.playback_epoch.saturating_add(1);
        self.audio_muted = false;
        self.active_response_id = Some(id.to_owned());
        Ok((id.to_owned(), self.playback_epoch))
    }

    pub fn is_response_bound(&self, response_id: &str) -> bool {
        let rid = response_id.trim();
        if rid.is_empty() {
            return false;
        }
        self.responses
            .get(rid)
            .is_some_and(|e| !e.terminal && e.handle.is_bound() && !e.handle.is_cancelled())
            && lock_unpoisoned(&self.guard).has_bound_response(rid)
    }

    pub fn mark_response_estop(&mut self, response_id: &str) {
        self.audio_muted = true;
        let rid = response_id.trim();
        if rid.is_empty() {
            return;
        }
        if self.active_response_id.as_deref() == Some(rid) {
            self.active_response_id = None;
        }
        lock_unpoisoned(&self.guard).mark_response_estop(rid);
        if let Some(entry) = self.responses.get_mut(rid) {
            entry.handle.mark_estop();
            entry.any_settled = true;
            entry.terminal = true;
        }
    }

    pub fn record_in_flight_start(&mut self, response_id: &str) {
        if let Some(entry) = self.responses.get_mut(response_id.trim()) {
            entry.in_flight = entry.in_flight.saturating_add(1);
        }
    }

    pub fn prepare_safety_exit_for_response(
        &mut self,
        response_id: &str,
        cancel: &CancelSignal,
    ) -> u64 {
        let rid = response_id.trim();
        let was_alive = self.responses.get(rid).is_some_and(|e| {
            !e.handle.is_cancelled() && !cancel.is_cancelled(e.continuation_epoch)
        });
        let next_epoch = cancel.bump();
        if let Some(entry) = self.responses.get_mut(rid) {
            if was_alive {
                entry.continuation_epoch = next_epoch;
            }
            entry.in_flight = entry.in_flight.saturating_add(1);
        }
        next_epoch
    }

    pub fn mark_settled_continuation(
        &mut self,
        config: &VoiceSessionConfig,
        cancel: &CancelSignal,
        response_id: &str,
    ) -> ContinuationPlan {
        let rid = response_id.trim();
        if rid.is_empty() {
            return ContinuationPlan::Stop;
        }
        if let Some(entry) = self.responses.get_mut(rid) {
            entry.any_settled = true;
        }
        self.take_continuation_plan(config, cancel, rid)
    }

    pub fn finish_in_flight_continuation(
        &mut self,
        config: &VoiceSessionConfig,
        cancel: &CancelSignal,
        response_id: &str,
    ) -> ContinuationPlan {
        let rid = response_id.trim();
        if rid.is_empty() {
            return ContinuationPlan::Stop;
        }
        if let Some(entry) = self.responses.get_mut(rid) {
            entry.in_flight = entry.in_flight.saturating_sub(1);
            entry.any_settled = true;
        }
        self.take_continuation_plan(config, cancel, rid)
    }

    pub fn on_response_done_continuation(
        &mut self,
        config: &VoiceSessionConfig,
        cancel: &CancelSignal,
        response_id: &str,
        completed_ok: bool,
    ) -> ContinuationPlan {
        let rid = response_id.trim();
        if rid.is_empty() {
            return ContinuationPlan::Stop;
        }
        if !completed_ok {
            self.mark_cancelled(rid, cancel);
        } else if self.active_response_id.as_deref() == Some(rid) {
            self.active_response_id = None;
        }
        if let Some(entry) = self.responses.get_mut(rid) {
            entry.done_received = true;
            entry.terminal = true;
        }
        self.take_continuation_plan(config, cancel, rid)
    }

    pub fn take_continuation_plan(
        &mut self,
        config: &VoiceSessionConfig,
        cancel: &CancelSignal,
        response_id: &str,
    ) -> ContinuationPlan {
        let ready = self
            .responses
            .get(response_id)
            .is_some_and(|e| e.done_received && e.in_flight == 0);
        if !ready {
            return ContinuationPlan::Stop;
        }
        let Some(entry) = self.responses.remove(response_id) else {
            return ContinuationPlan::Stop;
        };
        let mut vg = lock_unpoisoned(&self.guard);
        let plan = if !entry.any_settled
            || entry.handle.is_estop_triggered()
            || entry.handle.is_cancelled()
            || cancel.is_cancelled(entry.continuation_epoch)
        {
            ContinuationPlan::Stop
        } else {
            vg.plan_and_consume_continuation(
                response_id,
                config.max_tool_steps_per_turn,
                config.max_react_rounds_per_turn,
            )
        };
        vg.cancel_response(response_id);
        plan
    }

    pub fn allow_tagged_pcm(&self, resp_id: &str, speaker_enabled: bool) -> bool {
        !self.audio_muted
            && speaker_enabled
            && !resp_id.is_empty()
            && !self.is_cancelled(resp_id)
            && self.active_response_id.as_deref() == Some(resp_id)
    }

    pub fn filter_transcript_event(
        &self,
        event_response_id: Option<&str>,
    ) -> Option<(String, u64)> {
        if self.audio_muted {
            return None;
        }
        let active = self.active_response_id.as_deref()?;
        if self.is_cancelled(active) {
            return None;
        }
        let ev_rid = event_response_id.map(str::trim).filter(|s| !s.is_empty())?;
        if ev_rid != active || self.is_cancelled(ev_rid) {
            return None;
        }
        Some((ev_rid.to_owned(), self.playback_epoch))
    }
}

/// Checks E-Stop gate, live response handle cancellation, optional `AuthorityGate` control epoch
/// (for read-only dwells like `wait`), and optional typed [`MotionWritePermit`] against unified
/// [`crate::safety::authority::AuthorityGate`].
pub fn check_preemption(
    deps: &VoiceSessionDeps,
    permit: Option<&MotionWritePermit>,
    expected_control_epoch: Option<u64>,
    response: &ResponseHandle,
    cancel: &CancelSignal,
) -> Result<(), &'static str> {
    let gate = deps.estop.motion_gate();
    if !gate.is_ready() {
        return Err(gate.as_code());
    }
    response.verify_executable(cancel)?;
    if let Some(p) = permit {
        deps.authority.verify_permit(p)?;
    } else if let Some(exp_ep) = expected_control_epoch
        && deps.authority.control_epoch() != exp_ep
    {
        return Err("operator_takeover_superseded");
    }
    Ok(())
}

/// Sleeps for `dwell_ms` waking instantaneously on `CancelSignal` or polling E-Stop/AuthorityGate every 20 ms.
pub async fn preemptible_dwell(
    deps: &VoiceSessionDeps,
    dwell_ms: u64,
    permit: Option<&MotionWritePermit>,
    expected_control_epoch: Option<u64>,
    response: &ResponseHandle,
    cancel: &CancelSignal,
) -> Result<(), &'static str> {
    if dwell_ms == 0 {
        return check_preemption(deps, permit, expected_control_epoch, response, cancel);
    }
    let deadline = Instant::now() + Duration::from_millis(dwell_ms);
    loop {
        let notified = cancel.notified();
        tokio::pin!(notified);
        notified.as_mut().enable();
        check_preemption(deps, permit, expected_control_epoch, response, cancel)?;
        let now = Instant::now();
        if now >= deadline {
            return Ok(());
        }
        let step = (deadline - now).min(PREEMPT_POLL_SLICE);
        tokio::select! {
            biased;
            _ = &mut notified => {}
            _ = tokio::time::sleep(step) => {}
        }
    }
}

/// Unified ordinary motion-write preamble shared by all 5 voice motion tools
/// (`gimbal_control`, `motor_control`, `skill_start`, `skill_set_input`, `reset_pose`):
/// enforces `motion_gate()` -> `response.verify_executable()` -> `authorize_voice_permit()` ->
/// caller validation/preparation -> `check_preemption()` -> `consume_ordinary_write_budget()` ->
/// caller execution.
#[allow(clippy::too_many_arguments)]
pub(super) async fn run_voice_motion_write<T, C, P, PFut, E, EFut>(
    deps: &VoiceSessionDeps,
    guard: &Mutex<VoiceSecurityGuard>,
    session_id: u64,
    domain: MotionDomain,
    response_id: &str,
    call_id: &str,
    response: &ResponseHandle,
    cancel: &CancelSignal,
    contract: C,
    prepare: P,
    execute: E,
) -> (&'static str, Value)
where
    C: Fn() -> Option<Value>,
    P: FnOnce() -> PFut,
    PFut: std::future::Future<Output = Result<T, (&'static str, Value)>>,
    E: FnOnce(T, MotionWritePermit, u32) -> EFut,
    EFut: std::future::Future<Output = (&'static str, Value)>,
{
    let gate = deps.estop.motion_gate();
    if !gate.is_ready() {
        return reject_with_contract(
            deps,
            Some(gate.as_code()),
            Some(gate.as_reason()),
            contract(),
        );
    }
    if let Err(reason) = response.verify_executable(cancel) {
        return reject_reason(deps, reason);
    }
    let permit = match deps.authority.authorize_voice_permit(
        session_id,
        domain,
        response.cancellation_fence(cancel),
    ) {
        Ok(p) => p,
        Err((code, msg)) => {
            return reject_with_contract(deps, Some(code), Some(&msg), contract());
        }
    };
    let prepared = match prepare().await {
        Ok(v) => v,
        Err(rejection) => return rejection,
    };
    if let Err(reason) = check_preemption(deps, Some(&permit), None, response, cancel) {
        return reject_reason(deps, reason);
    }
    let remaining_steps = match consume_ordinary_write_budget(
        guard,
        deps.config.max_tool_steps_per_turn,
        response_id,
        call_id,
    ) {
        Ok(v) => v,
        Err(reason) => return reject_reason(deps, reason),
    };
    execute(prepared, permit, remaining_steps).await
}
