// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use std::{
    path::{Path, PathBuf},
    sync::{
        Arc, Condvar, Mutex,
        atomic::{AtomicU64, Ordering},
    },
    thread,
    time::{Duration, Instant},
};

use crate::{
    control::{EmergencyStop, EmergencyStopLatched},
    task_device,
};
use anyhow::{Result, anyhow};
use onboard_task_api::{
    client::{Client, ClientError, SubmissionWithdrawal},
    identity::RequestId,
    task::{TaskQuery, TaskRecord},
    wire::FailureCode,
};
use onboard_task_query::LookupResult;
use prost::Message;
use subtle::ConstantTimeEq;

static NEXT_LEASE_ID: AtomicU64 = AtomicU64::new(1);

pub(super) struct ReclaimedHold {
    pub token: String,
    pub heartbeat_ms: u128,
    pub original: RequestId,
    pub skill: String,
    pub confirm_epoch: u64,
}

/// Honest three-state confirmation status for tokenless emergency withdrawal.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(super) enum StopStatus {
    /// No active motion lease existed when stop was requested.
    Idle,
    /// Same-generation device release (or non-admission) has been confirmed.
    ConfirmedReleased,
    /// Withdrawal was accepted by Task Runtime; same-generation device handback is still pending.
    RequestedPending,
    /// Deadline expired before withdrawal or release could be confirmed; motors may still be energized.
    Unconfirmed,
}

impl StopStatus {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Idle => "idle",
            Self::ConfirmedReleased => "confirmed_released",
            Self::RequestedPending => "requested_pending",
            Self::Unconfirmed => "unconfirmed_timeout",
        }
    }
}

/// Outcome of a board-local idle hold check when browser heartbeats pause.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(super) enum HoldOutcome {
    /// Same task, same device generation, zero velocity adopted, and fresh stopped feedback confirmed.
    ConfirmedHeld,
    /// Zero-velocity stop submitted or motion still settling; re-check before hold deadline.
    PendingConfirm,
    /// Submission was never admitted, has ended, or cannot be safely held; withdraw/protect immediately.
    WithdrawOrFinish,
    /// Transient IPC failure while querying or issuing zero velocity; retry only until hold deadline.
    Retry,
}

type UprightHold = Arc<dyn Fn(&Client, &RequestId, &str) -> HoldOutcome + Send + Sync>;

// The tab can issue commands for one skill. Skill owns the Task and
// Control owns its grant. An absent tab either holds upright at zero velocity
// (hardware mode) or withdraws the original submission (simulation/default mode).
#[derive(Clone)]
pub(super) struct Owner {
    endpoint: PathBuf,
    timeout: Duration,
    idle: Duration,
    state: Arc<(Mutex<Option<Lease>>, Condvar)>,
    withdrawal: Arc<Mutex<()>>,
    upright_hold: Option<UprightHold>,
    emergency_stop: EmergencyStop,
    #[cfg(test)]
    stop_observed_withdrawal: Arc<(Mutex<bool>, Condvar)>,
}

pub(crate) struct Lease {
    id: u64,
    token: String,
    until: Instant,
    browser_revoked: bool,
    hold_confirmed_at: Option<Instant>,
    hold_confirm_epoch: u64,
    hold_confirm_deadline: Option<Instant>,
    current: Run,
    next: Option<Successor>,
    adopted_from: Option<u64>,
}

struct Successor {
    run: Run,
    predecessor: u64,
    prepared: serde_json::Value,
}

struct Run {
    original: RequestId,
    skill: String,
    closing: bool,
    withdrawn_task: Option<u64>,
}

impl Run {
    fn new(original: RequestId, skill: &str) -> Self {
        Self {
            original,
            skill: skill.into(),
            closing: false,
            withdrawn_task: None,
        }
    }
}

impl Lease {
    fn accepts(&self, token: &str) -> bool {
        !self.current.closing
            && !self.browser_revoked
            && Instant::now() < self.until
            && bool::from(self.token.as_bytes().ct_eq(token.as_bytes()))
    }

    fn hold_is_fresh(&self, now: Instant, max_age: Duration) -> bool {
        self.browser_revoked
            && !self.current.closing
            && self
                .hold_confirmed_at
                .is_some_and(|at| now.saturating_duration_since(at) <= max_age)
    }

    fn run_mut(&mut self, original: &RequestId) -> Option<&mut Run> {
        if self.current.original == *original {
            return Some(&mut self.current);
        }
        self.next
            .as_mut()
            .filter(|next| next.run.original == *original)
            .map(|next| &mut next.run)
    }
}

impl Owner {
    pub fn new(
        endpoint: &Path,
        timeout: Duration,
        idle: Duration,
        withdrawal: Arc<Mutex<()>>,
    ) -> Self {
        Self {
            endpoint: endpoint.into(),
            timeout,
            idle,
            state: Arc::default(),
            withdrawal,
            upright_hold: None,
            emergency_stop: EmergencyStop::default(),
            #[cfg(test)]
            stop_observed_withdrawal: Arc::new((Mutex::new(false), Condvar::new())),
        }
    }

    pub fn with_upright_hold(mut self, hold: UprightHold) -> Self {
        self.upright_hold = Some(hold);
        self
    }

    pub fn with_emergency_stop(mut self, emergency_stop: EmergencyStop) -> Self {
        self.emergency_stop = emergency_stop;
        self
    }

    /// Hold the Motion lease lock while verifying no Motion lease is active or settling,
    /// preserving the global lock order (`Control::active` -> `Owner::state` -> `EmergencyStop`).
    pub fn with_idle_clear_lock<T>(
        &self,
        action: impl FnOnce() -> Result<T, &'static str>,
    ) -> Result<T, &'static str> {
        let held = self.state.0.lock().expect("motion owner");
        if held.is_some() {
            return Err("Cannot clear E-Stop while a Motion session is still active or settling.");
        }
        action()
    }

    pub fn ready(&self, client: &Client) -> Result<bool> {
        let (original, successor) = {
            let held = self.state.0.lock().expect("motion owner");
            let Some(lease) = held.as_ref() else {
                return Ok(true);
            };
            (
                lease.current.original.clone(),
                lease.next.as_ref().map(|next| next.run.original.clone()),
            )
        };
        // A successor can take control and end before the tab acknowledges its adoption.
        // Both tasks then have to settle before another run may take this session.
        if let Some(next) = &successor {
            let Ok(record) = client.query_task(TaskQuery::Submission(next.clone())) else {
                return Ok(false);
            };
            if !Self::settled(client, record)? {
                return Ok(false);
            }
        }
        let settled = match client.query_task(TaskQuery::Submission(original.clone())) {
            Ok(record) => Self::settled(client, record)?,
            Err(ClientError::Rejected(failure)) if successor.is_none() => {
                closed_without_admission(failure.code())
            }
            Err(_) => false,
        };
        if !settled {
            return Ok(false);
        }
        let mut held = self.state.0.lock().expect("motion owner");
        if held.as_ref().is_some_and(|lease| {
            lease.current.original == original
                && lease.next.as_ref().map(|next| &next.run.original) == successor.as_ref()
        }) {
            *held = None;
            self.state.1.notify_all();
        }
        Ok(held.is_none())
    }

    fn settled(client: &Client, record: TaskRecord) -> Result<bool> {
        task_device::is_record_settled(client, record)
    }

    fn finish(&self, original: &RequestId) -> bool {
        let mut held = self.state.0.lock().expect("motion owner");
        if let Some(lease) = held.as_mut() {
            if lease
                .next
                .as_ref()
                .is_some_and(|next| &next.run.original == original)
            {
                lease.next = None;
                self.state.1.notify_all();
            } else if &lease.current.original == original && lease.next.is_none() {
                *held = None;
                self.state.1.notify_all();
            }
        }
        held.is_none()
    }

    pub fn open(&self, original: RequestId, skill: &str) -> Result<Option<(String, u128)>> {
        if self.emergency_stop.is_latched() {
            return Err(EmergencyStopLatched.into());
        }
        let mut random = [0u8; 32];
        getrandom::fill(&mut random)
            .map_err(|error| anyhow!("Generate motion session: {error}"))?;
        let token = onboard_operator_client::hex_lower(&random);
        let mut guard = self.state.0.lock().expect("motion owner");
        if self.emergency_stop.is_latched() {
            return Err(EmergencyStopLatched.into());
        }
        if guard.is_some() {
            return Ok(None);
        }
        let lease_id = NEXT_LEASE_ID.fetch_add(1, Ordering::Relaxed);
        let owner = self.clone();
        thread::Builder::new()
            .name("motion-session".into())
            .spawn(move || owner.watch(lease_id))?;
        *guard = Some(Lease {
            id: lease_id,
            token: token.clone(),
            current: Run::new(original, skill),
            next: None,
            adopted_from: None,
            until: Instant::now() + self.idle,
            browser_revoked: false,
            hold_confirmed_at: None,
            hold_confirm_epoch: 0,
            hold_confirm_deadline: None,
        });
        Ok(Some((token, self.heartbeat_ms())))
    }

    /// Reclaim browser write control ONLY when the board holds a fresh upright-hold confirmation
    /// for the current lease. Issues a brand-new cryptographic token bound to that fresh epoch;
    /// the expired token stays permanently revoked.
    pub fn reclaim(&self) -> Result<Option<ReclaimedHold>> {
        let mut guard = self.state.0.lock().expect("motion owner");
        if self.emergency_stop.is_latched() {
            return Err(EmergencyStopLatched.into());
        }
        let Some(lease) = guard.as_mut() else {
            return Ok(None);
        };
        let now = Instant::now();
        if !lease.hold_is_fresh(now, self.idle) {
            return Ok(None);
        }
        let mut random = [0u8; 32];
        getrandom::fill(&mut random)
            .map_err(|error| anyhow!("Generate reclaimed motion session: {error}"))?;
        let new_token = onboard_operator_client::hex_lower(&random);
        let confirm_epoch = lease.hold_confirm_epoch;
        lease.token = new_token.clone();
        lease.browser_revoked = false;
        lease.hold_confirmed_at = None;
        lease.hold_confirm_deadline = None;
        lease.until = now + self.idle;
        let reclaimed = ReclaimedHold {
            token: new_token,
            heartbeat_ms: self.heartbeat_ms(),
            original: lease.current.original.clone(),
            skill: lease.current.skill.clone(),
            confirm_epoch,
        };
        self.state.1.notify_all();
        Ok(Some(reclaimed))
    }

    pub fn hold_status(&self) -> serde_json::Value {
        let guard = self.state.0.lock().expect("motion owner");
        let Some(lease) = guard.as_ref() else {
            return serde_json::json!({
                "active": false,
                "holding_upright": false,
                "reclaimable": false,
                "confirm_epoch": 0,
                "skill": serde_json::Value::Null,
                "original": serde_json::Value::Null,
            });
        };
        let holding_upright = lease.hold_is_fresh(Instant::now(), self.idle);
        let reclaimable = holding_upright;
        serde_json::json!({
            "active": !lease.current.closing,
            "holding_upright": holding_upright,
            "reclaimable": reclaimable,
            "confirm_epoch": lease.hold_confirm_epoch,
            "skill": lease.current.skill,
            "original": lease.current.original.encode_to_vec(),
        })
    }

    #[cfg(test)]
    pub(crate) fn hold_state_lock_for_test(&self) -> std::sync::MutexGuard<'_, Option<Lease>> {
        self.state.0.lock().expect("motion owner")
    }

    #[cfg(test)]
    pub(crate) fn wait_until_stop_observed_withdrawal(&self, timeout: Duration) -> bool {
        let (lock, cvar) = &*self.stop_observed_withdrawal;
        let guard = lock.lock().expect("stop_observed_withdrawal");
        let (guard, _) = cvar
            .wait_timeout_while(guard, timeout, |seen| !*seen)
            .expect("stop_observed_withdrawal");
        *guard
    }

    /// Tokenless emergency stop: revokes browser authority, triggers immediate withdrawal of
    /// active and pending successor submissions, and waits up to `deadline` for confirmed
    /// same-generation device handback (`settled == true`) or non-admission across ALL
    /// observed leases until no lease remains active. Every lock acquisition uses non-blocking
    /// `try_lock` bounded by `deadline`, with zero blocking `Mutex::lock` or
    /// `Condvar::wait_timeout` calls anywhere on the wait path.
    pub fn force_withdraw_all(&self, deadline: Instant) -> StopStatus {
        let (state, wake) = &*self.state;
        let Some(mut guard) = lock_until(state, deadline) else {
            return StopStatus::Unconfirmed;
        };
        let Some(lease) = guard.as_mut() else {
            return StopStatus::Idle;
        };
        let mut saw_withdrawn = lease.current.withdrawn_task.is_some();
        lease.browser_revoked = true;
        lease.hold_confirmed_at = None;
        lease.current.closing = true;
        if let Some(next) = &mut lease.next {
            next.run.closing = true;
        }
        wake.notify_all();
        drop(guard);

        loop {
            let Some(mut guard) = lock_until(state, deadline) else {
                return if saw_withdrawn {
                    StopStatus::RequestedPending
                } else {
                    StopStatus::Unconfirmed
                };
            };
            match guard.as_mut() {
                None => return StopStatus::ConfirmedReleased,
                Some(current) => {
                    if !current.browser_revoked || !current.current.closing {
                        current.browser_revoked = true;
                        current.hold_confirmed_at = None;
                        current.current.closing = true;
                        if let Some(next) = &mut current.next {
                            next.run.closing = true;
                        }
                        wake.notify_all();
                    }
                    let observed_now = current.current.withdrawn_task.is_some();
                    saw_withdrawn |= observed_now;
                    #[cfg(test)]
                    if observed_now {
                        let (lock, cvar) = &*self.stop_observed_withdrawal;
                        let mut seen = lock.lock().expect("stop_observed_withdrawal");
                        if !*seen {
                            *seen = true;
                            cvar.notify_all();
                        }
                    }
                }
            }
            drop(guard);

            let remaining = deadline.saturating_duration_since(Instant::now());
            if remaining.is_zero() {
                return if saw_withdrawn {
                    StopStatus::RequestedPending
                } else {
                    StopStatus::Unconfirmed
                };
            }
            thread::sleep(remaining.min(Duration::from_millis(2)));
        }
    }

    pub fn resume(&self, original: &RequestId) -> Option<(String, u128)> {
        let held = self.state.0.lock().expect("motion owner");
        if self.emergency_stop.is_latched() {
            return None;
        }
        let lease = held.as_ref().filter(|lease| {
            &lease.current.original == original
                && !lease.current.closing
                && !lease.browser_revoked
                && Instant::now() < lease.until
        })?;
        Some((lease.token.clone(), self.heartbeat_ms()))
    }

    fn heartbeat_ms(&self) -> u128 {
        (self.idle.as_millis() / 3).max(1)
    }

    fn hold_confirm_budget(&self) -> Duration {
        self.idle
            .saturating_mul(3)
            .clamp(Duration::from_millis(120), Duration::from_secs(5))
    }

    pub fn authorize(&self, token: Option<&str>, renew: bool) -> Option<(RequestId, String)> {
        let token = token?;
        let mut held = self.state.0.lock().expect("motion owner");
        if self.emergency_stop.is_latched() {
            return None;
        }
        let lease = held.as_mut()?;
        let now = Instant::now();
        if !lease.accepts(token) {
            return None;
        }
        if renew {
            lease.until = now + self.idle;
            self.state.1.notify_all();
        }
        Some((lease.current.original.clone(), lease.current.skill.clone()))
    }

    #[cfg(test)]
    pub fn emergency_stop(&self) -> &EmergencyStop {
        &self.emergency_stop
    }

    pub fn successor(&self, token: &str, predecessor: u64) -> Option<(RequestId, String)> {
        let held = self.state.0.lock().expect("motion owner");
        if self.emergency_stop.is_latched() {
            return None;
        }
        let next = held
            .as_ref()
            .filter(|lease| lease.accepts(token))?
            .next
            .as_ref()?;
        (next.predecessor == predecessor && !next.run.closing)
            .then(|| (next.run.original.clone(), next.run.skill.clone()))
    }

    pub fn authorize_run(
        &self,
        token: Option<&str>,
        predecessor: Option<u64>,
    ) -> Option<(RequestId, String)> {
        let token = token?;
        let held = self.state.0.lock().expect("motion owner");
        if self.emergency_stop.is_latched() {
            return None;
        }
        let lease = held.as_ref().filter(|lease| lease.accepts(token))?;
        match predecessor {
            Some(from) => {
                let next = lease.next.as_ref()?;
                (next.predecessor == from && !next.run.closing)
                    .then(|| (next.run.original.clone(), next.run.skill.clone()))
            }
            None if lease.next.is_none() => {
                Some((lease.current.original.clone(), lease.current.skill.clone()))
            }
            _ => None,
        }
    }

    #[cfg(test)]
    pub fn switching(&self) -> bool {
        self.state
            .0
            .lock()
            .expect("motion owner")
            .as_ref()
            .is_some_and(|lease| lease.next.is_some())
    }

    pub fn reserve_successor(
        &self,
        token: &str,
        parent: &RequestId,
        predecessor: u64,
        requested: RequestId,
        skill: &str,
        prepared: serde_json::Value,
    ) -> Option<serde_json::Value> {
        let mut held = self.state.0.lock().expect("motion owner");
        if self.emergency_stop.is_latched() {
            return None;
        }
        let lease = held
            .as_mut()
            .filter(|lease| lease.accepts(token) && &lease.current.original == parent)?;
        let next = lease.next.get_or_insert_with(|| Successor {
            run: Run::new(requested, skill),
            predecessor,
            prepared,
        });
        (next.predecessor == predecessor && next.run.skill == skill && !next.run.closing)
            .then(|| next.prepared.clone())
    }

    pub fn already_adopted(&self, token: &str, from: u64, original: &RequestId) -> bool {
        self.state
            .0
            .lock()
            .expect("motion owner")
            .as_ref()
            .is_some_and(|lease| {
                lease.accepts(token)
                    && lease.adopted_from == Some(from)
                    && &lease.current.original == original
            })
    }

    pub fn adopt_successor(&self, token: &str, original: &RequestId) -> bool {
        let mut held = self.state.0.lock().expect("motion owner");
        if self.emergency_stop.is_latched() {
            return false;
        }
        let Some(lease) = held.as_mut().filter(|lease| lease.accepts(token)) else {
            return false;
        };
        if &lease.current.original == original {
            return true;
        }
        if !lease
            .next
            .as_ref()
            .is_some_and(|next| &next.run.original == original && !next.run.closing)
        {
            return false;
        }
        let accepted = lease.next.take().expect("checked successor");
        lease.adopted_from = Some(accepted.predecessor);
        lease.current = accepted.run;
        self.state.1.notify_all();
        true
    }

    pub fn begin_withdrawal(&self, original: &RequestId) {
        let mut held = self.state.0.lock().expect("motion owner");
        if let Some(lease) = held.as_mut() {
            if &lease.current.original == original
                && let Some(next) = &mut lease.next
            {
                next.run.closing = true;
            }
            if let Some(run) = lease.run_mut(original) {
                run.closing = true;
            }
            self.state.1.notify_all();
        }
    }

    pub fn observe_ended_task(&self, original: &RequestId, task: u64) {
        let mut held = self.state.0.lock().expect("motion owner");
        if let Some(run) = held.as_mut().and_then(|lease| lease.run_mut(original)) {
            run.withdrawn_task = Some(task);
            self.state.1.notify_all();
        }
    }

    pub fn observe_withdrawal(
        &self,
        original: &RequestId,
        result: &Result<SubmissionWithdrawal, ClientError>,
    ) {
        let mut held = self.state.0.lock().expect("motion owner");
        let Some(run) = held.as_mut().and_then(|lease| lease.run_mut(original)) else {
            return;
        };
        match result {
            Ok(SubmissionWithdrawal::PreventedAdmission) => {
                drop(held);
                self.finish(original);
                return;
            }
            Err(ClientError::Rejected(failure)) if closed_without_admission(failure.code()) => {
                drop(held);
                self.finish(original);
                return;
            }
            Ok(SubmissionWithdrawal::Task(record)) => {
                run.withdrawn_task = record.receipt.as_ref().map(|receipt| receipt.task_id);
            }
            _ => {}
        }
        self.state.1.notify_all();
    }

    fn watch(&self, lease_id: u64) {
        let (state, wake) = &*self.state;
        let mut held = state.lock().expect("motion owner");
        let mut next_hold_poll: Option<Instant> = None;
        loop {
            let now = Instant::now();
            let idle_check = {
                let Some(lease) = held.as_mut().filter(|lease| lease.id == lease_id) else {
                    return;
                };
                if !lease.browser_revoked {
                    next_hold_poll = None;
                }
                let remaining = lease.until.saturating_duration_since(now);
                if remaining.is_zero() && !lease.current.closing {
                    // Browser lease expired: revoke browser write authority immediately and
                    // close any pending switch successor. Board-local upright hold runs under
                    // local console/Control supervision, never extending browser write rights.
                    lease.browser_revoked = true;
                    if let Some(next) = &mut lease.next {
                        next.run.closing = true;
                    }
                    if let Some(hold) = self.upright_hold.as_ref() {
                        if next_hold_poll.is_none_or(|at| now >= at) {
                            if !lease.hold_is_fresh(now, self.idle) {
                                lease.hold_confirmed_at = None;
                            }
                            let confirm_deadline = *lease
                                .hold_confirm_deadline
                                .get_or_insert_with(|| now + self.hold_confirm_budget());
                            Some((
                                lease.current.original.clone(),
                                lease.current.skill.clone(),
                                confirm_deadline,
                                Arc::clone(hold),
                            ))
                        } else {
                            None
                        }
                    } else {
                        lease.current.closing = true;
                        None
                    }
                } else {
                    None
                }
            };
            if let Some((original, skill, confirm_deadline, hold)) = idle_check {
                drop(held);
                let outcome =
                    if let Ok(client) = Client::new_until(&self.endpoint, confirm_deadline) {
                        hold(&client, &original, &skill)
                    } else {
                        HoldOutcome::Retry
                    };
                held = state.lock().expect("motion owner");
                let Some(lease) = held.as_mut().filter(|lease| lease.id == lease_id) else {
                    return;
                };
                if !lease.current.closing && lease.browser_revoked {
                    let after = Instant::now();
                    match outcome {
                        HoldOutcome::ConfirmedHeld if after <= confirm_deadline => {
                            lease.hold_confirmed_at = Some(after);
                            lease.hold_confirm_epoch = lease.hold_confirm_epoch.wrapping_add(1);
                            lease.hold_confirm_deadline = None;
                            next_hold_poll = Some(after + self.idle);
                        }
                        HoldOutcome::ConfirmedHeld => {
                            lease.hold_confirmed_at = None;
                            lease.current.closing = true;
                            next_hold_poll = None;
                        }
                        HoldOutcome::PendingConfirm | HoldOutcome::Retry => {
                            // Revoke reclaimability immediately whenever the current hold check
                            // is uncertain or pending confirmation — never reuse an older poll.
                            lease.hold_confirmed_at = None;
                            let remaining_confirm =
                                confirm_deadline.saturating_duration_since(after);
                            if remaining_confirm.is_zero() {
                                lease.current.closing = true;
                                next_hold_poll = None;
                            } else {
                                let retry_delay = remaining_confirm
                                    .min(self.timeout.min(Duration::from_millis(100)));
                                next_hold_poll = Some(after + retry_delay);
                            }
                        }
                        HoldOutcome::WithdrawOrFinish => {
                            lease.hold_confirmed_at = None;
                            lease.current.closing = true;
                            next_hold_poll = None;
                        }
                    }
                }
            }
            let Some(lease) = held.as_mut().filter(|lease| lease.id == lease_id) else {
                return;
            };
            let closing: Vec<_> = lease
                .next
                .iter()
                .map(|next| &next.run)
                .chain(std::iter::once(&lease.current))
                .filter(|run| run.closing)
                .map(|run| (run.original.clone(), run.withdrawn_task))
                .collect();
            if closing.is_empty() {
                let wait_for = if let Some(poll_at) = next_hold_poll {
                    poll_at.saturating_duration_since(Instant::now())
                } else {
                    lease.until.saturating_duration_since(Instant::now())
                };
                if !wait_for.is_zero() {
                    held = wake.wait_timeout(held, wait_for).expect("motion owner").0;
                }
                continue;
            }
            drop(held);
            for (original, task) in &closing {
                if let Some(task) = task {
                    if let Ok(client) = Client::new(&self.endpoint, self.timeout)
                        && let Ok(LookupResult::Returned(result)) =
                            task_device::handbacks(&client, *task, None)
                        && result["settled"] == true
                    {
                        self.finish(original);
                    }
                } else {
                    self.withdraw_if_needed(original);
                }
            }
            held = state.lock().expect("motion owner");
            if held.as_ref().is_none_or(|lease| lease.id != lease_id) {
                return;
            }
            let changed = closing.iter().any(|(id, task)| {
                held.as_mut()
                    .and_then(|lease| lease.run_mut(id))
                    .is_none_or(|run| run.withdrawn_task != *task)
            });
            if !changed {
                let mut wait_for = self.timeout.min(Duration::from_millis(100));
                if let Some(poll_at) = next_hold_poll {
                    wait_for = wait_for.min(poll_at.saturating_duration_since(Instant::now()));
                }
                if !wait_for.is_zero() {
                    held = wake.wait_timeout(held, wait_for).expect("motion owner").0;
                }
            }
        }
    }

    fn withdraw_if_needed(&self, original: &RequestId) {
        // The HTTP path uses this same exchange slot.
        let _slot = self.withdrawal.lock().expect("motion withdrawal");
        let pending = self
            .state
            .0
            .lock()
            .expect("motion owner")
            .as_mut()
            .and_then(|lease| lease.run_mut(original))
            .is_some_and(|run| run.closing && run.withdrawn_task.is_none());
        if pending && let Ok(client) = Client::new(&self.endpoint, self.timeout) {
            self.observe_withdrawal(original, &client.withdraw_submission(original.clone()));
        }
    }
}

pub(crate) fn closed_without_admission(code: FailureCode) -> bool {
    crate::task_actions::submission_settled_without_task(code)
}

use crate::control::lock_until;

#[cfg(test)]
mod tests {
    use super::*;
    use onboard_task_api::identity::OperationKind;
    use onboard_task_api::task::TaskState;
    use onboard_task_api::wire::{
        Failure, Operation, Outcome, Reply, Request, read_frame, write_frame,
    };
    use std::os::unix::net::UnixListener;

    #[test]
    fn an_unacknowledged_switch_needs_two_settled_runs_before_restart() {
        use onboard_task_api::task::TaskReceipt;

        let dir = std::env::temp_dir().join(format!("switch-settlement-{}", std::process::id()));
        std::fs::create_dir(&dir).unwrap();
        let path = dir.join("task.sock");
        let socket = UnixListener::bind(&path).unwrap();
        let client = Client::new(&path, Duration::from_secs(2)).unwrap();
        let owner = Owner::new(
            &path,
            Duration::from_secs(2),
            Duration::from_secs(60),
            Arc::default(),
        );
        let original = |name: &str| RequestId {
            operation_id: name.into(),
            kind: OperationKind::SubmitTask as i32,
            ..Default::default()
        };
        let first = original("walk");
        let next = original("rise");
        let (token, _) = owner.open(first.clone(), "walk").unwrap().unwrap();
        owner
            .reserve_successor(
                &token,
                &first,
                3,
                next.clone(),
                "rise",
                serde_json::json!({}),
            )
            .unwrap();
        let peer = thread::spawn(move || {
            for (id, task_id, state) in [
                (&next, 2, None),
                (&next, 2, Some(TaskState::Active)),
                (&next, 2, Some(TaskState::Interrupted)),
                (&first, 1, Some(TaskState::Active)),
                (&next, 2, Some(TaskState::Interrupted)),
                (&first, 1, Some(TaskState::Interrupted)),
            ] {
                let (mut stream, _) = socket.accept().unwrap();
                let request: Request = read_frame(&mut stream).unwrap();
                assert!(
                    matches!(request.operation, Some(Operation::QueryTask(query))
                    if query.query == Some(TaskQuery::Submission(id.clone())))
                );
                let outcome = match state {
                    Some(state) => Outcome::TaskRecord(TaskRecord {
                        state: state as i32,
                        receipt: Some(TaskReceipt {
                            task_id,
                            ..Default::default()
                        }),
                        ..Default::default()
                    }),
                    None => Outcome::Failure(Failure {
                        code: FailureCode::NotAdmitted as i32,
                        detail: "Submission unknown".into(),
                    }),
                };
                write_frame(
                    &mut stream,
                    &Reply {
                        outcome: Some(outcome),
                    },
                )
                .unwrap();
            }
        });
        for _ in 0..3 {
            assert!(!owner.ready(&client).unwrap());
            assert!(owner.switching());
        }
        assert!(owner.ready(&client).unwrap());
        assert!(owner.authorize(Some(&token), false).is_none());
        peer.join().unwrap();
        std::fs::remove_file(path).unwrap();
        std::fs::remove_dir(dir).unwrap();
    }

    #[test]
    fn a_switch_keeps_one_lease_and_one_original_until_adoption() {
        let owner = Owner::new(
            Path::new("/unused"),
            Duration::from_secs(1),
            Duration::from_secs(60),
            Arc::default(),
        );
        let id = |name: &str| RequestId {
            operation_id: name.into(),
            kind: OperationKind::SubmitTask as i32,
            ..Default::default()
        };
        let old = id("walk");
        let next = id("transition");
        let (token, _) = owner.open(old.clone(), "walk").unwrap().unwrap();
        let reserve = |who: &str, from, original, skill, n| {
            owner.reserve_successor(
                who,
                &old,
                from,
                original,
                skill,
                serde_json::json!({"nonce": n}),
            )
        };
        assert!(reserve("another-tab", u64::MAX, next.clone(), "lower", 1).is_none());
        assert_eq!(
            reserve(&token, u64::MAX, next.clone(), "lower", 2),
            Some(serde_json::json!({"nonce":2}))
        );
        assert_eq!(
            reserve(&token, u64::MAX, id("duplicate"), "lower", 3),
            Some(serde_json::json!({"nonce":2}))
        );
        assert!(reserve(&token, 2, id("wrong-source"), "lower", 4).is_none());
        assert!(reserve(&token, u64::MAX, id("other"), "rise", 5).is_none());
        assert!(!owner.finish(&old));
        assert_eq!(owner.authorize(Some(&token), true).unwrap().0, old);
        assert_eq!(owner.successor(&token, u64::MAX).unwrap().0, next);
        assert!(!owner.already_adopted(&token, u64::MAX, &old));
        assert!(owner.adopt_successor(&token, &next));
        assert!(owner.already_adopted(&token, u64::MAX, &next));
        assert!(!owner.already_adopted(&token, 2, &next));
        assert_eq!(owner.authorize(Some(&token), true).unwrap().0, next);
        assert!(owner.finish(&next));
    }

    #[test]
    fn next_session_can_open_after_original_handback_without_waiting_for_idle() {
        use onboard_task_api::task::{TaskReceipt, TaskRecord};

        let dir = std::env::temp_dir().join(format!("motion-handback-{}", std::process::id()));
        std::fs::create_dir(&dir).unwrap();
        let path = dir.join("task.sock");
        let socket = UnixListener::bind(&path).unwrap();
        let timeout = Duration::from_secs(2);
        let owner = Owner::new(&path, timeout, Duration::from_secs(60), Arc::default());
        let original = RequestId {
            operation_id: "first-task".into(),
            kind: OperationKind::SubmitTask as i32,
            ..Default::default()
        };
        let (first, _) = owner.open(original.clone(), "walk").unwrap().unwrap();
        let expected = original.clone();
        let peer = thread::spawn(move || {
            for state in [TaskState::Active, TaskState::Succeeded] {
                let (mut stream, _) = socket.accept().unwrap();
                let request: Request = read_frame(&mut stream).unwrap();
                assert!(
                    matches!(request.operation, Some(Operation::QueryTask(query)) if query.query == Some(TaskQuery::Submission(expected.clone())))
                );
                let record = TaskRecord {
                    state: state as i32,
                    receipt: Some(TaskReceipt {
                        task_id: 7,
                        ..Default::default()
                    }),
                    ..Default::default()
                };
                write_frame(
                    &mut stream,
                    &Reply {
                        outcome: Some(Outcome::TaskRecord(record)),
                    },
                )
                .unwrap();
            }
        });
        let client = Client::new(&path, timeout).unwrap();
        assert!(!owner.ready(&client).unwrap());
        assert!(owner.authorize(Some(&first), false).is_some());
        assert!(owner.ready(&client).unwrap());
        peer.join().unwrap();
        let next = RequestId {
            operation_id: "second-task".into(),
            ..original
        };
        let (token, _) = owner.open(next.clone(), "walk").unwrap().unwrap();
        assert!(owner.authorize(Some(&first), true).is_none());
        assert_eq!(
            owner.authorize(Some(&token), false),
            Some((next.clone(), "walk".into()))
        );
        assert!(owner.finish(&next));
        std::fs::remove_file(path).unwrap();
        std::fs::remove_dir(dir).unwrap();
    }

    #[test]
    fn explicit_withdrawal_and_idle_share_one_provider_exchange() {
        let dir = std::env::temp_dir().join(format!("motion-withdraw-{}", std::process::id()));
        std::fs::create_dir(&dir).unwrap();
        let path = dir.join("task.sock");
        let socket = UnixListener::bind(&path).unwrap();
        let timeout = Duration::from_secs(1);
        let idle = Duration::from_millis(30);
        let withdrawal = Arc::new(Mutex::new(()));
        let owner = Owner::new(&path, timeout, idle, Arc::clone(&withdrawal));
        let original = RequestId {
            operation_id: "explicit-withdrawal".into(),
            kind: OperationKind::SubmitTask as i32,
            ..Default::default()
        };
        let request = original.clone();
        let http = owner.clone();
        let slot = withdrawal.lock().unwrap();
        owner.open(original.clone(), "walk").unwrap().unwrap();
        let explicit = thread::spawn(move || {
            // The HTTP caller holds the withdrawal slot until disposition is recorded.
            http.begin_withdrawal(&request);
            let client = Client::new(&path, timeout).unwrap();
            let result = client.withdraw_submission(request.clone());
            http.observe_withdrawal(&request, &result);
            assert!(matches!(
                result,
                Ok(SubmissionWithdrawal::PreventedAdmission)
            ));
        });
        let (mut stream, _) = socket.accept().unwrap();
        let received: Request = read_frame(&mut stream).unwrap();
        assert!(matches!(
            received.operation,
            Some(Operation::WithdrawSubmission(withdraw)) if withdraw.submission == Some(original)
        ));
        socket.set_nonblocking(true).unwrap();
        thread::sleep(idle * 3);
        assert_eq!(
            socket.accept().unwrap_err().kind(),
            std::io::ErrorKind::WouldBlock
        );
        write_frame(
            &mut stream,
            &Reply {
                outcome: Some(Outcome::Failure(Failure {
                    code: FailureCode::Cancelled as i32,
                    detail: "Withdrawn before admission".into(),
                })),
            },
        )
        .unwrap();
        explicit.join().unwrap();
        drop(slot);
        assert!(owner.state.0.lock().unwrap().is_none());
        assert_eq!(
            socket.accept().unwrap_err().kind(),
            std::io::ErrorKind::WouldBlock
        );
        std::fs::remove_file(dir.join("task.sock")).unwrap();
        std::fs::remove_dir(dir).unwrap();
    }

    #[test]
    fn idle_tab_withdraws_its_original_without_another_browser_request() {
        let dir = std::env::temp_dir().join(format!("motion-idle-{}", std::process::id()));
        std::fs::create_dir(&dir).unwrap();
        let path = dir.join("task.sock");
        let socket = UnixListener::bind(&path).unwrap();
        socket.set_nonblocking(true).unwrap();
        let owner = Owner::new(
            &path,
            Duration::from_secs(1),
            Duration::from_millis(30),
            Arc::default(),
        );
        let id = RequestId {
            operation_id: "lost-tab".into(),
            kind: OperationKind::SubmitTask as i32,
            ..Default::default()
        };
        let (token, _) = owner.open(id.clone(), "walk").unwrap().unwrap();
        assert!(owner.authorize(Some("other-tab"), true).is_none());
        let started = Instant::now();
        let mut peer = loop {
            if let Ok((peer, _)) = socket.accept() {
                break peer;
            }
            assert!(
                started.elapsed() < Duration::from_secs(3),
                "Idle motion session did not withdraw"
            );
            thread::sleep(Duration::from_millis(2));
        };
        let request: Request = read_frame(&mut peer).unwrap();
        assert!(
            matches!(request.operation, Some(Operation::WithdrawSubmission(withdraw)) if withdraw.submission == Some(id))
        );
        assert!(owner.authorize(Some(&token), true).is_none());
        write_frame(
            &mut peer,
            &Reply {
                outcome: Some(Outcome::Failure(Failure {
                    code: FailureCode::Cancelled as i32,
                    detail: "Withdrawn before admission".into(),
                })),
            },
        )
        .unwrap();
        drop(peer);
        drop(socket);
        std::fs::remove_file(path).unwrap();
        std::fs::remove_dir(dir).unwrap();
    }

    #[test]
    fn upright_hold_revokes_browser_lease_on_idle_while_holding_robot_upright() {
        use std::sync::atomic::{AtomicUsize, Ordering};

        let dir = std::env::temp_dir().join(format!("motion-upright-hold-{}", std::process::id()));
        std::fs::create_dir(&dir).unwrap();
        let path = dir.join("task.sock");
        let socket = UnixListener::bind(&path).unwrap();
        socket.set_nonblocking(true).unwrap();

        let hold_calls = Arc::new(AtomicUsize::new(0));
        let hold_calls_cb = Arc::clone(&hold_calls);
        let owner = Owner::new(
            &path,
            Duration::from_secs(1),
            Duration::from_millis(30),
            Arc::default(),
        )
        .with_upright_hold(Arc::new(move |_client, _original, _skill| {
            hold_calls_cb.fetch_add(1, Ordering::SeqCst);
            HoldOutcome::ConfirmedHeld
        }));
        let id = RequestId {
            operation_id: "hidden-tab-walk".into(),
            kind: OperationKind::SubmitTask as i32,
            ..Default::default()
        };
        let (token, _) = owner.open(id.clone(), "bipedal_walk").unwrap().unwrap();

        // Wait past idle timeout so watch() revokes browser write lease and enters upright hold.
        let started = Instant::now();
        while hold_calls.load(Ordering::SeqCst) == 0 {
            assert!(
                started.elapsed() < Duration::from_secs(2),
                "upright hold callback never fired"
            );
            thread::sleep(Duration::from_millis(5));
        }

        // No withdrawal must have been sent while Control holds the robot upright.
        assert_eq!(
            socket.accept().unwrap_err().kind(),
            std::io::ErrorKind::WouldBlock
        );
        // Expired browser write token MUST be revoked and rejected (decoupled from upright hold).
        assert!(
            owner.authorize(Some(&token), true).is_none(),
            "expired browser token must not retain write authority during upright hold"
        );
        assert!(
            owner.resume(&id).is_none(),
            "expired browser session must not silently resume write authority"
        );

        // Explicit withdrawal (Cancel / operator stop) still withdraws cleanly.
        owner.begin_withdrawal(&id);
        let wait_withdraw = Instant::now();
        let mut peer = loop {
            if let Ok((peer, _)) = socket.accept() {
                break peer;
            }
            assert!(wait_withdraw.elapsed() < Duration::from_secs(2));
            thread::sleep(Duration::from_millis(2));
        };
        let request: Request = read_frame(&mut peer).unwrap();
        assert!(
            matches!(request.operation, Some(Operation::WithdrawSubmission(w)) if w.submission == Some(id))
        );
        write_frame(
            &mut peer,
            &Reply {
                outcome: Some(Outcome::Failure(Failure {
                    code: FailureCode::Cancelled as i32,
                    detail: "Withdrawn".into(),
                })),
            },
        )
        .unwrap();
        drop(peer);
        drop(socket);
        std::fs::remove_file(path).unwrap();
        std::fs::remove_dir(dir).unwrap();
    }

    #[test]
    fn upright_hold_withdraws_unadmitted_prepare_on_idle() {
        let dir =
            std::env::temp_dir().join(format!("motion-upright-prepare-{}", std::process::id()));
        std::fs::create_dir(&dir).unwrap();
        let path = dir.join("task.sock");
        let socket = UnixListener::bind(&path).unwrap();
        socket.set_nonblocking(true).unwrap();

        let owner = Owner::new(
            &path,
            Duration::from_secs(1),
            Duration::from_millis(30),
            Arc::default(),
        )
        .with_upright_hold(Arc::new(|_client, _original, _skill| {
            HoldOutcome::WithdrawOrFinish
        }));
        let id = RequestId {
            operation_id: "abandoned-prepare".into(),
            kind: OperationKind::SubmitTask as i32,
            ..Default::default()
        };
        let (token, _) = owner.open(id.clone(), "bipedal_walk").unwrap().unwrap();
        let started = Instant::now();
        let mut peer = loop {
            if let Ok((peer, _)) = socket.accept() {
                break peer;
            }
            assert!(started.elapsed() < Duration::from_secs(2));
            thread::sleep(Duration::from_millis(2));
        };
        let request: Request = read_frame(&mut peer).unwrap();
        assert!(
            matches!(request.operation, Some(Operation::WithdrawSubmission(w)) if w.submission == Some(id))
        );
        assert!(owner.authorize(Some(&token), true).is_none());
        write_frame(
            &mut peer,
            &Reply {
                outcome: Some(Outcome::Failure(Failure {
                    code: FailureCode::Cancelled as i32,
                    detail: "Withdrawn before admission".into(),
                })),
            },
        )
        .unwrap();
        drop(peer);
        drop(socket);
        std::fs::remove_file(path).unwrap();
        std::fs::remove_dir(dir).unwrap();
    }

    #[test]
    fn upright_hold_escalates_to_withdrawal_when_confirmation_times_out() {
        let dir = std::env::temp_dir().join(format!(
            "motion-upright-confirm-timeout-{}",
            std::process::id()
        ));
        std::fs::create_dir(&dir).unwrap();
        let path = dir.join("task.sock");
        let socket = UnixListener::bind(&path).unwrap();
        socket.set_nonblocking(true).unwrap();

        let owner = Owner::new(
            &path,
            Duration::from_millis(200),
            Duration::from_millis(25),
            Arc::default(),
        )
        .with_upright_hold(Arc::new(|_client, _original, _skill| {
            HoldOutcome::PendingConfirm
        }));
        let id = RequestId {
            operation_id: "unconfirmed-stop".into(),
            kind: OperationKind::SubmitTask as i32,
            ..Default::default()
        };
        let (token, _) = owner.open(id.clone(), "bipedal_walk").unwrap().unwrap();
        let started = Instant::now();
        let mut peer = loop {
            if let Ok((peer, _)) = socket.accept() {
                break peer;
            }
            assert!(
                started.elapsed() < Duration::from_secs(2),
                "unconfirmed upright hold must escalate to withdrawal before deadline"
            );
            thread::sleep(Duration::from_millis(5));
        };
        assert!(owner.authorize(Some(&token), true).is_none());
        let request: Request = read_frame(&mut peer).unwrap();
        assert!(
            matches!(request.operation, Some(Operation::WithdrawSubmission(w)) if w.submission == Some(id))
        );
        write_frame(
            &mut peer,
            &Reply {
                outcome: Some(Outcome::Failure(Failure {
                    code: FailureCode::Cancelled as i32,
                    detail: "Escalated withdrawal".into(),
                })),
            },
        )
        .unwrap();
        drop(peer);
        drop(socket);
        std::fs::remove_file(path).unwrap();
        std::fs::remove_dir(dir).unwrap();
    }

    #[test]
    fn upright_hold_revokes_expired_browser_and_withdraws_pending_successor() {
        use std::sync::mpsc;

        let dir = std::env::temp_dir().join(format!("motion-upright-races-{}", std::process::id()));
        std::fs::create_dir(&dir).unwrap();
        let path = dir.join("task.sock");
        let socket = UnixListener::bind(&path).unwrap();
        socket.set_nonblocking(true).unwrap();

        let (entered_tx, entered_rx) = mpsc::channel();
        let (release_tx, release_rx) = mpsc::channel();
        let release_rx = Mutex::new(release_rx);
        let owner = Owner::new(
            &path,
            Duration::from_secs(1),
            Duration::from_millis(25),
            Arc::default(),
        )
        .with_upright_hold(Arc::new(move |_client, _original, _skill| {
            let _ = entered_tx.send(());
            let _ = release_rx
                .lock()
                .unwrap()
                .recv_timeout(Duration::from_secs(2));
            HoldOutcome::ConfirmedHeld
        }));
        let id = |name: &str| RequestId {
            operation_id: name.into(),
            kind: OperationKind::SubmitTask as i32,
            ..Default::default()
        };
        let current = id("active-walk");
        let successor = id("abandoned-switch");
        let (token, _) = owner
            .open(current.clone(), "bipedal_walk")
            .unwrap()
            .unwrap();
        owner
            .reserve_successor(
                &token,
                &current,
                7,
                successor.clone(),
                "bipedal_to_quadrupedal",
                serde_json::json!({}),
            )
            .unwrap();

        entered_rx
            .recv_timeout(Duration::from_secs(2))
            .expect("hold() must fire once browser lease expires");

        // Browser write token is already revoked once lease expired, even mid-hold().
        assert!(owner.authorize(Some(&token), true).is_none());
        assert!(owner.resume(&current).is_none());
        let _ = release_tx.send(());

        // The pending successor from the disconnected tab must be withdrawn automatically
        // while the primary remains upright under ConfirmedHeld.
        let started = Instant::now();
        let mut peer = loop {
            if let Ok((peer, _)) = socket.accept() {
                break peer;
            }
            assert!(
                started.elapsed() < Duration::from_secs(2),
                "pending successor was not withdrawn after browser lease expiry"
            );
            thread::sleep(Duration::from_millis(2));
        };
        let request: Request = read_frame(&mut peer).unwrap();
        assert!(
            matches!(request.operation, Some(Operation::WithdrawSubmission(w)) if w.submission == Some(successor))
        );
        write_frame(
            &mut peer,
            &Reply {
                outcome: Some(Outcome::Failure(Failure {
                    code: FailureCode::Cancelled as i32,
                    detail: "Withdrawn".into(),
                })),
            },
        )
        .unwrap();
        drop(peer);
        let settled = Instant::now();
        while owner.switching() {
            assert!(settled.elapsed() < Duration::from_secs(2));
            thread::sleep(Duration::from_millis(2));
        }
        // Primary run stays held upright (not withdrawn) until explicit withdrawal.
        assert_eq!(
            socket.accept().unwrap_err().kind(),
            std::io::ErrorKind::WouldBlock
        );
        owner.finish(&current);
        drop(socket);
        std::fs::remove_file(path).unwrap();
        std::fs::remove_dir(dir).unwrap();
    }

    #[test]
    fn upright_hold_rejects_late_confirmed_held_past_deadline() {
        let dir = std::env::temp_dir().join(format!(
            "motion-upright-late-confirm-{}",
            std::process::id()
        ));
        std::fs::create_dir(&dir).unwrap();
        let path = dir.join("task.sock");
        let socket = UnixListener::bind(&path).unwrap();
        socket.set_nonblocking(true).unwrap();

        let owner = Owner::new(
            &path,
            Duration::from_millis(60),
            Duration::from_millis(20),
            Arc::default(),
        )
        .with_upright_hold(Arc::new(|_client, _original, _skill| {
            // Exceed hold_confirm_budget (min(timeout*2, 1000ms) = 120ms) before replying.
            thread::sleep(Duration::from_millis(180));
            HoldOutcome::ConfirmedHeld
        }));
        let id = RequestId {
            operation_id: "late-confirmed-hold".into(),
            kind: OperationKind::SubmitTask as i32,
            ..Default::default()
        };
        let (token, _) = owner.open(id.clone(), "bipedal_walk").unwrap().unwrap();
        let started = Instant::now();
        let mut peer = loop {
            if let Ok((peer, _)) = socket.accept() {
                break peer;
            }
            assert!(
                started.elapsed() < Duration::from_secs(2),
                "late ConfirmedHeld past confirm_deadline must escalate to withdrawal"
            );
            thread::sleep(Duration::from_millis(5));
        };
        assert!(owner.authorize(Some(&token), true).is_none());
        let request: Request = read_frame(&mut peer).unwrap();
        assert!(
            matches!(request.operation, Some(Operation::WithdrawSubmission(w)) if w.submission == Some(id))
        );
        write_frame(
            &mut peer,
            &Reply {
                outcome: Some(Outcome::Failure(Failure {
                    code: FailureCode::Cancelled as i32,
                    detail: "Withdrawn after late confirm".into(),
                })),
            },
        )
        .unwrap();
        drop(peer);
        drop(socket);
        std::fs::remove_file(path).unwrap();
        std::fs::remove_dir(dir).unwrap();
    }

    #[test]
    fn closing_handback_rejection_retains_withdrawn_task_until_settled() {
        use onboard_task_api::task::TaskReceipt;

        let dir =
            std::env::temp_dir().join(format!("motion-handback-rejected-{}", std::process::id()));
        std::fs::create_dir(&dir).unwrap();
        let path = dir.join("task.sock");
        let socket = UnixListener::bind(&path).unwrap();
        let owner = Owner::new(
            &path,
            Duration::from_millis(80),
            Duration::from_millis(20),
            Arc::default(),
        );
        let id = RequestId {
            operation_id: "rejected-handback".into(),
            kind: OperationKind::SubmitTask as i32,
            ..Default::default()
        };
        owner.open(id.clone(), "bipedal_walk").unwrap().unwrap();

        // 1. Idle triggers WithdrawSubmission -> returns admitted task 42.
        let (mut peer, _) = socket.accept().unwrap();
        let request: Request = read_frame(&mut peer).unwrap();
        assert!(
            matches!(request.operation, Some(Operation::WithdrawSubmission(w)) if w.submission == Some(id.clone()))
        );
        write_frame(
            &mut peer,
            &Reply {
                outcome: Some(Outcome::TaskRecord(TaskRecord {
                    state: TaskState::Active as i32,
                    receipt: Some(TaskReceipt {
                        task_id: 42,
                        ..Default::default()
                    }),
                    ..Default::default()
                })),
            },
        )
        .unwrap();
        drop(peer);

        // 2. First handback query returns Rejected (CapacityUnavailable): must NOT finish!
        let (mut peer, _) = socket.accept().unwrap();
        let request: Request = read_frame(&mut peer).unwrap();
        assert!(matches!(
            request.operation,
            Some(Operation::QueryTask(q)) if q.query == Some(TaskQuery::TaskId(42))
        ));
        write_frame(
            &mut peer,
            &Reply {
                outcome: Some(Outcome::Failure(Failure {
                    code: FailureCode::CapacityUnavailable as i32,
                    detail: "Busy".into(),
                })),
            },
        )
        .unwrap();
        drop(peer);

        // 3. Second handback query must still query task 42 (not dropped), and only finish on settled.
        let (mut peer, _) = socket.accept().unwrap();
        let request: Request = read_frame(&mut peer).unwrap();
        assert!(matches!(
            request.operation,
            Some(Operation::QueryTask(q)) if q.query == Some(TaskQuery::TaskId(42))
        ));
        {
            let held = owner.state.0.lock().unwrap();
            let lease = held
                .as_ref()
                .expect("rejected handback query must keep lease active");
            assert_eq!(lease.current.withdrawn_task, Some(42));
            assert!(lease.current.closing);
        }
        write_frame(
            &mut peer,
            &Reply {
                outcome: Some(Outcome::TaskRecord(TaskRecord {
                    state: TaskState::Interrupted as i32,
                    receipt: Some(TaskReceipt {
                        task_id: 42,
                        ..Default::default()
                    }),
                    ..Default::default()
                })),
            },
        )
        .unwrap();
        drop(peer);

        let waited = Instant::now();
        while owner.state.0.lock().unwrap().is_some() {
            assert!(
                waited.elapsed() < Duration::from_secs(2),
                "settled handback did not finish closing lease"
            );
            thread::sleep(Duration::from_millis(5));
        }
        drop(socket);
        std::fs::remove_file(path).unwrap();
        std::fs::remove_dir(dir).unwrap();
    }

    #[test]
    fn reclaim_rotates_token_only_after_confirmed_upright_hold_and_keeps_old_revoked() {
        let dir = std::env::temp_dir().join(format!("hold-reclaim-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir(&dir).unwrap();
        let path = dir.join("task.sock");
        let socket = UnixListener::bind(&path).unwrap();
        let accept_thread = thread::spawn(move || {
            for _ in 0..4 {
                let _ = socket.accept();
            }
        });
        let owner = Owner::new(
            &path,
            Duration::from_millis(200),
            Duration::from_millis(40),
            Arc::default(),
        )
        .with_upright_hold(Arc::new(|_, _, _| HoldOutcome::ConfirmedHeld));
        let req_id = RequestId {
            operation_id: "upright-hold-1".into(),
            kind: OperationKind::SubmitTask as i32,
            ..Default::default()
        };
        let (old_token, _) = owner.open(req_id.clone(), "bipedal_walk").unwrap().unwrap();
        // Cannot reclaim while active before timeout
        assert!(owner.reclaim().unwrap().is_none());

        // Wait for idle timeout + ConfirmedHeld
        let start = Instant::now();
        while !owner.hold_status()["reclaimable"]
            .as_bool()
            .unwrap_or(false)
        {
            assert!(
                start.elapsed() < Duration::from_secs(2),
                "hold never confirmed"
            );
            thread::sleep(Duration::from_millis(10));
        }
        // Old expired token is strictly rejected
        assert!(owner.authorize(Some(&old_token), true).is_none());

        // Reclaim issues a brand-new token and keeps old token permanently dead
        let reclaimed = owner
            .reclaim()
            .unwrap()
            .expect("confirmed hold must be reclaimable");
        assert_ne!(reclaimed.token, old_token);
        assert_eq!(reclaimed.skill, "bipedal_walk");
        assert_eq!(reclaimed.original, req_id);
        assert!(owner.authorize(Some(&old_token), true).is_none());
        assert!(owner.authorize(Some(&reclaimed.token), true).is_some());

        // Force withdraw closes lease and honestly reports Unconfirmed when task runtime
        // does not respond with confirmed device handback before the deadline.
        let stop_status = owner.force_withdraw_all(Instant::now() + Duration::from_millis(120));
        assert_eq!(stop_status, StopStatus::Unconfirmed);
        assert!(owner.authorize(Some(&reclaimed.token), false).is_none());
        drop(accept_thread);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn reclaim_is_revoked_immediately_when_follow_up_poll_returns_pending_or_retry() {
        // Regression: an earlier ConfirmedHeld must never allow reclaim()
        // once a subsequent poll returns PendingConfirm or Retry (even while retry budget remains).
        use std::sync::atomic::AtomicUsize;

        let dir = std::env::temp_dir().join(format!(
            "onboard-reclaim-stale-{}",
            NEXT_LEASE_ID.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir(&dir).unwrap();
        let path = dir.join("task.sock");
        let socket = UnixListener::bind(&path).unwrap();
        let _accept = thread::spawn(move || {
            for _ in 0..8 {
                let _ = socket.accept();
            }
        });
        let polls = Arc::new(AtomicUsize::new(0));
        let polls_cb = Arc::clone(&polls);
        let owner = Owner::new(
            &path,
            Duration::from_millis(400),
            Duration::from_millis(50),
            Arc::default(),
        )
        .with_upright_hold(Arc::new(move |_, _, _| {
            let n = polls_cb.fetch_add(1, Ordering::SeqCst);
            if n == 0 {
                HoldOutcome::ConfirmedHeld
            } else {
                HoldOutcome::PendingConfirm
            }
        }));
        let req_id = RequestId {
            operation_id: "upright-hold-stale".into(),
            kind: OperationKind::SubmitTask as i32,
            ..Default::default()
        };
        let _ = owner.open(req_id, "bipedal_walk").unwrap().unwrap();

        // Before first device hold confirmation, holding_upright must be false.
        assert!(
            !owner.hold_status()["holding_upright"]
                .as_bool()
                .unwrap_or(true),
            "holding_upright must be false before device hold confirmation"
        );

        // Wait for poll 0 (ConfirmedHeld)
        let start = Instant::now();
        while !owner.hold_status()["reclaimable"]
            .as_bool()
            .unwrap_or(false)
        {
            assert!(start.elapsed() < Duration::from_secs(2));
            thread::sleep(Duration::from_millis(5));
        }
        assert!(
            owner.hold_status()["holding_upright"]
                .as_bool()
                .unwrap_or(false),
            "holding_upright must be true while device hold confirmation is fresh"
        );
        // Wait for poll 1 (PendingConfirm) — reclaim and holding_upright must immediately be cleared!
        let start2 = Instant::now();
        while polls.load(Ordering::SeqCst) < 2 {
            assert!(start2.elapsed() < Duration::from_secs(2));
            thread::sleep(Duration::from_millis(5));
        }
        // Give watcher a moment to record PendingConfirm while still within hold confirm budget.
        thread::sleep(Duration::from_millis(15));
        let status = owner.hold_status();
        assert!(
            !status["holding_upright"].as_bool().unwrap_or(true),
            "holding_upright must drop immediately on PendingConfirm"
        );
        assert!(
            !status["reclaimable"].as_bool().unwrap_or(true),
            "reclaimable must drop immediately on PendingConfirm"
        );
        assert!(
            owner.reclaim().unwrap().is_none(),
            "reclaim() must reject stale ConfirmedHeld after PendingConfirm"
        );

        let _ = owner.force_withdraw_all(Instant::now() + Duration::from_millis(10));
        let _ = std::fs::remove_dir_all(&dir);
    }
}
