// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

mod jog;

use std::{
    collections::{BTreeMap, BTreeSet},
    io::Write as _,
    os::fd::{AsFd, AsRawFd, BorrowedFd, FromRawFd, OwnedFd},
    path::Path,
    sync::{
        Arc, Condvar, Mutex, MutexGuard, TryLockError, Weak,
        mpsc::{self, Receiver, SyncSender},
    },
    thread::{self, JoinHandle},
    time::{Duration, Instant},
};

use anyhow::{Context, Result, anyhow, ensure};
use onboard_operator_client::{ControlClient, PreparedRequest, Session};
use onboard_robot_control_sdk::{
    BootTime, GimbalControl, JointLimit, JointWaypoint, Operation, OperationKind, Outcome,
    ReleaseTarget, Request,
};
use serde::Serialize;
use serde_json::{Value, json};
use subtle::ConstantTimeEq;

pub use jog::Operation as JogOperation;
pub use onboard_robot_control_sdk::{GimbalCommand, GimbalJointTarget, TeachingMode};

pub type ConfiguredBodyProbe =
    Arc<dyn Fn(Instant) -> Option<(String, BTreeSet<String>)> + Send + Sync>;

#[derive(Clone)]
pub struct Scope {
    pub name: String,
    pub socket: std::path::PathBuf,
    pub binding: String,
    pub mode: String,
}

#[derive(Clone, Debug, Serialize)]
pub struct GimbalControlSummary {
    pub resource: String,
    pub yaw_deg: [f32; 2],
    pub pitch_deg: [f32; 2],
    pub roll_deg: Option<[f32; 2]>,
}

impl From<&GimbalControl> for GimbalControlSummary {
    fn from(control: &GimbalControl) -> Self {
        Self {
            resource: control.resource.clone(),
            yaw_deg: control.yaw_deg,
            pitch_deg: control.pitch_deg,
            roll_deg: control.roll_deg,
        }
    }
}

#[derive(Clone, Debug, Serialize)]
pub struct JointModeInfo {
    pub binding: String,
    pub mode: String,
    pub model_sha256: Option<String>,
    pub joint_limits: Vec<JointLimit>,
}

#[derive(Clone, Debug, Serialize)]
pub struct GimbalModeInfo {
    pub binding: String,
    pub mode: String,
    pub gimbal_control: GimbalControlSummary,
}

#[derive(Clone, Debug, Serialize)]
pub struct OpenedSession {
    pub session: String,
    pub scope: String,
    pub heartbeat_ms: u64,
    pub joint_limits: Option<Vec<JointLimit>>,
    pub gimbal_control: Option<GimbalControlSummary>,
    pub teaching: Option<TeachingMode>,
    pub binding: String,
    pub mode: String,
    pub model_sha256: Option<String>,
}

/// Outcome of a tokenless emergency stop on the active Robot Control session.
#[derive(Clone, Debug)]
pub struct ControlStopReport {
    pub scope: Option<String>,
    pub state: &'static str,
}

impl ControlStopReport {
    pub fn is_confirmed_or_idle(&self) -> bool {
        matches!(self.state, "idle" | "confirmed_released")
    }
}

#[derive(Debug, PartialEq, Eq)]
pub struct EmergencyStopLatched;

impl std::fmt::Display for EmergencyStopLatched {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        formatter.write_str(
            "Emergency stop is latched; clear E-Stop before starting new control or motion",
        )
    }
}

impl std::error::Error for EmergencyStopLatched {}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum EmergencyStopPhase {
    Open { epoch: u64 },
    Stopping { epoch: u64 },
    StoppedConfirmed { epoch: u64 },
    StoppedUnconfirmed { epoch: u64 },
}

impl Default for EmergencyStopPhase {
    fn default() -> Self {
        Self::Open { epoch: 0 }
    }
}

impl EmergencyStopPhase {
    fn epoch(self) -> u64 {
        match self {
            Self::Open { epoch }
            | Self::Stopping { epoch }
            | Self::StoppedConfirmed { epoch }
            | Self::StoppedUnconfirmed { epoch } => epoch,
        }
    }

    fn is_latched(self) -> bool {
        !matches!(self, Self::Open { .. })
    }

    fn confirmed_released(self) -> Option<bool> {
        match self {
            Self::Open { .. } | Self::Stopping { .. } => None,
            Self::StoppedConfirmed { .. } => Some(true),
            Self::StoppedUnconfirmed { .. } => Some(false),
        }
    }

    fn state_name(self) -> &'static str {
        match self {
            Self::Open { .. } => "open",
            Self::Stopping { .. } => "stopping",
            Self::StoppedConfirmed { .. } => "stopped_confirmed",
            Self::StoppedUnconfirmed { .. } => "stopped_unconfirmed",
        }
    }
}

const MAX_TRACKED_FINITE_SUBMISSIONS: usize = 64;

#[derive(Clone)]
struct TrackedFiniteSubmission {
    id: onboard_task_api::identity::RequestId,
    task_id: Option<u64>,
}

#[derive(Default)]
struct EmergencyStopState {
    phase: EmergencyStopPhase,
    in_flight: usize,
    tracked_finite_submissions: std::collections::BTreeMap<Vec<u8>, TrackedFiniteSubmission>,
    #[cfg(test)]
    test_hook: Option<Arc<dyn Fn(&'static str) + Send + Sync>>,
}

/// RAII admission guard proving a Control, Motion, Start, Successor, or Simulation Reset
/// submission was admitted under an Open E-Stop epoch and keeping its in-flight lifecycle
/// tracked until the submission finishes (without holding any mutex across blocking I/O).
pub struct AdmissionGuard {
    inner: Arc<(Mutex<EmergencyStopState>, Condvar)>,
    epoch: u64,
}

impl AdmissionGuard {
    pub fn epoch(&self) -> u64 {
        self.epoch
    }

    pub fn verify_still_open(&self) -> Result<(), EmergencyStopLatched> {
        let state = self
            .inner
            .0
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner());
        match state.phase {
            EmergencyStopPhase::Open { epoch } if epoch == self.epoch => Ok(()),
            _ => Err(EmergencyStopLatched),
        }
    }
}

impl Drop for AdmissionGuard {
    fn drop(&mut self) {
        let mut state = self
            .inner
            .0
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner());
        state.in_flight = state.in_flight.saturating_sub(1);
        if state.in_flight == 0 {
            self.inner.1.notify_all();
        }
    }
}

struct StopEventFd(OwnedFd);

impl StopEventFd {
    fn new() -> Option<Self> {
        // SAFETY: eventfd creates a new independent non-blocking descriptor with no borrowed memory.
        let fd = unsafe { libc::eventfd(0, libc::EFD_NONBLOCK | libc::EFD_CLOEXEC) };
        if fd < 0 {
            return None;
        }
        // SAFETY: fd is a newly created, unowned valid file descriptor.
        Some(Self(unsafe { OwnedFd::from_raw_fd(fd) }))
    }

    fn signal(&self) {
        let value = 1_u64.to_ne_bytes();
        // SAFETY: self.0 is an open eventfd and value is a valid 8-byte buffer.
        let _ = unsafe { libc::write(self.0.as_raw_fd(), value.as_ptr().cast(), value.len()) };
    }

    fn clear(&self) {
        let mut value = [0_u8; 8];
        // SAFETY: self.0 is an open non-blocking eventfd and value is a writable 8-byte buffer.
        let _ = unsafe { libc::read(self.0.as_raw_fd(), value.as_mut_ptr().cast(), value.len()) };
    }

    fn as_borrowed(&self) -> BorrowedFd<'_> {
        self.0.as_fd()
    }
}

/// Process-wide atomic epoch-typed emergency-stop state machine shared across
/// Console Control, Motion admission, Start/Successor submission, and Simulation Reset.
///
/// Global lock ordering: `Control::active` -> `motion_session::Owner::state` -> `EmergencyStop::inner`
/// (`EmergencyStop::inner` is always a leaf lock and is NEVER held across blocking I/O).
#[derive(Clone)]
pub struct EmergencyStop {
    inner: Arc<(Mutex<EmergencyStopState>, Condvar)>,
    stop_fd: Option<Arc<StopEventFd>>,
    notifier: Option<crate::observation::Notifier>,
}

impl Default for EmergencyStop {
    fn default() -> Self {
        Self {
            inner: Arc::default(),
            stop_fd: StopEventFd::new().map(Arc::new),
            notifier: None,
        }
    }
}

impl EmergencyStop {
    pub fn with_notifier(notifier: crate::observation::Notifier) -> Self {
        Self {
            inner: Arc::default(),
            stop_fd: StopEventFd::new().map(Arc::new),
            notifier: Some(notifier),
        }
    }

    #[cfg(test)]
    pub fn set_test_hook(&self, hook: Option<Arc<dyn Fn(&'static str) + Send + Sync>>) {
        let mut state = self
            .inner
            .0
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner());
        state.test_hook = hook;
    }

    #[cfg(test)]
    pub(crate) fn fire_test_hook(&self, stage: &'static str) {
        let hook = {
            let state = self
                .inner
                .0
                .lock()
                .unwrap_or_else(|poisoned| poisoned.into_inner());
            state.test_hook.clone()
        };
        if let Some(hook) = hook {
            hook(stage);
        }
    }

    fn wake_streams(&self) {
        if let Some(notifier) = &self.notifier {
            crate::observation::notify_streams(notifier);
        }
    }

    pub fn admit(&self, expected_open_epoch: u64) -> Result<AdmissionGuard, EmergencyStopLatched> {
        let mut state = self
            .inner
            .0
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner());
        match state.phase {
            EmergencyStopPhase::Open { epoch } if epoch == expected_open_epoch => {
                state.in_flight = state.in_flight.saturating_add(1);
                Ok(AdmissionGuard {
                    inner: Arc::clone(&self.inner),
                    epoch,
                })
            }
            _ => Err(EmergencyStopLatched),
        }
    }

    /// Wait until all pre-latch admitted submissions have finished and dropped their
    /// `AdmissionGuard`s, or until `deadline` expires. Must be called without holding
    /// `Control::active` or `motion_session::Owner::state`.
    pub fn wait_in_flight_drained(&self, deadline: Instant) -> bool {
        let mut state = self
            .inner
            .0
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner());
        while state.in_flight > 0 {
            let now = Instant::now();
            if now >= deadline {
                return false;
            }
            let (next, _) = self
                .inner
                .1
                .wait_timeout(state, deadline.saturating_duration_since(now))
                .unwrap_or_else(|poisoned| poisoned.into_inner());
            state = next;
        }
        true
    }

    pub fn latch(&self) -> u64 {
        let epoch = {
            let mut state = self
                .inner
                .0
                .lock()
                .unwrap_or_else(|poisoned| poisoned.into_inner());
            let next = state.phase.epoch().wrapping_add(1);
            state.phase = EmergencyStopPhase::Stopping { epoch: next };
            if let Some(fd) = &self.stop_fd {
                fd.signal();
            }
            next
        };
        self.wake_streams();
        epoch
    }

    pub fn has_in_flight(&self) -> bool {
        self.inner
            .0
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
            .in_flight
            > 0
    }

    pub fn stop_fd(&self) -> Option<BorrowedFd<'_>> {
        self.stop_fd.as_deref().map(StopEventFd::as_borrowed)
    }

    /// Execute one non-blocking write syscall inside the leaf `EmergencyStop` lock while proving
    /// that E-Stop is still `Open` (and at `expected_open_epoch`, when given).
    ///
    /// Because `Session` sockets are always `O_NONBLOCK`, `write_once` never blocks on I/O,
    /// establishing a strict total order between `latch()` and wire submission without holding
    /// the mutex across `poll`.
    pub fn commit_nonblocking_write<T>(
        &self,
        expected_open_epoch: Option<u64>,
        write_once: impl FnOnce() -> T,
    ) -> std::result::Result<T, EmergencyStopLatched> {
        let state = self
            .inner
            .0
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner());
        match state.phase {
            EmergencyStopPhase::Open { epoch }
                if expected_open_epoch.is_none_or(|expected| expected == epoch) =>
            {
                Ok(write_once())
            }
            _ => Err(EmergencyStopLatched),
        }
    }

    pub fn track_finite_submission(
        &self,
        expected_open_epoch: u64,
        id: onboard_task_api::identity::RequestId,
    ) -> Result<bool, EmergencyStopLatched> {
        use prost::Message;
        let key = id.encode_to_vec();
        let mut state = self
            .inner
            .0
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner());
        match state.phase {
            EmergencyStopPhase::Open { epoch } if epoch == expected_open_epoch => {
                if state.tracked_finite_submissions.contains_key(&key) {
                    return Ok(true);
                }
                if state.tracked_finite_submissions.len() >= MAX_TRACKED_FINITE_SUBMISSIONS {
                    return Ok(false);
                }
                state
                    .tracked_finite_submissions
                    .insert(key, TrackedFiniteSubmission { id, task_id: None });
                Ok(true)
            }
            _ => Err(EmergencyStopLatched),
        }
    }

    pub fn bind_finite_task_id(&self, id: &onboard_task_api::identity::RequestId, task_id: u64) {
        use prost::Message;
        let key = id.encode_to_vec();
        let mut state = self
            .inner
            .0
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner());
        if let Some(entry) = state.tracked_finite_submissions.get_mut(&key) {
            entry.task_id = Some(task_id);
        }
    }

    pub fn is_tracking_finite_submission(
        &self,
        id: &onboard_task_api::identity::RequestId,
    ) -> bool {
        use prost::Message;
        let key = id.encode_to_vec();
        self.inner
            .0
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
            .tracked_finite_submissions
            .contains_key(&key)
    }

    pub fn untrack_finite_submission(&self, id: &onboard_task_api::identity::RequestId) {
        use prost::Message;
        let key = id.encode_to_vec();
        let mut state = self
            .inner
            .0
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner());
        state.tracked_finite_submissions.remove(&key);
    }

    pub fn untrack_finite_by_task_id(&self, task_id: u64) -> bool {
        let mut state = self
            .inner
            .0
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner());
        let before = state.tracked_finite_submissions.len();
        state
            .tracked_finite_submissions
            .retain(|_, entry| entry.task_id != Some(task_id));
        state.tracked_finite_submissions.len() < before
    }

    pub fn snapshot_finite_submissions(&self) -> Vec<onboard_task_api::identity::RequestId> {
        self.inner
            .0
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
            .tracked_finite_submissions
            .values()
            .map(|entry| entry.id.clone())
            .collect()
    }

    pub fn record_outcome(&self, epoch: u64, confirmed_released: bool) {
        let changed = {
            let mut state = self
                .inner
                .0
                .lock()
                .unwrap_or_else(|poisoned| poisoned.into_inner());
            match state.phase {
                EmergencyStopPhase::Stopping { epoch: current }
                | EmergencyStopPhase::StoppedUnconfirmed { epoch: current }
                    if current == epoch =>
                {
                    state.phase = if confirmed_released
                        && state.in_flight == 0
                        && state.tracked_finite_submissions.is_empty()
                    {
                        EmergencyStopPhase::StoppedConfirmed { epoch }
                    } else {
                        EmergencyStopPhase::StoppedUnconfirmed { epoch }
                    };
                    true
                }
                _ => false,
            }
        };
        if changed {
            self.wake_streams();
        }
    }

    pub fn is_latched(&self) -> bool {
        self.inner
            .0
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
            .phase
            .is_latched()
    }

    pub fn open_epoch(&self) -> Result<u64, EmergencyStopLatched> {
        match self
            .inner
            .0
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
            .phase
        {
            EmergencyStopPhase::Open { epoch } => Ok(epoch),
            _ => Err(EmergencyStopLatched),
        }
    }

    #[cfg(test)]
    pub fn confirmed_released(&self) -> Option<bool> {
        self.inner
            .0
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
            .phase
            .confirmed_released()
    }

    /// Atomically clear a confirmed emergency stop iff the current state is
    /// `StoppedConfirmed { epoch }` matching `expected_epoch` and no admitted submission is in flight.
    pub fn try_clear(&self, expected_epoch: u64) -> Result<Value, &'static str> {
        let status = {
            let mut state = self
                .inner
                .0
                .lock()
                .unwrap_or_else(|poisoned| poisoned.into_inner());
            if state.in_flight > 0 {
                return Err(
                    "Cannot clear E-Stop while an admitted command submission is still in flight.",
                );
            }
            if !state.tracked_finite_submissions.is_empty() {
                return Err(
                    "Cannot clear E-Stop while a finite task release is still unconfirmed.",
                );
            }
            match state.phase {
                EmergencyStopPhase::StoppedConfirmed { epoch } if epoch == expected_epoch => {
                    state.phase = EmergencyStopPhase::Open { epoch };
                    if let Some(fd) = &self.stop_fd {
                        fd.clear();
                    }
                    Self::phase_json(state.phase)
                }
                EmergencyStopPhase::Open { .. } => {
                    return Err("Emergency stop is not latched.");
                }
                EmergencyStopPhase::Stopping { epoch }
                | EmergencyStopPhase::StoppedUnconfirmed { epoch }
                    if epoch == expected_epoch =>
                {
                    return Err(
                        "Emergency stop release has not been confirmed. Retry E-Stop before clearing.",
                    );
                }
                _ => {
                    return Err("Emergency stop epoch mismatch; refresh status before clearing.");
                }
            }
        };
        self.wake_streams();
        Ok(status)
    }

    fn phase_json(phase: EmergencyStopPhase) -> Value {
        json!({
            "scope": "console_control_and_motion",
            "state": phase.state_name(),
            "latched": phase.is_latched(),
            "epoch": phase.epoch(),
            "confirmed_released": phase.confirmed_released(),
        })
    }

    pub fn status_json(&self) -> Value {
        let phase = self
            .inner
            .0
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
            .phase;
        Self::phase_json(phase)
    }
}

pub struct Control {
    operator: ControlClient,
    scopes: BTreeMap<String, Scope>,
    idle_timeout: Duration,
    active: Arc<Mutex<Option<Active>>>,
    emergency_stop: EmergencyStop,
}

pub struct PlaybackDispatch {
    active: Arc<Mutex<Option<Active>>>,
}

#[derive(Debug)]
struct ClosedBeforeSend;

impl std::fmt::Display for ClosedBeforeSend {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        formatter.write_str("Robot Control session closed before the request was sent")
    }
}

impl std::error::Error for ClosedBeforeSend {}

pub(crate) struct Active {
    scope: String,
    token: String,
    sender: Option<SyncSender<TimedCall>>,
    worker: JoinHandle<()>,
    original: Arc<Mutex<Option<OriginalAcquire>>>,
}

impl Active {
    fn occupied(&self) -> bool {
        !self.worker.is_finished()
    }

    fn owns(&self, token: Option<&str>, scope: &str) -> bool {
        self.sender.is_some()
            && self.occupied()
            && self.scope == scope
            && bool::from(
                token
                    .unwrap_or_default()
                    .as_bytes()
                    .ct_eq(self.token.as_bytes()),
            )
    }

    fn accepts(&self, original: &Arc<Mutex<Option<OriginalAcquire>>>) -> bool {
        self.sender.is_some() && Arc::ptr_eq(&self.original, original)
    }

    fn enqueue<T>(
        &self,
        expires: Instant,
        call: impl FnOnce(SyncSender<T>) -> Call,
    ) -> Result<Receiver<T>> {
        ensure!(
            Instant::now() < expires,
            "Robot Control request deadline elapsed"
        );
        let (reply, response) = mpsc::sync_channel(1);
        self.sender
            .as_ref()
            .context("Robot Control session closed")?
            .try_send(TimedCall {
                call: call(reply),
                expires,
            })
            .context("Robot Control session is unavailable")?;
        Ok(response)
    }
}

impl PlaybackDispatch {
    pub fn owns(&self, token: Option<&str>) -> bool {
        self.active
            .lock()
            .expect("Control session")
            .as_ref()
            .is_some_and(|active| active.owns(token, "playback"))
    }

    pub fn submit(
        &self,
        token: Option<&str>,
        number: u64,
        waypoints: Vec<JointWaypoint>,
        deadline: Instant,
    ) -> Result<Option<Outcome>> {
        ensure!(
            Instant::now() < deadline,
            "Playback request deadline elapsed"
        );
        let response = {
            let active = self.active.lock().expect("Control session");
            let Some(active) = active
                .as_ref()
                .filter(|active| active.owns(token, "playback"))
            else {
                return Ok(None);
            };
            active.enqueue(deadline, |reply| Call::Jog {
                number,
                operation: JogOperation::Playback(waypoints),
                reply,
            })?
        };
        let receipt = response
            .recv_timeout(deadline.saturating_duration_since(Instant::now()))
            .context("Robot Control did not confirm Playback")?;
        match receipt {
            Err(error) if error.is::<ClosedBeforeSend>() => Ok(None),
            receipt => receipt.map(Some),
        }
    }
}

#[derive(Clone)]
struct AcquireParams {
    number: u64,
    binding: String,
    mode: String,
    resources: Vec<String>,
    until: BootTime,
}

impl AcquireParams {
    fn from_request(request: &Request) -> Option<Self> {
        let Request::Acquire {
            number,
            binding,
            mode,
            resources,
            until,
        } = request
        else {
            return None;
        };
        Some(Self {
            number: *number,
            binding: binding.clone(),
            mode: mode.clone(),
            resources: resources.clone(),
            until: until.clone(),
        })
    }

    fn to_request(&self) -> Request {
        Request::Acquire {
            number: self.number,
            binding: self.binding.clone(),
            mode: self.mode.clone(),
            resources: self.resources.clone(),
            until: self.until.clone(),
        }
    }
}

#[derive(Clone)]
struct OriginalAcquire {
    params: AcquireParams,
    grant: Option<u64>,
    device_generation: Option<u64>,
}

impl OriginalAcquire {
    fn number(&self) -> u64 {
        self.params.number
    }

    /// Settle using an outcome returned specifically by `Request::Acquire` or
    /// `Request::QueryAcquire { number: self.number() }`.
    fn settle_from_acquire(&self, outcome: &Outcome) -> bool {
        match outcome {
            Outcome::Closed {
                grant,
                device_generation: Some(generation),
                handed_back: true,
                ..
            } => match (self.grant, self.device_generation) {
                (None, None) => true,
                (Some(expected_grant), Some(expected_generation)) => {
                    expected_grant == *grant && expected_generation == *generation
                }
                _ => false,
            },
            Outcome::Denied(_) => self.grant.is_none(),
            _ => false,
        }
    }

    /// Settle using an outcome returned by `Request::Release` or `Query(Release)`.
    /// Requires the pending acquire's grant and device_generation to already be pinned
    /// and strictly equal, so a historical release for a different grant can NEVER settle
    /// an unconfirmed acquire whose grant/generation is not yet known.
    fn settle_from_release(&self, outcome: &Outcome) -> bool {
        matches!(
            outcome,
            Outcome::Closed {
                grant,
                device_generation: Some(generation),
                handed_back: true,
                ..
            } if self.grant == Some(*grant) && self.device_generation == Some(*generation)
        )
    }

    fn observe(reference: &mut Option<Self>, number: u64, outcome: &Outcome) {
        if let Some(original) = reference
            .as_mut()
            .filter(|original| original.number() == number)
        {
            if original.settle_from_acquire(outcome) {
                *reference = None;
            } else if original.grant.is_none() {
                match outcome {
                    Outcome::Granted {
                        grant,
                        device_generation,
                        ..
                    } => {
                        original.grant = Some(*grant);
                        original.device_generation = Some(*device_generation);
                    }
                    Outcome::Closed {
                        grant,
                        device_generation: Some(device_generation),
                        handed_back: false,
                        ..
                    } => {
                        original.grant = Some(*grant);
                        original.device_generation = Some(*device_generation);
                    }
                    _ => {}
                }
            }
        }
    }

    fn observe_release(reference: &mut Option<Self>, outcome: &Outcome) {
        if reference
            .as_ref()
            .is_some_and(|orig| orig.settle_from_release(outcome))
        {
            *reference = None;
        }
    }

    fn expired_at(&self, outcome: &Outcome) -> bool {
        let until = &self.params.until;
        let Outcome::AcquireAbsent { observed_at } = outcome else {
            return false;
        };
        self.grant.is_none()
            && !observed_at.boot.is_empty()
            && (observed_at.boot != until.boot || observed_at.ns >= until.ns)
    }

    fn reconcile(&self, session: Session, deadline: Instant) -> Result<Outcome> {
        self.reconcile_on(session, deadline)
            .map(|(_, outcome)| outcome)
    }

    fn reconcile_on(&self, session: Session, deadline: Instant) -> Result<(Session, Outcome)> {
        let query = Request::QueryAcquire {
            number: self.number(),
        };
        let (session, outcome) = session.exchange(&query, deadline)?;
        if !self.expired_at(&outcome) {
            return Ok((session, outcome));
        }
        // A pre-registration absence can race another connection. Reuse the exact
        // request only once the provider can no longer admit its original cutoff.
        let (session, _) = session.exchange(&self.params.to_request(), deadline)?;
        session.exchange(&query, deadline)
    }
}

struct TimedCall {
    call: Call,
    expires: Instant,
}

enum Call {
    Pulse(SyncSender<bool>),
    Release {
        number: u64,
        grant: u64,
        reply: SyncSender<Result<Outcome>>,
    },
    Query {
        kind: OperationKind,
        number: u64,
        reply: SyncSender<Result<(Outcome, bool)>>,
    },
    Jog {
        number: u64,
        operation: JogOperation,
        reply: SyncSender<Result<Outcome>>,
    },
}

impl Control {
    pub fn new(
        operator: ControlClient,
        entries: Vec<Scope>,
        idle_timeout: Duration,
    ) -> Result<Self> {
        let mut scopes = BTreeMap::new();
        for entry in entries {
            ensure!(
                entry.socket.is_absolute(),
                "Robot Control socket path must be absolute"
            );
            ensure!(
                !entry.binding.is_empty() && !entry.mode.is_empty(),
                "Robot Control binding and mode are required"
            );
            ensure!(
                matches!(
                    entry.name.as_str(),
                    "joint" | "gimbal" | "teaching" | "playback"
                ),
                "Unknown control scope"
            );
            ensure!(
                scopes.insert(entry.name.clone(), entry).is_none(),
                "Repeated control scope"
            );
        }
        Ok(Self {
            operator,
            scopes,
            idle_timeout,
            active: Arc::default(),
            emergency_stop: EmergencyStop::default(),
        })
    }

    pub fn with_emergency_stop(mut self, emergency_stop: EmergencyStop) -> Self {
        self.emergency_stop = emergency_stop;
        self
    }

    pub fn occupied(&self) -> bool {
        self.active
            .lock()
            .expect("Control session")
            .as_ref()
            .is_some_and(Active::occupied)
    }

    /// Hold the Control active-session lock while verifying no Control session or device
    /// handback is pending, preserving the global lock order (`Control::active` -> `EmergencyStop`).
    pub fn with_idle_clear_lock<T>(
        &self,
        action: impl FnOnce() -> Result<T, &'static str>,
    ) -> Result<T, &'static str> {
        let active = self.active.lock().expect("Control session");
        if active.as_ref().is_some_and(|entry| {
            entry.occupied()
                || entry
                    .original
                    .lock()
                    .expect("Control acquire reference")
                    .is_some()
        }) {
            return Err(
                "Cannot clear E-Stop while a Control session or device handback is still pending.",
            );
        }
        action()
    }

    pub fn playback_dispatch(&self) -> Option<PlaybackDispatch> {
        self.scopes
            .contains_key("playback")
            .then(|| PlaybackDispatch {
                active: Arc::clone(&self.active),
            })
    }

    pub fn scope(&self, name: Option<&str>) -> Option<&Scope> {
        match name {
            Some(name) => self.scopes.get(name),
            None if self.scopes.len() == 1 => self.scopes.values().next(),
            None => None,
        }
    }

    pub fn scope_names(&self) -> impl Iterator<Item = &str> {
        self.scopes.keys().map(String::as_str)
    }

    pub fn simulation_reset(
        &self,
        binding: &str,
        number: u64,
        until: Option<BootTime>,
        target: Option<onboard_robot_control_sdk::SimulationResetTarget>,
        expected_open_epoch: Option<u64>,
        deadline: Instant,
    ) -> Result<Value> {
        use onboard_robot_control_sdk::SimulationReset;
        let admit = match (until.is_some(), expected_open_epoch) {
            (_, Some(epoch)) => Some(self.emergency_stop.admit(epoch)?),
            (true, None) => return Err(EmergencyStopLatched.into()),
            (false, None) => None,
        };
        let scope = self
            .scope(Some("joint"))
            .context("Single motor control is unavailable")?;
        #[cfg(test)]
        if admit.is_some() {
            self.emergency_stop.fire_test_hook("reset_before_encode");
        }
        if let Some(guard) = admit.as_ref() {
            guard.verify_still_open()?;
        }
        let request = match until {
            Some(until) => {
                ensure!(scope.binding == binding, "The simulation has changed");
                Request::ResetSimulation(SimulationReset {
                    binding: binding.into(),
                    number,
                    until,
                    target,
                })
            }
            None => Request::QuerySimulationReset {
                binding: binding.into(),
                number,
            },
        };
        let mut session = self.operator.session(&scope.socket)?;
        #[cfg(test)]
        if admit.is_some() {
            self.emergency_stop.fire_test_hook("reset_before_write");
        }
        if let Some(guard) = admit.as_ref() {
            guard.verify_still_open()?;
        }
        #[cfg(test)]
        if admit.is_some() {
            self.emergency_stop
                .fire_test_hook("reset_after_check_before_write");
        }
        let result = if let Some(guard) = admit.as_ref() {
            let line = PreparedRequest::encode(&request)?;
            let expected = Some(guard.epoch());
            session.send_request_gated(
                line,
                deadline,
                self.emergency_stop.stop_fd(),
                |socket, buf| {
                    self.emergency_stop.commit_nonblocking_write(expected, || {
                        if buf.is_empty() {
                            Ok(0)
                        } else {
                            socket.write(buf)
                        }
                    })
                },
            )?;
            session.receive(deadline)?.1
        } else {
            session.exchange(&request, deadline)?.1
        };
        let Outcome::SimulationReset(report) = result else {
            anyhow::bail!("This target does not support simulation reset");
        };
        ensure!(
            report.binding == binding && report.number == number,
            "Reset receipt identity differs"
        );
        Ok(
            json!({ "binding": binding, "number": number.to_string(), "outcome": report.outcome, "target": report.target }),
        )
    }

    pub fn joint_mode(&self, deadline: Instant) -> Result<Option<JointModeInfo>> {
        let Some(scope) = self.scope(Some("joint")) else {
            return Ok(None);
        };
        let Some((_, _, confirmed)) = self.query_mode(scope, deadline)? else {
            return Ok(None);
        };
        let Outcome::Mode {
            binding,
            mode,
            model_sha256,
            joint_control,
            ..
        } = confirmed
        else {
            unreachable!("Confirmed control mode");
        };
        Ok(Some(JointModeInfo {
            binding,
            mode,
            model_sha256,
            joint_limits: joint_control
                .map(|control| control.limits)
                .unwrap_or_default(),
        }))
    }

    pub fn gimbal_mode(&self, deadline: Instant) -> Result<Option<GimbalModeInfo>> {
        let Some(scope) = self.scope(Some("gimbal")) else {
            return Ok(None);
        };
        let Some((_, _, confirmed)) = self.query_mode(scope, deadline)? else {
            return Ok(None);
        };
        let Outcome::Mode {
            binding,
            mode,
            gimbal_control,
            ..
        } = confirmed
        else {
            unreachable!("Confirmed control mode");
        };
        let Some(control) = gimbal_control else {
            return Ok(None);
        };
        Ok(Some(GimbalModeInfo {
            binding,
            mode,
            gimbal_control: GimbalControlSummary::from(&control),
        }))
    }

    pub fn motor_catalog(&self, deadline: Instant) -> Result<Value> {
        let scopes: Vec<&str> = self.scope_names().collect();
        let has_joint = self.scope(Some("joint")).is_some();
        let has_gimbal = self.scope(Some("gimbal")).is_some();
        let mut scope_states = serde_json::Map::new();
        let joint_deadline = split_deadline(
            deadline,
            has_joint && has_gimbal,
            Duration::from_millis(200),
        );
        let mut record_scope = |name: &str, result: Result<Option<Value>>| -> Option<Value> {
            match result {
                Ok(Some(mode)) => {
                    scope_states.insert(name.into(), json!("ready"));
                    Some(mode)
                }
                Ok(None) => {
                    scope_states.insert(name.into(), json!("unsupported"));
                    None
                }
                Err(error) => {
                    eprintln!("Read Robot Control {name} mode for catalog: {error:#}");
                    scope_states.insert(name.into(), json!("unavailable"));
                    None
                }
            }
        };
        let joint_mode = has_joint
            .then(|| {
                let res = self.joint_mode(joint_deadline).map(|opt| {
                    opt.map(|info| serde_json::to_value(info).expect("joint mode json"))
                });
                record_scope("joint", res)
            })
            .flatten();
        let gimbal_mode = has_gimbal
            .then(|| {
                (Instant::now() < deadline)
                    .then(|| {
                        let res = self.gimbal_mode(deadline).map(|opt| {
                            opt.map(|info| serde_json::to_value(info).expect("gimbal mode json"))
                        });
                        record_scope("gimbal", res)
                    })
                    .flatten()
            })
            .flatten();
        if has_gimbal && !scope_states.contains_key("gimbal") {
            scope_states.insert("gimbal".into(), json!("unavailable"));
        }
        Ok(json!({
            "scopes": scopes,
            "joint_mode": joint_mode,
            "gimbal_mode": gimbal_mode,
            "scope_states": scope_states,
        }))
    }

    pub fn session_scope(&self, name: Option<&str>) -> Option<&str> {
        let mut names = self.scope_names();
        match name {
            Some(name) => names.find(|entry| *entry == name),
            None => names.next().filter(|_| names.next().is_none()),
        }
    }

    pub fn settle_previous(&self, deadline: Instant) -> Result<()> {
        let previous = {
            let active = self.active.lock().expect("Control session");
            ensure!(
                !active.as_ref().is_some_and(Active::occupied),
                "Robot Control session is occupied"
            );
            active
                .as_ref()
                .map(|active| (active.scope.clone(), active.original.clone()))
        };
        if let Some((scope, original)) = previous {
            let pending = original.lock().expect("Control acquire reference").clone();
            if let Some(pending) = pending {
                ensure!(
                    Instant::now() < deadline,
                    "Robot Control request deadline elapsed"
                );
                let outcome = pending.reconcile(
                    self.operator.session(&self.scopes[scope.as_str()].socket)?,
                    deadline,
                )?;
                let mut reference = original.lock().expect("Control acquire reference");
                let number = pending.number();
                OriginalAcquire::observe(&mut reference, number, &outcome);
                ensure!(
                    reference.is_none(),
                    "The previous control scope has not confirmed handback"
                );
            }
        }
        Ok(())
    }

    fn query_mode(
        &self,
        scope: &Scope,
        deadline: Instant,
    ) -> Result<Option<(Session, Request, Outcome)>> {
        query_mode_for_scope(&self.operator, scope, deadline)
    }

    #[cfg(test)]
    pub fn open(&self, name: &str, deadline: Instant) -> Result<Option<OpenedSession>> {
        let epoch = self.emergency_stop.open_epoch()?;
        self.open_in_epoch(name, epoch, deadline)
    }

    pub fn open_in_epoch(
        &self,
        name: &str,
        expected_open_epoch: u64,
        deadline: Instant,
    ) -> Result<Option<OpenedSession>> {
        let initial_epoch = self.emergency_stop.open_epoch()?;
        if expected_open_epoch != initial_epoch {
            return Err(EmergencyStopLatched.into());
        }
        let scope = self
            .scope(Some(name))
            .context("Choose a configured control scope")?;
        let Some((session, mode, confirmed)) = self.query_mode(scope, deadline)? else {
            return Ok(None);
        };
        let mut entropy = [0_u8; 32];
        getrandom::fill(&mut entropy)
            .map_err(|error| anyhow!("Create control session: {error}"))?;
        let token = onboard_operator_client::hex_lower(&entropy);
        let original = Arc::default();
        let idle_timeout = self.idle_timeout;
        let Outcome::Mode {
            binding: confirmed_binding,
            mode: confirmed_mode,
            model_sha256,
            joint_control,
            gimbal_control,
            teaching_control,
            ..
        } = &confirmed
        else {
            unreachable!("Confirmed control mode");
        };
        let limits = joint_control.as_ref().map(|control| control.limits.clone());
        let gimbal = gimbal_control.as_ref().map(GimbalControlSummary::from);
        let teaching = match name {
            "teaching" => Some(TeachingMode::Capture),
            "playback" => Some(TeachingMode::Playback),
            _ => None,
        };
        if let Some(kind) = teaching {
            ensure!(
                teaching_control
                    .as_ref()
                    .is_some_and(|control| control.kind == kind),
                "Robot Control did not confirm the configured teaching operation"
            );
        }
        let heartbeat_ms = u64::try_from((idle_timeout.as_millis() / 3).max(1))?;
        let response = OpenedSession {
            session: token.clone(),
            scope: name.to_owned(),
            heartbeat_ms,
            joint_limits: limits,
            gimbal_control: gimbal,
            teaching,
            binding: confirmed_binding.clone(),
            mode: confirmed_mode.clone(),
            model_sha256: model_sha256.clone(),
        };
        let (sender, receiver) = mpsc::sync_channel(1);
        let reference = Arc::clone(&original);
        let lifecycle = Arc::downgrade(&self.active);
        let mut active_slot = self.active.lock().expect("Control session");
        let open_epoch = self.emergency_stop.open_epoch()?;
        if open_epoch != initial_epoch {
            return Err(EmergencyStopLatched.into());
        }
        ensure!(
            !active_slot.as_ref().is_some_and(Active::occupied),
            "Robot Control session is occupied"
        );
        ensure!(
            active_slot.as_ref().is_none_or(|a| a
                .original
                .lock()
                .expect("Control acquire reference")
                .is_none()),
            "The previous control scope has not confirmed handback"
        );
        let worker_config = ServeConfig {
            idle_timeout,
            mode,
            confirmed,
            original: reference,
            lifecycle,
            emergency_stop: self.emergency_stop.clone(),
            open_epoch,
        };
        let worker = thread::Builder::new()
            .name("control-session".into())
            .spawn(move || serve(session, receiver, worker_config))
            .context("Start Robot Control session")?;
        *active_slot = Some(Active {
            scope: name.into(),
            token,
            sender: Some(sender),
            worker,
            original,
        });
        Ok(Some(response))
    }

    pub fn owns(&self, token: Option<&str>, scope: &str) -> bool {
        self.active
            .lock()
            .expect("Control session")
            .as_ref()
            .is_some_and(|active| active.owns(token, scope))
    }

    pub fn pulse(&self, deadline: Instant) -> Result<bool> {
        if self.emergency_stop.is_latched() {
            return Err(EmergencyStopLatched.into());
        }
        self.request(deadline, Call::Pulse)
    }

    pub fn close(&self, token: Option<&str>, scope: &str) -> bool {
        let mut current = self.active.lock().expect("Control session");
        let Some(active) = current.as_mut().filter(|active| active.owns(token, scope)) else {
            return false;
        };
        // Keep the worker's liveness until its provider session has settled.
        drop(active.sender.take());
        true
    }

    /// Return a lightweight Send+Sync probe closure that queries `joint`/`teaching` mode
    /// without borrowing `Control` (used by shared `observation::Sources`).
    pub fn configured_body_probe(&self) -> Option<ConfiguredBodyProbe> {
        let scopes: Vec<Scope> = ["joint", "teaching"]
            .into_iter()
            .filter_map(|name| self.scopes.get(name).cloned())
            .collect();
        if scopes.is_empty() {
            return None;
        }
        let operator = self.operator.clone();
        Some(Arc::new(move |deadline| {
            query_configured_body_with(&operator, &scopes, deadline)
        }))
    }

    /// Query live single-motor joint limits and gimbal range limits for Voice tool schemas.
    pub fn voice_hardware_limits(
        &self,
        deadline: Instant,
    ) -> (
        Option<onboard_realtime_wire::GimbalLimits>,
        Vec<onboard_realtime_wire::MotorJointCapability>,
    ) {
        let joint_deadline = split_deadline(
            deadline,
            self.scopes.contains_key("joint") && self.scopes.contains_key("gimbal"),
            Duration::from_millis(150),
        );
        let motor_joints = self
            .joint_mode(joint_deadline)
            .ok()
            .flatten()
            .map(|info| {
                info.joint_limits
                    .into_iter()
                    .map(|limit| onboard_realtime_wire::MotorJointCapability {
                        joint: limit.joint,
                        min_rad: limit.min_rad,
                        max_rad: limit.max_rad,
                    })
                    .collect()
            })
            .unwrap_or_default();
        let gimbal_limits = (Instant::now() < deadline)
            .then(|| self.gimbal_mode(deadline).ok().flatten())
            .flatten()
            .map(|info| onboard_realtime_wire::GimbalLimits {
                yaw_deg: info.gimbal_control.yaw_deg,
                pitch_deg: info.gimbal_control.pitch_deg,
                roll_deg: info.gimbal_control.roll_deg,
            });
        (gimbal_limits, motor_joints)
    }

    #[cfg(test)]
    pub(crate) fn hold_active_lock_for_test(&self) -> MutexGuard<'_, Option<Active>> {
        self.active.lock().expect("Control session")
    }

    /// Tokenless emergency stop: immediately terminates any active console control session
    /// regardless of scope or caller token, and waits up to `deadline` for same-grant
    /// device handback confirmation (`Outcome::Closed { handed_back: true }` or post-cutoff
    /// non-admission via `QueryAcquire`). Lock acquisition is bounded by `deadline` so
    /// contention from a stalled socket I/O cannot overrun the emergency-stop budget.
    pub fn force_close_all(&self, deadline: Instant) -> ControlStopReport {
        let Some((scope, original)) = (|| {
            let Some(mut current) = lock_until(&self.active, deadline) else {
                return Some((None, None));
            };
            let active = current.as_mut()?;
            let scope = active.scope.clone();
            let original = Arc::clone(&active.original);
            let had_sender = active.sender.take().is_some();
            let still_occupied = active.occupied();
            drop(current);
            let Some(orig_guard) = lock_until(&original, deadline) else {
                return Some((Some(scope), None));
            };
            let has_unsettled = orig_guard.is_some();
            drop(orig_guard);
            if !had_sender && !still_occupied && !has_unsettled {
                return None;
            }
            Some((Some(scope), Some(original)))
        })() else {
            return ControlStopReport {
                scope: None,
                state: "idle",
            };
        };
        match (scope, original) {
            (Some(scope), Some(original)) => self.reconcile_closed(scope, original, deadline),
            (scope, None) => ControlStopReport {
                scope,
                state: "unconfirmed_timeout",
            },
            (None, _) => ControlStopReport {
                scope: None,
                state: "unconfirmed_timeout",
            },
        }
    }

    /// Close a specific owned control session (sending explicit `Release` when still open with
    /// an active grant) and wait up to `deadline` for the worker thread to exit and `OriginalAcquire`
    /// to confirm same-grant, same-generation device handback.
    pub fn close_and_settle(
        &self,
        token: &str,
        scope: &str,
        grant: Option<u64>,
        release_op: u64,
        deadline: Instant,
    ) -> ControlStopReport {
        if let Some(grant_id) = grant
            && self.owns(Some(token), scope)
        {
            let _ = self.release(release_op, grant_id, deadline);
        }
        let original = {
            let Some(mut current) = lock_until(&self.active, deadline) else {
                return ControlStopReport {
                    scope: Some(scope.to_owned()),
                    state: "unconfirmed_timeout",
                };
            };
            let Some(active) = current
                .as_mut()
                .filter(|a| a.token == token && a.scope == scope)
            else {
                // Another session could only replace ours after our OriginalAcquire was settled.
                return ControlStopReport {
                    scope: Some(scope.to_owned()),
                    state: "confirmed_released",
                };
            };
            drop(active.sender.take());
            Arc::clone(&active.original)
        };
        self.reconcile_closed(scope.to_owned(), original, deadline)
    }

    fn reconcile_closed(
        &self,
        scope_name: String,
        original: Arc<Mutex<Option<OriginalAcquire>>>,
        deadline: Instant,
    ) -> ControlStopReport {
        let Some(socket) = self.scopes.get(&scope_name).map(|s| s.socket.clone()) else {
            return ControlStopReport {
                scope: Some(scope_name),
                state: "unconfirmed_timeout",
            };
        };

        let mut saw_provider_reply = false;
        loop {
            let Some(orig_guard) = lock_until(&original, deadline) else {
                return ControlStopReport {
                    scope: Some(scope_name),
                    state: if saw_provider_reply {
                        "requested_pending"
                    } else {
                        "unconfirmed_timeout"
                    },
                };
            };
            let pending = orig_guard.clone();
            drop(orig_guard);

            let Some(orig) = pending else {
                let Some(active_guard) = lock_until(&self.active, deadline) else {
                    return ControlStopReport {
                        scope: Some(scope_name),
                        state: "unconfirmed_timeout",
                    };
                };
                let done = active_guard.as_ref().is_none_or(|a| !a.occupied());
                drop(active_guard);
                if done {
                    return ControlStopReport {
                        scope: Some(scope_name),
                        state: "confirmed_released",
                    };
                }
                let remaining = deadline.saturating_duration_since(Instant::now());
                if remaining.is_zero() {
                    return ControlStopReport {
                        scope: Some(scope_name),
                        state: "requested_pending",
                    };
                }
                thread::sleep(remaining.min(Duration::from_millis(2)));
                continue;
            };

            let now = Instant::now();
            if now >= deadline {
                return ControlStopReport {
                    scope: Some(scope_name),
                    state: if saw_provider_reply {
                        "requested_pending"
                    } else {
                        "unconfirmed_timeout"
                    },
                };
            }
            let probe_end = deadline.min(now + Duration::from_millis(250));
            if let Ok(session) = self.operator.session(&socket)
                && let Ok((session, outcome)) = orig.reconcile_on(session, probe_end)
            {
                saw_provider_reply = true;
                let release_grant = match &outcome {
                    Outcome::Granted { grant, .. } => Some(*grant),
                    Outcome::Closed {
                        grant,
                        handed_back: false,
                        ..
                    } => Some(*grant),
                    _ => None,
                };
                {
                    let Some(mut guard) = lock_until(&original, deadline) else {
                        return ControlStopReport {
                            scope: Some(scope_name),
                            state: "requested_pending",
                        };
                    };
                    OriginalAcquire::observe(&mut guard, orig.number(), &outcome);
                    if guard.is_none() {
                        continue;
                    }
                }
                if let Some(grant) = release_grant
                    && Instant::now() < probe_end
                {
                    let release_request = Request::Release {
                        number: next_recovery_number(),
                        target: ReleaseTarget::Grant(grant),
                    };
                    if let Ok((_, release_outcome)) = session.exchange(&release_request, probe_end)
                        && matches!(
                            release_outcome,
                            Outcome::Closed {
                                handed_back: true,
                                ..
                            }
                        )
                    {
                        let Some(mut guard) = lock_until(&original, deadline) else {
                            return ControlStopReport {
                                scope: Some(scope_name),
                                state: "requested_pending",
                            };
                        };
                        OriginalAcquire::observe_release(&mut guard, &release_outcome);
                        if guard.is_none() {
                            continue;
                        }
                    }
                }
            }
            let sleep_for = deadline
                .saturating_duration_since(Instant::now())
                .min(Duration::from_millis(40));
            if !sleep_for.is_zero() {
                thread::sleep(sleep_for);
            }
        }
    }

    pub fn release(&self, number: u64, grant: u64, deadline: Instant) -> Result<Outcome> {
        self.request(deadline, |reply| Call::Release {
            number,
            grant,
            reply,
        })?
    }

    pub fn jog(&self, number: u64, operation: JogOperation, deadline: Instant) -> Result<Outcome> {
        if self.emergency_stop.is_latched() {
            return Err(EmergencyStopLatched.into());
        }
        self.request(deadline, |reply| Call::Jog {
            number,
            operation,
            reply,
        })?
    }

    pub fn query(
        &self,
        scope: &Scope,
        kind: OperationKind,
        number: u64,
        deadline: Instant,
    ) -> Result<Outcome> {
        query_operation(&self.operator, &scope.socket, kind, number, deadline)
    }

    pub fn query_current(
        &self,
        kind: OperationKind,
        number: u64,
        deadline: Instant,
    ) -> Result<(Outcome, bool)> {
        self.request(deadline, |reply| Call::Query {
            kind,
            number,
            reply,
        })?
    }

    fn request<T>(&self, deadline: Instant, call: impl FnOnce(SyncSender<T>) -> Call) -> Result<T> {
        let response = self
            .active
            .lock()
            .expect("Control session")
            .as_ref()
            .context("Robot Control session closed")?
            .enqueue(deadline, call)?;
        response
            .recv_timeout(deadline.saturating_duration_since(Instant::now()))
            .context("Robot Control session did not respond")
    }
}

pub fn query_operation(
    operator: &ControlClient,
    socket: &Path,
    kind: OperationKind,
    number: u64,
    deadline: Instant,
) -> Result<Outcome> {
    let request = Request::Query(Operation { kind, number });
    let (_, outcome) = operator.session(socket)?.exchange(&request, deadline)?;
    Ok(outcome)
}

struct ServeConfig {
    idle_timeout: Duration,
    mode: Request,
    confirmed: Outcome,
    original: Arc<Mutex<Option<OriginalAcquire>>>,
    lifecycle: Weak<Mutex<Option<Active>>>,
    emergency_stop: EmergencyStop,
    open_epoch: u64,
}

fn serve(mut session: Session, receiver: Receiver<TimedCall>, config: ServeConfig) {
    let ServeConfig {
        idle_timeout,
        mode,
        mut confirmed,
        original,
        lifecycle,
        emergency_stop,
        open_epoch,
    } = config;
    let mut active_until = Instant::now() + idle_timeout;
    let mut jog = jog::Jog::default();
    while let Ok(TimedCall { call, expires }) =
        receiver.recv_timeout(active_until.saturating_duration_since(Instant::now()))
    {
        let now = Instant::now();
        if now >= active_until {
            break;
        }
        if now >= expires {
            continue;
        }
        let deadline = active_until.min(expires);
        match call {
            Call::Pulse(reply) => {
                if emergency_stop.open_epoch() != Ok(open_epoch) {
                    break;
                }
                let Ok(Some((next, outcome))) = confirm(session, &mode, deadline) else {
                    break;
                };
                let Ok((next, active)) = confirm_jog(next, &mut jog, &original, deadline) else {
                    break;
                };
                if emergency_stop.open_epoch() != Ok(open_epoch) {
                    break;
                }
                let Some(current) = lifecycle.upgrade() else {
                    break;
                };
                let current = current.lock().expect("Control session");
                if !current
                    .as_ref()
                    .is_some_and(|current| current.accepts(&original))
                {
                    break;
                }
                let renewed_at = Instant::now();
                if renewed_at >= deadline {
                    break;
                }
                session = next;
                confirmed = outcome;
                active_until = renewed_at + idle_timeout;
                let _ = reply.send(active);
            }
            Call::Release {
                number,
                grant,
                reply,
            } => {
                let request = Request::Release {
                    number,
                    target: ReleaseTarget::Grant(grant),
                };
                let Some(next) = send(session.exchange(&request, deadline), reply, |outcome| {
                    observe_release(&mut jog, &original, &outcome);
                    Ok(outcome)
                }) else {
                    break;
                };
                session = next;
            }
            Call::Query {
                kind,
                number,
                reply,
            } => {
                let request = Request::Query(Operation { kind, number });
                let Some(next) = send(session.exchange(&request, deadline), reply, |outcome| {
                    if kind != OperationKind::Acquire {
                        if kind == OperationKind::Release {
                            observe_release(&mut jog, &original, &outcome);
                        }
                        return Ok((outcome, jog.has_grant()));
                    }
                    let mut reference = original.lock().expect("Control acquire reference");
                    let active = if reference
                        .as_ref()
                        .is_some_and(|original| original.number() == number)
                    {
                        OriginalAcquire::observe(&mut reference, number, &outcome);
                        jog.retain_grant(&outcome)
                    } else {
                        jog.has_grant()
                    };
                    Ok((outcome, active))
                }) else {
                    break;
                };
                session = next;
            }
            Call::Jog {
                number,
                operation,
                reply,
            } => {
                if emergency_stop.open_epoch() != Ok(open_epoch) {
                    let _ = reply.send(Err(EmergencyStopLatched.into()));
                    break;
                }
                let acquires = operation.acquires();
                if acquires {
                    let pending = original
                        .lock()
                        .expect("Control acquire reference")
                        .as_ref()
                        .cloned();
                    if let Some(pending) = pending {
                        if let Ok((next, outcome)) = pending.reconcile_on(session, deadline) {
                            session = next;
                            let mut reference = original.lock().expect("Control acquire reference");
                            OriginalAcquire::observe(&mut reference, pending.number(), &outcome);
                        } else {
                            break;
                        }
                    }
                    if original
                        .lock()
                        .expect("Control acquire reference")
                        .is_some()
                    {
                        let _ = reply.send(Err(anyhow!(
                            "The previous control grant has not confirmed handback"
                        )));
                        continue;
                    }
                }
                if !acquires {
                    let Ok((next, active)) = confirm_jog(session, &mut jog, &original, deadline)
                    else {
                        break;
                    };
                    session = next;
                    if !active {
                        let _ = reply.send(Err(anyhow!("The original control grant has ended")));
                        continue;
                    }
                }
                let (request, kind) = match jog.request(number, operation, &confirmed) {
                    Ok(request) => request,
                    Err(error) => {
                        let _ = reply.send(Err(error));
                        continue;
                    }
                };
                let line = match PreparedRequest::encode(&request) {
                    Ok(line) => line,
                    Err(error) => {
                        let _ = reply.send(Err(error));
                        continue;
                    }
                };
                let sent = (|| {
                    let active = lifecycle.upgrade().context(ClosedBeforeSend)?;
                    {
                        let active = active.lock().expect("Control session");
                        ensure!(
                            emergency_stop.open_epoch() == Ok(open_epoch),
                            EmergencyStopLatched
                        );
                        ensure!(
                            active
                                .as_ref()
                                .is_some_and(|entry| entry.accepts(&original)),
                            ClosedBeforeSend
                        );
                        if acquires && let Some(params) = AcquireParams::from_request(&request) {
                            *original.lock().expect("Control acquire reference") =
                                Some(OriginalAcquire {
                                    params,
                                    grant: None,
                                    device_generation: None,
                                });
                        }
                    }
                    #[cfg(test)]
                    emergency_stop.fire_test_hook("jog_before_write");
                    let mut any_bytes_written = false;
                    let write_res = session.send_request_gated(
                        line,
                        deadline,
                        emergency_stop.stop_fd(),
                        |socket, buf| {
                            emergency_stop.commit_nonblocking_write(Some(open_epoch), || {
                                if buf.is_empty() {
                                    Ok(0)
                                } else {
                                    let res = socket.write(buf);
                                    if let Ok(n) = res
                                        && n > 0
                                    {
                                        any_bytes_written = true;
                                    }
                                    res
                                }
                            })
                        },
                    );
                    if let Err(err) = write_res {
                        if acquires && !any_bytes_written {
                            *original.lock().expect("Control acquire reference") = None;
                        }
                        return Err(err);
                    }
                    jog.sent(number);
                    Ok(())
                })();
                let response = sent.and_then(|()| session.receive(deadline));
                let Some(next) = send(response, reply, |outcome| {
                    if let Some(kind) = kind {
                        OriginalAcquire::observe(
                            &mut original.lock().expect("Control acquire reference"),
                            number,
                            &outcome,
                        );
                        jog.observe(kind, &request, &outcome)?;
                    }
                    Ok(outcome)
                }) else {
                    break;
                };
                session = next;
            }
        }
    }
}

fn confirm_jog(
    session: Session,
    jog: &mut jog::Jog,
    original: &Mutex<Option<OriginalAcquire>>,
    deadline: Instant,
) -> Result<(Session, bool)> {
    let Some(number) = original
        .lock()
        .expect("Control acquire reference")
        .as_ref()
        .map(OriginalAcquire::number)
    else {
        return Ok((session, false));
    };
    let query = Request::Query(Operation {
        kind: OperationKind::Acquire,
        number,
    });
    let (session, outcome) = session.exchange(&query, deadline)?;
    OriginalAcquire::observe(
        &mut original.lock().expect("Control acquire reference"),
        number,
        &outcome,
    );
    let active = jog.retain_grant(&outcome);
    Ok((session, active))
}

fn observe_release(
    jog: &mut jog::Jog,
    original: &Mutex<Option<OriginalAcquire>>,
    outcome: &Outcome,
) {
    if jog.release(outcome) {
        let mut guard = original.lock().expect("Control acquire reference");
        OriginalAcquire::observe_release(&mut guard, outcome);
    }
}

fn send<T>(
    response: Result<(Session, Outcome)>,
    reply: SyncSender<Result<T>>,
    observe: impl FnOnce(Outcome) -> Result<T>,
) -> Option<Session> {
    match response.and_then(|(session, outcome)| Ok((session, observe(outcome)?))) {
        Ok((session, value)) => {
            let _ = reply.send(Ok(value));
            Some(session)
        }
        Err(error) => {
            let _ = reply.send(Err(error));
            None
        }
    }
}

fn split_deadline(deadline: Instant, has_both: bool, min_first: Duration) -> Instant {
    if !has_both {
        return deadline;
    }
    let now = Instant::now();
    let remaining = deadline.saturating_duration_since(now);
    now + (remaining / 2).max(min_first).min(remaining)
}

pub(crate) fn lock_until<T>(mutex: &Mutex<T>, deadline: Instant) -> Option<MutexGuard<'_, T>> {
    loop {
        match mutex.try_lock() {
            Ok(guard) => return Some(guard),
            Err(TryLockError::Poisoned(poisoned)) => return Some(poisoned.into_inner()),
            Err(TryLockError::WouldBlock) => {
                let remaining = deadline.saturating_duration_since(Instant::now());
                if remaining.is_zero() {
                    return None;
                }
                thread::sleep(remaining.min(Duration::from_millis(2)));
            }
        }
    }
}

fn query_mode_for_scope(
    operator: &ControlClient,
    scope: &Scope,
    deadline: Instant,
) -> Result<Option<(Session, Request, Outcome)>> {
    ensure!(
        Instant::now() < deadline,
        "Robot Control request deadline elapsed"
    );
    let mode = Request::QueryMode {
        binding: scope.binding.clone(),
        mode: scope.mode.clone(),
    };
    Ok(confirm(operator.session(&scope.socket)?, &mode, deadline)?
        .map(|(session, confirmed)| (session, mode, confirmed)))
}

fn query_configured_body_with(
    operator: &ControlClient,
    scopes: &[Scope],
    deadline: Instant,
) -> Option<(String, BTreeSet<String>)> {
    for scope in scopes {
        let Ok(Some((
            _,
            _,
            Outcome::Mode {
                binding,
                joint_control,
                teaching_control,
                ..
            },
        ))) = query_mode_for_scope(operator, scope, deadline)
        else {
            continue;
        };
        if binding.is_empty() {
            continue;
        }
        if let Some(jc) = joint_control {
            let joints: BTreeSet<String> = jc.limits.into_iter().map(|l| l.joint).collect();
            if !joints.is_empty() {
                return Some((binding, joints));
            }
        }
        if let Some(tc) = teaching_control {
            let joints: BTreeSet<String> = tc.resources.into_iter().collect();
            if !joints.is_empty() {
                return Some((binding, joints));
            }
        }
    }
    None
}

fn confirm(
    session: Session,
    expected: &Request,
    deadline: Instant,
) -> Result<Option<(Session, Outcome)>> {
    let (session, outcome) = session.exchange(expected, deadline)?;
    if matches!(outcome, Outcome::NotFound) {
        return Ok(None);
    }
    ensure!(
        matches!(
            (expected, &outcome),
            (Request::QueryMode { binding, mode }, Outcome::Mode { binding: actual_binding, mode: actual_mode, .. })
                if binding == actual_binding && mode == actual_mode
        ),
        "Robot Control did not confirm the configured binding and mode"
    );
    Ok(Some((session, outcome)))
}

fn next_recovery_number() -> u64 {
    let mut bytes = [0_u8; 8];
    if getrandom::fill(&mut bytes).is_ok() {
        let candidate = u64::from_ne_bytes(bytes) >> 1;
        if candidate > 0 {
            return candidate;
        }
    }
    static FALLBACK: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(1);
    FALLBACK.fetch_add(1, std::sync::atomic::Ordering::Relaxed)
}

#[cfg(test)]
mod tests {
    use super::*;
    use onboard_robot_control_sdk::BootTime;

    fn stamp(boot: &str, ns: u64) -> BootTime {
        BootTime {
            boot: boot.into(),
            ns,
        }
    }

    fn original() -> OriginalAcquire {
        OriginalAcquire {
            params: AcquireParams {
                number: u64::MAX,
                binding: "board".into(),
                mode: "jog".into(),
                until: stamp("board", u64::MAX),
                resources: vec!["axis".into()],
            },
            grant: None,
            device_generation: None,
        }
    }

    #[test]
    fn only_board_absence_after_the_original_cutoff_can_be_replayed() {
        let mut original = original();
        let absent = |boot: &str, ns| Outcome::AcquireAbsent {
            observed_at: stamp(boot, ns),
        };
        assert!(!original.expired_at(&Outcome::NotFound));
        assert!(!original.expired_at(&absent("", u64::MAX)));
        assert!(!original.expired_at(&absent("board", u64::MAX - 1)));
        assert!(original.expired_at(&absent("board", u64::MAX)));
        assert!(original.expired_at(&absent("new-boot", 0)));
        original.grant = Some(12);
        assert!(!original.expired_at(&absent("board", u64::MAX)));
    }

    #[test]
    fn unresolved_acquire_needs_a_durable_rejection_or_handback() {
        let mut reference = Some(original());
        OriginalAcquire::observe(&mut reference, u64::MAX, &Outcome::NotFound);
        assert!(reference.is_some());
        let denied = Outcome::Denied("deadline expired".into());
        OriginalAcquire::observe(&mut reference, 0, &denied);
        assert!(reference.is_some());
        OriginalAcquire::observe(&mut reference, u64::MAX, &denied);
        assert!(reference.is_none());
    }

    #[test]
    fn confirmed_grant_requires_its_original_confirmed_handback() {
        let mut reference = Some(original());
        let granted = Outcome::Granted {
            grant: 12,
            device_generation: 1,
            binding: "board".into(),
            mode: "jog".into(),
            resources: vec!["axis".into()],
            until: stamp("board", u64::MAX),
        };
        OriginalAcquire::observe(&mut reference, u64::MAX, &granted);
        let closed = |grant, device_generation, handed_back| Outcome::Closed {
            grant,
            device_generation,
            handed_back,
            world_reset_verified: false,
            evidence: "provider receipt".into(),
        };
        for outcome in [
            Outcome::NotFound,
            Outcome::Denied("Original query denied".into()),
            closed(12, Some(1), false),
            closed(13, Some(1), true),
            closed(12, Some(2), true),
            closed(12, None, true),
        ] {
            OriginalAcquire::observe(&mut reference, u64::MAX, &outcome);
            assert!(reference.is_some(), "must not settle on {outcome:?}");
        }
        let handed_back = closed(12, Some(1), true);
        OriginalAcquire::observe(&mut reference, 0, &handed_back);
        assert!(reference.is_some());
        OriginalAcquire::observe(&mut reference, u64::MAX, &handed_back);
        assert!(reference.is_none());
    }

    #[test]
    fn emergency_stop_does_not_confirm_release_before_in_flight_acquire_registers_or_hands_back() {
        // Two-connection regression:
        // Connection A sends Acquire { number: 7, until: boot/10_000 }, not yet registered on
        // the provider. Emergency stop queries on Connection B via QueryAcquire -> provider
        // returns pre-cutoff AcquireAbsent. Stop-all must NOT confirm_released while the
        // original Acquire is still admissible; only after Connection A registers, grants,
        // disconnects, and hands back (Closed { handed_back: true }) may stop-all confirm.
        use onboard_robot_control_sdk::{read_request, write_outcome};
        use std::{
            os::unix::net::UnixListener,
            sync::atomic::{AtomicU8, Ordering},
        };

        let dir = std::env::temp_dir().join(format!("onboard-estop-race-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let sock_path = dir.join("control.sock");
        let listener = UnixListener::bind(&sock_path).unwrap();

        // Provider phases:
        // 0 = Acquire sent on conn A but not yet registered (QueryAcquire -> pre-cutoff AcquireAbsent)
        // 1 = Acquire registered & granted (QueryAcquire -> Granted { grant: 9 })
        // 2 = Conn A dropped & device handed back (QueryAcquire -> Closed { grant: 9, handed_back: true })
        let phase = Arc::new(AtomicU8::new(0));
        let phase_srv = Arc::clone(&phase);
        let server = thread::spawn(move || {
            let mut conn_a_stream = None;
            for stream in listener.incoming() {
                let Ok(mut stream) = stream else { break };
                let Ok(req) = read_request(&mut stream) else {
                    continue;
                };
                match req {
                    Request::QueryMode { binding, mode } => {
                        let resp = Outcome::Mode {
                            binding,
                            mode,
                            model_sha256: None,
                            joint_control: Some(onboard_robot_control_sdk::JointControl {
                                limits: vec![onboard_robot_control_sdk::JointLimit {
                                    joint: "axis".into(),
                                    min_rad: -1.0,
                                    max_rad: 1.0,
                                }],
                                grant_until: Some(stamp("board", 10_000)),
                            }),
                            gimbal_control: None,
                            walk_control: None,
                            teaching_control: None,
                        };
                        write_outcome(&mut stream, &resp).unwrap();
                        // Keep conn A open for the Acquire that follows on this same session.
                        if let Ok(acq) = read_request(&mut stream) {
                            assert!(matches!(acq, Request::Acquire { number: 7, .. }));
                            // Hold conn A without replying yet (pre-registration race).
                            conn_a_stream = Some(stream);
                        }
                    }
                    Request::QueryAcquire { number } => {
                        assert_eq!(number, 7);
                        let cur = phase_srv.load(Ordering::SeqCst);
                        let resp = match cur {
                            0 => Outcome::AcquireAbsent {
                                observed_at: stamp("board", 5_000), // < until (10_000)
                            },
                            1 => {
                                // Admit conn A now, then drop conn A to transition to handback.
                                if let Some(mut a) = conn_a_stream.take() {
                                    let granted = Outcome::Granted {
                                        grant: 9,
                                        device_generation: 1,
                                        binding: "board".into(),
                                        mode: "jog".into(),
                                        resources: vec!["axis".into()],
                                        until: stamp("board", 10_000),
                                    };
                                    let _ = write_outcome(&mut a, &granted);
                                }
                                phase_srv.store(2, Ordering::SeqCst);
                                Outcome::Granted {
                                    grant: 9,
                                    device_generation: 1,
                                    binding: "board".into(),
                                    mode: "jog".into(),
                                    resources: vec!["axis".into()],
                                    until: stamp("board", 10_000),
                                }
                            }
                            _ => Outcome::Closed {
                                grant: 9,
                                device_generation: Some(1),
                                handed_back: true,
                                world_reset_verified: false,
                                evidence: "handed back".into(),
                            },
                        };
                        write_outcome(&mut stream, &resp).unwrap();
                        if cur >= 2 {
                            break;
                        }
                    }
                    other => panic!("unexpected request on control test server: {other:?}"),
                }
            }
        });

        let control = Control::new(
            ControlClient::new(Duration::from_secs(2)).unwrap(),
            vec![Scope {
                name: "joint".into(),
                socket: sock_path.clone(),
                binding: "board".into(),
                mode: "jog".into(),
            }],
            Duration::from_secs(5),
        )
        .unwrap();

        let opened = control
            .open("joint", Instant::now() + Duration::from_secs(2))
            .unwrap()
            .unwrap();
        let token = opened.session;
        assert!(control.owns(Some(&token), "joint"));

        // Send Acquire on Connection A in a background thread (server holds reply in phase 0).
        let acq_done = Arc::new(Mutex::new(false));
        let control_ref = &control;
        let report_after_handback = thread::scope(|s| {
            let acq_done_t = Arc::clone(&acq_done);
            s.spawn(move || {
                let _ = control_ref.jog(
                    7,
                    JogOperation::Acquire("axis".into()),
                    Instant::now() + Duration::from_secs(2),
                );
                *acq_done_t.lock().unwrap() = true;
            });

            // Wait until Connection A has transmitted Acquire and recorded OriginalAcquire.
            let wait_start = Instant::now();
            loop {
                let recorded = control_ref
                    .active
                    .lock()
                    .unwrap()
                    .as_ref()
                    .is_some_and(|a| a.original.lock().unwrap().is_some());
                if recorded {
                    break;
                }
                assert!(wait_start.elapsed() < Duration::from_secs(2));
                thread::sleep(Duration::from_millis(5));
            }

            // Phase 0: Pre-registration AcquireAbsent before cutoff MUST NOT return confirmed_released.
            let r1 = control_ref.force_close_all(Instant::now() + Duration::from_millis(120));
            assert_eq!(
                r1.state, "requested_pending",
                "pre-cutoff AcquireAbsent must never confirm release"
            );

            // Phase 1 -> 2: Original Acquire is admitted on conn A, then handed back -> confirmed_released.
            phase.store(1, Ordering::SeqCst);
            control_ref.force_close_all(Instant::now() + Duration::from_secs(2))
        });

        assert_eq!(report_after_handback.state, "confirmed_released");
        let _ = server.join();
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn force_close_all_bounds_wait_when_active_session_has_no_original_acquire() {
        use onboard_robot_control_sdk::{Outcome, Request, read_request, write_outcome};
        use std::os::unix::net::UnixListener;
        use std::sync::mpsc;

        let dir = std::env::temp_dir().join(format!(
            "console-control-no-orig-deadline-{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let sock_path = dir.join("control.sock");
        let listener = UnixListener::bind(&sock_path).unwrap();

        let (stalled_tx, stalled_rx) = mpsc::channel::<()>();
        let (unblock_tx, unblock_rx) = mpsc::channel::<()>();
        let server = thread::spawn(move || {
            let (mut stream, _) = listener.accept().unwrap();
            let Request::QueryMode { binding, mode } = read_request(&mut stream).unwrap() else {
                panic!("expected QueryMode on open");
            };
            write_outcome(
                &mut stream,
                &Outcome::Mode {
                    binding,
                    mode,
                    model_sha256: None,
                    joint_control: Some(onboard_robot_control_sdk::JointControl {
                        limits: vec![onboard_robot_control_sdk::JointLimit {
                            joint: "axis".into(),
                            min_rad: -1.0,
                            max_rad: 1.0,
                        }],
                        grant_until: Some(stamp("board", 10_000)),
                    }),
                    gimbal_control: None,
                    walk_control: None,
                    teaching_control: None,
                },
            )
            .unwrap();
            let req = read_request(&mut stream).unwrap();
            assert!(
                matches!(req, Request::Release { number: 1, .. }),
                "expected stalled Release without OriginalAcquire, got {req:?}"
            );
            let _ = stalled_tx.send(());
            let _ = unblock_rx.recv();
            let _ = write_outcome(&mut stream, &Outcome::Denied("cancelled".into()));
        });

        let control = Control::new(
            ControlClient::new(Duration::from_secs(2)).unwrap(),
            vec![Scope {
                name: "joint".into(),
                socket: sock_path,
                binding: "board".into(),
                mode: "jog".into(),
            }],
            Duration::from_secs(5),
        )
        .unwrap();
        let _ = control
            .open("joint", Instant::now() + Duration::from_secs(2))
            .unwrap()
            .unwrap();

        let control_ref = &control;
        let (report, elapsed, settled) = thread::scope(|s| {
            let inflight = s
                .spawn(move || control_ref.release(1, 99, Instant::now() + Duration::from_secs(2)));
            stalled_rx.recv_timeout(Duration::from_secs(2)).unwrap();
            assert!(
                control_ref
                    .active
                    .lock()
                    .unwrap()
                    .as_ref()
                    .is_some_and(|a| a.occupied() && a.original.lock().unwrap().is_none()),
                "worker must be occupied with original == None"
            );

            let start = Instant::now();
            let report = control_ref.force_close_all(start + Duration::from_millis(5));
            let elapsed = start.elapsed();

            let _ = unblock_tx.send(());
            let _ = inflight.join().unwrap();
            let settle_wait = Instant::now();
            while control_ref.occupied() {
                assert!(
                    settle_wait.elapsed() < Duration::from_secs(2),
                    "worker should exit promptly once reply is unblocked"
                );
                thread::yield_now();
            }
            let settled = control_ref.force_close_all(Instant::now() + Duration::from_secs(2));
            (report, elapsed, settled)
        });

        assert_eq!(report.scope.as_deref(), Some("joint"));
        assert_eq!(report.state, "requested_pending");
        assert!(
            elapsed < Duration::from_millis(25),
            "force_close_all must truncate sleep to remaining 5ms deadline, took {elapsed:?}"
        );
        assert_eq!(settled.state, "idle");
        assert!(!control.occupied());
        server.join().unwrap();
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn latched_emergency_stop_blocks_new_control_sessions_until_cleared() {
        let estop = EmergencyStop::default();
        let control = Control::new(
            ControlClient::new(Duration::from_secs(2)).unwrap(),
            vec![Scope {
                name: "joint".into(),
                socket: std::path::PathBuf::from("/nonexistent-control.sock"),
                binding: "board".into(),
                mode: "jog".into(),
            }],
            Duration::from_secs(5),
        )
        .unwrap()
        .with_emergency_stop(estop.clone());

        let epoch = estop.latch();
        assert!(estop.is_latched());
        let err = control
            .open("joint", Instant::now() + Duration::from_secs(1))
            .unwrap_err();
        assert!(
            err.is::<EmergencyStopLatched>(),
            "open must fail with EmergencyStopLatched while latched, got {err:#}"
        );
        estop.record_outcome(epoch, true);
        assert_eq!(estop.confirmed_released(), Some(true));
        assert!(estop.try_clear(epoch + 1).is_err());
        assert!(estop.is_latched());
        estop.try_clear(epoch).unwrap();
        assert!(!estop.is_latched());
    }

    #[test]
    fn tracked_finite_submission_prevents_confirmed_stop_and_clear_until_settled() {
        use onboard_task_api::identity::{OperationKind, RequestId};
        let estop = EmergencyStop::default();
        let open_epoch = estop.open_epoch().expect("open");
        let id = RequestId {
            operation_id: "finite-1".into(),
            kind: OperationKind::SubmitTask as i32,
            ..Default::default()
        };
        assert!(
            estop
                .track_finite_submission(open_epoch, id.clone())
                .unwrap()
        );
        assert_eq!(estop.snapshot_finite_submissions().len(), 1);

        let stop_epoch = estop.latch();
        assert!(
            estop
                .track_finite_submission(open_epoch, id.clone())
                .is_err()
        );
        // Even if caller passes confirmed_released=true, tracked finite task blocks StoppedConfirmed & Clear.
        estop.record_outcome(stop_epoch, true);
        assert_eq!(estop.confirmed_released(), Some(false));
        assert!(estop.try_clear(stop_epoch).is_err());

        // Once the finite task withdrawal & handback settles and is untracked, stop can confirm and clear.
        estop.untrack_finite_submission(&id);
        estop.record_outcome(stop_epoch, true);
        assert_eq!(estop.confirmed_released(), Some(true));
        estop.try_clear(stop_epoch).unwrap();
        assert!(!estop.is_latched());
    }

    #[test]
    fn finite_task_tracking_enforces_64_active_cap_and_reclaims_settled_by_task_id() {
        use onboard_task_api::identity::{OperationKind, RequestId};
        let estop = EmergencyStop::default();
        let open_epoch = estop.open_epoch().expect("open");
        let make_id = |i: usize| RequestId {
            operation_id: format!("finite-{i}"),
            kind: OperationKind::SubmitTask as i32,
            ..Default::default()
        };

        for i in 0..64 {
            let id = make_id(i);
            assert!(
                estop
                    .track_finite_submission(open_epoch, id.clone())
                    .unwrap()
            );
            estop.bind_finite_task_id(&id, (i + 1) as u64);
        }
        // 65th concurrent active finite task hits cap (returns Ok(false)).
        let id65 = make_id(64);
        assert!(
            !estop
                .track_finite_submission(open_epoch, id65.clone())
                .unwrap()
        );
        // Once a completed finite task settles and is reclaimed via its task_id, new tasks are accepted.
        estop.untrack_finite_by_task_id(1);
        assert!(!estop.is_tracking_finite_submission(&make_id(0)));
        assert!(estop.track_finite_submission(open_epoch, id65).unwrap());
    }

    fn closed_outcome(grant: u64, device_generation: Option<u64>, handed_back: bool) -> Outcome {
        Outcome::Closed {
            grant,
            device_generation,
            handed_back,
            world_reset_verified: false,
            evidence: String::new(),
        }
    }

    #[test]
    fn force_close_all_explicitly_releases_unconfirmed_closed_grant() {
        use onboard_robot_control_sdk::{ReleaseTarget, Request, read_request, write_outcome};
        use std::os::unix::net::UnixListener;
        use std::sync::atomic::{AtomicBool, Ordering};

        let dir = std::env::temp_dir().join(format!(
            "console-control-estop-release-{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let sock_path = dir.join("control.sock");
        let listener = UnixListener::bind(&sock_path).unwrap();

        let saw_explicit_release = Arc::new(AtomicBool::new(false));
        let saw_release_srv = Arc::clone(&saw_explicit_release);
        let server = thread::spawn(move || {
            for incoming in listener.incoming() {
                let Ok(mut stream) = incoming else { break };
                while let Ok(request) = read_request(&mut stream) {
                    match request {
                        Request::QueryMode { binding, mode } => {
                            let resp = Outcome::Mode {
                                binding,
                                mode,
                                model_sha256: None,
                                joint_control: Some(onboard_robot_control_sdk::JointControl {
                                    limits: vec![onboard_robot_control_sdk::JointLimit {
                                        joint: "axis".into(),
                                        min_rad: -1.0,
                                        max_rad: 1.0,
                                    }],
                                    grant_until: Some(stamp("board", 10_000)),
                                }),
                                gimbal_control: None,
                                walk_control: None,
                                teaching_control: None,
                            };
                            write_outcome(&mut stream, &resp).unwrap();
                        }
                        Request::Acquire { number: 7, .. } => {
                            write_outcome(
                                &mut stream,
                                &Outcome::Granted {
                                    grant: 42,
                                    device_generation: 3,
                                    binding: "board".into(),
                                    mode: "jog".into(),
                                    resources: vec!["axis".into()],
                                    until: stamp("board", 10_000),
                                },
                            )
                            .unwrap();
                        }
                        Request::QueryAcquire { number: 7 } => {
                            write_outcome(&mut stream, &closed_outcome(42, Some(3), false))
                                .unwrap();
                        }
                        Request::Release {
                            number,
                            target: ReleaseTarget::Grant(42),
                        } => {
                            assert!(number > 0);
                            saw_release_srv.store(true, Ordering::SeqCst);
                            write_outcome(&mut stream, &closed_outcome(42, Some(3), true)).unwrap();
                            return;
                        }
                        other => panic!("unexpected request: {other:?}"),
                    }
                }
            }
        });

        let control = Control::new(
            ControlClient::new(Duration::from_secs(2)).unwrap(),
            vec![Scope {
                name: "joint".into(),
                socket: sock_path,
                binding: "board".into(),
                mode: "jog".into(),
            }],
            Duration::from_secs(5),
        )
        .unwrap();
        let deadline = Instant::now() + Duration::from_secs(2);
        let _ = control.open("joint", deadline).unwrap().unwrap();
        let _ = control
            .jog(7, JogOperation::Acquire("axis".into()), deadline)
            .unwrap();
        assert_eq!(
            control.force_close_all(deadline).state,
            "confirmed_released"
        );
        assert!(saw_explicit_release.load(Ordering::SeqCst));
        let _ = server.join();
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn gimbal_mode_returns_three_axis_ranges_and_none_when_unconfigured() {
        use onboard_robot_control_sdk::{GimbalControl, Request, read_request, write_outcome};
        use std::os::unix::net::UnixListener;

        let deadline = Instant::now() + Duration::from_secs(2);
        let unconfigured = Control::new(
            ControlClient::new(Duration::from_secs(2)).unwrap(),
            vec![],
            Duration::from_secs(5),
        )
        .unwrap();
        assert!(unconfigured.gimbal_mode(deadline).unwrap().is_none());

        let dir = std::env::temp_dir().join(format!(
            "onboard-console-gimbal-mode-test-{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let sock_path = dir.join("gimbal.sock");
        let listener = UnixListener::bind(&sock_path).unwrap();

        let server = std::thread::spawn(move || {
            let (mut stream, _) = listener.accept().unwrap();
            let Request::QueryMode { binding, mode } = read_request(&mut stream).unwrap() else {
                panic!("expected QueryMode");
            };
            write_outcome(
                &mut stream,
                &Outcome::Mode {
                    binding,
                    mode,
                    model_sha256: None,
                    joint_control: None,
                    gimbal_control: Some(GimbalControl {
                        resource: "head-gimbal".into(),
                        yaw_deg: [-30.0, 30.0],
                        pitch_deg: [-12.0, 12.0],
                        roll_deg: Some([-15.0, 15.0]),
                        grant_until: None,
                    }),
                    walk_control: None,
                    teaching_control: None,
                },
            )
            .unwrap();
        });

        let control = Control::new(
            ControlClient::new(Duration::from_secs(2)).unwrap(),
            vec![Scope {
                name: "gimbal".into(),
                socket: sock_path,
                binding: "robot-gimbal".into(),
                mode: "gimbal".into(),
            }],
            Duration::from_secs(5),
        )
        .unwrap();
        let catalog = control.motor_catalog(deadline).unwrap();
        assert_eq!(catalog["scopes"], json!(["gimbal"]));
        assert!(catalog["joint_mode"].is_null());
        assert_eq!(catalog["gimbal_mode"]["binding"], "robot-gimbal");
        assert_eq!(
            catalog["gimbal_mode"]["gimbal_control"]["roll_deg"],
            json!([-15.0, 15.0])
        );
        server.join().unwrap();
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn historical_release_cannot_settle_unconfirmed_acquire_with_unknown_identity() {
        let mut pending = Some(OriginalAcquire {
            params: AcquireParams {
                number: 99,
                binding: "board".into(),
                mode: "jog".into(),
                resources: vec!["axis".into()],
                until: stamp("board", 50_000),
            },
            grant: None,
            device_generation: None,
        });
        let historical_a = closed_outcome(10, Some(1), true);
        OriginalAcquire::observe_release(&mut pending, &historical_a);
        assert!(pending.is_some());

        OriginalAcquire::observe(&mut pending, 99, &closed_outcome(42, Some(3), false));
        assert_eq!(pending.as_ref().unwrap().grant, Some(42));
        assert_eq!(pending.as_ref().unwrap().device_generation, Some(3));

        OriginalAcquire::observe_release(&mut pending, &historical_a);
        assert!(pending.is_some());
        OriginalAcquire::observe_release(&mut pending, &closed_outcome(42, Some(4), true));
        assert!(pending.is_some());
        OriginalAcquire::observe_release(&mut pending, &closed_outcome(42, Some(3), true));
        assert!(pending.is_none());
    }
}
