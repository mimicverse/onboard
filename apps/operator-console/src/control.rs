// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

mod jog;

use std::{
    collections::BTreeMap,
    path::Path,
    sync::{
        Arc, Mutex, Weak,
        mpsc::{self, Receiver, SyncSender},
    },
    thread::{self, JoinHandle},
    time::{Duration, Instant},
};

use anyhow::{Context, Result, anyhow, ensure};
use onboard_operator_client::{ControlClient, PreparedRequest, Session};
use onboard_robot_control_sdk::{
    BootTime, JointWaypoint, Operation, OperationKind, Outcome, ReleaseTarget, Request,
};
use serde_json::{Value, json};
use subtle::ConstantTimeEq;

pub use jog::Operation as JogOperation;
pub use onboard_robot_control_sdk::{GimbalCommand, GimbalJointTarget, TeachingMode};

#[derive(Clone, Copy)]
pub struct Scope<'a> {
    pub name: &'a str,
    pub socket: &'a Path,
    pub binding: &'a str,
    pub mode: &'a str,
}

pub struct Control<'a> {
    operator: &'a ControlClient,
    scopes: BTreeMap<&'a str, Scope<'a>>,
    idle_timeout: Duration,
    active: Arc<Mutex<Option<Active>>>,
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

struct Active {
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
}

impl OriginalAcquire {
    fn number(&self) -> u64 {
        self.params.number
    }

    fn settle(&self, outcome: &Outcome) -> bool {
        match outcome {
            Outcome::Closed {
                grant,
                handed_back: true,
                ..
            } => self.grant.is_none_or(|id| id == *grant),
            Outcome::Denied(_) => self.grant.is_none(),
            _ => false,
        }
    }

    fn observe(reference: &mut Option<Self>, number: u64, outcome: &Outcome) {
        if let Some(original) = reference
            .as_mut()
            .filter(|original| original.number() == number)
        {
            if original.settle(outcome) {
                *reference = None;
            } else if original.grant.is_none()
                && let Outcome::Granted { grant, .. } = outcome
            {
                original.grant = Some(*grant);
            }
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
        let query = Request::QueryAcquire {
            number: self.number(),
        };
        let (session, outcome) = session.exchange(&query, deadline)?;
        if !self.expired_at(&outcome) {
            return Ok(outcome);
        }
        // A pre-registration absence can race another connection. Reuse the exact
        // request only once the provider can no longer admit its original cutoff.
        let (session, _) = session.exchange(&self.params.to_request(), deadline)?;
        let (_, outcome) = session.exchange(&query, deadline)?;
        Ok(outcome)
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

impl<'a> Control<'a> {
    pub fn new(
        operator: &'a ControlClient,
        entries: Vec<Scope<'a>>,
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
                matches!(entry.name, "joint" | "gimbal" | "teaching" | "playback"),
                "Unknown control scope"
            );
            ensure!(
                scopes.insert(entry.name, entry).is_none(),
                "Repeated control scope"
            );
        }
        Ok(Self {
            operator,
            scopes,
            idle_timeout,
            active: Arc::default(),
        })
    }

    pub fn occupied(&self) -> bool {
        self.active
            .lock()
            .expect("Control session")
            .as_ref()
            .is_some_and(Active::occupied)
    }

    pub fn playback_dispatch(&self) -> Option<PlaybackDispatch> {
        self.scopes
            .contains_key("playback")
            .then(|| PlaybackDispatch {
                active: Arc::clone(&self.active),
            })
    }

    pub fn scope(&self, name: Option<&str>) -> Option<Scope<'a>> {
        match name {
            Some(name) => self.scopes.get(name),
            None if self.scopes.len() == 1 => self.scopes.values().next(),
            None => None,
        }
        .copied()
    }

    pub fn scope_names(&self) -> impl Iterator<Item = &str> {
        self.scopes.keys().copied()
    }

    pub fn simulation_reset(
        &self,
        binding: &str,
        number: u64,
        until: Option<BootTime>,
        target: Option<onboard_robot_control_sdk::SimulationResetTarget>,
        deadline: Instant,
    ) -> Result<Value> {
        use onboard_robot_control_sdk::SimulationReset;
        let scope = self
            .scope(Some("joint"))
            .context("Single motor control is unavailable")?;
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
        let (_, result) = self
            .operator
            .session(scope.socket)?
            .exchange(&request, deadline)?;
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

    pub fn joint_mode(&self, deadline: Instant) -> Result<Option<Value>> {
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
        Ok(Some(json!({
            "binding": binding,
            "mode": mode,
            "model_sha256": model_sha256,
            "joint_limits": joint_control.map(|control| control.limits).unwrap_or_default(),
        })))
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
            let mut reference = original.lock().expect("Control acquire reference");
            if let Some(pending) = reference.as_ref() {
                ensure!(
                    Instant::now() < deadline,
                    "Robot Control request deadline elapsed"
                );
                let outcome = pending.reconcile(
                    self.operator.session(self.scopes[scope.as_str()].socket)?,
                    deadline,
                )?;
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
        scope: Scope<'_>,
        deadline: Instant,
    ) -> Result<Option<(Session, Request, Outcome)>> {
        ensure!(
            Instant::now() < deadline,
            "Robot Control request deadline elapsed"
        );
        let mode = Request::QueryMode {
            binding: scope.binding.into(),
            mode: scope.mode.into(),
        };
        Ok(
            confirm(self.operator.session(scope.socket)?, &mode, deadline)?
                .map(|(session, confirmed)| (session, mode, confirmed)),
        )
    }

    pub fn open(&self, name: &str, deadline: Instant) -> Result<Option<Value>> {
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
        let limits = joint_control.as_ref().map(|control| &control.limits);
        let gimbal = gimbal_control.as_ref().map(|control| {
            json!({
                "resource": control.resource,
                "yaw_deg": control.yaw_deg,
                "pitch_deg": control.pitch_deg,
                "roll_deg": control.roll_deg,
            })
        });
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
        let response = json!({ "session": token, "scope": name, "heartbeat_ms": heartbeat_ms,
            "joint_limits": limits, "gimbal_control": gimbal, "teaching": teaching,
            "binding": confirmed_binding, "mode": confirmed_mode, "model_sha256": model_sha256 });
        let (sender, receiver) = mpsc::sync_channel(1);
        let reference = Arc::clone(&original);
        let lifecycle = Arc::downgrade(&self.active);
        let worker = thread::Builder::new()
            .name("control-session".into())
            .spawn(move || {
                serve(
                    session,
                    receiver,
                    idle_timeout,
                    mode,
                    confirmed,
                    reference,
                    lifecycle,
                )
            })
            .context("Start Robot Control session")?;
        *self.active.lock().expect("Control session") = Some(Active {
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

    pub fn release(&self, number: u64, grant: u64, deadline: Instant) -> Result<Outcome> {
        self.request(deadline, |reply| Call::Release {
            number,
            grant,
            reply,
        })?
    }

    pub fn jog(&self, number: u64, operation: JogOperation, deadline: Instant) -> Result<Outcome> {
        self.request(deadline, |reply| Call::Jog {
            number,
            operation,
            reply,
        })?
    }

    pub fn query(
        &self,
        scope: &Scope<'_>,
        kind: OperationKind,
        number: u64,
        deadline: Instant,
    ) -> Result<Outcome> {
        query_operation(self.operator, scope.socket, kind, number, deadline)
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

fn serve(
    mut session: Session,
    receiver: Receiver<TimedCall>,
    idle_timeout: Duration,
    mode: Request,
    mut confirmed: Outcome,
    original: Arc<Mutex<Option<OriginalAcquire>>>,
    lifecycle: Weak<Mutex<Option<Active>>>,
) {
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
                let Ok(Some((next, outcome))) = confirm(session, &mode, deadline) else {
                    break;
                };
                let Ok((next, active)) = confirm_jog(next, &mut jog, &original, deadline) else {
                    break;
                };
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
                let acquires = operation.acquires();
                if acquires
                    && original
                        .lock()
                        .expect("Control acquire reference")
                        .is_some()
                {
                    let _ = reply.send(Err(anyhow!(
                        "The previous control grant has not confirmed handback"
                    )));
                    continue;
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
                    let active = active.lock().expect("Control session");
                    ensure!(
                        active
                            .as_ref()
                            .is_some_and(|entry| entry.accepts(&original)),
                        ClosedBeforeSend
                    );
                    session.send_request(line, deadline)?;
                    jog.sent(number);
                    if acquires && let Some(params) = AcquireParams::from_request(&request) {
                        *original.lock().expect("Control acquire reference") =
                            Some(OriginalAcquire {
                                params,
                                grant: None,
                            });
                    }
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
    if jog.release(outcome)
        && matches!(
            outcome,
            Outcome::Closed {
                handed_back: true,
                ..
            }
        )
    {
        *original.lock().expect("Control acquire reference") = None;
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
        let closed = |grant, handed_back| Outcome::Closed {
            grant,
            device_generation: Some(1),
            handed_back,
            world_reset_verified: false,
            evidence: "provider receipt".into(),
        };
        for outcome in [
            Outcome::NotFound,
            Outcome::Denied("Original query denied".into()),
            closed(12, false),
            closed(13, true),
        ] {
            OriginalAcquire::observe(&mut reference, u64::MAX, &outcome);
            assert!(reference.is_some());
        }
        let handed_back = closed(12, true);
        OriginalAcquire::observe(&mut reference, 0, &handed_back);
        assert!(reference.is_some());
        OriginalAcquire::observe(&mut reference, u64::MAX, &handed_back);
        assert!(reference.is_none());
    }
}
