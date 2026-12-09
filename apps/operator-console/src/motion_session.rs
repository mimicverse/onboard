// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use std::{
    path::{Path, PathBuf},
    sync::{Arc, Condvar, Mutex},
    thread,
    time::{Duration, Instant},
};

use crate::task_device;
use anyhow::{Result, anyhow};
use onboard_task_api::{
    client::{Client, ClientError, SubmissionWithdrawal},
    identity::RequestId,
    task::{TaskQuery, TaskRecord, TaskState},
    wire::FailureCode,
};
use onboard_task_query::LookupResult;
use subtle::ConstantTimeEq;

// The tab can issue commands for one skill. Skill owns the Task and
// Control owns its grant. An absent tab withdraws the same original submission.
#[derive(Clone)]
pub(super) struct Owner {
    endpoint: PathBuf,
    timeout: Duration,
    idle: Duration,
    state: Arc<(Mutex<Option<Lease>>, Condvar)>,
    withdrawal: Arc<Mutex<()>>,
}

struct Lease {
    token: String,
    until: Instant,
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
            && Instant::now() < self.until
            && bool::from(self.token.as_bytes().ct_eq(token.as_bytes()))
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
        }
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
        if !matches!(
            TaskState::try_from(record.state),
            Ok(TaskState::Succeeded | TaskState::Interrupted | TaskState::TimedOut)
        ) {
            return Ok(false);
        }
        Ok(
            matches!(task_device::handbacks_for_record(client, record)?, LookupResult::Returned(result) if result["settled"] == true),
        )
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
            } else if &lease.current.original == original && lease.next.is_none() {
                *held = None;
            }
            self.state.1.notify_all();
        }
        held.is_none()
    }

    pub fn open(&self, original: RequestId, skill: &str) -> Result<Option<(String, u128)>> {
        let mut guard = self.state.0.lock().expect("motion owner");
        if guard.is_some() {
            return Ok(None);
        }
        let mut random = [0u8; 32];
        getrandom::fill(&mut random)
            .map_err(|error| anyhow!("Generate motion session: {error}"))?;
        let token = onboard_operator_client::hex_lower(&random);
        let owner = self.clone();
        let watch_token = token.clone();
        thread::Builder::new()
            .name("motion-session".into())
            .spawn(move || owner.watch(&watch_token))?;
        *guard = Some(Lease {
            token: token.clone(),
            current: Run::new(original, skill),
            next: None,
            adopted_from: None,
            until: Instant::now() + self.idle,
        });
        Ok(Some((token, self.heartbeat_ms())))
    }

    pub fn resume(&self, original: &RequestId) -> Option<(String, u128)> {
        let held = self.state.0.lock().expect("motion owner");
        let lease = held.as_ref().filter(|lease| {
            &lease.current.original == original
                && !lease.current.closing
                && Instant::now() < lease.until
        })?;
        Some((lease.token.clone(), self.heartbeat_ms()))
    }

    fn heartbeat_ms(&self) -> u128 {
        (self.idle.as_millis() / 3).max(1)
    }

    pub fn authorize(&self, token: Option<&str>, renew: bool) -> Option<(RequestId, String)> {
        let token = token?;
        let mut held = self.state.0.lock().expect("motion owner");
        let lease = held.as_mut()?;
        let now = Instant::now();
        if !lease.accepts(token) {
            return None;
        }
        if renew {
            lease.until = now + self.idle;
        }
        Some((lease.current.original.clone(), lease.current.skill.clone()))
    }

    pub fn successor(&self, token: &str, predecessor: u64) -> Option<(RequestId, String)> {
        let held = self.state.0.lock().expect("motion owner");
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
        allow_successor: bool,
    ) -> Option<(RequestId, String)> {
        let token = token?;
        let held = self.state.0.lock().expect("motion owner");
        let lease = held.as_ref().filter(|lease| lease.accepts(token))?;
        match predecessor {
            Some(from) if allow_successor => {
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

    fn watch(&self, token: &str) {
        let (state, wake) = &*self.state;
        let mut held = state.lock().expect("motion owner");
        loop {
            let Some(lease) = held.as_mut().filter(|lease| lease.token == token) else {
                return;
            };
            let remaining = lease.until.saturating_duration_since(Instant::now());
            if remaining.is_zero() {
                lease.current.closing = true;
                if let Some(next) = &mut lease.next {
                    next.run.closing = true;
                }
            }
            let closing: Vec<_> = lease
                .next
                .iter()
                .map(|next| &next.run)
                .chain(std::iter::once(&lease.current))
                .filter(|run| run.closing)
                .map(|run| (run.original.clone(), run.withdrawn_task))
                .collect();
            if closing.is_empty() {
                held = wake.wait_timeout(held, remaining).expect("motion owner").0;
                continue;
            }
            drop(held);
            for (original, task) in &closing {
                if let Some(task) = task {
                    if let Ok(client) = Client::new(&self.endpoint, self.timeout)
                        && matches!(task_device::handbacks(&client, *task, None),
                            Ok(LookupResult::Returned(result)) if result["settled"] == true)
                    {
                        self.finish(original);
                    }
                } else {
                    self.withdraw_if_needed(original);
                }
            }
            held = state.lock().expect("motion owner");
            if held.as_ref().is_none_or(|lease| lease.token != token) {
                return;
            }
            let changed = closing.iter().any(|(id, task)| {
                held.as_mut()
                    .and_then(|lease| lease.run_mut(id))
                    .is_none_or(|run| run.withdrawn_task != *task)
            });
            if !changed {
                held = wake
                    .wait_timeout(held, self.timeout)
                    .expect("motion owner")
                    .0;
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

fn closed_without_admission(code: FailureCode) -> bool {
    matches!(
        code,
        FailureCode::NotAdmitted
            | FailureCode::Expired
            | FailureCode::Cancelled
            | FailureCode::CapacityUnavailable
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use onboard_task_api::identity::OperationKind;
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
}
