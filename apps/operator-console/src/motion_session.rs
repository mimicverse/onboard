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
    task::{TaskQuery, TaskState},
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
    original: RequestId,
    skill: String,
    until: Instant,
    closing: bool,
    withdrawn_task: Option<u64>,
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
        let prior = self
            .state
            .0
            .lock()
            .expect("motion owner")
            .as_ref()
            .map(|lease| lease.original.clone());
        let Some(original) = prior else {
            return Ok(true);
        };
        let record = match client.query_task(TaskQuery::Submission(original.clone())) {
            Ok(record) => record,
            Err(ClientError::Rejected(failure)) if closed_without_admission(failure.code()) => {
                return Ok(self.finish(&original));
            }
            Err(_) => return Ok(false),
        };
        if !matches!(
            TaskState::try_from(record.state),
            Ok(TaskState::Succeeded | TaskState::Interrupted | TaskState::TimedOut)
        ) {
            return Ok(false);
        }
        if matches!(task_device::handbacks_for_record(client, record)?, LookupResult::Returned(result) if result["settled"] == true)
        {
            return Ok(self.finish(&original));
        }
        Ok(false)
    }

    fn finish(&self, original: &RequestId) -> bool {
        let mut held = self.state.0.lock().expect("motion owner");
        if held
            .as_ref()
            .is_some_and(|lease| &lease.original == original)
        {
            *held = None;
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
        let token: String = random.iter().map(|byte| format!("{byte:02x}")).collect();
        let owner = self.clone();
        let request = original.clone();
        thread::Builder::new()
            .name("motion-session".into())
            .spawn(move || owner.watch(&request))?;
        *guard = Some(Lease {
            token: token.clone(),
            original,
            skill: skill.to_owned(),
            until: Instant::now() + self.idle,
            closing: false,
            withdrawn_task: None,
        });
        Ok(Some((token, self.heartbeat_ms())))
    }

    pub fn resume(&self, original: &RequestId) -> Option<(String, u128)> {
        let held = self.state.0.lock().expect("motion owner");
        let lease = held.as_ref().filter(|lease| {
            &lease.original == original && !lease.closing && Instant::now() < lease.until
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
        if lease.closing
            || now >= lease.until
            || !bool::from(lease.token.as_bytes().ct_eq(token.as_bytes()))
        {
            return None;
        }
        if renew {
            lease.until = now + self.idle;
        }
        Some((lease.original.clone(), lease.skill.clone()))
    }

    pub fn begin_withdrawal(&self, original: &RequestId) {
        let mut held = self.state.0.lock().expect("motion owner");
        if let Some(lease) = held.as_mut().filter(|lease| &lease.original == original) {
            lease.closing = true;
        }
    }

    pub fn observe_ended_task(&self, original: &RequestId, task: u64) {
        let mut held = self.state.0.lock().expect("motion owner");
        if let Some(lease) = held.as_mut().filter(|lease| &lease.original == original) {
            lease.withdrawn_task = Some(task);
            self.state.1.notify_all();
        }
    }

    pub fn observe_withdrawal(
        &self,
        original: &RequestId,
        result: &Result<SubmissionWithdrawal, ClientError>,
    ) {
        let mut held = self.state.0.lock().expect("motion owner");
        let Some(lease) = held.as_mut().filter(|lease| &lease.original == original) else {
            return;
        };
        match result {
            Ok(SubmissionWithdrawal::PreventedAdmission) => *held = None,
            Err(ClientError::Rejected(failure)) if closed_without_admission(failure.code()) => {
                *held = None;
            }
            Ok(SubmissionWithdrawal::Task(record)) => {
                if let Some(receipt) = &record.receipt {
                    lease.withdrawn_task = Some(receipt.task_id);
                }
            }
            _ => {}
        }
        self.state.1.notify_all();
    }

    fn watch(&self, original: &RequestId) {
        let (state, wake) = &*self.state;
        let mut held = state.lock().expect("motion owner");
        loop {
            let Some(lease) = held.as_mut().filter(|lease| &lease.original == original) else {
                return;
            };
            let remaining = lease.until.saturating_duration_since(Instant::now());
            if lease.closing || remaining.is_zero() {
                lease.closing = true;
                break;
            }
            held = wake.wait_timeout(held, remaining).expect("motion owner").0;
        }
        loop {
            let Some(lease) = held.as_ref().filter(|lease| &lease.original == original) else {
                return;
            };
            let task = lease.withdrawn_task;
            drop(held);
            if let Some(task) = task {
                if let Ok(client) = Client::new(&self.endpoint, self.timeout)
                    && matches!(task_device::handbacks(&client, task, None),
                        Ok(LookupResult::Returned(result)) if result["settled"] == true)
                {
                    self.finish(original);
                    return;
                }
            } else {
                self.withdraw_if_needed(original);
            }
            held = state.lock().expect("motion owner");
            if held
                .as_ref()
                .is_none_or(|lease| &lease.original != original)
            {
                return;
            }
            // Read handback immediately when the withdrawal just identified its task.
            if task.is_none()
                && held
                    .as_ref()
                    .is_some_and(|lease| lease.withdrawn_task.is_some())
            {
                continue;
            }
            held = wake
                .wait_timeout(held, self.timeout)
                .expect("motion owner")
                .0;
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
            .as_ref()
            .is_some_and(|lease| &lease.original == original && lease.withdrawn_task.is_none());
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
