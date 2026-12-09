// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use std::{
    env, thread,
    time::{Duration, Instant},
};

use onboard_task_api::{
    client::{Client, ClientError},
    identity::{OperationKind, RequestId},
    task::{
        AmendTask, Amendment, Guarantee, OrchestrationMode, SubmitTask, TaskChange, TaskQuery,
        TaskState,
    },
    value::{Scalar, Value},
    wire::{FailureCode, PROTOCOL_VERSION, QUERY_ENVELOPE_VERSION},
};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let socket = env::args_os().nth(1).ok_or("Missing Runtime socket")?;
    let timeout = Duration::from_secs(3);
    let client = Client::new(&socket, timeout)?;
    let admission = client.preflight(0)?;
    assert_eq!((PROTOCOL_VERSION, QUERY_ENVELOPE_VERSION), (1, 1));
    let original = RequestId {
        principal: admission.principal,
        operation_id: "external-sdk-submit".to_owned(),
        kind: OperationKind::SubmitTask as i32,
        window: admission.window,
    };
    let automatic = SubmitTask {
        request_id: Some(original.clone()),
        release: admission.release,
        goal: "Read two observations from a clean SDK consumer".to_owned(),
        object: "fixture-sensor".to_owned(),
        contract_id: "observe-twice".to_owned(),
        orchestration_mode: OrchestrationMode::ExecutorDriven as i32,
        guarantee: Guarantee::BestEffort as i32,
        method_version: Some("1".to_owned()),
        targets: vec![
            Value {
                scalar: Some(Scalar::Boolean(true))
            };
            2
        ],
    };
    let submitted = client.submit_task(automatic.clone())?;
    let fresh_client = Client::new(&socket, timeout)?;
    let deadline = Instant::now() + Duration::from_secs(5);
    let finished = loop {
        let task = fresh_client.query_task(TaskQuery::Submission(original.clone()))?;
        if task.state() == TaskState::Succeeded {
            break task;
        }
        assert_eq!(task.state(), TaskState::Active);
        assert!(
            Instant::now() < deadline,
            "Executor-driven task did not complete"
        );
        thread::sleep(Duration::from_millis(10));
    };
    assert_eq!(finished.executions.len(), 2);
    assert_ne!(finished.executions[0], finished.executions[1]);
    assert_eq!(
        fresh_client.query_task(TaskQuery::TaskId(submitted.task_id))?,
        finished
    );
    println!(
        "SDK submission recovered task {} with executions {:?}",
        submitted.task_id, finished.executions
    );

    let mut unused = original.clone();
    unused.operation_id = "never-sent".to_owned();
    let rejected = fresh_client.query_task(TaskQuery::Submission(unused));
    assert!(
        matches!(rejected, Err(ClientError::Rejected(error)) if error.code() == FailureCode::PendingReconciliation)
    );

    let editable = fresh_client.submit_task(SubmitTask {
        request_id: Some(RequestId {
            operation_id: "editable-sdk-task".to_owned(),
            ..original.clone()
        }),
        orchestration_mode: OrchestrationMode::ApplicationDriven as i32,
        contract_id: "observe-reading".to_owned(),
        method_version: None,
        targets: Vec::new(),
        ..automatic
    })?;
    let mut window = editable.window.ok_or("Missing task window")?;
    window.task_id = editable.task_id;
    let mutation = |id: &str, expected_revision, amendment| AmendTask {
        request_id: Some(RequestId {
            principal: original.principal.clone(),
            operation_id: id.to_owned(),
            kind: OperationKind::AmendTask as i32,
            window: Some(window.clone()),
        }),
        expected_revision,
        amendment: Some(amendment),
    };
    let amended = mutation(
        "sdk-amend",
        editable.revision,
        Amendment::Change(TaskChange {
            goal: "Updated goal from the SDK consumer".to_owned(),
            targets: Vec::new(),
        }),
    );
    let amended_receipt = fresh_client.amend_task(amended.clone())?;
    assert_eq!(
        fresh_client.query_task_operation(amended.request_id.unwrap())?,
        amended_receipt
    );
    let revision = amended_receipt
        .task
        .ok_or("Missing amended receipt")?
        .revision;
    let withdrawal = mutation("sdk-withdraw", revision, Amendment::Withdraw(true));
    let interrupted = fresh_client.amend_task(withdrawal.clone())?;
    assert_eq!(interrupted.state(), TaskState::Interrupted);
    assert_eq!(
        fresh_client.query_task_operation(withdrawal.request_id.unwrap())?,
        interrupted
    );
    println!(
        "SDK amended and withdrew task {} with original receipts",
        editable.task_id
    );
    Ok(())
}
