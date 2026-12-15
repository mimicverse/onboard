// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use std::{
    env,
    ffi::OsStr,
    fs,
    io::{BufRead, BufReader, ErrorKind, Write},
    os::unix::net::{UnixListener, UnixStream},
    path::{Path, PathBuf},
    process::{Child, Command, Output, Stdio},
    thread,
    time::{Duration, Instant},
};

use anyhow::{Context, Result, bail, ensure};
use onboard_skill_execution_sdk::{
    client::Client,
    execution::{
        Discover, ExecutionQuery, ExecutionRecord, ExecutionState, ExecutionUpdate, Revise, Start,
    },
    identity::{OperationKind, RequestId},
    skill::{Scalar, Value as Target},
    task::{
        AmendTask, Amendment, AnswerTaskChoice, Guarantee, OrchestrationMode, SubmitTask,
        TaskAdmission, TaskChange, TaskQuery, TaskReceipt,
    },
    wire::{self, Operation, Outcome, PROTOCOL_VERSION, QUERY_ENVELOPE_VERSION, Reply, Request},
};
use onboard_task_api::value::WalkTarget;
use prost::Message;
use serde_json::Value;

#[test]
#[ignore = "requires the fixed Skill Execution Runtime and read-only Wasm fixture"]
fn submits_recovers_and_queries_real_tasks() -> Result<()> {
    let runtime = environment_path("ONBOARD_TASK_RUNTIME")?;
    let wasm = environment_path("ONBOARD_TASK_FIXTURE_WASM")?;
    let session = tempfile::Builder::new().prefix("onboard-task-").tempdir()?;
    let directory = session.path();
    let socket = directory.join("runtime.sock");
    let host = Host::start(&runtime, &wasm, directory, &socket, None)?;
    let console = Console::start(&socket)?;
    let cli = |command, argument: &OsStr, exit| invoke(&socket, command, argument, exit);
    let admission = cli("preflight", OsStr::new("0"), 0)?;
    assert_eq!(admission["protocol_version"], PROTOCOL_VERSION);
    assert_eq!(admission["query_envelope_version"], QUERY_ENVELOPE_VERSION);
    println!("Provider preflight: {admission}");
    let browser_preflight = console.query("/api/preflight", 200, &[])?;
    assert_eq!(browser_preflight["generation"], admission["generation"]);
    assert_eq!(browser_preflight["principal"], admission["principal"]);
    console.query("/api/preflight", 403, &["-H", "Host: another.invalid"])?;
    console.query(
        "/api/preflight",
        403,
        &["-H", "Origin: https://another.invalid"],
    )?;
    let provider = Client::new(&socket, Duration::from_secs(3))?;
    let first = provider.preflight(0)?;
    assert_eq!(admission["principal"], first.principal);

    let accepted_path = directory.join("accepted.pb");
    let accepted = save_original(&first, "task-cli-fixture", &accepted_path)?;
    let submission = SubmitTask {
        request_id: Some(accepted),
        release: first.release,
        goal: "Read the fixture observation".to_owned(),
        object: "fixture-sensor".to_owned(),
        contract_id: "observe-reading".to_owned(),
        orchestration_mode: OrchestrationMode::ApplicationDriven as i32,
        guarantee: Guarantee::BestEffort as i32,
        method_version: None,
        targets: Vec::new(),
    };
    let (submitted, retained_submission) =
        send_fixture(&socket, "submit", "initial", &submission, 0)?;
    let submitted_id = submitted["task_id"]
        .as_u64()
        .context("Missing submitted task ID")?;
    let receipt = provider
        .query_task(TaskQuery::TaskId(submitted_id))?
        .receipt
        .context("Missing submitted task receipt")?;
    let task_id = receipt.task_id.to_string();
    let direct = cli("query", OsStr::new(&task_id), 0)?;
    assert_eq!(direct["task_id"], receipt.task_id);
    assert_eq!(direct["revision"], receipt.revision);
    assert_eq!(direct["goal"], receipt.goal);
    assert_eq!(direct["state"], "Active");
    assert_eq!(
        cli("recover-submission", retained_submission.as_os_str(), 0)?,
        direct
    );
    assert_eq!(
        cli("query-submission", accepted_path.as_os_str(), 0)?,
        direct
    );
    let task_route = format!("/api/tasks/{task_id}");
    assert_eq!(console.query(&task_route, 200, &[])?, direct);
    println!("Task ID and original submission agree: {direct}");
    let (amendment_path, retained_amendment, original_amendment) =
        verify_original_amendment(&socket, &first.principal, &receipt)?;

    let unused_path = directory.join("unsubmitted.pb");
    let admission = provider.preflight(provider.preflight(0)?.now_ms + 5_000)?;
    save_original(&admission, "unsubmitted-task-cli-fixture", &unused_path)?;
    let original = fs::read(&unused_path)?;
    let disposition = |expected| -> Result<()> {
        let reply = cli("query-submission", unused_path.as_os_str(), 1)?;
        assert_eq!(reply["disposition"], expected, "{reply}");
        println!("Original submission: {reply}");
        Ok(())
    };
    disposition("PendingReconciliation")?;
    drop(host);
    console.query("/api/preflight", 503, &[])?;
    fs::remove_file(&socket)?;
    let _host = Host::start(&runtime, &wasm, directory, &socket, None)?;
    disposition("NotAdmitted")?;
    let recovered = cli("query-submission", accepted_path.as_os_str(), 0)?;
    assert_eq!(recovered["task_id"], receipt.task_id);
    assert_eq!(recovered["revision"], receipt.revision + 2);
    assert_eq!(recovered["state"], "Interrupted");
    assert_eq!(
        cli("recover-submission", retained_submission.as_os_str(), 0)?,
        recovered
    );
    println!("Admitted original submission after restart: {recovered}");
    assert_eq!(
        cli("query-amendment", amendment_path.as_os_str(), 0)?,
        original_amendment
    );
    assert_eq!(
        cli("recover-amendment", retained_amendment.as_os_str(), 0)?,
        original_amendment
    );
    println!("Historical amendment after restart: {original_amendment}");
    let file = format!("@{}", amendment_path.display());
    let origin = format!("Origin: {}", console.origin);
    let binary_type = "Content-Type: application/octet-stream";
    let lookup = "/api/original/amendment";
    assert_eq!(
        console.query(
            lookup,
            200,
            &["-H", &origin, "-H", binary_type, "--data-binary", &file]
        )?,
        original_amendment
    );
    console.query(lookup, 403, &["-H", binary_type, "--data-binary", &file])?;
    assert_eq!(console.query(&task_route, 200, &[])?, recovered);
    console.probe_browser(&task_id, &amendment_path)?;
    println!("Console and CLI matched through the provider restart.");
    verify_executor_and_withdrawal(&provider, &socket, submission)?;

    let deadline = Instant::now() + Duration::from_secs(45);
    loop {
        let reply = cli("query-submission", unused_path.as_os_str(), 1)?;
        if reply["disposition"] == "Expired" {
            println!("Original submission after retention: {reply}");
            break;
        }
        assert_eq!(reply["disposition"], "NotAdmitted", "{reply}");
        ensure!(
            Instant::now() < deadline,
            "Fixture retention did not expire"
        );
        thread::sleep(Duration::from_millis(200));
    }
    assert_eq!(fs::read(&unused_path)?, original);
    Ok(())
}

#[test]
#[ignore = "requires the fixed Skill Execution Runtime and read-only Wasm fixture"]
fn projects_and_answers_real_pending_choices() -> Result<()> {
    let runtime = environment_path("ONBOARD_TASK_RUNTIME")?;
    let wasm = environment_path("ONBOARD_TASK_FIXTURE_WASM")?;
    let directory = tempfile::Builder::new()
        .prefix("onboard-choice-")
        .tempdir()?;
    let socket = directory.path().join("runtime.sock");
    let _host = Host::start(
        &runtime,
        &wasm,
        directory.path(),
        &socket,
        Some("choice-delegator"),
    )?;
    let provider = Client::new(&socket, Duration::from_secs(3))?;
    let console = Console::start(&socket)?;

    // Open the browser before starting the provider's one-second observation window.
    let mut browser = console.start_browser("choice", &[], Stdio::piped())?;
    let mut browser_output = browser
        .as_mut()
        .and_then(|child| child.0.stdout.take())
        .map(BufReader::new);
    expect_browser(&mut browser_output, "Ready")?;

    let start = prepare_start(&socket, &provider, "choice", true)?;
    let task_id = start.task_id;
    let task_arg = task_id.to_string();
    let route = format!("/api/tasks/{task_id}");
    let (receipt, retained) = send_fixture(&socket, "start", "choice-execution", &start, 0)?;
    assert_eq!(
        invoke(&socket, "recover-start", retained.as_os_str(), 0)?,
        receipt
    );
    let execution_id = receipt["execution_id"]
        .as_u64()
        .context("Missing choice execution ID")?;
    let mut earlier = None;
    for (name, value) in [("first-answer", false), ("final-answer", true)] {
        let stop = Instant::now() + Duration::from_secs(3);
        let (record, event) = loop {
            let record = provider.query(ExecutionQuery::ExecutionId(execution_id))?;
            if let Some(event) = record
                .choice
                .clone()
                .filter(|event| Some(event.id) != earlier)
            {
                assert_eq!(record.state(), ExecutionState::AwaitingChoice);
                break (record, event);
            }
            ensure!(
                Instant::now() < stop,
                "Execution did not disclose its next choice: {record:?}"
            );
            thread::sleep(Duration::from_millis(2));
        };
        let published = provider.query_task(TaskQuery::TaskId(task_id))?;
        assert_eq!(published.choices, std::slice::from_ref(&event));
        let projection = invoke(&socket, "query", OsStr::new(&task_arg), 0)?;
        assert_eq!(console.query(&route, 200, &[])?, projection);
        let choices = projection["choices"]
            .as_array()
            .context("Missing projected choices")?;
        assert_eq!(choices.len(), 1);
        let projected = &choices[0];
        let contract = event.contract.as_ref().context("Missing choice contract")?;
        let observation = event
            .observation
            .as_ref()
            .context("Missing choice observation")?;
        let reference = observation
            .reference
            .as_ref()
            .context("Missing observation reference")?;
        assert_eq!(projected["id"], event.id);
        assert_eq!(projected["execution_id"], event.execution_id);
        assert_eq!(projected["revision"], event.revision);
        assert_eq!(projected["deadline_ms"], event.deadline_ms);
        assert_eq!(projected["responder"], event.responder);
        assert_eq!(projected["contract"]["authority_code"], contract.authority);
        assert_eq!(projected["contract"]["prompt"], contract.prompt);
        assert_eq!(
            projected["contract"]["options"],
            serde_json::json!([true, false])
        );
        assert_eq!(projected["observation"]["value"], 42);
        assert_eq!(projected["observation"]["reference"]["id"], reference.id);
        assert_eq!(
            projected["observation"]["reference"]["sampled_at_ms"],
            reference.sampled_at_ms
        );
        if earlier.is_none() {
            send_to_browser(&mut browser, &projection.to_string())?;
            expect_browser(&mut browser_output, "Visible")?;
        }
        println!("Provider choice through CLI and Console: {projected}");

        let revision = prepare_revision(&start, &record, name, value)?;
        let mut id = revision.request_id.context("Missing revision identity")?;
        id.kind = OperationKind::AnswerTaskChoice as i32;
        let answer = AnswerTaskChoice {
            request_id: Some(id),
            update: revision.update,
        };
        let (answer, retained) = send_fixture(&socket, "answer-choice", name, &answer, 0)?;
        assert_eq!(answer["execution_id"], execution_id);
        assert_eq!(answer["consumed_event_id"], event.id);
        assert_eq!(
            invoke(&socket, "recover-choice", retained.as_os_str(), 0)?,
            answer
        );
        println!("Original choice answer recovered: {answer}");
        earlier = Some(event.id);
    }

    let stop = Instant::now() + Duration::from_secs(3);
    loop {
        let record = invoke(&socket, "query", OsStr::new(&task_arg), 0)?;
        if record["state"] == "Succeeded" {
            assert_eq!(record["choices"], serde_json::json!([]));
            assert_eq!(console.query(&route, 200, &[])?, record);
            println!("Task completed and both choices cleared: {record}");
            break;
        }
        ensure!(
            Instant::now() < stop,
            "Choice task did not complete: {record}"
        );
        thread::sleep(Duration::from_millis(10));
    }
    send_to_browser(&mut browser, "Completed")?;
    expect_browser(&mut browser_output, "Cleared")?;
    if let Some(mut browser) = browser {
        ensure!(browser.0.wait()?.success(), "Browser choice probe failed");
    }
    Ok(())
}

#[test]
#[ignore = "requires the fixed Skill Execution Runtime and read-only Wasm fixture"]
fn recovers_revisions_and_reconciles_child_cancellation() -> Result<()> {
    let runtime = environment_path("ONBOARD_TASK_RUNTIME")?;
    let wasm = environment_path("ONBOARD_TASK_FIXTURE_WASM")?;
    let directory = tempfile::Builder::new()
        .prefix("onboard-revise-")
        .tempdir()?;
    let socket = directory.path().join("runtime.sock");
    let _host = Host::start(
        &runtime,
        &wasm,
        directory.path(),
        &socket,
        Some("choice-hold-after"),
    )?;
    let provider = Client::new(&socket, Duration::from_secs(3))?;

    let early = prepare_start(&socket, &provider, "cancel-before-start", true)?;
    let early_input = directory.path().join("early-start.pb");
    fs::write(&early_input, early.encode_to_vec())?;
    let early_cancel = invoke(&socket, "cancel-start", early_input.as_os_str(), 0)?;
    assert_eq!(early_cancel["disposition"], "RecordedBeforeAdmission");
    assert!(early_cancel["execution_id"].is_null());
    let (denied, early_retained) =
        send_fixture(&socket, "start", "early-start-attempt", &early, 1)?;
    assert_eq!(denied["disposition"], "Cancelled");
    assert_eq!(
        invoke(&socket, "recover-start", early_retained.as_os_str(), 1)?,
        denied
    );
    let early_task = invoke(&socket, "query", OsStr::new(&early.task_id.to_string()), 0)?;
    assert_eq!(early_task["executions"], serde_json::json!([]));
    println!("Original Start cancelled before admission: {early_cancel} {denied}");

    let start = prepare_start(&socket, &provider, "revise-active", true)?;
    let next = prepare_start(&socket, &provider, "waiting-for-capacity", true)?;
    let (started, original_start) = send_fixture(&socket, "start", "revision-start", &start, 0)?;
    let execution_id = started["execution_id"]
        .as_u64()
        .context("Missing execution ID")?;
    let execution_arg = execution_id.to_string();
    let pending = wait_execution(&provider, execution_id, ExecutionState::AwaitingChoice)?;
    let choice = pending.choice.as_ref().context("Missing advancer choice")?;
    let discovered = invoke(&socket, "query-execution", OsStr::new(&execution_arg), 0)?;
    assert_eq!(discovered["choice"]["id"], choice.id);
    assert_eq!(discovered["choice"]["contract"]["authority"], "Advancer");
    assert_eq!(discovered["admission_window"]["task_id"], start.task_id);
    assert_eq!(discovered["binding"], started["binding"]);

    let mut stale = prepare_revision(&start, &pending, "stale-revision", true)?;
    stale
        .update
        .as_mut()
        .context("Missing execution update")?
        .expected_revision = pending.revision + 1;
    let (denied, stale_original) = send_fixture(&socket, "revise", "stale-revision", &stale, 1)?;
    assert_eq!(denied["disposition"], "Conflict");
    assert_eq!(
        invoke(&socket, "recover-revision", stale_original.as_os_str(), 1)?,
        denied
    );

    fs::write(directory.path().join("source.pause"), [])?;
    let accepted = prepare_revision(&start, &pending, "accepted-revision", true)?;
    let incoming = directory.path().join("accepted-revision.pb");
    let retained = directory.path().join("retained-revision.pb");
    fs::write(&incoming, accepted.encode_to_vec())?;
    let Outcome::RevisionReceipt(admitted) = discard_reply(
        &socket,
        "revise",
        &incoming,
        &retained,
        Operation::Revise(accepted),
    )?
    else {
        bail!("Runtime did not admit the execution revision");
    };
    assert_eq!(admitted.execution_id, execution_id);
    assert_eq!(admitted.consumed_event_id, Some(choice.id));
    let entered = directory.path().join("source.entered");
    let wait = Instant::now() + Duration::from_secs(3);
    while !entered.exists() {
        ensure!(
            Instant::now() < wait,
            "Fixture never held the revised observation"
        );
        thread::sleep(Duration::from_millis(2));
    }

    let disposition = invoke(&socket, "cancel-start", original_start.as_os_str(), 0)?;
    assert_eq!(disposition["execution_id"], execution_id);
    assert_eq!(disposition["disposition"], "Requested");
    let cancelling = invoke(&socket, "query-execution", OsStr::new(&execution_arg), 0)?;
    assert_eq!(cancelling["state"], "Cancelling");
    assert_eq!(cancelling["revision"], admitted.revision);
    assert_eq!(
        cancelling["effective_revision"].as_u64(),
        pending.effective_revision
    );
    let (capacity, blocked) = send_fixture(&socket, "start", "while-cancelling", &next, 1)?;
    assert_eq!(capacity["disposition"], "CapacityUnavailable");

    fs::write(directory.path().join("source.release"), [])?;
    let settled = wait_execution(&provider, execution_id, ExecutionState::Cancelled)?;
    let cancelled = invoke(&socket, "query-execution", OsStr::new(&execution_arg), 0)?;
    assert_eq!(cancelled["state"], "Cancelled");
    assert_eq!(
        cancelled["effective_revision"].as_u64(),
        settled.effective_revision
    );
    assert_eq!(
        cancelled["effective_revision"].as_u64(),
        pending.effective_revision
    );
    assert!(cancelled["choice"].is_null());
    let terminal = invoke(&socket, "cancel-execution", OsStr::new(&execution_arg), 0)?;
    assert_eq!(terminal["disposition"], "Settled");
    let recovered = invoke(&socket, "recover-revision", retained.as_os_str(), 0)?;
    assert_eq!(recovered["revision"], admitted.revision);
    assert_eq!(recovered["execution_id"], admitted.execution_id);
    assert_eq!(
        recovered["consumed_event_id"].as_u64(),
        admitted.consumed_event_id
    );
    assert_eq!(
        invoke(&socket, "recover-start", original_start.as_os_str(), 0)?,
        started
    );

    let original_task = invoke(&socket, "query", OsStr::new(&start.task_id.to_string()), 0)?;
    assert_eq!(original_task["state"], "Active");
    assert_eq!(
        original_task["executions"],
        serde_json::json!([execution_id])
    );
    assert_eq!(
        invoke(&socket, "recover-start", blocked.as_os_str(), 1)?,
        capacity
    );
    let mut after_release = next;
    after_release
        .request_id
        .as_mut()
        .context("Missing waiting Start ID")?
        .operation_id = "after-release".to_owned();
    let (returned, _) = send_fixture(&socket, "start", "after-release", &after_release, 0)?;
    assert_ne!(returned["execution_id"], execution_id);
    assert_eq!(returned["task_id"], after_release.task_id);
    println!("Original revision recovered after lost reply: {recovered}");
    println!(
        "Cancellation held capacity until settled: {disposition} {capacity} {terminal} {returned}"
    );
    Ok(())
}

#[test]
#[ignore = "requires the fixed Skill Execution Runtime and read-only Wasm fixture"]
fn reports_original_facts_and_authoritative_verdicts() -> Result<()> {
    let runtime = environment_path("ONBOARD_TASK_RUNTIME")?;
    let wasm = environment_path("ONBOARD_TASK_FIXTURE_WASM")?;
    let directory = tempfile::Builder::new()
        .prefix("onboard-report-")
        .tempdir()?;
    let socket = directory.path().join("runtime.sock");
    let _host = Host::start(&runtime, &wasm, directory.path(), &socket, None)?;
    let provider = Client::new(&socket, Duration::from_secs(3))?;
    let start = prepare_start(&socket, &provider, "refuted", false)?;
    let (started, _) = send_fixture(&socket, "start", "refuted-start", &start, 0)?;
    let execution_id = started["execution_id"]
        .as_u64()
        .context("Missing execution ID")?;
    let receipt = wait_execution(&provider, execution_id, ExecutionState::Finished)?;
    let execution_arg = OsStr::new(&execution_id.to_string()).to_owned();
    let revision_arg = OsStr::new(&receipt.revision.to_string()).to_owned();
    let current = invoke(&socket, "query-execution", &execution_arg, 0)?;
    let report = check_output(
        run_cli(&socket, "query-report", &[&execution_arg, &revision_arg])?,
        "query-report",
        0,
    )?;
    assert_eq!(current["report"], report);
    assert_eq!(report["program"]["facts"][0]["value"], 43);
    assert_eq!(report["observation"]["value"], 42);
    assert_eq!(report["verdicts"][0]["status"], "Refuted");
    assert_eq!(
        report["program"]["facts"][0]["evidence"][0],
        report["observation"]["reference"]
    );
    assert_eq!(
        report["verdicts"][0]["evidence"][0],
        report["observation"]["reference"]
    );
    println!(
        "Public execution report preserved raw and observed values with the provider verdict: {report}"
    );
    Ok(())
}

#[test]
#[ignore = "requires the fixed Skill Execution Runtime and read-only Wasm fixture"]
fn submits_walk_target_and_recovers_its_original_receipt() -> Result<()> {
    let runtime = environment_path("ONBOARD_TASK_RUNTIME")?;
    let wasm = environment_path("ONBOARD_TASK_FIXTURE_WASM")?;
    let directory = tempfile::Builder::new()
        .prefix("onboard-walk-target-")
        .tempdir()?;
    let socket = directory.path().join("runtime.sock");
    let _host = Host::start(
        &runtime,
        &wasm,
        directory.path(),
        &socket,
        Some("walk-target"),
    )?;
    let provider = Client::new(&socket, Duration::from_secs(3))?;
    let mut start = prepare_start(&socket, &provider, "walk-target", true)?;
    start.target = Some(Target {
        scalar: Some(Scalar::WalkTarget(WalkTarget {
            forward_mm_per_s: 42,
            lateral_mm_per_s: -4,
            yaw_mrad_per_s: 2,
        })),
    });
    let (accepted, retained) = send_fixture(&socket, "start", "walk-target-execution", &start, 0)?;
    let execution_id = accepted["execution_id"]
        .as_u64()
        .context("Missing execution ID for Walk Target")?;
    wait_execution(&provider, execution_id, ExecutionState::Finished)?;
    assert_eq!(
        invoke(&socket, "recover-start", retained.as_os_str(), 0)?,
        accepted
    );
    let execution = invoke(
        &socket,
        "query-execution",
        OsStr::new(&execution_id.to_string()),
        0,
    )?;
    assert_eq!(execution["report"]["program"]["facts"][0]["value"], 42);
    let task_id = start.task_id;
    let task = invoke(&socket, "query", OsStr::new(&task_id.to_string()), 0)?;
    assert_eq!(task["executions"], serde_json::json!([execution_id]));
    let console = Console::start(&socket)?;
    assert_eq!(
        console.query(&format!("/api/tasks/{task_id}"), 200, &[])?,
        task
    );
    println!(
        "Walk Target retained the original Start receipt and linked Task {task_id} to execution {execution_id}."
    );
    Ok(())
}

fn prepare_start(socket: &Path, provider: &Client, name: &str, target: bool) -> Result<Start> {
    let admission = provider.preflight(0)?;
    let principal = admission.principal;
    let submission = SubmitTask {
        request_id: Some(RequestId {
            principal: principal.clone(),
            operation_id: format!("{name}-submit"),
            kind: OperationKind::SubmitTask as i32,
            window: admission.window,
        }),
        release: admission.release,
        goal: "Read the fixture observation".to_owned(),
        object: "fixture-sensor".to_owned(),
        contract_id: "observe-reading".to_owned(),
        orchestration_mode: OrchestrationMode::ApplicationDriven as i32,
        guarantee: Guarantee::BestEffort as i32,
        method_version: None,
        targets: Vec::new(),
    };
    let (task, _) = send_fixture(socket, "submit", &format!("{name}-task"), &submission, 0)?;
    let task_id = task["task_id"]
        .as_u64()
        .context("Missing fixture task ID")?;
    let discovery = provider.discover(Discover {
        task_id,
        release: submission.release,
    })?;
    let [candidate] = discovery.entries.as_slice() else {
        bail!("Expected one discoverable skill");
    };
    let entry_id = candidate
        .entry
        .as_ref()
        .and_then(|entry| entry.entry.as_ref())
        .context("Missing skill entry")?
        .id
        .clone();
    let window = discovery
        .window
        .context("Missing execution admission window")?;
    Ok(Start {
        handoff_from_execution_id: None,
        request_id: Some(RequestId {
            principal,
            operation_id: format!("{name}-start"),
            kind: OperationKind::Start as i32,
            window: Some(window.clone()),
        }),
        task_id,
        task_revision: discovery.task_revision,
        entry_id,
        binding: candidate.binding.clone(),
        target: Some(Target {
            scalar: Some(Scalar::Boolean(target)),
        }),
        deadline_ms: window.deadline_ms,
        release: discovery.release,
        step: 0,
    })
}

fn prepare_revision(
    start: &Start,
    current: &ExecutionRecord,
    name: &str,
    target: bool,
) -> Result<Revise> {
    let identity = start
        .request_id
        .as_ref()
        .context("Missing Start identity")?;
    let receipt = current
        .receipt
        .as_ref()
        .context("Missing execution receipt")?;
    Ok(Revise {
        request_id: Some(RequestId {
            principal: identity.principal.clone(),
            operation_id: name.to_owned(),
            kind: OperationKind::Revise as i32,
            window: current.window.clone(),
        }),
        update: Some(ExecutionUpdate {
            execution_id: receipt.execution_id,
            task_revision: receipt.task_revision,
            expected_revision: current.revision,
            binding: receipt.binding.clone(),
            target: Some(Target {
                scalar: Some(Scalar::Boolean(target)),
            }),
            deadline_ms: current.deadline_ms,
            event_id: current.choice.as_ref().map(|event| event.id),
        }),
    })
}

fn wait_execution(provider: &Client, id: u64, state: ExecutionState) -> Result<ExecutionRecord> {
    let stop = Instant::now() + Duration::from_secs(3);
    loop {
        let record = provider.query(ExecutionQuery::ExecutionId(id))?;
        if record.state() == state {
            return Ok(record);
        }
        ensure!(
            Instant::now() < stop,
            "Execution did not reach {state:?}: {record:?}"
        );
        thread::sleep(Duration::from_millis(2));
    }
}

fn send_to_browser(browser: &mut Option<Host>, message: &str) -> Result<()> {
    if let Some(browser) = browser {
        writeln!(
            browser
                .0
                .stdin
                .as_mut()
                .context("Missing browser probe stdin")?,
            "{message}"
        )?;
    }
    Ok(())
}

fn expect_browser(output: &mut Option<impl BufRead>, expected: &str) -> Result<()> {
    if let Some(output) = output {
        let mut line = String::new();
        output.read_line(&mut line)?;
        ensure!(
            line.trim() == expected,
            "Expected browser signal {expected:?}, received {line:?}"
        );
    }
    Ok(())
}

fn verify_original_amendment(
    socket: &Path,
    principal: &str,
    task: &TaskReceipt,
) -> Result<(PathBuf, PathBuf, Value)> {
    let mut window = task.window.clone().context("Fixture task has no window")?;
    window.task_id = task.task_id;
    let amend = |operation_id: &str, expected_revision, goal: &str| AmendTask {
        request_id: Some(RequestId {
            principal: principal.to_owned(),
            operation_id: operation_id.to_owned(),
            kind: OperationKind::AmendTask as i32,
            window: Some(window.clone()),
        }),
        expected_revision,
        amendment: Some(Amendment::Change(TaskChange {
            goal: goal.to_owned(),
            targets: Vec::new(),
        })),
    };

    let first = amend(
        "first-change",
        task.revision,
        "Read the revised observation",
    );
    let first_path = socket.with_file_name("first-amendment.pb");
    let first_original = first
        .request_id
        .as_ref()
        .context("Missing amendment ID")?
        .encode_to_vec();
    fs::write(&first_path, &first_original)?;
    let incoming = socket.with_file_name("original-amendment-input.pb");
    let retained = socket.with_file_name("original-amendment-retained.pb");
    fs::write(&incoming, first.encode_to_vec())?;
    let Outcome::AmendmentReceipt(receipt) = discard_reply(
        socket,
        "amend",
        &incoming,
        &retained,
        Operation::AmendTask(first),
    )?
    else {
        bail!("Runtime did not accept the amendment");
    };
    let committed = receipt
        .task
        .context("Fixture amendment has no task receipt")?;
    assert_eq!(committed.revision, task.revision + 1);

    let recovered = invoke(socket, "recover-amendment", retained.as_os_str(), 0)?;
    assert_eq!(recovered["task_id"], committed.task_id);
    assert_eq!(recovered["revision"], committed.revision);
    assert_eq!(recovered["goal"], committed.goal);
    println!("Original amendment after reply loss: {recovered}");

    send_fixture(
        socket,
        "amend",
        "second-change",
        &amend(
            "second-change",
            committed.revision,
            "Read the latest observation",
        ),
        0,
    )?;
    let task_id = task.task_id.to_string();
    let current = invoke(socket, "query", OsStr::new(&task_id), 0)?;
    assert_eq!(current["revision"], committed.revision + 1);
    assert_ne!(current["goal"], recovered["goal"]);
    assert_eq!(
        invoke(socket, "query-amendment", first_path.as_os_str(), 0)?,
        recovered
    );

    let stale = amend("stale-change", task.revision, "Read with a stale revision");
    let (immediate, rejected_path) = send_fixture(socket, "amend", "stale-change", &stale, 1)?;
    let rejected = invoke(socket, "recover-amendment", rejected_path.as_os_str(), 1)?;
    assert_eq!(immediate, rejected);
    assert_eq!(rejected["disposition"], "Conflict");
    assert_eq!(fs::read(&first_path)?, first_original);
    println!("Current task and stale original: {current} {rejected}");
    Ok((first_path, retained, recovered))
}

fn discard_reply(
    socket: &Path,
    command: &str,
    incoming: &Path,
    retained: &Path,
    operation: Operation,
) -> Result<Outcome> {
    let proxy = socket.with_file_name(format!("{command}-proxy.sock"));
    let listener = UnixListener::bind(&proxy)?;
    listener.set_nonblocking(true)?;
    let timeout = Duration::from_secs(3);
    let receipt = thread::scope(|scope| {
        let forward = scope.spawn(|| -> Result<Reply> {
            let stop = Instant::now() + timeout;
            let caller = loop {
                match listener.accept() {
                    Ok((caller, _)) => break caller,
                    Err(error)
                        if error.kind() == ErrorKind::WouldBlock && Instant::now() < stop =>
                    {
                        thread::sleep(Duration::from_millis(2));
                    }
                    Err(error) => {
                        return Err(error).context("Accept original request at fixture proxy");
                    }
                }
            };
            caller.set_read_timeout(Some(timeout))?;
            let runtime = UnixStream::connect(socket)?;
            runtime.set_read_timeout(Some(timeout))?;
            runtime.set_write_timeout(Some(timeout))?;
            let request = wire::read_frame::<Request>(&caller)?;
            assert_eq!(request.operation, Some(operation));
            assert_eq!(fs::read(retained)?, fs::read(incoming)?);
            wire::write_frame(&runtime, &request)?;
            Ok(wire::read_frame(&runtime)?)
        });

        let result = run_cli(
            &proxy,
            command,
            &[incoming.as_os_str(), retained.as_os_str()],
        )?;
        let reply = forward
            .join()
            .map_err(|_| anyhow::anyhow!("Fixture proxy panicked"))??;
        assert_eq!(result.status.code(), Some(1));
        assert!(result.stdout.is_empty());
        let error = String::from_utf8(result.stderr)?;
        assert!(error.contains("Request retained at"), "{error}");
        assert!(error.contains("transport failed"), "{error}");
        reply
            .outcome
            .context("Missing provider outcome from discarded reply")
    })?;
    let retry = run_cli(
        &proxy,
        command,
        &[incoming.as_os_str(), retained.as_os_str()],
    )?;
    assert_eq!(retry.status.code(), Some(1));
    assert!(String::from_utf8(retry.stderr)?.contains("without replacing"));
    assert_eq!(listener.accept().unwrap_err().kind(), ErrorKind::WouldBlock);
    assert_eq!(fs::read(retained)?, fs::read(incoming)?);
    println!(
        "The original {command} request was retained before send and retry made no connection."
    );
    Ok(receipt)
}

fn verify_executor_and_withdrawal(
    provider: &Client,
    socket: &Path,
    template: SubmitTask,
) -> Result<()> {
    let ready = provider.preflight(0)?;
    let submit_id = |operation: &str| RequestId {
        principal: ready.principal.clone(),
        operation_id: operation.to_owned(),
        kind: OperationKind::SubmitTask as i32,
        window: ready.window.clone(),
    };
    let automatic = SubmitTask {
        request_id: Some(submit_id("executor-fixture")),
        release: ready.release.clone(),
        goal: "Read the fixture twice".to_owned(),
        contract_id: "observe-twice".to_owned(),
        orchestration_mode: OrchestrationMode::ExecutorDriven as i32,
        method_version: Some("1".to_owned()),
        targets: vec![
            Target {
                scalar: Some(Scalar::Boolean(true))
            };
            2
        ],
        ..template.clone()
    };
    let (task, saved) = send_fixture(socket, "submit", "executor-task", &automatic, 0)?;
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        let record = invoke(socket, "recover-submission", saved.as_os_str(), 0)?;
        assert_eq!(record["task_id"], task["task_id"]);
        if record["state"] == "Succeeded" {
            let executions = record["executions"]
                .as_array()
                .context("Missing execution list")?;
            assert_eq!(executions.len(), 2);
            assert_ne!(executions[0], executions[1]);
            println!("Executor-driven submission completed: {record}");
            break;
        }
        assert_eq!(record["state"], "Active", "{record}");
        ensure!(Instant::now() < deadline, "Executor task did not settle");
        thread::sleep(Duration::from_millis(20));
    }

    let planned = SubmitTask {
        request_id: Some(submit_id("application-fixture")),
        orchestration_mode: OrchestrationMode::ApplicationDriven as i32,
        ..automatic
    };
    let (task, _) = send_fixture(socket, "submit", "application-task", &planned, 0)?;
    let task_id = task["task_id"]
        .as_u64()
        .context("Missing application-driven task ID")?;
    let mut executions = Vec::new();
    for (step, operation) in [(0, "first-step"), (1, "second-step")] {
        let stop = Instant::now() + Duration::from_secs(3);
        loop {
            let latest = provider.query_task(TaskQuery::TaskId(task_id))?;
            if latest.next_step == Some(step) {
                break;
            }
            ensure!(
                Instant::now() < stop,
                "Task did not reach step {step}: {latest:?}"
            );
            thread::sleep(Duration::from_millis(10));
        }
        let discovery = provider.discover(Discover {
            task_id,
            release: planned.release.clone(),
        })?;
        assert_eq!(discovery.next_step, Some(step));
        let window = discovery
            .window
            .context("Missing planned execution window")?;
        let [entry] = discovery.entries.as_slice() else {
            bail!("Expected one candidate for the fixture's planned step");
        };
        let entry_id = entry
            .entry
            .as_ref()
            .and_then(|entry| entry.entry.as_ref())
            .context("Missing planned skill entry")?
            .id
            .clone();
        let (receipt, retained) = send_fixture(
            socket,
            "start",
            operation,
            &Start {
                handoff_from_execution_id: None,
                request_id: Some(RequestId {
                    kind: OperationKind::Start as i32,
                    window: Some(window.clone()),
                    ..submit_id(operation)
                }),
                task_id,
                task_revision: discovery.task_revision,
                entry_id,
                binding: entry.binding.clone(),
                target: discovery.planned_target,
                deadline_ms: window.deadline_ms,
                release: discovery.release,
                step,
            },
            0,
        )?;
        assert_eq!(receipt["task_id"], task_id);
        assert_eq!(receipt["step"], step);
        assert_eq!(
            invoke(socket, "recover-start", retained.as_os_str(), 0)?,
            receipt
        );
        executions.push(
            receipt["execution_id"]
                .as_u64()
                .context("Missing planned execution ID")?,
        );
    }
    assert_ne!(executions[0], executions[1]);
    let stop = Instant::now() + Duration::from_secs(3);
    loop {
        let record = invoke(socket, "query", OsStr::new(&task_id.to_string()), 0)?;
        if record["state"] == "Succeeded" {
            assert_eq!(record["executions"], serde_json::json!(executions));
            println!("Application-driven dispatch through CLI completed: {record}");
            break;
        }
        ensure!(
            Instant::now() < stop,
            "Application-driven task did not settle: {record}"
        );
        thread::sleep(Duration::from_millis(20));
    }

    let pending = SubmitTask {
        request_id: Some(submit_id("withdrawable-fixture")),
        release: ready.release,
        ..template
    };
    let (task, _) = send_fixture(socket, "submit", "withdrawable-task", &pending, 0)?;
    let task_id = task["task_id"]
        .as_u64()
        .context("Missing withdrawable task ID")?;
    let receipt = provider
        .query_task(TaskQuery::TaskId(task_id))?
        .receipt
        .context("Missing withdrawable task receipt")?;
    let mut window = receipt.window.context("Missing withdrawable task window")?;
    window.task_id = task_id;
    let withdrawal = AmendTask {
        request_id: Some(RequestId {
            principal: ready.principal,
            operation_id: "withdraw-fixture".to_owned(),
            kind: OperationKind::AmendTask as i32,
            window: Some(window),
        }),
        expected_revision: receipt.revision,
        amendment: Some(Amendment::Withdraw(true)),
    };
    let (result, saved) = send_fixture(socket, "amend", "withdrawal", &withdrawal, 0)?;
    assert_eq!(result["task_id"], task_id);
    assert_eq!(result["state"], "Interrupted");
    assert_eq!(
        invoke(socket, "recover-amendment", saved.as_os_str(), 0)?,
        result
    );
    println!("Withdrawal and original operation readback agree: {result}");
    Ok(())
}

fn send_fixture(
    socket: &Path,
    command: &str,
    name: &str,
    request: &impl Message,
    exit: i32,
) -> Result<(Value, PathBuf)> {
    let input = socket.with_file_name(format!("{name}-input.pb"));
    let retained = socket.with_file_name(format!("{name}-retained.pb"));
    let bytes = request.encode_to_vec();
    fs::write(&input, &bytes)?;
    let output = run_cli(socket, command, &[input.as_os_str(), retained.as_os_str()])?;
    let result = check_output(output, command, exit)?;
    assert_eq!(fs::read(&retained)?, bytes);
    Ok((result, retained))
}

fn save_original(admission: &TaskAdmission, operation_id: &str, path: &Path) -> Result<RequestId> {
    let id = RequestId {
        principal: admission.principal.clone(),
        operation_id: operation_id.to_owned(),
        kind: OperationKind::SubmitTask as i32,
        window: admission.window.clone(),
    };
    fs::write(path, id.encode_to_vec())?;
    Ok(id)
}

fn invoke(socket: &Path, command: &str, argument: &OsStr, exit: i32) -> Result<Value> {
    check_output(run_cli(socket, command, &[argument])?, command, exit)
}

fn run_cli(socket: &Path, command: &str, args: &[&OsStr]) -> Result<Output> {
    Ok(Command::new(env!("CARGO_BIN_EXE_onboard-task"))
        .arg(socket)
        .args(["3000", command])
        .args(args)
        .output()?)
}

fn check_output(output: Output, command: &str, exit: i32) -> Result<Value> {
    assert_eq!(
        output.status.code(),
        Some(exit),
        "{command}: {}",
        String::from_utf8_lossy(&output.stderr),
    );
    serde_json::from_slice(&output.stdout).context("Decode CLI output")
}

fn environment_path(name: &str) -> Result<PathBuf> {
    let value =
        env::var_os(name).with_context(|| format!("Set {name} to a fixed provider input"))?;
    Ok(PathBuf::from(value).canonicalize()?)
}

struct Console {
    _process: Host,
    origin: String,
}

impl Console {
    fn start(socket: &Path) -> Result<Self> {
        let config_path = socket
            .parent()
            .context("Task socket must have a parent directory")?
            .join("console.json");
        fs::write(
            &config_path,
            serde_json::json!({
                "version": 1,
                "listen": "127.0.0.1:0",
                "io_timeout_ms": 3000,
                "http_workers": 4,
                "task": {
                    "socket": socket
                }
            })
            .to_string(),
        )?;
        let mut process = Host(
            Command::new(environment_path("ONBOARD_TASK_CONSOLE")?)
                .args(["serve", "--config"])
                .arg(&config_path)
                .stdout(Stdio::piped())
                .spawn()?,
        );
        let stdout = process
            .0
            .stdout
            .take()
            .context("Missing console startup output")?;
        let mut line = String::new();
        BufReader::new(stdout).read_line(&mut line)?;
        let origin = line
            .trim()
            .strip_suffix('/')
            .context("Missing Console origin")?;
        ensure!(
            origin
                .strip_prefix("http://127.0.0.1:")
                .is_some_and(|port| port.parse::<u16>().is_ok()),
            "Console listen address missing"
        );
        Ok(Self {
            _process: process,
            origin: origin.to_owned(),
        })
    }

    fn query(&self, path: &str, status: u16, args: &[&str]) -> Result<Value> {
        let output = Command::new("curl")
            .args([
                "--silent",
                "--show-error",
                "--noproxy",
                "*",
                "--max-time",
                "5",
                "--write-out",
                "\n%{response_code}",
            ])
            .args(args)
            .arg(format!("{}{}", self.origin, path))
            .output()?;
        ensure!(
            output.status.success(),
            "Console HTTP request failed: {}",
            String::from_utf8_lossy(&output.stderr)
        );
        let response = String::from_utf8(output.stdout)?;
        let (body, actual) = response
            .rsplit_once('\n')
            .context("Missing console status code")?;
        assert_eq!(actual.parse::<u16>()?, status, "{path}: {body}");
        Ok(serde_json::from_str(body)?)
    }

    fn probe_browser(&self, task_id: &str, amendment: &Path) -> Result<()> {
        if let Some(mut probe) = self.start_browser(
            "task",
            &[OsStr::new(task_id), amendment.as_os_str()],
            Stdio::inherit(),
        )? {
            drop(probe.0.stdin.take());
            let status = probe.0.wait()?;
            ensure!(status.success(), "Browser console probe failed: {status}");
        }
        Ok(())
    }

    fn start_browser(
        &self,
        scenario: &str,
        args: &[&OsStr],
        stdout: Stdio,
    ) -> Result<Option<Host>> {
        if let Some(browser) = env::var_os("ONBOARD_CONSOLE_BROWSER") {
            let mut probe = Host(
                Command::new("node")
                    .arg(environment_path("ONBOARD_CONSOLE_PROBE")?)
                    .arg(browser)
                    .arg(environment_path("ONBOARD_CONSOLE_EVIDENCE")?)
                    .arg(scenario)
                    .args(args)
                    .stdin(Stdio::piped())
                    .stdout(stdout)
                    .spawn()?,
            );
            writeln!(
                probe
                    .0
                    .stdin
                    .as_mut()
                    .context("Missing browser probe stdin")?,
                "{}/",
                self.origin
            )?;
            return Ok(Some(probe));
        }
        Ok(None)
    }
}

struct Host(Child);

impl Host {
    fn start(
        runtime: &Path,
        wasm: &Path,
        directory: &Path,
        socket: &Path,
        scenario: Option<&str>,
    ) -> Result<Self> {
        let mut host = Self(
            Command::new(runtime)
                .arg(wasm)
                .arg(directory)
                .arg("42")
                .args(scenario)
                .spawn()?,
        );
        let deadline = Instant::now() + Duration::from_secs(5);
        while !socket.exists() {
            if let Some(status) = host.0.try_wait()? {
                bail!("Fixture Runtime exited before opening its socket: {status}");
            }
            ensure!(
                Instant::now() < deadline,
                "Fixture Runtime did not open its socket"
            );
            thread::sleep(Duration::from_millis(20));
        }
        Ok(host)
    }
}

impl Drop for Host {
    fn drop(&mut self) {
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}
