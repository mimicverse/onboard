// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use std::{fs::File, io::Write, path::Path, time::Duration};

use anyhow::{Context, Result, ensure};
use onboard_skill_execution_sdk::{
    client::Client as ExecutionClient,
    execution::{
        CancelTarget, Cancellation, ExecutionQuery, ExecutionReceipt, ExecutionRecord,
        ExecutionReport, ExecutionState, Revise, Start,
    },
    skill::{EffectStatus, ProgramDisposition},
};
use onboard_task_api::{
    choice::RevisionReceipt,
    client::Client as TaskApiClient,
    identity::{OperationKind, RequestId},
    task::{AmendTask, AnswerTaskChoice, SubmitTask},
};
use onboard_task_query::{
    Lookup as TaskLookup, LookupResult, ORIGINAL_ID_LIMIT, project_amendment, project_binding,
    project_choice, project_evidence, project_observation, project_receipt, project_response,
    project_scalar, project_type,
};
use prost::Message;
use serde_json::{Value, json};
use tempfile::NamedTempFile;

pub enum Lookup {
    Task(TaskLookup),
    ChoiceAnswer(RequestId),
    Start(RequestId),
    Execution(u64),
    Report { execution_id: u64, revision: u64 },
    Revision(RequestId),
}

#[derive(Clone, Copy)]
pub enum RequestKind {
    Submission,
    Amendment,
    ChoiceAnswer,
    Start,
    Revision,
}

enum TaskRequest {
    Submission(SubmitTask),
    Amendment(AmendTask),
    ChoiceAnswer(AnswerTaskChoice),
    Start(Start),
    Revision(Revise),
}

impl TaskRequest {
    fn decode(kind: RequestKind, bytes: &[u8]) -> Result<Self> {
        ensure!(
            bytes.len() <= ORIGINAL_ID_LIMIT,
            "Task request is too large"
        );
        let (request, operation) = match kind {
            RequestKind::Submission => (
                Self::Submission(SubmitTask::decode(bytes).context("Decode task submission")?),
                OperationKind::SubmitTask,
            ),
            RequestKind::Amendment => (
                Self::Amendment(AmendTask::decode(bytes).context("Decode task amendment")?),
                OperationKind::AmendTask,
            ),
            RequestKind::ChoiceAnswer => (
                Self::ChoiceAnswer(
                    AnswerTaskChoice::decode(bytes).context("Decode task choice answer")?,
                ),
                OperationKind::AnswerTaskChoice,
            ),
            RequestKind::Start => (
                Self::Start(Start::decode(bytes).context("Decode execution start")?),
                OperationKind::Start,
            ),
            RequestKind::Revision => (
                Self::Revision(Revise::decode(bytes).context("Decode execution revision")?),
                OperationKind::Revise,
            ),
        };
        let original = request.original()?;
        ensure!(
            original.kind == operation as i32,
            "Original ID has the wrong operation kind"
        );
        ensure!(
            original.window.is_some(),
            "Original ID has no admission window"
        );
        Ok(request)
    }

    fn original(&self) -> Result<&RequestId> {
        match self {
            Self::Submission(request) => request.request_id.as_ref(),
            Self::Amendment(request) => request.request_id.as_ref(),
            Self::ChoiceAnswer(request) => request.request_id.as_ref(),
            Self::Start(request) => request.request_id.as_ref(),
            Self::Revision(request) => request.request_id.as_ref(),
        }
        .context("Task request has no original ID")
    }
}

pub struct TaskClient {
    task: TaskApiClient,
    execution: ExecutionClient,
}

impl TaskClient {
    pub fn new(endpoint: &Path, timeout: Duration) -> Result<Self> {
        Ok(Self {
            task: TaskApiClient::new(endpoint, timeout).context("Configure Task API client")?,
            execution: ExecutionClient::new(endpoint, timeout)
                .context("Configure execution client")?,
        })
    }

    pub fn lookup(&self, lookup: Lookup) -> Result<LookupResult> {
        let response = match lookup {
            Lookup::Task(query) => return onboard_task_query::lookup(&self.task, query),
            Lookup::ChoiceAnswer(id) => self
                .task
                .query_choice_answer(id)
                .map(|receipt| Ok(project_revision(receipt))),
            Lookup::Start(id) => self
                .execution
                .query(ExecutionQuery::Request(id))
                .map(|record| {
                    record
                        .receipt
                        .map(project_start)
                        .context("Execution query reply has no receipt")
                }),
            Lookup::Execution(id) => self
                .execution
                .query(ExecutionQuery::ExecutionId(id))
                .map(project_execution),
            Lookup::Report {
                execution_id,
                revision,
            } => self
                .execution
                .query_report(execution_id, revision)
                .map(|report| Ok(project_report(report))),
            Lookup::Revision(id) => self
                .execution
                .query_revision(id)
                .map(|receipt| Ok(project_revision(receipt))),
        };
        project_response(response)
    }

    pub fn send(&self, kind: RequestKind, bytes: &[u8], retained: &Path) -> Result<LookupResult> {
        let request = TaskRequest::decode(kind, bytes)?;
        retain_request(retained, bytes)?;
        let response = match request {
            TaskRequest::Submission(request) => self
                .task
                .submit_task(request)
                .map(|receipt| Ok(project_receipt(receipt))),
            TaskRequest::Amendment(request) => self.task.amend_task(request).map(project_amendment),
            TaskRequest::ChoiceAnswer(request) => self
                .task
                .answer_task_choice(request)
                .map(|receipt| Ok(project_revision(receipt))),
            TaskRequest::Start(request) => self
                .execution
                .start(request)
                .map(|receipt| Ok(project_start(receipt))),
            TaskRequest::Revision(request) => self
                .execution
                .revise(request)
                .map(|receipt| Ok(project_revision(receipt))),
        };
        project_response(response).with_context(|| {
            format!("Request retained at {}. Query its original disposition before sending a new request", retained.display())
        })
    }

    pub fn recover(&self, kind: RequestKind, bytes: &[u8]) -> Result<LookupResult> {
        let request = TaskRequest::decode(kind, bytes)?;
        let id = request.original()?.clone();
        self.lookup(match kind {
            RequestKind::Submission => Lookup::Task(TaskLookup::Submission(id)),
            RequestKind::Amendment => Lookup::Task(TaskLookup::Amendment(id)),
            RequestKind::ChoiceAnswer => Lookup::ChoiceAnswer(id),
            RequestKind::Start => Lookup::Start(id),
            RequestKind::Revision => Lookup::Revision(id),
        })
    }

    pub fn cancel_execution(&self, id: u64) -> Result<LookupResult> {
        self.cancel(CancelTarget::ExecutionId(id))
    }

    pub fn cancel_start(&self, bytes: &[u8]) -> Result<LookupResult> {
        let start = TaskRequest::decode(RequestKind::Start, bytes)?;
        self.cancel(CancelTarget::OriginalStart(start.original()?.clone()))
    }

    fn cancel(&self, target: CancelTarget) -> Result<LookupResult> {
        project_response(self.execution.cancel(target).map(|receipt| {
            Ok(json!({
                "execution_id": receipt.execution_id,
                "disposition": Cancellation::try_from(receipt.disposition).ok().map(|state| format!("{state:?}")),
                "disposition_code": receipt.disposition,
            }))
        }))
        .context("Query the execution or original Start to reconcile the cancellation")
    }
}

fn retain_request(path: &Path, bytes: &[u8]) -> Result<()> {
    let parent = path
        .parent()
        .filter(|dir| !dir.as_os_str().is_empty())
        .unwrap_or(Path::new("."));
    let mut staged = NamedTempFile::new_in(parent).context("Stage original task request")?;
    staged.write_all(bytes)?;
    staged.as_file().sync_all()?;
    staged.persist_noclobber(path).with_context(|| {
        format!(
            "Retain original request at {} without replacing an existing request",
            path.display()
        )
    })?;
    File::open(parent)?
        .sync_all()
        .context("Synchronize retained request directory")
}

fn project_revision(receipt: RevisionReceipt) -> Value {
    json!({
        "execution_id": receipt.execution_id,
        "revision": receipt.revision,
        "consumed_event_id": receipt.consumed_event_id,
    })
}

fn project_start(receipt: ExecutionReceipt) -> Value {
    json!({
        "execution_id": receipt.execution_id,
        "task_id": receipt.task_id,
        "task_revision": receipt.task_revision,
        "step": receipt.step,
        "entry_id": receipt.entry_id,
        "binding": receipt.binding.map(project_binding),
        "deadline_ms": receipt.deadline_ms,
        "input_evidence": receipt.input_evidence.map(|input| json!({
            "report": input.report.map(|report| json!({"execution_id": report.execution_id, "revision": report.revision})),
            "slot": input.slot,
            "sample": input.sample.map(project_evidence),
        })),
    })
}

fn project_execution(record: ExecutionRecord) -> Result<Value> {
    let mut projection = project_start(
        record
            .receipt
            .context("Execution query reply has no receipt")?,
    );
    projection["state"] = json!(
        ExecutionState::try_from(record.state)
            .ok()
            .map(|state| format!("{state:?}"))
    );
    projection["state_code"] = json!(record.state);
    projection["reason"] = json!(record.reason);
    projection["revision"] = json!(record.revision);
    projection["effective_revision"] = json!(record.effective_revision);
    projection["deadline_ms"] = json!(record.deadline_ms);
    projection["admission_window"] = json!(record.window.map(|window| json!({
        "task_id": window.task_id,
        "generation": window.generation,
        "clock_epoch": window.clock_epoch,
        "deadline_ms": window.deadline_ms,
        "query_until_ms": window.query_until_ms,
        "retention_policy": window.retention_policy,
    })));
    projection["choice"] = json!(record.choice.map(project_choice));
    projection["report"] = json!(record.report.map(project_report));
    Ok(projection)
}

fn project_report(report: ExecutionReport) -> Value {
    let program = report.program.map(|program| {
        let facts: Vec<_> = program.facts.into_iter().map(|fact| json!({
            "slot": fact.slot,
            "value_type": fact.value_type.as_ref().map(project_type),
            "value": project_scalar(fact.value.and_then(|value| value.scalar)),
            "evidence": fact.evidence.into_iter().map(project_evidence).collect::<Vec<_>>(),
        })).collect();
        json!({
            "disposition": ProgramDisposition::try_from(program.disposition).ok().map(|state| format!("{state:?}")),
            "disposition_code": program.disposition,
            "reason": program.reason,
            "facts": facts,
        })
    });
    let verdicts = report.effects.map(|effects| {
        effects.verdicts.into_iter().map(|verdict| json!({
            "slot": verdict.slot,
            "status": EffectStatus::try_from(verdict.status).ok().map(|state| format!("{state:?}")),
            "status_code": verdict.status,
            "reason": verdict.reason,
            "evidence": verdict.evidence.into_iter().map(project_evidence).collect::<Vec<_>>(),
        })).collect::<Vec<_>>()
    });
    json!({
        "sealed_at_ms": report.sealed_at_ms,
        "clock_epoch": report.clock_epoch,
        "program": program,
        "verdicts": verdicts,
        "observation": report.observation.map(project_observation),
    })
}
