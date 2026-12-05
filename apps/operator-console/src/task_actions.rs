// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

mod manual;

use std::{collections::BTreeSet, fs, num::NonZeroU32, path::Path, str, time::Instant};

use crate::motion_session::Owner;
use anyhow::{Context, Result, anyhow, ensure};
use onboard_realtime_wire::{
    ActiveRun, BodyObservation, Browser, CapabilityContext, Command as RealtimeCommand,
    ConversationContext, SkillContext, SkillDescription, Ticket,
};
use onboard_task_api::{
    client::{Client, ClientError, SubmissionWithdrawal},
    identity::{AdmissionWindow, OperationKind, RequestId},
    task::{Guarantee, OrchestrationMode, SubmitTask, TaskQuery, TaskRecord, TaskState},
    value::{Scalar, Value, WalkTarget},
    wire::FailureCode,
};
use onboard_task_query::{LookupResult, project_receipt, project_record, project_response};
use prost::Message;
use serde::{Deserialize, Serialize};
use serde_json::{Value as Json, json};
use sha2::{Digest, Sha256};

use crate::{
    http_lane::{HttpResponse, Request, json_reply, problem},
    model::Model,
    realtime::{Turn, Turns},
};

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Action {
    goal: String,
    object: String,
    contract_id: String,
    method_version: String,
    command: Command,
    #[serde(default)]
    assistant: Option<SkillContext>,
}

#[derive(Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
enum Command {
    Walk { targets: Vec<Velocity> },
    Transition,
    ManualWalk { target: Velocity },
    ManualTransition,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct Velocity {
    pub forward_mm_per_s: i32,
    pub lateral_mm_per_s: i32,
    pub yaw_mrad_per_s: i32,
}

#[derive(Serialize)]
pub(super) struct MotionProjection<'a> {
    config_sha256: &'a str,
    actions: Vec<ActionProjection<'a>>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    manual_actions: Vec<&'a str>,
}

#[derive(Serialize)]
struct ActionProjection<'a> {
    id: &'a str,
    name: &'a str,
    method_version: &'a str,
}

pub(super) struct MotionActions {
    actions: Vec<Action>,
    config_sha256: String,
}

impl MotionActions {
    pub(super) fn open(path: &Path) -> Result<Self> {
        let bytes =
            fs::read(path).with_context(|| format!("Read motion actions {}", path.display()))?;
        let actions: Vec<Action> =
            serde_json::from_slice(&bytes).context("Parse motion actions")?;
        let mut contracts = BTreeSet::new();
        ensure!(
            !actions.is_empty() && actions.iter().all(|action| {
                [
                    &action.goal,
                    &action.object,
                    &action.contract_id,
                    &action.method_version,
                ]
                .iter()
                .all(|field| !field.trim().is_empty())
                    && !matches!(&action.command, Command::Walk { targets } if targets.is_empty())
                    && contracts.insert(&action.contract_id)
            }),
            "Motion actions require a goal, object, unique contract, method and command"
        );
        Ok(Self {
            actions,
            config_sha256: format!("{:x}", Sha256::digest(&bytes)),
        })
    }

    pub(super) fn has_managed_motion(&self) -> bool {
        self.actions.iter().any(Action::is_manual)
    }

    pub(super) fn voice(
        &self,
        relay: &Turns,
        request: &Request<'_>,
        deadline: Instant,
        owner: Option<&Owner>,
    ) -> HttpResponse {
        if request.header("Content-Type") != Some("application/json") {
            return problem(400, "A valid Realtime voice request is required.");
        }
        #[derive(Deserialize)]
        #[serde(deny_unknown_fields)]
        struct ContextRequest {
            operation: String,
            turn: Option<Ticket>,
            revision: Option<NonZeroU32>,
            start_available: bool,
            run: Option<ActiveRun>,
            body: Option<BodyObservation>,
            previous: Option<ConversationContext>,
        }
        let command = if let Ok(open) = serde_json::from_slice::<ContextRequest>(&request.body) {
            let start_available = open.start_available && open.run.is_none();
            let run = open.run.filter(|run| {
                owner
                    .and_then(|owner| owner.authorize(request.header("X-Motion-Session"), false))
                    .is_some_and(|(_, skill)| skill == run.skill_id)
            });
            let context = Box::new(CapabilityContext {
                skills: self
                    .actions
                    .iter()
                    .map(|action| {
                        let name = &action.goal;
                        let spoken_name = if name.len() <= onboard_realtime_wire::SKILL_NAME_LIMIT
                            && !name.chars().any(char::is_control)
                        {
                            name.clone()
                        } else {
                            String::new()
                        };
                        let kind = match action.command {
                            Command::Walk { .. } | Command::ManualWalk { .. } => "walk",
                            Command::Transition | Command::ManualTransition => "transition",
                        };
                        (
                            action.contract_id.clone(),
                            SkillDescription {
                                name: spoken_name,
                                kind: kind.into(),
                                method_version: action.method_version.clone(),
                                contract: action.assistant.clone(),
                            },
                        )
                    })
                    .collect(),
                start_available,
                run,
                body: open.body,
                previous: open.previous,
            });
            match (open.operation.as_str(), open.turn, open.revision) {
                ("open", None, None) => RealtimeCommand::Open { context },
                ("update", Some(turn), Some(revision)) => RealtimeCommand::Update {
                    turn,
                    revision,
                    context,
                },
                _ => return problem(400, "A valid Realtime voice context is required."),
            }
        } else if let Ok(request) = serde_json::from_slice::<Browser>(&request.body) {
            RealtimeCommand::Browser { request }
        } else {
            return problem(400, "A valid Realtime voice request is required.");
        };
        if request.body.len() > command.request_limit() {
            return problem(413, "The Realtime request exceeds its size limit.");
        }
        match relay.exchange::<Json>(&command, deadline) {
            Ok(value) if value["state"] == "rejected" => {
                problem(409, "The Realtime turn cannot accept this request.")
            }
            Ok(value) => json_reply(200, value),
            Err(_) => problem(503, "Realtime voice is unavailable."),
        }
    }

    pub(super) fn projection(&self) -> MotionProjection<'_> {
        MotionProjection {
            config_sha256: &self.config_sha256,
            manual_actions: self
                .actions
                .iter()
                .filter(|action| action.is_manual())
                .map(|action| action.contract_id.as_str())
                .collect(),
            actions: self
                .actions
                .iter()
                .map(|action| ActionProjection {
                    id: &action.contract_id,
                    name: &action.goal,
                    method_version: &action.method_version,
                })
                .collect(),
        }
    }

    pub(super) fn handle(
        &self,
        task: &Client,
        request: &Request<'_>,
        deadline: Instant,
        turns: Option<&Turns>,
        owner: Option<&Owner>,
        simulation: Option<&Model>,
    ) -> Result<HttpResponse> {
        if request.path.starts_with("/api/motion/start/") {
            let Some(owner) = owner else {
                return Ok(problem(404, "Continuous locomotion is unavailable."));
            };
            return self.start(
                task,
                owner,
                request,
                simulation.map(|model| (model, deadline)),
            );
        }
        if let Some(execution) = request.path.strip_prefix("/api/motion/recover-handback/") {
            let Ok(execution @ 1..) = execution.parse::<u64>() else {
                return Ok(problem(400, "A positive execution ID is required."));
            };
            if request.header("Content-Type") != Some("application/octet-stream") {
                return Ok(problem(415, "The original run request ID is required."));
            }
            let Some(id) = decode_exact::<RequestId>(&request.body)
                .filter(|id| id.kind() == OperationKind::SubmitTask)
            else {
                return Ok(problem(400, "Invalid original run request ID."));
            };
            let record = match task.query_task(TaskQuery::Submission(id)) {
                Ok(record) => record,
                Err(error) => {
                    return project_response(Err(error)).map(crate::routes::task_response);
                }
            };
            if !matches!(
                record.state(),
                TaskState::Succeeded | TaskState::Interrupted | TaskState::TimedOut
            ) || !record.executions.contains(&execution)
            {
                return Ok(problem(
                    409,
                    "Recovery requires an execution of this ended run.",
                ));
            }
            let after_cancel_release = match request.header("X-After-Cancel-Release") {
                None => None,
                Some(number) => {
                    let Ok(number @ 1..) = number.parse::<u64>() else {
                        return Ok(problem(
                            400,
                            "A positive cancellation Release number is required.",
                        ));
                    };
                    Some(number)
                }
            };
            return crate::task_device::recover(task, execution, after_cancel_release)
                .map(crate::routes::task_response);
        }
        let response = match (request.path, request.header("Content-Type")) {
            ("/api/motion/prepare", Some("text/plain")) => {
                let Ok(skill) = str::from_utf8(&request.body) else {
                    return Ok(problem(400, "Select a configured motion action."));
                };
                return self.prepare(task, skill, owner, |_, _| Ok(()));
            }
            ("/api/motion/prepare", Some("application/json")) => {
                return self.prepare_realtime(task, &request.body, deadline, turns, owner);
            }
            ("/api/motion/submit", Some("application/octet-stream")) => {
                let Some(submission) = decode_exact::<SubmitTask>(&request.body) else {
                    return Ok(problem(400, "Invalid task submission."));
                };
                let Some(action) = self
                    .actions
                    .iter()
                    .find(|action| action.contract_id == submission.contract_id)
                else {
                    return Ok(problem(400, "Select a configured motion action."));
                };
                let driver = if action.is_manual() {
                    let authorized = owner.and_then(|owner| {
                        owner.authorize(request.header("X-Motion-Session"), false)
                    });
                    if !authorized.is_some_and(|(id, skill)| {
                        Some(&id) == submission.request_id.as_ref()
                            && skill == submission.contract_id
                    }) {
                        return Ok(problem(409, "This tab no longer owns the manual run."));
                    }
                    OrchestrationMode::ApplicationDriven
                } else {
                    OrchestrationMode::ExecutorDriven
                };
                if submission.orchestration_mode() != driver
                    || submission.guarantee() != Guarantee::BestEffort
                    || submission.goal != action.goal
                    || submission.object != action.object
                    || submission.method_version.as_deref() != Some(&action.method_version)
                    || submission.targets != action.command.targets()
                {
                    return Ok(problem(
                        400,
                        "The request does not match the configured motion action.",
                    ));
                }
                if simulation.is_some_and(|model| !model.simulation_ready(deadline)) {
                    let Some(original) = submission.request_id.clone() else {
                        return Ok(problem(400, "An original task submission ID is required."));
                    };
                    match task.query_task(TaskQuery::Submission(original)) {
                        // The original remains idempotent after its own skill takes Control.
                        Ok(_) => {}
                        Err(ClientError::Rejected(failure))
                            if failure.code() == FailureCode::NotAdmitted =>
                        {
                            return Ok(simulation_not_ready());
                        }
                        Err(error) => {
                            return project_response(Err(error)).map(crate::routes::task_response);
                        }
                    }
                }
                project_response(
                    task.submit_task(submission)
                        .map(|receipt| Ok(project_receipt(receipt))),
                )
            }
            ("/api/motion/cancel" | "/api/motion/withdraw", Some("application/octet-stream")) => {
                let Some(submission) = decode_exact::<RequestId>(&request.body)
                    .filter(|id| id.kind() == OperationKind::SubmitTask)
                else {
                    return Ok(problem(400, "An original task submission ID is required."));
                };
                if let Some(owner) = owner {
                    owner.begin_withdrawal(&submission);
                }
                let explicit = request.path == "/api/motion/cancel";
                if explicit
                    && let Ok(record) = task.query_task(TaskQuery::Submission(submission.clone()))
                    && let Some(execution) = manual_execution(&record)
                {
                    return cancel_original(task, owner, &submission, execution);
                }
                let result = task.withdraw_submission(submission.clone());
                if let Some(owner) = owner {
                    owner.observe_withdrawal(&submission, &result);
                }
                // A Start can be admitted between the original lookup and withdrawal.
                if explicit
                    && let Ok(SubmissionWithdrawal::Task(record)) = &result
                    && let Some(execution) = manual_execution(record)
                {
                    return cancel_original(task, owner, &submission, execution);
                }
                project_response(result.map(|outcome| match outcome {
                    SubmissionWithdrawal::PreventedAdmission => {
                        Ok(json!({ "disposition": "PreventedAdmission" }))
                    }
                    SubmissionWithdrawal::Task(record) => project_record(*record),
                }))
            }
            _ => return Ok(problem(404, "This task action is unavailable.")),
        };
        response.map(crate::routes::task_response)
    }

    fn prepare(
        &self,
        task: &Client,
        skill: &str,
        owner: Option<&Owner>,
        retain: impl FnOnce(&RequestId, &[u8]) -> Result<()>,
    ) -> Result<HttpResponse> {
        let Some(action) = self
            .actions
            .iter()
            .find(|action| action.contract_id == skill)
        else {
            return Ok(problem(400, "Select a configured motion action."));
        };
        let owner = if action.is_manual() {
            let owner = owner.context("Missing manual run owner")?;
            if !owner.ready(task)? {
                return Ok(problem(
                    409,
                    "The previous run is active or awaiting device handback.",
                ));
            }
            Some(owner)
        } else {
            None
        };
        self.prepare_action(task, action, owner, retain)
    }

    fn prepare_action(
        &self,
        task: &Client,
        action: &Action,
        owner: Option<&Owner>,
        retain: impl FnOnce(&RequestId, &[u8]) -> Result<()>,
    ) -> Result<HttpResponse> {
        let response = project_response(task.preflight(0).map(|admission| {
            let id = original(admission.principal, admission.window)?;
            let release = admission
                .release
                .context("Task preflight reply has no release")?;
            let submission = SubmitTask {
                request_id: Some(id.clone()),
                release: Some(release),
                goal: action.goal.clone(),
                object: action.object.clone(),
                contract_id: action.contract_id.clone(),
                orchestration_mode: if owner.is_some() {
                    OrchestrationMode::ApplicationDriven
                } else {
                    OrchestrationMode::ExecutorDriven
                } as i32,
                guarantee: Guarantee::BestEffort as i32,
                method_version: Some(action.method_version.clone()),
                targets: action.command.targets(),
            };
            let bytes = submission.encode_to_vec();
            retain(&id, &bytes)?;
            let mut value = prepared(&id, bytes);
            if let Some(owner) = owner {
                let (token, interval) = owner
                    .open(id, &action.contract_id)?
                    .context("A motion session is still active or settling")?;
                value["session"] = json!(token);
                value["heartbeat_ms"] = json!(interval);
                value["manual"] = json!(true);
                value["skill"] = json!(action.contract_id);
            }
            Ok(value)
        }))?;
        Ok(crate::routes::task_response(response))
    }

    fn prepare_realtime(
        &self,
        task: &Client,
        bytes: &[u8],
        deadline: Instant,
        turns: Option<&Turns>,
        owner: Option<&Owner>,
    ) -> Result<HttpResponse> {
        let Some(realtime) = turns else {
            return Ok(problem(
                404,
                "Realtime turns are unavailable in this console.",
            ));
        };
        let Ok(turn) = serde_json::from_slice::<Turn>(bytes) else {
            return Ok(problem(400, "A Realtime turn handle is required."));
        };
        if let Some(bytes) = realtime.retained(&turn)? {
            let submission =
                decode_exact::<SubmitTask>(&bytes).context("Invalid retained Realtime request")?;
            let id = submission
                .request_id
                .as_ref()
                .context("Retained Realtime request has no original identity")?;
            let mut value = prepared(id, bytes);
            if submission.orchestration_mode() == OrchestrationMode::ApplicationDriven {
                value["manual"] = json!(true);
                value["skill"] = json!(submission.contract_id);
                if let Some((token, interval)) = owner.and_then(|owner| owner.resume(id)) {
                    value["session"] = json!(token);
                    value["heartbeat_ms"] = json!(interval);
                }
            }
            return Ok(json_reply(200, value));
        }
        if turn.recovery_only {
            return Ok(problem(
                404,
                "There is no retained task request for this Realtime turn.",
            ));
        }
        if !realtime.has_capacity(deadline)? {
            return Ok(problem(
                503,
                "The retained Realtime request directory is full.",
            ));
        }
        let skill = match realtime.resolve(&turn, deadline) {
            Ok(Some(skill)) => skill,
            Ok(None) => {
                return Ok(problem(
                    409,
                    "This Realtime turn has no current skill selection.",
                ));
            }
            Err(error) => {
                eprintln!("Resolve Realtime turn: {error:#}");
                return Ok(problem(503, "Realtime turn resolution is unavailable."));
            }
        };
        self.prepare(task, &skill, owner, |id, bytes| {
            realtime.retain(&turn, &id.operation_id, bytes)
        })
    }
}

fn manual_execution(record: &TaskRecord) -> Option<u64> {
    let receipt = record.receipt.as_ref()?;
    if receipt.orchestration_mode() != OrchestrationMode::ApplicationDriven {
        return None;
    }
    record.executions.first().copied()
}

fn cancel_original(
    task: &Client,
    owner: Option<&Owner>,
    original: &RequestId,
    execution: u64,
) -> Result<HttpResponse> {
    let result = crate::task_device::cancel(task, execution)?;
    let LookupResult::Returned(cancel) = result else {
        return Ok(crate::routes::task_response(result));
    };
    let record = match task.query_task(TaskQuery::Submission(original.clone())) {
        Ok(record) => record,
        Err(error) => return project_response(Err(error)).map(crate::routes::task_response),
    };
    ensure!(
        manual_execution(&record) == Some(execution),
        "Cancellation returned a different original manual execution"
    );
    if let Some(owner) = owner
        && matches!(
            record.state(),
            TaskState::Succeeded | TaskState::Interrupted | TaskState::TimedOut
        )
        && let Some(receipt) = &record.receipt
    {
        owner.observe_ended_task(original, receipt.task_id);
    }
    let mut value = project_record(record)?;
    value["cancel"] = cancel;
    Ok(json_reply(200, value))
}

impl Command {
    fn targets(&self) -> Vec<Value> {
        match self {
            Self::Walk { targets } => targets.iter().map(Velocity::target).collect(),
            Self::ManualWalk { target } => vec![target.target()],
            Self::Transition | Self::ManualTransition => vec![Value {
                scalar: Some(Scalar::Boolean(true)),
            }],
        }
    }
}

impl Action {
    fn is_manual(&self) -> bool {
        matches!(
            self.command,
            Command::ManualWalk { .. } | Command::ManualTransition
        )
    }
}

impl Velocity {
    fn target(&self) -> Value {
        Value {
            scalar: Some(Scalar::WalkTarget(WalkTarget {
                forward_mm_per_s: self.forward_mm_per_s,
                lateral_mm_per_s: self.lateral_mm_per_s,
                yaw_mrad_per_s: self.yaw_mrad_per_s,
            })),
        }
    }
}

fn original(principal: String, window: Option<AdmissionWindow>) -> Result<RequestId> {
    let window = window.context("The task service did not supply an admission window")?;
    let mut bytes = [0; 16];
    getrandom::fill(&mut bytes)
        .map_err(|error| anyhow!("Create task request identity: {error}"))?;
    let operation_id = bytes.iter().map(|byte| format!("{byte:02x}")).collect();
    Ok(RequestId {
        principal,
        operation_id,
        kind: OperationKind::SubmitTask as i32,
        window: Some(window),
    })
}

fn simulation_not_ready() -> HttpResponse {
    json_reply(
        409,
        json!({
            "detail": "The simulation is not ready to start a new skill.",
            "disposition": "NotDispatched",
        }),
    )
}

fn prepared(id: &RequestId, request: Vec<u8>) -> Json {
    json!({"original": id.encode_to_vec(), "request": request})
}

fn decode_exact<M: Message + Default>(bytes: &[u8]) -> Option<M> {
    let request = M::decode(bytes).ok()?;
    (request.encode_to_vec() == bytes).then_some(request)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn console_action_configuration_accepts_only_independent_commands() {
        let parse = serde_json::from_str::<Command>;
        assert!(parse(r#"{"kind":"walk","targets":[{"forward_mm_per_s":100,"lateral_mm_per_s":0,"yaw_mrad_per_s":0}]}"#).is_ok());
        assert!(parse(r#"{"kind":"transition"}"#).is_ok());
        assert!(parse(r#"{"kind":"sequence","steps":["bipedal_walk","bipedal_to_quadrupedal","quadrupedal_walk","quadrupedal_to_bipedal"]}"#).is_err());
    }
}
