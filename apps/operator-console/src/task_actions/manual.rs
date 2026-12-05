// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use std::time::Instant;

use anyhow::{Context, Result, ensure};
use onboard_skill_execution_sdk::{
    execution::{Discover, Discovery, ExecutionQuery, Query, Start},
    wire::{Operation, Outcome},
};
use onboard_task_api::{
    client::{Client, ClientError},
    identity::{OperationKind, RequestId},
    task::{OrchestrationMode, TaskQuery},
    value::{Scalar, Value},
    wire::FailureCode,
};
use onboard_task_query::project_response;
use prost::Message;
use serde::Deserialize;
use serde_json::{Value as Json, json};

use super::{
    Action, Command, MotionActions, Velocity, decode_exact, original, prepared,
    simulation_not_ready,
};
use crate::{
    http_lane::{HttpResponse, Request, problem},
    model::Model,
    motion_session::Owner,
    routes::task_response,
    task_device::{exchange, manual_walk},
};

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct WalkUpdate {
    mode: String,
    grant: String,
    device_generation: String,
    target: Velocity,
}

impl MotionActions {
    fn manual_method(&self, contract: &str) -> Option<&Action> {
        self.actions
            .iter()
            .find(|action| action.contract_id == contract && action.is_manual())
    }

    pub(super) fn start(
        &self,
        task: &Client,
        owner: &Owner,
        request: &Request<'_>,
        simulation: Option<(&Model, Instant)>,
    ) -> Result<HttpResponse> {
        let token = request.header("X-Motion-Session");
        let content = request.header("Content-Type");
        if request.path == "/api/motion/start/original" {
            let Some(id) = decode_exact::<RequestId>(&request.body)
                .filter(|id| id.kind() == OperationKind::Start)
            else {
                return Ok(problem(400, "An original Start ID is required."));
            };
            return Ok(task_response(project_response(exchange(task, Operation::Query(Query {
                query: Some(ExecutionQuery::Request(id)),
            })).and_then(|outcome| {
                let Outcome::ExecutionRecord(record) = outcome else {
                    return Err(ClientError::UnexpectedOutcome);
                };
                let state = format!("{:?}", record.state());
                Ok(record.receipt.map(|receipt| json!({
                    "execution_id": receipt.execution_id.to_string(), "step": receipt.step, "state": state,
                })).context("Missing execution receipt"))
            }))?));
        }
        let Some((id, skill)) = owner.authorize(token, false) else {
            return Ok(problem(409, "This tab no longer owns the manual run."));
        };
        let record = match task.query_task(TaskQuery::Submission(id.clone())) {
            Ok(record) => record,
            Err(error) => return Ok(task_response(project_response(Err(error))?)),
        };
        let receipt = record
            .receipt
            .as_ref()
            .context("Missing original task receipt")?;
        let method = self
            .manual_method(&skill)
            .context("Missing manual method")?;
        let entry = method.contract_id.as_str();
        ensure!(
            receipt.contract_id == skill
                && receipt.method_version.as_ref() == Some(&method.method_version)
                && receipt.orchestration_mode() == OrchestrationMode::ApplicationDriven,
            "Original manual method differs"
        );
        let initial = method
            .command
            .targets()
            .into_iter()
            .next()
            .expect("manual method target");
        let result = match request.path {
            "/api/motion/start/prepare" => {
                let Some(step) = record.next_step else {
                    return Ok(problem(409, "The original run is not accepting commands."));
                };
                let target = if step == 0 {
                    if content != Some("text/plain") || request.body != entry.as_bytes() {
                        return Ok(problem(400, "Start the selected manual skill first."));
                    }
                    initial
                } else {
                    if content != Some("application/json")
                        || !matches!(method.command, Command::ManualWalk { .. })
                    {
                        return Ok(problem(409, "Only the active Walk accepts speed changes."));
                    }
                    let Ok(update) = serde_json::from_slice::<WalkUpdate>(&request.body) else {
                        return Ok(problem(400, "A typed Walk speed is required."));
                    };
                    let origin = *record
                        .executions
                        .first()
                        .context("Missing original manual execution")?;
                    let Some(live) = manual_walk(task, origin)? else {
                        return Ok(problem(409, "The current Walk authority is unavailable."));
                    };
                    if update.mode != live.status.mode
                        || update.mode != entry
                        || update.grant != live.status.grant.to_string()
                        || update.device_generation != live.status.device_generation.to_string()
                    {
                        return Ok(problem(
                            409,
                            "The Walk authority changed before the speed request.",
                        ));
                    }
                    if !live.permits(&update.target) {
                        return Ok(problem(
                            400,
                            "The speed is outside the installed Walk range.",
                        ));
                    }
                    update.target.target()
                };
                let release = receipt.release.clone();
                project_response(
                    exchange(
                        task,
                        Operation::Discover(Discover {
                            task_id: receipt.task_id,
                            release: release.clone(),
                        }),
                    )
                    .and_then(|outcome| match outcome {
                        Outcome::Discovery(discovery) if discovery.release == release => Ok(
                            prepare_start(discovery, &id, receipt.task_id, step, entry, target),
                        ),
                        _ => Err(ClientError::UnexpectedOutcome),
                    }),
                )
            }
            "/api/motion/start/submit" => {
                let Some(start) = decode_exact::<Start>(&request.body) else {
                    return Ok(problem(400, "Invalid Start request."));
                };
                let target_matches = if start.step == 0 {
                    start.target.as_ref() == Some(&initial)
                } else {
                    matches!(method.command, Command::ManualWalk { .. })
                        && start.target.as_ref().is_some_and(|target| {
                            matches!(target.scalar, Some(Scalar::WalkTarget(_)))
                        })
                };
                if start.task_id != receipt.task_id
                    || start.release != receipt.release
                    || start.entry_id != entry
                    || !target_matches
                    || !matches_start_id(&id, &start)
                {
                    return Ok(problem(
                        400,
                        "The Start does not match this original run and skill.",
                    ));
                }
                if !owner
                    .authorize(token, false)
                    .is_some_and(|(current, _)| current == id)
                {
                    return Ok(problem(409, "The original run closed before Start."));
                }
                if start.step == 0
                    && simulation.is_some_and(|(model, deadline)| !model.simulation_ready(deadline))
                {
                    let original = start
                        .request_id
                        .clone()
                        .context("Missing original Start ID")?;
                    match exchange(
                        task,
                        Operation::Query(Query {
                            query: Some(ExecutionQuery::Request(original)),
                        }),
                    ) {
                        // An admitted Start can be replayed after it takes Control.
                        Ok(Outcome::ExecutionRecord(_)) => {}
                        Ok(_) => return Err(ClientError::UnexpectedOutcome.into()),
                        Err(ClientError::Rejected(failure))
                            if matches!(
                                failure.code(),
                                FailureCode::NotAdmitted | FailureCode::PendingReconciliation
                            ) =>
                        {
                            return Ok(simulation_not_ready());
                        }
                        Err(error) => return Ok(task_response(project_response(Err(error))?)),
                    }
                }
                project_response(exchange(task, Operation::Start(start)).and_then(|outcome| {
                    match outcome {
                        Outcome::ExecutionReceipt(receipt) => Ok(Ok(json!({
                            "execution_id": receipt.execution_id.to_string(), "step": receipt.step,
                        }))),
                        _ => Err(ClientError::UnexpectedOutcome),
                    }
                }))
            }
            _ => return Ok(problem(404, "Unknown manual run operation.")),
        };
        Ok(task_response(result?))
    }
}

fn matches_start_id(parent: &RequestId, start: &Start) -> bool {
    let prefix = format!("{}-s{}-", parent.operation_id, start.step);
    start.request_id.as_ref().is_some_and(|id| {
        id.principal == parent.principal
            && id.kind() == OperationKind::Start
            && id
                .operation_id
                .strip_prefix(prefix.as_str())
                .is_some_and(|nonce| {
                    nonce.len() == 32
                        && nonce
                            .bytes()
                            .all(|ch| ch.is_ascii_hexdigit() && !ch.is_ascii_uppercase())
                })
            && id.window.as_ref().is_some_and(|window| {
                window.task_id == start.task_id && window.deadline_ms == start.deadline_ms
            })
    })
}

fn prepare_start(
    discovery: Discovery,
    parent: &RequestId,
    task_id: u64,
    step: u32,
    entry_id: &str,
    target: Value,
) -> Result<Json> {
    let [candidate] = discovery.entries.as_slice() else {
        anyhow::bail!("The selected skill must have exactly one eligible binding");
    };
    let entry = candidate
        .entry
        .as_ref()
        .and_then(|value| value.entry.as_ref())
        .context("Missing original manual entry")?;
    ensure!(
        entry.id == entry_id
            && discovery.next_step == Some(step)
            && discovery.planned_target.as_ref() == (step == 0).then_some(&target),
        "Discovered manual entry differs from the requested action"
    );
    let window = discovery.window.context("Missing operation window")?;
    ensure!(
        window.task_id == task_id,
        "Discovery returned a different task window"
    );
    let mut id = original(parent.principal.clone(), Some(window.clone()))?;
    id.kind = OperationKind::Start as i32;
    id.operation_id = format!("{}-s{step}-{}", parent.operation_id, id.operation_id);
    let start = Start {
        task_id,
        request_id: Some(id.clone()),
        task_revision: discovery.task_revision,
        entry_id: entry.id.clone(),
        binding: Some(
            candidate
                .binding
                .clone()
                .context("Missing manual binding")?,
        ),
        target: Some(target),
        deadline_ms: window.deadline_ms,
        release: discovery.release,
        step,
    };
    Ok(prepared(&id, start.encode_to_vec()))
}
