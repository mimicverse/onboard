// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use std::time::Instant;

use anyhow::{Context, Result, ensure};
use onboard_realtime_wire::Motion;
use onboard_skill_execution_sdk::{
    execution::{Discover, Discovery, ExecutionQuery, Query, Start},
    wire::{Operation, Outcome},
};
use onboard_task_api::{
    client::{Client, ClientError},
    identity::{OperationKind, RequestId},
    task::{OrchestrationMode, TaskQuery, TaskRecord},
    value::{Scalar, Value},
    wire::FailureCode,
};
use onboard_task_query::project_response;
use prost::Message;
use serde::Deserialize;
use serde_json::json;

use super::{
    Action, Command, MotionActions, Velocity, VoiceRun, decode_exact, manual_execution, original,
    prepare_submission, prepared, simulation_not_ready,
};
use crate::{
    model::Model,
    motion_session::Owner,
    routes::task_response,
    server::{HttpResponse, Request, json_reply, problem},
    task_device::{exchange, manual_status, manual_walk},
};

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct WalkUpdate {
    mode: String,
    grant: String,
    device_generation: String,
    target: Velocity,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct ManualHandoff {
    skill: String,
    from_execution: String,
}

struct AuthorizedRun<'a> {
    id: RequestId,
    skill: String,
    token: Option<&'a str>,
    predecessor: Option<u64>,
    record: TaskRecord,
    method: &'a Action,
    initial: Value,
}

pub(super) struct StartContext<'a> {
    pub(super) task: &'a Client,
    pub(super) owner: &'a Owner,
    pub(super) simulation: Option<(&'a Model, Instant)>,
    pub(super) voice: Option<&'a VoiceRun<'a>>,
    pub(super) admission: Option<&'a crate::control::AdmissionGuard>,
}

struct HandoffOrigin<'a> {
    token: &'a str,
    parent: &'a RequestId,
    source: &'a str,
    from: u64,
}

impl MotionActions {
    pub(crate) fn hold_upright_on_idle(
        &self,
        task: &Client,
        original: &RequestId,
        skill: &str,
    ) -> crate::motion_session::HoldOutcome {
        use crate::motion_session::HoldOutcome;
        let record = match task.query_task(TaskQuery::Submission(original.clone())) {
            Ok(record) => record,
            Err(ClientError::Rejected(failure))
                if crate::motion_session::closed_without_admission(failure.code()) =>
            {
                return HoldOutcome::WithdrawOrFinish;
            }
            Err(_) => return HoldOutcome::Retry,
        };
        if record.state() != onboard_task_api::task::TaskState::Active {
            return HoldOutcome::WithdrawOrFinish;
        }
        let Some(method) = self.manual_method(skill) else {
            return HoldOutcome::WithdrawOrFinish;
        };
        let Some(step) = record.next_step else {
            return HoldOutcome::Retry;
        };
        if step == 0 && record.executions.is_empty() {
            return HoldOutcome::WithdrawOrFinish;
        }
        if step == 0 {
            return HoldOutcome::PendingConfirm;
        }
        let Some(&origin) = record.executions.first() else {
            return HoldOutcome::PendingConfirm;
        };
        match &method.command {
            Command::ManualTransition => {
                let status = match manual_status(task, origin) {
                    Ok(Some(status)) => status,
                    Ok(None) => return HoldOutcome::PendingConfirm,
                    Err(_) => return HoldOutcome::Retry,
                };
                if status.mode != method.control_mode {
                    return HoldOutcome::WithdrawOrFinish;
                }
                return match status.phase {
                    onboard_robot_control_sdk::ManualLocomotionPhase::Supporting
                        if status.powered_handoff_ready == Some(true) =>
                    {
                        HoldOutcome::ConfirmedHeld
                    }
                    onboard_robot_control_sdk::ManualLocomotionPhase::Supporting
                    | onboard_robot_control_sdk::ManualLocomotionPhase::Transitioning => {
                        HoldOutcome::PendingConfirm
                    }
                    _ => HoldOutcome::WithdrawOrFinish,
                };
            }
            Command::ManualWalk { .. } => {}
            _ => return HoldOutcome::WithdrawOrFinish,
        }
        let live = match manual_walk(task, origin) {
            Ok(Some(live)) => live,
            Ok(None) => return HoldOutcome::PendingConfirm,
            Err(_) => return HoldOutcome::Retry,
        };
        let zero = Velocity {
            forward_mm_per_s: 0,
            lateral_mm_per_s: 0,
            yaw_mrad_per_s: 0,
        };
        if let Some(outcome) = classify_walk_hold(&method.control_mode, &live, &zero) {
            return outcome;
        }
        let Some(receipt) = record.receipt.as_ref() else {
            return HoldOutcome::Retry;
        };
        let discovery = match exchange(
            task,
            Operation::Discover(Discover {
                task_id: receipt.task_id,
                release: receipt.release.clone(),
            }),
        ) {
            Ok(Outcome::Discovery(discovery)) if discovery.release == receipt.release => discovery,
            _ => return HoldOutcome::Retry,
        };
        let Ok(start) = prepare_start(
            discovery,
            original,
            receipt.task_id,
            step,
            method,
            zero.target(),
            None,
        ) else {
            return HoldOutcome::Retry;
        };
        match exchange(task, Operation::Start(start)) {
            // ExecutionReceipt only proves Task accepted the zero-velocity Start; do NOT report
            // ConfirmedHeld until Control adopts zero velocity and confirms fresh stopped feedback.
            Ok(Outcome::ExecutionReceipt(_)) => HoldOutcome::PendingConfirm,
            _ => HoldOutcome::Retry,
        }
    }

    fn manual_method(&self, selection: &str) -> Option<&Action> {
        self.selection(selection)
            .filter(|action| action.is_manual())
    }

    pub(super) fn handoff(
        &self,
        task: &Client,
        owner: &Owner,
        request: &Request,
        admission: Option<&crate::control::AdmissionGuard>,
    ) -> Result<HttpResponse> {
        let token = request.header("X-Motion-Session").unwrap_or_default();
        let Some((parent, source)) = owner.authorize(Some(token), false) else {
            return Ok(problem(409, "This tab no longer owns the current skill."));
        };
        let Some(from) = request
            .header("X-Motion-Predecessor")
            .and_then(|id| id.parse::<u64>().ok())
            .filter(|id| *id > 0)
        else {
            return Ok(problem(400, "The original execution is required."));
        };
        if request.path == "/api/motion/switch/adopt" {
            return self.adopt_handoff(task, owner, request, token, from, admission);
        }
        let origin = HandoffOrigin {
            token,
            parent: &parent,
            source: &source,
            from,
        };
        self.prepare_handoff(task, owner, request, &origin, admission)
    }

    fn adopt_handoff(
        &self,
        task: &Client,
        owner: &Owner,
        request: &Request,
        token: &str,
        from: u64,
        estop_admission: Option<&crate::control::AdmissionGuard>,
    ) -> Result<HttpResponse> {
        let Some(id) = decode_exact::<RequestId>(&request.body) else {
            return Ok(problem(400, "The prepared successor request is required."));
        };
        if owner.already_adopted(token, from, &id) {
            return Ok(json_reply(200, json!({"adopted": true})));
        }
        let Some((next, skill)) = owner.successor(token, from) else {
            return Ok(problem(409, "No matching skill switch is pending."));
        };
        if next != id {
            return Ok(problem(409, "The pending skill has changed."));
        }
        let record = match task.query_task(TaskQuery::Submission(id.clone())) {
            Ok(record) => record,
            Err(error) => return Ok(task_response(project_response(Err(error))?)),
        };
        let Some(execution) = manual_execution(&record) else {
            return Ok(json_reply(200, json!({"adopted": false})));
        };
        let action = self
            .manual_method(&skill)
            .context("Missing successor selection")?;
        let confirmation =
            crate::task_device::confirmed_adoption(task, from, execution, &action.control_mode)?;
        if estop_admission.is_some_and(|guard| guard.verify_still_open().is_err()) {
            return Ok(problem(
                423,
                "Emergency stop is latched. Clear E-Stop before starting or controlling motion.",
            ));
        }
        if confirmation && !owner.adopt_successor(token, &id) {
            return Ok(problem(409, "The motion session closed during the switch."));
        }
        Ok(json_reply(200, json!({"adopted": confirmation})))
    }

    fn prepare_handoff(
        &self,
        task: &Client,
        owner: &Owner,
        request: &Request,
        origin: &HandoffOrigin<'_>,
        estop_admission: Option<&crate::control::AdmissionGuard>,
    ) -> Result<HttpResponse> {
        let Some(action) = std::str::from_utf8(&request.body)
            .ok()
            .and_then(|name| self.manual_method(name))
        else {
            return Ok(problem(400, "Select a manual skill."));
        };
        if origin.source == action.selection_id
            || action.switch_feedback.is_none()
            || self
                .manual_method(origin.source)
                .is_none_or(|action| action.switch_feedback.is_none())
        {
            return Ok(problem(409, "These skills are unavailable for switching."));
        }
        let record = match task.query_task(TaskQuery::Submission(origin.parent.clone())) {
            Ok(record) => record,
            Err(error) => return Ok(task_response(project_response(Err(error))?)),
        };
        if manual_execution(&record) != Some(origin.from)
            || record.state() != onboard_task_api::task::TaskState::Active
        {
            return Ok(problem(409, "The original skill is no longer active."));
        }
        let admission = match task.preflight(0) {
            Ok(admission) => admission,
            Err(error) => return Ok(task_response(project_response(Err(error))?)),
        };
        let (next, bytes) = prepare_submission(action, admission, &self.config_sha256)?;
        let prepared = prepared(&next, bytes);
        if estop_admission.is_some_and(|guard| guard.verify_still_open().is_err()) {
            return Ok(problem(
                423,
                "Emergency stop is latched. Clear E-Stop before starting or controlling motion.",
            ));
        }
        let reserved = owner.reserve_successor(
            origin.token,
            origin.parent,
            origin.from,
            next,
            &action.selection_id,
            prepared,
        );
        #[cfg(test)]
        owner
            .emergency_stop()
            .fire_test_hook("motion_successor_after_reserve");
        if estop_admission.is_some_and(|guard| guard.verify_still_open().is_err()) {
            return Ok(problem(
                423,
                "Emergency stop is latched. Clear E-Stop before starting or controlling motion.",
            ));
        }
        Ok(match reserved {
            Some(value) => json_reply(200, value),
            None => problem(409, "Another switch is pending or the session has closed."),
        })
    }

    pub(crate) fn original_start(task: &Client, request: &Request) -> Result<HttpResponse> {
        let Some(id) =
            decode_exact::<RequestId>(&request.body).filter(|id| id.kind() == OperationKind::Start)
        else {
            return Ok(problem(400, "An original Start ID is required."));
        };
        let result = exchange(
            task,
            Operation::Query(Query {
                query: Some(ExecutionQuery::Request(id)),
            }),
        )
        .and_then(|outcome| {
            let Outcome::ExecutionRecord(record) = outcome else {
                return Err(ClientError::UnexpectedOutcome);
            };
            let state = format!("{:?}", record.state());
            Ok(record
                .receipt
                .map(|receipt| {
                    json!({
                        "execution_id": receipt.execution_id.to_string(),
                        "step": receipt.step,
                        "state": state,
                    })
                })
                .context("Missing execution receipt"))
        });
        Ok(task_response(project_response(result)?))
    }

    pub(super) fn start(&self, ctx: &StartContext<'_>, request: &Request) -> Result<HttpResponse> {
        let run = match self.authorize_manual_run(ctx.task, ctx.owner, request)? {
            Ok(run) => run,
            Err(response) => return Ok(response),
        };
        match request.path.as_str() {
            "/api/motion/start/prepare" => self.prepare_manual_start(ctx, &run, request),
            "/api/motion/start/submit" => self.submit_manual_start(ctx, &run, request),
            _ => Ok(problem(404, "Unknown manual run operation.")),
        }
    }

    fn authorize_manual_run<'a>(
        &'a self,
        task: &Client,
        owner: &Owner,
        request: &'a Request,
    ) -> Result<std::result::Result<AuthorizedRun<'a>, HttpResponse>> {
        let token = request.header("X-Motion-Session");
        let source = request.header("X-Motion-Predecessor");
        let predecessor = source
            .and_then(|id| id.parse::<u64>().ok())
            .filter(|id| *id > 0);
        let authorized = match (source, predecessor) {
            (Some(_), Some(from)) => owner.authorize_run(token, Some(from)),
            (None, None) => owner.authorize_run(token, None),
            _ => None,
        };
        let Some((id, skill)) = authorized else {
            return Ok(Err(problem(409, "This tab no longer owns the manual run.")));
        };
        let record = match task.query_task(TaskQuery::Submission(id.clone())) {
            Ok(record) => record,
            Err(error) => return Ok(Err(task_response(project_response(Err(error))?))),
        };
        let receipt = record
            .receipt
            .as_ref()
            .context("Missing original task receipt")?;
        let method = self
            .manual_method(&skill)
            .context("Missing manual method")?;
        ensure!(
            receipt.contract_id == method.method_id
                && method.matches_release(receipt.release.as_ref())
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
        Ok(Ok(AuthorizedRun {
            id,
            skill,
            token,
            predecessor,
            record,
            method,
            initial,
        }))
    }

    fn prepare_manual_start(
        &self,
        ctx: &StartContext<'_>,
        run: &AuthorizedRun<'_>,
        request: &Request,
    ) -> Result<HttpResponse> {
        let task = ctx.task;
        let voice = ctx.voice;
        if let Some(voice) = voice
            && !ctx
                .admission
                .is_some_and(|guard| voice.commands.verify_open_epoch(&voice.turn, guard.epoch()))
        {
            return Ok(problem(
                423,
                "Emergency stop is latched. Clear E-Stop before starting or controlling motion.",
            ));
        }
        let Some(step) = run.record.next_step else {
            return Ok(problem(409, "The original run is not accepting commands."));
        };
        let target = if step == 0 {
            match resolve_initial_target(run, request, voice.is_some()) {
                Ok(target) => target,
                Err(response) => return Ok(response),
            }
        } else {
            match resolve_walk_update_target(task, run, request, voice, ctx.admission)? {
                Ok(target) => target,
                Err(response) => return Ok(response),
            }
        };
        let receipt = run
            .record
            .receipt
            .as_ref()
            .context("Missing original task receipt")?;
        let release = receipt.release.clone();
        let discovery = match exchange(
            task,
            Operation::Discover(Discover {
                task_id: receipt.task_id,
                release: release.clone(),
            }),
        ) {
            Ok(Outcome::Discovery(discovery)) if discovery.release == release => discovery,
            Ok(_) => return Err(ClientError::UnexpectedOutcome.into()),
            Err(error) => return Ok(task_response(project_response(Err(error))?)),
        };
        let start = prepare_start(
            discovery,
            &run.id,
            receipt.task_id,
            step,
            run.method,
            target,
            run.predecessor,
        )?;
        let bytes = start.encode_to_vec();
        if let Some(voice) = voice {
            voice.commands.retain(&voice.turn, &bytes)?;
        }
        let original = start
            .request_id
            .as_ref()
            .context("Missing original Start ID")?;
        Ok(json_reply(200, prepared(original, bytes)))
    }

    fn submit_manual_start(
        &self,
        ctx: &StartContext<'_>,
        run: &AuthorizedRun<'_>,
        request: &Request,
    ) -> Result<HttpResponse> {
        if let Some(voice) = ctx.voice {
            if !ctx
                .admission
                .is_some_and(|guard| voice.commands.verify_open_epoch(&voice.turn, guard.epoch()))
            {
                return Ok(problem(
                    423,
                    "Emergency stop is latched. Clear E-Stop before starting or controlling motion.",
                ));
            }
            if voice.commands.retained(&voice.turn)?.as_deref() != Some(&request.body) {
                return Ok(problem(
                    409,
                    "The Start differs from the request prepared for this voice turn.",
                ));
            }
        }
        let Some(start) = decode_exact::<Start>(&request.body) else {
            return Ok(problem(400, "Invalid Start request."));
        };
        let receipt = run
            .record
            .receipt
            .as_ref()
            .context("Missing original task receipt")?;
        let target_matches = if start.step == 0 {
            start.target.as_ref() == Some(&run.initial)
        } else {
            matches!(run.method.command, Command::ManualWalk { .. })
                && start
                    .target
                    .as_ref()
                    .is_some_and(|target| matches!(target.scalar, Some(Scalar::WalkTarget(_))))
        };
        if start.task_id != receipt.task_id
            || start.handoff_from_execution_id != run.predecessor
            || (start.handoff_from_execution_id.is_some() && start.step != 0)
            || start.release != receipt.release
            || start.entry_id != run.method.entry_id
            || start.binding.as_ref().is_none_or(|binding| {
                binding.id != run.method.binding_id || binding.object != run.method.object
            })
            || !target_matches
            || !matches_start_id(&run.id, &start)
        {
            return Ok(problem(
                400,
                "The Start does not match this original run and skill.",
            ));
        }
        let current = ctx.owner.authorize_run(run.token, run.predecessor);
        if !current.is_some_and(|(current, _)| current == run.id) {
            return Ok(problem(409, "The original run closed before Start."));
        }
        #[cfg(test)]
        ctx.owner
            .emergency_stop()
            .fire_test_hook("motion_start_before_write");
        if ctx
            .admission
            .is_some_and(|guard| guard.verify_still_open().is_err())
        {
            return Ok(problem(
                423,
                "Emergency stop is latched. Clear E-Stop before starting or controlling motion.",
            ));
        }
        if let Some(rejection) = check_start_availability(ctx.task, run, &start, ctx.simulation)? {
            return Ok(rejection);
        }
        if ctx
            .admission
            .is_some_and(|guard| guard.verify_still_open().is_err())
        {
            return Ok(problem(
                423,
                "Emergency stop is latched. Clear E-Stop before starting or controlling motion.",
            ));
        }
        let operation = if run.predecessor.is_some() {
            Operation::StartSupportedHandoff(start)
        } else {
            Operation::Start(start)
        };
        let result = project_response(exchange(ctx.task, operation).and_then(
            |outcome| match outcome {
                Outcome::ExecutionReceipt(receipt) => Ok(Ok(json!({
                    "execution_id": receipt.execution_id.to_string(),
                    "step": receipt.step,
                }))),
                _ => Err(ClientError::UnexpectedOutcome),
            },
        ))?;
        Ok(task_response(result))
    }
}

fn resolve_initial_target(
    run: &AuthorizedRun<'_>,
    request: &Request,
    has_voice: bool,
) -> std::result::Result<Value, HttpResponse> {
    if has_voice {
        return Err(problem(
            409,
            "A voice speed command requires an active walk.",
        ));
    }
    let content = request.header("Content-Type");
    if content == Some("application/json") {
        let Ok(handoff) = serde_json::from_slice::<ManualHandoff>(&request.body) else {
            return Err(problem(
                400,
                "A skill switch requires its original execution.",
            ));
        };
        let Some(id) = handoff
            .from_execution
            .parse::<u64>()
            .ok()
            .filter(|id| *id > 0)
        else {
            return Err(problem(400, "Enter a positive original execution number."));
        };
        if handoff.skill != run.skill || run.predecessor != Some(id) {
            return Err(problem(400, "The selected successor skill has changed."));
        }
    } else if run.predecessor.is_some()
        || content != Some("text/plain")
        || request.body != run.skill.as_bytes()
    {
        return Err(problem(400, "Start the selected manual skill first."));
    }
    Ok(run.initial.clone())
}

fn resolve_walk_update_target(
    task: &Client,
    run: &AuthorizedRun<'_>,
    request: &Request,
    voice: Option<&VoiceRun>,
    admission: Option<&crate::control::AdmissionGuard>,
) -> Result<std::result::Result<Value, HttpResponse>> {
    if run.predecessor.is_some()
        || request.header("Content-Type") != Some("application/json")
        || !matches!(run.method.command, Command::ManualWalk { .. })
    {
        return Ok(Err(problem(
            409,
            "Only the active Walk accepts speed changes.",
        )));
    }
    let Ok(update) = serde_json::from_slice::<WalkUpdate>(&request.body) else {
        return Ok(Err(problem(400, "A typed Walk speed is required.")));
    };
    if let Some(voice) = voice {
        if let Some(bytes) = voice.commands.retained(&voice.turn)? {
            let Some(start) = decode_exact::<Start>(&bytes).filter(|start| {
                start.step > 0
                    && matches_start_id(&run.id, start)
                    && start.target.as_ref() == Some(&update.target.target())
            }) else {
                return Ok(Err(problem(
                    409,
                    "This voice turn already prepared another command.",
                )));
            };
            let original = start.request_id.context("Missing original Start ID")?;
            return Ok(Err(json_reply(200, prepared(&original, bytes))));
        }
        if !update.target.matches_voice(
            voice
                .resolve(&run.id, admission.map(|guard| guard.epoch()))?
                .as_ref(),
        ) {
            return Ok(Err(problem(
                409,
                "The requested speed differs from the voice turn or original run.",
            )));
        }
        if !voice.commands.has_capacity(voice.deadline)? {
            return Ok(Err(problem(
                503,
                "The retained Realtime request directory is full.",
            )));
        }
    }
    let origin = *run
        .record
        .executions
        .first()
        .context("Missing original manual execution")?;
    let Some(live) = manual_walk(task, origin)? else {
        return Ok(Err(problem(
            409,
            "The current Walk authority is unavailable.",
        )));
    };
    if update.mode != live.status.mode
        || update.mode != run.method.control_mode
        || update.grant != live.status.grant.to_string()
        || update.device_generation != live.status.device_generation.to_string()
    {
        return Ok(Err(problem(
            409,
            "The Walk authority changed before the speed request.",
        )));
    }
    if !live.permits(&update.target.walk_target()) {
        return Ok(Err(problem(
            400,
            "The speed is outside the installed Walk range.",
        )));
    }
    Ok(Ok(update.target.target()))
}

fn check_start_availability(
    task: &Client,
    run: &AuthorizedRun<'_>,
    start: &Start,
    simulation: Option<(&Model, Instant)>,
) -> Result<Option<HttpResponse>> {
    let unavailable = if start.step == 0 {
        (run.predecessor.is_none()
            && simulation.is_some_and(|(model, deadline)| !model.simulation_ready(deadline)))
        .then(simulation_not_ready)
    } else {
        let origin = *run
            .record
            .executions
            .first()
            .context("Missing original manual execution")?;
        let Some(Scalar::WalkTarget(speed)) = start
            .target
            .as_ref()
            .and_then(|target| target.scalar.as_ref())
        else {
            return Ok(Some(problem(400, "A typed Walk speed is required.")));
        };
        let permitted = manual_walk(task, origin)?
            .is_some_and(|walk| walk.status.mode == run.method.control_mode && walk.permits(speed));
        (!permitted).then(|| problem(409, "The original Walk cannot accept this speed."))
    };
    let Some(rejection) = unavailable else {
        return Ok(None);
    };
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
        Ok(Outcome::ExecutionRecord(_)) => Ok(None),
        Ok(_) => Err(ClientError::UnexpectedOutcome.into()),
        Err(ClientError::Rejected(failure))
            if matches!(
                failure.code(),
                FailureCode::NotAdmitted | FailureCode::PendingReconciliation
            ) =>
        {
            Ok(Some(rejection))
        }
        Err(error) => Ok(Some(task_response(project_response(Err(error))?))),
    }
}

impl Velocity {
    fn matches_voice(&self, motion: Option<&Motion>) -> bool {
        match motion {
            Some(Motion::SetVelocity { target }) => {
                self.forward_mm_per_s == target.forward_mm_per_s
                    && self.lateral_mm_per_s == target.lateral_mm_per_s
                    && self.yaw_mrad_per_s == target.yaw_mrad_per_s
            }
            Some(Motion::Stop) => {
                self.forward_mm_per_s == 0 && self.lateral_mm_per_s == 0 && self.yaw_mrad_per_s == 0
            }
            _ => false,
        }
    }
}

fn start_prefix(parent: &RequestId, step: u32) -> String {
    use sha2::{Digest, Sha256};
    // Keep the original Start ID within Task's 128-byte limit for every u32 step.
    let lineage = if parent.operation_id.len() > 64 {
        format!("{:x}", Sha256::digest(parent.encode_to_vec()))
    } else {
        parent.operation_id.clone()
    };
    format!("{lineage}-s{step}-")
}

fn matches_start_id(parent: &RequestId, start: &Start) -> bool {
    let prefix = start_prefix(parent, start.step);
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
    method: &Action,
    target: Value,
    predecessor: Option<u64>,
) -> Result<Start> {
    let [candidate] = discovery.entries.as_slice() else {
        anyhow::bail!("The selected skill must have exactly one eligible binding");
    };
    let entry = candidate
        .entry
        .as_ref()
        .and_then(|value| value.entry.as_ref())
        .context("Missing original manual entry")?;
    let binding = candidate
        .binding
        .clone()
        .context("Missing manual binding")?;
    ensure!(
        entry.id == method.entry_id
            && entry.contract_id == method.contract_id
            && binding.id == method.binding_id
            && binding.object == method.object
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
    id.operation_id = format!("{}{}", start_prefix(parent, step), id.operation_id);
    Ok(Start {
        handoff_from_execution_id: predecessor,
        task_id,
        request_id: Some(id),
        task_revision: discovery.task_revision,
        entry_id: entry.id.clone(),
        binding: Some(binding),
        target: Some(target),
        deadline_ms: window.deadline_ms,
        release: discovery.release,
        step,
    })
}

/// Returns `Some(outcome)` when hold state is already decided, or `None` when a zero-velocity
/// command should be dispatched.
fn classify_walk_hold(
    expected_mode: &str,
    live: &crate::task_device::ManualWalk,
    zero: &Velocity,
) -> Option<crate::motion_session::HoldOutcome> {
    use crate::motion_session::HoldOutcome;
    if live.status.mode != expected_mode {
        return Some(HoldOutcome::WithdrawOrFinish);
    }
    let adopted_zero = live.status.last_adoption.as_ref().is_some_and(|adoption| {
        adoption.transaction.generation == live.status.device_generation
            && adoption.commanded_velocity.is_some_and(|vel| {
                vel.forward_m_per_s == 0.0 && vel.lateral_m_per_s == 0.0 && vel.yaw_rad_per_s == 0.0
            })
    });
    let fresh_stopped = live.status.phase
        == onboard_robot_control_sdk::ManualLocomotionPhase::Supporting
        && live.status.powered_handoff_ready == Some(true);
    if adopted_zero && fresh_stopped {
        return Some(HoldOutcome::ConfirmedHeld);
    }
    if adopted_zero {
        return Some(HoldOutcome::PendingConfirm);
    }
    if !live.permits(&zero.walk_target()) {
        return Some(HoldOutcome::WithdrawOrFinish);
    }
    None
}

#[cfg(test)]
mod hold_tests {
    use super::*;
    use onboard_robot_control_sdk::{
        BodyVelocity, BootTime, DeviceTransaction, ManualLocomotionPhase, ManualLocomotionStatus,
        ManualMotionAdoption,
    };
    use onboard_skill_execution_sdk::execution::WalkControl;

    fn sample_walk(
        mode: &str,
        phase: ManualLocomotionPhase,
        powered_handoff_ready: Option<bool>,
        last_adoption: Option<ManualMotionAdoption>,
        forward_bounds: Vec<f64>,
    ) -> crate::task_device::ManualWalk {
        crate::task_device::ManualWalk::for_test(
            ManualLocomotionStatus {
                grant: 1,
                device_generation: 7,
                mode: mode.into(),
                phase,
                powered_handoff_ready,
                last_adoption,
                observed_at: BootTime {
                    boot: "boot-1".into(),
                    ns: 100,
                },
                authorized_until: BootTime {
                    boot: "boot-1".into(),
                    ns: 500,
                },
            },
            WalkControl {
                forward_m_per_s: forward_bounds,
                lateral_m_per_s: vec![-0.2, 0.2],
                yaw_rad_per_s: vec![-0.5, 0.5],
            },
        )
    }

    fn zero_vel() -> Velocity {
        Velocity {
            forward_mm_per_s: 0,
            lateral_mm_per_s: 0,
            yaw_mrad_per_s: 0,
        }
    }

    fn adoption(generation: u64, forward: f64) -> ManualMotionAdoption {
        ManualMotionAdoption {
            number: 2,
            transaction: DeviceTransaction {
                generation,
                request: 5,
            },
            adopted_at: BootTime {
                boot: "boot-1".into(),
                ns: 90,
            },
            commanded_velocity: Some(BodyVelocity {
                forward_m_per_s: forward,
                lateral_m_per_s: 0.0,
                yaw_rad_per_s: 0.0,
            }),
        }
    }

    #[test]
    fn hold_rejects_mode_mismatch_and_unpermitted_zero_velocity() {
        use crate::motion_session::HoldOutcome;
        let mismatch = sample_walk(
            "quadrupedal_walk",
            ManualLocomotionPhase::Supporting,
            Some(true),
            Some(adoption(7, 0.0)),
            vec![-0.5, 0.5],
        );
        assert_eq!(
            classify_walk_hold("bipedal_walk", &mismatch, &zero_vel()),
            Some(HoldOutcome::WithdrawOrFinish)
        );

        let zero_disallowed = sample_walk(
            "bipedal_walk",
            ManualLocomotionPhase::Walking,
            Some(false),
            Some(adoption(7, 0.2)),
            vec![0.1, 0.5],
        );
        assert_eq!(
            classify_walk_hold("bipedal_walk", &zero_disallowed, &zero_vel()),
            Some(HoldOutcome::WithdrawOrFinish)
        );
    }

    #[test]
    fn hold_requires_same_generation_zero_adoption_and_fresh_stopped_feedback() {
        use crate::motion_session::HoldOutcome;
        // Non-zero velocity with zero permitted must submit zero velocity (never report Held).
        let moving = sample_walk(
            "bipedal_walk",
            ManualLocomotionPhase::Walking,
            Some(false),
            Some(adoption(7, 0.2)),
            vec![-0.5, 0.5],
        );
        assert_eq!(
            classify_walk_hold("bipedal_walk", &moving, &zero_vel()),
            None
        );

        // Zero velocity adopted on wrong generation is NOT confirmed.
        let wrong_gen = sample_walk(
            "bipedal_walk",
            ManualLocomotionPhase::Supporting,
            Some(true),
            Some(adoption(6, 0.0)),
            vec![-0.5, 0.5],
        );
        assert_eq!(
            classify_walk_hold("bipedal_walk", &wrong_gen, &zero_vel()),
            None
        );

        // Zero velocity adopted on same generation but still Walking / not stopped -> PendingConfirm.
        let decelerating = sample_walk(
            "bipedal_walk",
            ManualLocomotionPhase::Walking,
            Some(false),
            Some(adoption(7, 0.0)),
            vec![-0.5, 0.5],
        );
        assert_eq!(
            classify_walk_hold("bipedal_walk", &decelerating, &zero_vel()),
            Some(HoldOutcome::PendingConfirm)
        );

        // Supporting without fresh stopped proof -> PendingConfirm.
        let stale = sample_walk(
            "bipedal_walk",
            ManualLocomotionPhase::Supporting,
            Some(false),
            Some(adoption(7, 0.0)),
            vec![-0.5, 0.5],
        );
        assert_eq!(
            classify_walk_hold("bipedal_walk", &stale, &zero_vel()),
            Some(HoldOutcome::PendingConfirm)
        );

        // Same-generation zero adoption + Supporting + fresh stopped feedback -> ConfirmedHeld.
        let confirmed = sample_walk(
            "bipedal_walk",
            ManualLocomotionPhase::Supporting,
            Some(true),
            Some(adoption(7, 0.0)),
            vec![-0.5, 0.5],
        );
        assert_eq!(
            classify_walk_hold("bipedal_walk", &confirmed, &zero_vel()),
            Some(HoldOutcome::ConfirmedHeld)
        );
    }
}
