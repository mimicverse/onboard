// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

mod manual;

use std::{collections::BTreeMap, fs, path::Path, str, time::Instant};

use crate::motion_session::Owner;
use anyhow::{Context, Result, anyhow, ensure};
use onboard_realtime_wire::{
    Motion, SelectedMotion, SkillContext, SkillDescription, SkillOperation, Ticket,
};
use onboard_task_api::{
    client::{Client, ClientError, SubmissionWithdrawal},
    identity::{AdmissionWindow, OperationKind, ReleaseRef, RequestId},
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
    model::Model,
    realtime::{SkillCommands, Turn},
    server::{HttpResponse, Request, json_reply, problem},
};

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Action {
    goal: String,
    display_name: Option<String>,
    object: String,
    contract_id: String,
    #[serde(rename = "id")]
    selection_id: String,
    method_id: String,
    entry_id: String,
    control_mode: String,
    binding_id: String,
    library_sha256: String,
    warning: Option<String>,
    maturity: Option<String>,
    method_version: String,
    command: Command,
    #[serde(default)]
    reset_pose_sha256: Option<String>,
    #[serde(default)]
    assistant: Option<Json>,
    #[serde(default)]
    switch_feedback: Option<SwitchFeedback>,
}

#[derive(Deserialize, Serialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
enum Command {
    Walk { targets: Vec<Velocity> },
    Transition,
    ManualWalk { target: Velocity },
    ManualTransition,
}

#[derive(Deserialize, Serialize)]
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

#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
struct SwitchFeedback {
    joints: Vec<String>,
    stopped_velocity_rad_per_s: f64,
    window_ns: u64,
}

#[derive(Serialize)]
struct ActionProjection<'a> {
    id: &'a str,
    method_id: &'a str,
    entry_id: &'a str,
    contract_id: &'a str,
    binding_id: &'a str,
    library_sha256: &'a str,
    control_mode: &'a str,
    #[serde(skip_serializing_if = "Option::is_none")]
    warning: Option<&'a str>,
    #[serde(skip_serializing_if = "Option::is_none")]
    maturity: Option<&'a str>,
    operations: Vec<SkillOperation>,
    command: &'a Command,
    name: &'a str,
    object: &'a str,
    method_version: &'a str,
    #[serde(skip_serializing_if = "Option::is_none")]
    switch_feedback: Option<&'a SwitchFeedback>,
    #[serde(skip_serializing_if = "Option::is_none")]
    reset_pose_sha256: Option<&'a str>,
}

pub(super) struct MotionActions {
    actions: Vec<Action>,
    by_selection: BTreeMap<String, usize>,
    by_method: BTreeMap<String, BTreeMap<String, usize>>,
    simulation_reset: bool,
    pub(super) config_sha256: String,
}

impl MotionActions {
    pub(super) fn open(path: &Path, simulation_reset: bool) -> Result<Self> {
        let resolved = crate::args::resolve_file_asset_path(path, "Motion action profile")?;
        let bytes = fs::read(&resolved)
            .with_context(|| format!("Read motion actions {}", path.display()))?;
        let actions: Vec<Action> =
            serde_json::from_slice(&bytes).context("Parse motion actions")?;
        let mut by_selection = BTreeMap::new();
        let mut by_method = BTreeMap::new();
        for (index, action) in actions.iter().enumerate() {
            action.validate_identity()?;
            let versions = by_method
                .entry(action.method_id.clone())
                .or_insert_with(BTreeMap::new);
            ensure!(
                by_selection
                    .insert(action.selection_id.clone(), index)
                    .is_none()
                    && versions
                        .insert(action.method_version.clone(), index)
                        .is_none(),
                "Motion actions require a unique selection and method version"
            );
        }
        let first = actions.first().context("No configured motion actions")?;
        ensure!(
            actions
                .iter()
                .all(|action| action.library_sha256 == first.library_sha256),
            "Motion actions must describe the same installed Skill Library"
        );
        Ok(Self {
            actions,
            by_selection,
            by_method,
            simulation_reset,
            config_sha256: format!("{:x}", Sha256::digest(&bytes)),
        })
    }

    pub(super) fn voice_skills(
        &self,
        descriptions: Option<&Path>,
    ) -> Result<BTreeMap<String, SkillDescription>> {
        #[derive(Deserialize)]
        #[serde(deny_unknown_fields)]
        struct Description {
            #[serde(rename = "id")]
            selection_id: String,
            method_version: String,
            description: SkillContext,
        }
        let descriptions = descriptions
            .map(|path| -> Result<BTreeMap<String, Description>> {
                let resolved =
                    crate::args::resolve_file_asset_path(path, "Assistant descriptions")?;
                let bytes = fs::read(&resolved).context("Read Assistant skill descriptions")?;
                let entries: Vec<Description> = serde_json::from_slice(&bytes)?;
                let mut by_selection = BTreeMap::new();
                for entry in entries {
                    ensure!(
                        self.selection(&entry.selection_id).is_some(),
                        "Unknown Assistant skill selection"
                    );
                    ensure!(
                        by_selection
                            .insert(entry.selection_id.clone(), entry)
                            .is_none(),
                        "Duplicate Assistant skill description"
                    );
                }
                Ok(by_selection)
            })
            .transpose()?;
        let skills = self
            .actions
            .iter()
            .filter(|action| {
                descriptions
                    .as_ref()
                    .is_none_or(|entries| entries.contains_key(&action.selection_id))
            })
            .map(|action| {
                let contract = match &descriptions {
                    Some(entries) => {
                        let entry = entries
                            .get(&action.selection_id)
                            .context("Missing Assistant description for a configured action")?;
                        ensure!(
                            action.assistant.is_none()
                                && action.method_version == entry.method_version,
                            "Assistant description differs from the configured action"
                        );
                        Some(entry.description.clone())
                    }
                    None => action
                        .assistant
                        .as_ref()
                        .map(SkillContext::deserialize)
                        .transpose()
                        .context("Parse Assistant skill description")?,
                };
                let name = action.name();
                let name = if name.len() <= onboard_realtime_wire::SKILL_NAME_LIMIT
                    && !name.chars().any(char::is_control)
                {
                    name.to_owned()
                } else {
                    String::new()
                };
                let kind = match action.command {
                    Command::Walk { .. } | Command::ManualWalk { .. } => "walk",
                    Command::Transition | Command::ManualTransition => "transition",
                };
                Ok((
                    action.selection_id.clone(),
                    SkillDescription {
                        name,
                        kind: kind.into(),
                        method_version: action.method_version.clone(),
                        operations: action.operations(false),
                        warning: action.warning.clone(),
                        contract,
                    },
                ))
            })
            .collect::<Result<_>>()?;
        ensure!(
            onboard_realtime_wire::valid_skill_descriptions(&skills),
            "Invalid configured Realtime skills"
        );
        Ok(skills)
    }

    fn selection(&self, id: &str) -> Option<&Action> {
        self.by_selection.get(id).map(|&index| &self.actions[index])
    }

    fn action_for_submission(&self, submission: &SubmitTask) -> Option<&Action> {
        let versions = self.by_method.get(&submission.contract_id)?;
        let index = versions.get(submission.method_version.as_deref()?)?;
        let action = &self.actions[*index];
        action
            .matches_release(submission.release.as_ref())
            .then_some(action)
    }

    pub(super) fn accepts_catalog(&self, request: &Request) -> bool {
        request
            .header("X-Motion-Catalog")
            .is_some_and(|revision| revision == self.config_sha256)
    }

    fn current_submission(&self, id: &RequestId, commands: Option<&SkillCommands>) -> bool {
        id.operation_id
            .split_once('-')
            .is_some_and(|(revision, _)| {
                revision == self.config_sha256
                    || commands.is_some_and(|commands| revision == commands.voice_revision)
            })
    }

    pub(super) fn reset_target(
        &self,
        skill: &str,
    ) -> Option<onboard_robot_control_sdk::SimulationResetTarget> {
        let action = self.selection(skill)?;
        Some(onboard_robot_control_sdk::SimulationResetTarget {
            mode: action.control_mode.clone(),
            pose_sha256: action.reset_pose_sha256.clone()?,
        })
    }

    pub(super) fn has_managed_motion(&self) -> bool {
        self.actions.iter().any(Action::is_manual)
    }

    pub(super) fn projection(&self) -> MotionProjection<'_> {
        MotionProjection {
            config_sha256: &self.config_sha256,
            manual_actions: self
                .actions
                .iter()
                .filter(|action| action.is_manual())
                .map(|action| action.selection_id.as_str())
                .collect(),
            actions: self
                .actions
                .iter()
                .map(|action| ActionProjection {
                    id: &action.selection_id,
                    method_id: &action.method_id,
                    entry_id: &action.entry_id,
                    contract_id: &action.contract_id,
                    binding_id: &action.binding_id,
                    library_sha256: &action.library_sha256,
                    control_mode: &action.control_mode,
                    warning: action.warning.as_deref(),
                    maturity: action.maturity.as_deref(),
                    operations: action.operations(self.simulation_reset),
                    command: &action.command,
                    name: action.name(),
                    object: &action.object,
                    method_version: &action.method_version,
                    switch_feedback: action.switch_feedback.as_ref(),
                    reset_pose_sha256: action.reset_pose_sha256.as_deref(),
                })
                .collect(),
        }
    }

    pub(super) fn handle(
        &self,
        ctx: &MotionContext<'_>,
        request: &Request,
    ) -> Result<HttpResponse> {
        let selecting = matches!(
            request.path.as_str(),
            "/api/motion/switch/prepare" | "/api/motion/start/prepare"
        ) || (request.path == "/api/motion/prepare"
            && request.header("Content-Type") == Some("text/plain"));
        if selecting && !self.accepts_catalog(request) {
            return Ok(problem(
                409,
                "The skill catalog has changed. Reload before selecting a skill.",
            ));
        }
        let voice = match parse_voice_run(request, ctx.commands, ctx.deadline) {
            Ok(voice) => voice,
            Err(response) => return Ok(response),
        };
        if request.path.starts_with("/api/motion/switch/") {
            let Some(owner) = ctx.owner else {
                return Ok(problem(404, "Skill switching is unavailable."));
            };
            return self.handoff(ctx.task, owner, request, ctx.admission);
        }
        if request.path.starts_with("/api/motion/start/") {
            let Some(owner) = ctx.owner else {
                return Ok(problem(404, "Continuous locomotion is unavailable."));
            };
            return self.start(
                &manual::StartContext {
                    task: ctx.task,
                    owner,
                    simulation: ctx.simulation.map(|model| (model, ctx.deadline)),
                    voice: voice.as_ref(),
                    admission: ctx.admission,
                },
                request,
            );
        }
        if let Some(execution) = request.path.strip_prefix("/api/motion/recover-handback/") {
            return handle_recover_handback(ctx.task, request, execution);
        }
        match (request.path.as_str(), request.header("Content-Type")) {
            ("/api/motion/prepare", Some("text/plain")) => {
                let Ok(skill) = str::from_utf8(&request.body) else {
                    return Ok(problem(400, "Select a configured motion action."));
                };
                self.prepare(ctx.task, skill, ctx.owner, None)
            }
            ("/api/motion/prepare", Some("application/json")) => self.prepare_realtime(
                ctx.task,
                &request.body,
                ctx.deadline,
                ctx.commands,
                ctx.owner,
                ctx.admission,
            ),
            ("/api/motion/submit", Some("application/octet-stream")) => self.handle_submit(
                &SubmitContext {
                    task: ctx.task,
                    deadline: ctx.deadline,
                    commands: ctx.commands,
                    owner: ctx.owner,
                    simulation: ctx.simulation,
                    voice: voice.as_ref(),
                    admission: ctx.admission,
                    emergency_stop: ctx.emergency_stop,
                },
                request,
            ),
            ("/api/motion/cancel" | "/api/motion/withdraw", Some("application/octet-stream")) => {
                handle_cancel_or_withdraw(
                    ctx.task,
                    request,
                    ctx.owner,
                    voice.as_ref(),
                    ctx.emergency_stop,
                )
            }
            _ => Ok(problem(404, "This task action is unavailable.")),
        }
    }

    fn handle_submit(&self, ctx: &SubmitContext<'_>, request: &Request) -> Result<HttpResponse> {
        let Some(submission) = decode_exact::<SubmitTask>(&request.body) else {
            return Ok(problem(400, "Invalid task submission."));
        };
        let Some(id) = submission.request_id.as_ref() else {
            return Ok(problem(400, "An original submission ID is required."));
        };
        if !self.current_submission(id, ctx.commands) {
            // A previous deployment can only look up its exact original.
            return project_response(ctx.task.query_task(TaskQuery::Submission(id.clone())).map(
                |record| {
                    record
                        .receipt
                        .context("Missing original receipt")
                        .map(project_receipt)
                },
            ))
            .map(crate::routes::task_response);
        }
        if id.operation_id.starts_with('v') || ctx.voice.is_some() {
            let Some(voice) = ctx.voice else {
                return Ok(problem(403, "The original voice turn is required."));
            };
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
                return Ok(problem(409, "The submission differs from this voice turn."));
            }
        }
        let Some(action) = self.action_for_submission(&submission) else {
            return Ok(problem(400, "Select a configured motion action."));
        };
        let predecessor = request.header("X-Motion-Predecessor");
        let driver = if action.is_manual() {
            let token = request.header("X-Motion-Session");
            let parsed_predecessor = predecessor.map(|number| number.parse::<u64>().ok());
            let authorized = ctx.owner.and_then(|owner| match parsed_predecessor {
                Some(Some(from)) => owner.authorize_run(token, Some(from)),
                Some(None) => None,
                None => owner.authorize_run(token, None),
            });
            if !authorized.is_some_and(|(id, skill)| {
                Some(&id) == submission.request_id.as_ref() && skill == action.selection_id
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
        if !(action.is_manual() && predecessor.is_some())
            && ctx
                .simulation
                .is_some_and(|model| !model.simulation_ready(ctx.deadline))
        {
            match ctx.task.query_task(TaskQuery::Submission(id.clone())) {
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
        #[cfg(test)]
        if let Some(owner) = ctx.owner {
            owner
                .emergency_stop()
                .fire_test_hook("motion_submit_before_write");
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
        let tracked_id = if driver == OrchestrationMode::ExecutorDriven {
            if let Some(guard) = ctx.admission {
                let id_clone = id.clone();
                let tracked = match ctx
                    .emergency_stop
                    .track_finite_submission(guard.epoch(), id_clone.clone())
                {
                    Ok(false) => {
                        // Reclaim naturally finished & device-settled finite tasks before rejecting.
                        reclaim_settled_finite_submissions(ctx.emergency_stop, ctx.task);
                        ctx.emergency_stop
                            .track_finite_submission(guard.epoch(), id_clone.clone())
                    }
                    other => other,
                };
                match tracked {
                    Ok(true) => Some(id_clone),
                    Ok(false) => {
                        return Ok(problem(
                            503,
                            "Too many active finite tasks are pending completion.",
                        ));
                    }
                    Err(_) => {
                        return Ok(problem(
                            423,
                            "Emergency stop is latched. Clear E-Stop before starting or controlling motion.",
                        ));
                    }
                }
            } else {
                None
            }
        } else {
            None
        };
        let submit_result = ctx.task.submit_task(submission);
        if let Some(tracked) = &tracked_id {
            match &submit_result {
                Ok(receipt) => {
                    ctx.emergency_stop
                        .bind_finite_task_id(tracked, receipt.task_id);
                }
                Err(ClientError::Rejected(failure))
                    if submission_never_admitted(failure.code()) =>
                {
                    ctx.emergency_stop.untrack_finite_submission(tracked);
                }
                _ => {}
            }
        }
        project_response(submit_result.map(|receipt| Ok(project_receipt(receipt))))
            .map(crate::routes::task_response)
    }

    fn prepare(
        &self,
        task: &Client,
        skill: &str,
        owner: Option<&Owner>,
        voice: Option<(&SkillCommands, &Turn)>,
    ) -> Result<HttpResponse> {
        let Some(action) = self.selection(skill) else {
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
        let response = project_response(task.preflight(0).map(|admission| {
            let revision = voice.map_or(self.config_sha256.as_str(), |(commands, _)| {
                commands.voice_revision.as_str()
            });
            let (id, bytes) = prepare_submission(action, admission, revision)?;
            if let Some((commands, turn)) = voice {
                commands.retain(turn, &bytes)?;
            }
            let mut value = prepared(&id, bytes);
            if let Some(owner) = owner {
                let (token, interval) = owner
                    .open(id, &action.selection_id)?
                    .context("A motion session is still active or settling")?;
                value["session"] = json!(token);
                value["heartbeat_ms"] = json!(interval);
                value["manual"] = json!(true);
                value["skill"] = json!(action.selection_id);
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
        commands: Option<&SkillCommands>,
        owner: Option<&Owner>,
        admission: Option<&crate::control::AdmissionGuard>,
    ) -> Result<HttpResponse> {
        let Some(realtime) = commands else {
            return Ok(problem(
                404,
                "Voice skill commands are unavailable in this console.",
            ));
        };
        let Ok(turn) = serde_json::from_slice::<Turn>(bytes) else {
            return Ok(problem(400, "A Realtime turn handle is required."));
        };
        if !turn.recovery_only
            && !admission.is_some_and(|guard| realtime.verify_open_epoch(&turn, guard.epoch()))
        {
            return Ok(problem(
                423,
                "Emergency stop is latched. Clear E-Stop before starting or controlling motion.",
            ));
        }
        if let Some(bytes) = realtime.retained(&turn)? {
            let Some(submission) = decode_exact::<SubmitTask>(&bytes) else {
                return Ok(problem(
                    409,
                    "This voice turn already prepared another operation.",
                ));
            };
            let id = submission
                .request_id
                .as_ref()
                .context("Retained Realtime request has no original identity")?;
            let mut value = prepared(id, bytes);
            if submission.orchestration_mode() == OrchestrationMode::ApplicationDriven {
                value["manual"] = json!(true);
                if self.current_submission(id, Some(realtime))
                    && let Some(action) = self.action_for_submission(&submission)
                {
                    value["skill"] = json!(action.selection_id);
                    if let Some((token, interval)) = owner.and_then(|owner| owner.resume(id)) {
                        value["session"] = json!(token);
                        value["heartbeat_ms"] = json!(interval);
                    }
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
        let skill = match realtime.resolve(&turn, admission.map(|guard| guard.epoch()), deadline) {
            Ok(Some(SelectedMotion {
                motion: Motion::Start { skill_id },
                ..
            })) => skill_id,
            Ok(_) => {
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
        self.prepare(task, &skill, owner, Some((realtime, &turn)))
    }
}

pub(super) struct MotionContext<'a> {
    pub(super) task: &'a Client,
    pub(super) deadline: Instant,
    pub(super) commands: Option<&'a SkillCommands>,
    pub(super) owner: Option<&'a Owner>,
    pub(super) simulation: Option<&'a Model>,
    pub(super) admission: Option<&'a crate::control::AdmissionGuard>,
    pub(super) emergency_stop: &'a crate::control::EmergencyStop,
}

struct SubmitContext<'a> {
    task: &'a Client,
    deadline: Instant,
    commands: Option<&'a SkillCommands>,
    owner: Option<&'a Owner>,
    simulation: Option<&'a Model>,
    voice: Option<&'a VoiceRun<'a>>,
    admission: Option<&'a crate::control::AdmissionGuard>,
    emergency_stop: &'a crate::control::EmergencyStop,
}

struct VoiceRun<'a> {
    commands: &'a SkillCommands,
    turn: Turn,
    deadline: Instant,
}

fn parse_voice_run<'a>(
    request: &Request,
    commands: Option<&'a SkillCommands>,
    deadline: Instant,
) -> std::result::Result<Option<VoiceRun<'a>>, HttpResponse> {
    let Some(ticket) = request.header("X-Voice-Turn") else {
        return Ok(None);
    };
    if !matches!(
        request.path.as_str(),
        "/api/motion/start/prepare"
            | "/api/motion/start/submit"
            | "/api/motion/cancel"
            | "/api/motion/submit"
    ) {
        return Err(problem(
            400,
            "This operation does not accept a voice command.",
        ));
    }
    let (Some(commands), Ok(ticket)) = (commands, Ticket::try_from(ticket.to_owned())) else {
        let response = problem(
            403,
            "A configured Voice command and valid turn are required.",
        );
        return Err(if request.path == "/api/motion/cancel" {
            response.with_header("X-Voice-Cancel", "rejected")
        } else {
            response
        });
    };
    Ok(Some(VoiceRun {
        commands,
        turn: Turn {
            turn: ticket,
            recovery_only: false,
        },
        deadline,
    }))
}

fn handle_recover_handback(
    task: &Client,
    request: &Request,
    execution: &str,
) -> Result<HttpResponse> {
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
    crate::task_device::recover(task, execution, after_cancel_release)
        .map(crate::routes::task_response)
}

fn handle_cancel_or_withdraw(
    task: &Client,
    request: &Request,
    owner: Option<&Owner>,
    voice: Option<&VoiceRun<'_>>,
    emergency_stop: &crate::control::EmergencyStop,
) -> Result<HttpResponse> {
    let Some(submission) = decode_exact::<RequestId>(&request.body)
        .filter(|id| id.kind() == OperationKind::SubmitTask)
    else {
        let response = problem(400, "An original task submission ID is required.");
        return Ok(if voice.is_some() {
            response.with_header("X-Voice-Cancel", "rejected")
        } else {
            response
        });
    };
    if let Some(voice) = voice
        && !matches!(voice.resolve(&submission, None)?, Some(Motion::Cancel))
    {
        return Ok(
            problem(409, "The voice turn did not cancel this original run.")
                .with_header("X-Voice-Cancel", "rejected"),
        );
    }
    let explicit = request.path == "/api/motion/cancel";
    let result = withdraw_original(task, owner, &submission, explicit, Some(emergency_stop));
    if voice.is_some() {
        let response = result.unwrap_or_else(|error| {
            eprintln!("Voice cancellation task request: {error:#}");
            problem(503, "Task Runtime is unavailable.")
        });
        return Ok(response.with_header("X-Voice-Cancel", "accepted"));
    }
    result
}

impl VoiceRun<'_> {
    fn resolve(
        &self,
        parent: &RequestId,
        expected_open_epoch: Option<u64>,
    ) -> Result<Option<Motion>> {
        let expected = format!("{:x}", Sha256::digest(parent.encode_to_vec()));
        Ok(self
            .commands
            .resolve(&self.turn, expected_open_epoch, self.deadline)?
            .filter(|selected| selected.run_request_sha256.as_ref() == Some(&expected))
            .map(|selected| selected.motion))
    }
}

fn prepare_submission(
    action: &Action,
    admission: onboard_task_api::task::TaskAdmission,
    revision: &str,
) -> Result<(RequestId, Vec<u8>)> {
    let mut id = original(admission.principal, admission.window)?;
    id.operation_id = format!("{revision}-{}", id.operation_id);
    let release = admission
        .release
        .context("Task preflight reply has no release")?;
    ensure!(
        action.matches_release(Some(&release)),
        "Task service uses a different Skill Library"
    );
    let submission = SubmitTask {
        request_id: Some(id.clone()),
        release: Some(release),
        goal: action.goal.clone(),
        object: action.object.clone(),
        contract_id: action.method_id.clone(),
        orchestration_mode: if action.is_manual() {
            OrchestrationMode::ApplicationDriven
        } else {
            OrchestrationMode::ExecutorDriven
        } as i32,
        guarantee: Guarantee::BestEffort as i32,
        method_version: Some(action.method_version.clone()),
        targets: action.command.targets(),
    };
    let bytes = submission.encode_to_vec();
    Ok((id, bytes))
}

/// Failure codes returned by `SubmitTask`, `WithdrawSubmission`, or `QueryTask(Submission)`
/// that authoritatively prove the submission never created a task or device grant.
///
/// `FailureCode::Forbidden` is intentionally EXCLUDED: Skill Runtime returns `Forbidden`
/// (`undisclosed()`) when a prior task still holds an active device obligation whose details
/// are not visible to the current access scope, so `Forbidden` never proves settlement.
pub(crate) fn submission_never_admitted(code: FailureCode) -> bool {
    matches!(
        code,
        FailureCode::NotAdmitted
            | FailureCode::InvalidRequest
            | FailureCode::ReleaseMismatch
            | FailureCode::CapacityUnavailable
            | FailureCode::Cancelled
            | FailureCode::BindingMismatch
            | FailureCode::Configuration
    )
}

/// Single authoritative settlement predicate shared across both finite (`ExecutorDriven`)
/// and manual (`ApplicationDriven`) submissions on `WithdrawSubmission` or `QueryTask(Submission)`.
///
/// (`Expired` is returned by Skill Runtime only after `query_until_ms` AND only when
/// `request_has_device_obligation` is false; `Forbidden` is never treated as settled.)
pub(crate) fn submission_settled_without_task(code: FailureCode) -> bool {
    submission_never_admitted(code) || code == FailureCode::Expired
}

pub(crate) fn reconcile_finite_submission(
    emergency_stop: &crate::control::EmergencyStop,
    task: &Client,
    id: &RequestId,
) -> bool {
    if !emergency_stop.is_tracking_finite_submission(id) {
        return false;
    }
    let settled = match task.query_task(TaskQuery::Submission(id.clone())) {
        Ok(record) => {
            if let Some(receipt) = &record.receipt {
                emergency_stop.bind_finite_task_id(id, receipt.task_id);
            }
            matches!(
                crate::task_device::is_record_settled(task, record),
                Ok(true)
            )
        }
        Err(ClientError::Rejected(failure)) if submission_settled_without_task(failure.code()) => {
            true
        }
        Err(_) => false,
    };
    if settled {
        emergency_stop.untrack_finite_submission(id);
    }
    settled
}

pub(crate) fn reclaim_settled_finite_submissions(
    emergency_stop: &crate::control::EmergencyStop,
    task: &Client,
) -> usize {
    let mut reclaimed = 0;
    for id in emergency_stop.snapshot_finite_submissions() {
        if reconcile_finite_submission(emergency_stop, task, &id) {
            reclaimed += 1;
        }
    }
    reclaimed
}

fn manual_execution(record: &TaskRecord) -> Option<u64> {
    let receipt = record.receipt.as_ref()?;
    if receipt.orchestration_mode() != OrchestrationMode::ApplicationDriven {
        return None;
    }
    record.executions.first().copied()
}

fn withdraw_original(
    task: &Client,
    owner: Option<&Owner>,
    original: &RequestId,
    explicit: bool,
    emergency_stop: Option<&crate::control::EmergencyStop>,
) -> Result<HttpResponse> {
    if let Some(owner) = owner {
        owner.begin_withdrawal(original);
    }
    if explicit
        && let Ok(record) = task.query_task(TaskQuery::Submission(original.clone()))
        && let Some(execution) = manual_execution(&record)
    {
        return cancel_original(task, owner, original, execution);
    }
    let result = task.withdraw_submission(original.clone());
    if let Some(owner) = owner {
        owner.observe_withdrawal(original, &result);
    }
    if let Some(estop) = emergency_stop {
        match &result {
            Ok(SubmissionWithdrawal::PreventedAdmission) => {
                estop.untrack_finite_submission(original);
            }
            Ok(SubmissionWithdrawal::Task(record))
                if matches!(
                    crate::task_device::is_record_settled(task, (**record).clone()),
                    Ok(true)
                ) =>
            {
                estop.untrack_finite_submission(original);
            }
            _ => {}
        }
    }
    // A Start can be admitted between the original lookup and withdrawal.
    if explicit
        && let Ok(SubmissionWithdrawal::Task(record)) = &result
        && let Some(execution) = manual_execution(record)
    {
        return cancel_original(task, owner, original, execution);
    }
    project_response(result.map(|outcome| match outcome {
        SubmissionWithdrawal::PreventedAdmission => {
            Ok(json!({ "disposition": "PreventedAdmission" }))
        }
        SubmissionWithdrawal::Task(record) => project_record(*record),
    }))
    .map(crate::routes::task_response)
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

fn is_sha256(value: &str) -> bool {
    value.len() == 64
        && value
            .bytes()
            .all(|b| b.is_ascii_digit() || (b'a'..=b'f').contains(&b))
}

impl Action {
    fn name(&self) -> &str {
        self.display_name.as_deref().unwrap_or(&self.goal)
    }

    fn validate_identity(&self) -> Result<()> {
        let explicit = [
            &self.selection_id,
            &self.method_id,
            &self.entry_id,
            &self.control_mode,
        ];
        ensure!(
            [
                &self.goal,
                &self.object,
                &self.contract_id,
                &self.method_version
            ]
            .iter()
            .all(|field| !field.trim().is_empty())
                && !matches!(&self.command, Command::Walk { targets } if targets.is_empty())
                && self
                    .display_name
                    .as_ref()
                    .is_none_or(|name| !name.trim().is_empty())
                && self.reset_pose_sha256.as_deref().is_none_or(is_sha256)
                && self
                    .warning
                    .as_ref()
                    .is_none_or(|text| !text.trim().is_empty())
                && self
                    .maturity
                    .as_ref()
                    .is_none_or(|text| !text.trim().is_empty()),
            "Invalid motion action, command, reset digest or display metadata"
        );
        ensure!(
            explicit.iter().all(|field| !field.trim().is_empty())
                && !self.binding_id.trim().is_empty()
                && is_sha256(&self.library_sha256),
            "Incomplete resolved Skill Library selection. Motion actions require explicit library, method, entry, control_mode, and binding identities."
        );
        Ok(())
    }

    fn matches_release(&self, release: Option<&ReleaseRef>) -> bool {
        release.is_some_and(|release| {
            onboard_operator_client::hex_lower(&release.sha256) == self.library_sha256
        })
    }

    fn operations(&self, simulation_reset: bool) -> Vec<SkillOperation> {
        let mut operations = vec![
            SkillOperation::Start,
            SkillOperation::Cancel,
            SkillOperation::Status,
        ];
        if matches!(self.command, Command::ManualWalk { .. }) {
            operations.extend([SkillOperation::SetVelocity, SkillOperation::Stop]);
        }
        if simulation_reset && self.reset_pose_sha256.is_some() {
            operations.push(SkillOperation::Reset);
        }
        operations
    }

    fn is_manual(&self) -> bool {
        matches!(
            self.command,
            Command::ManualWalk { .. } | Command::ManualTransition
        )
    }
}

impl Velocity {
    fn walk_target(&self) -> WalkTarget {
        WalkTarget {
            forward_mm_per_s: self.forward_mm_per_s,
            lateral_mm_per_s: self.lateral_mm_per_s,
            yaw_mrad_per_s: self.yaw_mrad_per_s,
        }
    }

    fn target(&self) -> Value {
        Value {
            scalar: Some(Scalar::WalkTarget(self.walk_target())),
        }
    }
}

fn original(principal: String, window: Option<AdmissionWindow>) -> Result<RequestId> {
    let window = window.context("The task service did not supply an admission window")?;
    let mut bytes = [0; 16];
    getrandom::fill(&mut bytes)
        .map_err(|error| anyhow!("Create task request identity: {error}"))?;
    let operation_id = onboard_operator_client::hex_lower(&bytes);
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
