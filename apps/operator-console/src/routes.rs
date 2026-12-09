// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use std::{
    path::Path,
    sync::{Arc, Mutex, TryLockError},
    time::{Duration, Instant},
};

use anyhow::Result;
use onboard_operator_client::{ControlClient, RequestTooLarge, recording};
use onboard_robot_control_sdk::{BootTime, OperationKind, Outcome};
use onboard_task_api::client::Client;
use onboard_task_query::{Lookup, LookupResult, decode_original};
use serde_json::{Value, json};
use tiny_http::Header;

use crate::{
    control::{
        self, Control, GimbalCommand, GimbalJointTarget, JogOperation, PlaybackDispatch,
        TeachingMode,
    },
    http_lane::{self, HttpResponse, Request, json_reply, problem, reply},
    observation::Sources,
    realtime::SkillCommands,
    task_actions::MotionActions,
    task_device,
};

pub(super) type TeachingLookup = (ControlClient, std::path::PathBuf, String);

pub(super) struct ControlHttp<'a> {
    pub simulation_reset: bool,
    pub provider: Option<Control<'a>>,
    pub request: Mutex<()>,
}

pub(super) struct TaskHttp<'a> {
    pub endpoint: Option<&'a Path>,
    pub simulation_model: Option<&'a crate::model::Model>,
    pub request: Mutex<()>,
    pub withdrawal: Arc<Mutex<()>>,
    pub handback: Mutex<()>,
    pub motion: Option<MotionActions>,
    pub owner: Option<crate::motion_session::Owner>,
    pub voice_commands: Option<&'a SkillCommands<'a>>,
}

const JS: &str = "text/javascript; charset=utf-8";
const CSS: &str = "text/css; charset=utf-8";

const STATIC_ASSETS: &[(&str, &str, &str)] = &[
    ("/console.css", CSS, include_str!("../web/console.css")),
    (
        "/camera-worker.js",
        JS,
        include_str!("../web/camera-worker.js"),
    ),
    (
        "/voice-capture.js",
        JS,
        include_str!("../web/voice-capture.js"),
    ),
    ("/js/api.js", JS, include_str!("../web/js/api.js")),
    ("/js/bus.js", JS, include_str!("../web/js/bus.js")),
    ("/js/frame.js", JS, include_str!("../web/js/frame.js")),
    ("/js/main.js", JS, include_str!("../web/js/main.js")),
    ("/js/media.js", JS, include_str!("../web/js/media.js")),
    (
        "/js/observations.js",
        JS,
        include_str!("../web/js/observations.js"),
    ),
    ("/js/recorder.js", JS, include_str!("../web/js/recorder.js")),
    ("/js/reset.js", JS, include_str!("../web/js/reset.js")),
    ("/js/robot.js", JS, include_str!("../web/js/robot.js")),
    ("/js/runtime.js", JS, include_str!("../web/js/runtime.js")),
    ("/js/target.js", JS, include_str!("../web/js/target.js")),
    ("/js/voice.js", JS, include_str!("../web/js/voice.js")),
    (
        "/js/control/gimbal.js",
        JS,
        include_str!("../web/js/control/gimbal.js"),
    ),
    (
        "/js/control/jog.js",
        JS,
        include_str!("../web/js/control/jog.js"),
    ),
    (
        "/js/control/panel.js",
        JS,
        include_str!("../web/js/control/panel.js"),
    ),
    (
        "/js/control/session.js",
        JS,
        include_str!("../web/js/control/session.js"),
    ),
    (
        "/js/skill/execution.js",
        JS,
        include_str!("../web/js/skill/execution.js"),
    ),
    (
        "/js/skill/handback.js",
        JS,
        include_str!("../web/js/skill/handback.js"),
    ),
    (
        "/js/skill/lifecycle.js",
        JS,
        include_str!("../web/js/skill/lifecycle.js"),
    ),
    (
        "/js/skill/panel.js",
        JS,
        include_str!("../web/js/skill/panel.js"),
    ),
    (
        "/js/skill/renderer.js",
        JS,
        include_str!("../web/js/skill/renderer.js"),
    ),
    (
        "/js/skill/speed.js",
        JS,
        include_str!("../web/js/skill/speed.js"),
    ),
    (
        "/js/skill/state.js",
        JS,
        include_str!("../web/js/skill/state.js"),
    ),
    (
        "/js/skill/switching.js",
        JS,
        include_str!("../web/js/skill/switching.js"),
    ),
    (
        "/js/skill/voice-bridge.js",
        JS,
        include_str!("../web/js/skill/voice-bridge.js"),
    ),
];

enum ConsoleRoute<'a> {
    Page,
    StaticAsset {
        content_type: &'static str,
        body: &'static str,
    },
    Observations,
    SimulationReset(&'a str),
    ControlSessionDelete,
    Control,
    MotionActions,
    MotionPost,
    TaskHandbacks(&'a str),
    Preflight,
    TaskById(&'a str),
    TaskOriginal {
        amendment: bool,
    },
    NotFound,
}

impl<'a> ConsoleRoute<'a> {
    fn parse(method: &str, path: &'a str) -> Self {
        if method == "GET" && path == "/" {
            return Self::Page;
        }
        if method == "GET"
            && let Some(&(_, content_type, body)) =
                STATIC_ASSETS.iter().find(|&&(asset, _, _)| asset == path)
        {
            return Self::StaticAsset { content_type, body };
        }
        if method == "GET" && path == "/api/control/observations" {
            return Self::Observations;
        }
        if let Some(number) = path.strip_prefix("/api/control/simulation-reset/") {
            return Self::SimulationReset(number);
        }
        if method == "DELETE" && path == "/api/control/session" {
            return Self::ControlSessionDelete;
        }
        if path.starts_with("/api/control/") {
            return Self::Control;
        }
        if method == "GET" && path == "/api/motion/actions" {
            return Self::MotionActions;
        }
        if method == "POST" && is_motion_post_path(path) {
            return Self::MotionPost;
        }
        if method == "GET"
            && let Some(tail) = path.strip_prefix("/api/task-handbacks/")
        {
            return Self::TaskHandbacks(tail);
        }
        match (method, path) {
            ("GET", "/api/preflight") => Self::Preflight,
            ("GET", url) if url.starts_with("/api/tasks/") => {
                Self::TaskById(&url["/api/tasks/".len()..])
            }
            ("POST", http_lane::ORIGINAL_SUBMISSION) => Self::TaskOriginal { amendment: false },
            ("POST", http_lane::ORIGINAL_AMENDMENT) => Self::TaskOriginal { amendment: true },
            _ => Self::NotFound,
        }
    }
}

fn is_motion_post_path(path: &str) -> bool {
    matches!(
        path,
        "/api/motion/prepare"
            | "/api/motion/switch/prepare"
            | "/api/motion/switch/adopt"
            | "/api/motion/submit"
            | "/api/motion/withdraw"
            | "/api/motion/cancel"
            | "/api/motion/pulse"
            | "/api/motion/start/prepare"
            | "/api/motion/start/submit"
            | "/api/motion/start/original"
    ) || path.starts_with("/api/motion/recover-handback/")
}

#[derive(Clone, Copy)]
enum ControlAction {
    JogAcquire,
    JogHold,
    JogPosition,
    PlaybackAcquire,
    PlaybackHold,
    PlaybackSubmit,
    TeachingAcquire,
    GimbalAcquire,
    GimbalCalibrate,
    GimbalHome,
    GimbalStop,
    GimbalRelative,
    GimbalBindBody,
    GimbalBodyJoint,
}

impl ControlAction {
    fn parse(route: &str, action: &str) -> Option<Self> {
        match (route, action) {
            ("jog", "acquire") => Some(Self::JogAcquire),
            ("jog", "hold") => Some(Self::JogHold),
            ("jog", "position") => Some(Self::JogPosition),
            ("playback", "acquire") => Some(Self::PlaybackAcquire),
            ("playback", "hold") => Some(Self::PlaybackHold),
            ("playback", "submit") => Some(Self::PlaybackSubmit),
            ("teaching", "acquire") => Some(Self::TeachingAcquire),
            ("gimbal", "acquire") => Some(Self::GimbalAcquire),
            ("gimbal", "calibrate") => Some(Self::GimbalCalibrate),
            ("gimbal", "home") => Some(Self::GimbalHome),
            ("gimbal", "stop") => Some(Self::GimbalStop),
            ("gimbal", "relative") => Some(Self::GimbalRelative),
            ("gimbal", "bind-body") => Some(Self::GimbalBindBody),
            ("gimbal", "body-joint") => Some(Self::GimbalBodyJoint),
            _ => None,
        }
    }

    fn kind(self) -> OperationKind {
        match self {
            Self::JogAcquire
            | Self::PlaybackAcquire
            | Self::TeachingAcquire
            | Self::GimbalAcquire => OperationKind::Acquire,
            Self::JogHold
            | Self::JogPosition
            | Self::PlaybackHold
            | Self::PlaybackSubmit
            | Self::GimbalCalibrate
            | Self::GimbalHome
            | Self::GimbalStop
            | Self::GimbalRelative
            | Self::GimbalBindBody
            | Self::GimbalBodyJoint => OperationKind::Submit,
        }
    }
}

pub(super) fn handle(
    request: &Request<'_>,
    task: &TaskHttp<'_>,
    control: &ControlHttp<'_>,
    observations: &Sources,
    origin: &str,
    page: &str,
    deadline: Instant,
) -> HttpResponse {
    match ConsoleRoute::parse(request.method, request.path) {
        ConsoleRoute::Page => reply(200, "text/html; charset=utf-8", page.as_bytes().to_vec()),
        ConsoleRoute::StaticAsset { content_type, body } => asset(content_type, body),
        ConsoleRoute::Observations => handle_observations(observations),
        ConsoleRoute::SimulationReset(number) => {
            let Some(operator) = control
                .provider
                .as_ref()
                .filter(|_| control.simulation_reset)
            else {
                return problem(404, "Simulation reset is unavailable.");
            };
            simulation_reset(
                request,
                origin,
                operator,
                task.motion.as_ref(),
                number,
                deadline,
            )
        }
        ConsoleRoute::ControlSessionDelete => {
            handle_control(request, origin, control.provider.as_ref(), deadline)
        }
        ConsoleRoute::Control => match control.request.try_lock() {
            Ok(_slot) if Instant::now() < deadline => {
                handle_control(request, origin, control.provider.as_ref(), deadline)
            }
            Ok(_) => problem(408, "The control request deadline elapsed."),
            Err(TryLockError::WouldBlock) => {
                problem(429, "Another control request is in progress.")
            }
            Err(TryLockError::Poisoned(_)) => problem(503, "Console control is unavailable."),
        },
        ConsoleRoute::MotionActions => task.motion.as_ref().map_or_else(
            || problem(404, "Motion tasks are unavailable in this console."),
            |actions| json_reply(200, json!(actions.projection())),
        ),
        ConsoleRoute::MotionPost => handle_motion_post(request, task, origin, deadline),
        ConsoleRoute::TaskHandbacks(tail) => handle_task_handbacks(task, tail, deadline),
        ConsoleRoute::Preflight => dispatch_lookup(task, Lookup::Admission(0), deadline),
        ConsoleRoute::TaskById(id) => match id.parse::<u64>() {
            Ok(id) if id > 0 => dispatch_lookup(task, Lookup::Task(id), deadline),
            _ => problem(400, "Enter a positive task ID."),
        },
        ConsoleRoute::TaskOriginal { amendment } => {
            handle_original_lookup(request, task, origin, amendment, deadline)
        }
        ConsoleRoute::NotFound => problem(404, "This console route is unavailable."),
    }
}

fn handle_observations(observations: &Sources) -> HttpResponse {
    if !observations.configured() {
        return problem(404, "Observations are unavailable in this console.");
    }
    match observations.snapshot() {
        Ok(value) => json_reply(200, value),
        Err(error) => {
            eprintln!("Read observation clock: {error}");
            problem(503, "Observation clock is unavailable.")
        }
    }
}

fn handle_motion_post(
    request: &Request<'_>,
    task: &TaskHttp<'_>,
    origin: &str,
    deadline: Instant,
) -> HttpResponse {
    if request.header("Origin") != Some(origin) {
        return problem(403, "Task actions require a request from this console.");
    }
    if request.path == "/api/motion/start/original" {
        return dispatch_task(task.endpoint, &task.request, deadline, |client| {
            MotionActions::original_start(client, request)
        });
    }
    let Some(motion) = &task.motion else {
        return problem(404, "Motion tasks are unavailable in this console.");
    };
    if request.path == "/api/motion/pulse" {
        return match &task.owner {
            Some(owner)
                if owner
                    .authorize(request.header("X-Motion-Session"), true)
                    .is_some() =>
            {
                json_reply(200, json!({}))
            }
            _ => problem(409, "This motion session has ended."),
        };
    }
    let slot = if matches!(request.path, "/api/motion/cancel" | "/api/motion/withdraw") {
        &task.withdrawal
    } else {
        &task.request
    };
    dispatch_task(task.endpoint, slot, deadline, |client| {
        motion.handle(
            client,
            request,
            deadline,
            task.voice_commands,
            task.owner.as_ref(),
            task.simulation_model,
        )
    })
}

fn handle_task_handbacks(task: &TaskHttp<'_>, tail: &str, deadline: Instant) -> HttpResponse {
    if let Some((task_id, receipt)) = tail.split_once("/cancel-release/") {
        let Some((execution, release)) = receipt.split_once('/') else {
            return problem(
                400,
                "An execution ID and cancellation Release number are required.",
            );
        };
        let (Ok(id @ 1..), Ok(execution @ 1..), Ok(release @ 1..)) = (
            task_id.parse::<u64>(),
            execution.parse::<u64>(),
            release.parse::<u64>(),
        ) else {
            return problem(400, "Enter positive task, execution and Release numbers.");
        };
        return dispatch_task(task.endpoint, &task.handback, deadline, |client| {
            task_device::cancel_receipt(client, id, execution, release).map(task_response)
        });
    }
    let Ok(id @ 1..) = tail.parse::<u64>() else {
        return problem(400, "Enter a positive task ID.");
    };
    dispatch_task(task.endpoint, &task.handback, deadline, |client| {
        task_device::handbacks(
            client,
            id,
            task.simulation_model.map(|model| (model, deadline)),
        )
        .map(task_response)
    })
}

fn handle_original_lookup(
    request: &Request<'_>,
    task: &TaskHttp<'_>,
    origin: &str,
    amendment: bool,
    deadline: Instant,
) -> HttpResponse {
    if request.header("Origin") != Some(origin) {
        return problem(403, "Original IDs require a request from this console.");
    }
    if request.header("Content-Type") != Some("application/octet-stream") {
        return problem(415, "Select a binary original request ID.");
    }
    let Ok(id) = decode_original(&request.body) else {
        return problem(400, "Select a valid original request ID.");
    };
    let lookup = if amendment {
        Lookup::Amendment(id)
    } else {
        Lookup::Submission(id)
    };
    dispatch_lookup(task, lookup, deadline)
}

fn dispatch_lookup(task: &TaskHttp<'_>, lookup: Lookup, deadline: Instant) -> HttpResponse {
    dispatch_task(task.endpoint, &task.request, deadline, |client| {
        onboard_task_query::lookup(client, lookup).map(task_response)
    })
}

fn dispatch_task(
    endpoint: Option<&Path>,
    slot: &Mutex<()>,
    deadline: Instant,
    operation: impl FnOnce(&Client) -> Result<HttpResponse>,
) -> HttpResponse {
    let Some(endpoint) = endpoint else {
        return problem(404, "The Task Runtime is not configured for this Console.");
    };
    let _request = match slot.try_lock() {
        Ok(request) => request,
        Err(TryLockError::WouldBlock) => {
            return json_reply(
                429,
                json!({
                    "detail": "Another task request is in progress.",
                    "disposition": "NotDispatched",
                }),
            );
        }
        Err(TryLockError::Poisoned(_)) => {
            return problem(503, "Console task access is unavailable.");
        }
    };
    let result = Client::new_until(endpoint, deadline)
        .map_err(anyhow::Error::from)
        .and_then(|client| operation(&client));
    match result {
        Ok(response) => response,
        Err(error) => {
            eprintln!("Task API request: {error:#}");
            problem(503, "Task Runtime is unavailable.")
        }
    }
}

pub(super) fn task_response(result: LookupResult) -> HttpResponse {
    match result {
        LookupResult::Returned(value) => json_reply(200, value),
        LookupResult::Rejected(value) => json_reply(422, value),
    }
}

fn handle_control(
    request: &Request<'_>,
    origin: &str,
    control: Option<&Control<'_>>,
    deadline: Instant,
) -> HttpResponse {
    if request.method == "GET" && request.path == "/api/control/scopes" {
        let configured = control
            .as_ref()
            .map(|control| control.scope_names().collect::<Vec<_>>());
        return json_reply(200, json!(configured.unwrap_or_default()));
    }
    if request.method == "GET" && request.path == "/api/control/jog/mode" {
        let Some(operator) = control else {
            return problem(404, "Single motor control is unavailable in this console.");
        };
        return match operator.joint_mode(deadline) {
            Ok(Some(mode)) => json_reply(200, mode),
            Ok(None) => problem(503, "Single motor mode is unavailable on this target."),
            Err(error) => {
                eprintln!("Read Robot Control joint mode: {error:#}");
                problem(503, "Could not read the available motors on this target.")
            }
        };
    }
    if request.method == "POST" && request.path == "/api/control/session/settle" {
        if request.header("Origin") != Some(origin) {
            return problem(403, "Target changes require a request from this console.");
        }
        if let Some(operator) = control
            && operator.settle_previous(deadline).is_err()
        {
            return problem(
                409,
                "Close the control session and confirm its original handback.",
            );
        }
        return reply(204, "application/json", Vec::new());
    }
    if matches!(
        request.path,
        "/api/control/session" | "/api/control/session/pulse"
    ) {
        let Some(operator) = control else {
            return problem(404, "Robot Control is unavailable in this console.");
        };
        return control_session(request, origin, operator, deadline);
    }
    if let Some(path) = request.path.strip_prefix("/api/control/releases/") {
        let Some(operator) = control else {
            return problem(404, "Robot Control is unavailable in this console.");
        };
        return control_release(request, path, origin, operator, deadline);
    }
    if let Some((route, tail)) = request
        .path
        .strip_prefix("/api/control/")
        .and_then(|path| path.split_once('/'))
        && let Some(&category) = [
            ("jog", "joint"),
            ("gimbal", "gimbal"),
            ("teaching", "teaching"),
            ("playback", "playback"),
        ]
        .iter()
        .find(|&&(name, _)| name == route)
    {
        let Some(operator) = control else {
            return problem(404, "Robot Control is unavailable in this console.");
        };
        return control_operation(request, origin, operator, category, tail, deadline);
    }
    problem(404, "This console route is unavailable.")
}

fn simulation_reset(
    request: &Request<'_>,
    origin: &str,
    operator: &Control<'_>,
    actions: Option<&MotionActions>,
    number: &str,
    deadline: Instant,
) -> HttpResponse {
    let Some(number @ 1..) = operation_number(number) else {
        return problem(400, "Enter a positive reset request number.");
    };
    let Some(binding) = request
        .header("X-Simulation-Binding")
        .filter(|s| !s.is_empty() && s.len() <= 256)
    else {
        return problem(400, "A simulation binding is required.");
    };
    let until = match request.method {
        "GET" => None,
        "POST" => {
            if request.header("Origin") != Some(origin) {
                return problem(
                    403,
                    "Simulation reset requires a request from this console.",
                );
            }
            if operator
                .scope(Some("joint"))
                .is_none_or(|scope| scope.binding != binding)
            {
                return problem(409, "The simulation has changed.");
            }
            let Some(boot) = request.header("X-Reset-Boot") else {
                return problem(400, "The original reset deadline is required.");
            };
            let Some(ns) = request.header("X-Reset-Until").and_then(operation_number) else {
                return problem(400, "The original reset deadline is required.");
            };
            Some(BootTime {
                boot: boot.to_owned(),
                ns,
            })
        }
        _ => {
            return problem(
                405,
                "Use POST to request reset or GET to check its receipt.",
            );
        }
    };
    if until.is_some() && actions.is_some_and(|actions| !actions.accepts_catalog(request)) {
        return problem(
            409,
            "The skill catalog has changed. Reload before resetting.",
        );
    }
    let target = if until.is_some() && !request.body.is_empty() {
        #[derive(serde::Deserialize)]
        #[serde(deny_unknown_fields)]
        struct Selection {
            skill: String,
        }
        let Ok(selection) = serde_json::from_slice::<Selection>(&request.body) else {
            return problem(400, "Select a configured skill to reset its pose.");
        };
        let Some(target) = actions.and_then(|actions| actions.reset_target(&selection.skill))
        else {
            return problem(400, "The selected skill has no configured reset pose.");
        };
        Some(target)
    } else if until.is_some() && actions.is_some() {
        return problem(400, "Select a skill to reset its pose.");
    } else {
        None
    };
    match operator.simulation_reset(binding, number, until, target, deadline) {
        Ok(mut value) => {
            if request.method == "GET" && value["outcome"] == "NotFound" {
                let Ok(boot) = std::fs::read_to_string("/proc/sys/kernel/random/boot_id") else {
                    return problem(503, "The simulation clock is unavailable.");
                };
                let remaining = deadline.saturating_duration_since(Instant::now());
                let now = onboard_robot_control_sdk::monotonic_ns();
                value["now_ns"] = json!(now.to_string());
                let until = now.saturating_add(remaining.as_nanos().try_into().unwrap_or(u64::MAX));
                value["until"] = json!({ "boot": boot.trim(), "ns": until.to_string() });
            }
            json_reply(200, value)
        }
        Err(error) => {
            eprintln!("Read simulation reset receipt: {error:#}");
            problem(
                503,
                "Simulation reset is unavailable. Check the original request.",
            )
        }
    }
}

fn control_session(
    request: &Request<'_>,
    origin: &str,
    operator: &Control<'_>,
    deadline: Instant,
) -> HttpResponse {
    if request.header("Origin") != Some(origin) {
        return problem(403, "Control sessions require a request from this console.");
    }
    let Some(scope) = operator.session_scope(request.header("X-Control-Scope")) else {
        return problem(400, "Choose a configured control scope.");
    };
    match (request.method, request.path) {
        ("POST", "/api/control/session") => {
            if operator.occupied() {
                return problem(409, "Another control session is active.");
            }
            if let Err(error) = operator.settle_previous(deadline) {
                eprintln!("Confirm previous Robot Control handback: {error:#}");
                return problem(
                    503,
                    "Device release from the previous control operation is unconfirmed. Look up its original receipt.",
                );
            }
            match operator.open(scope, deadline) {
                Ok(Some(session)) => json_reply(201, session),
                Ok(None) => problem(
                    503,
                    "The selected control mode is unavailable on this target.",
                ),
                Err(error) => {
                    eprintln!("Open Robot Control session: {error:#}");
                    problem(
                        503,
                        "Could not open the selected control scope on this target.",
                    )
                }
            }
        }
        ("DELETE", "/api/control/session") => {
            if operator.close(request.header("X-Control-Session"), scope) {
                reply(204, "application/json", Vec::new())
            } else {
                problem(403, "This request has no active control session.")
            }
        }
        ("POST", "/api/control/session/pulse") => {
            if !operator.owns(request.header("X-Control-Session"), scope) {
                return problem(403, "This request has no active control session.");
            }
            match operator.pulse(deadline) {
                Ok(active) => reply(204, "application/json", Vec::new())
                    .with_header(control_grant_status(active)),
                Err(_) => problem(503, "Robot Control session closed."),
            }
        }
        _ => problem(
            405,
            "Use POST to open or renew a control session, or DELETE to close it.",
        ),
    }
}

fn control_release(
    request: &Request<'_>,
    path: &str,
    origin: &str,
    operator: &Control<'_>,
    deadline: Instant,
) -> HttpResponse {
    let Some(scope) = operator.scope(request.header("X-Control-Scope")) else {
        return problem(400, "Choose a configured control scope.");
    };
    let result = match request.method {
        "GET" => {
            let Some(number) = operation_number(path) else {
                return problem(400, "Enter a valid original release number.");
            };
            query_control(
                request,
                operator,
                scope.name,
                OperationKind::Release,
                number,
                deadline,
                || operator.query(&scope, OperationKind::Release, number, deadline),
            )
        }
        "POST" => {
            if request.header("Origin") != Some(origin) {
                return problem(403, "Release requires a request from this console.");
            }
            let Some((number, grant)) = path.split_once('/').and_then(|(number, grant)| {
                Some((operation_number(number)?, operation_number(grant)?))
            }) else {
                return problem(400, "Enter a valid release number and grant ID.");
            };
            if !operator.owns(request.header("X-Control-Session"), scope.name) {
                return problem(403, "This request has no active control session.");
            }
            operator
                .release(number, grant, deadline)
                .and_then(control_reply)
        }
        _ => {
            return problem(
                405,
                "Use GET to look up a release or POST to release a grant.",
            );
        }
    };
    match result {
        Ok(response) => response,
        Err(error) => {
            eprintln!("Robot Control: {error:#}");
            let detail = if request.method == "POST" {
                "Release outcome unknown. Look up the original release number."
            } else {
                "Could not read the original release outcome from Robot Control."
            };
            problem(503, detail)
        }
    }
}

pub(super) fn control_recording(
    request: http_lane::Request<'_>,
    socket: &Path,
    timeout: Duration,
    teaching_lookup: Option<&TeachingLookup>,
    playback: Option<&PlaybackDispatch>,
) -> HttpResponse {
    let Some(id) = request.path.strip_prefix(http_lane::RECORDER_PATH) else {
        return problem(404, "This Recorder route is unavailable.");
    };
    if let Some((id, release)) = id.split_once("/teaching/") {
        let Some(control) = teaching_lookup else {
            return problem(404, "Teaching handback is unavailable in this console.");
        };
        return control_teaching(&request, socket, timeout, id, release, control, playback);
    }
    let Some(id) = operation_number(id).filter(|id| *id > 0) else {
        return problem(400, "Enter a positive recording ID.");
    };
    let command = match request.method {
        "GET" => recording::Request::Inspect { id },
        "POST" => recording::Request::Start { id },
        "DELETE" => recording::Request::Stop { id },
        _ => return problem(405, "Use GET to inspect, POST to record or DELETE to stop."),
    };
    match recording::call(socket, timeout, &command) {
        Ok(response) => json_reply(200, json!(response)),
        Err(error) => {
            eprintln!("Recorder control: {error:#}");
            problem(
                503,
                "Recorder is unavailable. Keep the recording ID to check the outcome.",
            )
        }
    }
}

fn control_teaching(
    request: &http_lane::Request<'_>,
    socket: &Path,
    timeout: Duration,
    id: &str,
    release: &str,
    control: &TeachingLookup,
    dispatch: Option<&PlaybackDispatch>,
) -> HttpResponse {
    let Some(id) = operation_number(id).filter(|id| *id > 0) else {
        return problem(400, "Enter a positive recording ID.");
    };
    let (release, submit) = if let Some((release, operation)) = release.split_once("/playback/") {
        let Some(number) = operation_number(operation) else {
            return problem(400, "Enter the original Playback operation number.");
        };
        if request.method != "POST" {
            return problem(405, "Use POST to start Playback.");
        }
        let token = request.header("X-Control-Session");
        let Some(dispatch) = dispatch.filter(|dispatch| dispatch.owns(token)) else {
            return problem(403, "This request has no active Playback control session.");
        };
        (release, Some((dispatch, token, number)))
    } else {
        (release, None)
    };
    let Some(number) = operation_number(release) else {
        return problem(400, "Enter the original teaching release number.");
    };
    let save = match request.method {
        "GET" => false,
        "POST" => submit.is_none(),
        _ => {
            return problem(
                405,
                "Use GET to check Playback input or POST to save teaching.",
            );
        }
    };
    let (operator, control_socket, binding) = control;
    let deadline = Instant::now() + timeout;
    let release = match control::query_operation(
        operator,
        control_socket,
        OperationKind::Release,
        number,
        deadline,
    ) {
        Ok(outcome) => outcome,
        Err(error) => {
            eprintln!("Read original teaching release: {error:#}");
            return problem(503, "The original teaching release is unavailable.");
        }
    };
    let record = if let Outcome::Closed {
        grant,
        handed_back: true,
        ..
    } = release
    {
        let binding = binding.clone();
        let command = if save {
            recording::Request::StopTeaching { id, binding, grant }
        } else {
            recording::Request::Waypoints { id, binding, grant }
        };
        match recording::call(
            socket,
            deadline.saturating_duration_since(Instant::now()),
            &command,
        ) {
            Ok(recording::Response::Waypoints(points)) => {
                if points.is_empty() {
                    return problem(503, "Recorder returned an invalid trajectory.");
                }
                let count = points.len();
                if let Some((dispatch, token, number)) = submit {
                    return match dispatch
                        .submit(token, number, points, deadline)
                        .and_then(|outcome| outcome.map(control_reply).transpose())
                    {
                        Ok(Some(response)) => response,
                        Ok(None) => problem(403, "The Playback control session ended."),
                        Err(error) if error.is::<RequestTooLarge>() => problem(
                            413,
                            "The verified recording exceeds the Robot Control Playback request limit.",
                        ),
                        Err(error) => {
                            eprintln!("Robot Control Playback {number}: {error:#}");
                            problem(
                                503,
                                "Playback outcome unknown. Look up the original operation number.",
                            )
                        }
                    };
                }
                json!({ "PlaybackReady": count })
            }
            Ok(response) => json!(response),
            Err(error) => {
                eprintln!("Teaching recording: {error:#}");
                return problem(503, "Recorder is unavailable. Keep the recording ID.");
            }
        }
    } else {
        Value::Null
    };
    json_reply(200, json!({ "release": release, "recording": record }))
}

fn control_operation(
    request: &Request<'_>,
    origin: &str,
    operator: &Control<'_>,
    (route, expected_scope): (&str, &str),
    path: &str,
    deadline: Instant,
) -> HttpResponse {
    let Some(scope) = operator.scope(request.header("X-Control-Scope")) else {
        return problem(400, "Choose a configured control scope.");
    };
    if scope.name != expected_scope {
        return problem(400, "The operation requires its configured control scope.");
    }
    let Some((action_name, number)) = path
        .split_once('/')
        .and_then(|(action, number)| Some((action, operation_number(number)?)))
    else {
        return problem(400, "Enter a valid original control operation number.");
    };
    let Some(action) = ControlAction::parse(route, action_name) else {
        return problem(404, "This control operation is unavailable.");
    };
    let kind = action.kind();
    let result = match request.method {
        "GET" => query_control(
            request,
            operator,
            scope.name,
            kind,
            number,
            deadline,
            || operator.query(&scope, kind, number, deadline),
        ),
        "POST" => {
            if request.header("Origin") != Some(origin)
                || !operator.owns(request.header("X-Control-Session"), scope.name)
            {
                return problem(403, "This request has no active control session.");
            }
            let operation = match manual_operation(request, action) {
                Ok(operation) => operation,
                Err(response) => return response,
            };
            operator
                .jog(number, operation, deadline)
                .and_then(control_reply)
        }
        _ => {
            return problem(
                405,
                "Use GET for an original lookup or POST to send a control request.",
            );
        }
    };
    match result {
        Ok(response) => response,
        Err(error) => {
            eprintln!("Robot Control {route} operation {number}: {error:#}");
            problem(
                503,
                "Could not confirm the control operation. Look up the original number.",
            )
        }
    }
}

fn manual_operation(
    request: &Request<'_>,
    action: ControlAction,
) -> Result<JogOperation, HttpResponse> {
    match action {
        ControlAction::TeachingAcquire => Ok(JogOperation::AcquireTeaching(TeachingMode::Capture)),
        ControlAction::PlaybackAcquire => Ok(JogOperation::AcquireTeaching(TeachingMode::Playback)),
        ControlAction::PlaybackHold => Ok(JogOperation::EnablePlayback),
        ControlAction::PlaybackSubmit => Err(problem(
            405,
            "Start Playback from a verified teaching recording.",
        )),
        ControlAction::JogHold => Ok(JogOperation::Hold),
        ControlAction::JogAcquire => control_body(request)?
            .as_str()
            .filter(|joint| !joint.is_empty())
            .map(|joint| JogOperation::Acquire(joint.into()))
            .ok_or_else(|| problem(400, "Select a joint.")),
        ControlAction::JogPosition => control_body(request)?
            .as_f64()
            .map(JogOperation::Position)
            .ok_or_else(|| problem(400, "Enter a position in radians.")),
        ControlAction::GimbalAcquire => Ok(JogOperation::AcquireGimbal),
        ControlAction::GimbalCalibrate => Ok(JogOperation::Gimbal(GimbalCommand::Calibrate)),
        ControlAction::GimbalHome => Ok(JogOperation::Gimbal(GimbalCommand::Home)),
        ControlAction::GimbalStop => Ok(JogOperation::Gimbal(GimbalCommand::Stop)),
        ControlAction::GimbalRelative => relative_gimbal_command(&control_body(request)?)
            .map(JogOperation::Gimbal)
            .ok_or_else(|| problem(400, "Enter only finite relative yaw and pitch angles.")),
        ControlAction::GimbalBindBody => Ok(JogOperation::Gimbal(GimbalCommand::BindBody)),
        ControlAction::GimbalBodyJoint => {
            let target = body_joint_target(control_body(request)?)
                .ok_or_else(|| problem(400, "Enter one finite body-relative head angle."))?;
            Ok(JogOperation::Gimbal(GimbalCommand::BodyJoint { target }))
        }
    }
}

fn relative_gimbal_command(value: &Value) -> Option<GimbalCommand> {
    let angles = value.as_object().filter(|angles| angles.len() == 2)?;
    let angle = |key| {
        let value = angles.get(key)?.as_f64()? as f32;
        value.is_finite().then_some(value)
    };
    Some(GimbalCommand::Relative {
        yaw_deg: angle("yaw_deg")?,
        pitch_deg: angle("pitch_deg")?,
    })
}

fn body_joint_target(value: Value) -> Option<GimbalJointTarget> {
    let target: GimbalJointTarget = serde_json::from_value(value).ok()?;
    let degrees = match target {
        GimbalJointTarget::Yaw(degrees)
        | GimbalJointTarget::Pitch(degrees)
        | GimbalJointTarget::Roll(degrees) => degrees,
    };
    degrees.is_finite().then_some(target)
}

fn control_body(request: &Request<'_>) -> Result<Value, HttpResponse> {
    if request.header("Content-Type") != Some("application/json") {
        return Err(problem(415, "Use a JSON control request."));
    }
    serde_json::from_slice(&request.body).map_err(|_| problem(400, "Use a valid control request."))
}

fn query_control(
    request: &Request<'_>,
    operator: &Control<'_>,
    scope: &str,
    kind: OperationKind,
    number: u64,
    deadline: Instant,
    lookup: impl FnOnce() -> Result<Outcome>,
) -> Result<HttpResponse> {
    let token = request.header("X-Control-Session");
    if operator.owns(token, scope) {
        let (outcome, active) = operator.query_current(kind, number, deadline)?;
        return Ok(control_reply(outcome)?.with_header(control_grant_status(active)));
    }
    let response = control_reply(lookup()?)?;
    Ok(if token.is_some() {
        response.with_header(control_grant_status(false))
    } else {
        response
    })
}

fn control_reply(outcome: Outcome) -> Result<HttpResponse> {
    let mut bytes = serde_json::to_vec(&outcome)?;
    bytes.push(b'\n');
    Ok(reply(200, "application/json", bytes))
}

fn control_grant_status(active: bool) -> Header {
    Header::from_bytes(
        "X-Control-Grant-Active",
        if active { "true" } else { "false" },
    )
    .expect("Static control grant status")
}

fn operation_number(value: &str) -> Option<u64> {
    if value.bytes().all(|byte| byte.is_ascii_digit()) {
        value.parse().ok()
    } else {
        None
    }
}

fn asset(content_type: &'static str, body: &'static str) -> HttpResponse {
    reply(200, content_type, body.as_bytes().to_vec())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn relative_gimbal_command_accepts_only_yaw_and_pitch() {
        assert_eq!(
            relative_gimbal_command(&json!({"yaw_deg": 5, "pitch_deg": -2})),
            Some(GimbalCommand::Relative {
                yaw_deg: 5.0,
                pitch_deg: -2.0,
            })
        );
        assert!(
            relative_gimbal_command(&json!({"yaw_deg": 5, "pitch_deg": -2, "roll_deg": 7}))
                .is_none()
        );
        assert!(relative_gimbal_command(&json!({"yaw_deg": 5, "roll_deg": 7})).is_none());
        assert!(relative_gimbal_command(&json!([5, -2])).is_none());
        assert!(relative_gimbal_command(&json!({"yaw_deg": 5, "pitch_deg": 1e40})).is_none());
    }
}
