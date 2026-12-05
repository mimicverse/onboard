// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use std::{
    path::Path,
    sync::{Arc, Mutex, TryLockError},
    time::{Duration, Instant},
};

use anyhow::Result;
use onboard_operator_client::{ControlClient, RequestTooLarge, recording};
use onboard_robot_control_sdk::{Kind, Outcome};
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
    realtime::Turns,
    task_actions::MotionActions,
    task_device,
};

pub(super) type TeachingLookup = (ControlClient, std::path::PathBuf, String);

pub(super) struct ControlHttp<'a> {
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
    pub turns: Option<Turns>,
    pub realtime: Mutex<()>,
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
    if request.path == "/api/control/observations" && request.method == "GET" {
        if !observations.configured() {
            return problem(404, "Observations are unavailable in this console.");
        }
        return match observations.snapshot() {
            Ok(value) => json_reply(200, value),
            Err(error) => {
                eprintln!("Read observation clock: {error}");
                problem(503, "Observation clock is unavailable.")
            }
        };
    }
    if request.path.starts_with("/api/control/") {
        let provider = control.provider.as_ref();
        if request.method == "DELETE" && request.path == "/api/control/session" {
            return handle_control(request, origin, provider, deadline);
        }
        return match control.request.try_lock() {
            Ok(_slot) if Instant::now() < deadline => {
                handle_control(request, origin, provider, deadline)
            }
            Ok(_) => problem(408, "The control request deadline elapsed."),
            Err(TryLockError::WouldBlock) => {
                problem(429, "Another control request is in progress.")
            }
            Err(TryLockError::Poisoned(_)) => problem(503, "Console control is unavailable."),
        };
    }

    if request.method == "GET" && request.path == "/api/motion/actions" {
        return task.motion.as_ref().map_or_else(
            || problem(404, "Motion tasks are unavailable in this console."),
            |actions| json_reply(200, json!(actions.projection())),
        );
    }

    if request.method == "POST" && request.path == http_lane::REALTIME_IMAGE_PATH {
        if request.header("Origin") != Some(origin) {
            return problem(
                403,
                "Realtime camera sharing requires a request from this console.",
            );
        }
        let Some(turns) = &task.turns else {
            return problem(404, "Realtime voice is unavailable in this console.");
        };
        return turns.image(request, deadline);
    }

    if request.method == "POST" && request.path == "/api/realtime" {
        if request.header("Origin") != Some(origin) {
            return problem(403, "Realtime voice requires a request from this console.");
        }
        let (Some(motion), Some(turns)) = (&task.motion, &task.turns) else {
            return problem(404, "Realtime voice is unavailable in this console.");
        };
        return match task.realtime.try_lock() {
            Ok(_slot) => motion.voice(turns, request, deadline, task.owner.as_ref()),
            Err(TryLockError::WouldBlock) => problem(429, "Another voice request is in progress."),
            Err(TryLockError::Poisoned(_)) => problem(503, "Realtime voice is unavailable."),
        };
    }

    if request.method == "POST"
        && (matches!(
            request.path,
            "/api/motion/prepare"
                | "/api/motion/submit"
                | "/api/motion/withdraw"
                | "/api/motion/cancel"
                | "/api/motion/pulse"
                | "/api/motion/start/prepare"
                | "/api/motion/start/submit"
                | "/api/motion/start/original"
        ) || request.path.starts_with("/api/motion/recover-handback/"))
    {
        let Some(motion) = &task.motion else {
            return problem(404, "Motion tasks are unavailable in this console.");
        };
        if request.header("Origin") != Some(origin) {
            return problem(403, "Task actions require a request from this console.");
        }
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
        return dispatch_task(task.endpoint, slot, deadline, |client| {
            motion.handle(
                client,
                request,
                deadline,
                task.turns.as_ref(),
                task.owner.as_ref(),
                task.simulation_model,
            )
        });
    }

    if request.method == "GET"
        && let Some(task_id) = request.path.strip_prefix("/api/task-handbacks/")
    {
        if let Some((task_id, receipt)) = task_id.split_once("/cancel-release/") {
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
        let Ok(id @ 1..) = task_id.parse::<u64>() else {
            return problem(400, "Enter a positive task ID.");
        };
        return dispatch_task(task.endpoint, &task.handback, deadline, |client| {
            task_device::handbacks(
                client,
                id,
                task.simulation_model.map(|model| (model, deadline)),
            )
            .map(task_response)
        });
    }

    let lookup = match (request.method, request.path) {
        ("GET", "/") => {
            return reply(200, "text/html; charset=utf-8", page.as_bytes().to_vec());
        }
        ("GET", "/camera-worker.js") => {
            return asset(
                "text/javascript; charset=utf-8",
                include_str!("../web/camera-worker.js"),
            );
        }
        ("GET", "/voice.js") => {
            return asset(
                "text/javascript; charset=utf-8",
                include_str!("../web/voice.js"),
            );
        }
        ("GET", "/voice-capture.js") => {
            return asset(
                "text/javascript; charset=utf-8",
                include_str!("../web/voice-capture.js"),
            );
        }
        ("GET", "/robot.js") => {
            return asset(
                "text/javascript; charset=utf-8",
                include_str!("../web/robot.js"),
            );
        }
        ("GET", "/console.css") => {
            return asset(
                "text/css; charset=utf-8",
                include_str!("../web/console.css"),
            );
        }
        ("GET", "/console.js") => {
            return asset(
                "text/javascript; charset=utf-8",
                include_str!("../web/console.js"),
            );
        }
        ("GET", "/api/preflight") => Lookup::Admission(0),
        ("GET", url) if url.starts_with("/api/tasks/") => {
            match url["/api/tasks/".len()..].parse::<u64>() {
                Ok(id) if id > 0 => Lookup::Task(id),
                _ => return problem(400, "Enter a positive task ID."),
            }
        }
        ("POST", http_lane::ORIGINAL_SUBMISSION | http_lane::ORIGINAL_AMENDMENT) => {
            if request.header("Origin") != Some(origin) {
                return problem(403, "Original IDs require a request from this console.");
            }
            if request.header("Content-Type") != Some("application/octet-stream") {
                return problem(415, "Select a binary original request ID.");
            }
            let amendment = request.path == http_lane::ORIGINAL_AMENDMENT;
            let Ok(id) = decode_original(&request.body) else {
                return problem(400, "Select a valid original request ID.");
            };
            if amendment {
                Lookup::Amendment(id)
            } else {
                Lookup::Submission(id)
            }
        }
        _ => return problem(404, "This console route is unavailable."),
    };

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
    if let Some(category) = [
        ("jog", "joint"),
        ("gimbal", "gimbal"),
        ("teaching", "teaching"),
        ("playback", "playback"),
    ]
    .into_iter()
    .find(|(route, _)| {
        request
            .path
            .strip_prefix("/api/control/")
            .and_then(|path| path.split_once('/'))
            .is_some_and(|(category, _)| category == *route)
    }) {
        let Some(operator) = control else {
            return problem(404, "Robot Control is unavailable in this console.");
        };
        return control_operation(request, origin, operator, category, deadline);
    }
    problem(404, "This console route is unavailable.")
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
                Kind::Release,
                number,
                deadline,
                || operator.query(&scope, Kind::Release, number, deadline),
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
    let release =
        match control::query_operation(operator, control_socket, Kind::Release, number, deadline) {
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
    deadline: Instant,
) -> HttpResponse {
    let Some(scope) = operator.scope(request.header("X-Control-Scope")) else {
        return problem(400, "Choose a configured control scope.");
    };
    if scope.name != expected_scope {
        return problem(400, "The operation requires its configured control scope.");
    }
    let path = &request.path["/api/control/".len() + route.len() + 1..];
    let Some((action, number)) = path
        .split_once('/')
        .and_then(|(action, number)| Some((action.to_owned(), operation_number(number)?)))
    else {
        return problem(400, "Enter a valid original control operation number.");
    };
    let kind = match (route, action.as_str()) {
        (_, "acquire") => Kind::Acquire,
        ("jog", "hold" | "position")
        | ("playback", "hold" | "submit")
        | ("gimbal", "calibrate" | "home" | "stop" | "relative" | "bind-body" | "body-joint") => {
            Kind::Submit
        }
        _ => return problem(404, "This control operation is unavailable."),
    };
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
            let operation = match manual_operation(request, route, &action) {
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
    route: &str,
    action: &str,
) -> Result<JogOperation, HttpResponse> {
    if route == "teaching" {
        return Ok(JogOperation::AcquireTeaching(TeachingMode::Capture));
    }
    if route == "playback" {
        return match action {
            "acquire" => Ok(JogOperation::AcquireTeaching(TeachingMode::Playback)),
            "hold" => Ok(JogOperation::EnablePlayback),
            _ => Err(problem(
                405,
                "Start Playback from a verified teaching recording.",
            )),
        };
    }
    if route == "jog" {
        return match action {
            "hold" => Ok(JogOperation::Hold),
            "acquire" => control_body(request)?
                .as_str()
                .filter(|joint| !joint.is_empty())
                .map(|joint| JogOperation::Acquire(joint.into()))
                .ok_or_else(|| problem(400, "Select a joint.")),
            "position" => control_body(request)?
                .as_f64()
                .map(JogOperation::Position)
                .ok_or_else(|| problem(400, "Enter a position in radians.")),
            _ => unreachable!(),
        };
    }
    let command = match action {
        "acquire" => return Ok(JogOperation::AcquireGimbal),
        "calibrate" => GimbalCommand::Calibrate,
        "home" => GimbalCommand::Home,
        "stop" => GimbalCommand::Stop,
        "relative" => relative_gimbal_command(&control_body(request)?)
            .ok_or_else(|| problem(400, "Enter only finite relative yaw and pitch angles."))?,
        "bind-body" => GimbalCommand::BindBody,
        "body-joint" => {
            let target = body_joint_target(control_body(request)?)
                .ok_or_else(|| problem(400, "Enter one finite body-relative head angle."))?;
            GimbalCommand::BodyJoint { target }
        }
        _ => unreachable!(),
    };
    Ok(JogOperation::Gimbal(command))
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
    kind: Kind,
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
