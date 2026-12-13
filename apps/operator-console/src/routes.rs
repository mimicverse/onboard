// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use std::{
    collections::BTreeSet,
    path::{Path, PathBuf},
    sync::{Arc, Mutex, TryLockError},
    time::{Duration, Instant},
};

use anyhow::Result;
use onboard_operator_client::{ControlClient, RequestTooLarge, recording};
use onboard_robot_control_sdk::{BootTime, OperationKind, Outcome};
use onboard_task_api::client::Client;
use onboard_task_query::{Lookup, LookupResult, decode_original};
use serde_json::{Value, json};

use crate::{
    control::{
        self, Control, EmergencyStop, EmergencyStopLatched, GimbalCommand, GimbalJointTarget,
        JogOperation, JointPosition, PlaybackDispatch, TeachingMode,
    },
    media::MediaHub,
    observation::Sources,
    realtime::SkillCommands,
    server::{self, HttpResponse, Request, json_reply, problem, reply},
    system::SystemMonitor,
    tactile::TactileHub,
    task_actions::MotionActions,
    task_device,
};

pub(super) type TeachingLookup = (ControlClient, PathBuf, String);

pub(super) struct ControlHttp {
    pub simulation_reset: bool,
    pub provider: Option<Control>,
    pub request: Mutex<()>,
}

pub(super) struct TaskHttp {
    pub endpoint: Option<PathBuf>,
    pub simulation_model: Option<Arc<crate::model::Model>>,
    pub request: Mutex<()>,
    pub withdrawal: Arc<Mutex<()>>,
    pub handback: Mutex<()>,
    pub motion: Option<Arc<MotionActions>>,
    pub owner: Option<crate::motion_session::Owner>,
    pub voice_commands: Option<Arc<SkillCommands>>,
}

pub(super) struct RecorderHttp {
    pub socket: PathBuf,
    pub teaching_lookup: Option<TeachingLookup>,
    pub playback: Option<PlaybackDispatch>,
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
    ("/js/audio.js", JS, include_str!("../web/js/audio.js")),
    ("/js/bus.js", JS, include_str!("../web/js/bus.js")),
    ("/js/curves.js", JS, include_str!("../web/js/curves.js")),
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
    ("/js/setup.js", JS, include_str!("../web/js/setup.js")),
    ("/js/system.js", JS, include_str!("../web/js/system.js")),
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
    SetupPage,
    StaticAsset {
        content_type: &'static str,
        body: &'static str,
    },
    SystemGet,
    InfoGet,
    AudioGet,
    AudioPost,
    AudioUpload,
    SetupStatus,
    SetupImuLevelCheck,
    SetupSelfTest,
    Recorder,
    Observations,
    SimulationReset(&'a str),
    ControlStopAll,
    ControlStopAllClear,
    ControlSessionDelete,
    Control,
    MotionActions,
    MotionHoldState,
    MotionReclaim,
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
        if method == "GET" && matches!(path, "/setup" | "/setup/") {
            return Self::SetupPage;
        }
        if method == "GET" && path == "/api/v1/system" {
            return Self::SystemGet;
        }
        if method == "GET" && path == "/api/v1/info" {
            return Self::InfoGet;
        }
        if method == "GET" && path == "/api/audio" {
            return Self::AudioGet;
        }
        if method == "POST" && path == "/api/audio" {
            return Self::AudioPost;
        }
        if method == "POST" && path == "/api/audio/upload" {
            return Self::AudioUpload;
        }
        if method == "GET" && path == "/api/setup/status" {
            return Self::SetupStatus;
        }
        if method == "POST" && path == "/api/setup/imu/level-check" {
            return Self::SetupImuLevelCheck;
        }
        if method == "POST" && path == "/api/setup/self-test" {
            return Self::SetupSelfTest;
        }
        if path.starts_with(server::RECORDER_PATH) {
            return Self::Recorder;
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
        if method == "POST" && path == "/api/control/stop-all" {
            return Self::ControlStopAll;
        }
        if method == "POST" && path == "/api/control/stop-all/clear" {
            return Self::ControlStopAllClear;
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
        if method == "GET" && path == "/api/motion/hold-state" {
            return Self::MotionHoldState;
        }
        if method == "POST" && path == "/api/motion/reclaim" {
            return Self::MotionReclaim;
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
            ("POST", server::ORIGINAL_SUBMISSION) => Self::TaskOriginal { amendment: false },
            ("POST", server::ORIGINAL_AMENDMENT) => Self::TaskOriginal { amendment: true },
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
    JogAcquireMulti,
    JogHold,
    JogPosition,
    JogPositions,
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
            ("jog", "acquire-multi") => Some(Self::JogAcquireMulti),
            ("jog", "hold") => Some(Self::JogHold),
            ("jog", "position") => Some(Self::JogPosition),
            ("jog", "positions") => Some(Self::JogPositions),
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
            | Self::JogAcquireMulti
            | Self::PlaybackAcquire
            | Self::TeachingAcquire
            | Self::GimbalAcquire => OperationKind::Acquire,
            Self::JogHold
            | Self::JogPosition
            | Self::JogPositions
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

pub(super) struct RenderedPages {
    pub index: String,
    pub setup: String,
}

pub(super) struct RouteContext {
    pub task: Arc<TaskHttp>,
    pub control: ControlHttp,
    pub emergency_stop: EmergencyStop,
    pub observations: Arc<Sources>,
    pub audio: crate::audio::MachineAudio,
    pub system: SystemMonitor,
    pub media: Arc<MediaHub>,
    pub tactile: Arc<TactileHub>,
    pub recorder: Option<RecorderHttp>,
    pub backend_label: Option<String>,
    pub origin: String,
    pub pages: RenderedPages,
}

pub(super) fn handle_at_epoch(
    request: &Request,
    ctx: &RouteContext,
    dispatched_open_epoch: Option<u64>,
    deadline: Instant,
) -> HttpResponse {
    let task = ctx.task.as_ref();
    let control = &ctx.control;
    let observations = ctx.observations.as_ref();
    let audio = &ctx.audio;
    let origin = ctx.origin.as_str();
    match ConsoleRoute::parse(&request.method, &request.path) {
        ConsoleRoute::Page => reply(
            200,
            "text/html; charset=utf-8",
            ctx.pages.index.as_bytes().to_vec(),
        ),
        ConsoleRoute::SetupPage => reply(
            200,
            "text/html; charset=utf-8",
            ctx.pages.setup.as_bytes().to_vec(),
        ),
        ConsoleRoute::StaticAsset { content_type, body } => asset(content_type, body),
        ConsoleRoute::SystemGet => json_reply(200, ctx.system.sample(deadline)),
        ConsoleRoute::InfoGet => {
            json_reply(200, ctx.system.info(ctx.backend_label.as_deref(), deadline))
        }
        ConsoleRoute::AudioGet => json_reply(200, audio.snapshot(deadline)),
        ConsoleRoute::AudioPost => {
            if request.header("Origin") != Some(origin) {
                return problem(403, "Audio controls require a request from this console.");
            }
            match serde_json::from_slice::<Value>(&request.body) {
                Ok(payload) => match audio.handle_action(&payload, deadline) {
                    Ok(state) => json_reply(200, state),
                    Err((code, detail)) => problem(code, &detail),
                },
                Err(_) => problem(400, "Invalid JSON payload for audio action."),
            }
        }
        ConsoleRoute::AudioUpload => {
            if request.header("Origin") != Some(origin) {
                return problem(403, "Audio upload requires a request from this console.");
            }
            let name = request
                .header("X-Audio-Filename")
                .filter(|n| !n.trim().is_empty())
                .unwrap_or("upload.wav");
            match audio.upload_wav(name, &request.body, deadline) {
                Ok(state) => json_reply(200, state),
                Err((code, detail)) => problem(code, &detail),
            }
        }
        ConsoleRoute::SetupStatus => handle_setup_status(ctx, deadline),
        ConsoleRoute::SetupImuLevelCheck => {
            if request.header("Origin") != Some(origin) {
                return problem(403, "IMU level check requires a request from this console.");
            }
            handle_setup_imu_level_check(observations)
        }
        ConsoleRoute::SetupSelfTest => {
            if request.header("Origin") != Some(origin) {
                return problem(403, "Setup self-test requires a request from this console.");
            }
            handle_setup_self_test(ctx, deadline)
        }
        ConsoleRoute::Recorder => {
            let Some(rec) = &ctx.recorder else {
                return problem(404, "Recorder is unavailable in this console.");
            };
            control_recording(
                request,
                &rec.socket,
                deadline.saturating_duration_since(Instant::now()),
                rec.teaching_lookup.as_ref(),
                rec.playback.as_ref(),
            )
        }
        ConsoleRoute::Observations => {
            if !observations.has_expected_body()
                && let Some(expected) = resolve_expected_body(ctx, deadline)
            {
                observations.set_expected_body(expected);
            }
            handle_observations(observations)
        }
        ConsoleRoute::ControlStopAll => {
            if request.header("Origin") != Some(origin) {
                return problem(403, "Emergency stop requires a request from this console.");
            }
            // Start the E-Stop withdrawal budget AFTER request parsing completes so slow HTTP
            // body arrival can never starve withdrawal execution.
            let stop_deadline = Instant::now() + Duration::from_secs(3);
            let (status, payload) =
                execute_emergency_stop(&ctx.emergency_stop, control, task, stop_deadline);
            json_reply(status, payload)
        }
        ConsoleRoute::ControlStopAllClear => {
            if request.header("Origin") != Some(origin) {
                return problem(
                    403,
                    "Clearing emergency stop requires a request from this console.",
                );
            }
            handle_emergency_stop_clear(&request.body, &ctx.emergency_stop, control, task)
        }
        ConsoleRoute::SimulationReset(number) => {
            let Some(operator) = control
                .provider
                .as_ref()
                .filter(|_| control.simulation_reset)
            else {
                return problem(404, "Simulation reset is unavailable.");
            };
            let reset_epoch = if request.method == "POST" {
                let Some(epoch) = dispatched_open_epoch else {
                    return problem(
                        423,
                        "Emergency stop is latched. Clear E-Stop before resetting simulation.",
                    );
                };
                Some(epoch)
            } else {
                None
            };
            simulation_reset(
                request,
                origin,
                operator,
                task.motion.as_deref(),
                number,
                reset_epoch,
                deadline,
            )
        }
        ConsoleRoute::ControlSessionDelete => handle_control(
            request,
            origin,
            control.provider.as_ref(),
            &ctx.emergency_stop,
            dispatched_open_epoch,
            deadline,
        ),
        ConsoleRoute::Control => match control.request.try_lock() {
            Ok(_slot) if Instant::now() < deadline => handle_control(
                request,
                origin,
                control.provider.as_ref(),
                &ctx.emergency_stop,
                dispatched_open_epoch,
                deadline,
            ),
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
        ConsoleRoute::MotionHoldState => match &task.owner {
            Some(owner) => json_reply(200, owner.hold_status()),
            None => json_reply(
                200,
                json!({
                    "active": false,
                    "holding_upright": false,
                    "reclaimable": false,
                    "skill": Value::Null,
                    "original": Value::Null,
                    "confirm_epoch": 0,
                }),
            ),
        },
        ConsoleRoute::MotionReclaim => {
            if request.header("Origin") != Some(origin) {
                return problem(403, "Motion reclaim requires a request from this console.");
            }
            let Some(_admit) =
                dispatched_open_epoch.and_then(|epoch| ctx.emergency_stop.admit(epoch).ok())
            else {
                return problem(
                    423,
                    "Emergency stop is latched. Clear E-Stop before reclaiming motion.",
                );
            };
            let Some(owner) = &task.owner else {
                return problem(404, "Continuous locomotion is unavailable.");
            };
            use prost::Message;
            match owner.reclaim() {
                Ok(Some(reclaimed)) => json_reply(
                    200,
                    json!({
                        "session": reclaimed.token,
                        "heartbeat_ms": reclaimed.heartbeat_ms,
                        "confirm_epoch": reclaimed.confirm_epoch,
                        "skill": reclaimed.skill,
                        "original": reclaimed.original.encode_to_vec(),
                    }),
                ),
                Ok(None) => problem(409, "No confirmed upright hold is available to reclaim."),
                Err(error) if error.is::<EmergencyStopLatched>() => problem(
                    423,
                    "Emergency stop is latched. Clear E-Stop before reclaiming motion.",
                ),
                Err(error) => {
                    eprintln!("Reclaim upright hold: {error:#}");
                    problem(503, "Could not reclaim upright hold.")
                }
            }
        }
        ConsoleRoute::MotionPost => handle_motion_post(
            request,
            task,
            &ctx.emergency_stop,
            dispatched_open_epoch,
            origin,
            deadline,
        ),
        ConsoleRoute::TaskHandbacks(tail) => {
            handle_task_handbacks(task, &ctx.emergency_stop, tail, deadline)
        }
        ConsoleRoute::Preflight => dispatch_lookup(task, Lookup::Admission(0), deadline),
        ConsoleRoute::TaskById(id) => match id.parse::<u64>() {
            Ok(id) if id > 0 => dispatch_lookup(task, Lookup::Task(id), deadline),
            _ => problem(400, "Enter a positive task ID."),
        },
        ConsoleRoute::TaskOriginal { amendment } => handle_original_lookup(
            request,
            task,
            &ctx.emergency_stop,
            origin,
            amendment,
            deadline,
        ),
        ConsoleRoute::NotFound => problem(404, "This console route is unavailable."),
    }
}

fn handle_setup_status(ctx: &RouteContext, deadline: Instant) -> HttpResponse {
    if !ctx.observations.has_expected_body()
        && let Some(expected) = resolve_expected_body(ctx, deadline)
    {
        ctx.observations.set_expected_body(expected);
    }
    let obs = ctx
        .observations
        .snapshot()
        .unwrap_or_else(|_| json!({"connected": false}));
    let torque_safety = obs.get("torque_safety").cloned().unwrap_or(Value::Null);
    let imu = obs.get("imu_gate").cloned().unwrap_or(Value::Null);
    json_reply(
        200,
        json!({
            "observations": obs,
            "torque_safety": torque_safety,
            "imu_gate": imu,
            "audio": ctx.audio.snapshot(deadline),
            "camera": ctx.media.main_health(),
            "tactile": ctx.tactile.summary(deadline),
            "system": ctx.system.sample(deadline),
        }),
    )
}

fn handle_setup_imu_level_check(observations: &Sources) -> HttpResponse {
    let Ok(obs) = observations.snapshot() else {
        return problem(503, "Observation stream is unavailable.");
    };
    if obs.get("connected").and_then(Value::as_bool) != Some(true) {
        return problem(503, "Body observation stream is disconnected.");
    }
    let Some(mut imu) = crate::observation::evaluate_imu_gate(&obs) else {
        return problem(503, "No fresh IMU gravity/gyro sample is available.");
    };
    if let Some(obj) = imu.as_object_mut() {
        obj.insert(
            "check_type".into(),
            Value::String("instantaneous_level_check".into()),
        );
        obj.insert("modifies_calibration".into(), Value::Bool(false));
    }
    json_reply(200, imu)
}

#[derive(serde::Deserialize)]
#[serde(deny_unknown_fields)]
struct ClearEmergencyStopRequest {
    expected_epoch: u64,
}

fn clear_emergency_stop_atomic(
    emergency_stop: &EmergencyStop,
    control: &ControlHttp,
    task: &TaskHttp,
    expected_epoch: u64,
) -> Result<Value, &'static str> {
    let run_motion_and_clear = || match task.owner.as_ref() {
        Some(owner) => owner.with_idle_clear_lock(|| emergency_stop.try_clear(expected_epoch)),
        None => emergency_stop.try_clear(expected_epoch),
    };
    match control.provider.as_ref() {
        Some(provider) => provider.with_idle_clear_lock(run_motion_and_clear),
        None => run_motion_and_clear(),
    }
}

fn handle_emergency_stop_clear(
    body: &[u8],
    emergency_stop: &EmergencyStop,
    control: &ControlHttp,
    task: &TaskHttp,
) -> HttpResponse {
    let Ok(parsed) = serde_json::from_slice::<ClearEmergencyStopRequest>(body) else {
        return problem(
            400,
            "Clearing emergency stop requires a JSON body with expected_epoch.",
        );
    };
    match clear_emergency_stop_atomic(emergency_stop, control, task, parsed.expected_epoch) {
        Ok(status) => json_reply(
            200,
            json!({
                "ok": true,
                "emergency_stop": status,
            }),
        ),
        Err(message) => problem(409, message),
    }
}

fn withdraw_tracked_finite_tasks(
    emergency_stop: &EmergencyStop,
    task: &TaskHttp,
    deadline: Instant,
) -> crate::motion_session::StopStatus {
    use onboard_task_api::{
        client::{ClientError, SubmissionWithdrawal},
        task::TaskQuery,
    };
    let tracked = emergency_stop.snapshot_finite_submissions();
    if tracked.is_empty() {
        return crate::motion_session::StopStatus::Idle;
    }
    let Some(endpoint) = task.endpoint.as_deref() else {
        return crate::motion_session::StopStatus::Unconfirmed;
    };
    let Ok(client) = onboard_task_api::client::Client::new_until(endpoint, deadline) else {
        return crate::motion_session::StopStatus::Unconfirmed;
    };
    let mut pending = tracked;
    let mut saw_withdrawn = false;
    while !pending.is_empty() {
        if Instant::now() >= deadline {
            return if saw_withdrawn {
                crate::motion_session::StopStatus::RequestedPending
            } else {
                crate::motion_session::StopStatus::Unconfirmed
            };
        }
        let mut next_pending = Vec::new();
        for id in pending {
            if Instant::now() >= deadline {
                next_pending.push(id);
                continue;
            }
            let mut settled = false;
            match client.withdraw_submission(id.clone()) {
                Ok(SubmissionWithdrawal::PreventedAdmission) => {
                    settled = true;
                }
                Ok(SubmissionWithdrawal::Task(record)) => {
                    saw_withdrawn = true;
                    if matches!(task_device::is_record_settled(&client, *record), Ok(true)) {
                        settled = true;
                    }
                }
                Err(ClientError::Rejected(failure))
                    if crate::task_actions::submission_settled_without_task(failure.code()) =>
                {
                    settled = true;
                }
                Err(_) => match client.query_task(TaskQuery::Submission(id.clone())) {
                    Ok(record) => {
                        if matches!(task_device::is_record_settled(&client, record), Ok(true)) {
                            settled = true;
                        }
                    }
                    Err(ClientError::Rejected(failure))
                        if crate::task_actions::submission_settled_without_task(failure.code()) =>
                    {
                        settled = true;
                    }
                    _ => {}
                },
            }
            if settled {
                emergency_stop.untrack_finite_submission(&id);
            } else {
                next_pending.push(id);
            }
        }
        pending = next_pending;
        if !pending.is_empty() {
            let sleep_for = deadline
                .saturating_duration_since(Instant::now())
                .min(Duration::from_millis(25));
            if sleep_for.is_zero() {
                return if saw_withdrawn {
                    crate::motion_session::StopStatus::RequestedPending
                } else {
                    crate::motion_session::StopStatus::Unconfirmed
                };
            }
            std::thread::sleep(sleep_for);
        }
    }
    crate::motion_session::StopStatus::ConfirmedReleased
}

pub(super) fn execute_emergency_stop(
    emergency_stop: &EmergencyStop,
    control: &ControlHttp,
    task: &TaskHttp,
    deadline: Instant,
) -> (u16, Value) {
    let epoch = emergency_stop.latch();
    let now = Instant::now();
    let stop_deadline = deadline.min(now + Duration::from_secs(3));
    let had_in_flight = emergency_stop.has_in_flight();

    let run_withdrawals = |limit: Instant| {
        std::thread::scope(|scope| {
            let motion_leg = scope.spawn(|| {
                task.owner
                    .as_ref()
                    .map(|owner| owner.force_withdraw_all(limit))
                    .unwrap_or(crate::motion_session::StopStatus::Idle)
            });
            let finite_leg =
                scope.spawn(|| withdraw_tracked_finite_tasks(emergency_stop, task, limit));
            let control_report = control
                .provider
                .as_ref()
                .map(|provider| provider.force_close_all(limit))
                .unwrap_or(control::ControlStopReport {
                    scope: None,
                    state: "idle",
                });
            let motion_status = motion_leg
                .join()
                .unwrap_or(crate::motion_session::StopStatus::Unconfirmed);
            let finite_status = finite_leg
                .join()
                .unwrap_or(crate::motion_session::StopStatus::Unconfirmed);
            (control_report, motion_status, finite_status)
        })
    };

    // Launch Control, manual Motion, tracked finite-task withdrawals AND in-flight admission
    // drain IN PARALLEL from t = 0 so a slow pre-latch submission can NEVER delay or consume
    // withdrawal budget (even under a short remaining deadline).
    let (mut control_report, mut motion_status, mut finite_status, in_flight_drained) =
        std::thread::scope(|scope| {
            let drain_leg = scope.spawn(|| emergency_stop.wait_in_flight_drained(stop_deadline));
            let (control_report, motion_status, finite_status) = run_withdrawals(stop_deadline);
            let in_flight_drained = drain_leg.join().unwrap_or(false);
            (
                control_report,
                motion_status,
                finite_status,
                in_flight_drained,
            )
        });
    // If a pre-latch submission was in flight at latch time and drained while withdrawal ran,
    // run one confirmation pass so any late-completing submission is also withdrawn before
    // confirming release.
    if had_in_flight && in_flight_drained && Instant::now() < stop_deadline {
        (control_report, motion_status, finite_status) = run_withdrawals(stop_deadline);
    }

    let control_ok = control_report.is_confirmed_or_idle();
    let motion_ok = matches!(
        motion_status,
        crate::motion_session::StopStatus::Idle
            | crate::motion_session::StopStatus::ConfirmedReleased
    );
    let finite_ok = matches!(
        finite_status,
        crate::motion_session::StopStatus::Idle
            | crate::motion_session::StopStatus::ConfirmedReleased
    );
    let any_unconfirmed = !in_flight_drained
        || control_report.state == "unconfirmed_timeout"
        || motion_status == crate::motion_session::StopStatus::Unconfirmed
        || finite_status == crate::motion_session::StopStatus::Unconfirmed;

    let (http_status, overall_status, ok, message) = if in_flight_drained
        && control_ok
        && motion_ok
        && finite_ok
    {
        (
            200,
            "confirmed_released",
            true,
            "Console Control and Motion release confirmed; new admission is latched blocked until cleared.",
        )
    } else if any_unconfirmed {
        (
            504,
            "unconfirmed_timeout",
            false,
            "Stop latched, but device release could not be confirmed before deadline. Check the robot.",
        )
    } else {
        (
            202,
            "requested_pending",
            false,
            "Stop latched; awaiting same-generation device release confirmation.",
        )
    };
    emergency_stop.record_outcome(epoch, ok);

    (
        http_status,
        json!({
            "ok": ok,
            "scope": "console_control_and_motion",
            "latched": true,
            "emergency_stop": emergency_stop.status_json(),
            "status": overall_status,
            "message": message,
            "stopped_control_scope": control_report.scope,
            "control_release": control_report.state,
            "withdrew_motion": motion_status != crate::motion_session::StopStatus::Idle
                || finite_status != crate::motion_session::StopStatus::Idle,
            "motion_release": motion_status.as_str(),
            "finite_tasks_release": finite_status.as_str(),
        }),
    )
}

fn resolve_expected_body(
    ctx: &RouteContext,
    deadline: Instant,
) -> Option<(String, BTreeSet<String>)> {
    if let Some(configured) = ctx
        .control
        .provider
        .as_ref()
        .and_then(|provider| provider.query_configured_body(deadline))
    {
        return Some(configured);
    }
    let model = ctx.media.model().or(ctx.task.simulation_model.as_deref())?;
    let binding = model.binding();
    let joints = model.feedback_joints();
    (!binding.is_empty() && !joints.is_empty()).then(|| (binding.to_owned(), joints))
}

fn evaluate_body_self_test(
    obs: &Value,
    expected: Option<(&str, &BTreeSet<String>)>,
) -> (&'static str, String) {
    let connected = obs.get("connected").and_then(Value::as_bool) == Some(true);
    let obs_binding = obs
        .pointer("/started/binding")
        .and_then(Value::as_str)
        .filter(|b| !b.is_empty());
    let samples = obs
        .pointer("/feedback/samples")
        .and_then(Value::as_array)
        .map(Vec::as_slice)
        .unwrap_or(&[]);
    let fresh = obs.get("feedback_fresh").and_then(Value::as_bool) == Some(true);
    let expected_joints = expected.map(|(_, joints)| joints);
    let mut seen_ids = BTreeSet::new();
    let mut seen_joints = BTreeSet::new();
    let mut invalid_or_duplicate = 0usize;
    let mut unexpected_joints = 0usize;
    let mut measured = 0usize;
    let mut missing_kinematics = 0usize;
    let mut not_sampled = 0usize;
    let mut faults = 0usize;
    let mut torque_on = 0usize;
    for entry in samples {
        let Some(axis_id) = entry.get(0).and_then(Value::as_u64) else {
            invalid_or_duplicate += 1;
            continue;
        };
        if !seen_ids.insert(axis_id) {
            invalid_or_duplicate += 1;
            continue;
        }
        let Some(joint_name) = entry
            .get(1)
            .and_then(Value::as_str)
            .filter(|name| !name.is_empty())
        else {
            invalid_or_duplicate += 1;
            continue;
        };
        if !seen_joints.insert(joint_name) {
            invalid_or_duplicate += 1;
            continue;
        }
        if let Some(expected_set) = expected_joints
            && !expected_set.contains(joint_name)
        {
            unexpected_joints += 1;
        }
        if let Some(reading) = entry.get(2) {
            if let Some(fault) = reading.get("Fault") {
                if fault["kind"] == "NotSampled" {
                    not_sampled += 1;
                } else {
                    faults += 1;
                }
            } else if let Some(m) = reading.get("Measured") {
                measured += 1;
                let has_position = m
                    .get("position_rad")
                    .and_then(Value::as_f64)
                    .is_some_and(f64::is_finite);
                let has_velocity = m
                    .get("velocity_rad_per_s")
                    .and_then(Value::as_f64)
                    .is_some_and(f64::is_finite);
                if !has_position || !has_velocity {
                    missing_kinematics += 1;
                }
                if m.get("alarm").and_then(Value::as_bool) == Some(true) {
                    faults += 1;
                }
                if m.get("torque_enabled").and_then(Value::as_bool) == Some(true) {
                    torque_on += 1;
                }
            }
        }
    }

    let Some((expected_binding, expected_set)) =
        expected.filter(|(b, set)| !b.is_empty() && !set.is_empty())
    else {
        let status = if connected { "warn" } else { "fail" };
        let detail = format!(
            "{measured} measured, {not_sampled} unsampled, {faults} faults; configured body binding and axis set unavailable"
        );
        return (status, detail);
    };
    let binding_matches = obs_binding == Some(expected_binding);
    let expected_axes = expected_set.len();
    let missing_axes = expected_set
        .iter()
        .filter(|joint| !seen_joints.contains(joint.as_str()))
        .count();
    let body_pass = connected
        && fresh
        && binding_matches
        && invalid_or_duplicate == 0
        && unexpected_joints == 0
        && missing_axes == 0
        && missing_kinematics == 0
        && measured == expected_axes
        && not_sampled == 0
        && faults == 0;
    let status = if body_pass {
        "pass"
    } else if connected {
        "warn"
    } else {
        "fail"
    };
    let mut detail = format!(
        "{measured}/{expected_axes} measured, {not_sampled} unsampled, {faults} faults, {torque_on} torque-on"
    );
    if !binding_matches {
        match obs_binding {
            Some(actual) => {
                detail.push_str(&format!(
                    ", binding mismatch (got {actual}, expected {expected_binding})"
                ));
            }
            None => {
                detail.push_str(&format!(
                    ", missing observation binding (expected {expected_binding})"
                ));
            }
        }
    }
    if missing_axes > 0 {
        detail.push_str(&format!(", {missing_axes} missing"));
    }
    if missing_kinematics > 0 {
        detail.push_str(&format!(", {missing_kinematics} missing kinematics"));
    }
    if invalid_or_duplicate > 0 {
        detail.push_str(&format!(", {invalid_or_duplicate} duplicate/invalid"));
    }
    if unexpected_joints > 0 {
        detail.push_str(&format!(", {unexpected_joints} unexpected"));
    }
    (status, detail)
}

fn handle_setup_self_test(ctx: &RouteContext, deadline: Instant) -> HttpResponse {
    let expected_body = resolve_expected_body(ctx, deadline);
    if let Some(expected) = expected_body.clone() {
        ctx.observations.set_expected_body(expected);
    }
    let obs = ctx
        .observations
        .snapshot()
        .unwrap_or_else(|_| json!({"connected": false}));
    let (body_status, body_detail) = evaluate_body_self_test(
        &obs,
        expected_body
            .as_ref()
            .map(|(binding, joints)| (binding.as_str(), joints)),
    );
    let imu = crate::observation::evaluate_imu_gate(&obs);
    let gimbal_src = obs.get("gimbal_observation").unwrap_or(&obs);
    let gimbal_ok = gimbal_src.get("connected").and_then(Value::as_bool) == Some(true)
        && gimbal_src
            .get("gimbal_recently_received")
            .and_then(Value::as_bool)
            == Some(true)
        && gimbal_src.pointer("/gimbal/fault").and_then(Value::as_u64) == Some(0);
    let audio = ctx.audio.snapshot(deadline);
    let audio_ok = audio.get("available").and_then(Value::as_bool) == Some(true);
    let camera = ctx.media.main_health();
    let camera_ok = camera
        .as_ref()
        .and_then(|c| c.get("connected").and_then(Value::as_bool))
        .unwrap_or(false);
    let system = ctx.system.sample(deadline);
    let system_ok = system.get("ok").and_then(Value::as_bool) == Some(true);

    let checks = vec![
        json!({
            "name": "Body actuators",
            "status": body_status,
            "detail": body_detail,
        }),
        json!({
            "name": "IMU quality gate",
            "status": match imu.as_ref().and_then(|v| v["passed"].as_bool()) {
                Some(true) => "pass",
                Some(false) => "warn",
                None => "fail",
            },
            "detail": match imu.as_ref() {
                Some(v) => format!(
                    "tilt {:.2} deg, gyro {:.4} rad/s",
                    v["tilt_deg"].as_f64().unwrap_or(0.0),
                    v["gyro_norm_rad_s"].as_f64().unwrap_or(0.0),
                ),
                None => "No IMU sample".into(),
            },
        }),
        json!({
            "name": "Gimbal",
            "status": if gimbal_ok { "pass" } else { "warn" },
            "detail": if gimbal_ok { "Live, fault=0" } else { "Unavailable or faulted" },
        }),
        json!({
            "name": "Camera",
            "status": if camera_ok { "pass" } else if camera.is_none() { "skip" } else { "warn" },
            "detail": camera.as_ref().map(|c| format!("codec={}, {}x{} @ {} fps",
                c["codec"].as_str().unwrap_or("none"),
                c["width"].as_u64().unwrap_or(0),
                c["height"].as_u64().unwrap_or(0),
                c["fps"].as_f64().unwrap_or(0.0)
            )).unwrap_or_else(|| "Not configured".into()),
        }),
        json!({
            "name": "Audio",
            "status": if audio_ok { "pass" } else { "warn" },
            "detail": if audio_ok { "Provider ready" } else { audio["error"].as_str().unwrap_or("Unavailable") },
        }),
        json!({
            "name": "System telemetry",
            "status": if system_ok { "pass" } else { "warn" },
            "detail": format!("CPU {:.1}%", system["cpu_usage_percent"].as_f64().unwrap_or(0.0)),
        }),
    ];
    let overall_pass = checks
        .iter()
        .all(|c| matches!(c["status"].as_str(), Some("pass" | "skip")));
    json_reply(200, json!({ "passed": overall_pass, "checks": checks }))
}

fn handle_observations(observations: &Sources) -> HttpResponse {
    if !observations.configured() {
        return problem(404, "Observations are unavailable in this console.");
    }
    let accepted_ms = crate::observation::monotonic_now_ms();
    match observations.snapshot() {
        Ok(value) => {
            json_reply(200, value).with_header("X-Server-Monotonic-Ms", accepted_ms.to_string())
        }
        Err(error) => {
            eprintln!("Read observation clock: {error}");
            problem(503, "Observation clock is unavailable.")
        }
    }
}

fn handle_motion_post(
    request: &Request,
    task: &TaskHttp,
    emergency_stop: &EmergencyStop,
    dispatched_open_epoch: Option<u64>,
    origin: &str,
    deadline: Instant,
) -> HttpResponse {
    if request.header("Origin") != Some(origin) {
        return problem(403, "Task actions require a request from this console.");
    }
    let is_stop_or_recovery = matches!(
        request.path.as_str(),
        "/api/motion/cancel" | "/api/motion/withdraw" | "/api/motion/start/original"
    ) || request.path.starts_with("/api/motion/recover-handback/");
    let admission = if is_stop_or_recovery {
        None
    } else {
        match dispatched_open_epoch.and_then(|epoch| emergency_stop.admit(epoch).ok()) {
            Some(guard) => Some(guard),
            None => {
                return problem(
                    423,
                    "Emergency stop is latched. Clear E-Stop before starting or controlling motion.",
                );
            }
        }
    };
    if request.path == "/api/motion/start/original" {
        return dispatch_task(
            task.endpoint.as_deref(),
            &task.request,
            deadline,
            |client| MotionActions::original_start(client, request),
        );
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
    let slot = if matches!(
        request.path.as_str(),
        "/api/motion/cancel" | "/api/motion/withdraw"
    ) {
        &task.withdrawal
    } else {
        &task.request
    };
    dispatch_task(task.endpoint.as_deref(), slot, deadline, |client| {
        motion.handle(
            &crate::task_actions::MotionContext {
                task: client,
                deadline,
                commands: task.voice_commands.as_deref(),
                owner: task.owner.as_ref(),
                simulation: task.simulation_model.as_deref(),
                admission: admission.as_ref(),
                emergency_stop,
            },
            request,
        )
    })
}

fn handle_task_handbacks(
    task: &TaskHttp,
    emergency_stop: &EmergencyStop,
    tail: &str,
    deadline: Instant,
) -> HttpResponse {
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
        return dispatch_task(
            task.endpoint.as_deref(),
            &task.handback,
            deadline,
            |client| task_device::cancel_receipt(client, id, execution, release).map(task_response),
        );
    }
    let Ok(id @ 1..) = tail.parse::<u64>() else {
        return problem(400, "Enter a positive task ID.");
    };
    dispatch_task(
        task.endpoint.as_deref(),
        &task.handback,
        deadline,
        |client| {
            let outcome = task_device::handbacks(
                client,
                id,
                task.simulation_model
                    .as_deref()
                    .map(|model| (model, deadline)),
            )?;
            if matches!(&outcome, LookupResult::Returned(val) if val["settled"] == true) {
                emergency_stop.untrack_finite_by_task_id(id);
            }
            Ok(task_response(outcome))
        },
    )
}

fn handle_original_lookup(
    request: &Request,
    task: &TaskHttp,
    emergency_stop: &EmergencyStop,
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
    if amendment {
        return dispatch_lookup(task, Lookup::Amendment(id), deadline);
    }
    dispatch_task(
        task.endpoint.as_deref(),
        &task.request,
        deadline,
        |client| {
            let outcome = onboard_task_query::lookup(client, Lookup::Submission(id.clone()))?;
            if emergency_stop.is_tracking_finite_submission(&id) {
                match &outcome {
                    LookupResult::Rejected(val)
                        if val.get("disposition").and_then(Value::as_str)
                            == Some("NotAdmitted") =>
                    {
                        emergency_stop.untrack_finite_submission(&id);
                    }
                    LookupResult::Returned(val)
                        if matches!(
                            val.get("state").and_then(Value::as_str),
                            Some("Succeeded" | "Interrupted" | "TimedOut")
                        ) =>
                    {
                        if let Some(task_id) = val.get("task_id").and_then(Value::as_u64) {
                            emergency_stop.bind_finite_task_id(&id, task_id);
                            if matches!(
                                task_device::handbacks(client, task_id, None),
                                Ok(LookupResult::Returned(hb)) if hb["settled"] == true
                            ) {
                                emergency_stop.untrack_finite_submission(&id);
                            }
                        }
                    }
                    _ => {}
                }
            }
            Ok(task_response(outcome))
        },
    )
}

fn dispatch_lookup(task: &TaskHttp, lookup: Lookup, deadline: Instant) -> HttpResponse {
    dispatch_task(
        task.endpoint.as_deref(),
        &task.request,
        deadline,
        |client| onboard_task_query::lookup(client, lookup).map(task_response),
    )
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
        Err(error) if error.is::<EmergencyStopLatched>() => problem(
            423,
            "Emergency stop is latched. Clear E-Stop before starting or controlling motion.",
        ),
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
    request: &Request,
    origin: &str,
    control: Option<&Control>,
    emergency_stop: &EmergencyStop,
    dispatched_open_epoch: Option<u64>,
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
        request.path.as_str(),
        "/api/control/session" | "/api/control/session/pulse"
    ) {
        let Some(operator) = control else {
            return problem(404, "Robot Control is unavailable in this console.");
        };
        return control_session(
            request,
            origin,
            operator,
            emergency_stop,
            dispatched_open_epoch,
            deadline,
        );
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
        return control_operation(
            request,
            origin,
            operator,
            emergency_stop,
            dispatched_open_epoch,
            (category.0, category.1, tail),
            deadline,
        );
    }
    problem(404, "This console route is unavailable.")
}

fn simulation_reset(
    request: &Request,
    origin: &str,
    operator: &Control,
    actions: Option<&MotionActions>,
    number: &str,
    expected_open_epoch: Option<u64>,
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
    let until = match request.method.as_str() {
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
    match operator.simulation_reset(
        binding,
        number,
        until,
        target,
        expected_open_epoch,
        deadline,
    ) {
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
        Err(error) if error.is::<EmergencyStopLatched>() => problem(
            423,
            "Emergency stop is latched. Clear E-Stop before resetting simulation.",
        ),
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
    request: &Request,
    origin: &str,
    operator: &Control,
    emergency_stop: &EmergencyStop,
    dispatched_open_epoch: Option<u64>,
    deadline: Instant,
) -> HttpResponse {
    if request.header("Origin") != Some(origin) {
        return problem(403, "Control sessions require a request from this console.");
    }
    let Some(scope) = operator.session_scope(request.header("X-Control-Scope")) else {
        return problem(400, "Choose a configured control scope.");
    };
    match (request.method.as_str(), request.path.as_str()) {
        ("POST", "/api/control/session") => {
            let Some(admit) =
                dispatched_open_epoch.and_then(|epoch| emergency_stop.admit(epoch).ok())
            else {
                return problem(
                    423,
                    "Emergency stop is latched. Clear E-Stop before opening a control session.",
                );
            };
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
            match operator.open_in_epoch(scope, admit.epoch(), deadline) {
                Ok(Some(session)) => json_reply(201, session),
                Ok(None) => problem(
                    503,
                    "The selected control mode is unavailable on this target.",
                ),
                Err(error) if error.is::<EmergencyStopLatched>() => problem(
                    423,
                    "Emergency stop is latched. Clear E-Stop before opening a control session.",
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
            let Some(_admit) =
                dispatched_open_epoch.and_then(|epoch| emergency_stop.admit(epoch).ok())
            else {
                return problem(
                    423,
                    "Emergency stop is latched. Clear E-Stop before renewing a control session.",
                );
            };
            if !operator.owns(request.header("X-Control-Session"), scope) {
                return problem(403, "This request has no active control session.");
            }
            match operator.pulse(deadline) {
                Ok(active) => reply(204, "application/json", Vec::new()).with_header(
                    "X-Control-Grant-Active",
                    if active { "true" } else { "false" },
                ),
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
    request: &Request,
    path: &str,
    origin: &str,
    operator: &Control,
    deadline: Instant,
) -> HttpResponse {
    let Some(scope) = operator.scope(request.header("X-Control-Scope")) else {
        return problem(400, "Choose a configured control scope.");
    };
    let result = match request.method.as_str() {
        "GET" => {
            let Some(number) = operation_number(path) else {
                return problem(400, "Enter a valid original release number.");
            };
            query_control(
                request,
                operator,
                &scope.name,
                OperationKind::Release,
                number,
                deadline,
                || operator.query(scope, OperationKind::Release, number, deadline),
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
            if !operator.owns(request.header("X-Control-Session"), &scope.name) {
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
    request: &Request,
    socket: &Path,
    timeout: Duration,
    teaching_lookup: Option<&TeachingLookup>,
    playback: Option<&PlaybackDispatch>,
) -> HttpResponse {
    let Some(id) = request.path.strip_prefix(server::RECORDER_PATH) else {
        return problem(404, "This Recorder route is unavailable.");
    };
    if let Some((id, release)) = id.split_once("/teaching/") {
        let Some(control) = teaching_lookup else {
            return problem(404, "Teaching handback is unavailable in this console.");
        };
        return control_teaching(request, socket, timeout, id, release, control, playback);
    }
    let Some(id) = operation_number(id).filter(|id| *id > 0) else {
        return problem(400, "Enter a positive recording ID.");
    };
    let command = match request.method.as_str() {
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
    request: &Request,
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
    let save = match request.method.as_str() {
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
    request: &Request,
    origin: &str,
    operator: &Control,
    emergency_stop: &EmergencyStop,
    dispatched_open_epoch: Option<u64>,
    (route, expected_scope, path): (&str, &str, &str),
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
    let result = match request.method.as_str() {
        "GET" => query_control(
            request,
            operator,
            &scope.name,
            kind,
            number,
            deadline,
            || operator.query(scope, kind, number, deadline),
        ),
        "POST" => {
            let Some(_admit) =
                dispatched_open_epoch.and_then(|epoch| emergency_stop.admit(epoch).ok())
            else {
                return problem(
                    423,
                    "Emergency stop is latched. Clear E-Stop before issuing control operations.",
                );
            };
            if request.header("Origin") != Some(origin)
                || !operator.owns(request.header("X-Control-Session"), &scope.name)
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
        Err(error) if error.is::<EmergencyStopLatched>() => problem(
            423,
            "Emergency stop is latched. Clear E-Stop before issuing control operations.",
        ),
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
    request: &Request,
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
        ControlAction::JogAcquireMulti => {
            let joints: Vec<String> = serde_json::from_value(control_body(request)?)
                .map_err(|_| problem(400, "Supply a JSON array of joint names."))?;
            if joints.is_empty() || joints.iter().any(String::is_empty) {
                return Err(problem(400, "Select one or more non-empty joint names."));
            }
            Ok(JogOperation::AcquireMulti(joints))
        }
        ControlAction::JogPosition => control_body(request)?
            .as_f64()
            .map(JogOperation::Position)
            .ok_or_else(|| problem(400, "Enter a position in radians.")),
        ControlAction::JogPositions => {
            let targets: Vec<JointPosition> = serde_json::from_value(control_body(request)?)
                .map_err(|_| problem(400, "Supply a JSON array of joint position targets."))?;
            if targets.is_empty() {
                return Err(problem(400, "Supply at least one joint position target."));
            }
            Ok(JogOperation::Positions(targets))
        }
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

fn control_body(request: &Request) -> Result<Value, HttpResponse> {
    if request.header("Content-Type") != Some("application/json") {
        return Err(problem(415, "Use a JSON control request."));
    }
    serde_json::from_slice(&request.body).map_err(|_| problem(400, "Use a valid control request."))
}

fn query_control(
    request: &Request,
    operator: &Control,
    scope: &str,
    kind: OperationKind,
    number: u64,
    deadline: Instant,
    lookup: impl FnOnce() -> Result<Outcome>,
) -> Result<HttpResponse> {
    let token = request.header("X-Control-Session");
    if operator.owns(token, scope) {
        let (outcome, active) = operator.query_current(kind, number, deadline)?;
        return Ok(control_reply(outcome)?.with_header(
            "X-Control-Grant-Active",
            if active { "true" } else { "false" },
        ));
    }
    let response = control_reply(lookup()?)?;
    Ok(if token.is_some() {
        response.with_header("X-Control-Grant-Active", "false")
    } else {
        response
    })
}

fn control_reply(outcome: Outcome) -> Result<HttpResponse> {
    let mut bytes = serde_json::to_vec(&outcome)?;
    bytes.push(b'\n');
    Ok(reply(200, "application/json", bytes))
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

    #[test]
    fn body_self_test_rejects_unsampled_missing_duplicate_binding_mismatch_and_unconfigured() {
        let expected_joints: BTreeSet<String> =
            ["j1", "j2"].into_iter().map(String::from).collect();
        let expected = ("m3.2-body", &expected_joints);

        let all_unsampled = json!({
            "connected": true,
            "started": { "binding": "m3.2-body" },
            "feedback_fresh": true,
            "feedback": {
                "samples": [
                    [1, "j1", { "Fault": { "kind": "NotSampled", "detail": "outside scope" } }],
                    [2, "j2", { "Fault": { "kind": "NotSampled", "detail": "outside scope" } }],
                ]
            }
        });
        let (status, detail) = evaluate_body_self_test(&all_unsampled, Some(expected));
        assert_eq!(status, "warn");
        assert!(detail.contains("0/2 measured, 2 unsampled"));

        let partial = json!({
            "connected": true,
            "started": { "binding": "m3.2-body" },
            "feedback_fresh": true,
            "feedback": {
                "samples": [
                    [1, "j1", { "Measured": { "alarm": false, "torque_enabled": false } }],
                    [2, "j2", { "Fault": { "kind": "NotSampled", "detail": "outside scope" } }],
                ]
            }
        });
        assert_eq!(evaluate_body_self_test(&partial, Some(expected)).0, "warn");

        // Missing configured axis (only 1 of 2 reported) must NOT pass as 1/1.
        let missing_axis = json!({
            "connected": true,
            "started": { "binding": "m3.2-body" },
            "feedback_fresh": true,
            "feedback": {
                "samples": [
                    [1, "j1", { "Measured": { "alarm": false, "torque_enabled": false } }],
                ]
            }
        });
        let (miss_status, miss_detail) = evaluate_body_self_test(&missing_axis, Some(expected));
        assert_eq!(miss_status, "warn");
        assert!(miss_detail.contains("1/2 measured") && miss_detail.contains("1 missing"));

        // Duplicate axis ID must be rejected even if both names are present.
        let duplicate_id = json!({
            "connected": true,
            "started": { "binding": "m3.2-body" },
            "feedback_fresh": true,
            "feedback": {
                "samples": [
                    [1, "j1", { "Measured": { "alarm": false, "torque_enabled": false } }],
                    [1, "j2", { "Measured": { "alarm": false, "torque_enabled": false } }],
                ]
            }
        });
        let (dup_status, dup_detail) = evaluate_body_self_test(&duplicate_id, Some(expected));
        assert_eq!(dup_status, "warn");
        assert!(dup_detail.contains("1 duplicate/invalid"));

        // Missing observation binding must NOT pass even when joint names match.
        let missing_binding = json!({
            "connected": true,
            "feedback_fresh": true,
            "feedback": {
                "samples": [
                    [1, "j1", { "Measured": { "alarm": false, "torque_enabled": false } }],
                    [2, "j2", { "Measured": { "alarm": false, "torque_enabled": false } }],
                ]
            }
        });
        let (mb_status, mb_detail) = evaluate_body_self_test(&missing_binding, Some(expected));
        assert_eq!(mb_status, "warn");
        assert!(mb_detail.contains("missing observation binding"));

        // Mismatched observation binding must NOT pass even when joint names match.
        let wrong_binding = json!({
            "connected": true,
            "started": { "binding": "other-body" },
            "feedback_fresh": true,
            "feedback": {
                "samples": [
                    [1, "j1", { "Measured": { "alarm": false, "torque_enabled": false } }],
                    [2, "j2", { "Measured": { "alarm": false, "torque_enabled": false } }],
                ]
            }
        });
        let (wb_status, wb_detail) = evaluate_body_self_test(&wrong_binding, Some(expected));
        assert_eq!(wb_status, "warn");
        assert!(wb_detail.contains("binding mismatch"));

        // Measured samples missing finite position_rad or velocity_rad_per_s must NOT pass.
        let missing_kinematics = json!({
            "connected": true,
            "started": { "binding": "m3.2-body" },
            "feedback_fresh": true,
            "feedback": {
                "samples": [
                    [1, "j1", { "Measured": { "alarm": false, "torque_enabled": false } }],
                    [2, "j2", { "Measured": { "position_rad": 0.1, "alarm": false, "torque_enabled": false } }],
                ]
            }
        });
        let (mk_status, mk_detail) = evaluate_body_self_test(&missing_kinematics, Some(expected));
        assert_eq!(mk_status, "warn");
        assert!(mk_detail.contains("2 missing kinematics"));

        let healthy = json!({
            "connected": true,
            "started": { "binding": "m3.2-body" },
            "feedback_fresh": true,
            "feedback": {
                "samples": [
                    [1, "j1", { "Measured": { "position_rad": 0.0, "velocity_rad_per_s": 0.0, "alarm": false, "torque_enabled": false } }],
                    [2, "j2", { "Measured": { "position_rad": -0.25, "velocity_rad_per_s": 0.01, "alarm": false, "torque_enabled": false } }],
                ]
            }
        });
        // Without a configured expected binding + joint set, self-test cannot claim "pass".
        assert_eq!(evaluate_body_self_test(&healthy, None).0, "warn");
        assert_eq!(evaluate_body_self_test(&healthy, Some(expected)).0, "pass");
        assert_eq!(
            evaluate_body_self_test(&json!({"connected": false}), Some(expected)).0,
            "fail"
        );
    }

    #[test]
    fn emergency_stop_withdraws_motion_immediately_even_when_control_lock_is_contended() {
        // Route-level contended-lock regression (Control lock contended):
        // Idle timeout is 60s (far beyond the 220ms E-stop window) so ONLY explicit E-stop
        // triggers WithdrawSubmission for the original submission, followed by Task + Device
        // handback confirmation for a real held grant & generation (`settled == true`), all
        // while Control's active lock is held.
        use onboard_robot_control_sdk::Outcome as ControlOutcome;
        use onboard_skill_execution_sdk::execution::{
            DeviceAction, DeviceReceipt, ExecutionQuery, LocomotionOrigin,
        };
        use onboard_skill_execution_sdk::wire::{
            Operation as SkillOperation, Outcome as SkillOutcome, Reply as SkillReply,
            Request as SkillRequest,
        };
        use onboard_task_api::identity::{OperationKind, RequestId};
        use onboard_task_api::task::{TaskQuery, TaskReceipt, TaskRecord, TaskState};
        use onboard_task_api::wire::{Operation, Outcome, Reply, Request, read_frame, write_frame};
        use std::os::unix::net::UnixListener;
        use std::sync::atomic::{AtomicBool, Ordering};

        let dir = std::env::temp_dir().join(format!(
            "onboard-route-estop-contended-ctrl-{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let ctrl_sock = dir.join("control.sock");
        let task_sock = dir.join("task.sock");

        let req_id = RequestId {
            operation_id: "contended-estop-motion".into(),
            kind: OperationKind::SubmitTask as i32,
            ..Default::default()
        };
        let expected_submission = req_id.clone();

        let task_listener = UnixListener::bind(&task_sock).unwrap();
        let withdraw_fired_while_locked = Arc::new(AtomicBool::new(false));
        let handback_confirmed_while_locked = Arc::new(AtomicBool::new(false));
        let lock_still_held = Arc::new(AtomicBool::new(true));
        let withdraw_flag = Arc::clone(&withdraw_fired_while_locked);
        let handback_flag = Arc::clone(&handback_confirmed_while_locked);
        let held_flag = Arc::clone(&lock_still_held);
        let task_server = std::thread::spawn(move || {
            // Exchange 1: MUST be WithdrawSubmission for the exact original submission.
            let (mut s1, _) = task_listener.accept().unwrap();
            let req1 = read_frame::<Request>(&mut s1).unwrap();
            match req1.operation {
                Some(Operation::WithdrawSubmission(w))
                    if w.submission == Some(expected_submission) =>
                {
                    let reply = Reply {
                        outcome: Some(Outcome::TaskRecord(TaskRecord {
                            state: TaskState::Active as i32,
                            receipt: Some(TaskReceipt {
                                task_id: 42,
                                ..Default::default()
                            }),
                            executions: vec![99],
                            ..Default::default()
                        })),
                    };
                    write_frame(&mut s1, &reply).unwrap();
                    if held_flag.load(Ordering::SeqCst) {
                        withdraw_flag.store(true, Ordering::SeqCst);
                    }
                }
                other => panic!("expected WithdrawSubmission for original request, got {other:?}"),
            }
            drop(s1);

            // Exchange 2: Follow-up QueryTask(TaskId(42)) returning the real held execution 99.
            let (mut s2, _) = task_listener.accept().unwrap();
            let req2 = read_frame::<Request>(&mut s2).unwrap();
            match req2.operation {
                Some(Operation::QueryTask(q)) if q.query == Some(TaskQuery::TaskId(42)) => {
                    let reply = Reply {
                        outcome: Some(Outcome::TaskRecord(TaskRecord {
                            state: TaskState::Interrupted as i32,
                            receipt: Some(TaskReceipt {
                                task_id: 42,
                                ..Default::default()
                            }),
                            executions: vec![99],
                            ..Default::default()
                        })),
                    };
                    write_frame(&mut s2, &reply).unwrap();
                }
                other => panic!("expected QueryTask(TaskId(42)) for handback, got {other:?}"),
            }
            drop(s2);

            // Exchange 3: Device query for execution 99 returning real grant + same-generation
            // confirmed handback receipt (`grant=77, device_generation=3, handed_back=true`).
            let (mut s3, _) = task_listener.accept().unwrap();
            let req3 = read_frame::<SkillRequest>(&mut s3).unwrap();
            match req3.operation {
                Some(SkillOperation::Query(q)) if q.query == Some(ExecutionQuery::Device(99)) => {
                    let action = DeviceAction {
                        execution_id: 99,
                        revision: 1,
                        run_binding: "board".into(),
                        locomotion_origin: Some(LocomotionOrigin {
                            execution_id: 99,
                            revision: 1,
                        }),
                        acquisition: Some(DeviceReceipt {
                            outcome: serde_json::to_vec(&ControlOutcome::ManualLocomotionGranted {
                                grant: 77,
                                device_generation: 3,
                                binding: "board".into(),
                                resources: vec!["axis".into()],
                                mode: "walk".into(),
                            })
                            .unwrap(),
                            reason: String::new(),
                        }),
                        release: Some(DeviceReceipt {
                            outcome: serde_json::to_vec(&ControlOutcome::Closed {
                                grant: 77,
                                device_generation: Some(3),
                                handed_back: true,
                                world_reset_verified: false,
                                evidence: "measured stop".into(),
                            })
                            .unwrap(),
                            reason: String::new(),
                        }),
                        ..Default::default()
                    };
                    let reply = SkillReply {
                        outcome: Some(SkillOutcome::Device(action)),
                    };
                    write_frame(&mut s3, &reply).unwrap();
                    if held_flag.load(Ordering::SeqCst) {
                        handback_flag.store(true, Ordering::SeqCst);
                    }
                }
                other => panic!("expected ExecutionQuery::Device(99) for handback, got {other:?}"),
            }
        });

        let control_provider = Control::new(
            ControlClient::new(Duration::from_secs(2)).unwrap(),
            vec![control::Scope {
                name: "joint".into(),
                socket: ctrl_sock,
                binding: "board".into(),
                mode: "jog".into(),
            }],
            Duration::from_secs(5),
        )
        .unwrap();
        let motion_owner = crate::motion_session::Owner::new(
            &task_sock,
            Duration::from_secs(5),
            Duration::from_secs(60),
            Arc::default(),
        );
        let _ = motion_owner.open(req_id, "bipedal_walk").unwrap().unwrap();

        let control_http = ControlHttp {
            simulation_reset: false,
            provider: Some(control_provider),
            request: Mutex::new(()),
        };
        let task_http = TaskHttp {
            endpoint: Some(task_sock),
            simulation_model: None,
            request: Mutex::new(()),
            withdrawal: Arc::new(Mutex::new(())),
            handback: Mutex::new(()),
            motion: None,
            owner: Some(motion_owner),
            voice_commands: None,
        };

        // Hold Control's active lock on another thread until E-stop returns (explicit channel sync).
        let estop = EmergencyStop::default();
        let (locked_tx, locked_rx) = std::sync::mpsc::sync_channel(1);
        let (release_lock_tx, release_lock_rx) = std::sync::mpsc::sync_channel(1);
        let (status, payload, elapsed) = std::thread::scope(|s| {
            let held_flag_t = Arc::clone(&lock_still_held);
            let ctrl_ref = &control_http;
            s.spawn(move || {
                let _guard = ctrl_ref
                    .provider
                    .as_ref()
                    .unwrap()
                    .hold_active_lock_for_test();
                let _ = locked_tx.send(());
                let _ = release_lock_rx.recv();
                held_flag_t.store(false, Ordering::SeqCst);
            });
            locked_rx.recv().unwrap();

            let start = Instant::now();
            let (status, payload) = execute_emergency_stop(
                &estop,
                &control_http,
                &task_http,
                start + Duration::from_millis(220),
            );
            let elapsed = start.elapsed();
            let _ = release_lock_tx.send(());
            (status, payload, elapsed)
        });

        assert!(
            withdraw_fired_while_locked.load(Ordering::SeqCst),
            "WithdrawSubmission must fire immediately while Control lock is still held"
        );
        assert!(
            handback_confirmed_while_locked.load(Ordering::SeqCst),
            "Same-generation device handback receipt must be confirmed while Control lock is still held"
        );
        assert_eq!(payload["withdrew_motion"], true);
        assert_eq!(payload["motion_release"], "confirmed_released");
        assert_eq!(payload["control_release"], "unconfirmed_timeout");
        assert_eq!(status, 504);
        assert!(
            elapsed < Duration::from_millis(320),
            "Contended Control lock must not overrun shared deadline (elapsed={elapsed:?})"
        );

        task_server.join().unwrap();
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn emergency_stop_keeps_motion_unconfirmed_without_same_generation_handback_receipt() {
        // Real held locomotion execution (`grant=77, device_generation=3`) must stay unconfirmed
        // (`requested_pending`, HTTP 202) when the release receipt is missing or reports a
        // mismatched device generation.
        use onboard_robot_control_sdk::Outcome as ControlOutcome;
        use onboard_skill_execution_sdk::execution::{
            DeviceAction, DeviceReceipt, ExecutionQuery, LocomotionOrigin,
        };
        use onboard_skill_execution_sdk::wire::{
            Operation as SkillOperation, Outcome as SkillOutcome, Reply as SkillReply,
            Request as SkillRequest,
        };
        use onboard_task_api::identity::{OperationKind, RequestId};
        use onboard_task_api::task::{TaskQuery, TaskReceipt, TaskRecord, TaskState};
        use onboard_task_api::wire::{Operation, Outcome, Reply, Request, read_frame, write_frame};
        use std::os::unix::net::UnixListener;
        use std::sync::atomic::{AtomicBool, Ordering};

        for (case_name, release_receipt) in [
            ("missing_release", None),
            (
                "wrong_generation",
                Some(DeviceReceipt {
                    outcome: serde_json::to_vec(&ControlOutcome::Closed {
                        grant: 77,
                        device_generation: Some(4),
                        handed_back: true,
                        world_reset_verified: false,
                        evidence: "wrong generation".into(),
                    })
                    .unwrap(),
                    reason: String::new(),
                }),
            ),
        ] {
            let dir = std::env::temp_dir().join(format!(
                "onboard-route-estop-motion-unconfirmed-{case_name}-{}",
                std::process::id()
            ));
            let _ = std::fs::remove_dir_all(&dir);
            std::fs::create_dir_all(&dir).unwrap();
            let task_sock = dir.join("task.sock");

            let req_id = RequestId {
                operation_id: format!("motion-unconfirmed-{case_name}"),
                kind: OperationKind::SubmitTask as i32,
                ..Default::default()
            };
            let expected_submission = req_id.clone();

            let task_listener = UnixListener::bind(&task_sock).unwrap();
            task_listener.set_nonblocking(true).unwrap();
            let stop_server = Arc::new(AtomicBool::new(false));
            let stop_srv = Arc::clone(&stop_server);
            let saw_device_query = Arc::new(AtomicBool::new(false));
            let saw_dev = Arc::clone(&saw_device_query);
            let task_server = std::thread::spawn(move || {
                let mut expect_device = false;
                while !stop_srv.load(Ordering::SeqCst) {
                    let mut stream = match task_listener.accept() {
                        Ok((stream, _)) => stream,
                        Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                            std::thread::sleep(Duration::from_millis(5));
                            continue;
                        }
                        Err(_) => break,
                    };
                    stream.set_nonblocking(false).unwrap();
                    if expect_device {
                        expect_device = false;
                        let req = read_frame::<SkillRequest>(&mut stream).unwrap();
                        assert!(matches!(
                            req.operation,
                            Some(SkillOperation::Query(q)) if q.query == Some(ExecutionQuery::Device(99))
                        ));
                        saw_dev.store(true, Ordering::SeqCst);
                        let action = DeviceAction {
                            execution_id: 99,
                            revision: 1,
                            run_binding: "board".into(),
                            locomotion_origin: Some(LocomotionOrigin {
                                execution_id: 99,
                                revision: 1,
                            }),
                            acquisition: Some(DeviceReceipt {
                                outcome: serde_json::to_vec(
                                    &ControlOutcome::ManualLocomotionGranted {
                                        grant: 77,
                                        device_generation: 3,
                                        binding: "board".into(),
                                        resources: vec!["axis".into()],
                                        mode: "walk".into(),
                                    },
                                )
                                .unwrap(),
                                reason: String::new(),
                            }),
                            release: release_receipt.clone(),
                            ..Default::default()
                        };
                        write_frame(
                            &mut stream,
                            &SkillReply {
                                outcome: Some(SkillOutcome::Device(action)),
                            },
                        )
                        .unwrap();
                        continue;
                    }
                    let req = read_frame::<Request>(&mut stream).unwrap();
                    match req.operation {
                        Some(Operation::WithdrawSubmission(w))
                            if w.submission == Some(expected_submission.clone()) =>
                        {
                            write_frame(
                                &mut stream,
                                &Reply {
                                    outcome: Some(Outcome::TaskRecord(TaskRecord {
                                        state: TaskState::Active as i32,
                                        receipt: Some(TaskReceipt {
                                            task_id: 42,
                                            ..Default::default()
                                        }),
                                        executions: vec![99],
                                        ..Default::default()
                                    })),
                                },
                            )
                            .unwrap();
                        }
                        Some(Operation::QueryTask(q)) if q.query == Some(TaskQuery::TaskId(42)) => {
                            expect_device = true;
                            write_frame(
                                &mut stream,
                                &Reply {
                                    outcome: Some(Outcome::TaskRecord(TaskRecord {
                                        state: TaskState::Interrupted as i32,
                                        receipt: Some(TaskReceipt {
                                            task_id: 42,
                                            ..Default::default()
                                        }),
                                        executions: vec![99],
                                        ..Default::default()
                                    })),
                                },
                            )
                            .unwrap();
                        }
                        other => panic!("{case_name}: unexpected request {other:?}"),
                    }
                }
            });

            let motion_owner = crate::motion_session::Owner::new(
                &task_sock,
                Duration::from_secs(2),
                Duration::from_secs(60),
                Arc::default(),
            );
            let _ = motion_owner.open(req_id, "bipedal_walk").unwrap().unwrap();

            let control_http = ControlHttp {
                simulation_reset: false,
                provider: None,
                request: Mutex::new(()),
            };
            let task_http = TaskHttp {
                endpoint: Some(task_sock),
                simulation_model: None,
                request: Mutex::new(()),
                withdrawal: Arc::new(Mutex::new(())),
                handback: Mutex::new(()),
                motion: None,
                owner: Some(motion_owner),
                voice_commands: None,
            };

            let estop = EmergencyStop::default();
            let (status, payload) = execute_emergency_stop(
                &estop,
                &control_http,
                &task_http,
                Instant::now() + Duration::from_millis(180),
            );
            assert!(
                saw_device_query.load(Ordering::SeqCst),
                "{case_name}: must query execution 99 handback receipt"
            );
            assert_eq!(
                payload["motion_release"], "requested_pending",
                "{case_name}: must remain unconfirmed without matching same-generation receipt"
            );
            assert_eq!(payload["ok"], false, "{case_name}: ok must be false");
            assert_eq!(status, 202, "{case_name}: must return HTTP 202 pending");

            stop_server.store(true, Ordering::SeqCst);
            task_server.join().unwrap();
            let _ = std::fs::remove_dir_all(&dir);
        }
    }

    #[test]
    fn emergency_stop_bounds_motion_wait_when_state_lock_is_contended_after_withdrawal_starts() {
        // Post-withdrawal re-lock contention regression:
        // Initial state-lock acquisition in force_withdraw_all succeeds immediately and marks
        // withdrawal, WithdrawSubmission completes, and ONLY AFTER entering the wait loop for
        // handback does another thread hold Motion's state lock for 600ms (past the 220ms budget).
        // Because force_withdraw_all waits on a separate uncontended progress condvar and re-locks
        // state only via lock_until(deadline), execute_emergency_stop MUST still exit on budget.
        use onboard_task_api::identity::{OperationKind, RequestId};
        use onboard_task_api::task::{TaskQuery, TaskReceipt, TaskRecord, TaskState};
        use onboard_task_api::wire::{Operation, Outcome, Reply, Request, read_frame, write_frame};
        use std::os::unix::net::UnixListener;
        use std::sync::atomic::{AtomicBool, Ordering};

        let dir = std::env::temp_dir().join(format!(
            "onboard-route-estop-post-withdraw-lock-{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let task_sock = dir.join("task.sock");

        let req_id = RequestId {
            operation_id: "post-withdraw-contended".into(),
            kind: OperationKind::SubmitTask as i32,
            ..Default::default()
        };
        let expected_submission = req_id.clone();

        let motion_owner = crate::motion_session::Owner::new(
            &task_sock,
            Duration::from_secs(2),
            Duration::from_secs(60),
            Arc::default(),
        );
        let _ = motion_owner.open(req_id, "bipedal_walk").unwrap().unwrap();

        let task_listener = UnixListener::bind(&task_sock).unwrap();
        let post_withdraw_lock_taken = Arc::new(AtomicBool::new(false));
        let lock_taken_flag = Arc::clone(&post_withdraw_lock_taken);
        let (release_lock_tx, release_lock_rx) = std::sync::mpsc::sync_channel::<()>(1);
        let owner_for_server = motion_owner.clone();
        let task_server = std::thread::spawn(move || {
            // Exchange 1: WithdrawSubmission arrives with ZERO prior lock contention.
            let (mut s1, _) = task_listener.accept().unwrap();
            let req1 = read_frame::<Request>(&mut s1).unwrap();
            assert!(matches!(
                req1.operation,
                Some(Operation::WithdrawSubmission(w)) if w.submission == Some(expected_submission)
            ));
            write_frame(
                &mut s1,
                &Reply {
                    outcome: Some(Outcome::TaskRecord(TaskRecord {
                        state: TaskState::Active as i32,
                        receipt: Some(TaskReceipt {
                            task_id: 42,
                            ..Default::default()
                        }),
                        executions: vec![99],
                        ..Default::default()
                    })),
                },
            )
            .unwrap();
            drop(s1);

            // Exchange 2: Worker observed withdrawn_task=42 and is now querying handback while
            // force_withdraw_all is in its post-withdrawal wait loop. Wait on the deterministic
            // withdrawal-observed condition, then acquire Motion's state lock until E-stop returns.
            let (mut s2, _) = task_listener.accept().unwrap();
            let req2 = read_frame::<Request>(&mut s2).unwrap();
            assert!(matches!(
                req2.operation,
                Some(Operation::QueryTask(q)) if q.query == Some(TaskQuery::TaskId(42))
            ));
            assert!(
                owner_for_server.wait_until_stop_observed_withdrawal(Duration::from_secs(2)),
                "force_withdraw_all must observe withdrawn_task before contender acquires lock"
            );
            let _guard = owner_for_server.hold_state_lock_for_test();
            lock_taken_flag.store(true, Ordering::SeqCst);
            let _ = release_lock_rx.recv();
            drop(_guard);
            let _ = write_frame(
                &mut s2,
                &Reply {
                    outcome: Some(Outcome::TaskRecord(TaskRecord {
                        state: TaskState::Active as i32,
                        receipt: Some(TaskReceipt {
                            task_id: 42,
                            ..Default::default()
                        }),
                        executions: vec![99],
                        ..Default::default()
                    })),
                },
            );
        });

        let control_http = ControlHttp {
            simulation_reset: false,
            provider: None,
            request: Mutex::new(()),
        };
        let task_http = TaskHttp {
            endpoint: Some(task_sock),
            simulation_model: None,
            request: Mutex::new(()),
            withdrawal: Arc::new(Mutex::new(())),
            handback: Mutex::new(()),
            motion: None,
            owner: Some(motion_owner),
            voice_commands: None,
        };

        let estop = EmergencyStop::default();
        let start = Instant::now();
        let (status, payload) = execute_emergency_stop(
            &estop,
            &control_http,
            &task_http,
            start + Duration::from_millis(220),
        );
        let elapsed = start.elapsed();
        let _ = release_lock_tx.send(());

        assert!(
            post_withdraw_lock_taken.load(Ordering::SeqCst),
            "Contender must have acquired Motion state lock during the post-withdrawal wait loop"
        );
        assert_eq!(payload["withdrew_motion"], true);
        assert_eq!(payload["motion_release"], "requested_pending");
        assert_eq!(payload["ok"], false);
        assert_eq!(status, 202);
        assert!(
            elapsed < Duration::from_millis(320),
            "Post-withdrawal state-lock contention must not overrun shared deadline (elapsed={elapsed:?})"
        );

        task_server.join().unwrap();
        let _ = std::fs::remove_dir_all(&dir);
    }

    fn read_next_control_request_or_clean_eof(
        stream: &mut std::os::unix::net::UnixStream,
    ) -> std::io::Result<Option<onboard_robot_control_sdk::Request>> {
        use std::io::Read;
        let mut first = [0u8; 1];
        loop {
            match stream.read(&mut first) {
                Ok(0) => return Ok(None),
                Ok(1) => {
                    let mut chained = std::io::Cursor::new(first).chain(stream);
                    return onboard_robot_control_sdk::read_request(&mut chained).map(Some);
                }
                Ok(_) => unreachable!(),
                Err(err) if err.kind() == std::io::ErrorKind::Interrupted => continue,
                Err(err) => return Err(err),
            }
        }
    }

    #[test]
    fn emergency_stop_closes_control_immediately_even_when_motion_lock_is_contended() {
        // Symmetric route-level contended-lock regression (Motion lock contended):
        // Even while Motion's state lock is held for 600ms, execute_emergency_stop must close
        // Control's owning client connection (verified by real server-side EOF on conn_a),
        // confirm same-grant + same-generation handback, AND bound the contended Motion leg
        // to the shared 220ms deadline instead of hanging.
        use onboard_robot_control_sdk::{
            BootTime, JointControl, JointLimit, Outcome, Request, read_request, write_outcome,
        };
        use onboard_task_api::identity::{OperationKind, RequestId};
        use std::os::unix::net::UnixListener;
        use std::sync::atomic::{AtomicBool, Ordering};

        let dir = std::env::temp_dir().join(format!(
            "onboard-route-estop-contended-motion-{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let ctrl_sock = dir.join("control.sock");
        let task_sock = dir.join("task.sock");

        let ctrl_listener = UnixListener::bind(&ctrl_sock).unwrap();
        let conn_a_closed_by_client = Arc::new(AtomicBool::new(false));
        let control_closed_while_locked = Arc::new(AtomicBool::new(false));
        let motion_lock_still_held = Arc::new(AtomicBool::new(true));
        let eof_flag = Arc::clone(&conn_a_closed_by_client);
        let closed_flag = Arc::clone(&control_closed_while_locked);
        let held_flag = Arc::clone(&motion_lock_still_held);
        let ctrl_server = std::thread::spawn(move || {
            let mut conn_a_watcher = None;
            for stream in ctrl_listener.incoming() {
                let Ok(mut stream) = stream else { break };
                let Ok(req) = read_request(&mut stream) else {
                    continue;
                };
                match req {
                    Request::QueryMode { binding, mode } => {
                        let resp = Outcome::Mode {
                            binding,
                            mode,
                            model_sha256: None,
                            joint_control: Some(JointControl {
                                limits: vec![JointLimit {
                                    joint: "axis".into(),
                                    min_rad: -1.0,
                                    max_rad: 1.0,
                                }],
                                grant_until: Some(BootTime {
                                    boot: "board".into(),
                                    ns: 10_000,
                                }),
                            }),
                            gimbal_control: None,
                            walk_control: None,
                            teaching_control: None,
                        };
                        write_outcome(&mut stream, &resp).unwrap();
                        if let Ok(Request::Acquire { number: 7, .. }) = read_request(&mut stream) {
                            let granted = Outcome::Granted {
                                grant: 9,
                                device_generation: 1,
                                binding: "board".into(),
                                mode: "jog".into(),
                                resources: vec!["axis".into()],
                                until: BootTime {
                                    boot: "board".into(),
                                    ns: 10_000,
                                },
                            };
                            write_outcome(&mut stream, &granted).unwrap();
                            // Do NOT close conn_a on the server side; set EOF ONLY on a genuine
                            // `Ok(0)` read from conn_a (never on another frame or I/O error).
                            let eof_inner = Arc::clone(&eof_flag);
                            conn_a_watcher = Some(std::thread::spawn(move || {
                                match read_next_control_request_or_clean_eof(&mut stream) {
                                    Ok(None) => eof_inner.store(true, Ordering::SeqCst),
                                    Ok(Some(req)) => panic!(
                                        "expected clean EOF on conn_a, received unexpected request: {req:?}"
                                    ),
                                    Err(err) => panic!(
                                        "expected clean EOF on conn_a, got read error: {err}"
                                    ),
                                }
                            }));
                        }
                    }
                    Request::QueryAcquire { number: 7 } => {
                        if !eof_flag.load(Ordering::SeqCst) {
                            let still_granted = Outcome::Granted {
                                grant: 9,
                                device_generation: 1,
                                binding: "board".into(),
                                mode: "jog".into(),
                                resources: vec!["axis".into()],
                                until: BootTime {
                                    boot: "board".into(),
                                    ns: 10_000,
                                },
                            };
                            write_outcome(&mut stream, &still_granted).unwrap();
                            continue;
                        }
                        let closed = Outcome::Closed {
                            grant: 9,
                            device_generation: Some(1),
                            handed_back: true,
                            world_reset_verified: false,
                            evidence: "handed back after client EOF".into(),
                        };
                        write_outcome(&mut stream, &closed).unwrap();
                        if held_flag.load(Ordering::SeqCst) {
                            closed_flag.store(true, Ordering::SeqCst);
                        }
                        break;
                    }
                    other => panic!("unexpected control request: {other:?}"),
                }
            }
            if let Some(watcher) = conn_a_watcher {
                watcher.join().unwrap();
            }
        });

        let control_provider = Control::new(
            ControlClient::new(Duration::from_secs(2)).unwrap(),
            vec![control::Scope {
                name: "joint".into(),
                socket: ctrl_sock,
                binding: "board".into(),
                mode: "jog".into(),
            }],
            Duration::from_secs(5),
        )
        .unwrap();
        let _ = control_provider
            .open("joint", Instant::now() + Duration::from_secs(2))
            .unwrap()
            .unwrap();
        let _ = control_provider
            .jog(
                7,
                control::JogOperation::Acquire("axis".into()),
                Instant::now() + Duration::from_secs(2),
            )
            .unwrap();

        let motion_owner = crate::motion_session::Owner::new(
            &task_sock,
            Duration::from_secs(5),
            Duration::from_secs(60),
            Arc::default(),
        );
        let req_id = RequestId {
            operation_id: "contended-motion-lock".into(),
            kind: OperationKind::SubmitTask as i32,
            ..Default::default()
        };
        let _ = motion_owner.open(req_id, "bipedal_walk").unwrap().unwrap();

        let control_http = ControlHttp {
            simulation_reset: false,
            provider: Some(control_provider),
            request: Mutex::new(()),
        };
        let task_http = TaskHttp {
            endpoint: Some(task_sock),
            simulation_model: None,
            request: Mutex::new(()),
            withdrawal: Arc::new(Mutex::new(())),
            handback: Mutex::new(()),
            motion: None,
            owner: Some(motion_owner),
            voice_commands: None,
        };

        // Hold Motion's state lock on another thread until E-stop returns (explicit channel sync).
        let estop = EmergencyStop::default();
        let (locked_tx, locked_rx) = std::sync::mpsc::sync_channel(1);
        let (release_lock_tx, release_lock_rx) = std::sync::mpsc::sync_channel(1);
        let (status, payload, elapsed) = std::thread::scope(|s| {
            let held_flag_t = Arc::clone(&motion_lock_still_held);
            let task_ref = &task_http;
            s.spawn(move || {
                let _guard = task_ref.owner.as_ref().unwrap().hold_state_lock_for_test();
                let _ = locked_tx.send(());
                let _ = release_lock_rx.recv();
                held_flag_t.store(false, Ordering::SeqCst);
            });
            locked_rx.recv().unwrap();

            let start = Instant::now();
            let (status, payload) = execute_emergency_stop(
                &estop,
                &control_http,
                &task_http,
                start + Duration::from_millis(220),
            );
            let elapsed = start.elapsed();
            let _ = release_lock_tx.send(());
            (status, payload, elapsed)
        });

        assert!(
            conn_a_closed_by_client.load(Ordering::SeqCst),
            "force_close_all must actually drop the owning client connection (EOF on conn_a)"
        );
        assert!(
            control_closed_while_locked.load(Ordering::SeqCst),
            "Control release must fire immediately while Motion lock is still held"
        );
        assert_eq!(payload["control_release"], "confirmed_released");
        assert_eq!(payload["motion_release"], "unconfirmed_timeout");
        assert_eq!(status, 504);
        assert!(
            elapsed < Duration::from_millis(320),
            "Contended Motion lock must not overrun shared deadline (elapsed={elapsed:?})"
        );

        ctrl_server.join().unwrap();
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn emergency_stop_does_not_treat_extra_frame_on_open_control_connection_as_eof() {
        // Strict EOF gate negative test:
        // While conn_a remains open and receives another valid framed request (`Submit(Hold)`),
        // `read_next_control_request_or_clean_eof` MUST NOT treat that frame as EOF (`Ok(0)`).
        // The server keeps returning `Outcome::Granted` on `QueryAcquire(7)`, so
        // `execute_emergency_stop` stays `requested_pending` (HTTP 202, ok=false) within budget.
        // Only after the server finishes replying and the client worker genuinely drops conn_a
        // does `Ok(0)` EOF flip `conn_a_closed_by_client = true`.
        use onboard_robot_control_sdk::{
            BootTime, JointControl, JointLimit, Operation, OperationKind, Outcome, Request,
            read_request, write_outcome,
        };
        use std::os::unix::net::UnixListener;
        use std::sync::atomic::{AtomicBool, Ordering};

        let dir = std::env::temp_dir().join(format!(
            "onboard-route-estop-ctrl-extra-frame-{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let ctrl_sock = dir.join("control.sock");

        let ctrl_listener = UnixListener::bind(&ctrl_sock).unwrap();
        ctrl_listener.set_nonblocking(true).unwrap();
        let stop_server = Arc::new(AtomicBool::new(false));
        let stop_srv = Arc::clone(&stop_server);
        let saw_next_frame = Arc::new(AtomicBool::new(false));
        let saw_next_srv = Arc::clone(&saw_next_frame);
        let saw_query = Arc::new(AtomicBool::new(false));
        let saw_q = Arc::clone(&saw_query);
        let conn_a_eof = Arc::new(AtomicBool::new(false));
        let eof_srv = Arc::clone(&conn_a_eof);
        let (frame_tx, frame_rx) = std::sync::mpsc::sync_channel::<()>(1);
        let (release_tx, release_rx) = std::sync::mpsc::sync_channel::<()>(1);

        let ctrl_server = std::thread::spawn(move || {
            let mut conn_a_watcher = None;
            let mut release_rx = Some(release_rx);
            let mut frame_tx = Some(frame_tx);
            while !stop_srv.load(Ordering::SeqCst) {
                let mut stream = match ctrl_listener.accept() {
                    Ok((stream, _)) => stream,
                    Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                        std::thread::sleep(Duration::from_millis(5));
                        continue;
                    }
                    Err(_) => break,
                };
                stream.set_nonblocking(false).unwrap();
                let Ok(req) = read_request(&mut stream) else {
                    continue;
                };
                match req {
                    Request::QueryMode { binding, mode } => {
                        write_outcome(
                            &mut stream,
                            &Outcome::Mode {
                                binding,
                                mode,
                                model_sha256: None,
                                joint_control: Some(JointControl {
                                    limits: vec![JointLimit {
                                        joint: "axis".into(),
                                        min_rad: -1.0,
                                        max_rad: 1.0,
                                    }],
                                    grant_until: Some(BootTime {
                                        boot: "board".into(),
                                        ns: 10_000,
                                    }),
                                }),
                                gimbal_control: None,
                                walk_control: None,
                                teaching_control: None,
                            },
                        )
                        .unwrap();
                        if let Ok(Request::Acquire { number: 7, .. }) = read_request(&mut stream) {
                            write_outcome(
                                &mut stream,
                                &Outcome::Granted {
                                    grant: 9,
                                    device_generation: 1,
                                    binding: "board".into(),
                                    mode: "jog".into(),
                                    resources: vec!["axis".into()],
                                    until: BootTime {
                                        boot: "board".into(),
                                        ns: 10_000,
                                    },
                                },
                            )
                            .unwrap();
                            let eof_inner = Arc::clone(&eof_srv);
                            let saw_next = Arc::clone(&saw_next_srv);
                            let rel_rx = release_rx.take().unwrap();
                            let f_tx = frame_tx.take().unwrap();
                            conn_a_watcher = Some(std::thread::spawn(move || {
                                // First read receives a valid next frame while conn_a stays open
                                // (jog checks live acquire state over conn_a before submitting).
                                match read_next_control_request_or_clean_eof(&mut stream) {
                                    Ok(Some(Request::Query(Operation {
                                        kind: OperationKind::Acquire,
                                        number: 7,
                                    }))) => {
                                        saw_next.store(true, Ordering::SeqCst);
                                        let _ = f_tx.send(());
                                    }
                                    other => panic!(
                                        "expected live next Query(Acquire 7) frame on open conn_a, got {other:?}"
                                    ),
                                }
                                // Keep conn_a open until E-stop completes; EOF must remain false.
                                let _ = rel_rx.recv();
                                let _ = write_outcome(
                                    &mut stream,
                                    &Outcome::Denied("cancelled by stop".into()),
                                );
                                // Now wait for genuine `Ok(0)` EOF once the worker drops conn_a.
                                match read_next_control_request_or_clean_eof(&mut stream) {
                                    Ok(None) => eof_inner.store(true, Ordering::SeqCst),
                                    other => panic!(
                                        "expected genuine Ok(0) EOF after close, got {other:?}"
                                    ),
                                }
                            }));
                        }
                    }
                    Request::QueryAcquire { number: 7 } => {
                        saw_q.store(true, Ordering::SeqCst);
                        let reply = if eof_srv.load(Ordering::SeqCst) {
                            Outcome::Closed {
                                grant: 9,
                                device_generation: Some(1),
                                handed_back: true,
                                world_reset_verified: false,
                                evidence: "handed back after genuine EOF".into(),
                            }
                        } else {
                            Outcome::Granted {
                                grant: 9,
                                device_generation: 1,
                                binding: "board".into(),
                                mode: "jog".into(),
                                resources: vec!["axis".into()],
                                until: BootTime {
                                    boot: "board".into(),
                                    ns: 10_000,
                                },
                            }
                        };
                        let _ = write_outcome(&mut stream, &reply);
                    }
                    other => panic!("unexpected control request: {other:?}"),
                }
            }
            if let Some(watcher) = conn_a_watcher {
                watcher.join().unwrap();
            }
        });

        let control_provider = Control::new(
            ControlClient::new(Duration::from_secs(2)).unwrap(),
            vec![control::Scope {
                name: "joint".into(),
                socket: ctrl_sock,
                binding: "board".into(),
                mode: "jog".into(),
            }],
            Duration::from_secs(5),
        )
        .unwrap();
        let _ = control_provider
            .open("joint", Instant::now() + Duration::from_secs(2))
            .unwrap()
            .unwrap();
        let _ = control_provider
            .jog(
                7,
                control::JogOperation::Acquire("axis".into()),
                Instant::now() + Duration::from_secs(2),
            )
            .unwrap();

        let control_http = ControlHttp {
            simulation_reset: false,
            provider: Some(control_provider),
            request: Mutex::new(()),
        };
        let task_http = TaskHttp {
            endpoint: None,
            simulation_model: None,
            request: Mutex::new(()),
            withdrawal: Arc::new(Mutex::new(())),
            handback: Mutex::new(()),
            motion: None,
            owner: None,
            voice_commands: None,
        };

        let (status, payload, elapsed, eof_during_estop) = std::thread::scope(|s| {
            let ctrl_ref = &control_http;
            let inflight = s.spawn(move || {
                ctrl_ref.provider.as_ref().unwrap().jog(
                    8,
                    control::JogOperation::Hold,
                    Instant::now() + Duration::from_secs(2),
                )
            });
            // Wait until the server confirms the live next frame arrived on open conn_a.
            frame_rx.recv_timeout(Duration::from_secs(2)).unwrap();

            let estop = EmergencyStop::default();
            let start = Instant::now();
            let (status, payload) = execute_emergency_stop(
                &estop,
                &control_http,
                &task_http,
                start + Duration::from_millis(220),
            );
            let elapsed = start.elapsed();
            let eof_during_estop = conn_a_eof.load(Ordering::SeqCst);

            // Release the held reply so the Control worker drops conn_a and triggers true EOF.
            let _ = release_tx.send(());
            let _ = inflight.join();
            (status, payload, elapsed, eof_during_estop)
        });

        assert!(
            saw_next_frame.load(Ordering::SeqCst),
            "conn_a must have received the live next framed Request"
        );
        assert!(
            !eof_during_estop,
            "Receiving another valid frame on open conn_a must NOT flip EOF"
        );
        assert!(
            saw_query.load(Ordering::SeqCst),
            "force_close_all must poll QueryAcquire(7)"
        );
        assert_eq!(payload["control_release"], "requested_pending");
        assert_eq!(payload["ok"], false);
        assert_eq!(status, 202);
        assert!(
            elapsed < Duration::from_millis(320),
            "Open conn_a with extra frame must remain bounded by deadline (elapsed={elapsed:?})"
        );

        stop_server.store(true, Ordering::SeqCst);
        ctrl_server.join().unwrap();
        assert!(
            conn_a_eof.load(Ordering::SeqCst),
            "Genuine Ok(0) EOF must be observed once the Control worker drops conn_a"
        );
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn emergency_stop_rejects_wrong_generation_missing_generation_and_open_control_grant() {
        // After observing Granted { grant: 9, device_generation: 1 }, execute_emergency_stop MUST
        // NOT report confirmed_released when QueryAcquire returns:
        //   1. Closed with a wrong device_generation (`Some(2)`),
        //   2. Closed with a missing device_generation (`None`), or
        //   3. Granted (owning grant not yet withdrawn/closed by provider).
        use onboard_robot_control_sdk::{
            BootTime, JointControl, JointLimit, Outcome, Request, read_request, write_outcome,
        };
        use std::os::unix::net::UnixListener;
        use std::sync::atomic::{AtomicBool, Ordering};

        let cases: [(&str, Outcome); 3] = [
            (
                "wrong_generation",
                Outcome::Closed {
                    grant: 9,
                    device_generation: Some(2),
                    handed_back: true,
                    world_reset_verified: false,
                    evidence: "stale generation".into(),
                },
            ),
            (
                "missing_generation",
                Outcome::Closed {
                    grant: 9,
                    device_generation: None,
                    handed_back: true,
                    world_reset_verified: false,
                    evidence: "missing generation".into(),
                },
            ),
            (
                "still_granted",
                Outcome::Granted {
                    grant: 9,
                    device_generation: 1,
                    binding: "board".into(),
                    mode: "jog".into(),
                    resources: vec!["axis".into()],
                    until: BootTime {
                        boot: "board".into(),
                        ns: 10_000,
                    },
                },
            ),
        ];

        for (case_name, query_reply) in cases {
            let dir = std::env::temp_dir().join(format!(
                "onboard-route-estop-ctrl-negative-{case_name}-{}",
                std::process::id()
            ));
            let _ = std::fs::remove_dir_all(&dir);
            std::fs::create_dir_all(&dir).unwrap();
            let ctrl_sock = dir.join("control.sock");

            let ctrl_listener = UnixListener::bind(&ctrl_sock).unwrap();
            ctrl_listener.set_nonblocking(true).unwrap();
            let stop_server = Arc::new(AtomicBool::new(false));
            let stop_srv = Arc::clone(&stop_server);
            let saw_query = Arc::new(AtomicBool::new(false));
            let saw_q = Arc::clone(&saw_query);
            let ctrl_server = std::thread::spawn(move || {
                let mut _conn_a = None;
                while !stop_srv.load(Ordering::SeqCst) {
                    let mut stream = match ctrl_listener.accept() {
                        Ok((stream, _)) => stream,
                        Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                            std::thread::sleep(Duration::from_millis(5));
                            continue;
                        }
                        Err(_) => break,
                    };
                    stream.set_nonblocking(false).unwrap();
                    let Ok(req) = read_request(&mut stream) else {
                        continue;
                    };
                    match req {
                        Request::QueryMode { binding, mode } => {
                            write_outcome(
                                &mut stream,
                                &Outcome::Mode {
                                    binding,
                                    mode,
                                    model_sha256: None,
                                    joint_control: Some(JointControl {
                                        limits: vec![JointLimit {
                                            joint: "axis".into(),
                                            min_rad: -1.0,
                                            max_rad: 1.0,
                                        }],
                                        grant_until: Some(BootTime {
                                            boot: "board".into(),
                                            ns: 10_000,
                                        }),
                                    }),
                                    gimbal_control: None,
                                    walk_control: None,
                                    teaching_control: None,
                                },
                            )
                            .unwrap();
                            if let Ok(Request::Acquire { number: 7, .. }) =
                                read_request(&mut stream)
                            {
                                write_outcome(
                                    &mut stream,
                                    &Outcome::Granted {
                                        grant: 9,
                                        device_generation: 1,
                                        binding: "board".into(),
                                        mode: "jog".into(),
                                        resources: vec!["axis".into()],
                                        until: BootTime {
                                            boot: "board".into(),
                                            ns: 10_000,
                                        },
                                    },
                                )
                                .unwrap();
                                _conn_a = Some(stream);
                            }
                        }
                        Request::QueryAcquire { number: 7 } => {
                            saw_q.store(true, Ordering::SeqCst);
                            let _ = write_outcome(&mut stream, &query_reply);
                        }
                        other => panic!("{case_name}: unexpected control request: {other:?}"),
                    }
                }
            });

            let control_provider = Control::new(
                ControlClient::new(Duration::from_secs(2)).unwrap(),
                vec![control::Scope {
                    name: "joint".into(),
                    socket: ctrl_sock,
                    binding: "board".into(),
                    mode: "jog".into(),
                }],
                Duration::from_secs(5),
            )
            .unwrap();
            let _ = control_provider
                .open("joint", Instant::now() + Duration::from_secs(2))
                .unwrap()
                .unwrap();
            let _ = control_provider
                .jog(
                    7,
                    control::JogOperation::Acquire("axis".into()),
                    Instant::now() + Duration::from_secs(2),
                )
                .unwrap();

            let control_http = ControlHttp {
                simulation_reset: false,
                provider: Some(control_provider),
                request: Mutex::new(()),
            };
            let task_http = TaskHttp {
                endpoint: None,
                simulation_model: None,
                request: Mutex::new(()),
                withdrawal: Arc::new(Mutex::new(())),
                handback: Mutex::new(()),
                motion: None,
                owner: None,
                voice_commands: None,
            };

            let estop = EmergencyStop::default();
            let (status, payload) = execute_emergency_stop(
                &estop,
                &control_http,
                &task_http,
                Instant::now() + Duration::from_millis(180),
            );
            assert!(
                saw_query.load(Ordering::SeqCst),
                "{case_name}: must poll QueryAcquire"
            );
            assert_eq!(
                payload["control_release"], "requested_pending",
                "{case_name}: must NOT report confirmed_released"
            );
            assert_eq!(payload["ok"], false, "{case_name}: ok must be false");
            assert_eq!(status, 202, "{case_name}: must return HTTP 202 pending");

            stop_server.store(true, Ordering::SeqCst);
            ctrl_server.join().unwrap();
            let _ = std::fs::remove_dir_all(&dir);
        }
    }

    #[test]
    fn latched_emergency_stop_blocks_admission_and_clear_requires_idle_confirmed_state() {
        use onboard_task_api::identity::{OperationKind, RequestId};

        let estop = EmergencyStop::default();
        let control_provider = Control::new(
            ControlClient::new(Duration::from_secs(1)).unwrap(),
            vec![control::Scope {
                name: "joint".into(),
                socket: PathBuf::from("/nonexistent-estop-test.sock"),
                binding: "board".into(),
                mode: "jog".into(),
            }],
            Duration::from_secs(5),
        )
        .unwrap()
        .with_emergency_stop(estop.clone());
        let motion_owner = crate::motion_session::Owner::new(
            Path::new("/nonexistent-task.sock"),
            Duration::from_secs(1),
            Duration::from_secs(60),
            Arc::default(),
        )
        .with_emergency_stop(estop.clone());

        let control_http = ControlHttp {
            simulation_reset: false,
            provider: Some(control_provider),
            request: Mutex::new(()),
        };
        let task_http = TaskHttp {
            endpoint: None,
            simulation_model: None,
            request: Mutex::new(()),
            withdrawal: Arc::new(Mutex::new(())),
            handback: Mutex::new(()),
            motion: None,
            owner: Some(motion_owner),
            voice_commands: None,
        };

        // 1. Triggering E-Stop when idle confirms release AND latches admission block.
        let (status, payload) = execute_emergency_stop(
            &estop,
            &control_http,
            &task_http,
            Instant::now() + Duration::from_millis(200),
        );
        assert_eq!(status, 200);
        assert_eq!(payload["ok"], true);
        assert_eq!(payload["latched"], true);
        assert_eq!(payload["scope"], "console_control_and_motion");
        assert!(estop.is_latched());

        // 2. While latched, both Control::open and motion Owner::open reject atomically.
        let ctrl_err = control_http
            .provider
            .as_ref()
            .unwrap()
            .open("joint", Instant::now() + Duration::from_secs(1))
            .unwrap_err();
        assert!(ctrl_err.is::<EmergencyStopLatched>());

        let req_id = RequestId {
            operation_id: "blocked-by-estop".into(),
            kind: OperationKind::SubmitTask as i32,
            ..Default::default()
        };
        let motion_err = task_http
            .owner
            .as_ref()
            .unwrap()
            .open(req_id, "bipedal_walk")
            .unwrap_err();
        assert!(motion_err.is::<EmergencyStopLatched>());

        // 3. Missing/malformed body fails with 400; unconfirmed epoch fails with 409.
        let missing_body = handle_emergency_stop_clear(b"", &estop, &control_http, &task_http);
        assert_eq!(missing_body.status, 400);
        assert!(estop.is_latched());

        let unconfirmed_epoch = estop.latch();
        estop.record_outcome(unconfirmed_epoch, false);
        let refused = handle_emergency_stop_clear(
            format!(r#"{{"expected_epoch":{unconfirmed_epoch}}}"#).as_bytes(),
            &estop,
            &control_http,
            &task_http,
        );
        assert_eq!(refused.status, 409);
        assert!(estop.is_latched());

        let (retry_status, retry_payload) = execute_emergency_stop(
            &estop,
            &control_http,
            &task_http,
            Instant::now() + Duration::from_millis(200),
        );
        assert_eq!(retry_status, 200);
        let confirmed_epoch = retry_payload["emergency_stop"]["epoch"].as_u64().unwrap();

        // Stale epoch clear is rejected even when the newer epoch is confirmed.
        let stale = handle_emergency_stop_clear(
            format!(r#"{{"expected_epoch":{unconfirmed_epoch}}}"#).as_bytes(),
            &estop,
            &control_http,
            &task_http,
        );
        assert_eq!(stale.status, 409);
        assert!(estop.is_latched());

        // Exact confirmed epoch succeeds atomically.
        let cleared = handle_emergency_stop_clear(
            format!(r#"{{"expected_epoch":{confirmed_epoch}}}"#).as_bytes(),
            &estop,
            &control_http,
            &task_http,
        );
        assert_eq!(cleared.status, 200);
        assert!(!estop.is_latched());
    }

    #[test]
    fn emergency_stop_epoch_state_machine_blocks_concurrent_stale_clear_and_reset_races() {
        use onboard_task_api::identity::{OperationKind, RequestId};
        use std::sync::Barrier;

        let estop = EmergencyStop::default();
        let control_provider = Control::new(
            ControlClient::new(Duration::from_secs(1)).unwrap(),
            vec![control::Scope {
                name: "joint".into(),
                socket: PathBuf::from("/nonexistent-estop-race.sock"),
                binding: "board".into(),
                mode: "jog".into(),
            }],
            Duration::from_secs(5),
        )
        .unwrap()
        .with_emergency_stop(estop.clone());
        let motion_owner = crate::motion_session::Owner::new(
            Path::new("/nonexistent-task-race.sock"),
            Duration::from_secs(1),
            Duration::from_secs(60),
            Arc::default(),
        )
        .with_emergency_stop(estop.clone());
        let control_http = ControlHttp {
            simulation_reset: true,
            provider: Some(control_provider),
            request: Mutex::new(()),
        };
        let task_http = TaskHttp {
            endpoint: None,
            simulation_model: None,
            request: Mutex::new(()),
            withdrawal: Arc::new(Mutex::new(())),
            handback: Mutex::new(()),
            motion: None,
            owner: Some(motion_owner),
            voice_commands: None,
        };

        // Scenario 1: T0 epoch 1 StoppedConfirmed -> Request A pauses right before try_clear,
        // Request B latches epoch 2 -> Request A MUST be rejected and epoch 2 MUST stay latched.
        let epoch1 = estop.latch();
        estop.record_outcome(epoch1, true);
        let barrier = Arc::new(Barrier::new(2));
        let estop_b = estop.clone();
        let barrier_b = Arc::clone(&barrier);
        let thread_b = std::thread::spawn(move || {
            barrier_b.wait();
            estop_b.latch()
        });
        barrier.wait();
        let epoch2 = thread_b.join().unwrap();
        assert_eq!(epoch2, epoch1 + 1);
        assert!(
            clear_emergency_stop_atomic(&estop, &control_http, &task_http, epoch1).is_err(),
            "stale clear for epoch1 must never clear epoch2"
        );
        assert!(estop.is_latched());
        assert_eq!(estop.status_json()["epoch"], epoch2);

        // Scenario 2: Late confirmation from epoch1 arrives while epoch2 is Stopping -> ignored.
        estop.record_outcome(epoch1, true);
        assert_eq!(estop.confirmed_released(), None);
        assert!(
            clear_emergency_stop_atomic(&estop, &control_http, &task_http, epoch2).is_err(),
            "epoch2 must not clear before epoch2 itself is confirmed"
        );

        // Scenario 3: Delayed stale Clear(epoch1) arriving AFTER epoch2 is confirmed -> rejected.
        estop.record_outcome(epoch2, true);
        assert!(
            clear_emergency_stop_atomic(&estop, &control_http, &task_http, epoch1).is_err(),
            "delayed clear for epoch1 must not clear confirmed epoch2"
        );
        assert!(estop.is_latched());

        // Clear epoch2 cleanly to Open(epoch2).
        clear_emergency_stop_atomic(&estop, &control_http, &task_http, epoch2).unwrap();
        assert!(!estop.is_latched());

        // Scenario 4: Reset captures open_epoch=epoch2; E-Stop latches (and even clears to epoch3)
        // before simulation_reset submits -> MUST fail with EmergencyStopLatched.
        let captured_open = estop.open_epoch().unwrap();
        assert_eq!(captured_open, epoch2);
        let epoch3 = estop.latch();
        let reset_err = control_http
            .provider
            .as_ref()
            .unwrap()
            .simulation_reset(
                "board",
                1,
                Some(BootTime {
                    boot: "boot".into(),
                    ns: 1,
                }),
                None,
                Some(captured_open),
                Instant::now() + Duration::from_secs(1),
            )
            .unwrap_err();
        assert!(reset_err.is::<EmergencyStopLatched>());

        // Even after epoch3 is confirmed and cleared to Open(epoch3), stale Reset from epoch2 is rejected!
        estop.record_outcome(epoch3, true);
        clear_emergency_stop_atomic(&estop, &control_http, &task_http, epoch3).unwrap();
        let aba_reset_err = control_http
            .provider
            .as_ref()
            .unwrap()
            .simulation_reset(
                "board",
                2,
                Some(BootTime {
                    boot: "boot".into(),
                    ns: 1,
                }),
                None,
                Some(captured_open),
                Instant::now() + Duration::from_secs(1),
            )
            .unwrap_err();
        assert!(aba_reset_err.is::<EmergencyStopLatched>());

        // Scenario 5: Active Motion lease blocks Clear atomically even if E-Stop is confirmed.
        let req_id = RequestId {
            operation_id: "active-lease-blocks-clear".into(),
            kind: OperationKind::SubmitTask as i32,
            ..Default::default()
        };
        let (_token, _) = task_http
            .owner
            .as_ref()
            .unwrap()
            .open(req_id, "bipedal_walk")
            .unwrap()
            .unwrap();
        let epoch4 = estop.latch();
        estop.record_outcome(epoch4, true);
        assert!(
            clear_emergency_stop_atomic(&estop, &control_http, &task_http, epoch4).is_err(),
            "clear must refuse while a motion lease is still held"
        );
        assert!(estop.is_latched());

        // Scenario 6: Concurrent race stress between Stop and Clear(prev_epoch) across 64 iterations
        // never unlatches a newly latched epoch.
        let stress_estop = EmergencyStop::default();
        let empty_ctrl = ControlHttp {
            simulation_reset: false,
            provider: None,
            request: Mutex::new(()),
        };
        let empty_task = TaskHttp {
            endpoint: None,
            simulation_model: None,
            request: Mutex::new(()),
            withdrawal: Arc::new(Mutex::new(())),
            handback: Mutex::new(()),
            motion: None,
            owner: None,
            voice_commands: None,
        };
        for _ in 0..64 {
            let e = stress_estop.latch();
            stress_estop.record_outcome(e, true);
            let b = Arc::new(Barrier::new(2));
            let s1 = stress_estop.clone();
            let b1 = Arc::clone(&b);
            let stopper = std::thread::spawn(move || {
                b1.wait();
                s1.latch()
            });
            b.wait();
            let clear_res = clear_emergency_stop_atomic(&stress_estop, &empty_ctrl, &empty_task, e);
            let newer = stopper.join().unwrap();
            // Regardless of thread interleaving, `newer` MUST still be latched right after both complete!
            assert!(
                stress_estop.is_latched(),
                "newer epoch {newer} must remain latched after racing Clear({e}) -> {clear_res:?}"
            );
            assert_eq!(stress_estop.status_json()["epoch"], newer);
            stress_estop.record_outcome(newer, true);
            clear_emergency_stop_atomic(&stress_estop, &empty_ctrl, &empty_task, newer).unwrap();
        }
    }

    #[test]
    fn unified_admission_barriers_block_reset_motion_start_and_successor_across_stop_and_clear() {
        use crate::control::Scope;
        use crate::motion_session::Owner;
        use onboard_task_api::identity::{OperationKind, RequestId};
        use std::sync::{
            Barrier,
            atomic::{AtomicBool, Ordering},
        };

        let temp_sock = |tag: &str| {
            std::env::temp_dir().join(format!(
                "onboard-console-estop-barrier-{}-{tag}.sock",
                std::process::id()
            ))
        };

        let empty_ctrl = ControlHttp {
            simulation_reset: false,
            provider: None,
            request: Mutex::new(()),
        };
        let empty_task = TaskHttp {
            endpoint: None,
            simulation_model: None,
            request: Mutex::new(()),
            withdrawal: Arc::new(Mutex::new(())),
            handback: Mutex::new(()),
            motion: None,
            owner: None,
            voice_commands: None,
        };

        // 1 & 2. Deterministic barrier on Reset BEFORE encode and BEFORE socket write,
        //        interleaved with Stop, Stop+Clear, and repeated Stop.
        //        A real UnixListener verifies ZERO bytes are written to the control socket on abort.
        for &(stage, stop_then_clear) in &[
            ("reset_before_encode", false),
            ("reset_before_encode", true),
            ("reset_before_write", false),
            ("reset_before_write", true),
        ] {
            use std::io::Read;
            use std::os::unix::net::UnixListener;

            let estop = EmergencyStop::default();
            let socket = temp_sock(&format!("{stage}-{stop_then_clear}"));
            let _ = std::fs::remove_file(&socket);
            let listener = UnixListener::bind(&socket).unwrap();
            listener.set_nonblocking(true).unwrap();

            let provider = Arc::new(
                Control::new(
                    ControlClient::new(Duration::from_secs(1)).unwrap(),
                    vec![Scope {
                        name: "joint".into(),
                        socket: socket.clone(),
                        binding: "board".into(),
                        mode: "single_joint".into(),
                    }],
                    Duration::from_secs(5),
                )
                .unwrap()
                .with_emergency_stop(estop.clone()),
            );
            let entered = Arc::new(Barrier::new(2));
            let release = Arc::new(Barrier::new(2));
            let e_hook = Arc::clone(&entered);
            let r_hook = Arc::clone(&release);
            estop.set_test_hook(Some(Arc::new(move |hit| {
                if hit == stage {
                    e_hook.wait();
                    r_hook.wait();
                }
            })));

            let open = estop.open_epoch().unwrap();
            let p_thread = Arc::clone(&provider);
            let handle = std::thread::spawn(move || {
                p_thread.simulation_reset(
                    "board",
                    10,
                    Some(BootTime {
                        boot: "boot".into(),
                        ns: 100,
                    }),
                    None,
                    Some(open),
                    Instant::now() + Duration::from_secs(2),
                )
            });

            // Wait until Reset is paused right at `stage` holding its AdmissionGuard.
            entered.wait();
            let latched_epoch = estop.latch();
            // Even while paused at `stage`, E-Stop CANNOT clear because Reset is still in flight!
            estop.record_outcome(latched_epoch, true);
            assert_eq!(
                estop.confirmed_released(),
                Some(false),
                "in-flight Reset must prevent StoppedConfirmed"
            );
            assert!(
                estop.try_clear(latched_epoch).is_err(),
                "Clear must refuse while Reset AdmissionGuard is still held"
            );

            // Release paused Reset -> hits pre-write verify_still_open() -> aborts with EmergencyStopLatched
            // WITHOUT writing any ResetSimulation request bytes to the control socket!
            release.wait();
            let err = handle.join().unwrap().unwrap_err();
            assert!(
                err.is::<EmergencyStopLatched>(),
                "stage={stage} expected EmergencyStopLatched, got {err:#}"
            );
            if let Ok((mut peer, _)) = listener.accept() {
                peer.set_read_timeout(Some(Duration::from_millis(200)))
                    .unwrap();
                let mut buf = Vec::new();
                peer.read_to_end(&mut buf).unwrap();
                assert!(
                    buf.is_empty(),
                    "stage={stage} aborted Reset must write 0 bytes to socket, wrote {} bytes",
                    buf.len()
                );
            }
            drop(listener);
            let _ = std::fs::remove_file(&socket);

            // Repeat Stop after Reset aborted -> now in_flight == 0, confirms cleanly, optional Clear succeeds.
            let epoch2 = estop.latch();
            assert!(estop.wait_in_flight_drained(Instant::now() + Duration::from_millis(200)));
            estop.record_outcome(epoch2, true);
            assert_eq!(estop.confirmed_released(), Some(true));
            if stop_then_clear {
                clear_emergency_stop_atomic(&estop, &empty_ctrl, &empty_task, epoch2).unwrap();
                assert!(!estop.is_latched());
            }
        }

        // 3. Deterministic barrier AFTER Reset's last check, right before socket exchange:
        //    proves execute_emergency_stop WAITS for in-flight Reset to finish BEFORE confirming stop
        //    (so Reset can NEVER run after StoppedConfirmed or across Stop+Clear), and times out
        //    into StoppedUnconfirmed (504) if in-flight exceeds stop deadline.
        {
            use std::os::unix::net::UnixListener;

            let estop = EmergencyStop::default();
            let socket = temp_sock("after-check");
            let _ = std::fs::remove_file(&socket);
            let listener = UnixListener::bind(&socket).unwrap();
            let provider = Arc::new(
                Control::new(
                    ControlClient::new(Duration::from_secs(1)).unwrap(),
                    vec![Scope {
                        name: "joint".into(),
                        socket: socket.clone(),
                        binding: "board".into(),
                        mode: "single_joint".into(),
                    }],
                    Duration::from_secs(5),
                )
                .unwrap()
                .with_emergency_stop(estop.clone()),
            );
            let entered = Arc::new(Barrier::new(2));
            let release = Arc::new(Barrier::new(2));
            let e_hook = Arc::clone(&entered);
            let r_hook = Arc::clone(&release);
            estop.set_test_hook(Some(Arc::new(move |hit| {
                if hit == "reset_after_check_before_write" {
                    e_hook.wait();
                    r_hook.wait();
                }
            })));
            let open = estop.open_epoch().unwrap();
            let p_thread = Arc::clone(&provider);
            let reset_handle = std::thread::spawn(move || {
                p_thread.simulation_reset(
                    "board",
                    11,
                    Some(BootTime {
                        boot: "boot".into(),
                        ns: 100,
                    }),
                    None,
                    Some(open),
                    Instant::now() + Duration::from_secs(2),
                )
            });
            entered.wait();

            // E-Stop with short deadline while Reset is stuck in-flight -> MUST fail closed (504 / unconfirmed).
            let (st_short, body_short) = execute_emergency_stop(
                &estop,
                &empty_ctrl,
                &empty_task,
                Instant::now() + Duration::from_millis(60),
            );
            assert_eq!(
                st_short, 504,
                "stuck in-flight Reset must prevent confirmed E-Stop: {body_short}"
            );
            assert_eq!(body_short["emergency_stop"]["state"], "stopped_unconfirmed");
            let short_epoch = body_short["emergency_stop"]["epoch"].as_u64().unwrap();
            assert!(
                clear_emergency_stop_atomic(&estop, &empty_ctrl, &empty_task, short_epoch).is_err()
            );

            // Now spawn a concurrent E-Stop and release Reset -> E-Stop waits until Reset finishes, then confirms!
            let stop_finished = Arc::new(AtomicBool::new(false));
            let sf_clone = Arc::clone(&stop_finished);
            let es_clone = estop.clone();
            let stop_handle = std::thread::spawn(move || {
                let c = ControlHttp {
                    simulation_reset: false,
                    provider: None,
                    request: Mutex::new(()),
                };
                let t = TaskHttp {
                    endpoint: None,
                    simulation_model: None,
                    request: Mutex::new(()),
                    withdrawal: Arc::new(Mutex::new(())),
                    handback: Mutex::new(()),
                    motion: None,
                    owner: None,
                    voice_commands: None,
                };
                let res = execute_emergency_stop(
                    &es_clone,
                    &c,
                    &t,
                    Instant::now() + Duration::from_secs(2),
                );
                sf_clone.store(true, Ordering::Release);
                res
            });
            std::thread::sleep(Duration::from_millis(40));
            assert!(
                !stop_finished.load(Ordering::Acquire),
                "execute_emergency_stop must block until in-flight Reset finishes"
            );
            // Keep the peer socket OPEN and WRITABLE (do NOT drop it before releasing the barrier!)
            // to prove that once E-Stop latches after the pre-check and before socket write, the
            // atomic commit gate aborts with EmergencyStopLatched and writes ZERO wire bytes!
            let mut peer = listener.accept().unwrap().0;
            peer.set_read_timeout(Some(Duration::from_millis(120)))
                .unwrap();
            release.wait();
            let reset_err = reset_handle.join().unwrap().expect_err(
                "Reset blocked at atomic commit gate must fail with EmergencyStopLatched",
            );
            assert!(
                reset_err.is::<crate::control::EmergencyStopLatched>(),
                "expected EmergencyStopLatched, got: {reset_err:#}"
            );
            let mut probe_buf = [0u8; 64];
            let read_res = std::io::Read::read(&mut peer, &mut probe_buf);
            assert!(
                matches!(read_res, Ok(0))
                    || matches!(
                        read_res,
                        Err(ref e)
                            if matches!(
                                e.kind(),
                                std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut
                            )
                    ),
                "Writable peer must receive ZERO bytes after E-Stop latch, got: {read_res:?}"
            );
            drop(peer);
            let (st_ok, body_ok) = stop_handle.join().unwrap();
            assert_eq!(
                st_ok, 200,
                "E-Stop should confirm once in-flight Reset finished: {body_ok}"
            );
            assert_eq!(body_ok["emergency_stop"]["state"], "stopped_confirmed");
            drop(listener);
            let _ = std::fs::remove_file(&socket);
        }

        // 4 & 5. Motion Owner authorize_run() and reserve_successor() MUST fail closed once latched,
        //        and in-flight AdmissionGuard blocks confirmation & rejects stale epoch on Start/Successor.
        {
            let estop = EmergencyStop::default();
            let sock = temp_sock("motion");
            let owner = Owner::new(
                &sock,
                Duration::from_secs(1),
                Duration::from_secs(60),
                Arc::default(),
            )
            .with_emergency_stop(estop.clone());
            let req_id = RequestId {
                operation_id: "motion-barrier-test".into(),
                kind: OperationKind::SubmitTask as i32,
                ..Default::default()
            };
            let (token, _) = owner.open(req_id.clone(), "bipedal_walk").unwrap().unwrap();
            assert!(owner.authorize_run(Some(&token), None).is_some());

            let open_epoch = estop.open_epoch().unwrap();
            let admit = estop.admit(open_epoch).unwrap();
            let epoch = estop.latch();
            // After latch: authorize_run(), reserve_successor(), adopt_successor(), successor() ALL fail closed!
            assert!(owner.authorize_run(Some(&token), None).is_none());
            assert!(
                owner
                    .reserve_successor(
                        &token,
                        &req_id,
                        1,
                        RequestId {
                            operation_id: "succ-1".into(),
                            kind: OperationKind::SubmitTask as i32,
                            ..Default::default()
                        },
                        "bipedal_to_quadrupedal",
                        json!({"ok": true}),
                    )
                    .is_none()
            );
            assert!(admit.verify_still_open().is_err());
            // While `admit` is held, E-Stop cannot confirm or clear.
            estop.record_outcome(epoch, true);
            assert_eq!(estop.confirmed_released(), Some(false));
            assert!(estop.try_clear(epoch).is_err());
            drop(admit);
            assert!(estop.wait_in_flight_drained(Instant::now() + Duration::from_millis(100)));
        }
    }

    #[test]
    fn finite_rejection_classification_and_estop_independent_withdrawal_budget() {
        use crate::task_actions::{submission_never_admitted, submission_settled_without_task};
        use onboard_operator_client::ControlClient;
        use onboard_robot_control_sdk::{
            BootTime, JointControl, JointLimit, Outcome, Request, read_request, write_outcome,
        };
        use onboard_task_api::wire::FailureCode;
        use std::os::unix::net::UnixListener;
        use std::sync::atomic::{AtomicBool, Ordering};

        // Terminal admission rejections settle tracking; Forbidden & transient errors MUST NOT.
        for code in [
            FailureCode::NotAdmitted,
            FailureCode::InvalidRequest,
            FailureCode::ReleaseMismatch,
            FailureCode::CapacityUnavailable,
            FailureCode::Cancelled,
            FailureCode::BindingMismatch,
            FailureCode::Configuration,
        ] {
            assert!(submission_never_admitted(code), "{code:?}");
            assert!(submission_settled_without_task(code), "{code:?}");
            assert!(
                crate::motion_session::closed_without_admission(code),
                "{code:?}"
            );
        }
        assert!(!submission_never_admitted(FailureCode::Expired));
        assert!(submission_settled_without_task(FailureCode::Expired));
        assert!(crate::motion_session::closed_without_admission(
            FailureCode::Expired
        ));
        for non_authoritative in [
            FailureCode::Forbidden,
            FailureCode::Unavailable,
            FailureCode::PendingReconciliation,
            FailureCode::Conflict,
            FailureCode::TaskClosed,
        ] {
            assert!(
                !submission_never_admitted(non_authoritative),
                "{non_authoritative:?}"
            );
            assert!(
                !submission_settled_without_task(non_authoritative),
                "{non_authoritative:?}"
            );
            assert!(
                !crate::motion_session::closed_without_admission(non_authoritative),
                "{non_authoritative:?}"
            );
        }

        // A stalled pre-latch AdmissionGuard held for 600 ms MUST NOT prevent E-Stop
        //        from immediately invoking force_close_all within the bounded drain window!
        let dir = std::env::temp_dir().join(format!("onboard-estop-budget-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let sock = dir.join("control.sock");
        let listener = UnixListener::bind(&sock).unwrap();

        let saw_disconnect = Arc::new(AtomicBool::new(false));
        let saw_disconnect_bg = Arc::clone(&saw_disconnect);
        let server = std::thread::spawn(move || {
            while let Ok((mut stream, _)) = listener.accept() {
                let disc = Arc::clone(&saw_disconnect_bg);
                std::thread::spawn(move || {
                    let mut had_acquire = false;
                    loop {
                        let Ok(req) = read_request(&mut stream) else {
                            if had_acquire {
                                disc.store(true, Ordering::SeqCst);
                            }
                            break;
                        };
                        let outcome = match req {
                            Request::QueryMode { binding, mode } => Outcome::Mode {
                                binding,
                                mode,
                                model_sha256: None,
                                joint_control: Some(JointControl {
                                    limits: vec![JointLimit {
                                        joint: "left_knee_pitch_joint".into(),
                                        min_rad: -1.0,
                                        max_rad: 1.0,
                                    }],
                                    grant_until: Some(BootTime {
                                        boot: "boot-test".into(),
                                        ns: u64::MAX,
                                    }),
                                }),
                                gimbal_control: None,
                                walk_control: None,
                                teaching_control: None,
                            },
                            Request::Acquire { .. } => {
                                had_acquire = true;
                                Outcome::Granted {
                                    grant: 88,
                                    device_generation: 4,
                                    binding: "m3.2-body".into(),
                                    mode: "joint".into(),
                                    resources: vec!["left_knee_pitch_joint".into()],
                                    until: BootTime {
                                        boot: "boot-test".into(),
                                        ns: u64::MAX,
                                    },
                                }
                            }
                            _ => Outcome::Closed {
                                grant: 88,
                                device_generation: Some(4),
                                handed_back: true,
                                world_reset_verified: false,
                                evidence: "released".into(),
                            },
                        };
                        if write_outcome(&mut stream, &outcome).is_err() {
                            break;
                        }
                    }
                });
            }
        });

        let estop = EmergencyStop::default();
        let operator = ControlClient::new(Duration::from_secs(2)).unwrap();
        let scopes = vec![control::Scope {
            name: "joint".into(),
            socket: sock.clone(),
            binding: "m3.2-body".into(),
            mode: "joint".into(),
        }];
        let provider = control::Control::new(operator, scopes, Duration::from_secs(5))
            .unwrap()
            .with_emergency_stop(estop.clone());
        assert!(
            provider
                .open("joint", Instant::now() + Duration::from_secs(2))
                .unwrap()
                .is_some()
        );
        let _ = provider
            .jog(
                301,
                control::JogOperation::Acquire("left_knee_pitch_joint".into()),
                Instant::now() + Duration::from_secs(2),
            )
            .unwrap();

        // Hold an in-flight guard for 550 ms while running execute_emergency_stop with a SHORT
        // 150 ms remaining budget: withdrawal MUST still fire immediately at t = 0 in parallel
        // (closing Control right away) while E-Stop honestly returns stopped_unconfirmed!
        let open_epoch = estop.open_epoch().unwrap();
        let stalled_guard = estop.admit(open_epoch).unwrap();
        let releaser = std::thread::spawn(move || {
            std::thread::sleep(Duration::from_millis(450));
            drop(stalled_guard);
        });
        let c_http = ControlHttp {
            simulation_reset: false,
            provider: Some(provider),
            request: Mutex::new(()),
        };
        let t_http = TaskHttp {
            endpoint: None,
            simulation_model: None,
            request: Mutex::new(()),
            withdrawal: Arc::new(Mutex::new(())),
            handback: Mutex::new(()),
            motion: None,
            owner: None,
            voice_commands: None,
        };
        let (short_status, short_body) = execute_emergency_stop(
            &estop,
            &c_http,
            &t_http,
            Instant::now() + Duration::from_millis(150),
        );
        assert_eq!(
            short_status, 504,
            "Short budget with stalled guard must report unconfirmed: {short_body}"
        );
        assert_eq!(short_body["emergency_stop"]["state"], "stopped_unconfirmed");
        assert!(
            saw_disconnect.load(Ordering::SeqCst),
            "Control session must be closed immediately in parallel even under a 150 ms budget"
        );
        releaser.join().unwrap();
        let (status, body) = execute_emergency_stop(
            &estop,
            &c_http,
            &t_http,
            Instant::now() + Duration::from_secs(2),
        );
        assert_eq!(
            status, 200,
            "Retry E-Stop must confirm after stalled op exits: {body}"
        );
        assert_eq!(body["emergency_stop"]["state"], "stopped_confirmed");
        drop(c_http);
        drop(server);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn atomic_commit_gate_blocks_jog_zero_bytes_wouldblock_and_stale_epoch_after_clear() {
        use onboard_operator_client::{ControlClient, PreparedRequest};
        use onboard_robot_control_sdk::{
            BootTime, JointControl, JointLimit, Outcome, Request, read_request, write_outcome,
        };
        use std::io::Write as _;
        use std::os::unix::net::UnixListener;
        use std::sync::{
            Barrier,
            atomic::{AtomicUsize, Ordering},
        };

        let dir = std::env::temp_dir().join(format!("onboard-atomic-gate-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();

        // 1. Jog zero-write barrier: latch AFTER pre-check, BEFORE socket write, with writable peer.
        {
            let sock = dir.join("jog-barrier.sock");
            let listener = UnixListener::bind(&sock).unwrap();
            let estop = EmergencyStop::default();
            let provider = Arc::new(
                control::Control::new(
                    ControlClient::new(Duration::from_secs(2)).unwrap(),
                    vec![control::Scope {
                        name: "joint".into(),
                        socket: sock.clone(),
                        binding: "body".into(),
                        mode: "joint".into(),
                    }],
                    Duration::from_secs(2),
                )
                .unwrap()
                .with_emergency_stop(estop.clone()),
            );
            let jog_frames = Arc::new(AtomicUsize::new(0));
            let jog_frames_bg = Arc::clone(&jog_frames);
            let server = std::thread::spawn(move || {
                let (mut stream, _) = listener.accept().unwrap();
                stream
                    .set_read_timeout(Some(Duration::from_millis(500)))
                    .unwrap();
                while let Ok(req) = read_request(&mut stream) {
                    let outcome = match req {
                        Request::QueryMode { binding, mode } => Outcome::Mode {
                            binding,
                            mode,
                            model_sha256: None,
                            joint_control: Some(JointControl {
                                grant_until: Some(BootTime {
                                    boot: "boot-test".into(),
                                    ns: u64::MAX,
                                }),
                                limits: vec![JointLimit {
                                    joint: "waist_pitch_joint".into(),
                                    min_rad: -1.0,
                                    max_rad: 1.0,
                                }],
                            }),
                            gimbal_control: None,
                            walk_control: None,
                            teaching_control: None,
                        },
                        other => {
                            jog_frames_bg.fetch_add(1, Ordering::SeqCst);
                            panic!(
                                "writable peer must receive ZERO jog frames after latch, saw {other:?}"
                            );
                        }
                    };
                    write_outcome(&mut stream, &outcome).unwrap();
                }
            });
            assert!(
                provider
                    .open("joint", Instant::now() + Duration::from_secs(2))
                    .unwrap()
                    .is_some()
            );
            let reached = Arc::new(Barrier::new(2));
            let release = Arc::new(Barrier::new(2));
            let r1 = Arc::clone(&reached);
            let r2 = Arc::clone(&release);
            estop.set_test_hook(Some(Arc::new(move |stage| {
                if stage == "jog_before_write" {
                    r1.wait();
                    r2.wait();
                }
            })));
            let p_bg = Arc::clone(&provider);
            let jog_handle = std::thread::spawn(move || {
                p_bg.jog(
                    11,
                    control::JogOperation::Acquire("waist_pitch_joint".into()),
                    Instant::now() + Duration::from_secs(2),
                )
            });
            reached.wait();
            let latched_epoch = estop.latch();
            release.wait();
            let err = jog_handle
                .join()
                .unwrap()
                .expect_err("jog blocked at atomic commit gate must fail");
            assert!(err.is::<crate::control::EmergencyStopLatched>(), "{err:#}");
            assert_eq!(jog_frames.load(Ordering::SeqCst), 0);
            estop.set_test_hook(None);
            estop.record_outcome(latched_epoch, true);
            assert!(estop.try_clear(latched_epoch).is_ok());
            drop(provider);
            let _ = server.join();
        }

        // 2. WouldBlock write-wait abort via stop_fd: full socket send buffer must abort immediately on latch!
        {
            let sock = dir.join("wouldblock.sock");
            let listener = UnixListener::bind(&sock).unwrap();
            let client = ControlClient::new(Duration::from_secs(5)).unwrap();
            let mut session = client.session(&sock).unwrap();
            let _peer = listener.accept().unwrap().0;
            let estop = EmergencyStop::default();
            let open_epoch = estop.open_epoch().unwrap();
            // Fill kernel Unix send buffer until WouldBlock.
            let filler = PreparedRequest::encode(&Request::QueryMode {
                binding: "x".repeat(4000),
                mode: "m".into(),
            })
            .unwrap();
            let mut filled = false;
            for _ in 0..512 {
                let step = session.send_request_gated(
                    PreparedRequest::encode(&Request::QueryMode {
                        binding: "x".repeat(4000),
                        mode: "m".into(),
                    })
                    .unwrap(),
                    Instant::now() + Duration::from_millis(5),
                    estop.stop_fd(),
                    |s, buf| {
                        estop.commit_nonblocking_write(Some(open_epoch), || {
                            if buf.is_empty() { Ok(0) } else { s.write(buf) }
                        })
                    },
                );
                if step.is_err() {
                    filled = true;
                    break;
                }
            }
            assert!(filled, "expected socket send buffer to hit WouldBlock");
            let estop_bg = estop.clone();
            let latcher = std::thread::spawn(move || {
                std::thread::sleep(Duration::from_millis(40));
                estop_bg.latch();
            });
            let started = Instant::now();
            let err = session
                .send_request_gated(
                    filler,
                    Instant::now() + Duration::from_secs(3),
                    estop.stop_fd(),
                    |s, buf| {
                        estop.commit_nonblocking_write(Some(open_epoch), || {
                            if buf.is_empty() { Ok(0) } else { s.write(buf) }
                        })
                    },
                )
                .expect_err("WouldBlock write must abort promptly on E-Stop latch");
            let elapsed = started.elapsed();
            latcher.join().unwrap();
            assert!(err.is::<crate::control::EmergencyStopLatched>(), "{err:#}");
            assert!(
                elapsed < Duration::from_millis(500),
                "WouldBlock write hung instead of waking on stop_fd ({elapsed:?})"
            );
        }

        // 3. Stale pre-Stop epoch across Stop -> Clear MUST still be rejected with 0 wire bytes!
        {
            let estop = EmergencyStop::default();
            let epoch0 = estop.open_epoch().unwrap();
            let epoch1 = estop.latch();
            estop.record_outcome(epoch1, true);
            estop.try_clear(epoch1).unwrap();
            assert_eq!(estop.open_epoch().unwrap(), epoch1);
            let mut wrote = false;
            let res = estop.commit_nonblocking_write(Some(epoch0), || {
                wrote = true;
            });
            assert!(
                res.is_err(),
                "stale pre-Stop epoch must fail even after Clear"
            );
            assert!(!wrote, "closure must NOT execute for stale epoch");
            // Stale voice work item captured at epoch0 cannot even admit after Clear (epoch1)!
            assert!(estop.admit(epoch0).is_err());
            let sock = dir.join("stale-reset.sock");
            let listener = UnixListener::bind(&sock).unwrap();
            let provider = control::Control::new(
                ControlClient::new(Duration::from_secs(1)).unwrap(),
                vec![control::Scope {
                    name: "joint".into(),
                    socket: sock.clone(),
                    binding: "body".into(),
                    mode: "joint".into(),
                }],
                Duration::from_secs(1),
            )
            .unwrap()
            .with_emergency_stop(estop.clone());
            let err = provider
                .simulation_reset(
                    "body",
                    99,
                    Some(BootTime {
                        boot: "b".into(),
                        ns: 1,
                    }),
                    None,
                    Some(epoch0),
                    Instant::now() + Duration::from_secs(1),
                )
                .expect_err("stale epoch0 reset must be rejected after Stop/Clear");
            assert!(err.is::<crate::control::EmergencyStopLatched>(), "{err:#}");
            drop(listener);
        }

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn real_runtime_forbidden_keeps_tracked_finite_obligation_and_blocks_estop_clear() {
        use base64::{Engine as _, engine::general_purpose::STANDARD};
        use onboard_skill_execution_sdk::client::{Client, ClientError};
        use onboard_task_api::identity::RequestId;
        use onboard_task_api::wire::FailureCode;
        use prost::Message as _;

        let (Some(sock), Some(req_b64)) = (
            std::env::var_os("ONBOARD_REAL_SKILL_RUNTIME_SOCK"),
            std::env::var_os("ONBOARD_REAL_FORBIDDEN_SUBMISSION_B64"),
        ) else {
            return;
        };
        let sock_path = std::path::PathBuf::from(sock);
        let raw_id = STANDARD
            .decode(req_b64.to_string_lossy().as_bytes())
            .expect("decode RequestId base64");
        let id = RequestId::decode(raw_id.as_slice()).expect("decode RequestId protobuf");

        // 1. Prove the REAL Skill Execution Runtime returns FailureCode::Forbidden ("disclosure is not permitted")
        //    on WithdrawSubmission for this live task whose binding is not visible to this principal.
        let client = Client::new(&sock_path, Duration::from_secs(2)).expect("connect real runtime");
        let direct_err = match client.withdraw_submission(id.clone()) {
            Err(err) => err,
            Ok(_) => panic!("real runtime must return Forbidden when binding is undisclosed"),
        };
        match direct_err {
            ClientError::Rejected(ref failure) => {
                assert_eq!(
                    failure.code(),
                    FailureCode::Forbidden,
                    "expected real runtime Forbidden, got {failure:?}"
                );
            }
            other => panic!("expected ClientError::Rejected(Forbidden), got {other:?}"),
        }

        // 2. Track this live finite submission on EmergencyStop and invoke real execute_emergency_stop:
        //    Console MUST keep tracking the submission, refuse stopped_confirmed, and reject Clear!
        let estop = EmergencyStop::default();
        let open_epoch = estop.open_epoch().unwrap();
        assert!(
            estop
                .track_finite_submission(open_epoch, id.clone())
                .unwrap()
        );
        let empty_ctrl = ControlHttp {
            simulation_reset: false,
            provider: None,
            request: Mutex::new(()),
        };
        let task_http = TaskHttp {
            endpoint: Some(sock_path),
            simulation_model: None,
            request: Mutex::new(()),
            withdrawal: Arc::new(Mutex::new(())),
            handback: Mutex::new(()),
            motion: None,
            owner: None,
            voice_commands: None,
        };
        let (status, body) = execute_emergency_stop(
            &estop,
            &empty_ctrl,
            &task_http,
            Instant::now() + Duration::from_millis(250),
        );
        assert_eq!(
            status, 504,
            "Real runtime Forbidden on active obligation must prevent confirmed E-Stop: {body}"
        );
        assert_eq!(body["emergency_stop"]["state"], "stopped_unconfirmed");
        assert!(
            estop.is_tracking_finite_submission(&id),
            "Forbidden from real Skill Runtime must NEVER untrack a live finite submission"
        );
        let latched_epoch = body["emergency_stop"]["epoch"].as_u64().unwrap();
        assert!(
            clear_emergency_stop_atomic(&estop, &empty_ctrl, &task_http, latched_epoch).is_err(),
            "Clear must be rejected while Forbidden finite obligation remains unconfirmed"
        );
    }

    #[test]
    fn http_reset_and_control_routes_reject_stale_open_epoch_across_stop_and_clear_with_zero_writes()
     {
        use std::os::unix::net::UnixListener;

        let dir = std::env::temp_dir().join(format!(
            "onb-http-stale-epoch-{}-{}",
            std::process::id(),
            onboard_robot_control_sdk::monotonic_ns()
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let sock = dir.join("control.sock");
        let listener = UnixListener::bind(&sock).unwrap();
        listener.set_nonblocking(true).unwrap();

        let estop = EmergencyStop::default();
        let epoch0 = estop.open_epoch().unwrap();
        let provider = control::Control::new(
            ControlClient::new(Duration::from_secs(1)).unwrap(),
            vec![control::Scope {
                name: "joint".into(),
                socket: sock.clone(),
                binding: "body".into(),
                mode: "joint".into(),
            }],
            Duration::from_secs(1),
        )
        .unwrap()
        .with_emergency_stop(estop.clone());

        let origin = "http://127.0.0.1:18050".to_owned();
        let ctx = RouteContext {
            task: Arc::new(TaskHttp {
                endpoint: None,
                simulation_model: None,
                request: Mutex::new(()),
                withdrawal: Arc::new(Mutex::new(())),
                handback: Mutex::new(()),
                motion: None,
                owner: None,
                voice_commands: None,
            }),
            control: ControlHttp {
                simulation_reset: true,
                provider: Some(provider),
                request: Mutex::new(()),
            },
            emergency_stop: estop.clone(),
            observations: Arc::new(crate::observation::Sources::default()),
            audio: crate::audio::MachineAudio::new(None),
            system: crate::system::SystemMonitor::new(None, estop.clone()),
            media: Arc::new(
                crate::media::MediaHub::start(
                    None,
                    std::collections::BTreeMap::new(),
                    None,
                    Duration::from_secs(1),
                )
                .unwrap(),
            ),
            tactile: Arc::new(
                crate::tactile::TactileHub::start(
                    Vec::new(),
                    std::collections::BTreeMap::new(),
                    Duration::from_secs(1),
                )
                .unwrap(),
            ),
            recorder: None,
            backend_label: None,
            origin: origin.clone(),
            pages: RenderedPages {
                index: String::new(),
                setup: String::new(),
            },
        };

        // Complete a full Stop -> Confirmed -> Clear cycle so the console transitions Open(epoch0) -> Open(epoch1).
        let latched = estop.latch();
        estop.record_outcome(latched, true);
        estop.try_clear(latched).unwrap();
        let epoch1 = estop.open_epoch().unwrap();
        assert_ne!(epoch0, epoch1);

        // 1. Stale POST /api/control/simulation-reset/7 dispatched during Open(epoch0) MUST be rejected
        //    with HTTP 423 even though system is now Open(epoch1), with ZERO bytes written to peer!
        let reset_req = Request::for_test(
            "POST",
            "/api/control/simulation-reset/7",
            &[
                ("Origin", &origin),
                ("X-Simulation-Binding", "body"),
                ("X-Reset-Boot", "boot-id"),
                ("X-Reset-Until", "999999999"),
            ],
            Vec::new(),
        );
        let reset_resp = handle_at_epoch(
            &reset_req,
            &ctx,
            Some(epoch0),
            Instant::now() + Duration::from_secs(2),
        );
        assert_eq!(reset_resp.status, 423);

        // 2. Stale POST /api/control/session dispatched during Open(epoch0) MUST also be rejected with HTTP 423!
        let session_req = Request::for_test(
            "POST",
            "/api/control/session",
            &[("Origin", &origin), ("X-Control-Scope", "joint")],
            Vec::new(),
        );
        let session_resp = handle_at_epoch(
            &session_req,
            &ctx,
            Some(epoch0),
            Instant::now() + Duration::from_secs(2),
        );
        assert_eq!(session_resp.status, 423);

        // Verify the live writable control listener received ZERO connections / ZERO writes.
        match listener.accept() {
            Err(err) if err.kind() == std::io::ErrorKind::WouldBlock => {}
            other => panic!("expected zero writes/connections on writable peer, got {other:?}"),
        }

        let _ = std::fs::remove_dir_all(&dir);
    }
}
