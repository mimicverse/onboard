// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

mod activation;
mod args;
mod audio;
mod control;
mod discovery;
mod fmp4;
mod media;
mod model;
mod motion_session;
mod observation;
mod realtime;
mod routes;
mod server;
mod system;
mod tactile;
mod task_actions;
mod task_device;
mod voice_tools;

use std::{
    collections::BTreeMap,
    env,
    io::Write,
    net::TcpListener as StdTcpListener,
    sync::{Arc, Mutex},
    thread,
    time::{Duration, Instant},
};

use anyhow::{Context, Result, ensure};
use args::Invocation;
use control::{Control, EmergencyStop};
use observation::{Observations, Sources};
use onboard_operator_client::{ControlClient, tactile::Kind};
use onboard_realtime_wire::{HardwareCapabilities, SkillDescription};
use onboard_task_query::ORIGINAL_ID_LIMIT;
use routes::{ControlHttp, RecorderHttp, RenderedPages, RouteContext, TaskHttp};
use server::{OriginPolicy, ResponseAction, ServerConfig, json_reply, problem};

struct SameOriginSurface {
    tactile_touch_origins: String,
    tactile_panels: String,
    has_recorder: bool,
}

struct TargetDescriptor {
    is_simulation: bool,
    kind: &'static str,
    label: &'static str,
    upright_hold_on_idle: bool,
}

impl TargetDescriptor {
    fn from_configuration(configuration: &args::Configuration) -> Self {
        let is_simulation = configuration.control.target_kind == args::TargetKind::Simulation;
        let kind = if is_simulation { "simulation" } else { "robot" };
        let label = if is_simulation {
            "MuJoCo simulation"
        } else {
            "Robot runtime"
        };
        let upright_hold_on_idle = configuration
            .control
            .motion_idle_policy
            .map(|policy| policy == args::MotionIdlePolicy::UprightHold)
            .unwrap_or(!is_simulation);
        Self {
            is_simulation,
            kind,
            label,
            upright_hold_on_idle,
        }
    }
}

pub(crate) fn expected_body_from_model(
    model: &model::Model,
    has_dedicated_gimbal: bool,
) -> Option<(String, std::collections::BTreeSet<String>)> {
    let binding = model.binding();
    let mut joints = model.feedback_joints();
    if has_dedicated_gimbal {
        if !model.gimbal_joints().is_empty() {
            let gimbal_joints = model.gimbal_joints();
            joints.retain(|joint| !gimbal_joints.contains(joint));
        } else {
            joints.retain(|joint| {
                !matches!(
                    joint.as_str(),
                    "head_yaw_joint" | "head_pitch_joint" | "head_roll_joint"
                )
            });
        }
    }
    (!binding.is_empty() && !joints.is_empty()).then(|| (binding.to_owned(), joints))
}

struct PageContext<'a> {
    instance: &'a str,
    target: &'a TargetDescriptor,
    surface: &'a SameOriginSurface,
    camera_source: Option<(&'a str, &'a str)>,
    model_panel: bool,
    world_pose_feed: bool,
    sensor_sources_configured: bool,
    task: &'a TaskHttp,
    control: Option<&'a Control>,
    observations: &'a Sources,
    has_local_target: bool,
    has_relay: bool,
    has_audio: bool,
    has_board_monitor: bool,
    has_teaching_scope: bool,
}

struct AppState {
    routes: RouteContext,
    discovery: discovery::Discovery,
    relay: Option<Arc<realtime::RelayClient>>,
    hardware: HardwareCapabilities,
    timeout: Duration,
}

impl AppState {
    fn live_hardware_capabilities(&self) -> HardwareCapabilities {
        let mut hardware = self.hardware.clone();
        let probe_budget = self.timeout.min(Duration::from_millis(200));
        hardware.camera = self
            .routes
            .media
            .camera_supports_jpeg_snapshot(Instant::now() + probe_budget);
        if let Some(provider) = self.routes.control.provider.as_ref() {
            let catalog_budget = self.timeout.min(Duration::from_millis(500));
            let (gimbal_limits, motor_joints) =
                provider.voice_hardware_limits(Instant::now() + catalog_budget);
            hardware.gimbal_limits = gimbal_limits;
            hardware.motor_joints = motor_joints;
        }
        hardware
    }
}

fn main() -> Result<()> {
    let args: Vec<_> = env::args_os().skip(1).collect();
    if matches!(args.as_slice(), [flag] if flag == "--help" || flag == "-h") {
        println!("{}", args::USAGE);
        return Ok(());
    }
    if matches!(args.as_slice(), [flag] if flag == "--version" || flag == "-V") {
        println!(
            "onboard-console {} (Onboard release 0.5.0)",
            env!("CARGO_PKG_VERSION")
        );
        return Ok(());
    }
    let (invocation, config_path) = args::parse_cli(&args)?;
    let configuration = args::load(config_path)?;
    let target = TargetDescriptor::from_configuration(&configuration);
    let (motion, voice_skills) = load_motion_and_voice(&configuration, &target, invocation)?;
    let motion = motion.map(Arc::new);
    let managed_motion = motion
        .as_deref()
        .is_some_and(task_actions::MotionActions::has_managed_motion);
    ensure!(
        configuration.control.idle_timeout.is_none()
            || managed_motion
            || (motion.is_none() && configuration.task.motion_actions.is_some())
            || !configuration.control.scopes.is_empty(),
        "control.idle_timeout_ms requires a configured Control scope or continuous locomotion"
    );

    let notifier = observation::Notifier::default();
    let emergency_stop = EmergencyStop::with_notifier(Arc::clone(&notifier));
    let withdrawal = Arc::new(Mutex::new(()));
    let owner = create_motion_owner(
        &configuration,
        &target,
        managed_motion,
        motion.as_ref().map(Arc::clone),
        Arc::clone(&withdrawal),
        emergency_stop.clone(),
    )?;
    let model = if matches!(invocation, Invocation::Motion) {
        None
    } else {
        configuration
            .media
            .model
            .as_deref()
            .map(|path| {
                model::Model::open(path, configuration.media.robot_pose_socket.as_deref())
                    .map(Arc::new)
            })
            .transpose()?
    };
    if handle_early_check(invocation, &configuration, motion.as_deref())? {
        return Ok(());
    }
    if matches!(invocation, Invocation::Qualification) {
        print_qualification(
            &configuration.config_sha256,
            configuration.realtime.as_ref(),
        );
        return Ok(());
    }

    serve_console(
        configuration,
        target,
        motion,
        voice_skills,
        withdrawal,
        owner,
        model,
        notifier,
        emergency_stop,
    )
}

fn load_motion_and_voice(
    configuration: &args::Configuration,
    target: &TargetDescriptor,
    invocation: Invocation,
) -> Result<(
    Option<task_actions::MotionActions>,
    BTreeMap<String, SkillDescription>,
)> {
    let motion = match configuration
        .task
        .motion_actions
        .as_deref()
        .map(|path| task_actions::MotionActions::open(path, target.is_simulation))
        .transpose()
    {
        Ok(motion) => motion,
        Err(error) if matches!(invocation, Invocation::Serve) => {
            eprintln!("Motion actions unavailable: {error}");
            None
        }
        Err(error) => return Err(error),
    };
    let voice_skills = if matches!(invocation, Invocation::Serve | Invocation::Qualification)
        && configuration
            .realtime
            .as_ref()
            .is_some_and(|config| config.history.is_some())
    {
        motion
            .as_ref()
            .map(|actions| {
                actions.voice_skills(configuration.task.assistant_descriptions.as_deref())
            })
            .transpose()
    } else {
        Ok(None)
    };
    let voice_skills = match voice_skills {
        Ok(skills) => skills.unwrap_or_default(),
        Err(error) if matches!(invocation, Invocation::Serve) => {
            eprintln!("Voice skill commands unavailable: {error}");
            BTreeMap::new()
        }
        Err(error) => return Err(error),
    };
    Ok((motion, voice_skills))
}

fn create_motion_owner(
    configuration: &args::Configuration,
    target: &TargetDescriptor,
    managed_motion: bool,
    motion: Option<Arc<task_actions::MotionActions>>,
    withdrawal: Arc<Mutex<()>>,
    emergency_stop: EmergencyStop,
) -> Result<Option<motion_session::Owner>> {
    if !managed_motion {
        return Ok(None);
    }
    let idle = configuration
        .control
        .idle_timeout
        .context("Set control.idle_timeout_ms for continuous locomotion")?;
    let endpoint = configuration
        .task
        .endpoint
        .as_deref()
        .context("Motion requires a Task socket")?;
    let mut owner =
        motion_session::Owner::new(endpoint, configuration.http.timeout, idle, withdrawal)
            .with_emergency_stop(emergency_stop);
    // On physical hardware (`upright_hold_on_idle`), keep standing/walking robots upright
    // at zero velocity when browser heartbeats pause instead of dropping torque.
    if target.upright_hold_on_idle
        && let Some(actions) = motion
    {
        owner = owner.with_upright_hold(Arc::new(move |client, original, skill| {
            actions.hold_upright_on_idle(client, original, skill)
        }));
    }
    Ok(Some(owner))
}

fn handle_early_check(
    invocation: Invocation,
    configuration: &args::Configuration,
    motion: Option<&task_actions::MotionActions>,
) -> Result<bool> {
    match invocation {
        Invocation::Motion => {
            let motion = motion.context("Motion actions are unavailable in this console")?;
            println!("{}", serde_json::to_string(&motion.projection())?);
            Ok(true)
        }
        Invocation::Activation => {
            let socket_path = configuration
                .task
                .activation_readiness
                .as_deref()
                .context("Console activation readiness is not configured")?;
            println!(
                "{}",
                serde_json::json!({
                    "config_sha256": configuration.config_sha256,
                    "socket_path": socket_path,
                    "task_socket": configuration.task.endpoint,
                    "motion": motion.map(task_actions::MotionActions::projection),
                })
            );
            Ok(true)
        }
        Invocation::Qualification | Invocation::Serve => Ok(false),
    }
}

fn print_qualification(config_sha256: &str, realtime: Option<&realtime::Config>) {
    let mut report = serde_json::json!({
        "config_sha256": config_sha256,
    });
    if let Some(config) = realtime {
        report["realtime_relay"] = serde_json::json!({
            "socket_path": config.relay,
            "uid": config.relay_uid,
            "protocol": onboard_realtime_wire::VERSION,
        });
    }
    println!("{report}");
}

#[allow(clippy::too_many_arguments)]
fn serve_console(
    configuration: args::Configuration,
    target: TargetDescriptor,
    motion: Option<Arc<task_actions::MotionActions>>,
    voice_skills: BTreeMap<String, SkillDescription>,
    withdrawal: Arc<Mutex<()>>,
    owner: Option<motion_session::Owner>,
    model: Option<Arc<model::Model>>,
    notifier: observation::Notifier,
    emergency_stop: EmergencyStop,
) -> Result<()> {
    let args::Configuration {
        config_sha256: _,
        http,
        control: control_cfg,
        observation,
        mut media,
        task: task_cfg,
        realtime: realtime_turns,
        recorder,
        audio_socket,
        board_monitor_socket,
    } = configuration;
    let world_pose_feed = media.robot_pose_socket.is_some();
    let model_panel = model.is_some();
    let camera_source = media
        .camera
        .as_ref()
        .map(|input| (input.stream.clone(), input.sensor.clone()));

    let relay = realtime_turns
        .as_ref()
        .map(|cfg| Arc::new(realtime::RelayClient::new(cfg)));
    let voice_commands = open_voice_commands(
        relay.is_some(),
        realtime_turns.and_then(|config| config.history),
        voice_skills,
        motion.as_deref(),
    )
    .map(Arc::new);

    let operator = ControlClient::new(http.timeout)?;
    let teaching_lookup = control_cfg
        .scopes
        .iter()
        .find(|scope| scope.name == "teaching")
        .map(|scope| {
            (
                operator.clone(),
                scope.socket.clone(),
                scope.binding.clone(),
            )
        });
    let body_binding = control_cfg
        .scopes
        .iter()
        .find(|scope| scope.name == "joint")
        .or_else(|| {
            control_cfg
                .scopes
                .iter()
                .find(|scope| scope.name == "teaching")
        })
        .map(|scope| scope.binding.clone())
        .or_else(|| {
            model
                .as_deref()
                .map(|m| m.binding().to_owned())
                .filter(|b| !b.is_empty())
        });
    let control = control_cfg
        .idle_timeout
        .filter(|_| !control_cfg.scopes.is_empty())
        .map(|idle| {
            Control::new(operator.clone(), control_cfg.scopes, idle)
                .map(|ctrl| ctrl.with_emergency_stop(emergency_stop.clone()))
        })
        .transpose()?;
    let observations = Arc::new(start_observations(
        &operator,
        observation,
        body_binding,
        http.timeout,
        model
            .as_ref()
            .filter(|m| m.has_pose_socket())
            .map(Arc::clone),
        emergency_stop.clone(),
        notifier,
    )?);
    let has_dedicated_gimbal = observations.gimbal.is_some()
        || control
            .as_ref()
            .is_some_and(|ctrl| ctrl.scope(Some("gimbal")).is_some());
    let fallback_expected = model
        .as_deref()
        .and_then(|m| expected_body_from_model(m, has_dedicated_gimbal));
    observations.configure_expected_body(
        fallback_expected,
        control.as_ref().and_then(Control::configured_body_probe),
    );
    observations.refresh_expected_body_if_needed(Instant::now() + http.timeout);
    let sensor_sources_configured = world_pose_feed
        || observations.configured()
        || camera_source.is_some()
        || !media.tactile_previews.is_empty()
        || !media.tactile_states.is_empty()
        || !media.vision_tactile.is_empty();

    let std_listener = StdTcpListener::bind(http.listen)
        .with_context(|| format!("Bind console HTTP address {}", http.listen))?;
    std_listener.set_nonblocking(true)?;
    let local_addr = std_listener.local_addr()?;
    let authority = server::authority(local_addr);
    let origin = http
        .public_origin
        .as_deref()
        .map_or_else(|| format!("http://{authority}"), str::to_owned);
    let origin_policy = OriginPolicy::new(local_addr, http.public_origin.clone());
    let instance = generate_instance_id()?;

    let playback = control.as_ref().and_then(Control::playback_dispatch);
    let (surface, media_hub, tactile_hub) =
        start_media_and_tactile(&mut media, model.clone(), recorder.is_some(), http.timeout)?;

    let csp = "default-src 'none'; connect-src 'self'; img-src 'self' blob:; media-src 'self' blob:; script-src 'self'; worker-src 'self'; style-src 'self'; frame-ancestors 'none'; base-uri 'none'; form-action 'none'".to_owned();

    let task = Arc::new(TaskHttp {
        endpoint: task_cfg.endpoint,
        simulation_model: model
            .as_ref()
            .filter(|m| target.is_simulation && m.has_pose_socket())
            .map(Arc::clone),
        request: Mutex::new(()),
        withdrawal,
        handback: Mutex::new(()),
        motion,
        owner,
        voice_commands,
    });

    let has_local_target = model_panel
        || sensor_sources_configured
        || control.is_some()
        || task.endpoint.is_some()
        || relay.is_some()
        || audio_socket.is_some()
        || target.is_simulation
        || surface.has_recorder;
    let page_context = PageContext {
        instance: &instance,
        target: &target,
        surface: &surface,
        camera_source: camera_source
            .as_ref()
            .map(|(stream, sensor)| (stream.as_str(), sensor.as_str())),
        model_panel,
        world_pose_feed,
        sensor_sources_configured,
        task: &task,
        control: control.as_ref(),
        observations: &observations,
        has_local_target,
        has_relay: relay.is_some(),
        has_audio: audio_socket.is_some(),
        has_board_monitor: board_monitor_socket.is_some(),
        has_teaching_scope: teaching_lookup.is_some(),
    };
    let discovery = discovery::Discovery::start(
        &instance,
        target.kind,
        target.label,
        &origin,
        http.public_origin.is_some(),
        has_local_target,
    );
    let page = render_page(&page_context);
    let setup_page = render_setup_page(&page_context);

    let hardware = HardwareCapabilities {
        emergency_stop: control.is_some() || task.owner.is_some() || task.motion.is_some(),
        motor_jog: control
            .as_ref()
            .is_some_and(|c| c.scope(Some("joint")).is_some()),
        gimbal: control
            .as_ref()
            .is_some_and(|c| c.scope(Some("gimbal")).is_some()),
        camera: media_hub.camera_format() == Some(onboard_operator_client::camera::Format::Mjpeg),
        camera_input: media_hub.has_camera() || target.is_simulation,
        tactile: tactile_hub.has_sensors(),
        system_status: true,
        gimbal_limits: None,
        motor_joints: Vec::new(),
    };

    let recorder_http = recorder.map(|socket| RecorderHttp {
        socket,
        teaching_lookup,
        playback,
    });

    let readiness = task_cfg
        .activation_readiness
        .as_deref()
        .map(activation::bind)
        .transpose()?;
    if let Some(readiness) = readiness {
        let task_for_activation = Arc::clone(&task);
        let activation_timeout = http.timeout;
        thread::Builder::new()
            .name("console-activation".into())
            .spawn(move || activation::serve(readiness, &task_for_activation, activation_timeout))
            .context("Start activation readiness listener")?;
    }

    let state = Arc::new(AppState {
        routes: RouteContext {
            task,
            control: ControlHttp {
                simulation_reset: target.is_simulation,
                provider: control,
                request: Mutex::new(()),
            },
            emergency_stop: emergency_stop.clone(),
            observations,
            audio: audio::MachineAudio::new(audio_socket),
            system: system::SystemMonitor::new(board_monitor_socket, emergency_stop),
            media: media_hub,
            tactile: tactile_hub,
            recorder: recorder_http,
            origin_policy: origin_policy.clone(),
            pages: RenderedPages {
                index: page,
                setup: setup_page,
            },
        },
        discovery,
        relay,
        hardware,
        timeout: http.timeout,
    });

    let server_config = Arc::new(ServerConfig {
        origin_policy,
        instance,
        timeout: http.timeout,
        max_body: ORIGINAL_ID_LIMIT,
        csp,
    });

    let runtime = tokio::runtime::Builder::new_multi_thread()
        .worker_threads(http.workers.get().max(2))
        .enable_all()
        .build()
        .context("Start Console async runtime")?;

    println!("{origin}/");
    std::io::stdout().flush()?;

    runtime.block_on(async move {
        let listener = tokio::net::TcpListener::from_std(std_listener)
            .context("Register Console TCP listener")?;
        let dispatch = Arc::new(move |request: server::Request, deadline: Instant| {
            let state = Arc::clone(&state);
            dispatch_request(state, request, deadline)
        });
        server::serve(listener, server_config, dispatch).await;
        Ok(())
    })
}

async fn dispatch_request(
    state: Arc<AppState>,
    request: server::Request,
    deadline: Instant,
) -> ResponseAction {
    if request.method == "GET" && request.path == server::OBSERVATIONS_STREAM_PATH {
        if !state.routes.observations.configured() {
            return ResponseAction::Reply(problem(404, "Observations are unavailable."));
        }
        let accepted_ms = observation::monotonic_now_ms();
        return match state.routes.observations.subscribe_stream() {
            Some(rx) => ResponseAction::Stream {
                content_type: "application/x-ndjson".into(),
                headers: vec![("X-Server-Monotonic-Ms".into(), accepted_ms.to_string())],
                rx,
            },
            None => ResponseAction::Reply(problem(503, "Observation stream limit reached.")),
        };
    }

    if request.method == "GET" && request.path == server::REALTIME_WS_PATH {
        let Some(relay) = state.relay.as_ref() else {
            return ResponseAction::Reply(problem(
                503,
                "Voice is unavailable. Check the Voice configuration.",
            ));
        };
        let voice_lease = Arc::new(Mutex::new(None::<voice_tools::VoiceLease>));
        let hw_state = Arc::clone(&state);
        let hardware = tokio::task::spawn_blocking(move || hw_state.live_hardware_capabilities())
            .await
            .unwrap_or_else(|_| state.hardware.clone());
        let tool_state = Arc::clone(&state);
        let tool_lease = Arc::clone(&voice_lease);
        let close_state = Arc::clone(&state);
        let close_lease = Arc::clone(&voice_lease);
        let ws_ctx = realtime::WsBridgeContext {
            relay_socket: relay.relay_socket().to_owned(),
            relay_uid: relay.relay_uid(),
            io_timeout: state.timeout,
            commands: state.routes.task.voice_commands.clone(),
            owner: state.routes.task.owner.clone(),
            emergency_stop: state.routes.emergency_stop.clone(),
            hardware,
            tool_executor: Arc::new(move |motion, gate, expected_open_epoch| {
                voice_tools::execute_ws_tool(
                    &tool_state,
                    &tool_lease,
                    gate,
                    motion,
                    expected_open_epoch,
                )
            }),
            on_close: Arc::new(move || {
                voice_tools::release_voice_control_lease(&close_state, &close_lease)
            }),
        };
        return ResponseAction::WebSocket(Box::new(move |ws| {
            tokio::spawn(realtime::serve_ws(ws, ws_ctx));
        }));
    }

    if request.method == "GET"
        && (request.path.starts_with("/api/media/")
            || request.path.starts_with(server::TACTILE_CAMERA_PREFIX))
    {
        let media = Arc::clone(&state.routes.media);
        let path = request.path;
        return tokio::task::spawn_blocking(move || media.handle(&path, deadline))
            .await
            .unwrap_or_else(|_| ResponseAction::Reply(problem(503, "Media worker unavailable.")));
    }

    if request.path.starts_with(server::TACTILE_STATE_PREFIX)
        || request.path.starts_with(server::TACTILE_PREFIX)
    {
        let tactile = Arc::clone(&state.routes.tactile);
        let method = request.method;
        let path = request.path;
        let resp = tokio::task::spawn_blocking(move || tactile.handle(&method, &path, deadline))
            .await
            .unwrap_or_else(|_| problem(503, "Tactile worker unavailable."));
        return ResponseAction::Reply(resp);
    }

    if request.method == "GET" && request.path == server::TARGETS_PATH {
        let peer_ip = request.peer_ip;
        let resp = tokio::task::spawn_blocking(move || {
            json_reply(200, state.discovery.scan(peer_ip, deadline))
        })
        .await
        .unwrap_or_else(|_| problem(503, "Discovery worker unavailable."));
        return ResponseAction::Reply(resp);
    }

    let dispatched_open_epoch = state.routes.emergency_stop.open_epoch().ok();
    let resp = tokio::task::spawn_blocking(move || {
        routes::handle_at_epoch(&request, &state.routes, dispatched_open_epoch, deadline)
    })
    .await
    .unwrap_or_else(|_| problem(503, "Console worker unavailable."));
    ResponseAction::Reply(resp)
}

fn open_voice_commands(
    has_relay: bool,
    history: Option<realtime::RequestHistory>,
    voice_skills: BTreeMap<String, SkillDescription>,
    motion: Option<&task_actions::MotionActions>,
) -> Option<realtime::SkillCommands> {
    if !has_relay || voice_skills.is_empty() {
        return None;
    }
    let history = history?;
    let config_sha256 = &motion
        .expect("Voice skills require motion actions")
        .config_sha256;
    match realtime::SkillCommands::open(history, voice_skills, config_sha256) {
        Ok(commands) => Some(commands),
        Err(error) => {
            eprintln!("Voice skill commands unavailable: {error}");
            None
        }
    }
}

fn start_observations(
    operator: &ControlClient,
    config: args::ObservationConfig,
    body_binding: Option<String>,
    timeout: Duration,
    world_pose: Option<Arc<model::Model>>,
    emergency_stop: EmergencyStop,
    notifier: observation::Notifier,
) -> Result<Sources> {
    Ok(Sources {
        body: config
            .body
            .map(|(socket, max_age)| {
                Observations::start(
                    operator.clone(),
                    socket,
                    timeout,
                    max_age,
                    body_binding,
                    Arc::clone(&notifier),
                )
            })
            .transpose()?,
        gimbal: config
            .gimbal
            .map(|(socket, binding)| {
                Observations::start(
                    operator.clone(),
                    socket,
                    timeout,
                    None,
                    Some(binding),
                    Arc::clone(&notifier),
                )
            })
            .transpose()?,
        world_pose: world_pose
            .map(|model| observation::WorldPoseFeed::start(model, Arc::clone(&notifier)))
            .transpose()?,
        emergency_stop: Some(emergency_stop),
        expected_body: Mutex::default(),
        notifier,
    })
}

fn generate_instance_id() -> Result<Arc<str>> {
    let mut entropy = [0; 16];
    getrandom::fill(&mut entropy)
        .map_err(|error| anyhow::anyhow!("Generate Console instance ID: {error}"))?;
    Ok(Arc::from(format!("{:032x}", u128::from_ne_bytes(entropy))))
}

fn start_media_and_tactile(
    media: &mut args::MediaConfig,
    model: Option<Arc<model::Model>>,
    has_recorder: bool,
    timeout: Duration,
) -> Result<(
    SameOriginSurface,
    Arc<media::MediaHub>,
    Arc<tactile::TactileHub>,
)> {
    let main_camera = media.camera.take().map(|input| input.config);

    let mut tactile_cameras = BTreeMap::new();
    let mut tactile_panels = String::new();
    for (side, title) in [
        ("left", "Left tactile image"),
        ("right", "Right tactile image"),
    ] {
        let Some(input) = media.tactile_previews.remove(side) else {
            continue;
        };
        let preview_base = format!("/tactile/{side}");
        tactile_cameras.insert(side.to_owned(), input.config);
        tactile_panels.push_str(&camera_panel_html(
            &format!("tactile-{side}"),
            title,
            &preview_base,
            &input.stream,
            &input.sensor,
        ));
    }

    let mut tactile_touch_origins = Vec::new();
    let mut tactile_state_inputs = Vec::new();
    let mut pressure_rows = String::new();
    let mut contact_rows = String::new();
    for (stream, config) in std::mem::take(&mut media.tactile_states) {
        let kind = config.kind();
        let electrodes = media.touch_displays.remove(&stream).unwrap_or_default();
        let dom_id = onboard_operator_client::hex_lower(stream.as_bytes());
        let endpoint_base = format!("/tactile-state/{dom_id}");
        tactile_state_inputs.push((
            dom_id.clone(),
            stream.clone(),
            config,
            electrodes.keys().copied().collect(),
        ));
        let (rows, label) = match kind {
            Kind::Pressure => (&mut pressure_rows, "Pressure"),
            Kind::Touch => (&mut contact_rows, "Contact"),
        };
        rows.push_str(&tactile::panel(
            &format!("tactile-state-{dom_id}"),
            &format!("{label} · {stream}"),
            &endpoint_base,
            &electrodes,
        )?);
        if matches!(kind, Kind::Touch) {
            tactile_touch_origins.push(endpoint_base);
        }
    }
    for rows in [pressure_rows, contact_rows] {
        tactile_panels.push_str(&rows);
    }

    let vision_tactile = std::mem::take(&mut media.vision_tactile);
    for side in vision_tactile.keys() {
        tactile_panels.push_str(&tactile::vision_panel(side));
    }
    let media_hub = Arc::new(media::MediaHub::start(
        main_camera,
        tactile_cameras,
        model,
        timeout,
    )?);
    let tactile_hub = Arc::new(tactile::TactileHub::start(
        tactile_state_inputs,
        vision_tactile,
        timeout,
    )?);

    let surface = SameOriginSurface {
        tactile_touch_origins: tactile_touch_origins.join(" "),
        tactile_panels,
        has_recorder,
    };
    Ok((surface, media_hub, tactile_hub))
}

fn render_page(ctx: &PageContext<'_>) -> String {
    let camera_preview = if ctx.camera_source.is_some() {
        let title = if ctx.target.is_simulation {
            "Simulation camera"
        } else {
            "Robot camera"
        };
        assistant_camera_html(
            "camera",
            title,
            r#"<canvas id="camera-canvas" aria-labelledby="camera-preview-title" hidden></canvas><video id="camera-video" aria-labelledby="camera-preview-title" muted autoplay playsinline hidden></video>"#,
        )
    } else if ctx.target.is_simulation {
        assistant_camera_html(
            "laptop-camera",
            "Laptop camera",
            r#"<video id="camera-local" aria-labelledby="laptop-camera-preview-title" muted playsinline hidden></video>"#,
        )
    } else {
        String::new()
    };
    let camera_row = match ctx.camera_source {
        Some((stream, sensor)) => main_camera_row(&format!("{stream} · {sensor}")),
        None if ctx.target.is_simulation => unconfigured_sensor("Main camera"),
        None => String::new(),
    };
    let assistant = render_assistant(ctx.has_relay, &camera_preview, ctx.has_audio);
    let body_rows = render_body_rows(ctx.world_pose_feed, ctx.observations.body.is_some());
    let backend = escape_html(ctx.target.label);
    let controls = render_controls(ctx.control.is_some());
    let has_writable_joint = ctx
        .control
        .is_some_and(|ctrl| ctrl.scope(Some("joint")).is_some());
    let body_read_only = ctx.observations.body.is_some() && !has_writable_joint;
    let reset_binding = ctx
        .control
        .and_then(|c| c.scope(Some("joint")))
        .filter(|_| ctx.target.is_simulation)
        .map(|scope| escape_html(&scope.binding))
        .unwrap_or_default();
    let has_any_surface = ctx.has_local_target;

    include_str!("../web/index.html")
        .replace("<!-- backend -->", &backend)
        .replace(
            "<!-- task-configured -->",
            bool_attr(ctx.task.endpoint.is_some()),
        )
        .replace("<!-- console-instance -->", ctx.instance)
        .replace(
            "<!-- workspace-notice -->",
            if has_any_surface {
                ""
            } else {
                r#"<p class="notice">No robot or simulator is configured here. Use Change target to open an operating Console.</p>"#
            },
        )
        .replace(
            "<!-- viewport -->",
            if ctx.model_panel {
                include_str!("../web/robot.html")
            } else {
                ""
            },
        )
        .replace(
            "<!-- viewport-tools -->",
            include_str!("../web/robot-view-tools.html"),
        )
        .replace(
            "<!-- operations-configured -->",
            bool_attr(
                has_any_surface
                    && (ctx.task.motion.is_some()
                        || ctx.control.is_some()
                        || ctx.observations.body.is_some()
                        || !assistant.is_empty()),
            ),
        )
        .replace(
            "<!-- robot-pose -->",
            if ctx.world_pose_feed {
                "world"
            } else {
                "relative"
            },
        )
        .replace(
            "<!-- skill -->",
            if ctx.task.endpoint.is_some()
                || ctx.task.motion.is_some()
                || ctx.control.is_some()
                || ctx.observations.body.is_some()
            {
                include_str!("../web/skill.html")
            } else {
                ""
            },
        )
        .replace(
            "<!-- skill-configured -->",
            bool_attr(ctx.task.motion.is_some()),
        )
        .replace("<!-- skill-body-read-only -->", bool_attr(body_read_only))
        .replace("<!-- reset-binding -->", &reset_binding)
        .replace(
            "<!-- skill-simulation -->",
            bool_attr(ctx.target.is_simulation),
        )
        .replace(
            "<!-- skill-upright-hold -->",
            bool_attr(ctx.target.upright_hold_on_idle),
        )
        .replace("<!-- assistant -->", &assistant)
        .replace("<!-- control -->", &controls)
        .replace(
            "<!-- sensors-configured -->",
            bool_attr(ctx.sensor_sources_configured),
        )
        .replace("<!-- body-motion -->", &body_rows)
        .replace(
            "<!-- observations -->",
            if ctx.observations.has_control_observations() {
                include_str!("../web/observation.html")
            } else {
                ""
            },
        )
        .replace(
            "{{curves-hidden}}",
            if ctx.observations.has_control_observations() {
                ""
            } else {
                "hidden"
            },
        )
        .replace(
            "<!-- body-configured -->",
            bool_attr(ctx.observations.body.is_some()),
        )
        .replace(
            "<!-- gimbal-configured -->",
            bool_attr(ctx.observations.gimbal.is_some()),
        )
        .replace(
            "<!-- gimbal-binding -->",
            &escape_html(
                ctx.observations
                    .gimbal
                    .as_ref()
                    .and_then(Observations::binding)
                    .or_else(|| {
                        ctx.control
                            .and_then(|ctrl| ctrl.scope(Some("gimbal")))
                            .map(|scope| scope.binding.as_str())
                    })
                    .unwrap_or(""),
            ),
        )
        .replace("<!-- camera -->", &camera_row)
        .replace("<!-- tactile -->", &ctx.surface.tactile_panels)
        .replace(
            "<!-- recorder -->",
            if ctx.surface.has_recorder {
                include_str!("../web/recorder.html").replace(
                    "<!-- recorder-title -->",
                    if ctx.has_teaching_scope {
                        "Teaching recordings"
                    } else {
                        "Recordings"
                    },
                )
            } else {
                String::new()
            }
            .as_str(),
        )
        .replace(
            "<!-- system-telemetry-title -->",
            if ctx.has_board_monitor {
                "Board health &amp; power telemetry"
            } else {
                "Host system telemetry"
            },
        )
}

fn render_setup_page(ctx: &PageContext<'_>) -> String {
    let backend = escape_html(ctx.target.label);
    include_str!("../web/setup.html")
        .replace("<!-- console-instance -->", ctx.instance)
        .replace("<!-- backend -->", &backend)
        .replace(
            "<!-- tactile-origins -->",
            &ctx.surface.tactile_touch_origins,
        )
        .replace("<!-- audio-configured -->", bool_attr(ctx.has_audio))
}

fn render_assistant(has_relay: bool, camera_preview: &str, has_audio: bool) -> String {
    if !has_relay && camera_preview.is_empty() && !has_audio {
        return String::new();
    }
    const SETUP: &str =
        "To enable Voice, configure the Console and the Realtime relay for this target.";
    let voice = if has_relay || !camera_preview.is_empty() {
        include_str!("../web/voice.html")
            .replace(
                "<!-- voice-context-limit -->",
                &onboard_realtime_wire::FRAME_LIMIT.to_string(),
            )
            .replace(
                "<!-- image-limit -->",
                &onboard_realtime_wire::IMAGE_LIMIT.to_string(),
            )
            .replace(
                "{{voice-disabled}}",
                if has_relay {
                    ""
                } else {
                    r#"disabled aria-describedby="voice-setup""#
                },
            )
            .replace("{{setup-hidden}}", if has_relay { "hidden" } else { "" })
            .replace("{{controls-hidden}}", if has_relay { "" } else { "hidden" })
            .replace("{{setup-message}}", SETUP)
    } else {
        String::new()
    };
    let machine_audio = if has_audio {
        include_str!("../web/machine-audio.html")
    } else {
        ""
    };
    include_str!("../web/assistant.html")
        .replace("<!-- voice-controls -->", &voice)
        .replace("<!-- main-camera -->", camera_preview)
        .replace("<!-- machine-audio -->", machine_audio)
}

fn render_body_rows(world_pose_feed: bool, has_body_observation: bool) -> String {
    if world_pose_feed {
        include_str!("../web/body-motion.html").to_owned()
    } else if has_body_observation {
        include_str!("../web/body-inertial.html").to_owned()
    } else {
        String::new()
    }
}

fn render_controls(has_control_or_body: bool) -> String {
    if !has_control_or_body {
        return String::new();
    }
    include_str!("../web/control.html").to_owned()
}

fn bool_attr(value: bool) -> &'static str {
    if value { "true" } else { "false" }
}

fn camera_panel_html(id: &str, title: &str, origin: &str, stream: &str, sensor: &str) -> String {
    include_str!("../web/camera.html")
        .replace("<!-- preview-id -->", id)
        .replace("<!-- preview-title -->", title)
        .replace("<!-- preview-origin -->", origin)
        .replace(
            "<!-- preview-source -->",
            &escape_html(&format!("{stream} · {sensor}")),
        )
}

fn assistant_camera_html(id: &str, title: &str, display: &str) -> String {
    include_str!("../web/main-camera.html")
        .replace("<!-- preview-id -->", id)
        .replace("<!-- preview-title -->", title)
        .replace("<!-- camera-display -->", display)
}

fn main_camera_row(source: &str) -> String {
    format!(
        r#"<tr id="sensor-camera" data-preview-origin="" data-preview-panel="main-camera">
  <th scope="row">Main camera</th>
  <td>
    <div id="camera-source-status">Preview off</div>
    <div class="source-detail">{}</div>
  </td>
</tr>"#,
        escape_html(source),
    )
}

fn unconfigured_sensor(label: &str) -> String {
    format!(r#"<tr><th scope="row">{label}</th><td class="no-source">Not configured</td></tr>"#)
}

fn escape_html(value: &str) -> String {
    value
        .replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
        .replace('"', "&quot;")
}
