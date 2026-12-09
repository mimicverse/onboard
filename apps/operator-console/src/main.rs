// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

mod activation;
mod args;
mod control;
mod http_lane;
mod media;
mod model;
mod motion_session;
mod observation;
mod realtime;
mod routes;
mod tactile;
mod task_actions;
mod task_device;

use std::{
    collections::BTreeMap,
    env,
    ffi::OsString,
    io::Write,
    net::TcpListener,
    path::PathBuf,
    sync::{Arc, Mutex},
    thread,
    time::{Duration, Instant},
};

use anyhow::{Context, Result, ensure};
use control::Control;
use observation::{Observations, Sources};
use onboard_operator_client::{ControlClient, tactile::Kind};
use onboard_realtime_wire::SkillDescription;
use onboard_task_query::ORIGINAL_ID_LIMIT;
use routes::{ControlHttp, TaskHttp, TeachingLookup, control_recording, handle};
use tiny_http::Header;

#[derive(Clone, Copy)]
enum Invocation {
    Serve,
    Qualification,
    HttpRoutes,
    Motion,
    Activation,
}

struct ActiveLanes {
    media_origin: String,
    tactile_origins: String,
    tactile_panels: String,
    recorder_origin: String,
}

struct PageContext<'a> {
    instance: &'a str,
    lanes: &'a ActiveLanes,
    camera_source: Option<(&'a str, &'a str)>,
    camera_label: Option<&'a str>,
    local_camera_preview: bool,
    backend_label: Option<&'a str>,
    disable_robot_target: bool,
    model_panel: bool,
    world_pose_feed: bool,
    sensor_sources_configured: bool,
    task: &'a TaskHttp<'a>,
    control: Option<&'a Control<'a>>,
    head_axes: Option<[&'a str; 3]>,
    simulation_reset: bool,
    observations: &'a Sources,
    has_relay: bool,
}

fn main() -> Result<()> {
    let args: Vec<_> = env::args_os().skip(1).collect();
    if matches!(args.as_slice(), [flag] if flag == "--help" || flag == "-h") {
        println!("{}", args::USAGE);
        return Ok(());
    }
    if matches!(args.as_slice(), [flag] if flag == "--version" || flag == "-V") {
        println!("onboard-console {}", env!("CARGO_PKG_VERSION"));
        return Ok(());
    }
    let (invocation, arguments) = parse_invocation(&args);
    let configuration = args::parse(arguments)?;
    let (motion, voice_skills) = load_motion_and_voice(&configuration, invocation)?;
    let managed_motion = motion
        .as_ref()
        .is_some_and(task_actions::MotionActions::has_managed_motion);
    ensure!(
        configuration.control.idle_timeout.is_none()
            || managed_motion
            || (motion.is_none() && configuration.task.motion_actions.is_some())
            || !configuration.control.scopes.is_empty(),
        "--control-idle-ms requires a configured Control scope or continuous locomotion"
    );

    let withdrawal = Arc::new(Mutex::new(()));
    let owner = create_motion_owner(&configuration, managed_motion, Arc::clone(&withdrawal))?;
    if handle_early_check(invocation, &configuration, motion.as_ref())? {
        return Ok(());
    }

    let model = configuration
        .media
        .model
        .map(|path| model::Model::open(path, configuration.media.robot_pose_socket).map(Arc::new))
        .transpose()?;
    if matches!(invocation, Invocation::Qualification) {
        print_qualification(configuration.realtime.as_ref());
        return Ok(());
    }

    serve_console(
        configuration,
        motion,
        voice_skills,
        managed_motion,
        withdrawal,
        owner,
        model,
    )
}

fn parse_invocation(args: &[OsString]) -> (Invocation, &[OsString]) {
    match args {
        [flag, projection, rest @ ..]
            if flag == "check-config" && projection == "--http-routes" =>
        {
            (Invocation::HttpRoutes, rest)
        }
        [flag, projection, rest @ ..] if flag == "check-config" && projection == "--motion" => {
            (Invocation::Motion, rest)
        }
        [flag, projection, rest @ ..] if flag == "check-config" && projection == "--activation" => {
            (Invocation::Activation, rest)
        }
        [flag, rest @ ..] if flag == "check-config" => (Invocation::Qualification, rest),
        arguments => (Invocation::Serve, arguments),
    }
}

fn load_motion_and_voice(
    configuration: &args::Configuration<'_>,
    invocation: Invocation,
) -> Result<(
    Option<task_actions::MotionActions>,
    BTreeMap<String, SkillDescription>,
)> {
    let motion = match configuration
        .task
        .motion_actions
        .map(|path| task_actions::MotionActions::open(path, configuration.control.simulation_reset))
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
            .map(|actions| actions.voice_skills(configuration.task.assistant_descriptions))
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
    configuration: &args::Configuration<'_>,
    managed_motion: bool,
    withdrawal: Arc<Mutex<()>>,
) -> Result<Option<motion_session::Owner>> {
    if !managed_motion {
        return Ok(None);
    }
    let idle = configuration
        .control
        .idle_timeout
        .context("Set --control-idle-ms for continuous locomotion")?;
    let endpoint = configuration
        .task
        .endpoint
        .context("Motion requires a Task socket")?;
    Ok(Some(motion_session::Owner::new(
        endpoint,
        configuration.http.timeout,
        idle,
        withdrawal,
    )))
}

fn handle_early_check(
    invocation: Invocation,
    configuration: &args::Configuration<'_>,
    motion: Option<&task_actions::MotionActions>,
) -> Result<bool> {
    match invocation {
        Invocation::HttpRoutes => {
            let origin = configuration
                .http
                .public_origin
                .context("Set --public-origin for the HTTPS route report")?;
            println!(
                "{}",
                serde_json::json!({
                    "schema_version": 1,
                    "public_origin": origin,
                    "console": {
                        "upstream_address": configuration.http.listen,
                        "upstream_host": http_lane::authority(configuration.http.listen),
                    },
                    "lanes": configuration.http.lanes.iter().map(http_lane::Binding::projection).collect::<Vec<_>>(),
                })
            );
            Ok(true)
        }
        Invocation::Motion => {
            let motion = motion.context("Motion actions are unavailable in this console")?;
            println!("{}", serde_json::to_string(&motion.projection())?);
            Ok(true)
        }
        Invocation::Activation => {
            let socket_path = configuration
                .task
                .activation_readiness
                .context("Console activation readiness is not configured")?;
            println!(
                "{}",
                serde_json::json!({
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

fn print_qualification(realtime: Option<&realtime::Config<'_>>) {
    let mut report = serde_json::json!({});
    if let Some(config) = realtime {
        report["realtime_relay"] = serde_json::json!({
            "socket_path": config.relay,
            "uid": config.relay_uid,
            "protocol": onboard_realtime_wire::VERSION,
        });
    }
    println!("{report}");
}

fn serve_console(
    configuration: args::Configuration<'_>,
    motion: Option<task_actions::MotionActions>,
    voice_skills: BTreeMap<String, SkillDescription>,
    managed_motion: bool,
    withdrawal: Arc<Mutex<()>>,
    owner: Option<motion_session::Owner>,
    model: Option<Arc<model::Model>>,
) -> Result<()> {
    let args::Configuration {
        http,
        control: control_cfg,
        observation,
        mut media,
        task: task_cfg,
        realtime: realtime_turns,
        recorder,
    } = configuration;
    let world_pose_feed = media.robot_pose_socket.is_some();
    let model_panel = model.is_some();
    let camera_source = media
        .camera
        .as_ref()
        .map(|input| (input.stream, input.sensor));

    let relay = realtime_turns.as_ref().map(realtime::RelayClient::new);
    let voice_commands = open_voice_commands(
        relay.as_ref(),
        realtime_turns.and_then(|config| config.history),
        voice_skills,
        motion.as_ref(),
    );

    let operator = ControlClient::new(http.timeout)?;
    let teaching_lookup = control_cfg
        .scopes
        .iter()
        .find(|scope| scope.name == "teaching")
        .map(|scope| {
            (
                operator.clone(),
                scope.socket.to_owned(),
                scope.binding.to_owned(),
            )
        });
    let control = control_cfg
        .idle_timeout
        .filter(|_| !control_cfg.scopes.is_empty())
        .map(|idle| Control::new(&operator, control_cfg.scopes, idle))
        .transpose()?;
    let observations = start_observations(&operator, observation, http.timeout)?;
    let sensor_sources_configured = world_pose_feed
        || observations.configured()
        || camera_source.is_some()
        || !media.tactile_previews.is_empty()
        || !media.tactile_states.is_empty();

    let server = TcpListener::bind(http.listen)
        .with_context(|| format!("Bind console HTTP address {}", http.listen))?;
    let authority = http_lane::authority(server.local_addr()?);
    let origin = http
        .public_origin
        .map_or_else(|| format!("http://{authority}"), str::to_owned);
    let instance = generate_instance_id()?;

    let playback = control.as_ref().and_then(Control::playback_dispatch);
    let active_lanes = start_aux_lanes(AuxLaneInputs {
        bindings: http.lanes,
        origin: &origin,
        instance: &instance,
        media: &mut media,
        model: model.clone(),
        recorder,
        teaching_lookup,
        playback,
        timeout: http.timeout,
    })?;

    let browser_headers = vec![
        Header::from_bytes(
            "Content-Security-Policy",
            format!(
                "default-src 'none'; connect-src 'self' {} {} {}; script-src 'self'; worker-src 'self'; style-src 'self'; frame-ancestors 'none'; base-uri 'none'; form-action 'none'",
                active_lanes.media_origin,
                active_lanes.recorder_origin,
                active_lanes.tactile_origins,
            ),
        )
        .expect("Console browser policy"),
    ];

    let task = TaskHttp {
        endpoint: task_cfg.endpoint,
        simulation_model: model
            .as_deref()
            .filter(|_| world_pose_feed && managed_motion),
        request: Mutex::new(()),
        withdrawal,
        handback: Mutex::new(()),
        motion,
        owner,
        voice_commands: voice_commands.as_ref(),
    };
    println!("{origin}/");
    std::io::stdout().flush()?;

    let page = render_page(&PageContext {
        instance: &instance,
        lanes: &active_lanes,
        camera_source,
        camera_label: media.camera_label,
        local_camera_preview: media.local_camera_preview,
        backend_label: media.backend_label,
        disable_robot_target: media.disable_robot_target,
        model_panel,
        world_pose_feed,
        sensor_sources_configured,
        task: &task,
        control: control.as_ref(),
        head_axes: control_cfg.head_axes,
        simulation_reset: control_cfg.simulation_reset,
        observations: &observations,
        has_relay: relay.is_some(),
    });

    let control_http = ControlHttp {
        simulation_reset: control_cfg.simulation_reset,
        provider: control,
        request: Mutex::new(()),
    };
    let settings = http_lane::ListenerConfig {
        name: "console",
        authority: &authority,
        console_origin: &origin,
        instance: &instance,
        lane: None,
        same_origin: false,
        timeout: http.timeout,
        max_body: ORIGINAL_ID_LIMIT,
    };
    let run = || {
        http_lane::run(&server, settings, |request, deadline| {
            let mut response = if request.method == "POST"
                && matches!(
                    request.path,
                    "/api/realtime" | http_lane::REALTIME_IMAGE_PATH
                ) {
                realtime::handle(
                    relay.as_ref(),
                    voice_commands.as_ref(),
                    &request,
                    &origin,
                    task.owner.as_ref(),
                    deadline,
                )
            } else {
                handle(
                    &request,
                    &task,
                    &control_http,
                    &observations,
                    &origin,
                    &page,
                    deadline,
                )
            };
            for header in &browser_headers {
                response.add_header(header.clone());
            }
            response.boxed()
        });
    };
    let readiness = task_cfg
        .activation_readiness
        .map(activation::bind)
        .transpose()?;
    thread::scope(|scope| {
        if let Some(readiness) = readiness {
            let task = &task;
            scope.spawn(move || activation::serve(readiness, task, http.timeout));
        }
        for _ in 1..http.workers.get() {
            scope.spawn(run);
        }
        run();
    });
    Ok(())
}

fn open_voice_commands<'a>(
    relay: Option<&'a realtime::RelayClient>,
    history: Option<realtime::RequestHistory<'a>>,
    voice_skills: BTreeMap<String, SkillDescription>,
    motion: Option<&task_actions::MotionActions>,
) -> Option<realtime::SkillCommands<'a>> {
    let (Some(relay), Some(history)) = (relay, history) else {
        return None;
    };
    if voice_skills.is_empty() {
        return None;
    }
    let config_sha256 = &motion
        .expect("Voice skills require motion actions")
        .config_sha256;
    match realtime::SkillCommands::open(relay, history, voice_skills, config_sha256) {
        Ok(commands) => Some(commands),
        Err(error) => {
            eprintln!("Voice skill commands unavailable: {error}");
            None
        }
    }
}

fn start_observations(
    operator: &ControlClient,
    config: args::ObservationConfig<'_>,
    timeout: Duration,
) -> Result<Sources> {
    Ok(Sources {
        body: config
            .body
            .map(|(socket, max_age)| {
                Observations::start(operator.clone(), socket.into(), timeout, max_age, None)
            })
            .transpose()?,
        gimbal: config
            .gimbal
            .map(|(socket, binding)| {
                Observations::start(
                    operator.clone(),
                    socket.into(),
                    timeout,
                    None,
                    Some(binding.into()),
                )
            })
            .transpose()?,
    })
}

fn generate_instance_id() -> Result<Arc<str>> {
    let mut entropy = [0; 16];
    getrandom::fill(&mut entropy)
        .map_err(|error| anyhow::anyhow!("Generate Console instance ID: {error}"))?;
    Ok(Arc::from(format!("{:032x}", u128::from_ne_bytes(entropy))))
}

struct AuxLaneInputs<'a, 'b> {
    bindings: Vec<http_lane::Binding>,
    origin: &'a str,
    instance: &'a Arc<str>,
    media: &'a mut args::MediaConfig<'b>,
    model: Option<Arc<model::Model>>,
    recorder: Option<PathBuf>,
    teaching_lookup: Option<TeachingLookup>,
    playback: Option<control::PlaybackDispatch>,
    timeout: Duration,
}

fn start_aux_lanes(inputs: AuxLaneInputs<'_, '_>) -> Result<ActiveLanes> {
    let AuxLaneInputs {
        bindings,
        origin,
        instance,
        media,
        model,
        recorder,
        teaching_lookup,
        playback,
        timeout,
    } = inputs;
    let mut lanes = bindings.into_iter();
    let media_origin = if media.camera.is_some() || model.is_some() {
        media::start(
            lanes.next().expect("Media listener address"),
            origin.to_owned(),
            Arc::clone(instance),
            media.camera.take().map(|input| input.config),
            model,
            timeout,
        )?
    } else {
        String::new()
    };

    let mut tactile_origins = Vec::new();
    let mut tactile_panels = String::new();
    for (side, title) in [
        ("left", "Left tactile image"),
        ("right", "Right tactile image"),
    ] {
        let Some(input) = media.tactile_previews.remove(side) else {
            tactile_panels.push_str(&unconfigured_sensor(title));
            continue;
        };
        let preview = media::start(
            lanes.next().expect("Tactile camera listener address"),
            origin.to_owned(),
            Arc::clone(instance),
            Some(input.config),
            None,
            timeout,
        )?;
        tactile_panels.push_str(&camera_panel_html(
            &format!("tactile-{side}"),
            title,
            &preview,
            input.stream,
            input.sensor,
        ));
        tactile_origins.push(preview);
    }

    let mut pressure_rows = String::new();
    let mut contact_rows = String::new();
    for (stream, (kind, config)) in std::mem::take(&mut media.tactile_states) {
        let electrodes = media.touch_displays.remove(stream).unwrap_or_default();
        let endpoint = tactile::start(
            lanes.next().expect("Tactile state listener address"),
            origin.to_owned(),
            Arc::clone(instance),
            config,
            electrodes.keys().copied().collect(),
            timeout,
        )?;
        let (rows, label) = match kind {
            Kind::Pressure => (&mut pressure_rows, "Pressure"),
            Kind::Touch => (&mut contact_rows, "Contact"),
        };
        let dom_id: String = stream.bytes().map(|byte| format!("{byte:02x}")).collect();
        rows.push_str(&tactile::panel(
            &format!("tactile-state-{dom_id}"),
            &format!("{label} · {stream}"),
            &endpoint,
            &electrodes,
        )?);
        tactile_origins.push(endpoint);
    }
    for (label, rows) in [("Pressure", pressure_rows), ("Contact", contact_rows)] {
        if rows.is_empty() {
            tactile_panels.push_str(&unconfigured_sensor(label));
        } else {
            tactile_panels.push_str(&rows);
        }
    }

    let recorder_origin = recorder
        .map(|socket| {
            http_lane::start(
                "console-recorder",
                lanes.next().expect("Recorder listener address"),
                origin.to_owned(),
                Arc::clone(instance),
                timeout,
                move |request, deadline| {
                    control_recording(
                        request,
                        &socket,
                        deadline.saturating_duration_since(Instant::now()),
                        teaching_lookup.as_ref(),
                        playback.as_ref(),
                    )
                    .boxed()
                },
            )
        })
        .transpose()?
        .unwrap_or_default();

    Ok(ActiveLanes {
        media_origin,
        tactile_origins: tactile_origins.join(" "),
        tactile_panels,
        recorder_origin,
    })
}

fn render_page(ctx: &PageContext<'_>) -> String {
    let camera_preview = if ctx.camera_source.is_some() {
        let title = escape_html(ctx.camera_label.unwrap_or("Robot camera"));
        assistant_camera_html(
            "camera",
            &title,
            r#"<canvas id="camera-canvas" aria-labelledby="camera-preview-title" hidden></canvas>"#,
        )
    } else if ctx.local_camera_preview {
        assistant_camera_html(
            "laptop-camera",
            "Laptop camera",
            r#"<video id="camera-local" aria-labelledby="laptop-camera-preview-title" muted playsinline hidden></video>"#,
        )
    } else {
        String::new()
    };
    let camera_row = match ctx.camera_source {
        Some((stream, sensor)) => {
            main_camera_row(&ctx.lanes.media_origin, &format!("{stream} · {sensor}"))
        }
        None => unconfigured_sensor("Main camera"),
    };
    let assistant = render_assistant(ctx.has_relay, &camera_preview);
    let body_rows = render_body_rows(ctx.world_pose_feed, ctx.observations.body.is_some());
    let robot_target_enabled = !ctx.disable_robot_target
        && (ctx.model_panel || ctx.sensor_sources_configured || ctx.control.is_some());
    let backend = escape_html(ctx.backend_label.unwrap_or(if robot_target_enabled {
        "Robot runtime"
    } else {
        "Target"
    }));
    let controls = render_controls(ctx.control, ctx.head_axes);
    let reset_panel = if ctx.simulation_reset && ctx.task.motion.is_none() {
        ctx.control
            .and_then(|c| c.scope(Some("joint")))
            .map(|scope| {
                format!(
                    r#"<div class="action-row" id="simulation-reset-panel" data-binding="{}" hidden><button class="secondary" id="simulation-reset" type="button" disabled>Reset to start pose</button><span id="simulation-reset-status" role="status"></span></div>"#,
                    escape_html(scope.binding)
                )
            })
            .unwrap_or_default()
    } else {
        String::new()
    };
    let reset_binding = ctx
        .control
        .and_then(|c| c.scope(Some("joint")))
        .filter(|_| ctx.simulation_reset)
        .map(|scope| escape_html(scope.binding))
        .unwrap_or_default();
    let has_any_surface = ctx.model_panel
        || ctx.sensor_sources_configured
        || ctx.control.is_some()
        || ctx.task.endpoint.is_some()
        || ctx.has_relay
        || !ctx.lanes.recorder_origin.is_empty();

    include_str!("../web/index.html")
        .replace("<!-- backend -->", &backend)
        .replace("<!-- simulation-reset -->", &reset_panel)
        .replace(
            "{{robot-target-hidden}}",
            if robot_target_enabled { "" } else { "hidden" },
        )
        .replace(
            "{{robot-target-disabled}}",
            if robot_target_enabled { "" } else { "disabled" },
        )
        .replace("<!-- task-configured -->", bool_attr(ctx.task.endpoint.is_some()))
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
            bool_attr(ctx.task.motion.is_some() || ctx.control.is_some()),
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
            if ctx.task.motion.is_some() {
                include_str!("../web/skill.html")
            } else {
                ""
            },
        )
        .replace("<!-- reset-binding -->", &reset_binding)
        .replace(
            "<!-- skill-simulation -->",
            bool_attr(ctx.task.simulation_model.is_some()),
        )
        .replace("<!-- assistant -->", &assistant)
        .replace("<!-- media-origin -->", &ctx.lanes.media_origin)
        .replace("<!-- recorder-origin -->", &ctx.lanes.recorder_origin)
        .replace("<!-- control -->", &controls)
        .replace(
            "<!-- sensors-configured -->",
            bool_attr(ctx.sensor_sources_configured),
        )
        .replace("<!-- body-motion -->", &body_rows)
        .replace(
            "<!-- observations -->",
            if ctx.observations.configured() {
                include_str!("../web/observation.html")
            } else {
                ""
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
        .replace("<!-- camera -->", &camera_row)
        .replace("<!-- tactile -->", &ctx.lanes.tactile_panels)
        .replace(
            "<!-- recorder -->",
            if !ctx.lanes.recorder_origin.is_empty() {
                include_str!("../web/recorder.html")
            } else {
                ""
            },
        )
}

fn render_assistant(has_relay: bool, camera_preview: &str) -> String {
    const SETUP: &str =
        "To enable Voice, configure the Console and the Realtime relay for this target.";
    let voice = include_str!("../web/voice.html")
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
        .replace("{{setup-message}}", SETUP);
    include_str!("../web/assistant.html")
        .replace("<!-- voice-controls -->", &voice)
        .replace("<!-- main-camera -->", camera_preview)
}

fn render_body_rows(world_pose_feed: bool, has_body_observation: bool) -> String {
    if world_pose_feed {
        include_str!("../web/body-motion.html").to_owned()
    } else if has_body_observation {
        unconfigured_sensor("Body pose") + include_str!("../web/body-inertial.html")
    } else {
        ["Body pose", "Angular velocity", "Projected gravity"]
            .into_iter()
            .map(unconfigured_sensor)
            .collect()
    }
}

fn render_controls(control: Option<&Control<'_>>, head_axes: Option<[&str; 3]>) -> String {
    let Some(control) = control else {
        return String::new();
    };
    let gimbal = control.scope_names().any(|name| name == "gimbal");
    let head = if head_axes.is_some() || gimbal {
        let configuration = serde_json::json!(head_axes);
        include_str!("../web/head-axes.html").replace(
            "<!-- head-axes-data -->",
            &escape_html(&configuration.to_string()),
        )
    } else {
        String::new()
    };
    include_str!("../web/control.html").replace("<!-- head-axes -->", &head)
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

fn main_camera_row(origin: &str, source: &str) -> String {
    format!(
        r#"<tr id="sensor-camera" data-preview-origin="{}" data-preview-panel="main-camera">
  <th scope="row">Main camera</th>
  <td>
    <div id="camera-source-status">Preview off</div>
    <div class="source-detail">{}</div>
  </td>
</tr>"#,
        escape_html(origin),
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
