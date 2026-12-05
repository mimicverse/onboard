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
    env,
    io::Write,
    net::TcpListener,
    sync::{Arc, Mutex},
    thread,
    time::Instant,
};

use anyhow::{Context, Result, ensure};
use control::Control;
use observation::{Observations, Sources};
use onboard_operator_client::ControlClient;
use onboard_operator_client::tactile::Kind;
use onboard_task_query::ORIGINAL_ID_LIMIT;
use routes::{ControlHttp, TaskHttp, control_recording, handle};
use tiny_http::Header;

fn main() -> Result<()> {
    let args: Vec<_> = env::args_os().skip(1).collect();
    if matches!(args.as_slice(), [flag] if flag == "--help" || flag == "-h") {
        println!("{}", args::USAGE);
        return Ok(());
    }
    enum Invocation {
        Serve,
        Qualification,
        HttpRoutes,
        Motion,
        Activation,
    }
    let (invocation, arguments) = match args.as_slice() {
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
    };
    let configuration = args::parse(arguments)?;
    let motion = configuration
        .motion_actions
        .map(task_actions::MotionActions::open)
        .transpose()?;
    let managed_motion = motion
        .as_ref()
        .is_some_and(task_actions::MotionActions::has_managed_motion);
    ensure!(
        configuration.idle_timeout.is_none()
            || managed_motion
            || !configuration.control_scopes.is_empty(),
        "--control-idle-ms requires a configured Control scope or continuous locomotion"
    );
    let withdrawal = Arc::new(Mutex::new(()));
    let owner = if managed_motion {
        let idle = configuration
            .idle_timeout
            .context("Set --control-idle-ms for continuous locomotion")?;
        Some(motion_session::Owner::new(
            configuration
                .task_endpoint
                .context("Motion requires a Task socket")?,
            configuration.timeout,
            idle,
            Arc::clone(&withdrawal),
        ))
    } else {
        None
    };
    match invocation {
        Invocation::HttpRoutes => {
            let origin = configuration
                .public_origin
                .context("Set --public-origin for the HTTPS route report")?;
            println!(
                "{}",
                serde_json::json!({
                    "schema_version": 1,
                    "public_origin": origin,
                    "console": {
                        "upstream_address": configuration.listen,
                        "upstream_host": http_lane::authority(configuration.listen),
                    },
                    "lanes": configuration.lanes.iter().map(http_lane::Binding::projection).collect::<Vec<_>>(),
                })
            );
            return Ok(());
        }
        Invocation::Motion => {
            let motion = motion.context("Motion actions are unavailable in this console")?;
            println!("{}", serde_json::to_string(&motion.projection())?);
            return Ok(());
        }
        Invocation::Activation => {
            let socket_path = configuration
                .activation_readiness
                .context("Console activation readiness is not configured")?;
            println!(
                "{}",
                serde_json::json!({
                    "socket_path": socket_path,
                    "task_socket": configuration.task_endpoint,
                    "motion": motion.as_ref().map(task_actions::MotionActions::projection),
                })
            );
            return Ok(());
        }
        Invocation::Qualification => {
            let mut report = serde_json::json!({});
            if let Some(config) = configuration.realtime_turns {
                report["realtime_relay"] = serde_json::json!({
                    "socket_path": config.relay,
                    "uid": config.relay_uid,
                    "protocol": onboard_realtime_wire::VERSION,
                });
            }
            println!("{report}");
            return Ok(());
        }
        Invocation::Serve => {}
    }
    let args::Configuration {
        listen,
        task_endpoint,
        activation_readiness,
        motion_actions: _,
        realtime_turns,
        public_origin,
        timeout,
        http_workers,
        lanes,
        control_scopes,
        idle_timeout,
        observation,
        gimbal_observation,
        head_joints,
        camera,
        mut tactile_previews,
        tactile_states,
        mut touch_displays,
        model,
        robot_pose_socket,
        recorder,
    } = configuration;
    let turns = realtime_turns.map(realtime::Turns::open).transpose()?;
    let model = model
        .map(|path| model::Model::open(path, robot_pose_socket).map(Arc::new))
        .transpose()?;
    let simulation = robot_pose_socket.is_some();
    let camera_source = camera.as_ref().map(|input| (input.stream, input.sensor));
    let model_panel = model.is_some();
    let mut lanes = lanes.into_iter();
    let operator = ControlClient::new(timeout)?;
    let teaching_lookup = control_scopes
        .iter()
        .find(|scope| scope.name == "teaching")
        .map(|scope| {
            (
                operator.clone(),
                scope.socket.to_owned(),
                scope.binding.to_owned(),
            )
        });
    let control = idle_timeout
        .filter(|_| !control_scopes.is_empty())
        .map(|idle| Control::new(&operator, control_scopes, idle))
        .transpose()?;
    let observations = Sources {
        body: observation
            .map(|(socket, max_age)| {
                Observations::start(operator.clone(), socket.into(), timeout, max_age, None)
            })
            .transpose()?,
        gimbal: gimbal_observation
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
    };
    let sensor_sources_configured = simulation
        || observations.configured()
        || camera_source.is_some()
        || !tactile_previews.is_empty()
        || !tactile_states.is_empty();
    let server =
        TcpListener::bind(listen).with_context(|| format!("Bind console HTTP address {listen}"))?;
    let authority = http_lane::authority(server.local_addr()?);
    let origin = public_origin.map_or_else(|| format!("http://{authority}"), str::to_owned);
    let mut entropy = [0; 16];
    getrandom::fill(&mut entropy)
        .map_err(|error| anyhow::anyhow!("Generate Console instance ID: {error}"))?;
    let instance = Arc::<str>::from(format!("{:032x}", u128::from_ne_bytes(entropy)));
    let media_origin = if camera_source.is_some() || model_panel {
        media::start(
            lanes.next().expect("Media listener address"),
            origin.clone(),
            instance.clone(),
            camera.map(|input| input.config),
            model.clone(),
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
        let Some(input) = tactile_previews.remove(side) else {
            tactile_panels.push_str(&unconfigured_sensor(title));
            continue;
        };
        let preview = media::start(
            lanes.next().expect("Tactile camera listener address"),
            origin.clone(),
            instance.clone(),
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
    for (stream, (kind, config)) in tactile_states {
        let electrodes = touch_displays.remove(stream).unwrap_or_default();
        let endpoint = tactile::start(
            lanes.next().expect("Tactile state listener address"),
            origin.clone(),
            instance.clone(),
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
    let tactile_origins = tactile_origins.join(" ");
    let playback = control.as_ref().and_then(Control::playback_dispatch);
    let recorder_origin = recorder
        .map(|socket| {
            http_lane::start(
                "console-recorder",
                lanes.next().expect("Recorder listener address"),
                origin.clone(),
                instance.clone(),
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
    let browser_headers = vec![Header::from_bytes(
        "Content-Security-Policy",
        format!("default-src 'none'; connect-src 'self' {media_origin} {recorder_origin} {tactile_origins}; script-src 'self'; worker-src 'self'; style-src 'self'; frame-ancestors 'none'; base-uri 'none'; form-action 'none'"),
    ).expect("Console browser policy")];
    let task = TaskHttp {
        endpoint: task_endpoint,
        simulation_model: model.as_deref().filter(|_| simulation && managed_motion),
        request: Mutex::new(()),
        withdrawal,
        handback: Mutex::new(()),
        realtime: Mutex::new(()),
        motion,
        owner,
        turns,
    };
    println!("{origin}/");
    std::io::stdout().flush()?;
    let camera_preview = if camera_source.is_some() {
        assistant_camera_html(
            "camera",
            if simulation {
                "Simulation camera"
            } else {
                "Robot camera"
            },
            r#"<canvas id="camera-canvas" aria-labelledby="camera-preview-title" hidden></canvas>"#,
        )
    } else if simulation {
        assistant_camera_html(
            "laptop-camera",
            "Laptop camera",
            r#"<video id="camera-local" aria-labelledby="laptop-camera-preview-title" muted playsinline hidden></video>"#,
        )
    } else {
        String::new()
    };
    let camera_row = match camera_source {
        Some((stream, sensor)) => main_camera_row(&media_origin, &format!("{stream} · {sensor}")),
        None => unconfigured_sensor("Main camera"),
    };
    let assistant = if task.turns.is_some() || !camera_preview.is_empty() {
        let voice = if task.turns.is_some() {
            include_str!("../web/voice.html").replace(
                "<!-- image-limit -->",
                &onboard_realtime_wire::IMAGE_LIMIT.to_string(),
            )
        } else {
            String::new()
        };
        include_str!("../web/assistant.html")
            .replace("<!-- voice-controls -->", &voice)
            .replace("<!-- main-camera -->", &camera_preview)
    } else {
        String::new()
    };
    let body_rows = if simulation {
        include_str!("../web/body-motion.html").to_owned()
    } else if observations.body.is_some() {
        unconfigured_sensor("Body pose") + include_str!("../web/body-inertial.html")
    } else {
        ["Body pose", "Angular velocity", "Projected gravity"]
            .into_iter()
            .map(unconfigured_sensor)
            .collect::<String>()
    };
    let backend = if simulation {
        "MuJoCo simulation"
    } else if model_panel || sensor_sources_configured || control.is_some() {
        "Board runtime"
    } else {
        "Target"
    };
    let controls = if let Some(control) = &control {
        let gimbal = control.scope_names().any(|name| name == "gimbal");
        let head = if head_joints.is_some() || gimbal {
            let configuration = serde_json::json!(head_joints);
            include_str!("../web/head-joints.html").replace(
                "<!-- head-joints-data -->",
                &escape_html(&configuration.to_string()),
            )
        } else {
            String::new()
        };
        include_str!("../web/control.html").replace("<!-- head-joints -->", &head)
    } else {
        String::new()
    };
    let page = include_str!("../web/index.html")
        .replace("<!-- backend -->", backend)
        .replace("<!-- task-configured -->", if task_endpoint.is_some() { "true" } else { "false" })
        .replace("<!-- console-instance -->", &instance)
        .replace(
            "<!-- workspace-notice -->",
            if model_panel || sensor_sources_configured || control.is_some()
                || task.motion.is_some() || !recorder_origin.is_empty()
            {
                ""
            } else {
                r#"<p class="notice">No robot or simulator is configured here. Use Change target to open an operating Console.</p>"#
            },
        )
        .replace(
            "<!-- viewport -->",
            if model_panel {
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
            if task.motion.is_some() || control.is_some() {
                "true"
            } else {
                "false"
            },
        )
        .replace(
            "<!-- robot-pose -->",
            if simulation {
                "world"
            } else {
                "relative"
            },
        )
        .replace(
            "<!-- walk -->",
            if task.motion.is_some() {
                include_str!("../web/walk.html")
            } else {
                ""
            },
        )
        .replace("<!-- assistant -->", &assistant)
        .replace("<!-- media-origin -->", &media_origin)
        .replace("<!-- recorder-origin -->", &recorder_origin)
        .replace("<!-- control -->", &controls)
        .replace(
            "<!-- sensors-configured -->",
            if sensor_sources_configured {
                "true"
            } else {
                "false"
            },
        )
        .replace("<!-- body-motion -->", &body_rows)
        .replace(
            "<!-- observations -->",
            if observations.configured() {
                include_str!("../web/observation.html")
            } else {
                ""
            },
        )
        .replace(
            "<!-- body-configured -->",
            if observations.body.is_some() {
                "true"
            } else {
                "false"
            },
        )
        .replace(
            "<!-- gimbal-configured -->",
            if observations.gimbal.is_some() {
                "true"
            } else {
                "false"
            },
        )
        .replace("<!-- camera -->", &camera_row)
        .replace("<!-- tactile -->", &tactile_panels)
        .replace(
            "<!-- recorder -->",
            if !recorder_origin.is_empty() {
                include_str!("../web/recorder.html")
            } else {
                ""
            },
        );
    let control = ControlHttp {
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
        timeout,
        max_body: ORIGINAL_ID_LIMIT,
    };
    let run = || {
        http_lane::run(&server, settings, |request, deadline| {
            let mut response = handle(
                &request,
                &task,
                &control,
                &observations,
                &origin,
                &page,
                deadline,
            );
            for header in &browser_headers {
                response.add_header(header.clone());
            }
            response.boxed()
        });
    };
    let readiness = activation_readiness.map(activation::bind).transpose()?;
    thread::scope(|scope| {
        if let Some(readiness) = readiness {
            let task = &task;
            scope.spawn(move || activation::serve(readiness, task, timeout));
        }
        for _ in 1..http_workers.get() {
            scope.spawn(run);
        }
        run();
    });
    Ok(())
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
