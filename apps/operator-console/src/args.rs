// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use std::{
    collections::{BTreeMap, BTreeSet},
    ffi::OsString,
    net::{Ipv4Addr, Ipv6Addr, SocketAddr},
    num::{NonZeroU32, NonZeroU64, NonZeroUsize},
    path::{Component, Path, PathBuf},
    time::Duration,
};

use anyhow::{Context, Result, bail, ensure};
use onboard_operator_client::{camera, tactile::Config as TactileConfig, tactile::Kind};

use crate::{
    control::Scope,
    http_lane::{Binding, Lane},
    realtime,
};

pub(super) struct CameraPreview<'a> {
    pub config: camera::Config,
    pub stream: &'a str,
    pub sensor: &'a str,
}

pub(super) struct HttpConfig<'a> {
    pub listen: SocketAddr,
    pub public_origin: Option<&'a str>,
    pub timeout: Duration,
    pub workers: NonZeroUsize,
    pub lanes: Vec<Binding>,
}

pub(super) struct ControlConfig<'a> {
    pub scopes: Vec<Scope<'a>>,
    pub idle_timeout: Option<Duration>,
    pub head_axes: Option<[&'a str; 3]>,
    pub simulation_reset: bool,
}

pub(super) struct ObservationConfig<'a> {
    pub body: Option<(&'a Path, Option<Duration>)>,
    pub gimbal: Option<(&'a Path, &'a str)>,
}

#[derive(Default)]
pub(super) struct MediaConfig<'a> {
    pub camera: Option<CameraPreview<'a>>,
    pub tactile_previews: BTreeMap<&'a str, CameraPreview<'a>>,
    pub tactile_states: BTreeMap<&'a str, (Kind, TactileConfig)>,
    pub touch_displays: BTreeMap<&'a str, BTreeMap<u8, &'a str>>,
    pub model: Option<&'a Path>,
    pub robot_pose_socket: Option<&'a Path>,
    pub backend_label: Option<&'a str>,
    pub camera_label: Option<&'a str>,
    pub local_camera_preview: bool,
    pub disable_robot_target: bool,
}

pub(super) struct TaskConfig<'a> {
    pub endpoint: Option<&'a Path>,
    pub activation_readiness: Option<&'a Path>,
    pub motion_actions: Option<&'a Path>,
    pub assistant_descriptions: Option<&'a Path>,
}

pub(super) struct Configuration<'a> {
    pub http: HttpConfig<'a>,
    pub control: ControlConfig<'a>,
    pub observation: ObservationConfig<'a>,
    pub media: MediaConfig<'a>,
    pub task: TaskConfig<'a>,
    pub realtime: Option<realtime::Config<'a>>,
    pub recorder: Option<PathBuf>,
}

struct ParsedPrefix<'a> {
    listen: SocketAddr,
    task_endpoint: Option<&'a Path>,
    timeout: Duration,
    http_workers: NonZeroUsize,
    lane_start_port: Option<u16>,
    idle_timeout: Option<Duration>,
    control_and_observation: &'a [OsString],
    profile: &'a [OsString],
}

#[derive(Default)]
struct ProfileOptions<'a> {
    media: MediaConfig<'a>,
    simulation_reset: bool,
    head_axes: Option<[&'a str; 3]>,
    motion_actions: Option<&'a Path>,
    assistant_descriptions: Option<&'a Path>,
    activation_readiness: Option<&'a Path>,
    realtime: Option<realtime::Config<'a>>,
    public_origin: Option<&'a str>,
    recorder: Option<PathBuf>,
}

pub(super) fn parse(args: &[OsString]) -> Result<Configuration<'_>> {
    let prefix = parse_prefix(args)?;
    let (scopes, observation) = parse_control_and_observations(prefix.control_and_observation)?;
    validate_control_and_observations(
        &scopes,
        prefix.idle_timeout,
        prefix.http_workers,
        &observation,
    )?;
    let profile = parse_profile_options(
        prefix.profile,
        &scopes,
        prefix.task_endpoint,
        prefix.http_workers,
        prefix.timeout,
    )?;
    validate_profile_constraints(prefix.listen, prefix.task_endpoint, &profile)?;

    let lanes = build_lanes(
        prefix.listen,
        prefix.lane_start_port,
        &profile.media,
        profile.recorder.is_some(),
        profile.public_origin.is_some(),
    )?;

    Ok(Configuration {
        http: HttpConfig {
            listen: prefix.listen,
            public_origin: profile.public_origin,
            timeout: prefix.timeout,
            workers: prefix.http_workers,
            lanes,
        },
        control: ControlConfig {
            scopes,
            idle_timeout: prefix.idle_timeout,
            head_axes: profile.head_axes,
            simulation_reset: profile.simulation_reset,
        },
        observation,
        media: profile.media,
        task: TaskConfig {
            endpoint: prefix.task_endpoint,
            activation_readiness: profile.activation_readiness,
            motion_actions: profile.motion_actions,
            assistant_descriptions: profile.assistant_descriptions,
        },
        realtime: profile.realtime,
        recorder: profile.recorder,
    })
}

fn parse_prefix(args: &[OsString]) -> Result<ParsedPrefix<'_>> {
    let (listen_arg, task_endpoint, timeout_arg, workers_arg, options) = match args {
        [listen, timeout, flag, workers, options @ ..] if flag == "--http-workers" => {
            (listen, None, timeout, workers, options)
        }
        [listen, endpoint, timeout, flag, workers, options @ ..] if flag == "--http-workers" => {
            let endpoint = Path::new(endpoint);
            ensure!(endpoint.is_absolute(), "Task socket path must be absolute");
            (listen, Some(endpoint), timeout, workers, options)
        }
        _ => bail!("{USAGE}"),
    };
    let http_workers: NonZeroUsize = parse_text(workers_arg, "HTTP worker count")?;
    let (lane_start_port, options) = match options {
        [flag, first, rest @ ..] if flag == "--http-lane-start-port" => {
            (Some(parse_text(first, "HTTP lane start port")?), rest)
        }
        _ => (None, options),
    };
    let (idle_timeout, options) = match options {
        [flag, value, rest @ ..] if flag == "--control-idle-ms" => {
            let idle: NonZeroU32 = parse_text(value, "Control idle period")?;
            (Some(Duration::from_millis(u64::from(idle.get()))), rest)
        }
        _ => (None, options),
    };
    let profile_start = options
        .iter()
        .position(is_profile_flag)
        .unwrap_or(options.len());
    let (control_and_observation, profile) = options.split_at(profile_start);
    let listen = parse_listen_address(listen_arg)?;
    let timeout_ms: u64 = parse_text(timeout_arg, "I/O timeout")?;
    Ok(ParsedPrefix {
        listen,
        task_endpoint,
        timeout: Duration::from_millis(timeout_ms),
        http_workers,
        lane_start_port,
        idle_timeout,
        control_and_observation,
        profile,
    })
}

fn is_profile_flag(arg: &OsString) -> bool {
    matches!(
        arg.to_str(),
        Some(
            "--camera-preview"
                | "--tactile-preview"
                | "--tactile-state"
                | "--tactile-electrode"
                | "--robot-preview"
                | "--robot-pose-socket"
                | "--simulation-reset"
                | "--backend-label"
                | "--camera-label"
                | "--local-camera-preview"
                | "--disable-robot-target"
                | "--recorder-control"
                | "--head-axes"
                | "--assistant-descriptions"
                | "--motion-actions"
                | "--realtime-turns"
                | "--public-origin"
                | "--activation-readiness"
        )
    )
}

fn parse_listen_address(raw: &OsString) -> Result<SocketAddr> {
    let listen: SocketAddr = parse_text(raw, "HTTP address")?;
    ensure!(
        !listen.ip().is_unspecified()
            && !listen.ip().is_multicast()
            && !matches!(listen, SocketAddr::V4(address) if address.ip().is_broadcast())
            && !matches!(listen, SocketAddr::V6(address)
                if address.scope_id() != 0 || address.ip().to_ipv4_mapped().is_some()),
        "The console requires a concrete unicast HTTP address without a zone"
    );
    ensure!(
        listen.ip().is_loopback() || listen.port() != 0,
        "Set an HTTP port for the board console"
    );
    Ok(listen)
}

fn parse_control_and_observations(
    mut rest: &[OsString],
) -> Result<(Vec<Scope<'_>>, ObservationConfig<'_>)> {
    let mut scopes = Vec::new();
    while let [flag, name, socket, binding, mode, remaining @ ..] = rest
        && flag == "--control-scope"
    {
        scopes.push(Scope {
            name: name.to_str().context("Control scope must be text")?,
            socket: Path::new(socket),
            binding: binding.to_str().context("Control binding must be text")?,
            mode: mode.to_str().context("Control mode must be text")?,
        });
        rest = remaining;
    }

    let mut body = None;
    let mut gimbal = None;
    while !rest.is_empty() {
        rest = match rest {
            [flag, path, clock @ ..] if flag == "--observation-socket" && body.is_none() => {
                let (local_max_age, next) = match clock {
                    [flag, age, next @ ..] if flag == "--observation-local-max-age-ms" => {
                        let age_ms: u64 = parse_text(age, "observation max age")?;
                        (Some(Duration::from_millis(age_ms)), next)
                    }
                    _ => (None, clock),
                };
                body = Some((Path::new(path), local_max_age));
                next
            }
            [flag, path, next @ ..]
                if flag == "--gimbal-observation-socket" && gimbal.is_none() =>
            {
                let (binding, next) = parse_gimbal_binding(&scopes, next)?;
                gimbal = Some((Path::new(path), binding));
                next
            }
            _ => bail!("{USAGE}"),
        };
    }
    Ok((scopes, ObservationConfig { body, gimbal }))
}

fn parse_gimbal_binding<'a>(
    scopes: &[Scope<'a>],
    next: &'a [OsString],
) -> Result<(&'a str, &'a [OsString])> {
    let scope_binding = scopes
        .iter()
        .find(|scope| scope.name == "gimbal")
        .map(|scope| scope.binding);
    match next {
        [binding, rest @ ..] if !binding.as_encoded_bytes().starts_with(b"--") => {
            let binding = binding
                .to_str()
                .context("Gimbal observation binding must be text")?;
            ensure!(
                !binding.trim().is_empty()
                    && scope_binding.is_none_or(|expected| expected == binding),
                "Gimbal observation binding must match the configured gimbal scope"
            );
            Ok((binding, rest))
        }
        _ => Ok((
            scope_binding.context("Specify the expected binding for the Gimbal observation")?,
            next,
        )),
    }
}

fn validate_control_and_observations(
    scopes: &[Scope<'_>],
    idle_timeout: Option<Duration>,
    http_workers: NonZeroUsize,
    observation: &ObservationConfig<'_>,
) -> Result<()> {
    if !scopes.is_empty() {
        ensure!(
            idle_timeout.is_some(),
            "Set --control-idle-ms for the configured Control scopes"
        );
        ensure!(
            http_workers.get() >= 3,
            "Control requires at least three primary HTTP workers"
        );
    }
    let body_socket = observation.body.map(|(path, _)| path);
    let gimbal_socket = observation.gimbal.map(|(path, _)| path);
    ensure!(
        (body_socket.is_none() || body_socket != gimbal_socket)
            && scopes.iter().all(|scope| {
                Some(scope.socket) != body_socket && Some(scope.socket) != gimbal_socket
            }),
        "Each observation stream requires a separate socket"
    );
    Ok(())
}

fn parse_profile_options<'a>(
    mut rest: &'a [OsString],
    scopes: &[Scope<'a>],
    task_endpoint: Option<&'a Path>,
    http_workers: NonZeroUsize,
    timeout: Duration,
) -> Result<ProfileOptions<'a>> {
    let mut profile = ProfileOptions::default();
    let mut sensory_endpoints = BTreeSet::new();

    while !rest.is_empty() {
        rest = match rest {
            [flag, socket, stream, sensor, max_frame, next @ ..]
                if flag == "--camera-preview" && profile.media.camera.is_none() =>
            {
                profile.media.camera = Some(parse_camera_preview(
                    socket,
                    stream,
                    sensor,
                    max_frame,
                    timeout,
                    &mut sensory_endpoints,
                )?);
                next
            }
            [flag, manifest, next @ ..]
                if flag == "--robot-preview" && profile.media.model.is_none() =>
            {
                profile.media.model = Some(Path::new(manifest));
                next
            }
            [flag, socket, next @ ..]
                if flag == "--robot-pose-socket" && profile.media.robot_pose_socket.is_none() =>
            {
                let path = Path::new(socket);
                ensure!(path.is_absolute(), "Robot pose socket must be absolute");
                profile.media.robot_pose_socket = Some(path);
                next
            }
            [flag, next @ ..] if flag == "--simulation-reset" && !profile.simulation_reset => {
                profile.simulation_reset = true;
                next
            }
            [flag, value, next @ ..]
                if flag == "--backend-label" && profile.media.backend_label.is_none() =>
            {
                profile.media.backend_label = Some(parse_label(value, "backend label")?);
                next
            }
            [flag, value, next @ ..]
                if flag == "--camera-label" && profile.media.camera_label.is_none() =>
            {
                profile.media.camera_label = Some(parse_label(value, "camera label")?);
                next
            }
            [flag, next @ ..]
                if flag == "--local-camera-preview" && !profile.media.local_camera_preview =>
            {
                profile.media.local_camera_preview = true;
                next
            }
            [flag, next @ ..]
                if flag == "--disable-robot-target" && !profile.media.disable_robot_target =>
            {
                profile.media.disable_robot_target = true;
                next
            }
            [flag, side, socket, stream, max_frame, next @ ..] if flag == "--tactile-preview" => {
                let (side, preview) = parse_tactile_preview(
                    side,
                    socket,
                    stream,
                    max_frame,
                    timeout,
                    &mut sensory_endpoints,
                )?;
                ensure!(
                    profile
                        .media
                        .tactile_previews
                        .insert(side, preview)
                        .is_none(),
                    "Repeated tactile camera side"
                );
                next
            }
            [flag, kind, socket, stream, bus, address, next @ ..] if flag == "--tactile-state" => {
                let (stream, entry) = parse_tactile_state(
                    kind,
                    socket,
                    stream,
                    bus,
                    address,
                    &mut sensory_endpoints,
                )?;
                ensure!(
                    profile.media.tactile_states.insert(stream, entry).is_none(),
                    "Repeated tactile stream"
                );
                next
            }
            [flag, stream, index, point, next @ ..] if flag == "--tactile-electrode" => {
                let stream = stream.to_str().context("Tactile stream must be text")?;
                let index: u8 = parse_text(index, "electrode index")?;
                let point = point
                    .to_str()
                    .filter(|name| !name.is_empty() && name.len() <= 255)
                    .context("Invalid tactile display point")?;
                ensure!(
                    profile
                        .media
                        .touch_displays
                        .entry(stream)
                        .or_default()
                        .insert(index, point)
                        .is_none(),
                    "Repeated tactile display electrode"
                );
                next
            }
            [flag, path, next @ ..]
                if flag == "--recorder-control" && profile.recorder.is_none() =>
            {
                let path = Path::new(path);
                ensure!(
                    path.is_absolute(),
                    "Recorder control socket path must be absolute"
                );
                profile.recorder = Some(path.to_owned());
                next
            }
            [flag, path, next @ ..]
                if flag == "--activation-readiness" && profile.activation_readiness.is_none() =>
            {
                let path = Path::new(path);
                ensure!(
                    path.is_absolute()
                        && path.file_name().is_some()
                        && Some(path) != task_endpoint
                        && !path
                            .components()
                            .any(|component| component == Component::ParentDir),
                    "Console activation readiness requires a distinct absolute socket path"
                );
                profile.activation_readiness = Some(path);
                next
            }
            [flag, yaw, pitch, roll, next @ ..]
                if flag == "--head-axes" && profile.head_axes.is_none() =>
            {
                profile.head_axes = Some(parse_head_axes(scopes, yaw, pitch, roll)?);
                next
            }
            [flag, path, next @ ..]
                if flag == "--motion-actions" && profile.motion_actions.is_none() =>
            {
                ensure!(
                    http_workers.get() >= 3,
                    "Motion actions require three primary HTTP workers for task requests, withdrawal and device readback"
                );
                let path = Path::new(path);
                ensure!(
                    path.is_absolute(),
                    "Motion action profile path must be absolute"
                );
                profile.motion_actions = Some(path);
                next
            }
            [flag, path, next @ ..]
                if flag == "--assistant-descriptions"
                    && profile.assistant_descriptions.is_none() =>
            {
                let path = Path::new(path);
                ensure!(
                    path.is_absolute(),
                    "Assistant descriptions require an absolute path"
                );
                profile.assistant_descriptions = Some(path);
                next
            }
            [flag, socket, uid, next @ ..]
                if flag == "--realtime-turns" && profile.realtime.is_none() =>
            {
                let (config, remaining) = parse_realtime_turns(socket, uid, next)?;
                profile.realtime = Some(config);
                remaining
            }
            [flag, value, next @ ..]
                if flag == "--public-origin" && profile.public_origin.is_none() =>
            {
                let origin = value.to_str().context("Public origin must be text")?;
                ensure!(
                    valid_https_origin(origin),
                    "Public origin must be a canonical HTTPS origin"
                );
                profile.public_origin = Some(origin);
                next
            }
            _ => bail!("{USAGE}"),
        };
    }
    Ok(profile)
}

fn parse_camera_preview<'a>(
    socket: &'a OsString,
    stream: &'a OsString,
    sensor: &'a OsString,
    max_frame: &'a OsString,
    timeout: Duration,
    sensory_endpoints: &mut BTreeSet<&'a Path>,
) -> Result<CameraPreview<'a>> {
    ensure!(
        sensory_endpoints.insert(Path::new(socket)),
        "Repeated sensor socket"
    );
    let stream = stream.to_str().context("Camera stream must be text")?;
    let sensor = sensor.to_str().context("Camera sensor must be text")?;
    let max_bytes: usize = parse_text(max_frame, "camera byte limit")?;
    let config = camera::Config::new(Path::new(socket), stream, sensor, max_bytes, timeout)?;
    Ok(CameraPreview {
        config,
        stream,
        sensor,
    })
}

fn parse_tactile_preview<'a>(
    side: &'a OsString,
    socket: &'a OsString,
    stream: &'a OsString,
    max_frame: &'a OsString,
    timeout: Duration,
    sensory_endpoints: &mut BTreeSet<&'a Path>,
) -> Result<(&'a str, CameraPreview<'a>)> {
    ensure!(
        sensory_endpoints.insert(Path::new(socket)),
        "Repeated sensor socket"
    );
    let side = side.to_str().context("Tactile camera side must be text")?;
    let stream = stream
        .to_str()
        .context("Tactile camera stream must be text")?;
    let max_bytes: usize = parse_text(max_frame, "tactile camera byte limit")?;
    let config = camera::Config::tactile(Path::new(socket), stream, side, max_bytes, timeout)?;
    Ok((
        side,
        CameraPreview {
            config,
            stream,
            sensor: side,
        },
    ))
}

fn parse_tactile_state<'a>(
    kind: &'a OsString,
    socket: &'a OsString,
    stream: &'a OsString,
    bus: &'a OsString,
    address: &'a OsString,
    sensory_endpoints: &mut BTreeSet<&'a Path>,
) -> Result<(&'a str, (Kind, TactileConfig))> {
    ensure!(
        sensory_endpoints.insert(Path::new(socket)),
        "Repeated sensor socket"
    );
    let kind = kind
        .to_str()
        .and_then(Kind::parse)
        .context("Invalid tactile source kind")?;
    let stream = stream.to_str().context("Tactile stream must be text")?;
    let bus_number: u32 = parse_text(bus, "tactile I2C bus")?;
    let address_number: u16 = parse_text(address, "tactile I2C address")?;
    let config = TactileConfig::new(Path::new(socket), kind, stream, bus_number, address_number)?;
    Ok((stream, (kind, config)))
}

fn parse_head_axes<'a>(
    scopes: &[Scope<'a>],
    yaw: &'a OsString,
    pitch: &'a OsString,
    roll: &'a OsString,
) -> Result<[&'a str; 3]> {
    scopes
        .iter()
        .find(|scope| scope.name == "joint")
        .context("Head axes require a configured joint scope")?;
    let joints = [yaw, pitch, roll].map(|joint| joint.to_str().unwrap_or_default());
    ensure!(
        joints.iter().all(|name| !name.trim().is_empty())
            && joints[0] != joints[1]
            && joints[0] != joints[2]
            && joints[1] != joints[2],
        "Head axes require three distinct joint names"
    );
    Ok(joints)
}

fn parse_realtime_turns<'a>(
    socket: &'a OsString,
    uid: &'a OsString,
    rest: &'a [OsString],
) -> Result<(realtime::Config<'a>, &'a [OsString])> {
    let relay = Path::new(socket);
    let relay_uid: u32 = parse_text(uid, "Realtime relay UID")?;
    ensure!(
        relay.is_absolute() && relay_uid != u32::MAX,
        "Realtime requires an absolute socket and a relay UID"
    );
    let (history, remaining) = match rest {
        [dir, capacity, retention, next @ ..] if Path::new(dir).is_absolute() => {
            let capacity: NonZeroUsize = parse_text(capacity, "Realtime capacity")?;
            let retention: NonZeroU64 = parse_text(retention, "Realtime retention")?;
            (
                Some(realtime::RequestHistory {
                    directory: Path::new(dir),
                    capacity,
                    retention: Duration::from_millis(retention.get()),
                }),
                next,
            )
        }
        _ => (None, rest),
    };
    Ok((
        realtime::Config {
            relay,
            relay_uid,
            history,
        },
        remaining,
    ))
}

fn parse_label<'a>(value: &'a OsString, field: &str) -> Result<&'a str> {
    let label = value
        .to_str()
        .with_context(|| format!("Invalid {field}: must be text"))?
        .trim();
    ensure!(
        !label.is_empty() && label.len() <= 64 && !label.chars().any(char::is_control),
        "Invalid {field}"
    );
    Ok(label)
}

fn parse_text<T>(value: &OsString, field: &str) -> Result<T>
where
    T: std::str::FromStr,
    T::Err: std::error::Error + Send + Sync + 'static,
{
    value
        .to_str()
        .with_context(|| format!("{field} must be text"))?
        .parse()
        .with_context(|| format!("Invalid {field}"))
}

fn validate_profile_constraints(
    listen: SocketAddr,
    task_endpoint: Option<&Path>,
    profile: &ProfileOptions<'_>,
) -> Result<()> {
    ensure!(
        profile.media.touch_displays.keys().all(|stream| profile
            .media
            .tactile_states
            .get(stream)
            .is_some_and(|(kind, _)| matches!(kind, Kind::Touch))),
        "Displayed electrodes require a configured contact stream"
    );
    ensure!(
        task_endpoint.is_some()
            || (profile.motion_actions.is_none() && profile.activation_readiness.is_none()),
        "Motion actions and activation readiness require a Task socket"
    );
    ensure!(
        profile.assistant_descriptions.is_none()
            || (profile.motion_actions.is_some()
                && profile
                    .realtime
                    .as_ref()
                    .is_some_and(|config| config.history.is_some())),
        "Voice skill descriptions require motion actions and request history"
    );
    ensure!(
        profile.realtime.is_none() || listen.ip().is_loopback(),
        "Realtime voice requires a private loopback Console listener"
    );
    ensure!(
        profile.media.robot_pose_socket.is_none() || profile.media.model.is_some(),
        "Robot pose socket requires a robot preview manifest"
    );
    Ok(())
}

fn build_lanes(
    listen: SocketAddr,
    first: Option<u16>,
    media: &MediaConfig<'_>,
    has_recorder: bool,
    public: bool,
) -> Result<Vec<Binding>> {
    let media_lane = match (media.camera.is_some(), media.model.is_some()) {
        (true, true) => Some(Lane::CameraAndModel),
        (true, false) => Some(Lane::Camera),
        (false, true) => Some(Lane::Model),
        (false, false) => None,
    };
    let roles = media_lane
        .into_iter()
        .chain(media.tactile_previews.keys().map(|_| Lane::Camera))
        .chain(media.tactile_states.keys().map(|_| Lane::Tactile))
        .chain(has_recorder.then_some(Lane::Recorder))
        .collect::<Vec<_>>();
    lane_bindings(listen, first, roles, public)
}

fn lane_bindings(
    listen: SocketAddr,
    first: Option<u16>,
    roles: Vec<Lane>,
    public: bool,
) -> Result<Vec<Binding>> {
    let count = roles.len();
    ensure!(
        !public || listen.port() != 0,
        "Set a fixed private Console port for HTTPS"
    );
    if let Some(first) = first {
        let end = usize::from(first) + count;
        ensure!(
            first != 0 && count != 0 && end <= usize::from(u16::MAX) + 1,
            "HTTP lane port range must fit the configured lanes"
        );
        ensure!(
            !(usize::from(first)..end).contains(&usize::from(listen.port())),
            "HTTP lane port range overlaps the console port"
        );
    } else {
        ensure!(
            count == 0 || (listen.ip().is_loopback() && !public),
            "Set --http-lane-start-port for the configured board or HTTPS lanes"
        );
    }
    Ok(roles
        .into_iter()
        .enumerate()
        .map(|(offset, lane)| {
            let port = first.map_or(0, |first| first + offset as u16);
            Binding {
                address: SocketAddr::new(listen.ip(), port),
                lane,
                public,
            }
        })
        .collect())
}

fn valid_https_origin(origin: &str) -> bool {
    let Some(authority) = origin.strip_prefix("https://") else {
        return false;
    };
    let port = if let Some(address) = authority.strip_prefix('[') {
        let Some((host, rest)) = address.split_once(']') else {
            return false;
        };
        let Ok(ip) = host.parse::<Ipv6Addr>() else {
            return false;
        };
        // URL serialization uses hex for the tail of an IPv4-mapped IPv6 address.
        let canonical = match ip.segments() {
            [0, 0, 0, 0, 0, 0xffff, high, low] => format!("::ffff:{high:x}:{low:x}"),
            _ => ip.to_string(),
        };
        if host != canonical {
            return false;
        }
        if rest.is_empty() {
            return true;
        }
        rest.strip_prefix(':').unwrap_or_default()
    } else {
        let (host, port) = authority.split_once(':').unwrap_or((authority, ""));
        let domain = host.strip_suffix('.').unwrap_or(host);
        let last = domain.rsplit('.').next().unwrap_or_default();
        let numeric = last.bytes().all(|byte| byte.is_ascii_digit())
            || last
                .strip_prefix("0x")
                .is_some_and(|suffix| suffix.bytes().all(|byte| byte.is_ascii_hexdigit()));
        // Browsers interpret numeric host endings as IPv4, even in non-dotted forms.
        let valid_host = if numeric {
            host.parse::<Ipv4Addr>()
                .is_ok_and(|ip| ip.to_string() == host)
        } else {
            domain.split('.').all(|label| {
                !label.is_empty()
                    && label.len() <= 63
                    && !label.starts_with('-')
                    && !label.ends_with('-')
                    && label.bytes().all(|byte| {
                        byte.is_ascii_lowercase() || byte.is_ascii_digit() || byte == b'-'
                    })
            })
        };
        if !valid_host {
            return false;
        }
        if host == authority {
            return true;
        }
        port
    };
    port.parse::<u16>()
        .is_ok_and(|number| number != 0 && number != 443 && number.to_string() == port)
}

pub(super) const USAGE: &str = "Usage: onboard-console <http-address> [<runtime-socket>] <io-timeout-ms> --http-workers <count> [--http-lane-start-port <port>] [--control-idle-ms <ms>] [--control-scope <name> <socket> <binding> <mode> ...] [--observation-socket <absolute-path> [--observation-local-max-age-ms <ms>]] [--gimbal-observation-socket <absolute-path> [<binding>]] [--head-axes <yaw-joint> <pitch-joint> <roll-joint>] [--camera-preview <socket> <stream> <sensor> <max-frame-bytes>] [--tactile-preview <left|right> <socket> <stream> <max-frame-bytes>]... [--tactile-state <pressure|touch> <socket> <stream> <i2c-bus> <i2c-address>]... [--tactile-electrode <stream> <index> <point>]... [--robot-preview <absolute-model-manifest> [--robot-pose-socket <absolute-socket>]] [--simulation-reset] [--backend-label <label>] [--camera-label <label>] [--local-camera-preview] [--disable-robot-target] [--recorder-control <absolute-socket>] [--motion-actions <absolute-profile>] [--realtime-turns <absolute-relay-socket> <relay-uid> [<absolute-state-directory> <retained-turns> <retention-ms>] [--assistant-descriptions <absolute-path>]] [--public-origin <https-origin>] [--activation-readiness <absolute-socket>]";
