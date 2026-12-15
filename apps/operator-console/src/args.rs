// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use std::{
    collections::{BTreeMap, BTreeSet},
    ffi::OsString,
    fmt,
    fs::File,
    io::Read,
    net::{Ipv4Addr, Ipv6Addr, SocketAddr},
    num::{NonZeroU32, NonZeroU64, NonZeroUsize},
    path::{Component, Path, PathBuf},
    time::Duration,
};

use anyhow::{Context, Result, bail, ensure};
use onboard_operator_client::{camera, tactile::Config as TactileConfig, tactile::Kind};
use serde::{Deserialize, Deserializer, de};
use sha2::{Digest, Sha256};

use crate::{control::Scope, realtime};

const MAX_CONFIG_BYTES: u64 = 1024 * 1024;
const SUPPORTED_CONFIG_VERSION: u8 = 1;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(super) enum Invocation {
    Serve,
    Qualification,
    Motion,
    Activation,
}

pub(super) struct CameraPreview {
    pub config: camera::Config,
    pub stream: String,
    pub sensor: String,
}

pub(super) struct HttpConfig {
    pub listen: SocketAddr,
    pub public_origin: Option<String>,
    pub timeout: Duration,
    pub workers: NonZeroUsize,
}

#[derive(Clone, Copy, Debug, Default, Deserialize, Eq, PartialEq)]
#[serde(rename_all = "kebab-case")]
pub(super) enum TargetKind {
    Simulation,
    #[default]
    Robot,
}

#[derive(Clone, Copy, Debug, Deserialize, Eq, PartialEq)]
#[serde(rename_all = "kebab-case")]
pub(super) enum MotionIdlePolicy {
    UprightHold,
    Withdraw,
}

pub(super) struct ControlConfig {
    pub scopes: Vec<Scope>,
    pub idle_timeout: Option<Duration>,
    pub target_kind: TargetKind,
    pub motion_idle_policy: Option<MotionIdlePolicy>,
}

pub(super) struct ObservationConfig {
    pub body: Option<(PathBuf, Option<Duration>)>,
    pub gimbal: Option<(PathBuf, String)>,
}

#[derive(Default)]
pub(super) struct MediaConfig {
    pub camera: Option<CameraPreview>,
    pub tactile_previews: BTreeMap<String, CameraPreview>,
    pub tactile_states: BTreeMap<String, TactileConfig>,
    pub touch_displays: BTreeMap<String, BTreeMap<u8, String>>,
    pub vision_tactile: BTreeMap<String, PathBuf>,
    pub model: Option<PathBuf>,
    pub robot_pose_socket: Option<PathBuf>,
}

pub(super) struct TaskConfig {
    pub endpoint: Option<PathBuf>,
    pub activation_readiness: Option<PathBuf>,
    pub motion_actions: Option<PathBuf>,
    pub assistant_descriptions: Option<PathBuf>,
}

pub(super) struct Configuration {
    pub config_sha256: String,
    pub http: HttpConfig,
    pub control: ControlConfig,
    pub observation: ObservationConfig,
    pub media: MediaConfig,
    pub task: TaskConfig,
    pub realtime: Option<realtime::Config>,
    pub recorder: Option<PathBuf>,
    pub audio_socket: Option<PathBuf>,
    pub board_monitor_socket: Option<PathBuf>,
}

pub(super) fn parse_cli(args: &[OsString]) -> Result<(Invocation, &Path)> {
    match args {
        [cmd, flag, path] if cmd == "serve" && flag == "--config" => {
            Ok((Invocation::Serve, Path::new(path)))
        }
        [cmd, flag, path] if cmd == "check-config" && flag == "--config" => {
            Ok((Invocation::Qualification, Path::new(path)))
        }
        [cmd, projection, flag, path]
            if cmd == "check-config" && projection == "--motion" && flag == "--config" =>
        {
            Ok((Invocation::Motion, Path::new(path)))
        }
        [cmd, projection, flag, path]
            if cmd == "check-config" && projection == "--activation" && flag == "--config" =>
        {
            Ok((Invocation::Activation, Path::new(path)))
        }
        _ => bail!("{USAGE}"),
    }
}

pub(super) fn load(path: &Path) -> Result<Configuration> {
    let file = File::open(path)
        .with_context(|| format!("Open console configuration {}", path.display()))?;
    let mut bytes = Vec::new();
    file.take(MAX_CONFIG_BYTES + 1)
        .read_to_end(&mut bytes)
        .with_context(|| format!("Read console configuration {}", path.display()))?;
    ensure!(
        bytes.len() as u64 <= MAX_CONFIG_BYTES,
        "Console configuration exceeds the {} byte limit",
        MAX_CONFIG_BYTES
    );
    parse_bytes(&bytes)
}

pub(super) fn parse_bytes(bytes: &[u8]) -> Result<Configuration> {
    let config_sha256 = format!("{:x}", Sha256::digest(bytes));
    let value: UniqueJsonValue =
        serde_json::from_slice(bytes).context("Parse console configuration")?;
    validate_config_json_shapes(&value.0)?;
    let raw: RawConfig = serde_json::from_value(value.0).context("Parse console configuration")?;
    build_configuration(raw, config_sha256)
}

/// JSON value wrapper that rejects duplicate object keys at every nesting depth.
struct UniqueJsonValue(serde_json::Value);

impl<'de> Deserialize<'de> for UniqueJsonValue {
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        struct Visitor;

        impl<'de> de::Visitor<'de> for Visitor {
            type Value = serde_json::Value;

            fn expecting(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
                formatter.write_str("any valid JSON value with unique object keys")
            }

            fn visit_bool<E>(self, v: bool) -> Result<Self::Value, E> {
                Ok(serde_json::Value::Bool(v))
            }

            fn visit_i64<E>(self, v: i64) -> Result<Self::Value, E> {
                Ok(serde_json::Value::from(v))
            }

            fn visit_u64<E>(self, v: u64) -> Result<Self::Value, E> {
                Ok(serde_json::Value::from(v))
            }

            fn visit_f64<E: de::Error>(self, v: f64) -> Result<Self::Value, E> {
                serde_json::Number::from_f64(v)
                    .map(serde_json::Value::Number)
                    .ok_or_else(|| de::Error::custom("non-finite JSON number"))
            }

            fn visit_str<E>(self, v: &str) -> Result<Self::Value, E> {
                Ok(serde_json::Value::String(v.to_owned()))
            }

            fn visit_string<E>(self, v: String) -> Result<Self::Value, E> {
                Ok(serde_json::Value::String(v))
            }

            fn visit_unit<E>(self) -> Result<Self::Value, E> {
                Ok(serde_json::Value::Null)
            }

            fn visit_seq<A: de::SeqAccess<'de>>(self, mut seq: A) -> Result<Self::Value, A::Error> {
                let mut items = Vec::new();
                while let Some(item) = seq.next_element::<UniqueJsonValue>()? {
                    items.push(item.0);
                }
                Ok(serde_json::Value::Array(items))
            }

            fn visit_map<M: de::MapAccess<'de>>(self, mut map: M) -> Result<Self::Value, M::Error> {
                let mut entries = serde_json::Map::new();
                while let Some((key, value)) = map.next_entry::<String, UniqueJsonValue>()? {
                    if entries.contains_key(&key) {
                        return Err(de::Error::custom(format!(
                            "duplicate configuration key {key}"
                        )));
                    }
                    entries.insert(key, value.0);
                }
                Ok(serde_json::Value::Object(entries))
            }
        }

        deserializer.deserialize_any(Visitor).map(UniqueJsonValue)
    }
}

fn require_optional_object<'a>(
    parent: &'a serde_json::Map<String, serde_json::Value>,
    key: &str,
    label: &str,
) -> Result<Option<&'a serde_json::Map<String, serde_json::Value>>> {
    match parent.get(key) {
        None | Some(serde_json::Value::Null) => Ok(None),
        Some(serde_json::Value::Object(map)) => Ok(Some(map)),
        Some(_) => bail!("{label} must be a JSON object"),
    }
}

fn require_optional_object_array<'a>(
    parent: &'a serde_json::Map<String, serde_json::Value>,
    key: &str,
    label: &str,
) -> Result<Vec<&'a serde_json::Map<String, serde_json::Value>>> {
    match parent.get(key) {
        None | Some(serde_json::Value::Null) => Ok(Vec::new()),
        Some(serde_json::Value::Array(items)) => items
            .iter()
            .map(|item| {
                item.as_object()
                    .with_context(|| format!("{label} entries must be JSON objects"))
            })
            .collect(),
        Some(_) => bail!("{label} must be a JSON array"),
    }
}

fn validate_config_json_shapes(root: &serde_json::Value) -> Result<()> {
    let top = root
        .as_object()
        .context("Console configuration must be a JSON object")?;
    if let Some(control) = require_optional_object(top, "control", "control")? {
        require_optional_object_array(control, "scopes", "control.scopes")?;
    }
    if let Some(observations) = require_optional_object(top, "observations", "observations")? {
        require_optional_object(observations, "body", "observations.body")?;
        require_optional_object(observations, "gimbal", "observations.gimbal")?;
    }
    if let Some(media) = require_optional_object(top, "media", "media")? {
        require_optional_object(media, "camera", "media.camera")?;
        if let Some(previews) =
            require_optional_object(media, "tactile_previews", "media.tactile_previews")?
        {
            for (side, preview) in previews {
                ensure!(
                    preview.is_object(),
                    "media.tactile_previews.{side} must be a JSON object"
                );
            }
        }
        for state in require_optional_object_array(media, "tactile_states", "media.tactile_states")?
        {
            require_optional_object(state, "electrodes", "media.tactile_states[].electrodes")?;
        }
        require_optional_object(media, "vision_tactile", "media.vision_tactile")?;
    }
    require_optional_object(top, "task", "task")?;
    if let Some(realtime) = require_optional_object(top, "realtime", "realtime")? {
        require_optional_object(realtime, "history", "realtime.history")?;
    }
    Ok(())
}

fn default_http_workers() -> NonZeroUsize {
    NonZeroUsize::new(4).expect("non-zero default worker count")
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawConfig {
    version: u8,
    listen: SocketAddr,
    #[serde(default)]
    public_origin: Option<String>,
    io_timeout_ms: u64,
    #[serde(default = "default_http_workers")]
    http_workers: NonZeroUsize,
    #[serde(default)]
    target_kind: TargetKind,
    #[serde(default)]
    motion_idle_policy: Option<MotionIdlePolicy>,
    #[serde(default)]
    control: RawControl,
    #[serde(default)]
    observations: RawObservations,
    #[serde(default)]
    media: RawMedia,
    #[serde(default)]
    task: RawTask,
    #[serde(default)]
    realtime: Option<RawRealtime>,
    #[serde(default)]
    recorder_socket: Option<PathBuf>,
    #[serde(default)]
    audio_socket: Option<PathBuf>,
    #[serde(default)]
    board_monitor_socket: Option<PathBuf>,
}

#[derive(Default, Deserialize)]
#[serde(deny_unknown_fields)]
struct RawControl {
    #[serde(default)]
    idle_timeout_ms: Option<NonZeroU32>,
    #[serde(default)]
    scopes: Vec<RawScope>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawScope {
    name: String,
    socket: PathBuf,
    binding: String,
    mode: String,
}

#[derive(Default, Deserialize)]
#[serde(deny_unknown_fields)]
struct RawObservations {
    #[serde(default)]
    body: Option<RawBodyObservation>,
    #[serde(default)]
    gimbal: Option<RawGimbalObservation>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawBodyObservation {
    socket: PathBuf,
    #[serde(default)]
    local_max_age_ms: Option<u64>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawGimbalObservation {
    socket: PathBuf,
    #[serde(default)]
    binding: Option<String>,
}

#[derive(Default, Deserialize)]
#[serde(deny_unknown_fields)]
struct RawMedia {
    #[serde(default)]
    camera: Option<RawCameraPreview>,
    #[serde(default, deserialize_with = "unique_map")]
    tactile_previews: BTreeMap<String, RawTactilePreview>,
    #[serde(default)]
    tactile_states: Vec<RawTactileState>,
    #[serde(default, deserialize_with = "unique_map")]
    vision_tactile: BTreeMap<String, PathBuf>,
    #[serde(default)]
    robot_preview: Option<PathBuf>,
    #[serde(default)]
    robot_pose_socket: Option<PathBuf>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawCameraPreview {
    socket: PathBuf,
    stream: String,
    sensor: String,
    max_frame_bytes: usize,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawTactilePreview {
    socket: PathBuf,
    stream: String,
    max_frame_bytes: usize,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawTactileState {
    kind: String,
    socket: PathBuf,
    stream: String,
    i2c_bus: u32,
    i2c_address: u16,
    #[serde(default, deserialize_with = "unique_map")]
    electrodes: BTreeMap<u8, String>,
}

#[derive(Default, Deserialize)]
#[serde(deny_unknown_fields)]
struct RawTask {
    #[serde(default)]
    socket: Option<PathBuf>,
    #[serde(default)]
    activation_readiness: Option<PathBuf>,
    #[serde(default)]
    motion_actions: Option<PathBuf>,
    #[serde(default)]
    assistant_descriptions: Option<PathBuf>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawRealtime {
    relay_socket: PathBuf,
    relay_uid: u32,
    #[serde(default)]
    history: Option<RawRequestHistory>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawRequestHistory {
    directory: PathBuf,
    capacity: NonZeroUsize,
    retention_ms: NonZeroU64,
}

fn unique_map<'de, D, K, V>(deserializer: D) -> Result<BTreeMap<K, V>, D::Error>
where
    D: Deserializer<'de>,
    K: Ord + Deserialize<'de> + fmt::Display,
    V: Deserialize<'de>,
{
    struct Visitor<K, V>(std::marker::PhantomData<(K, V)>);

    impl<'de, K, V> de::Visitor<'de> for Visitor<K, V>
    where
        K: Ord + Deserialize<'de> + fmt::Display,
        V: Deserialize<'de>,
    {
        type Value = BTreeMap<K, V>;

        fn expecting(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
            formatter.write_str("a JSON object with unique keys")
        }

        fn visit_map<M: de::MapAccess<'de>>(self, mut map: M) -> Result<Self::Value, M::Error> {
            let mut entries = BTreeMap::new();
            while let Some((key, value)) = map.next_entry::<K, V>()? {
                if entries.contains_key(&key) {
                    return Err(de::Error::custom(format!(
                        "duplicate configuration key {key}"
                    )));
                }
                entries.insert(key, value);
            }
            Ok(entries)
        }
    }

    deserializer.deserialize_map(Visitor(std::marker::PhantomData))
}

fn validate_listen_address(listen: SocketAddr) -> Result<()> {
    ensure!(
        !listen.ip().is_multicast()
            && !matches!(listen, SocketAddr::V4(address) if address.ip().is_broadcast())
            && !matches!(listen, SocketAddr::V6(address)
                if address.scope_id() != 0 || address.ip().to_ipv4_mapped().is_some()),
        "The console requires a unicast or unspecified HTTP address without a zone"
    );
    ensure!(
        listen.ip().is_loopback() || listen.port() != 0,
        "Set an HTTP port for the board console"
    );
    Ok(())
}

fn validate_file_asset_path(path: &Path, label: &str) -> Result<()> {
    if path.is_absolute() {
        ensure!(
            !path
                .components()
                .any(|component| component == Component::ParentDir),
            "{label} requires an absolute path without parent traversal"
        );
        return Ok(());
    }
    let mut parts = path.components();
    let starts_with_payload = matches!(
        parts.next(),
        Some(Component::Normal(first)) if first == "payload"
    );
    let mut has_child = false;
    let mut all_normal = true;
    for part in parts {
        has_child = true;
        if !matches!(part, Component::Normal(_)) {
            all_normal = false;
            break;
        }
    }
    ensure!(
        starts_with_payload && has_child && all_normal,
        "{label} requires an absolute path or a confined payload path"
    );
    Ok(())
}

pub(super) fn resolve_file_asset_path(path: &Path, label: &str) -> Result<PathBuf> {
    if path.is_absolute() {
        return resolve_file_asset_path_in(Path::new("/"), path, label);
    }
    let cwd = std::env::current_dir().context("Determine working directory")?;
    resolve_file_asset_path_in(&cwd, path, label)
}

pub(super) fn resolve_file_asset_path_in(base: &Path, path: &Path, label: &str) -> Result<PathBuf> {
    validate_file_asset_path(path, label)?;
    if path.is_absolute() {
        let canonical = path
            .canonicalize()
            .with_context(|| format!("Resolve {label} {}", path.display()))?;
        ensure!(canonical.is_file(), "{label} must be a regular file");
        return Ok(canonical);
    }
    let base = base
        .canonicalize()
        .context("Resolve asset root working directory")?;
    let payload_root = base
        .join("payload")
        .canonicalize()
        .with_context(|| format!("Resolve {label} payload directory"))?;
    let canonical = base
        .join(path)
        .canonicalize()
        .with_context(|| format!("Resolve {label} {}", path.display()))?;
    ensure!(
        canonical.starts_with(&payload_root) && canonical.is_file(),
        "{label} must resolve to a file within payload/"
    );
    Ok(canonical)
}

fn build_configuration(raw: RawConfig, config_sha256: String) -> Result<Configuration> {
    ensure!(
        raw.version == SUPPORTED_CONFIG_VERSION,
        "Unsupported console configuration version {}; expected {}",
        raw.version,
        SUPPORTED_CONFIG_VERSION
    );
    validate_listen_address(raw.listen)?;
    if let Some(origin) = raw.public_origin.as_deref() {
        ensure!(
            valid_https_origin(origin),
            "Public origin must be a canonical HTTPS origin"
        );
        ensure!(
            !raw.listen.ip().is_unspecified(),
            "Set a specific private Console listen address for HTTPS"
        );
        ensure!(
            raw.listen.port() != 0,
            "Set a fixed private Console port for HTTPS"
        );
    }

    ensure!(
        raw.io_timeout_ms > 0,
        "I/O timeout must be greater than zero"
    );
    let timeout = Duration::from_millis(raw.io_timeout_ms);
    let http_workers = raw.http_workers;
    let idle_timeout = raw
        .control
        .idle_timeout_ms
        .map(|idle| Duration::from_millis(u64::from(idle.get())));

    let mut scopes = Vec::with_capacity(raw.control.scopes.len());
    let mut seen_scopes = BTreeSet::new();
    for scope in raw.control.scopes {
        ensure!(
            scope.socket.is_absolute(),
            "Control scope socket path must be absolute"
        );
        ensure!(
            !scope.binding.trim().is_empty() && !scope.mode.trim().is_empty(),
            "Robot Control binding and mode are required"
        );
        ensure!(
            matches!(
                scope.name.as_str(),
                "joint" | "gimbal" | "teaching" | "playback"
            ),
            "Unknown control scope"
        );
        ensure!(
            seen_scopes.insert(scope.name.clone()),
            "Repeated control scope"
        );
        scopes.push(Scope {
            name: scope.name,
            socket: scope.socket,
            binding: scope.binding,
            mode: scope.mode,
        });
    }

    let body_observation = match raw.observations.body {
        Some(body) => {
            ensure!(
                body.socket.is_absolute(),
                "Body observation socket path must be absolute"
            );
            Some((
                body.socket,
                body.local_max_age_ms.map(Duration::from_millis),
            ))
        }
        None => None,
    };

    let gimbal_scope_binding = scopes
        .iter()
        .find(|scope| scope.name == "gimbal")
        .map(|scope| scope.binding.as_str());
    let gimbal_observation = match raw.observations.gimbal {
        Some(gimbal) => {
            ensure!(
                gimbal.socket.is_absolute(),
                "Gimbal observation socket path must be absolute"
            );
            let binding = match gimbal.binding {
                Some(binding) => {
                    ensure!(
                        !binding.trim().is_empty()
                            && gimbal_scope_binding.is_none_or(|expected| expected == binding),
                        "Gimbal observation binding must match the configured gimbal scope"
                    );
                    binding
                }
                None => gimbal_scope_binding
                    .context("Specify the expected binding for the Gimbal observation")?
                    .to_owned(),
            };
            Some((gimbal.socket, binding))
        }
        None => None,
    };

    let observation = ObservationConfig {
        body: body_observation,
        gimbal: gimbal_observation,
    };
    validate_control_and_observations(&scopes, idle_timeout, http_workers, &observation)?;

    let mut media = MediaConfig::default();
    let mut sensory_endpoints = BTreeSet::new();
    if let Some(camera) = raw.media.camera {
        ensure!(
            sensory_endpoints.insert(camera.socket.clone()),
            "Repeated sensor socket"
        );
        let config = camera::Config::new(
            &camera.socket,
            &camera.stream,
            &camera.sensor,
            camera.max_frame_bytes,
            timeout,
        )?;
        media.camera = Some(CameraPreview {
            config,
            stream: camera.stream,
            sensor: camera.sensor,
        });
    }
    for (side, preview) in raw.media.tactile_previews {
        ensure!(
            sensory_endpoints.insert(preview.socket.clone()),
            "Repeated sensor socket"
        );
        let config = camera::Config::tactile(
            &preview.socket,
            &preview.stream,
            &side,
            preview.max_frame_bytes,
            timeout,
        )?;
        media.tactile_previews.insert(
            side.clone(),
            CameraPreview {
                config,
                stream: preview.stream,
                sensor: side,
            },
        );
    }
    for state in raw.media.tactile_states {
        ensure!(
            sensory_endpoints.insert(state.socket.clone()),
            "Repeated sensor socket"
        );
        let kind = Kind::parse(&state.kind).context("Invalid tactile source kind")?;
        let config = TactileConfig::new(
            &state.socket,
            kind,
            &state.stream,
            state.i2c_bus,
            state.i2c_address,
        )?;
        ensure!(
            media
                .tactile_states
                .insert(state.stream.clone(), config)
                .is_none(),
            "Repeated tactile stream"
        );
        if !state.electrodes.is_empty() {
            ensure!(
                matches!(kind, Kind::Touch),
                "Displayed electrodes require a configured contact stream"
            );
            for point in state.electrodes.values() {
                ensure!(
                    !point.is_empty() && point.len() <= 255,
                    "Invalid tactile display point"
                );
            }
            media.touch_displays.insert(state.stream, state.electrodes);
        }
    }
    for (side, path) in raw.media.vision_tactile {
        ensure!(
            matches!(side.as_str(), "left" | "right"),
            "Vision tactile side must be left or right"
        );
        ensure!(
            path.is_absolute(),
            "Vision tactile socket path must be absolute"
        );
        ensure!(
            sensory_endpoints.insert(path.clone()),
            "Repeated sensor socket"
        );
        media.vision_tactile.insert(side, path);
    }
    if let Some(model) = raw.media.robot_preview {
        validate_file_asset_path(&model, "Robot preview manifest")?;
        media.model = Some(model);
    }
    if let Some(pose_socket) = raw.media.robot_pose_socket {
        ensure!(
            pose_socket.is_absolute(),
            "Robot pose socket must be absolute"
        );
        ensure!(
            media.model.is_some(),
            "Robot pose socket requires a robot preview manifest"
        );
        media.robot_pose_socket = Some(pose_socket);
    }

    if let Some(ref endpoint) = raw.task.socket {
        ensure!(endpoint.is_absolute(), "Task socket path must be absolute");
    }
    if let Some(ref path) = raw.task.activation_readiness {
        ensure!(
            path.is_absolute()
                && path.file_name().is_some()
                && raw.task.socket.as_deref() != Some(path.as_path())
                && !path
                    .components()
                    .any(|component| component == Component::ParentDir),
            "Console activation readiness requires a distinct absolute socket path"
        );
    }
    if let Some(ref path) = raw.task.motion_actions {
        ensure!(
            http_workers.get() >= 3,
            "Motion actions require three primary HTTP workers for task requests, withdrawal and device readback"
        );
        validate_file_asset_path(path, "Motion action profile")?;
    }
    if let Some(ref path) = raw.task.assistant_descriptions {
        validate_file_asset_path(path, "Assistant descriptions")?;
    }
    ensure!(
        raw.task.socket.is_some()
            || (raw.task.motion_actions.is_none() && raw.task.activation_readiness.is_none()),
        "Motion actions and activation readiness require a Task socket"
    );

    let realtime = match raw.realtime {
        Some(rt) => {
            ensure!(
                rt.relay_socket.is_absolute() && rt.relay_uid != u32::MAX,
                "Realtime requires an absolute socket and a relay UID"
            );
            let history = match rt.history {
                Some(history) => {
                    ensure!(
                        history.directory.is_absolute(),
                        "Realtime history directory must be absolute"
                    );
                    Some(realtime::RequestHistory {
                        directory: history.directory,
                        capacity: history.capacity,
                        retention: Duration::from_millis(history.retention_ms.get()),
                    })
                }
                None => None,
            };
            Some(realtime::Config {
                relay: rt.relay_socket,
                relay_uid: rt.relay_uid,
                history,
            })
        }
        None => None,
    };

    ensure!(
        raw.task.assistant_descriptions.is_none()
            || (raw.task.motion_actions.is_some()
                && realtime
                    .as_ref()
                    .is_some_and(|config| config.history.is_some())),
        "Voice skill descriptions require motion actions and request history"
    );

    if let Some(ref path) = raw.recorder_socket {
        ensure!(
            path.is_absolute(),
            "Recorder control socket path must be absolute"
        );
    }
    if let Some(ref path) = raw.audio_socket {
        ensure!(
            path.is_absolute(),
            "Audio provider socket path must be absolute"
        );
    }
    if let Some(ref path) = raw.board_monitor_socket {
        ensure!(
            path.is_absolute(),
            "Board monitor socket path must be absolute"
        );
    }

    Ok(Configuration {
        config_sha256,
        http: HttpConfig {
            listen: raw.listen,
            public_origin: raw.public_origin,
            timeout,
            workers: http_workers,
        },
        control: ControlConfig {
            scopes,
            idle_timeout,
            target_kind: raw.target_kind,
            motion_idle_policy: raw.motion_idle_policy,
        },
        observation,
        media,
        task: TaskConfig {
            endpoint: raw.task.socket,
            activation_readiness: raw.task.activation_readiness,
            motion_actions: raw.task.motion_actions,
            assistant_descriptions: raw.task.assistant_descriptions,
        },
        realtime,
        recorder: raw.recorder_socket,
        audio_socket: raw.audio_socket,
        board_monitor_socket: raw.board_monitor_socket,
    })
}

fn validate_control_and_observations(
    scopes: &[Scope],
    idle_timeout: Option<Duration>,
    http_workers: NonZeroUsize,
    observation: &ObservationConfig,
) -> Result<()> {
    if !scopes.is_empty() {
        ensure!(
            idle_timeout.is_some(),
            "Set control.idle_timeout_ms for the configured Control scopes"
        );
        ensure!(
            http_workers.get() >= 3,
            "Control requires at least three primary HTTP workers"
        );
    }
    let body_socket = observation.body.as_ref().map(|(path, _)| path.as_path());
    let gimbal_socket = observation.gimbal.as_ref().map(|(path, _)| path.as_path());
    ensure!(
        (body_socket.is_none() || body_socket != gimbal_socket)
            && scopes.iter().all(|scope| {
                Some(scope.socket.as_path()) != body_socket
                    && Some(scope.socket.as_path()) != gimbal_socket
            }),
        "Each observation stream requires a separate socket"
    );
    Ok(())
}

fn valid_https_origin(origin: &str) -> bool {
    let Some(authority) = origin.strip_prefix("https://") else {
        return false;
    };
    let Some((host, port)) = crate::server::split_authority(authority, 443) else {
        return false;
    };
    // Explicit `:443` is non-canonical in URL origin serialization.
    if port == 443 && authority.len() != host.len() {
        return false;
    }
    if let Some(inner) = host.strip_prefix('[').and_then(|s| s.strip_suffix(']')) {
        let Ok(ip) = inner.parse::<Ipv6Addr>() else {
            return false;
        };
        let canonical = match ip.segments() {
            [0, 0, 0, 0, 0, 0xffff, high, low] => format!("::ffff:{high:x}:{low:x}"),
            _ => ip.to_string(),
        };
        return inner == canonical;
    }
    crate::server::is_canonical_dns_host(host)
        || host
            .parse::<Ipv4Addr>()
            .is_ok_and(|ip| ip.to_string() == host)
}

pub(super) const USAGE: &str = "\
Usage:
  onboard-console serve --config <file.json>
  onboard-console check-config [--motion | --activation] --config <file.json>
  onboard-console -h | --help
  onboard-console -V | --version";

#[cfg(test)]
mod tests {
    use super::*;

    fn os(args: &[&str]) -> Vec<OsString> {
        args.iter().map(OsString::from).collect()
    }

    #[test]
    fn parse_cli_accepts_only_serve_and_check_config_modes() {
        assert_eq!(
            parse_cli(&os(&["serve", "--config", "/tmp/c.json"])).unwrap(),
            (Invocation::Serve, Path::new("/tmp/c.json"))
        );
        assert_eq!(
            parse_cli(&os(&["check-config", "--config", "/tmp/c.json"])).unwrap(),
            (Invocation::Qualification, Path::new("/tmp/c.json"))
        );
        assert_eq!(
            parse_cli(&os(&[
                "check-config",
                "--motion",
                "--config",
                "/tmp/c.json"
            ]))
            .unwrap(),
            (Invocation::Motion, Path::new("/tmp/c.json"))
        );
        assert_eq!(
            parse_cli(&os(&[
                "check-config",
                "--activation",
                "--config",
                "/tmp/c.json"
            ]))
            .unwrap(),
            (Invocation::Activation, Path::new("/tmp/c.json"))
        );
        assert!(parse_cli(&os(&["127.0.0.1:8080", "2000", "--http-workers", "4"])).is_err());
        assert!(parse_cli(&os(&["serve"])).is_err());
    }

    #[test]
    fn parse_allows_unspecified_bind_with_fixed_port_and_realtime_relay() {
        let json = serde_json::json!({
            "version": 1,
            "listen": "0.0.0.0:8088",
            "io_timeout_ms": 6000,
            "http_workers": 4,
            "realtime": {
                "relay_socket": "/run/onboard/realtime-relay.sock",
                "relay_uid": 982
            }
        });
        let cfg = parse_bytes(json.to_string().as_bytes())
            .expect("0.0.0.0:8088 with realtime relay should parse");
        assert_eq!(cfg.http.listen, "0.0.0.0:8088".parse().unwrap());
        assert_eq!(cfg.control.target_kind, TargetKind::Robot);
        assert_eq!(cfg.control.motion_idle_policy, None);
        assert!(cfg.realtime.is_some());
        assert_eq!(cfg.config_sha256.len(), 64);
    }

    #[test]
    fn parse_rejects_unspecified_bind_without_port_multicast_and_unknown_fields() {
        let zero_port = serde_json::json!({
            "version": 1,
            "listen": "0.0.0.0:0",
            "io_timeout_ms": 2000
        });
        assert!(parse_bytes(zero_port.to_string().as_bytes()).is_err());

        let multicast = serde_json::json!({
            "version": 1,
            "listen": "224.0.0.1:8088",
            "io_timeout_ms": 2000
        });
        assert!(parse_bytes(multicast.to_string().as_bytes()).is_err());

        let wrong_version = serde_json::json!({
            "version": 2,
            "listen": "127.0.0.1:8080",
            "io_timeout_ms": 2000
        });
        assert!(parse_bytes(wrong_version.to_string().as_bytes()).is_err());

        for removed in [
            "simulation_reset",
            "local_camera_preview",
            "disable_robot_target",
            "backend_label",
            "camera_label",
        ] {
            let mut obj = serde_json::json!({
                "version": 1,
                "listen": "127.0.0.1:8080",
                "io_timeout_ms": 2000
            });
            obj[removed] = serde_json::json!(true);
            assert!(
                parse_bytes(obj.to_string().as_bytes()).is_err(),
                "removed field {removed} must be rejected by deny_unknown_fields"
            );
        }
    }

    #[test]
    fn parse_supports_target_kind_motion_idle_policy_and_tactile_electrodes() {
        let sim = serde_json::json!({
            "version": 1,
            "listen": "127.0.0.1:8080",
            "io_timeout_ms": 2000,
            "target_kind": "simulation",
            "motion_idle_policy": "withdraw",
            "media": {
                "tactile_states": [
                    {
                        "kind": "touch",
                        "socket": "/run/tactile/touch.sock",
                        "stream": "touch-front",
                        "i2c_bus": 5,
                        "i2c_address": 90,
                        "electrodes": { "0": "Forehead", "1": "Crown" }
                    }
                ]
            }
        });
        let cfg = parse_bytes(sim.to_string().as_bytes()).expect("valid simulation config");
        assert_eq!(cfg.control.target_kind, TargetKind::Simulation);
        assert_eq!(
            cfg.control.motion_idle_policy,
            Some(MotionIdlePolicy::Withdraw)
        );
        assert_eq!(cfg.media.touch_displays["touch-front"][&0], "Forehead");

        // Electrodes on pressure stream must be rejected.
        let bad_pressure = serde_json::json!({
            "version": 1,
            "listen": "127.0.0.1:8080",
            "io_timeout_ms": 2000,
            "media": {
                "tactile_states": [
                    {
                        "kind": "pressure",
                        "socket": "/run/tactile/pressure.sock",
                        "stream": "pressure-matrix",
                        "i2c_bus": 4,
                        "i2c_address": 76,
                        "electrodes": { "0": "Bad" }
                    }
                ]
            }
        });
        assert!(parse_bytes(bad_pressure.to_string().as_bytes()).is_err());

        // Duplicate keys in map or struct must be rejected.
        let dup_keys = r#"{
            "version": 1,
            "listen": "127.0.0.1:8080",
            "io_timeout_ms": 2000,
            "media": {
                "vision_tactile": { "left": "/run/a.sock", "left": "/run/b.sock" }
            }
        }"#;
        assert!(parse_bytes(dup_keys.as_bytes()).is_err());

        let dup_top = r#"{
            "version": 1,
            "version": 1,
            "listen": "127.0.0.1:8080",
            "io_timeout_ms": 2000
        }"#;
        assert!(parse_bytes(dup_top.as_bytes()).is_err());
    }

    #[test]
    fn parse_rejects_zero_timeout_invalid_scopes_and_positional_arrays() {
        // Zero I/O timeout must be rejected during pre-flight validation.
        let zero_timeout = serde_json::json!({
            "version": 1,
            "listen": "127.0.0.1:8080",
            "io_timeout_ms": 0
        });
        assert!(parse_bytes(zero_timeout.to_string().as_bytes()).is_err());

        // Unknown control scope, repeated scope, empty binding, and empty mode must fail.
        for bad_scopes in [
            serde_json::json!([{
                "name": "unknown",
                "socket": "/run/control.sock",
                "binding": "b",
                "mode": "m"
            }]),
            serde_json::json!([
                {"name": "gimbal", "socket": "/run/g1.sock", "binding": "b", "mode": "m"},
                {"name": "gimbal", "socket": "/run/g2.sock", "binding": "b", "mode": "m"}
            ]),
            serde_json::json!([{
                "name": "gimbal",
                "socket": "/run/g.sock",
                "binding": "   ",
                "mode": "m"
            }]),
            serde_json::json!([{
                "name": "joint",
                "socket": "/run/j.sock",
                "binding": "b",
                "mode": ""
            }]),
        ] {
            let cfg = serde_json::json!({
                "version": 1,
                "listen": "127.0.0.1:8080",
                "io_timeout_ms": 2000,
                "control": {
                    "idle_timeout_ms": 5000,
                    "scopes": bad_scopes
                }
            });
            assert!(
                parse_bytes(cfg.to_string().as_bytes()).is_err(),
                "invalid control scopes must be rejected"
            );
        }

        // Positional JSON arrays must be rejected at root and nested object fields.
        for bad_json in [
            r#"[1, "127.0.0.1:8080", null, 2000]"#,
            r#"{"version":1,"listen":"127.0.0.1:8080","io_timeout_ms":2000,"media":[]}"#,
            r#"{"version":1,"listen":"127.0.0.1:8080","io_timeout_ms":2000,"control":[]}"#,
            r#"{"version":1,"listen":"127.0.0.1:8080","io_timeout_ms":2000,"control":{"idle_timeout_ms":5000,"scopes":[["gimbal","/run/g.sock","b","m"]]}}"#,
            r#"{"version":1,"listen":"127.0.0.1:8080","io_timeout_ms":2000,"task":[]}"#,
            r#"{"version":1,"listen":"127.0.0.1:8080","io_timeout_ms":2000,"observations":[]}"#,
        ] {
            assert!(
                parse_bytes(bad_json.as_bytes()).is_err(),
                "positional JSON array must be rejected: {bad_json}"
            );
        }

        // public_origin must reject wildcard listen addresses (0.0.0.0 / ::) and duplicate vision_tactile sockets.
        for wildcard in ["0.0.0.0:8088", "[::]:8088"] {
            let cfg = serde_json::json!({
                "version": 1,
                "listen": wildcard,
                "public_origin": "https://robot.example.com",
                "io_timeout_ms": 2000
            });
            assert!(
                parse_bytes(cfg.to_string().as_bytes()).is_err(),
                "public_origin must reject wildcard listen address {wildcard}"
            );
        }
        let dup_vt = serde_json::json!({
            "version": 1,
            "listen": "127.0.0.1:8080",
            "io_timeout_ms": 2000,
            "media": {
                "vision_tactile": {
                    "left": "/run/shared.sock",
                    "right": "/run/shared.sock"
                }
            }
        });
        assert!(parse_bytes(dup_vt.to_string().as_bytes()).is_err());
    }
}
