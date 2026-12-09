// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use anyhow::{Context, Result, bail, ensure};
use onboard_hardware_sdk::provider::{Binding, camera};
use pyo3::{prelude::*, types::PyModule};
use rustix::{net::sockopt::socket_peercred, time};
use serde::Deserialize;
use serde_json::json;
use sha2::{Digest, Sha256};
use std::{
    env,
    ffi::CString,
    fs,
    io::{self, Read, Write},
    os::unix::{
        fs::{MetadataExt, PermissionsExt},
        net::{UnixDatagram, UnixListener, UnixStream},
    },
    path::{Path, PathBuf},
    sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    },
    thread,
    time::{Duration, Instant},
};

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Scene {
    path: PathBuf,
    sha256: String,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Runtime {
    schema_version: u32,
    camera_config: PathBuf,
    scene: Scene,
    /// Validated by `deny_unknown_fields` and forwarded raw to `render.py`.
    #[serde(rename = "head_axes_enabled")]
    _head_axes_enabled: bool,
    world_binding: String,
    console_origin: String,
    console_uid: u32,
    io_timeout_ms: u64,
    socket_path: PathBuf,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Camera {
    schema_version: u32,
    stream: String,
    sensor_entity: String,
    parent_body: String,
    position_m: [f64; 3],
    xyaxes: [f64; 6],
    vertical_fov_deg: f64,
    width_px: u32,
    height_px: u32,
    stride_bytes: u32,
    frame_interval: (u32, u32),
}

fn dot(left: &[f64], right: &[f64]) -> f64 {
    left.iter().zip(right).map(|(a, b)| a * b).sum()
}

impl Camera {
    fn qualify(&self) -> Result<(u32, Duration)> {
        let (x, y) = self.xyaxes.split_at(3);
        ensure!(
            self.schema_version == 1
                && !self.stream.trim().is_empty()
                && !self.sensor_entity.trim().is_empty()
                && !self.parent_body.trim().is_empty()
                && self.position_m.iter().all(|value| value.is_finite())
                && (dot(x, x) - 1.0).abs() <= 1e-6
                && (dot(y, y) - 1.0).abs() <= 1e-6
                && dot(x, y).abs() <= 1e-6
                && self.vertical_fov_deg > 0.0
                && self.vertical_fov_deg < 180.0,
            "Invalid simulation camera identity or optical configuration"
        );
        let (seconds, frames) = self.frame_interval;
        ensure!(
            seconds > 0 && frames > 0,
            "Invalid simulation camera interval"
        );
        let interval = Duration::from_secs_f64(f64::from(seconds) / f64::from(frames));
        ensure!(
            !interval.is_zero(),
            "Simulation camera interval is too short"
        );
        let frame_size =
            camera::nv12_minimum_bytes(self.width_px, self.height_px, self.stride_bytes)?;
        Ok((frame_size, interval))
    }
}

impl Runtime {
    fn qualify(&self) -> Result<()> {
        ensure!(
            self.schema_version == 1
                && self.camera_config.is_absolute()
                && self.scene.path.is_absolute()
                && self.scene.sha256.len() == 64
                && !self.world_binding.is_empty()
                && !self.console_origin.is_empty()
                && self.console_uid > 0
                && self.console_uid < u32::MAX
                && self.io_timeout_ms > 0
                && self.socket_path.is_absolute(),
            "Invalid simulation camera runtime binding"
        );
        Ok(())
    }
}

struct Renderer(Py<PyAny>);

impl Renderer {
    fn open(runtime: &str, camera: &str) -> Result<Self> {
        let script = CString::new(include_str!("render.py"))?;
        Python::attach(|py| {
            let renderer =
                PyModule::from_code(py, &script, c"camera/render.py", c"onboard_camera_render")?
                    .getattr("Renderer")?
                    .call1((runtime, camera))?;
            renderer.call_method0("open")?;
            Ok(Self(renderer.unbind()))
        })
    }

    fn frame(&self) -> Result<Option<(u64, Vec<u8>)>> {
        Python::attach(|py| Ok(self.0.bind(py).call_method0("frame")?.extract()?))
    }
}

impl Drop for Renderer {
    fn drop(&mut self) {
        if let Err(error) = Python::attach(|py| self.0.bind(py).call_method0("close").map(|_| ())) {
            eprintln!("Simulation camera renderer shutdown: {error}");
        }
    }
}

struct Endpoint<'a>(&'a Path);

impl Drop for Endpoint<'_> {
    fn drop(&mut self) {
        if let Err(error) = fs::remove_file(self.0) {
            eprintln!("Simulation camera endpoint shutdown: {error}");
        }
    }
}

fn subscribe(
    listener: &UnixListener,
    runtime: &Runtime,
    header: &[u8],
) -> io::Result<Option<UnixStream>> {
    let (mut peer, _) = match listener.accept() {
        Ok(accepted) => accepted,
        Err(error) if error.kind() == io::ErrorKind::WouldBlock => return Ok(None),
        Err(error) => return Err(error),
    };
    if socket_peercred(&peer)?.uid.as_raw() != runtime.console_uid {
        return Ok(None);
    }
    let timeout = Duration::from_millis(runtime.io_timeout_ms);
    peer.set_read_timeout(Some(timeout))?;
    peer.set_write_timeout(Some(timeout))?;
    let mut request = [0; camera::VERSION.len()];
    if peer.read_exact(&mut request).is_err()
        || &request != camera::VERSION
        || peer.write_all(header).is_err()
    {
        return Ok(None);
    }
    Ok(Some(peer))
}

fn frame_packet(renderer: &Renderer, number: u32, frame_size: u32) -> Result<Option<Vec<u8>>> {
    let Some((sampled_at, pixels)) = renderer.frame()? else {
        return Ok(None);
    };
    ensure!(
        pixels.len() == frame_size as usize,
        "Invalid simulation camera frame size"
    );
    let now = time::clock_gettime(time::ClockId::Monotonic);
    let received_ns = u64::try_from(now.tv_sec)? * 1_000_000_000 + u64::try_from(now.tv_nsec)?;
    let mut packet = Vec::with_capacity(camera::FRAME_HEADER_BYTES + pixels.len());
    packet.extend(
        camera::FrameHeader {
            payload_len: frame_size,
            sequence: number,
            skipped: None,
            driver_timestamp_ns: sampled_at,
            driver_timestamp_flags: 0,
            received_ns,
        }
        .encode()?,
    );
    packet.extend(pixels);
    Ok(Some(packet))
}

fn camera_header(runtime: &Runtime, camera: &Camera) -> Result<Vec<u8>> {
    let boot = fs::read_to_string("/proc/sys/kernel/random/boot_id")?;
    let mut binding = Sha256::new();
    binding.update(runtime.world_binding.as_bytes());
    binding.update([0]);
    binding.update(camera.sensor_entity.as_bytes());
    let id = binding.finalize()[..16].try_into()?;
    Ok(camera::Header {
        fourcc: *b"NV12",
        width: camera.width_px,
        height: camera.height_px,
        stride: camera.stride_bytes,
        interval: Some(camera::FrameInterval {
            numerator: camera.frame_interval.0,
            denominator: camera.frame_interval.1,
        }),
        stream: &camera.stream,
        source: &camera.sensor_entity,
        binding: Binding {
            boot_id: boot.trim(),
            time_namespace: fs::metadata("/proc/self/ns/time")?.ino(),
            clock_error_ns: 0,
            id,
        },
    }
    .encode()?)
}

fn serve(
    runtime: &Runtime,
    renderer: &Renderer,
    header: &[u8],
    size: u32,
    interval: Duration,
) -> Result<()> {
    let stopping = Arc::new(AtomicBool::new(false));
    for signal in [signal_hook::consts::SIGTERM, signal_hook::consts::SIGINT] {
        signal_hook::flag::register(signal, Arc::clone(&stopping))?;
    }
    let listener = UnixListener::bind(&runtime.socket_path)?;
    let _endpoint = Endpoint(&runtime.socket_path);
    fs::set_permissions(&runtime.socket_path, fs::Permissions::from_mode(0o660))?;
    listener.set_nonblocking(true)?;
    let mut notify =
        Some(env::var_os("NOTIFY_SOCKET").context("Missing simulation camera readiness socket")?);
    let mut sequence = 0u32;
    let mut latest: Option<Vec<u8>> = None;
    let mut subscriber: Option<UnixStream> = None;
    let mut next = Instant::now();
    let startup_poll = Duration::from_millis(20);
    while !stopping.load(Ordering::Relaxed) {
        let now = Instant::now();
        if now >= next {
            latest = frame_packet(renderer, sequence, size)?;
            if let Some(packet) = &latest {
                sequence = sequence.wrapping_add(1);
                if let Some(path) = notify.take() {
                    UnixDatagram::unbound()?.send_to(b"READY=1", PathBuf::from(path))?;
                }
                if let Some(peer) = subscriber.as_mut()
                    && peer.write_all(packet).is_err()
                {
                    subscriber = None;
                }
            } else {
                subscriber = None;
            }
            next = now
                + if notify.is_some() {
                    startup_poll
                } else {
                    interval
                };
        }
        if subscriber.is_none()
            && let Some(packet) = &latest
            && let Some(mut peer) = subscribe(&listener, runtime, header)?
            && peer.write_all(packet).is_ok()
        {
            subscriber = Some(peer);
        }
        thread::sleep(
            next.saturating_duration_since(Instant::now())
                .min(startup_poll),
        );
    }
    Ok(())
}

const USAGE: &str = "Usage: onboard-simulation-camera check-config|serve --config PATH";

fn main() -> Result<()> {
    let arguments: Vec<_> = env::args_os().skip(1).collect();
    if matches!(arguments.as_slice(), [flag] if flag == "--help" || flag == "-h") {
        println!("{USAGE}");
        return Ok(());
    }
    if matches!(arguments.as_slice(), [flag] if flag == "--version" || flag == "-V") {
        println!("{} {}", env!("CARGO_PKG_NAME"), env!("CARGO_PKG_VERSION"));
        return Ok(());
    }
    let [action, flag, path] = arguments.as_slice() else {
        bail!("{USAGE}");
    };
    ensure!(
        flag == "--config" && matches!(action.to_str(), Some("check-config" | "serve")),
        "{USAGE}"
    );
    let configuration = fs::read_to_string(path)?;
    let runtime: Runtime = serde_json::from_str(&configuration)?;
    runtime.qualify()?;
    let camera_configuration = fs::read_to_string(&runtime.camera_config)?;
    let camera: Camera = serde_json::from_str(&camera_configuration)?;
    let (size, interval) = camera.qualify()?;
    let header = camera_header(&runtime, &camera)?;
    let renderer = Renderer::open(&configuration, &camera_configuration)?;
    if action == "check-config" {
        println!(
            "{}",
            json!({
                "config_sha256": format!("{:x}", Sha256::digest(configuration.as_bytes())),
                "protocol": "ONBCAM01",
                "socket_path": runtime.socket_path,
                "console_uid": runtime.console_uid,
                "stream": camera.stream,
                "sensor_entity": camera.sensor_entity,
                "max_frame_bytes": size,
            })
        );
        return Ok(());
    }
    serve(&runtime, &renderer, &header, size, interval)
}
