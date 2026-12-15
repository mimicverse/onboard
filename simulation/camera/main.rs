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
        Arc, Condvar, Mutex,
        atomic::{AtomicBool, Ordering},
    },
    thread,
    time::{Duration, Instant},
};

const MAX_SUBSCRIBERS: usize = 8;
const MAX_ACCEPTS_PER_TICK: usize = 16;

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
    pose_socket: PathBuf,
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
                && self.pose_socket.is_absolute()
                && self.console_uid > 0
                && self.console_uid < u32::MAX
                && self.io_timeout_ms > 0
                && self.socket_path.is_absolute(),
            "Invalid simulation camera runtime binding"
        );
        Ok(())
    }

    fn allowed_readers(&self) -> [u32; 1] {
        [self.console_uid]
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

struct SharedFrame {
    sequence: u32,
    sampled_at_ns: u64,
    received_ns: u64,
    pixels: Vec<u8>,
}

struct FrameHubState {
    latest: Option<Arc<SharedFrame>>,
    closed: bool,
    active_subscribers: usize,
}

struct FrameHub {
    state: Mutex<FrameHubState>,
    notify: Condvar,
}

impl FrameHub {
    fn new() -> Self {
        Self {
            state: Mutex::new(FrameHubState {
                latest: None,
                closed: false,
                active_subscribers: 0,
            }),
            notify: Condvar::new(),
        }
    }

    fn publish(&self, frame: Option<Arc<SharedFrame>>) {
        let mut guard = self.state.lock().unwrap_or_else(|e| e.into_inner());
        guard.latest = frame;
        self.notify.notify_all();
    }

    fn close(&self) {
        let mut guard = self.state.lock().unwrap_or_else(|e| e.into_inner());
        guard.closed = true;
        self.notify.notify_all();
    }

    fn try_reserve(self: &Arc<Self>) -> Option<SubscriberGuard> {
        let mut guard = self.state.lock().unwrap_or_else(|e| e.into_inner());
        if guard.active_subscribers >= MAX_SUBSCRIBERS {
            return None;
        }
        guard.active_subscribers += 1;
        Some(SubscriberGuard(Arc::clone(self)))
    }

    #[cfg(test)]
    fn active_subscribers(&self) -> usize {
        self.state
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .active_subscribers
    }
}

struct SubscriberGuard(Arc<FrameHub>);

impl Drop for SubscriberGuard {
    fn drop(&mut self) {
        let mut guard = self.0.state.lock().unwrap_or_else(|e| e.into_inner());
        guard.active_subscribers = guard.active_subscribers.saturating_sub(1);
    }
}

fn frame_skipped(previous: Option<u32>, sequence: u32) -> Option<u32> {
    let distance = sequence.wrapping_sub(previous?);
    (1..=i32::MAX as u32)
        .contains(&distance)
        .then(|| distance - 1)
}

fn peer_disconnected(peer: &mut UnixStream) -> bool {
    if peer.set_nonblocking(true).is_err() {
        return true;
    }
    let mut probe = [0u8; 1];
    let disconnected = match peer.read(&mut probe) {
        Ok(0) => true,
        Ok(_) => true,
        Err(err)
            if matches!(
                err.kind(),
                io::ErrorKind::WouldBlock | io::ErrorKind::Interrupted
            ) =>
        {
            false
        }
        Err(_) => true,
    };
    if peer.set_nonblocking(false).is_err() {
        return true;
    }
    disconnected
}

fn serve_subscriber(
    mut peer: UnixStream,
    hub: Arc<FrameHub>,
    header: Arc<[u8]>,
    timeout: Duration,
    frame_size: u32,
    _guard: SubscriberGuard,
) {
    if peer.set_read_timeout(Some(timeout)).is_err()
        || peer.set_write_timeout(Some(timeout)).is_err()
    {
        return;
    }
    let mut request = [0; camera::VERSION.len()];
    if peer.read_exact(&mut request).is_err()
        || &request != camera::VERSION
        || peer.write_all(&header).is_err()
    {
        return;
    }
    let mut last_sequence: Option<u32> = None;
    let wait_step = Duration::from_millis(50).min(timeout);
    loop {
        let frame = loop {
            let maybe_frame = {
                let mut guard = hub.state.lock().unwrap_or_else(|e| e.into_inner());
                let next_for = |state: &FrameHubState| {
                    state
                        .latest
                        .as_ref()
                        .filter(|current| last_sequence != Some(current.sequence))
                        .map(Arc::clone)
                };
                if guard.closed {
                    return;
                }
                if let Some(frame) = next_for(&guard) {
                    Some(frame)
                } else {
                    guard = hub
                        .notify
                        .wait_timeout(guard, wait_step)
                        .unwrap_or_else(|e| e.into_inner())
                        .0;
                    if guard.closed {
                        return;
                    }
                    next_for(&guard)
                }
            };
            if let Some(frame) = maybe_frame {
                break frame;
            }
            if peer_disconnected(&mut peer) {
                return;
            }
        };
        let skipped = frame_skipped(last_sequence, frame.sequence);
        let Ok(wire_header) = camera::FrameHeader {
            payload_len: frame_size,
            sequence: frame.sequence,
            skipped,
            driver_timestamp_ns: frame.sampled_at_ns,
            driver_timestamp_flags: 0,
            received_ns: frame.received_ns,
        }
        .encode() else {
            return;
        };
        if peer.write_all(&wire_header).is_err() || peer.write_all(&frame.pixels).is_err() {
            return;
        }
        last_sequence = Some(frame.sequence);
    }
}

fn accept_subscribers(
    listener: &UnixListener,
    allowed_readers: &[u32],
    hub: &Arc<FrameHub>,
    header: &Arc<[u8]>,
    timeout: Duration,
    frame_size: u32,
) -> io::Result<()> {
    for _ in 0..MAX_ACCEPTS_PER_TICK {
        let (peer, _) = match listener.accept() {
            Ok(accepted) => accepted,
            Err(error) if error.kind() == io::ErrorKind::WouldBlock => return Ok(()),
            Err(error) if error.kind() == io::ErrorKind::Interrupted => continue,
            Err(error) => return Err(error),
        };
        let Ok(cred) = socket_peercred(&peer) else {
            continue;
        };
        if !allowed_readers.contains(&cred.uid.as_raw()) {
            continue;
        }
        let Some(guard) = hub.try_reserve() else {
            continue;
        };
        let hub = Arc::clone(hub);
        let header = Arc::clone(header);
        let _ = thread::Builder::new()
            .name("sim-camera-client".into())
            .spawn(move || serve_subscriber(peer, hub, header, timeout, frame_size, guard));
    }
    Ok(())
}

fn render_shared_frame(
    renderer: &Renderer,
    number: u32,
    frame_size: u32,
) -> Result<Option<Arc<SharedFrame>>> {
    let Some((sampled_at_ns, pixels)) = renderer.frame()? else {
        return Ok(None);
    };
    ensure!(
        pixels.len() == frame_size as usize,
        "Invalid simulation camera frame size"
    );
    let now = time::clock_gettime(time::ClockId::Monotonic);
    let received_ns = u64::try_from(now.tv_sec)? * 1_000_000_000 + u64::try_from(now.tv_nsec)?;
    Ok(Some(Arc::new(SharedFrame {
        sequence: number,
        sampled_at_ns,
        received_ns,
        pixels,
    })))
}

fn camera_header(runtime: &Runtime, camera: &Camera) -> Result<Vec<u8>> {
    let boot = fs::read_to_string("/proc/sys/kernel/random/boot_id")?;
    let started = Instant::now();
    let _ = time::clock_gettime(time::ClockId::Monotonic);
    let clock_error_ns = u64::try_from(started.elapsed().as_nanos()).unwrap_or(u64::MAX);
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
            clock_error_ns,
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
    let allowed_readers = runtime.allowed_readers();
    let timeout = Duration::from_millis(runtime.io_timeout_ms);
    let header: Arc<[u8]> = Arc::from(header);
    let hub = Arc::new(FrameHub::new());
    let mut sequence = 0u32;
    let mut next = Instant::now();
    let startup_poll = Duration::from_millis(20);
    while !stopping.load(Ordering::Relaxed) {
        let now = Instant::now();
        if now >= next {
            match render_shared_frame(renderer, sequence, size)? {
                Some(frame) => {
                    sequence = sequence.wrapping_add(1);
                    hub.publish(Some(frame));
                    if let Some(path) = notify.take() {
                        UnixDatagram::unbound()?.send_to(b"READY=1", PathBuf::from(path))?;
                    }
                }
                None => {
                    hub.publish(None);
                }
            }
            next = now
                + if notify.is_some() {
                    startup_poll
                } else {
                    interval
                };
        }
        accept_subscribers(&listener, &allowed_readers, &hub, &header, timeout, size)?;
        thread::sleep(
            next.saturating_duration_since(Instant::now())
                .min(startup_poll),
        );
    }
    hub.close();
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

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_runtime() -> Runtime {
        Runtime {
            schema_version: 1,
            camera_config: PathBuf::from("/run/camera-config.json"),
            scene: Scene {
                path: PathBuf::from("/run/scene.json"),
                sha256: "a".repeat(64),
            },
            _head_axes_enabled: true,
            world_binding: "sim-world".into(),
            pose_socket: PathBuf::from("/run/control/snapshots.sock"),
            console_uid: 1000,
            io_timeout_ms: 500,
            socket_path: PathBuf::from("/run/camera/camera.sock"),
        }
    }

    #[test]
    fn runtime_requires_absolute_pose_socket() {
        let rt = sample_runtime();
        rt.qualify()
            .expect("direct pose_socket runtime must qualify");
        assert_eq!(rt.allowed_readers(), [1000]);

        let mut relative_pose = sample_runtime();
        relative_pose.pose_socket = PathBuf::from("control/snapshots.sock");
        assert!(relative_pose.qualify().is_err());
    }

    fn handshake_client(client: &mut UnixStream, timeout: Duration) {
        client.set_read_timeout(Some(timeout)).unwrap();
        client.write_all(camera::VERSION).unwrap();
        let mut got_hdr = [0u8; 3];
        client.read_exact(&mut got_hdr).unwrap();
        assert_eq!(&got_hdr, b"HDR");
    }

    fn read_frame(client: &mut UnixStream) -> (camera::FrameHeader, [u8; 4]) {
        let mut fh = [0u8; camera::FRAME_HEADER_BYTES];
        let mut px = [0u8; 4];
        client.read_exact(&mut fh).unwrap();
        client.read_exact(&mut px).unwrap();
        (camera::FrameHeader::decode(&fh, 4).unwrap(), px)
    }

    fn publish_frame(hub: &FrameHub, sequence: u32, pixels: [u8; 4]) {
        hub.publish(Some(Arc::new(SharedFrame {
            sequence,
            sampled_at_ns: u64::from(sequence),
            received_ns: u64::from(sequence) + 1,
            pixels: pixels.to_vec(),
        })));
    }

    #[test]
    fn frame_hub_fans_out_to_concurrent_subscribers_and_reports_skips() {
        let hub = Arc::new(FrameHub::new());
        let header: Arc<[u8]> = Arc::from(b"HDR".as_slice());
        let timeout = Duration::from_secs(2);

        let mut clients = Vec::new();
        let mut servers = Vec::new();
        for _ in 0..2 {
            let (server_end, mut client_end) = UnixStream::pair().unwrap();
            let guard = hub.try_reserve().unwrap();
            let (hub_c, header_c) = (Arc::clone(&hub), Arc::clone(&header));
            servers.push(thread::spawn(move || {
                serve_subscriber(server_end, hub_c, header_c, timeout, 4, guard)
            }));
            handshake_client(&mut client_end, timeout);
            clients.push(client_end);
        }
        assert_eq!(hub.active_subscribers(), 2);

        for (seq, px, expected_skip) in [
            (1, [1, 2, 3, 4], None),
            (2, [5, 6, 7, 8], Some(0)),
            (5, [9, 8, 7, 6], Some(2)),
        ] {
            publish_frame(&hub, seq, px);
            for client in &mut clients {
                let (parsed, got_px) = read_frame(client);
                assert_eq!(
                    (parsed.sequence, parsed.skipped, got_px),
                    (seq, expected_skip, px)
                );
            }
        }
        assert_eq!(frame_skipped(None, 0), None);
        assert_eq!(frame_skipped(Some(u32::MAX), 0), Some(0));
        assert_eq!(frame_skipped(Some(u32::MAX - 1), 1), Some(2));

        hub.close();
        drop(clients);
        for handle in servers {
            handle.join().unwrap();
        }
        assert_eq!(hub.active_subscribers(), 0);
    }

    #[test]
    fn disconnects_during_frame_drought_release_slots_and_reject_unauthorized_uid() {
        let dir = env::temp_dir().join(format!("sim-cam-test-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        let sock_path = dir.join("camera.sock");
        let listener = UnixListener::bind(&sock_path).unwrap();
        listener.set_nonblocking(true).unwrap();

        let hub = Arc::new(FrameHub::new());
        let header: Arc<[u8]> = Arc::from(b"HDR".as_slice());
        let timeout = Duration::from_secs(2);
        let my_uid = fs::metadata(&sock_path).unwrap().uid();

        // 1. Unauthorized UID is rejected without reserving any slot.
        let mut rogue = UnixStream::connect(&sock_path).unwrap();
        rogue
            .set_read_timeout(Some(Duration::from_millis(500)))
            .unwrap();
        accept_subscribers(
            &listener,
            &[my_uid.wrapping_add(1)],
            &hub,
            &header,
            timeout,
            4,
        )
        .unwrap();
        let _ = rogue.write_all(camera::VERSION);
        assert!(rogue.read_exact(&mut [0u8; 3]).is_err());
        assert_eq!(hub.active_subscribers(), 0);

        // 2. Connect MAX_SUBSCRIBERS clients and drop them all during frame drought.
        let mut connected = Vec::new();
        for _ in 0..MAX_SUBSCRIBERS {
            let mut client = UnixStream::connect(&sock_path).unwrap();
            accept_subscribers(&listener, &[my_uid], &hub, &header, timeout, 4).unwrap();
            handshake_client(&mut client, timeout);
            connected.push(client);
        }
        assert_eq!(hub.active_subscribers(), MAX_SUBSCRIBERS);
        drop(connected);

        let deadline = Instant::now() + Duration::from_secs(2);
        while hub.active_subscribers() > 0 && Instant::now() < deadline {
            thread::sleep(Duration::from_millis(20));
        }
        assert_eq!(hub.active_subscribers(), 0);

        // 3. A 9th subscriber connects and observes wrap-around sequence u32::MAX -> 0.
        let mut ninth = UnixStream::connect(&sock_path).unwrap();
        accept_subscribers(&listener, &[my_uid], &hub, &header, timeout, 4).unwrap();
        handshake_client(&mut ninth, timeout);
        publish_frame(&hub, u32::MAX, [1, 2, 3, 4]);
        assert_eq!(read_frame(&mut ninth).0.skipped, None);
        publish_frame(&hub, 0, [5, 6, 7, 8]);
        let (wrapped, _) = read_frame(&mut ninth);
        assert_eq!((wrapped.sequence, wrapped.skipped), (0, Some(0)));

        hub.close();
        drop(ninth);
        let _ = fs::remove_dir_all(&dir);
    }
}
