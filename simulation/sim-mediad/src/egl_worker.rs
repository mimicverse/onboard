// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! In-process pure-Rust MuJoCo 4.0.1 EGL offscreen camera worker on ONE dedicated GL-affinity thread.
//!
//! Drives the 15/30 Hz (and AI-vision) render cadence directly inside `run_gl_thread` via
//! `cmd_rx.recv_timeout(...)` with zero per-frame channel allocations and coalesced wakeups.
//! Encodes RGB24 frames through one persistent streaming `/usr/bin/ffmpeg` pipe (`FfmpegJpegEncoder`).

use std::{
    path::{Path, PathBuf},
    sync::{
        Arc, Mutex, PoisonError,
        atomic::{AtomicBool, Ordering},
        mpsc::{self, Receiver, RecvTimeoutError, Sender, SyncSender, TryRecvError},
    },
    thread::{self, JoinHandle},
    time::{Duration, Instant},
};

use anyhow::{Context, Result, bail, ensure};
use onboard_hardware_sdk::{clock::monotonic_ns, hal_media::MAX_MEDIA_PAYLOAD_BYTES};
use onboard_sim_mujoco::{EglOffscreenRenderer, MjData, MjModel, MujocoRuntime, PoseSocketClient};

use crate::{
    jpeg_encoder::{DEFAULT_JPEG_QUALITY, FfmpegJpegEncoder},
    state::SimMediaState,
};

pub const DEFAULT_CAMERA_WIDTH: u16 = 320;
pub const DEFAULT_CAMERA_HEIGHT: u16 = 240;
pub const DEFAULT_CAMERA_NAME: &str = "head_camera";
pub const DEFAULT_POSE_SOCKET_TIMEOUT_S: f32 = 0.25;
const IDLE_POLL_PERIOD: Duration = Duration::from_millis(250);
const ERROR_LOG_INTERVAL: Duration = Duration::from_secs(5);

#[derive(Clone, Debug)]
pub struct EglCameraConfig {
    pub width: u16,
    pub height: u16,
    pub camera_name: String,
    pub jpeg_quality: u8,
    pub pose_timeout_s: f32,
}

impl Default for EglCameraConfig {
    fn default() -> Self {
        Self {
            width: DEFAULT_CAMERA_WIDTH,
            height: DEFAULT_CAMERA_HEIGHT,
            camera_name: DEFAULT_CAMERA_NAME.to_owned(),
            jpeg_quality: DEFAULT_JPEG_QUALITY,
            pose_timeout_s: DEFAULT_POSE_SOCKET_TIMEOUT_S,
        }
    }
}

/// Cadence parameters driven directly by the single GL-affinity thread.
#[derive(Clone, Copy, Debug)]
pub struct EglRenderCadence {
    pub render_period: Duration,
    pub ai_vision_period: Duration,
}

impl Default for EglRenderCadence {
    fn default() -> Self {
        Self {
            render_period: Duration::from_millis(66),
            ai_vision_period: Duration::from_millis(500),
        }
    }
}

/// Control commands sent to the single GL-affinity thread over a plain cloneable `mpsc::Sender`.
pub enum WorkerCmd {
    /// Wake immediately after a policy/cadence transition; optionally signal completion after render.
    WakeRender(Option<SyncSender<bool>>),
    /// Cleanly exit the GL thread.
    Shutdown,
}

/// Handle to the single GL-affinity MuJoCo EGL + persistent ffmpeg rendering thread.
pub struct EglWorker {
    tx: Sender<WorkerCmd>,
    stop: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
}

impl EglWorker {
    /// Spawns the single GL-affinity EGL renderer + cadence loop for `world_artifact_dir/model.mjb`.
    pub fn spawn(
        mujoco_lib: Option<&Path>,
        world_artifact_dir: &Path,
        pose_socket: Option<&Path>,
        cam: &EglCameraConfig,
        cadence: EglRenderCadence,
        state: Arc<Mutex<SimMediaState>>,
    ) -> Result<Self> {
        let camera_name = cam.camera_name.trim().to_owned();
        ensure!(!camera_name.is_empty(), "camera_name must be non-empty");
        let mjb_path = world_artifact_dir.join("model.mjb");
        ensure!(
            mjb_path.is_file(),
            "compiled model.mjb not found at {}",
            mjb_path.display()
        );

        let mujoco_lib_owned = mujoco_lib.map(Path::to_path_buf);
        let pose_socket_owned = pose_socket.map(Path::to_path_buf);
        let cfg = EglCameraConfig {
            camera_name,
            ..cam.clone()
        };

        let (cmd_tx, cmd_rx) = mpsc::channel::<WorkerCmd>();
        let (ready_tx, ready_rx) = mpsc::channel::<Result<()>>();
        let stop = Arc::new(AtomicBool::new(false));
        let stop_bg = Arc::clone(&stop);

        let handle = thread::Builder::new()
            .name("sim-mediad-egl".to_owned())
            .spawn(move || {
                run_gl_thread(GlThreadParams {
                    mujoco_lib: mujoco_lib_owned,
                    mjb_path,
                    pose_socket: pose_socket_owned,
                    cfg,
                    cadence,
                    state,
                    stop: stop_bg,
                    ready_tx,
                    cmd_rx,
                });
            })
            .context("spawn sim-mediad EGL worker thread")?;

        match ready_rx.recv() {
            Ok(Ok(())) => Ok(Self {
                tx: cmd_tx,
                stop,
                thread: Some(handle),
            }),
            Ok(Err(err)) => {
                let _ = handle.join();
                Err(err)
            }
            Err(_) => {
                let _ = handle.join();
                bail!("sim-mediad EGL worker thread exited before reporting readiness")
            }
        }
    }

    /// Returns a plain cloneable command sender for peer handlers (zero `Arc<Mutex<EglWorker>>`).
    pub fn command_sender(&self) -> Sender<WorkerCmd> {
        self.tx.clone()
    }

    /// Triggers one synchronous render attempt on the GL thread and reports whether a frame stored.
    pub fn render_once_blocking(&self, timeout: Duration) -> bool {
        request_immediate_render(&self.tx, timeout)
    }
}

/// Sends a wake-render request on a plain `Sender<WorkerCmd>` and waits up to `timeout` for completion.
pub fn request_immediate_render(tx: &Sender<WorkerCmd>, timeout: Duration) -> bool {
    let (done_tx, done_rx) = mpsc::sync_channel(1);
    if tx.send(WorkerCmd::WakeRender(Some(done_tx))).is_err() {
        return false;
    }
    done_rx.recv_timeout(timeout).unwrap_or(false)
}

impl Drop for EglWorker {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Release);
        let _ = self.tx.send(WorkerCmd::Shutdown);
        if let Some(handle) = self.thread.take() {
            let _ = handle.join();
        }
    }
}

struct GlThreadParams {
    mujoco_lib: Option<PathBuf>,
    mjb_path: PathBuf,
    pose_socket: Option<PathBuf>,
    cfg: EglCameraConfig,
    cadence: EglRenderCadence,
    state: Arc<Mutex<SimMediaState>>,
    stop: Arc<AtomicBool>,
    ready_tx: Sender<Result<()>>,
    cmd_rx: Receiver<WorkerCmd>,
}

struct RateLimitedErrLog {
    last_logged: Option<Instant>,
    suppressed: u64,
}

impl RateLimitedErrLog {
    fn new() -> Self {
        Self {
            last_logged: None,
            suppressed: 0,
        }
    }

    fn record_error(&mut self, err: &anyhow::Error) {
        let now = Instant::now();
        let should_log = self
            .last_logged
            .is_none_or(|prev| now.saturating_duration_since(prev) >= ERROR_LOG_INTERVAL);
        if should_log {
            if self.suppressed > 0 {
                eprintln!(
                    "[sim-mediad] EGL/pose/ffmpeg frame error (suppressed {} prior): {err:#}",
                    self.suppressed
                );
            } else {
                eprintln!("[sim-mediad] EGL/pose/ffmpeg frame error: {err:#}");
            }
            self.last_logged = Some(now);
            self.suppressed = 0;
        } else {
            self.suppressed = self.suppressed.saturating_add(1);
        }
    }

    fn reset(&mut self) {
        self.suppressed = 0;
    }
}

struct GlPipeline {
    model: MjModel,
    data: MjData,
    renderer: EglOffscreenRenderer,
    encoder: FfmpegJpegEncoder,
    pose_client: Option<PoseSocketClient>,
    rgb_buf: Vec<u8>,
    err_log: RateLimitedErrLog,
}

impl GlPipeline {
    fn load(
        mujoco_lib: Option<&Path>,
        mjb_path: &Path,
        pose_socket: Option<PathBuf>,
        cfg: &EglCameraConfig,
    ) -> Result<Self> {
        let runtime = MujocoRuntime::load_discovered(mujoco_lib)?;
        let model = MjModel::from_mjb_path(&runtime, mjb_path)?;
        let mut data = model.make_data()?;
        data.forward(&model);
        let renderer = EglOffscreenRenderer::new(&model, cfg.width, cfg.height, &cfg.camera_name)?;
        let encoder = FfmpegJpegEncoder::new(cfg.width, cfg.height, cfg.jpeg_quality)?;
        let pose_client = pose_socket.map(|p| {
            let timeout = Duration::from_secs_f32(cfg.pose_timeout_s.max(0.05));
            PoseSocketClient::new(p, timeout)
        });
        let rgb_buf = vec![0u8; renderer.rgb24_byte_len()];
        Ok(Self {
            model,
            data,
            renderer,
            encoder,
            pose_client,
            rgb_buf,
            err_log: RateLimitedErrLog::new(),
        })
    }

    fn render_into_state(&mut self, state: &Arc<Mutex<SimMediaState>>) -> (bool, Option<bool>) {
        let render_info = {
            let g = state.lock().unwrap_or_else(PoisonError::into_inner);
            g.current_render_token()
                .map(|tok| (tok, g.high_rate_video_enabled()))
        };
        let Some((token, high_rate)) = render_info else {
            return (false, None);
        };
        let stored = match render_one_frame(
            &self.model,
            &mut self.data,
            &mut self.renderer,
            &mut self.encoder,
            self.pose_client.as_ref(),
            &mut self.rgb_buf,
        ) {
            Ok((w, h, ts, jpeg)) => {
                self.err_log.reset();
                let mut g = state.lock().unwrap_or_else(PoisonError::into_inner);
                g.store_rendered_jpeg(token, w, h, ts, jpeg)
            }
            Err(err) => {
                self.err_log.record_error(&err);
                false
            }
        };
        (stored, Some(high_rate))
    }
}

fn run_gl_thread(params: GlThreadParams) {
    let GlThreadParams {
        mujoco_lib,
        mjb_path,
        pose_socket,
        cfg,
        cadence,
        state,
        stop,
        ready_tx,
        cmd_rx,
    } = params;

    let mut pipe = match GlPipeline::load(mujoco_lib.as_deref(), &mjb_path, pose_socket, &cfg) {
        Ok(p) => {
            let _ = ready_tx.send(Ok(()));
            p
        }
        Err(err) => {
            let _ = ready_tx.send(Err(err));
            return;
        }
    };

    let mut next_deadline = Instant::now();
    let mut wake_acks: Vec<SyncSender<bool>> = Vec::new();
    while !stop.load(Ordering::Acquire) {
        let now = Instant::now();
        let wait_dur = next_deadline.saturating_duration_since(now);
        wake_acks.clear();
        let mut shutting_down = false;

        match cmd_rx.recv_timeout(wait_dur) {
            Ok(WorkerCmd::Shutdown) | Err(RecvTimeoutError::Disconnected) => break,
            Ok(WorkerCmd::WakeRender(ack)) => {
                if let Some(a) = ack {
                    wake_acks.push(a);
                }
            }
            Err(RecvTimeoutError::Timeout) => {}
        }

        // Drain and coalesce any queued WakeRender commands before rendering once.
        loop {
            match cmd_rx.try_recv() {
                Ok(WorkerCmd::WakeRender(ack)) => {
                    if let Some(a) = ack {
                        wake_acks.push(a);
                    }
                }
                Ok(WorkerCmd::Shutdown) | Err(TryRecvError::Disconnected) => {
                    shutting_down = true;
                    break;
                }
                Err(TryRecvError::Empty) => break,
            }
        }
        if shutting_down || stop.load(Ordering::Acquire) {
            for ack in wake_acks.drain(..) {
                let _ = ack.send(false);
            }
            break;
        }

        let (stored, high_rate_opt) = pipe.render_into_state(&state);
        for ack in wake_acks.drain(..) {
            let _ = ack.send(stored);
        }
        let period = match high_rate_opt {
            Some(true) => cadence.render_period,
            Some(false) => cadence.ai_vision_period,
            None => IDLE_POLL_PERIOD,
        };
        next_deadline = Instant::now() + period;
    }
}

fn render_one_frame(
    model: &MjModel,
    data: &mut MjData,
    renderer: &mut EglOffscreenRenderer,
    encoder: &mut FfmpegJpegEncoder,
    pose_client: Option<&PoseSocketClient>,
    rgb_buf: &mut [u8],
) -> Result<(u16, u16, u64, Vec<u8>)> {
    let sampled_ns = if let Some(client) = pose_client {
        let Some(snap) = client.fetch()? else {
            // Fail closed: never render a stale pose with spoofed timestamps.
            bail!(
                "pose snapshot unavailable on {}",
                client.socket_path().display()
            );
        };
        ensure!(
            snap.nq() == model.nq(),
            "pose snapshot nq={} != model nq={}",
            snap.nq(),
            model.nq()
        );
        data.qpos_mut().copy_from_slice(&snap.qpos);
        if snap.nmocap() == model.nmocap() && snap.nmocap() > 0 {
            data.mocap_pos_mut().copy_from_slice(&snap.mocap_pos);
            data.mocap_quat_mut().copy_from_slice(&snap.mocap_quat);
        }
        data.forward(model);
        snap.sampled_at_ns
    } else {
        monotonic_ns()
    };

    renderer.render_rgb24(model, data, rgb_buf)?;
    let jpeg = encoder.encode_rgb24(rgb_buf)?;
    ensure!(
        !jpeg.is_empty() && jpeg.len() <= MAX_MEDIA_PAYLOAD_BYTES as usize,
        "invalid JPEG frame size: {}",
        jpeg.len()
    );
    Ok((renderer.width(), renderer.height(), sampled_ns, jpeg))
}
