// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! `sim-mediad` — Unified MuJoCo Simulation Media Daemon (`v0.6.0`).
//!
//! Implements the exact `HWI` `hal_media` `AF_UNIX + SOCK_SEQPACKET` protocol:
//! - Binds ONLY `ActiveRelease.platform_digest`
//! - Honors canonical `HWI` `CapturePolicyGate` privacy rules
//! - Advertises `MEDIA_CAP_VIDEO_MJPG` honestly only when the pure-Rust EGL worker is live
//! - Drives 15/30 Hz EGL offscreen rendering + persistent ffmpeg on ONE GL-affinity thread
//! - Returns `CapturePolicyAck` non-blockingly and pushes rendered JPEG frames asynchronously
//! - Publishes non-RT `HostHealth`

#![forbid(unsafe_code)]

use std::{
    env, fs,
    path::PathBuf,
    sync::{Arc, Mutex, PoisonError},
    thread,
    time::Duration,
};

use anyhow::{Context, Result, anyhow, bail};
use onboard_hardware_sdk::{release::load_active_release, transport::SeqPacketListener};
use onboard_sim_mediad::{
    egl_worker::{EglCameraConfig, EglRenderCadence, EglWorker},
    server::serve_media_peer,
    state::{SIM_MEDIA_BASE_CAPS, SIM_MEDIA_CAPS, SimMediaState},
};
use onboard_sim_mujoco::current_uid;

const DEFAULT_CAMERA_FPS: u32 = 15;
const MIN_CAMERA_FPS: u32 = 1;
const MAX_CAMERA_FPS: u32 = 60;
const MIN_CAMERA_DIM_PX: u16 = 16;
const MIN_RENDER_PERIOD_MS: u64 = 16;
const DEFAULT_AI_VISION_POLL_PERIOD_MS: u64 = 500;
const MIN_AI_VISION_POLL_PERIOD_MS: u64 = 50;
const MAX_AI_VISION_POLL_PERIOD_MS: u64 = 5_000;

fn generate_media_boot_id() -> Result<u128> {
    let mut bytes = [0u8; 16];
    getrandom::fill(&mut bytes).map_err(|e| anyhow!("getrandom media_boot_id failed: {e}"))?;
    Ok(u128::from_le_bytes(bytes).max(1))
}

fn print_usage() {
    let cam = EglCameraConfig::default();
    println!(
        "Usage: sim-mediad --active-release <PATH> [OPTIONS]

Required:
      --active-release <PATH>      Verified OBAR v1 active-release.bin file

Sockets & Security:
      --media-socket <PATH>        hal_media SOCK_SEQPACKET socket (default: /tmp/onboard-sim-hal-media.sock)
      --pose-socket <PATH>         sim-hald binary pose socket path
      --allowed-uid <UID>          Authorized peer UID on hal_media socket (default: current UID)

Rendering & Camera:
      --world-artifact-dir <DIR>   Compiled world artifact directory for offscreen EGL camera
      --mujoco-lib <PATH>          Explicit path to libmujoco.so.4.0.1
      --camera-name <NAME>         MuJoCo camera name to render (default: {})
      --camera-width <PX>          Output width in pixels (>= {MIN_CAMERA_DIM_PX}, default: {})
      --camera-height <PX>         Output height in pixels (>= {MIN_CAMERA_DIM_PX}, default: {})
      --camera-fps <FPS>           Target render cadence ({MIN_CAMERA_FPS}..={MAX_CAMERA_FPS}, default: {DEFAULT_CAMERA_FPS})
      --ai-vision-period-ms <MS>   AI vision frame interval ({MIN_AI_VISION_POLL_PERIOD_MS}..={MAX_AI_VISION_POLL_PERIOD_MS}, default: {DEFAULT_AI_VISION_POLL_PERIOD_MS})
      --jpeg-quality <1..100>      JPEG encoding quality (default: {})
      --pose-timeout-s <SEC>       Pose socket read timeout in seconds (default: {})

General:
  -V, --version                    Print version and exit
  -h, --help                       Print this help message and exit",
        cam.camera_name, cam.width, cam.height, cam.jpeg_quality, cam.pose_timeout_s
    );
}

fn main() -> Result<()> {
    let mut media_socket = PathBuf::from("/tmp/onboard-sim-hal-media.sock");
    let mut active_release_path: Option<PathBuf> = None;
    let mut mujoco_lib: Option<PathBuf> = None;
    let mut world_artifact_dir: Option<PathBuf> = None;
    let mut pose_socket: Option<PathBuf> = None;
    let mut cam_cfg = EglCameraConfig::default();
    let mut camera_fps: u32 = DEFAULT_CAMERA_FPS;
    let mut ai_vision_period_ms: u64 = DEFAULT_AI_VISION_POLL_PERIOD_MS;
    // Default peer UID allowlist to the current process UID for local desktop privilege isolation.
    let mut allowed_uid: Option<u32> = Some(current_uid());

    let mut it = env::args().skip(1);
    while let Some(arg) = it.next() {
        match arg.as_str() {
            "--media-socket" => media_socket = PathBuf::from(it.next().unwrap_or_default()),
            "--active-release" => {
                active_release_path = Some(PathBuf::from(it.next().unwrap_or_default()))
            }
            "--mujoco-lib" => mujoco_lib = Some(PathBuf::from(it.next().unwrap_or_default())),
            "--world-artifact-dir" => {
                world_artifact_dir = Some(PathBuf::from(it.next().unwrap_or_default()))
            }
            "--pose-socket" => pose_socket = Some(PathBuf::from(it.next().unwrap_or_default())),
            "--camera-width" => {
                cam_cfg.width = it
                    .next()
                    .unwrap_or_default()
                    .parse::<u16>()?
                    .max(MIN_CAMERA_DIM_PX);
            }
            "--camera-height" => {
                cam_cfg.height = it
                    .next()
                    .unwrap_or_default()
                    .parse::<u16>()?
                    .max(MIN_CAMERA_DIM_PX);
            }
            "--camera-fps" => {
                camera_fps = it
                    .next()
                    .unwrap_or_default()
                    .parse::<u32>()?
                    .clamp(MIN_CAMERA_FPS, MAX_CAMERA_FPS);
            }
            "--ai-vision-period-ms" => {
                ai_vision_period_ms = it
                    .next()
                    .unwrap_or_default()
                    .parse::<u64>()?
                    .clamp(MIN_AI_VISION_POLL_PERIOD_MS, MAX_AI_VISION_POLL_PERIOD_MS);
            }
            "--jpeg-quality" => {
                cam_cfg.jpeg_quality = it.next().unwrap_or_default().parse::<u8>()?.clamp(1, 100);
            }
            "--pose-timeout-s" => {
                let parsed = it.next().unwrap_or_default().parse::<f32>()?;
                if !parsed.is_finite() || parsed <= 0.0 {
                    bail!("--pose-timeout-s must be a positive finite number");
                }
                cam_cfg.pose_timeout_s = parsed;
            }
            "--camera-name" => {
                let name = it.next().unwrap_or_default();
                let trimmed = name.trim();
                if trimmed.is_empty() {
                    bail!("--camera-name requires a non-empty camera name");
                }
                cam_cfg.camera_name = trimmed.to_owned();
            }
            "--allowed-uid" => {
                allowed_uid = Some(it.next().unwrap_or_default().parse::<u32>()?);
            }
            "--version" | "-V" => {
                println!("sim-mediad {}", env!("CARGO_PKG_VERSION"));
                return Ok(());
            }
            "--help" | "-h" => {
                print_usage();
                return Ok(());
            }
            other => bail!("unknown argument: {other}"),
        }
    }

    let rel_path = active_release_path
        .as_ref()
        .context("--active-release is required")?;
    let platform_digest = load_active_release(rel_path)
        .with_context(|| format!("load active release {}", rel_path.display()))?
        .platform_digest;

    let media_boot_id = generate_media_boot_id()?;
    let state = Arc::new(Mutex::new(
        SimMediaState::new(media_boot_id, platform_digest)
            .with_capabilities(SIM_MEDIA_BASE_CAPS)
            .with_allowed_uid(allowed_uid),
    ));

    let cadence = EglRenderCadence {
        render_period: Duration::from_millis(
            (1000 / u64::from(camera_fps.max(1))).max(MIN_RENDER_PERIOD_MS),
        ),
        ai_vision_period: Duration::from_millis(ai_vision_period_ms),
    };
    let egl_worker: Option<EglWorker> = if let Some(artifact_dir) = &world_artifact_dir {
        match EglWorker::spawn(
            mujoco_lib.as_deref(),
            artifact_dir,
            pose_socket.as_deref(),
            &cam_cfg,
            cadence,
            Arc::clone(&state),
        ) {
            Ok(w) => Some(w),
            Err(err) => {
                eprintln!(
                    "[sim-mediad] EGL camera worker unavailable for camera '{}': {err:#}",
                    cam_cfg.camera_name
                );
                None
            }
        }
    } else {
        None
    };

    // Advertise MEDIA_CAP_VIDEO_MJPG honestly ONLY when the live EGL worker initialized cleanly.
    let honest_caps = if egl_worker.is_some() {
        SIM_MEDIA_CAPS
    } else {
        SIM_MEDIA_BASE_CAPS
    };
    state
        .lock()
        .unwrap_or_else(PoisonError::into_inner)
        .set_advertised_capabilities(honest_caps);

    let egl_cmd_tx = egl_worker.as_ref().map(EglWorker::command_sender);

    if let Some(parent) = media_socket.parent()
        && !parent.as_os_str().is_empty()
    {
        fs::create_dir_all(parent)?;
    }
    let listener = SeqPacketListener::bind(&media_socket, 0o660)?;
    loop {
        if let Ok(stream) = listener.accept() {
            let st = Arc::clone(&state);
            let tx = egl_cmd_tx.clone();
            thread::spawn(move || serve_media_peer(stream, st, tx));
        }
    }
}
