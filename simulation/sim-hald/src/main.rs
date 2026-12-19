// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! `sim-hald` — Unified pure-Rust MuJoCo 4.0.1 Desktop Simulation HAL daemon (`v0.6.0`).
//!
//! Speaks the exact same `onboard-hardware-sdk` `hal_rt` `AF_UNIX + SOCK_SEQPACKET` wire protocol as
//! real hardware HAL daemons, runs [`WorldEngine`] directly in-process with zero Python,
//! serves binary pose snapshots over `pose.sock`, and hosts `sim-world.sock` for 3D UI/interaction.

#![forbid(unsafe_code)]

use std::{
    env, fs, io,
    os::fd::AsFd,
    path::PathBuf,
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, Ordering},
        mpsc,
    },
    thread,
};

use anyhow::{Context, Result, anyhow, bail};
use onboard_hardware_sdk::{release::load_active_release, transport::SeqPacketListener};
use onboard_sim_engine::{WorldEngine, WorldEngineConfig};
use onboard_sim_hald::{
    MIN_CONTROL_PERIOD_NS,
    hal_rt_server::{SimHalConfig, SimHalCore},
    lock_unpoisoned,
    sim_world::{
        WorldControlChannel, WorldControlTask, WorldMode, WorldState, spawn_world_socket_server,
    },
    worker_loop::{
        EngineLoopConfig, EventWake, PeerRuntimeCtx, publish_pose_snapshot, serve_peer,
        spawn_engine_thread,
    },
};
use onboard_sim_mujoco::{
    MujocoRuntime, PollListenerEvent, PoseSocketServer, WakePipe, poll_listener_or_wake,
};

struct Args {
    hal_socket: PathBuf,
    world_socket: PathBuf,
    world_artifact_dir: Option<PathBuf>,
    world_mode: WorldMode,
    active_release: Option<PathBuf>,
    period_ns: Option<u64>,
    mujoco_lib: Option<PathBuf>,
    mujoco_config: Option<PathBuf>,
    allowed_core_uid: Option<u32>,
    allowed_emergency_uid: Option<u32>,
    require_clear_boot_inhibit: bool,
}

fn print_usage() {
    println!(
        "Usage: sim-hald --active-release <PATH> --mujoco-config <JSON> [OPTIONS]

Required:
      --active-release <PATH>       Verified OBAR v1 active-release.bin file
      --mujoco-config <JSON>        Materialized mujoco-worker.json file

Sockets & World:
      --hal-socket <PATH>           hal_rt SOCK_SEQPACKET socket (default: /tmp/onboard-sim-hal-rt.sock)
      --world-socket <PATH>         Simulation 3D scene and control socket (default: /tmp/onboard-sim-world.sock)
      --world-artifact-dir <DIR>    Override compiled world artifact directory
      --world-mode <MODE>           canonical | interactive_sandbox (default: canonical)
      --period-ns <NS>              Expected control period in nanoseconds (>= {MIN_CONTROL_PERIOD_NS})
      --mujoco-lib <PATH>           Explicit path to libmujoco.so.4.0.1

Security & Safety:
      --allowed-core-uid <UID>      Restrict ControlCore Hello to this kernel SO_PEERCRED UID
      --allowed-emergency-uid <UID> Restrict EmergencyOnly Hello to this kernel SO_PEERCRED UID
      --require-clear-boot-inhibit  Keep boot inhibit latched across Hello until ClearEStop

General:
  -V, --version                     Print version and exit
  -h, --help                        Print this help message and exit"
    );
}

fn parse_args() -> Result<Args> {
    let mut args = Args {
        hal_socket: PathBuf::from("/tmp/onboard-sim-hal-rt.sock"),
        world_socket: PathBuf::from("/tmp/onboard-sim-world.sock"),
        world_artifact_dir: None,
        world_mode: WorldMode::Canonical,
        active_release: None,
        period_ns: None,
        mujoco_lib: None,
        mujoco_config: None,
        allowed_core_uid: None,
        allowed_emergency_uid: None,
        require_clear_boot_inhibit: false,
    };

    let mut it = env::args().skip(1);
    while let Some(arg) = it.next() {
        match arg.as_str() {
            "--hal-socket" => args.hal_socket = PathBuf::from(it.next().unwrap_or_default()),
            "--world-socket" => args.world_socket = PathBuf::from(it.next().unwrap_or_default()),
            "--world-artifact-dir" => {
                args.world_artifact_dir = Some(PathBuf::from(it.next().unwrap_or_default()))
            }
            "--world-mode" => {
                args.world_mode = match it.next().as_deref() {
                    Some("interactive_sandbox") => WorldMode::InteractiveSandbox,
                    Some("canonical") => WorldMode::Canonical,
                    Some(other) => bail!(
                        "unsupported --world-mode '{other}': expected 'canonical' or 'interactive_sandbox'"
                    ),
                    None => {
                        bail!("--world-mode requires a value: 'canonical' or 'interactive_sandbox'")
                    }
                };
            }
            "--active-release" => {
                args.active_release = Some(PathBuf::from(it.next().unwrap_or_default()))
            }
            "--period-ns" => {
                let raw = it.next().context("--period-ns requires an integer value")?;
                let parsed: u64 = raw.parse().context("parse --period-ns")?;
                if parsed < MIN_CONTROL_PERIOD_NS {
                    bail!("--period-ns must be >= {MIN_CONTROL_PERIOD_NS}, got {parsed}");
                }
                args.period_ns = Some(parsed);
            }
            "--mujoco-lib" => {
                let raw = it.next().context("--mujoco-lib requires a path")?;
                if !raw.trim().is_empty() {
                    args.mujoco_lib = Some(PathBuf::from(raw));
                }
            }
            "--mujoco-config" => {
                args.mujoco_config = Some(PathBuf::from(it.next().unwrap_or_default()))
            }
            "--allowed-core-uid" => {
                let raw = it
                    .next()
                    .context("--allowed-core-uid requires a numeric UID")?;
                args.allowed_core_uid = Some(raw.parse().context("parse --allowed-core-uid")?);
            }
            "--allowed-emergency-uid" => {
                let raw = it
                    .next()
                    .context("--allowed-emergency-uid requires a numeric UID")?;
                args.allowed_emergency_uid =
                    Some(raw.parse().context("parse --allowed-emergency-uid")?);
            }
            "--require-clear-boot-inhibit" => args.require_clear_boot_inhibit = true,
            "--version" | "-V" => {
                println!("sim-hald {}", env!("CARGO_PKG_VERSION"));
                std::process::exit(0);
            }
            "--help" | "-h" => {
                print_usage();
                std::process::exit(0);
            }
            other => bail!("unknown argument: {other}"),
        }
    }
    Ok(args)
}

fn generate_boot_id() -> Result<u128> {
    let mut bytes = [0u8; 16];
    getrandom::fill(&mut bytes).map_err(|e| anyhow!("getrandom hal_boot_id failed: {e}"))?;
    Ok(u128::from_le_bytes(bytes).max(1))
}

fn build_hal_config(args: &Args) -> Result<SimHalConfig> {
    let rel_path = args
        .active_release
        .as_ref()
        .context("--active-release is required")?;
    let active_release = load_active_release(rel_path)
        .with_context(|| format!("load active release {}", rel_path.display()))?;
    let mut cfg = SimHalConfig::from_verified_release(active_release);
    if let Some(p) = args.period_ns {
        cfg.period_ns = p;
    }
    cfg.allowed_core_uid = args.allowed_core_uid;
    cfg.allowed_emergency_uid = args.allowed_emergency_uid;
    cfg.require_clear_boot_inhibit = args.require_clear_boot_inhibit;
    Ok(cfg)
}

fn main() -> Result<()> {
    let args = parse_args()?;
    let hal_cfg = build_hal_config(&args)?;

    let cfg_path = args
        .mujoco_config
        .as_ref()
        .context("--mujoco-config is required to run sim-hald")?;
    let mut engine_cfg = WorldEngineConfig::from_json_file(cfg_path)
        .with_context(|| format!("load WorldEngineConfig {}", cfg_path.display()))?;
    if let Some(ref cli_art) = args.world_artifact_dir
        && engine_cfg.world_artifact_dir.is_none()
    {
        engine_cfg.world_artifact_dir = Some(cli_art.clone());
    }
    let artifact_dir = args
        .world_artifact_dir
        .clone()
        .or_else(|| engine_cfg.world_artifact_dir.clone());
    let pose_socket_path = engine_cfg.pose_socket.clone();

    let runtime = MujocoRuntime::load_discovered(args.mujoco_lib.as_deref())
        .context("load MuJoCo 4.0.1 shared library")?;
    let engine = WorldEngine::new(runtime, engine_cfg).context("initialize WorldEngine")?;
    let ready = engine.ready_metadata();
    let initial = Arc::new(engine.snapshot());

    if let Some(cli_period) = args.period_ns
        && cli_period != ready.period_ns
    {
        bail!(
            "CLI --period-ns ({cli_period}) conflicts with WorldEngine period_ns ({})",
            ready.period_ns
        );
    }
    let tick_period_ns = ready.period_ns;

    let pose_server = match pose_socket_path {
        Some(path) => {
            let srv = PoseSocketServer::bind(&path)
                .with_context(|| format!("bind simulation pose socket {}", path.display()))?;
            publish_pose_snapshot(Some(&srv), &initial);
            Some(srv)
        }
        None => None,
    };

    let hal_boot_id = generate_boot_id()?;
    let core = Arc::new(Mutex::new(SimHalCore::new(hal_boot_id, hal_cfg)));
    {
        let mut g = lock_unpoisoned(&core);
        g.hydrate_from_ready(&ready)?;
        g.apply_engine_snapshot(&initial);
    }
    let world = Arc::new(WorldState::from_ready(
        args.world_mode,
        artifact_dir,
        &ready,
        engine.scene_doc(),
        Arc::clone(&initial),
    ));
    world.sync_protected_body_ids(engine.protected_body_ids());

    let shutdown = Arc::new(AtomicBool::new(false));
    let slot_wake = Arc::new(EventWake::new());
    let worker_wake = Arc::new(EventWake::new());
    let (cmd_tx, cmd_rx) = mpsc::sync_channel::<WorldControlTask>(8);

    let engine_thread = spawn_engine_thread(EngineLoopConfig {
        engine,
        pose_server,
        core: Arc::clone(&core),
        world: Arc::clone(&world),
        stop: Arc::clone(&shutdown),
        slot_wake: Arc::clone(&slot_wake),
        worker_wake: Arc::clone(&worker_wake),
        cmd_rx,
        tick_period_ns,
    });

    let ctl = WorldControlChannel::new(Arc::clone(&core), cmd_tx, Arc::clone(&worker_wake));
    let world_srv = spawn_world_socket_server(
        &args.world_socket,
        Arc::clone(&world),
        Arc::clone(&shutdown),
        ctl,
    )?;

    if let Some(parent) = args.hal_socket.parent()
        && !parent.as_os_str().is_empty()
    {
        fs::create_dir_all(parent)?;
    }
    let listener = SeqPacketListener::bind_nonblocking(&args.hal_socket, 0o660)?;
    let accept_wake = WakePipe::new().context("create hal_rt accept wake pipe")?;
    let peer_ctx = PeerRuntimeCtx {
        core,
        shutdown: Arc::clone(&shutdown),
        slot_wake: Arc::clone(&slot_wake),
        worker_wake: Arc::clone(&worker_wake),
    };
    while !shutdown.load(Ordering::Acquire) {
        match poll_listener_or_wake(listener.as_fd(), accept_wake.read_fd(), 250) {
            Ok(PollListenerEvent::Readable) => loop {
                if shutdown.load(Ordering::Acquire) {
                    break;
                }
                match listener.accept() {
                    Ok(stream) => {
                        let ctx = peer_ctx.clone();
                        thread::spawn(move || serve_peer(stream, ctx));
                    }
                    Err(e) if e.kind() == io::ErrorKind::WouldBlock => break,
                    Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
                    Err(_) => break,
                }
            },
            Ok(PollListenerEvent::Woken) => accept_wake.drain(),
            Ok(PollListenerEvent::Timeout) => {}
            Err(_) => break,
        }
    }

    shutdown.store(true, Ordering::Release);
    worker_wake.notify();
    slot_wake.notify();
    let _ = world_srv.join();
    let _ = engine_thread.join();
    Ok(())
}
