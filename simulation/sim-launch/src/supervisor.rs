// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Process supervisor for the v0.6.0 desktop simulation stack (`#![forbid(unsafe_code)]`).
//!
//! Spawns `sim-hald`, `sim-mediad`, `robot-core`, `robot-app`, optional `cloud-relay`,
//! and optional `agent-host` in strict dependency order, awaits readiness sockets
//! asynchronously while monitoring `SIGINT`/`SIGTERM` and child exit status (aborting and
//! cleaning up immediately on early failure or signal), prints the Web UI URL,
//! and handles clean graceful shutdown.

use std::{
    path::Path,
    process::{Child, Command},
    thread,
    time::{Duration, Instant},
};

use anyhow::{Context, Result, bail};
use tokio::signal::unix::{Signal, SignalKind, signal};

use crate::{
    contracts::{SOCKET_AGENT, SOCKET_CONTROL, SOCKET_HAL_MEDIA, SOCKET_HAL_RT, SOCKET_POSE},
    discover::cleanup_stale_sockets,
    materialize::materialize_runtime_bundle,
    stack::{MaterializedFiles, SimDesktopStack},
};

const DEFAULT_SOCKET_WAIT_TIMEOUT: Duration = Duration::from_secs(15);
const SOCKET_POLL_INTERVAL: Duration = Duration::from_millis(50);
const CHILD_POLL_INTERVAL: Duration = Duration::from_millis(200);
const GRACEFUL_SHUTDOWN_TIMEOUT: Duration = Duration::from_secs(3);

fn is_optional_process(name: &str) -> bool {
    name == "agent-host"
}

/// Polls synchronously until `path` exists on disk or `timeout` elapses (standalone utility).
pub fn wait_for_socket(path: &Path, timeout: Duration) -> bool {
    let deadline = Instant::now() + timeout;
    while Instant::now() < deadline {
        if path.exists() {
            return true;
        }
        thread::sleep(SOCKET_POLL_INTERVAL);
    }
    path.exists()
}

/// Outcome of an asynchronous startup readiness wait.
enum StartupWaitOutcome {
    Ready,
    Interrupted,
    ProcessExited { name: String, code: i32 },
    TimedOut,
}

async fn wait_for_socket_async(
    path: &Path,
    timeout: Duration,
    children: &mut [(String, Child)],
    sigterm: &mut Signal,
    sigint: &mut Signal,
) -> StartupWaitOutcome {
    let deadline = tokio::time::Instant::now() + timeout;
    loop {
        if path.exists() {
            return StartupWaitOutcome::Ready;
        }
        for (name, child) in children.iter_mut() {
            if let Ok(Some(status)) = child.try_wait()
                && !is_optional_process(name)
            {
                return StartupWaitOutcome::ProcessExited {
                    name: name.clone(),
                    code: status.code().unwrap_or(1),
                };
            }
        }
        let now = tokio::time::Instant::now();
        if now >= deadline {
            return if path.exists() {
                StartupWaitOutcome::Ready
            } else {
                StartupWaitOutcome::TimedOut
            };
        }
        let sleep_for = (deadline - now).min(SOCKET_POLL_INTERVAL);
        tokio::select! {
            _ = sigterm.recv() => {
                eprintln!("[sim-launch] received SIGTERM during startup; shutting down simulation stack");
                return StartupWaitOutcome::Interrupted;
            }
            _ = sigint.recv() => {
                eprintln!("[sim-launch] received SIGINT during startup; shutting down simulation stack");
                return StartupWaitOutcome::Interrupted;
            }
            _ = tokio::time::sleep(sleep_for) => {}
        }
    }
}

fn send_sigterm(pid: u32) {
    let _ = Command::new("kill")
        .args(["-TERM", &pid.to_string()])
        .stdout(std::process::Stdio::null())
        .stderr(std::process::Stdio::null())
        .status();
}

fn shutdown_children(children: &mut Vec<(String, Child)>) {
    for (_name, child) in children.iter_mut().rev() {
        if child.try_wait().ok().flatten().is_none() {
            send_sigterm(child.id());
        }
    }
    let deadline = Instant::now() + GRACEFUL_SHUTDOWN_TIMEOUT;
    for (_name, child) in children.iter_mut().rev() {
        loop {
            match child.try_wait() {
                Ok(Some(_)) => break,
                Ok(None) if Instant::now() < deadline => thread::sleep(Duration::from_millis(25)),
                _ => {
                    let _ = child.kill();
                    let _ = child.wait();
                    break;
                }
            }
        }
    }
    children.clear();
}

struct ChildGuard {
    children: Vec<(String, Child)>,
}

impl Drop for ChildGuard {
    fn drop(&mut self) {
        shutdown_children(&mut self.children);
    }
}

fn spawn_stack_process(
    name: &str,
    argv: &[String],
    stack: &SimDesktopStack,
    materialized: &MaterializedFiles,
) -> Result<Child> {
    let (program, args) = argv
        .split_first()
        .with_context(|| format!("empty argv for process {name}"))?;
    let mut cmd = Command::new(program);
    cmd.args(args);

    if name == "sim-mediad" {
        // Bound llvmpipe worker threads via process environment instead of unsafe in-process setenv.
        cmd.env("LP_NUM_THREADS", "1");
    } else if name == "cloud-relay"
        && let Some(ref creds_dir) = materialized.relay_creds_dir
    {
        cmd.env("CREDENTIALS_DIRECTORY", creds_dir);
    } else if name == "agent-host"
        && let Some(agent) = stack.resolved_agent_host_launch()
    {
        cmd.env("ONBOARD_AGENT_CONFIG", &agent.config_path);
        cmd.env("ONBOARD_AGENT_SOCK", stack.socket_path(SOCKET_AGENT));
        cmd.env("ONBOARD_AGENT_STATE_DIR", stack.run_dir.join("agent-state"));
        if let Some(ref creds_dir) = agent.credentials_dir {
            cmd.env("CREDENTIALS_DIRECTORY", creds_dir);
        }
    }

    cmd.spawn()
        .with_context(|| format!("spawn {name} ({program})"))
}

/// Cleans stale sockets, materializes runtime configs, launches all stack processes, and supervises them.
pub fn run_stack(stack: &SimDesktopStack) -> Result<i32> {
    let _ = cleanup_stale_sockets(&stack.run_dir);
    let (materialized, period_ns) = materialize_runtime_bundle(stack)?;
    let specs = stack.process_specs_with_materialized(Some(period_ns), Some(&materialized))?;

    let rt = tokio::runtime::Builder::new_current_thread()
        .enable_time()
        .enable_io()
        .build()
        .context("create tokio runtime for signal supervision")?;

    rt.block_on(async move {
        let mut sigterm =
            signal(SignalKind::terminate()).context("register SIGTERM signal handler")?;
        let mut sigint =
            signal(SignalKind::interrupt()).context("register SIGINT signal handler")?;

        let mut guard = ChildGuard {
            children: Vec::with_capacity(specs.len()),
        };

        for (name, argv) in &specs {
            let child = spawn_stack_process(name, argv, stack, &materialized)?;
            guard.children.push((name.clone(), child));

            let mut required_sockets = Vec::new();
            match name.as_str() {
                "sim-hald" => {
                    required_sockets.push(stack.socket_path(SOCKET_HAL_RT));
                    if stack.has_mujoco_config() {
                        required_sockets.push(stack.socket_path(SOCKET_POSE));
                    }
                }
                "sim-mediad" => {
                    required_sockets.push(stack.socket_path(SOCKET_HAL_MEDIA));
                }
                "robot-core" => {
                    required_sockets.push(stack.socket_path(SOCKET_CONTROL));
                }
                "robot-app" => {
                    required_sockets.push(stack.socket_path(SOCKET_AGENT));
                }
                _ => {}
            }

            for sock in required_sockets {
                match wait_for_socket_async(
                    &sock,
                    DEFAULT_SOCKET_WAIT_TIMEOUT,
                    &mut guard.children,
                    &mut sigterm,
                    &mut sigint,
                )
                .await
                {
                    StartupWaitOutcome::Ready => {}
                    StartupWaitOutcome::Interrupted => return Ok(0),
                    StartupWaitOutcome::ProcessExited {
                        name: dead,
                        code,
                    } => {
                        eprintln!(
                            "[sim-launch] required process {dead} exited early (status {code}) while waiting for {}; aborting startup",
                            sock.display()
                        );
                        return Ok(if code == 0 { 1 } else { code });
                    }
                    StartupWaitOutcome::TimedOut => {
                        bail!(
                            "timed out after {}s waiting for {name} readiness socket {}",
                            DEFAULT_SOCKET_WAIT_TIMEOUT.as_secs(),
                            sock.display()
                        );
                    }
                }
            }

            if name == "robot-app" {
                eprintln!("[sim-launch] Onboard Studio ready: http://{}", stack.http_bind);
            }
        }

        let mut interval = tokio::time::interval(CHILD_POLL_INTERVAL);
        loop {
            tokio::select! {
                _ = sigterm.recv() => {
                    eprintln!("[sim-launch] received SIGTERM; shutting down simulation stack");
                    return Ok(0);
                }
                _ = sigint.recv() => {
                    eprintln!("[sim-launch] received SIGINT; shutting down simulation stack");
                    return Ok(0);
                }
                _ = interval.tick() => {
                    let mut exited_optional = Vec::new();
                    for (idx, (name, child)) in guard.children.iter_mut().enumerate() {
                        if let Ok(Some(status)) = child.try_wait() {
                            let code = status.code().unwrap_or(1);
                            if is_optional_process(name) {
                                eprintln!(
                                    "[sim-launch] optional process {name} exited with status {code}; simulation stack continues"
                                );
                                exited_optional.push(idx);
                                continue;
                            }
                            eprintln!("[sim-launch] process {name} exited with status {code}");
                            return Ok(code);
                        }
                    }
                    for idx in exited_optional.into_iter().rev() {
                        guard.children.remove(idx);
                    }
                }
            }
        }
    })
}
