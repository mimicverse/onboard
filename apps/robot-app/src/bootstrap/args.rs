// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Command-line argument parsing for `robot-app` with unified desktop scene boundary.

use std::{env, net::SocketAddr, path::PathBuf};

use anyhow::{Context, Result, bail};
use onboard_robot_control_sdk::config::resolve_os_user_uid;

use crate::{simulation::SceneCliConfig, voice::VoiceSessionConfig};

pub struct AppArgs {
    pub bind: SocketAddr,
    pub hal_socket: Option<PathBuf>,
    pub media_socket: Option<PathBuf>,
    pub control_socket: Option<PathBuf>,
    pub relay_socket: Option<PathBuf>,
    pub agent_socket: Option<PathBuf>,
    pub active_release_path: Option<PathBuf>,
    pub skills_dir: Option<PathBuf>,
    pub topology_path: Option<PathBuf>,
    pub limits_path: Option<PathBuf>,
    pub robot_preview_path: Option<PathBuf>,
    pub expected_hal_uid: Option<u32>,
    pub expected_media_uid: Option<u32>,
    pub expected_core_uid: Option<u32>,
    pub expected_agent_uid: Option<u32>,
    pub recordings_dir: PathBuf,
    pub state_dir: PathBuf,
    pub voice_config: VoiceSessionConfig,
    pub scene: SceneCliConfig,
    pub read_only: bool,
    pub check_config: bool,
}

impl AppArgs {
    /// Fails closed when `--control-socket` is configured without `--hal-socket`, unless
    /// explicit `--read-only` disables all motion-write ingress.
    pub fn validate_safety_config(&self) -> Result<()> {
        if self.control_socket.is_some() && self.hal_socket.is_none() && !self.read_only {
            bail!(
                "--control-socket requires --hal-socket for direct hardware E-Stop (or pass explicit --read-only to disable all motion-write ingress)"
            );
        }
        Ok(())
    }

    pub fn parse_from_env() -> Result<Self> {
        let args: Vec<String> = env::args().skip(1).collect();
        Self::parse_from_iter(args)
    }

    pub fn parse_from_iter<I, S>(args: I) -> Result<Self>
    where
        I: IntoIterator<Item = S>,
        S: Into<String>,
    {
        let mut bind: SocketAddr = "127.0.0.1:8088".parse()?;
        let mut hal_socket = None;
        let mut media_socket = None;
        let mut control_socket = None;
        let mut relay_socket = None;
        let mut agent_socket = None;
        let mut active_release_path = None;
        let mut skills_dir = None;
        let mut topology_path = None;
        let mut limits_path = None;
        let mut robot_preview_path = None;
        let mut expected_hal_uid = None;
        let mut expected_media_uid = None;
        let mut expected_core_uid = None;
        let mut expected_agent_uid = None;
        let mut recordings_dir = PathBuf::from("/var/lib/onboard/recordings");
        let mut state_dir = PathBuf::from("/var/lib/onboard/state");
        let mut voice_config = VoiceSessionConfig::from_env();
        let mut scene = SceneCliConfig::default();
        let mut read_only = false;
        let mut check_config = false;

        let mut it = args.into_iter().map(Into::into);
        while let Some(arg) = it.next() {
            match arg.as_str() {
                "--bind" => bind = it.next().unwrap_or_default().parse()?,
                "--hal-socket" => hal_socket = Some(PathBuf::from(it.next().unwrap_or_default())),
                "--media-socket" => {
                    media_socket = Some(PathBuf::from(it.next().unwrap_or_default()))
                }
                "--control-socket" => {
                    control_socket = Some(PathBuf::from(it.next().unwrap_or_default()))
                }
                "--relay-socket" => {
                    relay_socket = Some(PathBuf::from(it.next().unwrap_or_default()))
                }
                "--agent-socket" => {
                    agent_socket = Some(PathBuf::from(it.next().unwrap_or_default()))
                }
                "--active-release" => {
                    active_release_path = Some(PathBuf::from(it.next().unwrap_or_default()))
                }
                "--skills-dir" => skills_dir = Some(PathBuf::from(it.next().unwrap_or_default())),
                "--topology" => topology_path = Some(PathBuf::from(it.next().unwrap_or_default())),
                "--limits" => limits_path = Some(PathBuf::from(it.next().unwrap_or_default())),
                "--robot-preview" => {
                    robot_preview_path = Some(PathBuf::from(it.next().unwrap_or_default()))
                }
                "--expected-hal-uid" => {
                    expected_hal_uid = Some(it.next().unwrap_or_default().parse()?);
                }
                "--expected-hal-user" => {
                    let user = it.next().unwrap_or_default();
                    expected_hal_uid = Some(
                        resolve_os_user_uid(&user)
                            .with_context(|| format!("--expected-hal-user '{user}'"))?,
                    );
                }
                "--expected-media-uid" => {
                    expected_media_uid = Some(it.next().unwrap_or_default().parse()?);
                }
                "--expected-media-user" => {
                    let user = it.next().unwrap_or_default();
                    expected_media_uid = Some(
                        resolve_os_user_uid(&user)
                            .with_context(|| format!("--expected-media-user '{user}'"))?,
                    );
                }
                "--expected-core-uid" => {
                    expected_core_uid = Some(it.next().unwrap_or_default().parse()?);
                }
                "--expected-core-user" => {
                    let user = it.next().unwrap_or_default();
                    expected_core_uid = Some(
                        resolve_os_user_uid(&user)
                            .with_context(|| format!("--expected-core-user '{user}'"))?,
                    );
                }
                "--expected-agent-uid" => {
                    expected_agent_uid = Some(it.next().unwrap_or_default().parse()?);
                }
                "--expected-agent-user" => {
                    let user = it.next().unwrap_or_default();
                    expected_agent_uid = Some(
                        resolve_os_user_uid(&user)
                            .with_context(|| format!("--expected-agent-user '{user}'"))?,
                    );
                }
                "--recordings-dir" => recordings_dir = PathBuf::from(it.next().unwrap_or_default()),
                "--state-dir" => state_dir = PathBuf::from(it.next().unwrap_or_default()),
                "--voice-name" => {
                    let v = it.next().unwrap_or_default();
                    if !v.trim().is_empty() {
                        voice_config.voice_name = v.trim().to_owned();
                    }
                }
                "--read-only" => read_only = true,
                "--check-config" => check_config = true,
                "--version" | "-V" => {
                    println!("robot-app {}", env!("CARGO_PKG_VERSION"));
                    std::process::exit(0);
                }
                "--help" | "-h" => {
                    print!("{}", Self::help_text());
                    std::process::exit(0);
                }
                other => {
                    let mut pull = || it.next().unwrap_or_default();
                    if !scene.try_consume_flag(other, &mut pull) {
                        bail!("unknown argument: {other}");
                    }
                }
            }
        }
        Ok(Self {
            bind,
            hal_socket,
            media_socket,
            control_socket,
            relay_socket,
            agent_socket,
            active_release_path,
            skills_dir,
            topology_path,
            limits_path,
            robot_preview_path,
            expected_hal_uid,
            expected_media_uid,
            expected_core_uid,
            expected_agent_uid,
            recordings_dir,
            state_dir,
            voice_config,
            scene,
            read_only,
            check_config,
        })
    }

    /// Returns the grouped multi-line CLI help message (with optional desktop scene flags
    /// appended strictly under `#[cfg(feature = "simulation")]`).
    pub fn help_text() -> String {
        format!(
            "Usage: robot-app [OPTIONS]

Server:
      --bind <ADDR>                  HTTP listen address (default: 127.0.0.1:8088)

Sockets:
      --hal-socket <PATH>            Direct hardware E-Stop socket
      --media-socket <PATH>          Media daemon socket
      --control-socket <PATH>        robot-core control socket
      --relay-socket <PATH>          Realtime voice relay socket
      --agent-socket <PATH>          Agent host Unix socket to bind

Configuration & Assets:
      --active-release <PATH>        Active release metadata file
      --skills-dir <DIR>             Skill catalog directory
      --topology <PATH>              Trusted robot topology JSON file
      --limits <PATH>                Robot joint limits JSON file
      --robot-preview <PATH>         3D robot preview manifest JSON file

Peer UID Verification:
      --expected-hal-uid <UID>       Expected peer UID for HAL socket
      --expected-hal-user <USER>     Expected Unix user for HAL socket
      --expected-media-uid <UID>     Expected peer UID for media socket
      --expected-media-user <USER>   Expected Unix user for media socket
      --expected-core-uid <UID>      Expected peer UID for robot-core socket
      --expected-core-user <USER>    Expected Unix user for robot-core socket
      --expected-agent-uid <UID>     Expected peer UID for agent socket
      --expected-agent-user <USER>   Expected Unix user for agent socket

Storage:
      --recordings-dir <DIR>         MCAP recordings directory (default: /var/lib/onboard/recordings)
      --state-dir <DIR>              Persistent state directory (default: /var/lib/onboard/state)

Voice:
      --voice-name <NAME>            Default Realtime voice name
{}
Modes:
      --read-only                    Disable all motion writes
      --check-config                 Validate configuration, print JSON, and exit
  -V, --version                      Print version and exit
  -h, --help                         Print this help message and exit\n",
            SceneCliConfig::help_flags()
        )
    }
}
