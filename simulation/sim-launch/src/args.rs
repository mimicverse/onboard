// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Command-line argument parsing, usage formatting, and version info for `sim-launch`.

use std::{env, path::PathBuf};

use anyhow::{Context, Result, bail};
use onboard_sim_engine::contracts::MAX_MULTI_ROBOT_COUNT;

pub const DEFAULT_RUN_DIR: &str = "/tmp/onboard-v060-sim";
pub const DEFAULT_BIND: &str = "127.0.0.1:18088";
pub const DEFAULT_WORLD_MODE: &str = "canonical";

/// Parsed CLI action for `sim-launch`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum CliAction {
    Run(Box<LaunchArgs>),
    Help,
    Version,
}

/// Complete CLI options accepted by `sim-launch`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct LaunchArgs {
    pub run_dir: PathBuf,
    pub bind: String,
    pub world_mode: String,
    pub world_artifact_dir: Option<PathBuf>,
    pub skills_dir: Option<PathBuf>,
    pub active_release: Option<PathBuf>,
    pub ort_lib: Option<PathBuf>,
    pub mujoco_lib: Option<PathBuf>,
    pub mujoco_config: Option<PathBuf>,
    pub repo_root: Option<PathBuf>,
    pub topology_sha256: Option<String>,
    pub calibration_sha256: Option<String>,
    pub resolved_limits_sha256: Option<String>,
    pub sim_hald: Option<PathBuf>,
    pub sim_mediad: Option<PathBuf>,
    pub robot_core: Option<PathBuf>,
    pub robot_app: Option<PathBuf>,
    pub cloud_relay: Option<PathBuf>,
    pub relay_console_uid: Option<u32>,
    pub realtime_endpoint: Option<String>,
    pub realtime_credentials_dir: Option<PathBuf>,
    pub agent_host_config: Option<PathBuf>,
    pub agent_host_dir: Option<PathBuf>,
    pub agent_host_credentials_dir: Option<PathBuf>,
    pub node_bin: Option<PathBuf>,
    pub world_overlay: Option<PathBuf>,
    pub multi_robot_count: Option<usize>,
    pub read_only: bool,
    pub print_plan: bool,
}

impl Default for LaunchArgs {
    fn default() -> Self {
        Self {
            run_dir: PathBuf::from(DEFAULT_RUN_DIR),
            bind: DEFAULT_BIND.to_owned(),
            world_mode: DEFAULT_WORLD_MODE.to_owned(),
            world_artifact_dir: None,
            skills_dir: None,
            active_release: None,
            ort_lib: None,
            mujoco_lib: None,
            mujoco_config: None,
            repo_root: None,
            topology_sha256: None,
            calibration_sha256: None,
            resolved_limits_sha256: None,
            sim_hald: None,
            sim_mediad: None,
            robot_core: None,
            robot_app: None,
            cloud_relay: None,
            relay_console_uid: None,
            realtime_endpoint: None,
            realtime_credentials_dir: None,
            agent_host_config: None,
            agent_host_dir: None,
            agent_host_credentials_dir: None,
            node_bin: None,
            world_overlay: None,
            multi_robot_count: None,
            read_only: false,
            print_plan: false,
        }
    }
}

fn env_nonempty(var: &str) -> Option<String> {
    env::var(var)
        .ok()
        .map(|s| s.trim().to_owned())
        .filter(|s| !s.is_empty())
}

fn env_path(var: &str) -> Option<PathBuf> {
    env_nonempty(var).map(PathBuf::from)
}

fn next_value(
    flag: &str,
    inline_val: Option<&str>,
    iter: &mut impl Iterator<Item = String>,
) -> Result<String> {
    if let Some(v) = inline_val {
        return Ok(v.to_owned());
    }
    iter.next()
        .with_context(|| format!("{flag} requires a value"))
}

impl LaunchArgs {
    /// Parses CLI arguments from the process environment (inheriting env-var defaults).
    pub fn parse_from_env() -> Result<CliAction> {
        Self::parse_from_iter_with_env(env::args().skip(1), true)
    }

    /// Parses CLI arguments from an explicit iterator without reading ambient env defaults.
    pub fn parse_from_iter<I, S>(args: I) -> Result<CliAction>
    where
        I: IntoIterator<Item = S>,
        S: Into<String>,
    {
        Self::parse_from_iter_with_env(args, false)
    }

    /// Parses CLI arguments from an iterator with optional ambient env-var defaults.
    pub fn parse_from_iter_with_env<I, S>(args: I, read_env_defaults: bool) -> Result<CliAction>
    where
        I: IntoIterator<Item = S>,
        S: Into<String>,
    {
        let mut parsed = Self::default();
        if read_env_defaults {
            parsed.realtime_endpoint = env_nonempty("ONBOARD_REALTIME_ENDPOINT");
            parsed.realtime_credentials_dir = env_path("ONBOARD_REALTIME_CREDENTIALS_DIR");
            parsed.agent_host_config = env_path("ONBOARD_AGENT_CONFIG");
            parsed.agent_host_dir = env_path("ONBOARD_AGENT_HOST_DIR");
            parsed.agent_host_credentials_dir = env_path("ONBOARD_AGENT_CREDENTIALS_DIR");
        }

        let mut it = args.into_iter().map(Into::into);
        while let Some(raw_arg) = it.next() {
            let (flag, inline) = match raw_arg.split_once('=') {
                Some((k, v)) if k.starts_with("--") => (k.to_owned(), Some(v.to_owned())),
                _ => (raw_arg, None),
            };
            let inline_ref = inline.as_deref();
            match flag.as_str() {
                "-h" | "--help" => return Ok(CliAction::Help),
                "-V" | "--version" => return Ok(CliAction::Version),
                "--read-only" => {
                    if inline_ref.is_some() {
                        bail!("--read-only does not accept a value");
                    }
                    parsed.read_only = true;
                }
                "--print-plan" => {
                    if inline_ref.is_some() {
                        bail!("--print-plan does not accept a value");
                    }
                    parsed.print_plan = true;
                }
                "--run-dir" => {
                    parsed.run_dir = PathBuf::from(next_value(&flag, inline_ref, &mut it)?)
                }
                "--bind" => parsed.bind = next_value(&flag, inline_ref, &mut it)?,
                "--world-mode" => {
                    let val = next_value(&flag, inline_ref, &mut it)?;
                    match val.as_str() {
                        "canonical" | "interactive_sandbox" => parsed.world_mode = val,
                        other => bail!(
                            "unsupported --world-mode '{other}': expected 'canonical' or 'interactive_sandbox'"
                        ),
                    }
                }
                "--world-artifact-dir" => {
                    parsed.world_artifact_dir =
                        Some(PathBuf::from(next_value(&flag, inline_ref, &mut it)?));
                }
                "--skills-dir" => {
                    parsed.skills_dir =
                        Some(PathBuf::from(next_value(&flag, inline_ref, &mut it)?));
                }
                "--active-release" => {
                    parsed.active_release =
                        Some(PathBuf::from(next_value(&flag, inline_ref, &mut it)?));
                }
                "--ort-lib" => {
                    parsed.ort_lib = Some(PathBuf::from(next_value(&flag, inline_ref, &mut it)?));
                }
                "--mujoco-lib" => {
                    parsed.mujoco_lib =
                        Some(PathBuf::from(next_value(&flag, inline_ref, &mut it)?));
                }
                "--mujoco-config" => {
                    parsed.mujoco_config =
                        Some(PathBuf::from(next_value(&flag, inline_ref, &mut it)?));
                }
                "--repo-root" => {
                    parsed.repo_root = Some(PathBuf::from(next_value(&flag, inline_ref, &mut it)?));
                }
                "--topology-sha256" => {
                    parsed.topology_sha256 = Some(next_value(&flag, inline_ref, &mut it)?);
                }
                "--calibration-sha256" => {
                    parsed.calibration_sha256 = Some(next_value(&flag, inline_ref, &mut it)?);
                }
                "--resolved-limits-sha256" => {
                    parsed.resolved_limits_sha256 = Some(next_value(&flag, inline_ref, &mut it)?);
                }
                "--sim-hald" => {
                    parsed.sim_hald = Some(PathBuf::from(next_value(&flag, inline_ref, &mut it)?));
                }
                "--sim-mediad" => {
                    parsed.sim_mediad =
                        Some(PathBuf::from(next_value(&flag, inline_ref, &mut it)?));
                }
                "--robot-core" => {
                    parsed.robot_core =
                        Some(PathBuf::from(next_value(&flag, inline_ref, &mut it)?));
                }
                "--robot-app" => {
                    parsed.robot_app = Some(PathBuf::from(next_value(&flag, inline_ref, &mut it)?));
                }
                "--cloud-relay" => {
                    parsed.cloud_relay =
                        Some(PathBuf::from(next_value(&flag, inline_ref, &mut it)?));
                }
                "--relay-console-uid" => {
                    let raw = next_value(&flag, inline_ref, &mut it)?;
                    parsed.relay_console_uid = Some(
                        raw.parse::<u32>()
                            .with_context(|| format!("invalid --relay-console-uid: {raw:?}"))?,
                    );
                }
                "--realtime-endpoint" => {
                    parsed.realtime_endpoint = Some(next_value(&flag, inline_ref, &mut it)?);
                }
                "--realtime-credentials-dir" => {
                    parsed.realtime_credentials_dir =
                        Some(PathBuf::from(next_value(&flag, inline_ref, &mut it)?));
                }
                "--agent-host-config" => {
                    parsed.agent_host_config =
                        Some(PathBuf::from(next_value(&flag, inline_ref, &mut it)?));
                }
                "--agent-host-dir" => {
                    parsed.agent_host_dir =
                        Some(PathBuf::from(next_value(&flag, inline_ref, &mut it)?));
                }
                "--agent-llm-credentials-dir" => {
                    parsed.agent_host_credentials_dir =
                        Some(PathBuf::from(next_value(&flag, inline_ref, &mut it)?));
                }
                "--node-bin" => {
                    parsed.node_bin = Some(PathBuf::from(next_value(&flag, inline_ref, &mut it)?));
                }
                "--world-overlay" => {
                    parsed.world_overlay =
                        Some(PathBuf::from(next_value(&flag, inline_ref, &mut it)?));
                }
                "--multi-robot-count" => {
                    let raw = next_value(&flag, inline_ref, &mut it)?;
                    let count = raw
                        .parse::<usize>()
                        .with_context(|| format!("invalid --multi-robot-count: {raw:?}"))?;
                    if !(2..=MAX_MULTI_ROBOT_COUNT).contains(&count) {
                        bail!(
                            "--multi-robot-count must be in 2..={MAX_MULTI_ROBOT_COUNT}, got {count}"
                        );
                    }
                    parsed.multi_robot_count = Some(count);
                }
                other => bail!("unknown argument: {other}"),
            }
        }
        Ok(CliAction::Run(Box::new(parsed)))
    }
}

/// Returns formatted multi-line usage text for `-h` / `--help`.
pub fn usage_text() -> String {
    format!(
        "Usage: sim-launch [OPTIONS]

Launch the pure-Rust v{ver} MuJoCo desktop simulation stack
(sim-hald + sim-mediad + robot-core + robot-app + optional relay and agent-host).

Runtime & Web UI:
      --run-dir <DIR>                       Runtime socket and artifact directory (default: {DEFAULT_RUN_DIR})
      --bind <HOST:PORT>                    Web UI HTTP listen address (default: {DEFAULT_BIND})
      --read-only                           Start robot-app in read-only observation mode
      --print-plan                          Print resolved launch plan as JSON and exit

World & Assets:
      --world-mode <MODE>                   canonical | interactive_sandbox (default: {DEFAULT_WORLD_MODE})
      --world-artifact-dir <DIR>            Override compiled world artifact directory
      --world-overlay <DIR>                 Interactive sandbox world bundle directory (world.json; interactive_sandbox only)
      --multi-robot-count <N>               Fleet size for interactive multi-robot mode (2..={MAX_MULTI_ROBOT_COUNT}, default: 6)
      --skills-dir <DIR>                    Unpacked skills catalog directory
      --active-release <PATH>               Pre-existing OBAR v1 active-release.bin file
      --mujoco-config <JSON>                Input MuJoCo configuration JSON
      --mujoco-lib <PATH>                   Explicit path to libmujoco.so.4.0.1
      --ort-lib <PATH>                      Explicit path to libonnxruntime.so*
      --repo-root <DIR>                     Override onboard repository root

Binaries & Peer UID:
      --sim-hald <PATH>                     Override sim-hald binary path
      --sim-mediad <PATH>                   Override sim-mediad binary path
      --robot-core <PATH>                   Override robot-core binary path
      --robot-app <PATH>                    Override robot-app binary path
      --cloud-relay <PATH>                  Override onboard-realtime-relay binary path
      --relay-console-uid <UID>             Override console UID authorized on relay.sock

Voice & Agent Host:
      --realtime-endpoint <WSS_URL>         Upstream wss:// Realtime voice endpoint
      --realtime-credentials-dir <DIR>      Private 0700 directory containing realtime-api-token
      --agent-host-config <JSON>            Optional agent-config.json for agent-host
      --agent-host-dir <DIR>                Optional agent-host directory containing src/start.mjs
      --agent-llm-credentials-dir <DIR>     Private directory containing llm-api-token
      --node-bin <PATH>                     Optional Node >=24.9 binary for agent-host

Digest Verification:
      --topology-sha256 <HEX>               Verify computed topology digest against explicit 64-hex override
      --calibration-sha256 <HEX>            Verify computed calibration digest against explicit 64-hex override
      --resolved-limits-sha256 <HEX>        Verify computed resolved-limits digest against explicit 64-hex override

General:
  -V, --version                             Print version and exit
  -h, --help                                Print this help message and exit",
        ver = env!("CARGO_PKG_VERSION"),
    )
}

/// Returns version string for `-V` / `--version`.
pub fn version_text() -> String {
    format!("sim-launch {}", env!("CARGO_PKG_VERSION"))
}
