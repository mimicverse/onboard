// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Offline atomic release deployer CLI (`apply`, `rollback`, `verify`, `status`, `seal-release`).

#![forbid(unsafe_code)]

use std::{collections::BTreeSet, env, io, path::PathBuf};

use anyhow::{Context, Result, bail};
use onboard_deploy::{
    DeployConfig, deploy_offline_release_with_options, run_systemctl_bin,
    seal::{SealReleaseConfig, seal_board_release},
    verify_offline_deploy_with_skills,
};
use onboard_hardware_sdk::{
    hex::{format_hex_32, parse_hex_32},
    release::load_active_release,
};
use serde_json::json;

fn usage() -> &'static str {
    "Usage: onboard-deploy <COMMAND> [OPTIONS]

Commands:
  apply                             Apply a verified offline release directory
  rollback                          Roll back to an earlier verified release directory
  verify                            Verify the active symlink, release metadata, and skill catalog
  status                            Print current symlink target and active release JSON
  seal-release                      Seal active-release.bin and board robot-core.json

Common Options:
      --root <DIR>                  Target filesystem root (default: /)
      --release-dir <DIR>           Release directory to apply or roll back to
      --skills-dir <DIR>            Skill catalog directory (for verify or seal-release)
      --systemctl <PATH>            Path to systemctl binary (default: systemctl)
      --dry-run                     Validate release without modifying system state
      --no-rollback-restart         On apply rollback, restore symlink/release without restarting prior services
  -V, --version                     Print version and exit
  -h, --help                        Print this help message and exit

Seal-Release Options:
      --topology <PATH>             Path to topology.json
      --limits <PATH>               Path to limits.json
      --calibration <PATH>          Path to calibration data file (exclusive with --calibration-sha256)
      --calibration-sha256 <HEX>    Authoritative 64-hex calibration SHA-256 from HAL --check-config
      --control-manifest <PATH>     Optional control-manifest.json overriding <skills-dir>/control-manifest.json
      --revision <U64>              Monotonic release revision (>= 1)
      --catalog-generation <U64>    Override catalog generation (>= 1)
      --approval-digest <HEX>       Override 64-hex approval digest
      --output-release <PATH>       Output active-release.bin path (default: active-release.bin)
      --output-core-config <PATH>   Output robot-core.json path (default: /etc/onboard/robot-core.json)
      --control-period-ns <U64>     Override control period in nanoseconds
      --hal-rt-socket <PATH>        Runtime hal-rt.sock path (default: /run/onboard-hal/hal-rt.sock)
      --control-socket <PATH>       Runtime control.sock path (default: /run/onboard-core/control.sock)
      --active-release-path <PATH>  Runtime active-release.bin path for robot-core.json (default: /var/lib/onboard/active-release.bin)
      --runtime-topology <PATH>     Runtime topology.json path for robot-core.json
      --runtime-limits <PATH>       Runtime limits.json path for robot-core.json
      --runtime-skills-dir <DIR>    Runtime skills directory for policy entries
      --app-user <USER>             Authorized robot-app Unix user (default: onboard-app)
      --app-uid <UID>               Authorized robot-app UID (exclusive with --app-user)
      --hal-user <USER>             Authorized HAL daemon Unix user (default: onboard-hal)
      --hal-uid <UID>               Authorized HAL daemon UID (exclusive with --hal-user)
      --ort-library-path <PATH>     Optional ONNX Runtime shared library path
      --base-kp-gain <F64>          Base motor kp_gain for control_profile.json scaling
      --base-kd-gain <F64>          Base motor kd_gain for control_profile.json scaling
      --allow-board-trial           Permit bench/board-trial override for passing skills (domain-separated digest)
      --allow-unverified-skill <ID> Explicitly opt a single failed/unverified skill into --allow-board-trial (repeatable)"
}

fn next_arg(args: &mut impl Iterator<Item = String>, flag: &str) -> Result<String> {
    args.next()
        .with_context(|| format!("{flag} requires a value"))
}

fn run_seal_release(mut args: impl Iterator<Item = String>) -> Result<()> {
    let mut topology: Option<PathBuf> = None;
    let mut limits: Option<PathBuf> = None;
    let mut calibration: Option<PathBuf> = None;
    let mut calibration_sha256: Option<[u8; 32]> = None;
    let mut skills_dir: Option<PathBuf> = None;
    let mut control_manifest: Option<PathBuf> = None;
    let mut revision: Option<u64> = None;
    let mut catalog_generation: Option<u64> = None;
    let mut approval_digest: Option<[u8; 32]> = None;
    let mut output_release = PathBuf::from("active-release.bin");
    let mut output_core_config = PathBuf::from("/etc/onboard/robot-core.json");
    let mut control_period_ns: Option<u64> = None;
    let mut hal_rt_socket = PathBuf::from("/run/onboard-hal/hal-rt.sock");
    let mut control_socket = PathBuf::from("/run/onboard-core/control.sock");
    let mut runtime_active_release = PathBuf::from("/var/lib/onboard/active-release.bin");
    let mut runtime_topology: Option<PathBuf> = None;
    let mut runtime_limits: Option<PathBuf> = None;
    let mut runtime_skills_dir: Option<PathBuf> = None;
    let mut app_uid: Option<u32> = None;
    let mut app_user: Option<String> = None;
    let mut hal_uid: Option<u32> = None;
    let mut hal_user: Option<String> = None;
    let mut ort_library_path: Option<PathBuf> = None;
    let mut base_kp_gain: Option<f64> = None;
    let mut base_kd_gain: Option<f64> = None;
    let mut allow_board_trial = false;
    let mut allow_unverified_skills: BTreeSet<String> = BTreeSet::new();

    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--topology" => topology = Some(PathBuf::from(next_arg(&mut args, "--topology")?)),
            "--limits" => limits = Some(PathBuf::from(next_arg(&mut args, "--limits")?)),
            "--calibration" => {
                calibration = Some(PathBuf::from(next_arg(&mut args, "--calibration")?))
            }
            "--calibration-sha256" => {
                let raw = next_arg(&mut args, "--calibration-sha256")?;
                calibration_sha256 = Some(
                    parse_hex_32(&raw)
                        .map_err(|_| anyhow::anyhow!("invalid --calibration-sha256 hex: {raw}"))?,
                );
            }
            "--skills-dir" => {
                skills_dir = Some(PathBuf::from(next_arg(&mut args, "--skills-dir")?))
            }
            "--control-manifest" => {
                control_manifest = Some(PathBuf::from(next_arg(&mut args, "--control-manifest")?))
            }
            "--revision" => {
                revision = Some(next_arg(&mut args, "--revision")?.parse::<u64>()?);
            }
            "--catalog-generation" => {
                catalog_generation =
                    Some(next_arg(&mut args, "--catalog-generation")?.parse::<u64>()?);
            }
            "--approval-digest" => {
                let raw = next_arg(&mut args, "--approval-digest")?;
                approval_digest = Some(
                    parse_hex_32(&raw)
                        .map_err(|_| anyhow::anyhow!("invalid --approval-digest hex: {raw}"))?,
                );
            }
            "--output-release" => {
                output_release = PathBuf::from(next_arg(&mut args, "--output-release")?)
            }
            "--output-core-config" => {
                output_core_config = PathBuf::from(next_arg(&mut args, "--output-core-config")?)
            }
            "--control-period-ns" => {
                control_period_ns =
                    Some(next_arg(&mut args, "--control-period-ns")?.parse::<u64>()?);
            }
            "--hal-rt-socket" => {
                hal_rt_socket = PathBuf::from(next_arg(&mut args, "--hal-rt-socket")?)
            }
            "--control-socket" => {
                control_socket = PathBuf::from(next_arg(&mut args, "--control-socket")?)
            }
            "--active-release-path" => {
                runtime_active_release =
                    PathBuf::from(next_arg(&mut args, "--active-release-path")?)
            }
            "--runtime-topology" => {
                runtime_topology = Some(PathBuf::from(next_arg(&mut args, "--runtime-topology")?))
            }
            "--runtime-limits" => {
                runtime_limits = Some(PathBuf::from(next_arg(&mut args, "--runtime-limits")?))
            }
            "--runtime-skills-dir" => {
                runtime_skills_dir =
                    Some(PathBuf::from(next_arg(&mut args, "--runtime-skills-dir")?))
            }
            "--app-uid" => app_uid = Some(next_arg(&mut args, "--app-uid")?.parse::<u32>()?),
            "--app-user" => app_user = Some(next_arg(&mut args, "--app-user")?),
            "--hal-uid" => hal_uid = Some(next_arg(&mut args, "--hal-uid")?.parse::<u32>()?),
            "--hal-user" => hal_user = Some(next_arg(&mut args, "--hal-user")?),
            "--ort-library-path" => {
                ort_library_path = Some(PathBuf::from(next_arg(&mut args, "--ort-library-path")?))
            }
            "--base-kp-gain" => {
                base_kp_gain = Some(next_arg(&mut args, "--base-kp-gain")?.parse::<f64>()?)
            }
            "--base-kd-gain" => {
                base_kd_gain = Some(next_arg(&mut args, "--base-kd-gain")?.parse::<f64>()?)
            }
            "--allow-board-trial" => allow_board_trial = true,
            "--allow-unverified-skill" => {
                let sid = next_arg(&mut args, "--allow-unverified-skill")?;
                if sid.trim().is_empty() {
                    bail!("--allow-unverified-skill requires a non-empty skill_id");
                }
                allow_unverified_skills.insert(sid);
            }
            "--help" | "-h" => {
                println!("{}", usage());
                return Ok(());
            }
            "--version" | "-V" => {
                println!("onboard-deploy {}", env!("CARGO_PKG_VERSION"));
                return Ok(());
            }
            other => bail!("unknown argument for seal-release: {other}\n\n{}", usage()),
        }
    }

    if calibration.is_some() && calibration_sha256.is_some() {
        bail!("--calibration and --calibration-sha256 are mutually exclusive");
    }
    let cal_path = match (calibration, calibration_sha256) {
        (Some(p), None) => p,
        (None, Some(_)) => PathBuf::new(),
        (None, None) => {
            bail!("seal-release requires --calibration <PATH> or --calibration-sha256 <HEX>")
        }
        (Some(_), Some(_)) => unreachable!(),
    };
    let mut cfg = SealReleaseConfig::board_defaults(
        topology.context("seal-release requires --topology <PATH>")?,
        limits.context("seal-release requires --limits <PATH>")?,
        cal_path,
        skills_dir.context("seal-release requires --skills-dir <DIR>")?,
        revision.context("seal-release requires --revision <U64>")?,
        output_release,
        output_core_config,
    );
    cfg.calibration_sha256 = calibration_sha256;
    cfg.control_manifest_path = control_manifest;
    cfg.catalog_generation = catalog_generation;
    cfg.approval_digest = approval_digest;
    cfg.control_period_ns = control_period_ns;
    cfg.hal_rt_socket = hal_rt_socket;
    cfg.control_socket = control_socket;
    cfg.runtime_active_release_path = runtime_active_release;
    cfg.runtime_topology_path = runtime_topology;
    cfg.runtime_limits_path = runtime_limits;
    cfg.runtime_skills_dir = runtime_skills_dir;
    if app_uid.is_some() || app_user.is_some() {
        cfg.app_uid = app_uid;
        cfg.app_user = app_user;
    }
    if hal_uid.is_some() || hal_user.is_some() {
        cfg.hal_uid = hal_uid;
        cfg.hal_user = hal_user;
    }
    cfg.ort_library_path = ort_library_path;
    cfg.base_kp_gain = base_kp_gain;
    cfg.base_kd_gain = base_kd_gain;
    cfg.allow_board_trial = allow_board_trial;
    cfg.allow_unverified_skills = allow_unverified_skills;

    let out = seal_board_release(&cfg)?;
    println!("{}", serde_json::to_string_pretty(&out)?);
    Ok(())
}

fn main() -> Result<()> {
    let mut args = env::args().skip(1);
    let Some(cmd) = args.next() else {
        bail!("{}", usage());
    };
    if cmd == "--help" || cmd == "-h" {
        println!("{}", usage());
        return Ok(());
    }
    if cmd == "--version" || cmd == "-V" {
        println!("onboard-deploy {}", env!("CARGO_PKG_VERSION"));
        return Ok(());
    }
    if cmd == "seal-release" {
        return run_seal_release(args);
    }

    let mut root = PathBuf::from("/");
    let mut release_dir: Option<PathBuf> = None;
    let mut skills_dir: Option<PathBuf> = None;
    let mut systemctl_bin = PathBuf::from("systemctl");
    let mut dry_run = false;
    let mut restart_on_rollback = true;

    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--root" => root = PathBuf::from(next_arg(&mut args, "--root")?),
            "--release-dir" => {
                release_dir = Some(PathBuf::from(next_arg(&mut args, "--release-dir")?));
            }
            "--skills-dir" => {
                skills_dir = Some(PathBuf::from(next_arg(&mut args, "--skills-dir")?));
            }
            "--systemctl" => systemctl_bin = PathBuf::from(next_arg(&mut args, "--systemctl")?),
            "--dry-run" => dry_run = true,
            "--no-rollback-restart" => restart_on_rollback = false,
            "--help" | "-h" => {
                println!("{}", usage());
                return Ok(());
            }
            "--version" | "-V" => {
                println!("onboard-deploy {}", env!("CARGO_PKG_VERSION"));
                return Ok(());
            }
            other => bail!("unknown argument: {other}\n\n{}", usage()),
        }
    }

    let cfg = DeployConfig::with_root(root, dry_run);

    match cmd.as_str() {
        "apply" | "rollback" => {
            let allow_rollback = cmd == "rollback";
            let Some(dir) = release_dir else {
                bail!("{cmd} requires --release-dir <DIR>");
            };
            let out = deploy_offline_release_with_options(
                &cfg,
                &dir,
                allow_rollback,
                restart_on_rollback,
                |a| run_systemctl_bin(&systemctl_bin, a),
            )?;
            println!("{}", serde_json::to_string_pretty(&out)?);
        }
        "verify" => {
            let out = verify_offline_deploy_with_skills(&cfg, skills_dir.as_deref())?;
            println!("{}", serde_json::to_string_pretty(&out)?);
        }
        "status" => {
            let active_path = cfg.active_release_path();
            let current_target = std::fs::read_link(cfg.current_link())
                .ok()
                .map(|p| p.display().to_string());
            let release = match load_active_release(&active_path) {
                Ok(r) => Some(json!({
                    "revision": r.revision,
                    "catalog_generation": r.catalog_generation,
                    "platform_digest": format_hex_32(&r.platform_digest),
                    "catalog_digest": format_hex_32(&r.catalog_digest),
                    "approval_digest": format_hex_32(&r.approval_digest),
                })),
                Err(e) if e.kind() == io::ErrorKind::NotFound => None,
                Err(e) => return Err(e.into()),
            };
            println!(
                "{}",
                serde_json::to_string_pretty(&json!({
                    "ok": true,
                    "current_link": current_target,
                    "active_release": release,
                }))?
            );
        }
        other => bail!("unknown command '{other}'\n\n{}", usage()),
    }
    Ok(())
}
