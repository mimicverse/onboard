// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! CLI entrypoint for `onboard-realtime-relay` (`serve` / `check-config`).

use std::{env, fs};

use anyhow::{Context, Result, bail, ensure};
use onboard_hardware_sdk::hex::format_hex_32;
use onboard_realtime_relay::{config::Profile, proxy::run};
use onboard_realtime_wire::VERSION;
use serde_json::json;
use sha2::{Digest, Sha256};

fn main() -> Result<()> {
    #[expect(
        deprecated,
        reason = "rustls 0.23.48 offline build uses the ring crypto provider"
    )]
    let _ = rustls::crypto::ring::default_provider().install_default();

    const USAGE: &str = "\
Usage:
  onboard-realtime-relay serve --config <PATH> [--enforce-distinct-uid]
  onboard-realtime-relay check-config --config <PATH> --service-uid <UID> [--enforce-distinct-uid]

Options:
      --config <PATH>           Path to relay profile JSON file
      --service-uid <UID>       Expected service UID for check-config validation
      --enforce-distinct-uid    Require resolved console UID != service UID (real-hardware privilege separation)
  -V, --version                 Print version and exit
  -h, --help                    Print this help message and exit";
    let args: Vec<_> = env::args_os().skip(1).collect();
    if matches!(args.as_slice(), [f] if f == "--help" || f == "-h") {
        println!("{USAGE}");
        return Ok(());
    }
    if matches!(args.as_slice(), [f] if f == "--version" || f == "-V") {
        println!("{} {}", env!("CARGO_PKG_NAME"), env!("CARGO_PKG_VERSION"));
        return Ok(());
    }
    let [cmd, rest @ ..] = args.as_slice() else {
        bail!(USAGE);
    };
    let is_check = if cmd == "serve" {
        false
    } else if cmd == "check-config" {
        true
    } else {
        bail!(USAGE);
    };

    let mut config_path = None;
    let mut check_uid: Option<u32> = None;
    let mut enforce_distinct_uid = false;
    let mut i = 0;
    while i < rest.len() {
        let arg = &rest[i];
        if arg == "--help" || arg == "-h" {
            println!("{USAGE}");
            return Ok(());
        } else if arg == "--version" || arg == "-V" {
            println!("{} {}", env!("CARGO_PKG_NAME"), env!("CARGO_PKG_VERSION"));
            return Ok(());
        } else if arg == "--config" {
            let val = rest.get(i + 1).context(USAGE)?;
            config_path = Some(val.clone());
            i += 2;
        } else if arg == "--service-uid" && is_check {
            let val = rest.get(i + 1).context(USAGE)?;
            check_uid = Some(
                val.to_str()
                    .context("invalid realtime relay service UID")?
                    .parse::<u32>()?,
            );
            i += 2;
        } else if arg == "--enforce-distinct-uid" {
            enforce_distinct_uid = true;
            i += 1;
        } else {
            bail!(USAGE);
        }
    }
    let Some(path) = config_path else {
        bail!(USAGE);
    };
    ensure!(!is_check || check_uid.is_some(), USAGE);

    let raw = fs::read(&path)?;
    let profile: Profile = serde_json::from_slice(&raw)?;
    // SAFETY: geteuid has no arguments or writable memory.
    let service_uid = check_uid.unwrap_or_else(|| unsafe { libc::geteuid() });
    let resolved_console_uid = profile.validate_with_options(service_uid, enforce_distinct_uid)?;

    if is_check {
        let digest: [u8; 32] = Sha256::digest(&raw).into();
        println!(
            "{}",
            json!({
                "config_sha256": format_hex_32(&digest),
                "socket_path": profile.socket,
                "console_uid": resolved_console_uid,
                "protocol": VERSION,
            })
        );
        Ok(())
    } else {
        tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()?
            .block_on(run(profile))
    }
}
