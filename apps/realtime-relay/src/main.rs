// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

mod upstream;

use std::{
    env, fs,
    io::Read,
    os::unix::fs::{MetadataExt, OpenOptionsExt, PermissionsExt},
    path::PathBuf,
    sync::Arc,
    time::Duration,
};

use anyhow::{Context, Result, anyhow, ensure};
use onboard_realtime_wire::{STREAM_VERSION, VERSION};
use ring::digest::{SHA256, digest};
use serde::Deserialize;
use serde_json::json;
use tokio::{
    io::AsyncReadExt,
    net::{UnixListener, UnixStream},
    sync::Semaphore,
    time::timeout,
};

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Profile {
    version: u8,
    socket: PathBuf,
    console_uid: u32,
    endpoint: String,
    model: String,
    voice: String,
    #[serde(default)]
    asr_model: Option<String>,
    #[serde(default)]
    system_prompt: Option<String>,
    #[serde(default)]
    credential_name: Option<String>,
    io_timeout_ms: u64,
    max_turns: usize,
}

impl Profile {
    fn validate(&self, service_uid: u32) -> Result<()> {
        let socket_bytes = self.socket.as_os_str().as_encoded_bytes();
        ensure!(
            self.version == 1
                && self.socket.is_absolute()
                && socket_bytes.len() < 108
                && !socket_bytes.contains(&0)
                && self.console_uid != u32::MAX
                && (1..=32).contains(&self.max_turns)
                && (1..=60_000).contains(&self.io_timeout_ms),
            "Invalid Realtime relay profile"
        );
        ensure!(
            service_uid != u32::MAX && service_uid != self.console_uid,
            "Realtime relay requires a service UID distinct from the Console UID"
        );
        Ok(())
    }
}

async fn serve(
    mut socket: UnixStream,
    supplier: Arc<upstream::Supplier>,
    io: Duration,
) -> Result<()> {
    let mut version = [0; STREAM_VERSION.len()];
    timeout(io, socket.read_exact(&mut version)).await??;
    ensure!(
        &version == STREAM_VERSION,
        "Unsupported Realtime relay protocol version"
    );
    upstream::run_stream(socket, supplier).await
}

async fn run(profile: Profile, endpoint: upstream::Endpoint) -> Result<()> {
    rustls::crypto::ring::default_provider()
        .install_default()
        .map_err(|_| anyhow!("Unable to initialize the Realtime TLS provider"))?;
    let credential_directory = PathBuf::from(
        env::var_os("CREDENTIALS_DIRECTORY")
            .context("Realtime service credential directory is missing")?,
    );
    ensure!(
        credential_directory.is_absolute(),
        "Realtime service credential directory must be absolute"
    );
    // SAFETY: geteuid has no arguments or writable memory.
    let euid = unsafe { libc::geteuid() };
    let dir_meta = fs::symlink_metadata(&credential_directory)
        .context("Inspect Realtime service credential directory")?;
    ensure!(
        dir_meta.is_dir() && dir_meta.uid() == euid && dir_meta.mode() & 0o077 == 0,
        "Realtime service credential directory must be private and owned by the service UID"
    );
    let credential_file = profile
        .credential_name
        .as_deref()
        .unwrap_or("realtime-api-token");
    ensure!(
        !credential_file.is_empty()
            && !credential_file.contains('/')
            && credential_file != "."
            && credential_file != "..",
        "Invalid Realtime credential file name"
    );
    let secret_path = credential_directory.join(credential_file);
    let secret_file = fs::OpenOptions::new()
        .read(true)
        .custom_flags(libc::O_NOFOLLOW)
        .open(&secret_path)
        .context("Open Realtime service credential")?;
    let secret_meta = secret_file
        .metadata()
        .context("Inspect Realtime service credential")?;
    ensure!(
        secret_meta.is_file() && secret_meta.uid() == euid && secret_meta.mode() & 0o077 == 0,
        "Realtime service credential must be a private regular file owned by the service UID"
    );
    let mut secret = String::new();
    secret_file.take(4097).read_to_string(&mut secret)?;
    ensure!(
        !secret.trim().is_empty() && secret.len() <= 4096,
        "Invalid Realtime service credential"
    );
    let io = Duration::from_millis(profile.io_timeout_ms);
    let supplier = Arc::new(upstream::Supplier::new(endpoint, secret.trim(), io)?);
    let listener = UnixListener::bind(&profile.socket).context("Bind Realtime relay socket")?;
    fs::set_permissions(&profile.socket, fs::Permissions::from_mode(0o660))?;
    let workers = Arc::new(Semaphore::new(profile.max_turns + 2));
    loop {
        let (socket, _) = match listener.accept().await {
            Ok(accepted) => accepted,
            Err(error)
                if matches!(
                    error.kind(),
                    std::io::ErrorKind::Interrupted
                        | std::io::ErrorKind::WouldBlock
                        | std::io::ErrorKind::ConnectionAborted
                        | std::io::ErrorKind::ConnectionReset
                ) || matches!(
                    error.raw_os_error(),
                    Some(libc::EMFILE | libc::ENFILE | libc::ENOBUFS | libc::ENOMEM)
                ) =>
            {
                tokio::time::sleep(Duration::from_millis(20)).await;
                continue;
            }
            Err(error) => return Err(error.into()),
        };
        if socket
            .peer_cred()
            .is_ok_and(|peer| peer.uid() == profile.console_uid)
            && let Ok(slot) = workers.clone().try_acquire_owned()
        {
            let supplier = Arc::clone(&supplier);
            tokio::spawn(async move {
                let _slot = slot;
                let _ = serve(socket, supplier, io).await;
            });
        }
    }
}

fn main() -> Result<()> {
    const USAGE: &str = "Usage: onboard-realtime-relay serve --config <path> | check-config --config <path> --service-uid <uid>";
    let arguments: Vec<_> = env::args_os().skip(1).collect();
    if matches!(arguments.as_slice(), [flag] if flag == "--help" || flag == "-h") {
        println!("{USAGE}");
        return Ok(());
    }
    if matches!(arguments.as_slice(), [flag] if flag == "--version" || flag == "-V") {
        println!(
            "{} {} (Onboard release 0.5.0)",
            env!("CARGO_PKG_NAME"),
            env!("CARGO_PKG_VERSION")
        );
        return Ok(());
    }
    let [command, flag, path, remaining @ ..] = arguments.as_slice() else {
        anyhow::bail!(USAGE);
    };
    ensure!(flag == "--config", USAGE);
    let check = if command == "serve" && remaining.is_empty() {
        None
    } else if command == "check-config"
        && let [flag, uid] = remaining
        && flag == "--service-uid"
    {
        Some(
            uid.to_str()
                .context("Invalid Realtime relay service UID")?
                .parse::<u32>()?,
        )
    } else {
        anyhow::bail!(USAGE);
    };

    let source = fs::read(path)?;
    let profile: Profile = serde_json::from_slice(&source)?;
    // SAFETY: geteuid has no arguments or writable memory.
    profile.validate(check.unwrap_or_else(|| unsafe { libc::geteuid() }))?;
    let endpoint = upstream::Endpoint::new(
        &profile.endpoint,
        &profile.model,
        &profile.voice,
        profile.asr_model.clone(),
        profile.system_prompt.clone(),
    )?;
    if check.is_some() {
        let checksum = hex_lower(digest(&SHA256, &source).as_ref());
        println!(
            "{}",
            json!({"config_sha256": checksum,
            "socket_path": profile.socket, "console_uid": profile.console_uid, "protocol": VERSION})
        );
        Ok(())
    } else {
        tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()?
            .block_on(run(profile, endpoint))
    }
}

fn hex_lower(bytes: &[u8]) -> String {
    use std::fmt::Write as _;
    let mut text = String::with_capacity(bytes.len() * 2);
    for byte in bytes {
        write!(text, "{byte:02x}").expect("writing to String cannot fail");
    }
    text
}

#[cfg(test)]
mod tests {
    use super::*;
    use tokio::io::AsyncWriteExt;

    #[tokio::test]
    async fn serve_rejects_legacy_onbrts01_protocol_version() {
        let (mut client, server) = UnixStream::pair().unwrap();
        let endpoint = upstream::Endpoint::new(
            "wss://example.invalid/realtime",
            "fixture-model",
            "alloy",
            None,
            None,
        )
        .unwrap();
        let supplier = Arc::new(
            upstream::Supplier::new(endpoint, "fixture-secret", Duration::from_millis(500))
                .unwrap(),
        );
        client.write_all(b"ONBRTS01").await.unwrap();
        let err = serve(server, supplier, Duration::from_millis(500))
            .await
            .expect_err("legacy ONBRTS01 handshake must be rejected by ONBRTS02 relay");
        assert!(
            err.to_string()
                .contains("Unsupported Realtime relay protocol version"),
            "unexpected error: {err:#}"
        );
    }
}
