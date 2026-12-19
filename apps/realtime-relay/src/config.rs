// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Profile configuration and strict validation for `onboard-realtime-relay`.

use std::{fs, path::PathBuf};

use anyhow::{Context, Result, bail, ensure};
use onboard_hardware_sdk::transport::is_forbidden_unix_socket_path;
use serde::Deserialize;
use tokio_tungstenite::tungstenite::http::Uri;

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Profile {
    pub version: u8,
    pub socket: PathBuf,
    #[serde(default)]
    pub console_uid: Option<u32>,
    #[serde(default)]
    pub console_user: Option<String>,
    pub endpoint: String,
    #[serde(default)]
    pub credential_name: Option<String>,
    pub io_timeout_ms: u64,
    #[serde(default = "default_max_connections")]
    pub max_connections: usize,
}

fn default_max_connections() -> usize {
    8
}

/// Resolves an OS username from POSIX `/etc/passwd`-formatted text (zero-unsafe, fail-closed).
pub fn resolve_os_user_uid_from_passwd_str(passwd_content: &str, username: &str) -> Result<u32> {
    ensure!(
        !username.is_empty()
            && username == username.trim()
            && !username
                .bytes()
                .any(|b| b == b':' || b == b'\0' || b.is_ascii_whitespace()),
        "invalid console_user '{username}'"
    );
    for line in passwd_content.lines() {
        let trimmed = line.trim();
        if trimmed.is_empty() || trimmed.starts_with('#') {
            continue;
        }
        let mut fields = trimmed.split(':');
        if fields.next() != Some(username) {
            continue;
        }
        let _passwd = fields.next();
        let uid_str = fields
            .next()
            .with_context(|| format!("malformed /etc/passwd entry for user '{username}'"))?;
        let uid: u32 = uid_str
            .parse()
            .with_context(|| format!("malformed UID '{uid_str}' for user '{username}'"))?;
        ensure!(
            uid != u32::MAX,
            "resolved console_user '{username}' UID must not be u32::MAX"
        );
        return Ok(uid);
    }
    bail!("OS user '{username}' not found in /etc/passwd")
}

fn resolve_os_user_uid(username: &str) -> Result<u32> {
    let content = fs::read_to_string("/etc/passwd").context("read /etc/passwd")?;
    resolve_os_user_uid_from_passwd_str(&content, username)
}

impl Profile {
    /// Resolves the authorized `robot-app` peer UID from `console_uid` XOR `console_user`.
    pub fn resolve_console_uid(&self) -> Result<u32> {
        match (self.console_uid, self.console_user.as_deref()) {
            (Some(_), Some(_)) => {
                bail!("realtime relay console_uid and console_user are mutually exclusive")
            }
            (None, None) => {
                bail!("realtime relay requires either console_uid or console_user")
            }
            (Some(u32::MAX), None) => {
                bail!("realtime relay console_uid must be a valid Unix UID")
            }
            (Some(uid), None) => Ok(uid),
            (None, Some(user)) => resolve_os_user_uid(user),
        }
    }

    pub fn validate(&self, service_uid: u32) -> Result<()> {
        self.validate_with_options(service_uid, false).map(|_| ())
    }

    /// Validates all profile fields and resolves `console_uid`. When `enforce_distinct_uid` is
    /// `true` (enforced on real hardware systemd via `--enforce-distinct-uid`), rejects
    /// `console_uid == service_uid` fail-closed to guarantee privilege separation.
    pub fn validate_with_options(
        &self,
        service_uid: u32,
        enforce_distinct_uid: bool,
    ) -> Result<u32> {
        let sock_bytes = self.socket.as_os_str().as_encoded_bytes();
        let sock_lossy = self.socket.to_string_lossy();
        ensure!(
            self.version == 1,
            "realtime relay profile version must be 1"
        );
        ensure!(
            self.socket.is_absolute(),
            "realtime relay socket path must be absolute"
        );
        ensure!(
            !is_forbidden_unix_socket_path(&sock_lossy),
            "realtime relay socket path is in a forbidden directory"
        );
        ensure!(
            sock_bytes.len() < 108,
            "realtime relay socket path exceeds 107-byte Unix socket limit"
        );
        ensure!(
            !sock_bytes.contains(&0),
            "realtime relay socket path must not contain NUL bytes"
        );
        let console_uid = self.resolve_console_uid()?;
        ensure!(
            (1..=32).contains(&self.max_connections),
            "realtime relay max_connections must be between 1 and 32"
        );
        ensure!(
            (1..=60_000).contains(&self.io_timeout_ms),
            "realtime relay io_timeout_ms must be between 1 and 60000 ms"
        );
        ensure!(
            service_uid != u32::MAX,
            "realtime relay requires a valid service UID"
        );
        if enforce_distinct_uid {
            ensure!(
                console_uid != service_uid,
                "realtime relay console_uid ({console_uid}) must differ from service UID ({service_uid}) when --enforce-distinct-uid is active"
            );
        }
        let uri: Uri = self.endpoint.parse().context("parse WSS endpoint URI")?;
        ensure!(
            uri.scheme_str() == Some("wss") && uri.host().is_some(),
            "realtime relay endpoint must be a valid wss:// URI"
        );
        Ok(console_uid)
    }
}
