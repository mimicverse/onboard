// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Strict `O_NOFOLLOW` credential loader for `onboard-realtime-relay`.
//!
//! Supports both owner-private (`0700`/`0600` owned by service `euid`) and real systemd
//! `LoadCredential=` tmpfs layouts (`root:root` read-only `0550`/`0440` + POSIX ACL under
//! `/run/credentials/`).

use std::{
    env, fs,
    io::Read,
    os::unix::fs::{MetadataExt, OpenOptionsExt},
    path::{Component, Path, PathBuf},
};

use anyhow::{Context, Result, ensure};

use crate::config::Profile;

/// Validates ownership and POSIX mode bits of either the credential directory or secret file.
///
/// - When owned by the service `euid`: requires strict owner-only permissions (`mode & 0o077 == 0`).
/// - When under systemd `/run/credentials/` and owned by `root` (`uid == 0`): allows systemd's
///   read-only `0550`/`0440` + POSIX ACL layout while strictly forbidding world access
///   (`mode & 0o007 == 0`) and any write bits (`mode & 0o222 == 0`).
pub fn validate_credential_metadata(
    is_systemd_cred_dir: bool,
    euid: u32,
    uid: u32,
    mode: u32,
    label: &str,
) -> Result<()> {
    if uid == euid {
        ensure!(
            mode & 0o077 == 0,
            "{label} owned by service UID must be private (mode & 0o077 == 0, got 0o{:o})",
            mode & 0o7777
        );
        return Ok(());
    }
    if uid == 0 && is_systemd_cred_dir {
        ensure!(
            (mode & 0o007) == 0 && (mode & 0o222) == 0,
            "{label} under /run/credentials/ owned by root must be non-world-accessible and read-only (got 0o{:o})",
            mode & 0o7777
        );
        return Ok(());
    }
    anyhow::bail!(
        "{label} must be owned by service UID {euid} (0700/0600) or root under /run/credentials/ (read-only, no world access); got uid={uid} mode=0o{:o}",
        mode & 0o7777
    );
}

fn is_systemd_credentials_path(path: &Path) -> bool {
    path.is_absolute()
        && path.starts_with(Path::new("/run/credentials"))
        && path
            .components()
            .all(|c| !matches!(c, Component::ParentDir | Component::CurDir))
}

pub fn load_private_credential(profile: &Profile, euid: u32) -> Result<String> {
    let cred_dir = PathBuf::from(
        env::var_os("CREDENTIALS_DIRECTORY")
            .context("realtime credential directory (CREDENTIALS_DIRECTORY) is missing")?,
    );
    ensure!(
        cred_dir.is_absolute(),
        "CREDENTIALS_DIRECTORY must be absolute"
    );
    let is_systemd = is_systemd_credentials_path(&cred_dir);
    let dir_meta = fs::symlink_metadata(&cred_dir).context("inspect CREDENTIALS_DIRECTORY")?;
    ensure!(
        dir_meta.is_dir(),
        "CREDENTIALS_DIRECTORY must be a real directory (not a symlink)"
    );
    validate_credential_metadata(
        is_systemd,
        euid,
        dir_meta.uid(),
        dir_meta.mode(),
        "CREDENTIALS_DIRECTORY",
    )?;
    let cred_name = profile
        .credential_name
        .as_deref()
        .unwrap_or("realtime-api-token");
    ensure!(
        !cred_name.is_empty() && !cred_name.contains('/') && cred_name != "." && cred_name != "..",
        "invalid realtime credential file name"
    );
    let secret_file = fs::OpenOptions::new()
        .read(true)
        .custom_flags(libc::O_NOFOLLOW)
        .open(cred_dir.join(cred_name))
        .context("open realtime credential file")?;
    let meta = secret_file.metadata()?;
    ensure!(
        meta.is_file(),
        "realtime credential must be a regular file (O_NOFOLLOW)"
    );
    validate_credential_metadata(
        is_systemd,
        euid,
        meta.uid(),
        meta.mode(),
        "realtime credential file",
    )?;
    let mut secret = String::new();
    secret_file.take(4097).read_to_string(&mut secret)?;
    let trimmed = secret.trim().to_owned();
    ensure!(
        !trimmed.is_empty() && trimmed.len() <= 4096,
        "realtime credential must be non-empty and at most 4096 bytes"
    );
    Ok(trimmed)
}
