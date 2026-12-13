// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use std::{
    env, fs,
    os::unix::{
        fs::{MetadataExt, PermissionsExt},
        net::UnixListener,
    },
    path::Path,
    time::Duration,
};

use anyhow::{Context, Result, ensure};
use onboard_task_api::{
    client::{Client, ClientError},
    wire::FailureCode,
};
use serde_json::{Value, json};

use crate::{routes::TaskHttp, task_actions::MotionActions};

pub(super) fn bind(path: &Path) -> Result<UnixListener> {
    let runtime =
        env::var_os("RUNTIME_DIRECTORY").context("Console management requires RuntimeDirectory")?;
    let parent = path
        .parent()
        .context("Console management socket requires a parent")?;
    ensure!(
        parent == Path::new(&runtime) && parent.canonicalize()? == parent,
        "Console management socket must be in its managed RuntimeDirectory"
    );
    let directory = fs::metadata(parent)?;
    // SAFETY: geteuid has no arguments and does not access process memory.
    let uid = unsafe { libc::geteuid() };
    ensure!(
        directory.is_dir() && directory.uid() == uid && directory.mode() & 0o077 == 0,
        "Console RuntimeDirectory must be private to the service"
    );
    let listener = UnixListener::bind(path).context("bind Console management socket")?;
    fs::set_permissions(path, fs::Permissions::from_mode(0o600))?;
    Ok(listener)
}

pub(super) fn serve(listener: UnixListener, task: &TaskHttp, timeout: Duration) {
    let motion = task.motion.as_deref().map(MotionActions::projection);
    for connection in listener.incoming() {
        let mut connection = match connection {
            Ok(connection) => connection,
            Err(error) => {
                if matches!(error.raw_os_error(), Some(libc::EBADF | libc::EINVAL)) {
                    eprintln!("Console activation readiness listener closed: {error}");
                    break;
                }
                if !matches!(
                    error.kind(),
                    std::io::ErrorKind::Interrupted | std::io::ErrorKind::ConnectionAborted
                ) {
                    eprintln!("Console activation readiness accept: {error}");
                    std::thread::sleep(Duration::from_millis(50));
                }
                continue;
            }
        };
        if let Err(error) = connection.set_write_timeout(Some(timeout)) {
            if !matches!(
                error.kind(),
                std::io::ErrorKind::BrokenPipe | std::io::ErrorKind::ConnectionReset
            ) {
                eprintln!("Console activation readiness timeout: {error}");
            }
            continue;
        }
        let response = json!({
            "motion": motion,
            "task": preflight(task, timeout),
        });
        let _ = serde_json::to_writer(&mut connection, &response);
    }
}

fn preflight(task: &TaskHttp, timeout: Duration) -> Value {
    let Some(endpoint) = task.endpoint.as_deref() else {
        return json!({"state": "unreachable"});
    };
    let Ok(client) = Client::new(endpoint, timeout) else {
        return json!({"state": "unreachable"});
    };
    match client.preflight(0) {
        Ok(report) => match (report.window, report.release) {
            (Some(window), Some(release)) if release.sha256.len() == 32 => {
                let sha256 = onboard_operator_client::hex_lower(&release.sha256);
                json!({
                    "state": "open",
                    "generation": window.generation,
                    "clock_epoch": window.clock_epoch,
                    "release_sha256": sha256,
                })
            }
            _ => json!({"state": "unreachable"}),
        },
        Err(ClientError::Rejected(failure)) if failure.code() == FailureCode::Unavailable => {
            json!({"state": "admission-unavailable"})
        }
        Err(_) => json!({"state": "unreachable"}),
    }
}
