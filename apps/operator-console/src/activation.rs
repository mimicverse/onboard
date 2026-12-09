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

pub(super) fn serve(listener: UnixListener, task: &TaskHttp<'_>, timeout: Duration) -> Result<()> {
    let motion = task.motion.as_ref().map(MotionActions::projection);
    for connection in listener.incoming() {
        let mut connection = connection.context("accept Console activation readiness")?;
        connection.set_write_timeout(Some(timeout))?;
        let response = json!({
            "motion": motion,
            "task": preflight(task, timeout),
        });
        let _ = serde_json::to_writer(&mut connection, &response);
    }
    Ok(())
}

fn preflight(task: &TaskHttp<'_>, timeout: Duration) -> Value {
    let Some(endpoint) = task.endpoint else {
        return json!({"state": "unreachable"});
    };
    let Ok(client) = Client::new(endpoint, timeout) else {
        return json!({"state": "unreachable"});
    };
    match client.preflight(0) {
        Ok(report) => match (report.window, report.release) {
            (Some(window), Some(release)) if release.sha256.len() == 32 => {
                let sha256: String = release
                    .sha256
                    .iter()
                    .map(|byte| format!("{byte:02x}"))
                    .collect();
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
