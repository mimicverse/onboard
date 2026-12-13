// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Direct Unix-socket client for `onboard-board-monitor`.

use std::{path::Path, time::Instant};

use anyhow::{Context, Result, ensure};
use serde_json::Value;

use crate::{audio::read_json_line, unix_socket};

pub fn sample(socket_path: &Path, deadline: Instant) -> Result<Value> {
    ensure!(
        socket_path.is_absolute(),
        "Board monitor socket path must be absolute"
    );
    let mut socket = unix_socket::connect(socket_path).context("Connect to board monitor")?;
    unix_socket::write_until(&mut socket, deadline, b"sample\n")?;
    read_json_line(&mut socket, deadline)
}
