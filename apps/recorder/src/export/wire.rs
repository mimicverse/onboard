// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use std::{
    fs::File,
    io::{self, Read, Write},
    os::unix::net::UnixStream,
    path::PathBuf,
    time::{Duration, Instant},
};

use anyhow::{Context, Result, ensure};
use serde::{Deserialize, Serialize};

use super::{Manifest, Scope, Shard};
use onboard_operator_client::unix_socket;

const MAX_FRAME: usize = 128 * 1024;
const VERSION: u8 = 1;

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Endpoint {
    pub socket: PathBuf,
    pub uid: u32,
}

#[derive(Serialize)]
#[serde(tag = "operation", rename_all = "snake_case")]
pub enum Request<'a> {
    Authorize {
        scope: &'a Scope,
        shard: &'a Shard,
    },
    Begin {
        manifest: &'a Manifest<'a>,
        manifest_sha256: &'a str,
    },
    Put {
        transfer: &'a str,
        manifest_sha256: &'a str,
        sha256: &'a str,
    },
    Complete {
        transfer: &'a str,
        manifest_sha256: &'a str,
    },
}

#[derive(Deserialize)]
#[serde(tag = "result", rename_all = "snake_case", deny_unknown_fields)]
pub enum Response {
    Decision {
        scope: Scope,
        shard: Shard,
        grant: Grant,
    },
    Active {
        transfer: String,
        manifest_sha256: String,
        present: Vec<String>,
        receipt: Option<Receipt>,
    },
    Ready {
        transfer: String,
        manifest_sha256: String,
        sha256: String,
    },
    Stored {
        transfer: String,
        manifest_sha256: String,
        sha256: String,
    },
    Complete {
        receipt: Receipt,
    },
}

#[derive(Deserialize)]
#[serde(tag = "decision", rename_all = "snake_case", deny_unknown_fields)]
pub enum Grant {
    Allow { personal_data: bool },
    Deny,
    Unavailable,
}

#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Receipt {
    pub transfer: String,
    pub manifest_sha256: String,
    pub(super) scope: Scope,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Envelope {
    version: u8,
    response: Response,
}

pub struct Connection {
    socket: UnixStream,
    deadline: Instant,
}

impl Endpoint {
    pub fn request(&self, timeout: Duration, request: Request<'_>) -> Result<Response> {
        self.open(timeout, request)?.response()
    }

    pub fn open(&self, timeout: Duration, request: Request<'_>) -> Result<Connection> {
        ensure!(
            self.socket.is_absolute() && self.uid != u32::MAX,
            "Invalid export endpoint"
        );
        let deadline = Instant::now()
            .checked_add(timeout)
            .context("Invalid export deadline")?;
        let bytes =
            serde_json::to_vec(&serde_json::json!({"version": VERSION, "request": request}))?;
        ensure!(
            bytes.len() <= MAX_FRAME,
            "Export protocol request is too large"
        );
        let socket = unix_socket::connect(&self.socket)
            .with_context(|| format!("Connect to {}", self.socket.display()))?;
        ensure!(
            unix_socket::peer_uid(&socket)? == self.uid,
            "Unexpected export peer UID"
        );
        socket.set_nonblocking(false)?;
        let mut connection = Connection { socket, deadline };
        connection.write(&(bytes.len() as u32).to_le_bytes())?;
        connection.write(&bytes)?;
        Ok(connection)
    }
}

impl Connection {
    pub fn response(&mut self) -> Result<Response> {
        let mut length = [0; 4];
        self.read(&mut length)?;
        let length = u32::from_le_bytes(length) as usize;
        ensure!(
            (1..=MAX_FRAME).contains(&length),
            "Invalid export protocol frame length"
        );
        let mut frame = vec![0; length];
        self.read(&mut frame)?;
        let reply: Envelope = serde_json::from_slice(&frame)?;
        ensure!(
            reply.version == VERSION,
            "Unsupported export protocol version"
        );
        Ok(reply.response)
    }

    pub fn send_file(&mut self, file: &mut File, mut length: u64) -> Result<()> {
        let mut buffer = [0; 64 * 1024];
        while length > 0 {
            let count = length.min(buffer.len() as u64) as usize;
            file.read_exact(&mut buffer[..count])?;
            self.write(&buffer[..count])?;
            length -= count as u64;
        }
        Ok(())
    }

    fn read(&mut self, mut bytes: &mut [u8]) -> Result<()> {
        while !bytes.is_empty() {
            self.socket
                .set_read_timeout(Some(remaining(self.deadline)?))?;
            match self.socket.read(bytes) {
                Ok(0) => return Err(io::Error::from(io::ErrorKind::UnexpectedEof).into()),
                Ok(count) => bytes = &mut bytes[count..],
                Err(error) if error.kind() == io::ErrorKind::Interrupted => {}
                Err(error) => return Err(error.into()),
            }
        }
        Ok(())
    }

    fn write(&mut self, mut bytes: &[u8]) -> Result<()> {
        while !bytes.is_empty() {
            self.socket
                .set_write_timeout(Some(remaining(self.deadline)?))?;
            match self.socket.write(bytes) {
                Ok(0) => return Err(io::Error::from(io::ErrorKind::WriteZero).into()),
                Ok(count) => bytes = &bytes[count..],
                Err(error) if error.kind() == io::ErrorKind::Interrupted => {}
                Err(error) => return Err(error.into()),
            }
        }
        Ok(())
    }
}

fn remaining(deadline: Instant) -> io::Result<Duration> {
    deadline
        .checked_duration_since(Instant::now())
        .filter(|duration| !duration.is_zero())
        .ok_or_else(|| io::ErrorKind::TimedOut.into())
}
