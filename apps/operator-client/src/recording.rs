// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use std::{
    os::unix::net::UnixStream,
    path::Path,
    time::{Duration, Instant},
};

use anyhow::{Context, Result, ensure};
use onboard_robot_control_sdk::JointWaypoint;
use serde::{Deserialize, Serialize, de::DeserializeOwned};
use serde_json::Value;

use crate::unix_socket;

const VERSION: &[u8; 8] = b"ONBREC01";
const REQUEST_LIMIT: usize = 4096;
pub const RESPONSE_LIMIT: usize = 2 * 1024 * 1024;

#[derive(Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub enum Request {
    Quiesce {
        id: Option<u64>,
        finish: Option<Finish>,
    },
    Start {
        id: u64,
    },
    Stop {
        id: u64,
    },
    StopTeaching {
        id: u64,
        binding: String,
        grant: u64,
    },
    Inspect {
        id: u64,
    },
    Waypoints {
        id: u64,
        binding: String,
        grant: u64,
    },
}

#[derive(Clone, Debug, Deserialize, Eq, PartialEq, Serialize)]
#[serde(deny_unknown_fields)]
pub enum Finish {
    Recording,
    Teaching { binding: String, grant: u64 },
}

#[derive(Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub enum Quiescence {
    Waiting { id: u64 },
    Drained { id: Option<u64> },
    Incomplete { id: u64, reason: String },
}

#[derive(Deserialize, Serialize)]
pub enum Response<W = Vec<JointWaypoint>> {
    Recording,
    Quiescence(Quiescence),
    AwaitingTeachingEnd,
    Stopping,
    Archived(Value),
    Waypoints(W),
    Absent,
    Failed,
    Busy,
    Rejected(String),
}

pub fn call(socket: &Path, timeout: Duration, request: &Request) -> Result<Response> {
    ensure!(
        !matches!(request, Request::Quiesce { .. }),
        "Recorder quiesce requires the expected peer identity"
    );
    exchange(socket, timeout, request, None)
}

pub fn quiesce(
    socket: &Path,
    timeout: Duration,
    pid: u32,
    uid: u32,
    id: Option<u64>,
    finish: Option<Finish>,
) -> Result<Response> {
    exchange(
        socket,
        timeout,
        &Request::Quiesce { id, finish },
        Some((pid, uid)),
    )
}

fn exchange(
    socket: &Path,
    timeout: Duration,
    request: &Request,
    expected_peer: Option<(u32, u32)>,
) -> Result<Response> {
    let deadline = Instant::now()
        .checked_add(timeout)
        .context("Recorder timeout out of range")?;
    let mut stream = unix_socket::connect(socket).context("Connect to Recorder")?;
    if let Some(expected_peer) = expected_peer {
        let peer =
            unix_socket::peer_credentials(&stream).context("Read Recorder peer credentials")?;
        ensure!(
            (peer.pid as u32, peer.uid) == expected_peer,
            "Recorder control socket belongs to a different process or UID"
        );
    }
    write_packet(&mut stream, deadline, request, REQUEST_LIMIT)?;
    read_packet(&mut stream, deadline, RESPONSE_LIMIT)
}

pub fn read_request(stream: &mut UnixStream, deadline: Instant) -> Result<Request> {
    read_packet(stream, deadline, REQUEST_LIMIT)
}

pub fn write_response<W: Serialize>(
    stream: &mut UnixStream,
    deadline: Instant,
    response: &Response<W>,
) -> Result<()> {
    write_packet(stream, deadline, response, RESPONSE_LIMIT)
}

fn read_packet<T: DeserializeOwned>(
    stream: &mut UnixStream,
    deadline: Instant,
    limit: usize,
) -> Result<T> {
    let mut header = [0_u8; 12];
    unix_socket::read_until(stream, deadline, &mut header)?;
    ensure!(
        &header[..8] == VERSION,
        "Unsupported Recorder control protocol"
    );
    let length = u32::from_be_bytes(header[8..].try_into()?) as usize;
    ensure!(
        (1..=limit).contains(&length),
        "Invalid Recorder control message size"
    );
    let mut bytes = vec![0; length];
    unix_socket::read_until(stream, deadline, &mut bytes)?;
    serde_json::from_slice(&bytes).context("Read Recorder control message")
}

fn write_packet<T: Serialize>(
    stream: &mut UnixStream,
    deadline: Instant,
    value: &T,
    limit: usize,
) -> Result<()> {
    let bytes = serde_json::to_vec(value)?;
    ensure!(
        bytes.len() <= limit,
        "Recorder control message exceeds the byte limit"
    );
    let length = u32::try_from(bytes.len())?.to_be_bytes();
    for part in [VERSION.as_slice(), &length, &bytes] {
        unix_socket::write_until(stream, deadline, part)?;
    }
    Ok(())
}
