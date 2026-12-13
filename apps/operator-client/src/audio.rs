// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Direct Unix-socket client for `onboard-audio-provider` (zero PulseAudio / zero `libasound`).

use std::{
    io::{self, Read},
    os::{fd::AsFd, unix::net::UnixStream},
    path::Path,
    time::Instant,
};

use anyhow::{Context, Result, bail, ensure};
use serde_json::Value;

use crate::unix_socket;

const MAX_JSON_LINE: usize = 64 * 1024;
const MAX_CAPTURE_CHUNK: usize = 256 * 1024;
pub const MAX_PLAYBACK_BYTES: usize = 32 * 1024 * 1024;

pub struct CaptureHeader {
    pub rate_hz: u32,
    pub channels: u16,
}

pub struct CaptureChunk {
    pub peak: f32,
    pub rms: f32,
    pub pcm: Vec<u8>,
}

pub struct CaptureStream {
    socket: UnixStream,
    pub header: CaptureHeader,
}

pub fn status(socket_path: &Path, deadline: Instant) -> Result<Value> {
    let mut socket = connect(socket_path)?;
    unix_socket::write_until(&mut socket, deadline, b"status\n")?;
    read_json_line(&mut socket, deadline)
}

pub fn stop(socket_path: &Path, deadline: Instant) -> Result<Value> {
    let mut socket = connect(socket_path)?;
    unix_socket::write_until(&mut socket, deadline, b"stop\n")?;
    read_json_line(&mut socket, deadline)
}

pub fn play(
    socket_path: &Path,
    pcm_s16le: &[u8],
    rate_hz: u32,
    channels: u16,
    deadline: Instant,
) -> Result<Value> {
    ensure!(
        !pcm_s16le.is_empty() && pcm_s16le.len() <= MAX_PLAYBACK_BYTES,
        "Audio playback payload exceeds bounds"
    );
    ensure!(rate_hz > 0 && channels > 0, "Invalid audio playback format");
    let mut socket = connect(socket_path)?;
    let cmd = format!("play {} {} {}\n", pcm_s16le.len(), rate_hz, channels);
    unix_socket::write_until(&mut socket, deadline, cmd.as_bytes())?;
    unix_socket::write_until(&mut socket, deadline, pcm_s16le)?;
    read_json_line(&mut socket, deadline)
}

pub fn open_capture(socket_path: &Path, deadline: Instant) -> Result<CaptureStream> {
    let mut socket = connect(socket_path)?;
    unix_socket::write_until(&mut socket, deadline, b"capture_stream\n")?;
    let reply = read_json_line(&mut socket, deadline)?;
    if reply.get("ok").and_then(Value::as_bool) != Some(true) {
        let msg = reply
            .get("error")
            .and_then(Value::as_str)
            .unwrap_or("Audio capture unavailable");
        bail!("{msg}");
    }
    let rate_hz = reply
        .get("rate_hz")
        .and_then(Value::as_u64)
        .and_then(|v| u32::try_from(v).ok())
        .filter(|&v| v > 0)
        .context("Missing capture rate_hz")?;
    let channels = reply
        .get("channels")
        .and_then(Value::as_u64)
        .and_then(|v| u16::try_from(v).ok())
        .filter(|&v| v > 0)
        .context("Missing capture channels")?;
    Ok(CaptureStream {
        socket,
        header: CaptureHeader { rate_hz, channels },
    })
}

impl CaptureStream {
    pub fn read_chunk(&mut self, deadline: Instant) -> Result<CaptureChunk> {
        let mut hdr = [0u8; 12];
        unix_socket::read_until(&mut self.socket, deadline, &mut hdr)?;
        let len = u32::from_le_bytes([hdr[0], hdr[1], hdr[2], hdr[3]]) as usize;
        ensure!(
            len > 0 && len <= MAX_CAPTURE_CHUNK && len.is_multiple_of(2),
            "Invalid audio capture chunk size"
        );
        let peak = f32::from_le_bytes([hdr[4], hdr[5], hdr[6], hdr[7]]);
        let rms = f32::from_le_bytes([hdr[8], hdr[9], hdr[10], hdr[11]]);
        let mut pcm = vec![0u8; len];
        unix_socket::read_until(&mut self.socket, deadline, &mut pcm)?;
        Ok(CaptureChunk { peak, rms, pcm })
    }
}

fn connect(path: &Path) -> Result<UnixStream> {
    ensure!(path.is_absolute(), "Audio socket path must be absolute");
    unix_socket::connect(path).context("Connect to audio provider")
}

pub(crate) fn read_json_line(socket: &mut UnixStream, deadline: Instant) -> Result<Value> {
    let mut buf = Vec::with_capacity(256);
    let mut byte = [0u8; 1];
    while buf.len() < MAX_JSON_LINE {
        let timeout = unix_socket::remaining_ms(Some(deadline), "Provider response timed out")?;
        match socket.read(&mut byte) {
            Ok(0) => bail!("Provider closed before response"),
            Ok(_) => {
                if byte[0] == b'\n' {
                    return serde_json::from_slice(&buf).context("Parse provider JSON response");
                }
                buf.push(byte[0]);
            }
            Err(error) if error.kind() == io::ErrorKind::Interrupted => {}
            Err(error) if error.kind() == io::ErrorKind::WouldBlock => {
                unix_socket::poll_stream(socket.as_fd(), libc::POLLIN, None, timeout)?;
            }
            Err(error) => return Err(error.into()),
        }
    }
    bail!("Provider JSON response exceeds limit")
}
