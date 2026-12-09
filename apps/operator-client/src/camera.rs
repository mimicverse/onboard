// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use std::{
    io::{self, Read, Write},
    os::{
        fd::{AsRawFd, BorrowedFd},
        unix::net::UnixStream,
    },
    path::{Path, PathBuf},
    time::{Duration, Instant},
};

use anyhow::{Context, Result, bail, ensure};
use onboard_hardware_sdk::provider::{MAX_IDENTITY_BYTES, STREAM_PREFIX_BYTES, camera as wire};

use crate::{ObservationEnd, unix_socket};

pub const NV12: &str = "NV12";

#[derive(Clone, Copy)]
pub enum Format {
    Nv12,
    Mjpeg,
}

pub struct Config {
    socket: PathBuf,
    stream: String,
    sensor: String,
    format: Format,
    max_frame: usize,
    timeout: Duration,
}

impl Config {
    pub fn new(
        socket: &Path,
        stream: &str,
        sensor: &str,
        max_frame: usize,
        timeout: Duration,
    ) -> Result<Self> {
        Self::with_format(socket, stream, sensor, Format::Nv12, max_frame, timeout)
    }

    pub fn tactile(
        socket: &Path,
        stream: &str,
        side: &str,
        max_frame: usize,
        timeout: Duration,
    ) -> Result<Self> {
        ensure!(
            matches!(side, "left" | "right"),
            "Invalid tactile camera side"
        );
        Self::with_format(socket, stream, side, Format::Mjpeg, max_frame, timeout)
    }

    fn with_format(
        socket: &Path,
        stream: &str,
        sensor: &str,
        format: Format,
        max_frame: usize,
        timeout: Duration,
    ) -> Result<Self> {
        ensure!(socket.is_absolute(), "Camera socket path must be absolute");
        ensure!(
            !stream.is_empty() && stream.len() <= MAX_IDENTITY_BYTES && !sensor.is_empty(),
            "Expected camera stream and sensor must be provided"
        );
        ensure!(
            max_frame > 0 && u32::try_from(max_frame).is_ok(),
            "Invalid camera frame limit"
        );
        ensure!(!timeout.is_zero(), "Camera I/O timeout must be positive");
        Ok(Self {
            socket: socket.into(),
            stream: stream.into(),
            sensor: sensor.into(),
            format,
            max_frame,
            timeout,
        })
    }

    pub fn subscribe<'a>(&self, stop: Option<BorrowedFd<'a>>) -> Result<Subscription<'a>> {
        let deadline = Instant::now()
            .checked_add(self.timeout)
            .context("Camera timeout out of range")?;
        let mut socket =
            unix_socket::connect(&self.socket).context("Connect to camera provider")?;
        socket
            .write_all(wire::VERSION)
            .context("Request camera subscription")?;
        let mut input = Input { socket, stop };
        let mut response = [0; STREAM_PREFIX_BYTES];
        input.start(&mut response, deadline)?;
        let size = wire::header_len(&response)?;
        let mut header = [0; wire::MAX_HEADER_BYTES];
        input.start(&mut header[..size], deadline)?;
        let (binding, minimum) = binding(wire::Header::decode(&header[..size])?, self)?;
        Ok(Subscription {
            input,
            binding,
            minimum,
            maximum: self.max_frame,
        })
    }
}

pub struct Binding {
    pub format: Format,
    pub width: u32,
    pub height: u32,
    pub stride: u32,
    pub interval: (u32, u32),
    pub boot: String,
    pub namespace: u64,
    pub mapping_error: u64,
    pub stream: String,
    pub sensor: String,
    pub binding_id: String,
}

pub struct Frame {
    pub pixels: Vec<u8>,
    pub sequence: u32,
    pub skipped: Option<u32>,
    pub timestamp: u64,
    pub flags: u32,
    pub received: u64,
}

pub enum ReadFrame {
    Frame(Frame),
    End(ObservationEnd),
}

pub struct Subscription<'a> {
    input: Input<'a>,
    pub binding: Binding,
    minimum: usize,
    maximum: usize,
}

impl Subscription<'_> {
    pub fn read(&mut self, deadline: Option<Instant>) -> Result<ReadFrame> {
        let mut frame = [0; wire::FRAME_HEADER_BYTES];
        if let InputRead::End(reason) = self.input.read(&mut frame, deadline)? {
            return Ok(ReadFrame::End(reason));
        }
        let frame = wire::FrameHeader::decode(&frame, self.maximum)?;
        let count = frame.payload_len as usize;
        frame_bounds(count, self.minimum, self.maximum)?;
        let mut pixels = Vec::new();
        pixels.try_reserve_exact(count)?;
        pixels.resize(count, 0);
        if let InputRead::End(reason) = self.input.read(&mut pixels, deadline)? {
            return Ok(ReadFrame::End(match reason {
                ObservationEnd::SourceClosed => ObservationEnd::SourceIncomplete,
                reason => reason,
            }));
        }
        Ok(ReadFrame::Frame(Frame {
            pixels,
            sequence: frame.sequence,
            skipped: frame.skipped,
            timestamp: frame.driver_timestamp_ns,
            flags: frame.driver_timestamp_flags,
            received: frame.received_ns,
        }))
    }
}

pub fn minimum_frame_bytes(fourcc: &[u8], width: u32, height: u32, stride: u32) -> Result<usize> {
    ensure!(fourcc == NV12.as_bytes(), "Unsupported camera pixel format");
    Ok(wire::nv12_minimum_bytes(width, height, stride)? as usize)
}

pub fn frame_bounds(count: usize, minimum: usize, maximum: usize) -> Result<()> {
    ensure!(
        (minimum..=maximum).contains(&count),
        "Camera payload is outside the negotiated bounds"
    );
    Ok(())
}

pub fn clock_domain(boot: &str, namespace: u64) -> Result<()> {
    ensure!(
        !boot.is_empty() && namespace != 0,
        "Camera time domain is missing"
    );
    Ok(())
}

fn binding(header: wire::Header<'_>, config: &Config) -> Result<(Binding, usize)> {
    let min_frame = match config.format {
        Format::Nv12 => {
            minimum_frame_bytes(&header.fourcc, header.width, header.height, header.stride)?
        }
        Format::Mjpeg => {
            ensure!(
                &header.fourcc == b"MJPG",
                "Unsupported tactile camera pixel format"
            );
            ensure!(
                header.width > 0 && header.height > 0,
                "Invalid negotiated MJPEG dimensions"
            );
            1
        }
    };
    ensure!(
        min_frame <= config.max_frame,
        "Camera layout exceeds the configured frame limit"
    );
    ensure!(
        header.stream == config.stream && header.source == config.sensor,
        "Camera binding does not match the configured stream and sensor"
    );

    Ok((
        Binding {
            format: config.format,
            width: header.width,
            height: header.height,
            stride: header.stride,
            interval: header.interval.map_or((0, 0), |interval| {
                (interval.numerator, interval.denominator)
            }),
            boot: header.binding.boot_id.to_owned(),
            namespace: header.binding.time_namespace,
            mapping_error: header.binding.clock_error_ns,
            stream: header.stream.to_owned(),
            sensor: header.source.to_owned(),
            binding_id: header
                .binding
                .id
                .iter()
                .map(|byte| format!("{byte:02x}"))
                .collect(),
        },
        min_frame,
    ))
}

struct Input<'a> {
    socket: UnixStream,
    stop: Option<BorrowedFd<'a>>,
}

enum InputRead {
    Complete,
    End(ObservationEnd),
}

impl Input<'_> {
    fn start(&mut self, bytes: &mut [u8], deadline: Instant) -> Result<()> {
        match self.read(bytes, Some(deadline))? {
            InputRead::Complete => Ok(()),
            InputRead::End(reason) => {
                bail!(
                    "Camera subscription ended before the stream header: {}",
                    reason.as_str()
                )
            }
        }
    }

    fn read(&mut self, buffer: &mut [u8], deadline: Option<Instant>) -> Result<InputRead> {
        let mut count = 0;
        while count < buffer.len() {
            let timeout = match deadline {
                Some(deadline) => {
                    let remaining = deadline.saturating_duration_since(Instant::now());
                    ensure!(!remaining.is_zero(), "Camera read timed out");
                    i32::try_from(remaining.as_millis().max(1)).unwrap_or(i32::MAX)
                }
                None => -1,
            };
            let mut descriptors = [
                self.socket.as_raw_fd(),
                self.stop.map_or(-1, |fd| fd.as_raw_fd()),
            ]
            .map(|fd| libc::pollfd {
                fd,
                events: libc::POLLIN,
                revents: 0,
            });
            // SAFETY: poll borrows this initialized array for the call.
            let ready =
                unsafe { libc::poll(descriptors.as_mut_ptr(), descriptors.len() as _, timeout) };
            if ready == 0 {
                continue;
            }
            if ready < 0 {
                let error = io::Error::last_os_error();
                if error.kind() == io::ErrorKind::Interrupted {
                    continue;
                }
                return Err(error.into());
            }
            if descriptors[1].revents != 0 {
                return Ok(InputRead::End(ObservationEnd::RecorderStopped));
            }
            match self.socket.read(&mut buffer[count..]) {
                Ok(0) => break,
                Ok(read) => count += read,
                Err(error)
                    if matches!(
                        error.kind(),
                        io::ErrorKind::Interrupted | io::ErrorKind::WouldBlock
                    ) => {}
                Err(error) if error.kind() == io::ErrorKind::ConnectionReset => break,
                Err(error) => return Err(error.into()),
            }
        }
        Ok(if count == buffer.len() {
            InputRead::Complete
        } else if count == 0 {
            InputRead::End(ObservationEnd::SourceClosed)
        } else {
            InputRead::End(ObservationEnd::SourceIncomplete)
        })
    }
}
