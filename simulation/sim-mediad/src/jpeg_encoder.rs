// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Persistent streaming `/usr/bin/ffmpeg` RGB24 -> MJPEG encoder.
//!
//! Maintains ONE long-lived `ffmpeg` child process across frames (zero per-frame fork/exec),
//! enforcing bounded `poll(2)` deadlines on stdin/stdout pipe I/O (`FFMPEG_IO_DEADLINE`) so a
//! stalled child is killed and respawned cleanly, while oversized-frame rejections stay stream-
//! synchronized without needlessly respawning `ffmpeg`.

use std::{
    io::{self, BufRead, BufReader, Read, Write},
    os::fd::AsFd,
    path::Path,
    process::{Child, ChildStdin, ChildStdout, Command, Stdio},
    time::{Duration, Instant},
};

use anyhow::{Context, Result, anyhow, bail, ensure};
use onboard_hardware_sdk::hal_media::MAX_MEDIA_PAYLOAD_BYTES;
use onboard_sim_mujoco::poll_fd_deadline;

pub const DEFAULT_JPEG_QUALITY: u8 = 85;
const DEFAULT_FFMPEG_MJPEG_QSCALE: u8 = 4;
const SYSTEM_FFMPEG_BIN: &str = "/usr/bin/ffmpeg";
const MAX_JPEG_FRAME_BYTES: usize = MAX_MEDIA_PAYLOAD_BYTES as usize;
const FFMPEG_IO_DEADLINE: Duration = Duration::from_secs(2);
const PIPE_WRITE_CHUNK_BYTES: usize = 4096;

/// Convert a 1..=100 quality value into `ffmpeg` MJPEG `-q:v` (2..=31, lower is better).
pub fn jpeg_quality_to_qscale(quality: u8) -> u8 {
    let q = quality.clamp(1, 100);
    if q == DEFAULT_JPEG_QUALITY {
        return DEFAULT_FFMPEG_MJPEG_QSCALE;
    }
    let scaled = (31.0 - (f64::from(q) / 100.0) * 29.0).round() as i32;
    scaled.clamp(2, 31) as u8
}

/// Distinguishes pipe/timeout/exit failures (respawn warranted) from clean oversized frames.
enum EncodeFailure {
    Oversized { bytes: usize, max_bytes: usize },
    Pipe(anyhow::Error),
}

struct DeadlineStdout {
    inner: ChildStdout,
    deadline: Instant,
}

impl Read for DeadlineStdout {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        let ready = poll_fd_deadline(self.inner.as_fd(), false, self.deadline)?;
        if !ready {
            return Err(io::Error::new(
                io::ErrorKind::TimedOut,
                "timed out waiting for ffmpeg stdout",
            ));
        }
        loop {
            match self.inner.read(buf) {
                Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
                other => return other,
            }
        }
    }
}

fn write_all_with_deadline(stdin: &mut ChildStdin, data: &[u8], deadline: Instant) -> Result<()> {
    let mut offset = 0usize;
    while offset < data.len() {
        let ready = poll_fd_deadline(stdin.as_fd(), true, deadline)
            .context("poll ffmpeg stdin for write")?;
        ensure!(ready, "timed out writing RGB24 frame to ffmpeg stdin");
        let end = (offset + PIPE_WRITE_CHUNK_BYTES).min(data.len());
        match stdin.write(&data[offset..end]) {
            Ok(0) => bail!("unexpected zero-byte write to ffmpeg stdin"),
            Ok(n) => offset += n,
            Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
            Err(e) => return Err(e).context("write RGB24 frame to ffmpeg stdin"),
        }
    }
    stdin.flush().context("flush ffmpeg stdin")
}

struct RunningFfmpeg {
    child: Child,
    stdin: ChildStdin,
    stdout: BufReader<DeadlineStdout>,
    width: u16,
    height: u16,
    qscale: u8,
}

impl RunningFfmpeg {
    fn spawn(width: u16, height: u16, qscale: u8) -> Result<Self> {
        let bin = if Path::new(SYSTEM_FFMPEG_BIN).is_file() {
            SYSTEM_FFMPEG_BIN
        } else {
            "ffmpeg"
        };
        let size_arg = format!("{width}x{height}");
        let q_arg = qscale.to_string();
        let mut child = Command::new(bin)
            .args([
                "-hide_banner",
                "-loglevel",
                "error",
                "-probesize",
                "32",
                "-analyzeduration",
                "0",
                "-threads",
                "1",
                "-filter_threads",
                "1",
                "-f",
                "rawvideo",
                "-pix_fmt",
                "rgb24",
                "-s",
                &size_arg,
                "-i",
                "pipe:0",
                "-threads",
                "1",
                "-fps_mode",
                "passthrough",
                "-f",
                "image2pipe",
                "-vcodec",
                "mjpeg",
                "-q:v",
                &q_arg,
                "-flush_packets",
                "1",
                "pipe:1",
            ])
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::null())
            .spawn()
            .with_context(|| format!("spawn persistent ffmpeg encoder ({bin})"))?;

        let stdin = child.stdin.take().context("ffmpeg stdin pipe")?;
        let stdout = child.stdout.take().context("ffmpeg stdout pipe")?;
        Ok(Self {
            child,
            stdin,
            stdout: BufReader::with_capacity(
                64 * 1024,
                DeadlineStdout {
                    inner: stdout,
                    deadline: Instant::now() + FFMPEG_IO_DEADLINE,
                },
            ),
            width,
            height,
            qscale,
        })
    }

    fn is_alive(&mut self) -> bool {
        matches!(self.child.try_wait(), Ok(None))
    }

    fn matches(&self, width: u16, height: u16, qscale: u8) -> bool {
        self.width == width && self.height == height && self.qscale == qscale
    }

    fn encode_frame(&mut self, rgb24: &[u8]) -> std::result::Result<Vec<u8>, EncodeFailure> {
        let deadline = Instant::now() + FFMPEG_IO_DEADLINE;
        write_all_with_deadline(&mut self.stdin, rgb24, deadline).map_err(EncodeFailure::Pipe)?;
        self.stdout.get_mut().deadline = deadline;
        read_one_jpeg_frame_classified(&mut self.stdout, MAX_JPEG_FRAME_BYTES)
    }

    fn shutdown(mut self) {
        drop(self.stdin);
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

/// Persistent single-child `ffmpeg` RGB24 -> JPEG encoder.
pub struct FfmpegJpegEncoder {
    width: u16,
    height: u16,
    qscale: u8,
    proc: Option<RunningFfmpeg>,
}

impl FfmpegJpegEncoder {
    /// Start a persistent `ffmpeg` child ready to encode `width x height` top-down RGB24 frames.
    pub fn new(width: u16, height: u16, jpeg_quality: u8) -> Result<Self> {
        ensure!(
            width >= 16 && height >= 16,
            "ffmpeg encoder dimensions {width}x{height} too small"
        );
        let qscale = jpeg_quality_to_qscale(jpeg_quality);
        let proc = RunningFfmpeg::spawn(width, height, qscale)?;
        Ok(Self {
            width,
            height,
            qscale,
            proc: Some(proc),
        })
    }

    /// Reconfigure target resolution or quality (automatically respawns the persistent child).
    pub fn reconfigure(&mut self, width: u16, height: u16, jpeg_quality: u8) -> Result<()> {
        ensure!(
            width >= 16 && height >= 16,
            "ffmpeg encoder dimensions {width}x{height} too small"
        );
        self.width = width;
        self.height = height;
        self.qscale = jpeg_quality_to_qscale(jpeg_quality);
        self.ensure_running()
    }

    /// Encode one top-down RGB24 frame (`width * height * 3` bytes) into a complete JPEG image.
    ///
    /// Respawns `ffmpeg` once on pipe I/O/EOF/timeout/exit errors, but never respawns on an
    /// oversized-frame rejection (the parser drains through EOI to preserve framing).
    pub fn encode_rgb24(&mut self, rgb24: &[u8]) -> Result<Vec<u8>> {
        let expected = usize::from(self.width) * usize::from(self.height) * 3;
        ensure!(
            rgb24.len() == expected,
            "RGB24 frame size {} != expected {expected} ({}x{}x3)",
            rgb24.len(),
            self.width,
            self.height
        );
        self.ensure_running()?;
        if let Some(ref mut proc) = self.proc {
            match proc.encode_frame(rgb24) {
                Ok(jpeg) => return Ok(jpeg),
                Err(EncodeFailure::Oversized { bytes, max_bytes }) => {
                    bail!("JPEG frame exceeds max size {max_bytes} ({bytes} bytes)");
                }
                Err(EncodeFailure::Pipe(_)) => {}
            }
        }
        // Respawn once on pipe break / timeout / crash and retry cleanly.
        self.respawn()?;
        match self
            .proc
            .as_mut()
            .context("ffmpeg encoder missing after respawn")?
            .encode_frame(rgb24)
        {
            Ok(jpeg) => Ok(jpeg),
            Err(EncodeFailure::Oversized { bytes, max_bytes }) => {
                bail!("JPEG frame exceeds max size {max_bytes} ({bytes} bytes)")
            }
            Err(EncodeFailure::Pipe(err)) => {
                if let Some(old) = self.proc.take() {
                    old.shutdown();
                }
                Err(err)
            }
        }
    }

    /// PID of the active persistent `ffmpeg` child process (useful for lifecycle verification).
    pub fn child_pid(&self) -> Option<u32> {
        self.proc.as_ref().map(|p| p.child.id())
    }

    fn ensure_running(&mut self) -> Result<()> {
        let needs_spawn = match self.proc.as_mut() {
            Some(p) => !p.matches(self.width, self.height, self.qscale) || !p.is_alive(),
            None => true,
        };
        if needs_spawn {
            self.respawn()?;
        }
        Ok(())
    }

    fn respawn(&mut self) -> Result<()> {
        if let Some(old) = self.proc.take() {
            old.shutdown();
        }
        self.proc = Some(RunningFfmpeg::spawn(self.width, self.height, self.qscale)?);
        Ok(())
    }
}

impl Drop for FfmpegJpegEncoder {
    fn drop(&mut self) {
        if let Some(old) = self.proc.take() {
            old.shutdown();
        }
    }
}

fn read_byte<R: BufRead>(r: &mut R) -> Result<u8> {
    let mut b = [0u8; 1];
    r.read_exact(&mut b)
        .context("unexpected EOF from ffmpeg stdout")?;
    Ok(b[0])
}

struct JpegAccum {
    out: Vec<u8>,
    total_bytes: usize,
    max_bytes: usize,
    hard_cap: usize,
    oversized: bool,
}

impl JpegAccum {
    fn new(max_bytes: usize) -> Self {
        let hard_cap = max_bytes.saturating_mul(4).max(64 * 1024);
        Self {
            out: Vec::with_capacity(max_bytes.min(32 * 1024)),
            total_bytes: 0,
            max_bytes,
            hard_cap,
            oversized: false,
        }
    }

    fn push_byte(&mut self, b: u8) -> Result<()> {
        self.total_bytes = self.total_bytes.saturating_add(1);
        ensure!(
            self.total_bytes <= self.hard_cap,
            "JPEG stream exceeded hard drain limit {}",
            self.hard_cap
        );
        if self.total_bytes > self.max_bytes {
            self.oversized = true;
            self.out.clear();
        } else if !self.oversized {
            self.out.push(b);
        }
        Ok(())
    }

    fn push_slice(&mut self, slice: &[u8]) -> Result<()> {
        self.total_bytes = self.total_bytes.saturating_add(slice.len());
        ensure!(
            self.total_bytes <= self.hard_cap,
            "JPEG stream exceeded hard drain limit {}",
            self.hard_cap
        );
        if self.total_bytes > self.max_bytes {
            self.oversized = true;
            self.out.clear();
        } else if !self.oversized {
            self.out.extend_from_slice(slice);
        }
        Ok(())
    }
}

/// Extract one complete JPEG (`0xFFD8 .. 0xFFD9`) frame from a streaming `image2pipe` stdout.
///
/// Walks JPEG marker segment lengths and entropy-coded byte stuffing (`0xFF 0x00`) so binary
/// payloads inside marker headers cannot trigger premature frame termination.
pub fn read_one_jpeg_frame<R: BufRead>(reader: &mut R, max_bytes: usize) -> Result<Vec<u8>> {
    match read_one_jpeg_frame_classified(reader, max_bytes) {
        Ok(jpeg) => Ok(jpeg),
        Err(EncodeFailure::Oversized { bytes, max_bytes }) => Err(anyhow!(
            "JPEG frame exceeds max size {max_bytes} ({bytes} bytes)"
        )),
        Err(EncodeFailure::Pipe(err)) => Err(err),
    }
}

fn read_one_jpeg_frame_classified<R: BufRead>(
    reader: &mut R,
    max_bytes: usize,
) -> std::result::Result<Vec<u8>, EncodeFailure> {
    // Synchronize on SOI (`0xFF 0xD8`).
    let mut skipped = 0usize;
    let mut prev = read_byte(reader).map_err(EncodeFailure::Pipe)?;
    loop {
        let cur = read_byte(reader).map_err(EncodeFailure::Pipe)?;
        if prev == 0xFF && cur == 0xD8 {
            break;
        }
        prev = cur;
        skipped += 1;
        if skipped > max_bytes {
            return Err(EncodeFailure::Pipe(anyhow!(
                "exceeded max bytes waiting for JPEG SOI"
            )));
        }
    }

    let mut acc = JpegAccum::new(max_bytes);
    acc.push_slice(&[0xFF, 0xD8]).map_err(EncodeFailure::Pipe)?;
    let mut pending_marker: Option<u8> = None;

    loop {
        let marker = match pending_marker.take() {
            Some(m) => m,
            None => {
                let b = read_byte(reader).map_err(EncodeFailure::Pipe)?;
                if b != 0xFF {
                    return Err(EncodeFailure::Pipe(anyhow!(
                        "invalid JPEG stream: expected 0xFF marker, got 0x{b:02X}"
                    )));
                }
                acc.push_byte(b).map_err(EncodeFailure::Pipe)?;
                let mut m = read_byte(reader).map_err(EncodeFailure::Pipe)?;
                while m == 0xFF {
                    acc.push_byte(m).map_err(EncodeFailure::Pipe)?;
                    m = read_byte(reader).map_err(EncodeFailure::Pipe)?;
                }
                acc.push_byte(m).map_err(EncodeFailure::Pipe)?;
                m
            }
        };

        match marker {
            0xD9 => {
                if acc.oversized {
                    return Err(EncodeFailure::Oversized {
                        bytes: acc.total_bytes,
                        max_bytes: acc.max_bytes,
                    });
                }
                return Ok(acc.out);
            }
            0x00 | 0x01 | 0xD0..=0xD8 => continue,
            0xDA => {
                read_segment_body(reader, &mut acc).map_err(EncodeFailure::Pipe)?;
                let next = scan_entropy_to_marker(reader, &mut acc).map_err(EncodeFailure::Pipe)?;
                if next == 0xD9 {
                    if acc.oversized {
                        return Err(EncodeFailure::Oversized {
                            bytes: acc.total_bytes,
                            max_bytes: acc.max_bytes,
                        });
                    }
                    return Ok(acc.out);
                }
                pending_marker = Some(next);
            }
            _ => {
                read_segment_body(reader, &mut acc).map_err(EncodeFailure::Pipe)?;
            }
        }
    }
}

fn read_segment_body<R: BufRead>(reader: &mut R, acc: &mut JpegAccum) -> Result<()> {
    let mut len_bytes = [0u8; 2];
    reader
        .read_exact(&mut len_bytes)
        .context("EOF reading JPEG segment length")?;
    acc.push_slice(&len_bytes)?;
    let seg_len = usize::from(u16::from_be_bytes(len_bytes));
    if seg_len < 2 {
        bail!("corrupt JPEG marker segment length {seg_len}");
    }
    let mut remaining = seg_len - 2;
    let mut chunk = [0u8; 4096];
    while remaining > 0 {
        let take = remaining.min(chunk.len());
        reader
            .read_exact(&mut chunk[..take])
            .context("EOF reading JPEG segment body")?;
        acc.push_slice(&chunk[..take])?;
        remaining -= take;
    }
    Ok(())
}

fn scan_entropy_to_marker<R: BufRead>(reader: &mut R, acc: &mut JpegAccum) -> Result<u8> {
    loop {
        let buf = reader
            .fill_buf()
            .context("read ffmpeg stdout during JPEG scan")?;
        if buf.is_empty() {
            bail!("unexpected EOF inside JPEG entropy scan");
        }
        if let Some(pos) = buf.iter().position(|&b| b == 0xFF) {
            acc.push_slice(&buf[..=pos])?;
            reader.consume(pos + 1);

            let mut m = read_byte(reader)?;
            while m == 0xFF {
                acc.push_byte(m)?;
                m = read_byte(reader)?;
            }
            acc.push_byte(m)?;

            // Stuffed literal 0xFF (`0xFF 0x00`) and restart markers (`0xD0..=0xD7`) stay in scan.
            if m == 0x00 || (0xD0..=0xD7).contains(&m) {
                continue;
            }
            return Ok(m);
        } else {
            let n = buf.len();
            acc.push_slice(buf)?;
            reader.consume(n);
        }
    }
}
