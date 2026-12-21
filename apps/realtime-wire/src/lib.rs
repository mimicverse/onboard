// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Minimal length-prefixed framing between `robot-app` and stateless `onboard-realtime-relay`.
//!
//! All robot capabilities, dynamic skill tool schemas, and voice safety adjudication
//! live exclusively in `robot-app`. The relay is a pure TLS/WSS + `0600` credential proxy.

#![forbid(unsafe_code)]

/// Wire protocol version header sent once at the start of every `relay.sock` stream (`v0.6.0`).
pub const VERSION: &str = "ONBRTS04";
pub const STREAM_VERSION: &[u8; 8] = b"ONBRTS04";

/// `robot-app` -> relay: UTF-8 JSON event forwarded verbatim as upstream WSS text frame.
pub const FRAME_CLIENT_JSON: u8 = 1;
/// `robot-app` -> relay: raw 16 kHz mono PCM16 audio chunk encoded to upstream audio append.
pub const FRAME_CLIENT_PCM16: u8 = 2;
/// relay -> `robot-app`: UTF-8 JSON event received verbatim from upstream WSS text frame.
pub const FRAME_SERVER_JSON: u8 = 3;
/// relay -> `robot-app`: response-tagged PCM16 audio delta chunk (`[id_len: u16 BE][response_id][pcm16]`).
pub const FRAME_SERVER_PCM16_TAGGED: u8 = 5;

/// Encodes `(response_id, pcm)` into a `FRAME_SERVER_PCM16_TAGGED` payload.
pub fn encode_tagged_pcm16(response_id: &str, pcm: &[u8]) -> Option<Vec<u8>> {
    let id_bytes = response_id.as_bytes();
    let id_len = u16::try_from(id_bytes.len()).ok()?;
    let total = 2usize.checked_add(id_bytes.len())?.checked_add(pcm.len())?;
    if total > STREAM_MAX_FRAME_BYTES {
        return None;
    }
    let mut out = Vec::with_capacity(total);
    out.extend_from_slice(&id_len.to_be_bytes());
    out.extend_from_slice(id_bytes);
    out.extend_from_slice(pcm);
    Some(out)
}

/// Decodes a `FRAME_SERVER_PCM16_TAGGED` payload into `(response_id, pcm_bytes)`.
pub fn decode_tagged_pcm16(payload: &[u8]) -> Option<(&str, &[u8])> {
    if payload.len() < 2 {
        return None;
    }
    let id_len = u16::from_be_bytes([payload[0], payload[1]]) as usize;
    let end = 2usize.checked_add(id_len)?;
    if payload.len() < end {
        return None;
    }
    let response_id = std::str::from_utf8(&payload[2..end]).ok()?;
    Some((response_id, &payload[end..]))
}

/// Maximum payload size of a single framed message (`512 KiB`).
pub const STREAM_MAX_FRAME_BYTES: usize = 512 * 1024;

/// Authoritative Realtime Voice PCM audio format constants.
pub const AUDIO_ENCODING: &str = "pcm";
pub const AUDIO_SAMPLE_FORMAT: &str = "s16le";
pub const AUDIO_CHANNELS: u16 = 1;
pub const AUDIO_BYTES_PER_SAMPLE: usize = 2;
pub const AUDIO_INPUT_SAMPLE_RATE_HZ: u32 = 16_000;
pub const AUDIO_OUTPUT_SAMPLE_RATE_HZ: u32 = 24_000;
pub const AUDIO_CHUNK_DURATION_MS: u32 = 100;

/// Computes exact PCM16 (`s16le`) byte length for a chunk of `duration_ms` milliseconds.
pub const fn pcm16_chunk_bytes(sample_rate_hz: u32, channels: u16, duration_ms: u32) -> usize {
    let samples_per_channel = (sample_rate_hz as u64 * duration_ms as u64) / 1000;
    (samples_per_channel * channels as u64 * AUDIO_BYTES_PER_SAMPLE as u64) as usize
}

/// Authoritative 100 ms input PCM16 chunk size (`16_000 Hz * 1 ch * 2 B * 100 ms = 3200 B`).
pub const AUDIO_INPUT_CHUNK_BYTES: usize = pcm16_chunk_bytes(
    AUDIO_INPUT_SAMPLE_RATE_HZ,
    AUDIO_CHANNELS,
    AUDIO_CHUNK_DURATION_MS,
);

/// Encodes a 5-byte frame header (`[kind: u8][payload_len: u32 BE]`).
pub fn encode_stream_header(kind: u8, payload_len: usize) -> Option<[u8; 5]> {
    if payload_len > STREAM_MAX_FRAME_BYTES {
        return None;
    }
    let len = u32::try_from(payload_len).ok()?;
    let mut header = [0u8; 5];
    header[0] = kind;
    header[1..5].copy_from_slice(&len.to_be_bytes());
    Some(header)
}

/// Incremental cursor-based decoder for `[kind: u8][payload_len: u32 BE][payload]` Unix stream frames.
#[derive(Default)]
pub struct StreamFrameDecoder {
    buf: Vec<u8>,
    read_pos: usize,
}

impl StreamFrameDecoder {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn push(&mut self, bytes: &[u8]) {
        if self.read_pos > 0 && self.read_pos == self.buf.len() {
            self.buf.clear();
            self.read_pos = 0;
        }
        self.buf.extend_from_slice(bytes);
    }

    pub fn next_frame(&mut self) -> Result<Option<(u8, Vec<u8>)>, &'static str> {
        let unread = &self.buf[self.read_pos..];
        if unread.len() < 5 {
            return Ok(None);
        }
        let kind = unread[0];
        let len = u32::from_be_bytes([unread[1], unread[2], unread[3], unread[4]]) as usize;
        if len > STREAM_MAX_FRAME_BYTES {
            return Err("stream frame exceeds STREAM_MAX_FRAME_BYTES");
        }
        let total = 5usize.saturating_add(len);
        if unread.len() < total {
            return Ok(None);
        }
        let payload = unread[5..total].to_vec();
        self.read_pos += total;
        if self.read_pos == self.buf.len() {
            self.buf.clear();
            self.read_pos = 0;
        } else if self.read_pos >= 4096 && self.read_pos.saturating_mul(2) >= self.buf.len() {
            self.buf.drain(..self.read_pos);
            self.read_pos = 0;
        }
        Ok(Some((kind, payload)))
    }
}
