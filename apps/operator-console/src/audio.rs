// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Direct Unix-socket machine audio controller backed by `onboard-audio-provider`
//! (zero PulseAudio, zero `pactl`/`paplay`/`parec`, zero `libasound`, zero `/tmp` files).

use std::{
    path::{Path, PathBuf},
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, Ordering},
    },
    thread,
    time::{Duration, Instant},
};

use onboard_operator_client::audio;
use serde_json::{Value, json};

const PREVIEW_DURATION_MS: u32 = 1000;
const RECORD_MAX_DURATION_MS: u32 = 5000;
const DEFAULT_SAMPLE_RATE_HZ: u32 = 16_000;
const PREVIEW_PEAK_SCALE: f64 = 0.55;
pub(crate) const MAX_UPLOAD_BYTES: usize = 16 * 1024 * 1024;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum Phase {
    Idle,
    Previewing,
    Recording,
    Playing,
    Paused,
}

impl Phase {
    fn as_str(self) -> &'static str {
        match self {
            Self::Idle => "idle",
            Self::Previewing => "previewing",
            Self::Recording => "recording",
            Self::Playing => "playing",
            Self::Paused => "paused",
        }
    }
}

struct AudioClip {
    name: String,
    pcm_s16le: Vec<u8>,
    rate_hz: u32,
    channels: u16,
    duration_ms: u32,
}

struct AudioState {
    generation: u64,
    phase: Phase,
    clip: Option<AudioClip>,
    position_ms: u32,
    peak: f32,
    rms: f32,
    last_error: Option<String>,
    stop_flag: Arc<AtomicBool>,
}

impl Default for AudioState {
    fn default() -> Self {
        Self {
            generation: 0,
            phase: Phase::Idle,
            clip: None,
            position_ms: 0,
            peak: 0.0,
            rms: 0.0,
            last_error: None,
            stop_flag: Arc::new(AtomicBool::new(false)),
        }
    }
}

pub(crate) struct MachineAudio {
    socket: Option<PathBuf>,
    state: Arc<Mutex<AudioState>>,
}

impl MachineAudio {
    pub(crate) fn new(socket: Option<PathBuf>) -> Self {
        Self {
            socket,
            state: Arc::new(Mutex::new(AudioState::default())),
        }
    }

    pub(crate) fn is_configured(&self) -> bool {
        self.socket.is_some()
    }

    pub(crate) fn snapshot(&self, deadline: Instant) -> Value {
        let provider = self
            .socket
            .as_deref()
            .map(|sock| audio::status(sock, deadline));
        let state = self.state.lock().unwrap_or_else(|e| e.into_inner());
        let (has_recording, duration_ms, clip_name, sample_rate_hz, channels) = match &state.clip {
            Some(c) => (
                !c.pcm_s16le.is_empty(),
                c.duration_ms,
                Some(c.name.as_str()),
                c.rate_hz,
                c.channels,
            ),
            None => (false, 0, None, DEFAULT_SAMPLE_RATE_HZ, 1),
        };
        match provider {
            Some(Ok(info)) if info.get("ok").and_then(Value::as_bool) == Some(true) => json!({
                "available": true,
                "capture_available": info["capture_available"].as_bool().unwrap_or(false),
                "playback_available": info["playback_available"].as_bool().unwrap_or(false),
                "capture_device": info["capture_device"],
                "playback_device": info["playback_device"],
                "sample_rate_hz": sample_rate_hz,
                "channels": channels,
                "phase": state.phase.as_str(),
                "has_recording": has_recording,
                "clip_name": clip_name,
                "duration_ms": duration_ms,
                "position_ms": state.position_ms,
                "peak": state.peak,
                "rms": state.rms,
                "error": state.last_error,
            }),
            Some(Ok(info)) => json!({
                "available": false,
                "phase": state.phase.as_str(),
                "has_recording": has_recording,
                "clip_name": clip_name,
                "duration_ms": duration_ms,
                "position_ms": state.position_ms,
                "peak": state.peak,
                "rms": state.rms,
                "error": info["error"].as_str().unwrap_or("Audio provider error"),
            }),
            Some(Err(err)) => json!({
                "available": false,
                "phase": state.phase.as_str(),
                "has_recording": has_recording,
                "clip_name": clip_name,
                "duration_ms": duration_ms,
                "position_ms": state.position_ms,
                "peak": state.peak,
                "rms": state.rms,
                "error": err.to_string(),
            }),
            None => json!({
                "available": false,
                "phase": state.phase.as_str(),
                "has_recording": has_recording,
                "clip_name": clip_name,
                "duration_ms": duration_ms,
                "position_ms": state.position_ms,
                "peak": state.peak,
                "rms": state.rms,
                "error": "Direct audio provider is not configured.",
            }),
        }
    }

    pub(crate) fn upload_wav(
        &self,
        name: &str,
        bytes: &[u8],
        deadline: Instant,
    ) -> Result<Value, (u16, String)> {
        if bytes.is_empty() || bytes.len() > MAX_UPLOAD_BYTES {
            return Err((413, "Uploaded audio exceeds the 16 MiB limit.".into()));
        }
        let clip = parse_wav_to_s16le(name, bytes).map_err(|e| (400, e))?;
        let (peak, rms) = measure_pcm_s16le(&clip.pcm_s16le);
        {
            let mut state = self.state.lock().unwrap_or_else(|e| e.into_inner());
            if matches!(
                state.phase,
                Phase::Playing | Phase::Previewing | Phase::Recording
            ) {
                return Err((409, "Stop active audio before uploading a new clip.".into()));
            }
            state.clip = Some(clip);
            state.position_ms = 0;
            state.peak = peak;
            state.rms = rms;
            state.last_error = None;
            state.phase = Phase::Idle;
        }
        Ok(self.snapshot(deadline))
    }

    pub(crate) fn handle_action(
        &self,
        payload: &Value,
        deadline: Instant,
    ) -> Result<Value, (u16, String)> {
        let obj = payload
            .as_object()
            .ok_or_else(|| (400, "Audio request must be a JSON object.".to_owned()))?;
        let action = obj
            .get("action")
            .and_then(Value::as_str)
            .ok_or_else(|| (400, "Audio request requires a string action.".to_owned()))?;
        let sock = self
            .socket
            .clone()
            .ok_or_else(|| (503, "Direct audio provider is not configured.".to_owned()))?;
        match action {
            "preview" => {
                let pcm = synthesize_tone_s16le(DEFAULT_SAMPLE_RATE_HZ, PREVIEW_DURATION_MS);
                self.start_playback_pcm(
                    sock,
                    Phase::Previewing,
                    pcm,
                    DEFAULT_SAMPLE_RATE_HZ,
                    1,
                    0,
                )?;
                Ok(self.snapshot(deadline))
            }
            "record" => {
                self.start_record(sock)?;
                Ok(self.snapshot(deadline))
            }
            "playback" | "resume" => {
                let offset_ms = obj
                    .get("offset_ms")
                    .and_then(Value::as_u64)
                    .map(|v| v as u32);
                let (pcm, rate_hz, channels, start_ms) = {
                    let state = self.state.lock().unwrap_or_else(|e| e.into_inner());
                    if !matches!(state.phase, Phase::Idle | Phase::Paused) {
                        return Err((409, "Another audio operation is already running.".into()));
                    }
                    let clip = state.clip.as_ref().ok_or_else(|| {
                        (
                            409,
                            "No recorded or uploaded audio clip is available.".into(),
                        )
                    })?;
                    let start_ms = offset_ms.unwrap_or(if action == "resume" {
                        state.position_ms
                    } else {
                        0
                    });
                    let frame_bytes = usize::from(clip.channels) * 2;
                    let byte_offset = ((u64::from(start_ms) * u64::from(clip.rate_hz) / 1000)
                        as usize)
                        .saturating_mul(frame_bytes)
                        .min(clip.pcm_s16le.len());
                    let slice = clip.pcm_s16le[byte_offset..].to_vec();
                    if slice.is_empty() {
                        return Err((400, "Seek offset is past the end of the clip.".into()));
                    }
                    (slice, clip.rate_hz, clip.channels, start_ms)
                };
                self.start_playback_pcm(sock, Phase::Playing, pcm, rate_hz, channels, start_ms)?;
                Ok(self.snapshot(deadline))
            }
            "seek" => {
                let offset_ms = obj
                    .get("offset_ms")
                    .and_then(Value::as_u64)
                    .ok_or_else(|| (400, "seek requires numeric offset_ms.".into()))?
                    as u32;
                let was_playing = {
                    let mut state = self.state.lock().unwrap_or_else(|e| e.into_inner());
                    let duration = state
                        .clip
                        .as_ref()
                        .map(|c| c.duration_ms)
                        .ok_or_else(|| (409, "No audio clip loaded.".into()))?;
                    state.position_ms = offset_ms.min(duration);
                    state.phase == Phase::Playing
                };
                if was_playing {
                    self.stop_active(&sock, Phase::Paused, deadline);
                    return self.handle_action(
                        &json!({"action": "playback", "offset_ms": offset_ms}),
                        deadline,
                    );
                }
                Ok(self.snapshot(deadline))
            }
            "pause" => {
                self.stop_active(&sock, Phase::Paused, deadline);
                Ok(self.snapshot(deadline))
            }
            "stop" => {
                self.stop_active(&sock, Phase::Idle, deadline);
                Ok(self.snapshot(deadline))
            }
            _ => Err((400, format!("Unknown audio action: {action}"))),
        }
    }

    fn stop_active(&self, sock: &Path, next_phase: Phase, deadline: Instant) {
        let stop_flag = {
            let mut state = self.state.lock().unwrap_or_else(|e| e.into_inner());
            state.generation = state.generation.wrapping_add(1);
            if next_phase == Phase::Idle {
                state.position_ms = 0;
            }
            state.phase = next_phase;
            Arc::clone(&state.stop_flag)
        };
        stop_flag.store(true, Ordering::Release);
        let _ = audio::stop(sock, deadline);
    }

    fn start_playback_pcm(
        &self,
        sock: PathBuf,
        phase: Phase,
        pcm: Vec<u8>,
        rate_hz: u32,
        channels: u16,
        start_ms: u32,
    ) -> Result<(), (u16, String)> {
        let (my_gen, stop_flag) = {
            let mut state = self.state.lock().unwrap_or_else(|e| e.into_inner());
            if !matches!(state.phase, Phase::Idle | Phase::Paused) {
                return Err((409, "Another audio operation is already running.".into()));
            }
            state.generation = state.generation.wrapping_add(1);
            state.phase = phase;
            state.position_ms = start_ms;
            state.last_error = None;
            state.stop_flag = Arc::new(AtomicBool::new(false));
            (state.generation, Arc::clone(&state.stop_flag))
        };
        let shared = Arc::clone(&self.state);
        thread::Builder::new()
            .name("console-audio-play".into())
            .spawn(move || {
                let dur_ms = ((pcm.len() as u64) * 1000)
                    / (u64::from(rate_hz) * u64::from(channels) * 2).max(1);
                let deadline = Instant::now() + Duration::from_millis(dur_ms + 4000);
                let res = audio::play(&sock, &pcm, rate_hz, channels, deadline);
                if stop_flag.load(Ordering::Acquire) {
                    return;
                }
                let mut state = shared.lock().unwrap_or_else(|e| e.into_inner());
                if state.generation != my_gen {
                    return;
                }
                match res {
                    Ok(reply) if reply.get("ok").and_then(Value::as_bool) == Some(true) => {
                        state.position_ms = 0;
                        state.phase = Phase::Idle;
                    }
                    Ok(reply) => {
                        state.last_error = Some(
                            reply["error"]
                                .as_str()
                                .unwrap_or("Audio playback failed")
                                .to_owned(),
                        );
                        state.phase = Phase::Idle;
                    }
                    Err(err) => {
                        state.last_error = Some(err.to_string());
                        state.phase = Phase::Idle;
                    }
                }
            })
            .map_err(|e| (500, format!("Spawn audio playback worker: {e}")))?;
        Ok(())
    }

    fn start_record(&self, sock: PathBuf) -> Result<(), (u16, String)> {
        let (my_gen, stop_flag) = {
            let mut state = self.state.lock().unwrap_or_else(|e| e.into_inner());
            if !matches!(state.phase, Phase::Idle | Phase::Paused) {
                return Err((409, "Another audio operation is already running.".into()));
            }
            state.generation = state.generation.wrapping_add(1);
            state.phase = Phase::Recording;
            state.last_error = None;
            state.peak = 0.0;
            state.rms = 0.0;
            state.position_ms = 0;
            state.stop_flag = Arc::new(AtomicBool::new(false));
            (state.generation, Arc::clone(&state.stop_flag))
        };
        let shared = Arc::clone(&self.state);
        thread::Builder::new()
            .name("console-audio-rec".into())
            .spawn(move || {
                let open_deadline = Instant::now() + Duration::from_secs(2);
                let mut stream = match audio::open_capture(&sock, open_deadline) {
                    Ok(s) => s,
                    Err(err) => {
                        let mut state = shared.lock().unwrap_or_else(|e| e.into_inner());
                        if state.generation == my_gen {
                            state.last_error = Some(err.to_string());
                            state.phase = Phase::Idle;
                        }
                        return;
                    }
                };
                let rate_hz = stream.header.rate_hz;
                let channels = stream.header.channels;
                let max_bytes = ((u64::from(rate_hz)
                    * u64::from(channels)
                    * 2
                    * u64::from(RECORD_MAX_DURATION_MS))
                    / 1000) as usize;
                let mut pcm = Vec::with_capacity(max_bytes.min(320_000));
                let mut peak_max = 0.0f32;
                let deadline =
                    Instant::now() + Duration::from_millis(u64::from(RECORD_MAX_DURATION_MS) + 500);
                while pcm.len() < max_bytes
                    && Instant::now() < deadline
                    && !stop_flag.load(Ordering::Acquire)
                {
                    let chunk_deadline = deadline.min(Instant::now() + Duration::from_millis(500));
                    let Ok(chunk) = stream.read_chunk(chunk_deadline) else {
                        break;
                    };
                    peak_max = peak_max.max(chunk.peak);
                    let take = chunk.pcm.len().min(max_bytes - pcm.len());
                    pcm.extend_from_slice(&chunk.pcm[..take]);
                    let dur_ms = ((pcm.len() as u64) * 1000)
                        / (u64::from(rate_hz) * u64::from(channels) * 2).max(1);
                    let mut state = shared.lock().unwrap_or_else(|e| e.into_inner());
                    if state.generation != my_gen {
                        return;
                    }
                    state.peak = chunk.peak;
                    state.rms = chunk.rms;
                    state.position_ms = dur_ms as u32;
                }
                let duration_ms = (((pcm.len() as u64) * 1000)
                    / (u64::from(rate_hz) * u64::from(channels) * 2).max(1))
                    as u32;
                let mut state = shared.lock().unwrap_or_else(|e| e.into_inner());
                if state.generation == my_gen {
                    state.peak = peak_max;
                    state.position_ms = 0;
                    state.phase = Phase::Idle;
                    if !pcm.is_empty() {
                        state.clip = Some(AudioClip {
                            name: "microphone-capture.wav".into(),
                            pcm_s16le: pcm,
                            rate_hz,
                            channels,
                            duration_ms,
                        });
                    }
                }
            })
            .map_err(|e| (500, format!("Spawn audio capture worker: {e}")))?;
        Ok(())
    }
}

fn synthesize_tone_s16le(rate_hz: u32, duration_ms: u32) -> Vec<u8> {
    let total_samples = (u64::from(rate_hz) * u64::from(duration_ms) / 1000) as usize;
    let mut pcm = Vec::with_capacity(total_samples * 2);
    for idx in 0..total_samples {
        let t = idx as f64 / f64::from(rate_hz);
        let env = (idx.min(total_samples.saturating_sub(idx)) as f64 / 200.0).min(1.0);
        let sample = (2.0 * std::f64::consts::PI * 880.0 * t).sin() * PREVIEW_PEAK_SCALE * env;
        let q =
            (sample * f64::from(i16::MAX)).clamp(f64::from(i16::MIN), f64::from(i16::MAX)) as i16;
        pcm.extend_from_slice(&q.to_le_bytes());
    }
    pcm
}

fn measure_pcm_s16le(pcm: &[u8]) -> (f32, f32) {
    let mut peak = 0.0f32;
    let mut sq = 0.0f64;
    let mut count = 0usize;
    for chunk in pcm.chunks_exact(2) {
        let s = f32::from(i16::from_le_bytes([chunk[0], chunk[1]])) / 32768.0;
        peak = peak.max(s.abs());
        sq += f64::from(s) * f64::from(s);
        count += 1;
    }
    let rms = if count > 0 {
        (sq / count as f64).sqrt() as f32
    } else {
        0.0
    };
    (peak, rms)
}

fn parse_wav_to_s16le(name: &str, bytes: &[u8]) -> Result<AudioClip, String> {
    if bytes.len() < 44 || &bytes[0..4] != b"RIFF" || &bytes[8..12] != b"WAVE" {
        return Err("Upload must be a standard RIFF/WAVE (.wav) file.".into());
    }
    let mut pos = 12usize;
    let mut audio_format = 0u16;
    let mut channels = 0u16;
    let mut rate_hz = 0u32;
    let mut bits_per_sample = 0u16;
    let mut data_slice: Option<&[u8]> = None;

    while pos + 8 <= bytes.len() {
        let id = &bytes[pos..pos + 4];
        let size = u32::from_le_bytes([
            bytes[pos + 4],
            bytes[pos + 5],
            bytes[pos + 6],
            bytes[pos + 7],
        ]) as usize;
        pos += 8;
        if pos + size > bytes.len() {
            return Err("Truncated WAV chunk.".into());
        }
        let chunk = &bytes[pos..pos + size];
        if id == b"fmt " && chunk.len() >= 16 {
            audio_format = u16::from_le_bytes([chunk[0], chunk[1]]);
            channels = u16::from_le_bytes([chunk[2], chunk[3]]);
            rate_hz = u32::from_le_bytes([chunk[4], chunk[5], chunk[6], chunk[7]]);
            bits_per_sample = u16::from_le_bytes([chunk[14], chunk[15]]);
        } else if id == b"data" {
            data_slice = Some(chunk);
        }
        pos += size + (size & 1);
    }
    let raw = data_slice.ok_or_else(|| "WAV file has no data chunk.".to_owned())?;
    if channels == 0 || channels > 2 || !(8_000..=96_000).contains(&rate_hz) {
        return Err("Unsupported WAV channel count or sample rate.".into());
    }
    let pcm_s16le = match (audio_format, bits_per_sample) {
        (1, 16) => raw[..raw.len() - (raw.len() % (usize::from(channels) * 2))].to_vec(),
        (1, 8) => raw
            .iter()
            .flat_map(|&u| ((i16::from(u) - 128) << 8).to_le_bytes())
            .collect(),
        (3, 32) => raw
            .chunks_exact(4)
            .flat_map(|c| {
                let f = f32::from_le_bytes([c[0], c[1], c[2], c[3]]).clamp(-1.0, 1.0);
                ((f * 32767.0) as i16).to_le_bytes()
            })
            .collect(),
        _ => return Err("WAV must be 16-bit PCM, 8-bit PCM, or 32-bit float.".into()),
    };
    if pcm_s16le.is_empty() {
        return Err("WAV audio data is empty.".into());
    }
    let duration_ms =
        (((pcm_s16le.len() as u64) * 1000) / (u64::from(rate_hz) * u64::from(channels) * 2)) as u32;
    Ok(AudioClip {
        name: name.chars().take(64).collect(),
        pcm_s16le,
        rate_hz,
        channels,
        duration_ms,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_pcm16_wav_upload_cleanly() {
        let mut wav = Vec::new();
        let pcm = synthesize_tone_s16le(16_000, 100);
        wav.extend_from_slice(b"RIFF");
        wav.extend_from_slice(&(36 + pcm.len() as u32).to_le_bytes());
        wav.extend_from_slice(b"WAVEfmt ");
        wav.extend_from_slice(&16u32.to_le_bytes());
        wav.extend_from_slice(&1u16.to_le_bytes()); // PCM
        wav.extend_from_slice(&1u16.to_le_bytes()); // mono
        wav.extend_from_slice(&16_000u32.to_le_bytes());
        wav.extend_from_slice(&32_000u32.to_le_bytes());
        wav.extend_from_slice(&2u16.to_le_bytes());
        wav.extend_from_slice(&16u16.to_le_bytes());
        wav.extend_from_slice(b"data");
        wav.extend_from_slice(&(pcm.len() as u32).to_le_bytes());
        wav.extend_from_slice(&pcm);
        let clip = parse_wav_to_s16le("test.wav", &wav).unwrap();
        assert_eq!(clip.rate_hz, 16_000);
        assert_eq!(clip.channels, 1);
        assert_eq!(clip.duration_ms, 100);
        assert_eq!(clip.pcm_s16le.len(), pcm.len());
    }
}
