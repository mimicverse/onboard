// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Same-origin media hub: hardware H.265/H.264 fMP4 MSE streaming, zero-copy MJPEG
//! snapshots & multipart push streams, zero-CPU-encode NV12 pass-through, camera health
//! telemetry, tactile camera feeds, and 3D robot model assets.

use std::{
    collections::BTreeMap,
    io::Read,
    sync::{Arc, Condvar, Mutex},
    thread,
    time::{Duration, Instant},
};

use anyhow::{Context, Result};
use bytes::Bytes;
use onboard_operator_client::camera::{Config, Format, ReadFrame};
use serde_json::{Value, json};
use tokio::sync::{broadcast, mpsc};

use crate::{
    fmp4::LiveFmp4Muxer,
    model::Model,
    server::{self, HttpResponse, ResponseAction, StreamSlot, json_reply, problem, reply},
};

const MAX_ERROR_BACKOFF: Duration = Duration::from_millis(250);
const BROADCAST_CAPACITY: usize = 32;

pub type AssetBody = Box<dyn Read + Send>;

pub(crate) struct MediaHub {
    main_camera: Option<Arc<CameraFeed>>,
    tactile_cameras: BTreeMap<String, Arc<CameraFeed>>,
    model: Option<Arc<Model>>,
}

impl MediaHub {
    pub(crate) fn start(
        main_camera: Option<Config>,
        tactile_cameras: BTreeMap<String, Config>,
        model: Option<Arc<Model>>,
        timeout: Duration,
    ) -> Result<Self> {
        let main = main_camera
            .map(|cfg| CameraFeed::start("console-camera", cfg, timeout).map(Arc::new))
            .transpose()?;
        let mut tactiles = BTreeMap::new();
        for (side, cfg) in tactile_cameras {
            let feed = CameraFeed::start("console-tactile-cam", cfg, timeout)?;
            tactiles.insert(side, Arc::new(feed));
        }
        Ok(Self {
            main_camera: main,
            tactile_cameras: tactiles,
            model,
        })
    }

    pub(crate) fn handle(&self, path: &str, deadline: Instant) -> ResponseAction {
        if path == server::CAMERA_HEALTH_PATH {
            return ResponseAction::Reply(match &self.main_camera {
                Some(feed) => json_reply(200, feed.health()),
                None => problem(404, "Camera preview is unavailable."),
            });
        }
        if path == server::CAMERA_FMP4_PATH {
            return match &self.main_camera {
                Some(feed) => feed.stream_fmp4(deadline),
                None => ResponseAction::Reply(problem(404, "Camera preview is unavailable.")),
            };
        }
        if path == server::CAMERA_MJPEG_PATH {
            return match &self.main_camera {
                Some(feed) => feed.stream_mjpeg(),
                None => ResponseAction::Reply(problem(404, "Camera preview is unavailable.")),
            };
        }
        if path == server::CAMERA_PATH {
            return ResponseAction::Reply(match &self.main_camera {
                Some(feed) => feed.snapshot_response(deadline),
                None => problem(404, "Camera preview is unavailable."),
            });
        }
        if let Some(rest) = path.strip_prefix(server::TACTILE_CAMERA_PREFIX) {
            if let Some(side) = rest.strip_suffix("/api/media/camera/stream.mjpeg") {
                return match self.tactile_cameras.get(side) {
                    Some(feed) => feed.stream_mjpeg(),
                    None => ResponseAction::Reply(problem(404, "Tactile camera is unavailable.")),
                };
            }
            if let Some(side) = rest.strip_suffix("/api/media/camera") {
                return ResponseAction::Reply(match self.tactile_cameras.get(side) {
                    Some(feed) => feed.snapshot_response(deadline),
                    None => problem(404, "Tactile camera is unavailable."),
                });
            }
            return ResponseAction::Reply(problem(404, "Tactile camera route is unavailable."));
        }
        if let Some(asset_path) = path.strip_prefix(server::MODEL_PATH) {
            let Some(asset) = self
                .model
                .as_deref()
                .and_then(|model| model.asset(asset_path, deadline))
            else {
                return ResponseAction::Reply(problem(404, "This preview asset is unavailable."));
            };
            return ResponseAction::Reply(match asset {
                Ok((content_type, mut body, size)) => {
                    let mut bytes = Vec::with_capacity(size);
                    if body.read_to_end(&mut bytes).is_ok() {
                        reply(200, content_type, bytes)
                    } else {
                        problem(503, "Could not read the preview asset.")
                    }
                }
                Err(error) => {
                    eprintln!("Open robot preview asset: {error:#}");
                    problem(503, "Could not open the preview asset.")
                }
            });
        }
        ResponseAction::Reply(problem(404, "This media route is unavailable."))
    }

    pub(crate) fn model(&self) -> Option<&Model> {
        self.model.as_deref()
    }

    pub(crate) fn main_health(&self) -> Option<Value> {
        self.main_camera.as_ref().map(|f| f.health())
    }

    pub(crate) fn has_camera(&self) -> bool {
        self.main_camera.is_some()
    }

    pub(crate) fn camera_format(&self) -> Option<Format> {
        self.main_camera
            .as_ref()
            .and_then(|feed| feed.state.lock().ok().and_then(|s| s.format))
    }

    pub(crate) fn snapshot_jpeg_base64(&self, deadline: Instant) -> Option<String> {
        use base64::{Engine, engine::general_purpose::STANDARD};
        let frame = self.main_camera.as_ref()?.snapshot(deadline)?;
        (frame.format == Format::Mjpeg).then(|| STANDARD.encode(&frame.payload))
    }
}

struct CameraFrame {
    format: Format,
    width: u32,
    height: u32,
    stride: u32,
    sequence: u32,
    received: u64,
    binding: String,
    payload: Vec<u8>,
}

#[derive(Clone)]
struct EncodedChunk {
    keyframe: bool,
    init_generation: u64,
    init_segment: Option<Bytes>,
    codec: Option<String>,
    fragment: Bytes,
}

#[derive(Default)]
struct FeedState {
    viewed: Option<Instant>,
    connected: bool,
    format: Option<Format>,
    width: u32,
    height: u32,
    binding: String,
    latest: Option<(Instant, Arc<CameraFrame>)>,
    fmp4_init: Option<Bytes>,
    fmp4_codec: Option<String>,
    fmp4_init_gen: u64,
    generation: u64,
    frames_total: u64,
    dropped_total: u64,
    keyframes_total: u64,
    window_start: Option<Instant>,
    window_frames: u32,
    window_bytes: u64,
    fps: f64,
    bitrate_kbps: f64,
}

pub(crate) struct CameraFeed {
    state: Arc<Mutex<FeedState>>,
    changed: Arc<Condvar>,
    fmp4_tx: broadcast::Sender<EncodedChunk>,
    mjpeg_tx: broadcast::Sender<Bytes>,
    timeout: Duration,
}

impl CameraFeed {
    fn start(name: &str, config: Config, timeout: Duration) -> Result<Self> {
        let state = Arc::new(Mutex::new(FeedState::default()));
        let changed = Arc::new(Condvar::new());
        let (fmp4_tx, _) = broadcast::channel(BROADCAST_CAPACITY);
        let (mjpeg_tx, _) = broadcast::channel(BROADCAST_CAPACITY);
        let worker_state = Arc::clone(&state);
        let worker_changed = Arc::clone(&changed);
        let worker_fmp4 = fmp4_tx.clone();
        let worker_mjpeg = mjpeg_tx.clone();
        thread::Builder::new().name(name.into()).spawn(move || {
            let is_active = |s: &FeedState| {
                s.viewed.is_some_and(|at| at.elapsed() < timeout)
                    || worker_fmp4.receiver_count() > 0
                    || worker_mjpeg.receiver_count() > 0
            };
            loop {
                {
                    let mut guard = worker_state.lock().unwrap_or_else(|e| e.into_inner());
                    if !is_active(&guard) {
                        guard.latest = None;
                        guard.connected = false;
                        guard.fmp4_init = None;
                        guard.fmp4_codec = None;
                        guard.fmp4_init_gen = 0;
                        drop(worker_changed.wait_while(guard, |s| !is_active(s)));
                        continue;
                    }
                }
                let current = || is_active(&worker_state.lock().unwrap_or_else(|e| e.into_inner()));
                let result = (|| -> Result<()> {
                    let mut stream = config.subscribe(None)?;
                    let b = &stream.binding;
                    let format = b.format;
                    let mut muxer = matches!(format, Format::H264 | Format::H265)
                        .then(|| LiveFmp4Muxer::new(format, b.width, b.height, b.interval));
                    {
                        let mut guard = worker_state.lock().unwrap_or_else(|e| e.into_inner());
                        guard.connected = true;
                        guard.format = Some(format);
                        guard.width = b.width;
                        guard.height = b.height;
                        guard.binding = b.binding_id.clone();
                        guard.window_start = Some(Instant::now());
                        guard.window_frames = 0;
                        guard.window_bytes = 0;
                    }
                    while current() {
                        let deadline = Instant::now()
                            .checked_add(timeout)
                            .context("Camera timeout out of range")?;
                        let ReadFrame::Frame(frame) = stream.read(Some(deadline))? else {
                            break;
                        };
                        let b = &stream.binding;
                        let payload_len = frame.pixels.len() as u64;
                        let mut fmp4_init_update: Option<(u64, Bytes, Option<String>)> = None;
                        if let Some(m) = muxer.as_mut()
                            && let Some(frag) = m.push_annex_b(&frame.pixels, frame.keyframe)
                        {
                            let init_bytes = m.init_segment().map(Bytes::copy_from_slice);
                            let codec_str = m.rfc6381_codec().map(str::to_owned);
                            let init_gen = m.init_generation();
                            if let Some(init) = init_bytes.as_ref() {
                                fmp4_init_update =
                                    Some((init_gen, init.clone(), codec_str.clone()));
                            }
                            let _ = worker_fmp4.send(EncodedChunk {
                                keyframe: frame.keyframe,
                                init_generation: init_gen,
                                init_segment: init_bytes,
                                codec: codec_str,
                                fragment: Bytes::from(frag),
                            });
                        }
                        if format == Format::Mjpeg && worker_mjpeg.receiver_count() > 0 {
                            let _ = worker_mjpeg.send(Bytes::copy_from_slice(&frame.pixels));
                        }
                        let now = Instant::now();
                        let mut guard = worker_state.lock().unwrap_or_else(|e| e.into_inner());
                        guard.frames_total = guard.frames_total.saturating_add(1);
                        if let Some(skipped) = frame.skipped {
                            guard.dropped_total =
                                guard.dropped_total.saturating_add(u64::from(skipped));
                        }
                        if frame.keyframe {
                            guard.keyframes_total = guard.keyframes_total.saturating_add(1);
                        }
                        guard.window_frames = guard.window_frames.saturating_add(1);
                        guard.window_bytes = guard.window_bytes.saturating_add(payload_len);
                        if let Some(start) = guard.window_start {
                            let dt = now.duration_since(start).as_secs_f64();
                            if dt >= 1.0 {
                                guard.fps =
                                    (f64::from(guard.window_frames) / dt * 10.0).round() / 10.0;
                                guard.bitrate_kbps =
                                    ((guard.window_bytes as f64 * 8.0) / (dt * 1000.0) * 10.0)
                                        .round()
                                        / 10.0;
                                guard.window_start = Some(now);
                                guard.window_frames = 0;
                                guard.window_bytes = 0;
                            }
                        }
                        if let Some((init_gen, init, codec_str)) = fmp4_init_update {
                            guard.fmp4_init_gen = init_gen;
                            guard.fmp4_init = Some(init);
                            guard.fmp4_codec = codec_str;
                        }
                        guard.latest = Some((
                            now,
                            Arc::new(CameraFrame {
                                format,
                                width: b.width,
                                height: b.height,
                                stride: b.stride,
                                sequence: frame.sequence,
                                received: frame.received,
                                binding: b.binding_id.clone(),
                                payload: frame.pixels,
                            }),
                        ));
                        guard.generation = guard.generation.wrapping_add(1);
                        worker_changed.notify_all();
                    }
                    Ok(())
                })();
                {
                    let mut guard = worker_state.lock().unwrap_or_else(|e| e.into_inner());
                    guard.latest = None;
                    guard.connected = false;
                    guard.fmp4_init = None;
                    guard.fmp4_codec = None;
                    guard.fmp4_init_gen = 0;
                    guard.generation = guard.generation.wrapping_add(1);
                    worker_changed.notify_all();
                }
                if let Err(error) = result {
                    eprintln!("Camera preview: {error:#}");
                    thread::sleep(timeout.min(MAX_ERROR_BACKOFF));
                }
            }
        })?;
        Ok(Self {
            state,
            changed,
            fmp4_tx,
            mjpeg_tx,
            timeout,
        })
    }

    fn health(&self) -> Value {
        let guard = self.state.lock().unwrap_or_else(|e| e.into_inner());
        json!({
            "connected": guard.connected,
            "codec": guard.format.map(Format::name),
            "rfc6381_codec": guard.fmp4_codec,
            "width": guard.width,
            "height": guard.height,
            "binding": guard.binding,
            "fps": guard.fps,
            "bitrate_kbps": guard.bitrate_kbps,
            "frames_total": guard.frames_total,
            "dropped_total": guard.dropped_total,
            "keyframes_total": guard.keyframes_total,
            "fmp4_ready": guard.fmp4_init.is_some(),
        })
    }

    fn snapshot(&self, deadline: Instant) -> Option<Arc<CameraFrame>> {
        let mut state = self.state.lock().unwrap_or_else(|e| e.into_inner());
        state.viewed = Some(Instant::now());
        self.changed.notify_all();
        if let Some((arrived, frame)) = &state.latest
            && arrived.elapsed() < self.timeout
        {
            return Some(Arc::clone(frame));
        }
        let before = state.generation;
        let wait = deadline.saturating_duration_since(Instant::now());
        if wait.is_zero() {
            return None;
        }
        let (state, _) = self
            .changed
            .wait_timeout_while(state, wait, |current| current.generation == before)
            .unwrap_or_else(|e| e.into_inner());
        let (arrived, frame) = state.latest.as_ref()?;
        (arrived.elapsed() < self.timeout).then(|| Arc::clone(frame))
    }

    fn snapshot_response(&self, deadline: Instant) -> HttpResponse {
        let Some(frame) = self.snapshot(deadline) else {
            return problem(503, "Waiting for a current camera frame.");
        };
        let (content_type, body) = match frame.format {
            Format::Mjpeg => ("image/jpeg", frame.payload.clone()),
            Format::Nv12 => ("application/octet-stream", frame.payload.clone()),
            Format::H264 | Format::H265 => {
                // Hardware H.264/H.265 stream uses MSE fMP4 at /api/media/camera/video.mp4.
                return reply(204, "application/octet-stream", Vec::new())
                    .with_header("X-Camera-Format", frame.format.name())
                    .with_header("X-Camera-Width", frame.width.to_string())
                    .with_header("X-Camera-Height", frame.height.to_string())
                    .with_header("X-Camera-Sequence", frame.sequence.to_string())
                    .with_header("X-Camera-Received-Ns", frame.received.to_string())
                    .with_header("X-Camera-Binding", frame.binding.clone());
            }
        };
        reply(200, content_type, body)
            .with_header("X-Camera-Format", frame.format.name())
            .with_header("X-Camera-Width", frame.width.to_string())
            .with_header("X-Camera-Height", frame.height.to_string())
            .with_header("X-Camera-Stride", frame.stride.to_string())
            .with_header("X-Camera-Sequence", frame.sequence.to_string())
            .with_header("X-Camera-Received-Ns", frame.received.to_string())
            .with_header("X-Camera-Binding", frame.binding.clone())
    }

    fn stream_fmp4(&self, deadline: Instant) -> ResponseAction {
        let Some(slot) = StreamSlot::try_acquire() else {
            return ResponseAction::Reply(problem(503, "Maximum live video streams reached."));
        };
        // Wake camera worker and wait briefly for fMP4 init segment if H.264/H.265.
        let (init, init_gen, codec_header) = {
            let mut guard = self.state.lock().unwrap_or_else(|e| e.into_inner());
            guard.viewed = Some(Instant::now());
            self.changed.notify_all();
            if guard.fmp4_init.is_none() {
                let wait = deadline.saturating_duration_since(Instant::now());
                if !wait.is_zero() {
                    let (g, _) = self
                        .changed
                        .wait_timeout_while(guard, wait, |s| s.fmp4_init.is_none())
                        .unwrap_or_else(|e| e.into_inner());
                    guard = g;
                }
            }
            (
                guard.fmp4_init.clone(),
                guard.fmp4_init_gen,
                guard.fmp4_codec.clone(),
            )
        };
        let Some(init) = init else {
            return ResponseAction::Reply(problem(
                503,
                "Hardware H.265/H.264 fMP4 stream is unavailable on this camera.",
            ));
        };
        let mut headers = Vec::new();
        if let Some(codec) = codec_header.as_ref() {
            headers.push(("X-Camera-Codec".to_owned(), codec.clone()));
        }
        let mut sub = self.fmp4_tx.subscribe();
        let (tx, rx) = mpsc::channel::<Bytes>(16);
        let state = Arc::clone(&self.state);
        tokio::spawn(async move {
            let _slot = slot;
            if tx.send(init).await.is_err() {
                return;
            }
            let mut synced_keyframe = false;
            let mut current_init_gen = init_gen;
            let current_codec = codec_header;
            loop {
                match sub.recv().await {
                    Ok(chunk) => {
                        if chunk.init_generation != current_init_gen {
                            if chunk.codec != current_codec {
                                // Codec profile/level changed; end stream so MSE re-initializes
                                // its SourceBuffer with the updated X-Camera-Codec header.
                                break;
                            }
                            if !chunk.keyframe {
                                synced_keyframe = false;
                                continue;
                            }
                            if let Some(new_init) = chunk.init_segment
                                && tx.send(new_init).await.is_err()
                            {
                                break;
                            }
                            current_init_gen = chunk.init_generation;
                            synced_keyframe = true;
                        } else if !synced_keyframe {
                            if !chunk.keyframe {
                                continue;
                            }
                            synced_keyframe = true;
                        }
                        if let Ok(mut g) = state.lock() {
                            g.viewed = Some(Instant::now());
                        }
                        if tx.send(chunk.fragment).await.is_err() {
                            break;
                        }
                    }
                    Err(broadcast::error::RecvError::Lagged(_)) => {
                        synced_keyframe = false;
                    }
                    Err(broadcast::error::RecvError::Closed) => break,
                }
            }
        });
        ResponseAction::Stream {
            content_type: "video/mp4".into(),
            headers,
            rx,
        }
    }

    fn stream_mjpeg(&self) -> ResponseAction {
        let Some(slot) = StreamSlot::try_acquire() else {
            return ResponseAction::Reply(problem(503, "Maximum live video streams reached."));
        };
        {
            let mut guard = self.state.lock().unwrap_or_else(|e| e.into_inner());
            guard.viewed = Some(Instant::now());
            self.changed.notify_all();
        }
        let mut sub = self.mjpeg_tx.subscribe();
        let (tx, rx) = mpsc::channel::<Bytes>(8);
        let state = Arc::clone(&self.state);
        tokio::spawn(async move {
            let _slot = slot;
            loop {
                match sub.recv().await {
                    Ok(jpeg) => {
                        if let Ok(mut g) = state.lock() {
                            g.viewed = Some(Instant::now());
                        }
                        let mut part = Vec::with_capacity(jpeg.len() + 96);
                        let header = format!(
                            "--frame\r\nContent-Type: image/jpeg\r\nContent-Length: {}\r\n\r\n",
                            jpeg.len()
                        );
                        part.extend_from_slice(header.as_bytes());
                        part.extend_from_slice(&jpeg);
                        part.extend_from_slice(b"\r\n");
                        if tx.send(Bytes::from(part)).await.is_err() {
                            break;
                        }
                    }
                    Err(broadcast::error::RecvError::Lagged(_)) => {}
                    Err(broadcast::error::RecvError::Closed) => break,
                }
            }
        });
        ResponseAction::Stream {
            content_type: "multipart/x-mixed-replace; boundary=frame".into(),
            headers: Vec::new(),
            rx,
        }
    }
}
