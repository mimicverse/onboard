// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use std::{
    io::{Cursor, Read},
    sync::{
        Arc, Mutex,
        mpsc::{self, SyncSender},
    },
    thread,
    time::{Duration, Instant},
};

use anyhow::{Context, Result};
use onboard_operator_client::camera::{Config, Format, ReadFrame};
use tiny_http::{Response, ResponseBox, StatusCode};

use crate::{
    http_lane::{self, http_header, problem, response_headers},
    model::Model,
};

pub fn start(
    binding: http_lane::Binding,
    console_origin: String,
    instance: std::sync::Arc<str>,
    camera: Option<Config>,
    model: Option<std::sync::Arc<Model>>,
    timeout: Duration,
) -> Result<String> {
    let preview = camera
        .map(|config| Preview::start(config, timeout))
        .transpose()?;
    http_lane::start(
        "console-media",
        binding,
        console_origin,
        instance,
        timeout,
        move |request, deadline| {
            response(request.path, preview.as_ref(), model.as_deref(), deadline)
        },
    )
}

fn response(
    path: &str,
    preview: Option<&Preview>,
    model: Option<&Model>,
    deadline: Instant,
) -> ResponseBox {
    if path == http_lane::CAMERA_PATH {
        let Some(preview) = preview else {
            return problem(404, "Camera preview is unavailable.").boxed();
        };
        let Some(frame) = preview.snapshot() else {
            return problem(503, "Waiting for a current camera frame.").boxed();
        };
        let metadata = [
            ("X-Camera-Width", frame.width.to_string()),
            ("X-Camera-Height", frame.height.to_string()),
            ("X-Camera-Stride", frame.stride.to_string()),
            ("X-Camera-Sequence", frame.sequence.to_string()),
            ("X-Camera-Received-Ns", frame.received.to_string()),
            ("X-Camera-Binding", frame.binding.clone()),
        ];
        let exposed = metadata.each_ref().map(|(name, _)| *name).join(", ");
        let size = frame.pixels.len();
        let content_type = match frame.format {
            Format::Nv12 => "application/octet-stream",
            Format::Mjpeg => "image/jpeg",
        };
        let headers = response_headers(content_type)
            .into_iter()
            .chain(metadata.map(|(name, value)| http_header(name, &value)))
            .chain([http_header("Access-Control-Expose-Headers", &exposed)])
            .collect();
        return Response::new(
            StatusCode(200),
            headers,
            Cursor::new(FrameBody(frame)),
            Some(size),
            None,
        )
        .boxed();
    }

    let Some(asset) =
        model.and_then(|model| model.asset(path.strip_prefix(http_lane::MODEL_PATH)?, deadline))
    else {
        return problem(404, "This preview asset is unavailable.").boxed();
    };
    match asset {
        Ok((content_type, body, size)) => Response::new(
            StatusCode(200),
            response_headers(content_type),
            body,
            Some(size),
            None,
        ),
        Err(error) => {
            eprintln!("Open robot preview asset: {error:#}");
            problem(503, "Could not open the preview asset.").boxed()
        }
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
    pixels: Vec<u8>,
}

struct Preview {
    demand: SyncSender<()>,
    state: Arc<Mutex<PreviewState>>,
    timeout: Duration,
}

#[derive(Default)]
struct PreviewState {
    viewed: Option<Instant>,
    latest: Option<(Instant, Arc<CameraFrame>)>,
}

impl Preview {
    fn start(config: Config, timeout: Duration) -> Result<Self> {
        let state = Arc::new(Mutex::new(PreviewState::default()));
        let (demand, views) = mpsc::sync_channel(1);
        let worker_state = state.clone();
        thread::Builder::new()
            .name("console-camera".into())
            .spawn(move || {
                while views.recv().is_ok() {
                    let current = || {
                        worker_state
                            .lock()
                            .unwrap()
                            .viewed
                            .is_some_and(|viewed| viewed.elapsed() < timeout)
                    };
                    if !current() {
                        continue;
                    }
                    let result = (|| -> Result<()> {
                        let mut stream = config.subscribe(None)?;
                        while current() {
                            let deadline = Instant::now()
                                .checked_add(timeout)
                                .context("Camera timeout out of range")?;
                            let ReadFrame::Frame(frame) = stream.read(Some(deadline))? else {
                                break;
                            };
                            let binding = &stream.binding;
                            worker_state.lock().unwrap().latest = Some((
                                Instant::now(),
                                Arc::new(CameraFrame {
                                    format: binding.format,
                                    width: binding.width,
                                    height: binding.height,
                                    stride: binding.stride,
                                    sequence: frame.sequence,
                                    received: frame.received,
                                    binding: binding.binding_id.clone(),
                                    pixels: frame.pixels,
                                }),
                            ));
                        }
                        Ok(())
                    })();
                    worker_state.lock().unwrap().latest = None;
                    if let Err(error) = result {
                        eprintln!("Camera preview: {error:#}");
                    }
                    thread::sleep(timeout);
                }
            })?;
        Ok(Self {
            demand,
            state,
            timeout,
        })
    }

    fn snapshot(&self) -> Option<Arc<CameraFrame>> {
        let mut state = self.state.lock().unwrap();
        state.viewed = Some(Instant::now());
        let _ = self.demand.try_send(());
        let (arrived, frame) = state.latest.as_ref()?;
        (arrived.elapsed() < self.timeout).then(|| frame.clone())
    }
}

struct FrameBody(Arc<CameraFrame>);

impl AsRef<[u8]> for FrameBody {
    fn as_ref(&self) -> &[u8] {
        &self.0.pixels
    }
}

pub type AssetBody = Box<dyn Read + Send>;
