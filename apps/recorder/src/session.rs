// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Multi-topic chunked MCAP session recorder with typed Protobuf schemas,
//! disk-space reserve guard, automatic segment rotation, and atomic metadata sidecar.

use std::{
    collections::BTreeMap,
    fs::{self, File},
    io::Write,
    path::{Path, PathBuf},
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, AtomicUsize, Ordering},
        mpsc,
    },
    thread,
    time::{Duration, Instant, SystemTime, UNIX_EPOCH},
};

use anyhow::{Context, Result, ensure};
use mcap::records::MessageHeader;
use onboard_operator_client::{
    ControlClient, ObservationEnd, audio,
    camera::{Config as CameraConfig, ReadFrame},
    tactile::{Config as TactileConfig, Kind as TactileKind},
};
use onboard_robot_control_sdk::{JointObservation, Observation};
use prost::Message;
use prost_reflect::{DynamicMessage, MessageDescriptor, Value};
use prost_types::field_descriptor_proto::{Label, Type};
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use tempfile::NamedTempFile;

use crate::{
    archive::{
        Archive, StagedArchive, available_bytes, protobuf_type, record_descriptor_labeled,
        sync_directory,
    },
    stop,
};

const DEFAULT_CHUNK_BYTES: u64 = 256 * 1024;
const DEFAULT_MAX_SEGMENT_BYTES: u64 = 512 * 1024 * 1024;
const DEFAULT_MIN_FREE_BYTES: u64 = 256 * 1024 * 1024;
const CHANNEL_CAPACITY: usize = 256;
const TACTILE_POLL_INTERVAL: Duration = Duration::from_millis(20);

pub struct CameraSource {
    pub socket: PathBuf,
    pub stream: String,
    pub sensor: String,
    pub max_frame: usize,
}

pub struct TactileSource {
    pub kind: TactileKind,
    pub socket: PathBuf,
    pub stream: String,
    pub bus: u32,
    pub address: u16,
}

pub struct SessionConfig {
    pub output_dir: PathBuf,
    pub observations: Option<PathBuf>,
    pub cameras: Vec<CameraSource>,
    pub tactiles: Vec<TactileSource>,
    pub audio_socket: Option<PathBuf>,
    pub io_timeout: Duration,
    pub chunk_bytes: u64,
    pub max_segment_bytes: u64,
    pub min_free_bytes: u64,
}

impl SessionConfig {
    pub fn with_defaults(output_dir: PathBuf) -> Self {
        Self {
            output_dir,
            observations: None,
            cameras: Vec::new(),
            tactiles: Vec::new(),
            audio_socket: None,
            io_timeout: Duration::from_secs(2),
            chunk_bytes: DEFAULT_CHUNK_BYTES,
            max_segment_bytes: DEFAULT_MAX_SEGMENT_BYTES,
            min_free_bytes: DEFAULT_MIN_FREE_BYTES,
        }
    }
}

struct TopicSpec {
    topic: String,
    message_type: &'static str,
    descriptor: Vec<u8>,
    metadata: BTreeMap<String, String>,
}

struct StampedRecord {
    topic: String,
    sequence: u32,
    time_ns: u64,
    payload: Vec<u8>,
}

const PENDING_SEGMENT_JOURNAL: &str = ".pending-segment.json";

#[derive(Clone, Debug, Deserialize, Eq, PartialEq, Serialize)]
struct SegmentSummary {
    file: String,
    bytes: u64,
    sha256: String,
    messages: u64,
    first_time_ns: Option<u64>,
    last_time_ns: Option<u64>,
}

#[derive(Clone, Debug, Deserialize, Serialize)]
struct SourceReport {
    source: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    started_unix_ms: Option<u64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    ended_unix_ms: Option<u64>,
    samples: u64,
    status: String,
    stop_reason: String,
}

#[derive(Debug, Deserialize, Serialize)]
struct SessionMetadata {
    schema_version: u32,
    status: String,
    created_unix_ms: u64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    sealed_unix_ms: Option<u64>,
    chunk_bytes: u64,
    max_segment_bytes: u64,
    min_free_bytes: u64,
    end_reason: String,
    topics: BTreeMap<String, u64>,
    gaps: u64,
    segments: Vec<SegmentSummary>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    sources: Vec<SourceReport>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    source_startup_errors: Vec<String>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    errors: Vec<String>,
}

struct Schemas {
    joints_desc: Vec<u8>,
    joints: MessageDescriptor,
    imu_desc: Vec<u8>,
    imu: MessageDescriptor,
    gimbal_desc: Vec<u8>,
    gimbal: MessageDescriptor,
    tactile_desc: Vec<u8>,
    tactile: MessageDescriptor,
    audio_desc: Vec<u8>,
    audio: MessageDescriptor,
    gap_desc: Vec<u8>,
    gap: MessageDescriptor,
    camera_desc: Vec<u8>,
    camera: MessageDescriptor,
}

impl Schemas {
    fn build() -> Result<Self> {
        let joints_desc = record_descriptor_labeled(
            "onboard/recorder/v1/joints.proto",
            "JointStateSample",
            &[
                (1, "observed_ns", Label::Optional, Type::Uint64),
                (2, "synchronized", Label::Optional, Type::Bool),
                (3, "axis_id", Label::Repeated, Type::Uint32),
                (4, "name", Label::Repeated, Type::String),
                (5, "position_rad", Label::Repeated, Type::Double),
                (6, "velocity_rad_per_s", Label::Repeated, Type::Double),
                (7, "voltage_v", Label::Repeated, Type::Double),
                (8, "current_a", Label::Repeated, Type::Double),
                (9, "temperature_c", Label::Repeated, Type::Double),
                (10, "torque_enabled", Label::Repeated, Type::Bool),
                (11, "alarm", Label::Repeated, Type::Bool),
            ],
        );
        let imu_desc = record_descriptor_labeled(
            "onboard/recorder/v1/imu.proto",
            "ImuSample",
            &[
                (1, "observed_ns", Label::Optional, Type::Uint64),
                (
                    2,
                    "angular_velocity_rad_per_s",
                    Label::Repeated,
                    Type::Double,
                ),
                (3, "projected_gravity", Label::Repeated, Type::Double),
                (4, "orientation_wxyz", Label::Repeated, Type::Double),
            ],
        );
        let gimbal_desc = record_descriptor_labeled(
            "onboard/recorder/v1/gimbal.proto",
            "GimbalSample",
            &[
                (1, "observed_ns", Label::Optional, Type::Uint64),
                (2, "state", Label::Optional, Type::Uint32),
                (3, "fault", Label::Optional, Type::Uint32),
                (4, "calibrated_mask", Label::Optional, Type::Uint32),
                (5, "uptime_ms", Label::Optional, Type::Uint32),
                (6, "yaw_deg", Label::Optional, Type::Float),
                (7, "pitch_deg", Label::Optional, Type::Float),
                (8, "roll_deg", Label::Optional, Type::Float),
                (9, "yaw_rate_deg_per_s", Label::Optional, Type::Float),
                (10, "roll_rate_deg_per_s", Label::Optional, Type::Float),
            ],
        );
        let tactile_desc = record_descriptor_labeled(
            "onboard/recorder/v1/tactile.proto",
            "TactileSample",
            &[
                (1, "observed_ns", Label::Optional, Type::Uint64),
                (2, "kind", Label::Optional, Type::String),
                (3, "pressed_mask", Label::Optional, Type::Uint32),
                (4, "filtered", Label::Repeated, Type::Uint32),
                (5, "baseline", Label::Repeated, Type::Uint32),
                (6, "delta", Label::Repeated, Type::Sint32),
                (7, "pressure_raw", Label::Optional, Type::Sint32),
                (8, "pressure_mv", Label::Optional, Type::Double),
                (9, "pressure_newtons", Label::Optional, Type::Double),
                (10, "strength_state", Label::Optional, Type::String),
                (11, "strength_observed_ns", Label::Optional, Type::Uint64),
                (12, "touch_mask", Label::Optional, Type::Uint32),
                (13, "out_of_range_mask", Label::Optional, Type::Uint32),
                (14, "over_current", Label::Optional, Type::Bool),
                (15, "raw", Label::Repeated, Type::Uint32),
                (16, "lost_events", Label::Optional, Type::Uint64),
            ],
        );
        let audio_desc = record_descriptor_labeled(
            "onboard/recorder/v1/audio.proto",
            "AudioChunk",
            &[
                (1, "observed_ns", Label::Optional, Type::Uint64),
                (2, "rate_hz", Label::Optional, Type::Uint32),
                (3, "channels", Label::Optional, Type::Uint32),
                (4, "peak", Label::Optional, Type::Float),
                (5, "rms", Label::Optional, Type::Float),
                (6, "pcm_s16le", Label::Optional, Type::Bytes),
            ],
        );
        let gap_desc = record_descriptor_labeled(
            "onboard/recorder/v1/gap.proto",
            "GapEvent",
            &[
                (1, "topic", Label::Optional, Type::String),
                (2, "first_missing", Label::Optional, Type::Uint64),
                (3, "last_missing", Label::Optional, Type::Uint64),
            ],
        );
        let camera_desc = crate::camera::descriptor_set();
        Ok(Self {
            joints: protobuf_type("onboard.recorder.v1.JointStateSample", &joints_desc)?,
            joints_desc,
            imu: protobuf_type("onboard.recorder.v1.ImuSample", &imu_desc)?,
            imu_desc,
            gimbal: protobuf_type("onboard.recorder.v1.GimbalSample", &gimbal_desc)?,
            gimbal_desc,
            tactile: protobuf_type("onboard.recorder.v1.TactileSample", &tactile_desc)?,
            tactile_desc,
            audio: protobuf_type("onboard.recorder.v1.AudioChunk", &audio_desc)?,
            audio_desc,
            gap: protobuf_type("onboard.recorder.v1.GapEvent", &gap_desc)?,
            gap_desc,
            camera: protobuf_type(crate::camera::MESSAGE, &camera_desc)?,
            camera_desc,
        })
    }
}

pub fn record_session(config: SessionConfig) -> Result<()> {
    let signal_fd = stop::signal()?;
    let stop_flag = Arc::new(AtomicBool::new(false));
    let signal_stop = Arc::clone(&stop_flag);
    let signal_watcher = thread::Builder::new()
        .name("recorder-stop-watch".into())
        .spawn(move || {
            use std::os::fd::AsRawFd;
            let mut pfd = libc::pollfd {
                fd: signal_fd.as_raw_fd(),
                events: libc::POLLIN,
                revents: 0,
            };
            while !signal_stop.load(Ordering::Acquire) {
                // SAFETY: `pfd` points to one valid pollfd struct for the duration of poll.
                let rc = unsafe { libc::poll(&raw mut pfd, 1, 100) };
                if rc > 0 && (pfd.revents & libc::POLLIN) != 0 {
                    signal_stop.store(true, Ordering::Release);
                    break;
                }
            }
        })?;
    let result = record_session_with_stop(config, Arc::clone(&stop_flag));
    stop_flag.store(true, Ordering::Release);
    let _ = signal_watcher.join();
    result
}

pub fn record_session_with_stop(config: SessionConfig, stop_flag: Arc<AtomicBool>) -> Result<()> {
    record_session_with_disk_check(config, stop_flag, available_bytes)
}

fn record_session_with_disk_check<F>(
    config: SessionConfig,
    stop_flag: Arc<AtomicBool>,
    check_free_bytes: F,
) -> Result<()>
where
    F: FnMut(&Path) -> Result<u64>,
{
    record_session_with_hooks(config, stop_flag, check_free_bytes, |name, f| {
        thread::Builder::new().name(name).spawn(f)
    })
}

fn unix_ms_now() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_millis() as u64
}

#[derive(Default)]
struct SourceStartup {
    connected: AtomicUsize,
    errors: Mutex<Vec<String>>,
    reports: Mutex<BTreeMap<String, SourceReport>>,
}

impl SourceStartup {
    fn record_connected(&self, label: &str) -> u64 {
        self.connected.fetch_add(1, Ordering::AcqRel);
        let started = unix_ms_now();
        self.reports
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .insert(
                label.to_owned(),
                SourceReport {
                    source: label.to_owned(),
                    started_unix_ms: Some(started),
                    ended_unix_ms: None,
                    samples: 0,
                    status: "recording".to_owned(),
                    stop_reason: String::new(),
                },
            );
        started
    }

    fn record_error(&self, label: &str, err: impl std::fmt::Display) {
        let message = format!("{err}");
        self.errors
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .push(format!("{label}: {message}"));
        self.reports
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .insert(
                label.to_owned(),
                SourceReport {
                    source: label.to_owned(),
                    started_unix_ms: None,
                    ended_unix_ms: Some(unix_ms_now()),
                    samples: 0,
                    status: "failed".to_owned(),
                    stop_reason: format!("startup_error: {message}"),
                },
            );
    }

    fn record_finished(&self, label: &str, samples: u64, status: &str, stop_reason: String) {
        let ended = unix_ms_now();
        let mut guard = self.reports.lock().unwrap_or_else(|e| e.into_inner());
        let entry = guard
            .entry(label.to_owned())
            .or_insert_with(|| SourceReport {
                source: label.to_owned(),
                started_unix_ms: None,
                ended_unix_ms: None,
                samples: 0,
                status: status.to_owned(),
                stop_reason: String::new(),
            });
        entry.ended_unix_ms = Some(ended);
        entry.samples = samples;
        entry.status = status.to_owned();
        entry.stop_reason = stop_reason;
    }

    fn reports_sorted(&self) -> Vec<SourceReport> {
        self.reports
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .values()
            .cloned()
            .collect()
    }
}

fn record_session_with_hooks<F, S>(
    config: SessionConfig,
    stop_flag: Arc<AtomicBool>,
    mut check_free_bytes: F,
    mut spawn_worker: S,
) -> Result<()>
where
    F: FnMut(&Path) -> Result<u64>,
    S: FnMut(String, Box<dyn FnOnce() + Send + 'static>) -> std::io::Result<thread::JoinHandle<()>>,
{
    ensure!(
        config.observations.is_some()
            || !config.cameras.is_empty()
            || !config.tactiles.is_empty()
            || config.audio_socket.is_some(),
        "record-session requires at least one source (--observations, --camera, --tactile, or --audio)"
    );
    if config.output_dir.exists() {
        reconcile_session_dir(&config.output_dir)?;
    }
    let metadata_path = config.output_dir.join("session_metadata.json");
    ensure!(
        !metadata_path.exists(),
        "Session metadata already exists at {}; choose a fresh output directory",
        metadata_path.display()
    );
    fs::create_dir_all(&config.output_dir)
        .with_context(|| format!("Create session directory {}", config.output_dir.display()))?;
    ensure!(
        check_free_bytes(&config.output_dir)? >= config.min_free_bytes,
        "Insufficient free disk space below configured reserve ({} bytes)",
        config.min_free_bytes
    );

    let created_unix_ms = unix_ms_now();
    let schemas = Arc::new(Schemas::build()?);
    let startup = Arc::new(SourceStartup::default());
    let (tx, rx) = mpsc::sync_channel::<StampedRecord>(CHANNEL_CAPACITY);
    let (spec_tx, spec_rx) = mpsc::channel::<TopicSpec>();
    let mut workers: Vec<thread::JoinHandle<()>> = Vec::new();
    let mut topic_specs: BTreeMap<String, TopicSpec> = BTreeMap::new();
    let mut topic_counts: BTreeMap<String, u64> = BTreeMap::new();
    let mut gap_count = 0u64;
    let mut segments = Vec::new();
    let mut segment_index = 0u32;
    let mut end_reason = "recorder_stopped".to_owned();
    let mut last_disk_check: Option<Instant> = None;
    let mut active: Option<ActiveSegment> = None;
    let mut metadata_created = false;

    let persist_manifest = |created: &mut bool,
                            status: &str,
                            sealed_unix_ms: Option<u64>,
                            end_reason: &str,
                            topic_counts: &BTreeMap<String, u64>,
                            gap_count: u64,
                            segments: &[SegmentSummary],
                            sources: Vec<SourceReport>,
                            source_startup_errors: Vec<String>,
                            errors: Vec<String>|
     -> Result<()> {
        let metadata = SessionMetadata {
            schema_version: 1,
            status: status.to_owned(),
            created_unix_ms,
            sealed_unix_ms,
            chunk_bytes: config.chunk_bytes,
            max_segment_bytes: config.max_segment_bytes,
            min_free_bytes: config.min_free_bytes,
            end_reason: end_reason.to_owned(),
            topics: topic_counts.clone(),
            gaps: gap_count,
            segments: segments
                .iter()
                .map(|s| SegmentSummary {
                    file: s.file.clone(),
                    bytes: s.bytes,
                    sha256: s.sha256.clone(),
                    messages: s.messages,
                    first_time_ns: s.first_time_ns,
                    last_time_ns: s.last_time_ns,
                })
                .collect(),
            sources,
            source_startup_errors,
            errors,
        };
        if !*created {
            write_atomic_json(&metadata_path, &metadata)?;
            *created = true;
        } else {
            write_atomic_json_replace(&metadata_path, &metadata)?;
        }
        Ok(())
    };

    let run_result: Result<()> = (|| {
        let mut tx_slot = Some(tx);
        let mut spec_tx_slot = Some(spec_tx);

        if let Some(obs_socket) = config.observations.clone() {
            let tx = tx_slot.as_ref().unwrap().clone();
            let spec_tx = spec_tx_slot.as_ref().unwrap().clone();
            let stop = Arc::clone(&stop_flag);
            let schemas = Arc::clone(&schemas);
            let startup = Arc::clone(&startup);
            let timeout = config.io_timeout;
            workers.push(spawn_worker(
                "rec-observations".into(),
                Box::new(move || {
                    run_observations(&obs_socket, timeout, stop, schemas, spec_tx, tx, startup)
                }),
            )?);
        }

        for cam in &config.cameras {
            let tx = tx_slot.as_ref().unwrap().clone();
            let spec_tx = spec_tx_slot.as_ref().unwrap().clone();
            let stop = Arc::clone(&stop_flag);
            let schemas = Arc::clone(&schemas);
            let startup = Arc::clone(&startup);
            let timeout = config.io_timeout;
            let socket = cam.socket.clone();
            let stream = cam.stream.clone();
            let sensor = cam.sensor.clone();
            let max_frame = cam.max_frame;
            workers.push(spawn_worker(
                format!("rec-cam-{stream}"),
                Box::new(move || {
                    run_camera(
                        &socket, &stream, &sensor, max_frame, timeout, stop, schemas, spec_tx, tx,
                        startup,
                    )
                }),
            )?);
        }

        for tac in &config.tactiles {
            let tx = tx_slot.as_ref().unwrap().clone();
            let spec_tx = spec_tx_slot.as_ref().unwrap().clone();
            let stop = Arc::clone(&stop_flag);
            let schemas = Arc::clone(&schemas);
            let startup = Arc::clone(&startup);
            let timeout = config.io_timeout;
            let kind = tac.kind;
            let socket = tac.socket.clone();
            let stream = tac.stream.clone();
            let bus = tac.bus;
            let address = tac.address;
            workers.push(spawn_worker(
                format!("rec-tac-{stream}"),
                Box::new(move || {
                    run_tactile(
                        kind, &socket, &stream, bus, address, timeout, stop, schemas, spec_tx, tx,
                        startup,
                    )
                }),
            )?);
        }

        if let Some(audio_socket) = config.audio_socket.clone() {
            let tx = tx_slot.as_ref().unwrap().clone();
            let spec_tx = spec_tx_slot.as_ref().unwrap().clone();
            let stop = Arc::clone(&stop_flag);
            let schemas = Arc::clone(&schemas);
            let startup = Arc::clone(&startup);
            let timeout = config.io_timeout;
            workers.push(spawn_worker(
                "rec-audio".into(),
                Box::new(move || {
                    run_audio(&audio_socket, timeout, stop, schemas, spec_tx, tx, startup)
                }),
            )?);
        }
        drop(tx_slot.take());
        drop(spec_tx_slot.take());

        loop {
            while let Ok(spec) = spec_rx.try_recv() {
                let topic = spec.topic.clone();
                topic_specs.entry(topic.clone()).or_insert(spec);
                if let Some(seg) = active.as_mut()
                    && let Some(spec) = topic_specs.get(&topic)
                {
                    seg.ensure_channel(spec)?;
                }
            }
            match rx.recv_timeout(Duration::from_millis(50)) {
                Ok(record) => {
                    if last_disk_check.is_none_or(|at| at.elapsed() >= Duration::from_secs(1)) {
                        last_disk_check = Some(Instant::now());
                        if check_free_bytes(&config.output_dir)? < config.min_free_bytes {
                            end_reason = "disk_reserve_reached".to_owned();
                            stop_flag.store(true, Ordering::Release);
                            break;
                        }
                    }
                    if record.topic == "/recorder/gaps" {
                        gap_count = gap_count.saturating_add(1);
                    }
                    while let Ok(spec) = spec_rx.try_recv() {
                        let topic = spec.topic.clone();
                        topic_specs.entry(topic.clone()).or_insert(spec);
                        if let Some(seg) = active.as_mut()
                            && let Some(spec) = topic_specs.get(&topic)
                        {
                            seg.ensure_channel(spec)?;
                        }
                    }
                    if active.is_none() {
                        active = Some(ActiveSegment::open(
                            &config.output_dir,
                            segment_index,
                            config.chunk_bytes,
                            &topic_specs,
                        )?);
                    }
                    let seg = active.as_mut().expect("active segment");
                    if let Some(spec) = topic_specs.get(&record.topic) {
                        let channel_id = seg.ensure_channel(spec)?;
                        seg.write(channel_id, &record)?;
                        *topic_counts.entry(record.topic).or_insert(0) += 1;
                    }
                    if seg.written_bytes() >= config.max_segment_bytes {
                        let (staged, summary) = active.take().expect("active segment").stage()?;
                        let journal_path = config.output_dir.join(PENDING_SEGMENT_JOURNAL);
                        publish_staged_segment(
                            staged,
                            summary,
                            &journal_path,
                            &mut segments,
                            crate::archive::sync_output_dir,
                        )?;
                        segment_index = segment_index.saturating_add(1);
                        persist_manifest(
                            &mut metadata_created,
                            "recording",
                            None,
                            &end_reason,
                            &topic_counts,
                            gap_count,
                            &segments,
                            startup.reports_sorted(),
                            Vec::new(),
                            Vec::new(),
                        )?;
                        clear_pending_journal_if_committed(&journal_path, &segments)?;
                    }
                }
                Err(mpsc::RecvTimeoutError::Timeout) => {
                    if stop_flag.load(Ordering::Acquire) {
                        break;
                    }
                }
                Err(mpsc::RecvTimeoutError::Disconnected) => {
                    if !stop_flag.load(Ordering::Acquire) {
                        end_reason = "sources_closed".to_owned();
                    }
                    break;
                }
            }
        }
        Ok(())
    })();

    stop_flag.store(true, Ordering::Release);
    // Always drop channel receivers and join ALL spawned workers — even on partial spawn
    // failures, disk-check errors, or segment write errors — and surface any worker panic.
    drop(rx);
    drop(spec_rx);
    let journal_path = config.output_dir.join(PENDING_SEGMENT_JOURNAL);
    let seal_result = match active.take() {
        Some(seg) => seg.stage().and_then(|(staged, summary)| {
            publish_staged_segment(
                staged,
                summary,
                &journal_path,
                &mut segments,
                crate::archive::sync_output_dir,
            )
        }),
        None => Ok(()),
    };
    let mut panicked_workers = 0usize;
    for worker in workers {
        if worker.join().is_err() {
            panicked_workers += 1;
        }
    }
    let mut errors = Vec::new();
    if let Err(err) = run_result {
        errors.push(format!("{err:#}"));
    }
    if let Err(err) = seal_result {
        errors.push(format!("seal active segment: {err:#}"));
    }
    if panicked_workers > 0 {
        errors.push(format!(
            "Recorder source worker panicked ({panicked_workers} thread(s))"
        ));
    }
    let mut source_startup_errors = startup
        .errors
        .lock()
        .unwrap_or_else(|e| e.into_inner())
        .clone();
    source_startup_errors.sort();
    if startup.connected.load(Ordering::Acquire) == 0 && !source_startup_errors.is_empty() {
        errors.push(format!(
            "All configured recorder sources failed to start: {}",
            source_startup_errors.join("; ")
        ));
    }
    let sources = startup.reports_sorted();
    let any_source_degraded = !source_startup_errors.is_empty()
        || sources.iter().any(|report| report.status != "complete");
    let final_status = if !errors.is_empty() {
        "failed"
    } else if any_source_degraded {
        "partial"
    } else {
        "complete"
    };
    let sealed_unix_ms = unix_ms_now();
    // Always persist terminal metadata if no error occurred OR if any MCAP segment was already
    // published (preventing orphan published segments without a terminal session manifest).
    if errors.is_empty() || !segments.is_empty() || metadata_created {
        match persist_manifest(
            &mut metadata_created,
            final_status,
            Some(sealed_unix_ms),
            &end_reason,
            &topic_counts,
            gap_count,
            &segments,
            sources,
            source_startup_errors,
            errors.clone(),
        ) {
            Ok(()) => {
                if let Err(clear_err) = clear_pending_journal_if_committed(&journal_path, &segments)
                {
                    errors.push(format!("clear pending segment journal: {clear_err:#}"));
                }
            }
            Err(meta_err) => {
                errors.push(format!("write terminal session metadata: {meta_err:#}"));
            }
        }
    }
    ensure!(errors.is_empty(), "{}", errors.join("; "));
    Ok(())
}

struct ActiveSegment {
    path: PathBuf,
    archive: Archive<'static>,
    channels: BTreeMap<String, u16>,
    messages: u64,
    first_time_ns: Option<u64>,
    last_time_ns: Option<u64>,
}

impl ActiveSegment {
    fn open(
        dir: &Path,
        index: u32,
        chunk_bytes: u64,
        specs: &BTreeMap<String, TopicSpec>,
    ) -> Result<Self> {
        let path = dir.join(format!("segment-{index:04}.mcap"));
        let mut archive = Archive::create_chunked(&path, chunk_bytes)?;
        let mut channels = BTreeMap::new();
        for (topic, spec) in specs {
            let id = archive.channel(topic, spec.message_type, &spec.descriptor, &spec.metadata)?;
            channels.insert(topic.clone(), id);
        }
        Ok(Self {
            path,
            archive,
            channels,
            messages: 0,
            first_time_ns: None,
            last_time_ns: None,
        })
    }

    fn ensure_channel(&mut self, spec: &TopicSpec) -> Result<u16> {
        if let Some(&id) = self.channels.get(&spec.topic) {
            return Ok(id);
        }
        let id = self.archive.channel(
            &spec.topic,
            spec.message_type,
            &spec.descriptor,
            &spec.metadata,
        )?;
        self.channels.insert(spec.topic.clone(), id);
        Ok(id)
    }

    fn write(&mut self, channel_id: u16, record: &StampedRecord) -> Result<()> {
        self.archive.write(
            &MessageHeader {
                channel_id,
                sequence: record.sequence,
                log_time: record.time_ns,
                publish_time: record.time_ns,
            },
            &record.payload,
        )?;
        self.messages += 1;
        self.first_time_ns = Some(
            self.first_time_ns
                .map_or(record.time_ns, |min| min.min(record.time_ns)),
        );
        self.last_time_ns = Some(
            self.last_time_ns
                .map_or(record.time_ns, |max| max.max(record.time_ns)),
        );
        Ok(())
    }

    fn written_bytes(&self) -> u64 {
        self.archive.written_bytes()
    }

    /// Finalize, fsync, and hash the staging archive BEFORE publication so no post-publish
    /// open/read failure can ever leave an unhashed orphan segment on disk.
    fn stage(self) -> Result<(crate::archive::StagedArchive, SegmentSummary)> {
        let file_name = self
            .path
            .file_name()
            .and_then(|n| n.to_str())
            .unwrap_or("segment.mcap")
            .to_owned();
        let staged = self.archive.stage_with_digest()?;
        let summary = SegmentSummary {
            file: file_name,
            bytes: staged.bytes(),
            sha256: staged.sha256().to_owned(),
            messages: self.messages,
            first_time_ns: self.first_time_ns,
            last_time_ns: self.last_time_ns,
        };
        Ok((staged, summary))
    }
}

/// Explicit crash-safe publish transaction:
/// `Staged` -> `JournalDurable` -> `Published` (recorded in `segments` immediately once
/// `persist_noclobber` links the file on disk) -> parent directory fsync.
/// Even if directory fsync fails, `segments` already contains the published entry AND the
/// durable journal remains on disk until a manifest containing the identical `(file, bytes, sha256)`
/// entry has been durably persisted.
fn publish_staged_segment<F>(
    staged: StagedArchive,
    summary: SegmentSummary,
    journal_path: &Path,
    segments: &mut Vec<SegmentSummary>,
    sync_dir: F,
) -> Result<()>
where
    F: FnOnce(&Path) -> Result<()>,
{
    write_atomic_json_replace(journal_path, &summary)?;
    let published_path = staged.persist_file()?;
    segments.push(summary);
    sync_dir(&published_path)
}

fn clear_pending_journal(path: &Path) -> Result<()> {
    match fs::remove_file(path) {
        Ok(()) => sync_directory(path.parent().unwrap_or_else(|| Path::new("."))),
        Err(err) if err.kind() == std::io::ErrorKind::NotFound => Ok(()),
        Err(err) => Err(err).with_context(|| format!("Remove journal {}", path.display())),
    }
}

/// Clear `.pending-segment.json` ONLY when either:
/// 1. The durably persisted `segments` list already contains an identical `(file, bytes, sha256)`
///    entry matching the journal, OR
/// 2. The journaled segment file does not exist on disk (failure happened before `persist_file`).
///
/// Otherwise preserve `.pending-segment.json` for startup reconciliation so no published file can
/// ever become orphaned without recovery provenance.
fn clear_pending_journal_if_committed(
    journal_path: &Path,
    persisted_segments: &[SegmentSummary],
) -> Result<()> {
    if !journal_path.exists() {
        return Ok(());
    }
    let pending: SegmentSummary = serde_json::from_slice(
        &fs::read(journal_path)
            .with_context(|| format!("Read pending segment journal {}", journal_path.display()))?,
    )
    .context("Decode pending segment journal before clear")?;
    let dir = journal_path.parent().unwrap_or_else(|| Path::new("."));
    let segment_exists = dir.join(&pending.file).exists();
    let recorded_identical = persisted_segments
        .iter()
        .any(|s| s.file == pending.file && s.bytes == pending.bytes && s.sha256 == pending.sha256);
    if recorded_identical || !segment_exists {
        clear_pending_journal(journal_path)?;
    }
    Ok(())
}

/// Reconcile an interrupted segment publish transaction using `.pending-segment.json`.
///
/// - If the journaled segment was published and matches its committed `(bytes, sha256)`,
///   verifies any existing manifest entry with the same filename matches `(bytes, sha256, messages,
///   first_time_ns, last_time_ns)` (failing closed on mismatch), or rolls forward by recording it
///   in `session_metadata.json`, rebuilding terminal state, and removing the journal only after
///   the manifest is durable.
/// - Idempotent across repeated invocations.
/// - If the segment file does not exist (crash before `persist_file`), removes the stale journal.
/// - If the published segment exists with a mismatched byte count or SHA-256, fails closed.
pub fn reconcile_session_dir(dir: &Path) -> Result<bool> {
    let journal_path = dir.join(PENDING_SEGMENT_JOURNAL);
    if !journal_path.exists() {
        return Ok(false);
    }
    let pending: SegmentSummary = serde_json::from_slice(
        &fs::read(&journal_path)
            .with_context(|| format!("Read pending segment journal {}", journal_path.display()))?,
    )
    .context("Decode pending segment journal")?;
    ensure!(
        Path::new(&pending.file)
            .file_name()
            .and_then(|n| n.to_str())
            == Some(pending.file.as_str()),
        "Pending segment journal contains invalid filename {}",
        pending.file
    );
    let segment_path = dir.join(&pending.file);
    if !segment_path.exists() {
        clear_pending_journal(&journal_path)?;
        return Ok(false);
    }
    let mut file = File::open(&segment_path)
        .with_context(|| format!("Open published segment {}", segment_path.display()))?;
    let mut hasher = Sha256::new();
    let actual_bytes = std::io::copy(&mut file, &mut hasher)?;
    let actual_sha256 = format!("{:x}", hasher.finalize());
    ensure!(
        actual_bytes == pending.bytes && actual_sha256 == pending.sha256,
        "Published segment {} integrity mismatch during recovery: expected {} bytes/{}, found {} bytes/{}",
        pending.file,
        pending.bytes,
        pending.sha256,
        actual_bytes,
        actual_sha256
    );
    let metadata_path = dir.join("session_metadata.json");
    let mut metadata = if metadata_path.exists() {
        serde_json::from_slice::<SessionMetadata>(
            &fs::read(&metadata_path)
                .with_context(|| format!("Read {}", metadata_path.display()))?,
        )
        .context("Decode session_metadata.json during recovery")?
    } else {
        SessionMetadata {
            schema_version: 1,
            status: "failed".to_owned(),
            created_unix_ms: unix_ms_now(),
            sealed_unix_ms: Some(unix_ms_now()),
            chunk_bytes: DEFAULT_CHUNK_BYTES,
            max_segment_bytes: DEFAULT_MAX_SEGMENT_BYTES,
            min_free_bytes: DEFAULT_MIN_FREE_BYTES,
            end_reason: "recovered_after_crash".to_owned(),
            topics: BTreeMap::new(),
            gaps: 0,
            segments: Vec::new(),
            sources: Vec::new(),
            source_startup_errors: Vec::new(),
            errors: vec!["Recovered published segment after interrupted session".to_owned()],
        }
    };
    if let Some(existing) = metadata.segments.iter().find(|s| s.file == pending.file) {
        ensure!(
            existing.bytes == pending.bytes
                && existing.sha256 == pending.sha256
                && existing.messages == pending.messages
                && existing.first_time_ns == pending.first_time_ns
                && existing.last_time_ns == pending.last_time_ns,
            "Manifest entry for {} disagrees with verified published segment journal",
            pending.file
        );
    } else {
        metadata.segments.push(pending);
        if metadata.status == "recording" {
            metadata.status = "failed".to_owned();
            metadata.end_reason = "recovered_after_crash".to_owned();
        }
        if metadata.sealed_unix_ms.is_none() {
            metadata.sealed_unix_ms = Some(unix_ms_now());
        }
        let recovery_note = "Recovered published segment after interrupted session".to_owned();
        if !metadata.errors.contains(&recovery_note) {
            metadata.errors.push(recovery_note);
        }
    }
    write_atomic_json_replace(&metadata_path, &metadata)?;
    clear_pending_journal_if_committed(&journal_path, &metadata.segments)?;
    Ok(true)
}

fn write_atomic_json<T: Serialize>(path: &Path, value: &T) -> Result<()> {
    let dir = path.parent().unwrap_or_else(|| Path::new("."));
    let mut temp = NamedTempFile::new_in(dir)?;
    serde_json::to_writer_pretty(&mut temp, value)?;
    temp.write_all(b"\n")?;
    temp.as_file().sync_all()?;
    temp.persist_noclobber(path)
        .with_context(|| format!("Persist metadata {} without overwriting", path.display()))?;
    sync_directory(dir)
}

fn write_atomic_json_replace<T: Serialize>(path: &Path, value: &T) -> Result<()> {
    let dir = path.parent().unwrap_or_else(|| Path::new("."));
    let mut temp = NamedTempFile::new_in(dir)?;
    serde_json::to_writer_pretty(&mut temp, value)?;
    temp.write_all(b"\n")?;
    temp.as_file().sync_all()?;
    temp.persist(path)
        .with_context(|| format!("Replace metadata {}", path.display()))?;
    sync_directory(dir)
}

fn run_observations(
    socket: &Path,
    timeout: Duration,
    stop: Arc<AtomicBool>,
    schemas: Arc<Schemas>,
    spec_tx: mpsc::Sender<TopicSpec>,
    tx: mpsc::SyncSender<StampedRecord>,
    startup: Arc<SourceStartup>,
) {
    let client = match ControlClient::new(timeout) {
        Ok(client) => client,
        Err(err) => {
            startup.record_error("observations", err);
            return;
        }
    };
    let mut watch = match client.watch(socket) {
        Ok(watch) => watch,
        Err(err) => {
            startup.record_error("observations", err);
            return;
        }
    };
    startup.record_connected("observations");
    let boot = watch.started().clock().boot.clone();
    let meta = BTreeMap::from([("clock_boot_id".into(), boot)]);
    let _ = spec_tx.send(TopicSpec {
        topic: "/robot/joints".into(),
        message_type: "onboard.recorder.v1.JointStateSample",
        descriptor: schemas.joints_desc.clone(),
        metadata: meta.clone(),
    });
    let _ = spec_tx.send(TopicSpec {
        topic: "/robot/imu".into(),
        message_type: "onboard.recorder.v1.ImuSample",
        descriptor: schemas.imu_desc.clone(),
        metadata: meta.clone(),
    });
    let _ = spec_tx.send(TopicSpec {
        topic: "/robot/gimbal".into(),
        message_type: "onboard.recorder.v1.GimbalSample",
        descriptor: schemas.gimbal_desc.clone(),
        metadata: meta.clone(),
    });
    let _ = spec_tx.send(TopicSpec {
        topic: "/recorder/gaps".into(),
        message_type: "onboard.recorder.v1.GapEvent",
        descriptor: schemas.gap_desc.clone(),
        metadata: meta,
    });

    let mut seq_joints = 0u32;
    let mut seq_imu = 0u32;
    let mut seq_gimbal = 0u32;
    let mut seq_gap = 0u32;
    let mut recorded_samples = 0u64;
    let mut status = "complete";
    let mut stop_reason = "recorder_stopped".to_owned();
    while !stop.load(Ordering::Acquire) {
        let event = match watch.next_event() {
            Ok(Some(event)) => event,
            Ok(None) => {
                if !stop.load(Ordering::Acquire) {
                    status = "partial";
                    stop_reason = "source_closed".to_owned();
                }
                break;
            }
            Err(err) => {
                if !stop.load(Ordering::Acquire) {
                    status = "partial";
                    stop_reason = format!("read_error: {err}");
                }
                break;
            }
        };
        let time_ns = event
            .time_ns
            .unwrap_or_else(onboard_robot_control_sdk::monotonic_ns);
        if let Some([first, last]) = event.missing {
            seq_gap = seq_gap.wrapping_add(1).max(1);
            let mut msg = DynamicMessage::new(schemas.gap.clone());
            msg.set_field_by_name("topic", Value::String("/robot-control/observations".into()));
            msg.set_field_by_name("first_missing", Value::U64(first));
            msg.set_field_by_name("last_missing", Value::U64(last));
            if tx
                .send(StampedRecord {
                    topic: "/recorder/gaps".into(),
                    sequence: seq_gap,
                    time_ns,
                    payload: msg.encode_to_vec(),
                })
                .is_err()
            {
                break;
            }
        }
        match event.observation {
            Observation::Feedback {
                finished_at,
                synchronized,
                samples,
                ..
            }
            | Observation::TeachingFeedback {
                finished_at,
                synchronized,
                samples,
                ..
            } => {
                seq_joints = seq_joints.wrapping_add(1).max(1);
                let payload =
                    encode_joints(&schemas.joints, finished_at.ns, synchronized, &samples);
                if tx
                    .send(StampedRecord {
                        topic: "/robot/joints".into(),
                        sequence: seq_joints,
                        time_ns: finished_at.ns,
                        payload,
                    })
                    .is_err()
                {
                    break;
                }
                recorded_samples = recorded_samples.saturating_add(1);
            }
            Observation::StandbyFeedback {
                sample: Some(sample),
                ..
            } => {
                seq_joints = seq_joints.wrapping_add(1).max(1);
                let payload = encode_joints(
                    &schemas.joints,
                    sample.finished_at.ns,
                    sample.synchronized,
                    &sample.samples,
                );
                if tx
                    .send(StampedRecord {
                        topic: "/robot/joints".into(),
                        sequence: seq_joints,
                        time_ns: sample.finished_at.ns,
                        payload,
                    })
                    .is_err()
                {
                    break;
                }
                recorded_samples = recorded_samples.saturating_add(1);
            }
            Observation::BodyFeedback {
                sample: Some(sample),
                ..
            } => {
                seq_imu = seq_imu.wrapping_add(1).max(1);
                let mut msg = DynamicMessage::new(schemas.imu.clone());
                msg.set_field_by_name("observed_ns", Value::U64(sample.last_observed_at.ns));
                msg.set_field_by_name(
                    "angular_velocity_rad_per_s",
                    Value::List(
                        sample
                            .angular_velocity_rad_per_s
                            .into_iter()
                            .map(Value::F64)
                            .collect(),
                    ),
                );
                msg.set_field_by_name(
                    "projected_gravity",
                    Value::List(
                        sample
                            .projected_gravity
                            .into_iter()
                            .map(Value::F64)
                            .collect(),
                    ),
                );
                if let Some(q) = sample.orientation_wxyz {
                    msg.set_field_by_name(
                        "orientation_wxyz",
                        Value::List(q.into_iter().map(Value::F64).collect()),
                    );
                }
                if tx
                    .send(StampedRecord {
                        topic: "/robot/imu".into(),
                        sequence: seq_imu,
                        time_ns: sample.last_observed_at.ns,
                        payload: msg.encode_to_vec(),
                    })
                    .is_err()
                {
                    break;
                }
                recorded_samples = recorded_samples.saturating_add(1);
            }
            Observation::GimbalFeedback {
                observed_at,
                state,
                fault,
                calibrated_mask,
                uptime_ms,
                estimate,
                body_joints,
                ..
            } => {
                seq_gimbal = seq_gimbal.wrapping_add(1).max(1);
                let mut msg = DynamicMessage::new(schemas.gimbal.clone());
                msg.set_field_by_name("observed_ns", Value::U64(observed_at.ns));
                msg.set_field_by_name("state", Value::U32(u32::from(state)));
                msg.set_field_by_name("fault", Value::U32(u32::from(fault)));
                msg.set_field_by_name("calibrated_mask", Value::U32(u32::from(calibrated_mask)));
                msg.set_field_by_name("uptime_ms", Value::U32(uptime_ms));
                if let Some(est) = estimate {
                    msg.set_field_by_name("yaw_deg", Value::F32(est.yaw_deg));
                    msg.set_field_by_name("pitch_deg", Value::F32(est.pitch_deg));
                    msg.set_field_by_name("yaw_rate_deg_per_s", Value::F32(est.yaw_rate_deg_per_s));
                }
                if let Some(bj) = body_joints {
                    msg.set_field_by_name("roll_deg", Value::F32(bj.roll_deg));
                    msg.set_field_by_name(
                        "roll_rate_deg_per_s",
                        Value::F32(bj.roll_rate_deg_per_s),
                    );
                }
                if tx
                    .send(StampedRecord {
                        topic: "/robot/gimbal".into(),
                        sequence: seq_gimbal,
                        time_ns: observed_at.ns,
                        payload: msg.encode_to_vec(),
                    })
                    .is_err()
                {
                    break;
                }
                recorded_samples = recorded_samples.saturating_add(1);
            }
            _ => {}
        }
    }
    startup.record_finished("observations", recorded_samples, status, stop_reason);
}

fn encode_joints(
    desc: &MessageDescriptor,
    observed_ns: u64,
    synchronized: bool,
    samples: &[(u8, Option<String>, JointObservation)],
) -> Vec<u8> {
    let mut msg = DynamicMessage::new(desc.clone());
    msg.set_field_by_name("observed_ns", Value::U64(observed_ns));
    msg.set_field_by_name("synchronized", Value::Bool(synchronized));
    let mut ids = Vec::with_capacity(samples.len());
    let mut names = Vec::with_capacity(samples.len());
    let mut pos = Vec::with_capacity(samples.len());
    let mut vel = Vec::with_capacity(samples.len());
    let mut volts = Vec::with_capacity(samples.len());
    let mut amps = Vec::with_capacity(samples.len());
    let mut temps = Vec::with_capacity(samples.len());
    let mut torque = Vec::with_capacity(samples.len());
    let mut alarm = Vec::with_capacity(samples.len());
    for (id, name, reading) in samples {
        ids.push(Value::U32(u32::from(*id)));
        names.push(Value::String(name.clone().unwrap_or_default()));
        if let JointObservation::Measured {
            position_rad,
            velocity_rad_per_s,
            voltage_v,
            current_a,
            temperature_c,
            torque_enabled,
            alarm: is_alarm,
            ..
        } = reading
        {
            pos.push(Value::F64(position_rad.unwrap_or(f64::NAN)));
            vel.push(Value::F64(velocity_rad_per_s.unwrap_or(f64::NAN)));
            volts.push(Value::F64(voltage_v.unwrap_or(f64::NAN)));
            amps.push(Value::F64(current_a.unwrap_or(f64::NAN)));
            temps.push(Value::F64(temperature_c.map_or(f64::NAN, f64::from)));
            torque.push(Value::Bool(*torque_enabled));
            alarm.push(Value::Bool(*is_alarm));
        } else {
            pos.push(Value::F64(f64::NAN));
            vel.push(Value::F64(f64::NAN));
            volts.push(Value::F64(f64::NAN));
            amps.push(Value::F64(f64::NAN));
            temps.push(Value::F64(f64::NAN));
            torque.push(Value::Bool(false));
            alarm.push(Value::Bool(true));
        }
    }
    msg.set_field_by_name("axis_id", Value::List(ids));
    msg.set_field_by_name("name", Value::List(names));
    msg.set_field_by_name("position_rad", Value::List(pos));
    msg.set_field_by_name("velocity_rad_per_s", Value::List(vel));
    msg.set_field_by_name("voltage_v", Value::List(volts));
    msg.set_field_by_name("current_a", Value::List(amps));
    msg.set_field_by_name("temperature_c", Value::List(temps));
    msg.set_field_by_name("torque_enabled", Value::List(torque));
    msg.set_field_by_name("alarm", Value::List(alarm));
    msg.encode_to_vec()
}

#[allow(clippy::too_many_arguments)]
fn run_camera(
    socket: &Path,
    stream: &str,
    sensor: &str,
    max_frame: usize,
    timeout: Duration,
    stop: Arc<AtomicBool>,
    schemas: Arc<Schemas>,
    spec_tx: mpsc::Sender<TopicSpec>,
    tx: mpsc::SyncSender<StampedRecord>,
    startup: Arc<SourceStartup>,
) {
    let cfg = match CameraConfig::new(socket, stream, sensor, max_frame, timeout) {
        Ok(cfg) => cfg,
        Err(err) => {
            startup.record_error(&format!("camera:{stream}"), err);
            return;
        }
    };
    let mut sub = match cfg.subscribe(None) {
        Ok(sub) => sub,
        Err(err) => {
            startup.record_error(&format!("camera:{stream}"), err);
            return;
        }
    };
    let label = format!("camera:{stream}");
    startup.record_connected(&label);
    let b = &sub.binding;
    let topic = format!("/camera/{stream}");
    let metadata = BTreeMap::from([
        ("fourcc".into(), b.format.name().into()),
        ("width".into(), b.width.to_string()),
        ("height".into(), b.height.to_string()),
        ("stride".into(), b.stride.to_string()),
        ("clock_boot_id".into(), b.boot.clone()),
        ("clock_namespace_inode".into(), b.namespace.to_string()),
        ("clock_mapping_error_ns".into(), b.mapping_error.to_string()),
        ("clock_epoch".into(), "linux-time-namespace".into()),
        ("log_time".into(), "source_receive_monotonic_ns".into()),
        ("publish_time".into(), "source_receive_monotonic_ns".into()),
        ("stream".into(), b.stream.clone()),
        ("sensor_entity".into(), b.sensor.clone()),
        ("binding_id".into(), b.binding_id.clone()),
    ]);
    let _ = spec_tx.send(TopicSpec {
        topic: topic.clone(),
        message_type: crate::camera::MESSAGE,
        descriptor: schemas.camera_desc.clone(),
        metadata,
    });
    let mut samples = 0u64;
    let mut status = "complete";
    let mut stop_reason = "recorder_stopped".to_owned();
    while !stop.load(Ordering::Acquire) {
        let deadline = Instant::now() + timeout;
        match sub.read(Some(deadline)) {
            Ok(ReadFrame::Frame(frame)) => {
                let mut rec = DynamicMessage::new(schemas.camera.clone());
                rec.set_field_by_name("pixels", Value::Bytes(frame.pixels.into()));
                rec.set_field_by_name("driver_sequence", Value::U32(frame.sequence));
                if let Some(skipped) = frame.skipped {
                    rec.set_field_by_name("driver_skipped", Value::U32(skipped));
                }
                rec.set_field_by_name("driver_timestamp_ns", Value::U64(frame.timestamp));
                rec.set_field_by_name("driver_timestamp_flags", Value::U32(frame.flags));
                rec.set_field_by_name("received_ns", Value::U64(frame.received));
                if tx
                    .send(StampedRecord {
                        topic: topic.clone(),
                        sequence: 0,
                        time_ns: frame.received,
                        payload: rec.encode_to_vec(),
                    })
                    .is_err()
                {
                    break;
                }
                samples = samples.saturating_add(1);
            }
            Ok(ReadFrame::End(reason)) => {
                if !stop.load(Ordering::Acquire) {
                    status = match reason {
                        ObservationEnd::SourceIncomplete => "failed",
                        ObservationEnd::SourceClosed | ObservationEnd::RecorderInterrupted => {
                            "partial"
                        }
                        ObservationEnd::RecorderStopped => "complete",
                    };
                    stop_reason = match reason {
                        ObservationEnd::SourceIncomplete => "source_incomplete".to_owned(),
                        ObservationEnd::SourceClosed => "source_closed".to_owned(),
                        ObservationEnd::RecorderInterrupted => "recorder_interrupted".to_owned(),
                        ObservationEnd::RecorderStopped => "recorder_stopped".to_owned(),
                    };
                }
                break;
            }
            Err(err) => {
                if !stop.load(Ordering::Acquire) {
                    status = "partial";
                    stop_reason = format!("read_error: {err}");
                }
                break;
            }
        }
    }
    startup.record_finished(&label, samples, status, stop_reason);
}

#[allow(clippy::too_many_arguments)]
fn run_tactile(
    kind: TactileKind,
    socket: &Path,
    stream: &str,
    bus: u32,
    address: u16,
    timeout: Duration,
    stop: Arc<AtomicBool>,
    schemas: Arc<Schemas>,
    spec_tx: mpsc::Sender<TopicSpec>,
    tx: mpsc::SyncSender<StampedRecord>,
    startup: Arc<SourceStartup>,
) {
    let cfg = match TactileConfig::new(socket, kind, stream, bus, address) {
        Ok(cfg) => cfg,
        Err(err) => {
            startup.record_error(&format!("tactile:{stream}"), err);
            return;
        }
    };
    let mut sub = match cfg.connect(Instant::now() + timeout) {
        Ok(sub) => sub,
        Err(err) => {
            startup.record_error(&format!("tactile:{stream}"), err);
            return;
        }
    };
    let label = format!("tactile:{stream}");
    startup.record_connected(&label);
    let topic = format!("/tactile/{stream}");
    let _ = spec_tx.send(TopicSpec {
        topic: topic.clone(),
        message_type: "onboard.recorder.v1.TactileSample",
        descriptor: schemas.tactile_desc.clone(),
        metadata: BTreeMap::from([("kind".into(), kind.name().into())]),
    });
    let mut seq = 0u32;
    let mut samples = 0u64;
    let mut status = "complete";
    let mut stop_reason = "recorder_stopped".to_owned();
    while !stop.load(Ordering::Acquire) {
        let val = match sub.sample(Instant::now() + timeout) {
            Ok(val) => val,
            Err(err) => {
                if !stop.load(Ordering::Acquire) {
                    status = "partial";
                    stop_reason = format!("read_error: {err}");
                }
                break;
            }
        };
        let sample = &val["sample"];
        let time_ns = sample["observed_ns"]
            .as_u64()
            .or_else(|| sample["read_end_ns"].as_u64())
            .unwrap_or_else(onboard_robot_control_sdk::monotonic_ns);
        let payload = encode_tactile(&schemas.tactile, kind.name(), time_ns, sample);
        seq = seq.wrapping_add(1).max(1);
        if tx
            .send(StampedRecord {
                topic: topic.clone(),
                sequence: seq,
                time_ns,
                payload,
            })
            .is_err()
        {
            break;
        }
        samples = samples.saturating_add(1);
        thread::sleep(TACTILE_POLL_INTERVAL);
    }
    startup.record_finished(&label, samples, status, stop_reason);
}

fn encode_tactile(
    desc: &MessageDescriptor,
    kind: &str,
    time_ns: u64,
    sample: &serde_json::Value,
) -> Vec<u8> {
    let mut msg = DynamicMessage::new(desc.clone());
    msg.set_field_by_name("observed_ns", Value::U64(time_ns));
    msg.set_field_by_name("kind", Value::String(kind.to_owned()));
    if let Some(mask) = sample["pressed_mask"].as_u64() {
        msg.set_field_by_name("pressed_mask", Value::U32(mask as u32));
    }
    if let Some(lost) = sample["lost_events"].as_u64() {
        msg.set_field_by_name("lost_events", Value::U64(lost));
    }
    if let Some(strength) = sample.get("strength") {
        if let Some(state) = strength["state"].as_str() {
            msg.set_field_by_name("strength_state", Value::String(state.to_owned()));
        }
        if let Some(obs_ns) = strength["observed_ns"].as_u64() {
            msg.set_field_by_name("strength_observed_ns", Value::U64(obs_ns));
        }
        if let Some(mask) = strength["touch_mask"].as_u64() {
            msg.set_field_by_name("touch_mask", Value::U32(mask as u32));
        }
        if let Some(mask) = strength["out_of_range_mask"].as_u64() {
            msg.set_field_by_name("out_of_range_mask", Value::U32(mask as u32));
        }
        if let Some(oc) = strength["over_current"].as_bool() {
            msg.set_field_by_name("over_current", Value::Bool(oc));
        }
        if let Some(arr) = strength["raw"].as_array() {
            msg.set_field_by_name(
                "raw",
                Value::List(
                    arr.iter()
                        .filter_map(|v| v.as_u64().map(|n| Value::U32(n as u32)))
                        .collect(),
                ),
            );
        }
        if let Some(arr) = strength["filtered"].as_array() {
            msg.set_field_by_name(
                "filtered",
                Value::List(
                    arr.iter()
                        .filter_map(|v| v.as_u64().map(|n| Value::U32(n as u32)))
                        .collect(),
                ),
            );
        }
        if let Some(arr) = strength["baseline"].as_array() {
            msg.set_field_by_name(
                "baseline",
                Value::List(
                    arr.iter()
                        .filter_map(|v| v.as_u64().map(|n| Value::U32(n as u32)))
                        .collect(),
                ),
            );
        }
        if let Some(arr) = strength["delta"].as_array() {
            msg.set_field_by_name(
                "delta",
                Value::List(
                    arr.iter()
                        .filter_map(|v| v.as_i64().map(|n| Value::I32(n as i32)))
                        .collect(),
                ),
            );
        }
    }
    if let Some(raw) = sample["raw"].as_i64() {
        msg.set_field_by_name("pressure_raw", Value::I32(raw as i32));
    }
    if let Some(mv) = sample["mv"].as_f64() {
        msg.set_field_by_name("pressure_mv", Value::F64(mv));
    }
    if let Some(n) = sample["newtons"].as_f64() {
        msg.set_field_by_name("pressure_newtons", Value::F64(n));
    }
    msg.encode_to_vec()
}

fn run_audio(
    socket: &Path,
    timeout: Duration,
    stop: Arc<AtomicBool>,
    schemas: Arc<Schemas>,
    spec_tx: mpsc::Sender<TopicSpec>,
    tx: mpsc::SyncSender<StampedRecord>,
    startup: Arc<SourceStartup>,
) {
    let mut stream = match audio::open_capture(socket, Instant::now() + timeout) {
        Ok(stream) => stream,
        Err(err) => {
            startup.record_error("audio", err);
            return;
        }
    };
    startup.record_connected("audio");
    let rate_hz = stream.header.rate_hz;
    let channels = u32::from(stream.header.channels);
    let _ = spec_tx.send(TopicSpec {
        topic: "/audio/capture".into(),
        message_type: "onboard.recorder.v1.AudioChunk",
        descriptor: schemas.audio_desc.clone(),
        metadata: BTreeMap::from([
            ("rate_hz".into(), rate_hz.to_string()),
            ("channels".into(), channels.to_string()),
            ("format".into(), "s16le".into()),
        ]),
    });
    let mut seq = 0u32;
    let mut samples = 0u64;
    let mut status = "complete";
    let mut stop_reason = "recorder_stopped".to_owned();
    while !stop.load(Ordering::Acquire) {
        let chunk = match stream.read_chunk(Instant::now() + timeout) {
            Ok(chunk) => chunk,
            Err(err) => {
                if !stop.load(Ordering::Acquire) {
                    status = "partial";
                    stop_reason = format!("read_error: {err}");
                }
                break;
            }
        };
        let time_ns = onboard_robot_control_sdk::monotonic_ns();
        let mut msg = DynamicMessage::new(schemas.audio.clone());
        msg.set_field_by_name("observed_ns", Value::U64(time_ns));
        msg.set_field_by_name("rate_hz", Value::U32(rate_hz));
        msg.set_field_by_name("channels", Value::U32(channels));
        msg.set_field_by_name("peak", Value::F32(chunk.peak));
        msg.set_field_by_name("rms", Value::F32(chunk.rms));
        msg.set_field_by_name("pcm_s16le", Value::Bytes(chunk.pcm.into()));
        seq = seq.wrapping_add(1).max(1);
        if tx
            .send(StampedRecord {
                topic: "/audio/capture".into(),
                sequence: seq,
                time_ns,
                payload: msg.encode_to_vec(),
            })
            .is_err()
        {
            break;
        }
        samples = samples.saturating_add(1);
    }
    startup.record_finished("audio", samples, status, stop_reason);
}

#[cfg(test)]
mod tests {
    use super::*;
    use onboard_robot_control_sdk::{
        BodyFeedbackSample, BootTime, DeviceTransaction, send_observation,
    };
    use std::io::{BufRead, BufReader};
    use std::os::unix::net::UnixListener;

    #[test]
    fn multi_topic_chunked_session_records_typed_channels_and_metadata() -> Result<()> {
        let dir = tempfile::tempdir()?;
        let out_dir = dir.path().join("session");
        let obs_sock = dir.path().join("obs.sock");
        let audio_sock = dir.path().join("audio.sock");

        let obs_listener = UnixListener::bind(&obs_sock)?;
        let obs_server = thread::spawn(move || -> Result<()> {
            let (mut stream, _) = obs_listener.accept()?;
            let stamp = |ns| BootTime {
                boot: "test-boot".into(),
                ns,
            };
            for obs in [
                Observation::Started {
                    binding: "m32".into(),
                    started_at: stamp(100),
                    next_sequence: 1,
                },
                Observation::Feedback {
                    sequence: 1,
                    transaction: DeviceTransaction {
                        generation: 1,
                        request: 1,
                    },
                    started_at: stamp(101),
                    finished_at: stamp(105),
                    synchronized: true,
                    samples: vec![(
                        33,
                        Some("left_elbow_pitch_joint".into()),
                        JointObservation::Measured {
                            first_observed_at: stamp(102),
                            last_observed_at: stamp(104),
                            position_rad: Some(0.25),
                            velocity_rad_per_s: Some(0.1),
                            torque_enabled: true,
                            torque_verified_at: Some(stamp(104)),
                            alarm: false,
                            voltage_v: Some(12.1),
                            current_a: Some(0.42),
                            temperature_c: Some(36.0),
                            status_flags: Some(0),
                        },
                    )],
                },
                Observation::BodyFeedback {
                    sequence: 3,
                    binding: "m32".into(),
                    sample: Some(BodyFeedbackSample {
                        first_observed_at: stamp(110),
                        last_observed_at: stamp(112),
                        valid_until: stamp(200),
                        angular_velocity_rad_per_s: [0.01, -0.02, 0.03],
                        projected_gravity: [0.0, 0.0, -1.0],
                        orientation_wxyz: Some([1.0, 0.0, 0.0, 0.0]),
                    }),
                },
            ] {
                send_observation(&mut stream, &obs)?;
            }
            Ok(())
        });

        let audio_listener = UnixListener::bind(&audio_sock)?;
        let audio_server = thread::spawn(move || -> Result<()> {
            let (mut stream, _) = audio_listener.accept()?;
            let mut reader = BufReader::new(stream.try_clone()?);
            let mut line = String::new();
            reader.read_line(&mut line)?;
            assert_eq!(line.trim(), "capture_stream");
            stream.write_all(
                b"{\"ok\":true,\"rate_hz\":16000,\"channels\":1,\"format\":\"s16le\"}\n",
            )?;
            let pcm = vec![0u8; 640];
            let mut hdr = [0u8; 12];
            hdr[0..4].copy_from_slice(&(pcm.len() as u32).to_le_bytes());
            hdr[4..8].copy_from_slice(&0.5f32.to_le_bytes());
            hdr[8..12].copy_from_slice(&0.25f32.to_le_bytes());
            stream.write_all(&hdr)?;
            stream.write_all(&pcm)?;
            Ok(())
        });

        let mut cfg = SessionConfig::with_defaults(out_dir.clone());
        cfg.observations = Some(obs_sock);
        cfg.audio_socket = Some(audio_sock);
        cfg.chunk_bytes = 4096;
        cfg.min_free_bytes = 1;
        record_session_with_stop(cfg, Arc::new(AtomicBool::new(false)))?;

        obs_server.join().unwrap()?;
        audio_server.join().unwrap()?;

        let meta_bytes = fs::read(out_dir.join("session_metadata.json"))?;
        let meta: serde_json::Value = serde_json::from_slice(&meta_bytes)?;
        assert_eq!(meta["topics"]["/robot/joints"], 1);
        assert_eq!(meta["topics"]["/robot/imu"], 1);
        assert_eq!(meta["topics"]["/audio/capture"], 1);
        assert_eq!(meta["gaps"], 1);
        let seg_file = meta["segments"][0]["file"].as_str().unwrap();
        let summary = crate::inspection::inspect(&out_dir.join(seg_file), false)?;
        let summary_json = serde_json::to_value(&summary)?;
        assert_eq!(summary_json["messages"], 4);
        Ok(())
    }

    #[test]
    fn low_disk_reserve_exits_without_deadlocking_full_audio_worker() -> Result<()> {
        // Regression: when disk reserve triggers while a producer fills
        // the bounded sync_channel, dropping rx before worker.join() must unblock the worker and
        // commit session_metadata.json cleanly with end_reason == "disk_reserve_reached".
        let dir = tempfile::tempdir()?;
        let out_dir = dir.path().join("low-disk");
        let audio_sock = dir.path().join("audio.sock");

        let audio_listener = UnixListener::bind(&audio_sock)?;
        let audio_server = thread::spawn(move || {
            let Ok((mut stream, _)) = audio_listener.accept() else {
                return;
            };
            let mut reader = BufReader::new(stream.try_clone().unwrap());
            let mut line = String::new();
            let _ = reader.read_line(&mut line);
            let _ = stream.write_all(
                b"{\"ok\":true,\"rate_hz\":16000,\"channels\":1,\"format\":\"s16le\"}\n",
            );
            let pcm = vec![0u8; 640];
            let mut hdr = [0u8; 12];
            hdr[0..4].copy_from_slice(&(pcm.len() as u32).to_le_bytes());
            hdr[4..8].copy_from_slice(&0.5f32.to_le_bytes());
            hdr[8..12].copy_from_slice(&0.25f32.to_le_bytes());
            // Blast > channel capacity (256) so run_audio blocks on tx.send(...)
            for _ in 0..600 {
                if stream.write_all(&hdr).is_err() || stream.write_all(&pcm).is_err() {
                    break;
                }
            }
        });

        let mut cfg = SessionConfig::with_defaults(out_dir.clone());
        cfg.audio_socket = Some(audio_sock);
        cfg.io_timeout = Duration::from_millis(500);
        cfg.min_free_bytes = 1024;
        let mut checks = 0usize;
        record_session_with_disk_check(cfg, Arc::new(AtomicBool::new(false)), |_| {
            checks += 1;
            if checks == 1 {
                Ok(1024 * 1024)
            } else {
                // Allow worker to fill the bounded sync_channel before triggering reserve exit.
                thread::sleep(Duration::from_millis(30));
                Ok(0)
            }
        })?;
        let _ = audio_server.join();

        let meta_bytes = fs::read(out_dir.join("session_metadata.json"))?;
        let meta: serde_json::Value = serde_json::from_slice(&meta_bytes)?;
        assert_eq!(meta["end_reason"], "disk_reserve_reached");
        Ok(())
    }

    #[test]
    fn disk_check_error_stops_and_joins_full_audio_worker_cleanly() -> Result<()> {
        let dir = tempfile::tempdir()?;
        let out_dir = dir.path().join("disk-err");
        let audio_sock = dir.path().join("audio.sock");

        let audio_listener = UnixListener::bind(&audio_sock)?;
        let audio_server = thread::spawn(move || {
            let Ok((mut stream, _)) = audio_listener.accept() else {
                return;
            };
            let mut reader = BufReader::new(stream.try_clone().unwrap());
            let mut line = String::new();
            let _ = reader.read_line(&mut line);
            let _ = stream.write_all(
                b"{\"ok\":true,\"rate_hz\":16000,\"channels\":1,\"format\":\"s16le\"}\n",
            );
            let pcm = vec![0u8; 640];
            let mut hdr = [0u8; 12];
            hdr[0..4].copy_from_slice(&(pcm.len() as u32).to_le_bytes());
            for _ in 0..600 {
                if stream.write_all(&hdr).is_err() || stream.write_all(&pcm).is_err() {
                    break;
                }
            }
        });

        let mut cfg = SessionConfig::with_defaults(out_dir);
        cfg.audio_socket = Some(audio_sock);
        cfg.io_timeout = Duration::from_millis(500);
        cfg.min_free_bytes = 1024;
        let mut checks = 0usize;
        let stop_flag = Arc::new(AtomicBool::new(false));
        let err = record_session_with_disk_check(cfg, Arc::clone(&stop_flag), |_| {
            checks += 1;
            if checks == 1 {
                Ok(1024 * 1024)
            } else {
                thread::sleep(Duration::from_millis(30));
                anyhow::bail!("simulated statvfs I/O error");
            }
        });
        assert!(err.is_err());
        assert!(stop_flag.load(Ordering::Acquire));
        let _ = audio_server.join();
        Ok(())
    }

    #[test]
    fn partial_spawn_failure_stops_and_joins_already_spawned_workers() -> Result<()> {
        let dir = tempfile::tempdir()?;
        let out_dir = dir.path().join("partial-spawn");
        let obs_sock = dir.path().join("obs.sock");
        let audio_sock = dir.path().join("audio.sock");

        let mut cfg = SessionConfig::with_defaults(out_dir);
        cfg.observations = Some(obs_sock);
        cfg.audio_socket = Some(audio_sock);
        cfg.io_timeout = Duration::from_millis(100);
        cfg.min_free_bytes = 1;

        let stop_flag = Arc::new(AtomicBool::new(false));
        let first_exited = Arc::new(AtomicBool::new(false));
        let first_exited_w = Arc::clone(&first_exited);
        let stop_w = Arc::clone(&stop_flag);
        let mut spawns = 0usize;
        let err = record_session_with_hooks(
            cfg,
            Arc::clone(&stop_flag),
            |_| Ok(1024 * 1024),
            move |name, _f| {
                spawns += 1;
                if spawns == 1 {
                    let exited = Arc::clone(&first_exited_w);
                    let stop = Arc::clone(&stop_w);
                    thread::Builder::new().name(name).spawn(move || {
                        while !stop.load(Ordering::Acquire) {
                            thread::sleep(Duration::from_millis(5));
                        }
                        exited.store(true, Ordering::SeqCst);
                    })
                } else {
                    Err(std::io::Error::other("simulated spawn failure"))
                }
            },
        );
        assert!(err.is_err());
        assert!(stop_flag.load(Ordering::Acquire));
        assert!(
            first_exited.load(Ordering::SeqCst),
            "already-spawned worker must be stopped and joined before returning spawn error"
        );
        Ok(())
    }

    #[test]
    fn worker_panic_is_surfaced_instead_of_ignored_on_join() -> Result<()> {
        let dir = tempfile::tempdir()?;
        let out_dir = dir.path().join("worker-panic");
        let mut cfg = SessionConfig::with_defaults(out_dir);
        cfg.audio_socket = Some(dir.path().join("audio.sock"));
        cfg.io_timeout = Duration::from_millis(100);
        cfg.min_free_bytes = 1;

        let err = record_session_with_hooks(
            cfg,
            Arc::new(AtomicBool::new(false)),
            |_| Ok(1024 * 1024),
            |name, _f| {
                thread::Builder::new()
                    .name(name)
                    .spawn(|| panic!("simulated worker panic"))
            },
        );
        let msg = err
            .expect_err("panicking worker must fail session")
            .to_string();
        assert!(msg.contains("panicked"), "unexpected error message: {msg}");
        Ok(())
    }

    #[test]
    fn compound_disk_failure_and_worker_panic_preserves_both_diagnostics() -> Result<()> {
        let dir = tempfile::tempdir()?;
        let out_dir = dir.path().join("compound-failure");
        let audio_sock = dir.path().join("audio.sock");

        let audio_listener = UnixListener::bind(&audio_sock)?;
        let audio_server = thread::spawn(move || {
            let Ok((mut stream, _)) = audio_listener.accept() else {
                return;
            };
            let mut reader = BufReader::new(stream.try_clone().unwrap());
            let mut line = String::new();
            let _ = reader.read_line(&mut line);
            let _ = stream.write_all(
                b"{\"ok\":true,\"rate_hz\":16000,\"channels\":1,\"format\":\"s16le\"}\n",
            );
            let pcm = vec![0u8; 640];
            let mut hdr = [0u8; 12];
            hdr[0..4].copy_from_slice(&(pcm.len() as u32).to_le_bytes());
            for _ in 0..32 {
                if stream.write_all(&hdr).is_err() || stream.write_all(&pcm).is_err() {
                    break;
                }
            }
        });

        let mut cfg = SessionConfig::with_defaults(out_dir);
        cfg.observations = Some(dir.path().join("obs.sock"));
        cfg.audio_socket = Some(audio_sock);
        cfg.io_timeout = Duration::from_millis(200);
        cfg.min_free_bytes = 1024;

        let mut checks = 0usize;
        let mut spawns = 0usize;
        let err = record_session_with_hooks(
            cfg,
            Arc::new(AtomicBool::new(false)),
            |_| {
                checks += 1;
                if checks == 1 {
                    Ok(1024 * 1024)
                } else {
                    Err(anyhow::anyhow!("simulated disk check failure"))
                }
            },
            move |name, f| {
                spawns += 1;
                if spawns == 1 {
                    thread::Builder::new()
                        .name(name)
                        .spawn(|| panic!("simulated first worker panic"))
                } else {
                    thread::Builder::new().name(name).spawn(f)
                }
            },
        );
        let _ = audio_server.join();
        let msg = err
            .expect_err("compound failure must surface both disk error and worker panic")
            .to_string();
        assert!(
            msg.contains("simulated disk check failure") && msg.contains("panicked"),
            "compound error must preserve both diagnostics, got: {msg}"
        );
        Ok(())
    }

    #[test]
    fn existing_session_metadata_is_refused_without_overwriting() -> Result<()> {
        let dir = tempfile::tempdir()?;
        let out_dir = dir.path().join("completed-session");
        fs::create_dir_all(&out_dir)?;
        let meta_path = out_dir.join("session_metadata.json");
        let original = b"{\"schema_version\":1,\"end_reason\":\"completed\"}\n";
        fs::write(&meta_path, original)?;

        let mut cfg = SessionConfig::with_defaults(out_dir);
        cfg.audio_socket = Some(dir.path().join("missing-audio.sock"));
        cfg.io_timeout = Duration::from_millis(50);
        cfg.min_free_bytes = 1;

        let err = record_session_with_stop(cfg, Arc::new(AtomicBool::new(false)))
            .expect_err("reusing a directory with existing session_metadata.json must fail");
        assert!(
            err.to_string().contains("Session metadata already exists"),
            "unexpected error: {err:#}"
        );
        assert_eq!(fs::read(&meta_path)?, original);
        Ok(())
    }

    #[test]
    fn all_sources_failing_startup_returns_error_without_writing_empty_metadata() -> Result<()> {
        let dir = tempfile::tempdir()?;
        let out_dir = dir.path().join("failed-startup");
        let mut cfg = SessionConfig::with_defaults(out_dir.clone());
        cfg.cameras.push(CameraSource {
            socket: dir.path().join("missing-cam.sock"),
            stream: "front".into(),
            sensor: "sensor0".into(),
            max_frame: 1024,
        });
        cfg.io_timeout = Duration::from_millis(50);
        cfg.min_free_bytes = 1;

        let err = record_session_with_stop(cfg, Arc::new(AtomicBool::new(false)))
            .expect_err("session with all sources failing startup must return an error");
        assert!(
            err.to_string()
                .contains("All configured recorder sources failed to start")
                && err.to_string().contains("camera:front"),
            "unexpected error: {err:#}"
        );
        assert!(
            !out_dir.join("session_metadata.json").exists(),
            "failed zero-source startup must not write an empty session_metadata.json"
        );
        Ok(())
    }

    #[test]
    fn partial_source_startup_failure_preserves_recording_and_records_missing_source() -> Result<()>
    {
        let dir = tempfile::tempdir()?;
        let out_dir = dir.path().join("partial-source-failure");
        let audio_sock = dir.path().join("audio.sock");

        let audio_listener = UnixListener::bind(&audio_sock)?;
        let audio_server = thread::spawn(move || -> Result<()> {
            let (mut stream, _) = audio_listener.accept()?;
            let mut reader = BufReader::new(stream.try_clone()?);
            let mut line = String::new();
            reader.read_line(&mut line)?;
            stream.write_all(
                b"{\"ok\":true,\"rate_hz\":16000,\"channels\":1,\"format\":\"s16le\"}\n",
            )?;
            let pcm = vec![0u8; 640];
            let mut hdr = [0u8; 12];
            hdr[0..4].copy_from_slice(&(pcm.len() as u32).to_le_bytes());
            hdr[4..8].copy_from_slice(&0.5f32.to_le_bytes());
            hdr[8..12].copy_from_slice(&0.25f32.to_le_bytes());
            stream.write_all(&hdr)?;
            stream.write_all(&pcm)?;
            Ok(())
        });

        let mut cfg = SessionConfig::with_defaults(out_dir.clone());
        cfg.audio_socket = Some(audio_sock);
        cfg.cameras.push(CameraSource {
            socket: dir.path().join("missing-cam.sock"),
            stream: "front".into(),
            sensor: "sensor0".into(),
            max_frame: 1024,
        });
        cfg.io_timeout = Duration::from_millis(200);
        cfg.min_free_bytes = 1;

        record_session_with_stop(cfg, Arc::new(AtomicBool::new(false)))?;
        audio_server.join().unwrap()?;

        let meta_bytes = fs::read(out_dir.join("session_metadata.json"))?;
        let meta: serde_json::Value = serde_json::from_slice(&meta_bytes)?;
        assert_eq!(meta["topics"]["/audio/capture"], 1);
        let errs = meta["source_startup_errors"]
            .as_array()
            .expect("source_startup_errors must record the missing camera source");
        assert_eq!(errs.len(), 1);
        assert!(
            errs[0].as_str().is_some_and(|s| s.contains("camera:front")),
            "expected camera:front startup error, got: {errs:?}"
        );
        assert_eq!(meta["status"], "partial");
        assert!(
            meta["created_unix_ms"].as_u64().unwrap() <= meta["sealed_unix_ms"].as_u64().unwrap()
        );
        Ok(())
    }

    #[test]
    fn tactile_encoder_preserves_full_strength_and_loss_fields_and_segment_tracks_min_max_time()
    -> Result<()> {
        let schemas = Schemas::build()?;
        let sample = serde_json::json!({
            "observed_ns": 999,
            "pressed_mask": 5,
            "lost_events": 3,
            "strength": {
                "state": "present",
                "observed_ns": 998,
                "touch_mask": 7,
                "out_of_range_mask": 2,
                "over_current": true,
                "raw": [100, 200],
                "filtered": [95, 195],
                "baseline": [90, 190],
                "delta": [5, -4],
            }
        });
        let encoded = encode_tactile(&schemas.tactile, "capacitive", 999, &sample);
        let decoded = DynamicMessage::decode(schemas.tactile.clone(), encoded.as_slice())?;
        assert_eq!(
            decoded
                .get_field_by_name("strength_state")
                .unwrap()
                .as_str(),
            Some("present")
        );
        assert_eq!(
            decoded
                .get_field_by_name("strength_observed_ns")
                .unwrap()
                .as_u64(),
            Some(998)
        );
        assert_eq!(
            decoded.get_field_by_name("touch_mask").unwrap().as_u32(),
            Some(7)
        );
        assert_eq!(
            decoded
                .get_field_by_name("out_of_range_mask")
                .unwrap()
                .as_u32(),
            Some(2)
        );
        assert_eq!(
            decoded.get_field_by_name("over_current").unwrap().as_bool(),
            Some(true)
        );
        assert_eq!(
            decoded.get_field_by_name("lost_events").unwrap().as_u64(),
            Some(3)
        );
        assert_eq!(
            decoded
                .get_field_by_name("raw")
                .unwrap()
                .as_list()
                .unwrap()
                .len(),
            2
        );

        // Verify ActiveSegment tracks true min/max timestamps even when records arrive out of order.
        let dir = tempfile::tempdir()?;
        let spec = TopicSpec {
            topic: "/tactile/test".into(),
            message_type: "onboard.recorder.v1.TactileSample",
            descriptor: schemas.tactile_desc.clone(),
            metadata: BTreeMap::new(),
        };
        let specs = BTreeMap::from([(spec.topic.clone(), spec)]);
        let mut seg = ActiveSegment::open(dir.path(), 0, 4096, &specs)?;
        let ch = *seg.channels.get("/tactile/test").unwrap();
        for (seq, ts) in [(1, 5000u64), (2, 1000u64), (3, 9000u64), (4, 3000u64)] {
            seg.write(
                ch,
                &StampedRecord {
                    topic: "/tactile/test".into(),
                    sequence: seq,
                    time_ns: ts,
                    payload: encoded.clone(),
                },
            )?;
        }
        let (staged, summary) = seg.stage()?;
        assert!(!dir.path().join("segment-0000.mcap").exists());
        assert!(summary.bytes > 0 && summary.sha256.len() == 64);
        assert_eq!(summary.first_time_ns, Some(1000));
        assert_eq!(summary.last_time_ns, Some(9000));
        staged.publish()?;
        assert!(dir.path().join("segment-0000.mcap").exists());
        Ok(())
    }

    #[test]
    fn segment_publish_transaction_recovers_every_crash_boundary_without_orphans() -> Result<()> {
        let schemas = Schemas::build()?;
        let spec = TopicSpec {
            topic: "/tactile/test".into(),
            message_type: "onboard.recorder.v1.TactileSample",
            descriptor: schemas.tactile_desc.clone(),
            metadata: BTreeMap::new(),
        };
        let specs = BTreeMap::from([(spec.topic.clone(), spec)]);
        let sample = serde_json::json!({ "observed_ns": 100, "pressed_mask": 1 });
        let encoded = encode_tactile(&schemas.tactile, "capacitive", 100, &sample);

        // Fault 1: Crash after writing .pending-segment.json but BEFORE staged.publish()
        // -> reconcile removes stale journal, leaves 0 orphan segments.
        let dir1 = tempfile::tempdir()?;
        let mut seg1 = ActiveSegment::open(dir1.path(), 0, 4096, &specs)?;
        let ch1 = *seg1.channels.get("/tactile/test").unwrap();
        seg1.write(
            ch1,
            &StampedRecord {
                topic: "/tactile/test".into(),
                sequence: 1,
                time_ns: 100,
                payload: encoded.clone(),
            },
        )?;
        let (staged1, summary1) = seg1.stage()?;
        let journal1 = dir1.path().join(PENDING_SEGMENT_JOURNAL);
        write_atomic_json_replace(&journal1, &summary1)?;
        drop(staged1); // Simulate crash before publish()
        assert!(!dir1.path().join("segment-0000.mcap").exists());
        assert!(!reconcile_session_dir(dir1.path())?);
        assert!(!journal1.exists());
        assert!(!dir1.path().join("session_metadata.json").exists());

        // Fault 2: Crash AFTER staged.publish() on segment 0 BEFORE first session_metadata.json
        // -> reconcile creates recovered session_metadata.json referencing segment-0000.mcap.
        let dir2 = tempfile::tempdir()?;
        let mut seg2 = ActiveSegment::open(dir2.path(), 0, 4096, &specs)?;
        let ch2 = *seg2.channels.get("/tactile/test").unwrap();
        seg2.write(
            ch2,
            &StampedRecord {
                topic: "/tactile/test".into(),
                sequence: 1,
                time_ns: 200,
                payload: encoded.clone(),
            },
        )?;
        let (staged2, summary2) = seg2.stage()?;
        let journal2 = dir2.path().join(PENDING_SEGMENT_JOURNAL);
        write_atomic_json_replace(&journal2, &summary2)?;
        staged2.publish()?;
        assert!(reconcile_session_dir(dir2.path())?);
        assert!(!journal2.exists());
        let recovered2: SessionMetadata =
            serde_json::from_slice(&fs::read(dir2.path().join("session_metadata.json"))?)?;
        assert_eq!(recovered2.segments, vec![summary2.clone()]);

        // Fault 3: Crash AFTER publishing segment-0001.mcap BEFORE updating existing session_metadata.json
        // -> reconcile rolls forward segment-0001.mcap alongside segment-0000.mcap.
        let mut seg3 = ActiveSegment::open(dir2.path(), 1, 4096, &specs)?;
        let ch3 = *seg3.channels.get("/tactile/test").unwrap();
        seg3.write(
            ch3,
            &StampedRecord {
                topic: "/tactile/test".into(),
                sequence: 2,
                time_ns: 300,
                payload: encoded,
            },
        )?;
        let (staged3, summary3) = seg3.stage()?;
        write_atomic_json_replace(&journal2, &summary3)?;
        staged3.publish()?;
        assert!(reconcile_session_dir(dir2.path())?);
        assert!(!journal2.exists());
        let recovered3: SessionMetadata =
            serde_json::from_slice(&fs::read(dir2.path().join("session_metadata.json"))?)?;
        assert_eq!(
            recovered3.segments,
            vec![summary2.clone(), summary3.clone()]
        );
        // Idempotent repeated reconciliation is a clean no-op leaving manifest identical.
        assert!(!reconcile_session_dir(dir2.path())?);
        let recovered3_again: SessionMetadata =
            serde_json::from_slice(&fs::read(dir2.path().join("session_metadata.json"))?)?;
        assert_eq!(recovered3_again.segments, recovered3.segments);

        // Fault 4: persist_file succeeds, then parent directory sync fails ->
        // segment MUST already be recorded in `segments`, journal MUST NOT be cleared if a
        // manifest without that segment is written, and once manifest records it, zero orphans exist.
        let dir4 = tempfile::tempdir()?;
        let mut seg4 = ActiveSegment::open(dir4.path(), 0, 4096, &specs)?;
        let ch4 = *seg4.channels.get("/tactile/test").unwrap();
        seg4.write(
            ch4,
            &StampedRecord {
                topic: "/tactile/test".into(),
                sequence: 1,
                time_ns: 400,
                payload: encode_tactile(&schemas.tactile, "capacitive", 400, &sample),
            },
        )?;
        let (staged4, summary4) = seg4.stage()?;
        let journal4 = dir4.path().join(PENDING_SEGMENT_JOURNAL);
        let mut live_segments = Vec::new();
        let sync_err = publish_staged_segment(
            staged4,
            summary4.clone(),
            &journal4,
            &mut live_segments,
            |_| anyhow::bail!("injected parent dir fsync I/O error"),
        );
        assert!(sync_err.is_err());
        assert!(dir4.path().join("segment-0000.mcap").exists());
        assert_eq!(
            live_segments,
            vec![summary4.clone()],
            "segment published on disk before dir fsync failure must be recorded immediately"
        );
        // If someone attempts to clear the journal against an incomplete manifest list,
        // the journal MUST be preserved so recovery cannot lose the published file.
        clear_pending_journal_if_committed(&journal4, &[])?;
        assert!(
            journal4.exists(),
            "journal must remain on disk until manifest durably includes matching (file, bytes, sha256)"
        );
        // Recovery rolls it forward cleanly, then repeated recovery is idempotent.
        assert!(reconcile_session_dir(dir4.path())?);
        assert!(!journal4.exists());
        assert!(!reconcile_session_dir(dir4.path())?);

        // Fault 5: Existing manifest has same filename with corrupted SHA-256 -> MUST fail closed.
        let mut corrupted_meta: SessionMetadata =
            serde_json::from_slice(&fs::read(dir4.path().join("session_metadata.json"))?)?;
        corrupted_meta.segments[0].sha256 = "0".repeat(64);
        write_atomic_json_replace(&dir4.path().join("session_metadata.json"), &corrupted_meta)?;
        write_atomic_json_replace(&journal4, &summary4)?;
        let mismatch = reconcile_session_dir(dir4.path());
        assert!(
            mismatch.is_err(),
            "existing manifest digest mismatch must fail closed instead of trusting filename"
        );
        assert!(journal4.exists());
        Ok(())
    }
}
