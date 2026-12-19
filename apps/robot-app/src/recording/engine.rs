// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! In-process non-blocking pure `v0.6.0` MCAP Recorder with single tagged writer channel,
//! consolidated `RecorderStats`, complete clean tail-drain, fatal-I/O surfacing, and
//! lossless `torque_off_proof`.

use std::{
    collections::BTreeSet,
    fs,
    path::{Path, PathBuf},
    sync::{
        Arc, Mutex,
        atomic::Ordering,
        mpsc::{self, SyncSender, TrySendError},
    },
    thread::{self, JoinHandle},
};

use anyhow::Result;
use tokio::sync::watch;

use crate::lock_unpoisoned;

pub use super::types::*;
use super::writer::{
    RecorderStats, WriterFinishStats, WriterMsg, WriterWorkerConfig, resolve_selected_tracks,
    run_mcap_writer_thread,
};

/// Explicit recorder lifecycle state machine keeping disk & thread I/O outside the mutex
/// while holding exclusive file-path ownership through writer initialization AND close drain.
pub enum RecorderSlot {
    Idle,
    Starting,
    Active(Box<ActiveMcapSession>),
    Stopping {
        session_id: String,
        file_path: PathBuf,
    },
}

#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
struct LastRecordedCursor {
    boot_id: u128,
    generation: u64,
    slot: u64,
    sampled_at_ns: u64,
}

pub struct ActiveRecorderSnapshot {
    pub active: bool,
    pub session_id: String,
    pub selected_tracks: Vec<String>,
    pub stats: (u64, u64, u64, u64),
    pub last_media_at_ns: u64,
    pub torque_off_at_start: bool,
    pub torque_off_so_far: bool,
    pub error: Option<String>,
}

/// RAII rollback guard reverting `RecorderSlot::Starting -> Idle` on error or panic.
pub struct RecorderStartGuard<'a> {
    handle: &'a RecorderHandle,
    armed: bool,
}

impl RecorderStartGuard<'_> {
    pub fn commit(mut self, session: ActiveMcapSession) {
        *lock_unpoisoned(&self.handle.slot) = RecorderSlot::Active(Box::new(session));
        self.armed = false;
        self.handle.wake();
    }
}

impl Drop for RecorderStartGuard<'_> {
    fn drop(&mut self) {
        if self.armed {
            let mut guard = lock_unpoisoned(&self.handle.slot);
            if matches!(*guard, RecorderSlot::Starting) {
                *guard = RecorderSlot::Idle;
            }
        }
    }
}

/// RAII stop guard holding `RecorderSlot::Stopping` (and exclusive ownership of the recording
/// file path) until the MCAP writer thread has fully drained, written `CloseEvidence`, closed
/// the file, and been joined.
pub struct RecorderStopGuard<'a> {
    handle: &'a RecorderHandle,
    session: Option<ActiveMcapSession>,
}

impl RecorderStopGuard<'_> {
    pub fn finish(mut self, clean: bool) -> Result<RecordingSummary> {
        let sess = self
            .session
            .take()
            .ok_or_else(|| anyhow::anyhow!("recording stop already completed"))?;
        let res = sess.finish(clean);
        self.release_slot();
        res
    }

    fn release_slot(&self) {
        let mut guard = lock_unpoisoned(&self.handle.slot);
        if matches!(*guard, RecorderSlot::Stopping { .. }) {
            *guard = RecorderSlot::Idle;
        }
    }
}

impl Drop for RecorderStopGuard<'_> {
    fn drop(&mut self) {
        // Drop/join the writer session BEFORE releasing `RecorderSlot::Stopping -> Idle`.
        drop(self.session.take());
        self.release_slot();
    }
}

/// Shared recorder container owning `Mutex<RecorderSlot>` (zero redundant atomic mirrors).
pub struct RecorderHandle {
    slot: Mutex<RecorderSlot>,
    wake_tx: watch::Sender<u64>,
}

impl Default for RecorderHandle {
    fn default() -> Self {
        Self::new()
    }
}

impl RecorderHandle {
    pub fn new() -> Self {
        let (wake_tx, _rx) = watch::channel(0u64);
        Self {
            slot: Mutex::new(RecorderSlot::Idle),
            wake_tx,
        }
    }

    pub fn subscribe_wake(&self) -> watch::Receiver<u64> {
        self.wake_tx.subscribe()
    }

    pub fn wake(&self) {
        self.wake_tx.send_modify(|v| *v = v.wrapping_add(1));
    }

    pub fn is_active(&self) -> bool {
        matches!(
            &*lock_unpoisoned(&self.slot),
            RecorderSlot::Active(sess) if !sess.has_failed()
        )
    }

    pub fn is_stopping(&self) -> bool {
        matches!(*lock_unpoisoned(&self.slot), RecorderSlot::Stopping { .. })
    }

    pub fn try_begin_start(&self) -> std::result::Result<RecorderStartGuard<'_>, &'static str> {
        let mut stale_failed: Option<Box<ActiveMcapSession>> = None;
        let res = {
            let mut guard = lock_unpoisoned(&self.slot);
            match &*guard {
                RecorderSlot::Idle => {
                    *guard = RecorderSlot::Starting;
                    Ok(RecorderStartGuard {
                        handle: self,
                        armed: true,
                    })
                }
                RecorderSlot::Active(sess) if sess.has_failed() => {
                    let prev = std::mem::replace(&mut *guard, RecorderSlot::Starting);
                    if let RecorderSlot::Active(dead) = prev {
                        stale_failed = Some(dead);
                    }
                    Ok(RecorderStartGuard {
                        handle: self,
                        armed: true,
                    })
                }
                RecorderSlot::Starting => Err("recording start already in progress"),
                RecorderSlot::Active(_) => Err("recording already active"),
                RecorderSlot::Stopping { .. } => Err("recording stop in progress"),
            }
        };
        drop(stale_failed);
        res
    }

    /// Transitions `Active -> Stopping` atomically, retaining exclusive slot/file ownership until
    /// [`RecorderStopGuard::finish`] (or guard drop) finishes draining and joining the writer.
    pub fn begin_stop(&self) -> std::result::Result<RecorderStopGuard<'_>, &'static str> {
        let mut guard = lock_unpoisoned(&self.slot);
        match &*guard {
            RecorderSlot::Active(sess) => {
                let stopping = RecorderSlot::Stopping {
                    session_id: sess.session_id.clone(),
                    file_path: sess.file_path.clone(),
                };
                let prev = std::mem::replace(&mut *guard, stopping);
                let RecorderSlot::Active(active) = prev else {
                    unreachable!("matched Active");
                };
                Ok(RecorderStopGuard {
                    handle: self,
                    session: Some(*active),
                })
            }
            RecorderSlot::Idle => Err("no active recording"),
            RecorderSlot::Starting => Err("recording start in progress"),
            RecorderSlot::Stopping { .. } => Err("recording stop already in progress"),
        }
    }

    pub fn with_active<R>(&self, f: impl FnOnce(&ActiveMcapSession) -> R) -> Option<R> {
        let guard = lock_unpoisoned(&self.slot);
        match &*guard {
            RecorderSlot::Active(sess) if !sess.has_failed() => Some(f(sess)),
            RecorderSlot::Active(_)
            | RecorderSlot::Idle
            | RecorderSlot::Starting
            | RecorderSlot::Stopping { .. } => None,
        }
    }

    /// Atomically binds telemetry sample delivery + exact torque-off dedup to the currently
    /// active recording session under ONE slot lock acquisition.
    pub fn try_push_telemetry_dedup(&self, sample: TelemetrySampleRecord) -> bool {
        self.with_active(|sess| sess.try_push_telemetry_dedup(sample))
            .unwrap_or(false)
    }

    /// Atomically checks camera-recording eligibility and delivers a media frame to the
    /// active recording session under ONE slot lock acquisition.
    pub fn try_push_media_if_recording_camera(
        &self,
        build: impl FnOnce() -> MediaSampleRecord,
    ) -> bool {
        self.with_active(|sess| {
            if sess.records_camera() {
                sess.try_push_media(build())
            } else {
                false
            }
        })
        .unwrap_or(false)
    }

    pub fn records_camera(&self) -> bool {
        self.with_active(ActiveMcapSession::records_camera)
            .unwrap_or(false)
    }

    pub fn snapshot_info(&self) -> Option<ActiveRecorderSnapshot> {
        let guard = lock_unpoisoned(&self.slot);
        match &*guard {
            RecorderSlot::Active(r) => {
                let error = r.fatal_error();
                Some(ActiveRecorderSnapshot {
                    active: error.is_none(),
                    session_id: r.session_id.clone(),
                    selected_tracks: r.selected_tracks(),
                    stats: r.stats(),
                    last_media_at_ns: r.last_media_at_ns(),
                    torque_off_at_start: r.provenance.torque_off_at_start,
                    torque_off_so_far: r.stats.torque_off_so_far.load(Ordering::Acquire),
                    error,
                })
            }
            RecorderSlot::Idle | RecorderSlot::Starting | RecorderSlot::Stopping { .. } => None,
        }
    }
}

pub struct ActiveMcapSession {
    pub session_id: String,
    pub file_path: PathBuf,
    provenance: RecordingProvenance,
    selected_tracks: BTreeSet<String>,
    record_camera: bool,
    tx: Option<SyncSender<WriterMsg>>,
    stats: Arc<RecorderStats>,
    last_recorded: Mutex<Option<LastRecordedCursor>>,
    worker: Option<JoinHandle<Result<WriterFinishStats>>>,
}

impl ActiveMcapSession {
    pub fn start(output_dir: &Path, provenance: RecordingProvenance) -> Result<Self> {
        let all_tracks: BTreeSet<String> =
            RECORDER_CHANNELS.iter().map(|c| c.id.to_owned()).collect();
        Self::start_with_tracks(output_dir, provenance, all_tracks)
    }

    pub fn start_with_tracks(
        output_dir: &Path,
        provenance: RecordingProvenance,
        requested_tracks: BTreeSet<String>,
    ) -> Result<Self> {
        validate_provenance_fields(
            &provenance.schema_version,
            &provenance.binding,
            &provenance.gimbal_binding,
            &provenance.platform_digest_hex,
            &provenance.approval_digest_hex,
            &provenance.body_joints,
            provenance.catalog_generation,
        )?;
        let selected_tracks = resolve_selected_tracks(requested_tracks)?;
        let record_camera = selected_tracks.contains(TRACK_CAMERA_VIDEO);

        fs::create_dir_all(output_dir)?;
        let file_path = output_dir.join(format!("{}.mcap", provenance.session_id));

        let (tx, rx) =
            mpsc::sync_channel::<WriterMsg>(TELEMETRY_QUEUE_CAPACITY + MEDIA_QUEUE_CAPACITY);
        let (init_tx, init_rx) = mpsc::sync_channel::<Result<()>>(1);
        let stats = Arc::new(RecorderStats::default());
        let cfg = WriterWorkerConfig {
            file_path: file_path.clone(),
            provenance: provenance.clone(),
            tracks: selected_tracks.iter().cloned().collect(),
            record_camera,
            rx,
            stats: Arc::clone(&stats),
            init_tx,
        };
        let worker = thread::spawn(move || run_mcap_writer_thread(cfg));
        match init_rx.recv() {
            Ok(Ok(())) => {}
            Ok(Err(err)) => {
                drop(tx);
                let _ = worker.join();
                return Err(err);
            }
            Err(_) => {
                drop(tx);
                let _ = worker.join();
                anyhow::bail!("MCAP writer thread exited before initialization handshake");
            }
        }

        Ok(Self {
            session_id: provenance.session_id.clone(),
            file_path,
            provenance,
            selected_tracks,
            record_camera,
            tx: Some(tx),
            stats,
            last_recorded: Mutex::new(None),
            worker: Some(worker),
        })
    }

    pub fn records_camera(&self) -> bool {
        self.record_camera
    }

    pub fn selected_tracks(&self) -> Vec<String> {
        self.selected_tracks.iter().cloned().collect()
    }

    /// Deduplicates exact identical torque-off snapshots strictly within this session before
    /// non-blocking enqueue; energized and anomalous frames are always forwarded verbatim.
    pub fn try_push_telemetry_dedup(&self, sample: TelemetrySampleRecord) -> bool {
        let mut cursor = lock_unpoisoned(&self.last_recorded);
        let is_exact_torque_off_dup = cursor.is_some_and(|prev| {
            sample.boot_id == prev.boot_id
                && sample.generation == prev.generation
                && sample.slot == prev.slot
                && sample.original_sample_ns == prev.sampled_at_ns
                && sample.is_torque_off()
        });
        if is_exact_torque_off_dup {
            return true;
        }
        *cursor = Some(LastRecordedCursor {
            boot_id: sample.boot_id,
            generation: sample.generation,
            slot: sample.slot,
            sampled_at_ns: sample.original_sample_ns,
        });
        drop(cursor);
        self.try_push_telemetry(sample)
    }

    /// Strict non-blocking `try_send()` for 50 Hz telemetry with isolated queue budget.
    pub fn try_push_telemetry(&self, sample: TelemetrySampleRecord) -> bool {
        let Some(tx) = self.tx.as_ref() else {
            self.stats.telemetry_dropped.fetch_add(1, Ordering::AcqRel);
            return false;
        };
        let prev = self.stats.telemetry_queued.fetch_add(1, Ordering::AcqRel);
        if prev >= TELEMETRY_QUEUE_CAPACITY {
            self.stats.telemetry_queued.fetch_sub(1, Ordering::AcqRel);
            self.stats.telemetry_dropped.fetch_add(1, Ordering::AcqRel);
            return false;
        }
        match tx.try_send(WriterMsg::Telemetry(Box::new(sample))) {
            Ok(()) => {
                self.stats.telemetry_accepted.fetch_add(1, Ordering::AcqRel);
                true
            }
            Err(TrySendError::Full(_) | TrySendError::Disconnected(_)) => {
                self.stats.telemetry_queued.fetch_sub(1, Ordering::AcqRel);
                self.stats.telemetry_dropped.fetch_add(1, Ordering::AcqRel);
                false
            }
        }
    }

    /// Strict non-blocking `try_send()` + frame/byte-cap guard for media (isolated from telemetry).
    pub fn try_push_media(&self, frame: MediaSampleRecord) -> bool {
        if !self.record_camera {
            return false;
        }
        let Some(tx) = self.tx.as_ref() else {
            self.stats.media_dropped.fetch_add(1, Ordering::AcqRel);
            return false;
        };
        let prev_q = self.stats.media_queued.fetch_add(1, Ordering::AcqRel);
        if prev_q >= MEDIA_QUEUE_CAPACITY {
            self.stats.media_queued.fetch_sub(1, Ordering::AcqRel);
            self.stats.media_dropped.fetch_add(1, Ordering::AcqRel);
            return false;
        }
        let len = frame.payload.len();
        let prev_bytes = self
            .stats
            .media_buffered_bytes
            .fetch_add(len, Ordering::AcqRel);
        if prev_bytes.saturating_add(len) > MAX_MEDIA_BUFFER_BYTES {
            self.stats.media_queued.fetch_sub(1, Ordering::AcqRel);
            self.stats
                .media_buffered_bytes
                .fetch_sub(len, Ordering::AcqRel);
            self.stats.media_dropped.fetch_add(1, Ordering::AcqRel);
            return false;
        }
        match tx.try_send(WriterMsg::Media(frame)) {
            Ok(()) => true,
            Err(TrySendError::Full(_) | TrySendError::Disconnected(_)) => {
                self.stats.media_queued.fetch_sub(1, Ordering::AcqRel);
                self.stats
                    .media_buffered_bytes
                    .fetch_sub(len, Ordering::AcqRel);
                self.stats.media_dropped.fetch_add(1, Ordering::AcqRel);
                false
            }
        }
    }

    pub fn stats(&self) -> (u64, u64, u64, u64) {
        (
            self.stats.telemetry_written.load(Ordering::Relaxed),
            self.stats.telemetry_dropped.load(Ordering::Relaxed),
            self.stats.media_written.load(Ordering::Relaxed),
            self.stats.media_dropped.load(Ordering::Relaxed),
        )
    }

    pub fn last_media_at_ns(&self) -> u64 {
        self.stats.last_media_at_ns.load(Ordering::Relaxed)
    }

    pub fn has_failed(&self) -> bool {
        self.stats.failed.load(Ordering::Acquire)
    }

    pub fn fatal_error(&self) -> Option<String> {
        if !self.has_failed() {
            return None;
        }
        lock_unpoisoned(&self.stats.fatal_error).clone()
    }

    /// Closes the MCAP file with either `"clean"` (draining every queued frame) or `"abnormal_abort"`.
    pub fn finish(mut self, clean: bool) -> Result<RecordingSummary> {
        self.stats
            .clean_close_requested
            .store(clean, Ordering::Release);
        if !clean {
            self.stats.abort_flag.store(true, Ordering::Release);
        }
        drop(self.tx.take());
        let finish_stats = match self.worker.take() {
            Some(h) => h
                .join()
                .map_err(|_| anyhow::anyhow!("MCAP writer thread panicked"))??,
            None => WriterFinishStats {
                torque_off_proof: false,
                continuity_broken: true,
                boot_change_detected: false,
            },
        };
        Ok(RecordingSummary {
            schema_version: MCAP_SCHEMA_VERSION_V060.into(),
            session_id: self.session_id.clone(),
            file_path: self.file_path.clone(),
            close_status: if clean { "clean" } else { "abnormal_abort" }.into(),
            telemetry_written: self.stats.telemetry_written.load(Ordering::Acquire),
            telemetry_dropped: self.stats.telemetry_dropped.load(Ordering::Acquire),
            telemetry_accepted: self.stats.telemetry_accepted.load(Ordering::Acquire),
            telemetry_dedup_skipped: self.stats.telemetry_dedup_skipped.load(Ordering::Acquire),
            media_written: self.stats.media_written.load(Ordering::Acquire),
            media_dropped: self.stats.media_dropped.load(Ordering::Acquire),
            sequence_gaps: self.stats.sequence_gaps.load(Ordering::Relaxed),
            binding: self.provenance.binding.clone(),
            gimbal_binding: self.provenance.gimbal_binding.clone(),
            torque_off_proof: finish_stats.torque_off_proof,
            continuity_broken: finish_stats.continuity_broken,
            boot_change_detected: finish_stats.boot_change_detected,
            selected_tracks: self.selected_tracks.iter().cloned().collect(),
        })
    }
}

impl Drop for ActiveMcapSession {
    fn drop(&mut self) {
        self.stats
            .clean_close_requested
            .store(false, Ordering::Release);
        self.stats.abort_flag.store(true, Ordering::Release);
        drop(self.tx.take());
        if let Some(h) = self.worker.take() {
            let _ = h.join();
        }
    }
}
