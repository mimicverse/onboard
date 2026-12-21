// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Single monotonic Core telemetry sampler, shared SSE broadcast hub, Core `PlatformInfo` cache,
//! and cached `ActiveRelease` resolver feeding SSE fan-out and MCAP recording deduplicated.

use std::{
    collections::VecDeque,
    fs,
    path::PathBuf,
    sync::{
        Arc, Mutex, OnceLock,
        atomic::{AtomicBool, AtomicU64, Ordering},
    },
    time::{Duration, SystemTime},
};

use bytes::Bytes;
use onboard_hardware_sdk::{
    clock::monotonic_ns,
    release::{ActiveRelease, load_active_release},
};
use onboard_robot_control_sdk::{ControlRequest, ControlResponse, MotionSnapshot, PlatformInfo};
use tokio::sync::watch;

use crate::{
    lock_unpoisoned,
    ports::CorePort,
    recording::{RecorderHandle, TelemetrySampleRecord},
    safety::authority::AuthorityGate,
};

use super::gimbal_obs::effective_control_period_ns;

/// Explicit provenance source for a resolved [`ActiveRelease`].
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ReleaseSource {
    /// Live `robot-core` `PlatformInfo.active_release` (no persisted disk file configured).
    LiveCore,
    /// Persisted `active-release.bin` fallback (live `robot-core` `PlatformInfo` unavailable).
    DiskFallback,
    /// Both live `robot-core` `PlatformInfo` and persisted `active-release.bin` were loaded and
    /// verified identical on `(platform_digest, approval_digest, catalog_generation)`.
    VerifiedBoth,
}

/// Authoritative resolved release carrying explicit provenance source and Core `boot_id`.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct ResolvedRelease {
    pub release: ActiveRelease,
    pub source: ReleaseSource,
    pub boot_id: u128,
}

/// Failure returned when resolving live Core and persisted disk release provenance.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum ReleaseResolveError {
    Unavailable,
    DiskUnreadable(String),
    CoreDiskMismatch {
        core_release: Box<ActiveRelease>,
        disk_release: Box<ActiveRelease>,
    },
}

fn releases_binding_equal(a: &ActiveRelease, b: &ActiveRelease) -> bool {
    a.platform_digest == b.platform_digest
        && a.approval_digest == b.approval_digest
        && a.catalog_generation == b.catalog_generation
}

const MAX_RETIRED_BOOT_IDS: usize = 32;

/// Single ordered snapshot commit boundary adjudicating `(boot_lifecycle_seq, core_boot_id,
/// slot, sampled_at_ns)` so delayed ordinary-Core snapshots can NEVER overwrite a newer boot,
/// regress `authority_epoch`, or overwrite a newer RT `slot`.
#[derive(Default)]
struct SnapshotCommitState {
    latest: Option<MotionSnapshot>,
    boot_order: VecDeque<u128>,
    boot_lifecycle_seq: u64,
}

impl SnapshotCommitState {
    fn try_accept(&mut self, snap: &MotionSnapshot) -> bool {
        if let Some(prev) = self.latest.as_ref() {
            if snap.boot_id == 0 {
                if prev.boot_id != 0 || !is_same_boot_monotonic(prev, snap) {
                    return false;
                }
            } else if prev.boot_id == snap.boot_id {
                if !is_same_boot_monotonic(prev, snap) {
                    return false;
                }
            } else if self.boot_order.contains(&snap.boot_id) {
                // Delayed snapshot from a previously retired Core boot (e.g., Boot A arriving
                // after Boot B was already committed): reject cleanly without regressing state.
                return false;
            } else {
                self.record_new_boot(snap.boot_id);
            }
        } else if snap.boot_id != 0 {
            self.record_new_boot(snap.boot_id);
        }
        self.latest = Some(snap.clone());
        true
    }

    fn record_new_boot(&mut self, boot_id: u128) {
        if self.boot_order.len() >= MAX_RETIRED_BOOT_IDS {
            self.boot_order.pop_front();
        }
        self.boot_order.push_back(boot_id);
        self.boot_lifecycle_seq = self.boot_lifecycle_seq.saturating_add(1);
    }
}

fn is_same_boot_monotonic(prev: &MotionSnapshot, next: &MotionSnapshot) -> bool {
    if next.slot < prev.slot {
        return false;
    }
    if prev.sampled_at_ns != 0 && next.sampled_at_ns != 0 && next.sampled_at_ns < prev.sampled_at_ns
    {
        return false;
    }
    if next.slot == prev.slot && next.sampled_at_ns == prev.sampled_at_ns {
        return next.authority_epoch >= prev.authority_epoch
            && next.generation >= prev.generation
            && next.gimbal_generation >= prev.gimbal_generation
            && next.safety.estop_epoch >= prev.safety.estop_epoch
            && next.reflex_trigger_seq >= prev.reflex_trigger_seq;
    }
    true
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
struct CachedReleaseEntry {
    modified: Option<SystemTime>,
    len: u64,
    release: ActiveRelease,
}

/// Shared SSE broadcast hub coordinating one single snapshot publisher across all connected
/// `/api/events` subscribers using zero-copy immutable [`Bytes`].
pub struct SseBroadcastHub {
    tx: watch::Sender<Option<Bytes>>,
    wake_tx: watch::Sender<u64>,
    publisher_started: AtomicBool,
}

impl Default for SseBroadcastHub {
    fn default() -> Self {
        Self::new()
    }
}

impl SseBroadcastHub {
    pub fn new() -> Self {
        let (tx, _rx) = watch::channel(None);
        let (wake_tx, _wake_rx) = watch::channel(0u64);
        Self {
            tx,
            wake_tx,
            publisher_started: AtomicBool::new(false),
        }
    }

    pub fn subscribe(&self) -> watch::Receiver<Option<Bytes>> {
        self.tx.subscribe()
    }

    pub fn subscribe_wake(&self) -> watch::Receiver<u64> {
        self.wake_tx.subscribe()
    }

    pub fn subscriber_count(&self) -> usize {
        self.tx.receiver_count()
    }

    pub fn wake(&self) {
        self.wake_tx.send_modify(|v| *v = v.wrapping_add(1));
    }

    pub fn publish(&self, frame: Option<Bytes>) {
        let _ = self.tx.send_replace(frame);
    }

    pub fn try_claim_publisher(&self) -> bool {
        self.publisher_started
            .compare_exchange(false, true, Ordering::AcqRel, Ordering::Acquire)
            .is_ok()
    }

    pub fn release_publisher(&self) {
        self.publisher_started.store(false, Ordering::Release);
    }
}

/// Lock-free pipeline & voice latency snapshot surfaced into SSE diagnostics.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct PipelineLatencyStats {
    pub core_rpc_us: Option<u64>,
    pub core_rpc_max_us: Option<u64>,
    pub voice_ttfa_ms: Option<u64>,
    pub voice_tts_gap_max_ms: Option<u64>,
    pub voice_tts_chunks: u64,
}

#[derive(Default)]
struct AtomicLatencyCounters {
    core_rpc_us: AtomicU64,
    core_rpc_max_us: AtomicU64,
    core_rpc_count: AtomicU64,
    voice_turn_start_ns: AtomicU64,
    voice_ttfa_ms: AtomicU64,
    voice_ttfa_valid: AtomicBool,
    voice_prev_chunk_ns: AtomicU64,
    voice_tts_gap_max_ms: AtomicU64,
    voice_tts_gap_valid: AtomicBool,
    voice_tts_chunks: AtomicU64,
}

/// Maximum Web UI SSE broadcast cadence (25 Hz, exact 2:1 divisor of 50 Hz control_hz).
pub const UI_TELEMETRY_MAX_HZ: u32 = 25;

/// Single monotonic telemetry sampler caching live [`MotionSnapshot`], startup [`PlatformInfo`],
/// and persisted `active-release.bin` by `(mtime, len)`, feeding active MCAP recording deduplicated.
pub struct TelemetrySampler {
    core: CorePort,
    ingest_lock: Mutex<()>,
    commit_state: Mutex<SnapshotCommitState>,
    cached_platform_info: Mutex<Option<PlatformInfo>>,
    recorder: Arc<RecorderHandle>,
    active_release_path: Option<PathBuf>,
    cached_release: Mutex<Option<CachedReleaseEntry>>,
    recorder_wake_tx: watch::Sender<u64>,
    snapshot_tx: watch::Sender<u64>,
    authority: Option<Arc<AuthorityGate>>,
    on_platform_digest: OnceLock<Arc<dyn Fn() + Send + Sync>>,
    latency: AtomicLatencyCounters,
}

impl TelemetrySampler {
    pub fn new(core: CorePort, recorder: Arc<RecorderHandle>) -> Self {
        Self::with_release_path(core, recorder, None)
    }

    pub fn with_release_path(
        core: CorePort,
        recorder: Arc<RecorderHandle>,
        active_release_path: Option<PathBuf>,
    ) -> Self {
        Self::with_release_and_authority(core, recorder, active_release_path, None)
    }

    pub fn with_release_and_authority(
        core: CorePort,
        recorder: Arc<RecorderHandle>,
        active_release_path: Option<PathBuf>,
        authority: Option<Arc<AuthorityGate>>,
    ) -> Self {
        let (recorder_wake_tx, _rx) = watch::channel(0u64);
        let (snapshot_tx, _snap_rx) = watch::channel(0u64);
        Self {
            core,
            ingest_lock: Mutex::new(()),
            commit_state: Mutex::new(SnapshotCommitState::default()),
            cached_platform_info: Mutex::new(None),
            recorder,
            active_release_path,
            cached_release: Mutex::new(None),
            recorder_wake_tx,
            snapshot_tx,
            authority,
            on_platform_digest: OnceLock::new(),
            latency: AtomicLatencyCounters::default(),
        }
    }

    /// Marks the end of user speech or text submission for voice time-to-first-audio tracking.
    pub fn record_voice_turn_start(&self, now_ns: u64) {
        self.latency
            .voice_turn_start_ns
            .store(now_ns, Ordering::Release);
    }

    /// Resets per-utterance TTS inter-chunk gap baseline on a new assistant response.
    pub fn record_voice_response_created(&self) {
        self.latency.voice_prev_chunk_ns.store(0, Ordering::Release);
    }

    /// Records arrival of a tagged downstream TTS audio chunk (TTFA + inter-chunk gap max).
    pub fn record_voice_audio_chunk(&self, now_ns: u64) {
        let anchor = self.latency.voice_turn_start_ns.swap(0, Ordering::AcqRel);
        if anchor > 0 && now_ns >= anchor {
            self.latency
                .voice_ttfa_ms
                .store((now_ns - anchor) / 1_000_000, Ordering::Relaxed);
            self.latency.voice_ttfa_valid.store(true, Ordering::Release);
        }
        let prev = self
            .latency
            .voice_prev_chunk_ns
            .swap(now_ns, Ordering::AcqRel);
        if prev > 0 && now_ns >= prev {
            let gap_ms = (now_ns - prev) / 1_000_000;
            if gap_ms < 2_000 {
                self.latency
                    .voice_tts_gap_max_ms
                    .fetch_max(gap_ms, Ordering::Relaxed);
                self.latency
                    .voice_tts_gap_valid
                    .store(true, Ordering::Release);
            }
        }
        self.latency
            .voice_tts_chunks
            .fetch_add(1, Ordering::Relaxed);
    }

    /// Reads lock-free Core IPC and voice pipeline latency counters for SSE diagnostics.
    pub fn latency_stats(&self) -> PipelineLatencyStats {
        let rpc_ok = self.latency.core_rpc_count.load(Ordering::Acquire) > 0;
        PipelineLatencyStats {
            core_rpc_us: rpc_ok.then(|| self.latency.core_rpc_us.load(Ordering::Relaxed)),
            core_rpc_max_us: rpc_ok.then(|| self.latency.core_rpc_max_us.load(Ordering::Relaxed)),
            voice_ttfa_ms: self
                .latency
                .voice_ttfa_valid
                .load(Ordering::Acquire)
                .then(|| self.latency.voice_ttfa_ms.load(Ordering::Relaxed)),
            voice_tts_gap_max_ms: self
                .latency
                .voice_tts_gap_valid
                .load(Ordering::Acquire)
                .then(|| self.latency.voice_tts_gap_max_ms.load(Ordering::Relaxed)),
            voice_tts_chunks: self.latency.voice_tts_chunks.load(Ordering::Relaxed),
        }
    }

    /// Registers a wake hook invoked outside locks whenever live `PlatformInfo` first resolves
    /// or updates its `platform_digest` (used to wake `MediaService` after cold start).
    pub fn set_platform_digest_hook(&self, hook: Arc<dyn Fn() + Send + Sync>) {
        let _ = self.on_platform_digest.set(hook);
    }

    pub fn cached(&self) -> Option<MotionSnapshot> {
        self.commit_state.lock().ok().and_then(|g| g.latest.clone())
    }

    /// Returns the cached snapshot when it is strictly fresher than `max_age_ns`,
    /// falling back to [`Self::refresh`] only when cold or stale.
    pub fn cached_fresh_or_refresh(&self, max_age_ns: u64) -> Option<MotionSnapshot> {
        let now_ns = monotonic_ns();
        if let Some(snap) = self.cached()
            && snap.sampled_at_ns > 0
            && snap.sampled_at_ns <= now_ns
            && now_ns.saturating_sub(snap.sampled_at_ns) < max_age_ns
        {
            return Some(snap);
        }
        self.refresh().or_else(|| self.cached())
    }

    pub fn boot_lifecycle_seq(&self) -> u64 {
        lock_unpoisoned(&self.commit_state).boot_lifecycle_seq
    }

    /// Returns cached startup [`PlatformInfo`] with zero RPC I/O (safe for SSE hot path).
    pub fn cached_platform_info(&self) -> Option<PlatformInfo> {
        self.cached_platform_info
            .try_lock()
            .ok()
            .and_then(|g| g.clone())
    }

    /// Returns the live `PlatformInfo.control_period_ns` when cached, else explicit offline
    /// fallback derived from `fallback_control_hz`.
    pub fn effective_control_period_ns(&self, fallback_control_hz: u32) -> u64 {
        effective_control_period_ns(
            self.cached_platform_info().map(|p| p.control_period_ns),
            fallback_control_hz,
        )
    }

    pub fn wake_recorder(&self) {
        self.recorder_wake_tx
            .send_modify(|v| *v = v.wrapping_add(1));
    }

    /// Fetches (and caches per `boot_id`) immutable `PlatformInfo` from `robot-core`.
    pub fn platform_info_for(&self, boot_id: u128) -> Option<PlatformInfo> {
        if boot_id != 0
            && let Some(cached) = lock_unpoisoned(&self.cached_platform_info).clone()
            && cached.boot_id == boot_id
        {
            return Some(cached);
        }
        match self.core.call(&ControlRequest::GetPlatformInfo) {
            Ok(ControlResponse::PlatformInfo(info)) => {
                let info = *info;
                let digest_updated = {
                    let mut guard = lock_unpoisoned(&self.cached_platform_info);
                    let changed = guard.as_ref().is_none_or(|prev| {
                        prev.active_release.platform_digest != info.active_release.platform_digest
                    });
                    *guard = Some(info.clone());
                    changed
                };
                if digest_updated
                    && info.active_release.platform_digest != [0u8; 32]
                    && let Some(hook) = self.on_platform_digest.get()
                {
                    hook();
                }
                Some(info)
            }
            _ => None,
        }
    }

    fn load_disk_active_release_result(&self) -> Option<Result<ActiveRelease, String>> {
        let path = self.active_release_path.as_ref()?;
        let meta = match fs::metadata(path) {
            Ok(m) => m,
            Err(e) => {
                *lock_unpoisoned(&self.cached_release) = None;
                return Some(Err(e.to_string()));
            }
        };
        let modified = meta.modified().ok();
        let len = meta.len();
        let mut cache = lock_unpoisoned(&self.cached_release);
        if let Some(entry) = *cache
            && entry.modified == modified
            && entry.len == len
        {
            return Some(Ok(entry.release));
        }
        match load_active_release(path) {
            Ok(release) => {
                *cache = Some(CachedReleaseEntry {
                    modified,
                    len,
                    release,
                });
                Some(Ok(release))
            }
            Err(e) => {
                *cache = None;
                Some(Err(e.to_string()))
            }
        }
    }

    /// Unified release provenance resolver preferring live Core `PlatformInfo` first, verifying
    /// exact binding equality against persisted `active-release.bin` whenever configured, and
    /// labelling explicit `DiskFallback` when Core `PlatformInfo` is unavailable.
    pub fn resolve_release_for(
        &self,
        boot_id: u128,
    ) -> Result<ResolvedRelease, ReleaseResolveError> {
        let core_info = self.platform_info_for(boot_id);
        let disk_res = self.load_disk_active_release_result();
        match (core_info, disk_res) {
            (Some(info), Some(Ok(disk_rel))) => {
                if releases_binding_equal(&info.active_release, &disk_rel) {
                    Ok(ResolvedRelease {
                        release: info.active_release,
                        source: ReleaseSource::VerifiedBoth,
                        boot_id: info.boot_id,
                    })
                } else {
                    Err(ReleaseResolveError::CoreDiskMismatch {
                        core_release: Box::new(info.active_release),
                        disk_release: Box::new(disk_rel),
                    })
                }
            }
            (Some(_), Some(Err(e))) => Err(ReleaseResolveError::DiskUnreadable(e)),
            (Some(info), None) => Ok(ResolvedRelease {
                release: info.active_release,
                source: ReleaseSource::LiveCore,
                boot_id: info.boot_id,
            }),
            (None, Some(Ok(disk_rel))) => Ok(ResolvedRelease {
                release: disk_rel,
                source: ReleaseSource::DiskFallback,
                boot_id: 0,
            }),
            (None, Some(Err(e))) => Err(ReleaseResolveError::DiskUnreadable(e)),
            (None, None) => Err(ReleaseResolveError::Unavailable),
        }
    }

    /// Non-blocking cached release resolver maintaining the exact same live-Core-first provenance
    /// priority as [`Self::resolve_release_for`] for media and SSE consumers.
    pub fn resolve_release_cached(&self) -> Option<ResolvedRelease> {
        let core_info = self.cached_platform_info();
        let disk_ok = self.load_disk_active_release_result().and_then(Result::ok);
        match (core_info, disk_ok) {
            (Some(info), Some(disk_rel))
                if releases_binding_equal(&info.active_release, &disk_rel) =>
            {
                Some(ResolvedRelease {
                    release: info.active_release,
                    source: ReleaseSource::VerifiedBoth,
                    boot_id: info.boot_id,
                })
            }
            (Some(info), _) => Some(ResolvedRelease {
                release: info.active_release,
                source: ReleaseSource::LiveCore,
                boot_id: info.boot_id,
            }),
            (None, Some(disk_rel)) => Some(ResolvedRelease {
                release: disk_rel,
                source: ReleaseSource::DiskFallback,
                boot_id: 0,
            }),
            (None, None) => None,
        }
    }

    /// Resolves authoritative [`ActiveRelease`] for `boot_id` via [`Self::resolve_release_for`].
    pub fn active_release_for(&self, boot_id: u128) -> Option<ActiveRelease> {
        self.resolve_release_for(boot_id).ok().map(|r| r.release)
    }

    /// Resolves `platform_digest` non-blockingly: fast-paths cached live Core `PlatformInfo`
    /// (zero disk syscalls on live 50 Hz ticks), falling back to disk only when offline.
    pub fn resolved_platform_digest(&self) -> [u8; 32] {
        if let Some(info) = self.cached_platform_info() {
            return info.active_release.platform_digest;
        }
        self.resolve_release_cached()
            .map(|r| r.release.platform_digest)
            .unwrap_or([0u8; 32])
    }

    /// Queries `robot-core` (`GetSnapshot`), updates cache (+ startup `PlatformInfo` on boot change),
    /// and emits strictly monotonic deduplicated telemetry into the active MCAP session.
    pub fn refresh(&self) -> Option<MotionSnapshot> {
        let s = self.refresh_via(&self.core)?;
        if s.boot_id != 0 {
            let needs_info = lock_unpoisoned(&self.cached_platform_info)
                .as_ref()
                .is_none_or(|c| c.boot_id != s.boot_id);
            if needs_info {
                let _ = self.platform_info_for(s.boot_id);
            }
        }
        Some(s)
    }

    /// Queries `robot-core` (`GetSnapshot`) over an explicit [`CorePort`] (e.g. dedicated
    /// `safety_core` so safety exits never queue behind ordinary/read RPCs).
    pub fn refresh_via(&self, port: &CorePort) -> Option<MotionSnapshot> {
        let t0 = monotonic_ns();
        match port.call(&ControlRequest::GetSnapshot) {
            Ok(ControlResponse::Snapshot(snap)) => {
                let rpc_us = monotonic_ns().saturating_sub(t0) / 1_000;
                self.latency.core_rpc_us.store(rpc_us, Ordering::Relaxed);
                self.latency
                    .core_rpc_max_us
                    .fetch_max(rpc_us, Ordering::Relaxed);
                self.latency.core_rpc_count.fetch_add(1, Ordering::Release);
                let s = *snap;
                if self.ingest_snapshot(&s) {
                    Some(s)
                } else {
                    None
                }
            }
            _ => None,
        }
    }

    /// Ingests an already-received [`MotionSnapshot`] through ONE serialized monotonic commit
    /// boundary (`ingest_lock`), releasing `commit_state` before observing `AuthorityGate` and
    /// delivering accepted raw telemetry to the active MCAP session in strict commit order.
    /// Returns `false` when the snapshot is stale/older-boot so callers NEVER treat rejected
    /// snapshots as fresh confirmation (P1-25).
    pub fn ingest_snapshot(&self, snap: &MotionSnapshot) -> bool {
        let _ingest_guard = lock_unpoisoned(&self.ingest_lock);
        let accepted = {
            let mut commit = lock_unpoisoned(&self.commit_state);
            commit.try_accept(snap)
        };
        if !accepted {
            return false;
        }
        self.snapshot_tx.send_modify(|v| *v = v.wrapping_add(1));
        if let Some(auth) = &self.authority {
            let _ = auth.observe_core_snapshot(snap);
        }
        if snap.sampled_at_ns == 0 {
            return true;
        }
        let sample = TelemetrySampleRecord {
            boot_id: snap.boot_id,
            original_sample_ns: snap.sampled_at_ns,
            slot: snap.slot,
            generation: snap.generation,
            torque_on_mask: snap.joint_torque_on_mask,
            unconfirmed_mask: snap.safety.unconfirmed_mask,
            ready_off: snap.ready_off,
            joint_valid_mask: snap.joint_valid_mask,
            position_rad: snap.joint_position_rad,
            velocity_rad_per_s: snap.joint_velocity_rad_per_s,
            gimbal_position_rad: snap.gimbal_position_rad,
            gimbal_stopped: snap.gimbal_stopped(),
            gimbal_stop_confirmed: snap.gimbal_stop_confirmed,
            gimbal_sample_ns: snap.gimbal_sample_ns,
            gimbal_valid_mask: snap.gimbal_valid_mask,
            gimbal_commanded_rad: snap.gimbal_commanded_rad,
            gimbal_uncertainty_rad: snap.gimbal_uncertainty_rad,
            gimbal_fault_code: snap.gimbal_fault_code,
            imu_valid: snap.imu_valid,
            imu_projected_gravity: snap.imu_projected_gravity,
            imu_angular_velocity_rad_per_s: snap.imu_angular_velocity_rad_per_s,
        };
        let _ = self.recorder.try_push_telemetry_dedup(sample);
        true
    }

    /// Subscribes to monotonic commit notifications emitted whenever a fresh [`MotionSnapshot`]
    /// is accepted by [`Self::ingest_snapshot`], allowing SSE fan-out to publish in lockstep with
    /// fresh samples instead of an unsynchronized secondary polling clock.
    pub fn subscribe_snapshot(&self) -> watch::Receiver<u64> {
        self.snapshot_tx.subscribe()
    }

    pub fn is_recorder_active(&self) -> bool {
        self.recorder.is_active()
    }

    pub fn is_agent_connected(&self) -> bool {
        self.authority
            .as_ref()
            .is_some_and(|a| a.is_agent_connected())
    }

    /// Spawns the SOLE adaptive Core UDS sampler loop (`control_hz` while MCAP recording is active;
    /// `min(control_hz, UI_TELEMETRY_MAX_HZ)` for live UI/agent monitoring). Emits a `snapshot_tx`
    /// notification on every fresh commit so SSE publishes immediately in lockstep with zero phase beat.
    pub fn spawn_recorder_sampler_loop(
        self: &Arc<Self>,
        control_hz: u32,
        sse_hub: Arc<SseBroadcastHub>,
        mut shutdown_rx: watch::Receiver<bool>,
    ) {
        let weak_sampler = Arc::downgrade(self);
        let mut sub_wake = sse_hub.subscribe_wake();
        let mut rec_wake = self.recorder_wake_tx.subscribe();
        let full_period = Duration::from_nanos(1_000_000_000u64 / u64::from(control_hz.max(1)));
        let ui_period = Duration::from_nanos(
            1_000_000_000u64 / u64::from(control_hz.clamp(1, UI_TELEMETRY_MAX_HZ)),
        );
        tokio::spawn(async move {
            let mut recording_rate = false;
            let mut ticker = tokio::time::interval(ui_period);
            ticker.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
            loop {
                if *shutdown_rx.borrow() {
                    break;
                }
                let Some(sampler) = weak_sampler.upgrade() else {
                    break;
                };
                let rec_active = sampler.is_recorder_active();
                let active_consumers = |s: &TelemetrySampler| {
                    s.is_recorder_active()
                        || sse_hub.subscriber_count() > 0
                        || s.is_agent_connected()
                };
                if !active_consumers(&sampler) {
                    let _ = sub_wake.borrow_and_update();
                    let _ = rec_wake.borrow_and_update();
                    let still_idle = !active_consumers(&sampler);
                    drop(sampler);
                    if still_idle {
                        if *shutdown_rx.borrow() {
                            break;
                        }
                        tokio::select! {
                            _ = shutdown_rx.changed() => break,
                            res = sub_wake.changed() => {
                                if res.is_err() {
                                    break;
                                }
                            }
                            res = rec_wake.changed() => {
                                if res.is_err() {
                                    break;
                                }
                            }
                        }
                    }
                    ticker.reset();
                    continue;
                }
                if rec_active != recording_rate {
                    recording_rate = rec_active;
                    ticker = tokio::time::interval(if recording_rate {
                        full_period
                    } else {
                        ui_period
                    });
                    ticker.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
                }
                let s = Arc::clone(&sampler);
                drop(sampler);
                let mut sample_task = tokio::task::spawn_blocking(move || {
                    let _ = s.refresh();
                });
                tokio::select! {
                    _ = shutdown_rx.changed() => break,
                    _ = &mut sample_task => {}
                }
                if *shutdown_rx.borrow() {
                    break;
                }
                tokio::select! {
                    _ = shutdown_rx.changed() => break,
                    _ = ticker.tick() => {}
                    res = rec_wake.changed(), if !recording_rate => {
                        if res.is_err() {
                            break;
                        }
                    }
                }
            }
        });
    }
}
