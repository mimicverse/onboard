// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Layer-0 simulation world snapshots, boot-cached static scene metadata, bounded sandbox
//! interaction state, and typed control commands shared between `sim-world.sock` and `WorldEngine`.

use std::{
    collections::{BTreeMap, BTreeSet},
    fmt, fs,
    path::{Path, PathBuf},
    sync::{
        Arc, Mutex, RwLock,
        atomic::{AtomicBool, Ordering},
        mpsc,
    },
};

use onboard_hardware_sdk::{
    clock::monotonic_ns,
    hal_rt::{MAX_BODY_JOINTS, MAX_GIMBAL_AXES},
};
use onboard_sim_engine::{
    EngineTickSnapshot, FleetStatus, WorldReadyMetadata,
    disturbance::{MAX_DIRECT_FORCE_N, MAX_DIRECT_TORQUE_NM, clamp_direct_wrench},
};
use onboard_sim_mujoco::PoseSnapshot;
use serde_json::Value;

use crate::{
    CHANNEL_CONTROL_TIMEOUT, CHANNEL_MULTI_ROBOT_TIMEOUT, ENGINE_CONTROL_TIMEOUT,
    ENGINE_MULTI_ROBOT_TIMEOUT, hal_rt_types::SimHalCore, lock_unpoisoned, peer_server::EventWake,
    read_unpoisoned, write_unpoisoned,
};

pub const MAX_PERTURB_FORCE_N: f64 = MAX_DIRECT_FORCE_N;
pub const MAX_PERTURB_TORQUE_NM: f64 = MAX_DIRECT_TORQUE_NM;
pub const OWNER_LEASE_NS: u64 = 500_000_000;
pub const DEFAULT_ROBOT_ROOT_BODY_ID: usize = 1;
pub const BODY_POSE_STRIDE: usize = 7;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum WorldMode {
    Canonical,
    InteractiveSandbox,
}

/// Structured engine/control RPC failure preserving machine-readable `code` and optional detail.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct WorldControlError {
    pub code: String,
    pub detail: Option<String>,
}

impl WorldControlError {
    pub fn code(code: impl Into<String>) -> Self {
        Self {
            code: code.into(),
            detail: None,
        }
    }

    pub fn with_detail(code: impl Into<String>, detail: impl Into<String>) -> Self {
        let detail = detail.into();
        let detail = (!detail.trim().is_empty()).then_some(detail);
        Self {
            code: code.into(),
            detail,
        }
    }
}

impl fmt::Display for WorldControlError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match &self.detail {
            Some(detail) if detail != &self.code => write!(f, "{}: {detail}", self.code),
            _ => f.write_str(&self.code),
        }
    }
}

impl std::error::Error for WorldControlError {}

/// Compact confirmation summary returned after the engine loop commits a pose reset.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ResetPoseSummary {
    pub world_epoch: u64,
    pub frame_seq: u64,
    pub root_z_m: f64,
}

/// Single typed command enum dispatched from `sim-world.sock` directly to the 50 Hz `WorldEngine` loop.
#[derive(Clone, Debug)]
pub enum WorldControlCmd {
    ResetPose {
        skill_id: String,
        slot0_only: bool,
        expected_world_epoch: u64,
    },
    SetSkillMode {
        skill_id: String,
        slot0_only: bool,
        sim_test_active: Option<bool>,
        armed_reflex_skill_id: Option<String>,
        expected_generation: Option<u64>,
        expected_world_epoch: u64,
    },
    ClearSkillMode {
        slot0_only: bool,
        expected_world_epoch: u64,
    },
    SetSkillInput {
        channels: BTreeMap<String, i64>,
    },
    SetMultiRobot {
        enabled: bool,
    },
    ApplyDisturbance {
        force_n: [f64; 3],
        duration_ms: u32,
    },
    SetSimTestActive {
        active: bool,
    },
}

impl WorldControlCmd {
    pub const fn is_multi_robot(&self) -> bool {
        matches!(self, Self::SetMultiRobot { .. })
    }

    pub const fn busy_code(&self) -> &'static str {
        match self {
            Self::ResetPose { .. } => "ResetQueueBusy",
            Self::SetSkillMode { .. } | Self::ClearSkillMode { .. } => "ModeQueueBusy",
            Self::SetSkillInput { .. } => "SkillInputQueueBusy",
            Self::SetMultiRobot { .. } => "MultiRobotQueueBusy",
            Self::ApplyDisturbance { .. } => "DisturbanceQueueBusy",
            Self::SetSimTestActive { .. } => "SimTestQueueBusy",
        }
    }

    pub const fn timeout_code(&self) -> &'static str {
        match self {
            Self::ResetPose { .. } => "ResetTimeout",
            Self::SetSkillMode { .. } | Self::ClearSkillMode { .. } => "ModeSwitchTimeout",
            Self::SetSkillInput { .. } => "SkillInputTimeout",
            Self::SetMultiRobot { .. } => "MultiRobotToggleTimeout",
            Self::ApplyDisturbance { .. } => "DisturbanceTimeout",
            Self::SetSimTestActive { .. } => "SimTestToggleTimeout",
        }
    }
}

/// Reply payload returned by the 50 Hz `WorldEngine` loop for one [`WorldControlCmd`].
#[derive(Clone, Debug)]
pub enum WorldControlReply {
    ResetPose(ResetPoseSummary),
    Ack,
    MultiRobot(Arc<EngineTickSnapshot>),
}

/// Cancellable, deadline-bounded control task queued to the 50 Hz `WorldEngine` thread.
pub struct WorldControlTask {
    pub cmd: WorldControlCmd,
    pub deadline_ns: u64,
    pub cancelled: Arc<AtomicBool>,
    pub reply_tx: mpsc::SyncSender<std::result::Result<WorldControlReply, WorldControlError>>,
}

/// Single-channel out-of-lock bridge connecting `sim-world.sock` handlers to the 50 Hz `WorldEngine` loop.
#[derive(Clone)]
pub struct WorldControlChannel {
    core: Arc<Mutex<SimHalCore>>,
    cmd_tx: mpsc::SyncSender<WorldControlTask>,
    worker_wake: Arc<EventWake>,
}

impl WorldControlChannel {
    pub fn new(
        core: Arc<Mutex<SimHalCore>>,
        cmd_tx: mpsc::SyncSender<WorldControlTask>,
        worker_wake: Arc<EventWake>,
    ) -> Self {
        Self {
            core,
            cmd_tx,
            worker_wake,
        }
    }

    pub fn is_energized(&self) -> bool {
        lock_unpoisoned(&self.core).is_energized()
    }

    /// Dispatches one typed [`WorldControlCmd`] to the 50 Hz physics loop and awaits its reply.
    pub fn execute(
        &self,
        cmd: WorldControlCmd,
    ) -> std::result::Result<WorldControlReply, WorldControlError> {
        let (inner_budget, outer_timeout) = if cmd.is_multi_robot() {
            (ENGINE_MULTI_ROBOT_TIMEOUT, CHANNEL_MULTI_ROBOT_TIMEOUT)
        } else {
            (ENGINE_CONTROL_TIMEOUT, CHANNEL_CONTROL_TIMEOUT)
        };
        let busy_code = cmd.busy_code();
        let timeout_code = cmd.timeout_code();
        let (reply_tx, reply_rx) = mpsc::sync_channel(1);
        let cancelled = Arc::new(AtomicBool::new(false));
        let budget_ns = u64::try_from(inner_budget.as_nanos()).unwrap_or(u64::MAX);
        let deadline_ns = monotonic_ns().saturating_add(budget_ns);
        let task = WorldControlTask {
            cmd,
            deadline_ns,
            cancelled: Arc::clone(&cancelled),
            reply_tx,
        };
        self.cmd_tx
            .try_send(task)
            .map_err(|_| WorldControlError::code(busy_code))?;
        self.worker_wake.notify();
        match reply_rx.recv_timeout(outer_timeout) {
            Ok(res) => res,
            Err(_) => {
                cancelled.store(true, Ordering::Release);
                Err(WorldControlError::code(timeout_code))
            }
        }
    }
}

/// Builds a cold-start [`EngineTickSnapshot`] at `world_epoch = 1` with fleet disabled.
pub fn default_tick_snapshot() -> EngineTickSnapshot {
    EngineTickSnapshot {
        step: 0,
        sampled_ns: 0,
        imu_sample_start_ns: None,
        world_epoch: 1,
        state_revision: 0,
        time_s: 0.0,
        body_q: [0.0; MAX_BODY_JOINTS],
        body_qd: [0.0; MAX_BODY_JOINTS],
        body_valid_mask: 0,
        gimbal_q: [0.0; MAX_GIMBAL_AXES],
        gimbal_valid_mask: 0,
        angular_velocity_rad_s: [0.0; 3],
        projected_gravity: [0.0, 0.0, -1.0],
        orientation_xyzw: [0.0, 0.0, 0.0, 1.0],
        body_poses: Vec::new(),
        diagnostic_contacts: Vec::new(),
        supply_voltage_mv: 0,
        body_torque_mask: 0,
        gimbal_stopped: true,
        fleet_status: FleetStatus::Disabled,
        fleet_payload: None,
        active_pushes: Vec::new(),
        skill_eval: None,
        pose_snapshot: PoseSnapshot {
            sampled_at_ns: 0,
            qpos: Vec::new(),
            mocap_pos: Vec::new(),
            mocap_quat: Vec::new(),
        },
    }
}

/// Extracts the root body's world Z height in meters from an [`EngineTickSnapshot`].
pub fn robot_root_z_m(snap: &EngineTickSnapshot, robot_root_body_id: usize) -> f64 {
    let idx = robot_root_body_id
        .max(DEFAULT_ROBOT_ROOT_BODY_ID)
        .saturating_sub(1)
        .saturating_mul(BODY_POSE_STRIDE)
        .saturating_add(2);
    snap.body_poses.get(idx).copied().unwrap_or(0.0)
}

/// Immutable startup-verified static scene & asset metadata served lock-free with zero disk I/O
/// on `GetScene`, `GetAsset`, and `ListPoses`.
#[derive(Clone, Debug)]
pub struct StaticWorldAssets {
    pub world_artifact_dir: Option<PathBuf>,
    pub robot_root_body_id: usize,
    pub allowed_poses: BTreeSet<String>,
    pub robot_mass_kg: f64,
    pub simulation_tests: Value,
    pub continuous_capabilities: Value,
    raw_scene_doc: Option<Value>,
    interactable_body_ids: Option<BTreeSet<u32>>,
}

impl StaticWorldAssets {
    pub fn empty(world_artifact_dir: Option<PathBuf>) -> Self {
        let raw_scene_doc = read_scene_doc_from_disk(world_artifact_dir.as_deref());
        let (interactable_body_ids, root_id) = extract_scene_doc_metadata(raw_scene_doc.as_ref());
        Self {
            world_artifact_dir,
            robot_root_body_id: root_id.unwrap_or(DEFAULT_ROBOT_ROOT_BODY_ID),
            allowed_poses: BTreeSet::new(),
            robot_mass_kg: 0.0,
            simulation_tests: serde_json::json!({}),
            continuous_capabilities: serde_json::json!([]),
            raw_scene_doc,
            interactable_body_ids,
        }
    }

    /// Hydrates static assets from verified boot metadata and optional in-memory `scene_doc`
    /// (falling back to a single boot-time disk read only if `scene_doc` is `None`).
    pub fn from_ready(
        world_artifact_dir: Option<PathBuf>,
        ready: &WorldReadyMetadata,
        scene_doc: Option<&Value>,
    ) -> Self {
        let raw_scene_doc = scene_doc
            .cloned()
            .or_else(|| read_scene_doc_from_disk(world_artifact_dir.as_deref()));
        let (interactable_body_ids, _) = extract_scene_doc_metadata(raw_scene_doc.as_ref());
        let allowed_poses = ready
            .canonical_poses
            .iter()
            .map(|p| p.trim().to_owned())
            .filter(|p| !p.is_empty())
            .collect();
        Self {
            world_artifact_dir,
            robot_root_body_id: ready.robot_root_body_id.max(DEFAULT_ROBOT_ROOT_BODY_ID),
            allowed_poses,
            robot_mass_kg: ready.robot_mass_kg,
            simulation_tests: ready.simulation_tests.clone(),
            continuous_capabilities: ready.continuous_capabilities.clone(),
            raw_scene_doc,
            interactable_body_ids,
        }
    }

    pub fn is_allowed_pose(&self, skill_id: &str) -> bool {
        let trimmed = skill_id.trim();
        !trimmed.is_empty() && self.allowed_poses.contains(trimmed)
    }

    /// Builds the enriched `world-scene.json` payload strictly from in-memory metadata (0 disk reads).
    pub fn build_enriched_scene(&self) -> Option<Arc<Value>> {
        let mut val = self.raw_scene_doc.clone()?;
        if let Some(obj) = val.as_object_mut() {
            obj.insert(
                "allowed_poses".to_owned(),
                serde_json::json!(&self.allowed_poses),
            );
            if self.robot_mass_kg > 0.0 {
                obj.insert(
                    "robot_mass_kg".to_owned(),
                    serde_json::json!(self.robot_mass_kg),
                );
            }
            obj.insert("simulation_tests".to_owned(), self.simulation_tests.clone());
            obj.insert(
                "continuous_capabilities".to_owned(),
                self.continuous_capabilities.clone(),
            );
            obj.entry("robot_root_body_id".to_owned())
                .or_insert_with(|| serde_json::json!(self.robot_root_body_id));
        }
        Some(Arc::new(val))
    }

    /// Validates and stats a `<64-hex>.bin` asset path outside any lock.
    pub fn resolve_asset_payload(&self, asset: &str) -> std::result::Result<Value, &'static str> {
        let valid = asset.starts_with("assets/")
            && asset.ends_with(".bin")
            && asset.len() == "assets/".len() + 64 + ".bin".len()
            && asset["assets/".len()..asset.len() - 4]
                .bytes()
                .all(|b| matches!(b, b'0'..=b'9' | b'a'..=b'f'));
        if !valid {
            return Err("InvalidAssetPath");
        }
        if let Some(dir) = &self.world_artifact_dir {
            let path = dir.join(asset);
            if let Ok(meta) = fs::symlink_metadata(&path)
                && meta.file_type().is_file()
            {
                return Ok(serde_json::json!({
                    "bytes_len": meta.len(),
                    "asset": asset,
                    "resolved_path": path.to_string_lossy(),
                }));
            }
        }
        Err("AssetNotFound")
    }
}

/// Compact interactive-sandbox ownership & bounded drag-wrench state.
#[derive(Clone, Debug)]
pub struct InteractionState {
    pub world_mode: WorldMode,
    pub owner_generation: u64,
    pub owner_token: Option<String>,
    pub owner_expires_ns: u64,
    pub selected_body_id: Option<u32>,
    pub last_sequence: u64,
    pub clamped_force_n: [f64; 3],
    pub interactable_body_ids: Option<BTreeSet<u32>>,
    pub protected_body_ids: BTreeSet<u32>,
}

impl InteractionState {
    pub fn new(world_mode: WorldMode, interactable_body_ids: Option<BTreeSet<u32>>) -> Self {
        Self {
            world_mode,
            owner_generation: 0,
            owner_token: None,
            owner_expires_ns: 0,
            selected_body_id: None,
            last_sequence: 0,
            clamped_force_n: [0.0; 3],
            interactable_body_ids,
            protected_body_ids: BTreeSet::from([0]),
        }
    }

    pub fn is_body_interactable(&self, bid: u32) -> bool {
        bid > 0
            && !self.protected_body_ids.contains(&bid)
            && self
                .interactable_body_ids
                .as_ref()
                .is_some_and(|allowed| allowed.contains(&bid))
    }

    pub fn expire_owner_if_needed(&mut self, now_ns: u64) {
        if self.owner_token.is_some() && now_ns > self.owner_expires_ns {
            self.clear_owner();
        }
    }

    pub fn clear_owner(&mut self) {
        self.owner_token = None;
        self.selected_body_id = None;
        self.clamped_force_n = [0.0; 3];
    }

    pub fn apply_clamped_perturbation(
        &mut self,
        raw_force: [f64; 3],
        raw_torque: [f64; 3],
    ) -> ([f64; 3], [f64; 3]) {
        let (f, t) = clamp_direct_wrench(raw_force, raw_torque);
        self.clamped_force_n = f;
        (f, t)
    }
}

/// Shared lock-free-read simulation world state publishing zero-copy `Arc<EngineTickSnapshot>`.
pub struct WorldState {
    static_assets: Arc<StaticWorldAssets>,
    cached_scene: Option<Arc<Value>>,
    snapshot: RwLock<Arc<EngineTickSnapshot>>,
    interaction: Mutex<InteractionState>,
    perturb_active: AtomicBool,
}

impl WorldState {
    pub fn new(world_mode: WorldMode, world_artifact_dir: Option<PathBuf>) -> Self {
        let static_assets = Arc::new(StaticWorldAssets::empty(world_artifact_dir));
        Self::with_static_assets(world_mode, static_assets)
    }

    pub fn with_static_assets(
        world_mode: WorldMode,
        static_assets: Arc<StaticWorldAssets>,
    ) -> Self {
        let cached_scene = static_assets.build_enriched_scene();
        let interactable = static_assets.interactable_body_ids.clone();
        Self {
            static_assets,
            cached_scene,
            snapshot: RwLock::new(Arc::new(default_tick_snapshot())),
            interaction: Mutex::new(InteractionState::new(world_mode, interactable)),
            perturb_active: AtomicBool::new(false),
        }
    }

    pub fn from_ready(
        world_mode: WorldMode,
        world_artifact_dir: Option<PathBuf>,
        ready: &WorldReadyMetadata,
        scene_doc: Option<&Value>,
        initial: Arc<EngineTickSnapshot>,
    ) -> Self {
        let static_assets = Arc::new(StaticWorldAssets::from_ready(
            world_artifact_dir,
            ready,
            scene_doc,
        ));
        let state = Self::with_static_assets(world_mode, static_assets);
        let _ = state.publish_snapshot(initial, false);
        state
    }

    /// Lock-free access to immutable static scene & asset metadata.
    pub fn static_assets(&self) -> &Arc<StaticWorldAssets> {
        &self.static_assets
    }

    /// Zero-disk-I/O boot-cached enriched `world-scene.json` payload served on `GetScene`.
    pub fn cached_scene_payload(&self) -> Option<Arc<Value>> {
        self.cached_scene.as_ref().map(Arc::clone)
    }

    /// Nanosecond `Arc::clone` of the latest immutable [`EngineTickSnapshot`].
    pub fn snapshot(&self) -> Arc<EngineTickSnapshot> {
        Arc::clone(&read_unpoisoned(&self.snapshot))
    }

    pub fn world_epoch(&self) -> u64 {
        read_unpoisoned(&self.snapshot).world_epoch
    }

    pub fn perturb_active(&self) -> bool {
        self.perturb_active.load(Ordering::Acquire)
    }

    /// Runs a short mutation against [`InteractionState`] and synchronizes the lock-free `perturb_active` flag.
    pub fn with_interaction<R>(&self, f: impl FnOnce(&mut InteractionState) -> R) -> R {
        let mut g = lock_unpoisoned(&self.interaction);
        let out = f(&mut g);
        self.perturb_active
            .store(g.selected_body_id.is_some(), Ordering::Release);
        out
    }

    /// Synchronizes protected body IDs (body 0, Slot 0, and attached companions) from
    /// [`onboard_sim_engine::InteractionEngine`], dropping any newly protected selection.
    pub fn sync_protected_body_ids(&self, protected: &BTreeSet<usize>) {
        self.with_interaction(|i| {
            i.protected_body_ids.clear();
            i.protected_body_ids.insert(0);
            for &bid in protected {
                if let Ok(id32) = u32::try_from(bid) {
                    i.protected_body_ids.insert(id32);
                }
            }
            if i.selected_body_id
                .is_some_and(|sel| i.protected_body_ids.contains(&sel))
            {
                i.selected_body_id = None;
                i.clamped_force_n = [0.0; 3];
            }
        });
    }

    /// Samples current sandbox drag wrench for the 50 Hz physics loop, expiring stale leases.
    pub fn sample_perturbation(&self, now_ns: u64) -> (Option<u32>, [f64; 3]) {
        self.with_interaction(|i| {
            i.expire_owner_if_needed(now_ns);
            (i.selected_body_id, i.clamped_force_n)
        })
    }

    /// Single atomic snapshot publisher replacing all prior per-event copy/merge paths.
    ///
    /// Performs a zero-copy `Arc` pointer swap on every steady-state tick; revokes interactive
    /// sandbox ownership whenever `world_epoch` advances or `bump_epoch` is requested (e.g. reset).
    pub fn publish_snapshot(
        &self,
        mut snap: Arc<EngineTickSnapshot>,
        bump_epoch: bool,
    ) -> Arc<EngineTickSnapshot> {
        let (clear_owner, prev_snap) = {
            let mut guard = write_unpoisoned(&self.snapshot);
            let prev = &**guard;
            let min_epoch = if bump_epoch && snap.world_epoch <= prev.world_epoch {
                prev.world_epoch.saturating_add(1).max(1)
            } else {
                prev.world_epoch.max(1)
            };
            let need_epoch_fix = snap.world_epoch < min_epoch;
            let need_poses_keep = snap.body_poses.is_empty() && !prev.body_poses.is_empty();
            if need_epoch_fix || need_poses_keep {
                let m = Arc::make_mut(&mut snap);
                if need_epoch_fix {
                    m.world_epoch = min_epoch;
                }
                if need_poses_keep {
                    m.body_poses = prev.body_poses.clone();
                }
            }
            let advanced = snap.world_epoch > prev.world_epoch;
            let displaced = std::mem::replace(&mut *guard, Arc::clone(&snap));
            (advanced || bump_epoch, displaced)
        };
        drop(prev_snap);
        if clear_owner {
            self.with_interaction(InteractionState::clear_owner);
        }
        snap
    }

    /// Adopts a monotonic `world_epoch` returned by a lightweight control ACK.
    pub fn sync_world_epoch(&self, plant_epoch: u64) {
        let (advanced, prev_snap) = {
            let mut guard = write_unpoisoned(&self.snapshot);
            if plant_epoch > guard.world_epoch {
                let mut next = (**guard).clone();
                next.world_epoch = plant_epoch;
                let displaced = std::mem::replace(&mut *guard, Arc::new(next));
                (true, Some(displaced))
            } else {
                (false, None)
            }
        };
        drop(prev_snap);
        if advanced {
            self.with_interaction(InteractionState::clear_owner);
        }
    }
}

fn read_scene_doc_from_disk(artifact_dir: Option<&Path>) -> Option<Value> {
    let dir = artifact_dir?;
    let raw = fs::read_to_string(dir.join("world-scene.json")).ok()?;
    serde_json::from_str::<Value>(&raw).ok()
}

fn extract_scene_doc_metadata(doc: Option<&Value>) -> (Option<BTreeSet<u32>>, Option<usize>) {
    let Some(doc) = doc else {
        return (None, None);
    };
    let root_body_id = doc
        .get("robot_root_body_id")
        .and_then(|v| v.as_u64())
        .and_then(|v| usize::try_from(v).ok())
        .filter(|&id| id >= 1);
    let interactable = doc.get("bodies").and_then(|v| v.as_array()).map(|bodies| {
        let mut allowed = BTreeSet::new();
        for b in bodies {
            if b.get("is_interactable").and_then(|v| v.as_bool()) == Some(true)
                && let Some(id) = b
                    .get("id")
                    .and_then(|v| v.as_u64())
                    .and_then(|v| u32::try_from(v).ok())
                && id > 0
            {
                allowed.insert(id);
            }
        }
        allowed
    });
    (interactable, root_body_id)
}
