// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Simulation-only `sim-world.sock` protocol handler and zero-thread-churn RPC server.
//!
//! - Fast read-only & interaction RPCs (`GetScene`, `ListPoses`, `GetAsset`, `GetPoses`,
//!   `Interact`) execute inline on the blocking accept thread with zero per-RPC thread creation
//!   and zero disk I/O (`GetScene` serves boot-cached `Arc<Value>`).
//! - Blocking engine-control RPCs (`ResetPose`, `SetSkillMode`, `SetSkillInput`, `SetMultiRobot`,
//!   `ApplyDisturbance`, `SetSimTestActive`) dispatch onto ONE dedicated control-RPC worker thread
//!   so slow `SetMultiRobot` compiles never HOL-block concurrent 50 Hz `GetPoses` reads.

use std::{
    collections::BTreeMap,
    fs,
    io::{self, BufRead, BufReader, Read, Write},
    os::fd::AsFd,
    os::unix::net::{UnixListener, UnixStream},
    path::Path,
    sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
        mpsc,
    },
    thread,
    time::{Duration, Instant},
};

use anyhow::{Context, Result, ensure};
use onboard_hardware_sdk::clock::monotonic_ns;
use onboard_sim_engine::{EngineTickSnapshot, FleetStatus};
use onboard_sim_mujoco::{
    PollListenerEvent, WakeHandle, WakePipe, path_dev_ino, poll_listener_or_wake,
    remove_socket_if_same_inode,
};
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};

pub use crate::sim_world_state::{
    DEFAULT_ROBOT_ROOT_BODY_ID, InteractionState, MAX_PERTURB_FORCE_N, MAX_PERTURB_TORQUE_NM,
    OWNER_LEASE_NS, ResetPoseSummary, StaticWorldAssets, WorldControlChannel, WorldControlCmd,
    WorldControlError, WorldControlReply, WorldControlTask, WorldMode, WorldState,
    default_tick_snapshot, robot_root_z_m,
};

/// Default pointer-drag force sensitivity (Newtons per normalized screen drag unit),
/// still hard-bounded by [`MAX_PERTURB_FORCE_N`].
pub const DRAG_FORCE_SCALE_N: f64 = 120.0;
const WORLD_INLINE_DEADLINE: Duration = Duration::from_millis(500);
const WORLD_CLIENT_WRITE_TIMEOUT: Duration = Duration::from_secs(5);
const WORLD_ACCEPT_POLL_MS: i32 = 250;
const MAX_WORLD_REQUEST_BYTES: usize = 64 * 1024;
const CONTROL_WORKER_QUEUE_CAP: usize = 16;

#[derive(Debug, Deserialize)]
#[serde(tag = "op", rename_all = "snake_case")]
pub enum SimWorldRequest {
    GetScene,
    ListPoses,
    GetAsset {
        asset: String,
    },
    GetPoses,
    ResetPose {
        skill_id: String,
        #[serde(default)]
        slot0_only: bool,
    },
    SetSkillMode {
        skill_id: String,
        #[serde(default)]
        slot0_only: bool,
        #[serde(default)]
        sim_test_active: Option<bool>,
        #[serde(default)]
        armed_reflex_skill_id: Option<String>,
        #[serde(default)]
        expected_generation: Option<u64>,
    },
    ClearSkillMode {
        #[serde(default)]
        slot0_only: bool,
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
    Interact {
        sequence: u64,
        world_epoch: u64,
        owner_generation: u64,
        owner_token: Option<String>,
        action: Value,
    },
}

impl SimWorldRequest {
    const fn is_blocking_engine_op(&self) -> bool {
        matches!(
            self,
            Self::ResetPose { .. }
                | Self::SetSkillMode { .. }
                | Self::ClearSkillMode { .. }
                | Self::SetSkillInput { .. }
                | Self::SetMultiRobot { .. }
                | Self::ApplyDisturbance { .. }
                | Self::SetSimTestActive { .. }
        )
    }
}

#[derive(Debug, Default, Serialize)]
pub struct SimWorldResponse {
    pub ok: bool,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub code: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub error: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub world_epoch: Option<u64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub frame_seq: Option<u64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub owner_generation: Option<u64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub owner_token: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub body_id: Option<u32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub perturb_active: Option<bool>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub payload: Option<Value>,
}

impl SimWorldResponse {
    pub fn err(code: impl Into<String>) -> Self {
        Self {
            code: Some(code.into()),
            ..Self::default()
        }
    }

    pub fn err_with_detail(code: impl Into<String>, detail: impl Into<String>) -> Self {
        let detail = detail.into();
        let error = (!detail.trim().is_empty()).then_some(detail);
        Self {
            error,
            ..Self::err(code)
        }
    }

    pub fn from_control_err(err: WorldControlError) -> Self {
        match err.detail {
            Some(detail) => Self::err_with_detail(err.code, detail),
            None => Self::err(err.code),
        }
    }

    fn ok_with_epoch(world_epoch: u64, frame_seq: u64, payload: Option<Value>) -> Self {
        Self {
            ok: true,
            world_epoch: Some(world_epoch),
            frame_seq: Some(frame_seq),
            payload,
            ..Self::default()
        }
    }

    fn ok_static_payload(payload: Option<Value>) -> Self {
        Self {
            ok: true,
            payload,
            ..Self::default()
        }
    }

    fn ok_snapshot(snap: &EngineTickSnapshot, payload: Option<Value>) -> Self {
        Self::ok_with_epoch(snap.world_epoch, snap.step, payload)
    }
}

/// Dispatches one `SimWorldRequest` using lock-free immutable `Arc<EngineTickSnapshot>` reads
/// and the single-channel [`WorldControlChannel`] for mutating engine commands.
pub fn dispatch_world_request(
    world: &Arc<WorldState>,
    req: SimWorldRequest,
    ctl: &WorldControlChannel,
) -> SimWorldResponse {
    match req {
        SimWorldRequest::GetScene => match world.cached_scene_payload() {
            Some(val) => SimWorldResponse::ok_static_payload(Some((*val).clone())),
            None => SimWorldResponse::err("SceneUnavailable"),
        },
        SimWorldRequest::ListPoses => SimWorldResponse::ok_static_payload(Some(json!({
            "allowed_poses": &world.static_assets().allowed_poses
        }))),
        SimWorldRequest::GetAsset { asset } => {
            match world.static_assets().resolve_asset_payload(&asset) {
                Ok(val) => SimWorldResponse::ok_static_payload(Some(val)),
                Err(code) => SimWorldResponse::err(code),
            }
        }
        SimWorldRequest::GetPoses => {
            let snap = world.snapshot();
            let multi_robot_enabled = snap.fleet_status.is_active_or_loading();
            let mut body = json!({
                "body_poses": snap.body_poses,
                "diagnostic_contacts": snap.diagnostic_contacts,
                "multi_robot_enabled": multi_robot_enabled,
                "active_pushes": snap.active_pushes,
            });
            if let Some(fleet) = snap.fleet_payload.as_ref()
                && (multi_robot_enabled || snap.fleet_status == FleetStatus::Failed)
                && let Some(obj) = body.as_object_mut()
            {
                obj.insert("fleet".to_owned(), fleet.clone());
            }
            if let Some(eval) = snap.skill_eval.as_ref()
                && let Some(obj) = body.as_object_mut()
            {
                obj.insert("skill_eval".to_owned(), eval.clone());
            }
            let mut resp = SimWorldResponse::ok_snapshot(&snap, Some(body));
            resp.perturb_active = Some(world.perturb_active());
            resp
        }
        SimWorldRequest::ResetPose {
            skill_id,
            slot0_only,
        } => {
            if ctl.is_energized() {
                return SimWorldResponse::err("Busy");
            }
            let trimmed = skill_id.trim().to_owned();
            if !trimmed.is_empty() && !world.static_assets().is_allowed_pose(&trimmed) {
                return SimWorldResponse::err("UnknownSkillPose");
            }
            world.with_interaction(|i| i.expire_owner_if_needed(monotonic_ns()));
            let expected_world_epoch = world.world_epoch();
            match ctl.execute(WorldControlCmd::ResetPose {
                skill_id: trimmed.clone(),
                slot0_only,
                expected_world_epoch,
            }) {
                Ok(WorldControlReply::ResetPose(summary)) => {
                    let mut resp = SimWorldResponse::ok_with_epoch(
                        summary.world_epoch,
                        summary.frame_seq,
                        Some(json!({ "skill_id": trimmed, "root_z_m": summary.root_z_m })),
                    );
                    resp.perturb_active = Some(false);
                    resp
                }
                Ok(_) => SimWorldResponse::err("UnexpectedReply"),
                Err(err) => SimWorldResponse::from_control_err(err),
            }
        }
        SimWorldRequest::SetSkillMode {
            skill_id,
            slot0_only,
            sim_test_active,
            armed_reflex_skill_id,
            expected_generation,
        } => {
            let trimmed = skill_id.trim().to_owned();
            if trimmed.is_empty() {
                return SimWorldResponse::err("InvalidSkillId");
            }
            let armed_reflex = match armed_reflex_skill_id {
                Some(raw) => {
                    let t = raw.trim().to_owned();
                    if t.is_empty() {
                        return SimWorldResponse::err("InvalidArmedReflexSkillId");
                    }
                    Some(t)
                }
                None => None,
            };
            if matches!(expected_generation, Some(0)) {
                return SimWorldResponse::err("InvalidExpectedGeneration");
            }
            let expected_world_epoch = world.world_epoch();
            if let Err(err) = ctl.execute(WorldControlCmd::SetSkillMode {
                skill_id: trimmed.clone(),
                slot0_only,
                sim_test_active,
                armed_reflex_skill_id: armed_reflex.clone(),
                expected_generation,
                expected_world_epoch,
            }) {
                return SimWorldResponse::from_control_err(err);
            }
            let snap = world.snapshot();
            let mut body = json!({ "skill_id": trimmed });
            if let (Some(reflex), Some(obj)) = (armed_reflex, body.as_object_mut()) {
                obj.insert("armed_reflex_skill_id".to_owned(), json!(reflex));
            }
            SimWorldResponse::ok_snapshot(&snap, Some(body))
        }
        SimWorldRequest::ClearSkillMode { slot0_only } => {
            let expected_world_epoch = world.world_epoch();
            if let Err(err) = ctl.execute(WorldControlCmd::ClearSkillMode {
                slot0_only,
                expected_world_epoch,
            }) {
                return SimWorldResponse::from_control_err(err);
            }
            SimWorldResponse::ok_snapshot(
                &world.snapshot(),
                Some(json!({ "skill_id": Value::Null })),
            )
        }
        SimWorldRequest::SetSkillInput { channels } => {
            if let Err(err) = ctl.execute(WorldControlCmd::SetSkillInput { channels }) {
                return SimWorldResponse::from_control_err(err);
            }
            let snap = world.snapshot();
            SimWorldResponse::ok_snapshot(&snap, None)
        }
        SimWorldRequest::SetMultiRobot { enabled } => {
            // Single publisher: engine thread publishes the snapshot before replying.
            let snap = match ctl.execute(WorldControlCmd::SetMultiRobot { enabled }) {
                Ok(WorldControlReply::MultiRobot(snap)) => snap,
                Ok(_) => return SimWorldResponse::err("UnexpectedReply"),
                Err(err) => return SimWorldResponse::from_control_err(err),
            };
            SimWorldResponse::ok_snapshot(
                &snap,
                Some(json!({
                    "enabled": snap.fleet_status.is_active_or_loading(),
                    "fleet": snap.fleet_payload,
                })),
            )
        }
        SimWorldRequest::ApplyDisturbance {
            force_n,
            duration_ms,
        } => {
            if let Err(err) = ctl.execute(WorldControlCmd::ApplyDisturbance {
                force_n,
                duration_ms,
            }) {
                return SimWorldResponse::from_control_err(err);
            }
            let snap = world.snapshot();
            SimWorldResponse::ok_snapshot(&snap, None)
        }
        SimWorldRequest::SetSimTestActive { active } => {
            if let Err(err) = ctl.execute(WorldControlCmd::SetSimTestActive { active }) {
                return SimWorldResponse::from_control_err(err);
            }
            let snap = world.snapshot();
            SimWorldResponse::ok_snapshot(&snap, None)
        }
        SimWorldRequest::Interact {
            sequence,
            world_epoch,
            owner_generation,
            owner_token,
            action,
        } => {
            let snap = world.snapshot();
            let now = monotonic_ns();
            let input = InteractInput {
                sequence,
                world_epoch,
                owner_generation,
                owner_token,
                action,
            };
            world.with_interaction(|inter| {
                inter.expire_owner_if_needed(now);
                handle_interact(inter, &snap, now, input)
            })
        }
    }
}

struct InteractInput {
    sequence: u64,
    world_epoch: u64,
    owner_generation: u64,
    owner_token: Option<String>,
    action: Value,
}

fn handle_interact(
    inter: &mut InteractionState,
    snap: &EngineTickSnapshot,
    now: u64,
    inp: InteractInput,
) -> SimWorldResponse {
    if inter.world_mode != WorldMode::InteractiveSandbox {
        return SimWorldResponse::err("CanonicalModeForbidsInteraction");
    }
    if inp.sequence <= inter.last_sequence {
        return SimWorldResponse::err("StaleSequence");
    }
    inter.last_sequence = inp.sequence;
    let kind = inp
        .action
        .get("kind")
        .and_then(|v| v.as_str())
        .unwrap_or("");
    match kind {
        "acquire_owner" => {
            inter.owner_generation = inter.owner_generation.saturating_add(1);
            let token = format!("sim-owner-{}-{}", snap.world_epoch, inter.owner_generation);
            inter.owner_token = Some(token.clone());
            inter.owner_expires_ns = now.saturating_add(OWNER_LEASE_NS);
            SimWorldResponse {
                owner_generation: Some(inter.owner_generation),
                owner_token: Some(token),
                perturb_active: Some(false),
                ..SimWorldResponse::ok_snapshot(snap, None)
            }
        }
        "select" => {
            if inp.world_epoch != snap.world_epoch {
                return SimWorldResponse::err("EpochMismatch");
            }
            if inp.owner_generation != inter.owner_generation
                || inp.owner_token.as_deref() != inter.owner_token.as_deref()
                || inter.owner_token.is_none()
            {
                return SimWorldResponse::err("OwnerRevoked");
            }
            if let Some(mode) = inp.action.get("mode").and_then(|v| v.as_str())
                && mode != "translate"
            {
                return SimWorldResponse::err("UnsupportedInteractionMode");
            }
            let Some(bid) = inp
                .action
                .get("body_id")
                .and_then(|v| v.as_u64())
                .and_then(|v| u32::try_from(v).ok())
                .filter(|&id| id > 0)
            else {
                return SimWorldResponse::err("InvalidBodyId");
            };
            if !inter.is_body_interactable(bid) {
                return SimWorldResponse::err("BodyNotInteractable");
            }
            inter.owner_expires_ns = now.saturating_add(OWNER_LEASE_NS);
            inter.selected_body_id = Some(bid);
            SimWorldResponse {
                owner_generation: Some(inter.owner_generation),
                body_id: Some(bid),
                perturb_active: Some(true),
                ..SimWorldResponse::ok_snapshot(snap, None)
            }
        }
        "move_perturb" => {
            if inp.owner_generation != inter.owner_generation
                || inp.owner_token.as_deref() != inter.owner_token.as_deref()
                || inter.selected_body_id.is_none()
            {
                return SimWorldResponse::err("OwnerRevoked");
            }
            let action_type = inp
                .action
                .get("action_type")
                .and_then(|v| v.as_str())
                .unwrap_or("move_h");
            if !matches!(action_type, "move_h" | "move_v") {
                return SimWorldResponse::err("UnsupportedInteractionMode");
            }
            inter.owner_expires_ns = now.saturating_add(OWNER_LEASE_NS);
            let reldx = inp
                .action
                .get("reldx")
                .and_then(|v| v.as_f64())
                .unwrap_or(0.0);
            let reldy = inp
                .action
                .get("reldy")
                .and_then(|v| v.as_f64())
                .unwrap_or(0.0);
            if !reldx.is_finite() || !reldy.is_finite() {
                return SimWorldResponse::err("InvalidAction");
            }
            let drag_scale_n = inp
                .action
                .get("drag_force_scale_n")
                .and_then(|v| v.as_f64())
                .filter(|v| v.is_finite() && *v > 0.0)
                .unwrap_or(DRAG_FORCE_SCALE_N);
            let force = if action_type == "move_v" {
                [0.0, 0.0, reldy * drag_scale_n]
            } else {
                [reldx * drag_scale_n, reldy * drag_scale_n, 0.0]
            };
            let (clamped_f, clamped_t) = inter.apply_clamped_perturbation(force, [0.0, 0.0, 0.0]);
            SimWorldResponse {
                owner_generation: Some(inter.owner_generation),
                body_id: inter.selected_body_id,
                perturb_active: Some(true),
                ..SimWorldResponse::ok_snapshot(
                    snap,
                    Some(json!({ "clamped_force_n": clamped_f, "clamped_torque_nm": clamped_t })),
                )
            }
        }
        "end_perturb" => {
            inter.selected_body_id = None;
            inter.clamped_force_n = [0.0; 3];
            SimWorldResponse {
                owner_generation: Some(inter.owner_generation),
                perturb_active: Some(false),
                ..SimWorldResponse::ok_snapshot(snap, None)
            }
        }
        "release_owner" => {
            if inp.owner_token.as_deref() == inter.owner_token.as_deref() {
                inter.clear_owner();
            }
            SimWorldResponse {
                perturb_active: Some(false),
                ..SimWorldResponse::ok_snapshot(snap, None)
            }
        }
        "reset_world_objects" => SimWorldResponse::err_with_detail(
            "UnsupportedOperation",
            "reset_world_objects is not implemented in physics",
        ),
        _ => SimWorldResponse::err("InvalidAction"),
    }
}

/// RAII handle for the wakeable non-blocking `sim-world.sock` server with zero per-RPC thread creation.
///
/// Calling [`Self::join`] or dropping the handle signals `shutdown`, wakes `poll()` immediately via
/// [`WakeHandle`] (eliminating self-connect deadlocks), and joins both fixed threads cleanly.
pub struct WorldSocketServer {
    shutdown: Arc<AtomicBool>,
    wake: WakeHandle,
    accept_handle: Option<thread::JoinHandle<()>>,
    ctl_handle: Option<thread::JoinHandle<()>>,
}

impl WorldSocketServer {
    fn signal_and_wake(&self) {
        self.shutdown.store(true, Ordering::Release);
        self.wake.wake();
    }

    pub fn join(mut self) -> thread::Result<()> {
        self.signal_and_wake();
        let r1 = self
            .accept_handle
            .take()
            .map_or(Ok(()), thread::JoinHandle::join);
        let r2 = self
            .ctl_handle
            .take()
            .map_or(Ok(()), thread::JoinHandle::join);
        r1.and(r2)
    }
}

impl Drop for WorldSocketServer {
    fn drop(&mut self) {
        self.signal_and_wake();
        if let Some(h) = self.accept_handle.take() {
            let _ = h.join();
        }
        if let Some(h) = self.ctl_handle.take() {
            let _ = h.join();
        }
    }
}

/// Spawns the zero-thread-churn, non-HOL-blocking `sim-world.sock` JSON RPC server.
///
/// Fast reads (`GetScene`, `ListPoses`, `GetAsset`, `GetPoses`, `Interact`) run inline on the
/// wakeable accept thread (0 OS threads created per RPC at 50 Hz); blocking engine-control RPCs
/// (`ResetPose`, `SetMultiRobot`, etc.) run on ONE fixed background worker thread.
pub fn spawn_world_socket_server(
    socket_path: &Path,
    world: Arc<WorldState>,
    shutdown: Arc<AtomicBool>,
    ctl: WorldControlChannel,
) -> Result<WorldSocketServer> {
    if let Some(parent) = socket_path.parent()
        && !parent.as_os_str().is_empty()
    {
        fs::create_dir_all(parent)?;
    }
    if socket_path.exists() {
        let _ = fs::remove_file(socket_path);
    }
    let listener = UnixListener::bind(socket_path)
        .with_context(|| format!("bind sim-world socket {}", socket_path.display()))?;
    listener
        .set_nonblocking(true)
        .context("set sim-world listener nonblocking")?;
    ensure!(socket_path.exists(), "sim-world socket bound");
    let bound_id = path_dev_ino(socket_path);
    let path_owned = socket_path.to_path_buf();
    let wake_pipe = WakePipe::new().context("create sim-world wake pipe")?;
    let wake = wake_pipe.handle();

    let (ctl_tx, ctl_rx) =
        mpsc::sync_channel::<(UnixStream, SimWorldRequest)>(CONTROL_WORKER_QUEUE_CAP);
    let ctl_world = Arc::clone(&world);
    let ctl_chan = ctl.clone();
    let ctl_shutdown = Arc::clone(&shutdown);
    let ctl_handle = thread::Builder::new()
        .name("sim-world-ctl".to_owned())
        .spawn(move || {
            while let Ok((stream, req)) = ctl_rx.recv() {
                if ctl_shutdown.load(Ordering::Acquire) {
                    break;
                }
                let resp = dispatch_world_request(&ctl_world, req, &ctl_chan);
                let _ = write_world_response_timeout(stream, &resp, WORLD_CLIENT_WRITE_TIMEOUT);
            }
        })
        .context("spawn sim-world-ctl worker thread")?;

    let accept_path = path_owned;
    let accept_shutdown = Arc::clone(&shutdown);
    let accept_handle = thread::Builder::new()
        .name("sim-world-accept".to_owned())
        .spawn(move || {
            while !accept_shutdown.load(Ordering::Acquire) {
                match poll_listener_or_wake(
                    listener.as_fd(),
                    wake_pipe.read_fd(),
                    WORLD_ACCEPT_POLL_MS,
                ) {
                    Ok(PollListenerEvent::Readable) => loop {
                        if accept_shutdown.load(Ordering::Acquire) {
                            break;
                        }
                        match listener.accept() {
                            Ok((stream, _)) => {
                                let _ = stream.set_nonblocking(false);
                                let _ = route_world_client(stream, &world, &ctl, &ctl_tx);
                            }
                            Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
                            Err(e) if e.kind() == io::ErrorKind::WouldBlock => break,
                            Err(_) => break,
                        }
                    },
                    Ok(PollListenerEvent::Woken) => {
                        wake_pipe.drain();
                    }
                    Ok(PollListenerEvent::Timeout) => {}
                    Err(_) => break,
                }
            }
            drop(ctl_tx);
            drop(listener);
            remove_socket_if_same_inode(&accept_path, bound_id);
        })
        .context("spawn sim-world-accept thread")?;

    Ok(WorldSocketServer {
        shutdown,
        wake,
        accept_handle: Some(accept_handle),
        ctl_handle: Some(ctl_handle),
    })
}

fn write_world_response_timeout(
    mut stream: UnixStream,
    resp: &SimWorldResponse,
    timeout: Duration,
) -> Result<()> {
    let _ = stream.set_write_timeout(Some(timeout));
    let mut encoded = serde_json::to_string(resp)?;
    encoded.push('\n');
    stream.write_all(encoded.as_bytes())?;
    Ok(())
}

fn route_world_client(
    stream: UnixStream,
    world: &Arc<WorldState>,
    ctl: &WorldControlChannel,
    ctl_tx: &mpsc::SyncSender<(UnixStream, SimWorldRequest)>,
) -> Result<()> {
    let deadline = Instant::now() + WORLD_INLINE_DEADLINE;
    stream.set_read_timeout(Some(WORLD_INLINE_DEADLINE))?;
    stream.set_write_timeout(Some(WORLD_INLINE_DEADLINE))?;
    let mut reader = BufReader::new(stream).take((MAX_WORLD_REQUEST_BYTES + 1) as u64);
    let mut line = String::new();
    let n = reader.read_line(&mut line)?;
    let stream = reader.into_inner().into_inner();
    if n == 0 {
        return Ok(());
    }
    let rem_budget = || deadline.saturating_duration_since(Instant::now());
    let send_err = |stream, code| {
        let rem = rem_budget();
        if !rem.is_zero() {
            let _ = write_world_response_timeout(stream, &SimWorldResponse::err(code), rem);
        }
    };
    if line.len() > MAX_WORLD_REQUEST_BYTES {
        send_err(stream, "RequestTooLarge");
        return Ok(());
    }
    match serde_json::from_str::<SimWorldRequest>(line.trim()) {
        Ok(req) if req.is_blocking_engine_op() => {
            if let Err(
                mpsc::TrySendError::Full((stream, _))
                | mpsc::TrySendError::Disconnected((stream, _)),
            ) = ctl_tx.try_send((stream, req))
            {
                send_err(stream, "ServerBusy");
            }
            Ok(())
        }
        Ok(req) => {
            let resp = dispatch_world_request(world, req, ctl);
            let rem = rem_budget();
            if rem.is_zero() {
                return Ok(());
            }
            write_world_response_timeout(stream, &resp, rem)
        }
        Err(_) => {
            send_err(stream, "InvalidJson");
            Ok(())
        }
    }
}
