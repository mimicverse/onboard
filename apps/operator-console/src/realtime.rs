// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use std::{
    collections::BTreeMap,
    fs::{self, File, OpenOptions},
    io::{self, Read, Write},
    num::NonZeroUsize,
    os::{
        fd::AsRawFd,
        unix::fs::{MetadataExt, OpenOptionsExt},
    },
    path::{Path, PathBuf},
    sync::{Arc, Condvar, Mutex},
    time::{Duration, Instant},
};

use anyhow::{Context, Result, anyhow, ensure};
use bytes::Bytes;
use futures_util::{SinkExt, StreamExt};
use onboard_realtime_wire::{
    ActiveRun, BodyObservation, CapabilityContext, ConversationContext, FRAME_CLIENT_JSON,
    FRAME_CLIENT_PCM16, FRAME_LIMIT, FRAME_SERVER_JSON, FRAME_SERVER_PCM16, HardwareCapabilities,
    IMAGE_LIMIT, Motion, STREAM_MAX_FRAME_BYTES, STREAM_VERSION, SelectedMotion, SkillDescription,
    SkillOperation, StreamClientFrame, StreamFrameDecoder, StreamServerEvent, Ticket,
    ToolOutcomeStatus, ToolResultData, ToolResultPayload, encode_stream_header,
};
use onboard_task_query::ORIGINAL_ID_LIMIT;
use prost::Message;
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use tokio::io::{AsyncRead, AsyncReadExt, AsyncWrite, AsyncWriteExt};
use tokio_tungstenite::{WebSocketStream, tungstenite::Message as WsMessage};

use crate::motion_session::Owner;

pub(super) struct Config<'a> {
    pub relay: &'a Path,
    pub relay_uid: u32,
    pub history: Option<RequestHistory<'a>>,
}

pub(super) struct RequestHistory<'a> {
    pub directory: &'a Path,
    pub capacity: NonZeroUsize,
    pub retention: Duration,
}

pub(super) struct RelayClient {
    relay: PathBuf,
    relay_uid: u32,
}

impl RelayClient {
    pub fn new(config: &Config<'_>) -> Self {
        Self {
            relay: config.relay.into(),
            relay_uid: config.relay_uid,
        }
    }

    pub fn relay_socket(&self) -> &Path {
        &self.relay
    }

    pub fn relay_uid(&self) -> u32 {
        self.relay_uid
    }
}

struct StreamTicket {
    created: Instant,
    selection: SelectedMotion,
    open_epoch: Option<u64>,
}

pub(super) struct SkillCommands {
    skills: BTreeMap<String, VoiceSkill>,
    catalog_sha256: String,
    pub(super) voice_revision: String,
    directory: PathBuf,
    directory_lock: File,
    capacity: NonZeroUsize,
    retention: Duration,
    clock: Clock,
    active_tickets: Mutex<BTreeMap<String, StreamTicket>>,
}

struct VoiceSkill {
    description: SkillDescription,
    // Encoded JSON object member including the key, its quotes and the colon.
    member_bytes: usize,
}

impl VoiceSkill {
    fn new(id: &str, description: SkillDescription) -> Result<Self> {
        let member_bytes =
            serde_json::to_vec(id)?.len() + 1 + serde_json::to_vec(&description)?.len();
        Ok(Self {
            description,
            member_bytes,
        })
    }

    fn protective_controls(&self, id: &str) -> Result<Self> {
        let description = &self.description;
        Self::new(
            id,
            SkillDescription {
                name: description.name.clone(),
                kind: description.kind.clone(),
                method_version: description.method_version.clone(),
                operations: description
                    .operations
                    .iter()
                    .copied()
                    .filter(|op| {
                        matches!(
                            op,
                            SkillOperation::Stop | SkillOperation::Cancel | SkillOperation::Status
                        )
                    })
                    .collect(),
                warning: description.warning.clone(),
                contract: None,
            },
        )
    }

    fn include(&self, id: &str, context: &mut CapabilityContext, room: &mut usize) -> bool {
        let size = self.member_bytes + usize::from(!context.skills.is_empty());
        if size > *room || context.skills.len() == onboard_realtime_wire::TURN_SKILL_LIMIT {
            return false;
        }
        context.skills.insert(id.into(), self.description.clone());
        *room -= size;
        true
    }
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct Turn {
    pub turn: Ticket,
    #[serde(default)]
    pub recovery_only: bool,
}

struct Clock {
    domain: [u8; 44],
    started: Instant,
}

impl Clock {
    fn open() -> Result<Self> {
        let mut domain = [0; 44];
        let boot = fs::read_to_string("/proc/sys/kernel/random/boot_id")?;
        ensure!(boot.trim().len() == 36, "Kernel boot ID is unavailable");
        domain[..36].copy_from_slice(boot.trim().as_bytes());
        domain[36..].copy_from_slice(&fs::metadata("/proc/self/ns/time")?.ino().to_be_bytes());
        Ok(Self {
            domain,
            started: Instant::now(),
        })
    }

    fn now() -> io::Result<u64> {
        let mut now = libc::timespec {
            tv_sec: 0,
            tv_nsec: 0,
        };
        // SAFETY: The pointer refers to writable storage for one timespec.
        if unsafe { libc::clock_gettime(libc::CLOCK_BOOTTIME, &mut now) } == -1 {
            return Err(io::Error::last_os_error());
        }
        Ok(Duration::new(now.tv_sec as u64, now.tv_nsec as u32).as_millis() as u64)
    }

    fn write(&self, file: &mut File) -> Result<()> {
        file.write_all(&self.domain)?;
        file.write_all(&Self::now()?.to_be_bytes())?;
        Ok(())
    }

    fn age(&self, file: &mut File) -> Result<Duration> {
        let mut domain = [0; 44];
        let mut created = [0; 8];
        file.read_exact(&mut domain)?;
        file.read_exact(&mut created)?;
        let now = Self::now()?;
        // Allow a full retention period in the new clock domain before reclaiming
        // entries from a prior boot or time namespace.
        Ok(if domain == self.domain {
            Duration::from_millis(now.saturating_sub(u64::from_be_bytes(created)))
        } else {
            self.started.elapsed()
        })
    }
}

impl SkillCommands {
    pub fn open(
        config: RequestHistory<'_>,
        skills: BTreeMap<String, SkillDescription>,
        catalog_sha256: &str,
    ) -> Result<Self> {
        let metadata = fs::symlink_metadata(config.directory)?;
        // SAFETY: geteuid has no arguments or writable memory.
        let uid = unsafe { libc::geteuid() };
        ensure!(
            metadata.is_dir() && metadata.mode() & 0o077 == 0 && metadata.uid() == uid,
            "Realtime request directory must be private and owned by the Console"
        );
        let directory_lock = File::open(config.directory)?;
        loop {
            // SAFETY: flock borrows the live directory descriptor without taking its ownership.
            if unsafe { libc::flock(directory_lock.as_raw_fd(), libc::LOCK_EX | libc::LOCK_NB) }
                == 0
            {
                break;
            }
            let error = io::Error::last_os_error();
            if error.kind() != io::ErrorKind::Interrupted {
                return Err(error).context("Acquire Realtime request directory");
            }
        }
        for entry in fs::read_dir(config.directory)? {
            let entry = entry?;
            if let Some(number) = entry
                .file_name()
                .to_str()
                .and_then(|name| name.strip_prefix('.'))
                .and_then(|name| name.strip_suffix(".pending"))
                && Ticket::try_from(number.to_owned()).is_ok()
            {
                fs::remove_file(entry.path())?;
            }
        }
        directory_lock.sync_all()?;
        let mut digest = Sha256::new();
        digest.update(catalog_sha256.as_bytes());
        digest.update(serde_json::to_vec(&skills)?);
        Ok(Self {
            voice_revision: format!("v{:x}", digest.finalize()),
            skills: skills
                .into_iter()
                .map(|(id, description)| {
                    let skill = VoiceSkill::new(&id, description)?;
                    Ok((id, skill))
                })
                .collect::<Result<_>>()?,
            catalog_sha256: catalog_sha256.into(),
            directory: config.directory.into(),
            directory_lock,
            capacity: config.capacity,
            retention: config.retention,
            clock: Clock::open()?,
            active_tickets: Mutex::new(BTreeMap::new()),
        })
    }

    pub fn retained(&self, turn: &Turn) -> Result<Option<Vec<u8>>> {
        let mut file = match File::open(self.path(&turn.turn)) {
            Ok(file) => file,
            Err(error) if error.kind() == io::ErrorKind::NotFound => return Ok(None),
            Err(error) => return Err(error.into()),
        };
        self.clock.age(&mut file)?;
        let mut bytes = Vec::new();
        file.take(ORIGINAL_ID_LIMIT as u64 + 1)
            .read_to_end(&mut bytes)?;
        ensure!(
            !bytes.is_empty() && bytes.len() <= ORIGINAL_ID_LIMIT,
            "Invalid retained request"
        );
        // A previous caller may have lost the reply after publishing the entry.
        self.directory_lock.sync_all()?;
        Ok(Some(bytes))
    }

    pub fn has_capacity(&self, _deadline: Instant) -> Result<bool> {
        let mut tickets = self
            .active_tickets
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner());
        tickets.retain(|_, entry| entry.created.elapsed() < self.retention);

        let mut retained = 0;
        let mut expired = Vec::new();
        for entry in fs::read_dir(&self.directory)? {
            let path = entry?.path();
            if path.extension().and_then(|value| value.to_str()) != Some("request") {
                continue;
            }
            retained += 1;
            if self.clock.age(&mut File::open(&path)?)? >= self.retention
                && let Some(ticket) = path.file_stem().and_then(|value| value.to_str())
                && !tickets.contains_key(ticket)
            {
                expired.push(path);
            }
        }
        drop(tickets);
        for path in expired {
            if retained < self.capacity.get() {
                break;
            }
            fs::remove_file(path)?;
            self.directory_lock.sync_all()?;
            retained -= 1;
        }
        Ok(retained < self.capacity.get())
    }

    pub(super) fn voice_catalog_sha256(&self) -> &str {
        self.voice_revision
            .strip_prefix('v')
            .unwrap_or(&self.voice_revision)
    }

    fn matches_selection(&self, selection: &SelectedMotion) -> bool {
        (selection.catalog_sha256.as_deref() == Some(self.voice_catalog_sha256())
            || matches!(selection.motion, Motion::Cancel))
            && match &selection.motion {
                Motion::Start { skill_id } => self.skills.get(skill_id).is_some_and(|skill| {
                    skill
                        .description
                        .operations
                        .contains(&SkillOperation::Start)
                }),
                Motion::SetVelocity { .. } | Motion::Stop | Motion::Status | Motion::Cancel => {
                    selection.run_request_sha256.is_some()
                }
                _ => false,
            }
    }

    /// Mint a one-session ticket bound to a `SelectedMotion` received directly over the
    /// UID-authenticated `ONBRTS01` Unix socket from `onboard-realtime-relay`, pinned to
    /// the E-Stop open epoch active when the command was dispatched.
    pub(super) fn register_stream_selection(
        &self,
        selection: SelectedMotion,
        open_epoch: Option<u64>,
    ) -> Result<Ticket> {
        ensure!(
            self.matches_selection(&selection),
            "Voice skill selection does not match the authorized catalog or active run"
        );
        let requires_open_epoch = !matches!(selection.motion, Motion::Cancel | Motion::Status);
        ensure!(
            !requires_open_epoch || open_epoch.is_some(),
            "Motion-admitting voice ticket requires an open E-Stop epoch"
        );
        let mut bytes = [0u8; 16];
        getrandom::fill(&mut bytes).map_err(|error| anyhow!("Mint voice ticket: {error}"))?;
        let hex = onboard_operator_client::hex_lower(&bytes);
        let ticket = Ticket::try_from(hex.clone()).map_err(|error| anyhow!("{error}"))?;
        let mut tickets = self
            .active_tickets
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner());
        tickets.retain(|_, entry| entry.created.elapsed() < self.retention);
        ensure!(
            tickets.len() < self.capacity.get().max(32),
            "Active voice ticket table is full"
        );
        tickets.insert(
            hex,
            StreamTicket {
                created: Instant::now(),
                selection,
                open_epoch,
            },
        );
        Ok(ticket)
    }

    pub(super) fn retire_stream_ticket(&self, ticket: &Ticket) {
        self.active_tickets
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
            .remove(ticket.as_str());
    }

    pub fn verify_open_epoch(&self, turn: &Turn, expected_open_epoch: u64) -> bool {
        let mut tickets = self
            .active_tickets
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner());
        tickets.retain(|_, entry| entry.created.elapsed() < self.retention);
        tickets
            .get(turn.turn.as_str())
            .is_some_and(|entry| entry.open_epoch == Some(expected_open_epoch))
    }

    pub fn resolve(
        &self,
        turn: &Turn,
        expected_open_epoch: Option<u64>,
        _deadline: Instant,
    ) -> Result<Option<SelectedMotion>> {
        let mut tickets = self
            .active_tickets
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner());
        tickets.retain(|_, entry| entry.created.elapsed() < self.retention);
        let Some(entry) = tickets.get(turn.turn.as_str()) else {
            return Ok(None);
        };
        let epoch_ok = match expected_open_epoch {
            Some(epoch) => entry.open_epoch == Some(epoch),
            None => matches!(entry.selection.motion, Motion::Cancel | Motion::Status),
        };
        Ok((self.matches_selection(&entry.selection) && epoch_ok).then(|| entry.selection.clone()))
    }

    pub fn retain(&self, turn: &Turn, bytes: &[u8]) -> Result<()> {
        ensure!(
            bytes.len() <= ORIGINAL_ID_LIMIT,
            "Prepared Realtime request exceeds its limit"
        );
        let pending = self
            .directory
            .join(format!(".{}.pending", turn.turn.as_str()));
        let mut file = OpenOptions::new()
            .write(true)
            .create_new(true)
            .mode(0o600)
            .open(&pending)?;
        let result = (|| -> Result<()> {
            self.clock.write(&mut file)?;
            file.write_all(bytes)?;
            file.sync_all()?;
            fs::hard_link(&pending, self.path(&turn.turn))?;
            self.directory_lock.sync_all()?;
            Ok(())
        })();
        let cleanup = fs::remove_file(pending);
        result?;
        cleanup?;
        Ok(())
    }

    fn path(&self, ticket: &Ticket) -> PathBuf {
        self.directory.join(format!("{}.request", ticket.as_str()))
    }
}

#[derive(Default)]
struct VoiceSessionGateState {
    closed: bool,
    in_flight: usize,
}

/// Per-session lifecycle gate owning every direct hardware tool worker spawned by a Voice
/// WebSocket session. Closing the gate permanently revokes new hardware acquisition/submission
/// and blocks session cleanup until every in-flight worker has drained.
pub(super) struct VoiceSessionGate {
    state: Mutex<VoiceSessionGateState>,
    drained: Condvar,
}

pub(super) struct VoiceSessionGuard {
    gate: Arc<VoiceSessionGate>,
}

impl Drop for VoiceSessionGuard {
    fn drop(&mut self) {
        let mut state = self
            .gate
            .state
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner());
        state.in_flight = state.in_flight.saturating_sub(1);
        if state.in_flight == 0 {
            self.gate.drained.notify_all();
        }
    }
}

impl VoiceSessionGate {
    pub(super) fn new() -> Self {
        Self {
            state: Mutex::new(VoiceSessionGateState::default()),
            drained: Condvar::new(),
        }
    }

    pub(super) fn try_enter(self: &Arc<Self>) -> Option<VoiceSessionGuard> {
        let mut state = self
            .state
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner());
        if state.closed {
            return None;
        }
        state.in_flight = state.in_flight.saturating_add(1);
        Some(VoiceSessionGuard {
            gate: Arc::clone(self),
        })
    }

    pub(super) fn is_open(&self) -> bool {
        !self
            .state
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
            .closed
    }

    pub(super) fn close_and_wait_drained(&self) {
        let mut state = self
            .state
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner());
        state.closed = true;
        while state.in_flight > 0 {
            state = self
                .drained
                .wait(state)
                .unwrap_or_else(|poisoned| poisoned.into_inner());
        }
    }
}

pub(super) enum DirectToolOutcome {
    Result(ToolResultPayload),
    Snapshot(String),
}

pub(super) type WsToolExecutor =
    Arc<dyn Fn(&Motion, &VoiceSessionGate, Option<u64>) -> DirectToolOutcome + Send + Sync>;
pub(super) type WsCloseHook = Arc<dyn Fn() + Send + Sync>;

pub(super) struct WsBridgeContext {
    pub relay_socket: PathBuf,
    pub relay_uid: u32,
    pub io_timeout: Duration,
    pub commands: Option<Arc<SkillCommands>>,
    pub owner: Option<Owner>,
    pub emergency_stop: crate::control::EmergencyStop,
    pub hardware: HardwareCapabilities,
    pub tool_executor: WsToolExecutor,
    pub on_close: WsCloseHook,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct BrowserContextPayload {
    #[serde(default)]
    start_available: bool,
    #[serde(default)]
    camera_sharing: bool,
    #[serde(default)]
    catalog_sha256: Option<String>,
    #[serde(default)]
    motion_session: Option<String>,
    #[serde(default)]
    run: Option<ActiveRun>,
    #[serde(default)]
    run_original: Option<Vec<u8>>,
    #[serde(default)]
    body: Option<BodyObservation>,
    #[serde(default)]
    previous: Option<ConversationContext>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct BrowserSkillToolResult {
    ok: bool,
    status: ToolOutcomeStatus,
    #[serde(rename = "message")]
    _message: String,
    #[serde(default)]
    active_run: Option<ActiveRun>,
}

#[derive(Deserialize)]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
enum BrowserWsFrame {
    Open {
        context: Box<BrowserContextPayload>,
        #[serde(default)]
        voice: Option<String>,
    },
    UpdateContext {
        #[serde(default)]
        revision: u32,
        context: Box<BrowserContextPayload>,
    },
    TextTurn {
        text: String,
    },
    Image {
        jpeg: Option<String>,
    },
    BargeIn,
    ToolResult {
        call_id: String,
        result: BrowserSkillToolResult,
    },
    Close,
}

fn fit_capability_context(
    context: &mut CapabilityContext,
    commands: Option<&SkillCommands>,
    start_available: bool,
    body: Option<BodyObservation>,
    previous: Option<ConversationContext>,
) -> Result<()> {
    let mut room = FRAME_LIMIT
        .checked_sub(serde_json::to_vec(context)?.len() + 128)
        .context(
            "The required voice context exceeds the stream limit. Use the Skill panel for this run.",
        )?;
    if let Some(commands) = commands {
        if let Some(active) = context.run.as_ref().map(|run| run.skill_id.clone()) {
            let skill = commands
                .skills
                .get(&active)
                .context("Missing authorized active voice skill")?;
            ensure!(
                skill.include(&active, context, &mut room)
                    || skill
                        .protective_controls(&active)?
                        .include(&active, context, &mut room),
                "The active skill warning and controls exceed the voice limit. Use the Skill panel for this run."
            );
        }
        // A large selection cannot displace the active run or smaller candidates.
        for (id, skill) in &commands.skills {
            if context.skills.len() == onboard_realtime_wire::TURN_SKILL_LIMIT {
                break;
            }
            if !context.skills.contains_key(id)
                && skill
                    .description
                    .operations
                    .contains(&SkillOperation::Start)
            {
                skill.include(id, context, &mut room);
            }
        }
        context.start_available = start_available && !context.skills.is_empty();
    }
    context.body = fit_optional(body, &mut room)?;
    context.previous = fit_optional(previous, &mut room)?;
    Ok(())
}

fn fit_optional<T: Serialize>(value: Option<T>, room: &mut usize) -> Result<Option<T>> {
    if let Some(value) = value {
        let size = serde_json::to_vec(&value)?
            .len()
            .saturating_sub(b"null".len());
        if size <= *room {
            *room -= size;
            return Ok(Some(value));
        }
    }
    Ok(None)
}

fn build_trusted_ws_context(
    payload: BrowserContextPayload,
    ctx: &WsBridgeContext,
) -> Result<Box<CapabilityContext>> {
    let commands = ctx.commands.as_deref().filter(|commands| {
        payload.catalog_sha256.as_deref() == Some(commands.catalog_sha256.as_str())
    });
    let active = ctx
        .owner
        .as_ref()
        .and_then(|owner| owner.authorize(payload.motion_session.as_deref(), false));
    let start_available = payload.start_available && payload.run.is_none() && active.is_none();
    let run = payload.run.filter(|run| {
        commands.is_some_and(|commands| commands.skills.contains_key(&run.skill_id))
            && active.as_ref().is_some_and(|(id, skill)| {
                skill == &run.skill_id && payload.run_original.as_ref() == Some(&id.encode_to_vec())
            })
    });
    let run_request_sha256 = run
        .as_ref()
        .and(active)
        .map(|(id, _)| format!("{:x}", Sha256::digest(id.encode_to_vec())));
    let mut hardware = ctx.hardware.clone();
    hardware.camera_input = ctx.hardware.camera_input && payload.camera_sharing;
    hardware.camera = ctx.hardware.camera && payload.camera_sharing;
    let mut context = Box::new(CapabilityContext {
        catalog_sha256: commands.map(|commands| commands.voice_catalog_sha256().to_owned()),
        run_request_sha256,
        skills: BTreeMap::new(),
        start_available: false,
        run,
        body: None,
        previous: None,
        hardware: Some(hardware),
    });
    fit_capability_context(
        &mut context,
        commands,
        start_available,
        payload.body,
        payload.previous,
    )?;
    Ok(context)
}

pub(super) async fn serve_ws<S>(mut ws: WebSocketStream<S>, ctx: WsBridgeContext)
where
    S: AsyncRead + AsyncWrite + Unpin,
{
    let gate = Arc::new(VoiceSessionGate::new());
    let mut pending_skill_calls: BTreeMap<String, Ticket> = BTreeMap::new();
    let outcome = run_ws_bridge(&mut ws, &ctx, &gate, &mut pending_skill_calls).await;
    if let Some(commands) = ctx.commands.as_deref() {
        for ticket in pending_skill_calls.values() {
            commands.retire_stream_ticket(ticket);
        }
    }
    let cleanup = Arc::clone(&ctx.on_close);
    let _ = tokio::task::spawn_blocking(move || {
        gate.close_and_wait_drained();
        (cleanup)();
    })
    .await;
    let _ = outcome;
}

async fn run_ws_bridge<S>(
    ws: &mut WebSocketStream<S>,
    ctx: &WsBridgeContext,
    gate: &Arc<VoiceSessionGate>,
    pending_skill_calls: &mut BTreeMap<String, Ticket>,
) -> Result<()>
where
    S: AsyncRead + AsyncWrite + Unpin,
{
    let Ok(mut relay) = tokio::net::UnixStream::connect(&ctx.relay_socket).await else {
        let _ = send_ws_event(
            ws,
            &StreamServerEvent::Error {
                message: "Realtime relay is unavailable.".into(),
            },
        )
        .await;
        return Ok(());
    };
    if !relay
        .peer_cred()
        .is_ok_and(|peer| peer.uid() == ctx.relay_uid)
    {
        let _ = send_ws_event(
            ws,
            &StreamServerEvent::Error {
                message: "Realtime relay peer UID mismatch.".into(),
            },
        )
        .await;
        return Ok(());
    }
    if tokio::time::timeout(ctx.io_timeout, relay.write_all(STREAM_VERSION))
        .await
        .is_err()
    {
        return Ok(());
    }
    let mut opened = false;
    let mut camera_sharing_enabled = false;
    let mut camera_sharing_gen: u64 = 0;
    let mut last_trusted_context: Option<(u32, CapabilityContext)> = None;
    let mut pending_snapshots: BTreeMap<String, (String, usize, u64)> = BTreeMap::new();
    let (tool_done_tx, mut tool_done_rx) =
        tokio::sync::mpsc::unbounded_channel::<(String, String, Option<u64>, DirectToolOutcome)>();
    let mut relay_decoder = StreamFrameDecoder::new();
    let mut relay_chunk = [0u8; 8192];
    'bridge: loop {
        tokio::select! {
            biased;
            // Poll browser frames FIRST so camera revocation, barge-in, and close always take
            // precedence over queued snapshot completions or relay reads.
            ws_msg = ws.next() => {
                let Some(Ok(msg)) = ws_msg else {
                    break;
                };
                match msg {
                    WsMessage::Binary(pcm) => {
                        if opened
                            && !pcm.is_empty()
                            && pcm.len() <= STREAM_MAX_FRAME_BYTES
                            && write_relay_frame(&mut relay, FRAME_CLIENT_PCM16, &pcm, ctx.io_timeout).await.is_err()
                        {
                            break;
                        }
                    }
                    WsMessage::Text(text) => {
                        let Ok(frame) = serde_json::from_str::<BrowserWsFrame>(text.as_str()) else {
                            let _ = send_ws_event(ws, &StreamServerEvent::Error {
                                message: "Invalid Realtime stream client frame.".into(),
                            }).await;
                            continue;
                        };
                        let relay_frame = match frame {
                            BrowserWsFrame::Open { context, voice } => {
                                match build_trusted_ws_context(*context, ctx) {
                                    Ok(trusted) => {
                                        let next_cam = trusted
                                            .hardware
                                            .as_ref()
                                            .is_some_and(|h| h.camera_input);
                                        opened = true;
                                        if !next_cam && camera_sharing_enabled {
                                            camera_sharing_gen = camera_sharing_gen.wrapping_add(1);
                                            if !reject_pending_snapshots(
                                                ws,
                                                &mut relay,
                                                &mut pending_snapshots,
                                                ctx.io_timeout,
                                            )
                                            .await
                                            {
                                                break 'bridge;
                                            }
                                        }
                                        camera_sharing_enabled = next_cam;
                                        last_trusted_context = Some((0, (*trusted).clone()));
                                        StreamClientFrame::Open {
                                            context: trusted,
                                            voice,
                                            camera_gen: camera_sharing_gen,
                                        }
                                    }
                                    Err(error) => {
                                        let _ = send_ws_event(ws, &StreamServerEvent::Error {
                                            message: error.to_string(),
                                        }).await;
                                        continue;
                                    }
                                }
                            }
                            BrowserWsFrame::UpdateContext { revision, context } => {
                                if !opened {
                                    continue;
                                }
                                match build_trusted_ws_context(*context, ctx) {
                                    Ok(trusted) => {
                                        let next_cam = trusted
                                            .hardware
                                            .as_ref()
                                            .is_some_and(|h| h.camera_input);
                                        if camera_sharing_enabled && !next_cam {
                                            camera_sharing_gen = camera_sharing_gen.wrapping_add(1);
                                            if !reject_pending_snapshots(
                                                ws,
                                                &mut relay,
                                                &mut pending_snapshots,
                                                ctx.io_timeout,
                                            )
                                            .await
                                                || !write_relay_json(
                                                    &mut relay,
                                                    &StreamClientFrame::Image {
                                                        jpeg: None,
                                                        camera_gen: camera_sharing_gen,
                                                    },
                                                    ctx.io_timeout,
                                                )
                                                .await
                                            {
                                                break 'bridge;
                                            }
                                        }
                                        camera_sharing_enabled = next_cam;
                                        last_trusted_context = Some((revision, (*trusted).clone()));
                                        StreamClientFrame::UpdateContext {
                                            revision,
                                            context: trusted,
                                            camera_gen: camera_sharing_gen,
                                        }
                                    }
                                    Err(error) => {
                                        let _ = send_ws_event(ws, &StreamServerEvent::Error {
                                            message: error.to_string(),
                                        }).await;
                                        continue;
                                    }
                                }
                            }
                            BrowserWsFrame::TextTurn { text } => {
                                if !opened {
                                    continue;
                                }
                                StreamClientFrame::TextTurn { text }
                            }
                            BrowserWsFrame::Image { jpeg } => {
                                if !opened {
                                    continue;
                                }
                                if jpeg.is_none() {
                                    let was_enabled = camera_sharing_enabled;
                                    if was_enabled {
                                        camera_sharing_gen = camera_sharing_gen.wrapping_add(1);
                                    }
                                    camera_sharing_enabled = false;
                                    if !reject_pending_snapshots(
                                        ws,
                                        &mut relay,
                                        &mut pending_snapshots,
                                        ctx.io_timeout,
                                    )
                                    .await
                                        || !write_relay_json(
                                            &mut relay,
                                            &StreamClientFrame::Image {
                                                jpeg: None,
                                                camera_gen: camera_sharing_gen,
                                            },
                                            ctx.io_timeout,
                                        )
                                        .await
                                    {
                                        break 'bridge;
                                    }
                                    // Notify Relay immediately so camera tools and input are withdrawn
                                    // even if the client sent Image(None) without UpdateContext.
                                    if was_enabled
                                        && let Some((rev, ref mut cached)) = last_trusted_context
                                    {
                                        if let Some(hw) = cached.hardware.as_mut() {
                                            hw.camera = false;
                                            hw.camera_input = false;
                                        }
                                        if !write_relay_json(
                                            &mut relay,
                                            &StreamClientFrame::UpdateContext {
                                                revision: rev,
                                                context: Box::new(cached.clone()),
                                                camera_gen: camera_sharing_gen,
                                            },
                                            ctx.io_timeout,
                                        )
                                        .await
                                        {
                                            break 'bridge;
                                        }
                                    }
                                    continue;
                                } else if !camera_sharing_enabled {
                                    // Drop unauthorized image frames while camera sharing is off.
                                    continue;
                                } else if jpeg.as_ref().is_some_and(|img| img.len() > IMAGE_LIMIT) {
                                    continue;
                                } else {
                                    StreamClientFrame::Image {
                                        jpeg,
                                        camera_gen: camera_sharing_gen,
                                    }
                                }
                            }
                            BrowserWsFrame::BargeIn => {
                                if !opened {
                                    continue;
                                }
                                StreamClientFrame::BargeIn
                            }
                            BrowserWsFrame::ToolResult { call_id, result } => {
                                if !opened {
                                    continue;
                                }
                                let Some(ticket) = pending_skill_calls.remove(&call_id) else {
                                    continue;
                                };
                                if let Some(commands) = ctx.commands.as_deref() {
                                    commands.retire_stream_ticket(&ticket);
                                }
                                let payload = ToolResultPayload::with_data(
                                    result.ok,
                                    result.status,
                                    safe_skill_tool_message(result.ok, result.status),
                                    ToolResultData::Skill {
                                        active_run: result.active_run,
                                    },
                                );
                                StreamClientFrame::ToolResult {
                                    call_id,
                                    result: payload,
                                }
                            }
                            BrowserWsFrame::Close => {
                                let _ = reject_pending_snapshots(
                                    ws,
                                    &mut relay,
                                    &mut pending_snapshots,
                                    ctx.io_timeout,
                                )
                                .await;
                                let _ = write_relay_json(
                                    &mut relay,
                                    &StreamClientFrame::Close,
                                    ctx.io_timeout,
                                )
                                .await;
                                break;
                            }
                        };
                        if let Ok(bytes) = serde_json::to_vec(&relay_frame)
                            && write_relay_frame(&mut relay, FRAME_CLIENT_JSON, &bytes, ctx.io_timeout).await.is_err()
                        {
                            break;
                        }
                    }
                    WsMessage::Ping(data) => {
                        let _ = ws.send(WsMessage::Pong(data)).await;
                    }
                    WsMessage::Close(_) => {
                        let _ = write_relay_json(
                            &mut relay,
                            &StreamClientFrame::Close,
                            ctx.io_timeout,
                        )
                        .await;
                        break;
                    }
                    _ => {}
                }
            }
            read_res = relay.read(&mut relay_chunk) => {
                let Ok(n) = read_res else {
                    break 'bridge;
                };
                if n == 0 {
                    break 'bridge;
                }
                relay_decoder.push(&relay_chunk[..n]);
                loop {
                    let frame = match relay_decoder.next_frame() {
                        Ok(Some(frame)) => frame,
                        Ok(None) => break,
                        Err(_) => break 'bridge,
                    };
                    let (kind, payload) = frame;
                    match kind {
                        FRAME_SERVER_PCM16 => {
                            if ws.send(WsMessage::Binary(Bytes::from(payload))).await.is_err() {
                                break 'bridge;
                            }
                        }
                        FRAME_SERVER_JSON => {
                            let Ok(event) = serde_json::from_slice::<StreamServerEvent>(&payload) else {
                                continue;
                            };
                            match event {
                                StreamServerEvent::SnapshotAck {
                                    call_id,
                                    status,
                                    ..
                                } => {
                                    let Some((name, jpeg_bytes, expected_gen)) = pending_snapshots.remove(&call_id) else {
                                        continue;
                                    };
                                    let result = if !camera_sharing_enabled || camera_sharing_gen != expected_gen {
                                        ToolResultPayload::simple(
                                            false,
                                            ToolOutcomeStatus::Rejected,
                                            "Camera sharing was turned off before snapshot completed.",
                                        )
                                    } else if status == ToolOutcomeStatus::Dispatched {
                                        ToolResultPayload::with_data(
                                            true,
                                            ToolOutcomeStatus::Dispatched,
                                            "Captured latest camera frame and dispatched it to the Realtime stream.",
                                            ToolResultData::CameraSnapshot { jpeg_bytes },
                                        )
                                    } else {
                                        ToolResultPayload::simple(
                                            false,
                                            status,
                                            safe_snapshot_error_message(status),
                                        )
                                    };
                                    if !emit_tool_result(ws, &mut relay, call_id, name, result, ctx.io_timeout).await {
                                        break 'bridge;
                                    }
                                }
                                StreamServerEvent::ToolCall {
                                    call_id,
                                    name,
                                    motion,
                                    context_revision,
                                    selection,
                                    ..
                                } if motion.is_skill_motion() => {
                                    let required_open_epoch =
                                        if matches!(motion, Motion::Cancel | Motion::Status) {
                                            None
                                        } else {
                                            match ctx.emergency_stop.open_epoch() {
                                                Ok(epoch) => Some(epoch),
                                                Err(_) => {
                                                    let result = ToolResultPayload::simple(
                                                        false,
                                                        ToolOutcomeStatus::EmergencyStopLatched,
                                                        "Emergency stop is latched. Clear E-Stop before starting or controlling motion.",
                                                    );
                                                    if !emit_tool_result(
                                                        ws,
                                                        &mut relay,
                                                        call_id,
                                                        name,
                                                        result,
                                                        ctx.io_timeout,
                                                    )
                                                    .await
                                                    {
                                                        break 'bridge;
                                                    }
                                                    continue;
                                                }
                                            }
                                        };
                                    let authorized = ctx.commands.as_deref().zip(selection).and_then(
                                        |(commands, sel)| {
                                            commands
                                                .register_stream_selection(*sel, required_open_epoch)
                                                .ok()
                                        },
                                    );
                                    if let Some(ticket) = authorized {
                                        #[cfg(test)]
                                        ctx.emergency_stop
                                            .fire_test_hook("voice_skill_before_ws_send");
                                        pending_skill_calls.insert(call_id.clone(), ticket.clone());
                                        let browser_event = StreamServerEvent::ToolCall {
                                            call_id,
                                            name,
                                            motion,
                                            turn: Some(ticket),
                                            context_revision,
                                            selection: None,
                                        };
                                        if send_ws_event(ws, &browser_event).await.is_err() {
                                            break 'bridge;
                                        }
                                    } else {
                                        let result = ToolResultPayload::simple(
                                            false,
                                            ToolOutcomeStatus::Unauthorized,
                                            "Skill command is unavailable in the current context.",
                                        );
                                        if !emit_tool_result(ws, &mut relay, call_id, name, result, ctx.io_timeout).await {
                                            break 'bridge;
                                        }
                                    }
                                }
                                StreamServerEvent::ToolCall {
                                    call_id,
                                    name,
                                    motion,
                                    context_revision,
                                    ..
                                } => {
                                    // Fix the exact open E-Stop epoch BEFORE any async await so a
                                    // Stop -> Clear cycle during browser WS delivery cannot re-admit
                                    // a stale pre-Stop voice tool call under the new open epoch.
                                    let dispatched_open_epoch =
                                        ctx.emergency_stop.open_epoch().ok();
                                    #[cfg(test)]
                                    ctx.emergency_stop.fire_test_hook("voice_tool_before_ws_send");
                                    let browser_call = StreamServerEvent::ToolCall {
                                        call_id: call_id.clone(),
                                        name: name.clone(),
                                        motion: motion.clone(),
                                        turn: None,
                                        context_revision,
                                        selection: None,
                                    };
                                    if send_ws_event(ws, &browser_call).await.is_err() {
                                        break 'bridge;
                                    }
                                    let is_camera = matches!(motion, Motion::CameraSnapshot);
                                    if is_camera && (!camera_sharing_enabled || !ctx.hardware.camera) {
                                        let result = ToolResultPayload::simple(
                                            false,
                                            ToolOutcomeStatus::Rejected,
                                            "Camera sharing is off.",
                                        );
                                        if !emit_tool_result(ws, &mut relay, call_id, name, result, ctx.io_timeout).await {
                                            break 'bridge;
                                        }
                                        continue;
                                    }
                                    let Some(session_guard) = gate.try_enter() else {
                                        break 'bridge;
                                    };
                                    let snap_gen = is_camera.then_some(camera_sharing_gen);
                                    let executor = Arc::clone(&ctx.tool_executor);
                                    let worker_gate = Arc::clone(gate);
                                    let tx = tool_done_tx.clone();
                                    tokio::spawn(async move {
                                        let outcome = match tokio::task::spawn_blocking(move || {
                                            let _guard = session_guard;
                                            (executor)(&motion, &worker_gate, dispatched_open_epoch)
                                        })
                                        .await
                                        {
                                            Ok(res) => res,
                                            Err(_) => DirectToolOutcome::Result(
                                                ToolResultPayload::simple(
                                                    false,
                                                    ToolOutcomeStatus::Failed,
                                                    "Tool worker exited unexpectedly; check robot state.",
                                                ),
                                            ),
                                        };
                                        let _ = tx.send((call_id, name, snap_gen, outcome));
                                    });
                                }
                                other => {
                                    if send_ws_event(ws, &other).await.is_err() {
                                        break 'bridge;
                                    }
                                }
                            }
                        }
                        _ => {}
                    }
                }
            }
            Some((call_id, name, snap_gen, outcome)) = tool_done_rx.recv() => {
                if let Some(expected_gen) = snap_gen {
                    if !camera_sharing_enabled || camera_sharing_gen != expected_gen {
                        let result = ToolResultPayload::simple(
                            false,
                            ToolOutcomeStatus::Rejected,
                            "Camera sharing was turned off before snapshot completed.",
                        );
                        if !emit_tool_result(ws, &mut relay, call_id, name, result, ctx.io_timeout).await {
                            break 'bridge;
                        }
                        continue;
                    }
                    if let DirectToolOutcome::Snapshot(jpeg) = outcome {
                        let jpeg_bytes = jpeg.len();
                        let snap = StreamClientFrame::Snapshot {
                            call_id: call_id.clone(),
                            jpeg,
                            camera_gen: expected_gen,
                        };
                        if !write_relay_json(&mut relay, &snap, ctx.io_timeout).await {
                            let result = ToolResultPayload::simple(
                                false,
                                ToolOutcomeStatus::Failed,
                                "Failed to transmit camera snapshot to relay.",
                            );
                            let _ = send_ws_event(
                                ws,
                                &StreamServerEvent::ToolResult {
                                    call_id,
                                    name,
                                    result,
                                },
                            )
                            .await;
                            break 'bridge;
                        }
                        pending_snapshots.insert(call_id, (name, jpeg_bytes, expected_gen));
                        continue;
                    }
                }
                let result = match outcome {
                    DirectToolOutcome::Result(payload) => payload.sanitized(),
                    DirectToolOutcome::Snapshot(_) => ToolResultPayload::simple(
                        false,
                        ToolOutcomeStatus::Failed,
                        "Unexpected snapshot payload from non-camera tool.",
                    ),
                };
                if !emit_tool_result(ws, &mut relay, call_id, name, result, ctx.io_timeout).await {
                    break 'bridge;
                }
            }
        }
    }
    Ok(())
}

fn safe_snapshot_error_message(status: ToolOutcomeStatus) -> &'static str {
    match status {
        ToolOutcomeStatus::Rejected => "Camera sharing is disabled.",
        ToolOutcomeStatus::Busy => "Camera frame rate limit active; try again shortly.",
        ToolOutcomeStatus::Unavailable => "Camera snapshot is unavailable.",
        _ => "Camera snapshot could not be dispatched to the Realtime stream.",
    }
}

fn safe_skill_tool_message(ok: bool, status: ToolOutcomeStatus) -> &'static str {
    match (ok, status) {
        (true, ToolOutcomeStatus::Completed) => "Skill completed.",
        (true, ToolOutcomeStatus::Adopted) => "Skill command adopted.",
        (true, ToolOutcomeStatus::Dispatched) => "Skill command dispatched.",
        (true, ToolOutcomeStatus::Released) => "Skill cancelled and released.",
        (_, ToolOutcomeStatus::Pending) => "Skill operation is pending confirmation.",
        (_, ToolOutcomeStatus::EmergencyStopLatched) => {
            "Emergency stop is latched. Clear stop first."
        }
        (_, ToolOutcomeStatus::Unauthorized) => {
            "Skill command is unavailable in the current context."
        }
        (_, ToolOutcomeStatus::Busy) => "Another skill operation is in progress.",
        (_, ToolOutcomeStatus::Unavailable) => "Skill runtime is unavailable.",
        (_, ToolOutcomeStatus::Rejected) => "Skill command was rejected.",
        (_, ToolOutcomeStatus::Unknown) => "Skill operation outcome could not be confirmed.",
        _ => "Skill operation failed; check robot state.",
    }
}

async fn emit_tool_result<S>(
    ws: &mut WebSocketStream<S>,
    relay: &mut tokio::net::UnixStream,
    call_id: String,
    name: String,
    result: ToolResultPayload,
    io_timeout: Duration,
) -> bool
where
    S: AsyncRead + AsyncWrite + Unpin,
{
    let _ = send_ws_event(
        ws,
        &StreamServerEvent::ToolResult {
            call_id: call_id.clone(),
            name,
            result: result.clone(),
        },
    )
    .await;
    write_relay_json(
        relay,
        &StreamClientFrame::ToolResult { call_id, result },
        io_timeout,
    )
    .await
}

async fn reject_pending_snapshots<S>(
    ws: &mut WebSocketStream<S>,
    relay: &mut tokio::net::UnixStream,
    pending: &mut BTreeMap<String, (String, usize, u64)>,
    io_timeout: Duration,
) -> bool
where
    S: AsyncRead + AsyncWrite + Unpin,
{
    for (call_id, (name, _, _)) in std::mem::take(pending) {
        let result = ToolResultPayload::simple(
            false,
            ToolOutcomeStatus::Rejected,
            "Camera sharing was turned off before snapshot completed.",
        );
        if !emit_tool_result(ws, relay, call_id, name, result, io_timeout).await {
            return false;
        }
    }
    true
}

async fn write_relay_json(
    stream: &mut tokio::net::UnixStream,
    frame: &StreamClientFrame,
    io_timeout: Duration,
) -> bool {
    let Ok(bytes) = serde_json::to_vec(frame) else {
        return false;
    };
    write_relay_frame(stream, FRAME_CLIENT_JSON, &bytes, io_timeout)
        .await
        .is_ok()
}

async fn send_ws_event<S>(ws: &mut WebSocketStream<S>, event: &StreamServerEvent) -> Result<()>
where
    S: AsyncRead + AsyncWrite + Unpin,
{
    let text = serde_json::to_string(event)?;
    ws.send(WsMessage::Text(text.into())).await?;
    Ok(())
}

async fn write_relay_frame(
    stream: &mut tokio::net::UnixStream,
    kind: u8,
    payload: &[u8],
    io_timeout: Duration,
) -> Result<()> {
    let header = encode_stream_header(kind, payload.len()).context("Client frame exceeds limit")?;
    tokio::time::timeout(io_timeout, async {
        stream.write_all(&header).await?;
        stream.write_all(payload).await?;
        Ok::<(), io::Error>(())
    })
    .await??;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_skills() -> BTreeMap<String, SkillDescription> {
        [(
            "bipedal_walk".to_owned(),
            SkillDescription {
                name: "Bipedal Walk".to_owned(),
                kind: "walk".to_owned(),
                method_version: "1".to_owned(),
                operations: vec![
                    SkillOperation::Start,
                    SkillOperation::SetVelocity,
                    SkillOperation::Stop,
                    SkillOperation::Status,
                    SkillOperation::Cancel,
                ],
                warning: None,
                contract: None,
            },
        )]
        .into()
    }

    #[test]
    fn browser_ws_frame_enforces_strict_schema() {
        let open: BrowserWsFrame = serde_json::from_str(
            r#"{"type":"open","context":{"start_available":true,"catalog_sha256":"abc"}}"#,
        )
        .expect("valid open frame");
        assert!(matches!(open, BrowserWsFrame::Open { .. }));

        let update: BrowserWsFrame = serde_json::from_str(
            r#"{"type":"update_context","revision":4,"context":{"start_available":false}}"#,
        )
        .expect("valid update_context frame");
        assert!(matches!(
            update,
            BrowserWsFrame::UpdateContext { revision: 4, .. }
        ));

        let tool_result: BrowserWsFrame = serde_json::from_str(
            r#"{"type":"tool_result","call_id":"call-1","result":{"ok":true,"status":"completed","message":"Done"}}"#,
        )
        .expect("valid tool_result frame");
        assert!(matches!(tool_result, BrowserWsFrame::ToolResult { .. }));
        // Legacy arbitrary string output and unknown fields inside result must be rejected.
        assert!(
            serde_json::from_str::<BrowserWsFrame>(
                r#"{"type":"tool_result","call_id":"call-1","output":"{\"ok\":true}"}"#,
            )
            .is_err()
        );
        assert!(
            serde_json::from_str::<BrowserWsFrame>(
                r#"{"type":"tool_result","call_id":"call-1","result":{"ok":true,"status":"completed","message":"Done","raw_secret":1}}"#,
            )
            .is_err()
        );

        // Unknown fields on outer enum or nested context must be rejected.
        assert!(
            serde_json::from_str::<BrowserWsFrame>(
                r#"{"type":"open","context":{"start_available":true},"unexpected":1}"#,
            )
            .is_err()
        );
        assert!(
            serde_json::from_str::<BrowserWsFrame>(
                r#"{"type":"open","context":{"start_available":true,"extra":2}}"#,
            )
            .is_err()
        );
    }

    #[test]
    fn stream_ticket_registration_resolution_and_retirement_work_closed_loop() {
        use std::os::unix::fs::PermissionsExt;
        let dir = std::env::temp_dir().join(format!(
            "onboard-console-realtime-test-{}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).expect("temp state dir");
        fs::set_permissions(&dir, fs::Permissions::from_mode(0o700)).expect("private dir mode");
        let commands = SkillCommands::open(
            RequestHistory {
                directory: &dir,
                capacity: NonZeroUsize::new(4).unwrap(),
                retention: Duration::from_secs(60),
            },
            sample_skills(),
            "cat-sha-1",
        )
        .expect("open SkillCommands");

        let selection = SelectedMotion {
            catalog_sha256: Some(commands.voice_catalog_sha256().to_owned()),
            run_request_sha256: None,
            session_id: "sess-1".to_owned(),
            conversation_id: "conv-1".to_owned(),
            response_id: "resp-1".to_owned(),
            item_id: "item-1".to_owned(),
            call_id: "call-1".to_owned(),
            context_revision: 2,
            motion: Motion::Start {
                skill_id: "bipedal_walk".to_owned(),
            },
        };
        // Motion-admitting selection without an open E-Stop epoch is rejected.
        assert!(
            commands
                .register_stream_selection(selection.clone(), None)
                .is_err()
        );

        let ticket = commands
            .register_stream_selection(selection.clone(), Some(7))
            .expect("register stream ticket");
        let turn = Turn {
            turn: ticket.clone(),
            recovery_only: false,
        };
        assert!(commands.verify_open_epoch(&turn, 7));
        assert!(!commands.verify_open_epoch(&turn, 8));
        assert!(
            commands
                .resolve(&turn, Some(8), Instant::now() + Duration::from_secs(1))
                .unwrap()
                .is_none()
        );
        assert!(
            commands
                .resolve(&turn, None, Instant::now() + Duration::from_secs(1))
                .unwrap()
                .is_none()
        );
        let resolved = commands
            .resolve(&turn, Some(7), Instant::now() + Duration::from_secs(1))
            .expect("resolve registered stream ticket")
            .expect("ticket must be present");
        assert_eq!(resolved.call_id, "call-1");
        assert_eq!(resolved.context_revision, 2);

        // Retiring the ticket immediately revokes further resolution.
        commands.retire_stream_ticket(&ticket);
        assert!(
            commands
                .resolve(
                    &Turn {
                        turn: ticket,
                        recovery_only: false,
                    },
                    Some(7),
                    Instant::now() + Duration::from_secs(1),
                )
                .expect("retired ticket resolves cleanly to None")
                .is_none()
        );

        // Mismatched catalog_sha256 is rejected on registration.
        let mut wrong_catalog = selection;
        wrong_catalog.catalog_sha256 = Some("stale-catalog".to_owned());
        assert!(
            commands
                .register_stream_selection(wrong_catalog, Some(7))
                .is_err()
        );

        // build_trusted_ws_context gates skills on matching catalog_sha256.
        let ws_ctx = WsBridgeContext {
            relay_socket: dir.join("unused.sock"),
            relay_uid: 0,
            io_timeout: Duration::from_secs(1),
            commands: Some(Arc::new(commands)),
            owner: None,
            emergency_stop: crate::control::EmergencyStop::default(),
            hardware: HardwareCapabilities {
                emergency_stop: true,
                ..Default::default()
            },
            tool_executor: Arc::new(|_, _, _| {
                DirectToolOutcome::Result(ToolResultPayload::simple(
                    true,
                    ToolOutcomeStatus::Completed,
                    "ok",
                ))
            }),
            on_close: Arc::new(|| {}),
        };
        let matched = build_trusted_ws_context(
            BrowserContextPayload {
                start_available: true,
                camera_sharing: false,
                catalog_sha256: Some("cat-sha-1".to_owned()),
                motion_session: None,
                run: None,
                run_original: None,
                body: None,
                previous: None,
            },
            &ws_ctx,
        )
        .expect("trusted ws context");
        assert!(matched.start_available);
        assert!(matched.skills.contains_key("bipedal_walk"));
        assert_eq!(matched.hardware.as_ref().map(|h| h.camera), Some(false));

        let mut ws_ctx_cam = ws_ctx;
        ws_ctx_cam.hardware.camera = true;
        let cam_off = build_trusted_ws_context(
            BrowserContextPayload {
                start_available: true,
                camera_sharing: false,
                catalog_sha256: Some("cat-sha-1".to_owned()),
                motion_session: None,
                run: None,
                run_original: None,
                body: None,
                previous: None,
            },
            &ws_ctx_cam,
        )
        .expect("camera sharing off");
        assert_eq!(
            cam_off.hardware.as_ref().map(|h| h.camera),
            Some(false),
            "camera_snapshot tool must not be advertised when session camera sharing is off"
        );
        let cam_on = build_trusted_ws_context(
            BrowserContextPayload {
                start_available: true,
                camera_sharing: true,
                catalog_sha256: Some("cat-sha-1".to_owned()),
                motion_session: None,
                run: None,
                run_original: None,
                body: None,
                previous: None,
            },
            &ws_ctx_cam,
        )
        .expect("camera sharing on");
        assert_eq!(cam_on.hardware.as_ref().map(|h| h.camera), Some(true));

        let mismatched = build_trusted_ws_context(
            BrowserContextPayload {
                start_available: true,
                camera_sharing: false,
                catalog_sha256: Some("wrong".to_owned()),
                motion_session: None,
                run: None,
                run_original: None,
                body: None,
                previous: None,
            },
            &ws_ctx_cam,
        )
        .expect("mismatched catalog falls back to conversation-only");
        assert!(!mismatched.start_available);
        assert!(mismatched.skills.is_empty());

        let _ = fs::remove_dir_all(&dir);
    }

    #[tokio::test]
    async fn offline_console_relay_protocol_snapshot_ack_camera_revocation_and_close_drain() {
        use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
        use tokio::net::{TcpListener, TcpStream, UnixListener};

        let dir = std::env::temp_dir().join(format!("onb-rt-int-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        let relay_sock = dir.join("relay.sock");
        let relay_listener = UnixListener::bind(&relay_sock).unwrap();

        // Spawn a real ONBRTS01 mock Relay over Unix socket.
        let relay_task = tokio::spawn(async move {
            let (mut conn, _) = relay_listener.accept().await.unwrap();
            let mut ver = [0u8; 8];
            conn.read_exact(&mut ver).await.unwrap();
            assert_eq!(&ver, STREAM_VERSION);

            async fn read_frame(s: &mut tokio::net::UnixStream) -> (u8, Vec<u8>) {
                let mut hdr = [0u8; 5];
                s.read_exact(&mut hdr).await.unwrap();
                let len = u32::from_be_bytes([hdr[1], hdr[2], hdr[3], hdr[4]]) as usize;
                let mut body = vec![0u8; len];
                s.read_exact(&mut body).await.unwrap();
                (hdr[0], body)
            }
            async fn send_ev(s: &mut tokio::net::UnixStream, ev: &StreamServerEvent) {
                let bytes = serde_json::to_vec(ev).unwrap();
                let mut hdr = [0u8; 5];
                hdr[0] = FRAME_SERVER_JSON;
                hdr[1..5].copy_from_slice(&(bytes.len() as u32).to_be_bytes());
                s.write_all(&hdr).await.unwrap();
                s.write_all(&bytes).await.unwrap();
            }

            // 1. Receive Open with camera_sharing=true.
            let (kind, body) = read_frame(&mut conn).await;
            assert_eq!(kind, FRAME_CLIENT_JSON);
            let open: StreamClientFrame = serde_json::from_slice(&body).unwrap();
            assert!(matches!(
                open,
                StreamClientFrame::Open { ref context, .. }
                    if context.hardware.as_ref().is_some_and(|h| h.camera)
            ));
            send_ev(
                &mut conn,
                &StreamServerEvent::Ready {
                    session_id: "s-1".into(),
                    model: "m-1".into(),
                    voice: "v-1".into(),
                },
            )
            .await;

            // 2. Ask Console for camera_snapshot #1 -> receive Snapshot -> send SnapshotAck(accepted=true) -> receive ToolResult(ok=true).
            send_ev(
                &mut conn,
                &StreamServerEvent::ToolCall {
                    call_id: "snap-1".into(),
                    name: "camera_snapshot".into(),
                    motion: Motion::CameraSnapshot,
                    turn: None,
                    context_revision: 0,
                    selection: None,
                },
            )
            .await;
            let (_, snap1_body) = read_frame(&mut conn).await;
            let snap1: StreamClientFrame = serde_json::from_slice(&snap1_body).unwrap();
            assert!(matches!(
                snap1,
                StreamClientFrame::Snapshot { ref call_id, ref jpeg, .. }
                    if call_id == "snap-1" && !jpeg.is_empty()
            ));
            send_ev(
                &mut conn,
                &StreamServerEvent::SnapshotAck {
                    call_id: "snap-1".into(),
                    status: ToolOutcomeStatus::Dispatched,
                    reason: None,
                },
            )
            .await;
            let (_, res1_body) = read_frame(&mut conn).await;
            let res1: StreamClientFrame = serde_json::from_slice(&res1_body).unwrap();
            assert!(matches!(
                res1,
                StreamClientFrame::ToolResult { ref call_id, ref result }
                    if call_id == "snap-1" && result.ok && result.status == ToolOutcomeStatus::Dispatched
            ));

            // 3. Ask Console for camera_snapshot #2 -> receive Snapshot -> send SnapshotAck(Busy) -> receive ToolResult(ok=false, Busy).
            send_ev(
                &mut conn,
                &StreamServerEvent::ToolCall {
                    call_id: "snap-2".into(),
                    name: "camera_snapshot".into(),
                    motion: Motion::CameraSnapshot,
                    turn: None,
                    context_revision: 0,
                    selection: None,
                },
            )
            .await;
            let (_, snap2_body) = read_frame(&mut conn).await;
            assert!(matches!(
                serde_json::from_slice::<StreamClientFrame>(&snap2_body).unwrap(),
                StreamClientFrame::Snapshot { ref call_id, .. } if call_id == "snap-2"
            ));
            send_ev(
                &mut conn,
                &StreamServerEvent::SnapshotAck {
                    call_id: "snap-2".into(),
                    status: ToolOutcomeStatus::Busy,
                    reason: Some("Camera frame rate limit active; try again shortly.".into()),
                },
            )
            .await;
            let (_, res2_body) = read_frame(&mut conn).await;
            let res2: StreamClientFrame = serde_json::from_slice(&res2_body).unwrap();
            assert!(matches!(
                res2,
                StreamClientFrame::ToolResult { ref call_id, ref result }
                    if call_id == "snap-2" && !result.ok && result.status == ToolOutcomeStatus::Busy
            ));

            // 4. Receive camera revocation (Image(None) + UpdateContext(camera=false)).
            let (_, clr_body) = read_frame(&mut conn).await;
            assert!(matches!(
                serde_json::from_slice::<StreamClientFrame>(&clr_body).unwrap(),
                StreamClientFrame::Image { jpeg: None, .. }
            ));
            let (_, upd_body) = read_frame(&mut conn).await;
            assert!(matches!(
                serde_json::from_slice::<StreamClientFrame>(&upd_body).unwrap(),
                StreamClientFrame::UpdateContext { ref context, .. }
                    if context.hardware.as_ref().is_some_and(|h| !h.camera && !h.camera_input)
            ));

            // 5. Ask for camera_snapshot #3 AFTER revocation -> MUST get ToolResult(rejected) directly without any Snapshot!
            send_ev(
                &mut conn,
                &StreamServerEvent::ToolCall {
                    call_id: "snap-3".into(),
                    name: "camera_snapshot".into(),
                    motion: Motion::CameraSnapshot,
                    turn: None,
                    context_revision: 1,
                    selection: None,
                },
            )
            .await;
            let (_, res3_body) = read_frame(&mut conn).await;
            let res3: StreamClientFrame = serde_json::from_slice(&res3_body).unwrap();
            assert!(matches!(
                res3,
                StreamClientFrame::ToolResult { ref call_id, ref result }
                    if call_id == "snap-3" && !result.ok && result.status == ToolOutcomeStatus::Rejected
            ));

            // 6. Trigger slow MotorJog then client closes WS immediately -> verify close drains before on_close!
            send_ev(
                &mut conn,
                &StreamServerEvent::ToolCall {
                    call_id: "jog-1".into(),
                    name: "motor_jog".into(),
                    motion: Motion::MotorJog {
                        joint: "left_knee_pitch_joint".into(),
                        position_rad: 0.1,
                    },
                    turn: None,
                    context_revision: 1,
                    selection: None,
                },
            )
            .await;
            // Drain until EOF.
            let mut sink = [0u8; 256];
            while conn.read(&mut sink).await.unwrap_or(0) > 0 {}
        });

        // Pair a real WebSocket client <-> serve_ws over loopback TCP.
        let tcp_listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = tcp_listener.local_addr().unwrap();

        let worker_started = Arc::new(AtomicBool::new(false));
        let worker_finished = Arc::new(AtomicBool::new(false));
        let on_close_saw_finished = Arc::new(AtomicBool::new(false));
        let on_close_calls = Arc::new(AtomicUsize::new(0));

        let ws_started = Arc::clone(&worker_started);
        let ws_finished = Arc::clone(&worker_finished);
        let close_check_finished = Arc::clone(&worker_finished);
        let close_recorded = Arc::clone(&on_close_saw_finished);
        let close_counter = Arc::clone(&on_close_calls);

        let uid = fs::metadata(&relay_sock).unwrap().uid();
        let ctx = WsBridgeContext {
            relay_socket: relay_sock.clone(),
            relay_uid: uid,
            io_timeout: Duration::from_secs(2),
            commands: None,
            owner: None,
            emergency_stop: crate::control::EmergencyStop::default(),
            hardware: HardwareCapabilities {
                camera: true,
                camera_input: true,
                motor_jog: true,
                ..Default::default()
            },
            tool_executor: Arc::new(move |motion, _gate, _| {
                match motion {
                Motion::CameraSnapshot => DirectToolOutcome::Snapshot(
                    "/9j/4AAQSkZJRgABAQEASABIAAD/2wBDAP//////////////////////////////////////////////////////////////////////////////////////wgALCAABAAEBAREA/8QAFBABAAAAAAAAAAAAAAAAAAAAAP/aAAgBAQABPxA=".into(),
                ),
                Motion::MotorJog { .. } => {
                    ws_started.store(true, Ordering::SeqCst);
                    std::thread::sleep(Duration::from_millis(80));
                    ws_finished.store(true, Ordering::SeqCst);
                    DirectToolOutcome::Result(ToolResultPayload::simple(
                        true,
                        ToolOutcomeStatus::Adopted,
                        "jog done",
                    ))
                }
                _ => DirectToolOutcome::Result(ToolResultPayload::simple(
                    false,
                    ToolOutcomeStatus::Rejected,
                    "unused",
                )),
            }
            }),
            on_close: Arc::new(move || {
                close_recorded.store(
                    close_check_finished.load(Ordering::SeqCst),
                    Ordering::SeqCst,
                );
                close_counter.fetch_add(1, Ordering::SeqCst);
            }),
        };

        let server_task = tokio::spawn(async move {
            let (stream, _) = tcp_listener.accept().await.unwrap();
            let ws = WebSocketStream::from_raw_socket(
                stream,
                tokio_tungstenite::tungstenite::protocol::Role::Server,
                None,
            )
            .await;
            serve_ws(ws, ctx).await;
        });

        let client_tcp = TcpStream::connect(addr).await.unwrap();
        let mut client_ws = WebSocketStream::from_raw_socket(
            client_tcp,
            tokio_tungstenite::tungstenite::protocol::Role::Client,
            None,
        )
        .await;

        // Send Open with camera_sharing=true.
        client_ws
            .send(WsMessage::Text(
                r#"{"type":"open","context":{"start_available":false,"camera_sharing":true}}"#
                    .into(),
            ))
            .await
            .unwrap();

        async fn next_json(ws: &mut WebSocketStream<TcpStream>) -> StreamServerEvent {
            let Some(Ok(WsMessage::Text(txt))) = ws.next().await else {
                panic!("expected WS text event");
            };
            serde_json::from_str::<StreamServerEvent>(txt.as_str()).unwrap()
        }

        assert!(matches!(
            next_json(&mut client_ws).await,
            StreamServerEvent::Ready { .. }
        ));
        // Snap 1: ToolCall -> ToolResult(ok=true, Dispatched, CameraSnapshot).
        assert!(matches!(
            next_json(&mut client_ws).await,
            StreamServerEvent::ToolCall { ref call_id, .. } if call_id == "snap-1"
        ));
        assert!(matches!(
            next_json(&mut client_ws).await,
            StreamServerEvent::ToolResult { ref call_id, ref result, .. }
                if call_id == "snap-1"
                    && result.ok
                    && result.status == ToolOutcomeStatus::Dispatched
                    && matches!(result.data, Some(ToolResultData::CameraSnapshot { .. }))
        ));
        // Snap 2: ToolCall -> ToolResult(ok=false, Busy).
        assert!(matches!(
            next_json(&mut client_ws).await,
            StreamServerEvent::ToolCall { ref call_id, .. } if call_id == "snap-2"
        ));
        assert!(matches!(
            next_json(&mut client_ws).await,
            StreamServerEvent::ToolResult { ref call_id, ref result, .. }
                if call_id == "snap-2" && !result.ok && result.status == ToolOutcomeStatus::Busy
        ));

        // Malformed legacy/unknown-field tool_result from browser is rejected with Error and never forwarded.
        client_ws
            .send(WsMessage::Text(
                r#"{"type":"tool_result","call_id":"x","output":"raw"}"#.into(),
            ))
            .await
            .unwrap();
        assert!(matches!(
            next_json(&mut client_ws).await,
            StreamServerEvent::Error { .. }
        ));

        // Revoke camera sharing via UpdateContext.
        client_ws
            .send(WsMessage::Text(
                r#"{"type":"update_context","revision":1,"context":{"start_available":false,"camera_sharing":false}}"#
                    .into(),
            ))
            .await
            .unwrap();

        // Snap 3 after revocation: rejected without touching Relay!
        assert!(matches!(
            next_json(&mut client_ws).await,
            StreamServerEvent::ToolCall { ref call_id, .. } if call_id == "snap-3"
        ));
        assert!(matches!(
            next_json(&mut client_ws).await,
            StreamServerEvent::ToolResult { ref call_id, ref result, .. }
                if call_id == "snap-3" && !result.ok && result.status == ToolOutcomeStatus::Rejected
        ));

        // Receive jog-1 ToolCall, wait for worker to start, then immediately close WS!
        assert!(matches!(
            next_json(&mut client_ws).await,
            StreamServerEvent::ToolCall { ref call_id, .. } if call_id == "jog-1"
        ));
        while !worker_started.load(Ordering::SeqCst) {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        client_ws.close(None).await.unwrap();
        drop(client_ws);

        server_task.await.unwrap();
        relay_task.await.unwrap();
        assert_eq!(on_close_calls.load(Ordering::SeqCst), 1);
        assert!(
            on_close_saw_finished.load(Ordering::SeqCst),
            "serve_ws must drain in-flight hardware tool workers before running on_close cleanup"
        );
        let _ = fs::remove_dir_all(&dir);
    }

    #[tokio::test]
    async fn laptop_camera_input_authorized_and_browser_tool_messages_whitelisted() {
        use std::os::unix::fs::MetadataExt;
        use tokio::io::{AsyncReadExt, AsyncWriteExt};
        use tokio::net::{TcpListener, TcpStream, UnixListener};

        let dir =
            std::env::temp_dir().join(format!("onboard-realtime-laptop-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        let relay_sock = dir.join("relay.sock");
        let relay_listener = UnixListener::bind(&relay_sock).unwrap();

        let relay_task = tokio::spawn(async move {
            let (mut conn, _) = relay_listener.accept().await.unwrap();
            let mut magic = [0u8; 8];
            conn.read_exact(&mut magic).await.unwrap();
            assert_eq!(&magic, STREAM_VERSION);

            async fn read_frame(s: &mut tokio::net::UnixStream) -> (u8, Vec<u8>) {
                let mut hdr = [0u8; 5];
                s.read_exact(&mut hdr).await.unwrap();
                let len = u32::from_be_bytes([hdr[1], hdr[2], hdr[3], hdr[4]]) as usize;
                let mut body = vec![0u8; len];
                s.read_exact(&mut body).await.unwrap();
                (hdr[0], body)
            }

            // 1. Open with local laptop camera only (camera=false, camera_input=true).
            let (_, open_body) = read_frame(&mut conn).await;
            let open: StreamClientFrame = serde_json::from_slice(&open_body).unwrap();
            assert!(matches!(
                open,
                StreamClientFrame::Open { ref context, camera_gen: 0, .. }
                    if context.hardware.as_ref().is_some_and(|h| !h.camera && h.camera_input)
            ));
            let ready = serde_json::to_vec(&StreamServerEvent::Ready {
                session_id: "s-laptop".into(),
                model: "m-1".into(),
                voice: "v-1".into(),
            })
            .unwrap();
            let hdr = encode_stream_header(FRAME_SERVER_JSON, ready.len()).unwrap();
            conn.write_all(&hdr).await.unwrap();
            conn.write_all(&ready).await.unwrap();

            // 2. Laptop camera Image frame MUST reach Relay with matching camera_gen=0!
            let (_, img_body) = read_frame(&mut conn).await;
            assert!(matches!(
                serde_json::from_slice::<StreamClientFrame>(&img_body).unwrap(),
                StreamClientFrame::Image {
                    jpeg: Some(_),
                    camera_gen: 0
                }
            ));

            // 3. Revocation increments camera_gen to 1 on both Image(None) and UpdateContext!
            let (_, clr_body) = read_frame(&mut conn).await;
            assert!(matches!(
                serde_json::from_slice::<StreamClientFrame>(&clr_body).unwrap(),
                StreamClientFrame::Image {
                    jpeg: None,
                    camera_gen: 1
                }
            ));
            let (_, upd_body) = read_frame(&mut conn).await;
            assert!(matches!(
                serde_json::from_slice::<StreamClientFrame>(&upd_body).unwrap(),
                StreamClientFrame::UpdateContext { ref context, camera_gen: 1, .. }
                    if context.hardware.as_ref().is_some_and(|h| !h.camera && !h.camera_input)
            ));
        });

        let tcp_listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = tcp_listener.local_addr().unwrap();
        let uid = fs::metadata(&relay_sock).unwrap().uid();
        let ctx = WsBridgeContext {
            relay_socket: relay_sock.clone(),
            relay_uid: uid,
            io_timeout: Duration::from_secs(2),
            commands: None,
            owner: None,
            emergency_stop: crate::control::EmergencyStop::default(),
            hardware: HardwareCapabilities {
                camera: false,
                camera_input: true,
                ..Default::default()
            },
            tool_executor: Arc::new(|_, _, _| {
                DirectToolOutcome::Result(ToolResultPayload::simple(
                    false,
                    ToolOutcomeStatus::Rejected,
                    "unused",
                ))
            }),
            on_close: Arc::new(|| {}),
        };
        let server_task = tokio::spawn(async move {
            let (stream, _) = tcp_listener.accept().await.unwrap();
            let ws = WebSocketStream::from_raw_socket(
                stream,
                tokio_tungstenite::tungstenite::protocol::Role::Server,
                None,
            )
            .await;
            serve_ws(ws, ctx).await;
        });

        let client_tcp = TcpStream::connect(addr).await.unwrap();
        let mut client_ws = WebSocketStream::from_raw_socket(
            client_tcp,
            tokio_tungstenite::tungstenite::protocol::Role::Client,
            None,
        )
        .await;
        client_ws
            .send(WsMessage::Text(
                r#"{"type":"open","context":{"start_available":false,"camera_sharing":true}}"#
                    .into(),
            ))
            .await
            .unwrap();
        let Some(Ok(WsMessage::Text(_))) = client_ws.next().await else {
            panic!("expected Ready");
        };
        client_ws
            .send(WsMessage::Text(
                r#"{"type":"image","jpeg":"/9j/4AAQ/9k="}"#.into(),
            ))
            .await
            .unwrap();
        client_ws
            .send(WsMessage::Text(r#"{"type":"image","jpeg":null}"#.into()))
            .await
            .unwrap();
        // Subsequent unauthorized image after revocation must be silently dropped by Console.
        client_ws
            .send(WsMessage::Text(
                r#"{"type":"image","jpeg":"/9j/4AAQ/9k="}"#.into(),
            ))
            .await
            .unwrap();
        client_ws.close(None).await.unwrap();
        drop(client_ws);
        server_task.await.unwrap();
        relay_task.await.unwrap();

        // Whitelist helper never echoes raw internal text.
        assert_eq!(
            safe_skill_tool_message(false, ToolOutcomeStatus::Unknown),
            "Skill operation outcome could not be confirmed."
        );
        let _ = fs::remove_dir_all(&dir);
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn serve_ws_captures_open_epoch_before_browser_event_send_and_rejects_after_stop_clear() {
        use std::os::unix::fs::MetadataExt;
        use std::sync::Barrier;
        use std::sync::atomic::{AtomicBool, Ordering};
        use tokio::io::{AsyncReadExt, AsyncWriteExt};
        use tokio::net::{TcpListener, TcpStream, UnixListener};

        let dir = std::env::temp_dir().join(format!(
            "onb-rt-epoch-{}-{}",
            std::process::id(),
            onboard_robot_control_sdk::monotonic_ns()
        ));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        let relay_sock = dir.join("relay.sock");
        let relay_listener = UnixListener::bind(&relay_sock).unwrap();

        let estop = crate::control::EmergencyStop::default();
        let epoch0 = estop.open_epoch().unwrap();
        let entered = Arc::new(Barrier::new(2));
        let release = Arc::new(Barrier::new(2));
        let entered_hook = Arc::clone(&entered);
        let release_hook = Arc::clone(&release);
        estop.set_test_hook(Some(Arc::new(move |stage| {
            if stage == "voice_tool_before_ws_send" {
                tokio::task::block_in_place(|| {
                    entered_hook.wait();
                    release_hook.wait();
                });
            }
        })));

        let rejected_observed = Arc::new(AtomicBool::new(false));
        let rejected_flag = Arc::clone(&rejected_observed);
        let relay_task = tokio::spawn(async move {
            async fn read_frame(s: &mut tokio::net::UnixStream) -> Option<(u8, Vec<u8>)> {
                let mut hdr = [0u8; 5];
                if s.read_exact(&mut hdr).await.is_err() {
                    return None;
                }
                let len = u32::from_be_bytes([hdr[1], hdr[2], hdr[3], hdr[4]]) as usize;
                let mut body = vec![0u8; len];
                s.read_exact(&mut body).await.ok()?;
                Some((hdr[0], body))
            }

            async fn send_server_event(s: &mut tokio::net::UnixStream, event: &StreamServerEvent) {
                let payload = serde_json::to_vec(event).unwrap();
                let hdr = encode_stream_header(FRAME_SERVER_JSON, payload.len()).unwrap();
                s.write_all(&hdr).await.unwrap();
                s.write_all(&payload).await.unwrap();
            }

            let (mut stream, _) = relay_listener.accept().await.unwrap();
            let mut magic = [0u8; 8];
            stream.read_exact(&mut magic).await.unwrap();
            assert_eq!(&magic, STREAM_VERSION);

            let (kind, payload) = read_frame(&mut stream).await.unwrap();
            assert_eq!(kind, FRAME_CLIENT_JSON);
            assert!(matches!(
                serde_json::from_slice::<StreamClientFrame>(&payload).unwrap(),
                StreamClientFrame::Open { .. }
            ));
            send_server_event(
                &mut stream,
                &StreamServerEvent::Ready {
                    session_id: "sess-epoch".into(),
                    model: "mock".into(),
                    voice: "alloy".into(),
                },
            )
            .await;
            send_server_event(
                &mut stream,
                &StreamServerEvent::ToolCall {
                    call_id: "call-jog-1".into(),
                    name: onboard_realtime_wire::MOTOR_JOG.into(),
                    motion: onboard_realtime_wire::Motion::MotorJog {
                        joint: "waist_pitch_joint".into(),
                        position_rad: 0.1,
                    },
                    turn: None,
                    context_revision: 1,
                    selection: None,
                },
            )
            .await;
            // Expect ToolResult rejected due to stale pre-Stop epoch0!
            while let Some((k, data)) = read_frame(&mut stream).await {
                if k == FRAME_CLIENT_JSON
                    && let Ok(StreamClientFrame::ToolResult {
                        call_id, result, ..
                    }) = serde_json::from_slice::<StreamClientFrame>(&data)
                    && call_id == "call-jog-1"
                {
                    assert!(!result.ok);
                    assert_eq!(result.status, ToolOutcomeStatus::Rejected);
                    rejected_flag.store(true, Ordering::SeqCst);
                    break;
                }
            }
        });

        let tcp_listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = tcp_listener.local_addr().unwrap();
        let uid = fs::metadata(&relay_sock).unwrap().uid();
        let estop_for_exec = estop.clone();
        let seen_epoch = Arc::new(Mutex::new(None::<Option<u64>>));
        let seen_epoch_exec = Arc::clone(&seen_epoch);
        let ctx = WsBridgeContext {
            relay_socket: relay_sock.clone(),
            relay_uid: uid,
            io_timeout: Duration::from_secs(2),
            commands: None,
            owner: None,
            emergency_stop: estop.clone(),
            hardware: HardwareCapabilities {
                motor_jog: true,
                ..Default::default()
            },
            tool_executor: Arc::new(move |_motion, _gate, expected_open_epoch| {
                *seen_epoch_exec.lock().unwrap() = Some(expected_open_epoch);
                let Some(epoch) = expected_open_epoch else {
                    return DirectToolOutcome::Result(ToolResultPayload::simple(
                        false,
                        ToolOutcomeStatus::Rejected,
                        "Emergency stop is latched.",
                    ));
                };
                match estop_for_exec.admit(epoch) {
                    Ok(_) => DirectToolOutcome::Result(ToolResultPayload::simple(
                        true,
                        ToolOutcomeStatus::Completed,
                        "unexpectedly admitted",
                    )),
                    Err(_) => DirectToolOutcome::Result(ToolResultPayload::simple(
                        false,
                        ToolOutcomeStatus::Rejected,
                        "Emergency stop is latched.",
                    )),
                }
            }),
            on_close: Arc::new(|| {}),
        };

        let server_task = tokio::spawn(async move {
            let (stream, _) = tcp_listener.accept().await.unwrap();
            let ws = WebSocketStream::from_raw_socket(
                stream,
                tokio_tungstenite::tungstenite::protocol::Role::Server,
                None,
            )
            .await;
            serve_ws(ws, ctx).await;
        });

        let client_tcp = TcpStream::connect(addr).await.unwrap();
        let mut client_ws = WebSocketStream::from_raw_socket(
            client_tcp,
            tokio_tungstenite::tungstenite::protocol::Role::Client,
            None,
        )
        .await;
        client_ws
            .send(WsMessage::Text(
                r#"{"type":"open","context":{"start_available":false,"camera_sharing":false}}"#
                    .into(),
            ))
            .await
            .unwrap();
        let Some(Ok(WsMessage::Text(_))) = client_ws.next().await else {
            panic!("expected Ready");
        };

        // Wait until serve_ws has captured epoch0 BEFORE send_ws_event(ws, &browser_call).await,
        // then complete a full Stop -> Confirmed -> Clear to Open(epoch1) before releasing!
        let estop_driver = estop.clone();
        let driver = tokio::task::spawn_blocking(move || {
            entered.wait();
            let latched = estop_driver.latch();
            estop_driver.record_outcome(latched, true);
            estop_driver.try_clear(latched).unwrap();
            assert_ne!(estop_driver.open_epoch().unwrap(), epoch0);
            release.wait();
        });
        driver.await.unwrap();

        // Drain the browser ToolCall + ToolResult events, then close.
        for _ in 0..2 {
            let _ = tokio::time::timeout(Duration::from_secs(2), client_ws.next()).await;
        }
        client_ws.close(None).await.unwrap();
        drop(client_ws);
        server_task.await.unwrap();
        relay_task.await.unwrap();

        assert_eq!(
            *seen_epoch.lock().unwrap(),
            Some(Some(epoch0)),
            "serve_ws must pass the pre-await open_epoch (epoch0), never the post-Clear epoch1"
        );
        assert!(
            rejected_observed.load(Ordering::SeqCst),
            "stale pre-Stop voice tool call must be rejected after Stop -> Clear"
        );
        let _ = fs::remove_dir_all(&dir);
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn serve_ws_binds_voice_skill_start_ticket_to_open_epoch_and_rejects_prepare_and_submit_after_stop_clear()
     {
        use onboard_task_api::identity::{AdmissionWindow, OperationKind, RequestId};
        use onboard_task_api::task::{Guarantee, OrchestrationMode, SubmitTask};
        use prost::Message as _;
        use std::os::unix::fs::MetadataExt;
        use std::os::unix::fs::PermissionsExt;
        use std::os::unix::net::UnixListener as StdUnixListener;
        use std::sync::Barrier;
        use tokio::io::{AsyncReadExt, AsyncWriteExt};
        use tokio::net::{TcpListener, TcpStream, UnixListener};

        let dir = std::env::temp_dir().join(format!(
            "onb-rt-skill-epoch-{}-{}",
            std::process::id(),
            onboard_robot_control_sdk::monotonic_ns()
        ));
        let _ = fs::remove_dir_all(&dir);
        let req_dir = dir.join("requests");
        fs::create_dir_all(&req_dir).unwrap();
        fs::set_permissions(&req_dir, fs::Permissions::from_mode(0o700)).unwrap();

        let actions_path = dir.join("actions.json");
        let actions_json = serde_json::json!([{
            "id": "bipedal_walk",
            "goal": "locomote",
            "display_name": "Bipedal walk",
            "object": "body",
            "contract_id": "bipedal_walk",
            "method_id": "bipedal_walk",
            "entry_id": "bipedal_walk",
            "control_mode": "walk",
            "binding_id": "mujoco-bipedal-walk",
            "library_sha256": "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa",
            "method_version": "0.5.0",
            "command": {
                "kind": "walk",
                "targets": [{ "forward_mm_per_s": 100, "lateral_mm_per_s": 0, "yaw_mrad_per_s": 0 }]
            }
        }]);
        fs::write(&actions_path, serde_json::to_vec(&actions_json).unwrap()).unwrap();
        let motion_actions =
            Arc::new(crate::task_actions::MotionActions::open(&actions_path, false).unwrap());
        let voice_skills = motion_actions.voice_skills(None).unwrap();
        let commands = Arc::new(
            SkillCommands::open(
                RequestHistory {
                    directory: &req_dir,
                    capacity: NonZeroUsize::new(8).unwrap(),
                    retention: Duration::from_secs(60),
                },
                voice_skills,
                &motion_actions.config_sha256,
            )
            .unwrap(),
        );

        let task_sock = dir.join("task.sock");
        let task_listener = StdUnixListener::bind(&task_sock).unwrap();
        task_listener.set_nonblocking(true).unwrap();

        let relay_sock = dir.join("relay.sock");
        let relay_listener = UnixListener::bind(&relay_sock).unwrap();

        let estop = crate::control::EmergencyStop::default();
        let epoch0 = estop.open_epoch().unwrap();
        let entered = Arc::new(Barrier::new(2));
        let release = Arc::new(Barrier::new(2));
        let entered_hook = Arc::clone(&entered);
        let release_hook = Arc::clone(&release);
        estop.set_test_hook(Some(Arc::new(move |stage| {
            if stage == "voice_skill_before_ws_send" {
                tokio::task::block_in_place(|| {
                    entered_hook.wait();
                    release_hook.wait();
                });
            }
        })));

        let catalog_sha = commands.voice_catalog_sha256().to_owned();
        let relay_task = tokio::spawn(async move {
            async fn read_frame(s: &mut tokio::net::UnixStream) -> Option<(u8, Vec<u8>)> {
                let mut hdr = [0u8; 5];
                if s.read_exact(&mut hdr).await.is_err() {
                    return None;
                }
                let len = u32::from_be_bytes([hdr[1], hdr[2], hdr[3], hdr[4]]) as usize;
                let mut body = vec![0u8; len];
                s.read_exact(&mut body).await.ok()?;
                Some((hdr[0], body))
            }

            async fn send_server_event(s: &mut tokio::net::UnixStream, event: &StreamServerEvent) {
                let payload = serde_json::to_vec(event).unwrap();
                let hdr = encode_stream_header(FRAME_SERVER_JSON, payload.len()).unwrap();
                s.write_all(&hdr).await.unwrap();
                s.write_all(&payload).await.unwrap();
            }

            let (mut stream, _) = relay_listener.accept().await.unwrap();
            let mut magic = [0u8; 8];
            stream.read_exact(&mut magic).await.unwrap();
            assert_eq!(&magic, STREAM_VERSION);
            let _ = read_frame(&mut stream).await.unwrap();
            send_server_event(
                &mut stream,
                &StreamServerEvent::Ready {
                    session_id: "sess-skill-epoch".into(),
                    model: "mock".into(),
                    voice: "alloy".into(),
                },
            )
            .await;
            let motion = Motion::Start {
                skill_id: "bipedal_walk".into(),
            };
            send_server_event(
                &mut stream,
                &StreamServerEvent::ToolCall {
                    call_id: "call-start-1".into(),
                    name: onboard_realtime_wire::TOOL.into(),
                    motion: motion.clone(),
                    turn: None,
                    context_revision: 1,
                    selection: Some(Box::new(SelectedMotion {
                        catalog_sha256: Some(catalog_sha),
                        run_request_sha256: None,
                        session_id: "sess-skill-epoch".into(),
                        conversation_id: "conv-1".into(),
                        response_id: "resp-1".into(),
                        item_id: "item-1".into(),
                        call_id: "call-start-1".into(),
                        context_revision: 1,
                        motion,
                    })),
                },
            )
            .await;
            while read_frame(&mut stream).await.is_some() {}
        });

        let tcp_listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = tcp_listener.local_addr().unwrap();
        let uid = fs::metadata(&relay_sock).unwrap().uid();
        let ws_ctx = WsBridgeContext {
            relay_socket: relay_sock.clone(),
            relay_uid: uid,
            io_timeout: Duration::from_secs(2),
            commands: Some(Arc::clone(&commands)),
            owner: None,
            emergency_stop: estop.clone(),
            hardware: HardwareCapabilities::default(),
            tool_executor: Arc::new(|_, _, _| {
                DirectToolOutcome::Result(ToolResultPayload::simple(
                    false,
                    ToolOutcomeStatus::Rejected,
                    "unused",
                ))
            }),
            on_close: Arc::new(|| {}),
        };
        let server_task = tokio::spawn(async move {
            let (stream, _) = tcp_listener.accept().await.unwrap();
            let ws = WebSocketStream::from_raw_socket(
                stream,
                tokio_tungstenite::tungstenite::protocol::Role::Server,
                None,
            )
            .await;
            serve_ws(ws, ws_ctx).await;
        });

        let client_tcp = TcpStream::connect(addr).await.unwrap();
        let mut client_ws = WebSocketStream::from_raw_socket(
            client_tcp,
            tokio_tungstenite::tungstenite::protocol::Role::Client,
            None,
        )
        .await;
        client_ws
            .send(WsMessage::Text(
                r#"{"type":"open","context":{"start_available":true,"camera_sharing":false}}"#
                    .into(),
            ))
            .await
            .unwrap();
        let Some(Ok(WsMessage::Text(_))) = client_ws.next().await else {
            panic!("expected Ready");
        };

        // Transition Open(epoch0) -> Stop -> Confirmed -> Clear -> Open(epoch1)
        // right AFTER serve_ws mints the Motion::Start ticket and BEFORE WS delivery!
        let estop_driver = estop.clone();
        let driver = tokio::task::spawn_blocking(move || {
            entered.wait();
            let latched = estop_driver.latch();
            estop_driver.record_outcome(latched, true);
            estop_driver.try_clear(latched).unwrap();
            release.wait();
        });
        driver.await.unwrap();
        estop.set_test_hook(None);

        let epoch1 = estop.open_epoch().unwrap();
        assert_ne!(epoch0, epoch1);

        // Receive the browser ToolCall event containing the minted epoch0 ticket.
        let minted_turn = match tokio::time::timeout(Duration::from_secs(2), client_ws.next())
            .await
            .unwrap()
        {
            Some(Ok(WsMessage::Text(text))) => {
                let parsed: serde_json::Value = serde_json::from_str(&text).unwrap();
                assert_eq!(parsed["type"], "tool_call");
                parsed["turn"].as_str().unwrap().to_owned()
            }
            other => panic!("expected tool_call with ticket, got {other:?}"),
        };

        // Build real RouteContext pointing at the live writable mock Task Runtime listener.
        let origin = "http://127.0.0.1:18050".to_owned();
        let route_ctx = crate::routes::RouteContext {
            task: Arc::new(crate::routes::TaskHttp {
                endpoint: Some(task_sock.clone()),
                simulation_model: None,
                request: Mutex::new(()),
                withdrawal: Arc::new(Mutex::new(())),
                handback: Mutex::new(()),
                motion: Some(Arc::clone(&motion_actions)),
                owner: None,
                voice_commands: Some(Arc::clone(&commands)),
            }),
            control: crate::routes::ControlHttp {
                simulation_reset: false,
                provider: None,
                request: Mutex::new(()),
            },
            emergency_stop: estop.clone(),
            observations: Arc::new(crate::observation::Sources::default()),
            audio: crate::audio::MachineAudio::new(None),
            system: crate::system::SystemMonitor::new(None, estop.clone()),
            media: Arc::new(
                crate::media::MediaHub::start(None, BTreeMap::new(), None, Duration::from_secs(1))
                    .unwrap(),
            ),
            tactile: Arc::new(
                crate::tactile::TactileHub::start(
                    Vec::new(),
                    BTreeMap::new(),
                    Duration::from_secs(1),
                )
                .unwrap(),
            ),
            recorder: None,
            backend_label: None,
            origin: origin.clone(),
            pages: crate::routes::RenderedPages {
                index: String::new(),
                setup: String::new(),
            },
        };

        // 1. Browser POST /api/motion/prepare in Open(epoch1) with the epoch0 ticket MUST return 423!
        let prepare_req = crate::server::Request::for_test(
            "POST",
            "/api/motion/prepare",
            &[("Origin", &origin), ("Content-Type", "application/json")],
            serde_json::to_vec(&serde_json::json!({ "turn": minted_turn })).unwrap(),
        );
        let prepare_resp = crate::routes::handle_at_epoch(
            &prepare_req,
            &route_ctx,
            Some(epoch1),
            Instant::now() + Duration::from_secs(2),
        );
        assert_eq!(
            prepare_resp.status, 423,
            "stale pre-Stop Motion::Start ticket must be rejected at /api/motion/prepare after Stop -> Clear"
        );

        // 2. Also prove that even if a Motion::Start ticket ALREADY prepared & retained its
        //    SubmitTask bytes during Open(epoch1), a subsequent Stop -> Clear (to Open(epoch2))
        //    rejects BOTH /api/motion/prepare retry AND /api/motion/submit with HTTP 423!
        let ticket2 = commands
            .register_stream_selection(
                SelectedMotion {
                    catalog_sha256: Some(commands.voice_catalog_sha256().to_owned()),
                    run_request_sha256: None,
                    session_id: "sess-skill-epoch".into(),
                    conversation_id: "conv-1".into(),
                    response_id: "resp-2".into(),
                    item_id: "item-2".into(),
                    call_id: "call-start-2".into(),
                    context_revision: 1,
                    motion: Motion::Start {
                        skill_id: "bipedal_walk".into(),
                    },
                },
                Some(epoch1),
            )
            .unwrap();
        let fake_submit = SubmitTask {
            request_id: Some(RequestId {
                principal: "simulation-console".into(),
                operation_id: format!("{}-deadbeef", commands.voice_revision),
                kind: OperationKind::SubmitTask as i32,
                window: Some(AdmissionWindow::default()),
            }),
            orchestration_mode: OrchestrationMode::ExecutorDriven as i32,
            guarantee: Guarantee::BestEffort as i32,
            goal: "locomote".into(),
            object: "body".into(),
            method_version: Some("0.5.0".into()),
            targets: Vec::new(),
            ..Default::default()
        };
        let submit_bytes = fake_submit.encode_to_vec();
        commands
            .retain(
                &Turn {
                    turn: ticket2.clone(),
                    recovery_only: false,
                },
                &submit_bytes,
            )
            .unwrap();

        let latched2 = estop.latch();
        estop.record_outcome(latched2, true);
        estop.try_clear(latched2).unwrap();
        let epoch2 = estop.open_epoch().unwrap();
        assert_ne!(epoch1, epoch2);

        let retry_prepare_req = crate::server::Request::for_test(
            "POST",
            "/api/motion/prepare",
            &[("Origin", &origin), ("Content-Type", "application/json")],
            serde_json::to_vec(&serde_json::json!({ "turn": ticket2.as_str() })).unwrap(),
        );
        let retry_prepare_resp = crate::routes::handle_at_epoch(
            &retry_prepare_req,
            &route_ctx,
            Some(epoch2),
            Instant::now() + Duration::from_secs(2),
        );
        assert_eq!(retry_prepare_resp.status, 423);

        let stale_submit_req = crate::server::Request::for_test(
            "POST",
            "/api/motion/submit",
            &[
                ("Origin", &origin),
                ("Content-Type", "application/octet-stream"),
                ("X-Voice-Turn", ticket2.as_str()),
            ],
            submit_bytes,
        );
        let stale_submit_resp = crate::routes::handle_at_epoch(
            &stale_submit_req,
            &route_ctx,
            Some(epoch2),
            Instant::now() + Duration::from_secs(2),
        );
        assert_eq!(
            stale_submit_resp.status, 423,
            "retained voice SubmitTask from Open(epoch1) must be rejected at /api/motion/submit in Open(epoch2)"
        );

        // 3. Prove the live writable Task Runtime socket received ZERO connections / ZERO writes!
        match task_listener.accept() {
            Err(err) if err.kind() == io::ErrorKind::WouldBlock => {}
            other => panic!("expected zero Task Runtime connections/writes, got {other:?}"),
        }

        client_ws.close(None).await.unwrap();
        drop(client_ws);
        server_task.await.unwrap();
        relay_task.await.unwrap();
        let _ = fs::remove_dir_all(&dir);
    }
}
