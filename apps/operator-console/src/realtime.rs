// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use std::{
    collections::BTreeMap,
    fs::{self, File, OpenOptions},
    io::{self, Read, Write},
    num::{NonZeroU32, NonZeroUsize},
    os::{
        fd::AsRawFd,
        unix::fs::{MetadataExt, OpenOptionsExt},
    },
    path::{Path, PathBuf},
    sync::{Mutex, TryLockError},
    time::{Duration, Instant},
};

use anyhow::{Context, Result, ensure};
use onboard_operator_client::unix_socket;
use onboard_realtime_wire::{
    ActiveRun, BodyObservation, Browser, CapabilityContext, Command, ConversationContext,
    FRAME_LIMIT, IMAGE_LIMIT, Image, Motion, Resolution, Resolve, SelectedMotion, SkillDescription,
    SkillOperation, Ticket, VERSION,
};
use onboard_task_query::ORIGINAL_ID_LIMIT;
use prost::Message;
use serde::{Deserialize, Serialize, de::DeserializeOwned};
use sha2::{Digest, Sha256};

use crate::{
    http_lane::{HttpResponse, Request, json_reply, problem},
    motion_session::Owner,
};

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
    request: Mutex<()>,
    relay: PathBuf,
    relay_uid: u32,
}

pub(super) struct SkillCommands<'a> {
    relay: &'a RelayClient,
    skills: BTreeMap<String, VoiceSkill>,
    catalog_sha256: String,
    pub(super) voice_revision: String,
    directory: PathBuf,
    directory_lock: File,
    capacity: NonZeroUsize,
    retention: Duration,
    clock: Clock,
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

#[derive(Deserialize)]
struct Retirement {
    retired: bool,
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

pub(super) fn handle(
    relay: Option<&RelayClient>,
    commands: Option<&SkillCommands>,
    request: &Request<'_>,
    origin: &str,
    owner: Option<&Owner>,
    deadline: Instant,
) -> HttpResponse {
    if request.header("Origin") != Some(origin) {
        return problem(403, "Realtime voice requires a request from this console.");
    }
    let Some(relay) = relay else {
        return problem(503, "Voice is unavailable. Check the Voice configuration.");
    };
    if request.path == crate::http_lane::REALTIME_IMAGE_PATH {
        return relay.image(request, deadline);
    }
    match relay.request.try_lock() {
        Ok(_slot) => relay.voice(request, deadline, commands, owner),
        Err(TryLockError::WouldBlock) => problem(429, "Another voice request is in progress."),
        Err(TryLockError::Poisoned(_)) => problem(503, "Realtime voice is unavailable."),
    }
}

impl<'a> SkillCommands<'a> {
    pub fn open(
        relay: &'a RelayClient,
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
        // SAFETY: flock borrows the live directory descriptor without taking its ownership.
        if unsafe { libc::flock(directory_lock.as_raw_fd(), libc::LOCK_EX | libc::LOCK_NB) } != 0 {
            return Err(io::Error::last_os_error()).context("Acquire Realtime request directory");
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
            relay,
            catalog_sha256: catalog_sha256.into(),
            directory: config.directory.into(),
            directory_lock,
            capacity: config.capacity,
            retention: config.retention,
            clock: Clock::open()?,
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

    pub fn has_capacity(&self, deadline: Instant) -> Result<bool> {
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
                && let Ok(ticket) = Ticket::try_from(ticket.to_owned())
            {
                expired.push((path, ticket));
            }
        }
        for (path, turn) in expired {
            if retained < self.capacity.get() {
                break;
            }
            let result: Retirement = self.relay.exchange(&Command::Retired { turn }, deadline)?;
            if result.retired {
                fs::remove_file(path)?;
                self.directory_lock.sync_all()?;
                retained -= 1;
            }
        }
        Ok(retained < self.capacity.get())
    }

    fn voice_catalog_sha256(&self) -> &str {
        self.voice_revision
            .strip_prefix('v')
            .unwrap_or(&self.voice_revision)
    }

    pub fn resolve(&self, turn: &Turn, deadline: Instant) -> Result<Option<SelectedMotion>> {
        let response: Resolution = self.relay.exchange_frame(
            &Resolve {
                turn: turn.turn.clone(),
            },
            FRAME_LIMIT,
            deadline,
        )?;
        ensure!(
            response.turn.as_str() == turn.turn.as_str(),
            "Realtime relay returned another browser turn"
        );
        Ok(response.selection.filter(|selection| {
            (selection.catalog_sha256.as_deref() == Some(self.voice_catalog_sha256())
                || matches!(selection.motion, Motion::Cancel))
                && match &selection.motion {
                    Motion::Start { skill_id } => self.skills.get(skill_id).is_some_and(|skill| {
                        skill
                            .description
                            .operations
                            .contains(&SkillOperation::Start)
                    }),
                    _ => selection.run_request_sha256.is_some(),
                }
        }))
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

// Count the exact serialized Open/Update envelope. It already contains the
// original run, device ranges and the null placeholders for optional fields.
fn fit_turn_context(
    command: &mut Command,
    commands: Option<&SkillCommands>,
    start_available: bool,
    body: Option<BodyObservation>,
    previous: Option<ConversationContext>,
) -> Result<()> {
    let mut room = FRAME_LIMIT
        .checked_sub(serde_json::to_vec(command)?.len())
        .context(
            "The required voice context exceeds the turn limit. Use the Skill panel for this run.",
        )?;
    let (Command::Open { context } | Command::Update { context, .. }) = command else {
        anyhow::bail!("A voice context requires Open or Update");
    };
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
                "The active skill warning and controls exceed the voice turn limit. Use the Skill panel for this run."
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

impl RelayClient {
    pub fn new(config: &Config<'_>) -> Self {
        Self {
            request: Mutex::new(()),
            relay: config.relay.into(),
            relay_uid: config.relay_uid,
        }
    }

    fn voice(
        &self,
        request: &Request<'_>,
        deadline: Instant,
        commands: Option<&SkillCommands>,
        owner: Option<&Owner>,
    ) -> HttpResponse {
        if request.header("Content-Type") != Some("application/json") {
            return problem(400, "A valid Realtime voice request is required.");
        }
        #[derive(Deserialize)]
        #[serde(deny_unknown_fields)]
        struct ContextRequest {
            operation: String,
            turn: Option<Ticket>,
            revision: Option<NonZeroU32>,
            start_available: bool,
            run: Option<ActiveRun>,
            run_original: Option<Vec<u8>>,
            body: Option<BodyObservation>,
            previous: Option<ConversationContext>,
        }
        let command = if let Ok(open) = serde_json::from_slice::<ContextRequest>(&request.body) {
            let commands = commands.filter(|commands| {
                request.header("X-Motion-Catalog") == Some(commands.catalog_sha256.as_str())
            });
            let active =
                owner.and_then(|owner| owner.authorize(request.header("X-Motion-Session"), false));
            let start_available = open.start_available && open.run.is_none() && active.is_none();
            let run = open.run.filter(|run| {
                commands.is_some_and(|commands| commands.skills.contains_key(&run.skill_id))
                    && active.as_ref().is_some_and(|(id, skill)| {
                        skill == &run.skill_id
                            && open.run_original.as_ref() == Some(&id.encode_to_vec())
                    })
            });
            let run_request_sha256 = run
                .as_ref()
                .and(active)
                .map(|(id, _)| format!("{:x}", Sha256::digest(id.encode_to_vec())));
            let context = Box::new(CapabilityContext {
                catalog_sha256: commands.map(|commands| commands.voice_catalog_sha256().to_owned()),
                run_request_sha256,
                skills: BTreeMap::new(),
                start_available: false,
                run,
                body: None,
                previous: None,
            });
            let mut command = match (open.operation.as_str(), open.turn, open.revision) {
                ("open", None, None) => Command::Open { context },
                ("update", Some(turn), Some(revision)) => Command::Update {
                    turn,
                    revision,
                    context,
                },
                _ => return problem(400, "A valid Realtime voice context is required."),
            };
            if let Err(error) = fit_turn_context(
                &mut command,
                commands,
                start_available,
                open.body,
                open.previous,
            ) {
                return problem(413, &error.to_string());
            }
            command
        } else if let Ok(request) = serde_json::from_slice::<Browser>(&request.body) {
            Command::Browser { request }
        } else {
            return problem(400, "A valid Realtime voice request is required.");
        };
        if request.body.len() > command.request_limit() {
            return problem(413, "The Realtime request exceeds its size limit.");
        }
        match self.exchange::<serde_json::Value>(&command, deadline) {
            Ok(value) if value["state"] == "rejected" => {
                problem(409, "The Realtime turn cannot accept this request.")
            }
            Ok(value) => json_reply(200, value),
            Err(_) => problem(503, "Realtime voice is unavailable."),
        }
    }

    pub(super) fn image(
        &self,
        request: &crate::http_lane::Request<'_>,
        deadline: Instant,
    ) -> crate::http_lane::HttpResponse {
        if request.header("Content-Type") != Some("application/json") {
            return problem(400, "A valid Realtime camera request is required.");
        }
        let Ok(request) = serde_json::from_slice::<Image>(&request.body) else {
            return problem(400, "A valid Realtime camera request is required.");
        };
        if request
            .jpeg
            .as_ref()
            .is_some_and(|jpeg| jpeg.len() > IMAGE_LIMIT)
        {
            return problem(413, "The Realtime image exceeds its size limit.");
        }
        match self.exchange::<serde_json::Value>(&Command::Image { request }, deadline) {
            Ok(value) if value["state"] == "rejected" => {
                problem(400, "The Realtime turn cannot accept this image.")
            }
            Ok(value) => json_reply(200, value),
            Err(_) => problem(503, "Realtime camera sharing is unavailable."),
        }
    }

    pub fn exchange<T: DeserializeOwned>(&self, request: &Command, deadline: Instant) -> Result<T> {
        self.exchange_frame(request, request.request_limit(), deadline)
    }

    fn exchange_frame<T: DeserializeOwned>(
        &self,
        request: &impl Serialize,
        request_limit: usize,
        deadline: Instant,
    ) -> Result<T> {
        let mut relay = unix_socket::connect(&self.relay)?;
        ensure!(
            unix_socket::peer_uid(&relay)? == self.relay_uid,
            "Realtime relay peer does not match its configured UID"
        );
        let request = serde_json::to_vec(request)?;
        ensure!(
            request.len() <= request_limit,
            "Realtime relay request exceeds its limit"
        );
        unix_socket::write_until(&mut relay, deadline, VERSION.as_bytes())?;
        unix_socket::write_until(&mut relay, deadline, &(request.len() as u32).to_be_bytes())?;
        unix_socket::write_until(&mut relay, deadline, &request)?;
        let mut version = [0; VERSION.len()];
        unix_socket::read_until(&mut relay, deadline, &mut version)?;
        ensure!(
            version.as_slice() == VERSION.as_bytes(),
            "Unsupported Realtime relay version"
        );
        let mut length = [0; 4];
        unix_socket::read_until(&mut relay, deadline, &mut length)?;
        let length = u32::from_be_bytes(length) as usize;
        ensure!(
            (1..=FRAME_LIMIT).contains(&length),
            "Invalid Realtime relay response length"
        );
        let mut payload = vec![0; length];
        unix_socket::read_until(&mut relay, deadline, &mut payload)?;
        Ok(serde_json::from_slice(&payload)?)
    }
}
