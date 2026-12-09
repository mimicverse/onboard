// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

mod qwen;

use std::{
    collections::{HashMap, VecDeque},
    env, fs,
    io::Read,
    os::unix::fs::PermissionsExt,
    path::PathBuf,
    sync::{Arc, Mutex, MutexGuard},
    time::Duration,
};

use anyhow::{Context, Result, anyhow, ensure};
use base64::{Engine, engine::general_purpose::STANDARD};
use onboard_realtime_wire::{
    Browser, CapabilityContext, Command, FRAME_LIMIT, IMAGE_FRAME_LIMIT, Image, Resolution,
    Resolve, SelectedMotion, VERSION, valid_skill_catalog,
};
use ring::digest::{SHA256, digest};
use serde::Deserialize;
use serde_json::{Value, json};
use tokio::{
    io::{AsyncReadExt, AsyncWriteExt},
    net::{UnixListener, UnixStream},
    sync::{Semaphore, mpsc, watch},
    time::{Instant, timeout, timeout_at},
};

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Profile {
    version: u8,
    socket: PathBuf,
    console_uid: u32,
    endpoint: String,
    model: String,
    voice: String,
    io_timeout_ms: u64,
    turn_timeout_ms: u64,
    max_turns: usize,
}

impl Profile {
    fn validate(&self, service_uid: u32) -> Result<()> {
        let socket_bytes = self.socket.as_os_str().as_encoded_bytes();
        ensure!(
            self.version == 1
                && self.socket.is_absolute()
                && socket_bytes.len() < 108
                && !socket_bytes.contains(&0)
                && self.console_uid != u32::MAX
                && (1..=32).contains(&self.max_turns)
                && (1..=60_000).contains(&self.io_timeout_ms)
                && (1..=300_000).contains(&self.turn_timeout_ms),
            "Invalid Realtime relay profile"
        );
        ensure!(
            service_uid != u32::MAX && service_uid != self.console_uid,
            "Realtime relay requires a service UID distinct from the Console UID"
        );
        Ok(())
    }
}

#[derive(Deserialize)]
#[serde(untagged)]
enum Request {
    Resolve(Resolve),
    Command(Command),
}

enum Phase {
    Connecting,
    Listening,
    Finishing,
    Complete(Option<SelectedMotion>),
    Closed,
    Unavailable,
}

struct Progress {
    phase: Phase,
    audio: VecDeque<u8>,
    input_transcript: Option<String>,
    assistant_text: Option<String>,
    transcript_pending: bool,
    context_frozen: bool,
}

const PLAYBACK_CHUNK_BYTES: usize = 8 * 1024;
const PLAYBACK_BUFFER_BYTES: usize = 512 * 1024;

impl Progress {
    fn accepts_context_update(&self) -> bool {
        matches!(self.phase, Phase::Listening) && !self.context_frozen
    }

    fn status(&self) -> Value {
        let (state, selection) = match &self.phase {
            Phase::Connecting => ("connecting", None),
            Phase::Listening => ("listening", None),
            Phase::Finishing => ("finishing", None),
            Phase::Complete(selection) => ("complete", selection.as_ref()),
            Phase::Closed => ("closed", None),
            Phase::Unavailable => ("unavailable", None),
        };
        json!({"state": state, "motion": selection.map(|selection| &selection.motion),
               "context_revision": selection.map(|selection| selection.context_revision),
               "input_transcript": self.input_transcript, "assistant_text": self.assistant_text,
               "transcript_pending": self.transcript_pending, "context_frozen": self.context_frozen})
    }

    fn append_playback(&mut self, pcm: Vec<u8>) -> Result<()> {
        ensure!(
            pcm.len().is_multiple_of(2),
            "Invalid Realtime PCM16 audio reply"
        );
        ensure!(
            pcm.len() <= PLAYBACK_BUFFER_BYTES - self.audio.len(),
            "Realtime playback buffer is full"
        );
        self.audio.extend(pcm);
        Ok(())
    }

    fn playback_status(&mut self) -> Result<Value> {
        let mut reply = self.status();
        reply["audio"] = Value::Null;
        reply["audio_pending"] = Value::Bool(false);
        if !self.audio.is_empty() {
            // Leave room for the actual response identity and send whole PCM16 samples.
            let room = FRAME_LIMIT.saturating_sub(serde_json::to_vec(&reply)?.len());
            let bytes = self.audio.len().min(PLAYBACK_CHUNK_BYTES).min(room / 4 * 3) & !1;
            ensure!(bytes > 0, "Realtime playback reply exceeds the frame limit");
            let pcm: Vec<_> = self.audio.drain(..bytes).collect();
            reply["audio"] = json!(STANDARD.encode(pcm));
            reply["audio_pending"] = Value::Bool(!self.audio.is_empty());
        }
        Ok(reply)
    }
}

struct Turn {
    until: Instant,
    progress: Arc<Mutex<Progress>>,
    input: mpsc::Sender<String>,
    image: watch::Sender<qwen::ImageUpdate>,
    context: watch::Sender<Option<Arc<qwen::ContextUpdate>>>,
    cancel: watch::Sender<bool>,
}

struct Relay {
    supplier: Arc<qwen::Supplier>,
    lifetime: Duration,
    capacity: usize,
    turns: Mutex<HashMap<String, Turn>>,
}

impl Relay {
    fn validate_context(context: &CapabilityContext) -> Result<()> {
        ensure!(
            valid_skill_catalog(&context.skills),
            "Invalid configured Realtime skills"
        );
        Ok(())
    }

    fn active_turns(&self) -> MutexGuard<'_, HashMap<String, Turn>> {
        let mut turns = self.turns.lock().expect("Realtime turns");
        turns.retain(|_, turn| turn.until > Instant::now());
        turns
    }

    fn call(&self, request: Request) -> Result<Value> {
        match request {
            Request::Command(Command::Image {
                request:
                    Image {
                        turn,
                        sequence,
                        jpeg,
                    },
            }) => {
                let frame = jpeg.map(qwen::VideoFrame::new).transpose()?;
                if let Some(turn) = self.active_turns().get(turn.as_str()) {
                    turn.image
                        .send_if_modified(|current| current.replace(sequence, frame));
                }
                Ok(json!({}))
            }
            Request::Resolve(Resolve { turn }) => {
                let selection = self.active_turns().get(turn.as_str()).and_then(|turn| {
                    let progress = turn.progress.lock().expect("Realtime turn progress");
                    match &progress.phase {
                        Phase::Complete(selection) => selection.clone(),
                        _ => None,
                    }
                });
                Ok(serde_json::to_value(Resolution { turn, selection })?)
            }
            Request::Command(Command::Retired { turn }) => {
                let retired = self.active_turns().get(turn.as_str()).is_none_or(|turn| {
                    matches!(
                        turn.progress.lock().expect("Realtime turn progress").phase,
                        Phase::Closed | Phase::Complete(None) | Phase::Unavailable
                    )
                });
                Ok(json!({"retired": retired}))
            }
            Request::Command(Command::Open { context }) => {
                let mut turns = self.active_turns();
                turns.retain(|_, turn| {
                    let progress = turn.progress.lock().expect("Realtime turn progress");
                    !matches!(progress.phase, Phase::Closed | Phase::Unavailable)
                });
                ensure!(
                    turns.len() < self.capacity,
                    "Realtime turn capacity reached"
                );
                Self::validate_context(&context)?;
                let mut bytes = [0_u8; 16];
                getrandom::fill(&mut bytes).map_err(|error| anyhow!(error.to_string()))?;
                let ticket = hex_lower(&bytes);
                ensure!(
                    !turns.contains_key(&ticket),
                    "Realtime turn ticket collision"
                );
                let until = Instant::now() + self.lifetime;
                let progress = Arc::new(Mutex::new(Progress {
                    phase: Phase::Connecting,
                    audio: VecDeque::new(),
                    input_transcript: None,
                    assistant_text: None,
                    transcript_pending: false,
                    context_frozen: false,
                }));
                let (input, receiver) = mpsc::channel(8);
                let (image, images) = watch::channel(qwen::ImageUpdate::default());
                let (capabilities, changes) = watch::channel(None);
                let (cancel, cancelled) = watch::channel(false);
                tokio::spawn(qwen::run(
                    self.supplier.clone(),
                    until,
                    *context,
                    progress.clone(),
                    receiver,
                    qwen::Updates {
                        images,
                        context: changes,
                    },
                    cancelled,
                ));
                turns.insert(
                    ticket.clone(),
                    Turn {
                        until,
                        progress,
                        input,
                        image,
                        context: capabilities,
                        cancel,
                    },
                );
                Ok(json!({"turn": ticket, "state": "connecting"}))
            }
            Request::Command(Command::Update {
                turn,
                revision,
                context,
            }) => {
                Self::validate_context(&context)?;
                if let Some(turn) = self.active_turns().get(turn.as_str())
                    && turn
                        .progress
                        .lock()
                        .expect("Realtime turn progress")
                        .accepts_context_update()
                {
                    turn.context.send_if_modified(|latest| {
                        if latest
                            .as_ref()
                            .is_some_and(|value| value.revision >= revision.get())
                        {
                            return false;
                        }
                        *latest = Some(Arc::new(qwen::ContextUpdate {
                            revision: revision.get(),
                            context: *context,
                        }));
                        true
                    });
                }
                Ok(json!({}))
            }
            Request::Command(Command::Browser { request }) => {
                let ticket = match &request {
                    Browser::Audio { turn, .. }
                    | Browser::Status { turn }
                    | Browser::Cancel { turn } => turn,
                };
                let turns = self.active_turns();
                let Some(turn) = turns.get(ticket.as_str()) else {
                    return Ok(json!({"state": "closed"}));
                };
                Self::browser(turn, request)
            }
        }
    }

    fn browser(turn: &Turn, request: Browser) -> Result<Value> {
        let mut progress = turn.progress.lock().expect("Realtime turn progress");
        match request {
            Browser::Audio { pcm, .. } => {
                if !matches!(progress.phase, Phase::Listening) {
                    return Ok(progress.status());
                }
                qwen::validate_audio(&pcm)?;
                turn.input
                    .try_send(pcm)
                    .context("Realtime audio queue is full or closed")?;
                return Ok(json!({"state": "listening"}));
            }
            Browser::Cancel { .. } => {
                progress.phase = Phase::Closed;
                progress.audio.clear();
                progress.transcript_pending = false;
                turn.cancel.send_replace(true);
            }
            Browser::Status { .. } => return progress.playback_status(),
        }
        Ok(progress.status())
    }
}

async fn serve(mut socket: UnixStream, relay: &Relay) -> Result<()> {
    let mut version = [0; VERSION.len()];
    socket.read_exact(&mut version).await?;
    ensure!(
        version.as_slice() == VERSION.as_bytes(),
        "Unsupported Realtime relay version"
    );
    let length = socket.read_u32().await? as usize;
    ensure!(
        (1..=IMAGE_FRAME_LIMIT).contains(&length),
        "Invalid Realtime relay request size"
    );
    let mut body = vec![0; length];
    socket.read_exact(&mut body).await?;
    let request: Request = serde_json::from_slice(&body)?;
    let limit = match &request {
        Request::Command(command) => command.request_limit(),
        Request::Resolve(_) => FRAME_LIMIT,
    };
    ensure!(length <= limit, "Realtime relay request exceeds its limit");
    let reply = match relay.call(request) {
        Ok(reply) => reply,
        Err(_) => json!({"state": "rejected"}),
    };
    let bytes = serde_json::to_vec(&reply)?;
    ensure!(
        bytes.len() <= FRAME_LIMIT,
        "Realtime relay reply is too large"
    );
    socket.write_all(VERSION.as_bytes()).await?;
    socket.write_u32(bytes.len() as u32).await?;
    socket.write_all(&bytes).await?;
    Ok(())
}

async fn run(profile: Profile, endpoint: qwen::Endpoint) -> Result<()> {
    rustls::crypto::ring::default_provider()
        .install_default()
        .map_err(|_| anyhow!("Unable to initialize the Realtime TLS provider"))?;
    let credential_directory = PathBuf::from(
        env::var_os("CREDENTIALS_DIRECTORY")
            .context("Realtime service credential directory is missing")?,
    );
    ensure!(
        credential_directory.is_absolute(),
        "Realtime service credential directory must be absolute"
    );
    let mut secret = String::new();
    fs::File::open(credential_directory.join("qwen-realtime"))
        .context("Open Realtime service credential")?
        .take(4097)
        .read_to_string(&mut secret)?;
    ensure!(
        !secret.trim().is_empty() && secret.len() <= 4096,
        "Invalid Realtime service credential"
    );
    let io = Duration::from_millis(profile.io_timeout_ms);
    let lifetime = Duration::from_millis(profile.turn_timeout_ms);
    let supplier = Arc::new(qwen::Supplier::new(endpoint, secret.trim(), io)?);
    let listener = UnixListener::bind(&profile.socket).context("Bind Realtime relay socket")?;
    fs::set_permissions(&profile.socket, fs::Permissions::from_mode(0o660))?;
    let relay = Arc::new(Relay {
        supplier,
        lifetime,
        capacity: profile.max_turns,
        turns: Mutex::new(HashMap::new()),
    });
    let workers = Arc::new(Semaphore::new(profile.max_turns + 2));
    loop {
        let (socket, _) = listener.accept().await?;
        if socket
            .peer_cred()
            .is_ok_and(|peer| peer.uid() == profile.console_uid)
            && let Ok(slot) = workers.clone().try_acquire_owned()
        {
            let relay = relay.clone();
            tokio::spawn(async move {
                let _slot = slot;
                let _ = timeout(io, serve(socket, &relay)).await;
            });
        }
    }
}

fn main() -> Result<()> {
    const USAGE: &str = "Usage: onboard-realtime-relay serve --config PATH | check-config --config PATH --service-uid UID";
    let arguments: Vec<_> = env::args_os().skip(1).collect();
    if matches!(arguments.as_slice(), [flag] if flag == "--help" || flag == "-h") {
        println!("{USAGE}");
        return Ok(());
    }
    if matches!(arguments.as_slice(), [flag] if flag == "--version" || flag == "-V") {
        println!("{} {}", env!("CARGO_PKG_NAME"), env!("CARGO_PKG_VERSION"));
        return Ok(());
    }
    let [command, flag, path, remaining @ ..] = arguments.as_slice() else {
        anyhow::bail!(USAGE);
    };
    ensure!(flag == "--config", USAGE);
    let check = if command == "serve" && remaining.is_empty() {
        None
    } else if command == "check-config"
        && let [flag, uid] = remaining
        && flag == "--service-uid"
    {
        Some(
            uid.to_str()
                .context("Invalid Realtime relay service UID")?
                .parse::<u32>()?,
        )
    } else {
        anyhow::bail!(USAGE);
    };

    let source = fs::read(path)?;
    let profile: Profile = serde_json::from_slice(&source)?;
    // SAFETY: geteuid has no arguments or writable memory.
    profile.validate(check.unwrap_or_else(|| unsafe { libc::geteuid() }))?;
    let endpoint = qwen::Endpoint::new(&profile.endpoint, &profile.model, &profile.voice)?;
    if check.is_some() {
        let checksum = hex_lower(digest(&SHA256, &source).as_ref());
        println!(
            "{}",
            json!({"config_sha256": checksum,
            "socket_path": profile.socket, "console_uid": profile.console_uid, "protocol": VERSION})
        );
        Ok(())
    } else {
        tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()?
            .block_on(run(profile, endpoint))
    }
}

fn hex_lower(bytes: &[u8]) -> String {
    use std::fmt::Write as _;
    let mut text = String::with_capacity(bytes.len() * 2);
    for byte in bytes {
        write!(text, "{byte:02x}").expect("writing to String cannot fail");
    }
    text
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn playback_coalesces_small_pcm_deltas() -> Result<()> {
        let mut progress = Progress {
            phase: Phase::Complete(None),
            audio: VecDeque::new(),
            input_transcript: Some("\n".repeat(2048)),
            assistant_text: Some("\"".repeat(2048)),
            transcript_pending: false,
            context_frozen: true,
        };
        let expected: Vec<_> = (0..150).flat_map(|index| [index; 960]).collect();
        for delta in expected.chunks_exact(960) {
            progress.append_playback(delta.to_vec())?;
        }
        let status = progress.status();
        assert!(status.get("audio").is_none());
        assert_eq!(
            status["input_transcript"].as_str(),
            progress.input_transcript.as_deref()
        );
        assert_eq!(
            status["assistant_text"].as_str(),
            progress.assistant_text.as_deref()
        );
        let mut received = Vec::new();
        loop {
            let reply = progress.playback_status()?;
            assert!(serde_json::to_vec(&reply)?.len() <= FRAME_LIMIT);
            let audio = STANDARD.decode(reply["audio"].as_str().unwrap())?;
            assert!(audio.len() <= PLAYBACK_CHUNK_BYTES);
            received.extend(audio);
            if reply["audio_pending"] == false {
                break;
            }
        }
        assert_eq!(received, expected);
        assert!(progress.playback_status()?["audio"].is_null());
        Ok(())
    }
}
