// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use std::{
    collections::BTreeSet,
    fs, io,
    io::Write,
    os::{
        fd::{AsFd, AsRawFd, BorrowedFd},
        unix::net::{UnixListener, UnixStream},
    },
    path::{Path, PathBuf},
    sync::{
        Arc, Mutex,
        mpsc::{self, SyncSender, TrySendError},
    },
    thread::{self, JoinHandle},
    time::{Duration, Instant},
};

use anyhow::{Context, Result, ensure};
use onboard_operator_client::{
    ControlClient, ObservationEnd,
    recording::{self, Finish, Quiescence, Request},
    unix_socket,
};

use serde_json::value::RawValue;

use crate::{
    archive::{parent_dir, sync_directory},
    capture::{self, EventKind},
    inspection::{self, ArchiveEntry},
    playback, stop,
};

type Response = recording::Response<Box<RawValue>>;

const MAX_INDEXED_ENDS: usize = recording::RESPONSE_LIMIT / size_of::<u64>();

pub struct Config<'a> {
    pub endpoint: &'a Path,
    pub directory: &'a Path,
    pub observations: &'a Path,
    pub peer_uid: u32,
    pub timeout: Duration,
    pub max_waypoint_bytes: usize,
}

struct Active {
    id: u64,
    stop: Option<UnixStream>,
    worker: Capture,
    finish: Option<Finish>,
    binding: Option<String>,
    teaching: Arc<Mutex<TeachingIndex>>,
}

#[derive(Default)]
struct TeachingIndex {
    pending: BTreeSet<u64>,
    ends: BTreeSet<u64>,
    overflow: bool,
}

impl TeachingIndex {
    fn observe(&mut self, grant: u64, ended: bool) {
        let (previous, current) = if ended {
            (&mut self.pending, &mut self.ends)
        } else {
            (&mut self.ends, &mut self.pending)
        };
        if previous.remove(&grant) || previous.len() + current.len() < MAX_INDEXED_ENDS {
            current.insert(grant);
        } else if !current.contains(&grant) {
            self.overflow = true;
        }
    }

    fn is_empty(&self) -> bool {
        !self.overflow && self.pending.is_empty() && self.ends.is_empty()
    }
}

enum Capture {
    Running(JoinHandle<Result<()>>),
    Finished,
}

struct Service<'a> {
    config: Config<'a>,
    operator: ControlClient,
    active: Option<Active>,
    quiescing: bool,
    archive_reads: SyncSender<ArchiveRead>,
}

struct ArchiveRead {
    path: PathBuf,
    read: ReadArchive,
    stream: UnixStream,
    deadline: Instant,
}

enum ReadArchive {
    Command(Request),
    Settlement { id: u64, finish: Option<Finish> },
}

pub fn serve(config: Config<'_>) -> Result<()> {
    ensure!(
        [config.endpoint, config.directory, config.observations]
            .iter()
            .all(|path| path.is_absolute())
            && config.endpoint != config.observations,
        "Recorder requires distinct absolute socket paths and an absolute archive directory"
    );
    ensure!(
        fs::symlink_metadata(config.directory)?.is_dir(),
        "Recorder requires an existing archive directory"
    );
    ensure!(
        (2..=recording::RESPONSE_LIMIT - 32).contains(&config.max_waypoint_bytes),
        "Invalid Recorder waypoint byte budget"
    );
    let operator = ControlClient::new(config.timeout)?;
    let shutdown = stop::signal()?;
    let listener = UnixListener::bind(config.endpoint).context("Bind Recorder control socket")?;
    listener.set_nonblocking(true)?;
    let (archive_reads, reads) = mpsc::sync_channel::<ArchiveRead>(1);
    let max_waypoint_bytes = config.max_waypoint_bytes;
    thread::Builder::new()
        .name("recorder-archive-read".into())
        .spawn(move || {
            for mut read in reads {
                if Instant::now() < read.deadline
                    && let Err(error) = answer(
                        &mut read.stream,
                        read.deadline,
                        read_archive(&read.path, read.read, max_waypoint_bytes, read.deadline),
                    )
                {
                    eprintln!("Recorder archive response: {error:#}");
                }
            }
        })?;
    let mut service = Service {
        config,
        operator,
        active: None,
        quiescing: false,
        archive_reads,
    };
    // SAFETY: geteuid takes no arguments and borrows no memory.
    let service_uid = unsafe { libc::geteuid() };
    while let Some(stream) = next_connection(&listener, shutdown.as_fd())? {
        let Ok(uid) = unix_socket::peer_uid(&stream) else {
            continue;
        };
        let manager = uid == service_uid && uid != service.config.peer_uid;
        if (uid == service.config.peer_uid || manager)
            && let Err(error) = service.accept(stream, manager)
        {
            eprintln!("Recorder control connection: {error:#}");
        }
    }
    service.shutdown()
}

fn next_connection(
    listener: &UnixListener,
    shutdown: BorrowedFd<'_>,
) -> io::Result<Option<UnixStream>> {
    let mut descriptors = [
        libc::pollfd {
            fd: listener.as_raw_fd(),
            events: libc::POLLIN,
            revents: 0,
        },
        libc::pollfd {
            fd: shutdown.as_raw_fd(),
            events: libc::POLLIN,
            revents: 0,
        },
    ];
    loop {
        // SAFETY: Both descriptors are borrowed and the array is writable for the call.
        if unsafe {
            libc::poll(
                descriptors.as_mut_ptr(),
                descriptors.len() as libc::nfds_t,
                -1,
            )
        } < 0
        {
            let error = io::Error::last_os_error();
            if error.kind() == io::ErrorKind::Interrupted {
                continue;
            }
            return Err(error);
        }
        if descriptors[1].revents & libc::POLLIN != 0 {
            return Ok(None);
        }
        match listener.accept() {
            Ok((peer, _)) => return Ok(Some(peer)),
            Err(error)
                if matches!(
                    error.kind(),
                    io::ErrorKind::WouldBlock
                        | io::ErrorKind::Interrupted
                        | io::ErrorKind::ConnectionAborted
                        | io::ErrorKind::ConnectionReset
                ) => {}
            Err(error)
                if matches!(
                    error.raw_os_error(),
                    Some(libc::EMFILE | libc::ENFILE | libc::ENOBUFS | libc::ENOMEM)
                ) =>
            {
                std::thread::sleep(Duration::from_millis(20));
            }
            Err(error) => return Err(error),
        }
    }
}

impl Service<'_> {
    fn accept(&mut self, mut stream: UnixStream, manager: bool) -> Result<()> {
        stream.set_nonblocking(true)?;
        let deadline = Instant::now()
            .checked_add(self.config.timeout)
            .context("Recorder timeout out of range")?;
        let request = recording::read_request(&mut stream, deadline)?;
        if let Request::Quiesce { id, finish } = request {
            if !manager {
                return answer(
                    &mut stream,
                    deadline,
                    Err(anyhow::anyhow!(
                        "Recorder quiesce requires a service UID distinct from the client UID"
                    )),
                );
            }
            self.reap();
            return self.quiesce(stream, deadline, id, finish);
        }
        if manager {
            return answer(
                &mut stream,
                deadline,
                Err(anyhow::anyhow!("Recorder request requires the client UID")),
            );
        }
        self.reap();
        let id = match &request {
            Request::Quiesce { .. } => unreachable!(),
            Request::Start { id }
            | Request::Stop { id }
            | Request::StopTeaching { id, .. }
            | Request::Inspect { id }
            | Request::Waypoints { id, .. } => *id,
        };
        // A completed rename may be visible while the capture is still syncing its directory.
        if self
            .active
            .as_ref()
            .is_some_and(|active| active.id == id && matches!(active.worker, Capture::Running(_)))
        {
            return answer(&mut stream, deadline, self.handle(request, deadline));
        }
        let path = match self
            .directory(id)
            .and_then(|directory| archive_file(&directory))
        {
            Ok(path) => path,
            Err(error) => return answer(&mut stream, deadline, Err(error)),
        };
        if let Some(path) = path {
            return self.read_archive(path, ReadArchive::Command(request), stream, deadline);
        }
        answer(&mut stream, deadline, self.handle(request, deadline))
    }

    fn read_archive(
        &self,
        path: PathBuf,
        read: ReadArchive,
        stream: UnixStream,
        deadline: Instant,
    ) -> Result<()> {
        match self.archive_reads.try_send(ArchiveRead {
            path,
            read,
            stream,
            deadline,
        }) {
            Ok(()) => Ok(()),
            Err(TrySendError::Full(mut read)) => {
                let response = match read.read {
                    ReadArchive::Settlement { id, .. } => waiting(id),
                    ReadArchive::Command(_) => Response::Busy,
                };
                answer(&mut read.stream, deadline, Ok(response))
            }
            Err(TrySendError::Disconnected(mut read)) => answer(
                &mut read.stream,
                deadline,
                Err(anyhow::anyhow!("Recorder archive reader is unavailable")),
            ),
        }
    }

    fn handle(&mut self, request: Request, deadline: Instant) -> Result<Response> {
        match request {
            Request::Quiesce { .. } => unreachable!(),
            Request::Start { id } => self.start(id, deadline),
            Request::Stop { id } => self.stop(id, None),
            Request::StopTeaching { id, binding, grant } => self.stop(id, Some((&binding, grant))),
            Request::Inspect { id } => self.status(id),
            Request::Waypoints { .. } => anyhow::bail!("No sealed archive for this recording"),
        }
    }

    fn start(&mut self, id: u64, deadline: Instant) -> Result<Response> {
        let directory = self.directory(id)?;
        if directory.try_exists()? {
            return self.status(id);
        }
        ensure!(!self.quiescing, "Recorder admission is closed");
        if self
            .active
            .as_ref()
            .is_some_and(|active| matches!(active.worker, Capture::Running(_)))
        {
            return Ok(Response::Busy);
        }
        fs::create_dir(&directory).context("Reserve recording ID")?;
        let (stop, stopped) = UnixStream::pair()?;
        let (ready, started) = mpsc::sync_channel(1);
        let operator = self.operator.clone();
        let observation = self.config.observations.to_owned();
        let teaching = Arc::new(Mutex::new(TeachingIndex::default()));
        let recorded = Arc::clone(&teaching);
        let worker = thread::Builder::new()
            .name("recorder-capture".into())
            .spawn(move || {
                sync_directory(parent_dir(&directory))?;
                capture::record_until(
                    &operator,
                    &observation,
                    capture::Stop::Service(&stopped),
                    &directory.join("observations.mcap"),
                    |binding| {
                        let _ = ready.send(binding.to_owned());
                    },
                    |grant, ended| {
                        recorded
                            .lock()
                            .expect("Recorded teaching grants")
                            .observe(grant, ended);
                    },
                )
            })?;
        self.active = Some(Active {
            id,
            stop: Some(stop),
            worker: Capture::Running(worker),
            finish: None,
            binding: None,
            teaching,
        });
        let active = self.active.as_mut().expect("Started capture worker");
        match started.recv_timeout(deadline.saturating_duration_since(Instant::now())) {
            Ok(binding) => {
                active.binding = Some(binding);
                Ok(Response::Recording)
            }
            Err(_) => {
                drop(active.stop.take());
                Ok(Response::Failed)
            }
        }
    }

    fn stop(&mut self, id: u64, teaching: Option<(&str, u64)>) -> Result<Response> {
        let Some(active) = self
            .active
            .as_mut()
            .filter(|active| active.id == id && matches!(active.worker, Capture::Running(_)))
        else {
            return self.status(id);
        };
        let requested = teaching.map(|(binding, grant)| Finish::Teaching {
            binding: binding.into(),
            grant,
        });
        if !self.quiescing {
            return active.request_stop(requested, false);
        }
        let finish = requested
            .or_else(|| active.finish.clone())
            .context("Recorder is awaiting a managed settlement request")?;
        active.request_stop(Some(finish), true)
    }

    fn status(&self, id: u64) -> Result<Response> {
        let directory = self.directory(id)?;
        if let Some(active) = self
            .active
            .as_ref()
            .filter(|active| active.id == id && matches!(active.worker, Capture::Running(_)))
        {
            return Ok(if active.stop.is_some() {
                Response::Recording
            } else {
                Response::Stopping
            });
        }
        Ok(if directory.try_exists()? {
            Response::Failed
        } else {
            Response::Absent
        })
    }

    fn directory(&self, id: u64) -> Result<PathBuf> {
        ensure!(id > 0, "Recording ID must be positive");
        Ok(self.config.directory.join(id.to_string()))
    }

    fn quiesce(
        &mut self,
        mut stream: UnixStream,
        deadline: Instant,
        expected_id: Option<u64>,
        finish: Option<Finish>,
    ) -> Result<()> {
        self.quiescing = true;
        if expected_id.is_none() && finish.is_some() {
            return answer(
                &mut stream,
                deadline,
                Err(anyhow::anyhow!("Settlement requires the recording ID")),
            );
        }
        let (id, finish) = if let Some(active) = &mut self.active {
            if expected_id.is_some_and(|expected| expected != active.id) {
                return answer(
                    &mut stream,
                    deadline,
                    Err(anyhow::anyhow!("Recorder has another recording ID")),
                );
            }
            let id = active.id;
            if let Err(error) = active.check_finish(finish.as_ref()) {
                return answer(&mut stream, deadline, Err(error));
            }
            let finish = active.finish.clone().or(finish);
            if matches!(active.worker, Capture::Running(_)) {
                let result = match finish {
                    Some(finish) => active.request_stop(Some(finish), true),
                    None => Ok(waiting(id)),
                };
                return answer(&mut stream, deadline, result.map(|_| waiting(id)));
            }
            (id, finish)
        } else if let Some(id) = expected_id {
            (id, finish)
        } else {
            return answer(&mut stream, deadline, Ok(drained(None)));
        };

        let archive = self
            .directory(id)
            .and_then(|directory| archive_file(&directory));
        match archive {
            Ok(Some(path)) => self.read_archive(
                path,
                ReadArchive::Settlement { id, finish },
                stream,
                deadline,
            ),
            Ok(None) => answer(
                &mut stream,
                deadline,
                Ok(incomplete(id, "archive_unavailable")),
            ),
            Err(error) => answer(&mut stream, deadline, Err(error)),
        }
    }

    fn reap(&mut self) {
        if let Some(active) = &mut self.active
            && matches!(&active.worker, Capture::Running(worker) if worker.is_finished())
        {
            complete(active);
        }
    }

    fn shutdown(&mut self) -> Result<()> {
        self.quiescing = true;
        self.reap();
        if let Some(active) = &mut self.active
            && matches!(active.worker, Capture::Running(_))
        {
            drop(active.stop.take());
            complete(active);
            anyhow::bail!(
                "Recorder stopped while recording {} still required managed settlement",
                active.id
            );
        }
        Ok(())
    }
}

impl Active {
    fn check_finish(&self, finish: Option<&Finish>) -> Result<()> {
        if let (Some(expected), Some(requested)) = (self.finish.as_ref(), finish) {
            ensure!(
                expected == requested,
                "Recorder already has another settlement request"
            );
        }
        Ok(())
    }

    fn request_stop(&mut self, finish: Option<Finish>, managed: bool) -> Result<Response> {
        self.check_finish(finish.as_ref())?;
        if self.stop.is_none() {
            return Ok(Response::Stopping);
        }
        let index = self.teaching.lock().expect("Recorded teaching grants");
        match &finish {
            Some(Finish::Teaching { binding, grant }) => {
                ensure!(
                    self.binding.as_ref() == Some(binding),
                    "Recording has another observation binding"
                );
                ensure!(
                    (!managed && index.ends.contains(grant)) || !index.overflow,
                    "Recorder teaching index is full"
                );
                if !index.ends.contains(grant) || (managed && !index.pending.is_empty()) {
                    return Ok(Response::AwaitingTeachingEnd);
                }
            }
            Some(Finish::Recording) if !index.is_empty() => {
                return Ok(Response::AwaitingTeachingEnd);
            }
            _ => {}
        }
        if let Some(mut stop) = self.stop.take()
            && let Err(error) = stop.write_all(&[1])
            && error.kind() != io::ErrorKind::BrokenPipe
        {
            return Err(error.into());
        }
        self.finish = finish;
        Ok(Response::Stopping)
    }
}

fn complete(active: &mut Active) {
    let Capture::Running(worker) = std::mem::replace(&mut active.worker, Capture::Finished) else {
        return;
    };
    match worker.join() {
        Ok(Ok(())) => {}
        Ok(Err(error)) => eprintln!("Recording {}: {error:#}", active.id),
        Err(_) => eprintln!("Recording {} stopped unexpectedly", active.id),
    }
}

fn answer(stream: &mut UnixStream, deadline: Instant, result: Result<Response>) -> Result<()> {
    let response = match result {
        Ok(response) => response,
        Err(error) => {
            eprintln!("Recorder command: {error:#}");
            Response::Rejected(error.to_string())
        }
    };
    recording::write_response(stream, deadline, &response)
}

fn waiting(id: u64) -> Response {
    Response::Quiescence(Quiescence::Waiting { id })
}

fn drained(id: Option<u64>) -> Response {
    Response::Quiescence(Quiescence::Drained { id })
}

fn incomplete(id: u64, reason: &str) -> Response {
    Response::Quiescence(Quiescence::Incomplete {
        id,
        reason: reason.into(),
    })
}

fn read_archive(
    path: &Path,
    read: ReadArchive,
    max_waypoint_bytes: usize,
    deadline: Instant,
) -> Result<Response> {
    let deadline = Some(deadline);
    let response = match read {
        ReadArchive::Command(Request::Waypoints { binding, grant, .. }) => Response::Waypoints(
            playback::waypoints(path, &binding, grant, None, max_waypoint_bytes, deadline)?,
        ),
        ReadArchive::Command(Request::StopTeaching { binding, grant, .. }) => {
            let (summary, matched, _) =
                inspect_recording(path, Some((&binding, grant)), false, deadline)?;
            ensure!(
                matched,
                "Capture lacks the provider teaching end for this binding and grant"
            );
            Response::Archived(serde_json::to_value(summary)?)
        }
        ReadArchive::Command(_) => Response::Archived(serde_json::to_value(
            inspection::inspect_archive(path, false, deadline, |_| Ok(()))?,
        )?),
        ReadArchive::Settlement { id, finish } => {
            let teaching = match &finish {
                Some(Finish::Teaching { binding, grant }) => Some((binding.as_str(), *grant)),
                _ => None,
            };
            let (summary, _, coverage_failure) = inspect_recording(path, teaching, true, deadline)?;
            match summary.capture_end_reason() {
                Some(reason) if reason == ObservationEnd::RecorderStopped.as_str() => {
                    if let Some(reason) = coverage_failure {
                        incomplete(id, reason)
                    } else {
                        drained(Some(id))
                    }
                }
                Some(reason) => incomplete(id, reason),
                None => incomplete(id, "capture_end_unconfirmed"),
            }
        }
    };
    // Reestablish durability from the archive after a failed sync or a service restart.
    let directory = parent_dir(path);
    inspection::check_deadline(deadline)?;
    sync_directory(directory)?;
    inspection::check_deadline(deadline)?;
    sync_directory(parent_dir(directory))?;
    Ok(response)
}

fn inspect_recording(
    path: &Path,
    teaching: Option<(&str, u64)>,
    settlement: bool,
    deadline: Option<Instant>,
) -> Result<(inspection::Summary, bool, Option<&'static str>)> {
    let mut matched = false;
    let mut index = TeachingIndex::default();
    let mut coverage = teaching
        .filter(|_| settlement)
        .map(|(binding, grant)| playback::TeachingCoverage::new(binding, grant));
    let mut invalid_coverage = false;
    let summary = inspection::inspect_archive(path, false, deadline, |entry| {
        if let ArchiveEntry::Message(_, _, _, Some(event)) = entry {
            match event.kind {
                EventKind::TeachingEnded { grant, .. } => {
                    matched |= teaching.is_some_and(|(binding, expected)| {
                        expected == grant && event.payload["binding"].as_str() == Some(binding)
                    });
                    if settlement {
                        index.observe(grant, true);
                    }
                }
                EventKind::TeachingFeedback { grant, .. } if settlement => {
                    index.observe(grant, false)
                }
                _ => {}
            }
            if let Some(coverage) = &mut coverage {
                invalid_coverage |= coverage.observe(event).is_err();
            }
        }
        Ok(())
    })?;
    let failure = if index.overflow {
        Some("teaching_coverage_unconfirmed")
    } else if !index.pending.is_empty()
        || (teaching.is_none() && !index.is_empty())
        || (coverage.is_some() && !matched)
    {
        Some("teaching_end_unconfirmed")
    } else if coverage.is_some_and(|coverage| invalid_coverage || coverage.complete().is_err()) {
        Some("teaching_coverage_incomplete")
    } else {
        None
    };
    Ok((summary, matched, failure))
}

fn archive_file(directory: &Path) -> Result<Option<PathBuf>> {
    match fs::symlink_metadata(directory) {
        Ok(metadata) => ensure!(metadata.is_dir(), "Invalid recording directory"),
        Err(error) if error.kind() == io::ErrorKind::NotFound => return Ok(None),
        Err(error) => return Err(error.into()),
    }
    let path = directory.join("observations.mcap");
    match fs::symlink_metadata(&path) {
        Ok(metadata) => {
            ensure!(metadata.is_file(), "Invalid recording archive");
            Ok(Some(path))
        }
        Err(error) if error.kind() == io::ErrorKind::NotFound => Ok(None),
        Err(error) => Err(error.into()),
    }
}
