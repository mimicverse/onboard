// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

pub mod audio;
pub mod camera;
pub mod recording;
pub mod system;
pub mod tactile;
pub mod unix_socket;

use std::{
    io::{self, Read, Write},
    os::{
        fd::{AsFd, BorrowedFd},
        unix::net::UnixStream,
    },
    path::Path,
    time::{Duration, Instant},
};

use anyhow::{Context, Result, bail, ensure};
use onboard_robot_control_sdk::{
    BodyFeedbackSample, BootTime, GimbalPitchReference, Observation, Outcome, Request,
    RequestFrame, StandbyFeedbackSample, read_observation, read_outcome,
};
use serde_json::Value;

use unix_socket::{poll_stream, remaining_ms};

#[derive(Clone)]
pub struct ControlClient {
    timeout: Duration,
}

impl ControlClient {
    pub fn new(timeout: Duration) -> Result<Self> {
        ensure!(!timeout.is_zero(), "Robot Control timeout must be positive");
        Ok(Self { timeout })
    }

    pub fn session(&self, socket: &Path) -> Result<Session> {
        let socket = connect_control(socket)?;
        Ok(Session { socket })
    }

    pub fn watch(&self, socket: &Path) -> Result<Watch<'static>> {
        self.watch_until(socket, None)
    }

    pub fn watch_until<'a>(
        &self,
        socket: &Path,
        stop: Option<BorrowedFd<'a>>,
    ) -> Result<Watch<'a>> {
        let deadline = Instant::now()
            .checked_add(self.timeout)
            .context("Robot Control timeout out of range")?;
        let mut socket = connect_control(socket)?;
        let mut end = None;
        let observation = receive_observation(&mut socket, Some(deadline), stop, &mut end)?;
        let started = match observation {
            Some(frame @ Observation::Started { .. }) => LiveStart(frame),
            None if matches!(end, Some(ObservationEnd::RecorderStopped)) => {
                bail!("Recorder stopped before observation start")
            }
            None => bail!("Robot Control closed before observation start"),
            Some(_) => bail!("Missing observation start"),
        };
        ensure!(
            !started.clock().boot.is_empty(),
            "Missing observation source clock"
        );
        Ok(Watch {
            socket,
            started,
            last_sequence: None,
            stop,
            end,
        })
    }
}

fn connect_control(socket: &Path) -> Result<UnixStream> {
    ensure!(
        socket.is_absolute(),
        "Robot Control socket path must be absolute"
    );
    unix_socket::connect(socket).context("Connect to Robot Control")
}

pub struct Session {
    socket: UnixStream,
}

pub struct PreparedRequest(RequestFrame);

#[derive(Debug)]
pub struct RequestTooLarge;

impl std::fmt::Display for RequestTooLarge {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        formatter.write_str("Robot Control request exceeds the SDK wire limit")
    }
}

impl std::error::Error for RequestTooLarge {}

impl PreparedRequest {
    pub fn encode(request: &Request) -> Result<Self> {
        Ok(Self(RequestFrame::encode(request).map_err(|error| {
            if error.kind() == io::ErrorKind::InvalidInput {
                anyhow::Error::from(RequestTooLarge)
            } else {
                error.into()
            }
        })?))
    }
}

impl Session {
    pub fn exchange(mut self, request: &Request, deadline: Instant) -> Result<(Self, Outcome)> {
        self.send_request(PreparedRequest::encode(request)?, deadline)?;
        self.receive(deadline)
    }

    /// Send one complete request at the caller's synchronized send point.
    pub fn send_request(&mut self, request: PreparedRequest, deadline: Instant) -> Result<()> {
        let mut transport = SocketIo::new(&mut self.socket, Some(deadline), None);
        request
            .0
            .write_to(&mut transport)
            .context("Write Robot Control request")
    }

    /// Send one complete request where every non-blocking socket write syscall executes inside
    /// `commit_write`, and any `WouldBlock` wait is interruptible via `stop`.
    ///
    /// Because `Session`'s Unix socket is always `O_NONBLOCK`, `commit_write` never blocks on I/O,
    /// allowing callers to establish a strict total order between state transitions (such as
    /// latching an emergency stop) and actual wire submission without holding a mutex across `poll`.
    pub fn send_request_gated<E, F>(
        &mut self,
        request: PreparedRequest,
        deadline: Instant,
        stop: Option<BorrowedFd<'_>>,
        commit_write: F,
    ) -> Result<()>
    where
        E: std::error::Error + Send + Sync + 'static,
        F: FnMut(&mut UnixStream, &[u8]) -> std::result::Result<io::Result<usize>, E>,
    {
        let mut transport = GatedSocketIo {
            socket: &mut self.socket,
            deadline: Some(deadline),
            stop,
            commit_write,
            gate_err: None,
        };
        let result = request.0.write_to(&mut transport);
        if let Some(gate_err) = transport.gate_err {
            return Err(anyhow::Error::new(gate_err));
        }
        result.context("Write Robot Control request")
    }

    pub fn receive(mut self, deadline: Instant) -> Result<(Self, Outcome)> {
        let mut transport = SocketIo::new(&mut self.socket, Some(deadline), None);
        let outcome = read_outcome(&mut transport).context("Read Robot Control reply")?;
        Ok((self, outcome))
    }
}

pub struct Watch<'a> {
    socket: UnixStream,
    started: LiveStart,
    last_sequence: Option<u64>,
    stop: Option<BorrowedFd<'a>>,
    end: Option<ObservationEnd>,
}

#[derive(Clone, Copy)]
pub enum ObservationEnd {
    SourceClosed,
    SourceIncomplete,
    RecorderStopped,
    RecorderInterrupted,
}

impl ObservationEnd {
    pub fn parse(value: &str) -> Option<Self> {
        [
            Self::SourceClosed,
            Self::SourceIncomplete,
            Self::RecorderStopped,
            Self::RecorderInterrupted,
        ]
        .into_iter()
        .find(|reason| reason.as_str() == value)
    }

    pub fn as_str(self) -> &'static str {
        match self {
            Self::SourceClosed => "source_closed",
            Self::SourceIncomplete => "source_incomplete",
            Self::RecorderStopped => "recorder_stopped",
            Self::RecorderInterrupted => "recorder_interrupted",
        }
    }
}

pub struct LiveStart(Observation);

impl LiveStart {
    fn parts(&self) -> (&str, &BootTime, u64) {
        let Observation::Started {
            binding,
            started_at,
            next_sequence,
        } = &self.0
        else {
            unreachable!("Verified observation start");
        };
        (binding, started_at, *next_sequence)
    }

    pub fn binding(&self) -> &str {
        self.parts().0
    }

    pub fn clock(&self) -> &BootTime {
        self.parts().1
    }

    pub fn next_sequence(&self) -> u64 {
        self.parts().2
    }

    pub fn observation(&self) -> &Observation {
        &self.0
    }
}

pub struct LiveEvent {
    pub observation: Observation,
    pub sequence: u64,
    pub missing: Option<[u64; 2]>,
    pub time_ns: Option<u64>,
}

/// Serialize the variant payload for presentation. The control stream itself
/// uses the SDK type, including its variant tag.
pub fn observation_payload(observation: &Observation) -> serde_json::Result<Value> {
    let Value::Object(payload) = serde_json::to_value(observation)? else {
        unreachable!("SDK observations have a variant payload");
    };
    Ok(payload
        .into_values()
        .next()
        .expect("SDK observation variant"))
}

/// Validate the source timestamps of a body sample. A withdrawal has no timestamp.
pub fn body_feedback_stamp<'a>(
    boot: &str,
    sample: Option<&'a BodyFeedbackSample>,
) -> Result<Option<&'a BootTime>> {
    let Some(sample) = sample else {
        return Ok(None);
    };
    ensure!(
        sample.first_observed_at.boot == boot
            && sample.last_observed_at.boot == boot
            && sample.valid_until.boot == boot
            && sample.first_observed_at.ns <= sample.last_observed_at.ns
            && sample.last_observed_at.ns < sample.valid_until.ns
            && sample
                .angular_velocity_rad_per_s
                .into_iter()
                .all(f64::is_finite)
            && sample.projected_gravity.into_iter().all(f64::is_finite),
        "Body feedback does not match the observation source"
    );
    Ok(Some(&sample.last_observed_at))
}

/// Validate the source timestamps of a standby sample without changing recorded time.
pub fn standby_feedback_stamp<'a>(
    boot: &str,
    sample: Option<&'a StandbyFeedbackSample>,
) -> Result<Option<&'a BootTime>> {
    let Some(sample) = sample else {
        return Ok(None);
    };
    ensure!(
        sample.started_at.boot == boot
            && sample.finished_at.boot == boot
            && sample.valid_until.boot == boot
            && sample.started_at.ns <= sample.finished_at.ns
            && sample.finished_at.ns < sample.valid_until.ns,
        "Standby feedback does not match the observation source"
    );
    Ok(Some(&sample.finished_at))
}

impl Watch<'_> {
    pub fn started(&self) -> &LiveStart {
        &self.started
    }

    pub fn end_reason(&self) -> Option<ObservationEnd> {
        self.end
    }

    pub fn next_event(&mut self) -> Result<Option<LiveEvent>> {
        let Some(observation) =
            receive_observation(&mut self.socket, None, self.stop, &mut self.end)?
        else {
            return Ok(None);
        };
        let (binding, clock, first_sequence) = self.started.parts();
        let (sequence, stamp) = match &observation {
            Observation::Feedback {
                sequence,
                finished_at,
                ..
            } => (*sequence, Some(finished_at)),
            Observation::GimbalFeedback {
                sequence,
                observed_at,
                estimate,
                body_joints_supported,
                body_joints,
                ..
            } => {
                ensure!(
                    estimate.as_ref().is_none_or(|value| {
                        value.yaw_deg.is_finite()
                            && value.pitch_deg.is_finite()
                            && value.yaw_rate_deg_per_s.is_finite()
                    }),
                    "Invalid Gimbal pose estimate"
                );
                ensure!(
                    body_joints.as_ref().is_none_or(|joints| {
                        *body_joints_supported == Some(true)
                            && estimate.as_ref().is_some_and(|pose| {
                                pose.pitch_reference == Some(GimbalPitchReference::CommandCenter)
                            })
                            && joints.valid_until.boot == observed_at.boot
                            && joints.valid_until.ns > observed_at.ns
                            && [
                                joints.roll_deg,
                                joints.roll_rate_deg_per_s,
                                joints.yaw_target_deg,
                                joints.pitch_target_deg,
                                joints.roll_target_deg,
                            ]
                            .into_iter()
                            .all(f32::is_finite)
                    }),
                    "Invalid Gimbal body joint feedback"
                );
                (*sequence, Some(observed_at))
            }
            Observation::BodyFeedback {
                sequence,
                binding: actual,
                sample,
            } => {
                ensure!(
                    actual == binding,
                    "Body feedback does not match the observation source"
                );
                (
                    *sequence,
                    body_feedback_stamp(&clock.boot, sample.as_ref())?,
                )
            }
            Observation::StandbyFeedback {
                sequence,
                binding: actual,
                sample,
            } => {
                ensure!(
                    actual == binding,
                    "Standby feedback does not match the observation source"
                );
                (
                    *sequence,
                    standby_feedback_stamp(&clock.boot, sample.as_ref())?,
                )
            }
            Observation::TeachingFeedback {
                sequence,
                binding: actual,
                started_at,
                finished_at,
                ..
            } => {
                ensure!(
                    actual == binding
                        && started_at.boot == clock.boot
                        && finished_at.ns >= started_at.ns,
                    "Teaching feedback does not match the observation source"
                );
                (*sequence, Some(finished_at))
            }
            Observation::TeachingEnded {
                sequence,
                binding: actual,
                ended_at,
                ..
            } => {
                ensure!(
                    actual == binding,
                    "Teaching end does not match the observation source"
                );
                (*sequence, Some(ended_at))
            }
            Observation::Receipt {
                sequence,
                reported_at,
                ..
            } => (*sequence, Some(reported_at)),
            Observation::Started { .. } => bail!("Unexpected Robot Control observation"),
        };
        let missing = observation_gap(
            &clock.boot,
            Some(stamp.map_or(clock.boot.as_str(), |stamp| stamp.boot.as_str())),
            first_sequence,
            self.last_sequence,
            sequence,
        )?;
        let time_ns = stamp.map(|stamp| stamp.ns);
        self.last_sequence = Some(sequence);
        Ok(Some(LiveEvent {
            observation,
            sequence,
            missing,
            time_ns,
        }))
    }
}

fn receive_observation(
    socket: &mut UnixStream,
    deadline: Option<Instant>,
    stop: Option<BorrowedFd<'_>>,
    end: &mut Option<ObservationEnd>,
) -> Result<Option<Observation>> {
    if end.is_some() {
        return Ok(None);
    }
    let mut transport = SocketIo::new(socket, deadline, stop);
    let result = read_observation(&mut transport);
    if transport.stopped {
        *end = Some(ObservationEnd::RecorderStopped);
        return Ok(None);
    }
    match result {
        Ok(Some(observation)) => Ok(Some(observation)),
        Ok(None) => {
            *end = Some(ObservationEnd::SourceClosed);
            Ok(None)
        }
        Err(error) if error.kind() == io::ErrorKind::UnexpectedEof => {
            *end = Some(ObservationEnd::SourceIncomplete);
            Err(error).context("Incomplete Robot Control observation")
        }
        Err(error) => Err(error).context("Read Robot Control observation"),
    }
}

struct SocketIo<'a> {
    socket: &'a mut UnixStream,
    deadline: Option<Instant>,
    stop: Option<BorrowedFd<'a>>,
    stopped: bool,
}

impl<'a> SocketIo<'a> {
    fn new(
        socket: &'a mut UnixStream,
        deadline: Option<Instant>,
        stop: Option<BorrowedFd<'a>>,
    ) -> Self {
        Self {
            socket,
            deadline,
            stop,
            stopped: false,
        }
    }

    fn check_stop(&mut self, events: libc::c_short, timeout: i32) -> io::Result<()> {
        if poll_stream(self.socket.as_fd(), events, self.stop, timeout)? {
            self.stopped = true;
            return Err(io::ErrorKind::ConnectionAborted.into());
        }
        Ok(())
    }

    fn timeout(&self) -> io::Result<i32> {
        remaining_ms(self.deadline, "Robot Control I/O timed out")
            .map_err(|error| io::Error::new(io::ErrorKind::TimedOut, error))
    }
}

impl Read for SocketIo<'_> {
    fn read(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
        loop {
            let timeout = self.timeout()?;
            if self.stop.is_some() {
                self.check_stop(0, 0)?;
            }
            match self.socket.read(buffer) {
                Err(error) if error.kind() == io::ErrorKind::WouldBlock => {
                    self.check_stop(libc::POLLIN, timeout)?;
                }
                result => return result,
            }
        }
    }
}

impl Write for SocketIo<'_> {
    fn write(&mut self, buffer: &[u8]) -> io::Result<usize> {
        loop {
            let timeout = self.timeout()?;
            match self.socket.write(buffer) {
                Err(error) if error.kind() == io::ErrorKind::WouldBlock => {
                    self.check_stop(libc::POLLOUT, timeout)?;
                }
                result => return result,
            }
        }
    }

    fn flush(&mut self) -> io::Result<()> {
        self.socket.flush()
    }
}

struct GatedSocketIo<'a, E, F> {
    socket: &'a mut UnixStream,
    deadline: Option<Instant>,
    stop: Option<BorrowedFd<'a>>,
    commit_write: F,
    gate_err: Option<E>,
}

impl<E, F> Write for GatedSocketIo<'_, E, F>
where
    F: FnMut(&mut UnixStream, &[u8]) -> std::result::Result<io::Result<usize>, E>,
{
    fn write(&mut self, buffer: &[u8]) -> io::Result<usize> {
        loop {
            let timeout = remaining_ms(self.deadline, "Robot Control I/O timed out")
                .map_err(|error| io::Error::new(io::ErrorKind::TimedOut, error))?;
            match (self.commit_write)(self.socket, buffer) {
                Err(gate_err) => {
                    self.gate_err = Some(gate_err);
                    return Err(io::Error::new(
                        io::ErrorKind::ConnectionAborted,
                        "Write aborted by commit gate",
                    ));
                }
                Ok(Err(error)) if error.kind() == io::ErrorKind::WouldBlock => {
                    if poll_stream(self.socket.as_fd(), libc::POLLOUT, self.stop, timeout)? {
                        if let Err(gate_err) = (self.commit_write)(self.socket, &[]) {
                            self.gate_err = Some(gate_err);
                        }
                        return Err(io::Error::new(
                            io::ErrorKind::ConnectionAborted,
                            "Write aborted while waiting for socket readiness",
                        ));
                    }
                }
                Ok(result) => return result,
            }
        }
    }

    fn flush(&mut self) -> io::Result<()> {
        self.socket.flush()
    }
}

/// Format `bytes` as lowercase hexadecimal without per-byte allocations.
pub fn hex_lower(bytes: &[u8]) -> String {
    use std::fmt::Write as _;
    let mut text = String::with_capacity(bytes.len() * 2);
    for byte in bytes {
        write!(text, "{byte:02x}").expect("writing to String cannot fail");
    }
    text
}

/// Validate the clock and sequence of a frame against the subscribed source.
pub fn observation_gap(
    boot_id: &str,
    frame_boot: Option<&str>,
    first_sequence: u64,
    last_sequence: Option<u64>,
    sequence: u64,
) -> Result<Option<[u64; 2]>> {
    ensure!(
        frame_boot == Some(boot_id),
        "Observation timestamp does not identify the subscription source clock"
    );
    let expected = last_sequence.map_or(Some(first_sequence), |last| last.checked_add(1));
    let next = expected.context("Observation sequence exhausted")?;
    ensure!(sequence >= next, "Observation sequence went backwards");
    Ok((sequence > next).then(|| [next, sequence - 1]))
}

#[cfg(test)]
mod tests {
    use super::{PreparedRequest, RequestTooLarge, observation_gap};
    use onboard_robot_control_sdk::{MAX_REQUEST_JSON_BYTES, Request};
    use serde_json::Value;

    #[test]
    fn accepts_the_last_json_byte_the_provider_can_receive() {
        let request = |bytes| Request::QueryMode {
            binding: "x".repeat(bytes),
            mode: "test".into(),
        };
        let fixed = serde_json::to_vec(&request(0)).unwrap().len();
        assert!(PreparedRequest::encode(&request(MAX_REQUEST_JSON_BYTES - fixed)).is_ok());
        let request = request(MAX_REQUEST_JSON_BYTES - fixed + 1);
        assert!(
            PreparedRequest::encode(&request)
                .err()
                .unwrap()
                .is::<RequestTooLarge>()
        );
    }

    #[test]
    fn preserves_zero_and_the_full_unsigned_sequence_range() {
        let mut last_sequence = None;
        let mut observe = |text| {
            let sequence = serde_json::from_str::<Value>(text)
                .unwrap()
                .as_u64()
                .unwrap();
            let gap = observation_gap("test-boot", Some("test-boot"), 0, last_sequence, sequence)?;
            last_sequence = Some(sequence);
            Ok::<_, anyhow::Error>((sequence, gap))
        };
        assert_eq!(observe("0").unwrap(), (0, None));
        assert_eq!(
            observe("4294967297").unwrap(),
            (4_294_967_297, Some([1, 4_294_967_296]))
        );
        assert!(observe("4294967297").is_err());
        assert_eq!(
            observe("18446744073709551615").unwrap(),
            (u64::MAX, Some([4_294_967_298, u64::MAX - 1]))
        );
        assert!(observe("18446744073709551615").is_err());
    }
}
