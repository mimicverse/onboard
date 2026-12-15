// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use std::{
    collections::BTreeSet,
    fs, io,
    path::{Path, PathBuf},
    sync::{Arc, Condvar, Mutex},
    thread,
    time::{Duration, Instant},
};

use anyhow::{Context, Result, ensure};
use bytes::Bytes;
use onboard_operator_client::{ControlClient, observation_payload};
use onboard_robot_control_sdk::{
    BodyFeedbackSample, JointObservation, Observation, StandbyFeedbackSample,
};
use serde::Serialize;
use serde_json::{Value, json};
use tokio::sync::mpsc;

use crate::server::StreamSlot;

type Latest = Arc<Mutex<Option<Stream>>>;
pub(super) type Notifier = Arc<(Mutex<u64>, Condvar)>;

const STREAM_MIN_INTERVAL: Duration = Duration::from_millis(20);
const STREAM_HEARTBEAT: Duration = Duration::from_millis(500);
const GIMBAL_RECEIVE_WINDOW: Duration = Duration::from_millis(1500);
const EXPECTED_BODY_RETRY_INTERVAL: Duration = Duration::from_secs(2);
const WORLD_POSE_ACTIVE_TTL: Duration = Duration::from_secs(2);
const WORLD_POSE_STALE_WINDOW: Duration = Duration::from_millis(2000);
const WORLD_POSE_FIRST_SAMPLE_WAIT: Duration = Duration::from_millis(150);

pub type ExpectedBodyProbe =
    Arc<dyn Fn(Instant) -> Option<(String, BTreeSet<String>)> + Send + Sync>;

#[derive(Default)]
pub struct ExpectedBodyState {
    current: Option<(String, BTreeSet<String>)>,
    probe: Option<ExpectedBodyProbe>,
    last_probe_at: Option<Instant>,
    retry_interval: Option<Duration>,
    in_flight: bool,
}

#[derive(Clone, Debug, PartialEq, Eq)]
struct WorldPoseSourceIdentity {
    binding: String,
    socket_id: Option<(u64, u64, i64, i64)>,
}

struct WorldPoseCache {
    latest: Option<Value>,
    source_identity: Option<WorldPoseSourceIdentity>,
    generation: u64,
    last_sampled_ns: Option<u64>,
    last_changed_at: Option<Instant>,
    was_fresh: bool,
    poll_seq: u64,
    active_until: Option<Instant>,
    stopping: bool,
}

impl WorldPoseCache {
    fn new() -> Self {
        Self {
            latest: None,
            source_identity: None,
            generation: 0,
            last_sampled_ns: None,
            last_changed_at: None,
            was_fresh: false,
            poll_seq: 0,
            active_until: None,
            stopping: false,
        }
    }

    fn ingest(
        &mut self,
        pose: Option<crate::model::PoseSample>,
        stale_window: Duration,
        now: Instant,
    ) -> bool {
        self.poll_seq = self.poll_seq.wrapping_add(1);
        let mut changed = false;
        match pose {
            Some((value, socket_id)) => {
                let sampled_ns = value.get("sampled_at_ns").and_then(Value::as_u64);
                let binding = value
                    .get("binding")
                    .and_then(Value::as_str)
                    .unwrap_or_default()
                    .to_owned();
                let next_identity = WorldPoseSourceIdentity { binding, socket_id };
                match sampled_ns {
                    None => {
                        changed |= self.latest.take().is_some();
                    }
                    Some(curr)
                        if self
                            .source_identity
                            .as_ref()
                            .is_none_or(|prev| prev != &next_identity) =>
                    {
                        self.generation = self.generation.saturating_add(1);
                        self.source_identity = Some(next_identity);
                        self.last_sampled_ns = Some(curr);
                        self.last_changed_at = Some(now);
                        self.latest = Some(value);
                        changed = true;
                    }
                    Some(curr) => match self.last_sampled_ns {
                        Some(prev) if curr < prev => {
                            changed |= self.latest.take().is_some() || self.was_fresh;
                        }
                        Some(prev) if curr == prev => {
                            if self.latest.is_none() {
                                self.latest = Some(value);
                                changed = true;
                            }
                        }
                        _ => {
                            self.last_sampled_ns = Some(curr);
                            self.last_changed_at = Some(now);
                            self.latest = Some(value);
                            changed = true;
                        }
                    },
                }
            }
            None => {
                changed |= self.latest.take().is_some();
            }
        }
        let now_fresh = self.latest.is_some()
            && self
                .last_changed_at
                .is_some_and(|at| now.saturating_duration_since(at) < stale_window);
        if now_fresh != self.was_fresh {
            self.was_fresh = now_fresh;
            changed = true;
        }
        changed
    }

    fn read_at(&self, stale_window: Duration, now: Instant) -> (Option<Value>, bool, u64, u64) {
        match (&self.latest, self.last_changed_at) {
            (Some(value), Some(changed_at)) => {
                let remaining =
                    stale_window.saturating_sub(now.saturating_duration_since(changed_at));
                let valid_for_ms = u64::try_from(remaining.as_millis()).unwrap_or(u64::MAX);
                (
                    Some(value.clone()),
                    valid_for_ms > 0,
                    valid_for_ms,
                    self.generation,
                )
            }
            _ => (None, false, 0, self.generation),
        }
    }
}

pub struct WorldPoseFeed {
    stale_window: Duration,
    cache: Arc<(Mutex<WorldPoseCache>, Condvar)>,
    worker: Mutex<Option<thread::JoinHandle<()>>>,
}

impl WorldPoseFeed {
    pub fn start(model: Arc<crate::model::Model>, notifier: Notifier) -> Result<Self> {
        Self::start_with_reader(
            WORLD_POSE_STALE_WINDOW,
            STREAM_MIN_INTERVAL,
            Arc::new(move |deadline| model.read_pose_sample(deadline)),
            notifier,
        )
    }

    fn start_with_reader(
        stale_window: Duration,
        poll_interval: Duration,
        reader: Arc<dyn Fn(Instant) -> Option<crate::model::PoseSample> + Send + Sync>,
        notifier: Notifier,
    ) -> Result<Self> {
        let cache = Arc::new((Mutex::new(WorldPoseCache::new()), Condvar::new()));
        let worker_cache = Arc::clone(&cache);
        let handle = thread::Builder::new()
            .name("world-pose-feed".into())
            .spawn(move || {
                loop {
                    {
                        let mut guard = worker_cache
                            .0
                            .lock()
                            .unwrap_or_else(|poisoned| poisoned.into_inner());
                        while !guard.stopping
                            && guard
                                .active_until
                                .is_none_or(|until| Instant::now() >= until)
                        {
                            guard = worker_cache
                                .1
                                .wait(guard)
                                .unwrap_or_else(|poisoned| poisoned.into_inner());
                        }
                        if guard.stopping {
                            return;
                        }
                    }
                    let tick = Instant::now();
                    let pose = reader(Instant::now() + Duration::from_millis(100));
                    let changed = {
                        let mut guard = worker_cache
                            .0
                            .lock()
                            .unwrap_or_else(|poisoned| poisoned.into_inner());
                        let changed = guard.ingest(pose, stale_window, Instant::now());
                        worker_cache.1.notify_all();
                        changed
                    };
                    if changed {
                        notify(&notifier);
                    }
                    let elapsed = tick.elapsed();
                    if elapsed < poll_interval {
                        let guard = worker_cache
                            .0
                            .lock()
                            .unwrap_or_else(|poisoned| poisoned.into_inner());
                        if guard.stopping {
                            return;
                        }
                        let _ = worker_cache.1.wait_timeout_while(
                            guard,
                            poll_interval - elapsed,
                            |s| !s.stopping,
                        );
                    }
                }
            })
            .context("Start world pose feed worker")?;
        Ok(Self {
            stale_window,
            cache,
            worker: Mutex::new(Some(handle)),
        })
    }

    fn touch_and_read(&self) -> (Option<Value>, bool, u64, u64) {
        let now = Instant::now();
        let mut guard = self
            .cache
            .0
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner());
        guard.active_until = Some(now + WORLD_POSE_ACTIVE_TTL);
        self.cache.1.notify_all();
        if guard.latest.is_none() && !guard.stopping {
            let target_seq = guard.poll_seq.wrapping_add(1);
            let (next_guard, _) = self
                .cache
                .1
                .wait_timeout_while(guard, WORLD_POSE_FIRST_SAMPLE_WAIT, |state| {
                    !state.stopping && state.latest.is_none() && state.poll_seq != target_seq
                })
                .unwrap_or_else(|poisoned| poisoned.into_inner());
            guard = next_guard;
        }
        guard.read_at(self.stale_window, Instant::now())
    }
}

impl Drop for WorldPoseFeed {
    fn drop(&mut self) {
        {
            let mut guard = self
                .cache
                .0
                .lock()
                .unwrap_or_else(|poisoned| poisoned.into_inner());
            guard.stopping = true;
            self.cache.1.notify_all();
        }
        if let Some(handle) = self
            .worker
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
            .take()
        {
            let _ = handle.join();
        }
    }
}

#[derive(Default)]
pub struct Sources {
    pub body: Option<Observations>,
    pub gimbal: Option<Observations>,
    pub world_pose: Option<WorldPoseFeed>,
    pub emergency_stop: Option<crate::control::EmergencyStop>,
    pub expected_body: Mutex<ExpectedBodyState>,
    pub(super) notifier: Notifier,
}

impl Sources {
    pub fn has_control_observations(&self) -> bool {
        self.body.is_some() || self.gimbal.is_some()
    }

    pub fn configured(&self) -> bool {
        self.has_control_observations() || self.world_pose.is_some()
    }

    pub fn configure_expected_body(
        &self,
        fallback: Option<(String, BTreeSet<String>)>,
        probe: Option<ExpectedBodyProbe>,
    ) {
        let mut state = self
            .expected_body
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner());
        if let Some((binding, joints)) = fallback
            && !binding.is_empty()
            && !joints.is_empty()
        {
            state.current = Some((binding, joints));
        }
        state.probe = probe;
    }

    pub fn refresh_expected_body_if_needed(&self, deadline: Instant) -> bool {
        let Some(probe) = self.take_due_expected_body_probe(false) else {
            return false;
        };
        let result = probe(deadline);
        self.apply_expected_body_probe_result(result, false)
    }

    fn spawn_expected_body_refresh_if_needed(self: &Arc<Self>) {
        let Some(probe) = self.take_due_expected_body_probe(true) else {
            return;
        };
        let sources = Arc::clone(self);
        tokio::task::spawn_blocking(move || {
            struct ClearInFlight<'a>(&'a Sources);
            impl Drop for ClearInFlight<'_> {
                fn drop(&mut self) {
                    self.0
                        .expected_body
                        .lock()
                        .unwrap_or_else(|poisoned| poisoned.into_inner())
                        .in_flight = false;
                }
            }
            let _guard = ClearInFlight(&sources);
            let result = probe(Instant::now() + Duration::from_millis(300));
            sources.apply_expected_body_probe_result(result, true);
        });
    }

    fn take_due_expected_body_probe(&self, async_flight: bool) -> Option<ExpectedBodyProbe> {
        let mut state = self
            .expected_body
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner());
        if async_flight && state.in_flight {
            return None;
        }
        let probe = state.probe.as_ref().cloned()?;
        let retry_interval = state.retry_interval.unwrap_or(EXPECTED_BODY_RETRY_INTERVAL);
        let now = Instant::now();
        if state
            .last_probe_at
            .is_some_and(|at| now.saturating_duration_since(at) < retry_interval)
        {
            return None;
        }
        state.last_probe_at = Some(now);
        if async_flight {
            state.in_flight = true;
        }
        Some(probe)
    }

    fn apply_expected_body_probe_result(
        &self,
        result: Option<(String, BTreeSet<String>)>,
        clear_in_flight: bool,
    ) -> bool {
        let changed = {
            let mut state = self
                .expected_body
                .lock()
                .unwrap_or_else(|poisoned| poisoned.into_inner());
            if clear_in_flight {
                state.in_flight = false;
            }
            let Some((binding, joints)) = result.filter(|(b, j)| !b.is_empty() && !j.is_empty())
            else {
                return false;
            };
            let changed = state.current.as_ref() != Some(&(binding.clone(), joints.clone()));
            state.current = Some((binding, joints));
            state.probe = None;
            changed
        };
        if changed {
            notify(&self.notifier);
        }
        changed
    }

    pub fn expected_body_snapshot(&self) -> Option<(String, BTreeSet<String>)> {
        self.expected_body
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
            .current
            .clone()
    }

    pub fn imu_level_check(&self) -> io::Result<Result<ImuGate, &'static str>> {
        let Some(body) = &self.body else {
            return Ok(Err("Body observation stream is disconnected."));
        };
        body.imu_level_check()
    }

    pub fn self_test_summary(&self) -> io::Result<SelfTestObservation> {
        let expected = self.expected_body_snapshot();
        let (body, imu) = match &self.body {
            Some(obs) => obs.self_test_body_and_imu(expected.as_ref())?,
            None => (
                evaluate_body_self_test(
                    &BodySampleInput::disconnected(),
                    expected.as_ref().map(|(b, j)| (b.as_str(), j)),
                ),
                None,
            ),
        };
        let gimbal_ok = self
            .gimbal
            .as_ref()
            .or(self.body.as_ref())
            .map(Observations::gimbal_healthy)
            .transpose()?
            .unwrap_or(false);
        Ok(SelfTestObservation {
            body,
            imu,
            gimbal_ok,
        })
    }

    pub fn snapshot(&self) -> io::Result<Value> {
        let expected = self.expected_body_snapshot();
        // Read auxiliary IPC sources BEFORE body observation so torque/IMU TTLs are stamped
        // at emission time and never aged by auxiliary reads.
        let world_pose = self.world_pose.as_ref().map(WorldPoseFeed::touch_and_read);
        let gimbal_observation = self
            .gimbal
            .as_ref()
            .map(Observations::snapshot_gimbal)
            .transpose()?;
        let mut body = self
            .body
            .as_ref()
            .map(|obs| obs.snapshot_with_expected(expected.as_ref()))
            .transpose()?
            .unwrap_or_else(|| {
                let safety = evaluate_torque_safety(
                    &BodySampleInput::disconnected(),
                    expected.as_ref().map(|(b, j)| (b.as_str(), j)),
                    None,
                    None,
                );
                json!({
                    "connected": false,
                    "torque_safety": safety,
                })
            });
        if body.get("server_monotonic_ms").is_none() {
            body["server_monotonic_ms"] = json!(monotonic_now_ms());
        }
        if let Some(mut gimbal) = gimbal_observation {
            if gimbal.get("server_monotonic_ms").is_none() {
                gimbal["server_monotonic_ms"] = json!(monotonic_now_ms());
            }
            body["gimbal_observation"] = gimbal;
        }
        if let Some((pose, fresh, valid_for_ms, generation)) = world_pose {
            body["world_pose"] = pose.unwrap_or(Value::Null);
            body["world_pose_fresh"] = json!(fresh);
            body["world_pose_valid_for_ms"] = json!(valid_for_ms);
            body["world_pose_generation"] = json!(generation);
        }
        if let Some(emergency_stop) = &self.emergency_stop {
            body["emergency_stop"] = emergency_stop.status_json();
        }
        Ok(body)
    }

    pub fn subscribe_stream(self: &Arc<Self>) -> Option<mpsc::Receiver<Bytes>> {
        let slot = StreamSlot::try_acquire()?;
        // Capacity 1 + reserve-before-snapshot ensures frames never age in a deep FIFO buffer.
        let (tx, rx) = mpsc::channel::<Bytes>(1);
        let handle = tokio::runtime::Handle::current();
        let sources = Arc::clone(self);
        tokio::task::spawn_blocking(move || {
            let _slot = slot;
            loop {
                let Ok(permit) = handle.block_on(tx.reserve()) else {
                    break;
                };
                // Upgrade fallback expected_body asynchronously without blocking the 50 Hz stream loop.
                sources.spawn_expected_body_refresh_if_needed();
                let revision = *sources
                    .notifier
                    .0
                    .lock()
                    .unwrap_or_else(|poisoned| poisoned.into_inner());
                let Ok(snapshot) = sources.snapshot() else {
                    break;
                };
                let mut line = snapshot.to_string();
                line.push('\n');
                permit.send(Bytes::from(line));
                let sent_at = Instant::now();
                let guard = sources
                    .notifier
                    .0
                    .lock()
                    .unwrap_or_else(|poisoned| poisoned.into_inner());
                drop(
                    sources
                        .notifier
                        .1
                        .wait_timeout_while(guard, STREAM_HEARTBEAT, |current| {
                            *current == revision
                        }),
                );
                if tx.is_closed() {
                    break;
                }
                let elapsed = sent_at.elapsed();
                if elapsed < STREAM_MIN_INTERVAL {
                    thread::sleep(STREAM_MIN_INTERVAL - elapsed);
                }
            }
        });
        Some(rx)
    }
}

pub(crate) fn notify_streams(notifier: &Notifier) {
    notify(notifier);
}

fn notify(notifier: &Notifier) {
    let mut revision = notifier
        .0
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner());
    *revision = revision.wrapping_add(1);
    notifier.1.notify_all();
}

pub struct Observations {
    latest: Latest,
    local_boot: String,
    local_max_age: Option<Duration>,
    receive_window: Duration,
    gimbal_receive_window: Duration,
    binding: Option<String>,
}

struct Stream {
    started: Value,
    binding: String,
    boot: String,
    last_gap: Option<[u64; 2]>,
    feedback: Option<(Instant, Observation)>,
    standby_feedback: Option<StandbyFeedbackSample>,
    gimbal: Option<(Instant, Observation)>,
    body_feedback: Option<BodyFeedbackSample>,
    receipt: Option<Observation>,
}

#[derive(Clone, Debug, Serialize)]
pub struct ImuGate {
    pub tilt_deg: f64,
    pub gyro_norm_rad_s: f64,
    pub projected_gravity: [f64; 3],
    pub passed: bool,
    pub valid_for_ms: Option<u64>,
    pub valid_until_ms: Option<u64>,
    pub label: &'static str,
    pub detail: &'static str,
}

#[derive(Clone, Debug, Serialize)]
pub struct TorqueSafetyAxis {
    pub id: Option<u8>,
    pub joint: Option<String>,
    pub torque_state: &'static str,
    pub torque_label: &'static str,
    pub status_label: String,
    pub fault: bool,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub valid_for_ms: Option<u64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub valid_until_ms: Option<u64>,
}

#[derive(Clone, Debug, Serialize)]
pub struct TorqueSafety {
    pub state: &'static str,
    pub label: String,
    pub detail: String,
    pub binding: Option<String>,
    pub boot: Option<String>,
    pub generation: Option<String>,
    pub valid_for_ms: Option<u64>,
    pub valid_until_ms: Option<u64>,
    pub axes: Vec<TorqueSafetyAxis>,
}

#[derive(Clone, Debug)]
pub struct BodySelfTest {
    pub status: &'static str,
    pub detail: String,
}

pub struct SelfTestObservation {
    pub body: BodySelfTest,
    pub imu: Option<ImuGate>,
    pub gimbal_ok: bool,
}

pub struct BodySampleInput<'a> {
    pub connected: bool,
    pub binding: Option<&'a str>,
    pub boot: Option<&'a str>,
    pub generation: Option<String>,
    pub fresh: bool,
    pub finished_at_ns: Option<u64>,
    pub standby_valid_for_ms: Option<u64>,
    pub samples: &'a [(u8, Option<String>, JointObservation)],
}

impl BodySampleInput<'_> {
    pub const fn disconnected() -> Self {
        Self {
            connected: false,
            binding: None,
            boot: None,
            generation: None,
            fresh: false,
            finished_at_ns: None,
            standby_valid_for_ms: None,
            samples: &[],
        }
    }
}

impl Observations {
    pub fn start(
        operator: ControlClient,
        socket: PathBuf,
        retry: Duration,
        local_max_age: Option<Duration>,
        binding: Option<String>,
        notifier: Notifier,
    ) -> Result<Self> {
        ensure!(
            socket.is_absolute(),
            "Observation socket path must be absolute"
        );
        ensure!(
            !retry.is_zero(),
            "Observation retry interval must be positive"
        );
        ensure!(
            local_max_age.is_none_or(|max_age| !max_age.is_zero()),
            "Observation max age must be positive"
        );
        let local_boot = fs::read_to_string("/proc/sys/kernel/random/boot_id")
            .context("Read Console boot ID")?
            .trim()
            .to_owned();
        let latest = Latest::default();
        let shared = latest.clone();
        let observer_boot = local_boot.clone();
        let expected_binding = binding.clone();
        thread::Builder::new()
            .name("robot-observations".into())
            .spawn(move || {
                loop {
                    let result = consume(
                        &operator,
                        &socket,
                        binding.as_deref(),
                        &observer_boot,
                        &shared,
                        &notifier,
                    );
                    *shared
                        .lock()
                        .unwrap_or_else(|poisoned| poisoned.into_inner()) = None;
                    shared.clear_poison();
                    notify(&notifier);
                    if let Err(error) = result {
                        eprintln!("Robot Control observations: {error:#}");
                    }
                    thread::sleep(retry);
                }
            })?;
        Ok(Self {
            latest,
            local_boot,
            local_max_age,
            receive_window: retry,
            gimbal_receive_window: retry.min(GIMBAL_RECEIVE_WINDOW),
            binding: expected_binding,
        })
    }

    pub fn binding(&self) -> Option<&str> {
        self.binding.as_deref()
    }

    fn gimbal_fields(
        &self,
        stream: &Stream,
        now: Option<Duration>,
    ) -> io::Result<(Option<Value>, bool, Option<u64>)> {
        let valid_for_ms = stream.gimbal.as_ref().and_then(|(at, _)| {
            let elapsed = at.elapsed();
            (elapsed <= self.gimbal_receive_window).then(|| {
                self.gimbal_receive_window
                    .saturating_sub(elapsed)
                    .as_millis() as u64
            })
        });
        let recent = valid_for_ms.is_some();
        let gimbal = stream
            .gimbal
            .as_ref()
            .map(|(_, frame)| gimbal_snapshot(frame, recent, now))
            .transpose()?;
        Ok((gimbal, recent, valid_for_ms))
    }

    pub fn snapshot_gimbal(&self) -> io::Result<Value> {
        let latest = self
            .latest
            .lock()
            .map_err(|_| io::Error::other("Observation state unavailable"))?;
        let Some(stream) = latest.as_ref() else {
            return Ok(json!({
                "connected": false,
                "server_monotonic_ms": monotonic_now_ms(),
            }));
        };
        let now = (stream.boot == self.local_boot
            && matches!(
                stream.gimbal,
                Some((
                    _,
                    Observation::GimbalFeedback {
                        body_joints: Some(_),
                        ..
                    }
                ))
            ))
        .then(monotonic_now)
        .transpose()?;
        let (gimbal, gimbal_recent, gimbal_receive_valid_for_ms) =
            self.gimbal_fields(stream, now)?;
        Ok(json!({
            "connected": true,
            "server_monotonic_ms": now.map(|d| d.as_millis() as u64).unwrap_or_else(monotonic_now_ms),
            "started": stream.started,
            "gimbal": gimbal,
            "gimbal_recently_received": gimbal_recent,
            "gimbal_receive_valid_for_ms": gimbal_receive_valid_for_ms,
            "receipt": stream.receipt.as_ref().map(observation_payload).transpose()?,
            "last_gap": stream.last_gap,
        }))
    }

    pub fn imu_level_check(&self) -> io::Result<Result<ImuGate, &'static str>> {
        let latest = self
            .latest
            .lock()
            .map_err(|_| io::Error::other("Observation state unavailable"))?;
        let Some(stream) = latest.as_ref() else {
            return Ok(Err("Body observation stream is disconnected."));
        };
        let now = (stream.boot == self.local_boot && stream.body_feedback.is_some())
            .then(monotonic_now)
            .transpose()?;
        let server_now_ms = now
            .map(|d| d.as_millis() as u64)
            .unwrap_or_else(monotonic_now_ms);
        let gate = stream.body_feedback.as_ref().and_then(|sample| {
            let valid_for_ms =
                sample_window_ms(now?, sample.last_observed_at.ns, sample.valid_until.ns)?;
            evaluate_imu_gate_sample(sample, Some(valid_for_ms), Some(server_now_ms))
        });
        Ok(gate.ok_or("No fresh IMU gravity/gyro sample is available."))
    }

    pub fn gimbal_healthy(&self) -> io::Result<bool> {
        let latest = self
            .latest
            .lock()
            .map_err(|_| io::Error::other("Observation state unavailable"))?;
        let Some(stream) = latest.as_ref() else {
            return Ok(false);
        };
        Ok(stream.gimbal.as_ref().is_some_and(|(at, frame)| {
            at.elapsed() <= self.gimbal_receive_window
                && matches!(frame, Observation::GimbalFeedback { fault: 0, .. })
        }))
    }

    pub fn self_test_body_and_imu(
        &self,
        expected: Option<&(String, BTreeSet<String>)>,
    ) -> io::Result<(BodySelfTest, Option<ImuGate>)> {
        let latest = self
            .latest
            .lock()
            .map_err(|_| io::Error::other("Observation state unavailable"))?;
        let expected_ref = expected.map(|(b, j)| (b.as_str(), j));
        let Some(stream) = latest.as_ref() else {
            return Ok((
                evaluate_body_self_test(&BodySampleInput::disconnected(), expected_ref),
                None,
            ));
        };
        let now = (stream.boot == self.local_boot
            && (stream.body_feedback.is_some()
                || stream.standby_feedback.is_some()
                || stream.feedback.is_some()))
        .then(monotonic_now)
        .transpose()?;
        let server_now_ms = now
            .map(|d| d.as_millis() as u64)
            .unwrap_or_else(monotonic_now_ms);
        let (input, _) = self.body_sample_input(stream, now);
        let body = evaluate_body_self_test(&input, expected_ref);
        let imu = stream.body_feedback.as_ref().and_then(|sample| {
            let valid_for_ms =
                sample_window_ms(now?, sample.last_observed_at.ns, sample.valid_until.ns)?;
            evaluate_imu_gate_sample(sample, Some(valid_for_ms), Some(server_now_ms))
        });
        Ok((body, imu))
    }

    fn body_sample_input<'a>(
        &self,
        stream: &'a Stream,
        now: Option<Duration>,
    ) -> (BodySampleInput<'a>, Option<Duration>) {
        let standby = stream.standby_feedback.as_ref().and_then(|sample| {
            sample_window_ms(now?, sample.finished_at.ns, sample.valid_until.ns)
                .map(|remaining_ms| (sample, remaining_ms))
        });
        let (generation, finished_at_ns, samples, fresh) = if let Some((sample, _)) = standby {
            (
                None,
                Some(sample.finished_at.ns),
                sample.samples.as_slice(),
                true,
            )
        } else {
            match &stream.feedback {
                Some((
                    _,
                    Observation::Feedback {
                        transaction,
                        finished_at,
                        samples,
                        ..
                    },
                )) => {
                    let is_fresh = match (now, self.local_max_age) {
                        (Some(now), Some(max_age)) => now
                            .checked_sub(Duration::from_nanos(finished_at.ns))
                            .is_some_and(|age| age <= max_age),
                        _ => false,
                    };
                    (
                        Some(transaction.generation.to_string()),
                        Some(finished_at.ns),
                        samples.as_slice(),
                        is_fresh,
                    )
                }
                Some((
                    _,
                    Observation::TeachingFeedback {
                        finished_at,
                        samples,
                        ..
                    },
                )) => {
                    let is_fresh = match (now, self.local_max_age) {
                        (Some(now), Some(max_age)) => now
                            .checked_sub(Duration::from_nanos(finished_at.ns))
                            .is_some_and(|age| age <= max_age),
                        _ => false,
                    };
                    (None, Some(finished_at.ns), samples.as_slice(), is_fresh)
                }
                _ => (None, None, &[][..], false),
            }
        };
        let torque_max_age = self.local_max_age.or_else(|| {
            standby.map(|(sample, _)| {
                Duration::from_nanos(
                    sample
                        .valid_until
                        .ns
                        .saturating_sub(sample.started_at.ns)
                        .max(Duration::from_secs(1).as_nanos() as u64),
                )
            })
        });
        let input = BodySampleInput {
            connected: true,
            binding: (!stream.binding.is_empty()).then_some(stream.binding.as_str()),
            boot: (!stream.boot.is_empty()).then_some(stream.boot.as_str()),
            generation,
            fresh,
            finished_at_ns,
            standby_valid_for_ms: standby.map(|(_, remaining)| remaining),
            samples,
        };
        (input, torque_max_age)
    }

    pub fn snapshot_with_expected(
        &self,
        expected: Option<&(String, BTreeSet<String>)>,
    ) -> io::Result<Value> {
        let latest = self
            .latest
            .lock()
            .map_err(|_| io::Error::other("Observation state unavailable"))?;
        let expected_ref = expected.map(|(b, j)| (b.as_str(), j));
        let Some(stream) = latest.as_ref() else {
            let safety = evaluate_torque_safety(
                &BodySampleInput {
                    boot: Some(self.local_boot.as_str()),
                    ..BodySampleInput::disconnected()
                },
                expected_ref,
                None,
                self.local_max_age,
            );
            return Ok(json!({
                "connected": false,
                "torque_safety": safety,
            }));
        };
        let now = (stream.boot == self.local_boot
            && (stream.body_feedback.is_some()
                || stream.standby_feedback.is_some()
                || matches!(
                    stream.gimbal,
                    Some((
                        _,
                        Observation::GimbalFeedback {
                            body_joints: Some(_),
                            ..
                        }
                    ))
                )
                || stream.feedback.is_some()))
        .then(monotonic_now)
        .transpose()?;
        let server_now_ms = now
            .map(|d| d.as_millis() as u64)
            .unwrap_or_else(monotonic_now_ms);
        let fresh = match (now, self.local_max_age, &stream.feedback) {
            (
                Some(now),
                Some(max_age),
                Some((
                    _,
                    Observation::Feedback { finished_at, .. }
                    | Observation::TeachingFeedback { finished_at, .. },
                )),
            ) => now
                .checked_sub(Duration::from_nanos(finished_at.ns))
                .map(|age| age <= max_age),
            _ => None,
        };
        let body_feedback = stream.body_feedback.as_ref().and_then(|sample| {
            let remaining_ms =
                sample_window_ms(now?, sample.last_observed_at.ns, sample.valid_until.ns)?;
            Some((sample, remaining_ms))
        });
        let standby = stream.standby_feedback.as_ref().and_then(|sample| {
            sample_window_ms(now?, sample.finished_at.ns, sample.valid_until.ns)
                .map(|remaining_ms| (sample, remaining_ms))
        });
        let (input, torque_max_age) = self.body_sample_input(stream, now);
        let torque_safety = evaluate_torque_safety(&input, expected_ref, now, torque_max_age);
        let imu_gate = body_feedback.and_then(|(sample, remaining_ms)| {
            evaluate_imu_gate_sample(sample, Some(remaining_ms), Some(server_now_ms))
        });
        let feedback = if let Some((sample, _)) = standby {
            serde_json::to_value(sample)?
        } else {
            stream
                .feedback
                .as_ref()
                .map(|(_, frame)| observation_payload(frame))
                .transpose()?
                .unwrap_or(Value::Null)
        };
        let (gimbal, gimbal_recent, gimbal_receive_valid_for_ms) =
            self.gimbal_fields(stream, now)?;
        Ok(json!({
            "connected": true,
            "server_monotonic_ms": server_now_ms,
            "started": stream.started,
            "feedback": feedback,
            "feedback_recently_received": standby.is_some() || stream.feedback.as_ref().is_some_and(|(at, _)| at.elapsed() <= self.receive_window),
            "feedback_fresh": standby.map(|_| true).or(fresh),
            "standby_feedback_valid_for_ms": standby.map(|(_, remaining)| remaining),
            "gimbal": gimbal,
            "gimbal_recently_received": gimbal_recent,
            "gimbal_receive_valid_for_ms": gimbal_receive_valid_for_ms,
            "body_feedback": body_feedback.map(|(sample, _)| sample),
            "body_feedback_valid_for_ms": body_feedback.map(|(_, remaining)| remaining),
            "receipt": stream.receipt.as_ref().map(observation_payload).transpose()?,
            "last_gap": stream.last_gap,
            "torque_safety": torque_safety,
            "imu_gate": imu_gate,
        }))
    }
}

/// Authoritative server-side IMU level & stationary gate evaluation shared across
/// `/api/control/observations*`, `/api/setup/imu/level-check`, and `/api/setup/self-test`.
pub fn evaluate_imu_gate_sample(
    sample: &BodyFeedbackSample,
    valid_for_ms: Option<u64>,
    server_now_ms: Option<u64>,
) -> Option<ImuGate> {
    let g = sample.projected_gravity;
    let w = sample.angular_velocity_rad_per_s;
    if !g.iter().all(|v| v.is_finite()) || !w.iter().all(|v| v.is_finite()) {
        return None;
    }
    let g_norm = (g[0] * g[0] + g[1] * g[1] + g[2] * g[2]).sqrt();
    if g_norm < 1e-6 {
        return None;
    }
    let cos_tilt = (-g[2] / g_norm).clamp(-1.0, 1.0);
    let tilt_deg = cos_tilt.acos().to_degrees();
    let gyro_norm = (w[0] * w[0] + w[1] * w[1] + w[2] * w[2]).sqrt();
    let valid_for_ms = valid_for_ms.filter(|&ms| ms > 0);
    let valid_until_ms = server_now_ms
        .zip(valid_for_ms)
        .map(|(n, rem)| n.saturating_add(rem));
    let live_valid = valid_for_ms.is_some();
    let passed = live_valid && tilt_deg < 2.0 && gyro_norm < 0.05;
    Some(ImuGate {
        tilt_deg: (tilt_deg * 1000.0).round() / 1000.0,
        gyro_norm_rad_s: (gyro_norm * 10000.0).round() / 10000.0,
        projected_gravity: g,
        passed,
        valid_for_ms,
        valid_until_ms,
        label: if !live_valid {
            "Expired telemetry"
        } else if passed {
            "Level and stationary"
        } else {
            "Hold still / level"
        },
        detail: if !live_valid {
            "IMU telemetry validity window is missing or expired."
        } else if passed {
            "IMU is level (< 2.0 deg) and stationary (< 0.05 rad/s)."
        } else {
            "Keep the robot level and stationary to pass the IMU level check."
        },
    })
}

/// Authoritative server-side torque-off verification and body self-test evaluation
/// directly over typed `JointObservation` samples (single pass, no JSON re-parsing).
pub fn evaluate_torque_safety(
    input: &BodySampleInput<'_>,
    expected: Option<(&str, &BTreeSet<String>)>,
    now: Option<Duration>,
    max_age: Option<Duration>,
) -> TorqueSafety {
    evaluate_body_samples(input, expected, now, max_age, true).0
}

pub fn evaluate_body_self_test(
    input: &BodySampleInput<'_>,
    expected: Option<(&str, &BTreeSet<String>)>,
) -> BodySelfTest {
    evaluate_body_samples(input, expected, None, None, false).1
}

fn evaluate_body_samples(
    input: &BodySampleInput<'_>,
    expected: Option<(&str, &BTreeSet<String>)>,
    now: Option<Duration>,
    max_age: Option<Duration>,
    collect_axes: bool,
) -> (TorqueSafety, BodySelfTest) {
    let obs_binding = input.binding.filter(|b| !b.is_empty());
    let obs_boot = input.boot.filter(|b| !b.is_empty());
    let now_ms = now.map(|d| d.as_millis() as u64);
    let make_safety = |state: &'static str,
                       label: String,
                       detail: String,
                       valid_for_ms: Option<u64>,
                       axes: Vec<TorqueSafetyAxis>| TorqueSafety {
        state,
        label,
        detail,
        binding: obs_binding.map(str::to_owned),
        boot: obs_boot.map(str::to_owned),
        generation: input.generation.clone(),
        valid_for_ms,
        valid_until_ms: now_ms
            .zip(valid_for_ms)
            .map(|(n, rem)| n.saturating_add(rem)),
        axes,
    };

    let expected_valid = expected.filter(|(b, set)| !b.is_empty() && !set.is_empty());
    let expected_joints = expected_valid.map(|(_, joints)| joints);
    let binding_matches = expected_valid.is_some_and(|(b, _)| obs_binding == Some(b));

    let mut min_remaining_ms = input.standby_valid_for_ms;
    if let (Some(now_dur), Some(limit), Some(finished_ns)) = (now, max_age, input.finished_at_ns) {
        let rem = now_dur
            .checked_sub(Duration::from_nanos(finished_ns))
            .and_then(|age| limit.checked_sub(age))
            .map(|r| r.as_millis() as u64)
            .unwrap_or(0);
        min_remaining_ms = Some(min_remaining_ms.map_or(rem, |prev| prev.min(rem)));
    }
    let frame_remaining_ms = min_remaining_ms;

    let mut seen_ids = BTreeSet::new();
    let mut seen_joints = BTreeSet::new();
    let mut invalid_or_duplicate = 0usize;
    let mut unexpected_joints = 0usize;
    let mut faults_or_alarms = 0usize;
    let mut self_test_faults = 0usize;
    let mut not_sampled = 0usize;
    let mut measured = 0usize;
    let mut missing_kinematics = 0usize;
    let mut enabled_axes = 0usize;
    let mut verified_off_axes = 0usize;
    let mut unverified_off_axes = 0usize;
    let mut axes_out = if collect_axes {
        Vec::with_capacity(input.samples.len())
    } else {
        Vec::new()
    };

    if input.connected {
        for (axis_id, joint_name_opt, reading) in input.samples {
            let joint_name = joint_name_opt.as_deref().filter(|name| !name.is_empty());
            let Some(joint_name) = joint_name else {
                invalid_or_duplicate += 1;
                if collect_axes {
                    axes_out.push(TorqueSafetyAxis {
                        id: Some(*axis_id),
                        joint: None,
                        torque_state: "invalid",
                        torque_label: "Invalid",
                        status_label: "Invalid axis".into(),
                        fault: true,
                        valid_for_ms: None,
                        valid_until_ms: None,
                    });
                }
                continue;
            };
            let dup_id = !seen_ids.insert(*axis_id);
            let dup_joint = !seen_joints.insert(joint_name);
            if dup_id || dup_joint {
                invalid_or_duplicate += 1;
                if collect_axes {
                    axes_out.push(TorqueSafetyAxis {
                        id: Some(*axis_id),
                        joint: Some(joint_name.to_owned()),
                        torque_state: "duplicate",
                        torque_label: "Duplicate",
                        status_label: "Duplicate axis".into(),
                        fault: true,
                        valid_for_ms: None,
                        valid_until_ms: None,
                    });
                }
                continue;
            }
            let in_expected = expected_joints.is_some_and(|set| set.contains(joint_name));
            if expected_joints.is_some() && !in_expected {
                unexpected_joints += 1;
            }
            match reading {
                JointObservation::Fault { kind, detail } => {
                    faults_or_alarms += 1;
                    let is_not_sampled = kind == "NotSampled";
                    if is_not_sampled {
                        not_sampled += 1;
                    } else {
                        self_test_faults += 1;
                    }
                    if collect_axes {
                        axes_out.push(TorqueSafetyAxis {
                            id: Some(*axis_id),
                            joint: Some(joint_name.to_owned()),
                            torque_state: if is_not_sampled {
                                "not_sampled"
                            } else {
                                "fault"
                            },
                            torque_label: "—",
                            status_label: if is_not_sampled {
                                "Not sampled".into()
                            } else {
                                format!("Fault: {detail}")
                            },
                            fault: !is_not_sampled,
                            valid_for_ms: None,
                            valid_until_ms: None,
                        });
                    }
                }
                JointObservation::Measured {
                    position_rad,
                    velocity_rad_per_s,
                    torque_enabled,
                    torque_verified_at,
                    alarm,
                    ..
                } => {
                    measured += 1;
                    if !position_rad.is_some_and(f64::is_finite)
                        || !velocity_rad_per_s.is_some_and(f64::is_finite)
                    {
                        missing_kinematics += 1;
                    }
                    if *alarm {
                        faults_or_alarms += 1;
                        self_test_faults += 1;
                    }
                    let (torque_state, torque_label, axis_valid_for_ms) = if *torque_enabled {
                        enabled_axes += 1;
                        ("torque_on", "ON", None)
                    } else {
                        let verified_remaining =
                            match (torque_verified_at.as_ref(), obs_boot, now, max_age) {
                                (Some(vt), Some(expected_b), Some(now_dur), Some(limit))
                                    if vt.boot == expected_b =>
                                {
                                    now_dur
                                        .checked_sub(Duration::from_nanos(vt.ns))
                                        .and_then(|age| limit.checked_sub(age))
                                        .map(|rem| rem.as_millis() as u64)
                                        .map(|ms| {
                                            frame_remaining_ms
                                                .map_or(ms, |frame_ms| ms.min(frame_ms))
                                        })
                                        .filter(|&ms| ms > 0)
                                }
                                _ => None,
                            };
                        if !input.fresh {
                            unverified_off_axes += 1;
                            ("stale", "OFF (stale)", None)
                        } else if let Some(rem_ms) = verified_remaining {
                            if binding_matches && in_expected && !*alarm {
                                verified_off_axes += 1;
                                min_remaining_ms =
                                    Some(min_remaining_ms.map_or(rem_ms, |prev| prev.min(rem_ms)));
                                ("verified_off", "OFF (verified)", Some(rem_ms))
                            } else {
                                unverified_off_axes += 1;
                                ("unverified_off", "OFF (unverified)", None)
                            }
                        } else {
                            unverified_off_axes += 1;
                            ("unverified_off", "OFF (unverified)", None)
                        }
                    };
                    if collect_axes {
                        let status_label = if *alarm {
                            "Alarm"
                        } else if !input.fresh {
                            "Stale"
                        } else if !binding_matches {
                            "Binding mismatch"
                        } else if expected_joints.is_some() && !in_expected {
                            "Unexpected axis"
                        } else {
                            "OK"
                        };
                        axes_out.push(TorqueSafetyAxis {
                            id: Some(*axis_id),
                            joint: Some(joint_name.to_owned()),
                            torque_state,
                            torque_label,
                            status_label: status_label.into(),
                            fault: *alarm,
                            valid_for_ms: axis_valid_for_ms,
                            valid_until_ms: now_ms
                                .zip(axis_valid_for_ms)
                                .map(|(n, rem)| n.saturating_add(rem)),
                        });
                    }
                }
            }
        }
    }

    let self_test = if let Some((expected_binding, expected_set)) = expected_valid {
        let expected_axes = expected_set.len();
        let missing_axes = expected_set
            .iter()
            .filter(|joint| !seen_joints.contains(joint.as_str()))
            .count();
        let body_pass = input.connected
            && input.fresh
            && binding_matches
            && invalid_or_duplicate == 0
            && unexpected_joints == 0
            && missing_axes == 0
            && missing_kinematics == 0
            && measured == expected_axes
            && not_sampled == 0
            && self_test_faults == 0;
        let status = if body_pass {
            "pass"
        } else if input.connected {
            "warn"
        } else {
            "fail"
        };
        let mut detail = format!(
            "{measured}/{expected_axes} measured, {not_sampled} unsampled, {self_test_faults} faults, {enabled_axes} torque-on"
        );
        if !binding_matches {
            match obs_binding {
                Some(actual) => {
                    detail.push_str(&format!(
                        ", binding mismatch (got {actual}, expected {expected_binding})"
                    ));
                }
                None => {
                    detail.push_str(&format!(
                        ", missing observation binding (expected {expected_binding})"
                    ));
                }
            }
        }
        if missing_axes > 0 {
            detail.push_str(&format!(", {missing_axes} missing"));
        }
        if missing_kinematics > 0 {
            detail.push_str(&format!(", {missing_kinematics} missing kinematics"));
        }
        if invalid_or_duplicate > 0 {
            detail.push_str(&format!(", {invalid_or_duplicate} duplicate/invalid"));
        }
        if unexpected_joints > 0 {
            detail.push_str(&format!(", {unexpected_joints} unexpected"));
        }
        BodySelfTest { status, detail }
    } else {
        BodySelfTest {
            status: if input.connected { "warn" } else { "fail" },
            detail: format!(
                "{measured} measured, {not_sampled} unsampled, {self_test_faults} faults; configured body binding and axis set unavailable"
            ),
        }
    };

    let safety = if !input.connected {
        make_safety(
            "unknown",
            "Unknown".into(),
            "Body observation stream is disconnected.".into(),
            None,
            Vec::new(),
        )
    } else if input.samples.is_empty() {
        make_safety(
            "unknown",
            "Unknown".into(),
            "Waiting for joint telemetry.".into(),
            None,
            Vec::new(),
        )
    } else if !input.fresh {
        let label = if enabled_axes > 0 {
            "Stale telemetry (last seen Torque ON)"
        } else {
            "Stale telemetry"
        };
        make_safety(
            "stale",
            label.into(),
            "Joint telemetry is stale; torque-off state cannot be confirmed.".into(),
            None,
            axes_out,
        )
    } else if enabled_axes > 0 {
        make_safety(
            "torque_enabled",
            format!(
                "Torque ON ({enabled_axes} axis{}) — disable before manual check",
                if enabled_axes == 1 { "" } else { "es" }
            ),
            format!("{enabled_axes} joint(s) currently report torque enabled."),
            None,
            axes_out,
        )
    } else if let Some((expected_binding, expected_set)) = expected_valid {
        if obs_binding != Some(expected_binding) {
            make_safety(
                "unknown",
                "Unknown (binding mismatch)".into(),
                format!(
                    "Observation binding {} does not match configured binding {expected_binding}.",
                    obs_binding.unwrap_or("missing")
                ),
                None,
                axes_out,
            )
        } else {
            let missing_axes = expected_set
                .iter()
                .filter(|joint| !seen_joints.contains(joint.as_str()))
                .count();
            let valid_for_ms = min_remaining_ms.filter(|&ms| ms > 0);
            if missing_axes == 0
                && unexpected_joints == 0
                && invalid_or_duplicate == 0
                && faults_or_alarms == 0
                && unverified_off_axes == 0
                && verified_off_axes == expected_set.len()
                && let Some(valid_ms) = valid_for_ms
            {
                make_safety(
                    "torque_off_confirmed",
                    format!(
                        "Torque off confirmed ({verified_off_axes}/{})",
                        expected_set.len()
                    ),
                    "All configured joints report fresh, verified torque-off telemetry with no faults."
                        .into(),
                    Some(valid_ms),
                    axes_out,
                )
            } else {
                let mut reasons = Vec::new();
                if missing_axes > 0 {
                    reasons.push(format!("{missing_axes} missing"));
                }
                if unverified_off_axes > 0 {
                    reasons.push(format!("{unverified_off_axes} unverified"));
                }
                if faults_or_alarms > 0 {
                    reasons.push(format!("{faults_or_alarms} fault/alarm"));
                }
                if unexpected_joints > 0 || invalid_or_duplicate > 0 {
                    reasons.push("unexpected or duplicate axes".into());
                }
                if valid_for_ms.is_none() {
                    reasons.push("expired validity window".into());
                }
                make_safety(
                    "incomplete",
                    format!(
                        "Incomplete ({verified_off_axes}/{} verified)",
                        expected_set.len()
                    ),
                    format!("Torque off not confirmed: {}.", reasons.join(", ")),
                    None,
                    axes_out,
                )
            }
        }
    } else {
        make_safety(
            "unknown",
            "Unknown (axis catalog unavailable)".into(),
            "Configured body binding and expected joint list are unavailable.".into(),
            None,
            axes_out,
        )
    };

    (safety, self_test)
}

fn sample_window(now: Duration, observed_ns: u64, deadline_ns: u64) -> Option<Duration> {
    if Duration::from_nanos(observed_ns) > now {
        return None;
    }
    let remaining = Duration::from_nanos(deadline_ns).checked_sub(now)?;
    (!remaining.is_zero()).then_some(remaining)
}

fn sample_window_ms(now: Duration, observed_ns: u64, deadline_ns: u64) -> Option<u64> {
    let remaining = sample_window(now, observed_ns, deadline_ns)?;
    let ms = remaining.as_millis() as u64;
    (ms > 0).then_some(ms)
}

fn gimbal_snapshot(
    frame: &Observation,
    recently_received: bool,
    now: Option<Duration>,
) -> io::Result<Value> {
    let Observation::GimbalFeedback {
        observed_at,
        body_joints,
        fault,
        ..
    } = frame
    else {
        unreachable!("Verified gimbal observation")
    };
    let mut value = observation_payload(frame)?;
    if !recently_received {
        value["estimate"] = Value::Null;
    }
    let valid_for = body_joints.as_ref().and_then(|joints| {
        let now = now.filter(|now| {
            recently_received && *fault == 0 && Duration::from_nanos(observed_at.ns) <= *now
        })?;
        let remaining = Duration::from_nanos(joints.valid_until.ns).checked_sub(now)?;
        (!remaining.is_zero()).then_some(remaining)
    });
    if let Some(remaining) = valid_for {
        value["body_joints_valid_for_ms"] = json!(remaining.as_millis() as u64);
    } else {
        value
            .as_object_mut()
            .expect("Gimbal payload object")
            .remove("body_joints");
    }
    Ok(value)
}

pub fn monotonic_now_ms() -> u64 {
    Duration::from_nanos(onboard_robot_control_sdk::monotonic_ns()).as_millis() as u64
}

fn monotonic_now() -> io::Result<Duration> {
    Ok(Duration::from_nanos(
        onboard_robot_control_sdk::monotonic_ns(),
    ))
}

fn apply_observation_event(
    stream: &mut Stream,
    event: onboard_operator_client::LiveEvent,
    same_boot: bool,
    started_at: u64,
    now: Duration,
) {
    if event.missing.is_some() {
        stream.last_gap = event.missing;
        stream.feedback = None;
        stream.gimbal = None;
        stream.body_feedback = None;
        stream.standby_feedback = None;
    }
    match event.observation {
        Observation::Feedback { .. } | Observation::TeachingFeedback { .. } => {
            stream.feedback = Some((Instant::now(), event.observation));
            stream.standby_feedback = None;
        }
        Observation::GimbalFeedback { .. } => {
            stream.gimbal = Some((Instant::now(), event.observation))
        }
        Observation::BodyFeedback { sample, .. } => stream.body_feedback = sample,
        Observation::StandbyFeedback { sample: None, .. } => stream.standby_feedback = None,
        Observation::StandbyFeedback {
            sample: Some(sample),
            ..
        } => {
            if same_boot
                && sample.started_at.ns >= started_at
                && sample_window(now, sample.finished_at.ns, sample.valid_until.ns).is_some()
            {
                stream.feedback = None;
                stream.standby_feedback = Some(sample);
            }
        }
        Observation::TeachingEnded { binding, grant, .. } => {
            if matches!(
                stream.feedback.as_ref(),
                Some((
                    _,
                    Observation::TeachingFeedback {
                        binding: fb_binding,
                        grant: fb_grant,
                        ..
                    }
                )) if fb_binding == &binding && *fb_grant == grant
            ) {
                stream.feedback = None;
            }
        }
        Observation::Receipt { .. } => stream.receipt = Some(event.observation),
        Observation::Started { .. } => unreachable!("Verified observation event"),
    }
}

fn consume(
    operator: &ControlClient,
    socket: &Path,
    binding: Option<&str>,
    local_boot: &str,
    latest: &Latest,
    notifier: &Notifier,
) -> Result<()> {
    let mut watch = operator.watch(socket)?;
    let started = watch.started();
    ensure!(
        binding.is_none_or(|binding| started.binding() == binding),
        "Robot Control observation binding differs from configured binding"
    );
    let started_at = started.clock().ns;
    let same_boot = started.clock().boot == local_boot;
    *latest
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner()) = Some(Stream {
        started: observation_payload(started.observation())?,
        binding: started.binding().to_owned(),
        boot: started.clock().boot.clone(),
        feedback: None,
        standby_feedback: None,
        gimbal: None,
        body_feedback: None,
        receipt: None,
        last_gap: None,
    });
    latest.clear_poison();
    notify(notifier);
    while let Some(event) = watch.next_event()? {
        let now = monotonic_now()?;
        {
            let mut latest = latest
                .lock()
                .unwrap_or_else(|poisoned| poisoned.into_inner());
            let stream = latest.as_mut().expect("Current observation stream");
            apply_observation_event(stream, event, same_boot, started_at, now);
        }
        notify(notifier);
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use onboard_robot_control_sdk::{
        BootTime, GimbalBodyJoints, GimbalEstimate, GimbalPitchReference,
    };

    #[test]
    fn gimbal_body_feedback_expires_without_erasing_current_yaw_and_pitch() {
        let stamp = |milliseconds| BootTime {
            boot: "console".into(),
            ns: Duration::from_millis(milliseconds).as_nanos() as u64,
        };
        let mut received = Observation::GimbalFeedback {
            sequence: 1,
            grant: 2,
            device_generation: 3,
            device_frame_sequence: 4,
            observed_at: stamp(10),
            state: 0,
            active_axis: 0,
            calibrated_mask: 0,
            fault: 0,
            uptime_ms: 0,
            last_request_sequence: 0,
            estimate: Some(GimbalEstimate {
                yaw_deg: 5.0,
                pitch_deg: -2.0,
                yaw_rate_deg_per_s: 0.0,
                pitch_reference: Some(GimbalPitchReference::CommandCenter),
            }),
            body_joints_supported: Some(true),
            body_joints: Some(GimbalBodyJoints {
                roll_deg: 3.0,
                roll_rate_deg_per_s: 0.0,
                yaw_target_deg: 0.0,
                pitch_target_deg: 0.0,
                roll_target_deg: 4.0,
                valid_until: stamp(30),
            }),
        };
        let snapshot = |recent, time: Option<u64>| {
            gimbal_snapshot(&received, recent, time.map(Duration::from_millis)).unwrap()
        };
        let live = snapshot(true, Some(20));
        assert_eq!(live["body_joints"]["roll_deg"], 3.0);
        assert_eq!(live["body_joints"]["roll_target_deg"], 4.0);
        assert_eq!(live["body_joints_valid_for_ms"], 10);
        for time in [Some(9), Some(30), None] {
            let current = snapshot(true, time);
            assert!(current.get("body_joints").is_none());
            assert_eq!(current["estimate"]["pitch_reference"], "CommandCenter");
            assert_eq!(current["estimate"]["pitch_deg"], -2.0);
        }
        let stale = snapshot(false, Some(20));
        assert!(stale.get("body_joints").is_none());
        assert!(stale["estimate"].is_null());

        let Observation::GimbalFeedback { body_joints, .. } = &mut received else {
            unreachable!()
        };
        *body_joints = None;
        let without_companion = gimbal_snapshot(&received, true, None).unwrap();
        assert!(without_companion.get("body_joints").is_none());
        assert_eq!(
            without_companion["estimate"]["pitch_reference"],
            "CommandCenter"
        );
        assert_eq!(without_companion["estimate"]["pitch_deg"], -2.0);

        let Observation::GimbalFeedback {
            body_joints_supported,
            estimate,
            ..
        } = &mut received
        else {
            unreachable!()
        };
        *body_joints_supported = None;
        let estimate = estimate.as_mut().expect("Gimbal pose");
        estimate.pitch_reference = None;
        let legacy = gimbal_snapshot(&received, true, None).unwrap();
        assert!(legacy.get("body_joints").is_none());
        assert!(legacy["estimate"].get("pitch_reference").is_none());
        assert_eq!(legacy["estimate"]["pitch_deg"], -2.0);
    }

    #[test]
    fn torque_safety_rejects_stale_partial_unverified_and_mismatched_binding() {
        let expected_joints: BTreeSet<String> = ["j1".to_owned(), "j2".to_owned()].into();
        let expected = Some(("m3.2-body", &expected_joints));
        let now = Some(Duration::from_secs(10));
        let max_age = Some(Duration::from_millis(500));
        let bt = |ns: u64| BootTime {
            boot: "boot-a".into(),
            ns,
        };
        let measured =
            |torque_enabled: bool, verified_ns: Option<u64>| JointObservation::Measured {
                first_observed_at: bt(9_900_000_000),
                last_observed_at: bt(9_900_000_000),
                position_rad: Some(0.0),
                velocity_rad_per_s: Some(0.0),
                torque_enabled,
                torque_verified_at: verified_ns.map(bt),
                alarm: false,
                current_a: None,
                voltage_v: None,
                temperature_c: None,
                status_flags: None,
            };
        let eval = |binding: Option<&str>,
                    fresh: bool,
                    standby_valid_for_ms: Option<u64>,
                    samples: &[(u8, Option<String>, JointObservation)]| {
            evaluate_torque_safety(
                &BodySampleInput {
                    connected: true,
                    binding,
                    boot: Some("boot-a"),
                    generation: None,
                    fresh,
                    finished_at_ns: None,
                    standby_valid_for_ms,
                    samples,
                },
                expected,
                now,
                max_age,
            )
        };
        // 1. Disconnected -> unknown
        assert_eq!(
            evaluate_torque_safety(&BodySampleInput::disconnected(), expected, now, max_age).state,
            "unknown"
        );

        let both_verified = vec![
            (1, Some("j1".into()), measured(false, Some(9_900_000_000))),
            (2, Some("j2".into()), measured(false, Some(9_950_000_000))),
        ];

        // 2. Stale observation (fresh == false) -> stale, NEVER torque_off_confirmed
        assert_eq!(
            eval(Some("m3.2-body"), false, None, &both_verified).state,
            "stale"
        );

        // 3. Missing torque_verified_at -> incomplete
        let missing_verified = vec![
            (1, Some("j1".into()), measured(false, None)),
            (2, Some("j2".into()), measured(false, Some(9_900_000_000))),
        ];
        assert_eq!(
            eval(Some("m3.2-body"), true, None, &missing_verified).state,
            "incomplete"
        );

        // 4. Missing expected axis (1 of 2 joints) -> incomplete
        let partial_axes = vec![(1, Some("j1".into()), measured(false, Some(9_900_000_000)))];
        assert_eq!(
            eval(Some("m3.2-body"), true, None, &partial_axes).state,
            "incomplete"
        );

        // 5. Wrong binding -> unknown & per-axis labels unverified
        let wrong_res = eval(Some("other-body"), true, None, &both_verified);
        assert_eq!(wrong_res.state, "unknown");
        assert!(wrong_res.valid_for_ms.is_none());
        assert_eq!(wrong_res.axes[0].torque_label, "OFF (unverified)");

        // 6. Any axis torque_enabled == true -> torque_enabled
        let torque_on = vec![
            (1, Some("j1".into()), measured(true, Some(9_900_000_000))),
            (2, Some("j2".into()), measured(false, Some(9_900_000_000))),
        ];
        assert_eq!(
            eval(Some("m3.2-body"), true, None, &torque_on).state,
            "torque_enabled"
        );

        // 7. All axes present, fresh, verified, torque_enabled == false, matching binding -> torque_off_confirmed
        let confirmed_res = eval(Some("m3.2-body"), true, None, &both_verified);
        assert_eq!(confirmed_res.state, "torque_off_confirmed");
        assert!(confirmed_res.valid_for_ms.unwrap_or(0) > 0);
        assert_eq!(confirmed_res.axes[0].torque_label, "OFF (verified)");
        assert_eq!(confirmed_res.axes[1].torque_label, "OFF (verified)");

        // 8. Expired torque_verified_at (> max_age) -> incomplete & null valid_for_ms
        let old_verify = vec![
            (1, Some("j1".into()), measured(false, Some(9_000_000_000))),
            (2, Some("j2".into()), measured(false, Some(9_950_000_000))),
        ];
        let old_res = eval(Some("m3.2-body"), true, None, &old_verify);
        assert_eq!(old_res.state, "incomplete");
        assert!(old_res.valid_for_ms.is_none());
        assert_eq!(old_res.axes[0].torque_label, "OFF (unverified)");

        // 9. Duplicate axis -> incomplete & axis flagged duplicate
        let dup_axes = vec![
            (1, Some("j1".into()), measured(false, Some(9_950_000_000))),
            (1, Some("j1".into()), measured(false, Some(9_950_000_000))),
            (2, Some("j2".into()), measured(false, Some(9_950_000_000))),
        ];
        let dup_res = eval(Some("m3.2-body"), true, None, &dup_axes);
        assert_eq!(dup_res.state, "incomplete");
        assert_eq!(dup_res.axes[1].torque_state, "duplicate");

        // 10. Authoritative IMU gate evaluation directly over BodyFeedbackSample
        let imu_sample = |g: [f64; 3], w: [f64; 3]| BodyFeedbackSample {
            first_observed_at: bt(9_900_000_000),
            last_observed_at: bt(9_900_000_000),
            valid_until: bt(10_500_000_000),
            angular_velocity_rad_per_s: w,
            projected_gravity: g,
            orientation_wxyz: None,
        };
        let level_imu = imu_sample([0.0, 0.0, -1.0], [0.001, -0.002, 0.001]);
        let gate =
            evaluate_imu_gate_sample(&level_imu, Some(500), Some(10_000)).expect("level imu");
        assert!(gate.passed);
        assert_eq!(gate.valid_for_ms, Some(500));
        assert_eq!(gate.valid_until_ms, Some(10_500));
        let tilted_imu = imu_sample([0.2, 0.0, -0.98], [0.0, 0.0, 0.0]);
        assert!(
            !evaluate_imu_gate_sample(&tilted_imu, Some(500), Some(10_000))
                .unwrap()
                .passed
        );

        // 11. Zero or missing IMU valid_for_ms MUST NEVER produce passed=true.
        let zero_gate = evaluate_imu_gate_sample(&level_imu, Some(0), Some(10_000)).unwrap();
        assert!(!zero_gate.passed);
        assert!(zero_gate.valid_for_ms.is_none());

        let missing_gate = evaluate_imu_gate_sample(&level_imu, None, Some(10_000)).unwrap();
        assert!(!missing_gate.passed);
        assert!(missing_gate.valid_for_ms.is_none());

        // 12. Sub-1ms remaining window must reject instead of truncating to 0ms.
        assert!(
            sample_window_ms(Duration::from_nanos(10_000_000), 9_000_000, 10_500_000).is_none()
        );
        assert_eq!(
            sample_window_ms(Duration::from_nanos(10_000_000), 9_000_000, 12_000_000),
            Some(2)
        );

        // 13. Per-axis verified_off under overall torque_enabled still carries positive per-axis valid_for_ms.
        let mixed_axes = vec![
            (1, Some("j1".into()), measured(false, Some(9_900_000_000))),
            (2, Some("j2".into()), measured(true, Some(9_900_000_000))),
        ];
        let mixed_res = eval(Some("m3.2-body"), true, Some(200), &mixed_axes);
        assert_eq!(mixed_res.state, "torque_enabled");
        assert!(mixed_res.valid_for_ms.is_none());
        assert_eq!(mixed_res.axes[0].torque_state, "verified_off");
        assert_eq!(mixed_res.axes[0].valid_for_ms, Some(200));
        assert_eq!(mixed_res.axes[1].torque_state, "torque_on");
        assert!(mixed_res.axes[1].valid_for_ms.is_none());
    }

    #[test]
    fn body_self_test_rejects_unsampled_missing_duplicate_binding_mismatch_and_unconfigured() {
        let expected_joints: BTreeSet<String> =
            ["j1", "j2"].into_iter().map(String::from).collect();
        let expected = ("m3.2-body", &expected_joints);
        let bt = BootTime {
            boot: "boot-a".into(),
            ns: 100,
        };
        let not_sampled = || JointObservation::Fault {
            kind: "NotSampled".into(),
            detail: "outside scope".into(),
        };
        let measured = |pos: Option<f64>, vel: Option<f64>| JointObservation::Measured {
            first_observed_at: bt.clone(),
            last_observed_at: bt.clone(),
            position_rad: pos,
            velocity_rad_per_s: vel,
            torque_enabled: false,
            torque_verified_at: None,
            alarm: false,
            current_a: None,
            voltage_v: None,
            temperature_c: None,
            status_flags: None,
        };
        let run = |binding: Option<&str>,
                   samples: &[(u8, Option<String>, JointObservation)],
                   exp: Option<(&str, &BTreeSet<String>)>| {
            evaluate_body_self_test(
                &BodySampleInput {
                    connected: true,
                    binding,
                    boot: Some("boot-a"),
                    generation: None,
                    fresh: true,
                    finished_at_ns: None,
                    standby_valid_for_ms: None,
                    samples,
                },
                exp,
            )
        };

        let all_unsampled = vec![
            (1, Some("j1".into()), not_sampled()),
            (2, Some("j2".into()), not_sampled()),
        ];
        let r = run(Some("m3.2-body"), &all_unsampled, Some(expected));
        assert_eq!(r.status, "warn");
        assert!(r.detail.contains("0/2 measured, 2 unsampled"));

        let partial = vec![
            (1, Some("j1".into()), measured(None, None)),
            (2, Some("j2".into()), not_sampled()),
        ];
        assert_eq!(
            run(Some("m3.2-body"), &partial, Some(expected)).status,
            "warn"
        );

        let missing_axis = vec![(1, Some("j1".into()), measured(None, None))];
        let miss = run(Some("m3.2-body"), &missing_axis, Some(expected));
        assert_eq!(miss.status, "warn");
        assert!(miss.detail.contains("1/2 measured") && miss.detail.contains("1 missing"));

        let duplicate_id = vec![
            (1, Some("j1".into()), measured(None, None)),
            (1, Some("j2".into()), measured(None, None)),
        ];
        let dup = run(Some("m3.2-body"), &duplicate_id, Some(expected));
        assert_eq!(dup.status, "warn");
        assert!(dup.detail.contains("1 duplicate/invalid"));

        let missing_kinematics = vec![
            (1, Some("j1".into()), measured(None, None)),
            (2, Some("j2".into()), measured(Some(0.1), None)),
        ];
        let mb = run(None, &missing_kinematics, Some(expected));
        assert_eq!(mb.status, "warn");
        assert!(mb.detail.contains("missing observation binding"));

        let wb = run(Some("other-body"), &missing_kinematics, Some(expected));
        assert_eq!(wb.status, "warn");
        assert!(wb.detail.contains("binding mismatch"));

        let mk = run(Some("m3.2-body"), &missing_kinematics, Some(expected));
        assert_eq!(mk.status, "warn");
        assert!(mk.detail.contains("2 missing kinematics"));

        let healthy = vec![
            (1, Some("j1".into()), measured(Some(0.0), Some(0.0))),
            (2, Some("j2".into()), measured(Some(-0.25), Some(0.01))),
        ];
        assert_eq!(run(Some("m3.2-body"), &healthy, None).status, "warn");
        assert_eq!(
            run(Some("m3.2-body"), &healthy, Some(expected)).status,
            "pass"
        );
        assert_eq!(
            evaluate_body_self_test(&BodySampleInput::disconnected(), Some(expected)).status,
            "fail"
        );
    }

    #[tokio::test]
    async fn expected_body_fallback_upgrades_once_via_stream_and_stops_probing() {
        use std::sync::atomic::{AtomicUsize, Ordering};

        let sources = Arc::new(Sources::default());
        sources.expected_body.lock().unwrap().retry_interval = Some(Duration::from_millis(20));
        let attempts = Arc::new(AtomicUsize::new(0));
        let probe_attempts = Arc::clone(&attempts);
        sources.configure_expected_body(
            Some(("body-fallback".into(), BTreeSet::from(["j1".into()]))),
            Some(Arc::new(move |_| {
                if probe_attempts.fetch_add(1, Ordering::AcqRel) == 0 {
                    None
                } else {
                    Some((
                        "body-live".into(),
                        BTreeSet::from(["j1".into(), "j2".into()]),
                    ))
                }
            })),
        );
        let mut rx = sources.subscribe_stream().unwrap();
        let _ = tokio::time::timeout(Duration::from_secs(2), rx.recv())
            .await
            .unwrap()
            .unwrap();
        assert_eq!(sources.expected_body_snapshot().unwrap().0, "body-fallback");

        let deadline = Instant::now() + Duration::from_secs(2);
        while Instant::now() < deadline {
            let _ = tokio::time::timeout(Duration::from_secs(1), rx.recv())
                .await
                .unwrap()
                .unwrap();
            if sources
                .expected_body_snapshot()
                .is_some_and(|(b, j)| b == "body-live" && j.len() == 2)
            {
                assert!(
                    !sources
                        .refresh_expected_body_if_needed(Instant::now() + Duration::from_secs(1))
                );
                return;
            }
        }
        panic!("expected NDJSON stream to upgrade expected_body once Control recovered");
    }

    #[test]
    fn world_pose_cache_enforces_monotonic_freshness_and_exclusive_reader() {
        use std::sync::atomic::{AtomicUsize, Ordering};

        let sample = |ns: u64, inode: u64| {
            (
                json!({
                    "binding": "sim-world",
                    "sampled_at_ns": ns,
                    "root_position_m": [0.0, 0.0, 0.8],
                    "root_orientation_wxyz": [1.0, 0.0, 0.0, 0.0],
                }),
                Some((1, inode, 10, 0)),
            )
        };
        let win = Duration::from_millis(120);
        let t0 = Instant::now();
        let mut cache = WorldPoseCache::new();

        // 1. Fresh initial sample sets generation=1.
        assert!(cache.ingest(Some(sample(1000, 100)), win, t0));
        let (pose, fresh, valid_ms, generation) = cache.read_at(win, t0);
        assert_eq!(pose.unwrap()["sampled_at_ns"], 1000);
        assert!(fresh && valid_ms > 0 && generation == 1);

        // 2. Frozen sampled_at_ns expires after stale_window; transient None does not refresh it.
        let t1 = t0 + Duration::from_millis(150);
        assert!(cache.ingest(Some(sample(1000, 100)), win, t1));
        assert!(!cache.read_at(win, t1).1);
        assert!(cache.ingest(None, win, t1 + Duration::from_millis(10)));
        assert!(
            cache
                .read_at(win, t1 + Duration::from_millis(10))
                .0
                .is_none()
        );
        cache.ingest(Some(sample(1000, 100)), win, t1 + Duration::from_millis(20));
        assert!(!cache.read_at(win, t1 + Duration::from_millis(20)).1);

        // 3. Backward timestamp rejected on same source; new socket inode advances generation.
        cache.ingest(Some(sample(900, 100)), win, t1 + Duration::from_millis(30));
        assert!(
            cache
                .read_at(win, t1 + Duration::from_millis(30))
                .0
                .is_none()
        );
        let t2 = t1 + Duration::from_millis(40);
        assert!(cache.ingest(Some(sample(500, 202)), win, t2));
        let (pose, fresh, valid_ms, generation) = cache.read_at(win, t2);
        assert_eq!(pose.unwrap()["sampled_at_ns"], 500);
        assert!(fresh && valid_ms > 0 && generation == 2);

        // 4. Concurrent readers share a single exclusive background IPC reader.
        let in_flight = Arc::new(AtomicUsize::new(0));
        let max_concurrent = Arc::new(AtomicUsize::new(0));
        let (inf, maxc) = (Arc::clone(&in_flight), Arc::clone(&max_concurrent));
        let feed = Arc::new(
            WorldPoseFeed::start_with_reader(
                win,
                Duration::from_millis(15),
                Arc::new(move |_| {
                    let cur = inf.fetch_add(1, Ordering::AcqRel) + 1;
                    maxc.fetch_max(cur, Ordering::AcqRel);
                    thread::sleep(Duration::from_millis(5));
                    inf.fetch_sub(1, Ordering::AcqRel);
                    Some(sample(1000, 100))
                }),
                Notifier::default(),
            )
            .unwrap(),
        );
        let handles: Vec<_> = (0..4)
            .map(|_| {
                let f = Arc::clone(&feed);
                thread::spawn(move || f.touch_and_read())
            })
            .collect();
        for h in handles {
            assert!(h.join().unwrap().1);
        }
        assert_eq!(max_concurrent.load(Ordering::Acquire), 1);
    }

    #[test]
    fn observation_gap_and_teaching_ended_revoke_cached_feedback_until_fresh_sample() {
        use onboard_operator_client::LiveEvent;
        use onboard_robot_control_sdk::{BootTime, DeviceTransaction};

        let make_stream = || Stream {
            started: serde_json::json!({}),
            binding: "sim-body".into(),
            boot: "boot-1".into(),
            feedback: None,
            gimbal: None,
            body_feedback: None,
            standby_feedback: None,
            receipt: None,
            last_gap: None,
        };
        let make_feedback = |seq: u64| Observation::Feedback {
            sequence: seq,
            transaction: DeviceTransaction {
                generation: 1,
                request: seq,
            },
            started_at: BootTime {
                boot: "boot-1".into(),
                ns: 1_000 + seq,
            },
            finished_at: BootTime {
                boot: "boot-1".into(),
                ns: 2_000 + seq,
            },
            synchronized: true,
            samples: vec![],
        };

        let mut stream = make_stream();
        apply_observation_event(
            &mut stream,
            LiveEvent {
                observation: make_feedback(2),
                sequence: 2,
                missing: None,
                time_ns: Some(2_002),
            },
            true,
            1_000,
            Duration::from_nanos(3_000),
        );
        assert!(stream.feedback.is_some());
        apply_observation_event(
            &mut stream,
            LiveEvent {
                observation: Observation::BodyFeedback {
                    sequence: 5,
                    binding: "sim-body".into(),
                    sample: None,
                },
                sequence: 5,
                missing: Some([3, 4]),
                time_ns: Some(4_000),
            },
            true,
            1_000,
            Duration::from_nanos(4_500),
        );
        assert!(
            stream.feedback.is_none(),
            "sequence gap must immediately revoke cached joint feedback"
        );
        assert!(stream.gimbal.is_none());
        assert_eq!(stream.last_gap, Some([3, 4]));

        apply_observation_event(
            &mut stream,
            LiveEvent {
                observation: make_feedback(6),
                sequence: 6,
                missing: None,
                time_ns: Some(2_006),
            },
            true,
            1_000,
            Duration::from_nanos(5_000),
        );
        assert!(stream.feedback.is_some());

        let mut tstream = make_stream();
        apply_observation_event(
            &mut tstream,
            LiveEvent {
                observation: Observation::TeachingFeedback {
                    sequence: 2,
                    binding: "sim-body".into(),
                    grant: 9,
                    sample_index: 1,
                    started_at: BootTime {
                        boot: "boot-1".into(),
                        ns: 1_500,
                    },
                    finished_at: BootTime {
                        boot: "boot-1".into(),
                        ns: 1_600,
                    },
                    synchronized: true,
                    samples: vec![],
                },
                sequence: 2,
                missing: None,
                time_ns: Some(1_600),
            },
            true,
            1_000,
            Duration::from_nanos(2_000),
        );
        assert!(tstream.feedback.is_some());
        apply_observation_event(
            &mut tstream,
            LiveEvent {
                observation: Observation::TeachingEnded {
                    sequence: 3,
                    binding: "sim-body".into(),
                    grant: 10,
                    ended_at: BootTime {
                        boot: "boot-1".into(),
                        ns: 2_000,
                    },
                    required_samples: 1,
                },
                sequence: 3,
                missing: None,
                time_ns: Some(2_000),
            },
            true,
            1_000,
            Duration::from_nanos(2_100),
        );
        assert!(
            tstream.feedback.is_some(),
            "mismatched grant must not revoke"
        );
        apply_observation_event(
            &mut tstream,
            LiveEvent {
                observation: Observation::TeachingEnded {
                    sequence: 4,
                    binding: "sim-body".into(),
                    grant: 9,
                    ended_at: BootTime {
                        boot: "boot-1".into(),
                        ns: 2_200,
                    },
                    required_samples: 1,
                },
                sequence: 4,
                missing: None,
                time_ns: Some(2_200),
            },
            true,
            1_000,
            Duration::from_nanos(2_300),
        );
        assert!(
            tstream.feedback.is_none(),
            "matching TeachingEnded grant must revoke cached TeachingFeedback"
        );
    }
}
