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
use onboard_robot_control_sdk::{BodyFeedbackSample, Observation, StandbyFeedbackSample};
use serde_json::{Value, json};
use tokio::sync::mpsc;

use crate::server::StreamSlot;

type Latest = Arc<Mutex<Option<Stream>>>;
pub(super) type Notifier = Arc<(Mutex<u64>, Condvar)>;

const STREAM_MIN_INTERVAL: Duration = Duration::from_millis(50);
const STREAM_HEARTBEAT: Duration = Duration::from_millis(500);

#[derive(Default)]
pub struct Sources {
    pub body: Option<Observations>,
    pub gimbal: Option<Observations>,
    pub world_pose: Option<Arc<crate::model::Model>>,
    pub emergency_stop: Option<crate::control::EmergencyStop>,
    pub expected_body: Mutex<Option<(String, BTreeSet<String>)>>,
    pub(super) notifier: Notifier,
}

impl Sources {
    pub fn has_control_observations(&self) -> bool {
        self.body.is_some() || self.gimbal.is_some()
    }

    pub fn configured(&self) -> bool {
        self.has_control_observations()
            || self
                .world_pose
                .as_ref()
                .is_some_and(|model| model.has_pose_socket())
    }

    pub fn has_expected_body(&self) -> bool {
        self.expected_body
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
            .is_some()
    }

    pub fn set_expected_body(&self, expected: (String, BTreeSet<String>)) {
        if expected.0.is_empty() || expected.1.is_empty() {
            return;
        }
        *self
            .expected_body
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner()) = Some(expected);
    }

    pub fn snapshot(&self) -> io::Result<Value> {
        let expected = self
            .expected_body
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
            .clone();
        // Read auxiliary IPC sources BEFORE body observation so torque/IMU TTLs are stamped
        // at emission time and never aged by up to 100 ms of world_pose waiting.
        let world_pose = self
            .world_pose
            .as_ref()
            .filter(|model| model.has_pose_socket())
            .map(|model| {
                model
                    .read_pose_value(Instant::now() + Duration::from_millis(100))
                    .unwrap_or(Value::Null)
            });
        let gimbal_observation = self
            .gimbal
            .as_ref()
            .map(Observations::snapshot)
            .transpose()?;
        let mut body = self
            .body
            .as_ref()
            .map(|obs| obs.snapshot_with_expected(expected.as_ref()))
            .transpose()?
            .unwrap_or_else(|| {
                let mut v = json!({"connected": false});
                v["torque_safety"] = evaluate_torque_safety(
                    &v,
                    expected.as_ref().map(|(b, j)| (b.as_str(), j)),
                    None,
                    None,
                    None,
                );
                v
            });
        if body.get("server_monotonic_ms").is_none() {
            body["server_monotonic_ms"] = json!(monotonic_now_ms());
        }
        if let Some(gimbal) = gimbal_observation {
            body["gimbal_observation"] = gimbal;
        }
        if let Some(pose) = world_pose {
            body["world_pose"] = pose;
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
            let wait_window = if sources
                .world_pose
                .as_ref()
                .is_some_and(|model| model.has_pose_socket())
            {
                STREAM_MIN_INTERVAL
            } else {
                STREAM_HEARTBEAT
            };
            loop {
                let Ok(permit) = handle.block_on(tx.reserve()) else {
                    break;
                };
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
                        .wait_timeout_while(guard, wait_window, |current| *current == revision),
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
}

struct Stream {
    started: Value,
    boot: String,
    last_gap: Option<[u64; 2]>,
    feedback: Option<(Instant, Observation)>,
    standby_feedback: Option<StandbyFeedbackSample>,
    gimbal: Option<(Instant, Observation)>,
    body_feedback: Option<BodyFeedbackSample>,
    receipt: Option<Observation>,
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
        })
    }

    pub fn snapshot(&self) -> io::Result<Value> {
        self.snapshot_with_expected(None)
    }

    pub fn snapshot_with_expected(
        &self,
        expected: Option<&(String, BTreeSet<String>)>,
    ) -> io::Result<Value> {
        let latest = self
            .latest
            .lock()
            .map_err(|_| io::Error::other("Observation state unavailable"))?;
        let Some(stream) = latest.as_ref() else {
            let mut out = json!({"connected": false});
            out["torque_safety"] = evaluate_torque_safety(
                &out,
                expected.map(|(b, j)| (b.as_str(), j)),
                Some(self.local_boot.as_str()),
                None,
                self.local_max_age,
            );
            return Ok(out);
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
        let gimbal_recent = stream
            .gimbal
            .as_ref()
            .is_some_and(|(at, _)| at.elapsed() <= self.receive_window);
        let gimbal = stream
            .gimbal
            .as_ref()
            .map(|(_, frame)| gimbal_snapshot(frame, gimbal_recent, now))
            .transpose()?;
        let mut out = json!({
            "connected": true,
            "server_monotonic_ms": now.map(|d| d.as_millis() as u64),
            "started": stream.started,
            "feedback_generation": feedback["transaction"]["generation"].as_u64().map(|generation| generation.to_string()),
            "feedback": feedback,
            "feedback_recently_received": standby.is_some() || stream.feedback.as_ref().is_some_and(|(at, _)| at.elapsed() <= self.receive_window),
            "feedback_fresh": standby.map(|_| true).or(fresh),
            "standby_feedback_valid_for_ms": standby.map(|(_, remaining)| remaining),
            "gimbal": gimbal,
            "gimbal_recently_received": gimbal_recent,
            "body_feedback": body_feedback.map(|(sample, _)| sample),
            "body_feedback_valid_for_ms": body_feedback.map(|(_, remaining)| remaining),
            "receipt": stream.receipt.as_ref().map(observation_payload).transpose()?,
            "last_gap": stream.last_gap,
        });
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
        out["torque_safety"] = evaluate_torque_safety(
            &out,
            expected.map(|(b, j)| (b.as_str(), j)),
            Some(stream.boot.as_str()),
            now,
            torque_max_age,
        );
        out["imu_gate"] = evaluate_imu_gate(&out).unwrap_or(Value::Null);
        Ok(out)
    }
}

/// Authoritative server-side IMU level & stationary gate evaluation shared across
/// `/api/control/observations*`, `/api/setup/status`, and `/api/setup/imu/level-check`.
pub fn evaluate_imu_gate(obs: &Value) -> Option<Value> {
    if obs.get("connected").and_then(Value::as_bool) != Some(true) {
        return None;
    }
    let body = obs.get("body_feedback")?;
    let g_arr = body.get("projected_gravity")?.as_array()?;
    let w_arr = body.get("angular_velocity_rad_per_s")?.as_array()?;
    if g_arr.len() != 3 || w_arr.len() != 3 {
        return None;
    }
    let g = [g_arr[0].as_f64()?, g_arr[1].as_f64()?, g_arr[2].as_f64()?];
    let w = [w_arr[0].as_f64()?, w_arr[1].as_f64()?, w_arr[2].as_f64()?];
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
    let valid_for_ms = obs
        .get("body_feedback_valid_for_ms")
        .and_then(Value::as_u64)
        .filter(|&ms| ms > 0);
    let server_now_ms = obs.get("server_monotonic_ms").and_then(Value::as_u64);
    let valid_until_ms = server_now_ms
        .zip(valid_for_ms)
        .map(|(n, rem)| n.saturating_add(rem));
    let live_valid = valid_for_ms.is_some();
    let passed = live_valid && tilt_deg < 2.0 && gyro_norm < 0.05;
    Some(json!({
        "tilt_deg": (tilt_deg * 1000.0).round() / 1000.0,
        "gyro_norm_rad_s": (gyro_norm * 10000.0).round() / 10000.0,
        "projected_gravity": g,
        "passed": passed,
        "valid_for_ms": valid_for_ms,
        "valid_until_ms": valid_until_ms,
        "label": if !live_valid {
            "Expired telemetry"
        } else if passed {
            "Level and stationary"
        } else {
            "Hold still / level"
        },
        "detail": if !live_valid {
            "IMU telemetry validity window is missing or expired."
        } else if passed {
            "IMU is level (< 2.0 deg) and stationary (< 0.05 rad/s)."
        } else {
            "Keep the robot level and stationary to pass the IMU level check."
        }
    }))
}

/// Authoritative server-side torque-off verification for `/setup` and observation consumers.
/// Only returns `"torque_off_confirmed"` when connected, binding matches, telemetry is fresh,
/// every expected joint is present without faults/alarms, `torque_enabled == false`, every
/// axis carries a valid, fresh `torque_verified_at` timestamp from the active boot, and a
/// positive remaining validity window (`valid_for_ms > 0`) exists.
pub fn evaluate_torque_safety(
    obs: &Value,
    expected: Option<(&str, &BTreeSet<String>)>,
    expected_boot: Option<&str>,
    now: Option<Duration>,
    max_age: Option<Duration>,
) -> Value {
    let expected_axes = expected.map(|(_, joints)| joints.len()).unwrap_or(0);
    let obs_binding = obs
        .pointer("/started/binding")
        .and_then(Value::as_str)
        .filter(|b| !b.is_empty());
    let obs_boot = expected_boot.or_else(|| {
        obs.pointer("/started/clock/boot")
            .and_then(Value::as_str)
            .filter(|b| !b.is_empty())
    });
    let generation = obs
        .get("feedback_generation")
        .and_then(Value::as_str)
        .map(str::to_owned);
    let now_ms = now.map(|d| d.as_millis() as u64);
    let verdict = |state: &str,
                   label: String,
                   detail: String,
                   verified_axes: usize,
                   expected_count: usize,
                   enabled_axes: usize,
                   valid_for_ms: Option<u64>,
                   axes: Vec<Value>| {
        let valid_until_ms = now_ms
            .zip(valid_for_ms)
            .map(|(n, rem)| n.saturating_add(rem));
        json!({
            "state": state,
            "label": label,
            "detail": detail,
            "verified_axes": verified_axes,
            "expected_axes": expected_count,
            "enabled_axes": enabled_axes,
            "binding": obs_binding,
            "boot": obs_boot,
            "generation": generation,
            "valid_for_ms": valid_for_ms,
            "valid_until_ms": valid_until_ms,
            "axes": axes,
        })
    };
    if obs.get("connected").and_then(Value::as_bool) != Some(true) {
        return verdict(
            "unknown",
            "Unknown".into(),
            "Body observation stream is disconnected.".into(),
            0,
            expected_axes,
            0,
            None,
            Vec::new(),
        );
    }
    let samples = obs
        .pointer("/feedback/samples")
        .and_then(Value::as_array)
        .map(Vec::as_slice)
        .unwrap_or(&[]);
    if samples.is_empty() {
        return verdict(
            "unknown",
            "Unknown".into(),
            "Waiting for joint telemetry.".into(),
            0,
            expected_axes,
            0,
            None,
            Vec::new(),
        );
    }
    let fresh = obs.get("feedback_fresh").and_then(Value::as_bool) == Some(true);
    let binding_matches = expected
        .filter(|(b, set)| !b.is_empty() && !set.is_empty())
        .is_some_and(|(b, _)| obs_binding == Some(b));

    let mut min_remaining_ms: Option<u64> = obs
        .get("standby_feedback_valid_for_ms")
        .and_then(Value::as_u64);
    if let (Some(now_dur), Some(limit), Some(finished_ns)) = (
        now,
        max_age,
        obs.pointer("/feedback/finished_at/ns")
            .and_then(Value::as_u64),
    ) {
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
    let mut enabled_axes = 0usize;
    let mut verified_off_axes = 0usize;
    let mut unverified_off_axes = 0usize;
    let mut axes_out: Vec<Value> = Vec::with_capacity(samples.len());

    let expected_joints = expected.map(|(_, joints)| joints);
    for entry in samples {
        let axis_id_opt = entry.get(0).and_then(Value::as_u64);
        let joint_name_opt = entry
            .get(1)
            .and_then(Value::as_str)
            .filter(|name| !name.is_empty());
        let (Some(axis_id), Some(joint_name)) = (axis_id_opt, joint_name_opt) else {
            invalid_or_duplicate += 1;
            axes_out.push(json!({
                "id": axis_id_opt,
                "joint": joint_name_opt,
                "torque_state": "invalid",
                "torque_label": "Invalid",
                "status_label": "Invalid axis",
                "fault": true,
            }));
            continue;
        };
        let dup_id = !seen_ids.insert(axis_id);
        let dup_joint = !seen_joints.insert(joint_name);
        if dup_id || dup_joint {
            invalid_or_duplicate += 1;
            axes_out.push(json!({
                "id": axis_id,
                "joint": joint_name,
                "torque_state": "duplicate",
                "torque_label": "Duplicate",
                "status_label": "Duplicate axis",
                "fault": true,
            }));
            continue;
        }
        let in_expected = expected_joints.is_some_and(|set| set.contains(joint_name));
        if expected_joints.is_some() && !in_expected {
            unexpected_joints += 1;
        }
        let Some(reading) = entry.get(2) else {
            faults_or_alarms += 1;
            axes_out.push(json!({
                "id": axis_id,
                "joint": joint_name,
                "torque_state": "fault",
                "torque_label": "—",
                "status_label": "Fault: missing reading",
                "fault": true,
            }));
            continue;
        };
        if let Some(fault) = reading.get("Fault") {
            faults_or_alarms += 1;
            let kind = fault.get("kind").and_then(Value::as_str).unwrap_or("error");
            let detail = fault.get("detail").and_then(Value::as_str).unwrap_or(kind);
            let not_sampled = kind == "NotSampled";
            axes_out.push(json!({
                "id": axis_id,
                "joint": joint_name,
                "torque_state": if not_sampled { "not_sampled" } else { "fault" },
                "torque_label": "—",
                "status_label": if not_sampled { "Not sampled".to_owned() } else { format!("Fault: {detail}") },
                "fault": !not_sampled,
            }));
            continue;
        }
        let Some(m) = reading.get("Measured") else {
            faults_or_alarms += 1;
            axes_out.push(json!({
                "id": axis_id,
                "joint": joint_name,
                "torque_state": "fault",
                "torque_label": "—",
                "status_label": "Fault: unmeasured",
                "fault": true,
            }));
            continue;
        };
        let has_alarm = m.get("alarm").and_then(Value::as_bool) == Some(true);
        if has_alarm {
            faults_or_alarms += 1;
        }
        let (torque_state, torque_label, axis_valid_for_ms) =
            if m.get("torque_enabled").and_then(Value::as_bool) == Some(true) {
                enabled_axes += 1;
                ("torque_on", "ON", None)
            } else if m.get("torque_enabled").and_then(Value::as_bool) == Some(false) {
                let verified_remaining = match (
                    m.pointer("/torque_verified_at/boot")
                        .and_then(Value::as_str),
                    m.pointer("/torque_verified_at/ns").and_then(Value::as_u64),
                    obs_boot,
                    now,
                    max_age,
                ) {
                    (Some(boot), Some(ns), Some(expected_b), Some(now_dur), Some(limit))
                        if boot == expected_b =>
                    {
                        now_dur
                            .checked_sub(Duration::from_nanos(ns))
                            .and_then(|age| limit.checked_sub(age))
                            .map(|rem| rem.as_millis() as u64)
                            .map(|ms| frame_remaining_ms.map_or(ms, |frame_ms| ms.min(frame_ms)))
                            .filter(|&ms| ms > 0)
                    }
                    _ => None,
                };
                if !fresh {
                    unverified_off_axes += 1;
                    ("stale", "OFF (stale)", None)
                } else if let Some(rem_ms) = verified_remaining {
                    if binding_matches && in_expected && !has_alarm {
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
            } else {
                unverified_off_axes += 1;
                ("unverified_off", "OFF (unverified)", None)
            };
        let status_label = if has_alarm {
            "Alarm"
        } else if !fresh {
            "Stale"
        } else if !binding_matches {
            "Binding mismatch"
        } else if expected_joints.is_some() && !in_expected {
            "Unexpected axis"
        } else {
            "OK"
        };
        let axis_valid_until_ms = now_ms
            .zip(axis_valid_for_ms)
            .map(|(n, rem)| n.saturating_add(rem));
        axes_out.push(json!({
            "id": axis_id,
            "joint": joint_name,
            "torque_state": torque_state,
            "torque_label": torque_label,
            "status_label": status_label,
            "fault": has_alarm,
            "valid_for_ms": axis_valid_for_ms,
            "valid_until_ms": axis_valid_until_ms,
        }));
    }

    if !fresh {
        let label = if enabled_axes > 0 {
            "Stale telemetry (last seen Torque ON)"
        } else {
            "Stale telemetry"
        };
        return verdict(
            "stale",
            label.into(),
            "Joint telemetry is stale; torque-off state cannot be confirmed.".into(),
            0,
            expected_axes,
            enabled_axes,
            None,
            axes_out,
        );
    }
    if enabled_axes > 0 {
        return verdict(
            "torque_enabled",
            format!(
                "Torque ON ({enabled_axes} axis{}) — disable before manual check",
                if enabled_axes == 1 { "" } else { "es" }
            ),
            format!("{enabled_axes} joint(s) currently report torque enabled."),
            verified_off_axes,
            expected_axes,
            enabled_axes,
            None,
            axes_out,
        );
    }
    let Some((expected_binding, expected_set)) =
        expected.filter(|(b, set)| !b.is_empty() && !set.is_empty())
    else {
        return verdict(
            "unknown",
            "Unknown (axis catalog unavailable)".into(),
            "Configured body binding and expected joint list are unavailable.".into(),
            0,
            0,
            0,
            None,
            axes_out,
        );
    };
    if obs_binding != Some(expected_binding) {
        return verdict(
            "unknown",
            "Unknown (binding mismatch)".into(),
            format!(
                "Observation binding {} does not match configured binding {expected_binding}.",
                obs_binding.unwrap_or("missing")
            ),
            0,
            expected_set.len(),
            0,
            None,
            axes_out,
        );
    }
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
        return verdict(
            "torque_off_confirmed",
            format!(
                "Torque off confirmed ({verified_off_axes}/{})",
                expected_set.len()
            ),
            "All configured joints report fresh, verified torque-off telemetry with no faults."
                .into(),
            verified_off_axes,
            expected_set.len(),
            0,
            Some(valid_ms),
            axes_out,
        );
    }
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
    verdict(
        "incomplete",
        format!(
            "Incomplete ({verified_off_axes}/{} verified)",
            expected_set.len()
        ),
        format!("Torque off not confirmed: {}.", reasons.join(", ")),
        verified_off_axes,
        expected_set.len(),
        0,
        None,
        axes_out,
    )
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
        {
            let mut latest = latest
                .lock()
                .unwrap_or_else(|poisoned| poisoned.into_inner());
            let stream = latest.as_mut().expect("Current observation stream");
            if event.missing.is_some() {
                stream.last_gap = event.missing;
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
                        && sample_window(
                            monotonic_now()?,
                            sample.finished_at.ns,
                            sample.valid_until.ns,
                        )
                        .is_some()
                    {
                        stream.feedback = None;
                        stream.standby_feedback = Some(sample);
                    }
                }
                Observation::TeachingEnded { .. } => {}
                Observation::Receipt { .. } => stream.receipt = Some(event.observation),
                Observation::Started { .. } => unreachable!("Verified observation event"),
            }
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

        // 1. Disconnected -> unknown
        let disconnected = json!({"connected": false});
        assert_eq!(
            evaluate_torque_safety(&disconnected, expected, Some("boot-a"), now, max_age)["state"],
            "unknown"
        );

        // 2. Stale observation (feedback_fresh == false) -> stale, NEVER torque_off_confirmed
        let stale = json!({
            "connected": true,
            "started": { "binding": "m3.2-body", "clock": { "boot": "boot-a", "ns": 1 } },
            "feedback_fresh": false,
            "feedback": {
                "samples": [
                    [1, "j1", { "Measured": { "torque_enabled": false, "torque_verified_at": { "boot": "boot-a", "ns": 9_900_000_000u64 }, "alarm": false } }],
                    [2, "j2", { "Measured": { "torque_enabled": false, "torque_verified_at": { "boot": "boot-a", "ns": 9_900_000_000u64 }, "alarm": false } }]
                ]
            }
        });
        assert_eq!(
            evaluate_torque_safety(&stale, expected, Some("boot-a"), now, max_age)["state"],
            "stale"
        );

        // 3. Missing torque_verified_at -> incomplete
        let missing_verified = json!({
            "connected": true,
            "started": { "binding": "m3.2-body", "clock": { "boot": "boot-a", "ns": 1 } },
            "feedback_fresh": true,
            "feedback": {
                "samples": [
                    [1, "j1", { "Measured": { "torque_enabled": false, "alarm": false } }],
                    [2, "j2", { "Measured": { "torque_enabled": false, "torque_verified_at": { "boot": "boot-a", "ns": 9_900_000_000u64 }, "alarm": false } }]
                ]
            }
        });
        assert_eq!(
            evaluate_torque_safety(&missing_verified, expected, Some("boot-a"), now, max_age)["state"],
            "incomplete"
        );

        // 4. Missing expected axis (1 of 2 joints) -> incomplete
        let partial_axes = json!({
            "connected": true,
            "started": { "binding": "m3.2-body", "clock": { "boot": "boot-a", "ns": 1 } },
            "feedback_fresh": true,
            "feedback": {
                "samples": [
                    [1, "j1", { "Measured": { "torque_enabled": false, "torque_verified_at": { "boot": "boot-a", "ns": 9_900_000_000u64 }, "alarm": false } }]
                ]
            }
        });
        assert_eq!(
            evaluate_torque_safety(&partial_axes, expected, Some("boot-a"), now, max_age)["state"],
            "incomplete"
        );

        // 5. Wrong binding -> unknown
        let wrong_binding = json!({
            "connected": true,
            "started": { "binding": "other-body", "clock": { "boot": "boot-a", "ns": 1 } },
            "feedback_fresh": true,
            "feedback": {
                "samples": [
                    [1, "j1", { "Measured": { "torque_enabled": false, "torque_verified_at": { "boot": "boot-a", "ns": 9_900_000_000u64 }, "alarm": false } }],
                    [2, "j2", { "Measured": { "torque_enabled": false, "torque_verified_at": { "boot": "boot-a", "ns": 9_900_000_000u64 }, "alarm": false } }]
                ]
            }
        });
        assert_eq!(
            evaluate_torque_safety(&wrong_binding, expected, Some("boot-a"), now, max_age)["state"],
            "unknown"
        );

        // 6. Any axis torque_enabled == true -> torque_enabled
        let torque_on = json!({
            "connected": true,
            "started": { "binding": "m3.2-body", "clock": { "boot": "boot-a", "ns": 1 } },
            "feedback_fresh": true,
            "feedback": {
                "samples": [
                    [1, "j1", { "Measured": { "torque_enabled": true, "torque_verified_at": { "boot": "boot-a", "ns": 9_900_000_000u64 }, "alarm": false } }],
                    [2, "j2", { "Measured": { "torque_enabled": false, "torque_verified_at": { "boot": "boot-a", "ns": 9_900_000_000u64 }, "alarm": false } }]
                ]
            }
        });
        assert_eq!(
            evaluate_torque_safety(&torque_on, expected, Some("boot-a"), now, max_age)["state"],
            "torque_enabled"
        );

        // 7. All axes present, fresh, verified, torque_enabled == false, matching binding -> torque_off_confirmed
        let confirmed = json!({
            "connected": true,
            "started": { "binding": "m3.2-body", "clock": { "boot": "boot-a", "ns": 1 } },
            "feedback_fresh": true,
            "feedback": {
                "samples": [
                    [1, "j1", { "Measured": { "torque_enabled": false, "torque_verified_at": { "boot": "boot-a", "ns": 9_900_000_000u64 }, "alarm": false } }],
                    [2, "j2", { "Measured": { "torque_enabled": false, "torque_verified_at": { "boot": "boot-a", "ns": 9_950_000_000u64 }, "alarm": false } }]
                ]
            }
        });
        let confirmed_res =
            evaluate_torque_safety(&confirmed, expected, Some("boot-a"), now, max_age);
        assert_eq!(confirmed_res["state"], "torque_off_confirmed");
        assert!(confirmed_res["valid_for_ms"].as_u64().unwrap_or(0) > 0);
        assert_eq!(confirmed_res["axes"][0]["torque_label"], "OFF (verified)");
        assert_eq!(confirmed_res["axes"][1]["torque_label"], "OFF (verified)");

        // Wrong binding must also mark per-axis labels unverified.
        let wrong_res =
            evaluate_torque_safety(&wrong_binding, expected, Some("boot-a"), now, max_age);
        assert_eq!(wrong_res["state"], "unknown");
        assert!(wrong_res["valid_for_ms"].is_null());
        assert_eq!(wrong_res["axes"][0]["torque_label"], "OFF (unverified)");

        // 8. Expired torque_verified_at (> max_age) -> incomplete & null valid_for_ms
        let old_verify = json!({
            "connected": true,
            "started": { "binding": "m3.2-body", "clock": { "boot": "boot-a", "ns": 1 } },
            "feedback_fresh": true,
            "feedback": {
                "samples": [
                    [1, "j1", { "Measured": { "torque_enabled": false, "torque_verified_at": { "boot": "boot-a", "ns": 9_000_000_000u64 }, "alarm": false } }],
                    [2, "j2", { "Measured": { "torque_enabled": false, "torque_verified_at": { "boot": "boot-a", "ns": 9_950_000_000u64 }, "alarm": false } }]
                ]
            }
        });
        let old_res = evaluate_torque_safety(&old_verify, expected, Some("boot-a"), now, max_age);
        assert_eq!(old_res["state"], "incomplete");
        assert!(old_res["valid_for_ms"].is_null());
        assert_eq!(old_res["axes"][0]["torque_label"], "OFF (unverified)");

        // 9. Duplicate axis -> incomplete & axis flagged duplicate
        let dup_axes = json!({
            "connected": true,
            "started": { "binding": "m3.2-body", "clock": { "boot": "boot-a", "ns": 1 } },
            "feedback_fresh": true,
            "feedback": {
                "samples": [
                    [1, "j1", { "Measured": { "torque_enabled": false, "torque_verified_at": { "boot": "boot-a", "ns": 9_950_000_000u64 }, "alarm": false } }],
                    [1, "j1", { "Measured": { "torque_enabled": false, "torque_verified_at": { "boot": "boot-a", "ns": 9_950_000_000u64 }, "alarm": false } }],
                    [2, "j2", { "Measured": { "torque_enabled": false, "torque_verified_at": { "boot": "boot-a", "ns": 9_950_000_000u64 }, "alarm": false } }]
                ]
            }
        });
        let dup_res = evaluate_torque_safety(&dup_axes, expected, Some("boot-a"), now, max_age);
        assert_eq!(dup_res["state"], "incomplete");
        assert_eq!(dup_res["axes"][1]["torque_state"], "duplicate");

        // 10. Authoritative IMU gate evaluation
        let level_imu = json!({
            "connected": true,
            "body_feedback": {
                "projected_gravity": [0.0, 0.0, -1.0],
                "angular_velocity_rad_per_s": [0.001, -0.002, 0.001],
            },
            "body_feedback_valid_for_ms": 500,
        });
        let gate = evaluate_imu_gate(&level_imu).expect("level imu");
        assert_eq!(gate["passed"], true);
        assert_eq!(gate["valid_for_ms"], 500);
        let tilted_imu = json!({
            "connected": true,
            "body_feedback": {
                "projected_gravity": [0.2, 0.0, -0.98],
                "angular_velocity_rad_per_s": [0.0, 0.0, 0.0],
            },
        });
        assert_eq!(
            evaluate_imu_gate(&tilted_imu).expect("tilted")["passed"],
            false
        );
        assert!(
            evaluate_imu_gate(
                &json!({"connected": false, "body_feedback": level_imu["body_feedback"]})
            )
            .is_none()
        );

        // 11. Zero or missing IMU valid_for_ms MUST NEVER produce passed=true.
        let zero_ttl_imu = json!({
            "connected": true,
            "body_feedback": {
                "projected_gravity": [0.0, 0.0, -1.0],
                "angular_velocity_rad_per_s": [0.0, 0.0, 0.0],
            },
            "body_feedback_valid_for_ms": 0,
        });
        let zero_gate = evaluate_imu_gate(&zero_ttl_imu).expect("zero ttl imu");
        assert_eq!(zero_gate["passed"], false);
        assert!(zero_gate["valid_for_ms"].is_null());

        let missing_ttl_imu = json!({
            "connected": true,
            "body_feedback": {
                "projected_gravity": [0.0, 0.0, -1.0],
                "angular_velocity_rad_per_s": [0.0, 0.0, 0.0],
            },
        });
        let missing_gate = evaluate_imu_gate(&missing_ttl_imu).expect("missing ttl imu");
        assert_eq!(missing_gate["passed"], false);
        assert!(missing_gate["valid_for_ms"].is_null());

        // 12. Sub-1ms remaining window must reject instead of truncating to 0ms.
        assert!(
            sample_window_ms(Duration::from_nanos(10_000_000), 9_000_000, 10_500_000).is_none()
        );
        assert_eq!(
            sample_window_ms(Duration::from_nanos(10_000_000), 9_000_000, 12_000_000),
            Some(2)
        );

        // 13. Per-axis verified_off under overall torque_enabled still carries positive per-axis valid_for_ms.
        let mixed_axes = json!({
            "connected": true,
            "started": { "binding": "m3.2-body", "clock": { "boot": "boot-a", "ns": 1 } },
            "feedback_fresh": true,
            "standby_feedback_valid_for_ms": 200,
            "feedback": {
                "samples": [
                    [1, "j1", { "Measured": { "torque_enabled": false, "torque_verified_at": { "boot": "boot-a", "ns": 9_900_000_000u64 }, "alarm": false } }],
                    [2, "j2", { "Measured": { "torque_enabled": true, "torque_verified_at": { "boot": "boot-a", "ns": 9_900_000_000u64 }, "alarm": false } }]
                ]
            }
        });
        let mixed_res = evaluate_torque_safety(&mixed_axes, expected, Some("boot-a"), now, max_age);
        assert_eq!(mixed_res["state"], "torque_enabled");
        assert!(mixed_res["valid_for_ms"].is_null());
        assert_eq!(mixed_res["axes"][0]["torque_state"], "verified_off");
        assert_eq!(mixed_res["axes"][0]["valid_for_ms"], 200);
        assert_eq!(mixed_res["axes"][1]["torque_state"], "torque_on");
        assert!(mixed_res["axes"][1]["valid_for_ms"].is_null());
    }
}
