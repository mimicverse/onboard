// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use std::{
    fs, io,
    path::{Path, PathBuf},
    sync::{Arc, Mutex},
    thread,
    time::{Duration, Instant},
};

use anyhow::{Context, Result, ensure};
use onboard_operator_client::{ControlClient, observation_payload};
use onboard_robot_control_sdk::{BodyFeedbackSample, Observation, StandbyFeedbackSample};
use serde_json::{Value, json};

type Latest = Arc<Mutex<Option<Stream>>>;

#[derive(Default)]
pub struct Sources {
    pub body: Option<Observations>,
    pub gimbal: Option<Observations>,
}

impl Sources {
    pub fn configured(&self) -> bool {
        self.body.is_some() || self.gimbal.is_some()
    }

    pub fn snapshot(&self) -> io::Result<Value> {
        let mut body = self
            .body
            .as_ref()
            .map(Observations::snapshot)
            .transpose()?
            .unwrap_or_else(|| json!({"connected": false}));
        if let Some(gimbal) = &self.gimbal {
            body["gimbal_observation"] = gimbal.snapshot()?;
        }
        Ok(body)
    }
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
                    );
                    *shared
                        .lock()
                        .unwrap_or_else(|poisoned| poisoned.into_inner()) = None;
                    shared.clear_poison();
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
        let latest = self
            .latest
            .lock()
            .map_err(|_| io::Error::other("Observation state unavailable"))?;
        let Some(stream) = latest.as_ref() else {
            return Ok(json!({"connected": false}));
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
                || (stream.feedback.is_some() && self.local_max_age.is_some())))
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
            let remaining = sample_window(now?, sample.last_observed_at.ns, sample.valid_until.ns)?;
            Some((sample, remaining.as_millis() as u64))
        });
        let standby = stream.standby_feedback.as_ref().and_then(|sample| {
            sample_window(now?, sample.finished_at.ns, sample.valid_until.ns)
                .map(|remaining| (sample, remaining.as_millis() as u64))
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
        Ok(json!({
            "connected": true,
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
        }))
    }
}

fn sample_window(now: Duration, observed_ns: u64, deadline_ns: u64) -> Option<Duration> {
    if Duration::from_nanos(observed_ns) > now {
        return None;
    }
    let remaining = Duration::from_nanos(deadline_ns).checked_sub(now)?;
    (!remaining.is_zero()).then_some(remaining)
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

fn monotonic_now() -> io::Result<Duration> {
    let mut now = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    // SAFETY: The pointer refers to writable storage for one timespec.
    if unsafe { libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut now) } == -1 {
        return Err(io::Error::last_os_error());
    }
    Ok(Duration::new(now.tv_sec as u64, now.tv_nsec as u32))
}

fn consume(
    operator: &ControlClient,
    socket: &Path,
    binding: Option<&str>,
    local_boot: &str,
    latest: &Latest,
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
    while let Some(event) = watch.next_event()? {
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
}
