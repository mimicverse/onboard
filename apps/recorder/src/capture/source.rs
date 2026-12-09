// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use anyhow::{Context, Result, bail, ensure};
use onboard_operator_client::{body_feedback_stamp, observation_gap, standby_feedback_stamp};
use onboard_robot_control_sdk::{BodyFeedbackSample, BootTime, StandbyFeedbackSample};
use serde::Deserialize;
use serde_json::Value;

use super::observation_json;

const MAX_SOURCE_JSON_BYTES: usize = 2 * 1024 * 1024;

// Sealed MCAP can also come from the public Protobuf input. Inspect its source
// projection without requiring fields outside the archive's evidence contract.
pub(crate) enum EventKind {
    Feedback,
    GimbalFeedback,
    BodyFeedback,
    StandbyFeedback,
    TeachingFeedback { grant: u64, sample_index: u64 },
    TeachingEnded { grant: u64, required_samples: u64 },
    Receipt,
}

#[derive(Deserialize)]
pub(super) struct Started {
    binding: String,
    started_at: BootTime,
    next_sequence: u64,
}

impl Started {
    pub(super) fn decode(bytes: &[u8]) -> Result<Self> {
        let mut frame = decode_observation(bytes)?;
        let raw = frame
            .get_mut("Started")
            .context("Missing observation start")?
            .take();
        let started: Self =
            serde_json::from_value(raw).context("Invalid observation start record")?;
        ensure!(
            !started.started_at.boot.is_empty(),
            "Missing observation source clock"
        );
        Ok(started)
    }

    pub(super) fn boot_id(&self) -> &str {
        &self.started_at.boot
    }

    pub(super) fn binding(&self) -> &str {
        &self.binding
    }

    pub(super) fn time_ns(&self) -> u64 {
        self.started_at.ns
    }

    pub(super) fn next_sequence(&self) -> u64 {
        self.next_sequence
    }
}

pub(crate) struct Event {
    pub kind: EventKind,
    pub payload: Value,
    pub sequence: u64,
    pub missing: Option<[u64; 2]>,
    pub time_ns: Option<u64>,
}

impl Event {
    pub(super) fn decode(
        bytes: &[u8],
        boot_id: &str,
        binding: &str,
        first_sequence: u64,
        last_sequence: Option<u64>,
    ) -> Result<Self> {
        let mut frame = decode_observation(bytes)?;
        let (kind, payload, timestamp) = if let Some(feedback) = frame.get_mut("Feedback") {
            (EventKind::Feedback, feedback, Some("finished_at"))
        } else if let Some(feedback) = frame.get_mut("GimbalFeedback") {
            ensure!(
                ["grant", "device_generation"]
                    .iter()
                    .all(|name| feedback[name].is_u64())
                    && [
                        "device_frame_sequence",
                        "uptime_ms",
                        "last_request_sequence"
                    ]
                    .iter()
                    .all(|name| feedback[name]
                        .as_u64()
                        .is_some_and(|n| u32::try_from(n).is_ok()))
                    && ["state", "active_axis", "calibrated_mask", "fault"]
                        .iter()
                        .all(|name| feedback[name]
                            .as_u64()
                            .is_some_and(|n| u8::try_from(n).is_ok())),
                "Invalid Gimbal feedback status"
            );
            let estimate = feedback
                .get("estimate")
                .context("Missing Gimbal estimate")?;
            ensure!(
                estimate.is_null()
                    || ["yaw_deg", "pitch_deg", "yaw_rate_deg_per_s"]
                        .iter()
                        .all(|name| estimate[name].is_number()),
                "Invalid Gimbal pose estimate"
            );
            (EventKind::GimbalFeedback, feedback, Some("observed_at"))
        } else if let Some(feedback) = frame.get_mut("BodyFeedback") {
            ensure!(
                feedback["binding"].as_str() == Some(binding),
                "Body feedback does not match the observation source"
            );
            (EventKind::BodyFeedback, feedback, None)
        } else if let Some(feedback) = frame.get_mut("StandbyFeedback") {
            ensure!(
                feedback["binding"].as_str() == Some(binding)
                    && feedback.get("grant").is_none()
                    && feedback.get("transaction").is_none(),
                "Standby feedback does not match the observation source"
            );
            (EventKind::StandbyFeedback, feedback, None)
        } else if let Some(feedback) = frame.get_mut("TeachingFeedback") {
            let start = &feedback["started_at"];
            let start_time = start["ns"]
                .as_u64()
                .context("Missing teaching start time")?;
            ensure!(
                feedback["binding"].as_str() == Some(binding)
                    && start["boot"].as_str() == Some(boot_id)
                    && feedback["finished_at"]["ns"]
                        .as_u64()
                        .is_some_and(|end| end >= start_time)
                    && feedback["synchronized"].is_boolean()
                    && feedback["samples"].is_array()
                    && feedback.get("transaction").is_none(),
                "Teaching feedback does not match the observation source"
            );
            let grant = feedback["grant"]
                .as_u64()
                .context("Missing teaching grant")?;
            let sample_index = feedback["sample_index"]
                .as_u64()
                .context("Missing teaching sample index")?;
            (
                EventKind::TeachingFeedback {
                    grant,
                    sample_index,
                },
                feedback,
                Some("finished_at"),
            )
        } else if let Some(ended) = frame.get_mut("TeachingEnded") {
            ensure!(
                ended["binding"].as_str() == Some(binding),
                "Teaching end does not match the observation source"
            );
            let grant = ended["grant"].as_u64().context("Missing teaching grant")?;
            let required_samples = ended["required_samples"]
                .as_u64()
                .context("Missing required teaching sample count")?;
            (
                EventKind::TeachingEnded {
                    grant,
                    required_samples,
                },
                ended,
                Some("ended_at"),
            )
        } else if let Some(receipt) = frame.get_mut("Receipt") {
            (EventKind::Receipt, receipt, Some("reported_at"))
        } else {
            bail!("Unexpected Robot Control observation");
        };
        let (time_ns, frame_boot) = if let Some(timestamp) = timestamp {
            let stamp = &payload[timestamp];
            let time_ns = stamp["ns"]
                .as_u64()
                .context("Missing observation source time")?;
            (Some(time_ns), stamp["boot"].as_str())
        } else {
            let sample = payload
                .get("sample")
                .context("Missing observation sample")?;
            let time_ns = match kind {
                EventKind::BodyFeedback => {
                    let sample = Option::<BodyFeedbackSample>::deserialize(sample)
                        .context("Invalid body feedback sample")?;
                    body_feedback_stamp(boot_id, sample.as_ref())?.map(|stamp| stamp.ns)
                }
                EventKind::StandbyFeedback => {
                    let sample = Option::<StandbyFeedbackSample>::deserialize(sample)
                        .context("Invalid standby feedback sample")?;
                    standby_feedback_stamp(boot_id, sample.as_ref())?.map(|stamp| stamp.ns)
                }
                _ => unreachable!("This observation has a direct timestamp"),
            };
            (time_ns, Some(boot_id))
        };
        let sequence = payload["sequence"]
            .as_u64()
            .context("Missing observation sequence")?;
        let missing =
            observation_gap(boot_id, frame_boot, first_sequence, last_sequence, sequence)?;
        Ok(Self {
            kind,
            payload: payload.take(),
            sequence,
            missing,
            time_ns,
        })
    }
}

fn decode_observation(bytes: &[u8]) -> Result<Value> {
    ensure!(
        bytes.len() < MAX_SOURCE_JSON_BYTES,
        "Oversized Robot Control observation"
    );
    let frame = observation_json::decode(bytes).context("Read Robot Control observation")?;
    ensure!(
        frame.as_object().is_some_and(|object| object.len() == 1),
        "Expected one Robot Control observation variant"
    );
    Ok(frame)
}
