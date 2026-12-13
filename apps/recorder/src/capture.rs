// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use std::{
    collections::BTreeMap,
    io::Read,
    os::{
        fd::{AsFd, BorrowedFd},
        unix::net::UnixStream,
    },
    path::Path,
    time::Duration,
};

use anyhow::{Context, Result, ensure};
use mcap::records::MessageHeader;
use onboard_operator_client::{ControlClient, ObservationEnd};
use onboard_robot_control_sdk::Observation;

use crate::{
    archive::{Archive, protobuf_type, record_descriptor},
    stop,
};
use prost::Message;
use prost_reflect::{DynamicMessage, MessageDescriptor, Value};
use prost_types::field_descriptor_proto::Type;
use serde::Serialize;

pub const MESSAGE_TYPE: &str = "onboard.recorder.v1.RobotControlObservation";
pub const TOPIC: &str = "/robot-control/observations";
mod observation_json;
mod source;

use source::Started;
pub(crate) use source::{Event, EventKind};

const CLOCK_METADATA: [(&str, &str); 3] = [
    ("clock_epoch", "robot-boot"),
    ("log_time", "source_monotonic_ns"),
    ("publish_time", "source_monotonic_ns"),
];

#[derive(Serialize)]
pub struct Coverage {
    first_expected_sequence: u64,
    last_sequence: Option<u64>,
    missing_intervals: Vec<MissingInterval>,
    end_reason: Option<&'static str>,
    tail_coverage: &'static str,
    #[serde(skip)]
    last_source_time: u64,
    #[serde(skip)]
    source_binding: String,
}

#[derive(Serialize)]
struct MissingInterval {
    first: u64,
    last: u64,
}

pub fn observe(
    coverage: &mut Option<Coverage>,
    metadata: &BTreeMap<String, String>,
    header: &MessageHeader,
    record: &DynamicMessage,
) -> Result<Option<Event>> {
    let has = |name| record.has_field_by_name(name);
    let matches = |name, expected| match expected {
        Some(expected) => {
            has(name)
                && record
                    .get_field_by_name(name)
                    .and_then(|value| value.as_u64())
                    == Some(expected)
        }
        None => !has(name),
    };
    ensure!(
        header.sequence == 0,
        "Capture sequence belongs to the Protobuf record"
    );
    if has("tail_unknown") {
        let coverage = coverage
            .as_mut()
            .context("Capture is missing its start record")?;
        ensure!(
            coverage.end_reason.is_none()
                && !has("source_json")
                && !has("source_time_ns")
                && !has("next_sequence")
                && !has("sequence")
                && !has("missing_first")
                && !has("missing_last")
                && header.log_time == coverage.last_source_time
                && header.publish_time == coverage.last_source_time
                && record
                    .get_field_by_name("tail_unknown")
                    .and_then(|v| v.as_bool())
                    == Some(true),
            "Invalid capture end record"
        );
        let reason = record
            .get_field_by_name("end_reason")
            .as_deref()
            .and_then(Value::as_str)
            .and_then(ObservationEnd::parse)
            .context("Invalid capture end reason")?;
        coverage.end_reason = Some(reason.as_str());
        return Ok(None);
    }
    ensure!(
        has("source_json") && !has("end_reason"),
        "Invalid capture source record"
    );
    let source = record.get_field_by_name("source_json");
    let source = source
        .as_deref()
        .and_then(Value::as_bytes)
        .context("Missing capture source bytes")?;
    let boot = metadata
        .get("clock_boot_id")
        .context("Missing capture clock boot ID")?;
    match coverage {
        None => {
            let started = Started::decode(source)?;
            let time = started.time_ns();
            ensure!(
                started.boot_id() == boot
                    && CLOCK_METADATA
                        .iter()
                        .all(|&(key, value)| metadata.get(key).is_some_and(|item| item == value)),
                "Capture clock metadata does not match the source clock"
            );
            ensure!(
                matches("next_sequence", Some(started.next_sequence()))
                    && !has("sequence")
                    && !has("missing_first")
                    && !has("missing_last")
                    && matches("source_time_ns", Some(time))
                    && header.log_time == time
                    && header.publish_time == time,
                "Capture start projection does not match the source frame"
            );
            *coverage = Some(Coverage {
                first_expected_sequence: started.next_sequence(),
                last_sequence: None,
                missing_intervals: Vec::new(),
                end_reason: None,
                tail_coverage: "unknown",
                last_source_time: time,
                source_binding: started.binding().into(),
            });
            Ok(None)
        }
        Some(coverage) => {
            ensure!(
                coverage.end_reason.is_none() && !has("next_sequence"),
                "Unexpected capture record"
            );
            let event = Event::decode(
                source,
                boot,
                &coverage.source_binding,
                coverage.first_expected_sequence,
                coverage.last_sequence,
            )?;
            let time = event.time_ns.unwrap_or(coverage.last_source_time);
            ensure!(
                matches("sequence", Some(event.sequence))
                    && matches("missing_first", event.missing.map(|[first, _]| first))
                    && matches("missing_last", event.missing.map(|[_, last]| last))
                    && matches("source_time_ns", event.time_ns)
                    && header.log_time == time
                    && header.publish_time == time,
                "Capture event projection does not match the source frame"
            );
            if let Some([first, last]) = event.missing {
                coverage
                    .missing_intervals
                    .push(MissingInterval { first, last });
            }
            coverage.last_sequence = Some(event.sequence);
            coverage.last_source_time = time;
            Ok(Some(event))
        }
    }
}

impl Coverage {
    pub fn end_reason(&self) -> Option<&'static str> {
        self.end_reason
    }

    pub fn ended(&self) -> bool {
        self.end_reason.is_some()
    }

    pub fn stopped(&self) -> bool {
        self.end_reason == Some(ObservationEnd::RecorderStopped.as_str())
    }
}

pub fn record(socket: &Path, timeout: Duration, output: &Path) -> Result<()> {
    let stop = stop::signal()?;
    let operator = ControlClient::new(timeout)?;
    record_until(
        &operator,
        socket,
        Stop::Signal(stop.as_fd()),
        output,
        |_| {},
        |_, _| {},
    )
}

pub enum Stop<'a> {
    Signal(BorrowedFd<'a>),
    Service(&'a UnixStream),
}

impl Stop<'_> {
    fn fd(&self) -> BorrowedFd<'_> {
        match self {
            Self::Signal(fd) => *fd,
            Self::Service(stream) => stream.as_fd(),
        }
    }

    fn end_reason(self, observed: ObservationEnd) -> Result<ObservationEnd> {
        if let (ObservationEnd::RecorderStopped, Self::Service(mut stream)) = (observed, self) {
            // An accepted Stop writes one byte. EOF preserves the prefix after a forced shutdown.
            if stream.read(&mut [0])? == 0 {
                return Ok(ObservationEnd::RecorderInterrupted);
            }
        }
        Ok(observed)
    }
}

pub fn record_until(
    operator: &ControlClient,
    socket: &Path,
    stop: Stop<'_>,
    output: &Path,
    ready: impl FnOnce(&str),
    mut teaching: impl FnMut(u64, bool),
) -> Result<()> {
    ensure!(!output.try_exists()?, "Archive destination already exists");
    let mut watch = operator.watch_until(socket, Some(stop.fd()))?;
    let descriptor = descriptor_set();
    let message_type = protobuf_type(MESSAGE_TYPE, &descriptor)?;
    let mut archive = Archive::create(output)?;
    let started = watch.started();
    let mut time = started.clock().ns;
    let metadata = clock_metadata(&started.clock().boot);
    let channel = archive.channel(TOPIC, MESSAGE_TYPE, &descriptor, &metadata)?;
    let mut start = source_frame(
        &message_type,
        &serde_json::to_vec(started.observation())?,
        Some(time),
    );
    start.set_field_by_name("next_sequence", Value::U64(started.next_sequence()));
    archive.write_live(channel, time, &start.encode_to_vec())?;
    ready(started.binding());
    let interruption = loop {
        let event = match watch.next_event() {
            Ok(Some(event)) => event,
            Ok(None) => break None,
            Err(error) if matches!(watch.end_reason(), Some(ObservationEnd::SourceIncomplete)) => {
                break Some(error);
            }
            Err(error) => return Err(error),
        };
        // MCAP requires header times. A withdrawal uses the preceding source time
        // for indexing and leaves the observation's own timestamp absent.
        time = event.time_ns.unwrap_or(time);
        let mut record = source_frame(
            &message_type,
            &serde_json::to_vec(&event.observation)?,
            event.time_ns,
        );
        record.set_field_by_name("sequence", Value::U64(event.sequence));
        if let Some([first, last]) = event.missing {
            record.set_field_by_name("missing_first", Value::U64(first));
            record.set_field_by_name("missing_last", Value::U64(last));
        }
        if let Observation::TeachingFeedback { grant, .. } = &event.observation {
            teaching(*grant, false);
        }
        archive.write_live(channel, time, &record.encode_to_vec())?;
        if let Observation::TeachingEnded { grant, .. } = &event.observation {
            teaching(*grant, true);
        }
    };
    let reason = watch
        .end_reason()
        .context("Missing observation end reason")?;
    drop(watch);
    let reason = stop.end_reason(reason)?;
    let mut end = DynamicMessage::new(message_type);
    end.set_field_by_name("tail_unknown", Value::Bool(true));
    end.set_field_by_name("end_reason", Value::String(reason.as_str().into()));
    archive.write_live(channel, time, &end.encode_to_vec())?;
    archive.publish()?;
    match interruption {
        Some(error) => Err(error),
        None => Ok(()),
    }
}

fn clock_metadata(boot: &str) -> BTreeMap<String, String> {
    CLOCK_METADATA
        .into_iter()
        .chain([("clock_boot_id", boot)])
        .map(|(key, value)| (key.into(), value.into()))
        .collect()
}

fn source_frame(
    message_type: &MessageDescriptor,
    json: &[u8],
    time: Option<u64>,
) -> DynamicMessage {
    let mut record = DynamicMessage::new(message_type.clone());
    record.set_field_by_name("source_json", Value::Bytes(json.to_vec().into()));
    if let Some(time) = time {
        record.set_field_by_name("source_time_ns", Value::U64(time));
    }
    record
}

pub(crate) fn descriptor_set() -> Vec<u8> {
    record_descriptor(
        "onboard/recorder/v1/robot_control.proto",
        "RobotControlObservation",
        &[
            (1, "source_json", Type::Bytes),
            (2, "source_time_ns", Type::Uint64),
            (3, "next_sequence", Type::Uint64),
            (4, "sequence", Type::Uint64),
            (5, "missing_first", Type::Uint64),
            (6, "missing_last", Type::Uint64),
            (7, "tail_unknown", Type::Bool),
            (8, "end_reason", Type::String),
        ],
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::inspection::{ArchiveEntry, inspect_archive};
    use onboard_robot_control_sdk::{BodyFeedbackSample, BootTime, send_observation};
    use std::{os::unix::net::UnixListener, thread};

    #[test]
    fn records_body_feedback_and_untimed_withdrawal_with_original_sequence() -> Result<()> {
        let directory = tempfile::tempdir()?;
        let output = directory.path().join("body.mcap");
        let socket = directory.path().join("observation.sock");
        let source = UnixListener::bind(&socket)?;
        let provider = thread::spawn(move || -> Result<()> {
            let (mut receiver, _) = source.accept()?;
            let stamp = |ns| BootTime {
                boot: "fixture-boot".into(),
                ns,
            };
            for observation in [
                Observation::Started {
                    binding: "fixture".into(),
                    started_at: stamp(10),
                    next_sequence: 20,
                },
                Observation::BodyFeedback {
                    sequence: 20,
                    binding: "fixture".into(),
                    sample: Some(BodyFeedbackSample {
                        first_observed_at: stamp(12),
                        last_observed_at: stamp(14),
                        valid_until: stamp(25),
                        angular_velocity_rad_per_s: [0.25, 0.0, -0.5],
                        projected_gravity: [0.0, 0.0, -1.0],
                        orientation_wxyz: None,
                    }),
                },
                Observation::BodyFeedback {
                    sequence: 22,
                    binding: "fixture".into(),
                    sample: None,
                },
                Observation::TeachingEnded {
                    sequence: 23,
                    binding: "fixture".into(),
                    grant: 2,
                    ended_at: stamp(26),
                    required_samples: 0,
                },
            ] {
                send_observation(&mut receiver, &observation)?;
            }
            Ok(())
        });
        let (stop, _sender) = UnixStream::pair()?;
        let operator = ControlClient::new(Duration::from_secs(2))?;
        record_until(
            &operator,
            &socket,
            Stop::Service(&stop),
            &output,
            |_| {},
            |_, _| {},
        )?;
        provider.join().expect("Observation fixture thread")?;

        let mut events = Vec::new();
        inspect_archive(&output, false, None, |entry| {
            if let ArchiveEntry::Message(_, header, _, Some(event)) = entry {
                events.push((
                    event.sequence,
                    event.time_ns,
                    header.log_time,
                    event.missing,
                ));
                if event.sequence == 20 {
                    assert_eq!(event.payload["sample"]["first_observed_at"]["ns"], 12);
                    assert_eq!(event.payload["sample"]["valid_until"]["ns"], 25);
                }
                if event.sequence == 22 {
                    assert_eq!(event.payload.get("sample"), Some(&serde_json::Value::Null));
                }
            }
            Ok(())
        })?;
        assert_eq!(
            events,
            vec![
                (20, Some(14), 14, None),
                (22, None, 14, Some([21, 21])),
                (23, Some(26), 26, None),
            ]
        );
        Ok(())
    }

    #[test]
    fn stores_full_source_sequences_and_intervals_in_an_mcap_archive() -> Result<()> {
        let directory = tempfile::tempdir()?;
        let file = directory.path().join("coverage.mcap");
        let descriptor = descriptor_set();
        let schema = protobuf_type(MESSAGE_TYPE, &descriptor)?;
        let mut archive = Archive::create(&file)?;
        let channel = archive.channel(
            "/fixture",
            MESSAGE_TYPE,
            &descriptor,
            &clock_metadata("fixture-boot"),
        )?;
        let mut start = source_frame(
            &schema,
            br#"{"Started":{"binding":"fixture","started_at":{"boot":"fixture-boot","ns":1},"next_sequence":0}}"#,
            Some(1),
        );
        start.set_field_by_name("next_sequence", Value::U64(0));
        archive.write_live(channel, 1, &start.encode_to_vec())?;
        let mut event = source_frame(
            &schema,
            br#"{"Feedback":{"sequence":18446744073709551615,"finished_at":{"boot":"fixture-boot","ns":2}}}"#,
            Some(2),
        );
        event.set_field_by_name("sequence", Value::U64(u64::MAX));
        event.set_field_by_name("missing_first", Value::U64(0));
        event.set_field_by_name("missing_last", Value::U64(u64::MAX - 1));
        archive.write_live(channel, 2, &event.encode_to_vec())?;
        let mut end = DynamicMessage::new(schema);
        end.set_field_by_name("tail_unknown", Value::Bool(true));
        end.set_field_by_name(
            "end_reason",
            Value::String(ObservationEnd::SourceClosed.as_str().into()),
        );
        archive.write_live(channel, 2, &end.encode_to_vec())?;
        archive.publish()?;
        let summary = serde_json::to_value(crate::inspection::inspect(&file, false)?)?;
        let coverage = &summary["channels"][channel.to_string()]["source_coverage"];
        assert_eq!(coverage["first_expected_sequence"].as_u64(), Some(0));
        assert_eq!(coverage["last_sequence"].as_u64(), Some(u64::MAX));
        assert_eq!(coverage["missing_intervals"][0]["first"].as_u64(), Some(0));
        assert_eq!(
            coverage["missing_intervals"][0]["last"].as_u64(),
            Some(u64::MAX - 1)
        );
        assert_eq!(coverage["tail_coverage"], "unknown");
        Ok(())
    }

    #[test]
    fn rejects_coverage_claims_at_seal_before_publication() -> Result<()> {
        let directory = tempfile::tempdir()?;
        let directory = directory.path();
        let descriptor = descriptor_set();
        let schema = protobuf_type(MESSAGE_TYPE, &descriptor)?;
        let mut record = source_frame(&schema, b"{}", Some(1));
        record.set_field_by_name("next_sequence", Value::U64(0));
        std::fs::write(directory.join("frame.pb"), record.encode_to_vec())?;
        std::fs::write(directory.join("schema.desc"), descriptor)?;
        let manifest = directory.join("manifest.json");
        std::fs::write(
            &manifest,
            serde_json::to_vec(&serde_json::json!({
                "channels": [{
                    "topic": "/fixture",
                    "message_type": MESSAGE_TYPE,
                    "descriptor_set": "schema.desc",
                    "metadata": clock_metadata("fixture-boot"),
                }],
                "messages": [{
                    "topic": "/fixture",
                    "sequence": 0,
                    "log_time_ns": 1,
                    "publish_time_ns": 1,
                    "payload": "frame.pb",
                }],
            }))?,
        )?;
        let output = directory.join("rejected.mcap");
        let result = crate::archive::seal(&manifest, &output);
        assert!(result.is_err());
        assert!(!output.exists());
        assert_eq!(std::fs::read_dir(directory)?.count(), 3);
        Ok(())
    }
}
