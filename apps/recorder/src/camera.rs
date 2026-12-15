// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use std::{collections::BTreeMap, os::fd::AsFd, path::Path, time::Duration};

use anyhow::{Context, Result, ensure};
use mcap::records::MessageHeader;
use onboard_operator_client::{
    ObservationEnd,
    camera::{
        Binding as CameraBinding, Config, Frame as CameraFrame, ReadFrame, clock_domain,
        frame_bounds, minimum_frame_bytes,
    },
};
use prost::Message;
use prost_reflect::{DynamicMessage, MessageDescriptor, Value};
use prost_types::field_descriptor_proto::Type;
use serde::Serialize;

use crate::archive::{Archive, protobuf_type, record_descriptor};

const CLOCK_METADATA: [(&str, &str); 3] = [
    ("clock_epoch", "linux-time-namespace"),
    ("log_time", "source_receive_monotonic_ns"),
    ("publish_time", "source_receive_monotonic_ns"),
];
pub const MESSAGE: &str = "onboard.recorder.v1.CameraRecord";

#[derive(Default, Serialize)]
pub struct Coverage {
    frames: u64,
    known_missing: u128,
    incomparable: u64,
    last_driver_sequence: Option<u32>,
    end_reason: Option<&'static str>,
    tail_coverage: Option<&'static str>,
    #[serde(skip)]
    minimum_frame: usize,
    #[serde(skip)]
    last_received: u64,
}

impl Coverage {
    pub fn from_metadata(metadata: &BTreeMap<String, String>) -> Result<Self> {
        let value = |key| {
            metadata
                .get(key)
                .map(String::as_str)
                .with_context(|| format!("Missing camera metadata field {key}"))
        };
        let number = |key| {
            value(key)?
                .parse::<u32>()
                .with_context(|| format!("Invalid camera layout field {key}"))
        };
        let minimum_frame = minimum_frame_bytes(
            value("fourcc")?.as_bytes(),
            number("width")?,
            number("height")?,
            number("stride")?,
        )?;
        ensure!(
            CLOCK_METADATA
                .iter()
                .all(|&(key, expected)| value(key).is_ok_and(|item| item == expected)),
            "Invalid camera archive clock labels"
        );
        clock_domain(
            value("clock_boot_id")?,
            value("clock_namespace_inode")?
                .parse()
                .context("Invalid camera time namespace")?,
        )?;
        value("clock_mapping_error_ns")?
            .parse::<u64>()
            .context("Invalid camera clock mapping error")?;
        Ok(Self {
            minimum_frame,
            ..Self::default()
        })
    }

    pub fn observe(&mut self, header: &MessageHeader, record: &DynamicMessage) -> Result<()> {
        ensure!(
            self.end_reason.is_none(),
            "Camera record follows the end marker"
        );
        ensure!(
            header.sequence == 0 && header.log_time == header.publish_time,
            "Invalid camera MCAP header"
        );
        let frame_fields = [
            "pixels",
            "driver_sequence",
            "driver_skipped",
            "driver_timestamp_ns",
            "driver_timestamp_flags",
            "received_ns",
        ];
        if record.has_field_by_name("tail_unknown") {
            ensure!(
                record
                    .get_field_by_name("tail_unknown")
                    .and_then(|v| v.as_bool())
                    == Some(true)
                    && header.log_time == self.last_received
                    && !frame_fields
                        .iter()
                        .any(|name| record.has_field_by_name(name)),
                "Invalid camera end marker"
            );
            let reason = record
                .get_field_by_name("end_reason")
                .as_deref()
                .and_then(Value::as_str)
                .and_then(ObservationEnd::parse)
                .context("Invalid camera end reason")?;
            self.end_reason = Some(reason.as_str());
            self.tail_coverage = Some("unknown");
            return Ok(());
        }
        ensure!(
            !record.has_field_by_name("end_reason")
                && frame_fields
                    .iter()
                    .filter(|&&name| name != "driver_skipped")
                    .all(|name| record.has_field_by_name(name))
                && record
                    .get_field_by_name("received_ns")
                    .and_then(|value| value.as_u64())
                    == Some(header.log_time),
            "Invalid camera frame record"
        );
        let pixels = record.get_field_by_name("pixels");
        let pixels = pixels
            .as_deref()
            .and_then(Value::as_bytes)
            .context("Missing camera pixels")?;
        frame_bounds(pixels.len(), self.minimum_frame, u32::MAX as usize)?;
        self.frames += 1;
        self.last_driver_sequence = record
            .get_field_by_name("driver_sequence")
            .and_then(|value| value.as_u32());
        if record.has_field_by_name("driver_skipped") {
            self.known_missing += u128::from(
                record
                    .get_field_by_name("driver_skipped")
                    .and_then(|value| value.as_u32())
                    .context("Invalid camera missing count")?,
            );
        } else {
            self.incomparable += 1;
        }
        self.last_received = header.log_time;
        Ok(())
    }

    pub fn ended(&self) -> bool {
        self.end_reason.is_some()
    }
}

pub(crate) fn channel_metadata(
    binding: &CameraBinding,
    include_interval: bool,
) -> BTreeMap<String, String> {
    let mut metadata = BTreeMap::from([
        ("fourcc".into(), binding.format.name().into()),
        ("width".into(), binding.width.to_string()),
        ("height".into(), binding.height.to_string()),
        ("stride".into(), binding.stride.to_string()),
        ("clock_boot_id".into(), binding.boot.clone()),
        (
            "clock_namespace_inode".into(),
            binding.namespace.to_string(),
        ),
        (
            "clock_mapping_error_ns".into(),
            binding.mapping_error.to_string(),
        ),
        ("stream".into(), binding.stream.clone()),
        ("sensor_entity".into(), binding.sensor.clone()),
        ("binding_id".into(), binding.binding_id.clone()),
    ]);
    if include_interval {
        metadata.insert(
            "frame_interval_numerator".into(),
            binding.interval.0.to_string(),
        );
        metadata.insert(
            "frame_interval_denominator".into(),
            binding.interval.1.to_string(),
        );
    }
    for (key, value) in CLOCK_METADATA {
        metadata.insert(key.into(), value.into());
    }
    metadata
}

pub(crate) fn encode_frame(schema: &MessageDescriptor, frame: CameraFrame) -> Vec<u8> {
    let mut record = DynamicMessage::new(schema.clone());
    record.set_field_by_name("pixels", Value::Bytes(frame.pixels.into()));
    record.set_field_by_name("driver_sequence", Value::U32(frame.sequence));
    if let Some(skipped) = frame.skipped {
        record.set_field_by_name("driver_skipped", Value::U32(skipped));
    }
    record.set_field_by_name("driver_timestamp_ns", Value::U64(frame.timestamp));
    record.set_field_by_name("driver_timestamp_flags", Value::U32(frame.flags));
    record.set_field_by_name("received_ns", Value::U64(frame.received));
    record.encode_to_vec()
}

pub fn record(
    socket: &Path,
    expected_stream: &str,
    expected_sensor: &str,
    max_frame: usize,
    timeout: Duration,
    output: &Path,
) -> Result<()> {
    let config = Config::new(socket, expected_stream, expected_sensor, max_frame, timeout)?;
    ensure!(!output.try_exists()?, "Archive destination already exists");

    let stop = crate::stop_signal()?;
    let mut subscription = config.subscribe(Some(stop.as_fd()))?;
    let metadata = channel_metadata(&subscription.binding, true);

    let descriptor = descriptor_set();
    let schema = protobuf_type(MESSAGE, &descriptor)?;
    let mut archive = Archive::create(output)?;
    let channel = archive.channel(
        &format!("/camera/{expected_stream}"),
        MESSAGE,
        &descriptor,
        &metadata,
    )?;
    let mut last_received = 0;
    let reason = loop {
        let frame = match subscription.read(None)? {
            ReadFrame::Frame(frame) => frame,
            ReadFrame::End(reason) => break reason,
        };
        let received = frame.received;
        archive.write_live(channel, received, &encode_frame(&schema, frame))?;
        last_received = received;
    };
    drop(subscription);
    let mut end = DynamicMessage::new(schema);
    end.set_field_by_name("tail_unknown", Value::Bool(true));
    end.set_field_by_name("end_reason", Value::String(reason.as_str().into()));
    archive.write_live(channel, last_received, &end.encode_to_vec())?;
    archive.publish()
}

pub(crate) fn descriptor_set() -> Vec<u8> {
    record_descriptor(
        "onboard/recorder/v1/camera.proto",
        "CameraRecord",
        &[
            (1, "pixels", Type::Bytes),
            (2, "driver_sequence", Type::Uint32),
            (3, "driver_skipped", Type::Uint32),
            (4, "driver_timestamp_ns", Type::Uint64),
            (5, "driver_timestamp_flags", Type::Uint32),
            (6, "received_ns", Type::Uint64),
            (7, "tail_unknown", Type::Bool),
            (8, "end_reason", Type::String),
        ],
    )
}
