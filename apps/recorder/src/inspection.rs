// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use std::{
    collections::{BTreeMap, btree_map::Entry},
    fs::File,
    io::{BufRead, BufReader, ErrorKind},
    path::Path,
    time::Instant,
};

use crate::capture::Event;
use anyhow::{Context, Result, bail, ensure};
use mcap::{
    Channel, McapError, parse_record,
    read::{ChannelAccumulator, ChunkReader},
    records::{MessageHeader, Record},
    sans_io::{LinearReadEvent, LinearReader, LinearReaderOptions},
};
use prost_reflect::MessageDescriptor;
use serde::{Serialize, Serializer};

use crate::{
    archive::{PROTOBUF, decode_protobuf, protobuf_type},
    camera, capture,
};

#[derive(Serialize)]
pub struct Summary {
    messages: u64,
    channels: BTreeMap<u16, ChannelSummary>,
    #[serde(skip_serializing_if = "Option::is_none")]
    incomplete: Option<IncompleteArchive>,
}

impl Summary {
    pub fn capture_end_reason(&self) -> Option<&'static str> {
        let mut channels = self.channels.values();
        let channel = channels.next()?;
        if channels.next().is_some() || channel.topic != capture::TOPIC {
            return None;
        }
        channel.source_coverage.as_ref()?.end_reason()
    }

    pub fn capture_stopped(&self, channel: u16) -> bool {
        self.channels
            .get(&channel)
            .and_then(|summary| summary.source_coverage.as_ref())
            .is_some_and(capture::Coverage::stopped)
    }
}

#[derive(Serialize)]
struct IncompleteArchive {
    tail_coverage: &'static str,
    data_crc_validated: bool,
}

#[derive(Serialize)]
struct ChannelSummary {
    topic: String,
    messages: u64,
    last_recorded_sequence: u32,
    sequence_coverage: SequenceCoverage,
    #[serde(skip_serializing_if = "Option::is_none")]
    source_coverage: Option<capture::Coverage>,
    #[serde(skip_serializing_if = "Option::is_none")]
    camera_coverage: Option<camera::Coverage>,
}

#[derive(Serialize)]
struct SequenceCoverage {
    forward_jumps: u64,
    skipped_values: u128,
    repeated_or_decreasing: u64,
    zero_sequences: u64,
    #[serde(skip_serializing_if = "Option::is_none")]
    first_jump: Option<SequenceJump>,
    observed_span: Option<ObservedSequences>,
}

#[derive(Serialize)]
struct SequenceJump {
    after: u32,
    before: u32,
}

impl Default for SequenceCoverage {
    fn default() -> Self {
        Self {
            forward_jumps: 0,
            skipped_values: 0,
            repeated_or_decreasing: 0,
            zero_sequences: 0,
            first_jump: None,
            observed_span: Some(ObservedSequences::default()),
        }
    }
}

#[derive(Default)]
struct ObservedSequences {
    // Disjoint, inclusive runs of positive sequence values.
    runs: BTreeMap<u32, u32>,
    duplicate_sequences: u64,
    backfilled_sequences: u64,
}

impl ObservedSequences {
    fn insert(&mut self, sequence: u32) {
        let left = self
            .runs
            .range(..=sequence)
            .next_back()
            .map(|(&first, &last)| (first, last));
        if left.is_some_and(|(_, last)| sequence <= last) {
            self.duplicate_sequences += 1;
            return;
        }
        let right = self
            .runs
            .range(sequence..)
            .next()
            .map(|(&first, &last)| (first, last));
        if left.is_some() && right.is_some() {
            self.backfilled_sequences += 1;
        }

        let mut first = sequence;
        let mut last = sequence;
        if let Some((start, end)) = left
            && sequence - end == 1
        {
            first = start;
        }
        if let Some((start, end)) = right
            && start - sequence == 1
        {
            last = end;
            self.runs.remove(&start);
        }
        self.runs.insert(first, last);
    }

    fn missing_intervals(&self) -> impl Iterator<Item = SequenceJump> + '_ {
        self.runs
            .values()
            .zip(self.runs.keys().skip(1))
            .map(|(&after, &before)| SequenceJump { after, before })
    }
}

struct MissingIntervals<'a>(&'a ObservedSequences);

impl Serialize for MissingIntervals<'_> {
    fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        #[derive(Serialize)]
        struct Interval {
            first: u32,
            last: u32,
        }

        serializer.collect_seq(self.0.missing_intervals().map(|gap| Interval {
            first: gap.after + 1,
            last: gap.before - 1,
        }))
    }
}

impl Serialize for ObservedSequences {
    fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        #[derive(Serialize)]
        struct Span<'a> {
            first: u32,
            last: u32,
            distinct_values: u64,
            missing_values: u64,
            duplicate_sequences: u64,
            backfilled_sequences: u64,
            #[serde(skip_serializing_if = "Option::is_none")]
            first_missing: Option<SequenceJump>,
            missing_intervals: MissingIntervals<'a>,
        }

        let Some((&first, _)) = self.runs.first_key_value() else {
            return serializer.serialize_none();
        };
        let Some((_, &last)) = self.runs.last_key_value() else {
            return serializer.serialize_none();
        };
        let distinct_values = self
            .runs
            .iter()
            .map(|(&start, &end)| u64::from(end - start) + 1)
            .sum();
        Span {
            first,
            last,
            distinct_values,
            missing_values: u64::from(last - first) + 1 - distinct_values,
            duplicate_sequences: self.duplicate_sequences,
            backfilled_sequences: self.backfilled_sequences,
            first_missing: self.missing_intervals().next(),
            missing_intervals: MissingIntervals(self),
        }
        .serialize(serializer)
    }
}

impl ChannelSummary {
    fn observe_sequence(&mut self, sequence: u32) {
        let previous = self.last_recorded_sequence;
        let coverage = &mut self.sequence_coverage;
        if sequence == 0 {
            coverage.zero_sequences += 1;
            coverage.observed_span = None;
        } else if let Some(observed) = &mut coverage.observed_span {
            observed.insert(sequence);
        }
        if sequence != 0 && previous != 0 {
            match sequence.checked_sub(previous) {
                Some(1) => {}
                Some(distance @ 2..) => {
                    coverage.forward_jumps += 1;
                    coverage.skipped_values += u128::from(distance - 1);
                    coverage.first_jump.get_or_insert(SequenceJump {
                        after: previous,
                        before: sequence,
                    });
                }
                _ => coverage.repeated_or_decreasing += 1,
            }
        }
        self.messages += 1;
        self.last_recorded_sequence = sequence;
    }
}

#[derive(Default)]
struct Inspection {
    links: ChannelAccumulator<'static>,
    protobuf: BTreeMap<u16, MessageDescriptor>,
    channels: BTreeMap<u16, ChannelSummary>,
}

enum Section {
    Header,
    Data,
    Summary,
    End,
}

pub enum ArchiveEntry<'a> {
    Channel(&'a Channel<'static>),
    Message(
        &'a Channel<'static>,
        &'a MessageHeader,
        &'a [u8],
        Option<&'a Event>,
    ),
}

fn recorder_descriptor(name: &str) -> Option<fn() -> Vec<u8>> {
    match name {
        capture::MESSAGE_TYPE => Some(capture::descriptor_set),
        camera::MESSAGE => Some(camera::descriptor_set),
        _ => None,
    }
}

impl Inspection {
    fn observe(
        &mut self,
        record: Record<'_>,
        visit: &mut impl FnMut(ArchiveEntry<'_>) -> Result<()>,
    ) -> Result<()> {
        match record {
            Record::Schema { header, data } => {
                if let Some(descriptor) = recorder_descriptor(&header.name) {
                    ensure!(
                        header.encoding == PROTOBUF && data.as_ref() == descriptor(),
                        "Unexpected recorder descriptor for {}",
                        header.name
                    );
                }
                if header.encoding == PROTOBUF
                    && let Entry::Vacant(slot) = self.protobuf.entry(header.id)
                {
                    let message_type = protobuf_type(&header.name, &data)
                        .with_context(|| format!("Decode Protobuf schema {}", header.name))?;
                    slot.insert(message_type);
                }
                self.links.add_schema_from_slice(header, &data)?;
            }
            Record::Channel(channel) => {
                ensure!(
                    channel.message_encoding != PROTOBUF
                        || self.protobuf.contains_key(&channel.schema_id),
                    "Protobuf channel {} has no Protobuf schema",
                    channel.topic
                );
                let id = channel.id;
                self.links.add_channel(channel)?;
                let channel = self.links.get(id).context("Missing channel definition")?;
                if let Some(schema) = &channel.schema
                    && recorder_descriptor(&schema.name).is_some()
                {
                    ensure!(
                        channel.message_encoding == PROTOBUF,
                        "Recorder channel is not Protobuf"
                    );
                }
                visit(ArchiveEntry::Channel(&channel))?;
            }
            Record::Message { header, data } => {
                let channel = self
                    .links
                    .get(header.channel_id)
                    .with_context(|| format!("Unknown channel {}", header.channel_id))?;
                let entry =
                    self.channels
                        .entry(header.channel_id)
                        .or_insert_with(|| ChannelSummary {
                            topic: channel.topic.clone(),
                            messages: 0,
                            last_recorded_sequence: 0,
                            sequence_coverage: SequenceCoverage::default(),
                            source_coverage: None,
                            camera_coverage: None,
                        });
                let mut source_event = None;
                if channel.message_encoding == PROTOBUF {
                    let schema = channel.schema.as_ref().context("Missing Protobuf schema")?;
                    let descriptor = self
                        .protobuf
                        .get(&schema.id)
                        .with_context(|| format!("Unknown Protobuf schema {}", schema.id))?;
                    let record = decode_protobuf(descriptor, &data).with_context(|| {
                        format!(
                            "Decode Protobuf payload on channel {} at sequence {}",
                            channel.topic, header.sequence,
                        )
                    })?;
                    if schema.name == capture::MESSAGE_TYPE {
                        source_event = capture::observe(
                            &mut entry.source_coverage,
                            &channel.metadata,
                            &header,
                            &record,
                        )?;
                    }
                    if schema.name == camera::MESSAGE {
                        let coverage = match &mut entry.camera_coverage {
                            Some(coverage) => coverage,
                            slot @ None => {
                                slot.insert(camera::Coverage::from_metadata(&channel.metadata)?)
                            }
                        };
                        coverage.observe(&header, &record)?;
                    }
                }
                entry.observe_sequence(header.sequence);
                visit(ArchiveEntry::Message(
                    &channel,
                    &header,
                    &data,
                    source_event.as_ref(),
                ))?;
            }
            Record::Unknown { .. } => {}
            record => bail!(
                "Record opcode {} is invalid inside a chunk",
                record.opcode()
            ),
        }
        Ok(())
    }
}

pub fn inspect(input: &Path, allow_prefix: bool) -> Result<Summary> {
    inspect_archive(input, allow_prefix, None, |_| Ok(()))
}

pub(crate) fn check_deadline(deadline: Option<Instant>) -> Result<()> {
    ensure!(
        deadline.is_none_or(|end| Instant::now() < end),
        "Recorder archive read deadline elapsed"
    );
    Ok(())
}

pub fn inspect_archive(
    input: &Path,
    allow_prefix: bool,
    deadline: Option<Instant>,
    visit: impl FnMut(ArchiveEntry<'_>) -> Result<()>,
) -> Result<Summary> {
    check_deadline(deadline)?;
    let file = File::open(input).with_context(|| format!("Open archive {}", input.display()))?;
    read_archive(BufReader::new(file), allow_prefix, deadline, visit)
        .with_context(|| format!("Read archive {}", input.display()))
}

pub(crate) fn read_archive(
    mut source: impl BufRead,
    allow_prefix: bool,
    deadline: Option<Instant>,
    mut visit: impl FnMut(ArchiveEntry<'_>) -> Result<()>,
) -> Result<Summary> {
    const MAX_MCAP_RECORD_BYTES: usize = 64 * 1024 * 1024;
    let options = LinearReaderOptions::default()
        .with_record_length_limit(MAX_MCAP_RECORD_BYTES)
        .with_check_finishes_after_end_magic(true)
        .with_emit_chunks(true)
        .with_validate_data_section_crc(true)
        .with_validate_summary_section_crc(true);
    let mut reader = LinearReader::new_with_options(options);
    let mut inspection = Inspection::default();
    let mut section = Section::Header;
    let mut data_crc_validated = false;

    let incomplete = loop {
        check_deadline(deadline)?;
        let Some(event) = reader.next_event() else {
            break None;
        };
        let record = match event {
            Err(McapError::UnexpectedEof)
                if allow_prefix && !matches!(section, Section::Header) =>
            {
                break Some(IncompleteArchive {
                    tail_coverage: "unknown",
                    data_crc_validated,
                });
            }
            Err(error) => return Err(error.into()),
            Ok(LinearReadEvent::ReadRequest(need)) => {
                let bytes = match source.fill_buf() {
                    Err(error) if error.kind() == ErrorKind::Interrupted => continue,
                    result => result?,
                };
                // Feed bytes actually read so a truncated record cannot reserve its declared size.
                let count = need.min(bytes.len());
                reader.insert(count).copy_from_slice(&bytes[..count]);
                source.consume(count);
                reader.notify_read(count);
                continue;
            }
            Ok(LinearReadEvent::Record { data, opcode }) => parse_record(opcode, data)?,
        };
        match (&section, record) {
            (Section::Header, Record::Header(_)) => section = Section::Data,
            (Section::Header, _) => bail!("MCAP must begin with a Header record"),
            (Section::Data, Record::DataEnd(data_end)) => {
                data_crc_validated = data_end.data_section_crc != 0;
                section = Section::Summary;
            }
            (Section::Data, Record::Footer(_)) => bail!("MCAP is missing a DataEnd record"),
            (Section::Data, Record::Chunk { header, data }) => {
                for item in ChunkReader::new(header, &data)? {
                    check_deadline(deadline)?;
                    inspection.observe(item?, &mut visit)?;
                }
            }
            (Section::Summary, Record::Footer(_)) => section = Section::End,
            (
                Section::Data | Section::Summary,
                record @ (Record::Schema { .. } | Record::Channel(_)),
            )
            | (Section::Data, record @ Record::Message { .. }) => {
                inspection.observe(record, &mut visit)?;
            }
            (
                Section::Data,
                Record::Attachment { .. } | Record::Metadata(_) | Record::MessageIndex(_),
            )
            | (
                Section::Summary,
                Record::Statistics(_)
                | Record::ChunkIndex(_)
                | Record::AttachmentIndex(_)
                | Record::MetadataIndex(_)
                | Record::SummaryOffset(_),
            )
            | (_, Record::Unknown { .. }) => {}
            (_, record) => bail!("Unexpected MCAP record opcode {}", record.opcode()),
        }
    };

    ensure!(
        incomplete.is_some() || matches!(section, Section::End),
        "MCAP is missing a Footer record"
    );
    let channels = inspection.channels;
    if incomplete.is_none() {
        ensure!(
            channels.values().all(|channel| channel
                .source_coverage
                .as_ref()
                .is_none_or(capture::Coverage::ended)
                && channel
                    .camera_coverage
                    .as_ref()
                    .is_none_or(camera::Coverage::ended)),
            "Capture is missing its end record"
        );
    }
    let messages = channels.values().map(|channel| channel.messages).sum();
    check_deadline(deadline)?;
    Ok(Summary {
        messages,
        channels,
        incomplete,
    })
}
