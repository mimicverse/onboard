// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use std::{
    cell::Cell,
    collections::{BTreeMap, btree_map::Entry},
    fs::{File, OpenOptions},
    io::{self, BufReader, BufWriter, Read, Seek, SeekFrom, Write},
    path::{Component, Path, PathBuf},
};

use anyhow::{Context, Result, bail, ensure};
use mcap::{WriteOptions, records::MessageHeader};
use prost::Message;
use prost_reflect::{DescriptorPool, DynamicMessage, MessageDescriptor};
use prost_types::{
    DescriptorProto, FieldDescriptorProto, FileDescriptorProto, FileDescriptorSet,
    field_descriptor_proto::{Label, Type},
};
use rustix::{
    fs::{Mode, OFlags, ResolveFlags, open, openat2},
    io::Errno,
};
use serde::Deserialize;
use tempfile::{NamedTempFile, TempPath};

pub const PROTOBUF: &str = "protobuf";

pub struct Archive<'a> {
    writer: mcap::Writer<ArchiveSink<'a>>,
    output: &'a Path,
}

impl<'a> Archive<'a> {
    pub fn create(output: &'a Path) -> Result<Self> {
        Self::create_with_budget(output, None)
    }

    pub fn create_with_budget(output: &'a Path, remaining: Option<&'a Cell<u64>>) -> Result<Self> {
        let temporary = NamedTempFile::new_in(parent_dir(output))
            .with_context(|| format!("Create temporary archive for {}", output.display()))?;
        let file = if remaining.is_some() {
            ArchiveFile::Append {
                path: temporary.into_temp_path(),
                position: 0,
            }
        } else {
            ArchiveFile::Open(temporary)
        };
        let writer = WriteOptions::new().use_chunks(false).create(ArchiveSink {
            file: BufWriter::new(file),
            remaining,
        })?;
        Ok(Self { writer, output })
    }

    pub fn channel(
        &mut self,
        topic: &str,
        name: &str,
        descriptor: &[u8],
        metadata: &BTreeMap<String, String>,
    ) -> Result<u16> {
        let schema = self.writer.add_schema(name, PROTOBUF, descriptor)?;
        Ok(self.writer.add_channel(schema, topic, PROTOBUF, metadata)?)
    }

    pub fn write(&mut self, header: &MessageHeader, payload: &[u8]) -> Result<()> {
        Ok(self.writer.write_to_known_channel(header, payload)?)
    }

    pub fn write_live(&mut self, channel_id: u16, time: u64, payload: &[u8]) -> Result<()> {
        self.write(
            &MessageHeader {
                channel_id,
                sequence: 0,
                log_time: time,
                publish_time: time,
            },
            payload,
        )?;
        Ok(self.writer.flush()?)
    }

    pub fn publish(self) -> Result<()> {
        let output = self.output;
        publish_archive(self.finish()?, output)
    }

    fn finish(mut self) -> Result<NamedTempFile> {
        self.writer.finish()?;
        self.writer
            .into_inner()
            .file
            .into_inner()
            .map_err(|error| error.into_error())?
            .into_temporary()
    }
}

fn publish_archive(temporary: NamedTempFile, output: &Path) -> Result<()> {
    temporary.as_file().sync_all()?;
    temporary
        .persist_noclobber(output)
        .with_context(|| format!("Publish archive {}", output.display()))?;
    sync_directory(parent_dir(output))
}

pub fn sync_directory(path: &Path) -> Result<()> {
    File::open(path)
        .and_then(|directory| directory.sync_all())
        .with_context(|| format!("Sync directory {}", path.display()))
}

struct ArchiveSink<'a> {
    file: BufWriter<ArchiveFile>,
    remaining: Option<&'a Cell<u64>>,
}

impl Write for ArchiveSink<'_> {
    fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
        // Unchunked projection appends records. Charge bytes before they reach the buffer
        // so all concurrently open shards use the same budget.
        if let Some(remaining) = self.remaining
            && bytes.len() as u64 > remaining.get()
        {
            return Err(io::Error::other("Archive exceeds staging budget"));
        }
        let written = self.file.write(bytes)?;
        if let Some(remaining) = self.remaining {
            remaining.set(remaining.get() - written as u64);
        }
        Ok(written)
    }

    fn flush(&mut self) -> io::Result<()> {
        self.file.flush()
    }
}

impl Seek for ArchiveSink<'_> {
    fn seek(&mut self, to: SeekFrom) -> io::Result<u64> {
        self.file.seek(to)
    }
}

enum ArchiveFile {
    Open(NamedTempFile),
    Append { path: TempPath, position: u64 },
}

impl ArchiveFile {
    fn into_temporary(self) -> Result<NamedTempFile> {
        match self {
            Self::Open(file) => Ok(file),
            Self::Append { path, .. } => {
                let file = OpenOptions::new().write(true).open(&path)?;
                Ok(NamedTempFile::from_parts(file, path))
            }
        }
    }
}

impl Write for ArchiveFile {
    fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
        match self {
            Self::Open(file) => file.write(bytes),
            Self::Append { path, position } => {
                // Export scratch is private. Retain the path and close its descriptor
                // between buffer flushes so the topic count does not consume the FD limit.
                let count = OpenOptions::new().append(true).open(path)?.write(bytes)?;
                *position += count as u64;
                Ok(count)
            }
        }
    }

    fn flush(&mut self) -> io::Result<()> {
        match self {
            Self::Open(file) => file.flush(),
            Self::Append { .. } => Ok(()),
        }
    }
}

impl Seek for ArchiveFile {
    fn seek(&mut self, to: SeekFrom) -> io::Result<u64> {
        match self {
            Self::Open(file) => file.seek(to),
            Self::Append { position, .. } if to == SeekFrom::Current(0) => Ok(*position),
            Self::Append { .. } => Err(io::Error::other(
                "Projected archives only support appending",
            )),
        }
    }
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Manifest {
    channels: Vec<Channel>,
    messages: Vec<Event>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Channel {
    topic: String,
    message_type: String,
    descriptor_set: PathBuf,
    metadata: BTreeMap<String, String>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Event {
    topic: String,
    sequence: u32,
    log_time_ns: u64,
    publish_time_ns: u64,
    payload: PathBuf,
}

pub fn seal(manifest_path: &Path, output: &Path) -> Result<()> {
    let source = open(
        parent_dir(manifest_path),
        OFlags::PATH | OFlags::DIRECTORY | OFlags::CLOEXEC,
        Mode::empty(),
    )
    .with_context(|| format!("Open manifest directory for {}", manifest_path.display()))?;
    let name = manifest_path
        .file_name()
        .context("Manifest must name a file")?;
    let manifest_file = source_file(&source, Path::new(name), "manifest")?;
    let manifest: Manifest = serde_json::from_reader(BufReader::new(manifest_file))
        .with_context(|| format!("Read manifest {}", manifest_path.display()))?;
    ensure!(!manifest.channels.is_empty(), "Manifest has no channels");

    let mut archive = Archive::create(output)?;

    let mut channel_ids = BTreeMap::new();
    for channel in manifest.channels {
        let Entry::Vacant(slot) = channel_ids.entry(channel.topic) else {
            bail!("Channel topic appears more than once");
        };
        ensure!(!slot.key().trim().is_empty(), "Channel topic is empty");
        let mut descriptor = Vec::new();
        source_file(&source, &channel.descriptor_set, "descriptor set")?
            .read_to_end(&mut descriptor)
            .with_context(|| format!("Read descriptor set {}", channel.descriptor_set.display()))?;
        let id = archive.channel(
            slot.key(),
            &channel.message_type,
            &descriptor,
            &channel.metadata,
        )?;
        slot.insert(id);
    }

    for event in manifest.messages {
        let channel_id = channel_ids
            .get(&event.topic)
            .with_context(|| format!("Unknown channel topic {}", event.topic))?;
        let mut payload = Vec::new();
        source_file(&source, &event.payload, "payload")?
            .read_to_end(&mut payload)
            .with_context(|| format!("Read payload {}", event.payload.display()))?;
        archive.write(
            &MessageHeader {
                channel_id: *channel_id,
                sequence: event.sequence,
                log_time: event.log_time_ns,
                publish_time: event.publish_time_ns,
            },
            &payload,
        )?;
    }

    let mut temporary = archive.finish()?;
    temporary.rewind()?;
    crate::inspection::read_archive(BufReader::new(temporary.as_file_mut()), false, None, |_| {
        Ok(())
    })
    .context("Validate staged archive")?;
    publish_archive(temporary, output)
}

fn source_file(source: &rustix::fd::OwnedFd, relative: &Path, kind: &str) -> Result<File> {
    ensure!(
        !relative.is_absolute(),
        "{kind} path must be relative to the manifest directory: {}",
        relative.display()
    );
    ensure!(
        !relative
            .components()
            .any(|part| part == Component::ParentDir),
        "{kind} path escapes the manifest directory: {}",
        relative.display()
    );
    let opened = openat2(
        source,
        relative,
        OFlags::RDONLY | OFlags::NONBLOCK | OFlags::CLOEXEC,
        Mode::empty(),
        ResolveFlags::BENEATH | ResolveFlags::NO_SYMLINKS,
    );
    let file = match opened {
        Err(Errno::LOOP) => bail!("{kind} path contains a symlink: {}", relative.display()),
        result => {
            File::from(result.with_context(|| format!("Read {kind} {}", relative.display()))?)
        }
    };
    ensure!(
        file.metadata()?.is_file(),
        "{kind} path must name a regular file: {}",
        relative.display()
    );
    Ok(file)
}

pub fn parent_dir(path: &Path) -> &Path {
    path.parent()
        .filter(|parent| !parent.as_os_str().is_empty())
        .unwrap_or_else(|| Path::new("."))
}

pub fn protobuf_type(name: &str, descriptor: &[u8]) -> Result<MessageDescriptor> {
    DescriptorPool::decode(descriptor)?
        .get_message_by_name(name)
        .with_context(|| format!("Descriptor set does not define message {name}"))
}

pub fn decode_protobuf(message_type: &MessageDescriptor, payload: &[u8]) -> Result<DynamicMessage> {
    Ok(DynamicMessage::decode(message_type.clone(), payload)?)
}

pub fn record_descriptor(file: &str, message: &str, fields: &[(i32, &str, Type)]) -> Vec<u8> {
    FileDescriptorSet {
        file: vec![FileDescriptorProto {
            name: Some(file.into()),
            package: Some("onboard.recorder.v1".into()),
            syntax: Some("proto2".into()),
            message_type: vec![DescriptorProto {
                name: Some(message.into()),
                field: fields
                    .iter()
                    .map(|&(number, name, kind)| FieldDescriptorProto {
                        name: Some(name.into()),
                        number: Some(number),
                        label: Some(Label::Optional as i32),
                        r#type: Some(kind as i32),
                        ..Default::default()
                    })
                    .collect(),
                ..Default::default()
            }],
            ..Default::default()
        }],
    }
    .encode_to_vec()
}
