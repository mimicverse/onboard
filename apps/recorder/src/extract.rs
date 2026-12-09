// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use std::{cell::Cell, collections::BTreeMap, path::Path};

use anyhow::{Context, Result, ensure};
use mcap::records::MessageHeader;

use crate::{
    archive::{Archive, PROTOBUF},
    inspection::{ArchiveEntry, inspect_archive},
};

struct Projection<'a> {
    source: u16,
    target: u16,
    archive: Archive<'a>,
    written: bool,
}

pub fn extract<'a>(
    input: &Path,
    destinations: impl IntoIterator<Item = (&'a str, &'a Path)>,
    remaining: Option<&'a Cell<u64>>,
) -> Result<()> {
    let mut selected = BTreeMap::new();
    for (topic, output) in destinations {
        ensure!(!topic.trim().is_empty(), "Topic is empty");
        ensure!(!output.try_exists()?, "Archive destination already exists");
        ensure!(
            selected
                .insert(topic, (output, None::<Projection>))
                .is_none(),
            "Topic is selected more than once"
        );
    }
    inspect_archive(input, false, None, |entry| {
        match entry {
            ArchiveEntry::Channel(channel) => {
                let Some((output, projection)) = selected.get_mut(channel.topic.as_str()) else {
                    return Ok(());
                };
                if let Some(projection) = projection {
                    ensure!(
                        projection.source == channel.id,
                        "Topic has multiple source channels"
                    );
                } else {
                    ensure!(
                        channel.message_encoding == PROTOBUF,
                        "Source channel is not Protobuf"
                    );
                    let schema = channel.schema.as_ref().context("Missing Protobuf schema")?;
                    let mut archive = Archive::create_with_budget(output, remaining)?;
                    let target = archive.channel(
                        &channel.topic,
                        &schema.name,
                        &schema.data,
                        &channel.metadata,
                    )?;
                    *projection = Some(Projection {
                        source: channel.id,
                        target,
                        archive,
                        written: false,
                    });
                }
            }
            ArchiveEntry::Message(channel, header, payload, _) => {
                if let Some((_, Some(projection))) = selected.get_mut(channel.topic.as_str())
                    && projection.source == channel.id
                {
                    projection.archive.write(
                        &MessageHeader {
                            channel_id: projection.target,
                            ..*header
                        },
                        payload,
                    )?;
                    projection.written = true;
                }
            }
        }
        Ok(())
    })?;
    ensure!(
        selected
            .values()
            .all(|(_, projection)| projection.as_ref().is_some_and(|p| p.written)),
        "No messages on selected topic"
    );
    for projection in selected
        .into_values()
        .filter_map(|(_, projection)| projection)
    {
        projection.archive.publish()?;
    }
    Ok(())
}
