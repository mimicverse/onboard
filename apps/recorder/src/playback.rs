// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use std::{
    collections::{BTreeMap, BTreeSet},
    ops::RangeInclusive,
    path::Path,
    time::Instant,
};

use anyhow::{Context, Result, ensure};
use onboard_robot_control_sdk::{JointObservation, JointPosition, JointWaypoint};
use serde_json::{Value, value::RawValue};

use crate::{
    capture::{self, Event, EventKind},
    inspection::{ArchiveEntry, inspect_archive},
};

pub(crate) fn waypoints(
    input: &Path,
    binding: &str,
    grant: u64,
    range: Option<RangeInclusive<u64>>,
    max_bytes: usize,
    deadline: Option<Instant>,
) -> Result<Box<RawValue>> {
    ensure!(
        range.as_ref().is_none_or(|range| !range.is_empty()),
        "Select a nonempty teaching range"
    );
    ensure!(max_bytes >= 2, "Playback input byte limit is too small");
    let mut output = vec![b'['];
    let mut selected = None;
    let mut next = range.as_ref().map(|range| *range.start());
    let mut last_selected = None;
    let mut start = None;
    let mut coverage = TeachingCoverage::new(binding, grant);
    let summary = inspect_archive(input, false, deadline, |entry| {
        match entry {
            ArchiveEntry::Channel(channel) if channel.topic == capture::TOPIC => {
                ensure!(
                    channel
                        .schema
                        .as_ref()
                        .is_some_and(|schema| schema.name == capture::MESSAGE_TYPE),
                    "Teaching topic must use the Robot Control observation schema"
                );
                if let Some(id) = selected {
                    ensure!(
                        id == channel.id,
                        "Teaching topic has multiple source channels"
                    );
                } else {
                    selected = Some(channel.id);
                }
            }
            ArchiveEntry::Message(channel, _, _, Some(event)) if selected == Some(channel.id) => {
                let in_range = range
                    .as_ref()
                    .is_none_or(|range| range.contains(&event.sequence));
                if range.is_some() && in_range {
                    ensure!(
                        next == Some(event.sequence),
                        "Teaching range has missing sequences"
                    );
                    next = event.sequence.checked_add(1);
                }
                let Some(positions) = coverage.observe(event)? else {
                    ensure!(
                        range.is_none()
                            || !in_range
                            || !matches!(event.kind, EventKind::TeachingFeedback { .. }),
                        "Selected sample does not belong to the teaching binding and grant"
                    );
                    return Ok(());
                };
                if !in_range {
                    return Ok(());
                }
                ensure!(
                    start.is_some()
                        || range
                            .as_ref()
                            .is_none_or(|range| *range.start() == event.sequence),
                    "Teaching range must start at a sample of the selected grant"
                );
                let separator = usize::from(start.is_some());
                let time = event.time_ns.context("Missing teaching sample time")?;
                let elapsed_ns = time - *start.get_or_insert(time);
                let item = serde_json::to_vec(&JointWaypoint {
                    elapsed_ns,
                    positions: positions
                        .into_values()
                        .map(|(joint, position_rad)| JointPosition {
                            joint,
                            position_rad,
                        })
                        .collect(),
                })?;
                ensure!(
                    item.len() + separator < max_bytes - output.len(),
                    "Playback input exceeds the byte limit"
                );
                if separator != 0 {
                    output.push(b',');
                }
                output.extend(item);
                last_selected = Some(event.sequence);
            }
            _ => {}
        }
        Ok(())
    })?;
    let channel = selected.context("Archive has no teaching observations")?;
    ensure!(
        summary.capture_stopped(channel),
        "Playback input requires a capture ended by the Recorder stop operation"
    );
    coverage.complete()?;
    ensure!(
        start.is_some()
            && range.is_none_or(|range| {
                last_selected == Some(*range.end()) && next == range.end().checked_add(1)
            }),
        "Archive does not contain the complete selected teaching range"
    );
    output.push(b']');
    Ok(RawValue::from_string(String::from_utf8(output)?)?)
}

type Positions = BTreeMap<u8, (String, f64)>;

pub(crate) struct TeachingCoverage<'a> {
    binding: &'a str,
    grant: u64,
    previous: Option<u64>,
    next_sample: u64,
    ended: Option<(u64, u64, bool)>,
    layout: BTreeMap<u8, String>,
}

impl<'a> TeachingCoverage<'a> {
    pub fn new(binding: &'a str, grant: u64) -> Self {
        Self {
            binding,
            grant,
            previous: None,
            next_sample: 0,
            ended: None,
            layout: BTreeMap::new(),
        }
    }

    pub fn observe(&mut self, event: &Event) -> Result<Option<Positions>> {
        if event.payload["binding"].as_str() != Some(self.binding) {
            return Ok(None);
        }
        match event.kind {
            EventKind::TeachingEnded {
                grant,
                required_samples,
            } if grant == self.grant => {
                ensure!(
                    self.ended.is_none(),
                    "Teaching grant has multiple provider end frames"
                );
                let time = event.time_ns.context("Missing teaching end time")?;
                self.ended = Some((required_samples, time, event.missing.is_none()));
            }
            EventKind::TeachingFeedback {
                grant,
                sample_index,
            } if grant == self.grant => {
                ensure!(
                    self.ended.is_none()
                        && sample_index == self.next_sample
                        && (self.next_sample == 0 || event.missing.is_none()),
                    "Teaching grant has missing or unexpected samples"
                );
                self.next_sample = self
                    .next_sample
                    .checked_add(1)
                    .context("Too many teaching samples")?;
                let positions = positions(&event.payload["samples"])?;
                if self.layout.is_empty() {
                    self.layout = positions
                        .iter()
                        .map(|(&axis, (joint, _))| (axis, joint.clone()))
                        .collect();
                }
                ensure!(
                    positions.len() == self.layout.len()
                        && positions.iter().all(|(axis, (sample_joint, _))| self
                            .layout
                            .get(axis)
                            .is_some_and(|joint| joint == sample_joint)),
                    "Teaching joint layout changed within the range"
                );
                let time = event.time_ns.context("Missing teaching sample time")?;
                ensure!(
                    self.previous.is_none_or(|previous| time > previous),
                    "Teaching sample times must increase"
                );
                self.previous = Some(time);
                return Ok(Some(positions));
            }
            _ => {}
        }
        Ok(None)
    }

    pub fn complete(&self) -> Result<()> {
        let (required_samples, end_time, contiguous_end) = self
            .ended
            .context("Capture lacks the provider teaching end for this binding and grant")?;
        ensure!(
            required_samples == self.next_sample
                && self.previous.is_none_or(|time| time <= end_time)
                && contiguous_end,
            "The provider teaching end does not confirm complete sample coverage"
        );
        Ok(())
    }
}

fn positions(samples: &Value) -> Result<Positions> {
    let parsed: Vec<(u8, Option<String>, JointObservation)> =
        serde_json::from_value(samples.clone()).context("Invalid teaching samples")?;
    let mut positions = BTreeMap::new();
    let mut joints = BTreeSet::new();
    for (axis, joint, observation) in parsed {
        let joint = joint
            .filter(|name| !name.is_empty())
            .context("Missing teaching joint name")?;
        let JointObservation::Measured {
            position_rad,
            torque_enabled: false,
            alarm: false,
            ..
        } = observation
        else {
            anyhow::bail!("Teaching sample does not have torque-off measured feedback");
        };
        let rad = position_rad.context("Missing teaching position")?;
        ensure!(
            joints.insert(joint.clone()) && positions.insert(axis, (joint, rad)).is_none(),
            "Teaching sample contains duplicate joints"
        );
    }
    ensure!(!positions.is_empty(), "Teaching feedback has no joints");
    Ok(positions)
}
