// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use std::{
    io::{self, Write},
    path::Path,
    time::Duration,
};

use anyhow::{Context, Result};
use onboard_operator_client::{ControlClient, observation_payload};
use onboard_robot_control_sdk::Observation;
use serde_json::{Value, json};

pub fn inspect(socket: &Path, timeout: Duration) -> Result<()> {
    let mut watch = ControlClient::new(timeout)?.watch(socket)?;
    let mut output = io::stdout().lock();
    write_line(
        &mut output,
        json!({"started": observation_payload(watch.started().observation())?, "tail_coverage": "unknown"}),
    )?;
    let mut feedback = 0_u64;
    let mut receipts = 0_u64;
    let mut last_sequence = None;
    while let Some(event) = watch.next_event()? {
        if let Some([first, last]) = event.missing {
            write_line(
                &mut output,
                json!({"missing": {"first": first, "last": last}}),
            )?;
        }
        match &event.observation {
            Observation::Feedback { .. }
            | Observation::GimbalFeedback { .. }
            | Observation::BodyFeedback {
                sample: Some(_), ..
            }
            | Observation::StandbyFeedback {
                sample: Some(_), ..
            }
            | Observation::TeachingFeedback { .. } => {
                feedback += 1;
            }
            Observation::TeachingEnded { .. } => {
                write_line(
                    &mut output,
                    json!({"teaching_ended": observation_payload(&event.observation)?}),
                )?;
            }
            Observation::Receipt { .. } => receipts += 1,
            Observation::BodyFeedback { sample: None, .. }
            | Observation::StandbyFeedback { sample: None, .. } => {}
            Observation::Started { .. } => unreachable!("Verified observation event"),
        }
        last_sequence = Some(event.sequence);
    }
    let reason = watch
        .end_reason()
        .context("Missing observation end reason")?;
    drop(watch);
    write_line(
        &mut output,
        json!({
            "ended": {
                "reason": reason.as_str(),
                "tail_coverage": "unknown",
                "feedback": feedback,
                "receipts": receipts,
                "last_sequence": last_sequence
            }
        }),
    )
}

fn write_line(mut output: impl Write, value: Value) -> Result<()> {
    serde_json::to_writer(&mut output, &value)?;
    writeln!(output)?;
    output.flush()?;
    Ok(())
}
