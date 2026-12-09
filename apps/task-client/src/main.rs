// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

mod client;

use std::{
    env,
    ffi::OsStr,
    fs::File,
    io::{self, Read, Write},
    path::Path,
    process::ExitCode,
    time::Duration,
};

use anyhow::{Context, Result, bail, ensure};
use client::{Lookup, RequestKind, TaskClient};
use onboard_task_query::{Lookup as TaskLookup, LookupResult, ORIGINAL_ID_LIMIT, decode_original};

fn main() -> Result<ExitCode> {
    let args: Vec<_> = env::args_os().skip(1).collect();
    if matches!(args.as_slice(), [flag] if flag == "--help" || flag == "-h") {
        println!("{USAGE}");
        return Ok(ExitCode::SUCCESS);
    }
    if matches!(args.as_slice(), [flag] if flag == "--version" || flag == "-V") {
        println!("{} {}", env!("CARGO_PKG_NAME"), env!("CARGO_PKG_VERSION"));
        return Ok(ExitCode::SUCCESS);
    }
    let [endpoint, timeout, command, input, extra @ ..] = args.as_slice() else {
        bail!("{USAGE}");
    };

    let timeout = Duration::from_millis(number(timeout, "I/O timeout")?);
    let client = TaskClient::new(Path::new(endpoint), timeout)?;
    let response = match (command.to_str(), extra) {
        (Some("preflight"), []) => client.lookup(Lookup::Task(TaskLookup::Admission(number(
            input, "deadline",
        )?))),
        (Some("query"), []) => {
            client.lookup(Lookup::Task(TaskLookup::Task(number(input, "task ID")?)))
        }
        (Some("query-execution"), []) => {
            client.lookup(Lookup::Execution(number(input, "execution ID")?))
        }
        (Some("query-report"), [revision]) => client.lookup(Lookup::Report {
            execution_id: number(input, "execution ID")?,
            revision: number(revision, "execution revision")?,
        }),
        (Some("cancel-execution"), []) => client.cancel_execution(number(input, "execution ID")?),
        (Some("cancel-start"), []) => client.cancel_start(&read_input(Path::new(input))?),
        (Some("query-submission" | "query-amendment"), []) => {
            let path = Path::new(input);
            let bytes = read_input(path)?;
            let id = decode_original(&bytes)
                .with_context(|| format!("Decode original ID {}", path.display()))?;
            client.lookup(Lookup::Task(if command == "query-submission" {
                TaskLookup::Submission(id)
            } else {
                TaskLookup::Amendment(id)
            }))
        }
        (
            Some(action @ ("submit" | "amend" | "answer-choice" | "start" | "revise")),
            [retained],
        ) => {
            let kind = match action {
                "submit" => RequestKind::Submission,
                "amend" => RequestKind::Amendment,
                "answer-choice" => RequestKind::ChoiceAnswer,
                "start" => RequestKind::Start,
                _ => RequestKind::Revision,
            };
            client.send(kind, &read_input(Path::new(input))?, Path::new(retained))
        }
        (
            Some(
                action @ ("recover-submission" | "recover-amendment" | "recover-choice"
                | "recover-start" | "recover-revision"),
            ),
            [],
        ) => {
            let kind = match action {
                "recover-submission" => RequestKind::Submission,
                "recover-amendment" => RequestKind::Amendment,
                "recover-choice" => RequestKind::ChoiceAnswer,
                "recover-start" => RequestKind::Start,
                _ => RequestKind::Revision,
            };
            client.recover(kind, &read_input(Path::new(input))?)
        }
        _ => bail!("{USAGE}"),
    }?;

    let (body, exit) = match response {
        LookupResult::Returned(value) => (value, ExitCode::SUCCESS),
        LookupResult::Rejected(value) => (value, ExitCode::FAILURE),
    };
    let mut output = io::stdout().lock();
    serde_json::to_writer(&mut output, &body)?;
    writeln!(output)?;
    Ok(exit)
}

fn read_input(path: &Path) -> Result<Vec<u8>> {
    let mut bytes = Vec::new();
    File::open(path)
        .with_context(|| format!("Open task input {}", path.display()))?
        .take(ORIGINAL_ID_LIMIT as u64 + 1)
        .read_to_end(&mut bytes)
        .with_context(|| format!("Read task input {}", path.display()))?;
    ensure!(bytes.len() <= ORIGINAL_ID_LIMIT, "Task input is too large");
    Ok(bytes)
}

fn number(input: &OsStr, name: &str) -> Result<u64> {
    let value = input.to_str().with_context(|| format!("Invalid {name}"))?;
    value
        .parse()
        .with_context(|| format!("Invalid {name}: {value}"))
}

const USAGE: &str = "Usage:
  onboard-task <socket> <io-timeout-ms> preflight <deadline-ms>
  onboard-task <socket> <io-timeout-ms> query <task-id>
  onboard-task <socket> <io-timeout-ms> query-execution <execution-id>
  onboard-task <socket> <io-timeout-ms> query-report <execution-id> <revision>
  onboard-task <socket> <io-timeout-ms> query-submission <original-request-id.pb>
  onboard-task <socket> <io-timeout-ms> query-amendment <original-request-id.pb>
  onboard-task <socket> <io-timeout-ms> submit <submission.pb> <retained-request.pb>
  onboard-task <socket> <io-timeout-ms> amend <amendment.pb> <retained-request.pb>
  onboard-task <socket> <io-timeout-ms> answer-choice <answer.pb> <retained-request.pb>
  onboard-task <socket> <io-timeout-ms> start <start.pb> <retained-request.pb>
  onboard-task <socket> <io-timeout-ms> revise <revision.pb> <retained-request.pb>
  onboard-task <socket> <io-timeout-ms> cancel-execution <execution-id>
  onboard-task <socket> <io-timeout-ms> cancel-start <retained-start.pb>
  onboard-task <socket> <io-timeout-ms> recover-submission <retained-request.pb>
  onboard-task <socket> <io-timeout-ms> recover-amendment <retained-request.pb>
  onboard-task <socket> <io-timeout-ms> recover-choice <retained-request.pb>
  onboard-task <socket> <io-timeout-ms> recover-start <retained-request.pb>
  onboard-task <socket> <io-timeout-ms> recover-revision <retained-request.pb>";
