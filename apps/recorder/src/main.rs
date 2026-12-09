// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

mod archive;
mod camera;
mod capture;
mod export;
mod extract;
mod inspection;
mod live;
mod playback;
mod service;
mod stop;

use std::{
    env,
    ffi::OsStr,
    io::{self, Write},
    path::Path,
    process::ExitCode,
    time::Duration,
};

use anyhow::{Context, Result, bail};
use onboard_operator_client::recording::{self, Finish, Quiescence, Response};

fn main() -> Result<ExitCode> {
    let args: Vec<_> = env::args_os().skip(1).collect();
    match args.as_slice() {
        [
            command,
            socket,
            directory,
            observations,
            uid,
            timeout,
            waypoint_bytes,
        ] if command == "serve" => service::serve(service::Config {
            endpoint: Path::new(socket),
            directory: Path::new(directory),
            observations: Path::new(observations),
            peer_uid: uid
                .to_str()
                .context("Peer UID must be text")?
                .parse()
                .context("Invalid Recorder peer UID")?,
            timeout: io_timeout(timeout)?,
            max_waypoint_bytes: waypoint_bytes
                .to_str()
                .context("Waypoint limit must be text")?
                .parse()
                .context("Invalid waypoint byte limit")?,
        }),
        [command, socket, timeout, peer_pid, peer_uid, rest @ ..] if command == "quiesce" => {
            let peer_pid = peer_pid
                .to_str()
                .context("Recorder peer PID must be text")?
                .parse()
                .context("Invalid Recorder peer PID")?;
            let peer_uid = peer_uid
                .to_str()
                .context("Recorder peer UID must be text")?
                .parse()
                .context("Invalid Recorder peer UID")?;
            let (id, finish) = if let [id, disposition @ ..] = rest {
                let id = id
                    .to_str()
                    .context("Recording ID must be text")?
                    .parse()
                    .context("Invalid recording ID")?;
                let finish = match disposition {
                    [] => None,
                    [kind] if kind == "recording" => Some(Finish::Recording),
                    [kind, binding, grant] if kind == "teaching" => Some(Finish::Teaching {
                        binding: binding.to_str().context("Binding must be text")?.into(),
                        grant: grant
                            .to_str()
                            .context("Grant must be text")?
                            .parse()
                            .context("Invalid teaching grant")?,
                    }),
                    _ => bail!("{USAGE}"),
                };
                (Some(id), finish)
            } else {
                (None, None)
            };
            let response = recording::quiesce(
                Path::new(socket),
                io_timeout(timeout)?,
                peer_pid,
                peer_uid,
                id,
                finish,
            )?;
            let Response::Quiescence(outcome) = response else {
                if let Response::Rejected(reason) = response {
                    bail!("Recorder rejected quiesce: {reason}");
                }
                bail!("Unexpected Recorder quiesce response");
            };
            let mut output = io::stdout().lock();
            serde_json::to_writer(&mut output, &outcome)?;
            writeln!(output)?;
            return Ok(if matches!(outcome, Quiescence::Incomplete { .. }) {
                ExitCode::FAILURE
            } else {
                ExitCode::SUCCESS
            });
        }
        [command, manifest, output] if command == "seal" => {
            archive::seal(Path::new(manifest), Path::new(output))
        }
        [command, input] if command == "inspect" && input != "--prefix" => {
            print_inspection(Path::new(input), false)
        }
        [command, flag, input] if command == "inspect" && flag == "--prefix" => {
            print_inspection(Path::new(input), true)
        }
        [command, input, topic, output] if command == "extract" => extract::extract(
            Path::new(input),
            [(
                topic.to_str().context("Topic must be text")?,
                Path::new(output),
            )],
            None,
        ),
        [command, input, binding, grant, first, last, limit] if command == "playback-input" => {
            let grant = grant
                .to_str()
                .context("Grant must be text")?
                .parse()
                .context("Invalid teaching grant")?;
            let first = first
                .to_str()
                .context("First sequence must be text")?
                .parse()
                .context("Invalid first sequence")?;
            let last = last
                .to_str()
                .context("Last sequence must be text")?
                .parse()
                .context("Invalid last sequence")?;
            let limit = limit
                .to_str()
                .context("Byte limit must be text")?
                .parse()
                .context("Invalid playback input byte limit")?;
            let binding = binding.to_str().context("Binding must be text")?;
            let waypoints = playback::waypoints(
                Path::new(input),
                binding,
                grant,
                Some(first..=last),
                limit,
                None,
            )?;
            let mut output = io::stdout().lock();
            output.write_all(waypoints.get().as_bytes())?;
            writeln!(output)?;
            Ok(())
        }
        [command, profile, input] if command == "export" => {
            let outcome = export::run(Path::new(profile), Path::new(input))?;
            let mut output = io::stdout().lock();
            serde_json::to_writer(&mut output, &outcome)?;
            writeln!(output)?;
            return Ok(outcome.exit_code());
        }
        [command, socket, stream, sensor, max_frame, timeout, output]
            if command == "record-camera" =>
        {
            camera::record(
                Path::new(socket),
                stream.to_str().context("Camera stream must be text")?,
                sensor.to_str().context("Camera sensor must be text")?,
                max_frame
                    .to_str()
                    .context("Camera frame limit must be text")?
                    .parse()
                    .context("Invalid camera frame limit")?,
                io_timeout(timeout)?,
                Path::new(output),
            )
        }
        [command, socket, timeout, rest @ ..]
            if command == "inspect-live" || command == "record" =>
        {
            let endpoint = Path::new(socket);
            let timeout = io_timeout(timeout)?;
            match (command.to_str(), rest) {
                (Some("inspect-live"), []) => live::inspect(endpoint, timeout),
                (Some("record"), [output]) => capture::record(endpoint, timeout, Path::new(output)),
                _ => bail!("{USAGE}"),
            }
        }
        [flag] if flag == "--help" || flag == "-h" => {
            println!("{USAGE}");
            Ok(())
        }
        [flag] if flag == "--version" || flag == "-V" => {
            println!("{} {}", env!("CARGO_PKG_NAME"), env!("CARGO_PKG_VERSION"));
            Ok(())
        }
        _ => bail!("{USAGE}"),
    }?;
    Ok(ExitCode::SUCCESS)
}

fn io_timeout(value: &OsStr) -> Result<Duration> {
    let milliseconds = value
        .to_str()
        .context("I/O timeout must be text")?
        .parse()
        .context("Invalid I/O timeout")?;
    Ok(Duration::from_millis(milliseconds))
}

fn print_inspection(input: &Path, allow_prefix: bool) -> Result<()> {
    let summary = inspection::inspect(input, allow_prefix)?;
    let mut output = io::stdout().lock();
    serde_json::to_writer(&mut output, &summary)?;
    writeln!(output)?;
    Ok(())
}

const USAGE: &str = "Usage:
  onboard-recorder serve <absolute-control-socket> <absolute-archive-directory> <absolute-observation-socket> <peer-uid> <io-timeout-ms> <max-waypoint-bytes>
  onboard-recorder quiesce <absolute-control-socket> <io-timeout-ms> <expected-peer-pid> <expected-peer-uid> [<recording-id> [recording | teaching <binding> <grant>]]
  onboard-recorder seal <manifest.json> <output.mcap>
  onboard-recorder inspect [--prefix] <input.mcap>
  onboard-recorder extract <input.mcap> <topic> <output.mcap>
  onboard-recorder playback-input <input.mcap> <binding> <teaching-grant> <first-sequence> <last-sequence> <max-bytes>
  onboard-recorder export <profile.json> <input.mcap>
  onboard-recorder inspect-live <absolute-observation-socket> <io-timeout-ms>
  onboard-recorder record <absolute-observation-socket> <io-timeout-ms> <output.mcap>
  onboard-recorder record-camera <absolute-camera-socket> <stream> <sensor> <max-frame-bytes> <io-timeout-ms> <output.mcap>";
