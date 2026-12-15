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
mod session;

use std::{
    env,
    ffi::OsStr,
    io::{self, Write},
    mem::MaybeUninit,
    os::fd::{FromRawFd, OwnedFd},
    path::{Path, PathBuf},
    process::ExitCode,
    time::Duration,
};

pub(crate) fn stop_signal() -> io::Result<OwnedFd> {
    let mut signals = MaybeUninit::<libc::sigset_t>::uninit();
    // SAFETY: sigemptyset initializes signals. Subsequent calls use the same
    // valid set, and a successful signalfd call transfers a new descriptor.
    unsafe {
        if libc::sigemptyset(signals.as_mut_ptr()) != 0
            || libc::sigaddset(signals.as_mut_ptr(), libc::SIGINT) != 0
            || libc::sigaddset(signals.as_mut_ptr(), libc::SIGTERM) != 0
        {
            return Err(io::Error::last_os_error());
        }
        let result = libc::pthread_sigmask(libc::SIG_BLOCK, signals.as_ptr(), std::ptr::null_mut());
        if result != 0 {
            return Err(io::Error::from_raw_os_error(result));
        }
        let fd = libc::signalfd(-1, signals.as_ptr(), libc::SFD_CLOEXEC);
        if fd < 0 {
            return Err(io::Error::last_os_error());
        }
        Ok(OwnedFd::from_raw_fd(fd))
    }
}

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
        [command, output_dir, rest @ ..] if command == "record-session" => {
            record_session_cli(Path::new(output_dir), rest)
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

fn record_session_cli(output_dir: &Path, mut rest: &[std::ffi::OsString]) -> Result<()> {
    use onboard_operator_client::tactile::Kind as TactileKind;
    let mut cfg = session::SessionConfig::with_defaults(output_dir.to_path_buf());
    while !rest.is_empty() {
        rest = match rest {
            [flag, path, next @ ..]
                if flag == "--observations" || flag == "--gimbal-observations" =>
            {
                cfg.observations.push(PathBuf::from(path));
                next
            }
            [flag, socket, stream, sensor, max_frame, next @ ..] if flag == "--camera" => {
                cfg.cameras.push(session::CameraSource {
                    socket: PathBuf::from(socket),
                    stream: stream
                        .to_str()
                        .context("Camera stream must be text")?
                        .into(),
                    sensor: sensor
                        .to_str()
                        .context("Camera sensor must be text")?
                        .into(),
                    max_frame: max_frame
                        .to_str()
                        .context("Camera frame limit must be text")?
                        .parse()
                        .context("Invalid camera frame limit")?,
                });
                next
            }
            [flag, kind, socket, stream, bus, address, next @ ..] if flag == "--tactile" => {
                let kind = kind
                    .to_str()
                    .and_then(TactileKind::parse)
                    .context("Tactile kind must be pressure or touch")?;
                cfg.tactiles.push(session::TactileSource {
                    kind,
                    socket: PathBuf::from(socket),
                    stream: stream
                        .to_str()
                        .context("Tactile stream must be text")?
                        .into(),
                    bus: bus
                        .to_str()
                        .context("Tactile bus must be text")?
                        .parse()
                        .context("Invalid tactile bus")?,
                    address: address
                        .to_str()
                        .context("Tactile address must be text")?
                        .parse()
                        .context("Invalid tactile address")?,
                });
                next
            }
            [flag, path, next @ ..] if flag == "--audio" => {
                cfg.audio_socket = Some(PathBuf::from(path));
                next
            }
            [flag, ms, next @ ..] if flag == "--io-timeout-ms" => {
                cfg.io_timeout = io_timeout(ms)?;
                next
            }
            [flag, bytes, next @ ..] if flag == "--chunk-bytes" => {
                cfg.chunk_bytes = bytes
                    .to_str()
                    .context("Chunk bytes must be text")?
                    .parse()
                    .context("Invalid chunk bytes")?;
                next
            }
            [flag, bytes, next @ ..] if flag == "--max-segment-bytes" => {
                cfg.max_segment_bytes = bytes
                    .to_str()
                    .context("Max segment bytes must be text")?
                    .parse()
                    .context("Invalid max segment bytes")?;
                next
            }
            [flag, bytes, next @ ..] if flag == "--min-free-bytes" => {
                cfg.min_free_bytes = bytes
                    .to_str()
                    .context("Min free bytes must be text")?
                    .parse()
                    .context("Invalid min free bytes")?;
                next
            }
            _ => bail!("{USAGE}"),
        };
    }
    session::record_session(cfg)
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
  onboard-recorder record-camera <absolute-camera-socket> <stream> <sensor> <max-frame-bytes> <io-timeout-ms> <output.mcap>
  onboard-recorder record-session <output-dir> [--observations <sock>]... [--gimbal-observations <sock>] [--camera <sock> <stream> <sensor> <max-bytes>]... [--tactile <pressure|touch> <sock> <stream> <bus> <addr>]... [--audio <sock>] [--io-timeout-ms <ms>] [--chunk-bytes <bytes>] [--max-segment-bytes <bytes>] [--min-free-bytes <bytes>]";
