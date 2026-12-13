// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use std::{
    os::unix::net::UnixStream,
    path::{Path, PathBuf},
    time::Instant,
};

use anyhow::{Context, Result, bail, ensure};
use onboard_hardware_sdk::provider::{
    LENGTH_BYTES, MAX_IDENTITY_BYTES, STREAM_PREFIX_BYTES, tactile as wire,
};
use serde_json::{Value, json};

use crate::unix_socket;

#[derive(Clone, Copy)]
pub enum Kind {
    Pressure,
    Touch,
}

impl Kind {
    pub fn parse(name: &str) -> Option<Self> {
        match name {
            "pressure" => Some(Self::Pressure),
            "touch" => Some(Self::Touch),
            _ => None,
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::Pressure => "pressure",
            Self::Touch => "touch",
        }
    }
}

pub struct Config {
    endpoint: PathBuf,
    kind: Kind,
    stream: String,
    bus: u32,
    address: u16,
}

impl Config {
    pub fn new(endpoint: &Path, kind: Kind, stream: &str, bus: u32, address: u16) -> Result<Self> {
        ensure!(
            endpoint.is_absolute(),
            "Tactile socket path must be absolute"
        );
        ensure!(
            !stream.is_empty() && stream.len() <= MAX_IDENTITY_BYTES,
            "Invalid tactile stream name"
        );
        ensure!(address <= 0x7f, "Invalid tactile I2C address");
        Ok(Self {
            endpoint: endpoint.into(),
            kind,
            stream: stream.into(),
            bus,
            address,
        })
    }

    pub fn kind(&self) -> Kind {
        self.kind
    }

    pub fn connect(&self, deadline: Instant) -> Result<Subscription> {
        let mut socket =
            unix_socket::connect(&self.endpoint).context("Connect to tactile provider")?;
        unix_socket::write_until(&mut socket, deadline, wire::VERSION)?;
        let mut prefix = [0; STREAM_PREFIX_BYTES];
        unix_socket::read_until(&mut socket, deadline, &mut prefix)?;
        let mut bytes = [0; wire::MAX_HEADER_BYTES];
        let header = &mut bytes[..wire::header_len(&prefix)?];
        unix_socket::read_until(&mut socket, deadline, header)?;
        let header = wire::Header::decode(header)?;
        ensure!(
            header.stream == self.stream
                && header.bus == self.bus
                && header.address == self.address,
            "Tactile source does not match the configured stream and I2C identity"
        );
        let configuration = match (&header.source, self.kind) {
            (
                wire::Source::Pressure {
                    calibration_revision,
                },
                Kind::Pressure,
            ) => {
                let revision = (!calibration_revision.is_empty()).then_some(calibration_revision);
                json!({"calibration_revision": revision})
            }
            (
                wire::Source::Touch {
                    key_codes,
                    strength_available,
                },
                Kind::Touch,
            ) => {
                json!({"key_codes": key_codes, "strength_available": strength_available})
            }
            _ => bail!("Tactile source does not match the configured kind"),
        };
        let binding = crate::hex_lower(&header.binding.id);
        Ok(Subscription {
            socket,
            decoder: header.source.into_owned(),
            source: json!({
                "kind": self.kind.name(), "stream": header.stream, "bus": header.bus,
                "address": header.address, "boot": header.binding.boot_id,
                "namespace": header.binding.time_namespace,
                "mapping_error_ns": header.binding.clock_error_ns,
                "binding": binding, "configuration": configuration
            }),
        })
    }
}

pub struct Subscription {
    socket: UnixStream,
    decoder: wire::Source<'static>,
    source: Value,
}

impl Subscription {
    pub fn has_electrode(&self, electrode: u8) -> bool {
        matches!(&self.decoder, wire::Source::Touch { key_codes, .. }
            if usize::from(electrode) < key_codes.len())
    }

    pub fn sample(&mut self, deadline: Instant) -> Result<Value> {
        unix_socket::write_until(&mut self.socket, deadline, &wire::SAMPLE_REQUEST)?;
        let mut prefix = [0; LENGTH_BYTES];
        unix_socket::read_until(&mut self.socket, deadline, &mut prefix)?;
        let mut bytes = [0; wire::MAX_SAMPLE_BYTES];
        let body = &mut bytes[..wire::sample_len(prefix)?];
        unix_socket::read_until(&mut self.socket, deadline, body)?;
        let sample = sample_json(self.decoder.decode_sample(body)?);
        Ok(json!({ "source": self.source, "sample": sample }))
    }
}

fn sample_json(sample: wire::Sample) -> Value {
    match sample {
        wire::Sample::Pressure(pressure) => json!({
            "read_start_ns": pressure.read_start_ns, "read_end_ns": pressure.read_end_ns,
            "raw": pressure.raw, "mv_per_count": pressure.millivolts_per_count,
            "mv": pressure.millivolts, "newtons": pressure.newtons
        }),
        wire::Sample::Touch(touch) => {
            let changes: Vec<_> = touch
                .changes
                .into_iter()
                .map(|change| {
                    json!({
                        "electrode": change.electrode, "pressed": change.pressed,
                        "raw_evdev_ns": change.raw_evdev_ns
                    })
                })
                .collect();
            let strength = match touch.strength {
                wire::Strength::Unavailable => json!({"state": "unavailable"}),
                wire::Strength::ReadFailed => json!({"state": "read_failed"}),
                wire::Strength::Snapshot {
                    observed_ns,
                    touch_mask,
                    out_of_range_mask,
                    over_current,
                    raw,
                    filtered,
                    baseline,
                    delta,
                } => {
                    json!({
                        "state": "present",
                        "observed_ns": observed_ns,
                        "touch_mask": touch_mask,
                        "out_of_range_mask": out_of_range_mask,
                        "over_current": over_current,
                        "raw": raw,
                        "filtered": filtered,
                        "baseline": baseline,
                        "delta": delta
                    })
                }
            };
            json!({"observed_ns": touch.observed_ns, "pressed_mask": touch.pressed_mask,
                   "lost_events": touch.lost_events, "changes": changes, "strength": strength})
        }
    }
}

pub fn vision_command(socket_path: &Path, command: &str, deadline: Instant) -> Result<Value> {
    ensure!(
        socket_path.is_absolute(),
        "Vision tactile socket path must be absolute"
    );
    ensure!(
        matches!(command, "status" | "confirm_reference" | "reset_tracking"),
        "Unsupported vision tactile command"
    );
    let mut socket = unix_socket::connect(socket_path).context("Connect to vision tactile")?;
    let line = format!("{command}\n");
    unix_socket::write_until(&mut socket, deadline, line.as_bytes())?;
    crate::audio::read_json_line(&mut socket, deadline)
}
