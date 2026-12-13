// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Same-origin tactile state hub: capacitive touch (full filtered/baseline/delta),
//! pressure transducers, and optical vision-tactile deformation/reference endpoints.

use std::{
    collections::BTreeMap,
    path::PathBuf,
    sync::{Arc, Condvar, Mutex},
    thread,
    time::{Duration, Instant},
};

use anyhow::{Result, ensure};
use onboard_operator_client::tactile::{Config, Kind, Subscription, vision_command};
use onboard_realtime_wire::{TactileSensorReading, VisionTactileReading};
use serde_json::{Value, json};

use crate::server::{self, HttpResponse, json_reply, problem};

const SAMPLE_PERIOD: Duration = Duration::from_millis(200);

pub(crate) struct TactileHub {
    samplers: BTreeMap<String, Arc<Sampler>>,
    vision: BTreeMap<String, PathBuf>,
}

impl TactileHub {
    pub(crate) fn start(
        states: Vec<(String, String, Config, Vec<u8>)>,
        vision: BTreeMap<String, PathBuf>,
        timeout: Duration,
    ) -> Result<Self> {
        let mut samplers = BTreeMap::new();
        for (dom_id, stream, config, electrodes) in states {
            let sampler = Sampler::start(stream, config, electrodes, timeout)?;
            samplers.insert(dom_id, Arc::new(sampler));
        }
        Ok(Self { samplers, vision })
    }

    pub(crate) fn handle(&self, method: &str, path: &str, deadline: Instant) -> HttpResponse {
        if let Some(id) = path
            .strip_prefix(server::TACTILE_STATE_PREFIX)
            .and_then(|rest| rest.strip_suffix("/api/tactile"))
        {
            if method != "GET" {
                return problem(405, "Use GET to read tactile sensor state.");
            }
            let Some(sampler) = self.samplers.get(id) else {
                return problem(404, "This tactile sensor is unavailable.");
            };
            return match sampler.snapshot(deadline) {
                Some(value) => json_reply(200, value),
                None => problem(503, "Tactile sample unavailable."),
            };
        }
        let Some(rest) = path.strip_prefix(server::TACTILE_PREFIX) else {
            return problem(404, "This tactile route is unavailable.");
        };
        if let Some(tail) = rest.strip_prefix("vision/") {
            return self.handle_vision(method, tail, deadline);
        }
        if method != "GET" {
            return problem(405, "Use GET to read tactile sensor state.");
        }
        if rest == "all" {
            let mut out = serde_json::Map::new();
            for (id, sampler) in &self.samplers {
                if let Some(snap) = sampler.snapshot(deadline) {
                    out.insert(id.clone(), snap);
                }
            }
            return json_reply(200, Value::Object(out));
        }
        let Some(sampler) = self.samplers.get(rest) else {
            return problem(404, "This tactile sensor is unavailable.");
        };
        match sampler.snapshot(deadline) {
            Some(value) => json_reply(200, value),
            None => problem(503, "Tactile sample unavailable."),
        }
    }

    pub(crate) fn has_sensors(&self) -> bool {
        !self.samplers.is_empty() || !self.vision.is_empty()
    }

    fn handle_vision(&self, method: &str, tail: &str, deadline: Instant) -> HttpResponse {
        let (side, cmd) = if let Some(side) = tail.strip_suffix("/confirm-reference") {
            if method != "POST" {
                return problem(405, "Use POST to confirm vision tactile reference.");
            }
            (side, "confirm_reference")
        } else if let Some(side) = tail.strip_suffix("/reset") {
            if method != "POST" {
                return problem(405, "Use POST to reset vision tactile tracking.");
            }
            (side, "reset")
        } else {
            if method != "GET" {
                return problem(405, "Use GET to read vision tactile status.");
            }
            (tail, "status")
        };
        let Some(socket) = self.vision.get(side) else {
            return problem(404, "Vision tactile sensor is not configured.");
        };
        match vision_command(socket, cmd, deadline) {
            Ok(val) => json_reply(200, val),
            Err(err) => problem(503, &format!("Vision tactile unavailable: {err}")),
        }
    }

    pub(crate) fn summary(&self, deadline: Instant) -> Value {
        let mut sensors = serde_json::Map::new();
        for (id, sampler) in &self.samplers {
            let val = sampler.snapshot(deadline).unwrap_or(Value::Null);
            sensors.insert(id.clone(), val);
        }
        let mut vision = serde_json::Map::new();
        for (side, sock) in &self.vision {
            let val = vision_command(sock, "status", deadline).unwrap_or(Value::Null);
            vision.insert(side.clone(), val);
        }
        json!({ "sensors": sensors, "vision": vision })
    }

    pub(crate) fn typed_readings(
        &self,
        deadline: Instant,
    ) -> (Vec<TactileSensorReading>, Vec<VisionTactileReading>) {
        let mut sensors = Vec::with_capacity(self.samplers.len());
        for sampler in self.samplers.values() {
            let snap = sampler.snapshot(deadline);
            let connected = snap.is_some();
            let kind = snap
                .as_ref()
                .and_then(|v| v.pointer("/source/kind").and_then(Value::as_str))
                .unwrap_or(sampler.kind.name())
                .to_owned();
            let pressed_mask = snap
                .as_ref()
                .and_then(|v| v.pointer("/sample/pressed_mask").and_then(Value::as_u64));
            let pressure_n = snap
                .as_ref()
                .and_then(|v| v.pointer("/sample/newtons").and_then(Value::as_f64));
            sensors.push(TactileSensorReading {
                id: sampler.stream.clone(),
                kind,
                connected,
                pressed_mask,
                pressure_n,
            });
        }
        let mut vision = Vec::with_capacity(self.vision.len());
        for (side, sock) in &self.vision {
            match vision_command(sock, "status", deadline) {
                Ok(val) => vision.push(VisionTactileReading {
                    side: side.clone(),
                    connected: true,
                    reference_confirmed: val.get("reference_confirmed").and_then(Value::as_bool),
                    state: val.get("state").and_then(Value::as_str).map(str::to_owned),
                }),
                Err(_) => vision.push(VisionTactileReading {
                    side: side.clone(),
                    connected: false,
                    reference_confirmed: None,
                    state: None,
                }),
            }
        }
        (sensors, vision)
    }
}

#[derive(Default)]
struct SamplerState {
    viewed: Option<Instant>,
    latest: Option<(Instant, Value)>,
    attempts: u64,
}

struct Sampler {
    stream: String,
    kind: Kind,
    state: Arc<Mutex<SamplerState>>,
    changed: Arc<Condvar>,
    timeout: Duration,
}

impl Sampler {
    fn start(
        stream: String,
        config: Config,
        electrodes: Vec<u8>,
        timeout: Duration,
    ) -> Result<Self> {
        let kind = config.kind();
        let state = Arc::new(Mutex::new(SamplerState::default()));
        let changed = Arc::new(Condvar::new());
        let worker_state = Arc::clone(&state);
        let worker_changed = Arc::clone(&changed);
        thread::Builder::new()
            .name("console-tactile-poll".into())
            .spawn(move || {
                let mut subscription: Option<Subscription> = None;
                loop {
                    {
                        let mut guard = worker_state
                            .lock()
                            .unwrap_or_else(|poisoned| poisoned.into_inner());
                        let active =
                            |s: &SamplerState| s.viewed.is_some_and(|at| at.elapsed() < timeout);
                        if !active(&guard) {
                            guard.latest = None;
                            subscription = None;
                            drop(worker_changed.wait_while(guard, |s| !active(s)));
                            continue;
                        }
                    }
                    let deadline = Instant::now() + timeout;
                    let sample = (|| -> Result<Value> {
                        let connect = |deadline| -> Result<Subscription> {
                            let connected = config.connect(deadline)?;
                            ensure!(
                                electrodes
                                    .iter()
                                    .all(|&electrode| connected.has_electrode(electrode)),
                                "Displayed electrode is outside the provider scan map"
                            );
                            Ok(connected)
                        };
                        if let Some(existing) = subscription.as_mut() {
                            match existing.sample(deadline) {
                                Ok(value) => return Ok(value),
                                Err(_) => {
                                    subscription = None;
                                    if Instant::now() >= deadline {
                                        anyhow::bail!("Tactile sample deadline elapsed");
                                    }
                                }
                            }
                        }
                        let mut connected = connect(deadline)?;
                        let value = connected.sample(deadline)?;
                        subscription = Some(connected);
                        Ok(value)
                    })();
                    let failed = sample.as_ref().err().map(|error| format!("{error:#}"));
                    if failed.is_some() {
                        subscription = None;
                    }
                    {
                        let mut guard = worker_state
                            .lock()
                            .unwrap_or_else(|poisoned| poisoned.into_inner());
                        match sample {
                            Ok(value) => guard.latest = Some((Instant::now(), value)),
                            Err(_) => guard.latest = None,
                        }
                        guard.attempts = guard.attempts.wrapping_add(1);
                        worker_changed.notify_all();
                    }
                    if let Some(message) = failed {
                        eprintln!("Tactile sampler: {message}");
                    }
                    thread::sleep(SAMPLE_PERIOD);
                }
            })?;
        Ok(Self {
            stream,
            kind,
            state,
            changed,
            timeout,
        })
    }

    fn snapshot(&self, deadline: Instant) -> Option<Value> {
        let mut guard = self
            .state
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner());
        guard.viewed = Some(Instant::now());
        self.changed.notify_all();
        if let Some((arrived, value)) = &guard.latest
            && arrived.elapsed() < self.timeout
        {
            return Some(value.clone());
        }
        let before = guard.attempts;
        let wait = deadline.saturating_duration_since(Instant::now());
        if wait.is_zero() {
            return None;
        }
        let (guard, _) = self
            .changed
            .wait_timeout_while(guard, wait, |state| state.attempts == before)
            .unwrap_or_else(|poisoned| poisoned.into_inner());
        guard
            .latest
            .as_ref()
            .filter(|(arrived, _)| arrived.elapsed() < self.timeout)
            .map(|(_, value)| value.clone())
    }
}

pub fn panel(
    id: &str,
    title: &str,
    endpoint_path: &str,
    electrodes: &BTreeMap<u8, &str>,
) -> Result<String> {
    Ok(include_str!("../web/tactile.html")
        .replace("<!-- tactile-id -->", id)
        .replace("<!-- tactile-origin -->", endpoint_path)
        .replace(
            "<!-- tactile-points -->",
            &crate::escape_html(&serde_json::to_string(electrodes)?),
        )
        .replace("<!-- tactile-title -->", &crate::escape_html(title)))
}

pub fn vision_panel(side: &str, origin: &str) -> String {
    let label = match side {
        "left" => "Left vision tactile",
        "right" => "Right vision tactile",
        _ => "Vision tactile",
    };
    let safe_side = crate::escape_html(side);
    let safe_origin = crate::escape_html(origin);
    format!(
        r#"<tr id="vision-tactile-{safe_side}" data-vision-tactile-side="{safe_side}" data-vision-tactile-origin="{safe_origin}">
  <th scope="row">{label}</th>
  <td>
    <div class="tactile-reading" role="status">Checking…</div>
    <div class="action-row">
      <button type="button" class="secondary vision-tactile-confirm">Confirm reference</button>
      <button type="button" class="secondary vision-tactile-reset">Reset</button>
    </div>
  </td>
</tr>"#
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn typed_readings_project_configured_samplers_without_json_array_guessing() {
        let state = Arc::new(Mutex::new(SamplerState {
            viewed: Some(Instant::now()),
            latest: Some((
                Instant::now(),
                json!({
                    "source": { "kind": "pressure", "stream": "left-foot" },
                    "sample": { "newtons": 12.5, "raw": 2048 }
                }),
            )),
            attempts: 1,
        }));
        let touch_state = Arc::new(Mutex::new(SamplerState {
            viewed: Some(Instant::now()),
            latest: Some((
                Instant::now(),
                json!({
                    "source": { "kind": "touch", "stream": "left-palm" },
                    "sample": { "pressed_mask": 5u64 }
                }),
            )),
            attempts: 1,
        }));
        let mut samplers = BTreeMap::new();
        samplers.insert(
            "666f6f742d6c656674".into(),
            Arc::new(Sampler {
                stream: "foot-left".into(),
                kind: Kind::Pressure,
                state,
                changed: Arc::new(Condvar::new()),
                timeout: Duration::from_secs(5),
            }),
        );
        samplers.insert(
            "70616c6d2d6c656674".into(),
            Arc::new(Sampler {
                stream: "palm-left".into(),
                kind: Kind::Touch,
                state: touch_state,
                changed: Arc::new(Condvar::new()),
                timeout: Duration::from_secs(5),
            }),
        );
        let hub = TactileHub {
            samplers,
            vision: BTreeMap::new(),
        };
        let (sensors, vision) = hub.typed_readings(Instant::now() + Duration::from_secs(1));
        assert!(vision.is_empty());
        assert_eq!(sensors.len(), 2);
        assert_eq!(sensors[0].id, "foot-left");
        assert_eq!(sensors[0].kind, "pressure");
        assert!(sensors[0].connected);
        assert_eq!(sensors[0].pressure_n, Some(12.5));
        assert_eq!(sensors[1].id, "palm-left");
        assert_eq!(sensors[1].kind, "touch");
        assert!(sensors[1].connected);
        assert_eq!(sensors[1].pressed_mask, Some(5));
    }
}
