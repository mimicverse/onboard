// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Simulation-only `sim-world.sock` RPC client (`#[cfg(feature = "simulation")]` ONLY!).
//! Completely excluded from `--no-default-features` real ARM64 binaries (`0` bytes!).

use std::{
    fs,
    io::{BufRead, BufReader, Write},
    os::unix::net::UnixStream,
    path::{Path, PathBuf},
    time::Duration,
};

use anyhow::{Context, Result, bail, ensure};
use http::StatusCode;
use serde_json::{Value, json};

use super::SceneGetOutcome;

#[derive(Clone)]
pub struct SimWorldProxy {
    socket_path: PathBuf,
}

impl SimWorldProxy {
    pub fn new(socket_path: PathBuf) -> Self {
        Self { socket_path }
    }

    pub fn call(&self, request: &Value) -> Result<Value> {
        self.call_with_timeout(request, Duration::from_secs(2))
    }

    pub fn call_with_timeout(&self, request: &Value, timeout: Duration) -> Result<Value> {
        let mut stream = UnixStream::connect(&self.socket_path)
            .with_context(|| format!("connect {}", self.socket_path.display()))?;
        stream.set_read_timeout(Some(timeout))?;
        stream.set_write_timeout(Some(timeout))?;
        let mut line = serde_json::to_string(request)?;
        line.push('\n');
        stream.write_all(line.as_bytes())?;
        let mut reader = BufReader::new(stream);
        let mut resp = String::new();
        reader.read_line(&mut resp)?;
        ensure!(!resp.is_empty(), "empty sim-world response");
        Ok(serde_json::from_str(resp.trim())?)
    }

    pub fn get_scene(&self) -> Result<Value> {
        self.call(&json!({ "op": "get_scene" }))
    }

    pub fn list_poses(&self) -> Result<Value> {
        self.call(&json!({ "op": "list_poses" }))
    }

    pub fn get_poses(&self) -> Result<Value> {
        self.call(&json!({ "op": "get_poses" }))
    }

    /// Fetches a verified binary asset strictly matching `<64-lowercase-hex>.bin`.
    pub fn read_asset_bytes(&self, filename: &str) -> Result<Vec<u8>> {
        ensure!(
            is_valid_asset_filename(filename),
            "invalid simulation asset filename"
        );
        let resp = self.call(&json!({
            "op": "get_asset",
            "asset": format!("assets/{filename}"),
        }))?;
        if resp.get("ok").and_then(|v| v.as_bool()) != Some(true) {
            bail!(
                "sim-world rejected asset request: {}",
                resp.get("code")
                    .and_then(|c| c.as_str())
                    .unwrap_or("AssetNotFound")
            );
        }
        let resolved = resp
            .pointer("/payload/resolved_path")
            .and_then(|v| v.as_str())
            .context("sim-world response missing resolved_path")?;
        let path = Path::new(resolved);
        let meta = fs::symlink_metadata(path).context("stat resolved simulation asset")?;
        ensure!(
            meta.file_type().is_file() && meta.len() <= 32 * 1024 * 1024,
            "simulation asset is not a bounded regular file"
        );
        fs::read(path).context("read simulation asset bytes")
    }

    pub fn reset_pose(&self, skill_id: &str) -> Result<Value> {
        self.call(&json!({ "op": "reset_pose", "skill_id": skill_id }))
    }

    pub fn reset_pose_slot0(&self, skill_id: &str) -> Result<Value> {
        self.call(&json!({ "op": "reset_pose", "skill_id": skill_id, "slot0_only": true }))
    }

    pub fn set_skill_mode_ext(
        &self,
        skill_id: &str,
        slot0_only: bool,
        sim_test_active: Option<bool>,
        armed_reflex_skill_id: Option<&str>,
    ) -> Result<Value> {
        let mut req = json!({
            "op": "set_skill_mode",
            "skill_id": skill_id,
            "slot0_only": slot0_only,
            "sim_test_active": sim_test_active,
        });
        if let Some(reflex_id) = armed_reflex_skill_id
            && let Some(obj) = req.as_object_mut()
        {
            obj.insert(
                "armed_reflex_skill_id".into(),
                Value::String(reflex_id.to_owned()),
            );
        }
        self.call(&req)
    }

    pub fn clear_skill_mode(&self, slot0_only: bool) -> Result<Value> {
        self.call(&json!({ "op": "clear_skill_mode", "slot0_only": slot0_only }))
    }

    pub fn set_skill_input(
        &self,
        channels: &std::collections::BTreeMap<String, i64>,
    ) -> Result<Value> {
        self.call(&json!({ "op": "set_skill_input", "channels": channels }))
    }

    pub fn set_multi_robot(&self, enabled: bool) -> Result<Value> {
        self.call_with_timeout(
            &json!({ "op": "set_multi_robot", "enabled": enabled }),
            Duration::from_secs(15),
        )
    }

    pub fn apply_disturbance(&self, force_n: [f64; 3], duration_ms: u32) -> Result<Value> {
        self.call(&json!({
            "op": "apply_disturbance",
            "force_n": force_n,
            "duration_ms": duration_ms,
        }))
    }

    pub fn set_sim_test_active(&self, active: bool) -> Result<Value> {
        self.call(&json!({ "op": "set_sim_test_active", "active": active }))
    }

    pub fn interact(&self, envelope: Value) -> Result<Value> {
        let mut req = envelope;
        if let Some(obj) = req.as_object_mut() {
            obj.insert("op".into(), Value::String("interact".into()));
        }
        self.call(&req)
    }
}

pub fn is_valid_asset_filename(filename: &str) -> bool {
    filename.len() == 68
        && filename.ends_with(".bin")
        && filename[..64]
            .bytes()
            .all(|b| matches!(b, b'0'..=b'9' | b'a'..=b'f'))
}

pub(super) fn dispatch_get_route(
    proxy: &SimWorldProxy,
    route: super::SceneGetRoute<'_>,
) -> SceneGetOutcome {
    match route {
        super::SceneGetRoute::WorldScene => match proxy.get_scene() {
            Ok(v) if v.get("ok").and_then(Value::as_bool) == Some(true) => {
                SceneGetOutcome::Json(StatusCode::OK, v["payload"].clone())
            }
            Ok(v) => SceneGetOutcome::Json(StatusCode::SERVICE_UNAVAILABLE, v),
            Err(e) => SceneGetOutcome::Json(
                StatusCode::BAD_GATEWAY,
                json!({ "ok": false, "error": e.to_string() }),
            ),
        },
        super::SceneGetRoute::WorldAsset(asset_name) => {
            if !is_valid_asset_filename(asset_name) {
                return SceneGetOutcome::Json(
                    StatusCode::BAD_REQUEST,
                    json!({ "ok": false, "code": "invalid_asset_name" }),
                );
            }
            match proxy.read_asset_bytes(asset_name) {
                Ok(bytes) => SceneGetOutcome::OctetStream(bytes),
                Err(e) => SceneGetOutcome::Json(
                    StatusCode::NOT_FOUND,
                    json!({ "ok": false, "error": e.to_string() }),
                ),
            }
        }
    }
}

pub(super) fn list_allowed_poses(proxy: &SimWorldProxy) -> Vec<String> {
    let extract = |resp: &Value| -> Option<Vec<String>> {
        if resp.get("ok").and_then(Value::as_bool) != Some(true) {
            return None;
        }
        let arr = resp.pointer("/payload/allowed_poses")?.as_array()?;
        let mut out: Vec<String> = arr
            .iter()
            .filter_map(|v| v.as_str().map(str::trim))
            .filter(|s| !s.is_empty())
            .map(str::to_owned)
            .collect();
        out.sort();
        out.dedup();
        Some(out)
    };
    if let Ok(resp) = proxy.list_poses()
        && let Some(poses) = extract(&resp)
    {
        return poses;
    }
    if let Ok(resp) = proxy.get_scene()
        && let Some(poses) = extract(&resp)
    {
        return poses;
    }
    Vec::new()
}

pub(super) fn reset_pose_preset(
    proxy: &SimWorldProxy,
    preset_id: &str,
    on_before_reset: &mut dyn FnMut() -> std::result::Result<(), (StatusCode, Value)>,
    on_after_reset: &mut dyn FnMut(),
) -> std::result::Result<Value, (StatusCode, Value)> {
    let trimmed = preset_id.trim();
    on_before_reset()?;
    match proxy.reset_pose(trimmed) {
        Ok(v) => {
            on_after_reset();
            if v.get("ok").and_then(Value::as_bool) == Some(true) {
                Ok(v)
            } else {
                Err((StatusCode::CONFLICT, v))
            }
        }
        Err(e) => Err((
            StatusCode::BAD_GATEWAY,
            json!({ "ok": false, "code": "pose_reset_failed", "error": e.to_string() }),
        )),
    }
}

pub(super) fn dispatch_post_action(
    proxy: &SimWorldProxy,
    action: super::ScenePostAction,
    body: Value,
) -> (StatusCode, Value) {
    match action {
        super::ScenePostAction::WorldInteract => match proxy.interact(body) {
            Ok(v) => (StatusCode::OK, v),
            Err(e) => (
                StatusCode::BAD_GATEWAY,
                json!({ "ok": false, "error": e.to_string() }),
            ),
        },
        super::ScenePostAction::WorldMultiRobot => {
            let Some(enabled) = body.get("enabled").and_then(Value::as_bool) else {
                return (
                    StatusCode::BAD_REQUEST,
                    json!({ "ok": false, "code": "invalid_request", "error": "enabled boolean required" }),
                );
            };
            match proxy.set_multi_robot(enabled) {
                Ok(v) if v.get("ok").and_then(Value::as_bool) == Some(true) => (StatusCode::OK, v),
                Ok(mut v) => {
                    if v.get("error").and_then(Value::as_str).is_none()
                        && let Some(err_str) = v
                            .pointer("/payload/error")
                            .or_else(|| v.get("code"))
                            .and_then(Value::as_str)
                            .map(str::to_owned)
                        && let Some(obj) = v.as_object_mut()
                    {
                        obj.insert("error".into(), Value::String(err_str));
                    }
                    (StatusCode::SERVICE_UNAVAILABLE, v)
                }
                Err(e) => (
                    StatusCode::BAD_GATEWAY,
                    json!({ "ok": false, "error": e.to_string() }),
                ),
            }
        }
    }
}
