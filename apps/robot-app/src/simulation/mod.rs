// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Layer 0 unified desktop scene boundary and 5-Layer Zero-Sim contract.
//!
//! Pure Layer-0 proxy owning `SimWorldProxy` and background pose cache (zero motion execution
//! or `tasks` dependency; simulation test orchestration lives at Layer 3 in `tasks::sim_test`).
//! Enforces the 5-layer Zero-Sim contract (verified by `build/verify_zero_sim.py`) for
//! real-robot `--no-default-features` builds.

#[cfg(feature = "simulation")]
pub(crate) mod scenario_spec;
#[cfg(feature = "simulation")]
pub mod world;

#[cfg(feature = "simulation")]
pub use scenario_spec::SimTestStatus;

#[cfg(feature = "simulation")]
use std::{
    path::PathBuf,
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, AtomicU64, Ordering},
    },
    time::Duration,
};

#[cfg(not(feature = "simulation"))]
use std::sync::Arc;

use serde_json::Value;

#[cfg(feature = "simulation")]
#[derive(Clone, Debug, Default)]
struct CachedScenePoses {
    world_epoch: Option<Value>,
    frame_seq: Option<Value>,
    body_poses: Option<Value>,
    diagnostic_contacts: Option<Value>,
    multi_robot_enabled: Option<Value>,
    fleet: Option<Value>,
    active_pushes: Option<Value>,
    skill_eval: Option<Value>,
}

#[cfg(feature = "simulation")]
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct StagedSceneSkillMode {
    pub skill_id: String,
    pub sim_test_active: Option<bool>,
    pub armed_reflex_skill_id: Option<String>,
}

#[cfg(feature = "simulation")]
#[derive(Clone, Debug, Default, PartialEq, Eq)]
struct StagedSkillCache {
    fleet: Option<StagedSceneSkillMode>,
    slot0: Option<StagedSceneSkillMode>,
}

/// Rollback token returned by [`SceneGateway::stage_skill_mode_with_test`] (zero-sized on hardware).
#[derive(Clone, Debug, Default)]
pub struct SceneSkillStageToken {
    #[cfg(feature = "simulation")]
    staged: bool,
    #[cfg(feature = "simulation")]
    staged_slot0_only: bool,
    #[cfg(feature = "simulation")]
    previous: StagedSkillCache,
}

/// Unified scene gateway: active under `feature = "simulation"`, zero-cost no-op on real hardware.
pub struct SceneGateway {
    #[cfg(feature = "simulation")]
    inner: Option<world::SimWorldProxy>,
    #[cfg(feature = "simulation")]
    cached_poses: Mutex<Option<Arc<CachedScenePoses>>>,
    #[cfg(feature = "simulation")]
    pose_cache_epoch: AtomicU64,
    #[cfg(feature = "simulation")]
    multi_robot_active: AtomicBool,
    #[cfg(feature = "simulation")]
    last_skill_mode: Mutex<StagedSkillCache>,
}

/// Captured scene CLI configuration (zero fields on real hardware builds).
#[derive(Default)]
pub struct SceneCliConfig {
    #[cfg(feature = "simulation")]
    pub socket_path: Option<PathBuf>,
}

impl SceneCliConfig {
    /// Returns optional desktop-scene CLI help lines (empty under `--no-default-features`
    /// so zero simulation flag names enter hardware binaries).
    pub const fn help_flags() -> &'static str {
        #[cfg(feature = "simulation")]
        {
            "\nSimulation:\n      --sim-world-socket <PATH>      Desktop scene world proxy socket\n"
        }
        #[cfg(not(feature = "simulation"))]
        {
            ""
        }
    }

    /// Parses scene-specific CLI flags when desktop scene support is compiled in.
    pub fn try_consume_flag(&mut self, flag: &str, next_val: &mut dyn FnMut() -> String) -> bool {
        #[cfg(feature = "simulation")]
        {
            if flag == "--sim-world-socket" {
                self.socket_path = Some(PathBuf::from(next_val()));
                return true;
            }
            false
        }
        #[cfg(not(feature = "simulation"))]
        {
            let _ = (flag, next_val);
            false
        }
    }

    /// Adds scene configuration keys to `--check-config` JSON output.
    pub fn enrich_check_config(&self, out: Value) -> Value {
        #[cfg(feature = "simulation")]
        {
            let mut out = out;
            if let Some(obj) = out.as_object_mut() {
                obj.insert("desktop_scene".into(), serde_json::json!(true));
                obj.insert(
                    "world_proxy_configured".into(),
                    serde_json::json!(self.socket_path.is_some()),
                );
            }
            out
        }
        #[cfg(not(feature = "simulation"))]
        {
            out
        }
    }

    pub fn into_gateway(self) -> SceneGateway {
        #[cfg(feature = "simulation")]
        {
            SceneGateway {
                inner: self.socket_path.map(world::SimWorldProxy::new),
                cached_poses: Mutex::new(None),
                pose_cache_epoch: AtomicU64::new(0),
                multi_robot_active: AtomicBool::new(false),
                last_skill_mode: Mutex::new(StagedSkillCache::default()),
            }
        }
        #[cfg(not(feature = "simulation"))]
        {
            SceneGateway {}
        }
    }
}

/// Typed scene GET route matched once by `ingress/routes.rs`.
#[cfg(feature = "simulation")]
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SceneGetRoute<'a> {
    WorldScene,
    WorldAsset(&'a str),
}

/// Typed scene POST action matched once by `ingress/routes.rs`.
#[cfg(feature = "simulation")]
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ScenePostAction {
    WorldInteract,
    WorldMultiRobot,
}

/// Typed scene GET dispatch outcome returned to HTTP ingress.
#[cfg(feature = "simulation")]
pub enum SceneGetOutcome {
    Json(http::StatusCode, Value),
    OctetStream(Vec<u8>),
}

impl SceneGateway {
    pub fn disabled() -> Self {
        #[cfg(feature = "simulation")]
        {
            Self {
                inner: None,
                cached_poses: Mutex::new(None),
                pose_cache_epoch: AtomicU64::new(0),
                multi_robot_active: AtomicBool::new(false),
                last_skill_mode: Mutex::new(StagedSkillCache::default()),
            }
        }
        #[cfg(not(feature = "simulation"))]
        {
            Self {}
        }
    }

    #[cfg(feature = "simulation")]
    pub fn from_socket(path: PathBuf) -> Self {
        Self {
            inner: Some(world::SimWorldProxy::new(path)),
            cached_poses: Mutex::new(None),
            pose_cache_epoch: AtomicU64::new(0),
            multi_robot_active: AtomicBool::new(false),
            last_skill_mode: Mutex::new(StagedSkillCache::default()),
        }
    }

    #[cfg(feature = "simulation")]
    pub fn world_proxy(&self) -> Option<&world::SimWorldProxy> {
        self.inner.as_ref()
    }

    pub const fn is_simulation(&self) -> bool {
        #[cfg(feature = "simulation")]
        {
            true
        }
        #[cfg(not(feature = "simulation"))]
        {
            false
        }
    }

    /// Returns `true` strictly when compiled with `feature = "simulation"` AND a desktop world
    /// socket (`--sim-world-socket`) is actually configured at runtime.
    pub fn has_world(&self) -> bool {
        #[cfg(feature = "simulation")]
        {
            self.inner.is_some()
        }
        #[cfg(not(feature = "simulation"))]
        {
            false
        }
    }

    pub fn backend_label(&self) -> &'static str {
        #[cfg(feature = "simulation")]
        {
            "Simulation"
        }
        #[cfg(not(feature = "simulation"))]
        {
            "Robot"
        }
    }

    pub fn target_kind(&self) -> &'static str {
        #[cfg(feature = "simulation")]
        {
            "simulation"
        }
        #[cfg(not(feature = "simulation"))]
        {
            "robot"
        }
    }

    /// Queries the live list of supported pose presets from the attached scene backend, if any.
    /// Returns an empty list on physical hardware builds (`--no-default-features`).
    pub fn available_pose_presets(&self) -> Vec<String> {
        #[cfg(feature = "simulation")]
        {
            match &self.inner {
                Some(proxy) => world::list_allowed_poses(proxy),
                None => Vec::new(),
            }
        }
        #[cfg(not(feature = "simulation"))]
        {
            Vec::new()
        }
    }

    /// Resets the scene to `preset_id` after invoking `on_before_reset` (safe de-energization)
    /// and invokes `on_after_reset` + pose cache refresh on completion.
    /// Returns `404 pose_reset_unsupported` on builds or configurations without a scene backend.
    pub fn reset_pose_preset(
        &self,
        preset_id: &str,
        on_before_reset: &mut dyn FnMut() -> Result<(), (http::StatusCode, Value)>,
        on_after_reset: &mut dyn FnMut(),
    ) -> Result<Value, (http::StatusCode, Value)> {
        #[cfg(feature = "simulation")]
        {
            let Some(proxy) = &self.inner else {
                return Err((
                    http::StatusCode::NOT_FOUND,
                    serde_json::json!({
                        "ok": false,
                        "code": "pose_reset_unsupported",
                        "error": "pose reset is not supported on this backend",
                    }),
                ));
            };
            let res = world::reset_pose_preset(proxy, preset_id, on_before_reset, on_after_reset);
            if res.is_ok() {
                self.refresh_poses();
            }
            res
        }
        #[cfg(not(feature = "simulation"))]
        {
            let _ = (preset_id, on_before_reset, on_after_reset);
            Err((
                http::StatusCode::NOT_FOUND,
                serde_json::json!({
                    "ok": false,
                    "code": "pose_reset_unsupported",
                    "error": "pose reset is not supported on physical hardware",
                }),
            ))
        }
    }

    /// Refreshes cached desktop scene poses off the Core sampling path.
    /// Zero-cost no-op on real hardware (`--no-default-features`).
    pub fn refresh_poses(&self) {
        #[cfg(feature = "simulation")]
        {
            let Some(proxy) = &self.inner else {
                return;
            };
            let start_epoch = self.pose_cache_epoch.load(Ordering::Acquire);
            if let Ok(mut poses) = proxy.get_poses()
                && poses.get("ok").and_then(Value::as_bool) == Some(true)
            {
                let multi_robot_enabled = poses
                    .pointer_mut("/payload/multi_robot_enabled")
                    .map(Value::take);
                let fleet = poses.pointer_mut("/payload/fleet").map(Value::take);
                let fleet_failed = fleet
                    .as_ref()
                    .and_then(|f| f.get("status"))
                    .and_then(Value::as_str)
                    == Some("failed");
                let is_multi = !fleet_failed
                    && multi_robot_enabled
                        .as_ref()
                        .and_then(Value::as_bool)
                        .unwrap_or(fleet.is_some());
                let entry = CachedScenePoses {
                    world_epoch: poses.get_mut("world_epoch").map(Value::take),
                    frame_seq: poses.get_mut("frame_seq").map(Value::take),
                    body_poses: poses.pointer_mut("/payload/body_poses").map(Value::take),
                    diagnostic_contacts: poses
                        .pointer_mut("/payload/diagnostic_contacts")
                        .map(Value::take),
                    multi_robot_enabled,
                    fleet,
                    active_pushes: poses.pointer_mut("/payload/active_pushes").map(Value::take),
                    skill_eval: poses.pointer_mut("/payload/skill_eval").map(Value::take),
                };
                let next = Arc::new(entry);
                let prev = {
                    let mut guard = crate::lock_unpoisoned(&self.cached_poses);
                    if self.pose_cache_epoch.load(Ordering::Acquire) != start_epoch {
                        return;
                    }
                    self.multi_robot_active.store(is_multi, Ordering::Release);
                    guard.replace(next)
                };
                drop(prev);
            }
        }
    }

    #[cfg(feature = "simulation")]
    fn write_through_multi_robot(&self, resp: &Value, requested_enabled: bool) {
        let enabled = resp
            .pointer("/payload/enabled")
            .and_then(Value::as_bool)
            .unwrap_or(requested_enabled);
        let fleet = resp
            .pointer("/payload/fleet")
            .filter(|v| !v.is_null())
            .cloned();
        let fleet_failed = fleet
            .as_ref()
            .and_then(|f| f.get("status"))
            .and_then(Value::as_str)
            == Some("failed");
        let is_multi = enabled && !fleet_failed;
        let prev = {
            let mut guard = crate::lock_unpoisoned(&self.cached_poses);
            self.pose_cache_epoch.fetch_add(1, Ordering::AcqRel);
            self.multi_robot_active.store(is_multi, Ordering::Release);
            let mut entry = guard.as_deref().cloned().unwrap_or_default();
            if let Some(ep) = resp.get("world_epoch").filter(|v| !v.is_null()) {
                entry.world_epoch = Some(ep.clone());
            }
            if let Some(fs) = resp.get("frame_seq").filter(|v| !v.is_null()) {
                entry.frame_seq = Some(fs.clone());
            }
            entry.multi_robot_enabled = Some(Value::Bool(is_multi));
            entry.fleet = if enabled { fleet } else { None };
            guard.replace(Arc::new(entry))
        };
        drop(prev);
    }

    /// Spawns a background pose-cache refresh loop strictly off the Core/MCAP sampling path.
    /// Parks with zero wakeups while idle and wakes immediately when an SSE subscriber connects.
    /// Zero-cost no-op on real hardware (`--no-default-features`).
    pub fn spawn_pose_cache_loop<F>(
        self: &Arc<Self>,
        control_hz: u32,
        mut wake_rx: tokio::sync::watch::Receiver<u64>,
        mut shutdown_rx: tokio::sync::watch::Receiver<bool>,
        has_subscribers: F,
    ) where
        F: Fn() -> bool + Send + Sync + 'static,
    {
        #[cfg(feature = "simulation")]
        {
            if self.inner.is_none() {
                return;
            }
            let weak_self = Arc::downgrade(self);
            let period_ns = 1_000_000_000u64 / u64::from(control_hz.max(1));
            tokio::spawn(async move {
                let mut ticker = tokio::time::interval(Duration::from_nanos(period_ns));
                ticker.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
                loop {
                    if *shutdown_rx.borrow() {
                        break;
                    }
                    let Some(gw) = weak_self.upgrade() else {
                        break;
                    };
                    if !has_subscribers() {
                        let _ = wake_rx.borrow_and_update();
                        let still_idle = !has_subscribers();
                        drop(gw);
                        if still_idle {
                            if *shutdown_rx.borrow() {
                                break;
                            }
                            tokio::select! {
                                _ = shutdown_rx.changed() => break,
                                res = wake_rx.changed() => {
                                    if res.is_err() {
                                        break;
                                    }
                                }
                            }
                        }
                        ticker.reset();
                        continue;
                    }
                    let mut pose_task = tokio::task::spawn_blocking(move || gw.refresh_poses());
                    tokio::select! {
                        _ = shutdown_rx.changed() => break,
                        _ = &mut pose_task => {}
                    }
                    if *shutdown_rx.borrow() {
                        break;
                    }
                    tokio::select! {
                        _ = shutdown_rx.changed() => break,
                        _ = ticker.tick() => {}
                    }
                }
            });
        }
        #[cfg(not(feature = "simulation"))]
        {
            let _ = (control_hz, &mut wake_rx, &mut shutdown_rx, has_subscribers);
        }
    }

    /// Attaches background-cached scene poses to an SSE snapshot payload with zero blocking I/O.
    /// Zero-cost no-op on real hardware (`--no-default-features`).
    pub fn attach_cached_poses(&self, mut payload: Value) -> Value {
        #[cfg(feature = "simulation")]
        {
            if self.inner.is_some() {
                let cached = crate::lock_unpoisoned(&self.cached_poses).clone();
                if let Some(cached) = cached
                    && let Some(obj) = payload.as_object_mut()
                {
                    if let Some(ep) = cached.world_epoch.as_ref() {
                        obj.insert("world_epoch".into(), ep.clone());
                    }
                    if let Some(fs) = cached.frame_seq.as_ref() {
                        obj.insert("frame_seq".into(), fs.clone());
                    }
                    if let Some(bp) = cached.body_poses.as_ref() {
                        obj.insert("body_poses".into(), bp.clone());
                    }
                    if let Some(dc) = cached.diagnostic_contacts.as_ref() {
                        obj.insert("diagnostic_contacts".into(), dc.clone());
                    }
                    if let Some(mre) = cached.multi_robot_enabled.as_ref() {
                        obj.insert("multi_robot_enabled".into(), mre.clone());
                    }
                    if let Some(fleet) = cached.fleet.as_ref() {
                        obj.insert("fleet".into(), fleet.clone());
                    }
                    if let Some(pushes) = cached.active_pushes.as_ref() {
                        obj.insert("active_pushes".into(), pushes.clone());
                    }
                    if let Some(eval) = cached.skill_eval.as_ref() {
                        obj.insert("skill_eval".into(), eval.clone());
                    }
                }
            }
        }
        #[cfg(not(feature = "simulation"))]
        {
            let _ = &mut payload;
        }
        payload
    }

    /// Switches active simulation skill profile idempotently (`{"op":"set_skill_mode"}`),
    /// optionally informing `sim-hald` of the armed reflex skill for atomic reflex switchover,
    /// returning a rollback handle to restore the prior scene skill state if `StartPolicy` fails.
    /// Zero-cost no-op on `--no-default-features` real-robot builds.
    pub fn stage_skill_mode_with_test(
        &self,
        skill_id: &str,
        sim_test_active: Option<bool>,
        armed_reflex_skill_id: Option<&str>,
    ) -> Result<SceneSkillStageToken, String> {
        self.stage_skill_mode_inner(skill_id, false, sim_test_active, armed_reflex_skill_id)
    }

    /// Switches slot-0 simulation skill profile (`slot0_only=true`) for episode continuation,
    /// returning a rollback handle to restore or clear scene state if `StartPolicy` fails.
    pub fn stage_skill_mode_slot0(
        &self,
        skill_id: &str,
        armed_reflex_skill_id: Option<&str>,
    ) -> Result<SceneSkillStageToken, String> {
        self.stage_skill_mode_inner(skill_id, true, None, armed_reflex_skill_id)
    }

    fn stage_skill_mode_inner(
        &self,
        skill_id: &str,
        slot0_only: bool,
        sim_test_active: Option<bool>,
        armed_reflex_skill_id: Option<&str>,
    ) -> Result<SceneSkillStageToken, String> {
        #[cfg(feature = "simulation")]
        {
            if let Some(proxy) = &self.inner {
                let prev = crate::lock_unpoisoned(&self.last_skill_mode).clone();
                let resp = proxy
                    .set_skill_mode_ext(
                        skill_id,
                        slot0_only,
                        sim_test_active,
                        armed_reflex_skill_id,
                    )
                    .map_err(|e| e.to_string())?;
                if resp.get("ok").and_then(Value::as_bool) != Some(true) {
                    let msg = resp
                        .get("error")
                        .or_else(|| resp.get("code"))
                        .and_then(Value::as_str)
                        .unwrap_or("scene rejected skill mode update");
                    return Err(msg.to_owned());
                }
                let prev_mode = if slot0_only { &prev.slot0 } else { &prev.fleet };
                let effective_sim_test =
                    sim_test_active.or_else(|| prev_mode.as_ref().and_then(|s| s.sim_test_active));
                let entry = StagedSceneSkillMode {
                    skill_id: skill_id.to_owned(),
                    sim_test_active: effective_sim_test,
                    armed_reflex_skill_id: armed_reflex_skill_id.map(str::to_owned),
                };
                {
                    let mut cache = crate::lock_unpoisoned(&self.last_skill_mode);
                    if !slot0_only {
                        cache.fleet = Some(entry.clone());
                    }
                    cache.slot0 = Some(entry);
                }
                return Ok(SceneSkillStageToken {
                    staged: true,
                    staged_slot0_only: slot0_only,
                    previous: prev,
                });
            }
            Ok(SceneSkillStageToken::default())
        }
        #[cfg(not(feature = "simulation"))]
        {
            let _ = (skill_id, slot0_only, sim_test_active, armed_reflex_skill_id);
            Ok(SceneSkillStageToken {})
        }
    }

    /// Reverts a previously staged scene skill switch when `robot-core` rejects `StartPolicy`
    /// or supersedes the launch, using `{"op":"clear_skill_mode"}` when no prior skill existed.
    pub fn revert_staged_skill_mode(&self, token: SceneSkillStageToken) -> bool {
        #[cfg(feature = "simulation")]
        {
            if !token.staged {
                return true;
            }
            let Some(proxy) = &self.inner else {
                return true;
            };
            let apply_restore = |mode: Option<&StagedSceneSkillMode>, slot0_only: bool| -> bool {
                let res = match mode {
                    Some(m) => proxy.set_skill_mode_ext(
                        &m.skill_id,
                        slot0_only,
                        m.sim_test_active,
                        m.armed_reflex_skill_id.as_deref(),
                    ),
                    None => proxy.clear_skill_mode(slot0_only),
                };
                res.ok().and_then(|v| v.get("ok").and_then(Value::as_bool)) == Some(true)
            };
            if token.staged_slot0_only {
                let ok = apply_restore(token.previous.slot0.as_ref(), true);
                crate::lock_unpoisoned(&self.last_skill_mode).slot0 =
                    if ok { token.previous.slot0 } else { None };
                return ok;
            }
            let fleet_ok = apply_restore(token.previous.fleet.as_ref(), false);
            let ok = fleet_ok
                && (token.previous.slot0 == token.previous.fleet
                    || apply_restore(token.previous.slot0.as_ref(), true));
            *crate::lock_unpoisoned(&self.last_skill_mode) = if ok {
                token.previous
            } else {
                StagedSkillCache::default()
            };
            ok
        }
        #[cfg(not(feature = "simulation"))]
        {
            let _ = token;
            true
        }
    }

    /// Clears cached scene skill mode after an explicit body exit/reset (no RPC).
    pub fn clear_staged_skill_mode(&self) {
        #[cfg(feature = "simulation")]
        {
            *crate::lock_unpoisoned(&self.last_skill_mode) = StagedSkillCache::default();
        }
    }

    /// Syncs cached `sim_test_active` so rollback never reactivates an ended/cancelled sim test.
    pub fn sync_sim_test_active(&self, active: bool) {
        #[cfg(feature = "simulation")]
        {
            let cache = &mut *crate::lock_unpoisoned(&self.last_skill_mode);
            for m in [&mut cache.fleet, &mut cache.slot0].into_iter().flatten() {
                m.sim_test_active = Some(active);
            }
        }
        #[cfg(not(feature = "simulation"))]
        {
            let _ = active;
        }
    }

    /// Forwards live skill channel inputs to the desktop multi-robot fleet when active.
    /// Zero-cost no-op on `--no-default-features` real-robot builds and in single-robot mode.
    pub fn set_skill_input(&self, channels: &[onboard_robot_control_sdk::SkillChannelValue]) {
        #[cfg(feature = "simulation")]
        {
            if channels.is_empty() {
                return;
            }
            let Some(proxy) = &self.inner else {
                return;
            };
            if !self.multi_robot_active.load(Ordering::Acquire) {
                return;
            }
            let map: std::collections::BTreeMap<String, i64> = channels
                .iter()
                .map(|c| (c.channel_id.clone(), c.value_ticks))
                .collect();
            let _ = proxy.set_skill_input(&map);
        }
        #[cfg(not(feature = "simulation"))]
        {
            let _ = channels;
        }
    }

    /// Dispatches typed GET routes belonging to desktop scene mode.
    #[cfg(feature = "simulation")]
    pub fn dispatch_get_route(&self, route: SceneGetRoute<'_>) -> Option<SceneGetOutcome> {
        Some(world::dispatch_get_route(self.inner.as_ref()?, route))
    }

    /// Dispatches typed POST actions belonging to desktop scene mode.
    #[cfg(feature = "simulation")]
    pub fn dispatch_post_action(
        &self,
        action: ScenePostAction,
        body: Value,
    ) -> Option<(http::StatusCode, Value)> {
        let proxy = self.inner.as_ref()?;
        let requested_enabled = body.get("enabled").and_then(Value::as_bool);
        let out = world::dispatch_post_action(proxy, action, body);
        match action {
            ScenePostAction::WorldMultiRobot => {
                if out.0 == http::StatusCode::OK
                    && out.1.get("ok").and_then(Value::as_bool) == Some(true)
                {
                    self.write_through_multi_robot(&out.1, requested_enabled.unwrap_or(false));
                }
            }
            ScenePostAction::WorldInteract => {
                self.refresh_poses();
            }
        }
        Some(out)
    }
}

#[cfg(all(test, feature = "simulation"))]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn attach_cached_poses_never_drops_fields_under_concurrent_swaps() {
        let gw = Arc::new(
            SceneCliConfig {
                socket_path: Some(PathBuf::from("/nonexistent/sim-world.sock")),
            }
            .into_gateway(),
        );
        let initial = Arc::new(CachedScenePoses {
            world_epoch: Some(json!(1)),
            frame_seq: Some(json!(1)),
            body_poses: Some(json!([0.0, 0.0, 0.3, 1.0, 0.0, 0.0, 0.0])),
            skill_eval: Some(json!({ "skill_id": "fall_protection", "episodes": 1, "passed": 1 })),
            ..CachedScenePoses::default()
        });
        *crate::lock_unpoisoned(&gw.cached_poses) = Some(initial);

        let done = Arc::new(AtomicBool::new(false));
        let gw_writer = Arc::clone(&gw);
        let done_writer = Arc::clone(&done);
        let writer = std::thread::spawn(move || {
            let mut seq = 2u64;
            while !done_writer.load(Ordering::Relaxed) {
                let next = Arc::new(CachedScenePoses {
                    world_epoch: Some(json!(1)),
                    frame_seq: Some(json!(seq)),
                    body_poses: Some(json!(vec![0.1; 189])),
                    fleet: Some(json!({ "poses": vec![0.2; 1134] })),
                    skill_eval: Some(
                        json!({ "skill_id": "fall_protection", "episodes": seq, "passed": seq }),
                    ),
                    ..CachedScenePoses::default()
                });
                let prev = crate::lock_unpoisoned(&gw_writer.cached_poses).replace(next);
                drop(prev);
                seq += 1;
            }
        });

        for _ in 0..2_000 {
            let out = gw.attach_cached_poses(json!({}));
            assert!(out.get("world_epoch").is_some(), "world_epoch dropped");
            assert!(out.get("body_poses").is_some(), "body_poses dropped");
            assert!(out.get("skill_eval").is_some(), "skill_eval dropped");
        }
        done.store(true, Ordering::Relaxed);
        writer.join().unwrap();
    }
}
