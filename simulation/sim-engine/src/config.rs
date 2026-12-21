// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Typed serializable configuration, step command, tick snapshot, and ready-time metadata types.

use std::{
    collections::{BTreeMap, BTreeSet},
    path::{Path, PathBuf},
};

use anyhow::{Context, Result, ensure};
use onboard_hardware_sdk::hal_rt::{MAX_BODY_JOINTS, MAX_GIMBAL_AXES};
use onboard_sim_mujoco::PoseSnapshot;
use serde::{Deserialize, Deserializer, Serialize, de::DeserializeOwned};
use serde_json::Value;

use crate::{
    actuator::ActuatorOverrides,
    contracts::{
        DEFAULT_CAMERA_NAME, DEFAULT_CONTROL_PERIOD_NS, DEFAULT_MULTI_ROBOT_COUNT, FleetStatus,
        MAX_MULTI_ROBOT_COUNT, normalize_f64, read_regular_nofollow,
    },
    gimbal::HeadConfig,
};

const MAX_CONFIG_JSON_BYTES: u64 = 16 * 1024 * 1024;

fn default_period_ns() -> u64 {
    DEFAULT_CONTROL_PERIOD_NS
}

fn default_world_mode() -> String {
    "canonical".to_owned()
}

fn default_multi_robot_count() -> usize {
    DEFAULT_MULTI_ROBOT_COUNT
}

fn default_camera_name() -> String {
    DEFAULT_CAMERA_NAME.to_owned()
}

fn default_schema_version_1() -> u64 {
    1
}

fn deserialize_multi_robot_count<'de, D>(de: D) -> std::result::Result<usize, D::Error>
where
    D: Deserializer<'de>,
{
    let raw = Option::<u64>::deserialize(de)?;
    Ok(raw
        .map(|n| (n as usize).clamp(2, MAX_MULTI_ROBOT_COUNT))
        .unwrap_or(DEFAULT_MULTI_ROBOT_COUNT))
}

fn deserialize_opt_nonempty_str<'de, D>(de: D) -> std::result::Result<Option<String>, D::Error>
where
    D: Deserializer<'de>,
{
    let raw = Option::<String>::deserialize(de)?;
    Ok(raw.map(|s| s.trim().to_owned()).filter(|s| !s.is_empty()))
}

fn deserialize_opt_path<'de, D>(de: D) -> std::result::Result<Option<PathBuf>, D::Error>
where
    D: Deserializer<'de>,
{
    Ok(deserialize_opt_nonempty_str(de)?.map(PathBuf::from))
}

fn deserialize_opt_nonempty_obj<'de, D, T>(de: D) -> std::result::Result<Option<T>, D::Error>
where
    D: Deserializer<'de>,
    T: DeserializeOwned,
{
    let raw = Option::<Value>::deserialize(de)?;
    match raw {
        None | Some(Value::Null) => Ok(None),
        Some(Value::Object(m)) if m.is_empty() => Ok(None),
        Some(v) => serde_json::from_value(v)
            .map(Some)
            .map_err(serde::de::Error::custom),
    }
}

fn deserialize_opt_head_config<'de, D>(de: D) -> std::result::Result<Option<HeadConfig>, D::Error>
where
    D: Deserializer<'de>,
{
    let raw = Option::<Value>::deserialize(de)?;
    match raw {
        None | Some(Value::Null) | Some(Value::Bool(false)) => Ok(None),
        Some(Value::Object(m)) if m.is_empty() => Ok(None),
        Some(v) => serde_json::from_value(v)
            .map(Some)
            .map_err(serde::de::Error::custom),
    }
}

/// Validated `scenario` block from worker configuration.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ScenarioConfig {
    pub actuator: ActuatorOverrides,
    pub support_geoms: Vec<String>,
    pub self_collision: bool,
    pub actuation_delay_steps: usize,
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub mode_actuation: BTreeMap<String, Value>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub backlash_dynamics: Option<Value>,
}

impl ScenarioConfig {
    pub fn validate(&self, decimation: usize) -> Result<()> {
        ensure!(
            self.actuation_delay_steps <= decimation,
            "Actuation delay ({}) must be within one Control period ({decimation})",
            self.actuation_delay_steps
        );
        ensure!(
            !self.support_geoms.is_empty(),
            "Scenario support_geoms must be a non-empty string list"
        );
        let mut seen = BTreeSet::new();
        for geom in &self.support_geoms {
            ensure!(
                seen.insert(geom.as_str()),
                "Duplicate support_geom in scenario: {geom:?}"
            );
        }
        self.actuator.validate_for_scenario()?;
        Ok(())
    }
}

/// Optional world overlay directory + expected canonical digest.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct WorldOverlayConfig {
    pub bundle_dir: PathBuf,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub manifest_sha256: Option<String>,
}

impl WorldOverlayConfig {
    pub fn validate(&self) -> Result<()> {
        ensure!(
            !self.bundle_dir.as_os_str().is_empty(),
            "world_overlay missing bundle_dir"
        );
        Ok(())
    }
}

/// Optional camera mount attached to a robot or world body.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CameraMountConfig {
    pub parent_body: String,
    #[serde(default = "default_camera_name")]
    pub name: String,
    pub position_m: [f64; 3],
    pub xyaxes: [f64; 6],
    pub vertical_fov_deg: f64,
}

impl CameraMountConfig {
    pub fn validate(&mut self) -> Result<()> {
        ensure!(
            !self.parent_body.trim().is_empty(),
            "camera_mount missing parent_body"
        );
        if self.name.trim().is_empty() {
            self.name = DEFAULT_CAMERA_NAME.to_owned();
        }
        for v in &mut self.position_m {
            *v = normalize_f64(*v)?;
        }
        for v in &mut self.xyaxes {
            *v = normalize_f64(*v)?;
        }
        self.vertical_fov_deg = normalize_f64(self.vertical_fov_deg)?;
        ensure!(
            self.vertical_fov_deg > 0.0 && self.vertical_fov_deg < 180.0,
            "camera_mount vertical_fov_deg must be in (0, 180)"
        );
        Ok(())
    }
}

/// Sealed canonical pose reference (`path` + expected SHA-256 digest).
#[derive(Clone, Debug, PartialEq, Eq, Deserialize, Serialize)]
pub struct CanonicalPoseRef {
    pub path: PathBuf,
    pub sha256: String,
}

/// Immutable archive-verified skills projection carried from `sim-launch` into `sim-hald`.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct SimulationBundle {
    #[serde(default = "default_schema_version_1")]
    pub schema_version: u64,
    #[serde(default)]
    pub catalog_generation: u64,
    #[serde(default)]
    pub approval_digest_sha256: String,
    #[serde(default)]
    pub control_manifest_sha256: String,
    #[serde(default)]
    pub skills: BTreeMap<String, Value>,
}

/// Complete startup configuration for [`crate::world_engine::WorldEngine`].
///
/// Serialized directly by `sim-launch` into `mujoco-worker.json` and deserialized by `sim-hald`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct WorldEngineConfig {
    pub scene_path: PathBuf,
    pub scene_sha256: String,
    pub pose_path: PathBuf,
    pub pose_sha256: String,
    #[serde(default = "default_period_ns")]
    pub period_ns: u64,
    pub scenario: ScenarioConfig,
    /// `Some(HeadConfig)` enables gimbal; `None` disables it (serializes explicitly as `null`).
    #[serde(default, deserialize_with = "deserialize_opt_head_config")]
    pub head: Option<HeadConfig>,
    #[serde(
        default,
        deserialize_with = "deserialize_opt_nonempty_obj",
        skip_serializing_if = "Option::is_none"
    )]
    pub camera_mount: Option<CameraMountConfig>,
    #[serde(
        default,
        deserialize_with = "deserialize_opt_nonempty_obj",
        skip_serializing_if = "Option::is_none"
    )]
    pub world_overlay: Option<WorldOverlayConfig>,
    #[serde(
        default,
        deserialize_with = "deserialize_opt_path",
        skip_serializing_if = "Option::is_none"
    )]
    pub world_artifact_dir: Option<PathBuf>,
    #[serde(
        default,
        deserialize_with = "deserialize_opt_path",
        skip_serializing_if = "Option::is_none"
    )]
    pub pose_socket: Option<PathBuf>,
    #[serde(default = "default_world_mode")]
    pub world_mode: String,
    #[serde(
        default,
        deserialize_with = "deserialize_opt_nonempty_str",
        skip_serializing_if = "Option::is_none"
    )]
    pub canonical_policy_binding_sha256: Option<String>,
    #[serde(
        default,
        deserialize_with = "deserialize_opt_nonempty_str",
        skip_serializing_if = "Option::is_none"
    )]
    pub config_sha256: Option<String>,
    #[serde(default)]
    pub interaction_enabled: bool,
    #[serde(
        default,
        deserialize_with = "deserialize_opt_path",
        skip_serializing_if = "Option::is_none"
    )]
    pub skills_dir: Option<PathBuf>,
    #[serde(
        default,
        deserialize_with = "deserialize_opt_path",
        skip_serializing_if = "Option::is_none"
    )]
    pub ort_library_path: Option<PathBuf>,
    #[serde(
        default = "default_multi_robot_count",
        deserialize_with = "deserialize_multi_robot_count"
    )]
    pub multi_robot_count: usize,
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub canonical_poses: BTreeMap<String, CanonicalPoseRef>,
    #[serde(
        default,
        deserialize_with = "deserialize_opt_nonempty_obj",
        skip_serializing_if = "Option::is_none"
    )]
    pub simulation_bundle: Option<SimulationBundle>,
}

impl WorldEngineConfig {
    /// Validates normalized paths, positive period, and embedded typed sub-configs.
    pub fn validate(&mut self) -> Result<()> {
        ensure!(
            !self.scene_path.as_os_str().is_empty(),
            "WorldEngineConfig missing required scene_path"
        );
        ensure!(
            !self.scene_sha256.trim().is_empty(),
            "WorldEngineConfig missing required scene_sha256"
        );
        ensure!(
            !self.pose_path.as_os_str().is_empty(),
            "WorldEngineConfig missing required pose_path"
        );
        ensure!(
            !self.pose_sha256.trim().is_empty(),
            "WorldEngineConfig missing required pose_sha256"
        );
        ensure!(self.period_ns > 0, "period_ns must be positive");
        self.multi_robot_count = self.multi_robot_count.clamp(2, MAX_MULTI_ROBOT_COUNT);
        if let Some(ref head) = self.head {
            head.validate()?;
        }
        if let Some(ref mut cam) = self.camera_mount {
            cam.validate()?;
        }
        if let Some(ref ov) = self.world_overlay {
            ov.validate()?;
        }
        Ok(())
    }

    /// Reads and validates a JSON worker configuration file (e.g. `mujoco-worker.json`) using `O_NOFOLLOW`.
    pub fn from_json_file(path: impl AsRef<Path>) -> Result<Self> {
        let raw = read_regular_nofollow(path.as_ref(), MAX_CONFIG_JSON_BYTES)
            .with_context(|| format!("read world engine config {}", path.as_ref().display()))?;
        let mut parsed: Self =
            serde_json::from_slice(&raw).context("parse world engine config JSON")?;
        parsed.validate()?;
        Ok(parsed)
    }

    /// Parses and validates a [`WorldEngineConfig`] from an in-memory JSON object.
    pub fn from_json_value(val: &Value) -> Result<Self> {
        let mut parsed: Self =
            serde_json::from_value(val.clone()).context("parse WorldEngineConfig JSON")?;
        parsed.validate()?;
        Ok(parsed)
    }
}

/// Ready-time static world, topology, and skill-test metadata exposed by [`crate::world_engine::WorldEngine`].
#[derive(Clone, Debug)]
pub struct WorldReadyMetadata {
    pub world_mode: String,
    pub effective_world_sha256: String,
    pub mjb_sha256: String,
    pub layout_sha256: String,
    pub robot_root_body_id: usize,
    pub canonical_poses: Vec<String>,
    pub period_ns: u64,
    pub body_joint_names: Vec<String>,
    pub head_axis_count: usize,
    pub head_axis_roles: Vec<String>,
    pub gimbal_present_mask: u8,
    pub robot_mass_kg: f64,
    pub simulation_tests: Value,
    pub continuous_capabilities: Value,
    pub body_limits_rad: Vec<(f64, f64)>,
    pub gimbal_limits_rad: Vec<(f64, f64)>,
    pub gimbal_home_rad: Vec<f64>,
}

/// Slot 0 (HAL-controlled primary robot) command for a single 50 Hz `WorldEngine::tick()`.
#[derive(Clone, Debug)]
pub struct Slot0StepCommand {
    pub generation: Option<u64>,
    pub torque_on_mask: u32,
    pub target_rad: [f32; MAX_BODY_JOINTS],
    pub kp_scale: [f32; MAX_BODY_JOINTS],
    pub kd_scale: [f32; MAX_BODY_JOINTS],
    pub gimbal_stopped: bool,
    pub gimbal_target_rad: [f32; MAX_GIMBAL_AXES],
    pub perturb_body_id: Option<u32>,
    pub perturb_force_n: [f64; 3],
    pub perturb_torque_nm: [f64; 3],
    pub perturb_duration_ms: Option<u32>,
}

impl Default for Slot0StepCommand {
    fn default() -> Self {
        Self {
            generation: None,
            torque_on_mask: 0,
            target_rad: [0.0; MAX_BODY_JOINTS],
            kp_scale: [1.0; MAX_BODY_JOINTS],
            kd_scale: [1.0; MAX_BODY_JOINTS],
            gimbal_stopped: true,
            gimbal_target_rad: [0.0; MAX_GIMBAL_AXES],
            perturb_body_id: None,
            perturb_force_n: [0.0; 3],
            perturb_torque_nm: [0.0; 3],
            perturb_duration_ms: None,
        }
    }
}

/// Authoritative 50 Hz telemetry + visual state snapshot emitted by [`crate::world_engine::WorldEngine`].
#[derive(Clone, Debug)]
pub struct EngineTickSnapshot {
    pub step: u64,
    pub sampled_ns: u64,
    pub imu_sample_start_ns: Option<u64>,
    pub world_epoch: u64,
    pub state_revision: u64,
    pub time_s: f64,
    pub body_q: [f32; MAX_BODY_JOINTS],
    pub body_qd: [f32; MAX_BODY_JOINTS],
    pub body_valid_mask: u32,
    pub gimbal_q: [f32; MAX_GIMBAL_AXES],
    pub gimbal_valid_mask: u8,
    pub angular_velocity_rad_s: [f32; 3],
    pub projected_gravity: [f32; 3],
    pub orientation_xyzw: [f32; 4],
    pub body_poses: Vec<f64>,
    pub diagnostic_contacts: Vec<[f64; 7]>,
    pub supply_voltage_mv: u16,
    pub body_torque_mask: u32,
    pub gimbal_stopped: bool,
    pub fleet_status: FleetStatus,
    pub fleet_payload: Option<Value>,
    pub active_pushes: Vec<Value>,
    pub skill_eval: Option<Value>,
    pub pose_snapshot: PoseSnapshot,
}

/// Lightweight acknowledgement returned by control-plane methods on [`crate::world_engine::WorldEngine`].
#[derive(Clone, Debug, Default)]
pub struct ControlAck {
    pub world_epoch: u64,
    pub active_mode: Option<String>,
    pub armed_reflex_skill_id: Option<String>,
    pub input_epoch: Option<u64>,
    pub sim_test_active: Option<bool>,
    pub applied_force_n: Option<[f64; 3]>,
}
