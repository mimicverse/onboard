// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Zero-hardcode dynamic physical capability projection (`GET /agent/capabilities`).
//!
//! Projects strictly from startup-cached sources (zero per-action URDF re-parsing):
//! - `RobotPreview::parsed_urdf()` & `manifest().joints` mapping (`feedback -> URDF` + direction/offset)
//!   and fixed camera joint `camera_mount` (`source: "urdf" | "none"`).
//! - `robot-preview.json`: `tactile_mounts` spatial electrode/pressure placement.
//! - `RobotTopology` + `limits.json`: body & gimbal limits (fail-closed if limits absent).
//! - `RuntimeSkillCatalog`: approved skills, channels, and `deadman_ttl_ms`.
//! - Exposes NO `reset_pose` and NO multi-step direct motor trajectories to the Agent contract.

use std::sync::Arc;

use onboard_hardware_sdk::hex::format_hex_32;
use onboard_robot_control_sdk::MotionSnapshot;
use onboard_skill_sdk::{ExecutionModel, RuntimeSkillBundle, StopBehaviorKind};
use serde::Serialize;
use serde_json::{Map, Value, json};
use sha2::{Digest, Sha256};

pub use crate::media::{
    CameraMountExtrinsics, ParsedUrdfSummary, UrdfJointKinematics, parse_urdf_kinematics,
};
use crate::{
    media::{
        RobotPreview,
        robot_preview::{CameraMountSpec, TactileMountSpec},
    },
    safety::authority::StopScope,
    tasks::{SkillChannelSummary, SkillInterfaceSummary},
};

pub use crate::safety::authority::{
    DEFAULT_CONTINUOUS_DEADMAN_TTL_MS, MAX_CONTINUOUS_DEADMAN_TTL_MS, MIN_CONTINUOUS_DEADMAN_TTL_MS,
};

use super::hub::AgentServerDeps;

/// Single authoritative Agent UDS tool identity shared by capability publishing AND action dispatch.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum AgentTool {
    StartSkill,
    UpdateSkillInput,
    GimbalControl,
    StopMotion,
    EmergencyStop,
}

impl AgentTool {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::StartSkill => "start_skill",
            Self::UpdateSkillInput => "update_skill_input",
            Self::GimbalControl => "gimbal_control",
            Self::StopMotion => "stop_motion",
            Self::EmergencyStop => "emergency_stop",
        }
    }

    pub fn parse(raw: &str) -> Option<Self> {
        match raw {
            "start_skill" => Some(Self::StartSkill),
            "update_skill_input" => Some(Self::UpdateSkillInput),
            "gimbal_control" => Some(Self::GimbalControl),
            "stop_motion" => Some(Self::StopMotion),
            "emergency_stop" => Some(Self::EmergencyStop),
            _ => None,
        }
    }

    /// Single availability predicate checked by BOTH `GET /agent/capabilities` and
    /// `POST /agent/actions`. `StopMotion` and `EmergencyStop` stay unconditionally reachable.
    pub const fn is_available(self, avail: AgentToolAvailability) -> bool {
        match self {
            Self::StartSkill => avail.motion_allowed && avail.has_visible_skills,
            Self::UpdateSkillInput => avail.motion_allowed && avail.has_set_input_skill,
            Self::GimbalControl => avail.motion_allowed && avail.gimbal_limits_complete,
            Self::StopMotion | Self::EmergencyStop => true,
        }
    }
}

/// Live capability availability gates computed once per [`CapabilityRevisionMaterial`] snapshot.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct AgentToolAvailability {
    pub motion_allowed: bool,
    pub has_visible_skills: bool,
    pub has_set_input_skill: bool,
    pub gimbal_limits_complete: bool,
}

pub(crate) struct VisibleSkillEntry<'a> {
    pub bundle: &'a RuntimeSkillBundle,
    pub summary: Option<SkillInterfaceSummary>,
}

impl VisibleSkillEntry<'_> {
    pub fn execution_model(&self) -> ExecutionModel {
        self.summary
            .as_ref()
            .map_or(ExecutionModel::Unspecified, |s| s.execution_model)
    }

    pub fn stop_behavior(&self) -> StopBehaviorKind {
        self.summary
            .as_ref()
            .map_or(StopBehaviorKind::Unspecified, |s| s.stop_behavior)
    }

    pub fn deadman_ttl_ms(&self) -> Option<u32> {
        self.summary.as_ref().and_then(|s| s.deadman_ttl_ms())
    }

    pub fn channels(&self) -> &[SkillChannelSummary] {
        self.summary.as_ref().map_or(&[], |s| s.channels.as_slice())
    }
}

/// Shared capability revision & availability material collected ONCE by `capability_revision()`,
/// `build_capabilities_payload()`, and `POST /agent/actions`.
pub(crate) struct CapabilityRevisionMaterial<'a> {
    pub boot_id_hex: String,
    pub hal_boot_id_hex: String,
    pub urdf_sha256_hex: Option<String>,
    pub limits_sha256_hex: Option<String>,
    pub catalog_generation: u64,
    pub read_only: bool,
    pub tactile_mounts: &'a [TactileMountSpec],
    pub camera_mount: Option<&'a CameraMountSpec>,
    pub visible_skills: Vec<VisibleSkillEntry<'a>>,
    pub availability: AgentToolAvailability,
}

#[derive(Serialize)]
struct CapabilityRevisionDigestInput<'a> {
    boot_id: &'a str,
    hal_boot_id: &'a str,
    urdf_sha256: Option<&'a str>,
    limits_sha256: Option<&'a str>,
    catalog_generation: u64,
    read_only: bool,
    motion_allowed: bool,
    tactile_mounts: &'a [TactileMountSpec],
    camera_mount: Option<&'a CameraMountSpec>,
    skills: Vec<(&'a str, String, Option<u32>)>,
    gimbal_limits_complete: bool,
}

fn format_optional_boot_id(boot_id: u128) -> String {
    if boot_id != 0 {
        format!("{boot_id:032x}")
    } else {
        String::new()
    }
}

/// Computes immutable [`AgentToolAvailability`] gates with zero heap allocations.
pub(crate) fn agent_tool_availability(ctx: &AgentServerDeps) -> AgentToolAvailability {
    let topology = ctx.topology.as_ref();
    let mut has_visible_skills = false;
    let mut has_set_input_skill = false;
    if let Some(catalog) = ctx.tasks.catalog() {
        for bundle in catalog.skills().values() {
            if !bundle
                .entry
                .metadata
                .as_ref()
                .is_some_and(|m| m.voice_visible)
            {
                continue;
            }
            has_visible_skills = true;
            if !has_set_input_skill
                && bundle
                    .entry
                    .contract
                    .as_ref()
                    .and_then(|c| c.interface.as_ref())
                    .is_some_and(|i| i.supports_set_input())
            {
                has_set_input_skill = true;
            }
        }
    }
    let body_limits_complete = !topology.body_joint_names.is_empty()
        && (0..topology.body_joint_names.len()).all(|i| topology.body_joint_limit(i).is_some());
    let motion_allowed = !ctx.read_only && topology.trusted && body_limits_complete;
    AgentToolAvailability {
        motion_allowed,
        has_visible_skills,
        has_set_input_skill,
        gimbal_limits_complete: topology.gimbal_limits_complete(),
    }
}

impl<'a> CapabilityRevisionMaterial<'a> {
    pub fn collect(ctx: &'a AgentServerDeps, snap_opt: Option<&MotionSnapshot>) -> Self {
        let preview = ctx.robot_preview.as_deref();
        let parsed_urdf = preview.map(RobotPreview::parsed_urdf);
        let topology = ctx.topology.as_ref();

        let boot_id_hex = snap_opt.map_or_else(String::new, |s| format_optional_boot_id(s.boot_id));
        let hal_boot_id_hex =
            snap_opt.map_or_else(String::new, |s| format_optional_boot_id(s.hal_boot_id));
        let urdf_sha256_hex = parsed_urdf.map(|u| format_hex_32(&u.urdf_sha256));
        let limits_sha256_hex = topology.limits_sha256.as_ref().map(format_hex_32);
        let catalog_generation = ctx
            .tasks
            .catalog()
            .map_or(0, |cat| cat.catalog_generation());
        let tactile_mounts = preview.map_or(&[][..], |p| p.manifest().tactile_mounts.as_slice());
        let camera_mount = preview.and_then(|p| p.manifest().camera_mount.as_ref());

        let mut visible_skills = Vec::new();
        if let Some(catalog) = ctx.tasks.catalog() {
            for bundle in catalog.skills().values() {
                if !bundle
                    .entry
                    .metadata
                    .as_ref()
                    .is_some_and(|m| m.voice_visible)
                {
                    continue;
                }
                let summary = SkillInterfaceSummary::from_bundle(bundle);
                visible_skills.push(VisibleSkillEntry { bundle, summary });
            }
        }

        let availability = agent_tool_availability(ctx);

        Self {
            boot_id_hex,
            hal_boot_id_hex,
            urdf_sha256_hex,
            limits_sha256_hex,
            catalog_generation,
            read_only: ctx.read_only,
            tactile_mounts,
            camera_mount,
            visible_skills,
            availability,
        }
    }

    /// Computes the canonical `capability_revision` digest directly from typed fields without
    /// constructing the full capabilities `serde_json::Value` tree.
    pub fn digest(&self) -> String {
        let skills = self
            .visible_skills
            .iter()
            .map(|entry| {
                (
                    entry.bundle.skill_id(),
                    format_hex_32(&entry.bundle.entry_digest),
                    entry.deadman_ttl_ms(),
                )
            })
            .collect();
        let input = CapabilityRevisionDigestInput {
            boot_id: &self.boot_id_hex,
            hal_boot_id: &self.hal_boot_id_hex,
            urdf_sha256: self.urdf_sha256_hex.as_deref(),
            limits_sha256: self.limits_sha256_hex.as_deref(),
            catalog_generation: self.catalog_generation,
            read_only: self.read_only,
            motion_allowed: self.availability.motion_allowed,
            tactile_mounts: self.tactile_mounts,
            camera_mount: self.camera_mount,
            skills,
            gimbal_limits_complete: self.availability.gimbal_limits_complete,
        };
        let rev_bytes = serde_json::to_vec(&input).unwrap_or_default();
        let rev_hash: [u8; 32] = Sha256::digest(&rev_bytes).into();
        format_hex_32(&rev_hash)
    }
}

/// Returns the cached canonical `capability_revision` keyed by `(boot_id, hal_boot_id)`
/// with zero JSON serialization or SHA-256 hashing on steady-state hits.
pub(crate) fn capability_revision_cached(
    ctx: &AgentServerDeps,
    snap_opt: Option<&MotionSnapshot>,
) -> Arc<str> {
    let boot_id = snap_opt.map_or(0, |s| s.boot_id);
    let hal_boot_id = snap_opt.map_or(0, |s| s.hal_boot_id);
    if let Some(cached) = ctx.cached_capability_revision(boot_id, hal_boot_id) {
        return cached;
    }
    let rev: Arc<str> = Arc::from(CapabilityRevisionMaterial::collect(ctx, snap_opt).digest());
    ctx.store_capability_revision(boot_id, hal_boot_id, Arc::clone(&rev));
    rev
}

/// Computes the canonical `capability_revision` hash without allocating the full JSON capabilities tree.
pub fn capability_revision(ctx: &AgentServerDeps, snap_opt: Option<&MotionSnapshot>) -> String {
    capability_revision_cached(ctx, snap_opt).to_string()
}

/// Computes the canonical `capability_revision` and full `GET /agent/capabilities` JSON payload.
pub fn build_capabilities_payload(
    ctx: &AgentServerDeps,
    snap_opt: Option<&MotionSnapshot>,
) -> (String, Value) {
    let material = CapabilityRevisionMaterial::collect(ctx, snap_opt);
    let preview = ctx.robot_preview.as_deref();
    let parsed_urdf = preview.map(RobotPreview::parsed_urdf);
    let manifest_joints = preview.map(|p| &p.manifest().joints);
    let topology = ctx.topology.as_ref();

    // Build kinematics list from topology + RobotPreview manifest mapping + startup-cached URDF.
    // Never fabricate direction, offset, or joint type when URDF/manifest mapping is absent.
    let joint_kinematics =
        |name: &str, domain: &str, min_rad: Option<f32>, max_rad: Option<f32>| {
            let mapped = manifest_joints.and_then(|m| m.get(name));
            let lookup_name = mapped.map_or(name, |m| m.name.as_str());
            let urdf_j = parsed_urdf.and_then(|u| u.joints.get(lookup_name));
            let urdf_joint = mapped
                .map(|m| m.name.as_str())
                .or_else(|| urdf_j.map(|j| j.name.as_str()));
            let kinematics_known = mapped.is_some() && urdf_j.is_some();
            json!({
                "name": name,
                "urdf_joint": urdf_joint,
                "kinematics_known": kinematics_known,
                "direction": mapped.map(|m| m.direction),
                "offset_rad": mapped.map(|m| m.offset_rad),
                "domain": domain,
                "type": urdf_j.map(|j| j.joint_type.as_str()),
                "parent_link": urdf_j.map(|j| j.parent_link.as_str()),
                "child_link": urdf_j.map(|j| j.child_link.as_str()),
                "origin_xyz": urdf_j.map(|j| j.origin_xyz),
                "origin_rpy": urdf_j.map(|j| j.origin_rpy),
                "axis": urdf_j.and_then(|j| j.axis),
                "min_rad": min_rad,
                "max_rad": max_rad,
                "min_deg": min_rad.map(f32::to_degrees),
                "max_deg": max_rad.map(f32::to_degrees),
            })
        };
    let mut joint_entries = Vec::new();
    for (idx, name) in topology.body_joint_names.iter().enumerate() {
        let lim = topology.body_joint_limit(idx);
        let mut entry =
            joint_kinematics(name, "body", lim.map(|l| l.min_rad), lim.map(|l| l.max_rad));
        if let Some(obj) = entry.as_object_mut() {
            obj.insert("assembly_index".into(), json!(idx));
        }
        joint_entries.push(entry);
    }
    for (axis_id, axis) in topology.gimbal_axis_slots() {
        let mut entry = joint_kinematics(&axis.name, "gimbal", axis.min_rad, axis.max_rad);
        if let Some(obj) = entry.as_object_mut() {
            obj.insert("role".into(), json!(axis.role));
            obj.insert("slot".into(), json!(axis_id.slot()));
        }
        joint_entries.push(entry);
    }

    let kinematics = json!({
        "source": if parsed_urdf.is_some() { "urdf" } else { "topology_only" },
        "control_hz": topology.control_hz,
        "trusted": topology.trusted,
        "joints": joint_entries,
    });

    let camera_mount = match preview.and_then(RobotPreview::resolved_camera_mount) {
        Some((source, mount)) => json!({
            "source": source,
            "mount": mount,
        }),
        None => json!({
            "source": "none",
            "mount": Value::Null,
        }),
    };

    let mut skills_json = Vec::with_capacity(material.visible_skills.len());
    let mut skill_ids = Vec::with_capacity(material.visible_skills.len());
    for entry in &material.visible_skills {
        let bundle = entry.bundle;
        let meta = bundle.entry.metadata.as_ref();
        let policy = bundle.entry.policy.as_ref();
        let channels: Vec<Value> = entry
            .channels()
            .iter()
            .map(|ch| {
                json!({
                    "id": ch.id,
                    "unit": ch.unit,
                    "dynamics": ch.dynamics.as_str(),
                    "reference_frame": ch.reference_frame,
                    "scale_exp": ch.scale_exp,
                    "min_ticks": ch.min_ticks,
                    "max_ticks": ch.max_ticks,
                    "origin_ticks": ch.origin_ticks,
                    "default_ticks": ch.default_ticks,
                    "step_ticks": ch.step_ticks,
                })
            })
            .collect();
        skill_ids.push(bundle.skill_id().to_owned());
        skills_json.push(json!({
            "skill_id": bundle.skill_id(),
            "display_name": meta.map_or(bundle.skill_id(), |m| m.display_name.as_str()),
            "description": meta.map_or("", |m| m.description.as_str()),
            "board_motion_allowed": bundle.verification.board_motion_allowed,
            "execution_model": entry.execution_model().as_str(),
            "stop_behavior": entry.stop_behavior().as_str(),
            "deadman_ttl_ms": entry.deadman_ttl_ms(),
            "entry_pose": policy.and_then(|p| p.entry_pose.as_ref()).map(|ep| ep.pose_id.as_str()),
            "receiver_skill_id": policy.and_then(|p| p.receiver_skill_id.as_deref()),
            "channels": channels,
        }));
    }

    // Dynamically project hardware tools using the exact AgentTool::is_available predicate.
    let avail = material.availability;
    let mut tools = Vec::new();
    if AgentTool::StartSkill.is_available(avail) {
        tools.push(json!({
            "name": AgentTool::StartSkill.as_str(),
            "description": "Start an approved robot skill by skill_id. Verify entry posture from live state first; for continuous skills, renew inputs within deadman_ttl_ms.",
            "mutating": true,
            "domain": "body",
            "parameters": {
                "type": "object",
                "properties": {
                    "skill_id": {
                        "type": "string",
                        "enum": skill_ids,
                        "description": "Identifier of the approved robot skill to start."
                    },
                    "deadman_ttl_ms": {
                        "type": "integer",
                        "minimum": MIN_CONTINUOUS_DEADMAN_TTL_MS,
                        "maximum": MAX_CONTINUOUS_DEADMAN_TTL_MS,
                        "description": "Optional deadman lease TTL in milliseconds for continuous skills that require periodic input renewal."
                    }
                },
                "required": ["skill_id"],
                "additionalProperties": false
            }
        }));
    }
    if AgentTool::UpdateSkillInput.is_available(avail) {
        tools.push(json!({
            "name": AgentTool::UpdateSkillInput.as_str(),
            "description": "Update live integer-tick command channels of the active skill and renew its deadman lease. Requires the observed skill generation.",
            "mutating": true,
            "domain": "body",
            "parameters": {
                "type": "object",
                "properties": {
                    "channels": {
                        "type": "object",
                        "additionalProperties": { "type": "integer" },
                        "description": "Complete channel_id to integer tick value map matching the active skill's channel specification."
                    },
                    "expected_generation": {
                        "type": "integer",
                        "minimum": 1,
                        "description": "Observed active skill generation from start_skill or read_state; never rebinds across generations."
                    }
                },
                "required": ["channels", "expected_generation"],
                "additionalProperties": false
            }
        }));
    }
    if AgentTool::GimbalControl.is_available(avail) {
        let mut gimbal_props = Map::new();
        gimbal_props.insert(
            "cmd".into(),
            json!({
                "type": "string",
                "enum": ["home", "move", "stop"],
                "description": "Gimbal command: home to initialize/center, move to position axes in degrees, or stop to halt."
            }),
        );
        for (_, axis) in topology.gimbal_axis_slots() {
            let key = format!("{}_deg", axis.role);
            let min_d = axis.min_rad.map_or(0.0, f32::to_degrees);
            let max_d = axis.max_rad.map_or(0.0, f32::to_degrees);
            gimbal_props.insert(
                key,
                json!({
                    "type": "number",
                    "minimum": min_d,
                    "maximum": max_d,
                    "description": format!("Target {} angle in degrees ({min_d:.1}..{max_d:.1}).", axis.role)
                }),
            );
        }
        tools.push(json!({
            "name": AgentTool::GimbalControl.as_str(),
            "description": "Control the head gimbal within physical joint limits (home, move in degrees, or stop).",
            "mutating": true,
            "domain": "gimbal",
            "parameters": {
                "type": "object",
                "properties": gimbal_props,
                "required": ["cmd"],
                "additionalProperties": false
            }
        }));
    }
    if AgentTool::StopMotion.is_available(avail) {
        tools.push(json!({
            "name": AgentTool::StopMotion.as_str(),
            "description": "Stop active body skill and/or head gimbal motion according to the active skill's stop_behavior (transitions stop-capable continuous skills to hold_settled rather than releasing torque; verify posture from live telemetry).",
            "mutating": true,
            "domain": "all",
            "parameters": {
                "type": "object",
                "properties": {
                    "domain": {
                        "type": "string",
                        "enum": StopScope::VALID_STRS,
                        "description": "Motion domain to stop: body, gimbal, or all (defaults to all)."
                    },
                    "expected_generation": {
                        "type": "integer",
                        "minimum": 1,
                        "description": "Optional active body generation to target when stopping a specific run."
                    }
                },
                "additionalProperties": false
            }
        }));
    }
    if AgentTool::EmergencyStop.is_available(avail) {
        tools.push(json!({
            "name": AgentTool::EmergencyStop.as_str(),
            "description": "Unconditionally trigger an immediate hardware emergency stop.",
            "mutating": true,
            "domain": "all",
            "parameters": {
                "type": "object",
                "properties": {
                    "reason": {
                        "type": "string",
                        "description": "Optional short reason recorded with the emergency stop trip."
                    }
                },
                "additionalProperties": false
            }
        }));
    }

    let boot_id = snap_opt.map_or(0, |s| s.boot_id);
    let hal_boot_id = snap_opt.map_or(0, |s| s.hal_boot_id);
    let capability_revision = match ctx.cached_capability_revision(boot_id, hal_boot_id) {
        Some(cached) => cached.to_string(),
        None => {
            let rev = material.digest();
            ctx.store_capability_revision(boot_id, hal_boot_id, Arc::from(rev.as_str()));
            rev
        }
    };
    let streams = ctx.media.streams();
    let payload = json!({
        "capability_revision": capability_revision,
        "boot_id": material.boot_id_hex,
        "hal_boot_id": material.hal_boot_id_hex,
        "urdf_sha256": material.urdf_sha256_hex,
        "limits_sha256": material.limits_sha256_hex,
        "catalog_generation": material.catalog_generation,
        "read_only": material.read_only,
        "ai_vision_allowed": streams.ai_vision_allowed(),
        "ai_vision_gen": streams.ai_vision_gen,
        "camera_gen": streams.camera_gen,
        "kinematics": kinematics,
        "camera_mount": camera_mount,
        "tactile_mounts": material.tactile_mounts,
        "skills": skills_json,
        "tools": tools,
    });
    (capability_revision, payload)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_urdf_joints_and_camera_fixed_joint() {
        let urdf = br#"
<robot name="demo_robot">
  <joint name="left_knee_pitch_joint" type="revolute">
    <parent link="left_thigh_link"/>
    <child link="left_shin_link"/>
    <origin xyz="0.0 0.0 -0.18" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
  </joint>
  <joint name="head_camera_fixed_joint" type="fixed">
    <parent link="head_roll_link"/>
    <child link="head_camera_optical_frame"/>
    <origin xyz="0.045 0.0 0.02" rpy="-1.5708 0 -1.5708"/>
  </joint>
</robot>"#;
        let parsed = parse_urdf_kinematics(urdf);
        assert_eq!(parsed.joints.len(), 2);
        let knee = parsed.joints.get("left_knee_pitch_joint").unwrap();
        assert_eq!(knee.parent_link, "left_thigh_link");
        assert_eq!(knee.child_link, "left_shin_link");
        assert_eq!(knee.axis, Some([0.0, 1.0, 0.0]));
        let cam = parsed.camera_mount.expect("camera mount detected");
        assert_eq!(cam.parent_link, "head_roll_link");
        assert_eq!(cam.child_link, "head_camera_optical_frame");
        assert!((cam.xyz[0] - 0.045).abs() < 1e-6);
    }

    #[test]
    fn returns_none_camera_mount_when_urdf_has_no_camera_joint() {
        let urdf = br#"
<robot name="demo_robot">
  <joint name="head_roll_joint" type="revolute">
    <parent link="head_pitch_link"/>
    <child link="head_roll_link"/>
    <origin xyz="0 0 0.03" rpy="0 0 0"/>
    <axis xyz="1 0 0"/>
  </joint>
</robot>"#;
        let parsed = parse_urdf_kinematics(urdf);
        assert!(parsed.camera_mount.is_none());
    }
}
