// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Single Declarative Capability Compiler.
//!
//! Single SSOT compiler for every dynamic Agent tool's conditional registration predicate,
//! JSON Schema, safety class, and contract formatters.

use onboard_robot_control_sdk::MAX_BODY_JOINTS;
use serde_json::{Map, Value, json};

use crate::{
    ports::{GimbalAxisSpec, RobotTopology},
    tasks::{MANUAL_GAIN_SCALE_MAX, MANUAL_GAIN_SCALE_MIN, SkillChannelSummary, VoiceSkillSummary},
};

use super::config::VoiceSessionConfig;

/// Parsed function call received from the upstream Realtime model.
#[derive(Clone, Debug, PartialEq)]
pub struct ToolCall {
    pub response_id: String,
    pub call_id: String,
    pub name: String,
    pub args: Value,
}

/// Deterministic action safety class.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ToolClass {
    EmergencyStop,
    ReadOnly,
    SafetyExit,
    OrdinaryMotionWrite,
    Unknown,
}

/// Dynamic runtime options controlling the Realtime `session.update` capability schemas.
#[derive(Clone, Debug, Default, Eq, PartialEq)]
pub struct SessionUpdateOptions {
    pub ai_vision_enabled: bool,
    pub jpeg_snapshot_supported: bool,
    pub speaker_enabled: bool,
    pub active_skill_id: Option<String>,
    pub available_pose_presets: Vec<String>,
}

/// Compiles the live set of 3..11 atomic tool schemas strictly from live SSOT state.
pub fn compile_voice_tools(
    skills: &[VoiceSkillSummary],
    topology: &RobotTopology,
    opts: &SessionUpdateOptions,
    config: &VoiceSessionConfig,
) -> Vec<Value> {
    let mut tools = Vec::with_capacity(11);

    tools.push(json!({
        "type": "function",
        "name": "emergency_stop",
        "description": "Unconditionally trigger an immediate hardware emergency stop.",
        "parameters": { "type": "object", "properties": {}, "additionalProperties": false }
    }));
    tools.push(json!({
        "type": "function",
        "name": "read_robot_state",
        "description": "Read current robot motion mode/phase, safety gate, full body joint angles (deg), head gimbal angles (deg) and commands, IMU gravity & 0..180 deg tilt, host health, and live capabilities (read-only).",
        "parameters": { "type": "object", "properties": {}, "additionalProperties": false }
    }));
    tools.push(json!({
        "type": "function",
        "name": "wait",
        "description": format!(
            "Wait preemptibly for duration_ms milliseconds (0..={}) while checking emergency stop, operator takeover, and interruption, then return fresh live_state.",
            config.max_wait_duration_ms
        ),
        "parameters": {
            "type": "object",
            "properties": {
                "duration_ms": {
                    "type": "integer",
                    "minimum": 0,
                    "maximum": config.max_wait_duration_ms,
                    "description": format!("Duration to wait in milliseconds (0..={}).", config.max_wait_duration_ms)
                }
            },
            "required": ["duration_ms"],
            "additionalProperties": false
        }
    }));

    if opts.ai_vision_enabled && opts.jpeg_snapshot_supported {
        tools.push(json!({
            "type": "function",
            "name": "camera_snapshot",
            "description": "Capture one fresh head-camera JPEG frame for immediate visual inspection.",
            "parameters": { "type": "object", "properties": {}, "additionalProperties": false }
        }));
    }

    compile_skill_capabilities(skills, opts.active_skill_id.as_deref(), &mut tools);
    compile_gimbal_capability(topology, config, &mut tools);
    compile_motor_capability(topology, config, &mut tools);
    #[cfg(feature = "simulation")]
    compile_pose_reset_capability(&opts.available_pose_presets, &mut tools);

    tools
}

pub fn classify_tool_call(name: &str, args: &Value) -> ToolClass {
    match name {
        "emergency_stop" => ToolClass::EmergencyStop,
        "read_robot_state" | "camera_snapshot" | "wait" => ToolClass::ReadOnly,
        "skill_cancel" | "skill_stop" | "stop_motion" => ToolClass::SafetyExit,
        "motor_control" => match args.get("action").and_then(Value::as_str) {
            Some("release") => ToolClass::SafetyExit,
            _ => ToolClass::OrdinaryMotionWrite,
        },
        "gimbal_control" => match args.get("action").and_then(Value::as_str) {
            Some("stop") => ToolClass::SafetyExit,
            _ => ToolClass::OrdinaryMotionWrite,
        },
        "skill_start" | "skill_set_input" => ToolClass::OrdinaryMotionWrite,
        #[cfg(feature = "simulation")]
        "reset_pose" => ToolClass::OrdinaryMotionWrite,
        _ => ToolClass::Unknown,
    }
}

/// Allowed `gimbal_control` actions (`home / calibrate / move / sequence / stop`).
pub const fn allowed_gimbal_actions() -> &'static [&'static str] {
    &["move", "sequence", "home", "calibrate", "stop"]
}

/// Allowed `motor_control` actions.
pub const fn allowed_motor_actions() -> &'static [&'static str] {
    &["move", "sequence", "release"]
}

/// Converts `[min_rad, max_rad]` to inward-safe 1-decimal-place degrees `[min_deg, max_deg]`.
pub fn limit_bounds_deg(min_rad: f32, max_rad: f32) -> (f64, f64) {
    let raw_lo = f64::from(min_rad).to_degrees();
    let raw_hi = f64::from(max_rad).to_degrees();
    let mut lo = ((raw_lo * 10.0) - 1e-6).ceil() / 10.0;
    let mut hi = ((raw_hi * 10.0) + 1e-6).floor() / 10.0;
    if lo > hi {
        lo = raw_lo;
        hi = raw_hi;
    }
    if lo == 0.0 {
        lo = 0.0;
    }
    if hi == 0.0 {
        hi = 0.0;
    }
    (lo, hi)
}

/// Formats integer-lattice ticks at `10^scale_exp` as an exact trimmed decimal string.
pub fn format_scaled_ticks(ticks: i64, scale_exp: i32) -> String {
    if scale_exp >= 0 {
        let factor = 10_i128.pow(scale_exp.min(18) as u32);
        return (i128::from(ticks) * factor).to_string();
    }
    let digits = (-scale_exp).min(12) as usize;
    let denom = 10_i128.pow(digits as u32);
    let neg = ticks < 0;
    let abs = i128::from(ticks).unsigned_abs();
    let whole = abs / (denom as u128);
    let frac = abs % (denom as u128);
    let sign = if neg && (whole > 0 || frac > 0) {
        "-"
    } else {
        ""
    };
    if frac == 0 {
        format!("{sign}{whole}")
    } else {
        let frac_padded = format!("{frac:0width$}", width = digits);
        let frac_trimmed = frac_padded.trim_end_matches('0');
        format!("{sign}{whole}.{frac_trimmed}")
    }
}

pub fn format_channels_contract(channels: &[SkillChannelSummary]) -> Vec<Value> {
    channels
        .iter()
        .map(|ch| {
            json!({
                "id": ch.id,
                "label": ch.label,
                "unit": ch.unit,
                "min_ticks": ch.min_ticks,
                "max_ticks": ch.max_ticks,
                "origin_ticks": ch.origin_ticks,
                "default_ticks": ch.default_ticks,
                "step_ticks": ch.step_ticks,
                "scale_exp": ch.scale_exp,
                "physical_min": format_scaled_ticks(ch.min_ticks, ch.scale_exp),
                "physical_max": format_scaled_ticks(ch.max_ticks, ch.scale_exp),
                "physical_default": format_scaled_ticks(ch.default_ticks, ch.scale_exp),
            })
        })
        .collect()
}

pub(super) fn gimbal_axis_key(axis: &GimbalAxisSpec) -> &str {
    if axis.role.trim().is_empty() {
        axis.name.as_str()
    } else {
        axis.role.as_str()
    }
}

pub(super) fn gimbal_axis_bounds_deg(axis: &GimbalAxisSpec) -> Option<(f64, f64)> {
    match (axis.min_rad, axis.max_rad) {
        (Some(lo), Some(hi)) if lo.is_finite() && hi.is_finite() && lo < hi => {
            Some(limit_bounds_deg(lo, hi))
        }
        _ => None,
    }
}

pub fn gimbal_axis_limits_deg(topology: &RobotTopology) -> Value {
    let mut map = Map::new();
    for (_, axis) in topology.gimbal_axis_slots() {
        let entry = match gimbal_axis_bounds_deg(axis) {
            Some((lo_deg, hi_deg)) => json!({ "min_deg": lo_deg, "max_deg": hi_deg }),
            None => json!({ "min_deg": Value::Null, "max_deg": Value::Null }),
        };
        map.insert(gimbal_axis_key(axis).to_owned(), entry);
    }
    Value::Object(map)
}

pub fn body_joint_limits_deg(topology: &RobotTopology) -> Value {
    let body_count = topology.body_joint_names.len().min(MAX_BODY_JOINTS);
    let mut map = Map::new();
    for i in 0..body_count {
        let name = topology.body_joint_name(i);
        let entry = match topology.body_joint_limit(i) {
            Some(lim) if lim.min_rad.is_finite() && lim.max_rad.is_finite() => {
                let (lo_deg, hi_deg) = limit_bounds_deg(lim.min_rad, lim.max_rad);
                json!({ "min_deg": lo_deg, "max_deg": hi_deg })
            }
            _ => json!({ "min_deg": Value::Null, "max_deg": Value::Null }),
        };
        map.insert(name, entry);
    }
    Value::Object(map)
}

fn compile_skill_capabilities(
    skills: &[VoiceSkillSummary],
    active_skill_id: Option<&str>,
    tools: &mut Vec<Value>,
) {
    if skills.is_empty() {
        return;
    }
    let skill_ids: Vec<Value> = skills.iter().map(|s| json!(s.skill_id)).collect();
    let desc_lines: Vec<String> = skills
        .iter()
        .map(|s| format!("{}: {}", s.skill_id, s.display_name))
        .collect();
    tools.push(json!({
        "type": "function",
        "name": "skill_start",
        "description": format!(
            "Start one approved robot skill ({}). For finite_program skills, wait_for_completion defaults to true.",
            desc_lines.join("; ")
        ),
        "parameters": {
            "type": "object",
            "properties": {
                "skill_id": {
                    "type": "string",
                    "enum": skill_ids,
                    "description": "Identifier of the robot skill to start."
                },
                "wait_for_completion": {
                    "type": "boolean",
                    "description": "Optional: wait for skill completion before returning (defaults to true for finite_program skills, false for continuous_interactive skills)."
                }
            },
            "required": ["skill_id"],
            "additionalProperties": false
        }
    }));

    if skills.iter().any(|s| s.supports_set_input) {
        let active_skill = active_skill_id
            .and_then(|active_id| skills.iter().find(|s| s.skill_id == active_id))
            .filter(|s| s.supports_set_input && !s.channels.is_empty());
        let (description, channels_schema) = if let Some(skill) = active_skill {
            let mut ch_props = Map::new();
            let mut ch_required: Vec<Value> = Vec::with_capacity(skill.channels.len());
            for ch in &skill.channels {
                ch_required.push(json!(ch.id));
                let phys_min = format_scaled_ticks(ch.min_ticks, ch.scale_exp);
                let phys_max = format_scaled_ticks(ch.max_ticks, ch.scale_exp);
                let phys_def = format_scaled_ticks(ch.default_ticks, ch.scale_exp);
                ch_props.insert(
                    ch.id.clone(),
                    json!({
                        "type": "integer",
                        "minimum": ch.min_ticks,
                        "maximum": ch.max_ticks,
                        "description": format!(
                            "{} in integer ticks ({phys_min}..{phys_max} {}, default {phys_def}, scale 10^{}, step {})",
                            ch.label, ch.unit, ch.scale_exp, ch.step_ticks
                        ),
                    }),
                );
            }
            (
                format!(
                    "Update ALL integer-lattice continuous input channels for active skill '{}'. Every declared channel must be provided.",
                    skill.skill_id
                ),
                json!({
                    "type": "object",
                    "properties": Value::Object(ch_props),
                    "required": ch_required,
                    "additionalProperties": false
                }),
            )
        } else {
            (
                "Update ALL integer-lattice continuous input channels for the currently active continuous skill. Every declared channel of the active skill must be provided as an integer tick value.".to_owned(),
                json!({
                    "type": "object",
                    "additionalProperties": { "type": "integer" },
                    "description": "Map of channel_id to integer ticks matching the currently active skill's declared channels."
                }),
            )
        };
        tools.push(json!({
            "type": "function",
            "name": "skill_set_input",
            "description": description,
            "parameters": {
                "type": "object",
                "properties": { "channels": channels_schema },
                "required": ["channels"],
                "additionalProperties": false
            }
        }));
    }

    let stop_capable: Vec<&str> = skills
        .iter()
        .filter(|s| s.permits_stop())
        .map(|s| s.skill_id.as_str())
        .collect();
    let stop_desc = if stop_capable.is_empty() {
        "Gracefully stop the active robot skill when authorized by its declared stop_behavior; use skill_cancel to de-energize immediately when stop is not authorized.".to_owned()
    } else {
        format!(
            "Gracefully stop the active robot skill when its declared stop_behavior permits graceful stop (stop-capable skills: {}); use skill_cancel to de-energize immediately for other skills.",
            stop_capable.join(", ")
        )
    };
    tools.push(json!({
        "type": "function",
        "name": "skill_stop",
        "description": stop_desc,
        "parameters": { "type": "object", "properties": {}, "additionalProperties": false }
    }));
    tools.push(json!({
        "type": "function",
        "name": "skill_cancel",
        "description": "Cancel the active robot skill immediately and de-energize torque (unconditional safety exit for any active skill).",
        "parameters": { "type": "object", "properties": {}, "additionalProperties": false }
    }));
}

fn sequence_param_schema(targets_schema: Value, config: &VoiceSessionConfig) -> Value {
    json!({
        "type": "array",
        "description": format!("Ordered sequence of 1..={} target waypoints.", config.max_sequence_steps),
        "minItems": 1,
        "maxItems": config.max_sequence_steps,
        "items": {
            "type": "object",
            "properties": {
                "targets_deg": targets_schema,
                "dwell_ms": {
                    "type": "integer",
                    "minimum": 0,
                    "maximum": config.max_sequence_dwell_ms,
                    "description": format!("Optional hold time after reaching this waypoint in milliseconds (0..={}).", config.max_sequence_dwell_ms)
                }
            },
            "required": ["targets_deg"],
            "additionalProperties": false
        }
    })
}

fn compile_gimbal_capability(
    topology: &RobotTopology,
    config: &VoiceSessionConfig,
    tools: &mut Vec<Value>,
) {
    if !topology.has_gimbal() {
        return;
    }
    let mut axis_props = Map::new();
    let mut axis_labels = Vec::new();
    for (_, axis) in topology.gimbal_axis_slots() {
        let key = gimbal_axis_key(axis);
        let mut prop = Map::new();
        prop.insert("type".into(), json!("number"));
        if let Some((lo_deg, hi_deg)) = gimbal_axis_bounds_deg(axis) {
            prop.insert("minimum".into(), json!(lo_deg));
            prop.insert("maximum".into(), json!(hi_deg));
            prop.insert(
                "description".into(),
                json!(format!(
                    "{} target angle in degrees ({lo_deg}..{hi_deg}).",
                    axis.name
                )),
            );
            axis_labels.push(format!("{key} [{lo_deg}..{hi_deg} deg]"));
        } else {
            prop.insert(
                "description".into(),
                json!(format!("{} target angle in degrees.", axis.name)),
            );
            axis_labels.push(key.to_owned());
        }
        axis_props.insert(key.to_owned(), Value::Object(prop));
    }
    let targets_schema = json!({
        "type": "object",
        "description": "Map of gimbal axis name to target angle in degrees.",
        "properties": Value::Object(axis_props),
        "additionalProperties": false
    });
    tools.push(json!({
        "type": "function",
        "name": "gimbal_control",
        "description": format!(
            "Control the head gimbal ({}). Use 'home' when stopped, 'calibrate' to calibrate, 'move' with targets_deg for one pose, 'sequence' for 1..={} waypoints (dwell_ms <= {}), or 'stop' to halt.",
            axis_labels.join(", "),
            config.max_sequence_steps,
            config.max_sequence_dwell_ms
        ),
        "parameters": {
            "type": "object",
            "properties": {
                "action": {
                    "type": "string",
                    "enum": allowed_gimbal_actions(),
                    "description": "Gimbal action to execute."
                },
                "targets_deg": targets_schema.clone(),
                "sequence": sequence_param_schema(targets_schema, config)
            },
            "required": ["action"],
            "additionalProperties": false
        }
    }));
}

fn compile_motor_capability(
    topology: &RobotTopology,
    config: &VoiceSessionConfig,
    tools: &mut Vec<Value>,
) {
    if !topology.trusted || topology.body_joint_names.is_empty() {
        return;
    }
    let body_count = topology.body_joint_names.len().min(MAX_BODY_JOINTS);
    let mut joint_props = Map::new();
    for i in 0..body_count {
        let name = topology.body_joint_name(i);
        let mut prop = Map::new();
        prop.insert("type".into(), json!("number"));
        if let Some(lim) = topology.body_joint_limit(i) {
            let (lo_deg, hi_deg) = limit_bounds_deg(lim.min_rad, lim.max_rad);
            prop.insert("minimum".into(), json!(lo_deg));
            prop.insert("maximum".into(), json!(hi_deg));
            prop.insert(
                "description".into(),
                json!(format!("Target angle in degrees ({lo_deg}..{hi_deg}).")),
            );
        } else {
            prop.insert("description".into(), json!("Target angle in degrees."));
        }
        joint_props.insert(name, Value::Object(prop));
    }
    let targets_schema = json!({
        "type": "object",
        "description": "Map of body joint name to target angle in degrees.",
        "properties": Value::Object(joint_props),
        "additionalProperties": false
    });
    tools.push(json!({
        "type": "function",
        "name": "motor_control",
        "description": format!(
            "Control {body_count} body joints in degrees: use 'move' with targets_deg, 'sequence' for 1..={} waypoints (dwell_ms <= {}), or 'release' to de-energize.",
            config.max_sequence_steps,
            config.max_sequence_dwell_ms
        ),
        "parameters": {
            "type": "object",
            "properties": {
                "action": {
                    "type": "string",
                    "enum": allowed_motor_actions(),
                    "description": "Body motor control action to execute."
                },
                "targets_deg": targets_schema.clone(),
                "sequence": sequence_param_schema(targets_schema, config),
                "kp_scale": {
                    "type": "number",
                    "minimum": f64::from(MANUAL_GAIN_SCALE_MIN),
                    "maximum": f64::from(MANUAL_GAIN_SCALE_MAX),
                    "description": format!("Optional proportional gain scale ({}..={}).", MANUAL_GAIN_SCALE_MIN, MANUAL_GAIN_SCALE_MAX)
                },
                "kd_scale": {
                    "type": "number",
                    "minimum": f64::from(MANUAL_GAIN_SCALE_MIN),
                    "maximum": f64::from(MANUAL_GAIN_SCALE_MAX),
                    "description": format!("Optional derivative gain scale ({}..={}).", MANUAL_GAIN_SCALE_MIN, MANUAL_GAIN_SCALE_MAX)
                }
            },
            "required": ["action"],
            "additionalProperties": false
        }
    }));
}

#[cfg(feature = "simulation")]
fn compile_pose_reset_capability(available_pose_presets: &[String], tools: &mut Vec<Value>) {
    if available_pose_presets.is_empty() {
        return;
    }
    tools.push(json!({
        "type": "function",
        "name": "reset_pose",
        "description": "De-energize actuators and reposition the robot directly to a declared initial pose preset.",
        "parameters": {
            "type": "object",
            "properties": {
                "preset_id": {
                    "type": "string",
                    "enum": available_pose_presets,
                    "description": "Declared initial pose preset identifier."
                }
            },
            "required": ["preset_id"],
            "additionalProperties": false
        }
    }));
}
