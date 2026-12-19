// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Pure zero-hardcode SSOT Qwen3.8 Omni / OpenAI-compatible Realtime
//! `session.update` schema & first-principles dynamic instruction compiler.
//!
//! Strictly ZERO network/WebSocket/Unix I/O and ZERO hardcoded skills, joint counts,
//! gimbal axis names/limits, scenario scripts, or voice literals:
//! delegates all capability schemas to [`compile_voice_tools`] and projects the full
//! SSOT capability inventory alongside the five first-principles embodied reasoning rules.

use std::collections::BTreeSet;

use onboard_robot_control_sdk::MAX_BODY_JOINTS;
use serde_json::{Value, json};

use crate::{ports::RobotTopology, safety::authority::StopScope, tasks::VoiceSkillSummary};

pub use super::capabilities::SessionUpdateOptions;
use super::{
    capabilities::{
        compile_voice_tools, format_scaled_ticks, gimbal_axis_bounds_deg, gimbal_axis_key,
    },
    config::VoiceSessionConfig,
};

/// Dynamically composes first-principles system instructions strictly from live SSOT capabilities
/// and full skill/channel/topology/preset metadata.
pub fn build_dynamic_instructions(
    skills: &[VoiceSkillSummary],
    topology: &RobotTopology,
    opts: &SessionUpdateOptions,
) -> String {
    let tools = compile_voice_tools(skills, topology, opts, &VoiceSessionConfig::default());
    build_dynamic_instructions_for_tools(skills, topology, opts, &tools)
}

fn build_dynamic_instructions_for_tools(
    skills: &[VoiceSkillSummary],
    topology: &RobotTopology,
    opts: &SessionUpdateOptions,
    tools: &[Value],
) -> String {
    let registered: BTreeSet<&str> = tools
        .iter()
        .filter_map(|t| t.get("name").and_then(Value::as_str))
        .collect();
    let has_camera_snapshot = registered.contains("camera_snapshot");
    #[cfg(feature = "simulation")]
    let has_reset_pose = registered.contains("reset_pose");
    #[cfg(not(feature = "simulation"))]
    let has_reset_pose = false;
    let has_gimbal = registered.contains("gimbal_control");
    let has_motor = registered.contains("motor_control");
    let registered_skill_tools: Vec<&str> = [
        "skill_start",
        "skill_set_input",
        "skill_stop",
        "skill_cancel",
    ]
    .into_iter()
    .filter(|name| registered.contains(name))
    .collect();

    let mut capability_kinds: Vec<&str> = Vec::new();
    if !registered_skill_tools.is_empty() {
        capability_kinds.push(
            "skills (execution_model, entry_pose, receiver_skill_id, stop_behavior, channels)",
        );
    }
    if has_gimbal || has_motor {
        capability_kinds.push("declared gimbal/joint limits in degrees");
    }
    if registered.contains("wait") {
        capability_kinds.push("wait");
    }
    if has_camera_snapshot {
        capability_kinds.push("camera_snapshot");
    }
    #[cfg(feature = "simulation")]
    if has_reset_pose {
        capability_kinds.push("declared pose presets via reset_pose");
    }
    #[cfg(feature = "simulation")]
    let recovery_clause = if has_reset_pose {
        "inspect read_robot_state when posture, mode, or safety is uncertain; satisfy declared \
         preconditions using reachable declared transition capabilities, or use declared \
         reset_pose presets when no transition path is reachable from the current posture."
    } else {
        "inspect read_robot_state when posture, mode, or safety is uncertain; satisfy declared \
         preconditions using reachable declared capabilities before proceeding."
    };
    #[cfg(not(feature = "simulation"))]
    let recovery_clause = {
        let _ = has_reset_pose;
        "inspect read_robot_state when posture, mode, or safety is uncertain; satisfy declared \
         preconditions using reachable declared capabilities before proceeding."
    };

    let mut parts = vec![format!(
        "You are the Onboard embodied robot assistant. Operate strictly from the declared atomic \
         tools and live physical telemetry using these five rules:\n\
         1. Capabilities: understand every declared capability and its metadata ({}) and compose \
         them autonomously to move from the current physical state to the user's goal.\n\
         2. Preconditions: while remaining_steps > 0, {}\n\
         3. Silent chaining and recovery: whenever another tool call is needed — including \
         multi-step continuation or recovery after a recoverable ok:false error while \
         remaining_steps > 0 — emit the next or corrected function_call directly with zero \
         preceding speech or text. Reply in speech or text only when the goal is complete, \
         unreachable with available capabilities, or blocked by a human-required safety latch.\n\
         4. Concurrency and safety precedence: Body and Gimbal domains are orthogonal and may \
         execute together in one response; never emit two conflicting ordinary writes in the same \
         domain; safety exits preempt ordinary writes in their domain; invoke emergency_stop \
         immediately on any emergency halt request.\n\
         5. Truthfulness: never fabricate visual observations or telemetry values, and never \
         claim an action succeeded unless its tool outcome returned ok:true.",
        capability_kinds.join(", "),
        recovery_clause
    )];

    if !skills.is_empty() && !registered_skill_tools.is_empty() {
        let skill_summary: Vec<String> = skills
            .iter()
            .map(|s| {
                let mut meta = vec![
                    s.execution_model.as_str().to_owned(),
                    format!("stop: {}", s.stop_behavior.as_str()),
                ];
                if let Some(ep) = s.entry_pose.as_deref() {
                    meta.push(format!("entry_pose: {ep}"));
                }
                if let Some(recv) = s.receiver_skill_id.as_deref() {
                    meta.push(format!("receiver: {recv}"));
                }
                if !s.channels.is_empty() {
                    let ch_desc: Vec<String> = s
                        .channels
                        .iter()
                        .map(|ch| {
                            let pmin = format_scaled_ticks(ch.min_ticks, ch.scale_exp);
                            let pmax = format_scaled_ticks(ch.max_ticks, ch.scale_exp);
                            let pdef = format_scaled_ticks(ch.default_ticks, ch.scale_exp);
                            format!(
                                "{} ({}: {}..{} {}, default {}, ticks {}..{}, step {}, scale 10^{})",
                                ch.id,
                                ch.label,
                                pmin,
                                pmax,
                                ch.unit,
                                pdef,
                                ch.min_ticks,
                                ch.max_ticks,
                                ch.step_ticks,
                                ch.scale_exp
                            )
                        })
                        .collect();
                    meta.push(format!("channels: [{}]", ch_desc.join(", ")));
                }
                let desc_part = if s.description.trim().is_empty() {
                    String::new()
                } else {
                    format!(" — {}", s.description.trim())
                };
                format!(
                    "{} ({}){} [{}]",
                    s.skill_id,
                    s.display_name,
                    desc_part,
                    meta.join("; ")
                )
            })
            .collect();
        parts.push(format!(
            "Discovered skill capabilities (via {}): {}.",
            registered_skill_tools.join(" / "),
            skill_summary.join(" | ")
        ));
    }

    if has_gimbal && topology.has_gimbal() {
        let axis_summary: Vec<String> = topology
            .gimbal_axis_slots()
            .map(|(_, a)| {
                let key = gimbal_axis_key(a);
                match gimbal_axis_bounds_deg(a) {
                    Some((lo_deg, hi_deg)) => format!("{key} ({lo_deg:.1}..{hi_deg:.1} deg)"),
                    None => key.to_owned(),
                }
            })
            .collect();
        parts.push(format!(
            "Head gimbal control via gimbal_control (degrees) covers axes: {}.",
            axis_summary.join(", ")
        ));
    }

    if has_motor && topology.trusted && !topology.body_joint_names.is_empty() {
        parts.push(format!(
            "Direct body joint positioning via motor_control (degrees) covers {} trusted body joints.",
            topology.body_joint_names.len().min(MAX_BODY_JOINTS)
        ));
    }

    #[cfg(feature = "simulation")]
    if has_reset_pose && !opts.available_pose_presets.is_empty() {
        parts.push(format!(
            "Declared initial pose presets via reset_pose: {}.",
            opts.available_pose_presets.join(", ")
        ));
    }
    #[cfg(not(feature = "simulation"))]
    let _ = opts;

    if has_camera_snapshot {
        parts.push(
            "Live head-camera frames are streamed continuously while Camera sharing is enabled. \
             Use those frames directly to describe what the robot sees, and call camera_snapshot \
             when an immediate fresh frame is needed."
                .to_owned(),
        );
    } else {
        parts.push(
            "Camera sharing is currently disabled; do not claim to see live camera frames unless \
             the operator enables Camera."
                .to_owned(),
        );
    }

    parts.join("\n\n")
}

fn build_session_update_envelope(
    instructions: &str,
    tools: Value,
    opts: &SessionUpdateOptions,
    config: &VoiceSessionConfig,
) -> Value {
    let modalities = if opts.speaker_enabled {
        json!(["text", "audio"])
    } else {
        json!(["text"])
    };
    let audio = config.audio_config();
    json!({
        "type": "session.update",
        "session": {
            "instructions": instructions,
            "modalities": modalities,
            "turn_detection": { "type": "server_vad" },
            "audio": {
                "input": {
                    "format": {
                        "type": audio.encoding,
                        "sample_rate": audio.input_sample_rate,
                        "channels": audio.channels,
                        "sample_format": audio.sample_format
                    }
                },
                "output": {
                    "format": {
                        "type": audio.encoding,
                        "sample_rate": audio.output_sample_rate
                    },
                    "voice": audio.voice
                }
            },
            "tools": tools,
            "tool_choice": "auto"
        }
    })
}

/// Builds the Qwen3.8 Omni / OpenAI-compatible Realtime `session.update` payload purely from
/// [`compile_voice_tools`], first-principles instructions, and audio config.
pub fn build_dynamic_session_update(
    skills: &[VoiceSkillSummary],
    topology: &RobotTopology,
    opts: &SessionUpdateOptions,
    config: &VoiceSessionConfig,
) -> Value {
    let tools = compile_voice_tools(skills, topology, opts, config);
    let instructions = build_dynamic_instructions_for_tools(skills, topology, opts, &tools);
    build_session_update_envelope(&instructions, Value::Array(tools), opts, config)
}

/// Builds the thin Chat-Supervisor Realtime `session.update` when the embodied agent host is live.
/// Exposes strictly 3 tools: `emergency_stop`, `stop_motion`, and fast-ack `delegate_robot_task`.
pub fn build_thin_supervisor_session_update(
    opts: &SessionUpdateOptions,
    config: &VoiceSessionConfig,
) -> Value {
    let tools = json!([
        {
            "type": "function",
            "name": "emergency_stop",
            "description": "Unconditionally trigger an immediate hardware emergency stop.",
            "parameters": {
                "type": "object",
                "properties": {},
                "additionalProperties": false
            }
        },
        {
            "type": "function",
            "name": "stop_motion",
            "description": "Immediately stop active robot body and/or head gimbal motion safely.",
            "parameters": {
                "type": "object",
                "properties": {
                    "domain": {
                        "type": "string",
                        "enum": StopScope::VALID_STRS,
                        "description": "Motion domain to stop: body, gimbal, or all (defaults to all)."
                    }
                },
                "additionalProperties": false
            }
        },
        {
            "type": "function",
            "name": "delegate_robot_task",
            "description": "Delegate any physical robot action, inspection, gesture, locomotion, or state query to the embodied robot planner. Returns immediately with an acknowledgment.",
            "parameters": {
                "type": "object",
                "properties": {
                    "intent": { "type": "string", "description": "Concise user request to execute on the robot." }
                },
                "required": ["intent"],
                "additionalProperties": false
            }
        }
    ]);
    build_session_update_envelope(
        "You are the low-latency voice frontend for the Onboard robot. \
         For urgent halts call emergency_stop immediately. To halt current motion \
         call stop_motion. For any physical robot task, movement, gesture, camera \
         inspection, or telemetry question, call delegate_robot_task immediately \
         with the user's intent, give a brief natural acknowledgment, and wait for \
         the embodied planner's summary.",
        tools,
        opts,
        config,
    )
}
