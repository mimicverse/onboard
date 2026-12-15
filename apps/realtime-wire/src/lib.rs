// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};

pub const VERSION: &str = include_str!("../protocol-version");
const _: () = assert!(VERSION.len() == 8);
pub const STREAM_VERSION: &[u8; 8] = b"ONBRTS02";
const _: () = assert!(VERSION.len() == STREAM_VERSION.len());

pub const FRAME_CLIENT_JSON: u8 = 1;
pub const FRAME_CLIENT_PCM16: u8 = 2;
pub const FRAME_SERVER_JSON: u8 = 3;
pub const FRAME_SERVER_PCM16: u8 = 4;
pub const STREAM_MAX_FRAME_BYTES: usize = 512 * 1024;

pub const FRAME_LIMIT: usize = 16 * 1024;
pub const IMAGE_LIMIT: usize = 256 * 1024;
pub const SKILL_NAME_LIMIT: usize = 128;
pub const TURN_SKILL_LIMIT: usize = 32;

pub const TOOL: &str = "select_configured_skill";
pub const SET_VELOCITY: &str = "set_walk_velocity";
pub const STOP_WALK: &str = "stop_walk";
pub const READ_STATUS: &str = "read_skill_status";
pub const CANCEL_SKILL: &str = "cancel_skill";
pub const EMERGENCY_STOP: &str = "emergency_stop";
pub const MOTOR_JOG: &str = "motor_jog";
pub const MOTOR_RELEASE: &str = "motor_release";
pub const GIMBAL_POINT: &str = "gimbal_point";
pub const GIMBAL_HOME: &str = "gimbal_home";
pub const GIMBAL_CALIBRATE: &str = "gimbal_calibrate";
pub const CAMERA_SNAPSHOT: &str = "camera_snapshot";
pub const READ_TACTILE: &str = "read_tactile";
pub const READ_SYSTEM_STATUS: &str = "read_system_status";

#[derive(Clone, Copy, PartialEq, Eq, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum SkillOperation {
    Start,
    SetVelocity,
    Stop,
    Cancel,
    Reset,
    Status,
}

#[derive(Clone, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct SkillDescription {
    pub name: String,
    pub kind: String,
    pub method_version: String,
    pub operations: Vec<SkillOperation>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub warning: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub contract: Option<SkillContext>,
}

pub fn valid_skill_catalog(skills: &BTreeMap<String, SkillDescription>) -> bool {
    skills.len() <= TURN_SKILL_LIMIT && valid_skill_descriptions(skills)
}

pub fn valid_skill_descriptions(skills: &BTreeMap<String, SkillDescription>) -> bool {
    skills.iter().all(|(id, description)| {
        !id.is_empty() && id.len() <= 128 && description.name.len() <= SKILL_NAME_LIMIT
    })
}

#[derive(Clone, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct SkillContext {
    pub role: String,
    pub applicable_scenario: String,
    pub predispatch_information: String,
    pub exit_condition: String,
}

#[derive(Clone, Debug, PartialEq, Eq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct WalkVelocity {
    pub forward_mm_per_s: i32,
    pub lateral_mm_per_s: i32,
    pub yaw_mrad_per_s: i32,
}

#[derive(Clone, Debug, PartialEq, Eq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct ActiveWalk {
    pub forward_mm_per_s: [i32; 2],
    pub lateral_mm_per_s: [i32; 2],
    pub yaw_mrad_per_s: [i32; 2],
    pub adopted: WalkVelocity,
}

impl ActiveWalk {
    pub fn contains(&self, target: &WalkVelocity) -> bool {
        [
            (self.forward_mm_per_s, target.forward_mm_per_s),
            (self.lateral_mm_per_s, target.lateral_mm_per_s),
            (self.yaw_mrad_per_s, target.yaw_mrad_per_s),
        ]
        .into_iter()
        .all(|([min, max], value)| (min..=max).contains(&value))
    }
}

#[derive(Clone, Debug, PartialEq, Eq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct ActiveRun {
    pub skill_id: String,
    pub phase: Option<String>,
    pub walk: Option<ActiveWalk>,
}

#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct BodyObservation {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub position_m: Option<[f64; 3]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub orientation_wxyz: Option<[f64; 4]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub projected_gravity: Option<[f64; 3]>,
}

#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct GimbalLimits {
    pub yaw_deg: [f32; 2],
    pub pitch_deg: [f32; 2],
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub roll_deg: Option<[f32; 2]>,
}

#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct MotorJointCapability {
    pub joint: String,
    pub min_rad: f64,
    pub max_rad: f64,
}

#[derive(Clone, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct ConversationContext {
    pub input: String,
    pub reply: String,
}

#[derive(Clone, Debug, Default, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct HardwareCapabilities {
    #[serde(default)]
    pub emergency_stop: bool,
    #[serde(default)]
    pub motor_jog: bool,
    #[serde(default)]
    pub gimbal: bool,
    /// Server-side robot camera is configured and user sharing is authorized (`camera_snapshot` tool).
    #[serde(default)]
    pub camera: bool,
    /// Camera frame input (robot camera or local browser preview) is authorized by the user.
    #[serde(default)]
    pub camera_input: bool,
    #[serde(default)]
    pub tactile: bool,
    #[serde(default)]
    pub system_status: bool,
    /// Live gimbal limits when queried from Robot Control (replaces hardcoded schema bounds).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gimbal_limits: Option<GimbalLimits>,
    /// Live single-joint control limits when queried from Robot Control.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub motor_joints: Vec<MotorJointCapability>,
}

#[derive(Clone, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct CapabilityContext {
    pub catalog_sha256: Option<String>,
    pub run_request_sha256: Option<String>,
    pub skills: BTreeMap<String, SkillDescription>,
    pub start_available: bool,
    pub run: Option<ActiveRun>,
    pub body: Option<BodyObservation>,
    pub previous: Option<ConversationContext>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub hardware: Option<HardwareCapabilities>,
}

impl CapabilityContext {
    pub fn active_skill(&self, operation: SkillOperation) -> Option<&ActiveRun> {
        let run = self.run.as_ref()?;
        self.skills
            .get(&run.skill_id)?
            .operations
            .contains(&operation)
            .then_some(run)
    }

    pub fn start_choices(&self) -> Vec<&str> {
        if !self.start_available || self.run.is_some() {
            return Vec::new();
        }
        self.skills
            .iter()
            .filter(|(_, skill)| skill.operations.contains(&SkillOperation::Start))
            .map(|(id, _)| id.as_str())
            .collect()
    }
}

#[derive(Clone, Deserialize, Serialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum Motion {
    Start { skill_id: String },
    SetVelocity { target: WalkVelocity },
    Stop,
    Status,
    Cancel,
    EmergencyStop,
    MotorJog { joint: String, position_rad: f64 },
    MotorRelease,
    GimbalPoint { yaw_deg: f32, pitch_deg: f32 },
    GimbalHome,
    GimbalCalibrate,
    CameraSnapshot,
    ReadTactile,
    ReadSystemStatus,
}

impl Motion {
    pub fn is_skill_motion(&self) -> bool {
        matches!(
            self,
            Self::Start { .. }
                | Self::SetVelocity { .. }
                | Self::Stop
                | Self::Status
                | Self::Cancel
        )
    }
}

#[derive(Clone, Deserialize, Serialize)]
#[serde(try_from = "String", into = "String")]
pub struct Ticket(String);

impl Ticket {
    pub fn as_str(&self) -> &str {
        &self.0
    }
}

impl TryFrom<String> for Ticket {
    type Error = &'static str;

    fn try_from(value: String) -> Result<Self, Self::Error> {
        if value.len() == 32
            && value
                .bytes()
                .all(|byte| byte.is_ascii_digit() || (b'a'..=b'f').contains(&byte))
        {
            Ok(Self(value))
        } else {
            Err("Invalid Realtime turn ticket")
        }
    }
}

impl From<Ticket> for String {
    fn from(ticket: Ticket) -> Self {
        ticket.0
    }
}

#[derive(Clone, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct SelectedMotion {
    pub catalog_sha256: Option<String>,
    pub run_request_sha256: Option<String>,
    pub session_id: String,
    pub conversation_id: String,
    pub response_id: String,
    pub item_id: String,
    pub call_id: String,
    pub context_revision: u32,
    pub motion: Motion,
}

pub const TOOL_MESSAGE_LIMIT: usize = 512;
pub const TOOL_LABEL_LIMIT: usize = 128;
pub const TOOL_LIST_LIMIT: usize = 16;

pub fn sanitize_bounded_string(input: &str, max_bytes: usize) -> String {
    let mut out = String::new();
    for ch in input
        .trim()
        .chars()
        .filter(|c| !c.is_control() || *c == '\n' || *c == '\t')
    {
        if out.len() + ch.len_utf8() > max_bytes {
            break;
        }
        out.push(ch);
    }
    out
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum ToolOutcomeStatus {
    Dispatched,
    Adopted,
    Completed,
    Released,
    Pending,
    Rejected,
    Failed,
    Unknown,
    Unavailable,
    Busy,
    EmergencyStopLatched,
    Unauthorized,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum ControlReleaseState {
    NeverHeld,
    ConfirmedReleased,
    ReleaseUnconfirmed,
}

#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct TactileSensorReading {
    pub id: String,
    pub kind: String,
    pub connected: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pressed_mask: Option<u64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pressure_n: Option<f64>,
}

#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct VisionTactileReading {
    pub side: String,
    pub connected: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reference_confirmed: Option<bool>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub state: Option<String>,
}

#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct ThermalZoneReading {
    pub name: String,
    pub temperature_c: f64,
}

#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct PowerReading {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub voltage_v: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub current_a: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub power_w: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub soc_percent: Option<f64>,
}

#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum ToolResultData {
    Skill {
        #[serde(default, skip_serializing_if = "Option::is_none")]
        active_run: Option<ActiveRun>,
    },
    EmergencyStop {
        latched: bool,
        control_release: String,
        motion_release: String,
        finite_tasks_release: String,
    },
    SystemStatus {
        #[serde(default, skip_serializing_if = "Option::is_none")]
        cpu_usage_percent: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        memory_total_bytes: Option<u64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        memory_available_bytes: Option<u64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        disk_available_bytes: Option<u64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        uptime_secs: Option<u64>,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        thermal_zones: Vec<ThermalZoneReading>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        power: Option<PowerReading>,
    },
    Tactile {
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        sensors: Vec<TactileSensorReading>,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        vision: Vec<VisionTactileReading>,
    },
    CameraSnapshot {
        jpeg_bytes: usize,
    },
    Motor {
        #[serde(default, skip_serializing_if = "Option::is_none")]
        joint: Option<String>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        position_rad: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        release_state: Option<ControlReleaseState>,
    },
    Gimbal {
        #[serde(default, skip_serializing_if = "Option::is_none")]
        release_state: Option<ControlReleaseState>,
    },
}

#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct ToolResultPayload {
    pub ok: bool,
    pub status: ToolOutcomeStatus,
    pub message: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub data: Option<ToolResultData>,
}

impl ToolResultPayload {
    pub fn simple(ok: bool, status: ToolOutcomeStatus, message: impl AsRef<str>) -> Self {
        Self {
            ok,
            status,
            message: sanitize_bounded_string(message.as_ref(), TOOL_MESSAGE_LIMIT),
            data: None,
        }
    }

    pub fn with_data(
        ok: bool,
        status: ToolOutcomeStatus,
        message: impl Into<String>,
        data: ToolResultData,
    ) -> Self {
        Self {
            ok,
            status,
            message: message.into(),
            data: Some(data),
        }
        .sanitized()
    }

    pub fn sanitized(mut self) -> Self {
        self.message = sanitize_bounded_string(&self.message, TOOL_MESSAGE_LIMIT);
        if let Some(data) = self.data.take() {
            self.data = Some(match data {
                ToolResultData::Skill { active_run } => ToolResultData::Skill {
                    active_run: active_run.map(|mut run| {
                        run.skill_id = sanitize_bounded_string(&run.skill_id, TOOL_LABEL_LIMIT);
                        run.phase = run
                            .phase
                            .map(|p| sanitize_bounded_string(&p, TOOL_LABEL_LIMIT));
                        run
                    }),
                },
                ToolResultData::EmergencyStop {
                    latched,
                    control_release,
                    motion_release,
                    finite_tasks_release,
                } => ToolResultData::EmergencyStop {
                    latched,
                    control_release: sanitize_bounded_string(&control_release, TOOL_LABEL_LIMIT),
                    motion_release: sanitize_bounded_string(&motion_release, TOOL_LABEL_LIMIT),
                    finite_tasks_release: sanitize_bounded_string(
                        &finite_tasks_release,
                        TOOL_LABEL_LIMIT,
                    ),
                },
                ToolResultData::SystemStatus {
                    cpu_usage_percent,
                    memory_total_bytes,
                    memory_available_bytes,
                    disk_available_bytes,
                    uptime_secs,
                    thermal_zones,
                    power,
                } => ToolResultData::SystemStatus {
                    cpu_usage_percent: cpu_usage_percent.filter(|v| v.is_finite()),
                    memory_total_bytes,
                    memory_available_bytes,
                    disk_available_bytes,
                    uptime_secs,
                    thermal_zones: thermal_zones
                        .into_iter()
                        .filter(|z| z.temperature_c.is_finite())
                        .take(TOOL_LIST_LIMIT)
                        .map(|z| ThermalZoneReading {
                            name: sanitize_bounded_string(&z.name, TOOL_LABEL_LIMIT),
                            temperature_c: z.temperature_c,
                        })
                        .collect(),
                    power: power.map(|p| PowerReading {
                        voltage_v: p.voltage_v.filter(|v| v.is_finite()),
                        current_a: p.current_a.filter(|v| v.is_finite()),
                        power_w: p.power_w.filter(|v| v.is_finite()),
                        soc_percent: p.soc_percent.filter(|v| v.is_finite()),
                    }),
                },
                ToolResultData::Tactile { sensors, vision } => ToolResultData::Tactile {
                    sensors: sensors
                        .into_iter()
                        .take(TOOL_LIST_LIMIT)
                        .map(|s| TactileSensorReading {
                            id: sanitize_bounded_string(&s.id, TOOL_LABEL_LIMIT),
                            kind: sanitize_bounded_string(&s.kind, TOOL_LABEL_LIMIT),
                            connected: s.connected,
                            pressed_mask: s.pressed_mask,
                            pressure_n: s.pressure_n.filter(|v| v.is_finite()),
                        })
                        .collect(),
                    vision: vision
                        .into_iter()
                        .take(TOOL_LIST_LIMIT)
                        .map(|v| VisionTactileReading {
                            side: sanitize_bounded_string(&v.side, TOOL_LABEL_LIMIT),
                            connected: v.connected,
                            reference_confirmed: v.reference_confirmed,
                            state: v
                                .state
                                .map(|st| sanitize_bounded_string(&st, TOOL_LABEL_LIMIT)),
                        })
                        .collect(),
                },
                ToolResultData::CameraSnapshot { jpeg_bytes } => {
                    ToolResultData::CameraSnapshot { jpeg_bytes }
                }
                ToolResultData::Motor {
                    joint,
                    position_rad,
                    release_state,
                } => ToolResultData::Motor {
                    joint: joint.map(|j| sanitize_bounded_string(&j, TOOL_LABEL_LIMIT)),
                    position_rad: position_rad.filter(|v| v.is_finite()),
                    release_state,
                },
                ToolResultData::Gimbal { release_state } => {
                    ToolResultData::Gimbal { release_state }
                }
            });
        }
        self
    }
}

#[derive(Deserialize, Serialize)]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum StreamClientFrame {
    Open {
        context: Box<CapabilityContext>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        voice: Option<String>,
        #[serde(default)]
        camera_gen: u64,
    },
    UpdateContext {
        #[serde(default)]
        revision: u32,
        context: Box<CapabilityContext>,
        #[serde(default)]
        camera_gen: u64,
    },
    TextTurn {
        text: String,
    },
    Image {
        jpeg: Option<String>,
        #[serde(default)]
        camera_gen: u64,
    },
    Snapshot {
        call_id: String,
        jpeg: String,
        #[serde(default)]
        camera_gen: u64,
    },
    ToolResult {
        call_id: String,
        result: ToolResultPayload,
    },
    Close,
}

#[derive(Deserialize, Serialize)]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum StreamServerEvent {
    Ready {
        session_id: String,
        model: String,
        voice: String,
    },
    SpeechStarted,
    SpeechStopped,
    InputTranscript {
        text: String,
    },
    AssistantTextDelta {
        delta: String,
    },
    AssistantTextDone {
        text: String,
    },
    ToolCall {
        call_id: String,
        name: String,
        motion: Motion,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        turn: Option<Ticket>,
        #[serde(default)]
        context_revision: u32,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        selection: Option<Box<SelectedMotion>>,
    },
    SnapshotAck {
        call_id: String,
        status: ToolOutcomeStatus,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        reason: Option<String>,
    },
    ToolResult {
        call_id: String,
        name: String,
        result: ToolResultPayload,
    },
    TurnDone,
    Error {
        message: String,
    },
}

/// Encode the 5-byte `ONBRTS02` frame header `[kind: u8][len: u32 big-endian]`
/// if `payload_len` is within `STREAM_MAX_FRAME_BYTES`.
pub fn encode_stream_header(kind: u8, payload_len: usize) -> Option<[u8; 5]> {
    if payload_len > STREAM_MAX_FRAME_BYTES {
        return None;
    }
    let mut header = [0u8; 5];
    header[0] = kind;
    header[1..5].copy_from_slice(&(payload_len as u32).to_be_bytes());
    Some(header)
}

/// Persistent, cancellation-safe incremental decoder for length-prefixed `ONBRTS02` frames:
/// `[kind: u8][len: u32 big-endian][payload: len bytes]`.
///
/// Feed chunks from single-shot `AsyncReadExt::read` calls (which are cancellation-safe under
/// `tokio::select!`) so concurrent full-duplex activity never drops mid-frame progress.
#[derive(Default)]
pub struct StreamFrameDecoder {
    buf: Vec<u8>,
}

impl StreamFrameDecoder {
    pub fn new() -> Self {
        Self {
            buf: Vec::with_capacity(4096),
        }
    }

    pub fn push(&mut self, bytes: &[u8]) {
        self.buf.extend_from_slice(bytes);
    }

    /// Pop the next complete `(kind, payload)` frame if available, returning `Err` if a frame
    /// header violates [`STREAM_MAX_FRAME_BYTES`].
    pub fn next_frame(&mut self) -> Result<Option<(u8, Vec<u8>)>, &'static str> {
        if self.buf.len() < 5 {
            return Ok(None);
        }
        let kind = self.buf[0];
        let len = u32::from_be_bytes([self.buf[1], self.buf[2], self.buf[3], self.buf[4]]) as usize;
        if len > STREAM_MAX_FRAME_BYTES {
            return Err("Realtime stream frame exceeds limit");
        }
        let total = 5usize
            .checked_add(len)
            .ok_or("Realtime stream frame length overflow")?;
        if self.buf.len() < total {
            return Ok(None);
        }
        let payload = self.buf[5..total].to_vec();
        self.buf.drain(..total);
        Ok(Some((kind, payload)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stream_frame_decoder_preserves_boundaries_across_arbitrary_splits() {
        let mut wire = Vec::new();
        for (kind, body) in [
            (FRAME_CLIENT_JSON, b"{\"type\":\"close\"}".as_slice()),
            (FRAME_CLIENT_PCM16, &[1u8, 2, 3, 4, 5, 6][..]),
            (FRAME_SERVER_JSON, b"{}".as_slice()),
        ] {
            wire.push(kind);
            wire.extend_from_slice(&(body.len() as u32).to_be_bytes());
            wire.extend_from_slice(body);
        }
        let mut decoder = StreamFrameDecoder::new();
        let mut frames = Vec::new();
        // Feed 1 byte at a time to simulate mid-header and mid-payload splits.
        for byte in &wire {
            decoder.push(&[*byte]);
            while let Some(frame) = decoder.next_frame().unwrap() {
                frames.push(frame);
            }
        }
        assert_eq!(frames.len(), 3);
        assert_eq!(
            frames[0],
            (FRAME_CLIENT_JSON, b"{\"type\":\"close\"}".to_vec())
        );
        assert_eq!(frames[1], (FRAME_CLIENT_PCM16, vec![1, 2, 3, 4, 5, 6]));
        assert_eq!(frames[2], (FRAME_SERVER_JSON, b"{}".to_vec()));

        // Oversized frame header is rejected immediately without waiting for payload bytes.
        let mut bad = StreamFrameDecoder::new();
        bad.push(&[FRAME_CLIENT_JSON]);
        bad.push(&((STREAM_MAX_FRAME_BYTES as u32) + 1).to_be_bytes());
        assert!(bad.next_frame().is_err());
    }

    #[test]
    fn protocol_version_matches_stream_header() {
        assert_eq!(VERSION, "ONBRTS02");
        assert_eq!(VERSION.as_bytes(), STREAM_VERSION);
        assert_ne!(STREAM_VERSION, b"ONBRTS01");
    }

    #[test]
    fn typed_tool_result_sanitizes_control_chars_and_bounds_sizes() {
        let noisy = format!("{}\u{0007}{}", "a".repeat(500), "\u{2603}".repeat(100));
        let payload = ToolResultPayload::with_data(
            true,
            ToolOutcomeStatus::Completed,
            noisy,
            ToolResultData::Tactile {
                sensors: (0..24)
                    .map(|i| TactileSensorReading {
                        id: format!("sensor-{i}"),
                        kind: "pressure".into(),
                        connected: true,
                        pressed_mask: None,
                        pressure_n: Some(1.25),
                    })
                    .collect(),
                vision: Vec::new(),
            },
        );
        assert!(payload.message.len() <= TOOL_MESSAGE_LIMIT);
        assert!(!payload.message.contains('\u{0007}'));
        if let Some(ToolResultData::Tactile { sensors, .. }) = payload.data {
            assert_eq!(sensors.len(), TOOL_LIST_LIMIT);
        } else {
            panic!("expected Tactile data");
        }
    }
}
