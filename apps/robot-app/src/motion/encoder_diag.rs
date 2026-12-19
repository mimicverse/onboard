// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Pure leaf projection of single-turn body-joint encoder wrap diagnostics.
//! Distinguishes bus-reachable encoder wrap from UART comm loss without fabricating a position.

use onboard_robot_control_sdk::{MAX_BODY_JOINTS, MotionSnapshot};
use serde::Serialize;
use serde_json::{Map, Value, json};

use crate::ports::RobotTopology;

/// Honest per-joint position availability state derived from `MotionSnapshot` masks.
#[derive(Clone, Copy, Debug, Eq, PartialEq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum JointPositionStatus {
    Stale,
    Valid,
    EncoderWrap,
    CommLoss,
}

impl JointPositionStatus {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Stale => "stale",
            Self::Valid => "valid",
            Self::EncoderWrap => "encoder_wrap",
            Self::CommLoss => "comm_loss",
        }
    }

    pub fn classify(s: &MotionSnapshot, i: usize, stale: bool) -> Self {
        if stale {
            Self::Stale
        } else if i >= MAX_BODY_JOINTS {
            Self::CommLoss
        } else if (s.joint_valid_mask & (1u32 << i)) != 0 && s.joint_position_rad[i].is_finite() {
            Self::Valid
        } else if (s.joint_position_invalid_mask & (1u32 << i)) != 0 {
            Self::EncoderWrap
        } else {
            Self::CommLoss
        }
    }

    pub fn operator_status(self, raw: Option<u16>) -> String {
        let w = raw.unwrap_or(0);
        match self {
            Self::Stale => "Telemetry stale".into(),
            Self::Valid => "Valid".into(),
            Self::CommLoss => "Offline (UART communication loss)".into(),
            Self::EncoderWrap => {
                format!("Encoder wrap (raw {w} / 0x{w:04X}) — bus online, position invalid")
            }
        }
    }

    pub fn missing_reason(self, name: &str, raw: u16) -> String {
        match self {
            Self::EncoderWrap => format!("{name} encoder wrap (raw {raw})"),
            _ => format!("{name} offline"),
        }
    }

    pub fn attach_json(self, m: &mut Map<String, Value>, s: &MotionSnapshot, i: usize) -> Self {
        let wrapped = self == Self::EncoderWrap;
        m.insert("position_invalid".into(), json!(wrapped));
        m.insert("position_status".into(), json!(self.as_str()));
        if wrapped {
            let raw = s.joint_raw_position_word[i];
            m.insert("raw_position_word".into(), json!(raw));
            m.insert(
                "encoder_status".into(),
                json!(self.operator_status(Some(raw))),
            );
        }
        self
    }
}

/// Structured honest per-joint encoder diagnostic for one body joint index.
#[derive(Clone, Debug, Eq, PartialEq, Serialize)]
pub struct JointEncoderDiag {
    pub index: usize,
    pub name: String,
    pub status: JointPositionStatus,
    pub position_invalid: bool,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub raw_position_word: Option<u16>,
    pub operator_status: String,
}

impl JointEncoderDiag {
    /// Projects one body joint, distinguishing encoder wrap from UART comm loss.
    pub fn from_snapshot(t: &RobotTopology, s: &MotionSnapshot, i: usize, stale: bool) -> Self {
        let status = JointPositionStatus::classify(s, i, stale);
        let position_invalid = status == JointPositionStatus::EncoderWrap;
        let raw_position_word = position_invalid.then(|| s.joint_raw_position_word[i]);
        Self {
            index: i,
            name: t.body_joint_name(i),
            status,
            position_invalid,
            raw_position_word,
            operator_status: status.operator_status(raw_position_word),
        }
    }

    /// Collects all body joints currently reporting an out-of-range encoder wrap.
    pub fn collect_wrapped(t: &RobotTopology, s: &MotionSnapshot, stale: bool) -> Vec<Self> {
        use JointPositionStatus as S;
        (0..t.body_joint_names.len().min(MAX_BODY_JOINTS))
            .filter(|&i| !stale && S::classify(s, i, false) == S::EncoderWrap)
            .map(|i| Self::from_snapshot(t, s, i, false))
            .collect()
    }
}
