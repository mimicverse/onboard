// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Layer-3 typed body-launch & compensating-release outcome types shared across
//! `tasks::exec`, `tasks::stop`, `tasks::direct`, `tasks::skill_start`, HTTP, Agent, and Voice.

use onboard_robot_control_sdk::ControlErrorCode;
use serde_json::{Value, json};

use crate::http_common::control_error_code_str;

/// Honest outcome of a compensating targeted `Release` after a superseded body launch (P1-23).
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum CompensatedReleaseOutcome {
    Accepted {
        generation: u64,
        stop_confirmed: bool,
    },
    Rejected {
        code: ControlErrorCode,
        message: String,
    },
    Indeterminate(String),
    TransportError(String),
}

impl CompensatedReleaseOutcome {
    pub const fn is_accepted(&self) -> bool {
        matches!(self, Self::Accepted { .. })
    }

    pub const fn is_unknown(&self) -> bool {
        matches!(self, Self::Indeterminate(_) | Self::TransportError(_))
    }

    pub const fn status_str(&self) -> &'static str {
        match self {
            Self::Accepted {
                stop_confirmed: true,
                ..
            } => "confirmed_stopped",
            Self::Accepted {
                stop_confirmed: false,
                ..
            } => "accepted_stopping",
            Self::Rejected { .. } => "rejected",
            Self::Indeterminate(_) => "indeterminate",
            Self::TransportError(_) => "transport_error",
        }
    }

    pub fn error_message(&self) -> Option<String> {
        match self {
            Self::Accepted { .. } => None,
            Self::Rejected { code, message } => {
                let slug = control_error_code_str(*code);
                if message.trim().is_empty() {
                    Some(slug.to_owned())
                } else {
                    Some(format!("{slug}: {message}"))
                }
            }
            Self::Indeterminate(msg) | Self::TransportError(msg) => Some(msg.clone()),
        }
    }
}

/// Outcome of post-acceptance CAS launch arming with targeted `Release` compensation.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum BodyMotionArmOutcome {
    Armed {
        generation: u64,
    },
    SupersededAfterAccept {
        generation: u64,
        compensation: CompensatedReleaseOutcome,
    },
}

/// Explicit typed skill start outcome replacing overloaded JSON + authority-epoch heuristics.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct SkillStartOutcome {
    pub skill_id: String,
    pub boot_id: u128,
    pub generation: u64,
    pub superseded_after_accept: bool,
    pub compensated_release_sent: bool,
    pub compensation: Option<CompensatedReleaseOutcome>,
    pub scene_warning: Option<String>,
}

impl SkillStartOutcome {
    pub fn to_json(&self) -> Value {
        let mut obj = json!({
            "ok": !self.superseded_after_accept,
            "skill_id": self.skill_id,
            "generation": self.generation,
        });
        if let Some(map) = obj.as_object_mut() {
            if self.superseded_after_accept {
                map.insert("superseded_after_accept".into(), json!(true));
                map.insert(
                    "compensated_release_sent".into(),
                    json!(self.compensated_release_sent),
                );
                if let Some(comp) = self.compensation.as_ref() {
                    map.insert("compensation_status".into(), json!(comp.status_str()));
                    if let Some(err) = comp.error_message() {
                        map.insert("compensation_error".into(), json!(err));
                    }
                }
            }
            if let Some(warn) = self.scene_warning.as_ref() {
                map.insert("scene_warning".into(), json!(warn));
            }
        }
        obj
    }
}
