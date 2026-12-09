// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use std::{collections::BTreeMap, num::NonZeroU32};

use serde::{Deserialize, Serialize};

pub const VERSION: &str = include_str!("../protocol-version");
const _: () = assert!(VERSION.len() == 8);
pub const FRAME_LIMIT: usize = 16 * 1024;
pub const IMAGE_LIMIT: usize = 256 * 1024;
pub const IMAGE_FRAME_LIMIT: usize = IMAGE_LIMIT + 1024;
pub const SKILL_NAME_LIMIT: usize = 128;
pub const TURN_SKILL_LIMIT: usize = 32;
pub const TOOL: &str = "select_configured_skill";
pub const SET_VELOCITY: &str = "set_walk_velocity";
pub const STOP_WALK: &str = "stop_walk";
pub const READ_STATUS: &str = "read_skill_status";
pub const CANCEL_SKILL: &str = "cancel_skill";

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

#[derive(Clone, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct WalkVelocity {
    pub forward_mm_per_s: i32,
    pub lateral_mm_per_s: i32,
    pub yaw_mrad_per_s: i32,
}

#[derive(Clone, Deserialize, Serialize)]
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

#[derive(Clone, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct ActiveRun {
    pub skill_id: String,
    pub phase: Option<String>,
    pub walk: Option<ActiveWalk>,
}

#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct BodyObservation {
    pub position_m: [f64; 3],
    pub orientation_wxyz: [f64; 4],
    pub projected_gravity: Option<[f64; 3]>,
}

#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct ConversationContext {
    pub input: String,
    pub reply: String,
}

#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct CapabilityContext {
    pub catalog_sha256: Option<String>,
    pub run_request_sha256: Option<String>,
    pub skills: BTreeMap<String, SkillDescription>,
    pub start_available: bool,
    pub run: Option<ActiveRun>,
    pub body: Option<BodyObservation>,
    pub previous: Option<ConversationContext>,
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

#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Resolve {
    pub turn: Ticket,
}

#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Resolution {
    pub turn: Ticket,
    pub selection: Option<SelectedMotion>,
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

#[derive(Deserialize, Serialize)]
#[serde(tag = "operation", rename_all = "snake_case", deny_unknown_fields)]
pub enum Browser {
    Audio { turn: Ticket, pcm: String },
    Status { turn: Ticket },
    Cancel { turn: Ticket },
}

#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Image {
    pub turn: Ticket,
    pub sequence: NonZeroU32,
    pub jpeg: Option<String>,
}

#[derive(Deserialize, Serialize)]
#[serde(tag = "operation", rename_all = "snake_case", deny_unknown_fields)]
pub enum Command {
    Open {
        context: Box<CapabilityContext>,
    },
    Update {
        turn: Ticket,
        revision: NonZeroU32,
        context: Box<CapabilityContext>,
    },
    Retired {
        turn: Ticket,
    },
    Browser {
        request: Browser,
    },
    Image {
        request: Image,
    },
}

impl Command {
    pub fn request_limit(&self) -> usize {
        if matches!(
            self,
            Self::Image {
                request: Image { jpeg: Some(_), .. }
            }
        ) {
            IMAGE_FRAME_LIMIT
        } else {
            FRAME_LIMIT
        }
    }
}
