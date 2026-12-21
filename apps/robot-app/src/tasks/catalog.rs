// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! In-process SSOT skill interface projection, deadman lease policy,
//! and voice catalog & skill transition graph projection.

use std::ops::Deref;

use onboard_skill_sdk::{
    ChannelDynamics, ExecutionModel, RuntimeSkillBundle, RuntimeSkillCatalog, SkillInterfaceSpec,
    StopBehaviorKind,
};

use crate::safety::authority::DEFAULT_CONTINUOUS_DEADMAN_TTL_MS;

/// Single authoritative deadman lease applicability policy shared by capability projection,
/// Agent UDS `start_skill`, and Realtime Voice `skill_start`.
///
/// A deadman lease applies iff the skill is NOT a `FiniteProgram`, its `stop_behavior` permits
/// graceful stop, and it declares interactive input channels (`supports_set_input`).
pub const fn requires_deadman_lease(
    execution_model: ExecutionModel,
    stop_behavior: StopBehaviorKind,
    supports_set_input: bool,
) -> bool {
    !matches!(execution_model, ExecutionModel::FiniteProgram)
        && stop_behavior.permits_stop()
        && supports_set_input
}

/// Returns the default continuous deadman TTL when [`requires_deadman_lease`] holds.
pub const fn default_deadman_ttl_ms(
    execution_model: ExecutionModel,
    stop_behavior: StopBehaviorKind,
    supports_set_input: bool,
) -> Option<u32> {
    if requires_deadman_lease(execution_model, stop_behavior, supports_set_input) {
        Some(DEFAULT_CONTINUOUS_DEADMAN_TTL_MS)
    } else {
        None
    }
}

/// Single read-only channel projection extracted once from `SkillInterfaceSpec` preserving
/// `origin_ticks`, `dynamics`, `reference_frame`, UI step ticks, and optional hotkeys.
#[derive(Clone, Debug, Default, Eq, PartialEq)]
pub struct SkillChannelSummary {
    pub id: String,
    pub label: String,
    pub unit: String,
    pub dynamics: ChannelDynamics,
    pub reference_frame: String,
    pub scale_exp: i32,
    pub min_ticks: i64,
    pub max_ticks: i64,
    pub origin_ticks: i64,
    pub default_ticks: i64,
    pub step_ticks: i64,
    pub ui_step_ticks: i64,
    pub hotkey_inc: Option<String>,
    pub hotkey_dec: Option<String>,
}

/// Single read-only skill interface projection shared by HTTP catalog, Agent capabilities,
/// Agent/Voice skill start, and Realtime Voice schemas.
#[derive(Clone, Debug, Default, Eq, PartialEq)]
pub struct SkillInterfaceSummary {
    pub execution_model: ExecutionModel,
    pub stop_behavior: StopBehaviorKind,
    pub arm_safety_reflex: bool,
    pub supports_set_input: bool,
    pub requires_deadman_lease: bool,
    pub channels: Vec<SkillChannelSummary>,
}

impl SkillInterfaceSummary {
    pub fn from_spec(iface: &SkillInterfaceSpec) -> Self {
        let execution_model =
            ExecutionModel::try_from(iface.execution_model).unwrap_or(ExecutionModel::Unspecified);
        let stop_behavior = StopBehaviorKind::try_from(iface.stop_behavior)
            .unwrap_or(StopBehaviorKind::Unspecified);
        let supports_set_input = iface.supports_set_input();
        let requires_deadman_lease =
            requires_deadman_lease(execution_model, stop_behavior, supports_set_input);
        let channels = iface
            .channels
            .iter()
            .map(|ch| {
                let label = ch
                    .ui_hint
                    .as_ref()
                    .map(|h| h.label.as_str())
                    .filter(|l| !l.trim().is_empty())
                    .unwrap_or(&ch.id)
                    .to_owned();
                let ui_step_ticks = ch
                    .ui_hint
                    .as_ref()
                    .and_then(|h| h.ui_step_ticks)
                    .filter(|&v| v > 0)
                    .unwrap_or(ch.step_ticks.max(1));
                let hotkey_inc = ch
                    .ui_hint
                    .as_ref()
                    .and_then(|h| h.hotkey_inc.as_deref())
                    .map(str::trim)
                    .filter(|s| !s.is_empty())
                    .map(str::to_owned);
                let hotkey_dec = ch
                    .ui_hint
                    .as_ref()
                    .and_then(|h| h.hotkey_dec.as_deref())
                    .map(str::trim)
                    .filter(|s| !s.is_empty())
                    .map(str::to_owned);
                let dynamics =
                    ChannelDynamics::try_from(ch.dynamics).unwrap_or(ChannelDynamics::Unspecified);
                SkillChannelSummary {
                    id: ch.id.clone(),
                    label,
                    unit: ch.unit.clone(),
                    dynamics,
                    reference_frame: ch.reference_frame.clone(),
                    scale_exp: ch.scale_exp,
                    min_ticks: ch.min_ticks,
                    max_ticks: ch.max_ticks,
                    origin_ticks: ch.origin_ticks,
                    default_ticks: ch.default_ticks,
                    step_ticks: ch.step_ticks,
                    ui_step_ticks,
                    hotkey_inc,
                    hotkey_dec,
                }
            })
            .collect();
        Self {
            execution_model,
            stop_behavior,
            arm_safety_reflex: iface.arm_safety_reflex,
            supports_set_input,
            requires_deadman_lease,
            channels,
        }
    }

    pub fn from_bundle(bundle: &RuntimeSkillBundle) -> Option<Self> {
        bundle
            .entry
            .contract
            .as_ref()
            .and_then(|c| c.interface.as_ref())
            .map(Self::from_spec)
    }

    pub const fn permits_stop(&self) -> bool {
        self.stop_behavior.permits_stop()
    }

    pub const fn requires_deadman_lease(&self) -> bool {
        requires_deadman_lease(
            self.execution_model,
            self.stop_behavior,
            self.supports_set_input,
        )
    }

    pub const fn deadman_ttl_ms(&self) -> Option<u32> {
        default_deadman_ttl_ms(
            self.execution_model,
            self.stop_behavior,
            self.supports_set_input,
        )
    }

    /// Returns true iff automated Agent/Voice callers are allowed to start this execution model.
    pub const fn automated_start_allowed(&self) -> bool {
        matches!(
            self.execution_model,
            ExecutionModel::ContinuousInteractive | ExecutionModel::FiniteProgram
        )
    }
}

/// Summary of one `voice_visible` skill exposed to Realtime Voice tool schemas and
/// the dynamic SSOT Skill Transition Graph, embedding [`SkillInterfaceSummary`]
/// directly without duplicating interface fields or channel types.
#[derive(Clone, Debug, Default, Eq, PartialEq)]
pub struct VoiceSkillSummary {
    pub skill_id: String,
    pub display_name: String,
    pub description: String,
    pub entry_pose: Option<String>,
    pub receiver_skill_id: Option<String>,
    pub interface: SkillInterfaceSummary,
}

impl Deref for VoiceSkillSummary {
    type Target = SkillInterfaceSummary;

    fn deref(&self) -> &Self::Target {
        &self.interface
    }
}

/// Snapshot of voice-visible skills and their catalog generation.
#[derive(Clone, Debug, Default, Eq, PartialEq)]
pub struct VoiceCatalogSnapshot {
    pub catalog_generation: u64,
    pub skills: Vec<VoiceSkillSummary>,
}

/// Projects all `voice_visible` skills and their transition graph from `catalog`.
pub fn discover_voice_catalog_from(catalog: &RuntimeSkillCatalog) -> VoiceCatalogSnapshot {
    let skills = catalog
        .skills()
        .values()
        .filter(|b| b.entry.metadata.as_ref().is_some_and(|m| m.voice_visible))
        .map(|b| {
            let meta = b.entry.metadata.as_ref();
            let interface = SkillInterfaceSummary::from_bundle(b).unwrap_or_default();
            let policy = b.entry.policy.as_ref();
            let entry_pose = policy
                .and_then(|p| p.entry_pose.as_ref())
                .map(|ep| ep.pose_id.trim())
                .filter(|s| !s.is_empty())
                .map(str::to_owned);
            let receiver_skill_id = policy
                .and_then(|p| p.receiver_skill_id.as_deref())
                .map(str::trim)
                .filter(|s| !s.is_empty())
                .map(str::to_owned);
            VoiceSkillSummary {
                skill_id: b.skill_id().to_owned(),
                display_name: meta
                    .map(|m| m.display_name.clone())
                    .unwrap_or_else(|| b.skill_id().to_owned()),
                description: meta.map(|m| m.description.clone()).unwrap_or_default(),
                entry_pose,
                receiver_skill_id,
                interface,
            }
        })
        .collect();
    VoiceCatalogSnapshot {
        catalog_generation: catalog.catalog_generation(),
        skills,
    }
}
