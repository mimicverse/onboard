// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Declarative skill `simulation_test` schema parsing, capability matching, and channel sampling
//! (`#[cfg(feature = "simulation")]` ONLY, delegated to `onboard-sim-scenario`).

use onboard_skill_sdk::RuntimeSkillCatalog;

pub use onboard_sim_scenario::SimTestStatus;
pub(crate) use onboard_sim_scenario::{
    Rng64, SceneTestCatalog, SimTestSpec, parse_scene_test_catalog, pick_scenario,
    sample_channel_ticks,
};

/// Enriches parsed scene capabilities with exact contract `step_ticks` from the loaded runtime
/// skill catalog whenever scene JSON omits per-channel `step_ticks`.
pub(crate) fn enrich_capabilities_from_catalog(
    scene_cat: &mut SceneTestCatalog,
    catalog: &RuntimeSkillCatalog,
) {
    for cap in &mut scene_cat.capabilities {
        let Some(bundle) = catalog.get(&cap.skill_id) else {
            continue;
        };
        let Some(iface) = bundle
            .entry
            .contract
            .as_ref()
            .and_then(|c| c.interface.as_ref())
        else {
            continue;
        };
        for ch in &mut cap.channels {
            if let Some(spec_ch) = iface.channels.iter().find(|c| c.id == ch.id)
                && spec_ch.step_ticks > 0
            {
                ch.step_ticks = spec_ch.step_ticks;
            }
        }
    }
}
