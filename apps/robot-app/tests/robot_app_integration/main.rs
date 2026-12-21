// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Integration & counterexample tests for `robot-app` (`v0.6.0`).

mod agent_v31_and_r3_voice;
mod agent_v40_and_r5_closure;
mod auth_routes;
mod harness;
mod media_recorder;
mod motion_skills;
mod round3_safety_and_media;
mod round4_agent_closure;
mod round4_runtime_safety;
mod round5_wave3a_closures;
mod safety_estop;
#[cfg(feature = "simulation")]
mod simulation;
mod voice_relay;
mod voice_v060_matrix;
mod voice_v060_tools_matrix;
