// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Layer 2 motion domain: frozen first-ingress intents, single authoritative state projection,
//! and single monotonic Core telemetry sampler.

use anyhow::Result;
use onboard_hardware_sdk::release::ActiveRelease;
use onboard_robot_control_sdk::{MotionSnapshot, ResourceMask, StartIntent};

pub mod encoder_diag;
pub mod gimbal_obs;
pub mod projection;
pub mod sampler;

pub use encoder_diag::{JointEncoderDiag, JointPositionStatus};

pub use projection::{
    AxisObservation, AxisQuality, DomainTelemetryFacts, ProjectedGimbalCommands,
    ProjectedSafetyGate, ProjectedTelemetry, compute_imu_tilt_deg, compute_staleness,
    compute_staleness_with_period, effective_control_period_ns, gimbal_axis_modes,
    gimbal_axis_observations, gimbal_feedback_from_snapshot, gimbal_state_quality,
    project_body_state, project_body_state_with_period, project_domain_facts,
    project_gimbal_commands, project_host_health_honest, project_imu, project_live_state_summary,
    project_live_state_summary_with_period, project_pressure, project_safety_gate,
    project_safety_gate_with_freshness, project_touch, resolve_gimbal_axis_rad, round_deg_1dp,
    serialize_enum_snake_case, stale_threshold_ns, stale_threshold_ns_for_period,
};
pub use sampler::{
    ReleaseResolveError, ReleaseSource, ResolvedRelease, SseBroadcastHub, TelemetrySampler,
    UI_TELEMETRY_MAX_HZ,
};

/// Freezes a `ResourceMask::BODY` [`StartIntent`] synchronously at first trusted ingress
/// before submitting to `robot-core`.
pub fn freeze_body_start_intent(
    snapshot: &MotionSnapshot,
    release: &ActiveRelease,
) -> Result<StartIntent> {
    let intent = StartIntent {
        expected_boot_id: snapshot.boot_id,
        expected_generation: snapshot.generation,
        scope: ResourceMask::BODY,
        platform_digest: release.platform_digest,
        approval_digest: release.approval_digest,
        catalog_generation: release.catalog_generation,
    };
    intent
        .validate_structural()
        .map_err(|e| anyhow::anyhow!("StartIntent validation failed: {e}"))?;
    Ok(intent)
}
