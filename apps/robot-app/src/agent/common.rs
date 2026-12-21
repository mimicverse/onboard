// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Acyclic leaf helpers shared by `agent::actions` and `agent::server`:
//! - Honest live robot state projection (honoring both `body_stale` and `gimbal_stale`).
//! - Zero-wait local E-Stop latch helper invoked immediately BEFORE awaiting optional HTTP bodies.

use std::sync::Arc;

use http::{Response, StatusCode};
use onboard_hardware_sdk::{clock::monotonic_ns, hal_rt::ESTOP_REASON_OPERATOR};
use onboard_robot_control_sdk::MotionSnapshot;
use serde_json::{Value, json};

use crate::{
    http_common::{AppBody, json_response},
    motion::{AxisQuality, JointPositionStatus, ProjectedTelemetry},
    safety::estop::PendingAsyncTrip,
    tasks::EmergencyStopOrigin,
};

use super::hub::AgentServerDeps;

/// Result of the immediate local E-Stop latch prior to any HTTP body read.
pub struct LatchedAgentEstop {
    pub pending: PendingAsyncTrip,
    pub trip_id: u64,
    pub control_epoch: u64,
    pub requested_ns: u64,
    pub latched_ns: u64,
}

/// Immediately latches local E-Stop, spawns Core E-Stop backup, revokes active control epochs,
/// and returns in `<1 ms` without awaiting body or HAL I/O.
pub fn latch_agent_estop_now(ctx: &Arc<AgentServerDeps>) -> LatchedAgentEstop {
    let requested_ns = monotonic_ns();
    let trip = ctx
        .tasks
        .begin_emergency_stop(ESTOP_REASON_OPERATOR, EmergencyStopOrigin::AgentUds);
    let latched_ns = monotonic_ns();
    LatchedAgentEstop {
        pending: trip.pending,
        trip_id: trip.trip_id,
        control_epoch: trip.control_epoch,
        requested_ns,
        latched_ns,
    }
}

/// Completes the async HAL confirmation publisher and formats the immediate E-Stop HTTP response.
pub fn finalize_agent_estop_response(
    ctx: Arc<AgentServerDeps>,
    latched: LatchedAgentEstop,
    reason: String,
) -> Response<AppBody> {
    let LatchedAgentEstop {
        pending,
        trip_id,
        control_epoch,
        requested_ns,
        latched_ns,
    } = latched;
    tokio::spawn(async move {
        let receipt = pending.wait().await;
        ctx.agent_hub.push_estop_confirmed(json!({
            "trip_id": receipt.trip_id,
            "estop_epoch": receipt.estop_epoch,
            "dispatched": receipt.dispatched,
            "hal_confirmed": receipt.hal_confirmed,
            "confirmation_unknown": receipt.confirmation_unknown,
            "latch_latency_ns": receipt.latch_latency_ns,
            "dispatch_latency_ns": receipt.dispatch_latency_ns,
            "confirm_latency_ns": receipt.confirm_latency_ns,
            "reason": reason,
        }));
    });
    json_response(
        StatusCode::OK,
        &json!({
            "ok": true,
            "status": "admitted",
            "trip_id": trip_id,
            "control_epoch": control_epoch,
            "latched_locally": true,
            "requested_ns": requested_ns,
            "latched_ns": latched_ns,
        }),
    )
}

/// Builds the frozen live robot state JSON shared by `GET /agent/state` and `POST /agent/actions`,
/// projecting honest freshness (`body_stale`, `gimbal_stale`) via [`ProjectedTelemetry`].
pub fn build_live_state_json(ctx: &AgentServerDeps, snap_opt: Option<&MotionSnapshot>) -> Value {
    let auth = ctx.authority.status();
    let media = ctx.media.as_ref();
    let streams = media.streams();
    let policy = media.policy_status();
    let caps = media.cached_capabilities_nonblocking(ctx.resolved_platform_digest());
    let gate = ctx.estop.motion_gate();
    let local_estop_latched = ctx.estop.is_latched_locally();
    let topology = ctx.topology.as_ref();
    let platform_period_ns = ctx
        .sampler
        .cached_platform_info()
        .map(|p| p.control_period_ns);
    let health_raw = media.latest_health_cached();
    let proj = ProjectedTelemetry::project(
        topology,
        platform_period_ns,
        snap_opt,
        health_raw.as_ref(),
        local_estop_latched,
        gate,
        monotonic_ns(),
    )
    .with_read_only(ctx.read_only);
    let facts = proj.facts;
    let host_health = proj.host_health.unwrap_or(Value::Null);

    let vision_allowed = streams.ai_vision_allowed();
    let vision = json!({
        "ai_vision_allowed": vision_allowed,
        "ai_vision_gen": streams.ai_vision_gen,
        "camera_gen": streams.camera_gen,
        "policy_confirmed": policy.confirmed,
        "media_configured": media.is_configured(),
        "jpeg_snapshot_supported": caps.snapshot,
        "ready": vision_allowed && media.is_configured() && caps.snapshot,
    });

    let Some(s) = proj.snap else {
        return json!({
            "core_connected": false,
            "stale": true,
            "body_stale": true,
            "gimbal_stale": true,
            "boot_id": Value::Null,
            "hal_boot_id": Value::Null,
            "control_epoch": auth.control_epoch,
            "authority_epoch": auth.authority_epoch,
            "owner": auth.owner,
            "mode": "unknown",
            "phase": "unknown",
            "active_skill": Value::Null,
            "termination_reason": Value::Null,
            "safety_gate": {
                "ready": facts.safety.motion_allowed,
                "motion_allowed": facts.safety.motion_allowed,
                "hardware_inhibited": facts.safety.hardware_inhibited,
                "inhibit_reason": facts.safety.inhibit_reason,
                "clear_required": facts.safety.clear_required,
                "clear_allowed": facts.safety.clear_allowed,
                "read_only": facts.safety.read_only,
                "body_fresh": facts.safety.body_fresh,
                "gimbal_fresh": facts.safety.gimbal_fresh,
                "code": gate.as_code(),
                "local_estop_latched": local_estop_latched,
                "hardware_estop_latched": Value::Null,
                "estop_latched": local_estop_latched,
            },
            "domain_frozen": {
                "body": auth.body_unknown_frozen,
                "gimbal": auth.gimbal_unknown_frozen,
            },
            "imu": Value::Null,
            "joints": [],
            "gimbal": {
                "stale": true,
                "state_quality": "unknown",
                "run_state": "unknown",
                "stopped": false,
                "stop_confirmed": false,
                "axes": [],
            },
            "pressure": Value::Null,
            "touch": Value::Null,
            "host_health": host_health,
            "vision": vision,
        });
    };

    let body_stale = facts.body_stale;
    let gimbal_stale = facts.gimbal_stale;
    let body_count = topology.body_joint_names.len();
    let joints: Vec<Value> = (0..body_count)
        .map(|i| {
            let valid = !body_stale && ((s.joint_valid_mask >> i) & 1) != 0;
            let torque_on = !body_stale && ((s.joint_torque_on_mask >> i) & 1) != 0;
            let mut entry = json!({
                "name": topology.body_joint_name(i),
                "position_rad": if valid { json!(s.joint_position_rad[i]) } else { Value::Null },
                "velocity_rad_per_s": if valid { json!(s.joint_velocity_rad_per_s[i]) } else { Value::Null },
                "valid": valid,
                "torque_on": torque_on,
            });
            if let Some(obj) = entry.as_object_mut() {
                let _ = JointPositionStatus::classify(s, i, body_stale).attach_json(obj, s, i);
            }
            entry
        })
        .collect();

    let observations = proj
        .gimbal_observations
        .expect("observations present when snap is Some");
    let gimbal_axes: Vec<Value> = topology
        .gimbal_axis_slots()
        .map(|(axis_id, axis)| {
            let slot = axis_id.slot();
            let obs = observations[slot];
            let measured = !gimbal_stale && obs.quality == AxisQuality::Measured;
            let position_deg = if measured {
                obs.position_rad
                    .map(|r| json!(r.to_degrees()))
                    .unwrap_or(Value::Null)
            } else {
                Value::Null
            };
            let commanded_deg = if !gimbal_stale {
                obs.commanded_rad
                    .map(|r| json!(r.to_degrees()))
                    .unwrap_or(Value::Null)
            } else {
                Value::Null
            };
            json!({
                "name": axis.name,
                "role": axis.role,
                "slot": slot,
                "quality": if gimbal_stale { "stale" } else { obs.quality.as_str() },
                "position_deg": position_deg,
                "commanded_deg": commanded_deg,
                "measured": measured,
            })
        })
        .collect();

    json!({
        "core_connected": true,
        "stale": body_stale,
        "body_stale": body_stale,
        "gimbal_stale": gimbal_stale,
        "boot_id": format!("{:032x}", s.boot_id),
        "hal_boot_id": format!("{:032x}", s.hal_boot_id),
        "control_epoch": auth.control_epoch,
        "authority_epoch": auth.authority_epoch,
        "generation": s.generation,
        "gimbal_generation": s.gimbal_generation,
        "sampled_at_ns": s.sampled_at_ns,
        "slot": s.slot,
        "owner": auth.owner,
        "mode": proj.mode,
        "phase": proj.phase,
        "active_skill": proj.active_skill_id,
        "termination_reason": proj.termination_reason,
        "ready_off": s.ready_off,
        "safety_gate": {
            "ready": facts.safety.motion_allowed,
            "motion_allowed": facts.safety.motion_allowed,
            "hardware_inhibited": facts.safety.hardware_inhibited,
            "inhibit_reason": facts.safety.inhibit_reason,
            "clear_required": facts.safety.clear_required,
            "clear_allowed": facts.safety.clear_allowed,
            "read_only": facts.safety.read_only,
            "body_fresh": facts.safety.body_fresh,
            "gimbal_fresh": facts.safety.gimbal_fresh,
            "code": gate.as_code(),
            "local_estop_latched": local_estop_latched,
            "hardware_estop_latched": s.safety.estop_latched,
            "estop_latched": s.safety.estop_latched,
            "estop_epoch": s.safety.estop_epoch,
            "fault_mask": s.safety.fault_mask,
            "live_fault_mask": s.joint_fault_mask,
            "latched_fault_mask": s.safety.fault_mask & !s.joint_fault_mask,
            "unconfirmed_mask": s.safety.unconfirmed_mask,
        },
        "fall_reflex": {
            "armed": s.reflex_armed,
            "active": s.reflex_active,
            "trigger_seq": s.reflex_trigger_seq,
        },
        "domain_frozen": {
            "body": auth.body_unknown_frozen,
            "gimbal": auth.gimbal_unknown_frozen,
        },
        "imu": proj.imu,
        "joints": joints,
        "gimbal": {
            "stale": gimbal_stale,
            "state_quality": proj.gimbal_state_quality,
            "run_state": proj.gimbal_run_state.unwrap_or("unknown"),
            "stopped": facts.trusted_gimbal_stopped,
            "stop_confirmed": facts.trusted_gimbal_stop_confirmed,
            "fault_code": s.gimbal_fault_code,
            "sample_ns": s.gimbal_sample_ns,
            "axes": gimbal_axes,
        },
        "pressure": proj.pressure.unwrap_or(Value::Null),
        "touch": proj.touch.unwrap_or(Value::Null),
        "host_health": host_health,
        "vision": vision,
    })
}
