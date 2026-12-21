// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Layer 2 single authoritative read-only state projection SSOT (zero hardcodes, zero I/O).
//!
//! Shared by BOTH `/api/events` SSE (`ingress/snapshot.rs`) and Agent `read_robot_state` /
//! `live_state` (`voice/tools.rs`) so staleness thresholds, gimbal axis validity/command-only
//! honesty, full-range `0..180°` IMU tilt, safety gating, and host health missing-mask
//! semantics never diverge. Invalid or stale measurements ALWAYS project to `null`.

use onboard_hardware_sdk::hal_media::{
    HOST_HEALTH_MISSING_CPU_TEMP, HOST_HEALTH_MISSING_CPU_USAGE, HOST_HEALTH_MISSING_DISK,
    HOST_HEALTH_MISSING_MEDIA_PIPELINE, HOST_HEALTH_MISSING_MEMORY, HOST_HEALTH_MISSING_WIFI_RSSI,
    HostHealth, aec_mode_label,
};
use onboard_robot_control_sdk::{
    InhibitReason, MAX_BODY_JOINTS, MAX_GIMBAL_AXES, MotionMode, MotionPhase, MotionSnapshot,
};
use serde::Serialize;
use serde_json::{Value, json};

use super::encoder_diag::JointEncoderDiag;
use super::gimbal_obs::project_gimbal_commands_for_gate;
pub use super::gimbal_obs::{
    AxisObservation, AxisQuality, ProjectedGimbalCommands, compute_staleness,
    compute_staleness_with_period, effective_control_period_ns, gimbal_axis_modes,
    gimbal_axis_observations, gimbal_feedback_from_snapshot, gimbal_state_quality,
    resolve_gimbal_axis_rad, stale_threshold_ns, stale_threshold_ns_for_period,
};
use crate::{ports::RobotTopology, safety::estop::MotionGate};

/// Backend SSOT safety & clear-admission projection incorporating domain freshness,
/// consumed consistently by SSE, Agent UDS, and Voice.
#[derive(Clone, Copy, Debug, Eq, PartialEq, Serialize)]
pub struct ProjectedSafetyGate {
    pub motion_allowed: bool,
    pub hardware_inhibited: bool,
    pub inhibit_reason: &'static str,
    pub clear_required: bool,
    pub clear_allowed: bool,
    pub read_only: bool,
    pub hardware_estop_latched: Option<bool>,
    pub local_estop_latched: bool,
    pub motion_gate: MotionGate,
    pub body_fresh: bool,
    pub gimbal_fresh: bool,
}

impl ProjectedSafetyGate {
    /// Applies app-level `--read-only` mode so capability projections stay honest (P2-23).
    pub fn apply_read_only(&mut self, read_only: bool) {
        self.read_only = read_only;
        if read_only {
            self.motion_allowed = false;
            self.clear_allowed = false;
            if self.inhibit_reason == "none" {
                self.inhibit_reason = "read_only_mode";
            }
        }
    }
}

/// Unified domain-freshness fact projection distinguishing raw hardware telemetry,
/// currently trusted fresh observations, local E-Stop channel state, and current motion/clear
/// permissions.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct DomainTelemetryFacts {
    pub core_connected: bool,
    pub body_stale: bool,
    pub gimbal_stale: bool,
    pub safety: ProjectedSafetyGate,
    pub raw_gimbal_stopped: Option<bool>,
    pub raw_gimbal_stop_confirmed: Option<bool>,
    pub trusted_gimbal_stopped: bool,
    pub trusted_gimbal_stop_confirmed: bool,
}

/// Pure SSOT projection merging `robot-core`'s live safety guard, per-domain freshness,
/// and `robot-app`'s direct `EmergencyOnly` `MotionGate`.
pub fn project_safety_gate_with_freshness(
    snap_opt: Option<&MotionSnapshot>,
    body_stale: bool,
    gimbal_stale: bool,
    local_estop_latched: bool,
    motion_gate: MotionGate,
) -> ProjectedSafetyGate {
    let Some(s) = snap_opt else {
        return ProjectedSafetyGate {
            motion_allowed: false,
            hardware_inhibited: true,
            inhibit_reason: if !motion_gate.is_ready() {
                motion_gate.as_code()
            } else {
                "core_disconnected"
            },
            clear_required: local_estop_latched,
            clear_allowed: false,
            read_only: false,
            hardware_estop_latched: None,
            local_estop_latched,
            motion_gate,
            body_fresh: false,
            gimbal_fresh: false,
        };
    };

    let body_fresh = !body_stale;
    let gimbal_fresh = !gimbal_stale;
    let core_reason = s.inhibit_reason();
    let hardware_inhibited = !s.motion_allowed() || core_reason != InhibitReason::None;
    let motion_allowed = body_fresh && !hardware_inhibited && motion_gate.is_ready();
    let inhibit_reason = if core_reason != InhibitReason::None {
        core_reason.as_str()
    } else if !motion_gate.is_ready() {
        motion_gate.as_code()
    } else if !body_fresh {
        "telemetry_stale"
    } else {
        "none"
    };

    let clear_required = s.clear_required() || local_estop_latched;
    let app_can_clear = matches!(motion_gate, MotionGate::Ready | MotionGate::EStopLatched);
    let hw_clear_allowed = if s.clear_required() {
        s.clear_allowed()
    } else {
        s.safety.allows_energization() && s.safety.estop_epoch != 0
    };
    let clear_allowed = clear_required && body_fresh && app_can_clear && hw_clear_allowed;

    ProjectedSafetyGate {
        motion_allowed,
        hardware_inhibited,
        inhibit_reason,
        clear_required,
        clear_allowed,
        read_only: false,
        hardware_estop_latched: Some(s.safety.estop_latched),
        local_estop_latched,
        motion_gate,
        body_fresh,
        gimbal_fresh,
    }
}

/// Convenience wrapper assuming fresh telemetry when no wall-clock/period is supplied.
pub fn project_safety_gate(
    snap_opt: Option<&MotionSnapshot>,
    local_estop_latched: bool,
    motion_gate: MotionGate,
) -> ProjectedSafetyGate {
    let stale = snap_opt.is_none();
    project_safety_gate_with_freshness(snap_opt, stale, stale, local_estop_latched, motion_gate)
}

/// Computes the single authoritative [`DomainTelemetryFacts`] consumed by SSE, Agent, and Voice.
pub fn project_domain_facts(
    snap_opt: Option<&MotionSnapshot>,
    control_period_ns: u64,
    now_ns: u64,
    local_estop_latched: bool,
    motion_gate: MotionGate,
) -> DomainTelemetryFacts {
    let Some(s) = snap_opt else {
        return DomainTelemetryFacts {
            core_connected: false,
            body_stale: true,
            gimbal_stale: true,
            safety: project_safety_gate_with_freshness(
                None,
                true,
                true,
                local_estop_latched,
                motion_gate,
            ),
            raw_gimbal_stopped: None,
            raw_gimbal_stop_confirmed: None,
            trusted_gimbal_stopped: false,
            trusted_gimbal_stop_confirmed: false,
        };
    };
    let (body_stale, gimbal_stale) = compute_staleness_with_period(control_period_ns, s, now_ns);
    let safety = project_safety_gate_with_freshness(
        Some(s),
        body_stale,
        gimbal_stale,
        local_estop_latched,
        motion_gate,
    );
    let raw_stopped = s.gimbal_stopped();
    let raw_stop_confirmed = s.gimbal_stop_confirmed;
    DomainTelemetryFacts {
        core_connected: true,
        body_stale,
        gimbal_stale,
        safety,
        raw_gimbal_stopped: Some(raw_stopped),
        raw_gimbal_stop_confirmed: Some(raw_stop_confirmed),
        trusted_gimbal_stopped: !gimbal_stale && raw_stopped,
        trusted_gimbal_stop_confirmed: !gimbal_stale && raw_stop_confirmed,
    }
}

/// Pure SSOT projection of legal gimbal commands (`Home / Calibrate / Move / Stop`).
pub fn project_gimbal_commands(
    snap_opt: Option<&MotionSnapshot>,
    gimbal_stale: bool,
    safety: &ProjectedSafetyGate,
) -> ProjectedGimbalCommands {
    project_gimbal_commands_for_gate(snap_opt, gimbal_stale, safety.motion_allowed)
}

/// Single authoritative typed telemetry projection shared across SSE (`ingress/snapshot.rs`),
/// Voice (`project_body_state_with_period` / `project_live_state_summary_with_period`), and
/// Agent UDS (`agent/common.rs::build_live_state_json`).
///
/// Enforces consistent `!body_stale` gating on `joints`, `imu`, `pressure`, and `touch`,
/// consistent `!gimbal_stale` gating on gimbal state/axes, and unified `snake_case` enum
/// serialization across all consumers.
pub struct ProjectedTelemetry<'a> {
    pub snap: Option<&'a MotionSnapshot>,
    pub facts: DomainTelemetryFacts,
    pub mode: Value,
    pub phase: Value,
    pub active_skill_id: Option<&'a str>,
    pub termination_reason: Value,
    pub gimbal_run_state: Option<&'static str>,
    pub gimbal_commands: ProjectedGimbalCommands,
    pub gimbal_observations: Option<[AxisObservation; MAX_GIMBAL_AXES]>,
    pub gimbal_state_quality: &'static str,
    pub imu: Option<Value>,
    pub pressure: Option<Value>,
    pub touch: Option<Value>,
    pub host_health: Option<Value>,
}

impl<'a> ProjectedTelemetry<'a> {
    pub fn project(
        topology: &RobotTopology,
        platform_control_period_ns: Option<u64>,
        snap_opt: Option<&'a MotionSnapshot>,
        health_opt: Option<&HostHealth>,
        local_estop_latched: bool,
        motion_gate: MotionGate,
        now_ns: u64,
    ) -> Self {
        let period_ns =
            effective_control_period_ns(platform_control_period_ns, topology.control_hz);
        let facts = project_domain_facts(
            snap_opt,
            period_ns,
            now_ns,
            local_estop_latched,
            motion_gate,
        );
        let host_health = health_opt.map(project_host_health_honest);
        let gimbal_commands = project_gimbal_commands(snap_opt, facts.gimbal_stale, &facts.safety);
        let Some(s) = snap_opt else {
            return Self {
                snap: None,
                facts,
                mode: Value::Null,
                phase: Value::Null,
                active_skill_id: None,
                termination_reason: Value::Null,
                gimbal_run_state: None,
                gimbal_commands,
                gimbal_observations: None,
                gimbal_state_quality: "unknown",
                imu: None,
                pressure: None,
                touch: None,
                host_health,
            };
        };
        let active_skill_id = if s.mode == MotionMode::Policy && s.phase != MotionPhase::Idle {
            s.active_policy_id.as_deref()
        } else {
            None
        };
        let obs = gimbal_axis_observations(
            s.gimbal_valid_mask,
            &s.gimbal_position_rad,
            &s.gimbal_commanded_rad,
            &s.gimbal_uncertainty_rad,
        );
        let gimbal_state_quality = gimbal_state_quality(topology, s, facts.gimbal_stale, &obs);
        let body_stale = facts.body_stale;
        Self {
            snap: Some(s),
            facts,
            mode: serialize_enum_snake_case(s.mode),
            phase: serialize_enum_snake_case(s.phase),
            active_skill_id,
            termination_reason: serialize_enum_snake_case(s.termination_reason),
            gimbal_run_state: Some(s.gimbal_run_state.as_str()),
            gimbal_commands,
            gimbal_observations: Some(obs),
            gimbal_state_quality,
            imu: Some(project_imu(s, body_stale)),
            pressure: (!body_stale).then(|| project_pressure(s)).flatten(),
            touch: (!body_stale).then(|| project_touch(s)).flatten(),
            host_health,
        }
    }

    /// Applies app-level `--read-only` mode to both safety gate and gimbal command permissions.
    pub fn with_read_only(mut self, read_only: bool) -> Self {
        self.facts.safety.apply_read_only(read_only);
        self.gimbal_commands =
            project_gimbal_commands(self.snap, self.facts.gimbal_stale, &self.facts.safety);
        self
    }
}

/// Serializes a serde enum cleanly as its snake_case JSON value.
pub fn serialize_enum_snake_case<T: Serialize>(value: T) -> Value {
    serde_json::to_value(value).unwrap_or(Value::Null)
}

/// Full-range physical IMU tilt from upright `[0, 0, -1]` in degrees (`0°..=180°`).
/// Returns `None` for non-finite or degenerate gravity vectors (NEVER fabricates `0.0`).
pub fn compute_imu_tilt_deg(g: [f64; 3]) -> Option<f64> {
    if !g.iter().all(|v| v.is_finite()) {
        return None;
    }
    let norm = (g[0] * g[0] + g[1] * g[1] + g[2] * g[2]).sqrt();
    if !norm.is_finite() || norm < 1e-6 {
        return None;
    }
    let tilt = g[0].hypot(g[1]).atan2(-g[2]).to_degrees();
    tilt.is_finite().then_some(tilt)
}

/// Rounds a degree angle to 1 decimal place and normalizes IEEE `-0.0` to `0.0`.
pub fn round_deg_1dp(deg: f64) -> f64 {
    let v = (deg * 10.0).round() / 10.0;
    if v == 0.0 { 0.0 } else { v }
}

fn round_rad_to_deg_1dp(rad: f32) -> f64 {
    round_deg_1dp(f64::from(rad).to_degrees())
}

/// Projects `HostHealth` strictly honoring `missing_mask` and `stale`, stripping host identity.
pub fn project_host_health_honest(health: &HostHealth) -> Value {
    let missing = health.missing_mask;
    let cpu_temp_c = ((missing & HOST_HEALTH_MISSING_CPU_TEMP) == 0)
        .then(|| f64::from(health.cpu_temp_milli_c) / 1000.0);
    let cpu_usage_pct = ((missing & HOST_HEALTH_MISSING_CPU_USAGE) == 0)
        .then(|| f64::from(health.cpu_usage_permille) / 10.0);
    let mem_ok = (missing & HOST_HEALTH_MISSING_MEMORY) == 0 && health.mem_total_mib > 0;
    let mem_used_mib = mem_ok.then_some(health.mem_used_mib);
    let mem_total_mib = mem_ok.then_some(health.mem_total_mib);
    let disk_free_mib = ((missing & HOST_HEALTH_MISSING_DISK) == 0).then_some(health.disk_free_mib);
    let wifi_rssi_dbm =
        ((missing & HOST_HEALTH_MISSING_WIFI_RSSI) == 0).then_some(health.wifi_rssi_dbm);
    let media = ((missing & HOST_HEALTH_MISSING_MEDIA_PIPELINE) == 0).then(|| {
        json!({
            "playback_xruns": health.audio_playback_xruns,
            "capture_xruns": health.audio_capture_xruns,
            "aec_mode": aec_mode_label(health.aec_mode),
            "video_fps": f64::from(health.video_fps_deci) / 10.0,
            "video_dropped_frames": health.video_dropped_frames,
        })
    });
    json!({
        "cpu_temp_c": cpu_temp_c,
        "cpu_usage_pct": cpu_usage_pct,
        "mem_used_mib": mem_used_mib,
        "mem_total_mib": mem_total_mib,
        "disk_free_mib": disk_free_mib,
        "wifi_rssi_dbm": wifi_rssi_dbm,
        "media": media,
        "stale": health.stale,
        "quality": if health.stale { "stale" } else { "valid" },
    })
}

/// Compact SSOT `live_state` summary attached to every Agent motion/exit/reset/wait outcome.
pub fn project_live_state_summary(
    topology: &RobotTopology,
    snap_opt: Option<&MotionSnapshot>,
    estop_latched_locally: bool,
    motion_gate: MotionGate,
    now_ns: u64,
) -> Value {
    project_live_state_summary_with_period(
        topology,
        None,
        snap_opt,
        estop_latched_locally,
        motion_gate,
        now_ns,
    )
}

/// Compact SSOT `live_state` summary consuming live `PlatformInfo.control_period_ns` when available.
pub fn project_live_state_summary_with_period(
    topology: &RobotTopology,
    platform_control_period_ns: Option<u64>,
    snap_opt: Option<&MotionSnapshot>,
    estop_latched_locally: bool,
    motion_gate: MotionGate,
    now_ns: u64,
) -> Value {
    let proj = ProjectedTelemetry::project(
        topology,
        platform_control_period_ns,
        snap_opt,
        None,
        estop_latched_locally,
        motion_gate,
        now_ns,
    );
    let safety_proj = proj.facts.safety;
    let safety = json!({
        "motion_allowed": safety_proj.motion_allowed,
        "inhibit_reason": safety_proj.inhibit_reason,
        "clear_required": safety_proj.clear_required,
        "body_fresh": safety_proj.body_fresh,
        "gimbal_fresh": safety_proj.gimbal_fresh,
    });
    let Some(imu_full) = proj.imu else {
        return json!({
            "mode": Value::Null,
            "phase": Value::Null,
            "active_skill": Value::Null,
            "termination_reason": Value::Null,
            "imu": {
                "projected_gravity": Value::Null,
                "tilt_deg": Value::Null,
                "quality": "unknown",
            },
            "safety": safety,
        });
    };
    json!({
        "mode": proj.mode,
        "phase": proj.phase,
        "active_skill": proj.active_skill_id,
        "termination_reason": proj.termination_reason,
        "imu": {
            "projected_gravity": imu_full["projected_gravity"],
            "tilt_deg": imu_full["tilt_deg"],
            "quality": imu_full["quality"],
        },
        "safety": safety,
    })
}

/// Pure zero-hardcode read-only projection of body, safety, IMU, joint, gimbal, and host state.
///
/// Safety fields are emitted ONCE under `"safety"` (never duplicated inside `"motion"`).
pub fn project_body_state(
    topology: &RobotTopology,
    snap_opt: Option<&MotionSnapshot>,
    health_opt: Option<&HostHealth>,
    estop_latched_locally: bool,
    motion_gate: MotionGate,
    now_ns: u64,
) -> Value {
    project_body_state_with_period(
        topology,
        None,
        snap_opt,
        health_opt,
        estop_latched_locally,
        motion_gate,
        now_ns,
    )
}

/// Pure read-only projection consuming live `PlatformInfo.control_period_ns` when available.
pub fn project_body_state_with_period(
    topology: &RobotTopology,
    platform_control_period_ns: Option<u64>,
    snap_opt: Option<&MotionSnapshot>,
    health_opt: Option<&HostHealth>,
    estop_latched_locally: bool,
    motion_gate: MotionGate,
    now_ns: u64,
) -> Value {
    let body_count = topology.body_joint_names.len().min(MAX_BODY_JOINTS);
    let proj = ProjectedTelemetry::project(
        topology,
        platform_control_period_ns,
        snap_opt,
        health_opt,
        estop_latched_locally,
        motion_gate,
        now_ns,
    );
    let safety_proj = proj.facts.safety;

    let Some(s) = proj.snap else {
        let mut null_positions = serde_json::Map::with_capacity(body_count);
        for i in 0..body_count {
            null_positions.insert(topology.body_joint_name(i), Value::Null);
        }
        let mut root = json!({
            "motion": {
                "core_connected": false,
                "ready_off": Value::Null,
                "mode": Value::Null,
                "phase": Value::Null,
                "active_skill": Value::Null,
                "termination_reason": Value::Null,
                "age_ms": Value::Null,
                "quality": "unknown",
            },
            "safety": safety_proj,
            "imu": {
                "projected_gravity": Value::Null,
                "angular_velocity_rad_per_s": Value::Null,
                "tilt_deg": Value::Null,
                "quality": "unknown",
            },
            "joints": {
                "count": body_count,
                "measured_count": 0,
                "torque_on_count": 0,
                "live_fault_joints": [],
                "latched_fault_joints": [],
                "position_invalid_joints": [],
                "positions_deg": Value::Object(null_positions),
                "quality": "unknown",
            },
            "host_health": proj.host_health,
        });
        if topology.has_gimbal()
            && let Some(obj) = root.as_object_mut()
        {
            let axes: Vec<Value> = topology
                .gimbal_axis_slots()
                .map(|(_, spec)| {
                    json!({
                        "name": spec.name,
                        "role": spec.role,
                        "mode": "unknown",
                        "position_deg": Value::Null,
                        "commanded_deg": Value::Null,
                        "uncertainty_deg": Value::Null,
                        "quality": "unknown",
                    })
                })
                .collect();
            obj.insert(
                "gimbal".into(),
                json!({
                    "stopped": Value::Null,
                    "run_state": Value::Null,
                    "stop_confirmed": Value::Null,
                    "calibrated_mask": Value::Null,
                    "fault_code": Value::Null,
                    "quality": "unknown",
                    "commands": proj.gimbal_commands,
                    "axes": axes,
                }),
            );
        }
        return root;
    };

    let (body_stale, gimbal_stale) = (proj.facts.body_stale, proj.facts.gimbal_stale);
    let age_ms = (s.sampled_at_ns > 0)
        .then(|| (now_ns.saturating_sub(s.sampled_at_ns) as f64) / 1_000_000.0);
    let mut root = json!({
        "motion": {
            "core_connected": true,
            "ready_off": s.ready_off,
            "mode": proj.mode,
            "phase": proj.phase,
            "active_skill": proj.active_skill_id,
            "termination_reason": proj.termination_reason,
            "age_ms": age_ms,
            "quality": if body_stale { "stale" } else { "valid" },
        },
        "safety": safety_proj,
        "imu": proj.imu,
        "joints": project_joints(topology, s, body_count, body_stale),
        "host_health": proj.host_health,
    });
    if topology.has_gimbal()
        && let Some(obj) = root.as_object_mut()
    {
        obj.insert(
            "gimbal".into(),
            project_gimbal(
                topology,
                s,
                gimbal_stale,
                proj.gimbal_commands,
                proj.gimbal_observations.as_ref(),
            ),
        );
    }
    if let Some(obj) = root.as_object_mut() {
        if let Some(pressure) = proj.pressure {
            obj.insert("pressure".into(), pressure);
        }
        if let Some(touch) = proj.touch {
            obj.insert("touch".into(), touch);
        }
    }
    root
}

/// Projects optional hardware pressure ADC sample (`None` when unsupported by HAL).
pub fn project_pressure(s: &MotionSnapshot) -> Option<Value> {
    let p = s.pressure?;
    let mv = (p.valid && p.millivolts.is_finite()).then_some(p.millivolts);
    let raw = p.valid.then_some(p.raw_adc);
    Some(json!({
        "valid": p.valid,
        "sample_ns": p.sample_ns,
        "raw_adc": raw,
        "millivolts": mv,
    }))
}

/// Projects optional hardware capacitive touch channels (`None` when unsupported by HAL).
pub fn project_touch(s: &MotionSnapshot) -> Option<Value> {
    let t = s.touch?;
    let active_channels: Vec<u8> = if t.valid {
        (0..32u8)
            .filter(|&bit| (t.active_mask & (1u32 << bit)) != 0)
            .collect()
    } else {
        Vec::new()
    };
    Some(json!({
        "valid": t.valid,
        "sample_ns": t.sample_ns,
        "active_mask": t.active_mask,
        "changed_mask": t.changed_mask,
        "active_channels": active_channels,
        "dropped_events": t.dropped_events,
        "resync_seq": t.resync_seq,
    }))
}

fn invalid_imu_json(quality: &'static str) -> Value {
    json!({
        "valid": false,
        "projected_gravity": Value::Null,
        "angular_velocity_rad_per_s": Value::Null,
        "orientation_wxyz": Value::Null,
        "tilt_deg": Value::Null,
        "quality": quality,
    })
}

/// Projects honest IMU gravity, gyro, full 3D orientation quaternion, and `0..180°` tilt.
pub fn project_imu(s: &MotionSnapshot, body_stale: bool) -> Value {
    if !s.imu_valid || body_stale {
        return invalid_imu_json(if !s.imu_valid { "unknown" } else { "stale" });
    }
    let w = s.imu_angular_velocity_rad_per_s;
    let Some(raw_tilt) = compute_imu_tilt_deg(s.imu_projected_gravity) else {
        return invalid_imu_json("unknown");
    };
    if !w.iter().all(|v| v.is_finite()) {
        return invalid_imu_json("unknown");
    }
    let orientation_wxyz = s
        .imu_orientation_wxyz
        .filter(|q| q.iter().all(|v| v.is_finite()))
        .and_then(|q| {
            let norm = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]).sqrt();
            (norm > 1e-6).then_some([q[0] / norm, q[1] / norm, q[2] / norm, q[3] / norm])
        });
    json!({
        "valid": true,
        "projected_gravity": s.imu_projected_gravity,
        "angular_velocity_rad_per_s": w,
        "orientation_wxyz": orientation_wxyz,
        "tilt_deg": round_deg_1dp(raw_tilt),
        "quality": "valid",
    })
}

fn project_joints(
    topology: &RobotTopology,
    s: &MotionSnapshot,
    body_count: usize,
    body_stale: bool,
) -> Value {
    let mut measured_count = 0usize;
    let mut torque_on_count = 0usize;
    let mut live_fault_joints = Vec::new();
    let mut latched_fault_joints = Vec::new();
    let mut positions_deg = serde_json::Map::with_capacity(body_count);
    for i in 0..body_count {
        let bit = 1u32 << i;
        let name = topology.body_joint_name(i);
        if !body_stale && (s.joint_valid_mask & bit) != 0 && s.joint_position_rad[i].is_finite() {
            measured_count += 1;
            positions_deg.insert(
                name.clone(),
                json!(round_rad_to_deg_1dp(s.joint_position_rad[i])),
            );
        } else {
            positions_deg.insert(name.clone(), Value::Null);
        }
        if (s.joint_torque_on_mask & bit) != 0 {
            torque_on_count += 1;
        }
        if (s.joint_fault_mask & bit) != 0 {
            live_fault_joints.push(name);
        } else if (s.safety.fault_mask & bit) != 0 {
            latched_fault_joints.push(name);
        }
    }
    json!({
        "count": body_count,
        "measured_count": measured_count,
        "torque_on_count": torque_on_count,
        "live_fault_joints": live_fault_joints,
        "latched_fault_joints": latched_fault_joints,
        "position_invalid_joints": JointEncoderDiag::collect_wrapped(topology, s, body_stale),
        "positions_deg": Value::Object(positions_deg),
        "quality": if body_stale { "stale" } else if measured_count == body_count { "valid" } else { "partial" },
    })
}

fn project_gimbal(
    topology: &RobotTopology,
    s: &MotionSnapshot,
    gimbal_stale: bool,
    commands: ProjectedGimbalCommands,
    observations: Option<&[AxisObservation; MAX_GIMBAL_AXES]>,
) -> Value {
    let owned_obs;
    let observations = match observations {
        Some(obs) => obs,
        None => {
            owned_obs = gimbal_axis_observations(
                s.gimbal_valid_mask,
                &s.gimbal_position_rad,
                &s.gimbal_commanded_rad,
                &s.gimbal_uncertainty_rad,
            );
            &owned_obs
        }
    };
    let axes: Vec<Value> = topology
        .gimbal_axis_slots()
        .map(|(axis, spec)| {
            let obs = observations[axis.slot()];
            let (pos, cmd, unc, quality) = if gimbal_stale {
                (None, None, None, "stale")
            } else {
                match obs.quality {
                    AxisQuality::Measured => (
                        obs.position_rad.map(round_rad_to_deg_1dp),
                        obs.commanded_rad.map(round_rad_to_deg_1dp),
                        obs.uncertainty_rad.map(round_rad_to_deg_1dp),
                        "valid",
                    ),
                    AxisQuality::CommandOnly => (
                        None,
                        obs.commanded_rad.map(round_rad_to_deg_1dp),
                        obs.uncertainty_rad.map(round_rad_to_deg_1dp),
                        "command_only",
                    ),
                    AxisQuality::Unknown => (None, None, None, "unknown"),
                }
            };
            json!({
                "name": spec.name,
                "role": spec.role,
                "mode": obs.quality.as_str(),
                "position_deg": pos,
                "commanded_deg": cmd,
                "uncertainty_deg": unc,
                "quality": quality,
            })
        })
        .collect();
    json!({
        "stopped": if gimbal_stale { Value::Null } else { json!(s.gimbal_stopped()) },
        "raw_stopped": s.gimbal_stopped(),
        "run_state": s.gimbal_run_state.as_str(),
        "stop_confirmed": !gimbal_stale && s.gimbal_stop_confirmed,
        "raw_stop_confirmed": s.gimbal_stop_confirmed,
        "calibrated_mask": s.gimbal_calibrated_mask,
        "fault_code": s.gimbal_fault_code,
        "quality": if gimbal_stale { "stale" } else { "valid" },
        "commands": commands,
        "axes": axes,
    })
}
