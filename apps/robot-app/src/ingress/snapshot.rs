// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Single authoritative SSE snapshot builder (zero duplicate flat safety/gimbal keys,
//! backend-projected `host_health` & `imu.tilt_deg`, clean 4-boolean `media_capabilities`).

use bytes::Bytes;
use onboard_hardware_sdk::clock::monotonic_ns;
use onboard_robot_control_sdk::MotionMode;
use serde_json::{Value, json};

use crate::{
    bootstrap::AppContext,
    motion::{JointPositionStatus, ProjectedTelemetry, gimbal_axis_modes},
    recording::{MCAP_SCHEMA_VERSION_V060, RECORDER_CHANNELS, TRACK_CAMERA_VIDEO},
};

fn us_to_ms_1dp(us: u32) -> f64 {
    (f64::from(us) / 100.0).round() / 10.0
}

fn ns_age_ms_1dp(now_ns: u64, sample_ns: u64) -> Option<f64> {
    (sample_ns > 0 && now_ns >= sample_ns)
        .then(|| ((now_ns - sample_ns) as f64 / 100_000.0).round() / 10.0)
}

fn project_latency_json(
    ctx: &AppContext,
    snap: Option<&onboard_robot_control_sdk::MotionSnapshot>,
    now_ns: u64,
) -> Value {
    let pipe = ctx.sampler.latency_stats();
    let rt = snap.and_then(|s| s.rt_timing);
    let control = rt.map(|t| {
        json!({
            "period_ms": us_to_ms_1dp(t.period_us),
            "period_max_ms": us_to_ms_1dp(t.period_max_us),
            "jitter_max_ms": us_to_ms_1dp(t.jitter_max_us),
            "rt_compute_ms": us_to_ms_1dp(t.rt_compute_us),
            "rt_compute_max_ms": us_to_ms_1dp(t.rt_compute_max_us),
            "policy_infer_ms": t.policy_infer_us.map(us_to_ms_1dp),
            "policy_infer_max_ms": t.policy_infer_max_us.map(us_to_ms_1dp),
            "body_ipc_ms": us_to_ms_1dp(t.body_ipc_age_us),
            "body_bus_read_ms": t.body_bus_read_us.map(us_to_ms_1dp),
            "inference_misses": t.inference_misses,
            "congestion_drops": t.congestion_drops,
        })
    });
    let touch_age_ms = snap
        .and_then(|s| s.touch.as_ref())
        .filter(|t| t.valid)
        .and_then(|t| ns_age_ms_1dp(now_ns, t.sample_ns));
    let pressure_age_ms = snap
        .and_then(|s| s.pressure.as_ref())
        .filter(|p| p.valid)
        .and_then(|p| ns_age_ms_1dp(now_ns, p.sample_ns));
    let sensors = json!({
        "imu_age_ms": rt.and_then(|t| t.imu_age_us).map(us_to_ms_1dp),
        "imu_age_max_ms": rt.and_then(|t| t.imu_age_max_us).map(us_to_ms_1dp),
        "imu_span_ms": rt.and_then(|t| t.imu_span_us).map(us_to_ms_1dp),
        "gimbal_age_ms": rt.and_then(|t| t.gimbal_age_us).map(us_to_ms_1dp),
        "touch_age_ms": touch_age_ms,
        "pressure_age_ms": pressure_age_ms,
    });
    let pipeline = json!({
        "core_rpc_ms": pipe.core_rpc_us.map(|us| ((us as f64) / 100.0).round() / 10.0),
        "core_rpc_max_ms": pipe.core_rpc_max_us.map(|us| ((us as f64) / 100.0).round() / 10.0),
        "snapshot_age_ms": snap.and_then(|s| ns_age_ms_1dp(now_ns, s.sampled_at_ns)),
    });
    let voice = json!({
        "ttfa_ms": pipe.voice_ttfa_ms,
        "tts_gap_max_ms": pipe.voice_tts_gap_max_ms,
        "tts_chunks": pipe.voice_tts_chunks,
    });
    json!({
        "control": control,
        "sensors": sensors,
        "pipeline": pipeline,
        "voice": voice,
    })
}

fn project_body_electrical_json(
    ctx: &AppContext,
    snap: &onboard_robot_control_sdk::MotionSnapshot,
    stale: bool,
) -> Value {
    let total_joints = ctx.snapshot_meta.body_joints.len();
    let total_mask = if total_joints >= 32 {
        u32::MAX
    } else {
        (1u32 << total_joints).saturating_sub(1)
    };
    let online_joints = if stale {
        0
    } else {
        (snap.joint_valid_mask & total_mask).count_ones()
    };
    let torqued_joints = if stale {
        0
    } else {
        (snap.joint_torque_on_mask & total_mask).count_ones()
    };
    let live_fault_joints = (snap.joint_fault_mask & total_mask).count_ones();
    let latched_fault_joints =
        ((snap.safety.fault_mask & !snap.joint_fault_mask) & total_mask).count_ones();
    let unconfirmed_joints = (snap.safety.unconfirmed_mask & total_mask).count_ones();
    let position_invalid_joints = if stale {
        0
    } else {
        (snap.joint_position_invalid_mask & !snap.joint_valid_mask & total_mask).count_ones()
    };
    let joint_name = |idx: u8| -> Option<&str> {
        ctx.snapshot_meta
            .body_joints
            .get(usize::from(idx))
            .map(|(n, _)| n.as_str())
    };
    let limits_val = ctx.topology.electrical_limits.map(|l| {
        json!({
            "min_voltage_v": l.min_supply_voltage_v,
            "hard_min_voltage_v": l.hard_min_supply_voltage_v,
            "max_voltage_v": l.max_supply_voltage_v,
            "max_temp_c": l.max_temperature_c,
            "max_phase_current_a": l.max_phase_current_a,
            "max_fleet_current_a": l.max_fleet_current_a,
        })
    });
    match snap.body_electrical {
        Some(el) if !stale => {
            let min_v = (el.min_bus_voltage_mv > 0)
                .then(|| (f64::from(el.min_bus_voltage_mv) / 100.0).round() / 10.0);
            let max_v = (el.max_bus_voltage_mv > 0)
                .then(|| (f64::from(el.max_bus_voltage_mv) / 100.0).round() / 10.0);
            let max_t = (el.max_motor_temp_c > 0).then_some(el.max_motor_temp_c);
            let total_a = (!snap.joint_current_ma.is_empty())
                .then(|| (f64::from(el.total_current_ma) / 10.0).round() / 100.0);
            let peak_a = (el.peak_current_ma > 0)
                .then(|| (f64::from(el.peak_current_ma) / 10.0).round() / 100.0);
            json!({
                "min_bus_voltage_v": min_v,
                "max_bus_voltage_v": max_v,
                "min_voltage_joint": min_v.and_then(|_| joint_name(el.min_voltage_joint_idx)),
                "max_motor_temp_c": max_t,
                "hottest_joint": max_t.and_then(|_| joint_name(el.hottest_joint_idx)),
                "total_current_a": total_a,
                "peak_current_a": peak_a,
                "peak_current_joint": peak_a.and_then(|_| joint_name(el.peak_current_joint_idx)),
                "limits": limits_val,
                "online_joints": online_joints,
                "total_joints": total_joints,
                "torqued_joints": torqued_joints,
                "live_fault_joints": live_fault_joints,
                "latched_fault_joints": latched_fault_joints,
                "unconfirmed_joints": unconfirmed_joints,
                "position_invalid_joints": position_invalid_joints,
            })
        }
        _ => json!({
            "min_bus_voltage_v": Value::Null,
            "max_bus_voltage_v": Value::Null,
            "min_voltage_joint": Value::Null,
            "max_motor_temp_c": Value::Null,
            "hottest_joint": Value::Null,
            "total_current_a": Value::Null,
            "peak_current_a": Value::Null,
            "peak_current_joint": Value::Null,
            "limits": limits_val,
            "online_joints": online_joints,
            "total_joints": total_joints,
            "torqued_joints": torqued_joints,
            "live_fault_joints": live_fault_joints,
            "latched_fault_joints": latched_fault_joints,
            "unconfirmed_joints": unconfirmed_joints,
            "position_invalid_joints": position_invalid_joints,
        }),
    }
}

fn project_policy_entry_json(
    ctx: &AppContext,
    platform: Option<&onboard_robot_control_sdk::PlatformInfo>,
    snap: &onboard_robot_control_sdk::MotionSnapshot,
    stale: bool,
) -> Value {
    let Some(plat) = platform else {
        return Value::Null;
    };
    if stale || plat.policies.is_empty() {
        return Value::Null;
    }
    let mut map = serde_json::Map::new();
    for pol in &plat.policies {
        let Some(target_pos) = pol.entry_joint_positions_rad else {
            continue;
        };
        let Some(max_joint_err) = pol.entry_max_joint_error_rad else {
            continue;
        };
        let mut worst_err = 0.0f64;
        let mut worst_idx: Option<usize> = None;
        let mut missing_joint: Option<usize> = None;
        for (i, &tgt) in target_pos.iter().enumerate() {
            if (pol.active_mask & (1u32 << i)) == 0 {
                continue;
            }
            if (snap.joint_valid_mask & (1u32 << i)) == 0 || !snap.joint_position_rad[i].is_finite()
            {
                missing_joint = Some(i);
                break;
            }
            let err = (f64::from(snap.joint_position_rad[i]) - f64::from(tgt)).abs();
            if err > worst_err {
                worst_err = err;
                worst_idx = Some(i);
            }
        }
        let joint_label = |idx: usize| -> String {
            ctx.snapshot_meta
                .body_joints
                .get(idx)
                .map(|(n, _)| n.clone())
                .unwrap_or_else(|| format!("joint #{idx}"))
        };
        if let Some(mi) = missing_joint {
            let name = joint_label(mi);
            let reason = JointPositionStatus::classify(snap, mi, false).missing_reason(
                &name,
                snap.joint_raw_position_word.get(mi).copied().unwrap_or(0),
            );
            map.insert(
                pol.policy_id.clone(),
                json!({
                    "ready": false,
                    "joint": name,
                    "reason": reason,
                }),
            );
            continue;
        }
        if let (Some(tgt_g), Some(max_g)) =
            (pol.entry_projected_gravity, pol.entry_gravity_error_rad)
        {
            if !snap.imu_valid {
                map.insert(
                    pol.policy_id.clone(),
                    json!({ "ready": false, "reason": "IMU invalid" }),
                );
                continue;
            }
            let g = snap.imu_projected_gravity;
            let gn = (g[0] * g[0] + g[1] * g[1] + g[2] * g[2]).sqrt();
            let tn = (tgt_g[0] * tgt_g[0] + tgt_g[1] * tgt_g[1] + tgt_g[2] * tgt_g[2]).sqrt();
            if gn > 1e-6 && tn > 1e-6 {
                let dot = ((g[0] * tgt_g[0] + g[1] * tgt_g[1] + g[2] * tgt_g[2]) / (gn * tn))
                    .clamp(-1.0, 1.0);
                let tilt_err = dot.acos();
                if tilt_err > max_g {
                    let err_deg = (tilt_err.to_degrees() * 10.0).round() / 10.0;
                    let lim_deg = (max_g.to_degrees() * 10.0).round() / 10.0;
                    map.insert(
                        pol.policy_id.clone(),
                        json!({
                            "ready": false,
                            "error_deg": err_deg,
                            "limit_deg": lim_deg,
                            "reason": format!("body tilt {err_deg:.1}° > {lim_deg:.1}°"),
                        }),
                    );
                    continue;
                }
            }
        }
        if let Some(wi) = worst_idx
            && worst_err > max_joint_err
        {
            let name = joint_label(wi);
            let err_deg = (worst_err.to_degrees() * 10.0).round() / 10.0;
            let lim_deg = (max_joint_err.to_degrees() * 10.0).round() / 10.0;
            map.insert(
                pol.policy_id.clone(),
                json!({
                    "ready": false,
                    "joint": name,
                    "error_deg": err_deg,
                    "limit_deg": lim_deg,
                    "reason": format!("{name} err {err_deg:.1}° > {lim_deg:.1}°"),
                }),
            );
            continue;
        }
        if let Some(max_w) = pol.entry_angular_speed_rad_per_s
            && snap.imu_valid
        {
            let w = snap.imu_angular_velocity_rad_per_s;
            let speed = (w[0] * w[0] + w[1] * w[1] + w[2] * w[2]).sqrt();
            if speed > max_w {
                map.insert(
                    pol.policy_id.clone(),
                    json!({
                        "ready": false,
                        "reason": format!("angular speed {speed:.2} > {max_w:.2} rad/s"),
                    }),
                );
                continue;
            }
        }
        map.insert(pol.policy_id.clone(), json!({ "ready": true }));
    }
    if map.is_empty() {
        Value::Null
    } else {
        Value::Object(map)
    }
}

/// Builds the full live operator snapshot JSON consumed by `/api/events` SSE with ZERO blocking I/O.
pub fn build_sse_snapshot_json(ctx: &AppContext) -> Value {
    let seq = ctx.next_event_seq();
    let now_ns = monotonic_ns();
    let snap = ctx.sampler.cached();
    let platform = ctx.sampler.cached_platform_info();
    let streams = ctx.media.streams();
    let media_policy = ctx.media.policy_status();
    let media_configured = ctx.media.is_configured();
    let platform_digest = ctx.resolved_platform_digest();
    let media_caps = ctx.media.cached_capabilities_nonblocking(platform_digest);
    let motion_gate = ctx.estop.motion_gate();
    let local_estop_latched = ctx.estop.is_latched_locally();
    let health_raw = ctx.media.latest_health_cached();
    let proj = ProjectedTelemetry::project(
        ctx.topology.as_ref(),
        platform.as_ref().map(|p| p.control_period_ns),
        snap.as_ref(),
        health_raw.as_ref(),
        local_estop_latched,
        motion_gate,
        now_ns,
    )
    .with_read_only(ctx.read_only);

    let (
        active_rec,
        session_id,
        selected_tracks,
        tw,
        td,
        mw,
        md,
        last_media_at_ns,
        rec_error,
        torque_off_at_start,
        torque_off_so_far,
    ) = match ctx.recorder.snapshot_info() {
        Some(r) => {
            let (tw, td, mw, md) = r.stats;
            let lm = r.last_media_at_ns;
            (
                r.active,
                Some(r.session_id),
                Some(r.selected_tracks),
                tw,
                td,
                mw,
                md,
                (lm > 0).then_some(lm),
                r.error,
                Some(r.torque_off_at_start),
                Some(r.torque_off_so_far),
            )
        }
        None => (false, None, None, 0, 0, 0, 0, None, None, None, None),
    };

    let tracks_meta: Vec<Value> = RECORDER_CHANNELS
        .iter()
        .enumerate()
        .map(|(idx, spec)| {
            let available = spec.id != TRACK_CAMERA_VIDEO || media_configured;
            let enabled = if let Some(sel) = selected_tracks.as_ref() {
                sel.iter().any(|s| s == spec.id)
            } else if spec.required {
                true
            } else if spec.stream_toggle == Some("recorder") {
                streams.recorder
            } else {
                false
            };
            let detail = ctx
                .snapshot_meta
                .recorder_track_details
                .get(idx)
                .map(String::as_str)
                .unwrap_or(spec.id);
            json!({
                "id": spec.id,
                "topic": spec.topic,
                "label": spec.label,
                "detail": detail,
                "required": spec.required,
                "stream_toggle": spec.stream_toggle,
                "available": available,
                "enabled": enabled,
            })
        })
        .collect();

    let rec_info = json!({
        "active": active_rec,
        "schema_version": MCAP_SCHEMA_VERSION_V060,
        "session_id": session_id,
        "selected_tracks": selected_tracks,
        "tracks": tracks_meta,
        "telemetry_frames": tw,
        "dropped_telemetry": td,
        "media_frames": mw,
        "dropped_media": md,
        "last_media_at_ns": last_media_at_ns,
        "error": rec_error,
        "torque_off_at_start": torque_off_at_start,
        "torque_off_so_far": torque_off_so_far,
    });

    let latency_val = project_latency_json(ctx, proj.snap, now_ns);
    let safety_proj = proj.facts.safety;
    let payload = match proj.snap {
        Some(s) => {
            let stale = proj.facts.body_stale;
            let gimbal_stale = proj.facts.gimbal_stale;
            let joints: Vec<Value> = ctx
                .snapshot_meta
                .body_joints
                .iter()
                .enumerate()
                .map(|(i, (name, lim))| {
                    let bit = 1u32 << i;
                    let raw_valid = (s.joint_valid_mask & bit) != 0;
                    let valid = !stale && raw_valid;
                    let torque_on = !stale && (s.joint_torque_on_mask & bit) != 0;
                    let live_fault = (s.joint_fault_mask & bit) != 0;
                    let latched_fault = (s.safety.fault_mask & bit) != 0 && !live_fault;
                    let mut entry = json!({
                        "name": name,
                        "position_rad": if valid { json!(s.joint_position_rad[i]) } else { Value::Null },
                        "velocity_rad_per_s": if valid { json!(s.joint_velocity_rad_per_s[i]) } else { Value::Null },
                        "valid": valid,
                        "raw_valid": raw_valid,
                        "torque_on": torque_on,
                        "live_fault": live_fault,
                        "latched_fault": latched_fault,
                    });
                    let mut pos_status = JointPositionStatus::Stale;
                    if let Some(obj) = entry.as_object_mut() {
                        pos_status =
                            JointPositionStatus::classify(s, i, stale).attach_json(obj, s, i);
                        if let Some(l) = lim {
                            obj.insert("min_rad".into(), json!(l.min_rad));
                            obj.insert("max_rad".into(), json!(l.max_rad));
                        }
                    }
                    if (valid || pos_status == JointPositionStatus::EncoderWrap)
                        && let Some(obj) = entry.as_object_mut()
                    {
                        if let Some(&mv) = s.joint_bus_voltage_mv.get(i)
                            && mv > 0
                        {
                            obj.insert(
                                "bus_voltage_v".into(),
                                json!((f64::from(mv) / 100.0).round() / 10.0),
                            );
                        }
                        if let Some(&tc) = s.joint_temperature_c.get(i)
                            && tc > 0
                        {
                            obj.insert("temperature_c".into(), json!(tc));
                        }
                        if let Some(&ma) = s.joint_current_ma.get(i) {
                            obj.insert(
                                "current_a".into(),
                                json!((f64::from(ma) / 10.0).round() / 100.0),
                            );
                        }
                    }
                    entry
                })
                .collect();
            let axis_modes = gimbal_axis_modes(
                s.gimbal_valid_mask,
                &s.gimbal_position_rad,
                &s.gimbal_commanded_rad,
                &s.gimbal_uncertainty_rad,
            );
            let active_skill = proj.active_skill_id.map(|skill_id| {
                json!({
                    "skill_id": skill_id,
                    "generation": s.generation,
                    "state": proj.phase,
                    "termination_reason": proj.termination_reason,
                })
            });
            let mut safety_val = serde_json::to_value(s.safety).unwrap_or_else(|_| json!({}));
            if let Some(obj) = safety_val.as_object_mut() {
                obj.insert(
                    "hardware_estop_latched".into(),
                    json!(s.safety.estop_latched),
                );
                obj.insert("local_estop_latched".into(), json!(local_estop_latched));
                obj.insert("motion_gate".into(), json!(motion_gate));
                obj.insert("motion_allowed".into(), json!(safety_proj.motion_allowed));
                obj.insert(
                    "hardware_inhibited".into(),
                    json!(safety_proj.hardware_inhibited),
                );
                obj.insert("inhibit_reason".into(), json!(safety_proj.inhibit_reason));
                obj.insert("clear_required".into(), json!(safety_proj.clear_required));
                obj.insert("clear_allowed".into(), json!(safety_proj.clear_allowed));
                obj.insert("read_only".into(), json!(safety_proj.read_only));
                obj.insert("live_fault_mask".into(), json!(s.joint_fault_mask));
                obj.insert(
                    "latched_fault_mask".into(),
                    json!(s.safety.fault_mask & !s.joint_fault_mask),
                );
                obj.insert("body_fresh".into(), json!(safety_proj.body_fresh));
                obj.insert("gimbal_fresh".into(), json!(safety_proj.gimbal_fresh));
            }
            let gimbal_val = json!({
                "generation": s.gimbal_generation,
                "sample_ns": s.gimbal_sample_ns,
                "stale": gimbal_stale,
                "position_rad": s.gimbal_position_rad,
                "commanded_rad": s.gimbal_commanded_rad,
                "uncertainty_rad": s.gimbal_uncertainty_rad,
                "valid_mask": s.gimbal_valid_mask,
                "axis_modes": axis_modes,
                "fault_code": s.gimbal_fault_code,
                "stopped": proj.facts.trusted_gimbal_stopped,
                "raw_stopped": s.gimbal_stopped(),
                "stop_confirmed": proj.facts.trusted_gimbal_stop_confirmed,
                "raw_stop_confirmed": s.gimbal_stop_confirmed,
                "run_state": proj.gimbal_run_state.unwrap_or("unknown"),
                "calibrated_mask": s.gimbal_calibrated_mask,
                "commands": proj.gimbal_commands,
            });
            let body_electrical = project_body_electrical_json(ctx, s, stale);
            let policy_entry = project_policy_entry_json(ctx, platform.as_ref(), s, stale);
            let mut snap_json = json!({
                "event_seq": seq,
                "server_monotonic_ns": now_ns,
                "boot_id": format!("{:032x}", s.boot_id),
                "sample_ns": s.sampled_at_ns,
                "stale": stale,
                "slot": s.slot,
                "generation": s.generation,
                "core_connected": true,
                "ready_off": s.ready_off,
                "motion_mode": proj.mode,
                "motion_active": s.mode != MotionMode::Standby,
                "motion_phase": proj.phase,
                "termination_reason": proj.termination_reason,
                "active_skill": active_skill,
                "fall_reflex": {
                    "armed": s.reflex_armed,
                    "active": s.reflex_active,
                    "trigger_seq": s.reflex_trigger_seq,
                },
                "safety": safety_val,
                "hal_capabilities": platform.as_ref().map_or(0, |p| p.hal_capabilities),
                "active_release": platform.as_ref().map(|p| p.active_release),
                "joint_valid_mask": s.joint_valid_mask,
                "joint_position_invalid_mask": s.joint_position_invalid_mask,
                "topology": ctx.snapshot_meta.topology_json,
                "joints": joints,
                "body_electrical": body_electrical,
                "policy_entry": policy_entry,
                "gimbal": gimbal_val,
                "imu": proj.imu,
                "media_streams": streams,
                "media_policy": media_policy,
                "media_capabilities": media_caps,
                "host_health": proj.host_health,
                "latency": latency_val,
                "recorder": rec_info,
                "authority": ctx.authority.status(),
            });
            if let Some(obj) = snap_json.as_object_mut() {
                if let Some(pressure) = proj.pressure {
                    obj.insert("pressure".into(), pressure);
                }
                if let Some(touch) = proj.touch {
                    obj.insert("touch".into(), touch);
                }
            }
            snap_json
        }
        None => {
            json!({
                "event_seq": seq,
                "server_monotonic_ns": now_ns,
                "core_connected": false,
                "stale": true,
                "safety": {
                    "estop_latched": local_estop_latched,
                    "hardware_estop_latched": Value::Null,
                    "local_estop_latched": local_estop_latched,
                    "motion_gate": motion_gate,
                    "motion_allowed": safety_proj.motion_allowed,
                    "hardware_inhibited": safety_proj.hardware_inhibited,
                    "inhibit_reason": safety_proj.inhibit_reason,
                    "clear_required": safety_proj.clear_required,
                    "clear_allowed": safety_proj.clear_allowed,
                    "read_only": safety_proj.read_only,
                    "body_fresh": safety_proj.body_fresh,
                    "gimbal_fresh": safety_proj.gimbal_fresh,
                    "estop_epoch": 0,
                },
                "gimbal": {
                    "stale": true,
                    "stopped": false,
                    "stop_confirmed": false,
                    "commands": proj.gimbal_commands,
                },
                "topology": ctx.snapshot_meta.topology_json,
                "media_streams": streams,
                "media_policy": media_policy,
                "media_capabilities": media_caps,
                "host_health": proj.host_health,
                "latency": latency_val,
                "recorder": rec_info,
                "authority": ctx.authority.status(),
            })
        }
    };

    let payload = ctx.scene.attach_cached_poses(payload);
    ctx.tasks.attach_sim_test_status(payload)
}

/// Renders one complete SSE `snapshot` frame into immutable shared [`Bytes`] for zero-copy fan-out.
pub fn build_sse_snapshot_bytes(ctx: &AppContext) -> Bytes {
    let snap = build_sse_snapshot_json(ctx);
    let mut out = Vec::with_capacity(4096);
    out.extend_from_slice(b"event: snapshot\ndata: ");
    let _ = serde_json::to_writer(&mut out, &snap);
    out.extend_from_slice(b"\n\n");
    Bytes::from(out)
}
