// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Setup diagnostics, truthful self-test (`POST /api/setup/selftest`), and authoritative
//! backend IMU level & stationary verification (`POST /api/setup/imu-check`).

use std::{fs, sync::Arc};

use http::{Response, StatusCode};
use onboard_hardware_sdk::clock::monotonic_ns;
use serde_json::json;

use crate::{
    bootstrap::AppContext,
    http_common::{AppBody, json_response, spawn_blocking_http},
    motion::{compute_imu_tilt_deg, compute_staleness_with_period},
    recording::MCAP_SCHEMA_VERSION_V060,
};

pub const IMU_LEVEL_MAX_TILT_DEG: f64 = 2.0;
pub const IMU_STATIONARY_MAX_GYRO_RAD_S: f64 = 0.05;

fn probe_recordings_dir_writable(dir: &std::path::Path) -> (bool, String) {
    if let Err(e) = fs::create_dir_all(dir) {
        return (false, format!("Cannot create recordings directory: {e}"));
    }
    let probe = dir.join(format!(
        ".selftest-{}-{}.tmp",
        std::process::id(),
        monotonic_ns()
    ));
    match fs::write(&probe, b"ok") {
        Ok(()) => {
            let _ = fs::remove_file(&probe);
            (true, format!("{MCAP_SCHEMA_VERSION_V060} (writable)"))
        }
        Err(e) => (false, format!("Recordings directory is not writable: {e}")),
    }
}

pub async fn handle_selftest(ctx: Arc<AppContext>) -> Response<AppBody> {
    spawn_blocking_http(move || selftest_blocking(&ctx)).await
}

fn selftest_blocking(ctx: &AppContext) -> Response<AppBody> {
    let core_ok = ctx.sampler.refresh().is_some();
    let estop_ok = ctx.estop.is_armed_and_connected();
    let estop_detail = if estop_ok {
        "Hardware emergency stop channel armed"
    } else if ctx.estop.has_configured_socket() {
        "Disconnected from hardware emergency stop socket"
    } else {
        "Hardware emergency stop is not configured"
    };
    let (mcap_ok, mcap_detail) = probe_recordings_dir_writable(&ctx.recordings_dir);
    json_response(
        StatusCode::OK,
        &json!({
            "ok": core_ok && estop_ok && mcap_ok,
            "checks": [
                { "name": "robot-core", "ok": core_ok, "detail": if core_ok { "Reachable" } else { "Offline" } },
                { "name": "direct-estop", "ok": estop_ok, "detail": estop_detail },
                { "name": "mcap-v060", "ok": mcap_ok, "detail": mcap_detail },
            ]
        }),
    )
}

/// Evaluates level & stationary IMU readiness strictly on backend using shared `compute_imu_tilt_deg`.
pub async fn handle_imu_check(ctx: Arc<AppContext>) -> Response<AppBody> {
    spawn_blocking_http(move || imu_check_blocking(&ctx)).await
}

/// Number of consecutive distinct fresh monotonic snapshots required to prove sustained
/// level & stationary IMU readiness (P2-24: never pass on a single noisy frame).
const IMU_STILLNESS_REQUIRED_SAMPLES: usize = 5;
const IMU_STILLNESS_MAX_POLLS: usize = 15;

fn imu_check_blocking(ctx: &AppContext) -> Response<AppBody> {
    let period_ns = ctx
        .sampler
        .effective_control_period_ns(ctx.topology.control_hz);
    let poll_sleep = std::time::Duration::from_nanos(period_ns.clamp(5_000_000, 25_000_000));

    let mut samples_checked: usize = 0;
    let mut baseline_boot_id: Option<u128> = None;
    let mut last_slot: Option<u64> = None;
    let mut worst_tilt_deg: f64 = 0.0;
    let mut worst_gyro_norm: f64 = 0.0;

    for attempt in 0..IMU_STILLNESS_MAX_POLLS {
        let Some(snap) = ctx.sampler.refresh() else {
            return json_response(
                StatusCode::SERVICE_UNAVAILABLE,
                &json!({
                    "ok": false,
                    "valid": false,
                    "passed": false,
                    "samples_checked": samples_checked,
                    "required_samples": IMU_STILLNESS_REQUIRED_SAMPLES,
                    "max_tilt_deg": IMU_LEVEL_MAX_TILT_DEG,
                    "max_gyro_rad_s": IMU_STATIONARY_MAX_GYRO_RAD_S,
                    "reason": "robot-core is offline",
                }),
            );
        };
        if compute_staleness_with_period(period_ns, &snap, monotonic_ns()).0 {
            return json_response(
                StatusCode::OK,
                &json!({
                    "ok": true,
                    "valid": false,
                    "passed": false,
                    "samples_checked": samples_checked,
                    "required_samples": IMU_STILLNESS_REQUIRED_SAMPLES,
                    "max_tilt_deg": IMU_LEVEL_MAX_TILT_DEG,
                    "max_gyro_rad_s": IMU_STATIONARY_MAX_GYRO_RAD_S,
                    "reason": "IMU telemetry is stale",
                }),
            );
        }
        if !snap.imu_valid {
            return json_response(
                StatusCode::OK,
                &json!({
                    "ok": true,
                    "valid": false,
                    "passed": false,
                    "samples_checked": samples_checked,
                    "required_samples": IMU_STILLNESS_REQUIRED_SAMPLES,
                    "max_tilt_deg": IMU_LEVEL_MAX_TILT_DEG,
                    "max_gyro_rad_s": IMU_STATIONARY_MAX_GYRO_RAD_S,
                    "reason": "IMU sample is invalid",
                }),
            );
        }
        if let Some(prev_boot) = baseline_boot_id {
            if snap.boot_id != prev_boot {
                return json_response(
                    StatusCode::OK,
                    &json!({
                        "ok": true,
                        "valid": false,
                        "passed": false,
                        "samples_checked": samples_checked,
                        "required_samples": IMU_STILLNESS_REQUIRED_SAMPLES,
                        "max_tilt_deg": IMU_LEVEL_MAX_TILT_DEG,
                        "max_gyro_rad_s": IMU_STATIONARY_MAX_GYRO_RAD_S,
                        "reason": "robot-core restarted during IMU stillness check",
                    }),
                );
            }
        } else {
            baseline_boot_id = Some(snap.boot_id);
        }
        if last_slot == Some(snap.slot) {
            if attempt + 1 < IMU_STILLNESS_MAX_POLLS {
                std::thread::sleep(poll_sleep);
            }
            continue;
        }
        last_slot = Some(snap.slot);

        let Some(tilt_deg) = compute_imu_tilt_deg(snap.imu_projected_gravity) else {
            return json_response(
                StatusCode::OK,
                &json!({
                    "ok": true,
                    "valid": false,
                    "passed": false,
                    "samples_checked": samples_checked,
                    "required_samples": IMU_STILLNESS_REQUIRED_SAMPLES,
                    "max_tilt_deg": IMU_LEVEL_MAX_TILT_DEG,
                    "max_gyro_rad_s": IMU_STATIONARY_MAX_GYRO_RAD_S,
                    "reason": "IMU projected gravity vector is degenerate",
                }),
            );
        };
        let w = snap.imu_angular_velocity_rad_per_s;
        let gyro_norm = (w[0] * w[0] + w[1] * w[1] + w[2] * w[2]).sqrt();
        if !gyro_norm.is_finite() {
            return json_response(
                StatusCode::OK,
                &json!({
                    "ok": true,
                    "valid": false,
                    "passed": false,
                    "samples_checked": samples_checked,
                    "required_samples": IMU_STILLNESS_REQUIRED_SAMPLES,
                    "max_tilt_deg": IMU_LEVEL_MAX_TILT_DEG,
                    "max_gyro_rad_s": IMU_STATIONARY_MAX_GYRO_RAD_S,
                    "reason": "IMU angular velocity sample is non-finite",
                }),
            );
        }
        samples_checked += 1;
        worst_tilt_deg = worst_tilt_deg.max(tilt_deg);
        worst_gyro_norm = worst_gyro_norm.max(gyro_norm);
        if tilt_deg >= IMU_LEVEL_MAX_TILT_DEG || gyro_norm >= IMU_STATIONARY_MAX_GYRO_RAD_S {
            let reason = if tilt_deg >= IMU_LEVEL_MAX_TILT_DEG {
                "Tilt exceeds level threshold"
            } else {
                "Angular velocity exceeds stationary threshold"
            };
            return json_response(
                StatusCode::OK,
                &json!({
                    "ok": true,
                    "valid": true,
                    "passed": false,
                    "samples_checked": samples_checked,
                    "required_samples": IMU_STILLNESS_REQUIRED_SAMPLES,
                    "tilt_deg": worst_tilt_deg,
                    "gyro_norm_rad_s": worst_gyro_norm,
                    "max_tilt_deg": IMU_LEVEL_MAX_TILT_DEG,
                    "max_gyro_rad_s": IMU_STATIONARY_MAX_GYRO_RAD_S,
                    "reason": reason,
                }),
            );
        }
        if samples_checked >= IMU_STILLNESS_REQUIRED_SAMPLES {
            return json_response(
                StatusCode::OK,
                &json!({
                    "ok": true,
                    "valid": true,
                    "passed": true,
                    "samples_checked": samples_checked,
                    "required_samples": IMU_STILLNESS_REQUIRED_SAMPLES,
                    "tilt_deg": worst_tilt_deg,
                    "gyro_norm_rad_s": worst_gyro_norm,
                    "max_tilt_deg": IMU_LEVEL_MAX_TILT_DEG,
                    "max_gyro_rad_s": IMU_STATIONARY_MAX_GYRO_RAD_S,
                    "reason": "Level and stationary",
                }),
            );
        }
    }

    json_response(
        StatusCode::OK,
        &json!({
            "ok": true,
            "valid": false,
            "passed": false,
            "samples_checked": samples_checked,
            "required_samples": IMU_STILLNESS_REQUIRED_SAMPLES,
            "max_tilt_deg": IMU_LEVEL_MAX_TILT_DEG,
            "max_gyro_rad_s": IMU_STATIONARY_MAX_GYRO_RAD_S,
            "reason": "Insufficient fresh IMU samples to confirm sustained stillness",
        }),
    )
}
