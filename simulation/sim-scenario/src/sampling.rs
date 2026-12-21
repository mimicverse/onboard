// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Integer tick-grid snapping, channel sampling, push retry scheduling, and arena return steering.

use onboard_robot_control_sdk::{DENOM, SkillChannelValue, SkillInput, ticks_to_physical};

use crate::{
    rng::Rng64,
    spec::{CapabilityChannel, ContinuousCapability, SimTestScenario},
};

pub const YAW_RATE_CHANNEL_IDS: &[&str] = &["wz", "yaw_rate", "ang_vel_z", "omega_z"];
pub const ARENA_RETURN_MARGIN_M: f64 = 0.65;
pub const ARENA_RETURN_GAIN: f64 = 0.9;
pub const ARENA_RETURN_SPAN_FRACTION: f64 = 0.65;

/// Aligns a raw tick value strictly onto the contract's `origin_ticks + k * step_ticks` lattice
/// within `[min_ticks, max_ticks]`.
pub fn snap_ticks_to_grid(raw: f64, ch: &CapabilityChannel) -> i64 {
    let clamped = raw.clamp(ch.min_ticks as f64, ch.max_ticks as f64);
    let step = ch.step_ticks.max(1);
    let k = ((clamped - ch.origin_ticks as f64) / (step as f64)).round() as i64;
    let mut snapped = ch.origin_ticks.saturating_add(k.saturating_mul(step));
    if snapped > ch.max_ticks {
        let max_k = ch
            .max_ticks
            .saturating_sub(ch.origin_ticks)
            .div_euclid(step);
        snapped = ch.origin_ticks.saturating_add(max_k.saturating_mul(step));
    }
    if snapped < ch.min_ticks {
        let min_k = (ch
            .min_ticks
            .saturating_sub(ch.origin_ticks)
            .saturating_add(step - 1))
        .div_euclid(step);
        snapped = ch.origin_ticks.saturating_add(min_k.saturating_mul(step));
    }
    snapped.clamp(ch.min_ticks, ch.max_ticks)
}

/// Samples channel ticks from declarative `channel_scales` (by channel ID) or positional
/// fractions, always snapping strictly to each channel's contract `step_ticks` grid.
pub fn sample_channel_ticks(
    cap: &ContinuousCapability,
    sc: &SimTestScenario,
    rng: &mut Rng64,
) -> SkillInput {
    let mut values = Vec::with_capacity(cap.channels.len());
    let has_explicit_scales = !sc.channel_scales.is_empty();
    for (idx, ch) in cap.channels.iter().enumerate() {
        let lo = ch.min_ticks as f64;
        let hi = ch.max_ticks as f64;
        let origin = ch.origin_ticks as f64;
        let ticks = if let Some(&scale) = sc.channel_scales.get(&ch.id) {
            let s = scale.clamp(0.0, 1.0);
            rng.range(origin + s * (lo - origin), origin + s * (hi - origin))
        } else if has_explicit_scales {
            ch.default_ticks as f64
        } else if is_primary_forward_channel(&ch.id, idx) {
            if hi > origin + 1.0 && (lo >= origin - 1.0 || rng.unit() < sc.positive_direction_bias)
            {
                rng.range(
                    origin + sc.min_speed_fraction * (hi - origin),
                    origin + sc.max_speed_fraction * (hi - origin),
                )
            } else if lo < origin - 1.0 {
                rng.range(
                    origin + sc.max_speed_fraction * (lo - origin),
                    origin + sc.min_speed_fraction * (lo - origin),
                )
            } else {
                origin
            }
        } else if idx == 1 {
            rng.range(
                origin + sc.secondary_channel_scale * (lo - origin),
                origin + sc.secondary_channel_scale * (hi - origin),
            )
        } else {
            rng.range(
                origin + sc.tertiary_channel_scale * (lo - origin),
                origin + sc.tertiary_channel_scale * (hi - origin),
            )
        };
        values.push(SkillChannelValue {
            channel_id: ch.id.clone(),
            value_ticks: snap_ticks_to_grid(ticks, ch),
        });
    }
    SkillInput { channels: values }
}

fn is_primary_forward_channel(channel_id: &str, idx: usize) -> bool {
    let lower = channel_id.trim().to_ascii_lowercase();
    matches!(lower.as_str(), "vx" | "forward" | "v_x") || idx == 0
}

/// Converts a duration in seconds to integer control ticks with explicit lower bound.
pub fn sec_to_ticks(sec: f64, period_s: f64, minimum: u64) -> u64 {
    let raw = (sec / period_s.max(1e-4)).round();
    if !raw.is_finite() || raw <= 0.0 {
        minimum
    } else {
        (raw as u64).max(minimum)
    }
}

/// Returns `true` when push retry deadline (`retry_after_s` measured from push START) has elapsed.
pub fn is_push_retry_due(
    tick_in_phase: u64,
    push_start_tick: u64,
    push_end_tick: u64,
    retry_after_ticks: u64,
) -> bool {
    let retry_tick = push_start_tick.saturating_add(retry_after_ticks.max(1));
    tick_in_phase >= push_end_tick.max(retry_tick)
}

/// Resolves an explicit yaw-rate channel index by declared channel ID (never positional guess).
pub fn find_yaw_rate_channel_index<S: AsRef<str>>(
    channel_ids: &[S],
    explicit_channel_id: Option<&str>,
) -> Option<usize> {
    if let Some(target) = explicit_channel_id {
        let needle = target.trim().to_ascii_lowercase();
        return channel_ids
            .iter()
            .position(|cid| cid.as_ref().trim().to_ascii_lowercase() == needle);
    }
    channel_ids.iter().position(|cid| {
        let lower = cid.as_ref().trim().to_ascii_lowercase();
        YAW_RATE_CHANNEL_IDS.contains(&lower.as_str())
    })
}

/// Steers ONLY an explicit yaw-rate channel back toward arena center, clamped to `[lo, hi]` & tick grid.
#[allow(clippy::too_many_arguments)]
pub fn apply_arena_return_steering<S: AsRef<str>>(
    cmd: &[f64],
    channel_ids: &[S],
    channel_bounds: &[(f64, f64)],
    channel_scale_exps: Option<&[i32]>,
    pos_xy: (f64, f64),
    root_quat_wxyz: [f64; 4],
    spread_radius: f64,
    margin_m: f64,
    explicit_yaw_channel_id: Option<&str>,
) -> Vec<f64> {
    let mut out = cmd.to_vec();
    let Some(yaw_idx) = find_yaw_rate_channel_index(channel_ids, explicit_yaw_channel_id) else {
        return out;
    };
    if yaw_idx >= out.len() || yaw_idx >= channel_bounds.len() {
        return out;
    }
    let (px, py) = pos_xy;
    if px.hypot(py) <= spread_radius + margin_m {
        return out;
    }
    let [qw, qx, qy, qz] = root_quat_wxyz;
    let heading = (2.0 * (qw * qz + qx * qy)).atan2(1.0 - 2.0 * (qy * qy + qz * qz));
    let to_center = (-py).atan2(-px);
    let err = (to_center - heading)
        .sin()
        .atan2((to_center - heading).cos());
    let (lo, hi) = channel_bounds[yaw_idx];
    if lo > hi {
        return out;
    }
    let mut soft_lo = if lo < 0.0 {
        lo.max(lo * ARENA_RETURN_SPAN_FRACTION)
    } else {
        lo
    };
    let mut soft_hi = if hi > 0.0 {
        hi.min(hi * ARENA_RETURN_SPAN_FRACTION)
    } else {
        hi
    };
    if soft_lo > soft_hi {
        soft_lo = lo;
        soft_hi = hi;
    }
    let mut steered = (err * ARENA_RETURN_GAIN)
        .clamp(soft_lo, soft_hi)
        .clamp(lo, hi);
    if let Some(exps) = channel_scale_exps
        && yaw_idx < exps.len()
    {
        let exp = exps[yaw_idx];
        if (-6..=0).contains(&exp) {
            let denom = DENOM[(-exp) as usize];
            let min_t = (lo * denom - 1e-9).ceil() as i64;
            let max_t = (hi * denom + 1e-9).floor() as i64;
            if min_t <= max_t {
                let ticks = ((steered * denom).round() as i64).clamp(min_t, max_t);
                if let Ok(phys) = ticks_to_physical(ticks, exp) {
                    steered = phys.clamp(lo, hi);
                }
            }
        }
    }
    out[yaw_idx] = steered;
    out
}

/// Applies arena-return yaw steering directly onto a discrete [`SkillInput`], snapping to each
/// channel's exact `step_ticks` grid so `SkillPolicy` receives valid integer channel values.
pub fn apply_arena_return_steering_ticks(
    input: &SkillInput,
    channels: &[CapabilityChannel],
    pos_xy: (f64, f64),
    root_quat_wxyz: [f64; 4],
    spread_radius: f64,
    margin_m: f64,
) -> SkillInput {
    let channel_ids: Vec<&str> = channels.iter().map(|c| c.id.as_str()).collect();
    let Some(yaw_idx) = find_yaw_rate_channel_index(&channel_ids, None) else {
        return input.clone();
    };
    let ch = &channels[yaw_idx];
    let exp = ch.scale_exp.clamp(-6, 0);
    let denom = DENOM[(-exp) as usize];
    let bounds: Vec<(f64, f64)> = channels
        .iter()
        .map(|c| {
            let e = c.scale_exp.clamp(-6, 0);
            let d = DENOM[(-e) as usize];
            (c.min_ticks as f64 / d, c.max_ticks as f64 / d)
        })
        .collect();
    let exps: Vec<i32> = channels.iter().map(|c| c.scale_exp.clamp(-6, 0)).collect();
    let phys_cmd: Vec<f64> = channels
        .iter()
        .map(|c| {
            let e = c.scale_exp.clamp(-6, 0);
            let d = DENOM[(-e) as usize];
            let t = input
                .channels
                .iter()
                .find(|v| v.channel_id == c.id)
                .map_or(c.default_ticks, |v| v.value_ticks);
            t as f64 / d
        })
        .collect();
    let steered = apply_arena_return_steering(
        &phys_cmd,
        &channel_ids,
        &bounds,
        Some(&exps),
        pos_xy,
        root_quat_wxyz,
        spread_radius,
        margin_m,
        None,
    );
    let steered_ticks = snap_ticks_to_grid(steered[yaw_idx] * denom, ch);
    let mut out = input.clone();
    for item in &mut out.channels {
        if item.channel_id == ch.id {
            item.value_ticks = steered_ticks;
        }
    }
    out
}
