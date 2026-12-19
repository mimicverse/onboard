// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Declarative `simulation_test` schema parsing, fail-closed validation, and capability matching.
//!
//! Shared by `onboard-sim-engine` and `robot-app` (`feature = "simulation"`).

use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};
use serde_json::{Value, json};

use crate::rng::Rng64;

pub const DEFAULT_SECONDARY_CHANNEL_SCALE: f64 = 0.25;
pub const DEFAULT_TERTIARY_CHANNEL_SCALE: f64 = 0.35;
pub const DEFAULT_PRIMARY_POSITIVE_BIAS: f64 = 0.82;
pub const DEFAULT_MAX_PUSH_FORCE_N: f64 = 40.0;
pub const DEFAULT_MAX_PUSH_ATTEMPTS: u32 = 3;
pub const DEFAULT_RETRY_AFTER_S: f64 = 0.7;
pub const DEFAULT_RETRY_SCALE: f64 = 1.35;
pub const DEFAULT_WARMUP_S: f64 = 0.3;
pub const DEFAULT_MIN_SPEED_FRACTION: f64 = 0.35;
pub const DEFAULT_MAX_SPEED_FRACTION: f64 = 0.85;
pub const DEFAULT_OBSERVE_SETTLED_S: f64 = 1.2;
pub const DEFAULT_OBSERVE_TIMEOUT_S: f64 = 1.5;
pub const DEFAULT_PROTECT_WINDOW_S: f64 = 1.6;

/// Integer-lattice bounds for one continuous skill command channel.
#[derive(Clone, Debug, Eq, PartialEq, Serialize, Deserialize)]
pub struct CapabilityChannel {
    pub id: String,
    pub min_ticks: i64,
    pub max_ticks: i64,
    pub origin_ticks: i64,
    pub default_ticks: i64,
    pub step_ticks: i64,
    #[serde(default)]
    pub scale_exp: i32,
}

/// Declarative capability summary for one installed continuous skill.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ContinuousCapability {
    pub skill_id: String,
    pub completion_kind: String,
    pub entry_gravity: Option<[f64; 3]>,
    pub channels: Vec<CapabilityChannel>,
}

/// One validated scenario entry inside a skill's `simulation_test.scenarios` array.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SimTestScenario {
    pub kind: String,
    pub label: Option<String>,
    pub weight: f64,
    pub delay_s: (f64, f64),
    pub duration_s: (f64, f64),
    pub impulse_weight_ratio: (f64, f64),
    pub retry_after_s: f64,
    pub retry_delay_s: (f64, f64),
    pub retry_scale: f64,
    pub warmup_s: f64,
    pub min_speed_fraction: f64,
    pub max_speed_fraction: f64,
    pub positive_direction_bias: f64,
    pub max_force_n: f64,
    pub max_push_attempts: u32,
    pub secondary_channel_scale: f64,
    pub tertiary_channel_scale: f64,
    pub channel_scales: BTreeMap<String, f64>,
    pub req_completion_kind: Option<String>,
    pub req_posture_compatible: bool,
}

impl SimTestScenario {
    /// Returns `true` when this scenario requires matching a continuous capability skill.
    pub fn requires_capability(&self) -> bool {
        self.kind == "capability_locomotion_disturbance" || self.req_completion_kind.is_some()
    }

    /// Returns the human-readable scenario label, falling back to `kind`.
    pub fn display_label(&self) -> &str {
        self.label.as_deref().unwrap_or(self.kind.as_str())
    }
}

/// Validated skill-owned `simulation_test` specification (zero hardcoded skill IDs).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SimTestSpec {
    pub observe_settled_s: f64,
    pub observe_timeout_s: f64,
    pub protect_timeout_s: f64,
    pub auto_reset: bool,
    pub has_safety_reflex: bool,
    pub arming_gravity: Option<[f64; 3]>,
    pub arming_max_tilt_rad: Option<f64>,
    pub scenarios: Vec<SimTestScenario>,
}

/// Scene-level catalog of skill `simulation_test` specs and continuous capabilities.
#[derive(Clone, Debug, PartialEq)]
pub struct SceneTestCatalog {
    pub robot_mass_kg: f64,
    pub tests: BTreeMap<String, SimTestSpec>,
    pub capabilities: Vec<ContinuousCapability>,
}

/// Live Slot-0 `simulation_test` telemetry projected into SSE snapshots.
#[derive(Clone, Debug, PartialEq)]
pub struct SimTestStatus {
    pub active: bool,
    pub skill_id: String,
    pub scenario: String,
    pub phase: String,
    pub episode: u64,
    pub push_seq: u64,
    pub push_force_n: f64,
}

impl SimTestStatus {
    pub fn to_json(&self) -> Value {
        json!({
            "active": self.active,
            "skill_id": self.skill_id,
            "scenario": self.scenario,
            "phase": self.phase,
            "episode": self.episode,
            "push_seq": self.push_seq,
            "push_force_n": (self.push_force_n * 10.0).round() / 10.0,
        })
    }
}

/// Computes the angle in radians between two non-zero 3D vectors (returns `PI` on degenerate input).
pub fn tilt_rad(a: [f64; 3], b: [f64; 3]) -> f64 {
    let na = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt();
    let nb = (b[0] * b[0] + b[1] * b[1] + b[2] * b[2]).sqrt();
    if !na.is_finite() || !nb.is_finite() || na < 1e-6 || nb < 1e-6 {
        return std::f64::consts::PI;
    }
    let dot = (a[0] * b[0] + a[1] * b[1] + a[2] * b[2]) / (na * nb);
    dot.clamp(-1.0, 1.0).acos()
}

/// Filters `caps` to all continuous skills satisfying `sc`'s declarative capability predicate.
///
/// Fails closed when `req_posture_compatible` is true and any of `entry_gravity`,
/// `arming_gravity`, or `arming_max_tilt_rad` is missing.
pub fn match_scenario_capabilities<'a>(
    sc: &SimTestScenario,
    spec: &SimTestSpec,
    caps: &'a [ContinuousCapability],
) -> Vec<&'a ContinuousCapability> {
    if !sc.requires_capability() {
        return Vec::new();
    }
    let req_kind = sc.req_completion_kind.as_deref().unwrap_or("continuous");
    caps.iter()
        .filter(|c| {
            if c.completion_kind != req_kind {
                return false;
            }
            if !sc.req_posture_compatible {
                return true;
            }
            match (
                c.entry_gravity,
                spec.arming_gravity,
                spec.arming_max_tilt_rad,
            ) {
                (Some(entry_g), Some(arm_g), Some(max_tilt)) => {
                    tilt_rad(entry_g, arm_g) <= max_tilt
                }
                _ => false,
            }
        })
        .collect()
}

/// Samples one eligible scenario (weighted by `weight`) and matching continuous capability.
///
/// Fails closed with `Err("no_eligible_scenario")` if no scenario has eligible capabilities.
pub fn pick_scenario<'a>(
    spec: &'a SimTestSpec,
    caps: &'a [ContinuousCapability],
    rng: &mut Rng64,
) -> Result<(&'a SimTestScenario, Option<&'a ContinuousCapability>), &'static str> {
    let mut eligible: Vec<(&SimTestScenario, Vec<&ContinuousCapability>)> = Vec::new();
    for sc in &spec.scenarios {
        if sc.requires_capability() {
            let cands = match_scenario_capabilities(sc, spec, caps);
            if !cands.is_empty() {
                eligible.push((sc, cands));
            }
        } else {
            eligible.push((sc, Vec::new()));
        }
    }
    if eligible.is_empty() {
        return Err("no_eligible_scenario");
    }
    let total_w: f64 = eligible.iter().map(|(s, _)| s.weight.max(0.0)).sum();
    let mut draw = rng.unit() * total_w.max(1e-9);
    for (sc, cands) in &eligible {
        draw -= sc.weight.max(0.0);
        if draw <= 0.0 {
            let matched = if cands.is_empty() {
                None
            } else {
                let idx = (rng.next_u64() as usize) % cands.len();
                Some(cands[idx])
            };
            return Ok((sc, matched));
        }
    }
    let (sc, cands) = eligible.last().expect("non-empty eligible scenarios");
    let matched = cands.first().copied();
    Ok((sc, matched))
}

fn parse_pair(val: Option<&Value>, require_nonneg: bool) -> Result<(f64, f64), String> {
    let arr = val
        .and_then(Value::as_array)
        .ok_or_else(|| "expected 2-element numeric array".to_owned())?;
    if arr.len() != 2 {
        return Err("expected 2-element numeric array".to_owned());
    }
    let a = arr[0]
        .as_f64()
        .ok_or_else(|| "range element 0 must be numeric".to_owned())?;
    let b = arr[1]
        .as_f64()
        .ok_or_else(|| "range element 1 must be numeric".to_owned())?;
    if !a.is_finite() || !b.is_finite() || a > b {
        return Err(format!("invalid numeric range [{a}, {b}]"));
    }
    if require_nonneg && a < 0.0 {
        return Err(format!("range lower bound must be >= 0, got {a}"));
    }
    Ok((a, b))
}

fn f64_or(v: &Value, key: &str, fallback: f64) -> f64 {
    v.get(key)
        .and_then(Value::as_f64)
        .filter(|x| x.is_finite())
        .unwrap_or(fallback)
}

fn vec3_opt(val: Option<&Value>) -> Option<[f64; 3]> {
    let arr = val?.as_array()?;
    if arr.len() != 3 {
        return None;
    }
    let v = [arr[0].as_f64()?, arr[1].as_f64()?, arr[2].as_f64()?];
    let norm_sq = v[0] * v[0] + v[1] * v[1] + v[2] * v[2];
    (v.iter().all(|x| x.is_finite()) && norm_sq > 1e-12).then_some(v)
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum ParseMode {
    Strict,
    LenientCatalog,
}

fn parse_scenario_entry(sc: &Value) -> Result<SimTestScenario, String> {
    let kind = sc
        .get("kind")
        .and_then(Value::as_str)
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .ok_or_else(|| "scenario missing non-empty kind".to_owned())?
        .to_owned();
    let weight = sc
        .get("weight")
        .and_then(Value::as_f64)
        .filter(|w| w.is_finite() && *w > 0.0)
        .ok_or_else(|| format!("scenario '{kind}' weight must be positive finite"))?;
    let max_force_n = match sc.get("max_force_n") {
        Some(v) => v
            .as_f64()
            .filter(|x| x.is_finite() && *x > 0.0)
            .ok_or_else(|| format!("scenario '{kind}' max_force_n must be positive finite"))?,
        None => DEFAULT_MAX_PUSH_FORCE_N,
    };
    let max_push_attempts = match sc.get("max_push_attempts") {
        Some(v) => {
            let n = v
                .as_u64()
                .ok_or_else(|| format!("scenario '{kind}' max_push_attempts must be integer"))?;
            if n < 1 || n > u64::from(u32::MAX) {
                return Err(format!("scenario '{kind}' max_push_attempts must be >= 1"));
            }
            n as u32
        }
        None => DEFAULT_MAX_PUSH_ATTEMPTS,
    };
    let warmup_s = match sc.get("warmup_s") {
        Some(v) => v
            .as_f64()
            .filter(|x| x.is_finite() && *x >= 0.0)
            .ok_or_else(|| format!("scenario '{kind}' warmup_s must be finite >= 0"))?,
        None => DEFAULT_WARMUP_S,
    };
    let delay_s = parse_pair(sc.get("delay_s"), true)
        .map_err(|e| format!("scenario '{kind}' delay_s: {e}"))?;
    let duration_s = parse_pair(sc.get("duration_s"), true)
        .map_err(|e| format!("scenario '{kind}' duration_s: {e}"))?;
    let retry_delay_s = parse_pair(sc.get("retry_delay_s"), true)
        .map_err(|e| format!("scenario '{kind}' retry_delay_s: {e}"))?;
    let impulse_weight_ratio = parse_pair(sc.get("impulse_weight_ratio"), true)
        .map_err(|e| format!("scenario '{kind}' impulse_weight_ratio: {e}"))?;
    let retry_after_s = match sc.get("retry_after_s") {
        Some(v) => v
            .as_f64()
            .filter(|x| x.is_finite() && *x > 0.0)
            .ok_or_else(|| format!("scenario '{kind}' retry_after_s must be positive finite"))?,
        None => DEFAULT_RETRY_AFTER_S,
    };
    let retry_scale = match sc.get("retry_scale") {
        Some(v) => v
            .as_f64()
            .filter(|x| x.is_finite() && *x > 0.0)
            .ok_or_else(|| format!("scenario '{kind}' retry_scale must be positive finite"))?,
        None => DEFAULT_RETRY_SCALE,
    };

    let mut channel_scales = BTreeMap::new();
    if let Some(obj) = sc.get("channel_scales").and_then(Value::as_object) {
        for (k, v) in obj {
            let f = v
                .as_f64()
                .filter(|x| x.is_finite() && *x >= 0.0)
                .ok_or_else(|| format!("scenario '{kind}' channel_scales[{k}] must be >= 0"))?;
            channel_scales.insert(k.clone(), f);
        }
    }

    let positive_direction_bias =
        f64_or(sc, "positive_direction_bias", DEFAULT_PRIMARY_POSITIVE_BIAS).clamp(0.0, 1.0);
    Ok(SimTestScenario {
        kind,
        label: sc
            .get("label")
            .and_then(Value::as_str)
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .map(str::to_owned),
        weight,
        delay_s,
        duration_s,
        impulse_weight_ratio,
        retry_after_s,
        retry_delay_s,
        retry_scale,
        warmup_s,
        min_speed_fraction: f64_or(sc, "min_speed_fraction", DEFAULT_MIN_SPEED_FRACTION),
        max_speed_fraction: f64_or(sc, "max_speed_fraction", DEFAULT_MAX_SPEED_FRACTION),
        positive_direction_bias,
        max_force_n,
        max_push_attempts,
        secondary_channel_scale: f64_or(
            sc,
            "secondary_channel_scale",
            DEFAULT_SECONDARY_CHANNEL_SCALE,
        ),
        tertiary_channel_scale: f64_or(
            sc,
            "tertiary_channel_scale",
            DEFAULT_TERTIARY_CHANNEL_SCALE,
        ),
        channel_scales,
        req_completion_kind: sc
            .pointer("/requires/completion_kind")
            .and_then(Value::as_str)
            .map(str::to_owned),
        req_posture_compatible: sc
            .pointer("/requires/posture_compatible_with_arming")
            .and_then(Value::as_bool)
            .unwrap_or(false),
    })
}

fn parse_nonneg_episode_field(
    ep: &Value,
    key: &str,
    default_val: f64,
    mode: ParseMode,
) -> Result<f64, String> {
    match mode {
        ParseMode::Strict => match ep.get(key) {
            Some(v) => v
                .as_f64()
                .filter(|x| x.is_finite() && *x >= 0.0)
                .ok_or_else(|| format!("episode.{key} must be finite >= 0")),
            None => Ok(default_val),
        },
        ParseMode::LenientCatalog => Ok(f64_or(ep, key, default_val).max(0.0)),
    }
}

fn parse_episode_arming(
    ep: &Value,
    spec_obj: &Value,
    raw_wrapper: &Value,
    scenarios: Vec<SimTestScenario>,
    mode: ParseMode,
) -> Result<SimTestSpec, String> {
    let observe_settled_s =
        parse_nonneg_episode_field(ep, "observe_settled_s", DEFAULT_OBSERVE_SETTLED_S, mode)?;
    let observe_timeout_s =
        parse_nonneg_episode_field(ep, "observe_timeout_s", DEFAULT_OBSERVE_TIMEOUT_S, mode)?;
    let protect_timeout_s = ep
        .get("protect_timeout_s")
        .or_else(|| spec_obj.pointer("/arming/protect_timeout_s"))
        .and_then(Value::as_f64)
        .filter(|v| v.is_finite() && *v > 0.0)
        .unwrap_or(DEFAULT_PROTECT_WINDOW_S);
    let auto_reset = ep
        .get("auto_reset")
        .and_then(Value::as_bool)
        .unwrap_or(true);

    let arming_obj = spec_obj
        .get("arming")
        .or_else(|| raw_wrapper.pointer("/safety_reflex/arming"));
    let arming_gravity = arming_obj.and_then(|a| vec3_opt(a.get("gravity_target")));
    let arming_max_tilt_rad = arming_obj
        .and_then(|a| a.get("max_tilt_rad"))
        .and_then(Value::as_f64)
        .filter(|v| v.is_finite() && *v > 0.0);

    Ok(SimTestSpec {
        observe_settled_s,
        observe_timeout_s,
        protect_timeout_s,
        auto_reset,
        has_safety_reflex: arming_obj.is_some(),
        arming_gravity,
        arming_max_tilt_rad,
        scenarios,
    })
}

fn parse_sim_test_spec_with_mode(
    raw: &Value,
    mode: ParseMode,
) -> Result<Option<SimTestSpec>, String> {
    let spec_obj = match raw.get("simulation_test") {
        Some(Value::Null) => return Ok(None),
        Some(inner) => inner,
        None => raw,
    };
    if spec_obj.is_null() {
        return Ok(None);
    }
    let Some(ep) = spec_obj.get("episode").filter(|v| v.is_object()) else {
        return Ok(None);
    };
    let Some(sc_arr) = spec_obj.get("scenarios").and_then(Value::as_array) else {
        return Ok(None);
    };
    if sc_arr.is_empty() {
        return Ok(None);
    }

    let scenarios = match mode {
        ParseMode::Strict => sc_arr
            .iter()
            .map(parse_scenario_entry)
            .collect::<Result<Vec<_>, _>>()?,
        ParseMode::LenientCatalog => sc_arr
            .iter()
            .filter_map(|sc| parse_scenario_entry(sc).ok())
            .collect(),
    };
    if scenarios.is_empty() {
        return Ok(None);
    }

    parse_episode_arming(ep, spec_obj, raw, scenarios, mode).map(Some)
}

/// Strictly parses and validates one skill's `simulation_test` JSON block (fail-closed on invalid fields).
///
/// Accepts either a skill/profile wrapper containing `"simulation_test"` or a direct `simulation_test` object.
pub fn parse_sim_test_spec(raw: &Value) -> Result<Option<SimTestSpec>, String> {
    parse_sim_test_spec_with_mode(raw, ParseMode::Strict)
}

/// Parses declarative scene `simulation_tests`, `continuous_capabilities`, and `robot_mass_kg`.
///
/// Fails closed (`None`) when `robot_mass_kg` is missing/invalid; invalid individual scenarios are
/// dropped rather than silently clamped to fabricated defaults.
pub fn parse_scene_test_catalog(payload: &Value) -> Option<SceneTestCatalog> {
    let robot_mass_kg = payload
        .get("robot_mass_kg")
        .and_then(Value::as_f64)
        .filter(|v| v.is_finite() && *v > 0.1)?;

    let mut capabilities = Vec::new();
    for item in payload
        .get("continuous_capabilities")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
    {
        let Some(sid) = item.get("skill_id").and_then(Value::as_str) else {
            continue;
        };
        let channels = item
            .get("channels")
            .and_then(Value::as_array)
            .into_iter()
            .flatten()
            .filter_map(|c| {
                let origin_ticks = c.get("origin_ticks").and_then(Value::as_i64).unwrap_or(0);
                let step_ticks = c
                    .get("step_ticks")
                    .and_then(Value::as_i64)
                    .filter(|&s| s > 0)
                    .unwrap_or(1);
                let scale_exp = c
                    .get("scale_exp")
                    .and_then(Value::as_i64)
                    .and_then(|v| i32::try_from(v).ok())
                    .filter(|e| (-6..=0).contains(e))
                    .unwrap_or(0);
                let min_ticks = c.get("min_ticks").and_then(Value::as_i64).unwrap_or(0);
                let max_ticks = c.get("max_ticks").and_then(Value::as_i64).unwrap_or(0);
                if min_ticks > max_ticks {
                    return None;
                }
                Some(CapabilityChannel {
                    id: c.get("id")?.as_str()?.to_owned(),
                    min_ticks,
                    max_ticks,
                    origin_ticks,
                    default_ticks: c
                        .get("default_ticks")
                        .and_then(Value::as_i64)
                        .unwrap_or(origin_ticks),
                    step_ticks,
                    scale_exp,
                })
            })
            .collect();
        capabilities.push(ContinuousCapability {
            skill_id: sid.to_owned(),
            completion_kind: item
                .get("completion_kind")
                .and_then(Value::as_str)
                .unwrap_or("continuous")
                .to_owned(),
            entry_gravity: vec3_opt(item.get("entry_gravity")),
            channels,
        });
    }

    let mut tests = BTreeMap::new();
    for (sid, raw) in payload
        .get("simulation_tests")
        .and_then(Value::as_object)
        .into_iter()
        .flatten()
    {
        if let Ok(Some(spec)) = parse_sim_test_spec_with_mode(raw, ParseMode::LenientCatalog) {
            tests.insert(sid.clone(), spec);
        }
    }

    Some(SceneTestCatalog {
        robot_mass_kg,
        tests,
        capabilities,
    })
}
