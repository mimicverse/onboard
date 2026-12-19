// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Multi-robot `SharedPolicyCatalog` and `CompanionBrain` backed directly by
//! `onboard-robot-control-policy` (`SkillPolicy` + `ReflexPolicy` + `FallReflexRuntime`).
//!
//! Shares ONE `Arc<SkillPolicy>` / `Arc<ReflexPolicy>` per skill across ALL companions —
//! zero duplicated ONNX, contract, observation-ring, or fall-reflex math.

use std::{
    collections::BTreeMap,
    path::{Path, PathBuf},
    sync::Arc,
};

use anyhow::{Context, Result, ensure};
use onboard_hardware_sdk::hal_rt::MAX_GIMBAL_AXES;
use onboard_robot_control_policy::{
    EntryGate, EntryPoseSpec, EvaluationFailureKind, Joint, JointGoalRange, PolicyIoContract,
    PreloadedSafetyReflex, ReflexPolicy, ReflexSpec, Runtime, SafetyReflexIoContract,
    SkillChannelSpec, SkillPolicy,
};
use onboard_robot_control_sdk::{SkillChannelValue, SkillInput};
use onboard_sim_scenario::{
    CapabilityChannel, ContinuousCapability, SimTestSpec, parse_sim_test_spec,
};
use serde_json::{Map, Value, json};

use crate::{
    config::SimulationBundle,
    contracts::{
        NormalizedEntryPose, normalize_entry_pose, read_regular_nofollow,
        verify_file_sha256_nofollow,
    },
};

const MAX_MODEL_JSON_BYTES: u64 = 16 * 1024 * 1024;

/// Per-skill actuation & contact profile extracted from `simulation_bundle`.
#[derive(Clone, Debug)]
pub struct SkillActuationProfile {
    pub kp_gain: f64,
    pub kd_gain: f64,
    pub voltage_v: f64,
    pub delay_steps: usize,
    pub ccd_iterations: i32,
    pub multi_ccd: bool,
}

impl SkillActuationProfile {
    pub fn from_json(
        act: &Value,
        base_vin: f64,
        base_ccd_iterations: i32,
        base_multi_ccd: bool,
    ) -> Result<Self> {
        let obj = act
            .as_object()
            .context("skill actuation block must be a JSON object")?;
        let kp_gain = obj
            .get("kp_gain")
            .and_then(Value::as_f64)
            .context("skill actuation missing kp_gain")?;
        let kd_gain = obj
            .get("kd_gain")
            .and_then(Value::as_f64)
            .context("skill actuation missing kd_gain")?;
        let voltage_v = obj
            .get("voltage_v")
            .and_then(Value::as_f64)
            .unwrap_or(base_vin);
        let delay_steps = obj.get("delay_steps").and_then(Value::as_u64).unwrap_or(0) as usize;
        let ccd_iterations = obj
            .get("ccd_iterations")
            .and_then(Value::as_i64)
            .map(|v| v as i32)
            .unwrap_or(base_ccd_iterations);
        let multi_ccd = obj
            .get("multi_ccd")
            .and_then(Value::as_bool)
            .unwrap_or(base_multi_ccd);
        Ok(Self {
            kp_gain,
            kd_gain,
            voltage_v,
            delay_steps,
            ccd_iterations,
            multi_ccd,
        })
    }
}

/// One shared preloaded continuous skill policy (reused across all companions via `Arc`).
pub struct SharedContinuousSkill {
    pub skill_id: String,
    pub policy: Arc<SkillPolicy>,
    pub capability: ContinuousCapability,
    pub default_input: SkillInput,
    pub origin_input: SkillInput,
    pub entry_q: Vec<f64>,
    pub entry_xyz: [f64; 3],
    pub entry_quat: [f64; 4],
    pub actuation: SkillActuationProfile,
    pub simulation_test: Option<SimTestSpec>,
}

/// Zero-overhead step evaluator for [`SharedReflexSkill`], implemented by production
/// [`ReflexPolicy`] (ONNX Runtime) and deterministic test policies.
pub trait ReflexStepEvaluator: Send + Sync {
    fn evaluate_direct(
        &self,
        snapshot: &[f64],
        out_positions: &mut [f64],
        out_raw: &mut [f64],
    ) -> std::result::Result<(), EvaluationFailureKind>;
}

impl ReflexStepEvaluator for ReflexPolicy {
    fn evaluate_direct(
        &self,
        snapshot: &[f64],
        out_positions: &mut [f64],
        out_raw: &mut [f64],
    ) -> std::result::Result<(), EvaluationFailureKind> {
        ReflexPolicy::evaluate_direct(self, snapshot, out_positions, out_raw)
    }
}

/// One shared preloaded safety-reflex policy (reused across all companions via `Arc`).
pub struct SharedReflexSkill {
    pub skill_id: String,
    pub evaluator: Arc<dyn ReflexStepEvaluator>,
    pub preloaded_template: PreloadedSafetyReflex,
    pub spec: ReflexSpec,
    pub period_s: f64,
    pub actuation: SkillActuationProfile,
    pub simulation_test: Option<SimTestSpec>,
}

/// Shared catalog of warmed `SkillPolicy` and `ReflexPolicy` objects for multi-robot companions.
pub struct SharedPolicyCatalog {
    pub reflex: Option<SharedReflexSkill>,
    pub continuous_skills: BTreeMap<String, SharedContinuousSkill>,
    pub capabilities: Vec<ContinuousCapability>,
}

/// Topology metadata needed to bind ONNX policies cleanly against compiled `MjModel`.
pub struct PolicyBindTopology<'a> {
    pub body_joint_names: &'a [String],
    pub body_limits_rad: &'a [(f64, f64)],
    pub head_joint_names: &'a [String],
    pub head_limits_rad: &'a [(f64, f64)],
    pub head_hal_slots: &'a [usize],
    pub head_present_mask: u8,
    pub base_vin: f64,
    pub base_ccd_iterations: i32,
    pub base_multi_ccd: bool,
}

pub(crate) fn resolve_bundle_skills_map(
    skills_dir: &Path,
    simulation_bundle: Option<&SimulationBundle>,
) -> Result<BTreeMap<String, Value>> {
    if let Some(bundle) = simulation_bundle
        && !bundle.skills.is_empty()
    {
        return Ok(bundle
            .skills
            .iter()
            .filter(|(_, v)| v.is_object())
            .map(|(k, v)| (k.clone(), v.clone()))
            .collect());
    }
    let candidates = [
        skills_dir.join("control-manifest.json"),
        skills_dir.join("skills").join("control-manifest.json"),
    ];
    let Some(mf_path) = candidates.into_iter().find(|p| p.is_file()) else {
        return Ok(BTreeMap::new());
    };
    let mf_bytes = read_regular_nofollow(&mf_path, MAX_MODEL_JSON_BYTES)?;
    let mf: Value = serde_json::from_slice(&mf_bytes)?;
    let base_dir = mf_path.parent().unwrap_or(skills_dir);
    let mut out = BTreeMap::new();
    for item in mf
        .get("policies")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
    {
        let Some(sid) = item
            .get("policy_id")
            .and_then(Value::as_str)
            .map(str::trim)
            .filter(|s| !s.is_empty())
        else {
            continue;
        };
        let sdir = [
            skills_dir.join("skills").join(sid),
            skills_dir.join(sid),
            base_dir.join("skills").join(sid),
            base_dir.join(sid),
        ]
        .into_iter()
        .find(|p| p.is_dir());
        let Some(sdir) = sdir else {
            continue;
        };
        let prof_bytes =
            read_regular_nofollow(&sdir.join("control_profile.json"), MAX_MODEL_JSON_BYTES)?;
        let prof: Value = serde_json::from_slice(&prof_bytes)?;
        let pose_path = sdir.join("entry_pose.json");
        let norm_pose = if pose_path.is_file() {
            let pb = read_regular_nofollow(&pose_path, MAX_MODEL_JSON_BYTES)?;
            serde_json::from_slice::<Value>(&pb)
                .ok()
                .and_then(|v| normalize_entry_pose(&v))
                .map(|p| {
                    serde_json::json!({
                        "joint_positions_rad": p.joint_positions_rad,
                        "root_position_m": p.root_position_m,
                        "root_orientation_wxyz": p.root_orientation_wxyz,
                        "projected_gravity": p.projected_gravity,
                    })
                })
        } else {
            None
        };
        let resolve_member = |rel: &str| -> PathBuf {
            let direct = base_dir.join(rel);
            if direct.is_file() {
                direct
            } else {
                skills_dir.join(rel)
            }
        };
        let model_path = item
            .get("model_path")
            .and_then(Value::as_str)
            .map(|r| resolve_member(r).to_string_lossy().into_owned());
        let contract_path = item
            .get("contract_path")
            .and_then(Value::as_str)
            .map(|r| resolve_member(r).to_string_lossy().into_owned());
        out.insert(
            sid.to_owned(),
            serde_json::json!({
                "skill_id": sid,
                "completion_kind": prof.get("completion_kind").cloned().unwrap_or(Value::String(String::new())),
                "model_path": model_path,
                "model_sha256": item.get("model_sha256").cloned().unwrap_or(Value::Null),
                "contract_path": contract_path,
                "contract_sha256": item.get("contract_sha256").cloned().unwrap_or(Value::Null),
                "entry_pose": norm_pose,
                "channels": item.get("channels").cloned().unwrap_or(Value::Array(Vec::new())),
                "actuation": prof.get("actuation").cloned().unwrap_or(Value::Null),
                "safety_reflex": item.get("safety_reflex").cloned().unwrap_or(Value::Null),
                "simulation_test": prof.get("simulation_test").cloned().unwrap_or(Value::Null),
            }),
        );
    }
    Ok(out)
}

impl SharedPolicyCatalog {
    /// Loads and warms all continuous skills and optional safety reflex via `onboard-robot-control-policy`.
    pub fn load(
        ort_library_path: &Path,
        skills_dir: &Path,
        simulation_bundle: Option<&SimulationBundle>,
        topo: &PolicyBindTopology<'_>,
    ) -> Result<Self> {
        let runtime = Runtime::open(ort_library_path).with_context(|| {
            format!(
                "open ONNX Runtime library at {}",
                ort_library_path.display()
            )
        })?;
        let skills_map = resolve_bundle_skills_map(skills_dir, simulation_bundle)?;

        let mut gimbal_joints_hal: [Option<String>; MAX_GIMBAL_AXES] = [None, None, None];
        let mut gimbal_limits_hal: [Option<[f64; 2]>; MAX_GIMBAL_AXES] = [None, None, None];
        for (p_idx, &hal_slot) in topo.head_hal_slots.iter().enumerate() {
            if hal_slot < MAX_GIMBAL_AXES
                && p_idx < topo.head_joint_names.len()
                && p_idx < topo.head_limits_rad.len()
            {
                gimbal_joints_hal[hal_slot] = Some(topo.head_joint_names[p_idx].clone());
                let (lo, hi) = topo.head_limits_rad[p_idx];
                gimbal_limits_hal[hal_slot] = Some([lo, hi]);
            }
        }
        let body_limits_arr: Vec<[f64; 2]> = topo
            .body_limits_rad
            .iter()
            .map(|&(lo, hi)| [lo, hi])
            .collect();

        let mut reflex: Option<SharedReflexSkill> = None;
        for (sid, item) in &skills_map {
            let Some(raw_reflex) = item.get("safety_reflex").filter(|v| v.is_object()) else {
                continue;
            };
            let spec: ReflexSpec = serde_json::from_value(raw_reflex.clone())
                .with_context(|| format!("parse safety_reflex spec for {sid}"))?;
            let model_path = PathBuf::from(
                item.get("model_path")
                    .and_then(Value::as_str)
                    .with_context(|| format!("reflex skill {sid} missing model_path"))?,
            );
            let model_sha = item
                .get("model_sha256")
                .and_then(Value::as_str)
                .with_context(|| format!("reflex skill {sid} missing model_sha256"))?;
            let contract_path = PathBuf::from(
                item.get("contract_path")
                    .and_then(Value::as_str)
                    .with_context(|| format!("reflex skill {sid} missing contract_path"))?,
            );
            let contract_sha = item
                .get("contract_sha256")
                .and_then(Value::as_str)
                .with_context(|| format!("reflex skill {sid} missing contract_sha256"))?;
            let contract_bytes = verify_file_sha256_nofollow(
                &contract_path,
                contract_sha,
                &format!("{sid}.contract_path"),
                MAX_MODEL_JSON_BYTES,
            )?;
            let contract: SafetyReflexIoContract = serde_json::from_slice(&contract_bytes)
                .with_context(|| format!("parse SafetyReflexIoContract for {sid}"))?;
            ensure!(
                contract.sha256 == model_sha,
                "reflex {sid} contract sha256 differs from bundle model_sha256"
            );
            let verified = ReflexPolicy::verify_onnx_file(&model_path, &contract, &spec)
                .with_context(|| format!("verify reflex ONNX for {sid}"))?;
            let policy = ReflexPolicy::load_verified(
                &runtime,
                &verified,
                &contract,
                &spec,
                topo.body_joint_names,
                &body_limits_arr,
                &gimbal_joints_hal,
                &gimbal_limits_hal,
                None,
            )
            .with_context(|| format!("load ReflexPolicy for {sid}"))?;
            let period_s = (policy.layout().period_ns as f64) * 1e-9;
            let actuation = SkillActuationProfile::from_json(
                &item["actuation"],
                topo.base_vin,
                topo.base_ccd_iterations,
                topo.base_multi_ccd,
            )?;
            let simulation_test = parse_sim_test_spec(item)
                .map_err(|e| anyhow::anyhow!("invalid simulation_test for {sid}: {e}"))?;
            let active_mask = policy.bound_axes().body_mask_u32();
            let preloaded_template = PreloadedSafetyReflex::from_policy(
                &policy,
                spec.clone(),
                active_mask,
                topo.head_present_mask,
                1.0,
                1.0,
            );
            reflex = Some(SharedReflexSkill {
                skill_id: sid.clone(),
                evaluator: Arc::new(policy),
                preloaded_template,
                spec,
                period_s,
                actuation,
                simulation_test,
            });
            break;
        }

        let joints_binding: Vec<Joint<'_>> = topo
            .body_joint_names
            .iter()
            .map(|n| Joint {
                model_joint: n.as_str(),
                body_joint: n.as_str(),
            })
            .collect();
        let goal_ranges: Vec<JointGoalRange<'_>> = topo
            .body_joint_names
            .iter()
            .zip(topo.body_limits_rad)
            .map(|(n, &(lo, hi))| JointGoalRange {
                body_joint: n.as_str(),
                limits_rad: [lo, hi],
            })
            .collect();

        let mut continuous_skills = BTreeMap::new();
        let mut capabilities = Vec::new();
        for (sid, item) in &skills_map {
            if item.get("completion_kind").and_then(Value::as_str) != Some("continuous") {
                continue;
            }
            let Some(raw_channels) = item
                .get("channels")
                .and_then(Value::as_array)
                .filter(|a| !a.is_empty())
            else {
                continue;
            };
            let Some(entry_pose) = item.get("entry_pose").and_then(normalize_entry_pose) else {
                continue;
            };
            let model_path = PathBuf::from(
                item.get("model_path")
                    .and_then(Value::as_str)
                    .with_context(|| format!("continuous skill {sid} missing model_path"))?,
            );
            let model_sha = item
                .get("model_sha256")
                .and_then(Value::as_str)
                .with_context(|| format!("continuous skill {sid} missing model_sha256"))?;
            let contract_path = PathBuf::from(
                item.get("contract_path")
                    .and_then(Value::as_str)
                    .with_context(|| format!("continuous skill {sid} missing contract_path"))?,
            );
            let contract_sha = item
                .get("contract_sha256")
                .and_then(Value::as_str)
                .with_context(|| format!("continuous skill {sid} missing contract_sha256"))?;

            let contract_bytes = verify_file_sha256_nofollow(
                &contract_path,
                contract_sha,
                &format!("{sid}.contract_path"),
                MAX_MODEL_JSON_BYTES,
            )?;
            let contract: PolicyIoContract = serde_json::from_slice(&contract_bytes)
                .with_context(|| format!("parse PolicyIoContract for {sid}"))?;
            ensure!(
                contract.sha256 == model_sha,
                "skill {sid} contract sha256 differs from bundle model_sha256"
            );
            let verified = SkillPolicy::verify_onnx_file(&model_path, &contract)
                .with_context(|| format!("verify skill ONNX for {sid}"))?;

            let channels: Vec<SkillChannelSpec> = raw_channels
                .iter()
                .map(|c| serde_json::from_value(c.clone()))
                .collect::<std::result::Result<Vec<_>, _>>()
                .with_context(|| format!("parse SkillChannelSpec for {sid}"))?;

            let entry_gate = build_channel_entry_gate(&entry_pose);
            let mut policy = runtime
                .load_channel_policy_verified(
                    &verified,
                    &contract,
                    entry_gate,
                    &channels,
                    &joints_binding,
                )
                .with_context(|| format!("load SkillPolicy for {sid}"))?;
            policy
                .tighten_goal_limits(&goal_ranges)
                .with_context(|| format!("tighten goal limits for {sid}"))?;

            let entry_q: Vec<f64> = topo
                .body_joint_names
                .iter()
                .map(|n| {
                    entry_pose
                        .joint_positions_rad
                        .get(n)
                        .copied()
                        .with_context(|| format!("entry_pose for {sid} missing joint {n}"))
                })
                .collect::<Result<Vec<_>>>()?;

            let cap_channels: Vec<CapabilityChannel> = channels
                .iter()
                .map(|ch| CapabilityChannel {
                    id: ch.id.clone(),
                    min_ticks: ch.min_ticks,
                    max_ticks: ch.max_ticks,
                    origin_ticks: ch.origin_ticks,
                    default_ticks: ch.default_ticks,
                    step_ticks: ch.step_ticks,
                    scale_exp: ch.scale_exp,
                })
                .collect();
            let default_input = SkillInput {
                channels: channels
                    .iter()
                    .map(|ch| SkillChannelValue {
                        channel_id: ch.id.clone(),
                        value_ticks: ch.default_ticks,
                    })
                    .collect(),
            };
            let origin_input = SkillInput {
                channels: channels
                    .iter()
                    .map(|ch| SkillChannelValue {
                        channel_id: ch.id.clone(),
                        value_ticks: ch.origin_ticks,
                    })
                    .collect(),
            };
            let capability = ContinuousCapability {
                skill_id: sid.clone(),
                completion_kind: "continuous".to_owned(),
                entry_gravity: Some(entry_pose.projected_gravity),
                channels: cap_channels,
            };
            let actuation = SkillActuationProfile::from_json(
                &item["actuation"],
                topo.base_vin,
                topo.base_ccd_iterations,
                topo.base_multi_ccd,
            )?;
            let simulation_test = parse_sim_test_spec(item)
                .map_err(|e| anyhow::anyhow!("invalid simulation_test for {sid}: {e}"))?;
            capabilities.push(capability.clone());
            continuous_skills.insert(
                sid.clone(),
                SharedContinuousSkill {
                    skill_id: sid.clone(),
                    policy: Arc::new(policy),
                    capability,
                    default_input,
                    origin_input,
                    entry_q,
                    entry_xyz: entry_pose.root_position_m,
                    entry_quat: entry_pose.root_orientation_wxyz,
                    actuation,
                    simulation_test,
                },
            );
        }

        Ok(Self {
            reflex,
            continuous_skills,
            capabilities,
        })
    }
}

fn build_channel_entry_gate(entry_pose: &NormalizedEntryPose) -> EntryGate {
    EntryGate {
        poses: vec![EntryPoseSpec {
            seed: None,
            projected_gravity: entry_pose.projected_gravity,
            joint_positions_rad: Some(entry_pose.joint_positions_rad.clone()),
            reset_joint_targets_rad: None,
        }],
        handoff_poses: Vec::new(),
        first_pose_only: false,
        max_joint_error_rad: 1.0,
        joint_rmse_rad: None,
        gravity_error_rad: 1.0,
        angular_speed_rad_per_s: None,
    }
}

/// Discovers UI-facing `simulation_tests` and `continuous_capabilities` metadata from
/// `simulation_bundle` (preferred) or `skills_dir` fallback.
pub fn discover_skill_test_metadata(
    simulation_bundle: Option<&SimulationBundle>,
    skills_dir: Option<&Path>,
) -> (Value, Value) {
    let mut tests = Map::new();
    let mut capabilities = Vec::new();

    let skills_map = match skills_dir {
        Some(dir) => resolve_bundle_skills_map(dir, simulation_bundle).unwrap_or_default(),
        None => simulation_bundle
            .map(|b| {
                b.skills
                    .iter()
                    .filter(|(_, v)| v.is_object())
                    .map(|(k, v)| (k.clone(), v.clone()))
                    .collect()
            })
            .unwrap_or_default(),
    };

    for (skill_id, entry) in &skills_map {
        let Some(item) = entry.as_object() else {
            continue;
        };
        if let Some(raw_test) = item.get("simulation_test").and_then(Value::as_object) {
            let mut st_map = raw_test.clone();
            if let Some(arming) = item
                .get("safety_reflex")
                .and_then(|v| v.get("arming"))
                .and_then(Value::as_object)
            {
                st_map.insert("arming".to_owned(), Value::Object(arming.clone()));
            }
            tests.insert(skill_id.clone(), Value::Object(st_map));
        }

        let is_continuous =
            item.get("completion_kind").and_then(Value::as_str) == Some("continuous");
        let channels = item.get("channels").and_then(Value::as_array);
        let proj_grav = item
            .get("entry_pose")
            .and_then(|p| p.get("projected_gravity"))
            .and_then(Value::as_array)
            .filter(|a| a.len() == 3);
        if is_continuous
            && let (Some(ch_arr), Some(pg_arr)) = (channels, proj_grav)
            && !ch_arr.is_empty()
        {
            let pg: Vec<f64> = pg_arr.iter().filter_map(Value::as_f64).collect();
            if pg.len() == 3 {
                let parsed_channels: Vec<Value> = ch_arr
                    .iter()
                    .filter_map(Value::as_object)
                    .filter_map(|c| {
                        let id = c.get("id")?.as_str()?;
                        let min_ticks = c.get("min_ticks")?.as_i64()?;
                        let max_ticks = c.get("max_ticks")?.as_i64()?;
                        let origin_ticks =
                            c.get("origin_ticks").and_then(Value::as_i64).unwrap_or(0);
                        let default_ticks = c
                            .get("default_ticks")
                            .and_then(Value::as_i64)
                            .unwrap_or(origin_ticks);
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
                        Some(json!({
                            "id": id,
                            "min_ticks": min_ticks,
                            "max_ticks": max_ticks,
                            "origin_ticks": origin_ticks,
                            "default_ticks": default_ticks,
                            "step_ticks": step_ticks,
                            "scale_exp": scale_exp,
                        }))
                    })
                    .collect();
                if !parsed_channels.is_empty() {
                    capabilities.push(json!({
                        "skill_id": skill_id,
                        "completion_kind": "continuous",
                        "entry_gravity": pg,
                        "channels": parsed_channels,
                    }));
                }
            }
        }
    }

    (Value::Object(tests), Value::Array(capabilities))
}
