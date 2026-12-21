// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Thin `robot-app` adapter over shared `onboard_robot_control_sdk::topology` (SSOT — zero
//! duplicated topology/limits parsers and zero validation drift with `robot-core`).

use std::{fs, path::Path};

use anyhow::{Context, Result, bail};
use onboard_hardware_sdk::hal_rt::GimbalAxis;
use onboard_robot_control_sdk::{
    MAX_BODY_JOINTS, MAX_GIMBAL_AXES, MotionSnapshot, PlatformInfo,
    topology::{
        DEFAULT_CONTROL_HZ, ResolvedBodyJoint, ResolvedElectricalLimits, ResolvedGimbalAxis,
        ResolvedGimbalConfig, ResolvedPlatformTopology, TopologyLoadOptions, apply_limits_bytes,
        load_topology_file, load_verified_topology_and_limits,
    },
};
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct JointLimit {
    pub min_rad: f32,
    pub max_rad: f32,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct GimbalAxisSpec {
    pub name: String,
    pub role: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub min_rad: Option<f32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub max_rad: Option<f32>,
}

impl GimbalAxisSpec {
    /// Returns the canonical hardware [`GimbalAxis`] for this spec's role.
    pub fn axis(&self) -> Option<GimbalAxis> {
        GimbalAxis::from_role(&self.role)
    }

    /// Returns the fixed HAL wire/array slot (`0 = yaw`, `1 = pitch`, `2 = roll`).
    pub fn slot(&self) -> Option<usize> {
        self.axis().map(GimbalAxis::slot)
    }
}

/// Approved robot joint topology separating primary body axes from head gimbal axes.
#[derive(Clone, Debug)]
pub struct RobotTopology {
    /// True iff loaded from an explicit authoritative `--topology` file (or trusted fixture).
    /// Manual named joint jog fails closed whenever `trusted == false`.
    pub trusted: bool,
    pub body_joint_names: Vec<String>,
    pub body_limits: Vec<Option<JointLimit>>,
    /// Fixed HAL-slot-indexed gimbal specs (`0 = yaw`, `1 = pitch`, `2 = roll`), never compacted.
    pub gimbal_axes: [Option<GimbalAxisSpec>; MAX_GIMBAL_AXES],
    pub control_hz: u32,
    /// Single-pass raw-file SHA-256 of the loaded `--topology` file.
    pub topology_sha256: Option<[u8; 32]>,
    /// Single-pass raw-file SHA-256 of the loaded `--limits` file.
    pub limits_sha256: Option<[u8; 32]>,
    /// Optional electrical & thermal limits parsed from `--limits` (`electrical_protection`).
    pub electrical_limits: Option<ResolvedElectricalLimits>,
}

impl From<ResolvedPlatformTopology> for RobotTopology {
    fn from(resolved: ResolvedPlatformTopology) -> Self {
        let body_joint_names = resolved.body_joint_names();
        let body_limits = resolved
            .body_joints
            .iter()
            .map(|j| {
                j.limits_f32()
                    .map(|[min_rad, max_rad]| JointLimit { min_rad, max_rad })
            })
            .collect();
        let gimbal_axes = std::array::from_fn(|slot| {
            resolved.gimbal.axes[slot].as_ref().map(|a| {
                let lim = a.limits_f32();
                GimbalAxisSpec {
                    name: a.name.clone(),
                    role: a.role.clone(),
                    min_rad: lim.map(|[lo, _]| lo),
                    max_rad: lim.map(|[_, hi]| hi),
                }
            })
        });
        Self {
            trusted: true,
            body_joint_names,
            body_limits,
            gimbal_axes,
            control_hz: resolved.control_hz,
            topology_sha256: Some(resolved.topology_sha256),
            limits_sha256: resolved.limits_sha256,
            electrical_limits: resolved.electrical_limits,
        }
    }
}

impl RobotTopology {
    /// Untrusted empty fallback when no `--topology` file is provided. Never infers HAL order from
    /// skills and fails closed on named manual joint jog.
    pub fn untrusted_empty() -> Self {
        Self {
            trusted: false,
            body_joint_names: Vec::new(),
            body_limits: Vec::new(),
            gimbal_axes: Default::default(),
            control_hz: DEFAULT_CONTROL_HZ,
            topology_sha256: None,
            limits_sha256: None,
            electrical_limits: None,
        }
    }

    /// Loads authoritative HAL assembly topology strictly from `--topology` + optional `--limits`
    /// via shared `onboard_robot_control_sdk::topology` (zero drift with `robot-core`).
    pub fn load(topology_path: Option<&Path>, limits_path: Option<&Path>) -> Result<Self> {
        match (topology_path, limits_path) {
            (Some(tp), lp) => {
                let resolved =
                    load_verified_topology_and_limits(tp, lp, TopologyLoadOptions::default())
                        .with_context(|| format!("load topology {}", tp.display()))?;
                Ok(Self::from(resolved))
            }
            (None, None) => Ok(Self::untrusted_empty()),
            (None, Some(lp)) => {
                bail!(
                    "--limits ({}) requires an explicit --topology file",
                    lp.display()
                );
            }
        }
    }

    /// Parses canonical `topology.json` in a single pass via `onboard_robot_control_sdk::topology`.
    pub fn load_from_file(path: &Path) -> Result<Self> {
        let resolved =
            load_topology_file(path, None).with_context(|| format!("load {}", path.display()))?;
        Ok(Self::from(resolved))
    }

    /// Intersects real per-joint and gimbal limits from canonical `limits.json` via
    /// `onboard_robot_control_sdk::topology::apply_limits_bytes`.
    pub fn apply_limits_file(&mut self, path: &Path) -> Result<()> {
        let raw_bytes = fs::read(path).with_context(|| format!("read {}", path.display()))?;
        let mut resolved = self.to_resolved_view();
        apply_limits_bytes(&mut resolved, &raw_bytes, None)
            .with_context(|| format!("apply limits {}", path.display()))?;
        let trusted = self.trusted;
        let orig_topo_sha = self.topology_sha256;
        *self = Self::from(resolved);
        self.trusted = trusted;
        self.topology_sha256 = orig_topo_sha;
        Ok(())
    }

    fn to_resolved_view(&self) -> ResolvedPlatformTopology {
        let body_joints = self
            .body_joint_names
            .iter()
            .enumerate()
            .map(|(assembly_index, name)| ResolvedBodyJoint {
                assembly_index,
                name: name.clone(),
                limits_rad: self
                    .body_joint_limit(assembly_index)
                    .map(|l| [f64::from(l.min_rad), f64::from(l.max_rad)]),
            })
            .collect();
        let axes = std::array::from_fn(|slot| {
            self.gimbal_axes[slot].as_ref().map(|a| ResolvedGimbalAxis {
                name: a.name.clone(),
                role: a.role.clone(),
                limits_rad: match (a.min_rad, a.max_rad) {
                    (Some(lo), Some(hi)) => Some([f64::from(lo), f64::from(hi)]),
                    _ => None,
                },
            })
        });
        ResolvedPlatformTopology {
            body_joints,
            gimbal: ResolvedGimbalConfig { axes },
            control_hz: self.control_hz,
            topology_sha256: self.topology_sha256.unwrap_or([0u8; 32]),
            limits_sha256: self.limits_sha256,
            electrical_limits: self.electrical_limits,
        }
    }

    /// Returns the declared [`GimbalAxisSpec`] for canonical HAL `axis` (never compacted).
    pub fn gimbal_axis(&self, axis: GimbalAxis) -> Option<&GimbalAxisSpec> {
        self.gimbal_axes[axis.slot()].as_ref()
    }

    /// Iterates all declared gimbal axes in canonical HAL slot order (`Yaw = 0`, `Pitch = 1`, `Roll = 2`).
    pub fn gimbal_axis_slots(&self) -> impl Iterator<Item = (GimbalAxis, &GimbalAxisSpec)> {
        GimbalAxis::ALL
            .into_iter()
            .filter_map(|axis| self.gimbal_axes[axis.slot()].as_ref().map(|s| (axis, s)))
    }

    /// Returns true if at least one gimbal axis is declared in this topology.
    pub fn has_gimbal(&self) -> bool {
        self.gimbal_axes.iter().any(Option::is_some)
    }

    /// Returns the count of declared gimbal axes (`0..=MAX_GIMBAL_AXES`).
    pub fn gimbal_axis_count(&self) -> usize {
        self.gimbal_axes.iter().filter(|a| a.is_some()).count()
    }

    /// Returns declared gimbal axis specs in canonical slot order for UI serialization.
    pub fn gimbal_axes_present(&self) -> Vec<&GimbalAxisSpec> {
        self.gimbal_axis_slots().map(|(_, spec)| spec).collect()
    }

    /// Returns true iff at least one gimbal axis is declared and every declared axis has finite limits.
    pub fn gimbal_limits_complete(&self) -> bool {
        self.has_gimbal()
            && self
                .gimbal_axis_slots()
                .all(|(_, a)| a.min_rad.is_some() && a.max_rad.is_some())
    }

    /// Resolves a gimbal axis key (canonical role/alias or declared joint name) to its fixed HAL slot.
    pub fn resolve_gimbal_axis_slot(&self, key: &str) -> Option<(GimbalAxis, &GimbalAxisSpec)> {
        if let Some(axis) = GimbalAxis::from_role(key)
            && let Some(spec) = self.gimbal_axis(axis)
        {
            return Some((axis, spec));
        }
        self.gimbal_axis_slots()
            .find(|(_, spec)| spec.role == key || spec.name == key)
    }

    /// Validates a single body joint target against loaded physical joint limits.
    pub fn check_body_joint_target(
        &self,
        idx: usize,
        target_rad: f32,
    ) -> std::result::Result<(), String> {
        if !target_rad.is_finite() {
            return Err("target_rad must be finite".into());
        }
        if idx >= self.body_joint_names.len() || idx >= MAX_BODY_JOINTS {
            return Err(format!("body joint index {idx} out of topology bounds"));
        }
        if let Some(lim) = self.body_joint_limit(idx)
            && (target_rad < lim.min_rad || target_rad > lim.max_rad)
        {
            return Err(format!(
                "joint '{}' target {:.4} rad outside [{:.4}, {:.4}] rad",
                self.body_joint_name(idx),
                target_rad,
                lim.min_rad,
                lim.max_rad
            ));
        }
        Ok(())
    }

    /// Validates 3-axis head gimbal target radians against loaded physical gimbal limits using
    /// fixed HAL slots (`0 = yaw`, `1 = pitch`, `2 = roll`).
    pub fn check_gimbal_target(
        &self,
        target_rad: [f32; MAX_GIMBAL_AXES],
    ) -> std::result::Result<(), String> {
        for axis in GimbalAxis::ALL {
            let slot = axis.slot();
            let val = target_rad[slot];
            if !val.is_finite() {
                return Err(format!(
                    "gimbal axis {} (slot {slot}) target must be finite",
                    axis.as_str()
                ));
            }
            if let Some(spec) = self.gimbal_axis(axis)
                && let (Some(lo), Some(hi)) = (spec.min_rad, spec.max_rad)
                && (val < lo || val > hi)
            {
                return Err(format!(
                    "gimbal axis '{}' ({}) target {:.4} rad outside [{:.4}, {:.4}] rad",
                    spec.name, spec.role, val, lo, hi
                ));
            }
        }
        Ok(())
    }

    /// Verifies that local `--topology` / `--limits` match live `robot-core` `PlatformInfo`
    /// digests, joint table, and body joint `min_rad`/`max_rad` limits before admitting motion or
    /// MCAP recording (delegated directly to `ResolvedPlatformTopology::verify_platform_info`).
    pub fn verify_core_binding(
        &self,
        snap: &MotionSnapshot,
        platform_info: Option<&PlatformInfo>,
    ) -> std::result::Result<(), String> {
        let Some(info) = platform_info else {
            if self.topology_sha256.is_some() || self.limits_sha256.is_some() {
                return Err("failed to verify live PlatformInfo from robot-core".into());
            }
            return Ok(());
        };
        if info.topology_sha256 != [0u8; 32] && !self.trusted {
            return Err(
                "robot-core enforces topology_sha256 but local topology is untrusted".into(),
            );
        }
        self.to_resolved_view().verify_platform_info(snap, info)
    }

    /// Resolves a joint name strictly against trusted BODY topology (never matches gimbal
    /// axes, never falls back to index 0, and fails closed when topology is untrusted!).
    pub fn resolve_body_joint_index(&self, joint_name: &str) -> Option<usize> {
        if !self.trusted {
            return None;
        }
        let trimmed = joint_name.trim();
        if trimmed.is_empty() {
            return None;
        }
        self.body_joint_names
            .iter()
            .position(|n| n == trimmed)
            .filter(|&idx| idx < MAX_BODY_JOINTS)
    }

    pub fn body_joint_name(&self, idx: usize) -> String {
        self.body_joint_names
            .get(idx)
            .cloned()
            .unwrap_or_else(|| format!("joint_{idx}"))
    }

    pub fn body_joint_limit(&self, idx: usize) -> Option<JointLimit> {
        self.body_limits.get(idx).copied().flatten()
    }

    pub fn gimbal_axis_names(&self) -> Vec<String> {
        self.gimbal_axis_slots()
            .map(|(_, a)| a.name.clone())
            .collect()
    }
}
