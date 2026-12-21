// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Torso local AABB derivation, windward surface impact sampling, `(F, r x F)` wrench
//! application, Web UI `active_pushes` formatting, and interactive sandbox wrench budget.

use std::collections::{BTreeSet, VecDeque};

use anyhow::{Result, bail, ensure};
use onboard_hardware_sdk::clock::monotonic_ns;
use onboard_sim_mujoco::{GeomType, MjData, MjModel, quat_to_mat};
use onboard_sim_scenario::Rng64;
use serde_json::{Value, json};

use crate::contracts::MAX_DIRECT_WRENCH_DURATION_MS;

pub const MAX_DIRECT_FORCE_N: f64 = 40.0;
pub const MAX_DIRECT_TORQUE_NM: f64 = 10.0;
pub const MAX_IMPULSE_WINDOW_NS: u64 = 1_000_000_000;
pub const MAX_ROLLING_LINEAR_IMPULSE_NS: f64 = 25.0;
pub const MAX_ROLLING_ANGULAR_IMPULSE_NMS: f64 = 6.0;

/// Axis-aligned bounding box in a body's local frame (`[min_xyz, max_xyz]`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BodyLocalAabb {
    pub min: [f64; 3],
    pub max: [f64; 3],
}

impl BodyLocalAabb {
    pub const ZERO: Self = Self {
        min: [0.0; 3],
        max: [0.0; 3],
    };

    pub fn center(&self) -> [f64; 3] {
        [
            0.5 * (self.min[0] + self.max[0]),
            0.5 * (self.min[1] + self.max[1]),
            0.5 * (self.min[2] + self.max[2]),
        ]
    }
}

/// Live physical push cue rendered by Web UI `world-push.js`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ActivePush {
    pub slot: usize,
    pub origin: [f64; 3],
    pub force: [f64; 3],
}

impl ActivePush {
    pub fn to_json(&self) -> Value {
        let r4 = |v: f64| (v * 10_000.0).round() / 10_000.0;
        let r3 = |v: f64| (v * 1_000.0).round() / 1_000.0;
        json!({
            "slot": self.slot,
            "origin": [r4(self.origin[0]), r4(self.origin[1]), r4(self.origin[2])],
            "force": [r3(self.force[0]), r3(self.force[1]), r3(self.force[2])],
        })
    }
}

fn mat3_mul_vec(rot: &[f64; 9], v: [f64; 3]) -> [f64; 3] {
    [
        rot[0] * v[0] + rot[1] * v[1] + rot[2] * v[2],
        rot[3] * v[0] + rot[4] * v[1] + rot[5] * v[2],
        rot[6] * v[0] + rot[7] * v[1] + rot[8] * v[2],
    ]
}

fn mat3_transpose_mul_vec(rot: &[f64; 9], v: [f64; 3]) -> [f64; 3] {
    [
        rot[0] * v[0] + rot[3] * v[1] + rot[6] * v[2],
        rot[1] * v[0] + rot[4] * v[1] + rot[7] * v[2],
        rot[2] * v[0] + rot[5] * v[1] + rot[8] * v[2],
    ]
}

fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn geom_local_aabb(model: &MjModel, geom_id: usize) -> BodyLocalAabb {
    let pos = [
        model.geom_pos()[geom_id * 3],
        model.geom_pos()[geom_id * 3 + 1],
        model.geom_pos()[geom_id * 3 + 2],
    ];
    let size = [
        model.geom_size()[geom_id * 3],
        model.geom_size()[geom_id * 3 + 1],
        model.geom_size()[geom_id * 3 + 2],
    ];
    let quat = [
        model.geom_quat()[geom_id * 4],
        model.geom_quat()[geom_id * 4 + 1],
        model.geom_quat()[geom_id * 4 + 2],
        model.geom_quat()[geom_id * 4 + 3],
    ];
    let rot = quat_to_mat(model.runtime(), quat);
    let gtype = GeomType::from_raw(model.geom_type()[geom_id]);

    match gtype {
        Some(GeomType::Box) => {
            let mut mn = [f64::INFINITY; 3];
            let mut mx = [f64::NEG_INFINITY; 3];
            for sx in [-size[0], size[0]] {
                for sy in [-size[1], size[1]] {
                    for sz in [-size[2], size[2]] {
                        let r = mat3_mul_vec(&rot, [sx, sy, sz]);
                        for k in 0..3 {
                            let p = r[k] + pos[k];
                            mn[k] = mn[k].min(p);
                            mx[k] = mx[k].max(p);
                        }
                    }
                }
            }
            BodyLocalAabb { min: mn, max: mx }
        }
        Some(GeomType::Sphere) => {
            let r = size[0];
            BodyLocalAabb {
                min: [pos[0] - r, pos[1] - r, pos[2] - r],
                max: [pos[0] + r, pos[1] + r, pos[2] + r],
            }
        }
        Some(GeomType::Ellipsoid) => {
            let mut ext = [0.0; 3];
            for row in 0..3 {
                let mut sum = 0.0;
                for col in 0..3 {
                    let v = rot[row * 3 + col] * size[col];
                    sum += v * v;
                }
                ext[row] = sum.sqrt();
            }
            BodyLocalAabb {
                min: [pos[0] - ext[0], pos[1] - ext[1], pos[2] - ext[2]],
                max: [pos[0] + ext[0], pos[1] + ext[1], pos[2] + ext[2]],
            }
        }
        Some(GeomType::Capsule) => {
            let radius = size[0];
            let half_len = size[1];
            let ext = [
                rot[2].abs() * half_len + radius,
                rot[5].abs() * half_len + radius,
                rot[8].abs() * half_len + radius,
            ];
            BodyLocalAabb {
                min: [pos[0] - ext[0], pos[1] - ext[1], pos[2] - ext[2]],
                max: [pos[0] + ext[0], pos[1] + ext[1], pos[2] + ext[2]],
            }
        }
        Some(GeomType::Cylinder) => {
            let radius = size[0];
            let half_len = size[1];
            let axis = [rot[2], rot[5], rot[8]];
            let ext = [
                axis[0].abs() * half_len + radius * (1.0 - axis[0] * axis[0]).max(0.0).sqrt(),
                axis[1].abs() * half_len + radius * (1.0 - axis[1] * axis[1]).max(0.0).sqrt(),
                axis[2].abs() * half_len + radius * (1.0 - axis[2] * axis[2]).max(0.0).sqrt(),
            ];
            BodyLocalAabb {
                min: [pos[0] - ext[0], pos[1] - ext[1], pos[2] - ext[2]],
                max: [pos[0] + ext[0], pos[1] + ext[1], pos[2] + ext[2]],
            }
        }
        Some(GeomType::Mesh) => {
            let mesh_id = model.geom_dataid()[geom_id];
            if mesh_id >= 0 && (mesh_id as usize) < model.nmesh() {
                let mid = mesh_id as usize;
                let vadr = model.mesh_vertadr()[mid] as usize;
                let vnum = model.mesh_vertnum()[mid] as usize;
                if vnum > 0 {
                    let verts = model.mesh_vert();
                    let mut mn = [f64::INFINITY; 3];
                    let mut mx = [f64::NEG_INFINITY; 3];
                    for i in 0..vnum {
                        let base = (vadr + i) * 3;
                        let v = [
                            f64::from(verts[base]),
                            f64::from(verts[base + 1]),
                            f64::from(verts[base + 2]),
                        ];
                        let r = mat3_mul_vec(&rot, v);
                        for k in 0..3 {
                            let p = r[k] + pos[k];
                            mn[k] = mn[k].min(p);
                            mx[k] = mx[k].max(p);
                        }
                    }
                    return BodyLocalAabb { min: mn, max: mx };
                }
            }
            let r = model.geom_rbound()[geom_id].max(0.0);
            BodyLocalAabb {
                min: [pos[0] - r, pos[1] - r, pos[2] - r],
                max: [pos[0] + r, pos[1] + r, pos[2] + r],
            }
        }
        _ => {
            let r = model.geom_rbound()[geom_id].max(0.0);
            BodyLocalAabb {
                min: [pos[0] - r, pos[1] - r, pos[2] - r],
                max: [pos[0] + r, pos[1] + r, pos[2] + r],
            }
        }
    }
}

/// Derives a body's local-frame bounding box purely from its compiled MuJoCo geoms.
pub fn compute_body_local_aabb(model: &MjModel, body_id: usize) -> BodyLocalAabb {
    let adr = model.body_geomadr()[body_id];
    let num = model.body_geomnum()[body_id];
    if adr < 0 || num <= 0 {
        return BodyLocalAabb::ZERO;
    }
    let start = adr as usize;
    let end = start + num as usize;
    let plane = GeomType::Plane as i32;
    let geom_ids: Vec<usize> = (start..end)
        .filter(|&g| model.geom_type()[g] != plane)
        .collect();
    let col_ids: Vec<usize> = geom_ids
        .iter()
        .copied()
        .filter(|&g| model.geom_contype()[g] != 0 || model.geom_conaffinity()[g] != 0)
        .collect();
    let selected = if col_ids.is_empty() {
        &geom_ids
    } else {
        &col_ids
    };
    if selected.is_empty() {
        return BodyLocalAabb::ZERO;
    }
    let mut mn = [f64::INFINITY; 3];
    let mut mx = [f64::NEG_INFINITY; 3];
    for &gid in selected {
        let g = geom_local_aabb(model, gid);
        for k in 0..3 {
            mn[k] = mn[k].min(g.min[k]);
            mx[k] = mx[k].max(g.max[k]);
        }
    }
    BodyLocalAabb { min: mn, max: mx }
}

/// Samples a random outer-surface impact point on `aabb` facing incoming `force_world`.
pub fn sample_windward_surface_point_local(
    aabb: BodyLocalAabb,
    force_world: [f64; 3],
    body_xmat: [f64; 9],
    rng: &mut Rng64,
    interior_fraction: f64,
) -> [f64; 3] {
    let center = aabb.center();
    let half = [
        (0.5 * (aabb.max[0] - aabb.min[0])).max(0.0),
        (0.5 * (aabb.max[1] - aabb.min[1])).max(0.0),
        (0.5 * (aabb.max[2] - aabb.min[2])).max(0.0),
    ];
    let f_norm = (force_world[0] * force_world[0]
        + force_world[1] * force_world[1]
        + force_world[2] * force_world[2])
        .sqrt();
    let max_half = half[0].max(half[1]).max(half[2]);
    if !f_norm.is_finite() || f_norm <= 1e-9 || max_half <= 1e-6 {
        return center;
    }

    let u_world = [
        force_world[0] / f_norm,
        force_world[1] / f_norm,
        force_world[2] / f_norm,
    ];
    let u_local = mat3_transpose_mul_vec(&body_xmat, u_world);
    let ray_dir = [-u_local[0], -u_local[1], -u_local[2]];
    let frac = interior_fraction.clamp(0.0, 1.0);
    let p0 = [
        center[0] + rng.range(-frac, frac) * half[0],
        center[1] + rng.range(-frac, frac) * half[1],
        center[2] + rng.range(-frac, frac) * half[2],
    ];

    let mut t_hit = f64::INFINITY;
    for axis in 0..3 {
        let d = ray_dir[axis];
        if d.abs() <= 1e-9 {
            continue;
        }
        let bound = if d > 0.0 {
            aabb.max[axis]
        } else {
            aabb.min[axis]
        };
        let t_axis = (bound - p0[axis]) / d;
        if t_axis >= 0.0 && t_axis < t_hit {
            t_hit = t_axis;
        }
    }
    if !t_hit.is_finite() {
        return center;
    }
    [
        (p0[0] + t_hit * ray_dir[0]).clamp(aabb.min[0], aabb.max[0]),
        (p0[1] + t_hit * ray_dir[1]).clamp(aabb.min[1], aabb.max[1]),
        (p0[2] + t_hit * ray_dir[2]).clamp(aabb.min[2], aabb.max[2]),
    ]
}

/// Transforms a point in `body_id`'s local frame (`xpos`/`xmat`) into world coordinates.
pub fn body_local_to_world(data: &MjData, body_id: usize, point_local: [f64; 3]) -> [f64; 3] {
    let xmat = &data.xmat()[body_id * 9..body_id * 9 + 9];
    let rot: [f64; 9] = xmat.try_into().expect("9 elements");
    let r = mat3_mul_vec(&rot, point_local);
    let xpos = &data.xpos()[body_id * 3..body_id * 3 + 3];
    [xpos[0] + r[0], xpos[1] + r[1], xpos[2] + r[2]]
}

/// Applies world force `force_world` at `point_local` via exact rigid-body wrench `(F, r x F)`
/// into `data.xfrc_applied`.
pub fn apply_point_force_xfrc(
    data: &mut MjData,
    body_id: usize,
    force_world: [f64; 3],
    point_local: [f64; 3],
) -> [f64; 3] {
    let p_world = body_local_to_world(data, body_id, point_local);
    let xipos = &data.xipos()[body_id * 3..body_id * 3 + 3];
    let lever_arm = [
        p_world[0] - xipos[0],
        p_world[1] - xipos[1],
        p_world[2] - xipos[2],
    ];
    let torque = cross3(lever_arm, force_world);
    let xfrc = data.xfrc_applied_mut();
    let base = body_id * 6;
    xfrc[base] += force_world[0];
    xfrc[base + 1] += force_world[1];
    xfrc[base + 2] += force_world[2];
    xfrc[base + 3] += torque[0];
    xfrc[base + 4] += torque[1];
    xfrc[base + 5] += torque[2];
    p_world
}

/// Applies world force `force_world` at `point_local` via MuJoCo's `mj_applyFT` (`data.apply_ft`)
/// accumulating exact `(F, r x F)` generalized forces into `qfrc_target`.
pub fn apply_point_force_ft(
    model: &MjModel,
    data: &mut MjData,
    body_id: usize,
    force_world: [f64; 3],
    point_local: [f64; 3],
    qfrc_target: &mut [f64],
) -> Result<[f64; 3]> {
    let p_world = body_local_to_world(data, body_id, point_local);
    data.apply_ft(model, force_world, [0.0; 3], p_world, body_id, qfrc_target)?;
    Ok(p_world)
}

/// Formats the live physical push payload with exact world application point and force vector.
pub fn format_active_push(
    slot: usize,
    data: &MjData,
    body_id: usize,
    force_world: [f64; 3],
    point_local: [f64; 3],
) -> ActivePush {
    ActivePush {
        slot,
        origin: body_local_to_world(data, body_id, point_local),
        force: force_world,
    }
}

// --- Interactive Sandbox Direct Wrench Engine ---

/// Clamps `(force_n, torque_nm)` to the interactive sandbox safety envelope (`[0; 3]` on non-finite).
pub fn clamp_direct_wrench(force_n: [f64; 3], torque_nm: [f64; 3]) -> ([f64; 3], [f64; 3]) {
    (
        clamp_vec3(force_n, MAX_DIRECT_FORCE_N),
        clamp_vec3(torque_nm, MAX_DIRECT_TORQUE_NM),
    )
}

fn clamp_vec3(v: [f64; 3], limit: f64) -> [f64; 3] {
    let norm = norm3(v);
    if !norm.is_finite() || norm <= 0.0 || limit <= 0.0 {
        return [0.0; 3];
    }
    if norm <= limit {
        v
    } else {
        let s = limit / norm;
        [v[0] * s, v[1] * s, v[2] * s]
    }
}

fn norm3(v: [f64; 3]) -> f64 {
    (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt()
}

/// Applies bounded direct wrenches per substep strictly in `interactive_sandbox` mode.
#[derive(Clone, Debug)]
pub struct InteractionEngine {
    pub enabled: bool,
    pub protected_body_ids: BTreeSet<usize>,
    pub world_epoch: u64,
    active_body_id: Option<usize>,
    force_n: [f64; 3],
    torque_nm: [f64; 3],
    expires_ns: u64,
    lin_window: VecDeque<(u64, f64)>,
    ang_window: VecDeque<(u64, f64)>,
    lin_sum: f64,
    ang_sum: f64,
}

impl InteractionEngine {
    pub fn new(enabled: bool, mut protected_body_ids: BTreeSet<usize>) -> Self {
        protected_body_ids.insert(0);
        Self {
            enabled,
            protected_body_ids,
            world_epoch: 1,
            active_body_id: None,
            force_n: [0.0; 3],
            torque_nm: [0.0; 3],
            expires_ns: 0,
            lin_window: VecDeque::new(),
            ang_window: VecDeque::new(),
            lin_sum: 0.0,
            ang_sum: 0.0,
        }
    }

    pub fn reset_impulse_budget(&mut self) {
        self.lin_window.clear();
        self.ang_window.clear();
        self.lin_sum = 0.0;
        self.ang_sum = 0.0;
    }

    pub fn clear_interaction_forces(&mut self, data: &mut MjData) {
        self.active_body_id = None;
        self.force_n = [0.0; 3];
        self.torque_nm = [0.0; 3];
        self.expires_ns = 0;
        data.xfrc_applied_mut().fill(0.0);
    }

    pub fn set_direct_wrench(
        &mut self,
        model: &MjModel,
        body_id: usize,
        force_n: [f64; 3],
        torque_nm: [f64; 3],
        duration_ms: u32,
    ) -> Result<([f64; 3], [f64; 3])> {
        self.set_direct_wrench_at(
            model,
            body_id,
            force_n,
            torque_nm,
            duration_ms,
            monotonic_ns(),
        )
    }

    pub fn set_direct_wrench_at(
        &mut self,
        model: &MjModel,
        body_id: usize,
        force_n: [f64; 3],
        torque_nm: [f64; 3],
        duration_ms: u32,
        now_ns: u64,
    ) -> Result<([f64; 3], [f64; 3])> {
        if !self.enabled {
            bail!("World interaction is forbidden in canonical mode");
        }
        ensure!(
            body_id > 0 && body_id < model.nbody() && !self.protected_body_ids.contains(&body_id),
            "Body {body_id} is not interactive"
        );
        ensure!(
            force_n.iter().all(|v| v.is_finite()) && torque_nm.iter().all(|v| v.is_finite()),
            "Direct wrench contains non-finite values"
        );
        self.active_body_id = Some(body_id);
        self.force_n = clamp_vec3(force_n, MAX_DIRECT_FORCE_N);
        self.torque_nm = clamp_vec3(torque_nm, MAX_DIRECT_TORQUE_NM);
        let dur_ms = duration_ms.clamp(1, MAX_DIRECT_WRENCH_DURATION_MS);
        self.expires_ns = now_ns.saturating_add(u64::from(dur_ms) * 1_000_000);
        Ok((self.force_n, self.torque_nm))
    }

    fn evict_expired_impulses(&mut self, now_ns: u64) {
        let cutoff = now_ns.saturating_sub(MAX_IMPULSE_WINDOW_NS);
        while let Some(&(ts, mag)) = self.lin_window.front() {
            if ts < cutoff {
                self.lin_window.pop_front();
                self.lin_sum = (self.lin_sum - mag).max(0.0);
            } else {
                break;
            }
        }
        while let Some(&(ts, mag)) = self.ang_window.front() {
            if ts < cutoff {
                self.ang_window.pop_front();
                self.ang_sum = (self.ang_sum - mag).max(0.0);
            } else {
                break;
            }
        }
    }

    pub fn apply_substep_forces(&mut self, model: &MjModel, data: &mut MjData) {
        self.apply_substep_forces_at(model, data, monotonic_ns());
    }

    pub fn apply_substep_forces_at(&mut self, model: &MjModel, data: &mut MjData, now_ns: u64) {
        data.xfrc_applied_mut().fill(0.0);
        let Some(bid) = self.active_body_id else {
            return;
        };
        if !self.enabled {
            return;
        }
        if now_ns > self.expires_ns {
            self.active_body_id = None;
            return;
        }
        self.evict_expired_impulses(now_ns);
        let dt = model.option().timestep.max(1e-6);
        let lin_rem = (MAX_ROLLING_LINEAR_IMPULSE_NS - self.lin_sum).max(0.0);
        let ang_rem = (MAX_ROLLING_ANGULAR_IMPULSE_NMS - self.ang_sum).max(0.0);
        let f_eff = clamp_vec3(self.force_n, MAX_DIRECT_FORCE_N.min(lin_rem / dt));
        let t_eff = clamp_vec3(self.torque_nm, MAX_DIRECT_TORQUE_NM.min(ang_rem / dt));

        let lin_imp = norm3(f_eff) * dt;
        let ang_imp = norm3(t_eff) * dt;
        if lin_imp > 0.0 {
            self.lin_window.push_back((now_ns, lin_imp));
            self.lin_sum += lin_imp;
        }
        if ang_imp > 0.0 {
            self.ang_window.push_back((now_ns, ang_imp));
            self.ang_sum += ang_imp;
        }

        let xfrc = data.xfrc_applied_mut();
        let base = bid * 6;
        if base + 6 <= xfrc.len() {
            xfrc[base] = f_eff[0];
            xfrc[base + 1] = f_eff[1];
            xfrc[base + 2] = f_eff[2];
            xfrc[base + 3] = t_eff[0];
            xfrc[base + 4] = t_eff[1];
            xfrc[base + 5] = t_eff[2];
        }
    }
}
