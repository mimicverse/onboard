// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Skill-owned, mode-agnostic simulation success evaluator (`skill_eval.rs`).
//!
//! Operates uniformly over `&[SlotEvalView]` (Slot 0 in single-robot mode and Slots `0..N-1`
//! identically in multi-robot mode). Derives semantic body groups (`gimbal_subtree`) purely
//! from compiled `MjModel` with zero hardcoded link names or skill IDs.

use std::collections::{BTreeMap, BTreeSet};

use onboard_sim_mujoco::{MjData, MjModel, ObjType};
use serde_json::{Value, json};

const JOINT_LIMIT_SOLVER_EPS_RAD: f64 = 1e-3;
const CONTACT_FORCE_EPS_N: f64 = 1e-3;

/// Declarative pass/fail predicates parsed from a skill bundle's `simulation_test.success_criteria`.
#[derive(Clone, Debug, PartialEq)]
pub struct SkillSuccessCriteria {
    pub forbid_body_group_contacts: BTreeSet<String>,
    pub forbid_self_collision: bool,
    pub max_joint_limit_excursion_rad: Option<f64>,
    pub require_min_root_height_ratio: Option<f64>,
}

impl SkillSuccessCriteria {
    pub fn from_json(raw: &Value) -> Option<Self> {
        let obj = raw.as_object()?;
        if obj.is_empty() {
            return None;
        }
        let forbid_body_group_contacts: BTreeSet<String> = obj
            .get("forbid_body_group_contacts")
            .and_then(Value::as_array)
            .map(|arr| {
                arr.iter()
                    .filter_map(Value::as_str)
                    .map(str::trim)
                    .filter(|s| !s.is_empty())
                    .map(str::to_owned)
                    .collect()
            })
            .unwrap_or_default();
        let forbid_self_collision = obj
            .get("forbid_self_collision")
            .and_then(Value::as_bool)
            .unwrap_or(false);
        let max_joint_limit_excursion_rad = obj
            .get("max_joint_limit_excursion_rad")
            .and_then(Value::as_f64)
            .filter(|v| v.is_finite() && *v >= 0.0);
        let require_min_root_height_ratio = obj
            .get("require_min_root_height_ratio")
            .and_then(Value::as_f64)
            .filter(|v| v.is_finite() && *v > 0.0 && *v < 1.0);

        if forbid_body_group_contacts.is_empty()
            && !forbid_self_collision
            && max_joint_limit_excursion_rad.is_none()
            && require_min_root_height_ratio.is_none()
        {
            return None;
        }
        Some(Self {
            forbid_body_group_contacts,
            forbid_self_collision,
            max_joint_limit_excursion_rad,
            require_min_root_height_ratio,
        })
    }
}

/// Derives every body ID in the kinematic subtree owned by `joint_names` (zero hardcoded links).
pub fn resolve_joint_subtree_body_ids(model: &MjModel, joint_names: &[String]) -> BTreeSet<usize> {
    let mut subtree = BTreeSet::new();
    let jnt_bodyid = model.jnt_bodyid();
    for name in joint_names {
        if let Some(jid) = model.name2id(ObjType::Joint, name) {
            let bid = jnt_bodyid[jid] as usize;
            if bid > 0 {
                subtree.insert(bid);
            }
        }
    }
    if subtree.is_empty() {
        return subtree;
    }
    let parent = model.body_parentid();
    let mut changed = true;
    while changed {
        changed = false;
        for (bid, &pid) in parent.iter().enumerate().take(model.nbody()).skip(1) {
            if !subtree.contains(&bid) && subtree.contains(&(pid as usize)) {
                subtree.insert(bid);
                changed = true;
            }
        }
    }
    subtree
}

/// Extracts all skill-declared `simulation_test.success_criteria` from a verified startup bundle.
pub fn extract_criteria_by_skill(
    skills: Option<&BTreeMap<String, Value>>,
) -> BTreeMap<String, SkillSuccessCriteria> {
    let mut out = BTreeMap::new();
    let Some(skills) = skills else {
        return out;
    };
    for (sid, entry) in skills {
        if let Some(raw_crit) = entry
            .get("simulation_test")
            .and_then(|st| st.get("success_criteria"))
            && let Some(crit) = SkillSuccessCriteria::from_json(raw_crit)
        {
            out.insert(sid.clone(), crit);
        }
    }
    out
}

/// Explicit lifecycle stage of one evaluated skill episode shared identically by Slot 0 and companions.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum EpisodeStage {
    /// Episode prepared/started (pre-disturbance standing/walking; not scored if aborted here).
    Started,
    /// Physical disturbance has been applied; eligible for scoring even if reflex does not trigger.
    Pushed,
    /// Safety reflex has triggered and is actively protecting or observing.
    Triggered,
}

/// Explicit terminal outcome of one evaluated skill episode shared identically by Slot 0 and companions.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum EpisodeOutcome {
    Recovered,
    Braced,
    NotTriggered,
    Aborted,
}

impl EpisodeOutcome {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Recovered => "recovered",
            Self::Braced => "braced",
            Self::NotTriggered => "not_triggered",
            Self::Aborted => "aborted",
        }
    }

    pub fn from_str_label(label: &str) -> Self {
        match label.trim() {
            "recovered" => Self::Recovered,
            "braced" => Self::Braced,
            "aborted" => Self::Aborted,
            _ => Self::NotTriggered,
        }
    }
}

/// Read-only view of one robot slot passed uniformly into [`SkillSuccessTracker::sample_substep`].
#[derive(Clone, Copy, Debug)]
pub struct SlotEvalView<'a> {
    pub slot_idx: usize,
    pub body_ids: &'a [usize],
    pub gimbal_body_ids: &'a [usize],
    pub body_pos_ids: &'a [usize],
    pub head_pos_ids: &'a [usize],
    pub root_qpos_adr: usize,
    /// Optional companion episode lifecycle metadata (`None` for Slot 0 which is driven by `WorldEngine`).
    pub companion_episode: Option<CompanionEpisodeView>,
}

/// Companion episode lifecycle state projected into [`SkillSuccessTracker`].
#[derive(Clone, Copy, Debug)]
pub struct CompanionEpisodeView {
    pub stage: Option<EpisodeStage>,
    pub pending_outcome: Option<EpisodeOutcome>,
    pub baseline_z: Option<f64>,
}

#[derive(Clone, Copy, Debug)]
struct EpisodeAudit {
    stage: EpisodeStage,
    pending_outcome: Option<EpisodeOutcome>,
    body_group_contact: bool,
    self_collision: bool,
    joint_limit: bool,
    root_height: bool,
    max_body_group_contact_force_n: f64,
    max_self_collision_force_n: f64,
    max_joint_limit_excursion_rad: f64,
    min_root_height_m: Option<f64>,
    baseline_z: Option<f64>,
}

impl EpisodeAudit {
    fn new(stage: EpisodeStage, baseline_z: Option<f64>) -> Self {
        Self {
            stage,
            pending_outcome: None,
            body_group_contact: false,
            self_collision: false,
            joint_limit: false,
            root_height: false,
            max_body_group_contact_force_n: 0.0,
            max_self_collision_force_n: 0.0,
            max_joint_limit_excursion_rad: 0.0,
            min_root_height_m: None,
            baseline_z,
        }
    }

    fn passed(&self) -> bool {
        !(self.body_group_contact || self.self_collision || self.joint_limit || self.root_height)
    }
}

/// Mode-agnostic live episode pass-rate tracker across 1 or N robot slots.
#[derive(Clone, Debug, Default)]
pub struct SkillSuccessTracker {
    criteria_by_skill: BTreeMap<String, SkillSuccessCriteria>,
    pub skill_id: Option<String>,
    pub criteria: Option<SkillSuccessCriteria>,
    pub episodes: u64,
    pub passed: u64,
    pub recovered: u64,
    pub braced: u64,
    pub not_triggered: u64,
    pub fail_body_group_contact: u64,
    pub fail_self_collision: u64,
    pub fail_joint_limit: u64,
    pub fail_root_height: u64,
    pub peak_body_group_contact_force_n: f64,
    pub peak_self_collision_force_n: f64,
    pub peak_joint_limit_excursion_rad: f64,
    active: BTreeMap<usize, EpisodeAudit>,
    body_to_slot_scratch: Vec<Option<usize>>,
}

impl SkillSuccessTracker {
    pub fn new(criteria_by_skill: BTreeMap<String, SkillSuccessCriteria>) -> Self {
        Self {
            criteria_by_skill,
            ..Default::default()
        }
    }

    pub fn select_skill(&mut self, skill_id: Option<&str>) {
        let clean = skill_id
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .map(str::to_owned);
        if clean == self.skill_id {
            return;
        }
        self.criteria = clean
            .as_ref()
            .and_then(|sid| self.criteria_by_skill.get(sid))
            .cloned();
        self.skill_id = clean;
        self.reset_counters();
    }

    pub fn clear(&mut self) {
        self.skill_id = None;
        self.criteria = None;
        self.reset_counters();
    }

    fn reset_counters(&mut self) {
        self.episodes = 0;
        self.passed = 0;
        self.recovered = 0;
        self.braced = 0;
        self.not_triggered = 0;
        self.fail_body_group_contact = 0;
        self.fail_self_collision = 0;
        self.fail_joint_limit = 0;
        self.fail_root_height = 0;
        self.peak_body_group_contact_force_n = 0.0;
        self.peak_self_collision_force_n = 0.0;
        self.peak_joint_limit_excursion_rad = 0.0;
        self.active.clear();
    }

    pub fn has_active_episodes(&self) -> bool {
        self.criteria.is_some() && !self.active.is_empty()
    }

    pub fn is_slot_active(&self, slot_idx: usize) -> bool {
        self.active.contains_key(&slot_idx)
    }

    pub fn slot_stage(&self, slot_idx: usize) -> Option<EpisodeStage> {
        self.active.get(&slot_idx).map(|ep| ep.stage)
    }

    pub fn slot_pending_outcome(&self, slot_idx: usize) -> Option<EpisodeOutcome> {
        self.active.get(&slot_idx).and_then(|ep| ep.pending_outcome)
    }

    pub fn begin_episode(&mut self, slot_idx: usize, baseline_z: Option<f64>) {
        if self.criteria.is_none() {
            return;
        }
        self.active
            .entry(slot_idx)
            .or_insert_with(|| EpisodeAudit::new(EpisodeStage::Started, baseline_z));
    }

    /// Starts or advances `slot_idx` into [`EpisodeStage::Pushed`] (eligible for scoring).
    pub fn mark_pushed(&mut self, slot_idx: usize, baseline_z: Option<f64>) {
        if self.criteria.is_none() {
            return;
        }
        match self.active.get_mut(&slot_idx) {
            Some(ep) => {
                if ep.stage == EpisodeStage::Started {
                    ep.stage = EpisodeStage::Pushed;
                }
                if ep.baseline_z.is_none() {
                    ep.baseline_z = baseline_z;
                }
            }
            None => {
                self.active.insert(
                    slot_idx,
                    EpisodeAudit::new(EpisodeStage::Pushed, baseline_z),
                );
            }
        }
    }

    /// Starts or advances `slot_idx` into [`EpisodeStage::Triggered`] while preserving any
    /// violations already accumulated since disturbance onset.
    pub fn mark_triggered(&mut self, slot_idx: usize, baseline_z: Option<f64>) {
        if self.criteria.is_none() {
            return;
        }
        match self.active.get_mut(&slot_idx) {
            Some(ep) => {
                ep.stage = EpisodeStage::Triggered;
                if ep.baseline_z.is_none() {
                    ep.baseline_z = baseline_z;
                }
            }
            None => {
                self.active.insert(
                    slot_idx,
                    EpisodeAudit::new(EpisodeStage::Triggered, baseline_z),
                );
            }
        }
    }

    /// Latches a resolved outcome (`Recovered`, `Braced`, `NotTriggered`) on an active episode
    /// before its observe window finishes (or aborts immediately if `Aborted`).
    pub fn record_outcome(&mut self, slot_idx: usize, outcome: EpisodeOutcome) {
        if outcome == EpisodeOutcome::Aborted {
            self.abort_episode(slot_idx);
            return;
        }
        if let Some(ep) = self.active.get_mut(&slot_idx) {
            ep.pending_outcome = Some(outcome);
        }
    }

    pub fn abort_episode(&mut self, slot_idx: usize) {
        self.active.remove(&slot_idx);
    }

    /// Aborts all active companion episodes (`slot_idx >= 1`), leaving Slot 0 untouched.
    pub fn abort_companion_episodes(&mut self) {
        self.active.retain(|&slot_idx, _| slot_idx == 0);
    }

    /// Stops all active episodes uniformly across Slot 0 and companions (e.g. `set_sim_test_active(false)`).
    ///
    /// Triggered episodes that have already reached a resolved reflex outcome (`Recovered` or
    /// `Braced`) finalize identically into the completed denominator; in-flight or un-triggered
    /// episodes (`Started`, `Pushed`, un-triggered observation, or mid-`Protecting` `Triggered`)
    /// abort uniformly without incrementing the denominator.
    pub fn stop_all_episodes(&mut self) {
        let pending_by_slot: Vec<(usize, Option<EpisodeOutcome>)> = self
            .active
            .iter()
            .map(|(&slot_idx, ep)| (slot_idx, ep.pending_outcome))
            .collect();
        for (slot_idx, pending) in pending_by_slot {
            match pending {
                Some(outcome @ (EpisodeOutcome::Recovered | EpisodeOutcome::Braced)) => {
                    self.finalize_episode(slot_idx, outcome);
                }
                _ => self.abort_episode(slot_idx),
            }
        }
    }

    /// Finalizes an active episode with an explicit [`EpisodeOutcome`] before reset/Release.
    pub fn finalize_episode(&mut self, slot_idx: usize, outcome: EpisodeOutcome) {
        let Some(ep) = self.active.remove(&slot_idx) else {
            return;
        };
        if self.criteria.is_none() || outcome == EpisodeOutcome::Aborted {
            return;
        }
        self.episodes += 1;
        if ep.passed() {
            self.passed += 1;
        }
        match outcome {
            EpisodeOutcome::Recovered => self.recovered += 1,
            EpisodeOutcome::Braced => self.braced += 1,
            EpisodeOutcome::NotTriggered => self.not_triggered += 1,
            EpisodeOutcome::Aborted => {}
        }
        if ep.body_group_contact {
            self.fail_body_group_contact += 1;
        }
        if ep.self_collision {
            self.fail_self_collision += 1;
        }
        if ep.joint_limit {
            self.fail_joint_limit += 1;
        }
        if ep.root_height {
            self.fail_root_height += 1;
        }
        self.peak_body_group_contact_force_n = self
            .peak_body_group_contact_force_n
            .max(ep.max_body_group_contact_force_n);
        self.peak_self_collision_force_n = self
            .peak_self_collision_force_n
            .max(ep.max_self_collision_force_n);
        self.peak_joint_limit_excursion_rad = self
            .peak_joint_limit_excursion_rad
            .max(ep.max_joint_limit_excursion_rad);
    }

    pub fn finish_episode(&mut self, slot_idx: usize, outcome: &str) {
        self.finalize_episode(slot_idx, EpisodeOutcome::from_str_label(outcome));
    }

    /// Synchronizes companion pre-tick episode lifecycle (`Pushed`, `Triggered`, `pending_outcome`,
    /// or abort on mode exit) into `self.active` BEFORE physics substeps execute.
    pub fn sync_companion_lifecycle(&mut self, slots: &[SlotEvalView<'_>], data: &MjData) {
        if self.criteria.is_none() {
            return;
        }
        let qpos = data.qpos();
        for slot in slots {
            let Some(comp) = slot.companion_episode else {
                continue;
            };
            let s_idx = slot.slot_idx;
            let bz = comp
                .baseline_z
                .or_else(|| qpos.get(slot.root_qpos_adr + 2).copied());
            match comp.stage {
                None => self.abort_episode(s_idx),
                Some(EpisodeStage::Started) => {}
                Some(EpisodeStage::Pushed) => self.mark_pushed(s_idx, bz),
                Some(EpisodeStage::Triggered) => self.mark_triggered(s_idx, bz),
            }
            if let Some(outcome) = comp.pending_outcome {
                self.record_outcome(s_idx, outcome);
            }
        }
    }

    /// Synchronizes companion lifecycle and samples one state snapshot (convenience entry point).
    pub fn observe_step(
        &mut self,
        model: &MjModel,
        data: &MjData,
        slots: &[SlotEvalView<'_>],
        body_limits: &[(f64, f64)],
        head_limits: &[(f64, f64)],
    ) {
        if self.criteria.is_none() {
            return;
        }
        self.sync_companion_lifecycle(slots, data);
        self.sample_substep(model, data, slots, body_limits, head_limits);
    }

    /// Alias for [`Self::sample_substep`].
    pub fn sample_tick(
        &mut self,
        model: &MjModel,
        data: &MjData,
        slots: &[SlotEvalView<'_>],
        body_limits: &[(f64, f64)],
        head_limits: &[(f64, f64)],
    ) {
        self.sample_substep(model, data, slots, body_limits, head_limits);
    }

    /// Accumulates head-contact, self-collision, joint-limit excursion, and root-height
    /// violations plus peak magnitudes across every physics substep.
    pub fn sample_substep(
        &mut self,
        model: &MjModel,
        data: &MjData,
        slots: &[SlotEvalView<'_>],
        body_limits: &[(f64, f64)],
        head_limits: &[(f64, f64)],
    ) {
        let Some(ref crit) = self.criteria else {
            return;
        };
        if self.active.is_empty() {
            return;
        }

        // 1. Contact predicates (forbid_body_group_contacts + forbid_self_collision)
        if !crit.forbid_body_group_contacts.is_empty() || crit.forbid_self_collision {
            let nbody = model.nbody();
            self.body_to_slot_scratch.clear();
            self.body_to_slot_scratch.resize(nbody, None);
            for slot in slots {
                for &b in slot.body_ids {
                    if b < nbody {
                        self.body_to_slot_scratch[b] = Some(slot.slot_idx);
                    }
                }
            }
            let gimbal_ids_for = |slot_idx: usize| -> &[usize] {
                slots
                    .iter()
                    .find(|s| s.slot_idx == slot_idx)
                    .map_or(&[], |s| s.gimbal_body_ids)
            };
            let check_gimbal = crit.forbid_body_group_contacts.contains("gimbal_subtree");
            let geom_bodyid = model.geom_bodyid();
            for idx in 0..data.ncon() {
                let Some(c) = data.contact(idx) else {
                    continue;
                };
                if c.geom1 < 0 || c.geom2 < 0 {
                    continue;
                }
                let b1 = geom_bodyid[c.geom1 as usize] as usize;
                let b2 = geom_bodyid[c.geom2 as usize] as usize;
                let s1 = self.body_to_slot_scratch.get(b1).copied().flatten();
                let s2 = self.body_to_slot_scratch.get(b2).copied().flatten();
                let s1_active = s1.is_some_and(|s| self.active.contains_key(&s));
                let s2_active = s2.is_some_and(|s| self.active.contains_key(&s));
                if !s1_active && !s2_active {
                    continue;
                }
                let Ok(cf) = data.contact_force(model, idx) else {
                    continue;
                };
                let normal_n = cf[0];
                if !normal_n.is_finite() || normal_n <= CONTACT_FORCE_EPS_N {
                    continue;
                }
                if crit.forbid_self_collision
                    && let (Some(a), Some(b)) = (s1, s2)
                    && a == b
                    && b1 != b2
                    && let Some(ep) = self.active.get_mut(&a)
                {
                    ep.self_collision = true;
                    ep.max_self_collision_force_n = ep.max_self_collision_force_n.max(normal_n);
                }
                if check_gimbal {
                    if let Some(a) = s1
                        && let Some(ep) = self.active.get_mut(&a)
                    {
                        let gset = gimbal_ids_for(a);
                        if gset.contains(&b1) && !gset.contains(&b2) {
                            ep.body_group_contact = true;
                            ep.max_body_group_contact_force_n =
                                ep.max_body_group_contact_force_n.max(normal_n);
                        }
                    }
                    if let Some(b) = s2
                        && let Some(ep) = self.active.get_mut(&b)
                    {
                        let gset = gimbal_ids_for(b);
                        if gset.contains(&b2) && !gset.contains(&b1) {
                            ep.body_group_contact = true;
                            ep.max_body_group_contact_force_n =
                                ep.max_body_group_contact_force_n.max(normal_n);
                        }
                    }
                }
            }
        }

        // 2. Joint limit excursion & root height ratio predicates (accumulating peak excursion)
        if crit.max_joint_limit_excursion_rad.is_some()
            || crit.require_min_root_height_ratio.is_some()
        {
            let exc_tol = crit
                .max_joint_limit_excursion_rad
                .map(|v| v + JOINT_LIMIT_SOLVER_EPS_RAD);
            let qpos = data.qpos();
            for slot in slots {
                let Some(ep) = self.active.get_mut(&slot.slot_idx) else {
                    continue;
                };
                if let Some(tol) = exc_tol {
                    for (i, &(lo, hi)) in body_limits.iter().enumerate() {
                        if i < slot.body_pos_ids.len() {
                            let q = qpos[slot.body_pos_ids[i]];
                            let exc = (lo - q).max(q - hi).max(0.0);
                            if exc.is_finite() {
                                ep.max_joint_limit_excursion_rad =
                                    ep.max_joint_limit_excursion_rad.max(exc);
                                if exc > tol {
                                    ep.joint_limit = true;
                                }
                            }
                        }
                    }
                    for (i, &(lo, hi)) in head_limits.iter().enumerate() {
                        if i < slot.head_pos_ids.len() {
                            let q = qpos[slot.head_pos_ids[i]];
                            let exc = (lo - q).max(q - hi).max(0.0);
                            if exc.is_finite() {
                                ep.max_joint_limit_excursion_rad =
                                    ep.max_joint_limit_excursion_rad.max(exc);
                                if exc > tol {
                                    ep.joint_limit = true;
                                }
                            }
                        }
                    }
                }
                if let Some(min_ratio) = crit.require_min_root_height_ratio
                    && let Some(bz) = ep.baseline_z
                    && bz > 0.0
                {
                    let rz = qpos[slot.root_qpos_adr + 2];
                    if rz.is_finite() {
                        ep.min_root_height_m = Some(ep.min_root_height_m.map_or(rz, |m| m.min(rz)));
                        if rz < bz * min_ratio {
                            ep.root_height = true;
                        }
                    }
                }
            }
        }
    }

    /// Emits the JSON snapshot matching Web UI `#skill-eval` 1:1.
    pub fn snapshot(&self) -> Option<Value> {
        let sid = self.skill_id.as_ref()?;
        self.criteria.as_ref()?;
        let pass_rate = if self.episodes > 0 {
            let r = self.passed as f64 / self.episodes as f64;
            Some((r * 10_000.0).round() / 10_000.0)
        } else {
            None
        };
        Some(json!({
            "skill_id": sid,
            "episodes": self.episodes,
            "passed": self.passed,
            "pass_rate": pass_rate,
            "recovered": self.recovered,
            "braced": self.braced,
            "not_triggered": self.not_triggered,
            "active_episodes": self.active.len(),
            "failures": {
                "body_group_contact": self.fail_body_group_contact,
                "self_collision": self.fail_self_collision,
                "joint_limit": self.fail_joint_limit,
                "root_height": self.fail_root_height,
            },
        }))
    }
}
