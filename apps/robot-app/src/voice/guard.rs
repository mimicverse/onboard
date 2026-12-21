// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! In-memory bounded-budget voice turn security guard and response adjudicator.
//!
//! Enforces per-turn write step cap, ReAct round cap, at-most-once `tool_choice: "none"`
//! final summary continuation, terminal response cancellation, E-Stop turn
//! latching, and atomic Turn<->Response eviction. Physical takeover arbitration lives solely
//! in [`crate::safety::authority::AuthorityGate`].

use std::{
    borrow::Borrow,
    collections::{BTreeMap, BTreeSet, VecDeque},
};

pub const MAX_TRACKED_TURNS: usize = 64;
pub const MAX_TRACKED_RESPONSES: usize = 128;
pub const MAX_CANCELLED_RESPONSES: usize = 4096;
pub const MAX_SETTLED_CALLS_PER_TURN: usize = 64;
const MAX_SEEN_CALLS: usize = 128;

/// Generic bounded FIFO set evicting oldest entries once `cap` is exceeded.
#[derive(Clone, Debug)]
pub(super) struct BoundedFifoSet<T: Ord + Clone> {
    cap: usize,
    set: BTreeSet<T>,
    order: VecDeque<T>,
}

impl<T: Ord + Clone> BoundedFifoSet<T> {
    pub fn new(cap: usize) -> Self {
        Self {
            cap,
            set: BTreeSet::new(),
            order: VecDeque::new(),
        }
    }

    pub fn insert(&mut self, value: T) -> bool {
        if !self.set.insert(value.clone()) {
            return false;
        }
        self.order.push_back(value);
        while self.order.len() > self.cap {
            if let Some(old) = self.order.pop_front() {
                self.set.remove(&old);
            }
        }
        true
    }

    pub fn contains<Q: Ord + ?Sized>(&self, value: &Q) -> bool
    where
        T: Borrow<Q>,
    {
        self.set.contains(value)
    }
}

/// Generic bounded FIFO map evicting oldest entries once `cap` is exceeded.
#[derive(Clone, Debug)]
pub(super) struct BoundedFifoMap<K: Ord + Clone, V> {
    cap: usize,
    map: BTreeMap<K, V>,
    order: VecDeque<K>,
}

impl<K: Ord + Clone, V> BoundedFifoMap<K, V> {
    pub fn new(cap: usize) -> Self {
        Self {
            cap,
            map: BTreeMap::new(),
            order: VecDeque::new(),
        }
    }

    pub fn insert(&mut self, key: K, value: V) -> Option<K> {
        self.insert_no_evict(key, value);
        if self.order.len() > self.cap
            && let Some(old) = self.order.pop_front()
        {
            self.map.remove(&old);
            return Some(old);
        }
        None
    }

    pub fn insert_no_evict(&mut self, key: K, value: V) {
        let is_new = !self.map.contains_key(&key);
        self.map.insert(key.clone(), value);
        if is_new {
            self.order.push_back(key);
        }
    }

    pub fn evict_oldest_matching(&mut self, mut pred: impl FnMut(&V) -> bool) {
        while self.map.len() > self.cap {
            let Some(pos) = self
                .order
                .iter()
                .position(|k| self.map.get(k).is_none_or(&mut pred))
            else {
                break;
            };
            if let Some(old) = self.order.remove(pos) {
                self.map.remove(&old);
            }
        }
    }

    pub fn contains_key<Q: Ord + ?Sized>(&self, key: &Q) -> bool
    where
        K: Borrow<Q>,
    {
        self.map.contains_key(key)
    }

    pub fn get<Q: Ord + ?Sized>(&self, key: &Q) -> Option<&V>
    where
        K: Borrow<Q>,
    {
        self.map.get(key)
    }

    pub fn get_mut<Q: Ord + ?Sized>(&mut self, key: &Q) -> Option<&mut V>
    where
        K: Borrow<Q>,
    {
        self.map.get_mut(key)
    }

    pub fn remove<Q: Ord + ?Sized>(&mut self, key: &Q) -> Option<V>
    where
        K: Borrow<Q>,
    {
        let removed = self.map.remove(key);
        if removed.is_some() {
            self.order.retain(|k| k.borrow() != key);
        }
        removed
    }

    pub fn retain(&mut self, mut pred: impl FnMut(&K, &V) -> bool) {
        let mut removed_any = false;
        self.map.retain(|k, v| {
            let keep = pred(k, v);
            if !keep {
                removed_any = true;
            }
            keep
        });
        if removed_any {
            self.order.retain(|k| self.map.contains_key(k));
        }
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum VoiceActionKind {
    ReadOnly,
    OrdinaryMotionWrite,
    SafetyExit,
    EmergencyStop,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ResponseBinding {
    pub subject_id: String,
    pub user_turn_id: String,
    pub response_id: String,
}

#[derive(Clone, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub struct TurnKey {
    pub subject_id: String,
    pub user_turn_id: String,
}

#[derive(Default)]
struct TurnRecord {
    write_steps_used: u32,
    total_react_rounds: u32,
    final_summary_emitted: bool,
    estop_latched: bool,
    settled_calls: BTreeSet<String>,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub enum VoiceAdmitDecision {
    Admit,
    Reject { reason: &'static str },
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ContinuationPlan {
    ContinueWithTools,
    FinalSummaryOnly,
    Stop,
}

/// Pure in-memory multi-step turn adjudicator tracking conversation bindings, budgets,
/// call deduplication, and terminal response cancellations.
pub struct VoiceSecurityGuard {
    turns: BoundedFifoMap<TurnKey, TurnRecord>,
    response_bindings: BoundedFifoMap<String, ResponseBinding>,
    cancelled_responses: BoundedFifoSet<String>,
    seen_calls: BoundedFifoSet<String>,
}

impl Default for VoiceSecurityGuard {
    fn default() -> Self {
        Self::new()
    }
}

impl VoiceSecurityGuard {
    pub fn new() -> Self {
        Self {
            turns: BoundedFifoMap::new(MAX_TRACKED_TURNS),
            response_bindings: BoundedFifoMap::new(MAX_TRACKED_RESPONSES),
            cancelled_responses: BoundedFifoSet::new(MAX_CANCELLED_RESPONSES),
            seen_calls: BoundedFifoSet::new(MAX_SEEN_CALLS),
        }
    }

    pub fn is_response_cancelled(&self, response_id: &str) -> bool {
        let rid = response_id.trim();
        !rid.is_empty() && self.cancelled_responses.contains(rid)
    }

    pub fn has_bound_response(&self, response_id: &str) -> bool {
        let rid = response_id.trim();
        !rid.is_empty()
            && !self.cancelled_responses.contains(rid)
            && self.response_bindings.contains_key(rid)
    }

    /// Marks `response_id` permanently cancelled in this guard, synchronously revoking its
    /// binding and preventing future adjudication or re-binding.
    pub fn cancel_response(&mut self, response_id: &str) {
        let rid = response_id.trim();
        if rid.is_empty() {
            return;
        }
        self.cancelled_responses.insert(rid.to_owned());
        let _ = self.response_bindings.remove(rid);
    }

    /// Latches `estop_latched` on the owning turn (if bound) and permanently tombstones
    /// `response_id` so subsequent tool calls or re-bindings fail closed.
    pub(super) fn mark_response_estop(&mut self, response_id: &str) {
        let rid = response_id.trim();
        if rid.is_empty() {
            return;
        }
        if let Some(key) = self.turn_key_for_response(rid)
            && let Some(rec) = self.turns.get_mut(&key)
        {
            rec.estop_latched = true;
        }
        self.cancel_response(rid);
    }

    pub(super) fn record_call_once(&mut self, response_id: &str, call_id: &str) -> bool {
        if call_id.is_empty() {
            return true;
        }
        self.seen_calls
            .insert(format!("{response_id}\x1f{call_id}"))
    }

    pub(super) fn has_seen_call(&self, response_id: &str, call_id: &str) -> bool {
        !call_id.is_empty()
            && self
                .seen_calls
                .contains(&format!("{response_id}\x1f{call_id}"))
    }

    pub(super) fn record_estop_once(&mut self, response_id: &str, call_id: &str) -> bool {
        if call_id.is_empty() {
            return true;
        }
        self.seen_calls
            .insert(format!("estop\x1f{response_id}\x1f{call_id}"))
    }

    pub fn bind_response(&mut self, binding: ResponseBinding) -> bool {
        if binding.response_id.trim().is_empty()
            || binding.subject_id.trim().is_empty()
            || binding.user_turn_id.trim().is_empty()
        {
            return false;
        }
        if self.cancelled_responses.contains(&binding.response_id) {
            return false;
        }
        if let Some(existing) = self.response_bindings.get(&binding.response_id) {
            return existing == &binding;
        }
        let key = TurnKey {
            subject_id: binding.subject_id.clone(),
            user_turn_id: binding.user_turn_id.clone(),
        };
        self.ensure_turn_for_bind(&key);
        let resp_id = binding.response_id.clone();
        self.response_bindings.insert(resp_id, binding);
        true
    }

    pub fn adjudicate_and_consume(
        &mut self,
        response_id: &str,
        call_id: &str,
        action: VoiceActionKind,
    ) -> VoiceAdmitDecision {
        self.adjudicate_and_consume_step(response_id, call_id, action, 1)
            .0
    }

    pub fn adjudicate_and_consume_step(
        &mut self,
        response_id: &str,
        call_id: &str,
        action: VoiceActionKind,
        max_steps_per_turn: u32,
    ) -> (VoiceAdmitDecision, u32) {
        let cap = max_steps_per_turn.max(1);
        match action {
            VoiceActionKind::EmergencyStop => {
                if let Some(key) = self.turn_key_for_response(response_id)
                    && let Some(rec) = self.turns.get_mut(&key)
                {
                    rec.estop_latched = true;
                    if !call_id.is_empty() && rec.settled_calls.len() < MAX_SETTLED_CALLS_PER_TURN {
                        rec.settled_calls.insert(call_id.to_owned());
                    }
                }
                (VoiceAdmitDecision::Admit, 0)
            }
            VoiceActionKind::SafetyExit => {
                let remaining = if let Some(key) = self.turn_key_for_response(response_id)
                    && let Some(rec) = self.turns.get_mut(&key)
                {
                    if !call_id.is_empty() && rec.settled_calls.len() < MAX_SETTLED_CALLS_PER_TURN {
                        rec.settled_calls.insert(call_id.to_owned());
                    }
                    cap.saturating_sub(rec.write_steps_used)
                } else {
                    0
                };
                (VoiceAdmitDecision::Admit, remaining)
            }
            VoiceActionKind::ReadOnly => {
                if self.cancelled_responses.contains(response_id) {
                    return (
                        VoiceAdmitDecision::Reject {
                            reason: "turn_interrupted",
                        },
                        0,
                    );
                }
                let Some(rec) = self
                    .turn_key_for_response(response_id)
                    .and_then(|k| self.turns.get_mut(&k))
                else {
                    return (
                        VoiceAdmitDecision::Reject {
                            reason: "unbound_response_id",
                        },
                        0,
                    );
                };
                if rec.estop_latched {
                    return (
                        VoiceAdmitDecision::Reject {
                            reason: "estop_preempted_turn",
                        },
                        0,
                    );
                }
                if rec.final_summary_emitted {
                    return (
                        VoiceAdmitDecision::Reject {
                            reason: "turn_react_budget_exhausted",
                        },
                        0,
                    );
                }
                if !rec.settled_calls.contains(call_id)
                    && rec.settled_calls.len() >= MAX_SETTLED_CALLS_PER_TURN
                {
                    return (
                        VoiceAdmitDecision::Reject {
                            reason: "turn_settled_calls_limit_exceeded",
                        },
                        0,
                    );
                }
                rec.settled_calls.insert(call_id.to_owned());
                (
                    VoiceAdmitDecision::Admit,
                    cap.saturating_sub(rec.write_steps_used),
                )
            }
            VoiceActionKind::OrdinaryMotionWrite => {
                if self.cancelled_responses.contains(response_id) {
                    return (
                        VoiceAdmitDecision::Reject {
                            reason: "turn_interrupted",
                        },
                        0,
                    );
                }
                let Some(rec) = self
                    .turn_key_for_response(response_id)
                    .and_then(|k| self.turns.get_mut(&k))
                else {
                    return (
                        VoiceAdmitDecision::Reject {
                            reason: "unbound_response_id",
                        },
                        0,
                    );
                };
                if rec.estop_latched {
                    return (
                        VoiceAdmitDecision::Reject {
                            reason: "estop_preempted_turn",
                        },
                        0,
                    );
                }
                if rec.final_summary_emitted {
                    return (
                        VoiceAdmitDecision::Reject {
                            reason: "turn_react_budget_exhausted",
                        },
                        0,
                    );
                }
                if rec.settled_calls.contains(call_id) {
                    return (
                        VoiceAdmitDecision::Reject {
                            reason: "duplicate_call_id",
                        },
                        cap.saturating_sub(rec.write_steps_used),
                    );
                }
                if rec.settled_calls.len() >= MAX_SETTLED_CALLS_PER_TURN {
                    return (
                        VoiceAdmitDecision::Reject {
                            reason: "turn_settled_calls_limit_exceeded",
                        },
                        0,
                    );
                }
                if rec.write_steps_used >= cap {
                    rec.settled_calls.insert(call_id.to_owned());
                    return (
                        VoiceAdmitDecision::Reject {
                            reason: "turn_write_budget_exhausted",
                        },
                        0,
                    );
                }
                rec.write_steps_used = rec.write_steps_used.saturating_add(1);
                rec.settled_calls.insert(call_id.to_owned());
                (
                    VoiceAdmitDecision::Admit,
                    cap.saturating_sub(rec.write_steps_used),
                )
            }
        }
    }

    pub fn plan_and_consume_continuation(
        &mut self,
        response_id: &str,
        max_write_steps: u32,
        max_react_rounds: u32,
    ) -> ContinuationPlan {
        if self.cancelled_responses.contains(response_id) {
            return ContinuationPlan::Stop;
        }
        let Some(rec) = self
            .turn_key_for_response(response_id)
            .and_then(|k| self.turns.get_mut(&k))
        else {
            return ContinuationPlan::Stop;
        };
        if rec.estop_latched || rec.final_summary_emitted {
            return ContinuationPlan::Stop;
        }
        rec.total_react_rounds = rec.total_react_rounds.saturating_add(1);
        let writes_rem = max_write_steps.max(1).saturating_sub(rec.write_steps_used);
        let rounds_rem = max_react_rounds
            .max(1)
            .saturating_sub(rec.total_react_rounds);
        if writes_rem > 0 && rounds_rem > 0 {
            ContinuationPlan::ContinueWithTools
        } else {
            rec.final_summary_emitted = true;
            ContinuationPlan::FinalSummaryOnly
        }
    }

    fn turn_key_for_response(&self, response_id: &str) -> Option<TurnKey> {
        self.response_bindings.get(response_id).map(|b| TurnKey {
            subject_id: b.subject_id.clone(),
            user_turn_id: b.user_turn_id.clone(),
        })
    }

    fn ensure_turn_for_bind(&mut self, key: &TurnKey) {
        if self.turns.contains_key(key) {
            return;
        }
        if let Some(old) = self.turns.insert(key.clone(), TurnRecord::default()) {
            self.response_bindings.retain(|_, b| {
                !(b.subject_id == old.subject_id && b.user_turn_id == old.user_turn_id)
            });
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn binding(subject: &str, turn: &str, resp: &str) -> ResponseBinding {
        ResponseBinding {
            subject_id: subject.into(),
            user_turn_id: turn.into(),
            response_id: resp.into(),
        }
    }

    #[test]
    fn atomic_turn_eviction_cancel_and_react_round_cap() {
        let mut g = VoiceSecurityGuard::new();
        assert!(g.bind_response(binding("s", "t-0", "r-0")));
        for i in 1..=MAX_TRACKED_TURNS {
            assert!(g.bind_response(binding("s", &format!("t-{i}"), &format!("r-{i}"))));
        }
        assert!(!g.has_bound_response("r-0"));
        assert_eq!(
            g.adjudicate_and_consume("r-0", "c-0", VoiceActionKind::OrdinaryMotionWrite),
            VoiceAdmitDecision::Reject {
                reason: "unbound_response_id"
            }
        );

        assert!(g.bind_response(binding("s", "t-loop", "r-loop")));
        assert_eq!(
            g.plan_and_consume_continuation("r-loop", 10, 2),
            ContinuationPlan::ContinueWithTools
        );
        assert_eq!(
            g.plan_and_consume_continuation("r-loop", 10, 2),
            ContinuationPlan::FinalSummaryOnly
        );
        assert_eq!(
            g.plan_and_consume_continuation("r-loop", 10, 2),
            ContinuationPlan::Stop
        );

        assert!(g.bind_response(binding("s", "t-cancel", "r-cancel")));
        g.cancel_response("r-cancel");
        assert!(!g.has_bound_response("r-cancel"));
        assert!(!g.bind_response(binding("s", "t-cancel", "r-cancel")));
        assert_eq!(
            g.adjudicate_and_consume("r-cancel", "c-1", VoiceActionKind::OrdinaryMotionWrite),
            VoiceAdmitDecision::Reject {
                reason: "turn_interrupted"
            }
        );
    }
}
