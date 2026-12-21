// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Layer-3 simulation-only generic skill test orchestrator (`#[cfg(feature = "simulation")]` ONLY!).
//!
//! Calls `Arc<TaskExecutor>` directly, reuses
//! `TaskExecutor::execute_frozen_skill_start_inner(..., start_sim_test = false)` and
//! `TaskExecutor::wait_for_deenergize`, and resolves live Core fences atomically via
//! `AuthorityGate::verify_and_resolve_fence` on every episode write and release.

use std::{
    f64::consts::TAU,
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, Ordering},
    },
    thread,
    time::{Duration, Instant},
};

use onboard_robot_control_sdk::{
    ControlErrorCode, ControlRequest, ControlResponse, MotionMode, MotionPhase, MotionSnapshot,
    SkillChannelValue, SkillInput, TerminationReason,
};
use serde_json::Value;

use crate::{
    safety::authority::MotionWritePermit,
    simulation::{
        SimTestStatus,
        scenario_spec::{
            Rng64, SceneTestCatalog, SimTestSpec, enrich_capabilities_from_catalog, pick_scenario,
            sample_channel_ticks,
        },
        world::SimWorldProxy,
    },
};

use super::exec::{ActiveSimRun, SceneFailurePolicy, SimTestRuntime, TaskExecutor};

const CANCEL_POLL_SLICE: Duration = Duration::from_millis(25);
const RESET_SLOT_ADVANCE_BUDGET: Duration = Duration::from_millis(120);
const POLL_MIN_SLICE: Duration = Duration::from_millis(5);
const POLL_MAX_SLICE: Duration = Duration::from_millis(25);
const RETRY_RESET_BACKOFF: Duration = Duration::from_millis(200);
const POST_START_SETTLE_WINDOW: Duration = Duration::from_millis(300);
const WARMUP_INPUT_REFRESH_INTERVAL: Duration = Duration::from_millis(80);
const PRE_PUSH_POLL_INTERVAL: Duration = Duration::from_millis(60);
const PUSH_WAIT_POLL_INTERVAL: Duration = Duration::from_millis(35);
const PROTECT_POLL_INTERVAL: Duration = Duration::from_millis(40);

/// Authoritative Core motion identity inherited by the scenario runner from the accepted start
/// or episode launch.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct StartedEpisodeMotion {
    pub boot_id: u128,
    pub generation: u64,
    pub reflex_trigger_seq: u64,
}

/// Strict reflex/preemption classification from baseline `(boot_id, generation, reflex_trigger_seq)`.
/// Never mistakes external takeover or ordinary `Standby` exit for a fall reflex.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum EpisodePollEvent {
    Running,
    ReflexTriggered(StartedEpisodeMotion),
    ExternalPreemption,
    EndedWithoutReflex,
    TimedOut,
}

/// Pure classifier shared by live orchestration and regression tests.
pub fn classify_episode_snapshot(
    baseline: StartedEpisodeMotion,
    snap: &MotionSnapshot,
) -> EpisodePollEvent {
    if baseline.boot_id != 0 && snap.boot_id != baseline.boot_id {
        return EpisodePollEvent::ExternalPreemption;
    }
    if snap.reflex_trigger_seq > baseline.reflex_trigger_seq
        || snap.reflex_active
        || snap.termination_reason == TerminationReason::FallProtected
    {
        return EpisodePollEvent::ReflexTriggered(StartedEpisodeMotion {
            boot_id: snap.boot_id,
            generation: snap.generation,
            reflex_trigger_seq: snap.reflex_trigger_seq,
        });
    }
    if baseline.generation != 0 && snap.generation != baseline.generation {
        return EpisodePollEvent::ExternalPreemption;
    }
    if snap.mode == MotionMode::Standby || snap.phase == MotionPhase::Idle {
        return EpisodePollEvent::EndedWithoutReflex;
    }
    EpisodePollEvent::Running
}

fn is_run_authorized(tasks: &TaskExecutor, permit: &MotionWritePermit) -> bool {
    tasks.estop.motion_gate().is_ready() && tasks.authority.verify_permit(permit).is_ok()
}

/// Registers and starts a scenario runner directly on Layer-3 `Arc<TaskExecutor>`, bound strictly
/// to `parent_permit`, `initial_motion`, and `expected_cancel_epoch`.
pub fn start_simulation_test(
    tasks: &Arc<TaskExecutor>,
    skill_id: String,
    parent_permit: MotionWritePermit,
    initial_motion: StartedEpisodeMotion,
    expected_cancel_epoch: u64,
) -> bool {
    let Some(proxy) = tasks.scene.world_proxy().cloned() else {
        return false;
    };
    let Some(mut scene_cat) = tasks.sim_test.load_catalog(&proxy) else {
        return false;
    };
    if let Some(cat) = tasks.catalog() {
        enrich_capabilities_from_catalog(&mut scene_cat, cat);
    }
    let Some(spec) = scene_cat.tests.get(&skill_id).cloned() else {
        return false;
    };
    let run_id = tasks.sim_test.next_run_id.fetch_add(1, Ordering::AcqRel);
    let cancel = Arc::new(AtomicBool::new(false));
    let run_permit = parent_permit.into_simulation_run_permit(Arc::clone(&cancel));
    let runtime_arc = Arc::clone(&tasks.sim_test.runtime);
    {
        let mut rt = crate::lock_unpoisoned(&runtime_arc);
        if tasks.sim_test.cancel_epoch() != expected_cancel_epoch
            || !is_run_authorized(tasks, &run_permit)
        {
            return false;
        }
        if let Some(prev) = rt.active.take() {
            prev.cancel.store(true, Ordering::Release);
        }
        rt.active = Some(ActiveSimRun {
            run_id,
            cancel: Arc::clone(&cancel),
        });
        rt.status = Some(SimTestStatus {
            active: true,
            skill_id: skill_id.clone(),
            scenario: "starting".into(),
            phase: "arming".into(),
            episode: 1,
            push_seq: 0,
            push_force_n: 0.0,
        });
        tasks.scene.sync_sim_test_active(true);
    }
    if !cancel.load(Ordering::Acquire) {
        let _ = proxy.set_sim_test_active(true);
    }

    let guard = RunOwnership {
        run_id,
        cancel,
        permit: run_permit,
        runtime: runtime_arc,
    };
    let tasks_c = Arc::clone(tasks);
    thread::Builder::new()
        .name(format!("sim-test-{run_id}"))
        .spawn(move || {
            run_sim_test_loop(
                proxy,
                skill_id,
                spec,
                scene_cat,
                tasks_c,
                initial_motion,
                guard,
            );
        })
        .is_ok()
}

struct RunOwnership {
    run_id: u64,
    cancel: Arc<AtomicBool>,
    permit: MotionWritePermit,
    runtime: Arc<Mutex<SimTestRuntime>>,
}

impl RunOwnership {
    fn is_owner(&self, tasks: &TaskExecutor) -> bool {
        if self.cancel.load(Ordering::Acquire) || !is_run_authorized(tasks, &self.permit) {
            return false;
        }
        crate::lock_unpoisoned(&self.runtime)
            .active
            .as_ref()
            .is_some_and(|r| r.run_id == self.run_id)
    }

    fn set_status_if_owner(&self, tasks: &TaskExecutor, next: SimTestStatus) {
        let mut rt = crate::lock_unpoisoned(&self.runtime);
        if !self.cancel.load(Ordering::Acquire)
            && is_run_authorized(tasks, &self.permit)
            && rt.active.as_ref().is_some_and(|r| r.run_id == self.run_id)
        {
            rt.status = Some(next);
        }
    }

    fn finish_if_owner(&self, scene: &crate::simulation::SceneGateway, proxy: &SimWorldProxy) {
        let still_mine = {
            let mut rt = crate::lock_unpoisoned(&self.runtime);
            if rt.active.as_ref().is_some_and(|r| r.run_id == self.run_id) {
                rt.active = None;
                rt.status = None;
                scene.sync_sim_test_active(false);
                true
            } else {
                false
            }
        };
        if still_mine {
            let _ = proxy.set_sim_test_active(false);
        }
    }
}

fn sleep_cancellable(own: &RunOwnership, tasks: &TaskExecutor, dur: Duration) -> bool {
    let deadline = Instant::now() + dur;
    while Instant::now() < deadline {
        if !own.is_owner(tasks) {
            return false;
        }
        let rem = deadline.saturating_duration_since(Instant::now());
        thread::sleep(rem.min(CANCEL_POLL_SLICE));
    }
    own.is_owner(tasks)
}

fn release_episode_generation_and_wait_off(
    tasks: &TaskExecutor,
    own: &RunOwnership,
    owned_generation: u64,
) -> bool {
    let Ok(fence_epoch) = tasks.authority.verify_and_resolve_fence(&own.permit) else {
        return false;
    };
    if own.cancel.load(Ordering::Acquire) || !tasks.estop.motion_gate().is_ready() {
        return false;
    }
    if let Some(snap) = tasks.sampler.refresh_via(&tasks.safety_core)
        && snap.ready_off
    {
        return true;
    }
    // Strictly bound automatic episode release to the episode's own active generation;
    // NEVER send an untargeted global Release that could cancel another controller's motion.
    if owned_generation == 0 {
        return false;
    }
    let req = ControlRequest::Release {
        expected_generation: Some(owned_generation),
    }
    .fenced(fence_epoch);
    match tasks.safety_core.call(&req) {
        Ok(ControlResponse::Accepted { .. }) => {
            let _ = tasks.authority.fence_body_launch();
        }
        Ok(ControlResponse::Rejected {
            code: ControlErrorCode::StaleGeneration,
            ..
        }) => {
            return tasks
                .sampler
                .refresh_via(&tasks.safety_core)
                .is_some_and(|s| s.ready_off);
        }
        Ok(_) | Err(_) => return false,
    }

    tasks
        .wait_for_deenergize(
            false,
            || {
                if own.is_owner(tasks) { Ok(()) } else { Err(()) }
            },
            || (),
            || (),
        )
        .is_ok()
}

fn start_episode_skill(
    tasks: &TaskExecutor,
    own: &RunOwnership,
    skill_id: &str,
    arm_safety_reflex: bool,
) -> Option<StartedEpisodeMotion> {
    if !own.is_owner(tasks) {
        return None;
    }
    let mut launch = tasks.freeze_skill_start_at_ingress(skill_id).ok()?;
    launch.spec.arm_safety_reflex = arm_safety_reflex;
    if !own.is_owner(tasks) {
        return None;
    }
    let (outcome, post_snap, _) = tasks
        .execute_frozen_skill_start_inner(
            launch,
            &own.permit,
            SceneFailurePolicy::FailClosed,
            false,
        )
        .ok()?;
    if outcome.superseded_after_accept {
        return None;
    }
    let reflex_trigger_seq = post_snap
        .as_ref()
        .filter(|s| s.boot_id == outcome.boot_id)
        .map_or(0, |s| s.reflex_trigger_seq);
    Some(StartedEpisodeMotion {
        boot_id: outcome.boot_id,
        generation: outcome.generation,
        reflex_trigger_seq,
    })
}

fn send_episode_input(
    tasks: &TaskExecutor,
    permit: &MotionWritePermit,
    boot_id: u128,
    generation: u64,
    input: &SkillInput,
) {
    if !is_run_authorized(tasks, permit) {
        return;
    }
    let seq = tasks.next_seq();
    let res = tasks.call_guarded_ordinary(
        permit,
        None,
        boot_id,
        true,
        || {
            if let Some(live) = tasks.sampler.cached()
                && (live.boot_id != boot_id || live.generation != generation)
            {
                return Err("stale_generation");
            }
            Ok(())
        },
        |fence| {
            ControlRequest::UpdatePolicyInput {
                expected_boot_id: boot_id,
                generation,
                sequence: seq,
                input: input.clone(),
            }
            .fenced(fence)
        },
    );
    if matches!(res, Ok(ControlResponse::Accepted { .. })) {
        tasks.scene.set_skill_input(&input.channels);
    }
}

fn reset_and_start_slot0(
    proxy: &SimWorldProxy,
    tasks: &TaskExecutor,
    skill_id: &str,
    arm_safety_reflex: bool,
    armed_reflex_skill_id: Option<&str>,
    owned_generation: u64,
    own: &RunOwnership,
) -> Option<StartedEpisodeMotion> {
    if !release_episode_generation_and_wait_off(tasks, own, owned_generation) {
        return None;
    }
    let pre_slot = tasks.sampler.refresh().map_or(0, |s| s.slot);
    if !own.is_owner(tasks) {
        return None;
    }
    if proxy
        .reset_pose_slot0(skill_id)
        .ok()?
        .get("ok")
        .and_then(Value::as_bool)
        != Some(true)
    {
        return None;
    }
    let period_ns = tasks
        .sampler
        .effective_control_period_ns(tasks.topology.control_hz);
    let poll_slice = Duration::from_nanos(period_ns).clamp(POLL_MIN_SLICE, POLL_MAX_SLICE);
    let slot_deadline = Instant::now() + RESET_SLOT_ADVANCE_BUDGET;
    let mut snap = tasks.sampler.refresh()?;
    while snap.slot <= pre_slot {
        if !own.is_owner(tasks) {
            return None;
        }
        let now = Instant::now();
        if now >= slot_deadline {
            break;
        }
        thread::sleep((slot_deadline - now).min(poll_slice));
        snap = tasks.sampler.refresh()?;
    }
    if !own.is_owner(tasks) {
        return None;
    }
    // Pre-stage SetSkillMode (including armed_reflex_skill_id) BEFORE StartPolicy, reverting
    // scene state cleanly if Core rejects or supersedes episode start.
    let Ok(staged) = tasks
        .scene
        .stage_skill_mode_slot0(skill_id, armed_reflex_skill_id)
    else {
        return None;
    };
    let started = start_episode_skill(tasks, own, skill_id, arm_safety_reflex);
    if started.is_none() {
        let _ = tasks.scene.revert_staged_skill_mode(staged);
    }
    started
}

fn poll_until_event(
    tasks: &TaskExecutor,
    own: &RunOwnership,
    baseline: StartedEpisodeMotion,
    active_input: Option<&SkillInput>,
    deadline: Instant,
    poll_interval: Duration,
) -> EpisodePollEvent {
    while Instant::now() < deadline {
        if !own.is_owner(tasks) {
            return EpisodePollEvent::ExternalPreemption;
        }
        if let Some(inp) = active_input {
            send_episode_input(
                tasks,
                &own.permit,
                baseline.boot_id,
                baseline.generation,
                inp,
            );
        }
        if let Some(snap) = tasks.sampler.refresh() {
            let ev = classify_episode_snapshot(baseline, &snap);
            if ev != EpisodePollEvent::Running {
                return ev;
            }
        }
        let rem = deadline.saturating_duration_since(Instant::now());
        thread::sleep(rem.min(poll_interval));
    }
    EpisodePollEvent::TimedOut
}

fn run_sim_test_loop(
    proxy: SimWorldProxy,
    test_skill_id: String,
    spec: SimTestSpec,
    scene_cat: SceneTestCatalog,
    tasks: Arc<TaskExecutor>,
    initial_motion: StartedEpisodeMotion,
    own: RunOwnership,
) {
    let mut rng = Rng64::from_clock();
    let mut episode: u64 = 1;
    let mut push_seq: u64 = 0;
    let mut cur_motion = initial_motion;
    let mut already_started_stand = true;
    let armed_reflex_id = spec.has_safety_reflex.then_some(test_skill_id.as_str());

    let set_phase = |scenario: &str, phase: &str, ep: u64, pseq: u64, force_n: f64| {
        own.set_status_if_owner(
            tasks.as_ref(),
            SimTestStatus {
                active: true,
                skill_id: test_skill_id.clone(),
                scenario: scenario.to_owned(),
                phase: phase.to_owned(),
                episode: ep,
                push_seq: pseq,
                push_force_n: force_n,
            },
        );
    };

    loop {
        if !own.is_owner(tasks.as_ref()) {
            break;
        }
        let Ok((sc, matched_cap)) = pick_scenario(&spec, &scene_cat.capabilities, &mut rng) else {
            break;
        };
        let scenario_label = sc.display_label();

        // 1. Prepare Slot 0 using either the test skill directly or a capability-matched skill.
        let mut active_input: Option<SkillInput> = None;
        if let Some(cap) = matched_cap {
            already_started_stand = false;
            set_phase(scenario_label, "resetting", episode, push_seq, 0.0);
            let Some(next_motion) = reset_and_start_slot0(
                &proxy,
                tasks.as_ref(),
                &cap.skill_id,
                spec.has_safety_reflex,
                armed_reflex_id,
                cur_motion.generation,
                &own,
            ) else {
                if !sleep_cancellable(&own, tasks.as_ref(), RETRY_RESET_BACKOFF) {
                    break;
                }
                continue;
            };
            cur_motion = next_motion;
            let zero_input = SkillInput {
                channels: cap
                    .channels
                    .iter()
                    .map(|c| SkillChannelValue {
                        channel_id: c.id.clone(),
                        value_ticks: c.origin_ticks,
                    })
                    .collect(),
            };
            if sc.warmup_s > 0.0 {
                let warm_end = Instant::now() + Duration::from_secs_f64(sc.warmup_s);
                loop {
                    if !own.is_owner(tasks.as_ref()) {
                        break;
                    }
                    send_episode_input(
                        tasks.as_ref(),
                        &own.permit,
                        cur_motion.boot_id,
                        cur_motion.generation,
                        &zero_input,
                    );
                    let now = Instant::now();
                    if now >= warm_end {
                        break;
                    }
                    thread::sleep((warm_end - now).min(WARMUP_INPUT_REFRESH_INTERVAL));
                }
            }
            if !own.is_owner(tasks.as_ref()) {
                break;
            }
            active_input = Some(sample_channel_ticks(cap, sc, &mut rng));
        } else if !already_started_stand {
            set_phase(scenario_label, "resetting", episode, push_seq, 0.0);
            let Some(next_motion) = reset_and_start_slot0(
                &proxy,
                tasks.as_ref(),
                &test_skill_id,
                spec.has_safety_reflex,
                armed_reflex_id,
                cur_motion.generation,
                &own,
            ) else {
                if !sleep_cancellable(&own, tasks.as_ref(), RETRY_RESET_BACKOFF) {
                    break;
                }
                continue;
            };
            cur_motion = next_motion;
            if !sleep_cancellable(&own, tasks.as_ref(), POST_START_SETTLE_WINDOW) {
                break;
            }
        } else {
            already_started_stand = false;
            if !sleep_cancellable(&own, tasks.as_ref(), POST_START_SETTLE_WINDOW) {
                break;
            }
        }

        // 2. Run pre-disturbance phase for declared `delay_s`.
        set_phase(scenario_label, scenario_label, episode, push_seq, 0.0);
        let delay = Duration::from_secs_f64(rng.range(sc.delay_s.0, sc.delay_s.1));
        let push_at = Instant::now() + delay;
        let mut triggered = false;
        let mut ended_early = false;
        match poll_until_event(
            tasks.as_ref(),
            &own,
            cur_motion,
            active_input.as_ref(),
            push_at,
            PRE_PUSH_POLL_INTERVAL,
        ) {
            EpisodePollEvent::ReflexTriggered(next) => {
                triggered = true;
                cur_motion = next;
            }
            EpisodePollEvent::ExternalPreemption => break,
            EpisodePollEvent::EndedWithoutReflex => {
                ended_early = true;
            }
            EpisodePollEvent::TimedOut | EpisodePollEvent::Running => {}
        }
        if !own.is_owner(tasks.as_ref()) {
            break;
        }

        // 3. Apply declared physical push impulse (and retry up to `sc.max_push_attempts`).
        let control_period_ns = tasks
            .sampler
            .effective_control_period_ns(tasks.topology.control_hz);
        let min_step_ms = u32::try_from(control_period_ns.div_ceil(1_000_000).max(1)).unwrap_or(1);
        let mut scale = 1.0f64;
        let mut preempted = false;
        let mut push_failed = false;
        for attempt in 0..sc.max_push_attempts {
            if triggered || ended_early || !own.is_owner(tasks.as_ref()) {
                break;
            }
            let angle = rng.range(0.0, TAU);
            let ratio = rng.range(sc.impulse_weight_ratio.0, sc.impulse_weight_ratio.1);
            let mag = (scene_cat.robot_mass_kg * ratio * scale).min(sc.max_force_n);
            let dur_ms = ((rng.range(sc.duration_s.0, sc.duration_s.1) * 1000.0).round() as u32)
                .max(min_step_ms);
            let force = [mag * angle.cos(), mag * angle.sin(), 0.0];
            push_seq = push_seq.saturating_add(1);
            if !own.is_owner(tasks.as_ref()) {
                preempted = true;
                break;
            }
            let push_confirmed = proxy
                .apply_disturbance(force, dur_ms)
                .ok()
                .and_then(|v| v.get("ok").and_then(Value::as_bool))
                == Some(true);
            if !push_confirmed {
                push_failed = true;
                set_phase(scenario_label, "push_failed", episode, push_seq, 0.0);
                break;
            }
            set_phase(scenario_label, "pushing", episode, push_seq, mag);

            let wait_until = Instant::now() + Duration::from_secs_f64(sc.retry_after_s);
            match poll_until_event(
                tasks.as_ref(),
                &own,
                cur_motion,
                active_input.as_ref(),
                wait_until,
                PUSH_WAIT_POLL_INTERVAL,
            ) {
                EpisodePollEvent::ReflexTriggered(next) => {
                    triggered = true;
                    cur_motion = next;
                }
                EpisodePollEvent::ExternalPreemption => {
                    preempted = true;
                    break;
                }
                EpisodePollEvent::EndedWithoutReflex => {
                    ended_early = true;
                    break;
                }
                EpisodePollEvent::TimedOut | EpisodePollEvent::Running => {}
            }
            if !triggered && !ended_early && attempt + 1 < sc.max_push_attempts {
                scale *= sc.retry_scale;
                let rdelay = rng.range(sc.retry_delay_s.0, sc.retry_delay_s.1);
                if !sleep_cancellable(&own, tasks.as_ref(), Duration::from_secs_f64(rdelay)) {
                    preempted = true;
                    break;
                }
            }
        }
        if preempted || !own.is_owner(tasks.as_ref()) {
            break;
        }

        // 4. Only enter `protecting` when a REAL reflex trigger occurred.
        let mut upright_settled = false;
        if triggered {
            set_phase(scenario_label, "protecting", episode, push_seq, 0.0);
            let protect_deadline = Instant::now() + Duration::from_secs_f64(spec.protect_timeout_s);
            while Instant::now() < protect_deadline {
                if !own.is_owner(tasks.as_ref()) {
                    break;
                }
                if let Some(snap) = tasks.sampler.refresh() {
                    if snap.boot_id != cur_motion.boot_id {
                        break;
                    }
                    cur_motion.generation = snap.generation;
                    cur_motion.reflex_trigger_seq =
                        cur_motion.reflex_trigger_seq.max(snap.reflex_trigger_seq);
                    if !snap.reflex_active && snap.mode == MotionMode::Standby {
                        break;
                    }
                    if !snap.reflex_active
                        && snap.mode == MotionMode::Manual
                        && snap.phase == MotionPhase::HoldSettled
                        && snap.termination_reason == TerminationReason::FallProtected
                    {
                        upright_settled = true;
                        break;
                    }
                }
                let rem = protect_deadline.saturating_duration_since(Instant::now());
                thread::sleep(rem.min(PROTECT_POLL_INTERVAL));
            }
            if !own.is_owner(tasks.as_ref()) {
                break;
            }
            set_phase(scenario_label, "observing", episode, push_seq, 0.0);
        } else if !push_failed {
            let phase_name = if ended_early {
                "ended_without_reflex"
            } else {
                "not_triggered"
            };
            set_phase(scenario_label, phase_name, episode, push_seq, 0.0);
        }

        let obs_s = if upright_settled {
            spec.observe_settled_s
        } else {
            spec.observe_timeout_s
        };
        if !sleep_cancellable(&own, tasks.as_ref(), Duration::from_secs_f64(obs_s)) {
            break;
        }
        if !spec.auto_reset {
            break;
        }
        episode = episode.saturating_add(1);
    }

    own.finish_if_owner(&tasks.scene, &proxy);
}
