// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! End-to-end regression tests driving BOTH real production `WorldEngine` Slot 0
//! (`Slot0ReflexTracker`) AND real production `FleetManager` + `CompanionBrain` (`RobotSlice` +
//! `FallReflexRuntime` + `SkillSuccessTracker`) over identical MuJoCo physics trajectories, plus
//! `WorldEngine::clear_skill_mode` rollback verification.

mod support;

use std::{
    collections::BTreeMap,
    sync::{
        Arc,
        atomic::{AtomicU64, Ordering},
    },
};

use onboard_robot_control_policy::{
    EvaluationFailureKind, FallReflexRuntime, ProtectingEpisode, ReflexSpec, ReflexStepDecision,
};
use onboard_sim_engine::{
    ReflexStepEvaluator, SharedPolicyCatalog, SharedReflexSkill, SkillActuationProfile,
    Slot0StepCommand, WorldEngine,
};
use onboard_sim_mujoco::MujocoRuntime;
use onboard_sim_scenario::{SimTestScenario, SimTestSpec};
use serde_json::json;
use support::{
    PERIOD_NS, build_test_engine, device_state_from_snapshot, make_fall_reflex_runtime,
    make_preloaded_reflex, make_test_reflex_spec, step_reflex_runtime,
};
use tempfile::TempDir;

/// Production `ReflexStepEvaluator` fed directly into `SharedReflexSkill` -> `CompanionBrain`
/// (exact same `FallReflexRuntime::step_episode_with` path as ONNX `ReflexPolicy`).
struct ScriptedReflexEvaluator {
    protect_step: AtomicU64,
    hip_target_fn: fn(u64) -> f32,
}

impl ScriptedReflexEvaluator {
    fn new(hip_target_fn: fn(u64) -> f32) -> Arc<Self> {
        Arc::new(Self {
            protect_step: AtomicU64::new(0),
            hip_target_fn,
        })
    }
}

impl ReflexStepEvaluator for ScriptedReflexEvaluator {
    fn evaluate_direct(
        &self,
        _snapshot: &[f64],
        out_positions: &mut [f64],
        out_raw: &mut [f64],
    ) -> Result<(), EvaluationFailureKind> {
        let t = self.protect_step.fetch_add(1, Ordering::Relaxed) + 1;
        out_positions.fill(0.0);
        out_positions[0] = f64::from((self.hip_target_fn)(t));
        out_raw.fill(0.0);
        Ok(())
    }
}

fn build_companion_catalog(
    spec: &ReflexSpec,
    robot_mass_kg: f64,
    push_force_n: f64,
    push_ms: u32,
    hip_target_fn: fn(u64) -> f32,
) -> Arc<SharedPolicyCatalog> {
    let dur_s = f64::from(push_ms) / 1000.0;
    let ratio = (push_force_n / robot_mass_kg.max(0.1)).max(0.01);
    let sim_test = SimTestSpec {
        observe_settled_s: 0.12,
        observe_timeout_s: 0.24,
        protect_timeout_s: 2.0,
        auto_reset: true,
        has_safety_reflex: true,
        arming_gravity: Some([0.0, 0.0, -1.0]),
        arming_max_tilt_rad: Some(0.35),
        scenarios: vec![SimTestScenario {
            kind: "stand_disturbance".to_owned(),
            label: Some("stand_disturbance".to_owned()),
            weight: 1.0,
            delay_s: (0.06, 0.06),
            duration_s: (dur_s, dur_s),
            impulse_weight_ratio: (ratio, ratio),
            retry_after_s: 0.24,
            retry_delay_s: (0.10, 0.10),
            retry_scale: 1.0,
            warmup_s: 0.0,
            min_speed_fraction: 0.0,
            max_speed_fraction: 0.0,
            positive_direction_bias: 0.0,
            max_force_n: push_force_n.max(40.0),
            max_push_attempts: 1,
            secondary_channel_scale: 0.0,
            tertiary_channel_scale: 0.0,
            channel_scales: BTreeMap::new(),
            req_completion_kind: None,
            req_posture_compatible: false,
        }],
    };
    let reflex = SharedReflexSkill {
        skill_id: "fall_protection".to_owned(),
        evaluator: ScriptedReflexEvaluator::new(hip_target_fn),
        preloaded_template: make_preloaded_reflex(spec),
        spec: spec.clone(),
        period_s: 0.02,
        actuation: SkillActuationProfile {
            kp_gain: 48.0,
            kd_gain: 160.0,
            voltage_v: 8.2,
            delay_steps: 0,
            ccd_iterations: 50,
            multi_ccd: false,
        },
        simulation_test: Some(sim_test),
    };
    Arc::new(SharedPolicyCatalog {
        reflex: Some(reflex),
        continuous_skills: BTreeMap::new(),
        capabilities: Vec::new(),
    })
}

#[derive(Clone, Copy)]
enum EpisodeStopMode {
    CompleteNormally,
    StopPrePush,
    StopInUntriggeredObserve,
    StopMidProtect,
    StopInRecoveredObserve,
}

#[allow(clippy::too_many_arguments)]
fn run_slot0_episode(
    engine: &mut WorldEngine,
    core_reflex: &mut FallReflexRuntime,
    slot_clock: &mut u64,
    next_gen: &mut u64,
    push_force: [f64; 3],
    push_ms: u32,
    hip_target_fn: fn(u64) -> f32,
    mode: EpisodeStopMode,
    expect_decision: Option<ReflexStepDecision>,
) {
    let _ = engine.disable_domains(true, false, false);
    let reset_snap = engine.reset_pose("fall_protection", true).expect("reset");
    engine
        .set_skill_mode(
            "fall_protection",
            true,
            Some(true),
            Some("fall_protection"),
            None,
        )
        .expect("arm slot0");
    core_reflex.abort_rt();

    let mut active_gen = *next_gen;
    *next_gen += 1;
    let mut core_ep: Option<ProtectingEpisode> = None;
    let mut core_decision: Option<ReflexStepDecision> = None;
    let mut body_energized = true;
    let mut last_snap = reset_snap;
    let mut protect_ticks: u64 = 0;

    for _ in 0..3 {
        let now_ns = *slot_clock * PERIOD_NS;
        let dev = device_state_from_snapshot(&last_snap, *slot_clock, now_ns);
        assert!(
            core_reflex
                .try_trigger_episode_rt(&dev, now_ns, true)
                .is_none()
        );
        let cmd = Slot0StepCommand {
            generation: Some(active_gen),
            torque_on_mask: 1,
            gimbal_stopped: false,
            ..Default::default()
        };
        last_snap = engine.tick(&cmd).expect("slot0 arm tick");
        *slot_clock += 1;
    }

    if matches!(mode, EpisodeStopMode::StopPrePush) {
        let _ = engine.set_sim_test_active(false);
        return;
    }

    let _ = engine
        .apply_disturbance(push_force, push_ms)
        .expect("slot0 push");

    for tick_idx in 0..85u64 {
        let now_ns = *slot_clock * PERIOD_NS;
        let dev = device_state_from_snapshot(&last_snap, *slot_clock, now_ns);
        let mut cut_torque_after_tick = false;
        let mut hip_tgt = 0.0f32;

        if let Some(mut ep) = core_ep.take() {
            core_reflex.observe_active_episode_rt(&dev, now_ns, &ep);
            let dec = step_reflex_runtime(core_reflex, &mut ep, &dev, now_ns);
            protect_ticks += 1;
            hip_tgt = hip_target_fn(protect_ticks);
            match dec {
                ReflexStepDecision::Active => core_ep = Some(ep),
                ReflexStepDecision::UprightRecovered => core_decision = Some(dec),
                ReflexStepDecision::CompletedRelease => {
                    core_decision = Some(dec);
                    cut_torque_after_tick = true;
                }
            }
        } else if core_decision.is_none()
            && let Some(mut ep) = core_reflex.try_trigger_episode_rt(&dev, now_ns, body_energized)
        {
            active_gen = *next_gen;
            *next_gen += 1;
            let dec = step_reflex_runtime(core_reflex, &mut ep, &dev, now_ns);
            protect_ticks = 1;
            hip_tgt = hip_target_fn(protect_ticks);
            match dec {
                ReflexStepDecision::Active => core_ep = Some(ep),
                ReflexStepDecision::UprightRecovered => core_decision = Some(dec),
                ReflexStepDecision::CompletedRelease => {
                    core_decision = Some(dec);
                    cut_torque_after_tick = true;
                }
            }
        }

        let mut cmd = Slot0StepCommand {
            generation: body_energized.then_some(active_gen),
            torque_on_mask: u32::from(body_energized),
            gimbal_stopped: false,
            ..Default::default()
        };
        cmd.target_rad[0] = hip_tgt;
        last_snap = engine.tick(&cmd).expect("slot0 step tick");
        *slot_clock += 1;

        if matches!(mode, EpisodeStopMode::StopMidProtect)
            && core_ep.is_some()
            && protect_ticks == 2
        {
            let _ = engine.set_sim_test_active(false);
            return;
        }
        if cut_torque_after_tick {
            let _ = engine.disable_domains(true, false, false);
            body_energized = false;
        }
        if core_decision.is_some() {
            if matches!(mode, EpisodeStopMode::StopInRecoveredObserve) {
                let _ = engine.set_sim_test_active(false);
                return;
            }
            for _ in 0..4 {
                let obs_cmd = Slot0StepCommand {
                    generation: body_energized.then_some(active_gen),
                    torque_on_mask: u32::from(body_energized),
                    gimbal_stopped: false,
                    ..Default::default()
                };
                let _ = engine.tick(&obs_cmd).expect("slot0 observe tick");
                *slot_clock += 1;
            }
            break;
        }
        if expect_decision.is_none() && tick_idx >= 16 {
            if matches!(mode, EpisodeStopMode::StopInUntriggeredObserve) {
                let _ = engine.set_sim_test_active(false);
                return;
            }
            break;
        }
    }

    assert_eq!(core_decision, expect_decision, "Slot 0 decision mismatch");
    let _ = engine.disable_domains(true, false, false);
    let _ = engine
        .reset_pose("fall_protection", true)
        .expect("end reset");
}

/// Runs ONE episode purely through the REAL production `FleetManager` + `CompanionBrain`
/// (`RobotSlice::run_companion_reflex_pre` -> `CompanionBrain::step_reflex_pre` ->
/// `run_physics_substeps` -> `FleetManager::post_tick` -> `CompanionBrain::step_reflex_post`).
#[allow(clippy::too_many_arguments)]
fn run_production_fleet_companion_episode(
    engine: &mut WorldEngine,
    spec: &ReflexSpec,
    robot_mass_kg: f64,
    push_force_n: f64,
    push_ms: u32,
    hip_target_fn: fn(u64) -> f32,
    mode: EpisodeStopMode,
) {
    let before_eps = engine
        .skill_eval_snapshot()
        .and_then(|v| v["episodes"].as_u64())
        .unwrap_or(0);
    let catalog =
        build_companion_catalog(spec, robot_mass_kg, push_force_n, push_ms, hip_target_fn);
    let _ = engine
        .attach_fleet_with_catalog(2, catalog)
        .expect("attach real fleet");
    // Keep Slot 0 completely passive (no armed reflex, never pushed) so 100% of `skill_eval`
    // transitions come exclusively from the real production CompanionBrain on Slot 1!
    engine
        .set_skill_mode("fall_protection", false, Some(true), None, None)
        .expect("enable fleet reflex mode");
    let passive_slot0 = Slot0StepCommand {
        generation: Some(1),
        torque_on_mask: 0,
        ..Default::default()
    };

    let mut saw_protecting = false;
    let mut protect_ticks = 0u64;
    let mut saw_pushing = false;
    let mut post_push_ticks = 0u64;
    let mut completed = false;

    for tick in 0..120u64 {
        let snap = engine.tick(&passive_slot0).expect("fleet tick");
        let fleet = snap.fleet_payload.as_ref().expect("fleet payload");
        let protecting = fleet["protecting_count"].as_u64().unwrap_or(0) > 0;
        let pushing = fleet["pushing_count"].as_u64().unwrap_or(0) > 0;
        let cur_eps = snap
            .skill_eval
            .as_ref()
            .and_then(|v| v["episodes"].as_u64())
            .unwrap_or(0);

        if pushing {
            saw_pushing = true;
            post_push_ticks = 0;
        } else if saw_pushing {
            post_push_ticks += 1;
        }

        if protecting {
            saw_protecting = true;
            protect_ticks += 1;
        }

        match mode {
            EpisodeStopMode::StopPrePush if tick == 1 => {
                assert!(!saw_pushing, "must still be pre-push at tick 1");
                let _ = engine.set_sim_test_active(false);
                completed = true;
                break;
            }
            EpisodeStopMode::StopMidProtect if protecting && protect_ticks == 2 => {
                let _ = engine.set_sim_test_active(false);
                completed = true;
                break;
            }
            EpisodeStopMode::StopInRecoveredObserve if saw_protecting && !protecting => {
                // CompanionBrain just transitioned from Protecting -> Observe (`UprightRecovered`).
                assert_eq!(
                    cur_eps, before_eps,
                    "must still be in observe window before stop"
                );
                let _ = engine.set_sim_test_active(false);
                completed = true;
                break;
            }
            EpisodeStopMode::StopInUntriggeredObserve if saw_pushing && post_push_ticks == 15 => {
                // CompanionBrain exhausted retry_after_s (12 ticks) and entered Observe with
                // `NotTriggered` (observe_timeout_s = 12 ticks, so tick +15 is mid-Observe!).
                assert!(
                    !saw_protecting,
                    "untriggered episode must not trigger reflex"
                );
                assert_eq!(cur_eps, before_eps, "must still be mid-Observe before stop");
                let _ = engine.set_sim_test_active(false);
                completed = true;
                break;
            }
            EpisodeStopMode::CompleteNormally if cur_eps > before_eps => {
                completed = true;
                break;
            }
            _ => {}
        }
    }

    assert!(
        completed,
        "production FleetManager + CompanionBrain did not reach expected lifecycle point (saw_pushing={saw_pushing}, saw_protecting={saw_protecting}, protect_ticks={protect_ticks}, post_push_ticks={post_push_ticks}, eval={:?})",
        engine.skill_eval_snapshot()
    );
    // Detach fleet cleanly so next episode can bind its scenario catalog while preserving `skill_eval`.
    let _ = engine.set_multi_robot(false, None).expect("detach fleet");
}

#[test]
fn real_production_slot0_and_fleet_companion_brain_lifecycle_parity() {
    let Ok(runtime) = MujocoRuntime::load_discovered(None) else {
        eprintln!("Skipping P1-28 real lifecycle parity test: MuJoCo 4.0.1 library not configured");
        return;
    };
    // Axially symmetric weeble-wobble robot so CompanionBrain's real random push azimuth produces
    // deterministic physics identical to Slot 0's +X push!
    let robot_xml = r#"
<mujoco model="slot0_companion_parity">
  <compiler angle="radian" meshdir="../meshes/visual"/>
  <option viscosity="1.2" density="8.0"/>
  <asset><mesh name="box_mesh" file="box.stl"/></asset>
  <worldbody>
    <body name="base" pos="0 0 0.28">
      <freejoint name="root"/>
      <inertial pos="0 0 0.08" mass="0.1" diaginertia="0.0005 0.0005 0.0005"/>
      <geom name="base_vis" type="mesh" mesh="box_mesh" contype="0" conaffinity="0"/>
      <geom name="torso_col" type="sphere" pos="0 0 0.08" size="0.045" contype="1" conaffinity="1"/>
      <body name="foot_ball" pos="0 0 -0.14">
        <inertial pos="0 0 -0.09" mass="1.5" diaginertia="0.006 0.006 0.006"/>
        <geom name="base_col" type="sphere" size="0.14" friction="1.0 0.05 0.05" contype="1" conaffinity="1"/>
      </body>
      <body name="leg" pos="0 0.18 -0.14">
        <inertial pos="0 0 0" mass="0.01" diaginertia="0.0001 0.0001 0.0001"/>
        <joint name="hip_l" type="hinge" axis="0 1 0" limited="true" range="-0.5 0.5" damping="0.3" solreflimit="0.08 0.5"/>
        <geom name="leg_col" type="sphere" size="0.02" contype="0" conaffinity="0"/>
      </body>
      <body name="head_link" pos="0 0 0.22">
        <joint name="head_pitch" type="hinge" axis="0 1 0" limited="true" range="-2.0 2.0" damping="3.0"/>
        <geom name="head_col" type="sphere" size="0.07" mass="0.05" friction="0.01 0.001 0.0001" solref="0.02 2.0" contype="1" conaffinity="1"/>
      </body>
    </body>
  </worldbody>
</mujoco>
"#;
    let pose = json!({
        "joint_positions_rad": { "hip_l": 0.0 },
        "root_position_m": [0.0, 0.0, 0.28],
        "root_orientation_wxyz": [1.0, 0.0, 0.0, 0.0]
    });
    let spec = make_test_reflex_spec(60, 4, 59, 3);
    let mut skills = BTreeMap::new();
    skills.insert(
        "fall_protection".to_owned(),
        json!({
            "safety_reflex": serde_json::to_value(&spec).unwrap(),
            "simulation_test": {
                "success_criteria": {
                    "forbid_body_group_contacts": ["gimbal_subtree"],
                    "forbid_self_collision": true,
                    "max_joint_limit_excursion_rad": 0.0
                }
            }
        }),
    );

    let tmp_s0 = TempDir::new().unwrap();
    let tmp_fl = TempDir::new().unwrap();
    let mut slot0_engine = build_test_engine(
        runtime.clone(),
        tmp_s0.path(),
        robot_xml,
        pose.clone(),
        skills.clone(),
        10,
    );
    let mut fleet_engine = build_test_engine(runtime, tmp_fl.path(), robot_xml, pose, skills, 10);
    let robot_mass_kg = fleet_engine.ready_metadata().robot_mass_kg;
    let mut core_reflex = make_fall_reflex_runtime(&spec);

    slot0_engine
        .set_skill_mode(
            "fall_protection",
            false,
            Some(true),
            Some("fall_protection"),
            None,
        )
        .expect("slot0 set_skill_mode");

    let (mut slot_clock, mut next_gen) = (1u64, 1u64);
    struct ParityCase {
        label: &'static str,
        s0_force: [f64; 3],
        s0_ms: u32,
        c_fx: f64,
        c_ms: u32,
        hip_fn: fn(u64) -> f32,
        mode: EpisodeStopMode,
        expect_dec: Option<ReflexStepDecision>,
    }
    // CompanionBrain stops applying its disturbance the tick FallReflexRuntime triggers, whereas
    // Slot 0's apply_disturbance runs for `s0_ms` (clamped to MAX_DIRECT_FORCE_N=40N); so
    // head_contact_brace uses a diagonal push on Slot 0 and higher pre-trigger pulse on Companion.
    let cases = [
        ParityCase {
            label: "pre_push_stop",
            s0_force: [16.0, 0.0, 0.0],
            s0_ms: 80,
            c_fx: 22.0,
            c_ms: 80,
            hip_fn: |_| 0.0,
            mode: EpisodeStopMode::StopPrePush,
            expect_dec: None,
        },
        ParityCase {
            label: "clean_recovery",
            s0_force: [16.0, 0.0, 0.0],
            s0_ms: 80,
            c_fx: 22.0,
            c_ms: 80,
            hip_fn: |_| 0.0,
            mode: EpisodeStopMode::CompleteNormally,
            expect_dec: Some(ReflexStepDecision::UprightRecovered),
        },
        ParityCase {
            label: "buckled_leg_brace",
            s0_force: [16.0, 0.0, 0.0],
            s0_ms: 80,
            c_fx: 22.0,
            c_ms: 80,
            hip_fn: |_| 0.38,
            mode: EpisodeStopMode::CompleteNormally,
            expect_dec: Some(ReflexStepDecision::CompletedRelease),
        },
        ParityCase {
            label: "head_contact_brace",
            s0_force: [36.0, 0.0, -10.0],
            s0_ms: 300,
            c_fx: 420.0,
            c_ms: 80,
            hip_fn: |_| 0.0,
            mode: EpisodeStopMode::CompleteNormally,
            expect_dec: Some(ReflexStepDecision::CompletedRelease),
        },
        ParityCase {
            label: "joint_limit_recovery",
            s0_force: [16.0, 0.0, 0.0],
            s0_ms: 80,
            c_fx: 22.0,
            c_ms: 80,
            hip_fn: |t| if t <= 8 { 1.5 } else { 0.0 },
            mode: EpisodeStopMode::CompleteNormally,
            expect_dec: Some(ReflexStepDecision::UprightRecovered),
        },
        ParityCase {
            label: "untriggered_complete",
            s0_force: [1.0, 0.0, 0.0],
            s0_ms: 20,
            c_fx: 1.0,
            c_ms: 20,
            hip_fn: |_| 0.0,
            mode: EpisodeStopMode::CompleteNormally,
            expect_dec: None,
        },
        ParityCase {
            label: "untriggered_observe_stop",
            s0_force: [1.0, 0.0, 0.0],
            s0_ms: 20,
            c_fx: 1.0,
            c_ms: 20,
            hip_fn: |_| 0.0,
            mode: EpisodeStopMode::StopInUntriggeredObserve,
            expect_dec: None,
        },
        ParityCase {
            label: "mid_protect_stop",
            s0_force: [16.0, 0.0, 0.0],
            s0_ms: 80,
            c_fx: 22.0,
            c_ms: 80,
            hip_fn: |_| 0.0,
            mode: EpisodeStopMode::StopMidProtect,
            expect_dec: None,
        },
        ParityCase {
            label: "recovered_observe_stop",
            s0_force: [16.0, 0.0, 0.0],
            s0_ms: 80,
            c_fx: 22.0,
            c_ms: 80,
            hip_fn: |_| 0.0,
            mode: EpisodeStopMode::StopInRecoveredObserve,
            expect_dec: Some(ReflexStepDecision::UprightRecovered),
        },
    ];

    for c in cases {
        run_slot0_episode(
            &mut slot0_engine,
            &mut core_reflex,
            &mut slot_clock,
            &mut next_gen,
            c.s0_force,
            c.s0_ms,
            c.hip_fn,
            c.mode,
            c.expect_dec,
        );
        run_production_fleet_companion_episode(
            &mut fleet_engine,
            &spec,
            robot_mass_kg,
            c.c_fx,
            c.c_ms,
            c.hip_fn,
            c.mode,
        );
        let s0_snap = slot0_engine.skill_eval_snapshot().expect("slot0 eval");
        let fl_snap = fleet_engine.skill_eval_snapshot().expect("fleet eval");
        assert_eq!(
            s0_snap, fl_snap,
            "Slot 0 and production FleetManager+CompanionBrain diverged after {:?}!\nSlot 0: {s0_snap}\nFleet:  {fl_snap}",
            c.label
        );
    }

    let final_snap = slot0_engine.skill_eval_snapshot().expect("final eval");
    assert_eq!(final_snap["episodes"], 6, "snap={final_snap}");
    assert_eq!(final_snap["passed"], 4, "snap={final_snap}");
    assert_eq!(final_snap["recovered"], 3, "snap={final_snap}");
    assert_eq!(final_snap["braced"], 2, "snap={final_snap}");
    assert_eq!(final_snap["not_triggered"], 1, "snap={final_snap}");
    assert_eq!(
        final_snap["failures"]["body_group_contact"], 1,
        "snap={final_snap}"
    );
    assert_eq!(
        final_snap["failures"]["joint_limit"], 1,
        "snap={final_snap}"
    );
    assert_eq!(final_snap["active_episodes"], 0, "snap={final_snap}");

    // Verify `clear_skill_mode(false)` reverts staged/active skill mode and fleet back to neutral.
    let ack = fleet_engine
        .clear_skill_mode(false)
        .expect("clear_skill_mode");
    assert!(ack.active_mode.is_none());
    assert!(ack.armed_reflex_skill_id.is_none());
    assert_eq!(ack.sim_test_active, Some(false));
    assert!(fleet_engine.skill_eval_snapshot().is_none());
}

#[test]
fn slot0_never_fabricates_recovery_without_contract_or_before_settle() {
    let Ok(runtime) = MujocoRuntime::load_discovered(None) else {
        eprintln!("Skipping P1-28 contract guard test: MuJoCo 4.0.1 library not configured");
        return;
    };
    let xml = r#"
<mujoco model="slot0_no_contract">
  <compiler angle="radian" meshdir="../meshes/visual"/>
  <asset><mesh name="box_mesh" file="box.stl"/></asset>
  <worldbody>
    <body name="base" pos="0 0 0.24">
      <freejoint name="root"/>
      <geom name="base_vis" type="mesh" mesh="box_mesh" contype="0" conaffinity="0"/>
      <geom name="base_col" type="box" size="0.12 0.12 0.12" mass="2.0"/>
      <body name="leg" pos="0 0 -0.18">
        <joint name="hip_l" type="hinge" axis="0 1 0" limited="true" range="-0.5 0.5"/>
        <geom name="leg_col" type="box" size="0.12 0.12 0.05" mass="1.0"/>
      </body>
      <body name="head_link" pos="0 0 0.18">
        <joint name="head_pitch" type="hinge" axis="0 1 0" limited="true" range="-2.0 2.0"/>
        <geom name="head_col" type="sphere" size="0.04" mass="0.2"/>
      </body>
    </body>
  </worldbody>
</mujoco>
"#;
    let pose = json!({
        "joint_positions_rad": { "hip_l": 0.0 },
        "root_position_m": [0.0, 0.0, 0.24],
        "root_orientation_wxyz": [1.0, 0.0, 0.0, 0.0]
    });
    let mut skills = BTreeMap::new();
    skills.insert(
        "fall_protection".to_owned(),
        json!({
            "simulation_test": {
                "success_criteria": {
                    "forbid_body_group_contacts": ["gimbal_subtree"],
                    "forbid_self_collision": true,
                    "max_joint_limit_excursion_rad": 0.0
                }
            }
        }),
    );
    let tmp = TempDir::new().unwrap();
    let mut engine = build_test_engine(runtime, tmp.path(), xml, pose, skills, 5);
    engine
        .set_skill_mode(
            "fall_protection",
            false,
            Some(true),
            Some("fall_protection"),
            Some(1),
        )
        .expect("set_skill_mode");
    let mut cmd = Slot0StepCommand {
        generation: Some(1),
        torque_on_mask: 1,
        ..Default::default()
    };
    let _ = engine.tick(&cmd).expect("pre-push");
    let _ = engine.apply_disturbance([0.5, 0.0, 0.0], 20).expect("push");
    cmd.generation = Some(2);
    for _ in 0..8 {
        let _ = engine
            .tick(&cmd)
            .expect("energized upright without contract");
    }
    let _ = engine
        .reset_pose("fall_protection", true)
        .expect("reset mid-protect");
    let snap = engine.skill_eval_snapshot().expect("eval snapshot");
    assert_eq!(
        snap["episodes"], 0,
        "triggered episode without settle contract MUST abort"
    );
    assert_eq!(snap["recovered"], 0);
    assert_eq!(snap["active_episodes"], 0);
}
