// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Live MuJoCo 1-robot & 6-robot end-to-end integration test and performance benchmark.
//!
//! Runs automatically when both `MUJOCO_LIB_PATH` and `SIM_LIVE_WORKER_CONFIG` are set in the
//! environment; skips cleanly otherwise so offline CI without staged scenes always passes.

use std::{collections::BTreeMap, env, path::PathBuf, time::Instant};

use onboard_sim_engine::{Slot0StepCommand, WorldEngine, WorldEngineConfig};
use onboard_sim_mujoco::{MujocoRuntime, decode_req04_snapshot, encode_req04_snapshot};

#[test]
fn live_single_and_six_robot_world_engine_benchmark() {
    let Ok(cfg_str) = env::var("SIM_LIVE_WORKER_CONFIG") else {
        eprintln!("[skip] SIM_LIVE_WORKER_CONFIG not set");
        return;
    };
    let cfg_path = PathBuf::from(cfg_str);
    if !cfg_path.is_file() {
        eprintln!("[skip] config file missing: {}", cfg_path.display());
        return;
    }
    let runtime =
        MujocoRuntime::load_discovered(None).expect("load libmujoco from MUJOCO_LIB_PATH");
    let cfg = WorldEngineConfig::from_json_file(&cfg_path).expect("load WorldEngineConfig");
    let mut engine = WorldEngine::new(runtime, cfg).expect("initialize WorldEngine");

    let meta = engine.ready_metadata();
    assert!(!meta.body_joint_names.is_empty());
    assert!(meta.robot_mass_kg > 0.5);
    assert_eq!(meta.effective_world_sha256.len(), 64);
    assert_eq!(meta.mjb_sha256.len(), 64);
    assert_eq!(meta.layout_sha256.len(), 64);

    // 1. Single-robot 100-tick benchmark & Req-0x04 PoseSnapshot verification
    let init_snap = engine.snapshot();
    let body_count = meta.body_joint_names.len();
    let all_mask = (1u32 << body_count) - 1;
    let mut cmd = Slot0StepCommand {
        torque_on_mask: all_mask,
        target_rad: init_snap.body_q,
        gimbal_stopped: false,
        gimbal_target_rad: init_snap.gimbal_q,
        ..Default::default()
    };

    let t0 = Instant::now();
    let mut last_snap = init_snap.clone();
    for _ in 0..100 {
        last_snap = engine.tick(&cmd).expect("single-robot tick");
    }
    let single_ms_per_tick = t0.elapsed().as_secs_f64() * 1000.0 / 100.0;
    assert_eq!(last_snap.step, 100);
    assert_eq!(last_snap.body_torque_mask, all_mask);
    assert!(!last_snap.gimbal_stopped);

    let req04 = encode_req04_snapshot(
        last_snap.pose_snapshot.sampled_at_ns,
        &last_snap.pose_snapshot.qpos,
        &last_snap.pose_snapshot.mocap_pos,
        &last_snap.pose_snapshot.mocap_quat,
    )
    .expect("encode Req-0x04");
    let decoded = decode_req04_snapshot(&req04).expect("decode Req-0x04");
    assert_eq!(decoded.qpos.len(), last_snap.pose_snapshot.qpos.len());

    // Disturbance pulse check
    let dist_ack = engine
        .apply_disturbance([15.0, 0.0, 0.0], 100)
        .expect("apply disturbance");
    assert!(dist_ack.applied_force_n.is_some());
    let push_snap = engine.tick(&cmd).expect("disturbance tick");
    assert!(!push_snap.active_pushes.is_empty());

    // Full-world Reset sim check: displacing an interactable sandbox prop & stepping time must
    // be completely restored to t=0 initial coordinates by `reset_pose(..., false)`.
    let n_bodies = init_snap.body_poses.len() / 7;
    let protected = engine.protected_body_ids().clone();
    let mut moved_prop: Option<(usize, [f64; 3])> = None;
    for bid in 1..=n_bodies {
        if protected.contains(&bid) {
            continue;
        }
        if engine
            .validate_and_set_direct_wrench(bid, [25.0, 12.0, 0.0], [0.0; 3], 400)
            .is_ok()
        {
            let base = (bid - 1) * 7;
            let p0 = [
                init_snap.body_poses[base],
                init_snap.body_poses[base + 1],
                init_snap.body_poses[base + 2],
            ];
            let mut moved_snap = push_snap.clone();
            for _ in 0..20 {
                moved_snap = engine.tick(&cmd).expect("prop wrench tick");
            }
            let p1 = [
                moved_snap.body_poses[base],
                moved_snap.body_poses[base + 1],
                moved_snap.body_poses[base + 2],
            ];
            let disp =
                ((p1[0] - p0[0]).powi(2) + (p1[1] - p0[1]).powi(2) + (p1[2] - p0[2]).powi(2))
                    .sqrt();
            if disp > 1e-2 {
                moved_prop = Some((bid, p0));
                break;
            }
        }
    }
    let pre_reset_snap = engine.snapshot();
    assert!(pre_reset_snap.time_s > 0.0);
    let prev_epoch = pre_reset_snap.world_epoch;
    let reset_snap = engine
        .reset_pose("bipedal_walk", false)
        .expect("reset sim to bipedal_walk");
    assert_eq!(reset_snap.world_epoch, prev_epoch + 1);
    assert_eq!(
        reset_snap.time_s, 0.0,
        "full Reset sim must restore simulation time to 0.0"
    );
    if let Some((bid, p0)) = moved_prop {
        let base = (bid - 1) * 7;
        let pr = [
            reset_snap.body_poses[base],
            reset_snap.body_poses[base + 1],
            reset_snap.body_poses[base + 2],
        ];
        let err =
            ((pr[0] - p0[0]).powi(2) + (pr[1] - p0[1]).powi(2) + (pr[2] - p0[2]).powi(2)).sqrt();
        assert!(
            err < 1e-5,
            "full Reset sim must restore sandbox prop body {bid} to initial t=0 pose (err={err})"
        );
    }
    // Empty skill_id resets full world & robot to default canonical pose cleanly.
    let default_reset = engine
        .reset_pose("", false)
        .expect("reset sim to default pose");
    assert_eq!(default_reset.world_epoch, reset_snap.world_epoch + 1);
    assert_eq!(default_reset.time_s, 0.0);
    let reset_snap = engine
        .reset_pose("bipedal_walk", false)
        .expect("restore bipedal_walk before fleet benchmark");
    cmd.target_rad = reset_snap.body_q;

    // 2. Enable 6-robot multi-robot mode (async background compile; poll via ticks until ready)
    let t_compile = Instant::now();
    let mut mr_snap = engine
        .set_multi_robot(true, Some(6))
        .expect("enable 6-robot multi-robot fleet");
    let idle_cmd = Slot0StepCommand::default();
    let deadline = Instant::now() + std::time::Duration::from_secs(30);
    while !engine.is_multi_robot_attached() && Instant::now() < deadline {
        std::thread::sleep(std::time::Duration::from_millis(10));
        mr_snap = engine.tick(&idle_cmd).expect("poll fleet attach tick");
    }
    let compile_ms = t_compile.elapsed().as_secs_f64() * 1000.0;
    assert!(engine.is_multi_robot_attached());
    let fleet = mr_snap.fleet_payload.as_ref().expect("fleet payload");
    assert_eq!(fleet["enabled"], true);
    assert_eq!(fleet["robot_count"], 6);

    // 3. 6-robot continuous locomotion (`bipedal_walk`) benchmark (60 ticks)
    let ack = engine
        .set_skill_mode("bipedal_walk", false, Some(false), None, None)
        .expect("set bipedal_walk");
    assert_eq!(ack.active_mode.as_deref(), Some("bipedal_walk"));
    let mut ch = BTreeMap::new();
    ch.insert("vx".to_owned(), 300);
    engine.set_skill_input(&ch);

    let t_walk = Instant::now();
    let mut walk_snap = mr_snap;
    for _ in 0..60 {
        walk_snap = engine.tick(&cmd).expect("6-robot walk tick");
    }
    let six_walk_ms_per_tick = t_walk.elapsed().as_secs_f64() * 1000.0 / 60.0;
    let wf = walk_snap
        .fleet_payload
        .as_ref()
        .expect("walk fleet payload");
    assert_eq!(wf["mode"], "continuous:bipedal_walk");
    assert_eq!(wf["robot_count"], 6);
    assert!(!wf["poses"].as_array().unwrap().is_empty());

    // 4. 6-robot reflex (`fall_protection`) benchmark (80 ticks)
    let _ = engine
        .set_skill_mode(
            "fall_protection",
            false,
            Some(true),
            Some("fall_protection"),
            Some(1),
        )
        .expect("set fall_protection");
    cmd.generation = Some(1);

    let t_rx = Instant::now();
    let mut rx_snap = walk_snap;
    let mut saw_push = false;
    for _ in 0..80 {
        rx_snap = engine.tick(&cmd).expect("6-robot reflex tick");
        if !rx_snap.active_pushes.is_empty() {
            saw_push = true;
        }
    }
    let six_reflex_ms_per_tick = t_rx.elapsed().as_secs_f64() * 1000.0 / 80.0;
    let rf = rx_snap.fleet_payload.expect("reflex fleet payload");
    assert_eq!(rf["mode"], "reflex");
    assert!(rx_snap.skill_eval.is_some());

    // 5. Detach cleanly back to 1-robot mode and step
    let detach_snap = engine.set_multi_robot(false, None).expect("detach fleet");
    assert!(!engine.is_multi_robot_attached());
    assert!(detach_snap.fleet_payload.is_none());
    let after_detach = engine.tick(&cmd).expect("post-detach tick");
    assert_eq!(after_detach.step, rx_snap.step + 1);

    eprintln!(
        "[bench] 1-robot={single_ms_per_tick:.3} ms/tick | 6-robot compile={compile_ms:.1} ms | \
         6-robot bipedal_walk={six_walk_ms_per_tick:.3} ms/tick | \
         6-robot fall_protection={six_reflex_ms_per_tick:.3} ms/tick | saw_push={saw_push}"
    );
}
