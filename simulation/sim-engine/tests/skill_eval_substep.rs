// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Regression tests for every-substep head-contact, self-collision, and joint-limit
//! violation accumulation across MuJoCo physics substeps.

mod support;

use std::collections::{BTreeMap, BTreeSet};

use onboard_sim_engine::{
    EpisodeOutcome, SkillSuccessCriteria, SkillSuccessTracker, Slot0StepCommand, SlotEvalView,
};
use onboard_sim_mujoco::{MjData, MjSpec, MujocoRuntime, ObjType};
use serde_json::json;
use support::build_test_engine;
use tempfile::TempDir;

#[test]
fn transient_intra_tick_substep_joint_limit_and_head_contact_are_captured() {
    let Ok(runtime) = MujocoRuntime::load_discovered(None) else {
        eprintln!("Skipping P1-29 substep test: MuJoCo 4.0.1 library not configured");
        return;
    };

    // Part A: Head sphere strikes floor during substeps 1..5 and rebounds airborne before substep 10.
    let bounce_xml = r#"
<mujoco model="substep_head_bounce">
  <option timestep="0.002"/>
  <worldbody>
    <geom name="floor" type="plane" size="5 5 0.1" contype="1" conaffinity="1" solref="-40000 -5"/>
    <body name="base" pos="0 0 0.20">
      <freejoint name="root"/>
      <geom name="base_col" type="sphere" size="0.02" pos="0 0 0.20" mass="1.0" contype="0" conaffinity="0"/>
      <body name="head_link" pos="0 0 0">
        <joint name="head_pitch" type="hinge" axis="0 1 0" limited="true" range="-0.5 0.5"/>
        <geom name="head_col" type="sphere" size="0.05" mass="0.5" contype="1" conaffinity="1" solref="-40000 -5"/>
      </body>
    </body>
  </worldbody>
</mujoco>
"#;
    let mut bspec = MjSpec::from_xml_string(&runtime, bounce_xml, None).expect("parse bounce xml");
    let bmodel = bspec.compile().expect("compile bounce xml");
    let mut bdata = MjData::new(&bmodel).expect("bounce data");
    let b_root_q = bmodel.jnt_qposadr()[bmodel.name2id(ObjType::Joint, "root").unwrap()] as usize;
    let b_root_v = bmodel.jnt_dofadr()[bmodel.name2id(ObjType::Joint, "root").unwrap()] as usize;
    let b_head_q =
        bmodel.jnt_qposadr()[bmodel.name2id(ObjType::Joint, "head_pitch").unwrap()] as usize;
    let b_base_id = bmodel.name2id(ObjType::Body, "base").unwrap();
    let b_head_id = bmodel.name2id(ObjType::Body, "head_link").unwrap();

    bdata.qpos_mut()[b_root_q + 2] = 0.054;
    bdata.qvel_mut()[b_root_v + 2] = -2.5;
    bdata.forward(&bmodel);
    assert_eq!(bdata.ncon(), 0, "must start airborne");

    let mut crit = BTreeMap::new();
    crit.insert(
        "fall_protection".to_owned(),
        SkillSuccessCriteria {
            forbid_body_group_contacts: BTreeSet::from(["gimbal_subtree".to_owned()]),
            forbid_self_collision: true,
            max_joint_limit_excursion_rad: Some(0.0),
            require_min_root_height_ratio: None,
        },
    );
    let mut substep_tracker = SkillSuccessTracker::new(crit.clone());
    let mut outer_only_tracker = SkillSuccessTracker::new(crit);
    substep_tracker.select_skill(Some("fall_protection"));
    outer_only_tracker.select_skill(Some("fall_protection"));
    substep_tracker.mark_triggered(0, Some(0.25));
    outer_only_tracker.mark_triggered(0, Some(0.25));

    let b_body_ids = [b_base_id, b_head_id];
    let b_gimbal_ids = [b_head_id];
    let b_head_pos = [b_head_q];
    let b_view = [SlotEvalView {
        slot_idx: 0,
        body_ids: &b_body_ids,
        gimbal_body_ids: &b_gimbal_ids,
        body_pos_ids: &[],
        head_pos_ids: &b_head_pos,
        root_qpos_adr: b_root_q,
        companion_episode: None,
    }];
    for _ in 0..10 {
        bdata.step(&bmodel);
        substep_tracker.sample_substep(&bmodel, &bdata, &b_view, &[], &[(-0.5, 0.5)]);
    }
    bdata.forward(&bmodel);
    substep_tracker.sample_substep(&bmodel, &bdata, &b_view, &[], &[(-0.5, 0.5)]);
    outer_only_tracker.sample_substep(&bmodel, &bdata, &b_view, &[], &[(-0.5, 0.5)]);
    assert_eq!(
        bdata.ncon(),
        0,
        "head must rebound airborne before tick end"
    );
    substep_tracker.finalize_episode(0, EpisodeOutcome::Braced);
    outer_only_tracker.finalize_episode(0, EpisodeOutcome::Braced);
    assert_eq!(outer_only_tracker.fail_body_group_contact, 0);
    assert_eq!(substep_tracker.fail_body_group_contact, 1);
    assert!(substep_tracker.peak_body_group_contact_force_n > 1.0);

    // Part B: End-to-end WorldEngine::tick() captures a transient intra-tick joint-limit breach
    // that rebounds strictly inside [-0.25, 0.25] before the 10-substep outer tick completes.
    let tmp_a = TempDir::new().unwrap();
    let xml_joint = r#"
<mujoco model="substep_joint_limit">
  <compiler angle="radian" meshdir="../meshes/visual"/>
  <asset><mesh name="box_mesh" file="box.stl"/></asset>
  <worldbody>
    <body name="base" pos="0 0 0.6">
      <freejoint name="root"/>
      <geom name="base_vis" type="mesh" mesh="box_mesh" contype="0" conaffinity="0"/>
      <geom name="base_col" type="box" size="0.1 0.1 0.1" mass="10.0"/>
      <body name="leg" pos="0.2 0 0">
        <joint name="hip_l" type="hinge" axis="0 1 0" limited="true" range="-0.25 0.25" stiffness="360.0" springref="0.05" damping="0.0" solreflimit="0.05 0.5"/>
        <geom name="leg_col" type="sphere" size="0.03" mass="0.05"/>
      </body>
      <body name="head_link" pos="0 0 0.25">
        <joint name="head_pitch" type="hinge" axis="0 1 0" limited="true" range="-2.0 2.0"/>
        <geom name="head_col" type="sphere" size="0.03" mass="0.05"/>
      </body>
    </body>
  </worldbody>
</mujoco>
"#;
    let pose_joint = json!({
        "joint_positions_rad": { "hip_l": -0.24 },
        "root_position_m": [0.0, 0.0, 0.6],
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
    let mut engine = build_test_engine(runtime, tmp_a.path(), xml_joint, pose_joint, skills, 10);
    engine
        .set_skill_mode(
            "fall_protection",
            false,
            Some(true),
            Some("fall_protection"),
            Some(1),
        )
        .expect("set_skill_mode");
    let _ = engine.apply_disturbance([0.1, 0.0, 0.0], 20).expect("push");
    let mut cmd = Slot0StepCommand {
        generation: Some(1),
        torque_on_mask: 1,
        ..Default::default()
    };
    cmd.kp_scale[0] = 0.0;
    cmd.kd_scale[0] = 0.0;
    let tick_snap = engine.tick(&cmd).expect("substep breach tick");
    assert!(tick_snap.body_q[0].abs() <= 0.25);
    engine.finalize_slot0_episode(EpisodeOutcome::Recovered);
    let eval = engine.skill_eval_snapshot().expect("eval snapshot");
    assert_eq!(eval["failures"]["joint_limit"], 1);
    assert_eq!(eval["passed"], 0);
}
