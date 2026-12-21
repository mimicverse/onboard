// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Unit and self-contained MuJoCo physics tests for `onboard-sim-engine`.

use std::{
    collections::{BTreeMap, BTreeSet},
    fs,
    os::unix::fs::symlink,
};

use onboard_sim_engine::{
    BODY_STILL_MAX_GAP_NS, BODY_STILL_RATE_RADPS, BodyStillnessTracker, HeadAxisParams, HeadDrive,
    InteractionEngine, SkillSuccessCriteria, SkillSuccessTracker, SlotEvalView,
    apply_point_force_ft, apply_point_force_xfrc, compute_body_local_aabb, contracts::sha256_hex,
    format_active_push, load_world_bundle, mjcf_meshes, sample_windward_surface_point_local,
    urdf_meshes, validate_posix_relpath,
};
use onboard_sim_mujoco::{MjData, MjModel, MjSpec, MujocoRuntime, ObjType};
use onboard_sim_scenario::Rng64;
use serde_json::json;
use tempfile::tempdir;

#[test]
fn world_bundle_verifies_closure_sha256_and_rejects_symlinks() {
    let dir = tempdir().expect("tempdir");
    let root = dir.path();
    let mjcf = br#"<mujoco model="overlay"><worldbody><body name="box"><geom type="box" size="0.1 0.1 0.1"/></body></worldbody></mujoco>"#;
    fs::write(root.join("world.xml"), mjcf).expect("write world.xml");
    fs::write(
        root.join("world.xml.license"),
        b"SPDX-License-Identifier: CC0-1.0\n",
    )
    .expect("write license");

    let manifest = json!({
        "schema_version": 1,
        "id": "test_world",
        "mjcf": "world.xml",
        "mjcf_sha256": sha256_hex(mjcf),
        "assets": {}
    });
    let mf_bytes = serde_json::to_vec_pretty(&manifest).expect("serialize world.json");
    fs::write(root.join("world.json"), &mf_bytes).expect("write world.json");

    let bundle = load_world_bundle(root, None).expect("valid world bundle");
    assert_eq!(bundle.bundle_id, "test_world");
    assert_eq!(bundle.bundle_sha256.len(), 64);
    let mf_sha = bundle.bundle_sha256.clone();
    assert!(load_world_bundle(root, Some(&mf_sha)).is_ok());
    assert!(load_world_bundle(root, Some(&"0".repeat(64))).is_err());

    // Extra untracked file breaks closure
    fs::write(root.join("sneaky.bin"), b"extra").expect("write sneaky");
    assert!(load_world_bundle(root, Some(&mf_sha)).is_err());
    fs::remove_file(root.join("sneaky.bin")).expect("remove sneaky");

    // Symlink inside bundle dir is rejected via O_NOFOLLOW / symlink check
    symlink(root.join("world.xml"), root.join("link.xml")).expect("symlink");
    assert!(load_world_bundle(root, Some(&mf_sha)).is_err());
    fs::remove_file(root.join("link.xml")).expect("remove symlink");

    // Relative path traversal validator rejects .. and absolute paths
    assert!(validate_posix_relpath("../escape.xml").is_err());
    assert!(validate_posix_relpath("/etc/passwd").is_err());
    assert!(validate_posix_relpath("meshes/a.stl").is_ok());
}

#[test]
fn scene_xml_validates_mjcf_and_urdf_mesh_inventories() {
    let valid_mjcf = br#"
        <mujoco model="bot">
            <compiler meshdir="collision"/>
            <asset>
                <mesh name="torso" file="torso.obj"/>
                <mesh name="foot" file="../meshes/visual/foot.stl"/>
            </asset>
            <worldbody/>
        </mujoco>
    "#;
    let m = mjcf_meshes(valid_mjcf).expect("valid mjcf");
    assert!(m.contains("mjcf/collision/torso.obj"));
    assert!(m.contains("mjcf/meshes/visual/foot.stl"));

    // Reject undeclared <include>
    let bad_include = br#"
        <mujoco model="bot">
            <include file="other.xml"/>
            <asset><mesh name="a" file="a.obj"/></asset>
            <worldbody/>
        </mujoco>
    "#;
    assert!(mjcf_meshes(bad_include).is_err());

    // Reject absolute mesh path
    let bad_abs = br#"
        <mujoco model="bot">
            <asset><mesh name="a" file="/abs/a.obj"/></asset>
            <worldbody/>
        </mujoco>
    "#;
    assert!(mjcf_meshes(bad_abs).is_err());

    let valid_urdf = br#"
        <robot name="bot">
            <link name="base">
                <visual><geometry><mesh filename="../meshes/visual/base.stl"/></geometry></visual>
            </link>
        </robot>
    "#;
    let u = urdf_meshes(valid_urdf).expect("valid urdf");
    assert!(u.contains("meshes/visual/base.stl"));

    let bad_urdf = br#"
        <robot name="bot">
            <link name="base">
                <visual><geometry><mesh filename="/etc/base.stl"/></geometry></visual>
            </link>
        </robot>
    "#;
    assert!(urdf_meshes(bad_urdf).is_err());
}

#[test]
fn gimbal_head_drive_enforces_rate_limit_and_torque_clamp() {
    let params = vec![HeadAxisParams {
        home_rad: 0.0,
        kp: 2.5,
        kd: 0.005,
        max_torque: 0.18,
        max_speed: 1.5,
    }];
    let dt = 0.005;
    let mut hd = HeadDrive::new(params, dt);
    hd.reset_reference(&[0.0]);
    let mut tau = vec![0.0];

    // Large step target -> reference advances by at most max_speed * dt = 0.0075 rad
    hd.update(&[1.0], &[false], &[0.0], &[0.0], &mut tau);
    assert!((hd.reference[0] - 0.0075).abs() < 1e-12);
    assert!(tau[0] > 0.0 && tau[0] <= 0.18);

    // Disabled axis tracks current q and outputs zero active torque
    hd.update(&[1.0], &[true], &[0.2], &[0.0], &mut tau);
    assert!((hd.reference[0] - 0.2).abs() < 1e-12);
    assert_eq!(tau[0], 0.0);
}

#[test]
fn mujoco_disturbance_apply_ft_parity_interaction_budget_and_skill_eval() {
    let Ok(runtime) = MujocoRuntime::load_discovered(None) else {
        return;
    };
    let xml = r#"
        <mujoco model="unit_test">
            <option timestep="0.005"/>
            <worldbody>
                <geom name="floor" type="plane" size="5 5 0.1"/>
                <body name="robot_torso" pos="0 0 0.5">
                    <freejoint name="root"/>
                    <geom name="torso_box" type="box" size="0.10 0.08 0.12" mass="4.0"/>
                    <body name="head_link" pos="0 0 0.18">
                        <joint name="head_pitch" type="hinge" axis="0 1 0" range="-0.5 0.5"/>
                        <geom name="head_box" type="box" size="0.04 0.04 0.04" mass="0.3"/>
                    </body>
                </body>
                <body name="prop_box" pos="1.0 0 0.2">
                    <freejoint name="prop_free"/>
                    <geom name="prop_geom" type="box" size="0.15 0.15 0.15" mass="1.0"/>
                </body>
            </worldbody>
        </mujoco>
    "#;
    let mut spec = MjSpec::from_xml_string(&runtime, xml, None).expect("parse mjcf");
    let model: MjModel = spec.compile().expect("compile mjcf");
    let mut data_xfrc = MjData::new(&model).expect("data xfrc");
    let mut data_ft = MjData::new(&model).expect("data ft");
    data_xfrc.forward(&model);
    data_ft.forward(&model);

    // 1. Torso local AABB & windward surface sampling
    let torso_id = model.name2id(ObjType::Body, "robot_torso").unwrap();
    let aabb = compute_body_local_aabb(&model, torso_id);
    assert!((aabb.min[0] + 0.10).abs() < 1e-6 && (aabb.max[0] - 0.10).abs() < 1e-6);
    assert!((aabb.min[2] + 0.12).abs() < 1e-6 && (aabb.max[2] - 0.12).abs() < 1e-6);

    let xmat: [f64; 9] = data_xfrc.xmat()[torso_id * 9..torso_id * 9 + 9]
        .try_into()
        .unwrap();
    let force = [20.0, 0.0, 0.0];
    let mut rng = Rng64::new(42);
    let pt_local = sample_windward_surface_point_local(aabb, force, xmat, &mut rng, 0.85);
    // Force points +X so windward face is -X (`min[0] == -0.10`)
    assert!((pt_local[0] - aabb.min[0]).abs() < 1e-9);

    // 2. Exact equivalence between `apply_point_force_xfrc` and `apply_point_force_ft` (`data.apply_ft`)
    let p1 = apply_point_force_xfrc(&mut data_xfrc, torso_id, force, pt_local);
    let mut qfrc_ft = vec![0.0; model.nv()];
    let p2 = apply_point_force_ft(
        &model,
        &mut data_ft,
        torso_id,
        force,
        pt_local,
        &mut qfrc_ft,
    )
    .expect("apply_ft");
    for k in 0..3 {
        assert!((p1[k] - p2[k]).abs() < 1e-12);
    }
    data_ft.qfrc_applied_mut().copy_from_slice(&qfrc_ft);
    data_xfrc.step(&model);
    data_ft.step(&model);
    for i in 0..model.nv() {
        assert!(
            (data_xfrc.qvel()[i] - data_ft.qvel()[i]).abs() < 1e-10,
            "qvel[{i}] mismatch between xfrc and apply_ft"
        );
    }

    // Active push JSON matches Web UI world-push.js schema
    let push_json = format_active_push(0, &data_xfrc, torso_id, force, pt_local).to_json();
    assert_eq!(push_json["slot"], 0);
    assert_eq!(push_json["origin"].as_array().unwrap().len(), 3);
    assert_eq!(push_json["force"].as_array().unwrap().len(), 3);

    // 3. InteractionEngine clamping & rolling impulse budget + protected robot rejection
    let prop_id = model.name2id(ObjType::Body, "prop_box").unwrap();
    let mut protected = BTreeSet::new();
    protected.insert(0);
    protected.insert(torso_id);

    let mut canonical = InteractionEngine::new(false, protected.clone());
    assert!(
        canonical
            .set_direct_wrench(&model, prop_id, [10.0, 0.0, 0.0], [0.0; 3], 100)
            .is_err()
    );

    let mut sandbox = InteractionEngine::new(true, protected);
    assert!(
        sandbox
            .set_direct_wrench(&model, torso_id, [10.0, 0.0, 0.0], [0.0; 3], 100)
            .is_err()
    );
    let (cf, ct) = sandbox
        .set_direct_wrench_at(
            &model,
            prop_id,
            [100.0, 0.0, 0.0],
            [25.0, 0.0, 0.0],
            250,
            1_000_000,
        )
        .expect("clamped wrench on prop");
    assert!((cf[0] - 40.0).abs() < 1e-9);
    assert!((ct[0] - 10.0).abs() < 1e-9);

    // Consume the entire 25 N*s rolling 1s impulse budget (40 N * 0.005 s = 0.2 N*s per substep -> 125 substeps)
    let mut data_i = MjData::new(&model).expect("data interaction");
    for k in 0..130u64 {
        sandbox.apply_substep_forces_at(&model, &mut data_i, 1_000_000 + k * 1_000_000);
    }
    // Budget exhausted: force must now be clamped to 0.0 N
    assert_eq!(data_i.xfrc_applied()[prop_id * 6], 0.0);

    // 4. SkillSuccessTracker mode-agnostic joint-limit & root-height audit
    let mut criteria_map = BTreeMap::new();
    criteria_map.insert(
        "fall_protection".to_owned(),
        SkillSuccessCriteria {
            forbid_body_group_contacts: BTreeSet::from(["gimbal_subtree".to_owned()]),
            forbid_self_collision: true,
            max_joint_limit_excursion_rad: Some(0.01),
            require_min_root_height_ratio: Some(0.80),
        },
    );
    let mut tracker = SkillSuccessTracker::new(criteria_map);
    tracker.select_skill(Some("fall_protection"));
    tracker.begin_episode(0, Some(0.5));

    let head_jid = model.name2id(ObjType::Joint, "head_pitch").unwrap();
    let head_qadr = model.jnt_qposadr()[head_jid] as usize;
    let head_bid = model.name2id(ObjType::Body, "head_link").unwrap();
    let root_jid = model.name2id(ObjType::Joint, "root").unwrap();
    let root_qadr = model.jnt_qposadr()[root_jid] as usize;

    // Trigger root-height & joint-limit breach on slot 0
    data_i.qpos_mut()[root_qadr + 2] = 0.20;
    data_i.qpos_mut()[head_qadr] = 0.70;
    data_i.forward(&model);
    let body_ids = [torso_id, head_bid];
    let gimbal_ids = [head_bid];
    let head_pos_ids = [head_qadr];
    let view = [SlotEvalView {
        slot_idx: 0,
        body_ids: &body_ids,
        gimbal_body_ids: &gimbal_ids,
        body_pos_ids: &[],
        head_pos_ids: &head_pos_ids,
        root_qpos_adr: root_qadr,
        companion_episode: None,
    }];
    tracker.observe_step(&model, &data_i, &view, &[], &[(-0.5, 0.5)]);
    tracker.finish_episode(0, "braced");

    let snap = tracker.snapshot().expect("skill_eval snapshot");
    assert_eq!(snap["skill_id"], "fall_protection");
    assert_eq!(snap["episodes"], 1);
    assert_eq!(snap["passed"], 0);
    assert_eq!(snap["braced"], 1);
    assert_eq!(snap["failures"]["joint_limit"], 1);
    assert_eq!(snap["failures"]["root_height"], 1);
}

#[test]
fn kd_base_zero_preserves_nonzero_direct_gain_and_body_off_excludes_supply_sag() {
    use onboard_sim_engine::{
        ActuatorLawStepOutput, ActuatorOverrides, SampledPdCore, SampledPdStepInput,
        configure_actuator, contracts::quantize_direct_gain_register, load_actuator_parameters,
        robot_slice::TargetRingBuffer,
    };

    // P0-3: Direct register quantization never wipes kd_gain when kd_base == 0.
    assert_eq!(quantize_direct_gain_register(0.0), 0);
    assert_eq!(quantize_direct_gain_register(16.0), 16);
    assert_eq!(quantize_direct_gain_register(16.5), 17);
    assert_eq!(quantize_direct_gain_register(300.0), 254);
    assert_eq!(quantize_direct_gain_register(-5.0), 0);
    assert_eq!(quantize_direct_gain_register(f64::NAN), 0);

    let params_json = json!({
        "R": 2.4,
        "kt": 0.48,
        "armature": 0.015,
        "friction_base": 0.02,
        "friction_stribeck": 0.01,
        "friction_viscous": 0.005,
        "load_friction_motor": 0.04,
        "load_friction_external": 0.03,
        "load_friction_motor_stribeck": 0.02,
        "load_friction_external_stribeck": 0.01,
        "dtheta_stribeck": 0.25,
        "alpha": 2.0,
        "vin_drop_gain": 0.5,
        "vin_min": 5.5
    });
    let base = load_actuator_parameters(&params_json).expect("load params");
    assert_eq!(base.kd_gain, 0.0);
    let params = configure_actuator(
        &base,
        &ActuatorOverrides {
            vin: Some(7.4),
            kp_gain: Some(32.0),
            kd_gain: Some(0.0),
            ..Default::default()
        },
    )
    .expect("configure");
    let mut core = SampledPdCore::new(params, 2, 0.005).expect("core");
    assert_eq!(core.kd_base, 0);

    // Setting direct quantized non-zero kd register works cleanly even when kd_base == 0.
    let kd_q = quantize_direct_gain_register(24.0);
    core.set_gains(&[32, 32], &[kd_q, kd_q]).expect("set_gains");
    assert_eq!(core.kd_gain, vec![24, 24]);

    // P1-7: Short output slices are rejected cleanly without panicking.
    let inp = SampledPdStepInput {
        target_rad: &[0.5, 0.5],
        motor_pos_rad: &[0.0, 0.0],
        backlash_pos_rad: None,
        motor_vel_rad_s: &[0.0, 0.0],
        prev_applied_torque_nm: &[0.0, 0.0],
        qfrc_constraint_nm: &[0.0, 0.0],
        qfrc_bias_nm: &[0.0, 0.0],
        friction_dof_efc_force_nm: &[0.0, 0.0],
        friction_scale: 1.0,
        clamp_effort_to_stall: true,
    };
    let mut short_out = ActuatorLawStepOutput::zeros(2);
    short_out.pwm_counts.truncate(1);
    assert!(core.step_into(&inp, &mut short_out).is_err());

    // P1-7: Disabled joints (`body_off[1] == true`) produce zero torque and do not inflate `prev_total_torque_nm`.
    let mut out_both = ActuatorLawStepOutput::zeros(2);
    core.step_into_masked(&inp, Some(&[false, false]), &mut out_both)
        .expect("both enabled");
    let torque_both = out_both.prev_total_torque_nm;
    assert!(torque_both > 0.0);

    core.reset();
    let mut out_one = ActuatorLawStepOutput::zeros(2);
    core.step_into_masked(&inp, Some(&[false, true]), &mut out_one)
        .expect("one disabled");
    assert_eq!(out_one.torque_nm[1], 0.0);
    assert_eq!(out_one.pwm_counts[1], 0);
    assert_eq!(out_one.current_a[1], 0.0);
    assert!(
        (out_one.prev_total_torque_nm - out_one.torque_nm[0].abs()).abs() < 1e-12
            && out_one.prev_total_torque_nm < torque_both,
        "disabled joint must not distort supply sag total torque"
    );

    // P1-8: Flat ring buffer matches FIFO delay semantics with zero allocations.
    let mut ring = TargetRingBuffer::new(3, 2);
    ring.reset(2, &[0.0, 0.0]);
    assert_eq!(ring.push_and_front(&[1.0, 10.0]), &[0.0, 0.0]);
    assert_eq!(ring.push_and_front(&[2.0, 20.0]), &[0.0, 0.0]);
    assert_eq!(ring.push_and_front(&[3.0, 30.0]), &[1.0, 10.0]);
    assert_eq!(ring.push_and_front(&[4.0, 40.0]), &[2.0, 20.0]);
}

#[test]
fn body_stillness_tracker_tracks_onset_resets_on_rotation_gap_and_invalid() {
    let mut tracker = BodyStillnessTracker::default();
    let gap = BODY_STILL_MAX_GAP_NS;
    let t0 = 1_000_000_000u64;

    // Continuous still ticks (||w|| <= 0.035 rad/s) hold the initial onset timestamp.
    assert_eq!(tracker.update(t0, [0.01, 0.0, 0.0], gap), t0);
    assert_eq!(
        tracker.update(t0 + 20_000_000, [BODY_STILL_RATE_RADPS, 0.0, 0.0], gap),
        t0
    );
    assert_eq!(
        tracker.update_f32(
            t0 + 40_000_000,
            [BODY_STILL_RATE_RADPS as f32, 0.0, 0.0],
            gap
        ),
        t0
    );

    // Rotation above 0.035 rad/s immediately clears still_since_ns to 0.
    assert_eq!(
        tracker.update(
            t0 + 60_000_000,
            [BODY_STILL_RATE_RADPS + 0.005, 0.0, 0.0],
            gap
        ),
        0
    );
    // Returning to stillness starts a fresh onset strictly at the new timestamp.
    let onset2 = t0 + 80_000_000;
    assert_eq!(tracker.update(onset2, [0.0, 0.0, 0.0], gap), onset2);
    assert_eq!(
        tracker.update(onset2 + 20_000_000, [0.0, 0.0, 0.0], gap),
        onset2
    );

    // Sample gap exceeding maximum_gap_ns breaks continuity and starts a new onset.
    let after_gap = onset2 + 20_000_000 + gap + 1;
    assert_eq!(tracker.update(after_gap, [0.0, 0.0, 0.0], gap), after_gap);

    // Non-finite angular velocity and explicit reset clear stillness to 0.
    assert_eq!(
        tracker.update(after_gap + 20_000_000, [f64::NAN, 0.0, 0.0], gap),
        0
    );
    assert_eq!(
        tracker.update(after_gap + 40_000_000, [0.0, 0.0, 0.0], gap),
        after_gap + 40_000_000
    );
    tracker.reset();
    assert_eq!(
        tracker.update(after_gap + 60_000_000, [0.0, 0.0, 0.0], gap),
        after_gap + 60_000_000
    );
}
