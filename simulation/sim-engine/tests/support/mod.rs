// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Shared MuJoCo fixture builders and real `FallReflexRuntime` test helpers for `skill_eval` tests.

#![allow(dead_code)]

use std::{collections::BTreeMap, fs, path::Path, sync::Arc};

use onboard_hardware_sdk::hal_rt::{
    BodyObservation as HalBodyObservation, DeviceEpoch, DeviceGuardSnapshot, DeviceState,
    GimbalCmdOutcome, GimbalFeedback, GimbalRunState, JointFeedback as HalJointFeedback,
    MAX_BODY_JOINTS, OutputEvidence,
};
use onboard_robot_control_policy::{
    BoundReflexAxes, BoundReflexAxis, FallReflexRuntime, PolicySlotId, PreloadedSafetyReflex,
    ProtectingEpisode, ReflexArmingSpec, ReflexAxisTarget, ReflexFrameLayout, ReflexLayout,
    ReflexSettleSpec, ReflexSpec, ReflexStepDecision, ReflexTimingSpec, ReflexTriggerSpec,
};
use onboard_sim_engine::{
    ActuatorOverrides, CanonicalPoseRef, EngineTickSnapshot, HeadAxisConfig, HeadConfig,
    ScenarioConfig, SimulationBundle, WorldEngine, WorldEngineConfig, contracts::sha256_hex,
};
use onboard_sim_mujoco::MujocoRuntime;
use serde_json::{Value, json};

pub const PERIOD_NS: u64 = 20_000_000;

pub fn write_file(path: &Path, bytes: &[u8]) {
    if let Some(parent) = path.parent() {
        fs::create_dir_all(parent).unwrap();
    }
    fs::write(path, bytes).unwrap();
}

fn minimal_actuator_params() -> Vec<u8> {
    serde_json::to_vec_pretty(&json!({
        "actuator": "sampled_pd_motor",
        "control_law": "sampled_pd_v1",
        "model": "stribeck_load_v1",
        "R": 1.6, "kt": 0.45, "armature": 0.004,
        "friction_base": 0.02, "friction_stribeck": 0.01, "friction_viscous": 0.005,
        "load_friction_motor": 0.0, "load_friction_external": 0.0,
        "load_friction_motor_stribeck": 0.0, "load_friction_external_stribeck": 0.0,
        "dtheta_stribeck": 0.1, "alpha": 2.0
    }))
    .unwrap()
}

fn minimal_binary_stl() -> Vec<u8> {
    let (v0, v1, v2, v3) = (
        [0.0f32, 0.0, 0.0],
        [0.05, 0.0, 0.0],
        [0.0, 0.05, 0.0],
        [0.0, 0.0, 0.05],
    );
    let tris = [
        ([0.0, 0.0, -1.0], v0, v2, v1),
        ([0.0, -1.0, 0.0], v0, v1, v3),
        ([-1.0, 0.0, 0.0], v0, v3, v2),
        ([0.577, 0.577, 0.577], v1, v2, v3),
    ];
    let mut stl = vec![0u8; 80];
    stl.extend_from_slice(&(tris.len() as u32).to_le_bytes());
    for (n, a, b, c) in tris {
        for v in [n, a, b, c] {
            for f in v {
                stl.extend_from_slice(&f.to_le_bytes());
            }
        }
        stl.extend_from_slice(&0u16.to_le_bytes());
    }
    stl
}

pub fn make_test_reflex_spec(max_slots: u32, start: u32, end: u32, consec: u32) -> ReflexSpec {
    let mut stand_reference_rad = BTreeMap::new();
    stand_reference_rad.insert("hip_l".to_owned(), 0.0);
    stand_reference_rad.insert("head_pitch".to_owned(), 0.0);
    let spec = ReflexSpec {
        protocol: "test.reflex.v1".to_owned(),
        release_id: "r1".to_owned(),
        timing: ReflexTimingSpec {
            sample_valid_ns: 80_000_000,
            max_slots,
            unmeasured_velocity_joints: Vec::new(),
        },
        arming: ReflexArmingSpec {
            gravity_target: [0.0, 0.0, -1.0],
            max_tilt_rad: 0.35,
            max_gyro_rad_s: 0.80,
            stable_ticks: 2,
        },
        trigger: ReflexTriggerSpec {
            hard_tilt_rad: 0.40,
            min_tilt_rad: 0.30,
            lead_s: 0.08,
            pred_tilt_rad: 0.38,
            confirm_ticks: 1,
        },
        settle: ReflexSettleSpec {
            window_start_slot: start,
            window_end_slot: end,
            consecutive_ticks: consec,
            max_tilt_rad: 0.30,
            max_gyro_rad_s: 0.80,
            max_joint_err_rad: 0.20,
            stand_reference_rad,
        },
    };
    spec.validate().expect("valid test ReflexSpec");
    spec
}

pub fn make_preloaded_reflex(spec: &ReflexSpec) -> PreloadedSafetyReflex {
    let frame_layout = ReflexFrameLayout::new(2, false).expect("frame layout");
    let layout = ReflexLayout {
        history_len: 1,
        frame_dim: frame_layout.frame_dim,
        axis_count: 2,
        frame_layout,
        period_ns: PERIOD_NS,
        gyro_scale_rad_s: 1.0,
        velocity_scale_rad_s: 1.0,
        has_remaining_slot: false,
    };
    let bound_axes = BoundReflexAxes::from_axes(Arc::from([
        BoundReflexAxis {
            target: ReflexAxisTarget::Body(0),
            sensor_center: 0.0,
            sensor_inv_scale: 1.0,
            target_lo: -1.6,
            target_hi: 1.6,
            vel_unmeasured: false,
            stand_ref_rad: Some(0.0),
        },
        BoundReflexAxis {
            target: ReflexAxisTarget::Gimbal(1),
            sensor_center: 0.0,
            sensor_inv_scale: 1.0,
            target_lo: -2.0,
            target_hi: 2.0,
            vel_unmeasured: false,
            stand_ref_rad: Some(0.0),
        },
    ]))
    .expect("bound reflex axes");
    PreloadedSafetyReflex {
        slot_id: PolicySlotId(0),
        spec: spec.clone(),
        layout,
        bound_axes,
        active_mask: 1,
        present_gimbal_mask: 1u8 << 1,
        kp_scale: 1.0,
        kd_scale: 1.0,
    }
}

pub fn make_fall_reflex_runtime(spec: &ReflexSpec) -> FallReflexRuntime {
    FallReflexRuntime::new(make_preloaded_reflex(spec)).expect("init FallReflexRuntime")
}

pub fn device_state_from_snapshot(
    snap: &EngineTickSnapshot,
    slot: u64,
    now_ns: u64,
) -> DeviceState {
    let energized = snap.body_torque_mask != 0;
    let body = HalJointFeedback {
        sample_ns: now_ns,
        valid_mask: 1,
        torque_on_mask: u32::from(energized),
        position_rad: snap.body_q,
        velocity_rad_per_s: snap.body_qd,
        bus_voltage_mv: [8200; MAX_BODY_JOINTS],
        temperature_c: [25; MAX_BODY_JOINTS],
        ..HalJointFeedback::default()
    };
    let imu = HalBodyObservation {
        sample_start_ns: now_ns,
        sample_end_ns: now_ns,
        valid: true,
        angular_velocity_rad_per_s: snap.angular_velocity_rad_s,
        projected_gravity: snap.projected_gravity,
        orientation_xyzw: snap.orientation_xyzw,
        ..HalBodyObservation::default()
    };
    let gimbal = GimbalFeedback {
        sample_ns: now_ns,
        valid_mask: snap.gimbal_valid_mask,
        position_rad: snap.gimbal_q,
        run_state: GimbalRunState::Stopped,
        stop_confirmed: true,
        calibrated_mask: 1u8 << 1,
        cmd_slot: slot,
        cmd_outcome: GimbalCmdOutcome::Accepted,
        ..GimbalFeedback::default()
    };
    let safety = DeviceGuardSnapshot {
        valid_until_ns: now_ns.saturating_add(1_000_000_000),
        clear_ack_seq: 1,
        output_inhibited: !energized,
        ..DeviceGuardSnapshot::default()
    };
    DeviceState {
        epoch: DeviceEpoch {
            hal_boot_id: 1,
            connection_epoch: 1,
        },
        slot,
        body,
        imu,
        gimbal,
        safety,
        output: OutputEvidence::default(),
    }
}

pub fn step_reflex_runtime(
    reflex: &mut FallReflexRuntime,
    ep: &mut ProtectingEpisode,
    dev: &DeviceState,
    now_ns: u64,
) -> ReflexStepDecision {
    reflex
        .step_episode_with(ep, dev, now_ns, |_, out_p, out_r| {
            out_p.fill(0.0);
            out_r.fill(0.0);
            Ok::<(), ()>(())
        })
        .expect("reflex step")
        .decision
}

pub fn build_test_engine(
    runtime: MujocoRuntime,
    dir: &Path,
    xml: &str,
    pose_json: Value,
    bundle_skills: BTreeMap<String, Value>,
    decimation: usize,
) -> WorldEngine {
    let act_bytes = minimal_actuator_params();
    let stl_bytes = minimal_binary_stl();
    let urdf_bytes = br#"<robot name="eval_bot"><link name="base"><visual><geometry><mesh filename="../meshes/visual/box.stl"/></geometry></visual></link><link name="leg"/><joint name="hip_l" type="revolute"><parent link="base"/><child link="leg"/><axis xyz="0 1 0"/><limit lower="-0.5" upper="0.5" effort="10" velocity="5"/></joint></robot>"#;
    write_file(&dir.join("scene/meshes/visual/box.stl"), &stl_bytes);
    write_file(&dir.join("scene/urdf/robot.urdf"), urdf_bytes);
    write_file(&dir.join("scene/actuator/parameters.json"), &act_bytes);
    write_file(&dir.join("scene/mjcf/robot.xml"), xml.as_bytes());

    let scene_bytes = serde_json::to_vec_pretty(&json!({
        "schema_version": 1,
        "id": "eval-test",
        "source": { "kind": "unit_test" },
        "joint_order": ["hip_l"],
        "assets": {
            "urdf": { "path": "urdf/robot.urdf", "sha256": sha256_hex(urdf_bytes) },
            "mjcf": { "path": "mjcf/robot.xml", "sha256": sha256_hex(xml.as_bytes()) },
            "actuator_parameters": { "path": "actuator/parameters.json", "sha256": sha256_hex(&act_bytes) },
            "visual_meshes": [{ "path": "meshes/visual/box.stl", "sha256": sha256_hex(&stl_bytes) }]
        },
        "simulation": {
            "physics_dt": 0.002, "decimation": decimation, "integrator": "implicitfast",
            "iterations": 50, "ls_iterations": 50, "ccd_iterations": 50,
            "floor_friction": [1.0, 0.005, 0.0001], "fixed_joints": [],
            "gimbal_joints": ["head_pitch"], "gimbal_axis_roles": { "head_pitch": "pitch" }
        }
    }))
    .unwrap();
    let scene_path = dir.join("scene/scene.json");
    write_file(&scene_path, &scene_bytes);

    let pose_bytes = serde_json::to_vec_pretty(&pose_json).unwrap();
    let pose_path = dir.join("pose.json");
    write_file(&pose_path, &pose_bytes);

    let mut head_axes = BTreeMap::new();
    head_axes.insert(
        "pitch".to_owned(),
        HeadAxisConfig {
            home_rad: 0.0,
            range_rad: [-2.0, 2.0],
            kp_nm_per_rad: 4.0,
            kd_nm_s_per_rad: 0.2,
            max_torque_nm: 4.0,
            max_speed_rad_s: 3.0,
            centering_stiffness_nm_per_rad: 10.0,
            passive_damping_nm_s_per_rad: 2.0,
        },
    );
    let mut canonical_poses = BTreeMap::new();
    canonical_poses.insert(
        "fall_protection".to_owned(),
        CanonicalPoseRef {
            path: pose_path.clone(),
            sha256: sha256_hex(&pose_bytes),
        },
    );
    let cfg = WorldEngineConfig {
        scene_path,
        scene_sha256: sha256_hex(&scene_bytes),
        pose_path,
        pose_sha256: sha256_hex(&pose_bytes),
        period_ns: (decimation as u64) * 2_000_000,
        scenario: ScenarioConfig {
            actuator: ActuatorOverrides {
                vin: Some(8.2),
                kp_gain: Some(48.0),
                kd_gain: Some(160.0),
                ..ActuatorOverrides::default()
            },
            actuation_delay_steps: 0,
            self_collision: true,
            support_geoms: vec!["base_col".to_owned()],
            mode_actuation: BTreeMap::new(),
            backlash_dynamics: None,
        },
        head: Some(HeadConfig {
            schema_version: 1,
            axis_roles: None,
            axes: head_axes,
        }),
        camera_mount: None,
        world_overlay: None,
        world_artifact_dir: None,
        pose_socket: None,
        world_mode: "canonical".to_owned(),
        canonical_policy_binding_sha256: None,
        config_sha256: None,
        interaction_enabled: false,
        skills_dir: None,
        ort_library_path: None,
        multi_robot_count: 2,
        canonical_poses,
        simulation_bundle: Some(SimulationBundle {
            schema_version: 1,
            catalog_generation: 1,
            approval_digest_sha256: "a".repeat(64),
            control_manifest_sha256: "b".repeat(64),
            skills: bundle_skills,
        }),
    };
    WorldEngine::new(runtime, cfg).expect("init test WorldEngine")
}
