// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Golden-vector `actuator_law_v1` parity tests (`1e-6`) and production `SampledPdDrive`
//! equivalence checks against the shared `SampledPdCore::step_into` kernel.

use std::{collections::BTreeMap, fs, path::Path};

use onboard_sim_engine::actuator::{
    ActuatorOverrides, ENCODER_MAX, ENCODER_MIN, SampledPdCore, SampledPdDrive, SampledPdStepInput,
    accumulate_friction_by_dof, configure_actuator, load_actuator_parameters,
    quantize_encoder_counts, trunc_div, wrap_i32,
};
use onboard_sim_mujoco::{MjData, MjSpec, MujocoRuntime, ObjType};
use serde_json::Value;

fn vec_f64(val: &Value) -> Vec<f64> {
    val.as_array()
        .expect("f64 array")
        .iter()
        .map(|x| x.as_f64().expect("f64"))
        .collect()
}

fn vec_i64(val: &Value) -> Vec<i64> {
    val.as_array()
        .expect("i64 array")
        .iter()
        .map(|x| x.as_i64().expect("i64"))
        .collect()
}

fn assert_slice_close(label: &str, got: &[f64], want: &[f64], tol: f64) {
    assert_eq!(got.len(), want.len(), "{label}: length mismatch");
    for (i, (&g, &w)) in got.iter().zip(want).enumerate() {
        assert!(
            (g - w).abs() <= tol,
            "{label}[{i}]: got {g}, expected {w}, diff {} > {tol}",
            (g - w).abs()
        );
    }
}

#[test]
fn sampled_pd_primitives_edge_cases() {
    assert_eq!(quantize_encoder_counts(0.0), 0);
    assert_eq!(quantize_encoder_counts(std::f64::consts::PI), 2048);
    assert_eq!(quantize_encoder_counts(-std::f64::consts::PI), -2048);
    assert_eq!(quantize_encoder_counts(1e20), ENCODER_MAX);
    assert_eq!(quantize_encoder_counts(-1e20), ENCODER_MIN);
    assert_eq!(trunc_div(-3, 4), 0);
    assert_eq!(trunc_div(-4, 4), -1);
    assert_eq!(trunc_div(-7, 8), 0);
    assert_eq!(trunc_div(-8, 8), -1);
    assert_eq!(wrap_i32(2_147_483_648), -2_147_483_648);
    assert_eq!(wrap_i32(-2_147_483_649), 2_147_483_647);
}

#[test]
fn actuator_law_golden_vectors_v1_parity() {
    let Some(raw_path) =
        std::env::var_os("ONBOARD_ACTUATOR_GOLDEN_VECTORS").filter(|v| !v.is_empty())
    else {
        eprintln!(
            "Skipping actuator golden vectors parity test (ONBOARD_ACTUATOR_GOLDEN_VECTORS not set)"
        );
        return;
    };
    let path = Path::new(&raw_path);
    assert!(
        path.is_file(),
        "ONBOARD_ACTUATOR_GOLDEN_VECTORS points to missing file: {}",
        path.display()
    );
    let raw = fs::read_to_string(path).expect("read actuator_golden_vectors_v1.json");
    let doc: Value = serde_json::from_str(&raw).expect("parse golden vectors JSON");
    let tol = doc["tolerance"].as_f64().unwrap_or(1e-6);

    for qv in doc["quantization_vectors"]
        .as_array()
        .expect("quantization_vectors")
    {
        let rads = vec_f64(&qv["rad"]);
        let want = vec_i64(&qv["expected_counts"]);
        let got: Vec<i64> = rads.iter().map(|&r| quantize_encoder_counts(r)).collect();
        assert_eq!(got, want, "quantization vector {:?}", qv["name"]);
    }

    for tv in doc["trunc_div_vectors"]
        .as_array()
        .expect("trunc_div_vectors")
    {
        let v = tv["value"].as_i64().unwrap();
        let d = tv["divisor"].as_i64().unwrap();
        let want = tv["expected_trunc_div"].as_i64().unwrap();
        assert_eq!(trunc_div(v, d), want, "trunc_div({v}, {d})");
    }

    for wv in doc["wrap_i32_vectors"]
        .as_array()
        .expect("wrap_i32_vectors")
    {
        let v = wv["value"].as_i64().unwrap();
        let want = wv["expected_i32"].as_i64().unwrap();
        assert_eq!(wrap_i32(v), want, "wrap_i32({v})");
    }

    let trajectories = doc["trajectories"].as_array().expect("trajectories");
    assert!(!trajectories.is_empty());
    let mut total_steps = 0usize;

    for traj in trajectories {
        let name = traj["name"].as_str().unwrap_or("<unnamed>");
        let base = load_actuator_parameters(&traj["params"]).expect("load golden params");
        let cfg = &traj["config"];
        let ov = ActuatorOverrides {
            vin: cfg["vin"].as_f64(),
            kp_gain: cfg["kp_gain"].as_f64(),
            kd_gain: cfg["kd_gain"].as_f64(),
            d_period_seconds: None,
            deadzone_counts: None,
            startup_pwm_counts: None,
            vin_drop_gain: cfg["vin_drop_gain"].as_f64(),
            vin_min_v: cfg["vin_min"].as_f64(),
        };
        let params = configure_actuator(&base, &ov).expect("configure golden actuator");
        let dt_s = cfg["dt_s"].as_f64().unwrap();
        let expected_d_steps = cfg["d_steps"].as_u64().unwrap() as usize;
        let backlash_enabled = cfg["backlash_enabled"].as_bool().unwrap();
        let clamp_effort = cfg["clamp_effort_to_stall"].as_bool().unwrap();

        let steps = traj["steps"].as_array().expect("steps");
        let n_joints = steps[0]["target_rad"].as_array().unwrap().len();
        let mut core = SampledPdCore::new(params, n_joints, dt_s).expect("init SampledPdCore");
        assert_eq!(core.d_steps, expected_d_steps, "{name}: d_steps mismatch");

        for step in steps {
            let s_idx = step["step"].as_u64().unwrap();
            let target = vec_f64(&step["target_rad"]);
            let motor_pos = vec_f64(&step["motor_pos_rad"]);
            let backlash_pos = vec_f64(&step["backlash_pos_rad"]);
            let motor_vel = vec_f64(&step["motor_vel_rad_s"]);
            let prev_app = vec_f64(&step["prev_applied_torque_nm"]);
            let qfrc_c = vec_f64(&step["qfrc_constraint_nm"]);
            let qfrc_b = vec_f64(&step["qfrc_bias_nm"]);
            let fric_efc = vec_f64(&step["friction_dof_efc_force_nm"]);
            let fric_scale = step["friction_scale"].as_f64().unwrap();

            let out = core
                .step_law(&SampledPdStepInput {
                    target_rad: &target,
                    motor_pos_rad: &motor_pos,
                    backlash_pos_rad: backlash_enabled.then_some(backlash_pos.as_slice()),
                    motor_vel_rad_s: &motor_vel,
                    prev_applied_torque_nm: &prev_app,
                    qfrc_constraint_nm: &qfrc_c,
                    qfrc_bias_nm: &qfrc_b,
                    friction_dof_efc_force_nm: &fric_efc,
                    friction_scale: fric_scale,
                    clamp_effort_to_stall: clamp_effort,
                })
                .expect("step_law");

            let exp = &step["expected"];
            let tag = format!("{name}[step={s_idx}]");
            assert_slice_close(
                &format!("{tag}.encoder_rad"),
                &out.encoder_rad,
                &vec_f64(&exp["encoder_rad"]),
                tol,
            );
            assert!(
                (out.v_supply_v - exp["v_supply_v"].as_f64().unwrap()).abs() <= tol,
                "{tag}.v_supply_v: got {}, want {}",
                out.v_supply_v,
                exp["v_supply_v"]
            );
            assert_eq!(
                out.pwm_counts,
                vec_i64(&exp["pwm_counts"]),
                "{tag}.pwm_counts"
            );
            assert_slice_close(
                &format!("{tag}.v_ctrl_v"),
                &out.v_ctrl_v,
                &vec_f64(&exp["v_ctrl_v"]),
                tol,
            );
            assert_slice_close(
                &format!("{tag}.torque_nm"),
                &out.torque_nm,
                &vec_f64(&exp["torque_nm"]),
                tol,
            );
            assert_slice_close(
                &format!("{tag}.current_a"),
                &out.current_a,
                &vec_f64(&exp["current_a"]),
                tol,
            );
            assert!(
                (out.prev_total_torque_nm - exp["prev_total_torque_nm"].as_f64().unwrap()).abs()
                    <= tol,
                "{tag}.prev_total_torque_nm: got {}, want {}",
                out.prev_total_torque_nm,
                exp["prev_total_torque_nm"]
            );
            assert_slice_close(
                &format!("{tag}.ext_torque_nm"),
                &out.ext_torque_nm,
                &vec_f64(&exp["ext_torque_nm"]),
                tol,
            );
            assert_slice_close(
                &format!("{tag}.dof_frictionloss_nm"),
                &out.dof_frictionloss_nm,
                &vec_f64(&exp["dof_frictionloss_nm"]),
                tol,
            );
            assert!(
                (out.dof_damping_nm_s_per_rad - exp["dof_damping_nm_s_per_rad"].as_f64().unwrap())
                    .abs()
                    <= tol,
                "{tag}.dof_damping_nm_s_per_rad"
            );
            total_steps += 1;
        }
    }
    assert_eq!(trajectories.len(), 9);
    assert_eq!(total_steps, 53);
}

#[test]
fn production_drive_matches_core_step_law_under_supply_sag_and_stall_clamp() {
    let Ok(runtime) = MujocoRuntime::load_discovered(None) else {
        return;
    };
    let xml = r#"
        <mujoco model="drive_parity">
            <option timestep="0.005"/>
            <worldbody>
                <body name="link" pos="0 0 0.5">
                    <joint name="j0" type="hinge" axis="0 1 0"/>
                    <geom type="capsule" size="0.03 0.1" mass="0.5"/>
                </body>
            </worldbody>
            <actuator>
                <motor name="j0" joint="j0" gear="1"/>
            </actuator>
        </mujoco>
    "#;
    let mut spec = MjSpec::from_xml_string(&runtime, xml, None).expect("parse mjcf");
    let mut model = spec.compile().expect("compile mjcf");
    let mut data = MjData::new(&model).expect("make data");
    data.forward(&model);

    let params_json = serde_json::json!({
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
    let params = configure_actuator(
        &base,
        &ActuatorOverrides {
            vin: Some(7.4),
            kp_gain: Some(40.0),
            kd_gain: Some(12.0),
            ..Default::default()
        },
    )
    .expect("configure");

    let mut drive = SampledPdDrive::bind(
        params.clone(),
        vec!["j0".to_owned()],
        &mut model,
        &BTreeMap::new(),
        true,
    )
    .expect("bind drive");
    let mut core = SampledPdCore::new(params, 1, 0.005).expect("core");

    let jid = model.name2id(ObjType::Joint, "j0").unwrap();
    let qadr = model.jnt_qposadr()[jid] as usize;
    let dadr = model.jnt_dofadr()[jid] as usize;
    let mut fric = vec![0.0; model.nv()];

    // Step with a large reverse velocity + high target so supply sag + stall clamp actively engage.
    data.qvel_mut()[dadr] = -25.0;
    data.forward(&model);

    for step in 0..8 {
        accumulate_friction_by_dof(&data, &mut fric);
        let target = if step % 2 == 0 { 1.2 } else { -1.2 };
        let expected = core
            .step_law(&SampledPdStepInput {
                target_rad: &[target],
                motor_pos_rad: &[data.qpos()[qadr]],
                backlash_pos_rad: None,
                motor_vel_rad_s: &[data.qvel()[dadr]],
                prev_applied_torque_nm: &[data.qfrc_actuator()[dadr]],
                qfrc_constraint_nm: &[data.qfrc_constraint()[dadr]],
                qfrc_bias_nm: &[data.qfrc_bias()[dadr]],
                friction_dof_efc_force_nm: &[fric[dadr]],
                friction_scale: 1.0,
                clamp_effort_to_stall: true,
            })
            .expect("core step_law");
        drive
            .update(&mut model, &mut data, &[target], &fric, None)
            .expect("drive update");

        assert_eq!(data.ctrl()[0], expected.torque_nm[0]);
        assert_eq!(
            model.dof_frictionloss()[dadr],
            expected.dof_frictionloss_nm[0]
        );
        assert_eq!(model.dof_damping()[dadr], expected.dof_damping_nm_s_per_rad);
        assert_eq!(drive.last_step_output().current_a[0], expected.current_a[0]);
        data.step(&model);
    }
}
