// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Integration tests for `onboard-sim-mujoco`:
//! - Req `0x04` binary pose codec + Unix socket server/client
//! - Fail-closed `4.0.1` ABI guard (rejects fake `4.1.0` shared library)
//! - Live MuJoCo `4.0.1` core, `MjSpec` compiler, MJB roundtrip, and EGL offscreen rendering

use std::{
    fs,
    path::PathBuf,
    process::Command,
    time::{Duration, Instant},
};

use onboard_sim_mujoco::{
    EglOffscreenRenderer, EqType, GeomType, Integrator, JointType, Limited, MAX_TOTAL_NQ,
    MAX_WORLD_NMOCAP, MUJOCO_LIB_ENV, MjModel, MjSpec, MujocoRuntime, ObjType, Orientation,
    PoseSocketClient, PoseSocketServer, REQ04_HEADER_BYTES, REQ04_MAGIC, TrnType, WarningType,
    decode_req04_snapshot, encode_req04_snapshot, probe_mujoco_lib_path, quat_to_mat,
};
use tempfile::TempDir;

fn live_mujoco_lib_path() -> Option<PathBuf> {
    probe_mujoco_lib_path(None)
}

#[test]
fn req04_binary_codec_matches_wire_layout_and_rejects_invalid_inputs() {
    let qpos = [0.1, -0.2, 0.75, 1.0, 0.0, 0.0, 0.0, 0.25];
    let mpos = [1.0, 2.0, 3.0];
    let mquat = [1.0, 0.0, 0.0, 0.0];
    let pkt = encode_req04_snapshot(123_456_789, &qpos, &mpos, &mquat).expect("encode");
    assert_eq!(&pkt[0..8], REQ04_MAGIC);
    assert_eq!(
        pkt.len(),
        REQ04_HEADER_BYTES + (qpos.len() + mpos.len() + mquat.len()) * 8
    );

    let dec = decode_req04_snapshot(&pkt).expect("decode");
    assert_eq!(dec.sampled_at_ns, 123_456_789);
    assert_eq!(dec.nq(), qpos.len());
    assert_eq!(dec.nmocap(), 1);
    assert_eq!(dec.qpos, qpos);
    assert_eq!(dec.mocap_pos, mpos);
    assert_eq!(dec.mocap_quat, mquat);

    // Reject bad magic.
    let mut bad_magic = pkt.clone();
    bad_magic[0] = b'X';
    assert!(decode_req04_snapshot(&bad_magic).is_err());

    // Reject truncated payload.
    assert!(decode_req04_snapshot(&pkt[..pkt.len() - 4]).is_err());

    // Reject non-finite values.
    let bad_nan = encode_req04_snapshot(1, &[f64::NAN], &[], &[]).expect("raw encode");
    assert!(decode_req04_snapshot(&bad_nan).is_err());

    // Reject non-unit mocap quaternion.
    let bad_quat = encode_req04_snapshot(1, &[0.0], &[0.0, 0.0, 0.0], &[2.0, 0.0, 0.0, 0.0])
        .expect("raw encode");
    assert!(decode_req04_snapshot(&bad_quat).is_err());

    // Reject oversize dimensions.
    assert!(encode_req04_snapshot(1, &vec![0.0; MAX_TOTAL_NQ + 1], &[], &[]).is_err());
    assert!(
        encode_req04_snapshot(
            1,
            &[],
            &vec![0.0; (MAX_WORLD_NMOCAP + 1) * 3],
            &vec![0.0; (MAX_WORLD_NMOCAP + 1) * 4]
        )
        .is_err()
    );
}

#[test]
fn pose_socket_server_and_client_roundtrip() {
    let dir = TempDir::new().expect("tempdir");
    let sock_path = dir.path().join("pose.sock");
    let mut server = PoseSocketServer::bind(&sock_path).expect("bind pose server");
    let client = PoseSocketClient::new(&sock_path, Duration::from_millis(200));

    // Before first publish, client observes None cleanly.
    assert!(client.fetch().expect("fetch empty").is_none());

    let qpos = [0.0, 0.0, 0.5, 1.0, 0.0, 0.0, 0.0];
    server
        .publish_snapshot(999_000, &qpos, &[], &[])
        .expect("publish");

    let snap = client
        .fetch()
        .expect("fetch published")
        .expect("snapshot present");
    assert_eq!(snap.sampled_at_ns, 999_000);
    assert_eq!(snap.qpos, qpos);
    assert_eq!(snap.nmocap(), 0);

    server.close();
    assert!(!sock_path.exists());
}

#[test]
fn abi_guard_rejects_non_4_0_1_library() {
    let dir = TempDir::new().expect("tempdir");
    let src = dir.path().join("fake_mj.c");
    let so = dir.path().join("libfake_mujoco_410.so");
    fs::write(
        &src,
        "const char* mj_versionString(void) { return \"4.1.0\"; }\n",
    )
    .expect("write c");

    let status = Command::new("cc")
        .args(["-shared", "-fPIC", "-o"])
        .arg(&so)
        .arg(&src)
        .status()
        .expect("invoke cc");
    assert!(status.success(), "cc failed compiling fake 4.1.0 .so");

    let err = MujocoRuntime::load(&so).expect_err("must reject 4.1.0 library");
    let msg = format!("{err:#}");
    assert!(
        msg.contains("4.0.1") && msg.contains("4.1.0"),
        "unexpected ABI guard error: {msg}"
    );
}

#[test]
fn live_mujoco_4_0_1_spec_compile_step_mjb_and_egl_render() {
    let Some(lib_path) = live_mujoco_lib_path() else {
        eprintln!("Skipping live MuJoCo 4.0.1 test ({MUJOCO_LIB_ENV} not set)");
        return;
    };

    let rt = MujocoRuntime::load(&lib_path).expect("load MuJoCo 4.0.1");
    assert_eq!(rt.version_string(), "4.0.1");

    // Verify quaternion utility.
    let eye = quat_to_mat(&rt, [1.0, 0.0, 0.0, 0.0]);
    assert!(
        (eye[0] - 1.0).abs() < 1e-12
            && (eye[4] - 1.0).abs() < 1e-12
            && (eye[8] - 1.0).abs() < 1e-12
    );

    let base_xml = r#"
<mujoco model="test_bot">
  <worldbody>
    <light pos="0 -2 3" dir="0 0.6 -0.8" diffuse="0.9 0.9 0.9"/>
    <body name="torso" pos="0 0 0.6">
      <freejoint name="root_free"/>
      <geom name="torso_geom" type="box" size="0.15 0.1 0.2" rgba="0.8 0.2 0.2 1"/>
      <body name="arm" pos="0.2 0 0">
        <joint name="arm_hinge" type="hinge" axis="0 1 0" range="-1.5 1.5"/>
        <geom name="arm_geom" type="capsule" size="0.04 0.15" rgba="0.2 0.8 0.2 1"/>
      </body>
      <body name="unused_link" pos="-0.2 0 0">
        <joint name="drop_me" type="hinge" axis="0 1 0"/>
        <geom name="unused_geom" type="sphere" size="0.05"/>
      </body>
    </body>
  </worldbody>
</mujoco>
"#;
    let overlay_xml = r#"
<mujoco model="overlay">
  <worldbody>
    <body name="prop_cube" pos="0 1.2 0.25">
      <geom name="prop_box" type="box" size="0.25 0.25 0.25" rgba="0.1 0.4 0.9 1"/>
    </body>
  </worldbody>
</mujoco>
"#;

    let mut spec = MjSpec::from_xml_string(&rt, base_xml, None).expect("parse base spec");
    let drop_jnt = spec.find_joint("drop_me").expect("find drop_me");
    let drop_elem = spec.joint_element(drop_jnt).expect("drop elem");
    spec.delete_element(drop_elem).expect("delete drop_me");

    // Add floor geom + motor actuator + camera with xyaxes + equality + exclude + attach overlay.
    let world = spec.worldbody().expect("worldbody");
    let floor = spec.add_geom(world).expect("add floor");
    let floor_el = spec.geom_element(floor).expect("floor elem");
    spec.set_element_name(floor_el, "floor")
        .expect("name floor");
    let mut g_attrs = spec.geom_attrs(floor).expect("floor attrs");
    g_attrs.geom_type = GeomType::Plane as i32;
    g_attrs.size = [0.0, 0.0, 0.05];
    g_attrs.rgba = [0.6, 0.6, 0.65, 1.0];
    g_attrs.contype = 1;
    g_attrs.conaffinity = 2;
    spec.set_geom_attrs(floor, &g_attrs)
        .expect("set floor attrs");

    let arm_jnt = spec.find_joint("arm_hinge").expect("arm_hinge");
    let mut j_attrs = spec.joint_attrs(arm_jnt).expect("joint attrs");
    assert_eq!(j_attrs.jnt_type, JointType::Hinge as i32);
    j_attrs.armature = 0.02;
    j_attrs.damping[0] = 0.1;
    spec.set_joint_attrs(arm_jnt, &j_attrs)
        .expect("set joint attrs");

    let act = spec.add_actuator().expect("add actuator");
    let act_el = spec.actuator_element(act).expect("act elem");
    spec.set_element_name(act_el, "arm_hinge")
        .expect("name act");
    spec.set_actuator_target(act, "arm_hinge")
        .expect("target act");
    spec.set_actuator_to_motor(act).expect("set_to_motor");
    let mut a_attrs = spec.actuator_attrs(act).expect("act attrs");
    a_attrs.trntype = TrnType::Joint as i32;
    a_attrs.gear = [1.0, 0.0, 0.0, 0.0, 0.0, 0.0];
    a_attrs.forcelimited = Limited::True as i32;
    a_attrs.forcerange = [-5.0, 5.0];
    spec.set_actuator_attrs(act, &a_attrs)
        .expect("set act attrs");

    let eq = spec.add_equality().expect("add eq");
    let eq_el = spec.equality_element(eq).expect("eq elem");
    spec.set_element_name(eq_el, "__stand_weld")
        .expect("name eq");
    spec.set_equality_names(eq, Some("world"), Some("torso"))
        .expect("eq names");
    let mut e_attrs = spec.equality_attrs(eq).expect("eq attrs");
    e_attrs.eq_type = EqType::Weld as i32;
    e_attrs.objtype = ObjType::Body as i32;
    e_attrs.active = 0;
    e_attrs.data[3..6].copy_from_slice(&[0.0, 0.0, 0.6]);
    e_attrs.data[6..10].copy_from_slice(&[1.0, 0.0, 0.0, 0.0]);
    spec.set_equality_attrs(eq, &e_attrs).expect("set eq attrs");

    spec.add_exclude("torso", "arm").expect("add exclude");

    // Mount fixed camera looking toward torso + prop_cube (+Y).
    let cam = spec.add_camera(world).expect("add camera");
    let cam_el = spec.camera_element(cam).expect("cam elem");
    spec.set_element_name(cam_el, "head_camera")
        .expect("name cam");
    let mut c_attrs = spec.camera_attrs(cam).expect("cam attrs");
    c_attrs.pos = [0.0, -2.0, 0.8];
    c_attrs.alt_type = Orientation::XyAxes as i32;
    // Camera right=+X (1,0,0), up=+Z (0,0,1) -> looks along +Y!
    c_attrs.xyaxes = [1.0, 0.0, 0.0, 0.0, 0.0, 1.0];
    c_attrs.fovy = 60.0;
    spec.set_camera_attrs(cam, &c_attrs).expect("set cam attrs");

    let overlay = MjSpec::from_xml_string(&rt, overlay_xml, None).expect("parse overlay");
    let frame = spec.add_frame(world, None).expect("add frame");
    spec.attach_spec(frame, &overlay, "world/", "")
        .expect("attach overlay");

    let mut opt = spec.option();
    opt.timestep = 0.002;
    opt.integrator = Integrator::ImplicitFast as i32;
    spec.set_option(&opt);

    let model = spec.compile().expect("compile spec");
    assert_eq!(model.nu(), 1);
    assert_eq!(model.neq(), 1);
    assert!(model.name2id(ObjType::Joint, "drop_me").is_none());
    assert!(model.name2id(ObjType::Body, "world/prop_cube").is_some());
    assert!(model.name2id(ObjType::Camera, "head_camera").is_some());
    let eq_id = spec
        .element_id(eq_el)
        .expect("eq id")
        .expect("compiled eq id");
    assert_eq!(
        model.name2id(ObjType::Equality, "__stand_weld"),
        Some(eq_id)
    );

    // Hermetic MJB roundtrip.
    let mjb_bytes = model.serialize_hermetic_mjb().expect("serialize mjb");
    let reloaded = MjModel::from_mjb_bytes(&rt, &mjb_bytes).expect("reload mjb");
    assert_eq!(reloaded.dims(), model.dims());
    assert_eq!(reloaded.id2name(ObjType::Camera, 0), Some("head_camera"));

    let mut data = reloaded.make_data().expect("make_data");
    data.forward(&reloaded);
    assert_eq!(data.warning_number(WarningType::ContactFull), 0);
    data.ctrl_mut()[0] = 1.5;
    for _ in 0..20 {
        data.step(&reloaded);
    }
    assert!(data.time() > 0.03);

    // Real surfaceless Mesa EGL offscreen rendering.
    let mut renderer =
        EglOffscreenRenderer::new(&reloaded, 320, 240, "head_camera").expect("create EGL renderer");
    let mut rgb_a = vec![0u8; renderer.rgb24_byte_len()];
    let t0 = Instant::now();
    renderer
        .render_rgb24(&reloaded, &mut data, &mut rgb_a)
        .expect("render frame A");
    let dt_a = t0.elapsed();

    let non_zero_a = rgb_a.iter().filter(|&&b| b != 0).count();
    assert!(
        non_zero_a > 1000,
        "rendered RGB24 image appears blank (non_zero={non_zero_a})"
    );

    // Move torso dramatically across camera view and verify rendered pixels change.
    data.qpos_mut()[0] = 0.8;
    data.qpos_mut()[2] = 1.0;
    data.forward(&reloaded);
    let mut rgb_b = vec![0u8; renderer.rgb24_byte_len()];
    let t1 = Instant::now();
    renderer
        .render_rgb24(&reloaded, &mut data, &mut rgb_b)
        .expect("render frame B");
    let dt_b = t1.elapsed();
    let changed_bytes = rgb_a
        .iter()
        .zip(rgb_b.iter())
        .filter(|(a, b)| a != b)
        .count();
    assert!(
        changed_bytes > 500,
        "expected pose change to alter rendered pixels (changed={changed_bytes})"
    );
    eprintln!(
        "EGL 320x240 RGB24 render timing: frameA={:.2}ms frameB={:.2}ms changed_bytes={changed_bytes}",
        dt_a.as_secs_f64() * 1000.0,
        dt_b.as_secs_f64() * 1000.0,
    );
}

#[test]
fn spec_delete_then_add_clears_recycled_pointer_guard() {
    let Some(lib_path) = live_mujoco_lib_path() else {
        return;
    };
    let rt = MujocoRuntime::load(&lib_path).expect("load MuJoCo 4.0.1");
    let mut spec = MjSpec::new(&rt).expect("new spec");
    let world = spec.worldbody().expect("worldbody");

    // Repeatedly create and delete geoms/bodies/actuators so glibc tcache reuses
    // previously deleted mjsElement addresses; every newly created handle must stay live,
    // while stale handles from before a deletion are rejected safely without dereferencing C memory.
    let stale_geom = spec.add_geom(world).expect("add initial geom");
    let stale_geom_el = spec.geom_element(stale_geom).expect("stale geom elem");
    spec.delete_element(stale_geom_el)
        .expect("delete initial geom");
    assert!(
        spec.geom_attrs(stale_geom).is_err(),
        "stale pre-delete geom handle must be rejected"
    );
    let world_el = spec.body_element(world).expect("world elem");
    assert!(
        spec.delete_element(world_el).is_err(),
        "immortal world body cannot be deleted"
    );

    for i in 0..64 {
        let g = spec.add_geom(world).expect("add geom");
        let ge = spec.geom_element(g).expect("geom elem");
        spec.set_element_name(ge, &format!("g_{i}"))
            .expect("name geom");
        let _ = spec.geom_attrs(g).expect("geom attrs");
        spec.delete_element(ge).expect("delete geom");
        assert!(spec.geom_attrs(g).is_err());
        assert!(spec.geom_attrs(stale_geom).is_err());

        let b = spec.add_body(world).expect("add body");
        let be = spec.body_element(b).expect("body elem");
        spec.set_element_name(be, &format!("b_{i}"))
            .expect("name body");
        let _ = spec.body_attrs(b).expect("body attrs");
        spec.delete_element(be).expect("delete body");
        assert!(spec.body_attrs(b).is_err());

        let a = spec.add_actuator().expect("add actuator");
        let ae = spec.actuator_element(a).expect("act elem");
        spec.set_element_name(ae, &format!("a_{i}"))
            .expect("name act");
        let _ = spec.actuator_attrs(a).expect("act attrs");
        spec.delete_element(ae).expect("delete act");
        assert!(spec.actuator_attrs(a).is_err());
    }
}

#[test]
fn spec_delete_preserves_unrelated_live_handles_and_invalidates_deleted_subtree() {
    let Some(lib_path) = live_mujoco_lib_path() else {
        return;
    };
    let rt = MujocoRuntime::load(&lib_path).expect("load MuJoCo 4.0.1");
    let mut spec = MjSpec::new(&rt).expect("new spec");
    let world = spec.worldbody().expect("worldbody");

    let geom_a = spec.add_geom(world).expect("add geom A");
    let geom_a_el = spec.geom_element(geom_a).expect("geom A elem");
    let body_b = spec.add_body(world).expect("add body B");
    let body_b_el = spec.body_element(body_b).expect("body B elem");
    let child_geom = spec.add_geom(body_b).expect("add child geom on body B");

    // Deleting geom A MUST NOT invalidate live handle to unrelated body B or its child geom.
    spec.delete_element(geom_a_el).expect("delete geom A");
    assert!(spec.geom_attrs(geom_a).is_err());
    assert!(spec.body_attrs(body_b).is_ok());
    assert!(spec.geom_attrs(child_geom).is_ok());

    // Deleting body B MUST invalidate BOTH body B and its recursively deleted child geom.
    spec.delete_element(body_b_el).expect("delete body B");
    assert!(spec.body_attrs(body_b).is_err());
    assert!(spec.geom_attrs(child_geom).is_err());
}

#[test]
fn mismatched_model_rejected_on_data_and_egl_renderer() {
    let Some(lib_path) = live_mujoco_lib_path() else {
        return;
    };
    let rt = MujocoRuntime::load(&lib_path).expect("load MuJoCo 4.0.1");
    let xml = r#"
<mujoco model="m">
  <worldbody>
    <camera name="cam" pos="0 -1 1" xyaxes="1 0 0 0 0 1"/>
    <body name="b" pos="0 0 0.5">
      <freejoint/>
      <geom type="sphere" size="0.1"/>
    </body>
  </worldbody>
</mujoco>
"#;
    let m1 = MjSpec::from_xml_string(&rt, xml, None)
        .expect("parse m1")
        .compile()
        .expect("compile m1");
    let m2 = MjSpec::from_xml_string(&rt, xml, None)
        .expect("parse m2")
        .compile()
        .expect("compile m2");
    assert_ne!(m1.model_id(), m2.model_id());

    let mut d1 = m1.make_data().expect("d1");
    let mut d2 = m2.make_data().expect("d2");

    // Result-returning methods return Err on mismatched model.
    assert!(d1.contact_force(&m2, 0).is_err());
    let mut qfrc = vec![0.0; m2.nv()];
    assert!(
        d1.apply_ft(&m2, [0.0; 3], [0.0; 3], [0.0; 3], 1, &mut qfrc)
            .is_err()
    );

    // Unit-returning dynamics methods fail closed via panic (never UB) on mismatched model.
    let panic_res = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        d1.step(&m2);
    }));
    assert!(panic_res.is_err(), "d1.step(&m2) must fail closed");

    let mut renderer = EglOffscreenRenderer::new(&m1, 64, 64, "cam").expect("egl m1");
    let mut rgb = vec![0u8; renderer.rgb24_byte_len()];
    assert!(
        renderer.render_rgb24(&m2, &mut d2, &mut rgb).is_err(),
        "renderer bound to m1 must reject m2"
    );
    assert!(
        renderer.render_rgb24(&m1, &mut d2, &mut rgb).is_err(),
        "renderer bound to m1 must reject d2 from m2"
    );
    renderer
        .render_rgb24(&m1, &mut d1, &mut rgb)
        .expect("matching m1/d1 render succeeds");
}
