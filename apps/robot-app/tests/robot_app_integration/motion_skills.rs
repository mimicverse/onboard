// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Motion session CAS, control error mapping, skill catalog execution, and manual jog tests.

use std::collections::BTreeMap;

use http::StatusCode;
use http_body_util::BodyExt;
use onboard_hardware_sdk::{release::ActiveRelease, transport::SeqPacketStream};
use onboard_robot_control_sdk::{
    ControlErrorCode, ControlRequest, ControlResponse, MAX_BODY_JOINTS, MotionMode, MotionPhase,
    ResourceMask, read_frame, write_frame,
};
use serde_json::Value;
use tempfile::TempDir;

use onboard_robot_app::{
    http_common::core_response_to_http,
    ingress::skills::handle_catalog_get,
    motion::freeze_body_start_intent,
    safety::{
        authority::{AuthorityGate, MotionDomain},
        estop::DirectEStopClient,
    },
    tasks::{SceneFailurePolicy, SkillInputTarget},
};

use crate::harness::{
    TestCtxOptions, armed_test_estop, build_demo_skill_catalog, build_test_ctx,
    make_base_platform_info, make_base_snapshot, post_http_req, raw_http_request,
    spawn_test_http_server,
};

#[test]
fn p0_06_start_intent_and_motion_session_cas_fence_stale_arm_after_cancel() {
    let snap = make_base_snapshot(77, 5, MotionMode::Standby, MotionPhase::Idle);
    let release = ActiveRelease {
        revision: 1,
        platform_digest: [0x11; 32],
        catalog_digest: [0x22; 32],
        approval_digest: [0xAA; 32],
        catalog_generation: 2,
    };
    let frozen = freeze_body_start_intent(&snap, &release).expect("freeze intent");
    assert_eq!(frozen.expected_boot_id, 77);
    assert_eq!(frozen.expected_generation, 5);
    assert_eq!(frozen.scope, ResourceMask::BODY);

    let gate = AuthorityGate::new();
    let permit = gate
        .claim_operator_permit(MotionDomain::Body, || Ok(1))
        .expect("permit");
    let e0 = gate.capture_body_launch_epoch();
    gate.fence_body_launch();
    assert!(gate.try_commit_body_launch(e0, &permit).is_err());

    let e1 = gate.capture_body_launch_epoch();
    assert!(gate.try_commit_body_launch(e1, &permit).is_ok());
}

#[test]
fn bug07_core_rejected_maps_to_http_error_status_never_200() {
    let stale = core_response_to_http(ControlResponse::Rejected {
        code: ControlErrorCode::StaleGeneration,
        message: "stale generation".into(),
        current_generation: 4,
    });
    assert_eq!(stale.status(), StatusCode::CONFLICT);

    let missing = core_response_to_http(ControlResponse::Rejected {
        code: ControlErrorCode::PolicyNotFound,
        message: "missing".into(),
        current_generation: 4,
    });
    assert_eq!(missing.status(), StatusCode::NOT_FOUND);

    let bad = core_response_to_http(ControlResponse::Rejected {
        code: ControlErrorCode::InvalidRequest,
        message: "invalid".into(),
        current_generation: 4,
    });
    assert_eq!(bad.status(), StatusCode::BAD_REQUEST);
}

#[tokio::test]
async fn b4_in_process_skill_sdk_catalog_default_ticks_and_lattice_validation() {
    let dir = TempDir::new().expect("tmp");
    let core_sock = dir.path().join("control.sock");
    let listener = std::os::unix::net::UnixListener::bind(&core_sock).expect("bind core sock");
    let catalog = build_demo_skill_catalog();
    let expected_entry_digest = catalog.get("quadrupedal_walk").expect("skill").entry_digest;

    let core_server = std::thread::spawn(move || {
        let mut active = false;
        let mut generation = 1u64;
        let mut snapshot_rpcs = 0usize;
        let mut policy_input_rpcs = 0usize;
        let mut handled = 0usize;
        while handled < 8 && policy_input_rpcs == 0 {
            let (mut stream, _) = listener.accept().expect("accept core");
            while handled < 8 && policy_input_rpcs == 0 {
                let Ok(req) = read_frame::<ControlRequest, _>(&mut stream) else {
                    break;
                };
                let req = match req {
                    ControlRequest::Fenced { request, .. } => *request,
                    other => other,
                };
                handled += 1;
                let resp = match req {
                    ControlRequest::GetPlatformInfo => {
                        ControlResponse::PlatformInfo(Box::new(make_base_platform_info(77, 0)))
                    }
                    ControlRequest::GetSnapshot => {
                        snapshot_rpcs += 1;
                        let mut snap = make_base_snapshot(
                            77,
                            generation,
                            if active {
                                MotionMode::Policy
                            } else {
                                MotionMode::Standby
                            },
                            if active {
                                MotionPhase::Active
                            } else {
                                MotionPhase::Idle
                            },
                        );
                        snap.active_policy_id = active.then(|| "quadrupedal_walk".into());
                        ControlResponse::Snapshot(Box::new(snap))
                    }
                    ControlRequest::StartPolicy { spec, .. } => {
                        assert_eq!(spec.policy_id, "quadrupedal_walk");
                        assert_eq!(spec.entry_digest, expected_entry_digest);
                        let init = spec.initial_input.expect("default_channel_values");
                        assert_eq!(init.channels.len(), 1);
                        assert_eq!(init.channels[0].channel_id, "vx");
                        assert_eq!(init.channels[0].value_ticks, 100);
                        active = true;
                        generation = 2;
                        ControlResponse::Accepted { generation }
                    }
                    ControlRequest::UpdatePolicyInput { input, .. } => {
                        policy_input_rpcs += 1;
                        assert_eq!(input.channels[0].channel_id, "vx");
                        assert_eq!(input.channels[0].value_ticks, 200);
                        ControlResponse::Accepted { generation }
                    }
                    _ => ControlResponse::Accepted { generation },
                };
                write_frame(&mut stream, &resp).expect("write resp");
            }
        }
        (snapshot_rpcs, policy_input_rpcs)
    });

    let (estop_client, _estop_peer) = armed_test_estop();
    let mut opts = TestCtxOptions::minimal(estop_client);
    opts.instance_id = "test-b4";
    opts.control_socket = Some(core_sock);
    opts.skill_catalog = Some(catalog);
    let ctx = build_test_ctx(&dir, opts);

    let cat_resp = handle_catalog_get(&ctx);
    assert_eq!(cat_resp.status(), StatusCode::OK);
    let cat_bytes = cat_resp
        .into_body()
        .collect()
        .await
        .expect("collect")
        .to_bytes();
    let cat_doc: Value = serde_json::from_slice(&cat_bytes).expect("json");
    assert_eq!(cat_doc["skills"][0]["skill_id"], "quadrupedal_walk");
    assert_eq!(
        cat_doc["skills"][0]["interface"]["channels"][0]["default_ticks"],
        100
    );
    assert_eq!(
        cat_doc["skills"][0]["interface"]["channels"][0]["hotkeys"]["inc"],
        "ArrowUp"
    );

    let permit = ctx
        .claim_operator_permit(MotionDomain::Body)
        .expect("operator permit");
    let launch = ctx
        .tasks
        .freeze_skill_start_at_ingress("quadrupedal_walk")
        .expect("freeze start");
    let started = ctx
        .tasks
        .execute_frozen_skill_start(launch, &permit, SceneFailurePolicy::FailClosed, true)
        .expect("start skill");
    assert!(!started.superseded_after_accept);
    assert_eq!(started.generation, 2);

    // Out-of-bounds and off-step values must fail in-process before Core RPC.
    let mut bad_range = BTreeMap::new();
    bad_range.insert("vx".into(), 999);
    let err_range = ctx
        .tasks
        .execute_skill_input(
            &bad_range,
            SkillInputTarget::OperatorDynamic {
                expected_generation: None,
            },
            &permit,
        )
        .unwrap_err();
    assert_eq!(err_range.status(), StatusCode::BAD_REQUEST);
    assert_eq!(err_range.code(), Some("channel_validation_failed"));

    let mut bad_step = BTreeMap::new();
    bad_step.insert("vx".into(), 105);
    let err_step = ctx
        .tasks
        .execute_skill_input(
            &bad_step,
            SkillInputTarget::OperatorDynamic {
                expected_generation: None,
            },
            &permit,
        )
        .unwrap_err();
    assert_eq!(err_step.status(), StatusCode::BAD_REQUEST);

    let mut ok_input = BTreeMap::new();
    ok_input.insert("vx".into(), 200);
    assert!(matches!(
        ctx.tasks.execute_skill_input(
            &ok_input,
            SkillInputTarget::OperatorDynamic {
                expected_generation: None,
            },
            &permit,
        ),
        Ok(ControlResponse::Accepted { generation: 2 })
    ));

    let (snapshot_rpcs, policy_input_rpcs) = core_server.join().expect("core server join");
    assert_eq!(policy_input_rpcs, 1);
    // StartPolicy refreshes before + after (2 GetSnapshots); active UpdatePolicyInput uses cached state (0 extra!).
    assert_eq!(
        snapshot_rpcs, 2,
        "1-RPC UpdatePolicyInput hot path must not issue redundant GetSnapshot calls"
    );
}

#[tokio::test]
async fn manual_jog_streams_start_then_live_update_manual() {
    let dir = TempDir::new().expect("tmp");
    let core_sock = dir.path().join("control.sock");
    let listener = std::os::unix::net::UnixListener::bind(&core_sock).expect("bind core sock");

    let core_server = std::thread::spawn(move || {
        let mut mode = MotionMode::Standby;
        let mut phase = MotionPhase::Idle;
        let mut generation = 1u64;
        let mut positions = [0.0f32; MAX_BODY_JOINTS];
        let mut starts = 0usize;
        let mut updates = 0usize;
        let mut snapshot_rpcs = 0usize;
        let make_snap = |mode: MotionMode,
                         phase: MotionPhase,
                         generation: u64,
                         positions: [f32; MAX_BODY_JOINTS]| {
            let mut snap = make_base_snapshot(77, generation, mode, phase);
            snap.slot = 1;
            snap.gimbal_generation = 0;
            snap.joint_valid_mask = 1;
            snap.joint_position_rad = positions;
            snap.joint_torque_on_mask = if mode == MotionMode::Manual { 1 } else { 0 };
            ControlResponse::Snapshot(Box::new(snap))
        };
        let mut handled = 0usize;
        while handled < 12 && !(starts == 1 && updates == 2) {
            let (mut stream, _) = listener.accept().expect("accept core");
            while handled < 12 && !(starts == 1 && updates == 2) {
                let Ok(req) = read_frame::<ControlRequest, _>(&mut stream) else {
                    break;
                };
                let req = match req {
                    ControlRequest::Fenced { request, .. } => *request,
                    other => other,
                };
                handled += 1;
                let resp = match req {
                    ControlRequest::GetPlatformInfo => {
                        ControlResponse::PlatformInfo(Box::new(make_base_platform_info(77, 0)))
                    }
                    ControlRequest::GetSnapshot => {
                        snapshot_rpcs += 1;
                        make_snap(mode, phase, generation, positions)
                    }
                    ControlRequest::StartManual { target, .. } => {
                        assert_eq!(mode, MotionMode::Standby, "StartManual only when Standby");
                        starts += 1;
                        mode = MotionMode::Manual;
                        phase = MotionPhase::Active;
                        generation += 1;
                        positions = target.target_rad;
                        ControlResponse::Accepted { generation }
                    }
                    ControlRequest::UpdateManual {
                        generation: req_gen,
                        target,
                        ..
                    } => {
                        assert_eq!(mode, MotionMode::Manual);
                        assert_eq!(req_gen, generation);
                        updates += 1;
                        positions = target.target_rad;
                        ControlResponse::Accepted { generation }
                    }
                    other => panic!("unexpected core request: {other:?}"),
                };
                write_frame(&mut stream, &resp).expect("write resp");
            }
        }
        (starts, updates, snapshot_rpcs, positions[0])
    });

    let (app_hal, _peer) = SeqPacketStream::pair().expect("pair");
    let mut opts = TestCtxOptions::minimal(DirectEStopClient::from_stream(app_hal).expect("estop"));
    opts.instance_id = "test-jog";
    opts.control_socket = Some(core_sock);
    let ctx = build_test_ctx(&dir, opts);
    let addr = spawn_test_http_server(ctx).await;

    for target in [0.25f32, 0.45f32, 0.65f32] {
        let body = format!(r#"{{"joint":"joint_0","target_rad":{target}}}"#);
        let req = post_http_req(
            addr,
            "/api/control/manual/jog",
            "Content-Type: application/json\r\n",
            &body,
        );
        let resp = raw_http_request(addr, &req).await;
        assert!(
            resp.starts_with("HTTP/1.1 200 OK"),
            "jog to {target} failed: {resp}"
        );
    }

    let (starts, updates, snapshot_rpcs, final_pos) = core_server.join().expect("core server join");
    assert_eq!(starts, 1, "must invoke StartManual once");
    assert_eq!(
        updates, 2,
        "subsequent live slider ticks must invoke UpdateManual"
    );
    // Only 2 GetSnapshot calls (cold entry before StartManual + post-StartManual cache seed);
    // ticks #2 and #3 take the 1-RPC UpdateManual hot path with 0 GetSnapshot calls!
    assert_eq!(
        snapshot_rpcs, 2,
        "continuous manual slider updates must take 1-RPC UpdateManual hot path"
    );
    assert!((final_pos - 0.65).abs() < 1e-5);
}

#[tokio::test]
async fn prepare_pose_builds_smoothstep_playback_from_ssot_platform_policy_info() {
    let dir = TempDir::new().expect("tmp");
    let core_sock = dir.path().join("control.sock");
    let listener = std::os::unix::net::UnixListener::bind(&core_sock).expect("bind core sock");

    let mut entry_pos = [0.0f32; MAX_BODY_JOINTS];
    entry_pos[0] = 1.5;
    entry_pos[1] = -0.5;
    let mut start_pos = [0.0f32; MAX_BODY_JOINTS];
    start_pos[0] = 0.0;
    start_pos[1] = 0.25;

    let core_server = std::thread::spawn(move || {
        let mut prepared_gains = None;
        let mut prepared_wps: Vec<onboard_robot_control_sdk::PlaybackWaypoint> = Vec::new();
        let mut started_handle = None;
        let mut generation = 5u64;
        let mut mode = MotionMode::Standby;
        let mut phase = MotionPhase::Idle;

        let mut handled = 0usize;
        while handled < 8 && started_handle.is_none() {
            let (mut stream, _) = listener.accept().expect("accept core");
            while handled < 8 {
                let Ok(req) = read_frame::<ControlRequest, _>(&mut stream) else {
                    break;
                };
                let req = match req {
                    ControlRequest::Fenced { request, .. } => *request,
                    other => other,
                };
                handled += 1;
                let resp = match req {
                    ControlRequest::GetPlatformInfo => {
                        let mut info = make_base_platform_info(88, 0);
                        info.policies = vec![onboard_robot_control_sdk::PlatformPolicyInfo {
                            policy_id: "bipedal_walk".into(),
                            active_mask: 0x03,
                            default_kp_scale: 0.5,
                            default_kd_scale: 0.0,
                            entry_joint_positions_rad: Some(entry_pos),
                            entry_projected_gravity: Some([0.0, 0.0, -1.0]),
                            entry_max_joint_error_rad: Some(0.35),
                            entry_gravity_error_rad: Some(0.35),
                            entry_angular_speed_rad_per_s: None,
                        }];
                        ControlResponse::PlatformInfo(Box::new(info))
                    }
                    ControlRequest::GetSnapshot => {
                        let mut s = make_base_snapshot(88, generation, mode, phase);
                        s.joint_valid_mask = 0x03;
                        s.joint_position_rad = start_pos;
                        ControlResponse::Snapshot(Box::new(s))
                    }
                    ControlRequest::PreparePlayback {
                        waypoints,
                        kp_scale,
                        kd_scale,
                        ..
                    } => {
                        prepared_gains = Some((kp_scale, kd_scale));
                        prepared_wps = waypoints;
                        ControlResponse::PlaybackPrepared {
                            boot_id: 88,
                            handle_id: 42,
                            waypoint_count: prepared_wps.len(),
                            trajectory_digest: "cc".repeat(32),
                        }
                    }
                    ControlRequest::StartPlayback {
                        handle_id,
                        intent,
                        expected_trajectory_digest,
                    } => {
                        assert_eq!(handle_id, 42);
                        assert_eq!(intent.expected_generation, generation);
                        assert_eq!(expected_trajectory_digest, "cc".repeat(32));
                        started_handle = Some(handle_id);
                        generation += 1;
                        mode = MotionMode::Playback;
                        phase = MotionPhase::Active;
                        ControlResponse::Accepted { generation }
                    }
                    other => panic!("unexpected core request: {other:?}"),
                };
                write_frame(&mut stream, &resp).expect("write resp");
                if started_handle.is_some() && mode == MotionMode::Playback && handled >= 5 {
                    break;
                }
            }
        }
        (prepared_gains, prepared_wps, started_handle)
    });

    let (app_hal, _peer) = SeqPacketStream::pair().expect("pair");
    let mut opts = TestCtxOptions::minimal(DirectEStopClient::from_stream(app_hal).expect("estop"));
    opts.instance_id = "test-prepare";
    opts.control_socket = Some(core_sock);
    let ctx = build_test_ctx(&dir, opts);
    let addr = spawn_test_http_server(ctx).await;

    let req = post_http_req(
        addr,
        "/api/skills/prepare-pose",
        "Content-Type: application/json\r\n",
        r#"{"skill_id":"bipedal_walk"}"#,
    );
    let resp = raw_http_request(addr, &req).await;
    assert!(
        resp.starts_with("HTTP/1.1 200 OK"),
        "prepare-pose failed: {resp}"
    );
    let body_str = resp.split("\r\n\r\n").nth(1).unwrap_or("");
    let body: serde_json::Value = serde_json::from_str(body_str).expect("json body");
    assert_eq!(body["ok"], true);
    assert_eq!(body["handle_id"], 42);
    // Prepare pose uses the policy's declared default stiffness (zero stiffness step at Tick 0).
    assert_eq!(body["kp_scale"], 0.5);
    assert_eq!(body["kd_scale"], 0.0);
    // max_disp = 1.5 rad -> duration = max(3.0, 1.5 * 1.5 / 0.5) = 4.5s -> 4500 ms!
    assert_eq!(body["duration_ms"], 4500);

    let (gains, wps, started) = core_server.join().expect("join core");
    assert_eq!(gains, Some((Some(0.5), Some(0.0))));
    assert_eq!(started, Some(42));
    assert_eq!(wps.len(), 226); // 4500ms / 20ms + 1
    assert_eq!(wps[0].elapsed_ms, 0);
    assert_eq!(wps[0].joint_mask, 0x03);
    assert!((wps[0].positions_rad[0] - 0.0).abs() < 1e-5);
    assert!((wps[0].positions_rad[1] - 0.25).abs() < 1e-5);
    let last = wps.last().unwrap();
    assert_eq!(last.elapsed_ms, 4500);
    assert!((last.positions_rad[0] - 1.5).abs() < 1e-5);
    assert!((last.positions_rad[1] - (-0.5)).abs() < 1e-5);
}

#[test]
fn ssot_arm_safety_reflex_arms_only_declared_skills_when_reflex_policy_is_preloaded() {
    use crate::harness::skill_fixture::{SkillFixtureSpec, build_skill_catalog};
    use onboard_robot_control_sdk::PlatformPolicyInfo;
    use onboard_skill_sdk::ExecutionModel;

    let mut walk = SkillFixtureSpec::qualified_walk("bipedal_walk", "Bipedal Walk");
    walk.arm_safety_reflex = true;
    let trans = SkillFixtureSpec::finite_transition(
        "bipedal_to_quadrupedal",
        "Bipedal to Quadrupedal",
        "stand",
        "quadrupedal_walk",
    );
    let mut reflex = SkillFixtureSpec::qualified_walk("fall_protection", "Fall Protection");
    reflex.execution_model = ExecutionModel::SafetyReflex;

    let catalog = build_skill_catalog(&[walk, trans, reflex], 2);

    let run_case = |preload_reflex: bool| -> (bool, bool) {
        let dir = TempDir::new().expect("tempdir");
        let core_sock = dir.path().join("core.sock");
        let listener = std::os::unix::net::UnixListener::bind(&core_sock).expect("bind core");
        let server = std::thread::spawn(move || {
            let mut info = make_base_platform_info(88, 0);
            info.policies = vec![
                PlatformPolicyInfo {
                    policy_id: "bipedal_walk".into(),
                    active_mask: 0x03,
                    default_kp_scale: 0.5,
                    default_kd_scale: 0.0,
                    entry_joint_positions_rad: None,
                    entry_projected_gravity: None,
                    entry_max_joint_error_rad: None,
                    entry_gravity_error_rad: None,
                    entry_angular_speed_rad_per_s: None,
                },
                PlatformPolicyInfo {
                    policy_id: "bipedal_to_quadrupedal".into(),
                    active_mask: 0x03,
                    default_kp_scale: 1.0,
                    default_kd_scale: 0.5,
                    entry_joint_positions_rad: None,
                    entry_projected_gravity: None,
                    entry_max_joint_error_rad: None,
                    entry_gravity_error_rad: None,
                    entry_angular_speed_rad_per_s: None,
                },
            ];
            if preload_reflex {
                info.policies.push(PlatformPolicyInfo {
                    policy_id: "fall_protection".into(),
                    active_mask: 0x03,
                    default_kp_scale: 0.5,
                    default_kd_scale: 0.0,
                    entry_joint_positions_rad: None,
                    entry_projected_gravity: None,
                    entry_max_joint_error_rad: None,
                    entry_gravity_error_rad: None,
                    entry_angular_speed_rad_per_s: None,
                });
            }
            for _ in 0..8 {
                let Ok((mut stream, _)) = listener.accept() else {
                    break;
                };
                while let Ok(req) = read_frame::<ControlRequest, _>(&mut stream) {
                    let req = match req {
                        ControlRequest::Fenced { request, .. } => *request,
                        other => other,
                    };
                    let resp = match req {
                        ControlRequest::GetPlatformInfo => {
                            ControlResponse::PlatformInfo(Box::new(info.clone()))
                        }
                        ControlRequest::GetSnapshot => ControlResponse::Snapshot(Box::new(
                            make_base_snapshot(88, 1, MotionMode::Standby, MotionPhase::Idle),
                        )),
                        _ => ControlResponse::Accepted { generation: 2 },
                    };
                    if write_frame(&mut stream, &resp).is_err() {
                        break;
                    }
                }
            }
        });

        let (estop_client, _estop_peer) = armed_test_estop();
        let mut opts = TestCtxOptions::minimal(estop_client);
        opts.control_socket = Some(core_sock);
        opts.skill_catalog = Some(catalog.clone());
        let ctx = build_test_ctx(&dir, opts);
        let _ = ctx.sampler.refresh();

        let walk_launch = ctx
            .tasks
            .freeze_skill_start_at_ingress("bipedal_walk")
            .expect("freeze bipedal_walk");
        let trans_launch = ctx
            .tasks
            .freeze_skill_start_at_ingress("bipedal_to_quadrupedal")
            .expect("freeze bipedal_to_quadrupedal");
        drop(ctx);
        drop(server);
        (
            walk_launch.spec.arm_safety_reflex,
            trans_launch.spec.arm_safety_reflex,
        )
    };

    // With safety_reflex preloaded: bipedal_walk arms automatically, transition NEVER arms.
    assert_eq!(run_case(true), (true, false));
    // Without safety_reflex preloaded: bipedal_walk degrades cleanly to false (never rejected).
    assert_eq!(run_case(false), (false, false));
}
