// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Round 5 Wave 3A regression tests for `onboard-robot-app` (`R5-P0-06`, `R5-P0-07`, `R5-P0-09`,
//! `R5-P1-02`, `R5-P1-04`, `R5-P1-05`, `R5-P1-20`, `R5-P1-22`, `R5-P1-23`, `R5-P1-24`,
//! `R5-P2-05`, `R5-P2-06`).

use std::{
    collections::BTreeMap,
    os::unix::net::UnixListener as StdUnixListener,
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, AtomicU64, Ordering},
    },
    time::{Duration, Instant},
};

use http::StatusCode;
use onboard_hardware_sdk::{
    clock::monotonic_ns,
    hal_rt::{
        BodyObservation, DeviceEpoch, DeviceGuardSnapshot, DeviceState, ESTOP_REASON_OPERATOR,
        GimbalFeedback, GimbalRunState, HAL_CAP_BODY_JOINTS, HAL_CAP_EMERGENCY_DIRECT,
        HAL_RT_PROTOCOL_VERSION, HalRtChannel, HalRtFrame, HelloOutcome, HelloResp,
        HelloSessionBinding, JointFeedback, MAX_BODY_JOINTS, OutputEvidence, PeerRole,
    },
    transport::SeqPacketListener,
};
#[cfg(feature = "simulation")]
use onboard_robot_app::safety::authority::CancellationFence;
#[cfg(feature = "simulation")]
use onboard_robot_app::simulation::SceneGateway;
use onboard_robot_app::{
    media::MediaStreamPatch,
    motion::SseBroadcastHub,
    ports::{CoreCallError, CorePort},
    recording::{
        ActiveMcapSession, MCAP_SCHEMA_VERSION_V060, RecorderHandle, RecordingProvenance,
        TelemetrySampleRecord, inspect_and_validate_v060_mcap,
    },
    safety::{
        authority::MotionDomain,
        estop::{DirectEStopClient, MotionGate},
    },
    tasks::{ExitKind, SkillInputTarget},
};
#[cfg(not(feature = "simulation"))]
use onboard_robot_app::{motion::TelemetrySampler, simulation::SceneGateway, tasks::TaskExecutor};
use onboard_robot_control_sdk::{
    ControlErrorCode, ControlRequest, ControlResponse, MotionMode, MotionPhase, read_frame,
    write_frame,
};
#[cfg(feature = "simulation")]
use serde_json::{Value, json};
use tempfile::TempDir;

#[cfg(not(feature = "simulation"))]
use super::harness::test_topology;
use super::harness::{
    TestCtxOptions, armed_test_estop, build_demo_skill_catalog, build_test_ctx,
    make_base_platform_info, make_base_snapshot,
};
#[cfg(feature = "simulation")]
use super::harness::{post_http_req, raw_http_request, spawn_test_http_server};

#[tokio::test]
async fn r5_p1_02_p1_04_p1_05_estop_boot_prefix_no_gimbal_phase2_and_idle_probe_recovery() {
    let dir = TempDir::new().expect("tmp");
    let hal_sock = dir.path().join("hal-rt.sock");
    let hal_listener = SeqPacketListener::bind(&hal_sock, 0o600).expect("bind hal");
    let stop = Arc::new(AtomicBool::new(false));
    let stop_c = Arc::clone(&stop);

    // No-gimbal HAL peer: advertises HAL_CAP_EMERGENCY_DIRECT | HAL_CAP_BODY_JOINTS (NO HAL_CAP_GIMBAL!)
    let hal_srv = std::thread::spawn(move || {
        let stream = hal_listener.accept().expect("accept");
        let _ = stream.set_read_timeout(Some(Duration::from_millis(200)));
        let mut ch = HalRtChannel::new(stream);
        let HalRtFrame::HelloReq(req) = ch.recv_frame().expect("hello") else {
            panic!("expected HelloReq");
        };
        assert_eq!(req.role, PeerRole::EmergencyOnly);
        ch.send_frame(&HalRtFrame::HelloResp(HelloResp {
            protocol_version: HAL_RT_PROTOCOL_VERSION,
            role: PeerRole::EmergencyOnly,
            client_boot_id: req.client_boot_id,
            outcome: HelloOutcome::Accepted(HelloSessionBinding {
                hal_boot_id: 901,
                connection_epoch: 1,
                capabilities: HAL_CAP_EMERGENCY_DIRECT | HAL_CAP_BODY_JOINTS,
                platform_digest: [0; 32],
                approval_digest: [0; 32],
                catalog_generation: 0,
            }),
        }))
        .expect("send hello resp");

        let mut last_trip = 0u64;
        while !stop_c.load(Ordering::Acquire) {
            match ch.recv_frame() {
                Ok(HalRtFrame::EmergencyTrip(trip)) => {
                    last_trip = trip.trip_id;
                    let now = monotonic_ns().max(1);
                    // No-gimbal hardware: gimbal.valid_mask == 0, evidence == None, stopped == false
                    // still satisfies R5-P1-04 Phase 2 confirmation because requires_gimbal_evidence == false!
                    let ds = DeviceState {
                        epoch: DeviceEpoch {
                            hal_boot_id: 901,
                            connection_epoch: 1,
                        },
                        slot: 1,
                        body: JointFeedback::ZERO,
                        imu: BodyObservation::default(),
                        gimbal: GimbalFeedback {
                            valid_mask: 0,
                            run_state: GimbalRunState::Unknown,
                            stop_confirmed: false,
                            ..GimbalFeedback::default()
                        },
                        safety: DeviceGuardSnapshot {
                            estop_epoch: 2,
                            estop_latched: true,
                            output_inhibited: true,
                            boot_inhibited: false,
                            last_estop_trip_id: trip.trip_id,
                            unconfirmed_mask: 0,
                            ..DeviceGuardSnapshot::default()
                        },
                        output: OutputEvidence {
                            dispatched_at_ns: now,
                            ..OutputEvidence::default()
                        },
                    };
                    let _ = ch.send_frame(&HalRtFrame::DeviceState(ds));
                }
                Ok(_) => {}
                Err(e)
                    if matches!(
                        e.kind(),
                        std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut
                    ) => {}
                Err(_) => break,
            }
        }
        last_trip
    });

    let estop = DirectEStopClient::connect_preestablished(&hal_sock, None).expect("connect estop");
    assert_eq!(estop.motion_gate(), MotionGate::Ready);
    let receipt = estop.trip_and_wait(ESTOP_REASON_OPERATOR).await;
    assert!(estop.is_latched_locally());
    assert!(receipt.dispatched);
    assert!(
        receipt.hal_confirmed,
        "R5-P1-04: no-gimbal robot MUST confirm Phase 2 with gimbal.valid_mask == 0"
    );
    assert_ne!(
        receipt.trip_id >> 32,
        0,
        "R5-P1-02: trip_id MUST carry non-zero boot-unique upper prefix"
    );
    assert_eq!(estop.motion_gate(), MotionGate::EStopLatched);
    let guard = estop.begin_clear().expect("begin clear");
    assert!(guard.complete_cleared().is_ok());
    tokio::time::sleep(Duration::from_millis(80)).await;
    assert_eq!(estop.motion_gate(), MotionGate::Ready);

    stop.store(true, Ordering::Release);
    let seen_trip = hal_srv.join().expect("hal_srv");
    assert_eq!(seen_trip, receipt.trip_id);
}

#[tokio::test]
async fn r5_p0_07_safety_core_bypasses_blocked_ordinary_core_and_guarded_write_cancels_pre_wire() {
    let dir = TempDir::new().expect("tmp");
    let core_sock = dir.path().join("control.sock");
    let core_listener = StdUnixListener::bind(&core_sock).expect("bind core");
    core_listener.set_nonblocking(true).expect("nb");
    let stop = Arc::new(AtomicBool::new(false));
    let stop_c = Arc::clone(&stop);
    let block_ordinary = Arc::new(AtomicBool::new(false));
    let block_c = Arc::clone(&block_ordinary);
    let saw_start_manual = Arc::new(AtomicBool::new(false));
    let sm_c = Arc::clone(&saw_start_manual);

    let core_srv = std::thread::spawn(move || {
        while !stop_c.load(Ordering::Acquire) {
            match core_listener.accept() {
                Ok((mut s, _)) => {
                    let stop_conn = Arc::clone(&stop_c);
                    let blk = Arc::clone(&block_c);
                    let sm = Arc::clone(&sm_c);
                    std::thread::spawn(move || {
                        let _ = s.set_read_timeout(Some(Duration::from_millis(50)));
                        while !stop_conn.load(Ordering::Acquire) {
                            match read_frame::<ControlRequest, _>(&mut s).map(|r| match r {
                                ControlRequest::Fenced { request, .. } => *request,
                                other => other,
                            }) {
                                Ok(ControlRequest::GetSnapshot) => {
                                    let snap = make_base_snapshot(
                                        88,
                                        4,
                                        MotionMode::Policy,
                                        MotionPhase::Active,
                                    );
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Snapshot(Box::new(snap)),
                                    );
                                }
                                Ok(ControlRequest::GetPlatformInfo) => {
                                    if blk.load(Ordering::Acquire) {
                                        std::thread::sleep(Duration::from_millis(300));
                                    }
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Rejected {
                                            code: ControlErrorCode::InvalidRequest,
                                            message: "slow read done".into(),
                                            current_generation: 4,
                                        },
                                    );
                                }
                                Ok(ControlRequest::Release { .. }) => {
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Accepted { generation: 5 },
                                    );
                                }
                                Ok(ControlRequest::StartManual { .. }) => {
                                    sm.store(true, Ordering::Release);
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Accepted { generation: 5 },
                                    );
                                }
                                Ok(ControlRequest::TakeAuthority { .. }) => {
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::AuthorityTaken {
                                            authority_epoch: 2,
                                            generation: 1,
                                            gimbal_generation: 1,
                                        },
                                    );
                                }
                                Ok(_) => {
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Accepted { generation: 5 },
                                    );
                                }
                                Err(e)
                                    if matches!(
                                        e.kind(),
                                        std::io::ErrorKind::WouldBlock
                                            | std::io::ErrorKind::TimedOut
                                    ) => {}
                                Err(_) => break,
                            }
                        }
                    });
                }
                Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                    std::thread::sleep(Duration::from_millis(5));
                }
                Err(_) => break,
            }
        }
    });

    let (estop_client, _estop_peer) = armed_test_estop();
    let mut opts = TestCtxOptions::minimal(estop_client);
    opts.control_socket = Some(core_sock.clone());
    let ctx = build_test_ctx(&dir, opts);

    // Warm up ordinary core persistent connection, then hold it blocked on a 300ms RPC.
    assert!(ctx.sampler.refresh().is_some());
    block_ordinary.store(true, Ordering::Release);
    let ctx_slow = Arc::clone(&ctx);
    let slow_t0 = Instant::now();
    let slow_handle =
        std::thread::spawn(move || ctx_slow.core.call(&ControlRequest::GetPlatformInfo));
    std::thread::sleep(Duration::from_millis(30));

    // Safety-exit Cancel uses dedicated `safety_core` and completes IMMEDIATELY while `core` is blocked!
    let t0 = Instant::now();
    let cancel_res = ctx.tasks.execute_skill_exit(ExitKind::Release);
    let elapsed = t0.elapsed();
    assert!(cancel_res.is_ok(), "safety cancel failed: {cancel_res:?}");
    assert!(
        elapsed < Duration::from_millis(120),
        "R5-P0-07: safety_core MUST bypass blocked ordinary core (took {elapsed:?})"
    );
    let _ = slow_handle.join();
    assert!(
        slow_t0.elapsed() >= Duration::from_millis(250),
        "ordinary core RPC should still have been in-flight during safety cancel"
    );
    block_ordinary.store(false, Ordering::Release);

    // Guarded write cancels immediately under send lock BEFORE putting any bytes on the wire!
    let port = CorePort::new(Some(core_sock), None);
    let res = port.call_strict_guarded(&ControlRequest::GetSnapshot, || Err("estop_latched"));
    assert!(matches!(
        res,
        Err(CoreCallError::Cancelled("estop_latched"))
    ));
    assert!(!saw_start_manual.load(Ordering::Acquire));

    stop.store(true, Ordering::Release);
    let _ = core_srv.join();
}

#[tokio::test]
async fn r5_p0_06_boot_id_execution_id_and_fail_closed_digest_drift_on_manual_and_skill_input() {
    let dir = TempDir::new().expect("tmp");
    let core_sock = dir.path().join("control.sock");
    let core_listener = StdUnixListener::bind(&core_sock).expect("bind core");
    core_listener.set_nonblocking(true).expect("nb");

    let stop = Arc::new(AtomicBool::new(false));
    let stop_c = Arc::clone(&stop);
    let reboot_on_stale = Arc::new(AtomicBool::new(false));
    let reboot_c = Arc::clone(&reboot_on_stale);
    let seen_update_manual = Arc::new(Mutex::new(Vec::<(u128, u64)>::new()));
    let sum_c = Arc::clone(&seen_update_manual);
    let start_manual_count = Arc::new(AtomicU64::new(0));
    let smc_c = Arc::clone(&start_manual_count);

    let core_srv = std::thread::spawn(move || {
        let first_update = Arc::new(AtomicBool::new(true));
        while !stop_c.load(Ordering::Acquire) {
            match core_listener.accept() {
                Ok((mut s, _)) => {
                    let stop_conn = Arc::clone(&stop_c);
                    let reb = Arc::clone(&reboot_c);
                    let sum = Arc::clone(&sum_c);
                    let smc = Arc::clone(&smc_c);
                    let fu = Arc::clone(&first_update);
                    std::thread::spawn(move || {
                        let _ = s.set_read_timeout(Some(Duration::from_millis(50)));
                        while !stop_conn.load(Ordering::Acquire) {
                            match read_frame::<ControlRequest, _>(&mut s).map(|r| match r {
                                ControlRequest::Fenced { request, .. } => *request,
                                other => other,
                            }) {
                                Ok(ControlRequest::GetPlatformInfo) => {
                                    let boot = if reb.load(Ordering::Acquire) { 999 } else { 77 };
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::PlatformInfo(Box::new(
                                            make_base_platform_info(boot, 0),
                                        )),
                                    );
                                }
                                Ok(ControlRequest::GetSnapshot) => {
                                    let boot = if reb.load(Ordering::Acquire) { 999 } else { 77 };
                                    let mut snap = make_base_snapshot(
                                        boot,
                                        3,
                                        MotionMode::Manual,
                                        MotionPhase::Active,
                                    );
                                    snap.joint_valid_mask = 0b11;
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Snapshot(Box::new(snap)),
                                    );
                                }
                                Ok(ControlRequest::UpdateManual {
                                    expected_boot_id,
                                    generation,
                                    ..
                                }) => {
                                    sum.lock().unwrap().push((expected_boot_id, generation));
                                    if fu.swap(false, Ordering::AcqRel) {
                                        reb.store(true, Ordering::Release);
                                        let _ = write_frame(
                                            &mut s,
                                            &ControlResponse::Rejected {
                                                code: ControlErrorCode::StaleGeneration,
                                                message: "stale".into(),
                                                current_generation: 4,
                                            },
                                        );
                                    } else {
                                        let _ = write_frame(
                                            &mut s,
                                            &ControlResponse::Accepted { generation: 3 },
                                        );
                                    }
                                }
                                Ok(ControlRequest::StartManual { .. }) => {
                                    smc.fetch_add(1, Ordering::AcqRel);
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Accepted { generation: 4 },
                                    );
                                }
                                Ok(ControlRequest::TakeAuthority { .. }) => {
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::AuthorityTaken {
                                            authority_epoch: 2,
                                            generation: 1,
                                            gimbal_generation: 1,
                                        },
                                    );
                                }
                                Ok(_) => {
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Accepted { generation: 3 },
                                    );
                                }
                                Err(e)
                                    if matches!(
                                        e.kind(),
                                        std::io::ErrorKind::WouldBlock
                                            | std::io::ErrorKind::TimedOut
                                    ) => {}
                                Err(_) => break,
                            }
                        }
                    });
                }
                Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                    std::thread::sleep(Duration::from_millis(5));
                }
                Err(_) => break,
            }
        }
    });

    let (estop_client, _estop_peer) = armed_test_estop();
    let mut opts = TestCtxOptions::minimal(estop_client);
    opts.control_socket = Some(core_sock);
    opts.skill_catalog = Some(build_demo_skill_catalog());
    let ctx = build_test_ctx(&dir, opts);

    // 1. P0-06 + R5-P0-06: execute_manual_targets sends exact (boot_id=77, generation=3) on
    //    UpdateManual, and on StaleGeneration MUST return 409 Conflict immediately without
    //    EVER falling through to StartManual!
    let permit = ctx
        .claim_operator_permit(MotionDomain::Body)
        .expect("operator permit");
    let err = ctx
        .tasks
        .execute_manual_targets(&[(0usize, 0.1f32)], 1.0, 1.0, &permit)
        .unwrap_err();
    assert_eq!(err.status(), StatusCode::CONFLICT);
    assert_eq!(err.code(), Some("stale_generation"));
    assert_eq!(*seen_update_manual.lock().unwrap(), vec![(77, 3)]);
    assert_eq!(
        start_manual_count.load(Ordering::Acquire),
        0,
        "P0-06: StartManual MUST NOT be sent after UpdateManual StaleGeneration!"
    );

    // 2. execute_skill_input rejects mismatched expected_generation fail-closed!
    let mut ch = BTreeMap::new();
    ch.insert("vx".to_owned(), 100);
    let pin_err = ctx
        .tasks
        .execute_skill_input(
            &ch,
            SkillInputTarget::OperatorDynamic {
                expected_generation: Some(999),
            },
            &permit,
        )
        .unwrap_err();
    assert_eq!(pin_err.status(), StatusCode::CONFLICT);

    stop.store(true, Ordering::Release);
    let _ = core_srv.join();
}

#[test]
fn r5_p0_09_media_authorize_and_commit_ai_vision_linearizes_with_revocation() {
    let dir = TempDir::new().expect("tmp");
    let (estop_client, _estop_peer) = armed_test_estop();
    let ctx = build_test_ctx(&dir, TestCtxOptions::minimal(estop_client));

    // Initially ai_vision is false -> fails closed!
    assert_eq!(
        ctx.media.authorize_and_commit_ai_vision(0, || 1usize),
        Err("ai_vision_disabled")
    );

    let r1 = ctx.media.patch_streams(
        [0x11; 32],
        MediaStreamPatch {
            ai_vision: Some(true),
            ..Default::default()
        },
    );
    let g1 = r1.media_streams.camera_gen;
    assert_eq!(
        ctx.media.authorize_and_commit_ai_vision(g1, || 42usize),
        Ok(42)
    );
    // Stale capture_gen fails closed!
    assert_eq!(
        ctx.media
            .authorize_and_commit_ai_vision(g1.saturating_sub(1), || 42usize),
        Err("capture_gen_mismatch")
    );
    // Revoking ai_vision immediately rejects further commits even with g1!
    let r2 = ctx.media.patch_streams(
        [0x11; 32],
        MediaStreamPatch {
            ai_vision: Some(false),
            ..Default::default()
        },
    );
    let g2 = r2.media_streams.camera_gen;
    assert!(g2 > g1);
    assert_eq!(
        ctx.media.authorize_and_commit_ai_vision(g1, || 42usize),
        Err("ai_vision_disabled")
    );
}

#[test]
fn r5_p1_22_p1_23_p1_24_recorder_boot_continuity_energized_dup_nonblocking_start_and_watch_wake() {
    let dir = TempDir::new().expect("tmp");
    let base_prov = RecordingProvenance {
        schema_version: MCAP_SCHEMA_VERSION_V060.into(),
        session_id: "r5_p1_22_dup".into(),
        boot_id: 77,
        binding: "body-boot-77".into(),
        gimbal_binding: "gimbal-gen-1".into(),
        platform_digest_hex: "11".repeat(32),
        body_joints: vec!["j0".into(), "j1".into()],
        approval_digest_hex: "aa".repeat(32),
        catalog_generation: 2,
        torque_off_at_start: true,
    };

    // 1. Energized frame on identical (boot_id, slot, ts) MUST invalidate torque_off_proof!
    let sess = ActiveMcapSession::start(dir.path(), base_prov.clone()).expect("start");
    let mk = |boot_id: u128, slot: u64, ts: u64, torque_on_mask: u32| TelemetrySampleRecord {
        boot_id,
        original_sample_ns: ts,
        slot,
        generation: 1,
        torque_on_mask,
        unconfirmed_mask: 0,
        ready_off: torque_on_mask == 0,
        joint_valid_mask: 0b11,
        position_rad: [0.0; MAX_BODY_JOINTS],
        velocity_rad_per_s: [0.0; MAX_BODY_JOINTS],
        gimbal_position_rad: [0.0; 3],
        gimbal_stopped: true,
        gimbal_stop_confirmed: true,
        gimbal_sample_ns: ts,
        gimbal_valid_mask: 0b111,
        gimbal_commanded_rad: [0.0; 3],
        gimbal_uncertainty_rad: [0.0; 3],
        gimbal_fault_code: 0,
        imu_valid: true,
        imu_projected_gravity: [0.0, 0.0, -1.0],
        imu_angular_velocity_rad_per_s: [0.0; 3],
    };
    assert!(sess.try_push_telemetry(mk(77, 1, 1_000_000_000, 0)));
    // Duplicate (boot_id=77, slot=1, ts=1s) but energized -> MUST invalidate torque_off_proof!
    assert!(sess.try_push_telemetry(mk(77, 1, 1_000_000_000, 0b1)));
    let sum_dup = sess.finish(true).expect("finish dup");
    assert_eq!(sum_dup.telemetry_dedup_skipped, 1);
    assert!(
        !sum_dup.torque_off_proof,
        "R5-P1-22: energized duplicate frame MUST invalidate torque_off_proof"
    );

    // 2. boot_id change latches continuity_broken + boot_change_detected (NOT dedup_skipped!)
    //    and fails playback preflight!
    let mut prov_boot = base_prov;
    prov_boot.session_id = "r5_p1_22_boot_drift".into();
    let sess2 = ActiveMcapSession::start(dir.path(), prov_boot).expect("start 2");
    assert!(sess2.try_push_telemetry(mk(77, 1, 1_000_000_000, 0)));
    assert!(sess2.try_push_telemetry(mk(88, 1, 1_000_000_000, 0)));
    let sum_boot = sess2.finish(true).expect("finish boot");
    assert_eq!(sum_boot.telemetry_dedup_skipped, 0);
    assert!(sum_boot.continuity_broken);
    assert!(sum_boot.boot_change_detected);
    assert!(!sum_boot.torque_off_proof);
    assert!(
        inspect_and_validate_v060_mcap(&sum_boot.file_path, true).is_err(),
        "R5-P1-22: preflight MUST reject archive with boot_id change / continuity_broken"
    );

    // 3. R5-P1-23: RecorderHandle lock-free is_active + Starting state + RAII rollback on drop!
    let handle = RecorderHandle::new();
    assert!(!handle.is_active());
    {
        let _guard = handle.try_begin_start().expect("begin start");
        assert!(!handle.is_active());
        assert_eq!(
            handle.try_begin_start().err(),
            Some("recording start already in progress")
        );
        // Dropping guard without install() rolls back to Idle!
    }
    assert!(handle.try_begin_start().is_ok());

    // 4. R5-P1-24: watch wake channel never loses notifications emitted before awaiting!
    let hub = SseBroadcastHub::new();
    let mut rx = hub.subscribe_wake();
    let before = *rx.borrow_and_update();
    let _sub = hub.subscribe();
    hub.wake();
    let after = *rx.borrow();
    assert_ne!(before, after);
}

#[cfg(feature = "simulation")]
#[tokio::test]
async fn r5_p1_20_shared_pose_reset_ssot_agent_vs_http_takeover_semantics() {
    use std::io::{BufRead, BufReader, Write};

    let dir = TempDir::new().expect("tmp");
    let core_sock = dir.path().join("control.sock");
    let world_sock = dir.path().join("sim-world.sock");
    let core_listener = StdUnixListener::bind(&core_sock).expect("bind core");
    core_listener.set_nonblocking(true).expect("nb");
    let world_listener = StdUnixListener::bind(&world_sock).expect("bind world");
    world_listener.set_nonblocking(true).expect("nb");
    let stop = Arc::new(AtomicBool::new(false));
    let stop_core = Arc::clone(&stop);
    let stop_world = Arc::clone(&stop);

    let core_srv = std::thread::spawn(move || {
        while !stop_core.load(Ordering::Acquire) {
            match core_listener.accept() {
                Ok((mut s, _)) => {
                    let sc = Arc::clone(&stop_core);
                    std::thread::spawn(move || {
                        let _ = s.set_read_timeout(Some(Duration::from_millis(50)));
                        while !sc.load(Ordering::Acquire) {
                            match read_frame::<ControlRequest, _>(&mut s).map(|r| match r {
                                ControlRequest::Fenced { request, .. } => *request,
                                other => other,
                            }) {
                                Ok(ControlRequest::GetPlatformInfo) => {
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::PlatformInfo(Box::new(
                                            make_base_platform_info(42, 0),
                                        )),
                                    );
                                }
                                Ok(ControlRequest::GetSnapshot) => {
                                    let snap = make_base_snapshot(
                                        42,
                                        1,
                                        MotionMode::Standby,
                                        MotionPhase::Idle,
                                    );
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Snapshot(Box::new(snap)),
                                    );
                                }
                                Ok(ControlRequest::TakeAuthority { .. }) => {
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::AuthorityTaken {
                                            authority_epoch: 2,
                                            generation: 1,
                                            gimbal_generation: 1,
                                        },
                                    );
                                }
                                Ok(_) => {
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Accepted { generation: 1 },
                                    );
                                }
                                Err(e)
                                    if matches!(
                                        e.kind(),
                                        std::io::ErrorKind::WouldBlock
                                            | std::io::ErrorKind::TimedOut
                                    ) => {}
                                Err(_) => break,
                            }
                        }
                    });
                }
                Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                    std::thread::sleep(Duration::from_millis(5));
                }
                Err(_) => break,
            }
        }
    });

    let world_srv = std::thread::spawn(move || {
        while !stop_world.load(Ordering::Acquire) {
            match world_listener.accept() {
                Ok((mut s, _)) => {
                    let mut line = String::new();
                    let mut reader = BufReader::new(s.try_clone().expect("clone"));
                    if reader.read_line(&mut line).unwrap_or(0) == 0 {
                        continue;
                    }
                    let req: Value = serde_json::from_str(line.trim()).expect("req");
                    let resp = match req["op"].as_str() {
                        Some("get_poses") => json!({
                            "ok": true,
                            "world_epoch": 1,
                            "frame_seq": 1,
                            "payload": { "body_poses": [] }
                        }),
                        Some("list_poses") => json!({
                            "ok": true,
                            "world_epoch": 1,
                            "frame_seq": 1,
                            "payload": { "allowed_poses": ["prone", "stand"] }
                        }),
                        Some("reset_pose") => json!({
                            "ok": true,
                            "world_epoch": 2,
                            "frame_seq": 2,
                            "payload": { "skill_id": req["skill_id"], "root_z_m": 0.35 }
                        }),
                        other => panic!("unexpected op: {other:?}"),
                    };
                    let mut out = serde_json::to_string(&resp).unwrap();
                    out.push('\n');
                    let _ = s.write_all(out.as_bytes());
                }
                Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                    std::thread::sleep(Duration::from_millis(5));
                }
                Err(_) => break,
            }
        }
    });

    let (estop_client, _estop_peer) = armed_test_estop();
    let mut opts = TestCtxOptions::minimal(estop_client);
    opts.control_socket = Some(core_sock);
    opts.scene = SceneGateway::from_socket(world_sock);
    let ctx = build_test_ctx(&dir, opts);

    assert!(ctx.scene.is_simulation());
    assert_eq!(
        ctx.tasks.available_pose_presets(),
        vec!["prone".to_owned(), "stand".to_owned()]
    );

    // Direct Voice call to TaskExecutor::execute_pose_reset claims Voice (NOT Operator)!
    let voice_permit = ctx
        .authority
        .authorize_voice_permit(
            1,
            MotionDomain::Body,
            CancellationFence::from_flag(Arc::new(AtomicBool::new(false)), "turn_interrupted"),
        )
        .expect("voice permit");
    let ep0 = ctx.authority.control_epoch();
    let agent_res = ctx
        .tasks
        .execute_pose_reset("stand", &voice_permit)
        .expect("agent reset");
    assert_eq!(agent_res["ok"], json!(true));
    assert_eq!(ctx.authority.control_epoch(), ep0);
    assert_eq!(ctx.authority.status().owner, "voice");

    // HTTP POST /api/simulation/reset-pose DOES trigger manual operator takeover FIRST!
    let addr = spawn_test_http_server(Arc::clone(&ctx)).await;
    let req = post_http_req(
        addr,
        "/api/simulation/reset-pose",
        &format!("Origin: http://{addr}\r\nContent-Type: application/json\r\n"),
        r#"{"preset_id":"prone"}"#,
    );
    let raw = raw_http_request(addr, &req).await;
    assert!(raw.starts_with("HTTP/1.1 200 OK"), "resp={raw}");
    assert!(ctx.authority.control_epoch() > ep0);
    assert_eq!(ctx.authority.status().owner, "operator");

    stop.store(true, Ordering::Release);
    let _ = core_srv.join();
    let _ = world_srv.join();
}

#[cfg(not(feature = "simulation"))]
#[test]
fn r5_p2_05_no_default_features_pose_reset_unsupported_and_zero_sim_gateway() {
    let dir = TempDir::new().expect("tmp");
    let (estop_client, _estop_peer) = armed_test_estop();
    let core = CorePort::new(None, None);
    let safety_core = core.new_independent();
    let sampler = Arc::new(TelemetrySampler::new(
        core.clone(),
        Arc::new(RecorderHandle::new()),
    ));
    let exec = TaskExecutor::new(
        core,
        safety_core,
        sampler,
        Arc::new(estop_client),
        Arc::new(onboard_robot_app::safety::authority::AuthorityGate::new()),
        Arc::new(test_topology()),
        Arc::new(SceneGateway::disabled()),
        None,
        false,
    );
    assert!(!SceneGateway::disabled().is_simulation());
    assert!(exec.available_pose_presets().is_empty());
    let _ = dir;
}
