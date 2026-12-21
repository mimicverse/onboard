// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Targeted Wave C1 regression tests covering:
//! - Cross-repo: `ARCH-X-01`, `ARCH-X-02`, `ARCH-X-03`, `ARCH-X-07`, `ARCH-X-09`
//! - OB-Core: `ARCH-OBC-01`..`ARCH-OBC-14` (media policy covered in `media_policy_tests.rs`).

#[path = "common/mod.rs"]
mod skill_fixture;

use std::{
    collections::{BTreeMap, BTreeSet},
    os::unix::net::UnixListener as StdUnixListener,
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, AtomicUsize, Ordering},
    },
    time::Duration,
};

use onboard_hardware_sdk::{
    clock::monotonic_ns,
    hal_rt::{
        DeviceGuardSnapshot, DeviceState, GimbalRunState, HalRtChannel, HalRtFrame,
        MAX_BODY_JOINTS, MAX_GIMBAL_AXES,
    },
    release::{ActiveRelease, persist_active_release},
    transport::SeqPacketStream,
};
use onboard_robot_control_sdk::{
    ControlErrorCode, ControlRequest, ControlResponse, MotionMode, MotionPhase, MotionSnapshot,
    PlatformInfo, TerminationReason, read_frame, write_frame,
};
use serde_json::json;
use tempfile::TempDir;

use onboard_robot_app::{
    agent::{AgentSessionHub, common::build_live_state_json},
    bootstrap::{AppContext, AppContextConfig},
    ingress::snapshot::build_sse_snapshot_json,
    motion::{
        TelemetrySampler, project_body_state_with_period, project_domain_facts,
        project_live_state_summary_with_period, stale_threshold_ns_for_period,
    },
    ports::{CorePort, RobotTopology},
    recording::{
        ActiveMcapSession, MCAP_SCHEMA_VERSION_V060, RecorderHandle, RecordingProvenance,
        TRACK_BODY_TELEMETRY,
    },
    safety::{
        authority::{AuthorityGate, CancellationFence, MotionDomain, PermitSource},
        estop::{DirectEStopClient, MotionGate},
        stop_outcome::{StopOutcome, StopOutcomeKind, apply_stop_outcome_versioned},
    },
    simulation::SceneGateway,
    tasks::{ExitKind, SkillInputTarget},
    voice::{CancelSignal, VoiceSessionConfig, VoiceSessionState},
};

fn base_release() -> ActiveRelease {
    ActiveRelease {
        revision: 1,
        platform_digest: [0x11; 32],
        catalog_digest: [0x22; 32],
        approval_digest: [0xAA; 32],
        catalog_generation: 7,
    }
}

fn base_snapshot(boot_id: u128, hal_boot_id: u128, slot: u64, generation: u64) -> MotionSnapshot {
    let now = monotonic_ns();
    MotionSnapshot {
        boot_id,
        hal_boot_id,
        connection_epoch: 1,
        authority_epoch: 1,
        slot,
        generation,
        gimbal_generation: 1,
        mode: MotionMode::Standby,
        phase: MotionPhase::Idle,
        termination_reason: TerminationReason::None,
        active_policy_id: None,
        sampled_at_ns: now,
        safety: DeviceGuardSnapshot {
            estop_latched: false,
            estop_epoch: 1,
            fault_mask: 0,
            unconfirmed_mask: 0,
            clear_ack_seq: 1,
            clear_reject_code: 0,
            valid_until_ns: now.saturating_add(5_000_000_000),
            last_estop_trip_id: 0,
            output_inhibited: false,
            boot_inhibited: false,
        },
        reflex_armed: false,
        reflex_active: false,
        reflex_trigger_seq: 0,
        joint_position_rad: [0.25; MAX_BODY_JOINTS],
        joint_velocity_rad_per_s: [0.0; MAX_BODY_JOINTS],
        joint_raw_position_word: [0; MAX_BODY_JOINTS],
        joint_valid_mask: 0x0F,
        joint_position_invalid_mask: 0,
        joint_torque_on_mask: 0x0F,
        joint_fault_mask: 0,
        gimbal_position_rad: [0.0; MAX_GIMBAL_AXES],
        gimbal_commanded_rad: [0.0; MAX_GIMBAL_AXES],
        gimbal_uncertainty_rad: [0.0; MAX_GIMBAL_AXES],
        gimbal_valid_mask: 0x03,
        gimbal_fault_code: 0,
        gimbal_sample_ns: now,
        gimbal_run_state: GimbalRunState::Stopped,
        gimbal_stop_confirmed: true,
        gimbal_calibrated_mask: 0x03,
        imu_valid: true,
        imu_projected_gravity: [0.0, 0.0, -1.0],
        imu_angular_velocity_rad_per_s: [0.0; 3],
        imu_orientation_wxyz: None,
        pressure: None,
        touch: None,
        rt_timing: None,
        body_electrical: None,
        joint_bus_voltage_mv: Vec::new(),
        joint_temperature_c: Vec::new(),
        joint_current_ma: Vec::new(),
        ready_off: true,
    }
}

fn base_platform_info(boot_id: u128) -> PlatformInfo {
    PlatformInfo {
        boot_id,
        hal_boot_id: 66,
        active_release: base_release(),
        hal_capabilities: 0,
        topology_sha256: [0; 32],
        calibration_sha256: [0; 32],
        resolved_limits_sha256: [0; 32],
        control_period_ns: 20_000_000,
        body_joints: Vec::new(),
        policies: Vec::new(),
    }
}

fn build_ctx(
    dir: &TempDir,
    core_sock: Option<std::path::PathBuf>,
    scene: SceneGateway,
    catalog: Option<onboard_skill_sdk::RuntimeSkillCatalog>,
) -> (Arc<AppContext>, SeqPacketStream) {
    let (app_hal, peer_hal) = SeqPacketStream::pair().expect("pair");
    let estop = DirectEStopClient::from_stream(app_hal).expect("estop");
    let rel_path = dir.path().join("active_release.json");
    persist_active_release(&rel_path, &base_release()).expect("persist release");
    let mut topo = RobotTopology::untrusted_empty();
    topo.trusted = true;
    topo.control_hz = 50;
    topo.body_joint_names = vec!["j0".into(), "j1".into(), "j2".into(), "j3".into()];
    let ctx = AppContext::build(AppContextConfig {
        instance_id: "wave-c1-test".into(),
        estop,
        control_socket: core_sock,
        expected_core_uid: None,
        media_socket: None,
        expected_media_uid: None,
        relay_socket: None,
        active_release_path: Some(rel_path),
        skill_catalog: catalog,
        topology: topo,
        robot_preview: None,
        recordings_dir: dir.path().join("recs"),
        voice_config: VoiceSessionConfig::default(),
        scene,
        read_only: false,
    });
    (ctx, peer_hal)
}

#[test]
fn arch_obc_14_stale_threshold_and_cross_surface_freshness_consistency() {
    // Migrated from motion/projection.rs: stale threshold scales strictly as max(3 * period, 60 ms).
    assert_eq!(stale_threshold_ns_for_period(5_000_000), 60_000_000);
    assert_eq!(stale_threshold_ns_for_period(20_000_000), 60_000_000);
    assert_eq!(stale_threshold_ns_for_period(100_000_000), 300_000_000);

    let dir = TempDir::new().expect("tmp");
    let (ctx, _peer) = build_ctx(&dir, None, SceneGateway::disabled(), None);

    // 1. Core disconnected: SSE, Agent, and Voice MUST all agree motion_allowed == false!
    let agent_deps = ctx.agent_server_deps();
    let sse_off = build_sse_snapshot_json(&ctx);
    let agent_off = build_live_state_json(&agent_deps, None);
    let voice_off = project_live_state_summary_with_period(
        ctx.topology.as_ref(),
        Some(20_000_000),
        None,
        ctx.estop.is_latched_locally(),
        ctx.estop.motion_gate(),
        monotonic_ns(),
    );
    assert_eq!(sse_off["safety"]["motion_allowed"], json!(false));
    assert_eq!(agent_off["safety_gate"]["ready"], json!(false));
    assert_eq!(agent_off["safety_gate"]["motion_allowed"], json!(false));
    assert_eq!(voice_off["safety"]["motion_allowed"], json!(false));
    assert_eq!(sse_off["safety"]["body_fresh"], json!(false));
    assert_eq!(agent_off["safety_gate"]["body_fresh"], json!(false));

    // 2. Stale body + stale gimbal telemetry: SSE, Agent, and Voice hide stale validity & stop_confirmed.
    let mut stale_snap = base_snapshot(10, 20, 5, 1);
    stale_snap.sampled_at_ns = stale_snap.sampled_at_ns.saturating_sub(5_000_000_000);
    stale_snap.gimbal_sample_ns = stale_snap.gimbal_sample_ns.saturating_sub(5_000_000_000);
    stale_snap.gimbal_stop_confirmed = true;
    ctx.sampler.ingest_snapshot(&stale_snap);

    let facts = project_domain_facts(
        Some(&stale_snap),
        20_000_000,
        monotonic_ns(),
        false,
        MotionGate::Ready,
    );
    assert!(facts.body_stale && facts.gimbal_stale);
    assert!(!facts.safety.motion_allowed);
    assert_eq!(facts.safety.inhibit_reason, "telemetry_stale");
    assert!(!facts.trusted_gimbal_stop_confirmed);

    let sse_stale = build_sse_snapshot_json(&ctx);
    let agent_stale = build_live_state_json(&agent_deps, Some(&stale_snap));
    let voice_stale = project_body_state_with_period(
        ctx.topology.as_ref(),
        Some(20_000_000),
        Some(&stale_snap),
        None,
        false,
        MotionGate::Ready,
        monotonic_ns(),
    );
    assert_eq!(sse_stale["safety"]["motion_allowed"], json!(false));
    assert_eq!(agent_stale["safety_gate"]["ready"], json!(false));
    assert_eq!(voice_stale["safety"]["motion_allowed"], json!(false));
    assert_eq!(sse_stale["joints"][0]["valid"], json!(false));
    assert!(sse_stale["joints"][0]["position_rad"].is_null());
    assert_eq!(agent_stale["joints"][0]["valid"], json!(false));
    assert!(agent_stale["joints"][0]["position_rad"].is_null());
    assert_eq!(sse_stale["gimbal"]["stop_confirmed"], json!(false));
    assert_eq!(agent_stale["gimbal"]["stop_confirmed"], json!(false));
}

#[test]
fn arch_x_01_operator_targeted_exit_uses_atomic_take_authority_and_exit() {
    let dir = TempDir::new().expect("tmp");
    let core_sock = dir.path().join("control.sock");
    let listener = StdUnixListener::bind(&core_sock).expect("bind");
    listener.set_nonblocking(true).expect("nb");
    let stop_srv = Arc::new(AtomicBool::new(false));
    let stop_c = Arc::clone(&stop_srv);
    let seen_reqs = Arc::new(Mutex::new(Vec::<String>::new()));
    let seen_c = Arc::clone(&seen_reqs);
    let reject_next = Arc::new(AtomicBool::new(false));
    let rej_c = Arc::clone(&reject_next);

    let srv = std::thread::spawn(move || {
        while !stop_c.load(Ordering::Acquire) {
            match listener.accept() {
                Ok((mut s, _)) => {
                    let _ = s.set_read_timeout(Some(Duration::from_millis(200)));
                    let seen = Arc::clone(&seen_c);
                    let rej = Arc::clone(&rej_c);
                    let stop_inner = Arc::clone(&stop_c);
                    std::thread::spawn(move || {
                        while !stop_inner.load(Ordering::Acquire) {
                            match read_frame::<ControlRequest, _>(&mut s) {
                                Ok(ControlRequest::GetPlatformInfo) => {
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::PlatformInfo(Box::new(
                                            base_platform_info(77),
                                        )),
                                    );
                                }
                                Ok(ControlRequest::GetSnapshot) => {
                                    let mut snap = base_snapshot(77, 88, 10, 7);
                                    snap.mode = MotionMode::Policy;
                                    snap.phase = MotionPhase::Active;
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Snapshot(Box::new(snap)),
                                    );
                                }
                                Ok(ControlRequest::TakeAuthority { .. }) => {
                                    seen.lock().unwrap().push("TakeAuthority".into());
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::AuthorityTaken {
                                            authority_epoch: 2,
                                            generation: 8,
                                            gimbal_generation: 2,
                                        },
                                    );
                                }
                                Ok(ControlRequest::TakeAuthorityAndExit {
                                    expected_boot_id,
                                    action,
                                    expected_generation,
                                }) => {
                                    seen.lock().unwrap().push(format!(
                                        "TakeAuthorityAndExit:{expected_boot_id}:{action:?}:{expected_generation:?}"
                                    ));
                                    let resp = if rej.swap(false, Ordering::AcqRel) {
                                        ControlResponse::Rejected {
                                            code: ControlErrorCode::StaleGeneration,
                                            message: "gen mismatch".into(),
                                            current_generation: 9,
                                        }
                                    } else {
                                        ControlResponse::AuthorityTaken {
                                            authority_epoch: 3,
                                            generation: 8,
                                            gimbal_generation: 2,
                                        }
                                    };
                                    let _ = write_frame(&mut s, &resp);
                                }
                                Ok(other) => {
                                    seen.lock().unwrap().push(format!("Other:{other:?}"));
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Accepted { generation: 7 },
                                    );
                                }
                                Err(_) => break,
                            }
                        }
                    });
                }
                Err(_) => std::thread::sleep(Duration::from_millis(5)),
            }
        }
    });

    let (ctx, _peer) = build_ctx(&dir, Some(core_sock), SceneGateway::disabled(), None);
    let _ = ctx.sampler.refresh();
    let (_sid, _sse_rx) = ctx
        .agent_hub
        .attach_agent_host("rev", false, 0, 0, "b1", "inst");
    let ctrl_ep = ctx.authority.control_epoch();
    let _agent_permit = ctx
        .authority
        .authorize_agent_permit(ctrl_ep, MotionDomain::Body, "exec-1".into())
        .expect("agent permit");

    // Targeted Stop(7) during Agent control sends ONE atomic TakeAuthorityAndExit!
    let tx = ctx
        .tasks
        .execute_operator_body_exit(ExitKind::Stop, Some(7));
    assert_eq!(
        tx.raw_response,
        Some(ControlResponse::Accepted { generation: 8 })
    );
    assert_eq!(ctx.authority.status().owner, "operator");
    assert_eq!(ctx.authority.authority_epoch(), 3);
    assert!(ctx.authority.control_epoch() > ctrl_ep);

    // Release back to Agent and verify rejection is preserved honestly without committing Operator!
    ctx.authority.release_operator();
    reject_next.store(true, Ordering::Release);
    let rej_tx = ctx
        .tasks
        .execute_operator_body_exit(ExitKind::Release, Some(7));
    assert!(matches!(
        rej_tx.raw_response,
        Some(ControlResponse::Rejected {
            code: ControlErrorCode::StaleGeneration,
            ..
        })
    ));
    assert_eq!(ctx.authority.status().owner, "operator_takeover_pending");

    let recorded = seen_reqs.lock().unwrap().clone();
    assert!(
        !recorded.iter().any(|s| s == "TakeAuthority"),
        "MUST NOT split into separate TakeAuthority + Stop: {recorded:?}"
    );
    assert!(recorded.contains(&"TakeAuthorityAndExit:77:Stop:Some(7)".to_owned()));
    assert!(recorded.contains(&"TakeAuthorityAndExit:77:Release:Some(7)".to_owned()));

    stop_srv.store(true, Ordering::Release);
    let _ = srv.join();
}

#[test]
fn arch_x_02_hal_spontaneous_estop_revokes_automated_authority_and_fences_sessions() {
    let authority = Arc::new(AuthorityGate::new());
    let hub = AgentSessionHub::new(Arc::clone(&authority));
    let sampler = TelemetrySampler::with_release_and_authority(
        CorePort::new(None, None),
        Arc::new(RecorderHandle::new()),
        None,
        Some(Arc::clone(&authority)),
    );

    let (_sid, mut sse_rx) = hub.attach_agent_host("rev-1", false, 0, 0, "b", "inst");
    let _connected = sse_rx.try_recv().expect("connected event");
    let baseline = base_snapshot(100, 500, 1, 2);
    sampler.ingest_snapshot(&baseline);

    let ep_before = authority.control_epoch();
    let agent_permit = authority
        .authorize_agent_permit(ep_before, MotionDomain::Body, "exec-1".into())
        .expect("agent permit");
    let launch_ep = authority.capture_body_launch_epoch();

    // Spontaneous HAL E-Stop edge observed only via Core snapshot (not initiated by robot-app!).
    let mut tripped = base_snapshot(100, 500, 2, 2);
    tripped.safety.estop_latched = true;
    tripped.safety.estop_epoch = 2;
    sampler.ingest_snapshot(&tripped);

    assert!(authority.control_epoch() > ep_before);
    assert_eq!(authority.status().owner, "idle");
    assert!(
        authority.capture_body_launch_epoch() > launch_ep,
        "body_launch_epoch must advance on spontaneous HAL E-Stop"
    );
    assert!(
        authority
            .try_commit_body_launch(launch_ep, &agent_permit)
            .is_err(),
        "in-flight body launch captured before spontaneous HAL E-Stop must fail CAS"
    );
    assert!(
        authority.verify_permit(&agent_permit).is_err(),
        "pre-E-Stop Agent permit must be revoked"
    );
    let ev = sse_rx.try_recv().expect("control_epoch_changed SSE event");
    let ev_str = std::str::from_utf8(&ev).unwrap();
    assert!(ev_str.contains("control_epoch_changed") && ev_str.contains("hal_estop"));

    // Even after E-Stop clears, the pre-E-Stop Agent permit stays revoked!
    let mut cleared = base_snapshot(100, 500, 3, 2);
    cleared.safety.estop_latched = false;
    cleared.safety.estop_epoch = 2;
    cleared.safety.clear_ack_seq = 2;
    sampler.ingest_snapshot(&cleared);
    assert!(authority.verify_permit(&agent_permit).is_err());
}

#[tokio::test]
async fn arch_x_03_reconcilable_clear_estop_transaction_invariants() {
    let (app_hal, peer_hal) = SeqPacketStream::pair().expect("pair");
    let estop = DirectEStopClient::from_stream(app_hal).expect("estop");
    let peer_t = std::thread::spawn(move || {
        let mut chan = HalRtChannel::new(peer_hal);
        if let Ok(HalRtFrame::EmergencyTrip(trip)) = chan.recv_frame() {
            let mut st = DeviceState::default();
            st.epoch.hal_boot_id = 500;
            st.epoch.connection_epoch = 1;
            st.safety.estop_latched = true;
            st.safety.estop_epoch = 4;
            st.safety.last_estop_trip_id = trip.trip_id;
            st.safety.unconfirmed_mask = 0;
            st.body.torque_on_mask = 0;
            st.gimbal.run_state = GimbalRunState::Stopped;
            st.gimbal.stop_confirmed = true;
            let _ = chan.send_frame(&HalRtFrame::DeviceState(st));
        }
        chan
    });
    let trip = estop.begin_trip_async(1);
    let outcome = trip.wait().await;
    assert!(outcome.hal_confirmed, "HAL emergency trip must confirm");
    let _keep_peer_alive = peer_t.join().expect("peer join");
    assert!(estop.is_latched_locally());

    // Attempt 1 records clear baseline (hal_boot_id=500, estop_epoch=4, ack_baseline=10) then loses reply.
    {
        let g1 = estop.begin_clear().expect("begin clear 1");
        g1.record_clear_attempt(500, 4, 10);
        // Dropped without complete_cleared() -> simulates timeout/EOF after HAL actually cleared!
    }
    assert!(
        estop.is_latched_locally(),
        "MUST NOT auto-clear without explicit retry"
    );

    let mut fresh = base_snapshot(100, 500, 5, 1);
    fresh.safety.estop_latched = false;
    fresh.safety.estop_epoch = 4;
    fresh.safety.clear_ack_seq = 11;

    // Wrong hal_boot_id MUST fail closed!
    let mut bad_boot = fresh.clone();
    bad_boot.hal_boot_id = 501;
    let g_bad1 = estop.begin_clear().expect("begin clear");
    assert_eq!(
        g_bad1.try_reconcile_cleared(&bad_boot, 4),
        Err("estop_clear_hal_boot_mismatch")
    );
    assert!(estop.is_latched_locally());

    // Stale clear_ack_seq (<= ack_baseline 10) MUST fail closed!
    let mut bad_ack = fresh.clone();
    bad_ack.safety.clear_ack_seq = 10;
    let g_bad2 = estop.begin_clear().expect("begin clear");
    assert_eq!(
        g_bad2.try_reconcile_cleared(&bad_ack, 4),
        Err("estop_clear_uncorrelated")
    );
    assert!(estop.is_latched_locally());

    // Explicit retry with matching fresh snapshot reconciles cleanly and unlatches!
    let g_ok = estop.begin_clear().expect("begin clear retry");
    g_ok.record_clear_attempt(500, 4, 11); // Must preserve original ack_baseline=10!
    assert_eq!(g_ok.try_reconcile_cleared(&fresh, 4), Ok(()));
    assert!(!estop.is_latched_locally());
}

#[test]
fn arch_obc_01_02_03_unified_voice_authority_permits_and_versioned_freeze_recovery() {
    let dir = TempDir::new().expect("tmp");
    let core_sock = dir.path().join("control.sock");
    let listener = StdUnixListener::bind(&core_sock).expect("bind");
    listener.set_nonblocking(true).expect("nb");
    let stop_srv = Arc::new(AtomicBool::new(false));
    let stop_c = Arc::clone(&stop_srv);
    let stop_exps = Arc::new(Mutex::new(Vec::<Option<u64>>::new()));
    let exps_c = Arc::clone(&stop_exps);

    let srv = std::thread::spawn(move || {
        while !stop_c.load(Ordering::Acquire) {
            match listener.accept() {
                Ok((mut s, _)) => {
                    let _ = s.set_read_timeout(Some(Duration::from_millis(200)));
                    let exps = Arc::clone(&exps_c);
                    let stop_inner = Arc::clone(&stop_c);
                    std::thread::spawn(move || {
                        while !stop_inner.load(Ordering::Acquire) {
                            match read_frame::<ControlRequest, _>(&mut s) {
                                Ok(ControlRequest::GetSnapshot) => {
                                    // Core is already torque-off Idle at generation 9!
                                    let mut snap = base_snapshot(33, 44, 12, 9);
                                    snap.joint_torque_on_mask = 0;
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Snapshot(Box::new(snap)),
                                    );
                                }
                                Ok(ControlRequest::Fenced { request, .. }) => match *request {
                                    ControlRequest::Stop {
                                        expected_generation,
                                    } => {
                                        exps.lock().unwrap().push(expected_generation);
                                        let _ = write_frame(
                                            &mut s,
                                            &ControlResponse::Accepted { generation: 9 },
                                        );
                                    }
                                    _ => {
                                        let _ = write_frame(
                                            &mut s,
                                            &ControlResponse::Accepted { generation: 9 },
                                        );
                                    }
                                },
                                Ok(ControlRequest::Stop {
                                    expected_generation,
                                }) => {
                                    exps.lock().unwrap().push(expected_generation);
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Accepted { generation: 9 },
                                    );
                                }
                                Ok(_) => {
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Accepted { generation: 9 },
                                    );
                                }
                                Err(_) => break,
                            }
                        }
                    });
                }
                Err(_) => std::thread::sleep(Duration::from_millis(5)),
            }
        }
    });

    let (ctx, _peer) = build_ctx(&dir, Some(core_sock), SceneGateway::disabled(), None);
    let _ = ctx.sampler.refresh();

    // 1. ARCH-OBC-01: Standalone Voice registers ControlOwner::Voice & forces Core TakeAuthority!
    let voice_fence = CancellationFence::from_flag(Arc::new(AtomicBool::new(false)), "interrupted");
    let voice_permit = ctx
        .authority
        .authorize_voice_permit(42, MotionDomain::Body, voice_fence)
        .expect("voice permit");
    assert_eq!(ctx.authority.status().owner, "voice");

    let took_core = Arc::new(AtomicUsize::new(0));
    let tc = Arc::clone(&took_core);
    let op_permit = ctx
        .authority
        .claim_operator_permit(MotionDomain::Body, move || {
            tc.fetch_add(1, Ordering::AcqRel);
            Ok(2)
        })
        .expect("operator takeover");
    assert_eq!(
        took_core.load(Ordering::Acquire),
        1,
        "claim_operator while Voice owns robot MUST invoke Core TakeAuthority fence"
    );
    assert!(ctx.authority.verify_permit(&voice_permit).is_err());

    // 2. ARCH-OBC-02: release_operator immediately invalidates issued HTTP operator permit!
    ctx.authority.release_operator();
    assert_eq!(
        ctx.authority.verify_permit(&op_permit),
        Err("operator_authority_released")
    );
    assert_eq!(op_permit.source, PermitSource::Operator);

    // 3. ARCH-OBC-03: Versioned freeze prevents stale stop confirmation from clearing newer freeze.
    ctx.authority.mark_domain_unknown(MotionDomain::Body);
    let stale_tok = ctx
        .authority
        .capture_domain_freeze_token(MotionDomain::Body);
    // Simulate newer indeterminate write bumping freeze version:
    ctx.authority.mark_domain_unknown(MotionDomain::Body);
    let confirmed = StopOutcome {
        kind: StopOutcomeKind::ConfirmedStopped,
        generation: Some(9),
    };
    assert!(
        !apply_stop_outcome_versioned(&ctx.authority, stale_tok, confirmed, Some(33)),
        "stale freeze token MUST NOT clear a newer unknown body freeze"
    );
    assert!(ctx.authority.is_domain_frozen(MotionDomain::Body));

    // 4. ARCH-OBC-03: Frozen Body while Core is Idle recovers cleanly without synthesizing stale expected_generation!
    let tx = ctx
        .tasks
        .execute_body_stop_transaction(ExitKind::Stop, None, Some(2), true);
    assert!(tx.outcome.is_confirmed_stopped());
    assert!(tx.unfreeze_committed);
    assert!(!ctx.authority.is_domain_frozen(MotionDomain::Body));
    assert_eq!(
        *stop_exps.lock().unwrap(),
        vec![None],
        "untargeted recovery stop MUST NOT synthesize expected_generation"
    );

    stop_srv.store(true, Ordering::Release);
    let _ = srv.join();
}

#[test]
fn arch_obc_05_ordered_snapshot_commit_rejects_retired_boot_and_older_slot() {
    let authority = Arc::new(AuthorityGate::new());
    let sampler = TelemetrySampler::with_release_and_authority(
        CorePort::new(None, None),
        Arc::new(RecorderHandle::new()),
        None,
        Some(Arc::clone(&authority)),
    );

    let mut boot_a = base_snapshot(101, 200, 10, 2);
    boot_a.authority_epoch = 2;
    sampler.ingest_snapshot(&boot_a);
    assert_eq!(sampler.cached().unwrap().boot_id, 101);
    assert_eq!(authority.authority_epoch(), 2);

    // Core restarts into Boot B with slot=1, authority_epoch=1.
    let mut boot_b_1 = base_snapshot(102, 200, 1, 1);
    boot_b_1.authority_epoch = 1;
    sampler.ingest_snapshot(&boot_b_1);
    assert_eq!(sampler.cached().unwrap().boot_id, 102);
    assert_eq!(authority.authority_epoch(), 1);

    // Delayed ordinary-Core snapshot from retired Boot A (higher slot & epoch) MUST be rejected!
    let mut delayed_a = base_snapshot(101, 200, 99, 5);
    delayed_a.authority_epoch = 5;
    sampler.ingest_snapshot(&delayed_a);
    assert_eq!(sampler.cached().unwrap().boot_id, 102);
    assert_eq!(authority.authority_epoch(), 1);

    // On Boot B, advance to slot 5 then reject stale slot 3.
    let mut boot_b_5 = base_snapshot(102, 200, 5, 1);
    boot_b_5.authority_epoch = 1;
    sampler.ingest_snapshot(&boot_b_5);
    assert_eq!(sampler.cached().unwrap().slot, 5);

    let mut boot_b_3 = base_snapshot(102, 200, 3, 1);
    boot_b_3.authority_epoch = 1;
    sampler.ingest_snapshot(&boot_b_3);
    assert_eq!(sampler.cached().unwrap().slot, 5);
}

#[test]
fn arch_obc_06_unified_voice_response_handle_cancels_queued_work_and_prevents_revival() {
    let cancel = CancelSignal::new();
    let mut st = VoiceSessionState::new(1);

    // Tagged-only playback & transcript gating (migrated from voice/state.rs) + unified lifecycle:
    assert!(!st.allow_tagged_pcm("r1", true));
    assert!(st.filter_transcript_event(Some("r1")).is_none());

    let (rid, ep1) = st
        .on_response_created(Some("r1"), cancel.epoch())
        .expect("create r1");
    assert_eq!(rid, "r1");
    assert_eq!(ep1, 1);
    assert!(st.allow_tagged_pcm("r1", true));
    assert_eq!(
        st.filter_transcript_event(Some("r1")),
        Some(("r1".into(), 1))
    );

    // Worker holds live Arc<ResponseHandle> & CancellationFence while job sits in queue.
    let handle = st.response_handle("r1").expect("handle");
    let fence = handle.cancellation_fence(&cancel);
    assert!(handle.verify_executable(&cancel).is_ok());
    assert!(fence.check().is_ok());

    // Non-completed response.done marks r1 cancelled synchronously WITHOUT bumping global cancel epoch!
    st.mark_cancelled("r1", &cancel);
    assert_eq!(handle.verify_executable(&cancel), Err("turn_interrupted"));
    assert_eq!(fence.check(), Err("turn_interrupted"));
    assert!(!st.is_response_bound("r1"));
    assert!(!st.allow_tagged_pcm("r1", true));

    // Terminal response ID MUST NEVER be recreated as active!
    assert_eq!(
        st.on_response_created(Some("r1"), cancel.epoch()),
        Err("cancelled_response_id")
    );
}

#[test]
fn arch_obc_07_recorder_slot_stopping_blocks_concurrent_start_and_init_fail_rolls_back() {
    let dir = TempDir::new().expect("tmp");
    let rec_dir = dir.path().join("recs");
    let handle = RecorderHandle::new();

    let prov = RecordingProvenance {
        schema_version: MCAP_SCHEMA_VERSION_V060.into(),
        session_id: "same_sid".into(),
        boot_id: 1,
        binding: "body-gen-1".into(),
        gimbal_binding: "gimbal-gen-1".into(),
        platform_digest_hex: "11".repeat(32),
        body_joints: vec!["j0".into()],
        approval_digest_hex: "aa".repeat(32),
        catalog_generation: 1,
        torque_off_at_start: true,
    };

    // Init failure (parent is a regular file) fails synchronously before RecorderSlot becomes Active.
    let bad_parent = dir.path().join("not_a_dir");
    std::fs::write(&bad_parent, b"file").expect("write file");
    let start_guard = handle.try_begin_start().expect("begin start");
    let mut tracks = BTreeSet::new();
    tracks.insert(TRACK_BODY_TELEMETRY.to_owned());
    assert!(
        ActiveMcapSession::start_with_tracks(&bad_parent, prov.clone(), tracks.clone()).is_err()
    );
    drop(start_guard);
    assert!(!handle.is_active());

    // Valid start -> Active -> begin_stop -> Stopping blocks concurrent start until finish() joins!
    let start_guard = handle.try_begin_start().expect("begin valid start");
    let sess = ActiveMcapSession::start_with_tracks(&rec_dir, prov, tracks).expect("start mcap");
    start_guard.commit(sess);
    assert!(handle.is_active());

    let stop_guard = handle.begin_stop().expect("begin stop");
    assert!(handle.is_stopping());
    assert_eq!(
        handle.try_begin_start().err(),
        Some("recording stop in progress")
    );

    let summary = stop_guard.finish(true).expect("finish stop");
    assert_eq!(summary.close_status, "clean");
    assert!(!handle.is_stopping());
    assert!(handle.try_begin_start().is_ok());
}

#[test]
fn arch_obc_08_core_active_policy_id_and_pinned_input_rejects_drift() {
    let dir = TempDir::new().expect("tmp");
    let core_sock = dir.path().join("control.sock");
    let listener = StdUnixListener::bind(&core_sock).expect("bind");
    listener.set_nonblocking(true).expect("nb");
    let stop_srv = Arc::new(AtomicBool::new(false));
    let stop_c = Arc::clone(&stop_srv);
    let inputs_sent = Arc::new(AtomicUsize::new(0));
    let in_c = Arc::clone(&inputs_sent);

    let srv = std::thread::spawn(move || {
        while !stop_c.load(Ordering::Acquire) {
            match listener.accept() {
                Ok((mut s, _)) => {
                    let _ = s.set_read_timeout(Some(Duration::from_millis(200)));
                    let inc = Arc::clone(&in_c);
                    let stop_inner = Arc::clone(&stop_c);
                    std::thread::spawn(move || {
                        while !stop_inner.load(Ordering::Acquire) {
                            match read_frame::<ControlRequest, _>(&mut s).map(|r| match r {
                                ControlRequest::Fenced { request, .. } => *request,
                                other => other,
                            }) {
                                Ok(ControlRequest::GetSnapshot) => {
                                    let mut snap = base_snapshot(10, 20, 5, 2);
                                    snap.mode = MotionMode::Policy;
                                    snap.phase = MotionPhase::Active;
                                    snap.active_policy_id = Some("quadrupedal_walk".into());
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Snapshot(Box::new(snap)),
                                    );
                                }
                                Ok(ControlRequest::UpdatePolicyInput { .. }) => {
                                    inc.fetch_add(1, Ordering::AcqRel);
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Accepted { generation: 2 },
                                    );
                                }
                                Ok(_) => {
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Accepted { generation: 2 },
                                    );
                                }
                                Err(_) => break,
                            }
                        }
                    });
                }
                Err(_) => std::thread::sleep(Duration::from_millis(5)),
            }
        }
    });

    let cat = skill_fixture::build_skill_catalog(
        &[skill_fixture::SkillFixtureSpec::qualified_walk(
            "quadrupedal_walk",
            "Quadrupedal Walk",
        )],
        7,
    );
    let (ctx, _peer) = build_ctx(&dir, Some(core_sock), SceneGateway::disabled(), Some(cat));
    let _ = ctx.sampler.refresh();
    let permit = ctx
        .claim_operator_permit(MotionDomain::Body)
        .expect("permit");

    let mut ch = BTreeMap::new();
    ch.insert("vx".into(), 100);

    // Mismatched boot_id, generation, or skill_id MUST reject pre-wire without calling Core!
    assert_eq!(
        ctx.tasks
            .execute_skill_input(
                &ch,
                SkillInputTarget::Pinned {
                    boot_id: Some(99),
                    generation: 2,
                    skill_id: Some("quadrupedal_walk".into()),
                },
                &permit,
            )
            .unwrap_err()
            .code(),
        Some("core_boot_or_topology_changed")
    );
    assert_eq!(
        ctx.tasks
            .execute_skill_input(
                &ch,
                SkillInputTarget::Pinned {
                    boot_id: Some(10),
                    generation: 1,
                    skill_id: Some("quadrupedal_walk".into()),
                },
                &permit,
            )
            .unwrap_err()
            .code(),
        Some("stale_generation")
    );
    assert_eq!(
        ctx.tasks
            .execute_skill_input(
                &ch,
                SkillInputTarget::Pinned {
                    boot_id: Some(10),
                    generation: 2,
                    skill_id: Some("bipedal_walk".into()),
                },
                &permit,
            )
            .unwrap_err()
            .code(),
        Some("skill_identity_mismatch")
    );
    assert_eq!(inputs_sent.load(Ordering::Acquire), 0);

    // Matching 3-tuple succeeds!
    assert!(matches!(
        ctx.tasks.execute_skill_input(
            &ch,
            SkillInputTarget::Pinned {
                boot_id: Some(10),
                generation: 2,
                skill_id: Some("quadrupedal_walk".into()),
            },
            &permit,
        ),
        Ok(ControlResponse::Accepted { generation: 2 })
    ));
    assert_eq!(inputs_sent.load(Ordering::Acquire), 1);

    stop_srv.store(true, Ordering::Release);
    let _ = srv.join();
}

#[cfg(feature = "simulation")]
#[test]
fn arch_x_07_arch_x_09_arch_obc_09_10_prestage_reflex_and_episode_classification() {
    use std::io::{BufRead, BufReader, Write};

    use http::StatusCode;
    use onboard_robot_app::tasks::{
        SceneFailurePolicy,
        sim_test::{EpisodePollEvent, StartedEpisodeMotion, classify_episode_snapshot},
    };
    use serde_json::Value;

    // 1. ARCH-X-09: strict reflex detection vs external preemption / Standby exit!
    let base = StartedEpisodeMotion {
        boot_id: 55,
        generation: 10,
        reflex_trigger_seq: 3,
    };
    let mut ext_gen_bump = base_snapshot(55, 66, 1, 11);
    ext_gen_bump.mode = MotionMode::Policy;
    ext_gen_bump.phase = MotionPhase::Active;
    ext_gen_bump.reflex_trigger_seq = 3;
    assert_eq!(
        classify_episode_snapshot(base, &ext_gen_bump),
        EpisodePollEvent::ExternalPreemption
    );

    let mut standby_exit = base_snapshot(55, 66, 2, 10);
    standby_exit.mode = MotionMode::Standby;
    standby_exit.phase = MotionPhase::Idle;
    standby_exit.reflex_trigger_seq = 3;
    assert_eq!(
        classify_episode_snapshot(base, &standby_exit),
        EpisodePollEvent::EndedWithoutReflex
    );

    let mut real_reflex = base_snapshot(55, 66, 3, 11);
    real_reflex.mode = MotionMode::Policy;
    real_reflex.phase = MotionPhase::Active;
    real_reflex.reflex_active = true;
    real_reflex.reflex_trigger_seq = 4;
    assert_eq!(
        classify_episode_snapshot(base, &real_reflex),
        EpisodePollEvent::ReflexTriggered(StartedEpisodeMotion {
            boot_id: 55,
            generation: 11,
            reflex_trigger_seq: 4,
        })
    );

    // 2. ARCH-X-07 & ARCH-OBC-10: SetSkillMode (with armed_reflex_skill_id) is pre-staged BEFORE StartPolicy,
    //    and scene warnings are preserved in SkillStartOutcome under WarnAndContinue!
    let dir = TempDir::new().expect("tmp");
    let core_sock = dir.path().join("control.sock");
    let world_sock = dir.path().join("world.sock");
    let core_listener = StdUnixListener::bind(&core_sock).expect("bind core");
    core_listener.set_nonblocking(true).expect("nb");
    let world_listener = StdUnixListener::bind(&world_sock).expect("bind world");
    world_listener.set_nonblocking(true).expect("nb");
    let stop_srv = Arc::new(AtomicBool::new(false));
    let timeline = Arc::new(Mutex::new(Vec::<String>::new()));
    let fail_scene = Arc::new(AtomicBool::new(false));

    let sc = Arc::clone(&stop_srv);
    let tc = Arc::clone(&timeline);
    let core_t = std::thread::spawn(move || {
        while !sc.load(Ordering::Acquire) {
            if let Ok((mut s, _)) = core_listener.accept() {
                let _ = s.set_read_timeout(Some(Duration::from_millis(200)));
                let t = Arc::clone(&tc);
                let s_in = Arc::clone(&sc);
                std::thread::spawn(move || {
                    while !s_in.load(Ordering::Acquire) {
                        match read_frame::<ControlRequest, _>(&mut s).map(|r| match r {
                            ControlRequest::Fenced { request, .. } => *request,
                            other => other,
                        }) {
                            Ok(ControlRequest::GetPlatformInfo) => {
                                let _ = write_frame(
                                    &mut s,
                                    &ControlResponse::PlatformInfo(Box::new(base_platform_info(
                                        55,
                                    ))),
                                );
                            }
                            Ok(ControlRequest::GetSnapshot) => {
                                let snap = base_snapshot(55, 66, 1, 1);
                                let _ =
                                    write_frame(&mut s, &ControlResponse::Snapshot(Box::new(snap)));
                            }
                            Ok(ControlRequest::StartPolicy { .. }) => {
                                t.lock().unwrap().push("core:StartPolicy".into());
                                let _ = write_frame(
                                    &mut s,
                                    &ControlResponse::Accepted { generation: 2 },
                                );
                            }
                            Ok(_) => {
                                let _ = write_frame(
                                    &mut s,
                                    &ControlResponse::Accepted { generation: 2 },
                                );
                            }
                            Err(_) => break,
                        }
                    }
                });
            } else {
                std::thread::sleep(Duration::from_millis(5));
            }
        }
    });

    let sw = Arc::clone(&stop_srv);
    let tw = Arc::clone(&timeline);
    let fw = Arc::clone(&fail_scene);
    let world_t = std::thread::spawn(move || {
        while !sw.load(Ordering::Acquire) {
            if let Ok((mut s, _)) = world_listener.accept() {
                let _ = s.set_nonblocking(false);
                let mut line = String::new();
                if BufReader::new(s.try_clone().unwrap())
                    .read_line(&mut line)
                    .unwrap_or(0)
                    == 0
                {
                    continue;
                }
                let req: Value = serde_json::from_str(line.trim()).unwrap();
                let resp = match req["op"].as_str() {
                    Some("get_scene") => json!({
                        "ok": true,
                        "payload": { "simulation_tests": {} }
                    }),
                    Some("set_skill_mode") => {
                        let armed = req
                            .get("armed_reflex_skill_id")
                            .and_then(Value::as_str)
                            .unwrap_or("none");
                        tw.lock()
                            .unwrap()
                            .push(format!("world:set_skill_mode:{armed}"));
                        if fw.load(Ordering::Acquire) {
                            json!({ "ok": false, "error": "scene_profile_busy" })
                        } else {
                            json!({ "ok": true })
                        }
                    }
                    _ => json!({ "ok": true }),
                };
                let mut out = serde_json::to_string(&resp).unwrap();
                out.push('\n');
                let _ = s.write_all(out.as_bytes());
            } else {
                std::thread::sleep(Duration::from_millis(5));
            }
        }
    });

    let mut reflex_spec =
        skill_fixture::SkillFixtureSpec::qualified_walk("fall_reflex", "Fall Reflex");
    reflex_spec.execution_model = onboard_skill_sdk::ExecutionModel::SafetyReflex;
    let cat = skill_fixture::build_skill_catalog(
        &[
            skill_fixture::SkillFixtureSpec::qualified_walk("quadrupedal_walk", "Walk"),
            reflex_spec,
        ],
        7,
    );
    let (ctx, _peer) = build_ctx(
        &dir,
        Some(core_sock),
        SceneGateway::from_socket(world_sock),
        Some(cat),
    );
    let permit = ctx
        .claim_operator_permit(MotionDomain::Body)
        .expect("permit");

    let mut launch = ctx
        .tasks
        .freeze_skill_start_at_ingress("quadrupedal_walk")
        .expect("freeze");
    launch.spec.arm_safety_reflex = true;
    let out = ctx
        .tasks
        .execute_frozen_skill_start(launch, &permit, SceneFailurePolicy::FailClosed, true)
        .expect("start");
    assert_eq!(out.generation, 2);
    assert!(out.scene_warning.is_none());
    let events = timeline.lock().unwrap().clone();
    assert_eq!(
        events,
        vec![
            "world:set_skill_mode:fall_reflex".to_owned(),
            "core:StartPolicy".to_owned(),
        ],
        "SetSkillMode with armed_reflex_skill_id MUST precede Core StartPolicy"
    );

    // WarnAndContinue preserves scene_warning honestly instead of swallowing it!
    fail_scene.store(true, Ordering::Release);
    let launch2 = ctx
        .tasks
        .freeze_skill_start_at_ingress("quadrupedal_walk")
        .expect("freeze 2");
    let out2 = ctx
        .tasks
        .execute_frozen_skill_start(launch2, &permit, SceneFailurePolicy::WarnAndContinue, true)
        .expect("start with scene warning");
    assert_eq!(out2.scene_warning.as_deref(), Some("scene_profile_busy"));
    assert_eq!(out2.to_json()["scene_warning"], json!("scene_profile_busy"));

    // FailClosed rejects BEFORE Core StartPolicy when scene fails!
    let before_count = timeline.lock().unwrap().len();
    let launch3 = ctx
        .tasks
        .freeze_skill_start_at_ingress("quadrupedal_walk")
        .expect("freeze 3");
    let err3 = ctx
        .tasks
        .execute_frozen_skill_start(launch3, &permit, SceneFailurePolicy::FailClosed, true)
        .unwrap_err();
    assert_eq!(
        err3,
        onboard_robot_app::tasks::TaskError::Status(
            StatusCode::CONFLICT,
            "scene_profile_busy".into()
        )
    );
    let after_events = &timeline.lock().unwrap()[before_count..];
    assert!(
        !after_events.iter().any(|e| e == "core:StartPolicy"),
        "FailClosed scene error must abort BEFORE Core StartPolicy"
    );

    stop_srv.store(true, Ordering::Release);
    let _ = core_t.join();
    let _ = world_t.join();
}

#[cfg(feature = "simulation")]
#[test]
fn simulation_run_permit_survives_fall_reflex_and_revokes_on_estop_or_release() {
    let gate = Arc::new(AuthorityGate::new());
    let hub = AgentSessionHub::new(Arc::clone(&gate));
    let _ = gate.observe_core_snapshot(&base_snapshot(10, 20, 1, 1));
    // Advance agent_epoch independently via agent attach/detach so agent_epoch != lease_epoch.
    let (sid, _rx) = hub.attach_agent_host("rev-1", false, 0, 1, "b1", "i1");
    hub.detach_agent_host(sid);

    let op_permit = gate
        .claim_operator_permit(MotionDomain::Body, || Ok(1))
        .expect("operator permit");
    let cancel = Arc::new(AtomicBool::new(false));
    let sim_permit = op_permit.into_simulation_run_permit(Arc::clone(&cancel));
    assert!(
        gate.verify_permit(&sim_permit).is_ok(),
        "SimulationRun permit must succeed even when agent_epoch != lease_epoch"
    );

    // Expected fall_reflex trigger advances both reflex_trigger_seq AND Core's authority_epoch:
    // it MUST revoke automated/ordinary writes while keeping SimulationRun alive across episodes.
    let mut reflex_snap = base_snapshot(10, 20, 1, 2);
    reflex_snap.reflex_trigger_seq = 1;
    reflex_snap.authority_epoch = 2;
    let effects = gate.observe_core_snapshot(&reflex_snap);
    assert!(effects.revoked_automatic);
    assert_eq!(gate.authority_epoch(), 2);
    assert!(gate.verify_permit(&op_permit).is_err());
    assert!(
        gate.verify_permit(&sim_permit).is_ok(),
        "SimulationRun must survive fall_reflex + Core authority_epoch bump for continuous looping"
    );

    // Non-reflex external Core authority_epoch bump MUST revoke SimulationRun immediately.
    let mut external_takeover = base_snapshot(10, 20, 2, 3);
    external_takeover.reflex_trigger_seq = 1;
    external_takeover.authority_epoch = 3;
    let _ = gate.observe_core_snapshot(&external_takeover);
    assert_eq!(
        gate.verify_permit(&sim_permit),
        Err("simulation_safety_epoch_changed")
    );

    // Explicit E-Stop / release MUST also revoke SimulationRun immediately.
    let op_permit2 = gate
        .claim_operator_permit(MotionDomain::Body, || Ok(3))
        .expect("operator permit 2");
    let sim_permit2 = op_permit2.into_simulation_run_permit(Arc::clone(&cancel));
    assert!(gate.verify_permit(&sim_permit2).is_ok());
    let _ = gate.on_estop();
    assert_eq!(
        gate.verify_permit(&sim_permit2),
        Err("simulation_safety_epoch_changed")
    );
}
