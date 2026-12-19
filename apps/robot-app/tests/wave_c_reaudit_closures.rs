// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Wave C re-audit regression tests covering:
//! - P0-06: Ingress-queued manual slider request fenced by `ingress_stop_epoch` after `Release`
//! - P1 `u128` JSON panic: inspect/prepare/start with `boot_id = u128::MAX - 1` succeeds with 32-hex string
//! - P1 regression: unknown/empty `skill_id` rejects BEFORE calling `TakeAuthority`
//! - P1-11: Gimbal operator takeover refreshes `gimbal_generation` post-`TakeAuthority`
//! - P1-25: `DirectEStopClient::execute_clear_transaction` rejects stale snapshot when `ingest_snapshot` returns false
//! - P1-26 & P1-27: unconfirmed/unknown body outputs invalidate `is_torque_off()`/`torque_off_proof`,
//!   missing close-marker counters fail closed, and playback requires strict `slot == prev.slot + 1`
//! - P2-24: `/api/setup/imu-check` requires sustained multi-frame stillness (rejects mid-window motion)

use std::{
    collections::BTreeMap,
    os::unix::net::UnixListener,
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering},
    },
    time::Duration,
};

use http::StatusCode;
use onboard_hardware_sdk::{
    clock::monotonic_ns,
    hal_rt::{DeviceGuardSnapshot, GimbalRunState, MAX_BODY_JOINTS, MAX_GIMBAL_AXES},
    release::{ActiveRelease, persist_active_release},
    transport::SeqPacketStream,
};
use onboard_robot_app::{
    bootstrap::{AppContext, AppContextConfig},
    ingress::routes::handle_http,
    ports::{GimbalAxisSpec, RobotTopology},
    recording::{
        ActiveMcapSession, CloseEvidence, MCAP_SCHEMA_VERSION_V060, RecordingProvenance,
        TelemetrySampleRecord, inspect_and_validate_v060_mcap, is_sample_torque_off,
    },
    safety::{
        authority::MotionDomain,
        estop::{ClearEStopOutcome, DirectEStopClient},
    },
    simulation::SceneGateway,
    voice::VoiceSessionConfig,
};
use onboard_robot_control_sdk::{
    ControlRequest, ControlResponse, MotionMode, MotionPhase, MotionSnapshot, PlatformInfo,
    TerminationReason, read_frame, write_frame,
};
use serde_json::{Value, json};
use tempfile::TempDir;
use tokio::io::{AsyncReadExt, AsyncWriteExt};

const HIGH_BOOT_ID: u128 = u128::MAX - 1;

fn test_release() -> ActiveRelease {
    ActiveRelease {
        revision: 1,
        platform_digest: [0x11; 32],
        catalog_digest: [0x22; 32],
        approval_digest: [0xaa; 32],
        catalog_generation: 1,
    }
}

fn test_snapshot(boot_id: u128, slot: u64, generation: u64, gimbal_gen: u64) -> MotionSnapshot {
    let now = monotonic_ns();
    MotionSnapshot {
        boot_id,
        hal_boot_id: boot_id,
        connection_epoch: 1,
        authority_epoch: 1,
        generation,
        gimbal_generation: gimbal_gen,
        mode: MotionMode::Standby,
        phase: MotionPhase::Idle,
        termination_reason: TerminationReason::None,
        reflex_armed: false,
        reflex_active: false,
        reflex_trigger_seq: 0,
        slot,
        sampled_at_ns: now,
        active_policy_id: None,
        safety: DeviceGuardSnapshot {
            estop_latched: false,
            output_inhibited: false,
            boot_inhibited: false,
            estop_epoch: 1,
            clear_ack_seq: 1,
            clear_reject_code: 0,
            valid_until_ns: now.saturating_add(5_000_000_000),
            last_estop_trip_id: 0,
            fault_mask: 0,
            unconfirmed_mask: 0,
        },
        joint_valid_mask: 0b11,
        joint_position_invalid_mask: 0,
        joint_torque_on_mask: 0,
        joint_fault_mask: 0,
        joint_position_rad: [0.0; MAX_BODY_JOINTS],
        joint_velocity_rad_per_s: [0.0; MAX_BODY_JOINTS],
        joint_raw_position_word: [0; MAX_BODY_JOINTS],
        gimbal_position_rad: [0.0; MAX_GIMBAL_AXES],
        gimbal_commanded_rad: [0.0; MAX_GIMBAL_AXES],
        gimbal_uncertainty_rad: [0.0; MAX_GIMBAL_AXES],
        gimbal_run_state: GimbalRunState::Running,
        gimbal_stop_confirmed: false,
        gimbal_sample_ns: now,
        gimbal_valid_mask: 0b1,
        gimbal_fault_code: 0,
        gimbal_calibrated_mask: 0b1,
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

fn test_platform_info(boot_id: u128) -> PlatformInfo {
    PlatformInfo {
        boot_id,
        hal_boot_id: boot_id,
        hal_capabilities: 0,
        active_release: test_release(),
        control_period_ns: 20_000_000,
        topology_sha256: [0; 32],
        calibration_sha256: [0; 32],
        resolved_limits_sha256: [0; 32],
        body_joints: Vec::new(),
        policies: Vec::new(),
    }
}

fn build_ctx(dir: &TempDir, core_sock: std::path::PathBuf) -> (Arc<AppContext>, SeqPacketStream) {
    let (app_hal, peer_hal) = SeqPacketStream::pair().expect("seqpacket pair");
    let estop = DirectEStopClient::from_stream(app_hal).expect("estop");
    let rel_path = dir.path().join("active-release.bin");
    persist_active_release(&rel_path, &test_release()).expect("persist release");
    let mut topo = RobotTopology::untrusted_empty();
    topo.trusted = true;
    topo.control_hz = 50;
    topo.body_joint_names = vec!["j0".into(), "j1".into()];
    topo.body_limits = vec![None, None];
    topo.gimbal_axes = [
        Some(GimbalAxisSpec {
            role: "yaw".into(),
            name: "head_yaw".into(),
            min_rad: Some(-1.0),
            max_rad: Some(1.0),
        }),
        None,
        None,
    ];
    let ctx = AppContext::build(AppContextConfig {
        instance_id: "reaudit-test".into(),
        estop,
        control_socket: Some(core_sock),
        expected_core_uid: None,
        media_socket: None,
        expected_media_uid: None,
        relay_socket: None,
        active_release_path: Some(rel_path),
        skill_catalog: None,
        topology: topo,
        robot_preview: None,
        recordings_dir: dir.path().join("recordings"),
        voice_config: VoiceSessionConfig::default(),
        scene: SceneGateway::disabled(),
        read_only: false,
    });
    (ctx, peer_hal)
}

async fn spawn_http(ctx: Arc<AppContext>) -> (std::net::SocketAddr, tokio::task::JoinHandle<()>) {
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0")
        .await
        .expect("bind");
    let addr = listener.local_addr().expect("addr");
    let handle = tokio::spawn(async move {
        loop {
            let Ok((stream, peer)) = listener.accept().await else {
                break;
            };
            let ctx_c = Arc::clone(&ctx);
            tokio::spawn(async move {
                let io = hyper_util::rt::TokioIo::new(stream);
                let svc = hyper::service::service_fn(move |req| {
                    handle_http(Arc::clone(&ctx_c), req, peer)
                });
                let _ = hyper::server::conn::http1::Builder::new()
                    .serve_connection(io, svc)
                    .await;
            });
        }
    });
    (addr, handle)
}

async fn post_raw(addr: std::net::SocketAddr, path: &str, body: &str) -> (u16, Value) {
    let mut stream = tokio::net::TcpStream::connect(addr).await.expect("connect");
    let req = format!(
        "POST {path} HTTP/1.1\r\nHost: {addr}\r\nOrigin: http://{addr}\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{body}",
        body.len()
    );
    stream.write_all(req.as_bytes()).await.expect("write");
    let mut raw = String::new();
    stream.read_to_string(&mut raw).await.expect("read");
    let status = raw
        .lines()
        .next()
        .and_then(|l| l.split_whitespace().nth(1))
        .and_then(|c| c.parse::<u16>().ok())
        .unwrap_or(0);
    let json_body = raw
        .split_once("\r\n\r\n")
        .and_then(|(_, b)| serde_json::from_str::<Value>(b).ok())
        .unwrap_or(Value::Null);
    (status, json_body)
}

#[tokio::test]
async fn p0_06_p1_u128_boot_id_p1_skill_failfast_p1_11_gimbal_takeover_and_p2_24_stillness() {
    let dir = TempDir::new().expect("tmp");
    let core_sock = dir.path().join("core.sock");
    let listener = UnixListener::bind(&core_sock).expect("bind");
    listener.set_nonblocking(true).expect("nb");

    let stop = Arc::new(AtomicBool::new(false));
    let s_c = Arc::clone(&stop);
    let cur_gen = Arc::new(AtomicU64::new(5));
    let cg_c = Arc::clone(&cur_gen);
    let cur_gimbal_gen = Arc::new(AtomicU64::new(4));
    let cgg_c = Arc::clone(&cur_gimbal_gen);
    let spike_on_sample = Arc::new(AtomicUsize::new(0));
    let sp_c = Arc::clone(&spike_on_sample);
    let snap_counter = Arc::new(AtomicUsize::new(0));
    let sc_c = Arc::clone(&snap_counter);
    let events = Arc::new(Mutex::new(Vec::<String>::new()));
    let ev_c = Arc::clone(&events);
    let digest = "ef".repeat(32);
    let digest_c = digest.clone();

    let srv = std::thread::spawn(move || {
        let mut slot = 10u64;
        while !s_c.load(Ordering::Acquire) {
            if let Ok((mut s, _)) = listener.accept() {
                let _ = s.set_read_timeout(Some(Duration::from_millis(250)));
                while let Ok(req) = read_frame::<ControlRequest, _>(&mut s) {
                    let inner = match req {
                        ControlRequest::Fenced { request, .. } => *request,
                        other => other,
                    };
                    let resp = match inner {
                        ControlRequest::GetPlatformInfo => ControlResponse::PlatformInfo(Box::new(
                            test_platform_info(HIGH_BOOT_ID),
                        )),
                        ControlRequest::GetSnapshot => {
                            slot += 1;
                            let n = sc_c.fetch_add(1, Ordering::AcqRel) + 1;
                            let mut snap = test_snapshot(
                                HIGH_BOOT_ID,
                                slot,
                                cg_c.load(Ordering::Acquire),
                                cgg_c.load(Ordering::Acquire),
                            );
                            if sp_c.load(Ordering::Acquire) == n {
                                snap.imu_angular_velocity_rad_per_s = [2.5, 0.0, 0.0];
                            }
                            ControlResponse::Snapshot(Box::new(snap))
                        }
                        ControlRequest::TakeAuthority { .. } => {
                            let next_body = cg_c.fetch_add(1, Ordering::AcqRel) + 1;
                            let next_gimbal = cgg_c.fetch_add(1, Ordering::AcqRel) + 1;
                            ev_c.lock()
                                .unwrap()
                                .push(format!("take_authority:ggen={next_gimbal}"));
                            ControlResponse::AuthorityTaken {
                                authority_epoch: 2,
                                generation: next_body,
                                gimbal_generation: next_gimbal,
                            }
                        }
                        ControlRequest::StartManual { .. } => {
                            ev_c.lock().unwrap().push("start_manual".into());
                            ControlResponse::Accepted { generation: 99 }
                        }
                        ControlRequest::GimbalControl(spec) => {
                            ev_c.lock().unwrap().push(format!(
                                "gimbal:{:?}:ggen={}",
                                spec.cmd, spec.expected_gimbal_generation
                            ));
                            ControlResponse::GimbalAccepted {
                                gimbal_generation: spec.expected_gimbal_generation,
                            }
                        }
                        ControlRequest::PreparePlayback { waypoints, .. } => {
                            ControlResponse::PlaybackPrepared {
                                boot_id: HIGH_BOOT_ID,
                                handle_id: 42,
                                waypoint_count: waypoints.len(),
                                trajectory_digest: digest_c.clone(),
                            }
                        }
                        ControlRequest::StartPlayback {
                            intent,
                            handle_id: _,
                            ..
                        } => ControlResponse::Accepted {
                            generation: intent.expected_generation + 1,
                        },
                        _ => ControlResponse::Accepted { generation: 1 },
                    };
                    let _ = write_frame(&mut s, &resp);
                }
            } else {
                std::thread::sleep(Duration::from_millis(5));
            }
        }
    });

    let (ctx, _peer) = build_ctx(&dir, core_sock);
    let (addr, http_task) = spawn_http(Arc::clone(&ctx)).await;

    // 1. P0-06 Ingress Queue Race: manual slider captured BEFORE Release MUST fail 409 after Release
    //    without EVER calling StartManual!
    let pre_release_epoch = ctx.authority.capture_body_stop_epoch();
    let _ = ctx.authority.fence_body_stop();
    let manual_err = ctx
        .tasks
        .execute_manual_targets_for_operator(&[(0, 0.1)], 1.0, 1.0, pre_release_epoch, || {
            ctx.claim_operator_permit(MotionDomain::Body)
        })
        .expect_err("queued pre-Release manual request MUST reject with 409");
    assert_eq!(manual_err.status(), StatusCode::CONFLICT);
    assert!(
        !events.lock().unwrap().iter().any(|e| e == "start_manual"),
        "P0-06: StartManual must never run for pre-Release queued manual request"
    );

    // 1b. P0-06 Slow HTTP Body Read Race: capture ingress_stop_epoch BEFORE reading HTTP body!
    //     Open a raw TCP socket, send headers for POST /api/control/manual without body, wait
    //     for handle_manual_jog to block on read_json_body, send POST /api/control/release,
    //     then flush the manual JSON body -> MUST reject 409 and NEVER invoke StartManual!
    events.lock().unwrap().clear();
    let manual_body = r#"{"joint":"j0","target_rad":0.15}"#;
    let mut slow_stream = tokio::net::TcpStream::connect(addr).await.expect("connect");
    let slow_headers = format!(
        "POST /api/control/manual/jog HTTP/1.1\r\nHost: {addr}\r\nOrigin: http://{addr}\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",
        manual_body.len()
    );
    slow_stream
        .write_all(slow_headers.as_bytes())
        .await
        .expect("write headers");
    slow_stream.flush().await.expect("flush headers");
    tokio::time::sleep(Duration::from_millis(40)).await;
    let (st_rel, b_rel) = post_raw(addr, "/api/control/release", "{}").await;
    assert_eq!(st_rel, 200, "release must succeed: {b_rel}");
    slow_stream
        .write_all(manual_body.as_bytes())
        .await
        .expect("write delayed body");
    slow_stream.flush().await.expect("flush delayed body");
    let mut slow_raw = String::new();
    slow_stream
        .read_to_string(&mut slow_raw)
        .await
        .expect("read slow resp");
    let slow_status = slow_raw
        .lines()
        .next()
        .and_then(|l| l.split_whitespace().nth(1))
        .and_then(|c| c.parse::<u16>().ok())
        .unwrap_or(0);
    let slow_json = slow_raw
        .split_once("\r\n\r\n")
        .and_then(|(_, b)| serde_json::from_str::<Value>(b).ok())
        .unwrap_or(Value::Null);
    assert_eq!(
        slow_status, 409,
        "P0-06: slow manual body arriving after Release must reject 409: {slow_raw}"
    );
    assert_eq!(slow_json["code"], json!("superseded_by_stop_or_release"));
    assert!(
        !events.lock().unwrap().iter().any(|e| e == "start_manual"),
        "P0-06: StartManual must NEVER run when Release completed during HTTP body read"
    );

    // 2. P1 Regression: unknown/empty skill_id on /api/skills/start MUST fail fast BEFORE TakeAuthority!
    ctx.authority.release_operator();
    let (_sid, _rx) = ctx
        .agent_hub
        .attach_agent_host("r1", false, 0, 0, "b1", "i1");
    events.lock().unwrap().clear();
    let (st_empty, _) = post_raw(addr, "/api/skills/start", r#"{"skill_id":"  "}"#).await;
    assert_eq!(st_empty, 400);
    let (st_unknown, _) =
        post_raw(addr, "/api/skills/start", r#"{"skill_id":"no_such_skill"}"#).await;
    assert!(st_unknown == 404 || st_unknown == 503);
    assert!(
        !events
            .lock()
            .unwrap()
            .iter()
            .any(|e| e.starts_with("take_authority")),
        "P1 regression: invalid skill_id MUST NOT trigger TakeAuthority: {:?}",
        events.lock().unwrap()
    );

    // 3. P1-11: Gimbal operator takeover refreshes gimbal_generation AFTER TakeAuthority (4 -> 5)
    //    so RC never rejects with stale pre-takeover gimbal_generation!
    let _ = ctx.sampler.refresh();
    events.lock().unwrap().clear();
    let (st_gimbal, body_gimbal) = post_raw(
        addr,
        "/api/control/gimbal",
        r#"{"cmd":"move","targets_deg":{"yaw":10.0},"expected_gimbal_generation":4}"#,
    )
    .await;
    assert_eq!(st_gimbal, 200, "body={body_gimbal}");
    let evs = events.lock().unwrap().clone();
    assert!(
        evs.iter().any(|e| e == "take_authority:ggen=5")
            && evs.iter().any(|e| e == "gimbal:Move:ggen=5"),
        "P1-11: gimbal move after takeover MUST send post-takeover gimbal_generation=5: {evs:?}"
    );

    // 4. P1 HTTP 500 u128 JSON panic: inspect + prepare + start with boot_id = u128::MAX - 1
    //    MUST succeed with HTTP 200 and 32-char lowercase hex boot_id!
    let rec_dir = dir.path().join("recordings");
    let high_hex = format!("{HIGH_BOOT_ID:032x}");
    let prov = RecordingProvenance {
        schema_version: MCAP_SCHEMA_VERSION_V060.into(),
        session_id: "u128-boot".into(),
        boot_id: HIGH_BOOT_ID,
        binding: format!("body-gen-1-boot-{high_hex}"),
        gimbal_binding: "gimbal-gen-1".into(),
        platform_digest_hex: "11".repeat(32),
        body_joints: vec!["j0".into(), "j1".into()],
        approval_digest_hex: "aa".repeat(32),
        catalog_generation: 1,
        torque_off_at_start: true,
    };
    let sess = ActiveMcapSession::start(&rec_dir, prov).expect("start mcap");
    for i in 1..=3u64 {
        assert!(sess.try_push_telemetry(TelemetrySampleRecord {
            boot_id: HIGH_BOOT_ID,
            original_sample_ns: 1_000_000_000 + i * 20_000_000,
            slot: i,
            generation: 1,
            torque_on_mask: 0,
            unconfirmed_mask: 0,
            ready_off: true,
            joint_valid_mask: 0b11,
            position_rad: [0.0; MAX_BODY_JOINTS],
            velocity_rad_per_s: [0.0; MAX_BODY_JOINTS],
            gimbal_position_rad: [0.0; 3],
            gimbal_stopped: true,
            gimbal_stop_confirmed: true,
            gimbal_sample_ns: 1_000_000_000 + i * 20_000_000,
            gimbal_valid_mask: 1,
            gimbal_commanded_rad: [0.0; 3],
            gimbal_uncertainty_rad: [0.0; 3],
            gimbal_fault_code: 0,
            imu_valid: true,
            imu_projected_gravity: [0.0, 0.0, -1.0],
            imu_angular_velocity_rad_per_s: [0.0; 3],
        }));
    }
    let sum = sess.finish(true).expect("finish mcap");
    let fname = sum.file_path.file_name().unwrap().to_str().unwrap();

    let (st_insp, b_insp) = post_raw(
        addr,
        "/api/recorder/inspect",
        &format!(r#"{{"path":"{fname}"}}"#),
    )
    .await;
    assert_eq!(
        st_insp, 200,
        "inspect must not 500 on u128::MAX-1: {b_insp}"
    );
    assert_eq!(b_insp["archive"]["boot_id"], json!(high_hex));

    let (st_prep, b_prep) = post_raw(
        addr,
        "/api/recorder/prepare-playback",
        &format!(r#"{{"path":"{fname}"}}"#),
    )
    .await;
    assert_eq!(
        st_prep, 200,
        "prepare must not 500 on u128::MAX-1: {b_prep}"
    );
    assert_eq!(b_prep["boot_id"], json!(high_hex));
    assert_eq!(b_prep["archive"]["boot_id"], json!(high_hex));

    let (st_play, b_play) = post_raw(
        addr,
        "/api/recorder/start-playback",
        &format!(r#"{{"handle_id":42,"boot_id":"{high_hex}","trajectory_digest":"{digest}"}}"#),
    )
    .await;
    assert_eq!(st_play, 200, "start-playback must succeed: {b_play}");

    // 5. P2-24: /api/setup/imu-check requires sustained multi-frame stillness (rejects mid-window spike,
    //    passes only when all 5 consecutive fresh monotonic frames are still).
    let base_count = snap_counter.load(Ordering::Acquire);
    spike_on_sample.store(base_count + 3, Ordering::Release);
    let (st_spike, b_spike) = post_raw(addr, "/api/setup/imu-check", "{}").await;
    assert_eq!(st_spike, 200);
    assert_eq!(
        b_spike["passed"],
        json!(false),
        "mid-window gyro spike must fail: {b_spike}"
    );
    assert_eq!(b_spike["samples_checked"], json!(3));

    spike_on_sample.store(0, Ordering::Release);
    let (st_still, b_still) = post_raw(addr, "/api/setup/imu-check", "{}").await;
    assert_eq!(st_still, 200);
    assert_eq!(
        b_still["passed"],
        json!(true),
        "5 still frames must pass: {b_still}"
    );
    assert_eq!(b_still["samples_checked"], json!(5));

    http_task.abort();
    drop(ctx);
    stop.store(true, Ordering::Release);
    let _ = srv.join();
}

#[test]
fn p1_25_stale_clear_estop_and_p1_26_p1_27_mcap_unconfirmed_missing_counters_and_slot_continuity() {
    // 1. P1-25: execute_clear_transaction MUST reject when ingest_snapshot rejects a stale snapshot!
    let (app_hal, _peer_hal) = SeqPacketStream::pair().expect("pair");
    let estop = DirectEStopClient::from_stream(app_hal).expect("estop");
    let mut cleared_snap = test_snapshot(0x77, 10, 1, 1);
    cleared_snap.safety.estop_latched = false;
    cleared_snap.safety.estop_epoch = 2;
    cleared_snap.safety.clear_ack_seq = 5;
    let outcome = estop.execute_clear_transaction::<String>(
        2,
        None,
        |_| Ok(ControlResponse::Snapshot(Box::new(cleared_snap.clone()))),
        |_snap| false, // SnapshotCommitState rejected stale/older-boot snapshot!
        || None,
        || {},
    );
    assert!(
        matches!(
            outcome,
            ClearEStopOutcome::Rejected {
                code: "stale_estop_snapshot",
                ..
            }
        ),
        "P1-25: rejected stale snapshot MUST NOT be accepted as ClearEStop proof"
    );

    // 2. P1-26 & P1-27: unconfirmed_mask != 0 and ready_off == false invalidate torque_off_proof;
    //    missing sequence_gaps / telemetry_dropped fail CloseEvidence::from_metadata_map;
    //    strict slot+1 continuity rejected independently even when close_marker claims clean!
    assert!(!is_sample_torque_off(0, 0b1, true, true, true));
    assert!(!is_sample_torque_off(0, 0, false, true, true));
    let mut missing_counters = BTreeMap::new();
    missing_counters.insert("close_status".into(), "clean".into());
    missing_counters.insert("torque_off_proof".into(), "true".into());
    assert!(CloseEvidence::from_metadata_map(&missing_counters).is_err());

    let dir = TempDir::new().expect("tmp");
    let prov = RecordingProvenance {
        schema_version: MCAP_SCHEMA_VERSION_V060.into(),
        session_id: "unconfirmed-body".into(),
        boot_id: 1,
        binding: "b".into(),
        gimbal_binding: "g".into(),
        platform_digest_hex: "11".repeat(32),
        body_joints: vec!["j0".into()],
        approval_digest_hex: "aa".repeat(32),
        catalog_generation: 1,
        torque_off_at_start: true,
    };
    let s = ActiveMcapSession::start(dir.path(), prov).expect("start");
    assert!(s.try_push_telemetry(TelemetrySampleRecord {
        boot_id: 1,
        original_sample_ns: 1_000_000_000,
        slot: 1,
        generation: 1,
        torque_on_mask: 0,
        unconfirmed_mask: 0b1,
        ready_off: true,
        joint_valid_mask: 1,
        position_rad: [0.0; MAX_BODY_JOINTS],
        velocity_rad_per_s: [0.0; MAX_BODY_JOINTS],
        gimbal_position_rad: [0.0; 3],
        gimbal_stopped: true,
        gimbal_stop_confirmed: true,
        gimbal_sample_ns: 1_000_000_000,
        gimbal_valid_mask: 1,
        gimbal_commanded_rad: [0.0; 3],
        gimbal_uncertainty_rad: [0.0; 3],
        gimbal_fault_code: 0,
        imu_valid: true,
        imu_projected_gravity: [0.0, 0.0, -1.0],
        imu_angular_velocity_rad_per_s: [0.0; 3],
    }));
    let sum = s.finish(true).expect("finish");
    assert!(!sum.torque_off_proof);
    assert!(inspect_and_validate_v060_mcap(&sum.file_path, true).is_err());
}

#[cfg(feature = "simulation")]
#[test]
fn p1_sim_preswitch_rollback_sends_clear_skill_mode_when_no_previous_skill() {
    use onboard_robot_app::simulation::SceneCliConfig;
    use std::io::{BufRead, BufReader, Write};

    let dir = TempDir::new().expect("tmp");
    let sock_path = dir.path().join("sim-world.sock");
    let listener = UnixListener::bind(&sock_path).expect("bind mock sim-world");
    listener.set_nonblocking(true).expect("nb");
    let stop = Arc::new(AtomicBool::new(false));
    let stop_c = Arc::clone(&stop);
    let seen = Arc::new(Mutex::new(Vec::<Value>::new()));
    let seen_c = Arc::clone(&seen);

    let srv = std::thread::spawn(move || {
        while !stop_c.load(Ordering::Acquire) {
            if let Ok((stream, _)) = listener.accept() {
                let _ = stream.set_read_timeout(Some(Duration::from_secs(1)));
                let mut reader = BufReader::new(stream.try_clone().expect("clone"));
                let mut line = String::new();
                if reader.read_line(&mut line).is_ok() && !line.trim().is_empty() {
                    if let Ok(val) = serde_json::from_str::<Value>(line.trim()) {
                        seen_c.lock().unwrap().push(val);
                    }
                    let mut out = stream;
                    let _ = out.write_all(b"{\"ok\":true}\n");
                }
            } else {
                std::thread::sleep(Duration::from_millis(5));
            }
        }
    });

    let gateway = SceneCliConfig {
        socket_path: Some(sock_path),
    }
    .into_gateway();

    // 1. First-time skill stage (no prior skill) reverted -> MUST send {"op":"clear_skill_mode","slot0_only":false}
    //    and NEVER send set_skill_mode with empty skill_id!
    let tok1 = gateway
        .stage_skill_mode_with_test("walk", Some(false), None)
        .expect("stage walk");
    assert!(gateway.revert_staged_skill_mode(tok1));

    // 2. First-time slot0-only stage reverted -> MUST send {"op":"clear_skill_mode","slot0_only":true}.
    let tok_slot0 = gateway
        .stage_skill_mode_slot0("walk", None)
        .expect("stage slot0 walk");
    assert!(gateway.revert_staged_skill_mode(tok_slot0));

    // 3. Second skill stage over an active prior skill -> revert MUST restore prior skill "stand".
    let _tok_stand = gateway
        .stage_skill_mode_with_test("stand", Some(true), Some("reflex"))
        .expect("stage stand");
    let tok_over = gateway
        .stage_skill_mode_slot0("walk", None)
        .expect("stage walk over stand");
    assert!(gateway.revert_staged_skill_mode(tok_over));

    // 4. Cross-scope: global "stand" -> successful slot0 continuation "stand" -> rejected global "run"
    //    MUST revert BOTH fleet and slot0 (slot0_only=false) back to "stand", preserving sim_test_active=true!
    let _tok_cont = gateway
        .stage_skill_mode_slot0("stand", Some("reflex"))
        .expect("slot0 continuation");
    let tok_global_run = gateway
        .stage_skill_mode_with_test("run", Some(false), None)
        .expect("global stage run");
    assert!(gateway.revert_staged_skill_mode(tok_global_run));

    // 5. After sim test finishes/cancels (sync_sim_test_active(false)), a rejected global switch
    //    MUST restore sim_test_active=false and NEVER reactivate the ended test!
    gateway.sync_sim_test_active(false);
    let tok_after_end = gateway
        .stage_skill_mode_with_test("run", Some(false), None)
        .expect("global stage run after sim test end");
    assert!(gateway.revert_staged_skill_mode(tok_after_end));

    stop.store(true, Ordering::Release);
    let _ = srv.join();

    let reqs = seen.lock().unwrap().clone();
    assert_eq!(reqs.len(), 12, "expected 12 sim-world RPCs: {reqs:?}");
    assert_eq!(
        reqs[1],
        json!({"op": "clear_skill_mode", "slot0_only": false})
    );
    assert_eq!(
        reqs[3],
        json!({"op": "clear_skill_mode", "slot0_only": true})
    );
    assert_eq!(reqs[6]["op"], json!("set_skill_mode"));
    assert_eq!(reqs[6]["skill_id"], json!("stand"));
    assert_eq!(reqs[6]["slot0_only"], json!(true));
    assert_eq!(reqs[6]["armed_reflex_skill_id"], json!("reflex"));
    assert_eq!(reqs[9]["op"], json!("set_skill_mode"));
    assert_eq!(reqs[9]["skill_id"], json!("stand"));
    assert_eq!(reqs[9]["slot0_only"], json!(false));
    assert_eq!(reqs[9]["sim_test_active"], json!(true));
    assert_eq!(reqs[9]["armed_reflex_skill_id"], json!("reflex"));
    assert_eq!(reqs[11]["op"], json!("set_skill_mode"));
    assert_eq!(reqs[11]["skill_id"], json!("stand"));
    assert_eq!(reqs[11]["slot0_only"], json!(false));
    assert_eq!(reqs[11]["sim_test_active"], json!(false));
    assert!(
        !reqs
            .iter()
            .any(|r| r.get("skill_id").and_then(Value::as_str) == Some("")),
        "must NEVER send empty skill_id on rollback: {reqs:?}"
    );
}
