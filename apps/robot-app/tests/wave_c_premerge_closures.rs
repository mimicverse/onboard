// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Wave C pre-merge P0/P1/P2 regression tests covering:
//! - P0-07: Playback identity binding `(boot_id, handle_id, trajectory_digest)`
//! - P1-11: Operator takeover (`TakeAuthority`) precedes `StartIntent` CAS freeze
//! - P1-20: Honest gimbal stop HTTP confirmation (`stop_confirmed` / `status`)
//! - P1-22: Agent `turn_seq` fence enforced at Rust `spawn_blocking` motion commit boundary
//! - P1-23: Indeterminate compensating `Release` freezes Body unknown & surfaces honest outcome
//! - P1-24: Invalid JSON & stringified generation return `400` with ZERO Core writes; `/api/skills/cancel` is `404`
//! - P1-25: `TelemetrySampler::refresh_via` returns `None` on rejected stale/older-boot snapshot
//! - P1-26 & P1-27: MCAP `torque_off_proof` requires `gimbal_stop_confirmed` AND `sequence_gaps == 0`
//! - P2-23: `--read-only` reflected in `ProjectedSafetyGate` & SSE `safety`
//! - P2-24: Backend `/api/setup/imu-check` rejects stale IMU snapshot

use std::{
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
    agent::{AgentSessionHub, common::build_live_state_json},
    bootstrap::{AppContext, AppContextConfig},
    ingress::{routes::handle_http, snapshot::build_sse_snapshot_json},
    motion::{ProjectedTelemetry, TelemetrySampler},
    ports::{CorePort, GimbalAxisSpec, RobotTopology},
    recording::{
        ActiveMcapSession, MCAP_SCHEMA_VERSION_V060, RecorderHandle, RecordingProvenance,
        TelemetrySampleRecord, inspect_and_validate_v060_mcap,
    },
    safety::{
        authority::{AuthorityGate, MotionDomain},
        estop::DirectEStopClient,
    },
    simulation::SceneGateway,
    tasks::BodyMotionArmOutcome,
    voice::VoiceSessionConfig,
};
use onboard_robot_control_sdk::{
    ControlRequest, ControlResponse, MotionMode, MotionPhase, MotionSnapshot, PlatformInfo,
    TerminationReason, read_frame, write_frame,
};
use serde_json::{Value, json};
use tempfile::TempDir;
use tokio::io::{AsyncReadExt, AsyncWriteExt};

fn test_release() -> ActiveRelease {
    ActiveRelease {
        revision: 1,
        platform_digest: [0x11; 32],
        catalog_digest: [0x22; 32],
        approval_digest: [0xAA; 32],
        catalog_generation: 3,
    }
}

fn test_snapshot(boot_id: u128, slot: u64, generation: u64) -> MotionSnapshot {
    let now = monotonic_ns();
    MotionSnapshot {
        boot_id,
        hal_boot_id: boot_id,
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
        joint_position_rad: [0.0; MAX_BODY_JOINTS],
        joint_velocity_rad_per_s: [0.0; MAX_BODY_JOINTS],
        joint_raw_position_word: [0; MAX_BODY_JOINTS],
        joint_valid_mask: 0x3,
        joint_position_invalid_mask: 0,
        joint_torque_on_mask: 0,
        joint_fault_mask: 0,
        gimbal_position_rad: [0.0; MAX_GIMBAL_AXES],
        gimbal_commanded_rad: [0.0; MAX_GIMBAL_AXES],
        gimbal_uncertainty_rad: [0.0; MAX_GIMBAL_AXES],
        gimbal_valid_mask: 0x1,
        gimbal_fault_code: 0,
        gimbal_sample_ns: now,
        gimbal_run_state: GimbalRunState::Stopped,
        gimbal_stop_confirmed: true,
        gimbal_calibrated_mask: 0x1,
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

fn build_ctx(
    dir: &TempDir,
    core_sock: std::path::PathBuf,
    read_only: bool,
) -> (Arc<AppContext>, SeqPacketStream) {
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
            min_rad: Some(-0.5),
            max_rad: Some(0.5),
        }),
        None,
        None,
    ];
    let ctx = AppContext::build(AppContextConfig {
        instance_id: "wave-c-test".into(),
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
        read_only,
    });
    (ctx, peer_hal)
}

async fn spawn_http(ctx: Arc<AppContext>) -> (std::net::SocketAddr, tokio::task::JoinHandle<()>) {
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0")
        .await
        .expect("bind http");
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
async fn p1_24_invalid_json_and_string_generation_reject_400_with_zero_core_writes_and_cancel_is_404()
 {
    let dir = TempDir::new().expect("tmp");
    let core_sock = dir.path().join("core.sock");
    let listener = UnixListener::bind(&core_sock).expect("bind");
    listener.set_nonblocking(true).expect("nb");
    let writes = Arc::new(AtomicUsize::new(0));
    let w_c = Arc::clone(&writes);
    let stop = Arc::new(AtomicBool::new(false));
    let s_c = Arc::clone(&stop);
    let srv = std::thread::spawn(move || {
        while !s_c.load(Ordering::Acquire) {
            if let Ok((mut s, _)) = listener.accept() {
                let _ = s.set_read_timeout(Some(Duration::from_millis(250)));
                while let Ok(_req) = read_frame::<ControlRequest, _>(&mut s) {
                    w_c.fetch_add(1, Ordering::AcqRel);
                    let _ = write_frame(&mut s, &ControlResponse::Accepted { generation: 1 });
                }
            } else {
                std::thread::sleep(Duration::from_millis(5));
            }
        }
    });

    let (ctx, _peer) = build_ctx(&dir, core_sock, false);
    let (addr, http_task) = spawn_http(ctx).await;

    // P1-24: invalid JSON on /api/control/release and stringified generation on /api/skills/stop -> 400, ZERO Core writes.
    let (st1, b1) = post_raw(addr, "/api/control/release", "{bad json").await;
    assert_eq!(st1, 400);
    assert_eq!(b1["code"], "invalid_json");

    let (st2, b2) = post_raw(addr, "/api/skills/stop", r#"{"generation":"7"}"#).await;
    assert_eq!(st2, 400);
    assert_eq!(b2["code"], "invalid_json");

    // Purged duplicate route /api/skills/cancel -> 404 Not Found.
    let (st3, _) = post_raw(addr, "/api/skills/cancel", "{}").await;
    assert_eq!(st3, 404);

    assert_eq!(
        writes.load(Ordering::Acquire),
        0,
        "invalid JSON must never trigger global Release"
    );
    http_task.abort();
    stop.store(true, Ordering::Release);
    let _ = srv.join();
}

#[tokio::test]
async fn p0_07_p1_11_p1_20_p2_23_p2_24_playback_takeover_gimbal_stop_readonly_and_stale_imu() {
    let dir = TempDir::new().expect("tmp");
    let core_sock = dir.path().join("core.sock");
    let listener = UnixListener::bind(&core_sock).expect("bind");
    listener.set_nonblocking(true).expect("nb");

    let stop = Arc::new(AtomicBool::new(false));
    let s_c = Arc::clone(&stop);
    let gimbal_confirmed = Arc::new(AtomicBool::new(false));
    let gc_c = Arc::clone(&gimbal_confirmed);
    let stale_imu = Arc::new(AtomicBool::new(false));
    let si_c = Arc::clone(&stale_imu);
    let cur_gen = Arc::new(AtomicU64::new(5));
    let cg_c = Arc::clone(&cur_gen);
    let events = Arc::new(Mutex::new(Vec::<String>::new()));
    let ev_c = Arc::clone(&events);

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
                        ControlRequest::GetPlatformInfo => {
                            ControlResponse::PlatformInfo(Box::new(test_platform_info(0x55)))
                        }
                        ControlRequest::GetSnapshot => {
                            slot += 1;
                            let mut snap = test_snapshot(0x55, slot, cg_c.load(Ordering::Acquire));
                            snap.gimbal_generation = 4;
                            snap.gimbal_stop_confirmed = gc_c.load(Ordering::Acquire);
                            snap.gimbal_run_state = if snap.gimbal_stop_confirmed {
                                GimbalRunState::Stopped
                            } else {
                                GimbalRunState::Homing
                            };
                            if si_c.load(Ordering::Acquire) {
                                snap.boot_id = 0x56;
                                snap.sampled_at_ns = monotonic_ns().saturating_sub(10_000_000_000);
                            }
                            ControlResponse::Snapshot(Box::new(snap))
                        }
                        ControlRequest::TakeAuthority { .. } => {
                            let next = cg_c.fetch_add(1, Ordering::AcqRel) + 1;
                            ev_c.lock()
                                .unwrap()
                                .push(format!("take_authority:gen={next}"));
                            ControlResponse::AuthorityTaken {
                                authority_epoch: 2,
                                generation: next,
                                gimbal_generation: 4,
                            }
                        }
                        ControlRequest::StartPlayback {
                            intent,
                            handle_id,
                            expected_trajectory_digest,
                        } => {
                            ev_c.lock().unwrap().push(format!(
                                "start_playback:gen={}:h={handle_id}:d={}",
                                intent.expected_generation,
                                &expected_trajectory_digest[..8]
                            ));
                            ControlResponse::Accepted {
                                generation: intent.expected_generation + 1,
                            }
                        }
                        ControlRequest::GimbalControl(spec) => {
                            ev_c.lock().unwrap().push(format!("gimbal:{:?}", spec.cmd));
                            ControlResponse::GimbalAccepted {
                                gimbal_generation: 4,
                            }
                        }
                        _ => ControlResponse::Accepted { generation: 99 },
                    };
                    let _ = write_frame(&mut s, &resp);
                }
            } else {
                std::thread::sleep(Duration::from_millis(5));
            }
        }
    });

    // 1. P2-23: read_only=true projects into ProjectedSafetyGate, SSE safety, and Agent safety_gate!
    let (ro_ctx, _peer_ro) = build_ctx(&dir, core_sock.clone(), true);
    let _ = ro_ctx.sampler.refresh();
    let ro_sse = build_sse_snapshot_json(&ro_ctx);
    assert_eq!(ro_sse["safety"]["read_only"], json!(true));
    assert_eq!(ro_sse["safety"]["motion_allowed"], json!(false));
    assert_eq!(ro_sse["safety"]["inhibit_reason"], json!("read_only_mode"));
    let ro_agent = build_live_state_json(
        &ro_ctx.agent_server_deps(),
        ro_ctx.sampler.cached().as_ref(),
    );
    assert_eq!(ro_agent["safety_gate"]["read_only"], json!(true));
    assert_eq!(ro_agent["safety_gate"]["motion_allowed"], json!(false));
    let cached_ro = ro_ctx.sampler.cached();
    let direct_proj = ProjectedTelemetry::project(
        ro_ctx.topology.as_ref(),
        Some(20_000_000),
        cached_ro.as_ref(),
        None,
        false,
        ro_ctx.estop.motion_gate(),
        monotonic_ns(),
    )
    .with_read_only(true);
    assert!(direct_proj.facts.safety.read_only);
    assert!(!direct_proj.facts.safety.motion_allowed);

    // 2. Normal read-write context for P0-07, P1-11, P1-20, P2-24.
    let (ctx, _peer_rw) = build_ctx(&dir, core_sock, false);
    let (addr, http_task) = spawn_http(Arc::clone(&ctx)).await;

    // P1-20: Gimbal stop reports stop_confirmed=false when hardware hasn't confirmed yet, then true once confirmed.
    let (st_unconf, body_unconf) = post_raw(addr, "/api/control/gimbal", r#"{"cmd":"stop"}"#).await;
    assert_eq!(st_unconf, 200);
    assert_eq!(body_unconf["stop_confirmed"], json!(false));
    assert_eq!(body_unconf["status"], json!("stopping"));

    gimbal_confirmed.store(true, Ordering::Release);
    let (st_conf, body_conf) = post_raw(addr, "/api/control/gimbal", r#"{"cmd":"stop"}"#).await;
    assert_eq!(st_conf, 200);
    assert_eq!(body_conf["stop_confirmed"], json!(true));
    assert_eq!(body_conf["status"], json!("stopped"));

    // P0-07: Wrong boot_id on /api/recorder/start-playback fails closed with 409 core_boot_or_topology_changed!
    let digest = "cd".repeat(32);
    let (st_bad_boot, bad_boot) = post_raw(
        addr,
        "/api/recorder/start-playback",
        &format!(
            r#"{{"handle_id":7,"boot_id":"{:032x}","trajectory_digest":"{digest}"}}"#,
            0x99u128
        ),
    )
    .await;
    assert_eq!(st_bad_boot, 409);
    assert_eq!(bad_boot["code"], "core_boot_or_topology_changed");

    // P1-11: Simulate Agent holding robot so Operator StartPlayback triggers TakeAuthority FIRST,
    // advancing generation 5 -> 6 BEFORE StartIntent freezes expected_generation == 6!
    ctx.authority.release_operator();
    let (_sid, _rx) = ctx
        .agent_hub
        .attach_agent_host("r1", false, 0, 0, "55", "inst");
    events.lock().unwrap().clear();
    let (st_ok_play, ok_play) = post_raw(
        addr,
        "/api/recorder/start-playback",
        &format!(
            r#"{{"handle_id":7,"boot_id":"{:032x}","trajectory_digest":"{digest}"}}"#,
            0x55u128
        ),
    )
    .await;
    assert_eq!(st_ok_play, 200, "body={ok_play}");
    let evs = events.lock().unwrap().clone();
    assert!(
        evs.iter().any(|e| e == "take_authority:gen=6")
            && evs
                .iter()
                .any(|e| e == "start_playback:gen=6:h=7:d=cdcdcdcd"),
        "P1-11: TakeAuthority must precede StartIntent freeze: {evs:?}"
    );

    // P2-24: Stale IMU snapshot rejected by /api/setup/imu-check!
    stale_imu.store(true, Ordering::Release);
    let (st_imu, body_imu) = post_raw(addr, "/api/setup/imu-check", "{}").await;
    assert_eq!(st_imu, 200, "body={body_imu}");
    assert_eq!(body_imu["valid"], json!(false));
    assert_eq!(body_imu["passed"], json!(false));
    assert_eq!(body_imu["reason"], json!("IMU telemetry is stale"));

    http_task.abort();
    drop(ctx);
    drop(ro_ctx);
    stop.store(true, Ordering::Release);
    let _ = srv.join();
}

#[test]
fn p1_22_p1_25_p1_26_p1_27_turn_fence_stale_refresh_and_mcap_proof_gates() {
    let dir = TempDir::new().expect("tmp");

    // 1. P1-22: Agent turn_cancellation_fence trips immediately when a newer turn is enqueued!
    let auth = Arc::new(AuthorityGate::new());
    let hub = AgentSessionHub::new(Arc::clone(&auth));
    let (_sid, _rx) = hub.attach_agent_host("rev-1", false, 0, 0, "b1", "i1");
    let (turn1, ep1, _) = hub.enqueue_user_turn("web_text", "first").expect("turn 1");
    let fence1 = hub.turn_cancellation_fence(&turn1);
    let permit1 = auth
        .authorize_agent_permit_with_fence(ep1, MotionDomain::Body, "exec-1".into(), Some(fence1))
        .expect("permit for live turn-1");
    assert_eq!(auth.verify_and_resolve_fence(&permit1), Ok(1));

    // Barge-in enqueues turn-2 -> in-flight permit1 MUST trip turn_superseded at Core send boundary!
    let (_turn2, _ep2, _) = hub
        .enqueue_user_turn("web_text", "stop now")
        .expect("turn 2");
    assert_eq!(
        auth.verify_and_resolve_fence(&permit1),
        Err("turn_superseded")
    );

    // 2. P1-25: TelemetrySampler::refresh_via returns None when SnapshotCommitState rejects a stale/older-boot snapshot!
    let core_sock = dir.path().join("stale-core.sock");
    let listener = UnixListener::bind(&core_sock).expect("bind");
    listener.set_nonblocking(true).expect("nb");
    let send_old = Arc::new(AtomicBool::new(false));
    let so_c = Arc::clone(&send_old);
    let stop = Arc::new(AtomicBool::new(false));
    let st_c = Arc::clone(&stop);
    let srv = std::thread::spawn(move || {
        while !st_c.load(Ordering::Acquire) {
            if let Ok((mut s, _)) = listener.accept() {
                let _ = s.set_read_timeout(Some(Duration::from_millis(250)));
                while let Ok(ControlRequest::GetSnapshot) = read_frame::<ControlRequest, _>(&mut s)
                {
                    let snap = if so_c.load(Ordering::Acquire) {
                        test_snapshot(0xAA, 5, 1) // older slot 5 < 10
                    } else {
                        test_snapshot(0xAA, 10, 1)
                    };
                    let _ = write_frame(&mut s, &ControlResponse::Snapshot(Box::new(snap)));
                }
            } else {
                std::thread::sleep(Duration::from_millis(5));
            }
        }
    });
    let core = CorePort::new(Some(core_sock), None);
    let sampler = TelemetrySampler::new(core.clone(), Arc::new(RecorderHandle::new()));
    assert_eq!(sampler.refresh_via(&core).map(|s| s.slot), Some(10));
    send_old.store(true, Ordering::Release);
    assert!(
        sampler.refresh_via(&core).is_none(),
        "P1-25: rejected stale snapshot MUST return None"
    );
    drop(sampler);
    drop(core);
    stop.store(true, Ordering::Release);
    let _ = srv.join();

    // 3. P1-26 & P1-27: MCAP torque_off_proof requires gimbal_stop_confirmed AND zero slot gaps!
    let mk_prov = |id: &str| RecordingProvenance {
        schema_version: MCAP_SCHEMA_VERSION_V060.into(),
        session_id: id.into(),
        boot_id: 1,
        binding: "b".into(),
        gimbal_binding: "g".into(),
        platform_digest_hex: "11".repeat(32),
        body_joints: vec!["j0".into()],
        approval_digest_hex: "aa".repeat(32),
        catalog_generation: 1,
        torque_off_at_start: true,
    };
    let mk_sample = |slot: u64, ts: u64, g_conf: bool| TelemetrySampleRecord {
        boot_id: 1,
        original_sample_ns: ts,
        slot,
        generation: 1,
        torque_on_mask: 0,
        unconfirmed_mask: 0,
        ready_off: true,
        joint_valid_mask: 1,
        position_rad: [0.0; MAX_BODY_JOINTS],
        velocity_rad_per_s: [0.0; MAX_BODY_JOINTS],
        gimbal_position_rad: [0.0; 3],
        gimbal_stopped: true,
        gimbal_stop_confirmed: g_conf,
        gimbal_sample_ns: ts,
        gimbal_valid_mask: 1,
        gimbal_commanded_rad: [0.0; 3],
        gimbal_uncertainty_rad: [0.0; 3],
        gimbal_fault_code: 0,
        imu_valid: true,
        imu_projected_gravity: [0.0, 0.0, -1.0],
        imu_angular_velocity_rad_per_s: [0.0; 3],
    };

    // P1-26: unconfirmed gimbal stop invalidates torque_off_proof & playback!
    let s_unconf = ActiveMcapSession::start(dir.path(), mk_prov("p126-unconf")).expect("start");
    assert!(s_unconf.try_push_telemetry(mk_sample(1, 1_000_000_000, false)));
    let sum_unconf = s_unconf.finish(true).expect("finish");
    assert!(!sum_unconf.torque_off_proof);
    assert!(inspect_and_validate_v060_mcap(&sum_unconf.file_path, true).is_err());

    // P1-27: slot gap (1 -> 3) latches sequence_gaps & continuity_broken, invalidating proof & playback!
    let s_gap = ActiveMcapSession::start(dir.path(), mk_prov("p127-gap")).expect("start");
    assert!(s_gap.try_push_telemetry(mk_sample(1, 1_000_000_000, true)));
    assert!(s_gap.try_push_telemetry(mk_sample(3, 1_040_000_000, true)));
    let sum_gap = s_gap.finish(true).expect("finish");
    assert!(!sum_gap.torque_off_proof);
    assert_eq!(sum_gap.sequence_gaps, 1);
    assert!(inspect_and_validate_v060_mcap(&sum_gap.file_path, true).is_err());
}

#[test]
fn p1_23_indeterminate_compensating_release_freezes_body_unknown_and_surfaces_error() {
    let dir = TempDir::new().expect("tmp");
    let core_sock = dir.path().join("p123-core.sock");
    let listener = UnixListener::bind(&core_sock).expect("bind");
    listener.set_nonblocking(true).expect("nb");
    let stop = Arc::new(AtomicBool::new(false));
    let st_c = Arc::clone(&stop);
    let srv = std::thread::spawn(move || {
        while !st_c.load(Ordering::Acquire) {
            if let Ok((mut s, _)) = listener.accept() {
                let _ = s.set_read_timeout(Some(Duration::from_millis(250)));
                while let Ok(req) = read_frame::<ControlRequest, _>(&mut s) {
                    let inner = match req {
                        ControlRequest::Fenced { request, .. } => *request,
                        other => other,
                    };
                    match inner {
                        ControlRequest::GetPlatformInfo => {
                            let _ = write_frame(
                                &mut s,
                                &ControlResponse::PlatformInfo(Box::new(test_platform_info(0x77))),
                            );
                        }
                        ControlRequest::GetSnapshot => {
                            let _ = write_frame(
                                &mut s,
                                &ControlResponse::Snapshot(Box::new(test_snapshot(0x77, 10, 1))),
                            );
                        }
                        ControlRequest::Release { .. } => {
                            // Drop connection mid-reply -> Indeterminate compensating Release!
                            break;
                        }
                        _ => {
                            let _ =
                                write_frame(&mut s, &ControlResponse::Accepted { generation: 2 });
                        }
                    }
                }
            } else {
                std::thread::sleep(Duration::from_millis(5));
            }
        }
    });

    let (ctx, _peer) = build_ctx(&dir, core_sock, false);
    let permit = ctx
        .claim_operator_permit(MotionDomain::Body)
        .expect("permit");
    let stale_launch_epoch = ctx.authority.capture_body_launch_epoch();
    ctx.authority.on_estop(); // bumps body_launch_epoch!
    let _ = ctx.authority.claim_operator(|| Ok(2));
    let outcome = ctx
        .tasks
        .arm_or_compensate_body_motion(stale_launch_epoch, 2, &permit);
    match outcome {
        BodyMotionArmOutcome::SupersededAfterAccept { compensation, .. } => {
            assert!(
                compensation.is_unknown(),
                "expected unknown compensation, got {compensation:?}"
            );
            assert!(!compensation.is_accepted());
            assert!(
                ctx.authority.is_domain_frozen(MotionDomain::Body),
                "P1-23: indeterminate compensating Release MUST freeze Body domain unknown"
            );
        }
        other => panic!("expected SupersededAfterAccept, got {other:?}"),
    }
    let fresh_permit = ctx.claim_operator_permit(MotionDomain::Body);
    assert_eq!(
        fresh_permit.err().map(|(c, _)| c),
        Some("domain_frozen_unknown"),
        "P1-23: subsequent operator motion MUST be blocked while Body domain is frozen"
    );
    let err = ctx
        .tasks
        .execute_start_playback(0x77, 1, "aa".repeat(32), &permit)
        .unwrap_err();
    assert_eq!(err.status(), StatusCode::CONFLICT);

    drop(ctx);
    stop.store(true, Ordering::Release);
    let _ = srv.join();
}
