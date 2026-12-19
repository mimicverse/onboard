// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Round 3 regression tests for safety gates, motion ingress, media policy, independent
//! MCAP camera recording, and SSE hub reliability (`R3-X01`, `R3-X02`, `R3-X04`, `R3-X09`,
//! `R3-X11`, `R3-OB-01`, `R3-OB-03`, `R3-OB-04`, `R3-OB-10`, `R3-OB-11`, `R3-OB-13`).

use std::{
    os::unix::net::UnixListener as StdUnixListener,
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, AtomicUsize, Ordering},
    },
    time::Duration,
};

use bytes::Bytes;
use onboard_hardware_sdk::{
    clock::monotonic_ns,
    hal_media::{
        CapturePolicyAck, CapturePolicyOutcome, HAL_MEDIA_PROTOCOL_VERSION, HalMediaChannel,
        HalMediaFrame, MEDIA_CAP_VIDEO_H264, MEDIA_CAP_VIDEO_MJPG, MEDIA_CODEC_MJPEG,
        MediaFrameHeader, MediaHelloOutcome, MediaHelloResp, MediaSessionBinding,
    },
    hal_rt::{DeviceState, ESTOP_REASON_OPERATOR, GimbalRunState, HalRtChannel, HalRtFrame},
    release::{ActiveRelease, persist_active_release},
    transport::{SeqPacketListener, SeqPacketStream},
};
use onboard_robot_control_sdk::{
    ControlErrorCode, ControlRequest, ControlResponse, GimbalCommandKind, MotionMode, MotionPhase,
    read_frame, write_frame,
};
use serde_json::json;
use tempfile::TempDir;

use onboard_robot_app::{
    ingress::snapshot::build_sse_snapshot_json,
    motion::SseBroadcastHub,
    recording::{TRACK_BODY_TELEMETRY, TRACK_CAMERA_VIDEO},
    safety::estop::{DirectEStopClient, MotionGate},
};

use crate::harness::{
    TestCtxOptions, armed_test_estop, build_demo_skill_catalog, build_test_ctx,
    make_base_platform_info, make_base_snapshot, post_http_req, raw_http_request,
    spawn_test_http_server,
};

#[tokio::test]
async fn r3_x01_x02_ob03_ob04_stopping_gimbal_stale_gen_execution_id_and_takeover() {
    let dir = TempDir::new().expect("tmp");
    let core_sock = dir.path().join("control.sock");
    let listener = StdUnixListener::bind(&core_sock).expect("bind core");
    listener.set_nonblocking(true).expect("nonblocking");

    let phase = Arc::new(Mutex::new(MotionPhase::Stopping));
    let phase_c = Arc::clone(&phase);
    let gimbal_move_attempts = Arc::new(AtomicUsize::new(0));
    let gimbal_move_c = Arc::clone(&gimbal_move_attempts);
    let stop = Arc::new(AtomicBool::new(false));
    let stop_c = Arc::clone(&stop);

    let srv = std::thread::spawn(move || {
        while !stop_c.load(Ordering::Acquire) {
            match listener.accept() {
                Ok((mut s, _)) => {
                    let stop_conn = Arc::clone(&stop_c);
                    let phase_conn = Arc::clone(&phase_c);
                    let gm_conn = Arc::clone(&gimbal_move_c);
                    std::thread::spawn(move || {
                        let _ = s.set_read_timeout(Some(Duration::from_millis(50)));
                        while !stop_conn.load(Ordering::Acquire) {
                            match read_frame::<ControlRequest, _>(&mut s).map(|r| match r {
                                ControlRequest::Fenced { request, .. } => *request,
                                other => other,
                            }) {
                                Ok(ControlRequest::GetPlatformInfo) => {
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::PlatformInfo(Box::new(
                                            make_base_platform_info(77, 0),
                                        )),
                                    );
                                }
                                Ok(ControlRequest::GetSnapshot) => {
                                    let cur_phase = *phase_conn.lock().unwrap();
                                    let mut snap =
                                        make_base_snapshot(77, 5, MotionMode::Policy, cur_phase);
                                    snap.active_policy_id = Some("quadrupedal_walk".into());
                                    snap.gimbal_generation = 9;
                                    snap.gimbal_run_state = GimbalRunState::Running;
                                    snap.gimbal_stop_confirmed = false;
                                    if write_frame(
                                        &mut s,
                                        &ControlResponse::Snapshot(Box::new(snap)),
                                    )
                                    .is_err()
                                    {
                                        break;
                                    }
                                }
                                Ok(ControlRequest::UpdatePolicyInput { .. }) => {
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Accepted { generation: 5 },
                                    );
                                }
                                Ok(ControlRequest::GimbalControl(cmd)) => {
                                    if cmd.cmd == GimbalCommandKind::Move {
                                        gm_conn.fetch_add(1, Ordering::AcqRel);
                                        if cmd.expected_gimbal_generation != 9 {
                                            let _ = write_frame(
                                                &mut s,
                                                &ControlResponse::Rejected {
                                                    code: ControlErrorCode::StaleGeneration,
                                                    message: "stale gimbal generation".into(),
                                                    current_generation: 9,
                                                },
                                            );
                                            continue;
                                        }
                                    }
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::GimbalAccepted {
                                            gimbal_generation: 9,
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
                                    if e.kind() == std::io::ErrorKind::WouldBlock
                                        || e.kind() == std::io::ErrorKind::TimedOut => {}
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
    let addr = spawn_test_http_server(Arc::clone(&ctx)).await;

    // 1. R3-X01: While skill is in MotionPhase::Stopping, /api/skills/input MUST reject immediately!
    let r_stopping = raw_http_request(
        addr,
        &post_http_req(
            addr,
            "/api/skills/input",
            "Content-Type: application/json\r\n",
            r#"{"generation":5,"channels":{"vx":200}}"#,
        ),
    )
    .await;
    assert!(
        r_stopping.starts_with("HTTP/1.1 409"),
        "Stopping phase must reject skill input with 409, got: {r_stopping}"
    );

    // 2. In Active phase, mismatched generation MUST return 409 StaleGeneration!
    *phase.lock().unwrap() = MotionPhase::Active;
    let r_wrong_gen = raw_http_request(
        addr,
        &post_http_req(
            addr,
            "/api/skills/input",
            "Content-Type: application/json\r\n",
            r#"{"generation":999,"channels":{"vx":200}}"#,
        ),
    )
    .await;
    assert!(
        r_wrong_gen.starts_with("HTTP/1.1 409"),
        "mismatched generation must return 409, got: {r_wrong_gen}"
    );

    // Matching generation succeeds AND claims unified Operator authority!
    ctx.authority.release_operator();
    let epoch_before_skill_input = ctx.authority.control_epoch();
    let r_ok_gen = raw_http_request(
        addr,
        &post_http_req(
            addr,
            "/api/skills/input",
            "Content-Type: application/json\r\n",
            r#"{"generation":5,"channels":{"vx":200}}"#,
        ),
    )
    .await;
    assert!(
        r_ok_gen.starts_with("HTTP/1.1 200"),
        "matching generation must succeed, got: {r_ok_gen}"
    );
    let epoch_after_skill_input = ctx.authority.control_epoch();
    assert!(
        epoch_after_skill_input > epoch_before_skill_input,
        "R3-OB-04: manual /api/skills/input must claim Operator authority & advance control_epoch"
    );
    assert_eq!(ctx.authority.status().owner, "operator");

    // 3. R3-X02: Gimbal Move with stale expected_gimbal_generation returns 409 with ZERO cross-gen retry!
    ctx.authority.release_operator();
    let epoch_before_gimbal = ctx.authority.control_epoch();
    let r_stale_gimbal = raw_http_request(
        addr,
        &post_http_req(
            addr,
            "/api/control/gimbal",
            "Content-Type: application/json\r\n",
            r#"{"cmd":"move","yaw_deg":10,"pitch_deg":0,"roll_deg":0,"expected_gimbal_generation":7}"#,
        ),
    )
    .await;
    assert!(
        r_stale_gimbal.starts_with("HTTP/1.1 409"),
        "R3-X02: stale gimbal generation must return 409 directly, got: {r_stale_gimbal}"
    );
    assert_eq!(
        gimbal_move_attempts.load(Ordering::Acquire),
        1,
        "R3-X02: Move must NOT silently retry across a changed gimbal generation!"
    );
    assert!(
        ctx.authority.control_epoch() > epoch_before_gimbal,
        "R3-OB-04: manual /api/control/gimbal must claim Operator authority & advance control_epoch"
    );
    assert_eq!(ctx.authority.status().owner, "operator");

    stop.store(true, Ordering::Release);
    let _ = srv.join();
}

#[tokio::test]
async fn r3_ob01_x04_broken_estop_channel_blocks_ordinary_motion_and_correlates_trip_id() {
    let dir = TempDir::new().expect("tmp");
    let core_sock = dir.path().join("control.sock");
    let listener = StdUnixListener::bind(&core_sock).expect("bind core");
    listener.set_nonblocking(true).expect("nonblocking");
    let stop = Arc::new(AtomicBool::new(false));
    let stop_c = Arc::clone(&stop);
    let srv = std::thread::spawn(move || {
        while !stop_c.load(Ordering::Acquire) {
            match listener.accept() {
                Ok((mut s, _)) => {
                    let stop_conn = Arc::clone(&stop_c);
                    std::thread::spawn(move || {
                        let _ = s.set_read_timeout(Some(Duration::from_millis(50)));
                        while !stop_conn.load(Ordering::Acquire) {
                            match read_frame::<ControlRequest, _>(&mut s).map(|r| match r {
                                ControlRequest::Fenced { request, .. } => *request,
                                other => other,
                            }) {
                                Ok(ControlRequest::GetPlatformInfo) => {
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::PlatformInfo(Box::new(
                                            make_base_platform_info(77, 0),
                                        )),
                                    );
                                }
                                Ok(ControlRequest::GetSnapshot) => {
                                    let mut snap = make_base_snapshot(
                                        77,
                                        1,
                                        MotionMode::Standby,
                                        MotionPhase::Idle,
                                    );
                                    snap.gimbal_run_state = GimbalRunState::Running;
                                    snap.gimbal_stop_confirmed = false;
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Snapshot(Box::new(snap)),
                                    );
                                }
                                Ok(ControlRequest::GimbalControl(_)) => {
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::GimbalAccepted {
                                            gimbal_generation: 2,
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
                                    if e.kind() == std::io::ErrorKind::WouldBlock
                                        || e.kind() == std::io::ErrorKind::TimedOut => {}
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

    // 1. R3-X04: Wrong trip_id in HAL readback MUST NOT confirm; matching trip_id confirms!
    let (app_hal, hal_peer) = SeqPacketStream::pair().expect("hal pair");
    let hal_srv = std::thread::spawn(move || {
        let mut ch = HalRtChannel::new(hal_peer);
        if let Ok(HalRtFrame::EmergencyTrip(trip)) = ch.recv_frame() {
            let mut wrong = DeviceState::default();
            wrong.epoch.hal_boot_id = 1;
            wrong.epoch.connection_epoch = 1;
            wrong.safety.estop_latched = true;
            wrong.safety.unconfirmed_mask = 0;
            wrong.safety.output_inhibited = false;
            wrong.safety.boot_inhibited = false;
            wrong.safety.last_estop_trip_id = trip.trip_id.wrapping_add(999);
            wrong.gimbal.run_state = GimbalRunState::Stopped;
            wrong.gimbal.stop_confirmed = true;
            ch.send_frame(&HalRtFrame::DeviceState(wrong))
                .expect("send wrong trip_id DeviceState");

            let mut right = DeviceState::default();
            right.epoch.hal_boot_id = 1;
            right.epoch.connection_epoch = 1;
            right.safety.estop_latched = true;
            right.safety.estop_epoch = 1;
            right.safety.unconfirmed_mask = 0;
            right.safety.output_inhibited = false;
            right.safety.boot_inhibited = false;
            right.safety.last_estop_trip_id = trip.trip_id;
            right.gimbal.run_state = GimbalRunState::Stopped;
            right.gimbal.stop_confirmed = true;
            ch.send_frame(&HalRtFrame::DeviceState(right))
                .expect("send correlated DeviceState");
        }
    });
    let estop_corr = DirectEStopClient::from_stream(app_hal).expect("estop");
    let receipt = estop_corr.trip_and_wait(ESTOP_REASON_OPERATOR).await;
    assert!(receipt.dispatched && receipt.hal_confirmed && !receipt.confirmation_unknown);
    hal_srv.join().expect("hal_srv");

    // 2. Broken HAL E-Stop channel -> EmergencyUnavailable blocks ALL ordinary
    //    motion ingress while keeping safety exits (gimbal stop, release) reachable!
    let (broken_app, broken_peer) = SeqPacketStream::pair().expect("broken pair");
    drop(broken_peer);
    let mut opts =
        TestCtxOptions::minimal(DirectEStopClient::from_stream(broken_app).expect("estop"));
    opts.control_socket = Some(core_sock);
    opts.skill_catalog = Some(build_demo_skill_catalog());
    let ctx = build_test_ctx(&dir, opts);
    let fail_receipt = ctx.estop.trip_and_wait(ESTOP_REASON_OPERATOR).await;
    assert!(fail_receipt.requested && !fail_receipt.dispatched && !fail_receipt.hal_confirmed);
    assert_eq!(ctx.estop.motion_gate(), MotionGate::EmergencyUnavailable);

    // Distinct local vs hardware estop fields in SSE snapshot!
    let _ = ctx.sampler.refresh();
    let sse_json = build_sse_snapshot_json(&ctx);
    assert_eq!(sse_json["safety"]["local_estop_latched"], json!(true));
    assert_eq!(sse_json["safety"]["hardware_estop_latched"], json!(false));
    assert_eq!(
        sse_json["safety"]["motion_gate"],
        json!("emergency_unavailable")
    );

    let addr = spawn_test_http_server(Arc::clone(&ctx)).await;
    for (path, body) in [
        (
            "/api/control/manual/jog",
            r#"{"joint":"joint_0","target_rad":0.1}"#,
        ),
        (
            "/api/control/gimbal",
            r#"{"cmd":"move","yaw_deg":5,"pitch_deg":0,"roll_deg":0}"#,
        ),
        ("/api/skills/start", r#"{"skill_id":"quadrupedal_walk"}"#),
        ("/api/skills/input", r#"{"channels":{"vx":100}}"#),
        (
            "/api/recorder/start-playback",
            r#"{"handle_id":1,"boot_id":"0000000000000000000000000000004d","trajectory_digest":"bbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbb"}"#,
        ),
    ] {
        let resp = raw_http_request(
            addr,
            &post_http_req(addr, path, "Content-Type: application/json\r\n", body),
        )
        .await;
        assert!(
            resp.starts_with("HTTP/1.1 503") || resp.starts_with("HTTP/1.1 409"),
            "R3-OB-01: {path} must fail closed when EmergencyChannelUnavailable, got: {resp}"
        );
    }

    // Safety exits (gimbal stop & body release) MUST remain reachable!
    let r_gimbal_stop = raw_http_request(
        addr,
        &post_http_req(
            addr,
            "/api/control/gimbal",
            "Content-Type: application/json\r\n",
            r#"{"cmd":"stop"}"#,
        ),
    )
    .await;
    assert!(
        r_gimbal_stop.starts_with("HTTP/1.1 200"),
        "gimbal stop safety exit must stay reachable, got: {r_gimbal_stop}"
    );
    let r_release = raw_http_request(
        addr,
        &post_http_req(
            addr,
            "/api/control/release",
            "Content-Type: application/json\r\n",
            "{}",
        ),
    )
    .await;
    assert!(
        r_release.starts_with("HTTP/1.1 200"),
        "body release safety exit must stay reachable, got: {r_release}"
    );

    stop.store(true, Ordering::Release);
    let _ = srv.join();
}

#[tokio::test]
async fn r3_x09_x11_ob10_ob11_capture_policy_patch_granular_caps_and_independent_mcap_camera() {
    let dir = TempDir::new().expect("tmp");
    let core_sock = dir.path().join("control.sock");
    let core_listener = StdUnixListener::bind(&core_sock).expect("bind core");
    core_listener.set_nonblocking(true).expect("nb");
    let media_sock = dir.path().join("hal-media.sock");
    let media_listener = SeqPacketListener::bind(&media_sock, 0o600).expect("bind media");
    let reject_next_policy = Arc::new(AtomicBool::new(false));
    let reject_c = Arc::clone(&reject_next_policy);
    let stop = Arc::new(AtomicBool::new(false));
    let stop_c = Arc::clone(&stop);
    let stop_core = Arc::clone(&stop);
    let valid_jpeg: Vec<u8> = vec![0xff, 0xd8, 0xff, 0xe0, 0x00, 0x10, 0x4a, 0x46, 0xff, 0xd9];

    let core_srv = std::thread::spawn(move || {
        while !stop_core.load(Ordering::Acquire) {
            match core_listener.accept() {
                Ok((mut s, _)) => {
                    let stop_conn = Arc::clone(&stop_core);
                    std::thread::spawn(move || {
                        let _ = s.set_read_timeout(Some(Duration::from_millis(50)));
                        while !stop_conn.load(Ordering::Acquire) {
                            match read_frame::<ControlRequest, _>(&mut s).map(|r| match r {
                                ControlRequest::Fenced { request, .. } => *request,
                                other => other,
                            }) {
                                Ok(ControlRequest::GetPlatformInfo) => {
                                    let mut info = make_base_platform_info(77, 0);
                                    info.active_release.platform_digest = [0x61; 32];
                                    info.active_release.catalog_generation = 1;
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::PlatformInfo(Box::new(info)),
                                    );
                                }
                                Ok(ControlRequest::GetSnapshot) => {
                                    let snap = make_base_snapshot(
                                        77,
                                        1,
                                        MotionMode::Standby,
                                        MotionPhase::Idle,
                                    );
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Snapshot(Box::new(snap)),
                                    );
                                }
                                Ok(_) => {
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Accepted { generation: 1 },
                                    );
                                }
                                Err(e)
                                    if e.kind() == std::io::ErrorKind::WouldBlock
                                        || e.kind() == std::io::ErrorKind::TimedOut => {}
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

    let media_srv = std::thread::spawn(move || {
        let stream = media_listener.accept().expect("accept media");
        let _ = stream.set_read_timeout(Some(Duration::from_millis(80)));
        let mut ch = HalMediaChannel::new(stream);
        let HalMediaFrame::HelloReq(hello) = ch.recv_frame().expect("hello") else {
            panic!("expected HelloReq");
        };
        ch.send_frame(&HalMediaFrame::HelloResp(MediaHelloResp {
            protocol_version: HAL_MEDIA_PROTOCOL_VERSION,
            client_boot_id: hello.client_boot_id,
            outcome: MediaHelloOutcome::Accepted(MediaSessionBinding {
                media_boot_id: 91,
                connection_epoch: 1,
                capabilities: MEDIA_CAP_VIDEO_MJPG | MEDIA_CAP_VIDEO_H264,
                platform_digest: hello.platform_digest,
            }),
        }))
        .expect("hello resp");
        let mut seq = 1u64;
        while !stop_c.load(Ordering::Acquire) {
            match ch.recv_frame() {
                Ok(HalMediaFrame::SetCapturePolicy(pol)) => {
                    let applied = !reject_c.load(Ordering::Acquire);
                    let _ = ch.send_frame(&HalMediaFrame::CapturePolicyAck(CapturePolicyAck {
                        capture_gen: pol.capture_gen,
                        purpose_mask: pol.purpose_mask,
                        outcome: if applied {
                            CapturePolicyOutcome::Applied
                        } else {
                            CapturePolicyOutcome::REJECT_UNSUPPORTED_CAPABILITY
                        },
                    }));
                    if applied && pol.purpose_mask != 0 {
                        let hdr = MediaFrameHeader::video(
                            pol.capture_gen,
                            seq,
                            monotonic_ns(),
                            MEDIA_CODEC_MJPEG,
                            320,
                            240,
                            valid_jpeg.len() as u32,
                        )
                        .expect("video hdr");
                        seq += 1;
                        let _ = ch.send_media_frame(&hdr, &valid_jpeg);
                    }
                }
                Ok(_) => {}
                Err(e)
                    if e.kind() == std::io::ErrorKind::WouldBlock
                        || e.kind() == std::io::ErrorKind::TimedOut => {}
                Err(_) => break,
            }
        }
    });

    let release_path = dir.path().join("active-release.bin");
    persist_active_release(
        &release_path,
        &ActiveRelease {
            revision: 1,
            platform_digest: [0x61; 32],
            catalog_digest: [0x22; 32],
            approval_digest: [0xAA; 32],
            catalog_generation: 1,
        },
    )
    .expect("persist");

    let mut opts = TestCtxOptions::minimal(DirectEStopClient::disconnected(None));
    opts.control_socket = Some(core_sock);
    opts.media_socket = Some(media_sock);
    opts.active_release_path = Some(release_path);
    let ctx = build_test_ctx(&dir, opts);
    let addr = spawn_test_http_server(Arc::clone(&ctx)).await;

    // 1. R3-OB-10: Single-field patches merge atomically without overwriting sibling switches!
    let r_rec = raw_http_request(
        addr,
        &post_http_req(
            addr,
            "/api/media/streams",
            "Content-Type: application/json\r\n",
            r#"{"recorder":true}"#,
        ),
    )
    .await;
    assert!(r_rec.starts_with("HTTP/1.1 200"), "got: {r_rec}");
    let r_vis = raw_http_request(
        addr,
        &post_http_req(
            addr,
            "/api/media/streams",
            "Content-Type: application/json\r\n",
            r#"{"ai_vision":true}"#,
        ),
    )
    .await;
    assert!(r_vis.starts_with("HTTP/1.1 200"), "got: {r_vis}");
    let st = ctx.media.streams();
    assert!(
        st.recorder && st.ai_vision && !st.web_preview,
        "R3-OB-10: patching ai_vision must preserve recorder=true"
    );

    // 2. R3-X09: Revoking ai_vision takes effect locally IMMEDIATELY even when hal-media rejects!
    reject_next_policy.store(true, Ordering::Release);
    let r_revoke = raw_http_request(
        addr,
        &post_http_req(
            addr,
            "/api/media/streams",
            "Content-Type: application/json\r\n",
            r#"{"ai_vision":false}"#,
        ),
    )
    .await;
    assert!(r_revoke.starts_with("HTTP/1.1 200"), "got: {r_revoke}");
    assert!(
        !ctx.media.streams().ai_vision,
        "R3-X09: revoked permission MUST remain false locally even on sync rejection!"
    );
    assert!(
        ctx.media.policy_status().pending,
        "R3-X09: policy_status must honestly report pending=true when daemon rejected"
    );
    reject_next_policy.store(false, Ordering::Release);

    // 3. Lean 4-boolean media_capabilities in SSE snapshot!
    let _ = ctx.sampler.refresh();
    ctx.media.refresh_capabilities_and_health([0x61; 32]);
    let sse = build_sse_snapshot_json(&ctx);
    assert_eq!(sse["media_capabilities"]["video"], json!(true));
    assert_eq!(sse["media_capabilities"]["snapshot"], json!(true));
    assert_eq!(sse["media_capabilities"]["audio"], json!(false));
    assert_eq!(sse["media_capabilities"]["host_health"], json!(false));

    // 4. R3-OB-11: Independent background MCAP camera ingest runs with web_preview=false & ai_vision=false!
    let start_body = json!({
        "session_id": "r3_ob11_cam",
        "tracks": [TRACK_BODY_TELEMETRY, TRACK_CAMERA_VIDEO],
    })
    .to_string();
    let r_start = raw_http_request(
        addr,
        &post_http_req(
            addr,
            "/api/recorder/start",
            "Content-Type: application/json\r\n",
            &start_body,
        ),
    )
    .await;
    assert!(r_start.starts_with("HTTP/1.1 200"), "start rec: {r_start}");
    let ingested = ctx
        .media
        .ingest_recorder_camera_frame([0x61; 32])
        .expect("recorder ingest");
    assert!(
        ingested,
        "R3-OB-11: independent recorder camera ingest must capture frame with preview & ai_vision OFF"
    );
    tokio::time::sleep(Duration::from_millis(60)).await;
    let sse_rec = build_sse_snapshot_json(&ctx);
    assert!(
        sse_rec["recorder"]["media_frames"].as_u64().unwrap_or(0) >= 1,
        "R3-OB-11: recorder telemetry must count media_frames: {}",
        sse_rec["recorder"]
    );
    assert!(
        sse_rec["recorder"]["last_media_at_ns"]
            .as_u64()
            .unwrap_or(0)
            > 0,
        "R3-OB-11: recorder telemetry must track last_media_at_ns"
    );

    stop.store(true, Ordering::Release);
    let _ = media_srv.join();
    let _ = core_srv.join();
}

#[test]
fn r3_ob13_sse_hub_clears_cached_frame_with_zero_receivers_and_recovers_publisher() {
    let hub = SseBroadcastHub::new();
    hub.publish(Some(Bytes::from_static(b"{\"slot\":1}")));
    {
        let rx = hub.subscribe();
        assert!(rx.borrow().is_some());
    }
    // Clear while 0 receivers exist: send_replace(None) MUST succeed!
    hub.publish(None);
    let rx2 = hub.subscribe();
    assert!(
        rx2.borrow().is_none(),
        "R3-OB-13: publish(None) with 0 receivers must clear cached SSE snapshot"
    );
    assert!(hub.try_claim_publisher());
    assert!(!hub.try_claim_publisher());
    hub.release_publisher();
    assert!(hub.try_claim_publisher());
}
