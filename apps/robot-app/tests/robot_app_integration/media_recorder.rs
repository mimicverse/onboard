// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Media stream toggles, chunked HAL media transport, and MCAP v0.6.0 recording/preflight tests.

use std::{collections::BTreeMap, io::BufWriter, os::unix::net::UnixListener, time::Duration};

use bytes::Bytes;
use mcap::Writer;
use onboard_hardware_sdk::{
    hal_media::{
        CapturePolicyAck, CapturePolicyOutcome, HAL_MEDIA_PROTOCOL_VERSION, HalMediaChannel,
        HalMediaFrame, HostHealth, MEDIA_CAP_VIDEO_MJPG, MEDIA_CODEC_MJPEG, MediaFrameHeader,
        MediaHelloOutcome, MediaHelloResp, MediaKind, MediaSessionBinding, PURPOSE_AI_VISION,
        PURPOSE_WEB_PREVIEW,
    },
    transport::SeqPacketListener,
};
use onboard_robot_control_sdk::{
    ControlRequest, ControlResponse, MAX_BODY_JOINTS, MotionMode, MotionPhase, read_frame,
    write_frame,
};
use tempfile::TempDir;

use onboard_robot_app::{
    media::MediaStreamToggles,
    recording::{
        ActiveMcapSession, MAX_MEDIA_BUFFER_BYTES, MCAP_SCHEMA_VERSION_V060, MediaSampleRecord,
        PROVENANCE_METADATA_NAME, RecordingProvenance, TelemetrySampleRecord,
        decode_media_record_payload, encode_media_record_payload, inspect_and_validate_v060_mcap,
    },
    safety::estop::DirectEStopClient,
};

use crate::harness::{
    TestCtxOptions, build_test_ctx, make_base_platform_info, make_base_snapshot, post_http_req,
    raw_http_request, spawn_test_http_server,
};

fn default_body_joints() -> Vec<String> {
    (0..MAX_BODY_JOINTS).map(|i| format!("joint_{i}")).collect()
}

fn sample_provenance(session_id: &str, body_joints: Vec<String>) -> RecordingProvenance {
    RecordingProvenance {
        schema_version: MCAP_SCHEMA_VERSION_V060.into(),
        session_id: session_id.into(),
        boot_id: 42,
        binding: "body-boot-42".into(),
        gimbal_binding: "gimbal-gen-3".into(),
        platform_digest_hex: "11".repeat(32),
        body_joints,
        approval_digest_hex: "aa".repeat(32),
        catalog_generation: 2,
        torque_off_at_start: true,
    }
}

#[test]
fn media_stream_toggles_bump_camera_gen_and_isolate_web_preview_from_ai_vision() {
    let mut streams = MediaStreamToggles::default();
    assert!(!streams.allows_purpose(PURPOSE_WEB_PREVIEW));
    assert!(!streams.allows_purpose(PURPOSE_AI_VISION));

    let g1 = streams.update(true, false, true, false, false);
    assert!(g1 > 0);
    assert!(streams.allows_purpose(PURPOSE_WEB_PREVIEW));
    assert!(!streams.allows_purpose(PURPOSE_AI_VISION));

    let g2 = streams.update(false, true, false, false, false);
    assert!(g2 > g1);
    assert!(!streams.allows_purpose(PURPOSE_WEB_PREVIEW));
    assert!(streams.allows_purpose(PURPOSE_AI_VISION));
}

#[test]
fn counterexample_mcap_v060_try_send_backpressure_and_non_v060_reject() {
    let dir = TempDir::new().expect("tmp");
    let prov = sample_provenance("sess-v060", vec!["j0".into(), "j1".into(), "j2".into()]);
    let session = ActiveMcapSession::start(dir.path(), prov).expect("start mcap");
    for i in 0..10u64 {
        assert!(session.try_push_telemetry(TelemetrySampleRecord {
            boot_id: 42,
            original_sample_ns: 1_000_000_000 + i * 20_000_000,
            slot: i + 1,
            generation: 1,
            torque_on_mask: 0,
            unconfirmed_mask: 0,
            ready_off: true,
            joint_valid_mask: 0b111,
            position_rad: [0.01 * i as f32; MAX_BODY_JOINTS],
            velocity_rad_per_s: [0.0; MAX_BODY_JOINTS],
            gimbal_position_rad: [0.0; 3],
            gimbal_stopped: true,
            gimbal_stop_confirmed: true,
            gimbal_sample_ns: 1_000_000_000 + i * 20_000_000,
            gimbal_valid_mask: 0b111,
            gimbal_commanded_rad: [0.0; 3],
            gimbal_uncertainty_rad: [0.0; 3],
            gimbal_fault_code: 0,
            imu_valid: true,
            imu_projected_gravity: [0.0, 0.0, -1.0],
            imu_angular_velocity_rad_per_s: [0.0, 0.0, 0.0],
        }));
    }
    let media_ok = MediaSampleRecord {
        captured_at_ns: 1_000_000_000,
        capture_gen: 77,
        source_seq: 999,
        codec: MEDIA_CODEC_MJPEG,
        width: 640,
        height: 480,
        payload: Bytes::from_static(&[0xFF, 0xD8, 0xFF, 0xD9]),
    };
    let encoded_media = encode_media_record_payload(&media_ok);
    let dec = decode_media_record_payload(&encoded_media).expect("decode media");
    assert_eq!(
        (
            dec.capture_gen,
            dec.source_seq,
            dec.codec,
            dec.width,
            dec.height
        ),
        (77, 999, MEDIA_CODEC_MJPEG, 640, 480)
    );
    assert_eq!(dec.payload, &[0xFF, 0xD8, 0xFF, 0xD9]);
    assert!(session.try_push_media(media_ok));

    let dropped = !session.try_push_media(MediaSampleRecord {
        captured_at_ns: 1_000_000_000,
        capture_gen: 1,
        source_seq: 1,
        codec: MEDIA_CODEC_MJPEG,
        width: 640,
        height: 480,
        payload: Bytes::from(vec![0u8; MAX_MEDIA_BUFFER_BYTES + 1]),
    });
    assert!(dropped);

    let summary = session.finish(true).expect("finish");
    assert_eq!(summary.close_status, "clean");
    assert!(summary.torque_off_proof);
    assert_eq!(summary.telemetry_written, 10);
    assert_eq!(summary.media_dropped, 1);

    let (validated, digests, waypoints) =
        inspect_and_validate_v060_mcap(&summary.file_path, true).expect("validate v0.6.0");
    assert_eq!(validated.schema_version, MCAP_SCHEMA_VERSION_V060);
    assert_eq!(validated.platform_digest_hex, "11".repeat(32));
    assert_eq!(digests.platform_digest, [0x11; 32]);
    assert_eq!(digests.approval_digest, [0xAA; 32]);
    assert_eq!(validated.body_joints, vec!["j0", "j1", "j2"]);
    assert_eq!(waypoints.len(), 10);

    let legacy_path = dir.path().join("legacy-v05.mcap");
    {
        let mut w =
            Writer::new(BufWriter::new(std::fs::File::create(&legacy_path).unwrap())).unwrap();
        let mut meta = BTreeMap::new();
        meta.insert("schema_version".into(), "onboard.mcap.v0.5.0".into());
        w.write_metadata(&mcap::records::Metadata {
            name: PROVENANCE_METADATA_NAME.into(),
            metadata: meta,
        })
        .unwrap();
        w.finish().unwrap();
    }
    assert!(inspect_and_validate_v060_mcap(&legacy_path, false).is_err());
}

#[test]
fn r1_ob09_velocity_and_gap_continuity_validation_over_mutually_valid_axes() {
    let dir = TempDir::new().expect("tmp");

    // 1. High velocity (0.4 rad over 10 ms = 40 rad/s > 12 rad/s) MUST fail closed even though < 0.5 rad!
    let fast_sess = ActiveMcapSession::start(
        dir.path(),
        sample_provenance("fast-jump", vec!["j0".into(), "j1".into()]),
    )
    .expect("start fast");
    let mut p0 = [0.0f32; MAX_BODY_JOINTS];
    let mut p1 = [0.0f32; MAX_BODY_JOINTS];
    p1[0] = 0.40;
    for (slot, (ts, pos)) in [(1_000_000_000u64, p0), (1_010_000_000u64, p1)]
        .into_iter()
        .enumerate()
    {
        assert!(fast_sess.try_push_telemetry(TelemetrySampleRecord {
            boot_id: 42,
            original_sample_ns: ts,
            slot: (slot + 1) as u64,
            generation: 1,
            torque_on_mask: 0,
            unconfirmed_mask: 0,
            ready_off: true,
            joint_valid_mask: 0b11,
            position_rad: pos,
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
        }));
    }
    let fast_sum = fast_sess.finish(true).expect("finish fast");
    let fast_err = inspect_and_validate_v060_mcap(&fast_sum.file_path, true).unwrap_err();
    assert!(
        fast_err.to_string().contains("velocity"),
        "expected velocity continuity error, got: {fast_err}"
    );

    // 2. Excessive sample gap (350 ms > 200 ms) MUST fail closed even with zero joint motion.
    let gap_sess =
        ActiveMcapSession::start(dir.path(), sample_provenance("gap-jump", vec!["j0".into()]))
            .expect("start gap");
    p0[0] = 0.1;
    for (slot, ts) in [1_000_000_000u64, 1_350_000_000u64].into_iter().enumerate() {
        assert!(gap_sess.try_push_telemetry(TelemetrySampleRecord {
            boot_id: 42,
            original_sample_ns: ts,
            slot: (slot + 1) as u64,
            generation: 1,
            torque_on_mask: 0,
            unconfirmed_mask: 0,
            ready_off: true,
            joint_valid_mask: 0b1,
            position_rad: p0,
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
        }));
    }
    let gap_sum = gap_sess.finish(true).expect("finish gap");
    let gap_err = inspect_and_validate_v060_mcap(&gap_sum.file_path, true).unwrap_err();
    assert!(
        gap_err.to_string().contains("sample gap"),
        "expected sample gap error, got: {gap_err}"
    );
}

#[tokio::test]
async fn r1_x13_prepare_playback_verifies_platform_digest_and_body_joints_topology() {
    let dir = TempDir::new().expect("tmp");
    let rec_dir = dir.path().join("recordings");
    let matching = ActiveMcapSession::start(
        &rec_dir,
        sample_provenance("match-play", default_body_joints()),
    )
    .expect("start matching");
    for i in 0..3u64 {
        assert!(matching.try_push_telemetry(TelemetrySampleRecord {
            boot_id: 42,
            original_sample_ns: 1_000_000_000 + i * 20_000_000,
            slot: i + 1,
            generation: 1,
            torque_on_mask: 0,
            unconfirmed_mask: 0,
            ready_off: true,
            joint_valid_mask: 0b111,
            position_rad: [0.02 * i as f32; MAX_BODY_JOINTS],
            velocity_rad_per_s: [0.0; MAX_BODY_JOINTS],
            gimbal_position_rad: [0.0; 3],
            gimbal_stopped: true,
            gimbal_stop_confirmed: true,
            gimbal_sample_ns: 1_000_000_000 + i * 20_000_000,
            gimbal_valid_mask: 0b111,
            gimbal_commanded_rad: [0.0; 3],
            gimbal_uncertainty_rad: [0.0; 3],
            gimbal_fault_code: 0,
            imu_valid: true,
            imu_projected_gravity: [0.0, 0.0, -1.0],
            imu_angular_velocity_rad_per_s: [0.0; 3],
        }));
    }
    let matching_sum = matching.finish(true).expect("finish match");

    // Wrong body_joints order archive must be rejected with 409 playback_topology_mismatch.
    let mut swapped_joints = default_body_joints();
    swapped_joints.swap(0, 1);
    let wrong_topo =
        ActiveMcapSession::start(&rec_dir, sample_provenance("wrong-topo", swapped_joints))
            .expect("start wrong");
    assert!(wrong_topo.try_push_telemetry(TelemetrySampleRecord {
        boot_id: 42,
        original_sample_ns: 1_000_000_000,
        slot: 1,
        generation: 1,
        torque_on_mask: 0,
        unconfirmed_mask: 0,
        ready_off: true,
        joint_valid_mask: 0b111,
        position_rad: [0.0; MAX_BODY_JOINTS],
        velocity_rad_per_s: [0.0; MAX_BODY_JOINTS],
        gimbal_position_rad: [0.0; 3],
        gimbal_stopped: true,
        gimbal_stop_confirmed: true,
        gimbal_sample_ns: 1_000_000_000,
        gimbal_valid_mask: 0b111,
        gimbal_commanded_rad: [0.0; 3],
        gimbal_uncertainty_rad: [0.0; 3],
        gimbal_fault_code: 0,
        imu_valid: true,
        imu_projected_gravity: [0.0, 0.0, -1.0],
        imu_angular_velocity_rad_per_s: [0.0; 3],
    }));
    let wrong_sum = wrong_topo.finish(true).expect("finish wrong");

    let core_sock = dir.path().join("control.sock");
    let listener = UnixListener::bind(&core_sock).expect("bind core");
    let srv = std::thread::spawn(move || {
        let mut prepared = false;
        while !prepared {
            let (mut stream, _) = listener.accept().expect("accept");
            while !prepared {
                let Ok(req) = read_frame::<ControlRequest, _>(&mut stream) else {
                    break;
                };
                let inner_req = match req {
                    ControlRequest::Fenced { request, .. } => *request,
                    other => other,
                };
                let resp = match inner_req {
                    ControlRequest::GetPlatformInfo => {
                        ControlResponse::PlatformInfo(Box::new(make_base_platform_info(1, 0)))
                    }
                    ControlRequest::GetSnapshot => ControlResponse::Snapshot(Box::new(
                        make_base_snapshot(1, 1, MotionMode::Standby, MotionPhase::Idle),
                    )),
                    ControlRequest::PreparePlayback {
                        platform_digest,
                        approval_digest,
                        catalog_generation,
                        waypoints,
                        kp_scale: None,
                        kd_scale: None,
                    } => {
                        assert_eq!(platform_digest, [0x11; 32]);
                        assert_eq!(approval_digest, [0xAA; 32]);
                        assert_eq!(catalog_generation, 2);
                        assert_eq!(waypoints.len(), 3);
                        prepared = true;
                        ControlResponse::PlaybackPrepared {
                            boot_id: 1,
                            handle_id: 99,
                            waypoint_count: waypoints.len(),
                            trajectory_digest: "bb".repeat(32),
                        }
                    }
                    other => panic!("unexpected req: {other:?}"),
                };
                write_frame(&mut stream, &resp).expect("write");
            }
        }
    });

    let mut opts = TestCtxOptions::minimal(DirectEStopClient::disconnected(None));
    opts.control_socket = Some(core_sock);
    let ctx = build_test_ctx(&dir, opts);
    let addr = spawn_test_http_server(ctx).await;

    let bad_body = format!(r#"{{"path":"{}"}}"#, wrong_sum.file_path.display());
    let bad_resp = raw_http_request(
        addr,
        &post_http_req(
            addr,
            "/api/recorder/prepare-playback",
            "Content-Type: application/json\r\n",
            &bad_body,
        ),
    )
    .await;
    assert!(
        bad_resp.starts_with("HTTP/1.1 409") && bad_resp.contains("playback_topology_mismatch"),
        "expected 409 playback_topology_mismatch, got: {bad_resp}"
    );

    let ok_body = format!(r#"{{"path":"{}"}}"#, matching_sum.file_path.display());
    let ok_resp = raw_http_request(
        addr,
        &post_http_req(
            addr,
            "/api/recorder/prepare-playback",
            "Content-Type: application/json\r\n",
            &ok_body,
        ),
    )
    .await;
    assert!(
        ok_resp.starts_with("HTTP/1.1 200 OK") && ok_resp.contains(r#""handle_id":99"#),
        "expected 200 handle_id=99, got: {ok_resp}"
    );
    srv.join().expect("join core srv");
}

#[test]
fn p0_2_unified_hal_media_sock_chunked_jpeg_roundtrip() {
    let dir = TempDir::new().expect("tmp");
    let media_sock = dir.path().join("hal-media.sock");
    let listener = SeqPacketListener::bind(&media_sock, 0o600).expect("bind hal-media");

    let expected_jpeg: Vec<u8> = (0..40_000u32).map(|i| (i % 251) as u8).collect();
    let expected_clone = expected_jpeg.clone();
    let (done_tx, done_rx) = std::sync::mpsc::channel::<()>();
    let srv = std::thread::spawn(move || {
        let stream = listener.accept().expect("accept");
        let mut ch = HalMediaChannel::new(stream);
        let HalMediaFrame::HelloReq(hello) = ch.recv_frame().expect("hello") else {
            panic!("expected HelloReq");
        };
        assert_eq!(hello.requested_capabilities, 0);
        ch.send_frame(&HalMediaFrame::HelloResp(MediaHelloResp {
            protocol_version: HAL_MEDIA_PROTOCOL_VERSION,
            client_boot_id: hello.client_boot_id,
            outcome: MediaHelloOutcome::Accepted(MediaSessionBinding {
                media_boot_id: 99,
                connection_epoch: 1,
                capabilities: MEDIA_CAP_VIDEO_MJPG,
                platform_digest: hello.platform_digest,
            }),
        }))
        .expect("send hello resp");
        // Simulate unsolicited periodic HostHealth packets queued on hal-media.sock before capture.
        for seq in 0..8u64 {
            ch.send_frame(&HalMediaFrame::HostHealth(HostHealth {
                sampled_at_ns: 1_000 + seq,
                cpu_temp_milli_c: 45_000,
                cpu_usage_permille: 120,
                mem_used_mib: 1024,
                mem_total_mib: 8192,
                disk_free_mib: 10_000,
                wifi_rssi_dbm: -42,
                stale: false,
                missing_mask: 0,
                audio_playback_xruns: 0,
                audio_capture_xruns: 0,
                aec_mode: 1,
                video_fps_deci: 150,
                video_dropped_frames: 0,
            }))
            .expect("send unsolicited HostHealth");
        }
        let HalMediaFrame::SetCapturePolicy(pol) = ch.recv_frame().expect("policy 1") else {
            panic!("expected SetCapturePolicy");
        };
        ch.send_frame(&HalMediaFrame::CapturePolicyAck(CapturePolicyAck {
            capture_gen: pol.capture_gen,
            purpose_mask: pol.purpose_mask,
            outcome: CapturePolicyOutcome::Applied,
        }))
        .expect("send policy ack");
        // Stream unsolicited chunked VideoFrame immediately after policy apply (P1-9: no second
        // SetCapturePolicy polling frame is sent per fetch!).
        let hdr = MediaFrameHeader {
            kind: MediaKind::VideoFrame,
            capture_gen: pol.capture_gen,
            source_seq: 7,
            captured_at_ns: 123_456_789,
            codec: MEDIA_CODEC_MJPEG,
            width: 320,
            height: 240,
            sample_rate_hz: 0,
            channels: 0,
            payload_len: expected_clone.len() as u32,
        };
        ch.send_media_frame(&hdr, &expected_clone)
            .expect("send chunked media frame");
        let _ = done_rx.recv_timeout(Duration::from_secs(2));
    });

    let mut opts = TestCtxOptions::minimal(DirectEStopClient::disconnected(None));
    opts.media_socket = Some(media_sock);
    let ctx = build_test_ctx(&dir, opts);
    assert_eq!(ctx.resolved_platform_digest(), [0u8; 32]);
    let streams = ctx
        .media
        .update_streams([0x42; 32], true, true, false, false, false);
    let frame = ctx
        .media
        .fetch_authorized_snapshot([0x42; 32], false)
        .expect("fetch over hal-media.sock");
    let _ = done_tx.send(());
    srv.join().expect("server join");

    assert_eq!(frame.capture_gen, streams.camera_gen);
    assert_eq!(frame.source_seq, 7);
    assert_eq!(frame.codec, MEDIA_CODEC_MJPEG);
    assert_eq!(frame.payload, expected_jpeg);
}

#[tokio::test]
async fn p0_3_authority_stale_agent_disconnect_and_p1_3_recorder_path_traversal_fail_closed() {
    let dir = TempDir::new().expect("tmp");
    let ctx = build_test_ctx(
        &dir,
        TestCtxOptions::minimal(DirectEStopClient::disconnected(None)),
    );

    // P0-3: stale session disconnect (id=1) MUST NOT clobber newer connected session (id=2).
    let (ep1, _, _) = ctx.authority.on_agent_connected(1);
    let (ep2, _, _) = ctx.authority.on_agent_connected(2);
    assert!(ep2 > ep1);
    let (ep_stale, _, _) = ctx.authority.on_agent_connected(1);
    assert_eq!(
        ep_stale, ep2,
        "stale session_id <= last_connected_id must be ignored"
    );
    ctx.authority.on_agent_disconnected(1);
    assert!(
        ctx.authority.is_agent_connected(),
        "old session disconnect must not drop newer active session"
    );
    ctx.authority.on_agent_disconnected(2);
    assert!(!ctx.authority.is_agent_connected());

    // P1-3: recorder start rejects traversal session_ids, and inspect/prepare-playback reject
    // paths outside recordings_dir or non-.mcap files fail-closed.
    let outside_mcap = dir.path().join("outside.mcap");
    std::fs::write(&outside_mcap, b"not inside recordings").expect("write outside mcap");
    std::fs::create_dir_all(&ctx.recordings_dir).expect("mkdir recordings_dir");
    let inside_txt = ctx.recordings_dir.join("notes.txt");
    std::fs::write(&inside_txt, b"plain text").expect("write inside txt");

    let addr = spawn_test_http_server(std::sync::Arc::clone(&ctx)).await;
    for bad_id in ["../escape", "a/b", "a\\b", ".hidden", "bad name"] {
        let req = post_http_req(
            addr,
            "/api/recorder/start",
            "",
            &serde_json::json!({ "session_id": bad_id }).to_string(),
        );
        let resp = raw_http_request(addr, &req).await;
        assert!(
            resp.starts_with("HTTP/1.1 400"),
            "session_id {bad_id:?} must be rejected 400, got: {resp}"
        );
    }
    for (endpoint, bad_path) in [
        (
            "/api/recorder/inspect",
            outside_mcap.to_string_lossy().into_owned(),
        ),
        (
            "/api/recorder/prepare-playback",
            outside_mcap.to_string_lossy().into_owned(),
        ),
        (
            "/api/recorder/inspect",
            inside_txt.to_string_lossy().into_owned(),
        ),
        ("/api/recorder/inspect", "../outside.mcap".to_owned()),
    ] {
        let req = post_http_req(
            addr,
            endpoint,
            "",
            &serde_json::json!({ "path": bad_path }).to_string(),
        );
        let resp = raw_http_request(addr, &req).await;
        assert!(
            resp.starts_with("HTTP/1.1 400") || resp.starts_with("HTTP/1.1 403"),
            "{endpoint} must reject {bad_path:?}, got: {resp}"
        );
    }
}
