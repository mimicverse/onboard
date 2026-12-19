// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Integration tests for `sim-mediad` covering the lean `HWI` `hal_media` contract.

use std::{
    fs,
    sync::{Arc, Mutex},
    thread,
    time::{Duration, Instant},
};

use onboard_hardware_sdk::{
    clock::monotonic_ns,
    hal_media::{
        CapturePolicyOutcome, FlushPlaybackReq, HAL_MEDIA_PROTOCOL_VERSION,
        HOST_HEALTH_MISSING_CPU_TEMP, HOST_HEALTH_MISSING_CPU_USAGE, HOST_HEALTH_MISSING_WIFI_RSSI,
        HalMediaChannel, HalMediaFrame, MEDIA_CAP_AUDIO_CAPTURE, MEDIA_CAP_VIDEO_H264,
        MEDIA_CAP_VIDEO_MJPG, MEDIA_CAP_VIDEO_NV12, MEDIA_CODEC_PCM_S16LE, MediaFrameHeader,
        MediaHelloOutcome, MediaHelloReq, PURPOSE_AI_VISION, PURPOSE_MONITOR_AUDIO,
        PURPOSE_RECORDER, PURPOSE_WEB_PREVIEW, SetCapturePolicy,
    },
    transport::SeqPacketStream,
};
use onboard_sim_mediad::{
    egl_worker::{EglCameraConfig, EglRenderCadence, EglWorker, WorkerCmd},
    jpeg_encoder::{FfmpegJpegEncoder, jpeg_quality_to_qscale, read_one_jpeg_frame},
    server::serve_media_peer,
    state::{MediaReply, SIM_MEDIA_BASE_CAPS, SIM_MEDIA_CAPS, SimMediaState},
};
use onboard_sim_mujoco::{
    MUJOCO_LIB_ENV, MjSpec, MujocoRuntime, PoseSocketServer, probe_mujoco_lib_path,
};
use tempfile::TempDir;

/// Test-only minimal valid 16x16 JFIF fixture.
const TEST_JPEG_FIXTURE: &[u8] = &[
    0xFF, 0xD8, 0xFF, 0xE0, 0x00, 0x10, 0x4A, 0x46, 0x49, 0x46, 0x00, 0x01, 0x02, 0x00, 0x00, 0x01,
    0x00, 0x01, 0x00, 0x00, 0xFF, 0xDB, 0x00, 0x43, 0x00, 0x08, 0x14, 0x14, 0x17, 0x14, 0x17, 0x1B,
    0x1B, 0x1B, 0x1B, 0x1B, 0x1B, 0x20, 0x1E, 0x20, 0x21, 0x21, 0x21, 0x20, 0x20, 0x20, 0x20, 0x21,
    0x21, 0x21, 0x24, 0x24, 0x24, 0x2A, 0x2A, 0x2A, 0x24, 0x24, 0x24, 0x21, 0x21, 0x24, 0x24, 0x28,
    0x28, 0x2A, 0x2A, 0x2E, 0x2F, 0x2E, 0x2B, 0x2B, 0x2A, 0x2B, 0x2F, 0x2F, 0x32, 0x32, 0x32, 0x3C,
    0x3C, 0x39, 0x39, 0x46, 0x46, 0x48, 0x56, 0x56, 0x67, 0xFF, 0xC0, 0x00, 0x11, 0x08, 0x00, 0x10,
    0x00, 0x10, 0x03, 0x01, 0x22, 0x00, 0x02, 0x11, 0x00, 0x03, 0x11, 0x00, 0xFF, 0xDA, 0x00, 0x0C,
    0x03, 0x01, 0x00, 0x02, 0x11, 0x03, 0x11, 0x00, 0x3F, 0x00, 0x8F, 0x00, 0xA4, 0x2F, 0xFF, 0xD9,
];

fn store_rendered_jpeg_for_gen(
    media: &mut SimMediaState,
    expected_capture_gen: u64,
    width: u16,
    height: u16,
    sampled_ns: u64,
    jpeg_bytes: Vec<u8>,
) -> bool {
    let Some(mut token) = media.current_render_token() else {
        return false;
    };
    token.capture_gen = expected_capture_gen;
    media.store_rendered_jpeg(token, width, height, sampled_ns, jpeg_bytes)
}

#[test]
fn binds_only_platform_digest_refuses_fake_jpeg_and_reports_honest_health_and_flush() {
    let mut media = SimMediaState::new(7, [0xAA; 32]);
    let now = monotonic_ns();

    let bad = media.handle_hello(&MediaHelloReq {
        protocol_version: HAL_MEDIA_PROTOCOL_VERSION,
        client_boot_id: 9,
        requested_capabilities: SIM_MEDIA_CAPS,
        platform_digest: [0xBB; 32],
    });
    assert_eq!(bad.outcome, MediaHelloOutcome::REJECT_PLATFORM_MISMATCH);

    let ok = media.handle_hello(&MediaHelloReq {
        protocol_version: HAL_MEDIA_PROTOCOL_VERSION,
        client_boot_id: 9,
        requested_capabilities: SIM_MEDIA_CAPS,
        platform_digest: [0xAA; 32],
    });
    assert!(ok.outcome.is_accepted());

    let ack = media.apply_capture_policy(SetCapturePolicy {
        capture_gen: 5,
        purpose_mask: PURPOSE_WEB_PREVIEW | PURPOSE_AI_VISION | PURPOSE_RECORDER,
    });
    assert_eq!(ack.outcome, CapturePolicyOutcome::Applied);
    assert_eq!(ack.capture_gen, 5);
    assert!(media.current_video_frame().is_none());

    assert!(store_rendered_jpeg_for_gen(
        &mut media,
        5,
        320,
        240,
        now,
        TEST_JPEG_FIXTURE.to_vec()
    ));
    let ack = media.apply_capture_policy(SetCapturePolicy {
        capture_gen: 5,
        purpose_mask: PURPOSE_RECORDER,
    });
    assert_eq!(ack.outcome, CapturePolicyOutcome::Applied);
    assert!(ack.capture_gen == 5 && ack.purpose_mask == PURPOSE_RECORDER);
    // Changing video purpose mask bumps video_auth_seq, invalidating pre-change frames.
    assert!(media.current_video_frame().is_none());
    assert!(store_rendered_jpeg_for_gen(
        &mut media,
        5,
        320,
        240,
        now + 1,
        TEST_JPEG_FIXTURE.to_vec()
    ));
    let (frame_hdr, frame_bytes) = media
        .current_video_frame()
        .expect("expected VideoFrame for PURPOSE_RECORDER after real render");
    assert_eq!(frame_hdr.capture_gen, 5);
    assert_eq!((frame_hdr.width, frame_hdr.height), (320, 240));
    assert_eq!(frame_hdr.payload_len, TEST_JPEG_FIXTURE.len() as u32);
    assert!(frame_bytes.starts_with(&[0xFF, 0xD8, 0xFF, 0xE0]));
    assert!(frame_bytes.ends_with(&[0xFF, 0xD9]));

    let (srv_stream, cli_stream) = SeqPacketStream::pair().expect("seqpacket pair");
    let mut srv_ch = HalMediaChannel::new(srv_stream);
    let mut cli_ch = HalMediaChannel::new(cli_stream);
    let expected_bytes = frame_bytes.clone();
    let handle = thread::spawn(move || {
        srv_ch
            .send_media_frame(&frame_hdr, &frame_bytes)
            .expect("send_media_frame");
    });
    let recvd_hdr = match cli_ch.recv_frame().expect("recv header") {
        HalMediaFrame::MediaFrameHeader(h) => h,
        other => panic!("unexpected frame: {other:?}"),
    };
    assert_eq!(recvd_hdr.payload_len, expected_bytes.len() as u32);
    let recvd_bytes = cli_ch
        .recv_media_payload(1024 * 1024)
        .expect("recv_media_payload");
    handle.join().expect("join");
    assert_eq!(recvd_bytes.as_slice(), expected_bytes.as_ref());

    let flush = media.handle_frame(HalMediaFrame::FlushPlaybackReq(FlushPlaybackReq {
        flush_gen: 3,
    }));
    assert!(matches!(
        flush,
        Some(MediaReply::Control(HalMediaFrame::FlushPlaybackResp(r)))
            if r.request_accepted && !r.hardware_stopped && r.flushed_gen == 3
    ));

    let health = media.sample_host_health();
    if (health.missing_mask & HOST_HEALTH_MISSING_CPU_TEMP) != 0 {
        assert_eq!(health.cpu_temp_milli_c, 0);
    }
    if (health.missing_mask & HOST_HEALTH_MISSING_CPU_USAGE) != 0 {
        assert_eq!(health.cpu_usage_permille, 0);
    }
    if (health.missing_mask & HOST_HEALTH_MISSING_WIFI_RSSI) != 0 {
        assert_eq!(health.wifi_rssi_dbm, 0);
    }
}

#[test]
fn rejects_unsupported_capabilities_second_session_and_stale_generation_frames() {
    let mut media = SimMediaState::new(11, [0xAA; 32]);
    let now = monotonic_ns();

    for bad_cap in [
        MEDIA_CAP_VIDEO_H264,
        MEDIA_CAP_VIDEO_NV12,
        MEDIA_CAP_AUDIO_CAPTURE,
        SIM_MEDIA_CAPS | MEDIA_CAP_VIDEO_H264,
    ] {
        let rej = media.handle_hello(&MediaHelloReq {
            protocol_version: HAL_MEDIA_PROTOCOL_VERSION,
            client_boot_id: 1,
            requested_capabilities: bad_cap,
            platform_digest: [0xAA; 32],
        });
        assert_eq!(rej.outcome, MediaHelloOutcome::REJECT_CAPABILITY_MISSING);
    }

    assert!(
        media
            .handle_hello(&MediaHelloReq {
                protocol_version: HAL_MEDIA_PROTOCOL_VERSION,
                client_boot_id: 2,
                requested_capabilities: SIM_MEDIA_CAPS,
                platform_digest: [0xAA; 32],
            })
            .outcome
            .is_accepted()
    );

    let busy = media.handle_hello(&MediaHelloReq {
        protocol_version: HAL_MEDIA_PROTOCOL_VERSION,
        client_boot_id: 3,
        requested_capabilities: SIM_MEDIA_CAPS,
        platform_digest: [0xAA; 32],
    });
    assert_eq!(busy.outcome, MediaHelloOutcome::REJECT_PEER_BUSY);

    assert!(
        media
            .apply_capture_policy(SetCapturePolicy {
                capture_gen: 5,
                purpose_mask: PURPOSE_WEB_PREVIEW,
            })
            .outcome
            .is_applied()
    );
    assert!(store_rendered_jpeg_for_gen(
        &mut media,
        5,
        320,
        240,
        now,
        TEST_JPEG_FIXTURE.to_vec()
    ));
    assert!(media.latest_frame.is_some());

    let advanced_ack = media.apply_capture_policy(SetCapturePolicy {
        capture_gen: 6,
        purpose_mask: PURPOSE_WEB_PREVIEW,
    });
    assert!(advanced_ack.outcome.is_applied() && advanced_ack.capture_gen == 6);
    assert!(media.current_video_frame().is_none());
    assert!(media.latest_frame.is_none());

    let stale_ack = media.apply_capture_policy(SetCapturePolicy {
        capture_gen: 5,
        purpose_mask: PURPOSE_WEB_PREVIEW,
    });
    assert_eq!(
        stale_ack.outcome,
        CapturePolicyOutcome::REJECT_STALE_GENERATION
    );

    let unsupported_ack = media.apply_capture_policy(SetCapturePolicy {
        capture_gen: 7,
        purpose_mask: PURPOSE_MONITOR_AUDIO,
    });
    assert_eq!(
        unsupported_ack.outcome,
        CapturePolicyOutcome::REJECT_UNSUPPORTED_CAPABILITY
    );

    assert!(!store_rendered_jpeg_for_gen(
        &mut media,
        5,
        320,
        240,
        now + 15,
        TEST_JPEG_FIXTURE.to_vec()
    ));
    assert!(media.latest_frame.is_none());

    assert!(store_rendered_jpeg_for_gen(
        &mut media,
        6,
        320,
        240,
        now + 20,
        TEST_JPEG_FIXTURE.to_vec()
    ));
    media.on_client_disconnected();
    assert!(!media.client_connected);
    assert!(!media.camera_capture_enabled());
    assert!(media.latest_frame.is_none());

    let reconnect = media.handle_hello(&MediaHelloReq {
        protocol_version: HAL_MEDIA_PROTOCOL_VERSION,
        client_boot_id: 4,
        requested_capabilities: SIM_MEDIA_CAPS,
        platform_digest: [0xAA; 32],
    });
    assert!(reconnect.outcome.is_accepted());
    let fresh_ack = media.apply_capture_policy(SetCapturePolicy {
        capture_gen: 1,
        purpose_mask: PURPOSE_WEB_PREVIEW,
    });
    assert!(fresh_ack.outcome.is_applied());
    assert_eq!(fresh_ack.capture_gen, 1);

    let mut uid_gated = SimMediaState::new(12, [0xAA; 32]).with_allowed_uid(Some(1000));
    let bad_uid = uid_gated.handle_hello_with_peer_uid(
        &MediaHelloReq {
            protocol_version: HAL_MEDIA_PROTOCOL_VERSION,
            client_boot_id: 5,
            requested_capabilities: SIM_MEDIA_CAPS,
            platform_digest: [0xAA; 32],
        },
        Some(2000),
    );
    assert_eq!(bad_uid.outcome, MediaHelloOutcome::REJECT_UNAUTHORIZED_PEER);
}

#[test]
fn same_client_high_water_capture_gen_and_render_token_guards() {
    let mut media = SimMediaState::new(99, [0xAA; 32]);
    let now = monotonic_ns();
    let client_a = 12345u128;

    assert!(
        media
            .handle_hello(&MediaHelloReq {
                protocol_version: HAL_MEDIA_PROTOCOL_VERSION,
                client_boot_id: client_a,
                requested_capabilities: SIM_MEDIA_CAPS,
                platform_digest: [0xAA; 32],
            })
            .outcome
            .is_accepted()
    );
    assert!(
        media
            .apply_capture_policy(SetCapturePolicy {
                capture_gen: 8,
                purpose_mask: PURPOSE_WEB_PREVIEW,
            })
            .outcome
            .is_applied()
    );
    let token_before_disable = media.current_render_token().expect("render token");

    // Same-gen widening (WEB_PREVIEW -> WEB_PREVIEW | AI_VISION) MUST be rejected!
    assert_eq!(
        media
            .apply_capture_policy(SetCapturePolicy {
                capture_gen: 8,
                purpose_mask: PURPOSE_WEB_PREVIEW | PURPOSE_AI_VISION,
            })
            .outcome,
        CapturePolicyOutcome::REJECT_STALE_GENERATION
    );
    // Cache a preview frame under gen=8 WEB_PREVIEW.
    assert!(media.store_rendered_jpeg(
        token_before_disable,
        320,
        240,
        now + 1,
        TEST_JPEG_FIXTURE.to_vec()
    ));
    assert!(media.current_video_frame().is_some());

    // Same-gen shrink to 0 succeeds and invalidates cached frame; same-gen on->off->on MUST fail!
    assert!(
        media
            .apply_capture_policy(SetCapturePolicy {
                capture_gen: 8,
                purpose_mask: 0,
            })
            .outcome
            .is_applied()
    );
    assert!(media.current_video_frame().is_none());
    assert_eq!(
        media
            .apply_capture_policy(SetCapturePolicy {
                capture_gen: 8,
                purpose_mask: PURPOSE_WEB_PREVIEW,
            })
            .outcome,
        CapturePolicyOutcome::REJECT_STALE_GENERATION
    );

    // Advancing to gen=9 with WEB_PREVIEW succeeds; stale gen=8 render token is rejected.
    assert!(
        media
            .apply_capture_policy(SetCapturePolicy {
                capture_gen: 9,
                purpose_mask: PURPOSE_WEB_PREVIEW,
            })
            .outcome
            .is_applied()
    );
    assert!(!media.store_rendered_jpeg(
        token_before_disable,
        320,
        240,
        now + 3,
        TEST_JPEG_FIXTURE.to_vec()
    ));
    let preview_token = media.current_render_token().expect("preview token");
    assert!(media.store_rendered_jpeg(
        preview_token,
        320,
        240,
        now + 4,
        TEST_JPEG_FIXTURE.to_vec()
    ));
    assert!(media.current_video_frame().is_some());

    // A1 privacy test: enabling AI_VISION at gen=10 bumps video_auth_seq so pre-AI preview frame
    // can NEVER leak after AI_VISION is enabled!
    assert!(
        media
            .apply_capture_policy(SetCapturePolicy {
                capture_gen: 10,
                purpose_mask: PURPOSE_WEB_PREVIEW | PURPOSE_AI_VISION,
            })
            .outcome
            .is_applied()
    );
    assert!(media.current_video_frame().is_none());
    assert!(!media.store_rendered_jpeg(
        preview_token,
        320,
        240,
        now + 5,
        TEST_JPEG_FIXTURE.to_vec()
    ));
    let ai_token = media.current_render_token().expect("ai token");
    assert!(media.store_rendered_jpeg(ai_token, 320, 240, now + 6, TEST_JPEG_FIXTURE.to_vec()));
    assert!(media.current_video_frame().is_some());

    media.on_client_disconnected();
    assert!(
        media
            .handle_hello(&MediaHelloReq {
                protocol_version: HAL_MEDIA_PROTOCOL_VERSION,
                client_boot_id: client_a,
                requested_capabilities: SIM_MEDIA_CAPS,
                platform_digest: [0xAA; 32],
            })
            .outcome
            .is_accepted()
    );
    assert!(!media.camera_capture_enabled());
    // Same-client reconnect MUST advance capture_gen strictly past high-water (10).
    for stale_gen in [9u64, 10u64] {
        assert_eq!(
            media
                .apply_capture_policy(SetCapturePolicy {
                    capture_gen: stale_gen,
                    purpose_mask: PURPOSE_WEB_PREVIEW,
                })
                .outcome,
            CapturePolicyOutcome::REJECT_STALE_GENERATION
        );
    }
    assert!(
        media
            .apply_capture_policy(SetCapturePolicy {
                capture_gen: 11,
                purpose_mask: PURPOSE_WEB_PREVIEW,
            })
            .outcome
            .is_applied()
    );
    assert!(!media.store_rendered_jpeg(ai_token, 320, 240, now + 13, TEST_JPEG_FIXTURE.to_vec()));
}

#[test]
fn honest_caps_nonblocking_policy_ack_async_push_payload_drain_and_oversized_sync() {
    // 1. Honest caps when EGL worker unavailable: MEDIA_CAP_VIDEO_MJPG is zeroed and video fails.
    let mut no_egl = SimMediaState::new(301, [0xDD; 32]).with_capabilities(SIM_MEDIA_BASE_CAPS);
    assert_eq!(
        no_egl
            .handle_hello(&MediaHelloReq {
                protocol_version: HAL_MEDIA_PROTOCOL_VERSION,
                client_boot_id: 1,
                requested_capabilities: MEDIA_CAP_VIDEO_MJPG,
                platform_digest: [0xDD; 32],
            })
            .outcome,
        MediaHelloOutcome::REJECT_CAPABILITY_MISSING
    );
    assert!(
        no_egl
            .handle_hello(&MediaHelloReq {
                protocol_version: HAL_MEDIA_PROTOCOL_VERSION,
                client_boot_id: 1,
                requested_capabilities: SIM_MEDIA_BASE_CAPS,
                platform_digest: [0xDD; 32],
            })
            .outcome
            .is_accepted()
    );
    assert_eq!(
        no_egl
            .apply_capture_policy(SetCapturePolicy {
                capture_gen: 1,
                purpose_mask: PURPOSE_WEB_PREVIEW,
            })
            .outcome,
        CapturePolicyOutcome::REJECT_UNSUPPORTED_CAPABILITY
    );

    // 2. Non-blocking CapturePolicyAck + async JPEG push + unexpected client MediaFrameHeader drain.
    let state = Arc::new(Mutex::new(SimMediaState::new(302, [0xEE; 32])));
    let (egl_tx, egl_rx) = std::sync::mpsc::channel::<WorkerCmd>();
    let (srv_stream, cli_stream) = SeqPacketStream::pair().expect("seqpacket pair");
    let srv_state = Arc::clone(&state);
    let srv_handle = thread::spawn(move || serve_media_peer(srv_stream, srv_state, Some(egl_tx)));

    let _ = cli_stream.set_read_timeout(Some(Duration::from_secs(2)));
    let mut cli = HalMediaChannel::new(cli_stream);
    cli.send_frame(&HalMediaFrame::HelloReq(MediaHelloReq {
        protocol_version: HAL_MEDIA_PROTOCOL_VERSION,
        client_boot_id: 77,
        requested_capabilities: SIM_MEDIA_CAPS,
        platform_digest: [0xEE; 32],
    }))
    .expect("hello");
    assert!(matches!(
        cli.recv_frame().expect("hello resp"),
        HalMediaFrame::HelloResp(r) if r.outcome.is_accepted()
    ));

    // SetCapturePolicy MUST return CapturePolicyAck immediately even with no EGL thread consuming egl_rx!
    let t0 = Instant::now();
    cli.send_frame(&HalMediaFrame::SetCapturePolicy(SetCapturePolicy {
        capture_gen: 1,
        purpose_mask: PURPOSE_AI_VISION,
    }))
    .expect("set policy");
    let ack = loop {
        match cli.recv_frame().expect("recv ack") {
            HalMediaFrame::CapturePolicyAck(a) => break a,
            HalMediaFrame::HostHealth(_) => continue,
            other => panic!("unexpected frame: {other:?}"),
        }
    };
    assert_eq!(ack.outcome, CapturePolicyOutcome::Applied);
    assert!(
        t0.elapsed() < Duration::from_millis(150),
        "CapturePolicyAck must be non-blocking, took {:?}",
        t0.elapsed()
    );
    assert!(matches!(egl_rx.try_recv(), Ok(WorkerCmd::WakeRender(None))));

    // Switching AI_VISION -> WEB_PREVIEW (gen=2) wakes GL thread immediately for cadence shortening!
    cli.send_frame(&HalMediaFrame::SetCapturePolicy(SetCapturePolicy {
        capture_gen: 2,
        purpose_mask: PURPOSE_WEB_PREVIEW,
    }))
    .expect("set web preview");
    loop {
        match cli.recv_frame().expect("recv ack 2") {
            HalMediaFrame::CapturePolicyAck(a) => {
                assert_eq!(a.outcome, CapturePolicyOutcome::Applied);
                break;
            }
            HalMediaFrame::HostHealth(_) => continue,
            other => panic!("unexpected frame: {other:?}"),
        }
    }
    assert!(matches!(egl_rx.try_recv(), Ok(WorkerCmd::WakeRender(None))));

    // Storing a rendered JPEG wakes serve_media_peer asynchronously and pushes the frame!
    {
        let mut g = state.lock().unwrap();
        let tok = g.current_render_token().expect("token");
        assert!(g.store_rendered_jpeg(tok, 16, 16, 999_000, TEST_JPEG_FIXTURE.to_vec()));
    }
    let pushed_hdr = loop {
        match cli.recv_frame().expect("recv pushed frame") {
            HalMediaFrame::MediaFrameHeader(h) => break h,
            HalMediaFrame::HostHealth(_) => continue,
            other => panic!("unexpected frame: {other:?}"),
        }
    };
    assert_eq!(pushed_hdr.capture_gen, 2);
    let pushed_bytes = cli.recv_media_payload(64 * 1024).expect("recv payload");
    assert_eq!(pushed_bytes.as_slice(), TEST_JPEG_FIXTURE);

    // Unexpected client MediaFrameHeader + payload is drained cleanly without desynchronizing peer!
    let dummy_audio = [0u8; 64];
    let dummy_hdr = MediaFrameHeader::playback_audio(
        1,
        1,
        1_000,
        MEDIA_CODEC_PCM_S16LE,
        16_000,
        1,
        dummy_audio.len() as u32,
    )
    .expect("playback hdr");
    cli.send_media_frame(&dummy_hdr, &dummy_audio)
        .expect("send unexpected media");
    cli.send_frame(&HalMediaFrame::FlushPlaybackReq(FlushPlaybackReq {
        flush_gen: 9,
    }))
    .expect("flush after unexpected media");
    loop {
        match cli.recv_frame().expect("recv flush resp") {
            HalMediaFrame::FlushPlaybackResp(r) => {
                assert_eq!(r.flushed_gen, 9);
                break;
            }
            HalMediaFrame::HostHealth(_) => continue,
            other => panic!("unexpected frame: {other:?}"),
        }
    }
    drop(cli);
    srv_handle.join().expect("serve_media_peer join");

    // 3. Oversized JPEG drains cleanly through EOI so the next JPEG frame on the same stream parses!
    let mut stream_bytes = Vec::new();
    stream_bytes.extend_from_slice(TEST_JPEG_FIXTURE);
    stream_bytes.extend_from_slice(TEST_JPEG_FIXTURE);
    let mut cursor = std::io::BufReader::new(stream_bytes.as_slice());
    assert!(read_one_jpeg_frame(&mut cursor, TEST_JPEG_FIXTURE.len() - 10).is_err());
    let next = read_one_jpeg_frame(&mut cursor, TEST_JPEG_FIXTURE.len() + 64)
        .expect("next frame after oversized drain must remain synchronized");
    assert_eq!(next.as_slice(), TEST_JPEG_FIXTURE);
}

#[test]
fn persistent_ffmpeg_encoder_reuses_single_child_and_respawns_on_reconfigure() {
    assert_eq!(jpeg_quality_to_qscale(85), 4);
    assert_eq!(jpeg_quality_to_qscale(100), 2);
    assert_eq!(jpeg_quality_to_qscale(1), 31);

    let mut enc = FfmpegJpegEncoder::new(64, 48, 85).expect("spawn persistent ffmpeg");
    let pid0 = enc.child_pid().expect("ffmpeg child pid");

    let mut prev_jpeg = Vec::new();
    for frame_idx in 0u8..5 {
        let mut rgb = vec![0u8; 64 * 48 * 3];
        for (i, b) in rgb.iter_mut().enumerate() {
            *b = ((i as u32 + u32::from(frame_idx) * 41) % 251) as u8;
        }
        let jpeg = enc.encode_rgb24(&rgb).expect("encode frame");
        assert!(jpeg.starts_with(&[0xFF, 0xD8]), "missing JPEG SOI");
        assert!(jpeg.ends_with(&[0xFF, 0xD9]), "missing JPEG EOI");
        assert_eq!(
            enc.child_pid(),
            Some(pid0),
            "ffmpeg must remain one persistent child"
        );
        if frame_idx > 0 {
            assert_ne!(
                jpeg, prev_jpeg,
                "distinct RGB inputs must yield distinct JPEGs"
            );
        }
        prev_jpeg = jpeg;
    }

    // Reconfigure to a new resolution -> spawns a fresh child and encodes cleanly.
    enc.reconfigure(96, 64, 75).expect("reconfigure ffmpeg");
    let pid1 = enc.child_pid().expect("new ffmpeg child pid");
    assert_ne!(pid0, pid1);
    let rgb2 = vec![90u8; 96 * 64 * 3];
    let jpeg2 = enc.encode_rgb24(&rgb2).expect("encode after reconfigure");
    assert!(jpeg2.starts_with(&[0xFF, 0xD8]) && jpeg2.ends_with(&[0xFF, 0xD9]));
}

#[test]
fn live_pure_rust_egl_worker_with_pose_socket_renders_real_jpegs() {
    let Some(lib_path) = probe_mujoco_lib_path(None) else {
        eprintln!("Skipping live sim-mediad EGL+JPEG test ({MUJOCO_LIB_ENV} not set)");
        return;
    };

    let rt = MujocoRuntime::load(&lib_path).expect("load MuJoCo 4.0.1");
    let xml = r#"
<mujoco model="mediad_cam_test">
  <worldbody>
    <light pos="0 -2 3" dir="0 0.6 -0.8" diffuse="0.9 0.9 0.9"/>
    <geom name="floor" type="plane" size="5 5 0.1" rgba="0.55 0.55 0.6 1"/>
    <camera name="head_camera" pos="0 -2.2 0.8" xyaxes="1 0 0 0 0 1" fovy="60"/>
    <body name="box_body" pos="0 0 0.5">
      <freejoint/>
      <geom type="box" size="0.25 0.25 0.25" rgba="0.85 0.2 0.15 1"/>
    </body>
  </worldbody>
</mujoco>
"#;
    let mut spec = MjSpec::from_xml_string(&rt, xml, None).expect("parse xml");
    let model = spec.compile().expect("compile model");
    let mjb = model.serialize_hermetic_mjb().expect("serialize mjb");

    let dir = TempDir::new().expect("tempdir");
    fs::write(dir.path().join("model.mjb"), &mjb).expect("write model.mjb");
    let pose_sock = dir.path().join("pose.sock");
    let pose_srv = PoseSocketServer::bind(&pose_sock).expect("bind pose server");

    let state = Arc::new(Mutex::new(SimMediaState::new(77, [0xCC; 32])));
    {
        let mut g = state.lock().unwrap();
        assert!(
            g.handle_hello(&MediaHelloReq {
                protocol_version: HAL_MEDIA_PROTOCOL_VERSION,
                client_boot_id: 99,
                requested_capabilities: SIM_MEDIA_CAPS,
                platform_digest: [0xCC; 32],
            })
            .outcome
            .is_accepted()
        );
        assert!(
            g.apply_capture_policy(SetCapturePolicy {
                capture_gen: 1,
                purpose_mask: PURPOSE_WEB_PREVIEW,
            })
            .outcome
            .is_applied()
        );
    }

    let cfg = EglCameraConfig {
        width: 320,
        height: 240,
        camera_name: "head_camera".to_owned(),
        jpeg_quality: 85,
        pose_timeout_s: 0.2,
    };
    let cadence = EglRenderCadence {
        render_period: Duration::from_secs(5),
        ai_vision_period: Duration::from_secs(5),
    };
    let worker = EglWorker::spawn(
        Some(&lib_path),
        dir.path(),
        Some(&pose_sock),
        &cfg,
        cadence,
        Arc::clone(&state),
    )
    .expect("spawn pure-Rust EGL worker");

    // Fail closed when pose server has not published a snapshot yet.
    assert!(!worker.render_once_blocking(Duration::from_secs(2)));
    assert!(state.lock().unwrap().current_video_frame().is_none());

    // Publish pose 1 and render real JPEG via single GL thread.
    pose_srv
        .publish_snapshot(111_222_333, &[0.0, 0.0, 0.5, 1.0, 0.0, 0.0, 0.0], &[], &[])
        .expect("publish pose 1");
    let t0 = Instant::now();
    assert!(worker.render_once_blocking(Duration::from_secs(2)));
    let dt1 = t0.elapsed();
    let (h1, jpg1) = state
        .lock()
        .unwrap()
        .current_video_frame()
        .expect("render jpeg 1");
    assert_eq!(
        (h1.width, h1.height, h1.captured_at_ns),
        (320, 240, 111_222_333)
    );
    assert!(jpg1.starts_with(&[0xFF, 0xD8]) && jpg1.ends_with(&[0xFF, 0xD9]));
    assert!(
        jpg1.len() > 500,
        "unexpectedly tiny JPEG: {} bytes",
        jpg1.len()
    );

    // Publish moved pose 2 and verify live pose change + fast steady-state timing.
    pose_srv
        .publish_snapshot(444_555_666, &[0.9, 0.0, 0.9, 1.0, 0.0, 0.0, 0.0], &[], &[])
        .expect("publish pose 2");
    let t1 = Instant::now();
    assert!(worker.render_once_blocking(Duration::from_secs(2)));
    let dt2 = t1.elapsed();
    let (h2, jpg2) = state
        .lock()
        .unwrap()
        .current_video_frame()
        .expect("render jpeg 2");
    assert_eq!(
        (h2.width, h2.height, h2.captured_at_ns),
        (320, 240, 444_555_666)
    );
    assert!(jpg2.starts_with(&[0xFF, 0xD8]) && jpg2.ends_with(&[0xFF, 0xD9]));
    assert_ne!(jpg1, jpg2, "moved box must produce a different JPEG frame");

    eprintln!(
        "sim-mediad pure-Rust EGL+ffmpeg 320x240 JPEG timing: frame1={:.2}ms ({}B) frame2={:.2}ms ({}B)",
        dt1.as_secs_f64() * 1000.0,
        jpg1.len(),
        dt2.as_secs_f64() * 1000.0,
        jpg2.len(),
    );
}
