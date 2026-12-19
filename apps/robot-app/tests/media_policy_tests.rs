// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Regression tests for `MediaPort` and `MediaService` connection-bound policy management
//! (`ARCH-X-06`, `ARCH-OBC-12`).

use std::{
    sync::{
        Arc,
        atomic::{AtomicUsize, Ordering},
    },
    thread,
    time::Duration,
};

use onboard_hardware_sdk::{
    hal_media::{
        CapturePolicyAck, CapturePolicyOutcome, HAL_MEDIA_PROTOCOL_VERSION, HalMediaChannel,
        HalMediaFrame, MEDIA_CAP_AEC_FLUSH, MEDIA_CAP_AUDIO_CAPTURE, MEDIA_CAP_AUDIO_PLAYBACK,
        MEDIA_CAP_VIDEO_MJPG, MEDIA_CODEC_MJPEG, MEDIA_CODEC_PCM_S16LE, MediaFrameHeader,
        MediaHelloOutcome, MediaHelloResp, MediaKind, MediaSessionBinding, PURPOSE_MONITOR_AUDIO,
        PURPOSE_WEB_PREVIEW,
    },
    transport::SeqPacketListener,
};
use onboard_robot_app::{
    media::{MediaService, MediaStreamPatch},
    ports::{CapturedAudioChunk, MediaPort, MediaPortError, MediaSessionId},
    recording::RecorderHandle,
};

#[test]
fn platform_digest_switch_reconnects_and_invalidates_stale_capabilities() {
    let dir = tempfile::tempdir().expect("tempdir");
    let sock = dir.path().join("media-caps.sock");
    let listener = SeqPacketListener::bind(&sock, 0o600).expect("bind seqpacket");
    let (digest_a, digest_b, digest_c) = ([0x11u8; 32], [0x22u8; 32], [0x33u8; 32]);

    let server = thread::spawn(move || {
        let mut seen_boot_id = None;
        for (epoch, expected_digest) in [digest_a, digest_b, digest_c].into_iter().enumerate() {
            let mut ch = HalMediaChannel::new(listener.accept().expect("accept"));
            let HalMediaFrame::HelloReq(req) = ch.recv_frame().expect("hello req") else {
                panic!("expected HelloReq");
            };
            match seen_boot_id {
                None => seen_boot_id = Some(req.client_boot_id),
                Some(prev) => assert_eq!(req.client_boot_id, prev),
            }
            assert_eq!(req.platform_digest, expected_digest);
            let outcome = if expected_digest == digest_a {
                MediaHelloOutcome::Accepted(MediaSessionBinding {
                    media_boot_id: 55,
                    connection_epoch: (epoch + 1) as u64,
                    capabilities: MEDIA_CAP_VIDEO_MJPG | MEDIA_CAP_AEC_FLUSH,
                    platform_digest: req.platform_digest,
                })
            } else if expected_digest == digest_b {
                MediaHelloOutcome::Accepted(MediaSessionBinding {
                    media_boot_id: 55,
                    connection_epoch: (epoch + 1) as u64,
                    capabilities: MEDIA_CAP_VIDEO_MJPG,
                    platform_digest: req.platform_digest,
                })
            } else {
                MediaHelloOutcome::REJECT_PLATFORM_MISMATCH
            };
            ch.send_frame(&HalMediaFrame::HelloResp(MediaHelloResp {
                protocol_version: HAL_MEDIA_PROTOCOL_VERSION,
                client_boot_id: req.client_boot_id,
                outcome,
            }))
            .expect("hello resp");
        }
    });

    let port = MediaPort::new(Some(sock), None);
    assert_eq!(
        port.negotiated_capabilities(digest_a),
        MEDIA_CAP_VIDEO_MJPG | MEDIA_CAP_AEC_FLUSH
    );
    assert!(port.supports_aec_flush(digest_a));
    assert_eq!(port.negotiated_capabilities(digest_b), MEDIA_CAP_VIDEO_MJPG);
    assert!(!port.supports_aec_flush(digest_b));
    assert_eq!(port.negotiated_capabilities(digest_c), 0);
    assert!(port.cached_capabilities_nonblocking(digest_c).is_none());
    server.join().expect("server thread");
}

#[test]
fn policy_rejected_does_not_reconnect_or_retry() {
    let dir = tempfile::tempdir().expect("tempdir");
    let sock = dir.path().join("media-policy-reject.sock");
    let listener = SeqPacketListener::bind(&sock, 0o600).expect("bind seqpacket");
    let digest = [0x44u8; 32];
    let accepts = Arc::new(AtomicUsize::new(0));
    let accepts_srv = Arc::clone(&accepts);

    let server = thread::spawn(move || {
        accepts_srv.fetch_add(1, Ordering::AcqRel);
        let mut ch = HalMediaChannel::new(listener.accept().expect("accept"));
        let HalMediaFrame::HelloReq(req) = ch.recv_frame().expect("hello") else {
            panic!("expected HelloReq");
        };
        ch.send_frame(&HalMediaFrame::HelloResp(MediaHelloResp {
            protocol_version: HAL_MEDIA_PROTOCOL_VERSION,
            client_boot_id: req.client_boot_id,
            outcome: MediaHelloOutcome::Accepted(MediaSessionBinding {
                media_boot_id: 77,
                connection_epoch: 1,
                capabilities: MEDIA_CAP_VIDEO_MJPG,
                platform_digest: digest,
            }),
        }))
        .expect("hello resp");
        let HalMediaFrame::SetCapturePolicy(pol) = ch.recv_frame().expect("policy") else {
            panic!("expected SetCapturePolicy");
        };
        ch.send_frame(&HalMediaFrame::CapturePolicyAck(CapturePolicyAck {
            capture_gen: pol.capture_gen,
            purpose_mask: 0,
            outcome: CapturePolicyOutcome::REJECT_STALE_GENERATION,
        }))
        .expect("ack");
        thread::sleep(Duration::from_millis(60));
    });

    let port = MediaPort::new(Some(sock), None);
    let err = port
        .fetch_video_frame_live(digest, 1, PURPOSE_WEB_PREVIEW, || (1, PURPOSE_WEB_PREVIEW))
        .expect_err("stale gen policy rejection must fail");
    assert!(matches!(err, MediaPortError::PolicyRejected { .. }));
    assert_eq!(
        port.cached_capabilities_nonblocking(digest),
        Some(MEDIA_CAP_VIDEO_MJPG)
    );
    server.join().expect("server");
    assert_eq!(accepts.load(Ordering::Acquire), 1);
}

#[test]
fn onboard_audio_capture_coexists_with_video_and_playback_roundtrips() {
    let dir = tempfile::tempdir().expect("tempdir");
    let sock = dir.path().join("media-audio-rt.sock");
    let listener = SeqPacketListener::bind(&sock, 0o600).expect("bind seqpacket");
    let digest = [0x55u8; 32];
    let expected_mic = vec![0x12u8, 0x34, 0x56, 0x78];
    let expected_spk = vec![0x01u8, 0x02, 0x03, 0x04, 0x05, 0x06];
    let mic_srv = expected_mic.clone();
    let spk_srv = expected_spk.clone();

    let server = thread::spawn(move || {
        let mut ch = HalMediaChannel::new(listener.accept().expect("accept"));
        let HalMediaFrame::HelloReq(req) = ch.recv_frame().expect("hello") else {
            panic!("expected HelloReq");
        };
        ch.send_frame(&HalMediaFrame::HelloResp(MediaHelloResp {
            protocol_version: HAL_MEDIA_PROTOCOL_VERSION,
            client_boot_id: req.client_boot_id,
            outcome: MediaHelloOutcome::Accepted(MediaSessionBinding {
                media_boot_id: 88,
                connection_epoch: 1,
                capabilities: MEDIA_CAP_VIDEO_MJPG
                    | MEDIA_CAP_AUDIO_CAPTURE
                    | MEDIA_CAP_AUDIO_PLAYBACK,
                platform_digest: digest,
            }),
        }))
        .expect("hello resp");

        let HalMediaFrame::SetCapturePolicy(pol) = ch.recv_frame().expect("policy") else {
            panic!("expected SetCapturePolicy");
        };
        ch.send_frame(&HalMediaFrame::CapturePolicyAck(CapturePolicyAck {
            capture_gen: pol.capture_gen,
            purpose_mask: pol.purpose_mask,
            outcome: CapturePolicyOutcome::Applied,
        }))
        .expect("ack");

        let audio_hdr = MediaFrameHeader::capture_audio(
            pol.capture_gen,
            1,
            1000,
            MEDIA_CODEC_PCM_S16LE,
            16_000,
            1,
            mic_srv.len() as u32,
        )
        .expect("audio hdr");
        ch.send_media_frame(&audio_hdr, &mic_srv)
            .expect("send capture audio");

        let video_payload = [0xFFu8, 0xD8, 0xFF, 0xD9];
        let video_hdr = MediaFrameHeader::video(
            pol.capture_gen,
            2,
            2000,
            MEDIA_CODEC_MJPEG,
            320,
            240,
            video_payload.len() as u32,
        )
        .expect("video hdr");
        ch.send_media_frame(&video_hdr, &video_payload)
            .expect("send video");

        let HalMediaFrame::MediaFrameHeader(pb_hdr) = ch.recv_frame().expect("playback hdr") else {
            panic!("expected PlaybackAudio header");
        };
        assert_eq!(pb_hdr.kind, MediaKind::PlaybackAudio);
        assert_eq!(pb_hdr.sample_rate_hz, 24_000);
        assert_eq!(pb_hdr.channels, 1);
        let pb_payload = ch.recv_media_payload(4096).expect("pb payload");
        assert_eq!(pb_payload, spk_srv);
    });

    let port = MediaPort::new(Some(sock), None);
    assert!(port.supports_audio_capture(digest));
    assert!(port.supports_audio_playback(digest));
    let mask = PURPOSE_WEB_PREVIEW | PURPOSE_MONITOR_AUDIO;
    let frame = port
        .fetch_video_frame_live(digest, 1, PURPOSE_WEB_PREVIEW, || (1, mask))
        .expect("video frame succeeds even when CaptureAudio arrives first");
    assert_eq!(frame.width, 320);
    // ARCH-OBC-12: video fetch ACK updates the single shared policy state!
    let ps = port.policy_state();
    assert_eq!(
        ps.active_session,
        Some(MediaSessionId {
            media_boot_id: 88,
            connection_epoch: 1
        })
    );
    assert_eq!(
        ps.confirmed.map(|c| (c.capture_gen, c.purpose_mask)),
        Some((1, mask))
    );

    let captured = port.poll_captured_audio_live(digest, || (1, mask));
    assert_eq!(
        captured,
        vec![CapturedAudioChunk {
            capture_gen: 1,
            sample_rate_hz: 16_000,
            channels: 1,
            pcm: expected_mic,
        }]
    );
    port.send_playback_audio(digest, 1, 24_000, 1, &expected_spk)
        .expect("playback audio succeeds");
    server.join().expect("server");
}

#[test]
fn arch_x_06_audio_only_reconnect_invalidates_and_reapplies_policy_automatically() {
    let dir = tempfile::tempdir().expect("tempdir");
    let sock = dir.path().join("media-audio-reconnect.sock");
    let listener = SeqPacketListener::bind(&sock, 0o600).expect("bind seqpacket");
    let digest = [0x66u8; 32];
    let pcm_after_reconnect = vec![0xAAu8, 0xBB, 0xCC, 0xDD];
    let pcm_srv = pcm_after_reconnect.clone();

    let server = thread::spawn(move || {
        // Session 1: accepts policy, then drops connection immediately after ACK.
        {
            let mut ch = HalMediaChannel::new(listener.accept().expect("accept 1"));
            let HalMediaFrame::HelloReq(req) = ch.recv_frame().expect("hello 1") else {
                panic!("expected HelloReq");
            };
            ch.send_frame(&HalMediaFrame::HelloResp(MediaHelloResp {
                protocol_version: HAL_MEDIA_PROTOCOL_VERSION,
                client_boot_id: req.client_boot_id,
                outcome: MediaHelloOutcome::Accepted(MediaSessionBinding {
                    media_boot_id: 100,
                    connection_epoch: 1,
                    capabilities: MEDIA_CAP_AUDIO_CAPTURE,
                    platform_digest: digest,
                }),
            }))
            .expect("hello resp 1");
            let HalMediaFrame::SetCapturePolicy(pol) = ch.recv_frame().expect("policy 1") else {
                panic!("expected SetCapturePolicy");
            };
            ch.send_frame(&HalMediaFrame::CapturePolicyAck(CapturePolicyAck {
                capture_gen: pol.capture_gen,
                purpose_mask: pol.purpose_mask,
                outcome: CapturePolicyOutcome::Applied,
            }))
            .expect("ack 1");
            // Drop session 1!
        }

        // Session 2: audio-only poll reconnects with new connection_epoch=2 and MUST re-send SetCapturePolicy!
        {
            let mut ch = HalMediaChannel::new(listener.accept().expect("accept 2"));
            let HalMediaFrame::HelloReq(req) = ch.recv_frame().expect("hello 2") else {
                panic!("expected HelloReq");
            };
            ch.send_frame(&HalMediaFrame::HelloResp(MediaHelloResp {
                protocol_version: HAL_MEDIA_PROTOCOL_VERSION,
                client_boot_id: req.client_boot_id,
                outcome: MediaHelloOutcome::Accepted(MediaSessionBinding {
                    media_boot_id: 100,
                    connection_epoch: 2,
                    capabilities: MEDIA_CAP_AUDIO_CAPTURE,
                    platform_digest: digest,
                }),
            }))
            .expect("hello resp 2");
            let HalMediaFrame::SetCapturePolicy(pol) =
                ch.recv_frame().expect("re-applied policy 2")
            else {
                panic!("expected re-applied SetCapturePolicy after reconnect");
            };
            assert_eq!(pol.purpose_mask, PURPOSE_MONITOR_AUDIO);
            ch.send_frame(&HalMediaFrame::CapturePolicyAck(CapturePolicyAck {
                capture_gen: pol.capture_gen,
                purpose_mask: pol.purpose_mask,
                outcome: CapturePolicyOutcome::Applied,
            }))
            .expect("ack 2");
            let audio_hdr = MediaFrameHeader::capture_audio(
                pol.capture_gen,
                1,
                5000,
                MEDIA_CODEC_PCM_S16LE,
                16_000,
                1,
                pcm_srv.len() as u32,
            )
            .expect("audio hdr 2");
            ch.send_media_frame(&audio_hdr, &pcm_srv)
                .expect("send audio 2");
            thread::sleep(Duration::from_millis(40));
        }
    });

    let recorder = Arc::new(RecorderHandle::new());
    let svc = MediaService::new(MediaPort::new(Some(sock), None), recorder);
    let res = svc.patch_streams(
        digest,
        MediaStreamPatch {
            mic_enabled: Some(true),
            ..Default::default()
        },
    );
    assert!(res.policy.confirmed);
    assert_eq!(svc.confirmed_audio_capture_gen(), Some(1));

    // Wait briefly for server to close session 1 socket, then poll audio only.
    // A1: reconnect MUST advance capture_gen (1 -> 2) so HWI::CapturePolicyGate accepts widening!
    let deadline = std::time::Instant::now() + Duration::from_millis(500);
    let mut chunks = Vec::new();
    while chunks.is_empty() && std::time::Instant::now() < deadline {
        chunks = svc.poll_captured_audio(digest);
        if chunks.is_empty() {
            thread::sleep(Duration::from_millis(5));
        }
    }
    assert_eq!(chunks.len(), 1);
    assert_eq!(chunks[0].capture_gen, 2);
    assert_eq!(chunks[0].sample_rate_hz, 16_000);
    assert_eq!(chunks[0].channels, 1);
    assert_eq!(chunks[0].pcm, pcm_after_reconnect);
    assert!(svc.policy_status().confirmed);
    assert_eq!(svc.confirmed_audio_capture_gen(), Some(2));
    server.join().expect("server");
}

#[test]
fn a1_media_reconnect_advances_capture_gen_against_real_capture_policy_gate() {
    use onboard_hardware_sdk::hal_media::{CapturePolicyGate, supported_purpose_mask_for_caps};

    let dir = tempfile::tempdir().expect("tempdir");
    let sock = dir.path().join("media-a1-gate.sock");
    let listener = SeqPacketListener::bind(&sock, 0o600).expect("bind seqpacket");
    let digest = [0x77u8; 32];
    let caps = MEDIA_CAP_VIDEO_MJPG | MEDIA_CAP_AUDIO_CAPTURE;
    let supported_mask = supported_purpose_mask_for_caps(caps);

    let server = thread::spawn(move || {
        let mut gate = CapturePolicyGate::new();
        let valid_jpeg = [0xffu8, 0xd8, 0xff, 0xd9];

        // Session 1: accept policy at capture_gen=1, then abruptly disconnect.
        {
            let mut ch = HalMediaChannel::new(listener.accept().expect("accept 1"));
            let HalMediaFrame::HelloReq(req) = ch.recv_frame().expect("hello 1") else {
                panic!("expected HelloReq");
            };
            gate.begin_connection_for_client(1, req.client_boot_id);
            ch.send_frame(&HalMediaFrame::HelloResp(MediaHelloResp {
                protocol_version: HAL_MEDIA_PROTOCOL_VERSION,
                client_boot_id: req.client_boot_id,
                outcome: MediaHelloOutcome::Accepted(MediaSessionBinding {
                    media_boot_id: 202,
                    connection_epoch: 1,
                    capabilities: caps,
                    platform_digest: digest,
                }),
            }))
            .expect("hello resp 1");
            let HalMediaFrame::SetCapturePolicy(pol) = ch.recv_frame().expect("pol 1") else {
                panic!("expected SetCapturePolicy 1");
            };
            let (ack, applied) = gate.apply_policy(1, supported_mask, pol);
            assert!(applied.is_some(), "session 1 policy must apply");
            assert_eq!(pol.capture_gen, 1);
            ch.send_frame(&HalMediaFrame::CapturePolicyAck(ack))
                .expect("ack 1");
            let _ = gate.on_client_disconnected();
        }

        // Session 2: same client_boot_id reconnects; CapturePolicyGate rejects gen=1 widening
        // with REJECT_STALE_GENERATION unless MediaService bumped capture_gen -> 2!
        {
            let mut ch = HalMediaChannel::new(listener.accept().expect("accept 2"));
            let HalMediaFrame::HelloReq(req) = ch.recv_frame().expect("hello 2") else {
                panic!("expected HelloReq");
            };
            gate.begin_connection_for_client(2, req.client_boot_id);
            ch.send_frame(&HalMediaFrame::HelloResp(MediaHelloResp {
                protocol_version: HAL_MEDIA_PROTOCOL_VERSION,
                client_boot_id: req.client_boot_id,
                outcome: MediaHelloOutcome::Accepted(MediaSessionBinding {
                    media_boot_id: 202,
                    connection_epoch: 2,
                    capabilities: caps,
                    platform_digest: digest,
                }),
            }))
            .expect("hello resp 2");
            let HalMediaFrame::SetCapturePolicy(pol) = ch.recv_frame().expect("pol 2") else {
                panic!("expected SetCapturePolicy 2");
            };
            assert!(
                pol.capture_gen > 1,
                "A1: reconnect must advance capture_gen beyond 1, got {}",
                pol.capture_gen
            );
            let (ack, applied) = gate.apply_policy(2, supported_mask, pol);
            assert!(
                applied.is_some(),
                "A1: real HWI::CapturePolicyGate must accept reconnected policy, got {ack:?}"
            );
            ch.send_frame(&HalMediaFrame::CapturePolicyAck(ack))
                .expect("ack 2");
            let hdr = MediaFrameHeader::video(
                pol.capture_gen,
                1,
                9999,
                MEDIA_CODEC_MJPEG,
                160,
                120,
                valid_jpeg.len() as u32,
            )
            .expect("hdr");
            ch.send_media_frame(&hdr, &valid_jpeg).expect("send video");
            thread::sleep(Duration::from_millis(30));
        }
    });

    let svc = MediaService::new(
        MediaPort::new(Some(sock), None),
        Arc::new(RecorderHandle::new()),
    );
    let res = svc.patch_streams(
        digest,
        MediaStreamPatch {
            web_preview: Some(true),
            ..Default::default()
        },
    );
    assert!(res.policy.confirmed);
    assert_eq!(res.media_streams.camera_gen, 1);

    thread::sleep(Duration::from_millis(30));
    let frame = svc
        .fetch_authorized_snapshot(digest, false)
        .expect("A1: fetch after dropped media session must reconnect cleanly with bumped gen");
    assert_eq!(frame.capture_gen, 2);
    assert_eq!(svc.streams().camera_gen, 2);
    assert!(svc.policy_status().confirmed);
    server.join().expect("server");
}
