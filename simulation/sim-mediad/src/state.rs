// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! `hal_media` v1 state machine for `sim-mediad`.
//!
//! Uses canonical `HWI` `onboard_hardware_sdk::hal_media` primitives (`CapturePolicyGate`,
//! `evaluate_media_hello`, `HostHealthCollector`) so simulation and real hardware execute the
//! exact same privacy gate:
//! - Binds ONLY `ActiveRelease.platform_digest`.
//! - Advertises ONLY honestly backed capabilities (`MEDIA_CAP_HOST_HEALTH`, plus
//!   `MEDIA_CAP_VIDEO_MJPG` strictly when the EGL camera worker is live).
//! - Enforces monotone-shrinking same-generation policies and forces `capture_gen` advancement
//!   after same-client reconnects.
//! - Tags every cached JPEG with its frozen [`CaptureAuthToken`] (`video_auth_seq`) and checks
//!   `policy_gate.snapshot().allows(frame.auth_token)` on egress so pre-`AI_VISION` preview
//!   frames can never leak after authorization changes.

use std::sync::Arc;

use onboard_hardware_sdk::hal_media::{
    CaptureAuthToken, CapturePolicyAck, CapturePolicyGate, CapturePolicySnapshot, FlushPlaybackReq,
    FlushPlaybackResp, HalMediaFrame, HostHealth, HostHealthCollector, MEDIA_CAP_HOST_HEALTH,
    MEDIA_CAP_VIDEO_MJPG, MEDIA_CODEC_MJPEG, MediaFrameHeader, MediaHelloPolicy, MediaHelloReq,
    MediaHelloResp, PURPOSE_RECORDER, PURPOSE_WEB_PREVIEW, SetCapturePolicy, VIDEO_PURPOSE_MASK,
    evaluate_media_hello, supported_purpose_mask_for_caps,
};
use onboard_sim_mujoco::WakeHandle;

/// Base media capabilities always available even without a live EGL camera worker.
pub const SIM_MEDIA_BASE_CAPS: u64 = MEDIA_CAP_HOST_HEALTH;

/// Full simulation media capabilities when the pure-Rust EGL camera worker is live.
pub const SIM_MEDIA_CAPS: u64 = MEDIA_CAP_VIDEO_MJPG | MEDIA_CAP_HOST_HEALTH;

/// Frozen capture-time privacy authorization token correlated across off-lock EGL rendering.
pub type RenderToken = CaptureAuthToken;

#[derive(Clone, Debug)]
pub struct CachedJpegFrame {
    pub auth_token: CaptureAuthToken,
    pub source_seq: u64,
    pub captured_at_ns: u64,
    pub width: u16,
    pub height: u16,
    pub jpeg_bytes: Arc<[u8]>,
}

pub struct SimMediaState {
    pub media_boot_id: u128,
    pub platform_digest: [u8; 32],
    pub advertised_capabilities: u64,
    pub allowed_uid: Option<u32>,
    pub connection_epoch: u64,
    pub client_connected: bool,
    pub policy_gate: CapturePolicyGate,
    pub video_seq: u64,
    pub last_flushed_gen: u64,
    pub latest_frame: Option<CachedJpegFrame>,
    frame_wake: Option<WakeHandle>,
    health_collector: HostHealthCollector,
}

pub enum MediaReply {
    Control(HalMediaFrame),
}

impl SimMediaState {
    pub fn new(media_boot_id: u128, platform_digest: [u8; 32]) -> Self {
        Self {
            media_boot_id,
            platform_digest,
            advertised_capabilities: SIM_MEDIA_CAPS,
            allowed_uid: None,
            connection_epoch: 0,
            client_connected: false,
            policy_gate: CapturePolicyGate::new(),
            video_seq: 0,
            last_flushed_gen: 0,
            latest_frame: None,
            frame_wake: None,
            health_collector: HostHealthCollector::default(),
        }
    }

    pub fn with_allowed_uid(mut self, uid: Option<u32>) -> Self {
        self.allowed_uid = uid;
        self
    }

    pub fn with_capabilities(mut self, caps: u64) -> Self {
        self.advertised_capabilities = caps;
        self
    }

    pub fn set_advertised_capabilities(&mut self, caps: u64) {
        self.advertised_capabilities = caps;
    }

    /// Registers a peer wakeup handle signalled whenever a newly authorized JPEG frame is stored.
    pub fn set_frame_wake(&mut self, wake: Option<WakeHandle>) {
        self.frame_wake = wake;
    }

    pub fn policy_snapshot(&self) -> CapturePolicySnapshot {
        self.policy_gate.snapshot()
    }

    pub fn camera_capture_enabled(&self) -> bool {
        self.client_connected && self.policy_gate.snapshot().video_enabled()
    }

    pub fn high_rate_video_enabled(&self) -> bool {
        let snap = self.policy_gate.snapshot();
        self.client_connected
            && snap.video_enabled()
            && (snap.purpose_mask & (PURPOSE_WEB_PREVIEW | PURPOSE_RECORDER)) != 0
    }

    /// Captures the current [`RenderToken`] if a client is connected and video capture is enabled.
    pub fn current_render_token(&self) -> Option<RenderToken> {
        if !self.client_connected {
            return None;
        }
        self.policy_gate
            .snapshot()
            .auth_token_for(VIDEO_PURPOSE_MASK)
    }

    /// Samples real host health via canonical `HWI` [`HostHealthCollector`].
    pub fn sample_host_health(&mut self) -> HostHealth {
        self.health_collector.sample()
    }

    pub fn handle_hello(&mut self, req: &MediaHelloReq) -> MediaHelloResp {
        self.handle_hello_with_peer_uid(req, self.allowed_uid)
    }

    pub fn handle_hello_with_peer_uid(
        &mut self,
        req: &MediaHelloReq,
        peer_uid: Option<u32>,
    ) -> MediaHelloResp {
        let peer_authorized = self.allowed_uid.is_none_or(|uid| peer_uid == Some(uid));
        let policy = MediaHelloPolicy {
            media_boot_id: self.media_boot_id,
            expected_platform_digest: self.platform_digest,
            advertised_capabilities: self.advertised_capabilities,
        };
        let decision = evaluate_media_hello(
            policy,
            &mut self.connection_epoch,
            peer_authorized,
            self.client_connected,
            req,
        );
        if let Some(epoch) = decision.accepted_epoch {
            self.client_connected = true;
            self.policy_gate
                .begin_connection_for_client(epoch, req.client_boot_id);
            self.latest_frame = None;
        }
        decision.response
    }

    /// Immediately closes all capture purposes and purges cached frames on disconnect.
    pub fn on_client_disconnected(&mut self) {
        self.client_connected = false;
        self.frame_wake = None;
        let _ = self.policy_gate.on_client_disconnected();
        self.latest_frame = None;
    }

    /// Applies `SetCapturePolicy` via canonical `HWI` [`CapturePolicyGate`] and purges any cached
    /// frame not authorized under the resulting [`CapturePolicySnapshot`].
    pub fn apply_capture_policy(&mut self, policy: SetCapturePolicy) -> CapturePolicyAck {
        let supported_mask = supported_purpose_mask_for_caps(self.advertised_capabilities);
        let (ack, snap_opt) =
            self.policy_gate
                .apply_policy(self.connection_epoch, supported_mask, policy);
        if let Some(snap) = snap_opt
            && self
                .latest_frame
                .as_ref()
                .is_some_and(|f| !snap.allows(f.auth_token))
        {
            self.latest_frame = None;
        }
        ack
    }

    /// Builds a typed [`MediaFrameHeader::video`] + payload pair strictly when the live
    /// [`CapturePolicySnapshot`] still authorizes the cached frame's [`CaptureAuthToken`].
    pub fn current_video_frame(&self) -> Option<(MediaFrameHeader, Arc<[u8]>)> {
        if !self.client_connected {
            return None;
        }
        let snap = self.policy_gate.snapshot();
        let cached = self.latest_frame.as_ref()?;
        if !snap.allows(cached.auth_token) {
            return None;
        }
        let payload_len = u32::try_from(cached.jpeg_bytes.len()).ok()?;
        let header = MediaFrameHeader::video(
            cached.auth_token.capture_gen,
            cached.source_seq,
            cached.captured_at_ns,
            MEDIA_CODEC_MJPEG,
            cached.width,
            cached.height,
            payload_len,
        )
        .ok()?;
        Some((header, Arc::clone(&cached.jpeg_bytes)))
    }

    /// Returns the latest authorized video frame only if its `source_seq > last_sent_seq`.
    pub fn current_video_frame_if_newer(
        &self,
        last_sent_seq: u64,
    ) -> Option<(MediaFrameHeader, Arc<[u8]>)> {
        let (hdr, bytes) = self.current_video_frame()?;
        (hdr.source_seq > last_sent_seq).then_some((hdr, bytes))
    }

    /// Stores a rendered EGL JPEG only if `token` still matches the live privacy snapshot.
    pub fn store_rendered_jpeg(
        &mut self,
        token: RenderToken,
        width: u16,
        height: u16,
        sampled_ns: u64,
        jpeg_bytes: Vec<u8>,
    ) -> bool {
        let snap = self.policy_gate.snapshot();
        if !self.client_connected
            || !snap.allows(token)
            || self.current_render_token() != Some(token)
            || jpeg_bytes.is_empty()
        {
            return false;
        }
        self.video_seq = self.video_seq.saturating_add(1);
        self.latest_frame = Some(CachedJpegFrame {
            auth_token: token,
            source_seq: self.video_seq,
            captured_at_ns: sampled_ns,
            width,
            height,
            jpeg_bytes: Arc::from(jpeg_bytes),
        });
        if let Some(ref wake) = self.frame_wake {
            wake.wake();
        }
        true
    }

    pub fn handle_frame(&mut self, frame: HalMediaFrame) -> Option<MediaReply> {
        match frame {
            HalMediaFrame::HelloReq(req) => Some(MediaReply::Control(HalMediaFrame::HelloResp(
                self.handle_hello(&req),
            ))),
            HalMediaFrame::FlushPlaybackReq(FlushPlaybackReq { flush_gen }) => {
                self.last_flushed_gen = self.last_flushed_gen.max(flush_gen);
                Some(MediaReply::Control(HalMediaFrame::FlushPlaybackResp(
                    FlushPlaybackResp {
                        flushed_gen: flush_gen,
                        request_accepted: true,
                        hardware_stopped: false,
                        aec_reference_cleared: false,
                    },
                )))
            }
            _ => None,
        }
    }
}
