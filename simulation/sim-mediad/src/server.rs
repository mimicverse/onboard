// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Non-blocking `hal_media` `SOCK_SEQPACKET` peer handler with asynchronous video push and
//! clean unexpected-payload draining.

use std::{
    io,
    os::fd::AsFd,
    sync::{Arc, Mutex, PoisonError, mpsc::Sender},
    time::{Duration, Instant},
};

use onboard_hardware_sdk::{
    hal_media::{HalMediaChannel, HalMediaFrame},
    transport::SeqPacketStream,
};
use onboard_sim_mujoco::{PollListenerEvent, WakePipe, poll_listener_or_wake};

use crate::{
    egl_worker::WorkerCmd,
    state::{MediaReply, SimMediaState},
};

const PEER_POLL_MS: i32 = 100;
const PEER_READ_TIMEOUT: Duration = Duration::from_millis(100);
const PEER_WRITE_TIMEOUT: Duration = Duration::from_millis(250);
const HOST_HEALTH_PERIOD: Duration = Duration::from_secs(1);

fn try_push_video_frame(
    chan: &mut HalMediaChannel<SeqPacketStream>,
    state: &Arc<Mutex<SimMediaState>>,
    last_sent_seq: &mut u64,
) -> bool {
    let next_frame = state
        .lock()
        .unwrap_or_else(PoisonError::into_inner)
        .current_video_frame_if_newer(*last_sent_seq);
    let Some((header, payload)) = next_frame else {
        return true;
    };
    *last_sent_seq = header.source_seq;
    match chan.send_media_frame(&header, &payload) {
        Ok(()) => !chan.is_poisoned(),
        Err(err)
            if !chan.is_poisoned()
                && matches!(
                    err.kind(),
                    io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut
                ) =>
        {
            true
        }
        Err(_) => false,
    }
}

fn try_push_host_health(
    chan: &mut HalMediaChannel<SeqPacketStream>,
    state: &Arc<Mutex<SimMediaState>>,
    last_health_sent: &mut Instant,
) -> bool {
    if last_health_sent.elapsed() < HOST_HEALTH_PERIOD {
        return true;
    }
    *last_health_sent = Instant::now();
    let health = state
        .lock()
        .unwrap_or_else(PoisonError::into_inner)
        .sample_host_health();
    match chan.send_frame(&HalMediaFrame::HostHealth(health)) {
        Ok(_) => !chan.is_poisoned(),
        Err(err)
            if !chan.is_poisoned()
                && matches!(
                    err.kind(),
                    io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut
                ) =>
        {
            true
        }
        Err(_) => false,
    }
}

/// Serves one `hal_media` `SOCK_SEQPACKET` peer without blocking `CapturePolicyAck` on EGL
/// rendering, pushing newly rendered authorized JPEG frames asynchronously via [`WakePipe`].
pub fn serve_media_peer(
    stream: SeqPacketStream,
    state: Arc<Mutex<SimMediaState>>,
    egl_cmd_tx: Option<Sender<WorkerCmd>>,
) {
    let _ = stream.set_read_timeout(Some(PEER_READ_TIMEOUT));
    let _ = stream.set_write_timeout(Some(PEER_WRITE_TIMEOUT));
    let peer_uid = stream.peer_credentials().ok().map(|c| c.uid);
    let Ok(wake_pipe) = WakePipe::new() else {
        return;
    };
    let mut chan = HalMediaChannel::new(stream);
    let mut handshaked = false;
    let mut last_sent_video_seq = 0u64;
    let mut last_health_sent = Instant::now() - HOST_HEALTH_PERIOD.saturating_mul(2);

    loop {
        if handshaked {
            if !try_push_video_frame(&mut chan, &state, &mut last_sent_video_seq) {
                break;
            }
            if !try_push_host_health(&mut chan, &state, &mut last_health_sent) {
                break;
            }
        }

        match poll_listener_or_wake(chan.transport().as_fd(), wake_pipe.read_fd(), PEER_POLL_MS) {
            Ok(PollListenerEvent::Woken) => {
                wake_pipe.drain();
                continue;
            }
            Ok(PollListenerEvent::Timeout) => continue,
            Ok(PollListenerEvent::Readable) => {}
            Err(_) => break,
        }

        let frame = match chan.recv_frame() {
            Ok(frame) => frame,
            Err(e)
                if matches!(
                    e.kind(),
                    io::ErrorKind::WouldBlock
                        | io::ErrorKind::TimedOut
                        | io::ErrorKind::Interrupted
                ) =>
            {
                continue;
            }
            Err(_) => break,
        };

        let mut reject_and_close = false;
        let reply = match (handshaked, frame) {
            (false, HalMediaFrame::HelloReq(req)) => {
                let mut g = state.lock().unwrap_or_else(PoisonError::into_inner);
                let resp = g.handle_hello_with_peer_uid(&req, peer_uid);
                handshaked = resp.outcome.is_accepted();
                if handshaked {
                    g.set_frame_wake(Some(wake_pipe.handle()));
                } else {
                    reject_and_close = true;
                }
                Some(MediaReply::Control(HalMediaFrame::HelloResp(resp)))
            }
            (true, HalMediaFrame::SetCapturePolicy(policy)) => {
                let (ack, should_wake_egl) = {
                    let mut g = state.lock().unwrap_or_else(PoisonError::into_inner);
                    let prev_snap = g.policy_snapshot();
                    let prev_high_rate = g.high_rate_video_enabled();
                    let ack = g.apply_capture_policy(policy);
                    let new_snap = g.policy_snapshot();
                    let new_high_rate = g.high_rate_video_enabled();
                    // Wake GL thread immediately whenever video starts, auth_seq changes, or
                    // cadence tightens (e.g. AI_VISION 500ms -> WEB_PREVIEW 66ms).
                    let wake_egl = ack.outcome.is_applied()
                        && new_snap.video_enabled()
                        && (!prev_snap.video_enabled()
                            || new_snap.video_auth_seq != prev_snap.video_auth_seq
                            || (!prev_high_rate && new_high_rate)
                            || g.current_video_frame().is_none());
                    (ack, wake_egl)
                };
                if should_wake_egl && let Some(ref tx) = egl_cmd_tx {
                    let _ = tx.send(WorkerCmd::WakeRender(None));
                }
                Some(MediaReply::Control(HalMediaFrame::CapturePolicyAck(ack)))
            }
            (true, HalMediaFrame::MediaFrameHeader(_)) => {
                // Unexpected client media payload (sim-mediad has no playback sink): drain cleanly
                // to keep SEQPACKET framing synchronized, or close if draining fails/poisons.
                if chan.discard_media_payload().is_err() || chan.is_poisoned() {
                    break;
                }
                None
            }
            (true, f) => state
                .lock()
                .unwrap_or_else(PoisonError::into_inner)
                .handle_frame(f),
            (false, _) => {
                reject_and_close = true;
                None
            }
        };

        if let Some(MediaReply::Control(resp)) = reply
            && (chan.send_frame(&resp).is_err() || chan.is_poisoned())
        {
            break;
        }
        if reject_and_close {
            break;
        }
    }

    if handshaked {
        state
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .on_client_disconnected();
    }
}
