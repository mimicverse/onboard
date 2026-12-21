// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Stateful Browser <-> Relay Voice session handler (`VoiceSession`).

use std::time::Instant;

use onboard_hardware_sdk::clock::monotonic_ns;
use onboard_realtime_wire::{FRAME_SERVER_JSON, FRAME_SERVER_PCM16_TAGGED, decode_tagged_pcm16};
use serde_json::{Value, json};
use tokio::{sync::mpsc, task::JoinHandle};

use crate::{agent::hub::AgentReplyEvent, tasks::VoiceCatalogSnapshot};

use super::{
    av_sync::{
        AudioVisionSyncStateMachine, UpstreamRealtimeError, classify_upstream_realtime_error,
    },
    capabilities::{SessionUpdateOptions, ToolCall, ToolClass, classify_tool_call},
    config::{VoiceSessionDeps, VoiceStatusTone},
    io_writers::{RelayWriterHandle, VisionWriteResult, WsWriterHandle},
    state::{
        CancelSignal, VoiceSessionState, cached_active_policy_execution, current_session_options,
        spawn_async_aec_flush, status_event,
    },
    supervisor::{
        SafetyExitOutcome, SpeechScheduler, adjudicate_and_delegate_robot_task,
        catalog_generation_diverged, emit_continuation_plan, extract_response_id,
        extract_upstream_error_message, project_relay_transcript_event,
    },
    tools::{
        SessionInbound, ToolExecutionResult, ToolWorkerJob, ToolWorkerOutcome,
        build_tool_action_ws_event, build_tool_outcome_ws_event, emit_tool_settlement,
        latch_and_spawn_estop_settlement, parse_tool_call_event, send_inbound_nonblocking,
        spawn_safety_exit_settlement,
    },
    vision::{
        AuthorizedVisionFrame, CameraSnapshotResolution, CameraSnapshotSettlement,
        commit_background_vision_frame, maybe_spawn_background_vision_fetch,
        resolve_camera_snapshot_settlement,
    },
};

pub(super) struct SessionChannels {
    pub tool_tx: mpsc::Sender<ToolWorkerJob>,
    pub session_tx: mpsc::Sender<SessionInbound>,
}

pub(super) struct VoiceSession {
    pub deps: VoiceSessionDeps,
    pub state: VoiceSessionState,
    pub catalog: VoiceCatalogSnapshot,
    pub catalog_mismatch: bool,
    pub opts: SessionUpdateOptions,
    pub thin_supervisor_mode: bool,
    pub audio_json: Value,
    pub relay_live: bool,
    pub last_relay_error: Option<String>,
    pub av_sync: AudioVisionSyncStateMachine,
    pub last_vision_push: Option<Instant>,
    pub cancel: CancelSignal,
    pub channels: SessionChannels,
    pub vision_task: Option<JoinHandle<Option<AuthorizedVisionFrame>>>,
    pub sync_task: Option<JoinHandle<(SessionUpdateOptions, bool)>>,
    speech_scheduler: SpeechScheduler,
}

impl VoiceSession {
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        deps: VoiceSessionDeps,
        state: VoiceSessionState,
        catalog: VoiceCatalogSnapshot,
        opts: SessionUpdateOptions,
        audio_json: Value,
        av_sync: AudioVisionSyncStateMachine,
        cancel: CancelSignal,
        channels: SessionChannels,
    ) -> Self {
        let thin_supervisor_mode = deps.authority.is_agent_connected();
        Self {
            deps,
            state,
            catalog,
            catalog_mismatch: false,
            opts,
            thin_supervisor_mode,
            audio_json,
            relay_live: false,
            last_relay_error: None,
            av_sync,
            last_vision_push: None,
            cancel,
            channels,
            vision_task: None,
            sync_task: None,
            speech_scheduler: SpeechScheduler::Idle,
        }
    }

    pub fn vision_streaming_ready(&self) -> bool {
        self.relay_live
            && self.av_sync.is_session_updated()
            && self.deps.media.streams().ai_vision_allowed()
            && self.opts.jpeg_snapshot_supported
    }

    fn settle_and_finish_in_flight(
        &mut self,
        ws: &WsWriterHandle,
        relay: &RelayWriterHandle,
        call: &ToolCall,
        speech_epoch: u64,
        status: &str,
        payload: &Value,
    ) -> bool {
        if !self.settle_call(ws, relay, call, speech_epoch, status, payload) {
            return false;
        }
        let plan = self.state.finish_in_flight_continuation(
            &self.deps.config,
            &self.cancel,
            &call.response_id,
        );
        emit_continuation_plan(relay, plan).0
    }

    fn settle_call(
        &mut self,
        ws: &WsWriterHandle,
        relay: &RelayWriterHandle,
        call: &ToolCall,
        call_speech_epoch: u64,
        status_str: &str,
        outcome_payload: &Value,
    ) -> bool {
        let forward = call_speech_epoch == self.state.speech_epoch();
        if forward && !call.call_id.is_empty() {
            self.state
                .record_relay_call_output(&call.call_id, call_speech_epoch);
        }
        emit_tool_settlement(ws, relay, call, status_str, outcome_payload, forward)
    }

    fn settle_and_mark_continuation(
        &mut self,
        ws: &WsWriterHandle,
        relay: &RelayWriterHandle,
        call: &ToolCall,
        speech_epoch: u64,
        status: &str,
        payload: &Value,
    ) -> bool {
        if !self.settle_call(ws, relay, call, speech_epoch, status, payload) {
            return false;
        }
        let plan = self.state.mark_settled_continuation(
            &self.deps.config,
            &self.cancel,
            &call.response_id,
        );
        emit_continuation_plan(relay, plan).0
    }

    fn reject_and_continue(
        &mut self,
        ws: &WsWriterHandle,
        relay: &RelayWriterHandle,
        call: &ToolCall,
        reason: &'static str,
    ) -> bool {
        if !ws.try_send_json(&build_tool_action_ws_event(call)) {
            return false;
        }
        let epoch = self.state.response_speech_epoch(&call.response_id);
        let payload = json!({ "ok": false, "reason": reason });
        self.settle_and_mark_continuation(ws, relay, call, epoch, "rejected", &payload)
    }

    #[allow(clippy::too_many_arguments)]
    fn settle_camera_immediate(
        &mut self,
        ws: &WsWriterHandle,
        relay: &RelayWriterHandle,
        call: &ToolCall,
        speech_epoch: u64,
        status: &str,
        payload: &Value,
        write_failed: bool,
    ) -> bool {
        if write_failed {
            let _ = ws.try_send_json(&build_tool_outcome_ws_event(call, "rejected", payload));
            return false;
        }
        self.settle_and_finish_in_flight(ws, relay, call, speech_epoch, status, payload)
    }

    fn mark_relay_live(&mut self, ws: &WsWriterHandle) {
        if self.relay_live {
            return;
        }
        self.relay_live = true;
        self.last_relay_error = None;
        let _ = ws.try_send_json(&status_event(
            Some("live"),
            VoiceStatusTone::Info,
            "",
            Some(&self.audio_json),
        ));
    }

    pub fn trigger_background_vision_fetch(&mut self) {
        let ready = self.vision_streaming_ready();
        maybe_spawn_background_vision_fetch(
            &self.deps,
            &mut self.av_sync,
            &self.cancel,
            ready,
            &mut self.vision_task,
        );
    }

    pub fn handle_vision_fetch_result(
        &mut self,
        relay: &RelayWriterHandle,
        frame_opt: Option<AuthorizedVisionFrame>,
    ) -> bool {
        let ready = self.vision_streaming_ready();
        let tx = self.channels.session_tx.clone();
        commit_background_vision_frame(
            &self.deps,
            relay,
            &mut self.av_sync,
            &self.cancel,
            ready,
            frame_opt,
            move |res| send_inbound_nonblocking(&tx, SessionInbound::BackgroundVisionWrite(res)),
        )
    }

    pub fn handle_inbound(
        &mut self,
        ws: &WsWriterHandle,
        relay: &RelayWriterHandle,
        inbound: SessionInbound,
    ) -> bool {
        match inbound {
            SessionInbound::SafetyExit(o) => self.handle_safety_exit_outcome(ws, relay, o),
            SessionInbound::CameraSnapshot(s) => {
                self.handle_camera_snapshot_settlement(ws, relay, s)
            }
            SessionInbound::BackgroundVisionWrite(r) => {
                self.handle_background_vision_write_result(r)
            }
            SessionInbound::ToolOutcome(o) => self.handle_worker_outcome(ws, relay, o),
        }
    }

    /// Updates `last_vision_push` ONLY after the Relay writer confirms actual socket write.
    /// Returns `false` on fatal write failure.
    pub fn handle_background_vision_write_result(&mut self, result: VisionWriteResult) -> bool {
        match result {
            VisionWriteResult::Written => {
                self.last_vision_push = Some(Instant::now());
                true
            }
            VisionWriteResult::Dropped(_) => true,
            VisionWriteResult::WriteFailed => false,
        }
    }

    pub fn handle_camera_snapshot_settlement(
        &mut self,
        ws: &WsWriterHandle,
        relay: &RelayWriterHandle,
        s: CameraSnapshotSettlement,
    ) -> bool {
        self.settle_camera_immediate(
            ws,
            relay,
            &s.call,
            s.speech_epoch,
            s.status,
            &s.payload,
            s.write_failed,
        )
    }

    pub fn handle_sync_tick(&mut self) -> bool {
        if self.sync_task.is_none() {
            let deps_clone = self.deps.clone();
            let check_divergence = !self.catalog_mismatch;
            let expected_catalog_gen = self.catalog.catalog_generation;
            self.sync_task = Some(tokio::task::spawn_blocking(move || {
                let diverged = check_divergence
                    && catalog_generation_diverged(&deps_clone, expected_catalog_gen);
                let opts = current_session_options(&deps_clone);
                (opts, diverged)
            }));
        }
        true
    }

    pub fn apply_refreshed_session_options(
        &mut self,
        ws: &WsWriterHandle,
        relay: &RelayWriterHandle,
        refreshed: Option<(SessionUpdateOptions, bool)>,
    ) -> bool {
        let Some((next_opts, diverged)) = refreshed else {
            return true;
        };
        if diverged && !self.catalog_mismatch {
            self.catalog_mismatch = true;
            if !ws.try_send_json(&status_event(
                None,
                VoiceStatusTone::Warn,
                "Skill catalog generation changed; ordinary motion writes paused until restart",
                None,
            )) {
                return false;
            }
        }
        let next_thin = self.deps.authority.is_agent_connected();
        if next_opts == self.opts && next_thin == self.thin_supervisor_mode {
            return true;
        }
        self.opts = next_opts;
        self.thin_supervisor_mode = next_thin;
        let updated = super::supervisor::build_session_update_for_mode(
            self.thin_supervisor_mode,
            &self.catalog.skills,
            self.deps.topology.as_ref(),
            &self.opts,
            &self.deps.config,
        );
        self.av_sync.on_session_update_sent();
        relay.try_send_json(&updated)
    }

    pub fn handle_agent_reply(
        &mut self,
        ws: &WsWriterHandle,
        relay: &RelayWriterHandle,
        reply: AgentReplyEvent,
    ) -> bool {
        self.speech_scheduler.handle_agent_reply(
            &self.deps,
            &self.state,
            self.relay_live,
            ws,
            relay,
            reply,
        )
    }

    pub fn handle_browser_text(
        &mut self,
        ws: &WsWriterHandle,
        relay: &RelayWriterHandle,
        raw: &str,
    ) -> bool {
        let Some(text) = super::supervisor::parse_browser_text_turn(raw) else {
            return true;
        };
        self.cancel.bump();
        self.speech_scheduler.clear_pending();
        let had_active = self.state.active_response_id().is_some();
        let epoch = self.state.on_barge_in(None, &self.cancel);
        if had_active {
            if !ws.try_send_json(&json!({ "type": "barge_in_stop_audio", "playback_epoch": epoch }))
            {
                return false;
            }
            if !relay.try_send_json(&json!({ "type": "response.cancel" })) {
                return false;
            }
        } else {
            self.speech_scheduler.reset_idle();
        }
        if self.vision_streaming_ready()
            && self
                .last_vision_push
                .is_none_or(|t| t.elapsed() >= self.deps.config.vision_fresh_threshold)
        {
            self.trigger_background_vision_fetch();
        }
        self.state.start_text_turn();
        self.deps.sampler.record_voice_turn_start(monotonic_ns());
        if !ws.try_send_json(&json!({ "type": "transcript_user", "text": text })) {
            return false;
        }
        if self.thin_supervisor_mode {
            let _ = self.deps.agent_hub.enqueue_user_turn("web_text", &text);
            return true;
        }
        super::supervisor::send_user_text_turn_to_relay(relay, &text)
    }

    pub fn handle_relay_frame(
        &mut self,
        ws: &WsWriterHandle,
        relay: &RelayWriterHandle,
        frame_type: u8,
        payload: Vec<u8>,
    ) -> bool {
        match frame_type {
            FRAME_SERVER_PCM16_TAGGED => {
                self.mark_relay_live(ws);
                let Some((resp_id, pcm)) = decode_tagged_pcm16(&payload) else {
                    return true;
                };
                let speaker_on = self.deps.media.streams().speaker_enabled;
                if self.state.allow_tagged_pcm(resp_id, speaker_on) {
                    self.deps.sampler.record_voice_audio_chunk(monotonic_ns());
                    return ws.try_send_media_pcm(pcm.to_vec());
                }
                true
            }
            FRAME_SERVER_JSON => {
                let Ok(ev) = serde_json::from_slice::<Value>(&payload) else {
                    return true;
                };
                self.handle_relay_json(ws, relay, ev)
            }
            _ => true,
        }
    }

    fn handle_relay_json(
        &mut self,
        ws: &WsWriterHandle,
        relay: &RelayWriterHandle,
        ev: Value,
    ) -> bool {
        let Some(ev_type) = ev.get("type").and_then(Value::as_str) else {
            return true;
        };
        match ev_type {
            "session.created" | "session.updated" => {
                if ev_type == "session.updated" {
                    self.av_sync.on_session_updated();
                }
                self.mark_relay_live(ws);
                true
            }
            "error" => {
                let msg = extract_upstream_error_message(&ev);
                match classify_upstream_realtime_error(&ev, &msg) {
                    UpstreamRealtimeError::ImageBeforeAudio => {
                        self.av_sync.on_append_image_before_audio_error();
                        return true;
                    }
                    UpstreamRealtimeError::UnknownFunctionCallId(cid)
                        if self.state.consume_superseded_relay_call_id(cid) =>
                    {
                        return true;
                    }
                    UpstreamRealtimeError::UnknownFunctionCallId(_)
                    | UpstreamRealtimeError::Other => {}
                }
                self.speech_scheduler.reset_idle();
                if !self.relay_live {
                    self.last_relay_error = Some(msg.clone());
                }
                ws.try_send_json(&status_event(None, VoiceStatusTone::Error, &msg, None))
            }
            "input_audio_buffer.speech_started" => {
                self.cancel.bump();
                self.speech_scheduler.clear_pending();
                let had_active = self.state.active_response_id().is_some();
                let epoch = self.state.on_barge_in(None, &self.cancel);
                self.state.start_audio_turn();
                self.av_sync.on_speech_started();
                spawn_async_aec_flush(&self.deps);
                if !ws.try_send_json(&json!({
                    "type": "barge_in_stop_audio",
                    "playback_epoch": epoch,
                })) {
                    return false;
                }
                if had_active {
                    let _ = relay.try_send_json(&json!({ "type": "response.cancel" }));
                } else {
                    self.speech_scheduler.reset_idle();
                }
                true
            }
            "input_audio_buffer.speech_stopped" => {
                let now_ns = monotonic_ns();
                self.av_sync.on_speech_stopped_at(now_ns);
                self.deps.sampler.record_voice_turn_start(now_ns);
                true
            }
            "input_audio_buffer.committed" => {
                self.state
                    .advance_audio_committed(ev.get("item_id").and_then(Value::as_str));
                self.av_sync.on_audio_buffer_committed_or_cleared();
                true
            }
            "conversation.item.input_audio_transcription.completed"
            | "response.audio_transcript.delta"
            | "response.text.delta"
            | "response.audio_transcript.done"
            | "response.text.done" => project_relay_transcript_event(ev_type, &ev, &self.state)
                .is_none_or(|payload| ws.try_send_json(&payload)),
            "response.created" => {
                let rid = extract_response_id(&ev);
                if let Ok((bound_rid, epoch)) =
                    self.state.on_response_created(rid, self.cancel.epoch())
                {
                    self.speech_scheduler.on_response_created();
                    self.deps.sampler.record_voice_response_created();
                    return ws.try_send_json(&json!({
                        "type": "assistant_turn_start",
                        "response_id": bound_rid,
                        "playback_epoch": epoch,
                    }));
                }
                true
            }
            "response.function_call_arguments.done" | "response.output_item.done" => {
                self.handle_tool_call_event(ws, relay, &ev)
            }
            "response.cancelled" => {
                if let Some(rid) = extract_response_id(&ev)
                    .or_else(|| self.state.active_response_id())
                    .map(str::to_owned)
                {
                    self.state.mark_cancelled(&rid, &self.cancel);
                }
                self.av_sync.on_response_done();
                self.speech_scheduler.reset_idle();
                true
            }
            "response.done" => {
                let rid = extract_response_id(&ev)
                    .or_else(|| self.state.active_response_id())
                    .unwrap_or("")
                    .trim()
                    .to_owned();
                if rid.is_empty() {
                    return true;
                }
                let completed_ok = ev
                    .get("response")
                    .and_then(|r| r.get("status"))
                    .and_then(Value::as_str)
                    == Some("completed");
                self.av_sync.on_response_done();
                let plan = self.state.on_response_done_continuation(
                    &self.deps.config,
                    &self.cancel,
                    &rid,
                    completed_ok,
                );
                let (ok, emitted_cont) = emit_continuation_plan(relay, plan);
                if !ok {
                    return false;
                }
                if !emitted_cont {
                    return self
                        .speech_scheduler
                        .on_response_done_no_continuation(&self.deps, relay);
                }
                true
            }
            _ => true,
        }
    }

    fn handle_tool_call_event(
        &mut self,
        ws: &WsWriterHandle,
        relay: &RelayWriterHandle,
        ev: &Value,
    ) -> bool {
        let Some(parsed) = parse_tool_call_event(
            ev,
            self.state.active_response_id(),
            self.deps.config.max_tool_args_bytes,
        ) else {
            return true;
        };
        let call = match parsed {
            Ok(c) => c,
            Err((stub, reason)) => {
                if !self
                    .state
                    .record_call_once(&stub.response_id, &stub.call_id)
                {
                    return true;
                }
                return self.reject_and_continue(ws, relay, &stub, reason);
            }
        };

        let cls = classify_tool_call(&call.name, &call.args);
        let rid = call.response_id.clone();
        let call_speech_epoch = self.state.response_speech_epoch(&rid);
        if cls == ToolClass::EmergencyStop {
            if !self.state.record_estop_once(&rid, &call.call_id) {
                return true;
            }
            let protocol_conflict =
                call.call_id.is_empty() || self.state.has_seen_call(&rid, &call.call_id);
            self.cancel.bump();
            let _ = ws.try_send_json(&build_tool_action_ws_event(&call));
            let session_guard = self.state.guard();
            // Latch hardware E-Stop and record `estop_latched` + `settled_calls` on the bound
            // turn BEFORE `mark_response_estop` unbinds `rid` and mutes trailing response audio.
            latch_and_spawn_estop_settlement(
                &self.deps,
                &session_guard,
                &self.channels.session_tx,
                call,
                call_speech_epoch,
                protocol_conflict,
            );
            self.state.mark_response_estop(&rid);
            return true;
        }
        if !self.state.record_call_once(&rid, &call.call_id) {
            return true;
        }
        if call.name == "delegate_robot_task" {
            let handle = self.state.response_handle(&rid);
            if !ws.try_send_json(&build_tool_action_ws_event(&call)) {
                return false;
            }
            let (status, payload) = adjudicate_and_delegate_robot_task(
                &self.deps,
                &self.state,
                &self.cancel,
                &call,
                handle.as_deref(),
                call_speech_epoch,
            );
            return self.settle_and_mark_continuation(
                ws,
                relay,
                &call,
                call_speech_epoch,
                status,
                &payload,
            );
        }
        match cls {
            ToolClass::EmergencyStop => unreachable!(),
            ToolClass::SafetyExit => {
                let _ = self
                    .state
                    .prepare_safety_exit_for_response(&rid, &self.cancel);
                if !ws.try_send_json(&build_tool_action_ws_event(&call)) {
                    return false;
                }
                spawn_safety_exit_settlement(
                    &self.deps,
                    self.state.guard(),
                    &self.channels.session_tx,
                    call,
                    call_speech_epoch,
                );
                true
            }
            ToolClass::Unknown => self.reject_and_continue(ws, relay, &call, "unknown_tool"),
            ToolClass::ReadOnly | ToolClass::OrdinaryMotionWrite => {
                if cls == ToolClass::OrdinaryMotionWrite && self.catalog_mismatch {
                    return self.reject_and_continue(
                        ws,
                        relay,
                        &call,
                        "catalog_generation_mismatch",
                    );
                }
                let handle = self.state.response_handle(&rid);
                if let Some(ref h) = handle {
                    if let Err(reason) = h.verify_executable(&self.cancel) {
                        return self.reject_and_continue(ws, relay, &call, reason);
                    }
                } else if self.state.is_cancelled(&rid) {
                    return self.reject_and_continue(ws, relay, &call, "turn_interrupted");
                }
                // Bind `skill_set_input` strictly at enqueue time.
                let pinned_input = (call.name == "skill_set_input")
                    .then(|| cached_active_policy_execution(&self.deps))
                    .flatten();
                if !ws.try_send_json(&build_tool_action_ws_event(&call)) {
                    return false;
                }
                let job = ToolWorkerJob {
                    session_id: self.state.session_id,
                    call,
                    response: handle,
                    pinned_input,
                    available_pose_presets: self.opts.available_pose_presets.clone(),
                    speech_epoch: call_speech_epoch,
                };
                match self.channels.tool_tx.try_send(job) {
                    Ok(()) => {
                        self.state.record_in_flight_start(&rid);
                        true
                    }
                    Err(mpsc::error::TrySendError::Full(rejected)) => {
                        let payload = json!({ "ok": false, "reason": "tool_queue_overloaded" });
                        self.settle_and_mark_continuation(
                            ws,
                            relay,
                            &rejected.call,
                            rejected.speech_epoch,
                            "rejected",
                            &payload,
                        )
                    }
                    Err(mpsc::error::TrySendError::Closed(_)) => false,
                }
            }
        }
    }

    pub fn handle_safety_exit_outcome(
        &mut self,
        ws: &WsWriterHandle,
        relay: &RelayWriterHandle,
        o: SafetyExitOutcome,
    ) -> bool {
        if o.is_estop {
            return self.settle_call(ws, relay, &o.call, o.speech_epoch, o.status, &o.payload);
        }
        self.settle_and_finish_in_flight(ws, relay, &o.call, o.speech_epoch, o.status, &o.payload)
    }

    pub fn handle_worker_outcome(
        &mut self,
        ws: &WsWriterHandle,
        relay: &RelayWriterHandle,
        o: ToolWorkerOutcome,
    ) -> bool {
        match o.result {
            ToolExecutionResult::Settled { status, payload } => self.settle_and_finish_in_flight(
                ws,
                relay,
                &o.call,
                o.speech_epoch,
                status,
                &payload,
            ),
            ToolExecutionResult::SettleCameraSnapshot {
                frame,
                remaining_steps,
            } => {
                let tx = self.channels.session_tx.clone();
                let call_for_imm = o.call.clone();
                match resolve_camera_snapshot_settlement(
                    &self.deps,
                    relay,
                    &mut self.av_sync,
                    &self.cancel,
                    o.call,
                    o.speech_epoch,
                    frame,
                    remaining_steps,
                    o.expected_epoch,
                    move |settlement| {
                        send_inbound_nonblocking(&tx, SessionInbound::CameraSnapshot(settlement));
                    },
                ) {
                    CameraSnapshotResolution::Immediate {
                        status,
                        payload,
                        write_failed,
                    } => self.settle_camera_immediate(
                        ws,
                        relay,
                        &call_for_imm,
                        o.speech_epoch,
                        status,
                        &payload,
                        write_failed,
                    ),
                    CameraSnapshotResolution::Queued => true,
                }
            }
        }
    }
}
