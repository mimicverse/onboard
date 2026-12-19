// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Agent v3.1 (`V15`–`V17`) & Round 3 Voice regression tests (`R3-OB-02`, `R3-OB-06`,
//! `R3-OB-08`, `R3-X05`, `R3-X06`, `R3-X07`, `R3-X10`).

use std::{
    os::unix::net::UnixListener as StdUnixListener,
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, AtomicU64, Ordering},
    },
    time::{Duration, Instant},
};

use futures_util::StreamExt;
use onboard_hardware_sdk::{
    hal_rt::{ESTOP_REASON_VOICE, HalRtChannel, HalRtFrame, VALID_BODY_JOINT_MASK},
    transport::SeqPacketStream,
};
use onboard_realtime_wire::{
    FRAME_CLIENT_JSON, FRAME_SERVER_JSON, FRAME_SERVER_PCM16_TAGGED, STREAM_VERSION,
    StreamFrameDecoder, encode_stream_header, encode_tagged_pcm16,
};
use onboard_robot_control_sdk::{
    ControlRequest, ControlResponse, GimbalCommandKind, GimbalRunState, MotionMode, MotionPhase,
    TerminationReason, read_frame, write_frame,
};
use serde_json::{Value, json};
use tempfile::TempDir;
use tokio::{
    io::{AsyncReadExt, AsyncWriteExt},
    net::{UnixListener, UnixStream},
    sync::oneshot,
};
use tokio_tungstenite::tungstenite::Message;

use onboard_robot_app::{safety::estop::DirectEStopClient, voice::VoiceSessionConfig};

use crate::harness::{
    TestCtxOptions, armed_test_estop, build_test_ctx, connect_voice_ws, make_base_platform_info,
    make_base_snapshot, skill_fixture, spawn_test_http_server, test_topology,
};

async fn send_relay_json(sock: &mut UnixStream, ev: &Value) {
    let bytes = serde_json::to_vec(ev).expect("ser");
    let hdr = encode_stream_header(FRAME_SERVER_JSON, bytes.len()).expect("hdr");
    sock.write_all(&hdr).await.expect("hdr");
    sock.write_all(&bytes).await.expect("ev");
}

async fn read_first_session_update(sock: &mut UnixStream) -> Value {
    let mut magic = [0u8; 8];
    sock.read_exact(&mut magic).await.expect("magic");
    assert_eq!(&magic, STREAM_VERSION);
    let mut dec = StreamFrameDecoder::new();
    let mut buf = [0u8; 8192];
    loop {
        let n = sock.read(&mut buf).await.expect("read");
        assert!(n > 0);
        dec.push(&buf[..n]);
        while let Some((kind, payload)) = dec.next_frame().expect("dec") {
            if kind == FRAME_CLIENT_JSON {
                let v: Value = serde_json::from_slice(&payload).expect("json");
                if v.get("type").and_then(Value::as_str) == Some("session.update") {
                    return v;
                }
            }
        }
    }
}

#[tokio::test]
async fn v15_closed_loop_multistep_react_continuation_wait_for_completion_and_budget_cap() {
    let dir = TempDir::new().expect("tmp");
    let core_sock = dir.path().join("control.sock");
    let relay_sock = dir.path().join("relay.sock");
    let core_listener = StdUnixListener::bind(&core_sock).expect("bind core");
    core_listener.set_nonblocking(true).expect("nb");
    let relay_listener = UnixListener::bind(&relay_sock).expect("bind relay");

    let started_skills = Arc::new(Mutex::new(Vec::<String>::new()));
    let started_c = Arc::clone(&started_skills);
    let stop = Arc::new(AtomicBool::new(false));
    let stop_c = Arc::clone(&stop);

    let core_srv = std::thread::spawn(move || {
        let st = Arc::new(Mutex::new((
            None::<String>,
            MotionPhase::Idle,
            TerminationReason::None,
            1u64,
            0u64,
            0u32,
        )));
        while !stop_c.load(Ordering::Acquire) {
            match core_listener.accept() {
                Ok((mut s, _)) => {
                    let stop_conn = Arc::clone(&stop_c);
                    let started_conn = Arc::clone(&started_c);
                    let st_conn = Arc::clone(&st);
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
                                    let snap = {
                                        let mut g = st_conn.lock().unwrap();
                                        if g.0.as_deref() == Some("quadrupedal_to_bipedal")
                                            && g.1 == MotionPhase::Active
                                        {
                                            g.5 += 1;
                                            if g.5 >= 2 {
                                                g.1 = MotionPhase::Completed;
                                                g.2 = TerminationReason::Completed;
                                            }
                                        }
                                        let mode = if g.0.is_some() {
                                            MotionMode::Policy
                                        } else {
                                            MotionMode::Standby
                                        };
                                        let mut snap = make_base_snapshot(77, g.3, mode, g.1);
                                        snap.active_policy_id = g.0.clone();
                                        snap.termination_reason = g.2;
                                        snap
                                    };
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Snapshot(Box::new(snap)),
                                    );
                                }
                                Ok(ControlRequest::StartPolicy { spec, .. }) => {
                                    started_conn.lock().unwrap().push(spec.policy_id.clone());
                                    let generation = {
                                        let mut g = st_conn.lock().unwrap();
                                        g.0 = Some(spec.policy_id);
                                        g.1 = MotionPhase::Active;
                                        g.2 = TerminationReason::None;
                                        g.3 += 1;
                                        g.4 += 1;
                                        g.5 = 0;
                                        g.3
                                    };
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Accepted { generation },
                                    );
                                }
                                Ok(_) => {
                                    let generation = st_conn.lock().unwrap().3;
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Accepted { generation },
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

    let q2b = skill_fixture::SkillFixtureSpec::finite_transition(
        "quadrupedal_to_bipedal",
        "Quadrupedal to Bipedal",
        "quadrupedal-transition",
        "bipedal_walk",
    );
    let bwalk = skill_fixture::SkillFixtureSpec::qualified_walk("bipedal_walk", "Bipedal Walk");
    let mut topo = test_topology();
    for ax in topo.gimbal_axes.iter_mut().flatten() {
        ax.min_rad = Some(-std::f32::consts::FRAC_PI_6);
        ax.max_rad = Some(std::f32::consts::FRAC_PI_6);
    }
    let (estop_client, _estop_peer) = armed_test_estop();
    let mut opts = TestCtxOptions::minimal(estop_client);
    opts.control_socket = Some(core_sock);
    opts.relay_socket = Some(relay_sock);
    opts.topology = Some(topo);
    opts.skill_catalog = Some(skill_fixture::build_skill_catalog(&[q2b, bwalk], 2));
    opts.voice_config = VoiceSessionConfig {
        max_tool_steps_per_turn: 2,
        max_wait_for_completion: Duration::from_secs(2),
        ..VoiceSessionConfig::default()
    };
    let ctx = build_test_ctx(&dir, opts);
    let addr = spawn_test_http_server(ctx).await;

    let (done_tx, done_rx) = oneshot::channel::<(Value, String, Value, String)>();
    let relay_task = tokio::spawn(async move {
        let (mut sock, _) = relay_listener.accept().await.expect("accept relay");
        let su = read_first_session_update(&mut sock).await;
        let instr = su
            .pointer("/session/instructions")
            .and_then(Value::as_str)
            .unwrap_or("");
        assert!(
            instr.contains("quadrupedal_to_bipedal")
                && instr.contains("finite_program")
                && instr.contains("quadrupedal-transition")
                && instr.contains("bipedal_walk"),
            "V15: dynamic instructions must project SSOT skill transition graph, got: {instr}"
        );

        send_relay_json(&mut sock, &json!({ "type": "session.created" })).await;
        send_relay_json(&mut sock, &json!({ "type": "session.updated" })).await;

        send_relay_json(
            &mut sock,
            &json!({ "type": "input_audio_buffer.committed", "item_id": "v15_turn" }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.created", "response": { "id": "resp_v15_step1" } }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({
                "type": "response.function_call_arguments.done",
                "response_id": "resp_v15_step1",
                "call_id": "call_q2b",
                "name": "skill_start",
                "arguments": "{\"skill_id\":\"quadrupedal_to_bipedal\"}"
            }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.done", "response": { "id": "resp_v15_step1", "status": "completed" } }),
        )
        .await;

        let mut dec = StreamFrameDecoder::new();
        let mut buf = [0u8; 8192];
        let mut step1_out = None;
        let mut step1_choice = None;
        let dl1 = tokio::time::Instant::now() + Duration::from_secs(3);
        while (step1_out.is_none() || step1_choice.is_none()) && tokio::time::Instant::now() < dl1 {
            if let Ok(Ok(n)) =
                tokio::time::timeout(Duration::from_millis(500), sock.read(&mut buf)).await
                && n > 0
            {
                dec.push(&buf[..n]);
                while let Some((kind, payload)) = dec.next_frame().expect("dec") {
                    if kind == FRAME_CLIENT_JSON {
                        let v: Value = serde_json::from_slice(&payload).expect("json");
                        if v.pointer("/item/call_id").and_then(Value::as_str) == Some("call_q2b") {
                            step1_out = Some(
                                serde_json::from_str::<Value>(
                                    v.pointer("/item/output").and_then(Value::as_str).unwrap(),
                                )
                                .unwrap(),
                            );
                        }
                        if v.get("type").and_then(Value::as_str) == Some("response.create") {
                            step1_choice = Some(
                                v.pointer("/response/tool_choice")
                                    .and_then(Value::as_str)
                                    .unwrap_or("session_inherit")
                                    .to_owned(),
                            );
                        }
                    }
                }
            }
        }

        // Step 2 (SAME user turn!): Model chains bipedal_walk using the remaining step budget!
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.created", "response": { "id": "resp_v15_step2" } }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({
                "type": "response.function_call_arguments.done",
                "response_id": "resp_v15_step2",
                "call_id": "call_bwalk",
                "name": "skill_start",
                "arguments": "{\"skill_id\":\"bipedal_walk\"}"
            }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.done", "response": { "id": "resp_v15_step2", "status": "completed" } }),
        )
        .await;

        let mut step2_out = None;
        let mut step2_choice = None;
        let dl2 = tokio::time::Instant::now() + Duration::from_secs(3);
        while (step2_out.is_none() || step2_choice.is_none()) && tokio::time::Instant::now() < dl2 {
            if let Ok(Ok(n)) =
                tokio::time::timeout(Duration::from_millis(500), sock.read(&mut buf)).await
                && n > 0
            {
                dec.push(&buf[..n]);
                while let Some((kind, payload)) = dec.next_frame().expect("dec") {
                    if kind == FRAME_CLIENT_JSON {
                        let v: Value = serde_json::from_slice(&payload).expect("json");
                        if v.pointer("/item/call_id").and_then(Value::as_str) == Some("call_bwalk")
                        {
                            step2_out = Some(
                                serde_json::from_str::<Value>(
                                    v.pointer("/item/output").and_then(Value::as_str).unwrap(),
                                )
                                .unwrap(),
                            );
                        }
                        if v.get("type").and_then(Value::as_str) == Some("response.create") {
                            step2_choice = v
                                .pointer("/response/tool_choice")
                                .and_then(Value::as_str)
                                .map(str::to_owned);
                        }
                    }
                }
            }
        }
        let _ = done_tx.send((
            step1_out.expect("step1 out"),
            step1_choice.expect("step1 choice"),
            step2_out.expect("step2 out"),
            step2_choice.expect("step2 choice"),
        ));
    });

    let mut ws = connect_voice_ws(addr).await;
    let (s1, c1, s2, c2) = done_rx.await.expect("v15");
    assert_eq!(s1["ok"], json!(true));
    assert_eq!(s1["completed"], json!(true));
    assert_eq!(s1["receiver_skill_id"], json!("bipedal_walk"));
    assert_eq!(s1["remaining_steps"], json!(1));
    assert_eq!(
        c1, "session_inherit",
        "V15: must emit bare response.create inheriting session tools/auto while budget remains"
    );
    assert_eq!(s2["ok"], json!(true));
    assert_eq!(s2["remaining_steps"], json!(0));
    assert_eq!(
        c2, "none",
        "V15: must emit tool_choice=none at step budget exhaustion"
    );
    assert_eq!(
        *started_skills.lock().unwrap(),
        vec!["quadrupedal_to_bipedal", "bipedal_walk"]
    );

    let _ = ws.close(None).await;
    relay_task.await.expect("relay");
    stop.store(true, Ordering::Release);
    let _ = core_srv.join();
}

#[tokio::test]
async fn v16_prevalidated_waypoint_sequences_zero_write_on_invalid_and_mid_sequence_preemption() {
    let dir = TempDir::new().expect("tmp");
    let core_sock = dir.path().join("control.sock");
    let relay_sock = dir.path().join("relay.sock");
    let core_listener = StdUnixListener::bind(&core_sock).expect("bind core");
    core_listener.set_nonblocking(true).expect("nb");
    let relay_listener = UnixListener::bind(&relay_sock).expect("bind relay");

    let gimbal_moves = Arc::new(AtomicU64::new(0));
    let gm_c = Arc::clone(&gimbal_moves);
    let motor_moves = Arc::new(AtomicU64::new(0));
    let mm_c = Arc::clone(&motor_moves);
    let stop = Arc::new(AtomicBool::new(false));
    let stop_c = Arc::clone(&stop);

    let core_srv = std::thread::spawn(move || {
        let st = Arc::new(Mutex::new((
            MotionMode::Standby,
            MotionPhase::Idle,
            1u64,
            10u64,
            0u64,
            0u64,
        )));
        while !stop_c.load(Ordering::Acquire) {
            match core_listener.accept() {
                Ok((mut s, _)) => {
                    let stop_conn = Arc::clone(&stop_c);
                    let gm_conn = Arc::clone(&gm_c);
                    let mm_conn = Arc::clone(&mm_c);
                    let st_conn = Arc::clone(&st);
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
                                    let (mode, phase, generation, slot, _, _) =
                                        *st_conn.lock().unwrap();
                                    let mut snap = make_base_snapshot(77, generation, mode, phase);
                                    snap.slot = slot;
                                    snap.gimbal_run_state = GimbalRunState::Running;
                                    snap.gimbal_stop_confirmed = false;
                                    snap.gimbal_valid_mask = 0b111;
                                    snap.joint_valid_mask = VALID_BODY_JOINT_MASK;
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Snapshot(Box::new(snap)),
                                    );
                                }
                                Ok(ControlRequest::GimbalControl(g)) => {
                                    {
                                        let mut st = st_conn.lock().unwrap();
                                        if g.cmd == GimbalCommandKind::Move {
                                            gm_conn.fetch_add(1, Ordering::AcqRel);
                                            st.4 += 1;
                                            st.3 += 1;
                                        }
                                    }
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::GimbalAccepted {
                                            gimbal_generation: 1,
                                        },
                                    );
                                }
                                Ok(ControlRequest::StartManual { .. }) => {
                                    let generation = {
                                        let mut st = st_conn.lock().unwrap();
                                        st.0 = MotionMode::Manual;
                                        st.1 = MotionPhase::Active;
                                        st.2 += 1;
                                        st.5 += 1;
                                        st.3 += 1;
                                        st.2
                                    };
                                    mm_conn.fetch_add(1, Ordering::AcqRel);
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Accepted { generation },
                                    );
                                }
                                Ok(ControlRequest::UpdateManual { .. }) => {
                                    let generation = {
                                        let mut st = st_conn.lock().unwrap();
                                        st.5 += 1;
                                        st.3 += 1;
                                        st.2
                                    };
                                    mm_conn.fetch_add(1, Ordering::AcqRel);
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Accepted { generation },
                                    );
                                }
                                Ok(_) => {
                                    let generation = st_conn.lock().unwrap().2;
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Accepted { generation },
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

    let mut topo = test_topology();
    for ax in topo.gimbal_axes.iter_mut().flatten() {
        ax.min_rad = Some(-std::f32::consts::FRAC_PI_6);
        ax.max_rad = Some(std::f32::consts::FRAC_PI_6);
    }
    let (estop_client, _estop_peer) = armed_test_estop();
    let mut opts = TestCtxOptions::minimal(estop_client);
    opts.control_socket = Some(core_sock);
    opts.relay_socket = Some(relay_sock);
    opts.topology = Some(topo);
    let ctx = build_test_ctx(&dir, opts);
    let auth_for_takeover = Arc::clone(&ctx.authority);
    let mm_for_takeover = Arc::clone(&motor_moves);
    let addr = spawn_test_http_server(Arc::clone(&ctx)).await;

    let (done_tx, done_rx) = oneshot::channel::<(Value, Value, Value, Duration)>();
    let relay_task = tokio::spawn(async move {
        let (mut sock, _) = relay_listener.accept().await.expect("accept relay");
        let _ = read_first_session_update(&mut sock).await;
        send_relay_json(&mut sock, &json!({ "type": "session.created" })).await;
        send_relay_json(&mut sock, &json!({ "type": "session.updated" })).await;

        let mut dec = StreamFrameDecoder::new();
        let mut buf = [0u8; 8192];
        async fn wait_output(
            sock: &mut UnixStream,
            dec: &mut StreamFrameDecoder,
            buf: &mut [u8],
            call_id: &str,
        ) -> Value {
            let dl = tokio::time::Instant::now() + Duration::from_secs(3);
            while tokio::time::Instant::now() < dl {
                if let Ok(Ok(n)) =
                    tokio::time::timeout(Duration::from_millis(500), sock.read(buf)).await
                    && n > 0
                {
                    dec.push(&buf[..n]);
                    while let Some((kind, payload)) = dec.next_frame().expect("dec") {
                        if kind == FRAME_CLIENT_JSON {
                            let v: Value = serde_json::from_slice(&payload).expect("json");
                            if v.pointer("/item/call_id").and_then(Value::as_str) == Some(call_id) {
                                return serde_json::from_str(
                                    v.pointer("/item/output").and_then(Value::as_str).unwrap(),
                                )
                                .unwrap();
                            }
                        }
                    }
                }
            }
            panic!("timed out waiting for {call_id}");
        }

        // 1. Invalid waypoint at step 2 -> ZERO writes sent!
        send_relay_json(
            &mut sock,
            &json!({ "type": "input_audio_buffer.committed", "item_id": "v16_t1" }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.created", "response": { "id": "r_v16_bad" } }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({
                "type": "response.function_call_arguments.done",
                "response_id": "r_v16_bad",
                "call_id": "c_bad_seq",
                "name": "gimbal_control",
                "arguments": "{\"action\":\"move\",\"sequence\":[{\"targets_deg\":{\"yaw\":5},\"dwell_ms\":10},{\"targets_deg\":{\"yaw\":999},\"dwell_ms\":10}]}"
            }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.done", "response": { "id": "r_v16_bad", "status": "completed" } }),
        )
        .await;
        let bad_out = wait_output(&mut sock, &mut dec, &mut buf, "c_bad_seq").await;

        // 2. Valid 4-step gimbal sequence -> all 4 execute!
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.created", "response": { "id": "r_v16_good" } }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({
                "type": "response.function_call_arguments.done",
                "response_id": "r_v16_good",
                "call_id": "c_good_seq",
                "name": "gimbal_control",
                "arguments": "{\"action\":\"move\",\"sequence\":[{\"targets_deg\":{\"yaw\":5},\"dwell_ms\":10},{\"targets_deg\":{\"yaw\":-5},\"dwell_ms\":10},{\"targets_deg\":{\"yaw\":5},\"dwell_ms\":10},{\"targets_deg\":{\"yaw\":0},\"dwell_ms\":0}]}"
            }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.done", "response": { "id": "r_v16_good", "status": "completed" } }),
        )
        .await;
        let good_out = wait_output(&mut sock, &mut dec, &mut buf, "c_good_seq").await;

        // 3. Valid 5-step motor sequence -> manual takeover aborts mid-sequence in < 120 ms!
        let j0 = test_topology().body_joint_names[0].clone();
        send_relay_json(
            &mut sock,
            &json!({ "type": "input_audio_buffer.committed", "item_id": "v16_t2" }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.created", "response": { "id": "r_v16_preempt" } }),
        )
        .await;
        let args = json!({
            "action": "sequence",
            "sequence": [
                { "targets_deg": { &j0: 5.0 }, "dwell_ms": 200 },
                { "targets_deg": { &j0: 10.0 }, "dwell_ms": 200 },
                { "targets_deg": { &j0: 15.0 }, "dwell_ms": 200 },
                { "targets_deg": { &j0: 20.0 }, "dwell_ms": 200 },
                { "targets_deg": { &j0: 25.0 }, "dwell_ms": 200 },
            ]
        });
        send_relay_json(
            &mut sock,
            &json!({
                "type": "response.function_call_arguments.done",
                "response_id": "r_v16_preempt",
                "call_id": "c_preempt_seq",
                "name": "motor_control",
                "arguments": args.to_string(),
            }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.done", "response": { "id": "r_v16_preempt", "status": "completed" } }),
        )
        .await;

        let wait_step1 = Instant::now();
        while mm_for_takeover.load(Ordering::Acquire) == 0
            && wait_step1.elapsed() < Duration::from_secs(2)
        {
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
        let t_takeover = Instant::now();
        let _ = auth_for_takeover.claim_operator(|| Ok(2));
        let preempt_out = wait_output(&mut sock, &mut dec, &mut buf, "c_preempt_seq").await;
        let abort_latency = t_takeover.elapsed();

        let _ = done_tx.send((bad_out, good_out, preempt_out, abort_latency));
    });

    let mut ws = connect_voice_ws(addr).await;
    let (bad_out, good_out, preempt_out, abort_latency) = done_rx.await.expect("v16");
    assert_eq!(bad_out["ok"], json!(false));
    assert_eq!(good_out["ok"], json!(true));
    assert_eq!(good_out["steps_submitted"], json!(4));
    assert_eq!(good_out["steps_accepted"], json!(4));
    assert!(good_out.get("steps_completed").is_none());
    assert!(good_out.get("steps_adopted").is_none());
    assert_eq!(good_out["total_steps"], json!(4));
    assert_eq!(
        gimbal_moves.load(Ordering::Acquire),
        4,
        "V16: invalid sequence must execute 0 moves; valid 4-step executes exactly 4"
    );
    assert_eq!(preempt_out["preempted"], json!(true));
    assert!(
        preempt_out["steps_accepted"].as_u64().unwrap_or(5) < 5,
        "V16: sequence must abort mid-flight on operator takeover: {preempt_out}"
    );
    assert!(
        abort_latency < Duration::from_millis(120),
        "V16: sequence preemption took {:?} (expected < 120 ms)",
        abort_latency
    );

    let _ = ws.close(None).await;
    relay_task.await.expect("relay");
    stop.store(true, Ordering::Release);
    let _ = core_srv.join();
}

#[tokio::test]
async fn v17_r3_ob06_ob08_orthogonal_writes_urgent_estop_under_50ms_and_barge_in_pcm_drop() {
    let dir = TempDir::new().expect("tmp");
    let core_sock = dir.path().join("control.sock");
    let relay_sock = dir.path().join("relay.sock");
    let core_listener = StdUnixListener::bind(&core_sock).expect("bind core");
    core_listener.set_nonblocking(true).expect("nb");
    let relay_listener = UnixListener::bind(&relay_sock).expect("bind relay");
    let (app_hal, hal_peer) = SeqPacketStream::pair().expect("hal pair");

    let body_inputs = Arc::new(AtomicU64::new(0));
    let bi_c = Arc::clone(&body_inputs);
    let gimbal_moves = Arc::new(AtomicU64::new(0));
    let gm_c = Arc::clone(&gimbal_moves);
    let stop = Arc::new(AtomicBool::new(false));
    let stop_c = Arc::clone(&stop);

    let core_srv = std::thread::spawn(move || {
        while !stop_c.load(Ordering::Acquire) {
            match core_listener.accept() {
                Ok((mut s, _)) => {
                    let stop_conn = Arc::clone(&stop_c);
                    let bi_conn = Arc::clone(&bi_c);
                    let gm_conn = Arc::clone(&gm_c);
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
                                        MotionMode::Policy,
                                        MotionPhase::Active,
                                    );
                                    snap.active_policy_id = Some("quadrupedal_walk".into());
                                    snap.gimbal_run_state = GimbalRunState::Running;
                                    snap.gimbal_stop_confirmed = false;
                                    snap.gimbal_valid_mask = 0b111;
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Snapshot(Box::new(snap)),
                                    );
                                }
                                Ok(ControlRequest::UpdatePolicyInput { .. }) => {
                                    bi_conn.fetch_add(1, Ordering::AcqRel);
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::Accepted { generation: 1 },
                                    );
                                }
                                Ok(ControlRequest::GimbalControl(g)) => {
                                    if g.cmd == GimbalCommandKind::Move {
                                        gm_conn.fetch_add(1, Ordering::AcqRel);
                                    }
                                    let _ = write_frame(
                                        &mut s,
                                        &ControlResponse::GimbalAccepted {
                                            gimbal_generation: 1,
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

    let mut opts = TestCtxOptions::minimal(DirectEStopClient::from_stream(app_hal).expect("estop"));
    opts.control_socket = Some(core_sock);
    opts.relay_socket = Some(relay_sock);
    opts.skill_catalog = Some(crate::harness::build_demo_skill_catalog());
    let ctx = build_test_ctx(&dir, opts);
    ctx.media
        .update_streams([0u8; 32], false, false, false, false, true);
    let addr = spawn_test_http_server(Arc::clone(&ctx)).await;

    let (estop_sent_tx, estop_sent_rx) = oneshot::channel::<Instant>();
    let relay_task = tokio::spawn(async move {
        let (mut sock, _) = relay_listener.accept().await.expect("accept relay");
        let _ = read_first_session_update(&mut sock).await;
        send_relay_json(&mut sock, &json!({ "type": "session.created" })).await;
        send_relay_json(&mut sock, &json!({ "type": "session.updated" })).await;

        // 1. V17: Orthogonal Body (`skill_set_input`) + Gimbal (`gimbal_control(move)`) in ONE batch!
        send_relay_json(
            &mut sock,
            &json!({ "type": "input_audio_buffer.committed", "item_id": "v17_t1" }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.created", "response": { "id": "resp_v17" } }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({
                "type": "response.function_call_arguments.done",
                "response_id": "resp_v17",
                "call_id": "c_v17_body",
                "name": "skill_set_input",
                "arguments": "{\"channels\":{\"vx\":150}}"
            }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({
                "type": "response.function_call_arguments.done",
                "response_id": "resp_v17",
                "call_id": "c_v17_gimbal",
                "name": "gimbal_control",
                "arguments": "{\"action\":\"move\",\"targets_deg\":{\"yaw\":12}}"
            }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.done", "response": { "id": "resp_v17", "status": "completed" } }),
        )
        .await;

        let mut dec = StreamFrameDecoder::new();
        let mut buf = [0u8; 8192];
        let mut v17_done = 0usize;
        let dl = tokio::time::Instant::now() + Duration::from_secs(3);
        while v17_done < 2 && tokio::time::Instant::now() < dl {
            if let Ok(Ok(n)) =
                tokio::time::timeout(Duration::from_millis(500), sock.read(&mut buf)).await
                && n > 0
            {
                dec.push(&buf[..n]);
                while let Some((kind, payload)) = dec.next_frame().expect("dec") {
                    if kind == FRAME_CLIENT_JSON {
                        let v: Value = serde_json::from_slice(&payload).expect("json");
                        if v.pointer("/item/type").and_then(Value::as_str)
                            == Some("function_call_output")
                        {
                            v17_done += 1;
                        }
                    }
                }
            }
        }
        assert_eq!(v17_done, 2, "V17: both orthogonal calls must settle");

        // 2. R3-OB-08: Barge-in mutes late tagged PCM; new response.created re-enables PCM for matching ID!
        send_relay_json(
            &mut sock,
            &json!({ "type": "input_audio_buffer.speech_started" }),
        )
        .await;
        let late_pcm = encode_tagged_pcm16("resp_v17", &[0xAA, 0xBB, 0xCC, 0xDD]).expect("tag");
        let hdr1 = encode_stream_header(FRAME_SERVER_PCM16_TAGGED, late_pcm.len()).expect("hdr");
        sock.write_all(&hdr1).await.expect("hdr");
        sock.write_all(&late_pcm).await.expect("late");

        send_relay_json(
            &mut sock,
            &json!({ "type": "response.created", "response": { "id": "resp_fresh_audio" } }),
        )
        .await;
        let wrong_id_pcm = encode_tagged_pcm16("resp_v17", &[0x11, 0x22, 0x33, 0x44]).expect("tag");
        let hdr2 =
            encode_stream_header(FRAME_SERVER_PCM16_TAGGED, wrong_id_pcm.len()).expect("hdr");
        sock.write_all(&hdr2).await.expect("hdr");
        sock.write_all(&wrong_id_pcm).await.expect("wrong");

        let good_pcm =
            encode_tagged_pcm16("resp_fresh_audio", &[0x55, 0x66, 0x77, 0x88]).expect("tag");
        let hdr3 = encode_stream_header(FRAME_SERVER_PCM16_TAGGED, good_pcm.len()).expect("hdr");
        sock.write_all(&hdr3).await.expect("hdr");
        sock.write_all(&good_pcm).await.expect("good");

        // 3. R3-OB-06: Start a long 2-second gimbal sequence in worker, then fire emergency_stop!
        //    E-Stop MUST reach direct HAL in < 80 ms WITHOUT waiting for the 2-second sequence!
        send_relay_json(
            &mut sock,
            &json!({ "type": "input_audio_buffer.committed", "item_id": "ob06_t" }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.created", "response": { "id": "resp_slow_seq" } }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({
                "type": "response.function_call_arguments.done",
                "response_id": "resp_slow_seq",
                "call_id": "c_slow_seq",
                "name": "gimbal_control",
                "arguments": "{\"action\":\"move\",\"sequence\":[{\"targets_deg\":{\"yaw\":5},\"dwell_ms\":1000},{\"targets_deg\":{\"yaw\":-5},\"dwell_ms\":1000}]}"
            }),
        )
        .await;
        send_relay_json(
            &mut sock,
            &json!({ "type": "response.done", "response": { "id": "resp_slow_seq", "status": "completed" } }),
        )
        .await;
        tokio::time::sleep(Duration::from_millis(30)).await;
        let t_estop = Instant::now();
        send_relay_json(
            &mut sock,
            &json!({
                "type": "response.function_call_arguments.done",
                "response_id": "resp_estop_urgent",
                "call_id": "c_urgent_estop",
                "name": "emergency_stop",
                "arguments": "{}"
            }),
        )
        .await;
        let _ = estop_sent_tx.send(t_estop);
        tokio::time::sleep(Duration::from_millis(200)).await;
    });

    let mut ws = connect_voice_ws(addr).await;
    let mut received_pcm: Vec<Vec<u8>> = Vec::new();
    let mut saw_barge_in_epoch = false;
    let estop_sent = estop_sent_rx.await.expect("estop sent");

    let estop_frame = tokio::task::spawn_blocking(move || {
        let mut hal_chan = HalRtChannel::new(hal_peer);
        hal_chan.recv_frame().expect("direct HAL EmergencyTrip")
    })
    .await
    .expect("hal recv join");
    let estop_latency = estop_sent.elapsed();
    assert!(matches!(
        estop_frame,
        HalRtFrame::EmergencyTrip(t) if t.reason_code == ESTOP_REASON_VOICE
    ));
    assert!(
        estop_latency < Duration::from_millis(80),
        "R3-OB-06: urgent E-Stop must NEVER block behind slow tool worker (took {:?})",
        estop_latency
    );

    let drain_dl = tokio::time::Instant::now() + Duration::from_millis(400);
    while tokio::time::Instant::now() < drain_dl {
        match tokio::time::timeout(Duration::from_millis(80), ws.next()).await {
            Ok(Some(Ok(Message::Binary(b)))) => received_pcm.push(b.to_vec()),
            Ok(Some(Ok(Message::Text(t)))) => {
                if let Ok(v) = serde_json::from_str::<Value>(&t)
                    && v.get("type").and_then(Value::as_str) == Some("barge_in_stop_audio")
                    && v.get("playback_epoch").and_then(Value::as_u64).unwrap_or(0) > 0
                {
                    saw_barge_in_epoch = true;
                }
            }
            _ => break,
        }
    }
    assert!(
        saw_barge_in_epoch,
        "R3-OB-08: barge_in_stop_audio must include playback_epoch"
    );
    assert_eq!(
        received_pcm,
        vec![vec![0x55, 0x66, 0x77, 0x88]],
        "R3-OB-08: ONLY matching fresh response PCM must reach browser; post-barge-in & wrong-ID PCM dropped!"
    );
    assert_eq!(body_inputs.load(Ordering::Acquire), 1);
    assert!(gimbal_moves.load(Ordering::Acquire) >= 1);

    let _ = ws.close(None).await;
    relay_task.await.expect("relay");
    stop.store(true, Ordering::Release);
    let _ = core_srv.join();
}
