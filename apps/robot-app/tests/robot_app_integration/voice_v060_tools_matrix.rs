// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Adversarial verification tests for Algorithm 5 dynamically compiled hardware tools:
//! `V11` (`gimbal_control`) and `V12` (`motor_control`).

use std::{
    collections::BTreeMap,
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, Ordering},
    },
    time::Duration,
};

use futures_util::StreamExt;
use onboard_hardware_sdk::{clock::monotonic_ns, hal_rt::GimbalRunState};
use onboard_realtime_wire::{
    FRAME_CLIENT_JSON, FRAME_SERVER_JSON, StreamFrameDecoder, encode_stream_header,
};
use onboard_robot_control_sdk::{
    ControlRequest, ControlResponse, GimbalCommandKind, MotionMode, MotionPhase, read_frame,
    write_frame,
};
use serde_json::{Value, json};
use tempfile::TempDir;
use tokio::{
    io::{AsyncReadExt, AsyncWriteExt},
    net::{TcpStream, UnixListener, UnixStream},
    sync::oneshot,
};
use tokio_tungstenite::WebSocketStream;

use onboard_robot_app::{
    ports::{GimbalAxisSpec, JointLimit, RobotTopology},
    voice::{SessionUpdateOptions, VoiceSessionConfig, build_dynamic_session_update},
};

use crate::harness::{
    TestCtxOptions, armed_test_estop, build_test_ctx, connect_voice_ws, make_base_platform_info,
    make_base_snapshot, spawn_test_http_server,
};

async fn send_relay_event(sock: &mut UnixStream, ev: &Value) {
    let bytes = serde_json::to_vec(ev).expect("ser");
    let hdr = encode_stream_header(FRAME_SERVER_JSON, bytes.len()).expect("hdr");
    sock.write_all(&hdr).await.expect("hdr");
    sock.write_all(&bytes).await.expect("payload");
}

async fn read_session_update(sock: &mut UnixStream, dec: &mut StreamFrameDecoder) -> Value {
    let mut buf = [0u8; 8192];
    let deadline = tokio::time::Instant::now() + Duration::from_secs(3);
    while tokio::time::Instant::now() < deadline {
        let n = tokio::time::timeout(Duration::from_secs(1), sock.read(&mut buf))
            .await
            .expect("timeout")
            .expect("read");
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
    panic!("no session.update");
}

async fn collect_outcomes(ws: &mut WebSocketStream<TcpStream>, expected: usize) -> Vec<Value> {
    let mut out = Vec::new();
    let deadline = tokio::time::Instant::now() + Duration::from_secs(3);
    while out.len() < expected && tokio::time::Instant::now() < deadline {
        if let Ok(Some(Ok(msg))) = tokio::time::timeout(Duration::from_millis(500), ws.next()).await
            && let Ok(txt) = msg.to_text()
            && let Ok(v) = serde_json::from_str::<Value>(txt)
            && v.get("type").and_then(Value::as_str) == Some("tool_outcome")
        {
            out.push(v);
        }
    }
    out
}

#[tokio::test]
async fn v11_gimbal_control_dynamic_schema_prevalidation_standby_enable_and_stop_priority() {
    // 1. Dynamic schema compilation strictly from topology.gimbal_axes (zero hardcodes!).
    let cfg = VoiceSessionConfig::default();
    let no_gimbal = RobotTopology::untrusted_empty();
    let u_none =
        build_dynamic_session_update(&[], &no_gimbal, &SessionUpdateOptions::default(), &cfg);
    assert!(
        !u_none["session"]["tools"]
            .as_array()
            .unwrap()
            .iter()
            .any(|t| t["name"] == "gimbal_control"),
        "gimbal_control must NOT be exposed when topology.gimbal_axes is empty"
    );

    let two_axis_topo = RobotTopology {
        trusted: true,
        body_joint_names: vec!["hip_a".into()],
        body_limits: vec![Some(JointLimit {
            min_rad: -1.0,
            max_rad: 1.0,
        })],
        gimbal_axes: [
            Some(GimbalAxisSpec {
                name: "head_pan_joint".into(),
                role: "pan".into(),
                min_rad: Some(-0.5),
                max_rad: Some(0.5),
            }),
            Some(GimbalAxisSpec {
                name: "head_tilt_joint".into(),
                role: "tilt".into(),
                min_rad: Some(-0.25),
                max_rad: Some(0.35),
            }),
            None,
        ],
        control_hz: 50,
        topology_sha256: None,
        limits_sha256: None,
        electrical_limits: None,
    };
    let u_two =
        build_dynamic_session_update(&[], &two_axis_topo, &SessionUpdateOptions::default(), &cfg);
    let gimbal_tool = u_two["session"]["tools"]
        .as_array()
        .unwrap()
        .iter()
        .find(|t| t["name"] == "gimbal_control")
        .expect("gimbal_control present for 2-axis topology");
    let actions: Vec<&str> = gimbal_tool["parameters"]["properties"]["action"]["enum"]
        .as_array()
        .unwrap()
        .iter()
        .filter_map(Value::as_str)
        .collect();
    assert_eq!(
        actions,
        vec!["move", "sequence", "home", "calibrate", "stop"]
    );
    let target_props = gimbal_tool["parameters"]["properties"]["targets_deg"]["properties"]
        .as_object()
        .unwrap();
    assert_eq!(target_props.len(), 2);
    assert!(target_props.contains_key("pan"));
    assert!(target_props.contains_key("tilt"));
    assert!(!target_props.contains_key("yaw"));
    let pan_max = target_props["pan"]["maximum"].as_f64().unwrap();
    assert!((pan_max - (0.5_f64.to_degrees())).abs() < 0.05);

    // 2. End-to-end WS tests: out-of-bounds/unknown zero writes, unknown unmentioned axis fail-closed,
    //    healthy standby transparent Enable->Move, and stop preempting move in same response!
    let dir = TempDir::new().expect("tmp");
    let core_sock = dir.path().join("control.sock");
    let relay_sock = dir.path().join("relay.sock");
    let core_listener = std::os::unix::net::UnixListener::bind(&core_sock).expect("bind core");
    core_listener.set_nonblocking(true).unwrap();
    let relay_listener = UnixListener::bind(&relay_sock).expect("bind relay");

    let gimbal_cmds = Arc::new(Mutex::new(Vec::<String>::new()));
    let gimbal_cmds_c = Arc::clone(&gimbal_cmds);
    let make_tilt_known = Arc::new(AtomicBool::new(false));
    let tilt_known_c = Arc::clone(&make_tilt_known);
    let core_stop = Arc::new(AtomicBool::new(false));
    let core_stop_c = Arc::clone(&core_stop);

    let core_handle = std::thread::spawn(move || {
        let gstate = Arc::new(Mutex::new((false, 1u64)));
        while !core_stop_c.load(Ordering::Acquire) {
            match core_listener.accept() {
                Ok((mut stream, _)) => {
                    let stop_conn = Arc::clone(&core_stop_c);
                    let tilt_conn = Arc::clone(&tilt_known_c);
                    let cmds_conn = Arc::clone(&gimbal_cmds_c);
                    let gs_conn = Arc::clone(&gstate);
                    std::thread::spawn(move || {
                        let _ = stream.set_read_timeout(Some(Duration::from_millis(50)));
                        while !stop_conn.load(Ordering::Acquire) {
                            match read_frame::<ControlRequest, _>(&mut stream).map(|r| match r {
                                ControlRequest::Fenced { request, .. } => *request,
                                other => other,
                            }) {
                                Ok(ControlRequest::GetPlatformInfo) => {
                                    let _ = write_frame(
                                        &mut stream,
                                        &ControlResponse::PlatformInfo(Box::new(
                                            make_base_platform_info(77, 0),
                                        )),
                                    );
                                }
                                Ok(ControlRequest::GetSnapshot) => {
                                    let (gimbal_stopped, gimbal_gen) = *gs_conn.lock().unwrap();
                                    let mut snap = make_base_snapshot(
                                        77,
                                        1,
                                        MotionMode::Standby,
                                        MotionPhase::Idle,
                                    );
                                    snap.sampled_at_ns = monotonic_ns();
                                    snap.gimbal_sample_ns = monotonic_ns();
                                    snap.gimbal_generation = gimbal_gen;
                                    snap.gimbal_run_state = if gimbal_stopped {
                                        GimbalRunState::Stopped
                                    } else {
                                        GimbalRunState::Running
                                    };
                                    snap.gimbal_stop_confirmed = gimbal_stopped;
                                    if tilt_conn.load(Ordering::Acquire) {
                                        snap.gimbal_valid_mask = 0b001;
                                        snap.gimbal_position_rad = [0.0, 0.0, 0.0];
                                        snap.gimbal_commanded_rad = [0.0, 0.15, 0.0];
                                        snap.gimbal_uncertainty_rad = [0.01, 0.05, 0.0];
                                    } else {
                                        snap.gimbal_valid_mask = 0b001;
                                        snap.gimbal_position_rad = [0.0, 0.0, 0.0];
                                        snap.gimbal_commanded_rad = [0.0, 0.0, 0.0];
                                        snap.gimbal_uncertainty_rad = [0.01, 0.0, 0.0];
                                    }
                                    if write_frame(
                                        &mut stream,
                                        &ControlResponse::Snapshot(Box::new(snap)),
                                    )
                                    .is_err()
                                    {
                                        break;
                                    }
                                }
                                Ok(ControlRequest::GimbalControl(spec)) => {
                                    let gimbal_gen = {
                                        let mut st = gs_conn.lock().unwrap();
                                        let label = match spec.cmd {
                                            GimbalCommandKind::Home => {
                                                st.0 = false;
                                                st.1 += 1;
                                                "home".to_owned()
                                            }
                                            GimbalCommandKind::Move => {
                                                st.1 += 1;
                                                format!(
                                                    "move:{:.3},{:.3}",
                                                    spec.target_rad[0], spec.target_rad[1]
                                                )
                                            }
                                            GimbalCommandKind::Stop => {
                                                st.0 = true;
                                                st.1 += 1;
                                                "stop".to_owned()
                                            }
                                            other => format!("{other:?}"),
                                        };
                                        cmds_conn.lock().unwrap().push(label);
                                        st.1
                                    };
                                    if write_frame(
                                        &mut stream,
                                        &ControlResponse::GimbalAccepted {
                                            gimbal_generation: gimbal_gen,
                                        },
                                    )
                                    .is_err()
                                    {
                                        break;
                                    }
                                }
                                Ok(_) => {
                                    let _ = write_frame(
                                        &mut stream,
                                        &ControlResponse::Accepted { generation: 1 },
                                    );
                                }
                                Err(e)
                                    if e.kind() == std::io::ErrorKind::WouldBlock
                                        || e.kind() == std::io::ErrorKind::TimedOut =>
                                {
                                    continue;
                                }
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
    opts.relay_socket = Some(relay_sock);
    opts.topology = Some(two_axis_topo);
    let ctx = build_test_ctx(&dir, opts);
    let addr = spawn_test_http_server(ctx).await;

    let (tilt_ready_tx, tilt_ready_rx) = oneshot::channel::<()>();
    let (move_done_tx, move_done_rx) = oneshot::channel::<()>();
    let (done_tx, done_rx) = oneshot::channel::<()>();
    let relay_task = tokio::spawn(async move {
        let (mut sock, _) = relay_listener.accept().await.expect("accept");
        let mut magic = [0u8; 8];
        sock.read_exact(&mut magic).await.expect("magic");
        let mut dec = StreamFrameDecoder::new();
        let _ = read_session_update(&mut sock, &mut dec).await;
        send_relay_event(&mut sock, &json!({ "type": "session.created" })).await;
        send_relay_event(&mut sock, &json!({ "type": "session.updated" })).await;

        // Turn 1: unknown axis & out-of-bounds angle -> ZERO writes!
        for (idx, args) in [
            (
                "r-bad-axis",
                "{\"action\":\"move\",\"targets_deg\":{\"yaw\":10}}",
            ),
            (
                "r-oob",
                "{\"action\":\"move\",\"targets_deg\":{\"pan\":85}}",
            ),
            (
                "r-unknown-unmentioned",
                "{\"action\":\"move\",\"targets_deg\":{\"pan\":10}}",
            ),
        ] {
            for ev in [
                json!({ "type": "input_audio_buffer.committed", "item_id": idx }),
                json!({ "type": "response.created", "response": { "id": idx } }),
                json!({
                    "type": "response.function_call_arguments.done",
                    "response_id": idx,
                    "call_id": format!("c-{idx}"),
                    "name": "gimbal_control",
                    "arguments": args
                }),
                json!({ "type": "response.done", "response": { "id": idx, "status": "completed" } }),
            ] {
                send_relay_event(&mut sock, &ev).await;
            }
        }

        let _ = tilt_ready_rx.await;
        // Turn 4: valid move from healthy standby with command_only tilt=0.15 rad -> Enable then Move!
        for ev in [
            json!({ "type": "input_audio_buffer.committed", "item_id": "r-ok-move" }),
            json!({ "type": "response.created", "response": { "id": "r-ok-move" } }),
            json!({
                "type": "response.function_call_arguments.done",
                "response_id": "r-ok-move",
                "call_id": "c-ok-move",
                "name": "gimbal_control",
                "arguments": "{\"action\":\"move\",\"targets_deg\":{\"pan\":15}}"
            }),
            json!({ "type": "response.done", "response": { "id": "r-ok-move", "status": "completed" } }),
        ] {
            send_relay_event(&mut sock, &ev).await;
        }

        // Wait for Turn 4 (`c-ok-move`) to finish before sending Turn 5 (`SafetyExit` preempts in-flight moves!).
        let _ = move_done_rx.await;

        // Turn 5: same response emits move + stop -> ONLY stop executes!
        for ev in [
            json!({ "type": "input_audio_buffer.committed", "item_id": "r-stop-wins" }),
            json!({ "type": "response.created", "response": { "id": "r-stop-wins" } }),
            json!({
                "type": "response.function_call_arguments.done",
                "response_id": "r-stop-wins",
                "call_id": "c-loses-move",
                "name": "gimbal_control",
                "arguments": "{\"action\":\"move\",\"targets_deg\":{\"pan\":5}}"
            }),
            json!({
                "type": "response.function_call_arguments.done",
                "response_id": "r-stop-wins",
                "call_id": "c-wins-stop",
                "name": "gimbal_control",
                "arguments": "{\"action\":\"stop\"}"
            }),
            json!({ "type": "response.done", "response": { "id": "r-stop-wins", "status": "completed" } }),
        ] {
            send_relay_event(&mut sock, &ev).await;
        }
        let _ = done_rx.await;
    });

    let mut ws = connect_voice_ws(addr).await;
    let first_three = collect_outcomes(&mut ws, 3).await;
    assert_eq!(first_three.len(), 3);
    for o in &first_three {
        assert_eq!(
            o["status"], "rejected",
            "pre-validation must fail closed: {o}"
        );
    }
    assert!(
        gimbal_cmds.lock().unwrap().is_empty(),
        "V11 invalid/unknown gimbal calls must emit ZERO Core RPCs"
    );

    // Enable command_only tilt feedback (0.15 rad) so unmentioned tilt is honestly known.
    make_tilt_known.store(true, Ordering::Release);
    let _ = tilt_ready_tx.send(());

    let move_one = collect_outcomes(&mut ws, 1).await;
    assert_eq!(move_one[0]["call_id"], "c-ok-move");
    assert_eq!(move_one[0]["status"], "admitted");
    let _ = move_done_tx.send(());

    let stop_two = collect_outcomes(&mut ws, 2).await;
    let by_id: BTreeMap<String, &Value> = stop_two
        .iter()
        .map(|o| (o["call_id"].as_str().unwrap().to_owned(), o))
        .collect();
    assert_eq!(by_id["c-wins-stop"]["status"], "admitted");
    assert_eq!(by_id["c-loses-move"]["status"], "rejected");

    let cmds = gimbal_cmds.lock().unwrap().clone();
    let expected_pan = 15.0_f32.to_radians();
    assert_eq!(
        cmds,
        vec![format!("move:{expected_pan:.3},0.150"), "stop".to_owned()],
        "V11 must preserve command_only tilt and let immediate stop preempt move"
    );

    let _ = done_tx.send(());
    let _ = ws.close(None).await;
    relay_task.await.expect("relay");
    core_stop.store(true, Ordering::Release);
    core_handle.join().expect("core");
}

#[tokio::test]
async fn v12_motor_control_dynamic_schema_prevalidation_takeover_and_release_priority() {
    // 1. Dynamic schema compilation strictly from topology.body_joint_names & limits!
    let cfg = VoiceSessionConfig::default();
    let untrusted = RobotTopology::untrusted_empty();
    let u_untrusted =
        build_dynamic_session_update(&[], &untrusted, &SessionUpdateOptions::default(), &cfg);
    assert!(
        !u_untrusted["session"]["tools"]
            .as_array()
            .unwrap()
            .iter()
            .any(|t| t["name"] == "motor_control"),
        "motor_control must NOT be exposed for untrusted topology"
    );

    let custom_topo = RobotTopology {
        trusted: true,
        body_joint_names: vec![
            "hip_a".into(),
            "knee_a".into(),
            "hip_b".into(),
            "knee_b".into(),
        ],
        body_limits: vec![
            Some(JointLimit {
                min_rad: -0.8,
                max_rad: 0.8,
            }),
            Some(JointLimit {
                min_rad: -0.2,
                max_rad: 1.4,
            }),
            Some(JointLimit {
                min_rad: -0.8,
                max_rad: 0.8,
            }),
            Some(JointLimit {
                min_rad: -0.2,
                max_rad: 1.4,
            }),
        ],
        gimbal_axes: [None, None, None],
        control_hz: 50,
        topology_sha256: None,
        limits_sha256: None,
        electrical_limits: None,
    };
    let u_custom =
        build_dynamic_session_update(&[], &custom_topo, &SessionUpdateOptions::default(), &cfg);
    let motor_tool = u_custom["session"]["tools"]
        .as_array()
        .unwrap()
        .iter()
        .find(|t| t["name"] == "motor_control")
        .expect("motor_control present for trusted topology");
    let props = motor_tool["parameters"]["properties"]["targets_deg"]["properties"]
        .as_object()
        .unwrap();
    assert_eq!(props.len(), 4);
    assert!(
        (props["knee_a"]["maximum"].as_f64().unwrap() - 80.2).abs() < 0.2,
        "knee_a max degree limit must come from topology (1.4 rad -> ~80.2 deg)"
    );
    assert!(!props.contains_key("joint_0"));

    // 2. End-to-end WS tests: out-of-bounds/unknown zero writes, valid StartManual,
    //    release beats move in same response, and operator takeover supersedes!
    let dir = TempDir::new().expect("tmp");
    let core_sock = dir.path().join("control.sock");
    let relay_sock = dir.path().join("relay.sock");
    let core_listener = std::os::unix::net::UnixListener::bind(&core_sock).expect("bind core");
    core_listener.set_nonblocking(true).unwrap();
    let relay_listener = UnixListener::bind(&relay_sock).expect("bind relay");

    let motor_cmds = Arc::new(Mutex::new(Vec::<String>::new()));
    let motor_cmds_c = Arc::clone(&motor_cmds);
    let core_stop = Arc::new(AtomicBool::new(false));
    let core_stop_c = Arc::clone(&core_stop);

    let core_handle = std::thread::spawn(move || {
        let mstate = Arc::new(Mutex::new((MotionMode::Standby, 1u64)));
        while !core_stop_c.load(Ordering::Acquire) {
            match core_listener.accept() {
                Ok((mut stream, _)) => {
                    let stop_conn = Arc::clone(&core_stop_c);
                    let cmds_conn = Arc::clone(&motor_cmds_c);
                    let st_conn = Arc::clone(&mstate);
                    std::thread::spawn(move || {
                        let _ = stream.set_read_timeout(Some(Duration::from_millis(50)));
                        while !stop_conn.load(Ordering::Acquire) {
                            match read_frame::<ControlRequest, _>(&mut stream).map(|r| match r {
                                ControlRequest::Fenced { request, .. } => *request,
                                other => other,
                            }) {
                                Ok(ControlRequest::GetPlatformInfo) => {
                                    let _ = write_frame(
                                        &mut stream,
                                        &ControlResponse::PlatformInfo(Box::new(
                                            make_base_platform_info(77, 0),
                                        )),
                                    );
                                }
                                Ok(ControlRequest::GetSnapshot) => {
                                    let (mode, generation) = *st_conn.lock().unwrap();
                                    let mut snap = make_base_snapshot(
                                        77,
                                        generation,
                                        mode,
                                        if mode == MotionMode::Manual {
                                            MotionPhase::Active
                                        } else {
                                            MotionPhase::Idle
                                        },
                                    );
                                    snap.sampled_at_ns = monotonic_ns();
                                    snap.joint_valid_mask = 0b1111;
                                    if write_frame(
                                        &mut stream,
                                        &ControlResponse::Snapshot(Box::new(snap)),
                                    )
                                    .is_err()
                                    {
                                        break;
                                    }
                                }
                                Ok(ControlRequest::StartManual { target, .. }) => {
                                    let generation = {
                                        let mut st = st_conn.lock().unwrap();
                                        st.0 = MotionMode::Manual;
                                        st.1 += 1;
                                        st.1
                                    };
                                    cmds_conn.lock().unwrap().push(format!(
                                        "start_manual:mask={:b},knee_a={:.2}",
                                        target.joint_mask, target.target_rad[1]
                                    ));
                                    let _ = write_frame(
                                        &mut stream,
                                        &ControlResponse::Accepted { generation },
                                    );
                                }
                                Ok(ControlRequest::Release { .. }) => {
                                    let generation = {
                                        let mut st = st_conn.lock().unwrap();
                                        st.0 = MotionMode::Standby;
                                        st.1 += 1;
                                        st.1
                                    };
                                    cmds_conn.lock().unwrap().push("release".into());
                                    let _ = write_frame(
                                        &mut stream,
                                        &ControlResponse::Accepted { generation },
                                    );
                                }
                                Ok(_) => {
                                    let generation = st_conn.lock().unwrap().1;
                                    let _ = write_frame(
                                        &mut stream,
                                        &ControlResponse::Accepted { generation },
                                    );
                                }
                                Err(e)
                                    if e.kind() == std::io::ErrorKind::WouldBlock
                                        || e.kind() == std::io::ErrorKind::TimedOut =>
                                {
                                    continue;
                                }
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
    opts.relay_socket = Some(relay_sock);
    opts.topology = Some(custom_topo);
    let ctx = build_test_ctx(&dir, opts);
    let addr = spawn_test_http_server(Arc::clone(&ctx)).await;

    let (motor_done_tx, motor_done_rx) = oneshot::channel::<()>();
    let (takeover_tx, takeover_rx) = oneshot::channel::<()>();
    let (done_tx, done_rx) = oneshot::channel::<()>();
    let relay_task = tokio::spawn(async move {
        let (mut sock, _) = relay_listener.accept().await.expect("accept");
        let mut magic = [0u8; 8];
        sock.read_exact(&mut magic).await.expect("magic");
        let mut dec = StreamFrameDecoder::new();
        let _ = read_session_update(&mut sock, &mut dec).await;
        send_relay_event(&mut sock, &json!({ "type": "session.created" })).await;
        send_relay_event(&mut sock, &json!({ "type": "session.updated" })).await;

        // Invalid joint name & out-of-bounds target (in degrees) -> ZERO Core writes!
        for (id, args) in [
            (
                "r-bad-joint",
                "{\"action\":\"move\",\"targets_deg\":{\"unknown_joint\":5.0}}",
            ),
            (
                "r-bad-range",
                "{\"action\":\"move\",\"targets_deg\":{\"hip_a\":10.0,\"knee_a\":140.0}}",
            ),
        ] {
            for ev in [
                json!({ "type": "input_audio_buffer.committed", "item_id": id }),
                json!({ "type": "response.created", "response": { "id": id } }),
                json!({
                    "type": "response.function_call_arguments.done",
                    "response_id": id,
                    "call_id": format!("c-{id}"),
                    "name": "motor_control",
                    "arguments": args
                }),
                json!({ "type": "response.done", "response": { "id": id, "status": "completed" } }),
            ] {
                send_relay_event(&mut sock, &ev).await;
            }
        }

        // Valid move on knee_a (42.97 deg ~= 0.75 rad) -> StartManual!
        for ev in [
            json!({ "type": "input_audio_buffer.committed", "item_id": "r-ok-motor" }),
            json!({ "type": "response.created", "response": { "id": "r-ok-motor" } }),
            json!({
                "type": "response.function_call_arguments.done",
                "response_id": "r-ok-motor",
                "call_id": "c-ok-motor",
                "name": "motor_control",
                "arguments": "{\"action\":\"move\",\"targets_deg\":{\"knee_a\":42.97}}"
            }),
            json!({ "type": "response.done", "response": { "id": "r-ok-motor", "status": "completed" } }),
        ] {
            send_relay_event(&mut sock, &ev).await;
        }

        // Wait for `c-ok-motor` to finish before sending `r-rel-wins` (`SafetyExit` preempts queued moves!).
        let _ = motor_done_rx.await;

        // Same response emits move + release -> ONLY release executes!
        for ev in [
            json!({ "type": "input_audio_buffer.committed", "item_id": "r-rel-wins" }),
            json!({ "type": "response.created", "response": { "id": "r-rel-wins" } }),
            json!({
                "type": "response.function_call_arguments.done",
                "response_id": "r-rel-wins",
                "call_id": "c-loses-motor",
                "name": "motor_control",
                "arguments": "{\"action\":\"move\",\"targets_deg\":{\"hip_a\":17.0}}"
            }),
            json!({
                "type": "response.function_call_arguments.done",
                "response_id": "r-rel-wins",
                "call_id": "c-wins-rel",
                "name": "motor_control",
                "arguments": "{\"action\":\"release\"}"
            }),
            json!({ "type": "response.done", "response": { "id": "r-rel-wins", "status": "completed" } }),
        ] {
            send_relay_event(&mut sock, &ev).await;
        }

        // Bind response then wait for manual operator takeover -> rejected!
        send_relay_event(
            &mut sock,
            &json!({ "type": "input_audio_buffer.committed", "item_id": "r-takeover" }),
        )
        .await;
        send_relay_event(
            &mut sock,
            &json!({ "type": "response.created", "response": { "id": "r-takeover" } }),
        )
        .await;
        let _ = takeover_rx.await;
        for ev in [
            json!({
                "type": "response.function_call_arguments.done",
                "response_id": "r-takeover",
                "call_id": "c-takeover",
                "name": "motor_control",
                "arguments": "{\"action\":\"move\",\"targets_deg\":{\"hip_a\":11.0}}"
            }),
            json!({ "type": "response.done", "response": { "id": "r-takeover", "status": "completed" } }),
        ] {
            send_relay_event(&mut sock, &ev).await;
        }
        let _ = done_rx.await;
    });

    let mut ws = connect_voice_ws(addr).await;
    let first_three = collect_outcomes(&mut ws, 3).await;
    let first_by_id: BTreeMap<String, &Value> = first_three
        .iter()
        .map(|o| (o["call_id"].as_str().unwrap().to_owned(), o))
        .collect();
    assert_eq!(first_by_id["c-r-bad-joint"]["status"], "rejected");
    assert_eq!(first_by_id["c-r-bad-range"]["status"], "rejected");
    assert_eq!(first_by_id["c-ok-motor"]["status"], "admitted");
    let _ = motor_done_tx.send(());

    let rel_two = collect_outcomes(&mut ws, 2).await;
    let by_id: BTreeMap<String, &Value> = rel_two
        .iter()
        .map(|o| (o["call_id"].as_str().unwrap().to_owned(), o))
        .collect();
    assert_eq!(by_id["c-wins-rel"]["status"], "admitted");
    assert_eq!(by_id["c-loses-motor"]["status"], "rejected");

    // Wait briefly for r-takeover assistant_turn_start, trigger manual operator takeover.
    let deadline = tokio::time::Instant::now() + Duration::from_secs(2);
    while tokio::time::Instant::now() < deadline {
        if let Ok(Some(Ok(msg))) = tokio::time::timeout(Duration::from_millis(200), ws.next()).await
            && let Ok(txt) = msg.to_text()
            && txt.contains("assistant_turn_start")
        {
            break;
        }
    }
    let _ = ctx.authority.claim_operator(|| Ok(2));
    let _ = takeover_tx.send(());

    let last_one = collect_outcomes(&mut ws, 1).await;
    assert_eq!(last_one[0]["call_id"], "c-takeover");
    assert_eq!(last_one[0]["status"], "rejected");
    assert_eq!(last_one[0]["message"], "owner_operator_active");

    assert_eq!(
        motor_cmds.lock().unwrap().as_slice(),
        &[
            "start_manual:mask=10,knee_a=0.75".to_owned(),
            "release".to_owned()
        ],
        "V12 must reject bad/superseded calls with ZERO writes and execute only admitted move + release"
    );

    let _ = done_tx.send(());
    let _ = ws.close(None).await;
    relay_task.await.expect("relay");
    core_stop.store(true, Ordering::Release);
    core_handle.join().expect("core");
}
