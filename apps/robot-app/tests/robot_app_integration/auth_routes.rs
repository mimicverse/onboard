// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Same-origin enforcement, deleted routes, selftest, and IMU check integration tests.

use http::{HeaderMap, HeaderValue, StatusCode, header};
use http_body_util::BodyExt;
use onboard_hardware_sdk::{
    hal_rt::{DeviceState, GimbalRunState, HalRtChannel, HalRtFrame},
    transport::SeqPacketStream,
};
use serde_json::Value;
use tempfile::TempDir;

use onboard_robot_app::{
    ingress::{
        routes::check_same_origin,
        setup::{handle_imu_check, handle_selftest},
    },
    safety::estop::DirectEStopClient,
};

use crate::harness::{
    TestCtxOptions, build_test_ctx, post_http_req, raw_http_request, spawn_test_http_server,
};

#[tokio::test]
async fn p0_3_same_origin_and_deleted_routes() {
    let dir = TempDir::new().expect("tmp");
    let (app_hal, hal_peer) = SeqPacketStream::pair().expect("hal pair");
    let hal_responder = std::thread::spawn(move || {
        let mut ch = HalRtChannel::new(hal_peer);
        if let Ok(HalRtFrame::EmergencyTrip(trip)) = ch.recv_frame() {
            let mut st = DeviceState::default();
            st.epoch.hal_boot_id = 1;
            st.epoch.connection_epoch = 1;
            st.safety.estop_epoch = 1;
            st.safety.last_estop_trip_id = trip.trip_id;
            st.safety.estop_latched = true;
            st.safety.unconfirmed_mask = 0;
            st.safety.output_inhibited = false;
            st.safety.boot_inhibited = false;
            st.gimbal.run_state = GimbalRunState::Stopped;
            st.gimbal.stop_confirmed = true;
            let _ = ch.send_frame(&HalRtFrame::DeviceState(st));
        }
    });
    let ctx = build_test_ctx(
        &dir,
        TestCtxOptions::minimal(DirectEStopClient::from_stream(app_hal).expect("estop")),
    );
    let addr = spawn_test_http_server(ctx).await;

    let r_get_bare = raw_http_request(
        addr,
        &format!("GET / HTTP/1.1\r\nHost: {addr}\r\nConnection: close\r\n\r\n"),
    )
    .await;
    assert!(!r_get_bare.to_ascii_lowercase().contains("set-cookie:"));

    let r403 = raw_http_request(
        addr,
        &post_http_req(
            addr,
            "/api/estop/trip",
            "Origin: http://evil.example\r\n",
            "{}",
        ),
    )
    .await;
    assert!(r403.starts_with("HTTP/1.1 403"));

    let r_bad_joint = raw_http_request(
        addr,
        &post_http_req(
            addr,
            "/api/control/manual/jog",
            "Content-Type: application/json\r\n",
            "{\"joint\":\"nonexistent\",\"target_rad\":0}",
        ),
    )
    .await;
    assert!(r_bad_joint.starts_with("HTTP/1.1 400"));

    let r200 = raw_http_request(
        addr,
        &post_http_req(
            addr,
            "/api/estop/trip",
            &format!("Origin: http://{addr}\r\n"),
            "{}",
        ),
    )
    .await;
    assert!(r200.starts_with("HTTP/1.1 200") && r200.contains("\"confirmed\""));
    hal_responder.join().expect("hal responder");

    // Once E-Stop is latched, ordinary motion ingress fails closed with 409.
    let r_latched = raw_http_request(
        addr,
        &post_http_req(
            addr,
            "/api/control/manual/jog",
            "Content-Type: application/json\r\n",
            "{\"joint\":\"nonexistent\",\"target_rad\":0}",
        ),
    )
    .await;
    assert!(r_latched.starts_with("HTTP/1.1 409"));

    let r_flush = raw_http_request(
        addr,
        &post_http_req(addr, "/api/media/flush-playback", "", "{}"),
    )
    .await;
    assert!(r_flush.starts_with("HTTP/1.1 503") && r_flush.contains("\"hardware_stopped\":false"));

    for deleted in [
        "/api/auth/session",
        "/api/auth/logout",
        "/api/media/ingest-frame",
        "/api/voice/tool-call",
        "/api/media/privacy-gates",
        "/api/skills/hot-install",
        "/api/skills/answer-choice",
    ] {
        let r404 = raw_http_request(addr, &post_http_req(addr, deleted, "", "{}")).await;
        assert!(
            r404.starts_with("HTTP/1.1 404"),
            "deleted {deleted} must be 404, got: {r404}"
        );
    }

    let r_auth_status = raw_http_request(
        addr,
        &format!("GET /api/auth/status HTTP/1.1\r\nHost: {addr}\r\nConnection: close\r\n\r\n"),
    )
    .await;
    assert!(r_auth_status.starts_with("HTTP/1.1 404"));

    let mut hdrs = HeaderMap::new();
    hdrs.insert(header::HOST, HeaderValue::from_static("127.0.0.1:8088"));
    hdrs.insert(
        header::ORIGIN,
        HeaderValue::from_static("http://evil.local"),
    );
    assert!(!check_same_origin(&hdrs));
}

#[tokio::test]
async fn p0_10_selftest_and_hc62_imu_check_report_honest_status() {
    let dir = TempDir::new().expect("tmp");
    let ctx_disconnected = build_test_ctx(
        &dir,
        TestCtxOptions::minimal(DirectEStopClient::disconnected(None)),
    );
    let resp = handle_selftest(std::sync::Arc::clone(&ctx_disconnected)).await;
    let bytes = resp
        .into_body()
        .collect()
        .await
        .expect("collect")
        .to_bytes();
    let doc: Value = serde_json::from_slice(&bytes).expect("json");
    assert_eq!(doc["ok"], Value::Bool(false));
    let estop_check = doc["checks"]
        .as_array()
        .expect("checks")
        .iter()
        .find(|c| c["name"] == "direct-estop")
        .expect("direct-estop check");
    assert_eq!(estop_check["ok"], Value::Bool(false));

    let imu_resp = handle_imu_check(ctx_disconnected).await;
    assert_eq!(imu_resp.status(), StatusCode::SERVICE_UNAVAILABLE);

    let (app_end, _hal_end) = SeqPacketStream::pair().expect("pair");
    let ctx_armed = build_test_ctx(
        &dir,
        TestCtxOptions::minimal(DirectEStopClient::from_stream(app_end).expect("estop")),
    );
    let resp2 = handle_selftest(ctx_armed).await;
    let bytes2 = resp2
        .into_body()
        .collect()
        .await
        .expect("collect")
        .to_bytes();
    let doc2: Value = serde_json::from_slice(&bytes2).expect("json");
    assert_eq!(doc2["ok"], Value::Bool(false));
    let estop_check2 = doc2["checks"]
        .as_array()
        .expect("checks")
        .iter()
        .find(|c| c["name"] == "direct-estop")
        .expect("direct-estop check");
    assert_eq!(estop_check2["ok"], Value::Bool(true));
}
