// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Shared fixtures, HTTP/WS clients, and context builders for `robot_app_integration`.

use std::{net::SocketAddr, path::PathBuf, sync::Arc, time::Duration};

use hyper::{server::conn::http1, service::service_fn};
use hyper_util::rt::TokioIo;
use onboard_hardware_sdk::{
    clock::monotonic_ns,
    hal_rt::{DeviceGuardSnapshot, GimbalRunState},
    release::ActiveRelease,
    transport::SeqPacketStream,
};
use onboard_robot_control_sdk::{
    MAX_BODY_JOINTS, MotionMode, MotionPhase, MotionSnapshot, PlatformInfo, TerminationReason,
};
use onboard_skill_sdk::RuntimeSkillCatalog;
use tempfile::TempDir;
use tokio::{
    io::{AsyncReadExt, AsyncWriteExt},
    net::{TcpListener, TcpStream},
};
use tokio_tungstenite::{WebSocketStream, tungstenite::protocol::Role};

use onboard_robot_app::{
    bootstrap::{AppContext, AppContextConfig},
    ingress::routes,
    ports::RobotTopology,
    safety::estop::DirectEStopClient,
    simulation::SceneGateway,
    voice::VoiceSessionConfig,
};

#[path = "../common/mod.rs"]
pub mod skill_fixture;

pub use skill_fixture::test_topology;

pub struct TestCtxOptions {
    pub instance_id: &'static str,
    pub estop: DirectEStopClient,
    pub control_socket: Option<PathBuf>,
    pub media_socket: Option<PathBuf>,
    pub relay_socket: Option<PathBuf>,
    pub active_release_path: Option<PathBuf>,
    pub skill_catalog: Option<RuntimeSkillCatalog>,
    pub topology: Option<RobotTopology>,
    pub voice_config: VoiceSessionConfig,
    pub scene: SceneGateway,
    pub read_only: bool,
}

impl TestCtxOptions {
    pub fn minimal(estop: DirectEStopClient) -> Self {
        Self {
            instance_id: "test-inst",
            estop,
            control_socket: None,
            media_socket: None,
            relay_socket: None,
            active_release_path: None,
            skill_catalog: None,
            topology: None,
            voice_config: VoiceSessionConfig::default(),
            scene: SceneGateway::disabled(),
            read_only: false,
        }
    }
}

/// Creates a live connected `EmergencyOnly` test E-Stop client + peer handle that keeps the
/// socket alive so `MotionGate::Ready` stays armed across 50 ms liveness probes (`R4-OB-01`).
#[allow(dead_code)]
pub fn armed_test_estop() -> (DirectEStopClient, SeqPacketStream) {
    let (app_end, hal_peer) = SeqPacketStream::pair().expect("seqpacket pair");
    let client = DirectEStopClient::from_stream(app_end).expect("armed estop");
    (client, hal_peer)
}

pub fn build_test_ctx(dir: &TempDir, opts: TestCtxOptions) -> Arc<AppContext> {
    AppContext::build(AppContextConfig {
        instance_id: opts.instance_id.into(),
        estop: opts.estop,
        control_socket: opts.control_socket,
        expected_core_uid: None,
        media_socket: opts.media_socket,
        expected_media_uid: None,
        relay_socket: opts.relay_socket,
        active_release_path: opts.active_release_path,
        skill_catalog: opts.skill_catalog,
        topology: opts.topology.unwrap_or_else(test_topology),
        robot_preview: None,
        recordings_dir: dir.path().join("recordings"),
        voice_config: opts.voice_config,
        scene: opts.scene,
        read_only: opts.read_only,
    })
}

pub fn make_base_snapshot(
    boot_id: u128,
    generation: u64,
    mode: MotionMode,
    phase: MotionPhase,
) -> MotionSnapshot {
    MotionSnapshot {
        boot_id,
        hal_boot_id: boot_id,
        connection_epoch: 1,
        authority_epoch: 1,
        generation,
        gimbal_generation: 1,
        mode,
        phase,
        termination_reason: TerminationReason::None,
        reflex_armed: false,
        reflex_active: false,
        reflex_trigger_seq: 0,
        slot: 10,
        sampled_at_ns: monotonic_ns(),
        active_policy_id: None,
        safety: DeviceGuardSnapshot::default(),
        joint_valid_mask: 0,
        joint_position_invalid_mask: 0,
        joint_torque_on_mask: 0,
        joint_fault_mask: 0,
        joint_position_rad: [0.0; MAX_BODY_JOINTS],
        joint_velocity_rad_per_s: [0.0; MAX_BODY_JOINTS],
        joint_raw_position_word: [0; MAX_BODY_JOINTS],
        gimbal_position_rad: [0.0; 3],
        gimbal_commanded_rad: [0.0; 3],
        gimbal_uncertainty_rad: [0.0; 3],
        gimbal_run_state: GimbalRunState::Stopped,
        gimbal_stop_confirmed: true,
        gimbal_sample_ns: monotonic_ns(),
        gimbal_valid_mask: 0b111,
        gimbal_fault_code: 0,
        gimbal_calibrated_mask: 0,
        imu_valid: true,
        imu_projected_gravity: [0.0, 0.0, -1.0],
        imu_angular_velocity_rad_per_s: [0.0; 3],
        imu_orientation_wxyz: None,
        pressure: None,
        touch: None,
        rt_timing: None,
        body_electrical: None,
        joint_bus_voltage_mv: Vec::new(),
        joint_temperature_c: Vec::new(),
        joint_current_ma: Vec::new(),
        ready_off: mode == MotionMode::Standby,
    }
}

#[allow(dead_code)]
pub fn make_base_platform_info(boot_id: u128, hal_capabilities: u64) -> PlatformInfo {
    PlatformInfo {
        boot_id,
        hal_boot_id: boot_id,
        hal_capabilities,
        active_release: ActiveRelease {
            revision: 1,
            platform_digest: [0x11; 32],
            catalog_digest: [0x22; 32],
            approval_digest: [0xAA; 32],
            catalog_generation: 2,
        },
        topology_sha256: [0u8; 32],
        calibration_sha256: [0u8; 32],
        resolved_limits_sha256: [0u8; 32],
        control_period_ns: 20_000_000,
        body_joints: vec![],
        policies: vec![],
    }
}

pub fn build_demo_skill_catalog() -> RuntimeSkillCatalog {
    skill_fixture::build_skill_catalog(
        &[skill_fixture::SkillFixtureSpec::qualified_walk(
            "quadrupedal_walk",
            "Quadrupedal Walk",
        )],
        2,
    )
}

pub async fn spawn_test_http_server(ctx: Arc<AppContext>) -> SocketAddr {
    let listener = TcpListener::bind("127.0.0.1:0").await.expect("bind tcp");
    let addr = listener.local_addr().expect("local_addr");
    tokio::spawn(async move {
        while let Ok((stream, peer)) = listener.accept().await {
            let io = TokioIo::new(stream);
            let c = Arc::clone(&ctx);
            tokio::spawn(async move {
                let _ = http1::Builder::new()
                    .serve_connection(
                        io,
                        service_fn(move |r| routes::handle_http(Arc::clone(&c), r, peer)),
                    )
                    .with_upgrades()
                    .await;
            });
        }
    });
    addr
}

pub async fn raw_http_request(addr: SocketAddr, raw: &str) -> String {
    let mut s = TcpStream::connect(addr).await.expect("connect");
    s.write_all(raw.as_bytes()).await.expect("write req");
    let mut buf = vec![0u8; 4096];
    let n = tokio::time::timeout(Duration::from_secs(3), s.read(&mut buf))
        .await
        .expect("http read timeout")
        .expect("read resp");
    String::from_utf8_lossy(&buf[..n]).into_owned()
}

pub fn post_http_req(addr: SocketAddr, path: &str, extra_headers: &str, body: &str) -> String {
    format!(
        "POST {path} HTTP/1.1\r\nHost: {addr}\r\n{extra_headers}Content-Length: {}\r\nConnection: close\r\n\r\n{body}",
        body.len()
    )
}

pub async fn connect_voice_ws(addr: SocketAddr) -> WebSocketStream<TcpStream> {
    let mut tcp = TcpStream::connect(addr).await.expect("connect ws");
    let upgrade_req = format!(
        "GET /api/voice/ws HTTP/1.1\r\nHost: {addr}\r\nOrigin: http://{addr}\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\nSec-WebSocket-Version: 13\r\n\r\n"
    );
    tcp.write_all(upgrade_req.as_bytes())
        .await
        .expect("send upgrade");
    let mut hdr_buf = Vec::new();
    let mut byte = [0u8; 1];
    while !hdr_buf.ends_with(b"\r\n\r\n") {
        tcp.read_exact(&mut byte).await.expect("read upgrade hdr");
        hdr_buf.push(byte[0]);
    }
    assert!(String::from_utf8_lossy(&hdr_buf).starts_with("HTTP/1.1 101"));
    WebSocketStream::from_raw_socket(tcp, Role::Client, None).await
}
