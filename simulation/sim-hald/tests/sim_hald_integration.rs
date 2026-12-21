// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Integration tests for pure-Rust `sim-hald` covering the lean single-frame `HWI` `hal_rt`
//! contract, independent authority leases, E-Stop two-phase confirmation, gimbal opcodes,
//! lock-free `WorldSnapshot`, and non-HOL-blocking `sim-world.sock`.

#![forbid(unsafe_code)]

use std::{
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, Ordering},
    },
    thread,
    time::Duration,
};

use onboard_hardware_sdk::{
    clock::monotonic_ns,
    hal_rt::{
        ActuationFrame, ActuationMode, ChannelLeaseState, ClearEStop, ESTOP_REASON_OPERATOR,
        EmergencyTrip, GimbalCmdKind, GimbalCmdOutcome, GimbalFrame, GimbalRunState,
        HAL_CAP_GIMBAL, HAL_CAP_PRESSURE, HAL_CAP_SIMULATION, HAL_RT_PROTOCOL_VERSION,
        HalRtChannel, HalRtFrame, HelloOutcome, HelloReq, MAX_BODY_JOINTS, MAX_GIMBAL_AXES,
        OutputHeader, PeerRole, RejectCode, VALID_ALL_AXES_MASK, VALID_BODY_JOINT_MASK,
        VALID_GIMBAL_AXIS_MASK,
    },
    release::ActiveRelease,
    transport::SeqPacketStream,
};
use onboard_sim_engine::{
    BODY_STILL_MAX_GAP_NS, BODY_STILL_RATE_RADPS, EngineTickSnapshot, FleetStatus,
};
use onboard_sim_hald::{
    hal_rt_server::{SIM_EMERGENCY_CAPABILITIES, SimHalConfig, SimHalCore},
    sim_world::default_tick_snapshot,
    worker_loop::{EventWake, PeerRuntimeCtx, serve_peer},
};

fn test_identity() -> SimHalConfig {
    SimHalConfig {
        active_release: ActiveRelease {
            revision: 1,
            platform_digest: [0x11; 32],
            catalog_digest: [0x22; 32],
            approval_digest: [0x33; 32],
            catalog_generation: 1,
        },
        period_ns: 20_000_000,
        body_joint_count: MAX_BODY_JOINTS,
        gimbal_axis_count: MAX_GIMBAL_AXES,
        gimbal_present_mask: VALID_GIMBAL_AXIS_MASK,
        body_limits_rad: Some([(-std::f32::consts::PI, std::f32::consts::PI); MAX_BODY_JOINTS]),
        gimbal_limits_rad: Some([(-std::f32::consts::PI, std::f32::consts::PI); MAX_GIMBAL_AXES]),
        gimbal_home_rad: [0.0; MAX_GIMBAL_AXES],
        allowed_core_uid: None,
        allowed_emergency_uid: None,
        require_clear_boot_inhibit: false,
    }
}

fn make_hello(cfg: &SimHalConfig, role: PeerRole, requested_capabilities: u64) -> HelloReq {
    HelloReq {
        protocol_version: HAL_RT_PROTOCOL_VERSION,
        role,
        client_boot_id: 42,
        requested_capabilities,
        platform_digest: cfg.active_release.platform_digest,
        approval_digest: cfg.active_release.approval_digest,
        catalog_generation: cfg.active_release.catalog_generation,
    }
}

fn hdr(connection_epoch: u64, generation: u64, slot: u64, adopt_by_ns: u64) -> OutputHeader {
    OutputHeader {
        connection_epoch,
        generation,
        slot,
        adopt_by_ns,
    }
}

fn hold_frame(c: u64, g: u64, s: u64, adopt_by_ns: u64, active_mask: u32) -> ActuationFrame {
    ActuationFrame {
        header: hdr(c, g, s, adopt_by_ns),
        mode: ActuationMode::HoldPosition,
        active_mask,
        ..Default::default()
    }
}

fn gimbal_frame(
    c: u64,
    g: u64,
    s: u64,
    adopt_by_ns: u64,
    cmd: GimbalCmdKind,
    target_rad: [f32; 3],
) -> GimbalFrame {
    GimbalFrame {
        header: hdr(c, g, s, adopt_by_ns),
        cmd,
        target_rad,
    }
}

fn plant_snap(sampled_ns: u64, body_torque_mask: u32, gimbal_stopped: bool) -> EngineTickSnapshot {
    EngineTickSnapshot {
        step: 1,
        sampled_ns,
        world_epoch: 1,
        state_revision: 1,
        time_s: 0.02,
        body_valid_mask: VALID_BODY_JOINT_MASK,
        gimbal_valid_mask: VALID_GIMBAL_AXIS_MASK,
        supply_voltage_mv: 12_000,
        body_torque_mask,
        gimbal_stopped,
        fleet_status: FleetStatus::Disabled,
        ..default_tick_snapshot()
    }
}

#[test]
fn cold_boot_fail_closed_and_engine_snapshot_confirmation() {
    let cfg = test_identity();
    let mut hal = SimHalCore::new(98, cfg);
    assert_eq!(hal.body.valid_mask, 0);
    assert_eq!(hal.gimbal.valid_mask, 0);
    assert!(!hal.imu.valid);
    assert!(!hal.gimbal.stop_confirmed);
    assert_eq!(hal.guard.unconfirmed_mask, VALID_ALL_AXES_MASK);
    assert!(!hal.is_ready_off());

    let stale_ts = 123_456_789u64;
    hal.apply_engine_snapshot(&plant_snap(stale_ts, 0, true));
    assert_eq!(hal.guard.unconfirmed_mask, 0);
    assert!(hal.gimbal.is_stopped() && hal.gimbal.stop_confirmed);
    assert_eq!(hal.imu.sample_end_ns, stale_ts);
    assert_eq!(hal.body.sample_ns, stale_ts);
    assert_eq!(hal.gimbal.sample_ns, stale_ts);
    assert!(hal.is_ready_off());
    assert!(hal.snapshot_state().validate());
}

#[test]
fn hello_unique_core_session_dynamic_7caps_and_independent_emergency_epoch() {
    let cfg = test_identity();
    let mut hal = SimHalCore::new(201, cfg.clone());

    let r_cap = hal.handle_hello(&make_hello(&cfg, PeerRole::ControlCore, HAL_CAP_PRESSURE));
    assert_eq!(r_cap.outcome, HelloOutcome::REJECT_CAPABILITY_MISSING);

    let mut bad_cat = make_hello(&cfg, PeerRole::ControlCore, 0);
    bad_cat.catalog_generation = cfg.active_release.catalog_generation + 1;
    let r_cat = hal.handle_hello(&bad_cat);
    assert_eq!(r_cat.outcome, HelloOutcome::REJECT_DIGEST_MISMATCH);

    let first = hal.handle_hello(&make_hello(&cfg, PeerRole::ControlCore, cfg.capabilities()));
    let first_s = first.outcome.session().expect("accepted");
    assert_eq!(first_s.connection_epoch, 1);
    assert_ne!(first_s.capabilities & HAL_CAP_GIMBAL, 0);
    assert_ne!(first_s.capabilities & HAL_CAP_SIMULATION, 0);

    let second = hal.handle_hello(&make_hello(&cfg, PeerRole::ControlCore, 0));
    assert_eq!(second.outcome, HelloOutcome::REJECT_PEER_BUSY);

    let estop1 = hal.handle_hello(&make_hello(
        &cfg,
        PeerRole::EmergencyOnly,
        SIM_EMERGENCY_CAPABILITIES,
    ));
    let e1 = estop1.outcome.session().unwrap();
    assert_eq!(e1.connection_epoch, 1);
    assert_ne!(e1.capabilities & HAL_CAP_GIMBAL, 0);

    // Healthy EmergencyOnly peers are capped to 1 (real-hardware parity).
    let estop_busy = hal.handle_hello(&make_hello(
        &cfg,
        PeerRole::EmergencyOnly,
        SIM_EMERGENCY_CAPABILITIES,
    ));
    assert_eq!(estop_busy.outcome, HelloOutcome::REJECT_PEER_BUSY);

    assert!(!hal.on_emergency_peer_disconnected(10_000));
    let estop2 = hal.handle_hello(&make_hello(
        &cfg,
        PeerRole::EmergencyOnly,
        SIM_EMERGENCY_CAPABILITIES,
    ));
    let e2 = estop2.outcome.session().unwrap();
    assert_eq!(e2.connection_epoch, 2);

    let mut no_head_cfg = test_identity();
    no_head_cfg.gimbal_axis_count = 0;
    no_head_cfg.gimbal_present_mask = 0;
    let mut no_head = SimHalCore::new(202, no_head_cfg.clone());
    let rej = no_head.handle_hello(&make_hello(
        &no_head_cfg,
        PeerRole::ControlCore,
        HAL_CAP_GIMBAL | HAL_CAP_SIMULATION,
    ));
    assert_eq!(rej.outcome, HelloOutcome::REJECT_CAPABILITY_MISSING);
    let ok = no_head.handle_hello(&make_hello(
        &no_head_cfg,
        PeerRole::ControlCore,
        HAL_CAP_SIMULATION,
    ));
    assert!(ok.outcome.is_accepted());
    let estop_no = no_head.handle_hello(&make_hello(&no_head_cfg, PeerRole::EmergencyOnly, 0));
    assert_eq!(
        estop_no.outcome.session().unwrap().capabilities & HAL_CAP_GIMBAL,
        0
    );
}

fn connect_core(hal: &mut SimHalCore, cfg: &SimHalConfig) -> u64 {
    hal.handle_hello(&make_hello(cfg, PeerRole::ControlCore, 0))
        .outcome
        .session()
        .unwrap()
        .connection_epoch
}

fn send_clear(
    hal: &mut SimHalCore,
    role: PeerRole,
    expected_estop_epoch: u64,
    t: u64,
) -> Option<HalRtFrame> {
    hal.handle_frame(
        role,
        HalRtFrame::ClearEStop(ClearEStop {
            expected_estop_epoch,
        }),
        t,
    )
}

#[test]
fn emergency_trip_idempotent_two_phase_confirm_and_clear_estop() {
    let cfg = test_identity();
    let mut hal = SimHalCore::new(99, cfg.clone());
    let conn = connect_core(&mut hal, &cfg);
    let t0 = 5_000_000_000u64;
    hal.apply_engine_snapshot(&plant_snap(t0, 0, true));

    let act = hold_frame(conn, 1, 1, t0 + 50_000_000, 0b111);
    assert!(hal.admit_actuation(&act, t0) && hal.adopt_pending_actuation(t0));
    hal.apply_engine_snapshot(&plant_snap(t0 + 1_000_000, 0b111, true));

    let trip = EmergencyTrip {
        trip_id: 77,
        reason_code: ESTOP_REASON_OPERATOR,
        sent_at_ns: t0 + 2_000_000,
    };
    let seq1 = hal.latch_emergency_trip(trip, t0 + 2_000_000);
    let epoch1 = hal.guard.estop_epoch;
    assert_eq!(hal.latch_emergency_trip(trip, t0 + 2_100_000), seq1);
    assert_eq!(hal.guard.estop_epoch, epoch1);
    assert!(hal.guard.estop_latched && hal.guard.last_estop_trip_id == 77);
    assert_ne!(hal.guard.unconfirmed_mask, 0);
    assert!(!hal.gimbal.stop_confirmed);

    let denied = send_clear(&mut hal, PeerRole::EmergencyOnly, epoch1, t0 + 2_500_000);
    assert!(
        matches!(denied, Some(HalRtFrame::HelloResp(r)) if r.outcome == HelloOutcome::REJECT_ROLE_DENIED)
    );

    hal.apply_engine_snapshot_with_stop_seqs(
        &plant_snap(t0 + 3_000_000, 0b111, true),
        seq1 - 1,
        seq1 - 1,
    );
    let prem = send_clear(&mut hal, PeerRole::ControlCore, epoch1, t0 + 3_100_000);
    assert!(matches!(
        prem,
        Some(HalRtFrame::DeviceState(s))
            if s.safety.estop_latched
                && s.safety.output_inhibited
                && s.safety.clear_ack_seq > 0
                && s.safety.clear_reject_code == RejectCode::StopInFlight.code()
    ));

    // Internal trip_id == 0 fault preserves prior non-zero last_estop_trip_id (77).
    let seq2 = hal.latch_emergency_trip(
        EmergencyTrip {
            trip_id: 0,
            reason_code: ESTOP_REASON_OPERATOR,
            sent_at_ns: t0 + 3_200_000,
        },
        t0 + 3_200_000,
    );
    let epoch2 = hal.guard.estop_epoch;
    assert_eq!(hal.guard.last_estop_trip_id, 77);
    assert!(epoch2 > epoch1);

    hal.apply_engine_snapshot_with_stop_seqs(&plant_snap(t0 + 4_000_000, 0, true), seq2, seq2);
    assert!(hal.is_ready_off() && hal.gimbal.stop_confirmed);

    let wrong = send_clear(&mut hal, PeerRole::ControlCore, epoch2 + 99, t0 + 4_100_000);
    assert!(matches!(
        wrong,
        Some(HalRtFrame::DeviceState(s))
            if s.safety.estop_latched
                && s.safety.output_inhibited
                && s.safety.clear_reject_code == RejectCode::EStopEpochMismatch.code()
    ));

    let cleared = send_clear(&mut hal, PeerRole::ControlCore, epoch2, t0 + 4_200_000);
    assert!(matches!(
        cleared,
        Some(HalRtFrame::DeviceState(s))
            if !s.safety.estop_latched
                && s.safety.last_estop_trip_id == 0
                && s.safety.clear_accepted()
                && s.validate()
    ));

    assert!(!hal.admit_actuation(
        &hold_frame(conn, 1, 10, t0 + 100_000_000, 0b111),
        t0 + 5_000_000
    ));
    assert!(hal.admit_actuation(
        &hold_frame(conn, 2, 10, t0 + 100_000_000, 0b111),
        t0 + 5_000_000
    ));
    assert!(hal.adopt_pending_actuation(t0 + 5_500_000));
    // P1-13: worker_alive == true MUST NOT prematurely forge body.torque_on_mask before physics.
    assert_eq!(hal.body.torque_on_mask, 0);
    assert_eq!(hal.output.unknown_mask, 0b111);
    hal.apply_engine_snapshot(&plant_snap(t0 + 6_000_000, 0b111, true));
    assert_eq!(hal.body.torque_on_mask, 0b111);
    assert_eq!(
        (hal.output.verified_mask, hal.output.unknown_mask),
        (0b111, 0)
    );

    // Last EmergencyOnly peer disconnect while energized latches FULL E-Stop.
    assert!(
        hal.handle_hello(&make_hello(
            &cfg,
            PeerRole::EmergencyOnly,
            SIM_EMERGENCY_CAPABILITIES
        ))
        .outcome
        .is_accepted()
    );
    let ep_before = hal.guard.estop_epoch;
    assert!(hal.on_emergency_peer_disconnected(t0 + 7_000_000));
    assert!(hal.guard.estop_latched);
    assert!(hal.guard.estop_epoch > ep_before);
}

#[test]
fn limits_honest_engine_verification_padded_axes_and_inhibit_all() {
    let mut cfg = test_identity();
    cfg.body_limits_rad = Some([(-1.0, 1.0); MAX_BODY_JOINTS]);
    let mut hal = SimHalCore::new(100, cfg.clone());
    let conn = connect_core(&mut hal, &cfg);
    let t0 = 1_000_000_000u64;
    hal.apply_engine_snapshot(&plant_snap(t0, 0, true));

    assert!(!hal.admit_actuation(&hold_frame(conn, 1, 1, t0 + 20_000_000, 0), t0));
    let mut act = hold_frame(conn, 1, 1, t0 + 20_000_000, 1);
    act.target_rad[0] = 1.5;
    assert!(!hal.admit_actuation(&act, t0));

    act.target_rad[0] = 0.5;
    assert!(hal.admit_actuation(&act, t0) && hal.adopt_pending_actuation(t0));
    assert_eq!(
        (
            hal.output.sent_mask,
            hal.output.verified_mask,
            hal.output.unknown_mask
        ),
        (1, 0, 1)
    );
    hal.apply_engine_snapshot(&plant_snap(t0 + 20_000_000, 1, true));
    assert_eq!((hal.output.verified_mask, hal.output.unknown_mask), (1, 0));

    let _ = hal.inhibit_and_stop_all(t0 + 25_000_000);
    assert!(hal.guard.output_inhibited && !hal.guard.allows_energization());
    assert_eq!(hal.body_lease.expired_gen(), 1);

    let mut partial_cfg = test_identity();
    partial_cfg.body_joint_count = 3;
    partial_cfg.gimbal_axis_count = 2;
    partial_cfg.gimbal_present_mask = 0b11;
    let mut partial = SimHalCore::new(109, partial_cfg);
    let mut snap = plant_snap(t0, 0, true);
    snap.body_valid_mask = 0b101;
    snap.gimbal_valid_mask = 0b01;
    partial.apply_engine_snapshot(&snap);
    assert_eq!(
        partial.guard.unconfirmed_mask,
        (1u32 << 1) | (1u32 << (MAX_BODY_JOINTS + 1))
    );
}

#[test]
fn independent_leases_cross_gen_expiry_and_reconnect_reset() {
    let cfg = test_identity();
    let mut hal = SimHalCore::new(402, cfg.clone());
    let conn = connect_core(&mut hal, &cfg);
    let t0 = 10_000_000_000u64;
    hal.guard.unconfirmed_mask = 0;
    hal.imu.valid = true;
    hal.gimbal.stop_confirmed = true;

    assert!(hal.admit_actuation(&hold_frame(conn, 1, 1, t0 + 20_000_000, 0b11), t0));
    assert!(!hal.body_lease.is_energized());
    assert!(hal.adopt_pending_actuation(t0 + 5_000_000));
    assert_eq!(hal.body_lease.valid_until_ns(), t0 + 85_000_000);
    assert_eq!(hal.guard.valid_until_ns, t0 + 85_000_000);

    assert!(hal.admit_gimbal(
        &gimbal_frame(conn, 1, 1, t0 + 60_000_000, GimbalCmdKind::Home, [0.0; 3]),
        t0 + 40_000_000,
    ));
    // guard.valid_until_ns strictly tracks body lease deadline (never gimbal lease).
    assert_eq!(hal.guard.valid_until_ns, t0 + 85_000_000);
    assert!(hal.poll_deadlines(t0 + 85_000_000));
    assert!(!hal.is_body_armed() && hal.body.torque_on_mask == 0 && hal.gimbal.is_running());
    assert_eq!(hal.guard.valid_until_ns, 0);

    assert!(hal.poll_deadlines(t0 + 120_000_000));
    assert!(hal.gimbal.is_stopped());

    assert!(hal.admit_actuation(
        &hold_frame(conn, 2, 1, t0 + 150_000_000, 0b11),
        t0 + 130_000_000
    ));
    assert!(hal.adopt_pending_actuation(t0 + 130_000_000));
    assert!(hal.admit_actuation(
        &hold_frame(conn, 3, 1, t0 + 140_000_000, 0b11),
        t0 + 135_000_000
    ));
    assert!(!hal.adopt_pending_actuation(t0 + 145_000_000));
    assert!(hal.actuation.held().is_none() && hal.body.torque_on_mask == 0);

    hal.on_core_disconnected(t0 + 150_000_000);
    let re_epoch = connect_core(&mut hal, &cfg);
    let estop_ep = hal.guard.estop_epoch;
    let _ = send_clear(&mut hal, PeerRole::ControlCore, estop_ep, t0 + 151_000_000);
    assert!(hal.admit_actuation(
        &hold_frame(re_epoch, 1, 1, t0 + 180_000_000, 0b1),
        t0 + 155_000_000
    ));
    assert!(hal.adopt_pending_actuation(t0 + 155_000_000));
    assert_eq!(hal.body_generation(), 1);

    let mut lease = ChannelLeaseState::new();
    assert!(
        lease
            .validate_and_commit_actuation(1, 1, t0, t0 + 10_000_000, 80_000_000)
            .is_ok()
    );
    let expired_t = t0 + 80_000_000;
    assert!(
        lease
            .validate_ingress(1, 2, expired_t, expired_t + 10_000_000)
            .is_err()
    );
    assert!(
        lease
            .authorize_keep_alive(1, 2, expired_t, expired_t + 10_000_000, 80_000_000)
            .is_err()
    );
    assert!(!lease.is_energized() && lease.expired_gen() == 1);
}

#[test]
fn lean_5_opcode_gimbal_and_split_domain_stop_isolation() {
    let mut cfg = test_identity();
    cfg.gimbal_limits_rad = Some([(-0.5, 0.5), (-0.4, 0.4), (-0.3, 0.3)]);
    cfg.gimbal_home_rad = [0.05, -0.05, 0.0];
    let mut hal = SimHalCore::new(404, cfg.clone());
    let conn = connect_core(&mut hal, &cfg);
    let t0 = 3_000_000_000u64;
    hal.apply_engine_snapshot(&plant_snap(t0, 0, true));

    assert!(!hal.admit_gimbal(
        &gimbal_frame(
            conn,
            5,
            99,
            t0 + 20_000_000,
            GimbalCmdKind::Move,
            [0.1, 0.0, 0.0]
        ),
        t0,
    ));
    assert_eq!(
        (hal.gimbal_generation(), hal.gimbal_lease.last_slot()),
        (0, 0)
    );
    assert_eq!(
        (hal.gimbal.cmd_slot, hal.gimbal.cmd_outcome),
        (99, GimbalCmdOutcome::Rejected)
    );

    let g_admit = |h: &mut SimHalCore, s, dl, cmd, tgt, ts| {
        h.admit_gimbal(&gimbal_frame(conn, 1, s, dl, cmd, tgt), ts)
    };
    hal.imu.valid = false;
    assert!(!g_admit(
        &mut hal,
        1,
        t0 + 20_000_000,
        GimbalCmdKind::Home,
        [0.0; 3],
        t0
    ));
    hal.imu.valid = true;
    assert!(g_admit(
        &mut hal,
        1,
        t0 + 20_000_000,
        GimbalCmdKind::Home,
        [0.0; 3],
        t0
    ));
    assert_eq!(hal.gimbal.run_state, GimbalRunState::Running);
    assert!(!hal.gimbal.stop_confirmed);
    assert_eq!(hal.gimbal.commanded_rad, [0.05, -0.05, 0.0]);

    assert!(!g_admit(
        &mut hal,
        2,
        t0 + 20_000_000,
        GimbalCmdKind::Move,
        [0.9, 0.0, 0.0],
        t0 + 2_000_000
    ));
    assert!(g_admit(
        &mut hal,
        2,
        t0 + 20_000_000,
        GimbalCmdKind::Move,
        [0.2, -0.1, 0.0],
        t0 + 3_000_000
    ));
    assert_eq!(hal.gimbal.cmd_outcome, GimbalCmdOutcome::Accepted);

    assert!(g_admit(
        &mut hal,
        3,
        t0 + 60_000_000,
        GimbalCmdKind::KeepAlive,
        [0.0; 3],
        t0 + 50_000_000
    ));
    assert!(!hal.poll_deadlines(t0 + 100_000_000) && hal.gimbal.is_running());

    assert!(g_admit(
        &mut hal,
        4,
        t0 + 120_000_000,
        GimbalCmdKind::Calibrate,
        [0.0; 3],
        t0 + 105_000_000
    ));
    assert_eq!(hal.gimbal.calibrated_mask, VALID_GIMBAL_AXIS_MASK);
    assert_eq!(hal.gimbal.cmd_outcome, GimbalCmdOutcome::Completed);

    assert!(hal.admit_actuation(
        &hold_frame(conn, 1, 1, t0 + 120_000_000, 0b11),
        t0 + 106_000_000
    ));
    assert!(hal.adopt_pending_actuation(t0 + 106_000_000));
    hal.apply_engine_snapshot(&plant_snap(t0 + 107_000_000, 0b11, false));
    let body_stop_before = hal.body_stop_seq;

    assert!(g_admit(
        &mut hal,
        5,
        0,
        GimbalCmdKind::Stop,
        [0.0; 3],
        t0 + 108_000_000
    ));
    assert_eq!(hal.body_stop_seq, body_stop_before);
    assert_eq!(hal.gimbal.cmd_outcome, GimbalCmdOutcome::Pending);
    assert!(hal.has_pending_gimbal_stop() && !hal.has_pending_body_stop() && hal.is_body_armed());
    hal.apply_engine_snapshot_with_stop_seqs(
        &plant_snap(t0 + 109_000_000, 0b11, true),
        hal.confirmed_body_stop_seq,
        hal.gimbal_stop_seq,
    );
    assert_eq!(hal.gimbal.cmd_outcome, GimbalCmdOutcome::Completed);
    assert!(hal.gimbal.stop_confirmed && hal.body.torque_on_mask == 0b11);
    assert!(hal.snapshot_state().validate());
}

#[test]
fn seqpacket_peer_server_single_frame_device_state_and_clear_ack() {
    let cfg = test_identity();
    let core = Arc::new(Mutex::new(SimHalCore::new(506, cfg.clone())));
    {
        let mut g = core.lock().unwrap();
        g.apply_engine_snapshot(&plant_snap(monotonic_ns(), 0, true));
        g.worker_alive = false;
    }
    let shutdown = Arc::new(AtomicBool::new(false));
    let slot_wake = Arc::new(EventWake::new());
    let worker_wake = Arc::new(EventWake::new());
    let ctx = PeerRuntimeCtx {
        core: Arc::clone(&core),
        shutdown: Arc::clone(&shutdown),
        slot_wake: Arc::clone(&slot_wake),
        worker_wake: Arc::clone(&worker_wake),
    };

    let (srv_stream, cli_stream) = SeqPacketStream::pair().expect("pair");
    let srv_thread = thread::spawn(move || serve_peer(srv_stream, ctx));
    let _ = cli_stream.set_read_timeout(Some(Duration::from_secs(2)));
    let mut chan = HalRtChannel::new(cli_stream);

    chan.send_frame(&HalRtFrame::HelloReq(make_hello(
        &cfg,
        PeerRole::ControlCore,
        cfg.capabilities(),
    )))
    .expect("hello");
    assert!(
        matches!(chan.recv_frame().unwrap(), HalRtFrame::HelloResp(r) if r.outcome.is_accepted())
    );
    assert!(matches!(chan.recv_frame().unwrap(), HalRtFrame::DeviceState(s) if s.validate()));

    chan.send_frame(&HalRtFrame::ClearEStop(ClearEStop {
        expected_estop_epoch: 999,
    }))
    .expect("clear");
    assert!(matches!(
        chan.recv_frame().unwrap(),
        HalRtFrame::DeviceState(s) if s.validate() && s.safety.clear_ack_seq > 0 && s.safety.clear_reject_code != 0
    ));

    shutdown.store(true, Ordering::Release);
    slot_wake.notify();
    worker_wake.notify();
    drop(chan);
    srv_thread.join().expect("serve_peer join");
}

#[test]
fn real_vs_sim_parity_uid_allowlists_boot_inhibit_and_headless_ready_off() {
    // Zero gimbal_present_mask must never fall back to gimbal_axis_count.
    let mut zero_mask_cfg = test_identity();
    zero_mask_cfg.gimbal_axis_count = MAX_GIMBAL_AXES;
    zero_mask_cfg.gimbal_present_mask = 0;
    assert_eq!(zero_mask_cfg.gimbal_expected_mask(), 0);

    let mut cfg = test_identity();
    cfg.allowed_core_uid = Some(1000);
    cfg.allowed_emergency_uid = Some(2000);
    cfg.require_clear_boot_inhibit = true;
    cfg.gimbal_axis_count = 0;
    cfg.gimbal_present_mask = 0;

    let mut hal = SimHalCore::new(606, cfg.clone());
    // Wrong or missing UID fails closed with REJECT_ROLE_DENIED.
    let bad_core = hal.handle_hello_with_peer_uid(
        &make_hello(&cfg, PeerRole::ControlCore, cfg.capabilities()),
        Some(1001),
    );
    assert_eq!(bad_core.outcome, HelloOutcome::REJECT_ROLE_DENIED);
    let none_core = hal.handle_hello_with_peer_uid(
        &make_hello(&cfg, PeerRole::ControlCore, cfg.capabilities()),
        None,
    );
    assert_eq!(none_core.outcome, HelloOutcome::REJECT_ROLE_DENIED);

    // Matching UID succeeds, and require_clear_boot_inhibit keeps boot_inhibited latched.
    let ok_core = hal.handle_hello_with_peer_uid(
        &make_hello(&cfg, PeerRole::ControlCore, cfg.capabilities()),
        Some(1000),
    );
    assert!(ok_core.outcome.is_accepted());
    assert!(hal.guard.boot_inhibited);

    let bad_em =
        hal.handle_hello_with_peer_uid(&make_hello(&cfg, PeerRole::EmergencyOnly, 0), Some(1000));
    assert_eq!(bad_em.outcome, HelloOutcome::REJECT_ROLE_DENIED);
    let ok_em =
        hal.handle_hello_with_peer_uid(&make_hello(&cfg, PeerRole::EmergencyOnly, 0), Some(2000));
    assert!(ok_em.outcome.is_accepted());

    // Headless robot (gimbal_expected_mask == 0) is ready_off even if gimbal.stop_confirmed == false.
    let mut snap = plant_snap(10_000_000, 0, false);
    snap.gimbal_valid_mask = 0;
    hal.apply_engine_snapshot(&snap);
    assert!(!hal.gimbal.stop_confirmed);
    assert!(hal.is_ready_off());

    // Explicit ClearEStop clears boot_inhibited.
    let epoch = hal.guard.estop_epoch;
    let cleared = send_clear(&mut hal, PeerRole::ControlCore, epoch, 11_000_000);
    assert!(matches!(
        cleared,
        Some(HalRtFrame::DeviceState(s)) if !s.safety.boot_inhibited && s.safety.clear_accepted()
    ));
}

#[test]
fn sim_hal_tracks_imu_still_since_ns_across_ticks_motion_invalid_and_reset_pose() {
    let mut hal = SimHalCore::new(707, test_identity());
    assert_eq!(hal.imu.still_since_ns, 0);
    assert_eq!(hal.body.position_invalid_mask, 0);
    assert_eq!(hal.body.raw_position_word, [0; MAX_BODY_JOINTS]);
    assert!(hal.snapshot_state().validate());

    let t0 = 5_000_000_000u64;
    // Tick 1: quiet body (||w|| <= 0.035 rad/s) starts stillness onset at t0.
    let mut s1 = plant_snap(t0, 0, true);
    s1.angular_velocity_rad_s = [0.01, -0.01, 0.0];
    hal.apply_engine_snapshot(&s1);
    let st1 = hal.snapshot_state();
    assert!(st1.validate());
    assert!(st1.imu.valid);
    assert_eq!(st1.imu.still_since_ns, t0);
    assert_eq!(st1.body.position_invalid_mask, 0);
    assert_eq!(st1.body.raw_position_word, [0; MAX_BODY_JOINTS]);

    // Tick 2: continuous stillness at boundary <= 0.035 rad/s preserves onset t0.
    let mut s2 = plant_snap(t0 + 20_000_000, 0, true);
    s2.angular_velocity_rad_s = [BODY_STILL_RATE_RADPS as f32, 0.0, 0.0];
    hal.apply_engine_snapshot(&s2);
    let st2 = hal.snapshot_state();
    assert!(st2.validate());
    assert_eq!(st2.imu.still_since_ns, t0);
    assert!(st2.imu.still_since_ns <= st2.imu.sample_end_ns);

    // Tick 3: body rotation > 0.035 rad/s immediately resets still_since_ns to 0.
    let mut s3 = plant_snap(t0 + 40_000_000, 0, true);
    s3.angular_velocity_rad_s = [0.05, 0.0, 0.0];
    hal.apply_engine_snapshot(&s3);
    let st3 = hal.snapshot_state();
    assert!(st3.validate());
    assert!(st3.imu.valid);
    assert_eq!(st3.imu.still_since_ns, 0);

    // Tick 4 & 5: returning to stillness starts fresh onset at t4 and holds through t5.
    let t4 = t0 + 60_000_000;
    let mut s4 = plant_snap(t4, 0, true);
    s4.angular_velocity_rad_s = [0.0, 0.0, 0.0];
    hal.apply_engine_snapshot(&s4);
    assert_eq!(hal.imu.still_since_ns, t4);

    let mut s5 = plant_snap(t4 + 20_000_000, 0, true);
    s5.angular_velocity_rad_s = [0.0, 0.0, 0.0];
    hal.apply_engine_snapshot(&s5);
    assert_eq!(hal.imu.still_since_ns, t4);

    // reset_pose (apply_engine_reset) resets still_since_ns to 0 immediately; next still tick starts fresh.
    let t_reset = t4 + 40_000_000;
    let mut s_reset = plant_snap(t_reset, 0, true);
    s_reset.world_epoch = 2;
    s_reset.angular_velocity_rad_s = [0.0, 0.0, 0.0];
    hal.apply_engine_reset(&s_reset);
    let st_reset = hal.snapshot_state();
    assert!(st_reset.validate());
    assert!(st_reset.imu.valid);
    assert_eq!(st_reset.imu.still_since_ns, 0);

    let t6 = t_reset + 20_000_000;
    let mut s6 = plant_snap(t6, 0, true);
    s6.world_epoch = 2;
    s6.angular_velocity_rad_s = [0.0, 0.0, 0.0];
    hal.apply_engine_snapshot(&s6);
    assert_eq!(hal.imu.still_since_ns, t6);

    // Invalid (non-finite) IMU clears both valid and still_since_ns while keeping DeviceState valid.
    let mut s_bad = plant_snap(t6 + 20_000_000, 0, true);
    s_bad.world_epoch = 2;
    s_bad.angular_velocity_rad_s = [f32::NAN, 0.0, 0.0];
    hal.apply_engine_snapshot(&s_bad);
    let st_bad = hal.snapshot_state();
    assert!(st_bad.validate());
    assert!(!st_bad.imu.valid);
    assert_eq!(st_bad.imu.still_since_ns, 0);

    // Sample gap (> 250 ms) breaks stillness continuity cleanly.
    let t7 = t6 + 40_000_000;
    let mut s7 = plant_snap(t7, 0, true);
    s7.world_epoch = 2;
    hal.apply_engine_snapshot(&s7);
    assert_eq!(hal.imu.still_since_ns, t7);

    let t8 = t7 + BODY_STILL_MAX_GAP_NS + 10_000_000;
    let mut s8 = plant_snap(t8, 0, true);
    s8.world_epoch = 2;
    hal.apply_engine_snapshot(&s8);
    assert_eq!(hal.imu.still_since_ns, t8);
    assert!(hal.snapshot_state().validate());
}
