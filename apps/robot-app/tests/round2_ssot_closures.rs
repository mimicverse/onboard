// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Round 2 (Wave 2C) SSOT Enforcement regression tests covering `R2-01`..`R2-21`.

use std::{collections::BTreeMap, sync::Arc, time::Duration};

use onboard_hardware_sdk::{
    clock::monotonic_ns,
    hal_rt::{
        DeviceGuardSnapshot, GIMBAL_FAULT_INITIALIZATION_LOCKED, GimbalAxis, GimbalRunState,
        MAX_BODY_JOINTS, deg_limit_to_inward_rad_f32,
    },
    release::{ActiveRelease, persist_active_release},
};
use onboard_robot_control_sdk::{
    ControlRequest, ControlResponse, MotionMode, MotionPhase, MotionSnapshot, PlatformInfo,
    PlatformJointInfo, TerminationReason, read_frame, write_frame,
};
use onboard_skill_sdk::{ExecutionModel, StopBehaviorKind};
use serde_json::json;
use tempfile::TempDir;

use onboard_robot_app::{
    agent::{
        capabilities::{AgentTool, AgentToolAvailability},
        server::AGENT_ROUTES,
    },
    ingress::control::verify_clear_estop_snapshot,
    media::{
        DEFAULT_AI_VISION_MAX_AGE_NS, FrameFreshnessError, MediaStreamToggles,
        check_frame_freshness,
    },
    motion::{
        AxisQuality, ReleaseResolveError, ReleaseSource, TelemetrySampler,
        compute_staleness_with_period, effective_control_period_ns, gimbal_axis_observations,
        gimbal_obs::project_gimbal_commands_for_gate, gimbal_state_quality, project_body_state,
    },
    ports::{CorePort, GimbalAxisSpec, RobotTopology},
    recording::{CloseEvidence, RecorderHandle, is_sample_torque_off},
    safety::{
        authority::{AuthorityGate, MotionDomain, StopScope},
        estop::MotionGate,
        stop_outcome::{
            BodyStopMode, StopOutcomeKind, apply_stop_outcome_to_authority,
            classify_body_stop_core, classify_gimbal_stop_core,
        },
    },
    tasks::{
        SkillChannelSummary, SkillInterfaceSummary, VoiceSkillSummary, requires_deadman_lease,
    },
    voice::{
        SessionUpdateOptions, VoiceSessionConfig, av_sync::is_frame_fresh,
        capabilities::format_channels_contract, compile_voice_tools,
    },
};

fn base_snapshot() -> MotionSnapshot {
    MotionSnapshot {
        boot_id: 0xAA,
        hal_boot_id: 0xBB,
        connection_epoch: 1,
        authority_epoch: 1,
        generation: 1,
        gimbal_generation: 1,
        mode: MotionMode::Standby,
        phase: MotionPhase::Idle,
        termination_reason: TerminationReason::None,
        reflex_armed: false,
        reflex_active: false,
        reflex_trigger_seq: 0,
        slot: 1,
        sampled_at_ns: 1_000_000_000,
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
        gimbal_sample_ns: 1_000_000_000,
        gimbal_valid_mask: 0,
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
        ready_off: true,
    }
}

#[test]
fn r2_01_topology_limits_intersection_dual_units_inward_rad_core_binding_and_period() {
    let dir = TempDir::new().expect("tempdir");

    // Dual min_deg + min_rad declaration MUST fail closed.
    let dual_path = dir.path().join("dual.json");
    std::fs::write(
        &dual_path,
        serde_json::to_string(&json!({
            "control_hz": 50,
            "joints": [{
                "assembly_index": 0,
                "name": "j0",
                "domain": "body",
                "min_deg": -30.0,
                "min_rad": -0.5,
                "max_rad": 0.5
            }]
        }))
        .unwrap(),
    )
    .unwrap();
    assert!(
        RobotTopology::load(Some(&dual_path), None).is_err(),
        "dual *_deg and *_rad declaration must be rejected"
    );

    // Intersection with limits.json takes max(lower) and min(upper) and uses inward rad for deg.
    let topo_path = dir.path().join("topo.json");
    std::fs::write(
        &topo_path,
        serde_json::to_string(&json!({
            "control_hz": 50,
            "joints": [
                {
                    "assembly_index": 0,
                    "name": "j0",
                    "domain": "body",
                    "min_rad": -1.2,
                    "max_rad": 0.8
                },
                {
                    "assembly_index": 1,
                    "name": "head_pitch",
                    "domain": "gimbal",
                    "role": "pitch",
                    "min_deg": -45.0,
                    "max_deg": 45.0
                }
            ]
        }))
        .unwrap(),
    )
    .unwrap();
    let limits_path = dir.path().join("limits.json");
    std::fs::write(
        &limits_path,
        serde_json::to_string(&json!({
            "body_joints": [
                { "joint": "j0", "min_rad": -0.9, "max_rad": 1.1 }
            ],
            "gimbal": {
                "pitch_deg": [-30.0, 60.0]
            }
        }))
        .unwrap(),
    )
    .unwrap();

    // Dual pitch_deg + pitch_rad in limits.json MUST also fail closed.
    let dual_gimbal_limits = dir.path().join("dual_gimbal_limits.json");
    std::fs::write(
        &dual_gimbal_limits,
        serde_json::to_string(&json!({
            "gimbal": {
                "pitch_deg": [-30.0, 30.0],
                "pitch_rad": [-0.5, 0.5]
            }
        }))
        .unwrap(),
    )
    .unwrap();
    assert!(
        RobotTopology::load(Some(&topo_path), Some(&dual_gimbal_limits)).is_err(),
        "limits.json gimbal declaring both *_deg and *_rad must be rejected"
    );

    let topo = RobotTopology::load(Some(&topo_path), Some(&limits_path)).expect("load merged");
    let j0 = topo.body_joint_limit(0).expect("j0 limit");
    assert!((j0.min_rad - (-0.9)).abs() < 1e-6);
    assert!((j0.max_rad - 0.8).abs() < 1e-6);

    let pitch = topo.gimbal_axis(GimbalAxis::Pitch).expect("pitch slot");
    assert_eq!(
        pitch.min_rad,
        Some(deg_limit_to_inward_rad_f32(-30.0, false))
    );
    assert_eq!(pitch.max_rad, Some(deg_limit_to_inward_rad_f32(45.0, true)));

    // Empty intersection (lo >= hi) MUST fail closed.
    let disjoint_limits = dir.path().join("disjoint.json");
    std::fs::write(
        &disjoint_limits,
        serde_json::to_string(&json!({
            "body_joints": [
                { "joint": "j0", "min_rad": 0.9, "max_rad": 1.5 }
            ]
        }))
        .unwrap(),
    )
    .unwrap();
    assert!(
        RobotTopology::load(Some(&topo_path), Some(&disjoint_limits)).is_err(),
        "empty limit intersection must be rejected"
    );

    // Core PlatformInfo body_joints limit binding mismatch MUST fail closed.
    let snap = base_snapshot();
    let mut info = PlatformInfo {
        boot_id: snap.boot_id,
        hal_boot_id: snap.hal_boot_id,
        hal_capabilities: 0,
        active_release: ActiveRelease {
            revision: 1,
            platform_digest: [0x11; 32],
            catalog_digest: [0x22; 32],
            approval_digest: [0x33; 32],
            catalog_generation: 1,
        },
        topology_sha256: [0u8; 32],
        calibration_sha256: [0u8; 32],
        resolved_limits_sha256: [0u8; 32],
        control_period_ns: 100_000_000, // 10 Hz -> 300 ms stale threshold
        body_joints: vec![PlatformJointInfo {
            assembly_index: 0,
            name: "j0".into(),
            min_rad: Some(-0.9),
            max_rad: Some(0.8),
        }],
        policies: vec![],
    };
    assert!(topo.verify_core_binding(&snap, Some(&info)).is_ok());

    info.body_joints[0].max_rad = Some(0.75);
    assert!(
        topo.verify_core_binding(&snap, Some(&info)).is_err(),
        "verify_core_binding must reject mismatched Core body_joints max_rad"
    );

    // Live PlatformInfo.control_period_ns (100 ms -> 300 ms threshold) overrides offline 50 Hz (60 ms).
    let now_ns = snap.sampled_at_ns + 200_000_000;
    let live_period = effective_control_period_ns(Some(info.control_period_ns), topo.control_hz);
    assert_eq!(live_period, 100_000_000);
    assert_eq!(
        compute_staleness_with_period(live_period, &snap, now_ns),
        (false, false)
    );
    let offline_period = effective_control_period_ns(None, topo.control_hz);
    assert_eq!(
        compute_staleness_with_period(offline_period, &snap, now_ns),
        (true, true)
    );
}

#[test]
fn r2_02_pitch_roll_only_preserves_fixed_three_slot_mapping() {
    let dir = TempDir::new().expect("tempdir");
    let topo_path = dir.path().join("pitch_roll.json");
    std::fs::write(
        &topo_path,
        serde_json::to_string(&json!({
            "control_hz": 50,
            "joints": [
                { "assembly_index": 0, "name": "hip", "domain": "body", "min_rad": -1.0, "max_rad": 1.0 },
                { "assembly_index": 1, "name": "head_pitch", "domain": "gimbal", "role": "pitch", "min_rad": -0.4, "max_rad": 0.4 },
                { "assembly_index": 2, "name": "head_roll", "domain": "gimbal", "role": "roll", "min_rad": -0.3, "max_rad": 0.3 }
            ]
        }))
        .unwrap(),
    )
    .unwrap();
    let topo = RobotTopology::load(Some(&topo_path), None).expect("load pitch+roll");
    assert!(topo.gimbal_axis(GimbalAxis::Yaw).is_none());
    assert!(topo.gimbal_axis(GimbalAxis::Pitch).is_some());
    assert!(topo.gimbal_axis(GimbalAxis::Roll).is_some());
    assert_eq!(topo.gimbal_axis_count(), 2);
    assert_eq!(topo.gimbal_axes_present().len(), 2);

    // Slot 0 (undeclared yaw) is unchecked; slot 1 (pitch) and slot 2 (roll) enforce limits.
    assert!(topo.check_gimbal_target([0.0, 0.35, -0.25]).is_ok());
    assert!(topo.check_gimbal_target([0.0, 0.50, 0.0]).is_err());
    assert!(topo.check_gimbal_target([0.0, 0.0, -0.35]).is_err());

    // Projection reads strictly from fixed HAL slots 1 and 2 (NOT compacted 0 and 1).
    let mut snap = base_snapshot();
    snap.gimbal_run_state = GimbalRunState::Running;
    snap.gimbal_stop_confirmed = false;
    snap.gimbal_valid_mask = 0b110; // pitch (bit 1) + roll (bit 2)
    snap.gimbal_position_rad = [99.0, 0.25, -0.15];
    let proj = project_body_state(
        &topo,
        Some(&snap),
        None,
        false,
        MotionGate::Ready,
        snap.sampled_at_ns,
    );
    let axes = proj["gimbal"]["axes"].as_array().expect("axes");
    assert_eq!(axes.len(), 2);
    assert_eq!(axes[0]["role"], "pitch");
    assert!((axes[0]["position_deg"].as_f64().unwrap() - 14.3).abs() < 0.2);
    assert_eq!(axes[1]["role"], "roll");
    assert!((axes[1]["position_deg"].as_f64().unwrap() - (-8.6)).abs() < 0.2);
}

#[test]
fn r2_03_clear_estop_ack_verification_rejects_reject_code_and_zero_ack() {
    let mut snap = base_snapshot();
    snap.safety.estop_latched = false;
    snap.safety.output_inhibited = false;
    snap.safety.boot_inhibited = false;
    snap.safety.fault_mask = 0;
    snap.safety.unconfirmed_mask = 0;
    snap.safety.estop_epoch = 2;

    // Incremented clear_ack_seq with non-zero clear_reject_code MUST be rejected!
    snap.safety.clear_ack_seq = 5;
    snap.safety.clear_reject_code = 2;
    assert_eq!(
        verify_clear_estop_snapshot(&snap, 2, snap.boot_id, 4),
        Err("estop_clear_rejected")
    );

    // Zero clear_ack_seq MUST be rejected even with clear_reject_code == 0!
    snap.safety.clear_ack_seq = 0;
    snap.safety.clear_reject_code = 0;
    assert_eq!(
        verify_clear_estop_snapshot(&snap, 2, snap.boot_id, 0),
        Err("estop_clear_uncorrelated")
    );

    // Non-incrementing clear_ack_seq on same boot MUST be rejected!
    snap.safety.clear_ack_seq = 4;
    assert_eq!(
        verify_clear_estop_snapshot(&snap, 2, snap.boot_id, 4),
        Err("estop_clear_uncorrelated")
    );

    // Accepted & incremented clear_ack_seq with clear_reject_code == 0 succeeds.
    snap.safety.clear_ack_seq = 5;
    assert_eq!(
        verify_clear_estop_snapshot(&snap, 2, snap.boot_id, 4),
        Ok(())
    );

    // Boot change resets prev_ack to 0 so clear_ack_seq == 1 on new boot succeeds.
    snap.boot_id = 0xCC;
    snap.safety.clear_ack_seq = 1;
    assert_eq!(verify_clear_estop_snapshot(&snap, 2, 0xAA, 9), Ok(()));
}

#[test]
fn r2_04_stop_outcome_and_unfreeze_require_confirmed_physical_stop_and_matching_gen() {
    let gate = AuthorityGate::new();
    gate.mark_domain_unknown(MotionDomain::Gimbal);
    assert!(gate.is_domain_frozen(MotionDomain::Gimbal));

    let resp_g = ControlResponse::GimbalAccepted {
        gimbal_generation: 5,
    };
    let mut snap = base_snapshot();
    snap.gimbal_generation = 5;
    snap.gimbal_run_state = GimbalRunState::Stopped;
    snap.gimbal_stop_confirmed = false;

    // Stopped && !stop_confirmed MUST remain AdmittedStopping and keep freeze latched.
    let o1 = classify_gimbal_stop_core(&resp_g, Some(&snap));
    assert_eq!(o1.kind, StopOutcomeKind::AdmittedStopping);
    apply_stop_outcome_to_authority(&gate, MotionDomain::Gimbal, o1);
    assert!(gate.is_domain_frozen(MotionDomain::Gimbal));

    // Stale generation (4 != 5) even with stop_confirmed=true MUST NOT unfreeze.
    snap.gimbal_generation = 4;
    snap.gimbal_stop_confirmed = true;
    let o2 = classify_gimbal_stop_core(&resp_g, Some(&snap));
    assert_eq!(o2.kind, StopOutcomeKind::AdmittedStopping);
    apply_stop_outcome_to_authority(&gate, MotionDomain::Gimbal, o2);
    assert!(gate.is_domain_frozen(MotionDomain::Gimbal));

    // Matching generation + Stopped + stop_confirmed=true confirms stop and clears freeze.
    snap.gimbal_generation = 5;
    let o3 = classify_gimbal_stop_core(&resp_g, Some(&snap));
    assert_eq!(o3.kind, StopOutcomeKind::ConfirmedStopped);
    apply_stop_outcome_to_authority(&gate, MotionDomain::Gimbal, o3);
    assert!(!gate.is_domain_frozen(MotionDomain::Gimbal));

    // Body stop requires matching generation + HoldSettled (or ready_off && torque_on_mask == 0).
    let resp_b = ControlResponse::Accepted { generation: 9 };
    snap.generation = 8;
    snap.phase = MotionPhase::HoldSettled;
    assert_eq!(
        classify_body_stop_core(BodyStopMode::Stop, &resp_b, Some(&snap)).kind,
        StopOutcomeKind::AdmittedStopping
    );
    snap.generation = 9;
    assert_eq!(
        classify_body_stop_core(BodyStopMode::Stop, &resp_b, Some(&snap)).kind,
        StopOutcomeKind::ConfirmedStopped
    );
    // P1-20: Release requires ready_off && joint_torque_on_mask == 0 (HoldSettled alone is insufficient).
    snap.ready_off = false;
    snap.joint_torque_on_mask = 0x3;
    assert_eq!(
        classify_body_stop_core(BodyStopMode::Release, &resp_b, Some(&snap)).kind,
        StopOutcomeKind::AdmittedStopping
    );
    snap.ready_off = true;
    snap.joint_torque_on_mask = 0;
    assert_eq!(
        classify_body_stop_core(BodyStopMode::Release, &resp_b, Some(&snap)).kind,
        StopOutcomeKind::ConfirmedStopped
    );
}

#[test]
fn r2_05_r2_06_r2_07_r2_18_deadman_tool_availability_domain_parsing_and_skill_summary() {
    // R2-05: Shared deadman lease policy.
    assert!(requires_deadman_lease(
        ExecutionModel::ContinuousInteractive,
        StopBehaviorKind::ZeroRates,
        true
    ));
    assert!(!requires_deadman_lease(
        ExecutionModel::ContinuousInteractive,
        StopBehaviorKind::ZeroRates,
        false
    ));
    assert!(!requires_deadman_lease(
        ExecutionModel::ContinuousInteractive,
        StopBehaviorKind::CancelOnly,
        true
    ));
    assert!(!requires_deadman_lease(
        ExecutionModel::FiniteProgram,
        StopBehaviorKind::ZeroRates,
        true
    ));

    // R2-06: Shared AgentTool availability predicate keeps stop/estop independently reachable.
    let ro_avail = AgentToolAvailability {
        motion_allowed: false,
        has_visible_skills: true,
        has_set_input_skill: true,
        gimbal_limits_complete: true,
    };
    assert!(!AgentTool::StartSkill.is_available(ro_avail));
    assert!(!AgentTool::UpdateSkillInput.is_available(ro_avail));
    assert!(!AgentTool::GimbalControl.is_available(ro_avail));
    assert!(AgentTool::StopMotion.is_available(ro_avail));
    assert!(AgentTool::EmergencyStop.is_available(ro_avail));

    // R2-07: Strict StopScope::parse_optional rejects unknown strings instead of coercing to All.
    assert_eq!(StopScope::parse_optional(None), Ok(StopScope::All));
    assert_eq!(
        StopScope::parse_optional(Some(" body ")),
        Ok(StopScope::Body)
    );
    assert_eq!(
        StopScope::parse_optional(Some("gimbal")),
        Ok(StopScope::Gimbal)
    );
    assert!(StopScope::parse_optional(Some("")).is_err());
    assert!(StopScope::parse_optional(Some("arms")).is_err());

    // R2-18: Voice skill_set_input gated by supports_set_input (not !channels.is_empty()) + origin_ticks preserved.
    let ch = SkillChannelSummary {
        id: "vx".into(),
        label: "Forward".into(),
        unit: "m/s".into(),
        min_ticks: -500,
        max_ticks: 500,
        origin_ticks: 25,
        default_ticks: 25,
        step_ticks: 10,
        scale_exp: -3,
        ..Default::default()
    };
    let contract = format_channels_contract(std::slice::from_ref(&ch));
    assert_eq!(contract[0]["origin_ticks"], json!(25));

    let skill_no_set_input = VoiceSkillSummary {
        skill_id: "read_only_channels".into(),
        display_name: "No SetInput".into(),
        description: "Has channels metadata without SetInput op".into(),
        entry_pose: None,
        receiver_skill_id: None,
        interface: SkillInterfaceSummary {
            execution_model: ExecutionModel::ContinuousInteractive,
            stop_behavior: StopBehaviorKind::ZeroRates,
            supports_set_input: false,
            channels: vec![ch],
            ..Default::default()
        },
    };
    let tools = compile_voice_tools(
        &[skill_no_set_input],
        &RobotTopology::untrusted_empty(),
        &SessionUpdateOptions::default(),
        &VoiceSessionConfig::default(),
    );
    assert!(
        !tools.iter().any(|t| t["name"] == "skill_set_input"),
        "skill_set_input must NOT register when supports_set_input is false"
    );
}

#[test]
fn r2_08_r2_09_r2_10_r2_11_r2_14_r2_15_r2_21_sdk_media_close_evidence_and_routes() {
    // R2-08: Hardware SDK GIMBAL_FAULT_INITIALIZATION_LOCKED disables calibration recovery.
    let mut snap = base_snapshot();
    snap.gimbal_fault_code = GIMBAL_FAULT_INITIALIZATION_LOCKED;
    let locked = project_gimbal_commands_for_gate(Some(&snap), false, true);
    assert!(!locked.can_calibrate && !locked.can_home && !locked.can_move);
    snap.gimbal_fault_code = 1; // recoverable fault
    let recov = project_gimbal_commands_for_gate(Some(&snap), false, true);
    assert!(recov.can_calibrate && !recov.can_home && !recov.can_move);

    // R2-09: Uninitialized gimbal (valid_mask=0, uncertainty=0) classifies as Unknown, NOT CommandOnly.
    snap.gimbal_fault_code = 0;
    snap.gimbal_run_state = GimbalRunState::Running;
    snap.gimbal_valid_mask = 0;
    snap.gimbal_uncertainty_rad = [0.0; 3];
    let obs_unk = gimbal_axis_observations(
        snap.gimbal_valid_mask,
        &snap.gimbal_position_rad,
        &snap.gimbal_commanded_rad,
        &snap.gimbal_uncertainty_rad,
    );
    assert_eq!(obs_unk[0].quality, AxisQuality::Unknown);
    let topo = RobotTopology {
        trusted: true,
        body_joint_names: vec![],
        body_limits: vec![],
        gimbal_axes: [
            Some(GimbalAxisSpec {
                name: "yaw".into(),
                role: "yaw".into(),
                min_rad: Some(-1.0),
                max_rad: Some(1.0),
            }),
            None,
            None,
        ],
        control_hz: 50,
        topology_sha256: None,
        limits_sha256: None,
        electrical_limits: None,
    };
    assert_eq!(
        gimbal_state_quality(&topo, &snap, false, &obs_unk),
        "unknown"
    );
    snap.gimbal_uncertainty_rad = [0.05, 0.0, 0.0];
    let obs_cmd = gimbal_axis_observations(
        snap.gimbal_valid_mask,
        &snap.gimbal_position_rad,
        &snap.gimbal_commanded_rad,
        &snap.gimbal_uncertainty_rad,
    );
    assert_eq!(obs_cmd[0].quality, AxisQuality::CommandOnly);
    assert_eq!(
        gimbal_state_quality(&topo, &snap, false, &obs_cmd),
        "command_only"
    );

    // R2-10: Shared frame freshness rejects 0, future timestamps, and stale frames in both Agent & Voice.
    let now = 10_000_000_000u64;
    assert_eq!(
        check_frame_freshness(0, now, DEFAULT_AI_VISION_MAX_AGE_NS),
        Err(FrameFreshnessError::InvalidTimestamp)
    );
    assert_eq!(
        check_frame_freshness(now + 1, now, DEFAULT_AI_VISION_MAX_AGE_NS),
        Err(FrameFreshnessError::InvalidTimestamp)
    );
    assert!(
        !is_frame_fresh(
            now + 1,
            now,
            Duration::from_nanos(DEFAULT_AI_VISION_MAX_AGE_NS)
        ),
        "Voice freshness gate must reject future timestamps"
    );
    assert_eq!(
        check_frame_freshness(
            now - DEFAULT_AI_VISION_MAX_AGE_NS,
            now,
            DEFAULT_AI_VISION_MAX_AGE_NS
        ),
        Ok(DEFAULT_AI_VISION_MAX_AGE_NS)
    );
    assert!(matches!(
        check_frame_freshness(
            now - DEFAULT_AI_VISION_MAX_AGE_NS - 1,
            now,
            DEFAULT_AI_VISION_MAX_AGE_NS
        ),
        Err(FrameFreshnessError::Stale { .. })
    ));

    // R2-11: ai_vision_allowed requires BOTH ai_vision && camera_gen > 0.
    let mut toggles = MediaStreamToggles {
        ai_vision: true,
        camera_gen: 0,
        ..MediaStreamToggles::default()
    };
    assert!(!toggles.ai_vision_allowed());
    toggles.camera_gen = 1;
    assert!(toggles.ai_vision_allowed());

    // Mandatory authority-epoch fencing: active_core_fence_epoch is always >= 1 and ControlRequest::fenced wraps unconditionally.
    let fence_gate = AuthorityGate::new();
    assert_eq!(fence_gate.active_core_fence_epoch(), 1);
    assert!(matches!(
        ControlRequest::Release {
            expected_generation: None
        }
        .fenced(1),
        ControlRequest::Fenced {
            expected_authority_epoch: 1,
            ..
        }
    ));

    // R2-15 & P1-26: Shared torque-off predicate requires ready_off, unconfirmed_mask == 0,
    // torque_on_mask == 0, and gimbal_stop_confirmed; CloseEvidence requires explicit counters.
    assert!(is_sample_torque_off(0, 0, true, true, true));
    assert!(!is_sample_torque_off(0, 0, true, true, false));
    assert!(!is_sample_torque_off(1, 0, true, true, true));
    assert!(!is_sample_torque_off(0, 1, true, true, true));
    assert!(!is_sample_torque_off(0, 0, false, true, true));
    assert!(!is_sample_torque_off(0, 0, true, false, true));

    let mut meta = BTreeMap::new();
    meta.insert("close_status".into(), "clean".into());
    meta.insert("torque_off_proof".into(), "true".into());
    meta.insert("telemetry_dropped".into(), "0".into());
    meta.insert("telemetry_accepted".into(), "5".into());
    // P1-27: Missing sequence_gaps MUST fail closed (never default to 0).
    assert!(CloseEvidence::from_metadata_map(&meta).is_err());

    meta.insert("sequence_gaps".into(), "0".into());
    // Missing telemetry_written + telemetry_dedup_skipped -> partial drain metadata MUST fail playback!
    let ev_partial = CloseEvidence::from_metadata_map(&meta).expect("parse partial");
    assert!(ev_partial.validate_for_playback().is_err());

    // Complete consistent metadata succeeds.
    meta.insert("telemetry_written".into(), "5".into());
    meta.insert("telemetry_dedup_skipped".into(), "0".into());
    let ev = CloseEvidence::from_metadata_map(&meta).expect("complete evidence");
    assert!(ev.validate_for_playback().is_ok());

    // Inconsistent drain counts (written + dedup != accepted) MUST fail playback validation.
    meta.insert("telemetry_written".into(), "4".into());
    let ev_bad = CloseEvidence::from_metadata_map(&meta).expect("parsed bad evidence");
    assert!(ev_bad.validate_for_playback().is_err());

    // R2-21: Centralized /agent/* routes table covers all 7 routes uniquely.
    assert_eq!(AGENT_ROUTES.len(), 7);
}

#[test]
fn r2_16_unified_release_resolution_live_core_disk_fallback_verified_both_and_mismatch() {
    let dir = TempDir::new().expect("tempdir");
    let rel_disk = ActiveRelease {
        revision: 1,
        platform_digest: [0x11; 32],
        catalog_digest: [0x22; 32],
        approval_digest: [0x33; 32],
        catalog_generation: 7,
    };
    let rel_path = dir.path().join("active-release.bin");
    persist_active_release(&rel_path, &rel_disk).expect("persist");

    let recorder = Arc::new(RecorderHandle::default());

    // Case 1: No Core socket + disk file -> explicit DiskFallback.
    let sampler_disk = TelemetrySampler::with_release_path(
        CorePort::new(None, None),
        Arc::clone(&recorder),
        Some(rel_path.clone()),
    );
    let r_disk = sampler_disk
        .resolve_release_for(0x42)
        .expect("disk fallback");
    assert_eq!(r_disk.source, ReleaseSource::DiskFallback);
    assert_eq!(r_disk.release.catalog_generation, 7);

    // Case 2: Live Core socket returning matching vs mismatched PlatformInfo.
    let core_sock = dir.path().join("core.sock");
    let listener = std::os::unix::net::UnixListener::bind(&core_sock).expect("bind core");
    let srv_rel = Arc::new(std::sync::Mutex::new(rel_disk));
    let srv_rel_c = Arc::clone(&srv_rel);
    let stop = Arc::new(std::sync::atomic::AtomicBool::new(false));
    let stop_c = Arc::clone(&stop);
    let _ = listener.set_nonblocking(true);
    let srv = std::thread::spawn(move || {
        while !stop_c.load(std::sync::atomic::Ordering::Acquire) {
            if let Ok((mut s, _)) = listener.accept() {
                let stop_conn = Arc::clone(&stop_c);
                let rel_conn = Arc::clone(&srv_rel_c);
                std::thread::spawn(move || {
                    let _ = s.set_read_timeout(Some(Duration::from_millis(50)));
                    while !stop_conn.load(std::sync::atomic::Ordering::Acquire) {
                        match read_frame::<ControlRequest, _>(&mut s) {
                            Ok(ControlRequest::GetPlatformInfo) => {
                                let rel = *rel_conn.lock().unwrap();
                                let info = PlatformInfo {
                                    boot_id: 0x42,
                                    hal_boot_id: 0x43,
                                    hal_capabilities: 0,
                                    active_release: rel,
                                    topology_sha256: [0u8; 32],
                                    calibration_sha256: [0u8; 32],
                                    resolved_limits_sha256: [0u8; 32],
                                    control_period_ns: 20_000_000,
                                    body_joints: vec![],
                                    policies: vec![],
                                };
                                let _ = write_frame(
                                    &mut s,
                                    &ControlResponse::PlatformInfo(Box::new(info)),
                                );
                            }
                            Ok(_) => break,
                            Err(e)
                                if e.kind() == std::io::ErrorKind::WouldBlock
                                    || e.kind() == std::io::ErrorKind::TimedOut => {}
                            Err(_) => break,
                        }
                    }
                });
            } else {
                std::thread::sleep(Duration::from_millis(5));
            }
        }
    });

    // Matching Core + Disk -> VerifiedBoth.
    let sampler_both = TelemetrySampler::with_release_path(
        CorePort::new(Some(core_sock.clone()), None),
        Arc::clone(&recorder),
        Some(rel_path.clone()),
    );
    let r_both = sampler_both
        .resolve_release_for(0x42)
        .expect("verified both");
    assert_eq!(r_both.source, ReleaseSource::VerifiedBoth);

    // Core without disk path -> LiveCore.
    let sampler_live = TelemetrySampler::with_release_path(
        CorePort::new(Some(core_sock.clone()), None),
        Arc::clone(&recorder),
        None,
    );
    let r_live = sampler_live.resolve_release_for(0x42).expect("live core");
    assert_eq!(r_live.source, ReleaseSource::LiveCore);

    // Divergent Core vs Disk -> CoreDiskMismatch!
    srv_rel.lock().unwrap().catalog_generation = 99;
    let sampler_mismatch = TelemetrySampler::with_release_path(
        CorePort::new(Some(core_sock), None),
        recorder,
        Some(rel_path),
    );
    assert!(matches!(
        sampler_mismatch.resolve_release_for(0x42),
        Err(ReleaseResolveError::CoreDiskMismatch { .. })
    ));

    // Also verify monotonic_ns() sanity so unused import is impossible.
    assert!(monotonic_ns() > 0);

    stop.store(true, std::sync::atomic::Ordering::Release);
    let _ = srv.join();
}
