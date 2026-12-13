// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Direct hardware and telemetry tool handlers invoked by the Voice WebSocket bridge.
//! Control lease handback is backed directly by `Control::close_and_settle` and
//! `Control::OriginalAcquire` — never a parallel state machine.

use std::{
    sync::{
        Mutex,
        atomic::{AtomicU64, Ordering},
    },
    time::Instant,
};

use onboard_realtime_wire::{
    ControlReleaseState, Motion, PowerReading, ThermalZoneReading, ToolOutcomeStatus,
    ToolResultData, ToolResultPayload,
};
use onboard_robot_control_sdk::{Adoption, Outcome};

use crate::{
    AppState,
    control::{AdmissionGuard, Control, EmergencyStopLatched, GimbalCommand, JogOperation},
    realtime::{DirectToolOutcome, VoiceSessionGate},
    routes,
};

static VOICE_CONTROL_OP: AtomicU64 = AtomicU64::new(1_000_000_000);

fn next_voice_op() -> u64 {
    VOICE_CONTROL_OP.fetch_add(1, Ordering::Relaxed)
}

#[derive(Clone, Debug)]
pub(crate) struct VoiceLease {
    token: String,
    scope: String,
    joint: Option<String>,
    limits: Option<(f64, f64)>,
    grant: Option<u64>,
}

pub(crate) fn release_voice_control_lease(state: &AppState, lease: &Mutex<Option<VoiceLease>>) {
    let Some(provider) = state.routes.control.provider.as_ref() else {
        return;
    };
    let Ok(_guard) = state.routes.control.request.lock() else {
        return;
    };
    let mut slot = lease.lock().unwrap_or_else(|e| e.into_inner());
    let _ = release_held_control(provider, &mut slot, Instant::now() + state.timeout);
}

fn release_held_control(
    provider: &Control,
    slot: &mut Option<VoiceLease>,
    deadline: Instant,
) -> ControlReleaseState {
    let Some(lease) = slot.as_ref() else {
        return ControlReleaseState::NeverHeld;
    };
    let report = provider.close_and_settle(
        &lease.token,
        &lease.scope,
        lease.grant,
        next_voice_op(),
        deadline,
    );
    if matches!(report.state, "confirmed_released" | "idle") {
        *slot = None;
        ControlReleaseState::ConfirmedReleased
    } else {
        ControlReleaseState::ReleaseUnconfirmed
    }
}

type ToolResult<T> = Result<T, Box<ToolResultPayload>>;

fn ensure_admitted(gate: &VoiceSessionGate, admit: &AdmissionGuard, stage: &str) -> ToolResult<()> {
    if admit.verify_still_open().is_err() {
        return Err(Box::new(ToolResultPayload::simple(
            false,
            ToolOutcomeStatus::EmergencyStopLatched,
            "Emergency stop is latched. Clear stop first.",
        )));
    }
    if gate.is_open() {
        Ok(())
    } else {
        Err(Box::new(ToolResultPayload::simple(
            false,
            ToolOutcomeStatus::Rejected,
            format!("Voice session closed before {stage}."),
        )))
    }
}

fn classify_control_error(
    error: &anyhow::Error,
    stage: &str,
    unknown_on_err: bool,
    data: Option<ToolResultData>,
) -> ToolResultPayload {
    if error.is::<EmergencyStopLatched>() {
        return ToolResultPayload::simple(
            false,
            ToolOutcomeStatus::EmergencyStopLatched,
            "Emergency stop is latched. Clear stop first.",
        );
    }
    eprintln!("Voice {stage}: {error:#}");
    let (status, message) = if unknown_on_err {
        (
            ToolOutcomeStatus::Unknown,
            format!("{stage} could not be confirmed; check robot state."),
        )
    } else {
        (
            ToolOutcomeStatus::Failed,
            format!("{stage} failed; check robot state."),
        )
    };
    match data {
        Some(data) => ToolResultPayload::with_data(false, status, message, data),
        None => ToolResultPayload::simple(false, status, message),
    }
}

fn adoption_confirmed(adoption: Adoption) -> bool {
    matches!(adoption, Adoption::Adopted | Adoption::AlreadySatisfied)
}

fn outcome_summary(outcome: &Outcome) -> &'static str {
    match outcome {
        Outcome::Pending => "pending",
        Outcome::Denied(_) => "denied",
        Outcome::Conflict => "conflict",
        Outcome::NotFound => "not_found",
        Outcome::AcquireAbsent { .. } => "acquire_absent",
        Outcome::Granted { .. } | Outcome::ManualLocomotionGranted { .. } => "granted",
        Outcome::Submitted { .. } | Outcome::GimbalSubmitted { .. } => "submitted",
        Outcome::Closed {
            handed_back: true, ..
        } => "released",
        Outcome::Closed {
            handed_back: false, ..
        } => "release_unconfirmed",
        _ => "unconfirmed",
    }
}

fn classify_rejection_outcome(outcome: &Outcome, context: &str) -> ToolResultPayload {
    match outcome {
        Outcome::Denied(_) => ToolResultPayload::simple(
            false,
            ToolOutcomeStatus::Rejected,
            format!("{context} was denied by Robot Control."),
        ),
        Outcome::Conflict => ToolResultPayload::simple(
            false,
            ToolOutcomeStatus::Rejected,
            format!("{context} conflicted with an existing operation."),
        ),
        Outcome::NotFound | Outcome::AcquireAbsent { .. } => ToolResultPayload::simple(
            false,
            ToolOutcomeStatus::Rejected,
            format!("{context} grant was not found."),
        ),
        Outcome::Pending => ToolResultPayload::simple(
            false,
            ToolOutcomeStatus::Pending,
            format!("{context} is still pending confirmation."),
        ),
        other => ToolResultPayload::simple(
            false,
            ToolOutcomeStatus::Unknown,
            format!(
                "{context} could not be confirmed ({}).",
                outcome_summary(other)
            ),
        ),
    }
}

fn classify_motor_jog_outcome(
    joint: &str,
    position_rad: f64,
    outcome: &Outcome,
) -> ToolResultPayload {
    let Outcome::Submitted { axes, .. } = outcome else {
        return classify_rejection_outcome(outcome, &format!("Motor jog for {joint}"));
    };
    if axes.is_empty() {
        return classify_rejection_outcome(outcome, &format!("Motor jog for {joint}"));
    }
    let data = ToolResultData::Motor {
        joint: Some(joint.to_owned()),
        position_rad: Some(position_rad),
        release_state: None,
    };
    if axes.iter().all(|axis| adoption_confirmed(axis.adoption)) {
        ToolResultPayload::with_data(
            true,
            ToolOutcomeStatus::Adopted,
            format!("Moved {joint} to {position_rad:.3} rad."),
            data,
        )
    } else if axes
        .iter()
        .any(|axis| axis.adoption == Adoption::NotAdopted)
    {
        ToolResultPayload::with_data(
            false,
            ToolOutcomeStatus::Rejected,
            format!("Device rejected target for {joint}."),
            data,
        )
    } else {
        ToolResultPayload::with_data(
            false,
            ToolOutcomeStatus::Unknown,
            format!("Adoption of {joint} command could not be confirmed."),
            data,
        )
    }
}

fn classify_gimbal_outcome(
    outcome: &Outcome,
    release_state: ControlReleaseState,
) -> ToolResultPayload {
    let Outcome::GimbalSubmitted { adoption, .. } = outcome else {
        return classify_rejection_outcome(outcome, "Gimbal command");
    };
    let data = ToolResultData::Gimbal {
        release_state: Some(release_state),
    };
    if adoption_confirmed(*adoption) {
        if release_state == ControlReleaseState::ReleaseUnconfirmed {
            ToolResultPayload::with_data(
                false,
                ToolOutcomeStatus::Unknown,
                "Gimbal command adopted, but control release could not be confirmed.",
                data,
            )
        } else {
            ToolResultPayload::with_data(
                true,
                ToolOutcomeStatus::Adopted,
                "Gimbal command adopted and control released.",
                data,
            )
        }
    } else if *adoption == Adoption::NotAdopted {
        ToolResultPayload::with_data(
            false,
            ToolOutcomeStatus::Rejected,
            "Gimbal rejected the command.",
            data,
        )
    } else {
        ToolResultPayload::with_data(
            false,
            ToolOutcomeStatus::Unknown,
            "Gimbal command adoption could not be confirmed.",
            data,
        )
    }
}

fn open_voice_scope(
    provider: &Control,
    slot: &mut Option<VoiceLease>,
    gate: &VoiceSessionGate,
    admit: &AdmissionGuard,
    scope: &str,
    deadline: Instant,
) -> ToolResult<(String, serde_json::Value)> {
    ensure_admitted(gate, admit, &format!("opening {scope} control"))?;
    if slot.is_some() {
        let release_state = release_held_control(provider, slot, deadline);
        if release_state == ControlReleaseState::ReleaseUnconfirmed {
            let data = if scope == "gimbal" {
                ToolResultData::Gimbal {
                    release_state: Some(release_state),
                }
            } else {
                ToolResultData::Motor {
                    joint: None,
                    position_rad: None,
                    release_state: Some(release_state),
                }
            };
            return Err(Box::new(ToolResultPayload::with_data(
                false,
                ToolOutcomeStatus::Unknown,
                "Previous voice control handback could not be confirmed before switching control scope.",
                data,
            )));
        }
    }
    ensure_admitted(gate, admit, &format!("opening {scope} control"))?;
    if provider.occupied() {
        return Err(Box::new(ToolResultPayload::simple(
            false,
            ToolOutcomeStatus::Busy,
            "Control session is currently held by the operator panel.",
        )));
    }
    let opened = match provider.open_in_epoch(scope, admit.epoch(), deadline) {
        Ok(Some(val)) => val,
        Ok(None) => {
            return Err(Box::new(ToolResultPayload::simple(
                false,
                ToolOutcomeStatus::Unavailable,
                format!("Control mode '{scope}' is unavailable."),
            )));
        }
        Err(error) => {
            return Err(Box::new(classify_control_error(
                &error,
                &format!("opening {scope} control"),
                false,
                None,
            )));
        }
    };
    let Some(token) = opened
        .get("session")
        .and_then(serde_json::Value::as_str)
        .map(str::to_owned)
    else {
        return Err(Box::new(ToolResultPayload::simple(
            false,
            ToolOutcomeStatus::Failed,
            "Missing control session token.",
        )));
    };
    Ok((token, opened))
}

fn find_joint_limits(opened: &serde_json::Value, joint: &str) -> ToolResult<(f64, f64)> {
    let entry = opened
        .get("joint_limits")
        .and_then(serde_json::Value::as_array)
        .and_then(|arr| {
            arr.iter()
                .find(|entry| entry.get("joint").and_then(serde_json::Value::as_str) == Some(joint))
        })
        .ok_or_else(|| {
            Box::new(ToolResultPayload::simple(
                false,
                ToolOutcomeStatus::Rejected,
                format!("Joint '{joint}' is not available for single-motor control."),
            ))
        })?;
    let lo = entry
        .get("min_rad")
        .and_then(serde_json::Value::as_f64)
        .unwrap_or(f64::NEG_INFINITY);
    let hi = entry
        .get("max_rad")
        .and_then(serde_json::Value::as_f64)
        .unwrap_or(f64::INFINITY);
    Ok((lo, hi))
}

fn check_joint_bounds(joint: &str, position_rad: f64, (lo, hi): (f64, f64)) -> ToolResult<()> {
    if !(lo..=hi).contains(&position_rad) {
        return Err(Box::new(ToolResultPayload::simple(
            false,
            ToolOutcomeStatus::Rejected,
            format!(
                "Target {position_rad:.3} rad for '{joint}' is outside [{lo:.3}, {hi:.3}] rad."
            ),
        )));
    }
    Ok(())
}

fn execute_voice_motor_jog(
    state: &AppState,
    lease: &Mutex<Option<VoiceLease>>,
    gate: &VoiceSessionGate,
    expected_open_epoch: Option<u64>,
    joint: &str,
    position_rad: f64,
    deadline: Instant,
) -> ToolResultPayload {
    let Some(provider) = state.routes.control.provider.as_ref() else {
        return ToolResultPayload::simple(
            false,
            ToolOutcomeStatus::Unavailable,
            "Motor control is not configured.",
        );
    };
    let Some(epoch) = expected_open_epoch else {
        return ToolResultPayload::simple(
            false,
            ToolOutcomeStatus::EmergencyStopLatched,
            "Emergency stop is latched. Clear stop first.",
        );
    };
    let Ok(admit) = state.routes.emergency_stop.admit(epoch) else {
        return ToolResultPayload::simple(
            false,
            ToolOutcomeStatus::EmergencyStopLatched,
            "Emergency stop is latched. Clear stop first.",
        );
    };
    if let Err(err) = ensure_admitted(gate, &admit, "motor control started") {
        return *err;
    }
    let Ok(_slot) = state.routes.control.request.try_lock() else {
        return ToolResultPayload::simple(
            false,
            ToolOutcomeStatus::Busy,
            "Another control request is in progress.",
        );
    };
    let mut held = lease.lock().unwrap_or_else(|e| e.into_inner());
    let reuse_limits = held
        .as_ref()
        .filter(|active| {
            active.scope == "joint"
                && active.joint.as_deref() == Some(joint)
                && active.grant.is_some()
                && provider.owns(Some(&active.token), "joint")
                && admit.verify_still_open().is_ok()
                && provider.pulse(deadline).unwrap_or(false)
        })
        .and_then(|active| active.limits);

    if let Some(bounds) = reuse_limits {
        if let Err(err) = check_joint_bounds(joint, position_rad, bounds) {
            return *err;
        }
    } else {
        let (token, opened) =
            match open_voice_scope(provider, &mut held, gate, &admit, "joint", deadline) {
                Ok(pair) => pair,
                Err(err) => return *err,
            };
        let bounds = match find_joint_limits(&opened, joint)
            .and_then(|bounds| check_joint_bounds(joint, position_rad, bounds).map(|()| bounds))
        {
            Ok(bounds) => bounds,
            Err(err) => {
                let _ = provider.close_and_settle(&token, "joint", None, next_voice_op(), deadline);
                return *err;
            }
        };
        *held = Some(VoiceLease {
            token,
            scope: "joint".into(),
            joint: Some(joint.to_owned()),
            limits: Some(bounds),
            grant: None,
        });
        if let Err(err) = ensure_admitted(gate, &admit, "acquiring joint") {
            if err.status != ToolOutcomeStatus::EmergencyStopLatched {
                let _ = release_held_control(provider, &mut held, deadline);
            }
            return *err;
        }
        let grant_id = match provider.jog(
            next_voice_op(),
            JogOperation::Acquire(joint.to_owned()),
            deadline,
        ) {
            Ok(Outcome::Granted { grant, .. }) => grant,
            Ok(other) => {
                let _ = release_held_control(provider, &mut held, deadline);
                return classify_rejection_outcome(&other, &format!("Acquire for {joint}"));
            }
            Err(error) => {
                let payload = classify_control_error(&error, "motor acquire", false, None);
                if payload.status != ToolOutcomeStatus::EmergencyStopLatched {
                    let _ = release_held_control(provider, &mut held, deadline);
                }
                return payload;
            }
        };
        if let Some(active) = held.as_mut() {
            active.grant = Some(grant_id);
        }
        if let Err(err) = ensure_admitted(gate, &admit, "enabling joint hold") {
            if err.status != ToolOutcomeStatus::EmergencyStopLatched {
                let _ = release_held_control(provider, &mut held, deadline);
            }
            return *err;
        }
        match provider.jog(next_voice_op(), JogOperation::Hold, deadline) {
            Ok(Outcome::Submitted { axes, .. })
                if !axes.is_empty()
                    && axes.iter().all(|axis| adoption_confirmed(axis.adoption)) => {}
            Ok(other) => {
                let _ = release_held_control(provider, &mut held, deadline);
                return classify_motor_jog_outcome(joint, position_rad, &other);
            }
            Err(error) => {
                let payload = classify_control_error(&error, "motor hold", false, None);
                if payload.status != ToolOutcomeStatus::EmergencyStopLatched {
                    let _ = release_held_control(provider, &mut held, deadline);
                }
                return payload;
            }
        }
    }

    if let Err(err) = ensure_admitted(gate, &admit, "commanding joint position") {
        if err.status != ToolOutcomeStatus::EmergencyStopLatched {
            let _ = release_held_control(provider, &mut held, deadline);
        }
        return *err;
    }
    match provider.jog(
        next_voice_op(),
        JogOperation::Position(position_rad),
        deadline,
    ) {
        Ok(outcome) => classify_motor_jog_outcome(joint, position_rad, &outcome),
        Err(error) => {
            let payload = classify_control_error(&error, "motor position command", true, None);
            if payload.status != ToolOutcomeStatus::EmergencyStopLatched {
                let _ = release_held_control(provider, &mut held, deadline);
            }
            payload
        }
    }
}

fn execute_voice_motor_release(
    state: &AppState,
    lease: &Mutex<Option<VoiceLease>>,
    deadline: Instant,
) -> ToolResultPayload {
    let Some(provider) = state.routes.control.provider.as_ref() else {
        return ToolResultPayload::simple(
            false,
            ToolOutcomeStatus::Unavailable,
            "Motor control is not configured.",
        );
    };
    let Ok(_slot) = state.routes.control.request.try_lock() else {
        return ToolResultPayload::simple(
            false,
            ToolOutcomeStatus::Busy,
            "Another control request is in progress.",
        );
    };
    let mut held = lease.lock().unwrap_or_else(|e| e.into_inner());
    let release_state = release_held_control(provider, &mut held, deadline);
    let data = ToolResultData::Motor {
        joint: None,
        position_rad: None,
        release_state: Some(release_state),
    };
    match release_state {
        ControlReleaseState::NeverHeld => ToolResultPayload::with_data(
            true,
            ToolOutcomeStatus::Released,
            "No active voice motor control session.",
            data,
        ),
        ControlReleaseState::ConfirmedReleased => ToolResultPayload::with_data(
            true,
            ToolOutcomeStatus::Released,
            "Motor control released and handback confirmed.",
            data,
        ),
        ControlReleaseState::ReleaseUnconfirmed => ToolResultPayload::with_data(
            false,
            ToolOutcomeStatus::Unknown,
            "Motor control release could not be confirmed.",
            data,
        ),
    }
}

fn execute_voice_gimbal(
    state: &AppState,
    lease: &Mutex<Option<VoiceLease>>,
    gate: &VoiceSessionGate,
    expected_open_epoch: Option<u64>,
    command: GimbalCommand,
    deadline: Instant,
) -> ToolResultPayload {
    let Some(provider) = state.routes.control.provider.as_ref() else {
        return ToolResultPayload::simple(
            false,
            ToolOutcomeStatus::Unavailable,
            "Gimbal control is not configured.",
        );
    };
    let Some(epoch) = expected_open_epoch else {
        return ToolResultPayload::simple(
            false,
            ToolOutcomeStatus::EmergencyStopLatched,
            "Emergency stop is latched. Clear stop first.",
        );
    };
    let Ok(admit) = state.routes.emergency_stop.admit(epoch) else {
        return ToolResultPayload::simple(
            false,
            ToolOutcomeStatus::EmergencyStopLatched,
            "Emergency stop is latched. Clear stop first.",
        );
    };
    if let Err(err) = ensure_admitted(gate, &admit, "gimbal control started") {
        return *err;
    }
    let Ok(_slot) = state.routes.control.request.try_lock() else {
        return ToolResultPayload::simple(
            false,
            ToolOutcomeStatus::Busy,
            "Another control request is in progress.",
        );
    };
    let mut held = lease.lock().unwrap_or_else(|e| e.into_inner());
    let (token, _) = match open_voice_scope(provider, &mut held, gate, &admit, "gimbal", deadline) {
        Ok(pair) => pair,
        Err(err) => return *err,
    };
    *held = Some(VoiceLease {
        token,
        scope: "gimbal".into(),
        joint: None,
        limits: None,
        grant: None,
    });
    if let Err(err) = ensure_admitted(gate, &admit, "acquiring gimbal") {
        if err.status != ToolOutcomeStatus::EmergencyStopLatched {
            let _ = release_held_control(provider, &mut held, deadline);
        }
        return *err;
    }
    let grant_id = match provider.jog(next_voice_op(), JogOperation::AcquireGimbal, deadline) {
        Ok(Outcome::Granted { grant, .. }) => grant,
        Ok(other) => {
            let _ = release_held_control(provider, &mut held, deadline);
            return classify_rejection_outcome(&other, "Gimbal acquire");
        }
        Err(error) => {
            let payload = classify_control_error(&error, "gimbal acquire", false, None);
            if payload.status != ToolOutcomeStatus::EmergencyStopLatched {
                let _ = release_held_control(provider, &mut held, deadline);
            }
            return payload;
        }
    };
    if let Some(active) = held.as_mut() {
        active.grant = Some(grant_id);
    }
    if let Err(err) = ensure_admitted(gate, &admit, "sending gimbal command") {
        if err.status != ToolOutcomeStatus::EmergencyStopLatched {
            let _ = release_held_control(provider, &mut held, deadline);
        }
        return *err;
    }
    let result = provider.jog(next_voice_op(), JogOperation::Gimbal(command), deadline);
    if admit.verify_still_open().is_err()
        && result
            .as_ref()
            .err()
            .is_some_and(|e| e.is::<EmergencyStopLatched>())
    {
        return ToolResultPayload::simple(
            false,
            ToolOutcomeStatus::EmergencyStopLatched,
            "Emergency stop is latched. Clear stop first.",
        );
    }
    let release_state = release_held_control(provider, &mut held, deadline);
    match result {
        Ok(outcome) => classify_gimbal_outcome(&outcome, release_state),
        Err(error) => classify_control_error(
            &error,
            "gimbal command",
            true,
            Some(ToolResultData::Gimbal {
                release_state: Some(release_state),
            }),
        ),
    }
}

pub(crate) fn execute_ws_tool(
    state: &AppState,
    lease: &Mutex<Option<VoiceLease>>,
    gate: &VoiceSessionGate,
    motion: &Motion,
    expected_open_epoch: Option<u64>,
) -> DirectToolOutcome {
    let deadline = Instant::now() + state.timeout;
    match motion {
        Motion::EmergencyStop => {
            let (_, payload) = routes::execute_emergency_stop(
                &state.routes.emergency_stop,
                &state.routes.control,
                &state.routes.task,
                deadline,
            );
            let control_release = payload
                .get("control_release")
                .and_then(serde_json::Value::as_str)
                .unwrap_or("unknown");
            if matches!(control_release, "confirmed_released" | "idle") {
                *lease.lock().unwrap_or_else(|e| e.into_inner()) = None;
            }
            let ok = payload.get("ok").and_then(serde_json::Value::as_bool) == Some(true);
            let status = match payload
                .get("status")
                .and_then(serde_json::Value::as_str)
                .unwrap_or("unknown")
            {
                "confirmed_released" => ToolOutcomeStatus::Released,
                "requested_pending" => ToolOutcomeStatus::Pending,
                _ => ToolOutcomeStatus::Unknown,
            };
            DirectToolOutcome::Result(ToolResultPayload::with_data(
                ok,
                status,
                payload
                    .get("message")
                    .and_then(serde_json::Value::as_str)
                    .unwrap_or("Emergency stop latched."),
                ToolResultData::EmergencyStop {
                    latched: true,
                    control_release: control_release.to_owned(),
                    motion_release: payload
                        .get("motion_release")
                        .and_then(serde_json::Value::as_str)
                        .unwrap_or("unknown")
                        .to_owned(),
                    finite_tasks_release: payload
                        .get("finite_tasks_release")
                        .and_then(serde_json::Value::as_str)
                        .unwrap_or("unknown")
                        .to_owned(),
                },
            ))
        }
        Motion::ReadSystemStatus => {
            let sample = state.routes.system.sample(deadline);
            let result = if sample.get("ok").and_then(serde_json::Value::as_bool) == Some(true) {
                let thermal_zones = sample
                    .get("thermal_zones")
                    .and_then(serde_json::Value::as_array)
                    .map(|arr| {
                        arr.iter()
                            .filter_map(|zone| {
                                Some(ThermalZoneReading {
                                    name: zone.get("name")?.as_str()?.to_owned(),
                                    temperature_c: zone.get("temperature_c")?.as_f64()?,
                                })
                            })
                            .collect()
                    })
                    .unwrap_or_default();
                let power = sample
                    .get("power")
                    .and_then(serde_json::Value::as_object)
                    .map(|obj| PowerReading {
                        voltage_v: obj.get("voltage_v").and_then(serde_json::Value::as_f64),
                        current_a: obj.get("current_a").and_then(serde_json::Value::as_f64),
                        power_w: obj.get("power_w").and_then(serde_json::Value::as_f64),
                        soc_percent: obj.get("soc_percent").and_then(serde_json::Value::as_f64),
                    });
                ToolResultPayload::with_data(
                    true,
                    ToolOutcomeStatus::Completed,
                    "Read system status.",
                    ToolResultData::SystemStatus {
                        cpu_usage_percent: sample
                            .get("cpu_usage_percent")
                            .and_then(serde_json::Value::as_f64),
                        memory_total_bytes: sample
                            .get("memory_total_bytes")
                            .and_then(serde_json::Value::as_u64),
                        memory_available_bytes: sample
                            .get("memory_available_bytes")
                            .and_then(serde_json::Value::as_u64),
                        disk_available_bytes: sample
                            .get("disk_available_bytes")
                            .and_then(serde_json::Value::as_u64),
                        uptime_secs: sample
                            .get("uptime_secs")
                            .and_then(serde_json::Value::as_u64),
                        thermal_zones,
                        power,
                    },
                )
            } else {
                ToolResultPayload::simple(
                    false,
                    ToolOutcomeStatus::Unavailable,
                    "System telemetry is unavailable.",
                )
            };
            DirectToolOutcome::Result(result)
        }
        Motion::ReadTactile => {
            let (sensors, vision) = state.routes.tactile.typed_readings(deadline);
            let result = if sensors.is_empty() && vision.is_empty() {
                ToolResultPayload::simple(
                    false,
                    ToolOutcomeStatus::Unavailable,
                    "No tactile sensors are configured.",
                )
            } else {
                let any_connected =
                    sensors.iter().any(|s| s.connected) || vision.iter().any(|v| v.connected);
                let total = sensors.len() + vision.len();
                ToolResultPayload::with_data(
                    any_connected,
                    if any_connected {
                        ToolOutcomeStatus::Completed
                    } else {
                        ToolOutcomeStatus::Unavailable
                    },
                    if any_connected {
                        format!("Read {total} tactile sensor(s).")
                    } else {
                        "Configured tactile sensors did not return a current sample.".into()
                    },
                    ToolResultData::Tactile { sensors, vision },
                )
            };
            DirectToolOutcome::Result(result)
        }
        Motion::CameraSnapshot => match state.routes.media.snapshot_jpeg_base64(deadline) {
            Some(jpeg) => DirectToolOutcome::Snapshot(jpeg),
            None => {
                let message = match state.routes.media.camera_format() {
                    Some(
                        onboard_operator_client::camera::Format::H264
                        | onboard_operator_client::camera::Format::H265,
                    ) => "Server camera JPEG snapshots are only supported for MJPEG streams.",
                    _ => "Camera snapshot is unavailable.",
                };
                DirectToolOutcome::Result(ToolResultPayload::simple(
                    false,
                    ToolOutcomeStatus::Unavailable,
                    message,
                ))
            }
        },
        Motion::MotorJog {
            joint,
            position_rad,
        } => DirectToolOutcome::Result(execute_voice_motor_jog(
            state,
            lease,
            gate,
            expected_open_epoch,
            joint,
            *position_rad,
            deadline,
        )),
        Motion::MotorRelease => {
            DirectToolOutcome::Result(execute_voice_motor_release(state, lease, deadline))
        }
        Motion::GimbalPoint { yaw_deg, pitch_deg } => {
            DirectToolOutcome::Result(execute_voice_gimbal(
                state,
                lease,
                gate,
                expected_open_epoch,
                GimbalCommand::Relative {
                    yaw_deg: *yaw_deg,
                    pitch_deg: *pitch_deg,
                },
                deadline,
            ))
        }
        Motion::GimbalHome => DirectToolOutcome::Result(execute_voice_gimbal(
            state,
            lease,
            gate,
            expected_open_epoch,
            GimbalCommand::Home,
            deadline,
        )),
        Motion::GimbalCalibrate => DirectToolOutcome::Result(execute_voice_gimbal(
            state,
            lease,
            gate,
            expected_open_epoch,
            GimbalCommand::Calibrate,
            deadline,
        )),
        _ => DirectToolOutcome::Result(ToolResultPayload::simple(
            false,
            ToolOutcomeStatus::Rejected,
            "Tool must be executed through the skill dispatch flow.",
        )),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use onboard_robot_control_sdk::{AxisOutcome, DeviceTransaction, Transmission};
    use std::{
        sync::{Arc, atomic::AtomicBool},
        thread,
        time::Duration,
    };

    #[test]
    fn motor_and_gimbal_outcomes_classify_truthfully_and_strip_device_transactions() {
        let tx = DeviceTransaction {
            generation: 999_111,
            request: 42_042,
        };
        let adopted = Outcome::Submitted {
            transaction: tx,
            axes: vec![AxisOutcome {
                joint: "left_knee_pitch_joint".into(),
                axis: 20,
                transmission: Transmission::Sent,
                adoption: Adoption::Adopted,
                observed: None,
                evidence: "ok".into(),
            }],
        };
        let ok_val = classify_motor_jog_outcome("left_knee_pitch_joint", 0.25, &adopted);
        assert!(ok_val.ok);
        assert_eq!(ok_val.status, ToolOutcomeStatus::Adopted);
        let serialized = serde_json::to_string(&ok_val).unwrap();
        assert!(!serialized.contains("999111"));
        assert!(!serialized.contains("42042"));
        assert!(!serialized.contains("transaction"));

        let not_adopted = Outcome::Submitted {
            transaction: tx,
            axes: vec![AxisOutcome {
                joint: "left_knee_pitch_joint".into(),
                axis: 20,
                transmission: Transmission::NotSent,
                adoption: Adoption::NotAdopted,
                observed: None,
                evidence: "torque disabled".into(),
            }],
        };
        let rej_val = classify_motor_jog_outcome("left_knee_pitch_joint", 0.25, &not_adopted);
        assert!(!rej_val.ok);
        assert_eq!(rej_val.status, ToolOutcomeStatus::Rejected);

        let unknown = Outcome::Submitted {
            transaction: tx,
            axes: vec![AxisOutcome {
                joint: "left_knee_pitch_joint".into(),
                axis: 20,
                transmission: Transmission::PartialOrUnknown,
                adoption: Adoption::Unknown,
                observed: None,
                evidence: String::new(),
            }],
        };
        let unk_val = classify_motor_jog_outcome("left_knee_pitch_joint", 0.25, &unknown);
        assert!(!unk_val.ok);
        assert_eq!(unk_val.status, ToolOutcomeStatus::Unknown);

        let g_ok = Outcome::GimbalSubmitted {
            transaction: tx,
            transmission: Transmission::Sent,
            adoption: Adoption::Adopted,
            observed: None,
            evidence: "ok".into(),
        };
        let g_done = classify_gimbal_outcome(&g_ok, ControlReleaseState::ConfirmedReleased);
        assert!(g_done.ok);
        assert_eq!(g_done.status, ToolOutcomeStatus::Adopted);

        let g_unconfirmed = classify_gimbal_outcome(&g_ok, ControlReleaseState::ReleaseUnconfirmed);
        assert!(!g_unconfirmed.ok);
        assert_eq!(g_unconfirmed.status, ToolOutcomeStatus::Unknown);
    }

    #[test]
    fn voice_session_gate_blocks_late_worker_and_drains_in_flight_before_close() {
        let gate = Arc::new(VoiceSessionGate::new());
        let entered = gate.try_enter().expect("open gate admits worker");
        let worker_done = Arc::new(AtomicBool::new(false));
        let worker_done_bg = Arc::clone(&worker_done);
        let gate_bg = Arc::clone(&gate);

        let handle = thread::spawn(move || {
            let _guard = entered;
            thread::sleep(Duration::from_millis(60));
            assert!(!gate_bg.is_open(), "gate must report closed during drain");
            worker_done_bg.store(true, Ordering::SeqCst);
        });

        thread::sleep(Duration::from_millis(10));
        gate.close_and_wait_drained();
        assert!(worker_done.load(Ordering::SeqCst));
        assert!(gate.try_enter().is_none());
        handle.join().unwrap();
    }

    #[test]
    fn voice_release_retry_preserves_unconfirmed_identity_until_same_generation_handback_confirmed()
    {
        use onboard_operator_client::ControlClient;
        use onboard_robot_control_sdk::{
            BootTime, JointControl, JointLimit, Request, read_request, write_outcome,
        };
        use std::os::unix::net::UnixListener;

        let dir =
            std::env::temp_dir().join(format!("onboard-voice-lease-retry-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let sock = dir.join("control.sock");
        let listener = UnixListener::bind(&sock).unwrap();

        let allow_handback = Arc::new(AtomicBool::new(false));
        let allow_bg = Arc::clone(&allow_handback);
        let server = thread::spawn(move || {
            while let Ok((mut stream, _)) = listener.accept() {
                let allow_conn = Arc::clone(&allow_bg);
                thread::spawn(move || {
                    loop {
                        let Ok(req) = read_request(&mut stream) else {
                            break;
                        };
                        let outcome = match req {
                            Request::QueryMode { binding, mode } => Outcome::Mode {
                                binding,
                                mode,
                                model_sha256: None,
                                joint_control: Some(JointControl {
                                    limits: vec![JointLimit {
                                        joint: "left_knee_pitch_joint".into(),
                                        min_rad: -1.0,
                                        max_rad: 1.0,
                                    }],
                                    grant_until: Some(BootTime {
                                        boot: "boot-test".into(),
                                        ns: u64::MAX,
                                    }),
                                }),
                                gimbal_control: None,
                                walk_control: None,
                                teaching_control: None,
                            },
                            Request::Acquire { .. } => Outcome::Granted {
                                grant: 77,
                                device_generation: 11,
                                binding: "m3.2-body".into(),
                                mode: "joint".into(),
                                resources: vec!["left_knee_pitch_joint".into()],
                                until: BootTime {
                                    boot: "boot-test".into(),
                                    ns: u64::MAX,
                                },
                            },
                            Request::Release { .. } => Outcome::Closed {
                                grant: 77,
                                device_generation: Some(11),
                                handed_back: false,
                                world_reset_verified: false,
                                evidence: "still disabling torque".into(),
                            },
                            Request::QueryAcquire { .. } | Request::Query(_) => {
                                if allow_conn.load(Ordering::SeqCst) {
                                    Outcome::Closed {
                                        grant: 77,
                                        device_generation: Some(11),
                                        handed_back: true,
                                        world_reset_verified: false,
                                        evidence: "handback confirmed".into(),
                                    }
                                } else {
                                    // Wrong device generation must NOT satisfy settlement!
                                    Outcome::Closed {
                                        grant: 77,
                                        device_generation: Some(99),
                                        handed_back: true,
                                        world_reset_verified: false,
                                        evidence: "mismatched generation".into(),
                                    }
                                }
                            }
                            _ => Outcome::NotFound,
                        };
                        if write_outcome(&mut stream, &outcome).is_err() {
                            break;
                        }
                    }
                });
            }
        });

        let operator = ControlClient::new(Duration::from_secs(2)).unwrap();
        let scopes = vec![crate::control::Scope {
            name: "joint".into(),
            socket: sock.clone(),
            binding: "m3.2-body".into(),
            mode: "joint".into(),
        }];
        let provider = Control::new(operator, scopes, Duration::from_secs(5)).unwrap();

        let opened = provider
            .open("joint", Instant::now() + Duration::from_secs(2))
            .unwrap()
            .unwrap();
        let token = opened["session"].as_str().unwrap().to_owned();
        let grant_outcome = provider
            .jog(
                101,
                JogOperation::Acquire("left_knee_pitch_joint".into()),
                Instant::now() + Duration::from_secs(2),
            )
            .unwrap();
        let Outcome::Granted { grant, .. } = grant_outcome else {
            panic!("expected grant, got {grant_outcome:?}");
        };

        let mut lease = Some(VoiceLease {
            token,
            scope: "joint".into(),
            joint: Some("left_knee_pitch_joint".into()),
            limits: Some((-1.0, 1.0)),
            grant: Some(grant),
        });

        // 1st release while provider returns handed_back=false / mismatched generation -> ReleaseUnconfirmed!
        assert_eq!(
            release_held_control(
                &provider,
                &mut lease,
                Instant::now() + Duration::from_millis(120),
            ),
            ControlReleaseState::ReleaseUnconfirmed
        );
        assert!(lease.is_some());
        // Control::open must also refuse overwriting the unsettled OriginalAcquire!
        assert!(
            provider
                .open("joint", Instant::now() + Duration::from_millis(150))
                .is_err()
        );

        // 2nd retry while still unconfirmed -> MUST stay ReleaseUnconfirmed, never NeverHeld!
        assert_eq!(
            release_held_control(
                &provider,
                &mut lease,
                Instant::now() + Duration::from_millis(120),
            ),
            ControlReleaseState::ReleaseUnconfirmed
        );
        assert!(lease.is_some());

        // Provider now confirms same-grant (77), same-generation (11) handed_back=true -> ConfirmedReleased!
        allow_handback.store(true, Ordering::SeqCst);
        assert_eq!(
            release_held_control(
                &provider,
                &mut lease,
                Instant::now() + Duration::from_secs(2),
            ),
            ControlReleaseState::ConfirmedReleased
        );
        assert!(lease.is_none());

        // Next release when truly idle -> NeverHeld, and provider.open succeeds again.
        assert_eq!(
            release_held_control(
                &provider,
                &mut lease,
                Instant::now() + Duration::from_secs(1),
            ),
            ControlReleaseState::NeverHeld
        );
        assert!(
            provider
                .open("joint", Instant::now() + Duration::from_secs(1))
                .unwrap()
                .is_some()
        );

        drop(provider);
        drop(server);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn estop_blocks_post_acquire_voice_commands_and_whitelists_external_diagnostics() {
        use onboard_operator_client::ControlClient;
        use onboard_robot_control_sdk::{
            AxisOutcome, BootTime, DeviceTransaction, JointControl, JointLimit, Request,
            Transmission, read_request, write_outcome,
        };
        use std::os::unix::net::UnixListener;
        use std::sync::atomic::AtomicUsize;

        // 1. External diagnostic text whitelist strips raw internal Denied, evidence, and errors.
        let tx = DeviceTransaction {
            generation: 777_888,
            request: 42_042,
        };
        let denied = Outcome::Denied("internal bus_id=bus0 req=42042".into());
        let denied_json =
            serde_json::to_string(&classify_rejection_outcome(&denied, "Motor jog")).unwrap();
        assert!(!denied_json.contains("bus0"));
        assert!(!denied_json.contains("42042"));
        assert!(!denied_json.contains("bus_id"));

        let motor_rej = Outcome::Submitted {
            transaction: tx,
            axes: vec![AxisOutcome {
                joint: "left_knee_pitch_joint".into(),
                axis: 20,
                transmission: Transmission::NotSent,
                adoption: Adoption::NotAdopted,
                observed: None,
                evidence: "motor_bus=can0 req=42042 port=hw_port_1".into(),
            }],
        };
        let motor_json = serde_json::to_string(&classify_motor_jog_outcome(
            "left_knee_pitch_joint",
            0.2,
            &motor_rej,
        ))
        .unwrap();
        assert!(!motor_json.contains("motor_bus"));
        assert!(!motor_json.contains("42042"));
        assert!(!motor_json.contains("hw_port_1"));

        let gimbal_unk = Outcome::GimbalSubmitted {
            transaction: tx,
            transmission: Transmission::PartialOrUnknown,
            adoption: Adoption::Unknown,
            observed: None,
            evidence: "gimbal_link=port3 req=42042".into(),
        };
        let gimbal_json = serde_json::to_string(&classify_gimbal_outcome(
            &gimbal_unk,
            ControlReleaseState::ConfirmedReleased,
        ))
        .unwrap();
        assert!(!gimbal_json.contains("gimbal_link"));
        assert!(!gimbal_json.contains("42042"));

        let err_payload = classify_control_error(
            &anyhow::anyhow!("connect /run/internal-ctl.sock failed req=999"),
            "motor position command",
            true,
            None,
        );
        let err_json = serde_json::to_string(&err_payload).unwrap();
        assert!(!err_json.contains("internal-ctl"));
        assert!(!err_json.contains("999"));

        // 2. After Acquire succeeds, latching E-Stop while VoiceSessionGate stays open
        //    MUST block Hold/Position at BOTH ensure_admitted AND Control worker socket boundary.
        let dir = std::env::temp_dir().join(format!(
            "onboard-voice-estop-boundary-{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let sock = dir.join("control.sock");
        let listener = UnixListener::bind(&sock).unwrap();

        let submit_count = Arc::new(AtomicUsize::new(0));
        let submit_count_bg = Arc::clone(&submit_count);
        let server = thread::spawn(move || {
            while let Ok((mut stream, _)) = listener.accept() {
                let submits = Arc::clone(&submit_count_bg);
                thread::spawn(move || {
                    loop {
                        let Ok(req) = read_request(&mut stream) else {
                            break;
                        };
                        let outcome = match req {
                            Request::QueryMode { binding, mode } => Outcome::Mode {
                                binding,
                                mode,
                                model_sha256: None,
                                joint_control: Some(JointControl {
                                    limits: vec![JointLimit {
                                        joint: "left_knee_pitch_joint".into(),
                                        min_rad: -1.0,
                                        max_rad: 1.0,
                                    }],
                                    grant_until: Some(BootTime {
                                        boot: "boot-test".into(),
                                        ns: u64::MAX,
                                    }),
                                }),
                                gimbal_control: None,
                                walk_control: None,
                                teaching_control: None,
                            },
                            Request::Acquire { .. } => Outcome::Granted {
                                grant: 55,
                                device_generation: 3,
                                binding: "m3.2-body".into(),
                                mode: "joint".into(),
                                resources: vec!["left_knee_pitch_joint".into()],
                                until: BootTime {
                                    boot: "boot-test".into(),
                                    ns: u64::MAX,
                                },
                            },
                            Request::Submit { .. } => {
                                submits.fetch_add(1, Ordering::SeqCst);
                                Outcome::Denied("should never receive submit after estop".into())
                            }
                            _ => Outcome::Closed {
                                grant: 55,
                                device_generation: Some(3),
                                handed_back: true,
                                world_reset_verified: false,
                                evidence: "closed".into(),
                            },
                        };
                        if write_outcome(&mut stream, &outcome).is_err() {
                            break;
                        }
                    }
                });
            }
        });

        let estop = crate::control::EmergencyStop::default();
        let operator = ControlClient::new(Duration::from_secs(2)).unwrap();
        let scopes = vec![crate::control::Scope {
            name: "joint".into(),
            socket: sock.clone(),
            binding: "m3.2-body".into(),
            mode: "joint".into(),
        }];
        let provider = Control::new(operator, scopes, Duration::from_secs(5))
            .unwrap()
            .with_emergency_stop(estop.clone());
        let gate = VoiceSessionGate::new();

        // Pre-latch admission + Acquire succeed.
        let open_epoch = estop.open_epoch().unwrap();
        let admit = estop.admit(open_epoch).unwrap();
        assert!(ensure_admitted(&gate, &admit, "start").is_ok());
        assert!(
            provider
                .open("joint", Instant::now() + Duration::from_secs(2))
                .unwrap()
                .is_some()
        );
        let acquired = provider
            .jog(
                201,
                JogOperation::Acquire("left_knee_pitch_joint".into()),
                Instant::now() + Duration::from_secs(2),
            )
            .unwrap();
        assert!(matches!(acquired, Outcome::Granted { grant: 55, .. }));

        // Latch E-Stop while VoiceSessionGate is STILL OPEN and `admit` is STILL HELD!
        let _epoch = estop.latch();
        assert!(gate.is_open());
        let blocked = ensure_admitted(&gate, &admit, "enabling joint hold").unwrap_err();
        assert_eq!(blocked.status, ToolOutcomeStatus::EmergencyStopLatched);

        // Even a direct Control::jog(Hold/Position) MUST fail with EmergencyStopLatched and write 0 Submit frames!
        let hold_err = provider
            .jog(
                202,
                JogOperation::Hold,
                Instant::now() + Duration::from_secs(2),
            )
            .unwrap_err();
        assert!(hold_err.is::<EmergencyStopLatched>());
        let pos_err = provider
            .jog(
                203,
                JogOperation::Position(0.1),
                Instant::now() + Duration::from_secs(2),
            )
            .unwrap_err();
        assert!(pos_err.is::<EmergencyStopLatched>());
        assert_eq!(
            submit_count.load(Ordering::SeqCst),
            0,
            "ZERO Submit frames may reach Control after E-Stop latch"
        );

        drop(admit);
        drop(provider);
        drop(server);
        let _ = std::fs::remove_dir_all(&dir);
    }
}
