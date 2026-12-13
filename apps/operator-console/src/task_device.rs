// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use std::time::Instant;

use anyhow::{Context, Result, ensure};
use onboard_robot_control_sdk::{ManualLocomotionPhase, ManualLocomotionStatus, Outcome};
use onboard_skill_execution_sdk::{
    execution::{
        CancelLocomotion, CancelReleaseQuery, DeviceAction, DeviceReceipt, DeviceSubmission,
        ExecutionQuery, HandbackRecoveryStatus, Query, RecoverHandback, WalkControl,
    },
    wire::{Operation, Outcome as SkillOutcome, Reply, Request},
};
use onboard_task_api::{
    client::{Client, ClientError},
    task::{TaskQuery, TaskRecord, TaskState},
    wire::FailureCode,
};
use onboard_task_query::{LookupResult, project_response};
use serde_json::{Value, json};

use crate::model::Model;

pub(super) fn handbacks(
    client: &Client,
    task_id: u64,
    simulation: Option<(&Model, Instant)>,
) -> Result<LookupResult> {
    let record = match client.query_task(TaskQuery::TaskId(task_id)) {
        Ok(record) => record,
        Err(error) => return project_response(Err(error)),
    };
    ensure!(
        record.receipt.as_ref().map(|receipt| receipt.task_id) == Some(task_id),
        "Task query returned a different task"
    );
    project_handbacks(client, record, simulation)
}

pub(super) fn handbacks_for_record(client: &Client, record: TaskRecord) -> Result<LookupResult> {
    project_handbacks(client, record, None)
}

pub(super) fn is_record_settled(client: &Client, record: TaskRecord) -> Result<bool> {
    if !matches!(
        TaskState::try_from(record.state),
        Ok(TaskState::Succeeded | TaskState::Interrupted | TaskState::TimedOut)
    ) {
        return Ok(false);
    }
    Ok(
        matches!(handbacks_for_record(client, record)?, LookupResult::Returned(result) if result["settled"] == true),
    )
}

fn project_handbacks(
    client: &Client,
    record: TaskRecord,
    simulation: Option<(&Model, Instant)>,
) -> Result<LookupResult> {
    let receipt = record
        .receipt
        .context("Task query reply has no task receipt")?;
    let task_id = receipt.task_id;
    let first_execution = record.executions.first().copied();
    let mut executions = Vec::with_capacity(record.executions.len());
    let terminal = matches!(
        TaskState::try_from(record.state),
        Ok(TaskState::Succeeded | TaskState::Interrupted | TaskState::TimedOut)
    );
    let mut settled = terminal;
    let mut owner = None;
    let mut previous_binding = None;
    for execution in record.executions {
        let action = match query(client, execution) {
            Ok(action) => action,
            Err(ClientError::Rejected(failure)) if failure.code() == FailureCode::NotAdmitted => {
                executions.push(json!({
                    "execution_id": execution,
                    "status": "No device operation recorded",
                }));
                continue;
            }
            Err(error) => return project_response(Err(error)),
        };
        ensure!(
            action.execution_id == execution,
            "Device query returned a different execution"
        );
        let origin = action
            .locomotion_origin
            .as_ref()
            .map(|value| (value.execution_id, value.revision));
        let identity = (action.execution_id, action.revision);
        let binding = (terminal
            && simulation.is_some()
            && first_execution == Some(execution)
            && origin == Some(identity))
        .then(|| action.run_binding.clone());
        let (mut projection, device_settled) = project_current(client, action)?;
        let cancellation_closed =
            |cancel: &Value| matches!(cancel["state"].as_str(), Some("confirmed" | "unconfirmed"));
        if let Some(binding) = binding
            && cancellation_closed(&projection["cancel"])
            && (projection["cancel_retry"].is_null()
                || cancellation_closed(&projection["cancel_retry"]))
        {
            previous_binding = Some(binding);
        }
        match origin {
            Some(source) if source == identity => {
                ensure!(
                    owner.replace(source).is_none(),
                    "Multiple locomotion owners in the same task"
                );
                settled &= device_settled;
            }
            Some(source) => {
                // Only the first execution acquired this grant. Its Release settles every stage.
                projection["status"] = json!(format!("See handback for execution {}", source.0));
                settled &= owner == Some(source);
            }
            None => settled &= device_settled,
        }
        executions.push(projection);
    }
    let mut result = json!({
        "task_id": task_id, "revision": receipt.revision, "executions": executions, "settled": settled,
    });
    if let (Some(binding), Some((model, deadline))) = (previous_binding, simulation)
        && model.names_previous_world(&binding)
    {
        let can_start = model.simulation_ready(deadline)
            && client.preflight(0).is_ok_and(|admission| {
                admission.window.is_some()
                    && admission.release.is_some()
                    && !admission.principal.trim().is_empty()
            });
        result["previous_world"] = json!({ "can_start": can_start });
    }
    Ok(LookupResult::Returned(result))
}

pub(super) fn exchange(client: &Client, operation: Operation) -> Result<SkillOutcome, ClientError> {
    let reply: Reply =
        client.exchange(&Request::for_operation(operation.interface(), operation))?;
    reply.into_outcome()
}

fn query(client: &Client, execution: u64) -> Result<DeviceAction, ClientError> {
    device(
        client,
        Operation::Query(Query {
            query: Some(ExecutionQuery::Device(execution)),
        }),
    )
}

pub(super) struct ManualWalk {
    pub status: Box<ManualLocomotionStatus>,
    limits: WalkControl,
}

impl ManualWalk {
    #[cfg(test)]
    pub(crate) fn for_test(status: ManualLocomotionStatus, limits: WalkControl) -> Self {
        Self {
            status: Box::new(status),
            limits,
        }
    }

    pub fn permits(&self, speed: &onboard_task_api::value::WalkTarget) -> bool {
        let permits = |bounds: &[f64], value| match bounds {
            [min, max] => (*min..=*max).contains(&value),
            _ => false,
        };
        permits(
            &self.limits.forward_m_per_s,
            f64::from(speed.forward_mm_per_s) / 1000.0,
        ) && permits(
            &self.limits.lateral_m_per_s,
            f64::from(speed.lateral_mm_per_s) / 1000.0,
        ) && permits(
            &self.limits.yaw_rad_per_s,
            f64::from(speed.yaw_mrad_per_s) / 1000.0,
        )
    }
}

fn manual_action_status(
    client: &Client,
    execution: u64,
) -> Result<Option<(DeviceAction, Box<ManualLocomotionStatus>)>> {
    let action = query(client, execution)?;
    ensure!(
        action.execution_id == execution,
        "Device query returned a different execution"
    );
    let Some(Outcome::ManualLocomotionStatus(status)) = outcome(action.locomotion_status.as_ref())?
    else {
        return Ok(None);
    };
    if !manual_owner(
        &action,
        &status,
        outcome(action.acquisition.as_ref())?.as_ref(),
    ) {
        return Ok(None);
    }
    Ok(Some((action, status)))
}

pub(super) fn manual_status(
    client: &Client,
    execution: u64,
) -> Result<Option<Box<ManualLocomotionStatus>>> {
    Ok(manual_action_status(client, execution)?.map(|(_, status)| status))
}

pub(super) fn manual_walk(client: &Client, execution: u64) -> Result<Option<ManualWalk>> {
    let Some((action, status)) = manual_action_status(client, execution)? else {
        return Ok(None);
    };
    if !matches!(
        status.phase,
        ManualLocomotionPhase::Walking | ManualLocomotionPhase::Supporting
    ) {
        return Ok(None);
    }
    Ok(action
        .walk_control
        .map(|limits| ManualWalk { status, limits }))
}

pub(super) fn confirmed_adoption(
    client: &Client,
    predecessor: u64,
    execution: u64,
    mode: &str,
) -> Result<bool> {
    let old = query(client, predecessor)?;
    let next = query(client, execution)?;
    ensure!(
        old.execution_id == predecessor
            && next.execution_id == execution
            && predecessor != execution,
        "Device query returned a different handoff execution"
    );
    matched_adoption(&old, &next, mode)
}

fn matched_adoption(old: &DeviceAction, next: &DeviceAction, mode: &str) -> Result<bool> {
    if !owns_locomotion(old)
        || old.run_binding.is_empty()
        || old.run_binding != next.run_binding
        || old.release.is_some()
        || next.release.is_some()
    {
        return Ok(false);
    }
    let Some(Outcome::ManualLocomotionTransferred {
        successor_grant,
        successor_generation,
        ..
    }) = outcome(old.acquisition.as_ref())?
    else {
        return Ok(false);
    };
    let Some(Outcome::ManualLocomotionStatus(status)) = outcome(next.locomotion_status.as_ref())?
    else {
        return Ok(false);
    };
    if !manual_owner(next, &status, outcome(next.acquisition.as_ref())?.as_ref())
        || status.mode != mode
        || (status.grant, status.device_generation) != (successor_grant, successor_generation)
    {
        return Ok(false);
    }
    let first = match outcome(next.submission.as_ref())? {
        Some(
            Outcome::ManualMotionAdopted(first)
            | Outcome::ManualTransitionFinished {
                first_adoption: first,
                ..
            },
        ) => first,
        _ => return Ok(false),
    };
    Ok(first.transaction.generation == successor_generation
        && status.last_adoption.as_ref().is_some_and(|sample| {
            sample.number == first.number && sample.transaction.generation == successor_generation
        }))
}

fn manual_owner(
    action: &DeviceAction,
    status: &ManualLocomotionStatus,
    acquire: Option<&Outcome>,
) -> bool {
    owns_locomotion(action)
        && matches!(acquire, Some(Outcome::ManualLocomotionGranted { grant, device_generation, binding, mode, .. })
        if (*grant, *device_generation) == (status.grant, status.device_generation)
            && *binding == action.run_binding && *mode == status.mode)
}

fn owns_locomotion(action: &DeviceAction) -> bool {
    action.locomotion_origin.as_ref().is_some_and(|origin| {
        origin.execution_id == action.execution_id && origin.revision == action.revision
    })
}

pub(super) fn recover(
    client: &Client,
    execution_id: u64,
    after_cancel_release: Option<u64>,
) -> Result<LookupResult> {
    let action = match query(client, execution_id) {
        Ok(action) => action,
        Err(error) => return project_response(Err(error)),
    };
    ensure!(
        action.execution_id == execution_id,
        "Device query returned a different execution"
    );
    let explicit_cancel =
        action.cancel_release.is_some() || action.cancel_recovery_release.is_some();
    let (readback, _) = project_current(client, action)?;
    let current_failure = readback["after_cancel_release"]
        .as_str()
        .and_then(|number| number.parse().ok());
    match after_cancel_release {
        Some(number) if current_failure != Some(number) => {
            return Ok(LookupResult::Returned(readback));
        }
        None if readback["recover_execution"].is_null()
            || (explicit_cancel && readback["recover_after_denied_cancel"] != true) =>
        {
            return Ok(LookupResult::Returned(readback));
        }
        _ => {}
    }
    let operation = Operation::RecoverHandback(RecoverHandback {
        execution_id,
        after_cancel_release,
    });
    project_response(device(client, operation).map(|action| {
        ensure!(
            action.execution_id == execution_id,
            "Recovery returned a different execution"
        );
        project_current(client, action).map(|(value, _)| value)
    }))
}

pub(super) fn cancel(client: &Client, execution_id: u64) -> Result<LookupResult> {
    project_response(
        device(
            client,
            Operation::CancelLocomotion(CancelLocomotion { execution_id }),
        )
        .map(|action| project_cancel_reply(&action, execution_id)),
    )
}

fn project_cancel_reply(action: &DeviceAction, execution_id: u64) -> Result<Value> {
    ensure!(
        action.execution_id == execution_id && owns_locomotion(action),
        "Invalid original locomotion cancellation receipt"
    );
    let acquisition = outcome(action.acquisition.as_ref())?;
    if let Some(receipt) = action.cancel_release.as_ref() {
        return project_cancel_receipt(
            receipt,
            cancel_grant(acquisition.as_ref()),
            action.cancel_dispatched_by_owner,
        )
        .map(|(value, _)| value);
    }
    let never_acquired = match (action.operation, acquisition.as_ref()) {
        (0, None) => action.acquisition.is_none(),
        (1.., Some(Outcome::Denied(_))) => true,
        _ => false,
    };
    let state = if never_acquired && action.submission.is_none() && action.release.is_none() {
        "no_device"
    } else {
        "pending"
    };
    Ok(json!({ "state": state }))
}

fn cancel_grant(acquisition: Option<&Outcome>) -> Option<(u64, u64)> {
    match acquisition {
        Some(Outcome::ManualLocomotionGranted {
            grant,
            device_generation,
            ..
        })
        | Some(Outcome::Closed {
            grant,
            device_generation: Some(device_generation),
            ..
        }) => Some((*grant, *device_generation)),
        _ => None,
    }
}

fn project_cancel_receipt(
    receipt: &DeviceSubmission,
    original: Option<(u64, u64)>,
    dispatched_by_owner: bool,
) -> Result<(Value, Option<u64>)> {
    let reply = outcome(receipt.receipt.as_ref())?;
    let (state, evidence, failed, world_reset_verified) = match reply.as_ref() {
        Some(Outcome::Closed {
            grant,
            device_generation: Some(generation),
            handed_back,
            world_reset_verified,
            evidence,
        }) if original == Some((*grant, *generation)) => (
            if *handed_back {
                "confirmed"
            } else {
                "unconfirmed"
            },
            Some(evidence.as_str()),
            (!*handed_back && receipt.operation > 0).then_some(receipt.operation),
            *world_reset_verified,
        ),
        Some(Outcome::Denied(reason)) => ("unconfirmed", Some(reason.as_str()), None, false),
        _ => ("pending", None, None, false),
    };
    let mut value = json!({
        "number": receipt.operation.to_string(), "state": state, "evidence": evidence,
    });
    if original.is_some() && receipt.operation != 0 && matches!(reply, Some(Outcome::Denied(_))) {
        value["denied"] = json!(true);
    }
    if receipt.operation != 0 && state == "confirmed" && world_reset_verified {
        value["returned_to_initial_pose"] = json!(true);
    }
    if receipt.operation != 0
        && original.is_some()
        && (matches!(reply, Some(Outcome::Pending)) || (dispatched_by_owner && reply.is_none()))
    {
        value["accepted"] = json!(true);
    }
    Ok((value, failed))
}

pub(super) fn cancel_receipt(
    client: &Client,
    task_id: u64,
    execution_id: u64,
    release_number: u64,
) -> Result<LookupResult> {
    let record = match client.query_task(TaskQuery::TaskId(task_id)) {
        Ok(record) => record,
        Err(error) => return project_response(Err(error)),
    };
    ensure!(
        record.receipt.as_ref().map(|receipt| receipt.task_id) == Some(task_id),
        "Task query returned a different task"
    );
    if !record.executions.contains(&execution_id) {
        return Ok(LookupResult::Rejected(
            json!({ "detail": "The execution does not belong to this task." }),
        ));
    }
    let action = match query(client, execution_id) {
        Ok(action) => action,
        Err(error) => return project_response(Err(error)),
    };
    ensure!(
        action.execution_id == execution_id,
        "Device query returned a different execution"
    );
    let acquisition = outcome(action.acquisition.as_ref())?;
    let Some(target) = cancel_grant(acquisition.as_ref()).filter(|_| owns_locomotion(&action))
    else {
        return Ok(LookupResult::Rejected(
            json!({ "detail": "The original cancellation grant is unavailable." }),
        ));
    };
    project_response(
        query_cancel_release(client, execution_id, release_number).map(|receipt| {
            let dispatched = action.cancel_dispatched_by_owner
                && action
                    .cancel_release
                    .as_ref()
                    .is_some_and(|first| first.operation == release_number);
            project_cancel_receipt(&receipt, Some(target), dispatched).map(|(value, _)| value)
        }),
    )
}

fn query_cancel_release(
    client: &Client,
    execution_id: u64,
    release_number: u64,
) -> Result<DeviceSubmission, ClientError> {
    let request = Operation::Query(Query {
        query: Some(ExecutionQuery::CancelRelease(CancelReleaseQuery {
            execution_id,
            release_number,
        })),
    });
    match exchange(client, request)? {
        SkillOutcome::CancelReleaseReceipt(receipt) if receipt.operation == release_number => {
            Ok(receipt)
        }
        _ => Err(ClientError::UnexpectedOutcome),
    }
}

fn pending_retry_predecessor(
    retry: &DeviceSubmission,
    first_failed: u64,
    original: (u64, u64),
    lookup: impl FnOnce(u64) -> Option<DeviceSubmission>,
) -> Result<Option<u64>> {
    let Some(receipt) = retry.receipt.as_ref() else {
        return Ok(None);
    };
    // Skill persists a numbered Pending receipt before asking Control to Release.
    // An empty disposition with a reason is that registered attempt, not a grant readback.
    let pending = (receipt.outcome.is_empty() && !receipt.reason.is_empty())
        || matches!(outcome(Some(receipt))?, Some(Outcome::Pending));
    let Some(previous) = retry
        .operation
        .checked_sub(1)
        .filter(|number| pending && *number >= first_failed)
    else {
        return Ok(None);
    };
    if previous == first_failed {
        return Ok(Some(previous));
    }
    let Some(receipt) = lookup(previous).filter(|receipt| receipt.operation == previous) else {
        return Ok(None);
    };
    project_cancel_receipt(&receipt, Some(original), false).map(|(_, failed)| failed)
}

fn project_current(client: &Client, action: DeviceAction) -> Result<(Value, bool)> {
    let execution = action.execution_id;
    project(action, |number| {
        query_cancel_release(client, execution, number).ok()
    })
}

fn device(client: &Client, operation: Operation) -> Result<DeviceAction, ClientError> {
    // Share the Task lookup's absolute HTTP deadline with the Skill operation.
    match exchange(client, operation)? {
        SkillOutcome::Device(action) => Ok(action),
        _ => Err(ClientError::UnexpectedOutcome),
    }
}

struct CancelProjection {
    cancel: Option<Value>,
    cancel_retry: Option<Value>,
    failed: Option<u64>,
}

struct SettlementSummary<'a> {
    expected_grant: Option<(u64, u64)>,
    status: &'static str,
    evidence: Option<&'a str>,
    settled: bool,
    release_mismatch: bool,
    acquire_confirmed: bool,
}

struct RecoveryProjection<'a> {
    recovery_handback: Option<bool>,
    recovered: Option<Outcome>,
    confirmed: bool,
    ordinary_after_denial: bool,
    recoverable: bool,
    status: Option<&'a str>,
}

fn project(
    action: DeviceAction,
    lookup_cancel_release: impl FnOnce(u64) -> Option<DeviceSubmission>,
) -> Result<(Value, bool)> {
    let release = outcome(action.release.as_ref())?;
    let acquire = outcome(action.acquisition.as_ref())?;
    let preparation = outcome(
        action
            .preparation
            .as_ref()
            .and_then(|step| step.receipt.as_ref()),
    )?;
    let preparation_denied = match &preparation {
        Some(Outcome::Denied(reason)) => Some(reason.as_str()),
        _ => None,
    };
    let original = owns_locomotion(&action)
        .then(|| cancel_grant(acquire.as_ref()))
        .flatten();
    let readiness = action.handback_recovery_status();
    let cancels = project_cancellations(&action, original, readiness, lookup_cancel_release)?;
    let live = project_live_locomotion(&action, acquire.as_ref())?;
    let manual = action.locomotion_origin.is_some();
    let settlement = evaluate_settlement(
        &action,
        release.as_ref(),
        acquire.as_ref(),
        original,
        manual,
    );
    // Closure recorded under Acquire can arrive after the original Release.
    let acquisition = match acquire.as_ref() {
        Some(Outcome::Closed {
            handed_back,
            evidence,
            ..
        }) if !manual || original.is_some() => {
            Some(json!({"handed_back": handed_back, "evidence": evidence}))
        }
        _ => None,
    };
    let transfer = match acquire.as_ref() {
        Some(Outcome::ManualLocomotionTransferred {
            grant,
            device_generation,
            successor_grant,
            successor_generation,
        }) if owns_locomotion(&action) => Some(json!({
            "grant": grant.to_string(),
            "device_generation": device_generation.to_string(),
            "successor_grant": successor_grant.to_string(),
            "successor_generation": successor_generation.to_string(),
        })),
        _ => None,
    };
    let recovery_item = action.recovery_release.as_ref();
    let recovery = evaluate_recovery(
        recovery_item,
        release.as_ref(),
        &settlement,
        &cancels,
        readiness,
        original,
        manual,
    )?;
    let recover_execution = recovery
        .recoverable
        .then(|| action.execution_id.to_string());
    Ok((
        json!({
            "execution_id": action.execution_id,
            "grant_owner": action.locomotion_origin.map(|origin| origin.execution_id),
            "locomotion": live,
            "operation": action.operation,
            "status": settlement.status,
            "evidence": settlement.evidence,
            "preparation_denied": preparation_denied,
            "release_recorded": release.is_some(),
            "acquisition": acquisition,
            "grant": original.map(|(grant, _)| grant.to_string()),
            "device_generation": original.map(|(_, generation)| generation.to_string()),
            "transfer": transfer,
            "cancel": cancels.cancel,
            "cancel_retry": cancels.cancel_retry,
            "after_cancel_release": cancels.failed.filter(|_| recovery.recoverable).map(|number| number.to_string()),
            "recovery": recovery_item.map(|item| json!({
                "number": item.operation.to_string(),
                "handed_back": recovery.recovery_handback,
                "evidence": match &recovery.recovered {
                    Some(Outcome::Closed { evidence, .. }) if recovery.recovery_handback.is_some() => Some(evidence.as_str()),
                    _ => None,
                }
            })),
            "handback_recovery_status": recovery.status,
            "recover_after_denied_cancel": recovery.ordinary_after_denial,
            "recover_execution": recover_execution,
        }),
        recovery.confirmed,
    ))
}

fn project_cancellations(
    action: &DeviceAction,
    original: Option<(u64, u64)>,
    readiness: HandbackRecoveryStatus,
    lookup_cancel_release: impl FnOnce(u64) -> Option<DeviceSubmission>,
) -> Result<CancelProjection> {
    let (cancel, failed) = match action.cancel_release.as_ref() {
        Some(receipt) => {
            let (value, failed) =
                project_cancel_receipt(receipt, original, action.cancel_dispatched_by_owner)?;
            (Some(value), failed)
        }
        None => (None, None),
    };
    let (cancel_retry, failed) = match action.cancel_recovery_release.as_ref() {
        Some(receipt) => {
            let expected =
                original.filter(|_| failed.is_some_and(|first| receipt.operation > first));
            let (value, retry_failed) = project_cancel_receipt(receipt, expected, false)?;
            let predecessor =
                if let (None, Some(target), Some(first), HandbackRecoveryStatus::Ready) =
                    (retry_failed, expected, failed, readiness)
                {
                    pending_retry_predecessor(receipt, first, target, lookup_cancel_release)?
                } else {
                    retry_failed
                };
            (Some(value), predecessor)
        }
        None => (None, failed),
    };
    Ok(CancelProjection {
        cancel,
        cancel_retry,
        failed,
    })
}

fn project_live_locomotion(
    action: &DeviceAction,
    acquire: Option<&Outcome>,
) -> Result<Option<Value>> {
    match outcome(action.locomotion_status.as_ref())? {
        Some(Outcome::ManualLocomotionStatus(status)) => {
            if !manual_owner(action, &status, acquire) {
                return Ok(None);
            }
            let last_adoption = status
                .last_adoption
                .as_ref()
                .filter(|adoption| adoption.transaction.generation == status.device_generation)
                .map(|adoption| {
                    json!({
                        "number": adoption.number.to_string(),
                        "transaction": {
                            "generation": adoption.transaction.generation.to_string(),
                            "request": adoption.transaction.request.to_string(),
                        },
                        "adopted_at": adoption.adopted_at,
                        "commanded_velocity": adoption.commanded_velocity,
                    })
                });
            Ok(Some(json!({
                "grant": status.grant.to_string(),
                "device_generation": status.device_generation.to_string(),
                "mode": status.mode,
                "phase": status.phase,
                "last_adoption": last_adoption,
                "walk_control": action.walk_control.as_ref().map(|limits| json!({
                    "forward_m_per_s": limits.forward_m_per_s,
                    "lateral_m_per_s": limits.lateral_m_per_s,
                    "yaw_rad_per_s": limits.yaw_rad_per_s,
                })),
            })))
        }
        None => Ok(None),
        _ => anyhow::bail!("Unexpected locomotion status receipt"),
    }
}

fn evaluate_settlement<'a>(
    action: &DeviceAction,
    release: Option<&'a Outcome>,
    acquire: Option<&'a Outcome>,
    original: Option<(u64, u64)>,
    manual: bool,
) -> SettlementSummary<'a> {
    // The owning Acquire identifies the grant throughout manual locomotion. Other
    // device operations can report their first generation in the original Release.
    let expected_grant = if manual {
        original
    } else {
        cancel_grant(acquire).or_else(|| cancel_grant(release))
    };
    let matches_grant = |receipt: Option<&Outcome>| {
        expected_grant.is_some() && cancel_grant(receipt) == expected_grant
    };
    let release_mismatch = matches!(release, Some(Outcome::Closed { .. }))
        && (manual || expected_grant.is_some())
        && !matches_grant(release);
    let acquire_confirmed = matches!(
        acquire,
        Some(Outcome::Closed {
            handed_back: true,
            ..
        })
    ) && if manual {
        original.is_some()
    } else {
        !release_mismatch
    };
    let (status, evidence, settled) = match (release, acquire) {
        _ if release_mismatch => ("Release receipt does not match acquisition", None, false),
        (
            Some(Outcome::Closed {
                handed_back: true,
                evidence,
                ..
            }),
            _,
        ) => ("Handback confirmed", Some(evidence.as_str()), true),
        (
            Some(Outcome::Closed {
                handed_back: false,
                evidence,
                ..
            }),
            _,
        ) => ("Handback unconfirmed", Some(evidence.as_str()), false),
        (
            None,
            Some(Outcome::Closed {
                handed_back: true, ..
            }),
        ) if acquire_confirmed => ("Handback confirmed", None, true),
        (None, Some(Outcome::ManualLocomotionTransferred { .. })) if owns_locomotion(action) => {
            ("Control transferred", None, true)
        }
        (None, Some(Outcome::Denied(reason))) => {
            ("Acquisition denied", Some(reason.as_str()), true)
        }
        (None, Some(Outcome::AcquireAbsent { .. })) => ("No acquisition recorded", None, false),
        _ => ("Awaiting handback confirmation", None, false),
    };
    SettlementSummary {
        expected_grant,
        status,
        evidence,
        settled,
        release_mismatch,
        acquire_confirmed,
    }
}

fn evaluate_recovery<'a>(
    recovery: Option<&DeviceSubmission>,
    release: Option<&Outcome>,
    settlement: &SettlementSummary<'_>,
    cancels: &CancelProjection,
    readiness: HandbackRecoveryStatus,
    original: Option<(u64, u64)>,
    manual: bool,
) -> Result<RecoveryProjection<'a>> {
    let matches_grant = |receipt: Option<&Outcome>| {
        settlement.expected_grant.is_some() && cancel_grant(receipt) == settlement.expected_grant
    };
    let recovered = outcome(recovery.and_then(|item| item.receipt.as_ref()))?;
    let cancel_denied = cancels
        .cancel
        .as_ref()
        .is_some_and(|receipt| receipt["denied"] == true)
        && cancels.cancel_retry.is_none();
    let recovery_expected = matches!(
        release,
        Some(Outcome::Closed {
            handed_back: false,
            ..
        })
    ) || (release.is_none() && cancel_denied);
    let recovery_handback = match recovered.as_ref() {
        Some(Outcome::Closed { handed_back, .. })
            if recovery_expected
                && !settlement.release_mismatch
                && matches_grant(recovered.as_ref()) =>
        {
            Some(*handed_back)
        }
        _ => None,
    };
    let mismatched_receipt = settlement.release_mismatch
        || (matches!(recovered, Some(Outcome::Closed { .. }))
            && !matches_grant(recovered.as_ref()));
    let confirmed = settlement.settled
        || recovery_handback == Some(true)
        || cancels
            .cancel
            .as_ref()
            .is_some_and(|receipt| receipt["state"] == "confirmed")
        || cancels
            .cancel_retry
            .as_ref()
            .is_some_and(|receipt| receipt["state"] == "confirmed")
        || settlement.acquire_confirmed;
    let recovery_ready =
        readiness == HandbackRecoveryStatus::Ready && !confirmed && !mismatched_receipt;
    let ordinary_after_denial = recovery_ready && original.is_some() && cancel_denied;
    let recoverable = ordinary_after_denial
        || recovery_ready
            && ((cancels.cancel.is_none()
                && cancels.cancel_retry.is_none()
                && (!manual || original.is_some()))
                || cancels.failed.is_some_and(|number| number < u64::MAX));
    let status = match readiness {
        HandbackRecoveryStatus::Unspecified => None,
        HandbackRecoveryStatus::WaitingForSettlement => Some("waiting_for_settlement"),
        HandbackRecoveryStatus::WaitingForControl => Some("waiting_for_control"),
        HandbackRecoveryStatus::Ready => Some("ready"),
        HandbackRecoveryStatus::Unavailable => Some("unavailable"),
    };
    Ok(RecoveryProjection {
        recovery_handback,
        recovered,
        confirmed,
        ordinary_after_denial,
        recoverable,
        status,
    })
}

fn outcome(receipt: Option<&DeviceReceipt>) -> Result<Option<Outcome>> {
    receipt
        .filter(|receipt| !receipt.outcome.is_empty())
        .map(|receipt| serde_json::from_slice(&receipt.outcome))
        .transpose()
        .context("Invalid Robot Control outcome in device receipt")
}

#[cfg(test)]
mod tests {
    use super::*;

    fn project(action: DeviceAction) -> Result<(Value, bool)> {
        super::project(action, |_| None)
    }

    fn closure(generation: u64, handed_back: bool, evidence: &str) -> DeviceReceipt {
        closure_with_reset(generation, handed_back, false, evidence)
    }

    fn closure_with_reset(
        generation: u64,
        handed_back: bool,
        world_reset_verified: bool,
        evidence: &str,
    ) -> DeviceReceipt {
        DeviceReceipt {
            outcome: serde_json::to_vec(&Outcome::Closed {
                grant: 8,
                device_generation: Some(generation),
                handed_back,
                world_reset_verified,
                evidence: evidence.into(),
            })
            .unwrap(),
            reason: String::new(),
        }
    }

    #[test]
    fn adoption_requires_the_transferred_grant_and_the_original_motion_receipt() {
        use onboard_robot_control_sdk::{BootTime, DeviceTransaction, ManualMotionAdoption};
        use onboard_skill_execution_sdk::execution::LocomotionOrigin;

        let receipt = |outcome: Outcome| {
            Some(DeviceReceipt {
                outcome: serde_json::to_vec(&outcome).unwrap(),
                reason: String::new(),
            })
        };
        let owner = |id| DeviceAction {
            execution_id: id,
            revision: 1,
            run_binding: "world-a".into(),
            locomotion_origin: Some(LocomotionOrigin {
                execution_id: id,
                revision: 1,
            }),
            ..Default::default()
        };
        let mut old = owner(4);
        let mut next = owner(5);
        old.acquisition = receipt(Outcome::ManualLocomotionTransferred {
            grant: 7,
            device_generation: u64::MAX - 1,
            successor_grant: 8,
            successor_generation: u64::MAX,
        });
        let (history, settled) = project(old.clone()).unwrap();
        assert!(settled);
        assert_eq!(history["status"], "Control transferred");
        assert_eq!(
            history["transfer"]["successor_generation"],
            u64::MAX.to_string()
        );
        assert_eq!(history["release_recorded"], false);
        assert!(history["cancel"].is_null());
        let at = BootTime {
            boot: "boot".into(),
            ns: 10,
        };
        let adoption = ManualMotionAdoption {
            number: 2,
            transaction: DeviceTransaction {
                generation: u64::MAX,
                request: 300,
            },
            adopted_at: at.clone(),
            commanded_velocity: None,
        };
        next.acquisition = receipt(Outcome::ManualLocomotionGranted {
            grant: 8,
            device_generation: u64::MAX,
            binding: "world-a".into(),
            resources: Vec::new(),
            mode: "next-skill".into(),
        });
        next.locomotion_status = receipt(Outcome::ManualLocomotionStatus(Box::new(
            ManualLocomotionStatus {
                grant: 8,
                device_generation: u64::MAX,
                mode: "next-skill".into(),
                phase: ManualLocomotionPhase::Transitioning,
                powered_handoff_ready: None,
                last_adoption: Some(adoption.clone()),
                observed_at: at.clone(),
                authorized_until: at,
            },
        )));
        assert!(!matched_adoption(&old, &next, "next-skill").unwrap());
        next.submission = receipt(Outcome::ManualMotionAdopted(adoption.clone()));
        assert!(matched_adoption(&old, &next, "next-skill").unwrap());
        assert!(!matched_adoption(&old, &next, "other-skill").unwrap());
        let mut different_world = old.clone();
        different_world.run_binding = "world-b".into();
        assert!(!matched_adoption(&different_world, &next, "next-skill").unwrap());
        let mut other_submit = next.clone();
        other_submit.submission = receipt(Outcome::ManualMotionAdopted(ManualMotionAdoption {
            number: 3,
            ..adoption
        }));
        assert!(!matched_adoption(&old, &other_submit, "next-skill").unwrap());
        old.acquisition = receipt(Outcome::ManualLocomotionTransferred {
            grant: 7,
            device_generation: u64::MAX - 2,
            successor_grant: 8,
            successor_generation: u64::MAX - 1,
        });
        assert!(!matched_adoption(&old, &next, "next-skill").unwrap());
    }

    #[test]
    fn recovery_settles_only_the_failed_grant_and_generation() {
        let mut action = DeviceAction {
            execution_id: 7,
            release: Some(closure(17, false, "Original release unconfirmed")),
            ..DeviceAction::default()
        };
        let (unconfirmed, settled) = project(action.clone()).unwrap();
        assert!(!settled);
        assert!(unconfirmed["handback_recovery_status"].is_null());
        for (generation, expected) in [(18, false), (17, true)] {
            let receipt = closure(generation, true, "Recovery readback");
            action.recovery_release = Some(DeviceSubmission {
                operation: 2,
                receipt: Some(receipt),
            });
            let (result, settled) = project(action.clone()).unwrap();
            assert_eq!(settled, expected);
            assert_eq!(result["status"], "Handback unconfirmed");
            assert_eq!(result["recovery"]["number"], "2");
            assert_eq!(
                result["recovery"]["handed_back"].as_bool(),
                expected.then_some(true)
            );
        }
    }

    #[test]
    fn recovery_status_reports_skill_eligibility_separately_from_handback() {
        for (status, expected) in [
            (
                HandbackRecoveryStatus::WaitingForSettlement,
                "waiting_for_settlement",
            ),
            (
                HandbackRecoveryStatus::WaitingForControl,
                "waiting_for_control",
            ),
            (HandbackRecoveryStatus::Ready, "ready"),
            (HandbackRecoveryStatus::Unavailable, "unavailable"),
        ] {
            let (result, settled) = project(DeviceAction {
                execution_id: u64::MAX,
                release: Some(closure(17, false, "Original release unconfirmed")),
                handback_recovery_status: Some(status as i32),
                ..DeviceAction::default()
            })
            .unwrap();
            assert_eq!(result["handback_recovery_status"], expected);
            if status == HandbackRecoveryStatus::Ready {
                assert_eq!(result["recover_execution"], u64::MAX.to_string());
            } else {
                assert!(result["recover_execution"].is_null());
            }
            assert_eq!(result["status"], "Handback unconfirmed");
            assert!(!settled);
        }
    }

    #[test]
    fn denied_enable_and_confirmed_release_are_both_reported() {
        let reason = "Joint exceeds stopped velocity";
        let (result, settled) = project(DeviceAction {
            preparation: Some(DeviceSubmission {
                operation: 1,
                receipt: Some(DeviceReceipt {
                    outcome: serde_json::to_vec(&Outcome::Denied(reason.into())).unwrap(),
                    ..DeviceReceipt::default()
                }),
            }),
            release: Some(closure(17, true, "Device stopped")),
            ..DeviceAction::default()
        })
        .unwrap();
        assert!(settled);
        assert_eq!(result["preparation_denied"], reason);
        assert_eq!(result["status"], "Handback confirmed");
    }

    #[test]
    fn acquisition_closure_reports_handback_without_a_release() {
        for (handed_back, status) in [
            (true, "Handback confirmed"),
            (false, "Awaiting handback confirmation"),
        ] {
            let (result, settled) = project(DeviceAction {
                acquisition: Some(closure(17, handed_back, "Acquire readback")),
                ..DeviceAction::default()
            })
            .unwrap();
            assert_eq!(settled, handed_back);
            assert_eq!(result["status"], status);
            assert_eq!(result["release_recorded"], false);
            assert_eq!(result["acquisition"]["handed_back"], handed_back);
            assert!(result["cancel"].is_null());
        }
    }

    #[test]
    fn later_acquisition_closure_keeps_the_original_release_result() {
        let (result, settled) = project(DeviceAction {
            release: Some(closure(17, false, "Release feedback did not qualify")),
            acquisition: Some(closure(17, true, "Acquire reports closure")),
            ..DeviceAction::default()
        })
        .unwrap();
        assert_eq!(result["status"], "Handback unconfirmed");
        assert_eq!(result["evidence"], "Release feedback did not qualify");
        assert_eq!(result["acquisition"]["handed_back"], true);
        assert!(settled);
    }

    #[test]
    fn only_an_original_confirmed_simulation_cancel_proves_return_to_initial_pose() {
        for (generation, operation, handed_back, world_reset_verified, expected) in [
            (17, 4, true, true, true),
            (18, 4, true, true, false),
            (17, 4, false, true, false),
            (17, 0, true, true, false),
            (17, 4, true, false, false),
        ] {
            let receipt = DeviceSubmission {
                operation,
                receipt: Some(closure_with_reset(
                    generation,
                    handed_back,
                    world_reset_verified,
                    "provider receipt",
                )),
            };
            let (value, _) = project_cancel_receipt(&receipt, Some((8, 17)), false).unwrap();
            assert_eq!(
                value["returned_to_initial_pose"].as_bool(),
                expected.then_some(true)
            );
        }
    }

    #[test]
    fn cancellation_confirms_only_the_original_grant_generation() {
        for (generation, status, settled) in [(17, "confirmed", true), (18, "pending", false)] {
            let (result, actual) = project(DeviceAction {
                execution_id: 7,
                revision: 2,
                locomotion_origin: Some(onboard_skill_execution_sdk::execution::LocomotionOrigin {
                    execution_id: 7,
                    revision: 2,
                }),
                release: Some(closure(17, false, "Original release unconfirmed")),
                acquisition: Some(closure(17, false, "Awaiting closure")),
                cancel_release: Some(DeviceSubmission {
                    operation: u64::MAX,
                    receipt: Some(closure(generation, true, "Cancel release readback")),
                }),
                ..DeviceAction::default()
            })
            .unwrap();
            assert_eq!(actual, settled);
            assert_eq!(result["status"], "Handback unconfirmed");
            assert_eq!(result["cancel"]["number"], u64::MAX.to_string());
            assert_eq!(result["cancel"]["state"], status);
            assert!(result["recovery"].is_null());
        }
    }

    #[test]
    fn cancellation_retry_retains_the_original_receipts_and_checks_the_owner() {
        use onboard_skill_execution_sdk::execution::LocomotionOrigin;

        let mut action = DeviceAction {
            execution_id: 7,
            revision: 2,
            locomotion_origin: Some(LocomotionOrigin {
                execution_id: 7,
                revision: 2,
            }),
            acquisition: Some(closure(17, false, "Original acquisition")),
            release: Some(closure(17, false, "Original release")),
            cancel_release: Some(DeviceSubmission {
                operation: 4,
                receipt: Some(closure(17, false, "First cancellation")),
            }),
            ..DeviceAction::default()
        };
        for (generation, handed_back, state, settled) in [
            (17, true, "confirmed", true),
            (17, false, "unconfirmed", false),
            (18, true, "pending", false),
        ] {
            action.cancel_recovery_release = Some(DeviceSubmission {
                operation: u64::MAX,
                receipt: Some(closure(generation, handed_back, "Cancellation retry")),
            });
            let (result, actual) = project(action.clone()).unwrap();
            assert_eq!(actual, settled);
            assert_eq!(result["status"], "Handback unconfirmed");
            assert_eq!(result["cancel"]["number"], "4");
            assert_eq!(result["cancel"]["state"], "unconfirmed");
            assert_eq!(result["cancel_retry"]["number"], u64::MAX.to_string());
            assert_eq!(result["cancel_retry"]["state"], state);
        }

        action.cancel_recovery_release.as_mut().unwrap().receipt =
            Some(closure(17, true, "Wrong owner revision"));
        action.locomotion_origin.as_mut().unwrap().revision = 3;
        let (wrong_owner, settled) = project(action.clone()).unwrap();
        assert_eq!(wrong_owner["cancel_retry"]["state"], "pending");
        assert!(!settled);

        action.locomotion_origin.as_mut().unwrap().revision = 2;
        action.cancel_recovery_release.as_mut().unwrap().receipt = None;
        action.recovery_release = Some(DeviceSubmission {
            operation: 3,
            receipt: Some(closure(17, true, "Ordinary recovery")),
        });
        let (ordinary_recovery, settled) = project(action).unwrap();
        assert!(settled);
        assert_eq!(ordinary_recovery["recovery"]["handed_back"], true);
        assert_eq!(ordinary_recovery["cancel"]["state"], "unconfirmed");
        assert_eq!(ordinary_recovery["cancel_retry"]["state"], "pending");
    }

    #[test]
    fn repeated_cancel_recovery_requires_a_current_failed_number() {
        use onboard_skill_execution_sdk::execution::LocomotionOrigin;

        let attempt = |operation, generation, handed_back| DeviceSubmission {
            operation,
            receipt: Some(closure(generation, handed_back, "Cancellation readback")),
        };
        let mut action = DeviceAction {
            execution_id: 7,
            revision: 2,
            locomotion_origin: Some(LocomotionOrigin {
                execution_id: 7,
                revision: 2,
            }),
            acquisition: Some(closure(17, false, "Original acquisition")),
            release: Some(closure(17, false, "Ordinary release is unconfirmed")),
            cancel_release: Some(attempt(4, 17, false)),
            cancel_recovery_release: Some(attempt(5, 17, false)),
            handback_recovery_status: Some(HandbackRecoveryStatus::Ready as i32),
            ..DeviceAction::default()
        };
        let (unconfirmed, settled) = project(action.clone()).unwrap();
        assert!(!settled);
        assert_eq!(unconfirmed["after_cancel_release"], "5");
        assert_eq!(unconfirmed["recover_execution"], "7");

        for receipt in [None, Some(closure(18, false, "Previous generation"))] {
            action.cancel_recovery_release = Some(DeviceSubmission {
                operation: 6,
                receipt,
            });
            let (unresolved, settled) = project(action.clone()).unwrap();
            assert!(!settled);
            assert!(unresolved["after_cancel_release"].is_null());
            assert!(unresolved["recover_execution"].is_null());
            assert_eq!(unresolved["cancel"]["state"], "unconfirmed");
            assert_eq!(unresolved["cancel_retry"]["state"], "pending");
        }

        action.cancel_recovery_release = Some(attempt(6, 17, false));
        assert_eq!(
            project(action.clone()).unwrap().0["after_cancel_release"],
            "6"
        );
        action.cancel_recovery_release = Some(attempt(7, 17, true));
        let (confirmed, settled) = project(action).unwrap();
        assert!(settled);
        assert!(confirmed["after_cancel_release"].is_null());
        assert_eq!(confirmed["cancel"]["number"], "4");
        assert_eq!(confirmed["cancel_retry"]["number"], "7");
        assert_eq!(confirmed["cancel_retry"]["state"], "confirmed");
    }

    #[test]
    fn pending_cancel_retry_reuses_only_the_verified_failed_predecessor() {
        use onboard_skill_execution_sdk::execution::LocomotionOrigin;

        let retry = |operation, outcome, reason: &str| DeviceSubmission {
            operation,
            receipt: Some(DeviceReceipt {
                outcome,
                reason: reason.into(),
            }),
        };
        let failure = |operation, generation| DeviceSubmission {
            operation,
            receipt: Some(closure(generation, false, "Verified failure")),
        };
        let mut action = DeviceAction {
            execution_id: 7,
            revision: 2,
            locomotion_origin: Some(LocomotionOrigin {
                execution_id: 7,
                revision: 2,
            }),
            acquisition: Some(closure(17, false, "Original acquisition")),
            cancel_release: Some(failure(4, 17)),
            cancel_recovery_release: Some(retry(
                5,
                vec![],
                "The provider disposition is unconfirmed",
            )),
            handback_recovery_status: Some(HandbackRecoveryStatus::Ready as i32),
            ..DeviceAction::default()
        };
        let (first, settled) = super::project(action.clone(), |_| {
            panic!("First failure is in the snapshot")
        })
        .unwrap();
        assert!(!settled);
        assert_eq!(first["cancel_retry"]["number"], "5");
        assert_eq!(first["cancel_retry"]["state"], "pending");
        assert_eq!(first["after_cancel_release"], "4");
        assert_eq!(first["recover_execution"], "7");

        action.cancel_recovery_release =
            Some(retry(6, serde_json::to_vec(&Outcome::Pending).unwrap(), ""));
        for (recorded, predecessor) in [
            (None, None),
            (Some(failure(4, 17)), None),
            (Some(failure(5, 18)), None),
            (Some(failure(5, 17)), Some("5")),
        ] {
            let (readback, settled) = super::project(action.clone(), |number| {
                assert_eq!(number, 5);
                recorded
            })
            .unwrap();
            assert!(!settled);
            assert_eq!(readback["after_cancel_release"].as_str(), predecessor);
            assert_eq!(
                readback["recover_execution"].as_str(),
                predecessor.map(|_| "7")
            );
        }

        action.handback_recovery_status = Some(HandbackRecoveryStatus::WaitingForControl as i32);
        let (waiting, _) = super::project(action, |_| {
            panic!("No recovery before current Control is ready")
        })
        .unwrap();
        assert!(waiting["after_cancel_release"].is_null());
    }

    #[test]
    fn denied_reset_preserves_the_grant_handback_and_its_recovery_path() {
        use onboard_skill_execution_sdk::execution::LocomotionOrigin;

        let mut action = DeviceAction {
            execution_id: 7,
            revision: 2,
            locomotion_origin: Some(LocomotionOrigin {
                execution_id: 7,
                revision: 2,
            }),
            acquisition: Some(closure(17, false, "Waiting for standstill")),
            cancel_release: Some(DeviceSubmission {
                operation: 4,
                receipt: Some(DeviceReceipt {
                    outcome: serde_json::to_vec(&Outcome::Denied("Authorization expired".into()))
                        .unwrap(),
                    reason: String::new(),
                }),
            }),
            handback_recovery_status: Some(HandbackRecoveryStatus::Ready as i32),
            ..Default::default()
        };
        let (waiting, settled) = project(action.clone()).unwrap();
        assert!(!settled);
        assert_eq!(waiting["cancel"]["denied"], true);
        assert_eq!(waiting["recover_after_denied_cancel"], true);
        assert_eq!(waiting["recover_execution"], "7");
        assert!(waiting["after_cancel_release"].is_null());
        for (generation, expected) in [(18, false), (17, true)] {
            let mut recovered = action.clone();
            recovered.recovery_release = Some(DeviceSubmission {
                operation: 3,
                receipt: Some(closure(generation, true, "Ordinary release confirmed")),
            });
            let (result, settled) = project(recovered).unwrap();
            assert_eq!(settled, expected);
            assert_eq!(
                result["recovery"]["handed_back"].as_bool(),
                expected.then_some(true)
            );
            assert_eq!(result["cancel"], waiting["cancel"]);
        }
        for (grant, generation) in [(9, Some(17)), (8, Some(18)), (8, None)] {
            for handed_back in [true, false] {
                let receipt = DeviceReceipt {
                    outcome: serde_json::to_vec(&Outcome::Closed {
                        grant,
                        device_generation: generation,
                        handed_back,
                        world_reset_verified: false,
                        evidence: "Another release".into(),
                    })
                    .unwrap(),
                    ..Default::default()
                };
                let mut other = action.clone();
                other.release = Some(receipt);
                other.recovery_release = Some(DeviceSubmission {
                    operation: 3,
                    receipt: Some(DeviceReceipt {
                        outcome: serde_json::to_vec(&Outcome::Closed {
                            grant,
                            device_generation: generation,
                            handed_back: true,
                            world_reset_verified: false,
                            evidence: "Another recovery".into(),
                        })
                        .unwrap(),
                        ..Default::default()
                    }),
                });
                let (result, settled) = project(other).unwrap();
                assert!(!settled);
                assert_ne!(result["status"], "Handback confirmed");
                assert!(result["recovery"]["handed_back"].is_null());
                assert!(result["recover_execution"].is_null());
            }
        }
        action.acquisition = Some(closure(17, true, "Standstill confirmed"));
        let (returned, settled) = project(action).unwrap();
        assert!(settled);
        assert_eq!(returned["acquisition"]["handed_back"], true);
        assert_eq!(returned["cancel"], waiting["cancel"]);
        assert!(returned["cancel"]["returned_to_initial_pose"].is_null());
        assert_eq!(returned["recover_after_denied_cancel"], false);
    }

    #[test]
    fn pending_cancellation_requires_a_bound_live_dispatch_or_control_receipt() {
        let mut submission = DeviceSubmission {
            operation: 4,
            receipt: None,
        };
        let project = |submission: &DeviceSubmission, grant, dispatched| {
            project_cancel_receipt(submission, grant, dispatched)
                .unwrap()
                .0
        };
        assert!(
            project(&submission, Some((1, 17)), false)
                .get("accepted")
                .is_none()
        );
        submission.receipt = Some(DeviceReceipt {
            outcome: vec![],
            reason: "Unconfirmed".into(),
        });
        assert!(
            project(&submission, Some((1, 17)), false)
                .get("accepted")
                .is_none()
        );
        assert!(project(&submission, None, true).get("accepted").is_none());
        assert_eq!(project(&submission, Some((1, 17)), true)["accepted"], true);
        submission.receipt.as_mut().unwrap().outcome =
            serde_json::to_vec(&Outcome::Pending).unwrap();
        assert!(project(&submission, None, false).get("accepted").is_none());
        assert_eq!(project(&submission, Some((1, 17)), false)["accepted"], true);
        assert_eq!(
            project(&submission, Some((1, 17)), false)["state"],
            "pending"
        );
        submission.receipt = Some(closure(18, true, "Another generation"));
        assert!(
            project(&submission, Some((1, 17)), true)
                .get("accepted")
                .is_none()
        );
        assert_eq!(
            project(&submission, Some((1, 17)), true)["state"],
            "pending"
        );
    }

    #[test]
    fn successful_cancel_distinguishes_no_acquisition_from_unknown_outcome() {
        use onboard_skill_execution_sdk::execution::LocomotionOrigin;

        let mut action = DeviceAction {
            execution_id: 7,
            revision: 1,
            locomotion_origin: Some(LocomotionOrigin {
                execution_id: 7,
                revision: 1,
            }),
            ..DeviceAction::default()
        };
        assert_eq!(
            project_cancel_reply(&action, 7).unwrap()["state"],
            "no_device"
        );
        action.operation = 2;
        assert_eq!(
            project_cancel_reply(&action, 7).unwrap()["state"],
            "pending"
        );
        action.acquisition = Some(DeviceReceipt {
            outcome: serde_json::to_vec(&Outcome::Denied("Acquire refused".into())).unwrap(),
            reason: String::new(),
        });
        let cancelled = project_cancel_reply(&action, 7).unwrap();
        assert_eq!(cancelled["state"], "no_device");
        assert!(cancelled.get("number").is_none());
        action.locomotion_origin.as_mut().unwrap().revision = 2;
        assert!(project_cancel_reply(&action, 7).is_err());
    }
}
