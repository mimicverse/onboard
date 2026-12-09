// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use anyhow::{Context, Result};
use onboard_task_api::{
    choice::{ChoiceAuthority, ChoiceEvent},
    client::{Client, ClientError},
    identity::{Binding, RequestId, TypeRef},
    task::{AmendmentReceipt, TaskAdmission, TaskQuery, TaskReceipt, TaskRecord, TaskState},
    value::{EvidenceRef, Observation, Scalar},
    wire::{FailureCode, PROTOCOL_VERSION, QUERY_ENVELOPE_VERSION},
};
use prost::Message;
use serde_json::{Value, json};

pub use onboard_task_api::wire::MAX_FRAME_BYTES as ORIGINAL_ID_LIMIT;

pub enum Lookup {
    Admission(u64),
    Task(u64),
    Submission(RequestId),
    Amendment(RequestId),
}

pub enum LookupResult {
    Returned(Value),
    Rejected(Value),
}

pub fn lookup(client: &Client, request: Lookup) -> Result<LookupResult> {
    project_response(match request {
        Lookup::Admission(deadline) => client.preflight(deadline).map(project_admission),
        Lookup::Task(id) => client.query_task(TaskQuery::TaskId(id)).map(project_record),
        Lookup::Submission(id) => client
            .query_task(TaskQuery::Submission(id))
            .map(project_record),
        Lookup::Amendment(id) => client.query_task_operation(id).map(project_amendment),
    })
}

pub fn project_response(response: Result<Result<Value>, ClientError>) -> Result<LookupResult> {
    match response {
        Ok(projection) => Ok(LookupResult::Returned(projection?)),
        Err(ClientError::Rejected(failure)) => Ok(LookupResult::Rejected(json!({
            "disposition": FailureCode::try_from(failure.code).ok().map(|code| format!("{code:?}")),
            "code": failure.code,
            "detail": failure.detail,
        }))),
        Err(error) => Err(error.into()),
    }
}

pub fn decode_original(bytes: &[u8]) -> Result<RequestId, prost::DecodeError> {
    RequestId::decode(bytes)
}

fn project_admission(admission: TaskAdmission) -> Result<Value> {
    let window = admission
        .window
        .context("Task preflight reply has no admission window")?;
    Ok(json!({
        "protocol_version": PROTOCOL_VERSION,
        "query_envelope_version": QUERY_ENVELOPE_VERSION,
        "principal": admission.principal,
        "now_ms": admission.now_ms,
        "generation": window.generation,
        "clock_epoch": window.clock_epoch,
        "deadline_ms": window.deadline_ms,
        "query_until_ms": window.query_until_ms,
        "retention_policy": window.retention_policy,
    }))
}

pub fn project_record(record: TaskRecord) -> Result<Value> {
    let receipt = record
        .receipt
        .context("Task query reply has no task receipt")?;
    let mut projection = project_task_state(receipt, record.state);
    projection["executions"] = json!(record.executions);
    projection["next_step"] = json!(record.next_step);
    projection["reason"] = json!(record.reason);
    projection["choices"] = Value::Array(record.choices.into_iter().map(project_choice).collect());
    Ok(projection)
}

pub fn project_choice(event: ChoiceEvent) -> Value {
    let contract = event.contract.map(|contract| {
        json!({
            "authority": ChoiceAuthority::try_from(contract.authority).ok().map(|authority| format!("{authority:?}")),
            "authority_code": contract.authority,
            "prompt": contract.prompt,
            "options": contract.options.into_iter().map(|value| project_scalar(value.scalar)).collect::<Vec<_>>(),
            "minimum_decision_ms": contract.minimum_decision_ms,
        })
    });
    json!({
        "id": event.id,
        "execution_id": event.execution_id,
        "revision": event.revision,
        "deadline_ms": event.deadline_ms,
        "responder": event.responder,
        "contract": contract,
        "observation": event.observation.map(project_observation),
    })
}

pub fn project_observation(observation: Observation) -> Value {
    json!({
        "value": project_scalar(observation.value.and_then(|value| value.scalar)),
        "value_type": observation.value_type.as_ref().map(project_type),
        "reference": observation.reference.map(project_evidence),
    })
}

pub fn project_type(kind: &TypeRef) -> Value {
    json!({
        "name": kind.name,
        "version": kind.version,
        "unit": kind.unit,
        "reference_frame": kind.reference_frame,
        "encoding": kind.encoding,
    })
}

pub fn project_binding(binding: Binding) -> Value {
    json!({
        "id": binding.id,
        "generation": binding.generation,
        "role": binding.role,
        "object": binding.object,
        "evidence_source": binding.evidence_source,
        "scope_version": binding.scope_version,
    })
}

pub fn project_evidence(reference: EvidenceRef) -> Value {
    json!({
        "id": reference.id,
        "binding": reference.binding.map(project_binding),
        "sampled_at_ms": reference.sampled_at_ms,
        "valid_until_ms": reference.valid_until_ms,
        "clock_epoch": reference.clock_epoch,
    })
}

pub fn project_scalar(value: Option<Scalar>) -> Value {
    match value {
        Some(Scalar::Boolean(value)) => json!(value),
        Some(Scalar::SignedInteger(value)) => json!(value),
        Some(Scalar::WalkTarget(target)) => json!({
            "forward_mm_per_s": target.forward_mm_per_s,
            "lateral_mm_per_s": target.lateral_mm_per_s,
            "yaw_mrad_per_s": target.yaw_mrad_per_s,
        }),
        None => Value::Null,
    }
}

pub fn project_amendment(amendment: AmendmentReceipt) -> Result<Value> {
    let receipt = amendment
        .task
        .context("Amendment reply has no task receipt")?;
    Ok(project_task_state(receipt, amendment.state))
}

fn project_task_state(receipt: TaskReceipt, state: i32) -> Value {
    let mut projection = project_receipt(receipt);
    projection["state"] = json!(
        TaskState::try_from(state)
            .ok()
            .map(|state| format!("{state:?}"))
    );
    projection["state_code"] = json!(state);
    projection
}

pub fn project_receipt(receipt: TaskReceipt) -> Value {
    json!({
        "task_id": receipt.task_id,
        "revision": receipt.revision,
        "goal": receipt.goal,
        "method_version": receipt.method_version,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use onboard_task_api::value::WalkTarget;

    #[test]
    fn walk_target_readback_keeps_components_and_type() {
        let target = WalkTarget {
            forward_mm_per_s: -420,
            lateral_mm_per_s: 0,
            yaw_mrad_per_s: 901,
        };
        let observed = Observation {
            value: Some(onboard_task_api::value::Value {
                scalar: Some(Scalar::WalkTarget(target)),
            }),
            value_type: Some(WalkTarget::type_ref()),
            reference: None,
        };
        assert_eq!(
            project_observation(observed),
            json!({
                "value": {
                    "forward_mm_per_s": -420,
                    "lateral_mm_per_s": 0,
                    "yaw_mrad_per_s": 901,
                },
                "value_type": {
                    "name": "walk_target",
                    "version": "1",
                    "unit": "mm/s,mm/s,mrad/s",
                    "reference_frame": "body",
                    "encoding": 3,
                },
                "reference": null,
            }),
        );
    }
}
