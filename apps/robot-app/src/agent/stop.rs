// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Agent action outcomes and thin stop-domain adapter delegating directly to unified
//! [`crate::tasks::TaskExecutor::execute_stop_scope`] and
//! [`crate::tasks::TaskExecutor::execute_gimbal_stop_transaction`].

use http::StatusCode;
use serde_json::{Value, json};

use crate::{
    safety::{authority::StopScope, stop_outcome::StopOutcomeKind},
    tasks::DomainStopTransaction,
};

use super::hub::AgentServerDeps;

pub(super) struct ActionOutcome {
    pub(super) http_status: StatusCode,
    pub(super) status: &'static str,
    pub(super) code: Option<String>,
    pub(super) error: Option<String>,
    pub(super) generation: Option<u64>,
    pub(super) details: Value,
}

impl ActionOutcome {
    pub(super) fn admitted(generation: Option<u64>) -> Self {
        Self {
            http_status: StatusCode::OK,
            status: "admitted",
            code: None,
            error: None,
            generation,
            details: Value::Null,
        }
    }

    pub(super) fn completed(generation: Option<u64>) -> Self {
        Self {
            http_status: StatusCode::OK,
            status: "completed",
            code: None,
            error: None,
            generation,
            details: Value::Null,
        }
    }

    pub(super) fn rejected(
        http_status: StatusCode,
        code: impl Into<String>,
        err: impl Into<String>,
    ) -> Self {
        Self {
            http_status,
            status: "rejected",
            code: Some(code.into()),
            error: Some(err.into()),
            generation: None,
            details: Value::Null,
        }
    }

    pub(super) fn unknown(code: impl Into<String>, err: impl Into<String>) -> Self {
        Self {
            http_status: StatusCode::GATEWAY_TIMEOUT,
            status: "unknown",
            code: Some(code.into()),
            error: Some(err.into()),
            generation: None,
            details: Value::Null,
        }
    }
}

fn tx_to_json(tx: &DomainStopTransaction) -> Value {
    match tx.outcome.kind {
        StopOutcomeKind::ConfirmedIdle => json!({ "status": "idle", "stopped": true }),
        StopOutcomeKind::ConfirmedStopped => {
            json!({
                "status": "stopped",
                "stopped": true,
                "generation": tx.outcome.generation,
            })
        }
        StopOutcomeKind::AdmittedStopping => {
            json!({
                "status": "stopping",
                "stopped": false,
                "generation": tx.outcome.generation,
            })
        }
        StopOutcomeKind::Rejected => {
            json!({
                "status": "rejected",
                "stopped": false,
                "code": tx.code,
                "error": tx.error,
            })
        }
        StopOutcomeKind::Unknown | StopOutcomeKind::Error => {
            json!({
                "status": "unknown",
                "stopped": false,
                "code": tx.code,
                "error": tx.error,
            })
        }
    }
}

/// Executes `gimbal_control(cmd = "stop")` strictly via transactional `safety_core` stop
/// with versioned unknown-freeze clearing.
pub(super) fn run_agent_gimbal_stop(ctx: &AgentServerDeps) -> ActionOutcome {
    let tx = ctx.tasks.execute_gimbal_stop_transaction(None, false);
    match tx.outcome.kind {
        StopOutcomeKind::ConfirmedIdle | StopOutcomeKind::ConfirmedStopped => {
            ActionOutcome::completed(tx.outcome.generation)
        }
        StopOutcomeKind::AdmittedStopping => ActionOutcome::admitted(tx.outcome.generation),
        StopOutcomeKind::Unknown | StopOutcomeKind::Error => ActionOutcome::unknown(
            tx.code.unwrap_or_else(|| "core_indeterminate".into()),
            tx.error
                .unwrap_or_else(|| "gimbal stop outcome indeterminate".into()),
        ),
        StopOutcomeKind::Rejected => ActionOutcome::rejected(
            tx.http_status,
            tx.code.unwrap_or_else(|| "gimbal_stop_rejected".into()),
            tx.error.unwrap_or_else(|| "gimbal stop rejected".into()),
        ),
    }
}

/// Independently stops body and/or gimbal domains via shared
/// [`crate::tasks::TaskExecutor::execute_stop_scope`].
pub(super) fn run_agent_stop_motion(
    ctx: &AgentServerDeps,
    args: &Value,
    scope: StopScope,
    expected_authority_epoch: u64,
) -> ActionOutcome {
    let expected_gen = args.get("expected_generation").and_then(Value::as_u64);
    let res =
        ctx.tasks
            .execute_stop_scope(scope, expected_gen, Some(expected_authority_epoch), true);

    let details = json!({
        "body": res.body.as_ref().map(tx_to_json),
        "gimbal": res.gimbal.as_ref().map(tx_to_json),
    });
    let final_gen = res.primary_generation();
    if res.all_admitted() {
        let mut out = if res.all_confirmed_stopped() {
            ActionOutcome::completed(final_gen)
        } else {
            ActionOutcome::admitted(final_gen)
        };
        out.details = details;
        return out;
    }

    for r in [res.body.as_ref(), res.gimbal.as_ref()]
        .into_iter()
        .flatten()
    {
        if r.outcome.is_unknown() {
            let mut out = ActionOutcome::unknown(
                r.code
                    .clone()
                    .unwrap_or_else(|| "command_indeterminate".into()),
                r.error
                    .clone()
                    .unwrap_or_else(|| "stop outcome indeterminate".into()),
            );
            out.details = details;
            return out;
        }
    }
    for r in [res.body.as_ref(), res.gimbal.as_ref()]
        .into_iter()
        .flatten()
    {
        if r.outcome.kind == StopOutcomeKind::Rejected {
            let mut out = ActionOutcome::rejected(
                r.http_status,
                r.code.clone().unwrap_or_else(|| "stop_rejected".into()),
                r.error.clone().unwrap_or_else(|| "stop rejected".into()),
            );
            out.details = details;
            return out;
        }
    }
    ActionOutcome::completed(final_gen)
}
