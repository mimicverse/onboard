// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Layer 3.5 Onboard Embodied Agent session hub, dynamic URDF/tactile capability projection,
//! and standard `HTTP/1.1 + SSE over UDS` server (`/run/onboard-app/agent.sock`).
//! Strictly acyclic (`hub -> {common, capabilities, stop} -> actions -> server`, never imports
//! `voice`, `bootstrap`, or `ingress`).

mod actions;
pub mod capabilities;
pub mod common;
pub mod hub;
pub mod server;
mod stop;

pub use crate::safety::authority::{AuthorityGate, ControlOwner, MotionDomain, StopScope};
pub use capabilities::{build_capabilities_payload, capability_revision};
pub use common::build_live_state_json;
pub use hub::{AgentReplyEvent, AgentServerDeps, AgentSessionHub, IdempotencyReservation};
pub use server::spawn_agent_uds_server;
