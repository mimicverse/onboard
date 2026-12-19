// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Layer 0 safety primitives: authority fencing and isolated direct E-Stop.

pub mod authority;
mod authority_state;
mod authority_types;
pub mod estop;
mod estop_worker;
pub mod stop_outcome;
