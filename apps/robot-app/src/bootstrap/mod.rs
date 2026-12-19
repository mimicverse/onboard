// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Layer 4 application composition root (`bootstrap`): CLI config parsing and cohesive `AppContext`.

pub mod args;
pub mod context;

pub use args::AppArgs;
pub use context::{AppContext, AppContextConfig};
