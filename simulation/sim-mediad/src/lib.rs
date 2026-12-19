// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Unified MuJoCo simulation Media daemon library (`hal_media` state machine, peer server, and pure-Rust EGL worker).

#![forbid(unsafe_code)]

pub mod egl_worker;
pub mod jpeg_encoder;
pub mod server;
pub mod state;
