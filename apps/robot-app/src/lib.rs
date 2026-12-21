// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Thin `robot-app` (`v0.6.0`) library organized into strict acyclic domain layers:
//! - Layer 0: `safety`, `recording`, `simulation`
//! - Layer 1: `ports`
//! - Layer 2: `http_common`, `motion`
//! - Layer 3: `media`, `tasks`
//! - Layer 3.5: `agent`, `voice`
//! - Layer 4: `bootstrap`
//! - Layer 5: `ingress`

use std::sync::{Mutex, MutexGuard};

pub mod agent;
pub mod bootstrap;
pub mod http_common;
pub mod ingress;
pub mod media;
pub mod motion;
pub mod ports;
pub mod recording;
pub mod safety;
pub mod simulation;
pub mod tasks;
pub mod voice;

/// Acquires a [`Mutex`], recovering the inner guard if a previous holder panicked.
pub(crate) fn lock_unpoisoned<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex.lock().unwrap_or_else(|e| e.into_inner())
}
