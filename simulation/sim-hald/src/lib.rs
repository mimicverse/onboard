// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Unified pure-Rust MuJoCo simulation HAL daemon library (`hal_rt` + `sim-world.sock` + in-process `WorldEngine`).

#![forbid(unsafe_code)]

pub mod hal_rt_plant;
pub mod hal_rt_server;
pub mod hal_rt_types;
pub mod peer_server;
pub mod sim_world;
pub mod sim_world_state;
pub mod worker_loop;

use std::{
    sync::{Mutex, MutexGuard, RwLock, RwLockReadGuard, RwLockWriteGuard},
    time::Duration,
};

/// Minimum valid control period in nanoseconds (1 kHz cap).
pub const MIN_CONTROL_PERIOD_NS: u64 = 1_000_000;

/// Single-source simulation operation timeout budgets (`inner` engine budget + explicit outer margin).
pub const ENGINE_CONTROL_TIMEOUT: Duration = Duration::from_secs(5);
pub const ENGINE_MULTI_ROBOT_TIMEOUT: Duration = Duration::from_secs(15);
pub const CHANNEL_OUTER_MARGIN: Duration = Duration::from_millis(500);
pub const CHANNEL_CONTROL_TIMEOUT: Duration = Duration::from_millis(5_500);
pub const CHANNEL_MULTI_ROBOT_TIMEOUT: Duration = Duration::from_millis(16_000);

/// Acquires a mutex guard, recovering the inner state if a previous holder panicked.
pub fn lock_unpoisoned<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex.lock().unwrap_or_else(|e| e.into_inner())
}

/// Acquires a read lock guard, recovering the inner state if a previous holder panicked.
pub fn read_unpoisoned<T>(lock: &RwLock<T>) -> RwLockReadGuard<'_, T> {
    lock.read().unwrap_or_else(|e| e.into_inner())
}

/// Acquires a write lock guard, recovering the inner state if a previous holder panicked.
pub fn write_unpoisoned<T>(lock: &RwLock<T>) -> RwLockWriteGuard<'_, T> {
    lock.write().unwrap_or_else(|e| e.into_inner())
}
