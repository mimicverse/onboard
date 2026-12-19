// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Layer 1 external protocol ports (`Core`, `Media`, and canonical robot topology).

pub mod core;
pub mod media;
mod media_wire;
pub mod topology;

pub use core::{CoreCallError, CorePort};
pub use media::{
    CapturedAudioChunk, ConfirmedMediaPolicy, FlushPlaybackOutcome, MediaPort, MediaPortError,
    MediaSessionId, MediaSessionPolicyState, MediaSnapshotFrame,
};
pub use topology::{GimbalAxisSpec, JointLimit, RobotTopology};
