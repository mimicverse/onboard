// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Layer 3 media stream orchestration (`MediaService`, `MediaStreamToggles`).

pub mod robot_preview;
pub mod service;
pub mod types;
pub mod urdf;

pub use robot_preview::{CameraMountSpec, RobotPreview, RobotPreviewAssetKind};
pub use service::MediaService;
pub use types::{
    AiVisionJpegError, DEFAULT_AI_VISION_MAX_AGE_NS, FrameFreshnessError,
    MediaCapabilitiesSnapshot, MediaPolicyStatus, MediaStreamPatch, MediaStreamToggles,
    MediaStreamUpdateResult, SnapshotFetchError, check_frame_freshness,
};
pub use urdf::{
    CameraMountExtrinsics, ParsedUrdfSummary, UrdfJointKinematics, parse_urdf_kinematics,
};
