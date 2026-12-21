// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Layer 0 in-process non-blocking pure `v0.6.0` MCAP recorder and playback preflight.

pub mod engine;
pub mod preflight;
pub mod types;
mod writer;

pub use engine::{
    ActiveMcapSession, ActiveRecorderSnapshot, CloseEvidence, DecodedMediaRecord,
    MAX_MEDIA_BUFFER_BYTES, MCAP_SCHEMA_VERSION_V060, MediaSampleRecord, PROVENANCE_METADATA_NAME,
    ParsedProvenanceDigests, RECORDER_CHANNELS, RecorderHandle, RecorderSlot, RecorderStartGuard,
    RecorderStopGuard, RecorderTrackSpec, RecordingProvenance, RecordingSummary,
    TRACK_BODY_TELEMETRY, TRACK_CAMERA_VIDEO, TelemetrySampleRecord, decode_media_record_payload,
    encode_media_record_payload, format_recorder_track_detail, is_sample_torque_off,
    validate_provenance_fields,
};
pub use preflight::{
    MAX_PLAYBACK_JOINT_VELOCITY_RAD_S, MAX_PLAYBACK_SAMPLE_GAP_NS, ValidatedArchive,
    inspect_and_validate_v060_mcap, inspect_and_validate_v060_mcap_with_limits,
};
