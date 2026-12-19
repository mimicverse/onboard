// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Pure `v0.6.0` MCAP recorder schema constants, track SSOT registry, provenance validation,
//! and binary media framing.

use std::{
    collections::{BTreeMap, BTreeSet},
    path::PathBuf,
};

use anyhow::{Result, anyhow, bail, ensure};
use bytes::Bytes;
use onboard_hardware_sdk::{hex::parse_hex_32, release::has_core_release_binding};
use onboard_robot_control_sdk::{MAX_BODY_JOINTS, MAX_GIMBAL_AXES};
use serde::{Deserialize, Deserializer, Serialize, Serializer};

/// Strict 32-char lowercase hex serde codec for `u128` `boot_id` so JSON DTOs and MCAP payloads
/// NEVER emit bare `u128` integers (preventing `serde_json::json!` panics and JS precision loss).
pub(crate) mod serde_boot_id_hex {
    use super::*;

    pub fn serialize<S: Serializer>(val: &u128, s: S) -> std::result::Result<S::Ok, S::Error> {
        s.serialize_str(&format!("{val:032x}"))
    }

    pub fn deserialize<'de, D: Deserializer<'de>>(d: D) -> std::result::Result<u128, D::Error> {
        let raw = String::deserialize(d)?;
        let trimmed = raw.trim();
        if trimmed.len() != 32 || !trimmed.bytes().all(|b| b.is_ascii_hexdigit()) {
            return Err(serde::de::Error::custom(
                "boot_id must be a 32-character hex string",
            ));
        }
        u128::from_str_radix(trimmed, 16)
            .map_err(|_| serde::de::Error::custom("invalid hex boot_id"))
    }
}

/// Exact `v0.6.0` MCAP schema profile identifier. Non-`v0.6.0` bags are rejected fail-closed.
pub const MCAP_SCHEMA_VERSION_V060: &str = "onboard.mcap.v0.6.0";
pub const PROVENANCE_METADATA_NAME: &str = "onboard.v060.provenance";
pub const CLOSE_MARKER_METADATA_NAME: &str = "onboard.v060.close_marker";

/// Fixed binary header size prepended to every MCAP media frame payload:
/// `capture_gen (u64 LE) + source_seq (u64 LE) + codec (u16 LE) + width (u16 LE) + height (u16 LE) + reserved (u16 LE) + payload_len (u32 LE)`.
pub const MEDIA_RECORD_HEADER_BYTES: usize = 28;
pub const MEDIA_RECORD_FRAMING_V2: &str =
    "u64_capture_gen_u64_source_seq_u16_codec_u16_width_u16_height_v2";

/// Dedicated telemetry queue budget: 1024 frames = 20.48 s at 50 Hz.
pub const TELEMETRY_QUEUE_CAPACITY: usize = 1024;
/// Dedicated media queue frame budget + hard byte cap (isolated from telemetry).
pub const MEDIA_QUEUE_CAPACITY: usize = 64;
pub const MAX_MEDIA_BUFFER_BYTES: usize = 16 * 1024 * 1024;

pub const TOPIC_BODY_TELEMETRY: &str = "/onboard/v060/body_telemetry";
pub const TOPIC_MEDIA_FRAME: &str = "/onboard/v060/media_frame";

pub const TRACK_BODY_TELEMETRY: &str = "body_telemetry";
pub const TRACK_CAMERA_VIDEO: &str = "camera_video";

/// Authoritative MCAP track descriptor exposed to the UI with zero hardcode.
#[derive(Clone, Copy, Debug, Eq, PartialEq, Serialize)]
pub struct RecorderTrackSpec {
    pub id: &'static str,
    pub topic: &'static str,
    pub label: &'static str,
    pub required: bool,
    pub stream_toggle: Option<&'static str>,
}

/// Single Source of Truth for all channels written into `onboard.mcap.v0.6.0` archives.
pub const RECORDER_CHANNELS: &[RecorderTrackSpec] = &[
    RecorderTrackSpec {
        id: TRACK_BODY_TELEMETRY,
        topic: TOPIC_BODY_TELEMETRY,
        label: "Body, IMU & gimbal",
        required: true,
        stream_toggle: None,
    },
    RecorderTrackSpec {
        id: TRACK_CAMERA_VIDEO,
        topic: TOPIC_MEDIA_FRAME,
        label: "Head camera",
        required: false,
        stream_toggle: Some("recorder"),
    },
];

/// Formats a truthful track detail string dynamically from live topology counts.
pub fn format_recorder_track_detail(id: &str, body_joints: usize, gimbal_axes: usize) -> String {
    match id {
        TRACK_BODY_TELEMETRY => {
            format!("{body_joints} body joints, {gimbal_axes}-axis gimbal, IMU gravity & gyro")
        }
        TRACK_CAMERA_VIDEO => "Encoded head camera frames (stream toggle)".to_owned(),
        other => other.to_owned(),
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct RecordingProvenance {
    pub schema_version: String,
    pub session_id: String,
    #[serde(with = "serde_boot_id_hex")]
    pub boot_id: u128,
    pub binding: String,
    pub gimbal_binding: String,
    pub platform_digest_hex: String,
    pub body_joints: Vec<String>,
    pub approval_digest_hex: String,
    pub catalog_generation: u64,
    pub torque_off_at_start: bool,
}

/// Parsed non-zero release provenance digests validated by [`validate_provenance_fields`].
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct ParsedProvenanceDigests {
    pub platform_digest: [u8; 32],
    pub approval_digest: [u8; 32],
}

/// Shared fail-closed provenance validator used by recorder start, MCAP preflight, and playback.
pub fn validate_provenance_fields(
    schema_version: &str,
    binding: &str,
    gimbal_binding: &str,
    platform_digest_hex: &str,
    approval_digest_hex: &str,
    body_joints: &[String],
    catalog_generation: u64,
) -> Result<ParsedProvenanceDigests> {
    ensure!(
        schema_version == MCAP_SCHEMA_VERSION_V060,
        "unsupported MCAP schema_version '{schema_version}' (expected {MCAP_SCHEMA_VERSION_V060})"
    );
    ensure!(!binding.trim().is_empty(), "missing body binding");
    ensure!(!gimbal_binding.trim().is_empty(), "missing gimbal_binding");
    let platform_digest = parse_hex_32(platform_digest_hex)
        .map_err(|_| anyhow!("platform_digest_hex must be 64 lowercase hex characters"))?;
    ensure!(
        platform_digest != [0u8; 32],
        "platform_digest_hex must be non-zero"
    );
    ensure!(
        (1..=MAX_BODY_JOINTS).contains(&body_joints.len()),
        "body_joints must contain 1..={MAX_BODY_JOINTS} joints"
    );
    let mut seen_joints = BTreeSet::new();
    for name in body_joints {
        ensure!(
            !name.trim().is_empty() && seen_joints.insert(name.as_str()),
            "body_joints must contain non-empty unique joint names"
        );
    }
    let approval_digest = parse_hex_32(approval_digest_hex)
        .map_err(|_| anyhow!("approval_digest_hex must be 64 lowercase hex characters"))?;
    ensure!(
        has_core_release_binding(&platform_digest, &approval_digest, catalog_generation),
        "approval_digest_hex must be non-zero and catalog_generation must be >= 1"
    );
    Ok(ParsedProvenanceDigests {
        platform_digest,
        approval_digest,
    })
}

/// Single authoritative predicate proving a telemetry snapshot/sample is physically torque-off,
/// free of unconfirmed/unknown body outputs (`ready_off && unconfirmed_mask == 0`), and gimbal
/// stop-confirmed (P1-26).
pub const fn is_sample_torque_off(
    torque_on_mask: u32,
    unconfirmed_mask: u32,
    ready_off: bool,
    gimbal_stopped: bool,
    gimbal_stop_confirmed: bool,
) -> bool {
    ready_off
        && torque_on_mask == 0
        && unconfirmed_mask == 0
        && gimbal_stopped
        && gimbal_stop_confirmed
}

/// Named closing conditions and telemetry counter snapshot for [`CloseEvidence::build_for_close`].
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct CloseInputs {
    pub clean: bool,
    pub torque_off_at_start: bool,
    pub saw_any_frame: bool,
    pub all_frames_torque_off: bool,
    pub continuity_broken: bool,
    pub boot_change_detected: bool,
    pub sequence_gaps: u64,
    pub telemetry_accepted: u64,
    pub telemetry_written: u64,
    pub telemetry_dedup_skipped: u64,
    pub telemetry_dropped: u64,
}

/// Shared close-marker integrity evidence written by `ActiveMcapSession` and validated
/// identically by `inspect_and_validate_v060_mcap`.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct CloseEvidence {
    pub close_status: String,
    pub torque_off_proof: bool,
    pub continuity_broken: bool,
    pub boot_change_detected: bool,
    pub sequence_gaps: u64,
    pub telemetry_accepted: Option<u64>,
    pub telemetry_written: Option<u64>,
    pub telemetry_dedup_skipped: Option<u64>,
    pub telemetry_dropped: u64,
}

impl CloseEvidence {
    /// Computes canonical close evidence and lossless `torque_off_proof` for an MCAP archive close.
    pub fn build_for_close(inputs: CloseInputs) -> Self {
        let drain_complete = inputs
            .telemetry_written
            .saturating_add(inputs.telemetry_dedup_skipped)
            == inputs.telemetry_accepted;
        let torque_off_proof = inputs.clean
            && inputs.torque_off_at_start
            && inputs.saw_any_frame
            && inputs.all_frames_torque_off
            && !inputs.continuity_broken
            && !inputs.boot_change_detected
            && inputs.sequence_gaps == 0
            && inputs.telemetry_dropped == 0
            && drain_complete;
        Self {
            close_status: if inputs.clean {
                "clean"
            } else {
                "abnormal_abort"
            }
            .to_owned(),
            torque_off_proof,
            continuity_broken: inputs.continuity_broken,
            boot_change_detected: inputs.boot_change_detected,
            sequence_gaps: inputs.sequence_gaps,
            telemetry_accepted: Some(inputs.telemetry_accepted),
            telemetry_written: Some(inputs.telemetry_written),
            telemetry_dedup_skipped: Some(inputs.telemetry_dedup_skipped),
            telemetry_dropped: inputs.telemetry_dropped,
        }
    }

    pub fn to_metadata_map(&self) -> BTreeMap<String, String> {
        let mut map = BTreeMap::from([
            ("close_status".into(), self.close_status.clone()),
            ("torque_off_proof".into(), self.torque_off_proof.to_string()),
            (
                "continuity_broken".into(),
                self.continuity_broken.to_string(),
            ),
            (
                "boot_change_detected".into(),
                self.boot_change_detected.to_string(),
            ),
            ("sequence_gaps".into(), self.sequence_gaps.to_string()),
            (
                "telemetry_dropped".into(),
                self.telemetry_dropped.to_string(),
            ),
        ]);
        if let Some(v) = self.telemetry_accepted {
            map.insert("telemetry_accepted".into(), v.to_string());
        }
        if let Some(v) = self.telemetry_written {
            map.insert("telemetry_written".into(), v.to_string());
        }
        if let Some(v) = self.telemetry_dedup_skipped {
            map.insert("telemetry_dedup_skipped".into(), v.to_string());
        }
        map
    }

    pub fn from_metadata_map(close: &BTreeMap<String, String>) -> Result<Self> {
        let parse_opt_u64 = |key: &str| -> Result<Option<u64>> {
            match close.get(key) {
                Some(raw) => raw
                    .parse::<u64>()
                    .map(Some)
                    .map_err(|_| anyhow!("malformed {key} in close_marker")),
                None => Ok(None),
            }
        };
        let parse_req_u64 = |key: &str| -> Result<u64> {
            let raw = close
                .get(key)
                .ok_or_else(|| anyhow!("missing {key} in close_marker"))?;
            raw.parse::<u64>()
                .map_err(|_| anyhow!("malformed {key} in close_marker"))
        };
        let close_status = close
            .get("close_status")
            .cloned()
            .unwrap_or_else(|| "abnormal_abort".into());
        let torque_off_proof = close.get("torque_off_proof").is_some_and(|s| s == "true");
        let continuity_broken = close.get("continuity_broken").is_some_and(|s| s == "true");
        let boot_change_detected = close
            .get("boot_change_detected")
            .is_some_and(|s| s == "true");
        let sequence_gaps = parse_req_u64("sequence_gaps")?;
        let telemetry_dropped = parse_req_u64("telemetry_dropped")?;
        let telemetry_accepted = parse_opt_u64("telemetry_accepted")?;
        let telemetry_written = parse_opt_u64("telemetry_written")?;
        let telemetry_dedup_skipped = parse_opt_u64("telemetry_dedup_skipped")?;
        Ok(Self {
            close_status,
            torque_off_proof,
            continuity_broken,
            boot_change_detected,
            sequence_gaps,
            telemetry_accepted,
            telemetry_written,
            telemetry_dedup_skipped,
            telemetry_dropped,
        })
    }

    /// Validates close integrity for playback preflight, strictly enforcing `sequence_gaps == 0`,
    /// `!continuity_broken`, `!boot_change_detected`, and the complete drain counter equation.
    pub fn validate_for_playback(&self) -> Result<()> {
        ensure!(
            self.close_status == "clean",
            "playback rejected: archive closed with '{}'",
            self.close_status
        );
        ensure!(
            self.torque_off_proof,
            "playback rejected: missing torque_off_proof"
        );
        ensure!(
            !self.continuity_broken && !self.boot_change_detected && self.sequence_gaps == 0,
            "playback rejected: archive continuity_broken={}, boot_change_detected={}, sequence_gaps={}",
            self.continuity_broken,
            self.boot_change_detected,
            self.sequence_gaps
        );
        ensure!(
            self.telemetry_dropped == 0,
            "playback rejected: archive dropped {} telemetry frames",
            self.telemetry_dropped
        );
        match (
            self.telemetry_accepted,
            self.telemetry_written,
            self.telemetry_dedup_skipped,
        ) {
            (Some(accepted), Some(written), Some(dedup)) => {
                ensure!(
                    written.saturating_add(dedup) == accepted,
                    "playback rejected: incomplete telemetry drain (written={written} + dedup={dedup} != accepted={accepted})"
                );
            }
            _ => {
                let fmt_opt =
                    |v: Option<u64>| v.map_or_else(|| "missing".to_owned(), |n| n.to_string());
                bail!(
                    "playback rejected: missing or incomplete close_marker drain counter set \
                     (accepted={}, written={}, dedup_skipped={})",
                    fmt_opt(self.telemetry_accepted),
                    fmt_opt(self.telemetry_written),
                    fmt_opt(self.telemetry_dedup_skipped)
                );
            }
        }
        Ok(())
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct TelemetrySampleRecord {
    #[serde(with = "serde_boot_id_hex")]
    pub boot_id: u128,
    pub original_sample_ns: u64,
    pub slot: u64,
    pub generation: u64,
    pub torque_on_mask: u32,
    pub unconfirmed_mask: u32,
    pub ready_off: bool,
    pub joint_valid_mask: u32,
    pub position_rad: [f32; MAX_BODY_JOINTS],
    pub velocity_rad_per_s: [f32; MAX_BODY_JOINTS],
    pub gimbal_position_rad: [f32; MAX_GIMBAL_AXES],
    pub gimbal_stopped: bool,
    pub gimbal_stop_confirmed: bool,
    pub gimbal_sample_ns: u64,
    pub gimbal_valid_mask: u8,
    pub gimbal_commanded_rad: [f32; MAX_GIMBAL_AXES],
    pub gimbal_uncertainty_rad: [f32; MAX_GIMBAL_AXES],
    pub gimbal_fault_code: u16,
    pub imu_valid: bool,
    pub imu_projected_gravity: [f64; 3],
    pub imu_angular_velocity_rad_per_s: [f64; 3],
}

impl TelemetrySampleRecord {
    pub const fn is_torque_off(&self) -> bool {
        is_sample_torque_off(
            self.torque_on_mask,
            self.unconfirmed_mask,
            self.ready_off,
            self.gimbal_stopped,
            self.gimbal_stop_confirmed,
        )
    }
}

#[derive(Clone, Debug)]
pub struct MediaSampleRecord {
    pub captured_at_ns: u64,
    pub capture_gen: u64,
    pub source_seq: u64,
    pub codec: u16,
    pub width: u16,
    pub height: u16,
    pub payload: Bytes,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct DecodedMediaRecord<'a> {
    pub capture_gen: u64,
    pub source_seq: u64,
    pub codec: u16,
    pub width: u16,
    pub height: u16,
    pub payload: &'a [u8],
}

pub fn encode_media_record_payload(frame: &MediaSampleRecord) -> Vec<u8> {
    let mut out = Vec::with_capacity(MEDIA_RECORD_HEADER_BYTES + frame.payload.len());
    out.extend_from_slice(&frame.capture_gen.to_le_bytes());
    out.extend_from_slice(&frame.source_seq.to_le_bytes());
    out.extend_from_slice(&frame.codec.to_le_bytes());
    out.extend_from_slice(&frame.width.to_le_bytes());
    out.extend_from_slice(&frame.height.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out.extend_from_slice(&(frame.payload.len() as u32).to_le_bytes());
    out.extend_from_slice(&frame.payload);
    out
}

pub fn decode_media_record_payload(raw: &[u8]) -> Result<DecodedMediaRecord<'_>> {
    ensure!(
        raw.len() >= MEDIA_RECORD_HEADER_BYTES,
        "truncated media record header"
    );
    let capture_gen = u64::from_le_bytes(raw[0..8].try_into()?);
    let source_seq = u64::from_le_bytes(raw[8..16].try_into()?);
    let codec = u16::from_le_bytes(raw[16..18].try_into()?);
    let width = u16::from_le_bytes(raw[18..20].try_into()?);
    let height = u16::from_le_bytes(raw[20..22].try_into()?);
    let reserved = u16::from_le_bytes(raw[22..24].try_into()?);
    let payload_len = u32::from_le_bytes(raw[24..28].try_into()?) as usize;
    ensure!(
        width > 0 && height > 0,
        "media record missing valid non-zero width/height metadata"
    );
    ensure!(
        reserved == 0,
        "non-zero reserved bytes in media record header"
    );
    ensure!(
        raw.len() == MEDIA_RECORD_HEADER_BYTES + payload_len,
        "media record payload_len mismatch"
    );
    Ok(DecodedMediaRecord {
        capture_gen,
        source_seq,
        codec,
        width,
        height,
        payload: &raw[MEDIA_RECORD_HEADER_BYTES..],
    })
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct RecordingSummary {
    pub schema_version: String,
    pub session_id: String,
    pub file_path: PathBuf,
    pub close_status: String,
    pub telemetry_written: u64,
    pub telemetry_dropped: u64,
    pub telemetry_accepted: u64,
    pub telemetry_dedup_skipped: u64,
    pub media_written: u64,
    pub media_dropped: u64,
    pub sequence_gaps: u64,
    pub binding: String,
    pub gimbal_binding: String,
    pub torque_off_proof: bool,
    pub continuity_broken: bool,
    pub boot_change_detected: bool,
    pub selected_tracks: Vec<String>,
}
