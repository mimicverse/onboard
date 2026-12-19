// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Fail-closed offline `v0.6.0` MCAP inspector & playback preflight validator.
//!
//! Strictly rejects non-`v0.6.0`, missing-provenance, zero-digest, abnormal-abort, energized,
//! missing-joint, duplicate/non-monotonic timestamp, excessive sample-gap, velocity-discontinuous,
//! or over-length archives before `Core::PreparePlayback`.

use std::{collections::BTreeMap, fs::File, io::Read, path::Path};

use anyhow::{Context, Result, anyhow, bail, ensure};
use mcap::{
    Message,
    read::{MessageStream, Summary},
};
use onboard_robot_control_sdk::{MAX_BODY_JOINTS, MAX_PLAYBACK_WAYPOINTS, PlaybackWaypoint};
use serde::{Deserialize, Serialize};

use super::engine::{
    CLOSE_MARKER_METADATA_NAME, CloseEvidence, MCAP_SCHEMA_VERSION_V060, PROVENANCE_METADATA_NAME,
    ParsedProvenanceDigests, TOPIC_BODY_TELEMETRY, TOPIC_MEDIA_FRAME, TelemetrySampleRecord,
    decode_media_record_payload, validate_provenance_fields,
};

/// Maximum permissible inter-sample time gap (`200 ms`) for continuous trajectory playback.
pub const MAX_PLAYBACK_SAMPLE_GAP_NS: u64 = 200_000_000;

/// Physical upper bound on per-joint angular speed (`rad/s`) between consecutive playback samples,
/// aligned with robot actuator velocity safety limits.
pub const MAX_PLAYBACK_JOINT_VELOCITY_RAD_S: f32 = 12.0;

/// Upper bound (`64 MiB`) on MCAP archive reads during inspect / preflight to prevent OOM DoS.
pub const MAX_MCAP_INSPECT_BYTES: u64 = 64 * 1024 * 1024;

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ValidatedArchive {
    pub schema_version: String,
    pub session_id: String,
    /// Lowercase 32-character hex `boot_id` (never a bare `u128` JSON integer).
    pub boot_id: String,
    pub binding: String,
    pub gimbal_binding: String,
    pub platform_digest_hex: String,
    pub body_joints: Vec<String>,
    pub approval_digest_hex: String,
    pub catalog_generation: u64,
    pub close_status: String,
    pub torque_off_proof: bool,
    pub telemetry_dropped: u64,
    pub waypoint_count: usize,
}

/// Strictly inspects an MCAP archive and validates pure `v0.6.0` schema and provenance metadata
/// using default physical playback continuity limits.
pub fn inspect_and_validate_v060_mcap(
    path: &Path,
    for_playback: bool,
) -> Result<(
    ValidatedArchive,
    ParsedProvenanceDigests,
    Vec<PlaybackWaypoint>,
)> {
    inspect_and_validate_v060_mcap_with_limits(
        path,
        for_playback,
        MAX_PLAYBACK_JOINT_VELOCITY_RAD_S,
        MAX_PLAYBACK_SAMPLE_GAP_NS,
    )
}

struct ParsedArchiveMetadata {
    session_id: String,
    provenance_boot_id: u128,
    binding: String,
    gimbal_binding: String,
    platform_digest_hex: String,
    body_joints: Vec<String>,
    archive_body_mask: u32,
    approval_digest_hex: String,
    catalog_generation: u64,
    close_evidence: CloseEvidence,
    digests: ParsedProvenanceDigests,
}

fn parse_archive_metadata(
    bytes: &[u8],
    summary: &Summary,
    for_playback: bool,
) -> Result<ParsedArchiveMetadata> {
    let mut prov_meta: Option<BTreeMap<String, String>> = None;
    let mut close_meta: Option<BTreeMap<String, String>> = None;

    for idx in &summary.metadata_indexes {
        if idx.name == PROVENANCE_METADATA_NAME {
            let meta = mcap::read::metadata(bytes, idx).context("read provenance metadata")?;
            prov_meta = Some(meta.metadata);
        } else if idx.name == CLOSE_MARKER_METADATA_NAME {
            let meta = mcap::read::metadata(bytes, idx).context("read close marker metadata")?;
            close_meta = Some(meta.metadata);
        }
    }

    let prov =
        prov_meta.ok_or_else(|| anyhow::anyhow!("archive is missing provenance metadata"))?;
    let schema_ver = prov.get("schema_version").map(String::as_str).unwrap_or("");
    let binding = prov.get("binding").cloned().unwrap_or_default();
    let gimbal_binding = prov.get("gimbal_binding").cloned().unwrap_or_default();
    let session_id = prov.get("session_id").cloned().unwrap_or_default();
    let provenance_boot_id = match prov.get("boot_id") {
        Some(raw) if !raw.trim().is_empty() => {
            let trimmed = raw.trim();
            ensure!(
                trimmed.len() == 32 && trimmed.bytes().all(|b| b.is_ascii_hexdigit()),
                "malformed boot_id in provenance metadata (expected 32 hex chars)"
            );
            u128::from_str_radix(trimmed, 16)
                .map_err(|_| anyhow!("malformed boot_id in provenance metadata"))?
        }
        _ => 0,
    };
    let platform_digest_hex = prov.get("platform_digest_hex").cloned().unwrap_or_default();
    let approval_digest_hex = prov.get("approval_digest_hex").cloned().unwrap_or_default();
    let body_joints_raw = prov
        .get("body_joints")
        .ok_or_else(|| anyhow!("missing body_joints in provenance metadata"))?;
    let body_joints: Vec<String> = serde_json::from_str(body_joints_raw)
        .map_err(|_| anyhow!("malformed body_joints JSON in provenance metadata"))?;
    let catalog_generation = prov
        .get("catalog_generation")
        .and_then(|s| s.parse::<u64>().ok())
        .unwrap_or(0);
    let digests = validate_provenance_fields(
        schema_ver,
        &binding,
        &gimbal_binding,
        &platform_digest_hex,
        &approval_digest_hex,
        &body_joints,
        catalog_generation,
    )?;
    let archive_body_mask = ((1u64 << body_joints.len()) - 1) as u32;

    let close =
        close_meta.ok_or_else(|| anyhow::anyhow!("archive is missing close_status marker"))?;
    let close_evidence = CloseEvidence::from_metadata_map(&close)?;
    if for_playback {
        close_evidence.validate_for_playback()?;
    }

    Ok(ParsedArchiveMetadata {
        session_id,
        provenance_boot_id,
        binding,
        gimbal_binding,
        platform_digest_hex,
        body_joints,
        archive_body_mask,
        approval_digest_hex,
        catalog_generation,
        close_evidence,
        digests,
    })
}

struct PreviousSample {
    ns: u64,
    slot: u64,
    valid_mask: u32,
    position_rad: [f32; MAX_BODY_JOINTS],
}

fn validate_playback_transition(
    prev: &PreviousSample,
    sample: &TelemetrySampleRecord,
    body_joints: &[String],
    max_joint_velocity_rad_s: f32,
    max_sample_gap_ns: u64,
) -> Result<()> {
    let dt_ns = sample.original_sample_ns - prev.ns;
    ensure!(
        dt_ns <= max_sample_gap_ns,
        "continuity violation: sample gap {:.3} ms exceeds max {:.1} ms at slot {}",
        dt_ns as f64 / 1_000_000.0,
        max_sample_gap_ns as f64 / 1_000_000.0,
        sample.slot
    );
    let mutual_mask = prev.valid_mask & sample.joint_valid_mask;
    ensure!(
        mutual_mask != 0,
        "continuity violation: zero mutually valid body joints across consecutive samples at slot {}",
        sample.slot
    );
    let dt_s = (dt_ns as f64) * 1e-9;
    for (i, joint_name) in body_joints.iter().enumerate() {
        if (mutual_mask & (1u32 << i)) == 0 {
            continue;
        }
        let dq = (sample.position_rad[i] - prev.position_rad[i]).abs();
        let speed_rad_s = f64::from(dq) / dt_s;
        if !dq.is_finite()
            || !speed_rad_s.is_finite()
            || speed_rad_s > f64::from(max_joint_velocity_rad_s)
        {
            bail!(
                "continuity violation: joint '{joint_name}' (idx {i}) velocity {speed_rad_s:.2} rad/s (dq={dq:.3} rad over dt={:.1} ms) exceeds {max_joint_velocity_rad_s:.1} rad/s",
                dt_s * 1000.0
            );
        }
    }
    Ok(())
}

/// Strictly inspects an MCAP archive and validates pure `v0.6.0` schema, provenance metadata,
/// and velocity/gap continuity bounds over mutually valid topology axes.
pub fn inspect_and_validate_v060_mcap_with_limits(
    path: &Path,
    for_playback: bool,
    max_joint_velocity_rad_s: f32,
    max_sample_gap_ns: u64,
) -> Result<(
    ValidatedArchive,
    ParsedProvenanceDigests,
    Vec<PlaybackWaypoint>,
)> {
    ensure!(
        max_joint_velocity_rad_s.is_finite() && max_joint_velocity_rad_s > 0.0,
        "max_joint_velocity_rad_s must be finite and positive"
    );
    ensure!(max_sample_gap_ns > 0, "max_sample_gap_ns must be positive");

    let file = File::open(path).with_context(|| format!("open MCAP {}", path.display()))?;
    let file_meta = file
        .metadata()
        .with_context(|| format!("stat MCAP {}", path.display()))?;
    ensure!(
        file_meta.is_file(),
        "MCAP path {} is not a regular file",
        path.display()
    );
    ensure!(
        file_meta.len() <= MAX_MCAP_INSPECT_BYTES,
        "MCAP archive {} exceeds maximum inspect size ({} > {} bytes)",
        path.display(),
        file_meta.len(),
        MAX_MCAP_INSPECT_BYTES
    );
    let mut bytes = Vec::with_capacity(file_meta.len().min(MAX_MCAP_INSPECT_BYTES) as usize);
    file.take(MAX_MCAP_INSPECT_BYTES + 1)
        .read_to_end(&mut bytes)
        .with_context(|| format!("read MCAP {}", path.display()))?;
    ensure!(
        (bytes.len() as u64) <= MAX_MCAP_INSPECT_BYTES,
        "MCAP archive {} exceeded maximum inspect size ({} bytes) while reading",
        path.display(),
        MAX_MCAP_INSPECT_BYTES
    );
    let summary = Summary::read(&bytes)
        .context("invalid MCAP summary")?
        .ok_or_else(|| anyhow::anyhow!("MCAP missing summary section"))?;
    let meta = parse_archive_metadata(&bytes, &summary, for_playback)?;

    let mut waypoints: Vec<PlaybackWaypoint> = Vec::new();
    let mut telemetry_records_seen: u64 = 0;
    let mut expected_boot_id: Option<u128> =
        (meta.provenance_boot_id != 0).then_some(meta.provenance_boot_id);
    let mut first_ns: Option<u64> = None;
    let mut prev_sample: Option<PreviousSample> = None;

    for msg_res in MessageStream::new(&bytes).context("iterate MCAP messages")? {
        let msg: Message<'_> = msg_res.context("decode MCAP message")?;
        if msg.channel.topic == TOPIC_MEDIA_FRAME {
            let _ = decode_media_record_payload(&msg.data)?;
            continue;
        }
        if msg.channel.topic != TOPIC_BODY_TELEMETRY {
            continue;
        }
        telemetry_records_seen = telemetry_records_seen.saturating_add(1);
        let sample: TelemetrySampleRecord =
            serde_json::from_slice(&msg.data).context("parse telemetry payload")?;
        if expected_boot_id.is_none() && sample.boot_id != 0 {
            expected_boot_id = Some(sample.boot_id);
        }
        if let Some(exp_boot) = expected_boot_id {
            ensure!(
                sample.boot_id == exp_boot,
                "continuity violation: boot_id changed from {exp_boot} to {} at slot {}",
                sample.boot_id,
                sample.slot
            );
        }
        if let Some(prev) = prev_sample.as_ref() {
            ensure!(
                sample.slot > prev.slot,
                "continuity violation: non-strictly-monotonic slot ({} <= {})",
                sample.slot,
                prev.slot
            );
            if for_playback {
                ensure!(
                    sample.slot == prev.slot.saturating_add(1),
                    "continuity violation: playback requires slot-by-slot continuity ({} != {} + 1)",
                    sample.slot,
                    prev.slot
                );
            }
            ensure!(
                sample.original_sample_ns > prev.ns,
                "continuity violation: non-strictly-monotonic sample timestamp ({} <= {})",
                sample.original_sample_ns,
                prev.ns
            );
        }
        if for_playback {
            ensure!(
                sample.is_torque_off(),
                "playback rejected: telemetry frame at slot {} was energized or unconfirmed (torque_on_mask=0x{:x}, unconfirmed_mask=0x{:x}, ready_off={}, gimbal_stopped={}, gimbal_stop_confirmed={})",
                sample.slot,
                sample.torque_on_mask,
                sample.unconfirmed_mask,
                sample.ready_off,
                sample.gimbal_stopped,
                sample.gimbal_stop_confirmed
            );
            ensure!(
                sample.joint_valid_mask != 0
                    && (sample.joint_valid_mask & !meta.archive_body_mask) == 0,
                "playback rejected: missing or out-of-topology joint_valid_mask (0x{:x}, allowed=0x{:x}) at slot {}",
                sample.joint_valid_mask,
                meta.archive_body_mask,
                sample.slot
            );
            for (i, joint_name) in meta.body_joints.iter().enumerate() {
                if (sample.joint_valid_mask & (1u32 << i)) != 0 {
                    ensure!(
                        sample.position_rad[i].is_finite(),
                        "playback rejected: non-finite position on valid joint '{joint_name}' (idx {i}) at slot {}",
                        sample.slot
                    );
                }
            }
            ensure!(
                waypoints.len() < MAX_PLAYBACK_WAYPOINTS,
                "playback rejected: trajectory exceeds MAX_PLAYBACK_WAYPOINTS ({MAX_PLAYBACK_WAYPOINTS})"
            );
            if let Some(prev) = prev_sample.as_ref() {
                validate_playback_transition(
                    prev,
                    &sample,
                    &meta.body_joints,
                    max_joint_velocity_rad_s,
                    max_sample_gap_ns,
                )?;
            }
        }
        let origin = *first_ns.get_or_insert(sample.original_sample_ns);
        prev_sample = Some(PreviousSample {
            ns: sample.original_sample_ns,
            slot: sample.slot,
            valid_mask: sample.joint_valid_mask,
            position_rad: sample.position_rad,
        });

        if for_playback || waypoints.len() < MAX_PLAYBACK_WAYPOINTS {
            let elapsed_ms = ((sample.original_sample_ns - origin) / 1_000_000) as u32;
            if for_playback && let Some(prev_wp) = waypoints.last() {
                ensure!(
                    elapsed_ms > prev_wp.elapsed_ms,
                    "continuity violation: playback waypoint elapsed_ms ({elapsed_ms}) must strictly increase after {}",
                    prev_wp.elapsed_ms
                );
            }
            let wp = PlaybackWaypoint {
                elapsed_ms,
                joint_mask: sample.joint_valid_mask,
                positions_rad: sample.position_rad,
            };
            if for_playback {
                wp.validate().map_err(|e| anyhow::anyhow!(e))?;
            }
            waypoints.push(wp);
        }
    }

    if for_playback {
        ensure!(
            !waypoints.is_empty(),
            "playback rejected: archive has 0 telemetry waypoints"
        );
        ensure!(
            meta.close_evidence.telemetry_written == Some(telemetry_records_seen),
            "playback rejected: close_marker telemetry_written ({:?}) disagrees with parsed telemetry frame count ({telemetry_records_seen})",
            meta.close_evidence.telemetry_written
        );
    }

    let validated = ValidatedArchive {
        schema_version: MCAP_SCHEMA_VERSION_V060.into(),
        session_id: meta.session_id,
        boot_id: format!(
            "{:032x}",
            expected_boot_id.unwrap_or(meta.provenance_boot_id)
        ),
        binding: meta.binding,
        gimbal_binding: meta.gimbal_binding,
        platform_digest_hex: meta.platform_digest_hex,
        body_joints: meta.body_joints,
        approval_digest_hex: meta.approval_digest_hex,
        catalog_generation: meta.catalog_generation,
        close_status: meta.close_evidence.close_status,
        torque_off_proof: meta.close_evidence.torque_off_proof,
        telemetry_dropped: meta.close_evidence.telemetry_dropped,
        waypoint_count: waypoints.len(),
    };
    Ok((validated, meta.digests, waypoints))
}
