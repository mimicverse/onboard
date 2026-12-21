// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Dedicated non-blocking MCAP v0.6.0 writer thread, stats, and fatal-error surfacing.

use std::{
    collections::{BTreeMap, BTreeSet},
    fs::File,
    io::BufWriter,
    path::PathBuf,
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering},
        mpsc::{Receiver, SyncSender},
    },
};

use anyhow::{Result, ensure};
use mcap::{Writer, records::Metadata};

use crate::lock_unpoisoned;

use super::types::{
    CLOSE_MARKER_METADATA_NAME, CloseEvidence, CloseInputs, MCAP_SCHEMA_VERSION_V060,
    MEDIA_RECORD_FRAMING_V2, MediaSampleRecord, PROVENANCE_METADATA_NAME, RECORDER_CHANNELS,
    RecordingProvenance, TOPIC_BODY_TELEMETRY, TOPIC_MEDIA_FRAME, TelemetrySampleRecord,
    encode_media_record_payload,
};

pub(super) enum WriterMsg {
    Telemetry(Box<TelemetrySampleRecord>),
    Media(MediaSampleRecord),
}

#[derive(Default)]
pub(super) struct RecorderStats {
    pub telemetry_queued: AtomicUsize,
    pub media_queued: AtomicUsize,
    pub media_buffered_bytes: AtomicUsize,
    pub telemetry_accepted: AtomicU64,
    pub telemetry_written: AtomicU64,
    pub telemetry_dedup_skipped: AtomicU64,
    pub telemetry_dropped: AtomicU64,
    pub media_written: AtomicU64,
    pub media_dropped: AtomicU64,
    pub last_media_at_ns: AtomicU64,
    pub sequence_gaps: AtomicU64,
    pub torque_off_so_far: AtomicBool,
    pub abort_flag: AtomicBool,
    pub clean_close_requested: AtomicBool,
    pub failed: AtomicBool,
    pub fatal_error: Mutex<Option<String>>,
}

impl RecorderStats {
    pub(super) fn record_fatal_error(&self, err: &anyhow::Error) {
        let msg = format!("{err:#}");
        let mut guard = lock_unpoisoned(&self.fatal_error);
        if guard.is_none() {
            *guard = Some(msg);
        }
        self.failed.store(true, Ordering::Release);
    }
}

pub(super) struct WriterWorkerConfig {
    pub file_path: PathBuf,
    pub provenance: RecordingProvenance,
    pub tracks: Vec<String>,
    pub record_camera: bool,
    pub rx: Receiver<WriterMsg>,
    pub stats: Arc<RecorderStats>,
    pub init_tx: SyncSender<Result<()>>,
}

pub(super) struct WriterFinishStats {
    pub torque_off_proof: bool,
    pub continuity_broken: bool,
    pub boot_change_detected: bool,
}

pub(super) fn resolve_selected_tracks(
    requested_tracks: BTreeSet<String>,
) -> Result<BTreeSet<String>> {
    let known_ids: BTreeSet<&str> = RECORDER_CHANNELS.iter().map(|c| c.id).collect();
    for tid in &requested_tracks {
        ensure!(
            known_ids.contains(tid.as_str()),
            "unknown recorder track '{tid}'"
        );
    }
    let mut selected = requested_tracks;
    for ch in RECORDER_CHANNELS.iter().filter(|c| c.required) {
        selected.insert(ch.id.to_owned());
    }
    Ok(selected)
}

fn init_mcap_channels(
    writer: &mut Writer<BufWriter<File>>,
    provenance: &RecordingProvenance,
    tracks: &[String],
    record_camera: bool,
) -> Result<(u16, Option<u16>)> {
    let prov_meta = BTreeMap::from([
        ("schema_version".into(), MCAP_SCHEMA_VERSION_V060.into()),
        ("session_id".into(), provenance.session_id.clone()),
        ("boot_id".into(), format!("{:032x}", provenance.boot_id)),
        ("binding".into(), provenance.binding.clone()),
        ("gimbal_binding".into(), provenance.gimbal_binding.clone()),
        (
            "platform_digest_hex".into(),
            provenance.platform_digest_hex.clone(),
        ),
        (
            "body_joints".into(),
            serde_json::to_string(&provenance.body_joints)?,
        ),
        (
            "approval_digest_hex".into(),
            provenance.approval_digest_hex.clone(),
        ),
        (
            "catalog_generation".into(),
            provenance.catalog_generation.to_string(),
        ),
        (
            "torque_off_at_start".into(),
            provenance.torque_off_at_start.to_string(),
        ),
        ("tracks".into(), tracks.join(",")),
    ]);
    writer.write_metadata(&Metadata {
        name: PROVENANCE_METADATA_NAME.into(),
        metadata: prov_meta,
    })?;

    let tel_schema_id = writer.add_schema("onboard.v060.TelemetrySample", "jsonschema", b"{}")?;
    let body_ch_id = writer.add_channel(
        tel_schema_id,
        TOPIC_BODY_TELEMETRY,
        "json",
        &BTreeMap::from([
            ("binding".into(), provenance.binding.clone()),
            ("gimbal_binding".into(), provenance.gimbal_binding.clone()),
        ]),
    )?;
    let media_ch_id = if record_camera {
        Some(writer.add_channel(
            0,
            TOPIC_MEDIA_FRAME,
            "application/octet-stream",
            &BTreeMap::from([("framing".into(), MEDIA_RECORD_FRAMING_V2.into())]),
        )?)
    } else {
        None
    };
    Ok((body_ch_id, media_ch_id))
}

pub(super) fn run_mcap_writer_thread(cfg: WriterWorkerConfig) -> Result<WriterFinishStats> {
    let init_res = (|| -> Result<(Writer<BufWriter<File>>, u16, Option<u16>)> {
        let file = File::create(&cfg.file_path)?;
        let mut writer = Writer::new(BufWriter::new(file))?;
        let (body_ch_id, media_ch_id) =
            init_mcap_channels(&mut writer, &cfg.provenance, &cfg.tracks, cfg.record_camera)?;
        Ok((writer, body_ch_id, media_ch_id))
    })();
    let (mut writer, body_ch_id, media_ch_id) = match init_res {
        Ok(ready) => {
            let _ = cfg.init_tx.send(Ok(()));
            ready
        }
        Err(err) => {
            cfg.stats.record_fatal_error(&err);
            let msg = format!("{err:#}");
            let _ = cfg.init_tx.send(Err(anyhow::anyhow!(msg)));
            return Err(err);
        }
    };

    let stats = Arc::clone(&cfg.stats);
    let run_res = run_mcap_writer_loop(cfg, &mut writer, body_ch_id, media_ch_id);
    if let Err(ref err) = run_res {
        stats.record_fatal_error(err);
    }
    run_res
}

fn run_mcap_writer_loop(
    cfg: WriterWorkerConfig,
    writer: &mut Writer<BufWriter<File>>,
    body_ch_id: u16,
    media_ch_id: Option<u16>,
) -> Result<WriterFinishStats> {
    let mut expected_boot_id: Option<u128> =
        (cfg.provenance.boot_id != 0).then_some(cfg.provenance.boot_id);
    let mut last_slot: Option<u64> = None;
    let mut last_sample_ns: Option<u64> = None;
    let mut last_media_key: Option<(u64, u64)> = None;
    let mut saw_any_frame = false;
    let mut all_frames_torque_off = cfg.provenance.torque_off_at_start;
    let mut continuity_broken = false;
    let mut boot_change_detected = false;
    cfg.stats
        .torque_off_so_far
        .store(all_frames_torque_off, Ordering::Release);
    let mut seq: u32 = 0;
    let mut drained_cleanly = true;

    for msg in cfg.rx {
        if cfg.stats.abort_flag.load(Ordering::Acquire) {
            drained_cleanly = false;
            break;
        }
        match msg {
            WriterMsg::Telemetry(sample) => {
                cfg.stats.telemetry_queued.fetch_sub(1, Ordering::AcqRel);
                all_frames_torque_off &= sample.is_torque_off();
                if expected_boot_id.is_none() && sample.boot_id != 0 {
                    expected_boot_id = Some(sample.boot_id);
                }
                let boot_matches = expected_boot_id.is_none_or(|exp| sample.boot_id == exp);
                if boot_matches
                    && last_slot == Some(sample.slot)
                    && last_sample_ns == Some(sample.original_sample_ns)
                {
                    cfg.stats
                        .telemetry_dedup_skipped
                        .fetch_add(1, Ordering::AcqRel);
                    cfg.stats.torque_off_so_far.store(
                        all_frames_torque_off && !continuity_broken && !boot_change_detected,
                        Ordering::Release,
                    );
                    continue;
                }
                if !boot_matches {
                    boot_change_detected = true;
                    continuity_broken = true;
                }
                if last_slot.is_some_and(|prev| sample.slot <= prev)
                    || last_sample_ns.is_some_and(|prev_ns| sample.original_sample_ns <= prev_ns)
                {
                    continuity_broken = true;
                    cfg.stats.torque_off_so_far.store(false, Ordering::Release);
                    continue;
                }
                saw_any_frame = true;
                if let Some(prev) = last_slot
                    && sample.slot > prev.saturating_add(1)
                {
                    cfg.stats
                        .sequence_gaps
                        .fetch_add(sample.slot - prev - 1, Ordering::Relaxed);
                    continuity_broken = true;
                }
                cfg.stats.torque_off_so_far.store(
                    all_frames_torque_off && !continuity_broken && !boot_change_detected,
                    Ordering::Release,
                );
                last_slot = Some(sample.slot);
                last_sample_ns = Some(sample.original_sample_ns);
                seq = seq.wrapping_add(1);
                let body_bytes = serde_json::to_vec(&*sample)?;
                writer.write_to_known_channel(
                    &mcap::records::MessageHeader {
                        channel_id: body_ch_id,
                        sequence: seq,
                        log_time: sample.original_sample_ns,
                        publish_time: sample.original_sample_ns,
                    },
                    &body_bytes,
                )?;
                cfg.stats.telemetry_written.fetch_add(1, Ordering::AcqRel);
            }
            WriterMsg::Media(frame) => {
                cfg.stats.media_queued.fetch_sub(1, Ordering::AcqRel);
                cfg.stats
                    .media_buffered_bytes
                    .fetch_sub(frame.payload.len(), Ordering::AcqRel);
                let media_key = (frame.capture_gen, frame.source_seq);
                if last_media_key == Some(media_key) {
                    continue;
                }
                if let Some(ch_id) = media_ch_id {
                    let framed_bytes = encode_media_record_payload(&frame);
                    writer.write_to_known_channel(
                        &mcap::records::MessageHeader {
                            channel_id: ch_id,
                            sequence: frame.source_seq as u32,
                            log_time: frame.captured_at_ns,
                            publish_time: frame.captured_at_ns,
                        },
                        &framed_bytes,
                    )?;
                    last_media_key = Some(media_key);
                    cfg.stats.media_written.fetch_add(1, Ordering::AcqRel);
                    cfg.stats
                        .last_media_at_ns
                        .store(frame.captured_at_ns, Ordering::Relaxed);
                }
            }
        }
    }

    let aborted = cfg.stats.abort_flag.load(Ordering::Acquire);
    let clean =
        cfg.stats.clean_close_requested.load(Ordering::Acquire) && !aborted && drained_cleanly;
    let telemetry_accepted = cfg.stats.telemetry_accepted.load(Ordering::Acquire);
    let telemetry_written = cfg.stats.telemetry_written.load(Ordering::Acquire);
    let telemetry_dedup_skipped = cfg.stats.telemetry_dedup_skipped.load(Ordering::Acquire);
    let telemetry_dropped = cfg.stats.telemetry_dropped.load(Ordering::Acquire);

    let evidence = CloseEvidence::build_for_close(CloseInputs {
        clean,
        torque_off_at_start: cfg.provenance.torque_off_at_start,
        saw_any_frame,
        all_frames_torque_off,
        continuity_broken,
        boot_change_detected,
        sequence_gaps: cfg.stats.sequence_gaps.load(Ordering::Relaxed),
        telemetry_accepted,
        telemetry_written,
        telemetry_dedup_skipped,
        telemetry_dropped,
    });
    let torque_off_proof = evidence.torque_off_proof;
    let close_meta = evidence.to_metadata_map();
    writer.write_metadata(&Metadata {
        name: CLOSE_MARKER_METADATA_NAME.into(),
        metadata: close_meta,
    })?;
    writer.finish()?;
    Ok(WriterFinishStats {
        torque_off_proof,
        continuity_broken,
        boot_change_detected,
    })
}
