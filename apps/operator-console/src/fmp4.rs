// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Minimal ISO-BMFF fragmented MP4 (fMP4) live muxer for H.265 (HEVC) and H.264 (AVC)
//! Annex-B byte streams emitted by hardware or software video encoders.

use onboard_operator_client::camera::Format;

const TIMESCALE: u32 = 90_000;

/// Stateful live fMP4 muxer that produces one `ftyp+moov` initialization segment once
/// codec parameter sets (VPS/SPS/PPS or SPS/PPS) arrive, then one `moof+mdat` fragment per frame.
pub struct LiveFmp4Muxer {
    codec: Format,
    width: u32,
    height: u32,
    default_duration: u32,
    vps: Option<Vec<u8>>,
    sps: Option<Vec<u8>>,
    pps: Option<Vec<u8>>,
    init_segment: Option<Vec<u8>>,
    rfc6381_codec: Option<String>,
    init_generation: u64,
    sequence: u32,
    decode_time: u64,
}

impl LiveFmp4Muxer {
    pub fn new(codec: Format, width: u32, height: u32, interval: (u32, u32)) -> Self {
        let default_duration = if interval.0 > 0 && interval.1 > 0 {
            ((u64::from(TIMESCALE) * u64::from(interval.0)) / u64::from(interval.1))
                .clamp(1, u64::from(TIMESCALE)) as u32
        } else {
            TIMESCALE / 30
        };
        Self {
            codec,
            width,
            height,
            default_duration,
            vps: None,
            sps: None,
            pps: None,
            init_segment: None,
            rfc6381_codec: None,
            init_generation: 0,
            sequence: 0,
            decode_time: 0,
        }
    }

    pub fn init_segment(&self) -> Option<&[u8]> {
        self.init_segment.as_deref()
    }

    pub fn rfc6381_codec(&self) -> Option<&str> {
        self.rfc6381_codec.as_deref()
    }

    pub fn init_generation(&self) -> u64 {
        self.init_generation
    }

    /// Ingest one Annex-B access unit. Returns a `moof+mdat` fragment once the init segment
    /// has been constructed and the frame contains coded video NAL units.
    pub fn push_annex_b(&mut self, annex_b: &[u8], keyframe: bool) -> Option<Vec<u8>> {
        let mut sample_payload = Vec::with_capacity(annex_b.len() + 32);
        let mut is_idr = keyframe;
        let mut params_changed = false;
        for nalu in split_annex_b(annex_b) {
            if nalu.is_empty() {
                continue;
            }
            match self.codec {
                Format::H265 => {
                    let nal_type = (nalu[0] >> 1) & 0x3f;
                    match nal_type {
                        32 => {
                            if self.vps.as_deref() != Some(nalu) {
                                self.vps = Some(nalu.to_vec());
                                params_changed = true;
                            }
                            continue;
                        }
                        33 => {
                            if self.sps.as_deref() != Some(nalu) {
                                self.sps = Some(nalu.to_vec());
                                params_changed = true;
                            }
                            continue;
                        }
                        34 => {
                            if self.pps.as_deref() != Some(nalu) {
                                self.pps = Some(nalu.to_vec());
                                params_changed = true;
                            }
                            continue;
                        }
                        19..=21 => is_idr = true,
                        _ => {}
                    }
                }
                Format::H264 => {
                    let nal_type = nalu[0] & 0x1f;
                    match nal_type {
                        7 => {
                            if self.sps.as_deref() != Some(nalu) {
                                self.sps = Some(nalu.to_vec());
                                params_changed = true;
                            }
                            continue;
                        }
                        8 => {
                            if self.pps.as_deref() != Some(nalu) {
                                self.pps = Some(nalu.to_vec());
                                params_changed = true;
                            }
                            continue;
                        }
                        5 => is_idr = true,
                        _ => {}
                    }
                }
                _ => return None,
            }
            let nalu_len = u32::try_from(nalu.len()).ok()?;
            sample_payload.extend_from_slice(&nalu_len.to_be_bytes());
            sample_payload.extend_from_slice(nalu);
        }

        if params_changed || self.init_segment.is_none() {
            match self.build_init_segment() {
                Some((init, codec_str)) => {
                    if self.init_segment.as_deref() != Some(init.as_slice())
                        || self.rfc6381_codec.as_deref() != Some(codec_str.as_str())
                    {
                        self.init_segment = Some(init);
                        self.rfc6381_codec = Some(codec_str);
                        self.init_generation = self.init_generation.wrapping_add(1).max(1);
                    }
                }
                None if params_changed => {
                    self.init_segment = None;
                    self.rfc6381_codec = None;
                }
                None => {}
            }
        }
        self.init_segment.as_ref()?;
        if sample_payload.is_empty() {
            return None;
        }
        self.sequence = self.sequence.wrapping_add(1).max(1);
        let frag = build_fragment(
            self.sequence,
            self.decode_time,
            self.default_duration,
            is_idr,
            &sample_payload,
        )?;
        self.decode_time = self
            .decode_time
            .saturating_add(u64::from(self.default_duration));
        Some(frag)
    }

    fn build_init_segment(&self) -> Option<(Vec<u8>, String)> {
        let width = u16::try_from(self.width).ok()?;
        let height = u16::try_from(self.height).ok()?;
        let (sample_entry, codec_string) = match self.codec {
            Format::H265 => {
                let (vps, sps, pps) = (
                    self.vps.as_deref()?,
                    self.sps.as_deref()?,
                    self.pps.as_deref()?,
                );
                let info = parse_hevc_sps(sps)?;
                let entry = build_hvc1(width, height, vps, sps, pps)?;
                (entry, format_hevc_codec(&info))
            }
            Format::H264 => {
                let (sps, pps) = (self.sps.as_deref()?, self.pps.as_deref()?);
                if sps.len() < 4 {
                    return None;
                }
                let entry = build_avc1(width, height, sps, pps)?;
                let codec_str = format!("avc1.{:02X}{:02X}{:02X}", sps[1], sps[2], sps[3]);
                (entry, codec_str)
            }
            _ => return None,
        };
        let mut out = Vec::with_capacity(512);
        // ftyp
        let mut ftyp = Vec::new();
        ftyp.extend_from_slice(b"iso5");
        ftyp.extend_from_slice(&512u32.to_be_bytes());
        ftyp.extend_from_slice(b"iso5iso6mp41");
        try_put_box(&mut out, b"ftyp", &ftyp)?;

        // moov
        let mut moov = Vec::new();
        // mvhd (version 0)
        let mut mvhd = vec![0u8; 4]; // version+flags
        mvhd.extend_from_slice(&0u32.to_be_bytes()); // creation_time
        mvhd.extend_from_slice(&0u32.to_be_bytes()); // modification_time
        mvhd.extend_from_slice(&TIMESCALE.to_be_bytes());
        mvhd.extend_from_slice(&0u32.to_be_bytes()); // duration
        mvhd.extend_from_slice(&0x0001_0000u32.to_be_bytes()); // rate 1.0
        mvhd.extend_from_slice(&0x0100u16.to_be_bytes()); // volume 1.0
        mvhd.extend_from_slice(&[0u8; 10]); // reserved
        put_identity_matrix(&mut mvhd);
        mvhd.extend_from_slice(&[0u8; 24]); // pre_defined
        mvhd.extend_from_slice(&2u32.to_be_bytes()); // next_track_ID
        try_put_box(&mut moov, b"mvhd", &mvhd)?;

        // trak
        let mut trak = Vec::new();
        let mut tkhd = vec![0, 0, 0, 3]; // track_enabled | track_in_movie
        tkhd.extend_from_slice(&[0u8; 8]); // creation/mod
        tkhd.extend_from_slice(&1u32.to_be_bytes()); // track_ID
        tkhd.extend_from_slice(&0u32.to_be_bytes()); // reserved
        tkhd.extend_from_slice(&0u32.to_be_bytes()); // duration
        tkhd.extend_from_slice(&[0u8; 8]); // reserved
        tkhd.extend_from_slice(&0u16.to_be_bytes()); // layer
        tkhd.extend_from_slice(&0u16.to_be_bytes()); // alternate_group
        tkhd.extend_from_slice(&0u16.to_be_bytes()); // volume
        tkhd.extend_from_slice(&0u16.to_be_bytes()); // reserved
        put_identity_matrix(&mut tkhd);
        tkhd.extend_from_slice(&(u32::from(width) << 16).to_be_bytes());
        tkhd.extend_from_slice(&(u32::from(height) << 16).to_be_bytes());
        try_put_box(&mut trak, b"tkhd", &tkhd)?;

        // mdia
        let mut mdia = Vec::new();
        let mut mdhd = vec![0u8; 4];
        mdhd.extend_from_slice(&[0u8; 8]);
        mdhd.extend_from_slice(&TIMESCALE.to_be_bytes());
        mdhd.extend_from_slice(&0u32.to_be_bytes());
        mdhd.extend_from_slice(&0x55c4u16.to_be_bytes()); // und language
        mdhd.extend_from_slice(&0u16.to_be_bytes());
        try_put_box(&mut mdia, b"mdhd", &mdhd)?;

        let mut hdlr = vec![0u8; 4];
        hdlr.extend_from_slice(&0u32.to_be_bytes());
        hdlr.extend_from_slice(b"vide");
        hdlr.extend_from_slice(&[0u8; 12]);
        hdlr.extend_from_slice(b"VideoHandler\0");
        try_put_box(&mut mdia, b"hdlr", &hdlr)?;

        // minf -> vmhd + dinf(dref(url)) + stbl(stsd, stts, stsc, stsz, stco)
        let mut minf = Vec::new();
        let mut vmhd = vec![0, 0, 0, 1];
        vmhd.extend_from_slice(&[0u8; 8]);
        try_put_box(&mut minf, b"vmhd", &vmhd)?;

        let mut dinf = Vec::new();
        let mut dref = vec![0u8; 4];
        dref.extend_from_slice(&1u32.to_be_bytes());
        try_put_box(&mut dref, b"url ", &[0, 0, 0, 1])?;
        try_put_box(&mut dinf, b"dref", &dref)?;
        try_put_box(&mut minf, b"dinf", &dinf)?;

        let mut stbl = Vec::new();
        let mut stsd = vec![0u8; 4];
        stsd.extend_from_slice(&1u32.to_be_bytes());
        stsd.extend_from_slice(&sample_entry);
        try_put_box(&mut stbl, b"stsd", &stsd)?;
        try_put_box(&mut stbl, b"stts", &[0u8; 8])?;
        try_put_box(&mut stbl, b"stsc", &[0u8; 8])?;
        try_put_box(&mut stbl, b"stsz", &[0u8; 12])?;
        try_put_box(&mut stbl, b"stco", &[0u8; 8])?;
        try_put_box(&mut minf, b"stbl", &stbl)?;
        try_put_box(&mut mdia, b"minf", &minf)?;
        try_put_box(&mut trak, b"mdia", &mdia)?;
        try_put_box(&mut moov, b"trak", &trak)?;

        // mvex -> trex
        let mut mvex = Vec::new();
        let mut trex = vec![0u8; 4];
        trex.extend_from_slice(&1u32.to_be_bytes()); // track_ID
        trex.extend_from_slice(&1u32.to_be_bytes()); // default_sample_description_index
        trex.extend_from_slice(&self.default_duration.to_be_bytes());
        trex.extend_from_slice(&0u32.to_be_bytes()); // default_sample_size
        trex.extend_from_slice(&0u32.to_be_bytes()); // default_sample_flags
        try_put_box(&mut mvex, b"trex", &trex)?;
        try_put_box(&mut moov, b"mvex", &mvex)?;

        try_put_box(&mut out, b"moov", &moov)?;
        Some((out, codec_string))
    }
}

/// Format an RFC 6381 / ISO/IEC 14496-15 Annex E.3 HEVC codec string from parsed SPS fields.
fn format_hevc_codec(info: &HevcSpsInfo) -> String {
    use std::fmt::Write;
    let profile_space = match (info.profile_byte >> 6) & 0x03 {
        1 => "A",
        2 => "B",
        3 => "C",
        _ => "",
    };
    let tier = if (info.profile_byte & 0x20) != 0 {
        'H'
    } else {
        'L'
    };
    let profile_idc = info.profile_byte & 0x1f;
    let compat_reversed = info.compat_flags.reverse_bits();
    let mut codec = format!(
        "hvc1.{profile_space}{profile_idc}.{compat_reversed:X}.{tier}{}",
        info.level_idc
    );
    let mut last_nonzero = info.constraint_flags.len();
    while last_nonzero > 0 && info.constraint_flags[last_nonzero - 1] == 0 {
        last_nonzero -= 1;
    }
    for &byte in &info.constraint_flags[..last_nonzero] {
        let _ = write!(&mut codec, ".{byte:02X}");
    }
    codec
}

fn split_annex_b(data: &[u8]) -> Vec<&[u8]> {
    let mut starts = Vec::new();
    let mut i = 0;
    while i + 3 <= data.len() {
        if data[i] == 0 && data[i + 1] == 0 {
            if data[i + 2] == 1 {
                starts.push((i, i + 3));
                i += 3;
                continue;
            }
            if i + 4 <= data.len() && data[i + 2] == 0 && data[i + 3] == 1 {
                starts.push((i, i + 4));
                i += 4;
                continue;
            }
        }
        i += 1;
    }
    let mut nalus = Vec::with_capacity(starts.len());
    for idx in 0..starts.len() {
        let (_, payload_start) = starts[idx];
        let end = starts.get(idx + 1).map_or(data.len(), |&(s, _)| s);
        if payload_start < end {
            nalus.push(&data[payload_start..end]);
        }
    }
    nalus
}

fn build_visual_entry(
    kind: &[u8; 4],
    width: u16,
    height: u16,
    config_box: &[u8],
) -> Option<Vec<u8>> {
    let mut body = vec![0u8; 6]; // reserved
    body.extend_from_slice(&1u16.to_be_bytes()); // data_reference_index
    body.extend_from_slice(&[0u8; 16]); // pre_defined + reserved
    body.extend_from_slice(&width.to_be_bytes());
    body.extend_from_slice(&height.to_be_bytes());
    body.extend_from_slice(&0x0048_0000u32.to_be_bytes()); // 72 dpi
    body.extend_from_slice(&0x0048_0000u32.to_be_bytes());
    body.extend_from_slice(&0u32.to_be_bytes());
    body.extend_from_slice(&1u16.to_be_bytes()); // frame_count
    body.extend_from_slice(&[0u8; 32]); // compressorname
    body.extend_from_slice(&0x0018u16.to_be_bytes()); // depth 24
    body.extend_from_slice(&0xffffu16.to_be_bytes()); // pre_defined -1
    body.extend_from_slice(config_box);
    let mut out = Vec::new();
    try_put_box(&mut out, kind, &body)?;
    Some(out)
}

fn build_avc1(width: u16, height: u16, sps: &[u8], pps: &[u8]) -> Option<Vec<u8>> {
    if sps.len() < 4 || pps.is_empty() {
        return None;
    }
    let sps_len = u16::try_from(sps.len()).ok()?;
    let pps_len = u16::try_from(pps.len()).ok()?;
    let mut avcc = vec![1, sps[1], sps[2], sps[3], 0xff, 0xe1];
    avcc.extend_from_slice(&sps_len.to_be_bytes());
    avcc.extend_from_slice(sps);
    avcc.push(1);
    avcc.extend_from_slice(&pps_len.to_be_bytes());
    avcc.extend_from_slice(pps);
    let mut box_buf = Vec::new();
    try_put_box(&mut box_buf, b"avcC", &avcc)?;
    build_visual_entry(b"avc1", width, height, &box_buf)
}

struct HevcSpsInfo {
    profile_byte: u8,
    compat_flags: u32,
    constraint_flags: [u8; 6],
    level_idc: u8,
    chroma_format_idc: u8,
    bit_depth_luma_minus8: u8,
    bit_depth_chroma_minus8: u8,
    num_temporal_layers: u8,
    temporal_id_nested: bool,
}

struct BitReader<'a> {
    data: &'a [u8],
    bit_pos: usize,
}

impl<'a> BitReader<'a> {
    fn new(data: &'a [u8]) -> Self {
        Self { data, bit_pos: 0 }
    }

    fn read_bit(&mut self) -> Option<u8> {
        let byte_idx = self.bit_pos / 8;
        let bit_idx = 7 - (self.bit_pos % 8);
        let byte = *self.data.get(byte_idx)?;
        self.bit_pos += 1;
        Some((byte >> bit_idx) & 1)
    }

    fn read_bits(&mut self, count: usize) -> Option<u64> {
        if count > 64 {
            return None;
        }
        let mut out = 0u64;
        for _ in 0..count {
            out = (out << 1) | u64::from(self.read_bit()?);
        }
        Some(out)
    }

    fn skip_bits(&mut self, count: usize) -> Option<()> {
        let end = self.bit_pos.checked_add(count)?;
        if end > self.data.len().checked_mul(8)? {
            return None;
        }
        self.bit_pos = end;
        Some(())
    }

    fn read_ue(&mut self) -> Option<u32> {
        let mut leading_zeros = 0usize;
        while self.read_bit()? == 0 {
            leading_zeros += 1;
            if leading_zeros > 31 {
                return None;
            }
        }
        if leading_zeros == 0 {
            return Some(0);
        }
        let suffix = self.read_bits(leading_zeros)? as u32;
        ((1u32 << leading_zeros) - 1).checked_add(suffix)
    }
}

fn unescape_rbsp(nal_payload: &[u8]) -> Vec<u8> {
    let mut rbsp = Vec::with_capacity(nal_payload.len());
    let mut i = 0;
    while i < nal_payload.len() {
        if i + 2 < nal_payload.len()
            && nal_payload[i] == 0
            && nal_payload[i + 1] == 0
            && nal_payload[i + 2] == 3
        {
            rbsp.push(0);
            rbsp.push(0);
            i += 3;
        } else {
            rbsp.push(nal_payload[i]);
            i += 1;
        }
    }
    rbsp
}

/// Parse ISO/IEC 23008-2 HEVC SPS NAL unit fields required for an accurate `hvcC` box.
fn parse_hevc_sps(sps: &[u8]) -> Option<HevcSpsInfo> {
    if sps.len() < 3 || ((sps[0] >> 1) & 0x3f) != 33 {
        return None;
    }
    let rbsp = unescape_rbsp(&sps[2..]);
    let mut br = BitReader::new(&rbsp);
    let _vps_id = br.read_bits(4)?;
    // ISO/IEC 23008-2: sps_max_sub_layers_minus1 is in 0..=6 (7 is reserved).
    let max_sub_layers_minus1 = br.read_bits(3)? as u8;
    if max_sub_layers_minus1 > 6 {
        return None;
    }
    let temporal_id_nested = br.read_bit()? != 0;
    let profile_byte = br.read_bits(8)? as u8;
    let compat_flags = br.read_bits(32)? as u32;
    let mut constraint_flags = [0u8; 6];
    for slot in &mut constraint_flags {
        *slot = br.read_bits(8)? as u8;
    }
    let level_idc = br.read_bits(8)? as u8;
    let sub_layers = usize::from(max_sub_layers_minus1);
    let mut sub_profile_present = [false; 7];
    let mut sub_level_present = [false; 7];
    for i in 0..sub_layers {
        sub_profile_present[i] = br.read_bit()? != 0;
        sub_level_present[i] = br.read_bit()? != 0;
    }
    if sub_layers > 0 {
        for _ in sub_layers..8 {
            br.skip_bits(2)?;
        }
    }
    for i in 0..sub_layers {
        if sub_profile_present[i] {
            br.skip_bits(88)?;
        }
        if sub_level_present[i] {
            br.skip_bits(8)?;
        }
    }
    let _sps_id = br.read_ue()?;
    let chroma_format_idc = u8::try_from(br.read_ue()?).ok().filter(|&v| v <= 3)?;
    if chroma_format_idc == 3 {
        br.skip_bits(1)?;
    }
    let _pic_w = br.read_ue()?;
    let _pic_h = br.read_ue()?;
    if br.read_bit()? != 0 {
        for _ in 0..4 {
            let _ = br.read_ue()?;
        }
    }
    let bit_depth_luma_minus8 = u8::try_from(br.read_ue()?).ok().filter(|&v| v <= 7)?;
    let bit_depth_chroma_minus8 = u8::try_from(br.read_ue()?).ok().filter(|&v| v <= 7)?;
    Some(HevcSpsInfo {
        profile_byte,
        compat_flags,
        constraint_flags,
        level_idc,
        chroma_format_idc,
        bit_depth_luma_minus8,
        bit_depth_chroma_minus8,
        num_temporal_layers: max_sub_layers_minus1 + 1,
        temporal_id_nested,
    })
}

fn build_hvc1(width: u16, height: u16, vps: &[u8], sps: &[u8], pps: &[u8]) -> Option<Vec<u8>> {
    if vps.is_empty() || sps.is_empty() || pps.is_empty() {
        return None;
    }
    let vps_len = u16::try_from(vps.len()).ok()?;
    let sps_len = u16::try_from(sps.len()).ok()?;
    let pps_len = u16::try_from(pps.len()).ok()?;
    let info = parse_hevc_sps(sps)?;
    let mut hvcc = Vec::with_capacity(64 + vps.len() + sps.len() + pps.len());
    hvcc.push(1); // configurationVersion
    hvcc.push(info.profile_byte);
    hvcc.extend_from_slice(&info.compat_flags.to_be_bytes());
    hvcc.extend_from_slice(&info.constraint_flags);
    hvcc.push(info.level_idc);
    hvcc.extend_from_slice(&0xf000u16.to_be_bytes()); // min_spatial_segmentation_idc
    hvcc.push(0xfc); // parallelismType
    hvcc.push(0xfc | (info.chroma_format_idc & 0x03));
    hvcc.push(0xf8 | (info.bit_depth_luma_minus8 & 0x07));
    hvcc.push(0xf8 | (info.bit_depth_chroma_minus8 & 0x07));
    hvcc.extend_from_slice(&0u16.to_be_bytes()); // avgFrameRate
    let temporal_byte =
        ((info.num_temporal_layers & 0x07) << 3) | (u8::from(info.temporal_id_nested) << 2) | 0x03; // lengthSizeMinusOne = 3 (4-byte NAL length)
    hvcc.push(temporal_byte);
    hvcc.push(3); // numOfArrays (VPS, SPS, PPS)
    for (nal_type, len, data) in [
        (32u8, vps_len, vps),
        (33u8, sps_len, sps),
        (34u8, pps_len, pps),
    ] {
        hvcc.push(0x80 | nal_type);
        hvcc.extend_from_slice(&1u16.to_be_bytes());
        hvcc.extend_from_slice(&len.to_be_bytes());
        hvcc.extend_from_slice(data);
    }
    let mut box_buf = Vec::new();
    try_put_box(&mut box_buf, b"hvcC", &hvcc)?;
    build_visual_entry(b"hvc1", width, height, &box_buf)
}

fn build_fragment(
    sequence: u32,
    decode_time: u64,
    duration: u32,
    is_idr: bool,
    payload: &[u8],
) -> Option<Vec<u8>> {
    let payload_len = u32::try_from(payload.len()).ok()?;
    let _mdat_size = box_size(payload.len())?;
    let sample_flags: u32 = if is_idr { 0x0200_0000 } else { 0x0101_0000 };
    let mut mfhd = vec![0u8; 4];
    mfhd.extend_from_slice(&sequence.to_be_bytes());

    let mut tfhd = vec![0, 0x02, 0x00, 0x00]; // default-base-is-moof
    tfhd.extend_from_slice(&1u32.to_be_bytes());

    let mut tfdt = vec![1, 0, 0, 0]; // version 1 (64-bit baseMediaDecodeTime)
    tfdt.extend_from_slice(&decode_time.to_be_bytes());

    // trun flags: data-offset-present (0x001) | duration (0x100) | size (0x200) | flags (0x400)
    let mut trun_body = vec![0, 0x00, 0x07, 0x01];
    trun_body.extend_from_slice(&1u32.to_be_bytes()); // sample_count = 1
    let data_offset_pos = trun_body.len();
    trun_body.extend_from_slice(&0i32.to_be_bytes()); // placeholder for data_offset
    trun_body.extend_from_slice(&duration.to_be_bytes());
    trun_body.extend_from_slice(&payload_len.to_be_bytes());
    trun_body.extend_from_slice(&sample_flags.to_be_bytes());

    let mut traf = Vec::new();
    try_put_box(&mut traf, b"tfhd", &tfhd)?;
    try_put_box(&mut traf, b"tfdt", &tfdt)?;
    let trun_offset_in_traf = traf.len();
    try_put_box(&mut traf, b"trun", &trun_body)?;

    let mut moof = Vec::new();
    try_put_box(&mut moof, b"mfhd", &mfhd)?;
    let traf_offset_in_moof = moof.len();
    try_put_box(&mut moof, b"traf", &traf)?;

    let moof_total = 8usize.checked_add(moof.len())?;
    let data_offset = i32::try_from(moof_total.checked_add(8)?).ok()?; // +8 skips mdat header
    let patch_pos = traf_offset_in_moof + 8 + trun_offset_in_traf + 8 + data_offset_pos;
    moof[patch_pos..patch_pos + 4].copy_from_slice(&data_offset.to_be_bytes());

    let mut out = Vec::with_capacity(moof_total.checked_add(8)?.checked_add(payload.len())?);
    try_put_box(&mut out, b"moof", &moof)?;
    try_put_box(&mut out, b"mdat", payload)?;
    Some(out)
}

fn box_size(payload_len: usize) -> Option<u32> {
    payload_len
        .checked_add(8)
        .and_then(|n| u32::try_from(n).ok())
}

fn try_put_box(dst: &mut Vec<u8>, kind: &[u8; 4], payload: &[u8]) -> Option<()> {
    let size = box_size(payload.len())?;
    dst.extend_from_slice(&size.to_be_bytes());
    dst.extend_from_slice(kind);
    dst.extend_from_slice(payload);
    Some(())
}

fn put_identity_matrix(dst: &mut Vec<u8>) {
    for val in [0x0001_0000u32, 0, 0, 0, 0x0001_0000, 0, 0, 0, 0x4000_0000] {
        dst.extend_from_slice(&val.to_be_bytes());
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn synthetic_hevc_sps(profile_idc: u8, level_idc: u8, bit_depth_minus8: u8) -> Vec<u8> {
        // Minimal valid HEVC SPS NAL (type 33):
        // NAL header (2B): 0x42, 0x01
        // RBSP:
        //   vps_id(4)=0, max_sub_layers_minus1(3)=0, temporal_id_nested(1)=1 => 0x01
        //   profile_byte(8): profile_idc
        //   compat_flags(32): 0x6000_0000
        //   constraint_flags(48): [0xb0, 0, 0, 0, 0, 0]
        //   level_idc(8)
        //   Exp-Golomb bit fields packed cleanly:
        //     sps_id=0 (1), chroma_format_idc=1 (010), pic_w=1280 -> skip? Let's encode small ue values:
        //     sps_id=0 ('1'), chroma=1 ('010'), pic_w=0 ('1'), pic_h=0 ('1'), conf_win=0 ('0'),
        //     bit_depth_luma_minus8 (0 -> '1', 2 -> '011'), bit_depth_chroma_minus8 (same)
        let mut nal = vec![0x42, 0x01, 0x01, profile_idc];
        nal.extend_from_slice(&0x6000_0000u32.to_be_bytes());
        nal.extend_from_slice(&[0xb0, 0, 0, 0, 0, 0]);
        nal.push(level_idc);
        let mut bits: Vec<u8> = Vec::new();
        bits.push(1); // sps_id = 0
        bits.extend_from_slice(&[0, 1, 0]); // chroma_format_idc = 1 (4:2:0)
        bits.push(1); // pic_width = 0
        bits.push(1); // pic_height = 0
        bits.push(0); // conformance_window_flag = 0
        for _ in 0..2 {
            if bit_depth_minus8 == 0 {
                bits.push(1); // ue(0)
            } else {
                // ue(2) = 011
                bits.extend_from_slice(&[0, 1, 1]);
            }
        }
        while !bits.len().is_multiple_of(8) {
            bits.push(0);
        }
        for chunk in bits.chunks_exact(8) {
            let mut b = 0u8;
            for &bit in chunk {
                b = (b << 1) | bit;
            }
            nal.push(b);
        }
        nal
    }

    #[test]
    fn muxes_hevc_and_avc_annex_b_into_valid_fmp4_boxes() {
        let mut hevc = LiveFmp4Muxer::new(Format::H265, 1280, 720, (1, 30));
        let sps_main10_l51 = synthetic_hevc_sps(2, 153, 2); // Main10, Level 5.1, 10-bit
        let mut au = Vec::new();
        au.extend_from_slice(&[0, 0, 0, 1, 0x40, 0x01, 0x0c, 0x01]); // VPS (32)
        au.extend_from_slice(&[0, 0, 0, 1]);
        au.extend_from_slice(&sps_main10_l51);
        au.extend_from_slice(&[0, 0, 0, 1, 0x44, 0x01, 0xc0, 0x73]); // PPS (34)
        au.extend_from_slice(&[0, 0, 0, 1, 0x26, 0x01, 0xaf, 0x55]); // IDR (19)
        let frag = hevc.push_annex_b(&au, true).expect("hevc fragment");
        let init = hevc.init_segment().expect("hevc init");
        assert_eq!(
            hevc.rfc6381_codec(),
            Some("hvc1.2.6.L153.B0"),
            "RFC 6381 codec string must derive Main10 Level 5.1 directly from SPS"
        );
        let mut hevc_main = LiveFmp4Muxer::new(Format::H265, 1280, 720, (1, 30));
        let sps_main_l31 = synthetic_hevc_sps(1, 93, 0);
        let mut au_main = Vec::new();
        au_main.extend_from_slice(&[0, 0, 0, 1, 0x40, 0x01, 0x0c, 0x01]);
        au_main.extend_from_slice(&[0, 0, 0, 1]);
        au_main.extend_from_slice(&sps_main_l31);
        au_main.extend_from_slice(&[0, 0, 0, 1, 0x44, 0x01, 0xc0, 0x73]);
        au_main.extend_from_slice(&[0, 0, 0, 1, 0x26, 0x01, 0xaf, 0x55]);
        assert!(hevc_main.push_annex_b(&au_main, true).is_some());
        assert_eq!(hevc_main.rfc6381_codec(), Some("hvc1.1.6.L93.B0"));
        assert_eq!(&init[4..8], b"ftyp");
        assert!(
            init.windows(4).any(|w| w == b"hvc1"),
            "out-of-band hvcC samples must use hvc1 box"
        );
        let hvcc_pos = init
            .windows(4)
            .position(|w| w == b"hvcC")
            .expect("hvcC box");
        let hvcc = &init[hvcc_pos + 4..];
        assert_eq!(hvcc[1], 2, "must preserve Main10 profile_idc from SPS");
        assert_eq!(hvcc[12], 153, "must preserve Level 5.1 from SPS");
        assert_eq!(hvcc[16] & 0x03, 1, "chroma 4:2:0");
        assert_eq!(hvcc[17] & 0x07, 2, "10-bit luma depth from SPS");
        assert_eq!(hvcc[18] & 0x07, 2, "10-bit chroma depth from SPS");
        assert_eq!(&frag[4..8], b"moof");
        assert!(frag.windows(4).any(|w| w == b"mdat"));

        // Reject oversized parameter sets (> u16::MAX) instead of truncating length.
        let oversized_pps = vec![0x44u8; usize::from(u16::MAX) + 2];
        assert!(build_hvc1(1280, 720, &[0x40, 0x01], &sps_main10_l51, &oversized_pps).is_none());

        // Reject ISO/IEC 23008-2 reserved sps_max_sub_layers_minus1 == 7.
        let mut reserved_sublayers_sps = synthetic_hevc_sps(2, 153, 2);
        reserved_sublayers_sps[2] = (7 << 1) | 1; // vps_id=0, max_sub_layers_minus1=7, nested=1
        assert!(parse_hevc_sps(&reserved_sublayers_sps).is_none());
        assert!(
            build_hvc1(
                1280,
                720,
                &[0x40, 0x01],
                &reserved_sublayers_sps,
                &[0x44, 0x01]
            )
            .is_none()
        );

        // Reject box sizes that cannot fit in a 32-bit ISO-BMFF box length.
        assert!(box_size(u32::MAX as usize - 8).is_some());
        assert!(box_size(u32::MAX as usize - 7).is_none());

        let mut avc = LiveFmp4Muxer::new(Format::H264, 1280, 720, (1, 30));
        let mut au264 = Vec::new();
        au264.extend_from_slice(&[0, 0, 0, 1, 0x67, 0x42, 0xc0, 0x1f]); // SPS (7)
        au264.extend_from_slice(&[0, 0, 0, 1, 0x68, 0xce, 0x38, 0x80]); // PPS (8)
        au264.extend_from_slice(&[0, 0, 0, 1, 0x65, 0x88, 0x84, 0x00]); // IDR (5)
        let frag264 = avc.push_annex_b(&au264, true).expect("avc fragment");
        let init264 = avc.init_segment().expect("avc init").to_vec();
        assert!(init264.windows(4).any(|w| w == b"avcC"));
        assert_eq!(&frag264[4..8], b"moof");
        assert_eq!(avc.init_generation(), 1);
        assert_eq!(avc.rfc6381_codec(), Some("avc1.42C01F"));

        // Dynamic SPS change on same connection rebuilds init segment and updates RFC 6381 codec.
        let mut au264_new = Vec::new();
        au264_new.extend_from_slice(&[0, 0, 0, 1, 0x67, 0x64, 0x00, 0x28]); // High L4.0 SPS
        au264_new.extend_from_slice(&[0, 0, 0, 1, 0x68, 0xce, 0x38, 0x80]);
        au264_new.extend_from_slice(&[0, 0, 0, 1, 0x65, 0x88, 0x84, 0x00]);
        assert!(avc.push_annex_b(&au264_new, true).is_some());
        assert_eq!(avc.init_generation(), 2);
        assert_eq!(avc.rfc6381_codec(), Some("avc1.640028"));
        assert_ne!(avc.init_segment().unwrap(), init264.as_slice());

        // Dynamic HEVC SPS change on same connection also updates init segment and codec string.
        assert_eq!(hevc.init_generation(), 1);
        let init_hevc_v1 = hevc.init_segment().unwrap().to_vec();
        let mut au_hevc_new = Vec::new();
        au_hevc_new.extend_from_slice(&[0, 0, 0, 1, 0x40, 0x01, 0x0c, 0x01]);
        au_hevc_new.extend_from_slice(&[0, 0, 0, 1]);
        au_hevc_new.extend_from_slice(&synthetic_hevc_sps(1, 93, 0));
        au_hevc_new.extend_from_slice(&[0, 0, 0, 1, 0x44, 0x01, 0xc0, 0x73]);
        au_hevc_new.extend_from_slice(&[0, 0, 0, 1, 0x26, 0x01, 0xaf, 0x55]);
        assert!(hevc.push_annex_b(&au_hevc_new, true).is_some());
        assert_eq!(hevc.init_generation(), 2);
        assert_eq!(hevc.rfc6381_codec(), Some("hvc1.1.6.L93.B0"));
        assert_ne!(hevc.init_segment().unwrap(), init_hevc_v1.as_slice());
    }
}
