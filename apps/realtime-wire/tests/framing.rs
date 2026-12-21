// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Framing tests for `onboard-realtime-wire` (`ONBRTS04`).

use onboard_realtime_wire::{
    FRAME_CLIENT_JSON, FRAME_CLIENT_PCM16, STREAM_MAX_FRAME_BYTES, STREAM_VERSION,
    StreamFrameDecoder, VERSION, encode_stream_header,
};

#[test]
fn roundtrips_split_frames_and_rejects_oversized_header() {
    assert_eq!(VERSION.as_bytes(), STREAM_VERSION);
    assert!(encode_stream_header(FRAME_CLIENT_JSON, STREAM_MAX_FRAME_BYTES + 1).is_none());

    let mut wire = Vec::new();
    let a = b"{\"type\":\"session.update\"}";
    let b = [1u8, 2, 3, 4];
    wire.extend_from_slice(&encode_stream_header(FRAME_CLIENT_JSON, a.len()).unwrap());
    wire.extend_from_slice(a);
    wire.extend_from_slice(&encode_stream_header(FRAME_CLIENT_PCM16, b.len()).unwrap());
    wire.extend_from_slice(&b);

    let mut dec = StreamFrameDecoder::new();
    let mut out = Vec::new();
    for chunk in wire.chunks(3) {
        dec.push(chunk);
        while let Some(frame) = dec.next_frame().unwrap() {
            out.push(frame);
        }
    }
    assert_eq!(
        out,
        vec![
            (FRAME_CLIENT_JSON, a.to_vec()),
            (FRAME_CLIENT_PCM16, b.to_vec()),
        ]
    );
}
