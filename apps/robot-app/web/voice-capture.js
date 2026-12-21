/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

/**
 * AudioWorklet processor capturing microphone audio into fixed-size PCM16 chunks.
 */

class VoiceCapture extends AudioWorkletProcessor {
  constructor(options) {
    super();
    const chunkBytes = Number(options?.processorOptions?.chunkBytes);
    if (!Number.isInteger(chunkBytes) || chunkBytes <= 0 || chunkBytes % 2 !== 0) {
      throw new RangeError("onboard-voice-capture requires positive even processorOptions.chunkBytes");
    }
    this.chunkBytes = chunkBytes;
    this.bytes = new ArrayBuffer(this.chunkBytes);
    this.view = new DataView(this.bytes);
    this.offset = 0;
    this.active = false;
    this.port.onmessage = ({ data }) => {
      this.active = data === true;
      this.offset = 0;
    };
  }

  process(inputs) {
    if (!this.active) return true;
    for (const value of inputs[0]?.[0] ?? []) {
      const sample = Math.max(-1, Math.min(1, value));
      this.view.setInt16(this.offset, sample < 0 ? sample * 32768 : sample * 32767, true);
      this.offset += 2;
      if (this.offset === this.bytes.byteLength) {
        this.port.postMessage(this.bytes, [this.bytes]);
        this.bytes = new ArrayBuffer(this.chunkBytes);
        this.view = new DataView(this.bytes);
        this.offset = 0;
      }
    }
    return true;
  }
}

registerProcessor("onboard-voice-capture", VoiceCapture);
