/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

import { JPEG_QUALITY, scaledFrameSize } from "/js/frame.js";

const FRAME_REQUEST_TIMEOUT_MS = 5000;
const FRAME_PACE_MS = 100;

function decodeNv12ToRgba(nv12, width, height, stride, rgba) {
  const yStride = stride >= width ? stride : width;
  const uvOffset = yStride * height;
  for (let row = 0; row < height; row++) {
    const yRow = row * yStride;
    const uvRow = uvOffset + (row >> 1) * yStride;
    const outRow = row * width * 4;
    for (let col = 0; col < width; col++) {
      const y = nv12[yRow + col] - 16;
      const uvIdx = uvRow + (col & ~1);
      const u = (nv12[uvIdx] ?? 128) - 128;
      const v = (nv12[uvIdx + 1] ?? 128) - 128;
      const c = y < 0 ? 0 : y * 298;
      const out = outRow + col * 4;
      rgba[out] = Math.max(0, Math.min(255, (c + 409 * v + 128) >> 8));
      rgba[out + 1] = Math.max(0, Math.min(255, (c - 100 * u - 208 * v + 128) >> 8));
      rgba[out + 2] = Math.max(0, Math.min(255, (c + 516 * u + 128) >> 8));
      rgba[out + 3] = 255;
    }
  }
}

self.onmessage = ({ data: { canvas, consoleInstance, mediaOrigin } }) => {
  const context = canvas.getContext("2d", { alpha: false });
  let frameKey = "";
  let paused = false;
  let timer;
  let active = false;
  let imageData;

  async function update() {
    if (paused || active) return;
    active = true;
    let refresh = true;
    const started = performance.now();
    try {
      const response = await fetch(`${mediaOrigin}/api/media/camera`, {
        headers: { "X-Console-Instance": consoleInstance },
        signal: AbortSignal.timeout(FRAME_REQUEST_TIMEOUT_MS),
      });
      if (response.headers.get("X-Console-Changed") === "true") {
        refresh = false;
        postMessage({ consoleChanged: true });
        return;
      }
      const format = response.headers.get("X-Camera-Format") ?? "";
      const width = Number(response.headers.get("X-Camera-Width"));
      const height = Number(response.headers.get("X-Camera-Height"));
      const stride = Number(response.headers.get("X-Camera-Stride") || width);
      const seq = response.headers.get("X-Camera-Sequence");
      const received = response.headers.get("X-Camera-Received-Ns");
      const binding = response.headers.get("X-Camera-Binding");
      if (response.status === 204 && (format === "H264" || format === "H265" || format === "HEVC")) {
        refresh = false;
        postMessage({ fmp4: true, format, sequence: seq, received, binding, width, height });
        return;
      }
      const contentType = response.headers.get("Content-Type") ?? "";
      const isJpeg = contentType === "image/jpeg";
      const isNv12 = contentType === "application/octet-stream" && format === "NV12";
      if (!response.ok || (!isJpeg && !isNv12)) {
        throw new Error("No current camera frame");
      }
      const key = `${binding}:${seq}:${received}`;
      if (frameKey === key) {
        await response.arrayBuffer();
        return;
      }
      if (!width || !height) throw new Error("Invalid negotiated camera dimensions");
      if (canvas.width !== width || canvas.height !== height) {
        canvas.width = width;
        canvas.height = height;
        imageData = undefined;
      }
      if (isJpeg) {
        const bitmap = await createImageBitmap(await response.blob());
        try {
          if (bitmap.width !== width || bitmap.height !== height) {
            throw new Error("Invalid JPEG frame dimensions");
          }
          context.drawImage(bitmap, 0, 0);
        } finally {
          bitmap.close();
        }
      } else {
        const bytes = new Uint8Array(await response.arrayBuffer());
        const minLen = Math.max(stride, width) * height + Math.max(stride, width) * (height >> 1);
        if (bytes.length < minLen) throw new Error("Truncated NV12 frame");
        if (!imageData || imageData.width !== width || imageData.height !== height) {
          imageData = context.createImageData(width, height);
        }
        decodeNv12ToRgba(bytes, width, height, stride, imageData.data);
        context.putImageData(imageData, 0, 0);
      }
      frameKey = key;
      postMessage({ format, sequence: seq, received, binding, width, height });
    } catch {
      frameKey = "";
      context?.clearRect(0, 0, canvas.width, canvas.height);
      postMessage({});
    } finally {
      active = false;
      if (refresh && !paused) {
        timer = setTimeout(update, Math.max(16, FRAME_PACE_MS - (performance.now() - started)));
      }
    }
  }

  // Sample the worker's decoded frame. The transferred canvas placeholder in
  // the document can still display an older frame when its metadata arrives.
  self.onmessage = async ({ data }) => {
    if (typeof data.paused === "boolean") {
      paused = data.paused;
      clearTimeout(timer);
      timer = undefined;
      if (!paused) void update();
      return;
    }
    const { previousFrame, reply } = data;
    const key = frameKey;
    let image;
    try {
      if (key && key !== previousFrame) {
        const { width, height } = scaledFrameSize(canvas.width, canvas.height);
        const copy = new OffscreenCanvas(width, height);
        copy.getContext("2d", { alpha: false }).drawImage(canvas, 0, 0, width, height);
        const jpeg = await copy.convertToBlob({ type: "image/jpeg", quality: JPEG_QUALITY });
        if (frameKey) image = { key, jpeg };
      }
    } catch {
      // Sampling is optional; the preview keeps displaying frames.
    }
    reply.postMessage(image);
    reply.close();
  };
  update();
};
