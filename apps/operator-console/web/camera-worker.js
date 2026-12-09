/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

import { JPEG_QUALITY, scaledFrameSize } from "/js/frame.js";

const FRAME_REQUEST_TIMEOUT_MS = 2000;

self.onmessage = ({ data: { canvas, consoleInstance, mediaOrigin } }) => {
  const context = canvas.getContext("2d", { alpha: false });
  let frameKey = "";
  let rgba;
  async function update() {
    let refresh = true;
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
      if (!response.ok) throw new Error("No current frame");
      const width = Number(response.headers.get("X-Camera-Width"));
      const height = Number(response.headers.get("X-Camera-Height"));
      const stride = Number(response.headers.get("X-Camera-Stride"));
      const seq = response.headers.get("X-Camera-Sequence");
      const received = response.headers.get("X-Camera-Received-Ns");
      const binding = response.headers.get("X-Camera-Binding");
      const key = `${binding}:${seq}:${received}`;
      if (frameKey === key) {
        await response.body?.cancel();
        return;
      }
      if (response.headers.get("Content-Type") === "image/jpeg") {
        if (!width || !height) throw new Error("Invalid negotiated MJPEG dimensions");
        const bitmap = await createImageBitmap(await response.blob());
        try {
          if (bitmap.width !== width || bitmap.height !== height) {
            throw new Error("Invalid MJPEG frame dimensions");
          }
          if (canvas.width !== width || canvas.height !== height) {
            canvas.width = width;
            canvas.height = height;
          }
          context.drawImage(bitmap, 0, 0);
        } finally {
          bitmap.close();
        }
        frameKey = key;
        postMessage({ sequence: seq, received, binding, width, height });
        return;
      }
      const pixels = new Uint8Array(await response.arrayBuffer());
      if (!width || !height || !stride || stride < width || pixels.length < stride * height * 1.5) {
        throw new Error("Invalid NV12 frame");
      }
      if (!rgba || canvas.width !== width || canvas.height !== height) {
        canvas.width = width;
        canvas.height = height;
        rgba = context.createImageData(width, height);
      }
      const chroma = stride * height;
      for (let y = 0, offset = 0; y < height; y++) {
        const yRow = y * stride;
        const uvRow = chroma + (y >> 1) * stride;
        for (let x = 0; x < width; x++, offset += 4) {
          const luma = 1.164 * (pixels[yRow + x] - 16);
          const u = pixels[uvRow + (x & ~1)] - 128;
          const v = pixels[uvRow + (x & ~1) + 1] - 128;
          rgba.data[offset] = luma + 1.596 * v;
          rgba.data[offset + 1] = luma - 0.392 * u - 0.813 * v;
          rgba.data[offset + 2] = luma + 2.017 * u;
          rgba.data[offset + 3] = 255;
        }
      }
      context.putImageData(rgba, 0, 0);
      frameKey = key;
      postMessage({ sequence: seq, received, binding, width, height });
    } catch {
      frameKey = "";
      context?.clearRect(0, 0, canvas.width, canvas.height);
      postMessage({});
    } finally {
      if (refresh) setTimeout(update, 100);
    }
  }
  // Sample the worker's decoded frame. The transferred canvas placeholder in
  // the document can still display an older frame when its metadata arrives.
  self.onmessage = async ({ data: { previousFrame, reply } }) => {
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
