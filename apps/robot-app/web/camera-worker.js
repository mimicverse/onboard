/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

/**
 * Off-main-thread head-camera frame fetcher and NV12/JPEG decoder worker.
 */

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

function createFrameSignal(controller) {
  if (typeof AbortSignal !== "undefined" && typeof AbortSignal.timeout === "function") {
    const timeoutSignal = AbortSignal.timeout(FRAME_REQUEST_TIMEOUT_MS);
    if (typeof AbortSignal.any === "function") {
      return AbortSignal.any([controller.signal, timeoutSignal]);
    }
  }
  return controller.signal;
}

self.onmessage = ({ data: { canvas, consoleInstance, mediaOrigin, sessionGen: initialSessionGen } }) => {
  const context = canvas.getContext("2d", { alpha: false });
  let frameKey = "";
  let paused = false;
  let sessionGen = Number(initialSessionGen ?? 0);
  let activeAbort = null;
  let timer;
  let active = false;
  let imageData;

  const isStale = (myGen) => paused || myGen !== sessionGen;

  async function update() {
    if (paused || active) return;
    active = true;
    const myGen = sessionGen;
    const controller = new AbortController();
    activeAbort = controller;
    let refresh = true;
    const started = performance.now();
    try {
      const response = await fetch(`${mediaOrigin}/api/media/camera`, {
        credentials: "same-origin",
        cache: "no-store",
        headers: { "X-Console-Instance": consoleInstance },
        signal: createFrameSignal(controller),
      });
      if (isStale(myGen)) return;
      if (response.headers.get("X-Console-Changed") === "true") {
        refresh = false;
        postMessage({ consoleChanged: true, sessionGen: myGen });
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
        postMessage({
          metadataOnly: true,
          fmp4: true,
          decoded: false,
          format,
          sequence: seq,
          received,
          binding,
          width,
          height,
          sessionGen: myGen,
        });
        return;
      }
      const contentType = response.headers.get("Content-Type") ?? "";
      const isJpeg = contentType === "image/jpeg";
      const isNv12 = contentType === "application/octet-stream" && format === "NV12";
      if (!response.ok || (!isJpeg && !isNv12)) {
        throw new Error(`HTTP ${response.status}`);
      }
      const key = `${binding}:${seq}:${received}`;
      if (frameKey === key) {
        await response.arrayBuffer();
        return;
      }
      if (!width || !height) throw new Error("Invalid negotiated camera dimensions");
      if (isJpeg) {
        const blob = await response.blob();
        if (isStale(myGen)) return;
        const bitmap = await createImageBitmap(blob);
        try {
          if (isStale(myGen)) return;
          if (bitmap.width !== width || bitmap.height !== height) {
            throw new Error("Invalid JPEG frame dimensions");
          }
          if (canvas.width !== width || canvas.height !== height) {
            canvas.width = width;
            canvas.height = height;
            imageData = undefined;
          }
          context.drawImage(bitmap, 0, 0);
        } finally {
          bitmap.close();
        }
      } else {
        const bytes = new Uint8Array(await response.arrayBuffer());
        if (isStale(myGen)) return;
        const minLen = Math.max(stride, width) * height + Math.max(stride, width) * (height >> 1);
        if (bytes.length < minLen) throw new Error("Truncated NV12 frame");
        if (canvas.width !== width || canvas.height !== height) {
          canvas.width = width;
          canvas.height = height;
          imageData = undefined;
        }
        if (!imageData || imageData.width !== width || imageData.height !== height) {
          imageData = context.createImageData(width, height);
        }
        decodeNv12ToRgba(bytes, width, height, stride, imageData.data);
        context.putImageData(imageData, 0, 0);
      }
      if (isStale(myGen)) return;
      frameKey = key;
      postMessage({ decoded: true, format, sequence: seq, received, binding, width, height, sessionGen: myGen });
    } catch (err) {
      if (isStale(myGen) || (controller.signal.aborted && err?.name === "AbortError")) {
        return;
      }
      frameKey = "";
      context?.clearRect(0, 0, canvas.width, canvas.height);
      postMessage({ error: err?.message || "No frame", sessionGen: myGen });
    } finally {
      if (activeAbort === controller) activeAbort = null;
      active = false;
      if (refresh && !paused && myGen === sessionGen) {
        timer = setTimeout(update, Math.max(16, FRAME_PACE_MS - (performance.now() - started)));
      } else if (!paused && myGen !== sessionGen) {
        void update();
      }
    }
  }

  self.onmessage = ({ data }) => {
    if (typeof data?.paused !== "boolean") return;
    sessionGen = typeof data.sessionGen === "number" ? data.sessionGen : sessionGen + 1;
    paused = data.paused;
    clearTimeout(timer);
    timer = undefined;
    if (paused) {
      activeAbort?.abort();
      activeAbort = null;
      frameKey = "";
      context?.clearRect(0, 0, canvas.width, canvas.height);
    } else {
      void update();
    }
  };
  update();
};
