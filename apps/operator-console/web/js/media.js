/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

import {
  BROWSER_READ_TIMEOUT_MS,
  call,
  consoleFetch,
  consoleInstance,
  element,
  formatMeasurement,
  isConsoleChanged,
  setText,
  showConsoleRestart,
} from "./api.js";
import { services } from "./bus.js";

const TACTILE_REFRESH_MS = 500;

// Physical 3x4 capacitive electrode arrangement (chest & back touch pads).
export const TOUCH_PAD_3X4_LAYOUT = Object.freeze([
  Object.freeze([10, 11, 0, 1]),
  Object.freeze([9, 8, 3, 2]),
  Object.freeze([7, 6, 5, 4]),
]);

export function touchElectrodeOrder(count) {
  if (count === 12) return TOUCH_PAD_3X4_LAYOUT.flat();
  return Array.from({ length: Math.max(0, count) }, (_, idx) => idx);
}

export function touchHeatLevel(delta, pressed = false) {
  let level = 0;
  if (Number.isFinite(delta) && delta > 0) {
    if (delta >= 40) level = 5;
    else if (delta >= 24) level = 4;
    else if (delta >= 12) level = 3;
    else if (delta >= 6) level = 2;
    else if (delta >= 3) level = 1;
  }
  return pressed ? Math.max(4, level) : level;
}

export function buildTouchHeatmapCells(container, count) {
  const cells = new Map();
  container.replaceChildren();
  for (const idx of touchElectrodeOrder(count)) {
    const cell = document.createElement("div");
    cell.className = "touch-cell";
    cell.dataset.electrode = String(idx);
    cell.dataset.heat = "0";
    cell.textContent = `E${idx}`;
    container.append(cell);
    cells.set(idx, cell);
  }
  return cells;
}

function syncTextList(list, rows) {
  while (list.children.length > rows.length) {
    list.lastElementChild.remove();
  }
  for (let index = 0; index < rows.length; index++) {
    let item = list.children[index];
    if (!item) {
      item = document.createElement("li");
      list.append(item);
    }
    if (item.textContent !== rows[index]) item.textContent = rows[index];
  }
}

function showPreviewState(status, text, state) {
  status.dataset.state = state;
  if (status.textContent !== text) status.textContent = text;
  status.hidden = !text;
}

const FMP4_RECONNECT_EOF_MS = 150;
const FMP4_RECONNECT_ERR_MIN_MS = 400;
const FMP4_RECONNECT_ERR_MAX_MS = 2000;

function sleepAbortable(ms, signal) {
  return new Promise((resolve) => {
    if (signal.aborted) {
      resolve();
      return;
    }
    const onAbort = () => {
      clearTimeout(timer);
      resolve();
    };
    const timer = setTimeout(() => {
      signal.removeEventListener("abort", onAbort);
      resolve();
    }, ms);
    signal.addEventListener("abort", onAbort, { once: true });
  });
}

/**
 * Play a single fMP4 MSE HTTP stream attempt and automatically re-fetch + re-initialize
 * `MediaSource` / `SourceBuffer` whenever the server ends the stream (for example after a
 * same-connection HEVC/AVC SPS codec change) or a transient read interruption occurs.
 */
export async function runFmp4ReconnectLoop({
  signal,
  shouldStop = () => false,
  format,
  fetchStream,
  attachMediaSource,
  detachMediaSource,
  isTypeSupported,
  onState,
  eofDelayMs = FMP4_RECONNECT_EOF_MS,
  errMinDelayMs = FMP4_RECONNECT_ERR_MIN_MS,
  errMaxDelayMs = FMP4_RECONNECT_ERR_MAX_MS,
}) {
  let errBackoffMs = errMinDelayMs;
  while (!signal.aborted && !shouldStop()) {
    let resp;
    try {
      resp = await fetchStream(signal);
    } catch {
      if (signal.aborted || shouldStop()) return;
      onState("Reconnecting hardware video…", "stale");
      await sleepAbortable(errBackoffMs, signal);
      errBackoffMs = Math.min(errBackoffMs * 2, errMaxDelayMs);
      continue;
    }
    if (signal.aborted || shouldStop()) return;
    if (!resp?.ok || !resp.body) {
      onState("Hardware video stream unavailable", "unavailable");
      return;
    }
    const serverCodec = resp.headers?.get?.("X-Camera-Codec")?.trim();
    if (!serverCodec) {
      onState(`Missing SPS codec metadata for ${format} MSE`, "unavailable");
      return;
    }
    const mime = `video/mp4; codecs="${serverCodec}"`;
    if (!isTypeSupported(mime)) {
      onState(`Browser does not support ${format} (${serverCodec}) MSE`, "unavailable");
      return;
    }
    let receivedChunk = false;
    let outcome = "eof";
    try {
      outcome = await attachMediaSource(mime, resp.body, {
        onFirstChunk: () => {
          receivedChunk = true;
          errBackoffMs = errMinDelayMs;
        },
        onLive: () => onState(`Live (${format})`, "available"),
      });
    } catch {
      outcome = "error";
    } finally {
      detachMediaSource();
    }
    if (signal.aborted || shouldStop()) return;
    if (outcome === "unsupported") {
      onState("MSE buffer init failed", "unavailable");
      return;
    }
    onState(
      outcome === "eof" ? "Reinitializing hardware video…" : "Hardware video interrupted",
      "stale",
    );
    const delayMs = outcome === "eof" && receivedChunk ? eofDelayMs : errBackoffMs;
    if (outcome !== "eof" || !receivedChunk) {
      errBackoffMs = Math.min(errBackoffMs * 2, errMaxDelayMs);
    }
    await sleepAbortable(delayMs, signal);
  }
}

function initRemoteCameras(cameraStoppers) {
  for (const source of document.querySelectorAll("[data-preview-origin]")) {
    const panel = source.dataset.previewPanel ? element(source.dataset.previewPanel) : source;
    const mirroredStatus = panel !== source ? element("camera-source-status") : undefined;
    let worker;
    let fmp4Controller;
    let fmp4ObjectUrl;
    let healthTimer;
    let healthAbort;
    let healthGen = 0;
    let previewActive = false;
    let activeFmp4Format;
    const pendingSamples = new Set();
    const cameraToggle = panel.querySelector("button");
    const status = panel.querySelector('[role="status"]');
    const sample = source.querySelector('[id$="-sample"]');
    const origin = source.dataset.previewOrigin || "";
    const videoEl = mirroredStatus ? element("camera-video") : null;

    function detachFmp4Element() {
      if (videoEl) {
        videoEl.pause();
        videoEl.removeAttribute("src");
        videoEl.load();
        videoEl.hidden = true;
      }
      if (fmp4ObjectUrl) {
        URL.revokeObjectURL(fmp4ObjectUrl);
        fmp4ObjectUrl = undefined;
      }
    }

    function stopFmp4() {
      if (fmp4Controller) {
        fmp4Controller.abort();
        fmp4Controller = undefined;
      }
      detachFmp4Element();
    }

    function stopHealthPoll() {
      ++healthGen;
      if (healthTimer !== undefined) {
        clearTimeout(healthTimer);
        healthTimer = undefined;
      }
      if (healthAbort) {
        healthAbort.abort();
        healthAbort = undefined;
      }
    }

    function startHealthPoll() {
      if (!mirroredStatus || (!worker && !fmp4Controller) || document.hidden || isConsoleChanged()) {
        stopHealthPoll();
        return;
      }
      stopHealthPoll();
      const gen = healthGen;
      void pollCameraHealth(gen);
    }

    async function pollCameraHealth(gen) {
      if (
        gen !== healthGen ||
        !mirroredStatus ||
        (!worker && !fmp4Controller) ||
        document.hidden ||
        isConsoleChanged()
      ) {
        return;
      }
      const controller = new AbortController();
      healthAbort = controller;
      try {
        const { status: code, value } = await call(`${origin}/api/media/camera/health`, {
          signal: AbortSignal.any([
            controller.signal,
            AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS),
          ]),
        });
        if (gen !== healthGen || controller.signal.aborted) return;
        if (code === 200 && value?.connected && sample) {
          sample.hidden = false;
          sample.textContent = `${value.codec ?? ""} · ${value.width}×${value.height} · ${value.fps} fps · ${value.bitrate_kbps} kbps · drops ${value.dropped_total}`;
        } else if (sample) {
          sample.hidden = true;
          sample.textContent = "";
        }
      } catch {
        // Health telemetry is best-effort; clear stale metrics when unreachable.
        if (gen === healthGen && !controller.signal.aborted && sample) {
          sample.hidden = true;
          sample.textContent = "";
        }
      } finally {
        if (healthAbort === controller) healthAbort = undefined;
        if (
          gen === healthGen &&
          (worker || fmp4Controller) &&
          !document.hidden &&
          !isConsoleChanged()
        ) {
          healthTimer = setTimeout(() => {
            healthTimer = undefined;
            void pollCameraHealth(gen);
          }, 2000);
        }
      }
    }

    async function startFmp4Stream(format) {
      if (!videoEl || typeof MediaSource === "undefined") {
        showState("Browser lacks MediaSource for hardware video", "unavailable");
        return;
      }
      stopFmp4();
      const controller = new AbortController();
      fmp4Controller = controller;
      await runFmp4ReconnectLoop({
        signal: controller.signal,
        shouldStop: () => fmp4Controller !== controller || document.hidden || isConsoleChanged(),
        format,
        fetchStream: (signal) =>
          consoleFetch(
            `/api/media/camera/video.mp4?instance=${encodeURIComponent(consoleInstance)}`,
            { signal },
          ),
        isTypeSupported: (mime) => MediaSource.isTypeSupported(mime),
        onState: (text, state) => {
          if (!controller.signal.aborted && fmp4Controller === controller) {
            showState(text, state);
          }
        },
        detachMediaSource: () => detachFmp4Element(),
        attachMediaSource: (mime, body, { onFirstChunk, onLive }) =>
          new Promise((resolve) => {
            const mediaSource = new MediaSource();
            fmp4ObjectUrl = URL.createObjectURL(mediaSource);
            videoEl.src = fmp4ObjectUrl;
            videoEl.hidden = false;
            const onAbort = () => resolve("aborted");
            controller.signal.addEventListener("abort", onAbort, { once: true });
            mediaSource.addEventListener(
              "sourceopen",
              async () => {
                let sourceBuffer;
                try {
                  sourceBuffer = mediaSource.addSourceBuffer(mime);
                  sourceBuffer.mode = "segments";
                } catch {
                  controller.signal.removeEventListener("abort", onAbort);
                  resolve("unsupported");
                  return;
                }
                const queue = [];
                let flushing = false;
                const flush = () => {
                  if (
                    flushing ||
                    !queue.length ||
                    sourceBuffer.updating ||
                    controller.signal.aborted
                  ) {
                    return;
                  }
                  flushing = true;
                  try {
                    if (videoEl.buffered.length > 0) {
                      const end = videoEl.buffered.end(videoEl.buffered.length - 1);
                      if (end - videoEl.currentTime > 1.5) videoEl.currentTime = end - 0.1;
                      const start = videoEl.buffered.start(0);
                      if (end - start > 10) {
                        sourceBuffer.remove(start, end - 4);
                        flushing = false;
                        return;
                      }
                    }
                    sourceBuffer.appendBuffer(queue.shift());
                  } catch {
                    flushing = false;
                  }
                };
                sourceBuffer.addEventListener("updateend", () => {
                  flushing = false;
                  flush();
                });
                let result = "eof";
                try {
                  onLive();
                  void videoEl.play().catch(() => {});
                  const reader = body.getReader();
                  for (;;) {
                    const { value, done } = await reader.read();
                    if (done || controller.signal.aborted) break;
                    onFirstChunk();
                    if (queue.length < 32) queue.push(value);
                    flush();
                  }
                } catch {
                  result = "error";
                } finally {
                  controller.signal.removeEventListener("abort", onAbort);
                }
                resolve(controller.signal.aborted ? "aborted" : result);
              },
              { once: true },
            );
          }),
      });
    }

    function showEnabled(enabled) {
      if (mirroredStatus) cameraToggle.setAttribute("aria-pressed", String(enabled));
      else cameraToggle.textContent = enabled ? "Stop preview" : "Start preview";
    }

    function showState(text, state) {
      showPreviewState(status, text, state);
      const sourceStatus = text || "Stopped";
      if (mirroredStatus && mirroredStatus.textContent !== sourceStatus) {
        mirroredStatus.textContent = sourceStatus;
      }
    }

    let previewEpoch = 0;
    let probeController;

    function stopPreview(text = mirroredStatus ? "" : "Stopped", state = "checking") {
      ++previewEpoch;
      previewActive = false;
      activeFmp4Format = undefined;
      probeController?.abort();
      probeController = undefined;
      for (const finish of [...pendingSamples]) finish(undefined);
      stopHealthPoll();
      stopFmp4();
      if (worker) {
        worker.terminate();
        worker = undefined;
        const canvas = panel.querySelector("canvas");
        const next = canvas.cloneNode(false);
        next.hidden = true;
        canvas.replaceWith(next);
      }
      if (sample) {
        sample.hidden = true;
        sample.textContent = "";
      }
      showState(text, state);
      showEnabled(false);
    }
    cameraStoppers.push(stopPreview);

    if (mirroredStatus) {
      services.sampleRobotCamera = (previousFrame, signal) => {
        if (!worker || panel.querySelector("canvas").hidden || signal.aborted) return undefined;
        return new Promise((resolve) => {
          const { port1, port2 } = new MessageChannel();
          const finish = (image) => {
            if (!pendingSamples.delete(finish)) return;
            signal.removeEventListener("abort", abort);
            port1.close();
            resolve(image);
          };
          const abort = () => finish(undefined);
          pendingSamples.add(finish);
          signal.addEventListener("abort", abort, { once: true });
          port1.onmessage = ({ data }) => finish(data);
          worker.postMessage({ previousFrame, reply: port2 }, [port2]);
        });
      };
    }

    cameraToggle.addEventListener("click", async () => {
      if (isConsoleChanged()) {
        stopPreview("Reload this tab to view the camera.", "unavailable");
        return;
      }
      if (previewActive || worker || fmp4Controller) {
        stopPreview();
        return;
      }
      const epoch = ++previewEpoch;
      previewActive = true;
      showState("Connecting", "checking");
      showEnabled(true);
      if (videoEl) {
        const activeProbe = new AbortController();
        probeController = activeProbe;
        try {
          const { status: code, value } = await call(`${origin}/api/media/camera/health`, {
            signal: activeProbe.signal,
            timeoutMs: Math.min(BROWSER_READ_TIMEOUT_MS, 2500),
          });
          if (!previewActive || epoch !== previewEpoch) return;
          if (code === 200 && (value?.codec === "H264" || value?.codec === "H265")) {
            activeFmp4Format = value.codec;
            void startFmp4Stream(value.codec);
            startHealthPoll();
            return;
          }
        } catch {
          if (!previewActive || epoch !== previewEpoch) return;
        } finally {
          if (probeController === activeProbe) probeController = undefined;
        }
      }
      if (!previewActive || epoch !== previewEpoch) return;
      const canvas = panel.querySelector("canvas");
      try {
        worker = new Worker("/camera-worker.js", { type: "module" });
        const current = worker;
        worker.onerror = () => {
          if (worker === current && epoch === previewEpoch) {
            stopPreview("Camera display is unavailable.", "unavailable");
          }
        };
        const surface = canvas.transferControlToOffscreen();
        worker.onmessage = ({ data }) => {
          if (worker !== current || epoch !== previewEpoch) return;
          if (data.consoleChanged) {
            stopPreview("Reload this tab to view the camera.", "unavailable");
            showConsoleRestart();
            return;
          }
          if (data.fmp4 && videoEl) {
            worker.terminate();
            worker = undefined;
            const next = canvas.cloneNode(false);
            next.hidden = true;
            canvas.replaceWith(next);
            activeFmp4Format = data.format;
            void startFmp4Stream(data.format);
            startHealthPoll();
            return;
          }
          canvas.hidden = data.sequence == null;
          showState(
            canvas.hidden ? "No current frame" : "Live",
            canvas.hidden ? "stale" : "available",
          );
          if (sample) {
            sample.hidden = canvas.hidden;
            sample.textContent = canvas.hidden
              ? ""
              : `Frame ${data.sequence} · received ${data.received} ns · ${data.width} × ${data.height} · binding ${data.binding}`;
          }
        };
        worker.postMessage({ canvas: surface, consoleInstance, mediaOrigin: origin }, [surface]);
        startHealthPoll();
      } catch {
        stopPreview("Camera display is unavailable.", "unavailable");
      }
    });

    document.addEventListener("visibilitychange", () => {
      if (worker) {
        worker.postMessage({ paused: document.hidden });
        if (document.hidden) stopHealthPoll();
        else startHealthPoll();
        return;
      }
      if (!previewActive || !activeFmp4Format) return;
      if (document.hidden) {
        stopHealthPoll();
        stopFmp4();
        showState("Paused (tab hidden)", "checking");
      } else if (!isConsoleChanged()) {
        void startFmp4Stream(activeFmp4Format);
        startHealthPoll();
      }
    });
  }
}

function initLocalCamera(cameraStoppers) {
  const localCamera = element("camera-local");
  if (!localCamera) return;

  const permissionTimeoutMs = 15_000;
  const toggle = element("laptop-camera-toggle");
  const status = element("laptop-camera-status");
  let preview;

  const stopLocal = (text = "", state = "checking") => {
    const previous = preview;
    preview = undefined;
    clearTimeout(previous?.timer);
    localCamera.srcObject = null;
    localCamera.hidden = true;
    previous?.stream?.getTracks().forEach((track) => track.stop());
    toggle.setAttribute("aria-pressed", "false");
    showPreviewState(status, text, state);
  };
  cameraStoppers.push(stopLocal);

  toggle.addEventListener("click", async () => {
    if (preview || isConsoleChanged()) {
      if (isConsoleChanged()) stopLocal("Reload this tab to view the camera.", "unavailable");
      else stopLocal();
      return;
    }
    if (!window.isSecureContext) {
      stopLocal(
        "Open the Web Console on localhost or over HTTPS to use this computer’s camera.",
        "unavailable",
      );
      return;
    }
    if (!navigator.mediaDevices?.getUserMedia) {
      stopLocal(
        "Camera access is unavailable in this browser. Try using another browser.",
        "unavailable",
      );
      return;
    }
    const current = {};
    preview = current;
    toggle.setAttribute("aria-pressed", "true");
    showPreviewState(status, "Allow camera access in your browser…", "checking");
    current.timer = setTimeout(() => {
      if (preview === current) {
        stopLocal(
          "Camera permission timed out. Check your browser settings and try again.",
          "unavailable",
        );
      }
    }, permissionTimeoutMs);
    try {
      const stream = await navigator.mediaDevices.getUserMedia({ video: true, audio: false });
      if (preview !== current) {
        stream.getTracks().forEach((track) => track.stop());
        return;
      }
      clearTimeout(current.timer);
      current.stream = stream;
      const [track] = stream.getVideoTracks();
      if (track?.readyState !== "live") throw Error("No usable video track");
      track.addEventListener(
        "ended",
        () => {
          if (preview === current) stopLocal("This computer’s camera disconnected.", "unavailable");
        },
        { once: true },
      );
      localCamera.srcObject = stream;
      showPreviewState(status, "Starting camera video…", "checking");
      current.timer = setTimeout(() => {
        if (preview === current) {
          stopLocal(
            "Camera video did not start. Try starting the preview again.",
            "unavailable",
          );
        }
      }, BROWSER_READ_TIMEOUT_MS);
      await localCamera.play();
      if (preview !== current) return;
      clearTimeout(current.timer);
      localCamera.hidden = false;
      showPreviewState(status, "Preview on", "available");
    } catch (error) {
      if (preview !== current) return;
      const text =
        error.name === "NotAllowedError"
          ? "Camera access was denied. Allow camera access in your browser and select Camera again."
          : "This computer’s camera is unavailable. Check the connection and select Camera again.";
      stopLocal(text, "unavailable");
    }
  });
}

function initTactilePanels() {
  for (const panel of document.querySelectorAll("[data-tactile-origin]")) {
    const status = panel.querySelector('[role="status"]');
    const source = panel.querySelector(".tactile-source");
    const reading = panel.querySelector(".tactile-reading");
    const heatmap = panel.querySelector(".touch-heatmap");
    const samples = panel.querySelector("ul");
    const sampleDetails = panel.querySelector(".sensor-sample");
    const address = panel.dataset.tactileOrigin || "";
    const displayPoints = new Map(
      Object.entries(JSON.parse(panel.dataset.tactilePoints)).map(([index, point]) => [
        Number(index),
        point,
      ]),
    );
    const mask = (value) => `0x${value.toString(16).padStart(4, "0")}`;
    let heatmapCells = new Map();
    let heatmapCount = 0;

    function ensureHeatmap(count, streamTitle) {
      if (!heatmap || count <= 0 || heatmapCount === count) return;
      heatmap.setAttribute("aria-label", `${streamTitle || "Touch"} electrode heatmap`);
      heatmapCells = buildTouchHeatmapCells(heatmap, count);
      heatmapCount = count;
    }

    let refreshTimer;
    let refreshInFlight = false;
    let stopped = false;
    const refresh = async () => {
      if (stopped || refreshInFlight || document.hidden || isConsoleChanged()) return;
      refreshTimer = undefined;
      refreshInFlight = true;
      try {
        const { status: code, value } = await call(`${address}/api/tactile`, {
          signal: AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS),
        });
        if (code !== 200) throw new Error("No current tactile reading");
        const { source: identity, sample } = value;
        let rows;
        if (identity.kind === "pressure") {
          if (heatmap) heatmap.hidden = true;
          const revision = identity.configuration.calibration_revision;
          const voltage = formatMeasurement(sample.mv, " mV");
          const force =
            sample.newtons == null ? undefined : formatMeasurement(sample.newtons, " N");
          reading.textContent = force ?? voltage;
          rows = [
            `Raw ${sample.raw} counts · Scale ${formatMeasurement(sample.mv_per_count, " mV / count")}`,
            voltage,
            force ?? "Force unavailable",
            revision == null ? "Calibration unavailable" : `Calibration ${revision}`,
            `Read ${sample.read_start_ns}–${sample.read_end_ns} source ns`,
          ];
        } else {
          const stateText =
            sample.pressed_mask == null
              ? "Contact state unknown"
              : `Contact mask ${mask(sample.pressed_mask)}`;
          reading.textContent = stateText;
          const strength = sample.strength;
          const keyCodes = identity.configuration.key_codes;
          const electrodes = displayPoints.size
            ? displayPoints
            : new Map(keyCodes.map((_, index) => [index, `Electrode ${index}`]));
          if (heatmap && keyCodes.length > 0) {
            ensureHeatmap(keyCodes.length, identity.stream);
            const deltas = strength.state === "present" ? strength.delta : undefined;
            for (const [idx, cell] of heatmapCells.entries()) {
              const pressed =
                sample.pressed_mask != null &&
                (BigInt(sample.pressed_mask) & (1n << BigInt(idx))) !== 0n;
              const delta = Array.isArray(deltas) && Number.isFinite(deltas[idx]) ? deltas[idx] : null;
              const heat = touchHeatLevel(delta, pressed);
              const label = displayPoints.get(idx) ?? `E${idx}`;
              setText(cell, delta == null ? `E${idx}` : `E${idx} Δ${delta}`);
              cell.dataset.heat = String(heat);
              cell.dataset.state = pressed ? "active" : "";
              cell.title =
                delta == null
                  ? `${label} (E${idx})`
                  : `${label} (E${idx}) · Δ${delta}${pressed ? " · pressed" : ""}`;
            }
            heatmap.hidden = false;
          }
          rows = [
            stateText,
            sample.lost_events ? "Contact events lost" : "Contact events available",
            `Observed at ${sample.observed_ns} source ns`,
            ...Array.from(electrodes, ([index, point]) => {
              const contact =
                sample.pressed_mask == null
                  ? "unknown"
                  : (BigInt(sample.pressed_mask) & (1n << BigInt(index))) !== 0n
                    ? "pressed"
                    : "released";
              const force =
                strength.state === "present"
                  ? Array.isArray(strength.delta) && Number.isFinite(strength.delta[index])
                    ? ` · Strength ${strength.raw[index]} raw (filt ${strength.filtered?.[index] ?? "—"} · base ${strength.baseline?.[index] ?? "—"} · Δ${strength.delta[index]})`
                    : ` · Strength ${strength.raw[index]} raw`
                  : "";
              return `${point} · Index ${index} · Key ${keyCodes[index]} · ${contact}${force}`;
            }),
            ...sample.changes
              .filter((change) => electrodes.has(change.electrode))
              .map(
                (change) =>
                  `${electrodes.get(change.electrode)} ${change.pressed ? "pressed" : "released"} · raw ${change.raw_evdev_ns} ns`,
              ),
          ];
          if (strength.state === "present") {
            rows.push(`Strength sample at ${strength.observed_ns} source ns`);
            rows.push(
              `Status ${mask(strength.touch_mask)} · Out of range ${mask(strength.out_of_range_mask)} · Over-current ${strength.over_current ? "reported" : "clear"}`,
            );
          } else {
            rows.push(
              strength.state === "read_failed" ? "Strength read failed" : "Strength unavailable",
            );
          }
        }
        setText(source, `${identity.stream} · I²C ${identity.bus}:${mask(identity.address)} · ${identity.binding}`);
        source.hidden = false;
        reading.hidden = false;
        sampleDetails.hidden = false;
        syncTextList(samples, rows);
        const degraded =
          identity.kind === "touch" &&
          (sample.lost_events ||
            sample.pressed_mask == null ||
            sample.strength.state === "read_failed" ||
            sample.strength.over_current ||
            sample.strength.out_of_range_mask);
        status.dataset.state = degraded ? "stale" : "available";
        setText(status, degraded ? "Partial reading" : "Current");
      } catch {
        status.dataset.state = "stale";
        setText(status, "Unavailable");
        source.hidden = true;
        reading.hidden = true;
        if (heatmap) heatmap.hidden = true;
        sampleDetails.hidden = true;
        samples.replaceChildren();
      } finally {
        refreshInFlight = false;
        if (!stopped && !isConsoleChanged() && !document.hidden) {
          refreshTimer = setTimeout(refresh, TACTILE_REFRESH_MS);
        } else {
          refreshTimer = undefined;
        }
      }
    };
    document.addEventListener("visibilitychange", () => {
      if (document.hidden) {
        clearTimeout(refreshTimer);
        refreshTimer = undefined;
      } else if (!stopped && !isConsoleChanged() && !refreshInFlight && refreshTimer === undefined) {
        void refresh();
      }
    });
    window.addEventListener("pagehide", () => {
      stopped = true;
      clearTimeout(refreshTimer);
      refreshTimer = undefined;
    });
    void refresh();
  }
}

function initVisionTactilePanels() {
  for (const row of document.querySelectorAll("[data-vision-tactile-side]")) {
    const side = row.dataset.visionTactileSide;
    const status = row.querySelector(".tactile-reading");
    const confirmBtn = row.querySelector(".vision-tactile-confirm");
    const resetBtn = row.querySelector(".vision-tactile-reset");
    let timer;
    let inFlight = false;
    let stopped = false;

    const render = (value) => {
      if (!status) return;
      if (!value || typeof value !== "object") {
        setText(status, "Unavailable");
        return;
      }
      const state = value.state || (value.ok === false ? "error" : "ready");
      const detail = value.message || value.detail || (value.reference_ready ? "Reference ready" : "");
      setText(status, detail ? `${state} · ${detail}` : String(state));
    };

    const refresh = async () => {
      if (stopped || document.hidden || isConsoleChanged() || inFlight) return;
      inFlight = true;
      try {
        const { status: code, value } = await call(`/api/tactile/vision/${encodeURIComponent(side)}`, {
          signal: AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS),
        });
        if (code === 200) render(value);
        else setText(status, value?.detail || "Unavailable");
      } catch {
        setText(status, "Unavailable");
      } finally {
        inFlight = false;
        if (!stopped && !document.hidden && !isConsoleChanged()) {
          timer = setTimeout(refresh, 1000);
        } else {
          timer = undefined;
        }
      }
    };

    const sendAction = async (action) => {
      if (isConsoleChanged()) return;
      if (confirmBtn) confirmBtn.disabled = true;
      if (resetBtn) resetBtn.disabled = true;
      try {
        const { status: code, value } = await call(
          `/api/tactile/vision/${encodeURIComponent(side)}/${action}`,
          {
            method: "POST",
            signal: AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS),
          },
        );
        if (code === 200) render(value);
        else setText(status, value?.detail || `Action ${action} failed.`);
      } catch {
        setText(status, `Action ${action} failed.`);
      } finally {
        if (confirmBtn) confirmBtn.disabled = false;
        if (resetBtn) resetBtn.disabled = false;
      }
    };

    confirmBtn?.addEventListener("click", () => void sendAction("confirm-reference"));
    resetBtn?.addEventListener("click", () => void sendAction("reset"));
    document.addEventListener("visibilitychange", () => {
      if (document.hidden) {
        clearTimeout(timer);
        timer = undefined;
      } else if (!stopped && !isConsoleChanged() && !inFlight && timer === undefined) {
        void refresh();
      }
    });
    window.addEventListener("pagehide", () => {
      stopped = true;
      clearTimeout(timer);
      timer = undefined;
    });
    void refresh();
  }
}

export function initMedia() {
  const cameraStoppers = [];
  initRemoteCameras(cameraStoppers);
  initLocalCamera(cameraStoppers);
  services.stopMainCamera = (text, state) => {
    for (const stop of cameraStoppers) stop(text, state);
  };
  window.addEventListener("pagehide", () => services.stopMainCamera());
  initTactilePanels();
  initVisionTactilePanels();
}
