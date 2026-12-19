/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

/**
 * Live head-camera monitor + single-field media stream toggle patches (`web_preview`,
 * `ai_vision`, `mic_enabled`, `speaker_enabled`).
 */

import { consoleInstance, markConsoleChanged, postJson } from "./api.js";
import { element, formatApiError, setText } from "./dom.js";
import { onStateSnapshot } from "./stream.js";

export const MEDIA_STREAM_KEYS = Object.freeze([
  "web_preview",
  "ai_vision",
  "recorder",
  "mic_enabled",
  "speaker_enabled",
]);

let pendingPatches = 0;
let patchSeq = 0;
const keyPatchSeq = Object.create(null);
let activeMediaHandler = null;
const audioFlushHooks = new Set();
let boundFlushBtn = null;
let boundFlushListener = null;
let hardwareAudioFlushHandler = null;

function bindSharedAudioFlushButton(btn = element("audio-flush")) {
  if (!btn || btn === boundFlushBtn) return;
  if (boundFlushBtn && boundFlushListener) {
    boundFlushBtn.removeEventListener?.("click", boundFlushListener);
  }
  boundFlushBtn = btn;
  boundFlushListener = async () => {
    for (const hook of audioFlushHooks) hook();
    if (hardwareAudioFlushHandler) await hardwareAudioFlushHandler();
  };
  btn.addEventListener("click", boundFlushListener);
}

/**
 * Coordinates `#audio-flush` clicks through ONE shared handler so browser PCM playback clears
 * synchronously alongside onboard hardware playback flush without duplicate DOM click listeners.
 */
export function onAudioFlush(hook) {
  audioFlushHooks.add(hook);
  bindSharedAudioFlushButton();
  return () => {
    audioFlushHooks.delete(hook);
    if (audioFlushHooks.size === 0 && !hardwareAudioFlushHandler && boundFlushBtn) {
      boundFlushBtn.removeEventListener?.("click", boundFlushListener);
      boundFlushBtn = null;
      boundFlushListener = null;
    }
  };
}

export function isMediaPatchPending() {
  return pendingPatches > 0;
}

/**
 * Single authoritative media-stream patch helper shared by `media.js` and `recorder.js`.
 * Tracks concurrent in-flight patches via `pendingPatches` + per-key sequence numbers so
 * rapid Mic + Speaker + Recorder toggles never clobber or revert one another.
 */
export async function patchMediaStream(patch) {
  const cleanPatch = {};
  for (const key of MEDIA_STREAM_KEYS) {
    if (patch && Object.prototype.hasOwnProperty.call(patch, key)) {
      cleanPatch[key] = Boolean(patch[key]);
    }
  }
  const mySeq = ++patchSeq;
  for (const key of Object.keys(cleanPatch)) {
    keyPatchSeq[key] = mySeq;
  }
  pendingPatches += 1;
  const prevValues = activeMediaHandler?.onStart?.(cleanPatch) ?? null;
  let res;
  try {
    res = await postJson("/api/media/streams", cleanPatch);
  } catch (err) {
    res = { ok: false, status: 0, data: { error: err?.message || "Media request failed" } };
  } finally {
    pendingPatches = Math.max(0, pendingPatches - 1);
  }
  activeMediaHandler?.onComplete?.(cleanPatch, res, prevValues, mySeq, pendingPatches);
  return res;
}

/**
 * Pure camera monitor state projection from worker events & lean `media_capabilities`
 * (`{ video, snapshot, audio, host_health }`).
 */
export function resolveCameraIndicatorState(previewRunning, workerEvent, caps = null) {
  if (!previewRunning) {
    return { dotState: "idle", statusText: "" };
  }
  if (workerEvent?.metadataOnly || workerEvent?.fmp4) {
    const dims = workerEvent.width && workerEvent.height ? ` ${workerEvent.width}×${workerEvent.height}` : "";
    const fmt = workerEvent.format ? ` (${workerEvent.format}${dims})` : "";
    return { dotState: "stale", statusText: `Metadata only${fmt}` };
  }
  if (workerEvent?.decoded === true && workerEvent.width && workerEvent.height) {
    return { dotState: "available", statusText: `${workerEvent.width}×${workerEvent.height}` };
  }
  if (workerEvent?.error) {
    return { dotState: "stale", statusText: "Waiting…" };
  }
  if (caps && caps.video === true && caps.snapshot === false) {
    return { dotState: "stale", statusText: "Metadata only" };
  }
  return { dotState: "checking", statusText: "Connecting…" };
}

export function initMediaPanel() {
  const cameraToggleBtn = element("camera-toggle");
  const cameraLiveDot = element("camera-live-dot");
  const cameraFrame = element("camera-frame");
  const cameraCanvas = element("camera-preview-canvas");
  const cameraStatus = element("camera-status");
  const flushAudioBtn = element("audio-flush");
  const audioStatus = element("audio-status");

  const micSwitch = element("voice-chip-mic");
  const speakerSwitch = element("voice-chip-speaker");
  const visionSwitch = element("voice-chip-vision");

  const streams = {
    web_preview: false,
    ai_vision: false,
    recorder: false,
    mic_enabled: false,
    speaker_enabled: false,
  };

  let cameraWorker = null;
  let previewRunning = false;
  let previewSessionGen = 0;
  let lastWorkerEvent = null;
  let mediaCaps = null;
  let audioStatusTimer = null;
  let audioSupported = false;
  let autoOpenedPreview = false;

  function applyCameraIndicator(workerEvent) {
    const { dotState, statusText } = resolveCameraIndicatorState(previewRunning, workerEvent, mediaCaps);
    if (cameraLiveDot) cameraLiveDot.dataset.state = dotState;
    if (cameraStatus) setText(cameraStatus, statusText);
  }

  function syncControls() {
    if (cameraToggleBtn) cameraToggleBtn.setAttribute("aria-pressed", String(streams.web_preview));
    if (micSwitch) micSwitch.checked = streams.mic_enabled;
    if (speakerSwitch) speakerSwitch.checked = streams.speaker_enabled;
    if (visionSwitch) visionSwitch.checked = streams.ai_vision;
  }

  function syncCameraPreview(enabled) {
    previewSessionGen += 1;
    const myGen = previewSessionGen;
    previewRunning = Boolean(enabled);
    if (!previewRunning) lastWorkerEvent = null;
    if (cameraToggleBtn) {
      cameraToggleBtn.setAttribute("aria-pressed", String(previewRunning));
      setText(cameraToggleBtn, previewRunning ? "Hide" : "Show");
    }
    if (cameraFrame) cameraFrame.hidden = !previewRunning;
    applyCameraIndicator(lastWorkerEvent);
    if (!cameraCanvas) return;
    if (previewRunning && !cameraWorker && typeof Worker === "function" && cameraCanvas.transferControlToOffscreen) {
      const offscreen = cameraCanvas.transferControlToOffscreen();
      cameraWorker = new Worker("/camera-worker.js", { type: "module" });
      cameraWorker.onmessage = ({ data }) => {
        if (data?.consoleChanged) {
          markConsoleChanged();
          return;
        }
        if (typeof data?.sessionGen === "number" && data.sessionGen !== previewSessionGen) {
          return;
        }
        if (!previewRunning) return;
        lastWorkerEvent = data || null;
        applyCameraIndicator(lastWorkerEvent);
      };
      cameraWorker.postMessage(
        {
          canvas: offscreen,
          consoleInstance: consoleInstance(),
          mediaOrigin: window.location.origin,
          sessionGen: myGen,
        },
        [offscreen],
      );
    } else if (cameraWorker) {
      cameraWorker.postMessage({ paused: !previewRunning, sessionGen: myGen });
    }
  }

  const mediaHandler = {
    onStart(patch) {
      const prev = {};
      for (const key of Object.keys(patch)) {
        prev[key] = streams[key];
        streams[key] = patch[key];
      }
      syncControls();
      return prev;
    },
    onComplete(patch, res, prev, mySeq, remainingPending) {
      if (res.ok) {
        if (res.data?.media_streams && typeof res.data.media_streams === "object") {
          for (const key of MEDIA_STREAM_KEYS) {
            if (typeof res.data.media_streams[key] !== "boolean") continue;
            if (remainingPending === 0 || (Object.prototype.hasOwnProperty.call(patch, key) && keyPatchSeq[key] === mySeq)) {
              streams[key] = res.data.media_streams[key];
            }
          }
          syncControls();
        }
        if (
          Object.prototype.hasOwnProperty.call(patch, "web_preview") ||
          streams.web_preview !== previewRunning
        ) {
          syncCameraPreview(streams.web_preview);
        }
      } else {
        if (prev) {
          for (const key of Object.keys(patch)) {
            if (keyPatchSeq[key] === mySeq) streams[key] = prev[key];
          }
        }
        syncControls();
        if (cameraStatus && Object.prototype.hasOwnProperty.call(patch, "web_preview")) {
          setText(cameraStatus, formatApiError(res.data, "Rejected"));
        }
      }
    },
  };
  activeMediaHandler = mediaHandler;

  cameraToggleBtn?.addEventListener("click", () => {
    autoOpenedPreview = true;
    void patchMediaStream({ web_preview: !streams.web_preview });
  });
  micSwitch?.addEventListener("change", () => void patchMediaStream({ mic_enabled: Boolean(micSwitch.checked) }));
  speakerSwitch?.addEventListener("change", () => void patchMediaStream({ speaker_enabled: Boolean(speakerSwitch.checked) }));
  visionSwitch?.addEventListener("change", () => void patchMediaStream({ ai_vision: Boolean(visionSwitch.checked) }));

  function showAudioStatus(text) {
    if (!audioStatus) return;
    audioStatus.hidden = false;
    setText(audioStatus, text);
    if (audioStatusTimer !== null) clearTimeout(audioStatusTimer);
    audioStatusTimer = setTimeout(() => {
      audioStatus.hidden = true;
      setText(audioStatus, "");
    }, 2500);
  }

  const onHardwareFlush = async () => {
    if (!audioSupported) {
      showAudioStatus("Audio stopped");
      return;
    }
    const res = await postJson("/api/media/flush-playback", {});
    const flushed = res.ok && Boolean(res.data?.hardware_stopped);
    showAudioStatus(
      flushed ? "Audio stopped" : formatApiError(res.data, "Audio stop incomplete"),
    );
  };
  hardwareAudioFlushHandler = onHardwareFlush;
  bindSharedAudioFlushButton(flushAudioBtn);

  const unsubSnap = onStateSnapshot((snap) => {
    if (snap.media_capabilities && typeof snap.media_capabilities === "object") {
      mediaCaps = snap.media_capabilities;
      audioSupported = Boolean(snap.media_capabilities.audio);
      if (previewRunning && !lastWorkerEvent) {
        applyCameraIndicator(null);
      }
    }
    const s = snap.media_streams;
    if (!s || pendingPatches > 0) return;
    streams.web_preview = Boolean(s.web_preview);
    streams.ai_vision = Boolean(s.ai_vision);
    streams.recorder = Boolean(s.recorder);
    streams.mic_enabled = Boolean(s.mic_enabled);
    streams.speaker_enabled = Boolean(s.speaker_enabled);
    syncControls();
    if (!autoOpenedPreview && mediaCaps?.video === true) {
      autoOpenedPreview = true;
      if (!streams.web_preview) {
        void patchMediaStream({ web_preview: true });
        return;
      }
    }
    if (streams.web_preview !== previewRunning) {
      syncCameraPreview(streams.web_preview);
    }
  });

  return {
    stop() {
      if (activeMediaHandler === mediaHandler) activeMediaHandler = null;
      if (hardwareAudioFlushHandler === onHardwareFlush) {
        hardwareAudioFlushHandler = null;
        if (audioFlushHooks.size === 0 && boundFlushBtn) {
          boundFlushBtn.removeEventListener?.("click", boundFlushListener);
          boundFlushBtn = null;
          boundFlushListener = null;
        }
      }
      if (cameraWorker) {
        cameraWorker.terminate?.();
        cameraWorker = null;
      }
      if (audioStatusTimer !== null) {
        clearTimeout(audioStatusTimer);
        audioStatusTimer = null;
      }
      unsubSnap();
    },
  };
}
