/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

import { BROWSER_READ_TIMEOUT_MS, call, consoleFetch, element, isConsoleChanged } from "./api.js";

export function initMachineAudio() {
  const details = element("machine-audio");
  if (!details) return;
  const status = element("audio-status");
  const preview = element("audio-preview");
  const record = element("audio-record");
  const playback = element("audio-playback");
  const pause = element("audio-pause");
  const stop = element("audio-stop");
  const seek = element("audio-seek");
  const timeLabel = element("audio-time");
  const upload = element("audio-upload");
  const meter = element("audio-meter");
  const summary = element("audio-summary");

  let inFlight = false;
  let pollTimer;
  let stopped = false;

  function render(state) {
    if (!state) return;
    const available = state.available === true;
    const phase = state.phase || "idle";
    const busy = phase === "playing" || phase === "previewing" || phase === "recording";
    const paused = phase === "paused";
    status.dataset.state = available ? "available" : "stale";
    status.textContent = available ? phase : "Unavailable";

    preview.disabled = !available || busy;
    record.disabled = !available || busy;
    playback.disabled = !available || busy || !state.has_recording;
    playback.dataset.action = paused ? "resume" : "playback";
    playback.textContent = paused ? "Resume" : "Play";
    pause.disabled = !available || phase !== "playing";
    stop.disabled = !available || phase === "idle";
    upload.disabled = !available || busy;

    const durationMs = Number(state.duration_ms || 0);
    const positionMs = Number(state.position_ms || 0);
    seek.disabled = !available || !state.has_recording || durationMs <= 0;
    if (!seek.matches(":active")) {
      seek.max = String(durationMs);
      seek.value = String(Math.min(durationMs, positionMs));
    }
    timeLabel.textContent = `${(positionMs / 1000).toFixed(1)} / ${(durationMs / 1000).toFixed(1)} s`;

    const peakPct = Number.isFinite(state.peak) ? `${(state.peak * 100).toFixed(0)}%` : "—";
    const rmsPct = Number.isFinite(state.rms) ? `${(state.rms * 100).toFixed(0)}%` : "—";
    meter.textContent = `Peak ${peakPct} · RMS ${rmsPct}`;

    const parts = [];
    if (state.clip_name) parts.push(state.clip_name);
    if (state.has_recording) {
      parts.push(`${durationMs} ms · ${state.sample_rate_hz ?? 16000} Hz`);
    }
    if (state.error) parts.push(state.error);
    summary.textContent = parts.join(" · ");
    summary.hidden = parts.length === 0;
  }

  function clearPoll() {
    if (pollTimer !== undefined) {
      clearTimeout(pollTimer);
      pollTimer = undefined;
    }
  }

  function schedulePoll() {
    clearPoll();
    if (stopped || !details.open || document.hidden || isConsoleChanged()) return;
    pollTimer = setTimeout(() => {
      pollTimer = undefined;
      void refresh();
    }, 500);
  }

  async function refresh() {
    if (stopped || !details.open || document.hidden || isConsoleChanged()) return;
    try {
      const { status: code, value } = await call("/api/audio", {
        signal: AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS),
      });
      if (code === 200) render(value);
    } catch {
      render({ available: false, error: "Audio endpoint unreachable." });
    } finally {
      schedulePoll();
    }
  }

  async function post(payload) {
    if (isConsoleChanged() || inFlight) return;
    inFlight = true;
    try {
      const { status: code, value } = await call("/api/audio", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(payload),
        signal: AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS),
      });
      if (code === 200) {
        render(value);
      } else {
        summary.textContent = value?.detail || "Audio action failed.";
        summary.hidden = false;
      }
    } catch {
      summary.textContent = "Audio action request failed.";
      summary.hidden = false;
    } finally {
      inFlight = false;
    }
  }

  preview.addEventListener("click", () => void post({ action: "preview" }));
  record.addEventListener("click", () => void post({ action: "record" }));
  playback.addEventListener("click", () => {
    const action = playback.dataset.action === "resume" ? "resume" : "playback";
    void post({ action, offset_ms: Number(seek.value) || 0 });
  });
  pause.addEventListener("click", () => void post({ action: "pause" }));
  stop.addEventListener("click", () => void post({ action: "stop" }));
  seek.addEventListener("change", () => {
    void post({ action: "seek", offset_ms: Number(seek.value) || 0 });
  });

  upload.addEventListener("change", async () => {
    const file = upload.files?.[0];
    if (!file || isConsoleChanged() || inFlight) return;
    inFlight = true;
    try {
      const bytes = await file.arrayBuffer();
      const resp = await consoleFetch("/api/audio/upload", {
        method: "POST",
        headers: {
          "Content-Type": "audio/wav",
          "X-Audio-Filename": file.name.replace(/[^\x20-\x7e]/g, "_").slice(0, 64),
        },
        body: bytes,
        signal: AbortSignal.timeout(15_000),
      });
      const value = await resp.json();
      if (resp.ok) {
        render(value);
      } else {
        summary.textContent = value?.detail || "WAV upload rejected.";
        summary.hidden = false;
      }
    } catch {
      summary.textContent = "WAV upload failed.";
      summary.hidden = false;
    } finally {
      upload.value = "";
      inFlight = false;
    }
  });

  details.addEventListener("toggle", () => {
    if (details.open) void refresh();
    else clearPoll();
  });
  document.addEventListener("visibilitychange", () => {
    if (document.hidden) clearPoll();
    else if (details.open) void refresh();
  });
  window.addEventListener("pagehide", () => {
    stopped = true;
    clearPoll();
  });
}
