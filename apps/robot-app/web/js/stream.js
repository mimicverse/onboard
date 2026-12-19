/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

/**
 * Single adaptive zero-flicker SSE stream (`/api/events`) with visibility-aware pause,
 * differential DOM dispatch, and explicit disconnect/hidden freshness notifications.
 */

import { consoleInstance, isConsoleChanged, markConsoleChanged } from "./api.js";
import { stampSnapshotPermissions } from "./dom.js";

const snapshotListeners = new Set();
const agentReplyListeners = new Set();
const agentStatusListeners = new Set();
let latestSnapshot = null;
let latestAgentStatus = null;

function parseOptionalNumber(value) {
  if (value === undefined || value === null || value === "") return null;
  const num = Number(value);
  return Number.isFinite(num) ? num : null;
}

function parsePositiveSeq(value) {
  const num = parseOptionalNumber(value);
  return num !== null && num > 0 ? num : null;
}

export function onStateSnapshot(fn) {
  snapshotListeners.add(fn);
  if (latestSnapshot) fn(latestSnapshot);
  return () => snapshotListeners.delete(fn);
}

export function onAgentReply(fn) {
  agentReplyListeners.add(fn);
  return () => agentReplyListeners.delete(fn);
}

export function onAgentStatus(fn) {
  agentStatusListeners.add(fn);
  if (latestAgentStatus) fn(latestAgentStatus);
  return () => agentStatusListeners.delete(fn);
}

export function buildDisconnectedSnapshot(prev, reason = "stream_disconnected") {
  const base = prev && typeof prev === "object" ? prev : {};
  const next = {
    ...base,
    core_connected: false,
    stale: true,
    sse_disconnected: true,
    disconnect_reason: reason,
  };
  if (base.safety && typeof base.safety === "object") {
    next.safety = {
      ...base.safety,
      clear_allowed: false,
      motion_allowed: false,
    };
  }
  if (base.gimbal && typeof base.gimbal === "object") {
    next.gimbal = { ...base.gimbal, stale: true };
  }
  stampSnapshotPermissions(next);
  return next;
}

export function computeWatchdogTimeoutMs(controlHz) {
  const hz = Number(controlHz);
  const effectiveHz = Number.isFinite(hz) && hz > 0 ? Math.max(1, hz) : 20;
  return Math.max(1500, Math.round((1000 / effectiveHz) * 10));
}

export function startAdaptiveEventStream(url = "/api/events", opts = {}) {
  const nowFn =
    typeof opts?.nowFn === "function"
      ? opts.nowFn
      : () => (typeof performance !== "undefined" ? performance.now() : Date.now());
  const watchdogPollMs = Math.max(10, Number(opts?.watchdogPollMs) || 250);

  let source = null;
  let retryMs = 300;
  let retryTimer = null;
  let watchdogTimer = null;
  let stopped = false;
  let acceptedVersion = {
    connected: false,
    worldEpoch: null,
    eventSeq: null,
    frameSeq: null,
  };
  let pendingFrame = null;
  let rafScheduled = false;
  let lastValidDataMs = nowFn();
  let prevArrivalMs = null;
  const sseIntervals = [];
  let controlHz = 20;

  function dispatchSnapshot(frame) {
    latestSnapshot = frame;
    for (const fn of snapshotListeners) fn(frame);
  }

  function flushFrame() {
    rafScheduled = false;
    const frame = pendingFrame;
    pendingFrame = null;
    if (!frame || stopped) return;
    dispatchSnapshot(frame);
  }

  function resetStreamBaseline() {
    acceptedVersion = {
      connected: false,
      worldEpoch: null,
      eventSeq: null,
      frameSeq: null,
    };
  }

  function emitDisconnected(reason) {
    pendingFrame = null;
    resetStreamBaseline();
    if (stopped) return;
    if (latestSnapshot?.sse_disconnected === true && latestSnapshot?.disconnect_reason === reason) {
      return;
    }
    dispatchSnapshot(buildDisconnectedSnapshot(latestSnapshot, reason));
  }

  function acceptIncomingVersion(worldEpoch, eventSeq, frameSeq) {
    if (acceptedVersion.connected) {
      if (acceptedVersion.worldEpoch !== null && worldEpoch !== null) {
        if (worldEpoch < acceptedVersion.worldEpoch) return false;
        if (worldEpoch === acceptedVersion.worldEpoch) {
          if (acceptedVersion.eventSeq !== null && eventSeq !== null && eventSeq <= acceptedVersion.eventSeq) {
            return false;
          }
          if (acceptedVersion.frameSeq !== null && frameSeq !== null && frameSeq < acceptedVersion.frameSeq) {
            return false;
          }
        }
      } else if (acceptedVersion.eventSeq !== null && eventSeq !== null && eventSeq <= acceptedVersion.eventSeq) {
        return false;
      } else if (
        eventSeq === null &&
        acceptedVersion.frameSeq !== null &&
        frameSeq !== null &&
        frameSeq < acceptedVersion.frameSeq
      ) {
        return false;
      }
    }
    const epochAdvanced =
      worldEpoch !== null &&
      acceptedVersion.worldEpoch !== null &&
      worldEpoch > acceptedVersion.worldEpoch;
    acceptedVersion = {
      connected: true,
      worldEpoch: worldEpoch !== null ? worldEpoch : acceptedVersion.worldEpoch,
      eventSeq: eventSeq !== null ? eventSeq : epochAdvanced ? null : acceptedVersion.eventSeq,
      frameSeq: frameSeq !== null ? frameSeq : epochAdvanced ? null : acceptedVersion.frameSeq,
    };
    return true;
  }

  function handlePayload(raw) {
    let parsed;
    try {
      parsed = JSON.parse(raw);
    } catch (err) {
      console.warn("Malformed SSE snapshot payload:", err);
      return;
    }
    if (!parsed || typeof parsed !== "object") return;
    if (parsed.console_changed === true) {
      markConsoleChanged();
      closeSource();
      emitDisconnected("console_changed");
      return;
    }
    const worldEpoch = parseOptionalNumber(parsed.world_epoch);
    const eventSeq = parsePositiveSeq(parsed.event_seq ?? parsed.slot);
    const frameSeq = parsePositiveSeq(parsed.frame_seq);
    if (!acceptIncomingVersion(worldEpoch, eventSeq, frameSeq)) {
      return;
    }
    const arrivalMs = nowFn();
    if (prevArrivalMs !== null) {
      const dt = Math.max(0, arrivalMs - prevArrivalMs);
      if (dt < 2000) {
        sseIntervals.push(dt);
        if (sseIntervals.length > 20) sseIntervals.shift();
        let maxDt = 0;
        for (const v of sseIntervals) {
          if (v > maxDt) maxDt = v;
        }
        parsed._sse_dt_ms = Math.round(dt);
        parsed._sse_dt_max_ms = Math.round(maxDt);
      }
    }
    prevArrivalMs = arrivalMs;
    lastValidDataMs = arrivalMs;
    retryMs = 300;
    const hz = Number(parsed.topology?.control_hz);
    if (Number.isFinite(hz) && hz > 0) controlHz = hz;
    parsed.sse_disconnected = false;
    stampSnapshotPermissions(parsed);
    pendingFrame = parsed;
    if (!rafScheduled && typeof requestAnimationFrame === "function") {
      rafScheduled = true;
      requestAnimationFrame(flushFrame);
    } else if (typeof requestAnimationFrame !== "function") {
      flushFrame();
    }
  }

  function handleAgentReply(raw) {
    let parsed;
    try {
      parsed = JSON.parse(raw);
    } catch (err) {
      console.warn("Malformed SSE agent_reply payload:", err);
      return;
    }
    if (!parsed || typeof parsed !== "object") return;
    for (const fn of agentReplyListeners) fn(parsed);
  }

  function handleAgentStatus(raw) {
    let parsed;
    try {
      parsed = JSON.parse(raw);
    } catch (err) {
      console.warn("Malformed SSE agent_status payload:", err);
      return;
    }
    if (!parsed || typeof parsed !== "object") return;
    latestAgentStatus = parsed;
    for (const fn of agentStatusListeners) fn(parsed);
  }

  function closeSource() {
    if (watchdogTimer) {
      clearInterval(watchdogTimer);
      watchdogTimer = null;
    }
    if (source) {
      source.close();
      source = null;
    }
    if (retryTimer) {
      clearTimeout(retryTimer);
      retryTimer = null;
    }
  }

  function scheduleReconnect() {
    if (stopped || isConsoleChanged()) return;
    retryTimer = setTimeout(connect, retryMs);
    retryMs = Math.min(3000, Math.round(retryMs * 1.6));
  }

  function checkWatchdog() {
    if (stopped || !source || (typeof document !== "undefined" && document.hidden)) return;
    if (nowFn() - lastValidDataMs >= computeWatchdogTimeoutMs(controlHz)) {
      closeSource();
      emitDisconnected("stream_timeout");
      scheduleReconnect();
    }
  }

  function connect() {
    if (stopped || isConsoleChanged() || (typeof document !== "undefined" && document.hidden)) {
      return;
    }
    closeSource();
    prevArrivalMs = null;
    sseIntervals.length = 0;
    lastValidDataMs = nowFn();
    const inst = consoleInstance();
    const eventUrl = inst
      ? `${url}${url.includes("?") ? "&" : "?"}instance=${encodeURIComponent(inst)}`
      : url;
    source = new EventSource(eventUrl);
    watchdogTimer = setInterval(checkWatchdog, watchdogPollMs);
    source.addEventListener("snapshot", (ev) => handlePayload(ev.data));
    source.addEventListener("agent_reply", (ev) => handleAgentReply(ev.data));
    source.addEventListener("agent_status", (ev) => handleAgentStatus(ev.data));
    source.onmessage = (ev) => handlePayload(ev.data);
    source.onerror = () => {
      closeSource();
      emitDisconnected("stream_error");
      scheduleReconnect();
    };
  }

  const onVis = () => {
    if (document.hidden) {
      closeSource();
      emitDisconnected("page_hidden");
    } else {
      retryMs = 300;
      connect();
    }
  };
  if (typeof document !== "undefined") {
    document.addEventListener("visibilitychange", onVis);
  }
  connect();

  return {
    stop() {
      stopped = true;
      latestAgentStatus = null;
      closeSource();
      if (typeof document !== "undefined") {
        document.removeEventListener("visibilitychange", onVis);
      }
    },
    getStats() {
      return { lastValidDataMs };
    },
  };
}
