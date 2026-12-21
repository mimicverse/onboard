/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

/**
 * Shared HTTP JSON client, catalog loader, popover dismissal, and safety route helpers.
 */

import { element } from "./dom.js";

export const BROWSER_READ_TIMEOUT_MS = 8000;
export const ESTOP_TRIP_TIMEOUT_MS = 2500;

export const API_ROUTES = Object.freeze({
  EVENTS: "/api/events",
  ESTOP_TRIP: "/api/estop/trip",
  ESTOP_CLEAR: "/api/estop/clear",
  CONTROL_RELEASE: "/api/control/release",
  CONTROL_GIMBAL: "/api/control/gimbal",
  CONTROL_MANUAL_JOG: "/api/control/manual/jog",
  SKILLS_CATALOG: "/api/skills/catalog",
  SKILLS_START: "/api/skills/start",
  SKILLS_STOP: "/api/skills/stop",
  SKILLS_INPUT: "/api/skills/input",
  RECORDER_START: "/api/recorder/start",
  RECORDER_STOP: "/api/recorder/stop",
  RECORDER_INSPECT: "/api/recorder/inspect",
  RECORDER_PREPARE_PLAYBACK: "/api/recorder/prepare-playback",
  RECORDER_START_PLAYBACK: "/api/recorder/start-playback",
  SETUP_SELFTEST: "/api/setup/selftest",
  SETUP_IMU_CHECK: "/api/setup/imu-check",
});

let instanceId =
  typeof document !== "undefined"
    ? document.querySelector('meta[name="console-instance"]')?.getAttribute("content") || ""
    : "";
let consoleChanged = false;

export function consoleInstance() {
  return instanceId;
}

export function isConsoleChanged() {
  return consoleChanged;
}

export function markConsoleChanged() {
  if (consoleChanged) return;
  consoleChanged = true;
  const banner = element("console-reload");
  if (banner) banner.hidden = false;
}

export async function parseResponseJson(resp, context = "response") {
  try {
    return await resp.json();
  } catch (err) {
    console.warn(`Failed to parse JSON ${context} (HTTP ${resp.status}):`, err);
    return null;
  }
}

export async function consoleFetch(url, options = {}) {
  const headers = new Headers(options.headers || {});
  if (instanceId) headers.set("X-Console-Instance", instanceId);
  const timeoutMs = options.timeoutMs ?? BROWSER_READ_TIMEOUT_MS;
  const signal =
    options.signal ??
    (typeof AbortSignal?.timeout === "function" ? AbortSignal.timeout(timeoutMs) : undefined);
  const resp = await fetch(url, { credentials: "same-origin", ...options, headers, signal });
  if (resp.headers?.get("X-Console-Changed") === "true") {
    markConsoleChanged();
  }
  return resp;
}

export async function postJson(url, payload, options = {}) {
  const resp = await consoleFetch(url, {
    method: "POST",
    headers: { "Content-Type": "application/json", ...(options.headers || {}) },
    body: JSON.stringify(payload ?? {}),
    timeoutMs: options.timeoutMs,
  });
  const parsed = await parseResponseJson(resp, url);
  const data = parsed ?? { ok: false, error: `HTTP ${resp.status}` };
  return { ok: resp.ok && data?.ok !== false, status: resp.status, data };
}

export function tripEstop(reason) {
  return postJson(API_ROUTES.ESTOP_TRIP, { reason }, { timeoutMs: ESTOP_TRIP_TIMEOUT_MS });
}

export function clearEstop(expectedEstopEpoch) {
  return postJson(API_ROUTES.ESTOP_CLEAR, { expected_estop_epoch: expectedEstopEpoch });
}

export function releaseControl() {
  return postJson(API_ROUTES.CONTROL_RELEASE, {});
}

export function startPlayback({ handleId, bootId, trajectoryDigest }) {
  return postJson(API_ROUTES.RECORDER_START_PLAYBACK, {
    handle_id: handleId,
    boot_id: bootId,
    trajectory_digest: trajectoryDigest,
  });
}

function parsePositiveGeneration(value) {
  if (value === undefined || value === null || value === "") return null;
  const num = Number(value);
  return Number.isFinite(num) && num > 0 ? num : null;
}

function buildCatalogSnapshot(skills, loaded, generation, targetGeneration) {
  const frozenSkills = Object.freeze(Array.isArray(skills) ? skills.slice() : []);
  const matchesTarget = Boolean(loaded && (targetGeneration === null || generation === targetGeneration));
  return Object.freeze({
    skills: frozenSkills,
    loaded: Boolean(loaded),
    generation,
    targetGeneration,
    matchesTarget,
    isCurrent: matchesTarget && frozenSkills.length > 0,
  });
}

/**
 * Shared `/api/skills/catalog` loader with generation fencing, immutable generation-tagged
 * catalog snapshots, SSE-reconnect reload, and optional exponential retry backoff.
 */
export function createCatalogLoader({ onLoaded, retry = false, initialRetryMs = 1000, maxRetryMs = 15000 } = {}) {
  const listeners = new Set();
  if (typeof onLoaded === "function") listeners.add(onLoaded);
  let catalogState = buildCatalogSnapshot([], false, null, null);
  let inFlight = false;
  let reloadPending = false;
  let retryOnFailure = false;
  let retryTimer = null;
  let retryMs = Math.max(10, Number(initialRetryMs) || 1000);
  const maxDelay = Math.max(retryMs, Number(maxRetryMs) || 15000);
  let wasDisconnected = false;

  function notifyListeners() {
    for (const fn of listeners) fn(catalogState.skills, catalogState);
  }

  function clearRetry() {
    if (retryTimer !== null) {
      clearTimeout(retryTimer);
      retryTimer = null;
    }
  }

  function scheduleRetry() {
    if (!retry || retryTimer !== null) return;
    const delay = retryMs;
    retryMs = Math.min(maxDelay, Math.round(retryMs * 2));
    retryTimer = setTimeout(() => {
      retryTimer = null;
      void load();
    }, delay);
  }

  async function load({ force = true } = {}) {
    if (inFlight) {
      if (force) reloadPending = true;
      else retryOnFailure = true;
      return;
    }
    clearRetry();
    reloadPending = false;
    retryOnFailure = false;
    inFlight = true;
    const reqGen = catalogState.targetGeneration;
    let failed = false;
    try {
      const resp = await consoleFetch(API_ROUTES.SKILLS_CATALOG);
      const payload = resp.ok ? await parseResponseJson(resp, API_ROUTES.SKILLS_CATALOG) : null;
      if (!payload || !Array.isArray(payload.skills)) {
        failed = true;
        if (catalogState.targetGeneration === reqGen) scheduleRetry();
        return;
      }
      const curTarget = catalogState.targetGeneration;
      if (curTarget !== reqGen) return;
      const respGen = parsePositiveGeneration(payload.release?.catalog_generation);
      if (curTarget !== null && respGen !== null && respGen !== curTarget) {
        failed = true;
        scheduleRetry();
        return;
      }
      const resolvedGen = respGen;
      catalogState = buildCatalogSnapshot(payload.skills, true, resolvedGen, curTarget);
      if (curTarget !== null && respGen === null) {
        scheduleRetry();
      } else {
        retryMs = Math.max(10, Number(initialRetryMs) || 1000);
      }
      notifyListeners();
    } catch (err) {
      console.warn("Failed to fetch skill catalog:", err);
      failed = true;
      if (catalogState.targetGeneration === reqGen) scheduleRetry();
    } finally {
      inFlight = false;
      const curTarget = catalogState.targetGeneration;
      const shouldReloadNow =
        reloadPending ||
        (failed && retryOnFailure) ||
        curTarget !== reqGen;
      if (shouldReloadNow) {
        reloadPending = false;
        retryOnFailure = false;
        void load();
      }
    }
  }

  function onSnapshot(snap) {
    const isDisconnected = snap.sse_disconnected === true || snap.core_connected === false;
    const catalogGen = parsePositiveGeneration(snap.active_release?.catalog_generation);
    let shouldReload = wasDisconnected && !isDisconnected && !catalogState.matchesTarget;
    wasDisconnected = isDisconnected;
    if (catalogGen !== null && catalogGen !== catalogState.targetGeneration) {
      const nextState = buildCatalogSnapshot(
        catalogState.skills,
        catalogState.loaded,
        catalogState.generation,
        catalogGen,
      );
      const changed =
        nextState.targetGeneration !== catalogState.targetGeneration ||
        nextState.matchesTarget !== catalogState.matchesTarget;
      catalogState = nextState;
      if (changed && catalogState.loaded) notifyListeners();
      if (!catalogState.matchesTarget) shouldReload = true;
    }
    if (shouldReload) void load();
  }

  function subscribe(fn) {
    if (typeof fn !== "function") return () => {};
    listeners.add(fn);
    if (catalogState.loaded) fn(catalogState.skills, catalogState);
    return () => listeners.delete(fn);
  }

  return {
    load,
    onSnapshot,
    subscribe,
    getCatalog: () => catalogState,
    isLoaded: () => catalogState.loaded && catalogState.matchesTarget,
    isCurrent: () => catalogState.isCurrent,
    stop: clearRetry,
  };
}

/**
 * Closes open `<details>` popovers on outside click or Escape key.
 */
export function initPopoverAutoClose(closableDetails = []) {
  if (typeof document === "undefined" || !closableDetails.length) return;
  document.addEventListener("click", (e) => {
    for (const id of closableDetails) {
      const el = element(id);
      if (el?.open && !el.contains(e.target)) el.open = false;
    }
  });
  document.addEventListener("keydown", (e) => {
    if (e.key !== "Escape") return;
    for (const id of closableDetails) {
      const el = element(id);
      if (el?.open) el.open = false;
    }
  });
}
