/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

import { services } from "./bus.js";

export const BROWSER_READ_TIMEOUT_MS = 5000;
export const FEEDBACK_REFRESH_MS = 250;
export const STARTUP_READ_RETRY_MS = 1000;
export const ACTIVE_TASK_REFRESH_MS = 1000;

const measurementFormat = new Intl.NumberFormat("en-US", {
  useGrouping: false,
  minimumFractionDigits: 3,
  maximumFractionDigits: 3,
  signDisplay: "negative",
});

export const formatMeasurement = (value, unit = "") =>
  Number.isFinite(value) ? `${measurementFormat.format(value)}${unit}` : "—";

export const element = (id) => document.getElementById(id);

export const setText = (node, text) => {
  if (node && node.textContent !== text) node.textContent = text;
};

export const decimalId = (value) =>
  typeof value === "string" && /^(0|[1-9]\d{0,19})$/.test(value);

export const canControl = () => !document.hidden && document.hasFocus();

export const consoleInstance =
  typeof document !== "undefined"
    ? (document.querySelector('meta[name="console-instance"]')?.content ?? "")
    : "";

export const mediaOrigin =
  typeof document !== "undefined"
    ? (document.querySelector('meta[name="media-origin"]')?.content ?? "")
    : "";

export const taskConfigured =
  typeof document !== "undefined" && document.body?.dataset?.taskConfigured === "true";

let consoleChangedFlag = false;
let motionCatalogRevision;
let operationNumber = crypto.getRandomValues(new BigUint64Array(1))[0] >> 1n;

export const isConsoleChanged = () => consoleChangedFlag;

export function setMotionCatalogRevision(revision) {
  motionCatalogRevision = revision;
}

export function getMotionCatalogRevision() {
  return motionCatalogRevision;
}

export const nextOperation = () => (++operationNumber).toString();

// A missing record is a fresh tab. An unreadable record has unknown ownership.
export function readOriginalRecord(key, valid) {
  const raw = sessionStorage.getItem(key);
  if (raw === null) return null;
  const saved = JSON.parse(raw);
  if (!saved || typeof saved !== "object" || !valid(saved)) {
    throw Error("Invalid original request record.");
  }
  return saved;
}

export function showConsoleRestart() {
  consoleChangedFlag = true;
  services.stopMainCamera("Reload this tab to view the camera.", "unavailable");
  const reload = element("console-reload");
  if (reload) reload.hidden = false;
  services.setConnection("unavailable", "Reload required");
}

export async function consoleFetch(path, options = {}) {
  if (consoleChangedFlag) {
    throw Error("The Console restarted. Reload this tab to continue.");
  }
  const headers = new Headers(options.headers);
  headers.set("X-Console-Instance", consoleInstance);
  if (
    motionCatalogRevision &&
    options.method === "POST" &&
    (path.startsWith("/api/motion/") || path.startsWith("/api/control/simulation-reset/"))
  ) {
    headers.set("X-Motion-Catalog", motionCatalogRevision);
  }
  const response = await fetch(path, { ...options, headers });
  if (response.headers.get("X-Console-Changed") === "true") {
    showConsoleRestart();
  }
  if (consoleChangedFlag) {
    throw Error("The Console restarted. Reload this tab to continue.");
  }
  return response;
}

export function parseJson(text) {
  return JSON.parse(text, (_, item, context) => {
    if (typeof item === "number" && Number.isInteger(item) && !Number.isSafeInteger(item)) {
      return context.source;
    }
    return item;
  });
}

export async function call(path, options = {}) {
  const response = await consoleFetch(path, options);
  const value = parseJson(await response.text());
  if (consoleChangedFlag) {
    throw Error("The Console restarted. Reload this tab to continue.");
  }
  return { status: response.status, headers: response.headers, value };
}

export function splitNdjsonLines(buffer, chunk) {
  const combined = buffer + chunk;
  const parts = combined.split("\n");
  const remainder = parts.pop() ?? "";
  return { lines: parts.filter((line) => line.length > 0), remainder };
}

export function parseServerMonotonicHeader(headers) {
  const raw = headers?.get?.("X-Server-Monotonic-Ms");
  if (raw == null) return null;
  const trimmed = String(raw).trim();
  if (!trimmed) return null;
  const parsed = Number(trimmed);
  return Number.isFinite(parsed) && parsed >= 0 ? parsed : null;
}

export async function consumeNdjsonStream(path, { controller, timeoutMs, onFrame }) {
  let watchdog;
  const armWatchdog = () => {
    clearTimeout(watchdog);
    watchdog = setTimeout(() => controller.abort(), timeoutMs);
  };
  let reader;
  try {
    armWatchdog();
    const requestedAt = performance.now();
    const response = await consoleFetch(path, { signal: controller.signal });
    if (response.status === 404) return "unavailable";
    if (response.status === 503) return "saturated";
    if (
      !response.ok ||
      !response.body ||
      !response.headers.get("Content-Type")?.startsWith("application/x-ndjson")
    ) {
      throw new Error(`NDJSON stream status ${response.status}`);
    }
    const headerMs = parseServerMonotonicHeader(response.headers);
    let clockOffset = headerMs !== null ? requestedAt - headerMs : null;
    reader = response.body.getReader();
    const decoder = new TextDecoder();
    let buffer = "";
    for (;;) {
      armWatchdog();
      const { value, done } = await reader.read();
      if (done) return "eof";
      const receivedAt = performance.now();
      const { lines, remainder } = splitNdjsonLines(
        buffer,
        decoder.decode(value, { stream: true }),
      );
      buffer = remainder;
      if (lines.length) {
        const frame = parseJson(lines[lines.length - 1]);
        if (clockOffset !== null && Number.isFinite(frame?.server_monotonic_ms)) {
          const upper = receivedAt - frame.server_monotonic_ms;
          clockOffset = Math.min(clockOffset, upper);
        }
        onFrame(frame, receivedAt, { clockOffset, requestedAt });
      }
    }
  } finally {
    clearTimeout(watchdog);
    if (reader) {
      try {
        reader.releaseLock();
      } catch {
        // Stream already closed.
      }
    }
  }
}
