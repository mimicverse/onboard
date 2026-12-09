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

export const decimalId = (value) =>
  typeof value === "string" && /^(0|[1-9]\d{0,19})$/.test(value);

export const canControl = () => !document.hidden && document.hasFocus();

export const consoleInstance =
  document.querySelector('meta[name="console-instance"]').content;

export const mediaOrigin =
  document.querySelector('meta[name="media-origin"]').content;

export const taskConfigured =
  document.body.dataset.taskConfigured === "true";

let consoleChangedFlag = false;
let motionCatalogRevision;
let operationNumber = crypto.getRandomValues(new BigUint64Array(1))[0] >> 1n;

export const isConsoleChanged = () => consoleChangedFlag;

export function setMotionCatalogRevision(revision) {
  motionCatalogRevision = revision;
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
  element("console-reload").hidden = false;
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
    (path.startsWith("/api/motion/") ||
      path.startsWith("/api/control/simulation-reset/") ||
      path === "/api/realtime")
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

export async function call(path, options = {}) {
  const response = await consoleFetch(path, options);
  const value = JSON.parse(await response.text(), (_, item, context) => {
    if (typeof item === "number" && Number.isInteger(item) && !Number.isSafeInteger(item)) {
      return context.source;
    }
    return item;
  });
  if (consoleChangedFlag) {
    throw Error("The Console restarted. Reload this tab to continue.");
  }
  return { status: response.status, headers: response.headers, value };
}
