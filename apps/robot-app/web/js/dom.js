/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

/**
 * Pure leaf DOM, snapshot permission derivation, status banner, and numeric measurement helpers.
 */

export const RAD_TO_DEG = 180 / Math.PI;
export const DEG_TO_RAD = Math.PI / 180;

const EMPTY_PERMISSIONS = Object.freeze({
  hasSnapshot: false,
  connected: false,
  telemetryFresh: false,
  motionAllowed: false,
  readOnly: false,
  estopLatched: false,
  inhibited: false,
  inhibitReason: "",
  clearRequired: false,
  clearPermitted: false,
});

export function formatDeg(deg) {
  if (!Number.isFinite(deg)) return "—";
  const norm = Math.abs(deg) < 0.05 ? 0 : deg;
  return `${norm.toFixed(1)}°`;
}

/**
 * Backend-authoritative safety inhibition check consuming `snap.safety` directly.
 */
export function isSafetyInhibited(snap) {
  const safety = snap?.safety;
  if (!safety || typeof safety !== "object") return false;
  if (safety.read_only === true) return true;
  if (typeof safety.motion_allowed === "boolean") {
    return !safety.motion_allowed;
  }
  const gate = typeof safety.motion_gate === "string" ? safety.motion_gate : "";
  return Boolean(
    safety.estop_latched === true ||
      safety.local_estop_latched === true ||
      safety.hardware_inhibited === true ||
      (gate !== "" && gate !== "ready"),
  );
}

/**
 * Resolves the backend-authoritative inhibit reason from `snap.safety`.
 */
export function resolveInhibitReason(snap) {
  const safety = snap?.safety;
  if (!safety || typeof safety !== "object") return "";
  if (typeof safety.inhibit_reason === "string" && safety.inhibit_reason && safety.inhibit_reason !== "none") {
    return safety.inhibit_reason;
  }
  const gate = typeof safety.motion_gate === "string" ? safety.motion_gate : "";
  if (gate && gate !== "ready") return gate;
  if (safety.estop_latched === true || safety.local_estop_latched === true) return "estop_latched";
  if (safety.read_only === true) return "read_only_mode";
  return "";
}

/**
 * Single authoritative UI permission derivation from one snapshot:
 * `connected`, `telemetryFresh`, `motionAllowed`, `readOnly`, `estopLatched`, and `clearPermitted`.
 * Stamped once at SSE ingestion via `stampSnapshotPermissions` and consumed uniformly across panels.
 */
export function deriveSnapshotPermissions(snap) {
  if (!snap || typeof snap !== "object") return EMPTY_PERMISSIONS;
  const safety = snap.safety && typeof snap.safety === "object" ? snap.safety : {};
  const connected = snap.sse_disconnected !== true && snap.core_connected !== false;
  const telemetryFresh = connected && snap.stale !== true;
  const readOnly = Boolean(safety.read_only === true);
  const estopLatched = Boolean(safety.estop_latched === true || safety.local_estop_latched === true);
  const bootInhibited = Boolean(
    safety.boot_inhibited === true || safety.inhibit_reason === "boot_inhibited",
  );
  const inhibited = isSafetyInhibited(snap);
  const inhibitReason = resolveInhibitReason(snap);
  const clearRequired =
    typeof safety.clear_required === "boolean"
      ? safety.clear_required
      : Boolean(estopLatched || bootInhibited || safety.output_inhibited);
  const motionAllowed = telemetryFresh && !inhibited && !readOnly;
  const clearPermitted = telemetryFresh && !readOnly && clearRequired && safety.clear_allowed === true;
  return Object.freeze({
    hasSnapshot: true,
    connected,
    telemetryFresh,
    motionAllowed,
    readOnly,
    estopLatched,
    inhibited,
    inhibitReason,
    clearRequired,
    clearPermitted,
  });
}

export function stampSnapshotPermissions(snap) {
  if (!snap || typeof snap !== "object") return EMPTY_PERMISSIONS;
  const perms = deriveSnapshotPermissions(snap);
  if (Object.isExtensible(snap)) snap.permissions = perms;
  return perms;
}

export function getSnapshotPermissions(snap) {
  if (!snap || typeof snap !== "object") return EMPTY_PERMISSIONS;
  return snap.permissions ?? deriveSnapshotPermissions(snap);
}

export function isOrdinaryMotionAllowed(snap) {
  const perms = getSnapshotPermissions(snap);
  return perms.connected && perms.telemetryFresh && perms.motionAllowed;
}

/**
 * Unified Studio telemetry & motion freshness state:
 * `"disconnected" | "inhibited" | "stale" | "live"`.
 */
export function resolveFreshnessState(snap) {
  const perms = getSnapshotPermissions(snap);
  if (!perms.connected) return "disconnected";
  if (!perms.telemetryFresh) return "stale";
  if (!perms.motionAllowed) return "inhibited";
  return "live";
}

export function formatInhibitReason(reason) {
  const raw = String(reason || "").trim();
  if (!raw) return "";
  switch (raw.toLowerCase()) {
    case "none":
      return "";
    case "boot_inhibited":
      return "boot inhibit";
    case "estop_latched":
      return "E-Stop latched";
    case "hardware_fault":
      return "hardware fault";
    case "emergency_unavailable":
      return "safety channel unavailable";
    case "read_only_mode":
      return "read-only mode";
    default:
      return raw.replace(/_/g, " ");
  }
}

export function resolveConnectionState(snap) {
  const perms = getSnapshotPermissions(snap);
  if (!perms.connected) {
    return {
      state: "unavailable",
      label: "Offline",
      title: snap?.sse_disconnected ? "Stream offline" : "Offline",
    };
  }
  if (!perms.telemetryFresh) {
    return { state: "stale", label: "Stale", title: "Telemetry stale" };
  }
  if (!perms.motionAllowed) {
    const reason = formatInhibitReason(perms.inhibitReason) || "safety inhibit";
    return { state: "unavailable", label: "Inhibited", title: `Motion inhibited (${reason})` };
  }
  return { state: "available", label: "Connected", title: "Connected" };
}

export function element(id) {
  return typeof document !== "undefined" ? document.getElementById(id) : null;
}

export function setText(el, text) {
  if (!el) return;
  const next = text ?? "";
  if (el.textContent !== next) el.textContent = next;
}

export function setStatusBanner(el, message, tone = "info") {
  if (!el) return;
  if (!message) {
    el.hidden = true;
    delete el.dataset.tone;
    setText(el, "");
    return;
  }
  el.hidden = false;
  el.dataset.tone = tone;
  setText(el, message);
}

export function formatMeasurement(value, unit = "") {
  if (!Number.isFinite(value)) return "—";
  const rounded = Math.abs(value) < 0.0005 ? 0 : value;
  return `${rounded.toFixed(3)}${unit}`;
}

export function formatApiError(data, fallback = "Request failed") {
  const err = typeof data?.error === "string" ? data.error.trim() : "";
  if (err) return err;
  const code = typeof data?.code === "string" ? data.code.trim() : "";
  if (!code) return fallback;
  const known = formatInhibitReason(code);
  if (known) return known.charAt(0).toUpperCase() + known.slice(1);
  const clean = code.replace(/[_-]+/g, " ").trim();
  return clean ? clean.charAt(0).toUpperCase() + clean.slice(1) : fallback;
}
