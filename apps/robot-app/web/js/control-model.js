/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

/**
 * Pure leaf helpers for body-joint & head-gimbal control surfaces:
 * - Honest validity/measurement checks (`isBodyJointValid`, `isGimbalAxisMeasured`, `resolveGimbalAxisTargetDeg`)
 * - 0 ms leading-edge single-flight coalescing sender (`createCoalescedSender`)
 * - Anti-snap-back slider settle guard (`createSliderSettleGuard`)
 * - Backend-SSOT safety/gimbal UI state derivation (`deriveSafetyUiState`, `deriveGimbalControlFlags`)
 */

import {
  DEG_TO_RAD,
  RAD_TO_DEG,
  deriveSnapshotPermissions,
  formatApiError,
  formatDeg,
  getSnapshotPermissions,
  setText,
} from "./dom.js";

export { DEG_TO_RAD, RAD_TO_DEG, formatDeg };

export const BODY_SETTLE_WINDOW_MS = 260;
export const BODY_SETTLE_EPSILON_DEG = 0.75;
export const GIMBAL_SETTLE_WINDOW_MS = 260;
export const GIMBAL_SETTLE_EPSILON_DEG = 0.75;
export const DEFAULT_JOINT_STEP_DEG = 0.5;

export const GIMBAL_ROLE_TO_HAL_SLOT = Object.freeze({
  yaw: 0,
  pitch: 1,
  roll: 2,
});

export function resolveGimbalHalSlot(spec, fallbackIdx = -1) {
  if (Number.isInteger(spec?.slot) && spec.slot >= 0 && spec.slot < 3) {
    return spec.slot;
  }
  const role = typeof spec?.role === "string" ? spec.role.trim().toLowerCase() : "";
  if (role in GIMBAL_ROLE_TO_HAL_SLOT) {
    return GIMBAL_ROLE_TO_HAL_SLOT[role];
  }
  return Number.isInteger(fallbackIdx) && fallbackIdx >= 0 && fallbackIdx < 3 ? fallbackIdx : -1;
}

export function computeInwardSliderBoundsDeg(minRad, maxRad) {
  const displayMinDeg = minRad * RAD_TO_DEG;
  const displayMaxDeg = maxRad * RAD_TO_DEG;
  const inwardMinDeg = Math.ceil(displayMinDeg * 10) / 10;
  const inwardMaxDeg = Math.floor(displayMaxDeg * 10) / 10;
  if (inwardMinDeg < inwardMaxDeg) {
    return {
      sliderMinDeg: inwardMinDeg,
      sliderMaxDeg: inwardMaxDeg,
      displayMinDeg,
      displayMaxDeg,
    };
  }
  return {
    sliderMinDeg: displayMinDeg,
    sliderMaxDeg: displayMaxDeg,
    displayMinDeg,
    displayMaxDeg,
  };
}

export function resolveJointStepDeg(spec) {
  if (spec && Number.isFinite(spec.ui_step_rad) && spec.ui_step_rad > 0) {
    return Math.max(0.01, Math.round(spec.ui_step_rad * RAD_TO_DEG * 1000) / 1000);
  }
  return DEFAULT_JOINT_STEP_DEG;
}

export function clampToLimits(value, minVal, maxVal) {
  if (!Number.isFinite(value)) return value;
  if (Number.isFinite(minVal) && Number.isFinite(maxVal) && minVal < maxVal) {
    return Math.max(minVal, Math.min(maxVal, value));
  }
  return value;
}

export function findGimbalSpecEntry(gimbalSpecs, gimbalAxes, axisName) {
  if (Array.isArray(gimbalSpecs)) {
    const idx = gimbalSpecs.findIndex((s) => s.name === axisName || s.role === axisName);
    if (idx >= 0) {
      const spec = gimbalSpecs[idx];
      return { spec, idx, slot: resolveGimbalHalSlot(spec, idx) };
    }
  }
  if (Array.isArray(gimbalAxes)) {
    const fallbackIdx = gimbalAxes.indexOf(axisName);
    if (fallbackIdx >= 0) {
      return { spec: { name: axisName }, idx: fallbackIdx, slot: fallbackIdx };
    }
  }
  return null;
}

export function applyAxisSliderBounds(sliderEl, rangeEl, spec, currentDeg, hasCurrentValue) {
  if (hasValidLimits(spec)) {
    const bounds = computeInwardSliderBoundsDeg(spec.min_rad, spec.max_rad);
    sliderEl.min = String(bounds.sliderMinDeg);
    sliderEl.max = String(bounds.sliderMaxDeg);
    sliderEl.step = String(resolveJointStepDeg(spec));
    if (hasCurrentValue && Number.isFinite(currentDeg)) {
      sliderEl.value = String(currentDeg);
    }
    setText(rangeEl, `${formatDeg(bounds.displayMinDeg)} to ${formatDeg(bounds.displayMaxDeg)}`);
    return true;
  }
  sliderEl.removeAttribute("min");
  sliderEl.removeAttribute("max");
  setText(rangeEl, "Limits unavailable");
  return false;
}

/**
 * Builds a partial-axis (or multi-axis) `POST /api/control/gimbal` move payload using
 * `{ cmd: "move", targets_deg: { [axis]: deg } }`, allowing the backend to preserve omitted
 * axes authoritatively via `resolve_gimbal_axis_rad`.
 */
export function buildGimbalMovePayload(gimbalSpecs, targetsDeg, expectedGimbalGeneration = 0) {
  if (!targetsDeg || typeof targetsDeg !== "object") {
    return { ok: false, reason: "missing_targets" };
  }
  const hasSpecs = Array.isArray(gimbalSpecs) && gimbalSpecs.length > 0;
  const declaredAxes = new Map();
  if (hasSpecs) {
    for (const spec of gimbalSpecs) {
      const role = typeof spec?.role === "string" ? spec.role.trim().toLowerCase() : "";
      const name = typeof spec?.name === "string" ? spec.name.trim() : "";
      const canonical = role || name;
      if (!canonical) continue;
      if (role) declaredAxes.set(role, canonical);
      if (name) declaredAxes.set(name, canonical);
    }
  } else {
    for (const role of Object.keys(GIMBAL_ROLE_TO_HAL_SLOT)) {
      declaredAxes.set(role, role);
    }
  }

  const normalizedTargets = {};
  let axisCount = 0;
  for (const [rawKey, rawVal] of Object.entries(targetsDeg)) {
    const key = String(rawKey || "").trim();
    const canonical = declaredAxes.get(key) ?? declaredAxes.get(key.toLowerCase());
    if (!canonical) {
      return { ok: false, reason: "undeclared_axis", axis: key };
    }
    if (typeof rawVal !== "number" || !Number.isFinite(rawVal)) {
      return { ok: false, reason: "invalid_target", axis: canonical };
    }
    normalizedTargets[canonical] = rawVal;
    axisCount += 1;
  }
  if (axisCount === 0) {
    return { ok: false, reason: "missing_targets" };
  }
  const body = { cmd: "move", targets_deg: normalizedTargets };
  if (Number.isInteger(expectedGimbalGeneration) && expectedGimbalGeneration > 0) {
    body.expected_gimbal_generation = expectedGimbalGeneration;
  }
  return { ok: true, body };
}

export function hasValidLimits(obj) {
  return Boolean(
    obj && Number.isFinite(obj.min_rad) && Number.isFinite(obj.max_rad) && obj.min_rad < obj.max_rad,
  );
}

export function isBodyJointValid(joint) {
  return Boolean(joint && joint.valid === true && Number.isFinite(joint.position_rad));
}

export function isGimbalAxisMeasured(gimbal, slot) {
  if (!gimbal || gimbal.stale === true || !Number.isInteger(slot) || slot < 0) return false;
  if (typeof gimbal.valid_mask !== "number" || (gimbal.valid_mask & (1 << slot)) === 0) return false;
  return Array.isArray(gimbal.position_rad) && Number.isFinite(gimbal.position_rad[slot]);
}

export function resolveGimbalAxisAngleRad(gimbal, slot) {
  if (!gimbal || gimbal.stale === true || !Number.isInteger(slot) || slot < 0) return null;
  if (isGimbalAxisMeasured(gimbal, slot)) {
    return gimbal.position_rad[slot];
  }
  const mode = Array.isArray(gimbal.axis_modes) ? gimbal.axis_modes[slot] : "";
  const cmdRad = Array.isArray(gimbal.commanded_rad) ? gimbal.commanded_rad[slot] : NaN;
  if (mode === "command_only" && Number.isFinite(cmdRad)) {
    return cmdRad;
  }
  return null;
}

export function resolveGimbalAxisTargetDeg(gimbal, slot) {
  const rad = resolveGimbalAxisAngleRad(gimbal, slot);
  return rad === null ? null : rad * RAD_TO_DEG;
}

export function formatGimbalAxisReadout(gimbal, slot) {
  if (!gimbal || gimbal.stale === true || !Number.isInteger(slot) || slot < 0) return "—";
  if (isGimbalAxisMeasured(gimbal, slot)) {
    return formatDeg(gimbal.position_rad[slot] * RAD_TO_DEG);
  }
  const mode = Array.isArray(gimbal.axis_modes) ? gimbal.axis_modes[slot] : "";
  const cmdRad = Array.isArray(gimbal.commanded_rad) ? gimbal.commanded_rad[slot] : NaN;
  if (mode === "command_only" && Number.isFinite(cmdRad)) {
    return `${formatDeg(cmdRad * RAD_TO_DEG)} (target)`;
  }
  return "—";
}

/**
 * 0 ms leading-edge single-flight coalescing sender shared by body jog, gimbal move, and skill input.
 */
export function createCoalescedSender(sendFn) {
  let inFlight = false;
  let hasPending = false;
  let pendingPayload = undefined;
  let pendingEpoch = 0;
  let epoch = 0;
  let activePromise = null;

  async function runLoop() {
    inFlight = true;
    try {
      while (hasPending) {
        hasPending = false;
        const nextPayload = pendingPayload;
        const nextEpoch = pendingEpoch;
        pendingPayload = undefined;
        if (nextEpoch !== epoch) continue;
        await sendFn(nextPayload, nextEpoch);
      }
    } finally {
      inFlight = false;
      activePromise = null;
    }
  }

  return {
    send(payload) {
      pendingPayload = payload;
      pendingEpoch = epoch;
      hasPending = true;
      if (!inFlight) activePromise = runLoop();
      return activePromise;
    },
    cancelPending() {
      hasPending = false;
      pendingPayload = undefined;
    },
    invalidate() {
      epoch += 1;
      hasPending = false;
      pendingPayload = undefined;
      return epoch;
    },
    currentEpoch() {
      return epoch;
    },
    isBusy() {
      return inFlight || hasPending;
    },
  };
}

export function createSliderSettleGuard({
  settleWindowMs = BODY_SETTLE_WINDOW_MS,
  epsilon = BODY_SETTLE_EPSILON_DEG,
  nowFn = () => (typeof performance !== "undefined" ? performance.now() : Date.now()),
} = {}) {
  let dragging = false;
  let commandedKey = "";
  let commandedValue = NaN;
  let settleUntilMs = 0;

  return {
    beginDrag() {
      dragging = true;
    },
    endDrag() {
      dragging = false;
    },
    recordCommand(key, value) {
      if (!key || !Number.isFinite(value)) return;
      commandedKey = key;
      commandedValue = value;
      settleUntilMs = nowFn() + settleWindowMs;
    },
    clear() {
      dragging = false;
      commandedKey = "";
      commandedValue = NaN;
      settleUntilMs = 0;
    },
    isDragging() {
      return dragging;
    },
    shouldHold(key, measuredValue, senderBusy = false) {
      if (dragging || senderBusy) return true;
      if (commandedKey !== key || !Number.isFinite(commandedValue)) return false;
      if (Number.isFinite(measuredValue) && Math.abs(measuredValue - commandedValue) <= epsilon) {
        settleUntilMs = 0;
        return false;
      }
      return nowFn() < settleUntilMs;
    },
  };
}

/**
 * Pure 3-state E-Stop button derivation consuming unified `getSnapshotPermissions(snap)`:
 * - `"ready"` (`action: "trip"`): normal E-Stop trigger
 * - `"clear"` (`action: "clear"`): clearable inhibit (`perms.clearPermitted`)
 * - `"latched"` (`action: "trip"`): latched/inhibited while offline, stale, or blocked
 */
export function deriveSafetyUiState(snap) {
  const perms = getSnapshotPermissions(snap);
  const safety = snap?.safety || {};
  const latched = perms.estopLatched;
  const bootInhibited = Boolean(
    safety.boot_inhibited === true || safety.inhibit_reason === "boot_inhibited",
  );
  const clearRequired = perms.clearRequired;
  const clearPermitted = perms.clearPermitted;
  const isBootOnly = bootInhibited && !latched;

  const liveFaultMask = Number(safety.live_fault_mask ?? 0);
  const latchedFaultMask = Number(safety.latched_fault_mask ?? 0);

  let action = "trip";
  let buttonState = "ready";
  let buttonLabel = "E-Stop";
  let buttonTitle = "Emergency stop";

  if (clearRequired && clearPermitted) {
    action = "clear";
    buttonState = "clear";
    buttonLabel = isBootOnly ? "Clear boot inhibit" : "Clear E-Stop";
    buttonTitle = isBootOnly
      ? "Clear hardware boot inhibit"
      : latchedFaultMask !== 0
        ? "Transient hardware fault recovered · Click to clear E-Stop"
        : "Clear latched E-Stop";
  } else if (clearRequired) {
    buttonState = "latched";
    buttonLabel = isBootOnly ? "Boot inhibited" : "E-Stop latched";
    if (!perms.connected) {
      buttonTitle = "Clear blocked · Robot offline";
    } else if (!perms.telemetryFresh) {
      buttonTitle = "Clear blocked · Telemetry stale";
    } else if (liveFaultMask !== 0) {
      buttonTitle = "Clear blocked · Active hardware fault";
    } else if (Number(safety.unconfirmed_mask ?? 0) !== 0) {
      buttonTitle = "Clear blocked · Unconfirmed joint telemetry";
    } else if (safety.motion_gate === "emergency_unavailable") {
      buttonTitle = "Clear blocked · Safety channel unavailable";
    } else if (Number(safety.estop_epoch ?? 0) === 0) {
      buttonTitle = "Clear blocked · Waiting for safety state";
    } else {
      buttonTitle = "Clear blocked · Hardware safety conditions not met";
    }
  }

  return {
    latched,
    isBootOnly,
    inhibited: perms.inhibited,
    inhibitReason: perms.inhibitReason,
    clearRequired,
    clearAllowed: clearPermitted,
    clearPermitted,
    clearDisabled: !clearPermitted,
    action,
    buttonState,
    buttonLabel,
    buttonTitle,
  };
}

export function applyEstopButtonState(btn, safetyUi) {
  if (!btn || !safetyUi) return;
  btn.dataset.estopState = safetyUi.buttonState;
  btn.title = safetyUi.buttonTitle;
  setText(btn, safetyUi.buttonLabel);
}

/**
 * Pure head-gimbal command availability (`Home / Calibrate / Move / Stop`) consuming
 * backend authoritative `gimbal.commands` and unified `snap.permissions` SSOT.
 */
export function deriveGimbalControlFlags({
  permissions = null,
  gimbal = null,
  hasAxisLimits = true,
} = {}) {
  const perms =
    permissions && typeof permissions === "object"
      ? permissions
      : deriveSnapshotPermissions(null);
  const live = Boolean(perms.motionAllowed);
  const exitUnreachableOrStale = !perms.connected || !perms.telemetryFresh;
  const gimbalStale = !gimbal || gimbal.stale === true;
  const stopped = Boolean(gimbal?.stopped);
  const cmds = gimbal?.commands && typeof gimbal.commands === "object" ? gimbal.commands : null;

  // Ordinary actions rely strictly on backend-projected `gimbal.commands` (fail closed when absent).
  const canHome = Boolean(cmds?.can_home) && live && !gimbalStale;
  const canCalibrate = Boolean(cmds?.can_calibrate) && live && !gimbalStale;
  const canMove = Boolean(cmds?.can_move) && live && !gimbalStale;
  const canStop = Boolean(
    (cmds ? cmds.can_stop : Boolean(gimbal) && !stopped) ||
      gimbalStale ||
      exitUnreachableOrStale,
  );

  return {
    canHome,
    canCalibrate,
    canMove,
    canStop,
    homeDisabled: !canHome,
    calibrateDisabled: !canCalibrate,
    moveDisabled: !canMove || !hasAxisLimits,
    stopDisabled: !canStop,
  };
}

export function formatGimbalActionStatus(cmd, res, err = null) {
  if (err) {
    return { message: err?.message || `Gimbal ${cmd} failed`, tone: "error" };
  }
  if (!res?.ok) {
    return {
      message: formatApiError(res?.data, `Gimbal ${cmd} rejected`),
      tone: "error",
    };
  }
  if (cmd === "stop") {
    const confirmed = res?.data?.stop_confirmed === true || res?.data?.status === "stopped";
    return confirmed
      ? { message: "Gimbal stopped", tone: "info" }
      : { message: "Gimbal stop accepted · Waiting for confirmation", tone: "warn" };
  }
  const acceptedLabels = {
    home: "Gimbal home accepted · Waiting for hardware",
    calibrate: "Gimbal calibration accepted · In progress",
  };
  return { message: acceptedLabels[cmd] || `Gimbal ${cmd} accepted`, tone: "info" };
}

export function formatEstopTripStatus(res, err = null) {
  if (err) {
    return {
      message: err?.message
        ? `E-Stop error: ${err.message} · Verify hardware`
        : "E-Stop error · Verify hardware immediately",
      tone: "error",
    };
  }
  const d = res?.data && typeof res.data === "object" ? res.data : {};
  if (d.hal_confirmed === true || (res?.ok && res?.status === 200 && d.status === "confirmed")) {
    return { message: "E-Stop confirmed by hardware", tone: "warn" };
  }
  if (
    d.dispatched === false ||
    res?.status === 503 ||
    d.status === "requested" ||
    d.status === "requested_unconfirmed" ||
    d.detailed_status === "requested_unconfirmed"
  ) {
    return {
      message: "E-Stop latched locally only · Hardware channel unavailable",
      tone: "error",
    };
  }
  if (d.dispatched === true || (res?.status === 202 && d.dispatched !== false)) {
    return {
      message: "E-Stop sent · Hardware confirmation pending · Verify hardware",
      tone: "warn",
    };
  }
  if (
    d.requested === true ||
    d.motion_gate === "estop_latched" ||
    d.motion_gate === "emergency_unavailable"
  ) {
    return {
      message: "E-Stop latched locally only · Hardware channel unavailable",
      tone: "error",
    };
  }
  return {
    message: formatApiError(d, `E-Stop failed (HTTP ${res?.status ?? "error"})`),
    tone: "error",
  };
}

function fmtMs(v, dp = 1) {
  return typeof v === "number" && Number.isFinite(v) ? `${v.toFixed(dp)} ms` : null;
}

/**
 * Formats the top-bar battery/bus power pill using strictly SSOT thresholds from
 * `body_electrical.limits` (derived from `limits.json` with zero hardcoded cell voltages).
 */
export function formatPowerHealthPill(el) {
  if (!el || typeof el !== "object") return null;
  const hasMinV = typeof el.min_bus_voltage_v === "number" && Number.isFinite(el.min_bus_voltage_v);
  if (!hasMinV) return null;
  const minV = el.min_bus_voltage_v;
  const hasMaxV = typeof el.max_bus_voltage_v === "number" && Number.isFinite(el.max_bus_voltage_v);
  const maxV = hasMaxV ? el.max_bus_voltage_v : minV;
  const spread = Math.max(0, maxV - minV);
  const vText = spread >= 0.2 ? `${minV.toFixed(1)}–${maxV.toFixed(1)} V` : `${minV.toFixed(1)} V`;
  const hasCur = typeof el.total_current_a === "number" && Number.isFinite(el.total_current_a);
  const text = hasCur && el.total_current_a >= 0.2 ? `${vText} · ${el.total_current_a.toFixed(1)} A` : vText;

  const lim = el.limits && typeof el.limits === "object" ? el.limits : null;
  const minLim = typeof lim?.min_voltage_v === "number" && Number.isFinite(lim.min_voltage_v) ? lim.min_voltage_v : null;
  const maxLim = typeof lim?.max_voltage_v === "number" && Number.isFinite(lim.max_voltage_v) ? lim.max_voltage_v : null;
  const maxTempLim = typeof lim?.max_temp_c === "number" && Number.isFinite(lim.max_temp_c) ? lim.max_temp_c : null;
  const maxTemp = typeof el.max_motor_temp_c === "number" && Number.isFinite(el.max_motor_temp_c) ? el.max_motor_temp_c : null;
  const span = minLim !== null && maxLim !== null && maxLim > minLim ? maxLim - minLim : null;

  const liveFaultJoints = Number(el.live_fault_joints ?? 0);
  const latchedFaultJoints = Number(el.latched_fault_joints ?? 0);
  const posInvalidJoints = Number(el.position_invalid_joints ?? 0);

  let tone = "ok";
  if (
    liveFaultJoints > 0 ||
    posInvalidJoints > 0 ||
    (span !== null && minV <= minLim + span * 0.15) ||
    (maxLim !== null && maxV > maxLim + 0.1) ||
    (maxTemp !== null && maxTempLim !== null && maxTemp >= maxTempLim)
  ) {
    tone = "danger";
  } else if (
    latchedFaultJoints > 0 ||
    (span !== null && minV <= minLim + span * 0.35) ||
    spread >= 0.5 ||
    (maxTemp !== null && maxTempLim !== null && maxTemp >= maxTempLim - 10)
  ) {
    tone = "warn";
  }
  const tipParts = [`Bus ${vText}`];
  if (el.min_voltage_joint) tipParts.push(`lowest ${el.min_voltage_joint}`);
  if (maxTemp !== null) tipParts.push(`max ${maxTemp} °C${el.hottest_joint ? ` (${el.hottest_joint})` : ""}`);
  if (hasCur) tipParts.push(`fleet ${el.total_current_a.toFixed(2)} A`);
  if (liveFaultJoints > 0) tipParts.push(`${liveFaultJoints} active fault`);
  else if (latchedFaultJoints > 0) tipParts.push(`${latchedFaultJoints} latched fault (clear E-Stop)`);
  if (posInvalidJoints > 0) tipParts.push(`${posInvalidJoints} encoder wrap`);
  return { text, tone, title: tipParts.join(" · ") };
}

/**
 * Formats one minimalist inline motor-health readout (`Temp · Voltage · Current · State`)
 * for the currently selected body joint in the Joints panel.
 */
export function formatSelectedJointHealth(joint, limits = null) {
  if (!joint || typeof joint !== "object") return null;
  const parts = [];
  const hasT = typeof joint.temperature_c === "number" && Number.isFinite(joint.temperature_c);
  const hasV = typeof joint.bus_voltage_v === "number" && Number.isFinite(joint.bus_voltage_v);
  const hasC = typeof joint.current_a === "number" && Number.isFinite(joint.current_a);
  const outOfRange =
    joint.valid === true &&
    Number.isFinite(joint.position_rad) &&
    hasValidLimits(joint) &&
    (joint.position_rad < joint.min_rad - 0.03 || joint.position_rad > joint.max_rad + 0.03);
  const isLiveFault = joint.live_fault === true;
  const isLatchedFault = !isLiveFault && joint.latched_fault === true;
  const isPositionInvalid = joint.position_invalid === true && joint.valid !== true;
  if (!hasT && !hasV && !hasC && !isLiveFault && !isLatchedFault && !isPositionInvalid && joint.valid !== false && !outOfRange) {
    return null;
  }
  if (hasT) parts.push(`${joint.temperature_c} °C`);
  if (hasV) parts.push(`${joint.bus_voltage_v.toFixed(1)} V`);
  if (hasC) parts.push(`${Math.abs(joint.current_a).toFixed(2)} A`);

  let stateLabel = joint.torque_on ? "Torqued" : "OK";
  let tone = "ok";
  if (isLiveFault) {
    stateLabel = "Active fault";
    tone = "danger";
  } else if (isPositionInvalid) {
    const raw = Number.isInteger(joint.raw_position_word) ? ` (raw ${joint.raw_position_word})` : "";
    stateLabel = `Encoder wrap${raw}`;
    tone = "danger";
  } else if (joint.valid === false) {
    stateLabel = "Offline";
    tone = "danger";
  } else if (isLatchedFault) {
    stateLabel = "Fault recovered · Clear E-Stop";
    tone = "warn";
  } else if (outOfRange) {
    stateLabel = joint.torque_on ? "Limit exceeded" : "Out of limit (standby)";
    tone = joint.torque_on ? "danger" : "warn";
  } else if (
    (typeof limits?.max_temp_c === "number" && hasT && joint.temperature_c >= limits.max_temp_c - 10) ||
    (typeof limits?.min_voltage_v === "number" &&
      typeof limits?.max_voltage_v === "number" &&
      hasV &&
      joint.bus_voltage_v <= limits.min_voltage_v + (limits.max_voltage_v - limits.min_voltage_v) * 0.35)
  ) {
    tone = "warn";
  }
  parts.push(stateLabel);
  return { text: parts.join(" · "), tone };
}

/**
 * Projects full-system latency and body electrical/thermal health into concise aligned lines
 * for Tools -> Host diagnostics (strictly omitting absent/inactive channels rather than faking 0).
 */
export function formatSystemLatencyLines(snap) {
  if (!snap || typeof snap !== "object") return [];
  const lines = [];
  const el = snap.body_electrical;
  if (el && typeof el === "object") {
    const parts = [];
    if (typeof el.min_bus_voltage_v === "number" && Number.isFinite(el.min_bus_voltage_v)) {
      const span =
        typeof el.max_bus_voltage_v === "number" &&
        Number.isFinite(el.max_bus_voltage_v) &&
        Math.abs(el.max_bus_voltage_v - el.min_bus_voltage_v) >= 0.1
          ? `${el.min_bus_voltage_v.toFixed(1)}–${el.max_bus_voltage_v.toFixed(1)} V`
          : `${el.min_bus_voltage_v.toFixed(1)} V`;
      parts.push(`Bus ${span}`);
    }
    if (typeof el.total_current_a === "number" && Number.isFinite(el.total_current_a)) {
      const peak =
        typeof el.peak_current_a === "number" && Number.isFinite(el.peak_current_a) && el.peak_current_a > 0
          ? ` (peak ${el.peak_current_a.toFixed(2)} A${el.peak_current_joint ? ` ${el.peak_current_joint}` : ""})`
          : "";
      parts.push(`${el.total_current_a.toFixed(2)} A${peak}`);
    }
    if (typeof el.max_motor_temp_c === "number" && Number.isFinite(el.max_motor_temp_c)) {
      const hot = el.hottest_joint ? ` (${el.hottest_joint})` : "";
      parts.push(`Max ${el.max_motor_temp_c} °C${hot}`);
    }
    if (typeof el.total_joints === "number" && el.total_joints > 0) {
      let motorSummary = `${el.online_joints ?? 0}/${el.total_joints} online`;
      if (Number(el.torqued_joints) > 0) motorSummary += ` · ${el.torqued_joints} torqued`;
      if (Number(el.live_fault_joints) > 0) motorSummary += ` · ${el.live_fault_joints} active fault`;
      if (Number(el.latched_fault_joints) > 0) motorSummary += ` · ${el.latched_fault_joints} latched fault`;
      if (Number(el.unconfirmed_joints) > 0) motorSummary += ` · ${el.unconfirmed_joints} unconf`;
      if (Number(el.position_invalid_joints) > 0) motorSummary += ` · ${el.position_invalid_joints} encoder wrap`;
      parts.push(motorSummary);
    }
    if (parts.length > 0) lines.push(`Power   ${parts.join(" · ")}`);
  }

  const media = snap.host_health?.media;
  if (media && typeof media === "object") {
    const mParts = [];
    if (typeof media.aec_mode === "string" && media.aec_mode) {
      mParts.push(`AEC ${media.aec_mode}`);
    }
    if (Number.isFinite(media.playback_xruns) || Number.isFinite(media.capture_xruns)) {
      mParts.push(`XRUN play ${Number(media.playback_xruns) || 0} / cap ${Number(media.capture_xruns) || 0}`);
    }
    if (typeof media.video_fps === "number" && Number.isFinite(media.video_fps)) {
      const drops = Number(media.video_dropped_frames) || 0;
      mParts.push(`Cam ${media.video_fps.toFixed(1)} fps (drop ${drops})`);
    }
    if (mParts.length > 0) lines.push(`Media   ${mParts.join(" · ")}`);
  }

  const lat = snap.latency;
  if (!lat || typeof lat !== "object") return lines;

  const ctrl = lat.control;
  if (ctrl && typeof ctrl === "object") {
    const p = fmtMs(ctrl.period_ms);
    const j = fmtMs(ctrl.jitter_max_ms);
    const rt = fmtMs(ctrl.rt_compute_ms);
    const parts = [];
    if (p) parts.push(j ? `${p} (±${j})` : p);
    if (rt) parts.push(`RT ${rt}`);
    const ort = fmtMs(ctrl.policy_infer_ms);
    if (ort) {
      const ortMax = fmtMs(ctrl.policy_infer_max_ms);
      parts.push(ortMax ? `ORT ${ort} (max ${ortMax})` : `ORT ${ort}`);
    }
    if (Number(ctrl.inference_misses) > 0) parts.push(`Miss ${ctrl.inference_misses}`);
    if (Number(ctrl.congestion_drops) > 0) parts.push(`Drop ${ctrl.congestion_drops}`);
    if (parts.length > 0) lines.push(`Loop    ${parts.join(" · ")}`);

    const mParts = [];
    const ipc = fmtMs(ctrl.body_ipc_ms);
    if (ipc) mParts.push(`IPC ${ipc}`);
    const bus = fmtMs(ctrl.body_bus_read_ms);
    mParts.push(bus ? `Bus read ${bus}` : "Bus standby");
    if (mParts.length > 0) lines.push(`Motors  ${mParts.join(" · ")}`);
  }

  const sens = lat.sensors;
  if (sens && typeof sens === "object") {
    const imu = fmtMs(sens.imu_age_ms);
    if (imu) {
      const imuMax = fmtMs(sens.imu_age_max_ms);
      const span = fmtMs(sens.imu_span_ms);
      const imuParts = [imuMax ? `${imu} (max ${imuMax})` : imu];
      if (span) imuParts.push(`Span ${span}`);
      lines.push(`IMU     ${imuParts.join(" · ")}`);
    }
    const aux = [];
    const g = fmtMs(sens.gimbal_age_ms);
    if (g) aux.push(`Gimbal ${g}`);
    const t = fmtMs(sens.touch_age_ms, 0);
    if (t) aux.push(`Touch ${t}`);
    const pr = fmtMs(sens.pressure_age_ms, 0);
    if (pr) aux.push(`Press ${pr}`);
    if (aux.length > 0) lines.push(`Sensors ${aux.join(" · ")}`);
  }

  const pipe = lat.pipeline;
  const uiParts = [];
  if (pipe && typeof pipe === "object") {
    const rpc = fmtMs(pipe.core_rpc_ms);
    if (rpc) uiParts.push(`Core ${rpc}`);
    const snapAge = fmtMs(pipe.snapshot_age_ms);
    if (snapAge) uiParts.push(`Snap ${snapAge}`);
  }
  if (typeof snap._sse_dt_ms === "number" && Number.isFinite(snap._sse_dt_ms)) {
    const sseMax =
      typeof snap._sse_dt_max_ms === "number" && Number.isFinite(snap._sse_dt_max_ms)
        ? ` (max ${snap._sse_dt_max_ms} ms)`
        : "";
    uiParts.push(`SSE ${snap._sse_dt_ms} ms${sseMax}`);
  }
  if (uiParts.length > 0) lines.push(`UI/RPC  ${uiParts.join(" · ")}`);

  const voice = lat.voice;
  if (voice && typeof voice === "object" && Number(voice.tts_chunks) > 0) {
    const vParts = [];
    if (typeof voice.ttfa_ms === "number" && Number.isFinite(voice.ttfa_ms)) {
      vParts.push(`TTFA ${voice.ttfa_ms} ms`);
    }
    if (typeof voice.tts_gap_max_ms === "number" && Number.isFinite(voice.tts_gap_max_ms)) {
      vParts.push(`TTS max gap ${voice.tts_gap_max_ms} ms`);
    }
    if (vParts.length > 0) lines.push(`Voice   ${vParts.join(" · ")}`);
  }
  return lines;
}
