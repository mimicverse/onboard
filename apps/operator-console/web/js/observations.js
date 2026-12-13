/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

import {
  BROWSER_READ_TIMEOUT_MS,
  FEEDBACK_REFRESH_MS,
  call,
  consumeNdjsonStream,
  element,
  formatMeasurement,
  isConsoleChanged,
  setText,
} from "./api.js";
import { services } from "./bus.js";

const MIN_OBSERVATION_REFRESH_MS = 50;
const STREAM_RETRY_COOLDOWN_MS = 5000;

const GIMBAL_FAULT_LABELS = {
  0: "None",
  1: "Driver fault",
  2: "Overcurrent",
  3: "Overtemperature",
  4: "Undervoltage",
  5: "Overvoltage",
  6: "Encoder fault",
  7: "IMU fault",
  8: "Communication watchdog",
  9: "Calibration timeout",
  10: "Calibration range invalid",
  11: "Calibration stall",
  12: "Position limit exceeded",
  13: "Tracking error",
  14: "Command rejected",
  15: "Motor phase open",
  29: "Body reference fault",
  31: "Home search failed",
  32: "Initialization locked (power-cycle required)",
  33: "Calibration blocked",
  34: "Pitch command fault",
  35: "Commutation fault",
};

export function formatGimbalFault(code) {
  if (!Number.isInteger(code) || code === 0) return "0";
  const label = GIMBAL_FAULT_LABELS[code];
  return label ? `${code} (${label})` : String(code);
}

let gimbalBodyExpiry;
let bodyFeedbackExpiry;
let standbyFeedbackExpiry;
let latestObservation;

export function nextObservationDelay(value, requestedAt, now = performance.now()) {
  const windows = [
    value?.standby_feedback_valid_for_ms,
    value?.body_feedback_valid_for_ms,
    value?.gimbal?.body_joints_valid_for_ms,
    value?.gimbal_observation?.gimbal?.body_joints_valid_for_ms,
  ].filter((ms) => Number.isFinite(ms) && ms > 0);
  if (!windows.length) return FEEDBACK_REFRESH_MS;
  const elapsed = Math.max(0, now - requestedAt);
  const shortestRemaining = Math.min(...windows) - elapsed;
  return Math.max(
    MIN_OBSERVATION_REFRESH_MS,
    Math.min(FEEDBACK_REFRESH_MS, Math.floor(shortestRemaining / 2)),
  );
}

function syncJointList(list, entries) {
  while (list.children.length > entries.length) {
    list.lastElementChild.remove();
  }
  for (let index = 0; index < entries.length; index++) {
    const { text, fault } = entries[index];
    let row = list.children[index];
    if (!row) {
      row = document.createElement("li");
      list.append(row);
    }
    if (row.textContent !== text) row.textContent = text;
    if (fault) {
      if (row.dataset.telemetry !== "fault") row.dataset.telemetry = "fault";
    } else if ("telemetry" in row.dataset) {
      delete row.dataset.telemetry;
    }
  }
}

export function gimbalPitchReference(estimate) {
  if (!estimate) return undefined;
  // The original status layout omits the calibration reference.
  return {
    CalibrationAlignment: "calibration alignment",
    CommandCenter: "command center",
  }[estimate.pitch_reference ?? "CalibrationAlignment"];
}

function showMotorMeasurements(binding, position, ageUnknown = false) {
  const jointMode = services.getJointMode();
  const angleFor = (name, expected) => (binding && binding === expected ? position(name) : undefined);
  const measured = (angle) =>
    Number.isFinite(angle)
      ? `${formatMeasurement(angle, " rad")}${ageUnknown ? " · source age unknown" : ""}`
      : "—";
  if (jointMode?.joint_limits?.length) {
    const joint = element("jog-joint").value;
    const target = element("jog-position");
    const angle = angleFor(joint, jointMode.binding);
    const unset = element("jog-target").textContent === "—";
    const available = Number.isFinite(angle);
    element("jog-measured").textContent =
      unset && joint && !available ? "Waiting for feedback" : measured(angle);
    if (unset) {
      if (!available) {
        delete target.dataset.measuredStart;
      } else if (!target.matches(":active")) {
        target.value = angle;
        target.dataset.measuredStart = "true";
      }
    }
  }
}

services.showMotorMeasurements = showMotorMeasurements;

function observationStatus(state, text) {
  const status = element("observation-status");
  status.dataset.state = state;
  if (status.textContent !== text) status.textContent = text;
}

function showGimbalPose(binding, frame, expires) {
  clearTimeout(gimbalBodyExpiry);
  const remaining = expires - performance.now();
  const body = remaining > 0 ? frame?.body_joints : undefined;
  if (body) {
    gimbalBodyExpiry = setTimeout(
      () => {
        showGimbalPose(binding, frame, expires);
        if (latestObservation && element("robot-canvas")) {
          const cleared = { ...latestObservation };
          if (cleared.gimbal?.body_joints) {
            cleared.gimbal = { ...cleared.gimbal, body_joints: undefined };
          }
          if (cleared.gimbal_observation?.gimbal?.body_joints) {
            cleared.gimbal_observation = {
              ...cleared.gimbal_observation,
              gimbal: { ...cleared.gimbal_observation.gimbal, body_joints: undefined },
            };
          }
          latestObservation = cleared;
          window.dispatchEvent(new CustomEvent("onboard-observations", { detail: cleared }));
        }
      },
      Math.min(Math.ceil(remaining), 2 ** 31 - 1),
    );
  }
  const estimate = frame?.estimate;
  const pitchReference = gimbalPitchReference(estimate);
  const pitch =
    estimate &&
    `Pitch ${formatMeasurement(estimate.pitch_deg, "°")}${pitchReference ? ` (${pitchReference})` : ""}`;
  element("observation-gimbal-pose").textContent =
    [
      estimate && `Yaw ${formatMeasurement(estimate.yaw_deg, "°")}`,
      pitch,
      body &&
        `Roll ${formatMeasurement(body.roll_deg, "°")} · Roll rate ${formatMeasurement(body.roll_rate_deg_per_s, "°/s")}`,
      estimate && `Yaw rate ${formatMeasurement(estimate.yaw_rate_deg_per_s, "°/s")}`,
    ]
      .filter(Boolean)
      .join(" · ") || "Pose unavailable";
  services.showGimbalMeasurements(
    binding,
    !body && frame?.body_joints ? { ...frame, body_joints: undefined } : frame,
    expires,
  );
}

function showBodyFeedback(connected, binding, sample, expires) {
  clearTimeout(bodyFeedbackExpiry);
  const remaining = expires - performance.now();
  const current = remaining > 0 ? sample : undefined;
  if (current) {
    bodyFeedbackExpiry = setTimeout(
      () => {
        showBodyFeedback(connected, binding, current, expires);
        if (latestObservation?.body_feedback && element("robot-canvas")) {
          latestObservation = { ...latestObservation, body_feedback: null };
          window.dispatchEvent(
            new CustomEvent("onboard-observations", { detail: latestObservation }),
          );
        }
      },
      Math.min(Math.ceil(remaining), 2 ** 31 - 1),
    );
  }
  const vector = (values) => values?.map((part) => formatMeasurement(part)).join(", ") ?? "—";
  setText(element("body-motion-orientation"), vector(current?.orientation_wxyz));
  setText(element("body-motion-angular-velocity"), vector(current?.angular_velocity_rad_per_s));
  setText(element("body-motion-gravity"), vector(current?.projected_gravity));
  setText(
    element("body-inertial-source"),
    current
      ? `Robot Control · ${binding} · sample ${current.last_observed_at.ns} source ns`
      : `Robot Control · ${connected ? "No current body feedback" : "Disconnected"}`,
  );
}

function showJointObservations(value, expires) {
  clearTimeout(standbyFeedbackExpiry);
  const remaining = expires - performance.now();
  if (value.standby_feedback_valid_for_ms != null) {
    if (remaining > 0) {
      standbyFeedbackExpiry = setTimeout(
        () => showJointObservations(value, expires),
        Math.min(Math.ceil(remaining), 2 ** 31 - 1),
      );
    } else {
      value = { ...value, feedback: null, feedback_fresh: null, feedback_recently_received: false };
    }
  }
  if (element("robot-canvas")?.dataset.pose !== "world") {
    const valid = value.connected && (value.feedback_fresh ?? value.feedback_recently_received);
    showMotorMeasurements(
      valid ? value.started?.binding : undefined,
      (joint) =>
        value.feedback?.samples?.find(([, name]) => name === joint)?.[2]?.Measured?.position_rad,
      value.feedback_fresh !== true,
    );
  }
  if (element("robot-canvas") || element("motor-curves") || element("emergency-stop")) {
    window.dispatchEvent(new CustomEvent("onboard-observations", { detail: value }));
  }
  if (!element("observations")) return;
  if (!value.connected) {
    observationStatus("stale", "Disconnected · coverage unknown");
    element("observation-count").textContent = "";
    element("observation-details").hidden = true;
    element("observation-joints").replaceChildren();
    return;
  }
  const { started, feedback, last_gap } = value;
  if (value.feedback_fresh === true) observationStatus("available", "Live");
  else if (value.feedback_fresh === false) observationStatus("stale", "Stale · previous sample");
  else if (feedback && !value.feedback_recently_received) {
    observationStatus("stale", "Previous sample · source age unavailable");
  } else {
    observationStatus(
      "checking",
      feedback ? "Connected · sample age unavailable" : "Connected · waiting for feedback",
    );
  }
  setText(element("observation-binding"), started.binding);
  setText(element("observation-boot"), started.started_at.boot);
  setText(element("observation-generation"), feedback?.transaction?.generation ?? "—");
  setText(element("observation-time"), feedback?.finished_at.ns ?? "—");
  element("observation-gap-field").hidden = !last_gap;
  setText(element("observation-gap"), last_gap?.join("–") ?? "");
  element("observation-details").hidden = false;

  const samples = feedback?.samples ?? [];
  const measuredSamples = samples
    .map(([, , reading]) => reading.Measured)
    .filter(Boolean);
  const measuredCount = measuredSamples.length;
  const unsampled = samples.filter(([, , reading]) => reading.Fault?.kind === "NotSampled").length;
  const alarms = measuredSamples.filter((measured) => measured.alarm).length;
  const temps = measuredSamples.map((m) => m.temperature_c).filter(Number.isFinite);
  const volts = measuredSamples.map((m) => m.voltage_v).filter(Number.isFinite);
  setText(
    element("observation-count"),
    feedback
      ? [
          `${measuredCount} measured`,
          unsampled && `${unsampled} not sampled`,
          samples.length > measuredCount + unsampled &&
            `${samples.length - measuredCount - unsampled} faults`,
          alarms && `${alarms} alarms`,
          volts.length && `Min ${Math.min(...volts).toFixed(1)} V`,
          temps.length && `Max ${Math.round(Math.max(...temps))} °C`,
        ]
          .filter(Boolean)
          .join(" · ")
      : "",
  );

  const joints = samples.map(([axis, joint, reading]) => {
    const measured = reading.Measured;
    const fault = measured
      ? Boolean(
          measured.alarm ||
            (Number.isInteger(measured.status_flags) && measured.status_flags !== 0),
        )
      : reading.Fault?.kind !== "NotSampled";
    const facts = measured
      ? [
          measured.position_rad == null
            ? "Position unavailable"
            : formatMeasurement(measured.position_rad, " rad"),
          measured.velocity_rad_per_s == null
            ? "Velocity unavailable"
            : formatMeasurement(measured.velocity_rad_per_s, " rad/s"),
          Number.isFinite(measured.voltage_v) && `${measured.voltage_v.toFixed(1)} V`,
          Number.isFinite(measured.current_a) && `${measured.current_a.toFixed(2)} A`,
          Number.isFinite(measured.temperature_c) && `${Math.round(measured.temperature_c)} °C`,
          Number.isInteger(measured.status_flags) &&
            measured.status_flags !== 0 &&
            `Flags 0x${measured.status_flags.toString(16).padStart(2, "0")}`,
          measured.torque_enabled ? "Torque on" : "Torque off",
          measured.alarm ? "Alarm active" : "No alarm",
        ].filter(Boolean)
      : [reading.Fault.kind, reading.Fault.detail];
    return { text: [joint ?? axis, ...facts].join(" · "), fault };
  });
  syncJointList(element("observation-joints"), joints);
}

function showObservations(value, requestedAt) {
  latestObservation = value;
  const standbyExpires = requestedAt + value.standby_feedback_valid_for_ms;
  showJointObservations(value, standbyExpires);
  if (element("body-inertial-source")) {
    // Anchor the server's remaining time to the request, so a delayed reply cannot renew a sample.
    const expires = requestedAt + (value.body_feedback_valid_for_ms ?? 0);
    showBodyFeedback(value.connected, value.started?.binding, value.body_feedback, expires);
  }
  const gimbalPanel = element("observation-gimbal");
  if (!gimbalPanel) return;
  const dedicated = gimbalPanel.dataset.configured === "true";
  const gimbalSource = dedicated ? value.gimbal_observation : value;
  const gimbal = gimbalSource?.gimbal;
  gimbalPanel.hidden = !dedicated && !gimbal;
  const badge = element("gimbal-feed-status");
  badge.textContent = gimbal
    ? gimbalSource.gimbal_recently_received
      ? "Recently received"
      : "Previous sample"
    : gimbalSource?.connected
      ? "Waiting for feedback"
      : "Disconnected";
  badge.dataset.state =
    gimbal && gimbalSource.gimbal_recently_received && !gimbal.fault
      ? "available"
      : gimbal || !gimbalSource?.connected
        ? "stale"
        : "checking";
  setText(
    element("observation-gimbal-state"),
    gimbal
      ? `${badge.textContent} · State ${gimbal.state} · Calibration mask ${gimbal.calibrated_mask} · Fault ${formatGimbalFault(gimbal.fault)} · Active axis ${gimbal.active_axis}`
      : "",
  );
  const validGimbal = gimbalSource?.gimbal_recently_received && !gimbal?.fault && gimbal;
  const expires = requestedAt + (validGimbal?.body_joints_valid_for_ms ?? 0);
  showGimbalPose(gimbalSource?.started?.binding, validGimbal, expires);
  element("observation-gimbal-source").textContent = gimbal
    ? `${gimbalSource.started.binding} · Frame ${gimbal.device_frame_sequence} · ${gimbal.observed_at.boot} · ${gimbal.observed_at.ns} source ns`
    : "";
  const receipt = value.connected ? value.receipt : undefined;
  element("observation-receipt-field").hidden = !receipt;
  element("observation-receipt").textContent = receipt ? JSON.stringify(receipt, null, 2) : "";
}

let observationTimer;
let observationInFlight = false;
let streamAbort;
let streamRetryAfter = 0;

function scheduleObservations(delay) {
  if (isConsoleChanged() || document.hidden || observationTimer !== undefined) return;
  observationTimer = setTimeout(() => {
    observationTimer = undefined;
    startObservations();
  }, delay);
}

function stopObservations() {
  if (observationTimer !== undefined) {
    clearTimeout(observationTimer);
    observationTimer = undefined;
  }
  clearTimeout(gimbalBodyExpiry);
  clearTimeout(bodyFeedbackExpiry);
  clearTimeout(standbyFeedbackExpiry);
  gimbalBodyExpiry = undefined;
  bodyFeedbackExpiry = undefined;
  standbyFeedbackExpiry = undefined;
  if (streamAbort) {
    const active = streamAbort;
    streamAbort = undefined;
    active.abort();
  }
}

async function checkObservations() {
  if (observationInFlight || document.hidden || isConsoleChanged()) return;
  observationTimer = undefined;
  observationInFlight = true;
  const requestedAt = performance.now();
  let delay = FEEDBACK_REFRESH_MS;
  try {
    const { status, value } = await call("/api/control/observations", {
      signal: AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS),
    });
    const current = status === 200 ? value : {};
    showObservations(current, requestedAt);
    delay = nextObservationDelay(current, requestedAt);
  } catch {
    showObservations({}, requestedAt);
  } finally {
    observationInFlight = false;
    scheduleObservations(delay);
  }
}

async function streamObservations() {
  if (streamAbort || observationInFlight || document.hidden || isConsoleChanged()) return;
  observationTimer = undefined;
  const controller = new AbortController();
  streamAbort = controller;
  let outcome = "error";
  try {
    outcome = await consumeNdjsonStream("/api/control/observations/stream", {
      controller,
      timeoutMs: BROWSER_READ_TIMEOUT_MS,
      onFrame: (frame, receivedAt) => showObservations(frame, receivedAt),
    });
    if (outcome === "saturated") {
      streamRetryAfter = performance.now() + STREAM_RETRY_COOLDOWN_MS;
    } else if (outcome === "eof" && !document.hidden && !isConsoleChanged() && streamAbort === controller) {
      showObservations({}, performance.now());
    }
  } catch {
    if (!document.hidden && !isConsoleChanged() && streamAbort === controller) {
      showObservations({}, performance.now());
    }
  } finally {
    const wasCurrent = streamAbort === controller;
    if (wasCurrent) streamAbort = undefined;
    if (wasCurrent && !document.hidden && !isConsoleChanged() && outcome !== "unavailable") {
      if (outcome === "saturated") void checkObservations();
      else scheduleObservations(FEEDBACK_REFRESH_MS);
    }
  }
}

function startObservations() {
  if (document.hidden || isConsoleChanged()) return;
  if (performance.now() < streamRetryAfter) void checkObservations();
  else void streamObservations();
}

export function initObservations() {
  if (!element("observations") && element("robot-canvas")?.dataset.pose !== "world") return;
  document.addEventListener("visibilitychange", () => {
    if (document.hidden) stopObservations();
    else startObservations();
  });
  window.addEventListener("pagehide", stopObservations);
  startObservations();
}
