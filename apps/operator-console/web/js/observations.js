/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

import {
  BROWSER_READ_TIMEOUT_MS,
  FEEDBACK_REFRESH_MS,
  call,
  element,
  formatMeasurement,
  isConsoleChanged,
} from "./api.js";
import { services } from "./bus.js";

let gimbalBodyExpiry;
let bodyFeedbackExpiry;
let standbyFeedbackExpiry;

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
      () => showGimbalPose(binding, frame, expires),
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
      () => showBodyFeedback(connected, binding, current, expires),
      Math.min(Math.ceil(remaining), 2 ** 31 - 1),
    );
  }
  const vector = (values) => values?.map((part) => formatMeasurement(part)).join(", ") ?? "—";
  element("body-motion-angular-velocity").textContent = vector(current?.angular_velocity_rad_per_s);
  element("body-motion-gravity").textContent = vector(current?.projected_gravity);
  element("body-inertial-source").textContent = current
    ? `Robot Control · ${binding} · sample ${current.last_observed_at.ns} source ns`
    : `Robot Control · ${connected ? "No current body feedback" : "Disconnected"}`;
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
  if (element("robot-canvas")) {
    window.dispatchEvent(new CustomEvent("onboard-observations", { detail: value }));
  }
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
  element("observation-binding").textContent = started.binding;
  element("observation-boot").textContent = started.started_at.boot;
  element("observation-generation").textContent = feedback?.transaction?.generation ?? "—";
  element("observation-time").textContent = feedback?.finished_at.ns ?? "—";
  element("observation-gap-field").hidden = !last_gap;
  element("observation-gap").textContent = last_gap?.join("–") ?? "";
  element("observation-details").hidden = false;

  const samples = feedback?.samples ?? [];
  const measuredCount = samples.filter(([, , reading]) => reading.Measured).length;
  const unsampled = samples.filter(([, , reading]) => reading.Fault?.kind === "NotSampled").length;
  const alarms = samples.filter(([, , reading]) => reading.Measured?.alarm).length;
  element("observation-count").textContent = feedback
    ? [
        `${measuredCount} measured`,
        unsampled && `${unsampled} not sampled`,
        samples.length > measuredCount + unsampled &&
          `${samples.length - measuredCount - unsampled} faults`,
        alarms && `${alarms} alarms`,
      ]
        .filter(Boolean)
        .join(" · ")
    : "";

  const joints = samples.map(([axis, joint, reading]) => {
    const row = document.createElement("li");
    const measured = reading.Measured;
    const facts = measured
      ? [
          measured.position_rad == null
            ? "Position unavailable"
            : formatMeasurement(measured.position_rad, " rad"),
          measured.velocity_rad_per_s == null
            ? "Velocity unavailable"
            : formatMeasurement(measured.velocity_rad_per_s, " rad/s"),
          measured.torque_enabled ? "Torque on" : "Torque off",
          measured.alarm ? "Alarm active" : "No alarm",
        ]
      : [reading.Fault.kind, reading.Fault.detail];
    row.textContent = [joint ?? axis, ...facts].join(" · ");
    return row;
  });
  element("observation-joints").replaceChildren(...joints);
}

function showObservations(value, requestedAt) {
  const standbyExpires = requestedAt + value.standby_feedback_valid_for_ms;
  showJointObservations(value, standbyExpires);
  if (element("body-inertial-source")) {
    // Anchor the server's remaining time to the request, so a delayed reply cannot renew a sample.
    const expires = requestedAt + (value.body_feedback_valid_for_ms ?? 0);
    showBodyFeedback(value.connected, value.started?.binding, value.body_feedback, expires);
  }
  const gimbalPanel = element("observation-gimbal");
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
  element("observation-gimbal-state").textContent = gimbal
    ? `${badge.textContent} · State ${gimbal.state} · Calibration mask ${gimbal.calibrated_mask} · Fault ${gimbal.fault} · Active axis ${gimbal.active_axis}`
    : "";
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

async function checkObservations() {
  const requestedAt = performance.now();
  try {
    const { status, value } = await call("/api/control/observations", {
      signal: AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS),
    });
    showObservations(status === 200 ? value : {}, requestedAt);
  } catch {
    showObservations({}, requestedAt);
  } finally {
    if (!isConsoleChanged()) setTimeout(checkObservations, FEEDBACK_REFRESH_MS);
  }
}

export function initObservations() {
  if (element("observations")) void checkObservations();
}
