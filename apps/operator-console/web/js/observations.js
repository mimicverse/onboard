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
  parseServerMonotonicHeader,
  setText,
} from "./api.js";
import { services } from "./bus.js";
import { anchoredExpiryMs, createObservationStream } from "./stream.js";

export { anchoredExpiryMs };

const MIN_OBSERVATION_REFRESH_MS = 50;
const STREAM_RETRY_COOLDOWN_MS = 5000;

// Active 3-axis gimbal fault codes.
const GIMBAL_FAULT_LABELS = {
  0: "None",
  1: "IMU not ready or initialization timed out",
  2: "Motor driver fault",
  3: "Axis sweep identification failed",
  5: "Pitch protection triggered",
  9: "Invalid control parameters",
  13: "Invalid pitch level target",
  15: "Yaw protection triggered",
  16: "Power ADC gate failed",
  17: "Control safety protection triggered",
  18: "IMU sample stale",
  19: "Pitch axis identification mismatch",
  20: "Dual-axis geometry error",
  21: "Calibration total timeout",
  22: "USB control link lost",
  23: "Body attitude sample stale",
  24: "Body attitude geometry error",
  25: "Invalid assembly configuration",
  26: "Yaw stall (high output without motion)",
  27: "IMU gyroscope saturated",
  28: "IMU consecutive acquisition fault",
  29: "Body reference input or bind fault",
  31: "Pitch servo travel or homing check failed",
  32: "Initialization locked after 3 failures — upright head and power-cycle",
  33: "Pitch servo position feedback missing or timed out",
  34: "Yaw magnetic/electrical alignment error out of tolerance",
  35: "Unrecognized gimbal posture / IMU orientation — upright head and retry",
};

export function formatGimbalFault(code, isThreeAxis = true) {
  if (!Number.isInteger(code) || code === 0) return "0";
  if (!isThreeAxis) return String(code);
  const label = GIMBAL_FAULT_LABELS[code];
  return label ? `${code} (${label})` : String(code);
}

let gimbalBodyExpiry;
let gimbalReceiveExpiry;
let bodyFeedbackExpiry;
let standbyFeedbackExpiry;
let worldPoseExpiry;
let latestObservation;
let latestDeadlines = {
  standby: -Infinity,
  body: -Infinity,
  worldPose: -Infinity,
  gimbalBody: -Infinity,
  gimbalReceive: -Infinity,
};

const MAX_TIMEOUT_MS = 2 ** 31 - 1;
const scheduleExpiry = (ms, fn) => setTimeout(fn, Math.min(Math.ceil(ms), MAX_TIMEOUT_MS));

function broadcastObservations(now = performance.now()) {
  if (!element("robot-canvas") && !element("motor-curves") && !element("emergency-stop")) return;
  const broadcast = buildSanitizedBroadcast(now) ?? latestObservation;
  if (broadcast) {
    window.dispatchEvent(new CustomEvent("onboard-observations", { detail: broadcast }));
  }
}

export function buildVoiceBodyPayload(
  value,
  bodyValid,
  worldPoseValid = value?.world_pose_fresh !== false,
) {
  const wp = worldPoseValid ? value?.world_pose : undefined;
  if (
    wp &&
    Array.isArray(wp.root_position_m) &&
    wp.root_position_m.length === 3 &&
    Array.isArray(wp.root_orientation_wxyz) &&
    wp.root_orientation_wxyz.length === 4
  ) {
    return {
      position_m: wp.root_position_m,
      orientation_wxyz: wp.root_orientation_wxyz,
      projected_gravity: Array.isArray(wp.projected_gravity) ? wp.projected_gravity : null,
    };
  }
  const bf = bodyValid ? value?.body_feedback : undefined;
  if (bf && (Array.isArray(bf.orientation_wxyz) || Array.isArray(bf.projected_gravity))) {
    return {
      orientation_wxyz: Array.isArray(bf.orientation_wxyz) ? bf.orientation_wxyz : null,
      projected_gravity: Array.isArray(bf.projected_gravity) ? bf.projected_gravity : null,
    };
  }
  return undefined;
}

function scrubGimbal(src, receiveExpired, bodyExpired) {
  if (!src) return src;
  if (receiveExpired) {
    return {
      ...src,
      gimbal_recently_received: false,
      gimbal: src.gimbal ? { ...src.gimbal, estimate: undefined, body_joints: undefined } : src.gimbal,
    };
  }
  if (bodyExpired && src.gimbal?.body_joints) {
    return { ...src, gimbal: { ...src.gimbal, body_joints: undefined } };
  }
  return src;
}

function buildSanitizedBroadcast(now = performance.now()) {
  if (!latestObservation) return undefined;
  let snapshot = latestObservation;
  if (snapshot.standby_feedback_valid_for_ms != null && latestDeadlines.standby <= now) {
    snapshot = {
      ...snapshot,
      feedback: null,
      feedback_fresh: null,
      feedback_recently_received: false,
    };
  }
  if (snapshot.body_feedback && latestDeadlines.body <= now) {
    snapshot = { ...snapshot, body_feedback: null };
  }
  if (!Number.isFinite(now)) {
    snapshot = { ...snapshot, world_pose: null, world_pose_fresh: false };
  } else if ("world_pose" in snapshot) {
    snapshot = {
      ...snapshot,
      world_pose_fresh: Boolean(snapshot.world_pose) && latestDeadlines.worldPose > now,
    };
  }
  const receiveExpired = latestDeadlines.gimbalReceive <= now;
  const bodyExpired = receiveExpired || latestDeadlines.gimbalBody <= now;
  if (receiveExpired || bodyExpired) {
    if (snapshot.gimbal || snapshot.gimbal_recently_received) {
      snapshot = scrubGimbal(snapshot, receiveExpired, bodyExpired);
    }
    if (snapshot.gimbal_observation) {
      snapshot = {
        ...snapshot,
        gimbal_observation: scrubGimbal(snapshot.gimbal_observation, receiveExpired, bodyExpired),
      };
    }
  }
  return snapshot;
}

export function nextObservationDelay(value, requestedAt, now = performance.now()) {
  const windows = [
    value?.standby_feedback_valid_for_ms,
    value?.body_feedback_valid_for_ms,
    value?.gimbal?.body_joints_valid_for_ms,
    value?.gimbal_receive_valid_for_ms,
    value?.gimbal_observation?.gimbal?.body_joints_valid_for_ms,
    value?.gimbal_observation?.gimbal_receive_valid_for_ms,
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

function observationStatus(state, text) {
  const status = element("observation-status");
  status.dataset.state = state;
  if (status.textContent !== text) status.textContent = text;
}

function showGimbalPose(binding, frame, bodyExpires, receiveExpires = Infinity) {
  clearTimeout(gimbalBodyExpiry);
  clearTimeout(gimbalReceiveExpiry);
  const now = performance.now();
  const receiveRemaining = receiveExpires - now;
  const activeFrame = receiveRemaining > 0 ? frame : undefined;
  const bodyRemaining = bodyExpires - now;
  const healthy = activeFrame && !activeFrame.fault ? activeFrame : undefined;
  const body = bodyRemaining > 0 ? healthy?.body_joints : undefined;
  if (activeFrame && Number.isFinite(receiveRemaining) && receiveRemaining > 0) {
    gimbalReceiveExpiry = scheduleExpiry(receiveRemaining, () => {
      const badge = element("gimbal-feed-status");
      if (badge && badge.textContent === "Recently received") {
        badge.textContent = "Previous sample";
        badge.dataset.state = "stale";
      }
      showGimbalPose(binding, undefined, -Infinity, -Infinity);
      broadcastObservations();
    });
  }
  if (body) {
    gimbalBodyExpiry = scheduleExpiry(bodyRemaining, () => {
      showGimbalPose(binding, activeFrame, bodyExpires, receiveExpires);
      broadcastObservations();
    });
  }
  const estimate = healthy?.estimate;
  const isThreeAxis = Boolean(activeFrame?.body_joints_supported || activeFrame?.body_joints);
  const pitchReference = gimbalPitchReference(estimate);
  const pitch =
    estimate &&
    `Pitch ${formatMeasurement(estimate.pitch_deg, "°")}${pitchReference ? ` (${pitchReference})` : ""}`;
  element("observation-gimbal-pose").textContent =
    activeFrame?.fault
      ? `Pose unavailable · Fault ${formatGimbalFault(activeFrame.fault, isThreeAxis)}`
      : [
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
    activeFrame
      ? !body && activeFrame.body_joints
        ? { ...activeFrame, body_joints: undefined }
        : activeFrame
      : undefined,
    bodyExpires,
  );
}

function showBodyFeedback(connected, binding, sample, expires) {
  clearTimeout(bodyFeedbackExpiry);
  const remaining = expires - performance.now();
  const current = remaining > 0 ? sample : undefined;
  if (current) {
    bodyFeedbackExpiry = scheduleExpiry(remaining, () => {
      showBodyFeedback(connected, binding, current, expires);
      const broadcast = buildSanitizedBroadcast();
      const payload = broadcast && buildVoiceBodyPayload(broadcast, false);
      services.voiceBody = payload ? { observedAt: performance.now(), value: payload } : undefined;
      broadcastObservations();
    });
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

function showWorldPoseRows(frame, wpFresh) {
  const motionStatus = element("body-motion-status");
  if (!motionStatus) return;
  const motionSource = element("body-motion-source");
  const posEl = element("body-motion-position");
  const orientEl = element("body-motion-orientation");
  const angVelEl = element("body-motion-angular-velocity");
  const gravEl = element("body-motion-gravity");
  const setMotionStatus = (state, label) => {
    motionStatus.dataset.state = state;
    if (motionStatus.textContent !== label) motionStatus.textContent = label;
  };
  if (!frame) {
    for (const node of [posEl, orientEl, angVelEl, gravEl]) setText(node, "—");
    setText(motionSource, "Robot pose feed");
    setMotionStatus("unavailable", "Pose source unavailable");
    return;
  }
  const fmtVec = (values) =>
    Array.isArray(values) ? values.map((v) => formatMeasurement(v)).join(", ") : "Unavailable in frame";
  setText(posEl, fmtVec(frame.root_position_m));
  setText(orientEl, fmtVec(frame.root_orientation_wxyz));
  setText(angVelEl, fmtVec(frame.angular_velocity_rad_s));
  setText(gravEl, fmtVec(frame.projected_gravity));
  setText(motionSource, `Robot pose feed · ${frame.binding} · sample ${frame.sampled_at_ns} ns`);
  setMotionStatus(wpFresh ? "available" : "stale", wpFresh ? "Live" : "Awaiting next sample");
}

function showJointObservations(value, expires) {
  clearTimeout(standbyFeedbackExpiry);
  const remaining = expires - performance.now();
  if (value.standby_feedback_valid_for_ms != null) {
    if (remaining > 0) {
      standbyFeedbackExpiry = scheduleExpiry(remaining, () => showJointObservations(value, expires));
    } else {
      value = { ...value, feedback: null, feedback_fresh: null, feedback_recently_received: false };
    }
  }
  const validControlFeedback = Boolean(
    value.connected &&
      (value.feedback_fresh ?? value.feedback_recently_received) &&
      Array.isArray(value.feedback?.samples) &&
      value.feedback.samples.length > 0,
  );
  const worldPoseValid = Boolean(
    value.world_pose?.joint_positions_rad && latestDeadlines.worldPose > performance.now(),
  );
  if (validControlFeedback) {
    services.updateObservedJoints(
      value.started?.binding,
      value.feedback.samples,
      true,
      value.feedback_fresh !== true,
    );
  } else if (worldPoseValid) {
    const wp = value.world_pose;
    services.updateObservedJoints(wp.binding, wp.joint_positions_rad, true, false);
  } else {
    services.updateObservedJoints(value.started?.binding, value.feedback?.samples ?? [], false, true);
  }
  broadcastObservations();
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

function showObservations(value, anchorAt, meta = {}) {
  latestObservation = value;
  const clockOffset = meta.clockOffset;
  const serverMs = value?.server_monotonic_ms;
  const standbyExpires =
    value.standby_feedback_valid_for_ms != null
      ? anchoredExpiryMs(value.standby_feedback_valid_for_ms, serverMs, clockOffset, anchorAt)
      : Infinity;
  const bodyExpires = anchoredExpiryMs(value.body_feedback_valid_for_ms, serverMs, clockOffset, anchorAt);
  const gimbalPanel = element("observation-gimbal");
  const dedicated = gimbalPanel?.dataset.configured === "true";
  const gimbalSource = dedicated ? value.gimbal_observation : value;
  const gimbalServerMs = gimbalSource?.server_monotonic_ms ?? serverMs;
  const gimbal = gimbalSource?.gimbal;
  const recentGimbal = gimbalSource?.gimbal_recently_received ? gimbal : undefined;
  const gimbalBodyExpires = anchoredExpiryMs(
    !recentGimbal?.fault ? recentGimbal?.body_joints_valid_for_ms : 0,
    gimbalServerMs,
    clockOffset,
    anchorAt,
  );
  const gimbalReceiveExpires =
    gimbalSource?.gimbal_receive_valid_for_ms != null
      ? anchoredExpiryMs(
          gimbalSource.gimbal_receive_valid_for_ms,
          gimbalServerMs,
          clockOffset,
          anchorAt,
        )
      : gimbalSource?.gimbal_recently_received
        ? Infinity
        : -Infinity;
  const now = performance.now();
  const wpFrame = value?.world_pose ?? null;
  const worldPoseExpires =
    !wpFrame || value.world_pose_fresh === false
      ? -Infinity
      : value.world_pose_valid_for_ms != null
        ? anchoredExpiryMs(value.world_pose_valid_for_ms, serverMs, clockOffset, anchorAt)
        : Infinity;
  const wpFresh = Boolean(wpFrame) && worldPoseExpires > now;
  latestDeadlines = {
    standby: standbyExpires,
    body: bodyExpires,
    worldPose: worldPoseExpires,
    gimbalBody: gimbalBodyExpires,
    gimbalReceive: gimbalReceiveExpires,
  };

  clearTimeout(worldPoseExpiry);
  worldPoseExpiry = undefined;
  const wpRemaining = worldPoseExpires - now;
  if (wpFrame && Number.isFinite(wpRemaining) && wpRemaining > 0) {
    worldPoseExpiry = scheduleExpiry(wpRemaining, () => {
      worldPoseExpiry = undefined;
      if (latestObservation !== value) return;
      const expiredNow = performance.now();
      const nextVoice = buildVoiceBodyPayload(value, latestDeadlines.body > expiredNow, false);
      services.voiceBody = nextVoice ? { observedAt: expiredNow, value: nextVoice } : undefined;
      if (element("body-motion-status")) showWorldPoseRows(wpFrame, false);
      showJointObservations(value, latestDeadlines.standby);
    });
  }

  const voicePayload = buildVoiceBodyPayload(value, bodyExpires > now, wpFresh);
  services.voiceBody = voicePayload ? { observedAt: now, value: voicePayload } : undefined;

  showJointObservations(value, standbyExpires);
  if (element("body-motion-status")) {
    showWorldPoseRows(wpFrame, wpFresh);
  } else if (element("body-inertial-source")) {
    showBodyFeedback(value.connected, value.started?.binding, value.body_feedback, bodyExpires);
  }
  if (!gimbalPanel) return;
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
  const isThreeAxis = Boolean(gimbal?.body_joints_supported || gimbal?.body_joints);
  setText(
    element("observation-gimbal-state"),
    gimbal
      ? `${badge.textContent} · State ${gimbal.state} · Calibration mask ${gimbal.calibrated_mask} · Fault ${formatGimbalFault(gimbal.fault, isThreeAxis)} · Active axis ${gimbal.active_axis}`
      : "",
  );
  showGimbalPose(
    gimbalSource?.started?.binding,
    recentGimbal,
    gimbalBodyExpires,
    gimbalReceiveExpires,
  );
  element("observation-gimbal-source").textContent = gimbal
    ? `${gimbalSource.started.binding} · Frame ${gimbal.device_frame_sequence} · ${gimbal.observed_at.boot} · ${gimbal.observed_at.ns} source ns`
    : "";
  const receipt = value.connected ? value.receipt : undefined;
  element("observation-receipt-field").hidden = !receipt;
  element("observation-receipt").textContent = receipt ? JSON.stringify(receipt, null, 2) : "";
}

let observationStream;
let pollAbort;

function clearLiveTelemetry() {
  clearTimeout(gimbalBodyExpiry);
  clearTimeout(gimbalReceiveExpiry);
  clearTimeout(bodyFeedbackExpiry);
  clearTimeout(standbyFeedbackExpiry);
  clearTimeout(worldPoseExpiry);
  gimbalBodyExpiry = undefined;
  gimbalReceiveExpiry = undefined;
  bodyFeedbackExpiry = undefined;
  standbyFeedbackExpiry = undefined;
  worldPoseExpiry = undefined;
  if (pollAbort) {
    const active = pollAbort;
    pollAbort = undefined;
    active.abort();
  }
  latestDeadlines = {
    standby: -Infinity,
    body: -Infinity,
    worldPose: -Infinity,
    gimbalBody: -Infinity,
    gimbalReceive: -Infinity,
  };
  services.voiceBody = undefined;
  services.showGimbalMeasurements(undefined, undefined, -Infinity);
  services.updateObservedJoints(undefined, [], false, true);
  broadcastObservations(Infinity);
}

async function pollObservationOnce(connectionId) {
  if (document.hidden || isConsoleChanged()) return FEEDBACK_REFRESH_MS;
  const controller = new AbortController();
  pollAbort = controller;
  const requestedAt = performance.now();
  try {
    const { status, headers, value } = await call("/api/control/observations", {
      signal: AbortSignal.any([controller.signal, AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS)]),
    });
    if (
      document.hidden ||
      isConsoleChanged() ||
      observationStream?.currentConnectionId() !== connectionId
    ) {
      return FEEDBACK_REFRESH_MS;
    }
    const current = status === 200 ? value : {};
    const headerMs = parseServerMonotonicHeader(headers);
    const clockOffset = headerMs !== null ? requestedAt - headerMs : null;
    showObservations(current, requestedAt, { clockOffset });
    return nextObservationDelay(current, requestedAt);
  } catch {
    if (!document.hidden && !isConsoleChanged()) showObservations({}, requestedAt);
    return FEEDBACK_REFRESH_MS;
  } finally {
    if (pollAbort === controller) pollAbort = undefined;
  }
}

export function initObservations() {
  if (!element("observations") && element("robot-canvas")?.dataset.pose !== "world") return;
  let saturatedUntil = 0;
  observationStream = createObservationStream({
    timeoutMs: BROWSER_READ_TIMEOUT_MS,
    backoffMinMs: FEEDBACK_REFRESH_MS,
    backoffMaxMs: STREAM_RETRY_COOLDOWN_MS,
    onFrame: (frame, receivedAt, meta) => {
      showObservations(frame, receivedAt, meta);
    },
    onSaturated: async (connectionId) => {
      saturatedUntil = performance.now() + STREAM_RETRY_COOLDOWN_MS;
      while (
        performance.now() < saturatedUntil &&
        !document.hidden &&
        !isConsoleChanged() &&
        observationStream.currentConnectionId() === connectionId
      ) {
        const delay = await pollObservationOnce(connectionId);
        if (document.hidden || isConsoleChanged()) return delay;
        await new Promise((resolve) => setTimeout(resolve, delay));
      }
      return FEEDBACK_REFRESH_MS;
    },
    onEof: () => showObservations({}, performance.now()),
    onError: () => showObservations({}, performance.now()),
  });
  document.addEventListener("visibilitychange", () => {
    if (document.hidden) {
      observationStream.suspend();
      clearLiveTelemetry();
    }
  });
  window.addEventListener("pagehide", () => {
    observationStream.stop();
    clearLiveTelemetry();
  });
  observationStream.start();
}
