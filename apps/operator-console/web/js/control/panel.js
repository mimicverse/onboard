/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

import {
  BROWSER_READ_TIMEOUT_MS,
  STARTUP_READ_RETRY_MS,
  call,
  canControl,
  consoleFetch,
  element,
  formatMeasurement,
  isConsoleChanged,
  nextOperation,
  parseJson,
} from "../api.js";
import { services } from "../bus.js";
import { formatGimbalFault, gimbalPitchReference } from "../observations.js";
import {
  ControlStore,
  DEG_TO_RAD,
  RAD_TO_DEG,
  applyGimbalModeToStore,
  buildUnifiedMotorCatalog,
  headSpecForJoint,
  parseObservedJointSamples,
} from "./store.js";

const SCOPE_DESCRIPTIONS = {
  joint: "Single motor",
  gimbal: "Gimbal",
  teaching: "Teaching capture",
  playback: "Playback",
};
const SCOPE_LOAD_ERROR = "Could not read configured control scopes.";
const READ_ONLY_BODY_HINT = "Body is in read-only observation mode; select a head axis to move.";
const GIMBAL_ACTIONS = ["calibrate", "home", "relative", "stop"];
// Only faults caused by body-attitude epoch/bind mismatch or unrecognized startup posture
// may be auto-recovered via calibration on explicit operator "Enable head axes" clicks.
const CALIBRATION_RECOVERABLE_FAULTS = new Set([29, 35]);
const MAX_CONTROL_PULSE_FAILURES = 3;

const OPERATION_ROUTES = {
  acquire: { scope: "joint", path: "jog/acquire" },
  position: { scope: "joint", path: "jog/position" },
  "gimbal/acquire": { scope: "gimbal", path: "gimbal/acquire" },
  "gimbal/home": { scope: "gimbal", path: "gimbal/home" },
  "teaching/acquire": { scope: "teaching", path: "teaching/acquire" },
  "playback/acquire": { scope: "playback", path: "playback/acquire" },
  "playback/submit": { scope: "playback", path: "playback/submit" },
};

/**
 * Shared 3-axis head-axis acquisition + body-binding routine.
 * `allowMaintenance === false` (slider drags) NEVER triggers physical calibrate/home sweeps.
 */
export async function acquireAndBindHeadAxes(
  store,
  current,
  { jog, allowMaintenance, intended = () => true },
) {
  const { status, gimbalTools } = store.dom;
  if (!current || store.session !== current || !intended() || !canControl()) return false;
  const startEpoch = current.preemptEpoch ?? 0;
  const notPreempted = () =>
    store.session === current && (current.preemptEpoch ?? 0) === startEpoch;
  const active = () => notPreempted() && intended() && canControl();

  if (!current.grant) {
    const acquire = await jog("acquire", undefined, current, "gimbal", active);
    if (!acquire.Granted || store.session !== current) return false;
    // Always record the acquired grant immediately before checking focus/intent so an in-flight
    // Acquire completing during blur or cancellation is never orphaned without a tracked grant.
    current.grant = String(acquire.Granted.grant);
    current.gimbalGeneration = String(acquire.Granted.device_generation);
    const grantInput = element("control-grant");
    if (grantInput) grantInput.value = current.grant;
    current.gimbalEnabled = true;
    if (!active()) return false;
  }
  if (!current.gimbal_control?.roll_deg) return allowMaintenance;

  const frame = await store.waitForGimbal(
    current,
    (f) => f.body_joints_supported === true,
    2000,
    active,
  );
  if (!active()) return false;
  if (!frame) {
    status.textContent = allowMaintenance
      ? "Head gimbal did not report 3-axis body-joint support."
      : "Waiting for head gimbal telemetry. Check Head gimbal tools.";
    return false;
  }

  async function runCalibration(currentFrame, message) {
    if (currentFrame.state !== 5) {
      const preSeq = currentFrame.device_frame_sequence;
      const cal = await jog("calibrate", undefined, current, "gimbal", active);
      if (cal.GimbalSubmitted?.adoption !== "Adopted" || !active()) return false;
      current.gimbalBindState = "unbound";
      status.textContent = message;
      await store.waitForGimbal(
        current,
        (f) =>
          f.state === 5 ||
          (f.state === 6 && f.calibrated_mask === 3 && f.fault === 0) ||
          (Number.isFinite(preSeq) && f.device_frame_sequence > preSeq + 5 && f.fault !== 0),
        2500,
        active,
      );
      if (!active()) return false;
    }
    status.textContent = message;
    const settled = await store.waitForGimbal(current, (f) => f.state !== 5, 20000, active);
    if (!active()) return false;
    if (!settled || settled.fault !== 0 || settled.state !== 6 || settled.calibrated_mask !== 3) {
      const latest = store.matchingGimbal(current);
      status.textContent = latest?.fault
        ? `Gimbal fault ${formatGimbalFault(latest.fault)}`
        : "Gimbal calibration did not finish. Upright the head and retry.";
      return false;
    }
    await new Promise((resolve) => setTimeout(resolve, 400));
    return active();
  }

  let calibratedThisClick = false;
  if (!allowMaintenance) {
    if (frame.fault !== 0 || frame.calibrated_mask !== 3 || frame.state !== 6) {
      status.textContent = frame.fault
        ? `Gimbal fault ${formatGimbalFault(frame.fault)} — open Head gimbal tools to resolve.`
        : "Head gimbal requires Enable / calibration first — use Enable head axes in Head gimbal tools.";
      if (gimbalTools) gimbalTools.open = true;
      return false;
    }
  } else {
    if (frame.fault !== 0 && !CALIBRATION_RECOVERABLE_FAULTS.has(frame.fault)) {
      status.textContent = `Gimbal fault ${formatGimbalFault(frame.fault)}`;
      return false;
    }
    if (frame.calibrated_mask !== 3 || CALIBRATION_RECOVERABLE_FAULTS.has(frame.fault)) {
      calibratedThisClick = true;
      if (!(await runCalibration(frame, "Calibrating gimbal (please wait ~7 s)…"))) return false;
    } else if (frame.state !== 6) {
      const homed = await jog("home", undefined, current, "gimbal", active);
      if (homed.GimbalSubmitted?.adoption !== "Adopted" || !active()) return false;
      status.textContent = "Homing gimbal…";
      const settled = await store.waitForGimbal(
        current,
        (f) =>
          (f.state === 6 &&
            f.fault === 0 &&
            Number.isFinite(f.estimate?.yaw_deg) &&
            Number.isFinite(f.estimate?.pitch_deg) &&
            Math.abs(f.estimate.yaw_deg) < 2 &&
            Math.abs(f.estimate.pitch_deg) < 2) ||
          f.fault !== 0,
        4000,
        active,
      );
      if (!active()) return false;
      if (!settled || settled.fault !== 0 || settled.state !== 6) {
        const latest = store.matchingGimbal(current);
        status.textContent = latest?.fault
          ? `Gimbal fault ${formatGimbalFault(latest.fault)}`
          : "Gimbal homing did not finish.";
        return false;
      }
      await new Promise((resolve) => setTimeout(resolve, 400));
      if (!active()) return false;
    }
  }

  const canBind = () => active() && store.canBindGimbal(current);
  if (!canBind()) return false;
  let bindAdopted = current.gimbalBindState === "binding_pending";
  if (!bindAdopted) {
    current.gimbalBindState = "binding_pending";
    let bound = await jog("bind-body", undefined, current, "gimbal", canBind);
    if (
      allowMaintenance &&
      canBind() &&
      bound.GimbalSubmitted?.adoption !== "Adopted" &&
      !calibratedThisClick
    ) {
      const latest = store.matchingGimbal(current);
      if (latest?.fault === 29) {
        calibratedThisClick = true;
        if (
          !(await runCalibration(
            latest,
            "Body attitude epoch changed — re-calibrating gimbal (~7 s)…",
          ))
        ) {
          if (notPreempted()) current.gimbalBindState = "unbound";
          return false;
        }
        if (canBind()) {
          current.gimbalBindState = "binding_pending";
          bound = await jog("bind-body", undefined, current, "gimbal", canBind);
        }
      }
    }
    bindAdopted = bound.GimbalSubmitted?.adoption === "Adopted";
  }
  if (!canBind()) {
    if (!bindAdopted && notPreempted()) current.gimbalBindState = "unbound";
    return false;
  }
  if (!bindAdopted) {
    current.gimbalBindState = "unbound";
    const latest = store.matchingGimbal(current);
    if (latest?.fault) {
      status.textContent = allowMaintenance
        ? `Gimbal fault ${formatGimbalFault(latest.fault)}`
        : `Gimbal fault ${formatGimbalFault(latest.fault)} — use Head gimbal tools.`;
    } else if (!allowMaintenance) {
      status.textContent =
        "Head gimbal bind was not adopted — check body attitude or use Head gimbal tools.";
    }
    if (!allowMaintenance && gimbalTools) gimbalTools.open = true;
    return false;
  }
  const readyFrame = await store.waitForGimbal(
    current,
    () => Boolean(store.freshBoundGimbalFrame(current)),
    600,
    active,
  );
  if (readyFrame && active() && store.freshBoundGimbalFrame(current)) {
    current.gimbalBindState = "bound";
    if (allowMaintenance) status.textContent = "Head 3-axis ready (Yaw / Pitch / Roll).";
    return true;
  }
  if (notPreempted()) {
    status.textContent =
      "Head bind adopted, waiting for 3-axis feedback (not yet confirmed). Use Stop gimbal to reset if stuck.";
  }
  return false;
}

export function initControlPanel() {
  if (!element("control-release")) return;

  const store = new ControlStore();
  const {
    releaseForm,
    connect,
    send,
    status,
    scope,
    controlAccess,
    controlSupport,
    jogJoint,
    jogPosition,
    jogTarget,
    gimbalTools,
    gimbalYaw,
    gimbalPitch,
    teachingAcquire,
    gimbalAcquire,
  } = store.dom;
  let lastGimbalUiKey = "";

  const hasSkillPanel = () =>
    Boolean(element("skill-panel")) && element("skill-panel").dataset.motionConfigured !== "false";

  const canKeepAliveAcrossBlur = (current) =>
    Boolean(
      current?.scope === "gimbal" &&
        current.gimbal_control?.roll_deg &&
        current.gimbalBindState === "bound",
    );

  function redrawControl() {
    services.updateSkillActions();
    if (services.hasResetPanel() && !hasSkillPanel()) services.updateIdleReset(false);
    const controlSession = store.session;
    const identity = element("control-mode-identity");
    identity.hidden = !controlSession;
    identity.textContent = controlSession
      ? [
          controlSession.mode,
          controlSession.model_sha256 && `Model SHA-256 ${controlSession.model_sha256}`,
        ]
          .filter(Boolean)
          .join(" · ")
      : "";
    const settlementPending = Boolean(controlSession?.settlementPending);
    element("teaching-control").hidden = !controlSession?.teaching;
    teachingAcquire.disabled = store.busy || settlementPending || Boolean(controlSession?.grant);
    const playbackEnable = element("playback-enable");
    playbackEnable.hidden = controlSession?.teaching !== "Playback";
    playbackEnable.disabled =
      store.busy || settlementPending || !controlSession?.grant || controlSession?.playbackEnabled;
    const play = element("recording-playback");
    if (play) play.hidden = !store.canSubmitPlayback(controlSession);
    if (controlSession?.teaching) {
      element("teaching-heading").textContent =
        controlSession.teaching === "Capture" ? "Teaching capture" : "Playback";
    }
    const hasThreeAxis = store.hasThreeAxisGimbal();
    const unified = store.isUnifiedMotorView();
    if (store.availableScopes.length > 0 || store.observedJoints.length > 0) {
      element("control").hidden = false;
    }
    const legacyTwoAxisGimbal = store.isLegacyTwoAxisGimbal();
    const gimbalPending = store.scopeStates?.gimbal === "unavailable";
    const entry = store.motorEntry();
    const showScopeSelector =
      store.availableScopes.some((name) => name === "teaching" || name === "playback") ||
      (store.availableScopes.includes("gimbal") && !hasThreeAxis && !gimbalPending);
    scope.closest("label").hidden = !showScopeSelector;

    connect.textContent = controlSession ? "Close control session" : "Open control session";
    if (unified && connect.parentElement !== controlSupport) {
      controlSupport.insertBefore(connect, identity);
    }
    if (!unified && connect.parentElement !== controlAccess) {
      controlAccess.append(connect);
    }
    const readOnlySelection = !controlSession && unified && entry?.scope === "observe";
    connect.disabled =
      store.opening ||
      store.busy ||
      store.stopping ||
      Boolean(store.jointChange || controlSession?.closing) ||
      !scope.value ||
      readOnlySelection;
    scope.disabled =
      store.busy || store.stopping || store.opening || Boolean(controlSession) || !scope.options.length;
    send.disabled = store.busy || store.stopping || !controlSession;
    element("release-current").hidden =
      !controlSession?.grant && !store.sliderRun && !(unified && controlSession);
    element("release-current").disabled =
      store.busy || store.stopping || Boolean(store.jointChange || controlSession?.closing);

    const gimbalSession = controlSession?.scope === "gimbal" ? controlSession : undefined;
    const gimbalEnabled = gimbalSession?.gimbalEnabled === true;
    const gimbalFrame = store.matchingGimbal(gimbalSession);
    const gimbalCalibrating = gimbalFrame?.state === 5;
    const gimbalFault = gimbalFrame?.fault || 0;
    const bodyFrame = store.boundGimbal(gimbalSession);
    const canBind = store.canBindGimbal(gimbalSession);

    const actionBlocked = store.busy || store.stopping || settlementPending;
    const jointBlocked =
      actionBlocked || Boolean(store.jointChange || controlSession?.closing) || !unified;
    jogJoint.disabled = jointBlocked || store.opening || !store.motorCatalog.length;
    // Keep slider enabled during `store.opening` so subsequent user drags coalesce into the
    // pending open request instead of dropping input (required by console-browser scenarios).
    jogPosition.disabled =
      jointBlocked ||
      !entry?.writable ||
      (entry.scope === "gimbal" && gimbalCalibrating) ||
      Boolean(controlSession && controlSession.scope !== entry.scope);
    element("joint-control").hidden = !unified;
    element("jog-joint-selection").hidden = !unified;
    element("control-title").textContent = unified ? "Single motor control" : "Device control";
    element("jog-target-label").textContent = "Target (rad)";

    if (entry?.scope === "observe") {
      if (!store.busy && !status.textContent) status.textContent = READ_ONLY_BODY_HINT;
    } else if (status.textContent === READ_ONLY_BODY_HINT) {
      status.textContent = "";
    }

    const showGimbalControls = legacyTwoAxisGimbal
      ? Boolean(controlSession?.gimbal_control)
      : unified && hasThreeAxis;
    if (gimbalTools) {
      gimbalTools.hidden = !showGimbalControls;
      if (legacyTwoAxisGimbal && showGimbalControls) gimbalTools.open = true;
    }
    element("gimbal-control").hidden = !showGimbalControls;

    if (element("robot-canvas")) window.dispatchEvent(new Event("onboard-motor-selection"));
    const threeAxisTools = unified && hasThreeAxis;
    gimbalAcquire.textContent = gimbalCalibrating
      ? "Calibrating…"
      : gimbalFault && threeAxisTools
        ? "Retry head axes"
        : threeAxisTools
          ? "Enable head axes"
          : "Acquire gimbal";
    gimbalAcquire.hidden = Boolean(threeAxisTools && bodyFrame);
    gimbalAcquire.disabled =
      actionBlocked ||
      store.opening ||
      Boolean(store.sliderRun) ||
      gimbalCalibrating ||
      (threeAxisTools
        ? Boolean(controlSession && controlSession.scope !== "gimbal") || (gimbalEnabled && !canBind)
        : !gimbalSession || (gimbalEnabled && !canBind));
    if (
      gimbalFault &&
      !store.busy &&
      !store.stopping &&
      (!status.textContent ||
        status.textContent.startsWith("GimbalSubmitted") ||
        status.textContent.startsWith("Granted"))
    ) {
      status.textContent = `Gimbal fault ${formatGimbalFault(gimbalFault, Boolean(gimbalSession?.gimbal_control?.roll_deg))}`;
    }
    const gimbalActionBlocked =
      actionBlocked || !gimbalEnabled || gimbalCalibrating || Boolean(store.sliderRun);
    gimbalYaw.disabled = gimbalPitch.disabled = gimbalActionBlocked;
    for (const action of GIMBAL_ACTIONS) {
      // Local Stop MUST remain clickable throughout busy calibration/homing/bind waits and slider runs.
      element(`gimbal-${action}`).disabled =
        action === "stop" ? store.stopping || !gimbalEnabled : gimbalActionBlocked;
    }
  }

  // --- Session lifecycle ---

  function forgetControl(current) {
    clearTimeout(current.timer);
    current.closing = false;
    current.settlementPending = false;
    store.clearGrant(current);
    store.session = undefined;
    redrawControl();
  }

  function updateGrant(current, grant, headers) {
    if (
      grant &&
      store.session === current &&
      current.grant === grant &&
      headers.get("X-Control-Grant-Active") === "false"
    ) {
      store.clearGrant(current);
      if (current.scope === "joint") store.sliderPaused = true;
      redrawControl();
      return true;
    }
    return false;
  }

  async function closeControl(current, confirm = false) {
    if (!confirm && current.closing) return;
    current.preemptEpoch = (current.preemptEpoch ?? 0) + 1;
    store.notifyGimbalWaiters();
    if (confirm) {
      current.closing = true;
      clearTimeout(current.timer);
      redrawControl();
    } else {
      forgetControl(current);
    }
    try {
      const signal = AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS);
      let reply = await consoleFetch("/api/control/session", {
        method: "DELETE",
        headers: store.sessionHeaders(current),
        keepalive: !confirm,
        signal,
      });
      if (!confirm) return;
      if (reply.status === 204 || reply.status === 403) {
        reply = await consoleFetch("/api/control/session/settle", { method: "POST", signal });
      }
      if (reply.status !== 204) throw Error("Control session close is unconfirmed.");
      if (current === store.session) forgetControl(current);
    } catch (error) {
      if (confirm && current === store.session) {
        current.closing = false;
        current.settlementPending = true;
        redrawControl();
      }
      throw error;
    }
  }

  async function pulseControl(current) {
    if (current.writing) await current.writing.catch(() => {});
    if (store.session !== current || current.closing) return;
    if (!canControl() && !canKeepAliveAcrossBlur(current)) {
      closeControl(current).catch(() => {});
      return;
    }
    let rejected = false;
    try {
      const grant = current.grant;
      const nextPulse = performance.now() + current.heartbeat_ms;
      current.pulse = consoleFetch("/api/control/session/pulse", {
        method: "POST",
        headers: store.sessionHeaders(current),
        signal: AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS),
      });
      const reply = await current.pulse;
      if (!reply.ok && reply.status !== 429) {
        rejected = [401, 403, 404, 409].includes(reply.status);
        throw new Error("Control session expired");
      }
      current.pulseFailures = 0;
      if (store.session === current && !current.closing) {
        if (reply.ok && updateGrant(current, grant, reply.headers)) {
          if (!store.busy) {
            status.textContent =
              "Control grant ended. Look up the original operation for its disposition.";
          }
        }
        current.timer = setTimeout(
          () => pulseControl(current),
          Math.max(0, nextPulse - performance.now()),
        );
      }
    } catch {
      if (store.session !== current || current.closing) return;
      current.pulseFailures = (current.pulseFailures ?? 0) + 1;
      if (!rejected && current.pulseFailures < MAX_CONTROL_PULSE_FAILURES) {
        current.timer = setTimeout(
          () => pulseControl(current),
          Math.min(current.heartbeat_ms, 500),
        );
        return;
      }
      forgetControl(current);
      if (!store.busy && !status.textContent) status.textContent = "Control session ended.";
    } finally {
      current.pulse = undefined;
    }
  }

  async function afterPulse(current) {
    await current?.pulse?.catch(() => {});
    return current === store.session;
  }

  async function openControl(name) {
    if (store.opening || store.busy || store.session || !canControl()) return undefined;
    store.opening = true;
    redrawControl();
    try {
      const reply = await consoleFetch("/api/control/session", {
        method: "POST",
        headers: { "X-Control-Scope": name },
        signal: AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS),
      });
      const value = await reply.json();
      if (!reply.ok) {
        status.textContent = value.detail;
        return undefined;
      }
      value.gimbalBindState = "unbound";
      value.preemptEpoch = 0;
      value.settlementPending = false;
      store.session = value;
      if (!canControl()) {
        await closeControl(value);
        return undefined;
      }
      if (value.gimbal_control) {
        applyGimbalModeToStore(
          store,
          { binding: value.binding, mode: value.mode, gimbal_control: value.gimbal_control },
          true,
        );
        refreshMotorCatalog(true);
        updateJogRange();
      }
      status.textContent = "";
      value.timer = setTimeout(() => pulseControl(value), value.heartbeat_ms);
      return value;
    } catch {
      status.textContent = "Could not reach the console service.";
      return undefined;
    } finally {
      store.opening = false;
      redrawControl();
    }
  }

  function stopControl(event) {
    store.cancelSlider();
    const current = store.session;
    if (!current) return;
    if (canKeepAliveAcrossBlur(current) && event?.type !== "pagehide") return;
    closeControl(current).catch(() => {});
  }

  // --- Motor catalog, measurements, and slider jog ---

  function showJogOutcome(response, number) {
    const outcome = element("control-outcome");
    outcome.hidden = false;
    outcome.textContent = JSON.stringify(response.value, null, 2);
    const disposition =
      typeof response.value === "string" ? response.value : Object.keys(response.value)[0];
    status.textContent = `${response.value.detail ?? disposition} · ${number}`;
  }

  async function jog(action, value, current, routeScope = "jog", intended = () => true) {
    const grant = current.grant;
    if (
      !(await afterPulse(current)) ||
      !canControl() ||
      current.grant !== grant ||
      (action !== "stop" && !store.canSubmitMotion(current)) ||
      !intended()
    ) {
      return {};
    }
    const body = typeof value === "function" ? value() : value;
    const number = nextOperation();
    element("jog-operation").value =
      routeScope === "jog"
        ? action === "acquire"
          ? "acquire"
          : "position"
        : action === "acquire"
          ? `${routeScope}/acquire`
          : routeScope === "gimbal"
            ? "gimbal/home"
            : "playback/submit";
    element("jog-number").value = number;
    const headers = store.sessionHeaders(current);
    if (body !== undefined) headers["Content-Type"] = "application/json";
    status.textContent = `Requesting ${action} · ${number}`;
    current.writing = call(`/api/control/${routeScope}/${action}/${number}`, {
      method: "POST",
      headers,
      body: JSON.stringify(body),
      signal: AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS),
    });
    try {
      const response = await current.writing;
      if (store.session === current) {
        if (intended()) showJogOutcome(response, number);
        if (action !== "acquire" && response.status === 503) store.clearGrant(current);
      }
      return response.value;
    } finally {
      current.writing = undefined;
    }
  }

  function refreshMotorCatalog(keepSelection = true) {
    const entries = buildUnifiedMotorCatalog({
      jointMode: store.jointMode,
      gimbalMode: store.gimbalMode,
      observedJoints: store.observedJoints,
    });
    store.motorCatalog = entries;
    if (!entries.length) {
      store.selectedJoint = "";
      if (!store.loadingCatalog) jogJoint.replaceChildren(new Option("No motors available", ""));
      return;
    }
    const unchanged =
      jogJoint.options.length === entries.length &&
      entries.every(
        (entry, index) =>
          jogJoint.options[index].value === entry.joint &&
          jogJoint.options[index].text === entry.label,
      );
    if (!unchanged) {
      jogJoint.replaceChildren(...entries.map((entry) => new Option(entry.label, entry.joint)));
    }
    const previousValid =
      keepSelection &&
      store.selectedJoint &&
      entries.some((entry) => entry.joint === store.selectedJoint);
    if (!previousValid) {
      store.selectedJoint = (entries.find((entry) => entry.writable) ?? entries[0]).joint;
    }
    jogJoint.value = store.selectedJoint;
  }

  function readGimbalPosition() {
    const entry = store.motorEntry();
    if (entry?.scope !== "gimbal") return;
    const session = store.session?.scope === "gimbal" ? store.session : undefined;
    const frame = store.boundGimbal(session);
    const live = store.matchingGimbal(session);
    const passive =
      !session &&
      store.gimbalReading &&
      (!store.gimbalMode?.binding || store.gimbalReading.binding === store.gimbalMode.binding) &&
      !store.gimbalReading.frame?.fault
        ? store.gimbalReading.frame
        : undefined;
    const measuredFrame =
      entry.axis === "Roll"
        ? (frame ?? (passive?.body_joints ? passive : undefined))
        : live && !live.fault
          ? live
          : passive;
    const axis = entry.axis.toLowerCase();
    const angleDeg = store.gimbalAngle(measuredFrame, entry.axis);
    const angleRad = Number.isFinite(angleDeg) ? angleDeg * DEG_TO_RAD : Number.NaN;
    const targetDeg = frame?.body_joints?.[`${axis}_target_deg`];
    const targetRad = Number.isFinite(targetDeg) ? targetDeg * DEG_TO_RAD : Number.NaN;
    const measured = Number.isFinite(angleRad);
    const reference =
      entry.axis === "Pitch" ? gimbalPitchReference(measuredFrame?.estimate) : undefined;
    element("jog-measured").textContent = measured
      ? `${formatMeasurement(angleRad, " rad")} (${formatMeasurement(angleDeg, "°")}${reference ? ` · ${reference}` : ""})`
      : "Waiting for feedback";
    if (!measured) delete jogPosition.dataset.measuredStart;
    if (!store.sliderRun && !jogPosition.matches(":active")) {
      jogTarget.textContent = Number.isFinite(targetRad)
        ? `${formatMeasurement(targetRad, " rad")} (${formatMeasurement(targetDeg, "°")})`
        : "—";
      if (measured) {
        jogPosition.value = Math.min(entry.max_rad, Math.max(entry.min_rad, angleRad));
        jogPosition.dataset.measuredStart = "true";
      }
    }
  }

  function renderSelectedMotorMeasurement(binding, valid, ageUnknown) {
    const entry = store.motorEntry();
    if (!entry || entry.scope === "gimbal") return;
    const expectedBinding = entry.scope === "joint" ? store.jointMode?.binding : undefined;
    const bindingOk = Boolean(binding && (!expectedBinding || binding === expectedBinding));
    const angle = valid && bindingOk ? store.observedAngles.get(entry.joint) : undefined;
    const available = Number.isFinite(angle);
    const unset = jogTarget.textContent === "—";
    element("jog-measured").textContent = available
      ? `${formatMeasurement(angle, " rad")}${ageUnknown ? " · source age unknown" : ""}`
      : unset || entry.scope === "observe"
        ? "Waiting for feedback"
        : "—";
    if (entry.scope === "observe") {
      delete jogPosition.dataset.measuredStart;
      if (available && !jogPosition.matches(":active")) {
        jogPosition.value = Math.min(Math.PI, Math.max(-Math.PI, angle));
      }
      return;
    }
    if (unset) {
      if (!available) {
        delete jogPosition.dataset.measuredStart;
      } else if (!jogPosition.matches(":active")) {
        jogPosition.value = angle;
        jogPosition.dataset.measuredStart = "true";
      }
    }
  }

  function updateJogRange() {
    const entry = store.motorEntry();
    if (entry?.scope === "gimbal") {
      jogPosition.min = entry.min_rad;
      jogPosition.max = entry.max_rad;
      jogPosition.value = (entry.min_rad + entry.max_rad) / 2;
      element("jog-range").textContent =
        `${formatMeasurement(entry.min_rad)} … ${formatMeasurement(entry.max_rad, " rad")} (${formatMeasurement(entry.min_deg)} … ${formatMeasurement(entry.max_deg, "°")})`;
      element("jog-measured").textContent = jogTarget.textContent = "—";
      delete jogPosition.dataset.measuredStart;
      readGimbalPosition();
      return;
    }
    if (entry?.scope === "observe") {
      const angle = store.observedAngles.get(entry.joint);
      element("jog-measured").textContent = Number.isFinite(angle)
        ? formatMeasurement(angle, " rad")
        : "Waiting for feedback";
      element("jog-range").textContent = "Read-only observation";
      jogTarget.textContent = "—";
      delete jogPosition.dataset.measuredStart;
      jogPosition.min = -Math.PI;
      jogPosition.max = Math.PI;
      jogPosition.value = Number.isFinite(angle)
        ? Math.min(Math.PI, Math.max(-Math.PI, angle))
        : 0;
      return;
    }
    const limit = store.jointLimit();
    element("jog-measured").textContent = limit ? "Waiting for feedback" : "—";
    element("jog-range").textContent = limit
      ? `${formatMeasurement(limit.min_rad)} … ${formatMeasurement(limit.max_rad, " rad")}`
      : "—";
    jogTarget.textContent = "—";
    delete jogPosition.dataset.measuredStart;
    if (limit) {
      jogPosition.min = limit.min_rad;
      jogPosition.max = limit.max_rad;
      jogPosition.value = (limit.min_rad + limit.max_rad) / 2;
    }
  }

  function showJointMode({ binding, mode, model_sha256, joint_limits }, keepTarget = false) {
    store.jointMode = { binding, mode, model_sha256, joint_limits };
    refreshMotorCatalog(true);
    if (!keepTarget) updateJogRange();
    redrawControl();
  }

  async function loadMotorCatalog() {
    if (store.loadingCatalog || isConsoleChanged()) return undefined;
    store.loadingCatalog = true;
    if (!store.motorCatalog.length && jogJoint.value) {
      jogJoint.replaceChildren(new Option("Loading motors…", ""));
    }
    try {
      const { status: code, value } = await call("/api/control/motors", {
        signal: AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS),
      });
      if (code !== 200 || !Array.isArray(value?.scopes)) {
        const err = Error(SCOPE_LOAD_ERROR);
        err.retryable = code === 408 || code === 429 || code >= 500;
        throw err;
      }
      if (value.scope_states && typeof value.scope_states === "object") {
        store.scopeStates = { ...value.scope_states };
      }
      if (
        value.joint_mode &&
        Array.isArray(value.joint_mode.joint_limits) &&
        store.session?.scope !== "joint"
      ) {
        store.jointMode = value.joint_mode;
      }
      if (value.gimbal_mode?.gimbal_control && store.session?.scope !== "gimbal") {
        applyGimbalModeToStore(store, value.gimbal_mode, false);
      }
      refreshMotorCatalog(true);
      updateJogRange();
      return { scopes: value.scopes, scopeStates: value.scope_states ?? {} };
    } finally {
      store.loadingCatalog = false;
    }
  }

  async function selectJoint(joint) {
    jogJoint.value = store.selectedJoint;
    const next = store.motorEntry(joint);
    if (store.jointChange || joint === store.selectedJoint || !next) return;
    const current = store.session;
    if (!current || (current.scope === "gimbal" && next.scope === "gimbal")) {
      store.cancelSlider();
      jogJoint.value = store.selectedJoint = joint;
      updateJogRange();
      redrawControl();
      return;
    }
    store.cancelSlider();
    store.jointChange = joint;
    redrawControl();
    try {
      await store.sliderRun;
      if (current !== store.session) return;
      if (current.grant && !(await releaseCurrent(current))) return;
      if (current === store.session && current.scope !== next.scope) {
        await closeControl(current, true);
      }
      jogJoint.value = store.selectedJoint = joint;
      updateJogRange();
    } catch {
      status.textContent = "Control session close is unconfirmed. Check the original operation.";
    } finally {
      store.jointChange = undefined;
      redrawControl();
    }
  }

  async function openAndVerifySliderSession(intent) {
    const { joint, min_deg, max_deg, gimbal, epoch } = intent;
    const displayedMode = gimbal ? store.gimbalMode : store.jointMode;
    const shownJoint = gimbal ? null : store.jointLimit(displayedMode, joint);
    const current = await openControl(gimbal ? "gimbal" : "joint");
    if (!current) {
      store.cancelSlider();
      return null;
    }
    let sameAxis = false;
    if (gimbal) {
      const headSpec = headSpecForJoint(joint);
      const confirmedRange = headSpec && current.gimbal_control?.[headSpec.rangeKey];
      const [dGc, cGc] = [displayedMode?.gimbal_control, current.gimbal_control];
      const eq = (a, b) =>
        Array.isArray(a) &&
        Array.isArray(b) &&
        a.length === 2 &&
        b.length === 2 &&
        a[0] === b[0] &&
        a[1] === b[1];
      sameAxis =
        Boolean(displayedMode && dGc && cGc && confirmedRange) &&
        displayedMode.binding === current.binding &&
        displayedMode.mode === current.mode &&
        dGc.resource === cGc.resource &&
        Boolean(dGc.roll_deg) === Boolean(cGc.roll_deg) &&
        eq(dGc.yaw_deg, cGc.yaw_deg) &&
        eq(dGc.pitch_deg, cGc.pitch_deg) &&
        (!cGc.roll_deg || eq(dGc.roll_deg, cGc.roll_deg)) &&
        confirmedRange[0] === min_deg &&
        confirmedRange[1] === max_deg;
    } else {
      const confirmed = store.jointLimit(current, joint);
      sameAxis = Boolean(
        shownJoint &&
          confirmed &&
          displayedMode.binding === current.binding &&
          displayedMode.mode === current.mode &&
          displayedMode.model_sha256 === current.model_sha256 &&
          shownJoint.min_rad === confirmed.min_rad &&
          shownJoint.max_rad === confirmed.max_rad,
      );
    }
    const stillIntended =
      epoch === store.sliderEpoch && (!gimbal || store.selectedJoint === joint) && canControl();
    if (!gimbal && store.isUnifiedMotorView()) showJointMode(current, sameAxis && stillIntended);
    if (!sameAxis || !stillIntended) {
      store.cancelSlider();
      if (store.session === current) await closeControl(current, true);
      if (!sameAxis && store.isUnifiedMotorView()) {
        status.textContent = "Motor range changed. Check the range and adjust again.";
      }
      return null;
    }
    return current;
  }

  async function moveSlider() {
    let current;
    try {
      while (store.nextPosition) {
        const intent = store.nextPosition;
        store.nextPosition = undefined;
        const { joint, axis, min_deg, max_deg, gimbal, epoch } = intent;
        current = intent.current ?? store.session;
        if (!current) {
          current = await openAndVerifySliderSession(intent);
          if (!current) return;
        }
        if (gimbal) {
          if (current.scope !== "gimbal") {
            store.cancelSlider();
            return;
          }
          const axisStillIntended = () =>
            store.session === current &&
            store.sliderEpoch === epoch &&
            store.selectedJoint === joint &&
            canControl();
          if (!axisStillIntended()) return;
          if (!store.boundGimbal(current)) {
            const ready = await acquireAndBindHeadAxes(store, current, {
              jog,
              allowMaintenance: false,
              intended: axisStillIntended,
            });
            if (!ready || !axisStillIntended() || !store.boundGimbal(current)) {
              store.sliderPaused = true;
              store.cancelSlider();
              return;
            }
          }
          const intended = () =>
            store.session === current &&
            store.sliderEpoch === epoch &&
            store.selectedJoint === joint &&
            Boolean(store.boundGimbal(current));
          if (!intended() || !canControl()) return;
          const takeDeg = () => {
            const latest = store.nextPosition?.joint === joint ? store.nextPosition : intent;
            store.nextPosition = undefined;
            return Math.min(max_deg, Math.max(min_deg, latest.angle * RAD_TO_DEG));
          };
          const moved = await jog(
            "body-joint",
            () => ({ [axis]: takeDeg() }),
            current,
            "gimbal",
            intended,
          );
          if (!intended()) continue;
          if (!["Adopted", "AlreadySatisfied"].includes(moved.GimbalSubmitted?.adoption)) {
            store.sliderPaused = true;
            store.cancelSlider();
            return;
          }
          continue;
        }
        const intended = () =>
          store.session === current &&
          store.sliderEpoch === epoch &&
          store.selectedJoint === joint;
        if (!intended() || !canControl()) return;
        const takeAngle = () => {
          const latest = store.nextPosition?.joint === joint ? store.nextPosition : intent;
          store.nextPosition = undefined;
          return latest.angle;
        };
        if (!current.jointEnabled) {
          if (!current.grant) {
            const acquired = await jog("acquire", joint, current, "jog", intended);
            if (!acquired.Granted || store.session !== current) {
              store.sliderPaused = true;
              store.cancelSlider();
              return;
            }
            current.grant = String(acquired.Granted.grant);
            element("control-grant").value = current.grant;
          }
          const grant = current.grant;
          const held = await jog("hold", undefined, current, "jog", intended);
          if (!intended() || current.grant !== grant) return;
          const axisResult = held.Submitted?.axes[0];
          current.jointEnabled =
            axisResult?.joint === joint &&
            ["Adopted", "AlreadySatisfied"].includes(axisResult?.adoption);
          if (!current.jointEnabled) {
            store.sliderPaused = true;
            store.cancelSlider();
            return;
          }
        }
        const moved = await jog("position", takeAngle, current, "jog", intended);
        const axisResult = moved.Submitted?.axes[0];
        if (
          axisResult?.joint !== joint ||
          !["Adopted", "AlreadySatisfied"].includes(axisResult.adoption)
        ) {
          if (axisResult && intended()) {
            status.textContent = "The position was not adopted. Check the original operation.";
          }
          store.sliderPaused = true;
          store.cancelSlider();
          return;
        }
      }
    } catch {
      store.cancelSlider();
      store.sliderPaused = true;
      if (current && store.session === current && current.settlementPending) {
        status.textContent =
          "Control session close is unconfirmed. Select Release control or Close control session to check again.";
      } else {
        status.textContent = "Control operation outcome unknown. Look up the original number.";
        if (current && store.session === current) {
          await closeControl(current).catch(() => {});
        }
      }
    }
  }

  // --- Gimbal actions, teaching/playback, and release/query ---

  async function withJog(action) {
    const current = store.session;
    if (!current || store.busy || !store.canSubmitMotion(current) || !canControl()) return;
    store.busy = true;
    redrawControl();
    try {
      await action(current);
    } catch {
      status.textContent = "Control operation outcome unknown. Look up the original number.";
    } finally {
      store.busy = false;
      redrawControl();
    }
  }

  function configuredScopeForRelease() {
    const entryScope = store.isUnifiedMotorView() ? store.motorEntry()?.scope : undefined;
    const writableEntryScope =
      entryScope === "joint" || entryScope === "gimbal" ? entryScope : undefined;
    return store.session?.scope ?? writableEntryScope ?? scope.value;
  }

  async function readRelease(releasing) {
    const query = element("control-query");
    const number = element("control-number");
    const grant = element("control-grant");
    const outcome = element("control-outcome");
    const current = store.session;
    const activeGrant = current?.grant;
    const requestedGrant = grant.value;
    const requestedNumber = number.value;
    const requestedScope = configuredScopeForRelease();
    const matchesQuery = () =>
      configuredScopeForRelease() === requestedScope && number.value === requestedNumber;

    if (releasing && !requestedGrant) {
      status.textContent = "Enter the grant ID to release.";
      return false;
    }
    const path = `/api/control/releases/${requestedNumber}`;
    store.busy = true;
    query.disabled = number.disabled = grant.disabled = true;
    redrawControl();
    outcome.hidden = true;
    status.textContent = releasing
      ? "Requesting grant release…"
      : "Looking up the original release…";
    let pending;
    try {
      const stillActive = current ? await afterPulse(current) : false;
      if (releasing && current && !stillActive) return false;
      pending = releasing
        ? consoleFetch(`${path}/${requestedGrant}`, {
            method: "POST",
            headers:
              stillActive && current
                ? store.sessionHeaders(current)
                : { "X-Control-Scope": requestedScope },
            signal: AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS),
          })
        : consoleFetch(path, {
            headers:
              stillActive && current
                ? store.sessionHeaders(current)
                : { "X-Control-Scope": requestedScope },
            signal: AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS),
          });
      if (releasing && current) current.writing = pending;
      const reply = await pending;
      const bodyText = await reply.text();
      if (!releasing && !matchesQuery()) return false;
      if (reply.ok) {
        const closed = parseJson(bodyText).Closed;
        let disposition = "Robot Control response";
        if (closed) {
          disposition =
            closed.handed_back === true ? "Handback confirmed" : "Handback unconfirmed";
        }
        outcome.textContent = bodyText;
        outcome.hidden = false;
        status.textContent = `${disposition} · release ${requestedNumber}`;
        if (releasing && closed && activeGrant === requestedGrant && store.session === current) {
          if (closed.handed_back === true) {
            if (current?.teaching === "Capture") {
              const recordingRelease = element("recording-release-number");
              if (recordingRelease) {
                recordingRelease.value = requestedNumber;
                recordingRelease.dispatchEvent(new Event("input"));
              }
            }
            if (current.scope === "joint") {
              store.clearGrant(current);
            } else {
              await closeControl(current, true);
            }
            return true;
          }
          return false;
        }
        updateGrant(current, activeGrant, reply.headers);
      } else {
        status.textContent = parseJson(bodyText).detail;
      }
    } catch {
      if (releasing || matchesQuery()) {
        status.textContent = releasing
          ? "Release outcome unknown. Look up the original release number."
          : "Could not reach the console service.";
      }
    } finally {
      if (releasing && pending && current && current.writing === pending) current.writing = undefined;
      store.busy = false;
      query.disabled = number.disabled = grant.disabled = false;
      redrawControl();
    }
    return false;
  }

  async function releaseCurrent(current) {
    current.releaseNumber ??= nextOperation();
    element("control-number").value = current.releaseNumber;
    element("control-grant").value = current.grant;
    return await readRelease(true);
  }

  async function runGimbalStop() {
    const current = store.session;
    if (!current || !current.gimbalEnabled || store.stopping || !canControl()) return;
    current.preemptEpoch = (current.preemptEpoch ?? 0) + 1;
    store.notifyGimbalWaiters();
    store.sliderPaused = true;
    store.cancelSlider();
    store.stopping = true;
    redrawControl();
    try {
      const res = await jog("stop", undefined, current, "gimbal");
      const adopted = ["Adopted", "AlreadySatisfied"].includes(res.GimbalSubmitted?.adoption);
      if (!adopted) {
        const detail =
          res.detail ??
          (res.GimbalSubmitted?.adoption
            ? `Stop ${res.GimbalSubmitted.adoption}`
            : "Stop unconfirmed");
        status.textContent = `Stop unconfirmed · ${detail}`;
        return;
      }
      current.gimbalBindState = "unbound";
      if (current.gimbal_control?.roll_deg) {
        const fault = store.matchingGimbal(current)?.fault;
        status.textContent = fault
          ? `Stop command adopted (stop status unconfirmed) · Gimbal fault ${formatGimbalFault(fault)}`
          : "Stop command adopted — verify stopped status in Gimbal feedback.";
      }
    } catch {
      status.textContent = "Stop outcome unknown. Look up the original number.";
    } finally {
      store.stopping = false;
      redrawControl();
    }
  }

  // --- Service bus registrations ---

  services.controlInUse = () => store.inUse();
  services.getControlSession = () => store.session;
  services.getJointMode = () => store.jointMode;
  services.getGimbalMode = () => store.gimbalMode;
  services.getObservedBinding = () => store.observedBinding;
  services.hasSelectableMotor = (name) =>
    store.isUnifiedMotorView() && store.motorCatalog.some((entry) => entry.joint === name);

  services.showGimbalMeasurements = (binding, frame, expires) => {
    const activeGimbal = store.session?.scope === "gimbal" ? store.session : undefined;
    const previousBound = activeGimbal?.gimbalBindState === "bound";
    const expired =
      previousBound &&
      store.gimbalReading &&
      store.gimbalReading.expires <= performance.now();
    store.gimbalReading = frame && { binding, frame, expires };
    let stateChanged = false;
    if (activeGimbal?.gimbal_control?.roll_deg) {
      const freshBound = store.freshBoundGimbalFrame(activeGimbal);
      const live = store.matchingGimbal(activeGimbal);
      if (activeGimbal.gimbalBindState === "binding_pending") {
        if (freshBound) {
          activeGimbal.gimbalBindState = "bound";
          stateChanged = true;
        } else if (live?.fault) {
          activeGimbal.gimbalBindState = "unbound";
          store.cancelSlider();
          store.sliderPaused = true;
          stateChanged = true;
        }
      } else if (activeGimbal.gimbalBindState === "bound") {
        if (expired || !freshBound) {
          activeGimbal.gimbalBindState = "unbound";
          store.cancelSlider();
          store.sliderPaused = true;
          stateChanged = true;
        }
      }
    }
    if (store.motorEntry()?.scope === "gimbal") readGimbalPosition();
    if (activeGimbal || store.hasThreeAxisGimbal()) {
      const live = store.matchingGimbal(activeGimbal);
      const uiKey = [
        Boolean(activeGimbal),
        activeGimbal?.gimbalBindState ?? "unbound",
        Boolean(store.boundGimbal(activeGimbal)),
        Boolean(store.canBindGimbal(activeGimbal)),
        live?.state ?? "",
        live?.fault ?? "",
        live?.calibrated_mask ?? "",
      ].join("|");
      if (stateChanged || uiKey !== lastGimbalUiKey) {
        lastGimbalUiKey = uiKey;
        redrawControl();
      }
    }
  };

  services.updateObservedJoints = (binding, samples, valid = true, ageUnknown = false) => {
    const { names, angles } = parseObservedJointSamples(samples);
    if (binding && binding !== store.observedBinding) {
      store.observedBinding = binding;
      store.observedJoints = names;
      store.observedAngles = valid ? angles : new Map();
      refreshMotorCatalog(true);
      updateJogRange();
      renderSelectedMotorMeasurement(binding, valid, ageUnknown);
      redrawControl();
      return;
    }
    if (!valid) {
      store.observedAngles = new Map();
      renderSelectedMotorMeasurement(undefined, false, true);
      return;
    }
    store.observedAngles = angles;
    const existing = new Set(store.observedJoints);
    const added = names.filter((name) => !existing.has(name));
    if (added.length > 0) {
      store.observedJoints = [...store.observedJoints, ...added];
      refreshMotorCatalog(true);
      updateJogRange();
      renderSelectedMotorMeasurement(binding, true, ageUnknown);
      redrawControl();
      return;
    }
    renderSelectedMotorMeasurement(binding, true, ageUnknown);
  };

  // --- DOM listeners ---

  connect.addEventListener("click", async () => {
    try {
      if (store.session) {
        await closeControl(store.session, true);
        updateJogRange();
      } else {
        const entry = store.isUnifiedMotorView() ? store.motorEntry() : undefined;
        if (store.isUnifiedMotorView() && entry?.scope === "observe") return;
        const targetScope =
          entry?.scope === "joint" || entry?.scope === "gimbal" ? entry.scope : scope.value;
        const current = await openControl(targetScope);
        if (current?.scope === "joint") showJointMode(current);
      }
    } catch {
      status.textContent = "Control session close is unconfirmed. Check the original operation.";
    }
  });

  scope.addEventListener("change", () => {
    updateJogRange();
    redrawControl();
    if (scope.value === "joint" && !store.jointMode) void loadControlScopes();
  });

  jogJoint.addEventListener("change", () => void selectJoint(jogJoint.value));
  jogPosition.addEventListener("pointerdown", () => {
    store.sliderPaused = false;
  });
  jogPosition.addEventListener("keydown", (event) => {
    const adjustsPosition = [
      "ArrowLeft",
      "ArrowRight",
      "ArrowUp",
      "ArrowDown",
      "PageUp",
      "PageDown",
    ].includes(event.key);
    if (adjustsPosition && jogTarget.textContent === "—" && !jogPosition.dataset.measuredStart) {
      event.preventDefault();
      return;
    }
    if (!event.repeat) store.sliderPaused = false;
  });
  jogPosition.addEventListener("input", () => {
    const entry = store.motorEntry();
    const value = jogPosition.valueAsNumber;
    if (
      !entry ||
      !entry.writable ||
      store.sliderPaused ||
      jogPosition.disabled ||
      !canControl() ||
      !Number.isFinite(value)
    ) {
      return;
    }
    const gimbal = entry.scope === "gimbal";
    const current = store.session;
    if (current && current.scope !== entry.scope) return;
    const angle = Math.min(entry.max_rad, Math.max(entry.min_rad, value));
    jogTarget.textContent = gimbal
      ? `${formatMeasurement(angle, " rad")} (${formatMeasurement(angle * RAD_TO_DEG, "°")})`
      : formatMeasurement(angle);
    store.nextPosition = {
      current,
      joint: entry.joint,
      axis: entry.axis,
      angle,
      min_deg: entry.min_deg,
      max_deg: entry.max_deg,
      gimbal,
      epoch: store.sliderEpoch,
    };
    store.sliderRun ??= moveSlider().finally(() => {
      store.sliderRun = undefined;
      if (store.motorEntry()?.scope === "gimbal") readGimbalPosition();
      redrawControl();
    });
    redrawControl();
  });

  gimbalAcquire.addEventListener("click", async () => {
    if (store.busy || store.stopping || store.opening || !canControl()) return;
    if (!store.session) {
      if (!store.hasThreeAxisGimbal()) return;
      const opened = await openControl("gimbal");
      if (!opened) return;
    }
    if (store.session?.scope !== "gimbal") return;
    await withJog(async (current) => {
      await acquireAndBindHeadAxes(store, current, { jog, allowMaintenance: true });
    });
  });

  for (const action of GIMBAL_ACTIONS) {
    element(`gimbal-${action}`).addEventListener("click", () => {
      if (action === "stop") return runGimbalStop();
      return withJog(async (current) => {
        if (!current.gimbalEnabled) return;
        if (store.matchingGimbal(current)?.state === 5) {
          status.textContent = "Gimbal calibration in progress — please wait.";
          return;
        }
        store.cancelSlider();
        let value;
        if (action === "relative") {
          if (!gimbalYaw.reportValidity() || !gimbalPitch.reportValidity()) return;
          value = { yaw_deg: gimbalYaw.valueAsNumber, pitch_deg: gimbalPitch.valueAsNumber };
        }
        const res = await jog(action, value, current, "gimbal");
        const adopted = ["Adopted", "AlreadySatisfied"].includes(res.GimbalSubmitted?.adoption);
        if (adopted && action === "calibrate") current.gimbalBindState = "unbound";
        if (action === "calibrate" && current.gimbal_control?.roll_deg && adopted) {
          status.textContent = "Calibrating gimbal (please wait ~7 s)…";
        }
      });
    });
  }

  teachingAcquire.addEventListener("click", () =>
    withJog(async (current) => {
      if (!current.teaching) return;
      const acquire = await jog("acquire", undefined, current, current.scope);
      if (!acquire.Granted || store.session !== current || !canControl()) return;
      current.grant = String(acquire.Granted.grant);
      element("control-grant").value = current.grant;
    }),
  );

  element("playback-enable").addEventListener("click", () =>
    withJog(async (current) => {
      const grant = current.grant;
      const held = await jog("hold", undefined, current, "playback");
      if (store.session !== current || current.grant !== grant || !canControl()) return;
      const axes = held.Submitted?.axes;
      current.playbackEnabled = Boolean(
        axes?.length &&
          axes.every((axis) => ["Adopted", "AlreadySatisfied"].includes(axis.adoption)),
      );
    }),
  );

  element("jog-query").addEventListener("submit", async (event) => {
    event.preventDefault();
    const action = element("jog-operation").value;
    const number = element("jog-number").value;
    const current = store.session;
    const grant = current?.grant;
    const matchesQuery = () =>
      action === element("jog-operation").value && number === element("jog-number").value;
    try {
      const stillActive = await afterPulse(current);
      const spec = OPERATION_ROUTES[action];
      if (!spec) {
        status.textContent = "Select a valid control operation.";
        return;
      }
      const response = await call(`/api/control/${spec.path}/${number}`, {
        headers:
          stillActive && current?.scope === spec.scope
            ? store.sessionHeaders(current)
            : { "X-Control-Scope": spec.scope },
        signal: AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS),
      });
      if (!matchesQuery()) return;
      updateGrant(current, grant, response.headers);
      showJogOutcome(response, number);
    } catch {
      if (matchesQuery()) {
        status.textContent = "Could not look up the original control operation.";
      }
    }
  });

  element("release-current").addEventListener("click", async () => {
    const current = store.session;
    if (store.busy || store.jointChange || (!current && !store.sliderRun)) return;
    store.sliderPaused = true;
    store.cancelSlider();
    if (!current) return;
    store.jointChange = true;
    redrawControl();
    try {
      await store.sliderRun;
      if (current !== store.session) return;
      const settled = !current.grant || (await releaseCurrent(current));
      if (
        settled &&
        current === store.session &&
        (current.scope === "joint" || current.scope === "gimbal")
      ) {
        await closeControl(current, true);
      }
    } catch {
      if (current === store.session && (current.settlementPending || current.closing)) {
        status.textContent =
          "Control session close is unconfirmed. Select Release control or Close control session to check again.";
      }
    } finally {
      store.jointChange = undefined;
      updateJogRange();
      redrawControl();
    }
  });

  releaseForm.addEventListener("submit", async (event) => {
    event.preventDefault();
    const releasing = event.submitter === send;
    if (!releasing || !store.sliderRun) {
      await readRelease(releasing);
      return;
    }
    store.sliderPaused = true;
    store.jointChange = true;
    redrawControl();
    try {
      store.cancelSlider();
      await store.sliderRun;
      await readRelease(true);
    } finally {
      store.jointChange = undefined;
      redrawControl();
    }
  });

  window.addEventListener("blur", stopControl);
  window.addEventListener("pagehide", stopControl);
  element("control").addEventListener("pointercancel", stopControl);
  document.addEventListener("visibilitychange", () => {
    if (document.hidden) stopControl();
  });

  async function loadControlScopes() {
    let retryLoad = true;
    try {
      const catalog = await loadMotorCatalog();
      const value = catalog?.scopes;
      const scopeStates = catalog?.scopeStates ?? {};
      if (!Array.isArray(value)) throw Error(SCOPE_LOAD_ERROR);
      store.availableScopes = value;
      const selected = scope.value;
      const hideUnifiedGimbal =
        store.hasThreeAxisGimbal() && value.includes("joint") && value.includes("gimbal");
      const visibleScopes = hideUnifiedGimbal ? value.filter((name) => name !== "gimbal") : value;
      scope.replaceChildren(
        ...visibleScopes.map((name) => new Option(SCOPE_DESCRIPTIONS[name] ?? name, name)),
      );
      if (visibleScopes.includes(selected)) scope.value = selected;
      else if (visibleScopes.includes("joint")) scope.value = "joint";
      const recordingTeaching = element("recording-teaching");
      if (recordingTeaching) recordingTeaching.hidden = !value.includes("teaching");
      if (status.textContent === SCOPE_LOAD_ERROR) status.textContent = "";
      element("control").hidden = value.length === 0 && store.observedJoints.length === 0;
      redrawControl();
      const anyUnavailable = value.some((name) => scopeStates[name] === "unavailable");
      if (anyUnavailable && !isConsoleChanged()) {
        setTimeout(loadControlScopes, STARTUP_READ_RETRY_MS);
      }
    } catch (error) {
      retryLoad = error?.retryable !== false;
      status.textContent = SCOPE_LOAD_ERROR;
      if (!isConsoleChanged() && retryLoad) setTimeout(loadControlScopes, STARTUP_READ_RETRY_MS);
    }
  }

  void loadControlScopes();
}
