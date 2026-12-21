/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

/**
 * Unified Single-Axis Motor Controls (Body Joints & Head Gimbal), direct E-Stop,
 * Clear E-Stop (`expected_estop_epoch`), interactive Telemetry chart, and host diagnostics.
 */

import { API_ROUTES, clearEstop, postJson, releaseControl, tripEstop } from "./api.js";
import {
  BODY_SETTLE_EPSILON_DEG,
  BODY_SETTLE_WINDOW_MS,
  DEG_TO_RAD,
  GIMBAL_SETTLE_EPSILON_DEG,
  GIMBAL_SETTLE_WINDOW_MS,
  RAD_TO_DEG,
  applyAxisSliderBounds,
  applyEstopButtonState,
  buildGimbalMovePayload,
  clampToLimits,
  createCoalescedSender,
  createSliderSettleGuard,
  deriveGimbalControlFlags,
  deriveSafetyUiState,
  findGimbalSpecEntry,
  formatDeg,
  formatEstopTripStatus,
  formatGimbalActionStatus,
  formatGimbalAxisReadout,
  formatPowerHealthPill,
  formatSelectedJointHealth,
  formatSystemLatencyLines,
  hasValidLimits,
  isBodyJointValid,
  isGimbalAxisMeasured,
  resolveGimbalAxisTargetDeg,
  resolveGimbalHalSlot,
} from "./control-model.js";
import {
  element,
  formatApiError,
  getSnapshotPermissions,
  isOrdinaryMotionAllowed,
  resolveFreshnessState,
  setStatusBanner,
  setText,
} from "./dom.js";
import { dedupAxisJoints } from "./robot-view.js";
import { onStateSnapshot } from "./stream.js";
import { initTelemetryScope } from "./telemetry-scope.js";

export {
  applyEstopButtonState,
  buildGimbalMovePayload,
  createCoalescedSender,
  createSliderSettleGuard,
  deriveGimbalControlFlags,
  deriveSafetyUiState,
  formatEstopTripStatus,
  formatGimbalActionStatus,
  formatGimbalAxisReadout,
  isBodyJointValid,
  isGimbalAxisMeasured,
  resolveGimbalAxisTargetDeg,
};

function projectSnapshotAxes(snap) {
  const rawJoints = Array.isArray(snap.joints) ? snap.joints : [];
  const gimbalAxes = Array.isArray(snap.topology?.gimbal_axis_joints) ? snap.topology.gimbal_axis_joints : [];
  const dedup = dedupAxisJoints(rawJoints, gimbalAxes);
  const jointMap = new Map(rawJoints.map((j) => [j.name, j]));
  return { rawJoints, gimbalAxes, dedup, jointMap };
}

function syncSafetyAndRelease(dom, state, snap) {
  if (!snap) return;
  state.currentEstopEpoch = Number(snap.safety?.estop_epoch ?? 0);
  const perms = getSnapshotPermissions(snap);
  applyEstopButtonState(dom.estopBtn, deriveSafetyUiState(snap));
  const keepReleaseReachable = Boolean(snap.motion_active || !perms.connected || !perms.telemetryFresh);
  if (dom.releaseBtn) dom.releaseBtn.hidden = !keepReleaseReachable;
}

function syncGimbalDropdown(dom, state, snap, syncSelectedGimbalUi) {
  const specs = snap.topology?.gimbal_axes;
  if (!dom.gimbalSelect || !Array.isArray(specs) || specs.length === 0) return;
  const key = specs
    .map((s) => `${s.role}:${s.slot ?? ""}:${s.name}:${s.min_rad}:${s.max_rad}:${s.ui_step_rad ?? ""}`)
    .join("|");
  if (key === state.populatedGimbalKey) return;
  state.populatedGimbalKey = key;
  state.gimbalSpecs = specs;
  const prev = dom.gimbalSelect.value;
  dom.gimbalSelect.innerHTML = "";
  state.gimbalSpecs.forEach((spec, idx) => {
    const opt = document.createElement("option");
    opt.value = String(idx);
    opt.textContent = spec.name || spec.role || `Axis ${idx + 1}`;
    dom.gimbalSelect.appendChild(opt);
  });
  dom.gimbalSelect.disabled = false;
  dom.gimbalSelect.value = prev && Number(prev) < state.gimbalSpecs.length ? prev : "0";
  syncSelectedGimbalUi(state.activeAxis.kind === "gimbal");
}

function syncBodyDropdown(dom, state, bodyJoints, syncSelectedBodyUi) {
  const key = bodyJoints.join(",");
  if (!dom.jointSelect || !key || key === state.populatedBodyKey) return;
  state.populatedBodyKey = key;
  const prev = dom.jointSelect.value;
  dom.jointSelect.innerHTML = "";
  for (const axisName of bodyJoints) {
    const opt = document.createElement("option");
    opt.value = axisName;
    opt.textContent = axisName;
    dom.jointSelect.appendChild(opt);
  }
  dom.jointSelect.disabled = false;
  dom.jointSelect.value = prev && bodyJoints.includes(prev) ? prev : bodyJoints[0];
  syncSelectedBodyUi(!state.activeAxis.signalId || state.activeAxis.kind === "body");
}

function syncLiveSliderReadouts(dom, state, snap, helpers) {
  const selBodyName = dom.jointSelect?.value || "";
  const selBody = helpers.measuredBodyJoint(selBodyName);
  const measuredBodyDeg = isBodyJointValid(selBody) ? selBody.position_rad * RAD_TO_DEG : NaN;
  if (selBody && !helpers.bodyGuard.shouldHold(selBodyName, measuredBodyDeg, helpers.bodySender.isBusy())) {
    if (Number.isFinite(measuredBodyDeg)) {
      if (dom.jointSlider && hasValidLimits(selBody)) dom.jointSlider.value = String(measuredBodyDeg);
      setText(dom.jointValueOut, formatDeg(measuredBodyDeg));
    } else {
      setText(dom.jointValueOut, "—");
    }
  }
  syncSelectedJointHealth(dom, selBody, snap.body_electrical?.limits);
  if (!snap.gimbal) return;
  const freshness = resolveFreshnessState(snap);
  const gimbalStale = snap.gimbal.stale === true || freshness === "disconnected";
  const inhibited = freshness === "inhibited";
  const active = !snap.gimbal.stopped && !gimbalStale && !inhibited;
  if (dom.gimbalStateEl) {
    const runState = typeof snap.gimbal.run_state === "string" ? snap.gimbal.run_state : "";
    const faultCode = Number(snap.gimbal.fault_code ?? 0);
    if (freshness === "disconnected") {
      dom.gimbalStateEl.dataset.state = "unavailable";
      setText(dom.gimbalStateEl, "Offline");
    } else if (inhibited) {
      dom.gimbalStateEl.dataset.state = "unavailable";
      setText(dom.gimbalStateEl, "Inhibited");
    } else if (gimbalStale) {
      dom.gimbalStateEl.dataset.state = "stale";
      setText(dom.gimbalStateEl, "Stale");
    } else if (faultCode !== 0 || runState === "fault") {
      dom.gimbalStateEl.dataset.state = "unavailable";
      setText(dom.gimbalStateEl, faultCode !== 0 ? `Fault (${faultCode})` : "Fault");
    } else if (runState === "calibrating") {
      dom.gimbalStateEl.dataset.state = "stale";
      setText(dom.gimbalStateEl, "Calibrating");
    } else if (runState === "homing") {
      dom.gimbalStateEl.dataset.state = "stale";
      setText(dom.gimbalStateEl, "Homing");
    } else {
      dom.gimbalStateEl.dataset.state = active ? "available" : "idle";
      setText(dom.gimbalStateEl, active ? "Active" : "Standby");
    }
  }
  const selG = helpers.selectedGimbalSpec();
  if (selG) {
    const role = selG.spec.role || selG.spec.name || "";
    const resolvedDeg = resolveGimbalAxisTargetDeg(snap.gimbal, selG.slot);
    if (!helpers.gimbalGuard.shouldHold(role, resolvedDeg ?? NaN, helpers.gimbalSender.isBusy())) {
      if (Number.isFinite(resolvedDeg) && dom.gimbalSlider && hasValidLimits(selG.spec)) {
        dom.gimbalSlider.value = String(resolvedDeg);
      }
      setText(dom.gimbalValueOut, formatGimbalAxisReadout(snap.gimbal, selG.slot));
    }
  }
}

function buildObservationAxisRow(axisName, dom, state, helpers) {
  const gEntry = helpers.findGimbalSpecByName(axisName);
  const isGimbal = gEntry !== null;
  const li = document.createElement("li");
  li.dataset.joint = axisName;
  li.dataset.kind = isGimbal ? "gimbal" : "body";
  li.title = isGimbal ? "Click to select and plot gimbal axis" : "Click to select and plot body joint";
  const nameSpan = document.createElement("span");
  nameSpan.textContent = axisName;
  const valSpan = document.createElement("span");
  const pos = helpers.measuredPositionForAnyAxis(axisName);
  valSpan.textContent = isGimbal
    ? formatGimbalAxisReadout(state.lastSnap?.gimbal, gEntry.slot)
    : Number.isFinite(pos)
      ? formatDeg(pos * RAD_TO_DEG)
      : "—";
  li.append(nameSpan, valSpan);
  li.addEventListener("click", () => {
    if (isGimbal && dom.gimbalSelect) {
      dom.gimbalSelect.value = String(gEntry.idx);
      helpers.syncSelectedGimbalUi(false);
      helpers.focusGimbalAxis(gEntry.spec, true);
    } else if (dom.jointSelect) {
      dom.jointSelect.value = axisName;
      helpers.syncSelectedBodyUi(false);
      helpers.focusBodyAxis(axisName, true);
    }
  });
  return li;
}

function syncObservationPanel(dom, state, snap, dedup, helpers) {
  const controlHz = Number(snap.topology?.control_hz || 0);
  const freshness = resolveFreshnessState(snap);
  if (dom.obsStatus) {
    if (freshness === "disconnected") {
      dom.obsStatus.dataset.state = "unavailable";
      setText(dom.obsStatus, "Offline");
    } else if (freshness === "inhibited") {
      dom.obsStatus.dataset.state = "unavailable";
      setText(dom.obsStatus, "Inhibited");
    } else if (freshness === "stale") {
      dom.obsStatus.dataset.state = "stale";
      setText(dom.obsStatus, "Stale");
    } else {
      dom.obsStatus.dataset.state = "available";
      setText(dom.obsStatus, controlHz > 0 ? `${controlHz} Hz` : "Live");
    }
  }
  if (dom.obsCount) {
    setText(
      dom.obsCount,
      `${dedup.bodyJoints.length} body · ${dedup.gimbalJoints.length} gimbal · Click any row to plot`,
    );
  }
  if (dom.obsSummary && dedup.allAxes.length > 0) {
    setText(dom.obsSummary, `All ${dedup.allAxes.length} axes`);
  }
  if (!dom.obsJointsList) return;

  const obsKey = dedup.allAxes.join(",");
  if (obsKey && obsKey !== state.populatedObsKey) {
    state.populatedObsKey = obsKey;
    dom.obsJointsList.innerHTML = "";
    for (const axisName of dedup.allAxes) {
      dom.obsJointsList.appendChild(buildObservationAxisRow(axisName, dom, state, helpers));
    }
    helpers.highlightSelectedAxisRow();
    return;
  }
  for (const li of dom.obsJointsList.children) {
    if (!li.lastElementChild) continue;
    if (li.dataset.kind === "gimbal") {
      const gEntry = helpers.findGimbalSpecByName(li.dataset.joint);
      setText(li.lastElementChild, formatGimbalAxisReadout(state.lastSnap?.gimbal, gEntry?.slot ?? -1));
    } else {
      const val = helpers.measuredPositionForAnyAxis(li.dataset.joint);
      setText(li.lastElementChild, Number.isFinite(val) ? formatDeg(val * RAD_TO_DEG) : "—");
    }
  }
}

/**
 * Consumes backend-projected `snap.host_health` (`project_host_health_honest`) directly.
 */
function syncHostHealth(dom, hostHealth) {
  if (!hostHealth || typeof hostHealth !== "object") return;
  const hasCpuTemp = typeof hostHealth.cpu_temp_c === "number" && Number.isFinite(hostHealth.cpu_temp_c);
  const hasCpuUsage = typeof hostHealth.cpu_usage_pct === "number" && Number.isFinite(hostHealth.cpu_usage_pct);
  const hasMem =
    typeof hostHealth.mem_total_mib === "number" &&
    Number.isFinite(hostHealth.mem_total_mib) &&
    hostHealth.mem_total_mib > 0;
  const hasDisk = typeof hostHealth.disk_free_mib === "number" && Number.isFinite(hostHealth.disk_free_mib);
  const hasWifi = typeof hostHealth.wifi_rssi_dbm === "number" && Number.isFinite(hostHealth.wifi_rssi_dbm);

  const cpuC = hasCpuTemp ? `${hostHealth.cpu_temp_c.toFixed(1)} °C` : "—";
  const cpuPct = hasCpuUsage ? `${hostHealth.cpu_usage_pct.toFixed(0)}%` : "—";
  const ramText = hasMem ? `${hostHealth.mem_used_mib ?? 0} / ${hostHealth.mem_total_mib} MiB` : "—";
  const diskText = hasDisk ? `${hostHealth.disk_free_mib} MiB` : "—";
  const wifiText = hasWifi ? `${hostHealth.wifi_rssi_dbm} dBm` : "—";

  if (dom.healthPill) {
    dom.healthPill.hidden = !hasCpuUsage && !hasCpuTemp;
    setText(dom.healthPill, `CPU ${cpuPct} · ${cpuC}`);
  }
  if (dom.systemSummary) {
    setText(
      dom.systemSummary,
      `CPU ${cpuPct} (${cpuC})\nRAM ${ramText}\nDisk ${diskText} free · Wi-Fi ${wifiText}`,
    );
  }
}

function syncSelectedJointHealth(dom, joint, limits) {
  if (!dom.jointHealthRow || !dom.jointHealth) return;
  const info = formatSelectedJointHealth(joint, limits);
  dom.jointHealthRow.hidden = !info;
  if (!info) return;
  dom.jointHealth.dataset.tone = info.tone;
  setText(dom.jointHealth, info.text);
}

function syncPowerHealthPill(dom, bodyElectrical) {
  if (!dom.powerPill) return;
  const info = formatPowerHealthPill(bodyElectrical);
  dom.powerPill.hidden = !info;
  if (!info) return;
  dom.powerPill.dataset.tone = info.tone;
  dom.powerPill.title = info.title;
  setText(dom.powerPill, info.text);
}

function syncLatencyDiagnostics(dom, snap) {
  if (!dom.latencySummary) return;
  const lines = formatSystemLatencyLines(snap);
  dom.latencySummary.hidden = lines.length === 0;
  if (lines.length > 0) setText(dom.latencySummary, lines.join("\n"));
}

function syncTactileSensors(dom, touch, pressure) {
  if (!dom.tactileSummary) return;
  const lines = [];
  if (touch && typeof touch === "object") {
    if (touch.valid === true) {
      const chs = Array.isArray(touch.active_channels) ? touch.active_channels : [];
      const activeText = chs.length > 0 ? `Ch ${chs.join(", ")}` : "None";
      const maskHex = `0x${(Number(touch.active_mask) >>> 0).toString(16).padStart(6, "0")}`;
      const dropped = Number(touch.dropped_events) > 0 ? ` · Dropped ${touch.dropped_events}` : "";
      lines.push(`Touch    ${activeText} · ${maskHex}${dropped}`);
    } else {
      lines.push("Touch    Waiting…");
    }
  }
  if (pressure && typeof pressure === "object") {
    if (pressure.valid === true && typeof pressure.millivolts === "number" && Number.isFinite(pressure.millivolts)) {
      const adc = Number.isFinite(pressure.raw_adc) ? ` (ADC ${pressure.raw_adc})` : "";
      lines.push(`Pressure ${pressure.millivolts.toFixed(1)} mV${adc}`);
    } else {
      lines.push("Pressure Waiting…");
    }
  }
  dom.tactileSummary.hidden = lines.length === 0;
  if (lines.length > 0) setText(dom.tactileSummary, lines.join("\n"));
}

function bindBodyJointEvents(dom, state, helpers) {
  const { bodySender, bodyGuard } = helpers;
  const focusSelectedBody = () => {
    const name = dom.jointSelect?.value;
    if (name && state.activeAxis.signalId !== `joint:${name}:pos`) {
      helpers.focusBodyAxis(name, false);
    }
  };
  const dispatchBodyTarget = () => {
    const name = dom.jointSelect?.value;
    const rawDeg = Number(dom.jointSlider.value);
    const info = helpers.measuredBodyJoint(name);
    const targetRad =
      info && hasValidLimits(info)
        ? clampToLimits(rawDeg * DEG_TO_RAD, info.min_rad, info.max_rad)
        : rawDeg * DEG_TO_RAD;
    const deg = targetRad * RAD_TO_DEG;
    setText(dom.jointValueOut, formatDeg(deg));
    if (!name || !Number.isFinite(targetRad)) return;
    if (!isOrdinaryMotionAllowed(state.lastSnap)) return;
    if (state.activeAxis.signalId !== `joint:${name}:pos`) helpers.focusBodyAxis(name, false);
    bodyGuard.recordCommand(name, deg);
    void bodySender.send({ joint: name, target_rad: targetRad });
  };
  dom.jointSelect?.addEventListener("focus", focusSelectedBody);
  dom.jointSelect?.addEventListener("change", () => {
    bodyGuard.clear();
    helpers.syncSelectedBodyUi(true);
    helpers.setCtrlStatus("");
  });
  dom.jointSlider?.addEventListener("focus", focusSelectedBody);
  dom.jointSlider?.addEventListener("pointerdown", () => {
    bodyGuard.beginDrag();
    if (dom.jointSelect?.value) helpers.focusBodyAxis(dom.jointSelect.value, false);
  });
  dom.jointSlider?.addEventListener("pointerup", () => bodyGuard.endDrag());
  dom.jointSlider?.addEventListener("pointercancel", () => bodyGuard.endDrag());
  dom.jointSlider?.addEventListener("blur", () => bodyGuard.endDrag());
  dom.jointSlider?.addEventListener("input", dispatchBodyTarget);
  dom.jointSlider?.addEventListener("change", () => {
    bodyGuard.endDrag();
    dispatchBodyTarget();
  });
}

function bindGimbalControlEvents(dom, state, helpers) {
  const { gimbalSender, gimbalGuard } = helpers;
  const focusSelectedGimbal = () => {
    const entry = helpers.selectedGimbalSpec();
    if (entry && state.activeAxis.signalId !== `gimbal:${entry.spec.role || entry.spec.name || ""}`) {
      helpers.focusGimbalAxis(entry.spec, false);
    }
  };
  const dispatchGimbalTarget = () => {
    const entry = helpers.selectedGimbalSpec();
    const rawDeg = Number(dom.gimbalSlider.value);
    const deg =
      entry && hasValidLimits(entry.spec)
        ? clampToLimits(rawDeg, entry.spec.min_rad * RAD_TO_DEG, entry.spec.max_rad * RAD_TO_DEG)
        : rawDeg;
    setText(dom.gimbalValueOut, formatDeg(deg));
    if (!entry || !Number.isFinite(deg)) return;
    if (!isOrdinaryMotionAllowed(state.lastSnap)) return;
    const axis = entry.spec.role || entry.spec.name || "";
    if (!axis) return;
    if (state.activeAxis.signalId !== `gimbal:${axis}`) helpers.focusGimbalAxis(entry.spec, false);
    gimbalGuard.recordCommand(axis, deg);
    const owner = String(state.lastSnap?.authority?.owner ?? "");
    const takingOver = owner !== "" && owner !== "operator";
    void gimbalSender.send({
      axis,
      deg,
      expectedGimbalGeneration: takingOver ? null : Number(state.lastSnap?.gimbal?.generation ?? 0),
    });
  };
  dom.gimbalSelect?.addEventListener("focus", focusSelectedGimbal);
  dom.gimbalSelect?.addEventListener("change", () => {
    gimbalGuard.clear();
    helpers.syncSelectedGimbalUi(true);
    helpers.setCtrlStatus("");
  });
  dom.gimbalSlider?.addEventListener("focus", focusSelectedGimbal);
  dom.gimbalSlider?.addEventListener("pointerdown", () => {
    gimbalGuard.beginDrag();
    const entry = helpers.selectedGimbalSpec();
    if (entry) helpers.focusGimbalAxis(entry.spec, false);
  });
  dom.gimbalSlider?.addEventListener("pointerup", () => gimbalGuard.endDrag());
  dom.gimbalSlider?.addEventListener("pointercancel", () => gimbalGuard.endDrag());
  dom.gimbalSlider?.addEventListener("blur", () => gimbalGuard.endDrag());
  dom.gimbalSlider?.addEventListener("input", dispatchGimbalTarget);
  dom.gimbalSlider?.addEventListener("change", () => {
    gimbalGuard.endDrag();
    dispatchGimbalTarget();
  });

  for (const [btn, cmd] of [
    [dom.gimbalHomeBtn, "home"],
    [dom.gimbalCalBtn, "calibrate"],
    [dom.gimbalStopBtn, "stop"],
  ]) {
    btn?.addEventListener("click", async () => {
      if (cmd === "stop") {
        gimbalSender.invalidate();
      }
      gimbalGuard.clear();
      try {
        const res = await postJson(API_ROUTES.CONTROL_GIMBAL, { cmd });
        const feedback = formatGimbalActionStatus(cmd, res, null);
        helpers.setCtrlStatus(feedback.message, feedback.tone);
      } catch (err) {
        const feedback = formatGimbalActionStatus(cmd, null, err);
        helpers.setCtrlStatus(feedback.message, feedback.tone);
      }
    });
  }
}

function bindSafetyButtons(dom, state, setCtrlStatus, clearGuards) {
  dom.estopBtn?.addEventListener("click", async () => {
    const safetyUi = deriveSafetyUiState(state.lastSnap);
    if (safetyUi.action === "clear") {
      const clearedMsg = safetyUi.isBootOnly ? "Boot inhibit cleared" : "E-Stop cleared";
      const rejectedMsg = safetyUi.isBootOnly ? "Clear boot inhibit rejected" : "Clear E-Stop rejected";
      const failedMsg = safetyUi.isBootOnly ? "Clear boot inhibit failed" : "Clear E-Stop failed";
      try {
        const res = await clearEstop(state.currentEstopEpoch);
        setCtrlStatus(
          res.ok ? clearedMsg : formatApiError(res.data, rejectedMsg),
          res.ok ? "info" : "error",
        );
      } catch (err) {
        setCtrlStatus(err?.message || failedMsg, "error");
      }
      return;
    }
    clearGuards();
    try {
      const res = await tripEstop("operator_ui");
      const status = formatEstopTripStatus(res, null);
      setCtrlStatus(status.message, status.tone);
    } catch (err) {
      const status = formatEstopTripStatus(null, err);
      setCtrlStatus(status.message, status.tone);
    }
  });
  dom.releaseBtn?.addEventListener("click", async () => {
    clearGuards();
    try {
      const res = await releaseControl();
      if (!res.ok) {
        setCtrlStatus(formatApiError(res.data, "Release failed"), "error");
        return;
      }
      const confirmed = res.data?.stop_confirmed === true || res.data?.status === "stopped";
      setCtrlStatus(
        confirmed ? "Torque released" : "Release requested · Waiting for torque off",
        confirmed ? "info" : "warn",
      );
    } catch (err) {
      setCtrlStatus(err?.message || "Release request failed", "error");
    }
  });
}

function collectControlDom() {
  return {
    estopBtn: element("emergency-stop"),
    jointSelect: element("jog-joint"),
    jointRange: element("jog-range"),
    jointSlider: element("jog-position"),
    jointValueOut: element("jog-value"),
    jointDetails: element("jog-motor-details"),
    jointHealthRow: element("jog-health-row"),
    jointHealth: element("jog-health"),
    releaseBtn: element("release-current"),
    controlStatus: element("control-status"),
    gimbalHomeBtn: element("gimbal-home"),
    gimbalCalBtn: element("gimbal-calibrate"),
    gimbalStopBtn: element("gimbal-stop"),
    gimbalSelect: element("gimbal-axis"),
    gimbalDetails: element("gimbal-axis-details"),
    gimbalSlider: element("gimbal-position"),
    gimbalValueOut: element("gimbal-value"),
    gimbalRange: element("gimbal-range"),
    gimbalStateEl: element("observation-gimbal-state"),
    powerPill: element("power-health-pill"),
    healthPill: element("system-health-pill"),
    systemSummary: element("system-summary"),
    latencySummary: element("latency-summary"),
    tactileSummary: element("tactile-summary"),
    obsStatus: element("observation-status"),
    obsCount: element("observation-count"),
    obsSummary: element("observation-axes-summary"),
    obsJointsList: element("observation-joints"),
  };
}

export function initControlPanel() {
  const dom = collectControlDom();
  const state = {
    activeAxis: { kind: "body", name: "", signalId: "" },
    currentEstopEpoch: 0,
    populatedBodyKey: "",
    populatedGimbalKey: "",
    populatedObsKey: "",
    jointMap: new Map(),
    gimbalSpecs: [],
    gimbalAxes: [],
    lastSnap: null,
  };

  const scope = initTelemetryScope({
    getActiveSignalId: () => state.activeAxis.signalId,
  });

  const setCtrlStatus = (message, tone = "info") => setStatusBanner(dom.controlStatus, message, tone);

  const bodyGuard = createSliderSettleGuard({
    settleWindowMs: BODY_SETTLE_WINDOW_MS,
    epsilon: BODY_SETTLE_EPSILON_DEG,
  });
  const gimbalGuard = createSliderSettleGuard({
    settleWindowMs: GIMBAL_SETTLE_WINDOW_MS,
    epsilon: GIMBAL_SETTLE_EPSILON_DEG,
  });

  const bodySender = createCoalescedSender(async (payload, sendEpoch) => {
    if (!payload?.joint || !Number.isFinite(payload.target_rad)) return;
    if (sendEpoch !== bodySender.currentEpoch()) return;
    if (!isOrdinaryMotionAllowed(state.lastSnap)) return;
    try {
      const res = await postJson(API_ROUTES.CONTROL_MANUAL_JOG, {
        joint: payload.joint,
        target_rad: payload.target_rad,
      });
      if (sendEpoch !== bodySender.currentEpoch()) return;
      setCtrlStatus(res.ok ? "" : formatApiError(res.data, "Joint move rejected"), "error");
    } catch (err) {
      if (sendEpoch !== bodySender.currentEpoch()) return;
      setCtrlStatus(err?.message || "Joint move failed", "error");
    }
  });

  const gimbalSender = createCoalescedSender(async (target, sendEpoch) => {
    if (!target || sendEpoch !== gimbalSender.currentEpoch()) return;
    const perms = getSnapshotPermissions(state.lastSnap);
    if (!isOrdinaryMotionAllowed(state.lastSnap) || state.lastSnap?.gimbal?.stale === true) {
      setCtrlStatus("Cannot move gimbal · Telemetry stale or offline", "warn");
      return;
    }
    const flags = deriveGimbalControlFlags({
      permissions: perms,
      gimbal: state.lastSnap?.gimbal,
    });
    if (!flags.canMove) {
      setCtrlStatus("Cannot move gimbal · Gimbal not ready", "warn");
      return;
    }
    const owner = String(state.lastSnap?.authority?.owner ?? "");
    const takingOver = owner !== "" && owner !== "operator";
    const expectedGimbalGen = takingOver ? null : target.expectedGimbalGeneration;
    const built = buildGimbalMovePayload(
      state.gimbalSpecs,
      { [target.axis]: target.deg },
      expectedGimbalGen,
    );
    if (!built.ok) {
      setCtrlStatus("Cannot move gimbal · Invalid axis target", "warn");
      return;
    }
    try {
      const res = await postJson(API_ROUTES.CONTROL_GIMBAL, built.body);
      if (sendEpoch !== gimbalSender.currentEpoch()) return;
      if (res.ok && Number.isInteger(res.data?.gimbal_generation) && state.lastSnap?.gimbal) {
        state.lastSnap.gimbal.generation = res.data.gimbal_generation;
      }
      setCtrlStatus(res.ok ? "" : formatApiError(res.data, "Gimbal move rejected"), "error");
    } catch (err) {
      if (sendEpoch !== gimbalSender.currentEpoch()) return;
      setCtrlStatus(err?.message || "Gimbal move failed", "error");
    }
  });

  function measuredBodyJoint(name) {
    return name ? state.jointMap.get(name) || null : null;
  }

  function selectedGimbalSpec() {
    const idx = Number(dom.gimbalSelect?.value);
    if (!Number.isInteger(idx) || idx < 0 || idx >= state.gimbalSpecs.length) return null;
    const spec = state.gimbalSpecs[idx];
    return { spec, idx, slot: resolveGimbalHalSlot(spec, idx) };
  }

  function findGimbalSpecByName(axisName) {
    return findGimbalSpecEntry(state.gimbalSpecs, state.gimbalAxes, axisName);
  }

  function measuredPositionForAnyAxis(name) {
    const body = state.jointMap.get(name);
    if (body) return isBodyJointValid(body) ? body.position_rad : NaN;
    const gEntry = findGimbalSpecByName(name);
    if (gEntry && isGimbalAxisMeasured(state.lastSnap?.gimbal, gEntry.slot)) {
      return state.lastSnap?.gimbal?.position_rad?.[gEntry.slot] ?? NaN;
    }
    return NaN;
  }

  function highlightSelectedAxisRow() {
    if (!dom.obsJointsList) return;
    const sel = state.activeAxis.name || dom.jointSelect?.value || "";
    for (const li of dom.obsJointsList.children) {
      li.dataset.selected = String(li.dataset.joint === sel);
    }
  }

  function focusBodyAxis(name, expandScope = false) {
    if (!name) return;
    state.activeAxis = { kind: "body", name, signalId: `joint:${name}:pos` };
    highlightSelectedAxisRow();
    scope.notifyActiveSignalChange(state.activeAxis.signalId, expandScope);
  }

  function focusGimbalAxis(spec, expandScope = false) {
    if (!spec) return;
    const role = spec.role || spec.name || "";
    state.activeAxis = { kind: "gimbal", name: spec.name || role, signalId: `gimbal:${role}` };
    highlightSelectedAxisRow();
    scope.notifyActiveSignalChange(state.activeAxis.signalId, expandScope);
  }

  function syncSelectedBodyUi(updateFocus = true) {
    const info = measuredBodyJoint(dom.jointSelect?.value);
    if (!info || !dom.jointSlider) return;
    if (dom.jointDetails) dom.jointDetails.hidden = false;
    const ok = hasValidLimits(info);
    const validPos = isBodyJointValid(info);
    dom.jointSlider.disabled = !isOrdinaryMotionAllowed(state.lastSnap) || !ok;
    applyAxisSliderBounds(dom.jointSlider, dom.jointRange, info, info.position_rad * RAD_TO_DEG, validPos);
    setText(dom.jointValueOut, validPos ? formatDeg(info.position_rad * RAD_TO_DEG) : "—");
    syncSelectedJointHealth(dom, info, state.lastSnap?.body_electrical?.limits);
    if (updateFocus) focusBodyAxis(info.name, false);
  }

  function syncSelectedGimbalUi(updateFocus = false) {
    const entry = selectedGimbalSpec();
    if (!entry || !dom.gimbalSlider) return;
    const { spec, slot } = entry;
    if (dom.gimbalDetails) dom.gimbalDetails.hidden = false;
    const ok = hasValidLimits(spec);
    const flags = deriveGimbalControlFlags({
      permissions: getSnapshotPermissions(state.lastSnap),
      gimbal: state.lastSnap?.gimbal,
      hasAxisLimits: ok,
    });
    const resolvedDeg = resolveGimbalAxisTargetDeg(state.lastSnap?.gimbal, slot);
    dom.gimbalSlider.disabled = flags.moveDisabled;
    applyAxisSliderBounds(dom.gimbalSlider, dom.gimbalRange, spec, resolvedDeg, Number.isFinite(resolvedDeg));
    setText(dom.gimbalValueOut, formatGimbalAxisReadout(state.lastSnap?.gimbal, slot));
    if (updateFocus) focusGimbalAxis(spec, false);
  }

  function syncControlLocks() {
    const perms = getSnapshotPermissions(state.lastSnap);
    const motionOk = isOrdinaryMotionAllowed(state.lastSnap);
    if (state.lastSnap) syncSafetyAndRelease(dom, state, state.lastSnap);
    if (dom.jointSlider && dom.jointSelect?.value) {
      dom.jointSlider.disabled = !motionOk || !hasValidLimits(measuredBodyJoint(dom.jointSelect.value));
    }
    if (!state.lastSnap?.gimbal) return;
    const entry = selectedGimbalSpec();
    const flags = deriveGimbalControlFlags({
      permissions: perms,
      gimbal: state.lastSnap.gimbal,
      hasAxisLimits: hasValidLimits(entry?.spec),
    });
    if (dom.gimbalHomeBtn) dom.gimbalHomeBtn.disabled = flags.homeDisabled;
    if (dom.gimbalCalBtn) dom.gimbalCalBtn.disabled = flags.calibrateDisabled;
    if (dom.gimbalStopBtn) dom.gimbalStopBtn.disabled = flags.stopDisabled;
    if (dom.gimbalSlider) dom.gimbalSlider.disabled = flags.moveDisabled;
  }

  const helpers = {
    bodySender,
    bodyGuard,
    gimbalSender,
    gimbalGuard,
    setCtrlStatus,
    measuredBodyJoint,
    selectedGimbalSpec,
    findGimbalSpecByName,
    measuredPositionForAnyAxis,
    highlightSelectedAxisRow,
    focusBodyAxis,
    focusGimbalAxis,
    syncSelectedBodyUi,
    syncSelectedGimbalUi,
  };

  const clearGuards = () => {
    bodyGuard.clear();
    bodySender.invalidate();
    gimbalGuard.clear();
    gimbalSender.invalidate();
  };

  bindSafetyButtons(dom, state, setCtrlStatus, clearGuards);
  bindBodyJointEvents(dom, state, helpers);
  bindGimbalControlEvents(dom, state, helpers);

  onStateSnapshot((snap) => {
    state.lastSnap = snap;
    if (!isOrdinaryMotionAllowed(snap)) {
      clearGuards();
    } else if (snap?.gimbal?.stale === true) {
      gimbalGuard.clear();
      gimbalSender.invalidate();
    }

    const { gimbalAxes, dedup, jointMap } = projectSnapshotAxes(snap);
    state.gimbalAxes = gimbalAxes;
    state.jointMap = jointMap;

    syncGimbalDropdown(dom, state, snap, syncSelectedGimbalUi);
    syncBodyDropdown(dom, state, dedup.bodyJoints, syncSelectedBodyUi);
    syncLiveSliderReadouts(dom, state, snap, helpers);
    syncObservationPanel(dom, state, snap, dedup, helpers);
    scope.pushSnapshot(snap, dedup.bodyJoints);
    syncControlLocks();
    syncHostHealth(dom, snap.host_health);
    syncPowerHealthPill(dom, snap.body_electrical);
    syncLatencyDiagnostics(dom, snap);
    syncTactileSensors(dom, snap.touch, snap.pressure);
  });
}
