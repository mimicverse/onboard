/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

import {
  BROWSER_READ_TIMEOUT_MS,
  STARTUP_READ_RETRY_MS,
  call,
  element,
  isConsoleChanged,
} from "../api.js";
import { services } from "../bus.js";
import { GIMBAL_ACTIONS, createGimbalAndReleaseController } from "./gimbal.js";
import { createJogController } from "./jog.js";
import { ControlStore, GIMBAL_AXES, createSessionController } from "./session.js";

const SCOPE_DESCRIPTIONS = {
  joint: "Single motor",
  gimbal: "Gimbal",
  teaching: "Teaching capture",
  playback: "Playback",
};
const SCOPE_LOAD_ERROR = "Could not read configured control scopes.";

export function initControlPanel() {
  if (!element("control-release")) return;

  const store = new ControlStore();
  const {
    connect,
    send,
    status,
    scope,
    controlAccess,
    controlSupport,
    jogJoint,
    jogPosition,
    gimbalYaw,
    gimbalPitch,
    teachingAcquire,
    gimbalAcquire,
    headAxes,
    headJoints,
    headButtons,
  } = store.dom;

  const hasSkillPanel = () => Boolean(element("skill-panel"));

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
    element("teaching-control").hidden = !controlSession?.teaching;
    teachingAcquire.disabled = store.busy || Boolean(controlSession?.grant);
    const playbackEnable = element("playback-enable");
    playbackEnable.hidden = controlSession?.teaching !== "Playback";
    playbackEnable.disabled =
      store.busy || !controlSession?.grant || controlSession?.playbackEnabled;
    const play = element("recording-playback");
    if (play) play.hidden = !controlSession?.playbackEnabled;
    if (controlSession?.teaching) {
      element("teaching-heading").textContent =
        controlSession.teaching === "Capture" ? "Teaching capture" : "Playback";
    }
    connect.textContent = controlSession ? "Close control session" : "Open control session";
    const jointScope = scope.value === "joint";
    if (jointScope && connect.parentElement !== controlSupport) {
      controlSupport.insertBefore(connect, identity);
    }
    if (!jointScope && connect.parentElement !== controlAccess) {
      controlAccess.append(connect);
    }
    connect.disabled = store.opening || store.busy || Boolean(store.jointChange) || !scope.value;
    scope.disabled = store.busy || store.opening || Boolean(controlSession) || !scope.options.length;
    send.disabled = store.busy || !controlSession;
    element("release-current").hidden =
      !controlSession?.grant && !store.sliderRun && !(jointScope && controlSession);
    element("release-current").disabled = store.busy || Boolean(store.jointChange);
    const jointBlocked =
      store.busy || Boolean(store.jointChange || controlSession?.closing) || !jointScope;
    jogJoint.disabled = jointBlocked || store.opening || !store.jointMode?.joint_limits?.length;
    const gimbalMode = scope.value === "gimbal";
    const bodyMode = gimbalMode && Boolean(controlSession?.gimbal_control?.roll_deg);
    const bodyFrame = store.boundGimbal(controlSession);
    if (headAxes) headAxes.hidden = !(bodyMode || (jointScope && headJoints.length));
    headButtons.forEach((button, axis) => {
      if (bodyMode) {
        button.disabled =
          store.busy || !bodyFrame || !store.gimbalRange(controlSession, GIMBAL_AXES[axis]);
        button.setAttribute("aria-pressed", GIMBAL_AXES[axis] === store.headAxis);
      } else {
        const joint = headJoints[axis];
        button.disabled = jogJoint.disabled || !store.jointLimit(store.jointMode, joint);
        button.setAttribute("aria-pressed", Boolean(joint && jogJoint.value === joint));
      }
    });
    jogPosition.disabled = bodyMode
      ? store.busy ||
        Boolean(controlSession?.closing) ||
        !Number.isFinite(store.gimbalAngle(bodyFrame, store.headAxis)) ||
        !store.gimbalRange(controlSession, store.headAxis)
      : jointBlocked || !store.jointLimit();
    element("joint-control").hidden = !jointScope && !bodyMode;
    element("jog-joint-selection").hidden = bodyMode;
    element("control-title").textContent = jointScope ? "Single motor control" : "Device control";
    element("jog-target-label").textContent = bodyMode
      ? `${store.headAxis} target (°)`
      : "Target (rad)";
    element("gimbal-control").hidden = !controlSession?.gimbal_control;
    if (element("robot-canvas")) window.dispatchEvent(new Event("onboard-motor-selection"));
    const gimbalEnabled = controlSession?.gimbalEnabled === true;
    const canBind = store.canBindGimbal(controlSession);
    gimbalAcquire.textContent = gimbalEnabled && bodyMode ? "Enable head axes" : "Acquire gimbal";
    gimbalAcquire.hidden = Boolean(bodyMode && bodyFrame);
    gimbalAcquire.disabled = store.busy || Boolean(store.sliderRun) || (gimbalEnabled && !canBind);
    gimbalYaw.disabled = gimbalPitch.disabled =
      store.busy || !gimbalEnabled || Boolean(store.sliderRun);
    for (const action of GIMBAL_ACTIONS) {
      element(`gimbal-${action}`).disabled =
        store.busy || !gimbalEnabled || Boolean(store.sliderRun);
    }
  }

  let jogCtrl;
  let gimbalCtrl;

  const sessionCtrl = createSessionController(store, {
    redraw: redrawControl,
    updateJogRange: () => jogCtrl.updateJogRange(),
  });

  jogCtrl = createJogController(store, sessionCtrl, {
    redraw: redrawControl,
    releaseCurrent: (current) => gimbalCtrl.releaseCurrent(current),
  });

  gimbalCtrl = createGimbalAndReleaseController(store, sessionCtrl, jogCtrl, {
    redraw: redrawControl,
  });

  services.controlInUse = () => store.inUse();
  services.getControlSession = () => store.session;
  services.getJointMode = () => store.jointMode;

  connect.addEventListener("click", async () => {
    try {
      if (store.session) {
        await sessionCtrl.closeControl(store.session);
        jogCtrl.updateJogRange();
      } else {
        const current = await sessionCtrl.openControl(scope.value);
        if (current?.scope === "joint") jogCtrl.showJointMode(current);
      }
    } catch {
      status.textContent = "Control session close is unconfirmed. Check the original operation.";
    }
  });

  scope.addEventListener("change", () => {
    if (scope.value !== "joint") store.jointMode = undefined;
    jogCtrl.updateJogRange();
    redrawControl();
    if (scope.value === "joint") void jogCtrl.loadJointMode();
  });

  window.addEventListener("blur", sessionCtrl.stopControl);
  window.addEventListener("pagehide", sessionCtrl.stopControl);
  element("control").addEventListener("pointercancel", sessionCtrl.stopControl);
  document.addEventListener("visibilitychange", () => {
    if (document.hidden) sessionCtrl.stopControl();
  });

  async function loadControlScopes() {
    let retryLoad = true;
    try {
      const { status: code, value } = await call("/api/control/scopes", {
        signal: AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS),
      });
      retryLoad = code === 408 || code === 429 || code >= 500;
      if (code !== 200 || !Array.isArray(value)) throw Error(SCOPE_LOAD_ERROR);
      const selected = scope.value;
      scope.replaceChildren(...value.map((name) => new Option(SCOPE_DESCRIPTIONS[name], name)));
      if (value.includes(selected)) scope.value = selected;
      else if (value.includes("joint")) scope.value = "joint";
      scope.closest("label").hidden = value.length === 1 && scope.value === "joint";
      const recordingTeaching = element("recording-teaching");
      if (recordingTeaching) recordingTeaching.hidden = !value.includes("teaching");
      if (status.textContent === SCOPE_LOAD_ERROR) status.textContent = "";
      element("control").hidden = value.length === 0;
      redrawControl();
      if (scope.value === "joint") void jogCtrl.loadJointMode();
    } catch {
      status.textContent = SCOPE_LOAD_ERROR;
      if (!isConsoleChanged() && retryLoad) setTimeout(loadControlScopes, STARTUP_READ_RETRY_MS);
    }
  }

  void loadControlScopes();
}
