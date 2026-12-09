/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

import {
  BROWSER_READ_TIMEOUT_MS,
  STARTUP_READ_RETRY_MS,
  call,
  canControl,
  element,
  formatMeasurement,
  isConsoleChanged,
  nextOperation,
} from "../api.js";
import { services } from "../bus.js";
import { gimbalPitchReference } from "../observations.js";
import { GIMBAL_AXES } from "./session.js";

export function createJogController(store, sessionCtrl, callbacks) {
  const { scope, status, jogJoint, jogPosition, jogTarget, headButtons, headJoints } = store.dom;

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
      !(await sessionCtrl.afterPulse(current)) ||
      !canControl() ||
      current.grant !== grant ||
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

  function readGimbalPosition() {
    const frame = store.boundGimbal(store.session);
    const measuredFrame = store.headAxis === "Roll" ? frame : store.matchingGimbal(store.session);
    const axis = store.headAxis.toLowerCase();
    const angle = store.gimbalAngle(measuredFrame, store.headAxis);
    const target = frame?.body_joints[`${axis}_target_deg`];
    const measured = Number.isFinite(angle);
    const reference =
      store.headAxis === "Pitch" ? gimbalPitchReference(measuredFrame?.estimate) : undefined;
    element("jog-measured").textContent = measured
      ? `${formatMeasurement(angle, "°")}${reference ? ` (${reference})` : ""}`
      : "—";
    if (!frame || !measured) delete jogPosition.dataset.measuredStart;
    if (!frame || (!store.sliderRun && !jogPosition.matches(":active"))) {
      jogTarget.textContent = formatMeasurement(target);
      if (frame && measured) {
        jogPosition.value = angle;
        jogPosition.dataset.measuredStart = "true";
      }
    }
  }

  function updateJogRange() {
    const range = store.gimbalRange(store.session, store.headAxis);
    if (store.session?.gimbal_control?.roll_deg && range) {
      [jogPosition.min, jogPosition.max] = range;
      element("jog-range").textContent =
        `${formatMeasurement(range[0])} … ${formatMeasurement(range[1], "°")}`;
      element("jog-measured").textContent = jogTarget.textContent = "—";
      delete jogPosition.dataset.measuredStart;
      readGimbalPosition();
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
    jogJoint.replaceChildren(...(joint_limits ?? []).map(({ joint }) => new Option(joint, joint)));
    if (store.jointLimit()) jogJoint.value = store.selectedJoint;
    store.selectedJoint = jogJoint.value;
    if (!store.selectedJoint) jogJoint.replaceChildren(new Option("No motors available", ""));
    if (!keepTarget) updateJogRange();
    callbacks.redraw();
  }

  async function loadJointMode() {
    if (scope.value !== "joint" || store.jointMode || store.loadingJointMode || isConsoleChanged()) {
      return;
    }
    store.loadingJointMode = true;
    if (jogJoint.value) jogJoint.replaceChildren(new Option("Loading motors…", ""));
    let retryLoad = true;
    try {
      const { status: code, value } = await call("/api/control/jog/mode", {
        signal: AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS),
      });
      if (scope.value !== "joint" || store.session) return;
      retryLoad = code === 408 || code === 429 || code >= 500;
      if (code !== 200 || !Array.isArray(value.joint_limits)) throw Error("Motor list unavailable");
      showJointMode(value);
    } catch {
      if (scope.value !== "joint" || store.session) return;
      jogJoint.replaceChildren(new Option("Motor list unavailable", ""));
      if (!isConsoleChanged() && retryLoad) setTimeout(loadJointMode, STARTUP_READ_RETRY_MS);
    } finally {
      store.loadingJointMode = false;
    }
  }

  async function selectJoint(joint) {
    jogJoint.value = store.selectedJoint;
    if (store.jointChange || joint === store.selectedJoint || !store.jointLimit(store.jointMode, joint)) {
      return;
    }
    const current = store.session;
    if (!current) {
      jogJoint.value = store.selectedJoint = joint;
      updateJogRange();
      callbacks.redraw();
      return;
    }
    store.cancelSlider();
    store.jointChange = joint;
    callbacks.redraw();
    try {
      await store.sliderRun;
      if (current !== store.session) return;
      if (current.grant && !(await callbacks.releaseCurrent(current))) return;
      jogJoint.value = store.selectedJoint = joint;
      updateJogRange();
    } catch {
      status.textContent = "Control session close is unconfirmed. Check the original operation.";
    } finally {
      store.jointChange = undefined;
      callbacks.redraw();
    }
  }

  async function moveSlider() {
    let current;
    try {
      while (store.nextPosition) {
        const intent = store.nextPosition;
        store.nextPosition = undefined;
        const { joint, gimbal, epoch } = intent;
        current = intent.current ?? store.session;
        if (!current) {
          const displayedMode = store.jointMode;
          const shown = store.jointLimit(displayedMode, joint);
          current = await sessionCtrl.openControl("joint");
          if (!current) {
            store.cancelSlider();
            return;
          }
          const confirmed = store.jointLimit(current, joint);
          const sameAxis =
            shown &&
            confirmed &&
            displayedMode.binding === current.binding &&
            displayedMode.mode === current.mode &&
            displayedMode.model_sha256 === current.model_sha256 &&
            shown.min_rad === confirmed.min_rad &&
            shown.max_rad === confirmed.max_rad;
          const stillIntended = epoch === store.sliderEpoch && canControl();
          if (scope.value === "joint") showJointMode(current, sameAxis && stillIntended);
          if (!sameAxis || !stillIntended) {
            store.cancelSlider();
            if (store.session === current) await sessionCtrl.closeControl(current);
            if (!sameAxis && scope.value === "joint") {
              status.textContent = "Motor range changed. Check the range and adjust again.";
            }
            return;
          }
        }
        const intended = () =>
          store.session === current &&
          store.sliderEpoch === epoch &&
          (gimbal
            ? store.headAxis === joint && Boolean(store.boundGimbal(current))
            : store.selectedJoint === joint);
        if (!intended() || !canControl()) return;
        const takeAngle = () => {
          const latest = store.nextPosition ?? intent;
          store.nextPosition = undefined;
          return latest.angle;
        };
        if (gimbal) {
          const moved = await jog(
            "body-joint",
            () => ({ [joint]: takeAngle() }),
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
          const axis = held.Submitted?.axes[0];
          current.jointEnabled =
            axis?.joint === joint && ["Adopted", "AlreadySatisfied"].includes(axis?.adoption);
          if (!current.jointEnabled) {
            store.sliderPaused = true;
            store.cancelSlider();
            return;
          }
        }
        const moved = await jog("position", takeAngle, current, "jog", intended);
        const axis = moved.Submitted?.axes[0];
        if (axis?.joint !== joint || !["Adopted", "AlreadySatisfied"].includes(axis.adoption)) {
          if (axis && intended()) {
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
      status.textContent = "Control operation outcome unknown. Look up the original number.";
      if (current && store.session === current) {
        await sessionCtrl.closeControl(current).catch(() => {});
      }
    }
  }

  services.showGimbalMeasurements = (binding, frame, expires) => {
    const previousBody = store.session?.gimbalBound && store.matchingGimbal(store.session)?.body_joints;
    const expired = previousBody && store.gimbalReading.expires <= performance.now();
    store.gimbalReading = frame && { binding, frame, expires };
    if (!store.session?.gimbal_control?.roll_deg) return;
    const bound = store.boundGimbal(store.session);
    if (expired || (!bound && (previousBody || store.sliderRun))) {
      store.cancelSlider();
      store.sliderPaused = true;
    }
    readGimbalPosition();
    callbacks.redraw();
  };

  jogJoint.addEventListener("change", () => void selectJoint(jogJoint.value));

  headButtons.forEach((button, axis) =>
    button.addEventListener("click", () => {
      if (store.session?.scope === "gimbal") {
        if (store.headAxis === GIMBAL_AXES[axis]) return;
        store.cancelSlider();
        store.headAxis = GIMBAL_AXES[axis];
        updateJogRange();
        callbacks.redraw();
      } else {
        void selectJoint(headJoints[axis]);
      }
    }),
  );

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
    const current = store.session;
    const gimbal = current?.scope === "gimbal";
    const joint = gimbal ? store.headAxis : store.selectedJoint;
    const value = jogPosition.valueAsNumber;
    if (
      !joint ||
      store.sliderPaused ||
      jogPosition.disabled ||
      !canControl() ||
      !Number.isFinite(value) ||
      (gimbal && !store.boundGimbal(current))
    ) {
      return;
    }
    const limit = gimbal ? undefined : store.jointLimit(store.jointMode, joint);
    const range = gimbal ? store.gimbalRange(current, joint) : limit && [limit.min_rad, limit.max_rad];
    if (!range) return;
    const [min, max] = range;
    // The native range widget can round its value beyond an exact provider endpoint.
    const angle = Math.min(max, Math.max(min, value));
    jogTarget.textContent = formatMeasurement(angle);
    store.nextPosition = { current, joint, angle, gimbal, epoch: store.sliderEpoch };
    store.sliderRun ??= moveSlider().finally(() => {
      store.sliderRun = undefined;
      if (store.session?.scope === "gimbal") readGimbalPosition();
      callbacks.redraw();
    });
    callbacks.redraw();
  });

  return {
    jog,
    showJogOutcome,
    updateJogRange,
    showJointMode,
    loadJointMode,
  };
}
