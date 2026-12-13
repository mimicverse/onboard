/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

import { BROWSER_READ_TIMEOUT_MS, canControl, consoleFetch, element } from "../api.js";

export const GIMBAL_AXES = ["Yaw", "Pitch", "Roll"];

export class ControlStore {
  constructor() {
    this.session = undefined;
    this.jointMode = undefined;
    this.gimbalReading = undefined;
    this.headAxis = "Yaw";
    this.busy = false;
    this.opening = false;
    this.loadingJointMode = false;
    this.selectedJoint = undefined;
    this.jointChange = undefined;
    this.sliderRun = undefined;
    this.sliderEpoch = 0;
    this.nextPosition = undefined;
    this.sliderPaused = false;

    const headAxes = element("head-axes");
    this.dom = {
      releaseForm: element("control-release"),
      connect: element("control-connect"),
      send: element("control-send"),
      status: element("control-status"),
      scope: element("control-scope"),
      controlAccess: element("control-scope").closest(".control-access"),
      controlSupport: element("control-support"),
      jogJoint: element("jog-joint"),
      jogPosition: element("jog-position"),
      jogTarget: element("jog-target"),
      gimbalYaw: element("gimbal-yaw"),
      gimbalPitch: element("gimbal-pitch"),
      teachingAcquire: element("teaching-acquire"),
      gimbalAcquire: element("gimbal-acquire"),
      headAxes,
      headButtons: headAxes ? [...headAxes.querySelectorAll("button")] : [],
    };
  }

  inUse() {
    return Boolean(this.session || this.busy || this.opening || this.jointChange || this.sliderRun);
  }

  jointLimit(mode = this.jointMode, joint = this.selectedJoint) {
    return mode?.joint_limits?.find((limit) => limit.joint === joint);
  }

  sessionHeaders(current) {
    return { "X-Control-Scope": current.scope, "X-Control-Session": current.session };
  }

  gimbalRange(current, axis) {
    return current?.gimbal_control?.[`${axis.toLowerCase()}_deg`];
  }

  matchingGimbal(current) {
    return current?.grant &&
      !current.closing &&
      this.gimbalReading &&
      this.gimbalReading.binding === current.binding &&
      String(this.gimbalReading.frame.grant) === current.grant &&
      String(this.gimbalReading.frame.device_generation) === current.gimbalGeneration
      ? this.gimbalReading.frame
      : undefined;
  }

  boundGimbal(current) {
    const frame = this.matchingGimbal(current);
    return current?.gimbalBound && frame?.body_joints && this.gimbalReading.expires > performance.now()
      ? frame
      : undefined;
  }

  gimbalAngle(frame, axis) {
    return axis === "Roll"
      ? frame?.body_joints?.roll_deg
      : frame?.estimate?.[`${axis.toLowerCase()}_deg`];
  }

  canBindGimbal(current) {
    return (
      current?.gimbal_control?.roll_deg &&
      current.gimbalEnabled &&
      this.matchingGimbal(current)?.body_joints_supported === true
    );
  }

  cancelSlider() {
    ++this.sliderEpoch;
    this.nextPosition = undefined;
  }

  clearGrant(current) {
    if (["joint", "gimbal"].includes(current.scope)) this.cancelSlider();
    const grantInput = element("control-grant");
    if (grantInput.value === current.grant) grantInput.value = "";
    current.grant = undefined;
    current.releaseNumber = undefined;
    current.jointEnabled = false;
    current.gimbalEnabled = false;
    current.gimbalBound = false;
    current.gimbalGeneration = undefined;
    current.playbackEnabled = false;
  }
}

export function createSessionController(store, callbacks) {
  const { status, gimbalYaw, gimbalPitch } = store.dom;

  function forgetControl(current) {
    clearTimeout(current.timer);
    store.clearGrant(current);
    store.session = undefined;
    callbacks.redraw();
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
      callbacks.redraw();
      return true;
    }
    return false;
  }

  async function closeControl(current, confirm = false) {
    if (!confirm && current.closing) return;
    if (confirm) {
      current.closing = true;
      clearTimeout(current.timer);
    } else {
      forgetControl(current);
    }
    const signal = AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS);
    let reply = await consoleFetch("/api/control/session", {
      method: "DELETE",
      headers: store.sessionHeaders(current),
      keepalive: !confirm,
      signal,
    });
    if (!confirm) return;
    if (reply.status === 403) {
      // A previously accepted DELETE may have lost its reply.
      reply = await consoleFetch("/api/control/session/settle", { method: "POST", signal });
    }
    if (reply.status !== 204) throw Error("Control session close is unconfirmed.");
    if (current === store.session) forgetControl(current);
  }

  const MAX_CONTROL_PULSE_FAILURES = 3;

  async function pulseControl(current) {
    if (current.writing) await current.writing.catch(() => {});
    if (store.session !== current || current.closing) return;
    if (!canControl()) {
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
    callbacks.redraw();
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
      store.session = value;
      if (!canControl()) {
        await closeControl(value);
        return undefined;
      }
      if (value.gimbal_control) {
        const scope = value.gimbal_control;
        element("gimbal-resource").textContent = scope.resource;
        element("gimbal-settings").open = !scope.roll_deg;
        [gimbalYaw.min, gimbalYaw.max] = scope.yaw_deg;
        [gimbalPitch.min, gimbalPitch.max] = scope.pitch_deg;
        gimbalYaw.value = gimbalPitch.value = "";
        callbacks.updateJogRange();
      }
      status.textContent = "";
      value.timer = setTimeout(() => pulseControl(value), value.heartbeat_ms);
      return value;
    } catch {
      status.textContent = "Could not reach the console service.";
      return undefined;
    } finally {
      store.opening = false;
      callbacks.redraw();
    }
  }

  function stopControl() {
    store.cancelSlider();
    const current = store.session;
    if (current) closeControl(current).catch(() => {});
  }

  return {
    updateGrant,
    closeControl,
    afterPulse,
    openControl,
    stopControl,
  };
}
