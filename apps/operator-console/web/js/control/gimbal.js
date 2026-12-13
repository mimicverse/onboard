/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

import {
  BROWSER_READ_TIMEOUT_MS,
  call,
  canControl,
  consoleFetch,
  element,
  nextOperation,
} from "../api.js";

export const GIMBAL_ACTIONS = ["calibrate", "home", "relative", "stop"];

const OPERATION_ROUTES = {
  acquire: { scope: "joint", path: "jog/acquire" },
  position: { scope: "joint", path: "jog/position" },
  "gimbal/acquire": { scope: "gimbal", path: "gimbal/acquire" },
  "gimbal/home": { scope: "gimbal", path: "gimbal/home" },
  "teaching/acquire": { scope: "teaching", path: "teaching/acquire" },
  "playback/acquire": { scope: "playback", path: "playback/acquire" },
  "playback/submit": { scope: "playback", path: "playback/submit" },
};

export function createGimbalAndReleaseController(store, sessionCtrl, jogCtrl, callbacks) {
  const {
    releaseForm,
    send,
    status,
    scope,
    gimbalYaw,
    gimbalPitch,
    teachingAcquire,
    gimbalAcquire,
  } = store.dom;

  async function withJog(action) {
    const current = store.session;
    if (!current || store.busy || !canControl()) return;
    store.busy = true;
    callbacks.redraw();
    try {
      await action(current);
    } catch {
      status.textContent = "Control operation outcome unknown. Look up the original number.";
    } finally {
      store.busy = false;
      callbacks.redraw();
    }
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
    const requestedScope = current?.scope ?? scope.value;
    const matchesQuery = () => scope.value === requestedScope && number.value === requestedNumber;

    if (releasing && !current) return false;
    if (releasing && !requestedGrant) {
      status.textContent = "Enter the grant ID to release.";
      return false;
    }
    const path = `/api/control/releases/${requestedNumber}`;
    store.busy = true;
    query.disabled = number.disabled = grant.disabled = true;
    callbacks.redraw();
    outcome.hidden = true;
    status.textContent = releasing
      ? "Requesting grant release…"
      : "Looking up the original release…";
    let pending;
    try {
      const stillActive = await sessionCtrl.afterPulse(current);
      if (releasing && !stillActive) return false;
      pending = releasing
        ? consoleFetch(`${path}/${requestedGrant}`, {
            method: "POST",
            headers: store.sessionHeaders(current),
            signal: AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS),
          })
        : consoleFetch(path, {
            headers:
              stillActive && current
                ? store.sessionHeaders(current)
                : { "X-Control-Scope": requestedScope },
            signal: AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS),
          });
      if (releasing) current.writing = pending;
      const reply = await pending;
      const bodyText = await reply.text();
      if (!releasing && !matchesQuery()) return false;
      if (reply.ok) {
        const closed = JSON.parse(bodyText).Closed;
        let disposition = "Robot Control response";
        if (closed) {
          disposition =
            closed.handed_back === true ? "Handback confirmed" : "Handback unconfirmed";
        }
        outcome.textContent = bodyText;
        outcome.hidden = false;
        status.textContent = `${disposition} · release ${requestedNumber}`;
        if (releasing && closed && activeGrant === requestedGrant && store.session === current) {
          if (current?.teaching === "Capture" && closed.handed_back === true) {
            const recordingRelease = element("recording-release-number");
            if (recordingRelease) {
              recordingRelease.value = requestedNumber;
              recordingRelease.dispatchEvent(new Event("input"));
            }
          }
          if (current.scope === "joint" && closed.handed_back === true) {
            store.clearGrant(current);
          } else {
            await sessionCtrl.closeControl(current);
          }
          return closed.handed_back === true;
        }
        sessionCtrl.updateGrant(current, activeGrant, reply.headers);
      } else {
        status.textContent = JSON.parse(bodyText).detail;
      }
    } catch {
      if (releasing || matchesQuery()) {
        status.textContent = releasing
          ? "Release outcome unknown. Look up the original release number."
          : "Could not reach the console service.";
      }
    } finally {
      if (releasing && pending && current.writing === pending) current.writing = undefined;
      store.busy = false;
      query.disabled = number.disabled = grant.disabled = false;
      callbacks.redraw();
    }
    return false;
  }

  async function releaseCurrent(current) {
    current.releaseNumber ??= nextOperation();
    element("control-number").value = current.releaseNumber;
    element("control-grant").value = current.grant;
    const settled = await readRelease(true);
    if (!settled && current === store.session && current.scope === "joint") {
      await sessionCtrl.closeControl(current);
    }
    return settled;
  }

  gimbalAcquire.addEventListener("click", () =>
    withJog(async (current) => {
      if (!current.grant) {
        const acquire = await jogCtrl.jog("acquire", undefined, current, "gimbal");
        if (!acquire.Granted || store.session !== current || !canControl()) return;
        current.grant = String(acquire.Granted.grant);
        current.gimbalGeneration = String(acquire.Granted.device_generation);
        element("control-grant").value = current.grant;
        current.gimbalEnabled = true;
      }
      const canBind = () => store.session === current && store.canBindGimbal(current);
      if (canBind()) {
        current.gimbalBound = false;
        const bound = await jogCtrl.jog("bind-body", undefined, current, "gimbal", canBind);
        if (canBind()) current.gimbalBound = bound.GimbalSubmitted?.adoption === "Adopted";
      }
    }),
  );

  for (const action of GIMBAL_ACTIONS) {
    element(`gimbal-${action}`).addEventListener("click", () =>
      withJog(async (current) => {
        if (!current.gimbalEnabled) return;
        store.cancelSlider();
        current.gimbalBound = false;
        let value;
        if (action === "relative") {
          if (!gimbalYaw.reportValidity() || !gimbalPitch.reportValidity()) return;
          value = { yaw_deg: gimbalYaw.valueAsNumber, pitch_deg: gimbalPitch.valueAsNumber };
        }
        await jogCtrl.jog(action, value, current, "gimbal");
      }),
    );
  }

  teachingAcquire.addEventListener("click", () =>
    withJog(async (current) => {
      if (!current.teaching) return;
      const acquire = await jogCtrl.jog("acquire", undefined, current, current.scope);
      if (!acquire.Granted || store.session !== current || !canControl()) return;
      current.grant = String(acquire.Granted.grant);
      element("control-grant").value = current.grant;
    }),
  );

  element("playback-enable").addEventListener("click", () =>
    withJog(async (current) => {
      const grant = current.grant;
      const held = await jogCtrl.jog("hold", undefined, current, "playback");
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
      const stillActive = await sessionCtrl.afterPulse(current);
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
      sessionCtrl.updateGrant(current, grant, response.headers);
      jogCtrl.showJogOutcome(response, number);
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
    callbacks.redraw();
    try {
      await store.sliderRun;
      if (current !== store.session) return;
      const settled = !current.grant || (await releaseCurrent(current));
      if (settled && current === store.session && current.scope === "joint") {
        await sessionCtrl.closeControl(current, true);
      }
    } catch {
      if (current === store.session && current.closing) {
        status.textContent =
          "Control session close is unconfirmed. Select Release control to check again.";
      }
    } finally {
      store.jointChange = undefined;
      jogCtrl.updateJogRange();
      callbacks.redraw();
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
    callbacks.redraw();
    try {
      store.cancelSlider();
      await store.sliderRun;
      await readRelease(true);
    } finally {
      store.jointChange = undefined;
      callbacks.redraw();
    }
  });

  return { releaseCurrent };
}
