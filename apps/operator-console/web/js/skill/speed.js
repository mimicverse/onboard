/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

import {
  BROWSER_READ_TIMEOUT_MS,
  decimalId,
  formatMeasurement,
  isConsoleChanged,
} from "../api.js";
import { VOICE_STOP_NOT_SENT, executionEnded, pendingStart } from "./state.js";

const SPEED_KEYS = {
  ArrowUp: ["forward_m_per_s", 0.1],
  ArrowDown: ["forward_m_per_s", -0.1],
  ArrowLeft: ["yaw_rad_per_s", 0.1],
  ArrowRight: ["yaw_rad_per_s", -0.1],
};

export function createSpeedController(store, callbacks) {
  const { speed, zeroSpeed, adoptedSpeed, speedStatus, speedAxes, select, start } = store.dom;

  let speedScope;
  let queuedZero;
  let queuedSpeed;
  let preparingSpeed;
  let sendingSpeed = false;
  let focusSpeedFor;

  function activeSpeedScope() {
    const { support, original, lease, task } = store;
    const limits = support?.walk_control;
    const adoption = support?.last_adoption;
    const adopted = adoption?.commanded_velocity;
    if (
      isConsoleChanged() ||
      !lease ||
      !original?.manual ||
      !original.original ||
      original.pending ||
      original.action !== "submit" ||
      (original.manualStart?.pending && !original.manualStart.velocity) ||
      task?.state !== "Active" ||
      store.isTaskStateUnconfirmed() ||
      !support?.mode ||
      !decimalId(support.grant) ||
      store.controlMode(original.skill) !== support.mode ||
      !store.supports(original.skill, "set_velocity") ||
      !decimalId(support.device_generation) ||
      !["Walking", "Supporting"].includes(support.phase) ||
      !decimalId(adoption?.number) ||
      !decimalId(adoption.transaction?.request) ||
      adoption.transaction.generation !== support.device_generation ||
      !speedAxes.every(({ field }) => {
        const range = limits?.[field];
        return (
          Array.isArray(range) &&
          range.length === 2 &&
          range.every(Number.isFinite) &&
          range[0] <= 0 &&
          range[1] >= 0 &&
          Number.isFinite(adopted?.[field])
        );
      })
    ) {
      return undefined;
    }
    if (
      speedScope?.lease === lease &&
      speedScope.original === original.original &&
      speedScope.mode === support.mode &&
      speedScope.grant === support.grant &&
      speedScope.generation === support.device_generation
    ) {
      return speedScope;
    }
    return {
      lease,
      original: original.original,
      mode: support.mode,
      grant: support.grant,
      generation: support.device_generation,
      target: { ...adopted },
    };
  }

  const canAdjustSpeed = () =>
    !store.busy &&
    !store.withdrawing &&
    !store.preparing &&
    !store.completing &&
    !document.hidden &&
    (sendingSpeed || !store.original?.manualStart?.pending);

  const clampSpeed = (field, value) => {
    const [minimum, maximum] = store.support.walk_control[field];
    return (
      Math.max(
        Math.ceil(minimum * 1000),
        Math.min(Math.floor(maximum * 1000), Math.round(value * 1000)),
      ) / 1000
    );
  };

  const displayedSpeed = (scope) =>
    [queuedSpeed, queuedZero, preparingSpeed].find((intent) => intent?.scope === scope)?.target ??
    scope.target;

  function render() {
    const scope = activeSpeedScope();
    if (scope !== speedScope) {
      speedScope = scope;
      queuedZero = queuedSpeed = undefined;
      speedStatus.textContent = "";
    }
    const enabled = Boolean(scope) && !store.switching && canAdjustSpeed();
    speed.hidden = !scope || select.value !== store.original.skill;
    zeroSpeed.disabled = !enabled;

    if (!scope) return;
    const target = displayedSpeed(scope);
    for (const { field, input, output } of speedAxes) {
      const [minimum, maximum] = store.support.walk_control[field];
      input.min = minimum;
      input.max = maximum;
      input.value = target[field];
      input.disabled = !enabled || minimum === maximum;
      output.value = formatMeasurement(input.valueAsNumber);
    }
    const { forward_m_per_s, lateral_m_per_s, yaw_rad_per_s } =
      store.support.last_adoption.commanded_velocity;
    adoptedSpeed.textContent = [
      "Adopted",
      `Forward ${formatMeasurement(forward_m_per_s, " m/s")}`,
      `Lateral ${formatMeasurement(lateral_m_per_s, " m/s")}`,
      `Turn ${formatMeasurement(yaw_rad_per_s, " rad/s")}`,
    ].join(" · ");
    if (enabled && focusSpeedFor?.skill === store.original.skill && focusSpeedFor.lease === scope.lease) {
      focusSpeedFor = undefined;
      if (document.hasFocus() && [start, document.body].includes(document.activeElement)) {
        speed.focus();
      }
    }
  }

  function settleStage(saved, execution, state) {
    const stage = saved.manualStart;
    callbacks.retain({ ...saved, manualStart: { ...stage, pending: false, execution, state } });
    if (!stage.zero || !executionEnded(state)) return;
    if (state !== "Finished") queuedSpeed = undefined;
    speedStatus.textContent =
      state === "Finished"
        ? ""
        : "The zero-speed update was not adopted. Check the original request.";
  }

  async function waitForManualStart() {
    const saved = store.original;
    const stage = saved.manualStart;
    if (!stage?.execution || stage.state) return true;
    const owned = store.lease;
    const waiting = () =>
      store.original === saved &&
      saved.action === "submit" &&
      owned &&
      store.lease === owned &&
      (stage.zero || queuedZero || queuedSpeed) &&
      canAdjustSpeed();
    if (stage.zero && waiting()) speedStatus.textContent = "Waiting for zero speed to be adopted…";
    const until = performance.now() + BROWSER_READ_TIMEOUT_MS;
    while (waiting() && performance.now() < until) {
      const result = await store
        .motionRequest("start/original", Uint8Array.from(stage.original))
        .catch(() => undefined);
      if (!waiting()) return false;
      if (
        result?.status === 200 &&
        result.value.execution_id === stage.execution &&
        executionEnded(result.value.state)
      ) {
        settleStage(saved, stage.execution, result.value.state);
        return true;
      }
      await new Promise((resolve) => setTimeout(resolve, 100));
    }
    if (waiting()) {
      speedStatus.textContent = stage.zero
        ? "Zero speed is unconfirmed. Check the original request in Run details."
        : "Waiting for the previous speed request. Check the original request in Run details.";
    }
    return false;
  }

  async function sendSpeed() {
    if (sendingSpeed || pendingStart(store.original) || !(queuedZero || queuedSpeed)) return;
    sendingSpeed = true;
    callbacks.updateUI();
    try {
      // Coalesce speed changes, keeping an explicit zero ahead of newer speed changes.
      while (queuedZero || queuedSpeed) {
        await store.taskRefreshRequest?.catch(() => {});
        if (!(queuedZero || queuedSpeed) || pendingStart(store.original)) break;
        if (!(await waitForManualStart()) || !(queuedZero || queuedSpeed)) break;
        const intent = queuedZero ?? queuedSpeed;
        const { scope, target, zero } = intent;
        if (zero) queuedZero = undefined;
        else queuedSpeed = undefined;
        const saved = store.original;
        const current = () =>
          store.original === saved &&
          scope === activeSpeedScope() &&
          canAdjustSpeed() &&
          document.hasFocus();
        if (!current()) continue;
        preparingSpeed = intent;
        const values = Object.fromEntries(
          speedAxes.map(({ field, targetField }) => [
            targetField,
            Math.round(clampSpeed(field, target[field]) * 1000),
          ]),
        );
        const result = await store
          .motionRequest(
            "start/prepare",
            JSON.stringify({
              mode: scope.mode,
              grant: scope.grant,
              device_generation: scope.generation,
              target: values,
            }),
            "application/json",
            undefined,
            intent.voiceTurn,
          )
          .catch(() => undefined);
        const retained = preparingSpeed === intent;
        preparingSpeed = undefined;
        if (!retained || !current() || (!zero && queuedZero)) continue;
        if (
          result?.status !== 200 ||
          !Array.isArray(result.value?.original) ||
          !Array.isArray(result.value?.request)
        ) {
          const detail = result?.value?.detail || "Speed update could not be prepared.";
          speedStatus.textContent = detail;
          if (zero && intent.voiceTurn) callbacks.display(VOICE_STOP_NOT_SENT, detail);
          if (zero) queuedSpeed = undefined;
          continue;
        }
        const previousTarget = scope.target;
        scope.target = Object.fromEntries(
          speedAxes.map(({ field, targetField }) => [field, values[targetField] / 1000]),
        );
        const stage = {
          ...result.value,
          skill: saved.skill,
          velocity: true,
          zero: Boolean(zero),
          voiceTurn: intent.voiceTurn,
          pending: true,
        };
        callbacks.retain({ ...saved, manualStart: stage });
        if ((await callbacks.sendStage(undefined, true)) === "NotDispatched") {
          scope.target = previousTarget;
        }
        if (pendingStart(store.original)) break;
        const sameZero = zero && store.original?.manualStart?.original === stage.original;
        if (sameZero && !(await waitForManualStart())) break;
      }
    } finally {
      sendingSpeed = false;
      callbacks.updateUI();
    }
  }

  function enqueueSpeed(scope, target, zero, voiceTurn) {
    if (store.message === VOICE_STOP_NOT_SENT) {
      store.message = "";
      callbacks.showRunDetail("");
    }
    if (zero) {
      queuedZero = { scope, target, zero: true, voiceTurn };
      queuedSpeed = undefined;
    } else {
      queuedSpeed = { scope, target, voiceTurn };
    }
    speedStatus.textContent = "";
    render();
    return sendSpeed();
  }

  function adjustSpeed(field, value, relative = false) {
    const scope = activeSpeedScope();
    if (store.switching || !scope || scope !== speedScope || !canAdjustSpeed() || !document.hasFocus()) {
      return;
    }
    const target = { ...displayedSpeed(scope) };
    if (field) {
      const next = relative ? Number((target[field] + value).toFixed(6)) : value;
      if (!Number.isFinite(next)) return;
      const limited = clampSpeed(field, next);
      if (limited === target[field] && !speedStatus.textContent) return;
      target[field] = limited;
    } else {
      for (const axis of speedAxes) target[axis.field] = 0;
    }
    void enqueueSpeed(scope, target, !field);
  }

  function discardSpeedInput(discardZero = false) {
    queuedSpeed = undefined;
    if (discardZero) queuedZero = undefined;
    if (discardZero || !preparingSpeed?.zero) preparingSpeed = undefined;
    render();
  }

  for (const { field, input } of speedAxes) {
    input.addEventListener("input", () => adjustSpeed(field, input.valueAsNumber));
  }
  zeroSpeed.addEventListener("click", () => {
    if (!speed.hidden) speed.focus();
    adjustSpeed();
  });
  speed.addEventListener("keydown", (event) => {
    if (!canAdjustSpeed() || event.altKey || event.ctrlKey || event.metaKey || event.isComposing) {
      return;
    }
    const panelFocused = event.target === speed;
    const key = panelFocused ? SPEED_KEYS[event.key] : undefined;
    const stopRequested =
      event.key.toLowerCase() === "x" &&
      (panelFocused || speedAxes.some(({ input }) => input === event.target));
    if (!key && !stopRequested) return;
    event.preventDefault();
    if (key) adjustSpeed(key[0], key[1], true);
    else if (!event.repeat) adjustSpeed();
  });
  speed.addEventListener("focusout", (event) => {
    // Moving within the page abandons speed input while preserving an explicit Stop.
    if (!speed.contains(event.relatedTarget)) discardSpeedInput();
  });
  window.addEventListener("blur", () => {
    focusSpeedFor = undefined;
    discardSpeedInput(true);
  });

  return {
    activeSpeedScope,
    canAdjustSpeed,
    clampSpeed,
    render,
    enqueueSpeed,
    sendSpeed,
    settleStage,
    discardSpeedInput,
    isSending: () => sendingSpeed,
    setFocusTarget: (target) => {
      focusSpeedFor = target;
    },
    setSpeedStatus: (text) => {
      speedStatus.textContent = text;
    },
  };
}
