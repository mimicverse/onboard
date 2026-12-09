/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

import { BROWSER_READ_TIMEOUT_MS, decimalId, isConsoleChanged } from "../api.js";
import { services } from "../bus.js";
import { checkRuntime, readHandback } from "../runtime.js";
import {
  SKILL_STORAGE,
  closedCancellation,
  isAcceptedCancellation,
  originalCancelExecution,
  pendingVoiceCancellation,
  runEnded,
} from "./state.js";

export function createVoiceBridge(store, callbacks) {
  const { cancel, sendCommand, retry, speedAxes } = store.dom;

  const recoverVoicePrepare = (currentSaved) =>
    store.post(
      "/api/motion/prepare",
      JSON.stringify({ turn: currentSaved.turn, recovery_only: true }),
      "application/json",
      AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS),
    );

  async function readVoiceCancellation(task, currentSaved) {
    if (!currentSaved.manual || !task.executions?.length) return false;
    const result = await readHandback(task.task_id).catch(() => undefined);
    if (
      store.original !== currentSaved ||
      !store.isLinkedRun(task) ||
      result?.status !== 200 ||
      result.value.task_id !== task.task_id ||
      result.value.revision !== task.revision
    ) {
      return false;
    }
    const owner = originalCancelExecution(task, result.value.executions);
    const cancelReceipt = owner?.cancel;
    if (
      !decimalId(owner?.transfer?.grant ?? owner?.grant) ||
      !decimalId(owner?.transfer?.device_generation ?? owner?.device_generation) ||
      (!isAcceptedCancellation(cancelReceipt) && !closedCancellation(cancelReceipt)) ||
      !store.matchesManualHandback(task, result.value, owner)
    ) {
      return false;
    }
    callbacks.rememberWithdrawal("cancel", currentSaved.cancelTurn);
    callbacks.setSkillTask({ ...task, cancel: cancelReceipt }, "submission");
    if (runEnded(task.state)) await callbacks.showMotionHandback(store.task);
    else callbacks.showUncertain(store.original);
    return true;
  }

  function retainVoiceCancellationTurn(turn) {
    // Record the turn without invalidating an in-flight command for this same run.
    sessionStorage.setItem(SKILL_STORAGE, JSON.stringify({ ...store.original, cancelTurn: turn }));
    store.original.cancelTurn = turn;
  }

  async function sendVoiceCancellation(turn) {
    const id = store.original.original;
    const retrying = store.original.cancelTurn === turn;
    if (!retrying) retainVoiceCancellationTurn(turn);
    const current = () =>
      !isConsoleChanged() && store.original?.original === id && store.original.cancelTurn === turn;
    callbacks.updateUI();
    const result = await store
      .postOriginalId("/api/motion/cancel", id, { "X-Voice-Turn": turn })
      .catch(() => undefined);
    if (!current()) return;
    const authority = result?.headers.get("X-Voice-Cancel");
    if (authority === "accepted") {
      callbacks.rememberWithdrawal("cancel", turn);
      await callbacks.sendOriginal(undefined, result);
      return;
    }
    if (authority === "rejected" && !retrying) {
      retainVoiceCancellationTurn(undefined);
      callbacks.display("Voice cancellation was rejected.", result.value?.detail);
      return;
    }
    // A lost reply may have passed authorization. Read the same original before any explicit retry.
    const currentSaved = store.original;
    await callbacks.findOriginal();
    if (store.original === currentSaved && current() && authority === "rejected") {
      retry.hidden = true;
      callbacks.display(
        "The original voice cancellation is unconfirmed. Use Cancel skill if needed.",
        result.value?.detail,
      );
    }
  }

  function runVoiceSkill(turn, current, cancelVoice) {
    const available = () => current() && !isConsoleChanged() && !services.controlInUse();
    if (sendCommand.disabled || !available()) return undefined;
    return callbacks.startMotion(async () => {
      if (!available()) return;
      store.cancelVoiceRelay = cancelVoice;
      callbacks.retain({
        turn,
        action: "prepare",
        pending: true,
        ...(store.previousWorldRun() ? { checkPreviousWorld: true } : {}),
      });
      store.task = undefined;
      callbacks.updateUI();
      const intended = store.original;
      const result = await store
        .post(
          "/api/motion/prepare",
          JSON.stringify({ turn }),
          "application/json",
          AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS),
        )
        .catch(() => undefined);
      if (isConsoleChanged()) return;
      if (store.original !== intended) {
        if (store.original?.turn === turn) await callbacks.findOriginal();
        return;
      }
      if (!available()) {
        callbacks.retain({ ...intended, action: "cancel_prepare" });
        await callbacks.findOriginal();
        return;
      }
      if (result?.status !== 200) {
        if (result?.status === 503) void checkRuntime();
        callbacks.display(
          "The voice request is unconfirmed. Check the original request in Run details.",
          result?.value.detail,
        );
        return;
      }
      callbacks.retain({
        ...result.value,
        turn,
        action: "submit",
        pending: true,
        checkPreviousWorld: intended.checkPreviousWorld,
      });
      if (result.value.manual && !result.value.session) {
        await callbacks.findOriginal();
        return;
      }
      if (result.value.manual) callbacks.startHeartbeats(result.value);
      await callbacks.sendOriginal(available);
      if (result.value.manual && store.original?.turn === turn && store.original.action === "submit") {
        if (available()) await callbacks.prepareStage(result.value.skill, available);
        else await callbacks.withdraw("withdraw");
      }
    });
  }

  function registerVoiceServices() {
    services.voiceMotionContext = () => {
      const startAvailable = !sendCommand.disabled && !services.controlInUse();
      if (
        store.task?.state !== "Active" ||
        !store.isLinkedRun(store.task) ||
        !store.lease ||
        store.original.action !== "submit"
      ) {
        return { startAvailable };
      }
      const scope = callbacks.activeSpeedScope();
      const walk = scope
        ? Object.fromEntries(
            speedAxes.map(({ field, targetField }) => {
              const [min, max] = store.support.walk_control[field];
              return [targetField, [Math.ceil(min * 1000), Math.floor(max * 1000)]];
            }),
          )
        : undefined;
      if (walk) {
        walk.adopted = Object.fromEntries(
          speedAxes.map(({ field, targetField }) => [
            targetField,
            Math.round(store.support.last_adoption.commanded_velocity[field] * 1000),
          ]),
        );
      }
      return {
        startAvailable: false,
        lease: store.lease,
        original: store.original.original,
        scope,
        run: { skill_id: store.original.skill, phase: store.support?.phase, walk },
      };
    };

    services.runVoiceMotion = (turn, motion, context, current, cancelVoice) => {
      if (motion.kind === "start") {
        return context?.startAvailable ? runVoiceSkill(turn, current, cancelVoice) : undefined;
      }
      if (
        !current() ||
        isConsoleChanged() ||
        !context?.run ||
        context.lease !== store.lease ||
        !store.isLinkedRun(store.task) ||
        store.task.state !== "Active" ||
        store.original.original !== context.original ||
        store.original.action !== "submit"
      ) {
        return undefined;
      }
      if (motion.kind === "status") {
        store.voiceFeedback = { ticket: turn, original: store.original.original };
        return callbacks.readSupport(store.task);
      }
      if (
        motion.kind === "cancel" &&
        !cancel.disabled &&
        !store.switching &&
        (!pendingVoiceCancellation(store.original) || store.original.cancelTurn === turn)
      ) {
        store.voiceFeedback = { ticket: turn, original: store.original.original };
        return callbacks.withdraw("cancel", turn);
      }
      const scope = callbacks.activeSpeedScope();
      if (
        store.switching ||
        !scope ||
        scope !== context.scope ||
        !callbacks.canAdjustSpeed() ||
        !document.hasFocus()
      ) {
        return undefined;
      }
      const zero = motion.kind === "stop";
      if (!zero && motion.kind !== "set_velocity") return undefined;
      const target = {};
      for (const { field, targetField } of speedAxes) {
        const raw = zero ? 0 : motion.target?.[targetField];
        if (
          !Number.isSafeInteger(raw) ||
          Math.round(callbacks.clampSpeed(field, raw / 1000) * 1000) !== raw
        ) {
          return undefined;
        }
        target[field] = raw / 1000;
      }
      store.voiceFeedback = { ticket: turn, original: store.original.original };
      return callbacks.enqueueSpeed(scope, target, zero, turn);
    };
  }

  return {
    recoverVoicePrepare,
    readVoiceCancellation,
    sendVoiceCancellation,
    registerVoiceServices,
  };
}
