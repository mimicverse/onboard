/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

import { BROWSER_READ_TIMEOUT_MS, call, element, isConsoleChanged } from "../api.js";
import { services } from "../bus.js";
import { reportRuntimeUnavailable, showTask, skillServiceAvailable } from "../runtime.js";
import {
  executionEnded,
  originalCancelExecution,
  pendingStart,
  pendingVoiceCancellation,
  restoreReleasedRun,
  runEnded,
  settledOriginal,
  withdrawalRequested,
} from "./state.js";

export function createSkillExecution(store, callbacks) {
  const { retry, handback } = store.dom;

  async function findOriginal() {
    if (store.hasRetainedSwitch()) return callbacks.readRetainedSwitch();
    const inFlight = store.motionHandbackRequest;
    if (inFlight && inFlight.saved === store.original) {
      await inFlight.request;
      const sameOriginal =
        store.original === inFlight.saved ||
        (settledOriginal(store.original) && store.original.original === inFlight.saved?.original);
      if (!sameOriginal || isConsoleChanged()) return;
    }
    const currentSaved = store.original;
    if (settledOriginal(currentSaved) && currentSaved.original && !restoreReleasedRun(currentSaved)) {
      const result = await store.lookupOriginal(currentSaved.original).catch(() => undefined);
      if (store.original !== currentSaved) return;
      if (result?.status === 200) {
        showTask(result.value, "submission");
        element("task-support").open = true;
      } else {
        callbacks.showRunDetail(
          result?.value.detail ?? "The original request is unavailable at this target.",
        );
      }
      return;
    }
    if (!currentSaved.original && currentSaved.turn) {
      const result = await callbacks.recoverVoicePrepare(currentSaved);
      if (store.original !== currentSaved) return;
      if (result.status === 200) {
        const withdrawal = currentSaved.action === "cancel_prepare";
        callbacks.retain({
          ...result.value,
          turn: currentSaved.turn,
          action: withdrawal ? "withdraw" : "submit",
          pending: true,
          checkPreviousWorld: currentSaved.checkPreviousWorld,
        });
        if (!withdrawal && result.value.manual && result.value.session && !store.lease) {
          callbacks.startHeartbeats(result.value);
        }
        if (withdrawal) await sendOriginal();
        else await findOriginal();
        return;
      }
      if (result.status === 404) {
        if (currentSaved.checkPreviousWorld) {
          await callbacks.restorePreviousCancellation(currentSaved);
        } else {
          callbacks.settleNoTask("This voice request did not start a run.");
        }
      } else {
        callbacks.display(
          "The voice request is unconfirmed. Check the original request in Run details.",
          result.value.detail,
        );
      }
      return;
    }
    let stageMessage;
    const stage = pendingStart(currentSaved);
    if (currentSaved.manual && stage && !withdrawalRequested(currentSaved)) {
      const query = await store
        .motionRequest("start/original", Uint8Array.from(stage.original))
        .catch(() => undefined);
      if (store.original !== currentSaved) return;
      if (query?.status === 200) {
        const state = executionEnded(query.value.state) ? query.value.state : undefined;
        callbacks.settleStage(currentSaved, query.value.execution_id, state);
        return findOriginal();
      }
      stageMessage = query?.value.detail ?? "The original skill start could not be checked.";
    }
    store.checked = store.isLinkedRun(store.task);
    callbacks.updateUI();
    let result;
    try {
      result = await store.lookupOriginal(currentSaved.original);
    } catch {
      callbacks.showUncertain(currentSaved);
      return;
    }
    if (store.original !== currentSaved || isConsoleChanged()) return;
    if (result.status === 200) {
      if (pendingVoiceCancellation(currentSaved)) {
        const task = result.value;
        store.linkSubmission(task);
        if (await callbacks.readVoiceCancellation(task, currentSaved)) return;
        if (store.original !== currentSaved || isConsoleChanged()) return;
        callbacks.setSkillTask(task, "submission", element("result").hidden);
        callbacks.showUncertain(currentSaved);
      } else if (
        currentSaved.action === "cancel" &&
        currentSaved.manual &&
        result.value.executions.length
      ) {
        const selected = result.value;
        callbacks.setSkillTask(selected, "submission", element("result").hidden);
        const readback = await callbacks.showMotionHandback(selected);
        if (store.original !== currentSaved || isConsoleChanged()) return;
        const execution = originalCancelExecution(selected, readback?.value?.executions);
        callbacks.showUncertain(
          currentSaved,
          execution?.cancel_retry?.evidence ?? execution?.cancel?.evidence,
        );
      } else if (withdrawalRequested(currentSaved) && result.value.state === "Active") {
        callbacks.setSkillTask(result.value, "submission", element("result").hidden);
        callbacks.showUncertain(currentSaved);
      } else {
        callbacks.settleTask(
          result.value,
          currentSaved.action === "submit" || element("result").hidden,
        );
        if (stageMessage && result.value.state === "Active") {
          callbacks.display(
            stage.velocity
              ? "The speed update is unconfirmed. Check the original request in Run details."
              : "The skill start is unconfirmed. Check the original request in Run details.",
            stageMessage,
          );
          retry.hidden = !store.lease;
        }
      }
    } else if (
      currentSaved.checkPreviousWorld &&
      result.status === 422 &&
      result.value.disposition === "NotAdmitted"
    ) {
      await callbacks.restorePreviousCancellation(currentSaved);
    } else if (!callbacks.settleClosedOriginal(result)) {
      callbacks.showUncertain(currentSaved);
    }
  }

  function classifyTaskOutcome(task, { completed, active, ended, missing }) {
    if (!task) return { ok: false, status: "unknown", message: missing };
    if (task.state === "Succeeded") return { ok: true, status: "completed", message: completed };
    if (task.state === "Active") return { ok: true, status: "dispatched", message: active };
    if (runEnded(task.state)) {
      return { ok: false, status: "failed", message: task.reason || ended(task) };
    }
    return {
      ok: false,
      status: "unknown",
      message: `Task ${task.task_id} is in state ${task.state}.`,
    };
  }

  async function sendOriginal(allowed = () => true, firstReply) {
    let currentSaved = store.original;
    const withdrawal = withdrawalRequested(currentSaved);
    const startingAfterCancellation = !withdrawal && currentSaved.checkPreviousWorld;
    if (startingAfterCancellation) {
      const authorized = await callbacks.recheckPreviousWorld(currentSaved);
      if (store.original !== currentSaved || isConsoleChanged()) return;
      if (!authorized || document.hidden || !allowed()) {
        await callbacks.restorePreviousCancellation(currentSaved);
        callbacks.display("The new simulation cannot start a skill yet.");
        return;
      }
      // After sending, recovery must follow the original request even if the
      // adopted skill has already taken Control out of Standby.
      callbacks.retain({ ...currentSaved, checkPreviousWorld: false });
      currentSaved = store.original;
    }
    const body = withdrawal ? currentSaved.original : currentSaved.request;
    const manualCancel = currentSaved.action === "cancel" && currentSaved.manual;
    const until = performance.now() + BROWSER_READ_TIMEOUT_MS;
    let result;
    try {
      do {
        const voiceTurn = withdrawal ? currentSaved.cancelTurn : currentSaved.turn;
        result =
          firstReply ??
          (currentSaved.manual && !withdrawal
            ? await store.motionRequest(
                "submit",
                Uint8Array.from(body),
                undefined,
                undefined,
                voiceTurn,
              )
            : await store.postOriginalId(
                `/api/motion/${currentSaved.action}`,
                body,
                voiceTurn ? { "X-Voice-Turn": voiceTurn } : {},
              ));
        firstReply = undefined;
        if (
          withdrawal &&
          currentSaved.cancelTurn &&
          result.headers.get("X-Voice-Cancel") !== "accepted"
        ) {
          if (store.original === currentSaved && !isConsoleChanged()) await findOriginal();
          return {
            ok: false,
            status: "rejected",
            message: result.value?.detail || "Voice cancellation was rejected.",
          };
        }
        const { cancel: cancelOutcome, disposition } = result.value;
        // A successful acknowledgement is followed by readback. Only an explicit unsettled rejection may be retried here.
        if (
          !manualCancel ||
          cancelOutcome?.number ||
          result.status !== 422 ||
          disposition !== "PendingReconciliation"
        ) {
          break;
        }
        await new Promise((resolve) => setTimeout(resolve, 150));
      } while (
        store.original === currentSaved &&
        !isConsoleChanged() &&
        !document.hidden &&
        performance.now() < until
      );
    } catch {
      if (manualCancel && store.original === currentSaved && !isConsoleChanged() && !document.hidden) {
        await findOriginal();
      } else {
        callbacks.showUncertain(currentSaved);
      }
      return {
        ok: false,
        status: "unknown",
        message: withdrawal
          ? "Cancellation request outcome is unconfirmed."
          : "Skill submission outcome is unconfirmed.",
      };
    }
    if (store.original !== currentSaved || isConsoleChanged()) {
      return {
        ok: false,
        status: "unknown",
        message: "Skill run changed before confirmation completed.",
      };
    }
    if (!withdrawal && result.status === 409 && result.value.disposition === "NotDispatched") {
      if (startingAfterCancellation) {
        await callbacks.restorePreviousCancellation(currentSaved);
        callbacks.display(result.value.detail);
      } else {
        callbacks.settleNoTask(result.value.detail, undefined, true);
      }
      return {
        ok: false,
        status: "rejected",
        message: result.value.detail || "Skill submission was not dispatched.",
      };
    }
    if (result.status === 200) {
      if (!withdrawal) {
        await findOriginal();
        return classifyTaskOutcome(store.task, {
          completed: "Skill completed.",
          active: `Task ${store.task?.task_id} active.`,
          ended: (task) => `Task ${task.task_id} ended (${task.state}).`,
          missing: "Skill submission could not be confirmed on readback.",
        });
      } else if (result.value.disposition === "PreventedAdmission") {
        callbacks.settleNoTask("Skill cancelled before it started.", undefined, true);
        return {
          ok: true,
          status: "released",
          message: "Skill cancelled before it started.",
        };
      } else if (
        manualCancel &&
        result.value.executions.length &&
        (!["confirmed", "no_device"].includes(result.value.cancel?.state) ||
          !runEnded(result.value.state))
      ) {
        callbacks.setSkillTask(result.value, "submission", element("result").hidden);
        callbacks.showUncertain(currentSaved, result.value.cancel?.evidence);
        return {
          ok: false,
          status: "pending",
          message:
            result.value.cancel?.evidence ||
            "Cancellation requested; awaiting confirmed device handback.",
        };
      } else {
        callbacks.settleTask(result.value, element("result").hidden);
        if (manualCancel && runEnded(store.task?.state)) {
          const observed = await callbacks.showMotionHandback(store.task);
          if (observed?.status === 200 && observed.value?.settled === true) {
            return {
              ok: true,
              status: "released",
              message: "Skill cancelled and device handback confirmed.",
            };
          }
          return {
            ok: false,
            status: "pending",
            message: "Cancellation accepted; awaiting confirmed device handback.",
          };
        }
        return {
          ok: true,
          status: "released",
          message: "Skill cancelled.",
        };
      }
    }
    const closed = callbacks.settleClosedOriginal(result, { withdrawal });
    if (closed) {
      return closed;
    }
    if (!withdrawal && result.status === 422 && result.value.disposition === "Conflict") {
      await findOriginal();
      return {
        ok: false,
        status: "rejected",
        message: result.value?.detail || "Skill submission conflicted with an existing run.",
      };
    }
    if (withdrawal && currentSaved.cancelTurn) await findOriginal();
    else callbacks.showUncertain(currentSaved, result.value.detail);
    return {
      ok: false,
      status: result.status >= 400 && result.status < 500 ? "rejected" : "unknown",
      message: result.value?.detail || `Request returned HTTP ${result.status}.`,
    };
  }

  async function sendStage(focusMode, initialSpeedAttempt = false) {
    const currentSaved = store.original;
    const stage = pendingStart(currentSaved);
    if (!store.lease || currentSaved.action !== "submit" || !stage) return "Failed";
    let result;
    try {
      result = await store.motionRequest(
        "start/submit",
        Uint8Array.from(stage.request),
        undefined,
        undefined,
        stage.voiceTurn,
      );
    } catch {
      if (store.original === currentSaved) callbacks.showUncertain(currentSaved);
      return "Failed";
    }
    if (store.original !== currentSaved) return "Failed";
    if (!stage.velocity && result.status === 409 && result.value.disposition === "NotDispatched") {
      retry.hidden = !store.lease;
      callbacks.display(result.value.detail);
      return "NotDispatched";
    }
    if (
      initialSpeedAttempt &&
      stage.velocity &&
      !stage.zero &&
      result.status === 429 &&
      result.value?.disposition === "NotDispatched"
    ) {
      callbacks.retain({
        ...currentSaved,
        manualStart: { ...stage, pending: false, disposition: "NotDispatched" },
      });
      callbacks.setSpeedStatus(result.value.detail);
      return "NotDispatched";
    }
    if (result.status === 200) {
      if (store.support?.walk_control && store.support.mode !== store.controlMode(stage.skill)) {
        store.support = undefined;
      }
      if (focusMode) callbacks.setFocusTarget({ skill: focusMode, lease: store.lease });
      callbacks.settleStage(currentSaved, result.value.execution_id);
      if (stage.velocity && store.task?.state === "Active") void callbacks.readSupport(store.task);
      else await findOriginal();
      return "Admitted";
    }
    callbacks.display(
      stage.velocity
        ? "The speed update is unconfirmed. Check the original request in Run details."
        : "The skill start is unconfirmed. Check the original request in Run details.",
      result.value.detail,
    );
    await findOriginal();
    return "Failed";
  }

  async function prepareStage(skill, allowed = () => true) {
    const currentSaved = store.original;
    if (
      !store.lease ||
      !currentSaved?.manual ||
      currentSaved.action !== "submit" ||
      currentSaved.pending ||
      currentSaved.manualStart ||
      store.task?.state !== "Active" ||
      store.task.next_step !== 0 ||
      store.completing
    ) {
      return;
    }
    store.completing = true;
    try {
      const result = currentSaved.fromExecution
        ? await store.motionRequest(
            "start/prepare",
            JSON.stringify({ skill, from_execution: currentSaved.fromExecution }),
            "application/json",
          )
        : await store.motionRequest("start/prepare", skill, "text/plain");
      if (currentSaved !== store.original || !store.lease || currentSaved.action !== "submit") {
        return {
          ok: false,
          status: "rejected",
          message: "Motion session ended before stage start.",
        };
      }
      if (!allowed()) {
        await withdraw("withdraw");
        return {
          ok: false,
          status: "rejected",
          message: "Voice command was cancelled before stage start.",
        };
      }
      if (result.status !== 200) {
        callbacks.display(
          "The skill could not start. See Run details for the reason.",
          result.value.detail,
        );
        return {
          ok: false,
          status: result.status >= 400 && result.status < 500 ? "rejected" : "unknown",
          message: result.value?.detail || `Stage prepare failed (HTTP ${result.status}).`,
        };
      }
      callbacks.retain({ ...currentSaved, manualStart: { ...result.value, skill, pending: true } });
      const stageOutcome = await sendStage(skill);
      if (stageOutcome === "Admitted") {
        return classifyTaskOutcome(store.task, {
          completed: `Completed ${skill}.`,
          active: `Started ${skill}.`,
          ended: (task) => `Skill ${skill} ended (${task.state}).`,
          missing: "Skill start could not be confirmed on readback.",
        });
      }
      if (stageOutcome === "NotDispatched") {
        return { ok: false, status: "rejected", message: "Skill start was rejected." };
      }
      return { ok: false, status: "unknown", message: "Skill start is unconfirmed." };
    } finally {
      store.completing = false;
    }
  }

  async function prepare(skill, manual = false, allowed = () => true, fromExecution) {
    store.preparing = { cancelled: false };
    callbacks.updateUI();
    const result = await store.motionRequest("prepare", skill, "text/plain");
    // The plain Prepare reaches the same Task service as the preflight.
    if (result.status === 503) reportRuntimeUnavailable();
    const cancelled = store.preparing.cancelled;
    store.preparing = undefined;
    if (cancelled || !allowed()) return;
    if (result.status !== 200 || (manual && result.value.manual !== true)) {
      callbacks.display(
        "The skill could not start. See Run details for the reason.",
        result.value.detail,
      );
      return;
    }
    const { original: id, request, manual: owned } = result.value;
    callbacks.retain({
      original: id,
      request,
      action: "submit",
      pending: true,
      fromExecution,
      ...(store.previousWorldRun() ? { checkPreviousWorld: true } : {}),
      ...(owned ? { manual: true, skill } : {}),
    });
    if (owned) callbacks.startHeartbeats(result.value);
    store.task = undefined;
    callbacks.updateUI();
    await sendOriginal(allowed);
    if (owned && allowed()) await prepareStage(skill, allowed);
  }

  function rememberWithdrawal(kind, voiceTurn) {
    if (store.lease) callbacks.dropLease();
    retry.hidden = true;
    if (
      kind === "cancel" &&
      store.original.manual &&
      store.original.action !== "cancel" &&
      !handback.hidden
    ) {
      delete handback.dataset.state;
      handback.textContent = "Checking cancellation…";
    }
    if (
      store.original.action !== kind ||
      !store.original.pending ||
      store.original.cancelTurn !== voiceTurn
    ) {
      callbacks.retain({ ...store.original, action: kind, pending: true, cancelTurn: voiceTurn });
    }
    callbacks.updateUI();
  }

  async function withdraw(kind = "cancel", voiceTurn) {
    if (store.preparing) {
      store.preparing.cancelled = true;
      callbacks.display("Skill cancelled before it started.");
      callbacks.updateUI();
      return { ok: true, status: "released", message: "Skill cancelled before it started." };
    }
    if (!store.original?.original && store.original?.turn) {
      if (store.withdrawing) {
        return { ok: false, status: "pending", message: "Cancellation is already in progress." };
      }
      store.withdrawing = true;
      callbacks.retain({ ...store.original, action: "cancel_prepare" });
      callbacks.updateUI();
      try {
        if (!store.busy) await findOriginal();
      } finally {
        store.withdrawing = false;
        callbacks.updateUI();
      }
      return { ok: true, status: "released", message: "Voice prepare cancelled." };
    }
    if (!store.original || store.withdrawing || store.previousWorldRun()) {
      return {
        ok: false,
        status: "rejected",
        message: "No active skill run can be cancelled right now.",
      };
    }
    store.withdrawing = true;
    try {
      if (voiceTurn) return await callbacks.sendVoiceCancellation(voiceTurn);
      return await sendWithdrawal(kind);
    } finally {
      store.withdrawing = false;
      callbacks.updateUI();
    }
  }

  async function sendWithdrawal(kind) {
    rememberWithdrawal(kind);
    return await sendOriginal();
  }

  async function run(operation) {
    store.busy = true;
    retry.hidden = true;
    callbacks.display("");
    try {
      return await operation();
    } catch (error) {
      if (!store.preparing?.cancelled) callbacks.display("Could not start or check the skill run.");
      return {
        ok: false,
        status: "failed",
        message: error?.message || "Could not start or check the skill run.",
      };
    } finally {
      store.preparing = undefined;
      store.busy = false;
      callbacks.updateUI();
      if (!pendingStart(store.original)) void callbacks.sendSpeed();
    }
  }

  const startMotion = (operation) =>
    run(async () => {
      if (store.task) {
        store.preparing = { cancelled: false };
        callbacks.updateUI();
        try {
          await callbacks.requireTaskHandback(true);
        } catch (error) {
          if (!store.preparing.cancelled) callbacks.display(error.message);
          return {
            ok: false,
            status: "rejected",
            message: error?.message || "Previous task handback is not confirmed.",
          };
        }
        if (store.preparing.cancelled) {
          return { ok: false, status: "rejected", message: "Skill start was cancelled." };
        }
        store.preparing = undefined;
      }
      if (!document.hidden && skillServiceAvailable() && !services.resetBlocksStart()) {
        return await operation();
      }
      return {
        ok: false,
        status: "rejected",
        message: "Skill runtime is unavailable or blocked by reset.",
      };
    });

  async function resetCurrentRun(target) {
    const task = store.task;
    const currentSaved = store.original;
    const resetIdleSimulation = services.resetIdleSimulation;
    if (!resetIdleSimulation && !target) return withdraw();
    if (
      store.preparing ||
      !resetIdleSimulation ||
      !currentSaved?.manual ||
      !["submit", "cancel"].includes(currentSaved.action) ||
      !store.isLinkedRun(task) ||
      store.previousWorldRun()
    ) {
      return;
    }
    if (store.withdrawing || services.isIdleResetBusy() || isConsoleChanged()) return;
    const current = () =>
      !document.hidden &&
      !isConsoleChanged() &&
      store.isLinkedRun(task) &&
      store.original.original === currentSaved.original &&
      store.task?.task_id === task.task_id &&
      store.task.revision === task.revision &&
      !store.previousWorldRun();
    const deadline = performance.now() + BROWSER_READ_TIMEOUT_MS;
    const canContinue = () => current() && performance.now() < deadline;
    store.withdrawing = true;
    callbacks.updateUI();
    try {
      if (!runEnded(task.state) && currentSaved.action !== "cancel") {
        await sendWithdrawal("cancel");
      }
      while (canContinue()) {
        if (!runEnded(store.task.state)) {
          const result = await call(`/api/tasks/${encodeURIComponent(task.task_id)}`, {
            signal: AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS),
          });
          if (
            !canContinue() ||
            result.status !== 200 ||
            result.value.task_id !== task.task_id ||
            result.value.revision !== task.revision
          ) {
            break;
          }
          callbacks.setSkillTask(result.value, "task");
        }
        if (runEnded(store.task.state)) {
          const observed = await callbacks.showMotionHandback(store.task, true, true, deadline);
          if (!canContinue() || observed?.status !== 200 || observed.value.previous_world) break;
          const owner = originalCancelExecution(store.task, observed.value.executions);
          if (owner?.transfer) break;
          // Once the writer is closed, Control owns world recovery even if
          // the original skill's stop or cancellation could not be confirmed.
          if (observed.value.settled || owner?.acquisition?.handed_back === false) {
            await resetIdleSimulation(canContinue, target, currentSaved.original);
            return;
          }
        }
        await new Promise((resolve) => setTimeout(resolve, 150));
      }
      if (current()) callbacks.display("Reset is waiting for the current skill to release control.");
    } catch (error) {
      if (current()) callbacks.display("Could not verify the current skill before reset.", error.message);
    } finally {
      store.withdrawing = false;
      callbacks.updateUI();
    }
  }

  return {
    findOriginal,
    sendOriginal,
    sendStage,
    prepareStage,
    prepare,
    rememberWithdrawal,
    withdraw,
    run,
    startMotion,
    resetCurrentRun,
  };
}
