/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

import { BROWSER_READ_TIMEOUT_MS, call, decimalId, isConsoleChanged } from "../api.js";
import { getRuntimeFailure, readHandback, skillServiceAvailable } from "../runtime.js";
import { originalCancelExecution, runEnded } from "./state.js";

export function createSwitchController(store, callbacks) {
  function storeSwitch(intent) {
    if (store.switching !== intent || intent.cancelled || store.original?.original !== intent.source) {
      return;
    }
    const { skill, from, sourceTaskId, next, stage, taskId } = intent;
    callbacks.retain({
      ...store.original,
      switchFailure: undefined,
      successor: { skill, from, sourceTaskId, next, stage, taskId },
    });
  }

  function reportSwitchFailure(intent, reason) {
    store.switching = undefined;
    callbacks.retain({
      ...store.original,
      successor: undefined,
      switchFailure: { skill: intent.skill, taskId: intent.taskId, reason },
    });
    callbacks.display("");
  }

  function useSuccessor(intent, task) {
    const value = {
      ...intent.next,
      action: "submit",
      pending: false,
      manual: true,
      skill: intent.skill,
      fromExecution: intent.from,
      manualStart: intent.stage && {
        ...intent.stage,
        pending: false,
        skill: intent.skill,
        execution: String(task.executions[0]),
      },
    };
    // Keep the heartbeat and replace only the run whose ownership was confirmed.
    callbacks.retain(value);
    store.switching = undefined;
    store.message = "";
    store.submissionReceipt = undefined;
    store.support = store.deviceFeedback = undefined;
    callbacks.setSkillTask(task, "submission", true);
  }

  async function switchOwner(intent, task, readback) {
    if (readback.task_id !== task.task_id || readback.revision !== task.revision) return undefined;
    const previous = await readHandback(intent.sourceTaskId, true);
    if (previous.status !== 200 || previous.value.task_id !== intent.sourceTaskId) return undefined;
    const prior = previous.value.executions.find(
      (item) => String(item.execution_id) === intent.from && item.execution_id === item.grant_owner,
    );
    if (!prior) return undefined;
    const next = originalCancelExecution(task, readback.executions);
    if (prior.transfer) {
      if (
        next &&
        prior.transfer.successor_grant === next.grant &&
        prior.transfer.successor_generation === next.device_generation
      ) {
        return "next";
      }
    } else if (
      readback.settled === true &&
      !next?.grant &&
      (prior.locomotion || prior.release_recorded || prior.acquisition)
    ) {
      return "previous";
    }
    return undefined;
  }

  async function readRetainedSwitch() {
    const saved = store.original;
    const intent = saved.successor;
    const current = () =>
      store.original === saved &&
      store.hasRetainedSwitch() &&
      !isConsoleChanged() &&
      !document.hidden;
    let task = await store.lookupOriginal(intent.next.original);
    if (!current()) return;
    if (task.status === 422 && task.value.disposition === "Expired" && intent.taskId != null) {
      task = await call(`/api/tasks/${encodeURIComponent(intent.taskId)}`, {
        signal: AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS),
      });
      if (!current()) return;
    }
    if (task.status === 200 && (intent.taskId == null || intent.taskId === task.value.task_id)) {
      const device = await readHandback(task.value.task_id, true);
      if (!current()) return;
      const owner =
        device.status === 200 && (await switchOwner(intent, task.value, device.value));
      if (!current()) return;
      if (owner === "next") return useSuccessor(intent, task.value);
      if (owner === "previous" && runEnded(task.value.state)) {
        const reason = originalCancelExecution(task.value, device.value.executions)?.preparation_denied;
        reportSwitchFailure(intent, reason ?? task.value.reason);
        return callbacks.findOriginal();
      }
    }
    callbacks.display("Control ownership is unconfirmed. Check the original request in Run details.");
  }

  async function observeSwitch(intent) {
    const current = () =>
      store.switching === intent &&
      !intent.cancelled &&
      !document.hidden &&
      !isConsoleChanged() &&
      Boolean(store.lease);
    if (!intent.next || !current()) return false;
    const task = await store.lookupOriginal(intent.next.original);
    if (!current() || task.status !== 200) return false;
    if (intent.taskId !== task.value.task_id) {
      intent.taskId = task.value.task_id;
      storeSwitch(intent);
    }
    if (!runEnded(task.value.state)) {
      // The first execution is immutable once recorded. Prepare may still have an empty task.
      if (task.value.executions?.[0] == null) return false;
      const result = await store.motionRequest(
        "switch/adopt",
        Uint8Array.from(intent.next.original),
        "application/octet-stream",
        intent.from,
      );
      if (current() && result.status === 200 && result.value.adopted === true) {
        useSuccessor(intent, task.value);
        return true;
      }
      return false;
    }
    const device = await readHandback(task.value.task_id, true);
    if (!current() || device.status !== 200) return false;
    const detail = originalCancelExecution(task.value, device.value.executions);
    const reason = detail?.preparation_denied ?? detail?.evidence ?? task.value.reason;
    const owner = await switchOwner(intent, task.value, device.value);
    if (!current()) return false;
    if (!device.value.settled) {
      if (owner === "next") {
        useSuccessor(intent, task.value);
        return true;
      }
      intent.message = "The next run ended. Waiting for device release confirmation.";
      callbacks.showRunDetail(reason ?? "");
      callbacks.updateUI();
      return false;
    }
    if (!owner) return false;
    const closed = await store.postOriginalId("/api/motion/withdraw", intent.next.original);
    if (!current() || closed.status !== 200) return false;
    if (owner === "next") {
      useSuccessor(intent, task.value);
      return true;
    }
    reportSwitchFailure(intent, reason);
    return true;
  }

  async function dispatchSwitch(intent) {
    const { skill, from } = intent;
    intent.retryable = false;
    intent.failure = getRuntimeFailure();
    callbacks.updateUI();
    const current = () =>
      store.switching === intent &&
      !intent.cancelled &&
      !document.hidden &&
      !isConsoleChanged() &&
      Boolean(store.lease) &&
      skillServiceAvailable() &&
      getRuntimeFailure() === intent.failure;

    const requireOK = (result) => {
      if (result.status !== 200) {
        const error = Error(
          result.value.detail ?? "The skill service did not confirm the request.",
        );
        error.rejected =
          (result.status === 422 &&
            [
              "ProtocolMismatch",
              "Unavailable",
              "NotAdmitted",
              "InvalidRequest",
              "Expired",
              "Cancelled",
              "CapacityUnavailable",
              "ReleaseMismatch",
            ].includes(result.value.disposition)) ||
          result.status === 400 ||
          result.value.disposition === "NotDispatched";
        throw error;
      }
      return result.value;
    };

    intent.dispatch = (async () => {
      if (!current()) return;
      if (!intent.next) {
        intent.next = requireOK(
          await store.motionRequest("switch/prepare", skill, "text/plain", from),
        );
        storeSwitch(intent);
      }
      if (!current()) return;
      if (!intent.taskId) {
        const accepted = requireOK(
          await store.motionRequest(
            "submit",
            Uint8Array.from(intent.next.request),
            "application/octet-stream",
            from,
          ),
        );
        intent.taskId = accepted.task_id;
        storeSwitch(intent);
      }
      if (!current()) return;
      if (!intent.stage) {
        intent.stage = requireOK(
          await store.motionRequest(
            "start/prepare",
            JSON.stringify({ skill, from_execution: from }),
            "application/json",
            from,
          ),
        );
        storeSwitch(intent);
      }
      if (!current()) return;
      intent.message = `Waiting for ${store.skillName(skill)} to take control…`;
      callbacks.updateUI();
      requireOK(
        await store.motionRequest(
          "start/submit",
          Uint8Array.from(intent.stage.request),
          "application/octet-stream",
          from,
        ),
      );
    })();

    try {
      await intent.dispatch;
      while (current()) {
        if (await observeSwitch(intent)) return;
        await new Promise((resolve) => setTimeout(resolve, 150));
      }
    } catch (error) {
      intent.detail = error.message;
      if (current() && error.rejected && intent.next) {
        const closed = await store
          .postOriginalId("/api/motion/withdraw", intent.next.original)
          .catch(() => undefined);
        if (
          current() &&
          closed?.status === 200 &&
          (closed.value.disposition === "PreventedAdmission" || runEnded(closed.value.state))
        ) {
          const feedback = closed.value.executions?.length
            ? await readHandback(closed.value.task_id, true).catch(() => undefined)
            : null;
          if (current() && (!closed.value.executions?.length || feedback?.value.settled === true)) {
            reportSwitchFailure(intent, error.message);
          }
        }
      }
    } finally {
      if (store.switching === intent && !intent.cancelled) {
        intent.retryable = true;
        intent.message = intent.next
          ? "Skill switch unconfirmed. Check the original request in Run details."
          : "Skill preparation is unconfirmed. Retry the selected switch in Run details.";
        callbacks.showRunDetail(intent.detail ?? "");
      }
      callbacks.updateUI();
    }
  }

  async function switchSkill(skill) {
    const id = store.deviceFeedback?.execution_id;
    const from = Number.isSafeInteger(id) ? String(id) : id;
    if (
      store.switching ||
      !decimalId(from) ||
      from === "0" ||
      BigInt(from) > 0xffffffffffffffffn ||
      store.deviceFeedback.grant_owner !== id
    ) {
      callbacks.display("The original skill owner is unavailable.");
      return;
    }
    const intent = {
      skill,
      from,
      source: store.original.original,
      sourceTaskId: store.task.task_id,
      failure: getRuntimeFailure(),
      message: `Preparing ${store.skillName(skill)}…`,
    };
    store.switching = intent;
    storeSwitch(intent);
    callbacks.discardSpeedInput(true);
    await dispatchSwitch(intent);
  }

  async function endSwitch(intent, finishOwner) {
    if (intent.resetting) return;
    intent.resetting = true;
    intent.cancelled = true;
    intent.message = "Checking which skill holds control…";
    callbacks.updateUI();
    try {
      const current = () =>
        store.switching === intent && !document.hidden && !isConsoleChanged();
      if (!current()) return;
      // Withdraw the retained successor immediately, even if its Start reply is still in flight.
      // If Prepare has not returned, this tab has never submitted that successor.
      if (intent.next) {
        const response = await store.postOriginalId("/api/motion/withdraw", intent.next.original);
        if (!current()) return;
        if (response.status !== 200) throw Error(response.value.detail);
        if (response.value.disposition !== "PreventedAdmission") {
          const task = await store.lookupOriginal(intent.next.original);
          if (!current()) return;
          if (task.status !== 200) throw Error("The next task could not be checked.");
          const result = await readHandback(task.value.task_id, true);
          if (!current()) return;
          if (result.status !== 200) throw Error("Device ownership could not be checked.");
          const owner = await switchOwner(intent, task.value, result.value);
          if (!current()) return;
          if (owner === "next") {
            useSuccessor(intent, task.value);
            return await finishOwner();
          }
          if (!owner) throw Error("The control transfer is still settling.");
        }
      }
      store.switching = undefined;
      callbacks.retain({ ...store.original, successor: undefined });
      await finishOwner();
    } catch (error) {
      if (store.switching !== intent) return;
      intent.resetting = false;
      intent.message = "Device ownership is unconfirmed. Check Run details.";
      callbacks.showRunDetail(error.message);
      callbacks.updateUI();
    }
  }

  return {
    switchSkill,
    dispatchSwitch,
    observeSwitch,
    endSwitch,
    readRetainedSwitch,
  };
}
