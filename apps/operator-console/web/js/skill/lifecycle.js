/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

import {
  ACTIVE_TASK_REFRESH_MS,
  BROWSER_READ_TIMEOUT_MS,
  call,
  consoleFetch,
  consoleInstance,
  element,
} from "../api.js";
import {
  getCurrentLookup,
  getHandbackSelection,
  getRuntimeFailure,
  getRuntimeIdentity,
  readHandback,
  reportRuntimeUnavailable,
  setTaskInputValue,
  showChoices,
  showTask,
  skillServiceAvailable,
} from "../runtime.js";
import {
  SKILL_STORAGE,
  pendingVoiceCancellation,
  runEnded,
  settledOriginal,
  withdrawalRequested,
} from "./state.js";

export function createSkillLifecycle(store, callbacks) {
  const { retry, handback, checkHandback, retryRelease, stageStatus } = store.dom;

  const MAX_PREVIOUS_CANCELLATIONS = 16;

  function storeOriginal(value) {
    const history = store.original?.previousCancellations;
    try {
      sessionStorage.setItem(SKILL_STORAGE, JSON.stringify(value));
    } catch {
      // Ignore storage quota or privacy-mode errors without breaking live skill state.
    }
    store.original = value;
    if (value.previousCancellations !== history) callbacks.showPreviousCancellations();
    callbacks.showStageHistory();
  }

  function retain(value) {
    const history = store.original?.previousCancellations ?? [];
    const previous = store.previousWorldRun();
    if (previous && value.original !== previous.original) {
      const { original, taskId, revision, execution, cancel: firstCancel, cancelRetry } = previous;
      value.previousCancellations = [
        ...history,
        { original, taskId, revision, execution, cancel: firstCancel, cancelRetry },
      ].slice(-MAX_PREVIOUS_CANCELLATIONS);
    } else if (history.length) {
      value.previousCancellations = history.slice(-MAX_PREVIOUS_CANCELLATIONS);
    }
    if (!value.instance && value.original && value.original !== store.original?.original) {
      value.instance = consoleInstance;
    }
    storeOriginal(value);
  }

  function dropLease() {
    if (store.lease) clearTimeout(store.lease.timer);
    store.lease = undefined;
    store.zeroConfirmationRequired = false;
    store.support = undefined;
    store.deviceFeedback = undefined;
    callbacks.setFocusTarget(undefined);
    callbacks.updateUI();
  }

  const MAX_PULSE_FAILURES = 25;

  function startHeartbeats(response) {
    const owned = { token: response.session, failures: 0 };
    store.lease = owned;
    const beat = async () => {
      if (store.lease !== owned) return;
      // If an unconfirmed zero-velocity hold is latched, pause pulse renewal so
      // the Console's board-local upright hold takes over immediately.
      if (store.zeroConfirmationRequired) {
        owned.timer = setTimeout(beat, Math.min(response.heartbeat_ms, 500));
        return;
      }
      let rejected = false;
      try {
        const result = await store.motionRequest("pulse", "");
        if (result.status === 200) {
          owned.failures = 0;
        } else {
          rejected = [401, 403, 404, 409].includes(result.status);
          throw Error();
        }
      } catch {
        if (store.lease !== owned) return;
        owned.failures += 1;
        if (rejected || owned.failures >= MAX_PULSE_FAILURES) {
          dropLease();
          callbacks.display(
            "Connection lost. Check the original request and confirm device release in Run details.",
          );
          return;
        }
        owned.timer = setTimeout(beat, Math.min(response.heartbeat_ms, 500));
        return;
      }
      if (store.lease === owned) owned.timer = setTimeout(beat, response.heartbeat_ms);
    };
    owned.timer = setTimeout(beat, response.heartbeat_ms);
  }

  function leaveMotion() {
    const next = store.switching?.next?.original ?? store.original?.successor?.next?.original;
    const activeHardwareRun =
      store.dom?.simulation === false &&
      Boolean(store.lease) &&
      (store.original?.action === "submit" || Boolean(store.switching));
    store.switching = undefined;
    if (store.preparing) store.preparing.cancelled = true;
    if (store.original?.action === "prepare" && store.original.turn && !store.original.original) {
      retain({ ...store.original, action: "cancel_prepare" });
    }
    if (!store.lease || !store.original?.original) return;
    if (activeHardwareRun) {
      // On physical hardware, never withdraw/cut torque on page reload or tab close:
      // the Console's board-local upright hold zeroes velocity and keeps the robot standing.
      if (store.lease) clearTimeout(store.lease.timer);
      return;
    }
    // In simulation or unadmitted prepares, withdraw the submitted ID immediately.
    for (const id of [next, store.original.original].filter(Boolean)) {
      void consoleFetch("/api/motion/withdraw", {
        method: "POST",
        keepalive: true,
        headers: { "Content-Type": "application/octet-stream" },
        body: Uint8Array.from(id),
      }).catch(() => {});
    }
    dropLease();
  }

  async function readSupport(selected) {
    if (!store.original?.manual || selected.state !== "Active" || !selected.executions?.length) {
      return { ok: false, status: "rejected", message: "No active manual skill run." };
    }
    const owned = store.lease;
    const failure = getRuntimeFailure();
    const execution = selected.executions[0];
    let action;
    let readOk = false;
    try {
      const result = await readHandback(selected.task_id);
      if (
        result.status === 200 &&
        result.value.task_id === selected.task_id &&
        result.value.revision === selected.revision
      ) {
        readOk = true;
        action = result.value.executions.find(
          (item) => item.execution_id === execution && item.grant_owner === execution,
        );
      }
    } catch {
      // Unavailable feedback is neither support nor a device denial.
    }
    if (
      store.task !== selected ||
      owned !== store.lease ||
      failure !== getRuntimeFailure() ||
      store.isTaskStateUnconfirmed()
    ) {
      return { ok: false, status: "unknown", message: "Skill run state changed during status read." };
    }
    if (store.isLinkedRun(selected) && !store.matchesDeviceOwner(action)) action = undefined;
    store.deviceFeedback = action;
    store.support = action?.release_recorded ? undefined : action?.locomotion;
    if (action?.status === "Acquisition denied" || action?.release_recorded) {
      stageStatus.textContent = [action.status, action.evidence].filter(Boolean).join(" · ");
    } else if (store.support) {
      stageStatus.textContent = `${store.skillName(store.original.skill)} · ${store.support.phase}`;
    } else {
      stageStatus.textContent = "Current device support is unconfirmed.";
    }
    stageStatus.hidden = false;
    callbacks.updateUI();
    if (!readOk || (!store.support && !action)) {
      return { ok: false, status: "unknown", message: stageStatus.textContent };
    }
    return { ok: true, status: "completed", message: stageStatus.textContent };
  }

  function scheduleRefresh() {
    clearTimeout(store.refreshTimer);
    const selected = store.task;
    const readPendingCancel = () =>
      store.pendingCancelRefresh &&
      store.pendingCancelRefresh.saved === store.original &&
      runEnded(selected?.state) &&
      store.isLinkedRun(selected) &&
      !document.hidden &&
      store.pendingCancelRefresh.task.task_id === selected.task_id &&
      store.pendingCancelRefresh.task.revision === selected.revision &&
      store.pendingCancelRefresh.task.state === selected.state &&
      store.pendingCancelRefresh.task.executions[0] === selected.executions?.[0] &&
      (store.pendingCancelRefresh.registrationUntil === undefined ||
        performance.now() < store.pendingCancelRefresh.registrationUntil);
    const waitingForNewWorld = () =>
      !document.hidden &&
      store.isLinkedRun(selected) &&
      runEnded(selected.state) &&
      store.previousWorldRun() &&
      !store.canStartAfterCancellation();
    if (
      document.hidden ||
      (selected?.state !== "Active" && !readPendingCancel() && !waitingForNewWorld())
    ) {
      return;
    }

    store.refreshTimer = setTimeout(async () => {
      if (store.task !== selected) return;
      if (selected.state !== "Active") {
        if (!readPendingCancel() && !waitingForNewWorld()) return;
        if (!store.busy && !store.withdrawing && store.checked) {
          await callbacks.showMotionHandback(selected, true);
        } else {
          scheduleRefresh();
        }
        return;
      }
      const taskIsCurrent = () =>
        !document.hidden && store.task === selected && store.isLinkedRun(selected);
      const canReadTask = () =>
        taskIsCurrent() &&
        store.checked &&
        !store.busy &&
        !callbacks.isSendingSpeed() &&
        !store.withdrawing;
      if (canReadTask() && skillServiceAvailable() && !store.taskRefreshRequest) {
        const failure = getRuntimeFailure();
        const identity = getRuntimeIdentity();
        store.taskRefreshRequest = call(`/api/tasks/${encodeURIComponent(selected.task_id)}`, {
          signal: AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS),
        });
        const result = await store.taskRefreshRequest.catch(() => undefined);
        store.taskRefreshRequest = undefined;
        if (
          taskIsCurrent() &&
          failure === getRuntimeFailure() &&
          identity === getRuntimeIdentity()
        ) {
          if (result?.status === 200 && result.value.task_id === selected.task_id) {
            if (canReadTask()) {
              setSkillTask(result.value, "task");
              return;
            }
          } else {
            store.taskReadEpoch = undefined;
            if (!result || result.status === 503) reportRuntimeUnavailable();
          }
        }
      }
      if (store.task === selected) {
        if (!store.busy && !callbacks.isSendingSpeed() && store.original?.manual) {
          store.support = undefined;
          store.deviceFeedback = undefined;
          stageStatus.textContent = "Device support is unconfirmed.";
        }
        callbacks.updateUI();
        scheduleRefresh();
      }
    }, ACTIVE_TASK_REFRESH_MS);
  }

  function setSkillTask(value, kind, selectRecord = false) {
    const previous = store.task;
    const taskChanged = previous?.task_id !== value.task_id;
    if (
      !value.cancel &&
      previous?.cancel &&
      store.isLinkedRun(previous) &&
      previous.task_id === value.task_id &&
      previous.revision === value.revision &&
      previous.executions?.[0] === value.executions?.[0]
    ) {
      value = { ...value, cancel: previous.cancel };
    }
    if (kind === "submission") store.linkSubmission(value);
    store.task = value;
    store.taskReadEpoch = getRuntimeFailure();
    if (
      previous?.task_id === value.task_id &&
      previous.state === "Active" &&
      runEnded(value.state) &&
      !store.isStopPending()
    ) {
      store.message = "";
    }
    const activeManual = store.original?.manual && value.state === "Active";
    if (taskChanged || !activeManual) {
      store.support = undefined;
      store.deviceFeedback = undefined;
      stageStatus.hidden = true;
    }
    if (activeManual) void readSupport(value);
    else if (store.lease && !store.switching) dropLease();
    showChoices(element("motion-choices"), value);
    if (
      taskChanged ||
      previous.state !== value.state ||
      previous.revision !== value.revision ||
      (runEnded(value.state) && !store.original?.pending && !settledOriginal(store.original))
    ) {
      void callbacks.showMotionHandback(value);
    }
    store.checked = true;
    if (
      !getCurrentLookup() &&
      (selectRecord || getHandbackSelection()?.task_id === value.task_id)
    ) {
      showTask(value, kind);
    }
    if (selectRecord && !getCurrentLookup()) setTaskInputValue(value.task_id);
    callbacks.updateUI();
    scheduleRefresh();
  }

  function settleNoTask(text, detail, settled = false) {
    retain({ ...store.original, pending: false, settled });
    store.task = undefined;
    stageStatus.hidden = true;
    if (store.lease) dropLease();
    handback.hidden = checkHandback.hidden = retryRelease.hidden = true;
    showChoices(element("motion-choices"));
    store.checked = true;
    callbacks.display(text, detail);
  }

  function settleClosedOriginal({ status: code, value }, { withdrawal = false } = {}) {
    if (code !== 422) return null;
    if (value.disposition === "Expired") {
      store.checked = store.isLinkedRun(store.task);
      const notice = store.isStopPending()
        ? "Cancellation is unconfirmed. The original request can no longer be checked."
        : store.checked
          ? ""
          : "The original request expired. Its run outcome is unconfirmed.";
      callbacks.display(notice, value.detail);
      if (store.checked && runEnded(store.task.state)) {
        void callbacks.showMotionHandback(store.task);
      }
      return {
        ok: false,
        status: "unknown",
        message: notice || "The original request expired. Its run outcome is unconfirmed.",
      };
    }
    if (
      store.original?.action === "cancel" &&
      store.original.manual &&
      (store.isLinkedRun(store.task) || store.original.manualStart?.execution)
    ) {
      return null;
    }
    if (value.disposition === "Cancelled") {
      settleNoTask("Skill cancelled before it started.", undefined, true);
      return {
        ok: withdrawal,
        status: withdrawal ? "released" : "rejected",
        message: "Skill cancelled before it started.",
      };
    }
    if (
      ["NotAdmitted", "CapacityUnavailable", "InvalidRequest", "ReleaseMismatch"].includes(
        value.disposition,
      )
    ) {
      settleNoTask("The skill could not start. See Run details for the reason.", value.detail);
      return {
        ok: withdrawal,
        status: withdrawal ? "released" : "rejected",
        message: withdrawal ? "The skill never started." : "The skill could not start.",
      };
    }
    return null;
  }

  function showUncertain(currentSaved, detail) {
    if (store.original !== currentSaved) return;
    retry.hidden = Boolean(store.previousWorldRun()) || store.isAcceptedCancellationPending();
    if (store.previousWorldRun()) {
      callbacks.display("", detail);
      return;
    }
    if (retry.hidden) {
      callbacks.display("Cancellation in progress.");
      return;
    }
    callbacks.display(
      pendingVoiceCancellation(currentSaved)
        ? "Voice cancellation is unconfirmed. Check the original request in Run details."
        : withdrawalRequested(currentSaved)
          ? "Cancellation was not confirmed. Check the original request in Run details."
          : currentSaved.manualStart?.pending && currentSaved.manualStart.velocity
            ? "The speed update is unconfirmed. Check the original request in Run details."
            : "The run result is uncertain. Check the original request in Run details.",
      detail,
    );
  }

  function settleTask(record, selectRecord) {
    retain({ ...store.original, pending: false });
    store.message = "";
    setSkillTask(record, "submission", selectRecord);
  }

  return {
    storeOriginal,
    retain,
    dropLease,
    startHeartbeats,
    leaveMotion,
    readSupport,
    scheduleRefresh,
    setSkillTask,
    settleNoTask,
    settleClosedOriginal,
    showUncertain,
    settleTask,
  };
}
