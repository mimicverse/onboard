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
  isConsoleChanged,
} from "../api.js";
import {
  cancellationRetryRow,
  cancellationText,
  getCurrentLookup,
  getHandbackSelection,
  getRuntimeFailure,
  getRuntimeIdentity,
  readHandback,
  recoveryStatusText,
  recoveryText,
  reportRuntimeUnavailable,
  returnedToInitialPose,
  setTaskInputValue,
  showChoices,
  showEarlierCancellationReceipts,
  showTask,
  skillServiceAvailable,
  transferText,
} from "../runtime.js";
import {
  HANDBACK_REQUIRED,
  SKILL_STORAGE,
  closedCancellation,
  isAcceptedCancellation,
  ordinaryHandbackConfirmed,
  originalCancelExecution,
  pendingVoiceCancellation,
  runEnded,
  settledOriginal,
  taskServiceBusy,
  withdrawalRequested,
} from "./state.js";

export function createSkillLifecycle(store, deps) {
  const { retry, handback, checkHandback, retryRelease, stageStatus, previousCancellations } =
    store.dom;

  const MAX_PREVIOUS_CANCELLATIONS = 16;

  function showPreviousCancellations() {
    if (!previousCancellations) return;
    previousCancellations.replaceChildren(
      ...(store.original?.previousCancellations ?? []).map((saved) => {
        const { taskId, revision, execution, cancel, cancelRetry } = saved;
        const row = document.createElement("li");
        row.textContent = `Previous session · Task ${taskId} · Execution ${execution}`;
        for (const [receipt, label] of [
          [cancel, "Explicit cancellation"],
          [cancelRetry, "Cancellation retry"],
        ]) {
          if (!receipt) continue;
          const outcome = document.createElement("div");
          outcome.textContent = cancellationText(receipt, label);
          const check = document.createElement("button");
          check.type = "button";
          check.className = "secondary";
          check.textContent = `Check cancellation ${receipt.number}`;
          check.addEventListener("click", async () => {
            check.disabled = true;
            try {
              const found = await store.lookupOriginal(saved.original);
              if (
                found.status !== 200 ||
                found.value.task_id !== taskId ||
                found.value.revision !== revision ||
                !found.value.executions?.includes(execution)
              ) {
                throw Error();
              }
              const path = [taskId, "cancel-release", execution, receipt.number]
                .map(encodeURIComponent)
                .join("/");
              const result = await call(`/api/task-handbacks/${path}`, {
                signal: AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS),
              });
              if (result.status !== 200 || result.value?.number !== receipt.number) throw Error();
              outcome.textContent = cancellationText(result.value, label);
            } catch {
              outcome.textContent = `${cancellationText(receipt, label)} · Current readback unavailable.`;
            } finally {
              check.disabled = false;
            }
          });
          row.append(outcome, check);
        }
        return row;
      }),
    );
    previousCancellations.hidden = !previousCancellations.childElementCount;
  }

  function storeOriginal(value) {
    const history = store.original?.previousCancellations;
    try {
      sessionStorage.setItem(SKILL_STORAGE, JSON.stringify(value));
    } catch {
      // Ignore storage quota or privacy-mode errors without breaking live skill state.
    }
    store.original = value;
    if (value.previousCancellations !== history) showPreviousCancellations();
    deps.showStageHistory?.();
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
    deps.setFocusTarget?.(undefined);
    deps.updateUI();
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
          deps.display(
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
      (store.dom?.uprightHold ?? store.dom?.simulation === false) &&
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
    deps.updateUI();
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
          await onShowMotionHandback(selected, true);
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
        !deps.isSendingSpeed() &&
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
        if (!store.busy && !deps.isSendingSpeed() && store.original?.manual) {
          store.support = undefined;
          store.deviceFeedback = undefined;
          stageStatus.textContent = "Device support is unconfirmed.";
        }
        deps.updateUI();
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
      void onShowMotionHandback(value);
    }
    store.checked = true;
    if (
      !getCurrentLookup() &&
      (selectRecord || getHandbackSelection()?.task_id === value.task_id)
    ) {
      showTask(value, kind);
    }
    if (selectRecord && !getCurrentLookup()) setTaskInputValue(value.task_id);
    deps.updateUI();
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
    deps.display(text, detail);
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
      deps.display(notice, value.detail);
      if (store.checked && runEnded(store.task.state)) {
        void onShowMotionHandback(store.task);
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
      deps.display("", detail);
      return;
    }
    if (retry.hidden) {
      deps.display("Cancellation in progress.");
      return;
    }
    deps.display(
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

  async function recoverRelease(task, saved, { recover_execution, after_cancel_release }) {
    const current = () =>
      !isConsoleChanged() &&
      store.original?.original === saved.original &&
      store.task?.task_id === task.task_id &&
      store.task.revision === task.revision;
    await store.motionHandbackRequest?.request;
    if (!current() || retryRelease.hidden) return;
    const headers = after_cancel_release
      ? { "X-After-Cancel-Release": after_cancel_release }
      : undefined;
    const result = await store
      .postOriginalId(`/api/motion/recover-handback/${recover_execution}`, saved.original, headers)
      .catch(() => undefined);
    if (!current()) return;
    const readback = await showMotionHandback(store.task);
    const recovered =
      saved.manual && saved.action === "cancel"
        ? settledOriginal(store.original)
        : readback?.value?.settled === true;
    if (current() && result?.status !== 200 && !recovered) {
      deps.showRunDetail(
        result?.value.detail ?? "Recovery reply unavailable. Check device release.",
      );
    }
  }

  function showMotionHandback(task, refreshing = false, fresh = false, retryReadUntil = 0) {
    if (!runEnded(task.state) || !store.isLinkedRun(task)) {
      handback.hidden = checkHandback.hidden = retryRelease.hidden = true;
      store.setHandbackState("", false);
      return;
    }
    const matches = (other) =>
      other?.task_id === task.task_id &&
      other.revision === task.revision &&
      other.state === task.state;
    const saved = store.original;
    const failure = getRuntimeFailure();
    if (
      !fresh &&
      matches(store.motionHandbackRequest?.task) &&
      store.motionHandbackRequest.saved === saved
    ) {
      return store.motionHandbackRequest.request;
    }
    const stillCurrent = () =>
      matches(store.task) &&
      store.isLinkedRun(store.task) &&
      store.original?.original === saved?.original &&
      store.original?.action === saved?.action &&
      store.motionHandbackRequest?.request === request;

    const explicitCancel = saved?.manual && saved.action === "cancel";
    const cancellationPending = explicitCancel && saved.pending;
    if (store.previousWorldRun()) {
      store.previousWorld.canStart = false;
      deps.updateUI();
    }
    handback.hidden = checkHandback.hidden = false;
    retryRelease.hidden = true;
    if (!refreshing && !store.handbackState) {
      handback.textContent = cancellationPending
        ? "Checking cancellation…"
        : "Checking device release…";
    }

    const request = (async () => {
      let readFailure;
      try {
        let result = await readHandback(task.task_id, fresh, retryReadUntil);
        while (taskServiceBusy(result) && performance.now() + 200 < retryReadUntil) {
          await new Promise((resolve) => setTimeout(resolve, 200));
          if (!stillCurrent() || document.hidden || isConsoleChanged()) return;
          if (performance.now() >= retryReadUntil) break;
          result = await readHandback(task.task_id, true, retryReadUntil);
        }
        if (!stillCurrent()) return;
        if (result.status !== 200) readFailure = result.value?.detail;
        if (
          result.status !== 200 ||
          result.value?.task_id !== task.task_id ||
          result.value.revision !== task.revision
        ) {
          throw Error();
        }
        const { settled, executions } = result.value;
        const originalExecution = originalCancelExecution(task, executions);
        if (saved?.manual && !store.matchesManualHandback(task, result.value, originalExecution)) {
          throw Error();
        }
        const needsOriginal = settled && saved?.original && !saved.pending && !settledOriginal(saved);
        const observedCancel = originalExecution?.cancel;
        const knownCancel = store.task.cancel;
        const wrongNumber =
          knownCancel?.number && observedCancel?.number && knownCancel.number !== observedCancel.number;
        const cancellation = wrongNumber ? undefined : observedCancel;
        const cancelRetry = wrongNumber ? undefined : originalExecution?.cancel_retry;
        const displayedCancellation = cancellation ?? knownCancel;

        if (store.original === saved && explicitCancel) {
          if (
            result.value.revision === task.revision &&
            typeof result.value.previous_world?.can_start === "boolean" &&
            closedCancellation(cancellation) &&
            (!cancelRetry ||
              (closedCancellation(cancelRetry) &&
                BigInt(cancelRetry.number) > BigInt(cancellation.number)))
          ) {
            store.previousWorld = {
              original: saved.original,
              taskId: task.task_id,
              revision: task.revision,
              execution: originalExecution.execution_id,
              cancel: cancellation,
              cancelRetry,
              canStart: result.value.previous_world.can_start,
              runtimeFailure: failure,
            };
          } else if (store.previousWorldRun()) {
            store.previousWorld.canStart = false;
          }
        }

        const historical = store.previousWorldRun();
        if (explicitCancel && displayedCancellation?.number) {
          store.task.cancel = displayedCancellation;
          if (isAcceptedCancellation(displayedCancellation)) retry.hidden = true;
          else if (
            isAcceptedCancellation(knownCancel) &&
            ["pending", "unconfirmed"].includes(displayedCancellation.state)
          ) {
            retry.hidden = false;
          }
        }

        const cancellationConfirmed =
          cancellation?.state === "confirmed" || cancelRetry?.state === "confirmed";
        const cancellationDeclined =
          explicitCancel &&
          !historical &&
          !wrongNumber &&
          result.value.revision === task.revision &&
          cancellation?.denied === true &&
          !cancelRetry;
        const releasedAfterDenial =
          cancellationDeclined && settled && ordinaryHandbackConfirmed(originalExecution);
        const latestCancellation = cancelRetry ?? displayedCancellation;
        const awaitingRegistration =
          !cancelRetry &&
          cancellation?.state === "unconfirmed" &&
          originalExecution?.handback_recovery_status === "ready";

        if (
          cancellationPending &&
          !historical &&
          store.original === saved &&
          latestCancellation?.number &&
          (latestCancellation.state === "pending" || awaitingRegistration)
        ) {
          if (
            store.pendingCancelRefresh?.saved !== saved ||
            !matches(store.pendingCancelRefresh.task) ||
            store.pendingCancelRefresh.number !== latestCancellation.number ||
            (store.pendingCancelRefresh.registrationUntil !== undefined) !== awaitingRegistration
          ) {
            store.pendingCancelRefresh = {
              task,
              saved,
              number: latestCancellation.number,
              registrationUntil: awaitingRegistration
                ? performance.now() + BROWSER_READ_TIMEOUT_MS
                : undefined,
            };
          }
        } else if (store.pendingCancelRefresh?.saved === saved) {
          store.pendingCancelRefresh = undefined;
        }

        const needsRecovery =
          !settled || (cancellationPending && !cancellationConfirmed && !releasedAfterDenial);
        const deviceExecutions = saved?.manual
          ? originalExecution
            ? [originalExecution]
            : []
          : executions;
        const confirmed =
          cancellationConfirmed ||
          (!explicitCancel && deviceExecutions.some(ordinaryHandbackConfirmed));
        const denied = executions.find((item) => item.status === "Acquisition denied");
        const transfer = originalExecution?.transfer;

        if (transfer) {
          handback.textContent = transferText(transfer);
        } else if (releasedAfterDenial) {
          handback.textContent = "Device release confirmed. The requested reset was declined.";
        } else if (settled && confirmed) {
          handback.textContent = explicitCancel
            ? "Cancellation confirmed. Device release confirmed."
            : "Device release confirmed.";
        } else if (cancellationPending) {
          handback.textContent = store.isAcceptedCancellationPending()
            ? "Cancellation in progress."
            : "Cancellation is unconfirmed.";
        } else {
          handback.textContent = settled
            ? denied
              ? "The device denied the skill’s start."
              : "No device operation recorded."
            : "Device release is unconfirmed.";
          if (denied?.evidence) handback.append(document.createElement("br"), denied.evidence);
        }

        const followup = executions.find((item) => item.recovery);
        if (followup) handback.append(document.createElement("br"), recoveryText(followup.recovery));
        if (displayedCancellation?.number) {
          handback.append(document.createElement("br"), cancellationText(displayedCancellation));
        }
        if (cancelRetry) {
          const latest = cancellationRetryRow(cancelRetry);
          handback.append(latest);
          showEarlierCancellationReceipts(task.task_id, originalExecution, latest);
        }

        if (settled === true && cancellationConfirmed && store.original === saved && cancellationPending) {
          retain({ ...saved, pending: false, settled: true });
          store.message = "";
          retry.hidden = true;
        }
        if (releasedAfterDenial && store.original === saved && cancellationPending) {
          retain({ ...saved, pending: false, settled: true, cancelDeclined: true });
          store.message = "";
        }

        const recoveryExecutions = cancellationPending
          ? [wrongNumber ? undefined : originalExecution].filter(Boolean)
          : executions;
        const eligible = recoveryExecutions.find(
          (item) =>
            item.handback_recovery_status === "ready" &&
            typeof item.recover_execution === "string" &&
            (!cancellationPending ||
              typeof item.after_cancel_release === "string" ||
              (cancellationDeclined && item.recover_after_denied_cancel === true)),
        );
        if (needsRecovery && !eligible) {
          const readiness = recoveryExecutions.map(recoveryStatusText).find(Boolean);
          if (readiness) handback.append(document.createElement("br"), readiness);
        }
        retryRelease.hidden = Boolean(historical) || !needsRecovery || !eligible || !saved?.original;
        retryRelease.onclick = retryRelease.hidden
          ? null
          : () => {
              if (
                !store.busy &&
                !store.withdrawing &&
                !isConsoleChanged() &&
                store.original === saved &&
                matches(store.task)
              ) {
                void deps.run(() => recoverRelease(task, saved, eligible));
              }
            };

        const nextState =
          settled && (!cancellationPending || cancellationConfirmed || releasedAfterDenial)
            ? transfer
              ? "transferred"
              : confirmed || releasedAfterDenial
                ? "confirmed"
                : denied
                  ? "denied"
                  : "settled"
            : "unconfirmed";
        if (nextState !== "unconfirmed") {
          store.deviceFeedback = denied ?? originalExecution;
          if (store.message === HANDBACK_REQUIRED) store.message = "";
        }
        const returned = Boolean(
          settled && explicitCancel && [cancellation, cancelRetry].some(returnedToInitialPose),
        );
        store.setHandbackState(nextState, returned);
        checkHandback.hidden = !needsRecovery;
        deps.updateUI();

        if (
          needsOriginal &&
          store.original === saved &&
          (!retryReadUntil || performance.now() < retryReadUntil)
        ) {
          const verified = await store.lookupOriginal(saved.original).catch(() => undefined);
          if (!stillCurrent()) return;
          const recordedBeforeExpiry =
            verified?.status === 422 &&
            verified.value.disposition === "Expired" &&
            store.isLinkedRun(task);
          if (
            store.original === saved &&
            ((verified?.status === 200 && matches(verified.value)) || recordedBeforeExpiry)
          ) {
            retain({ ...saved, settled: true });
          }
        }
        checkHandback.hidden = !needsRecovery && (!needsOriginal || settledOriginal(store.original));
        return result;
      } catch {
        if (stillCurrent()) {
          if (store.previousWorldRun()) store.previousWorld.canStart = false;
          store.setHandbackState("", false);
          handback.textContent = "Device release could not be checked.";
          if (typeof readFailure === "string" && readFailure) {
            handback.append(document.createElement("br"), readFailure);
          }
          if (store.task.cancel?.number) {
            handback.append(document.createElement("br"), cancellationText(store.task.cancel));
          }
          retryRelease.hidden = true;
        }
      } finally {
        if (stillCurrent()) {
          deps.updateUI();
          scheduleRefresh();
        }
      }
    })().finally(() => {
      if (store.motionHandbackRequest?.request === request) {
        store.motionHandbackRequest = undefined;
      }
    });
    store.motionHandbackRequest = { task, saved, request };
    return request;
  }

  const onShowMotionHandback = deps.showMotionHandback ?? showMotionHandback;

  async function requireTaskHandback(starting = false) {
    const task = store.task;
    if (!task) return;
    if (!store.isLinkedRun(task)) {
      throw Error("Check the original request on this target before continuing.");
    }
    const result = await (runEnded(task.state)
      ? onShowMotionHandback(task, false, starting)
      : readHandback(task.task_id, starting));
    if (store.previousWorldRun()) {
      if (
        !store.isLinkedRun(task) ||
        result?.value?.previous_world?.can_start !== true ||
        !store.canStartAfterCancellation()
      ) {
        throw Error("The new simulation cannot start a skill yet.");
      }
      return;
    }
    if (
      !store.isLinkedRun(task) ||
      result?.status !== 200 ||
      result.value.task_id !== task.task_id ||
      result.value.revision !== task.revision ||
      !result.value.settled
    ) {
      throw Error(HANDBACK_REQUIRED);
    }
    if (originalCancelExecution(task, result.value.executions)?.transfer) {
      throw Error("Control transferred to the next skill. Check the receiving task.");
    }
  }

  async function restorePreviousCancellation(saved) {
    const history = saved.previousCancellations ?? [];
    const previous = history.at(-1);
    if (!previous || store.original !== saved || isConsoleChanged()) return;
    if (store.lease) dropLease();
    store.checked = false;
    storeOriginal({
      original: previous.original,
      action: "cancel",
      manual: true,
      pending: true,
      previousCancellations: history.slice(0, -1),
    });
    await deps.findOriginal();
  }

  async function recheckPreviousWorld(saved) {
    const previous = saved.previousCancellations?.at(-1);
    if (!previous) return false;
    const result = await readHandback(previous.taskId, true).catch(() => undefined);
    if (store.original !== saved || isConsoleChanged()) return false;
    const value = result?.value;
    const execution = value?.executions?.find(
      (item) => item.execution_id === previous.execution && item.grant_owner === previous.execution,
    );
    return (
      result?.status === 200 &&
      value.task_id === previous.taskId &&
      value.revision === previous.revision &&
      value.previous_world?.can_start === true &&
      closedCancellation(execution?.cancel) &&
      execution.cancel.number === previous.cancel.number &&
      execution.cancel_retry?.number === previous.cancelRetry?.number
    );
  }

  if (typeof checkHandback?.addEventListener === "function") {
    checkHandback.addEventListener("click", () => {
      if (store.task) void onShowMotionHandback(store.task);
    });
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
    showPreviousCancellations,
    showMotionHandback: onShowMotionHandback,
    requireTaskHandback,
    restorePreviousCancellation,
    recheckPreviousWorld,
  };
}
