/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

import { BROWSER_READ_TIMEOUT_MS, call, isConsoleChanged } from "../api.js";
import {
  cancellationRetryRow,
  cancellationText,
  getRuntimeFailure,
  readHandback,
  recoveryStatusText,
  recoveryText,
  returnedToInitialPose,
  showEarlierCancellationReceipts,
  transferText,
} from "../runtime.js";
import {
  HANDBACK_REQUIRED,
  closedCancellation,
  isAcceptedCancellation,
  ordinaryHandbackConfirmed,
  originalCancelExecution,
  runEnded,
  settledOriginal,
  taskServiceBusy,
} from "./state.js";

export function createHandbackController(store, callbacks) {
  const { handback, checkHandback, retryRelease, retry, previousCancellations } = store.dom;

  function showPreviousCancellations() {
    previousCancellations.replaceChildren(
      ...(store.original?.previousCancellations ?? []).map((saved) => {
        const { taskId, revision, execution, cancel, cancelRetry } = saved;
        const row = document.createElement("li");
        row.textContent = `Previous simulation · Task ${taskId} · Execution ${execution}`;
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

  async function recoverRelease(task, saved, { recover_execution, after_cancel_release }) {
    const current = () =>
      !isConsoleChanged() &&
      store.original?.original === saved.original &&
      store.task?.task_id === task.task_id &&
      store.task.revision === task.revision;
    await store.motionHandbackRequest?.request;
    if (!current() || retryRelease.hidden) return;
    // The provider allocates and retains the follow-up Release under this execution.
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
      callbacks.showRunDetail(
        result?.value.detail ?? "Recovery reply unavailable. Check device release.",
      );
    }
  }

  function showMotionHandback(task, refreshing = false, fresh = false, retryReadUntil = 0) {
    if (!runEnded(task.state) || !store.isLinkedRun(task)) {
      handback.hidden = checkHandback.hidden = retryRelease.hidden = true;
      delete handback.dataset.state;
      delete handback.dataset.returnedToInitialPose;
      return;
    }
    const matches = (other) =>
      other?.task_id === task.task_id &&
      other.revision === task.revision &&
      other.state === task.state;
    const saved = store.original;
    const failure = getRuntimeFailure();
    if (!fresh && matches(store.motionHandbackRequest?.task) && store.motionHandbackRequest.saved === saved) {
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
      callbacks.updateUI();
    }
    handback.hidden = checkHandback.hidden = false;
    retryRelease.hidden = true;
    if (!refreshing && !handback.dataset.state) {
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
          // The original execution can confirm explicit cancellation after the Submit lookup expires.
          callbacks.retain({ ...saved, pending: false, settled: true });
          store.message = "";
          retry.hidden = true;
        }
        if (releasedAfterDenial && store.original === saved && cancellationPending) {
          callbacks.retain({ ...saved, pending: false, settled: true, cancelDeclined: true });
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
                void callbacks.run(() => recoverRelease(task, saved, eligible));
              }
            };

        if (settled && (!cancellationPending || cancellationConfirmed || releasedAfterDenial)) {
          handback.dataset.state = transfer
            ? "transferred"
            : confirmed || releasedAfterDenial
              ? "confirmed"
              : denied
                ? "denied"
                : "settled";
          store.deviceFeedback = denied ?? originalExecution;
          if (store.message === HANDBACK_REQUIRED) store.message = "";
        } else {
          handback.dataset.state = "unconfirmed";
        }
        if (settled && explicitCancel && [cancellation, cancelRetry].some(returnedToInitialPose)) {
          handback.dataset.returnedToInitialPose = "true";
        } else {
          delete handback.dataset.returnedToInitialPose;
        }
        checkHandback.hidden = !needsRecovery;
        callbacks.updateUI();

        if (
          needsOriginal &&
          store.original === saved &&
          (!retryReadUntil || performance.now() < retryReadUntil)
        ) {
          const verified = await store.lookupOriginal(saved.original).catch(() => undefined);
          if (!stillCurrent()) return;
          // The original linked this run before expiry. Its state may have advanced through Task refresh.
          const recordedBeforeExpiry =
            verified?.status === 422 &&
            verified.value.disposition === "Expired" &&
            store.isLinkedRun(task);
          if (
            store.original === saved &&
            ((verified?.status === 200 && matches(verified.value)) || recordedBeforeExpiry)
          ) {
            callbacks.retain({ ...saved, settled: true });
          }
        }
        checkHandback.hidden = !needsRecovery && (!needsOriginal || settledOriginal(store.original));
        return result;
      } catch {
        if (stillCurrent()) {
          if (store.previousWorldRun()) store.previousWorld.canStart = false;
          delete handback.dataset.state;
          delete handback.dataset.returnedToInitialPose;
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
          callbacks.updateUI();
          callbacks.scheduleRefresh();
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

  async function requireTaskHandback(starting = false) {
    const task = store.task;
    if (!task) return;
    if (!store.isLinkedRun(task)) {
      throw Error("Check the original request on this target before continuing.");
    }
    const result = await (runEnded(task.state)
      ? showMotionHandback(task, false, starting)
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
    if (store.lease) callbacks.dropLease();
    store.checked = false;
    callbacks.storeOriginal({
      original: previous.original,
      action: "cancel",
      manual: true,
      pending: true,
      previousCancellations: history.slice(0, -1),
    });
    await callbacks.findOriginal();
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

  checkHandback.addEventListener("click", () => {
    if (store.task) void showMotionHandback(store.task);
  });

  return {
    showPreviousCancellations,
    showMotionHandback,
    requireTaskHandback,
    restorePreviousCancellation,
    recheckPreviousWorld,
  };
}
