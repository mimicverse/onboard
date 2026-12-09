/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

import {
  ACTIVE_TASK_REFRESH_MS,
  BROWSER_READ_TIMEOUT_MS,
  STARTUP_READ_RETRY_MS,
  call,
  consoleFetch,
  consoleInstance,
  decimalId,
  element,
  isConsoleChanged,
  readOriginalRecord,
  setMotionCatalogRevision,
} from "../api.js";
import { services } from "../bus.js";
import {
  checkRuntime,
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
  startingStandConfirmed,
} from "../runtime.js";
import { createHandbackController } from "./handback.js";
import { createSpeedController } from "./speed.js";
import {
  SKILL_STORAGE,
  SkillStore,
  closedCancellation,
  collectSkillDom,
  executionEnded,
  isAcceptedCancellation,
  originalCancelExecution,
  pendingStart,
  pendingVoiceCancellation,
  restoreReleasedRun,
  runEnded,
  settledOriginal,
  validSkillRecord,
  withdrawalRequested,
} from "./state.js";
import { createSwitchController } from "./switching.js";

const UNAVAILABLE_SKILLS = "Skills are unavailable. Check the connection.";

export function initSkillPanel() {
  if (!element("skill-panel")) return;

  let saved;
  try {
    saved = readOriginalRecord(SKILL_STORAGE, validSkillRecord);
  } catch {
    services.hasUnreadableSkillRecord = () => true;
    const status = element("skill-status");
    status.textContent =
      "Cannot read the original skill request in this tab. Check Run history and restore access to the original record before starting another skill.";
    status.hidden = false;
    services.checkMotionBeforeSwitch = async () => {
      throw Error(status.textContent);
    };
    return;
  }

  const dom = collectSkillDom();
  const store = new SkillStore(dom, saved);
  const {
    select,
    warning,
    start,
    cancel,
    commandForm,
    command,
    sendCommand,
    recover,
    retry,
    taskState,
    taskReason,
    status,
    diagnostic,
    handback,
    checkHandback,
    retryRelease,
    stageStatus,
    stageHistory,
    speedAxes,
  } = dom;

  const showRunDetail = (detail) => {
    diagnostic.textContent = detail;
    diagnostic.hidden = !detail;
  };

  const display = (text, detail = "") => {
    store.message = text;
    showRunDetail(detail);
    updateUI();
  };

  const startDeniedMessage = (feedback) =>
    feedback?.evidence
      ? `Robot Control denied the skill's start (${feedback.evidence}).`
      : "Robot Control denied the skill's start. See Run details.";

  let speedCtrl;
  let handbackCtrl;
  let switchCtrl;

  function showStageHistory() {
    const starts = [];
    if (store.original?.manualStart) starts.push(store.original.manualStart);
    stageHistory.replaceChildren(
      ...starts.map((stage) => {
        const row = document.createElement("li");
        const button = document.createElement("button");
        button.type = "button";
        button.className = "secondary";
        button.textContent = stage.velocity
          ? "Check latest speed update"
          : `Check ${store.skillName(stage.skill)}`;
        const outcome = document.createElement("span");
        outcome.textContent =
          stage.disposition === "NotDispatched"
            ? "Request not sent to Skills"
            : stage.execution == null
              ? "Awaiting the original receipt"
              : stage.state
                ? `Execution ${stage.execution} · ${stage.state}`
                : `Execution ${stage.execution}`;
        button.addEventListener("click", async () => {
          const currentOriginal = store.original;
          button.disabled = true;
          try {
            const result = await store.motionRequest(
              "start/original",
              Uint8Array.from(stage.original),
            );
            outcome.textContent =
              result.status === 200
                ? `Execution ${result.value.execution_id} · ${result.value.state}`
                : result.value.detail;
            if (
              result.status === 200 &&
              !speedCtrl.isSending() &&
              stage.zero &&
              !stage.pending &&
              store.original === currentOriginal &&
              currentOriginal?.manualStart === stage &&
              result.value.execution_id === stage.execution &&
              stage.state !== result.value.state &&
              executionEnded(result.value.state)
            ) {
              speedCtrl.settleStage(currentOriginal, stage.execution, result.value.state);
            }
          } catch {
            outcome.textContent = "The original skill start is unavailable.";
          } finally {
            button.disabled = false;
          }
        });
        row.append(button, " ", outcome);
        return row;
      }),
    );
  }

  function storeOriginal(value) {
    const history = store.original?.previousCancellations;
    sessionStorage.setItem(SKILL_STORAGE, JSON.stringify(value));
    store.original = value;
    if (value.previousCancellations !== history) handbackCtrl.showPreviousCancellations();
    showStageHistory();
  }

  function retain(value) {
    const history = store.original?.previousCancellations ?? [];
    const previous = store.previousWorldRun();
    if (previous && value.original !== previous.original) {
      const { original, taskId, revision, execution, cancel: firstCancel, cancelRetry } = previous;
      value.previousCancellations = [
        ...history,
        { original, taskId, revision, execution, cancel: firstCancel, cancelRetry },
      ];
    } else if (history.length) {
      value.previousCancellations = history;
    }
    if (!value.instance && value.original && value.original !== store.original?.original) {
      value.instance = consoleInstance;
    }
    storeOriginal(value);
  }

  function dropLease() {
    if (store.lease) clearTimeout(store.lease.timer);
    store.lease = undefined;
    store.support = undefined;
    store.deviceFeedback = undefined;
    speedCtrl.setFocusTarget(undefined);
    updateUI();
  }

  function startHeartbeats(response) {
    const owned = { token: response.session };
    store.lease = owned;
    const beat = async () => {
      if (store.lease !== owned) return;
      try {
        const result = await store.motionRequest("pulse", "");
        if (result.status !== 200) throw Error();
      } catch {
        if (store.lease === owned) {
          dropLease();
          display(
            "Connection lost. Check the original request and confirm device release in Run details.",
          );
        }
        return;
      }
      if (store.lease === owned) owned.timer = setTimeout(beat, response.heartbeat_ms);
    };
    owned.timer = setTimeout(beat, response.heartbeat_ms);
  }

  function leaveMotion() {
    const next = store.switching?.next?.original ?? store.original?.successor?.next?.original;
    store.switching = undefined;
    if (store.preparing) store.preparing.cancelled = true;
    if (store.original?.action === "prepare" && store.original.turn && !store.original.original) {
      retain({ ...store.original, action: "cancel_prepare" });
    }
    if (!store.lease || !store.original?.original) return;
    // Keepalive is best effort. The Console also withdraws this exact ID on idle.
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
      return;
    }
    const owned = store.lease;
    const failure = getRuntimeFailure();
    const execution = selected.executions[0];
    let action;
    try {
      const result = await readHandback(selected.task_id);
      if (
        result.status === 200 &&
        result.value.task_id === selected.task_id &&
        result.value.revision === selected.revision
      ) {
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
      return;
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
    updateUI();
  }

  function runSummary() {
    const { switching, withdrawing, original, task, deviceFeedback, support, message, busy } = store;
    if (switching && !skillServiceAvailable()) {
      return "Skill Runtime disconnected. Check the pending switch in Run details.";
    }
    if (switching) return switching.message;
    if (withdrawing) {
      if (pendingVoiceCancellation(original)) return "Checking voice cancellation…";
      return task?.cancel?.denied ? "Checking device release…" : "Cancelling skill…";
    }
    if (store.isTaskStateUnconfirmed()) {
      const condition = skillServiceAvailable()
        ? "Could not refresh the task."
        : "Lost connection to Skill Runtime.";
      return `${condition} Task ${task.task_id} was last reported as ${task.state}.`;
    }
    if (store.isAcceptedCancellationPending()) return "Cancellation in progress.";
    const unconfirmedStop = store.isStopPending() && runEnded(task?.state);
    if (message && !unconfirmedStop) return message;
    if (busy) return "Checking the run…";
    if (task?.state === "Active") {
      if (deviceFeedback?.status === "Acquisition denied") return startDeniedMessage(deviceFeedback);
      if (deviceFeedback?.release_recorded) {
        switch (deviceFeedback.status) {
          case "Handback confirmed":
            return "Device released. Waiting for the run to finish.";
          case "Handback unconfirmed":
            return "Device release is unconfirmed. See Run details.";
          default:
            return "Waiting for device release…";
        }
      }
      if (support) {
        const current = store.skillName(original.skill);
        if (support.phase === "AwaitingMotion") return `Waiting for ${current} to start.`;
        if (support.phase === "Supporting") {
          const velocity = support.last_adoption?.commanded_velocity;
          return speedAxes.every(({ field }) => velocity?.[field] === 0)
            ? "Zero velocity applied."
            : "Support control active.";
        }
        return `Running ${current}.`;
      }
      return original?.manual
        ? "Waiting for device feedback. Cancel the skill if needed."
        : "Run in progress.";
    }
    if (!task) return "";
    if (task.cancel?.denied && original?.action === "cancel") {
      const reason = task.cancel.evidence || "Robot Control declined the request";
      if (original.cancelDeclined) return "Device released.";
      const next = retryRelease.hidden
        ? "Check device release in Run details."
        : "Retry device release in Run details.";
      return `Reset declined (${reason}). ${next}`;
    }
    const cancelled = original?.action === "cancel" && !store.isStopPending();
    if (!unconfirmedStop && !cancelled && handback.dataset.state === "denied") {
      return startDeniedMessage(deviceFeedback);
    }
    if (handback.dataset.state === "transferred") return "Control transferred to the next skill.";
    const result = {
      Succeeded: "Run complete.",
      Interrupted: cancelled ? "Skill cancelled." : "Run interrupted.",
      TimedOut: "Run timed out.",
    }[task.state];
    if (!result) return "";
    if (unconfirmedStop && original.manual && original.action === "cancel") {
      const next = retryRelease.hidden
        ? "Check the original request in Run details."
        : "Retry device release in Run details.";
      return `${result} Cancellation is unconfirmed. ${next}`;
    }
    const release =
      handback.dataset.state === "confirmed"
        ? checkHandback.hidden || unconfirmedStop
          ? "Device released."
          : "Device released. Check the original request in Run details."
        : !retryRelease.hidden
          ? "Device release is unconfirmed. Retry device release in Run details."
          : checkHandback.hidden
            ? ""
            : "Check device release in Run details.";
    const request = unconfirmedStop
      ? handback.dataset.state === "confirmed" && !retryRelease.hidden
        ? "Cancellation is unconfirmed. Retry device release in Run details."
        : "Cancellation is unconfirmed. Check the original request in Run details."
      : "";
    let switchFailure;
    if (task.state === "Interrupted" && original?.fromExecution && original.action === "submit") {
      switchFailure = deviceFeedback?.preparation_denied ?? task.reason;
    }
    return [
      result,
      switchFailure,
      release,
      handback.dataset.returnedToStand === "true" && startingStandConfirmed,
      request,
    ]
      .filter(Boolean)
      .join(" ");
  }

  function updateUI() {
    const { original, task, switching, preparing, withdrawing, busy, restoringRun, checked, lease } =
      store;
    const sendingSpeed = speedCtrl.isSending();
    const idleResetBusy = services.isIdleResetBusy();
    const selected = store.catalog.get(select.value);
    warning.textContent = selected?.warning ?? "";
    warning.hidden = !warning.textContent;

    const previous = store.previousWorldRun();
    const pending = previous ? !store.canStartAfterCancellation() : original?.pending;
    const active = task?.state === "Active";
    const canCancelReleased =
      original?.manual &&
      ["submit", "withdraw"].includes(original.action) &&
      store.isLinkedRun(task) &&
      runEnded(task.state);
    const retainedSwitch = store.hasRetainedSwitch();

    select.disabled =
      restoringRun ||
      idleResetBusy ||
      busy ||
      sendingSpeed ||
      withdrawing ||
      Boolean(switching) ||
      retainedSwitch ||
      !checked ||
      Boolean(pending) ||
      (active && !dom.simulation) ||
      !select.options.length;

    const switchable = store.canSwitchTo(select.value, Boolean(speedCtrl.activeSpeedScope()));
    const transferred =
      !previous && store.isLinkedRun(task) && handback.dataset.state === "transferred";
    const awaitingRelease =
      transferred ||
      (canCancelReleased &&
        !previous &&
        (!handback.dataset.state || handback.dataset.state === "unconfirmed"));
    const waitingForReset = services.resetBlocksStart();

    start.disabled =
      waitingForReset ||
      awaitingRelease ||
      select.disabled ||
      !store.supports(select.value, "start") ||
      !skillServiceAvailable() ||
      (active ? !switchable : Boolean(lease));
    start.title =
      active && dom.simulation && select.value !== original?.skill
        ? "Switch to the selected skill"
        : "Start the selected skill";

    command.disabled = sendCommand.disabled =
      restoringRun ||
      waitingForReset ||
      busy ||
      withdrawing ||
      Boolean(switching) ||
      retainedSwitch ||
      awaitingRelease ||
      !checked ||
      Boolean(pending) ||
      active ||
      Boolean(lease) ||
      !select.options.length ||
      !skillServiceAvailable();

    cancel.disabled =
      (Boolean(previous) && !preparing) ||
      withdrawing ||
      store.isAcceptedCancellationPending() ||
      (preparing
        ? preparing.cancelled
        : !original || (checked && !active && !pending && !canCancelReleased));
    if (canCancelReleased && !active && !pending && !preparing) {
      cancel.disabled ||=
        handback.dataset.returnedToStand === "true" ||
        handback.dataset.state === "denied" ||
        transferred;
    }
    if (switching) cancel.disabled = Boolean(switching.resetting);
    const awaitingOriginal =
      original?.manual && !original.pending && !settledOriginal(original) && !store.isLinkedRun(task);
    cancel.disabled ||= isConsoleChanged() || idleResetBusy || Boolean(awaitingOriginal || retainedSwitch);

    if (services.hasResetPanel()) {
      const owned = Boolean(
        awaitingOriginal ||
          retainedSwitch ||
          switching ||
          preparing ||
          withdrawing ||
          active ||
          pending ||
          awaitingRelease,
      );
      const linkedOwner =
        original?.manual &&
        ["submit", "cancel"].includes(original.action) &&
        store.isLinkedRun(task);
      const canResetOwner =
        !preparing &&
        !awaitingOriginal &&
        !retainedSwitch &&
        !withdrawing &&
        !switching?.resetting &&
        Boolean(switching || linkedOwner);
      services.updateIdleReset(owned, canResetOwner);
    }

    checkHandback.disabled = busy || withdrawing;
    retryRelease.disabled = busy || withdrawing || !original?.original;
    taskState.hidden = !task;
    if (!task) handback.hidden = checkHandback.hidden = retryRelease.hidden = true;
    taskState.textContent = task
      ? `Task ${task.task_id} · ${task.state}${store.isTaskStateUnconfirmed() ? " (last known)" : ""}`
      : "";
    taskReason.textContent = task?.reason ?? "";
    taskReason.hidden = !task?.reason;

    let summary = runSummary();
    if (
      original?.action === "submit" &&
      original.switchFailure &&
      store.isLinkedRun(task) &&
      !switching &&
      !busy &&
      !withdrawing
    ) {
      const { skill, taskId, reason } = original.switchFailure;
      const target =
        taskId == null ? store.skillName(skill) : `${store.skillName(skill)} (Task ${taskId})`;
      const prior = summary ? ` Task ${task.task_id} · ${summary}` : "";
      summary = `${target} could not start${reason ? ` (${reason})` : ""}.${prior}`;
    }
    if (status.textContent !== summary) status.textContent = summary;
    status.hidden = !summary;

    const voiceTicket =
      store.voiceFeedback && store.voiceFeedback.original === original?.original
        ? store.voiceFeedback.ticket
        : original?.turn;
    if (voiceTicket) services.showVoiceExecution(voiceTicket, taskState.textContent, summary);

    recover.disabled = busy || sendingSpeed || withdrawing || !original;
    retry.disabled =
      Boolean(previous) ||
      busy ||
      sendingSpeed ||
      withdrawing ||
      store.isAcceptedCancellationPending() ||
      (original?.manual &&
        !lease &&
        !withdrawalRequested(original) &&
        !pendingVoiceCancellation(original));
    if (switching) {
      retry.hidden = !switching.retryable;
      retry.disabled =
        !switching.retryable ||
        switching.cancelled ||
        busy ||
        !lease ||
        !skillServiceAvailable();
    } else if (
      previous ||
      original?.successor ||
      (original?.action === "cancel" && task?.cancel?.denied)
    ) {
      retry.hidden = true;
      retry.disabled = true;
    }
    speedCtrl.render();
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
    if (selected?.state !== "Active" && !readPendingCancel() && !waitingForNewWorld()) return;

    store.refreshTimer = setTimeout(async () => {
      if (store.task !== selected) return;
      if (selected.state !== "Active") {
        if (!readPendingCancel() && !waitingForNewWorld()) return;
        if (!store.busy && !store.withdrawing && store.checked) {
          await handbackCtrl.showMotionHandback(selected, true);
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
        !speedCtrl.isSending() &&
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
        if (!store.busy && !speedCtrl.isSending() && store.original?.manual) {
          store.support = undefined;
          store.deviceFeedback = undefined;
          stageStatus.textContent = "Device support is unconfirmed.";
        }
        updateUI();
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
      void handbackCtrl.showMotionHandback(value);
    }
    store.checked = true;
    if (
      !getCurrentLookup() &&
      (selectRecord || getHandbackSelection()?.task_id === value.task_id)
    ) {
      showTask(value, kind);
    }
    if (selectRecord && !getCurrentLookup()) setTaskInputValue(value.task_id);
    updateUI();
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
    display(text, detail);
  }

  function settleClosedOriginal({ status: code, value }) {
    if (code !== 422) return false;
    if (value.disposition === "Expired") {
      store.checked = store.isLinkedRun(store.task);
      const notice = store.isStopPending()
        ? "Cancellation is unconfirmed. The original request can no longer be checked."
        : store.checked
          ? ""
          : "The original request expired. Its run outcome is unconfirmed.";
      display(notice, value.detail);
      if (store.checked && runEnded(store.task.state)) {
        void handbackCtrl.showMotionHandback(store.task);
      }
      return true;
    }
    if (
      store.original?.action === "cancel" &&
      store.original.manual &&
      (store.isLinkedRun(store.task) || store.original.manualStart?.execution)
    ) {
      return false;
    }
    if (value.disposition === "Cancelled") {
      settleNoTask("Skill cancelled before it started.", undefined, true);
      return true;
    }
    if (
      ["NotAdmitted", "CapacityUnavailable", "InvalidRequest", "ReleaseMismatch"].includes(
        value.disposition,
      )
    ) {
      settleNoTask("The skill could not start. See Run details for the reason.", value.detail);
      return true;
    }
    return false;
  }

  function showUncertain(currentSaved, detail) {
    if (store.original !== currentSaved) return;
    retry.hidden = Boolean(store.previousWorldRun()) || store.isAcceptedCancellationPending();
    if (store.previousWorldRun()) {
      display("", detail);
      return;
    }
    if (retry.hidden) {
      display("Cancellation in progress.");
      return;
    }
    display(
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
    rememberWithdrawal("cancel", currentSaved.cancelTurn);
    setSkillTask({ ...task, cancel: cancelReceipt }, "submission");
    if (runEnded(task.state)) await handbackCtrl.showMotionHandback(store.task);
    else showUncertain(store.original);
    return true;
  }

  async function findOriginal() {
    if (store.hasRetainedSwitch()) return switchCtrl.readRetainedSwitch();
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
        showRunDetail(
          result?.value.detail ?? "The original request is unavailable at this target.",
        );
      }
      return;
    }
    if (!currentSaved.original && currentSaved.turn) {
      const result = await recoverVoicePrepare(currentSaved);
      if (store.original !== currentSaved) return;
      if (result.status === 200) {
        const withdrawal = currentSaved.action === "cancel_prepare";
        retain({
          ...result.value,
          turn: currentSaved.turn,
          action: withdrawal ? "withdraw" : "submit",
          pending: true,
          checkPreviousWorld: currentSaved.checkPreviousWorld,
        });
        if (!withdrawal && result.value.manual && result.value.session && !store.lease) {
          startHeartbeats(result.value);
        }
        if (withdrawal) await sendOriginal();
        else await findOriginal();
        return;
      }
      if (result.status === 404) {
        if (currentSaved.checkPreviousWorld) {
          await handbackCtrl.restorePreviousCancellation(currentSaved);
        } else {
          settleNoTask("This voice request did not start a run.");
        }
      } else {
        display(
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
        speedCtrl.settleStage(currentSaved, query.value.execution_id, state);
        return findOriginal();
      }
      stageMessage = query?.value.detail ?? "The original skill start could not be checked.";
    }
    store.checked = store.isLinkedRun(store.task);
    updateUI();
    let result;
    try {
      result = await store.lookupOriginal(currentSaved.original);
    } catch {
      showUncertain(currentSaved);
      return;
    }
    if (store.original !== currentSaved || isConsoleChanged()) return;
    if (result.status === 200) {
      if (pendingVoiceCancellation(currentSaved)) {
        const task = result.value;
        store.linkSubmission(task);
        if (await readVoiceCancellation(task, currentSaved)) return;
        if (store.original !== currentSaved || isConsoleChanged()) return;
        setSkillTask(task, "submission", element("result").hidden);
        showUncertain(currentSaved);
      } else if (
        currentSaved.action === "cancel" &&
        currentSaved.manual &&
        result.value.executions.length
      ) {
        const selected = result.value;
        setSkillTask(selected, "submission", element("result").hidden);
        const readback = await handbackCtrl.showMotionHandback(selected);
        if (store.original !== currentSaved || isConsoleChanged()) return;
        const execution = originalCancelExecution(selected, readback?.value?.executions);
        showUncertain(currentSaved, execution?.cancel_retry?.evidence ?? execution?.cancel?.evidence);
      } else if (withdrawalRequested(currentSaved) && result.value.state === "Active") {
        setSkillTask(result.value, "submission", element("result").hidden);
        showUncertain(currentSaved);
      } else {
        settleTask(result.value, currentSaved.action === "submit" || element("result").hidden);
        if (stageMessage && result.value.state === "Active") {
          display(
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
      await handbackCtrl.restorePreviousCancellation(currentSaved);
    } else if (!settleClosedOriginal(result)) {
      showUncertain(currentSaved);
    }
  }

  async function sendOriginal(allowed = () => true, firstReply) {
    let currentSaved = store.original;
    const withdrawal = withdrawalRequested(currentSaved);
    const startingAfterCancellation = !withdrawal && currentSaved.checkPreviousWorld;
    if (startingAfterCancellation) {
      const authorized = await handbackCtrl.recheckPreviousWorld(currentSaved);
      if (store.original !== currentSaved || isConsoleChanged()) return;
      if (!authorized || document.hidden || !allowed()) {
        await handbackCtrl.restorePreviousCancellation(currentSaved);
        display("The new simulation cannot start a skill yet.");
        return;
      }
      // After sending, recovery must follow the original request even if the
      // adopted skill has already taken Control out of Standby.
      retain({ ...currentSaved, checkPreviousWorld: false });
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
            ? await store.motionRequest("submit", Uint8Array.from(body), undefined, undefined, voiceTurn)
            : await store.postOriginalId(
                `/api/motion/${currentSaved.action}`,
                body,
                voiceTurn ? { "X-Voice-Turn": voiceTurn } : {},
              ));
        firstReply = undefined;
        if (withdrawal && currentSaved.cancelTurn && result.headers.get("X-Voice-Cancel") !== "accepted") {
          if (store.original === currentSaved && !isConsoleChanged()) await findOriginal();
          return;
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
        showUncertain(currentSaved);
      }
      return;
    }
    if (store.original !== currentSaved || isConsoleChanged()) return;
    if (!withdrawal && result.status === 409 && result.value.disposition === "NotDispatched") {
      if (startingAfterCancellation) {
        await handbackCtrl.restorePreviousCancellation(currentSaved);
        display(result.value.detail);
      } else {
        settleNoTask(result.value.detail, undefined, true);
      }
      return;
    }
    if (result.status === 200) {
      if (!withdrawal) {
        await findOriginal();
      } else if (result.value.disposition === "PreventedAdmission") {
        settleNoTask("Skill cancelled before it started.", undefined, true);
      } else if (
        manualCancel &&
        result.value.executions.length &&
        (!["confirmed", "no_device"].includes(result.value.cancel?.state) ||
          !runEnded(result.value.state))
      ) {
        setSkillTask(result.value, "submission", element("result").hidden);
        showUncertain(currentSaved, result.value.cancel?.evidence);
      } else {
        settleTask(result.value, element("result").hidden);
      }
      // An explicit cancellation can add a device receipt without changing the terminal Task.
      if (manualCancel && runEnded(store.task?.state)) {
        void handbackCtrl.showMotionHandback(store.task);
      }
      return;
    }
    if (settleClosedOriginal(result)) return;
    if (!withdrawal && result.status === 422 && result.value.disposition === "Conflict") {
      await findOriginal();
      return;
    }
    if (withdrawal && currentSaved.cancelTurn) await findOriginal();
    else showUncertain(currentSaved, result.value.detail);
  }

  async function sendStage(focusMode, initialSpeedAttempt = false) {
    const currentSaved = store.original;
    const stage = pendingStart(currentSaved);
    if (!store.lease || currentSaved.action !== "submit" || !stage) return undefined;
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
      if (store.original === currentSaved) showUncertain(currentSaved);
      return undefined;
    }
    if (store.original !== currentSaved) return undefined;
    if (!stage.velocity && result.status === 409 && result.value.disposition === "NotDispatched") {
      retry.hidden = !store.lease;
      display(result.value.detail);
      return undefined;
    }
    if (
      initialSpeedAttempt &&
      stage.velocity &&
      !stage.zero &&
      result.status === 429 &&
      result.value?.disposition === "NotDispatched"
    ) {
      retain({
        ...currentSaved,
        manualStart: { ...stage, pending: false, disposition: "NotDispatched" },
      });
      speedCtrl.setSpeedStatus(result.value.detail);
      return "NotDispatched";
    }
    if (result.status === 200) {
      if (store.support?.walk_control && store.support.mode !== store.controlMode(stage.skill)) {
        store.support = undefined;
      }
      if (focusMode) speedCtrl.setFocusTarget({ skill: focusMode, lease: store.lease });
      speedCtrl.settleStage(currentSaved, result.value.execution_id);
      if (stage.velocity && store.task?.state === "Active") void readSupport(store.task);
      else await findOriginal();
    } else {
      display(
        stage.velocity
          ? "The speed update is unconfirmed. Check the original request in Run details."
          : "The skill start is unconfirmed. Check the original request in Run details.",
        result.value.detail,
      );
      await findOriginal();
    }
    return undefined;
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
        return;
      }
      if (!allowed()) {
        await withdraw("withdraw");
        return;
      }
      if (result.status !== 200) {
        display("The skill could not start. See Run details for the reason.", result.value.detail);
        return;
      }
      retain({ ...currentSaved, manualStart: { ...result.value, skill, pending: true } });
      await sendStage(skill);
    } finally {
      store.completing = false;
    }
  }

  async function prepare(skill, manual = false, allowed = () => true, fromExecution) {
    store.preparing = { cancelled: false };
    updateUI();
    const result = await store.motionRequest("prepare", skill, "text/plain");
    // The plain Prepare reaches the same Task service as the preflight.
    if (result.status === 503) reportRuntimeUnavailable();
    const cancelled = store.preparing.cancelled;
    store.preparing = undefined;
    if (cancelled || !allowed()) return;
    if (result.status !== 200 || (manual && result.value.manual !== true)) {
      display("The skill could not start. See Run details for the reason.", result.value.detail);
      return;
    }
    const { original: id, request, manual: owned } = result.value;
    retain({
      original: id,
      request,
      action: "submit",
      pending: true,
      fromExecution,
      ...(store.previousWorldRun() ? { checkPreviousWorld: true } : {}),
      ...(owned ? { manual: true, skill } : {}),
    });
    if (owned) startHeartbeats(result.value);
    store.task = undefined;
    updateUI();
    await sendOriginal(allowed);
    if (owned && allowed()) await prepareStage(skill, allowed);
  }

  function rememberWithdrawal(kind, voiceTurn) {
    if (store.lease) dropLease();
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
      retain({ ...store.original, action: kind, pending: true, cancelTurn: voiceTurn });
    }
    updateUI();
  }

  async function sendWithdrawal(kind) {
    rememberWithdrawal(kind);
    await sendOriginal();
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
    updateUI();
    const result = await store
      .postOriginalId("/api/motion/cancel", id, { "X-Voice-Turn": turn })
      .catch(() => undefined);
    if (!current()) return;
    const authority = result?.headers.get("X-Voice-Cancel");
    if (authority === "accepted") {
      rememberWithdrawal("cancel", turn);
      await sendOriginal(undefined, result);
      return;
    }
    if (authority === "rejected" && !retrying) {
      retainVoiceCancellationTurn(undefined);
      display("Voice cancellation was rejected.", result.value?.detail);
      return;
    }
    // A lost reply may have passed authorization. Read the same original before any explicit retry.
    const currentSaved = store.original;
    await findOriginal();
    if (store.original === currentSaved && current() && authority === "rejected") {
      retry.hidden = true;
      display(
        "The original voice cancellation is unconfirmed. Use Cancel skill if needed.",
        result.value?.detail,
      );
    }
  }

  async function withdraw(kind = "cancel", voiceTurn) {
    if (store.preparing) {
      store.preparing.cancelled = true;
      display("Skill cancelled before it started.");
      updateUI();
      return;
    }
    if (!store.original?.original && store.original?.turn) {
      if (store.withdrawing) return;
      store.withdrawing = true;
      retain({ ...store.original, action: "cancel_prepare" });
      updateUI();
      try {
        await store.cancelVoiceRelay?.().catch(() => {});
        if (!store.busy) await findOriginal();
      } finally {
        store.withdrawing = false;
        updateUI();
      }
      return;
    }
    if (!store.original || store.withdrawing || store.previousWorldRun()) return;
    store.withdrawing = true;
    try {
      if (voiceTurn) await sendVoiceCancellation(voiceTurn);
      else await sendWithdrawal(kind);
    } finally {
      store.withdrawing = false;
      updateUI();
    }
  }

  async function run(operation) {
    store.busy = true;
    retry.hidden = true;
    display("");
    try {
      await operation();
    } catch {
      if (!store.preparing?.cancelled) display("Could not start or check the skill run.");
    } finally {
      store.preparing = undefined;
      store.busy = false;
      updateUI();
      if (!pendingStart(store.original)) void speedCtrl.sendSpeed();
    }
  }

  const startMotion = (operation) =>
    run(async () => {
      if (store.task) {
        store.preparing = { cancelled: false };
        updateUI();
        try {
          await handbackCtrl.requireTaskHandback(true);
        } catch (error) {
          if (!store.preparing.cancelled) display(error.message);
          return;
        }
        if (store.preparing.cancelled) return;
        store.preparing = undefined;
      }
      if (!document.hidden && skillServiceAvailable() && !services.resetBlocksStart()) {
        await operation();
      }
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
    updateUI();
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
          setSkillTask(result.value, "task");
        }
        if (runEnded(store.task.state)) {
          const observed = await handbackCtrl.showMotionHandback(store.task, true, true, deadline);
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
      if (current()) display("Reset is waiting for the current skill to release control.");
    } catch (error) {
      if (current()) display("Could not verify the current skill before reset.", error.message);
    } finally {
      store.withdrawing = false;
      updateUI();
    }
  }

  function runVoiceSkill(turn, current, cancelVoice) {
    const available = () => current() && !isConsoleChanged() && !services.controlInUse();
    if (sendCommand.disabled || !available()) return undefined;
    return startMotion(async () => {
      if (!available()) return;
      store.cancelVoiceRelay = cancelVoice;
      retain({
        turn,
        action: "prepare",
        pending: true,
        ...(store.previousWorldRun() ? { checkPreviousWorld: true } : {}),
      });
      store.task = undefined;
      updateUI();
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
        if (store.original?.turn === turn) await findOriginal();
        return;
      }
      if (!available()) {
        retain({ ...intended, action: "cancel_prepare" });
        await findOriginal();
        return;
      }
      if (result?.status !== 200) {
        if (result?.status === 503) void checkRuntime();
        display(
          "The voice request is unconfirmed. Check the original request in Run details.",
          result?.value.detail,
        );
        return;
      }
      retain({
        ...result.value,
        turn,
        action: "submit",
        pending: true,
        checkPreviousWorld: intended.checkPreviousWorld,
      });
      if (result.value.manual && !result.value.session) {
        await findOriginal();
        return;
      }
      if (result.value.manual) startHeartbeats(result.value);
      await sendOriginal(available);
      if (result.value.manual && store.original?.turn === turn && store.original.action === "submit") {
        if (available()) await prepareStage(result.value.skill, available);
        else await withdraw("withdraw");
      }
    });
  }

  // Instantiate sub-controllers cleanly.
  speedCtrl = createSpeedController(store, {
    updateUI,
    display,
    showRunDetail,
    sendStage,
    retain,
  });

  handbackCtrl = createHandbackController(store, {
    updateUI,
    scheduleRefresh,
    display,
    showRunDetail,
    retain,
    storeOriginal,
    run,
    findOriginal,
    dropLease,
  });

  switchCtrl = createSwitchController(store, {
    updateUI,
    display,
    showRunDetail,
    retain,
    setSkillTask,
    findOriginal,
    discardSpeedInput: (discardZero) => speedCtrl.discardSpeedInput(discardZero),
    dropLease,
  });

  // Register public service hooks on the explicit bus.
  services.updateSkillActions = updateUI;
  services.checkMotionBeforeSwitch = async () => {
    if (
      store.switching ||
      store.hasRetainedSwitch() ||
      store.busy ||
      speedCtrl.isSending() ||
      store.withdrawing ||
      store.preparing ||
      !store.checked ||
      store.original?.pending ||
      (pendingStart(store.original) && !settledOriginal(store.original))
    ) {
      throw Error("Check the original request in Run details or cancel the skill before switching.");
    }
    await handbackCtrl.requireTaskHandback();
  };
  services.finishWorldReset = (ticket) => {
    if (
      !ticket.run ||
      store.original?.original !== ticket.run ||
      store.original.instance !== consoleInstance
    ) {
      return;
    }
    // This receipt ends the local run selection. Its original Task and
    // cancellation receipts remain available independently in Run details.
    store.pendingCancelRefresh = undefined;
    settleNoTask("Ready.", undefined, true);
    retain({ ...store.original, worldReset: ticket.number });
  };
  services.resetOwnedSkill = (target) =>
    store.switching
      ? switchCtrl.endSwitch(store.switching, () => resetCurrentRun(target))
      : resetCurrentRun(target);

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
    const scope = speedCtrl.activeSpeedScope();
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
      return readSupport(store.task);
    }
    if (
      motion.kind === "cancel" &&
      !cancel.disabled &&
      !store.switching &&
      (!pendingVoiceCancellation(store.original) || store.original.cancelTurn === turn)
    ) {
      store.voiceFeedback = { ticket: turn, original: store.original.original };
      return withdraw("cancel", turn);
    }
    const scope = speedCtrl.activeSpeedScope();
    if (
      store.switching ||
      !scope ||
      scope !== context.scope ||
      !speedCtrl.canAdjustSpeed() ||
      !document.hasFocus()
    ) {
      return undefined;
    }
    const zero = motion.kind === "stop";
    if (!zero && motion.kind !== "set_velocity") return undefined;
    const target = {};
    for (const { field, targetField } of speedAxes) {
      const raw = zero ? 0 : motion.target?.[targetField];
      if (!Number.isSafeInteger(raw) || Math.round(speedCtrl.clampSpeed(field, raw / 1000) * 1000) !== raw) {
        return undefined;
      }
      target[field] = raw / 1000;
    }
    store.voiceFeedback = { ticket: turn, original: store.original.original };
    return speedCtrl.enqueueSpeed(scope, target, zero, turn);
  };

  // DOM & lifecycle event listeners.
  window.addEventListener("pagehide", leaveMotion);
  document.addEventListener("visibilitychange", () => {
    if (document.hidden) leaveMotion();
    else if (store.pendingCancelRefresh) scheduleRefresh();
    else if (
      store.isManualCancellationPending() &&
      !store.withdrawing &&
      !store.busy &&
      !isConsoleChanged()
    ) {
      void run(findOriginal);
    }
  });

  select.addEventListener("change", updateUI);
  start.addEventListener("click", () => {
    if (start.disabled) return;
    speedCtrl.setFocusTarget(undefined);
    const skill = select.value;
    if (store.task?.state === "Active") {
      void switchCtrl.switchSkill(skill);
      return;
    }
    void startMotion(() => prepare(skill, store.manualActions.has(skill)));
  });

  commandForm.addEventListener("submit", (event) => {
    event.preventDefault();
    if (sendCommand.disabled) return;
    const text = command.value.trim();
    const options = [...select.options];
    const names = options.filter((option) => option.text.toLowerCase() === text.toLowerCase());
    const skill =
      options.find((option) => option.value === text) ?? (names.length === 1 ? names[0] : undefined);
    if (!skill) {
      display("Enter the name or ID of a configured skill.");
      return;
    }
    select.value = skill.value;
    const manual = store.manualActions.has(skill.value);
    if (!sendCommand.disabled) void startMotion(() => prepare(skill.value, manual));
  });

  cancel.addEventListener("click", () => {
    if (!cancel.disabled) {
      void (store.switching ? switchCtrl.endSwitch(store.switching, () => withdraw()) : withdraw());
    }
  });

  recover.addEventListener("click", () =>
    void run(async () => {
      if (store.switching) {
        const intent = store.switching;
        if (!intent.next) {
          showRunDetail("The next request has no confirmed number yet.");
          return;
        }
        if (!(await switchCtrl.observeSwitch(intent)) && store.switching === intent) {
          const result = intent.stage
            ? await store.motionRequest("start/original", Uint8Array.from(intent.stage.original))
            : await store.lookupOriginal(intent.next.original);
          showRunDetail(
            result.value.detail ??
              `Next task ${intent.taskId ?? "pending"} · ${result.value.state ?? "pending"}`,
          );
        }
      } else {
        await findOriginal();
      }
    }),
  );

  retry.addEventListener("click", async () => {
    if (retry.disabled) return;
    if (store.switching) {
      if (store.switching.retryable && !store.switching.cancelled) {
        await switchCtrl.dispatchSwitch(store.switching);
      }
      return;
    }
    if (store.original?.successor) return;
    if (pendingVoiceCancellation(store.original)) {
      return withdraw("cancel", store.original.cancelTurn);
    }
    if (withdrawalRequested(store.original)) {
      return withdraw(store.original.action, store.original.cancelTurn);
    }
    await run(async () => {
      if (pendingStart(store.original)) await sendStage();
      else {
        await sendOriginal();
        if (store.original?.manual) await prepareStage(store.original.skill);
      }
    });
  });

  if (
    store.original?.pending ||
    pendingStart(store.original) ||
    pendingVoiceCancellation(store.original)
  ) {
    display("Check the original request in Run details.");
  }
  handbackCtrl.showPreviousCancellations();
  updateUI();

  async function loadActions() {
    let result;
    let retryLoad;
    try {
      result = await call("/api/motion/actions", {
        signal: AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS),
      });
      retryLoad = result.status === 503;
    } catch (error) {
      retryLoad =
        error instanceof TypeError || error.name === "TimeoutError" || error.name === "AbortError";
    }
    if (result?.status === 200 && Array.isArray(result.value.actions)) {
      setMotionCatalogRevision(result.value.config_sha256);
      store.catalog = new Map(result.value.actions.map((item) => [item.id, item]));
      store.switchFeedback = new Map(
        result.value.actions
          .filter(
            ({ switch_feedback: policy }) =>
              policy?.joints?.length &&
              Number.isFinite(policy.stopped_velocity_rad_per_s) &&
              policy.stopped_velocity_rad_per_s >= 0 &&
              Number.isSafeInteger(policy.window_ns) &&
              policy.window_ns > 0,
          )
          .map(({ id, switch_feedback }) => [id, switch_feedback]),
      );
      store.manualActions = new Set(
        Array.isArray(result.value.manual_actions)
          ? result.value.manual_actions.filter((id) => store.catalog.has(id))
          : [],
      );
      const selected = select.value;
      select.replaceChildren(
        ...result.value.actions.map(
          ({ id, name, maturity, control_mode, reset_pose_sha256, operations }) => {
            const option = new Option(name, id);
            if (maturity) option.label = `${name} (${maturity})`;
            option.dataset.controlMode = control_mode;
            option.dataset.canReset = String(operations.includes("reset"));
            if (operations.includes("reset") && reset_pose_sha256) {
              option.dataset.resetPose = reset_pose_sha256;
            }
            return option;
          },
        ),
      );
      if (store.catalog.has(selected)) select.value = selected;
      showStageHistory();
      if (store.message === UNAVAILABLE_SKILLS) display("");
    } else {
      if (!store.original?.pending) display(UNAVAILABLE_SKILLS);
      if (retryLoad) setTimeout(loadActions, STARTUP_READ_RETRY_MS);
    }
    updateUI();
  }

  void (async () => {
    await loadActions();
    if (
      store.hasRetainedSwitch() ||
      restoreReleasedRun(store.original) ||
      store.isManualCancellationPending() ||
      pendingVoiceCancellation(store.original) ||
      (store.original &&
        !settledOriginal(store.original) &&
        (!store.original.pending || store.original.turn || store.original.checkPreviousWorld))
    ) {
      await run(findOriginal);
    }
    store.restoringRun = false;
    updateUI();
  })();
}
