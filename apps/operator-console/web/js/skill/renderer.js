/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

import { isConsoleChanged } from "../api.js";
import { services } from "../bus.js";
import { initialPoseConfirmed, skillServiceAvailable } from "../runtime.js";
import {
  executionEnded,
  pendingVoiceCancellation,
  runEnded,
  settledOriginal,
  withdrawalRequested,
} from "./state.js";

function startDeniedMessage(feedback) {
  return feedback?.evidence
    ? `Robot Control denied the skill's start (${feedback.evidence}).`
    : "Robot Control denied the skill's start. See Run details.";
}

function sentence(text) {
  if (typeof text !== "string") return "";
  const trimmed = text.trim();
  if (!trimmed) return "";
  const capitalized = trimmed[0].toUpperCase() + trimmed.slice(1);
  return /[.!?]$/.test(capitalized) ? capitalized : `${capitalized}.`;
}

export function switchFailureMessage(task, original, deviceFeedback, handbackState = "") {
  if (task?.state !== "Interrupted" || !original?.fromExecution || original.action !== "submit") {
    return "";
  }
  const denied = sentence(deviceFeedback?.preparation_denied);
  if (denied) return denied;
  if (deviceFeedback?.grant) return "";
  if (deviceFeedback || handbackState === "settled") return sentence(task.reason);
  return "";
}

export function formatRunSummary({
  result = "",
  switchFailure = "",
  release = "",
  returnedToInitialPose = false,
  initialPoseMessage = initialPoseConfirmed,
  request = "",
}) {
  return [result, switchFailure, release, returnedToInitialPose && initialPoseMessage, request]
    .filter(Boolean)
    .join(" ");
}

export function composeStatusSummary(summary, switchFailure, priorTaskId, skillName) {
  if (!switchFailure) return summary;
  const { skill, taskId, reason } = switchFailure;
  const target = taskId == null ? skillName(skill) : `${skillName(skill)} (Task ${taskId})`;
  const normalizedReason = sentence(reason);
  let deduped = summary;
  if (normalizedReason && deduped.includes(normalizedReason)) {
    deduped = deduped
      .replace(normalizedReason, "")
      .replace(/\s{2,}/g, " ")
      .trim();
  }
  const prior = deduped ? ` Task ${priorTaskId} · ${deduped}` : "";
  return `${target} could not start${reason ? ` (${reason})` : ""}.${prior}`;
}

export function createSkillRenderer(store, callbacks) {
  const {
    select,
    warning,
    start,
    cancel,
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
    stageHistory,
    speedAxes,
  } = store.dom;

  const showRunDetail = (detail) => {
    diagnostic.textContent = detail;
    diagnostic.hidden = !detail;
  };

  const display = (text, detail = "") => {
    store.message = text;
    showRunDetail(detail);
    updateUI();
  };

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
              !callbacks.isSendingSpeed() &&
              stage.zero &&
              !stage.pending &&
              store.original === currentOriginal &&
              currentOriginal?.manualStart === stage &&
              result.value.execution_id === stage.execution &&
              stage.state !== result.value.state &&
              executionEnded(result.value.state)
            ) {
              callbacks.settleStage(currentOriginal, stage.execution, result.value.state);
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
    const switchFailure = switchFailureMessage(
      task,
      original,
      deviceFeedback,
      handback.dataset.state,
    );
    return formatRunSummary({
      result,
      switchFailure,
      release,
      returnedToInitialPose: handback.dataset.returnedToInitialPose === "true",
      initialPoseMessage: initialPoseConfirmed,
      request,
    });
  }

  function updateUI() {
    const { original, task, switching, preparing, withdrawing, busy, restoringRun, checked, lease } =
      store;
    const sendingSpeed = callbacks.isSendingSpeed();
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
      (active && !store.switchFeedback.has(original?.skill)) ||
      !select.options.length;

    const switchable = store.canSwitchTo(select.value, Boolean(callbacks.activeSpeedScope()));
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
      active && store.switchFeedback.has(original?.skill) && select.value !== original?.skill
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
        handback.dataset.returnedToInitialPose === "true" ||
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
      summary = composeStatusSummary(
        summary,
        original.switchFailure,
        task.task_id,
        (skill) => store.skillName(skill),
      );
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
    callbacks.renderSpeed();
  }

  return {
    showRunDetail,
    display,
    showStageHistory,
    updateUI,
  };
}
