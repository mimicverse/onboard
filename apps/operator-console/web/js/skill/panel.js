/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

import {
  BROWSER_READ_TIMEOUT_MS,
  STARTUP_READ_RETRY_MS,
  call,
  consoleInstance,
  decimalId,
  element,
  isConsoleChanged,
  readOriginalRecord,
  setMotionCatalogRevision,
} from "../api.js";
import { services } from "../bus.js";
import { checkRuntime, initialPoseConfirmed, readHandback, skillServiceAvailable } from "../runtime.js";
import { createSkillExecution } from "./execution.js";
import { createSkillLifecycle } from "./lifecycle.js";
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

const UNAVAILABLE_SKILLS = "Skills are unavailable. Check the connection.";

// --- Pure summary formatting helpers (formerly renderer.js) ---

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

// --- Voice motion bridge (formerly voice-bridge.js) ---

export function createVoiceBridge(store, deps) {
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
    deps.rememberWithdrawal("cancel", currentSaved.cancelTurn);
    deps.setSkillTask({ ...task, cancel: cancelReceipt }, "submission");
    if (runEnded(task.state)) await deps.showMotionHandback(store.task);
    else deps.showUncertain(store.original);
    return true;
  }

  function retainVoiceCancellationTurn(turn) {
    sessionStorage.setItem(SKILL_STORAGE, JSON.stringify({ ...store.original, cancelTurn: turn }));
    store.original.cancelTurn = turn;
  }

  async function sendVoiceCancellation(turn) {
    const id = store.original.original;
    const retrying = store.original.cancelTurn === turn;
    if (!retrying) retainVoiceCancellationTurn(turn);
    const current = () =>
      !isConsoleChanged() && store.original?.original === id && store.original.cancelTurn === turn;
    deps.updateUI();
    const result = await store
      .postOriginalId("/api/motion/cancel", id, { "X-Voice-Turn": turn })
      .catch(() => undefined);
    if (!current()) {
      return {
        ok: false,
        status: "unknown",
        message: "Voice cancellation superseded by a state change.",
      };
    }
    const authority = result?.headers.get("X-Voice-Cancel");
    if (authority === "accepted") {
      deps.rememberWithdrawal("cancel", turn);
      return await deps.sendOriginal(undefined, result);
    }
    if (authority === "rejected" && !retrying) {
      retainVoiceCancellationTurn(undefined);
      deps.display("Voice cancellation was rejected.", result.value?.detail);
      return {
        ok: false,
        status: "rejected",
        message: result.value?.detail || "Voice cancellation was rejected.",
      };
    }
    const currentSaved = store.original;
    await deps.findOriginal();
    if (store.original === currentSaved && current() && authority === "rejected") {
      retry.hidden = true;
      deps.display(
        "The original voice cancellation is unconfirmed. Use Cancel if needed.",
        result.value?.detail,
      );
      return {
        ok: false,
        status: "unknown",
        message: result.value?.detail || "The original voice cancellation is unconfirmed.",
      };
    }
    return {
      ok: false,
      status: "unknown",
      message: "Voice cancellation outcome is unconfirmed. Check Run details.",
    };
  }

  function runVoiceSkill(turn, current) {
    const available = () => current() && !isConsoleChanged() && !services.controlInUse();
    if (sendCommand.disabled || !available()) return undefined;
    return deps.startMotion(async () => {
      if (!available()) {
        return {
          ok: false,
          status: "rejected",
          message: "Voice skill start is unavailable in the current state.",
        };
      }
      deps.retain({
        turn,
        action: "prepare",
        pending: true,
        ...(store.previousWorldRun() ? { checkPreviousWorld: true } : {}),
      });
      store.task = undefined;
      deps.updateUI();
      const intended = store.original;
      const result = await store
        .post(
          "/api/motion/prepare",
          JSON.stringify({ turn }),
          "application/json",
          AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS),
        )
        .catch(() => undefined);
      if (isConsoleChanged()) {
        return { ok: false, status: "unknown", message: "The Console restarted." };
      }
      if (store.original !== intended) {
        if (store.original?.turn === turn) await deps.findOriginal();
        return {
          ok: false,
          status: "unknown",
          message: "Voice request state changed before prepare completed.",
        };
      }
      if (!available()) {
        deps.retain({ ...intended, action: "cancel_prepare" });
        await deps.findOriginal();
        return {
          ok: false,
          status: "rejected",
          message: "Voice request was cancelled before submission.",
        };
      }
      if (result?.status !== 200) {
        if (result?.status === 503) void checkRuntime();
        const detail =
          result?.value?.detail ||
          (result?.status
            ? `Skill prepare failed (HTTP ${result.status}).`
            : "Skill prepare request failed or timed out.");
        deps.display(
          "The voice request is unconfirmed. Check the original request in Run details.",
          detail,
        );
        return {
          ok: false,
          status: result?.status >= 400 && result.status < 500 ? "rejected" : "unknown",
          message: detail,
        };
      }
      deps.retain({
        ...result.value,
        turn,
        action: "submit",
        pending: true,
        checkPreviousWorld: intended.checkPreviousWorld,
      });
      if (result.value.manual && !result.value.session) {
        await deps.findOriginal();
        return {
          ok: false,
          status: "unknown",
          message: "Manual session token was missing after prepare.",
        };
      }
      if (result.value.manual) deps.startHeartbeats(result.value);
      const submitOutcome = await deps.sendOriginal(available);
      if (!submitOutcome?.ok) {
        return submitOutcome ?? {
          ok: false,
          status: "unknown",
          message: "Skill submission did not confirm.",
        };
      }
      if (result.value.manual && store.original?.turn === turn && store.original.action === "submit") {
        if (available()) {
          return await deps.prepareStage(result.value.skill, available);
        }
        await deps.withdraw("withdraw");
        return {
          ok: false,
          status: "rejected",
          message: "Voice skill was withdrawn before starting motion.",
        };
      }
      return submitOutcome;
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
      const scope = deps.activeSpeedScope();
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

    services.runVoiceMotion = (turn, motion, context, current) => {
      if (motion.kind === "start") {
        return context?.startAvailable ? runVoiceSkill(turn, current) : undefined;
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
        return deps.readSupport(store.task);
      }
      if (
        motion.kind === "cancel" &&
        !cancel.disabled &&
        !store.switching &&
        (!pendingVoiceCancellation(store.original) || store.original.cancelTurn === turn)
      ) {
        store.voiceFeedback = { ticket: turn, original: store.original.original };
        return deps.withdraw("cancel", turn);
      }
      const scope = deps.activeSpeedScope();
      if (
        store.switching ||
        !scope ||
        scope !== context.scope ||
        !deps.canAdjustSpeed() ||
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
          Math.round(deps.clampSpeed(field, raw / 1000) * 1000) !== raw
        ) {
          return undefined;
        }
        target[field] = raw / 1000;
      }
      store.voiceFeedback = { ticket: turn, original: store.original.original };
      return deps.enqueueSpeed(scope, target, zero, turn);
    };
  }

  return {
    recoverVoicePrepare,
    readVoiceCancellation,
    sendVoiceCancellation,
    registerVoiceServices,
  };
}

// --- Skill panel initialization & rendering ---

export function wireSkillModules(store, { display, showRunDetail, showStageHistory, updateUI }) {
  let lifecycle;
  let speedCtrl;
  let voiceCtrl;
  let execution;

  // Explicit, narrow dependency wiring (zero mutable Object.assign God-object).
  lifecycle = createSkillLifecycle(store, {
    display,
    showRunDetail,
    showStageHistory,
    updateUI,
    isSendingSpeed: () => speedCtrl.isSending(),
    setFocusTarget: (...args) => speedCtrl.setFocusTarget(...args),
    run: (...args) => execution.run(...args),
    findOriginal: (...args) => execution.findOriginal(...args),
  });

  speedCtrl = createSpeedController(store, {
    display,
    showRunDetail,
    updateUI,
    retain: (...args) => lifecycle.retain(...args),
    sendStage: (...args) => execution.sendStage(...args),
  });

  voiceCtrl = createVoiceBridge(store, {
    display,
    updateUI,
    retain: (...args) => lifecycle.retain(...args),
    startHeartbeats: (...args) => lifecycle.startHeartbeats(...args),
    readSupport: (...args) => lifecycle.readSupport(...args),
    setSkillTask: (...args) => lifecycle.setSkillTask(...args),
    showMotionHandback: (...args) => lifecycle.showMotionHandback(...args),
    showUncertain: (...args) => lifecycle.showUncertain(...args),
    activeSpeedScope: () => speedCtrl.activeSpeedScope(),
    canAdjustSpeed: () => speedCtrl.canAdjustSpeed(),
    clampSpeed: (...args) => speedCtrl.clampSpeed(...args),
    enqueueSpeed: (...args) => speedCtrl.enqueueSpeed(...args),
    startMotion: (...args) => execution.startMotion(...args),
    findOriginal: (...args) => execution.findOriginal(...args),
    sendOriginal: (...args) => execution.sendOriginal(...args),
    prepareStage: (...args) => execution.prepareStage(...args),
    rememberWithdrawal: (...args) => execution.rememberWithdrawal(...args),
    withdraw: (...args) => execution.withdraw(...args),
  });

  execution = createSkillExecution(store, {
    display,
    showRunDetail,
    updateUI,
    retain: (...args) => lifecycle.retain(...args),
    dropLease: (...args) => lifecycle.dropLease(...args),
    startHeartbeats: (...args) => lifecycle.startHeartbeats(...args),
    readSupport: (...args) => lifecycle.readSupport(...args),
    setSkillTask: (...args) => lifecycle.setSkillTask(...args),
    settleNoTask: (...args) => lifecycle.settleNoTask(...args),
    settleClosedOriginal: (...args) => lifecycle.settleClosedOriginal(...args),
    showUncertain: (...args) => lifecycle.showUncertain(...args),
    settleTask: (...args) => lifecycle.settleTask(...args),
    showMotionHandback: (...args) => lifecycle.showMotionHandback(...args),
    requireTaskHandback: (...args) => lifecycle.requireTaskHandback(...args),
    restorePreviousCancellation: (...args) => lifecycle.restorePreviousCancellation(...args),
    recheckPreviousWorld: (...args) => lifecycle.recheckPreviousWorld(...args),
    sendSpeed: (...args) => speedCtrl.sendSpeed(...args),
    discardSpeedInput: (...args) => speedCtrl.discardSpeedInput(...args),
    setFocusTarget: (...args) => speedCtrl.setFocusTarget(...args),
    setSpeedStatus: (...args) => speedCtrl.setSpeedStatus(...args),
    settleStage: (...args) => speedCtrl.settleStage(...args),
    recoverVoicePrepare: (...args) => voiceCtrl.recoverVoicePrepare(...args),
    readVoiceCancellation: (...args) => voiceCtrl.readVoiceCancellation(...args),
    sendVoiceCancellation: (...args) => voiceCtrl.sendVoiceCancellation(...args),
  });

  return { lifecycle, speedCtrl, voiceCtrl, execution };
}

export function initSkillPanel() {
  const panel = element("skill-panel");
  if (!panel) return;
  if (panel.dataset.motionConfigured === "false") {
    const readOnlyBody = panel.dataset.bodyReadOnly === "true";
    const select = element("skill-select");
    const status = element("skill-status");
    const details = panel.querySelector("details");
    if (select) {
      select.replaceChildren(
        new Option(readOnlyBody ? "Not enabled (body read-only)" : "Not configured", ""),
      );
      select.disabled = true;
    }
    if (status) {
      status.textContent = readOnlyBody
        ? "Skill runtime is disabled while body actuation is in read-only mode."
        : "Skill runtime is not configured for this target.";
      status.hidden = false;
    }
    if (details) details.hidden = true;
    return;
  }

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
    stageHistory,
    speedAxes,
  } = dom;

  let lifecycle;
  let execution;
  let speedCtrl;
  let voiceCtrl;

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

  function runSummary() {
    const {
      switching,
      withdrawing,
      original,
      task,
      deviceFeedback,
      support,
      message,
      busy,
      handbackState,
      returnedToInitialPose,
    } = store;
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
    if (!unconfirmedStop && !cancelled && handbackState === "denied") {
      return startDeniedMessage(deviceFeedback);
    }
    if (handbackState === "transferred") return "Control transferred to the next skill.";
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
      handbackState === "confirmed"
        ? checkHandback.hidden || unconfirmedStop
          ? "Device released."
          : "Device released. Check the original request in Run details."
        : !retryRelease.hidden
          ? "Device release is unconfirmed. Retry device release in Run details."
          : checkHandback.hidden
            ? ""
            : "Check device release in Run details.";
    const request = unconfirmedStop
      ? handbackState === "confirmed" && !retryRelease.hidden
        ? "Cancellation is unconfirmed. Retry device release in Run details."
        : "Cancellation is unconfirmed. Check the original request in Run details."
      : "";
    const switchFailure = switchFailureMessage(task, original, deviceFeedback, handbackState);
    return formatRunSummary({
      result,
      switchFailure,
      release,
      returnedToInitialPose,
      initialPoseMessage: initialPoseConfirmed,
      request,
    });
  }

  function updateUI() {
    const {
      original,
      task,
      switching,
      preparing,
      withdrawing,
      busy,
      restoringRun,
      checked,
      lease,
      handbackState,
      returnedToInitialPose,
    } = store;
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
      (active && !store.switchFeedback.has(original?.skill)) ||
      !select.options.length;

    const switchable = store.canSwitchTo(select.value, Boolean(speedCtrl.activeSpeedScope()));
    const transferred = !previous && store.isLinkedRun(task) && handbackState === "transferred";
    const awaitingRelease =
      transferred ||
      (canCancelReleased &&
        !previous &&
        (!handbackState || handbackState === "unconfirmed"));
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
      cancel.disabled ||= returnedToInitialPose || handbackState === "denied" || transferred;
    }
    if (switching) cancel.disabled = Boolean(switching.resetting);
    const awaitingOriginal =
      original?.manual && !original.pending && !settledOriginal(original) && !store.isLinkedRun(task);
    cancel.disabled ||=
      isConsoleChanged() || idleResetBusy || Boolean(awaitingOriginal || retainedSwitch);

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
    speedCtrl.render();
  }

  ({ lifecycle, speedCtrl, voiceCtrl, execution } = wireSkillModules(store, {
    display,
    showRunDetail,
    showStageHistory,
    updateUI,
  }));

  // Register public service hooks on the explicit bus.
  services.updateSkillActions = () => updateUI();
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
    await lifecycle.requireTaskHandback();
  };
  services.finishWorldReset = (ticket) => {
    if (
      !ticket.run ||
      store.original?.original !== ticket.run ||
      store.original.instance !== consoleInstance
    ) {
      return;
    }
    store.pendingCancelRefresh = undefined;
    lifecycle.settleNoTask("Ready.", undefined, true);
    lifecycle.retain({ ...store.original, worldReset: ticket.number });
  };
  services.resetOwnedSkill = (target) =>
    store.switching
      ? execution.endSwitch(store.switching, () => execution.resetCurrentRun(target))
      : execution.resetCurrentRun(target);
  voiceCtrl.registerVoiceServices();

  // DOM & lifecycle event listeners.
  window.addEventListener("pagehide", lifecycle.leaveMotion);
  document.addEventListener("visibilitychange", () => {
    if (document.hidden) {
      const activeOwnedRun =
        Boolean(store.lease) &&
        (store.original?.action === "submit" || Boolean(store.switching));
      if (activeOwnedRun) speedCtrl.holdZeroSpeed();
      else lifecycle.leaveMotion();
    } else if (store.pendingCancelRefresh || store.task?.state === "Active") {
      lifecycle.scheduleRefresh();
    } else if (
      store.isManualCancellationPending() &&
      !store.withdrawing &&
      !store.busy &&
      !isConsoleChanged()
    ) {
      void execution.run(execution.findOriginal);
    }
  });

  select.addEventListener("change", () => updateUI());
  start.addEventListener("click", () => {
    if (start.disabled) return;
    speedCtrl.setFocusTarget(undefined);
    const skill = select.value;
    if (store.task?.state === "Active") {
      void execution.switchSkill(skill);
      return;
    }
    void execution.startMotion(() => execution.prepare(skill, store.manualActions.has(skill)));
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
    void execution.startMotion(() => execution.prepare(skill.value, manual));
  });

  cancel.addEventListener("click", () => {
    if (!cancel.disabled) {
      void (store.switching
        ? execution.endSwitch(store.switching, () => execution.withdraw())
        : execution.withdraw());
    }
  });

  recover.addEventListener("click", () =>
    void execution.run(async () => {
      if (store.switching) {
        const intent = store.switching;
        if (!intent.next) {
          showRunDetail("The next request has no confirmed number yet.");
          return;
        }
        if (!(await execution.observeSwitch(intent)) && store.switching === intent) {
          const result = intent.stage
            ? await store.motionRequest("start/original", Uint8Array.from(intent.stage.original))
            : await store.lookupOriginal(intent.next.original);
          if (store.switching === intent) {
            showRunDetail(
              result.value.detail ??
                `Next task ${intent.taskId ?? "pending"} · ${result.value.state ?? "pending"}`,
            );
          }
        }
      } else {
        await execution.findOriginal();
      }
    }),
  );

  retry.addEventListener("click", async () => {
    if (retry.disabled) return;
    if (store.switching) {
      if (store.switching.retryable && !store.switching.cancelled) {
        await execution.dispatchSwitch(store.switching);
      }
      return;
    }
    if (store.original?.successor) return;
    if (pendingVoiceCancellation(store.original)) {
      return execution.withdraw("cancel", store.original.cancelTurn);
    }
    if (withdrawalRequested(store.original)) {
      return execution.withdraw(store.original.action, store.original.cancelTurn);
    }
    await execution.run(async () => {
      if (pendingStart(store.original)) await execution.sendStage();
      else {
        await execution.sendOriginal();
        if (store.original?.manual) await execution.prepareStage(store.original.skill);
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
  lifecycle.showPreviousCancellations();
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
      store.switchFeedback = new Set(
        result.value.actions
          .filter(
            ({ switch_feedback: policy }) =>
              policy?.joints?.length &&
              Number.isFinite(policy.stopped_velocity_rad_per_s) &&
              policy.stopped_velocity_rad_per_s >= 0 &&
              Number.isSafeInteger(policy.window_ns) &&
              policy.window_ns > 0,
          )
          .map(({ id }) => id),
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
      if (!isConsoleChanged() && retryLoad) setTimeout(loadActions, STARTUP_READ_RETRY_MS);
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
      await execution.run(execution.findOriginal);
    }
    store.restoringRun = false;
    updateUI();
  })();

  const reclaimBtn = element("skill-reclaim-hold");
  const uprightHoldEnabled =
    panel.dataset.uprightHold !== undefined
      ? panel.dataset.uprightHold === "true"
      : panel.dataset.simulation !== "true";
  if (reclaimBtn && uprightHoldEnabled) {
    let holdTimer;
    let holdStopped = false;
    const pollHoldState = async () => {
      if (holdStopped || document.hidden || isConsoleChanged()) return;
      holdTimer = undefined;
      if (store.lease) {
        reclaimBtn.hidden = true;
      } else {
        try {
          const { status: code, value } = await call("/api/motion/hold-state", {
            signal: AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS),
          });
          if (code === 200 && value?.reclaimable) {
            reclaimBtn.textContent = value.skill
              ? `Resume upright hold (${value.skill})`
              : "Resume upright hold";
            reclaimBtn.hidden = false;
          } else {
            reclaimBtn.hidden = true;
          }
        } catch {
          reclaimBtn.hidden = true;
        }
      }
      if (!holdStopped && !document.hidden && !isConsoleChanged()) {
        holdTimer = setTimeout(pollHoldState, 2000);
      }
    };
    reclaimBtn.addEventListener("click", async () => {
      if (reclaimBtn.disabled || isConsoleChanged()) return;
      reclaimBtn.disabled = true;
      try {
        const { status: code, value } = await call("/api/motion/reclaim", {
          method: "POST",
          signal: AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS),
        });
        if (code === 200 && value?.session && Array.isArray(value.original)) {
          reclaimBtn.hidden = true;
          lifecycle.retain({
            original: value.original,
            skill: value.skill,
            manual: true,
            action: "submit",
            instance: consoleInstance,
          });
          lifecycle.startHeartbeats({
            session: value.session,
            heartbeat_ms: value.heartbeat_ms,
          });
          display("Reclaimed upright hold. Refreshing run state…");
          void execution.run(execution.findOriginal);
        } else {
          display(value?.detail || "Upright hold could not be reclaimed.");
        }
      } catch {
        display("Could not contact Console to reclaim upright hold.");
      } finally {
        reclaimBtn.disabled = false;
      }
    });
    document.addEventListener("visibilitychange", () => {
      if (document.hidden) {
        clearTimeout(holdTimer);
        holdTimer = undefined;
      } else if (!holdStopped && holdTimer === undefined) {
        void pollHoldState();
      }
    });
    window.addEventListener("pagehide", () => {
      holdStopped = true;
      clearTimeout(holdTimer);
    });
    void pollHoldState();
  }
}
