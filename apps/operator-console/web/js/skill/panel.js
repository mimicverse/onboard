/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

import {
  BROWSER_READ_TIMEOUT_MS,
  STARTUP_READ_RETRY_MS,
  call,
  consoleInstance,
  element,
  isConsoleChanged,
  readOriginalRecord,
  setMotionCatalogRevision,
} from "../api.js";
import { services } from "../bus.js";
import { createSkillExecution } from "./execution.js";
import { createHandbackController } from "./handback.js";
import { createSkillLifecycle } from "./lifecycle.js";
import { createSkillRenderer } from "./renderer.js";
import { createSpeedController } from "./speed.js";
import {
  SKILL_STORAGE,
  SkillStore,
  collectSkillDom,
  pendingStart,
  pendingVoiceCancellation,
  restoreReleasedRun,
  settledOriginal,
  validSkillRecord,
  withdrawalRequested,
} from "./state.js";
import { createSwitchController } from "./switching.js";
import { createVoiceBridge } from "./voice-bridge.js";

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
  const { select, start, cancel, commandForm, command, sendCommand, recover, retry } = dom;

  let speedCtrl;
  let handbackCtrl;
  let switchCtrl;
  let voiceCtrl;
  let execution;

  const renderer = createSkillRenderer(store, {
    isSendingSpeed: () => speedCtrl.isSending(),
    settleStage: (current, id, state) => speedCtrl.settleStage(current, id, state),
    activeSpeedScope: () => speedCtrl.activeSpeedScope(),
    renderSpeed: () => speedCtrl.render(),
  });

  const lifecycle = createSkillLifecycle(store, {
    updateUI: () => renderer.updateUI(),
    display: (text, detail) => renderer.display(text, detail),
    showStageHistory: () => renderer.showStageHistory(),
    showPreviousCancellations: () => handbackCtrl.showPreviousCancellations(),
    showMotionHandback: (task, refreshing, fresh, until) =>
      handbackCtrl.showMotionHandback(task, refreshing, fresh, until),
    setFocusTarget: (target) => speedCtrl.setFocusTarget(target),
    isSendingSpeed: () => speedCtrl.isSending(),
  });

  execution = createSkillExecution(store, {
    updateUI: () => renderer.updateUI(),
    display: (text, detail) => renderer.display(text, detail),
    showRunDetail: (detail) => renderer.showRunDetail(detail),
    retain: (value) => lifecycle.retain(value),
    dropLease: () => lifecycle.dropLease(),
    startHeartbeats: (response) => lifecycle.startHeartbeats(response),
    readSupport: (selected) => lifecycle.readSupport(selected),
    setSkillTask: (value, kind, selectRecord) => lifecycle.setSkillTask(value, kind, selectRecord),
    settleNoTask: (text, detail, settled) => lifecycle.settleNoTask(text, detail, settled),
    settleClosedOriginal: (result) => lifecycle.settleClosedOriginal(result),
    showUncertain: (current, detail) => lifecycle.showUncertain(current, detail),
    settleTask: (record, selectRecord) => lifecycle.settleTask(record, selectRecord),
    recoverVoicePrepare: (current) => voiceCtrl.recoverVoicePrepare(current),
    readVoiceCancellation: (task, current) => voiceCtrl.readVoiceCancellation(task, current),
    sendVoiceCancellation: (turn) => voiceCtrl.sendVoiceCancellation(turn),
    readRetainedSwitch: () => switchCtrl.readRetainedSwitch(),
    restorePreviousCancellation: (current) => handbackCtrl.restorePreviousCancellation(current),
    recheckPreviousWorld: (current) => handbackCtrl.recheckPreviousWorld(current),
    showMotionHandback: (task, refreshing, fresh, until) =>
      handbackCtrl.showMotionHandback(task, refreshing, fresh, until),
    requireTaskHandback: (forStart) => handbackCtrl.requireTaskHandback(forStart),
    settleStage: (current, id, state) => speedCtrl.settleStage(current, id, state),
    setSpeedStatus: (text) => speedCtrl.setSpeedStatus(text),
    setFocusTarget: (target) => speedCtrl.setFocusTarget(target),
    sendSpeed: () => speedCtrl.sendSpeed(),
  });

  voiceCtrl = createVoiceBridge(store, {
    retain: (value) => lifecycle.retain(value),
    startHeartbeats: (response) => lifecycle.startHeartbeats(response),
    display: (text, detail) => renderer.display(text, detail),
    updateUI: () => renderer.updateUI(),
    readSupport: (selected) => lifecycle.readSupport(selected),
    setSkillTask: (value, kind, selectRecord) => lifecycle.setSkillTask(value, kind, selectRecord),
    showUncertain: (current, detail) => lifecycle.showUncertain(current, detail),
    showMotionHandback: (task, refreshing, fresh, until) =>
      handbackCtrl.showMotionHandback(task, refreshing, fresh, until),
    findOriginal: () => execution.findOriginal(),
    sendOriginal: (allowed, firstReply) => execution.sendOriginal(allowed, firstReply),
    prepareStage: (skill, allowed) => execution.prepareStage(skill, allowed),
    withdraw: (kind, voiceTurn) => execution.withdraw(kind, voiceTurn),
    startMotion: (operation) => execution.startMotion(operation),
    rememberWithdrawal: (kind, voiceTurn) => execution.rememberWithdrawal(kind, voiceTurn),
    activeSpeedScope: () => speedCtrl.activeSpeedScope(),
    canAdjustSpeed: () => speedCtrl.canAdjustSpeed(),
    clampSpeed: (field, value) => speedCtrl.clampSpeed(field, value),
    enqueueSpeed: (scope, target, zero, turn) => speedCtrl.enqueueSpeed(scope, target, zero, turn),
  });

  speedCtrl = createSpeedController(store, {
    updateUI: () => renderer.updateUI(),
    display: (text, detail) => renderer.display(text, detail),
    showRunDetail: (detail) => renderer.showRunDetail(detail),
    sendStage: (focusMode, initialSpeedAttempt) => execution.sendStage(focusMode, initialSpeedAttempt),
    retain: (value) => lifecycle.retain(value),
  });

  handbackCtrl = createHandbackController(store, {
    updateUI: () => renderer.updateUI(),
    scheduleRefresh: () => lifecycle.scheduleRefresh(),
    showRunDetail: (detail) => renderer.showRunDetail(detail),
    retain: (value) => lifecycle.retain(value),
    storeOriginal: (value) => lifecycle.storeOriginal(value),
    run: (operation) => execution.run(operation),
    findOriginal: () => execution.findOriginal(),
    dropLease: () => lifecycle.dropLease(),
  });

  switchCtrl = createSwitchController(store, {
    updateUI: () => renderer.updateUI(),
    display: (text, detail) => renderer.display(text, detail),
    showRunDetail: (detail) => renderer.showRunDetail(detail),
    retain: (value) => lifecycle.retain(value),
    setSkillTask: (value, kind, selectRecord) => lifecycle.setSkillTask(value, kind, selectRecord),
    findOriginal: () => execution.findOriginal(),
    discardSpeedInput: (discardZero) => speedCtrl.discardSpeedInput(discardZero),
  });

  // Register public service hooks on the explicit bus.
  services.updateSkillActions = () => renderer.updateUI();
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
    lifecycle.settleNoTask("Ready.", undefined, true);
    lifecycle.retain({ ...store.original, worldReset: ticket.number });
  };
  services.resetOwnedSkill = (target) =>
    store.switching
      ? switchCtrl.endSwitch(store.switching, () => execution.resetCurrentRun(target))
      : execution.resetCurrentRun(target);
  voiceCtrl.registerVoiceServices();

  // DOM & lifecycle event listeners.
  window.addEventListener("pagehide", lifecycle.leaveMotion);
  document.addEventListener("visibilitychange", () => {
    if (document.hidden) lifecycle.leaveMotion();
    else if (store.pendingCancelRefresh || store.task?.state === "Active") {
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

  select.addEventListener("change", () => renderer.updateUI());
  start.addEventListener("click", () => {
    if (start.disabled) return;
    speedCtrl.setFocusTarget(undefined);
    const skill = select.value;
    if (store.task?.state === "Active") {
      void switchCtrl.switchSkill(skill);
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
      renderer.display("Enter the name or ID of a configured skill.");
      return;
    }
    select.value = skill.value;
    const manual = store.manualActions.has(skill.value);
    void execution.startMotion(() => execution.prepare(skill.value, manual));
  });

  cancel.addEventListener("click", () => {
    if (!cancel.disabled) {
      void (store.switching
        ? switchCtrl.endSwitch(store.switching, () => execution.withdraw())
        : execution.withdraw());
    }
  });

  recover.addEventListener("click", () =>
    void execution.run(async () => {
      if (store.switching) {
        const intent = store.switching;
        if (!intent.next) {
          renderer.showRunDetail("The next request has no confirmed number yet.");
          return;
        }
        if (!(await switchCtrl.observeSwitch(intent)) && store.switching === intent) {
          const result = intent.stage
            ? await store.motionRequest("start/original", Uint8Array.from(intent.stage.original))
            : await store.lookupOriginal(intent.next.original);
          if (store.switching === intent) {
            renderer.showRunDetail(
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
        await switchCtrl.dispatchSwitch(store.switching);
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
    renderer.display("Check the original request in Run details.");
  }
  handbackCtrl.showPreviousCancellations();
  renderer.updateUI();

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
      renderer.showStageHistory();
      if (store.message === UNAVAILABLE_SKILLS) renderer.display("");
    } else {
      if (!store.original?.pending) renderer.display(UNAVAILABLE_SKILLS);
      if (!isConsoleChanged() && retryLoad) setTimeout(loadActions, STARTUP_READ_RETRY_MS);
    }
    renderer.updateUI();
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
    renderer.updateUI();
  })();
}
