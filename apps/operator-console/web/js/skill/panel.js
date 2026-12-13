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

  const callbacks = {};
  const renderer = createSkillRenderer(store, callbacks);
  const lifecycle = createSkillLifecycle(store, callbacks);
  const execution = createSkillExecution(store, callbacks);
  const voiceCtrl = createVoiceBridge(store, callbacks);
  const speedCtrl = createSpeedController(store, callbacks);
  const handbackCtrl = createHandbackController(store, callbacks);
  const switchCtrl = createSwitchController(store, callbacks);
  Object.assign(
    callbacks,
    renderer,
    lifecycle,
    execution,
    voiceCtrl,
    speedCtrl,
    handbackCtrl,
    switchCtrl,
    {
      isSendingSpeed: speedCtrl.isSending,
      renderSpeed: speedCtrl.render,
    },
  );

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
    if (document.hidden) {
      const activeOwnedRun =
        Boolean(store.lease) &&
        (store.original?.action === "submit" || Boolean(store.switching));
      if (activeOwnedRun) {
        speedCtrl.holdZeroSpeed();
      } else {
        lifecycle.leaveMotion();
      }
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

  const reclaimBtn = element("skill-reclaim-hold");
  if (reclaimBtn) {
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
          renderer.display("Reclaimed upright hold. Refreshing run state…");
          void execution.run(execution.findOriginal);
        } else {
          renderer.display(value?.detail || "Upright hold could not be reclaimed.");
        }
      } catch {
        renderer.display("Could not contact Console to reclaim upright hold.");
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
