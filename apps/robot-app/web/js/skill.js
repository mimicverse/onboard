/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

/**
 * Dynamic Skill Catalog, Integer-Lattice Input Sliders, Context-Aware Action Bar,
 * Whitelisted Hotkeys, and Prepare Pose.
 */

import { API_ROUTES, createCatalogLoader, postJson } from "./api.js";
import { createCoalescedSender } from "./control-model.js";
import {
  element,
  formatApiError,
  getSnapshotPermissions,
  isOrdinaryMotionAllowed,
  setStatusBanner,
  setText,
} from "./dom.js";
import {
  ALLOWED_HOTKEYS,
  canSetInput,
  clampChannelTicks,
  deriveLiveSkillStatus,
  deriveSkillCapabilities,
  deriveSkillControlState,
  formatChannelValue,
  formatKeyShort,
  formatSkillWarnings,
  isAllZeroRateTarget,
  normalizeSkillChannels,
  zeroRateChannelTicks,
} from "./skill-model.js";
import { onStateSnapshot } from "./stream.js";

function isEditableTextTarget(target) {
  if (!target || typeof target !== "object") return false;
  if (target.isContentEditable) return true;
  const tag = String(target.tagName || "").toUpperCase();
  if (tag === "TEXTAREA" || tag === "SELECT") return true;
  return tag === "INPUT" && String(target.type || "").toLowerCase() !== "range";
}

function activeGeneration(exec) {
  return exec?.generation ?? null;
}

function collectSkillDom() {
  return {
    panel: element("skill-panel"),
    selectEl: element("skill-select"),
    warningEl: element("skill-experimental-note"),
    phasePillEl: element("skill-phase-pill"),
    startBtn: element("skill-start"),
    stopBtn: element("skill-stop"),
    cancelBtn: element("skill-cancel"),
    prepareBtn: element("pose-prepare"),
    statusEl: element("skill-status"),
    errorEl: element("skill-error"),
    evalEl: element("skill-eval"),
    inputSection: element("skill-input"),
    inputChannelsEl: element("skill-input-channels"),
    inputKeysEl: element("skill-input-keys"),
    inputStatusEl: element("skill-input-status"),
    zeroBtn: element("skill-input-zero"),
  };
}

function applySkillControlState(dom, ui) {
  if (dom.selectEl) dom.selectEl.disabled = ui.selectDisabled;
  if (dom.startBtn) {
    dom.startBtn.hidden = ui.startHidden;
    dom.startBtn.disabled = ui.startDisabled;
    setText(dom.startBtn, ui.startLabel);
  }
  if (dom.stopBtn) {
    dom.stopBtn.hidden = ui.stopHidden;
    dom.stopBtn.disabled = ui.stopDisabled;
  }
  if (dom.cancelBtn) {
    dom.cancelBtn.hidden = ui.cancelHidden;
    dom.cancelBtn.disabled = ui.cancelDisabled;
    setText(dom.cancelBtn, ui.cancelLabel);
  }
  if (dom.prepareBtn) {
    dom.prepareBtn.hidden = ui.prepareHidden;
    dom.prepareBtn.disabled = ui.prepareDisabled;
  }
  if (dom.inputChannelsEl) {
    for (const slider of dom.inputChannelsEl.querySelectorAll('input[type="range"]')) {
      slider.disabled = !ui.slidersEnabled;
    }
  }
  if (dom.zeroBtn) dom.zeroBtn.disabled = !ui.slidersEnabled;
  if (dom.phasePillEl) {
    dom.phasePillEl.dataset.state = ui.phaseState;
    setText(dom.phasePillEl, ui.phaseLabel);
  }
}

function buildChannelRow(ch, initialTicks, activeExecution, onTickChange) {
  const row = document.createElement("div");
  row.className = "channel-row";
  const label = document.createElement("label");
  const out = document.createElement("output");
  out.dataset.channelId = ch.id;
  out.textContent = formatChannelValue(ch, initialTicks);
  label.textContent = ch.label || ch.id;
  label.appendChild(out);

  const slider = document.createElement("input");
  slider.type = "range";
  slider.min = String(ch.min_ticks);
  slider.max = String(ch.max_ticks);
  slider.step = String(ch.ui_step_ticks);
  slider.value = String(initialTicks);
  slider.disabled = !activeExecution;
  slider.dataset.channelId = ch.id;
  const handle = () => {
    const snapped = clampChannelTicks(ch, Number(slider.value));
    out.textContent = formatChannelValue(ch, snapped);
    onTickChange(ch.id, snapped);
  };
  slider.addEventListener("input", handle);
  slider.addEventListener("change", handle);
  row.append(label, slider);
  return row;
}

function renderSkillChannelSliders(dom, state, entry, scheduleSliderPush, syncControlsState) {
  const caps = deriveSkillCapabilities(entry);
  state.activeChannels = caps.supportsSetInput ? normalizeSkillChannels(entry) : [];
  state.currentTicks = {};
  if (!dom.inputSection || !dom.inputChannelsEl) return;
  dom.inputChannelsEl.innerHTML = "";
  if (state.activeChannels.length === 0) {
    dom.inputSection.hidden = true;
    setText(dom.inputStatusEl, "");
    return;
  }
  dom.inputSection.hidden = false;
  const hotkeyPairs = [];
  for (const ch of state.activeChannels) {
    state.currentTicks[ch.id] = ch.default_ticks;
    const row = buildChannelRow(ch, ch.default_ticks, state.activeExecution, (id, snapped) => {
      state.currentTicks[id] = snapped;
      scheduleSliderPush();
    });
    dom.inputChannelsEl.appendChild(row);
    const pos = ch.hotkeys.inc;
    const neg = ch.hotkeys.dec;
    if (pos || neg) {
      hotkeyPairs.push(`${[pos, neg].filter(Boolean).map(formatKeyShort).join("/")} ${ch.label || ch.id}`);
    }
  }
  setText(dom.inputKeysEl, hotkeyPairs.length ? `Keys: ${hotkeyPairs.join(" · ")}` : "");
  syncControlsState();
}

function bindSkillActionButtons(dom, state, helpers) {
  async function runAction(fn) {
    if (state.requestInFlight) return;
    helpers.clearSliderPush();
    helpers.clearActionError();
    state.requestInFlight = true;
    helpers.syncControlsState();
    try {
      await fn();
    } finally {
      state.requestInFlight = false;
      helpers.syncControlsState();
    }
  }

  dom.startBtn?.addEventListener("click", async () => {
    if (!state.catalogState?.isCurrent || !isOrdinaryMotionAllowed(state.lastSnap)) return;
    const entry = helpers.selectedEntry();
    if (!entry) return;
    await runAction(async () => {
      try {
        const res = await postJson(API_ROUTES.SKILLS_START, { skill_id: entry.skill_id });
        if (res.ok) {
          helpers.setIdleNotice(`Running ${entry.display_name || entry.skill_id}`, "info");
        } else {
          helpers.showActionError(formatApiError(res.data, "Start rejected"));
        }
      } catch (err) {
        helpers.showActionError(err?.message || "Start request failed");
      }
    });
  });

  dom.stopBtn?.addEventListener("click", async () => {
    helpers.clearSliderPush();
    await runAction(async () => {
      try {
        const generation = state.simTest?.active ? 0 : activeGeneration(state.activeExecution) ?? 0;
        const res = await postJson(API_ROUTES.SKILLS_STOP, { generation });
        if (res.ok) {
          const confirmed = res.data?.stop_confirmed === true || res.data?.status === "stopped";
          helpers.setIdleNotice(confirmed ? "Stopped" : "Stopping cleanly…", confirmed ? "info" : "warn");
        } else {
          helpers.showActionError(formatApiError(res.data, "Stop failed"));
        }
      } catch (err) {
        helpers.showActionError(err?.message || "Stop request failed");
      }
    });
  });

  dom.cancelBtn?.addEventListener("click", async () => {
    helpers.clearSliderPush();
    await runAction(async () => {
      try {
        const generation = state.simTest?.active ? 0 : activeGeneration(state.activeExecution) ?? 0;
        const res = await postJson(API_ROUTES.CONTROL_RELEASE, { generation });
        if (res.ok) {
          const confirmed = res.data?.stop_confirmed === true || res.data?.status === "stopped";
          helpers.setIdleNotice(
            confirmed ? "Torque released · Standby" : "Releasing torque...",
            confirmed ? "info" : "warn",
          );
        } else {
          helpers.showActionError(formatApiError(res.data, "Release failed"));
        }
      } catch (err) {
        helpers.showActionError(err?.message || "Release request failed");
      }
    });
  });

  dom.prepareBtn?.addEventListener("click", async () => {
    if (!state.catalogState?.isCurrent || !isOrdinaryMotionAllowed(state.lastSnap)) return;
    const prepareUrl = dom.prepareBtn.dataset.prepareUrl || "";
    if (!prepareUrl.startsWith("/")) return;
    const entry = helpers.selectedEntry();
    if (!entry) return;
    await runAction(async () => {
      try {
        const res = await postJson(prepareUrl, { skill_id: entry.skill_id });
        if (res.ok) {
          const durSec = Number.isFinite(res.data?.duration_ms)
            ? ` (${(res.data.duration_ms / 1000).toFixed(1)} s)`
            : "";
          helpers.setIdleNotice(
            `Preparing pose · ${entry.display_name || entry.skill_id}${durSec}`,
            "info",
          );
        } else {
          helpers.showActionError(formatApiError(res.data, "Prepare pose rejected"));
        }
      } catch (err) {
        helpers.showActionError(err?.message || "Prepare pose request failed");
      }
    });
  });
}

function bindSkillHotkeys(state, canSendInput, syncSliderDomFromTicks, scheduleSliderPush) {
  if (typeof window === "undefined") return;
  window.addEventListener(
    "keydown",
    (e) => {
      if (!ALLOWED_HOTKEYS.has(e.code) || !canSendInput() || isEditableTextTarget(e.target)) {
        return;
      }
      for (const ch of state.activeChannels) {
        const isInc = ch.hotkeys.inc === e.code;
        const isDec = ch.hotkeys.dec === e.code;
        if (!isInc && !isDec) continue;
        e.preventDefault();
        e.stopPropagation();
        const delta = isInc ? ch.ui_step_ticks : -ch.ui_step_ticks;
        state.currentTicks[ch.id] = clampChannelTicks(ch, (state.currentTicks[ch.id] ?? 0) + delta);
        syncSliderDomFromTicks();
        scheduleSliderPush();
        return;
      }
    },
    { capture: true },
  );
}

function applySkillSnapshot(dom, state, snap, helpers) {
  const prevActive = state.activeExecution;
  const prevSimTest = state.simTest;
  state.lastSnap = snap;
  state.activeExecution = snap.active_skill || null;
  state.simTest = snap.sim_test?.active ? snap.sim_test : null;
  if (helpers.ownsCatalogLoader) helpers.catalogLoader.onSnapshot(snap);
  if (!isOrdinaryMotionAllowed(snap)) {
    helpers.clearSliderPush();
  }

  if (state.simTest) {
    const simSkillId = String(state.simTest.skill_id || "");
    const simStartedOrChanged = !prevSimTest || simSkillId !== state.lastSimTestSkillId;
    state.lastEndedSkillId = "";
    state.endedFromSimTest = false;
    if (simStartedOrChanged) {
      state.lastSimTestSkillId = simSkillId;
      helpers.clearSliderPush();
      setText(dom.inputStatusEl, "");
      if (
        simSkillId &&
        simSkillId !== state.selectedId &&
        state.catalog.some((s) => s.skill_id === simSkillId)
      ) {
        state.selectedId = simSkillId;
        if (dom.selectEl) dom.selectEl.value = state.selectedId;
        const entry = helpers.selectedEntry();
        helpers.renderWarnings(entry);
        helpers.renderSliders(entry);
      }
    }
    state.lastSyncedGeneration = activeGeneration(state.activeExecution);
  } else if (state.activeExecution) {
    state.lastSimTestSkillId = "";
    state.lastEndedSkillId = "";
    state.endedFromSimTest = false;
    const gen = activeGeneration(state.activeExecution);
    const st = String(state.activeExecution.state || "active").toLowerCase();
    const isNewExecution = gen !== state.lastSyncedGeneration || Boolean(prevSimTest);
    if (isNewExecution) {
      state.lastSyncedGeneration = gen;
      helpers.clearSliderPush();
      setText(dom.inputStatusEl, "");
      if (
        state.activeExecution.skill_id &&
        state.activeExecution.skill_id !== state.selectedId &&
        state.catalog.some((s) => s.skill_id === state.activeExecution.skill_id)
      ) {
        state.selectedId = state.activeExecution.skill_id;
        if (dom.selectEl) dom.selectEl.value = state.selectedId;
        const entry = helpers.selectedEntry();
        helpers.renderWarnings(entry);
        helpers.renderSliders(entry);
      } else {
        for (const ch of state.activeChannels) state.currentTicks[ch.id] = ch.default_ticks;
        helpers.syncSliderDomFromTicks();
      }
    }
    if (st === "stopping") {
      helpers.clearSliderPush();
    }
  } else {
    state.lastSimTestSkillId = "";
    state.lastSyncedGeneration = null;
    if (prevActive || prevSimTest) {
      state.lastEndedSkillId = prevSimTest?.skill_id || prevActive?.skill_id || "";
      state.endedFromSimTest = Boolean(prevSimTest);
      helpers.clearSliderPush();
      setText(dom.inputStatusEl, "");
      for (const ch of state.activeChannels) state.currentTicks[ch.id] = ch.default_ticks;
      helpers.syncSliderDomFromTicks();
    }
  }
  helpers.renderLiveStatus();
  helpers.renderSkillEvalBanner();
  helpers.syncControlsState();
}

const DEFAULT_ERROR_DISMISS_MS = 6000;

export function initSkillPanel(opts = {}) {
  const dom = collectSkillDom();
  if (!dom.panel) return;
  const errorDismissMs = Math.max(0, Number(opts?.errorDismissMs ?? DEFAULT_ERROR_DISMISS_MS));

  const state = {
    catalog: [],
    catalogState: null,
    selectedId: "",
    activeExecution: null,
    simTest: null,
    lastSimTestSkillId: "",
    lastSyncedGeneration: null,
    lastEndedSkillId: "",
    endedFromSimTest: false,
    idleNotice: null,
    errorTimer: null,
    lastSnap: null,
    requestInFlight: false,
    currentTicks: {},
    activeChannels: [],
  };

  const setSkillStatus = (message, tone = "info") => setStatusBanner(dom.statusEl, message, tone);

  function clearActionError() {
    if (state.errorTimer !== null) {
      clearTimeout(state.errorTimer);
      state.errorTimer = null;
    }
    setStatusBanner(dom.errorEl, "");
  }

  function showActionError(message) {
    clearActionError();
    if (!message) return;
    setStatusBanner(dom.errorEl, message, "error");
    if (errorDismissMs > 0) {
      state.errorTimer = setTimeout(() => {
        state.errorTimer = null;
        setStatusBanner(dom.errorEl, "");
      }, errorDismissMs);
    }
  }

  function setIdleNotice(message, tone = "info") {
    state.idleNotice = message ? { message, tone } : null;
    setSkillStatus(message, tone);
  }

  function renderLiveStatus() {
    const live = deriveLiveSkillStatus(state.lastSnap, {
      catalog: state.catalog,
      selectedId: state.selectedId,
      lastEndedSkillId: state.lastEndedSkillId,
      endedFromSimTest: state.endedFromSimTest,
    });
    if (live.message) {
      state.idleNotice = null;
      setSkillStatus(live.message, live.tone);
    } else if (state.idleNotice) {
      setSkillStatus(state.idleNotice.message, state.idleNotice.tone);
    } else {
      setSkillStatus("");
    }
  }

  function selectedEntry() {
    return state.catalog.find((s) => s.skill_id === state.selectedId) || state.catalog[0] || null;
  }

  function activeSkillEntry() {
    const activeSkillId = state.simTest?.active
      ? String(state.simTest.skill_id || "")
      : state.activeExecution
        ? String(state.activeExecution.skill_id || "")
        : "";
    return activeSkillId
      ? state.catalog.find((s) => s.skill_id === activeSkillId) || selectedEntry()
      : selectedEntry();
  }

  function buildControlInput() {
    const activeEntry = activeSkillEntry();
    const caps = deriveSkillCapabilities(activeEntry);
    const permissions = getSnapshotPermissions(state.lastSnap);
    return {
      permissions,
      activeExecution: state.activeExecution,
      simTest: state.simTest,
      hasCatalog: state.catalog.length > 0,
      catalogReady: Boolean(state.catalogState?.isCurrent),
      readyOff: state.lastSnap ? Boolean(state.lastSnap.ready_off) : true,
      selectedId: state.selectedId,
      supportsStop: caps.supportsStop,
      supportsSetInput: caps.supportsSetInput,
      requestInFlight: state.requestInFlight,
      hasPrepareUrl: Boolean(dom.prepareBtn?.dataset?.prepareUrl),
      motionMode: state.lastSnap?.motion_mode,
      motionPhase: state.lastSnap?.motion_phase,
      selectedEntryCheck:
        state.selectedId && state.lastSnap?.policy_entry && typeof state.lastSnap.policy_entry === "object"
          ? state.lastSnap.policy_entry[state.selectedId]
          : null,
    };
  }

  const canPushInput = () => Boolean(state.lastSnap && canSetInput(buildControlInput()));

  const inputSender = createCoalescedSender(async (next, sendEpoch) => {
    const isStale = () =>
      !canPushInput() ||
      sendEpoch !== inputSender.currentEpoch() ||
      next.generation !== activeGeneration(state.activeExecution);
    if (isStale()) return;
    try {
      const res = await postJson(API_ROUTES.SKILLS_INPUT, {
        generation: next.generation,
        channels: next.channels,
      });
      if (
        sendEpoch !== inputSender.currentEpoch() ||
        next.generation !== activeGeneration(state.activeExecution)
      ) {
        return;
      }
      if (res.ok) {
        setText(
          dom.inputStatusEl,
          isAllZeroRateTarget(state.activeChannels, next.channels) ? "Zeroed" : "Applied",
        );
      } else {
        setText(dom.inputStatusEl, formatApiError(res.data, "Rejected"));
      }
    } catch (err) {
      if (
        sendEpoch !== inputSender.currentEpoch() ||
        next.generation !== activeGeneration(state.activeExecution)
      ) {
        return;
      }
      setText(dom.inputStatusEl, err?.message || "Input request failed");
    }
  });

  function clearSliderPush() {
    inputSender.invalidate();
  }

  function scheduleSliderPush() {
    if (!canPushInput()) return;
    void inputSender.send({
      generation: activeGeneration(state.activeExecution),
      channels: { ...state.currentTicks },
    });
  }

  function syncControlsState() {
    applySkillControlState(dom, deriveSkillControlState(buildControlInput()));
  }

  function formatSkillEvalFailureReasons(ev) {
    const f = ev?.failures || {};
    return [
      ["body_group_contact", "contact"],
      ["self_collision", "self-collision"],
      ["joint_limit", "joint limit"],
      ["root_height", "height"],
    ]
      .filter(([k]) => Number(f[k]) > 0)
      .map(([k, label]) => `${f[k]} ${label}`);
  }

  function renderSkillEvalBanner() {
    if (!dom.evalEl) return;
    const ev = state.lastSnap?.skill_eval;
    const focusId = String((state.simTest?.active ? state.simTest.skill_id : "") || state.activeExecution?.skill_id || state.selectedId || "");
    if (!ev || typeof ev !== "object" || !focusId || String(ev.skill_id || "") !== focusId) {
      setStatusBanner(dom.evalEl, "");
      return;
    }
    const total = Number(ev.episodes) || 0;
    const passed = Number(ev.passed) || 0;
    const active = Number(ev.active_episodes) || 0;
    const running = Boolean(
      (state.simTest?.active && String(state.simTest.skill_id || "") === focusId) ||
        (state.activeExecution && String(state.activeExecution.skill_id || "") === focusId),
    );
    if (total <= 0) {
      setStatusBanner(dom.evalEl, running || active > 0 ? `Success rate: — (0/0${active > 0 ? ` · ${active} active` : ""})` : "", "info");
      return;
    }
    const parts = [`Success rate: ${Math.round((passed / total) * 100)}% (${passed}/${total})`];
    const rec = Number(ev.recovered) || 0;
    const br = Number(ev.braced) || 0;
    if (rec > 0 || br > 0) parts.push(`Recovered ${rec} · Braced ${br}`);
    const reasons = formatSkillEvalFailureReasons(ev);
    if (reasons.length > 0) parts.push(`Failed: ${reasons.join(", ")}`);
    if (active > 0) parts.push(`${active} active`);
    setStatusBanner(dom.evalEl, parts.join(" · "), passed < total ? "warn" : "info");
  }

  function renderWarnings(entry) {
    if (!dom.warningEl) return;
    const text = formatSkillWarnings(entry);
    dom.warningEl.hidden = !text;
    setText(dom.warningEl, text);
  }

  function syncSliderDomFromTicks() {
    if (!dom.inputChannelsEl) return;
    for (const ch of state.activeChannels) {
      const slider = dom.inputChannelsEl.querySelector(`input[data-channel-id="${ch.id}"]`);
      const out = dom.inputChannelsEl.querySelector(`output[data-channel-id="${ch.id}"]`);
      const val = state.currentTicks[ch.id] ?? ch.origin_ticks;
      if (slider) slider.value = String(val);
      if (out) out.textContent = formatChannelValue(ch, val);
    }
  }

  function renderSliders(entry) {
    renderSkillChannelSliders(dom, state, entry, scheduleSliderPush, syncControlsState);
  }

  const ownsCatalogLoader = !opts?.catalogLoader;
  const catalogLoader =
    opts?.catalogLoader ??
    createCatalogLoader({
      retry: true,
      initialRetryMs: opts?.initialRetryMs,
      maxRetryMs: opts?.maxRetryMs,
    });
  state.catalogState = catalogLoader.getCatalog();
  const unsubCatalog = catalogLoader.subscribe((skills, catalogState) => {
    const skillsChanged = skills !== state.catalog;
    state.catalogState = catalogState ?? catalogLoader.getCatalog();
    state.catalog = skills;
    if (!state.catalogState?.isCurrent) {
      clearSliderPush();
    }
    if (!skillsChanged || !dom.selectEl) {
      syncControlsState();
      return;
    }
    dom.selectEl.innerHTML = "";
    for (const skill of state.catalog) {
      const opt = document.createElement("option");
      opt.value = skill.skill_id;
      opt.textContent = skill.experimental
        ? `${skill.display_name || skill.skill_id} (experimental)`
        : skill.display_name || skill.skill_id;
      dom.selectEl.appendChild(opt);
    }
    if (state.catalog.length > 0) {
      const runningId = state.simTest?.skill_id || state.activeExecution?.skill_id || "";
      if (runningId && state.catalog.some((s) => s.skill_id === runningId)) {
        state.selectedId = runningId;
      } else if (!state.catalog.some((s) => s.skill_id === state.selectedId)) {
        state.selectedId = state.catalog[0].skill_id;
      }
      dom.selectEl.value = state.selectedId;
      const entry = selectedEntry();
      renderWarnings(entry);
      renderSliders(entry);
    }
    renderLiveStatus();
    syncControlsState();
  });

  const helpers = {
    setIdleNotice,
    showActionError,
    clearActionError,
    clearSliderPush,
    selectedEntry,
    syncControlsState,
    renderLiveStatus,
    renderSkillEvalBanner,
    renderWarnings,
    renderSliders,
    syncSliderDomFromTicks,
    catalogLoader,
    ownsCatalogLoader,
  };

  dom.selectEl?.addEventListener("change", () => {
    clearSliderPush();
    clearActionError();
    state.selectedId = dom.selectEl.value;
    state.idleNotice = null;
    const entry = selectedEntry();
    renderWarnings(entry);
    renderSliders(entry);
    renderLiveStatus();
    renderSkillEvalBanner();
    syncControlsState();
  });
  dom.zeroBtn?.addEventListener("click", () => {
    if (!canPushInput()) return;
    state.currentTicks = zeroRateChannelTicks(state.activeChannels, state.currentTicks);
    syncSliderDomFromTicks();
    scheduleSliderPush();
  });

  bindSkillActionButtons(dom, state, helpers);
  bindSkillHotkeys(state, canPushInput, syncSliderDomFromTicks, scheduleSliderPush);
  syncControlsState();
  if (ownsCatalogLoader && !catalogLoader.isLoaded()) void catalogLoader.load({ force: false });
  const unsubSnap = onStateSnapshot((snap) => applySkillSnapshot(dom, state, snap, helpers));

  return {
    stop() {
      clearActionError();
      unsubSnap();
      unsubCatalog();
      if (ownsCatalogLoader) catalogLoader.stop();
    },
  };
}
