/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

/**
 * Pure leaf integer-lattice channel normalization, formatting, and control-state
 * derivation helpers for the Skill panel.
 */

import { deriveSnapshotPermissions, formatMeasurement } from "./dom.js";

const LIVE_DEFAULT_PERMISSIONS = deriveSnapshotPermissions({ core_connected: true, stale: false });

// Canonical integer-domain bounds and zero-rounding tick-to-physical conversion
// matching Rust (`onboard-skill-sdk::canonical`).
export const SAFE_TICK_MIN = -1_000_000_000;
export const SAFE_TICK_MAX = 1_000_000_000;
export const SCALE_EXP_MIN = -6;
export const SCALE_EXP_MAX = 0;
export const DENOM = Object.freeze([1, 10, 100, 1_000, 10_000, 100_000, 1_000_000]);

export const ALLOWED_HOTKEYS = Object.freeze(
  new Set([
    "ArrowUp",
    "ArrowDown",
    "ArrowLeft",
    "ArrowRight",
    "KeyW",
    "KeyA",
    "KeyS",
    "KeyD",
    "KeyQ",
    "KeyE",
  ]),
);

export function isSafeTick(value) {
  return Number.isInteger(value) && value >= SAFE_TICK_MIN && value <= SAFE_TICK_MAX;
}

export function ticksToPhysical(ticks, scaleExp) {
  if (!isSafeTick(ticks)) {
    throw new RangeError("ticks outside safe domain [-10^9, 10^9]");
  }
  if (!Number.isInteger(scaleExp) || scaleExp < SCALE_EXP_MIN || scaleExp > SCALE_EXP_MAX) {
    throw new RangeError("scale_exp must be in [-6, 0]");
  }
  return ticks / DENOM[-scaleExp];
}

export function channelGridBounds(spec) {
  const min = Number(spec.min_ticks);
  const max = Number(spec.max_ticks);
  const origin = Number(spec.origin_ticks ?? 0);
  const step = Math.max(1, Math.trunc(Number(spec.step_ticks ?? 1)));
  const firstIdx = Math.ceil((min - origin) / step);
  const lastIdx = Math.floor((max - origin) / step);
  return { origin, step, firstIdx, lastIdx, hasValidGrid: firstIdx <= lastIdx };
}

export function isChannelTickAligned(spec, ticks) {
  if (!isSafeTick(ticks)) return false;
  const min = Number(spec.min_ticks);
  const max = Number(spec.max_ticks);
  const origin = Number(spec.origin_ticks ?? 0);
  const step = Math.max(1, Math.trunc(Number(spec.step_ticks ?? 1)));
  return ticks >= min && ticks <= max && (ticks - origin) % step === 0;
}

export function isZeroValid(spec) {
  return isChannelTickAligned(spec, 0);
}

export function clampChannelTicks(spec, rawTicks) {
  const { origin, step, firstIdx, lastIdx, hasValidGrid } = channelGridBounds(spec);
  if (!hasValidGrid) {
    const def = Number(spec.default_ticks);
    return Number.isFinite(def) ? Math.round(def) : origin;
  }
  const target = Number.isFinite(rawTicks) ? rawTicks : origin;
  const rawIdx = Math.round((target - origin) / step);
  const clampedIdx = Math.max(firstIdx, Math.min(lastIdx, rawIdx));
  return origin + clampedIdx * step;
}

export function formatChannelValue(spec, ticks) {
  const scale = Number.isInteger(spec.scale_exp) ? spec.scale_exp : 0;
  const physical = ticksToPhysical(ticks, scale);
  const unit = typeof spec.unit === "string" && spec.unit ? ` ${spec.unit}` : "";
  return formatMeasurement(physical, unit);
}

export function normalizeSkillChannels(entry) {
  const channels = entry?.interface?.channels ?? [];
  if (!Array.isArray(channels)) return [];
  const out = [];
  for (const ch of channels) {
    if (!ch || typeof ch.id !== "string" || !isSafeTick(ch.min_ticks) || !isSafeTick(ch.max_ticks)) continue;
    if (ch.min_ticks > ch.max_ticks) continue;
    const stepTicks = isSafeTick(ch.step_ticks) && ch.step_ticks > 0 ? ch.step_ticks : 1;
    const uiStepTicks = isSafeTick(ch.ui_step_ticks) && ch.ui_step_ticks > 0 ? ch.ui_step_ticks : stepTicks;
    const originTicks = isSafeTick(ch.origin_ticks) ? ch.origin_ticks : 0;
    const defaultTicks = isSafeTick(ch.default_ticks) ? ch.default_ticks : originTicks;
    const scaleExp = Number.isInteger(ch.scale_exp) ? ch.scale_exp : 0;
    const hotkeys = {};
    if (ch.hotkeys && typeof ch.hotkeys === "object") {
      for (const [dir, code] of Object.entries(ch.hotkeys)) {
        if (ALLOWED_HOTKEYS.has(code)) hotkeys[dir] = code;
      }
    }
    out.push({
      id: ch.id,
      label: typeof ch.label === "string" && ch.label ? ch.label : ch.id,
      unit: typeof ch.unit === "string" ? ch.unit : "",
      dynamics: ch.dynamics === "target" ? "target" : "rate",
      scale_exp: scaleExp,
      min_ticks: ch.min_ticks,
      max_ticks: ch.max_ticks,
      origin_ticks: originTicks,
      default_ticks: defaultTicks,
      step_ticks: stepTicks,
      ui_step_ticks: uiStepTicks,
      hotkeys,
    });
  }
  return out;
}

/**
 * Sets ONLY `Rate` channels whose valid integer grid covers aligned physical `0`
 * (`min_ticks <= 0 <= max_ticks` AND `(0 - origin_ticks) % step_ticks === 0`),
 * leaving `Target` channels and non-zero/unaligned rate domains completely untouched.
 */
export function zeroRateChannelTicks(channels, currentTicks = {}) {
  const next = { ...currentTicks };
  for (const ch of channels) {
    if (ch.dynamics !== "rate") continue;
    if (isZeroValid(ch)) {
      next[ch.id] = 0;
    }
  }
  return next;
}

/**
 * Returns `true` iff there is at least one `Rate` channel with valid aligned physical `0`
 * and every such `Rate` channel currently equals integer `0`.
 */
export function isAllZeroRateTarget(channels, target) {
  let hasZeroableRate = false;
  for (const ch of channels) {
    if (ch.dynamics !== "rate") continue;
    if (!isZeroValid(ch)) continue;
    hasZeroableRate = true;
    const val = target[ch.id] ?? ch.default_ticks;
    if (val !== 0) return false;
  }
  return hasZeroableRate;
}

/**
 * Derive authoritative Stop & SetInput capabilities strictly from published `stop_behavior`
 * (`"zero_rates"` | `"hold_current_targets"` | `"cancel_only"`) and `channels`.
 */
export function deriveSkillCapabilities(entry) {
  const iface = entry?.interface && typeof entry.interface === "object" ? entry.interface : null;
  const stopBehavior = String(iface?.stop_behavior ?? "").toLowerCase();
  const executionModel = String(iface?.execution_model ?? "").toLowerCase();
  const hasChannels = normalizeSkillChannels(entry).length > 0;

  const supportsStop = stopBehavior === "zero_rates" || stopBehavior === "hold_current_targets";
  const supportsSetInput = hasChannels;
  const supportsStart = true;

  return {
    executionModel,
    stopBehavior,
    supportsStart,
    supportsStop,
    supportsSetInput,
  };
}

function resolvePermissionFacts(permissions) {
  const perms =
    permissions && typeof permissions === "object"
      ? permissions
      : LIVE_DEFAULT_PERMISSIONS;
  const connected = Boolean(perms.connected);
  const telemetryFresh = connected && Boolean(perms.telemetryFresh);
  const latched = Boolean(perms.estopLatched);
  const motionAllowed = telemetryFresh && Boolean(perms.motionAllowed);
  return {
    connected,
    telemetryFresh,
    motionAllowed,
    estopLatched: latched,
    disconnected: !connected,
    stale: connected && !telemetryFresh,
    inhibited: Boolean(perms.inhibited || latched || (telemetryFresh && !motionAllowed)),
  };
}

/**
 * Single authoritative predicate governing skill live channel input across sliders,
 * hotkeys, Zero button, and the outgoing push path (consuming `snap.permissions` SSOT).
 */
export function canSetInput({
  permissions = null,
  requestInFlight = false,
  activeExecution = null,
  simTest = null,
  selectedId = "",
  supportsSetInput = true,
  catalogReady = true,
} = {}) {
  if (simTest?.active) return false;
  if (!catalogReady || requestInFlight) return false;
  const facts = resolvePermissionFacts(permissions);
  const running = Boolean(activeExecution);
  const activeSkillId = running ? String(activeExecution.skill_id || "") : "";
  const execState = String(activeExecution?.state || "").toLowerCase();
  return Boolean(
    supportsSetInput &&
      running &&
      Boolean(selectedId) &&
      activeSkillId === selectedId &&
      facts.motionAllowed &&
      execState === "active",
  );
}

export function formatSkillWarnings(entry) {
  const raw = Array.isArray(entry?.warnings) ? entry.warnings : [];
  const warnings = raw
    .map((w) => (typeof w === "string" ? w.trim() : typeof w?.text === "string" ? w.text.trim() : ""))
    .filter(Boolean);
  const parts = [];
  if (entry?.experimental && !warnings.some((w) => /^experimental\b/i.test(w))) {
    parts.push("Experimental skill");
  }
  parts.push(...warnings);
  return parts.join(" · ");
}

export function formatMotionPhase(phase) {
  switch (String(phase || "").toLowerCase()) {
    case "active":
      return "Active";
    case "stopping":
      return "Stopping";
    case "hold_settled":
      return "Holding";
    case "completed":
      return "Completed";
    case "idle":
      return "Standby";
    default: {
      const clean = String(phase || "").replace(/_/g, " ").trim();
      return clean ? clean.charAt(0).toUpperCase() + clean.slice(1) : "Active";
    }
  }
}

/**
 * Returns true iff a fresh, connected live snapshot proves physical torque-off (`ready_off === true`
 * and zero energized body joints). Never reports "Torque released" while unconfirmed, stale, or
 * disconnected (P1-20).
 */
export function isTorqueReleaseConfirmed(snap) {
  if (!snap || typeof snap !== "object") return false;
  if (snap.sse_disconnected === true || snap.core_connected === false) return false;
  if (snap.stale === true || snap.fresh === false) return false;
  if (snap.safety?.body_fresh === false) return false;
  if (snap.ready_off !== true) return false;
  if (Array.isArray(snap.joints) && snap.joints.some((j) => j && j.torque_on === true)) {
    return false;
  }
  if (Number(snap.joints?.torque_on_count ?? 0) > 0) return false;
  if (Number(snap.joint_torque_on_mask ?? 0) !== 0) return false;
  return true;
}

export function formatTerminationReason(reason, opts = null) {
  switch (String(reason || "").toLowerCase()) {
    case "":
    case "none":
      return "";
    case "completed":
      return "Completed";
    case "stopped":
      return "Stopped";
    case "cancelled":
    case "released":
    case "operator_cancelled":
      return opts?.releaseConfirmed === false ? "Releasing torque..." : "Torque released";
    case "safety_fault":
      return "Safety fault";
    case "inference_missed":
      return "Inference missed";
    case "e_stop":
      return "E-Stop";
    case "fall_protected":
      return "Fall protected";
    default: {
      const clean = String(reason).replace(/_/g, " ").trim();
      return clean ? clean.charAt(0).toUpperCase() + clean.slice(1) : "";
    }
  }
}

export function isSettledPhase(phase) {
  const st = String(phase || "").toLowerCase();
  return st === "hold_settled" || st === "completed";
}

export function formatKeyShort(code) {
  switch (String(code || "")) {
    case "ArrowUp":
      return "↑";
    case "ArrowDown":
      return "↓";
    case "ArrowLeft":
      return "←";
    case "ArrowRight":
      return "→";
    default:
      return String(code || "")
        .replace(/^Key/, "")
        .replace(/^Arrow/, "");
  }
}

function derivePhaseBadge({
  estopLatched,
  inhibited,
  stale,
  disconnected,
  simTestActive,
  running,
  execState,
  isSettled,
  readyOff,
  motionMode,
  motionPhase,
  selectedEntryCheck = null,
}) {
  if (disconnected) {
    return { state: "unavailable", label: "Offline" };
  }
  if (estopLatched) {
    return { state: "unavailable", label: "E-Stop" };
  }
  if (inhibited) {
    return { state: "unavailable", label: "Inhibited" };
  }
  if (stale) {
    return { state: "stale", label: "Stale" };
  }
  if (simTestActive) {
    return { state: "available", label: "Auto test" };
  }
  if (running) {
    return {
      state: execState === "stopping" || isSettled ? "stale" : "available",
      label: formatMotionPhase(execState),
    };
  }
  if (!readyOff) {
    if (motionMode === "playback") {
      const phaseNorm = String(motionPhase || "").toLowerCase();
      if (isSettledPhase(phaseNorm)) {
        if (selectedEntryCheck && selectedEntryCheck.ready === false) {
          return { state: "stale", label: "Pose off" };
        }
        return { state: "available", label: "Pose ready" };
      }
      if (phaseNorm === "active") {
        return { state: "stale", label: "Preparing" };
      }
      return { state: "stale", label: "Playback" };
    }
    return {
      state: "stale",
      label: "Manual",
    };
  }
  return { state: "idle", label: "Standby" };
}

function deriveSkillContext({ activeExecution, simTest = null, readyOff, selectedId }) {
  const simTestActive = Boolean(simTest?.active);
  const running = Boolean(activeExecution) || simTestActive;
  const activeSkillId = simTestActive
    ? String(simTest.skill_id || "")
    : activeExecution
      ? String(activeExecution.skill_id || "")
      : "";
  const hasSelection = Boolean(selectedId);
  const execState = simTestActive
    ? "active"
    : String(activeExecution?.state || "").toLowerCase();
  return {
    simTestActive,
    running,
    energized: running || !readyOff,
    sameSelected: running && hasSelection && activeSkillId === selectedId,
    diffSelected: running && hasSelection && activeSkillId !== selectedId,
    execState,
    isSettled: simTestActive ? false : isSettledPhase(execState),
  };
}

function deriveActionButtonFlags(
  ctx,
  {
    estopLatched,
    inhibited,
    stale,
    disconnected,
    hasCatalog,
    catalogReady = true,
    supportsStop,
    requestInFlight,
    hasPrepareUrl = false,
  },
) {
  const blocked = Boolean(requestInFlight);
  const ordinaryBlocked = blocked || estopLatched || inhibited || stale || disconnected;
  const catalogBlocked = !hasCatalog || !catalogReady;
  const canStart = !ctx.running || ctx.diffSelected || ctx.isSettled;
  const showStop = ctx.running && ctx.sameSelected && Boolean(supportsStop) && !ctx.isSettled;
  // Safety exits (`Stop`, `Release torque`) remain reachable during Stale/Disconnected/Stale catalog.
  const safetyExitReachable = ctx.energized || stale || disconnected;
  return {
    startHidden: !canStart,
    startDisabled: ordinaryBlocked || catalogBlocked,
    startLabel: ctx.diffSelected ? "Switch" : "Start",
    stopHidden: !showStop,
    stopDisabled: blocked || estopLatched || !ctx.running || !supportsStop || ctx.execState === "stopping",
    cancelHidden: !safetyExitReachable,
    cancelDisabled: blocked || !safetyExitReachable,
    cancelLabel: "Release torque",
    prepareHidden: !hasPrepareUrl,
    prepareDisabled: ordinaryBlocked || !hasPrepareUrl || catalogBlocked,
  };
}

/**
 * Pure control-surface state derivation for the Skill panel action bar, selector,
 * sliders, prepare-pose button, and phase pill.
 */
export function deriveSkillControlState(input) {
  const {
    permissions = null,
    simTest = null,
    hasCatalog,
    catalogReady = true,
    readyOff,
    requestInFlight = false,
    motionMode,
    motionPhase,
    selectedEntryCheck = null,
    activeEntry = null,
  } = input;
  const entryCaps = activeEntry ? deriveSkillCapabilities(activeEntry) : null;
  const supportsStop =
    typeof input.supportsStop === "boolean"
      ? input.supportsStop
      : Boolean(entryCaps?.supportsStop);
  const supportsSetInput =
    typeof input.supportsSetInput === "boolean"
      ? input.supportsSetInput
      : entryCaps
        ? entryCaps.supportsSetInput
        : true;
  const facts = resolvePermissionFacts(permissions);
  const ctx = deriveSkillContext(input);
  const buttons = deriveActionButtonFlags(ctx, {
    ...input,
    supportsStop,
    catalogReady: Boolean(catalogReady),
    requestInFlight: Boolean(requestInFlight),
    estopLatched: facts.estopLatched,
    inhibited: facts.inhibited,
    stale: facts.stale,
    disconnected: facts.disconnected,
  });
  const phase = derivePhaseBadge({
    estopLatched: facts.estopLatched,
    inhibited: facts.inhibited,
    stale: facts.stale,
    disconnected: facts.disconnected,
    simTestActive: ctx.simTestActive,
    running: ctx.running,
    execState: ctx.execState,
    isSettled: ctx.isSettled,
    readyOff,
    motionMode,
    motionPhase,
    selectedEntryCheck,
  });

  return {
    selectDisabled: !hasCatalog || !catalogReady || Boolean(requestInFlight),
    ...buttons,
    slidersEnabled: canSetInput({
      permissions,
      requestInFlight: Boolean(requestInFlight),
      activeExecution: input.activeExecution,
      simTest,
      selectedId: input.selectedId,
      supportsSetInput,
      catalogReady: Boolean(catalogReady),
    }),
    phaseState: phase.state,
    phaseLabel: phase.label,
  };
}

/**
 * Pure SSE-derived status banner for `#skill-status`, cleanly separated from
 * transient action error feedback and `#skill-eval` metrics.
 */
export function deriveLiveSkillStatus(
  snap,
  { catalog = [], selectedId = "", lastEndedSkillId = "", endedFromSimTest = false } = {},
) {
  if (!snap || typeof snap !== "object") return { message: "", tone: "info" };
  const displayName = (skillId) => {
    const hit = catalog.find((s) => s.skill_id === skillId);
    return hit?.display_name || skillId;
  };
  const hasEvalFail = (skillId) => {
    const ev = snap.skill_eval;
    if (!ev || String(ev.skill_id || "") !== String(skillId || "")) return false;
    const total = Number(ev.episodes) || 0;
    const passed = Number(ev.passed) || 0;
    return total > 0 && passed < total;
  };

  if (snap.sim_test?.active) {
    const skillId = String(snap.sim_test.skill_id || "");
    const activeName = displayName(skillId);
    const rawPhase = String(snap.sim_test.phase || "").trim();
    const phaseDetail = rawPhase ? ` (${rawPhase.replace(/_/g, " ")})` : "";
    const suffix =
      selectedId && skillId && selectedId !== skillId
        ? ` · Switch to ${displayName(selectedId)}`
        : "";
    return {
      message: `${activeName} · Auto test${phaseDetail}${suffix}`,
      tone: hasEvalFail(skillId) ? "warn" : "info",
    };
  }

  if (snap.fall_reflex?.active === true) {
    return { message: "Fall protection · Bracing", tone: "warn" };
  }

  if (snap.active_skill) {
    const skillId = String(snap.active_skill.skill_id || "");
    const st = String(snap.active_skill.state || "active").toLowerCase();
    const detail =
      st === "hold_settled"
        ? "Holding stance"
        : st === "completed"
          ? "Completed · Holding"
          : formatMotionPhase(st);
    const guardTag = snap.fall_reflex?.armed === true ? " · Fall guard armed" : "";
    const activeName = displayName(skillId);
    const suffix =
      selectedId && skillId && selectedId !== skillId
        ? ` · Switch to ${displayName(selectedId)}`
        : "";
    return {
      message: `${activeName} · ${detail}${guardTag}${suffix}`,
      tone: st === "stopping" || hasEvalFail(skillId) ? "warn" : "info",
    };
  }

  if (snap.motion_mode === "playback") {
    const phaseNorm = String(snap.motion_phase || "").toLowerCase();
    if (isSettledPhase(phaseNorm)) {
      const check =
        selectedId && snap.policy_entry && typeof snap.policy_entry === "object"
          ? snap.policy_entry[selectedId]
          : null;
      if (check && check.ready === false) {
        const detail = check.reason ? ` · ${check.reason}` : " · Entry pose not matched";
        return { message: `Holding stance${detail}`, tone: "warn" };
      }
      return { message: "Pose ready · Holding entry stance", tone: "info" };
    }
    if (phaseNorm === "active") {
      return { message: "Preparing pose…", tone: "info" };
    }
    return { message: "", tone: "info" };
  }

  const releaseConfirmed = isTorqueReleaseConfirmed(snap);
  const reason = formatTerminationReason(snap.termination_reason, { releaseConfirmed });
  if (reason) {
    const isOk = String(snap.termination_reason || "").toLowerCase() === "completed";
    const prefix = lastEndedSkillId ? `${displayName(lastEndedSkillId)} · ` : "";
    return { message: `${prefix}${reason}`, tone: isOk ? "info" : "warn" };
  }
  if (endedFromSimTest && lastEndedSkillId) {
    return { message: `${displayName(lastEndedSkillId)} · Standby`, tone: "info" };
  }
  return { message: "", tone: "info" };
}
