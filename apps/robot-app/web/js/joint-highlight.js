/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

/**
 * Zero-hardcode 3D URDF joint alert highlighting & HUD summary for live/latched faults,
 * energized/standby physical limit violations (with hysteresis), and skill entry-pose checks.
 */

const RAD_TO_DEG = 180 / Math.PI;
const LIMIT_ENTER_MARGIN_RAD = 0.03;
const LIMIT_EXIT_MARGIN_RAD = 0.015;
const MAX_EXPLICIT_NAMES = 4;

function fmtDeg1(rad) {
  const d = rad * RAD_TO_DEG;
  const rounded = Math.round(d * 10) / 10;
  return `${(Object.is(rounded, -0) ? 0 : rounded).toFixed(1)}°`;
}

function formatNameList(names) {
  if (names.length <= MAX_EXPLICIT_NAMES) return names.join(", ");
  return `${names.slice(0, MAX_EXPLICIT_NAMES).join(", ")} +${names.length - MAX_EXPLICIT_NAMES} more`;
}

function formatLimitList(records) {
  if (records.length === 1) {
    const r = records[0];
    return `${r.name} ${r.pos} ${r.range}`;
  }
  return formatNameList(records.map((r) => `${r.name} ${r.pos}`));
}

function normalizeAlertOptions(optionsOrSkillId) {
  if (typeof optionsOrSkillId === "string") {
    return { selectedSkillId: optionsOrSkillId, activeTab: "", prevLimitJoints: null };
  }
  if (optionsOrSkillId && typeof optionsOrSkillId === "object") {
    return {
      selectedSkillId: String(optionsOrSkillId.selectedSkillId || ""),
      activeTab: String(optionsOrSkillId.activeTab || ""),
      prevLimitJoints: optionsOrSkillId.prevLimitJoints instanceof Set ? optionsOrSkillId.prevLimitJoints : null,
    };
  }
  return { selectedSkillId: "", activeTab: "", prevLimitJoints: null };
}

/** Reads the currently selected inspector tab (`joints` | `skills` | `agent` | `tools`) from DOM. */
export function readActiveInspectorTab() {
  if (typeof document === "undefined") return "";
  return document.querySelector('.inspector-tabs .tab-btn[aria-selected="true"]')?.dataset?.tab || "";
}

/**
 * Derives per-joint alert severity and structured HUD text strictly from SSOT snapshot telemetry.
 *
 * Display policy:
 * - Stale / offline telemetry clears all alerts (no ghost highlights).
 * - Live hardware faults (`danger`) and recovered latched faults (`warn`, prompting Clear E-Stop)
 *   are always shown across all tabs and list affected joint names explicitly (no cryptic `(+1)`).
 * - Physical limit breaches use hysteresis (`0.03 rad` enter / `0.015 rad` exit) and distinguish
 *   energized/active (`danger`) from torque-off standby (`warn`).
 * - Skill entry-pose mismatches (`warn`) appear ONLY on the `skills` tab (or unspecified tab) when
 *   not actively walking/transitioning and not safety-inhibited.
 */
export function collectJointAlerts(obs, optionsOrSkillId = "") {
  const byJoint = new Map();
  const limitJoints = new Set();
  if (!obs || obs.core_connected === false || obs.stale === true) {
    return { byJoint, limitJoints, summary: "", detail: "", topTone: "" };
  }

  const { selectedSkillId, activeTab, prevLimitJoints } = normalizeAlertOptions(optionsOrSkillId);
  const joints = Array.isArray(obs.joints) ? obs.joints : [];
  const liveFaults = [];
  const encoderWraps = [];
  const latchedFaults = [];
  const activeLimits = [];
  const standbyLimits = [];

  for (const j of joints) {
    if (!j || typeof j.name !== "string" || !j.name) continue;
    const isLiveFault = j.live_fault === true;
    const isLatchedFault = !isLiveFault && j.latched_fault === true;
    const isPositionInvalid = j.position_invalid === true && j.valid !== true;

    if (isLiveFault) {
      liveFaults.push(j.name);
      byJoint.set(j.name, "danger");
    } else if (isLatchedFault) {
      latchedFaults.push(j.name);
      if (!byJoint.has(j.name)) byJoint.set(j.name, "warn");
    }
    if (isPositionInvalid) {
      const raw = Number.isInteger(j.raw_position_word) ? ` (raw ${j.raw_position_word})` : "";
      encoderWraps.push({ name: j.name, label: `${j.name}${raw}` });
      byJoint.set(j.name, "danger");
    }

    if (
      j.valid === true &&
      Number.isFinite(j.position_rad) &&
      Number.isFinite(j.min_rad) &&
      Number.isFinite(j.max_rad) &&
      j.min_rad < j.max_rad
    ) {
      const margin = prevLimitJoints?.has(j.name) ? LIMIT_EXIT_MARGIN_RAD : LIMIT_ENTER_MARGIN_RAD;
      if (j.position_rad < j.min_rad - margin || j.position_rad > j.max_rad + margin) {
        limitJoints.add(j.name);
        const rec = {
          name: j.name,
          pos: fmtDeg1(j.position_rad),
          range: `[${fmtDeg1(j.min_rad)}..${fmtDeg1(j.max_rad)}]`,
        };
        const energized = obs.motion_active === true || j.torque_on === true;
        if (energized) {
          activeLimits.push(rec);
          byJoint.set(j.name, "danger");
        } else {
          standbyLimits.push(rec);
          if (!byJoint.has(j.name)) byJoint.set(j.name, "warn");
        }
      }
    }
  }

  let entryAlert = null;
  const tabAllowed = !activeTab || activeTab === "skills";
  const phaseNorm = String(obs.motion_phase || "").toLowerCase();
  const holdingStance = obs.motion_mode === "playback" && (phaseNorm === "settled" || phaseNorm === "holding");
  const motionAllowsEntry = obs.motion_active !== true || holdingStance;
  const safety = obs.safety && typeof obs.safety === "object" ? obs.safety : {};
  const safetyInhibited =
    safety.estop_latched === true || safety.boot_inhibited === true || safety.output_inhibited === true;

  if (tabAllowed && motionAllowsEntry && !safetyInhibited && selectedSkillId) {
    const entry =
      obs.policy_entry && typeof obs.policy_entry === "object" ? obs.policy_entry[selectedSkillId] : null;
    if (entry && entry.ready === false) {
      const jointName = typeof entry.joint === "string" ? entry.joint : "";
      const reason = String(entry.reason || (jointName ? `${jointName} pose off` : ""));
      if (jointName && !byJoint.has(jointName)) {
        byJoint.set(jointName, "warn");
      }
      if (reason) {
        entryAlert = { joint: jointName, reason };
      }
    }
  }

  const groups = [];
  if (liveFaults.length > 0) {
    groups.push({
      tone: "danger",
      shortTag: `${liveFaults.length} active fault`,
      summary:
        liveFaults.length === 1
          ? `Active fault: ${liveFaults[0]}`
          : `Active faults (${liveFaults.length}): ${formatNameList(liveFaults)}`,
      detail: `Active faults (${liveFaults.length}): ${liveFaults.join(", ")}`,
    });
  }
  if (encoderWraps.length > 0) {
    groups.push({
      tone: "danger",
      shortTag: `${encoderWraps.length} encoder wrap`,
      summary:
        encoderWraps.length === 1
          ? `Encoder wrap: ${encoderWraps[0].label}`
          : `Encoder wrap (${encoderWraps.length}): ${formatNameList(encoderWraps.map((r) => r.label))}`,
      detail: `Encoder wrap (position invalid): ${encoderWraps.map((r) => r.label).join(", ")}`,
    });
  }
  if (activeLimits.length > 0) {
    groups.push({
      tone: "danger",
      shortTag: `${activeLimits.length} limit`,
      summary:
        activeLimits.length === 1
          ? `Limit exceeded: ${formatLimitList(activeLimits)}`
          : `Limits exceeded (${activeLimits.length}): ${formatLimitList(activeLimits)}`,
      detail: `Limits exceeded: ${activeLimits.map((r) => `${r.name} ${r.pos} ${r.range}`).join(", ")}`,
    });
  }
  if (latchedFaults.length > 0) {
    groups.push({
      tone: "warn",
      shortTag: `${latchedFaults.length} latched fault`,
      summary:
        latchedFaults.length === 1
          ? `Fault recovered (Clear E-Stop): ${latchedFaults[0]}`
          : `Faults recovered (Clear E-Stop · ${latchedFaults.length}): ${formatNameList(latchedFaults)}`,
      detail: `Recovered latched faults (press Clear E-Stop): ${latchedFaults.join(", ")}`,
    });
  }
  if (standbyLimits.length > 0) {
    groups.push({
      tone: "warn",
      shortTag: `${standbyLimits.length} standby limit`,
      summary:
        standbyLimits.length === 1
          ? `Out of limit (standby): ${formatLimitList(standbyLimits)}`
          : `Out of limit (standby · ${standbyLimits.length}): ${formatLimitList(standbyLimits)}`,
      detail: `Out of limit (standby): ${standbyLimits.map((r) => `${r.name} ${r.pos} ${r.range}`).join(", ")}`,
    });
  }
  if (entryAlert) {
    groups.push({
      tone: "warn",
      shortTag: "entry pose off",
      summary: `Entry pose: ${entryAlert.reason}`,
      detail: `Entry pose mismatch: ${entryAlert.reason}`,
    });
  }

  if (groups.length === 0) {
    return { byJoint, limitJoints, summary: "", detail: "", topTone: "" };
  }
  const primary = groups[0];
  const secondary = groups.slice(1).map((g) => g.shortTag).join(" · ");
  return {
    byJoint,
    limitJoints,
    summary: secondary ? `${primary.summary} · ${secondary}` : primary.summary,
    detail: groups.map((g) => g.detail).join("\n"),
    topTone: primary.tone,
  };
}

function collectDirectChildMeshes(pivotNode) {
  const meshes = [];
  const children = Array.isArray(pivotNode?.children) ? pivotNode.children : [];
  for (const child of children) {
    if (child?.isMesh) {
      meshes.push(child);
      continue;
    }
    const grandChildren = Array.isArray(child?.children) ? child.children : [];
    for (const gc of grandChildren) {
      if (gc?.isMesh) meshes.push(gc);
    }
  }
  return meshes;
}

/**
 * Highlights affected URDF child link meshes directly on the 3D robot model without mutating
 * shared CAD materials permanently (restores exact original materials when alerts clear).
 */
export function createJointHighlighter(THREE, jointPivots) {
  const meshMap = new Map();
  for (const [feedbackName, binding] of jointPivots.entries()) {
    const meshes = collectDirectChildMeshes(binding?.node);
    if (meshes.length > 0) meshMap.set(feedbackName, meshes);
  }
  const activeMats = new Map();
  let prevLimitJoints = new Set();
  let lastSummary = "";
  let lastDetail = "";
  let lastTone = "";

  function restoreMesh(mesh) {
    const rec = activeMats.get(mesh);
    if (!rec) return;
    mesh.material = rec.orig;
    rec.clone?.dispose?.();
    activeMats.delete(mesh);
  }

  function applyTint(mesh, severity) {
    const existing = activeMats.get(mesh);
    if (existing?.severity === severity) return;
    restoreMesh(mesh);
    const orig = mesh.material;
    if (!orig || typeof orig.clone !== "function") return;
    const clone = orig.clone();
    const hex = severity === "danger" ? 0xef4444 : 0xf59e0b;
    if (clone.emissive?.setHex) {
      clone.emissive.setHex(hex);
      clone.emissiveIntensity = severity === "danger" ? 0.72 : 0.52;
    } else if (typeof THREE?.Color === "function") {
      clone.emissive = new THREE.Color(hex);
      clone.emissiveIntensity = severity === "danger" ? 0.72 : 0.52;
    }
    mesh.material = clone;
    activeMats.set(mesh, { orig, clone, severity });
  }

  return {
    apply(obs, optionsOrSkillId = "") {
      const norm = normalizeAlertOptions(optionsOrSkillId);
      const alerts = collectJointAlerts(obs, { ...norm, prevLimitJoints });
      prevLimitJoints = alerts.limitJoints;
      const keep = new Set();
      for (const [jointName, severity] of alerts.byJoint.entries()) {
        const meshes = meshMap.get(jointName);
        if (!meshes) continue;
        for (const m of meshes) {
          keep.add(m);
          applyTint(m, severity);
        }
      }
      for (const mesh of Array.from(activeMats.keys())) {
        if (!keep.has(mesh)) restoreMesh(mesh);
      }
      lastSummary = alerts.summary;
      lastDetail = alerts.detail;
      lastTone = alerts.topTone;
      return alerts;
    },
    clear() {
      for (const mesh of Array.from(activeMats.keys())) restoreMesh(mesh);
      prevLimitJoints = new Set();
      lastSummary = "";
      lastDetail = "";
      lastTone = "";
    },
    getSummary() {
      return { summary: lastSummary, detail: lastDetail, tone: lastTone };
    },
  };
}

/** Updates the floating 3D HUD joint-alert pill without thrashing DOM text. */
export function syncJointAlertBadge(badgeEl, alert) {
  if (!badgeEl) return;
  const summary = alert?.summary || "";
  badgeEl.hidden = !summary;
  if (!summary) {
    if (badgeEl.title) badgeEl.title = "";
    return;
  }
  if (badgeEl.dataset.tone !== alert.tone) badgeEl.dataset.tone = alert.tone;
  if (badgeEl.textContent !== summary) badgeEl.textContent = summary;
  const detail = alert.detail || summary;
  if (badgeEl.title !== detail) badgeEl.title = detail;
}
