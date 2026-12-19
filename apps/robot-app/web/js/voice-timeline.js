/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

/**
 * Full scrollable conversation timeline and tool formatting:
 * - Chronological timeline capped at `MAX_HISTORY_ENTRIES` (200), never overwriting prior turns.
 * - Deduplicated tool outcome formatting (never `"admitted: admitted"`).
 * - Rich labels for multi-waypoint sequences (`Gimbal sequence (5 steps)`) and skill transitions.
 * - Smart auto-scroll preserving scroll position when operator scrolls up to inspect history.
 */

import { formatDeg } from "./dom.js";
import { formatChannelValue, normalizeSkillChannels } from "./skill-model.js";

export const MAX_HISTORY_ENTRIES = 200;
const AUTO_SCROLL_THRESHOLD_PX = 28;
const MAX_DEDUP_KEYS = 512;

function trimSet(set, maxEntries) {
  while (set.size > maxEntries) {
    set.delete(set.values().next().value);
  }
}

function trimCountMap(map, maxEntries) {
  while (map.size > maxEntries) {
    map.delete(map.keys().next().value);
  }
}

/**
 * Deduplicates assistant replies arriving across multiplexed `/api/events` SSE and `/api/voice/ws`
 * primarily by monotonic `reply_seq` (`Set<number>`), separating seq-tagged pending counters
 * (`seqSse`, `seqWs`) from seq-less counters (`unseqSse`, `unseqWs`) so repeated tokens (`" "`,
 * `"\n"`, repeated words) NEVER drop when both transports carry `reply_seq`.
 */
export function createAgentReplyDeduplicator({ maxEntries = MAX_DEDUP_KEYS } = {}) {
  const seenSeqs = new Map();
  const seenSseFallbacks = new Set();
  const seqSse = new Map();
  const seqWs = new Map();
  const unseqSse = new Map();
  const unseqWs = new Map();

  function inc(map, key) {
    map.set(key, (map.get(key) || 0) + 1);
    trimCountMap(map, maxEntries);
  }

  function decIfPos(map, key) {
    const cur = map.get(key) || 0;
    if (cur <= 0) return false;
    if (cur === 1) map.delete(key);
    else map.set(key, cur - 1);
    return true;
  }

  return {
    accept({ source = "sse", replySeq = null, turnId = "", kind = "", text = "", done = false } = {}) {
      const cleanText = typeof text === "string" ? text : "";
      const rid = String(turnId || "").trim();
      const k = String(kind || "").trim();
      const isDone = Boolean(done);
      const seqNum = Number(replySeq);
      const hasSeq = Number.isInteger(seqNum) && seqNum > 0;
      const crossKey = `${rid}\0${isDone ? 1 : 0}\0${cleanText}`;
      const isSse = source === "sse";
      const isWs = source === "ws";

      if (hasSeq) {
        const existing = seenSeqs.get(seqNum);
        if (existing) {
          if (!existing.paired && ((isSse && existing.source === "ws") || (isWs && existing.source === "sse"))) {
            decIfPos(existing.source === "sse" ? seqSse : seqWs, existing.crossKey);
            existing.paired = true;
          }
          return false;
        }
        // Only pair a fresh seq-tagged frame against a genuinely seq-less opposite-transport frame.
        const matchedUnseq =
          (isSse && decIfPos(unseqWs, crossKey)) || (isWs && decIfPos(unseqSse, crossKey));
        seenSeqs.set(seqNum, { source, crossKey, paired: matchedUnseq });
        trimCountMap(seenSeqs, maxEntries);
        if (matchedUnseq) return false;
        if (isSse) inc(seqSse, crossKey);
        else if (isWs) inc(seqWs, crossKey);
        return true;
      }

      if (isWs) {
        if (decIfPos(seqSse, crossKey) || decIfPos(unseqSse, crossKey)) {
          return false;
        }
        inc(unseqWs, crossKey);
        return true;
      }

      const fallbackKey = `${rid}\0${k}\0${isDone ? 1 : 0}\0${cleanText}`;
      if (seenSseFallbacks.has(fallbackKey)) return false;
      seenSseFallbacks.add(fallbackKey);
      trimSet(seenSseFallbacks, maxEntries);
      if (decIfPos(seqWs, crossKey) || decIfPos(unseqWs, crossKey)) {
        return false;
      }
      inc(unseqSse, crossKey);
      return true;
    },
  };
}

function resolveChannelSpec(catalog, skillId, channelId) {
  if (!Array.isArray(catalog) || catalog.length === 0) return null;
  if (skillId) {
    const entry = catalog.find((s) => s?.skill_id === skillId);
    const ch = normalizeSkillChannels(entry).find((c) => c.id === channelId);
    if (ch) return ch;
  }
  for (const entry of catalog) {
    const ch = normalizeSkillChannels(entry).find((c) => c.id === channelId);
    if (ch) return ch;
  }
  return null;
}

function humanizeIdentifier(raw) {
  const clean = String(raw || "").trim().replace(/_/g, " ");
  if (!clean) return "";
  return clean.charAt(0).toUpperCase() + clean.slice(1);
}

function formatOutcomeStatus(status) {
  const norm = String(status || "unknown").trim().toLowerCase();
  switch (norm) {
    case "admitted":
      return "Accepted";
    case "completed":
      return "Completed";
    case "dispatched":
      return "Sent";
    case "confirmed":
      return "Confirmed";
    case "rejected":
      return "Rejected";
    case "preempted":
    case "interrupted":
      return "Interrupted";
    case "requested":
    case "requested_unconfirmed":
      return "Unconfirmed";
    case "pending":
      return "Running…";
    default:
      return humanizeIdentifier(norm || "unknown");
  }
}

function humanizeToolReason(reason) {
  const raw = String(reason || "").trim();
  if (!raw) return "";
  switch (raw.toLowerCase()) {
    case "operator_takeover_superseded":
      return "operator took control";
    case "estop_preempted_turn":
      return "interrupted by E-Stop";
    case "estop_latched":
      return "E-Stop latched";
    case "boot_inhibited":
      return "boot inhibit";
    case "hardware_fault":
      return "hardware fault";
    case "emergency_unavailable":
      return "safety channel unavailable";
    case "waypoint_dispatch_timeout":
      return "step timed out";
    case "gimbal_telemetry_stale":
      return "gimbal telemetry stale";
    case "gimbal_stopped":
      return "gimbal stopped";
    case "core_unavailable":
      return "robot offline";
    case "unknown_unmentioned_gimbal_axis":
      return "gimbal axis position unknown";
    default:
      return raw.includes("_") && !raw.includes(" ") ? raw.replace(/_/g, " ") : raw;
  }
}

/**
 * Formats dynamic SSOT tool invocations using live skill catalog
 * metadata and actual hardware axis/joint names (zero hardcoded skills, joints, or limits).
 */
export function formatVoiceAction(name, motion, catalog = []) {
  if (!motion || typeof motion !== "object") return humanizeIdentifier(name || "");
  const list = Array.isArray(catalog) ? catalog : [];
  const seqSteps = Number(motion.sequence_steps);
  switch (motion.kind) {
    case "skill_start": {
      if (!motion.skill_id) return "Start skill";
      const hit = list.find((s) => s?.skill_id === motion.skill_id);
      return `Start ${hit?.display_name || motion.skill_id}`;
    }
    case "skill_set_input": {
      const entries = Object.entries(motion.channels ?? {});
      if (entries.length === 0) return "Skill input";
      const pairs = entries.map(([chId, ticks]) => {
        const spec = resolveChannelSpec(list, motion.skill_id, chId);
        if (spec && Number.isInteger(ticks)) {
          return `${spec.label || chId} = ${formatChannelValue(spec, ticks)}`;
        }
        return `${chId.replace(/_/g, " ")} = ${ticks}`;
      });
      return `Skill input (${pairs.join(", ")})`;
    }
    case "skill_stop":
      return "Stop skill";
    case "skill_cancel":
      return "Release torque";
    case "emergency_stop":
      return "Emergency stop";
    case "read_robot_state":
      return "Read robot state";
    case "camera_snapshot":
      return "Capture head camera";
    case "gimbal_control":
    case "motor_control": {
      const isMotor = motion.kind === "motor_control";
      const label = isMotor ? "Motor" : "Gimbal";
      const action = String(motion.action || "").trim();
      if (isMotor && action === "release") return "Release motor torque";
      const count =
        Number.isInteger(seqSteps) && seqSteps > 0
          ? seqSteps
          : Array.isArray(motion.sequence)
            ? motion.sequence.length
            : 0;
      if (action === "sequence" || (action === "move" && count > 0)) {
        return count > 0
          ? `${label} sequence (${count} ${count === 1 ? "step" : "steps"})`
          : `${label} sequence`;
      }
      const targets = Object.entries(motion.targets_deg ?? {})
        .filter(([, deg]) => Number.isFinite(Number(deg)))
        .map(([axis, deg]) => `${axis.replace(/_/g, " ")}: ${formatDeg(Number(deg))}`);
      if (action === "move" && targets.length > 0) {
        return `${label} move (${targets.join(", ")})`;
      }
      return action ? `${label} ${action.replace(/_/g, " ")}` : `${label} control`;
    }
    case "reset_pose": {
      const presetId = String(motion.preset_id || "").trim();
      const explicitName = String(motion.display_name || "").trim();
      if (explicitName) return `Reset pose (${explicitName})`;
      if (!presetId) return "Reset pose";
      const hit = list.find((s) => s?.skill_id === presetId);
      return `Reset pose (${hit?.display_name || presetId})`;
    }
    case "wait": {
      const ms = Number(motion.duration_ms);
      return Number.isFinite(ms) && ms >= 0 ? `Wait (${Math.round(ms)} ms)` : "Wait";
    }
    default:
      return humanizeIdentifier(name || motion.kind || "");
  }
}

/**
 * Deduplicated outcome formatter: formats evidence-backed
 * `steps_accepted`/`steps_submitted` in Sentence case.
 */
export function formatToolOutcomeText(status, message, result = null) {
  if (result && typeof result === "object") {
    const hasAccepted = Number.isInteger(result.steps_accepted);
    const hasSubmitted = Number.isInteger(result.steps_submitted);
    const doneSteps = hasAccepted
      ? result.steps_accepted
      : hasSubmitted
        ? result.steps_submitted
        : null;
    const totalSteps =
      Number.isInteger(result.total_steps) && result.total_steps > 0
        ? result.total_steps
        : hasSubmitted && result.steps_submitted > 0
          ? result.steps_submitted
          : null;

    if (result.preempted === true) {
      const why = result.reason ? ` (${humanizeToolReason(result.reason)})` : "";
      if (doneSteps !== null && totalSteps !== null) {
        return `Interrupted ${doneSteps}/${totalSteps}${why}`;
      }
      return `Interrupted${why}`;
    }
    if (result.timed_out === true) {
      const why = result.reason ? ` (${humanizeToolReason(result.reason)})` : "";
      if (doneSteps !== null && totalSteps !== null) {
        return `Timed out ${doneSteps}/${totalSteps}${why}`;
      }
      return `Timed out${why}`;
    }
    if (result.completed === true && status === "admitted") {
      return "Completed";
    }
    if (doneSteps !== null && totalSteps !== null) {
      const label = formatOutcomeStatus(status || "admitted");
      if (hasAccepted && hasSubmitted && result.steps_submitted !== result.steps_accepted) {
        return `${label} (${result.steps_accepted}/${totalSteps} accepted, ${result.steps_submitted} sent)`;
      }
      return `${label} (${doneSteps}/${totalSteps} ${totalSteps === 1 ? "step" : "steps"})`;
    }
  }
  const rawSt = String(status || "unknown").trim();
  const stLabel = formatOutcomeStatus(rawSt);
  const rawMsg = String(message || "").trim();
  if (!rawMsg || rawMsg.toLowerCase() === rawSt.toLowerCase() || rawMsg.toLowerCase() === stLabel.toLowerCase()) {
    return stLabel;
  }
  const cleanMsg = humanizeToolReason(rawMsg);
  if (cleanMsg.toLowerCase() === stLabel.toLowerCase()) {
    return stLabel;
  }
  return `${stLabel}: ${cleanMsg}`;
}

function formatClockTime(date) {
  const hh = String(date.getHours()).padStart(2, "0");
  const mm = String(date.getMinutes()).padStart(2, "0");
  const ss = String(date.getSeconds()).padStart(2, "0");
  return `${hh}:${mm}:${ss}`;
}

/**
 * Scrollable chronological conversation timeline controller.
 */
export function createVoiceTimeline(
  historyEl,
  { maxEntries = MAX_HISTORY_ENTRIES, nowFn = () => new Date() } = {},
) {
  const entries = [];
  let activeAssistant = null;
  let lastPendingLocalUser = null;
  const toolChipByKey = new Map();

  function isNearBottom() {
    if (!historyEl) return true;
    const scrollHeight = Number(historyEl.scrollHeight ?? 0);
    const clientHeight = Number(historyEl.clientHeight ?? 0);
    const scrollTop = Number(historyEl.scrollTop ?? 0);
    if (scrollHeight <= clientHeight) return true;
    return scrollHeight - (scrollTop + clientHeight) <= AUTO_SCROLL_THRESHOLD_PX;
  }

  function scrollToBottomIfPinned(wasNearBottom) {
    if (!historyEl || !wasNearBottom) return;
    if (typeof historyEl.scrollHeight === "number") {
      historyEl.scrollTop = historyEl.scrollHeight;
    }
  }

  function evictOverflow() {
    while (entries.length > maxEntries) {
      const oldest = entries.shift();
      if (oldest === activeAssistant) activeAssistant = null;
      if (oldest?.tools) {
        for (const t of oldest.tools) toolChipByKey.delete(t.key);
      }
      if (historyEl && oldest?.node) {
        if (typeof oldest.node.remove === "function") {
          oldest.node.remove();
        } else if (Array.isArray(historyEl.children)) {
          const idx = historyEl.children.indexOf(oldest.node);
          if (idx >= 0) historyEl.children.splice(idx, 1);
        }
      }
    }
  }

  function createEntryNode(role, timestamp) {
    if (!historyEl || typeof document === "undefined") {
      return { node: null, bodyEl: null, toolsEl: null };
    }
    const node = document.createElement("article");
    node.className = `voice-entry voice-entry-${role}`;
    node.dataset.role = role;
    const head = document.createElement("div");
    head.className = "voice-entry-head";
    const roleSpan = document.createElement("span");
    roleSpan.className = "voice-entry-role";
    roleSpan.textContent = role === "user" ? "You" : "Agent";
    const timeSpan = document.createElement("time");
    timeSpan.textContent = timestamp;
    head.append(roleSpan, timeSpan);
    const bodyEl = document.createElement("div");
    bodyEl.className = "voice-entry-body";
    const toolsEl = document.createElement("div");
    toolsEl.className = "voice-tool-list";
    toolsEl.hidden = true;
    node.append(head, bodyEl, toolsEl);
    historyEl.appendChild(node);
    return { node, bodyEl, toolsEl };
  }

  function ensureAssistantEntry(responseId = "") {
    const rid = String(responseId || "").trim();
    if (activeAssistant) {
      if (rid && activeAssistant.responseId === rid) return activeAssistant;
      if (!rid && !activeAssistant.responseId) return activeAssistant;
      if (rid && !activeAssistant.responseId) {
        activeAssistant.responseId = rid;
        return activeAssistant;
      }
    }
    const timestamp = formatClockTime(nowFn());
    const domParts = createEntryNode("assistant", timestamp);
    const entry = {
      role: "assistant",
      responseId: rid,
      timestamp,
      text: "",
      tools: [],
      ...domParts,
    };
    entries.push(entry);
    activeAssistant = entry;
    evictOverflow();
    return entry;
  }

  return {
    appendUser(text, { source = "server" } = {}) {
      const clean = String(text || "").trim();
      if (!clean) return;
      if (source === "server" && lastPendingLocalUser === clean) {
        lastPendingLocalUser = null;
        return;
      }
      if (source === "local") lastPendingLocalUser = clean;
      else lastPendingLocalUser = null;
      const pinned = isNearBottom();
      activeAssistant = null;
      const timestamp = formatClockTime(nowFn());
      const domParts = createEntryNode("user", timestamp);
      if (domParts.bodyEl) domParts.bodyEl.textContent = clean;
      entries.push({ role: "user", timestamp, text: clean, tools: [], ...domParts });
      evictOverflow();
      scrollToBottomIfPinned(pinned);
    },

    startAssistantTurn(responseId = "") {
      const pinned = isNearBottom();
      activeAssistant = null;
      ensureAssistantEntry(responseId);
      scrollToBottomIfPinned(pinned);
    },

    appendAssistantDelta(delta, responseId = "") {
      if (typeof delta !== "string" || delta.length === 0) return;
      const rid = String(responseId || "").trim();
      // Never let an untagged delta overwrite or pollute a keyed assistant response.
      if (!rid && activeAssistant?.responseId) return;
      const pinned = isNearBottom();
      const entry = ensureAssistantEntry(rid);
      entry.text += delta;
      if (entry.bodyEl) entry.bodyEl.textContent = entry.text;
      scrollToBottomIfPinned(pinned);
    },

    finishAssistant(text, responseId = "") {
      const pinned = isNearBottom();
      if (typeof text === "string" && text.length > 0) {
        const rid = String(responseId || "").trim();
        // Never let an untagged final transcript overwrite a keyed assistant entry.
        if (!rid && activeAssistant?.responseId) return;
        const entry = ensureAssistantEntry(rid);
        entry.text = text;
        if (entry.bodyEl) entry.bodyEl.textContent = entry.text;
      }
      scrollToBottomIfPinned(pinned);
    },

    recordToolAction({ callId, responseId = "", name = "", label = "" }) {
      const pinned = isNearBottom();
      const entry = ensureAssistantEntry(responseId);
      const key = callId || `${responseId}:${name}:${entry.tools.length}`;
      const existing = toolChipByKey.get(key);
      if (existing) {
        existing.label = label || name;
        if (existing.labelEl) existing.labelEl.textContent = existing.label;
        return existing;
      }
      let chipEl = null;
      let labelEl = null;
      let statusEl = null;
      if (entry.toolsEl && typeof document !== "undefined") {
        entry.toolsEl.hidden = false;
        chipEl = document.createElement("div");
        chipEl.className = "voice-tool-chip";
        chipEl.dataset.status = "pending";
        labelEl = document.createElement("span");
        labelEl.className = "voice-tool-label";
        labelEl.textContent = label || name;
        statusEl = document.createElement("span");
        statusEl.className = "voice-tool-status";
        statusEl.textContent = "Running…";
        chipEl.append(labelEl, statusEl);
        entry.toolsEl.appendChild(chipEl);
      }
      const record = {
        key,
        callId: callId || "",
        name,
        label: label || name,
        status: "pending",
        outcomeText: "Running…",
        chipEl,
        labelEl,
        statusEl,
      };
      entry.tools.push(record);
      toolChipByKey.set(key, record);
      scrollToBottomIfPinned(pinned);
      return record;
    },

    recordToolOutcome({ callId, responseId = "", name = "", status = "unknown", message = "", result = null }) {
      const pinned = isNearBottom();
      const key = callId || "";
      let record = key ? toolChipByKey.get(key) : null;
      if (!record) {
        record = this.recordToolAction({ callId, responseId, name, label: humanizeIdentifier(name) });
      }
      const normalizedStatus = result?.completed === true && status === "admitted" ? "completed" : String(status || "unknown");
      const outcomeText = formatToolOutcomeText(status, message, result);
      record.status = normalizedStatus;
      record.outcomeText = outcomeText;
      if (record.chipEl) record.chipEl.dataset.status = normalizedStatus;
      if (record.statusEl) record.statusEl.textContent = outcomeText;
      scrollToBottomIfPinned(pinned);
      return record;
    },

    clear() {
      entries.length = 0;
      activeAssistant = null;
      lastPendingLocalUser = null;
      toolChipByKey.clear();
      if (historyEl) historyEl.innerHTML = "";
    },

    getEntries() {
      return entries.map((e) => ({
        role: e.role,
        responseId: e.responseId || "",
        timestamp: e.timestamp,
        text: e.text,
        tools: e.tools.map((t) => ({
          callId: t.callId,
          name: t.name,
          label: t.label,
          status: t.status,
          outcomeText: t.outcomeText,
        })),
      }));
    },
  };
}
