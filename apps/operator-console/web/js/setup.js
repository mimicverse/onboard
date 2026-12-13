/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

import {
  BROWSER_READ_TIMEOUT_MS,
  call,
  consumeNdjsonStream,
  element,
  isConsoleChanged,
  parseServerMonotonicHeader,
  setText,
} from "./api.js";
import { formatGimbalFault } from "./observations.js";
import { initSystemMonitor } from "./system.js";

const STREAM_IDLE_WATCHDOG_MS = 5000;
const STREAM_BACKOFF_MIN_MS = 250;
const STREAM_BACKOFF_MAX_MS = 3000;

export function resolveClientDeadlineMs({
  validUntilMs,
  clockOffset,
  receivedAt,
  maxHorizonMs = STREAM_IDLE_WATCHDOG_MS,
}) {
  // Strictly require an absolute server monotonic deadline anchored to a causal client clock
  // offset; never fall back to granting a full relative TTL when protocol clock fields are absent.
  if (Number.isFinite(validUntilMs) && Number.isFinite(clockOffset)) {
    const absDeadline = clockOffset + validUntilMs;
    return Number.isFinite(receivedAt)
      ? Math.min(absDeadline, receivedAt + maxHorizonMs)
      : absDeadline;
  }
  return null;
}

export function projectTorqueSafety(obs) {
  const safety = obs?.torque_safety;
  if (!safety || typeof safety !== "object" || typeof safety.state !== "string") {
    return {
      uiState: "stale",
      label: "Unknown",
      detail: "Server torque-off verification is unavailable.",
      validForMs: null,
      validUntilMs: null,
      axes: null,
      identityKey: "",
    };
  }
  const validForMs =
    Number.isFinite(safety.valid_for_ms) && safety.valid_for_ms > 0
      ? Math.floor(safety.valid_for_ms)
      : null;
  const validUntilMs = Number.isFinite(safety.valid_until_ms) ? safety.valid_until_ms : null;
  const confirmed = safety.state === "torque_off_confirmed" && validForMs !== null;
  const uiState = confirmed ? "available" : "stale";
  const label =
    safety.state === "torque_off_confirmed" && validForMs === null
      ? "Expired telemetry"
      : typeof safety.label === "string" && safety.label
        ? safety.label
        : "Unknown";
  const detail =
    safety.state === "torque_off_confirmed" && validForMs === null
      ? "Server torque-off validity window is missing or expired."
      : typeof safety.detail === "string"
        ? safety.detail
        : "";
  return {
    uiState,
    label,
    detail,
    validForMs,
    validUntilMs,
    axes: Array.isArray(safety.axes) ? safety.axes : null,
    identityKey: `${safety.binding ?? ""}|${safety.boot ?? ""}|${safety.generation ?? ""}`,
  };
}

export function projectImuGate(obs) {
  if (obs?.connected !== true) return null;
  const gate = obs?.imu_gate;
  if (
    !gate ||
    typeof gate !== "object" ||
    !Number.isFinite(gate.tilt_deg) ||
    !Number.isFinite(gate.gyro_norm_rad_s) ||
    !Array.isArray(gate.projected_gravity) ||
    gate.projected_gravity.length !== 3 ||
    !gate.projected_gravity.every(Number.isFinite) ||
    typeof gate.passed !== "boolean"
  ) {
    return null;
  }
  const validForMs =
    Number.isFinite(gate.valid_for_ms) && gate.valid_for_ms > 0
      ? Math.floor(gate.valid_for_ms)
      : null;
  if (validForMs === null) return null;
  const validUntilMs = Number.isFinite(gate.valid_until_ms) ? gate.valid_until_ms : null;
  return {
    tiltDeg: gate.tilt_deg,
    gyroNorm: gate.gyro_norm_rad_s,
    gravity: gate.projected_gravity,
    passed: gate.passed,
    label:
      typeof gate.label === "string" && gate.label
        ? gate.label
        : gate.passed
          ? "Level and stationary"
          : "Hold still / level",
    validForMs,
    validUntilMs,
  };
}

export function formatElectrodeIndices(keyCodes) {
  if (!Array.isArray(keyCodes) || keyCodes.length === 0) return [];
  return keyCodes.map((_, index) => index);
}

export function initSetupWizard() {
  const conn = element("setup-connection");
  if (!conn) return;
  const bodyStatus = element("setup-body-status");
  const imuStatus = element("setup-imu-status");
  const gimbalStatus = element("setup-gimbal-status");
  const audioStatus = element("setup-audio-status");
  const imuTilt = element("setup-imu-tilt");
  const imuGyro = element("setup-imu-gyro");
  const imuGravity = element("setup-imu-gravity");
  const imuGate = element("setup-imu-gate");
  const torqueBadge = element("setup-torque-badge");
  const torqueDetail = element("setup-torque-detail");
  const jointRows = element("setup-joint-rows");
  const targetAddr = element("target-address");
  if (targetAddr) targetAddr.textContent = location.host;
  initSystemMonitor();
  const touchContainer = element("setup-touch-panels");
  const resetBtn = element("setup-touch-reset");
  const imuCheckBtn = element("setup-imu-check");
  const imuResult = element("setup-imu-result");
  const selfTestBtn = element("setup-selftest-run");
  const selfTestList = element("setup-selftest-results");

  const setState = (node, state) => {
    if (node && node.dataset.state !== state) node.dataset.state = state;
  };

  // Dynamic touch panels keyed by sensor origin, built strictly from /api/tactile metadata.
  const touchPanels = new Map();
  let hasRenderedPanels = false;

  function ensureTouchPanel(origin, title, count) {
    let entry = touchPanels.get(origin);
    if (entry && entry.cells.size === count) {
      setText(entry.heading, title);
      return entry;
    }
    if (!hasRenderedPanels) {
      touchContainer.replaceChildren();
      hasRenderedPanels = true;
    }
    if (entry) {
      entry.wrapper.remove();
    }
    const wrapper = document.createElement("div");
    const heading = document.createElement("h3");
    heading.textContent = title;
    const grid = document.createElement("div");
    grid.className = "touch-matrix";
    grid.setAttribute("aria-label", `${title} electrodes`);
    const cells = new Map();
    for (let idx = 0; idx < count; idx++) {
      const cell = document.createElement("div");
      cell.className = "touch-cell";
      cell.dataset.electrode = String(idx);
      cell.textContent = `E${idx}`;
      grid.append(cell);
      cells.set(idx, cell);
    }
    wrapper.append(heading, grid);
    touchContainer.append(wrapper);
    entry = { wrapper, heading, cells, confirmed: new Set() };
    touchPanels.set(origin, entry);
    return entry;
  }

  resetBtn.addEventListener("click", () => {
    for (const panel of touchPanels.values()) {
      panel.confirmed.clear();
      for (const cell of panel.cells.values()) setState(cell, "");
    }
  });

  imuCheckBtn?.addEventListener("click", async () => {
    imuCheckBtn.disabled = true;
    try {
      const { status, value } = await call("/api/setup/imu/level-check", {
        method: "POST",
        signal: AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS),
      });
      imuResult.hidden = false;
      imuResult.textContent =
        status === 200
          ? `Last check: ${value.passed ? "PASS" : "CHECK"} · tilt ${value.tilt_deg}° · gyro ${value.gyro_norm_rad_s} rad/s — ${value.detail}`
          : value?.detail || "IMU level check unavailable.";
    } catch {
      imuResult.hidden = false;
      imuResult.textContent = "IMU level check request failed.";
    } finally {
      imuCheckBtn.disabled = false;
    }
  });

  selfTestBtn?.addEventListener("click", async () => {
    selfTestBtn.disabled = true;
    selfTestList.replaceChildren();
    selfTestList.hidden = true;
    try {
      const { status, value } = await call("/api/setup/self-test", {
        method: "POST",
        signal: AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS),
      });
      if (status === 200 && Array.isArray(value?.checks)) {
        for (const check of value.checks) {
          const li = document.createElement("li");
          li.textContent = `[${String(check.status).toUpperCase()}] ${check.name}: ${check.detail}`;
          selfTestList.append(li);
        }
        selfTestList.hidden = false;
      } else {
        const li = document.createElement("li");
        li.textContent = `[ERROR] Self-test failed: ${value?.detail || `HTTP ${status}`}`;
        selfTestList.append(li);
        selfTestList.hidden = false;
      }
    } catch {
      const li = document.createElement("li");
      li.textContent = "[ERROR] Self-test request failed.";
      selfTestList.append(li);
      selfTestList.hidden = false;
    } finally {
      selfTestBtn.disabled = false;
    }
  });

  const rowMap = new Map();
  let rowOrderKey = "";
  let pendingObs;
  let rafId;
  let stopped = false;
  // Connection lifecycle (activeConnectionId) stays strictly decoupled from activeFrame
  // evidence deadlines: reconnecting a silent stream never extends old evidence.
  let activeConnectionId = 0;
  let activeFrame = null;
  let evidenceTimer;

  function cancelPendingRender() {
    if (rafId !== undefined) {
      cancelAnimationFrame(rafId);
      rafId = undefined;
    }
    pendingObs = undefined;
  }

  function clearEvidenceTimer() {
    clearTimeout(evidenceTimer);
    evidenceTimer = undefined;
  }

  function clearImuDisplay() {
    setState(imuStatus, "stale");
    setText(imuStatus, "Unavailable");
    setText(imuTilt, "—");
    setText(imuGyro, "—");
    setText(imuGravity, "—");
    setState(imuGate, "stale");
    setText(imuGate, "Waiting");
  }

  function revokeConfirmation(label, detail, { connState, connText, clearRows } = {}) {
    cancelPendingRender();
    clearEvidenceTimer();
    const prev = activeFrame;
    activeFrame = null;
    clearImuDisplay();
    if (connState !== undefined) setState(conn, connState);
    if (connText !== undefined) setText(conn, connText);
    setState(bodyStatus, "stale");
    setText(bodyStatus, connText || "Stale");
    if (clearRows) {
      clearJointTable(clearRows);
    } else if (prev?.obs?.feedback?.samples?.length) {
      const torque = projectTorqueSafety(prev.obs);
      syncJointTable(prev.obs.feedback.samples, torque.axes, { forceRevoke: true });
    }
    setState(torqueBadge, "stale");
    setText(torqueBadge, label);
    if (torqueDetail && detail) {
      setText(torqueDetail, detail);
    }
  }

  function clearJointTable(message) {
    if (rowOrderKey !== "" || rowMap.size > 0) {
      rowMap.clear();
      rowOrderKey = "";
      const tr = document.createElement("tr");
      const td = document.createElement("td");
      td.colSpan = 6;
      td.className = "no-source";
      td.textContent = message;
      tr.append(td);
      jointRows.replaceChildren(tr);
    }
    setState(torqueBadge, "stale");
    setText(torqueBadge, "Unknown");
    if (torqueDetail) {
      setText(
        torqueDetail,
        "With torque OFF, manually verify each joint range, sign, and zero alignment before enabling actuation.",
      );
    }
  }

  function syncJointTable(
    samples,
    serverAxes,
    {
      forceRevoke = false,
      fallbackValidUntilMs = null,
      receivedAt = null,
      clockOffset = null,
      now = null,
    } = {},
  ) {
    const orderKey = samples.map(([id, name], idx) => `${idx}:${id}:${name}`).join("|");
    const needReorder = orderKey !== rowOrderKey;
    const orderedRows = needReorder ? [] : null;
    const activeKeys = needReorder ? new Set() : null;
    let nextAxisExpiry = Infinity;

    for (let index = 0; index < samples.length; index++) {
      const [id, name, reading] = samples[index];
      const m = reading?.Measured;
      const axisVerdict =
        Array.isArray(serverAxes) &&
        serverAxes[index] &&
        serverAxes[index].id === id &&
        serverAxes[index].joint === name
          ? serverAxes[index]
          : null;
      const key = `${index}:${id}:${name}`;
      if (activeKeys) activeKeys.add(key);
      let torqueText =
        typeof axisVerdict?.torque_label === "string" && axisVerdict.torque_label
          ? axisVerdict.torque_label
          : "Unverified";
      let statusText =
        typeof axisVerdict?.status_label === "string" && axisVerdict.status_label
          ? axisVerdict.status_label
          : "Unverified";

      if (axisVerdict?.torque_state === "verified_off") {
        if (forceRevoke || !Number.isFinite(now)) {
          torqueText = "OFF (stale)";
          if (statusText === "OK") statusText = "Stale";
        } else {
          const rawAxisUntil = Number.isFinite(axisVerdict.valid_until_ms)
            ? axisVerdict.valid_until_ms
            : fallbackValidUntilMs;
          const axisExpiresAt = resolveClientDeadlineMs({
            validUntilMs: rawAxisUntil,
            clockOffset,
            receivedAt,
          });
          if (axisExpiresAt === null || axisExpiresAt <= now) {
            torqueText = "OFF (stale)";
            if (statusText === "OK") statusText = "Stale";
          } else if (axisExpiresAt < nextAxisExpiry) {
            nextAxisExpiry = axisExpiresAt;
          }
        }
      }

      const posText = Number.isFinite(m?.position_rad) ? m.position_rad.toFixed(4) : "—";
      const tempText = Number.isFinite(m?.temperature_c) ? `${m.temperature_c.toFixed(1)}` : "—";
      const cells = [String(id), String(name), posText, torqueText, tempText, statusText];
      let tr = rowMap.get(key);
      if (!tr) {
        tr = document.createElement("tr");
        for (const text of cells) {
          const td = document.createElement("td");
          td.textContent = text;
          tr.append(td);
        }
        rowMap.set(key, tr);
      } else {
        for (let i = 0; i < cells.length; i++) {
          setText(tr.children[i], cells[i]);
        }
      }
      const isFault = axisVerdict ? axisVerdict.fault === true : true;
      if (isFault) {
        if (tr.dataset.telemetry !== "fault") tr.dataset.telemetry = "fault";
      } else if ("telemetry" in tr.dataset) {
        delete tr.dataset.telemetry;
      }
      if (orderedRows) orderedRows.push(tr);
    }

    if (orderedRows) {
      for (const existingKey of [...rowMap.keys()]) {
        if (!activeKeys.has(existingKey)) rowMap.delete(existingKey);
      }
      rowOrderKey = orderKey;
      jointRows.replaceChildren(...orderedRows);
    }
    return nextAxisExpiry;
  }

  function renderObservation(obs, receivedAt, { dispatchEstop = true, clockOffset = null } = {}) {
    if (stopped || document.hidden || isConsoleChanged()) return;
    clearEvidenceTimer();
    const now = performance.now();
    const frameReceivedAt = Number.isFinite(receivedAt) ? receivedAt : now;
    activeFrame = { obs, receivedAt: frameReceivedAt, clockOffset };
    if (dispatchEstop && obs?.emergency_stop) {
      window.dispatchEvent(new CustomEvent("onboard-observations", { detail: obs }));
    }
    const connected = obs?.connected === true;
    setState(conn, connected ? "available" : "stale");
    setText(conn, connected ? "Connected" : "Waiting");

    const samples = connected ? (obs?.feedback?.samples ?? []) : [];
    const fresh = obs?.feedback_fresh === true;
    if (samples.length > 0 && fresh) {
      setState(bodyStatus, "available");
      setText(bodyStatus, `${samples.length} joints live`);
    } else if (samples.length > 0) {
      setState(bodyStatus, "stale");
      setText(bodyStatus, `${samples.length} joints stale`);
    } else {
      setState(bodyStatus, "stale");
      setText(bodyStatus, "No feedback");
    }

    let nextExpiry = Infinity;
    const imu = projectImuGate(obs);
    const imuExpiresAt = imu
      ? resolveClientDeadlineMs({
          validUntilMs: imu.validUntilMs,
          clockOffset,
          receivedAt: frameReceivedAt,
        })
      : null;
    if (imu && imuExpiresAt !== null && imuExpiresAt > now) {
      if (imuExpiresAt < nextExpiry) nextExpiry = imuExpiresAt;
      setState(imuStatus, "available");
      setText(imuStatus, "Live");
      setText(imuTilt, `${imu.tiltDeg.toFixed(2)}°`);
      setText(imuGyro, `${imu.gyroNorm.toFixed(4)} rad/s`);
      setText(imuGravity, imu.gravity.map((v) => v.toFixed(3)).join(", "));
      setState(imuGate, imu.passed ? "available" : "stale");
      setText(imuGate, imu.label);
    } else {
      clearImuDisplay();
    }

    const gimbalSource = obs?.gimbal_observation ?? obs;
    const gimbal = gimbalSource?.gimbal;
    const gimbalLive = Boolean(
      gimbalSource?.connected && gimbalSource?.gimbal_recently_received && gimbal,
    );
    if (gimbalLive) {
      const fault = gimbal.fault ?? 0;
      setState(gimbalStatus, fault === 0 ? "available" : "unavailable");
      setText(
        gimbalStatus,
        fault === 0 ? `State ${gimbal.state ?? 0}` : `Fault ${formatGimbalFault(fault)}`,
      );
    } else if (gimbal && gimbalSource?.connected) {
      setState(gimbalStatus, "stale");
      setText(gimbalStatus, "Previous sample");
    } else {
      setState(gimbalStatus, "stale");
      setText(gimbalStatus, "Unavailable");
    }

    const torque = projectTorqueSafety(obs);
    if (samples.length > 0) {
      const torqueExpiresAt =
        torque.uiState === "available"
          ? resolveClientDeadlineMs({
              validUntilMs: torque.validUntilMs,
              clockOffset,
              receivedAt: frameReceivedAt,
            })
          : null;
      const torqueExpired =
        torque.uiState === "available" && (torqueExpiresAt === null || torqueExpiresAt <= now);
      const axisExpiry = syncJointTable(samples, torque.axes, {
        forceRevoke: torqueExpired,
        fallbackValidUntilMs: torque.validUntilMs,
        receivedAt: frameReceivedAt,
        clockOffset,
        now,
      });
      if (axisExpiry < nextExpiry) nextExpiry = axisExpiry;
      if (torqueExpired) {
        setState(conn, "stale");
        setText(conn, "Stale");
        setState(bodyStatus, "stale");
        setText(bodyStatus, "Stale");
        setState(torqueBadge, "stale");
        setText(torqueBadge, "Stale telemetry");
        if (torqueDetail) {
          setText(torqueDetail, "Server torque-off verification expired without a fresh update.");
        }
      } else {
        setState(torqueBadge, torque.uiState);
        setText(torqueBadge, torque.label);
        if (torqueDetail && torque.detail) {
          setText(torqueDetail, torque.detail);
        }
        if (torqueExpiresAt !== null && torqueExpiresAt < nextExpiry) {
          nextExpiry = torqueExpiresAt;
        }
      }
    } else {
      clearJointTable(connected ? "Waiting for joint observations…" : "Disconnected");
    }

    if (Number.isFinite(nextExpiry)) {
      const delayMs = Math.max(0, Math.ceil(nextExpiry - performance.now()));
      evidenceTimer = setTimeout(() => {
        if (activeFrame) {
          renderObservation(activeFrame.obs, activeFrame.receivedAt, {
            dispatchEstop: false,
            clockOffset: activeFrame.clockOffset,
          });
        }
      }, delayMs);
    }
  }

  function scheduleRender(obs, receivedAt, connectionId, clockOffset = null) {
    if (stopped || document.hidden || isConsoleChanged() || connectionId !== activeConnectionId) {
      return;
    }
    const frameReceivedAt = Number.isFinite(receivedAt) ? receivedAt : performance.now();
    pendingObs = { obs, receivedAt: frameReceivedAt, connectionId, clockOffset };
    if (rafId !== undefined) return;
    rafId = requestAnimationFrame(() => {
      rafId = undefined;
      if (pendingObs) {
        const next = pendingObs;
        pendingObs = undefined;
        if (
          next.connectionId === activeConnectionId &&
          !stopped &&
          !document.hidden &&
          !isConsoleChanged()
        ) {
          renderObservation(next.obs, next.receivedAt, { clockOffset: next.clockOffset });
        }
      }
    });
  }

  const touchOrigins = (
    document.querySelector('meta[name="tactile-origins"]')?.content?.trim() ?? ""
  )
    .split(/\s+/)
    .filter(Boolean);

  let audioTimer;
  async function pollAudio() {
    if (stopped || document.hidden || isConsoleChanged()) return;
    audioTimer = undefined;
    try {
      const { status, value } = await call("/api/audio", {
        signal: AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS),
      });
      if (status === 200 && value?.available) {
        setState(audioStatus, "available");
        setText(audioStatus, value.phase ? `Ready (${value.phase})` : "Ready");
      } else {
        setState(audioStatus, "stale");
        setText(audioStatus, "Unavailable");
      }
    } catch {
      setState(audioStatus, "stale");
      setText(audioStatus, "Unavailable");
    } finally {
      if (!stopped && !document.hidden && !isConsoleChanged()) {
        audioTimer = setTimeout(pollAudio, 3000);
      }
    }
  }

  let touchTimer;
  async function pollTouchSensors() {
    if (!touchOrigins.length || stopped || document.hidden || isConsoleChanged()) return;
    touchTimer = undefined;
    try {
      await Promise.allSettled(
        touchOrigins.map(async (origin) => {
          const markStale = () => {
            const existing = touchPanels.get(origin);
            if (!existing) return;
            for (const [idx, cell] of existing.cells.entries()) {
              setState(cell, existing.confirmed.has(idx) ? "confirmed" : "");
              setText(cell, `E${idx}`);
            }
          };
          try {
            const { status, value } = await call(`${origin}/api/tactile`, {
              signal: AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS),
            });
            if (status !== 200 || value?.source?.kind !== "touch") {
              markStale();
              return;
            }
            const keyCodes = value.source.configuration?.key_codes;
            const indices = formatElectrodeIndices(keyCodes);
            if (indices.length === 0) return;
            const title = value.source.stream || value.source.binding || "Touch panel";
            const panel = ensureTouchPanel(origin, title, indices.length);
            const mask = value.sample?.pressed_mask;
            const deltas = value.sample?.strength?.delta;
            for (const idx of indices) {
              const cell = panel.cells.get(idx);
              if (!cell) continue;
              const pressed = mask != null && (BigInt(mask) & (1n << BigInt(idx))) !== 0n;
              if (pressed) panel.confirmed.add(idx);
              const deltaText =
                Array.isArray(deltas) && Number.isFinite(deltas[idx]) ? ` Δ${deltas[idx]}` : "";
              setText(cell, `E${idx}${deltaText}`);
              setState(cell, pressed ? "active" : panel.confirmed.has(idx) ? "confirmed" : "");
            }
          } catch {
            markStale();
          }
        }),
      );
    } finally {
      if (!stopped && !document.hidden && !isConsoleChanged()) {
        touchTimer = setTimeout(pollTouchSensors, 500);
      }
    }
  }

  let obsStreamController;
  async function pollObservationSnapshotOnce(connectionId) {
    const requestedAt = performance.now();
    try {
      const { status, value, headers } = await call("/api/control/observations", {
        signal: AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS),
      });
      if (status === 200 && value) {
        const headerMs = parseServerMonotonicHeader(headers);
        const clockOffset = headerMs !== null ? requestedAt - headerMs : null;
        scheduleRender(value, requestedAt, connectionId, clockOffset);
        return true;
      }
    } catch {
      // Handled by fail-closed revocation below.
    }
    return false;
  }

  async function runObservationStream() {
    let backoffMs = STREAM_BACKOFF_MIN_MS;
    while (!stopped && !isConsoleChanged()) {
      if (document.hidden) {
        await new Promise((resolve) => {
          document.addEventListener("visibilitychange", resolve, { once: true });
        });
        continue;
      }
      const controller = new AbortController();
      obsStreamController = controller;
      const connectionId = ++activeConnectionId;
      try {
        const outcome = await consumeNdjsonStream("/api/control/observations/stream", {
          controller,
          timeoutMs: STREAM_IDLE_WATCHDOG_MS,
          onFrame: (frame, receivedAt, timing) => {
            backoffMs = STREAM_BACKOFF_MIN_MS;
            scheduleRender(frame, receivedAt, connectionId, timing?.clockOffset ?? null);
          },
        });
        if (outcome === "unavailable") {
          revokeConfirmation(
            "Unknown",
            "Observation stream is unavailable; torque-off state cannot be confirmed.",
            {
              connState: "stale",
              connText: "Unavailable",
              clearRows: "Observations are not configured.",
            },
          );
          return;
        }
        if (outcome === "saturated") {
          const ok = await pollObservationSnapshotOnce(connectionId);
          if (!ok && !stopped && !document.hidden) {
            revokeConfirmation(
              "Disconnected",
              "Observation snapshot failed; previous torque-off confirmation was revoked.",
              { connState: "unavailable", connText: "Disconnected" },
            );
          }
          backoffMs = STREAM_BACKOFF_MIN_MS;
          await new Promise((resolve) => setTimeout(resolve, 250));
          continue;
        }
        // Normal EOF or abrupt end MUST immediately revoke any active green confirmation.
        if (!stopped && !document.hidden) {
          revokeConfirmation(
            "Stale telemetry",
            "Observation stream ended; awaiting fresh torque-off verification.",
            { connState: "stale", connText: "Reconnecting" },
          );
        }
        if (!stopped && !document.hidden && !isConsoleChanged()) {
          await new Promise((resolve) => setTimeout(resolve, backoffMs));
          backoffMs = Math.min(STREAM_BACKOFF_MAX_MS, backoffMs * 2);
        }
      } catch {
        if (!document.hidden && !stopped) {
          revokeConfirmation(
            "Disconnected",
            "Observation stream lost; previous torque-off confirmation was revoked.",
            {
              connState: "unavailable",
              connText: "Disconnected",
              clearRows: "Disconnected",
            },
          );
        }
        if (!stopped && !isConsoleChanged()) {
          await new Promise((resolve) => setTimeout(resolve, backoffMs));
          backoffMs = Math.min(STREAM_BACKOFF_MAX_MS, backoffMs * 2);
        }
      } finally {
        if (obsStreamController === controller) {
          obsStreamController = undefined;
        }
      }
    }
    if (isConsoleChanged() && !stopped) {
      revokeConfirmation(
        "Console restarted",
        "Console instance changed; reload before trusting torque-off status.",
        {
          connState: "unavailable",
          connText: "Reload required",
          clearRows: "Console restarted — reload page.",
        },
      );
    }
  }

  document.addEventListener("visibilitychange", () => {
    if (document.hidden) {
      clearTimeout(audioTimer);
      clearTimeout(touchTimer);
      audioTimer = undefined;
      touchTimer = undefined;
      revokeConfirmation(
        "Paused",
        "Tab hidden; torque-off confirmation will re-verify when visible.",
        { connState: "stale", connText: "Paused" },
      );
      if (obsStreamController) obsStreamController.abort();
    } else if (!stopped && !isConsoleChanged()) {
      if (audioTimer === undefined) void pollAudio();
      if (touchOrigins.length && touchTimer === undefined) void pollTouchSensors();
    }
  });
  window.addEventListener("pagehide", () => {
    stopped = true;
    clearTimeout(audioTimer);
    clearTimeout(touchTimer);
    revokeConfirmation("Disconnected", "Page closed.", {
      connState: "stale",
      connText: "Disconnected",
    });
    if (obsStreamController) obsStreamController.abort();
  });

  if (!document.hidden) {
    void pollAudio();
    if (touchOrigins.length) void pollTouchSensors();
  }
  void runObservationStream();
}

if (typeof document !== "undefined") {
  initSetupWizard();
}
