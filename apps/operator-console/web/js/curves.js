/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

import { element } from "./api.js";
import { DEG_TO_RAD, HEAD_JOINT_NAMES } from "./control/store.js";

export const CURVE_HISTORY_LIMIT = 500;

export function createRingBuffer(limit = CURVE_HISTORY_LIMIT) {
  const items = [];
  return {
    push(sample) {
      items.push(sample);
      if (items.length > limit) items.shift();
    },
    clear() {
      items.length = 0;
    },
    values() {
      return items;
    },
  };
}

export function extractJointStatus(observation, jointName) {
  const samples = observation?.feedback?.samples;
  if (Array.isArray(samples)) {
    for (const [, name, reading] of samples) {
      if (name !== jointName) continue;
      if (reading?.Fault) {
        const faultKind = reading.Fault.kind;
        if (faultKind === "NotSampled") {
          return { kind: "not_sampled", reason: "Not sampled" };
        }
        const detail = reading.Fault.detail || faultKind || "fault";
        return { kind: "fault", reason: `Fault: ${detail}` };
      }
      const m = reading?.Measured;
      if (!m) return { kind: "fault", reason: "Fault: unmeasured" };
      const observedNs = m.last_observed_at?.ns ?? observation?.feedback?.finished_at?.ns;
      const t = Number.isFinite(observedNs) ? observedNs / 1e6 : performance.now();
      return {
        kind: "measured",
        source: "body",
        sample: {
          t,
          position: Number.isFinite(m.position_rad) ? m.position_rad : null,
          velocity: Number.isFinite(m.velocity_rad_per_s) ? m.velocity_rad_per_s : null,
          current: Number.isFinite(m.current_a) ? m.current_a : null,
          temperature: Number.isFinite(m.temperature_c) ? m.temperature_c : null,
        },
      };
    }
  }
  if (HEAD_JOINT_NAMES.has(jointName)) {
    const gSrc = observation?.gimbal_observation ?? observation;
    if (gSrc?.connected !== true) {
      return { kind: "missing", source: "gimbal", reason: "Disconnected" };
    }
    const g = gSrc?.gimbal;
    if (!g || !gSrc?.gimbal_recently_received) {
      return { kind: "missing", source: "gimbal", reason: "No gimbal sample" };
    }
    if (g.fault) {
      return { kind: "fault", source: "gimbal", reason: `Gimbal fault ${g.fault}` };
    }
    const observedNs = g.observed_at?.ns;
    const t = Number.isFinite(observedNs) ? observedNs / 1e6 : performance.now();
    let posDeg = null;
    let velDegS = null;
    if (jointName === "head_yaw_joint") {
      posDeg = g.estimate?.yaw_deg;
      velDegS = g.estimate?.yaw_rate_deg_per_s;
    } else if (jointName === "head_pitch_joint") {
      posDeg = g.estimate?.pitch_deg;
    } else if (jointName === "head_roll_joint") {
      posDeg = g.body_joints?.roll_deg;
      velDegS = g.body_joints?.roll_rate_deg_per_s;
    }
    if (!Number.isFinite(posDeg)) {
      return { kind: "not_sampled", source: "gimbal", reason: "Waiting for head axis feedback" };
    }
    return {
      kind: "measured",
      source: "gimbal",
      sample: {
        t,
        position: posDeg * DEG_TO_RAD,
        velocity: Number.isFinite(velDegS) ? velDegS * DEG_TO_RAD : null,
        current: null,
        temperature: null,
      },
    };
  }
  return {
    kind: "missing",
    reason: Array.isArray(samples) ? "Joint unavailable" : "No joint samples",
  };
}

export function extractJointTelemetry(observation, jointName) {
  const state = extractJointStatus(observation, jointName);
  return state.kind === "measured" ? state.sample : null;
}

const SERIES = [
  { key: "position", label: "Pos (rad)", color: "#2d8a78" },
  { key: "velocity", label: "Vel (rad/s)", color: "#d97706" },
  { key: "current", label: "Curr (A)", color: "#dc2626" },
  { key: "temperature", label: "Temp (°C)", color: "#6d28d9" },
];
const GAP_BREAK_MS = 1500;

export function initMotorCurves() {
  const panel = element("motor-curves");
  const select = element("curve-joint");
  const pauseBtn = element("curve-pause");
  const clearBtn = element("curve-clear");
  const readout = element("curve-readout");
  const canvas = element("curve-canvas");
  if (!panel || !select || !canvas) return;

  const ctx = canvas.getContext("2d");
  const ring = createRingBuffer(CURVE_HISTORY_LIMIT);
  let paused = false;
  let knownJoints = [];
  let selectedJoint = select.value || "";
  let raf;

  function syncJointOptions(observation) {
    const names = [];
    const seen = new Set();
    const samples = observation?.feedback?.samples;
    if (Array.isArray(samples)) {
      for (const [, name] of samples) {
        if (name && !seen.has(name)) {
          seen.add(name);
          names.push(name);
        }
      }
    }
    const gSrc = observation?.gimbal_observation ?? observation;
    if (gSrc?.gimbal) {
      const supportsRoll = Boolean(
        gSrc.gimbal.body_joints_supported === true || gSrc.gimbal.body_joints != null,
      );
      const headJoints = supportsRoll
        ? [...HEAD_JOINT_NAMES]
        : ["head_yaw_joint", "head_pitch_joint"];
      for (const headName of headJoints) {
        if (!seen.has(headName)) {
          seen.add(headName);
          names.push(headName);
        }
      }
    }
    if (names.length === 0) return;
    if (!selectedJoint && names.length > 0) {
      selectedJoint = names[0];
    }
    const missingSelected = Boolean(selectedJoint && !names.includes(selectedJoint));
    const optionKeys = missingSelected ? [...names, `__missing__:${selectedJoint}`] : names;
    if (
      optionKeys.length === knownJoints.length &&
      optionKeys.every((key, idx) => key === knownJoints[idx])
    ) {
      return;
    }
    knownJoints = optionKeys;
    const options = names.map((name) => {
      const opt = document.createElement("option");
      opt.value = name;
      opt.textContent = name;
      return opt;
    });
    if (missingSelected) {
      // Preserve selected joint identity while missing so the browser never silently jumps to
      // axis 0 and stitches another joint's samples onto the existing ring history.
      const missingOpt = document.createElement("option");
      missingOpt.value = selectedJoint;
      missingOpt.textContent = `${selectedJoint} (missing)`;
      options.unshift(missingOpt);
    }
    select.replaceChildren(...options);
    if (selectedJoint) {
      select.value = selectedJoint;
    }
  }

  function draw() {
    raf = undefined;
    if (!panel.open || !ctx) return;
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const width = Math.max(320, canvas.clientWidth || 640);
    const height = 210;
    if (canvas.width !== Math.round(width * dpr) || canvas.height !== Math.round(height * dpr)) {
      canvas.width = Math.round(width * dpr);
      canvas.height = Math.round(height * dpr);
    }
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.fillStyle = "#16141d";
    ctx.fillRect(0, 0, width, height);

    const padLeft = 10;
    const padRight = 10;
    const padTop = 18;
    const padBottom = 18;
    const plotW = width - padLeft - padRight;
    const plotH = height - padTop - padBottom;

    // Subtle horizontal guide lines
    ctx.strokeStyle = "rgba(255,255,255,0.08)";
    ctx.lineWidth = 1;
    for (let i = 0; i <= 4; i++) {
      const y = padTop + (plotH * i) / 4;
      ctx.beginPath();
      ctx.moveTo(padLeft, y);
      ctx.lineTo(width - padRight, y);
      ctx.stroke();
    }

    const data = ring.values();
    if (data.length < 2) {
      ctx.fillStyle = "rgba(236, 232, 244, 0.55)";
      ctx.font = "12px ui-monospace, monospace";
      ctx.fillText("Waiting for live joint telemetry samples…", padLeft + 8, padTop + plotH / 2);
      return;
    }

    const tMin = data[0].t;
    const tMax = data[data.length - 1].t;
    const tSpan = tMax > tMin ? tMax - tMin : 0;

    for (const s of SERIES) {
      const vals = data.map((d) => d[s.key]).filter((v) => v !== null);
      if (vals.length < 2) continue;
      let min = Math.min(...vals);
      let max = Math.max(...vals);
      if (max - min < 1e-3) {
        min -= 0.5;
        max += 0.5;
      }
      ctx.strokeStyle = s.color;
      ctx.lineWidth = 1.6;
      ctx.beginPath();
      let started = false;
      const xDenom = Math.max(1, data.length - 1);
      for (let i = 0; i < data.length; i++) {
        const v = data[i][s.key];
        if (v === null) {
          started = false;
          continue;
        }
        if (i > 0 && Math.abs(data[i].t - data[i - 1].t) > GAP_BREAK_MS) {
          started = false;
        }
        const x =
          tSpan > 0
            ? padLeft + ((data[i].t - tMin) / tSpan) * plotW
            : padLeft + (i / xDenom) * plotW;
        const y = padTop + plotH - ((v - min) / (max - min)) * plotH;
        if (!started) {
          ctx.moveTo(x, y);
          started = true;
        } else {
          ctx.lineTo(x, y);
        }
      }
      ctx.stroke();
    }

    // Legend bar with dynamic spacing based on measured text width
    ctx.font = "11px ui-monospace, monospace";
    let lx = padLeft + 4;
    for (const s of SERIES) {
      ctx.fillStyle = s.color;
      ctx.fillRect(lx, 5, 9, 4);
      ctx.fillStyle = "rgba(236, 232, 244, 0.88)";
      ctx.fillText(s.label, lx + 13, 11);
      lx += Math.ceil(ctx.measureText(s.label).width) + 26;
    }
  }

  function schedule() {
    if (raf === undefined && panel.open) {
      raf = requestAnimationFrame(draw);
    }
  }

  select.addEventListener("change", () => {
    selectedJoint = select.value || "";
    ring.clear();
    readout.textContent = "—";
    schedule();
  });
  pauseBtn.addEventListener("click", () => {
    paused = !paused;
    pauseBtn.textContent = paused ? "Resume" : "Pause";
  });
  clearBtn.addEventListener("click", () => {
    ring.clear();
    readout.textContent = "—";
    schedule();
  });
  panel.addEventListener("toggle", () => {
    if (panel.open) schedule();
  });
  if (typeof ResizeObserver !== "undefined") {
    const observer = new ResizeObserver(() => schedule());
    observer.observe(canvas);
  }

  window.addEventListener("onboard-observations", (event) => {
    const obs = event.detail;
    syncJointOptions(obs);
    const activeJoint = selectedJoint || select.value;
    if (!panel.open || paused || !activeJoint) return;
    const isGimbalOnlyJoint =
      HEAD_JOINT_NAMES.has(activeJoint) &&
      !obs?.feedback?.samples?.some(([, name]) => name === activeJoint);
    const monotonicGapT = () => {
      const gNs = (obs?.gimbal_observation ?? obs)?.gimbal?.observed_at?.ns;
      const bNs = obs?.feedback?.finished_at?.ns;
      if (isGimbalOnlyJoint && Number.isFinite(gNs)) return gNs / 1e6;
      if (!isGimbalOnlyJoint && Number.isFinite(bNs)) return bNs / 1e6;
      if (Number.isFinite(obs?.server_monotonic_ms)) return obs.server_monotonic_ms;
      const prev = ring.values().at(-1);
      return prev ? prev.t : performance.now();
    };
    if (!isGimbalOnlyJoint && (obs?.connected !== true || obs?.feedback_fresh !== true)) {
      ring.push({ t: monotonicGapT(), position: null, velocity: null, current: null, temperature: null });
      readout.textContent =
        obs?.connected !== true
          ? "Disconnected"
          : obs?.feedback_fresh === false
            ? "Stale telemetry"
            : "Sample age unavailable";
      schedule();
      return;
    }
    const reading = extractJointStatus(obs, activeJoint);
    if (reading.kind !== "measured") {
      ring.push({ t: monotonicGapT(), position: null, velocity: null, current: null, temperature: null });
      readout.textContent = reading.reason;
      schedule();
      return;
    }
    const sample = reading.sample;
    ring.push(sample);
    const fmt = (v, u) => (v == null ? "—" : `${v.toFixed(3)} ${u}`);
    readout.textContent = `Pos ${fmt(sample.position, "rad")} · Vel ${fmt(sample.velocity, "rad/s")} · Curr ${fmt(sample.current, "A")} · Temp ${sample.temperature == null ? "—" : `${sample.temperature.toFixed(1)} °C`}`;
    schedule();
  });
}
