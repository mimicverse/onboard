/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

/**
 * `/setup` hardware verification page:
 * 1. Readiness self-test + ActiveRelease digest check
 * 2. Authoritative backend IMU level & stationary verification (`/api/setup/imu-check`)
 * 3. Torque-off joint direction & center verification
 */

import { API_ROUTES, clearEstop, postJson, tripEstop } from "./api.js";
import { applyEstopButtonState, deriveSafetyUiState } from "./control-model.js";
import {
  RAD_TO_DEG,
  element,
  formatApiError,
  formatDeg,
  getSnapshotPermissions,
  resolveConnectionState,
  setText,
} from "./dom.js";
import { onStateSnapshot, startAdaptiveEventStream } from "./stream.js";

export function formatDigestHex(digest) {
  if (Array.isArray(digest)) {
    return digest.map((b) => (Number(b) & 0xff).toString(16).padStart(2, "0")).join("");
  }
  return typeof digest === "string" ? digest : "";
}

function formatJointDegCell(j, fresh = true) {
  if (!fresh || !j || j.valid === false || !Number.isFinite(j.position_rad)) return "—";
  return formatDeg(j.position_rad * RAD_TO_DEG);
}

/**
 * Classifies one `/setup` joint status row in parity with the main console (P2-24):
 * handles offline/stale telemetry, active/latched faults, and `position_invalid` encoder wrap.
 */
export function formatSetupJointStatus(j, { connected = true, telemetryFresh = true } = {}) {
  if (!connected) return "Offline";
  if (!telemetryFresh) return "Stale";
  if (!j || typeof j !== "object") return "Unknown";
  if (j.live_fault === true) return "Fault";
  if (j.position_status === "encoder_wrap" || (j.position_invalid === true && j.valid !== true)) {
    const raw = Number.isInteger(j.raw_position_word) ? ` (raw ${j.raw_position_word})` : "";
    return `Encoder wrap${raw}`;
  }
  if (j.valid === false) return "Offline";
  if (j.latched_fault === true) return "Latched fault";
  return "OK";
}

function formatSetupTorqueCell(j, { connected = true, telemetryFresh = true } = {}) {
  if (!connected || !telemetryFresh || !j || j.valid === false) return "—";
  return j.torque_on ? "On" : "Off";
}

function formatSetupCheckName(raw) {
  const norm = String(raw || "").trim();
  if (!norm) return "Check";
  const lowerNorm = norm.toLowerCase();
  if (lowerNorm === "self-test") return "Self-test";
  if (lowerNorm === "mcap-v060") return "MCAP recorder";
  return norm
    .replace(/[_-]+/g, " ")
    .split(/\s+/)
    .map((word, idx) => {
      const lower = word.toLowerCase();
      if (lower === "hal") return idx === 0 ? "Hardware" : "hardware";
      if (lower === "imu") return "IMU";
      if (lower === "estop") return "E-Stop";
      if (lower === "mcap") return "MCAP";
      return idx === 0 ? lower.charAt(0).toUpperCase() + lower.slice(1) : lower;
    })
    .join(" ");
}

export function initSetup() {
  const connEl = element("setup-connection");
  const estopBtn = element("emergency-stop");
  const selftestBtn = element("setup-selftest-run");
  const selftestList = element("setup-selftest-results");
  const imuCheckBtn = element("setup-imu-check");
  const imuTiltEl = element("setup-imu-tilt");
  const imuGyroEl = element("setup-imu-gyro");
  const imuGravEl = element("setup-imu-gravity");
  const imuGateEl = element("setup-imu-gate");
  const imuResultEl = element("setup-imu-result");
  const torqueBadge = element("setup-torque-badge");
  const jointRows = element("setup-joint-rows");
  const releaseEl = element("setup-active-release");

  let estopEpoch = 0;
  let lastSnap = null;
  let populatedJointKey = "";

  function syncSafetyButton() {
    if (!lastSnap) return;
    applyEstopButtonState(estopBtn, deriveSafetyUiState(lastSnap));
  }

  estopBtn?.addEventListener("click", () => {
    if (deriveSafetyUiState(lastSnap).action === "clear") {
      void clearEstop(estopEpoch);
    } else {
      void tripEstop("setup_ui");
    }
  });

  selftestBtn?.addEventListener("click", async () => {
    const res = await postJson(API_ROUTES.SETUP_SELFTEST, {});
    if (!selftestList) return;
    selftestList.hidden = false;
    selftestList.innerHTML = "";
    const checks = Array.isArray(res.data?.checks)
      ? res.data.checks
      : [{ name: "Self-test", ok: res.ok, detail: res.data?.error || "Completed" }];
    for (const c of checks) {
      const li = document.createElement("li");
      li.className = "selftest-item";
      const badge = document.createElement("span");
      badge.className = "status";
      badge.dataset.state = c.ok ? "available" : "unavailable";
      badge.textContent = c.ok ? "Pass" : "Fail";
      const copy = document.createElement("span");
      copy.className = "selftest-copy";
      const nameEl = document.createElement("strong");
      nameEl.textContent = formatSetupCheckName(c.name);
      copy.appendChild(nameEl);
      if (c.detail) {
        const detailEl = document.createElement("span");
        detailEl.className = "meta-text";
        detailEl.textContent = String(c.detail);
        copy.appendChild(detailEl);
      }
      li.append(badge, copy);
      selftestList.appendChild(li);
    }
  });

  imuCheckBtn?.addEventListener("click", async () => {
    if (!imuResultEl) return;
    const res = await postJson(API_ROUTES.SETUP_IMU_CHECK, {});
    imuResultEl.hidden = false;
    const d = res.data;
    if (!res.ok || !d) {
      imuResultEl.dataset.tone = "error";
      setText(imuResultEl, `Fail · ${formatApiError(d, "IMU check failed")}`);
      return;
    }
    if (!d.valid) {
      imuResultEl.dataset.tone = "error";
      setText(imuResultEl, `Fail · ${d.reason || "IMU sample invalid or unavailable"}`);
      return;
    }
    const tilt = Number(d.tilt_deg);
    const gyro = Number(d.gyro_norm_rad_s);
    const maxTilt = Number(d.max_tilt_deg);
    const maxGyro = Number(d.max_gyro_rad_s);
    imuResultEl.dataset.tone = d.passed ? "info" : "error";
    setText(
      imuResultEl,
      `${d.passed ? "Pass" : "Fail"} · Tilt ${tilt.toFixed(2)}° (limit ${maxTilt.toFixed(1)}°) · Gyro ${gyro.toFixed(4)} rad/s (limit ${maxGyro.toFixed(2)} rad/s)`,
    );
  });

  onStateSnapshot((snap) => {
    lastSnap = snap;
    if (connEl) {
      const status = resolveConnectionState(snap);
      connEl.dataset.state = status.state;
      setText(connEl, status.label);
    }
    estopEpoch = Number(snap.safety?.estop_epoch ?? 0);
    syncSafetyButton();
    if (releaseEl && snap.active_release) {
      const hex = formatDigestHex(snap.active_release.approval_digest);
      const digestPart = hex ? ` · ${hex.slice(0, 12)}` : "";
      setText(
        releaseEl,
        `Rev ${snap.active_release.revision} · Catalog ${snap.active_release.catalog_generation}${digestPart}`,
      );
    }
    const perms = getSnapshotPermissions(snap);
    const fresh = perms.connected && perms.telemetryFresh;
    if (!perms.connected) {
      setText(imuTiltEl, "—");
      setText(imuGyroEl, "—");
      setText(imuGravEl, "—");
      if (imuGateEl) {
        imuGateEl.dataset.state = "unavailable";
        setText(imuGateEl, "Offline");
      }
    } else if (!perms.telemetryFresh) {
      setText(imuTiltEl, "—");
      setText(imuGyroEl, "—");
      setText(imuGravEl, "—");
      if (imuGateEl) {
        imuGateEl.dataset.state = "stale";
        setText(imuGateEl, "Stale");
      }
    } else if (snap.imu) {
      const valid = Boolean(snap.imu.valid);
      if (valid && Array.isArray(snap.imu.projected_gravity) && Array.isArray(snap.imu.angular_velocity_rad_per_s)) {
        const g = snap.imu.projected_gravity;
        const w = snap.imu.angular_velocity_rad_per_s;
        const tilt = Number(snap.imu.tilt_deg);
        setText(imuTiltEl, Number.isFinite(tilt) ? `${tilt.toFixed(2)}°` : "—");
        setText(imuGyroEl, `${Math.hypot(w[0], w[1], w[2]).toFixed(4)} rad/s`);
        setText(imuGravEl, `[${g.map((v) => Number(v).toFixed(3)).join(", ")}]`);
      } else {
        setText(imuTiltEl, "—");
        setText(imuGyroEl, "—");
        setText(imuGravEl, "—");
      }
      if (imuGateEl) {
        imuGateEl.dataset.state = valid ? "available" : "stale";
        setText(imuGateEl, valid ? "Valid" : "Invalid");
      }
    } else if (imuGateEl) {
      imuGateEl.dataset.state = "stale";
      setText(imuGateEl, "Invalid");
    }
    const joints = Array.isArray(snap.joints) ? snap.joints : [];
    if (torqueBadge) {
      if (!perms.connected) {
        torqueBadge.dataset.state = "unavailable";
        setText(torqueBadge, "Offline");
      } else if (!perms.telemetryFresh) {
        torqueBadge.dataset.state = "stale";
        setText(torqueBadge, "Stale");
      } else if (joints.length === 0) {
        torqueBadge.dataset.state = "idle";
        setText(torqueBadge, "Unknown");
      } else {
        const anyTorque = joints.some((j) => j.torque_on);
        torqueBadge.dataset.state = anyTorque ? "busy" : "available";
        setText(torqueBadge, anyTorque ? "Torque on" : "Torque off");
      }
    }
    if (jointRows && joints.length > 0) {
      const nextKey = joints.map((j) => j.name).join(",");
      if (nextKey !== populatedJointKey) {
        populatedJointKey = nextKey;
        jointRows.innerHTML = "";
        joints.forEach((j, idx) => {
          const tr = document.createElement("tr");
          const cells = [
            { text: String(idx), cls: "mono-num num-col" },
            { text: String(j.name || ""), cls: "" },
            { text: formatJointDegCell(j, fresh), cls: "mono-num num-col" },
            { text: formatSetupTorqueCell(j, perms), cls: "" },
            { text: formatSetupJointStatus(j, perms), cls: "" },
          ];
          for (const cell of cells) {
            const td = document.createElement("td");
            if (cell.cls) td.className = cell.cls;
            td.textContent = cell.text;
            tr.appendChild(td);
          }
          jointRows.appendChild(tr);
        });
      } else {
        joints.forEach((j, idx) => {
          const tr = jointRows.children[idx];
          if (!tr || tr.children.length < 5) return;
          setText(tr.children[2], formatJointDegCell(j, fresh));
          setText(tr.children[3], formatSetupTorqueCell(j, perms));
          setText(tr.children[4], formatSetupJointStatus(j, perms));
        });
      }
    }
  });

  const stream = startAdaptiveEventStream(API_ROUTES.EVENTS);
  return {
    stop() {
      stream.stop();
    },
  };
}

if (typeof document !== "undefined") {
  if (document.readyState === "loading") document.addEventListener("DOMContentLoaded", initSetup);
  else initSetup();
}
