/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

/**
 * Simulation-only general multi-robot fleet deployment checkbox & GPU `InstancedMesh` renderer.
 * STRICTLY compiled behind `#[cfg(feature = "simulation")]` (`0` bytes in real ARM64 binary!).
 * Decoupled from any single skill: deploys `N` robots in the open floor and renders whatever
 * pose or skill is active in the studio console. Dynamically injects ONE checkbox into
 * `.view-tools` (zero edits to `web/index.html`).
 */

import { postJson } from "../js/api.js";
import { formatApiError, setText } from "../js/dom.js";

// Outer HTTP budget = 15s backend MuJoCo compile/toggle worker budget + 3s bridge/HTTP margin.
export const MULTI_ROBOT_REQUEST_TIMEOUT_MS = 18_000;

export const FLEET_CAMERA_POLICY = Object.freeze({
  framingMargin: 1.35,
  minDistanceM: 2.0,
  fallbackDistanceM: 4.8,
  fallbackLookat: Object.freeze([0, 0, 0.25]),
  minRobotPaddingM: 0.35,
  minLookatHeightM: 0.15,
});

export function computeFleetFraming(
  fleet,
  { bodies = null, sceneExtent = null, fovyDeg = 45, aspect = 1.6 } = {},
) {
  const count = Number(fleet?.robot_count) || 0;
  const ids = Array.isArray(fleet?.robot_body_ids) ? fleet.robot_body_ids : [];
  const poses = Array.isArray(fleet?.poses) ? fleet.poses : [];
  const strideRobot = ids.length * 7;

  if (count > 0 && ids.length > 0 && poses.length >= count * strideRobot) {
    let minX = Infinity;
    let maxX = -Infinity;
    let minY = Infinity;
    let maxY = -Infinity;
    let minZ = Infinity;
    let maxZ = -Infinity;
    for (let r = 0; r < count; r++) {
      const base = r * strideRobot;
      const x = poses[base];
      const y = poses[base + 1];
      const z = poses[base + 2];
      if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) continue;
      if (x < minX) minX = x;
      if (x > maxX) maxX = x;
      if (y < minY) minY = y;
      if (y > maxY) maxY = y;
      if (z < minZ) minZ = z;
      if (z > maxZ) maxZ = z;
    }
    if (Number.isFinite(minX)) {
      const cx = 0.5 * (minX + maxX);
      const cy = 0.5 * (minY + maxY);
      const cz = 0.5 * (minZ + maxZ);
      let maxBodyRadius = FLEET_CAMERA_POLICY.minRobotPaddingM;
      if (Array.isArray(bodies)) {
        for (const id of ids) {
          const br = Number(bodies[id]?.boundRadiusM ?? 0);
          if (Number.isFinite(br) && br > maxBodyRadius) maxBodyRadius = br;
        }
      }
      const halfDiag = 0.5 * Math.hypot(maxX - minX, maxY - minY, maxZ - minZ);
      const boundRadius = halfDiag + maxBodyRadius;
      const clampedFovy = Math.min(120, Math.max(10, Number.isFinite(fovyDeg) ? fovyDeg : 45));
      const halfFovV = ((clampedFovy * Math.PI) / 180) * 0.5;
      const effAspect = Number.isFinite(aspect) && aspect > 0.1 ? aspect : 1.6;
      const halfFovH = Math.atan(Math.tan(halfFovV) * effAspect);
      const limitingHalfFov = Math.min(halfFovV, halfFovH);
      const requiredDist =
        (boundRadius / Math.max(0.1, Math.sin(limitingHalfFov))) * FLEET_CAMERA_POLICY.framingMargin;
      return {
        lookat: [cx, cy, Math.max(FLEET_CAMERA_POLICY.minLookatHeightM, cz)],
        distance: Math.max(FLEET_CAMERA_POLICY.minDistanceM, requiredDist),
      };
    }
  }
  if (Number.isFinite(sceneExtent) && sceneExtent > 0) {
    const clampedFovy = Math.min(120, Math.max(10, Number.isFinite(fovyDeg) ? fovyDeg : 45));
    const halfFovV = ((clampedFovy * Math.PI) / 180) * 0.5;
    const requiredDist =
      ((sceneExtent * 0.65) / Math.max(0.1, Math.sin(halfFovV))) * FLEET_CAMERA_POLICY.framingMargin;
    return {
      lookat: FLEET_CAMERA_POLICY.fallbackLookat.slice(),
      distance: Math.max(FLEET_CAMERA_POLICY.minDistanceM, requiredDist),
    };
  }
  return {
    lookat: FLEET_CAMERA_POLICY.fallbackLookat.slice(),
    distance: FLEET_CAMERA_POLICY.fallbackDistanceM,
  };
}

function injectMultiRobotCheckbox(onToggle) {
  if (typeof document === "undefined") return null;
  const tools = document.querySelector(".view-tools");
  if (!tools) return null;
  const existing = document.getElementById("sim-multi-robot");
  if (existing) return existing;

  const label = document.createElement("label");
  label.className = "view-tool-toggle";
  label.title = "Toggle multi-robot fleet view";

  const checkbox = document.createElement("input");
  checkbox.id = "sim-multi-robot";
  checkbox.type = "checkbox";
  checkbox.addEventListener("change", () => onToggle(checkbox.checked));

  const span = document.createElement("span");
  span.textContent = "Multi-robot";
  label.append(checkbox, span);
  tools.appendChild(label);
  return checkbox;
}

function formatFleetStatus(count) {
  return `Multi-robot · ${count} ${count === 1 ? "robot" : "robots"}`;
}

export function createMultiRobotController({
  THREE,
  core,
  bodyGroups,
  bodies = null,
  sceneExtent = null,
  status,
  baseStatusText,
}) {
  const fleetRoot = new THREE.Group();
  fleetRoot.name = "multi-robot-root";
  fleetRoot.visible = false;
  core.contentRoot.add(fleetRoot);

  let mode = "off"; // "off" | "loading" | "ready"
  let pending = false;
  let statusNotice = null;
  let fenceEpoch = null;
  let fenceSeq = null;
  let fenceFromHttp = false;
  let robotCount = 0;
  let robotBodyIds = [];
  let instances = []; // [{ bodySlot, mesh, localMatrix }]
  let savedSingleDistance = null;
  let framedForCurrentActivation = false;

  const bodyMatrix = new THREE.Matrix4();
  const finalMatrix = new THREE.Matrix4();
  const posVec = new THREE.Vector3();
  const quatObj = new THREE.Quaternion();
  const unitScale = new THREE.Vector3(1, 1, 1);

  function parseFiniteNumber(value) {
    if (value === undefined || value === null || value === "") return null;
    const num = Number(value);
    return Number.isFinite(num) ? num : null;
  }

  function isBehindFence(epoch, seq, inclusive) {
    if (fenceEpoch !== null && epoch !== null) {
      if (epoch < fenceEpoch) return true;
      if (epoch > fenceEpoch) return false;
    }
    if (fenceSeq !== null && seq !== null) {
      return inclusive ? seq <= fenceSeq : seq < fenceSeq;
    }
    return false;
  }

  function updateFence(epoch, seq, fromHttp) {
    if (epoch !== null && (fenceEpoch === null || epoch > fenceEpoch)) {
      fenceEpoch = epoch;
      fenceSeq = seq;
      fenceFromHttp = fromHttp;
    } else if (seq !== null && (fenceSeq === null || seq >= fenceSeq)) {
      fenceSeq = seq;
      fenceFromHttp = fromHttp;
    }
  }

  function clearInstances() {
    for (const item of instances) {
      fleetRoot.remove(item.mesh);
      item.mesh.dispose?.();
    }
    instances = [];
    robotCount = 0;
    robotBodyIds = [];
  }

  function setSingleRobotVisible(visible, ids) {
    for (const b of ids) {
      if (bodyGroups[b]) bodyGroups[b].visible = visible;
    }
  }

  function rebuildInstances(count, ids) {
    clearInstances();
    robotCount = count;
    robotBodyIds = ids.slice();
    const idToSlot = new Map(robotBodyIds.map((id, idx) => [id, idx]));
    for (const [bodyId, slot] of idToSlot.entries()) {
      const grp = bodyGroups[bodyId];
      if (!grp) continue;
      for (const child of grp.children) {
        if (!child.isMesh || !child.geometry || !child.material) continue;
        const inst = new THREE.InstancedMesh(child.geometry, child.material, count);
        inst.frustumCulled = false;
        const localMatrix = new THREE.Matrix4().compose(
          child.position,
          child.quaternion,
          child.scale,
        );
        fleetRoot.add(inst);
        instances.push({ bodySlot: slot, mesh: inst, localMatrix });
      }
    }
  }

  function applyFleetFrame(fleet) {
    if (
      !fleet ||
      !fleet.enabled ||
      !Array.isArray(fleet.poses) ||
      !Array.isArray(fleet.robot_body_ids)
    ) {
      return;
    }
    const count = Number(fleet.robot_count) || 0;
    const ids = fleet.robot_body_ids;
    if (count <= 0 || ids.length === 0) return;

    if (
      count !== robotCount ||
      ids.length !== robotBodyIds.length ||
      ids.some((v, i) => v !== robotBodyIds[i])
    ) {
      if (robotBodyIds.length > 0) setSingleRobotVisible(true, robotBodyIds);
      rebuildInstances(count, ids);
      setSingleRobotVisible(false, robotBodyIds);
    }

    const poses = fleet.poses;
    const strideRobot = ids.length * 7;
    if (poses.length < count * strideRobot) return;

    for (const item of instances) {
      const bodyOffset = item.bodySlot * 7;
      for (let r = 0; r < count; r++) {
        const base = r * strideRobot + bodyOffset;
        posVec.set(poses[base], poses[base + 1], poses[base + 2]);
        quatObj.set(poses[base + 4], poses[base + 5], poses[base + 6], poses[base + 3]);
        bodyMatrix.compose(posVec, quatObj, unitScale);
        finalMatrix.multiplyMatrices(bodyMatrix, item.localMatrix);
        item.mesh.setMatrixAt(r, finalMatrix);
      }
      item.mesh.instanceMatrix.needsUpdate = true;
    }
    fleetRoot.visible = true;
    setText(status, formatFleetStatus(count));
  }

  function deactivateVisuals() {
    fleetRoot.visible = false;
    if (robotBodyIds.length > 0) setSingleRobotVisible(true, robotBodyIds);
    clearInstances();
    framedForCurrentActivation = false;
    if (savedSingleDistance !== null && core?.cameraState) {
      core.cameraState.distance = savedSingleDistance;
      savedSingleDistance = null;
    }
    setText(status, baseStatusText);
  }

  function frameFleetOverviewOnce(fleet) {
    if (!core?.cameraState || framedForCurrentActivation) return;
    if (savedSingleDistance === null) {
      savedSingleDistance = core.cameraState.distance;
    }
    const framing = computeFleetFraming(fleet, {
      bodies,
      sceneExtent,
      fovyDeg: core.cameraState.fovy,
      aspect: core.getDims?.().aspect,
    });
    const hasPoses = Array.isArray(fleet?.poses) && fleet.poses.length > 0;
    if (core.cameraState.distance < framing.distance * 0.92) {
      core.cameraState.distance = Math.min(core.cameraState.maxDistance ?? 18.0, framing.distance);
      core.cameraState.lookat = framing.lookat.slice();
    }
    if (hasPoses) {
      framedForCurrentActivation = true;
    }
  }

  function applyFleetState({ nextMode, fleet = null, notice = null, syncCheckbox = true }) {
    if (nextMode === "off") {
      const wasVisible = mode !== "off" || instances.length > 0 || fleetRoot.visible;
      mode = "off";
      statusNotice = notice;
      if (wasVisible) deactivateVisuals();
      if (checkbox && syncCheckbox) checkbox.checked = false;
      if (notice) setText(status, notice);
      return;
    }
    if (nextMode === "loading") {
      mode = "loading";
      statusNotice = null;
      if (checkbox && syncCheckbox) checkbox.checked = true;
      setText(status, "Multi-robot · Loading…");
      return;
    }
    mode = "ready";
    statusNotice = null;
    if (checkbox && syncCheckbox) checkbox.checked = true;
    frameFleetOverviewOnce(fleet);
    applyFleetFrame(fleet);
  }

  const checkbox = injectMultiRobotCheckbox(async (nextChecked) => {
    if (pending) return;
    pending = true;
    if (checkbox) checkbox.disabled = true;
    if (nextChecked) setText(status, "Multi-robot · Loading…");
    try {
      const res = await postJson(
        "/api/simulation/world/multi-robot",
        { enabled: nextChecked },
        { timeoutMs: MULTI_ROBOT_REQUEST_TIMEOUT_MS },
      );
      if (!res.ok) {
        if (checkbox) checkbox.checked = mode !== "off";
        statusNotice = formatApiError(res.data, "Multi-robot unavailable");
        setText(status, statusNotice);
        return;
      }
      const epoch = parseFiniteNumber(res.data?.world_epoch);
      const seq = parseFiniteNumber(res.data?.frame_seq);
      const fleet = res.data?.payload?.fleet ?? null;
      const nextMode = !nextChecked
        ? "off"
        : fleet?.status === "failed"
          ? "off"
          : fleet?.status === "loading"
            ? "loading"
            : "ready";
      if (isBehindFence(epoch, seq, false) || (mode === "ready" && nextMode === "loading")) {
        return;
      }
      updateFence(epoch, seq, true);
      const notice =
        fleet?.status === "failed"
          ? fleet.error
            ? `Multi-robot failed: ${fleet.error}`
            : "Multi-robot failed"
          : null;
      applyFleetState({ nextMode, fleet, notice, syncCheckbox: true });
    } catch (err) {
      if (checkbox) checkbox.checked = mode !== "off";
      statusNotice = `Multi-robot failed: ${err?.message || err}`;
      setText(status, statusNotice);
    } finally {
      pending = false;
      if (checkbox) checkbox.disabled = false;
    }
  });

  return {
    isActive: () => mode === "ready",
    ownsStatus: () => mode !== "off" || statusNotice !== null,
    getMode: () => mode,
    update(frame) {
      if (!frame || typeof frame !== "object") return;
      const epoch = parseFiniteNumber(frame.world_epoch);
      const seq = parseFiniteNumber(frame.frame_seq);
      if (isBehindFence(epoch, seq, fenceFromHttp)) return;
      const fleet = frame.fleet;
      const nextMode =
        fleet?.status === "failed"
          ? "off"
          : fleet?.status === "loading"
            ? "loading"
            : fleet?.enabled
              ? "ready"
              : frame.multi_robot_enabled === false || (mode !== "loading" && (fleet === null || fleet?.enabled === false))
                ? "off"
                : null;
      if (pending && nextMode !== "ready" && fleet?.status !== "failed") return;
      updateFence(epoch, seq, false);
      if (!nextMode) return;
      const notice =
        fleet?.status === "failed"
          ? fleet.error
            ? `Multi-robot failed: ${fleet.error}`
            : "Multi-robot failed"
          : null;
      applyFleetState({ nextMode, fleet, notice, syncCheckbox: !pending });
    },
  };
}
