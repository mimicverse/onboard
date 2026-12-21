/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

/**
 * Simulation-only 3D force-vector arrow overlay (`world-push.js`).
 * STRICTLY compiled behind `#[cfg(feature = "simulation")]` (`0` bytes in real ARM64 binary!).
 *
 * Renders one simple 3D arrow per live external force in `frame.active_pushes`:
 * - Tip: exact physical windward surface application point `[ox, oy, oz]`
 * - Direction: exact unit vector of `[fx, fy, fz]` pointing INTO the impact point
 * - Geometry & length: derived strictly from MuJoCo `visual` scale (`stat.meansize`,
 *   `stat.extent`, `scale.forcewidth`, `map.force`) with zero robot-scale hardcoding.
 * Shown solely while the force is actively applied (no rings, fades, or HUD flashes).
 */

const PUSH_VISUAL_RATIOS = Object.freeze({
  shaftRadiusToForceWidth: 2.0,
  headRadiusToShaft: 2.7,
  headLenToHeadRadius: 2.5,
  minLenToHeadLen: 1.4,
  maxLenToExtent: 0.4,
  forceGainMultiplier: 4.0,
  fallbackMeansizeToExtent: 0.03,
  fallbackForcewidthRatio: 0.1,
  fallbackMapForce: 0.005,
  fallbackExtentM: 2.0,
});

export function extractPushVisualParams(visual) {
  const rawExtent = visual?.stat?.extent;
  const extent =
    Number.isFinite(rawExtent) && rawExtent > 0 ? rawExtent : PUSH_VISUAL_RATIOS.fallbackExtentM;
  const rawMeansize = visual?.stat?.meansize;
  const meansize =
    Number.isFinite(rawMeansize) && rawMeansize > 0
      ? rawMeansize
      : extent * PUSH_VISUAL_RATIOS.fallbackMeansizeToExtent;
  const rawForceWidth = visual?.scale?.forcewidth;
  const forcewidth =
    Number.isFinite(rawForceWidth) && rawForceWidth > 0
      ? rawForceWidth
      : PUSH_VISUAL_RATIOS.fallbackForcewidthRatio;
  const rawMapForce = visual?.map?.force;
  const mapForce =
    Number.isFinite(rawMapForce) && rawMapForce > 0
      ? rawMapForce
      : PUSH_VISUAL_RATIOS.fallbackMapForce;

  const shaftRad = forcewidth * meansize * PUSH_VISUAL_RATIOS.shaftRadiusToForceWidth;
  const headRad = shaftRad * PUSH_VISUAL_RATIOS.headRadiusToShaft;
  const headLen = headRad * PUSH_VISUAL_RATIOS.headLenToHeadRadius;
  const minArrowLen = headLen * PUSH_VISUAL_RATIOS.minLenToHeadLen;
  const maxArrowLen = Math.max(minArrowLen * 2.0, extent * PUSH_VISUAL_RATIOS.maxLenToExtent);
  const metersPerNewton = mapForce * extent * PUSH_VISUAL_RATIOS.forceGainMultiplier;
  return { shaftRad, headRad, headLen, minArrowLen, maxArrowLen, metersPerNewton };
}

function createForceArrow(THREE, parent, dims) {
  const pivot = new THREE.Group();
  pivot.visible = false;

  const mat = new THREE.MeshBasicMaterial({
    color: 0xff5a2f,
    depthTest: false,
    depthWrite: false,
  });
  const shaftGeo = new THREE.CylinderGeometry(dims.shaftRad, dims.shaftRad, 1, 10);
  shaftGeo.translate(0, 0.5, 0);
  const shaft = new THREE.Mesh(shaftGeo, mat);
  shaft.renderOrder = 2;

  const headGeo = new THREE.ConeGeometry(dims.headRad, dims.headLen, 12);
  headGeo.translate(0, dims.headLen * 0.5, 0);
  const head = new THREE.Mesh(headGeo, mat);
  head.renderOrder = 2;

  pivot.add(shaft, head);
  parent.add(pivot);
  return { pivot, shaft, head };
}

export function createPushOverlay(THREE, parent, visual = null) {
  const dims = extractPushVisualParams(visual);
  const root = new THREE.Group();
  root.name = "mujoco_push_overlay";
  parent.add(root);

  const upAxis = new THREE.Vector3(0, 1, 0);
  const dirVec = new THREE.Vector3();
  const quat = new THREE.Quaternion();
  /** @type {Array<ReturnType<typeof createForceArrow>>} */
  const pool = [];

  function ensureArrow(idx) {
    while (pool.length <= idx) {
      pool.push(createForceArrow(THREE, root, dims));
    }
    return pool[idx];
  }

  function update(pushes) {
    let idx = 0;
    if (Array.isArray(pushes)) {
      for (const p of pushes) {
        if (!p || !Array.isArray(p.origin) || !Array.isArray(p.force)) continue;
        const fx = Number(p.force[0]) || 0;
        const fy = Number(p.force[1]) || 0;
        const fz = Number(p.force[2]) || 0;
        const mag = Math.hypot(fx, fy, fz);
        if (!Number.isFinite(mag) || mag < 1e-3) continue;
        const ox = Number(p.origin[0]) || 0;
        const oy = Number(p.origin[1]) || 0;
        const oz = Number(p.origin[2]) || 0;
        if (!Number.isFinite(ox) || !Number.isFinite(oy) || !Number.isFinite(oz)) continue;

        const arrow = ensureArrow(idx++);
        dirVec.set(fx / mag, fy / mag, fz / mag);
        quat.setFromUnitVectors(upAxis, dirVec);

        const totalLen = Math.min(
          dims.maxArrowLen,
          Math.max(dims.minArrowLen, mag * dims.metersPerNewton),
        );
        const shaftLen = Math.max(dims.headLen * 0.25, totalLen - dims.headLen);
        arrow.pivot.position.set(
          ox - dirVec.x * totalLen,
          oy - dirVec.y * totalLen,
          oz - dirVec.z * totalLen,
        );
        arrow.pivot.quaternion.copy(quat);
        arrow.shaft.scale.set(1, shaftLen, 1);
        arrow.head.position.set(0, shaftLen, 0);
        arrow.pivot.visible = true;
      }
    }
    for (let i = idx; i < pool.length; i++) {
      pool[i].pivot.visible = false;
    }
  }

  return { update, dims };
}
