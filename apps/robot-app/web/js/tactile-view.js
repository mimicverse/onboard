/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

/**
 * SSOT 3D Tactile Overlay Renderer (`tactile-view.js`).
 *
 * Mounts capacitive touch grids and pressure indicator pads strictly onto explicit
 * `manifest.tactile_mounts` targets (`mount_link`, optional `mount_visual`, local `mount_face`),
 * deriving exact panel coordinates directly from the rendered URDF/STL outer-face geometry
 * (zero hardcoded link names, offsets, or panel sizes).
 */

const SURFACE_OFFSET_M = 0.0007;
const TILE_LIFT_M = 0.0005;
const CELL_FILL_RATIO = 0.82;
const BACKING_PAD_RATIO = 0.04;

// Right-handed local face tangent bases (u = viewer right, v = viewer up, n = outward normal; u x v = n).
export const TACTILE_FACE_BASES = Object.freeze({
  "+X": Object.freeze({ n: [1, 0, 0], u: [0, 1, 0], v: [0, 0, 1] }),
  "-X": Object.freeze({ n: [-1, 0, 0], u: [0, -1, 0], v: [0, 0, 1] }),
  "+Y": Object.freeze({ n: [0, 1, 0], u: [-1, 0, 0], v: [0, 0, 1] }),
  "-Y": Object.freeze({ n: [0, -1, 0], u: [1, 0, 0], v: [0, 0, 1] }),
  "+Z": Object.freeze({ n: [0, 0, 1], u: [1, 0, 0], v: [0, 1, 0] }),
  "-Z": Object.freeze({ n: [0, 0, -1], u: [1, 0, 0], v: [0, -1, 0] }),
});

const COLOR_OFFLINE = 0x263040;
const COLOR_IDLE = 0x3b485e;
const COLOR_BACKING_IDLE = 0x141923;
const COLOR_BACKING_ACTIVE = 0x1d293b;
const COLOR_TOUCH_ACTIVE = 0x14e8a8;

const PRESSURE_HEAT_HEX = Object.freeze([
  COLOR_IDLE,
  0x239e99,
  0x33ccad,
  0xf0b82e,
  0xf77324,
  0xfa3852,
]);

export const DEFAULT_PRESSURE_CALIBRATION = Object.freeze({
  heatThresholdsMv: Object.freeze([18, 45, 100, 200, 400]),
  baselineNoiseMv: 15,
  baselineAlpha: 0.08,
});

export function resolvePressureCalibration(rawCal) {
  const cal = rawCal && typeof rawCal === "object" ? rawCal : null;
  const rawThresholds = cal?.heat_thresholds_mv ?? cal?.heatThresholdsMv;
  const heatThresholdsMv =
    Array.isArray(rawThresholds) &&
    rawThresholds.length === 5 &&
    rawThresholds.every((v) => Number.isFinite(v) && v > 0)
      ? Object.freeze(rawThresholds.slice())
      : DEFAULT_PRESSURE_CALIBRATION.heatThresholdsMv;
  const rawNoise = Number(cal?.baseline_noise_mv ?? cal?.baselineNoiseMv);
  const baselineNoiseMv =
    Number.isFinite(rawNoise) && rawNoise >= 0 ? rawNoise : DEFAULT_PRESSURE_CALIBRATION.baselineNoiseMv;
  const rawAlpha = Number(cal?.baseline_alpha ?? cal?.baselineAlpha);
  const baselineAlpha =
    Number.isFinite(rawAlpha) && rawAlpha >= 0 && rawAlpha <= 1
      ? rawAlpha
      : DEFAULT_PRESSURE_CALIBRATION.baselineAlpha;
  const rawBase = Number(cal?.baseline_mv ?? cal?.baselineMv);
  const initialBaselineMv = Number.isFinite(rawBase) ? rawBase : null;
  return { heatThresholdsMv, baselineNoiseMv, baselineAlpha, initialBaselineMv };
}

/**
 * Map a scalar pressure millivolt delta above baseline into discrete visual heat levels `0..5`.
 */
export function pressureHeatLevel({ mv, baselineMv, calibration } = {}) {
  if (Number.isFinite(mv) && Number.isFinite(baselineMv)) {
    const thresholds = resolvePressureCalibration(calibration).heatThresholdsMv;
    const delta = Math.abs(mv - baselineMv);
    for (let level = thresholds.length; level >= 1; level--) {
      if (delta >= thresholds[level - 1]) return level;
    }
  }
  return 0;
}

function collectLocalMeshVertices(mesh) {
  const posAttr = mesh?.geometry?.getAttribute?.("position") ?? mesh?.geometry?.attributes?.position;
  const count = Number(posAttr?.count ?? 0);
  if (!posAttr || count <= 0) return [];
  mesh.updateMatrix?.();
  const e = mesh.matrix?.elements;
  const hasMat = e && e.length === 16;
  const px = Number(mesh.position?.x ?? 0);
  const py = Number(mesh.position?.y ?? 0);
  const pz = Number(mesh.position?.z ?? 0);
  const out = new Float32Array(count * 3);
  for (let i = 0; i < count; i++) {
    const vx = typeof posAttr.getX === "function" ? posAttr.getX(i) : posAttr.array[i * 3];
    const vy = typeof posAttr.getY === "function" ? posAttr.getY(i) : posAttr.array[i * 3 + 1];
    const vz = typeof posAttr.getZ === "function" ? posAttr.getZ(i) : posAttr.array[i * 3 + 2];
    const o = i * 3;
    if (hasMat) {
      out[o] = e[0] * vx + e[4] * vy + e[8] * vz + e[12];
      out[o + 1] = e[1] * vx + e[5] * vy + e[9] * vz + e[13];
      out[o + 2] = e[2] * vx + e[6] * vy + e[10] * vz + e[14];
    } else {
      out[o] = vx + px;
      out[o + 1] = vy + py;
      out[o + 2] = vz + pz;
    }
  }
  return out;
}

/**
 * Compute exact outer-face mounting rectangle in `linkGroup` local space directly from mesh vertices.
 * Returns null if the target visual or geometry is missing (never guesses coordinates).
 */
export function computeMountedFaceFrame(linkGroup, mount) {
  const basis = TACTILE_FACE_BASES[mount?.mount_face];
  if (!linkGroup || !basis) return null;
  const children = Array.isArray(linkGroup.children) ? linkGroup.children : [];
  const meshChildren = children.filter(
    (c) => c && (c.isMesh === true || c.geometry !== undefined),
  );
  const visualName = typeof mount.mount_visual === "string" ? mount.mount_visual.trim() : "";
  const targets = visualName
    ? meshChildren.filter((m) => m.name === visualName)
    : meshChildren;
  if (targets.length === 0) return null;

  const { n, u, v } = basis;
  const chunks = targets.map(collectLocalMeshVertices).filter((a) => a.length > 0);
  if (chunks.length === 0) return null;

  let nMin = Infinity;
  let nMax = -Infinity;
  let uMinAll = Infinity;
  let uMaxAll = -Infinity;
  let vMinAll = Infinity;
  let vMaxAll = -Infinity;
  for (const pts of chunks) {
    for (let i = 0; i < pts.length; i += 3) {
      const x = pts[i];
      const y = pts[i + 1];
      const z = pts[i + 2];
      const pn = x * n[0] + y * n[1] + z * n[2];
      const pu = x * u[0] + y * u[1] + z * u[2];
      const pv = x * v[0] + y * v[1] + z * v[2];
      if (pn < nMin) nMin = pn;
      if (pn > nMax) nMax = pn;
      if (pu < uMinAll) uMinAll = pu;
      if (pu > uMaxAll) uMaxAll = pu;
      if (pv < vMinAll) vMinAll = pv;
      if (pv > vMaxAll) vMaxAll = pv;
    }
  }
  if (!Number.isFinite(nMax) || uMaxAll <= uMinAll || vMaxAll <= vMinAll) return null;

  const faceTol = Math.max(0.0005, (nMax - nMin) * 0.02);
  let faceVerts = 0;
  let uMinFace = Infinity;
  let uMaxFace = -Infinity;
  let vMinFace = Infinity;
  let vMaxFace = -Infinity;
  for (const pts of chunks) {
    for (let i = 0; i < pts.length; i += 3) {
      const x = pts[i];
      const y = pts[i + 1];
      const z = pts[i + 2];
      const pn = x * n[0] + y * n[1] + z * n[2];
      if (pn >= nMax - faceTol) {
        faceVerts += 1;
        const pu = x * u[0] + y * u[1] + z * u[2];
        const pv = x * v[0] + y * v[1] + z * v[2];
        if (pu < uMinFace) uMinFace = pu;
        if (pu > uMaxFace) uMaxFace = pu;
        if (pv < vMinFace) vMinFace = pv;
        if (pv > vMaxFace) vMaxFace = pv;
      }
    }
  }

  const useFace =
    faceVerts >= 3 && uMaxFace - uMinFace > 1e-4 && vMaxFace - vMinFace > 1e-4;
  const uMin = useFace ? uMinFace : uMinAll;
  const uMax = useFace ? uMaxFace : uMaxAll;
  const vMin = useFace ? vMinFace : vMinAll;
  const vMax = useFace ? vMaxFace : vMaxAll;

  const rawPad = Number(mount.padding_ratio);
  const padRatio = Number.isFinite(rawPad) ? Math.min(0.45, Math.max(0, rawPad)) : 0.12;
  const spanU = uMax - uMin;
  const spanV = vMax - vMin;
  const width = spanU * (1 - 2 * padRatio);
  const height = spanV * (1 - 2 * padRatio);
  if (width <= 1e-4 || height <= 1e-4) return null;

  const uCenter = 0.5 * (uMin + uMax);
  const vCenter = 0.5 * (vMin + vMax);
  const dist = nMax + SURFACE_OFFSET_M;
  const origin = [
    n[0] * dist + u[0] * uCenter + v[0] * vCenter,
    n[1] * dist + u[1] * uCenter + v[1] * vCenter,
    n[2] * dist + u[2] * uCenter + v[2] * vCenter,
  ];
  return { origin, width, height, spanU, spanV, basis };
}

function createPadMaterial(THREE, hex, opacity) {
  const matCtor = THREE.MeshBasicMaterial ?? THREE.MeshStandardMaterial;
  const color = typeof THREE.Color === "function" ? new THREE.Color(hex) : hex;
  const mat = new matCtor({
    color,
    opacity,
    transparent: true,
    depthWrite: false,
    polygonOffset: true,
    polygonOffsetFactor: -2,
    polygonOffsetUnits: -2,
  });
  if (THREE.FrontSide !== undefined) mat.side = THREE.FrontSide;
  mat._hex = hex;
  return mat;
}

function setMaterialAppearance(mat, hex, opacity) {
  if (!mat) return;
  if (mat._hex !== hex) {
    if (typeof mat.color?.setHex === "function") {
      mat.color.setHex(hex);
    } else {
      mat.color = hex;
    }
    mat._hex = hex;
  }
  if (mat.opacity !== opacity) {
    mat.opacity = opacity;
  }
}

function createQuadMesh(THREE, width, height, mat, name) {
  const geom =
    typeof THREE.PlaneGeometry === "function"
      ? new THREE.PlaneGeometry(width, height)
      : { type: "PlaneGeometry", width, height };
  const mesh = new THREE.Mesh(geom, mat);
  mesh.name = name;
  mesh.renderOrder = 2;
  return mesh;
}

/**
 * Mount all manifest-declared tactile overlays directly onto their target URDF links.
 */
export function buildTactileOverlays(THREE, tactileMounts, links) {
  const pads = [];
  if (!Array.isArray(tactileMounts) || tactileMounts.length === 0 || !(links instanceof Map)) {
    return {
      pads,
      applyObservation() {},
      formatActiveSummary() {
        return "";
      },
    };
  }

  for (const mount of tactileMounts) {
    if (!mount || typeof mount !== "object") continue;
    const linkGroup = links.get(mount.mount_link);
    const frame = computeMountedFaceFrame(linkGroup, mount);
    if (!frame) continue;

    const padGroup = new THREE.Group();
    padGroup.name = `tactile_${mount.id}`;
    padGroup.position.set(frame.origin[0], frame.origin[1], frame.origin[2]);
    if (
      typeof THREE.Matrix4 === "function" &&
      typeof THREE.Vector3 === "function" &&
      typeof padGroup.quaternion?.setFromRotationMatrix === "function"
    ) {
      const basisMat = new THREE.Matrix4().makeBasis(
        new THREE.Vector3(...frame.basis.u),
        new THREE.Vector3(...frame.basis.v),
        new THREE.Vector3(...frame.basis.n),
      );
      padGroup.quaternion.setFromRotationMatrix(basisMat);
    }

    const backingW = Math.min(frame.spanU * 0.96, frame.width * (1 + BACKING_PAD_RATIO * 2));
    const backingH = Math.min(frame.spanV * 0.96, frame.height * (1 + BACKING_PAD_RATIO * 2));
    const backingMat = createPadMaterial(THREE, COLOR_BACKING_IDLE, 0.78);
    const backingMesh = createQuadMesh(THREE, backingW, backingH, backingMat, `${mount.id}_backing`);
    padGroup.add(backingMesh);

    const label = (typeof mount.label === "string" && mount.label.trim()) || mount.id;
    const calibration = resolvePressureCalibration(mount.calibration);
    const padEntry = {
      id: mount.id,
      label,
      kind: mount.kind,
      mountLink: mount.mount_link,
      mountFace: mount.mount_face,
      bitOffset: Number.isInteger(mount.bit_offset) ? mount.bit_offset : 0,
      group: padGroup,
      frame,
      backingMat,
      cells: [],
      pressureMat: null,
      calibration,
      baselineMv: calibration.initialBaselineMv,
      activeElectrodes: [],
      heat: 0,
      lastMv: null,
      available: false,
    };

    if (mount.kind === "touch") {
      const layout = Array.isArray(mount.layout) ? mount.layout : [];
      const rows = layout.length;
      const cols = rows > 0 && Array.isArray(layout[0]) ? layout[0].length : 0;
      if (rows === 0 || cols === 0) continue;
      const colPitch = frame.width / cols;
      const rowPitch = frame.height / rows;
      const cellW = colPitch * CELL_FILL_RATIO;
      const cellH = rowPitch * CELL_FILL_RATIO;
      for (let r = 0; r < rows; r++) {
        const y = ((rows - 1) / 2 - r) * rowPitch;
        for (let c = 0; c < cols; c++) {
          const electrode = Number(layout[r][c]);
          const bit = padEntry.bitOffset + electrode;
          if (!Number.isInteger(electrode) || bit < 0 || bit >= 32) continue;
          const x = (c - (cols - 1) / 2) * colPitch;
          const mat = createPadMaterial(THREE, COLOR_OFFLINE, 0.55);
          const tile = createQuadMesh(THREE, cellW, cellH, mat, `${mount.id}_e${electrode}`);
          tile.position.set(x, y, TILE_LIFT_M);
          tile.renderOrder = 3;
          padGroup.add(tile);
          padEntry.cells.push({ electrode, bit, row: r, col: c, mesh: tile, mat });
        }
      }
    } else if (mount.kind === "pressure") {
      const mat = createPadMaterial(THREE, COLOR_OFFLINE, 0.55);
      const tile = createQuadMesh(
        THREE,
        frame.width * 0.9,
        frame.height * 0.9,
        mat,
        `${mount.id}_sensor`,
      );
      tile.position.set(0, 0, TILE_LIFT_M);
      tile.renderOrder = 3;
      padGroup.add(tile);
      padEntry.pressureMat = mat;
    } else {
      continue;
    }

    linkGroup.add(padGroup);
    pads.push(padEntry);
  }

  function applyObservation(obs) {
    const touch = obs?.touch;
    const pressure = obs?.pressure;
    const touchValid = touch?.valid === true;
    const activeMask = touchValid ? (Number(touch.active_mask) >>> 0) : 0;
    const pressureValid = pressure?.valid === true && Number.isFinite(pressure?.millivolts);

    for (const pad of pads) {
      if (pad.kind === "touch") {
        pad.available = touchValid;
        const activeList = [];
        for (const cell of pad.cells) {
          if (!touchValid) {
            setMaterialAppearance(cell.mat, COLOR_OFFLINE, 0.55);
          } else if (((activeMask >>> cell.bit) & 1) !== 0) {
            setMaterialAppearance(cell.mat, COLOR_TOUCH_ACTIVE, 0.98);
            activeList.push(cell.electrode);
          } else {
            setMaterialAppearance(cell.mat, COLOR_IDLE, 0.88);
          }
        }
        activeList.sort((a, b) => a - b);
        pad.activeElectrodes = activeList;
        setMaterialAppearance(
          pad.backingMat,
          activeList.length > 0 ? COLOR_BACKING_ACTIVE : COLOR_BACKING_IDLE,
          activeList.length > 0 ? 0.9 : 0.78,
        );
      } else if (pad.kind === "pressure") {
        pad.available = pressureValid;
        if (!pressureValid) {
          pad.heat = 0;
          pad.lastMv = null;
          setMaterialAppearance(pad.pressureMat, COLOR_OFFLINE, 0.55);
          setMaterialAppearance(pad.backingMat, COLOR_BACKING_IDLE, 0.78);
        } else {
          const mv = Number(pressure.millivolts);
          const cal = pad.calibration;
          if (pad.baselineMv === null) {
            pad.baselineMv = mv;
          } else if (Math.abs(mv - pad.baselineMv) < cal.baselineNoiseMv) {
            pad.baselineMv = pad.baselineMv * (1 - cal.baselineAlpha) + mv * cal.baselineAlpha;
          }
          const heat = pressureHeatLevel({ mv, baselineMv: pad.baselineMv, calibration: cal });
          pad.heat = heat;
          pad.lastMv = mv;
          setMaterialAppearance(
            pad.pressureMat,
            PRESSURE_HEAT_HEX[heat],
            heat > 0 ? 0.96 : 0.86,
          );
          setMaterialAppearance(
            pad.backingMat,
            heat > 0 ? COLOR_BACKING_ACTIVE : COLOR_BACKING_IDLE,
            heat > 0 ? 0.9 : 0.78,
          );
        }
      }
    }
  }

  function formatActiveSummary() {
    const parts = [];
    for (const pad of pads) {
      if (!pad.available) continue;
      if (pad.kind === "touch" && pad.activeElectrodes.length > 0) {
        parts.push(`${pad.label}: Ch ${pad.activeElectrodes.join(",")}`);
      } else if (pad.kind === "pressure" && pad.heat > 0 && Number.isFinite(pad.lastMv)) {
        parts.push(`${pad.label}: ${pad.lastMv.toFixed(0)} mV`);
      }
    }
    return parts.join(" · ");
  }

  return { pads, applyObservation, formatActiveSummary };
}
