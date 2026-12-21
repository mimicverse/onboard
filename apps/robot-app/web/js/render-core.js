/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

/**
 * Layer 1: Shared offline MIT Three.js 3D rendering foundation (`render-core.js`).
 * Self-contained offline rendering core (no network CDNs, no bundler required).
 */

export function normalizeQuat(q) {
  if (!Array.isArray(q) || q.length !== 4) return null;
  const norm = Math.hypot(q[0], q[1], q[2], q[3]);
  if (!Number.isFinite(norm) || norm <= 1e-6) return null;
  return [q[0] / norm, q[1] / norm, q[2] / norm, q[3] / norm];
}

/**
 * Compute Z-up spherical orbit camera eye, basis vectors, lookat, and vertical FOV.
 */
export function buildSphericalCameraPose(camera) {
  const lookat = Array.isArray(camera?.lookat) ? camera.lookat : [0, 0, 0.45];
  const distance = Math.max(0.15, Number.isFinite(camera?.distance) ? camera.distance : 2.1);
  const az = ((Number.isFinite(camera?.azimuth) ? camera.azimuth : 135) * Math.PI) / 180;
  const el = ((Number.isFinite(camera?.elevation) ? camera.elevation : -20) * Math.PI) / 180;
  const fovyDeg = Math.min(120, Math.max(10, Number.isFinite(camera?.fovy) ? camera.fovy : 45));

  const cosEl = Math.cos(el);
  const sinEl = Math.sin(el);
  const cosAz = Math.cos(az);
  const sinAz = Math.sin(az);

  // Z-up spherical forward vector: (cos(el)*cos(az), cos(el)*sin(az), sin(el))
  const fwd = [cosEl * cosAz, cosEl * sinAz, sinEl];
  const eye = [
    lookat[0] - fwd[0] * distance,
    lookat[1] - fwd[1] * distance,
    lookat[2] - fwd[2] * distance,
  ];
  const rightRaw = [sinAz, -cosAz, 0];
  const rLen = Math.hypot(rightRaw[0], rightRaw[1], rightRaw[2]) || 1;
  const right = [rightRaw[0] / rLen, rightRaw[1] / rLen, rightRaw[2] / rLen];
  const up = [
    right[1] * fwd[2] - right[2] * fwd[1],
    right[2] * fwd[0] - right[0] * fwd[2],
    right[0] * fwd[1] - right[1] * fwd[0],
  ];

  return { eye, lookat: lookat.slice(0, 3), forward: fwd, right, up, fovy: fovyDeg };
}

export const ORBIT_CAMERA_POLICY = Object.freeze({
  defaultLookat: Object.freeze([0, 0, 0.45]),
  defaultDistanceM: 2.2,
  defaultAzimuthDeg: 135,
  defaultElevationDeg: -18,
  defaultFovyDeg: 45,
  minDistanceM: 0.45,
  maxDistanceM: 18.0,
  minElevationDeg: -85,
  maxElevationDeg: 85,
  minFollowHeightM: 0.15,
  nearClipM: 0.05,
  farClipM: 100.0,
});

/**
 * Derive scale-adaptive camera framing, zoom bounds, and clip planes directly from scene/robot
 * geometry (`extent`, `floorSpan`, `robotRadius`) instead of fixed robot-scale limits.
 */
export function deriveCameraPolicyFromScene({
  extent = null,
  floorSpan = null,
  robotRadius = null,
} = {}) {
  const hasRadius = Number.isFinite(robotRadius) && robotRadius > 0;
  const hasExtent = Number.isFinite(extent) && extent > 0;
  const hasFloor = Number.isFinite(floorSpan) && floorSpan > 0;
  const refRadius = hasRadius
    ? robotRadius
    : hasExtent
      ? extent * 0.4
      : hasFloor
        ? floorSpan * 0.08
        : 0.5;
  const refSpan = hasFloor
    ? floorSpan
    : hasExtent
      ? extent * 4.0
      : Math.max(4.0, refRadius * 24.0);
  const distance = hasRadius
    ? Math.max(refRadius * 2.4, 0.2)
    : hasExtent
      ? Math.max(extent * 0.95, 0.2)
      : ORBIT_CAMERA_POLICY.defaultDistanceM;
  const minDistance = Math.max(0.05, Math.min(distance * 0.4, refRadius * 0.6));
  const maxDistance = Math.max(distance * 4.0, refSpan * 2.0);
  const near = Math.max(0.002, Math.min(0.05, minDistance * 0.05));
  const far = Math.max(maxDistance * 6.0, refSpan * 8.0);
  const minFollowHeight = Math.max(0.02, refRadius * 0.35);
  return { distance, minDistance, maxDistance, near, far, minFollowHeight };
}

/**
 * Shared spherical orbit camera state for both Real RobotView and Sim WorldView.
 */
export class OrbitCameraState {
  constructor(defaults = {}) {
    this.defaults = {
      lookat: defaults.lookat ? defaults.lookat.slice(0, 3) : ORBIT_CAMERA_POLICY.defaultLookat.slice(),
      distance: defaults.distance ?? ORBIT_CAMERA_POLICY.defaultDistanceM,
      azimuth: defaults.azimuth ?? ORBIT_CAMERA_POLICY.defaultAzimuthDeg,
      elevation: defaults.elevation ?? ORBIT_CAMERA_POLICY.defaultElevationDeg,
      fovy: defaults.fovy ?? ORBIT_CAMERA_POLICY.defaultFovyDeg,
    };
    this.minDistance =
      Number.isFinite(defaults.minDistance) && defaults.minDistance > 0
        ? defaults.minDistance
        : ORBIT_CAMERA_POLICY.minDistanceM;
    this.maxDistance =
      Number.isFinite(defaults.maxDistance) && defaults.maxDistance > this.minDistance
        ? defaults.maxDistance
        : ORBIT_CAMERA_POLICY.maxDistanceM;
    this.minFollowHeight = Number.isFinite(defaults.minFollowHeight)
      ? defaults.minFollowHeight
      : ORBIT_CAMERA_POLICY.minFollowHeightM;
    this.follow = defaults.follow !== false;
    this.autoRotate = false;
    this.reset();
  }

  reset() {
    this.lookat = this.defaults.lookat.slice();
    this.distance = this.defaults.distance;
    this.azimuth = this.defaults.azimuth;
    this.elevation = this.defaults.elevation;
    this.fovy = this.defaults.fovy;
  }

  orbit(deltaAzDeg, deltaElDeg) {
    this.azimuth = (this.azimuth + deltaAzDeg) % 360;
    this.elevation = Math.max(
      ORBIT_CAMERA_POLICY.minElevationDeg,
      Math.min(ORBIT_CAMERA_POLICY.maxElevationDeg, this.elevation + deltaElDeg),
    );
  }

  zoom(factor) {
    this.distance = Math.max(this.minDistance, Math.min(this.maxDistance, this.distance * factor));
  }

  setFollowTarget(pos) {
    if (!this.follow || !Array.isArray(pos) || pos.length < 3) return;
    if (pos.every(Number.isFinite)) {
      this.lookat[0] = pos[0];
      this.lookat[1] = pos[1];
      this.lookat[2] = Math.max(this.minFollowHeight, pos[2]);
    }
  }

  toCameraParams() {
    return {
      type: 0,
      lookat: this.lookat.slice(),
      distance: this.distance,
      azimuth: this.azimuth,
      elevation: this.elevation,
      fovy: this.fovy,
    };
  }
}

let cachedThreePromise = null;
export function loadThree() {
  if (!cachedThreePromise) {
    cachedThreePromise = import("../vendor/three/three.module.min.js");
  }
  return cachedThreePromise;
}

export const FLOOR_GRID_POLICY = Object.freeze({
  cellSizeM: 0.1,
  targetMaxDivisions: 120,
  zOffsetM: 0.0005,
  defaultStudioSpanM: 12,
  fogStartRatio: 0.375,
  fogEndRatio: 0.96,
  axisLengthRatio: 0.045,
  axisWidthRatio: 0.015,
  centerColorHex: 0x4b5563,
  gridColorHex: 0x262d3d,
});

/**
 * Pick the smallest clean 1-2-5 metric grid step so large arenas stay uncluttered and small
 * tabletop arenas get fine cm-level divisions (`12 m` -> `0.10 m`, `50 m` -> `0.50 m`).
 */
export function resolveAdaptiveGridCellSizeM(
  maxSpanM,
  targetMaxDivisions = FLOOR_GRID_POLICY.targetMaxDivisions,
) {
  const span = Number.isFinite(maxSpanM) && maxSpanM > 0 ? maxSpanM : FLOOR_GRID_POLICY.defaultStudioSpanM;
  const cap = Number.isFinite(targetMaxDivisions) && targetMaxDivisions >= 4 ? targetMaxDivisions : 120;
  const rawStep = span / cap;
  const exp = Math.floor(Math.log10(rawStep));
  const base = 10 ** exp;
  const frac = rawStep / base;
  if (frac <= 1 + 1e-9) return base;
  if (frac <= 2 + 1e-9) return 2 * base;
  if (frac <= 5 + 1e-9) return 5 * base;
  return 10 * base;
}

function hexToLinearRgb(hex) {
  return [
    ((hex >> 16) & 0xff) / 255,
    ((hex >> 8) & 0xff) / 255,
    (hex & 0xff) / 255,
  ];
}

/**
 * Build exact XY-plane metric grid line geometry spanning `[-width/2, +width/2] x [-depth/2, +depth/2]`
 * so outer grid edges coincide identically with any square or rectangular floor plane.
 */
export function buildMetricFloorGridGeometry(
  width,
  depth,
  cellSizeM = null,
  palette = null,
) {
  const safeW = Number.isFinite(width) && width > 0 ? width : FLOOR_GRID_POLICY.defaultStudioSpanM;
  const safeD = Number.isFinite(depth) && depth > 0 ? depth : safeW;
  const step =
    Number.isFinite(cellSizeM) && cellSizeM > 0
      ? cellSizeM
      : resolveAdaptiveGridCellSizeM(Math.max(safeW, safeD));
  const divisionsX = Math.max(1, Math.round(safeW / step));
  const divisionsY = Math.max(1, Math.round(safeD / step));
  const dx = safeW / divisionsX;
  const dy = safeD / divisionsY;
  const halfW = safeW * 0.5;
  const halfD = safeD * 0.5;
  const totalLines = divisionsX + 1 + (divisionsY + 1);
  const positions = new Float32Array(totalLines * 2 * 3);
  const colors = new Float32Array(totalLines * 2 * 3);
  const centerRgb = palette?.centerRgb ?? hexToLinearRgb(FLOOR_GRID_POLICY.centerColorHex);
  const gridRgb = palette?.gridRgb ?? hexToLinearRgb(FLOOR_GRID_POLICY.gridColorHex);

  let p = 0;
  let c = 0;
  const pushSegment = (x0, y0, x1, y1, isCenter) => {
    const rgb = isCenter ? centerRgb : gridRgb;
    positions[p++] = x0;
    positions[p++] = y0;
    positions[p++] = 0;
    positions[p++] = x1;
    positions[p++] = y1;
    positions[p++] = 0;
    colors[c++] = rgb[0];
    colors[c++] = rgb[1];
    colors[c++] = rgb[2];
    colors[c++] = rgb[0];
    colors[c++] = rgb[1];
    colors[c++] = rgb[2];
  };

  for (let i = 0; i <= divisionsX; i++) {
    const x = -halfW + i * dx;
    pushSegment(x, -halfD, x, halfD, Math.abs(x) <= dx * 0.25);
  }
  for (let j = 0; j <= divisionsY; j++) {
    const y = -halfD + j * dy;
    pushSegment(-halfW, y, halfW, y, Math.abs(y) <= dy * 0.25);
  }
  return { positions, colors, width: safeW, depth: safeD, divisionsX, divisionsY };
}

export function createMetricFloorGrid(THREE, spec = {}) {
  let palette = null;
  if (typeof THREE.Color === "function") {
    const c1 = new THREE.Color(FLOOR_GRID_POLICY.centerColorHex);
    const c2 = new THREE.Color(FLOOR_GRID_POLICY.gridColorHex);
    palette = { centerRgb: [c1.r, c1.g, c1.b], gridRgb: [c2.r, c2.g, c2.b] };
  }
  const built = buildMetricFloorGridGeometry(spec.width, spec.depth, spec.cellSizeM, palette);
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute("position", new THREE.BufferAttribute(built.positions, 3));
  geometry.setAttribute("color", new THREE.BufferAttribute(built.colors, 3));
  const material = new THREE.LineBasicMaterial({ vertexColors: true });
  const grid = new THREE.LineSegments(geometry, material);
  grid.name = "metric_floor_grid";
  const cx = Number.isFinite(spec.centerX) ? spec.centerX : 0;
  const cy = Number.isFinite(spec.centerY) ? spec.centerY : 0;
  const cz = (Number.isFinite(spec.z) ? spec.z : 0) + FLOOR_GRID_POLICY.zOffsetM;
  grid.position.set(cx, cy, cz);
  grid.userData.gridBounds = {
    width: built.width,
    depth: built.depth,
    centerX: cx,
    centerY: cy,
    z: cz,
  };
  return grid;
}

function buildStudioFloor(THREE, floorSpan) {
  const group = new THREE.Group();
  group.name = "studio_floor";

  // Studio floor checker texture: 2x2 checker + edge border at 1 m repeat
  const size = 256;
  const half = size / 2;
  const data = new Uint8Array(size * size * 4);
  const c1 = [Math.round(0.27 * 255), Math.round(0.29 * 255), Math.round(0.35 * 255)];
  const c2 = [Math.round(0.34 * 255), Math.round(0.37 * 255), Math.round(0.44 * 255)];
  const edge = [Math.round(0.50 * 255), Math.round(0.54 * 255), Math.round(0.63 * 255)];
  for (let y = 0; y < size; y++) {
    for (let x = 0; x < size; x++) {
      const isEdge = x < 2 || y < 2 || x === half || y === half;
      const col = isEdge ? edge : (x < half) === (y < half) ? c1 : c2;
      const idx = (y * size + x) * 4;
      data[idx] = col[0];
      data[idx + 1] = col[1];
      data[idx + 2] = col[2];
      data[idx + 3] = 255;
    }
  }
  const tex = new THREE.DataTexture(data, size, size, THREE.RGBAFormat);
  tex.wrapS = THREE.RepeatWrapping;
  tex.wrapT = THREE.RepeatWrapping;
  // Scale 2x2 checker texture proportionally to `floorSpan` (1 m tile repeat regardless of arena size).
  const tileRepeats = Math.max(1, floorSpan * 0.5);
  tex.repeat.set(tileRepeats, tileRepeats);
  tex.needsUpdate = true;

  const floor = new THREE.Mesh(
    new THREE.PlaneGeometry(floorSpan, floorSpan),
    new THREE.MeshStandardMaterial({
      color: 0xffffff,
      map: tex,
      roughness: 0.85,
      metalness: 0.0,
    }),
  );
  floor.position.z = -0.0005;
  group.add(floor);

  // Scale subtle +X (coral) & +Y (teal) origin axes proportionally to floor span
  const axisLen = Math.max(0.12, floorSpan * FLOOR_GRID_POLICY.axisLengthRatio);
  const axisWidth = Math.max(0.003, axisLen * FLOOR_GRID_POLICY.axisWidthRatio);
  const axisHeight = Math.max(0.0008, axisWidth * 0.15);
  const axisX = new THREE.Mesh(
    new THREE.BoxGeometry(axisLen, axisWidth, axisHeight),
    new THREE.MeshStandardMaterial({
      color: new THREE.Color(0.82, 0.38, 0.42),
      roughness: 0.6,
      metalness: 0.0,
    }),
  );
  axisX.position.set(axisLen * 0.5, 0, axisHeight * 0.5);
  const axisY = new THREE.Mesh(
    new THREE.BoxGeometry(axisWidth, axisLen, axisHeight),
    new THREE.MeshStandardMaterial({
      color: new THREE.Color(0.32, 0.72, 0.64),
      roughness: 0.6,
      metalness: 0.0,
    }),
  );
  axisY.position.set(0, axisLen * 0.5, axisHeight * 0.5);
  group.add(axisX, axisY);
  return group;
}

/**
 * Create a self-contained offline Three.js rendering host bound to `canvas`.
 * Handles Z-up coordinates, lighting, metric 0.10m grid, DPR resize, orbit controls,
 * and a single zero-flicker RAF loop.
 */
export async function createRenderCore(canvas, options = {}) {
  const THREE = await loadThree();
  const cameraState = new OrbitCameraState(options.camera);
  const useStudioFloor = Boolean(options.studioFloor);

  const renderer = new THREE.WebGLRenderer({
    canvas,
    antialias: true,
    alpha: false,
    powerPreference: "high-performance",
  });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
  const bgColor = options.clearColor ?? 0x161922;
  renderer.setClearColor(bgColor, 1);

  const scene = new THREE.Scene();
  let studioFloorSpan =
    Number.isFinite(options.studioFloorSpanM) && options.studioFloorSpanM > 0
      ? options.studioFloorSpanM
      : FLOOR_GRID_POLICY.defaultStudioSpanM;
  if (useStudioFloor && typeof THREE.Fog === "function") {
    scene.fog = new THREE.Fog(
      bgColor,
      studioFloorSpan * FLOOR_GRID_POLICY.fogStartRatio,
      studioFloorSpan * FLOOR_GRID_POLICY.fogEndRatio,
    );
  }
  const nearClip =
    Number.isFinite(options.camera?.near) && options.camera.near > 0
      ? options.camera.near
      : ORBIT_CAMERA_POLICY.nearClipM;
  const farClip =
    Number.isFinite(options.camera?.far) && options.camera.far > nearClip
      ? options.camera.far
      : ORBIT_CAMERA_POLICY.farClipM;
  const camera = new THREE.PerspectiveCamera(cameraState.fovy, 16 / 10, nearClip, farClip);
  camera.up.set(0, 0, 1);

  // Neutral studio linear lighting (no double-gamma darkening)
  const ambient = new THREE.AmbientLight(0xffffff, 0.45);
  scene.add(ambient);

  const keyLight = new THREE.DirectionalLight(0xffffff, 0.85);
  keyLight.position.set(2.5, -2.2, 4.5);
  scene.add(keyLight);

  const fillLight = new THREE.DirectionalLight(0xd8e4ff, 0.35);
  fillLight.position.set(-2.5, 2.5, 2.0);
  scene.add(fillLight);

  const headlight = new THREE.DirectionalLight(0xffffff, 0.4);
  scene.add(headlight);

  let studioFloorGroup = null;
  if (useStudioFloor) {
    studioFloorGroup = buildStudioFloor(THREE, studioFloorSpan);
    scene.add(studioFloorGroup);
  }

  // Metric floor grid sized identically to the active floor plane (zero hardcoded mismatch)
  const initialGridSpec = options.floorGrid ?? {
    width: studioFloorSpan,
    depth: studioFloorSpan,
    centerX: 0,
    centerY: 0,
    z: 0,
  };
  let grid = createMetricFloorGrid(THREE, initialGridSpec);
  scene.add(grid);

  function setFloorGrid(spec) {
    if (!spec || typeof spec !== "object") return grid;
    scene.remove(grid);
    grid.geometry?.dispose?.();
    grid.material?.dispose?.();
    grid = createMetricFloorGrid(THREE, spec);
    scene.add(grid);
    return grid;
  }

function disposeGroupResources(group) {
  if (!group) return;
  const disposeObj = (obj) => {
    obj?.geometry?.dispose?.();
    const mats = Array.isArray(obj?.material) ? obj.material : obj?.material ? [obj.material] : [];
    for (const mat of mats) {
      mat?.map?.dispose?.();
      mat?.dispose?.();
    }
  };
  if (typeof group.traverse === "function") {
    group.traverse(disposeObj);
  } else if (Array.isArray(group.children)) {
    for (const child of group.children) disposeObj(child);
  }
}

  function setStudioFloorSpan(spanM) {
    if (!Number.isFinite(spanM) || spanM <= 0) return;
    studioFloorSpan = spanM;
    if (useStudioFloor) {
      if (studioFloorGroup) {
        scene.remove(studioFloorGroup);
        disposeGroupResources(studioFloorGroup);
      }
      studioFloorGroup = buildStudioFloor(THREE, studioFloorSpan);
      scene.add(studioFloorGroup);
      if (typeof THREE.Fog === "function") {
        scene.fog = new THREE.Fog(
          bgColor,
          studioFloorSpan * FLOOR_GRID_POLICY.fogStartRatio,
          studioFloorSpan * FLOOR_GRID_POLICY.fogEndRatio,
        );
      }
    }
    setFloorGrid({ width: studioFloorSpan, depth: studioFloorSpan, centerX: 0, centerY: 0, z: 0 });
  }

  const contentRoot = new THREE.Group();
  scene.add(contentRoot);

  let dims = { width: 0, height: 0, aspect: 16 / 10 };
  let sizeDirty = true;
  function syncSize() {
    sizeDirty = false;
    const rect = canvas.getBoundingClientRect();
    const w = Math.max(1, Math.round(rect.width || canvas.width || 900));
    const h = Math.max(1, Math.round(rect.height || canvas.height || 560));
    if (w !== dims.width || h !== dims.height) {
      renderer.setSize(w, h, false);
      camera.aspect = w / h;
      camera.updateProjectionMatrix();
      dims = { width: w, height: h, aspect: w / h };
    }
    return dims;
  }

  dims = syncSize();
  let resizeObserver;
  if (typeof ResizeObserver === "function") {
    resizeObserver = new ResizeObserver(() => {
      sizeDirty = true;
    });
    resizeObserver.observe(canvas);
  }

  function syncCamera() {
    const cam = buildSphericalCameraPose(cameraState.toCameraParams());
    camera.fov = cam.fovy;
    camera.position.set(cam.eye[0], cam.eye[1], cam.eye[2]);
    camera.up.set(cam.up[0], cam.up[1], cam.up[2]);
    camera.lookAt(cam.lookat[0], cam.lookat[1], cam.lookat[2]);
    camera.updateProjectionMatrix();
    headlight.position.set(cam.eye[0], cam.eye[1], cam.eye[2]);
  }

  // Orbit pointer + wheel + keyboard controls (yields cleanly when interactive drag is active)
  let orbitPointerId = null;
  let lastX = 0;
  let lastY = 0;
  const shouldBypassOrbit = () => Boolean(options.isOrbitSuspended?.());

  const onPointerDown = (e) => {
    if (shouldBypassOrbit() || e.button !== 0) return;
    orbitPointerId = e.pointerId;
    lastX = e.clientX;
    lastY = e.clientY;
    canvas.setPointerCapture?.(e.pointerId);
  };
  const onPointerMove = (e) => {
    if (orbitPointerId !== e.pointerId) return;
    const dx = e.clientX - lastX;
    const dy = e.clientY - lastY;
    lastX = e.clientX;
    lastY = e.clientY;
    cameraState.orbit(-dx * 0.45, -dy * 0.35);
  };
  const onPointerUp = (e) => {
    if (orbitPointerId !== e.pointerId) return;
    orbitPointerId = null;
    canvas.releasePointerCapture?.(e.pointerId);
  };
  const onWheel = (e) => {
    e.preventDefault();
    cameraState.zoom(e.deltaY > 0 ? 1.09 : 0.92);
  };
  const onKeyDown = (e) => {
    if (e.key === "ArrowLeft") {
      e.preventDefault();
      cameraState.orbit(-8, 0);
    } else if (e.key === "ArrowRight") {
      e.preventDefault();
      cameraState.orbit(8, 0);
    } else if (e.key === "ArrowUp") {
      e.preventDefault();
      cameraState.orbit(0, 6);
    } else if (e.key === "ArrowDown") {
      e.preventDefault();
      cameraState.orbit(0, -6);
    } else if (e.key === "+" || e.key === "=") {
      e.preventDefault();
      cameraState.zoom(0.88);
    } else if (e.key === "-") {
      e.preventDefault();
      cameraState.zoom(1.12);
    }
  };

  canvas.addEventListener("pointerdown", onPointerDown);
  canvas.addEventListener("pointermove", onPointerMove);
  canvas.addEventListener("pointerup", onPointerUp);
  canvas.addEventListener("pointercancel", onPointerUp);
  canvas.addEventListener("wheel", onWheel, { passive: false });
  canvas.addEventListener("keydown", onKeyDown);

  let disposed = false;
  let rafId = 0;
  let lastFrameMs = performance.now();
  const frameListeners = new Set();

  function tick(nowMs) {
    if (disposed) return;
    const dtMs = Math.min(100, Math.max(1, nowMs - lastFrameMs));
    lastFrameMs = nowMs;
    if (cameraState.autoRotate) {
      cameraState.orbit(dtMs * 0.025, 0);
    }
    for (const fn of frameListeners) {
      fn(dtMs, nowMs);
    }
    if (sizeDirty) syncSize();
    syncCamera();
    renderer.render(scene, camera);
    rafId = requestAnimationFrame(tick);
  }
  rafId = requestAnimationFrame(tick);

  return {
    THREE,
    renderer,
    scene,
    camera,
    contentRoot,
    get grid() {
      return grid;
    },
    setFloorGrid,
    setStudioFloorSpan,
    cameraState,
    getDims: () => dims,
    syncSize,
    onFrame(fn) {
      frameListeners.add(fn);
      return () => frameListeners.delete(fn);
    },
    dispose() {
      disposed = true;
      cancelAnimationFrame(rafId);
      resizeObserver?.disconnect();
      canvas.removeEventListener("pointerdown", onPointerDown);
      canvas.removeEventListener("pointermove", onPointerMove);
      canvas.removeEventListener("pointerup", onPointerUp);
      canvas.removeEventListener("pointercancel", onPointerUp);
      canvas.removeEventListener("wheel", onWheel);
      canvas.removeEventListener("keydown", onKeyDown);
      disposeGroupResources(studioFloorGroup);
      grid?.geometry?.dispose?.();
      grid?.material?.dispose?.();
      renderer.dispose();
    },
  };
}
