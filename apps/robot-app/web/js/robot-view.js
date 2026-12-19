/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

/**
 * Layer 2: Shared 3D robot posture view (`robot-view.js`).
 * Renders the authoritative installed CAD description (`/api/media/robot/manifest` -> URDF + STL)
 * directly on Layer 1 `RenderCore` (zero hardcoded robot geometry, zero schematic cartoon fallbacks)
 * and consumes live SSE joint/gimbal/IMU observations via `onStateSnapshot`.
 */

import { consoleFetch } from "./api.js";
import { isBodyJointValid, resolveGimbalAxisAngleRad, resolveGimbalHalSlot } from "./control-model.js";
import { element, formatMeasurement, resolveFreshnessState, setText } from "./dom.js";
import { createRenderCore, deriveCameraPolicyFromScene, normalizeQuat } from "./render-core.js";
import { onStateSnapshot } from "./stream.js";
import { createJointHighlighter, readActiveInspectorTab, syncJointAlertBadge } from "./joint-highlight.js";
import { buildTactileOverlays } from "./tactile-view.js";

const DEFAULT_RGBA = Object.freeze([0.72, 0.75, 0.79, 1.0]);
const EPSILON = 1e-8;

/**
 * Determine whether a joint name belongs to the head gimbal using explicit `axis_joints`.
 */
export function isGimbalAxisJoint(jointName, gimbalAxisJoints) {
  if (typeof jointName !== "string" || !jointName) return false;
  if (gimbalAxisJoints instanceof Set) return gimbalAxisJoints.has(jointName);
  if (Array.isArray(gimbalAxisJoints)) return gimbalAxisJoints.includes(jointName);
  return false;
}

/**
 * Deduplicate body joints + unique gimbal `axis_joints` into a canonical ordered list.
 */
export function dedupAxisJoints(bodyJoints = [], gimbalAxisJoints = []) {
  const seen = new Set();
  const body = [];
  const gimbal = [];
  const gimbalSet = new Set(
    (Array.isArray(gimbalAxisJoints) ? gimbalAxisJoints : []).filter(
      (n) => typeof n === "string" && n.trim(),
    ),
  );
  for (const item of Array.isArray(bodyJoints) ? bodyJoints : []) {
    const name = typeof item === "string" ? item : item?.name;
    if (!name || seen.has(name)) continue;
    seen.add(name);
    if (gimbalSet.has(name)) {
      gimbal.push(name);
    } else {
      body.push(name);
    }
  }
  for (const name of gimbalSet) {
    if (!seen.has(name)) {
      seen.add(name);
      gimbal.push(name);
    }
  }
  return {
    bodyJoints: body,
    gimbalJoints: gimbal,
    allAxes: [...body, ...gimbal],
  };
}

/**
 * Strictly parse a binary STL buffer (`80B header + u32 triCount + 50B/triangle`)
 * into flat `positions` and `normals` Float32Arrays.
 */
export function parseBinaryStl(buffer) {
  const bytes = buffer instanceof Uint8Array ? buffer : new Uint8Array(buffer);
  if (bytes.byteLength < 84) {
    throw new Error("Binary STL buffer too short");
  }
  const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  const triCount = view.getUint32(80, true);
  const expectedBytes = 84 + triCount * 50;
  if (bytes.byteLength !== expectedBytes) {
    throw new Error(
      `Invalid binary STL length: expected ${expectedBytes} bytes for ${triCount} triangles, got ${bytes.byteLength}`,
    );
  }
  const positions = new Float32Array(triCount * 9);
  const normals = new Float32Array(triCount * 9);
  for (let t = 0; t < triCount; t++) {
    const base = 84 + t * 50;
    let nx = view.getFloat32(base, true);
    let ny = view.getFloat32(base + 4, true);
    let nz = view.getFloat32(base + 8, true);
    const ax = view.getFloat32(base + 12, true);
    const ay = view.getFloat32(base + 16, true);
    const az = view.getFloat32(base + 20, true);
    const bx = view.getFloat32(base + 24, true);
    const by = view.getFloat32(base + 28, true);
    const bz = view.getFloat32(base + 32, true);
    const cx = view.getFloat32(base + 36, true);
    const cy = view.getFloat32(base + 40, true);
    const cz = view.getFloat32(base + 44, true);

    let nLen = Math.hypot(nx, ny, nz);
    if (!Number.isFinite(nLen) || nLen < 1e-6) {
      const e1x = bx - ax;
      const e1y = by - ay;
      const e1z = bz - az;
      const e2x = cx - ax;
      const e2y = cy - ay;
      const e2z = cz - az;
      nx = e1y * e2z - e1z * e2y;
      ny = e1z * e2x - e1x * e2z;
      nz = e1x * e2y - e1y * e2x;
      nLen = Math.hypot(nx, ny, nz) || 1;
    }
    nx /= nLen;
    ny /= nLen;
    nz /= nLen;

    const out = t * 9;
    positions.set([ax, ay, az, bx, by, bz, cx, cy, cz], out);
    normals.set([nx, ny, nz, nx, ny, nz, nx, ny, nz], out);
  }
  return { positions, normals, triangleCount: triCount, vertexCount: triCount * 3 };
}

function parseXmlDocument(xmlText) {
  if (typeof DOMParser !== "function") {
    throw new Error("XML DOMParser unavailable in this environment");
  }
  const doc = new DOMParser().parseFromString(String(xmlText || ""), "application/xml");
  if (doc?.querySelector?.("parsererror")) {
    throw new Error("Malformed URDF XML document");
  }
  return doc;
}

function directChildren(node, tagName) {
  if (!node?.children) return [];
  return [...node.children].filter((item) => item.localName === tagName);
}

function parseVecAttr(node, attrName, fallback) {
  const raw = node?.getAttribute(attrName);
  if (raw == null) return fallback.slice();
  const trimmed = raw.trim();
  const vals = trimmed.split(/\s+/).map(Number);
  if (!trimmed || vals.length !== fallback.length || !vals.every(Number.isFinite)) {
    throw new Error(`Invalid URDF ${attrName} attribute: ${raw}`);
  }
  return vals;
}

function parseOrigin(node) {
  const el = directChildren(node, "origin")[0];
  return {
    xyz: parseVecAttr(el, "xyz", [0, 0, 0]),
    rpy: parseVecAttr(el, "rpy", [0, 0, 0]),
  };
}

/**
 * Parse and strictly validate a URDF XML document against the paired manifest asset allowlist.
 */
export function parseUrdfDocument(xmlText, allowedMeshes, urdfBaseUrl = "http://robot.local/urdf/robot.urdf") {
  const doc = parseXmlDocument(xmlText);
  const robot = doc?.documentElement;
  if (!robot || robot.localName !== "robot") {
    throw new Error("Invalid URDF root element");
  }
  const allowSet =
    allowedMeshes instanceof Set
      ? allowedMeshes
      : new Set(Array.isArray(allowedMeshes) ? allowedMeshes : []);
  const materials = new Map();
  for (const mat of directChildren(robot, "material")) {
    const name = mat.getAttribute("name");
    const colorEl = directChildren(mat, "color")[0];
    if (name && colorEl) {
      materials.set(name, parseVecAttr(colorEl, "rgba", DEFAULT_RGBA));
    }
  }

  const links = new Map();
  for (const linkEl of directChildren(robot, "link")) {
    const name = linkEl.getAttribute("name");
    if (!name || links.has(name)) {
      throw new Error(`Duplicate or unnamed URDF link: ${name}`);
    }
    const visuals = [];
    for (const visEl of directChildren(linkEl, "visual")) {
      const geomEl = directChildren(visEl, "geometry")[0];
      const shapeEl = geomEl?.children?.[0];
      if (!shapeEl) continue;
      const matEl = directChildren(visEl, "material")[0];
      const colorEl = matEl ? directChildren(matEl, "color")[0] : null;
      const rgba = colorEl
        ? parseVecAttr(colorEl, "rgba", DEFAULT_RGBA)
        : (materials.get(matEl?.getAttribute("name")) ?? DEFAULT_RGBA).slice();
      const origin = parseOrigin(visEl);
      const visName = visEl.getAttribute("name") || "";

      if (shapeEl.localName === "mesh") {
        const filename = shapeEl.getAttribute("filename");
        if (!filename) throw new Error(`URDF visual mesh missing filename on link ${name}`);
        const resolved = new URL(filename, urdfBaseUrl);
        if (resolved.search || resolved.hash || !allowSet.has(resolved.href)) {
          throw new Error(`URDF mesh outside paired asset manifest: ${filename}`);
        }
        const scale = parseVecAttr(shapeEl, "scale", [1, 1, 1]);
        if (!scale.every((s) => s > 0)) throw new Error(`Invalid URDF mesh scale on ${name}`);
        visuals.push({ name: visName, kind: "mesh", source: resolved.href, scale, origin, rgba });
      } else if (shapeEl.localName === "cylinder") {
        const radius = Number(shapeEl.getAttribute("radius"));
        const length = Number(shapeEl.getAttribute("length"));
        if (!Number.isFinite(radius) || radius <= 0 || !Number.isFinite(length) || length <= 0) {
          throw new Error(`Invalid URDF cylinder dimensions on ${name}`);
        }
        visuals.push({ name: visName, kind: "cylinder", radius, length, origin, rgba });
      } else if (shapeEl.localName === "box") {
        const size = parseVecAttr(shapeEl, "size", [0, 0, 0]);
        if (!size.every((s) => s > 0)) throw new Error(`Invalid URDF box dimensions on ${name}`);
        visuals.push({ name: visName, kind: "box", size, origin, rgba });
      } else if (shapeEl.localName === "sphere") {
        const radius = Number(shapeEl.getAttribute("radius"));
        if (!Number.isFinite(radius) || radius <= 0) {
          throw new Error(`Invalid URDF sphere radius on ${name}`);
        }
        visuals.push({ name: visName, kind: "sphere", radius, origin, rgba });
      }
    }
    links.set(name, { name, visuals, children: [] });
  }

  const childLinks = new Set();
  const joints = new Map();
  for (const jEl of directChildren(robot, "joint")) {
    const name = jEl.getAttribute("name");
    const type = jEl.getAttribute("type");
    const parentName = directChildren(jEl, "parent")[0]?.getAttribute("link");
    const childName = directChildren(jEl, "child")[0]?.getAttribute("link");
    const parent = links.get(parentName);
    const child = links.get(childName);
    if (!name || joints.has(name) || !parent || !child || childLinks.has(childName)) {
      throw new Error(`Invalid URDF joint tree at ${name}`);
    }
    if (!["fixed", "revolute", "continuous"].includes(type)) {
      throw new Error(`Unsupported URDF joint type ${type} on ${name}`);
    }
    const rawAxis = parseVecAttr(directChildren(jEl, "axis")[0], "xyz", [1, 0, 0]);
    const axisLen = Math.hypot(rawAxis[0], rawAxis[1], rawAxis[2]);
    if (axisLen <= EPSILON) throw new Error(`Zero-length URDF axis on joint ${name}`);
    const joint = {
      name,
      type,
      parentName,
      childName,
      origin: parseOrigin(jEl),
      axis: [rawAxis[0] / axisLen, rawAxis[1] / axisLen, rawAxis[2] / axisLen],
    };
    childLinks.add(childName);
    joints.set(name, joint);
    parent.children.push(joint);
  }

  const roots = [...links.values()].filter((l) => !childLinks.has(l.name));
  if (roots.length !== 1) {
    throw new Error(`URDF must have exactly one root link (found ${roots.length})`);
  }

  const visited = new Set();
  const visit = (linkName) => {
    if (visited.has(linkName)) throw new Error(`Cycle detected in URDF at link ${linkName}`);
    visited.add(linkName);
    const link = links.get(linkName);
    for (const j of link.children) visit(j.childName);
  };
  visit(roots[0].name);
  if (visited.size !== links.size) {
    throw new Error("URDF contains disconnected links");
  }

  return { rootLink: roots[0].name, links, joints };
}

function applyOriginToObject(THREE, obj, origin) {
  obj.position.set(origin.xyz[0], origin.xyz[1], origin.xyz[2]);
  if (typeof THREE.Euler === "function" && typeof obj.quaternion?.setFromEuler === "function") {
    obj.quaternion.setFromEuler(new THREE.Euler(origin.rpy[0], origin.rpy[1], origin.rpy[2], "ZYX"));
  } else if (obj.rotation) {
    obj.rotation.order = "ZYX";
    obj.rotation.x = origin.rpy[0];
    obj.rotation.y = origin.rpy[1];
    obj.rotation.z = origin.rpy[2];
  }
}

function computeGravityAlignmentQuat(THREE, gravity) {
  if (!Array.isArray(gravity) || gravity.length !== 3) return null;
  const len = Math.hypot(gravity[0], gravity[1], gravity[2]);
  if (!Number.isFinite(len) || len < 1e-3) return null;
  const gx = gravity[0] / len;
  const gy = gravity[1] / len;
  const gz = gravity[2] / len;
  if (typeof THREE.Vector3 === "function" && typeof THREE.Quaternion === "function") {
    const q = new THREE.Quaternion();
    if (gz > 0.9999) {
      q.setFromAxisAngle(new THREE.Vector3(1, 0, 0), Math.PI);
      return q;
    }
    q.setFromUnitVectors(new THREE.Vector3(gx, gy, gz), new THREE.Vector3(0, 0, -1));
    return q;
  }
  return null;
}

/**
 * Build an articulated Three.js robot scene graph purely from a validated URDF + STL description
 * and its `robot-preview.json` joint mapping (zero hardcoded dimensions or fallback shapes).
 */
export function buildUrdfRobotRig(THREE, manifest, parsedUrdf, meshGeometries) {
  const root = new THREE.Group();
  root.name = "robot_root";

  const attitudeGroup = new THREE.Group();
  attitudeGroup.name = "robot_attitude";
  root.add(attitudeGroup);

  const links = new Map();
  const urdfJointPivots = new Map();
  const materialCache = new Map();

  function getMaterial(rgba) {
    const key = rgba.map((v) => v.toFixed(4)).join(",");
    let mat = materialCache.get(key);
    if (!mat) {
      const color =
        typeof THREE.Color === "function" ? new THREE.Color(rgba[0], rgba[1], rgba[2]) : 0x94a3b8;
      mat = new THREE.MeshStandardMaterial({
        color,
        opacity: rgba[3],
        transparent: rgba[3] < 0.99,
        roughness: 0.45,
        metalness: 0.22,
      });
      materialCache.set(key, mat);
    }
    return mat;
  }

  function createVisualObject(visual) {
    let geom = null;
    if (visual.kind === "mesh") {
      geom = meshGeometries.get(visual.source) ?? null;
    } else if (visual.kind === "box" && typeof THREE.BoxGeometry === "function") {
      geom = new THREE.BoxGeometry(visual.size[0], visual.size[1], visual.size[2]);
    } else if (visual.kind === "cylinder" && typeof THREE.CylinderGeometry === "function") {
      geom = new THREE.CylinderGeometry(visual.radius, visual.radius, visual.length, 20);
      geom.rotateX?.(Math.PI / 2);
    } else if (visual.kind === "sphere" && typeof THREE.SphereGeometry === "function") {
      geom = new THREE.SphereGeometry(visual.radius, 18, 12);
    }
    if (!geom) return null;
    const mesh = new THREE.Mesh(geom, getMaterial(visual.rgba));
    if (visual.name) mesh.name = visual.name;
    applyOriginToObject(THREE, mesh, visual.origin);
    if (visual.kind === "mesh" && mesh.scale?.set) {
      mesh.scale.set(visual.scale[0], visual.scale[1], visual.scale[2]);
    }
    return mesh;
  }

  function buildLinkSubtree(linkName, parentObj) {
    const linkDef = parsedUrdf.links.get(linkName);
    const linkGroup = new THREE.Group();
    linkGroup.name = linkDef.name;
    parentObj.add(linkGroup);
    links.set(linkDef.name, linkGroup);

    for (const vis of linkDef.visuals) {
      const meshObj = createVisualObject(vis);
      if (meshObj) linkGroup.add(meshObj);
    }

    for (const joint of linkDef.children) {
      const offsetGroup = new THREE.Group();
      offsetGroup.name = `${joint.name}_origin`;
      applyOriginToObject(THREE, offsetGroup, joint.origin);
      linkGroup.add(offsetGroup);

      const pivotGroup = new THREE.Group();
      pivotGroup.name = joint.name;
      offsetGroup.add(pivotGroup);

      if (joint.type !== "fixed") {
        const axisVec =
          typeof THREE.Vector3 === "function"
            ? new THREE.Vector3(joint.axis[0], joint.axis[1], joint.axis[2])
            : { x: joint.axis[0], y: joint.axis[1], z: joint.axis[2] };
        urdfJointPivots.set(joint.name, {
          node: pivotGroup,
          axis: joint.axis.slice(),
          axisVec,
          angle: 0,
        });
      }
      buildLinkSubtree(joint.childName, pivotGroup);
    }
  }

  buildLinkSubtree(parsedUrdf.rootLink, attitudeGroup);
  const tactileOverlays = buildTactileOverlays(THREE, manifest?.tactile_mounts, links);

  const jointPivots = new Map();
  const manifestJoints = manifest?.joints && typeof manifest.joints === "object" ? manifest.joints : {};
  for (const [feedbackName, cfg] of Object.entries(manifestJoints)) {
    const target = urdfJointPivots.get(cfg?.name);
    if (!target) {
      throw new Error(`Manifest joint mapping refers to unknown movable URDF joint: ${cfg?.name}`);
    }
    jointPivots.set(feedbackName, {
      ...target,
      urdfName: cfg.name,
      direction: cfg.direction === -1 ? -1 : 1,
      offsetRad: Number.isFinite(cfg.offset_rad) ? cfg.offset_rad : 0,
    });
  }

  function setJointAngle(feedbackName, rawRad) {
    const binding = jointPivots.get(feedbackName);
    if (!binding || !Number.isFinite(rawRad)) return false;
    const rad = binding.direction * rawRad + binding.offsetRad;
    binding.angle = rad;
    if (typeof binding.node.quaternion?.setFromAxisAngle === "function") {
      binding.node.quaternion.setFromAxisAngle(binding.axisVec, rad);
    } else if (binding.node.rotation) {
      binding.node.rotation.x = binding.axis[0] * rad;
      binding.node.rotation.y = binding.axis[1] * rad;
      binding.node.rotation.z = binding.axis[2] * rad;
    }
    return true;
  }

  const jointHighlighter = createJointHighlighter(THREE, jointPivots);
  for (const feedbackName of jointPivots.keys()) { setJointAngle(feedbackName, 0); }

  function computeBounds() {
    if (typeof THREE.Box3 !== "function" || typeof THREE.Vector3 !== "function") return null;
    root.updateMatrixWorld?.(true);
    const box = new THREE.Box3().setFromObject(root);
    if (box.isEmpty()) return null;
    const center = new THREE.Vector3();
    const size = new THREE.Vector3();
    box.getCenter(center);
    box.getSize(size);
    return {
      minZ: box.min.z,
      center: [center.x, center.y, center.z],
      size: [size.x, size.y, size.z],
      radius: Math.max(0.08, size.length() * 0.5),
    };
  }

  const GROUND_DELTA = 0.02;
  let groundedOnLivePose = false;
  let lastGroundG = null;
  let lastGroundQuat = null;

  function groundToFloor(gravity = null, quat = null) {
    if (typeof THREE.Box3 !== "function") return;
    root.position.z = 0;
    root.updateMatrixWorld?.(true);
    const box = new THREE.Box3().setFromObject(attitudeGroup);
    if (!box.isEmpty() && Number.isFinite(box.min.z)) {
      root.position.z = -box.min.z;
      root.updateMatrixWorld?.(true);
    }
    for (const b of jointPivots.values()) b.groundedAngle = b.angle;
    lastGroundG = Array.isArray(gravity) && gravity.length === 3 ? gravity.slice() : null;
    lastGroundQuat = Array.isArray(quat) && quat.length === 4 ? quat.slice() : null;
  }

  function needsReground(hasLiveUpdate, g, q) {
    if (!hasLiveUpdate) return false;
    if (!groundedOnLivePose) return true;
    for (const b of jointPivots.values()) {
      if (Math.abs(b.angle - (b.groundedAngle ?? 0)) >= GROUND_DELTA) return true;
    }
    if (Array.isArray(q) && q.length === 4) {
      if (!lastGroundQuat) return true;
      const dot = Math.abs(q[0] * lastGroundQuat[0] + q[1] * lastGroundQuat[1] + q[2] * lastGroundQuat[2] + q[3] * lastGroundQuat[3]);
      if (1 - Math.min(1, dot) >= GROUND_DELTA * GROUND_DELTA * 0.5) return true;
    }
    if (Array.isArray(g) && g.length === 3) {
      if (!lastGroundG || Math.hypot(g[0] - lastGroundG[0], g[1] - lastGroundG[1], g[2] - lastGroundG[2]) >= GROUND_DELTA) return true;
    }
    return false;
  }
  groundToFloor();

  let lastTopologyAxes = [];

  function resolveGimbalAxisBindings(obs) {
    const specs = obs?.topology?.gimbal_axes;
    if (Array.isArray(specs) && specs.length > 0) {
      return specs
        .map((spec, idx) => ({
          name: typeof spec?.name === "string" ? spec.name : "",
          slot: resolveGimbalHalSlot(spec, idx),
        }))
        .filter((entry) => entry.name && entry.slot >= 0);
    }
    const fromManifest = manifest?.gimbal_axes;
    if (fromManifest && typeof fromManifest === "object") {
      return Object.entries(fromManifest)
        .map(([role, name]) => ({
          name: typeof name === "string" ? name : "",
          slot: resolveGimbalHalSlot({ role }, -1),
        }))
        .filter((entry) => entry.name && entry.slot >= 0);
    }
    const fromTopo = obs?.topology?.gimbal_axis_joints;
    if (Array.isArray(fromTopo) && fromTopo.length > 0) {
      return fromTopo
        .map((name, idx) => ({ name: typeof name === "string" ? name : "", slot: idx }))
        .filter((entry) => entry.name);
    }
    return [];
  }

  function applyObservation(obs, selectedSkillId = "") {
    if (!obs || typeof obs !== "object") return;
    const topoBody = obs.topology?.body_joints ?? obs.joints ?? [];
    const topoGimbal = obs.topology?.gimbal_axis_joints ?? [];
    if (Array.isArray(topoBody) && topoBody.length > 0) {
      lastTopologyAxes = dedupAxisJoints(topoBody, topoGimbal).allAxes;
    }

    let hasExplicitRootPos = false;
    if (Array.isArray(obs.body_position_m) && obs.body_position_m.length === 3) {
      const [x, y, z] = obs.body_position_m;
      if (Number.isFinite(x) && Number.isFinite(y) && Number.isFinite(z)) {
        hasExplicitRootPos = true;
        root.position.set(x, y, z);
      }
    }

    let hasLiveUpdate = false;
    let liveGravity = null;
    const q = normalizeQuat(
      obs.orientation_wxyz ?? (obs.imu?.valid === true ? obs.imu?.orientation_wxyz : null),
    );
    if (q && attitudeGroup.quaternion?.set) {
      attitudeGroup.quaternion.set(q[1], q[2], q[3], q[0]);
      hasLiveUpdate = true;
    } else if (obs.imu?.valid === true && Array.isArray(obs.imu?.projected_gravity)) {
      const imuQuat = computeGravityAlignmentQuat(THREE, obs.imu.projected_gravity);
      if (imuQuat && attitudeGroup.quaternion?.copy) {
        attitudeGroup.quaternion.copy(imuQuat);
        liveGravity = obs.imu.projected_gravity;
        hasLiveUpdate = true;
      }
    }

    if (Array.isArray(obs.joints)) {
      for (const j of obs.joints) {
        if (isBodyJointValid(j) && setJointAngle(j.name, j.position_rad)) {
          hasLiveUpdate = true;
        }
      }
    }

    const gimbal = obs.gimbal;
    if (gimbal && gimbal.stale !== true) {
      for (const { name, slot } of resolveGimbalAxisBindings(obs)) {
        const angle = resolveGimbalAxisAngleRad(gimbal, slot);
        if (angle !== null) {
          setJointAngle(name, angle);
        }
      }
    }

    tactileOverlays.applyObservation(obs);
    jointHighlighter.apply(obs, selectedSkillId);
    if (!hasExplicitRootPos && needsReground(hasLiveUpdate, liveGravity, q)) {
      groundToFloor(liveGravity, q);
      groundedOnLivePose = true;
    }
  }

  function getCoverage() {
    if (lastTopologyAxes.length === 0) {
      return { binding: manifest?.binding || "", modeled: jointPivots.size, total: jointPivots.size, unmodeledJoints: [] };
    }
    const unmodeledJoints = lastTopologyAxes.filter((name) => !jointPivots.has(name));
    return { binding: manifest?.binding || "", modeled: lastTopologyAxes.length - unmodeledJoints.length, total: lastTopologyAxes.length, unmodeledJoints };
  }

  return {
    root,
    attitudeGroup,
    links,
    jointPivots,
    tactilePads: tactileOverlays.pads,
    getTactileSummary: tactileOverlays.formatActiveSummary,
    getJointAlert: jointHighlighter.getSummary,
    clearJointAlerts: jointHighlighter.clear,
    getCoverage,
    computeBounds,
    applyObservation,
  };
}

async function loadInstalledRobotRig(THREE) {
  const rootUrl = `${window.location.origin}/api/media/robot/`;
  const manifestResp = await consoleFetch(`${rootUrl}manifest`);
  if (manifestResp.status === 404) {
    return null;
  }
  if (!manifestResp.ok) {
    throw new Error(`3D model manifest unavailable (HTTP ${manifestResp.status})`);
  }
  const manifest = await manifestResp.json();
  const urdfUrl = new URL(manifest.urdf, rootUrl);
  const urdfResp = await consoleFetch(urdfUrl.href);
  if (!urdfResp.ok) {
    throw new Error(`3D model file unavailable (HTTP ${urdfResp.status})`);
  }
  const urdfText = await urdfResp.text();
  const allowedMeshes = new Set(
    (Array.isArray(manifest.meshes) ? manifest.meshes : []).map((rel) => new URL(rel, rootUrl).href),
  );
  const parsedUrdf = parseUrdfDocument(urdfText, allowedMeshes, urdfUrl.href);

  const uniqueMeshUrls = new Set();
  for (const link of parsedUrdf.links.values()) {
    for (const vis of link.visuals) {
      if (vis.kind === "mesh") uniqueMeshUrls.add(vis.source);
    }
  }

  const meshGeometries = new Map();
  await Promise.all(
    [...uniqueMeshUrls].map(async (url) => {
      const resp = await consoleFetch(url);
      if (!resp.ok) throw new Error(`3D model mesh unavailable (HTTP ${resp.status})`);
      const stl = parseBinaryStl(await resp.arrayBuffer());
      const geom = new THREE.BufferGeometry();
      geom.setAttribute("position", new THREE.BufferAttribute(stl.positions, 3));
      geom.setAttribute("normal", new THREE.BufferAttribute(stl.normals, 3));
      meshGeometries.set(url, geom);
    }),
  );

  return buildUrdfRobotRig(THREE, manifest, parsedUrdf, meshGeometries);
}

export function initRobotView() {
  const canvas = element("robot-canvas");
  if (!canvas) return;
  const status = element("robot-status");
  const heightEl = element("robot-height");
  const tactileBadge = element("robot-tactile-badge");
  const jointAlertBadge = element("robot-joint-alert");
  const turnBtn = element("robot-turn");
  const zoomInBtn = element("robot-zoom-in");
  const zoomOutBtn = element("robot-zoom-out");
  const fitBtn = element("robot-fit");
  const followBtn = element("robot-follow");
  const poseDetails = element("robot-pose-details");
  const sampleDetail = element("robot-sample");
  const setStatus = (stateName, text) => {
    if (!status) return;
    status.dataset.state = stateName;
    status.textContent = text;
  };

  const bindCameraButtons = (cameraState) => {
    for (const btn of [zoomInBtn, zoomOutBtn, turnBtn, fitBtn]) {
      if (btn) btn.disabled = false;
    }
    zoomInBtn?.addEventListener("click", () => cameraState.zoom(0.85));
    zoomOutBtn?.addEventListener("click", () => cameraState.zoom(1.18));
    turnBtn?.addEventListener("click", () => {
      cameraState.autoRotate = !cameraState.autoRotate;
      turnBtn.setAttribute("aria-pressed", String(cameraState.autoRotate));
    });
    fitBtn?.addEventListener("click", () => cameraState.reset());
    if (followBtn) {
      followBtn.hidden = false;
      followBtn.addEventListener("click", () => {
        cameraState.follow = !cameraState.follow;
        followBtn.setAttribute("aria-pressed", String(cameraState.follow));
      });
    }
  };

  const sceneModulePath = canvas.dataset.sceneModule || "";
  if (
    canvas.dataset.sceneMode === "scene" &&
    sceneModulePath.startsWith("/") &&
    !sceneModulePath.startsWith("//")
  ) {
    import(sceneModulePath)
      .then((sceneMod) =>
        sceneMod.initWorldViewport({
          canvas,
          status,
          poseDetails,
          sampleDetail,
          bindCameraButtons,
          worldInteractive: canvas.dataset.sceneInteractive === "true",
          onStateSnapshot,
        }),
      )
      .catch((error) => setStatus("unavailable", error?.message || "3D scene unavailable"));
    return;
  }

  canvas.hidden = false;
  createRenderCore(canvas, { studioFloor: true })
    .then(async (core) => {
      bindCameraButtons(core.cameraState);
      setStatus("idle", "Loading 3D model…");
      const rig = await loadInstalledRobotRig(core.THREE);
      if (!rig) {
        setStatus("unavailable", "3D model not configured");
        return;
      }

      core.contentRoot.add(rig.root);
      const fitCameraToRig = () => {
        const bounds = rig.computeBounds();
        if (!bounds) return;
        const studioSpan = Math.max(2, Math.ceil(bounds.radius * 24));
        const camPolicy = deriveCameraPolicyFromScene({
          robotRadius: bounds.radius,
          floorSpan: studioSpan,
        });
        core.setStudioFloorSpan?.(studioSpan);
        core.cameraState.minDistance = camPolicy.minDistance;
        core.cameraState.maxDistance = camPolicy.maxDistance;
        core.cameraState.minFollowHeight = camPolicy.minFollowHeight;
        core.camera.near = camPolicy.near;
        core.camera.far = camPolicy.far;
        core.camera.updateProjectionMatrix?.();
        core.cameraState.defaults.lookat = [
          bounds.center[0],
          bounds.center[1],
          Math.max(camPolicy.minFollowHeight * 0.2, bounds.center[2]),
        ];
        core.cameraState.defaults.distance = camPolicy.distance;
        core.cameraState.defaults.azimuth = 145;
        core.cameraState.defaults.elevation = -18;
        core.cameraState.reset();
      };
      fitCameraToRig();

      let framedOnFirstLivePose = false;
      onStateSnapshot((obs) => {
        const freshness = resolveFreshnessState(obs);
        const disconnected = freshness === "disconnected";
        if (!disconnected) {
          rig.applyObservation(obs, {
            selectedSkillId: element("skill-select")?.value || "",
            activeTab: readActiveInspectorTab(),
          });
          if (!framedOnFirstLivePose && Array.isArray(obs?.joints) && obs.joints.some((j) => j?.valid)) {
            framedOnFirstLivePose = true;
            fitCameraToRig();
          }
        } else {
          rig.clearJointAlerts?.();
          setText(heightEl, "Z —");
        }
        if (disconnected) setStatus("unavailable", "Offline");
        else if (freshness === "inhibited") setStatus("unavailable", "Motion inhibited");
        else if (freshness === "stale") setStatus("stale", "Telemetry stale");
        else {
          const cov = rig.getCoverage();
          setStatus("available", cov.unmodeledJoints.length > 0 ? `3D model (${cov.modeled}/${cov.total} axes)` : "3D model · Live");
        }
        if (tactileBadge) {
          const active = disconnected ? "" : rig.getTactileSummary();
          tactileBadge.hidden = !active;
          if (active && tactileBadge.textContent !== active) tactileBadge.textContent = active;
        }
        syncJointAlertBadge(jointAlertBadge, disconnected ? null : rig.getJointAlert());
        if (disconnected) return;
        setText(heightEl, `Z ${formatMeasurement(rig.root.position.z, " m")}`);
        if (Array.isArray(obs?.body_position_m)) core.cameraState.setFollowTarget(obs.body_position_m);
        if (sampleDetail && obs?.sample_ns) sampleDetail.textContent = `Seq ${obs.slot ?? 0} · ${(Number(obs.sample_ns) / 1e9).toFixed(2)} s`;
        if (poseDetails) poseDetails.hidden = false;
      });
    })
    .catch((err) => setStatus("unavailable", err?.message || "3D view unavailable"));
}
