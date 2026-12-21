/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

/**
 * Pure parser and validator for compiled MuJoCo `world-scene.json` payloads.
 * Simulation-only leaf module compiled strictly behind `#[cfg(feature = "simulation")]`.
 */

import { normalizeQuat } from "../js/render-core.js";

/**
 * Expand 3-channel RGB8 textures to RGBA8 so WebGL2 mipmaps succeed without SRGB8 errors.
 */
export function expandRgbToRgba(rgb, pixelCount) {
  const out = new Uint8Array(pixelCount * 4);
  for (let i = 0; i < pixelCount; i++) {
    const s = i * 3;
    const d = i * 4;
    out[d] = rgb[s] ?? 0;
    out[d + 1] = rgb[s + 1] ?? 0;
    out[d + 2] = rgb[s + 2] ?? 0;
    out[d + 3] = 255;
  }
  return out;
}

/**
 * Build triangle vertex positions, normals, and UVs from a MuJoCo heightfield elevation grid.
 */
export function buildHfieldGeometry(nrow, ncol, size, rawBuffer) {
  if (!Number.isInteger(nrow) || !Number.isInteger(ncol) || nrow < 2 || ncol < 2) {
    return null;
  }
  const heights =
    rawBuffer instanceof Float32Array
      ? rawBuffer
      : new Float32Array(
          rawBuffer.buffer ?? rawBuffer,
          rawBuffer.byteOffset ?? 0,
          nrow * ncol,
        );
  if (heights.length < nrow * ncol) return null;
  const [rx, ry, rz] = size;
  const vertexCount = nrow * ncol;
  const positions = new Float32Array(vertexCount * 3);
  const normals = new Float32Array(vertexCount * 3);
  const uvs = new Float32Array(vertexCount * 2);

  for (let r = 0; r < nrow; r++) {
    const v = r / (nrow - 1);
    const y = (v * 2 - 1) * ry;
    for (let c = 0; c < ncol; c++) {
      const u = c / (ncol - 1);
      const x = (u * 2 - 1) * rx;
      const idx = r * ncol + c;
      const h = Number.isFinite(heights[idx]) ? heights[idx] : 0;
      positions[idx * 3] = x;
      positions[idx * 3 + 1] = y;
      positions[idx * 3 + 2] = h * rz;
      uvs[idx * 2] = u;
      uvs[idx * 2 + 1] = v;
    }
  }

  const triCount = (nrow - 1) * (ncol - 1) * 2;
  const indices = new Uint32Array(triCount * 3);
  let ptr = 0;
  for (let r = 0; r < nrow - 1; r++) {
    for (let c = 0; c < ncol - 1; c++) {
      const i00 = r * ncol + c;
      const i10 = i00 + 1;
      const i01 = i00 + ncol;
      const i11 = i01 + 1;
      indices[ptr++] = i00;
      indices[ptr++] = i10;
      indices[ptr++] = i11;
      indices[ptr++] = i00;
      indices[ptr++] = i11;
      indices[ptr++] = i01;
    }
  }

  // Accumulate area-weighted face normals
  for (let i = 0; i < indices.length; i += 3) {
    const a = indices[i] * 3;
    const b = indices[i + 1] * 3;
    const c = indices[i + 2] * 3;
    const e1x = positions[b] - positions[a];
    const e1y = positions[b + 1] - positions[a + 1];
    const e1z = positions[b + 2] - positions[a + 2];
    const e2x = positions[c] - positions[a];
    const e2y = positions[c + 1] - positions[a + 1];
    const e2z = positions[c + 2] - positions[a + 2];
    const nx = e1y * e2z - e1z * e2y;
    const ny = e1z * e2x - e1x * e2z;
    const nz = e1x * e2y - e1y * e2x;
    for (const v of [a, b, c]) {
      normals[v] += nx;
      normals[v + 1] += ny;
      normals[v + 2] += nz;
    }
  }
  for (let i = 0; i < vertexCount; i++) {
    const o = i * 3;
    const len = Math.hypot(normals[o], normals[o + 1], normals[o + 2]) || 1;
    normals[o] /= len;
    normals[o + 1] /= len;
    normals[o + 2] /= len;
  }

  return { positions, normals, uvs, indices, vertexCount, triangleCount: triCount };
}

// Aligned 1:1 with `simulation/sim-engine/src/contracts.rs` (`WORLD_*`, `MAX_TOTAL_BODIES`, `MAX_WORLD_NMOCAP`).
export const WORLD_SCHEMA_VERSION = 1;
export const WORLD_ASSEMBLY_VERSION = "mujoco-world-v1";
export const MAX_TOTAL_BODIES = 92;
export const MAX_WORLD_NMOCAP = 16;
export const MAX_RENDER_GEOMS = 512;

const SHA256_RE = /^[0-9a-f]{64}$/;
export const ASSET_REF_RE = /^assets\/[0-9a-f]{64}\.bin$/;
const VALID_WORLD_MODES = new Set(["canonical", "interactive_sandbox"]);
const VALID_GEOM_TYPES = new Set([
  "plane",
  "box",
  "sphere",
  "capsule",
  "cylinder",
  "ellipsoid",
  "mesh",
  "hfield",
]);
const VALID_SITE_TYPES = new Set(["sphere", "box", "capsule", "cylinder", "ellipsoid"]);
const VALID_TEX_TYPES = new Set(["2d", "skybox", "cube"]);
const VALID_LIGHT_TYPES = new Set(["spot", "directional", "point"]);
const REQUIRED_SHA_KEYS = [
  "scene_sha256",
  "camera_mount_sha256",
  "layout_sha256",
  "mjb_sha256",
  "effective_world_sha256",
  "canonical_policy_binding_sha256",
];
const REQUIRED_DIM_KEYS = ["nq", "nv", "njnt", "nbody", "ngeom", "nmocap", "ncam"];
const REQUIRED_ARRAY_KEYS = ["textures", "materials", "meshes", "hfields", "geoms"];

function isFiniteVec(value, len) {
  return Array.isArray(value) && value.length === len && value.every(Number.isFinite);
}

function isNonNegInt(value) {
  return Number.isInteger(value) && value >= 0;
}

function validBodyId(id, nbody) {
  return isNonNegInt(id) && id < nbody;
}

function clampGroup(g) {
  return Number.isInteger(g) ? Math.max(0, Math.min(5, g)) : 0;
}

function asStr(v) {
  return typeof v === "string" ? v : "";
}

function intOr(v, fallback) {
  return Number.isInteger(v) ? v : fallback;
}

function mapStrictList(items, fn) {
  const out = [];
  for (let i = 0; i < items.length; i++) {
    const mapped = fn(items[i], i);
    if (!mapped) return null;
    out.push(mapped);
  }
  return out;
}

export function validateWorldSceneHeader(raw) {
  if (!raw || typeof raw !== "object" || Array.isArray(raw)) return null;
  if (
    raw.schema_version !== WORLD_SCHEMA_VERSION ||
    raw.assembly_version !== WORLD_ASSEMBLY_VERSION ||
    !VALID_WORLD_MODES.has(raw.world_mode)
  ) {
    return null;
  }
  const digests = raw.digests;
  const dims = raw.model_dims;
  if (!digests || typeof digests !== "object" || !dims || typeof dims !== "object") return null;
  if (REQUIRED_SHA_KEYS.some((k) => typeof digests[k] !== "string" || !SHA256_RE.test(digests[k]))) {
    return null;
  }
  const bundleSha = digests.world_bundle_sha256;
  if (typeof bundleSha !== "string" || (bundleSha !== "bare" && !SHA256_RE.test(bundleSha))) {
    return null;
  }
  if (REQUIRED_DIM_KEYS.some((k) => !isNonNegInt(dims[k]))) return null;
  if (
    dims.nbody < 1 ||
    dims.nbody > MAX_TOTAL_BODIES ||
    dims.ngeom > MAX_RENDER_GEOMS ||
    dims.nmocap > MAX_WORLD_NMOCAP
  ) {
    return null;
  }
  if (!Array.isArray(raw.bodies) || raw.bodies.length !== dims.nbody) return null;
  if (REQUIRED_ARRAY_KEYS.some((k) => !Array.isArray(raw[k]))) return null;
  return { digests: { ...digests }, modelDims: { ...dims } };
}

function parseBodyItem(b, idx, nbody) {
  if (
    !b ||
    b.id !== idx ||
    typeof b.name !== "string" ||
    !validBodyId(b.parent_id, nbody) ||
    !Number.isFinite(b.bound_radius_m ?? 0) ||
    (b.bound_radius_m ?? 0) < 0
  ) {
    return null;
  }
  return {
    id: b.id,
    name: b.name,
    parentId: b.parent_id,
    rootId: isNonNegInt(b.root_id) ? b.root_id : 0,
    weldId: isNonNegInt(b.weld_id) ? b.weld_id : 0,
    mocapId: intOr(b.mocap_id, -1),
    isRobot: Boolean(b.is_robot),
    isDynamic: Boolean(b.is_dynamic),
    isInteractable: Boolean(b.is_interactable),
    boundRadiusM: Number.isFinite(b.bound_radius_m) ? b.bound_radius_m : 0,
  };
}

function parseTextureItem(t) {
  if (
    !t ||
    !isNonNegInt(t.id) ||
    !VALID_TEX_TYPES.has(t.type) ||
    !(t.width >= 1 && t.height >= 1) ||
    ![1, 3, 4].includes(t.nchannel) ||
    !ASSET_REF_RE.test(asStr(t.asset))
  ) {
    return null;
  }
  return {
    id: t.id,
    name: asStr(t.name),
    type: t.type,
    width: t.width,
    height: t.height,
    nchannel: t.nchannel,
    colorspace: t.colorspace === "linear" ? "linear" : "srgb",
    asset: t.asset,
  };
}

function parseMaterialItem(m) {
  if (!m || !isNonNegInt(m.id) || !isFiniteVec(m.rgba, 4) || !isFiniteVec(m.texrepeat ?? [1, 1], 2)) {
    return null;
  }
  return {
    id: m.id,
    name: asStr(m.name),
    rgba: m.rgba.slice(),
    texid: intOr(m.texid, -1),
    texrepeat: (m.texrepeat ?? [1, 1]).slice(),
    texuniform: Boolean(m.texuniform),
    specular: m.specular ?? 0.5,
    shininess: m.shininess ?? 0.5,
    reflectance: m.reflectance ?? 0,
    emission: m.emission ?? 0,
  };
}

function parseMeshItem(m) {
  if (
    !m ||
    !isNonNegInt(m.id) ||
    !isNonNegInt(m.vertex_count) ||
    m.layout !== "pos3_norm3_uv2_f32" ||
    !ASSET_REF_RE.test(asStr(m.asset))
  ) {
    return null;
  }
  return {
    id: m.id,
    name: asStr(m.name),
    vertexCount: m.vertex_count,
    asset: m.asset,
    layout: m.layout,
  };
}

function parseHfieldItem(hf) {
  if (
    !hf ||
    !isNonNegInt(hf.id) ||
    !(hf.nrow >= 2 && hf.ncol >= 2) ||
    !isFiniteVec(hf.size, 4) ||
    !(hf.size[0] > 0 && hf.size[1] > 0 && hf.size[2] >= 0 && hf.size[3] >= 0) ||
    !ASSET_REF_RE.test(asStr(hf.asset))
  ) {
    return null;
  }
  return {
    id: hf.id,
    name: asStr(hf.name),
    nrow: hf.nrow,
    ncol: hf.ncol,
    size: hf.size.slice(),
    asset: hf.asset,
  };
}

function parseGeomItem(g, nbody) {
  if (
    !g ||
    !isNonNegInt(g.id) ||
    !validBodyId(g.body_id, nbody) ||
    !VALID_GEOM_TYPES.has(g.type) ||
    !isFiniteVec(g.pos, 3) ||
    !isFiniteVec(g.quat, 4) ||
    !isFiniteVec(g.size, 3) ||
    !isFiniteVec(g.rgba, 4)
  ) {
    return null;
  }
  const quat = normalizeQuat(g.quat);
  if (!quat) return null;
  const pos = g.pos.slice();
  return {
    id: g.id,
    name: asStr(g.name),
    bodyId: g.body_id,
    type: g.type,
    group: clampGroup(g.group),
    pos,
    quat,
    size: g.size.slice(),
    rgba: g.rgba.slice(),
    matId: intOr(g.mat_id, -1),
    dataId: intOr(g.data_id, -1),
    contype: intOr(g.contype, 0),
    conaffinity: intOr(g.conaffinity, 0),
  };
}

function parseLightItem(l, idx, nbody) {
  if (!l || !validBodyId(l.body_id, nbody) || !isFiniteVec(l.pos, 3) || !isFiniteVec(l.dir, 3)) {
    return null;
  }
  return {
    id: isNonNegInt(l.id) ? l.id : idx,
    name: asStr(l.name),
    bodyId: l.body_id,
    type: VALID_LIGHT_TYPES.has(l.type) ? l.type : "directional",
    pos: l.pos.slice(),
    dir: l.dir.slice(),
    ambient: (l.ambient ?? [0, 0, 0]).slice(),
    diffuse: (l.diffuse ?? [0.7, 0.7, 0.7]).slice(),
    specular: (l.specular ?? [0.3, 0.3, 0.3]).slice(),
    castshadow: Boolean(l.castshadow),
  };
}

function parseSiteItem(s, idx, nbody) {
  if (!s || !validBodyId(s.body_id, nbody) || !isFiniteVec(s.pos, 3) || !isFiniteVec(s.size, 3)) {
    return null;
  }
  const quat = normalizeQuat(s.quat ?? [1, 0, 0, 0]);
  if (!quat) return null;
  const pos = s.pos.slice();
  return {
    id: isNonNegInt(s.id) ? s.id : idx,
    name: asStr(s.name),
    bodyId: s.body_id,
    type: VALID_SITE_TYPES.has(s.type) ? s.type : "sphere",
    pos,
    quat,
    size: s.size.slice(),
    rgba: (s.rgba ?? [0.8, 0.3, 0.3, 1]).slice(),
    group: clampGroup(s.group),
  };
}

function parseCameraItem(c, idx, nbody) {
  if (
    !c ||
    !validBodyId(c.body_id, nbody) ||
    !isFiniteVec(c.pos, 3) ||
    !isFiniteVec(c.quat, 4) ||
    !(Number.isFinite(c.fovy) && c.fovy > 1 && c.fovy < 179)
  ) {
    return null;
  }
  const quat = normalizeQuat(c.quat);
  if (!quat) return null;
  return {
    id: isNonNegInt(c.id) ? c.id : idx,
    name: asStr(c.name),
    bodyId: c.body_id,
    pos: c.pos.slice(),
    quat,
    fovy: c.fovy,
  };
}

export function parseWorldAssetCollections(raw, nbody) {
  const bodies = mapStrictList(raw.bodies, (b, i) => parseBodyItem(b, i, nbody));
  const textures = mapStrictList(raw.textures, parseTextureItem);
  const materials = mapStrictList(raw.materials, parseMaterialItem);
  const meshes = mapStrictList(raw.meshes, parseMeshItem);
  const hfields = mapStrictList(raw.hfields, parseHfieldItem);
  const geoms = mapStrictList(raw.geoms, (g) => parseGeomItem(g, nbody));
  const lights = mapStrictList(Array.isArray(raw.lights) ? raw.lights : [], (l, i) => parseLightItem(l, i, nbody));
  const sites = mapStrictList(Array.isArray(raw.sites) ? raw.sites : [], (s, i) => parseSiteItem(s, i, nbody));
  const cameras = mapStrictList(Array.isArray(raw.cameras) ? raw.cameras : [], (c, i) => parseCameraItem(c, i, nbody));
  if (!bodies || !textures || !materials || !meshes || !hfields || !geoms || !lights || !sites || !cameras) {
    return null;
  }
  return { bodies, textures, materials, meshes, hfields, geoms, lights, sites, cameras };
}

function parseBodyBiMap(src, nbody) {
  const fwd = new Map();
  const rev = new Map();
  if (src && typeof src === "object") {
    for (const [k, v] of Object.entries(src)) {
      const id = Number(k);
      if (!Number.isInteger(id) || id <= 0 || id >= nbody || typeof v !== "string" || !v.trim()) {
        return null;
      }
      fwd.set(id, v);
      rev.set(v, id);
    }
  }
  return [fwd, rev];
}

export function parseWorldSpatialMaps(raw, nbody) {
  const motorMaps = parseBodyBiMap(raw.body_to_motor, nbody);
  const linkMaps = parseBodyBiMap(raw.body_to_link, nbody);
  if (!motorMaps || !linkMaps) return null;

  const linkBounds = new Map();
  if (raw.link_bounds && typeof raw.link_bounds === "object") {
    for (const [link, b] of Object.entries(raw.link_bounds)) {
      if (!b || !isFiniteVec(b.min, 3) || !isFiniteVec(b.max, 3) || [0, 1, 2].some((i) => b.min[i] > b.max[i])) {
        return null;
      }
      linkBounds.set(link, { min: b.min.slice(), max: b.max.slice() });
    }
  }
  return {
    activeSafeMocap: Array.isArray(raw.active_safe_mocap) ? raw.active_safe_mocap.map(Boolean) : [],
    bodyToMotor: motorMaps[0],
    motorToBody: motorMaps[1],
    bodyToLink: linkMaps[0],
    linkToBody: linkMaps[1],
    linkBounds,
  };
}

export function parseWorldVisualParams(rawVisual) {
  const rawVis = rawVisual && typeof rawVisual === "object" ? rawVisual : null;
  const stat =
    Number.isFinite(rawVis?.stat?.meansize) && rawVis.stat.meansize > 0
      ? {
          meansize: rawVis.stat.meansize,
          extent: Number.isFinite(rawVis.stat.extent) ? rawVis.stat.extent : null,
        }
      : null;
  const scale =
    Number.isFinite(rawVis?.scale?.contactwidth) &&
    rawVis.scale.contactwidth > 0 &&
    Number.isFinite(rawVis?.scale?.contactheight) &&
    rawVis.scale.contactheight > 0
      ? {
          contactwidth: rawVis.scale.contactwidth,
          contactheight: rawVis.scale.contactheight,
          forcewidth: Number.isFinite(rawVis.scale.forcewidth) ? rawVis.scale.forcewidth : null,
        }
      : null;
  const map = Number.isFinite(rawVis?.map?.force) ? { force: rawVis.map.force } : null;
  const rgba = isFiniteVec(rawVis?.rgba?.contactpoint, 4)
    ? {
        contactpoint: rawVis.rgba.contactpoint.slice(),
        contactforce: isFiniteVec(rawVis?.rgba?.contactforce, 4) ? rawVis.rgba.contactforce.slice() : null,
      }
    : null;
  return {
    showContacts: false,
    showFog: false,
    stat,
    scale,
    map,
    rgba,
    headlight: {
      ambient: isFiniteVec(rawVis?.headlight?.ambient, 3) ? rawVis.headlight.ambient.slice() : null,
      diffuse: isFiniteVec(rawVis?.headlight?.diffuse, 3) ? rawVis.headlight.diffuse.slice() : null,
      specular: isFiniteVec(rawVis?.headlight?.specular, 3) ? rawVis.headlight.specular.slice() : null,
      active: rawVis?.headlight?.active !== false,
    },
    fog: {
      rgba: isFiniteVec(rawVis?.fog?.rgba, 4) ? rawVis.fog.rgba.slice() : null,
      start: Number.isFinite(rawVis?.fog?.start) ? rawVis.fog.start : null,
      end: Number.isFinite(rawVis?.fog?.end) ? rawVis.fog.end : null,
    },
  };
}

function resolveRobotRootBodyId(raw, bodies, nbody) {
  if (raw.robot_root_body_id !== undefined && raw.robot_root_body_id !== null) {
    if (!Number.isInteger(raw.robot_root_body_id) || raw.robot_root_body_id <= 0 || raw.robot_root_body_id >= nbody) {
      return undefined;
    }
    return raw.robot_root_body_id;
  }
  const robotRoot = bodies.find((b) => b.isRobot && b.id > 0 && (b.rootId === b.id || b.parentId === 0));
  if (robotRoot) return robotRoot.id;
  const anyRobot = bodies.find((b) => b.isRobot && b.id > 0);
  if (anyRobot) return anyRobot.rootId > 0 && anyRobot.rootId < nbody ? anyRobot.rootId : anyRobot.id;
  return nbody > 1 ? 1 : null;
}

/**
 * Normalize & validate compiled `world-scene.json` served from `/api/simulation/world/scene`.
 */
export function parseWorldScene(raw) {
  const header = validateWorldSceneHeader(raw);
  if (!header) return null;
  const assets = parseWorldAssetCollections(raw, header.modelDims.nbody);
  if (!assets) return null;
  const spatial = parseWorldSpatialMaps(raw, header.modelDims.nbody);
  if (!spatial) return null;
  const robotRootBodyId = resolveRobotRootBodyId(raw, assets.bodies, header.modelDims.nbody);
  if (robotRootBodyId === undefined) return null;
  return {
    schemaVersion: 1,
    assemblyVersion: raw.assembly_version,
    worldMode: raw.world_mode,
    robotRootBodyId,
    digests: header.digests,
    modelDims: header.modelDims,
    visual: parseWorldVisualParams(raw.visual),
    ...assets,
    ...spatial,
  };
}
