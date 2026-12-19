/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

/**
 * Layer 3: Simulation-only compiled MuJoCo world renderer & interaction controller (`world-view.js`).
 * STRICTLY compiled behind `#[cfg(feature = "simulation")]` (`0` bytes in real ARM64 binary!).
 * Consumes Layer 1 (`render-core.js`) + offline MIT Three.js, renders compiled `MjModel`
 * `world-scene.json` + binary `assets/<sha256>.bin`, drives multi-body poses with `world_epoch`
 * snap, and issues display-frame exact pick/drag/force commands to `sim-world.sock`.
 */

import { consoleFetch, postJson } from "../js/api.js";
import {
  element,
  formatApiError,
  formatMeasurement,
  isOrdinaryMotionAllowed,
  resolveFreshnessState,
  setStatusBanner,
  setText,
} from "../js/dom.js";
import { createRenderCore, deriveCameraPolicyFromScene } from "../js/render-core.js";
import { createMultiRobotController } from "./multi-robot.js";
import { createContactOverlay } from "./world-contacts.js";
import { createPushOverlay } from "./world-push.js";
import {
  WorldInteractionController,
  WorldPoseInterpolator,
  decodeBodyPoses,
} from "./world-interact.js";
import { buildHfieldGeometry, expandRgbToRgba, parseWorldScene } from "./world-scene-parse.js";

export {
  WorldInteractionController,
  WorldPoseInterpolator,
  buildHfieldGeometry,
  decodeBodyPoses,
  expandRgbToRgba,
  parseWorldScene,
};

export const WORLD_GEOM_POLICY = Object.freeze({
  defaultPlaneExtentScale: 4.0,
  fallbackPlaneHalfSizeM: 6.0,
  missingMeshFallbackSizeM: 0.05,
  missingHfieldFallbackSizeM: 2.0,
  unknownGeomFallbackSizeM: 0.04,
});

export function resolvePlaneDimensions(geom, sceneExtent = null) {
  const planeSpan =
    Number.isFinite(sceneExtent) && sceneExtent > 0
      ? sceneExtent * WORLD_GEOM_POLICY.defaultPlaneExtentScale
      : WORLD_GEOM_POLICY.fallbackPlaneHalfSizeM * 2;
  const [sx = 0, sy = 0] = Array.isArray(geom?.size) ? geom.size : [];
  return {
    width: sx > 0 ? sx * 2 : planeSpan,
    depth: sy > 0 ? sy * 2 : planeSpan,
  };
}

/**
 * Derive authoritative XY floor grid bounds directly from compiled MuJoCo scene plane/hfield
 * geoms using the exact same dimension helper as `createGeomMesh` (zero hardcoded grid extent).
 */
export function resolveWorldFloorBounds(parsed) {
  const sceneExtent = parsed?.visual?.stat?.extent ?? null;
  const geoms = Array.isArray(parsed?.geoms) ? parsed.geoms : [];
  const planeGeoms = geoms.filter((g) => g && g.group <= 2 && g.type === "plane");
  const candidates =
    planeGeoms.length > 0
      ? planeGeoms
      : geoms.filter((g) => g && g.group <= 2 && g.type === "hfield");
  if (candidates.length === 0) {
    const dims = resolvePlaneDimensions(null, sceneExtent);
    return { width: dims.width, depth: dims.depth, centerX: 0, centerY: 0, z: 0 };
  }
  let minX = Infinity;
  let maxX = -Infinity;
  let minY = Infinity;
  let maxY = -Infinity;
  let z = 0;
  for (const g of candidates) {
    const dims =
      g.type === "plane"
        ? resolvePlaneDimensions(g, sceneExtent)
        : {
            width: g.size?.[0] > 0 ? g.size[0] * 2 : WORLD_GEOM_POLICY.missingHfieldFallbackSizeM,
            depth: g.size?.[1] > 0 ? g.size[1] * 2 : WORLD_GEOM_POLICY.missingHfieldFallbackSizeM,
          };
    const px = Number.isFinite(g.pos?.[0]) ? g.pos[0] : 0;
    const py = Number.isFinite(g.pos?.[1]) ? g.pos[1] : 0;
    const pz = Number.isFinite(g.pos?.[2]) ? g.pos[2] : 0;
    minX = Math.min(minX, px - dims.width * 0.5);
    maxX = Math.max(maxX, px + dims.width * 0.5);
    minY = Math.min(minY, py - dims.depth * 0.5);
    maxY = Math.max(maxY, py + dims.depth * 0.5);
    z = pz;
  }
  return {
    width: maxX - minX,
    depth: maxY - minY,
    centerX: (minX + maxX) * 0.5,
    centerY: (minY + maxY) * 0.5,
    z,
  };
}

function createGeomMesh(THREE, geom, materialsById, meshesById, hfieldsById, sceneExtent = null) {
  let geometry;
  let isPlaceholder = false;
  const [sx, sy, sz] = geom.size;
  switch (geom.type) {
    case "plane": {
      const dims = resolvePlaneDimensions(geom, sceneExtent);
      geometry = new THREE.PlaneGeometry(dims.width, dims.depth);
      break;
    }
    case "box":
      geometry = new THREE.BoxGeometry(sx * 2, sy * 2, sz * 2);
      break;
    case "sphere":
      geometry = new THREE.SphereGeometry(sx, 20, 14);
      break;
    case "capsule":
      geometry = new THREE.CapsuleGeometry(sx, Math.max(0.001, sy * 2), 8, 16);
      geometry.rotateX(Math.PI / 2);
      break;
    case "cylinder":
      geometry = new THREE.CylinderGeometry(sx, sx, sy * 2, 18);
      geometry.rotateX(Math.PI / 2);
      break;
    case "ellipsoid":
      geometry = new THREE.SphereGeometry(1, 18, 12);
      geometry.scale(sx, sy, sz);
      break;
    case "mesh": {
      const resolvedMesh = meshesById.get(geom.dataId);
      if (resolvedMesh) {
        geometry = resolvedMesh;
      } else {
        const s = WORLD_GEOM_POLICY.missingMeshFallbackSizeM;
        geometry = new THREE.BoxGeometry(s, s, s);
        isPlaceholder = true;
      }
      break;
    }
    case "hfield": {
      const resolvedHfield = hfieldsById.get(geom.dataId);
      if (resolvedHfield) {
        geometry = resolvedHfield;
      } else {
        const w = sx > 0 ? sx * 2 : WORLD_GEOM_POLICY.missingHfieldFallbackSizeM;
        const h = sy > 0 ? sy * 2 : WORLD_GEOM_POLICY.missingHfieldFallbackSizeM;
        geometry = new THREE.PlaneGeometry(w, h);
        isPlaceholder = true;
      }
      break;
    }
    default: {
      const s = WORLD_GEOM_POLICY.unknownGeomFallbackSizeM;
      geometry = new THREE.BoxGeometry(s, s, s);
      isPlaceholder = true;
    }
  }

  const matInfo = materialsById.get(geom.matId);
  const rgba = matInfo ? matInfo.rgba : geom.rgba;
  let textureMap = matInfo?.threeTexture ?? null;
  if (geom.type === "plane" && textureMap && matInfo?.texuniform) {
    const dims = resolvePlaneDimensions(geom, sceneExtent);
    const rx = matInfo.texrepeat?.[0] || 1;
    const ry = matInfo.texrepeat?.[1] || 1;
    const planeTex = typeof textureMap.clone === "function" ? textureMap.clone() : textureMap;
    planeTex.wrapS = THREE.RepeatWrapping;
    planeTex.wrapT = THREE.RepeatWrapping;
    planeTex.repeat.set(dims.width * rx * 0.5, dims.depth * ry * 0.5);
    planeTex.needsUpdate = true;
    textureMap = planeTex;
  }
  const material = new THREE.MeshStandardMaterial({
    color: new THREE.Color(rgba[0], rgba[1], rgba[2]),
    opacity: rgba[3],
    transparent: rgba[3] < 0.99,
    roughness: Math.max(0.15, 1 - (matInfo?.shininess ?? 0.45)),
    metalness: Math.min(0.8, matInfo?.reflectance ?? 0.15),
    map: textureMap,
    polygonOffset: geom.type === "plane",
    polygonOffsetFactor: geom.type === "plane" ? 2 : 0,
    polygonOffsetUnits: geom.type === "plane" ? 2 : 0,
  });

  const mesh = new THREE.Mesh(geometry, material);
  mesh.position.set(geom.pos[0], geom.pos[1], geom.pos[2]);
  mesh.quaternion.set(geom.quat[1], geom.quat[2], geom.quat[3], geom.quat[0]);
  mesh.userData.isPlaceholder = isPlaceholder;
  return mesh;
}

async function loadWorldAssets(THREE, parsed) {
  const texturesById = new Map();
  const meshesById = new Map();
  const hfieldsById = new Map();

  await Promise.all([
    ...parsed.textures.map(async (tex) => {
      try {
        const resp = await consoleFetch(`/api/simulation/world/${tex.asset}`);
        if (!resp.ok) return;
        const raw = new Uint8Array(await resp.arrayBuffer());
        const px = tex.width * tex.height;
        const data = tex.nchannel === 3 ? expandRgbToRgba(raw, px) : raw;
        const t = new THREE.DataTexture(data, tex.width, tex.height, THREE.RGBAFormat);
        t.wrapS = THREE.RepeatWrapping;
        t.wrapT = THREE.RepeatWrapping;
        t.needsUpdate = true;
        texturesById.set(tex.id, t);
      } catch (err) {
        console.warn(`World texture asset ${tex.asset} unavailable; using flat color fallback:`, err);
      }
    }),
    ...parsed.meshes.map(async (m) => {
      try {
        const resp = await consoleFetch(`/api/simulation/world/${m.asset}`);
        if (!resp.ok) return;
        const floats = new Float32Array(await resp.arrayBuffer());
        const vCount = Math.min(m.vertexCount, Math.floor(floats.length / 8));
        const pos = new Float32Array(vCount * 3);
        const norm = new Float32Array(vCount * 3);
        const uv = new Float32Array(vCount * 2);
        for (let i = 0; i < vCount; i++) {
          pos[i * 3] = floats[i * 8];
          pos[i * 3 + 1] = floats[i * 8 + 1];
          pos[i * 3 + 2] = floats[i * 8 + 2];
          norm[i * 3] = floats[i * 8 + 3];
          norm[i * 3 + 1] = floats[i * 8 + 4];
          norm[i * 3 + 2] = floats[i * 8 + 5];
          uv[i * 2] = floats[i * 8 + 6];
          uv[i * 2 + 1] = floats[i * 8 + 7];
        }
        const geom = new THREE.BufferGeometry();
        geom.setAttribute("position", new THREE.BufferAttribute(pos, 3));
        geom.setAttribute("normal", new THREE.BufferAttribute(norm, 3));
        geom.setAttribute("uv", new THREE.BufferAttribute(uv, 2));
        meshesById.set(m.id, geom);
      } catch (err) {
        console.warn(`World mesh asset ${m.asset} unavailable; using fallback geometry:`, err);
      }
    }),
    ...parsed.hfields.map(async (hf) => {
      try {
        const resp = await consoleFetch(`/api/simulation/world/${hf.asset}`);
        if (!resp.ok) return;
        const built = buildHfieldGeometry(hf.nrow, hf.ncol, hf.size, new Float32Array(await resp.arrayBuffer()));
        if (!built) return;
        const geom = new THREE.BufferGeometry();
        geom.setAttribute("position", new THREE.BufferAttribute(built.positions, 3));
        geom.setAttribute("normal", new THREE.BufferAttribute(built.normals, 3));
        geom.setAttribute("uv", new THREE.BufferAttribute(built.uvs, 2));
        geom.setIndex(new THREE.BufferAttribute(built.indices, 1));
        hfieldsById.set(hf.id, geom);
      } catch (err) {
        console.warn(`World heightfield asset ${hf.asset} unavailable; using fallback geometry:`, err);
      }
    }),
  ]);

  const materialsById = new Map();
  for (const mat of parsed.materials) {
    const tex = texturesById.get(mat.texid) ?? null;
    if (tex && Array.isArray(mat.texrepeat)) {
      tex.repeat.set(mat.texrepeat[0] || 1, mat.texrepeat[1] || 1);
    }
    materialsById.set(mat.id, { ...mat, threeTexture: tex });
  }

  return { materialsById, meshesById, hfieldsById };
}

function buildWorldSceneGraph(THREE, core, parsed, assets) {
  const bodyGroups = parsed.bodies.map((b) => {
    const grp = new THREE.Group();
    grp.name = b.name;
    grp.userData.bodyId = b.id;
    core.contentRoot.add(grp);
    return grp;
  });

  const interactableMeshes = [];
  const sceneExtent = parsed.visual?.stat?.extent ?? null;
  for (const geom of parsed.geoms) {
    if (geom.group > 2) continue;
    const mesh = createGeomMesh(
      THREE,
      geom,
      assets.materialsById,
      assets.meshesById,
      assets.hfieldsById,
      sceneExtent,
    );
    mesh.userData.bodyId = geom.bodyId;
    bodyGroups[geom.bodyId]?.add(mesh);
    if (parsed.bodies[geom.bodyId]?.isInteractable && !mesh.userData.isPlaceholder) {
      interactableMeshes.push(mesh);
    }
  }
  return { bodyGroups, interactableMeshes };
}

function bindContactsToggle(contactsOverlay) {
  const contactsBtn = element("view-contacts");
  if (!contactsBtn) return;
  contactsBtn.hidden = false;
  contactsBtn.disabled = false;
  contactsBtn.setAttribute("aria-pressed", String(contactsOverlay.isVisible()));
  contactsBtn.addEventListener("click", () => {
    const next = !contactsOverlay.isVisible();
    contactsOverlay.setVisible(next);
    contactsBtn.setAttribute("aria-pressed", String(next));
  });
}

function bindWorldDragInteraction({ THREE, canvas, core, interaction, interpolator, interactableMeshes, setInteractMode }) {
  const raycaster = new THREE.Raycaster();
  const ndcPointer = new THREE.Vector2();
  let dragPointer = null;
  let pendingPointerId = null;
  let pendingCancelled = false;
  let lastClientX = 0;
  let lastClientY = 0;

  canvas.addEventListener("pointerdown", async (e) => {
    if (!e.shiftKey || e.button !== 0 || dragPointer !== null || pendingPointerId !== null) return;
    const rect = canvas.getBoundingClientRect();
    const relx = (e.clientX - rect.left) / Math.max(1, rect.width);
    const rely = 1 - (e.clientY - rect.top) / Math.max(1, rect.height);
    ndcPointer.set(relx * 2 - 1, rely * 2 - 1);
    raycaster.setFromCamera(ndcPointer, core.camera);
    const hits = raycaster.intersectObjects(interactableMeshes, false);
    const pickedBodyId = hits[0]?.object?.userData?.bodyId;
    if (!Number.isInteger(pickedBodyId) || pickedBodyId <= 0) return;

    pendingPointerId = e.pointerId;
    pendingCancelled = false;
    setInteractMode(true);
    interpolator.setPaused(true);
    let res = null;
    try {
      res = await interaction.select({
        bodyId: pickedBodyId,
        displayedFrameSeq: interpolator.displayedFrameSeq,
        worldEpoch: interpolator.worldEpoch ?? 1,
        camera: core.cameraState.toCameraParams(),
        aspect: core.getDims().aspect,
        relx,
        rely,
        mode: "translate",
      });
    } finally {
      pendingPointerId = null;
    }
    if (pendingCancelled) {
      pendingCancelled = false;
      if (res?.ok) {
        await interaction.endAndRelease();
      }
      setInteractMode(false);
      interpolator.setPaused(false);
      return;
    }
    if (res?.ok) {
      dragPointer = e.pointerId;
      lastClientX = e.clientX;
      lastClientY = e.clientY;
      canvas.setPointerCapture?.(e.pointerId);
    } else {
      setInteractMode(false);
      interpolator.setPaused(false);
    }
  });

  canvas.addEventListener("pointermove", (e) => {
    if (dragPointer !== e.pointerId) return;
    const rect = canvas.getBoundingClientRect();
    const reldx = (e.clientX - lastClientX) / Math.max(1, rect.width);
    const reldy = -(e.clientY - lastClientY) / Math.max(1, rect.height);
    lastClientX = e.clientX;
    lastClientY = e.clientY;
    void interaction.movePerturb({
      actionType: e.ctrlKey ? "move_v" : "move_h",
      reldx,
      reldy,
      camera: core.cameraState.toCameraParams(),
      aspect: core.getDims().aspect,
    });
  });

  const finishDrag = async (e) => {
    if (pendingPointerId === e.pointerId) {
      pendingCancelled = true;
      return;
    }
    if (dragPointer !== e.pointerId) return;
    dragPointer = null;
    canvas.releasePointerCapture?.(e.pointerId);
    await interaction.endAndRelease();
    setInteractMode(false);
    interpolator.setPaused(false);
  };
  canvas.addEventListener("pointerup", finishDrag);
  canvas.addEventListener("pointercancel", finishDrag);
}

function resolveSelectedSkillTarget() {
  const selectEl = element("skill-select");
  const skillId = String(selectEl?.value || "").trim();
  let label = "";
  if (selectEl) {
    const selectedOpt =
      selectEl.selectedOptions?.[0] ||
      (Array.isArray(selectEl.children)
        ? selectEl.children.find((opt) => String(opt?.value || "") === skillId)
        : null);
    label = String(selectedOpt?.textContent || "").trim();
  }
  return { skillId, label: label || skillId || "Default" };
}

function injectSimResetButton(onClick) {
  if (typeof document === "undefined") return null;
  const tools = document.querySelector(".view-tools");
  if (!tools) return null;
  const existing = document.getElementById("sim-reset");
  if (existing) return existing;

  const divider = document.createElement("span");
  divider.className = "tool-divider";
  divider.setAttribute?.("aria-hidden", "true");

  const btn = document.createElement("button");
  btn.id = "sim-reset";
  btn.type = "button";
  btn.className = "secondary";
  btn.title = "Reset simulation world and place robot at selected skill's initial pose";
  btn.textContent = "Reset sim";
  btn.disabled = true;
  btn.addEventListener("click", onClick);

  tools.appendChild(divider);
  tools.appendChild(btn);
  return btn;
}

/**
 * Simulation-only `Reset sim` viewport toolbar controller.
 * Injects `#sim-reset` into `.view-tools`, stays clickable while a skill is active
 * (backend safely releases torque before resetting the full MuJoCo world & robot pose),
 * and surfaces transient confirmation or error feedback without polluting Layer 2 `skill.js`.
 */
export function createSimResetController({ status } = {}) {
  let lastSnap = null;
  let inFlight = false;
  let notice = null;
  let noticeTimer = null;

  function clearNoticeTimer() {
    if (noticeTimer) {
      clearTimeout(noticeTimer);
      noticeTimer = null;
    }
  }

  function setNotice(text, durationMs = 0) {
    clearNoticeTimer();
    notice = text || null;
    if (notice) setText(status, notice);
    if (durationMs > 0) {
      noticeTimer = setTimeout(() => {
        noticeTimer = null;
        notice = null;
      }, durationMs);
    }
  }

  function syncDisabled() {
    if (!button) return;
    button.disabled = inFlight || !isOrdinaryMotionAllowed(lastSnap);
  }

  const button = injectSimResetButton(async () => {
    if (inFlight || !isOrdinaryMotionAllowed(lastSnap)) return;
    const { skillId, label } = resolveSelectedSkillTarget();
    inFlight = true;
    syncDisabled();
    setStatusBanner(element("skill-error"), "");
    setNotice("Resetting simulation…");
    try {
      const res = await postJson("/api/simulation/reset-pose", { preset_id: skillId });
      if (res.ok) {
        setNotice(`Simulation reset · ${label}`, 2400);
      } else {
        const msg = formatApiError(res.data, "Simulation reset failed");
        setStatusBanner(element("skill-error"), msg, "error");
        setNotice(msg, 3000);
      }
    } catch (err) {
      const msg = err?.message || "Simulation reset failed";
      setStatusBanner(element("skill-error"), msg, "error");
      setNotice(msg, 3000);
    } finally {
      inFlight = false;
      syncDisabled();
    }
  });

  syncDisabled();

  return {
    button,
    update(frame) {
      lastSnap = frame && typeof frame === "object" ? frame : null;
      syncDisabled();
    },
    ownsStatus: () => Boolean(notice),
    currentNotice: () => notice,
    stop() {
      clearNoticeTimer();
    },
  };
}

function applyWorldObservation(frame, ctx) {
  if (!frame || typeof frame !== "object") return;
  ctx.simReset?.update(frame);
  const freshness = resolveFreshnessState(frame);
  if (freshness === "disconnected") {
    if (ctx.status) {
      ctx.status.dataset.state = "unavailable";
      setText(ctx.status, "Offline");
    }
    return;
  }
  if (Array.isArray(frame.body_poses)) {
    ctx.interpolator.ingest({
      worldEpoch: frame.world_epoch,
      frameSeq: frame.frame_seq ?? frame.slot,
      stateRevision: frame.state_revision ?? frame.slot,
      bodyPosesFlat: frame.body_poses,
    });
  }
  if (ctx.pushOverlay) {
    ctx.pushOverlay.update(frame.active_pushes);
  }
  if (ctx.multiRobot) {
    ctx.multiRobot.update(frame);
  }
  const fleetActive = Boolean(ctx.multiRobot?.isActive());
  if (Array.isArray(frame.diagnostic_contacts)) {
    ctx.contactsOverlay.update(frame.diagnostic_contacts);
  }
  if (!fleetActive) {
    const rootId = ctx.robotRootBodyId;
    const basePose = Number.isInteger(rootId) && rootId > 0 ? ctx.interpolator.currentPoses[rootId] : null;
    if (basePose) {
      ctx.core.cameraState.setFollowTarget(basePose.pos);
      setText(element("robot-height"), `Z ${formatMeasurement(basePose.pos[2], " m")}`);
    }
  }
  if (ctx.status) {
    if (freshness === "inhibited") {
      ctx.status.dataset.state = "unavailable";
      setText(ctx.status, "Motion inhibited");
    } else if (freshness === "stale") {
      ctx.status.dataset.state = "stale";
      setText(ctx.status, "Telemetry stale");
    } else {
      ctx.status.dataset.state = "available";
      if (ctx.simReset?.ownsStatus?.()) {
        setText(ctx.status, ctx.simReset.currentNotice());
      } else if (!fleetActive && !ctx.multiRobot?.ownsStatus?.()) {
        setText(ctx.status, ctx.baseStatusText);
      }
    }
  }
  if (ctx.sampleDetail && frame.sample_ns) {
    setText(ctx.sampleDetail, `Run ${ctx.interpolator.worldEpoch ?? 1} · Frame ${ctx.interpolator.displayedFrameSeq}`);
  }
  if (ctx.poseDetails) ctx.poseDetails.hidden = false;
}

/**
 * Mount compiled MuJoCo world into Layer 1 `RenderCore` with multi-body poses & pick/drag support.
 */
export async function initWorldViewport({
  canvas,
  status,
  poseDetails,
  sampleDetail,
  bindCameraButtons,
  worldInteractive = false,
  onStateSnapshot,
}) {
  canvas.hidden = false;
  const sceneResp = await consoleFetch("/api/simulation/world/scene");
  if (!sceneResp.ok) throw new Error("Could not load 3D world");
  const parsed = parseWorldScene(await sceneResp.json());
  if (!parsed) throw new Error("Invalid 3D world data");

  let interactMode = false;
  const floorGrid = resolveWorldFloorBounds(parsed);
  const sceneExtent = parsed.visual?.stat?.extent ?? null;
  const robotRadii = parsed.bodies.filter((b) => b.isRobot).map((b) => b.boundRadiusM || 0);
  const robotRadius = robotRadii.length > 0 ? Math.max(...robotRadii) : null;
  const cameraPolicy = deriveCameraPolicyFromScene({
    extent: sceneExtent,
    floorSpan: Math.max(floorGrid.width, floorGrid.depth),
    robotRadius,
  });
  const core = await createRenderCore(canvas, {
    isOrbitSuspended: () => interactMode,
    floorGrid,
    camera: cameraPolicy,
  });
  const { THREE } = core;
  bindCameraButtons?.(core.cameraState);

  const assets = await loadWorldAssets(THREE, parsed);
  const { bodyGroups, interactableMeshes } = buildWorldSceneGraph(THREE, core, parsed, assets);
  const interpolator = new WorldPoseInterpolator(parsed.modelDims.nbody, 16);
  const contactsOverlay = createContactOverlay(THREE, core.contentRoot, parsed.visual);
  const pushOverlay = createPushOverlay(THREE, core.contentRoot, parsed.visual);
  bindContactsToggle(contactsOverlay);

  const interaction = worldInteractive
    ? new WorldInteractionController({
        sendCommand: async (envelope) => {
          const res = await postJson("/api/simulation/world/interact", envelope);
          return res.data ?? { ok: false, code: "InvalidResponse" };
        },
        getEnvelopeContext: () => ({
          worldEpoch: interpolator.worldEpoch ?? 1,
        }),
        onNotice: (msg) => setText(status, msg),
      })
    : null;

  if (interaction) {
    bindWorldDragInteraction({
      THREE,
      canvas,
      core,
      interaction,
      interpolator,
      interactableMeshes,
      setInteractMode: (active) => {
        interactMode = active;
      },
    });
  }

  const baseStatusText =
    parsed.worldMode === "interactive_sandbox" ? "MuJoCo 3D · Interactive" : "MuJoCo 3D";
  const simReset = createSimResetController({ status });
  const multiRobot = createMultiRobotController({
    THREE,
    core,
    bodyGroups,
    bodies: parsed.bodies,
    sceneExtent: parsed.visual?.stat?.extent ?? null,
    status,
    baseStatusText,
  });
  const obsCtx = {
    core,
    interpolator,
    robotRootBodyId: parsed.robotRootBodyId,
    contactsOverlay,
    pushOverlay,
    simReset,
    multiRobot,
    status,
    baseStatusText,
    poseDetails,
    sampleDetail,
  };

  core.onFrame((dtMs) => {
    interpolator.step(dtMs);
    for (let b = 1; b < bodyGroups.length; b++) {
      const grp = bodyGroups[b];
      if (!grp || !grp.visible) continue;
      const pose = interpolator.currentPoses[b];
      if (!pose) continue;
      grp.position.set(pose.pos[0], pose.pos[1], pose.pos[2]);
      grp.quaternion.set(pose.quat[1], pose.quat[2], pose.quat[3], pose.quat[0]);
    }
  });

  onStateSnapshot?.((frame) => applyWorldObservation(frame, obsCtx));

  if (status) {
    status.dataset.state = "available";
    setText(status, baseStatusText);
  }

  return { core, parsed, interpolator, interaction, simReset, multiRobot };
}
