/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

import test from "node:test";
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";

import { installTestDomParser } from "./xml-dom-polyfill.mjs";
installTestDomParser();

import {
  OrbitCameraState,
  buildSphericalCameraPose,
} from "../robot-app/web/js/render-core.js";
import {
  buildUrdfRobotRig,
  dedupAxisJoints,
  isGimbalAxisJoint,
  parseBinaryStl,
  parseUrdfDocument,
} from "../robot-app/web/js/robot-view.js";
import {
  WorldInteractionController,
  WorldPoseInterpolator,
  buildHfieldGeometry,
  createSimResetController,
  decodeBodyPoses,
  expandRgbToRgba,
  parseWorldScene,
} from "../robot-app/web/sim/world-view.js";
import {
  ALLOWED_HOTKEYS,
  clampChannelTicks,
  deriveSkillControlState,
  formatKeyShort,
  formatMotionPhase,
  formatSkillWarnings,
  formatTerminationReason,
  isAllZeroRateTarget,
  normalizeSkillChannels,
  zeroRateChannelTicks,
} from "../robot-app/web/js/skill-model.js";
import { formatDigestHex } from "../robot-app/web/js/setup.js";
import {
  RAD_TO_DEG,
  deriveSnapshotPermissions,
  isSafetyInhibited,
  resolveConnectionState,
  resolveFreshnessState,
} from "../robot-app/web/js/dom.js";
import { computeWatchdogTimeoutMs } from "../robot-app/web/js/stream.js";
import { MEDIA_STREAM_KEYS, resolveCameraIndicatorState } from "../robot-app/web/js/media.js";
import {
  RingSeries,
  TelemetryStore,
  buildTimeSeriesCsv,
  computeNiceBounds,
  computeNiceTicks,
} from "../robot-app/web/js/telemetry-buffer.js";
import { splitWaveformSegments } from "../robot-app/web/js/telemetry-render.js";
import {
  MAX_HISTORY_ENTRIES,
  applyVoiceStatusMessage,
  createVoiceAudioPlayer,
  createVoiceMessageHandlers,
  createVoiceMicCapturer,
  createVoiceTimeline,
  formatToolOutcomeText,
  formatVoiceAction,
} from "../robot-app/web/js/voice.js";
import {
  applyEstopButtonState,
  buildGimbalMovePayload,
  createCoalescedSender,
  createSliderSettleGuard,
  deriveGimbalControlFlags,
  deriveSafetyUiState,
  formatEstopTripStatus,
  formatGimbalAxisReadout,
  isBodyJointValid,
  isGimbalAxisMeasured,
  resolveGimbalAxisTargetDeg,
} from "../robot-app/web/js/control.js";
import {
  createContactOverlay,
  extractContactVisualParams,
} from "../robot-app/web/sim/world-contacts.js";

function makeSha(ch) {
  return ch.repeat(64);
}

async function waitForCondition(predicate, label, timeoutMs = 500, stepMs = 5) {
  const deadline = Date.now() + timeoutMs;
  while (!predicate()) {
    if (Date.now() >= deadline) {
      throw new Error(`Timed out waiting for condition: ${label}`);
    }
    await new Promise((resolve) => {
      setTimeout(resolve, stepMs);
    });
  }
}

class MockElement {
  constructor(tag, id = "", registry = null) {
    this.tagName = tag.toUpperCase();
    this.id = id;
    this.children = [];
    this.dataset = {};
    this.style = {};
    this.attributes = {};
    this.listeners = new Map();
    this.value = "";
    this.textContent = "";
    this.hidden = false;
    this.disabled = false;
    this.checked = false;
    this.width = 320;
    this.height = 180;
    if (id && registry) {
      registry.set(id, this);
    }
  }

  set innerHTML(v) {
    if (v === "") {
      this.children = [];
    }
  }

  appendChild(child) {
    this.children.push(child);
    child.parentElement = this;
    return child;
  }

  append(...children) {
    for (const child of children) {
      this.appendChild(child);
    }
  }

  addEventListener(type, fn) {
    if (!this.listeners.has(type)) {
      this.listeners.set(type, []);
    }
    this.listeners.get(type).push(fn);
  }

  dispatch(type, ev = {}) {
    const results = [];
    for (const fn of this.listeners.get(type) || []) {
      results.push(
        fn({
          target: this,
          preventDefault() {},
          stopPropagation() {},
          ...ev,
        }),
      );
    }
    if (results.some((res) => res && typeof res.then === "function")) {
      return Promise.all(results);
    }
    return undefined;
  }

  setAttribute(key, value) {
    this.attributes[key] = String(value);
  }

  getAttribute(key) {
    return this.attributes[key];
  }

  removeAttribute(key) {
    delete this.attributes[key];
  }

  get lastElementChild() {
    return this.children[this.children.length - 1] || null;
  }

  querySelector(sel) {
    if (sel === ".scope-legend-val") {
      return this.children.find((c) => c.className?.includes("scope-legend-val")) || null;
    }
    if (sel === ".scope-unpin") {
      return this.children.find((c) => c.className?.includes("scope-unpin")) || null;
    }
    for (const child of this.children) {
      if (
        child.dataset?.channelId &&
        sel.includes(child.dataset.channelId) &&
        (sel.startsWith(child.tagName.toLowerCase()) || !child.tagName)
      ) {
        return child;
      }
      const hit = child.querySelector?.(sel);
      if (hit) {
        return hit;
      }
    }
    return null;
  }

  querySelectorAll(sel) {
    if (sel === 'input[type="checkbox"]') {
      return this.children.flatMap((c) =>
        c.type === "checkbox" ? [c] : c.querySelectorAll(sel),
      );
    }
    const out = [];
    for (const child of this.children) {
      if (sel === 'input[type="range"]' && child.tagName === "INPUT" && child.type === "range") {
        out.push(child);
      }
      out.push(...(child.querySelectorAll?.(sel) || []));
    }
    return out;
  }

  contains(target) {
    return target === this || this.children.some((c) => c.contains?.(target));
  }

  getBoundingClientRect() {
    return { left: 0, top: 0, width: 320, height: 180 };
  }

  getContext() {
    return new Proxy(
      {},
      {
        get(_target, prop) {
          if (prop === "createLinearGradient") {
            return () => ({
              addColorStop() {},
            });
          }
          return () => {};
        },
      },
    );
  }
}

function installMockDom(elementSpecs, fetchImpl) {
  const byId = new Map();
  for (const [id, tag] of elementSpecs) {
    new MockElement(tag, id, byId);
  }
  const docListeners = new Map();
  let lastEventSource = null;
  const origFetch = globalThis.fetch;

  globalThis.document = {
    getElementById: (id) => byId.get(id) || null,
    createElement: (tag) => new MockElement(tag),
    querySelector: (sel) => (sel === ".view-tools" ? byId.get("view-tools") || null : null),
    querySelectorAll: () => [],
    addEventListener(type, fn) {
      if (!docListeners.has(type)) {
        docListeners.set(type, []);
      }
      docListeners.get(type).push(fn);
    },
    removeEventListener() {},
    hidden: false,
  };
  globalThis.window = {
    devicePixelRatio: 1,
    dispatchEvent() {},
    addEventListener() {},
  };
  globalThis.CustomEvent = class MockCustomEvent {
    constructor(type, opts) {
      this.type = type;
      this.detail = opts?.detail;
    }
  };
  globalThis.requestAnimationFrame = (fn) => {
    fn();
    return 1;
  };
  globalThis.EventSource = class MockEventSource {
    constructor(url) {
      this.url = url;
      this.handlers = new Map();
      lastEventSource = this;
    }

    addEventListener(type, fn) {
      this.handlers.set(type, fn);
    }

    close() {}
  };
  globalThis.fetch = fetchImpl;

  return {
    byId,
    getLastEventSource: () => lastEventSource,
    cleanup() {
      globalThis.fetch = origFetch;
      delete globalThis.document;
      delete globalThis.window;
      delete globalThis.CustomEvent;
      delete globalThis.requestAnimationFrame;
      delete globalThis.EventSource;
    },
  };
}

function makeStubThree() {
  return {
    DoubleSide: 2,
    Group: class StubGroup {
      constructor() {
        this.children = [];
        this.visible = true;
      }

      add(child) {
        this.children.push(child);
      }

      remove(child) {
        this.children = this.children.filter((item) => item !== child);
      }
    },
    PlaneGeometry: class StubPlaneGeometry {
      constructor(w, h) {
        this.w = w;
        this.h = h;
      }
    },
    Color: class StubColor {
      constructor(r, g, b) {
        this.r = r;
        this.g = g;
        this.b = b;
      }
    },
    MeshBasicMaterial: class StubMeshBasicMaterial {
      constructor(opts) {
        Object.assign(this, opts);
      }
    },
    InstancedMesh: class StubInstancedMesh {
      constructor(_geom, _mat, cap) {
        this.capacity = cap;
        this.count = 0;
        this.instanceMatrix = { needsUpdate: false };
      }

      setMatrixAt() {}

      dispose() {}
    },
    Vector3: class StubVector3 {
      constructor(x = 0, y = 0, z = 0) {
        this.x = x;
        this.y = y;
        this.z = z;
      }

      set(x, y, z) {
        this.x = x;
        this.y = y;
        this.z = z;
      }
    },
    Quaternion: class StubQuaternion {
      setFromUnitVectors() {}
    },
    Matrix4: class StubMatrix4 {
      compose() {}
    },
  };
}

function makeFixtureWorldScene() {
  const texSha = makeSha("1");
  const meshSha = makeSha("2");
  const hfSha = makeSha("3");
  const nbody = 29;
  const bodies = [];
  const bodyToMotor = {};
  const bodyToLink = {};
  const linkBounds = {};
  for (let i = 0; i < nbody; i++) {
    const isRobot = i >= 1 && i <= 27;
    const isCrate = i === 28;
    const name = i === 0 ? "world" : i === 1 ? "base_link" : isCrate ? "crate_box" : `link_${i}`;
    bodies.push({
      id: i,
      name,
      parent_id: i === 0 || i === 1 || isCrate ? 0 : 1,
      root_id: isRobot ? 1 : isCrate ? 28 : 0,
      weld_id: i,
      mocap_id: -1,
      is_robot: isRobot,
      is_dynamic: isRobot || isCrate,
      is_interactable: isCrate,
      bound_radius_m: isCrate ? 0.15 : isRobot ? 0.12 : 0.0,
    });
    if (isRobot) {
      bodyToLink[String(i)] = name;
      linkBounds[name] = { min: [-0.08, -0.06, -0.05], max: [0.08, 0.06, 0.05] };
    }
    if (i >= 2 && i <= 27) {
      bodyToMotor[String(i)] = `motor_joint_${i - 1}`;
    }
  }
  return {
    schema_version: 1,
    assembly_version: "mujoco-world-v1",
    world_mode: "interactive_sandbox",
    digests: {
      scene_sha256: makeSha("a"),
      world_bundle_sha256: makeSha("b"),
      camera_mount_sha256: makeSha("c"),
      layout_sha256: makeSha("d"),
      mjb_sha256: makeSha("e"),
      effective_world_sha256: makeSha("f"),
      canonical_policy_binding_sha256: makeSha("9"),
    },
    model_dims: { nq: 39, nv: 38, njnt: 28, nbody, ngeom: 4, nmocap: 0, ncam: 1 },
    visual: {
      stat: { meansize: 0.0665, extent: 2.33 },
      scale: { contactwidth: 0.3, contactheight: 0.1, forcewidth: 0.1 },
      map: { force: 0.005 },
      rgba: { contactpoint: [0.9, 0.6, 0.2, 1.0], contactforce: [0.7, 0.9, 0.9, 1.0] },
      headlight: {
        ambient: [0.1, 0.1, 0.1],
        diffuse: [0.4, 0.4, 0.4],
        specular: [0.5, 0.5, 0.5],
        active: true,
      },
      fog: { rgba: [0, 0, 0, 1], start: 3.0, end: 10.0 },
    },
    textures: [
      {
        id: 0,
        name: "floor_tex",
        type: "2d",
        width: 64,
        height: 64,
        nchannel: 3,
        colorspace: "srgb",
        asset: `assets/${texSha}.bin`,
      },
    ],
    materials: [
      {
        id: 0,
        name: "floor_mat",
        rgba: [0.8, 0.8, 0.82, 1],
        texid: 0,
        texrepeat: [2, 2],
        texuniform: true,
        specular: 0.3,
        shininess: 0.4,
        reflectance: 0.1,
        emission: 0,
      },
    ],
    meshes: [
      {
        id: 0,
        name: "torso",
        vertex_count: 3,
        asset: `assets/${meshSha}.bin`,
        layout: "pos3_norm3_uv2_f32",
      },
    ],
    hfields: [
      {
        id: 0,
        name: "ramp",
        nrow: 4,
        ncol: 4,
        size: [1.0, 1.0, 0.2, 0.05],
        asset: `assets/${hfSha}.bin`,
      },
    ],
    bodies,
    geoms: [
      {
        id: 0,
        name: "floor",
        body_id: 0,
        type: "plane",
        group: 0,
        pos: [0, 0, 0],
        quat: [1, 0, 0, 0],
        size: [0, 0, 0.5],
        rgba: [0.5, 0.5, 0.5, 1],
        mat_id: 0,
        data_id: -1,
        contype: 1,
        conaffinity: 1,
      },
      {
        id: 1,
        name: "torso_mesh",
        body_id: 1,
        type: "mesh",
        group: 0,
        pos: [0, 0, 0],
        quat: [1, 0, 0, 0],
        size: [1, 1, 1],
        rgba: [0.7, 0.7, 0.75, 1],
        mat_id: -1,
        data_id: 0,
        contype: 1,
        conaffinity: 1,
      },
      {
        id: 2,
        name: "crate_geom",
        body_id: 28,
        type: "box",
        group: 0,
        pos: [0, 0, 0],
        quat: [1, 0, 0, 0],
        size: [0.1, 0.1, 0.1],
        rgba: [0.85, 0.45, 0.2, 1],
        mat_id: -1,
        data_id: -1,
        contype: 1,
        conaffinity: 1,
      },
      {
        id: 3,
        name: "terrain",
        body_id: 0,
        type: "hfield",
        group: 1,
        pos: [2, 0, 0],
        quat: [1, 0, 0, 0],
        size: [1, 1, 0.2],
        rgba: [0.4, 0.5, 0.4, 1],
        mat_id: -1,
        data_id: 0,
        contype: 1,
        conaffinity: 1,
      },
    ],
    lights: [
      {
        id: 0,
        name: "sun",
        body_id: 0,
        type: "directional",
        pos: [0, 0, 4],
        dir: [0.2, -0.3, -1],
        ambient: [0.1, 0.1, 0.1],
        diffuse: [0.8, 0.8, 0.8],
        specular: [0.3, 0.3, 0.3],
        castshadow: false,
      },
    ],
    sites: [
      {
        id: 0,
        name: "imu",
        body_id: 1,
        type: "sphere",
        pos: [0, 0, 0.05],
        quat: [1, 0, 0, 0],
        size: [0.02, 0.02, 0.02],
        rgba: [0.2, 0.9, 0.4, 0.8],
        group: 0,
      },
    ],
    cameras: [
      {
        id: 0,
        name: "head_camera",
        body_id: 1,
        pos: [0.1, 0, 0.2],
        quat: [1, 0, 0, 0],
        fovy: 60,
      },
    ],
    active_safe_mocap: [],
    body_to_motor: bodyToMotor,
    body_to_link: bodyToLink,
    link_bounds: linkBounds,
  };
}

test("Layer 1 render-core: camera pose, heightfield geometry, RGBA expansion, orbit camera", () => {
  const camPose = buildSphericalCameraPose({
    lookat: [0, 0, 0.5],
    distance: 2,
    azimuth: 90,
    elevation: 0,
    fovy: 45,
  });
  assert.equal(camPose.fovy, 45);
  assert.deepEqual(camPose.lookat, [0, 0, 0.5]);
  assert.ok(Math.abs(camPose.eye[1] + 2) < 1e-5);
  assert.equal(camPose.up.length, 3);
  assert.equal("view" in camPose, false);
  assert.equal("proj" in camPose, false);

  const hf = buildHfieldGeometry(3, 3, [1, 1, 0.5, 0.05], new Float32Array(9).fill(0.2));
  assert.equal(hf.vertexCount, 9);
  assert.equal(hf.triangleCount, 8);

  const rgba = expandRgbToRgba(new Uint8Array([10, 20, 30, 200, 210, 220]), 2);
  assert.deepEqual(Array.from(rgba), [10, 20, 30, 255, 200, 210, 220, 255]);

  const cam = new OrbitCameraState();
  cam.orbit(15, -5);
  cam.zoom(0.5);
  assert.ok(cam.distance < 2.0);
  cam.reset();
  assert.equal(cam.distance, 2.2);
});

test("Layer 2 robot-view: 26-axis dedup, direct snapshot subscription, zero sim imports", () => {
  const body = Array.from({ length: 23 }, (_, i) => `j_${i}`);
  const gimbal = ["head_yaw", "head_pitch", "head_roll"];
  // Passing duplicate gimbal joints inside body array must STILL dedup to exactly 26 axes
  const dedup = dedupAxisJoints([...body, "head_yaw", "head_pitch"], gimbal);
  assert.equal(dedup.bodyJoints.length, 23);
  assert.equal(dedup.gimbalJoints.length, 3);
  assert.equal(dedup.allAxes.length, 26);
  assert.equal(isGimbalAxisJoint("head_yaw", gimbal), true);
  assert.equal(isGimbalAxisJoint("j_0", gimbal), false);

  // Layer 1 & Layer 2 must have zero static imports or hardcoded paths to /sim/,
  // world-view.js must not import robot-view.js, and stream.js must not dispatch CustomEvent.
  const nonSimModules = [
    "../robot-app/web/js/render-core.js",
    "../robot-app/web/js/robot-view.js",
    "../robot-app/web/js/main.js",
  ];
  for (const rel of nonSimModules) {
    const src = readFileSync(new URL(rel, import.meta.url), "utf8");
    assert.doesNotMatch(
      src,
      /world-view\.js|\/sim\/|studio-scene/i,
      `${rel} must not hardcode simulation paths`,
    );
  }
  const worldSrc = readFileSync(new URL("../robot-app/web/sim/world-view.js", import.meta.url), "utf8");
  assert.doesNotMatch(
    worldSrc,
    /from\s+["']\.\.\/js\/robot-view\.js["']/,
    "world-view.js must not import robot-view.js",
  );
  const streamSrc = readFileSync(new URL("../robot-app/web/js/stream.js", import.meta.url), "utf8");
  assert.doesNotMatch(
    streamSrc,
    /onboard-observations/,
    "R2-OB-11: stream.js must not re-dispatch duplicate CustomEvent('onboard-observations')",
  );
});

test("Layer 3 sim/world-view: parseWorldScene, decodeBodyPoses, epoch snap, interaction controller", async () => {
  const valid = makeFixtureWorldScene();
  const parsed = parseWorldScene(valid);
  assert.ok(parsed);
  assert.equal(parsed.visual.showContacts, false);
  assert.equal(parsed.visual.showFog, false);
  assert.equal(parsed.visual.stat.meansize, 0.0665);
  assert.equal(parsed.visual.scale.contactwidth, 0.3);
  assert.deepEqual(parsed.visual.rgba.contactpoint, [0.9, 0.6, 0.2, 1.0]);
  assert.equal(parsed.bodyToMotor.size, 26);
  assert.equal(parseWorldScene({ ...valid, schema_version: 2 }), null);
  assert.equal(parseWorldScene({ ...valid, model_dims: { ...valid.model_dims, nbody: 93 } }), null);

  const poses = decodeBodyPoses(
    [0.5, -0.25, 0.78, 1, 0, 0, 0, 1.2, 0.4, 0.15, Math.SQRT1_2, 0, 0, Math.SQRT1_2],
    3,
  );
  assert.ok(poses);
  assert.deepEqual(poses[0].pos, [0, 0, 0]);
  assert.equal(decodeBodyPoses([0, 0, 0], 3), null);

  const interp = new WorldPoseInterpolator(3, 32);
  const r1 = interp.ingest({
    worldEpoch: 1,
    frameSeq: 10,
    stateRevision: 10,
    bodyPosesFlat: [0, 0, 0.8, 1, 0, 0, 0, 1, 0, 0.1, 1, 0, 0, 0],
  });
  assert.equal(r1.snapped, true);
  const r2 = interp.ingest({
    worldEpoch: 1,
    frameSeq: 11,
    stateRevision: 11,
    bodyPosesFlat: [0, 0, 0.8, 1, 0, 0, 0, 2, 0, 0.1, 1, 0, 0, 0],
  });
  assert.equal(r2.snapped, false);
  const r3 = interp.ingest({
    worldEpoch: 2,
    frameSeq: 12,
    stateRevision: 12,
    bodyPosesFlat: [0, 0, 0.8, 1, 0, 0, 0, 0, 0, 0.1, 1, 0, 0, 0],
  });
  assert.equal(r3.snapped, true);

  let gen = 0;
  let revokeOnce = true;
  const sent = [];
  const notices = [];
  const ctrl = new WorldInteractionController({
    sendCommand: async (env) => {
      sent.push(env);
      if (env.action.kind === "acquire_owner") {
        gen += 1;
        return { ok: true, owner_generation: gen, owner_token: `tok-${gen}` };
      }
      if (env.action.kind === "select") {
        if (revokeOnce) {
          revokeOnce = false;
          return { ok: false, code: "OwnerRevoked" };
        }
        return { ok: true, body_id: 28, perturb_active: true };
      }
      if (env.action.kind === "reset_world_objects") {
        return { ok: false, code: "Busy" };
      }
      return { ok: true };
    },
    getEnvelopeContext: () => ({
      runBinding: "sim",
      effectiveWorldSha256: makeSha("f"),
      worldEpoch: 2,
    }),
    onNotice: (m) => notices.push(m),
  });
  const sel = await ctrl.select({
    bodyId: 28,
    displayedFrameSeq: 12,
    worldEpoch: 2,
    camera: {},
    aspect: 1.6,
    relx: 0.5,
    rely: 0.5,
  });
  assert.equal(sel.ok, true);
  assert.equal(ctrl.ownerGeneration, 2);
  assert.equal(sent.find((env) => env.action.kind === "select")?.action.body_id, 28);
  await ctrl.endAndRelease();
  assert.equal(ctrl.hasOwner(), false);
  for (let i = 1; i < sent.length; i++) {
    assert.ok(sent[i].sequence > sent[i - 1].sequence);
  }
  const reset = await ctrl.resetWorldObjects();
  assert.equal(reset.code, "Busy");
  assert.ok(notices.some((n) => /Busy/.test(n)));
});

test("Dynamic Skill UI, deriveSkillControlState, SSE staleness, Voice formatting, and media stream toggles", () => {
  const chs = normalizeSkillChannels({
    experimental: true,
    warnings: ["Keep clear"],
    interface: {
      channels: [
        {
          id: "vx",
          label: "Forward Speed",
          scale_exp: -3,
          min_ticks: -500,
          max_ticks: 500,
          origin_ticks: 0,
          step_ticks: 10,
          ui_step_ticks: 50,
          dynamics: "rate",
          hotkeys: { inc: "ArrowUp", dec: "ArrowDown", bad: "F12" },
        },
      ],
    },
  });
  assert.equal(chs.length, 1);
  assert.equal(chs[0].label, "Forward Speed");
  assert.equal(chs[0].step_ticks, 10);
  assert.equal(chs[0].ui_step_ticks, 50);
  assert.equal(chs[0].hotkeys.inc, "ArrowUp");
  assert.equal(chs[0].hotkeys.dec, "ArrowDown");
  assert.equal(chs[0].hotkeys.bad, undefined);
  assert.equal(ALLOWED_HOTKEYS.has("ArrowUp"), true);
  assert.equal(ALLOWED_HOTKEYS.has("KeyW"), true);
  assert.equal(formatKeyShort("ArrowUp"), "↑");
  assert.equal(formatKeyShort("ArrowDown"), "↓");
  assert.equal(formatKeyShort("ArrowLeft"), "←");
  assert.equal(formatKeyShort("ArrowRight"), "→");
  assert.equal(formatKeyShort("KeyW"), "W");
  assert.equal(clampChannelTicks(chs[0], 124), 120);
  assert.equal(isAllZeroRateTarget(chs, { vx: 0 }), true);
  assert.match(
    formatSkillWarnings({ experimental: true, warnings: ["Keep clear"] }),
    /Experimental.*Keep clear/,
  );
  assert.match(
    formatSkillWarnings({ experimental: true, warnings: [{ id: "w1", text: "Ensure 2m clear area" }] }),
    /Experimental.*Ensure 2m clear area/,
  );

  // Verify pure deriveSkillControlState across idle, active, holding-switch, and E-stop states.
  const livePerms = deriveSnapshotPermissions({ core_connected: true, stale: false });
  const estopPerms = deriveSnapshotPermissions({
    core_connected: true,
    stale: false,
    safety: { estop_latched: true },
  });
  const idleState = deriveSkillControlState({
    permissions: livePerms,
    activeExecution: null,
    hasCatalog: true,
    readyOff: true,
    selectedId: "quadrupedal_walk",
    supportsStop: true,
    requestInFlight: false,
    hasPrepareUrl: true,
    motionMode: "standby",
  });
  assert.equal(idleState.startHidden, false);
  assert.equal(idleState.startDisabled, false);
  assert.equal(idleState.startLabel, "Start");
  assert.equal(idleState.cancelHidden, true);
  assert.equal(idleState.prepareHidden, false);
  assert.equal(idleState.prepareDisabled, false);
  assert.equal(idleState.phaseLabel, "Standby");
  assert.equal(idleState.phaseState, "idle");

  const switchState = deriveSkillControlState({
    permissions: livePerms,
    activeExecution: { skill_id: "bipedal_to_quadrupedal", state: "completed" },
    hasCatalog: true,
    readyOff: false,
    selectedId: "quadrupedal_walk",
    supportsStop: true,
    requestInFlight: false,
    hasPrepareUrl: true,
    motionMode: "policy",
  });
  assert.equal(switchState.startHidden, false);
  assert.equal(switchState.startDisabled, false);
  assert.equal(switchState.startLabel, "Switch");
  assert.equal(switchState.prepareHidden, false);
  assert.equal(switchState.prepareDisabled, false);
  assert.equal(switchState.phaseLabel, "Completed");

  const estopState = deriveSkillControlState({
    permissions: estopPerms,
    activeExecution: { skill_id: "quadrupedal_walk", state: "active" },
    hasCatalog: true,
    readyOff: false,
    selectedId: "quadrupedal_walk",
    supportsStop: true,
    requestInFlight: false,
    hasPrepareUrl: true,
    motionMode: "policy",
  });
  assert.equal(estopState.startDisabled, true);
  assert.equal(estopState.stopDisabled, true);
  assert.equal(estopState.prepareDisabled, true);
  assert.equal(estopState.slidersEnabled, false);
  assert.equal(estopState.phaseLabel, "E-Stop");

  assert.deepEqual(MEDIA_STREAM_KEYS, [
    "web_preview",
    "ai_vision",
    "recorder",
    "mic_enabled",
    "speaker_enabled",
  ]);
  const voiceCatalog = [
    {
      skill_id: "quadrupedal_walk",
      display_name: "Quadrupedal Walk",
      interface: {
        channels: [
          {
            id: "vx",
            label: "Forward Speed",
            unit: "m/s",
            scale_exp: -3,
            min_ticks: -500,
            max_ticks: 500,
            origin_ticks: 0,
            step_ticks: 10,
            dynamics: "rate",
          },
        ],
      },
    },
  ];
  assert.equal(formatVoiceAction("emergency_stop", { kind: "emergency_stop" }), "Emergency stop");
  assert.equal(
    formatVoiceAction("skill_start", { kind: "skill_start", skill_id: "quadrupedal_walk" }, voiceCatalog),
    "Start Quadrupedal Walk",
  );
  assert.equal(
    formatVoiceAction(
      "skill_set_input",
      { kind: "skill_set_input", skill_id: "quadrupedal_walk", channels: { vx: 250 } },
      voiceCatalog,
    ),
    "Skill input (Forward Speed = 0.250 m/s)",
  );
  assert.equal(
    formatVoiceAction("gimbal_control", {
      kind: "gimbal_control",
      action: "move",
      targets_deg: { pan: 15, tilt: -5.5 },
    }),
    "Gimbal move (pan: 15.0°, tilt: -5.5°)",
  );
  assert.equal(
    formatVoiceAction("motor_control", {
      kind: "motor_control",
      action: "move",
      targets_deg: { left_knee_joint: 24.1 },
    }),
    "Motor move (left knee joint: 24.1°)",
  );
  assert.equal(
    formatVoiceAction("motor_control", { kind: "motor_control", action: "release" }),
    "Release motor torque",
  );
  assert.equal(formatMotionPhase("hold_settled"), "Holding");
  assert.equal(formatMotionPhase("stopping"), "Stopping");
  assert.equal(formatMotionPhase("completed"), "Completed");
  assert.equal(formatTerminationReason("safety_fault"), "Safety fault");
  assert.equal(formatTerminationReason("inference_missed"), "Inference missed");
  assert.equal(formatTerminationReason("operator_cancelled"), "Torque released");
  assert.equal(formatDigestHex([0x92, 0x1d, 0xc4, 0x0a]), "921dc40a");
  assert.equal(formatDigestHex("921dc40a"), "921dc40a");
});

test("Zero-hardcode MuJoCo visual contact overlay and RingSeries oscilloscope math", () => {
  assert.equal(extractContactVisualParams(null), null);
  assert.equal(extractContactVisualParams({ stat: { meansize: 0 } }), null);
  const vis = makeFixtureWorldScene().visual;
  const params = extractContactVisualParams(vis);
  assert.ok(params);
  assert.ok(Math.abs(params.size - 0.1 * 0.0665) < 1e-12);
  assert.deepEqual(params.rgba, [0.9, 0.6, 0.2, 1.0]);

  const stubTHREE = makeStubThree();
  const rootFailClosed = new stubTHREE.Group();
  const emptyOverlay = createContactOverlay(stubTHREE, rootFailClosed, null);
  assert.equal(emptyOverlay.hasVisualParams(), false);
  emptyOverlay.update([[0, 0, 0, 0, 0, 1, 5]]);
  assert.equal(rootFailClosed.children[0].visible, false);

  const root = new stubTHREE.Group();
  const overlay = createContactOverlay(stubTHREE, root, vis);
  assert.equal(overlay.hasVisualParams(), true);
  // Dynamically grows beyond 64 contacts with zero hardcoded cap
  const many = Array.from({ length: 80 }, (_, i) => [i * 0.01, 0, 0, 0, 0, 1, 10]);
  overlay.update(many);
  assert.ok(overlay.getCapacity() >= 80);
  assert.equal(root.children[0].visible, true);

  const series = new RingSeries(32);
  for (let i = 0; i < 40; i++) {
    series.push(i * 0.02, Math.sin(i * 0.1));
  }
  assert.equal(series.len, 32);
  series.ensureCapacity(64);
  assert.equal(series.capacity, 64);
  assert.equal(series.len, 32);
  assert.ok(Number.isFinite(series.sampleAt(39 * 0.02)));
  const b = computeNiceBounds(0.1, 0.1, 0.2);
  assert.ok(b.hi - b.lo > 0.2);
  const ticks = computeNiceTicks(-1.2, 1.2, 5);
  assert.ok(ticks.includes(0) && ticks.length >= 3);

  const store = new TelemetryStore();
  store.ingestSnapshot(
    {
      sample_ns: 1_000_000_000,
      topology: {
        control_hz: 50,
        gimbal_axes: [{ role: "yaw", name: "head_yaw_joint", min_rad: -0.5, max_rad: 0.5 }],
      },
      joints: [
        {
          name: "right_hip_pitch_joint",
          position_rad: 0.25,
          velocity_rad_per_s: 0.1,
          valid: true,
          min_rad: -1,
          max_rad: 1,
        },
      ],
      gimbal: { position_rad: [0.1], valid_mask: 0b001, stale: false, stopped: false },
      imu: { valid: true, angular_velocity_rad_per_s: [0.01, -0.02, 0.03], projected_gravity: [0, 0, -1] },
    },
    ["right_hip_pitch_joint"],
  );
  assert.ok(store.series.has("joint:right_hip_pitch_joint:pos"));
  assert.ok(store.series.has("joint:right_hip_pitch_joint:vel"));
  assert.ok(store.series.has("gimbal:yaw"));
  assert.equal(store.meta.get("gimbal:yaw").fullLabel, "head_yaw_joint");
  assert.equal(store.meta.get("gimbal:yaw").label, "head yaw");
  assert.doesNotMatch(store.meta.get("gimbal:yaw").label, /gimbal|·/i);
  assert.ok(store.series.has("imu:gyro_x"));
  assert.ok(store.series.has("imu:grav_z"));
  const csv = buildTimeSeriesCsv(
    [{ id: "joint:right_hip_pitch_joint:pos", series: store.series.get("joint:right_hip_pitch_joint:pos") }],
    0,
    2,
  );
  assert.match(csv, /time_s,joint:right_hip_pitch_joint:pos/);
  assert.match(csv, /14\.323945/);

  // Verify control.js and telemetry-scope.js wire unified active-axis signal switching without redundant prefixes
  const ctrlSrc = readFileSync(new URL("../robot-app/web/js/control.js", import.meta.url), "utf8");
  assert.doesNotMatch(ctrlSrc, /formatRoleLabel/, "must not prepend redundant role prefixes to gimbal joint names");
  assert.match(ctrlSrc, /focusGimbalAxis\(spec/, "selecting a head gimbal axis must focus its telemetry curve");
  assert.match(ctrlSrc, /focusBodyAxis\(info\.name/, "selecting a body joint must focus its telemetry curve");
  assert.match(ctrlSrc, /bodySender\.send\(/, "body slider input must stream live updates at 0 ms");
  assert.match(ctrlSrc, /gimbalSender\.send\(/, "gimbal slider input must stream live updates at 0 ms");
  const scopeSrc = readFileSync(new URL("../robot-app/web/js/telemetry-scope.js", import.meta.url), "utf8");
  assert.match(scopeSrc, /getActiveSignalId/, "scope must track unified active body/gimbal signal");
  assert.doesNotMatch(scopeSrc, /data-scope-window/, "must not retain toy 5s/10s/30s presets");
});

test("Behavioral DOM: gimbal axis switch updates telemetry curve, raw joint names have no Roll prefix, and scope collapses", async () => {
  const ids = [
    "emergency-stop",
    "jog-joint",
    "jog-range",
    "jog-position",
    "jog-value",
    "jog-motor-details",
    "release-current",
    "control-status",
    "gimbal-acquire",
    "gimbal-home",
    "gimbal-calibrate",
    "gimbal-stop",
    "gimbal-axis",
    "gimbal-axis-details",
    "gimbal-position",
    "gimbal-value",
    "gimbal-range",
    "observation-gimbal-state",
    "system-health-pill",
    "system-summary",
    "observation-status",
    "observation-count",
    "observation-axes-summary",
    "observation-joints",
    "scope-canvas",
    "scope-card",
    "scope-body",
    "scope-collapse",
    "scope-pause",
    "scope-autoy",
    "scope-zoom-in",
    "scope-zoom-out",
    "scope-fit",
    "scope-clear",
    "scope-csv",
    "scope-resize",
    "scope-tooltip",
    "scope-legend",
    "scope-signals-dropdown",
    "scope-signals-summary",
    "scope-signals-filter",
    "scope-signals-list",
  ];
  const posted = [];
  const harness = installMockDom(
    ids.map((id) => [id, id.includes("canvas") ? "canvas" : "div"]),
    async (url, opts = {}) => {
      posted.push({
        url: String(url),
        method: opts.method || "GET",
        body: opts.body ? JSON.parse(opts.body) : null,
      });
      return { ok: true, status: 200, headers: new Headers(), json: async () => ({ ok: true }) };
    },
  );
  const { byId } = harness;
  const { initControlPanel } = await import("../robot-app/web/js/control.js");
  const { startAdaptiveEventStream } = await import("../robot-app/web/js/stream.js");
  initControlPanel();
  const stream = startAdaptiveEventStream("/api/events");

  try {
    const snap = {
      event_seq: 1,
      sample_ns: 2_000_000_000,
      stale: false,
      safety: { estop_latched: false, estop_epoch: 0 },
      topology: {
        control_hz: 50,
        gimbal_axis_joints: ["head_yaw_joint", "head_pitch_joint", "head_roll_joint"],
        gimbal_axes: [
          { role: "yaw", name: "head_yaw_joint", min_rad: -0.5236, max_rad: 0.5236 },
          { role: "pitch", name: "head_pitch_joint", min_rad: -0.2618, max_rad: 0.3491 },
          { role: "roll", name: "head_roll_joint", min_rad: -0.2618, max_rad: 0.2618 },
        ],
      },
      joints: [
        {
          name: "right_shoulder_pitch_joint",
          position_rad: -0.07,
          velocity_rad_per_s: 0.0,
          valid: true,
          min_rad: -3.14,
          max_rad: 3.14,
        },
        {
          name: "left_knee_joint",
          position_rad: 0.42,
          velocity_rad_per_s: 0.0,
          valid: true,
          min_rad: -2.0,
          max_rad: 2.0,
        },
      ],
      gimbal: {
        position_rad: [0.05, 0.1, -0.08],
        valid_mask: 0b111,
        axis_modes: ["measured", "measured", "measured"],
        sample_ns: 2_000_000_000,
        stale: false,
        stopped: false,
        commands: { can_home: true, can_calibrate: true, can_move: true, can_stop: true },
      },
      imu: { valid: true, angular_velocity_rad_per_s: [0, 0, 0], projected_gravity: [0, 0, -1] },
    };
    const lastEs = harness.getLastEventSource();
    lastEs.handlers.get("snapshot")({ data: JSON.stringify(snap) });
    // Push a second sample 1s later so time-series has a span for Box Zoom
    lastEs.handlers.get("snapshot")({
      data: JSON.stringify({ ...snap, event_seq: 2, sample_ns: 3_000_000_000 }),
    });

    // 1. Head gimbal dropdown shows clean SSOT joint names with ZERO redundant "Yaw · " / "Roll · " prefix
    const gimbalOpts = byId.get("gimbal-axis").children.map((o) => o.textContent);
    assert.deepEqual(gimbalOpts, ["head_yaw_joint", "head_pitch_joint", "head_roll_joint"]);

    // 2. Initial telemetry curve follows default body joint
    const legendIds = () => byId.get("scope-legend").children.map((c) => c.dataset.traceId);
    assert.deepEqual(legendIds(), ["joint:right_shoulder_pitch_joint:pos"]);

    // 3. Focusing Head gimbal dropdown (even when default index "0" is already selected) switches curve to gimbal:yaw
    byId.get("gimbal-axis").dispatch("focus");
    assert.deepEqual(legendIds(), ["gimbal:yaw"]);

    // 4. Selecting head_roll_joint in Head gimbal IMMEDIATELY switches the Telemetry curve & axis highlight!
    byId.get("gimbal-axis").value = "2";
    byId.get("gimbal-axis").dispatch("change");
    assert.deepEqual(legendIds(), ["gimbal:roll"]);
    assert.equal(byId.get("gimbal-range").textContent, "-15.0° to 15.0°");
    const rollRow = byId
      .get("observation-joints")
      .children.find((li) => li.dataset.joint === "head_roll_joint");
    assert.equal(rollRow.dataset.selected, "true");
    assert.match(rollRow.lastElementChild.textContent, /°$/);

    // 5. Selecting left_knee_joint in Body joints IMMEDIATELY switches Telemetry curve back to body joint!
    byId.get("jog-joint").value = "left_knee_joint";
    byId.get("jog-joint").dispatch("change");
    assert.deepEqual(legendIds(), ["joint:left_knee_joint:pos"]);

    // 6. Collapse Telemetry -> clicking a gimbal row in All axes auto-expands Telemetry and switches to that axis
    byId.get("scope-collapse").dispatch("click");
    assert.equal(byId.get("scope-body").hidden, true);
    assert.equal(byId.get("scope-collapse").textContent, "Show");
    const pitchRow = byId
      .get("observation-joints")
      .children.find((li) => li.dataset.joint === "head_pitch_joint");
    pitchRow.dispatch("click");
    assert.equal(byId.get("scope-body").hidden, false);
    assert.equal(byId.get("gimbal-axis").value, "1");
    assert.deepEqual(legendIds(), ["gimbal:pitch"]);

    // 7. Live slider input streams immediately (before pointer-up/change) for BOTH Body & Head Gimbal
    byId.get("jog-position").value = "31.5";
    byId.get("jog-position").dispatch("input");
    byId.get("gimbal-position").value = "7.5";
    byId.get("gimbal-position").dispatch("input");
    await waitForCondition(
      () =>
        posted.some((p) => p.url === "/api/control/manual/jog") &&
        posted.some((p) => p.url === "/api/control/gimbal"),
      "live jog and gimbal slider POSTs",
    );
    const jogReq = posted.find((p) => p.url === "/api/control/manual/jog");
    const gimbalReq = posted.find((p) => p.url === "/api/control/gimbal");
    assert.ok(jogReq, "body slider input must stream POST /api/control/manual/jog live");
    assert.equal(jogReq.body.joint, "left_knee_joint");
    assert.ok(
      Math.abs(jogReq.body.target_rad - (31.5 * Math.PI) / 180) < 1e-9,
      "body slider in degrees must convert to SI target_rad at HTTP boundary",
    );
    assert.ok(gimbalReq, "gimbal slider input must stream POST /api/control/gimbal live");
    assert.equal(gimbalReq.body.cmd, "move");
    assert.deepEqual(gimbalReq.body.targets_deg, { pitch: 7.5 });

    // 8. Multi-signal picker overlays 2 curves simultaneously and × removes one cleanly
    const cbs = byId.get("scope-signals-list").querySelectorAll('input[type="checkbox"]');
    const imuCb = cbs.find((c) => c.value === "imu:gyro_x");
    assert.ok(imuCb);
    imuCb.checked = true;
    imuCb.dispatch("change");
    assert.deepEqual(legendIds(), ["gimbal:pitch", "imu:gyro_x"]);
    const unpinBtn = byId.get("scope-legend").children[1].querySelector(".scope-unpin");
    assert.ok(unpinBtn);
    unpinBtn.dispatch("click");
    assert.deepEqual(legendIds(), ["gimbal:pitch"]);

    // 9. Shift+drag Box Zoom disables Auto Y & Live, and Fit restores both
    const cvs = byId.get("scope-canvas");
    cvs.dispatch("pointerdown", { button: 0, pointerId: 1, shiftKey: true, clientX: 80, clientY: 30 });
    cvs.dispatch("pointermove", { button: 0, pointerId: 1, shiftKey: true, clientX: 200, clientY: 120 });
    cvs.dispatch("pointerup", { button: 0, pointerId: 1, shiftKey: true, clientX: 200, clientY: 120 });
    assert.equal(byId.get("scope-pause").textContent, "Paused");
    assert.equal(byId.get("scope-autoy").getAttribute("aria-pressed"), "false");
    byId.get("scope-fit").dispatch("click");
    assert.equal(byId.get("scope-pause").textContent, "Live");
    assert.equal(byId.get("scope-autoy").getAttribute("aria-pressed"), "true");
  } finally {
    stream.stop();
    harness.cleanup();
  }
});

test("Behavioral DOM: Isomorphic Skill panel + Layer-3 Reset sim toolbar preserve selection, allow powered Switch, and reset full sim in 1 click", async () => {
  const skillIds = [
    "view-tools",
    "robot-status",
    "skill-panel",
    "skill-select",
    "skill-experimental-note",
    "skill-phase-pill",
    "skill-start",
    "skill-stop",
    "skill-cancel",
    "pose-prepare",
    "skill-status",
    "skill-error",
    "skill-input",
    "skill-input-channels",
    "skill-input-keys",
    "skill-input-status",
    "skill-input-zero",
  ];
  const catalogPayload = {
    ok: true,
    skills: [
      {
        skill_id: "bipedal_to_quadrupedal",
        display_name: "Bipedal to Quadrupedal Transition",
        experimental: false,
        warnings: [],
        interface: { execution_model: "finite_program", channels: [] },
      },
      {
        skill_id: "quadrupedal_walk",
        display_name: "Quadrupedal Walk",
        experimental: false,
        warnings: [],
        interface: {
          execution_model: "continuous_interactive",
          channels: [
            {
              id: "vx",
              label: "Forward Speed",
              unit: "m/s",
              dynamics: "rate",
              scale_exp: -3,
              min_ticks: -300,
              max_ticks: 300,
              origin_ticks: 0,
              default_ticks: 100,
              step_ticks: 10,
              ui_step_ticks: 50,
            },
          ],
        },
      },
    ],
  };

  let rejectNextStart = false;
  const requests = [];
  const harness = installMockDom(
    skillIds.map((id) => [
      id,
      id === "skill-select" ? "select" : id === "view-tools" ? "div" : "button",
    ]),
    async (url, opts = {}) => {
      const path = String(url);
      const method = opts.method || "GET";
      const body = opts.body ? JSON.parse(opts.body) : null;
      requests.push({ path, method, body });
      if (path === "/api/skills/catalog") {
        return { ok: true, status: 200, headers: new Headers(), json: async () => catalogPayload };
      }
      if (path === "/api/skills/start" && rejectNextStart) {
        rejectNextStart = false;
        return {
          ok: false,
          status: 409,
          headers: new Headers(),
          json: async () => ({
            ok: false,
            error: "current robot posture does not match skill entry pose",
          }),
        };
      }
      return { ok: true, status: 200, headers: new Headers(), json: async () => ({ ok: true }) };
    },
  );
  const { byId } = harness;
  byId.get("pose-prepare").dataset.prepareUrl = "/api/skills/prepare-pose";
  const { initSkillPanel } = await import("../robot-app/web/js/skill.js");
  const { startAdaptiveEventStream } = await import("../robot-app/web/js/stream.js");
  const skillPanel = initSkillPanel();
  const simReset = createSimResetController({ status: byId.get("robot-status") });
  const stream = startAdaptiveEventStream("/api/events");

  try {
    await waitForCondition(
      () => byId.get("skill-select").children.length === 2,
      "skill catalog options populated",
    );
    const lastEs = harness.getLastEventSource();
    assert.ok(simReset.button, "Layer-3 Reset sim button injected into .view-tools");
    assert.equal(simReset.button.id, "sim-reset");
    assert.equal(simReset.button.textContent, "Reset sim");

    // 1. Active B2Q: Prepare pose & Reset sim MUST stay visible & enabled, dropdown MUST stay enabled
    const activeB2qSnap = {
      event_seq: 1,
      ready_off: false,
      motion_mode: "policy",
      motion_phase: "active",
      safety: { estop_latched: false },
      active_skill: { skill_id: "bipedal_to_quadrupedal", generation: 10, state: "active" },
    };
    lastEs.handlers.get("snapshot")({ data: JSON.stringify(activeB2qSnap) });
    simReset.update(activeB2qSnap);
    assert.equal(byId.get("pose-prepare").hidden, false, "Prepare pose must stay visible when Active");
    assert.equal(byId.get("pose-prepare").disabled, false, "Prepare pose must remain clickable when Active");
    assert.equal(simReset.button.disabled, false, "Reset sim must remain clickable when Active");
    assert.equal(byId.get("skill-select").disabled, false, "Skill selector must NOT lock when Active");
    assert.equal(byId.get("skill-cancel").textContent, "Release torque");

    // 2. B2Q completes into Holding stance -> user switches selector to Quadrupedal Walk
    lastEs.handlers.get("snapshot")({
      data: JSON.stringify({
        event_seq: 2,
        ready_off: false,
        motion_mode: "policy",
        motion_phase: "completed",
        safety: { estop_latched: false },
        active_skill: { skill_id: "bipedal_to_quadrupedal", generation: 10, state: "completed" },
      }),
    });
    byId.get("skill-select").value = "quadrupedal_walk";
    await byId.get("skill-select").dispatch("change");
    // Next 50Hz SSE snapshot for same execution_id MUST NOT overwrite user's choice!
    lastEs.handlers.get("snapshot")({
      data: JSON.stringify({
        event_seq: 3,
        ready_off: false,
        motion_mode: "policy",
        motion_phase: "completed",
        safety: { estop_latched: false },
        active_skill: { skill_id: "bipedal_to_quadrupedal", generation: 10, state: "completed" },
      }),
    });
    assert.equal(
      byId.get("skill-select").value,
      "quadrupedal_walk",
      "SSE must not overwrite user dropdown choice",
    );
    assert.equal(byId.get("skill-start").hidden, false, "Switch button must be visible while Holding");
    assert.equal(
      byId.get("skill-start").disabled,
      false,
      "Switch button must NOT be blocked by Release torque",
    );
    assert.equal(byId.get("skill-start").textContent, "Switch");

    // 3. Rejected Switch surfaces ephemeral error in #skill-error without masking live SSE #skill-status
    rejectNextStart = true;
    await byId.get("skill-start").dispatch("click");
    lastEs.handlers.get("snapshot")({
      data: JSON.stringify({
        event_seq: 4,
        ready_off: false,
        motion_mode: "policy",
        motion_phase: "completed",
        safety: { estop_latched: false },
        active_skill: { skill_id: "bipedal_to_quadrupedal", generation: 10, state: "completed" },
      }),
    });
    assert.match(byId.get("skill-error").textContent, /entry pose/);
    assert.equal(byId.get("skill-error").dataset.tone, "error");
    assert.match(byId.get("skill-status").textContent, /Completed · Holding/);

    // 4. Successful Switch sends POST /api/skills/start with quadrupedal_walk directly (no Cancel!)
    await byId.get("skill-start").dispatch("click");
    const startPosts = requests.filter((r) => r.path === "/api/skills/start");
    assert.equal(startPosts.at(-1).body.skill_id, "quadrupedal_walk");

    // 5. Clicking Reset sim while Active works in 1 click, targets selected skill, updates HUD, and NEVER suppresses genuine exit termination status
    const activeWalkSnap = {
      event_seq: 5,
      ready_off: false,
      motion_mode: "policy",
      motion_phase: "active",
      safety: { estop_latched: false },
      active_skill: { skill_id: "quadrupedal_walk", generation: 11, state: "active" },
    };
    lastEs.handlers.get("snapshot")({ data: JSON.stringify(activeWalkSnap) });
    simReset.update(activeWalkSnap);
    await simReset.button.dispatch("click");
    assert.equal(requests.at(-1).path, "/api/simulation/reset-pose");
    assert.equal(requests.at(-1).body.preset_id, "quadrupedal_walk");
    assert.equal(byId.get("robot-status").textContent, "Simulation reset · Quadrupedal Walk");

    // 6. E-Stop immediately disables Reset sim
    simReset.update({ ...activeWalkSnap, safety: { estop_latched: true } });
    assert.equal(simReset.button.disabled, true, "E-Stop must disable Reset sim");
    simReset.update(activeWalkSnap);
    assert.equal(simReset.button.disabled, false);

    lastEs.handlers.get("snapshot")({
      data: JSON.stringify({
        event_seq: 6,
        ready_off: true,
        motion_mode: "standby",
        motion_phase: "idle",
        termination_reason: "operator_cancelled",
        safety: { estop_latched: false },
        active_skill: null,
      }),
    });
    assert.equal(byId.get("skill-status").textContent, "Quadrupedal Walk · Torque released");
  } finally {
    simReset.stop();
    skillPanel?.stop();
    stream.stop();
    harness.cleanup();
  }
});

test("Wave 0-2 SSOT: unified connection status, PWM command-only gimbal validity, and shared RAD_TO_DEG", () => {
  assert.ok(Math.abs(RAD_TO_DEG - 180 / Math.PI) < 1e-12);
  assert.deepEqual(resolveConnectionState(null), {
    state: "unavailable",
    label: "Offline",
    title: "Offline",
  });
  assert.deepEqual(resolveConnectionState({ core_connected: false, stale: false }), {
    state: "unavailable",
    label: "Offline",
    title: "Offline",
  });
  assert.deepEqual(resolveConnectionState({ core_connected: true, stale: true }), {
    state: "stale",
    label: "Stale",
    title: "Telemetry stale",
  });
  assert.deepEqual(resolveConnectionState({ core_connected: true, stale: false }), {
    state: "available",
    label: "Connected",
    title: "Connected",
  });

  // TelemetryStore must not plot a command-only PWM pitch axis (valid_mask bit 1 == 0) as measured.
  const store = new TelemetryStore();
  store.ingestSnapshot(
    {
      sample_ns: 2_000_000_000,
      topology: {
        control_hz: 50,
        gimbal_axes: [
          { role: "yaw", name: "head_yaw_joint", min_rad: -0.5, max_rad: 0.5 },
          { role: "pitch", name: "head_pitch_joint", min_rad: -0.3, max_rad: 0.3 },
        ],
      },
      joints: [],
      gimbal: {
        position_rad: [0.2, 0.0, 0.0],
        commanded_rad: [0.2, 0.15, 0.0],
        valid_mask: 0b001,
        axis_modes: ["measured", "command_only", "unknown"],
        stopped: false,
      },
    },
    [],
  );
  assert.ok(store.series.has("gimbal:yaw"), "measured yaw axis must be plotted");
  assert.equal(
    store.series.has("gimbal:pitch"),
    false,
    "command-only PWM pitch must NOT be plotted as measured",
  );
});

test("Part B.1 & B.3: 0 ms leading-edge coalescing sender, zero snap-back settle guard, and 16 ms 3D pose interp", async () => {
  // 1. 0 ms leading-edge dispatch + single-flight coalescing without timer starvation.
  const dispatched = [];
  let releaseFirst;
  const firstGate = new Promise((resolve) => {
    releaseFirst = resolve;
  });
  const sender = createCoalescedSender(async (val) => {
    dispatched.push(val);
    if (val === 0.1) await firstGate;
  });

  // First event must dispatch SYNCHRONOUSLY at t = 0 (no 30 ms trailing debounce!).
  const p = sender.send(0.1);
  assert.deepEqual(dispatched, [0.1], "first input must dispatch immediately at t = 0");
  assert.equal(sender.isBusy(), true);

  // Rapid continuous drag bursts while in-flight coalesce to ONLY the latest value.
  sender.send(0.2);
  sender.send(0.3);
  sender.send(0.4);
  sender.send(0.65);
  assert.deepEqual(dispatched, [0.1], "must not pile up concurrent requests while in-flight");

  releaseFirst();
  await p;
  assert.deepEqual(dispatched, [0.1, 0.65], "must flush final coalesced value immediately on settle");
  assert.equal(sender.isBusy(), false);

  // 2. Anti-snap-back settle guard holds slider across pointer-up until telemetry converges or expires.
  let fakeNow = 1000;
  const guard = createSliderSettleGuard({
    settleWindowMs: 250,
    epsilon: 0.02,
    nowFn: () => fakeNow,
  });
  guard.beginDrag();
  guard.recordCommand("left_knee_joint", 0.65);
  assert.equal(guard.shouldHold("left_knee_joint", 0.1, false), true, "hold while dragging");
  guard.endDrag();
  // Pointer released at t=1000, stale pre-move SSE 0.10 arrives at t=1050 -> MUST hold (no snap-back!).
  fakeNow = 1050;
  assert.equal(
    guard.shouldHold("left_knee_joint", 0.1, false),
    true,
    "must hold slider on stale SSE right after pointer-up",
  );
  // Measured telemetry converges to 0.64 (within 0.02 epsilon) -> immediately releases hold!
  assert.equal(
    guard.shouldHold("left_knee_joint", 0.64, false),
    false,
    "must release hold immediately once motor telemetry converges",
  );
  // Keyboard arrow tap (no pointerdown) also protects against stale SSE until settle window expires.
  guard.recordCommand("left_knee_joint", 0.75);
  fakeNow = 1200;
  assert.equal(guard.shouldHold("left_knee_joint", 0.64, false), true);
  fakeNow = 1400;
  assert.equal(guard.shouldHold("left_knee_joint", 0.64, false), false, "hold expires cleanly after window");

  // 3. Part B.3: WorldPoseInterpolator reaches 100% exact target within 1 single 16 ms frame (0 tail lag).
  const interp = new WorldPoseInterpolator(3, 16);
  interp.ingest({
    worldEpoch: 1,
    frameSeq: 1,
    nowMs: 100,
    bodyPosesFlat: [0, 0, 0.5, 1, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0],
  });
  interp.ingest({
    worldEpoch: 1,
    frameSeq: 2,
    nowMs: 116,
    bodyPosesFlat: [0, 0, 0.5, 1, 0, 0, 0, 1.0, 0, 0, 1, 0, 0, 0],
  });
  interp.step(8);
  assert.ok(
    Math.abs(interp.currentPoses[2].pos[0] - 0.5) < 1e-5,
    `120Hz half-frame should interpolate cleanly to 0.5, got ${interp.currentPoses[2].pos[0]}`,
  );
  interp.step(8);
  assert.equal(
    interp.currentPoses[2].pos[0],
    1.0,
    "must reach exact 100% target within 16 ms with zero exponential tail lag",
  );
});

test("R1-OB-01, R1-X07, R1-OB-06, R1-OB-07: command-only gimbal preservation, independent staleness, valid_mask, and voice fail-closed", () => {
  // 1. R1-OB-01: command_only PWM pitch preserved (never 0), unknown axis stays null (never 0).
  const gimbalSnap = {
    position_rad: [0.1, 0.0, 0.0],
    commanded_rad: [0.1, 0.35, 0.0],
    valid_mask: 0b001,
    axis_modes: ["measured", "command_only", "unknown"],
    sample_ns: 5_000_000_000,
    stale: false,
    stopped: false,
  };
  assert.ok(Math.abs(resolveGimbalAxisTargetDeg(gimbalSnap, 0) - 0.1 * RAD_TO_DEG) < 1e-6);
  assert.ok(
    Math.abs(resolveGimbalAxisTargetDeg(gimbalSnap, 1) - 0.35 * RAD_TO_DEG) < 1e-6,
    "command_only PWM pitch must backfill from commanded_rad, never 0",
  );
  assert.equal(
    resolveGimbalAxisTargetDeg(gimbalSnap, 2),
    null,
    "unknown axis must remain null (never fabricated 0)",
  );

  // Partial-axis move payload only sends the moved axis (backend resolves omitted axes server-side).
  const partialMove = buildGimbalMovePayload(
    [
      { role: "yaw", name: "head_yaw_joint" },
      { role: "pitch", name: "head_pitch_joint" },
      { role: "roll", name: "head_roll_joint" },
    ],
    { yaw: 12 },
    4,
  );
  assert.equal(partialMove.ok, true);
  assert.deepEqual(partialMove.body, {
    cmd: "move",
    targets_deg: { yaw: 12 },
    expected_gimbal_generation: 4,
  });

  // 2. R1-X07 & R1-OB-06: missing valid_mask is NOT valid; stale gimbal renders "—" and is not plotted.
  assert.equal(isBodyJointValid({ name: "j0", position_rad: 0.0, valid: false }), false);
  assert.equal(isBodyJointValid({ name: "j0", position_rad: 0.0 }), false);
  assert.equal(isBodyJointValid({ name: "j0", position_rad: 0.2, valid: true }), true);
  assert.equal(isGimbalAxisMeasured({ position_rad: [0.1, 0, 0] }, 0), false, "missing valid_mask must be invalid");
  const staleGimbal = { ...gimbalSnap, valid_mask: 0b111, stale: true };
  assert.equal(isGimbalAxisMeasured(staleGimbal, 0), false);
  assert.equal(formatGimbalAxisReadout(staleGimbal, 0), "—");

  const store = new TelemetryStore();
  store.ingestSnapshot(
    {
      sample_ns: 3_000_000_000,
      topology: {
        control_hz: 50,
        gimbal_axes: [{ role: "yaw", name: "head_yaw_joint", min_rad: -0.5, max_rad: 0.5 }],
      },
      joints: [
        { name: "j0", position_rad: 0.0, velocity_rad_per_s: 0.0, valid: false },
        { name: "j1", position_rad: 0.5, velocity_rad_per_s: 0.1, valid: true },
      ],
      gimbal: { position_rad: [0.2], valid_mask: 0b001, sample_ns: 1_000_000_000, stale: true },
    },
    ["j0", "j1"],
  );
  assert.equal(store.series.get("joint:j0:pos").len, 0, "invalid body joint must NOT push 0 into TelemetryStore");
  assert.equal(store.series.get("joint:j1:pos").len, 1);
  assert.equal(store.series.has("gimbal:yaw"), false, "stale gimbal must NOT push into TelemetryStore");

  // 3. R1-OB-06: robot-view uses real URDF+STL SSOT with ZERO hardcoded fake cartoon fallback.
  const robotViewSrc = readFileSync(new URL("../robot-app/web/js/robot-view.js", import.meta.url), "utf8");
  assert.match(robotViewSrc, /3D model not configured/);
  assert.doesNotMatch(robotViewSrc, /buildHumanoidStructure|buildQuadrupedStructure|Schematic 3D preview/);

  // 4. R1-OB-07: voice audio negotiation fails closed when missing/invalid.
  let phase = "connecting";
  let closed = false;
  let lastNotice = "";
  const vState = {
    ws: { close: () => { closed = true; } },
    micConsent: true,
    negotiatedAudio: null,
  };
  applyVoiceStatusMessage(
    { state: "live" },
    {
      state: vState,
      audioPlayer: { clear() {} },
      micCapturer: { start() { throw new Error("must not start mic without negotiated audio"); }, stop() {} },
      setPhase: (p) => { phase = p; },
      setVoiceStatus: () => {},
      onErrorNotice: (m) => { lastNotice = m; },
    },
  );
  assert.equal(phase, "offline", "live status without audio negotiation must fail closed");
  assert.equal(closed, true);
  assert.match(lastNotice, /audio configuration/i);

  // 5. v0.6.0: structured msg.tone replaces regex guessing, and barge_in_stop_audio clears playback.
  const recordedStatuses = [];
  let audioCleared = 0;
  const vHandlers = createVoiceMessageHandlers(
    {},
    {
      state: { ...vState, assistantBuffer: "", catalog: [] },
      audioPlayer: { clear: () => { audioCleared += 1; } },
      micCapturer: { start() {}, stop() {} },
      setPhase: () => {},
      setVoiceStatus: (msg, tone) => recordedStatuses.push({ msg, tone }),
      onErrorNotice: (m) => { lastNotice = m; },
    },
  );
  vHandlers.status({ message: "Simulated error word but structured info", tone: "info" });
  vHandlers.status({ message: "Catalog mismatch warning", tone: "warn" });
  vHandlers.status({ message: "Upstream closed cleanly", tone: "error" });
  assert.deepEqual(recordedStatuses, [
    { msg: "Simulated error word but structured info", tone: "info" },
    { msg: "Catalog mismatch warning", tone: "warn" },
    { msg: "Upstream closed cleanly", tone: "error" },
  ]);
  vHandlers.barge_in_stop_audio({});
  assert.equal(audioCleared, 1, "barge_in_stop_audio must immediately clear AudioPlayer queue");

  const captureSrc = readFileSync(new URL("../robot-app/web/voice-capture.js", import.meta.url), "utf8");
  assert.doesNotMatch(captureSrc, /3200/, "voice-capture.js must not hardcode 3200 bytes");
  assert.match(captureSrc, /processorOptions\?\.chunkBytes/);
});

test("Behavioral DOM: R1-OB-01 command-only pitch preserved on yaw drag, unknown roll blocks move, R1-X07 stale gimbal, and Part B.1 zero snap-back", async () => {
  const ids = [
    "emergency-stop",
    "jog-joint",
    "jog-range",
    "jog-position",
    "jog-value",
    "jog-motor-details",
    "release-current",
    "control-status",
    "gimbal-acquire",
    "gimbal-home",
    "gimbal-calibrate",
    "gimbal-stop",
    "gimbal-axis",
    "gimbal-axis-details",
    "gimbal-position",
    "gimbal-value",
    "gimbal-range",
    "observation-gimbal-state",
    "system-health-pill",
    "system-summary",
    "observation-status",
    "observation-count",
    "observation-axes-summary",
    "observation-joints",
  ];
  const posted = [];
  const harness = installMockDom(
    ids.map((id) => [id, "div"]),
    async (url, opts = {}) => {
      posted.push({ url: String(url), body: opts.body ? JSON.parse(opts.body) : null });
      return { ok: true, status: 200, headers: new Headers(), json: async () => ({ ok: true }) };
    },
  );
  const { byId } = harness;
  const { initControlPanel } = await import("../robot-app/web/js/control.js");
  const { startAdaptiveEventStream } = await import("../robot-app/web/js/stream.js");
  initControlPanel();
  const stream = startAdaptiveEventStream("/api/events");

  try {
    const lastEs = harness.getLastEventSource();
    const baseSnap = {
      event_seq: 1,
      sample_ns: 10_000_000_000,
      stale: false,
      safety: { estop_latched: false, estop_epoch: 0 },
      topology: {
        control_hz: 50,
        gimbal_axis_joints: ["head_yaw_joint", "head_pitch_joint", "head_roll_joint"],
        gimbal_axes: [
          { role: "yaw", name: "head_yaw_joint", min_rad: -0.5236, max_rad: 0.5236 },
          { role: "pitch", name: "head_pitch_joint", min_rad: -0.2618, max_rad: 0.3491 },
          { role: "roll", name: "head_roll_joint", min_rad: -0.2618, max_rad: 0.2618 },
        ],
      },
      joints: [
        { name: "left_knee_joint", position_rad: 0.42, velocity_rad_per_s: 0.0, valid: true, min_rad: -2, max_rad: 2 },
      ],
      gimbal: {
        position_rad: [0.1, 0.0, 0.05],
        commanded_rad: [0.1, 0.35, 0.05],
        valid_mask: 0b101,
        axis_modes: ["measured", "command_only", "measured"],
        sample_ns: 10_000_000_000,
        stale: false,
        stopped: false,
        commands: { can_home: true, can_calibrate: true, can_move: true, can_stop: true },
      },
    };
    lastEs.handlers.get("snapshot")({ data: JSON.stringify(baseSnap) });

    // 1. Partial-axis gimbal move sends ONLY moved axis { targets_deg: { yaw: 12.0 } } (backend preserves omitted pitch server-side).
    byId.get("gimbal-axis").value = "0";
    byId.get("gimbal-position").value = "12.0";
    byId.get("gimbal-position").dispatch("input");
    await waitForCondition(() => posted.some((p) => p.url === "/api/control/gimbal"), "gimbal move");
    const moveBody = posted.find((p) => p.url === "/api/control/gimbal").body;
    assert.equal(moveBody.cmd, "move");
    assert.deepEqual(moveBody.targets_deg, { yaw: 12.0 });

    // 2. Part B.1: Pointer-up followed immediately by stale pre-move SSE does NOT snap body slider back!
    const jogSlider = byId.get("jog-position");
    jogSlider.dispatch("pointerdown");
    jogSlider.value = "0.9";
    jogSlider.dispatch("input");
    jogSlider.dispatch("pointerup");
    await waitForCondition(() => posted.some((p) => p.url === "/api/control/manual/jog"), "jog post");
    await new Promise((r) => setTimeout(r, 5));
    lastEs.handlers.get("snapshot")({
      data: JSON.stringify({ ...baseSnap, event_seq: 2, sample_ns: 10_020_000_000 }),
    });
    assert.equal(jogSlider.value, "0.9", "stale pre-move SSE after pointer-up must NOT snap slider back");

    // 3. R1-X07: Independent gimbal.stale marks gimbal pill Stale while body stays Live and blocks move!
    lastEs.handlers.get("snapshot")({
      data: JSON.stringify({
        ...baseSnap,
        event_seq: 3,
        sample_ns: 10_040_000_000,
        gimbal: { ...baseSnap.gimbal, stale: true },
      }),
    });
    assert.equal(byId.get("observation-status").textContent, "50 Hz");
    assert.equal(byId.get("observation-gimbal-state").textContent, "Stale");
    const prevGimbalPosts = posted.filter((p) => p.url === "/api/control/gimbal").length;
    byId.get("gimbal-position").value = "15.0";
    byId.get("gimbal-position").dispatch("input");
    await new Promise((r) => setTimeout(r, 15));
    assert.equal(
      posted.filter((p) => p.url === "/api/control/gimbal").length,
      prevGimbalPosts,
      "stale gimbal telemetry must refuse to POST cmd:move",
    );
    assert.match(byId.get("control-status").textContent, /stale/i);

    // 4. Backend can_move: false blocks cmd:move cleanly with honest status!
    lastEs.handlers.get("snapshot")({
      data: JSON.stringify({
        ...baseSnap,
        event_seq: 4,
        sample_ns: 10_060_000_000,
        gimbal: {
          ...baseSnap.gimbal,
          stale: false,
          commands: { can_home: true, can_calibrate: true, can_move: false, can_stop: true },
        },
      }),
    });
    byId.get("gimbal-position").value = "18.0";
    byId.get("gimbal-position").dispatch("input");
    await new Promise((r) => setTimeout(r, 15));
    assert.equal(
      posted.filter((p) => p.url === "/api/control/gimbal").length,
      prevGimbalPosts,
      "can_move=false must refuse to POST cmd:move",
    );
    assert.match(byId.get("control-status").textContent, /not ready/i);
  } finally {
    stream.stop();
    harness.cleanup();
  }
});

test("Agent v3.1 V14 + R3-OB-08 + R3-OB-09: scrollable timeline, deduplication, E-Stop timeline entry, barge-in epoch, and mic cleanup", async () => {
  const harness = installMockDom(
    [["voice-history", "div"]],
    async () => ({ ok: true, status: 200, headers: new Headers(), json: async () => ({}) }),
  );
  const { byId } = harness;
  const historyEl = byId.get("voice-history");
  historyEl.scrollHeight = 400;
  historyEl.clientHeight = 200;
  historyEl.scrollTop = 200; // near bottom

  try {
    // 1. Deduplicated Sentence-case outcome formatting & ARCH-OBC-11 steps_accepted/steps_submitted!
    assert.equal(formatToolOutcomeText("admitted", "admitted"), "Accepted");
    assert.equal(formatToolOutcomeText("admitted", "completed", { completed: true }), "Completed");
    assert.equal(
      formatToolOutcomeText("rejected", "operator_takeover_superseded", {
        preempted: true,
        reason: "operator_takeover_superseded",
        steps_accepted: 2,
        steps_submitted: 2,
        total_steps: 5,
      }),
      "Interrupted 2/5 (operator took control)",
    );
    assert.equal(
      formatToolOutcomeText("admitted", "admitted", {
        steps_accepted: 3,
        steps_submitted: 3,
        total_steps: 3,
      }),
      "Accepted (3/3 steps)",
    );
    assert.equal(
      formatToolOutcomeText("rejected", "step_failed", {
        steps_accepted: 1,
        steps_submitted: 2,
        total_steps: 4,
      }),
      "Rejected (1/4 accepted, 2 sent)",
    );
    assert.equal(
      formatToolOutcomeText("rejected", "operator_takeover_superseded", {
        preempted: true,
        reason: "operator_takeover_superseded",
        steps_accepted: 2,
        total_steps: 5,
      }),
      "Interrupted 2/5 (operator took control)",
    );
    assert.equal(
      formatVoiceAction("gimbal_control", { kind: "gimbal_control", action: "move", sequence_steps: 5 }, []),
      "Gimbal sequence (5 steps)",
    );
    assert.equal(
      formatVoiceAction("motor_control", { kind: "motor_control", action: "move", sequence_steps: 3 }, []),
      "Motor sequence (3 steps)",
    );

    // 2. Full scrollable timeline accumulates turns without overwriting & honors smart auto-scroll
    const timeline = createVoiceTimeline(historyEl, { maxEntries: 6 });
    let clearedAudio = 0;
    const state = {
      catalog: [],
      assistantBuffer: "",
      localAudioEpoch: 0,
      serverPlaybackEpoch: 0,
      dropAudioUntilNextTurn: false,
      negotiatedAudio: {
        inputSampleRate: 16000,
        outputSampleRate: 24000,
        channels: 1,
        inputChunkBytes: 3200,
      },
      speakerConsent: true,
    };
    const audioPlayer = {
      clear() {
        clearedAudio += 1;
      },
      enqueuePcm16(buf) {
        return !state.dropAudioUntilNextTurn && Boolean(buf);
      },
    };
    const handlers = createVoiceMessageHandlers(
      { historyEl },
      { state, audioPlayer, timeline },
    );

    handlers.transcript_user({ text: "Stand up and look left" });
    handlers.assistant_turn_start({ response_id: "r1", playback_epoch: 1 });
    handlers.transcript_assistant_delta({ delta: "Standing ", response_id: "r1" });
    handlers.transcript_assistant_delta({ delta: "up now.", response_id: "r1" });
    handlers.tool_action({
      response_id: "r1",
      call_id: "c1",
      name: "gimbal_control",
      motion: { kind: "gimbal_control", action: "move", sequence_steps: 5 },
    });
    handlers.tool_outcome({
      response_id: "r1",
      call_id: "c1",
      name: "gimbal_control",
      status: "admitted",
      message: "admitted",
    });

    // User scrolls up to inspect history -> next message must preserve scrollTop!
    historyEl.scrollHeight = 500;
    historyEl.scrollTop = 40;
    handlers.transcript_user({ text: "Emergency stop!" });
    assert.equal(historyEl.scrollTop, 40, "V14: scrolled-up viewport must preserve scroll offset");

    // Agent emergency_stop calls appear cleanly in the Conversation Timeline alongside later outcomes.
    handlers.tool_action({
      response_id: "r2",
      call_id: "c_estop",
      name: "emergency_stop",
      motion: { kind: "emergency_stop" },
    });
    handlers.tool_outcome({
      response_id: "r2",
      call_id: "c_estop",
      name: "emergency_stop",
      status: "dispatched",
      message: "dispatched",
      result: { dispatched: true, hal_confirmed: false },
    });
    handlers.tool_outcome({
      response_id: "r2",
      call_id: "c_late",
      name: "skill_start",
      status: "rejected",
      message: "estop_preempted_turn",
    });

    const entries = timeline.getEntries();
    assert.equal(entries.length, 4);
    assert.equal(entries[0].role, "user");
    assert.equal(entries[0].text, "Stand up and look left");
    assert.equal(entries[1].text, "Standing up now.");
    assert.equal(entries[1].tools[0].label, "Gimbal sequence (5 steps)");
    assert.equal(entries[1].tools[0].outcomeText, "Accepted");
    assert.equal(entries[2].text, "Emergency stop!");
    assert.equal(entries[3].tools[0].label, "Emergency stop");
    assert.equal(entries[3].tools[0].status, "dispatched");
    assert.equal(entries[3].tools[0].outcomeText, "Sent");
    assert.equal(entries[3].tools[1].status, "rejected");
    assert.equal(entries[3].tools[1].outcomeText, "Rejected: interrupted by E-Stop");

    // Eviction cap enforcement
    for (let i = 0; i < 10; i++) timeline.appendUser(`msg-${i}`);
    assert.equal(timeline.getEntries().length, 6);
    assert.equal(MAX_HISTORY_ENTRIES, 200);

    // 3. R3-OB-08 + R5-P2-01: Barge-in bumps localAudioEpoch & syncs serverPlaybackEpoch, dropping late PCM until next turn
    handlers.barge_in_stop_audio({ playback_epoch: 2 });
    assert.equal(clearedAudio, 1);
    assert.equal(state.dropAudioUntilNextTurn, true);
    const realPlayer = createVoiceAudioPlayer(state);
    assert.equal(
      realPlayer.enqueuePcm16(new ArrayBuffer(64), state.localAudioEpoch),
      false,
      "R3-OB-08: post-barge-in PCM frame must be dropped",
    );
    handlers.assistant_turn_start({ response_id: "r3", playback_epoch: 3 });
    assert.equal(state.dropAudioUntilNextTurn, false);
    assert.equal(state.serverPlaybackEpoch, 3);

    // 4. R3-OB-09: Async getUserMedia / addModule race releases leaked tracks & AudioContext immediately!
    let resolveGum;
    const gumPromise = new Promise((r) => {
      resolveGum = r;
    });
    let trackStopped = 0;
    let ctxClosed = 0;
    const mockWs = { readyState: 1, send() {} };
    const micState = {
      ws: mockWs,
      micConsent: true,
      phase: "live",
      negotiatedAudio: state.negotiatedAudio,
    };
    let capturedGumConstraints = null;
    const capturer = createVoiceMicCapturer(micState, () => {}, {
      wsOpenState: 1,
      getUserMedia: (constraints) => {
        capturedGumConstraints = constraints;
        return gumPromise;
      },
      AudioContext: class MockAudioCtx {
        constructor() {
          this.audioWorklet = { addModule: async () => {} };
        }
        createMediaStreamSource() {
          return { connect() {} };
        }
        close() {
          ctxClosed += 1;
          return Promise.resolve();
        }
      },
      AudioWorkletNode: class MockWorklet {
        constructor() {
          this.port = { postMessage() {} };
        }
        disconnect() {}
      },
    });
    const startP = capturer.start();
    assert.deepEqual(
      capturedGumConstraints,
      {
        audio: {
          echoCancellation: true,
          noiseSuppression: true,
          autoGainControl: true,
          channelCount: 1,
        },
      },
      "Browser mic capture must explicitly request AEC, NS, AGC, and mono channelCount",
    );
    // Stop arrives while getUserMedia is still pending!
    capturer.stop();
    resolveGum({
      getTracks: () => [
        {
          stop() {
            trackStopped += 1;
          },
        },
      ],
    });
    await startP;
    assert.equal(trackStopped, 1, "R3-OB-09: superseded getUserMedia track must be stopped immediately");
    assert.equal(capturer.isActive(), false);

    // Race #2: stop arrives while audioWorklet.addModule is still pending -> stops track AND closes AudioContext!
    let resolveWorklet;
    const workletPromise = new Promise((r) => {
      resolveWorklet = r;
    });
    const capturer2 = createVoiceMicCapturer(micState, () => {}, {
      wsOpenState: 1,
      getUserMedia: async () => ({
        getTracks: () => [
          {
            stop() {
              trackStopped += 1;
            },
          },
        ],
      }),
      AudioContext: class MockAudioCtx2 {
        constructor() {
          this.audioWorklet = { addModule: () => workletPromise };
        }
        createMediaStreamSource() {
          return { connect() {} };
        }
        close() {
          ctxClosed += 1;
          return Promise.resolve();
        }
      },
      AudioWorkletNode: class MockWorklet2 {
        constructor() {
          this.port = { postMessage() {} };
        }
        disconnect() {}
      },
    });
    const startP2 = capturer2.start();
    await new Promise((r) => setTimeout(r, 5));
    capturer2.stop();
    resolveWorklet();
    await startP2;
    assert.equal(trackStopped, 2, "R3-OB-09: track must stop on addModule race");
    assert.equal(ctxClosed, 1, "R3-OB-09: AudioContext must close on addModule race");
    assert.equal(capturer2.isActive(), false);
  } finally {
    harness.cleanup();
  }
});

test("Round 3 Studio gates: R3-X11 camera indicator, R3-X13 Zero physical 0, R3-OB-10 single-field patch, R3-OB-12 disconnect, R3-OB-14 gaps", async () => {
  // 1. R3-X11: Camera indicator only turns green ("available") after decoded === true; HTTP 204 shows Metadata only!
  assert.deepEqual(resolveCameraIndicatorState(false, null), { dotState: "idle", statusText: "" });
  assert.deepEqual(resolveCameraIndicatorState(true, null), { dotState: "checking", statusText: "Connecting…" });
  assert.deepEqual(
    resolveCameraIndicatorState(true, { metadataOnly: true, fmp4: true, format: "H264", width: 1280, height: 720 }),
    { dotState: "stale", statusText: "Metadata only (H264 1280×720)" },
  );
  assert.deepEqual(
    resolveCameraIndicatorState(true, { decoded: true, format: "MJPG", width: 640, height: 480 }),
    { dotState: "available", statusText: "640×480" },
  );

  // 2. R3-X13: Zero sets ONLY Rate channels covering physical 0 to integer 0 (NOT origin_ticks, NOT Target channels!)
  const channels = normalizeSkillChannels({
    interface: {
      channels: [
        { id: "vx", dynamics: "rate", min_ticks: -500, max_ticks: 500, origin_ticks: 100, default_ticks: 200, step_ticks: 10, scale_exp: -3 },
        { id: "min_speed", dynamics: "rate", min_ticks: 50, max_ticks: 300, origin_ticks: 100, default_ticks: 100, step_ticks: 10, scale_exp: -3 },
        { id: "height", dynamics: "target", min_ticks: -100, max_ticks: 200, origin_ticks: 50, default_ticks: 120, step_ticks: 10, scale_exp: -3 },
      ],
    },
  });
  const zeroed = zeroRateChannelTicks(channels, { vx: 250, min_speed: 150, height: 120 });
  assert.equal(zeroed.vx, 0, "R3-X13: rate channel containing 0 must be set to physical 0, not origin_ticks");
  assert.equal(zeroed.min_speed, 150, "R3-X13: rate channel excluding 0 must be left untouched");
  assert.equal(zeroed.height, 120, "R3-X13: Target channel must be left untouched by Zero");
  assert.equal(isAllZeroRateTarget(channels, zeroed), true);
  assert.equal(isAllZeroRateTarget(channels, { vx: 100, min_speed: 150, height: 120 }), false);

  // 3. R3-OB-12: Unified freshness states & disconnect notification
  assert.equal(resolveFreshnessState({ core_connected: true, stale: false, safety: { motion_gate: "ready" } }), "live");
  assert.equal(resolveFreshnessState({ core_connected: true, stale: true }), "stale");
  assert.equal(resolveFreshnessState({ core_connected: true, sse_disconnected: true }), "disconnected");
  assert.equal(resolveFreshnessState({ core_connected: true, safety: { motion_gate: "emergency_unavailable" } }), "inhibited");
  const skillUiDisconnected = deriveSkillControlState({
    permissions: deriveSnapshotPermissions({ core_connected: false, sse_disconnected: true }),
    hasCatalog: true,
    readyOff: true,
    selectedId: "walk",
    supportsStop: true,
  });
  assert.equal(skillUiDisconnected.startDisabled, true, "R3-OB-12: ordinary Start disabled when disconnected");
  assert.equal(skillUiDisconnected.cancelDisabled, false, "R3-OB-12: Release torque safety exit stays reachable");

  // 4. R3-OB-14: Explicit gap markers on invalid joint samples & world_epoch jumps break rendered segments & hover sampling
  const store = new TelemetryStore();
  const baseTopo = { control_hz: 50, gimbal_axes: [] };
  store.ingestSnapshot(
    { sample_ns: 1_000_000_000, world_epoch: 1, topology: baseTopo, joints: [{ name: "j0", position_rad: 0.1, velocity_rad_per_s: 0, valid: true }] },
    ["j0"],
  );
  store.ingestSnapshot(
    { sample_ns: 1_050_000_000, world_epoch: 1, topology: baseTopo, joints: [{ name: "j0", position_rad: 0.2, velocity_rad_per_s: 0, valid: true }] },
    ["j0"],
  );
  // Invalid sample records explicit gap marker!
  store.ingestSnapshot(
    { sample_ns: 1_100_000_000, world_epoch: 1, topology: baseTopo, joints: [{ name: "j0", position_rad: 0.0, velocity_rad_per_s: 0, valid: false }] },
    ["j0"],
  );
  store.ingestSnapshot(
    { sample_ns: 1_150_000_000, world_epoch: 1, topology: baseTopo, joints: [{ name: "j0", position_rad: 0.8, velocity_rad_per_s: 0, valid: true }] },
    ["j0"],
  );
  store.ingestSnapshot(
    { sample_ns: 1_200_000_000, world_epoch: 1, topology: baseTopo, joints: [{ name: "j0", position_rad: 0.9, velocity_rad_per_s: 0, valid: true }] },
    ["j0"],
  );
  const ser = store.series.get("joint:j0:pos");
  const segs = splitWaveformSegments(ser, 0.9, 1.3, 0.35);
  assert.equal(segs.length, 2, "R3-OB-14: invalid sample must split trace into 2 disjoint segments");
  assert.equal(segs[0].length, 2);
  assert.equal(segs[1].length, 2);
  assert.ok(Number.isNaN(ser.sampleAt(1.1, 0.02)), "R3-OB-14: hover sampleAt inside invalid gap must return NaN");

  // 5. R3-OB-10 + R3-OB-12 Behavioral DOM: media toggle sends single-field patch & SSE onerror emits disconnected
  const posted = [];
  const harness = installMockDom(
    [
      ["camera-toggle", "button"],
      ["camera-live-dot", "span"],
      ["camera-frame", "div"],
      ["camera-preview-canvas", "canvas"],
      ["camera-status", "span"],
      ["voice-chip-mic", "input"],
      ["voice-chip-speaker", "input"],
      ["voice-chip-vision", "input"],
    ],
    async (url, init) => {
      if (init?.method === "POST") {
        posted.push({ url, body: JSON.parse(init.body) });
      }
      return {
        ok: true,
        status: 200,
        headers: new Headers(),
        json: async () => ({ ok: true, streams: { web_preview: true, ai_vision: false, recorder: false, mic_enabled: false, speaker_enabled: false } }),
      };
    },
  );
  const { initMediaPanel } = await import("../robot-app/web/js/media.js");
  const { onStateSnapshot, startAdaptiveEventStream } = await import("../robot-app/web/js/stream.js");
  const receivedSnaps = [];
  const unsub = onStateSnapshot((s) => receivedSnaps.push(s));
  initMediaPanel();
  const stream = startAdaptiveEventStream("/api/events");
  try {
    harness.byId.get("camera-toggle").dispatch("click");
    await waitForCondition(
      () => harness.byId.get("camera-live-dot").dataset.state === "checking",
      "camera dot enters checking state after single-field media patch",
    );
    const patchBody = posted.find((p) => p.url === "/api/media/streams").body;
    assert.deepEqual(
      Object.keys(patchBody),
      ["web_preview"],
      "R3-OB-10: toggling Head camera must POST ONLY single-field patch { web_preview }",
    );
    assert.equal(
      harness.byId.get("camera-live-dot").dataset.state,
      "checking",
      "R3-X11: camera dot must stay 'checking' before first decoded frame renders",
    );

    // R3-OB-12: SSE error emits explicit disconnected snapshot to subscribers!
    const es = harness.getLastEventSource();
    es.handlers.get("snapshot")({ data: JSON.stringify({ event_seq: 1, core_connected: true, stale: false }) });
    es.onerror();
    const last = receivedSnaps[receivedSnaps.length - 1];
    assert.equal(last.sse_disconnected, true, "R3-OB-12: SSE onerror must emit sse_disconnected=true");
    assert.equal(last.core_connected, false);
    assert.equal(resolveFreshnessState(last), "disconnected");
  } finally {
    unsub();
    stream.stop();
    harness.cleanup();
  }

  // 6. R3-X02 Behavioral DOM: clicking Gimbal Stop cancels queued pre-Stop move & bumps gesture epoch
  const gimbalPosts = [];
  let releaseFirstMove;
  const firstMoveGate = new Promise((r) => {
    releaseFirstMove = r;
  });
  let moveCallCount = 0;
  const h2 = installMockDom(
    [
      ["emergency-stop", "button"],
      ["jog-joint", "select"],
      ["jog-range", "span"],
      ["jog-position", "input"],
      ["jog-value", "output"],
      ["jog-motor-details", "div"],
      ["release-current", "button"],
      ["control-status", "p"],
      ["gimbal-acquire", "button"],
      ["gimbal-home", "button"],
      ["gimbal-calibrate", "button"],
      ["gimbal-stop", "button"],
      ["gimbal-axis", "select"],
      ["gimbal-axis-details", "div"],
      ["gimbal-position", "input"],
      ["gimbal-value", "output"],
      ["gimbal-range", "span"],
      ["observation-gimbal-state", "span"],
      ["observation-status", "span"],
      ["observation-count", "p"],
      ["observation-axes-summary", "summary"],
      ["observation-joints", "ul"],
    ],
    async (url, init) => {
      const body = init?.body ? JSON.parse(init.body) : {};
      gimbalPosts.push({ url, body });
      if (url === "/api/control/gimbal" && body.cmd === "move") {
        moveCallCount += 1;
        if (moveCallCount === 1) await firstMoveGate;
      }
      return { ok: true, status: 200, headers: new Headers(), json: async () => ({ ok: true }) };
    },
  );
  const { initControlPanel } = await import("../robot-app/web/js/control.js");
  initControlPanel();
  const s2 = startAdaptiveEventStream("/api/events");
  try {
    h2.getLastEventSource().handlers.get("snapshot")({
      data: JSON.stringify({
        event_seq: 1,
        core_connected: true,
        stale: false,
        safety: { estop_latched: false, motion_gate: "ready" },
        topology: {
          control_hz: 50,
          gimbal_axis_joints: ["head_yaw_joint", "head_pitch_joint", "head_roll_joint"],
          gimbal_axes: [
            { role: "yaw", name: "head_yaw_joint", min_rad: -0.5, max_rad: 0.5 },
            { role: "pitch", name: "head_pitch_joint", min_rad: -0.5, max_rad: 0.5 },
            { role: "roll", name: "head_roll_joint", min_rad: -0.5, max_rad: 0.5 },
          ],
        },
        joints: [],
        gimbal: {
          generation: 14,
          position_rad: [0, 0, 0],
          valid_mask: 0b111,
          axis_modes: ["measured", "measured", "measured"],
          stale: false,
          stopped: false,
          commands: { can_home: true, can_calibrate: true, can_move: true, can_stop: true },
        },
      }),
    });
    h2.byId.get("gimbal-axis").value = "0";
    // Move #1 starts in flight; Move #2 queues behind it; then operator clicks Stop!
    h2.byId.get("gimbal-position").value = "5.0";
    h2.byId.get("gimbal-position").dispatch("input");
    h2.byId.get("gimbal-position").value = "15.0";
    h2.byId.get("gimbal-position").dispatch("input");
    const stopP = h2.byId.get("gimbal-stop").dispatch("click");
    releaseFirstMove();
    await stopP;
    await new Promise((r) => setTimeout(r, 15));
    const moves = gimbalPosts.filter((p) => p.url === "/api/control/gimbal" && p.body.cmd === "move");
    assert.equal(moves.length, 1, "R3-X02: clicking Stop must cancel queued Move #2 so only Move #1 was sent");
    assert.equal(moves[0].body.expected_gimbal_generation, 14, "R3-X02: move must carry expected_gimbal_generation");
    assert.ok(
      gimbalPosts.some((p) => p.url === "/api/control/gimbal" && p.body.cmd === "stop"),
      "R3-X02: Stop command must be dispatched",
    );
  } finally {
    s2.stop();
    h2.cleanup();
  }
});

test("Round 4 Web Console SSOT: R4-X18 safety/boot inhibit, R4-X19 gimbal flags, R4-OB-22 E-Stop format, R4-OB-26 segments, R4-OB-28 23-axis rig, R4-OB-14 transcripts", () => {
  // 1. R4-X18: Unified 1-button E-Stop state machine (ready -> clear -> latched with exact blocker tooltip).
  const readyUi = deriveSafetyUiState({ core_connected: true, safety: { clear_required: false } }, true);
  assert.equal(readyUi.action, "trip");
  assert.equal(readyUi.buttonState, "ready");
  assert.equal(readyUi.buttonLabel, "E-Stop");
  assert.equal(readyUi.buttonTitle, "Emergency stop");

  const bootSnap = {
    core_connected: true,
    stale: false,
    safety: {
      boot_inhibited: true,
      output_inhibited: true,
      hardware_inhibited: true,
      motion_allowed: false,
      inhibit_reason: "boot_inhibited",
      clear_required: true,
      clear_allowed: true,
      estop_latched: false,
      local_estop_latched: false,
      estop_epoch: 1,
      fault_mask: 0,
      unconfirmed_mask: 0,
      motion_gate: "ready",
    },
  };
  assert.equal(isSafetyInhibited(bootSnap), true);
  assert.equal(resolveFreshnessState(bootSnap), "inhibited");
  assert.deepEqual(resolveConnectionState(bootSnap), {
    state: "unavailable",
    label: "Inhibited",
    title: "Motion inhibited (boot inhibit)",
  });
  const bootUi = deriveSafetyUiState(bootSnap);
  assert.equal(bootUi.clearRequired, true);
  assert.equal(bootUi.clearAllowed, true);
  assert.equal(bootUi.clearDisabled, false);
  assert.equal(bootUi.action, "clear");
  assert.equal(bootUi.buttonState, "clear");
  assert.equal(bootUi.buttonLabel, "Clear boot inhibit");
  assert.equal(bootUi.buttonTitle, "Clear hardware boot inhibit");

  const latchedClearUi = deriveSafetyUiState({
    ...bootSnap,
    safety: { ...bootSnap.safety, boot_inhibited: false, estop_latched: true },
  });
  assert.equal(latchedClearUi.action, "clear");
  assert.equal(latchedClearUi.buttonState, "clear");
  assert.equal(latchedClearUi.buttonLabel, "Clear E-Stop");
  assert.equal(latchedClearUi.buttonTitle, "Clear latched E-Stop");

  const faultSnap = {
    core_connected: true,
    stale: false,
    safety: {
      ...bootSnap.safety,
      boot_inhibited: false,
      estop_latched: true,
      inhibit_reason: "hardware_fault",
      clear_allowed: false,
      live_fault_mask: 0b10,
      fault_mask: 0b10,
    },
  };
  assert.equal(resolveFreshnessState(faultSnap), "inhibited");
  const faultUi = deriveSafetyUiState(faultSnap, true);
  assert.equal(faultUi.clearRequired, true);
  assert.equal(faultUi.clearDisabled, true);
  assert.equal(faultUi.action, "trip");
  assert.equal(faultUi.buttonState, "latched");
  assert.equal(faultUi.buttonLabel, "E-Stop latched");
  assert.match(faultUi.buttonTitle, /hardware fault/i);

  const unconfirmedUi = deriveSafetyUiState(
    { ...faultSnap, safety: { ...faultSnap.safety, live_fault_mask: 0, fault_mask: 0, unconfirmed_mask: 0b1 } },
    true,
  );
  assert.match(unconfirmedUi.buttonTitle, /unconfirmed joint telemetry/i);
  const noChanUi = deriveSafetyUiState(
    { ...faultSnap, safety: { ...faultSnap.safety, live_fault_mask: 0, fault_mask: 0, motion_gate: "emergency_unavailable" } },
    true,
  );
  assert.match(noChanUi.buttonTitle, /safety channel unavailable/i);
  const noEpochUi = deriveSafetyUiState(
    { ...faultSnap, safety: { ...faultSnap.safety, live_fault_mask: 0, fault_mask: 0, estop_epoch: 0 } },
    true,
  );
  assert.match(noEpochUi.buttonTitle, /waiting for safety state/i);

  const btnStub = { dataset: {}, title: "", textContent: "" };
  applyEstopButtonState(btnStub, latchedClearUi);
  assert.equal(btnStub.dataset.estopState, "clear");
  assert.equal(btnStub.title, "Clear latched E-Stop");
  assert.equal(btnStub.textContent, "Clear E-Stop");

  const skillInhibited = deriveSkillControlState({
    permissions: deriveSnapshotPermissions({
      core_connected: true,
      stale: false,
      safety: { motion_allowed: false, inhibit_reason: "boot_inhibited" },
    }),
    hasCatalog: true,
    readyOff: true,
    selectedId: "walk",
    supportsStop: true,
  });
  assert.equal(skillInhibited.startDisabled, true);
  assert.equal(skillInhibited.slidersEnabled, false);
  assert.equal(skillInhibited.phaseLabel, "Inhibited");

  // 2. Hardware stopped gimbal keeps Home/Calibrate enabled; stale keeps Stop enabled.
  const livePerms = deriveSnapshotPermissions({ core_connected: true, stale: false });
  const disconnPerms = deriveSnapshotPermissions({ core_connected: false, sse_disconnected: true });
  const hwStopped = {
    stopped: true,
    stale: false,
    fault_code: 0,
    commands: {
      can_home: true,
      can_calibrate: true,
      can_move: false,
      can_stop: false,
    },
  };
  const fStopped = deriveGimbalControlFlags({ permissions: livePerms, gimbal: hwStopped });
  assert.equal(fStopped.homeDisabled, false, "Home reachable from healthy stopped hardware gimbal");
  assert.equal(fStopped.calibrateDisabled, false, "Calibrate reachable from healthy stopped hardware gimbal");
  assert.equal(fStopped.moveDisabled, true);
  assert.equal(fStopped.stopDisabled, true);

  // R2-23: Without authoritative backend `commands`, ordinary actions fail closed while Stop stays reachable.
  const fNoCommands = deriveGimbalControlFlags({
    permissions: livePerms,
    gimbal: { stopped: false, stale: false, fault_code: 0 },
  });
  assert.equal(fNoCommands.homeDisabled, true);
  assert.equal(fNoCommands.calibrateDisabled, true);
  assert.equal(fNoCommands.moveDisabled, true);
  assert.equal(fNoCommands.stopDisabled, false);

  const fStale = deriveGimbalControlFlags({
    permissions: livePerms,
    gimbal: { ...hwStopped, stale: true, commands: { ...hwStopped.commands, can_home: false, can_calibrate: false, can_stop: true } },
  });
  assert.equal(fStale.stopDisabled, false, "R4-X19: Stop stays enabled when gimbal is stale");
  assert.equal(fStale.homeDisabled, true);
  const fDisconn = deriveGimbalControlFlags({ permissions: disconnPerms, gimbal: hwStopped });
  assert.equal(fDisconn.stopDisabled, false, "R4-X19: Stop stays enabled when disconnected");

  // 3. R4-OB-22: Honest E-Stop trip status formatting for 200, 202, 503, and network error.
  assert.equal(
    formatEstopTripStatus({ ok: true, status: 200, data: { hal_confirmed: true, status: "confirmed" } }).message,
    "E-Stop confirmed by hardware",
  );
  const st202 = formatEstopTripStatus({
    ok: true,
    status: 202,
    data: { dispatched: true, hal_confirmed: false, confirmation_unknown: true },
  });
  assert.equal(st202.tone, "warn");
  assert.match(st202.message, /E-Stop sent.*confirmation pending/i);
  const st503 = formatEstopTripStatus({
    ok: false,
    status: 503,
    data: { requested: true, dispatched: false, motion_gate: "emergency_unavailable" },
  });
  assert.equal(st503.tone, "error");
  assert.match(st503.message, /latched locally only/i);
  const stErr = formatEstopTripStatus(null, new Error("network timeout"));
  assert.equal(stErr.tone, "error");
  assert.match(stErr.message, /network timeout/i);

  // 4. R4-OB-26: Parallel segment IDs break on world_epoch jump & sse_disconnected, never overwrite NaN, return null across boundary.
  const rawSeries = new RingSeries(32);
  rawSeries.push(1.0, 0.25);
  rawSeries.pushGap(1.0);
  rawSeries.push(1.0, 0.75);
  assert.equal(rawSeries.len, 3, "R4-OB-26: push at equal timestamp must NOT overwrite NaN gap slot");
  const rawSegs = splitWaveformSegments(rawSeries, 0.5, 1.5, 0.35);
  assert.equal(rawSegs.length, 2, "R4-OB-26: NaN gap at equal timestamp still splits segments");

  const store = new TelemetryStore();
  const topo = { control_hz: 50, gimbal_axes: [] };
  store.ingestSnapshot(
    { sample_ns: 1_000_000_000, world_epoch: 1, topology: topo, joints: [{ name: "j0", position_rad: 0.1, velocity_rad_per_s: 0, valid: true }] },
    ["j0"],
  );
  store.ingestSnapshot(
    { sample_ns: 1_020_000_000, world_epoch: 1, topology: topo, joints: [{ name: "j0", position_rad: 0.2, velocity_rad_per_s: 0, valid: true }] },
    ["j0"],
  );
  // world_epoch jumps 1 -> 2 only 20 ms later (well within gapThresholdSec!)
  store.ingestSnapshot(
    { sample_ns: 1_040_000_000, world_epoch: 2, topology: topo, joints: [{ name: "j0", position_rad: 0.8, velocity_rad_per_s: 0, valid: true }] },
    ["j0"],
  );
  store.ingestSnapshot(
    { sample_ns: 1_060_000_000, world_epoch: 2, topology: topo, joints: [{ name: "j0", position_rad: 0.9, velocity_rad_per_s: 0, valid: true }] },
    ["j0"],
  );
  const ser = store.series.get("joint:j0:pos");
  const epochSegs = splitWaveformSegments(ser, 0.9, 1.2, 0.35);
  assert.equal(epochSegs.length, 2, "R4-OB-26: world_epoch jump must split waveform even with 20 ms spacing");
  assert.equal(ser.sampleAt(1.03, 0.25), null, "R4-OB-26: sampleAt across segment boundary must return null");
  assert.ok(Math.abs(ser.sampleAt(1.02, 0.25) - 0.2 * RAD_TO_DEG) < 1e-4);
  assert.ok(Math.abs(ser.sampleAt(1.04, 0.25) - 0.8 * RAD_TO_DEG) < 1e-4);

  // sse_disconnected also breaks segment without bridging across reconnect
  store.ingestSnapshot({ sample_ns: 1_070_000_000, sse_disconnected: true, topology: topo }, ["j0"]);
  store.ingestSnapshot(
    { sample_ns: 1_080_000_000, world_epoch: 2, topology: topo, joints: [{ name: "j0", position_rad: 0.5, velocity_rad_per_s: 0, valid: true }] },
    ["j0"],
  );
  assert.equal(splitWaveformSegments(ser, 0.9, 1.2, 0.35).length, 3);

  // 5. R4-OB-28 + SSOT URDF rig: exact 1:1 joint pivots from URDF + honest unmodeledJoints.
  class RigGroup {
    constructor() {
      this.name = "";
      this.position = { x: 0, y: 0, z: 0, set(x, y, z) { this.x = x; this.y = y; this.z = z; } };
      this.scale = { set() {} };
      this.rotation = { x: 0, y: 0, z: 0, order: "XYZ" };
      this.quaternion = {
        set() {},
        copy() {},
        setFromEuler() {},
        setFromAxisAngle(_axis, angle) { this.angle = angle; },
      };
      this.children = [];
    }
    add(...items) {
      this.children.push(...items);
    }
  }
  const rigThree = {
    Group: RigGroup,
    Mesh: RigGroup,
    MeshStandardMaterial: class {},
  };
  const stlBuf = new ArrayBuffer(84 + 50);
  const stlView = new DataView(stlBuf);
  stlView.setUint32(80, 1, true);
  stlView.setFloat32(96, 1, true);
  stlView.setFloat32(112, 1, true);
  const parsedStl = parseBinaryStl(stlBuf);
  assert.equal(parsedStl.triangleCount, 1);
  assert.equal(parsedStl.vertexCount, 3);
  assert.throws(() => parseBinaryStl(new ArrayBuffer(10)));

  const urdfXml = `
    <robot name="ssot_test">
      <link name="base_link">
        <visual>
          <origin xyz="0 0 0" rpy="0 0 0"/>
          <geometry><mesh filename="../meshes/part.stl" scale="1 1 1"/></geometry>
          <material name="m"><color rgba="0.5 0.5 0.5 1"/></material>
        </visual>
      </link>
      <link name="arm_link"/>
      <link name="head_link"/>
      <joint name="arm_pitch_joint" type="revolute">
        <parent link="base_link"/><child link="arm_link"/>
        <origin xyz="0 0.1 0.2" rpy="0 0 0"/><axis xyz="0 1 0"/>
      </joint>
      <joint name="head_yaw_joint" type="revolute">
        <parent link="base_link"/><child link="head_link"/>
        <origin xyz="0 0 0.3" rpy="0 0 0"/><axis xyz="0 0 1"/>
      </joint>
    </robot>
  `;
  const meshUrl = "http://robot.local/meshes/part.stl";
  const parsedUrdf = parseUrdfDocument(urdfXml, new Set([meshUrl]), "http://robot.local/urdf/robot.urdf");
  const rig = buildUrdfRobotRig(
    rigThree,
    {
      binding: "ssot-test",
      joints: {
        arm_pitch_joint: { name: "arm_pitch_joint", direction: -1, offset_rad: 0.1 },
        head_yaw_joint: { name: "head_yaw_joint", direction: 1, offset_rad: 0.0 },
      },
    },
    parsedUrdf,
    new Map([[meshUrl, {}]]),
  );
  rig.applyObservation({
    topology: { body_joints: ["arm_pitch_joint", "aux_unmodeled"], gimbal_axis_joints: ["head_yaw_joint"] },
    joints: [
      { name: "arm_pitch_joint", position_rad: 0.5, valid: true },
      { name: "aux_unmodeled", position_rad: 1.0, valid: true },
    ],
    gimbal: { stale: false, valid_mask: 1, position_rad: [0.3], commanded_rad: [0.0], axis_modes: ["measured"] },
  });
  assert.ok(Math.abs(rig.jointPivots.get("arm_pitch_joint").angle - (-0.4)) < 1e-6);
  assert.ok(Math.abs(rig.jointPivots.get("head_yaw_joint").angle - 0.3) < 1e-6);
  const cov = rig.getCoverage();
  assert.equal(cov.modeled, 2);
  assert.equal(cov.total, 3);
  assert.deepEqual(cov.unmodeledJoints, ["aux_unmodeled"]);

  // 6. R4-OB-14 + R5-P2-01 (Frontend): serverPlaybackEpoch + response_id verification & no empty/mismatched overwrite in timeline.
  const timeline = createVoiceTimeline(null);
  const vState = {
    catalog: [],
    assistantBuffer: "",
    activeResponseId: "",
    localAudioEpoch: 0,
    serverPlaybackEpoch: 0,
    dropAudioUntilNextTurn: false,
  };
  const handlers = createVoiceMessageHandlers({}, { state: vState, audioPlayer: { clear() {} }, timeline });
  handlers.assistant_turn_start({ response_id: "r1", playback_epoch: 1 });
  handlers.transcript_assistant_delta({ delta: "Valid", response_id: "r1", playback_epoch: 1 });
  handlers.transcript_assistant_delta({ delta: " STALE_EPOCH", response_id: "r1", playback_epoch: 0 });
  handlers.transcript_assistant_delta({ delta: " WRONG_ID", response_id: "r0", playback_epoch: 1 });
  handlers.transcript_assistant({ text: "EMPTY_ID_OVERWRITE", response_id: "", playback_epoch: 1 });
  assert.equal(timeline.getEntries().length, 1);
  assert.equal(timeline.getEntries()[0].text, "Valid");
  // Direct timeline guard: empty responseId never overwrites keyed entry; mismatched responseId creates separate entry.
  timeline.finishAssistant("DIRECT_EMPTY", "");
  assert.equal(timeline.getEntries()[0].text, "Valid");
  timeline.finishAssistant("Second turn", "r2");
  assert.equal(timeline.getEntries().length, 2);
  assert.equal(timeline.getEntries()[0].text, "Valid");
  assert.equal(timeline.getEntries()[1].text, "Second turn");
});

test("Round 4 Behavioral DOM: R4-OB-20 SSE watchdog timeout, single-button R4-X18 E-Stop/Clear flow, and R4-OB-22 E-Stop catch", async () => {
  assert.equal(computeWatchdogTimeoutMs(50), 1500);
  assert.equal(computeWatchdogTimeoutMs(5), 2000);
  assert.equal(computeWatchdogTimeoutMs(2), 5000);

  let esCreated = 0;
  let esClosed = 0;
  let throwOnTrip = false;
  const estopCalls = [];
  const harness = installMockDom(
    [
      ["emergency-stop", "button"],
      ["release-current", "button"],
      ["control-status", "p"],
      ["jog-joint", "select"],
      ["jog-position", "input"],
      ["jog-value", "output"],
      ["jog-range", "span"],
      ["jog-motor-details", "div"],
      ["gimbal-acquire", "button"],
      ["gimbal-home", "button"],
      ["gimbal-calibrate", "button"],
      ["gimbal-stop", "button"],
      ["gimbal-axis", "select"],
      ["gimbal-axis-details", "div"],
      ["gimbal-position", "input"],
      ["gimbal-value", "output"],
      ["gimbal-range", "span"],
      ["observation-gimbal-state", "span"],
      ["observation-status", "span"],
      ["observation-count", "p"],
      ["observation-axes-summary", "summary"],
      ["observation-joints", "ul"],
    ],
    async (url, init) => {
      const body = init?.body ? JSON.parse(init.body) : null;
      estopCalls.push({ url: String(url), body });
      if (String(url).includes("/api/estop/clear")) {
        return { ok: true, status: 200, headers: new Headers(), json: async () => ({ ok: true }) };
      }
      if (String(url).includes("/api/estop/trip") && throwOnTrip) {
        throw new Error("socket reset");
      }
      return { ok: true, status: 202, headers: new Headers(), json: async () => ({ dispatched: true, hal_confirmed: false, confirmation_unknown: true }) };
    },
  );
  const OrigEs = globalThis.EventSource;
  let latestEs = null;
  globalThis.EventSource = class CountingEs extends OrigEs {
    constructor(url) {
      super(url);
      esCreated += 1;
      latestEs = this;
    }
    close() {
      esClosed += 1;
    }
  };
  const { initControlPanel } = await import("../robot-app/web/js/control.js");
  const { onStateSnapshot, startAdaptiveEventStream } = await import("../robot-app/web/js/stream.js");

  let fakeNow = 10_000;
  const seenSnaps = [];
  const unsub = onStateSnapshot((s) => seenSnaps.push(s));
  initControlPanel();
  const stream = startAdaptiveEventStream("/api/events", { nowFn: () => fakeNow, watchdogPollMs: 15 });

  try {
    // 1. R4-X18 DOM: Single #emergency-stop button becomes "Clear Boot Inhibit" (state="clear") and dispatches /api/estop/clear.
    latestEs.handlers.get("snapshot")({
      data: JSON.stringify({
        event_seq: 1,
        core_connected: true,
        stale: false,
        topology: { control_hz: 50 },
        safety: {
          boot_inhibited: true,
          motion_allowed: false,
          inhibit_reason: "boot_inhibited",
          clear_required: true,
          clear_allowed: true,
          estop_epoch: 7,
          fault_mask: 0,
        },
        joints: [],
      }),
    });
    const estopBtn = harness.byId.get("emergency-stop");
    assert.equal(estopBtn.dataset.estopState, "clear");
    assert.equal(estopBtn.textContent, "Clear boot inhibit");
    assert.equal(estopBtn.title, "Clear hardware boot inhibit");
    await estopBtn.dispatch("click");
    assert.equal(estopCalls.at(-1).url, "/api/estop/clear");
    assert.equal(estopCalls.at(-1).body.expected_estop_epoch, 7);
    assert.equal(harness.byId.get("control-status").textContent, "Boot inhibit cleared");

    // Blocked clear (active hardware fault): button enters "latched" state with blocker title and clicking trips /api/estop/trip!
    latestEs.handlers.get("snapshot")({
      data: JSON.stringify({
        event_seq: 2,
        core_connected: true,
        stale: false,
        topology: { control_hz: 50 },
        safety: {
          boot_inhibited: true,
          motion_allowed: false,
          inhibit_reason: "hardware_fault",
          clear_required: true,
          clear_allowed: false,
          estop_epoch: 7,
          live_fault_mask: 0b1,
          fault_mask: 0b1,
        },
        joints: [],
      }),
    });
    assert.equal(estopBtn.dataset.estopState, "latched");
    assert.equal(estopBtn.textContent, "Boot inhibited");
    assert.match(estopBtn.title, /hardware fault/i);

    // 2. R4-OB-22 DOM: HTTP 202 and network throw on E-Stop trip both surface honest status without unhandled rejection.
    await estopBtn.dispatch("click");
    assert.equal(estopCalls.at(-1).url, "/api/estop/trip");
    assert.match(harness.byId.get("control-status").textContent, /confirmation pending/i);
    throwOnTrip = true;
    await estopBtn.dispatch("click");
    assert.match(harness.byId.get("control-status").textContent, /socket reset/i);
    assert.equal(harness.byId.get("control-status").dataset.tone, "error");

    // 3. R4-OB-20: Silent stream triggers monotonic receive watchdog, emits stream_timeout, closes & reconnects.
    assert.equal(esCreated, 1);
    fakeNow += 1600;
    await waitForCondition(
      () => seenSnaps.some((s) => s.sse_disconnected === true && s.disconnect_reason === "stream_timeout"),
      "R4-OB-20 stream_timeout emitted",
    );
    assert.ok(esClosed >= 1, "R4-OB-20: watchdog must close silent EventSource");
    await waitForCondition(() => esCreated >= 2, "R4-OB-20 reconnect creates new EventSource", 800);
  } finally {
    unsub();
    stream.stop();
    harness.cleanup();
  }
});

test("Round 4 Behavioral DOM: R4-OB-21 cross-execution slider isolation, R4-OB-25 network error recovery, R4-OB-29 catalog retry & generation refresh", async () => {
  let catalogFetches = 0;
  let currentCatalogGen = 1;
  let releaseFirstInput;
  const firstInputGate = new Promise((r) => {
    releaseFirstInput = r;
  });
  let inputCallCount = 0;
  let throwNextStop = false;
  let throwNextReset = false;
  const inputPayloads = [];

  const catalogResp = {
    skills: [
      {
        skill_id: "walk",
        display_name: "Walk",
        interface: {
          stop_behavior: "zero_rates",
          channels: [
            {
              id: "vx",
              label: "Forward",
              dynamics: "rate",
              scale_exp: -3,
              min_ticks: -500,
              max_ticks: 500,
              origin_ticks: 0,
              default_ticks: 0,
              step_ticks: 10,
              ui_step_ticks: 50,
            },
          ],
        },
      },
    ],
  };

  const harness = installMockDom(
    [
      ["view-tools", "div"],
      ["robot-status", "span"],
      ["skill-panel", "section"],
      ["skill-select", "select"],
      ["skill-experimental-note", "p"],
      ["skill-phase-pill", "span"],
      ["skill-start", "button"],
      ["skill-stop", "button"],
      ["skill-cancel", "button"],
      ["pose-prepare", "button"],
      ["skill-status", "p"],
      ["skill-error", "p"],
      ["skill-input", "div"],
      ["skill-input-channels", "div"],
      ["skill-input-keys", "p"],
      ["skill-input-status", "span"],
      ["skill-input-zero", "button"],
    ],
    async (url, init) => {
      const u = String(url);
      if (u === "/api/skills/catalog") {
        catalogFetches += 1;
        if (catalogFetches === 1) {
          return { ok: false, status: 503, headers: new Headers(), json: async () => ({ error: "booting" }) };
        }
        return {
          ok: true,
          status: 200,
          headers: new Headers(),
          json: async () => ({ ...catalogResp, release: { catalog_generation: currentCatalogGen } }),
        };
      }
      if (u === "/api/skills/input") {
        inputCallCount += 1;
        inputPayloads.push(JSON.parse(init.body));
        if (inputCallCount === 1) await firstInputGate;
        return { ok: true, status: 200, headers: new Headers(), json: async () => ({ ok: true }) };
      }
      if (u === "/api/skills/stop" && throwNextStop) {
        throwNextStop = false;
        throw new Error("stop network timeout");
      }
      if (u === "/api/simulation/reset-pose" && throwNextReset) {
        throwNextReset = false;
        throw new Error("reset network timeout");
      }
      return { ok: true, status: 200, headers: new Headers(), json: async () => ({ ok: true }) };
    },
  );
  harness.byId.get("pose-prepare").dataset.prepareUrl = "/api/skills/prepare-pose";
  const { initSkillPanel } = await import("../robot-app/web/js/skill.js");
  const { startAdaptiveEventStream } = await import("../robot-app/web/js/stream.js");
  const skillPanel = initSkillPanel({ initialRetryMs: 20, maxRetryMs: 100 });
  const simReset = createSimResetController({ status: harness.byId.get("robot-status") });
  const stream = startAdaptiveEventStream("/api/events");

  try {
    // 1. R4-OB-29: Initial 503 retries automatically and loads catalog on attempt #2!
    await waitForCondition(() => catalogFetches >= 2 && harness.byId.get("skill-select").children.length === 1, "catalog backoff retry");
    const es = harness.getLastEventSource();

    // 2. R4-OB-29: active_release.catalog_generation jump 1 -> 2 reloads catalog!
    es.handlers.get("snapshot")({
      data: JSON.stringify({
        event_seq: 1,
        core_connected: true,
        stale: false,
        ready_off: false,
        active_release: { catalog_generation: 1 },
        safety: { motion_allowed: true, motion_gate: "ready" },
        active_skill: { skill_id: "walk", generation: 10, state: "active" },
      }),
    });
    currentCatalogGen = 2;
    es.handlers.get("snapshot")({
      data: JSON.stringify({
        event_seq: 2,
        core_connected: true,
        stale: false,
        ready_off: false,
        active_release: { catalog_generation: 2 },
        safety: { motion_allowed: true, motion_gate: "ready" },
        active_skill: { skill_id: "walk", generation: 10, state: "active" },
      }),
    });
    await waitForCondition(
      () => catalogFetches >= 3 && !harness.byId.get("skill-input-channels").querySelector('input[data-channel-id="vx"]')?.disabled,
      "R4-OB-29 catalog_generation reload",
    );

    // 3. R4-OB-21: Same-skill restart (exec 10 -> exec 11) drops queued exec-10 input & resets slider DOM to default_ticks!
    const slider = harness.byId.get("skill-input-channels").querySelector('input[data-channel-id="vx"]');
    assert.ok(slider, "vx slider rendered");
    slider.value = "250";
    slider.dispatch("input"); // Starts in-flight POST for exec 10
    slider.value = "400";
    slider.dispatch("input"); // Coalesced into pendingInput for exec 10
    await waitForCondition(() => inputPayloads.length === 1, "first exec-10 input dispatched");
    assert.equal(inputPayloads[0].generation, 10);

    // Same skill_id "walk", NEW execution_id 11 arrives BEFORE first POST finishes!
    es.handlers.get("snapshot")({
      data: JSON.stringify({
        event_seq: 3,
        core_connected: true,
        stale: false,
        ready_off: false,
        active_release: { catalog_generation: 2 },
        safety: { motion_allowed: true, motion_gate: "ready" },
        active_skill: { skill_id: "walk", generation: 11, state: "active" },
      }),
    });
    assert.equal(slider.value, "0", "R4-OB-21: slider DOM must reset to default_ticks on new execution of same skill");
    releaseFirstInput();
    await new Promise((r) => setTimeout(r, 20));
    assert.equal(
      inputPayloads.length,
      1,
      "R4-OB-21: queued exec-10 pendingInput MUST NOT flush into exec 11 after inputEpoch bump",
    );

    // 4. R4-OB-25: Thrown postJson on Stop unlocks sliders via requestInFlight; thrown Reset reports to #skill-error without masking exit termination.
    throwNextStop = true;
    await harness.byId.get("skill-stop").dispatch("click");
    assert.match(harness.byId.get("skill-error").textContent, /stop network timeout/i);
    assert.equal(slider.disabled, false, "R4-OB-25: slider must unlock after failed Stop when execution is still active");
    assert.equal(harness.byId.get("skill-stop").disabled, false);

    simReset.update({
      event_seq: 3,
      core_connected: true,
      stale: false,
      ready_off: false,
      active_release: { catalog_generation: 2 },
      safety: { motion_allowed: true, motion_gate: "ready" },
      active_skill: { skill_id: "walk", generation: 11, state: "active" },
    });
    throwNextReset = true;
    await simReset.button.dispatch("click");
    assert.match(harness.byId.get("skill-error").textContent, /reset network timeout/i);
    // Subsequent exit snapshot must NEVER have its termination status masked or suppressed!
    es.handlers.get("snapshot")({
      data: JSON.stringify({
        event_seq: 4,
        core_connected: true,
        stale: false,
        ready_off: true,
        termination_reason: "safety_fault",
        safety: { motion_allowed: true, motion_gate: "ready" },
        active_skill: null,
      }),
    });
    assert.match(harness.byId.get("skill-status").textContent, /Safety fault/i);
  } finally {
    simReset.stop();
    skillPanel?.stop();
    stream.stop();
    harness.cleanup();
  }
});

test("Round 4 Behavioral Media & Voice: R4-OB-27 preview sessionGen + camera-worker AbortController & R4-OB-29 voice catalog generation", async () => {
  // 1. R4-OB-27 media.js: stale worker event with old sessionGen is ignored after pause/resume.
  const workerMessages = [];
  let workerInstance = null;
  let previewFlag = false;
  let voiceCatalogFetches = 0;

  const harness = installMockDom(
    [
      ["camera-toggle", "button"],
      ["camera-live-dot", "span"],
      ["camera-frame", "div"],
      ["camera-preview-canvas", "canvas"],
      ["camera-status", "span"],
      ["voice-open", "button"],
      ["agent-state-pill", "span"],
      ["voice-status", "p"],
      ["voice-history", "div"],
      ["voice-session-box", "section"],
    ],
    async (url, init) => {
      const u = String(url);
      if (u === "/api/media/streams") {
        const body = JSON.parse(init.body);
        if (typeof body.web_preview === "boolean") previewFlag = body.web_preview;
        return {
          ok: true,
          status: 200,
          headers: new Headers(),
          json: async () => ({
            ok: true,
            streams: { web_preview: previewFlag, ai_vision: false, recorder: false, mic_enabled: false, speaker_enabled: false },
          }),
        };
      }
      if (u === "/api/skills/catalog") {
        voiceCatalogFetches += 1;
        return { ok: true, status: 200, headers: new Headers(), json: async () => ({ skills: [] }) };
      }
      return { ok: true, status: 200, headers: new Headers(), json: async () => ({ ok: true }) };
    },
  );
  globalThis.window.location = { origin: "http://127.0.0.1:8088", host: "127.0.0.1:8088", protocol: "http:" };
  harness.byId.get("camera-preview-canvas").transferControlToOffscreen = () => ({ mockOffscreen: true });
  const origWorker = globalThis.Worker;
  globalThis.Worker = class MockWorker {
    constructor() {
      workerInstance = this;
    }
    postMessage(msg) {
      workerMessages.push(msg);
    }
  };

  const { initMediaPanel } = await import("../robot-app/web/js/media.js");
  const { initVoicePanel } = await import("../robot-app/web/js/voice.js");
  const { startAdaptiveEventStream } = await import("../robot-app/web/js/stream.js");

  initMediaPanel();
  initVoicePanel();
  const stream = startAdaptiveEventStream("/api/events");

  try {
    // Enable -> gen 1; Disable -> gen 2; Re-enable -> gen 3.
    await harness.byId.get("camera-toggle").dispatch("click");
    await waitForCondition(() => workerMessages.length === 1, "worker init");
    const gen1 = workerMessages[0].sessionGen;
    await harness.byId.get("camera-toggle").dispatch("click");
    await waitForCondition(() => workerMessages.length === 2, "worker pause");
    await harness.byId.get("camera-toggle").dispatch("click");
    await waitForCondition(() => workerMessages.length === 3, "worker resume");
    const gen3 = workerMessages[2].sessionGen;
    assert.ok(gen3 > gen1);

    // Stale event from gen1 MUST be ignored (dot stays checking, not available!).
    workerInstance.onmessage({ data: { decoded: true, width: 640, height: 480, sessionGen: gen1 } });
    assert.equal(harness.byId.get("camera-live-dot").dataset.state, "checking");
    // Fresh event from gen3 lights available!
    workerInstance.onmessage({ data: { decoded: true, width: 640, height: 480, sessionGen: gen3 } });
    assert.equal(harness.byId.get("camera-live-dot").dataset.state, "available");

    // 2. R4-OB-29 voice.js: catalog_generation change refreshes voice skill catalog!
    await waitForCondition(() => voiceCatalogFetches >= 1, "initial voice catalog fetch");
    const es = harness.getLastEventSource();
    es.handlers.get("snapshot")({
      data: JSON.stringify({ event_seq: 1, core_connected: true, active_release: { catalog_generation: 1 } }),
    });
    es.handlers.get("snapshot")({
      data: JSON.stringify({ event_seq: 2, core_connected: true, active_release: { catalog_generation: 2 } }),
    });
    await waitForCondition(() => voiceCatalogFetches >= 2, "R4-OB-29 voice catalog reload on generation jump");
  } finally {
    stream.stop();
    if (origWorker === undefined) delete globalThis.Worker;
    else globalThis.Worker = origWorker;
    harness.cleanup();
  }

  // 3. R4-OB-27 camera-worker.js: pause aborts in-flight fetch, clears canvas, and suppresses pause AbortError.
  const origSelf = globalThis.self;
  const origPostMessage = globalThis.postMessage;
  const origFetch = globalThis.fetch;
  const postedToMain = [];
  let capturedSignal = null;
  let clearRectCount = 0;

  globalThis.self = {};
  globalThis.postMessage = (msg) => postedToMain.push(msg);
  globalThis.fetch = (_url, init) =>
    new Promise((_resolve, reject) => {
      capturedSignal = init.signal;
      init.signal.addEventListener("abort", () => {
        const err = new Error("Aborted");
        err.name = "AbortError";
        reject(err);
      });
    });

  try {
    await import("../robot-app/web/camera-worker.js?r4test=1");
    const mockCanvas = {
      width: 640,
      height: 480,
      getContext: () => ({
        clearRect: () => {
          clearRectCount += 1;
        },
        drawImage() {},
        createImageData: () => ({ width: 0, height: 0, data: new Uint8ClampedArray(0) }),
        putImageData() {},
      }),
    };
    globalThis.self.onmessage({
      data: { canvas: mockCanvas, consoleInstance: "ci-1", mediaOrigin: "http://127.0.0.1:8088", sessionGen: 1 },
    });
    await waitForCondition(() => capturedSignal !== null, "worker started fetch");
    globalThis.self.onmessage({ data: { paused: true, sessionGen: 2 } });
    await new Promise((r) => setTimeout(r, 15));
    assert.equal(capturedSignal.aborted, true, "R4-OB-27: pause must abort in-flight camera fetch");
    assert.ok(clearRectCount >= 1, "R4-OB-27: pause must clear canvas");
    assert.equal(
      postedToMain.some((m) => Boolean(m?.error)),
      false,
      "R4-OB-27: pause AbortError must be suppressed (no spurious error posted)",
    );
  } finally {
    globalThis.fetch = origFetch;
    if (origSelf === undefined) delete globalThis.self;
    else globalThis.self = origSelf;
    if (origPostMessage === undefined) delete globalThis.postMessage;
    else globalThis.postMessage = origPostMessage;
  }
});

test("SSOT 3D tactile overlays: mounts touch grids and pressure pad directly onto CAD outer-face panels with zero hardcodes", async () => {
  const THREE = await import("../robot-app/web/vendor/three/three.module.min.js");
  const { computeMountedFaceFrame, pressureHeatLevel } = await import(
    "../robot-app/web/js/tactile-view.js"
  );

  // Build a chamfered-like URDF robot with chest (+X), back (-X), and head (+Y) visual panels.
  const urdfXml = `
    <robot name="demo_tactile_test">
      <link name="base_link">
        <visual name="chest_panel_vis">
          <origin xyz="-0.002 0 0" rpy="0 0 0"/>
          <geometry><box size="0.004 0.0846 0.0506"/></geometry>
        </visual>
        <visual name="back_panel_vis">
          <origin xyz="-0.0687 0 0.001" rpy="0 0 0"/>
          <geometry><box size="0.004 0.0586 0.0536"/></geometry>
        </visual>
      </link>
      <link name="head_roll_link">
        <visual name="head_shell_vis">
          <origin xyz="0 0.015 -0.029" rpy="0 0 0"/>
          <geometry><box size="0.042 0.051 0.037"/></geometry>
        </visual>
      </link>
      <joint name="head_roll_joint" type="revolute">
        <parent link="base_link"/>
        <child link="head_roll_link"/>
        <origin xyz="0 0 0.08" rpy="0 0 0"/>
        <axis xyz="0 0 1"/>
      </joint>
    </robot>
  `;
  const parsed = parseUrdfDocument(urdfXml, new Set());
  const manifest = {
    binding: "test-tactile-rig",
    joints: { head_roll_joint: { name: "head_roll_joint", direction: 1, offset_rad: 0 } },
    tactile_mounts: [
      {
        id: "touch-front",
        label: "Chest Touch",
        kind: "touch",
        mount_link: "base_link",
        mount_visual: "chest_panel_vis",
        mount_face: "+X",
        bit_offset: 12,
        layout: [
          [10, 11, 0, 1],
          [9, 8, 3, 2],
          [7, 6, 5, 4],
        ],
        padding_ratio: 0.08,
      },
      {
        id: "touch-rear",
        label: "Back Touch",
        kind: "touch",
        mount_link: "base_link",
        mount_visual: "back_panel_vis",
        mount_face: "-X",
        bit_offset: 0,
        layout: [
          [10, 11, 0, 1],
          [9, 8, 3, 2],
          [7, 6, 5, 4],
        ],
        padding_ratio: 0.08,
      },
      {
        id: "head-pressure",
        label: "Head Pressure",
        kind: "pressure",
        mount_link: "head_roll_link",
        mount_visual: "head_shell_vis",
        mount_face: "+Y",
        padding_ratio: 0.14,
      },
      {
        id: "missing-visual",
        kind: "pressure",
        mount_link: "base_link",
        mount_visual: "nonexistent_panel",
        mount_face: "+X",
      },
    ],
  };

  const rig = buildUrdfRobotRig(THREE, manifest, parsed, new Map());
  // Missing visual must fail closed (never guess coordinates).
  assert.equal(rig.tactilePads.length, 3);

  const chest = rig.tactilePads.find((p) => p.id === "touch-front");
  const back = rig.tactilePads.find((p) => p.id === "touch-rear");
  const head = rig.tactilePads.find((p) => p.id === "head-pressure");
  assert.ok(chest && back && head);
  assert.equal(chest.cells.length, 12);
  assert.equal(back.cells.length, 12);

  // Exact outer-face positions derived from CAD visual bounds (+0.7 mm proud of outer face).
  assert.ok(Math.abs(chest.group.position.x - 0.0007) < 1e-5);
  assert.ok(Math.abs(chest.group.position.y) < 1e-5);
  assert.ok(Math.abs(chest.group.position.z) < 1e-5);
  assert.ok(Math.abs(back.group.position.x - -0.0714) < 1e-5);
  assert.ok(Math.abs(back.group.position.z - 0.001) < 1e-5);
  assert.ok(Math.abs(head.group.position.y - (0.0405 + 0.0007)) < 1e-5);
  assert.ok(Math.abs(head.group.position.z - -0.029) < 1e-5);

  // Invalid mount face returns null (zero guessing).
  assert.equal(
    computeMountedFaceFrame(rig.links.get("base_link"), { mount_face: "invalid" }),
    null,
  );

  // Idle observation: valid sensors, zero active electrodes, baseline pressure = 0 mV.
  rig.applyObservation({
    touch: { valid: true, active_mask: 0 },
    pressure: { valid: true, millivolts: 0.0 },
  });
  assert.equal(rig.getTactileSummary(), "");
  assert.equal(head.heat, 0);

  // Activate chest electrode 0 (bit 12) + back electrode 5 (bit 5) + head pressure 260 mV (level 4).
  rig.applyObservation({
    touch: { valid: true, active_mask: (1 << 12) | (1 << 5) },
    pressure: { valid: true, millivolts: 260.0 },
  });
  assert.deepEqual(chest.activeElectrodes, [0]);
  assert.deepEqual(back.activeElectrodes, [5]);
  assert.equal(head.heat, 4);
  assert.equal(pressureHeatLevel({ mv: 450, baselineMv: 0 }), 5);
  assert.equal(
    rig.getTactileSummary(),
    "Chest Touch: Ch 0 · Back Touch: Ch 5 · Head Pressure: 260 mV",
  );

  // Manifest without tactile_mounts renders zero tactile overlays.
  const plainRig = buildUrdfRobotRig(THREE, { binding: "plain", joints: {} }, parsed, new Map());
  assert.equal(plainRig.tactilePads.length, 0);
  assert.equal(plainRig.getTactileSummary(), "");
});

test("deriveSkillControlState supports Prepare pose button and Playback/Pose ready badges", () => {
  const standby = deriveSkillControlState({
    hasCatalog: true,
    readyOff: true,
    selectedId: "bipedal_walk",
    supportsStop: true,
    requestInFlight: false,
    hasPrepareUrl: true,
    motionMode: "standby",
    motionPhase: "idle",
  });
  assert.equal(standby.prepareHidden, false);
  assert.equal(standby.prepareDisabled, false);
  assert.equal(standby.phaseLabel, "Standby");

  const preparing = deriveSkillControlState({
    hasCatalog: true,
    readyOff: false,
    selectedId: "bipedal_walk",
    supportsStop: true,
    requestInFlight: false,
    hasPrepareUrl: true,
    motionMode: "playback",
    motionPhase: "active",
  });
  assert.equal(preparing.phaseState, "stale");
  assert.equal(preparing.phaseLabel, "Preparing");
  assert.equal(preparing.cancelHidden, false);
  assert.equal(preparing.startHidden, false);

  const ready = deriveSkillControlState({
    hasCatalog: true,
    readyOff: false,
    selectedId: "bipedal_walk",
    supportsStop: true,
    requestInFlight: false,
    hasPrepareUrl: true,
    motionMode: "playback",
    motionPhase: "hold_settled",
  });
  assert.equal(ready.phaseState, "available");
  assert.equal(ready.phaseLabel, "Pose ready");
  assert.equal(ready.startHidden, false);
  assert.equal(ready.startDisabled, false);
  assert.equal(ready.cancelHidden, false);
});
