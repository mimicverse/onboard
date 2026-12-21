/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

/**
 * Regression tests for:
 * - Multi-robot checkbox monotonic SSE fencing, CSS-class styling, and diagnostic propagation
 * - Plan A Pillar 1: SSOT `stop_behavior` + `channels` capability derivation (zero `operations[]`)
 * - Plan A Pillar 2: First-class `snap.sim_test` control state & `{ generation: 0 }` Stop/Cancel
 */

import assert from "node:assert/strict";
import test from "node:test";
import { initSkillPanel } from "../robot-app/web/js/skill.js";
import {
  canSetInput,
  deriveSkillCapabilities,
  deriveSkillControlState,
} from "../robot-app/web/js/skill-model.js";
import { startAdaptiveEventStream } from "../robot-app/web/js/stream.js";
import { createMultiRobotController } from "../robot-app/web/sim/multi-robot.js";
import { createPushOverlay, extractPushVisualParams } from "../robot-app/web/sim/world-push.js";
import {
  buildMetricFloorGridGeometry,
  deriveCameraPolicyFromScene,
  resolveAdaptiveGridCellSizeM,
} from "../robot-app/web/js/render-core.js";
import { resolvePlaneDimensions, resolveWorldFloorBounds } from "../robot-app/web/sim/world-view.js";
import { readFileSync } from "node:fs";

function makeMockElement(tagName = "div", id = "") {
  const listeners = new Map();
  const children = [];
  const el = {
    tagName: tagName.toUpperCase(),
    id,
    className: "",
    type: "",
    textContent: "",
    value: "",
    checked: false,
    disabled: false,
    hidden: false,
    style: {},
    dataset: {},
    children,
    append(...nodes) {
      for (const n of nodes) children.push(n);
    },
    appendChild(node) {
      children.push(node);
      return node;
    },
    addEventListener(ev, fn) {
      if (!listeners.has(ev)) listeners.set(ev, []);
      listeners.get(ev).push(fn);
    },
    async dispatch(ev, payload = {}) {
      for (const fn of listeners.get(ev) || []) {
        await fn({ target: el, preventDefault() {}, stopPropagation() {}, ...payload });
      }
    },
    querySelectorAll(sel) {
      const out = [];
      const walk = (node) => {
        for (const c of node.children || []) {
          if (sel === 'input[type="range"]' && c.tagName === "INPUT" && c.type === "range") out.push(c);
          walk(c);
        }
      };
      walk(el);
      return out;
    },
    querySelector(sel) {
      const m = sel.match(/^(\w+)\[data-channel-id="([^"]+)"\]$/);
      if (!m) return null;
      const [, tag, chId] = m;
      const stack = [...children];
      while (stack.length > 0) {
        const cur = stack.shift();
        if (cur.tagName === tag.toUpperCase() && cur.dataset?.channelId === chId) return cur;
        if (Array.isArray(cur.children)) stack.push(...cur.children);
      }
      return null;
    },
  };
  let inner = "";
  Object.defineProperty(el, "innerHTML", {
    get: () => inner,
    set: (v) => {
      inner = String(v);
      if (inner === "") children.length = 0;
    },
  });
  return el;
}

function makeMockThree() {
  class Vector3 {
    constructor(x = 0, y = 0, z = 0) {
      this.x = x;
      this.y = y;
      this.z = z;
    }
    set(x, y, z) {
      this.x = x;
      this.y = y;
      this.z = z;
      return this;
    }
  }
  class Quaternion {
    constructor(x = 0, y = 0, z = 0, w = 1) {
      this.x = x;
      this.y = y;
      this.z = z;
      this.w = w;
    }
    set(x, y, z, w) {
      this.x = x;
      this.y = y;
      this.z = z;
      this.w = w;
      return this;
    }
  }
  class Matrix4 {
    compose() {
      return this;
    }
    multiplyMatrices() {
      return this;
    }
  }
  class Group {
    constructor() {
      this.name = "";
      this.visible = true;
      this.children = [];
    }
    add(c) {
      this.children.push(c);
    }
    remove(c) {
      const idx = this.children.indexOf(c);
      if (idx >= 0) this.children.splice(idx, 1);
    }
  }
  class InstancedMesh {
    constructor(geometry, material, count) {
      this.geometry = geometry;
      this.material = material;
      this.count = count;
      this.frustumCulled = true;
      this.instanceMatrix = { needsUpdate: false };
      this.matrices = [];
    }
    setMatrixAt(i, m) {
      this.matrices[i] = m;
    }
    dispose() {}
  }
  return { Vector3, Quaternion, Matrix4, Group, InstancedMesh };
}

function installMultiRobotHarness(fetchImpl) {
  const origDoc = globalThis.document;
  const origFetch = globalThis.fetch;
  const tools = makeMockElement("div");
  tools.className = "view-tools";
  const byId = new Map();

  globalThis.document = {
    createElement(tag) {
      return makeMockElement(tag);
    },
    querySelector(sel) {
      if (sel === ".view-tools") return tools;
      return null;
    },
    getElementById(id) {
      if (byId.has(id)) return byId.get(id);
      const stack = [...tools.children];
      while (stack.length > 0) {
        const cur = stack.shift();
        if (cur.id === id) return cur;
        if (Array.isArray(cur.children)) stack.push(...cur.children);
      }
      return null;
    },
  };
  globalThis.fetch = fetchImpl;

  const THREE = makeMockThree();
  const body1 = new THREE.Group();
  body1.children.push({
    isMesh: true,
    geometry: {},
    material: {},
    position: new THREE.Vector3(),
    quaternion: new THREE.Quaternion(),
    scale: new THREE.Vector3(1, 1, 1),
  });
  const core = {
    contentRoot: new THREE.Group(),
    cameraState: { distance: 2.2, maxDistance: 18.0, fovy: 45, lookat: [0, 0, 0.25] },
    getDims: () => ({ aspect: 1.6 }),
  };
  const status = makeMockElement("span", "view-status");
  status.textContent = "MuJoCo 3D · Interactive";

  const ctrl = createMultiRobotController({
    THREE,
    core,
    bodyGroups: [null, body1],
    bodies: [null, { boundRadiusM: 0.35 }],
    sceneExtent: 2.0,
    status,
    baseStatusText: "MuJoCo 3D · Interactive",
  });
  const label = tools.children[0];
  const checkbox = globalThis.document.getElementById("sim-multi-robot");
  const fleetRoot = core.contentRoot.children.find((c) => c.name === "multi-robot-root");

  return {
    ctrl,
    label,
    checkbox,
    status,
    body1,
    fleetRoot,
    restore() {
      globalThis.document = origDoc;
      globalThis.fetch = origFetch;
    },
  };
}

test("Multi-robot checkbox uses CSS class (zero inline styles) and fences stale SSE frames across loading and ready", async () => {
  let postResponse = null;
  const h = installMultiRobotHarness(async (url) => {
    assert.equal(String(url), "/api/simulation/world/multi-robot");
    return {
      ok: postResponse.ok,
      status: postResponse.status,
      headers: new Headers(),
      json: async () => postResponse.body,
    };
  });

  try {
    // 0. CSS class only, zero inline style assignments on label or checkbox.
    assert.equal(h.label.className, "view-tool-toggle");
    assert.deepEqual(Object.keys(h.label.style), []);
    assert.deepEqual(Object.keys(h.checkbox.style), []);

    // 1. Toggle ON -> POST returns loading at (epoch=1, frame_seq=50).
    postResponse = {
      ok: true,
      status: 200,
      body: {
        ok: true,
        world_epoch: 1,
        frame_seq: 50,
        payload: {
          enabled: true,
          fleet: { enabled: false, status: "loading", error: null },
        },
      },
    };
    h.checkbox.checked = true;
    await h.checkbox.dispatch("change");
    assert.equal(h.checkbox.checked, true);
    assert.equal(h.ctrl.getMode(), "loading");
    assert.equal(h.ctrl.ownsStatus(), true);
    assert.equal(h.status.textContent, "Multi-robot · Loading…");

    // 2. Stale SSE frames (older frame_seq=49 AND same-tick cached frame_seq=50) MUST NOT uncheck!
    h.ctrl.update({ world_epoch: 1, frame_seq: 49, multi_robot_enabled: false, fleet: null });
    assert.equal(h.checkbox.checked, true, "older stale SSE frame must not uncheck during loading");
    assert.equal(h.ctrl.getMode(), "loading");

    h.ctrl.update({ world_epoch: 1, frame_seq: 50, multi_robot_enabled: false });
    assert.equal(h.checkbox.checked, true, "same-tick pre-toggle cached SSE frame must not uncheck");
    assert.equal(h.ctrl.getMode(), "loading");

    // 3. Newer frame with loading stays checked, then newer frame with ready activates visuals!
    h.ctrl.update({
      world_epoch: 1,
      frame_seq: 51,
      multi_robot_enabled: true,
      fleet: { enabled: false, status: "loading", error: null },
    });
    assert.equal(h.checkbox.checked, true);
    assert.equal(h.ctrl.getMode(), "loading");

    const readyFleet = {
      enabled: true,
      status: "ready",
      error: null,
      robot_count: 2,
      robot_body_ids: [1],
      poses: [-0.5, 0, 0.3, 1, 0, 0, 0, 0.5, 0, 0.3, 1, 0, 0, 0],
    };
    h.ctrl.update({
      world_epoch: 1,
      frame_seq: 52,
      multi_robot_enabled: true,
      fleet: readyFleet,
    });
    assert.equal(h.checkbox.checked, true);
    assert.equal(h.ctrl.isActive(), true);
    assert.equal(h.fleetRoot.visible, true);
    assert.equal(h.body1.visible, false);
    assert.equal(h.status.textContent, "Multi-robot · 2 robots");

    // 4. Stale SSE frame after ready POST MUST NOT deactivate visuals or uncheck!
    postResponse = {
      ok: true,
      status: 200,
      body: {
        ok: true,
        world_epoch: 1,
        frame_seq: 60,
        payload: { enabled: true, fleet: readyFleet },
      },
    };
    h.checkbox.checked = true;
    await h.checkbox.dispatch("change");
    h.ctrl.update({ world_epoch: 1, frame_seq: 59, multi_robot_enabled: false, fleet: null });
    assert.equal(h.checkbox.checked, true, "stale SSE frame after ready POST must not uncheck");
    assert.equal(h.ctrl.isActive(), true);
    assert.equal(h.fleetRoot.visible, true);

    // 5. Newer authoritative frame with fleet.status === "failed" cleanly unchecks & deactivates!
    h.ctrl.update({
      world_epoch: 1,
      frame_seq: 61,
      multi_robot_enabled: false,
      fleet: { enabled: false, status: "failed", error: "ORT init failed" },
    });
    assert.equal(h.checkbox.checked, false);
    assert.equal(h.ctrl.isActive(), false);
    assert.equal(h.fleetRoot.visible, false);
    assert.equal(h.body1.visible, true);
    assert.equal(h.status.textContent, "Multi-robot failed: ORT init failed");
    assert.equal(h.ctrl.ownsStatus(), true);

    // 6. Re-enable ready, then newer authoritative multi_robot_enabled: false cleanly turns off.
    h.ctrl.update({
      world_epoch: 1,
      frame_seq: 62,
      multi_robot_enabled: true,
      fleet: readyFleet,
    });
    assert.equal(h.ctrl.isActive(), true);
    h.ctrl.update({
      world_epoch: 1,
      frame_seq: 63,
      multi_robot_enabled: false,
      fleet: null,
    });
    assert.equal(h.checkbox.checked, false);
    assert.equal(h.ctrl.isActive(), false);
    assert.equal(h.ctrl.ownsStatus(), false);
    assert.equal(h.fleetRoot.visible, false);
    assert.equal(h.status.textContent, "MuJoCo 3D · Interactive");

    // 7. POST failure surfaces exact `res.data.error` diagnostic from sim-hald!
    postResponse = {
      ok: false,
      status: 503,
      body: {
        ok: false,
        code: "MultiRobotUnavailable",
        error: "skills_dir not configured for multi-robot",
      },
    };
    h.checkbox.checked = true;
    await h.checkbox.dispatch("change");
    assert.equal(h.checkbox.checked, false);
    assert.equal(h.status.textContent, "skills_dir not configured for multi-robot");
    assert.equal(h.ctrl.ownsStatus(), true);
  } finally {
    h.restore();
  }
});

test("Plan A Pillar 1 & 2: safety_reflex hold_current_targets Stop derivation and first-class sim_test UI behavior", async () => {
  const fallProtection = {
    skill_id: "fall_protection",
    display_name: "Fall Protection",
    interface: {
      execution_model: "safety_reflex",
      stop_behavior: "hold_current_targets",
      channels: [],
    },
  };
  const bipedalWalk = {
    skill_id: "bipedal_walk",
    display_name: "Bipedal Walk",
    interface: {
      execution_model: "continuous",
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
  };

  // Pillar 1: pure capability derivation without `operations[]`
  const fpCaps = deriveSkillCapabilities(fallProtection);
  assert.equal(fpCaps.supportsStart, true);
  assert.equal(fpCaps.supportsStop, true);
  assert.equal(fpCaps.supportsSetInput, false);
  assert.equal("hasPublishedOperations" in fpCaps, false);

  const walkCaps = deriveSkillCapabilities(bipedalWalk);
  assert.equal(walkCaps.supportsStart, true);
  assert.equal(walkCaps.supportsStop, true);
  assert.equal(walkCaps.supportsSetInput, true);

  // Pillar 2: pure deriveSkillControlState with first-class `simTest` + Core running sub-skill
  const stSimTest = deriveSkillControlState({
    hasCatalog: true,
    readyOff: false,
    requestInFlight: false,
    selectedId: "fall_protection",
    activeExecution: { skill_id: "bipedal_walk", state: "active", generation: 9 },
    simTest: { active: true, skill_id: "fall_protection", phase: "walking" },
    activeEntry: fallProtection,
  });
  assert.equal(stSimTest.startHidden, true);
  assert.equal(stSimTest.stopHidden, false);
  assert.equal(stSimTest.stopDisabled, false);
  assert.equal(stSimTest.cancelHidden, false);
  assert.equal(stSimTest.cancelDisabled, false);
  assert.equal(stSimTest.slidersEnabled, false);
  assert.equal(stSimTest.phaseLabel, "Auto test");
  assert.equal(
    canSetInput({
      selectedId: "bipedal_walk",
      activeExecution: { skill_id: "bipedal_walk", state: "active", generation: 9 },
      simTest: { active: true, skill_id: "fall_protection", phase: "walking" },
      supportsSetInput: true,
    }),
    false,
  );

  // Pillar 2 DOM integration: initSkillPanel keeps selector on fall_protection and sends { generation: 0 } on Stop/Cancel!
  const origDoc = globalThis.document;
  const origFetch = globalThis.fetch;
  const origEs = globalThis.EventSource;
  const origWin = globalThis.window;

  const ids = [
    ["skill-panel", "section"],
    ["skill-select", "select"],
    ["skill-experimental-note", "p"],
    ["skill-phase-pill", "span"],
    ["skill-start", "button"],
    ["skill-stop", "button"],
    ["skill-cancel", "button"],
    ["pose-prepare", "button"],
    ["skill-status", "p"],
    ["skill-input", "div"],
    ["skill-input-channels", "div"],
    ["skill-input-keys", "p"],
    ["skill-input-status", "span"],
    ["skill-input-zero", "button"],
  ];
  const byId = new Map(ids.map(([id, tag]) => [id, makeMockElement(tag, id)]));
  const posted = [];
  let lastEs = null;

  globalThis.document = {
    getElementById: (id) => byId.get(id) ?? null,
    createElement: (tag) => makeMockElement(tag),
    querySelector: () => null,
    addEventListener() {},
    removeEventListener() {},
  };
  globalThis.window = {
    addEventListener() {},
    removeEventListener() {},
  };
  globalThis.EventSource = class {
    constructor(url) {
      this.url = url;
      this.handlers = new Map();
      lastEs = this;
    }
    addEventListener(name, fn) {
      this.handlers.set(name, fn);
    }
    close() {}
  };
  globalThis.fetch = async (url, init) => {
    const u = String(url);
    if (u === "/api/skills/catalog") {
      return {
        ok: true,
        status: 200,
        headers: new Headers(),
        json: async () => ({ skills: [bipedalWalk, fallProtection] }),
      };
    }
    posted.push({ url: u, body: JSON.parse(init?.body || "{}") });
    return { ok: true, status: 200, headers: new Headers(), json: async () => ({ ok: true }) };
  };
  const panel = initSkillPanel({ initialRetryMs: 20, maxRetryMs: 100 });
  const stream = startAdaptiveEventStream("/api/events");

  try {
    // Load catalog via initial snapshot
    lastEs.handlers.get("snapshot")({
      data: JSON.stringify({
        event_seq: 1,
        core_connected: true,
        stale: false,
        ready_off: true,
        active_release: { catalog_generation: 1 },
        safety: { motion_allowed: true, motion_gate: "ready" },
      }),
    });
    await new Promise((r) => setTimeout(r, 30));
    assert.equal(byId.get("skill-select").children.length, 2);

    // Emit sim_test active for fall_protection while Core executes bipedal_walk (gen 12)!
    lastEs.handlers.get("snapshot")({
      data: JSON.stringify({
        event_seq: 2,
        core_connected: true,
        stale: false,
        ready_off: false,
        active_release: { catalog_generation: 1 },
        safety: { motion_allowed: true, motion_gate: "ready" },
        active_skill: { skill_id: "bipedal_walk", state: "active", generation: 12 },
        sim_test: {
          active: true,
          skill_id: "fall_protection",
          scenario: "push_recovery",
          phase: "walking",
          episode: 1,
          push_seq: 0,
          push_force_n: 0,
        },
      }),
    });

    assert.equal(
      byId.get("skill-select").value,
      "fall_protection",
      "dropdown must sync to sim_test.skill_id instead of Core sub-skill",
    );
    assert.equal(byId.get("skill-phase-pill").textContent, "Auto test");
    assert.equal(byId.get("skill-status").textContent, "Fall Protection · Auto test (walking)");
    assert.equal(byId.get("skill-stop").hidden, false);
    assert.equal(byId.get("skill-stop").disabled, false);
    assert.equal(byId.get("skill-cancel").hidden, false);
    assert.equal(byId.get("skill-cancel").disabled, false);

    // Clicking Stop sends { generation: 0 } (NOT Core's bipedal_walk generation 12!)
    await byId.get("skill-stop").dispatch("click");
    assert.deepEqual(posted[0], { url: "/api/skills/stop", body: { generation: 0 } });

    // Between episodes (active_skill: null, sim_test still active): Release sends /api/control/release { generation: 0 }
    lastEs.handlers.get("snapshot")({
      data: JSON.stringify({
        event_seq: 3,
        core_connected: true,
        stale: false,
        ready_off: true,
        active_release: { catalog_generation: 1 },
        safety: { motion_allowed: true, motion_gate: "ready" },
        active_skill: null,
        sim_test: {
          active: true,
          skill_id: "fall_protection",
          scenario: "push_recovery",
          phase: "resetting_pose",
          episode: 2,
          push_seq: 1,
          push_force_n: 18.0,
        },
      }),
    });
    assert.equal(byId.get("skill-status").textContent, "Fall Protection · Auto test (resetting pose)");
    await byId.get("skill-cancel").dispatch("click");
    assert.deepEqual(posted[1], { url: "/api/control/release", body: { generation: 0 } });

    // When sim_test ends cleanly, UI transitions out of Sim test cleanly.
    lastEs.handlers.get("snapshot")({
      data: JSON.stringify({
        event_seq: 4,
        core_connected: true,
        stale: false,
        ready_off: true,
        active_release: { catalog_generation: 1 },
        safety: { motion_allowed: true, motion_gate: "ready" },
        active_skill: null,
        sim_test: null,
        termination_reason: "stopped",
      }),
    });
    assert.equal(byId.get("skill-phase-pill").textContent, "Standby");
    assert.equal(byId.get("skill-stop").hidden, true);
    assert.equal(byId.get("skill-status").textContent, "Fall Protection · Stopped");
  } finally {
    panel?.stop?.();
    stream?.stop?.();
    globalThis.document = origDoc;
    globalThis.fetch = origFetch;
    globalThis.EventSource = origEs;
    globalThis.window = origWin;
  }
});

test("Multi-robot and single-robot visual parity: contacts stay active and push arrows render unoccluded", () => {
  // 1a: world-view.js must never clear diagnostic_contacts when fleetActive is true.
  const worldViewSrc = readFileSync(
    new URL("../robot-app/web/sim/world-view.js", import.meta.url),
    "utf8",
  );
  assert.match(worldViewSrc, /ctx\.contactsOverlay\.update\(frame\.diagnostic_contacts\)/);
  assert.doesNotMatch(worldViewSrc, /contactsOverlay\.update\(\s*fleetActive\s*\?/);

  // 1b: world-push.js renders unoccluded force arrows (`depthTest: false, depthWrite: false, renderOrder: 2`)
  // for every active robot slot (Slot 0 + companion robots).
  const createdMaterials = [];
  const THREE = {
    Group: class {
      constructor() {
        this.name = "";
        this.visible = true;
        this.children = [];
        this.position = { set(x, y, z) { this.x = x; this.y = y; this.z = z; } };
        this.quaternion = { copy(q) { this.q = q; } };
      }
      add(...nodes) { this.children.push(...nodes); }
    },
    Vector3: class {
      constructor(x = 0, y = 0, z = 0) { this.x = x; this.y = y; this.z = z; }
      set(x, y, z) { this.x = x; this.y = y; this.z = z; return this; }
    },
    Quaternion: class {
      setFromUnitVectors(a, b) { this.a = a; this.b = b; return this; }
    },
    MeshBasicMaterial: class {
      constructor(opts) { Object.assign(this, opts); createdMaterials.push(this); }
    },
    CylinderGeometry: class { translate() {} },
    ConeGeometry: class { translate() {} },
    Mesh: class {
      constructor(geo, mat) {
        this.geometry = geo;
        this.material = mat;
        this.renderOrder = 0;
        this.position = { set(x, y, z) { this.x = x; this.y = y; this.z = z; } };
        this.scale = { set(x, y, z) { this.x = x; this.y = y; this.z = z; } };
      }
    },
  };
  const parent = new THREE.Group();
  const overlay = createPushOverlay(THREE, parent);
  overlay.update([
    { slot: 0, origin: [0.0, 0.0, 0.25], force: [6.0, 0.0, 0.0] },
    { slot: 2, origin: [0.5, -1.2, 0.25], force: [-4.0, 3.0, 0.0] },
  ]);
  const root = parent.children[0];
  assert.equal(root.children.length, 2, "must allocate one arrow per live push across fleet");
  assert.equal(root.children[0].visible, true);
  assert.equal(root.children[1].visible, true);
  // Arrowhead tip must land precisely at the windward physical contact point `origin`
  // (`pivot = origin - totalLen * dirVec`, where `totalLen = shaftLen + headLen`).
  assert.ok(root.children[0].position.x < 0.0, "push along +X must place arrow tail behind origin");
  assert.equal(root.children[0].position.y, 0.0);
  assert.equal(root.children[0].position.z, 0.25);
  assert.ok(root.children[1].position.x > 0.5, "push along -X/+Y must approach from +X/-Y side");
  assert.ok(root.children[1].position.y < -1.2);
  for (const mat of createdMaterials) {
    assert.equal(mat.depthTest, false);
    assert.equal(mat.depthWrite, false);
  }
  for (const pivot of root.children) {
    for (const part of pivot.children) {
      assert.equal(part.renderOrder, 2);
    }
  }
  overlay.update([]);
  assert.equal(root.children[0].visible, false);
  assert.equal(root.children[1].visible, false);
});

test("Floor grid derives its exact extent and center from scene floor plane geometry (zero hardcoded size)", () => {
  // 1. Explicit rectangular MuJoCo floor plane with non-zero center offset
  const rectParsed = {
    visual: { stat: { extent: 2.5 } },
    geoms: [
      { type: "plane", group: 0, pos: [1.5, -0.5, 0.02], size: [7.0, 4.5, 0.1] },
      { type: "box", group: 0, pos: [0, 0, 0.2], size: [0.1, 0.1, 0.1] },
    ],
  };
  const rectBounds = resolveWorldFloorBounds(rectParsed);
  assert.deepEqual(rectBounds, { width: 14.0, depth: 9.0, centerX: 1.5, centerY: -0.5, z: 0.02 });
  const rectGrid = buildMetricFloorGridGeometry(rectBounds.width, rectBounds.depth);
  assert.equal(rectGrid.width, 14.0);
  assert.equal(rectGrid.depth, 9.0);
  let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
  for (let i = 0; i < rectGrid.positions.length; i += 3) {
    minX = Math.min(minX, rectGrid.positions[i]);
    maxX = Math.max(maxX, rectGrid.positions[i]);
    minY = Math.min(minY, rectGrid.positions[i + 1]);
    maxY = Math.max(maxY, rectGrid.positions[i + 1]);
  }
  assert.ok(Math.abs(minX + 7.0) < 1e-5 && Math.abs(maxX - 7.0) < 1e-5);
  assert.ok(Math.abs(minY + 4.5) < 1e-5 && Math.abs(maxY - 4.5) < 1e-5);

  // 2. Infinite MuJoCo plane (`size = [0, 0, ...]`) derives identical span as createGeomMesh
  const infPlane = { type: "plane", group: 0, pos: [0, 0, 0], size: [0, 0, 0.05] };
  const expectedDims = resolvePlaneDimensions(infPlane, 3.2);
  const infBounds = resolveWorldFloorBounds({ visual: { stat: { extent: 3.2 } }, geoms: [infPlane] });
  assert.equal(infBounds.width, expectedDims.width);
  assert.equal(infBounds.depth, expectedDims.depth);

  // 3. No hardcoded `GridHelper(6, 60`, `PlaneGeometry(12, 12)`, `Fog(bgColor, 4.5, 11.5)`,
  //    or `BoxGeometry(0.55, 0.008` in render-core.js
  const renderCoreSrc = readFileSync(
    new URL("../robot-app/web/js/render-core.js", import.meta.url),
    "utf8",
  );
  assert.doesNotMatch(renderCoreSrc, /new THREE\.GridHelper\(\s*6\s*,/);
  assert.doesNotMatch(renderCoreSrc, /new THREE\.PlaneGeometry\(\s*12\s*,\s*12\s*\)/);
  assert.doesNotMatch(renderCoreSrc, /new THREE\.Fog\(\s*bgColor\s*,\s*4\.5\s*,\s*11\.5\s*\)/);
  assert.doesNotMatch(renderCoreSrc, /new THREE\.BoxGeometry\(\s*0\.55\s*,\s*0\.008/);

  // 4. Adaptive 1-2-5 metric grid step scales across micro, studio, and warehouse arenas
  assert.equal(resolveAdaptiveGridCellSizeM(12), 0.1);
  assert.equal(resolveAdaptiveGridCellSizeM(50), 0.5);
  assert.equal(resolveAdaptiveGridCellSizeM(0.5), 0.005);

  // 5. Force arrow dimensions derive strictly from MuJoCo visual scale (zero fixed robot meters)
  const smallVis = extractPushVisualParams({
    stat: { meansize: 0.05, extent: 2.0 },
    scale: { forcewidth: 0.1 },
    map: { force: 0.005 },
  });
  const largeVis = extractPushVisualParams({
    stat: { meansize: 0.5, extent: 20.0 },
    scale: { forcewidth: 0.1 },
    map: { force: 0.005 },
  });
  assert.ok(Math.abs(largeVis.shaftRad / smallVis.shaftRad - 10.0) < 1e-6);
  assert.ok(Math.abs(largeVis.headLen / smallVis.headLen - 10.0) < 1e-6);
  assert.ok(Math.abs(largeVis.maxArrowLen / smallVis.maxArrowLen - 10.0) < 1e-6);

  // 6. Camera policy scales zoom/clip bounds cleanly with robot & arena dimensions
  const smallCam = deriveCameraPolicyFromScene({ robotRadius: 0.12, floorSpan: 10 });
  const largeCam = deriveCameraPolicyFromScene({ robotRadius: 1.2, floorSpan: 80 });
  assert.ok(largeCam.maxDistance > smallCam.maxDistance * 5);
  assert.ok(largeCam.far > largeCam.maxDistance);
  assert.ok(smallCam.near < smallCam.minDistance);

  // 7. Dedicated #skill-eval readout exists in index.html & skill.js (skill-owned, mode-agnostic)
  const indexHtml = readFileSync(
    new URL("../robot-app/web/index.html", import.meta.url),
    "utf8",
  );
  const skillJs = readFileSync(
    new URL("../robot-app/web/js/skill.js", import.meta.url),
    "utf8",
  );
  assert.match(indexHtml, /id="skill-eval"/);
  assert.match(skillJs, /renderSkillEvalBanner/);
  assert.match(skillJs, /Success rate:/);
});
