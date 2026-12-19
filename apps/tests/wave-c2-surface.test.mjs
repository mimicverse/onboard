/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

/**
 * Wave C2 surface architectural consolidation tests (`ARCH-OBS-01`, `ARCH-OBS-02`,
 * `ARCH-OBS-07`, `ARCH-OBS-08`).
 */

import test from "node:test";
import assert from "node:assert/strict";

import { readFileSync } from "node:fs";
import {
  createCatalogLoader,
} from "../robot-app/web/js/api.js";
import { deriveSafetyUiState } from "../robot-app/web/js/control-model.js";
import {
  deriveSnapshotPermissions,
  getSnapshotPermissions,
  isOrdinaryMotionAllowed,
} from "../robot-app/web/js/dom.js";
import { initMediaPanel, isMediaPatchPending, patchMediaStream } from "../robot-app/web/js/media.js";
import { initSkillPanel } from "../robot-app/web/js/skill.js";
import { deriveLiveSkillStatus, deriveSkillControlState } from "../robot-app/web/js/skill-model.js";
import {
  buildDisconnectedSnapshot,
  onStateSnapshot,
  startAdaptiveEventStream,
} from "../robot-app/web/js/stream.js";
import { createAgentReplyDeduplicator, initVoicePanel } from "../robot-app/web/js/voice.js";
import { createMultiRobotController } from "../robot-app/web/sim/multi-robot.js";
import { WorldPoseInterpolator } from "../robot-app/web/sim/world-interact.js";

class MiniEl {
  constructor(tag, id = "", registry = null) {
    this.tagName = tag.toUpperCase();
    this.id = id;
    this.type = "";
    this.className = "";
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
    this.title = "";
    if (id && registry) registry.set(id, this);
  }
  set innerHTML(v) {
    if (v === "") this.children = [];
  }
  appendChild(c) {
    this.children.push(c);
    c.parentElement = this;
    return c;
  }
  append(...kids) {
    for (const k of kids) this.appendChild(k);
  }
  addEventListener(type, fn) {
    if (!this.listeners.has(type)) this.listeners.set(type, []);
    this.listeners.get(type).push(fn);
  }
  dispatch(type, ev = {}) {
    const out = [];
    for (const fn of this.listeners.get(type) || []) {
      out.push(fn({ target: this, preventDefault() {}, stopPropagation() {}, ...ev }));
    }
    return out.some((r) => r && typeof r.then === "function") ? Promise.all(out) : undefined;
  }
  setAttribute(k, v) {
    this.attributes[k] = String(v);
  }
  getAttribute(k) {
    return this.attributes[k];
  }
  removeAttribute(k) {
    delete this.attributes[k];
  }
  querySelector(sel) {
    for (const c of this.children) {
      if (c.dataset?.channelId && sel.includes(c.dataset.channelId) && sel.startsWith(c.tagName.toLowerCase())) {
        return c;
      }
      const hit = c.querySelector?.(sel);
      if (hit) return hit;
    }
    return null;
  }
  querySelectorAll(sel) {
    const out = [];
    for (const c of this.children) {
      if (sel === 'input[type="range"]' && c.tagName === "INPUT" && c.type === "range") out.push(c);
      out.push(...(c.querySelectorAll?.(sel) || []));
    }
    return out;
  }
}

function withMockEnv(specs, fetchImpl, extraQuery = {}) {
  const byId = new Map();
  for (const [id, tag] of specs) new MiniEl(tag, id, byId);
  const origDoc = globalThis.document;
  const origWin = globalThis.window;
  const origFetch = globalThis.fetch;
  const origEs = globalThis.EventSource;
  const origRaf = globalThis.requestAnimationFrame;
  let lastEs = null;
  const rafQueue = [];

  globalThis.document = {
    visibilityState: "visible",
    getElementById: (id) => byId.get(id) || null,
    createElement: (tag) => new MiniEl(tag),
    querySelector: (sel) => extraQuery[sel] || null,
    querySelectorAll: () => [],
    addEventListener() {},
    removeEventListener() {},
  };
  globalThis.window = {
    addEventListener() {},
    removeEventListener() {},
    location: { origin: "http://127.0.0.1:8080" },
  };
  globalThis.requestAnimationFrame = (cb) => {
    rafQueue.push(cb);
    return rafQueue.length;
  };
  globalThis.EventSource = class MockEventSource {
    constructor(url) {
      this.url = url;
      this.listeners = new Map();
      lastEs = this;
    }
    addEventListener(type, fn) {
      if (!this.listeners.has(type)) this.listeners.set(type, []);
      this.listeners.get(type).push(fn);
    }
    emit(type, payload) {
      for (const fn of this.listeners.get(type) || []) fn(payload);
    }
    close() {
      this.closed = true;
    }
  };
  globalThis.fetch = fetchImpl;

  return {
    byId,
    getEs: () => lastEs,
    flushRaf() {
      while (rafQueue.length > 0) rafQueue.shift()();
    },
    restore() {
      globalThis.document = origDoc;
      globalThis.window = origWin;
      globalThis.fetch = origFetch;
      globalThis.EventSource = origEs;
      globalThis.requestAnimationFrame = origRaf;
    },
  };
}

test("ARCH-OBS-01: disconnected snapshot revokes clearPermitted and skill UI never defaults to live before SSE", () => {
  const liveLatched = {
    core_connected: true,
    stale: false,
    safety: { estop_latched: true, clear_allowed: true, motion_allowed: false },
  };
  assert.equal(getSnapshotPermissions(liveLatched).clearPermitted, true);
  assert.equal(deriveSafetyUiState(liveLatched, true).action, "clear");

  const disconnected = buildDisconnectedSnapshot(liveLatched, "stream_disconnected");
  assert.equal(disconnected.safety.clear_allowed, false);
  assert.equal(disconnected.permissions.connected, false);
  assert.equal(disconnected.permissions.clearPermitted, false);
  assert.equal(disconnected.permissions.motionAllowed, false);
  assert.equal(isOrdinaryMotionAllowed(disconnected, true), false);
  assert.equal(deriveSafetyUiState(disconnected, true).action, "trip");

  const coldPerms = deriveSnapshotPermissions(null);
  assert.equal(coldPerms.connected, false);
  assert.equal(coldPerms.telemetryFresh, false);
  assert.equal(coldPerms.motionAllowed, false);
  assert.equal(coldPerms.clearPermitted, false);

  const preSseSkill = deriveSkillControlState({
    permissions: coldPerms,
    hasCatalog: true,
    readyOff: true,
    selectedId: "walk",
    activeExecution: null,
    simTest: null,
  });
  assert.equal(preSseSkill.startDisabled, true);
  assert.equal(preSseSkill.phaseLabel, "Offline");
});

test("ARCH-OBS-07: SSE atomic version gating rejects out-of-order frames before RAF and WorldPoseInterpolator rejects stale epochs", () => {
  const env = withMockEnv([], async () => ({ ok: true, status: 200, text: async () => "{}" }));
  const seen = [];
  const stream = startAdaptiveEventStream("/api/events");
  const unsub = onStateSnapshot((snap) => {
    if (snap && !snap.sse_disconnected) seen.push([snap.world_epoch, snap.event_seq]);
  });
  try {
    const es = env.getEs();
    assert.ok(es, "EventSource created");
    // Deliver 4 frames BEFORE any RAF flushes: (1,100) -> (2,5) -> (2,4) -> (1,101).
    const send = (world_epoch, event_seq, frame_seq) =>
      es.emit("snapshot", {
        data: JSON.stringify({
          core_connected: true,
          stale: false,
          world_epoch,
          event_seq,
          frame_seq,
          safety: { estop_latched: false, motion_allowed: true, clear_allowed: false },
        }),
      });
    send(1, 100, 100);
    send(2, 5, 5);
    send(2, 4, 4);
    send(1, 101, 101);
    env.flushRaf();
    assert.deepEqual(seen, [[2, 5]], "stale (2,4) and (1,101) rejected atomically before RAF");

    // Verify with WorldPoseInterpolator as well (nbody=2 => 1 movable body, 7 floats).
    const interp = new WorldPoseInterpolator(2);
    assert.equal(interp.ingest({ worldEpoch: 1, frameSeq: 100, bodyPosesFlat: [1, 0, 0, 1, 0, 0, 0], nowMs: 10 }).accepted, true);
    assert.equal(interp.ingest({ worldEpoch: 2, frameSeq: 5, bodyPosesFlat: [2, 0, 0, 1, 0, 0, 0], nowMs: 20 }).accepted, true);
    assert.equal(interp.ingest({ worldEpoch: 2, frameSeq: 4, bodyPosesFlat: [9, 0, 0, 1, 0, 0, 0], nowMs: 30 }).accepted, false);
    assert.equal(interp.ingest({ worldEpoch: 1, frameSeq: 101, bodyPosesFlat: [8, 0, 0, 1, 0, 0, 0], nowMs: 40 }).accepted, false);
    assert.equal(interp.worldEpoch, 2);
    assert.equal(interp.displayedFrameSeq, 5);
    assert.equal(interp.currentPoses[1].pos[0], 2);

    // Next monotonic frame in epoch 2 succeeds and reaches subscriber.
    send(2, 6, 6);
    env.flushRaf();
    assert.deepEqual(seen, [[2, 5], [2, 6]]);
  } finally {
    unsub();
    stream.stop();
    env.restore();
  }
});

test("ARCH-OBS-07: multi-robot unified versioned state machine prevents late HTTP loading from regressing SSE ready", async () => {
  let resolveToggle = null;
  const viewTools = new MiniEl("div");
  const statusEl = new MiniEl("span");
  const env = withMockEnv(
    [],
    async (url) => {
      if (String(url).includes("/api/simulation/world/multi-robot")) {
        const body = {
          ok: true,
          world_epoch: 1,
          frame_seq: 50,
          payload: { enabled: true, fleet: { enabled: false, status: "loading" } },
        };
        return new Promise((resolve) => {
          resolveToggle = () =>
            resolve({
              ok: true,
              status: 200,
              json: async () => body,
              text: async () => JSON.stringify(body),
            });
        });
      }
      return { ok: true, status: 200, json: async () => ({}), text: async () => "{}" };
    },
    { ".view-tools": viewTools },
  );
  try {
    const fakeThree = {
      Group: class {
        constructor() {
          this.visible = false;
          this.children = [];
        }
        add(c) {
          this.children.push(c);
        }
        remove(c) {
          this.children = this.children.filter((x) => x !== c);
        }
      },
      Matrix4: class {
        compose() {
          return this;
        }
        multiplyMatrices() {
          return this;
        }
      },
      Vector3: class {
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
      Quaternion: class {
        set() {}
      },
      InstancedMesh: class {
        constructor() {
          this.instanceMatrix = { needsUpdate: false };
        }
        setMatrixAt() {}
        dispose() {}
      },
    };
    const ctrl = createMultiRobotController({
      THREE: fakeThree,
      core: { contentRoot: { add() {} }, cameraState: { distance: 2, lookat: [0, 0, 0], fovy: 45 } },
      bodyGroups: new Map([[1, { visible: true, children: [] }]]),
      bodies: [null, { group: { visible: true, children: [] } }],
      status: statusEl,
      baseStatusText: "Ready",
    });
    const checkbox = viewTools.children[0].children[0];
    checkbox.checked = true;
    const clickPromise = checkbox.dispatch("change");

    // SSE overtakes with newer ready frame (epoch=1, frame_seq=52).
    ctrl.update({
      world_epoch: 1,
      frame_seq: 52,
      multi_robot_enabled: true,
      fleet: { enabled: true, status: "ready", robot_count: 2, robot_body_ids: [1], poses: [0, 0, 0.3, 1, 0, 0, 0, 1, 0, 0.3, 1, 0, 0, 0] },
    });
    assert.equal(ctrl.getMode(), "ready");

    // Late HTTP response from frame_seq=50 arrives with status="loading" — MUST NOT regress ready!
    resolveToggle();
    await clickPromise;
    assert.equal(ctrl.getMode(), "ready");
    assert.equal(checkbox.checked, true);
  } finally {
    env.restore();
  }
});

test("ARCH-OBS-02 & ARCH-OBS-08: disconnect invalidates coalesced skill input and stale catalog generation blocks mutations while keeping Stop reachable", async () => {
  let resolveFirstInput = null;
  let catalogGen = 8;
  let omitRelease = false;
  const inputCalls = [];

  const specs = [
    ["skill-panel", "section"],
    ["skill-select", "select"],
    ["skill-experimental-note", "div"],
    ["skill-phase-pill", "span"],
    ["skill-start", "button"],
    ["skill-stop", "button"],
    ["skill-cancel", "button"],
    ["pose-prepare", "button"],
    ["skill-status", "div"],
    ["skill-input", "section"],
    ["skill-input-channels", "div"],
    ["skill-input-keys", "div"],
    ["skill-input-status", "div"],
    ["skill-input-zero", "button"],
  ];

  const env = withMockEnv(specs, async (url, init) => {
    const u = String(url);
    if (u.includes("/api/skills/catalog")) {
      const body = {
        skills: [
          {
            skill_id: "walk",
            display_name: "Walk",
            interface: {
              stop_behavior: "zero_rates",
              channels: [
                {
                  id: "vx",
                  label: "VX",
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
      if (!omitRelease) body.release = { catalog_generation: catalogGen };
      return { ok: true, status: 200, json: async () => body, text: async () => JSON.stringify(body) };
    }
    if (u.includes("/api/skills/input")) {
      const parsed = JSON.parse(init.body);
      inputCalls.push(parsed);
      if (inputCalls.length === 1) {
        return new Promise((resolve) => {
          resolveFirstInput = () =>
            resolve({ ok: true, status: 200, json: async () => ({ ok: true }), text: async () => JSON.stringify({ ok: true }) });
        });
      }
      return { ok: true, status: 200, json: async () => ({ ok: true }), text: async () => JSON.stringify({ ok: true }) };
    }
    return { ok: true, status: 200, json: async () => ({ ok: true }), text: async () => JSON.stringify({ ok: true }) };
  });

  // 1. Verify catalog loader never falsely blesses unversioned payload as matching target generation.
  omitRelease = true;
  const unversionedLoader = createCatalogLoader();
  unversionedLoader.onSnapshot({ core_connected: true, active_release: { catalog_generation: 9 } });
  await new Promise((r) => setTimeout(r, 20));
  assert.equal(unversionedLoader.getCatalog().loaded, true);
  assert.equal(unversionedLoader.getCatalog().generation, null);
  assert.equal(unversionedLoader.getCatalog().targetGeneration, 9);
  assert.equal(unversionedLoader.getCatalog().isCurrent, false);
  unversionedLoader.stop();
  omitRelease = false;

  // 2. Full skill controller test with stream + catalog loader.
  env.byId.get("pose-prepare").dataset.prepareUrl = "/api/skills/prepare-pose";
  const catalogLoader = createCatalogLoader();
  const stream = startAdaptiveEventStream("/api/events");
  const skills = initSkillPanel({ catalogLoader });
  try {
    const es = env.getEs();
    const emitSnap = (snap) => {
      es.emit("snapshot", { data: JSON.stringify(snap) });
      env.flushRaf();
      catalogLoader.onSnapshot(snap);
    };
    const runningSnap = (catGen = 8, seq = 1) => ({
      core_connected: true,
      stale: false,
      world_epoch: 1,
      event_seq: seq,
      frame_seq: seq,
      safety: { estop_latched: false, motion_allowed: true, clear_allowed: false },
      active_release: { catalog_generation: catGen },
      active_skill: {
        skill_id: "walk",
        generation: 77,
        state: "active",
      },
    });

    catalogLoader.onSnapshot(runningSnap(8, 1));
    await new Promise((r) => setTimeout(r, 20));
    emitSnap(runningSnap(8, 1));
    assert.equal(env.byId.get("skill-stop").disabled, false);
    assert.equal(env.byId.get("pose-prepare").disabled, false);

    // Queue cmd:1 (in-flight) and cmd:2 (pending coalesced) via slider input.
    const slider = env.byId.get("skill-input-channels").querySelectorAll('input[type="range"]')[0];
    assert.ok(slider, "slider rendered");
    slider.value = "100";
    slider.dispatch("input");
    slider.value = "200";
    slider.dispatch("input");
    assert.equal(inputCalls.length, 1);

    // Disconnect SSE -> immediately invalidates pending cmd:2, then reconnect with SAME generation 77!
    es.onerror?.();
    const es2 = env.getEs();
    assert.ok(es2, "EventSource present");
    emitSnap(runningSnap(8, 2));
    resolveFirstInput();
    await new Promise((r) => setTimeout(r, 20));
    assert.equal(inputCalls.length, 1, "stale cmd:2 queued before disconnect must NEVER auto-send");

    // Advance catalog_generation 8 -> 9 while server still returns gen 8 -> mutations disabled, Stop stays enabled!
    emitSnap(runningSnap(9, 3));
    await new Promise((r) => setTimeout(r, 20));
    assert.equal(catalogLoader.getCatalog().isCurrent, false);
    assert.equal(catalogLoader.getCatalog().skills.length, 1, "stale catalog labels stay readable");
    assert.equal(env.byId.get("skill-start").disabled, true);
    assert.equal(env.byId.get("pose-prepare").disabled, true);
    assert.equal(env.byId.get("skill-stop").disabled, false, "Stop remains reachable on stale catalog");
  } finally {
    skills.stop();
    stream.stop();
    catalogLoader.stop();
    env.restore();
  }
});

test("Wave 2B Pillar 3: single multiplexed /api/events SSE + reply_seq dedup across WS and SSE", async () => {
  // 1. Unit dedup contract: reply_seq dedups across SSE+WS, fallback key dedups legacy SSE, repeated WS tokens survive.
  const dedup = createAgentReplyDeduplicator();
  assert.equal(dedup.accept({ source: "sse", replySeq: 7, turnId: "t1", kind: "final", text: "Done", done: true }), true);
  assert.equal(dedup.accept({ source: "sse", replySeq: 7, turnId: "t1", kind: "final", text: "Done", done: true }), false);
  assert.equal(dedup.accept({ source: "ws", turnId: "t1", text: "Done", done: true }), false, "WS echo without seq dedups 1:1");
  assert.equal(dedup.accept({ source: "ws", turnId: "t2", text: "Hello", done: false }), true);
  assert.equal(dedup.accept({ source: "ws", turnId: "t2", text: "Hello", done: false }), true, "genuine repeated WS delta survives");
  assert.equal(dedup.accept({ source: "sse", replySeq: 8, turnId: "t2", kind: "delta", text: "Hello", done: false }), false);
  assert.equal(dedup.accept({ source: "sse", turnId: "t3", kind: "final", text: "Fallback", done: true }), true);
  assert.equal(dedup.accept({ source: "sse", turnId: "t3", kind: "final", text: "Fallback", done: true }), false);

  // P0-6: repeated identical tokens (" ", "\n") carrying distinct reply_seq NEVER drop across reordered WS/SSE!
  assert.equal(dedup.accept({ source: "sse", replySeq: 20, turnId: "t4", kind: "delta", text: " ", done: false }), true);
  assert.equal(dedup.accept({ source: "sse", replySeq: 21, turnId: "t4", kind: "delta", text: " ", done: false }), true);
  assert.equal(dedup.accept({ source: "ws", replySeq: 22, turnId: "t4", kind: "delta", text: " ", done: false }), true);
  assert.equal(dedup.accept({ source: "ws", replySeq: 20, turnId: "t4", kind: "delta", text: " ", done: false }), false);
  assert.equal(dedup.accept({ source: "sse", replySeq: 22, turnId: "t4", kind: "delta", text: " ", done: false }), false);
  assert.equal(dedup.accept({ source: "ws", replySeq: 21, turnId: "t4", kind: "delta", text: " ", done: false }), false);

  // 2. Integration: voice.js creates ZERO second EventSource("/api/agent/events") and consumes multiplexed agent_status + agent_reply.
  const createdUrls = [];
  const origWs = globalThis.WebSocket;
  let lastWs = null;
  globalThis.WebSocket = class MockWs {
    static OPEN = 1;
    constructor(url) {
      this.url = url;
      this.readyState = 1;
      lastWs = this;
    }
    send() {}
    close() {
      this.readyState = 3;
    }
  };
  const specs = [
    ["voice-open", "button"],
    ["agent-state-pill", "span"],
    ["voice-status", "p"],
    ["voice-history", "div"],
    ["voice-session-box", "section"],
    ["voice-text-form", "form"],
    ["voice-text-input", "input"],
    ["voice-text-send", "button"],
    ["agent-release-operator", "button"],
  ];
  const env = withMockEnv(specs, async () => ({ ok: true, status: 200, headers: new Headers(), json: async () => ({ skills: [] }) }));
  const OrigEs = globalThis.EventSource;
  globalThis.EventSource = class TrackingEs extends OrigEs {
    constructor(url) {
      super(url);
      createdUrls.push(url);
    }
  };
  globalThis.window.location = { origin: "http://127.0.0.1:8088", host: "127.0.0.1:8088", protocol: "http:" };
  const catalogLoader = createCatalogLoader();
  const voicePanel = initVoicePanel({ catalogLoader });
  const stream = startAdaptiveEventStream("/api/events");
  try {
    const es = env.getEs();
    // Agent connects + WS opens -> STILL only ONE EventSource (/api/events)!
    es.emit("snapshot", {
      data: JSON.stringify({ event_seq: 1, core_connected: true, stale: false, authority: { agent_connected: true, owner: "agent" } }),
    });
    env.flushRaf();
    env.byId.get("voice-open").dispatch("click");
    assert.ok(lastWs);
    assert.deepEqual(createdUrls, ["/api/events"], "must NEVER open a second /api/agent/events EventSource");

    // Initial agent_status replays recent reply_seq=10, then live agent_reply echoes seq=10 and emits seq=11 while WS is open!
    es.emit("agent_status", {
      data: JSON.stringify({
        recent_replies: [{ reply_seq: 10, turn_id: "t10", kind: "final", text: "Initial reply", done: true }],
      }),
    });
    es.emit("agent_reply", {
      data: JSON.stringify({ reply_seq: 10, turn_id: "t10", kind: "final", text: "Initial reply", done: true }),
    });
    es.emit("agent_reply", {
      data: JSON.stringify({ reply_seq: 11, turn_id: "t11", kind: "final", text: "SSE reply while WS open", done: true }),
    });
    const rendered = env.byId.get("voice-history").children.map((el) => el.children[1]?.textContent || "");
    assert.deepEqual(rendered, ["Initial reply", "SSE reply while WS open"]);
  } finally {
    voicePanel?.stop();
    stream.stop();
    catalogLoader.stop();
    globalThis.WebSocket = origWs;
    env.restore();
  }
});

test("Wave 2B Pillar 3: concurrent patchMediaStream pendingPatches prevents Mic+Speaker toggle revert", async () => {
  let resolveMic;
  let resolveSpeaker;
  let callIdx = 0;
  const specs = [
    ["camera-toggle", "button"],
    ["camera-live-dot", "span"],
    ["camera-frame", "div"],
    ["camera-preview-canvas", "canvas"],
    ["camera-status", "span"],
    ["voice-chip-mic", "input"],
    ["voice-chip-speaker", "input"],
    ["voice-chip-vision", "input"],
  ];
  const env = withMockEnv(specs, async () => {
    callIdx += 1;
    if (callIdx === 1) {
      return new Promise((r) => {
        resolveMic = () =>
          r({
            ok: true,
            status: 200,
            headers: new Headers(),
            json: async () => ({
              ok: true,
              media_streams: { web_preview: false, ai_vision: false, recorder: false, mic_enabled: true, speaker_enabled: false },
            }),
          });
      });
    }
    return new Promise((r) => {
      resolveSpeaker = () =>
        r({
          ok: true,
          status: 200,
          headers: new Headers(),
          json: async () => ({
            ok: true,
            media_streams: { web_preview: false, ai_vision: false, recorder: false, mic_enabled: true, speaker_enabled: true },
          }),
        });
    });
  });
  const media = initMediaPanel();
  const stream = startAdaptiveEventStream("/api/events");
  try {
    const p1 = patchMediaStream({ mic_enabled: true });
    const p2 = patchMediaStream({ speaker_enabled: true });
    assert.equal(isMediaPatchPending(), true);
    assert.equal(env.byId.get("voice-chip-mic").checked, true);
    assert.equal(env.byId.get("voice-chip-speaker").checked, true);

    // POST #1 settles first with stale speaker_enabled: false -> MUST NOT revert speaker while POST #2 is pending!
    resolveMic();
    await p1;
    assert.equal(isMediaPatchPending(), true);
    assert.equal(env.byId.get("voice-chip-speaker").checked, true);

    // Stale SSE arrives while POST #2 is still pending -> MUST NOT revert speaker!
    env.getEs().emit("snapshot", {
      data: JSON.stringify({
        event_seq: 1,
        core_connected: true,
        stale: false,
        media_streams: { web_preview: false, ai_vision: false, recorder: false, mic_enabled: true, speaker_enabled: false },
      }),
    });
    env.flushRaf();
    assert.equal(env.byId.get("voice-chip-speaker").checked, true);

    resolveSpeaker();
    await p2;
    assert.equal(isMediaPatchPending(), false);
    assert.equal(env.byId.get("voice-chip-mic").checked, true);
    assert.equal(env.byId.get("voice-chip-speaker").checked, true);
  } finally {
    media.stop();
    stream.stop();
    env.restore();
  }
});

test("Wave 2B Pillar 3 & Round 5 Copy Canon: pure SSE skill status, separate error toast, and zero banned jargon", () => {
  // 1. Pure SSE-derived status renders Auto test, Pose ready, and NEVER duplicates #skill-eval metrics.
  const catalog = [{ skill_id: "walk", display_name: "Walk" }];
  const autoStatus = deriveLiveSkillStatus(
    {
      sim_test: { active: true, skill_id: "walk", phase: "walking" },
      skill_eval: { skill_id: "walk", episodes: 10, passed: 7 },
    },
    { catalog, selectedId: "walk" },
  );
  assert.equal(autoStatus.message, "Walk · Auto test (walking)");
  assert.equal(autoStatus.tone, "warn");
  assert.doesNotMatch(autoStatus.message, /Pass 70%|Success rate/i);

  const poseReady = deriveLiveSkillStatus(
    { motion_mode: "playback", motion_phase: "hold_settled" },
    { catalog, selectedId: "walk" },
  );
  assert.equal(poseReady.message, "Pose ready · Holding entry stance");

  // 2. Round 5 UX Copy Canon static check across real-robot HTML/CSS/JS surfaces.
  const indexHtml = readFileSync(new URL("../robot-app/web/index.html", import.meta.url), "utf8");
  const setupHtml = readFileSync(new URL("../robot-app/web/setup.html", import.meta.url), "utf8");
  const controlModelJs = readFileSync(new URL("../robot-app/web/js/control-model.js", import.meta.url), "utf8");
  const voiceJs = readFileSync(new URL("../robot-app/web/js/voice.js", import.meta.url), "utf8");
  const skillModelJs = readFileSync(new URL("../robot-app/web/js/skill-model.js", import.meta.url), "utf8");

  assert.doesNotMatch(indexHtml, /Robot App|World sync|Release control to agent|Abstraction layers/);
  assert.match(indexHtml, /id="skill-error"/);
  assert.match(indexHtml, /Telemetry sync/);
  assert.match(indexHtml, /Return control to agent/);
  assert.match(indexHtml, /Hardware verification →/);
  assert.doesNotMatch(setupHtml, /Robot App|ActiveRelease/);
  assert.doesNotMatch(controlModelJs, /Emergency stop confirmed by HAL|safety epoch from core|Clear Boot Inhibit/);
  assert.doesNotMatch(voiceJs, /\/api\/agent\/events|audio format negotiation|agent relay/);
  assert.doesNotMatch(skillModelJs, /"Sim test"/);
});

test("Head camera monitor opens by default once video capability is available and stays hidden after Hide", async () => {
  const posted = [];
  let previewFlag = false;
  const specs = [
    ["camera-toggle", "button"],
    ["camera-live-dot", "span"],
    ["camera-frame", "div"],
    ["camera-preview-canvas", "canvas"],
    ["camera-status", "span"],
  ];
  const env = withMockEnv(specs, async (url, init) => {
    const body = JSON.parse(init.body);
    posted.push({ url, body });
    if (typeof body.web_preview === "boolean") previewFlag = body.web_preview;
    return {
      ok: true,
      status: 200,
      headers: new Headers(),
      json: async () => ({
        ok: true,
        media_streams: {
          web_preview: previewFlag,
          ai_vision: false,
          recorder: false,
          mic_enabled: false,
          speaker_enabled: false,
        },
      }),
    };
  });
  const media = initMediaPanel();
  const stream = startAdaptiveEventStream("/api/events");
  try {
    // 1. Before video capability is advertised, do not send a failing patch.
    env.getEs().emit("snapshot", {
      data: JSON.stringify({
        event_seq: 1,
        core_connected: true,
        stale: false,
        media_capabilities: { video: false, snapshot: false, audio: false, host_health: true },
        media_streams: { web_preview: false, ai_vision: false, recorder: false, mic_enabled: false, speaker_enabled: false },
      }),
    });
    env.flushRaf();
    assert.equal(posted.length, 0);

    // 2. Once video capability is available, auto-open Head camera with a single { web_preview: true } patch.
    env.getEs().emit("snapshot", {
      data: JSON.stringify({
        event_seq: 2,
        core_connected: true,
        stale: false,
        media_capabilities: { video: true, snapshot: true, audio: true, host_health: true },
        media_streams: { web_preview: false, ai_vision: false, recorder: false, mic_enabled: false, speaker_enabled: false },
      }),
    });
    env.flushRaf();
    await new Promise((r) => setTimeout(r, 10));
    assert.deepEqual(posted, [{ url: "/api/media/streams", body: { web_preview: true } }]);
    assert.equal(env.byId.get("camera-frame").hidden, false);
    assert.equal(env.byId.get("camera-toggle").textContent, "Hide");

    // 3. Clicking Hide closes Head camera and subsequent SSE snapshots MUST NOT re-open it.
    env.byId.get("camera-toggle").dispatch("click");
    await new Promise((r) => setTimeout(r, 10));
    assert.deepEqual(posted[1], { url: "/api/media/streams", body: { web_preview: false } });
    assert.equal(env.byId.get("camera-frame").hidden, true);
    assert.equal(env.byId.get("camera-toggle").textContent, "Show");

    env.getEs().emit("snapshot", {
      data: JSON.stringify({
        event_seq: 3,
        core_connected: true,
        stale: false,
        media_capabilities: { video: true, snapshot: true, audio: true, host_health: true },
        media_streams: { web_preview: false, ai_vision: false, recorder: false, mic_enabled: false, speaker_enabled: false },
      }),
    });
    env.flushRaf();
    await new Promise((r) => setTimeout(r, 10));
    assert.equal(posted.length, 2, "must not re-open after operator clicked Hide");
    assert.equal(env.byId.get("camera-frame").hidden, true);
  } finally {
    media.stop();
    stream.stop();
    env.restore();
  }
});
