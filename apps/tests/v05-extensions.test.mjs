/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

import assert from "node:assert/strict";
import test from "node:test";
import { consumeNdjsonStream, parseServerMonotonicHeader } from "../operator-console/web/js/api.js";
import { createRingBuffer, extractJointTelemetry, initMotorCurves } from "../operator-console/web/js/curves.js";
import {
  formatElectrodeIndices,
  initSetupWizard,
  projectImuGate,
  projectTorqueSafety,
  resolveClientDeadlineMs,
} from "../operator-console/web/js/setup.js";
import {
  applyEmergencyStopUpdate,
  formatNetKbps,
  initSystemMonitor,
  mergeEmergencyStopState,
} from "../operator-console/web/js/system.js";
import { formatToolOutcome, formatVoiceAction, initVoice } from "../operator-console/web/js/voice.js";

function makeFakeDom(ids = []) {
  const listeners = new Map();
  const makeEl = (tag = "div", id = "") => {
    const elListeners = new Map();
    const el = {
      tagName: tag.toUpperCase(),
      id,
      className: "",
      textContent: "",
      value: "",
      hidden: false,
      disabled: false,
      open: true,
      width: 300,
      height: 150,
      dataset: {},
      children: [],
      options: [],
      attributes: new Map(),
      append(...nodes) {
        this.children.push(...nodes);
      },
      replaceChildren(...nodes) {
        this.children = [...nodes];
      },
      remove() {},
      setAttribute(k, v) {
        this.attributes.set(k, String(v));
      },
      getAttribute(k) {
        return this.attributes.get(k) ?? null;
      },
      querySelector() {
        return null;
      },
      addEventListener(type, fn) {
        if (!elListeners.has(type)) elListeners.set(type, new Set());
        elListeners.get(type).add(fn);
      },
      dispatchEvent(ev) {
        for (const fn of elListeners.get(ev.type) ?? []) fn(ev);
      },
      click() {
        this.dispatchEvent({ type: "click" });
      },
      getContext() {
        return null;
      },
    };
    return el;
  };

  const elements = new Map(ids.map((id) => [id, makeEl("div", id)]));
  const doc = {
    hidden: false,
    body: { dataset: { consoleInstance: "inst-test-1" } },
    getElementById: (id) => elements.get(id) ?? null,
    querySelector: () => null,
    createElement: (tag) => makeEl(tag),
    addEventListener(type, fn, opts) {
      if (!listeners.has(`doc:${type}`)) listeners.set(`doc:${type}`, new Set());
      const wrapped = opts?.once
        ? (ev) => {
            listeners.get(`doc:${type}`).delete(wrapped);
            fn(ev);
          }
        : fn;
      listeners.get(`doc:${type}`).add(wrapped);
    },
    dispatch(type) {
      for (const fn of [...(listeners.get(`doc:${type}`) ?? [])]) fn({ type });
    },
  };
  const win = {
    addEventListener(type, fn) {
      if (!listeners.has(`win:${type}`)) listeners.set(`win:${type}`, new Set());
      listeners.get(`win:${type}`).add(fn);
    },
    dispatchEvent(ev) {
      for (const fn of [...(listeners.get(`win:${ev.type}`) ?? [])]) fn(ev);
    },
  };
  return { elements, doc, win };
}

function withFakeGlobals(dom, fetchImpl, fn) {
  const prev = {
    document: globalThis.document,
    window: globalThis.window,
    location: globalThis.location,
    fetch: globalThis.fetch,
    CustomEvent: globalThis.CustomEvent,
    requestAnimationFrame: globalThis.requestAnimationFrame,
    cancelAnimationFrame: globalThis.cancelAnimationFrame,
  };
  const rafQueue = new Map();
  let nextRaf = 1;
  globalThis.document = dom.doc;
  globalThis.window = dom.win;
  globalThis.location = { host: "127.0.0.1:18050", protocol: "http:" };
  globalThis.fetch = fetchImpl;
  globalThis.CustomEvent = class {
    constructor(type, init = {}) {
      this.type = type;
      this.detail = init.detail;
    }
  };
  globalThis.requestAnimationFrame = (cb) => {
    const id = nextRaf++;
    const timer = setTimeout(() => {
      rafQueue.delete(id);
      cb(performance.now());
    }, 0);
    rafQueue.set(id, timer);
    return id;
  };
  globalThis.cancelAnimationFrame = (id) => {
    const timer = rafQueue.get(id);
    if (timer) {
      clearTimeout(timer);
      rafQueue.delete(id);
    }
  };
  const restore = () => {
    dom.win.dispatchEvent({ type: "pagehide" });
    for (const timer of rafQueue.values()) clearTimeout(timer);
    rafQueue.clear();
    Object.assign(globalThis, prev);
  };
  return Promise.resolve()
    .then(fn)
    .finally(restore);
}

test("curve ring buffer bounds history and rejects unknown-age (feedback_fresh=null) samples", async () => {
  const ring = createRingBuffer(3);
  ring.push(1);
  ring.push(2);
  ring.push(3);
  ring.push(4);
  assert.deepEqual(ring.values(), [2, 3, 4]);

  const obs = {
    feedback: {
      samples: [
        [
          11,
          "left_hip_pitch_joint",
          {
            Measured: {
              position_rad: 0.125,
              velocity_rad_per_s: -0.5,
              current_a: 1.2,
              temperature_c: 34.5,
            },
          },
        ],
      ],
    },
  };
  const sample = extractJointTelemetry(obs, "left_hip_pitch_joint");
  assert.equal(sample.position, 0.125);
  assert.equal(extractJointTelemetry(obs, "missing_joint"), null);

  const dom = makeFakeDom(["motor-curves", "curve-canvas", "curve-joint", "curve-pause", "curve-clear", "curve-readout"]);
  dom.elements.get("curve-joint").value = "left_hip_pitch_joint";
  await withFakeGlobals(dom, async () => new Response("{}"), async () => {
    initMotorCurves();
    dom.win.dispatchEvent(
      new CustomEvent("onboard-observations", {
        detail: { connected: true, feedback_fresh: null, feedback: obs.feedback },
      }),
    );
    assert.equal(dom.elements.get("curve-readout").textContent, "Sample age unavailable");

    dom.win.dispatchEvent(
      new CustomEvent("onboard-observations", {
        detail: { connected: true, feedback_fresh: true, feedback: obs.feedback },
      }),
    );
    assert.match(dom.elements.get("curve-readout").textContent, /Pos 0\.125 rad/);
  });
});

test("setup projections strictly require server torque_safety with positive valid_for_ms and server imu_gate", () => {
  assert.deepEqual(formatElectrodeIndices([101, 102, 103, 104]), [0, 1, 2, 3]);
  assert.deepEqual(formatElectrodeIndices([]), []);
  assert.deepEqual(formatElectrodeIndices(null), []);

  assert.equal(projectTorqueSafety({ connected: true, feedback_fresh: false }).uiState, "stale");
  assert.equal(
    projectTorqueSafety({
      torque_safety: { state: "torque_off_confirmed", label: "Torque off confirmed (23/23)" },
    }).uiState,
    "stale",
    "missing valid_for_ms must never render green confirmation",
  );
  assert.equal(
    projectTorqueSafety({
      torque_safety: {
        state: "torque_off_confirmed",
        label: "Torque off confirmed (23/23)",
        valid_for_ms: 0,
      },
    }).uiState,
    "stale",
  );
  assert.equal(
    projectTorqueSafety({
      torque_safety: {
        state: "torque_off_confirmed",
        label: "Torque off confirmed (23/23)",
        valid_for_ms: 400,
      },
    }).uiState,
    "available",
  );

  assert.equal(projectImuGate({ connected: false, imu_gate: { passed: true } }), null);
  assert.equal(
    projectImuGate({
      connected: true,
      imu_gate: {
        tilt_deg: 0.4,
        gyro_norm_rad_s: 0.002,
        projected_gravity: [0, 0, -1],
        passed: true,
        valid_for_ms: 0,
        label: "Level and stationary",
      },
    }),
    null,
    "IMU gate with valid_for_ms=0 must be rejected",
  );
  assert.equal(
    projectImuGate({
      connected: true,
      imu_gate: {
        tilt_deg: 0.4,
        gyro_norm_rad_s: 0.002,
        projected_gravity: [0, 0, -1],
        passed: true,
        label: "Level and stationary",
      },
    }),
    null,
    "IMU gate without positive valid_for_ms must be rejected",
  );
  const imu = projectImuGate({
    connected: true,
    imu_gate: {
      tilt_deg: 0.4,
      gyro_norm_rad_s: 0.002,
      projected_gravity: [0, 0, -1],
      passed: true,
      valid_for_ms: 500,
      label: "Level and stationary",
    },
  });
  assert.equal(imu.passed, true);
  assert.equal(imu.validForMs, 500);
});

test("initSetupWizard immediately revokes green torque confirmation on normal EOF, TTL expiry, and tab hide", async () => {
  const ids = [
    "setup-connection",
    "setup-body-status",
    "setup-imu-status",
    "setup-gimbal-status",
    "setup-audio-status",
    "setup-imu-tilt",
    "setup-imu-gyro",
    "setup-imu-gravity",
    "setup-imu-gate",
    "setup-torque-badge",
    "setup-torque-detail",
    "setup-joint-rows",
    "setup-touch-panels",
    "setup-touch-reset",
  ];
  const makeValidFrame = (validForMs = 120) => {
    const serverNow = Math.floor(performance.now()) + 10_000;
    return {
      connected: true,
      feedback_fresh: true,
      server_monotonic_ms: serverNow,
      started: { binding: "m3.2-body", clock: { boot: "boot-1", ns: 1 } },
      feedback: {
        samples: [[1, "left_hip_pitch_joint", { Measured: { position_rad: 0.1, torque_enabled: false } }]],
      },
      torque_safety: {
        state: "torque_off_confirmed",
        label: "Torque off confirmed (1/1)",
        detail: "All verified",
        valid_for_ms: validForMs,
        valid_until_ms: serverNow + validForMs,
        binding: "m3.2-body",
        boot: "boot-1",
        generation: "1",
        axes: [
          {
            id: 1,
            joint: "left_hip_pitch_joint",
            torque_state: "verified_off",
            torque_label: "OFF (verified)",
            valid_for_ms: validForMs,
            valid_until_ms: serverNow + validForMs,
            status_label: "OK",
            fault: false,
          },
        ],
      },
      imu_gate: {
        tilt_deg: 0.2,
        gyro_norm_rad_s: 0.001,
        projected_gravity: [0, 0, -1],
        passed: true,
        valid_for_ms: validForMs,
        valid_until_ms: serverNow + validForMs,
        label: "Level and stationary",
      },
    };
  };

  // Case 1: Live rendered verified_off frame followed by normal stream EOF MUST revoke BOTH
  // overall badge AND per-axis verified_off cells immediately.
  const dom1 = makeFakeDom(ids);
  let streamCalls = 0;
  let closeFirstStream;
  let releaseSecondStream;
  const fetchEof = async (path) => {
    if (path.startsWith("/api/control/observations/stream")) {
      streamCalls += 1;
      if (streamCalls === 1) {
        const frame = makeValidFrame(1000);
        const chunk = new TextEncoder().encode(`${JSON.stringify(frame)}\n`);
        return new Response(
          new ReadableStream({
            start(controller) {
              controller.enqueue(chunk);
              closeFirstStream = () => controller.close();
            },
          }),
          {
            status: 200,
            headers: {
              "Content-Type": "application/x-ndjson",
              "X-Server-Monotonic-Ms": String(frame.server_monotonic_ms),
            },
          },
        );
      }
      // Subsequent reconnect stalls silently.
      return new Response(
        new ReadableStream({
          start(controller) {
            releaseSecondStream = () => controller.close();
          },
        }),
        { status: 200, headers: { "Content-Type": "application/x-ndjson" } },
      );
    }
    return new Response("{}", { status: 200, headers: { "Content-Type": "application/json" } });
  };

  await withFakeGlobals(dom1, fetchEof, async () => {
    initSetupWizard();
    await new Promise((r) => setTimeout(r, 30));
    const badge = dom1.elements.get("setup-torque-badge");
    assert.equal(badge.dataset.state, "available");
    const row = dom1.elements.get("setup-joint-rows").children[0];
    assert.equal(row.children[3].textContent, "OFF (verified)");
    assert.equal(row.children[5].textContent, "OK");
    // Now trigger normal stream EOF while verified_off is displayed.
    closeFirstStream();
    await new Promise((r) => setTimeout(r, 40));
    assert.equal(badge.dataset.state, "stale", "Normal EOF must immediately revoke green badge");
    assert.notEqual(badge.textContent, "Torque off confirmed (1/1)");
    assert.equal(row.children[3].textContent, "OFF (stale)", "Normal EOF must revoke per-axis OFF (verified) cell");
    assert.equal(row.children[5].textContent, "Stale", "Normal EOF must downgrade per-axis OK status");
    if (releaseSecondStream) releaseSecondStream();
  });

  // Case 2: Silent stall past TTL MUST auto-revoke green confirmation and downgrade row text;
  // tab hide (visibilitychange) MUST also revoke both overall badge AND per-axis verified_off cells immediately.
  const dom2 = makeFakeDom(ids);
  let closeHanging;
  const fetchTtl = async (path) => {
    if (path.startsWith("/api/control/observations/stream")) {
      const frame = makeValidFrame(120);
      const chunk = new TextEncoder().encode(`${JSON.stringify(frame)}\n`);
      return new Response(
        new ReadableStream({
          start(controller) {
            controller.enqueue(chunk);
            closeHanging = () => {
              try {
                controller.close();
              } catch {
                // already closed
              }
            };
          },
        }),
        {
          status: 200,
          headers: {
            "Content-Type": "application/x-ndjson",
            "X-Server-Monotonic-Ms": String(frame.server_monotonic_ms),
          },
        },
      );
    }
    return new Response("{}", { status: 200, headers: { "Content-Type": "application/json" } });
  };

  await withFakeGlobals(dom2, fetchTtl, async () => {
    initSetupWizard();
    await new Promise((r) => setTimeout(r, 30));
    const badge = dom2.elements.get("setup-torque-badge");
    assert.equal(badge.dataset.state, "available");
    assert.equal(badge.textContent, "Torque off confirmed (1/1)");

    // Wait past TTL (120ms) with no further frames.
    await new Promise((r) => setTimeout(r, 170));
    assert.equal(badge.dataset.state, "stale", "TTL expiry must automatically revoke green badge");
    const row = dom2.elements.get("setup-joint-rows").children[0];
    assert.equal(row.children[3].textContent, "OFF (stale)", "TTL expiry must downgrade axis cell");
    if (closeHanging) closeHanging();
  });

  // Case 3: Tab hide (visibilitychange -> hidden) while live MUST revoke per-axis OFF (verified) & OK immediately.
  const dom3 = makeFakeDom(ids);
  let closeHideStream;
  const fetchHide = async (path) => {
    if (path.startsWith("/api/control/observations/stream")) {
      const frame = makeValidFrame(2000);
      const chunk = new TextEncoder().encode(`${JSON.stringify(frame)}\n`);
      return new Response(
        new ReadableStream({
          start(controller) {
            controller.enqueue(chunk);
            closeHideStream = () => {
              try {
                controller.close();
              } catch {
                // already closed
              }
            };
          },
        }),
        {
          status: 200,
          headers: {
            "Content-Type": "application/x-ndjson",
            "X-Server-Monotonic-Ms": String(frame.server_monotonic_ms),
          },
        },
      );
    }
    return new Response("{}", { status: 200, headers: { "Content-Type": "application/json" } });
  };
  await withFakeGlobals(dom3, fetchHide, async () => {
    initSetupWizard();
    await new Promise((r) => setTimeout(r, 30));
    const row = dom3.elements.get("setup-joint-rows").children[0];
    assert.equal(row.children[3].textContent, "OFF (verified)");
    assert.equal(row.children[5].textContent, "OK");
    dom3.doc.hidden = true;
    dom3.doc.dispatch("visibilitychange");
    assert.equal(dom3.elements.get("setup-torque-badge").dataset.state, "stale");
    assert.equal(row.children[3].textContent, "OFF (stale)", "Tab hide must immediately revoke per-axis OFF (verified)");
    assert.equal(row.children[5].textContent, "Stale", "Tab hide must immediately downgrade per-axis OK");
    if (closeHideStream) closeHideStream();
  });
});

test("network throughput formatter converts SI bytes/sec to decimal kbps", () => {
  assert.equal(formatNetKbps(1024), "8.2");
  assert.equal(formatNetKbps(125000), "1000.0");
  assert.equal(formatNetKbps(0), "0.0");
  assert.equal(formatNetKbps(undefined), "0.0");
});

test("emergency stop merge is strictly monotonic, rejects stale frames from clearing Unknown, and preempts Clear", async () => {
  let state = { state: "open", latched: false, epoch: 0, confirmed_released: null };
  state = mergeEmergencyStopState(state, {
    state: "stopped_confirmed",
    latched: true,
    epoch: 4,
    confirmed_released: true,
  });
  assert.equal(state.epoch, 4);

  // Stale epoch 3 MUST NOT clear Unknown after Clear lost reply at epoch 4.
  const staleDuringUnknown = applyEmergencyStopUpdate(
    state,
    { state: "stopped_confirmed", latched: true, epoch: 3, confirmed_released: true },
    { unknown: true, unknownAfterGen: 2, sourceGen: 0 },
  );
  assert.equal(staleDuringUnknown.accepted, false);
  assert.equal(staleDuringUnknown.unknown, true);

  // Pre-failure poll (sourceGen=1 < unknownAfterGen=2) at epoch 4 MUST NOT clear Unknown.
  const preFailurePoll = applyEmergencyStopUpdate(
    state,
    { state: "stopped_confirmed", latched: true, epoch: 4, confirmed_released: true },
    { unknown: true, unknownAfterGen: 2, sourceGen: 1 },
  );
  assert.equal(preFailurePoll.accepted, false);
  assert.equal(preFailurePoll.unknown, true);

  // Authoritative post-failure poll (sourceGen=2 >= unknownAfterGen=2) cleanly resolves Unknown.
  const postFailurePoll = applyEmergencyStopUpdate(
    state,
    { state: "open", latched: false, epoch: 4, confirmed_released: null },
    { unknown: true, unknownAfterGen: 2, sourceGen: 2 },
  );
  assert.equal(postFailurePoll.accepted, true);
  assert.equal(postFailurePoll.unknown, false);
  assert.equal(postFailurePoll.state.state, "open");

  // Delayed passive higher-epoch frame (sourceGen=0) MUST NOT clear Unknown.
  const passiveHigherEpoch = applyEmergencyStopUpdate(
    { state: "open", latched: false, epoch: 4, confirmed_released: null },
    { state: "stopped_confirmed", latched: true, epoch: 5, confirmed_released: true },
    { unknown: true, unknownAfterGen: 2, sourceGen: 0 },
  );
  assert.equal(passiveHigherEpoch.accepted, false);
  assert.equal(passiveHigherEpoch.unknown, true);

  // Real initSystemMonitor DOM test:
  // 1) Epoch 4 Latched -> Clear fails -> stale epoch 3 observation arrives -> MUST stay Unknown.
  // 2) While Clear is in-flight, clicking Emergency stop MUST stay enabled, abort Clear, and POST stop-all!
  const dom = makeFakeDom(["emergency-stop", "emergency-stop-clear"]);
  const calls = [];
  let clearAborted = false;
  let resolveSystemPoll;
  const fetchMock = async (path, opts = {}) => {
    calls.push({ path, method: opts.method ?? "GET" });
    if (path === "/api/v1/system") {
      return new Response(
        JSON.stringify({
          ok: true,
          emergency_stop: { state: "stopped_confirmed", latched: true, epoch: 4, confirmed_released: true },
        }),
        { status: 200, headers: { "Content-Type": "application/json" } },
      );
    }
    if (path === "/api/control/stop-all/clear") {
      if (calls.filter((c) => c.path === "/api/control/stop-all/clear").length === 1) {
        // First Clear: hang until aborted by Emergency Stop preemption!
        return await new Promise((_, reject) => {
          opts.signal?.addEventListener("abort", () => {
            clearAborted = true;
            reject(new DOMException("Aborted", "AbortError"));
          });
        });
      }
      throw new Error("network lost");
    }
    if (path === "/api/control/stop-all") {
      return new Response(
        JSON.stringify({
          ok: true,
          emergency_stop: { state: "stopped_confirmed", latched: true, epoch: 5, confirmed_released: true },
        }),
        { status: 200, headers: { "Content-Type": "application/json" } },
      );
    }
    if (resolveSystemPoll) resolveSystemPoll();
    return new Response("{}", { status: 200 });
  };

  await withFakeGlobals(dom, fetchMock, async () => {
    initSystemMonitor();
    await new Promise((r) => setTimeout(r, 20));
    const estopBtn = dom.elements.get("emergency-stop");
    const clearBtn = dom.elements.get("emergency-stop-clear");
    assert.equal(estopBtn.dataset.estopState, "latched");
    assert.equal(clearBtn.hidden, false);

    // Click Clear stop (hangs in flight): Emergency stop button MUST remain enabled!
    clearBtn.click();
    await new Promise((r) => setTimeout(r, 10));
    assert.equal(clearBtn.disabled, true);
    assert.equal(estopBtn.disabled, false, "Emergency stop must NEVER be disabled during Clear");

    // Click Emergency stop during Clear -> aborts Clear and immediately sends POST /api/control/stop-all!
    estopBtn.click();
    await new Promise((r) => setTimeout(r, 20));
    assert.equal(clearAborted, true, "Emergency stop must abort in-flight Clear");
    assert.ok(
      calls.some((c) => c.path === "/api/control/stop-all" && c.method === "POST"),
      "Emergency stop must fire POST /api/control/stop-all immediately during Clear",
    );
    assert.equal(estopBtn.dataset.estopState, "latched");
  });
});

test("voice skill bridge reports typed rejected outcome on prepare HTTP 409 instead of ok:true", async () => {
  const { services } = await import("../operator-console/web/js/bus.js");
  const prevControlInUse = services.controlInUse;
  services.controlInUse = () => false;

  const dom = makeFakeDom(["skill-cancel", "skill-start", "skill-recover"]);
  const store = {
    dom: {
      cancel: dom.elements.get("skill-cancel"),
      sendCommand: dom.elements.get("skill-start"),
      retry: dom.elements.get("skill-recover"),
      speedAxes: [],
    },
    original: undefined,
    task: undefined,
    previousWorldRun: () => false,
    post: async () => ({ status: 409, value: { detail: "The previous run is active or awaiting device handback." } }),
  };
  let displayed = "";
  const callbacks = {
    startMotion: (op) => op(),
    retain: (next) => {
      store.original = next;
    },
    updateUI: () => {},
    display: (msg, detail) => {
      displayed = `${msg} ${detail ?? ""}`.trim();
    },
    findOriginal: async () => {},
  };

  await withFakeGlobals(dom, async () => new Response("{}"), async () => {
    const { createVoiceBridge } = await import("../operator-console/web/js/skill/voice-bridge.js");
    const bridge = createVoiceBridge(store, callbacks);
    bridge.registerVoiceServices();
    const outcome = await services.runVoiceMotion(
      "turn-409",
      { kind: "start", skill_id: "bipedal_walk" },
      { startAvailable: true },
      () => true,
      async () => {},
    );
    assert.equal(outcome.ok, false, "HTTP 409 on prepare MUST return ok:false");
    assert.equal(outcome.status, "rejected");
    assert.match(outcome.message, /previous run is active/i);
    assert.match(displayed, /unconfirmed/i);
  });
  services.controlInUse = prevControlInUse;
});

test("voice action and tool outcome formatters preserve explicit typed statuses without faking Completed", () => {
  assert.equal(formatVoiceAction("select_configured_skill", { kind: "start", skill_id: "bipedal_walk" }), "bipedal_walk");
  assert.equal(formatVoiceAction("emergency_stop", { kind: "emergency_stop" }), "Emergency stop");
  assert.equal(
    formatVoiceAction("motor_jog", { kind: "motor_jog", joint: "left_knee_joint", position_rad: 0.25 }),
    "Jog left_knee_joint to 0.250 rad",
  );
  assert.equal(
    formatVoiceAction("gimbal_point", { kind: "gimbal_point", yaw_deg: 15, pitch_deg: -10 }),
    "Gimbal (15°, -10°)",
  );
  assert.equal(formatVoiceAction("camera_snapshot", { kind: "camera_snapshot" }), "Camera snapshot");
  assert.equal(
    formatToolOutcome(JSON.stringify({ ok: true, status: "released", message: "Emergency stop confirmed." })),
    "Emergency stop confirmed.",
  );
  assert.equal(formatToolOutcome(JSON.stringify({ ok: false, status: "rejected", message: "Camera sharing is off." })), "Rejected: Camera sharing is off.");
  assert.equal(formatToolOutcome(JSON.stringify({ ok: false, status: "busy" })), "Busy");
  assert.equal(formatToolOutcome(JSON.stringify({ ok: true, status: "dispatched" })), "Dispatched");
  assert.equal(formatToolOutcome(JSON.stringify({ ok: true, status: "adopted" })), "Adopted");
  assert.equal(formatToolOutcome(JSON.stringify({ ok: true })), "Unconfirmed");
  assert.equal(formatToolOutcome({ ok: true, status: "adopted", message: "Adopted move." }), "Adopted move.");
  assert.equal(formatToolOutcome({ ok: false, status: "failed", message: "Not adopted." }), "Failed: Not adopted.");
  assert.equal(formatToolOutcome("plain outcome"), "plain outcome");
});

test("Setup hard TTL: delayed first paint past TTL renders Stale, same stream recovers, silent reconnect never extends snapshot, per-axis verified_off expires", async () => {
  const ids = [
    "setup-connection",
    "setup-body-status",
    "setup-imu-status",
    "setup-gimbal-status",
    "setup-audio-status",
    "setup-imu-tilt",
    "setup-imu-gyro",
    "setup-imu-gravity",
    "setup-imu-gate",
    "setup-torque-badge",
    "setup-torque-detail",
    "setup-joint-rows",
    "setup-touch-panels",
    "setup-touch-reset",
  ];
  const makeFrame = (validForMs) => {
    const serverNow = Math.floor(performance.now()) + 20_000;
    return {
      connected: true,
      feedback_fresh: true,
      server_monotonic_ms: serverNow,
      started: { binding: "m3.2-body", clock: { boot: "boot-1", ns: 1 } },
      feedback: {
        samples: [[1, "left_hip_pitch_joint", { Measured: { position_rad: 0.1, torque_enabled: false } }]],
      },
      torque_safety: {
        state: "torque_off_confirmed",
        label: "Torque off confirmed (1/1)",
        detail: "All verified",
        valid_for_ms: validForMs,
        valid_until_ms: serverNow + validForMs,
        binding: "m3.2-body",
        boot: "boot-1",
        generation: "1",
        axes: [
          {
            id: 1,
            joint: "left_hip_pitch_joint",
            torque_state: "verified_off",
            torque_label: "OFF (verified)",
            valid_for_ms: validForMs,
            valid_until_ms: serverNow + validForMs,
            status_label: "OK",
            fault: false,
          },
        ],
      },
      imu_gate: {
        tilt_deg: 0.2,
        gyro_norm_rad_s: 0.001,
        projected_gravity: [0, 0, -1],
        passed: true,
        valid_for_ms: validForMs,
        valid_until_ms: serverNow + validForMs,
        label: "Level and stationary",
      },
    };
  };

  // Counterexample A: delayed paint (>160ms on 120ms TTL) -> Stale (never green), then fresh frame on SAME stream recovers!
  const domA = makeFakeDom(ids);
  let streamController;
  const fetchA = async (path) => {
    if (path.startsWith("/api/control/observations/stream")) {
      const initial = makeFrame(120);
      return new Response(
        new ReadableStream({
          start(controller) {
            streamController = controller;
            controller.enqueue(new TextEncoder().encode(`${JSON.stringify(initial)}\n`));
          },
        }),
        {
          status: 200,
          headers: {
            "Content-Type": "application/x-ndjson",
            "X-Server-Monotonic-Ms": String(initial.server_monotonic_ms),
          },
        },
      );
    }
    return new Response("{}", { status: 200, headers: { "Content-Type": "application/json" } });
  };
  await withFakeGlobals(domA, fetchA, async () => {
    const heldRafs = [];
    globalThis.requestAnimationFrame = (cb) => {
      heldRafs.push(cb);
      return heldRafs.length;
    };
    globalThis.cancelAnimationFrame = () => {};
    const flushRaf = () => {
      const batch = heldRafs.splice(0);
      for (const cb of batch) cb(performance.now());
    };
    initSetupWizard();
    // Wait past 120ms TTL BEFORE first RAF paint runs.
    await new Promise((r) => setTimeout(r, 170));
    flushRaf();
    const badge = domA.elements.get("setup-torque-badge");
    assert.equal(badge.dataset.state, "stale", "Delayed first paint past TTL must render Stale, never green");

    // Same stream delivers a fresh frame -> must schedule paint and recover to green.
    streamController.enqueue(new TextEncoder().encode(`${JSON.stringify(makeFrame(500))}\n`));
    await new Promise((r) => setTimeout(r, 20));
    flushRaf();
    assert.equal(badge.dataset.state, "available", "Fresh frame on the same stream must recover after expiry");
    assert.equal(badge.textContent, "Torque off confirmed (1/1)");
    try {
      streamController.close();
    } catch {
      // closed
    }
  });

  // Counterexample B: Stream 503 -> Snapshot 320ms -> reconnect silent stream at 150ms -> MUST expire by 420ms!
  const domB = makeFakeDom(ids);
  let streamCount = 0;
  let silentController;
  const fetchB = async (path) => {
    if (path.startsWith("/api/control/observations/stream")) {
      streamCount += 1;
      if (streamCount === 1) {
        return new Response("busy", { status: 503 });
      }
      return new Response(
        new ReadableStream({
          start(controller) {
            silentController = controller;
          },
        }),
        { status: 200, headers: { "Content-Type": "application/x-ndjson" } },
      );
    }
    if (path.startsWith("/api/control/observations")) {
      const snap = makeFrame(320);
      return new Response(JSON.stringify(snap), {
        status: 200,
        headers: {
          "Content-Type": "application/json",
          "X-Server-Monotonic-Ms": String(snap.server_monotonic_ms),
        },
      });
    }
    return new Response("{}", { status: 200, headers: { "Content-Type": "application/json" } });
  };
  await withFakeGlobals(domB, fetchB, async () => {
    initSetupWizard();
    await new Promise((r) => setTimeout(r, 40));
    const badge = domB.elements.get("setup-torque-badge");
    assert.equal(badge.dataset.state, "available", "Initial snapshot should confirm torque off");
    await new Promise((r) => setTimeout(r, 380));
    assert.equal(
      badge.dataset.state,
      "stale",
      "Reconnecting a silent stream must never extend an earlier snapshot TTL",
    );
    try {
      silentController?.close();
    } catch {
      // closed
    }
  });

  // Counterexample C: Per-axis OFF (verified) expires independently even when overall state is torque_enabled (valid_for_ms: null).
  const domC = makeFakeDom(ids);
  let ctrlC;
  const serverNowC = Math.floor(performance.now()) + 30_000;
  const partialFrame = {
    connected: true,
    feedback_fresh: true,
    server_monotonic_ms: serverNowC,
    started: { binding: "m3.2-body", clock: { boot: "boot-1", ns: 1 } },
    feedback: {
      samples: [
        [1, "left_hip_pitch_joint", { Measured: { position_rad: 0.1, torque_enabled: false } }],
        [2, "right_hip_pitch_joint", { Measured: { position_rad: 0.1, torque_enabled: true } }],
      ],
    },
    torque_safety: {
      state: "torque_enabled",
      label: "Torque enabled (1 active)",
      detail: "One axis active",
      valid_for_ms: null,
      valid_until_ms: null,
      binding: "m3.2-body",
      boot: "boot-1",
      generation: "1",
      axes: [
        {
          id: 1,
          joint: "left_hip_pitch_joint",
          torque_state: "verified_off",
          torque_label: "OFF (verified)",
          valid_for_ms: 120,
          valid_until_ms: serverNowC + 120,
          status_label: "OK",
          fault: false,
        },
        {
          id: 2,
          joint: "right_hip_pitch_joint",
          torque_state: "enabled",
          torque_label: "ON",
          valid_for_ms: null,
          valid_until_ms: null,
          status_label: "OK",
          fault: false,
        },
      ],
    },
  };
  const fetchC = async (path) => {
    if (path.startsWith("/api/control/observations/stream")) {
      return new Response(
        new ReadableStream({
          start(controller) {
            ctrlC = controller;
            controller.enqueue(new TextEncoder().encode(`${JSON.stringify(partialFrame)}\n`));
          },
        }),
        {
          status: 200,
          headers: {
            "Content-Type": "application/x-ndjson",
            "X-Server-Monotonic-Ms": String(serverNowC),
          },
        },
      );
    }
    return new Response("{}", { status: 200, headers: { "Content-Type": "application/json" } });
  };
  await withFakeGlobals(domC, fetchC, async () => {
    initSetupWizard();
    await new Promise((r) => setTimeout(r, 30));
    const rows = domC.elements.get("setup-joint-rows").children;
    assert.equal(rows[0].children[3].textContent, "OFF (verified)");
    assert.equal(rows[1].children[3].textContent, "ON");
    await new Promise((r) => setTimeout(r, 170));
    assert.equal(
      rows[0].children[3].textContent,
      "OFF (stale)",
      "Per-axis verified_off cell must expire independently even when overall valid_for_ms is null",
    );
    try {
      ctrlC?.close();
    } catch {
      // closed
    }
  });
});

test("E-Stop DOM: delayed passive higher-epoch observation cannot clear Unknown after lost Stop reply", async () => {
  const dom = makeFakeDom(["emergency-stop", "emergency-stop-clear"]);
  let systemPollCount = 0;
  let releasePostFailurePoll;
  const fetchMock = async (path) => {
    if (path === "/api/v1/system") {
      systemPollCount += 1;
      if (systemPollCount === 1) {
        return new Response(
          JSON.stringify({
            ok: true,
            emergency_stop: { state: "open", latched: false, epoch: 4, confirmed_released: null },
          }),
          { status: 200, headers: { "Content-Type": "application/json" } },
        );
      }
      await new Promise((resolve) => {
        releasePostFailurePoll = resolve;
      });
      return new Response(
        JSON.stringify({
          ok: true,
          emergency_stop: { state: "stopped_confirmed", latched: true, epoch: 5, confirmed_released: true },
        }),
        { status: 200, headers: { "Content-Type": "application/json" } },
      );
    }
    if (path === "/api/control/stop-all") {
      throw new Error("connection dropped");
    }
    return new Response("{}", { status: 200, headers: { "Content-Type": "application/json" } });
  };

  await withFakeGlobals(dom, fetchMock, async () => {
    initSystemMonitor();
    await new Promise((r) => setTimeout(r, 20));
    const estopBtn = dom.elements.get("emergency-stop");
    const clearBtn = dom.elements.get("emergency-stop-clear");
    assert.equal(estopBtn.dataset.estopState, "ready");

    // Click Emergency stop -> reply lost -> enters Unknown.
    estopBtn.click();
    await new Promise((r) => setTimeout(r, 20));
    assert.equal(estopBtn.dataset.estopState, "unknown");
    assert.equal(clearBtn.hidden, true);

    // Delayed passive observation with HIGHER epoch 5 arrives -> MUST NOT clear Unknown!
    dom.win.dispatchEvent(
      new CustomEvent("onboard-observations", {
        detail: {
          connected: true,
          emergency_stop: { state: "stopped_confirmed", latched: true, epoch: 5, confirmed_released: true },
        },
      }),
    );
    assert.equal(
      estopBtn.dataset.estopState,
      "unknown",
      "Higher-epoch passive observation frame must never clear Unknown",
    );
    assert.equal(clearBtn.hidden, true);
    if (releasePostFailurePoll) releasePostFailurePoll();
  });
});

test("Voice Stop requires start/original adoption proof and preserves zeroConfirmationRequired on Failed", async () => {
  const { createSpeedController } = await import("../operator-console/web/js/skill/speed.js");
  const { createSkillExecution } = await import("../operator-console/web/js/skill/execution.js");

  const makeHarness = (originalFinalState) => {
    const dom = makeFakeDom([
      "walk-speed",
      "walk-speed-zero",
      "walk-speed-adopted",
      "walk-speed-status",
      "skill-select",
      "skill-start",
      "skill-retry",
      "skill-handback",
      "result",
    ]);
    dom.doc.hasFocus = () => true;
    const makeAxis = (field, targetField, id) => ({
      field,
      targetField,
      input: {
        id,
        value: "0",
        valueAsNumber: 0,
        min: -0.3,
        max: 0.3,
        disabled: false,
        addEventListener: () => {},
      },
      output: { value: "0" },
    });
    const speedAxes = [
      makeAxis("forward_m_per_s", "forward_mm_per_s", "walk-speed-forward"),
      makeAxis("lateral_m_per_s", "lateral_mm_per_s", "walk-speed-lateral"),
      makeAxis("yaw_rad_per_s", "yaw_mrad_per_s", "walk-speed-yaw"),
    ];
    dom.elements.get("skill-select").value = "bipedal_walk";
    const store = {
      dom: {
        speed: dom.elements.get("walk-speed"),
        zeroSpeed: dom.elements.get("walk-speed-zero"),
        adoptedSpeed: dom.elements.get("walk-speed-adopted"),
        speedStatus: dom.elements.get("walk-speed-status"),
        select: dom.elements.get("skill-select"),
        start: dom.elements.get("skill-start"),
        retry: dom.elements.get("skill-retry"),
        handback: dom.elements.get("skill-handback"),
        speedAxes,
      },
      lease: { token: "lease-1" },
      zeroConfirmationRequired: false,
      original: { manual: true, original: [1, 2, 3], action: "submit", skill: "bipedal_walk", pending: false },
      task: { task_id: 7, state: "Active", executions: [10], next_step: 1 },
      busy: false,
      withdrawing: false,
      preparing: false,
      completing: false,
      switching: undefined,
      support: {
        mode: "bipedal_walk",
        grant: "1",
        device_generation: "9",
        phase: "Walking",
        last_adoption: {
          number: "3",
          transaction: { generation: "9", request: "4" },
          commanded_velocity: { forward_m_per_s: 0.25, lateral_m_per_s: 0, yaw_rad_per_s: 0 },
        },
        walk_control: {
          forward_m_per_s: [-0.3, 0.3],
          lateral_m_per_s: [-0.2, 0.2],
          yaw_rad_per_s: [-0.5, 0.5],
        },
      },
      isTaskStateUnconfirmed: () => false,
      isLinkedRun: () => true,
      hasRetainedSwitch: () => false,
      previousWorldRun: () => false,
      controlMode: () => "bipedal_walk",
      supports: () => true,
      motionRequest: async (path) => {
        if (path === "start/prepare") {
          return { status: 200, value: { original: [9, 8, 7], request: [4, 5, 6] } };
        }
        if (path === "start/submit") {
          return { status: 200, value: { execution_id: 42 } };
        }
        if (path === "start/original") {
          return { status: 200, value: { execution_id: 42, state: originalFinalState } };
        }
        throw new Error(`Unexpected motionRequest path: ${path}`);
      },
    };
    let speedCtrl;
    const exec = createSkillExecution(store, {
      retain: (next) => {
        store.original = next;
      },
      updateUI: () => {},
      display: () => {},
      settleStage: (saved, execution, state) => speedCtrl.settleStage(saved, execution, state),
      setFocusTarget: () => {},
      readSupport: async () => ({ ok: true, status: "completed", message: "ok" }),
      setSpeedStatus: (txt) => speedCtrl.setSpeedStatus(txt),
      showUncertain: () => {},
    });
    speedCtrl = createSpeedController(store, {
      updateUI: () => {},
      retain: (next) => {
        store.original = next;
      },
      sendStage: (focus, initial) => exec.sendStage(focus, initial),
      display: () => {},
      showRunDetail: () => {},
    });
    return { dom, store, speedCtrl, exec };
  };

  // Counterexample: start/prepare=200, start/submit=200, start/original=Failed -> MUST report ok:false, status:failed, keep zeroConfirmationRequired=true!
  const domFail = makeFakeDom([
    "walk-speed",
    "walk-speed-zero",
    "walk-speed-adopted",
    "walk-speed-status",
    "skill-select",
    "skill-start",
    "skill-retry",
    "skill-handback",
    "result",
  ]);
  await withFakeGlobals(domFail, async () => new Response("{}"), async () => {
    const failedHarness = makeHarness("Failed");
    failedHarness.speedCtrl.render();
    const scope = failedHarness.speedCtrl.activeSpeedScope();
    const outcome = await failedHarness.speedCtrl.enqueueSpeed(
      scope,
      { forward_m_per_s: 0, lateral_m_per_s: 0, yaw_rad_per_s: 0 },
      true,
      "0123456789abcdef0123456789abcdef",
    );
    assert.equal(outcome.ok, false, "Failed zero-speed adoption must never return ok:true");
    assert.equal(outcome.status, "failed");
    assert.equal(
      failedHarness.store.zeroConfirmationRequired,
      true,
      "Failed zero-speed adoption must keep zeroConfirmationRequired=true to pause heartbeats",
    );
  });

  // Positive case: start/original=Finished -> returns ok:true, status:adopted, clears zeroConfirmationRequired=false.
  const domOk = makeFakeDom([
    "walk-speed",
    "walk-speed-zero",
    "walk-speed-adopted",
    "walk-speed-status",
    "skill-select",
    "skill-start",
    "skill-retry",
    "skill-handback",
    "result",
  ]);
  await withFakeGlobals(domOk, async () => new Response("{}"), async () => {
    const okHarness = makeHarness("Finished");
    okHarness.speedCtrl.render();
    const scope = okHarness.speedCtrl.activeSpeedScope();
    const outcome = await okHarness.speedCtrl.enqueueSpeed(
      scope,
      { forward_m_per_s: 0, lateral_m_per_s: 0, yaw_rad_per_s: 0 },
      true,
      "0123456789abcdef0123456789abcdef",
    );
    assert.equal(outcome.ok, true);
    assert.equal(outcome.status, "adopted");
    assert.equal(okHarness.store.zeroConfirmationRequired, false);
  });
});

test("execution.sendOriginal classifies Interrupted and TimedOut readbacks as ok:false failed", async () => {
  const { createSkillExecution } = await import("../operator-console/web/js/skill/execution.js");
  for (const terminalState of ["Interrupted", "TimedOut"]) {
    const dom = makeFakeDom(["skill-retry", "skill-handback", "result"]);
    const store = {
      dom: {
        retry: dom.elements.get("skill-retry"),
        handback: dom.elements.get("skill-handback"),
      },
      original: { action: "submit", original: [1, 2], request: [3, 4], pending: true },
      task: undefined,
      hasRetainedSwitch: () => false,
      isLinkedRun: () => true,
      postOriginalId: async () => ({ status: 200, headers: new Headers(), value: {} }),
      lookupOriginal: async () => ({
        status: 200,
        value: { task_id: 55, revision: 1, state: terminalState, reason: `ended ${terminalState}`, executions: [] },
      }),
    };
    const exec = createSkillExecution(store, {
      retain: (next) => {
        store.original = next;
      },
      updateUI: () => {},
      display: () => {},
      settleTask: (record) => {
        store.task = record;
      },
      showUncertain: () => {},
    });
    await withFakeGlobals(dom, async () => new Response("{}"), async () => {
      const outcome = await exec.sendOriginal();
      assert.equal(outcome.ok, false, `${terminalState} must return ok:false`);
      assert.equal(outcome.status, "failed");
    });
  }
});

test("initVoice revokes camera_sharing immediately when Camera turns OFF between WS open and Ready", async () => {
  const { services } = await import("../operator-console/web/js/bus.js");
  const prevSample = services.sampleRobotCamera;
  const prevVoiceCtx = services.voiceMotionContext;
  services.sampleRobotCamera = async () => undefined;
  services.voiceMotionContext = () => ({ startAvailable: true });

  const dom = makeFakeDom([
    "voice-open",
    "voice-status",
    "voice-you",
    "voice-assistant",
    "voice-monitor",
    "voice-monitor-status",
    "voice-action",
    "voice-execution",
    "voice-camera-sharing",
    "main-camera",
    "voice-text-form",
    "voice-text-input",
    "voice-text-send",
  ]);
  const canvas = dom.doc.createElement("canvas");
  canvas.hidden = false;
  const cameraPanel = dom.elements.get("main-camera");
  cameraPanel.querySelector = (sel) => {
    if (sel === "canvas:not([hidden])") return canvas.hidden ? null : canvas;
    return null;
  };
  dom.win.isSecureContext = true;

  const sentFrames = [];
  let wsInstance;
  let observerCallback;
  const prevGlobals = {
    WebSocket: globalThis.WebSocket,
    MutationObserver: globalThis.MutationObserver,
    AudioContext: globalThis.AudioContext,
    AudioWorkletNode: globalThis.AudioWorkletNode,
    addEventListener: globalThis.addEventListener,
    navigator: globalThis.navigator,
  };
  class FakeWebSocket {
    static OPEN = 1;
    constructor() {
      this.readyState = 0;
      this.listeners = new Map();
      wsInstance = this;
    }
    addEventListener(type, fn) {
      if (!this.listeners.has(type)) this.listeners.set(type, []);
      this.listeners.get(type).push(fn);
    }
    emit(type, ev = {}) {
      for (const fn of this.listeners.get(type) ?? []) fn(ev);
    }
    send(data) {
      sentFrames.push(JSON.parse(String(data)));
    }
    close() {
      this.readyState = 3;
    }
  }
  globalThis.WebSocket = FakeWebSocket;
  globalThis.MutationObserver = class {
    constructor(cb) {
      observerCallback = cb;
    }
    observe() {}
  };
  globalThis.AudioContext = class {
    constructor(opts) {
      this.sampleRate = opts?.sampleRate ?? 24000;
      this.state = "running";
      this.audioWorklet = { addModule: async () => {} };
    }
    addEventListener() {}
    createMediaStreamSource() {
      return { connect() {} };
    }
    resume() {
      return Promise.resolve();
    }
    close() {
      return Promise.resolve();
    }
  };
  globalThis.AudioWorkletNode = class {
    constructor() {
      this.port = { postMessage() {}, onmessage: null };
    }
  };
  globalThis.addEventListener = (t, fn) => dom.win.addEventListener(t, fn);
  Object.defineProperty(globalThis, "navigator", {
    configurable: true,
    value: {
      mediaDevices: {
        getUserMedia: async () => ({
          getAudioTracks: () => [{ addEventListener() {}, stop() {} }],
          getTracks: () => [{ stop() {} }],
        }),
      },
    },
  });

  try {
    await withFakeGlobals(dom, async () => new Response("{}"), async () => {
      initVoice();
      dom.elements.get("voice-open").click();
      await new Promise((r) => setTimeout(r, 20));
      assert.ok(wsInstance, "WebSocket must be opened");

      // Step 1: WS open sends camera_sharing=true.
      wsInstance.readyState = 1;
      wsInstance.emit("open");
      assert.equal(sentFrames.length, 1);
      assert.equal(sentFrames[0].type, "open");
      assert.equal(sentFrames[0].context.camera_sharing, true);

      // Step 2: User turns Camera OFF BEFORE Relay Ready arrives!
      canvas.hidden = true;
      observerCallback();
      assert.ok(
        sentFrames.some((f) => f.type === "image" && f.jpeg === null),
        "Turning camera OFF before Ready must immediately send {type:image, jpeg:null}",
      );
      const revokes = sentFrames.filter((f) => f.type === "update_context");
      assert.equal(revokes.length, 1, "Turning camera OFF before Ready must immediately send update_context");
      assert.equal(revokes[0].context.camera_sharing, false);

      // Step 3: Relay Ready arrives -> sharing stays OFF!
      wsInstance.emit("message", { data: JSON.stringify({ type: "ready" }) });
      assert.equal(dom.elements.get("voice-camera-sharing").hidden, true);
    });
  } finally {
    services.sampleRobotCamera = prevSample;
    services.voiceMotionContext = prevVoiceCtx;
    globalThis.WebSocket = prevGlobals.WebSocket;
    globalThis.MutationObserver = prevGlobals.MutationObserver;
    globalThis.AudioContext = prevGlobals.AudioContext;
    globalThis.AudioWorkletNode = prevGlobals.AudioWorkletNode;
    globalThis.addEventListener = prevGlobals.addEventListener;
    Object.defineProperty(globalThis, "navigator", { configurable: true, value: prevGlobals.navigator });
  }
});

test("counterexamples: delayed Setup TTL shows 0ms green, missing E-Stop state is rejected, curves break on Fault/NotSampled, and Expired cancel is unknown", async () => {
  // Server had 20 ms remaining (s_emit=5000, valid_until_ms=5020), delayed 100 ms in transit
  // (t_req=1000, X-Server-Monotonic-Ms=5000 -> clockOffset=-4000, receivedAt=1100).
  const deadline = resolveClientDeadlineMs({
    validUntilMs: 5020,
    validForMs: 20,
    clockOffset: -4000,
    receivedAt: 1100,
  });
  assert.equal(deadline, 1020);
  assert.ok(deadline <= 1100, "100 ms delayed frame with 20 ms TTL must be expired on arrival");

  // Missing trusted clock offset or absolute valid_until_ms must fail closed (never grant relative TTL).
  assert.equal(
    resolveClientDeadlineMs({ validUntilMs: null, clockOffset: -4000, receivedAt: 1100 }),
    null,
  );
  assert.equal(
    resolveClientDeadlineMs({ validUntilMs: 5020, clockOffset: null, receivedAt: 1100 }),
    null,
  );

  // Real Headers object missing X-Server-Monotonic-Ms (returns null, NOT Number(null) === 0!)
  // must yield null from parseServerMonotonicHeader and null clockOffset from consumeNdjsonStream
  // even when frame.server_monotonic_ms is present, preventing any 20ms green window on expired frames.
  assert.equal(parseServerMonotonicHeader(new Headers()), null);
  assert.equal(parseServerMonotonicHeader(new Headers({ "X-Server-Monotonic-Ms": "   " })), null);
  assert.equal(parseServerMonotonicHeader(new Headers({ "X-Server-Monotonic-Ms": "-5" })), null);
  assert.equal(parseServerMonotonicHeader(new Headers({ "X-Server-Monotonic-Ms": "5000" })), 5000);

  const streamDom = makeFakeDom([]);
  const seenFrames = [];
  await withFakeGlobals(
    streamDom,
    async () => {
      const payload =
        JSON.stringify({
          server_monotonic_ms: 5000,
          safety: {
            torque: {
              all_off: true,
              state: "verified_off",
              valid_for_ms: 20,
              valid_until_ms: 5020,
              axes: [],
            },
          },
        }) + "\n";
      const body = new ReadableStream({
        start(ctrl) {
          ctrl.enqueue(new TextEncoder().encode(payload));
          ctrl.close();
        },
      });
      // Real Headers with NO X-Server-Monotonic-Ms header.
      return new Response(body, {
        status: 200,
        headers: new Headers({ "Content-Type": "application/x-ndjson" }),
      });
    },
    async () => {
      const status = await consumeNdjsonStream("/api/control/observations/stream", {
        controller: new AbortController(),
        timeoutMs: 5000,
        onFrame: (frame, receivedAt, meta) => seenFrames.push({ frame, receivedAt, meta }),
      });
      assert.equal(status, "eof");
    },
  );
  assert.equal(seenFrames.length, 1);
  assert.equal(seenFrames[0].meta.clockOffset, null);
  assert.equal(
    resolveClientDeadlineMs({
      validUntilMs: seenFrames[0].frame.safety.torque.valid_until_ms,
      clockOffset: seenFrames[0].meta.clockOffset,
      receivedAt: seenFrames[0].receivedAt,
    }),
    null,
    "Missing X-Server-Monotonic-Ms header must fail closed rather than computing 1120ms deadline",
  );

  // Missing explicit E-Stop `state` OR inherited prototype property names must be strictly rejected.
  const latched = { state: "stopped_confirmed", epoch: 5 };
  for (const bad of [
    { epoch: 99 },
    { state: "constructor", epoch: 99 },
    { state: "toString", epoch: 99 },
    { state: "__proto__", epoch: 99 },
    { state: "valueOf", epoch: 99 },
  ]) {
    const res = applyEmergencyStopUpdate(latched, bad);
    assert.equal(res.accepted, false, `must reject invalid E-Stop payload ${JSON.stringify(bad)}`);
    assert.deepEqual(res.state, latched);
  }

  // Fault / NotSampled AND completely missing selected joint must preserve axis identity without
  // silently jumping to another axis or stitching another joint's values onto the plot history.
  const dom = makeFakeDom(["motor-curves", "curve-canvas", "curve-joint", "curve-pause", "curve-clear", "curve-readout"]);
  const selectEl = dom.elements.get("curve-joint");
  selectEl.value = "left_hip_pitch_joint";
  // Simulate browser <select> behavior: replacing children without the current value switches .value to child 0.
  const origReplaceChildren = selectEl.replaceChildren.bind(selectEl);
  selectEl.replaceChildren = (...children) => {
    origReplaceChildren(...children);
    const values = children.map((c) => c.value);
    if (!values.includes(selectEl.value)) {
      selectEl.value = values[0] ?? "";
    }
  };
  await withFakeGlobals(dom, async () => new Response("{}"), async () => {
    initMotorCurves();
    dom.win.dispatchEvent(
      new CustomEvent("onboard-observations", {
        detail: {
          connected: true,
          feedback_fresh: true,
          feedback: {
            samples: [
              [11, "left_hip_pitch_joint", { Measured: { position_rad: 0.25 } }],
              [12, "right_hip_pitch_joint", { Measured: { position_rad: -0.9 } }],
            ],
          },
        },
      }),
    );
    assert.match(dom.elements.get("curve-readout").textContent, /Pos 0\.250 rad/);

    dom.win.dispatchEvent(
      new CustomEvent("onboard-observations", {
        detail: {
          connected: true,
          feedback_fresh: true,
          feedback: {
            samples: [[11, "left_hip_pitch_joint", { Fault: { kind: "NotSampled" } }]],
          },
        },
      }),
    );
    assert.equal(dom.elements.get("curve-readout").textContent, "Not sampled");

    dom.win.dispatchEvent(
      new CustomEvent("onboard-observations", {
        detail: {
          connected: true,
          feedback_fresh: true,
          feedback: {
            samples: [[11, "left_hip_pitch_joint", { Fault: { kind: "Overtemp", detail: "motor overtemp" } }]],
          },
        },
      }),
    );
    assert.equal(dom.elements.get("curve-readout").textContent, "Fault: motor overtemp");

    // Selected joint disappears entirely leaving only right_hip_pitch_joint -> MUST NOT jump to right_hip_pitch_joint!
    dom.win.dispatchEvent(
      new CustomEvent("onboard-observations", {
        detail: {
          connected: true,
          feedback_fresh: true,
          feedback: {
            samples: [[12, "right_hip_pitch_joint", { Measured: { position_rad: -0.9 } }]],
          },
        },
      }),
    );
    assert.equal(
      selectEl.value,
      "left_hip_pitch_joint",
      "Missing selected joint must preserve selection identity instead of jumping to joint 0",
    );
    assert.equal(dom.elements.get("curve-readout").textContent, "Joint unavailable");
  });

  // MSE fMP4 codec change reconnect: server closes stream 1 on SPS change -> client detaches old
  // MediaSource, re-fetches stream 2 with new X-Camera-Codec, and attaches updated SourceBuffer.
  const { runFmp4ReconnectLoop } = await import("../operator-console/web/js/media.js");
  const mediaCtrl = new AbortController();
  const seenMimes = [];
  const states = [];
  let detachCount = 0;
  let attempt = 0;
  await runFmp4ReconnectLoop({
    signal: mediaCtrl.signal,
    format: "H.265",
    eofDelayMs: 5,
    errMinDelayMs: 5,
    isTypeSupported: () => true,
    onState: (text, st) => states.push([text, st]),
    detachMediaSource: () => {
      detachCount += 1;
    },
    fetchStream: async () => {
      attempt += 1;
      const codec = attempt === 1 ? "hvc1.1.6.L90.B0" : "hvc1.1.6.L120.B0";
      return {
        ok: true,
        headers: new Headers({ "X-Camera-Codec": codec }),
        body: { tag: attempt },
      };
    },
    attachMediaSource: async (mime, _body, { onFirstChunk, onLive }) => {
      seenMimes.push(mime);
      onLive();
      onFirstChunk();
      if (attempt >= 2) {
        mediaCtrl.abort();
        return "aborted";
      }
      return "eof";
    },
  });
  assert.deepEqual(seenMimes, [
    'video/mp4; codecs="hvc1.1.6.L90.B0"',
    'video/mp4; codecs="hvc1.1.6.L120.B0"',
  ]);
  assert.equal(detachCount, 2, "Old MediaSource must be torn down before reinitializing new codec");
  assert.ok(
    states.some(([txt, st]) => txt.includes("Reinitializing") && st === "stale"),
    "Transition between codec streams must display stale reinitializing state",
  );

  // 422 Expired during skill cancellation must report { ok: false, status: "unknown" }.
  const { createSkillLifecycle } = await import("../operator-console/web/js/skill/lifecycle.js");
  const lcDom = makeFakeDom([
    "motion-stage",
    "motion-handback",
    "motion-check-handback",
    "motion-retry-release",
    "motion-choices",
    "motion-retry",
  ]);
  lcDom.elements.get("motion-choices").querySelector = () => ({ replaceChildren() {} });
  await withFakeGlobals(lcDom, async () => new Response("{}"), async () => {
    const store = {
      dom: {
        retry: lcDom.elements.get("motion-retry"),
        handback: lcDom.elements.get("motion-handback"),
        checkHandback: lcDom.elements.get("motion-check-handback"),
        retryRelease: lcDom.elements.get("motion-retry-release"),
        stageStatus: lcDom.elements.get("motion-stage"),
      },
      original: { action: "cancel", pending: true, settled: false, manual: false },
      task: undefined,
      lease: null,
      checked: false,
      isLinkedRun: () => false,
      isStopPending: () => true,
      previousWorldRun: () => false,
      isAcceptedCancellationPending: () => false,
    };
    const lc = createSkillLifecycle(store, {
      display() {},
      updateUI() {},
      showStageHistory() {},
      showMotionHandback: async () => null,
      retain() {},
      dropLease() {},
    });
    const expiredOutcome = lc.settleClosedOriginal(
      { status: 422, value: { disposition: "Expired", detail: "window expired" } },
      { withdrawal: true },
    );
    assert.equal(expiredOutcome.ok, false);
    assert.equal(expiredOutcome.status, "unknown");
    const cancelledOutcome = lc.settleClosedOriginal(
      { status: 422, value: { disposition: "Cancelled", detail: "cancelled" } },
      { withdrawal: true },
    );
    assert.equal(cancelledOutcome.ok, true);
    assert.equal(cancelledOutcome.status, "released");
  });
});
