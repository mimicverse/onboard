/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

import test from "node:test";
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";

import { installTestDomParser } from "./xml-dom-polyfill.mjs";
installTestDomParser();

import { DEG_TO_RAD, RAD_TO_DEG, formatDeg } from "../robot-app/web/js/dom.js";
import {
  BODY_SETTLE_EPSILON_DEG,
  deriveSafetyUiState,
  formatEstopTripStatus,
  formatGimbalActionStatus,
  formatPowerHealthPill,
  formatSelectedJointHealth,
  formatSystemLatencyLines,
  isBodyJointValid,
} from "../robot-app/web/js/control-model.js";
import { collectJointAlerts, createJointHighlighter, syncJointAlertBadge } from "../robot-app/web/js/joint-highlight.js";
import { deriveLiveSkillStatus, deriveSkillControlState } from "../robot-app/web/js/skill-model.js";
import { formatVoiceAction } from "../robot-app/web/js/voice-timeline.js";
import { TelemetryStore } from "../robot-app/web/js/telemetry-buffer.js";
import {
  buildUrdfRobotRig,
  parseBinaryStl,
  parseUrdfDocument,
} from "../robot-app/web/js/robot-view.js";
import { initSetup } from "../robot-app/web/js/setup.js";

async function waitFor(predicate, label, timeoutMs = 500) {
  const deadline = Date.now() + timeoutMs;
  while (!predicate()) {
    if (Date.now() >= deadline) throw new Error(`Timed out waiting for: ${label}`);
    await new Promise((r) => setTimeout(r, 5));
  }
}

class MiniElement {
  constructor(tag, id = "", registry = null) {
    this.tagName = tag.toUpperCase();
    this.id = id;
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
  appendChild(child) {
    this.children.push(child);
    child.parentElement = this;
    return child;
  }
  append(...children) {
    for (const c of children) this.appendChild(c);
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
  get lastElementChild() {
    return this.children[this.children.length - 1] || null;
  }
  querySelector(sel) {
    for (const child of this.children) {
      if (child.dataset?.channelId && sel.includes(child.dataset.channelId) && sel.startsWith(child.tagName.toLowerCase())) {
        return child;
      }
      const hit = child.querySelector?.(sel);
      if (hit) return hit;
    }
    return null;
  }
  querySelectorAll(sel) {
    const out = [];
    for (const child of this.children) {
      if (sel === 'input[type="range"]' && child.tagName === "INPUT" && child.type === "range") out.push(child);
      out.push(...(child.querySelectorAll?.(sel) || []));
    }
    return out;
  }
}

function setupMiniDom(specs, fetchImpl, extraQueryMap = {}) {
  const byId = new Map();
  for (const [id, tag] of specs) new MiniElement(tag, id, byId);
  let lastEs = null;
  const origFetch = globalThis.fetch;
  globalThis.document = {
    getElementById: (id) => byId.get(id) || null,
    createElement: (tag) => new MiniElement(tag),
    querySelector: (sel) => extraQueryMap[sel] || null,
    querySelectorAll: () => [],
    addEventListener() {},
    removeEventListener() {},
    hidden: false,
  };
  globalThis.window = {
    location: { origin: "http://127.0.0.1:8088", host: "127.0.0.1:8088", protocol: "http:", pathname: "/", search: "", hash: "" },
    devicePixelRatio: 1,
    addEventListener() {},
    dispatchEvent() {},
  };
  globalThis.requestAnimationFrame = (fn) => {
    fn();
    return 1;
  };
  globalThis.EventSource = class MockEs {
    constructor(url) {
      this.url = url;
      this.handlers = new Map();
      this.closed = false;
      lastEs = this;
    }
    addEventListener(type, fn) {
      this.handlers.set(type, fn);
    }
    close() {
      this.closed = true;
    }
  };
  globalThis.fetch = fetchImpl;
  return {
    byId,
    getLastEs: () => lastEs,
    cleanup() {
      globalThis.fetch = origFetch;
      delete globalThis.document;
      delete globalThis.window;
      delete globalThis.requestAnimationFrame;
      delete globalThis.EventSource;
    },
  };
}

test("GUI Design System v4.0: unified degrees (zero -0.0°), CSS tokens, layout polish, /setup parity, and Agent v4.0 timeline", () => {
  // 1. Unified degree helpers + zero -0.0° normalization
  assert.ok(Math.abs(DEG_TO_RAD * RAD_TO_DEG - 1) < 1e-12);
  assert.equal(BODY_SETTLE_EPSILON_DEG, 0.75);
  assert.equal(formatDeg(-0.0), "0.0°");
  assert.equal(formatDeg(-0.049), "0.0°");
  assert.equal(formatDeg(0.049), "0.0°");
  assert.equal(formatDeg(-0.06), "-0.1°");
  assert.equal(formatDeg(45.25), "45.3°");
  assert.equal(formatDeg(NaN), "—");

  // 2. TelemetryStore records body position in degrees with limits in degrees (matching Head gimbal)
  const store = new TelemetryStore();
  store.ingestSnapshot(
    {
      sample_ns: 1_000_000_000,
      topology: { control_hz: 50, gimbal_axes: [{ role: "yaw", name: "head_yaw_joint", min_rad: -0.5, max_rad: 0.5 }] },
      joints: [
        { name: "left_elbow_joint", position_rad: Math.PI / 6, velocity_rad_per_s: 0.5, valid: true, min_rad: -Math.PI / 2, max_rad: Math.PI / 2 },
      ],
      gimbal: { position_rad: [Math.PI / 12], valid_mask: 0b001, stale: false, stopped: false },
    },
    ["left_elbow_joint"],
  );
  const bodyMeta = store.meta.get("joint:left_elbow_joint:pos");
  assert.equal(bodyMeta.unit, "°");
  assert.ok(Math.abs(bodyMeta.limits.min - -90) < 1e-6);
  assert.ok(Math.abs(bodyMeta.limits.max - 90) < 1e-6);
  assert.ok(Math.abs(store.series.get("joint:left_elbow_joint:pos").latest() - 30) < 1e-4);
  assert.equal(store.meta.get("joint:left_elbow_joint:vel").unit, " rad/s");
  assert.equal(store.meta.get("gimbal:yaw").unit, "°");

  // 3. CSS Design Token Convergence: zero raw hex/rgba outside :root + chip wrap + Firefox disabled + dark checkboxes
  for (const cssFile of ["../robot-app/web/console.css", "../robot-app/web/console-panels.css", "../robot-app/web/console-telemetry.css"]) {
    const raw = readFileSync(new URL(cssFile, import.meta.url), "utf8");
    const stripped = raw.replace(/:root\s*\{[\s\S]*?\}/, "").replace(/url\("data:[^"]+"\)/g, "");
    assert.doesNotMatch(stripped, /#[0-9a-fA-F]{3,8}\b|rgba?\(/, `${cssFile} must not scatter raw colors outside :root`);
  }
  const baseCss = readFileSync(new URL("../robot-app/web/console.css", import.meta.url), "utf8");
  for (const token of ["--h-sm:", "--h-md:", "--h-lg:", "--radius-sm:", "--radius-md:", "--radius-lg:", "--surface-elevated:", "--canvas-bg:", "--danger-latched-bg:", "--warn-solid:"]) {
    assert.ok(baseCss.includes(token), `console.css :root missing token ${token}`);
  }
  const panelsCss = readFileSync(new URL("../robot-app/web/console-panels.css", import.meta.url), "utf8");
  assert.match(panelsCss, /\.voice-tool-chip\s*\{[^}]*flex-wrap:\s*wrap/s);
  assert.match(panelsCss, /#joint-control,\s*#recorder-form\s*\{[^}]*display:\s*grid/s);
  assert.match(panelsCss, /::-moz-range-thumb/);
  assert.match(panelsCss, /:disabled::-moz-range-thumb/);
  const teleCss = readFileSync(new URL("../robot-app/web/console-telemetry.css", import.meta.url), "utf8");
  assert.match(teleCss, /accent-color:\s*var\(--signal\)/);
  assert.match(teleCss, /\.scope-signals-items\s*\{[^}]*scrollbar-width:\s*thin/s);

  // 4. Standby pill consistency + R5-P2-05 zero simulation strings in non-sim HTML/JS + /setup parity
  const indexHtml = readFileSync(new URL("../robot-app/web/index.html", import.meta.url), "utf8");
  assert.doesNotMatch(indexHtml, /simulation/i, "R5-P2-05: index.html must not contain 'simulation'");
  assert.match(indexHtml, /id="skill-phase-pill"[^>]*data-state="idle"/);
  assert.match(indexHtml, /id="observation-gimbal-state"[^>]*data-state="idle"/);
  assert.doesNotMatch(indexHtml, /id="gimbal-bind-body"|id="gimbal-acquire"/);
  assert.match(indexHtml, /id="gimbal-home"/);
  assert.match(indexHtml, /id="gimbal-calibrate"/);
  assert.match(indexHtml, /id="gimbal-stop"/);
  assert.match(indexHtml, /id="jog-position"[^>]*step="0\.5"/);
  const mainJs = readFileSync(new URL("../robot-app/web/js/main.js", import.meta.url), "utf8");
  assert.doesNotMatch(mainJs, /simulation/i, "R5-P2-05: main.js must not compare/embed 'simulation'");
  assert.match(mainJs, /\.backend-tag/);

  const idleSkill = deriveSkillControlState({ hasCatalog: true, readyOff: true, selectedId: "walk", supportsStop: true });
  assert.equal(idleSkill.phaseLabel, "Standby");
  assert.equal(idleSkill.phaseState, "idle");

  const setupHtml = readFileSync(new URL("../robot-app/web/setup.html", import.meta.url), "utf8");
  assert.match(setupHtml, /id="console-reload"\s+class="reload-banner"/);
  assert.doesNotMatch(indexHtml, /id="auth-picker"|id="skill-readonly-cue"/);
  assert.doesNotMatch(setupHtml, /id="auth-picker"/);
  assert.doesNotMatch(setupHtml, /Temp \(°C\)/);
  assert.doesNotMatch(setupHtml, /class="notice|class="no-source|class="core-chip/);
  assert.doesNotMatch(setupHtml, />[123]\.\s/);
  assert.match(setupHtml, /Position \(°\)/);

  // 4b. Extreme Minimalism E-Stop: 1 single #emergency-stop button, zero #emergency-stop-clear / #voice-estop-banner / formatEstopBannerText.
  for (const rel of [
    "../robot-app/web/index.html",
    "../robot-app/web/setup.html",
    "../robot-app/web/console.css",
    "../robot-app/web/console-panels.css",
    "../robot-app/web/js/control-model.js",
    "../robot-app/web/js/control.js",
    "../robot-app/web/js/setup.js",
    "../robot-app/web/js/voice.js",
    "../robot-app/web/js/voice-timeline.js",
  ]) {
    const src = readFileSync(new URL(rel, import.meta.url), "utf8");
    assert.doesNotMatch(
      src,
      /emergency-stop-clear|estop-clear-button|voice-estop-banner|formatEstopBannerText|setEstopBanner|clearEstopBtn/,
      `${rel} must not retain removed secondary E-Stop UI or banner code`,
    );
  }
  assert.match(baseCss, /\.estop-button\[data-estop-state="clear"\]/);
  assert.match(baseCss, /\.estop-button\[data-estop-state="latched"\]/);

  // 5. Agent v4.0 timeline formatting: targets_deg -> °, action: "sequence", reset_pose, wait
  const cat = [{ skill_id: "quadrupedal_walk", display_name: "Quadrupedal Walk", interface: { channels: [] } }];
  assert.equal(
    formatVoiceAction("motor_control", { kind: "motor_control", action: "move", targets_deg: { left_knee_joint: -0.02, right_knee_joint: 18.4 } }, cat),
    "Motor move (left knee joint: 0.0°, right knee joint: 18.4°)",
  );
  assert.equal(
    formatVoiceAction("motor_control", { kind: "motor_control", action: "sequence", sequence_steps: 4 }, cat),
    "Motor sequence (4 steps)",
  );
  assert.equal(
    formatVoiceAction("gimbal_control", { kind: "gimbal_control", action: "sequence", sequence_steps: 1 }, cat),
    "Gimbal sequence (1 step)",
  );
  assert.equal(
    formatVoiceAction("reset_pose", { kind: "reset_pose", preset_id: "quadrupedal_walk" }, cat),
    "Reset pose (Quadrupedal Walk)",
  );
  assert.equal(
    formatVoiceAction("reset_pose", { kind: "reset_pose", preset_id: "stand_ready", display_name: "Standing Ready" }, cat),
    "Reset pose (Standing Ready)",
  );
  assert.equal(
    formatVoiceAction("wait", { kind: "wait", duration_ms: 750 }, cat),
    "Wait (750 ms)",
  );
});

test("R5-P1-30 & R5-P2-06: E-Stop local-latch precedence and honest gimbal feedback + Bind button", () => {
  // R5-P1-30: 503 / dispatched===false / status==="requested" / detailed_status==="requested_unconfirmed"
  // MUST return local-latch error EVEN when confirmation_unknown === true!
  for (const res of [
    { ok: false, status: 503, data: { dispatched: false, confirmation_unknown: true } },
    { ok: true, status: 202, data: { dispatched: false, confirmation_unknown: true } },
    { ok: false, status: 500, data: { status: "requested", confirmation_unknown: true } },
    { ok: false, status: 500, data: { detailed_status: "requested_unconfirmed", confirmation_unknown: true } },
  ]) {
    const out = formatEstopTripStatus(res, null);
    assert.equal(out.tone, "error");
    assert.match(out.message, /latched locally only/i);
  }
  const ok202 = formatEstopTripStatus({ ok: true, status: 202, data: { dispatched: true, hal_confirmed: false } }, null);
  assert.equal(ok202.tone, "warn");
  assert.match(ok202.message, /E-Stop sent.*confirmation pending/i);

  // Honest accepted/in-progress gimbal feedback
  assert.deepEqual(formatGimbalActionStatus("home", { ok: true, data: { ok: true } }), {
    message: "Gimbal home accepted · Waiting for hardware",
    tone: "info",
  });
  assert.deepEqual(formatGimbalActionStatus("calibrate", { ok: true, data: { ok: true } }), {
    message: "Gimbal calibration accepted · In progress",
    tone: "info",
  });
  assert.deepEqual(formatGimbalActionStatus("stop", { ok: true, data: { ok: true, status: "stopping", stop_confirmed: false } }), {
    message: "Gimbal stop accepted · Waiting for confirmation",
    tone: "warn",
  });
  assert.deepEqual(formatGimbalActionStatus("stop", { ok: true, data: { ok: true, status: "stopped", stop_confirmed: true } }), {
    message: "Gimbal stopped",
    tone: "info",
  });
});

test("R5-P1-31: stream.js watchdog ignores malformed JSON and duplicate/non-monotonic event_seq", async () => {
  const harness = setupMiniDom([], async () => ({ ok: true, status: 200, headers: new Headers(), json: async () => ({}) }));
  const { onStateSnapshot, startAdaptiveEventStream } = await import("../robot-app/web/js/stream.js");

  let fakeNow = 5000;
  const seen = [];
  const unsub = onStateSnapshot((s) => seen.push(s));
  const stream = startAdaptiveEventStream("/api/events", { nowFn: () => fakeNow, watchdogPollMs: 15 });

  try {
    const es = harness.getLastEs();
    // Valid snapshot #1 advances lastValidDataMs to 5000
    es.handlers.get("snapshot")({
      data: JSON.stringify({ event_seq: 10, world_epoch: 1, core_connected: true, stale: false, topology: { control_hz: 50 } }),
    });
    assert.equal(stream.getStats().lastValidDataMs, 5000);

    // Advance clock 800 ms and send malformed JSON -> valid data does NOT advance!
    fakeNow = 5800;
    es.handlers.get("snapshot")({ data: "{not valid json" });
    assert.equal(stream.getStats().lastValidDataMs, 5000);

    // Advance clock to 6200 ms and send duplicate event_seq=10 (not strictly > 10!) -> valid data STILL stays 5000!
    fakeNow = 6200;
    es.handlers.get("snapshot")({
      data: JSON.stringify({ event_seq: 10, world_epoch: 1, core_connected: true, stale: false }),
    });
    assert.equal(stream.getStats().lastValidDataMs, 5000);

    // Advance past 1500 ms watchdog (6600 - 5000 >= 1500) -> MUST trip stream_timeout despite recent invalid frames!
    fakeNow = 6600;
    await waitFor(
      () => seen.some((s) => s.sse_disconnected === true && s.disconnect_reason === "stream_timeout"),
      "R5-P1-31 stream_timeout fired despite malformed/duplicate frames",
    );
  } finally {
    unsub();
    stream.stop();
    harness.cleanup();
  }
});

test("R5-P2-01 & R5-P2-04 (Voice): split localAudioEpoch/serverPlaybackEpoch, ws identity guard, and stale catalog discard", async () => {
  let resolveFirstCat;
  let catCall = 0;
  const sockets = [];
  const origWs = globalThis.WebSocket;
  const origAudioCtx = globalThis.AudioContext;

  globalThis.WebSocket = class MockWs {
    static OPEN = 1;
    constructor(url) {
      this.url = url;
      this.readyState = 1;
      sockets.push(this);
    }
    send() {}
    close() {
      this.readyState = 3;
    }
  };
  let audioStarts = 0;
  globalThis.AudioContext = class MockAudioCtx {
    constructor() {
      this.currentTime = 0;
      this.state = "running";
      this.destination = {};
    }
    createBuffer(_ch, frames, rate) {
      return { duration: frames / rate, getChannelData: () => new Float32Array(frames) };
    }
    createBufferSource() {
      return {
        connect() {},
        disconnect() {},
        stop() {},
        start() {
          audioStarts += 1;
        },
      };
    }
    close() {
      return Promise.resolve();
    }
  };

  const harness = setupMiniDom(
    [
      ["voice-open", "button"],
      ["agent-state-pill", "span"],
      ["voice-status", "p"],
      ["voice-history", "div"],
      ["voice-session-box", "section"],
      ["voice-text-form", "form"],
      ["voice-text-input", "input"],
      ["voice-text-send", "button"],
      ["audio-flush", "button"],
    ],
    async (url) => {
      if (String(url) === "/api/skills/catalog") {
        catCall += 1;
        if (catCall === 1) {
          await new Promise((r) => {
            resolveFirstCat = r;
          });
          return { ok: true, status: 200, headers: new Headers(), json: async () => ({ skills: [{ skill_id: "old_skill", display_name: "Old Skill" }] }) };
        }
        return { ok: true, status: 200, headers: new Headers(), json: async () => ({ skills: [{ skill_id: "new_skill", display_name: "New Skill" }] }) };
      }
      return { ok: true, status: 200, headers: new Headers(), json: async () => ({ ok: true }) };
    },
  );
  const { initVoicePanel } = await import("../robot-app/web/js/voice.js");
  const { startAdaptiveEventStream } = await import("../robot-app/web/js/stream.js");
  const voicePanel = initVoicePanel();
  const stream = startAdaptiveEventStream("/api/events");

  try {
    const es = harness.getLastEs();
    // R5-P2-04: While initial catalog fetch #1 is in flight, SSE reports gen=1 then gen=2!
    es.handlers.get("snapshot")({
      data: JSON.stringify({ event_seq: 1, core_connected: true, active_release: { catalog_generation: 1 }, media_streams: { speaker_enabled: true } }),
    });
    es.handlers.get("snapshot")({
      data: JSON.stringify({ event_seq: 2, core_connected: true, active_release: { catalog_generation: 2 }, media_streams: { speaker_enabled: true } }),
    });
    resolveFirstCat();
    await waitFor(() => catCall >= 2, "R5-P2-04 voice re-triggered gen 2 catalog reload after stale gen 1 response");

    // Connect WebSocket #1
    harness.byId.get("voice-open").dispatch("click");
    const ws1 = sockets[0];
    ws1.onmessage({
      data: JSON.stringify({
        type: "status",
        state: "live",
        audio: { input_sample_rate: 16000, output_sample_rate: 24000, channels: 1, encoding: "pcm", sample_format: "s16le", chunk_duration_ms: 50, input_chunk_bytes: 1600 },
      }),
    });
    ws1.onmessage({ data: JSON.stringify({ type: "assistant_turn_start", response_id: "r1", playback_epoch: 5 }) });
    ws1.onmessage({ data: new ArrayBuffer(64) });
    assert.equal(audioStarts, 1);

    // R5-P2-01: Manual flush bumps localAudioEpoch ONLY — server transcript with playback_epoch=5 MUST still be accepted!
    harness.byId.get("audio-flush").dispatch("click");
    ws1.onmessage({ data: JSON.stringify({ type: "transcript_assistant_delta", response_id: "r1", playback_epoch: 5, delta: "Still visible!" }) });
    const historyHtml1 = harness.byId.get("voice-history").children.map((el) => el.children[1]?.textContent || "");
    assert.ok(historyHtml1.some((t) => t.includes("Still visible!")), "manual audio flush must NOT break server transcript epoch");

    // Reconnect (disconnect + connect -> WS #2): serverPlaybackEpoch resets to 0 so new session epoch=1 works, AND stale ws1.onmessage is ignored!
    harness.byId.get("voice-open").dispatch("click"); // disconnect
    harness.byId.get("voice-open").dispatch("click"); // reconnect -> ws2
    const ws2 = sockets[1];
    ws2.onmessage({
      data: JSON.stringify({
        type: "status",
        state: "live",
        audio: { input_sample_rate: 16000, output_sample_rate: 24000, channels: 1, encoding: "pcm", sample_format: "s16le", chunk_duration_ms: 50, input_chunk_bytes: 1600 },
      }),
    });
    ws2.onmessage({ data: JSON.stringify({ type: "assistant_turn_start", response_id: "r2", playback_epoch: 1 }) });
    ws2.onmessage({ data: JSON.stringify({ type: "transcript_assistant_delta", response_id: "r2", playback_epoch: 1, delta: "Fresh session" }) });
    // Stale message on closed ws1 must be ignored (state.ws !== sock)
    ws1.onmessage?.({ data: JSON.stringify({ type: "transcript_assistant_delta", response_id: "r2", playback_epoch: 1, delta: " STALE_WS" }) });
    const historyTexts = harness.byId.get("voice-history").children.map((el) => el.children[1]?.textContent || "");
    assert.ok(historyTexts.includes("Fresh session"), "reconnected WS starting at playback_epoch=1 must accept transcripts");
    assert.equal(historyTexts.some((t) => t.includes("STALE_WS")), false, "stale ws1 onmessage must be ignored");
  } finally {
    voicePanel?.stop();
    stream.stop();
    globalThis.WebSocket = origWs;
    globalThis.AudioContext = origAudioCtx;
    harness.cleanup();
  }
});

test("R5-P2-02: robot-view loads real URDF+STL SSOT kinematics with zero hardcoded shapes and strict validity gating", () => {
  class StubGroup {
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
  const THREE = {
    Group: StubGroup,
    Mesh: StubGroup,
    MeshStandardMaterial: class {},
  };

  // 1. Rejects URDF mesh outside manifest allowlist fail-closed
  const urdfXml = `
    <robot name="m_ssot">
      <link name="base_link">
        <visual>
          <origin xyz="0 0 0" rpy="0 0 0"/>
          <geometry><mesh filename="../meshes/body.stl" scale="1 1 1"/></geometry>
        </visual>
      </link>
      <link name="j1_link"/>
      <link name="head_yaw_link"/>
      <link name="head_pitch_link"/>
      <joint name="j1" type="revolute">
        <parent link="base_link"/><child link="j1_link"/>
        <origin xyz="0 0 0.1" rpy="0 0 0"/><axis xyz="0 1 0"/>
      </joint>
      <joint name="head_yaw_joint" type="revolute">
        <parent link="base_link"/><child link="head_yaw_link"/>
        <origin xyz="0 0 0.2" rpy="0 0 0"/><axis xyz="0 0 1"/>
      </joint>
      <joint name="head_pitch_joint" type="revolute">
        <parent link="head_yaw_link"/><child link="head_pitch_link"/>
        <origin xyz="0 0 0.05" rpy="0 0 0"/><axis xyz="0 1 0"/>
      </joint>
    </robot>
  `;
  const meshUrl = "http://robot.local/meshes/body.stl";
  assert.throws(
    () => parseUrdfDocument(urdfXml, new Set(), "http://robot.local/urdf/robot.urdf"),
    /outside paired asset manifest/,
  );

  // 2. Valid URDF+STL builds distinct per-joint pivots and enforces strict valid / stale / command_only rules
  const parsed = parseUrdfDocument(urdfXml, new Set([meshUrl]), "http://robot.local/urdf/robot.urdf");
  const rig = buildUrdfRobotRig(
    THREE,
    {
      binding: "real-cad",
      joints: {
        j1: { name: "j1", direction: 1, offset_rad: 0.0 },
        head_yaw_joint: { name: "head_yaw_joint", direction: 1, offset_rad: 0.0 },
        head_pitch_joint: { name: "head_pitch_joint", direction: 1, offset_rad: 0.0 },
      },
    },
    parsed,
    new Map([[meshUrl, {}]]),
  );

  // Invalid body joint (valid: false) and stale gimbal must NOT overwrite zero pose
  rig.applyObservation({
    topology: { body_joints: ["j1"], gimbal_axis_joints: ["head_yaw_joint", "head_pitch_joint"] },
    joints: [{ name: "j1", position_rad: 1.2, valid: false }],
    gimbal: { stale: true, valid_mask: 3, position_rad: [0.5, 0.5], commanded_rad: [0.5, 0.5], axis_modes: ["measured", "measured"] },
  });
  assert.equal(rig.jointPivots.get("j1").angle, 0);
  assert.equal(rig.jointPivots.get("head_yaw_joint").angle, 0);

  // Measured yaw + command_only pitch + valid body joint all apply accurately
  rig.applyObservation({
    topology: { body_joints: ["j1", "extra_unmodeled"], gimbal_axis_joints: ["head_yaw_joint", "head_pitch_joint"] },
    joints: [{ name: "j1", position_rad: 0.75, valid: true }],
    gimbal: { stale: false, valid_mask: 1, position_rad: [0.25, 9.9], commanded_rad: [0.0, -0.15], axis_modes: ["measured", "command_only"] },
  });
  assert.equal(rig.jointPivots.get("j1").angle, 0.75);
  assert.equal(rig.jointPivots.get("head_yaw_joint").angle, 0.25);
  assert.equal(rig.jointPivots.get("head_pitch_joint").angle, -0.15);
  assert.deepEqual(rig.getCoverage().unmodeledJoints, ["extra_unmodeled"]);

  // 3. Idempotent floor grounding: Box3 world-space minZ must NOT oscillate across repeated 50 Hz ticks
  let worldOffsetZ = 0;
  const GroundedTHREE = {
    ...THREE,
    Group: class extends StubGroup {
      updateMatrixWorld() {
        if (this.name === "robot_root") worldOffsetZ = this.position.z;
      }
    },
    Box3: class {
      setFromObject() {
        this.min = { z: worldOffsetZ - 0.14 };
        this.max = { z: worldOffsetZ + 0.22 };
        return this;
      }
      isEmpty() {
        return false;
      }
    },
  };
  const gRig = buildUrdfRobotRig(
    GroundedTHREE,
    { binding: "ground-test", joints: { j1: { name: "j1", direction: 1, offset_rad: 0 } } },
    parsed,
    new Map([[meshUrl, {}]]),
  );
  const z0 = gRig.root.position.z;
  assert.ok(Math.abs(z0 - 0.14) < 1e-6, `expected grounded z=0.14, got ${z0}`);
  for (let i = 0; i < 5; i++) {
    gRig.applyObservation({ joints: [{ name: "j1", position_rad: 0.2, valid: true }] });
    assert.ok(
      Math.abs(gRig.root.position.z - 0.14) < 1e-6,
      `groundToFloor oscillated on tick ${i}: z=${gRig.root.position.z}`,
    );
  }

  // 4. Binary STL parser recomputes missing face normal
  const buf = new ArrayBuffer(84 + 50);
  const view = new DataView(buf);
  view.setUint32(80, 1, true);
  // Triangle (0,0,0), (1,0,0), (0,1,0) with zero stored normal -> computed normal (0,0,1)
  view.setFloat32(84 + 24, 1, true);
  view.setFloat32(84 + 40, 1, true);
  const stl = parseBinaryStl(buf);
  assert.ok(Math.abs(stl.normals[2] - 1) < 1e-6);
});

test("R5-P2-03 & R5-P2-04 (Skill): stale input continue flushes exec B and stale late catalog is discarded", async () => {
  let resolveCat1;
  let catCount = 0;
  let resolveInputA;
  let rejectInputA;
  let inputCall = 0;
  const sentInputs = [];

  const makeCat = (id, name, gen) => ({
    release: { catalog_generation: gen },
    skills: [
      {
        skill_id: id,
        display_name: name,
        interface: {
          stop_behavior: "zero_rates",
          channels: [
            { id: "vx", label: "Forward", dynamics: "rate", scale_exp: -3, min_ticks: -500, max_ticks: 500, origin_ticks: 0, default_ticks: 0, step_ticks: 10, ui_step_ticks: 50 },
          ],
        },
      },
    ],
  });

  const harness = setupMiniDom(
    [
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
    ],
    async (url, init) => {
      const u = String(url);
      if (u === "/api/skills/catalog") {
        catCount += 1;
        if (catCount === 1) {
          await new Promise((r) => {
            resolveCat1 = r;
          });
          return { ok: true, status: 200, headers: new Headers(), json: async () => makeCat("stale_walk", "Stale Walk", 1) };
        }
        return { ok: true, status: 200, headers: new Headers(), json: async () => makeCat("fresh_walk", "Fresh Walk", 2) };
      }
      if (u === "/api/skills/input") {
        inputCall += 1;
        const body = JSON.parse(init.body);
        sentInputs.push(body);
        if (inputCall === 1) {
          await new Promise((res, rej) => {
            resolveInputA = res;
            rejectInputA = rej;
          });
        }
        return { ok: true, status: 200, headers: new Headers(), json: async () => ({ ok: true }) };
      }
      return { ok: true, status: 200, headers: new Headers(), json: async () => ({ ok: true }) };
    },
  );
  const { initSkillPanel } = await import("../robot-app/web/js/skill.js");
  const { startAdaptiveEventStream } = await import("../robot-app/web/js/stream.js");
  const panel = initSkillPanel({ initialRetryMs: 20, maxRetryMs: 100 });
  const stream = startAdaptiveEventStream("/api/events");

  try {
    const es = harness.getLastEs();
    // R5-P2-04: Generation advances to 2 while initial catalog fetch #1 is still in flight!
    es.handlers.get("snapshot")({
      data: JSON.stringify({ event_seq: 1, core_connected: true, stale: false, active_release: { catalog_generation: 2 }, safety: { motion_allowed: true, motion_gate: "ready" } }),
    });
    resolveCat1();
    await waitFor(
      () => catCount >= 2 && harness.byId.get("skill-select").children[0]?.value === "fresh_walk",
      "R5-P2-04 stale catalog discarded and fresh gen-2 catalog loaded",
    );

    // Activate execution A (id=100)
    es.handlers.get("snapshot")({
      data: JSON.stringify({
        event_seq: 2,
        core_connected: true,
        stale: false,
        ready_off: false,
        active_release: { catalog_generation: 2 },
        safety: { motion_allowed: true, motion_gate: "ready" },
        active_skill: { skill_id: "fresh_walk", generation: 100, state: "active" },
      }),
    });
    const slider = harness.byId.get("skill-input-channels").querySelector('input[data-channel-id="vx"]');
    assert.ok(slider);

    // Start in-flight input for exec A (generation=100)
    slider.value = "200";
    slider.dispatch("input");
    await waitFor(() => sentInputs.length === 1, "exec A input dispatched");
    assert.equal(sentInputs[0].generation, 100);

    // Execution B (generation=101) starts while exec A's POST is still in flight, AND user drags slider for exec B!
    es.handlers.get("snapshot")({
      data: JSON.stringify({
        event_seq: 3,
        core_connected: true,
        stale: false,
        ready_off: false,
        active_release: { catalog_generation: 2 },
        safety: { motion_allowed: true, motion_gate: "ready" },
        active_skill: { skill_id: "fresh_walk", generation: 101, state: "active" },
      }),
    });
    slider.value = "350";
    slider.dispatch("input");

    // Coalesced sender flushes exec B's input after stale exec A error!
    rejectInputA(new Error("stale exec A failed"));
    await waitFor(() => sentInputs.length === 2, "R5-P2-03 exec B queued input flushed after stale exec A error");
    assert.equal(sentInputs[1].generation, 101);
    assert.equal(sentInputs[1].channels.vx, 350);
    assert.equal(harness.byId.get("skill-input-status").textContent, "Applied");
    void resolveInputA;
  } finally {
    panel?.stop();
    stream.stop();
    harness.cleanup();
  }
});

test("Gimbal 3-button Home/Calibrate/Stop & /setup Behavioral DOM: degree/badge/safety/IMU parity", async () => {
  const posted = [];
  const harness = setupMiniDom(
    [
      ["emergency-stop", "button"],
      ["jog-joint", "select"],
      ["jog-range", "span"],
      ["jog-position", "input"],
      ["jog-value", "output"],
      ["jog-motor-details", "div"],
      ["release-current", "button"],
      ["control-status", "p"],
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
      posted.push({ url: String(url), body });
      return { ok: true, status: 200, headers: new Headers(), json: async () => ({ ok: true }) };
    },
  );
  const { initControlPanel } = await import("../robot-app/web/js/control.js");
  const { startAdaptiveEventStream } = await import("../robot-app/web/js/stream.js");
  initControlPanel();
  const stream = startAdaptiveEventStream("/api/events");
  try {
    const es = harness.getLastEs();
    es.handlers.get("snapshot")({
      data: JSON.stringify({
        event_seq: 1,
        core_connected: true,
        stale: false,
        safety: { motion_allowed: true, motion_gate: "ready" },
        topology: {
          control_hz: 50,
          gimbal_axis_joints: ["head_yaw_joint"],
          gimbal_axes: [{ role: "yaw", name: "head_yaw_joint", min_rad: -0.5, max_rad: 0.5 }],
        },
        joints: [
          { name: "left_knee_joint", position_rad: -0.0001, velocity_rad_per_s: 0, valid: true, min_rad: -1, max_rad: 1 },
        ],
        gimbal: {
          position_rad: [0],
          valid_mask: 0b001,
          stale: false,
          stopped: false,
          commands: { can_home: true, can_calibrate: true, can_move: true, can_stop: true },
        },
      }),
    });
    assert.equal(harness.byId.get("jog-value").textContent, "0.0°");
    assert.equal(harness.byId.get("jog-range").textContent, "-57.3° to 57.3°");
    const kneeRow = harness.byId.get("observation-joints").children.find((li) => li.dataset.joint === "left_knee_joint");
    assert.equal(kneeRow.lastElementChild.textContent, "0.0°");

    await harness.byId.get("gimbal-home").dispatch("click");
    assert.equal(posted.at(-1).body.cmd, "home");
    assert.equal(harness.byId.get("control-status").dataset.tone, "info");
    assert.match(harness.byId.get("control-status").textContent, /home accepted/i);
  } finally {
    stream.stop();
    harness.cleanup();
  }

  // /setup Behavioral DOM: Position (°), .mono-num.num-col cells, .status self-test badges, and single-button E-Stop / Clear Boot Inhibit
  const setupPosts = [];
  const setupHarness = setupMiniDom(
    [
      ["setup-connection", "span"],
      ["emergency-stop", "button"],
      ["setup-selftest-run", "button"],
      ["setup-selftest-results", "ul"],
      ["setup-imu-check", "button"],
      ["setup-imu-tilt", "dd"],
      ["setup-imu-gyro", "dd"],
      ["setup-imu-gravity", "dd"],
      ["setup-imu-gate", "dd"],
      ["setup-imu-result", "p"],
      ["setup-torque-badge", "span"],
      ["setup-joint-rows", "tbody"],
      ["setup-active-release", "p"],
    ],
    async (url, init) => {
      if (init?.method === "POST") {
        setupPosts.push({ url: String(url), body: init.body ? JSON.parse(init.body) : null });
      }
      if (String(url) === "/api/setup/selftest") {
        return {
          ok: true,
          status: 200,
          headers: new Headers(),
          json: async () => ({
            checks: [
              { name: "hal_link", ok: true, detail: "connected" },
              { name: "imu_ready", ok: false, detail: "tilted" },
            ],
          }),
        };
      }
      return { ok: true, status: 200, headers: new Headers(), json: async () => ({ ok: true }) };
    },
  );
  let setupHandle = null;
  try {
    setupHandle = initSetup();
    await waitFor(() => setupHarness.getLastEs() !== null, "setup SSE started");
    setupHarness.getLastEs().handlers.get("snapshot")({
      data: JSON.stringify({
        event_seq: 1,
        core_connected: true,
        stale: false,
        safety: {
          boot_inhibited: true,
          clear_required: true,
          clear_allowed: true,
          estop_epoch: 3,
          fault_mask: 0,
        },
        joints: [
          { name: "left_knee_joint", position_rad: Math.PI / 4, valid: true, torque_on: false, temperature_c: 32, fault: false },
        ],
      }),
    });
    const estopBtn = setupHarness.byId.get("emergency-stop");
    await waitFor(() => estopBtn.dataset.estopState === "clear", "setup switched #emergency-stop to Clear boot inhibit");
    assert.equal(estopBtn.textContent, "Clear boot inhibit");
    assert.equal(estopBtn.title, "Clear hardware boot inhibit");
    estopBtn.dispatch("click");
    await waitFor(() => setupPosts.some((p) => p.url === "/api/estop/clear"), "setup single button dispatches /api/estop/clear");
    assert.equal(setupPosts.at(-1).body.expected_estop_epoch, 3);

    setupHarness.getLastEs().handlers.get("snapshot")({
      data: JSON.stringify({
        event_seq: 2,
        core_connected: true,
        stale: false,
        safety: { clear_required: false, estop_epoch: 4, fault_mask: 0 },
        joints: [
          { name: "left_knee_joint", position_rad: Math.PI / 4, valid: true, torque_on: false, temperature_c: 32, fault: false },
        ],
      }),
    });
    assert.equal(estopBtn.dataset.estopState, "ready");
    assert.equal(estopBtn.textContent, "E-Stop");
    estopBtn.dispatch("click");
    await waitFor(() => setupPosts.some((p) => p.url === "/api/estop/trip"), "setup single button dispatches /api/estop/trip when ready");
    assert.equal(setupPosts.at(-1).body.reason, "setup_ui");

    const row = setupHarness.byId.get("setup-joint-rows").children[0];
    assert.equal(row.children.length, 5);
    assert.equal(row.children[0].className, "mono-num num-col");
    assert.equal(row.children[2].className, "mono-num num-col");
    assert.equal(row.children[2].textContent, "45.0°");
    assert.equal(row.children[3].textContent, "Off");
    assert.equal(row.children[4].textContent, "OK");

    await setupHarness.byId.get("setup-selftest-run").dispatch("click");
    const items = setupHarness.byId.get("setup-selftest-results").children;
    assert.equal(items.length, 2);
    assert.equal(items[0].children[0].className, "status");
    assert.equal(items[0].children[0].dataset.state, "available");
    assert.equal(items[0].children[0].textContent, "Pass");
    assert.equal(items[0].children[1].children[0].textContent, "Hardware link");
    assert.equal(items[1].children[0].dataset.state, "unavailable");
    assert.equal(items[1].children[0].textContent, "Fail");
    assert.equal(items[1].children[1].children[0].textContent, "IMU ready");
  } finally {
    setupHandle?.stop();
    setupHarness.cleanup();
  }
});

test("R1-03 & R1-07: shared startup catalog loader fires strictly 1 request and parseUrdfDocument requires DOMParser", async () => {
  // R1-07: missing DOMParser fails cleanly with an explicit error (no browser regex fallback).
  const savedDomParser = globalThis.DOMParser;
  try {
    globalThis.DOMParser = undefined;
    assert.throws(() => parseUrdfDocument('<robot name="r"><link name="base"/></robot>', new Set()), /DOMParser unavailable/);
  } finally {
    globalThis.DOMParser = savedDomParser;
  }

  // R1-03: page startup with both skill + voice panels sharing one catalogLoader fires strictly 1 request!
  let catalogRequests = 0;
  let currentCatalogGen = 10;
  let currentSkills = [{ skill_id: "stand", display_name: "Stand" }];
  const harness = setupMiniDom(
    [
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
      ["voice-open", "button"],
      ["agent-state-pill", "span"],
      ["voice-status", "p"],
      ["voice-history", "div"],
      ["voice-session-box", "section"],
    ],
    async (url) => {
      if (String(url) === "/api/skills/catalog") {
        catalogRequests += 1;
        return {
          ok: true,
          status: 200,
          headers: new Headers(),
          json: async () => ({
            release: { catalog_generation: currentCatalogGen },
            skills: currentSkills,
          }),
        };
      }
      return { ok: true, status: 200, headers: new Headers(), json: async () => ({ ok: true }) };
    },
  );

  const { createCatalogLoader } = await import("../robot-app/web/js/api.js");
  const { initSkillPanel } = await import("../robot-app/web/js/skill.js");
  const { initVoicePanel } = await import("../robot-app/web/js/voice.js");
  const { onStateSnapshot, startAdaptiveEventStream } = await import("../robot-app/web/js/stream.js");

  const catalogLoader = createCatalogLoader({ retry: true, initialRetryMs: 20, maxRetryMs: 100 });
  const skillPanel = initSkillPanel({ catalogLoader });
  const voicePanel = initVoicePanel({ catalogLoader });
  void catalogLoader.load({ force: false });
  const stream = startAdaptiveEventStream("/api/events");
  let unsubSnap = () => {};

  try {
    await waitFor(
      () => harness.byId.get("skill-select").children.length === 1,
      "shared catalog populated skill selector",
    );
    await new Promise((r) => setTimeout(r, 25));
    assert.equal(catalogRequests, 1, "startup with skill + voice panels must issue strictly 1 catalog request");

    const es = harness.getLastEs();
    // Publish a fresh gen-10 snapshot first so `stream.js`'s cached `latestSnapshot` reflects this test's stream.
    es.handlers.get("snapshot")({
      data: JSON.stringify({ event_seq: 1, core_connected: true, active_release: { catalog_generation: 10 } }),
    });
    unsubSnap = onStateSnapshot((snap) => catalogLoader.onSnapshot(snap));
    await new Promise((r) => setTimeout(r, 15));
    assert.equal(catalogRequests, 1, "initial matching catalog_generation must not refetch");

    currentCatalogGen = 11;
    currentSkills = [
      { skill_id: "stand", display_name: "Stand" },
      { skill_id: "walk", display_name: "Walk" },
    ];
    es.handlers.get("snapshot")({
      data: JSON.stringify({ event_seq: 2, core_connected: true, active_release: { catalog_generation: 11 } }),
    });
    await waitFor(() => harness.byId.get("skill-select").children.length === 2, "generation bump reloaded shared catalog");
    assert.equal(catalogRequests, 2, "catalog_generation bump must issue strictly 1 shared reload");
  } finally {
    unsubSnap();
    skillPanel?.stop();
    voicePanel?.stop();
    catalogLoader.stop();
    stream.stop();
    harness.cleanup();
  }
});

test("Real-robot 3D view: honest full 3D IMU orientation_wxyz (roll+pitch+yaw), gravity fallback, and grounded Z without fabricated XY", async () => {
  const THREE = await import("../robot-app/web/vendor/three/three.module.min.js");
  const parsed = {
    rootLink: "torso",
    links: new Map([
      [
        "torso",
        {
          name: "torso",
          visuals: [{ name: "torso_box", kind: "box", size: [0.2, 0.2, 0.1], origin: { xyz: [0, 0, 0], rpy: [0, 0, 0] }, rgba: [0.7, 0.7, 0.7, 1] }],
          children: [
            {
              name: "hip_pitch",
              type: "revolute",
              parentName: "torso",
              childName: "leg",
              origin: { xyz: [0, 0, 0], rpy: [0, 0, 0] },
              axis: [0, 1, 0],
            },
          ],
        },
      ],
      [
        "leg",
        {
          name: "leg",
          visuals: [{ name: "leg_box", kind: "box", size: [0.06, 0.06, 0.5], origin: { xyz: [0, 0, -0.25], rpy: [0, 0, 0] }, rgba: [0.6, 0.6, 0.8, 1] }],
          children: [],
        },
      ],
    ]),
    joints: new Map(),
  };
  const manifest = { binding: "imu_3d_test", joints: { hip_pitch: { name: "hip_pitch", direction: 1, offset_rad: 0 } } };
  const rig = buildUrdfRobotRig(THREE, manifest, parsed, new Map());

  assert.ok(Math.abs(rig.root.position.z - 0.5) < 1e-4, `expected initial grounded Z=0.50, got ${rig.root.position.z}`);

  // 1. Real 3D IMU quaternion (+90° yaw) rotates attitudeGroup directly without stripping yaw.
  rig.applyObservation({
    imu: { valid: true, projected_gravity: [0, 0, -1], orientation_wxyz: [Math.SQRT1_2, 0, 0, Math.SQRT1_2] },
    joints: [{ name: "hip_pitch", position_rad: 0.4, valid: true, torque_on: true }],
  });
  assert.ok(Math.abs(rig.attitudeGroup.quaternion.w - Math.SQRT1_2) < 1e-5);
  assert.ok(Math.abs(rig.attitudeGroup.quaternion.z - Math.SQRT1_2) < 1e-5);
  assert.equal(rig.root.position.x, 0, "must never fabricate X displacement without real position telemetry");
  assert.equal(rig.root.position.y, 0, "must never fabricate Y displacement without real position telemetry");
  assert.ok(rig.root.position.z < 0.5 && rig.root.position.z > 0.44, `expected lowered grounded Z, got ${rig.root.position.z}`);

  // 2. Falls back cleanly to projected_gravity when orientation_wxyz is null.
  rig.applyObservation({
    imu: { valid: true, projected_gravity: [0, 0, -1], orientation_wxyz: null },
    joints: [{ name: "hip_pitch", position_rad: 0.0, valid: true, torque_on: false }],
  });
  assert.ok(Math.abs(rig.attitudeGroup.quaternion.w - 1.0) < 1e-5);
  assert.ok(Math.abs(rig.root.position.z - 0.5) < 1e-4);

  // 3. Explicit body_position_m positions root directly when present.
  rig.applyObservation({
    body_position_m: [1.25, -0.75, 0.42],
    imu: { valid: true, projected_gravity: [0, 0, -1], orientation_wxyz: [1, 0, 0, 0] },
    joints: [],
  });
  assert.deepEqual([rig.root.position.x, rig.root.position.y, rig.root.position.z], [1.25, -0.75, 0.42]);
});

test("joint alerts: live vs latched fault split, explicit multi-joint naming, hysteresis, and entry-pose timing", () => {
  // 1. Two recovered latched faults MUST name both joints explicitly (never cryptic `(+1)`) and show warn tone.
  const latchedObs = {
    core_connected: true,
    stale: false,
    motion_active: false,
    safety: {
      estop_latched: true,
      boot_inhibited: false,
      clear_required: true,
      clear_allowed: true,
      estop_epoch: 3,
      fault_mask: 0b11,
      live_fault_mask: 0,
      latched_fault_mask: 0b11,
    },
    joints: [
      { name: "left_wrist_yaw_joint", valid: true, torque_on: false, fault: true, live_fault: false, latched_fault: true, position_rad: 0, min_rad: -1, max_rad: 1 },
      { name: "left_wrist_roll_joint", valid: true, torque_on: false, fault: true, live_fault: false, latched_fault: true, position_rad: 0, min_rad: -1, max_rad: 1 },
    ],
  };
  const latchedRes = collectJointAlerts(latchedObs, { selectedSkillId: "bipedal_walk", activeTab: "skills" });
  assert.equal(latchedRes.topTone, "warn");
  assert.equal(latchedRes.byJoint.get("left_wrist_yaw_joint"), "warn");
  assert.equal(latchedRes.byJoint.get("left_wrist_roll_joint"), "warn");
  assert.match(latchedRes.summary, /left_wrist_yaw_joint, left_wrist_roll_joint/);
  assert.match(latchedRes.summary, /Clear E-Stop/i);
  assert.doesNotMatch(latchedRes.summary, /\(\+1\)/);

  const latchedSafety = deriveSafetyUiState(latchedObs);
  assert.equal(latchedSafety.action, "clear");
  assert.equal(latchedSafety.buttonLabel, "Clear E-Stop");
  assert.match(latchedSafety.buttonTitle, /recovered/i);

  // 2. Active live hardware fault uses danger tone and blocks Clear E-Stop.
  const liveObs = {
    ...latchedObs,
    safety: { ...latchedObs.safety, clear_allowed: false, live_fault_mask: 0b01, latched_fault_mask: 0b10 },
    joints: [
      { ...latchedObs.joints[0], live_fault: true, latched_fault: false },
      latchedObs.joints[1],
    ],
  };
  const liveRes = collectJointAlerts(liveObs);
  assert.equal(liveRes.topTone, "danger");
  assert.equal(liveRes.byJoint.get("left_wrist_yaw_joint"), "danger");
  assert.equal(liveRes.byJoint.get("left_wrist_roll_joint"), "warn");
  assert.match(liveRes.summary, /Active fault: left_wrist_yaw_joint/);
  assert.match(liveRes.summary, /1 latched fault/);
  assert.match(deriveSafetyUiState(liveObs).buttonTitle, /Active hardware fault/i);

  // 3. Stale or disconnected snapshots clear all alerts (no ghost highlights).
  assert.equal(collectJointAlerts({ ...liveObs, stale: true }).summary, "");
  assert.equal(collectJointAlerts({ ...liveObs, core_connected: false }).summary, "");

  // 4. Physical limit hysteresis (0.03 enter / 0.015 exit) + standby warn vs energized danger.
  const makeMat = () => ({
    emissive: { hex: 0, setHex(h) { this.hex = h; } },
    emissiveIntensity: 0,
    clone() { return makeMat(); },
    dispose() {},
  });
  const mesh = { isMesh: true, material: makeMat() };
  const pivots = new Map([["hip_joint", { node: { children: [mesh] } }]]);
  const hl = createJointHighlighter(null, pivots);

  // 0.02 rad over limit (< 0.03 enter threshold) does NOT trigger alert.
  const quiet = hl.apply({
    core_connected: true,
    stale: false,
    motion_active: false,
    joints: [{ name: "hip_joint", valid: true, torque_on: false, position_rad: 1.02, min_rad: -1, max_rad: 1 }],
  });
  assert.equal(quiet.summary, "");

  // 0.04 rad over limit (> 0.03) in standby -> warn amber.
  const entered = hl.apply({
    core_connected: true,
    stale: false,
    motion_active: false,
    joints: [{ name: "hip_joint", valid: true, torque_on: false, position_rad: 1.04, min_rad: -1, max_rad: 1 }],
  });
  assert.equal(entered.topTone, "warn");
  assert.match(entered.summary, /Out of limit \(standby\)/);

  // Drops back to 0.02 rad (> 0.015 exit threshold) -> hysteresis holds alert cleanly without flicker.
  const held = hl.apply({
    core_connected: true,
    stale: false,
    motion_active: false,
    joints: [{ name: "hip_joint", valid: true, torque_on: false, position_rad: 1.02, min_rad: -1, max_rad: 1 }],
  });
  assert.equal(held.topTone, "warn");

  // Same breach while torque_on -> upgrades to danger red!
  const energized = hl.apply({
    core_connected: true,
    stale: false,
    motion_active: true,
    joints: [{ name: "hip_joint", valid: true, torque_on: true, position_rad: 1.04, min_rad: -1, max_rad: 1 }],
  });
  assert.equal(energized.topTone, "danger");
  assert.match(energized.summary, /Limit exceeded/);

  // Drops to 0.01 rad (< 0.015 exit threshold) -> clears completely.
  const cleared = hl.apply({
    core_connected: true,
    stale: false,
    motion_active: false,
    joints: [{ name: "hip_joint", valid: true, torque_on: false, position_rad: 1.01, min_rad: -1, max_rad: 1 }],
  });
  assert.equal(cleared.summary, "");

  // 5. Entry-pose mismatch display timing: ONLY on skills tab, NOT while walking/preparing/inhibited.
  const entryBase = {
    core_connected: true,
    stale: false,
    motion_active: false,
    motion_mode: "standby",
    motion_phase: "idle",
    safety: { estop_latched: false, boot_inhibited: false, output_inhibited: false },
    joints: [{ name: "right_shoulder_yaw_joint", valid: true, torque_on: false, position_rad: 0, min_rad: -1, max_rad: 1 }],
    policy_entry: {
      bipedal_walk: { ready: false, joint: "right_shoulder_yaw_joint", reason: "right_shoulder_yaw_joint err 23.8° > 20.1°" },
    },
  };
  assert.match(
    collectJointAlerts(entryBase, { selectedSkillId: "bipedal_walk", activeTab: "skills" }).summary,
    /Entry pose: right_shoulder_yaw_joint/,
  );
  assert.equal(
    collectJointAlerts(entryBase, { selectedSkillId: "bipedal_walk", activeTab: "joints" }).summary,
    "",
    "entry-pose warning must stay hidden on Joints tab",
  );
  assert.equal(
    collectJointAlerts(
      { ...entryBase, motion_active: true, motion_mode: "policy", motion_phase: "active" },
      { selectedSkillId: "bipedal_walk", activeTab: "skills" },
    ).summary,
    "",
    "entry-pose warning must NEVER show while actively walking",
  );
  assert.equal(
    collectJointAlerts(
      { ...entryBase, motion_active: true, motion_mode: "playback", motion_phase: "active" },
      { selectedSkillId: "bipedal_walk", activeTab: "skills" },
    ).summary,
    "",
    "entry-pose warning must stay hidden while Prepare pose is still moving",
  );
  assert.match(
    collectJointAlerts(
      { ...entryBase, motion_active: true, motion_mode: "playback", motion_phase: "holding" },
      { selectedSkillId: "bipedal_walk", activeTab: "skills" },
    ).summary,
    /Entry pose: right_shoulder_yaw_joint/,
    "entry-pose warning MUST show if holding stance still misses tolerance",
  );
  assert.equal(
    collectJointAlerts(
      { ...entryBase, safety: { estop_latched: true } },
      { selectedSkillId: "bipedal_walk", activeTab: "skills" },
    ).summary,
    "",
    "entry-pose warning must stay hidden while E-Stop is latched",
  );

  // 6. Badge sync sets full tooltip detail alongside concise summary.
  const badge = { hidden: true, dataset: {}, textContent: "", title: "" };
  syncJointAlertBadge(badge, { summary: liveRes.summary, detail: liveRes.detail, tone: liveRes.topTone });
  assert.equal(badge.hidden, false);
  assert.equal(badge.dataset.tone, "danger");
  assert.match(badge.title, /left_wrist_roll_joint/);

  // 7. Electrical pill, selected joint readout, and Tools diagnostics distinguish live vs latched faults.
  const pillLatched = formatPowerHealthPill({
    min_bus_voltage_v: 7.7,
    max_bus_voltage_v: 7.7,
    fault_joints: 2,
    live_fault_joints: 0,
    latched_fault_joints: 2,
  });
  assert.equal(pillLatched.tone, "warn");
  assert.match(pillLatched.title, /2 latched fault/i);
  const jointLatched = formatSelectedJointHealth({
    temperature_c: 26,
    bus_voltage_v: 7.7,
    current_a: 0.02,
    valid: true,
    torque_on: false,
    fault: true,
    live_fault: false,
    latched_fault: true,
  });
  assert.equal(jointLatched.tone, "warn");
  assert.match(jointLatched.text, /Fault recovered/);
  const diagLines = formatSystemLatencyLines({
    body_electrical: {
      min_bus_voltage_v: 7.7,
      total_joints: 23,
      online_joints: 23,
      fault_joints: 2,
      live_fault_joints: 0,
      latched_fault_joints: 2,
    },
  });
  assert.match(diagLines.join("\n"), /2 latched fault/);

  // 8. Live skill status banner displays fall guard arming & bracing cleanly.
  const cat = [
    { skill_id: "bipedal_walk", display_name: "Bipedal Walk" },
    { skill_id: "bipedal_to_quadrupedal", display_name: "Bipedal to Quadrupedal" },
  ];
  const armedBanner = deriveLiveSkillStatus(
    {
      active_skill: { skill_id: "bipedal_walk", state: "active" },
      fall_reflex: { armed: true, active: false, trigger_seq: 0 },
    },
    { catalog: cat, selectedId: "bipedal_walk" },
  );
  assert.equal(armedBanner.message, "Bipedal Walk · Active · Fall guard armed");
  assert.equal(armedBanner.tone, "info");

  const unarmedBanner = deriveLiveSkillStatus(
    {
      active_skill: { skill_id: "bipedal_to_quadrupedal", state: "active" },
      fall_reflex: { armed: false, active: false, trigger_seq: 0 },
    },
    { catalog: cat, selectedId: "bipedal_to_quadrupedal" },
  );
  assert.equal(unarmedBanner.message, "Bipedal to Quadrupedal · Active");

  const bracingBanner = deriveLiveSkillStatus(
    {
      active_skill: null,
      fall_reflex: { armed: true, active: true, trigger_seq: 1 },
    },
    { catalog: cat, selectedId: "bipedal_walk" },
  );
  assert.equal(bracingBanner.message, "Fall protection · Bracing");
  assert.equal(bracingBanner.tone, "warn");

  // 9. Honest encoder wrap diagnostics distinguish wrap (raw word) from UART offline without fabricating angle.
  const wrappedJoint = {
    name: "right_ankle_pitch_joint",
    valid: false,
    position_rad: null,
    position_invalid: true,
    position_status: "encoder_wrap",
    raw_position_word: 6306,
    temperature_c: 28,
    bus_voltage_v: 7.8,
    current_a: 0.04,
  };
  const commLossJoint = {
    name: "left_knee_pitch_joint",
    valid: false,
    position_rad: null,
    position_invalid: false,
    position_status: "comm_loss",
  };
  assert.equal(isBodyJointValid(wrappedJoint), false);
  const wrapHealth = formatSelectedJointHealth(wrappedJoint);
  assert.equal(wrapHealth.tone, "danger");
  assert.match(wrapHealth.text, /28 °C/);
  assert.match(wrapHealth.text, /7\.8 V/);
  assert.match(wrapHealth.text, /Encoder wrap \(raw 6306\)/);
  assert.doesNotMatch(wrapHealth.text, /Offline/);

  const lossHealth = formatSelectedJointHealth(commLossJoint);
  assert.equal(lossHealth.tone, "danger");
  assert.equal(lossHealth.text, "Offline");

  const wrapAlerts = collectJointAlerts({
    core_connected: true,
    stale: false,
    motion_active: false,
    joints: [wrappedJoint, commLossJoint],
  });
  assert.equal(wrapAlerts.topTone, "danger");
  assert.equal(wrapAlerts.byJoint.get("right_ankle_pitch_joint"), "danger");
  assert.equal(wrapAlerts.byJoint.has("left_knee_pitch_joint"), false);
  assert.match(wrapAlerts.summary, /Encoder wrap: right_ankle_pitch_joint \(raw 6306\)/);
  assert.equal(
    collectJointAlerts({ core_connected: true, stale: true, joints: [wrappedJoint] }).summary,
    "",
  );

  const wrapPill = formatPowerHealthPill({
    min_bus_voltage_v: 7.8,
    max_bus_voltage_v: 7.8,
    position_invalid_joints: 1,
  });
  assert.equal(wrapPill.tone, "danger");
  assert.match(wrapPill.title, /1 encoder wrap/);
  const wrapLines = formatSystemLatencyLines({
    body_electrical: {
      min_bus_voltage_v: 7.8,
      total_joints: 23,
      online_joints: 22,
      position_invalid_joints: 1,
    },
  });
  assert.match(wrapLines.join("\n"), /1 encoder wrap/);
});
