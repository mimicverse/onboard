/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

/**
 * Wave C pre-merge regression tests for Web Console:
 * - P0-07: Playback identity binding `(boot_id, handle_id, trajectory_digest)` & clearing on Core restart/input edit
 * - P2-23: `read_only` mode projection in `deriveSnapshotPermissions` & `formatInhibitReason`
 * - P2-24: `/setup` joint status parity (offline, stale, encoder_wrap, live/latched fault)
 * - P3-02: `recorder.js` preserves `torque_off_at_start` / `torque_off_so_far` warning across SSE updates
 */

import test from "node:test";
import assert from "node:assert/strict";

import { deriveSnapshotPermissions, formatInhibitReason, resolveFreshnessState } from "../robot-app/web/js/dom.js";
import { formatSetupJointStatus } from "../robot-app/web/js/setup.js";
import { deriveLiveSkillStatus, isTorqueReleaseConfirmed } from "../robot-app/web/js/skill-model.js";
import { buildDisconnectedSnapshot } from "../robot-app/web/js/stream.js";

function makeStubElement(id = "") {
  const listeners = new Map();
  return {
    id,
    value: "",
    hidden: false,
    disabled: false,
    textContent: "",
    innerHTML: "",
    dataset: {},
    children: [],
    addEventListener(type, fn) {
      if (!listeners.has(type)) listeners.set(type, []);
      listeners.get(type).push(fn);
    },
    async dispatch(type, ev = { preventDefault() {} }) {
      for (const fn of listeners.get(type) || []) {
        await fn(ev);
      }
    },
    appendChild(child) {
      this.children.push(child);
      return child;
    },
    append(...nodes) {
      this.children.push(...nodes);
    },
    querySelector() {
      return null;
    },
  };
}

test("P2-23: deriveSnapshotPermissions surfaces read_only and blocks motionAllowed/clearPermitted", () => {
  const snap = {
    core_connected: true,
    stale: false,
    safety: {
      read_only: true,
      motion_allowed: false,
      inhibit_reason: "read_only_mode",
      clear_required: true,
      clear_allowed: true,
    },
  };
  const perms = deriveSnapshotPermissions(snap);
  assert.equal(perms.readOnly, true);
  assert.equal(perms.motionAllowed, false);
  assert.equal(perms.clearPermitted, false);
  assert.equal(perms.inhibited, true);
  assert.equal(perms.inhibitReason, "read_only_mode");
  assert.equal(resolveFreshnessState(snap), "inhibited");
  assert.equal(formatInhibitReason("read_only_mode"), "read-only mode");
});

test("P2-24: /setup formatSetupJointStatus matches console freshness, fault, and encoder_wrap semantics", () => {
  assert.equal(formatSetupJointStatus({ valid: true }, { connected: false, telemetryFresh: false }), "Offline");
  assert.equal(formatSetupJointStatus({ valid: true }, { connected: true, telemetryFresh: false }), "Stale");
  assert.equal(
    formatSetupJointStatus({ valid: false, position_invalid: true, position_status: "encoder_wrap", raw_position_word: 65500 }),
    "Encoder wrap (raw 65500)",
  );
  assert.equal(formatSetupJointStatus({ valid: true, live_fault: true }), "Fault");
  assert.equal(formatSetupJointStatus({ valid: true, latched_fault: true }), "Latched fault");
  assert.equal(formatSetupJointStatus({ valid: false }), "Offline");
  assert.equal(formatSetupJointStatus({ valid: true }), "OK");
});

test("P0-07 & P3-02: recorder panel binds playback identity, clears on input/boot_id change, and preserves torque warning across SSE", async () => {
  const origDoc = globalThis.document;
  const origFetch = globalThis.fetch;
  const origES = globalThis.EventSource;

  const byId = new Map();
  for (const id of [
    "recording-start",
    "recording-stop",
    "recording-inspect",
    "recording-playback-check",
    "recording-playback",
    "recording-release",
    "recording-id",
    "recorder-schema",
    "recorder-tracks-summary",
    "recorder-tracks-list",
    "recording-state",
    "recording-summary",
  ]) {
    byId.set(id, makeStubElement(id));
  }
  byId.get("recording-playback").hidden = true;
  byId.get("recording-id").value = "demo-sess";

  let lastEs = null;
  let currentBoot = "0".repeat(30) + "01";
  const posted = [];
  const digestA = "a".repeat(64);
  const bootA = "0".repeat(30) + "01";
  const bootB = "0".repeat(30) + "02";

  globalThis.document = {
    hidden: false,
    getElementById: (id) => byId.get(id) || null,
    querySelector: () => null,
    addEventListener() {},
    removeEventListener() {},
    createElement: () => makeStubElement(),
  };
  globalThis.EventSource = class {
    constructor() {
      this.handlers = new Map();
      lastEs = this;
    }
    addEventListener(type, fn) {
      this.handlers.set(type, fn);
    }
    close() {}
  };
  globalThis.fetch = async (url, init) => {
    const body = init?.body ? JSON.parse(init.body) : {};
    posted.push({ url, body });
    if (url === "/api/recorder/start") {
      return {
        ok: true,
        status: 200,
        headers: new Headers(),
        json: async () => ({ ok: true, session_id: "rec-live-1", torque_off_at_start: false }),
      };
    }
    if (url === "/api/recorder/prepare-playback") {
      return {
        ok: true,
        status: 200,
        headers: new Headers(),
        json: async () => ({
          ok: true,
          handle_id: 77,
          boot_id: currentBoot,
          trajectory_digest: digestA,
          waypoint_count: 5,
        }),
      };
    }
    if (url === "/api/recorder/start-playback") {
      return {
        ok: true,
        status: 200,
        headers: new Headers(),
        json: async () => ({ ok: true, generation: 9 }),
      };
    }
    return { ok: true, status: 200, headers: new Headers(), json: async () => ({ ok: true }) };
  };

  let stream = null;
  try {
    const { startAdaptiveEventStream } = await import("../robot-app/web/js/stream.js");
    const { initRecorderPanel } = await import("../robot-app/web/js/recorder.js");
    stream = startAdaptiveEventStream("/api/events", { watchdogPollMs: 5000 });
    initRecorderPanel();

    // P3-02: Start recording while torque active, then push SSE frames -> warning MUST stay visible!
    await byId.get("recording-start").dispatch("click");
    assert.match(byId.get("recording-state").textContent, /Torque active \(no playback proof\)/);
    assert.equal(byId.get("recording-state").dataset.tone, "warn");

    lastEs.handlers.get("snapshot")({
      data: JSON.stringify({
        event_seq: 1,
        boot_id: bootA,
        core_connected: true,
        stale: false,
        recorder: {
          active: true,
          session_id: "rec-live-1",
          telemetry_frames: 42,
          torque_off_at_start: false,
          torque_off_so_far: false,
          tracks: [],
        },
      }),
    });
    assert.match(byId.get("recording-state").textContent, /42 frames.*Torque active \(no playback proof\)/);
    assert.equal(byId.get("recording-state").dataset.tone, "warn");

    // P0-07: Prepare playback binds (handle_id, boot_id, trajectory_digest) and sends all 3 on start-playback.
    await byId.get("recording-playback-check").dispatch("click");
    assert.equal(byId.get("recording-playback").hidden, false);

    await byId.get("recording-playback").dispatch("click");
    const startReq = posted.find((p) => p.url === "/api/recorder/start-playback");
    assert.deepEqual(startReq.body, {
      handle_id: 77,
      boot_id: bootA,
      trajectory_digest: digestA,
    });

    // Core restart (boot_id changes A -> B) MUST clear prepared playback & hide Play button!
    currentBoot = bootB;
    lastEs.handlers.get("snapshot")({
      data: JSON.stringify({
        event_seq: 2,
        boot_id: bootB,
        core_connected: true,
        stale: false,
        recorder: { active: false, tracks: [] },
      }),
    });
    assert.equal(byId.get("recording-playback").hidden, true, "Core boot_id change must clear prepared playback");

    // Re-prepare then edit recording-id input -> MUST also clear prepared playback!
    await byId.get("recording-playback-check").dispatch("click");
    assert.equal(byId.get("recording-playback").hidden, false);
    byId.get("recording-id").value = "other-recording";
    await byId.get("recording-id").dispatch("input");
    assert.equal(byId.get("recording-playback").hidden, true, "Editing recording ID must clear prepared playback");
  } finally {
    stream?.stop?.();
    globalThis.document = origDoc;
    globalThis.fetch = origFetch;
    globalThis.EventSource = origES;
  }
});

test("P0-07 & P2-23: late PreparePlayback for A discarded after switching to B, and read_only disables Play button", async () => {
  const origDoc = globalThis.document;
  const origFetch = globalThis.fetch;
  const origES = globalThis.EventSource;

  const byId = new Map();
  for (const id of [
    "recording-start",
    "recording-stop",
    "recording-inspect",
    "recording-playback-check",
    "recording-playback",
    "recording-release",
    "recording-id",
    "recorder-schema",
    "recorder-tracks-summary",
    "recorder-tracks-list",
    "recording-state",
    "recording-summary",
  ]) {
    byId.set(id, makeStubElement(id));
  }
  byId.get("recording-playback").hidden = true;
  byId.get("recording-id").value = "rec-A";

  let lastEs = null;
  let resolvePrepareA = null;
  const posted = [];
  const bootA = "0".repeat(30) + "aa";
  const digestA = "a".repeat(64);
  const digestB = "b".repeat(64);

  globalThis.document = {
    hidden: false,
    getElementById: (id) => byId.get(id) || null,
    querySelector: () => null,
    addEventListener() {},
    removeEventListener() {},
    createElement: () => makeStubElement(),
  };
  globalThis.EventSource = class {
    constructor() {
      this.handlers = new Map();
      lastEs = this;
    }
    addEventListener(type, fn) {
      this.handlers.set(type, fn);
    }
    close() {}
  };
  globalThis.fetch = async (url, init) => {
    const body = init?.body ? JSON.parse(init.body) : {};
    posted.push({ url, body });
    if (url === "/api/recorder/prepare-playback" && body.session_id === "rec-A") {
      return await new Promise((resolve) => {
        resolvePrepareA = () =>
          resolve({
            ok: true,
            status: 200,
            headers: new Headers(),
            json: async () => ({
              ok: true,
              handle_id: 101,
              boot_id: bootA,
              trajectory_digest: digestA,
              waypoint_count: 3,
            }),
          });
      });
    }
    if (url === "/api/recorder/prepare-playback" && body.session_id === "rec-B") {
      return {
        ok: true,
        status: 200,
        headers: new Headers(),
        json: async () => ({
          ok: true,
          handle_id: 202,
          boot_id: bootA,
          trajectory_digest: digestB,
          waypoint_count: 4,
        }),
      };
    }
    return { ok: true, status: 200, headers: new Headers(), json: async () => ({ ok: true }) };
  };

  let stream = null;
  try {
    const { startAdaptiveEventStream } = await import("../robot-app/web/js/stream.js");
    const { initRecorderPanel } = await import("../robot-app/web/js/recorder.js");
    stream = startAdaptiveEventStream("/api/events", { watchdogPollMs: 5000 });
    initRecorderPanel();
    // Seed live Core boot_id = bootA before preparing.
    lastEs.handlers.get("snapshot")({
      data: JSON.stringify({
        event_seq: 9,
        boot_id: bootA,
        core_connected: true,
        stale: false,
        safety: { read_only: false, motion_allowed: true },
        recorder: { active: false, tracks: [] },
      }),
    });

    // Start preparing rec-A (slow response held open).
    const prepAPromise = byId.get("recording-playback-check").dispatch("click");
    // User switches input from rec-A to rec-B BEFORE rec-A resolves.
    byId.get("recording-id").value = "rec-B";
    await byId.get("recording-id").dispatch("input");
    // Now rec-A resolves late -> MUST be discarded; Play button stays hidden!
    resolvePrepareA();
    await prepAPromise;
    assert.equal(
      byId.get("recording-playback").hidden,
      true,
      "Late PreparePlayback response for A MUST NOT reveal Play button after selecting B",
    );

    // Prepare rec-B cleanly -> Play button shows, then read_only SSE disables it & blocks click!
    await byId.get("recording-playback-check").dispatch("click");
    assert.equal(byId.get("recording-playback").hidden, false);
    assert.equal(byId.get("recording-playback").disabled, false);

    lastEs.handlers.get("snapshot")({
      data: JSON.stringify({
        event_seq: 10,
        boot_id: bootA,
        core_connected: true,
        stale: false,
        safety: { read_only: true, motion_allowed: false, inhibit_reason: "read_only_mode" },
        recorder: { active: false, tracks: [] },
      }),
    });
    assert.equal(byId.get("recording-playback").disabled, true, "read_only MUST disable Play button");
    const startCountBefore = posted.filter((p) => p.url === "/api/recorder/start-playback").length;
    await byId.get("recording-playback").dispatch("click");
    const startCountAfter = posted.filter((p) => p.url === "/api/recorder/start-playback").length;
    assert.equal(startCountAfter, startCountBefore, "read_only MUST block start-playback click");
  } finally {
    stream?.stop?.();
    globalThis.document = origDoc;
    globalThis.fetch = origFetch;
    globalThis.EventSource = origES;
  }
});

test("P1-20: skill status never reports Torque released until ready_off and zero torque_on joints are confirmed", () => {
  const unconfirmedSnap = {
    core_connected: true,
    ready_off: false,
    motion_mode: "standby",
    motion_phase: "idle",
    termination_reason: "operator_cancelled",
    joints: [{ name: "j0", torque_on: true }],
  };
  assert.equal(isTorqueReleaseConfirmed(unconfirmedSnap), false);
  const unconfStatus = deriveLiveSkillStatus(unconfirmedSnap, {
    catalog: [{ skill_id: "walk", display_name: "Walk" }],
    lastEndedSkillId: "walk",
  });
  assert.equal(unconfStatus.message, "Walk · Releasing torque...");
  assert.equal(unconfStatus.tone, "warn");

  const readyOffWithTorqueSnap = {
    ...unconfirmedSnap,
    ready_off: true,
    joints: [{ name: "j0", torque_on: true }],
  };
  assert.equal(isTorqueReleaseConfirmed(readyOffWithTorqueSnap), false);
  assert.equal(
    deriveLiveSkillStatus(readyOffWithTorqueSnap, {
      catalog: [{ skill_id: "walk", display_name: "Walk" }],
      lastEndedSkillId: "walk",
    }).message,
    "Walk · Releasing torque...",
  );

  const confirmedSnap = {
    core_connected: true,
    ready_off: true,
    motion_mode: "standby",
    motion_phase: "idle",
    termination_reason: "operator_cancelled",
    joints: [{ name: "j0", torque_on: false }],
  };
  assert.equal(isTorqueReleaseConfirmed(confirmedSnap), true);
  assert.equal(
    deriveLiveSkillStatus(confirmedSnap, {
      catalog: [{ skill_id: "walk", display_name: "Walk" }],
      lastEndedSkillId: "walk",
    }).message,
    "Walk · Torque released",
  );

  // Round 3 P1-20: Stale or disconnected snapshots MUST NOT report Torque released from cached proof.
  const staleFreshFalse = { ...confirmedSnap, fresh: false };
  assert.equal(isTorqueReleaseConfirmed(staleFreshFalse), false);
  assert.notEqual(
    deriveLiveSkillStatus(staleFreshFalse, {
      catalog: [{ skill_id: "walk", display_name: "Walk" }],
      lastEndedSkillId: "walk",
    }).message,
    "Walk · Torque released",
  );

  const staleFlag = { ...confirmedSnap, stale: true };
  assert.equal(isTorqueReleaseConfirmed(staleFlag), false);

  const disconnectedSnap = buildDisconnectedSnapshot(confirmedSnap, "stream_disconnected");
  assert.equal(isTorqueReleaseConfirmed(disconnectedSnap), false);
  assert.notEqual(
    deriveLiveSkillStatus(disconnectedSnap, {
      catalog: [{ skill_id: "walk", display_name: "Walk" }],
      lastEndedSkillId: "walk",
    }).message,
    "Walk · Torque released",
  );
});

test("P0-07 Round 3: late start-recording response clears prepared A playback, and Play click re-verifies sessionId", async () => {
  const origDoc = globalThis.document;
  const origFetch = globalThis.fetch;
  const origES = globalThis.EventSource;

  const byId = new Map();
  for (const id of [
    "recording-start",
    "recording-stop",
    "recording-inspect",
    "recording-playback-check",
    "recording-playback",
    "recording-release",
    "recording-id",
    "recorder-schema",
    "recorder-tracks-summary",
    "recorder-tracks-list",
    "recording-state",
    "recording-summary",
  ]) {
    byId.set(id, makeStubElement(id));
  }
  byId.get("recording-playback").hidden = true;
  byId.get("recording-id").value = "rec-B";

  let lastEs = null;
  let resolveStartB = null;
  const posted = [];
  const bootA = "0".repeat(30) + "bb";
  const digestA = "c".repeat(64);

  globalThis.document = {
    hidden: false,
    getElementById: (id) => byId.get(id) || null,
    querySelector: () => null,
    addEventListener() {},
    removeEventListener() {},
    createElement: () => makeStubElement(),
  };
  globalThis.EventSource = class {
    constructor() {
      this.handlers = new Map();
      lastEs = this;
    }
    addEventListener(type, fn) {
      this.handlers.set(type, fn);
    }
    close() {}
  };
  globalThis.fetch = async (url, init) => {
    const body = init?.body ? JSON.parse(init.body) : {};
    posted.push({ url, body });
    if (url === "/api/recorder/start") {
      return await new Promise((resolve) => {
        resolveStartB = () =>
          resolve({
            ok: true,
            status: 200,
            headers: new Headers(),
            json: async () => ({ ok: true, session_id: "rec-B", torque_off_at_start: true }),
          });
      });
    }
    if (url === "/api/recorder/prepare-playback") {
      return {
        ok: true,
        status: 200,
        headers: new Headers(),
        json: async () => ({
          ok: true,
          handle_id: 101,
          boot_id: bootA,
          trajectory_digest: digestA,
          waypoint_count: 5,
        }),
      };
    }
    return { ok: true, status: 200, headers: new Headers(), json: async () => ({ ok: true }) };
  };

  let stream = null;
  try {
    const { startAdaptiveEventStream } = await import("../robot-app/web/js/stream.js");
    const { initRecorderPanel } = await import("../robot-app/web/js/recorder.js");
    stream = startAdaptiveEventStream("/api/events", { watchdogPollMs: 5000 });
    initRecorderPanel();
    lastEs.handlers.get("snapshot")({
      data: JSON.stringify({
        event_seq: 1,
        boot_id: bootA,
        core_connected: true,
        stale: false,
        safety: { read_only: false, motion_allowed: true },
        recorder: { active: false, tracks: [] },
      }),
    });

    // 1. Start recording B (slow response held pending).
    const startBPromise = byId.get("recording-start").dispatch("click");
    // 2. Switch input to rec-A & prepare playback (handle 101).
    byId.get("recording-id").value = "rec-A";
    await byId.get("recording-id").dispatch("input");
    await byId.get("recording-playback-check").dispatch("click");
    assert.equal(byId.get("recording-playback").hidden, false);

    // 3. Slow start-recording B response completes and sets input back to rec-B ->
    //    MUST clear prepared playback handle 101 so clicking Play cannot send A's handle!
    resolveStartB();
    await startBPromise;
    assert.equal(byId.get("recording-id").value, "rec-B");
    assert.equal(
      byId.get("recording-playback").hidden,
      true,
      "Late start-recording response mutating input to B MUST clear prepared A playback",
    );
    await byId.get("recording-playback").dispatch("click");
    assert.equal(
      posted.filter((p) => p.url === "/api/recorder/start-playback").length,
      0,
      "Clicking Play after late start-recording overwrite MUST NOT send A's handle 101",
    );

    // 4. Direct defensive check inside Play click handler: prepare rec-A, then mutate input
    //    value to rec-C WITHOUT dispatching an input event -> clicking Play MUST abort & clear!
    byId.get("recording-id").value = "rec-A";
    await byId.get("recording-playback-check").dispatch("click");
    assert.equal(byId.get("recording-playback").hidden, false);
    byId.get("recording-id").value = "rec-C";
    await byId.get("recording-playback").dispatch("click");
    assert.equal(byId.get("recording-playback").hidden, true);
    assert.equal(
      posted.filter((p) => p.url === "/api/recorder/start-playback").length,
      0,
      "Play click handler MUST re-verify prepared.sessionId === current recording input",
    );
  } finally {
    stream?.stop?.();
    globalThis.document = origDoc;
    globalThis.fetch = origFetch;
    globalThis.EventSource = origES;
  }
});
