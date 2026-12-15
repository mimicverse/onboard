/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

import assert from "node:assert/strict";
import test from "node:test";

globalThis.window = {
  addEventListener: () => {},
};
globalThis.document = {
  querySelector: () => ({ content: "test-instance" }),
  getElementById: (id) => (id === "connection" ? { dataset: { state: "available" } } : null),
  body: { dataset: { taskConfigured: "true" } },
  hidden: false,
  hasFocus: () => true,
};

const { switchFailureMessage, formatRunSummary, composeStatusSummary } = await import(
  "../operator-console/web/js/skill/panel.js"
);

const switchedSubmit = { action: "submit", fromExecution: "14" };

test("omits raw closure reason after a switched run already acquired a grant", () => {
  const result = switchFailureMessage(
    { state: "Interrupted", reason: "the original locomotion authorization is closed" },
    switchedSubmit,
    { grant: "65", preparation_denied: null },
    "confirmed",
  );
  assert.equal(result, "");
});

test("omits raw closure reason while handback is unloaded or unconfirmed", () => {
  for (const state of ["", "unconfirmed", undefined]) {
    assert.equal(
      switchFailureMessage(
        { state: "Interrupted", reason: "the original locomotion authorization is closed" },
        switchedSubmit,
        undefined,
        state,
      ),
      "",
    );
  }
});

test("formats preparation_denied even when a grant exists and ignores whitespace-only denial", () => {
  assert.equal(
    switchFailureMessage(
      { state: "Interrupted", reason: "the original locomotion authorization is closed" },
      switchedSubmit,
      { grant: "65", preparation_denied: "enable rejected" },
      "confirmed",
    ),
    "Enable rejected.",
  );
  assert.equal(
    switchFailureMessage(
      { state: "Interrupted", reason: "handoff failed before acquire" },
      switchedSubmit,
      { grant: null, preparation_denied: "   " },
      "settled",
    ),
    "Handoff failed before acquire.",
  );
});

test("formats task reason as a sentence when a settled switch fails before acquiring a grant", () => {
  assert.equal(
    switchFailureMessage(
      {
        state: "Interrupted",
        reason: "the original manual grant did not confirm support for the handoff",
      },
      switchedSubmit,
      { grant: null, preparation_denied: null },
      "settled",
    ),
    "The original manual grant did not confirm support for the handoff.",
  );
  assert.equal(
    switchFailureMessage(
      { state: "Interrupted", reason: "Handoff rejected!" },
      switchedSubmit,
      undefined,
      "settled",
    ),
    "Handoff rejected!",
  );
});

test("handles non-string reasons safely and ignores non-switch runs", () => {
  assert.equal(
    switchFailureMessage({ state: "Interrupted", reason: 42 }, switchedSubmit, undefined, "settled"),
    "",
  );
  assert.equal(
    switchFailureMessage(
      { state: "Interrupted", reason: "the original locomotion authorization is closed" },
      { action: "submit" },
      undefined,
      "settled",
    ),
    "",
  );
  assert.equal(
    switchFailureMessage({ state: "Succeeded", reason: "unused" }, switchedSubmit, undefined, "settled"),
    "",
  );
});

test("reports task reason when handback is confirmed with no acquired grant", () => {
  assert.equal(
    switchFailureMessage(
      { state: "Interrupted", reason: "handoff pre-check rejected" },
      switchedSubmit,
      { grant: null, preparation_denied: null },
      "confirmed",
    ),
    "Handoff pre-check rejected.",
  );
});

test("composes full run summary with switch failure, device release, and initial pose", () => {
  assert.equal(
    formatRunSummary({
      result: "Run interrupted.",
      switchFailure: "Handoff pre-check rejected.",
      release: "Device released.",
      returnedToInitialPose: true,
      initialPoseMessage: "Returned to the starting posture.",
      request: "",
    }),
    "Run interrupted. Handoff pre-check rejected. Device released. Returned to the starting posture.",
  );
});

test("deduplicates matching reason when both fromExecution and switchFailure are present", () => {
  const baseSummary = formatRunSummary({
    result: "Run interrupted.",
    switchFailure: switchFailureMessage(
      { state: "Interrupted", reason: "entry limits exceeded" },
      switchedSubmit,
      { grant: null, preparation_denied: null },
      "confirmed",
    ),
    release: "Device released.",
    returnedToInitialPose: false,
  });
  assert.equal(
    composeStatusSummary(
      baseSummary,
      { skill: "quadrupedal_walk", taskId: "22", reason: "entry limits exceeded" },
      "21",
      (id) => (id === "quadrupedal_walk" ? "Quadrupedal Walk" : id),
    ),
    "Quadrupedal Walk (Task 22) could not start (entry limits exceeded). Task 21 · Run interrupted. Device released.",
  );
  assert.equal(
    composeStatusSummary(
      baseSummary,
      { skill: "quadrupedal_walk", taskId: "22", reason: "different switch reason" },
      "21",
      (id) => (id === "quadrupedal_walk" ? "Quadrupedal Walk" : id),
    ),
    "Quadrupedal Walk (Task 22) could not start (different switch reason). Task 21 · Run interrupted. Entry limits exceeded. Device released.",
  );
});

const { SkillStore } = await import("../operator-console/web/js/skill/state.js");
const { createSkillLifecycle } = await import("../operator-console/web/js/skill/lifecycle.js");

test("allows powered skill switching on real hardware without simulation mode", () => {
  const store = new SkillStore({ simulation: false }, { action: "submit", skill: "bipedal_walk", original: [1, 2] });
  store.catalog.set("bipedal_walk", { control_mode: "bipedal_walk", operations: ["start"] });
  store.catalog.set("bipedal_to_quadrupedal", { control_mode: "bipedal_to_quadrupedal", operations: ["start"] });
  store.manualActions.add("bipedal_walk");
  store.manualActions.add("bipedal_to_quadrupedal");
  store.switchFeedback.add("bipedal_walk");
  store.switchFeedback.add("bipedal_to_quadrupedal");
  store.lease = { token: "tok" };
  store.task = { task_id: "7", state: "Active" };
  store.taskReadEpoch = 0;
  store.submissionReceipt = { id: store.original.original, taskId: "7" };
  store.support = { mode: "bipedal_walk", last_adoption: { number: "1" }, walk_control: { forward_m_per_s: [-0.2, 0.2] } };
  assert.equal(store.canSwitchTo("bipedal_to_quadrupedal", true), true);
  assert.equal(store.canSwitchTo("bipedal_walk", true), false);
});

test("heartbeat tolerates transient pulse errors and drops immediately on 409 session rejection", async () => {
  const notices = [];
  const store = {
    dom: { retry: {}, handback: {}, checkHandback: {}, retryRelease: {}, stageStatus: {} },
    lease: undefined,
    motionRequest: null,
  };
  const lifecycle = createSkillLifecycle(store, {
    updateUI: () => {},
    display: (text) => notices.push(text),
    showStageHistory: () => {},
    showPreviousCancellations: () => {},
    showMotionHandback: () => {},
    setFocusTarget: () => {},
    isSendingSpeed: () => false,
  });

  // 3 transient 503s followed by 200 OK keep the lease alive.
  const replies = [{ status: 503 }, { status: 503 }, { status: 503 }, { status: 200 }];
  let calls = 0;
  store.motionRequest = async () => replies[Math.min(calls++, replies.length - 1)];
  lifecycle.startHeartbeats({ session: "s1", heartbeat_ms: 5 });
  await new Promise((resolve) => setTimeout(resolve, 60));
  assert.equal(store.lease?.token, "s1");
  assert.equal(store.lease?.failures, 0);
  assert.deepEqual(notices, []);

  // Explicit 409 drops the lease immediately without retries.
  let rejections = 0;
  store.motionRequest = async () => {
    rejections += 1;
    return { status: 409 };
  };
  await new Promise((resolve) => setTimeout(resolve, 35));
  assert.equal(store.lease, undefined);
  assert.equal(rejections, 1);
  assert.equal(notices.length, 1);
});

const { createSpeedController } = await import("../operator-console/web/js/skill/speed.js");

test("holdZeroSpeed queues while busy and drains zero velocity on render even when hidden", async () => {
  const noopEl = () => ({ addEventListener: () => {}, focus: () => {}, contains: () => false });
  const speedAxes = [
    { field: "forward_m_per_s", targetField: "forward_mm_per_s", input: noopEl(), output: {} },
    { field: "lateral_m_per_s", targetField: "lateral_mm_per_s", input: noopEl(), output: {} },
    { field: "yaw_rad_per_s", targetField: "yaw_mrad_per_s", input: noopEl(), output: {} },
  ];
  const prepared = [];
  const store = {
    dom: {
      speed: noopEl(),
      zeroSpeed: noopEl(),
      adoptedSpeed: {},
      speedStatus: {},
      speedAxes,
      select: { value: "bipedal_walk" },
      start: noopEl(),
    },
    lease: { token: "tok" },
    original: {
      manual: true,
      skill: "bipedal_walk",
      original: [1, 2],
      action: "submit",
      pending: false,
    },
    task: { state: "Active" },
    busy: true,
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
        commanded_velocity: { forward_m_per_s: 0.2, lateral_m_per_s: 0, yaw_rad_per_s: 0 },
      },
      walk_control: {
        forward_m_per_s: [-0.3, 0.3],
        lateral_m_per_s: [-0.2, 0.2],
        yaw_rad_per_s: [-0.5, 0.5],
      },
    },
    isTaskStateUnconfirmed: () => false,
    controlMode: () => "bipedal_walk",
    supports: () => true,
    motionRequest: async (path, body) => {
      prepared.push({ path, body: JSON.parse(body) });
      return { status: 409, value: { detail: "stopped in test" } };
    },
  };
  const speedCtrl = createSpeedController(store, {
    updateUI: () => {},
    retain: () => {},
    sendStage: async () => "NotDispatched",
    display: () => {},
    showRunDetail: () => {},
  });

  speedCtrl.render();
  document.hidden = true;
  // Blur/hide fires while busy=true: must queue zero velocity rather than dropping it.
  speedCtrl.holdZeroSpeed();
  assert.equal(prepared.length, 0);

  // Once busy clears, render() drains the queued zero velocity even while document.hidden=true.
  store.busy = false;
  speedCtrl.render();
  await new Promise((resolve) => setTimeout(resolve, 20));
  document.hidden = false;
  assert.equal(prepared.length, 1);
  assert.equal(prepared[0].path, "start/prepare");
  assert.deepEqual(prepared[0].body.target, {
    forward_mm_per_s: 0,
    lateral_mm_per_s: 0,
    yaw_mrad_per_s: 0,
  });
});

test("leaveMotion does not withdraw an active hardware run on pagehide", () => {
  const fetchCalls = [];
  const origFetch = globalThis.fetch;
  globalThis.fetch = async (url) => {
    fetchCalls.push(url);
    return { ok: true, status: 200, headers: new Headers() };
  };
  try {
    const store = {
      dom: { simulation: false, retry: {}, handback: {}, checkHandback: {}, retryRelease: {}, stageStatus: {} },
      lease: { token: "hw-tok", timer: setTimeout(() => {}, 10_000) },
      original: { action: "submit", original: [1, 2, 3], skill: "bipedal_walk" },
      switching: undefined,
      preparing: undefined,
    };
    const lifecycle = createSkillLifecycle(store, {
      updateUI: () => {},
      display: () => {},
      showStageHistory: () => {},
      showPreviousCancellations: () => {},
      showMotionHandback: () => {},
      setFocusTarget: () => {},
      isSendingSpeed: () => false,
    });
    lifecycle.leaveMotion();
    assert.deepEqual(fetchCalls, []);
    assert.equal(store.lease?.token, "hw-tok");
  } finally {
    globalThis.fetch = origFetch;
  }
});

test("leaveMotion follows uprightHold independently of simulation flag", () => {
  const fetchCalls = [];
  const origFetch = globalThis.fetch;
  globalThis.fetch = async (url) => {
    fetchCalls.push(url);
    return { ok: true, status: 200, headers: new Headers() };
  };
  const callbacks = {
    updateUI: () => {},
    display: () => {},
    showStageHistory: () => {},
    showPreviousCancellations: () => {},
    showMotionHandback: () => {},
    setFocusTarget: () => {},
    isSendingSpeed: () => false,
  };
  try {
    // Robot target configured with motion_idle_policy="withdraw" (uprightHold=false) must withdraw.
    const withdrawStore = {
      dom: { simulation: false, uprightHold: false, retry: {}, handback: {}, checkHandback: {}, retryRelease: {}, stageStatus: {} },
      lease: { token: "tok-w", timer: setTimeout(() => {}, 10_000) },
      original: { action: "submit", original: [4, 5, 6], skill: "bipedal_walk" },
      switching: undefined,
      preparing: undefined,
    };
    createSkillLifecycle(withdrawStore, callbacks).leaveMotion();
    assert.deepEqual(fetchCalls, ["/api/motion/withdraw"]);
    assert.equal(withdrawStore.lease, undefined);

    // Simulation target configured with motion_idle_policy="upright-hold" (uprightHold=true) must keep hold.
    fetchCalls.length = 0;
    const holdStore = {
      dom: { simulation: true, uprightHold: true, retry: {}, handback: {}, checkHandback: {}, retryRelease: {}, stageStatus: {} },
      lease: { token: "tok-h", timer: setTimeout(() => {}, 10_000) },
      original: { action: "submit", original: [7, 8, 9], skill: "bipedal_walk" },
      switching: undefined,
      preparing: undefined,
    };
    createSkillLifecycle(holdStore, callbacks).leaveMotion();
    assert.deepEqual(fetchCalls, []);
    assert.equal(holdStore.lease?.token, "tok-h");
  } finally {
    globalThis.fetch = origFetch;
  }
});
