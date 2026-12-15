/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

import assert from "node:assert/strict";
import test from "node:test";

globalThis.document = {
  querySelector: () => ({ content: "test-instance" }),
  getElementById: () => null,
  body: { dataset: { taskConfigured: "false" } },
  hidden: false,
  hasFocus: () => true,
};

const { splitNdjsonLines } = await import("../operator-console/web/js/api.js");
const { TOUCH_PAD_3X4_LAYOUT, touchElectrodeOrder, touchHeatLevel } = await import(
  "../operator-console/web/js/media.js"
);
const {
  nextObservationDelay,
  formatGimbalFault,
  anchoredExpiryMs,
  buildVoiceBodyPayload,
} = await import("../operator-console/web/js/observations.js");
const { isVisibleVideoReady, summarizeVoiceBody } = await import(
  "../operator-console/web/js/voice.js"
);
const {
  ControlStore,
  DEG_TO_RAD,
  RAD_TO_DEG,
  buildUnifiedMotorCatalog,
  headSpecForJoint,
  parseObservedJointSamples,
} = await import("../operator-console/web/js/control/store.js");
const { acquireAndBindHeadAxes } = await import("../operator-console/web/js/control/panel.js");
const { extractJointStatus, initMotorCurves } = await import("../operator-console/web/js/curves.js");
const { services } = await import("../operator-console/web/js/bus.js");
const { initSkillPanel } = await import("../operator-console/web/js/skill/panel.js");

async function withMockDom(map, fn) {
  const prevGet = globalThis.document.getElementById;
  globalThis.document.getElementById = (id) => map[id] ?? null;
  try {
    return await fn();
  } finally {
    globalThis.document.getElementById = prevGet;
  }
}

test("ControlStore manages 3-axis gimbal states, fault rejection, unified view, and settlement blocking", async () => {
  const fakeScope = { value: "gimbal", closest: () => null };
  await withMockDom({ "control-scope": fakeScope }, () => {
    const store = new ControlStore();
    // Unavailable gimbal scope stays in unified view; legacy 2-axis isolates cleanly.
    store.scopeStates = { gimbal: "unavailable" };
    assert.equal(store.isUnifiedMotorView(), true);
    store.scopeStates = {};
    store.gimbalMode = { gimbal_control: { yaw_deg: [-30, 20], pitch_deg: [-10, 12], roll_deg: null } };
    assert.equal(store.hasThreeAxisGimbal(), false);
    assert.equal(store.isUnifiedMotorView(), false);
    store.gimbalMode = { gimbal_control: { yaw_deg: [-30, 30], pitch_deg: [-12, 12], roll_deg: [-15, 15] } };
    assert.equal(store.hasThreeAxisGimbal(), true);
    assert.equal(store.isUnifiedMotorView(), true);
    fakeScope.value = "teaching";
    assert.equal(store.isUnifiedMotorView(), false);
    fakeScope.value = "gimbal";

    const now = performance.now();
    const session = {
      scope: "gimbal",
      binding: "robot-gimbal",
      grant: "131",
      gimbalGeneration: "42",
      gimbalEnabled: true,
      gimbalBindState: "binding_pending",
      gimbal_control: { yaw_deg: [-30, 30], pitch_deg: [-12, 12], roll_deg: [-15, 15] },
    };
    // Transitional frame without body_joints is not bound.
    store.gimbalReading = {
      binding: "robot-gimbal",
      expires: now + 5000,
      frame: { grant: 131, device_generation: 42, fault: 0, body_joints: null },
    };
    assert.equal(store.freshBoundGimbalFrame(session), undefined);
    assert.equal(store.boundGimbal(session), undefined);

    // Valid body_joints frame promotes only when gimbalBindState === "bound".
    store.gimbalReading.frame.body_joints = { roll_deg: 1.5 };
    assert.ok(store.freshBoundGimbalFrame(session));
    assert.equal(store.boundGimbal(session), undefined);
    session.gimbalBindState = "bound";
    assert.ok(store.boundGimbal(session));

    // Faulted gimbal remains retryable (canBindGimbal) but blocks body-joint writes.
    store.gimbalReading.frame = {
      grant: 131,
      device_generation: 42,
      state: 0,
      fault: 35,
      calibrated_mask: 0,
      body_joints_supported: true,
      body_joints: { roll_deg: 0 },
    };
    assert.equal(store.matchingGimbal(session)?.fault, 35);
    assert.equal(store.canBindGimbal(session), true);
    assert.equal(store.boundGimbal(session), undefined);

    // Expired frame invalidates bound reads.
    store.gimbalReading.frame.fault = 0;
    store.gimbalReading.expires = now - 1;
    assert.equal(store.freshBoundGimbalFrame(session), undefined);
    assert.equal(store.boundGimbal(session), undefined);

    // closing / settlementPending block ordinary motion & Playback.
    const playback = { scope: "playback", playbackEnabled: true, closing: false, settlementPending: false };
    assert.equal(store.canSubmitMotion(playback), true);
    assert.equal(store.canSubmitPlayback(playback), true);
    playback.settlementPending = true;
    assert.equal(store.canSubmitMotion(playback), false);
    assert.equal(store.canSubmitPlayback(playback), false);
    playback.settlementPending = false;
    playback.closing = true;
    assert.equal(store.canSubmitMotion(playback), false);
    assert.equal(store.canSubmitPlayback(playback), false);
  });
});

test("decodes 3-axis gimbal fault codes and separates legacy 2-axis fault numbers", () => {
  assert.equal(formatGimbalFault(0), "0");
  assert.equal(formatGimbalFault(0, false), "0");
  assert.match(formatGimbalFault(29, true), /Body reference/);
  assert.equal(formatGimbalFault(29, false), "29");
  assert.equal(
    formatGimbalFault(32),
    "32 (Initialization locked after 3 failures — upright head and power-cycle)",
  );
  assert.equal(
    formatGimbalFault(34),
    "34 (Yaw magnetic/electrical alignment error out of tolerance)",
  );
  assert.equal(
    formatGimbalFault(35),
    "35 (Unrecognized gimbal posture / IMU orientation — upright head and retry)",
  );
  assert.equal(formatGimbalFault(99), "99");
});

test("schedules next observation poll within [50ms, 250ms] using shortest server validity window", () => {
  assert.equal(nextObservationDelay({ standby_feedback_valid_for_ms: 180 }, 1000, 1020), 80);
  assert.equal(
    nextObservationDelay(
      {
        standby_feedback_valid_for_ms: 500,
        body_feedback_valid_for_ms: 300,
        gimbal_observation: { gimbal: { body_joints_valid_for_ms: 200 } },
      },
      1000,
      1020,
    ),
    90,
  );
  assert.equal(
    nextObservationDelay({ gimbal_observation: { gimbal_receive_valid_for_ms: 140 } }, 1000, 1000),
    70,
  );
  assert.equal(nextObservationDelay({ standby_feedback_valid_for_ms: 40 }, 1000, 1010), 50);
  assert.equal(nextObservationDelay({ standby_feedback_valid_for_ms: 1000 }, 1000, 1010), 250);
  assert.equal(nextObservationDelay({}, 1000, 1010), 250);
});

test("splits streaming NDJSON chunks across arbitrary packet boundaries", () => {
  const first = splitNdjsonLines("", '{"connected":true}\n{"connected":');
  assert.deepEqual(first.lines, ['{"connected":true}']);
  assert.equal(first.remainder, '{"connected":');
  const second = splitNdjsonLines(first.remainder, 'false}\n\n{"connected":true}\n');
  assert.deepEqual(second.lines, ['{"connected":false}', '{"connected":true}']);
  assert.equal(second.remainder, "");
});

test("maps 12-channel capacitive sensors to 3x4 heatmap layout and scores touch intensity", () => {
  assert.deepEqual(TOUCH_PAD_3X4_LAYOUT, [
    [10, 11, 0, 1],
    [9, 8, 3, 2],
    [7, 6, 5, 4],
  ]);
  assert.deepEqual(touchElectrodeOrder(12), [10, 11, 0, 1, 9, 8, 3, 2, 7, 6, 5, 4]);
  assert.deepEqual(touchElectrodeOrder(4), [0, 1, 2, 3]);
  assert.equal(touchHeatLevel(null, false), 0);
  assert.equal(touchHeatLevel(-5, false), 0);
  assert.equal(touchHeatLevel(2, false), 0);
  assert.equal(touchHeatLevel(3, false), 1);
  assert.equal(touchHeatLevel(8, false), 2);
  assert.equal(touchHeatLevel(15, false), 3);
  assert.equal(touchHeatLevel(28, false), 4);
  assert.equal(touchHeatLevel(45, false), 5);
  assert.equal(touchHeatLevel(0, true), 4);
  assert.equal(touchHeatLevel(50, true), 5);
});

test("buildUnifiedMotorCatalog and parseObservedJointSamples unify body and 3-axis head motors", () => {
  const simJoints = [
    { joint: "left_hip_pitch_joint", min_rad: -1.2, max_rad: 1.2 },
    { joint: "head_yaw_joint", min_rad: -0.5, max_rad: 0.5 },
    { joint: "head_pitch_joint", min_rad: -0.2, max_rad: 0.2 },
    { joint: "head_roll_joint", min_rad: -0.25, max_rad: 0.25 },
  ];
  const threeAxisGimbal = {
    binding: "robot-gimbal",
    mode: "gimbal",
    gimbal_control: {
      resource: "head-gimbal",
      yaw_deg: [-30, 30],
      pitch_deg: [-12, 12],
      roll_deg: [-15, 15],
    },
  };

  const simCatalog = buildUnifiedMotorCatalog({
    jointMode: { joint_limits: simJoints },
    gimbalMode: undefined,
    observedJoints: ["left_hip_pitch_joint", "head_yaw_joint"],
  });
  assert.equal(simCatalog.length, 4);
  assert.ok(simCatalog.every((entry) => entry.scope === "joint" && entry.writable));

  const stage3Catalog = buildUnifiedMotorCatalog({
    jointMode: { joint_limits: [{ joint: "left_hip_pitch_joint", min_rad: -1.2, max_rad: 1.2 }] },
    gimbalMode: threeAxisGimbal,
    observedJoints: ["left_hip_pitch_joint"],
  });
  assert.deepEqual(
    stage3Catalog.map((e) => [e.joint, e.scope, e.writable]),
    [
      ["left_hip_pitch_joint", "joint", true],
      ["head_yaw_joint", "gimbal", true],
      ["head_pitch_joint", "gimbal", true],
      ["head_roll_joint", "gimbal", true],
    ],
  );
  const yaw = stage3Catalog.find((e) => e.joint === "head_yaw_joint");
  assert.ok(Math.abs(yaw.max_rad - 30 * DEG_TO_RAD) < 1e-12);
  assert.ok(Math.abs(yaw.max_rad * RAD_TO_DEG - 30) < 1e-12);
  assert.equal(headSpecForJoint("head_pitch_joint")?.axis, "Pitch");

  const { names, angles } = parseObservedJointSamples([
    [1, "left_hip_pitch_joint", { Measured: { position_rad: 0.125 } }],
    [2, "right_hip_pitch_joint", { Measured: { position_rad: -0.25 } }],
    [3, "torso_yaw_joint", { Fault: { kind: "NotSampled" } }],
  ]);
  assert.deepEqual(names, ["left_hip_pitch_joint", "right_hip_pitch_joint", "torso_yaw_joint"]);
  assert.equal(angles.get("left_hip_pitch_joint"), 0.125);
  assert.equal(angles.has("torso_yaw_joint"), false);

  const stage25Catalog = buildUnifiedMotorCatalog({
    jointMode: undefined,
    gimbalMode: threeAxisGimbal,
    observedJoints: names,
  });
  assert.equal(stage25Catalog.filter((e) => e.writable).length, 3);
  assert.equal(stage25Catalog.filter((e) => !e.writable && e.scope === "observe").length, 3);

  const twoAxisCatalog = buildUnifiedMotorCatalog({
    jointMode: undefined,
    gimbalMode: {
      gimbal_control: { resource: "pan-tilt", yaw_deg: [-30, 20], pitch_deg: [-10, 12], roll_deg: null },
    },
    observedJoints: [],
  });
  assert.deepEqual(twoAxisCatalog, []);
});

test("unconfigured Skill panel distinguishes read-only body vs unconfigured target and keeps switching unblocked", async () => {
  const prevOption = globalThis.Option;
  const options = [];
  const details = { hidden: false };
  const statusEl = { hidden: true, textContent: "" };
  const selectEl = {
    disabled: false,
    replaceChildren(...children) {
      options.splice(0, options.length, ...children);
    },
  };
  const panelEl = {
    dataset: { motionConfigured: "false", bodyReadOnly: "true" },
    querySelector: (sel) => (sel === "details" ? details : null),
  };
  globalThis.Option = function Option(text, value) {
    return { text, value };
  };
  try {
    await withMockDom(
      { "skill-panel": panelEl, "skill-select": selectEl, "skill-status": statusEl },
      async () => {
        initSkillPanel();
        assert.equal(selectEl.disabled, true);
        assert.match(options[0].text, /body read-only/i);
        assert.equal(statusEl.hidden, false);
        assert.match(statusEl.textContent, /read-only mode/i);
        assert.equal(details.hidden, true);
        await assert.doesNotReject(() => services.checkMotionBeforeSwitch());

        panelEl.dataset.bodyReadOnly = "false";
        initSkillPanel();
        assert.equal(options[0].text, "Not configured");
        assert.match(statusEl.textContent, /not configured/i);
      },
    );
  } finally {
    globalThis.Option = prevOption;
  }
});

test("anchoredExpiryMs prevents delayed frames from regaining validity past server deadline", () => {
  const expiry = anchoredExpiryMs(20, 1000, 5000, 6100);
  assert.equal(expiry, 6020);
  assert.ok(expiry < 6100);
  assert.equal(anchoredExpiryMs(0, 1000, 5000, 6000), -Infinity);
});

test("extractJointStatus plots 3-axis gimbal head joints in radians and handles disconnect/faults", () => {
  const obs = {
    connected: true,
    feedback_fresh: true,
    feedback: { samples: [[1, "left_hip_pitch_joint", { Measured: { position_rad: 0.5 } }]] },
    gimbal_observation: {
      connected: true,
      gimbal_recently_received: true,
      gimbal: {
        fault: 0,
        observed_at: { ns: 2_000_000_000 },
        estimate: { yaw_deg: 18, pitch_deg: -9, yaw_rate_deg_per_s: 36 },
        body_joints: { roll_deg: 9, roll_rate_deg_per_s: -18 },
      },
    },
  };
  const yaw = extractJointStatus(obs, "head_yaw_joint");
  assert.equal(yaw.kind, "measured");
  assert.ok(Math.abs(yaw.sample.position - 18 * DEG_TO_RAD) < 1e-12);
  assert.ok(Math.abs(yaw.sample.velocity - 36 * DEG_TO_RAD) < 1e-12);
  assert.equal(yaw.sample.current, null);
  assert.equal(yaw.sample.temperature, null);

  const roll = extractJointStatus(obs, "head_roll_joint");
  assert.equal(roll.kind, "measured");
  assert.ok(Math.abs(roll.sample.position - 9 * DEG_TO_RAD) < 1e-12);

  obs.gimbal_observation.gimbal.fault = 29;
  assert.equal(extractJointStatus(obs, "head_yaw_joint").kind, "fault");

  const disconnected = extractJointStatus(
    {
      connected: true,
      feedback: { samples: [] },
      gimbal_observation: { connected: false, gimbal_recently_received: false, gimbal: null },
    },
    "head_yaw_joint",
  );
  assert.equal(disconnected.kind, "missing");
  assert.equal(disconnected.reason, "Disconnected");
});

test("isVisibleVideoReady supports both fMP4 MSE <video src> and local MediaStream <video srcObject>", () => {
  globalThis.HTMLMediaElement = { HAVE_CURRENT_DATA: 2 };
  const fmp4 = {
    hidden: false,
    paused: false,
    readyState: 2,
    src: "blob:http://192.0.2.10:8088/abc",
    videoWidth: 1280,
    videoHeight: 720,
  };
  assert.equal(isVisibleVideoReady(fmp4), true);
  assert.equal(isVisibleVideoReady({ ...fmp4, videoWidth: 0 }), false);
  assert.equal(isVisibleVideoReady({ ...fmp4, paused: true }), false);
  assert.equal(isVisibleVideoReady({ ...fmp4, hidden: true }), false);

  const webcam = {
    hidden: false,
    paused: false,
    readyState: 3,
    srcObject: { getVideoTracks: () => [{ readyState: "live", muted: false }] },
  };
  assert.equal(isVisibleVideoReady(webcam), true);
  assert.equal(
    isVisibleVideoReady({
      ...webcam,
      srcObject: { getVideoTracks: () => [{ readyState: "ended", muted: false }] },
    }),
    false,
  );
});

test("buildVoiceBodyPayload and summarizeVoiceBody support both Sim world_pose and Real body_feedback", () => {
  const realObs = {
    connected: true,
    body_feedback: {
      orientation_wxyz: [0.99, 0.01, -0.02, 0.0],
      projected_gravity: [0.02, -0.01, -0.99],
    },
  };
  const realPayload = buildVoiceBodyPayload(realObs, true);
  assert.equal("position_m" in realPayload, false);
  assert.deepEqual(realPayload.orientation_wxyz, [0.99, 0.01, -0.02, 0.0]);
  assert.equal(buildVoiceBodyPayload(realObs, false), undefined);

  const simObs = {
    world_pose_fresh: true,
    world_pose: {
      root_position_m: [0.1, 0.2, 0.85],
      root_orientation_wxyz: [1, 0, 0, 0],
      projected_gravity: [0, 0, -1],
    },
  };
  const simPayload = buildVoiceBodyPayload(simObs, false);
  assert.deepEqual(simPayload.position_m, [0.1, 0.2, 0.85]);
  assert.equal(buildVoiceBodyPayload({ ...simObs, world_pose_fresh: false }, false), undefined);
  assert.equal(buildVoiceBodyPayload(simObs, false, false), undefined);

  assert.deepEqual(summarizeVoiceBody({ observedAt: 1000, value: realPayload }, 1500), {
    p: null,
    g: [0, 0, -1],
    q: [1, 0, 0, 0],
  });
  assert.equal(summarizeVoiceBody({ observedAt: 0, value: realPayload }, 99_999), null);

  const simSumA = summarizeVoiceBody({ observedAt: 1000, value: simPayload }, 1200);
  const simSumB = summarizeVoiceBody(
    { observedAt: 1000, value: { ...simPayload, position_m: [0.6, 0.2, 0.85] } },
    1200,
  );
  assert.notDeepEqual(simSumA, simSumB);
});

test("3-axis SimGimbal state protocol completes Enable -> Home -> BindBody and Calibrate -> Slider bind", async () => {
  const noopEl = () => ({
    addEventListener: () => {},
    disabled: false,
    hidden: false,
    value: "",
    textContent: "",
    open: false,
    closest: () => null,
  });
  const prevGet = globalThis.document.getElementById;
  globalThis.document.getElementById = () => noopEl();
  try {
    const store = new ControlStore();
    store.dom = {
      releaseForm: noopEl(),
      send: noopEl(),
      status: noopEl(),
      scope: { value: "gimbal" },
      gimbalYaw: noopEl(),
      gimbalPitch: noopEl(),
      teachingAcquire: noopEl(),
      gimbalAcquire: noopEl(),
      gimbalTools: noopEl(),
    };
    const binding = "sim-run/gimbal";
    const session = {
      scope: "gimbal",
      binding,
      grant: "7",
      gimbalGeneration: "1",
      gimbalEnabled: true,
      gimbalBindState: "unbound",
      preemptEpoch: 0,
      gimbal_control: { yaw_deg: [-34, 34], pitch_deg: [-28, 28], roll_deg: [-17, 20] },
    };
    store.session = session;

    // Non-zero configured home pose matching test_simulation_launch.py (yaw=0.1 rad = 5.73°, roll=-0.05 rad = -2.86°).
    const homeDeg = { pitch: 0.0, yaw: (0.1 * 180) / Math.PI, roll: (-0.05 * 180) / Math.PI };
    let physDeg = { ...homeDeg };
    let seq = 1;
    const pushSimFrame = ({ state, calibrated_mask = 3, active_axis = 0, bound = false }) => {
      // Mirrors SimGimbal::read(): unbound CalibrationAlignment reports (phys - home),
      // while bound CommandCenter reports exact body-relative angles.
      const yawDeg = bound ? physDeg.yaw : physDeg.yaw - homeDeg.yaw;
      const pitchDeg = bound ? physDeg.pitch : physDeg.pitch - homeDeg.pitch;
      store.gimbalReading = {
        binding,
        expires: performance.now() + 5000,
        frame: {
          grant: 7,
          device_generation: 1,
          device_frame_sequence: seq++,
          body_joints_supported: true,
          state,
          active_axis,
          calibrated_mask,
          fault: 0,
          estimate: {
            yaw_deg: yawDeg,
            pitch_deg: pitchDeg,
            pitch_reference: bound ? "CommandCenter" : "CalibrationAlignment",
          },
          body_joints: bound
            ? {
                yaw_target_deg: physDeg.yaw,
                pitch_target_deg: physDeg.pitch,
                roll_target_deg: physDeg.roll,
                roll_deg: physDeg.roll,
                roll_rate_deg_per_s: 0,
              }
            : null,
        },
      };
    };

    const commands = [];
    const jogCtrl = {
      async jog(action, payload) {
        commands.push({ action, payload });
        if (action === "home") {
          physDeg = { ...homeDeg };
          pushSimFrame({ state: 6, calibrated_mask: 3, active_axis: 0, bound: false });
        } else if (action === "calibrate") {
          physDeg = { ...homeDeg };
          pushSimFrame({ state: 6, calibrated_mask: 3, active_axis: 0, bound: false });
        } else if (action === "bind-body") {
          pushSimFrame({ state: 6, calibrated_mask: 3, active_axis: 3, bound: true });
        } else if (action === "body-joint") {
          if (payload?.Yaw != null) physDeg.yaw = payload.Yaw;
          if (payload?.Pitch != null) physDeg.pitch = payload.Pitch;
          if (payload?.Roll != null) physDeg.roll = payload.Roll;
          pushSimFrame({ state: 6, calibrated_mask: 3, active_axis: 3, bound: true });
        }
        return { GimbalSubmitted: { adoption: "Adopted" } };
      },
      showJogOutcome: () => {},
      updateJogRange: () => {},
    };
    // 1. Initial idle SimGimbal frame with non-zero home (state=0, calibrated_mask=3): slider refuses until Enable.
    pushSimFrame({ state: 0, calibrated_mask: 3, active_axis: 0, bound: false });
    assert.equal(
      await acquireAndBindHeadAxes(store, session, {
        jog: jogCtrl.jog,
        allowMaintenance: false,
        intended: () => true,
      }),
      false,
    );
    assert.deepEqual(commands, []);

    // 2. Explicit Enable head axes with non-zero home runs home -> bind-body and reaches CommandCenter with body-relative angles.
    const enabled = await acquireAndBindHeadAxes(store, session, {
      jog: jogCtrl.jog,
      allowMaintenance: true,
    });
    assert.equal(enabled, true);
    assert.equal(session.gimbalBindState, "bound");
    assert.deepEqual(
      commands.map((c) => c.action),
      ["home", "bind-body"],
    );
    const boundFrame = store.boundGimbal(session);
    assert.ok(boundFrame);
    assert.equal(boundFrame.estimate.pitch_reference, "CommandCenter");
    assert.ok(Math.abs(boundFrame.estimate.yaw_deg - homeDeg.yaw) < 1e-3);
    assert.ok(Math.abs(boundFrame.body_joints.roll_deg - homeDeg.roll) < 1e-3);

    // 3. Submit a body-joint slider target on the bound 3-axis head.
    const move = await jogCtrl.jog("body-joint", { Yaw: 15.0 }, session, "gimbal", () => true);
    assert.equal(move.GimbalSubmitted?.adoption, "Adopted");
    assert.ok(Math.abs(store.boundGimbal(session).estimate.yaw_deg - 15.0) < 1e-3);

    // 4. Uncalibrated state (calibrated_mask=0) runs real calibrate -> bind-body -> body-joint.
    commands.length = 0;
    session.gimbalBindState = "unbound";
    pushSimFrame({ state: 0, calibrated_mask: 0, active_axis: 0, bound: false });
    const calibratedAndEnabled = await acquireAndBindHeadAxes(store, session, {
      jog: jogCtrl.jog,
      allowMaintenance: true,
    });
    assert.equal(calibratedAndEnabled, true);
    assert.equal(session.gimbalBindState, "bound");
    assert.deepEqual(
      commands.map((c) => c.action),
      ["calibrate", "bind-body"],
    );
    await jogCtrl.jog("body-joint", { Roll: 5.0 }, session, "gimbal", () => true);
    assert.ok(Math.abs(store.boundGimbal(session).body_joints.roll_deg - 5.0) < 1e-3);
  } finally {
    globalThis.document.getElementById = prevGet;
  }
});

test("initMotorCurves populates all 3 head gimbal joints in selector when body_joints_supported is true", async () => {
  const listeners = new Map();
  const prevWin = globalThis.window;
  const prevCreate = globalThis.document.createElement;
  const prevRaf = globalThis.requestAnimationFrame;
  globalThis.window = {
    addEventListener(type, fn) {
      listeners.set(type, fn);
    },
  };
  globalThis.requestAnimationFrame = () => 1;
  globalThis.document.createElement = (tag) => ({ tagName: tag.toUpperCase(), value: "", textContent: "" });
  const options = [];
  const select = {
    value: "",
    addEventListener() {},
    replaceChildren(...items) {
      options.length = 0;
      options.push(...items);
    },
  };
  const canvas = {
    width: 300,
    height: 150,
    getContext: () => ({ clearRect() {}, fillRect() {}, beginPath() {}, moveTo() {}, lineTo() {}, stroke() {}, fillText() {} }),
  };
  const noop = { addEventListener() {}, textContent: "" };
  try {
    await withMockDom(
      {
        "motor-curves": noop,
        "curve-joint": select,
        "curve-pause": noop,
        "curve-clear": noop,
        "curve-readout": noop,
        "curve-canvas": canvas,
      },
      () => {
        initMotorCurves();
        const handler = listeners.get("onboard-observations");
        assert.equal(typeof handler, "function");
        handler({
          detail: {
            feedback: { samples: [[1, "left_knee_pitch_joint", { Measured: { position_rad: 0.1 } }]] },
            gimbal_observation: {
              gimbal: {
                body_joints_supported: true,
                estimate: { yaw_deg: 1.0, pitch_deg: -1.0 },
                body_joints: { roll_deg: 0.5 },
              },
            },
          },
        });
        assert.deepEqual(
          options.map((o) => o.value),
          ["left_knee_pitch_joint", "head_yaw_joint", "head_pitch_joint", "head_roll_joint"],
        );
      },
    );
  } finally {
    globalThis.window = prevWin;
    globalThis.document.createElement = prevCreate;
    globalThis.requestAnimationFrame = prevRaf;
  }
});
