/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

import test from "node:test";
import assert from "node:assert/strict";

import { installTestDomParser } from "./xml-dom-polyfill.mjs";
import {
  DEFAULT_JOINT_STEP_DEG,
  RAD_TO_DEG,
  buildGimbalMovePayload,
  clampToLimits,
  computeInwardSliderBoundsDeg,
  resolveGimbalAxisTargetDeg,
  resolveGimbalHalSlot,
  resolveJointStepDeg,
} from "../robot-app/web/js/control-model.js";

installTestDomParser();
import { ORBIT_CAMERA_POLICY, OrbitCameraState } from "../robot-app/web/js/render-core.js";
import { buildUrdfRobotRig, parseUrdfDocument } from "../robot-app/web/js/robot-view.js";
import {
  DEFAULT_PRESSURE_CALIBRATION,
  pressureHeatLevel,
  resolvePressureCalibration,
} from "../robot-app/web/js/tactile-view.js";
import {
  RingSeries,
  TELEMETRY_BUFFER_POLICY,
  TelemetryStore,
  buildTimeSeriesCsv,
} from "../robot-app/web/js/telemetry-buffer.js";
import { FLEET_CAMERA_POLICY, computeFleetFraming } from "../robot-app/web/sim/multi-robot.js";
import { parseWorldScene } from "../robot-app/web/sim/world-scene-parse.js";
import { WORLD_GEOM_POLICY } from "../robot-app/web/sim/world-view.js";

test("R3-04: buildGimbalMovePayload sends partial-axis targets_deg and validates declared gimbal axes", () => {
  // 1-axis pitch-only robot sends partial-axis targets_deg cleanly.
  const pitchOnly = [{ role: "pitch", name: "neck_pitch", min_rad: -0.5, max_rad: 0.5 }];
  const res1 = buildGimbalMovePayload(pitchOnly, { pitch: 12.5 }, 7);
  assert.equal(res1.ok, true);
  assert.deepEqual(res1.body, {
    cmd: "move",
    targets_deg: { pitch: 12.5 },
    expected_gimbal_generation: 7,
  });

  // 2-axis yaw+pitch robot supports partial-axis move (backend preserves omitted pitch server-side),
  // rejects non-finite target values and undeclared axes.
  const twoAxis = [
    { role: "yaw", name: "neck_yaw", min_rad: -1.0, max_rad: 1.0 },
    { role: "pitch", name: "neck_pitch", min_rad: -0.5, max_rad: 0.5 },
  ];
  const partialYaw = buildGimbalMovePayload(twoAxis, { yaw: 10 }, 3);
  assert.equal(partialYaw.ok, true);
  assert.deepEqual(partialYaw.body, {
    cmd: "move",
    targets_deg: { yaw: 10 },
    expected_gimbal_generation: 3,
  });

  const invalidPitch = buildGimbalMovePayload(twoAxis, { yaw: 10, pitch: null }, 3);
  assert.equal(invalidPitch.ok, false);
  assert.equal(invalidPitch.reason, "invalid_target");
  assert.equal(invalidPitch.axis, "pitch");

  const undeclaredRoll = buildGimbalMovePayload(twoAxis, { roll: 5 }, 3);
  assert.equal(undeclaredRoll.ok, false);
  assert.equal(undeclaredRoll.reason, "undeclared_axis");

  const okTwoAxis = buildGimbalMovePayload(twoAxis, { yaw: 10, pitch: 15 }, 3);
  assert.equal(okTwoAxis.ok, true);
  assert.deepEqual(okTwoAxis.body.targets_deg, { yaw: 10, pitch: 15 });
  assert.ok(Math.abs(clampToLimits(90, -0.5 * RAD_TO_DEG, 0.5 * RAD_TO_DEG) - 0.5 * RAD_TO_DEG) < 1e-6);
});

test("R3-05: pitch-only robot (valid_mask=2, slot=1, pitch=0.2 rad) reads HAL slot 1 across control, telemetry, and 3D view", () => {
  const pitchSpec = { role: "pitch", name: "head_pitch_joint", min_rad: -0.6, max_rad: 0.6 };
  assert.equal(resolveGimbalHalSlot(pitchSpec, 0), 1);
  assert.equal(resolveGimbalHalSlot({ role: "custom", slot: 2 }, 0), 2);

  const snap = {
    sample_ns: 2_000_000_000,
    topology: {
      control_hz: 50,
      gimbal_axis_joints: ["head_pitch_joint"],
      gimbal_axes: [pitchSpec],
    },
    gimbal: {
      position_rad: [0.0, 0.2, 0.0],
      commanded_rad: [0.0, 0.2, 0.0],
      valid_mask: 0b010,
      axis_modes: ["unknown", "measured", "unknown"],
      generation: 4,
      stale: false,
      stopped: false,
    },
  };

  // 1. resolveGimbalAxisTargetDeg resolves slot 1 (0.2 rad), NOT slot 0!
  const pitchSlot = resolveGimbalHalSlot(pitchSpec, 0);
  assert.ok(Math.abs(resolveGimbalAxisTargetDeg(snap.gimbal, pitchSlot) - 0.2 * RAD_TO_DEG) < 1e-6);

  // 2. TelemetryStore plots pitch from slot 1 (0.2 rad).
  const store = new TelemetryStore();
  store.ingestSnapshot(snap, []);
  assert.ok(store.series.has("gimbal:pitch"));
  assert.ok(Math.abs(store.series.get("gimbal:pitch").latest() - 0.2 * RAD_TO_DEG) < 1e-4);

  // 3. buildUrdfRobotRig drives head_pitch_joint from slot 1 even when manifest has only pitch.
  const THREE = {
    Group: class {
      constructor() {
        this.children = [];
        this.position = { set() {} };
        this.rotation = { x: 0, y: 0, z: 0 };
        this.quaternion = {
          setFromAxisAngle(axis, angle) {
            this.axis = axis;
            this.angle = angle;
          },
          setFromEuler() {},
        };
      }
      add(c) {
        this.children.push(c);
      }
    },
    Mesh: class {
      constructor() {
        this.position = { set() {} };
        this.quaternion = { setFromEuler() {} };
      }
    },
    MeshStandardMaterial: class {},
    Vector3: class {
      constructor(x, y, z) {
        this.x = x;
        this.y = y;
        this.z = z;
      }
    },
  };
  const urdf = `<?xml version="1.0"?>
    <robot name="pitch_only">
      <link name="base_link"/>
      <link name="head_link"/>
      <joint name="head_pitch_joint" type="revolute">
        <parent link="base_link"/>
        <child link="head_link"/>
        <axis xyz="0 1 0"/>
      </joint>
    </robot>`;
  const parsed = parseUrdfDocument(urdf, []);
  const rig = buildUrdfRobotRig(
    THREE,
    {
      binding: "pitch-only",
      joints: { head_pitch_joint: { name: "head_pitch_joint", direction: 1, offset_rad: 0 } },
      gimbal_axes: { pitch: "head_pitch_joint" },
    },
    parsed,
    new Map(),
  );
  rig.applyObservation(snap);
  assert.ok(Math.abs(rig.jointPivots.get("head_pitch_joint").angle - 0.2) < 1e-6);
});

test("R3-06: partial-axis gimbal move omits untouched axes and attaches expected_gimbal_generation", () => {
  const specs = [
    { role: "yaw", name: "head_yaw_joint", min_rad: -1, max_rad: 1 },
    { role: "pitch", name: "head_pitch_joint", min_rad: -1, max_rad: 1, home_rad: 0.15 },
  ];
  const moveYaw = buildGimbalMovePayload(specs, { yaw: 12.0 }, 5);
  assert.equal(moveYaw.ok, true);
  assert.deepEqual(moveYaw.body, {
    cmd: "move",
    targets_deg: { yaw: 12.0 },
    expected_gimbal_generation: 5,
  });
  assert.equal("pitch" in moveYaw.body.targets_deg, false, "omitted axis must be preserved server-side");

  // Unknown axis in observation still resolves honestly to null (never fabricated 0).
  assert.equal(
    resolveGimbalAxisTargetDeg(
      { position_rad: [0.0, 0.0, 0.0], valid_mask: 0b001, axis_modes: ["measured", "unknown", "unknown"], stale: false },
      1,
    ),
    null,
  );
});

test("R3-07: inward slider bounds never expand beyond physical limits and support ui_step_rad", () => {
  const b = computeInwardSliderBoundsDeg(-1.0, 1.0);
  // 1 rad = 57.2957795 deg -> inward bounds must be strictly inside [-57.2957, 57.2957].
  assert.equal(b.sliderMinDeg, -57.2);
  assert.equal(b.sliderMaxDeg, 57.2);
  assert.ok(b.sliderMinDeg >= -1.0 * RAD_TO_DEG);
  assert.ok(b.sliderMaxDeg <= 1.0 * RAD_TO_DEG);

  assert.equal(resolveJointStepDeg({}), DEFAULT_JOINT_STEP_DEG);
  assert.equal(resolveJointStepDeg({ ui_step_rad: Math.PI / 180 }), 1);
  assert.equal(resolveJointStepDeg({ ui_step_rad: (0.25 * Math.PI) / 180 }), 0.25);
});

test("R3-08: tactile pressure calibration uses named defaults and accepts mount calibration override", () => {
  assert.equal(DEFAULT_PRESSURE_CALIBRATION.heatThresholdsMv.length, 5);
  assert.equal(pressureHeatLevel({ mv: 1050, baselineMv: 1000 }), 2);

  const customCal = resolvePressureCalibration({
    heat_thresholds_mv: [5, 10, 20, 40, 80],
    baseline_noise_mv: 3,
    baseline_alpha: 0.2,
    baseline_mv: 500,
  });
  assert.equal(customCal.baselineNoiseMv, 3);
  assert.equal(customCal.baselineAlpha, 0.2);
  assert.equal(customCal.initialBaselineMv, 500);
  assert.equal(pressureHeatLevel({ mv: 585, baselineMv: 500, calibration: customCal }), 5);
});

test("R3-09 & R3-11: parseWorldScene validates robot_root_body_id and world-view exports geom policy", () => {
  const sha = "a".repeat(64);
  const baseScene = {
    schema_version: 1,
    assembly_version: "mujoco-world-v1",
    world_mode: "interactive_sandbox",
    robot_root_body_id: 2,
    digests: {
      scene_sha256: sha,
      camera_mount_sha256: sha,
      layout_sha256: sha,
      mjb_sha256: sha,
      effective_world_sha256: sha,
      canonical_policy_binding_sha256: sha,
      world_bundle_sha256: "bare",
    },
    model_dims: { nq: 7, nv: 6, njnt: 1, nbody: 3, ngeom: 0, nmocap: 0, ncam: 0 },
    bodies: [
      { id: 0, name: "world", parent_id: 0, root_id: 0, is_robot: false },
      { id: 1, name: "table", parent_id: 0, root_id: 1, is_robot: false },
      { id: 2, name: "pelvis", parent_id: 0, root_id: 2, is_robot: true },
    ],
    textures: [],
    materials: [],
    meshes: [],
    hfields: [],
    geoms: [],
  };
  const parsed = parseWorldScene(baseScene);
  assert.equal(parsed.robotRootBodyId, 2);

  // Derives from is_robot body when robot_root_body_id is omitted.
  const withoutExplicit = { ...baseScene };
  delete withoutExplicit.robot_root_body_id;
  assert.equal(parseWorldScene(withoutExplicit).robotRootBodyId, 2);

  // Rejects invalid robot_root_body_id.
  assert.equal(parseWorldScene({ ...baseScene, robot_root_body_id: 0 }), null);
  assert.equal(parseWorldScene({ ...baseScene, robot_root_body_id: 9 }), null);
  assert.ok(WORLD_GEOM_POLICY.defaultPlaneExtentScale > 0);
});

test("R3-10: multi-robot framing scales dynamically with fleet extent and OrbitCameraState honors policy", () => {
  const smallFleet = computeFleetFraming(
    {
      robot_count: 2,
      robot_body_ids: [1],
      poses: [-0.5, 0, 0.3, 1, 0, 0, 0, 0.5, 0, 0.3, 1, 0, 0, 0],
    },
    { bodies: [{}, { boundRadiusM: 0.3 }], fovyDeg: 45, aspect: 1.6 },
  );
  const largeFleet = computeFleetFraming(
    {
      robot_count: 2,
      robot_body_ids: [1],
      poses: [-3.0, -2.0, 0.5, 1, 0, 0, 0, 3.0, 2.0, 0.5, 1, 0, 0, 0],
    },
    { bodies: [{}, { boundRadiusM: 0.6 }], fovyDeg: 45, aspect: 1.6 },
  );
  assert.ok(largeFleet.distance > smallFleet.distance * 2);
  assert.deepEqual(largeFleet.lookat, [0, 0, 0.5]);
  assert.ok(FLEET_CAMERA_POLICY.framingMargin > 1);

  const cam = new OrbitCameraState({ minDistance: 0.2, maxDistance: 30.0 });
  cam.zoom(0.01);
  assert.equal(cam.distance, 0.2);
  cam.zoom(1000);
  assert.equal(cam.distance, 30.0);
  assert.equal(ORBIT_CAMERA_POLICY.defaultDistanceM, 2.2);
});

test("R3-12: buildTimeSeriesCsv aligns 20 Hz traces offset by 20 ms without bridging segment breaks", () => {
  assert.ok(TELEMETRY_BUFFER_POLICY.csvPeriodFraction > 0);
  const a = new RingSeries(64);
  const b = new RingSeries(64);
  for (let i = 0; i < 6; i++) {
    a.push(1.0 + i * 0.05, 10 + i);
    b.push(1.02 + i * 0.05, 20 + i);
  }
  const csv = buildTimeSeriesCsv(
    [
      { id: "sig_a", series: a },
      { id: "sig_b", series: b },
    ],
    1.0,
    1.4,
  );
  const dataRows = csv.trim().split("\n").slice(1);
  const pairedRows = dataRows.filter((row) => {
    const cols = row.split(",");
    return cols[1] !== "" && cols[2] !== "";
  });
  assert.ok(pairedRows.length >= 10, `Expected aligned 20 Hz rows, got ${pairedRows.length} of ${dataRows.length}`);

  // Discontinuity segment break must NEVER be bridged.
  const c = new RingSeries(32);
  c.push(1.0, 1.0);
  c.push(1.05, 2.0);
  c.breakSegment();
  c.push(1.10, 9.0);
  assert.equal(c.sampleAt(1.075, 0.05), null);
});
