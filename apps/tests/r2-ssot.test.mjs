/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

/**
 * Round 2 SSOT enforcement regression tests for Web Console (`R2-13`, `R2-14`, `R2-15`,
 * `R2-17`, `R2-18`, `R2-19`, `R2-22`, `R2-23`).
 */

import assert from "node:assert/strict";
import test from "node:test";

import { API_ROUTES, ESTOP_TRIP_TIMEOUT_MS, tripEstop } from "../robot-app/web/js/api.js";
import {
  deriveGimbalControlFlags,
  isBodyJointValid,
  resolveGimbalAxisAngleRad,
} from "../robot-app/web/js/control-model.js";
import { deriveSnapshotPermissions } from "../robot-app/web/js/dom.js";
import {
  canSetInput,
  channelGridBounds,
  clampChannelTicks,
  deriveSkillCapabilities,
  deriveSkillControlState,
  isChannelTickAligned,
  isZeroValid,
  zeroRateChannelTicks,
} from "../robot-app/web/js/skill-model.js";
import { WorldInteractionController } from "../robot-app/web/sim/world-interact.js";
import {
  MAX_TOTAL_BODIES,
  MAX_WORLD_NMOCAP,
  WORLD_ASSEMBLY_VERSION,
  WORLD_SCHEMA_VERSION,
} from "../robot-app/web/sim/world-scene-parse.js";

test("R2-17 & R2-18 (Plan A): Stop/SetInput derive strictly from stop_behavior & channels, and canSetInput gates sliders + hotkeys identically", () => {
  // Skill with channels declared and `stop_behavior: "cancel_only"`: SetInput allowed, Stop hidden.
  const cancelOnlyWithChannels = {
    skill_id: "cancel_only_channels",
    interface: {
      stop_behavior: "cancel_only",
      channels: [
        { id: "vx", dynamics: "rate", scale_exp: -3, min_ticks: -500, max_ticks: 500, origin_ticks: 0, default_ticks: 0, step_ticks: 10 },
      ],
    },
  };
  const capsCancelOnly = deriveSkillCapabilities(cancelOnlyWithChannels);
  assert.equal(capsCancelOnly.supportsSetInput, true);
  assert.equal(capsCancelOnly.supportsStop, false);
  assert.equal("hasPublishedOperations" in capsCancelOnly, false);

  const stCancelOnly = deriveSkillControlState({
    hasCatalog: true,
    readyOff: false,
    selectedId: "cancel_only_channels",
    activeExecution: { skill_id: "cancel_only_channels", state: "active", generation: 1 },
    supportsStop: capsCancelOnly.supportsStop,
    supportsSetInput: capsCancelOnly.supportsSetInput,
  });
  assert.equal(stCancelOnly.stopHidden, true, "Stop must stay hidden when stop_behavior is cancel_only");
  assert.equal(stCancelOnly.slidersEnabled, true);

  // Single canSetInput predicate consumes snap.permissions SSOT and includes simTest!
  const livePerms = deriveSnapshotPermissions({ core_connected: true, stale: false });
  const stalePerms = deriveSnapshotPermissions({ core_connected: true, stale: true });
  const inhibitedPerms = deriveSnapshotPermissions({
    core_connected: true,
    stale: false,
    safety: { motion_allowed: false, inhibit_reason: "boot_inhibited" },
  });
  const baseInput = {
    permissions: livePerms,
    selectedId: "walk",
    activeExecution: { skill_id: "walk", state: "active", generation: 1 },
    supportsSetInput: true,
  };
  assert.equal(canSetInput(baseInput), true);
  assert.equal(canSetInput({ ...baseInput, supportsSetInput: false }), false);
  assert.equal(canSetInput({ ...baseInput, permissions: stalePerms }), false);
  assert.equal(canSetInput({ ...baseInput, permissions: inhibitedPerms }), false);
  assert.equal(canSetInput({ ...baseInput, requestInFlight: true }), false);
  assert.equal(
    canSetInput({ ...baseInput, simTest: { active: true, skill_id: "walk", phase: "walking" } }),
    false,
    "active simTest must disable manual channel sliders",
  );
  assert.equal(
    canSetInput({ ...baseInput, activeExecution: { skill_id: "other", state: "active", generation: 1 } }),
    false,
  );
  // Stop button shown strictly when stop_behavior is zero_rates or hold_current_targets (independent of channels length)
  const capsStopOnly = deriveSkillCapabilities({
    skill_id: "fall_protection",
    interface: { execution_model: "safety_reflex", stop_behavior: "hold_current_targets", channels: [] },
  });
  assert.equal(capsStopOnly.supportsStop, true);
  assert.equal(capsStopOnly.supportsSetInput, false);
  const stStopOnly = deriveSkillControlState({
    hasCatalog: true,
    readyOff: false,
    selectedId: "fall_protection",
    activeExecution: { skill_id: "fall_protection", state: "active", generation: 2 },
    supportsStop: capsStopOnly.supportsStop,
    supportsSetInput: capsStopOnly.supportsSetInput,
  });
  assert.equal(stStopOnly.stopHidden, false);
  assert.equal(stStopOnly.stopDisabled, false);
  assert.equal(stStopOnly.slidersEnabled, false);
});

test("R2-19: clampChannelTicks & isZeroValid strictly enforce integer grid alignment", () => {
  const chEven = { min_ticks: -3, max_ticks: 3, origin_ticks: 0, step_ticks: 2, default_ticks: 0 };
  assert.deepEqual(channelGridBounds(chEven), { origin: 0, step: 2, firstIdx: -1, lastIdx: 1, hasValidGrid: true });
  assert.equal(clampChannelTicks(chEven, 3), 2, "must clamp upper bound to last valid grid index 2 (not 3!)");
  assert.equal(clampChannelTicks(chEven, -3), -2, "must clamp lower bound to first valid grid index -2 (not -3!)");
  assert.equal(clampChannelTicks(chEven, 1), 2);
  assert.equal(isChannelTickAligned(chEven, 2), true);
  assert.equal(isChannelTickAligned(chEven, 3), false);
  assert.equal(isZeroValid(chEven), true);

  // Odd grid where 0 is within [min, max] but NOT aligned with (ticks - origin) % step == 0!
  const chOdd = { id: "vx", dynamics: "rate", min_ticks: -3, max_ticks: 3, origin_ticks: 1, step_ticks: 2, default_ticks: 1 };
  assert.equal(isChannelTickAligned(chOdd, 0), false);
  assert.equal(isZeroValid(chOdd), false, "zero is off-grid and must NOT be treated as valid");
  assert.deepEqual(zeroRateChannelTicks([chOdd]), {}, "zeroRateChannelTicks must skip off-grid zero channel");
});

test("R2-13 & R2-15: WorldInteractionController rejects unsupported mode and omits dead envelope fields", async () => {
  const sent = [];
  const ctrl = new WorldInteractionController({
    getEnvelopeContext: () => ({ worldEpoch: 5 }),
    sendCommand: async (env) => {
      sent.push(env);
      if (env.action?.kind === "acquire_owner") {
        return { ok: true, owner_generation: 1, owner_token: "tok-1" };
      }
      return { ok: true, body_id: env.action?.body_id ?? 2 };
    },
  });

  const rejected = await ctrl.select({ bodyId: 2, mode: "rotate", relx: 0.5, rely: 0.5 });
  assert.equal(rejected.ok, false);
  assert.equal(rejected.code, "UnsupportedInteractionMode");
  assert.equal(sent.length, 0);

  const accepted = await ctrl.select({ bodyId: 2, mode: "translate", relx: 0.5, rely: 0.5, worldEpoch: 5 });
  assert.equal(accepted.ok, true);
  assert.equal(sent.length, 2);
  const selectEnv = sent[1];
  assert.equal("run_binding" in selectEnv, false, "dead run_binding field must be omitted");
  assert.equal("effective_world_sha256" in selectEnv, false, "dead effective_world_sha256 field must be omitted");
  assert.equal(selectEnv.world_epoch, 5);
  assert.equal(selectEnv.action.mode, "translate");

  assert.equal(WORLD_SCHEMA_VERSION, 1);
  assert.equal(WORLD_ASSEMBLY_VERSION, "mujoco-world-v1");
  assert.equal(MAX_TOTAL_BODIES, 92);
  assert.equal(MAX_WORLD_NMOCAP, 16);
});

test("R2-22 & R2-23: shared API_ROUTES + unified E-Stop timeout and strict backend gimbal.commands SSOT", async () => {
  assert.equal(API_ROUTES.ESTOP_TRIP, "/api/estop/trip");
  assert.equal(API_ROUTES.ESTOP_CLEAR, "/api/estop/clear");
  assert.equal(API_ROUTES.CONTROL_RELEASE, "/api/control/release");
  assert.equal(ESTOP_TRIP_TIMEOUT_MS, 2500);

  // Verify tripEstop uses API_ROUTES.ESTOP_TRIP and passes an AbortSignal timeout.
  const origFetch = globalThis.fetch;
  const calls = [];
  globalThis.fetch = async (url, init) => {
    calls.push({ url, init });
    return {
      ok: true,
      status: 200,
      headers: new Headers(),
      json: async () => ({ ok: true, hal_confirmed: true }),
    };
  };
  try {
    const res = await tripEstop("setup_ui");
    assert.equal(res.ok, true);
    assert.equal(calls.length, 1);
    assert.equal(calls[0].url, API_ROUTES.ESTOP_TRIP);
    assert.deepEqual(JSON.parse(calls[0].init.body), { reason: "setup_ui" });
    assert.ok(calls[0].init.signal, "tripEstop must attach timeout AbortSignal");
  } finally {
    globalThis.fetch = origFetch;
  }

  // R2-23: Shared gimbal observation helpers + fail-closed deriveGimbalControlFlags without commands
  assert.equal(isBodyJointValid({ valid: true, position_rad: 0.25 }), true);
  assert.equal(isBodyJointValid({ valid: false, position_rad: 0.25 }), false);
  assert.equal(
    resolveGimbalAxisAngleRad(
      { stale: false, valid_mask: 0b001, position_rad: [0.2, 0.0, 0.0], commanded_rad: [0.0, 0.4, 0.0], axis_modes: ["measured", "command_only", "unknown"] },
      1,
    ),
    0.4,
  );
  const noCmdFlags = deriveGimbalControlFlags({
    permissions: deriveSnapshotPermissions({ core_connected: true, stale: false }),
    gimbal: { stale: false, stopped: false, fault_code: 0 },
  });
  assert.equal(noCmdFlags.canHome, false);
  assert.equal(noCmdFlags.canCalibrate, false);
  assert.equal(noCmdFlags.canMove, false);
  assert.equal(noCmdFlags.canStop, true);
});
