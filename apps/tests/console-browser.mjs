/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

import assert from "node:assert/strict";
import { createInterface } from "node:readline";

import { launchBrowserSession } from "./console-browser/cdp.mjs";
import {
  verifyControl,
  verifyGimbal,
  verifyJog,
  verifyJogEndpoints,
  verifyObservationClock,
  verifyObservations,
} from "./console-browser/control-scenarios.mjs";
import {
  verifyBoard,
  verifyChoice,
  verifyLocalCamera,
  verifyPreview,
  verifyRecorder,
  verifyTask,
  verifyTeachingArchive,
  verifyTeachingScope,
  verifyTeachingWorkflow,
  verifyVoiceMonitor,
} from "./console-browser/media-and-task-scenarios.mjs";
import { installScenarioPreloads } from "./console-browser/preload.mjs";
import {
  verifyCancelRecovery,
  verifyHandbackRecovery,
  verifyManualTransition,
  verifyManualWalk,
  verifySkillAvailability,
  verifyWalkTask,
} from "./console-browser/skill-scenarios.mjs";

const CANCEL_RECOVERY_MODES = [
  "confirmed", "unconfirmed", "mismatched", "lost-reply", "repeated", "pending", "busy-history", "read-failure",
  "auto-confirmed", "auto-unconfirmed", "auto-hidden", "auto-no-continuation",
  "auto-first-hidden", "auto-first-undispatched", "auto-first-lookup-busy", "auto-first-no-number",
  "auto-first-ack-lost", "auto-first-hidden-ack-lost", "auto-first-retryable", "auto-first-wrong-number",
  "auto-first-owner-lost",
];

const [browser, evidence, scenario, ...parameters] = process.argv.slice(2);
const flags = {
  checksControl: ["control", "control-unconfirmed", "control-invalid"].includes(scenario),
  checksJog: ["jog", "jog-expiry", "jog-lookup", "jog-late-hold", "jog-lost-first-write", "jog-endpoints"].includes(scenario),
  checksRecorder: ["recorder", "teaching-archive", "teaching-workflow"].includes(scenario),
  checksTeachingScope: scenario === "teaching-scope" && parameters.length === 1,
  checksGimbal: scenario === "gimbal" || scenario === "board",
  simulateExpiredCancel: scenario === "manual-walk" && parameters.length === 2 && parameters[1] === "expired-cancel",
  checksManualWalk: false,
  checksManualTransition: scenario === "manual-transition" && parameters.length === 1,
  checksManualMotion: false,
  checksHandbackRecovery: scenario === "handback-recovery" && parameters.length === 0,
  checksVoiceMonitor: scenario === "voice-monitor",
  checksCancelRecovery: scenario === "cancel-recovery" && parameters.length === 1
    && CANCEL_RECOVERY_MODES.includes(parameters[0]),
};
flags.checksManualWalk = scenario === "manual-walk" && (parameters.length === 1 || flags.simulateExpiredCancel);
flags.checksManualMotion = flags.checksManualWalk || flags.checksManualTransition;

const input = createInterface({ input: process.stdin })[Symbol.asyncIterator]();
const startupUrl = (await input.next()).value;
assert.ok(browser && startupUrl && evidence);
assert.ok(
  ["choice", "observations", "observation-clock", "preview", "local-camera", "walk-task", "skill-availability"].includes(scenario)
    || flags.checksJog || flags.checksRecorder || flags.checksGimbal || flags.checksTeachingScope
    || flags.checksManualMotion || flags.checksHandbackRecovery || flags.checksCancelRecovery || flags.checksVoiceMonitor
    || ((scenario === "task" || flags.checksControl) && parameters.length === 2),
);

if (flags.checksManualMotion) {
  const launch = new URL(startupUrl);
  assert.equal(launch.protocol, "http:");
  assert.equal(launch.hostname, "127.0.0.1");
}

const session = await launchBrowserSession({ browser, evidence, flags, scenario });
const ctx = { scenario, parameters, evidence, startupUrl, input, flags };

try {
  await installScenarioPreloads(session, ctx);
  if (flags.checksControl || flags.checksJog || flags.checksGimbal || flags.checksManualMotion
      || ["skill-availability", "teaching-workflow"].includes(scenario)) {
    await session.send("Emulation.setFocusEmulationEnabled", { enabled: true });
  }
  await session.send("Emulation.setDeviceMetricsOverride", {
    width: 1360, height: 960, deviceScaleFactor: 1, mobile: false,
  });
  await session.send("Page.navigate", { url: startupUrl });
  await session.until(
    () => session.evaluate('document.readyState === "complete"'),
    "the Console page to finish loading",
  );
  if (scenario !== "local-camera") {
    const unavailable = flags.checksControl || flags.checksJog || flags.checksGimbal
      || scenario.startsWith("observation") || ["preview", "skill-availability"].includes(scenario)
      || flags.checksRecorder || flags.checksTeachingScope;
    await session.text("connection", unavailable ? (scenario === "board" ? "Available" : "Unavailable") : "Available");
  }
  assert.equal(await session.evaluate("location.hash"), "");

  if (scenario === "choice") await verifyChoice(session, ctx);
  else if (flags.checksVoiceMonitor) await verifyVoiceMonitor(session, ctx);
  else if (scenario === "skill-availability") await verifySkillAvailability(session, ctx);
  else if (scenario === "walk-task") await verifyWalkTask(session, ctx);
  else if (flags.checksManualWalk) await verifyManualWalk(session, ctx);
  else if (flags.checksManualTransition) await verifyManualTransition(session, ctx);
  else if (flags.checksHandbackRecovery) await verifyHandbackRecovery(session, ctx);
  else if (flags.checksCancelRecovery) await verifyCancelRecovery(session, ctx);
  else if (scenario === "observations") await verifyObservations(session, ctx);
  else if (scenario === "observation-clock") await verifyObservationClock(session, ctx);
  else if (scenario === "preview") await verifyPreview(session, ctx);
  else if (scenario === "local-camera") await verifyLocalCamera(session, ctx);
  else if (scenario === "recorder") await verifyRecorder(session, ctx);
  else if (scenario === "teaching-archive") await verifyTeachingArchive(session, ctx);
  else if (scenario === "teaching-workflow") await verifyTeachingWorkflow(session, ctx);
  else if (flags.checksTeachingScope) await verifyTeachingScope(session, ctx);
  else if (scenario === "board") await verifyBoard(session, ctx);
  else if (flags.checksControl) await verifyControl(session, ctx);
  else if (scenario === "jog-endpoints") await verifyJogEndpoints(session, ctx);
  else if (flags.checksJog) await verifyJog(session, ctx);
  else if (flags.checksGimbal) await verifyGimbal(session, ctx);
  else await verifyTask(session, ctx);
} finally {
  await input.return();
  process.stdin.destroy();
  await session.close();
}
