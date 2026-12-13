/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

import assert from "node:assert/strict";
import { writeFile } from "node:fs/promises";
import { join } from "node:path";
import { setTimeout as delay } from "node:timers/promises";

import { verifyGimbal } from "./control-scenarios.mjs";

export async function verifyChoice(session, { input }) {
  const { evaluate, field, text, click, lookupTask, screenshot, checkNarrowLayout } = session;
  console.log("Ready");
  const expected = JSON.parse((await input.next()).value);
  const [choice] = expected.choices;
  await lookupTask(String(expected.task_id));
  assert.equal(await evaluate(`${field("pending-choices")}.hidden`), false);
  const displayed = await evaluate(`{
    const card = document.querySelector("#choice-list article");
    ({
      prompt: card.querySelector("h4").textContent,
      facts: Object.fromEntries(Array.from(card.querySelectorAll("dl > div"), (field) =>
        [field.querySelector("dt").textContent, field.querySelector("dd").textContent])),
      options: Array.from(card.querySelectorAll("ul li"), (option) => option.textContent),
    });
  }`);
  assert.equal(displayed.prompt, choice.contract.prompt);
  assert.deepEqual(displayed.options, choice.contract.options.map(String));
  assert.deepEqual(displayed.facts, {
    "Choice ID": String(choice.id),
    "Execution ID": String(choice.execution_id),
    "Execution revision": String(choice.revision),
    Responder: choice.responder,
    Authority: choice.contract.authority,
    "Deadline (provider ms)": String(choice.deadline_ms),
    Observation: `${choice.observation.value} ${choice.observation.value_type.unit}`,
    "Evidence ID": choice.observation.reference.id,
    "Sample time (provider ms)": String(choice.observation.reference.sampled_at_ms),
  });
  console.log("Visible");
  await evaluate(`${field("pending-choices")}.scrollIntoView({ block: "end" })`);
  await screenshot("console-pending-choice.png");
  await checkNarrowLayout();
  assert.equal((await input.next()).value, "Completed");
  await click("find");
  await text("task-state", "Succeeded");
  assert.equal(await evaluate(`${field("pending-choices")}.hidden`), true);
  console.log("Cleared");
}

export async function verifyTask(session, { parameters }) {
  const { send, evaluate, field, text, click, changeMode, lookupTask, screenshot, checkNarrowLayout } = session;
  const [task, amendment] = parameters;
  await lookupTask(task);
  await text("task-state", "Interrupted");
  await text("revision", "3");
  assert.equal(await evaluate(`${field("pending-choices")}.hidden`), true);

  await changeMode("amendment");
  const { root } = await send("DOM.getDocument");
  const { nodeId } = await send("DOM.querySelector", { nodeId: root.nodeId, selector: "#original-id" });
  await send("DOM.setFileInputFiles", { nodeId, files: [amendment] });
  await click("find");
  await text("result-status", "Amendment receipt");
  await text("revision", "2");
  await text("task-state", "Active");
  assert.equal(await evaluate(`${field("pending-choices")}.hidden`), true);

  await send("Network.enable");
  const conditions = { latency: 0, downloadThroughput: -1, uploadThroughput: -1 };
  await send("Network.emulateNetworkConditions", { ...conditions, offline: true });
  await click("find");
  await text("connection", "Unavailable");
  await text("result-status", "Stale · previous lookup");
  await text("revision", "2");
  await send("Network.emulateNetworkConditions", { ...conditions, offline: false });
  await click("find");
  await text("connection", "Available");
  await text("result-status", "Amendment receipt");

  await changeMode("task");
  await click("find");
  await text("result-status", "Run record");
  await text("revision", "3");
  await screenshot("console-desktop.png");
  await checkNarrowLayout();
  console.log("Chrome verified current task, original amendment, offline state, and readback after reconnect.");
}

export async function verifyVoiceMonitor(session, { evidence }) {
  const { send, evaluate, field, text, screenshot, checkNarrowLayout, until } = session;
  const press = (id) => send("Runtime.evaluate", { expression: `${field(id)}.click()`, userGesture: true });
  const snapshot = () => evaluate("window.voiceMonitorReplay");
  const pressed = (id, value) => evaluate(`${field(id)}.getAttribute("aria-pressed") === "${value}"`);
  await evaluate(`${field("voice-monitor")}.closest("details").open = true`);
  assert.equal(await pressed("voice-open", false), true);
  assert.equal(await pressed("voice-monitor", false), true);
  assert.equal(await evaluate(`${field("voice-ws-toggle")} === null`), true);
  const laptopCamera = await evaluate(`Boolean(${field("laptop-camera-toggle")})`);
  if (laptopCamera) {
    await press("laptop-camera-toggle");
    await text("laptop-camera-status", "Preview on");
    assert.equal(await evaluate(`${field("voice-camera-sharing")}.hidden`), true);
    assert.deepEqual((await snapshot()).images, []);
  }
  await evaluate("voiceMonitorReplay.deny = true");
  await press("voice-open");
  await text("voice-status", "Microphone access was denied. Allow microphone access in your browser and select Voice again.");
  const denial = await evaluate(`${field("voice-status")}.textContent`);
  assert.equal(await pressed("voice-open", false), true);
  assert.equal((await snapshot()).opens, 0);
  await evaluate("voiceMonitorReplay.deny = false");
  await press("voice-open");
  await until(() => evaluate("voiceMonitorReplay.audioChunks > 0"), "the first binary PCM16 microphone upload");
  assert.equal(await pressed("voice-open", true), true);
  assert.equal(await pressed("voice-monitor", true), true);
  await until(() => evaluate('voiceMonitorReplay.output?.state === "running"'), "auto-enabled local playback");
  if (laptopCamera) {
    await until(() => evaluate(`!${field("voice-camera-sharing")}.hidden
      && voiceMonitorReplay.images.some(item => item.picture)`), "a frame from the visible Assistant camera");
    await press("laptop-camera-toggle");
    await until(() => evaluate(`${field("voice-camera-sharing")}.hidden
      && voiceMonitorReplay.images.at(-1)?.picture === false`), "camera sharing to clear while Voice stays on");
    assert.equal(await pressed("voice-open", true), true);
  }

  // Turn 1: full-duplex audio playback + instant speech_started barge-in.
  await evaluate("voiceMonitorReplay.emitTurn(1)");
  await text("voice-you", "Input 1");
  await text("voice-assistant", "Output 1");
  await until(async () => (await snapshot()).playbacks === 1, "first reply playback on the local speaker");
  await evaluate("voiceMonitorReplay.emitBargeIn()");
  await until(async () => (await snapshot()).stopped >= 1, "barge-in stopping playback immediately");
  assert.equal(await pressed("voice-open", true), true);

  // Mute Monitor audio: suppresses playback while microphone keeps streaming.
  await press("voice-monitor");
  assert.equal(await pressed("voice-monitor", false), true);
  assert.equal(await pressed("voice-open", true), true);
  const chunksBeforeMute = (await snapshot()).audioChunks;
  await evaluate("voiceMonitorReplay.emitTurn(2, { skillTool: true })");
  await text("voice-you", "Input 2");
  await text("voice-assistant", "Output 2");
  await text("voice-action", "bipedal_walk");
  await until(() => evaluate(`${field("voice-execution")}.textContent.includes("Task 101")`),
    "the closed-loop skill tool execution");
  await until(() => evaluate('voiceMonitorReplay.toolResults.some(r => r.call_id === "call-skill-2")'),
    "skill tool_result sent back over WebSocket");
  await until(() => evaluate(`voiceMonitorReplay.audioChunks > ${chunksBeforeMute}`),
    "microphone continuing to stream while monitor audio is muted");
  assert.equal((await snapshot()).playbacks, 1);

  // Unmute Monitor audio + direct hardware tool + output suspend/resume.
  await press("voice-monitor");
  await until(() => evaluate('voiceMonitorReplay.output?.state === "running"'), "re-enabled local playback");
  await evaluate("voiceMonitorReplay.emitTurn(3, { hardwareTool: true })");
  await until(async () => (await snapshot()).playbacks === 2, "third reply scheduled after unmute");
  await text("voice-action", "Emergency stop");
  await text("voice-execution", "Emergency stop confirmed.");
  const stoppedBeforeSuspend = (await snapshot()).stopped;
  await evaluate("voiceMonitorReplay.output.suspend()", true);
  await until(async () => (await snapshot()).stopped > stoppedBeforeSuspend, "scheduled audio stopping on output suspend");
  assert.equal(await pressed("voice-monitor", true), true);
  await evaluate("voiceMonitorReplay.output.resume()", true);

  // Text turn on the same unified WebSocket.
  await evaluate(`${field("voice-text-input")}.value = "Check status";
    ${field("voice-text-form")}.requestSubmit();`);
  await text("voice-assistant", "Reply to: Check status");
  assert.deepEqual((await snapshot()).texts, ["Check status"]);

  const { opens, playbacks, stopped, writes, images, contexts, toolResults, texts } = await snapshot();
  assert.equal(opens, 1);
  assert.equal(playbacks, 2);
  assert.deepEqual(writes, ["/api/motion/prepare", "/api/motion/submit"]);
  assert.equal(toolResults.length, 1);
  const parsedToolResult = toolResults[0].result;
  assert.equal(parsedToolResult.ok, true);
  assert.equal(parsedToolResult.status, "dispatched");
  if (laptopCamera) {
    assert.equal(contexts[0]?.camera_sharing, true);
    assert.equal(contexts.at(-1)?.camera_sharing, false);
  }
  await press("voice-open");
  await until(() => evaluate('voiceMonitorReplay.track.readyState === "ended"'), "the mic stopping with Voice");
  await writeFile(join(evidence, "voice-monitor.json"),
    JSON.stringify({ denial, opens, playbacks, stopped, writes, images, contexts, toolResults, texts }, null, 2));
  await checkNarrowLayout();
  await evaluate(`${field("assistant")}.scrollIntoView({ block: "center" })`);
  await screenshot("voice-monitor.png");
}

async function checkAssistantCameraLayout(session, toggle) {
  const { send, evaluate, field, screenshot, checkNarrowLayout } = session;
  const layout = () => evaluate(`{
    const voice = document.querySelector("#assistant .assistant-voice").getBoundingClientRect();
    const camera = ${field("main-camera")}.getBoundingClientRect();
    const voiceSwitch = ${field("voice-open")}.getBoundingClientRect();
    const cameraSwitch = ${field(toggle)}.getBoundingClientRect();
    ({
      sideBySide: camera.left >= voice.right && camera.top === voice.top,
      alignedSwitches: cameraSwitch.left >= voiceSwitch.right && cameraSwitch.top === voiceSwitch.top,
      equalSwitches: voiceSwitch.width === cameraSwitch.width && voiceSwitch.height === cameraSwitch.height,
    });
  }`);
  const expected = { sideBySide: true, alignedSwitches: true, equalSwitches: true };
  await send("Emulation.setDeviceMetricsOverride", {
    width: 1240, height: 900, deviceScaleFactor: 1, mobile: false,
  });
  assert.deepEqual(await layout(), expected);
  await evaluate(`${field("assistant")}.scrollIntoView({ block: "center" })`);
  await screenshot("assistant-camera-desktop.png");
  await checkNarrowLayout();
  assert.deepEqual(await layout(), expected);
  await evaluate(`${field("assistant")}.scrollIntoView({ block: "center" })`);
  await screenshot("assistant-camera-narrow.png");
}

export async function verifyPreview(session, { parameters, input }) {
  const { evaluate, field, text, click, cameraPressed, screenshot, checkNarrowLayout, until } = session;
  const simulation = parameters.includes("simulation");
  const visible = (id) => evaluate(`!${field(id)}.hidden`);
  const cameraFrame = async () => {
    await text("camera-status", "Live");
    await text("camera-source-status", "Live");
    assert.ok(await visible("camera-canvas"));
    const sampled = await evaluate(`import("/js/bus.js").then(({ services }) =>
      services.sampleRobotCamera?.(undefined, AbortSignal.timeout(1500))
        .then(frame => ({ type: frame?.jpeg.type, size: frame?.jpeg.size })))`, true);
    assert.equal(sampled.type, "image/jpeg");
    assert.ok(sampled.size > 0);
  };
  assert.equal(await evaluate('document.querySelector("#assistant #camera-canvas") !== null'), true);
  assert.equal(await evaluate('document.querySelector("#sensor-camera button, #sensor-camera canvas, #sensor-camera video, #sensor-camera details")'), null);
  assert.ok(await evaluate(`${field("sensor-camera")}.querySelector(".source-detail").textContent`));
  assert.equal(await evaluate(`${field("camera-local")} === null`), true);
  await text("camera-preview-title", simulation ? "Simulation camera" : "Robot camera");
  assert.ok(await cameraPressed("camera-toggle", false));
  assert.ok(!await visible("camera-status"));
  if (!simulation) {
    await until(() => evaluate(`${field("robot-status")}.textContent.startsWith("Reference pose · ")`),
      "a reference pose before feedback");
    await evaluate(field("robot-canvas") + ".scrollIntoView({ block: 'start' })");
    await screenshot("robot-reference.png");
  }
  await click("camera-toggle");
  await cameraFrame();
  assert.ok(await cameraPressed("camera-toggle", true));
  await evaluate(field("camera-canvas") + ".scrollIntoView({ block: 'center' })");
  await screenshot("camera.png");
  if (simulation) await checkAssistantCameraLayout(session, "camera-toggle");
  console.log("Preview ready");
  if (!simulation) {
    assert.equal((await input.next()).value, "Feedback sent");
    await until(() => evaluate(`${field("robot-status")}.textContent.startsWith("1 joint · relative to base")`),
      "a live joint measurement");
    await evaluate(field("robot-canvas") + ".scrollIntoView({ block: 'start' })");
    await screenshot("robot-feedback.png");
    console.log("Feedback shown");
  }
  assert.equal((await input.next()).value, "Provider stopped");
  await text("camera-status", "No current frame");
  await text("camera-source-status", "No current frame");
  assert.ok(!await visible("camera-canvas"));
  assert.equal(await evaluate(`import("/js/bus.js").then(({ services }) =>
    services.sampleRobotCamera?.(undefined, AbortSignal.timeout(1500)))`, true), undefined);
  console.log("Frame cleared");
  assert.equal((await input.next()).value, "Provider started");
  await cameraFrame();
  await click("camera-toggle");
  assert.ok(!await visible("camera-canvas"));
  assert.ok(await cameraPressed("camera-toggle", false));
  assert.ok(!await visible("camera-status"));
  await text("camera-source-status", "Stopped");
  assert.deepEqual(await evaluate("window.previewCameraRequests"), []);
  assert.deepEqual(await evaluate("window.previewAssistantRequests"), []);
  await checkNarrowLayout();
  console.log("Preview stopped");
}

export async function verifyLocalCamera(session, { parameters, evidence }) {
  const { evaluate, field, text, click, cameraPressed, until } = session;
  const video = field("camera-local");
  const toggle = "laptop-camera-toggle";
  const status = "laptop-camera-status";
  const unconfigured = () => evaluate(`Array.from(document.querySelectorAll(".sensor-table tbody tr"))
    .find(row => row.cells[0].textContent === "Main camera").cells[1].textContent === "Not configured"`);
  const ended = (index) => evaluate(`window.cameraStreams[${index}]?.getTracks()
    .every(track => track.readyState === "ended")`);
  await text("laptop-camera-preview-title", "Laptop camera");
  assert.equal(await evaluate(`document.querySelector('[name="target"][value="robot"]').matches(":disabled")
    && document.querySelector('[name="target"][value="robot"]').closest("label").hidden`), true);
  assert.ok(await cameraPressed(toggle, false));
  assert.equal(await evaluate(`${field(status)}.hidden`), true);
  assert.deepEqual(await evaluate("window.cameraRequests"), []);
  assert.equal(await evaluate('document.querySelector("#assistant #camera-canvas") === null'), true);
  assert.equal(await unconfigured(), true);
  assert.equal(await evaluate(`${video}.hidden && ${video}.srcObject === null`), true);
  await click(toggle);
  await text(status, "Preview on");
  assert.ok(await cameraPressed(toggle, true));
  assert.equal(await unconfigured(), true);
  assert.deepEqual(await evaluate("window.cameraRequests"), [{ video: true, audio: false }]);
  assert.equal(await evaluate(`${video}.videoWidth > 0 && ${video}.srcObject.getAudioTracks().length === 0`), true);
  assert.deepEqual(await evaluate("window.cameraAssistantWrites"), []);

  await checkAssistantCameraLayout(session, toggle);

  await click(toggle);
  assert.ok(await cameraPressed(toggle, false));
  assert.equal(await evaluate(`${field(status)}.hidden`), true);
  assert.equal(await ended(0), true);
  await evaluate("window.deferCamera = true");
  await click(toggle);
  await until(() => evaluate('typeof window.deliverCamera === "function"'), "the delayed permission result");
  assert.ok(await cameraPressed(toggle, true));
  await click(toggle);
  await evaluate("window.deliverCamera(); window.deferCamera = false");
  await until(() => ended(1), "the late video track to stop");
  assert.ok(await cameraPressed(toggle, false));
  assert.equal(await evaluate(`${field(status)}.hidden`), true);
  assert.equal(await evaluate(`${video}.hidden && ${video}.srcObject === null`), true);
  await click(toggle);
  await text(status, "Preview on");
  await evaluate('window.dispatchEvent(new PageTransitionEvent("pagehide"))');
  assert.equal(await ended(2), true);

  if (parameters.includes("startup-timeout")) {
    await evaluate("window.deferCamera = true; window.deliverCamera = undefined");
    await click(toggle);
    await text(status, "Allow camera access in your browser…");
    await until(() => evaluate('typeof window.deliverCamera === "function"'), "the held camera permission result");
    await text(status, "Camera permission timed out. Check your browser settings and try again.", 17_000);
    assert.ok(await cameraPressed(toggle, false));
    await evaluate("window.deliverCamera(); window.deferCamera = false");
    await until(() => ended(3), "the timed-out permission result to stop");
    await evaluate("window.deferCameraPlayback = true");
    await click(toggle);
    await text(status, "Starting camera video…");
    await text(status, "Camera video did not start. Try starting the preview again.");
    assert.ok(await cameraPressed(toggle, false));
    assert.equal(await ended(4), true);
    await evaluate("window.deliverCameraPlayback(); window.deferCameraPlayback = false");
    await click(toggle);
    await text(status, "Preview on");
    await click(toggle);
    assert.ok(await cameraPressed(toggle, false));
    assert.equal(await ended(5), true);
  }
  await evaluate("window.denyCamera = true");
  await click(toggle);
  await text(status, "Camera access was denied. Allow camera access in your browser and select Camera again.");
  assert.ok(await cameraPressed(toggle, false));
  assert.deepEqual(await evaluate("window.cameraAssistantWrites"), []);
  await writeFile(join(evidence, "local-camera.json"), JSON.stringify({
    status: await evaluate(`${field(status)}.textContent`),
    requests: await evaluate("window.cameraRequests"),
    assistantWrites: await evaluate("window.cameraAssistantWrites"),
  }, null, 2));
  console.log("Chrome verified local video only, the Assistant layout and preview cleanup.");
}

export async function verifyRecorder(session, { input, evidence }) {
  const { evaluate, field, text, click, until } = session;
  await evaluate(`${field("recording-id")}.value = "18446744073709551615"`);
  await click("recording-start");
  await text("recording-state", "Recording");
  console.log("Recording started");
  assert.equal((await input.next()).value, "Samples retained");
  await click("recording-stop");
  await text("recording-state", "Saving recording");
  await until(async () => {
    await click("recording-inspect");
    await delay(40);
    return evaluate(`${field("recording-state")}.textContent === "Recording saved"`);
  }, "the sealed recording");
  const summary = JSON.parse(await evaluate(`${field("recording-summary")}.textContent`));
  assert.equal(summary.channels["1"].source_coverage.end_reason, "recorder_stopped");
  assert.equal(summary.channels["1"].source_coverage.tail_coverage, "unknown");
  await writeFile(join(evidence, "recording-summary.json"), JSON.stringify(summary));
  console.log("Recording saved");
}

export async function verifyTeachingArchive(session, { input }) {
  const { evaluate, field, text, click, until } = session;
  for (const [id, release] of [["18446744073709551615", "2"], ["18446744073709551614", "4"]]) {
    await evaluate(`${field("recording-id")}.value = ${JSON.stringify(id)};
      ${field("recording-release-number")}.value = ${JSON.stringify(release)};`);
    await click("recording-start");
    await text("recording-state", "Recording");
    await click("recording-teaching-save");
    await text("recording-state", "Original release does not confirm handback");
    assert.equal(await evaluate(`${field("recording-release-receipt")}.textContent`), '"NotFound"');
    console.log(`Recording ${id} awaits its original release`);
    const expected = (await input.next()).value;
    await until(async () => {
      await click("recording-teaching-save");
      await delay(60);
      return evaluate(`${field("recording-state")}.textContent === "Recording saved"`);
    }, "the teaching archive after original handback");
    const receipt = JSON.parse(await evaluate(`${field("recording-release-receipt")}.textContent`));
    assert.equal(receipt.Closed.handed_back, true);
    await click("recording-playback-check");
    await text("recording-state", expected);
    assert.deepEqual(JSON.parse(await evaluate(`${field("recording-release-receipt")}.textContent`)), receipt);
    if (id === "18446744073709551615") {
      await evaluate(`window.fetch = new Proxy(window.fetch, {
        async apply(target, receiver, args) {
          const reply = await Reflect.apply(target, receiver, args);
          if (typeof args[0] === "string" && args[0].endsWith("/teaching/2")) {
            await new Promise(resolve => { window.releaseRecordingReply = resolve; });
          }
          return reply;
        }
      });`);
      await click("recording-playback-check");
      await until(() => evaluate("Boolean(window.releaseRecordingReply)"), "the held Recorder response");
      await evaluate(`${field("recording-release-number")}.value = "6";
        ${field("recording-release-number")}.dispatchEvent(new Event("input"));`);
      await text("recording-state", "");
      assert.ok(await evaluate(`${field("recording-release-receipt")}.hidden`));
      await evaluate("window.releaseRecordingReply()");
      await until(() => evaluate(`!${field("recording-playback-check")}.disabled`),
        "the obsolete Recorder response to complete");
      await text("recording-state", "");
      assert.ok(await evaluate(`${field("recording-release-receipt")}.hidden`));
    }
    console.log(`Recording ${id}: ${expected}`);
  }
}

export async function verifyTeachingWorkflow(session, { scenario, input, evidence }) {
  const { evaluate, field, text, click, until } = session;
  const id = "18446744073709551615";
  await evaluate(`${field("recording-id")}.value = ${JSON.stringify(id)}`);
  await click("recording-start");
  await text("recording-state", "Recording");
  await until(() => evaluate(`!${field("control-scope")}.disabled`), "the configured scopes");
  await evaluate(`${field("control-scope")}.value = "teaching"`);
  await click("control-connect");
  await text("teaching-heading", "Teaching capture");
  await click("teaching-acquire");
  const teachingGrant = await until(() => evaluate(`${field("control-grant")}.value`), "the teaching grant");
  console.log(`Teaching grant ${teachingGrant}`);
  assert.equal((await input.next()).value, "Teaching samples observed");
  await evaluate(`${field("control-number")}.value = "401"`);
  await click("control-send");
  await text("control-status", "Handback confirmed · release 401");
  await until(() => evaluate(`!${field("control-scope")}.disabled`), "confirmed teaching handback");
  assert.equal(await evaluate(`${field("recording-release-number")}.value`), "401");
  await until(async () => {
    await click("recording-teaching-save");
    await delay(60);
    return evaluate(`${field("recording-state")}.textContent === "Recording saved"`);
  }, "the teaching archive to seal");
  const expectedSamples = scenario === "board" ? Number((await input.next()).value) : 2;
  assert.ok(Number.isSafeInteger(expectedSamples) && expectedSamples >= 2);
  await click("recording-playback-check");
  await text("recording-state", `Playback input verified · ${expectedSamples} waypoints`);
  await evaluate(`${field("control-scope")}.value = "playback"`);
  await click("control-connect");
  await text("teaching-heading", "Playback");
  await click("teaching-acquire");
  const playbackGrant = await until(() => evaluate(`${field("control-grant")}.value`), "the Playback grant");
  assert.notEqual(playbackGrant, teachingGrant);
  await click("playback-enable");
  await until(() => evaluate(`!${field("recording-playback")}.hidden`), "the acknowledged Playback hold");
  await click("recording-playback");
  const submit = await evaluate(`${field("jog-number")}.value`);
  await text("recording-state", `Playback Scheduled · ${submit}`);
  const scheduled = JSON.parse(await evaluate(`${field("recording-summary")}.textContent`));
  assert.equal(scheduled.Scheduled.grant.toString(), playbackGrant);
  await evaluate(`${field("jog-query")}.requestSubmit()`);
  await text("control-status", `Scheduled · ${submit}`);
  assert.deepEqual(JSON.parse(await evaluate(`${field("control-outcome")}.textContent`)), scheduled);
  await writeFile(join(evidence, "teaching-workflow.json"), JSON.stringify({ id, teachingGrant, playbackGrant, submit, scheduled }));
  console.log(`Playback scheduled ${submit}`);
  assert.equal((await input.next()).value, "Playback settled");
  await until(() => evaluate(`${field("recording-playback")}.hidden`), "the provider to clear the ended Playback grant");
}

export async function verifyTeachingScope(session, { parameters }) {
  const { evaluate, field, until } = session;
  const scopes = parameters[0] ? parameters[0].split(",") : [];
  await until(async () => {
    const configured = await evaluate(`Array.from(${field("control-scope")}?.options ?? [], option => option.value)`);
    return JSON.stringify(configured.sort()) === JSON.stringify(scopes.slice().sort());
  }, "the configured control scopes");
  assert.equal(await evaluate(`${field("recording-teaching")}.hidden`), !scopes.includes("teaching"));
  assert.ok(await evaluate(`!${field("recorder-form")}.hidden`));
}

export async function verifyBoard(session, ctx) {
  const { evaluate, field, text, click, cameraPressed, screenshot, until } = session;
  await until(() => evaluate(`Array.from(document.querySelectorAll("[data-tactile-points] li")).some(
    (row) => row.textContent.startsWith("fixture-palm · Index 3 · Key 4 ·"))`),
  "the configured contact point and its provider key code");
  await until(() => evaluate(`${field("robot-status")}.textContent.startsWith("Reference pose") ||
    ${field("robot-status")}.textContent.includes("relative to base")`), "the board 3D preview");
  await evaluate(field("robot-canvas") + ".scrollIntoView({ block: 'start' })");
  await screenshot("board-robot-preview.png");
  assert.equal(await evaluate('document.querySelector("#assistant #camera-canvas") !== null'), true);
  assert.equal(await evaluate(`${field("camera-local")} === null`), true);
  assert.ok(await cameraPressed("camera-toggle", false));
  await click("camera-toggle");
  await text("camera-status", "Live");
  await text("camera-source-status", "Live");
  assert.ok(await cameraPressed("camera-toggle", true));
  await evaluate(`${field("assistant")}.scrollIntoView({ block: "center" })`);
  await screenshot("board-assistant-camera.png");
  await click("camera-toggle");
  assert.ok(await cameraPressed("camera-toggle", false));
  await text("camera-source-status", "Stopped");
  await verifyGimbal(session, ctx);
  await verifyTeachingWorkflow(session, ctx);
}
