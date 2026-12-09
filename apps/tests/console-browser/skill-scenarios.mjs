/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

import assert from "node:assert/strict";
import { writeFile } from "node:fs/promises";
import { join } from "node:path";
import { setTimeout as delay } from "node:timers/promises";

const SKILL_STORAGE = "onboard-skill-original";

export async function verifyHandbackRecovery(session, { evidence }) {
  const { evaluate, field, click, until } = session;
  const states = [
    [null, "Device release recovery status is unavailable."],
    ["waiting_for_settlement", "Waiting for the original execution to settle."],
    ["waiting_for_control", "Waiting for Robot Control to confirm the original acquisition outcome."],
    ["unavailable", "Device release recovery is unavailable for this execution."],
  ];
  const readback = [];
  await until(() => evaluate(`!${field("skill-check-handback")}.hidden`), "the original run's device release");
  for (const [status, message] of states) {
    await evaluate(`window.handbackReplay.status = ${JSON.stringify(status)}`);
    await click("skill-check-handback");
    const detail = await until(() => evaluate(`(() => {
      const detail = ${field("skill-handback")}.textContent;
      return detail.includes(${JSON.stringify(message)}) && detail;
    })()`), message);
    assert.equal(await evaluate(`${field("skill-recover-release")}.hidden`), true);
    assert.deepEqual(await evaluate("window.handbackReplay.posts"), []);
    readback.push({ status, detail });
  }
  await evaluate('window.handbackReplay.status = "ready"');
  await click("skill-check-handback");
  await until(() => evaluate(`!${field("skill-recover-release")}.hidden && !${field("skill-recover-release")}.disabled`),
    "Retry device release after the provider reports Ready");
  await click("check-handback");
  await until(() => evaluate(`!${field("handback-receipts")}.hidden
    && ${field("handback-receipts")}.textContent.includes("Device release can be retried.")`),
  "the read-only receipt view to show Ready");
  assert.deepEqual(await evaluate("window.handbackReplay.posts"), []);
  await click("skill-recover-release");
  const settled = await until(() => evaluate(`(() => {
    const detail = ${field("skill-handback")}.textContent;
    return detail.startsWith("Device release confirmed.") && ${field("skill-recover-release")}.hidden && detail;
  })()`), "the original release recovery receipt");
  assert.match(settled, /Recovery release 2 · confirmed/);
  const { original, posts } = await evaluate("window.handbackReplay");
  assert.deepEqual(posts, [{ execution: "18446744073709551615", original }]);
  await writeFile(join(evidence, "handback-recovery.json"), JSON.stringify({ readback, posts, settled }, null, 2));
}

export async function verifyCancelRecovery(session, { parameters, evidence }) {
  const { send, evaluate, field, click, screenshot, until } = session;
  const [reply] = parameters;
  const repeated = reply === "repeated" || reply === "busy-history";
  const pending = reply === "pending";
  const confirmed = reply === "confirmed" || reply === "lost-reply";
  const retryState = confirmed ? "confirmed" : pending || reply === "mismatched" ? "pending" : "unconfirmed";
  const saved = () => evaluate(`JSON.parse(sessionStorage.getItem(${JSON.stringify(SKILL_STORAGE)}))`);
  const hasDetail = (detail) => evaluate(`${field("skill-handback")}.textContent.includes(${JSON.stringify(detail)})`);
  const assertCancellationPending = async (inProgress = false) => {
    assert.equal(await hasDetail(inProgress ? "Cancellation in progress." : "Cancellation is unconfirmed."), true);
    assert.equal(await hasDetail("Device release confirmed."), false);
    assert.equal(await hasDetail("Returned to the starting posture."), false);
    assert.equal(await evaluate(`${field("skill-handback")}.dataset.state`), "unconfirmed");
    assert.equal(await evaluate(`${field("skill-status")}.textContent.includes("Device released.")`), false);
    assert.equal((await saved()).pending, true);
    assert.equal(await evaluate(`${field("skill-start")}.disabled`), true);
  };
  await until(() => evaluate(`!${field("skill-cancel")}.hidden && !${field("skill-cancel")}.disabled`),
    "the original protected run's Cancel skill");
  assert.equal(await evaluate("document.title"), "Onboard Web Console");
  assert.equal(await evaluate(`${field("task-field")}.firstChild.textContent.trim()`), "Task ID");
  assert.equal(await evaluate(`${field("lookup-mode")}.options[0].textContent`), "Task ID");
  await evaluate(`${field("skill-handback")}.closest("details").open = true`);
  await click("skill-cancel");
  if (reply.startsWith("auto-first-")) {
    const request = { path: "/api/motion/cancel", original: [41, 56], after: null };
    const acknowledged = reply !== "auto-first-undispatched";
    const requests = reply === "auto-first-retryable" ? [request, request] : [request];
    if (reply === "auto-first-hidden-ack-lost") {
      await until(() => evaluate('typeof window.dropCancelReply === "function"'), "the first Cancel response in flight");
      await evaluate(`Object.defineProperty(document, "hidden", { configurable: true, value: true });
        document.dispatchEvent(new Event("visibilitychange")); window.dropCancelReply();`);
      await until(() => evaluate(`!${field("skill-retry")}.hidden`), "the unconfirmed reply while hidden");
      assert.deepEqual(await evaluate("window.cancelAutoReads"), []);
      await evaluate('delete document.hidden; document.dispatchEvent(new Event("visibilitychange"))');
    }
    await until(() => hasDetail("Explicit cancellation 4 · pending"), "the numbered first cancellation");
    await until(() => evaluate("window.cancelAutoReads.length > 1"), "read-only refresh of the first cancellation");
    await assertCancellationPending(acknowledged);
    if (reply === "auto-first-wrong-number") assert.equal(await hasDetail("Explicit cancellation 9"), false);
    assert.equal(await hasDetail("Recovery release 2 · confirmed"), true);
    assert.equal(await evaluate(`${field("skill-recover-release")}.hidden`), true);
    assert.equal(await evaluate(`${field("skill-cancel")}.disabled`), acknowledged);
    assert.equal(await evaluate(`${field("skill-retry")}.hidden`), acknowledged);
    assert.deepEqual(await evaluate("window.cancelWrites"), requests);
    if (reply === "auto-first-hidden") {
      await evaluate(`Object.defineProperty(document, "hidden", { configurable: true, value: true });
        document.dispatchEvent(new Event("visibilitychange"))`);
      const reads = await evaluate("window.cancelAutoReads");
      await evaluate('window.cancelAutoPhase = "confirmed"');
      await delay(6200);
      assert.deepEqual(await evaluate("window.cancelAutoReads"), reads);
      assert.equal((await saved()).pending, true);
      await evaluate('delete document.hidden; document.dispatchEvent(new Event("visibilitychange"))');
    } else if (reply === "auto-first-undispatched") {
      await until(() => evaluate(`!${field("skill-retry")}.hidden && !${field("skill-retry")}.disabled`),
        "the original request retry for an undispatched cancellation");
      await click("skill-retry");
    } else if (reply === "auto-first-owner-lost") {
      await evaluate('window.cancelAutoPhase = "not-dispatched"');
      await until(() => evaluate(`!${field("skill-retry")}.hidden && !${field("skill-retry")}.disabled`),
        "an original request retry after its dispatch can no longer be verified");
      await assertCancellationPending();
      assert.deepEqual(await evaluate("window.cancelWrites"), requests);
    } else if (reply === "auto-first-lookup-busy") {
      const bound = await saved();
      await evaluate("window.cancelOriginalBusy = true");
      await click("skill-recover");
      await until(() => evaluate(`window.cancelOriginalBusyReplies === 1 && !${field("skill-recover")}.disabled`),
        "the original request lookup to return 429");
      assert.deepEqual(await saved(), bound);
      await assertCancellationPending(acknowledged);
    }
    await evaluate('window.cancelAutoPhase = "confirmed"');
    await until(() => hasDetail("Explicit cancellation 4 · confirmed"), "confirmation of the original cancellation number");
    assert.equal(await hasDetail("Cancellation confirmed."), true);
    const summary = await evaluate(`${field("skill-status")}.textContent`);
    assert.match(summary, /Skill cancelled.*Device released/);
    const verifiedReset = reply === "auto-first-ack-lost";
    assert.equal(summary.includes("Returned to the starting posture."), verifiedReset);
    const { nodes } = await send("Accessibility.getFullAXTree");
    const byId = new Map(nodes.map(node => [node.nodeId, node]));
    let announcement = nodes.find(node => node.role?.value === "StaticText" && node.name?.value === summary);
    while (announcement && announcement.role?.value !== "status") announcement = byId.get(announcement.parentId);
    assert.ok(announcement?.properties?.some(property => property.name === "live" && property.value.value === "polite"));
    assert.equal((await saved()).pending, false);
    assert.equal(await evaluate(`${field("skill-start")}.disabled`), false);
    const writes = await evaluate("window.cancelWrites");
    assert.deepEqual(writes, reply === "auto-first-undispatched" ? [request, request] : requests);
    await screenshot("cancel-recovery.png");
    await writeFile(join(evidence, "cancel-recovery.json"),
      JSON.stringify({ writes, reads: await evaluate("window.cancelAutoReads"), summary }, null, 2));
    return;
  }
  await until(() => hasDetail("Explicit cancellation 4 · unconfirmed"), "the first cancellation receipt");
  assert.equal((await saved()).pending, true);
  if (reply.startsWith("auto-")) {
    if (reply !== "auto-no-continuation") {
      await until(() => hasDetail("Cancellation retry 5 · pending"), "the recorded continuation");
    }
    if (reply === "auto-no-continuation") {
      await delay(6200);
      const reads = await evaluate("window.cancelAutoReads");
      assert.ok(reads.length > 1);
      assert.ok(reads.every(phase => phase === "awaiting-registration"));
      await delay(1200);
      assert.deepEqual(await evaluate("window.cancelAutoReads"), reads);
      assert.equal((await saved()).pending, true);
      assert.equal(await evaluate(field("skill-check-handback") + ".hidden"), false);
    } else if (reply === "auto-hidden") {
      await evaluate(`Object.defineProperty(document, "hidden", { configurable: true, value: true });
        document.dispatchEvent(new Event("visibilitychange"))`);
      const reads = await evaluate("window.cancelAutoReads");
      await evaluate('window.cancelAutoPhase = "confirmed"');
      await delay(6200);
      assert.deepEqual(await evaluate("window.cancelAutoReads"), reads);
      assert.equal((await saved()).pending, true);
      await evaluate('delete document.hidden; document.dispatchEvent(new Event("visibilitychange"))');
      await until(() => hasDetail("Cancellation retry 5 · confirmed"), "confirmation after becoming visible");
      assert.equal((await saved()).pending, false);
      assert.equal(await evaluate(field("skill-start") + ".disabled"), false);
    } else {
      if (reply === "auto-confirmed") {
        await evaluate("window.cancelAutoReleased = true");
        await until(() => hasDetail("Recovery release 3 · confirmed"), "ordinary release during the pending reset");
        assert.equal(await hasDetail("Cancellation retry 5 · pending"), true);
        await assertCancellationPending();
        await screenshot("cancel-pending-ordinary-release.png");
        await evaluate('window.cancelAutoPhase = "busy"');
        await until(() => hasDetail("Another task request is in progress."), "a transient read failure");
        assert.equal(await hasDetail("Explicit cancellation 4 · unconfirmed"), true);
      }
      const state = reply === "auto-confirmed" ? "confirmed" : "unconfirmed";
      await evaluate(`window.cancelAutoPhase = ${JSON.stringify(state)}`);
      await until(() => hasDetail(`Cancellation retry 5 · ${state}`), "an automatic read of the settled attempt");
      assert.equal((await saved()).pending, state !== "confirmed");
      assert.equal(await evaluate(field("skill-start") + ".disabled"), state !== "confirmed");
      assert.equal(await evaluate(field("skill-recover-release") + ".hidden"), state === "confirmed");
      if (state === "confirmed") assert.equal(await hasDetail("Cancellation confirmed."), true);
      const reads = await evaluate("window.cancelAutoReads");
      await delay(1200);
      assert.deepEqual(await evaluate("window.cancelAutoReads"), reads);
    }
    assert.equal(await hasDetail("Explicit cancellation 4 · unconfirmed"), true);
    const writes = await evaluate("window.cancelWrites");
    assert.deepEqual(writes, [{ path: "/api/motion/cancel", original: [41, 56], after: null }]);
    await screenshot("cancel-recovery.png");
    await writeFile(join(evidence, "cancel-recovery.json"),
      JSON.stringify({ writes, reads: await evaluate("window.cancelAutoReads") }, null, 2));
    return;
  }
  if (reply === "read-failure") {
    const originalReceipt = "Explicit cancellation 4 · unconfirmed";
    await until(() => hasDetail("Device release could not be checked."), "the failed release read");
    assert.equal(await hasDetail("Task Runtime is unavailable."), true);
    assert.equal(await evaluate(field("skill-recover-release") + ".hidden"), true);
    assert.equal(await evaluate(field("skill-start") + ".disabled"), true);
    await evaluate("window.cancelReadStatus = 429");
    await click("skill-recover");
    await until(() => hasDetail("Another task request is in progress."), "the original Task lookup and busy release read");
    assert.equal(await hasDetail(originalReceipt), true);
    await evaluate("window.cancelReadStatus = 200");
    await click("skill-check-handback");
    await until(() => hasDetail("Cancellation retry 5 · unconfirmed"), "the authoritative release readback");
    assert.equal(await hasDetail(originalReceipt), true);
    await assertCancellationPending();
    assert.equal(await evaluate(field("skill-recover-release") + ".hidden"), true);
    assert.equal((await saved()).pending, true);
    const writes = await evaluate("window.cancelWrites");
    assert.deepEqual(writes, [{ path: "/api/motion/cancel", original: [41, 56], after: null }]);
    await screenshot("cancel-recovery.png");
    await writeFile(join(evidence, "cancel-recovery.json"), JSON.stringify({ writes }, null, 2));
    return;
  }
  await assertCancellationPending();
  await until(() => evaluate(`!${field("skill-recover-release")}.disabled
    && !${field("skill-recover-release")}.hidden`), "the original execution's Retry device release");
  assert.deepEqual(await evaluate("window.cancelWrites"), [{ path: "/api/motion/cancel", original: [41, 56], after: null }]);

  await click("skill-recover-release");
  await until(async () => await hasDetail(`Cancellation retry 5 · ${retryState}`)
    && (await saved()).pending === !confirmed, "readback of the same execution after retry");
  assert.equal(await hasDetail("Explicit cancellation 4 · unconfirmed"), true);
  assert.equal(await hasDetail("Recovery release 3 · confirmed"), true);
  if (confirmed) assert.equal(await hasDetail("Cancellation confirmed."), true);
  else await assertCancellationPending();
  const writes = [
    { path: "/api/motion/cancel", original: [41, 56], after: null },
    { path: "/api/motion/recover-handback/1", original: [41, 56], after: "4" },
  ];
  assert.deepEqual(await evaluate("window.cancelWrites"), writes);
  assert.equal(await evaluate(`${field("skill-start")}.disabled`), !confirmed);
  if (pending) {
    await until(() => evaluate(`!${field("skill-recover-release")}.hidden && !${field("skill-recover-release")}.disabled`),
      "the same retry while the registered Release is pending");
    await click("skill-check-handback");
    await until(() => evaluate(`!${field("skill-recover-release")}.hidden && !${field("skill-recover-release")}.disabled`),
      "original readback without another write");
    assert.deepEqual(await evaluate("window.cancelWrites"), writes);
    await click("skill-recover-release");
    await until(async () => await hasDetail("Cancellation retry 5 · confirmed")
      && !(await saved()).pending, "confirmation of the same numbered retry");
    writes.push({ path: "/api/motion/recover-handback/1", original: [41, 56], after: "4" });
    assert.deepEqual(await evaluate("window.cancelWrites"), writes);
  }
  if (repeated) {
    await until(() => evaluate(`!${field("skill-recover-release")}.hidden && !${field("skill-recover-release")}.disabled`),
      "the next retry after the provider confirms the previous failure");
    await click("skill-recover-release");
    await until(async () => await hasDetail("Cancellation retry 6 · confirmed")
      && !(await saved()).pending, "readback after the second retry reply was lost");
    writes.push({ path: "/api/motion/recover-handback/1", original: [41, 56], after: "5" });
    assert.deepEqual(await evaluate("window.cancelWrites"), writes);
    await until(() => evaluate("typeof window.finishHistory === 'function'"), "the open history request");
    await evaluate(`${field("task-support")}.open = true`);
    await click("check-handback");
    await until(() => evaluate(`${field("handback-receipts")}.textContent.includes("Cancellation retry 6")`),
      "both panels displaying the latest cancellation");
    assert.deepEqual(await evaluate("window.cancelReads"), ["/api/task-handbacks/101/cancel-release/1/5"]);
    await evaluate("window.finishHistory()");
    const display = reply === "busy-history" ? "Some earlier cancellation receipts could not be read."
      : "Cancellation retry 5 · unconfirmed";
    await until(() => hasDetail(display), "the original run's history or incomplete status");
    await until(() => evaluate(`${field("handback-receipts")}.textContent.includes(${JSON.stringify(display)})`),
      "the read-only history or incomplete status");
    assert.equal(await evaluate(`${field("skill-start")}.disabled`), false);
  }
  assert.equal(await evaluate(`${field("skill-recover-release")}.hidden`), true);
  if (confirmed || repeated || pending) {
    assert.equal((await saved()).settled, true);
    assert.equal(await evaluate(`${field("skill-diagnostic")}.textContent`), "");
  }
  await screenshot("cancel-recovery.png");
  if (!repeated || reply === "busy-history") {
    await evaluate(`${field("task-support")}.open = true`);
    await click("check-handback");
    await until(() => evaluate(`${field("handback-receipts")}.textContent.includes("Cancellation retry 5")`),
      "the original number in the read-only receipt view");
  }
  await writeFile(join(evidence, "cancel-recovery.json"), JSON.stringify({
    original: await saved(), writes: await evaluate("window.cancelWrites"), reads: await evaluate("window.cancelReads"),
    detail: await evaluate(`${field("skill-handback")}.innerText`),
  }, null, 2));
}

export async function verifySkillAvailability(session, { evidence }) {
  const { evaluate, field, text, click, until } = session;
  const snapshot = () => evaluate(`({
    service: ${field("connection")}.textContent,
    skills: ${field("skill-select")}.options.length,
    start: !${field("skill-start")}.disabled,
    command: !${field("skill-command-submit")}.disabled,
    motor: !${field("jog-position")}.disabled,
    stop: !${field("walk-speed-zero")}.hidden && !${field("walk-speed-zero")}.disabled,
    cancel: !${field("skill-cancel")}.hidden && !${field("skill-cancel")}.disabled,
    checkOriginal: !${field("skill-recover")}.disabled,
  })`);
  await until(async () => {
    const page = await snapshot();
    return page.skills === 4 && page.motor && page;
  }, "the configured skills and motor limits");
  const offline = await snapshot();
  assert.deepEqual(offline, { service: "Unavailable", skills: 4, start: false, command: false,
    motor: true, stop: false, cancel: false, checkOriginal: false });
  await click("skill-start");
  await evaluate(`${field("skill-text")}.requestSubmit();
    import("/js/bus.js").then(({ services }) =>
      services.runVoiceMotion("fixture-turn", { kind: "start" }, { startAvailable: true }, () => true));`, true);
  assert.deepEqual(await evaluate("window.skillServiceReplay.writes"), []);
  await evaluate("window.skillServiceReplay.online = true");
  await until(async () => (await snapshot()).start, "normal skill start after preflight recovers");
  await evaluate(`${field("skill-select")}.selectedIndex = 0;
    ${field("skill-select")}.dispatchEvent(new Event("change"));`);
  await evaluate(`window.skillServiceReplay.holdPreflight = true;
    document.dispatchEvent(new Event("visibilitychange"));`);
  await until(() => evaluate('typeof window.skillServiceReplay.releasePreflight === "function"'),
    "an earlier successful preflight awaiting its reply");
  const preflights = await evaluate("window.skillServiceReplay.statuses.length");
  await evaluate("window.skillServiceReplay.online = false");
  await click("skill-start");
  await text("connection", "Unavailable");
  assert.deepEqual(await snapshot(), offline);
  await evaluate("window.skillServiceReplay.releasePreflight()");
  await click("skill-start");
  await until(() => evaluate(`window.skillServiceReplay.statuses.length > ${preflights}
    && window.skillServiceReplay.statuses.at(-1) === 503`), "the read-only retry after the failed Prepare");
  assert.deepEqual(await evaluate("window.skillServiceReplay.writes"), ["/api/motion/prepare"]);
  assert.deepEqual(await evaluate("window.skillServiceReplay.prepareStatuses"), [503]);
  await evaluate("window.skillServiceReplay.online = true");
  await until(async () => (await snapshot()).start, "preflight recovery after the failed Prepare");
  await click("skill-start");
  await until(async () => (await snapshot()).stop, "the adopted speed controls");
  const original = await evaluate(`sessionStorage.getItem(${JSON.stringify(SKILL_STORAGE)})`);
  await evaluate("window.skillServiceReplay.taskBusy = true");
  await text("skill-task-state", "Task 101 · Active (last known)");
  assert.equal((await snapshot()).service, "Available");
  assert.equal((await snapshot()).stop, false);
  await evaluate("window.skillServiceReplay.taskBusy = false");
  await text("skill-task-state", "Task 101 · Active");
  await evaluate(`Object.assign(window.skillServiceReplay, { online: false, holdTask: true });`);
  await until(() => evaluate('typeof window.skillServiceReplay.releaseTask === "function"'),
    "the task failure reply");
  await click("walk-speed-zero");
  await until(async () => !(await snapshot()).checkOriginal, "the speed change waiting for the task read");
  await evaluate(`window.skillServiceReplay.releaseTask();
    delete window.skillServiceReplay.releaseTask;`);
  await text("connection", "Unavailable");
  await text("skill-task-state", "Task 101 · Active (last known)");
  await text("skill-status", "Lost connection to Skill Runtime. Task 101 was last reported as Active.");
  await until(async () => (await snapshot()).checkOriginal, "the discarded speed change");
  const running = await snapshot();
  assert.deepEqual(running, { ...offline, cancel: true, checkOriginal: true });
  assert.ok(await evaluate("window.skillServiceReplay.taskStatuses.includes(503)"));
  assert.equal(await evaluate(`sessionStorage.getItem(${JSON.stringify(SKILL_STORAGE)})`), original);
  // Hold the recovered record to prove that preflight alone does not refresh the task.
  await evaluate(`Object.defineProperty(document, "hidden", { configurable: true, value: true });
    Object.assign(window.skillServiceReplay, { online: true, holdTask: true });`);
  const taskReads = await evaluate("window.skillServiceReplay.taskStatuses.length");
  await delay(1250);
  assert.equal(await evaluate("window.skillServiceReplay.taskStatuses.length"), taskReads);
  assert.equal((await snapshot()).service, "Unavailable");
  await evaluate(`delete document.hidden;
    document.dispatchEvent(new Event("visibilitychange"));`);
  await text("connection", "Available");
  await until(() => evaluate('typeof window.skillServiceReplay.releaseTask === "function"'),
    "the same task's recovery reply");
  await text("skill-task-state", "Task 101 · Active (last known)");
  assert.equal((await snapshot()).stop, false);
  await evaluate("window.skillServiceReplay.releaseTask()");
  await text("skill-task-state", "Task 101 · Active");
  await until(async () => (await snapshot()).stop, "the newly read active task and support");
  const recovered = await snapshot();
  assert.equal(recovered.motor, true);
  assert.equal(recovered.start, false);
  assert.equal(await evaluate(`sessionStorage.getItem(${JSON.stringify(SKILL_STORAGE)})`), original);
  const { writes, statuses, prepareStatuses, taskStatuses } = await evaluate("window.skillServiceReplay");
  assert.deepEqual(writes, ["/api/motion/prepare", "/api/motion/prepare", "/api/motion/submit"]);
  assert.deepEqual(prepareStatuses, [503, 200]);
  assert.deepEqual([...new Set(statuses)], [503, 200]);
  assert.equal(statuses.at(-1), 200);
  assert.ok(taskStatuses.includes(429));
  assert.equal(taskStatuses.at(-1), 200);
  await evaluate("window.skillServiceReplay.holdSpeedPrepare = true");
  await click("walk-speed-zero");
  await until(() => evaluate('typeof window.skillServiceReplay.releaseSpeedPrepare === "function"'),
    "the prepared speed reply");
  await evaluate(`window.skillServiceReplay.online = false;
    document.dispatchEvent(new Event("visibilitychange"));`);
  await text("connection", "Unavailable");
  await evaluate("window.skillServiceReplay.releaseSpeedPrepare()");
  await until(async () => (await snapshot()).checkOriginal, "the discarded speed preparation");
  const preparedWhileDisconnecting = await snapshot();
  assert.deepEqual(preparedWhileDisconnecting, running);
  assert.equal(await evaluate(`sessionStorage.getItem(${JSON.stringify(SKILL_STORAGE)})`), original);
  const finalWrites = await evaluate("window.skillServiceReplay.writes");
  assert.deepEqual(finalWrites, [...writes, "/api/motion/start/prepare"]);
  await writeFile(join(evidence, "skill-availability.json"),
    JSON.stringify({ offline, running, recovered, preparedWhileDisconnecting, original, writes, finalWrites,
      statuses, prepareStatuses, taskStatuses }, null, 2));
}

export async function verifyWalkTask(session, { evidence }) {
  const { socket, send, evaluate, field, text, click, screenshot, until } = session;
  const retained = () => evaluate(`JSON.parse(sessionStorage.getItem(${JSON.stringify(SKILL_STORAGE)}))`);
  const reload = async () => {
    const previous = await evaluate("performance.timeOrigin");
    await send("Page.reload");
    await until(async () => (await evaluate("performance.timeOrigin")) !== previous,
      "the reloaded Task Console");
  };
  const dropResponse = async ({ data }) => {
    const event = JSON.parse(data);
    if (event.method !== "Fetch.requestPaused") return;
    assert.equal(event.params.responseStatusCode, 200);
    await send("Fetch.failRequest", { requestId: event.params.requestId, errorReason: "Failed" });
  };
  socket.addEventListener("message", dropResponse);
  await send("Fetch.enable", { patterns: [{ urlPattern: "*/api/motion/submit", requestStage: "Response" }] });
  await click("skill-start");
  await until(async () => (await retained())?.pending
    && await evaluate(`${field("skill-recover")}?.disabled === false`), "the retained request after response loss");
  const sent = await retained();
  await send("Fetch.disable");
  socket.removeEventListener("message", dropResponse);
  await reload();
  await until(() => evaluate(`${field("skill-recover")}?.disabled === false`), "the pending original after reload");
  assert.equal(await evaluate(`${field("skill-start")}.disabled`), true);
  const submission = await retained();
  assert.deepEqual(submission.original, sent.original);
  assert.equal(submission.action, "submit");
  assert.equal(submission.pending, true);
  await until(() => evaluate(`${field("skill-cancel")}?.disabled === false`), "withdrawal from the retained submission");
  await click("skill-cancel");
  await text("task-state", "Interrupted");
  const task = await evaluate(`${field("result-id")}.textContent`);
  await text("skill-task-state", `Task ${task} · Interrupted`);
  const withdrawal = await retained();
  assert.deepEqual(withdrawal.original, sent.original);
  assert.deepEqual(withdrawal.request, sent.request);
  assert.equal(withdrawal.action, "cancel");
  assert.equal(withdrawal.pending, false);
  await reload();
  await until(() => evaluate(`${field("skill-recover")}?.disabled === false`), "original request after reload");
  await click("skill-recover");
  await text("task-state", "Interrupted");
  await text("result-id", task);
  assert.deepEqual(await retained(), withdrawal);
  await writeFile(join(evidence, "walk-task.json"), JSON.stringify({ task, submission, withdrawal }));
  await screenshot("walk-task.png");
}

function makeManualHelpers(session, { startupUrl, simulateExpiredCancel }) {
  const { evaluate, field, click, until } = session;
  const retainedManualRun = () => evaluate(`JSON.parse(sessionStorage.getItem(${JSON.stringify(SKILL_STORAGE)}))`);
  const manualMotionReadback = () => evaluate("window.manualMotionReplay");

  async function startManualSkill(skill) {
    assert.equal(await evaluate("location.origin"), new URL(startupUrl).origin);
    assert.equal(await evaluate('document.querySelector(".backend").textContent'), "MuJoCo simulation");
    assert.equal(await evaluate(`${field("robot-canvas")}?.dataset.pose`), "world");
    const select = field("skill-select");
    await until(() => evaluate(`Array.from(${select}.options).some(item => item.value === ${JSON.stringify(skill)})
      && !${field("skill-start")}.disabled`), "the installed skill in the normal Skills list");
    await evaluate(`
      ${select}.value = ${JSON.stringify(skill)};
      ${select}.dispatchEvent(new Event("change"));
      ${field("skill-start")}.focus();
    `);
    await click("skill-start");
    return until(async () => {
      const saved = await retainedManualRun();
      return saved?.manual && saved.skill === skill && saved.manualStart?.execution && saved;
    }, "the original manual Start receipt");
  }

  async function cancelManualSkill(original) {
    await click("skill-cancel");
    if (simulateExpiredCancel) {
      await until(async () => {
        const { wrongOwner } = await manualMotionReadback();
        return wrongOwner && await evaluate(`${field("skill-handback")}.textContent.startsWith("Cancellation is unconfirmed.")
          && !${field("skill-recover")}.disabled`);
      }, "ordinary handback after the explicit Cancel response was lost", 15000);
      assert.equal((await retainedManualRun()).pending, true);
      assert.equal(await evaluate(`${field("skill-start")}.disabled`), true);
      await evaluate("window.manualMotionReplay.expireLookup = true");
      await click("skill-recover");
    }
    const closed = await until(async () => {
      const { handback, submits, starts, cancels, expired, wrongOwner } = await manualMotionReadback();
      const cancellation = handback?.executions.find(item => item.execution_id === item.grant_owner)?.cancel;
      const saved = await retainedManualRun();
      return handback?.settled && cancellation?.state === "confirmed" && saved?.action === "cancel" && !saved.pending
        && (!simulateExpiredCancel || expired) && { saved, handback, submits, starts, cancels, expired, wrongOwner };
    }, "the original cancellation and device handback", 15000);
    assert.deepEqual(closed.saved.original, original.original);
    assert.deepEqual(closed.submits, [original.request]);
    assert.ok(closed.cancels.length >= 1);
    for (const id of closed.cancels) assert.deepEqual(id, original.original);
    await until(() => evaluate(`!${field("skill-start")}.disabled`), "Run skill to be available after Cancel");
    return closed;
  }

  return { retainedManualRun, manualMotionReadback, startManualSkill, cancelManualSkill };
}

export async function verifyManualWalk(session, ctx) {
  const { send, evaluate, field, text, click, screenshot, until } = session;
  const { parameters, evidence, flags: { simulateExpiredCancel } } = ctx;
  const skill = parameters[0];
  const { retainedManualRun, manualMotionReadback, startManualSkill, cancelManualSkill } =
    makeManualHelpers(session, { startupUrl: ctx.startupUrl, simulateExpiredCancel });

  const original = await startManualSkill(skill);
  const adoption = (accept, description) => until(async () => {
    const { handback } = await manualMotionReadback();
    const current = handback?.executions.find(item => item.locomotion)?.locomotion;
    return current?.mode === skill && current.last_adoption?.commanded_velocity
      && await evaluate(`!${field("walk-speed")}.hidden && !${field("walk-speed-zero")}.disabled`)
      && accept(current) && current;
  }, description);
  const key = async (value, code, identifier) => {
    for (const type of ["keyDown", "keyUp"]) {
      await send("Input.dispatchKeyEvent", { type, key: value, code, windowsVirtualKeyCode: identifier });
    }
  };
  const initial = await adoption(() => true, "the first adopted Walk command");
  assert.equal(await evaluate(`!${field("walk-speed-zero")}.hidden && !${field("skill-cancel")}.hidden
    && [...document.querySelectorAll(".skill-actions button")].map(b => b.textContent).join(" ") === "Start Stop Reset Cancel"
    && !${field("skill-cancel")}.classList.contains("stop-primary")`), true);
  await until(() => evaluate(`document.activeElement === ${field("walk-speed")}`),
    "keyboard focus after Run skill");
  const adopted = initial.last_adoption.commanded_velocity;
  const forward = "forward_m_per_s";
  const yaw = "yaw_rad_per_s";
  const sameRun = (newer, previous) => newer.grant === initial.grant
    && newer.device_generation === initial.device_generation
    && newer.last_adoption.transaction.generation === initial.device_generation
    && newer.last_adoption.number !== previous.last_adoption.number;
  const next = (previous, fieldName, accept, description) => adoption(
    value => sameRun(value, previous) && accept(value.last_adoption.commanded_velocity[fieldName], value), description);
  const positiveForward = initial.walk_control[forward][1];
  const positiveYaw = initial.walk_control[yaw][1];
  assert.ok(positiveForward > 0 && positiveYaw > adopted[yaw]);
  const forwardUp = adopted[forward] < positiveForward;
  const zero = (value, result) => value === 0 && result.phase === "Supporting"
    && Object.values(result.last_adoption.commanded_velocity).every(component => component === 0);
  const confirmedZero = (description) => until(async () => {
    const stage = (await retainedManualRun())?.manualStart;
    return stage?.zero === true && stage.state === "Finished" && stage;
  }, description);
  const holdSpeedPrepare = () => evaluate(`
    window.manualMotionReplay.holdSpeedPrepare = true;
    delete window.manualMotionReplay.releaseSpeedPrepare;
  `);
  const speedPrepareHeld = () => until(
    () => evaluate('typeof window.manualMotionReplay.releaseSpeedPrepare === "function"'),
    "the delayed Walk speed preparation",
  );
  const moveFocusAndReleasePrepare = async () => {
    await evaluate(`${field("skill-cancel")}.focus()`);
    assert.equal(await evaluate(`document.activeElement === ${field("skill-cancel")}`), true);
    await evaluate("window.manualMotionReplay.releaseSpeedPrepare()");
  };
  await key(forwardUp ? "ArrowUp" : "ArrowDown", forwardUp ? "ArrowUp" : "ArrowDown", forwardUp ? 38 : 40);
  const moved = await next(initial, forward, value => forwardUp ? value > adopted[forward] : value < adopted[forward],
    "forward speed adopted from the keyboard");
  await key("ArrowLeft", "ArrowLeft", 37);
  const turned = await next(moved, yaw, value => value > moved.last_adoption.commanded_velocity[yaw],
    "turn speed adopted from the keyboard");
  await evaluate(`${field("walk-speed-yaw")}.focus()`);
  assert.equal(await evaluate(`document.activeElement === ${field("walk-speed-yaw")}`), true);
  await holdSpeedPrepare();
  await key("x", "KeyX", 88);
  await speedPrepareHeld();
  await moveFocusAndReleasePrepare();
  const stoppedWithX = await next(turned, forward, zero, "X to command zero after focus moved within the same page");
  const xReceipt = await confirmedZero("the original X receipt without another key");
  await evaluate(`${field("walk-speed")}.focus()`);
  await key("ArrowUp", "ArrowUp", 38);
  const resumedAfterX = await next(stoppedWithX, forward, value => value > 0, "walking after X");
  const startsBeforeStop = (await manualMotionReadback()).starts.length;
  await holdSpeedPrepare();
  await key("ArrowLeft", "ArrowLeft", 37);
  await speedPrepareHeld();
  await click("walk-speed-zero");
  assert.equal(await evaluate(`document.activeElement === ${field("walk-speed")}`), true);
  await moveFocusAndReleasePrepare();
  const stoppedWithButton = await next(resumedAfterX, forward, zero, "queued Stop to command zero on the same grant");
  const buttonReceipt = await confirmedZero("the original Stop receipt without another key");
  await text("skill-status", "Zero velocity applied.");
  assert.notDeepEqual(buttonReceipt.original, xReceipt.original);
  assert.equal((await manualMotionReadback()).starts.length, startsBeforeStop + 1);
  await evaluate(`${field("walk-speed")}.focus()`);
  await key("ArrowUp", "ArrowUp", 38);
  const resumedAfterButton = await next(stoppedWithButton, forward, value => value > 0, "walking after Stop");
  assert.deepEqual((await retainedManualRun()).original, original.original);
  await evaluate(`${field("skill-panel")}.scrollIntoView({ block: "start" })`);
  await screenshot("manual-walk.png");
  const closed = await cancelManualSkill(original);

  let hiddenStart;
  let hiddenVoice;
  if (!simulateExpiredCancel) {
    await evaluate(`Object.assign(window.manualMotionReplay, { holdHandback: true, preparesAfterHandback: 0 });
      undefined;`);
    await click("skill-start");
    await until(() => evaluate(`typeof window.manualMotionReplay.releaseHandback === "function"
      && ${field("skill-start")}.disabled`), "the new run waiting on the old device release");
    await evaluate(`window.dispatchEvent(new PageTransitionEvent("pagehide"));
      window.manualMotionReplay.releaseHandback();`);
    await until(() => evaluate(`!${field("skill-start")}.disabled`), "the cancelled start to release the page");
    const { preparesAfterHandback } = await manualMotionReadback();
    assert.equal(preparesAfterHandback, 0);
    assert.deepEqual((await retainedManualRun()).original, original.original);
    await evaluate("delete window.manualMotionReplay.preparesAfterHandback");
    hiddenStart = { event: "pagehide", preparesAfterHandback };

    const turn = "fixture-voice-turn";
    const voiceOriginal = [41, 56];
    await evaluate(`window.manualMotionReplay.voiceLeave = {
        original: ${JSON.stringify(voiceOriginal)}, prepares: [], submits: [], withdrawals: [],
      };
      window.voiceLeaveRun = import("/js/bus.js").then(({ services }) =>
        services.runVoiceMotion(${JSON.stringify(turn)}, { kind: "start" }, { startAvailable: true }, () => !document.hidden));
      undefined;`);
    await until(() => evaluate('typeof window.manualMotionReplay.voiceLeave.releasePrepare === "function"'),
      "the voice Prepare reply to be held");
    await evaluate(`Object.defineProperty(document, "hidden", { value: true, configurable: true });
      document.dispatchEvent(new Event("visibilitychange"));
      delete document.hidden;
      document.dispatchEvent(new Event("visibilitychange"));
      window.manualMotionReplay.voiceLeave.releasePrepare();`);
    await evaluate("window.voiceLeaveRun", true);
    const { voiceLeave: { prepares, submits, withdrawals } } = await manualMotionReadback();
    assert.deepEqual(prepares, [{ turn }, { turn, recovery_only: true }]);
    assert.deepEqual(submits, []);
    assert.deepEqual(withdrawals, [voiceOriginal]);
    assert.equal((await retainedManualRun()).pending, false);
    hiddenVoice = { prepares, submits, withdrawals };
  }
  await writeFile(join(evidence, "manual-walk.json"), JSON.stringify({
    skill, original, initial, moved, turned, stoppedWithX, xReceipt, resumedAfterX,
    stoppedWithButton, buttonReceipt, resumedAfterButton, closed, hiddenStart, hiddenVoice,
  }, null, 2));
}

export async function verifyManualTransition(session, ctx) {
  const { evaluate, field, screenshot, until } = session;
  const { parameters, evidence, flags: { simulateExpiredCancel } } = ctx;
  const skill = parameters[0];
  const { manualMotionReadback, startManualSkill, cancelManualSkill } =
    makeManualHelpers(session, { startupUrl: ctx.startupUrl, simulateExpiredCancel });

  const original = await startManualSkill(skill);
  const startCheck = 'document.querySelector("#skill-stage-history button")';
  const startResult = 'document.querySelector("#skill-stage-history span")';
  const finished = `Execution ${original.manualStart.execution} · Finished`;
  await evaluate(`${field("skill-panel")}.querySelector("details").open = true`);
  await until(async () => {
    if (await evaluate(`${startResult}?.textContent === ${JSON.stringify(finished)}`)) return true;
    await evaluate(`if (!${startCheck}?.disabled) ${startCheck}?.click()`);
    await delay(200);
  }, "the original Transition Start to finish", 15000);
  const supporting = (view) => view.handback?.executions.find(item => {
    const report = item.locomotion;
    return report?.mode === skill && report.phase === "Supporting" && report.walk_control === null
      && report.last_adoption?.commanded_velocity === null
      && report.last_adoption.transaction.generation === report.device_generation;
  })?.locomotion;
  const firstSupport = await until(async () => supporting(await manualMotionReadback()),
    "device support after the transition");
  const held = await until(async () => {
    const current = supporting(await manualMotionReadback());
    return current
      && BigInt(current.last_adoption.transaction.request) > BigInt(firstSupport.last_adoption.transaction.request)
      && current;
  }, "a subsequent adopted support cycle");
  assert.equal(held.grant, firstSupport.grant);
  assert.equal(held.device_generation, firstSupport.device_generation);
  assert.equal(held.last_adoption.number, firstSupport.last_adoption.number);
  assert.equal(await evaluate(`${field("walk-speed")}.hidden && !${field("walk-speed-zero")}.hidden && ${field("walk-speed-zero")}.disabled && ${field("skill-start")}.disabled
    && !${field("skill-cancel")}.disabled && ${field("skill-task-state")}.textContent.includes(" · Active")`), true);
  await evaluate(`${field("skill-panel")}.scrollIntoView({ block: "start" })`);
  await screenshot("manual-transition.png");
  const closed = await cancelManualSkill(original);
  assert.deepEqual(closed.starts, [original.manualStart.request]);
  await writeFile(join(evidence, "manual-transition.json"), JSON.stringify({
    skill, original, finished, atSupport: firstSupport, held, closed,
  }, null, 2));
}
