/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

import assert from "node:assert/strict";
import { writeFile } from "node:fs/promises";
import { join } from "node:path";

export async function verifyControl(session, { scenario, parameters, evidence }) {
  const { send, evaluate, field, text, click, screenshot, checkNarrowLayout, until } = session;
  const [number, grant] = parameters;
  const confirmed = scenario === "control";
  const invalid = scenario === "control-invalid";
  const status = confirmed ? "Handback confirmed" : "Handback unconfirmed";
  const openScope = async () => {
    await until(() => evaluate(`!${field("control-scope")}.disabled && ${field("control-scope")}.value`),
      "the configured control scope");
    await evaluate(`if (${field("control-scope")}.value === "joint") ${field("control-support")}.open = true;`);
    await click("control-connect");
    await until(() => evaluate(`!${field("control-send")}.disabled`), "an open control session");
  };
  await evaluate(`${field("control-number")}.value = ${JSON.stringify(number)}`);
  await evaluate(`${field("control-grant")}.value = ${JSON.stringify(grant)}`);
  assert.ok(await evaluate(`${field("control-send")}.disabled`));
  await openScope();
  await click("control-send");
  await text("control-status", invalid
    ? "Release outcome unknown. Look up the original release number."
    : `${status} · release ${number}`);
  const original = await evaluate(`${field("control-outcome")}.textContent`);
  if (invalid) {
    assert.equal(original, "");
    assert.ok(await evaluate(`${field("control-outcome")}.hidden`));
  } else {
    const closed = JSON.parse(original).Closed;
    assert.equal(closed.handed_back, confirmed);
    assert.equal(String(closed.grant), grant);
  }
  await send("Page.reload");
  await until(() => evaluate(`${field("control-number")}?.value === ""`), "the reloaded control panel");
  assert.ok(await evaluate(`${field("control-send")}.disabled`));
  await text("connection", "Unavailable");
  await evaluate(`${field("control-number")}.value = ${JSON.stringify(number)}`);
  await click("control-query");
  await text("control-status", invalid
    ? "Could not read the original release outcome from Robot Control."
    : `${status} · release ${number}`);
  await text("control-outcome", original);
  if (confirmed) {
    const canceled = [
      'window.dispatchEvent(new Event("blur"))',
      `${field("control")}.dispatchEvent(new PointerEvent("pointercancel", { bubbles: true }))`,
      `Object.defineProperty(document, "hidden", { configurable: true, value: true });
       document.dispatchEvent(new Event("visibilitychange"));
       delete document.hidden;`,
    ];
    for (const event of canceled) {
      await openScope();
      await evaluate(event);
      await until(() => evaluate(`!${field("control-scope")}.disabled
        && ${field("release-current")}.hidden && ${field("control-send")}.disabled`), "the closed control session");
    }
  }
  await evaluate(`${field("control")}?.scrollIntoView({ block: "end" })`);
  await screenshot(`${scenario}-release.png`);
  await checkNarrowLayout();
  if (!invalid) await writeFile(join(evidence, `${scenario}-release.json`), original);
  console.log(`Chrome verified ${scenario} for the release and its original-number lookup.`);
}

export async function verifyObservations(session, { input }) {
  const { evaluate, field, text, screenshot, checkNarrowLayout, until } = session;
  await text("observation-status", "Connected · waiting for feedback");
  console.log("Ready");
  const expected = JSON.parse((await input.next()).value);
  await text("observation-status", "Live");
  await text("observation-binding", expected.binding);
  await text("observation-boot", expected.boot);
  await text("observation-generation", expected.generation);
  await text("observation-time", expected.time);
  assert.match(await evaluate(`${field("observation-joints")}.textContent`), /elbow · 0\.000 rad/);
  const receiptText = `${field("observation-receipt")}.textContent`;
  await until(() => evaluate(`${receiptText} && JSON.parse(${receiptText}).operation.number ===
    ${JSON.stringify(expected.release)}`), "the observed original release number");
  const receipt = await evaluate(receiptText);
  assert.equal(JSON.parse(receipt).operation.number, expected.release);
  assert.equal(JSON.parse(receipt).outcome.Closed.handed_back, true);
  await evaluate(`${field("observations")}.scrollIntoView({ block: "start" })`);
  await screenshot("console-observations.png");
  await checkNarrowLayout();
  await text("observation-status", "Stale · previous sample");
  console.log("Stale");
  await text("observation-status", "Disconnected · coverage unknown");
  assert.equal(await evaluate(`${field("observation-receipt")}.textContent`), "");
  console.log("Disconnected");
  await text("observation-status", "Connected · waiting for feedback");
  await text("observation-generation", "—");
  await text("observation-time", "—");
  console.log("Reconnected");
}

export async function verifyObservationClock(session, { input }) {
  const { evaluate, field, text, screenshot } = session;
  const expected = JSON.parse((await input.next()).value);
  await text("observation-status", "Connected · sample age unavailable");
  await text("observation-binding", expected.binding);
  await text("observation-boot", expected.boot);
  await text("observation-time", expected.time);
  await evaluate(field("observations") + ".scrollIntoView({ block: 'start' })");
  await screenshot("console-observation-clock.png");
  console.log("Chrome preserved the source timestamp with unknown sample age.");
}

export async function verifyJog(session, { scenario, parameters, evidence, startupUrl }) {
  const { send, evaluate, field, text, click, screenshot, until } = session;
  if (scenario === "jog-lookup") {
    await evaluate(`window.fetch = new Proxy(window.fetch, {
      apply: (target, receiver, args) => window.deferJogPulse &&
        args[0] === "/api/control/session/pulse"
        ? Promise.resolve(new Response(null, { status: 204 }))
        : Reflect.apply(target, receiver, args)
    });`);
  }
  if (scenario === "jog-late-hold") {
    await evaluate(`window.fetch = new Proxy(window.fetch, {
      async apply(target, receiver, args) {
        const reply = await Reflect.apply(target, receiver, args);
        if (args[0].startsWith("/api/control/jog/hold/")) {
          window.heldJogReceipt = await reply.clone().json();
          await new Promise(resolve => { window.releaseJogReply = resolve; });
        }
        return reply;
      }
    });`);
  }
  const [axis, joint] = scenario === "board" ? [17, "right_elbow_pitch_joint"] : [22, "axis-5"];
  const openJoint = async (name) => {
    await until(() => evaluate(`[...${field("jog-joint")}.options].some(option => option.value === ${JSON.stringify(name)})`),
      "the provider joint list before focusing the picker");
    await evaluate(`${field("jog-joint")}.value = ${JSON.stringify(name)};
      ${field("jog-joint")}.dispatchEvent(new Event("change"));`);
    await until(() => evaluate(`!${field("jog-position")}.disabled`), "the selected motor range");
  };
  const target = (radians) => evaluate(`{
    const slider = ${field("jog-position")};
    slider.dispatchEvent(new PointerEvent("pointerdown"));
    slider.value = ${JSON.stringify(radians)};
    slider.dispatchEvent(new Event("input"));
  }`);
  const queryAcquire = async (number) => {
    await evaluate(`${field("jog-operation")}.value = "acquire";
      ${field("jog-number")}.value = ${JSON.stringify(number)};
      ${field("jog-query")}.requestSubmit();`);
    await text("control-status", `Closed · ${number}`);
  };
  const waitForClosure = (number) => until(() => evaluate(`import("/js/api.js").then(({ consoleFetch }) =>
    consoleFetch("/api/control/jog/acquire/${number}", { headers: { "X-Control-Scope": "joint" } })
      .then(response => response.json()).then(value => value.Closed?.handed_back === true))`, true),
  "the provider's original Closed receipt");
  await evaluate(`{
    const fetcher = window.fetch;
    window.controlWrites = [];
    window.fetch = function(path, options) {
      if (typeof path === "string" && path.startsWith("/api/control/") && options.method === "POST") {
        window.controlWrites.push(path);
      }
      if (typeof path === "string" && path.startsWith("/api/control/jog/position/") && options.method === "POST") {
        window.positionOriginal = path.split("/").at(-1);
      }
      return fetcher.apply(this, arguments);
    };
  }`);
  await openJoint(joint);
  assert.equal(await evaluate(`${field("control-connect")}.closest("details") === ${field("control-support")}
    && ${field("release-current")}.hidden`), true);
  await evaluate(`${field("jog-joint")}.focus()`);
  assert.deepEqual(await evaluate("window.controlWrites"), []);
  assert.deepEqual(await evaluate(`[${field("jog-position")}.min, ${field("jog-position")}.max]`),
    ["-0.5", "0.5"]);
  assert.equal(await evaluate(`${field("control-grant")}.value`), "");
  if (scenario === "jog-lost-first-write") {
    const action = parameters[0] === "position" ? "position" : "acquire";
    await evaluate(`window.fetch = new Proxy(window.fetch, {
      async apply(target, receiver, args) {
        const reply = await Reflect.apply(target, receiver, args);
        if (args[0].startsWith("/api/control/jog/${action}/") && args[1].method === "POST") {
          window.lostMotorReply = await reply.json();
          throw new TypeError("Lost control response");
        }
        return reply;
      },
    });`);
    await target("0.125");
    await text("control-status", "Control operation outcome unknown. Look up the original number.");
    const operation = await evaluate(`${field("jog-number")}.value`);
    const lost = await evaluate("window.lostMotorReply");
    assert.ok(action === "position" ? lost.Submitted : lost.Granted);
    await until(() => evaluate(`${field("control-send")}.disabled && ${field("release-current")}.hidden`),
      "the write session to close after the lost reply");
    if (action === "acquire") {
      await waitForClosure(operation);
      await queryAcquire(operation);
    } else {
      await evaluate(`${field("jog-query")}.requestSubmit()`);
      await text("control-status", `Submitted · ${operation}`);
    }
    await writeFile(join(evidence, "lost-first-write.json"), JSON.stringify({
      action, operation, lost, receipt: JSON.parse(await evaluate(`${field("control-outcome")}.textContent`)),
      writes: await evaluate("window.controlWrites"),
    }));
    return;
  }
  if (scenario === "jog") {
    await evaluate(`${field("control")}.scrollIntoView({ block: "start" })`);
    await screenshot("single-motor-ready.png");
    await evaluate(`window.fetch = new Proxy(window.fetch, {
      async apply(target, receiver, args) {
        const reply = await Reflect.apply(target, receiver, args);
        if (args[0] === "/api/control/session" && args[1].method === "POST") {
          await new Promise(resolve => { window.releaseMotorSession = resolve; });
        }
        return reply;
      },
    });`);
    await target("-0.375");
    await until(() => evaluate("Boolean(window.releaseMotorSession)"), "the first control session response");
    await click("release-current");
    await evaluate("window.releaseMotorSession(); window.releaseMotorSession = undefined");
    await until(() => evaluate(`${field("release-current")}.hidden`), "the canceled session to close");
    assert.deepEqual(await evaluate("window.controlWrites"), [
      "/api/control/session",
      "/api/control/session/settle",
    ]);
    await target("-0.375");
    await until(() => evaluate("Boolean(window.releaseMotorSession)"), "the next control session response");
    assert.equal(await evaluate(`${field("jog-position")}.disabled`), false);
    await target("0.125");
    assert.deepEqual(await evaluate("window.controlWrites"), [
      "/api/control/session",
      "/api/control/session/settle",
      "/api/control/session",
    ]);
    await evaluate("window.releaseMotorSession()");
    await until(() => evaluate("Boolean(window.positionOriginal)"), "the first slider position");
    await evaluate(`{
      const form = ${field("target-form")};
      const local = form.querySelector('[value="simulation"]');
      local.checked = true;
      local.dispatchEvent(new Event("change", { bubbles: true }));
      ${field("target-port")}.value = "1";
      form.requestSubmit();
    }`);
    await text("target-message", "Use Release control to finish the motor session before switching.");
    assert.equal(await evaluate("location.origin"), new URL(startupUrl).origin);
  } else {
    await target("0.125");
  }
  if (scenario === "jog-late-hold") {
    await until(() => evaluate("Boolean(window.releaseJogReply)"), "the provider Hold response");
    assert.equal(await evaluate("window.heldJogReceipt.Submitted.axes[0].adoption"), "Adopted");
    const grant = await evaluate(`${field("control-grant")}.value`);
    const hold = await evaluate(`${field("jog-number")}.value`);
    const acquire = (BigInt(hold) - 1n).toString();
    await waitForClosure(acquire);
    await queryAcquire(acquire);
    await evaluate("window.releaseJogReply()");
    await until(() => evaluate(`!${field("release-current")}.disabled && ${field("control-grant")}.value === ""`),
      "the late Hold settling with no position submission");
    assert.equal(await evaluate("Boolean(window.positionOriginal)"), false);
    assert.equal(await evaluate(`${field("jog-number")}.value`), acquire);
    await writeFile(join(evidence, "late-hold.json"), JSON.stringify({ grant, acquire, hold }));
    return;
  }
  await until(() => evaluate(`window.positionOriginal &&
    ${field("control-status")}.textContent === "Submitted · " + window.positionOriginal`),
  "the slider position submission");
  const operation = await evaluate("window.positionOriginal");
  const hold = (BigInt(operation) - 1n).toString();
  const grant = await evaluate(`${field("control-grant")}.value`);
  const original = await evaluate(`${field("control-outcome")}.textContent`);
  const adoption = JSON.parse(original).Submitted.axes[0];
  assert.deepEqual([adoption.axis, adoption.joint, adoption.adoption], [axis, joint, "Adopted"]);
  if (scenario === "jog-lookup") {
    const acquire = (BigInt(hold) - 1n).toString();
    await evaluate("window.deferJogPulse = true");
    await waitForClosure(acquire);
    await queryAcquire(acquire);
    assert.equal(await evaluate(`${field("control-grant")}.value`), "");
    await click("release-current");
    await until(() => evaluate(`!${field("jog-position")}.disabled && ${field("release-current")}.hidden`),
      "the explicit release before a new grant");
    await evaluate(`window.deferJogPulse = false; ${field("jog-joint")}.blur()`);
    await openJoint("axis-6");
    await target("0.125");
    await until(() => evaluate(`${field("control-grant")}.value !== "" &&
      ${field("control-status")}.textContent.startsWith("Submitted")`), "the new joint grant");
    const successor = await evaluate(`${field("control-grant")}.value`);
    assert.notEqual(successor, grant);
    await queryAcquire(acquire);
    assert.equal(await evaluate(`${field("control-grant")}.value`), successor);
  }
  if (scenario === "jog-expiry") {
    await until(() => evaluate(`${field("control-grant")}.value === "" && !${field("release-current")}.hidden
      && !${field("release-current")}.disabled`), "the Release control action after grant expiry");
    await click("release-current");
    await until(() => evaluate(`${field("release-current")}.hidden && !${field("control-scope")}.disabled`),
      "the expired session to close on release");
  }
  await evaluate('window.dispatchEvent(new Event("blur"))');
  await until(() => evaluate(`${field("control-send")}.disabled`), "the provider session close");
  await send("Page.reload");
  await text("connection", scenario === "board" ? "Available" : "Unavailable");
  await evaluate(`${field("jog-operation")}.value = "position";
    ${field("jog-number")}.value = ${JSON.stringify(operation)};
    ${field("jog-query")}.requestSubmit();`);
  await text("control-status", `Submitted · ${operation}`);
  await text("control-outcome", original);
  await writeFile(join(evidence, "jog.json"), JSON.stringify({
    grant, hold, operation, acquire: (BigInt(hold) - 1n).toString(), receipt: JSON.parse(original),
  }));
  console.log("Chrome verified the selected joint, position, session close and original-number lookup.");
}

export async function verifyJogEndpoints(session, { parameters, evidence }) {
  const { send, evaluate, field, text, click, screenshot, checkNarrowLayout, until } = session;
  const limits = JSON.parse(parameters[0]);
  const refresh = parameters[1] === "refresh";
  const measurements = parameters[2] && JSON.parse(parameters[2]);
  const slider = field("jog-position");
  const picker = field("jog-joint");
  const display = value => value.toFixed(3).replace(/^-0\.000$/, "0.000");
  if (measurements) await checkNarrowLayout();
  await evaluate(`{
    const fetchConsole = window.fetch;
    window.positionRequests = [];
    ${slider}.addEventListener("input", event => {
      window.lastRangeInput = { value: event.currentTarget.valueAsNumber, trusted: event.isTrusted };
    }, { capture: true });
    window.fetch = async function(path, options) {
      const position = typeof path === "string" && path.startsWith("/api/control/jog/position/")
        && options.method === "POST";
      const request = position ? { number: path.split("/").at(-1), joint: ${picker}.value,
        body: JSON.parse(options.body), raw: window.lastRangeInput, displayed: ${field("jog-target")}.textContent,
        range: ${field("jog-range")}.textContent, measured: ${field("jog-measured")}.textContent } : undefined;
      const reply = await fetchConsole.apply(this, arguments);
      if (request) window.positionRequests.push({ ...request, reply: await reply.clone().json() });
      return reply;
    };
  }`);
  const select = async (joint) => {
    await until(() => evaluate(`!${picker}.disabled
      && Array.from(${picker}.options).some(option => option.value === ${JSON.stringify(joint)})`),
    "the confirmed motor list");
    await evaluate(`${picker}.value = ${JSON.stringify(joint)};
      ${picker}.dispatchEvent(new Event("change"));`);
    await until(() => evaluate(`!${slider}.disabled && ${picker}.value === ${JSON.stringify(joint)}`),
      "the selected motor to settle");
  };
  const drag = async (side) => {
    const { x, right, y, start } = await evaluate(`{
      const slider = ${slider};
      slider.scrollIntoView({ block: "center" });
      const bounds = slider.getBoundingClientRect();
      const ratio = (slider.valueAsNumber - Number(slider.min)) / (Number(slider.max) - Number(slider.min));
      ({ x: bounds.left, right: bounds.right, y: bounds.top + bounds.height / 2,
         start: bounds.left + 8 + (bounds.width - 16) * ratio });
    }`);
    const end = side === "max" ? right - 1 : x + 1;
    await send("Input.dispatchMouseEvent", { type: "mousePressed", x: start, y, button: "left", buttons: 1, clickCount: 1 });
    await send("Input.dispatchMouseEvent", { type: "mouseMoved", x: end, y, button: "left", buttons: 1 });
    await send("Input.dispatchMouseEvent", { type: "mouseReleased", x: end, y, button: "left", clickCount: 1 });
  };
  const readback = [];
  const check = async (joint, expected, input) => {
    const before = await evaluate("window.positionRequests.length");
    await input();
    const receipt = await until(async () => (await evaluate("window.positionRequests")).slice(before)
      .find(row => row.joint === joint && Math.abs(row.body - expected) < 1e-8), "the position receipt");
    readback.push(receipt);
    await writeFile(join(evidence, "jog-endpoints.json"), JSON.stringify(readback, null, 2));
    assert.equal(receipt.body, expected);
    assert.equal(receipt.displayed, display(expected));
    assert.ok(["Adopted", "AlreadySatisfied"].includes(receipt.reply.Submitted?.axes[0]?.adoption));
    return receipt;
  };
  for (const [index, { joint, min_rad: min, max_rad: max }] of limits.entries()) {
    await select(joint);
    if (index === 0 && refresh) {
      assert.notEqual(await evaluate(`Number(${slider}.max)`), max);
      await drag("max");
      await text("control-status", "Motor range changed. Check the range and adjust again.");
      assert.deepEqual(await evaluate("window.positionRequests"), []);
    }
    assert.deepEqual(await evaluate(`[Number(${slider}.min), Number(${slider}.max), ${slider}.step]`), [min, max, "any"]);
    await text("jog-range", `${display(min)} … ${display(max)} rad`);
    if (measurements) await text("jog-measured", measurements[joint]);
    for (const [side, expected] of [["max", max], ["min", min]]) {
      assert.equal((await check(joint, expected, () => drag(side))).raw.trusted, true);
    }
    if (measurements) await screenshot(`${joint}-narrow.png`);
    await check(joint, 0.125, () => evaluate(`{
      ${slider}.value = "0.125";
      ${slider}.dispatchEvent(new Event("input"));
    }`));
  }
  await click("release-current");
  await until(() => evaluate(`${field("release-current")}.hidden`), "the original slider session to close");
}

export async function verifyGimbal(session, ctx) {
  const { evaluate, field, text, click, until } = session;
  const { evidence } = ctx;
  await until(() => evaluate(`Array.from(${field("control-scope")}.options).some(option => option.value === "gimbal")`),
    "the configured Gimbal scope");
  await evaluate(`${field("control-scope")}.value = "gimbal"`);
  await click("control-connect");
  await until(() => evaluate(`!${field("gimbal-control")}.hidden`), "authorized Gimbal mode");
  assert.ok(await evaluate(`${field("joint-control")}.hidden`));
  assert.deepEqual(await evaluate(`[${field("gimbal-yaw")}.min, ${field("gimbal-yaw")}.max,
    ${field("gimbal-pitch")}.min, ${field("gimbal-pitch")}.max]`), ["-30", "20", "-10", "12"]);
  await click("gimbal-acquire");
  await until(() => evaluate(`!${field("gimbal-home")}.disabled`), "the Gimbal grant");
  const originalGrant = await evaluate(`${field("control-grant")}.value`);
  const acquire = await evaluate(`${field("jog-number")}.value`);
  const submissions = {};
  for (const action of ["calibrate", "home", "relative", "stop"]) {
    if (action === "relative") {
      await evaluate(`${field("gimbal-yaw")}.value = "5"; ${field("gimbal-pitch")}.value = "-2";`);
    }
    await click(`gimbal-${action}`);
    const number = (BigInt(acquire) + BigInt(Object.keys(submissions).length) + 1n).toString();
    await text("control-status", `GimbalSubmitted · ${number}`);
    const receipt = await evaluate(`${field("control-outcome")}.textContent`);
    assert.equal(JSON.parse(receipt).GimbalSubmitted.adoption, "Adopted");
    submissions[action] = { number, receipt };
    if (action === "relative") {
      await text("observation-gimbal-pose", "Yaw 5.000° · Pitch -2.000° (calibration alignment) · Yaw rate 1.250°/s");
    }
  }
  await evaluate(`${field("control-number")}.value = "41"`);
  await click("control-send");
  await text("control-status", "Handback confirmed · release 41");
  const release = await evaluate(`${field("control-outcome")}.textContent`);
  const grant = JSON.parse(release, (key, value, context) =>
    key === "grant" && typeof value === "number" ? context.source : value).Closed.grant;
  assert.equal(String(grant), originalGrant);
  await until(() => evaluate(`${field("gimbal-control")}.hidden`), "the Gimbal session handback");
  await evaluate(`${field("jog-operation")}.value = "gimbal/home";
    ${field("jog-number")}.value = ${JSON.stringify(submissions.relative.number)};
    ${field("jog-query")}.requestSubmit();`);
  await text("control-status", `GimbalSubmitted · ${submissions.relative.number}`);
  assert.equal(await evaluate(`${field("control-outcome")}.textContent`), submissions.relative.receipt);
  await writeFile(join(evidence, "gimbal.json"), JSON.stringify({ originalGrant, acquire, submissions, release }));
  console.log("Chrome used the authorized Gimbal scope, verified the independent pose stream and read the original receipt.");
  if (await evaluate(`Array.from(${field("control-scope")}.options).some(option => option.value === "joint")`)) {
    await evaluate(`${field("control-scope")}.value = "joint"`);
    await verifyJog(session, ctx);
  }
}
