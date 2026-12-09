/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

import assert from "node:assert/strict";
import { spawn } from "node:child_process";
import { once } from "node:events";
import { mkdtemp, readFile, rm, writeFile } from "node:fs/promises";
import { tmpdir } from "node:os";
import { join } from "node:path";
import { setTimeout as delay } from "node:timers/promises";

export async function until(predicate, description, timeoutMs = 6000) {
  const deadline = Date.now() + timeoutMs;
  while (Date.now() < deadline) {
    const value = await predicate();
    if (value) return value;
    await delay(50);
  }
  throw new Error(`Timed out waiting for ${description}`);
}

export function field(id) {
  return `document.getElementById(${JSON.stringify(id)})`;
}

export async function launchBrowserSession({ browser, evidence, flags, scenario }) {
  const profile = await mkdtemp(join(tmpdir(), "onboard-console-browser-"));
  const processHandle = spawn(browser, [
    "--headless=new",
    ...(scenario === "board" ? ["--no-proxy-server", "--no-sandbox", "--disable-setuid-sandbox"] : []),
    ...((["preview", "board", "jog-endpoints"].includes(scenario) || flags.checksManualMotion)
      ? ["--use-angle=swiftshader", "--enable-unsafe-swiftshader"] : []),
    ...(scenario === "local-camera" || flags.checksVoiceMonitor
      ? ["--use-fake-device-for-media-stream", "--use-fake-ui-for-media-stream"] : []),
    "--disable-background-networking",
    "--disable-dev-shm-usage",
    "--no-first-run",
    "--remote-debugging-port=0",
    `--user-data-dir=${profile}`,
    "about:blank",
  ], { stdio: ["ignore", "ignore", "inherit"] });

  let socket;
  const close = async () => {
    if (processHandle.exitCode === null && processHandle.signalCode === null) {
      const stopped = once(processHandle, "exit");
      if (socket?.readyState === WebSocket.OPEN) {
        socket.send(JSON.stringify({ id: 0, method: "Browser.close" }));
        await Promise.race([stopped, delay(1000, undefined, { ref: false })]);
      }
      if (processHandle.exitCode === null && processHandle.signalCode === null) {
        processHandle.kill();
        await stopped;
      }
    }
    socket?.close();
    await rm(profile, { recursive: true, force: true, maxRetries: 5 });
  };

  try {
    const port = await until(async () => {
      if (processHandle.exitCode !== null) throw new Error("Browser exited during startup");
      const address = await readFile(join(profile, "DevToolsActivePort"), "utf8")
        .catch((error) => {
          if (error.code !== "ENOENT") throw error;
          return "";
        });
      return address.split("\n", 1)[0];
    }, "the Chrome DevTools port");
    const tabs = await (await fetch(`http://127.0.0.1:${port}/json/list`)).json();
    const page = tabs.find((tab) => tab.type === "page");
    assert.ok(page);
    socket = new WebSocket(page.webSocketDebuggerUrl);
    await once(socket, "open");

    const pending = new Map();
    let sequence = 0;
    socket.addEventListener("message", ({ data }) => {
      const reply = JSON.parse(data);
      const waiter = pending.get(reply.id);
      if (waiter) {
        pending.delete(reply.id);
        clearTimeout(waiter.timeout);
        if (reply.error) waiter.reject(new Error(reply.error.message));
        else waiter.resolve(reply.result);
      }
    });

    socket.addEventListener("close", () => {
      for (const [id, waiter] of pending) {
        pending.delete(id);
        clearTimeout(waiter.timeout);
        waiter.reject(new Error("Chrome DevTools socket closed"));
      }
    });

    const send = (method, params = {}) => new Promise((resolve, reject) => {
      const id = ++sequence;
      const timeout = setTimeout(() => {
        pending.delete(id);
        reject(new Error(`No reply to ${method}`));
      }, 6000);
      pending.set(id, { resolve, reject, timeout });
      try {
        socket.send(JSON.stringify({ id, method, params }));
      } catch (error) {
        pending.delete(id);
        clearTimeout(timeout);
        reject(error);
      }
    });
    const evaluate = async (expression, awaitPromise = false) => {
      const result = await send("Runtime.evaluate", { expression, awaitPromise, returnByValue: true });
      assert.ok(!result.exceptionDetails, JSON.stringify(result.exceptionDetails));
      return result.result.value;
    };
    const text = (id, value, timeoutMs) => until(
      () => evaluate(`${field(id)}?.textContent === ${JSON.stringify(value)}`),
      `${id} to show ${value}`,
      timeoutMs,
    );
    const click = (id) => evaluate(`${field(id)}.click()`);
    const cameraPressed = (id, pressed) => evaluate(
      `${field(id)}.textContent === "Camera" && ${field(id)}.getAttribute("aria-pressed") === "${pressed}"`,
    );
    const changeMode = (mode) => evaluate(`{
      const mode = ${field("lookup-mode")};
      mode.value = ${JSON.stringify(mode)};
      mode.dispatchEvent(new Event("change"));
    }`);
    const lookupTask = async (id) => {
      await evaluate(`${field("task-id")}.value = ${JSON.stringify(id)}`);
      await click("find");
      await text("result-id", id);
    };
    const screenshot = async (name) => {
      const image = await send("Page.captureScreenshot", { format: "png" });
      await writeFile(join(evidence, name), Buffer.from(image.data, "base64"));
    };
    const checkNarrowLayout = async () => {
      await send("Emulation.setDeviceMetricsOverride", {
        width: 390, height: 840, deviceScaleFactor: 1, mobile: true,
      });
      assert.ok(await evaluate("document.documentElement.scrollWidth === window.innerWidth"));
    };

    return {
      socket,
      send,
      evaluate,
      field,
      text,
      click,
      cameraPressed,
      changeMode,
      lookupTask,
      screenshot,
      checkNarrowLayout,
      until,
      close,
    };
  } catch (error) {
    await close();
    throw error;
  }
}
