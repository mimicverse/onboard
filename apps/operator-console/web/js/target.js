/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

import { BROWSER_READ_TIMEOUT_MS, call, consoleFetch, element } from "./api.js";
import { services } from "./bus.js";

const DEFAULT_ROBOT_PORT = 8088;

function isAllowedRobotHostname(hostname) {
  if (/^\d+\.\d+\.\d+\.\d+$|^\[/.test(hostname)) return true;
  if (hostname === "localhost") return true;
  if (!hostname.endsWith(".local")) return false;
  const prefix = hostname.slice(0, -".local".length);
  return (
    prefix.length > 0 &&
    hostname.length <= 253 &&
    prefix
      .split(".")
      .every((label) => /^[a-z0-9](?:[a-z0-9-]{0,61}[a-z0-9])?$/i.test(label))
  );
}

export function parseRobotTarget(raw) {
  const input = raw.trim();
  if (!input || /[\s?#@\\]/.test(input)) {
    throw Error("Enter a robot IP, localhost, .local host, IP:port, or http(s):// address.");
  }
  let candidate;
  if (/^https?:\/\//i.test(input)) {
    candidate = input;
  } else {
    const bareIpv6 = !input.startsWith("[") && input.split(":").length > 2;
    const hostPort = bareIpv6 ? `[${input}]` : input;
    const explicitPort = !bareIpv6 && /:\d+$/.test(hostPort);
    if (explicitPort) {
      const scheme = hostPort.endsWith(":443") ? "https" : "http";
      candidate = `${scheme}://${hostPort}`;
    } else {
      candidate = `http://${hostPort}:${DEFAULT_ROBOT_PORT}`;
    }
  }
  const address = new URL(candidate);
  if (
    !["http:", "https:"].includes(address.protocol) ||
    (address.pathname && address.pathname !== "/") ||
    address.search ||
    address.hash ||
    !isAllowedRobotHostname(address.hostname)
  ) {
    throw Error("Enter a robot IP, localhost, .local host, IP:port, or http(s):// address.");
  }
  return address.origin;
}

function formatHost(origin) {
  try {
    return new URL(origin).host;
  } catch {
    return origin;
  }
}

export function initTargetPicker() {
  element("target-address").textContent = location.host;
  const picker = element("target-picker");
  const targetForm = element("target-form");
  const discoveredList = element("target-discovered");
  const scanStatus = element("target-scan-status");
  const rescanButton = element("target-rescan");
  const robotRadio = targetForm.querySelector('[name="target"][value="robot"]');
  const allowRobot = Boolean(robotRadio && !robotRadio.disabled);

  async function switchToOrigin(address) {
    const main = document.querySelector("main");
    const submit = element("target-switch");
    if (main.inert) return;
    const message = element("target-message");
    const previousSubmitDisabled = submit.disabled;
    try {
      if (new URL(address).origin === location.origin) {
        throw Error("This is the current Console.");
      }
      const voiceBlocker = services.voiceSwitchBlocker();
      if (voiceBlocker) {
        throw Error(voiceBlocker);
      }
      if (services.controlInUse()) {
        throw Error("Release control and close the active control session before switching.");
      }
      if (element("recording-start")?.disabled) {
        throw Error("Wait for the Recorder response before switching.");
      }
      main.inert = true;
      targetForm.querySelector("fieldset").disabled = true;
      submit.disabled = true;
      if (rescanButton) rescanButton.disabled = true;
      message.textContent = "Checking the current target…";
      await services.checkMotionBeforeSwitch();
      if (element("control")) {
        const result = await consoleFetch("/api/control/session/settle", {
          method: "POST",
          signal: AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS),
        });
        if (!result.ok) {
          let detail;
          try {
            detail = (await result.json())?.detail;
          } catch {
            detail = undefined;
          }
          throw Error(
            detail ||
              "Control handback is unconfirmed. Check the original operation on this target.",
          );
        }
      }
      // Navigate with an origin only. Each destination supplies its own authority.
      services.stopMainCamera();
      location.assign(address);
    } catch (error) {
      main.inert = false;
      targetForm.querySelector("fieldset").disabled = false;
      submit.disabled = previousSubmitDisabled;
      if (rescanButton) rescanButton.disabled = false;
      message.textContent =
        error instanceof TypeError ? "Check the Console address and connection." : error.message;
    }
  }

  function isTrustedDiscoveredTarget(target) {
    if (!target?.origin) return false;
    if (target.current) return true;
    try {
      return parseRobotTarget(target.origin) === new URL(target.origin).origin;
    } catch {
      return false;
    }
  }

  function renderDiscovered(liveTargets) {
    const merged = [];
    const seen = new Set();
    for (const target of liveTargets) {
      if (!isTrustedDiscoveredTarget(target) || seen.has(target.origin)) continue;
      if (target.kind === "robot" && !allowRobot) continue;
      seen.add(target.origin);
      merged.push(target);
    }
    if (!merged.length) {
      discoveredList.hidden = true;
      discoveredList.replaceChildren();
      scanStatus.textContent = "No nearby targets found. Enter a target manually below.";
      scanStatus.hidden = false;
      return;
    }
    const items = merged.map((target) => {
      const li = document.createElement("li");
      const button = document.createElement("button");
      button.type = "button";
      button.className = "target-choice";
      button.disabled = Boolean(target.current);
      const top = document.createElement("span");
      top.className = "target-choice-main";
      const label = document.createElement("strong");
      label.textContent = target.label;
      const badge = document.createElement("span");
      badge.className = "target-badge";
      badge.dataset.kind = target.current ? "current" : target.kind;
      badge.textContent = target.current
        ? "Current"
        : target.kind === "simulation"
          ? "Local MuJoCo"
          : "Robot";
      top.append(label, badge);
      const host = document.createElement("span");
      host.className = "target-choice-host";
      host.textContent = formatHost(target.origin);
      button.append(top, host);
      if (!target.current) {
        button.addEventListener("click", () => {
          void switchToOrigin(target.origin);
        });
      }
      li.append(button);
      return li;
    });
    discoveredList.replaceChildren(...items);
    discoveredList.hidden = false;
    const otherCount = merged.filter((t) => !t.current).length;
    scanStatus.textContent = otherCount
      ? `Found ${otherCount} other ${otherCount === 1 ? "target" : "targets"}. Select to switch or enter manually below.`
      : "Only this Console is currently visible. Enter another target manually below.";
    scanStatus.hidden = false;
  }

  let scanning = false;
  async function scanTargets() {
    if (scanning || !discoveredList) return;
    scanning = true;
    if (rescanButton) rescanButton.disabled = true;
    scanStatus.textContent = "Scanning nearby targets…";
    scanStatus.hidden = false;
    try {
      const { status, value } = await call("/api/targets", {
        signal: AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS),
      });
      renderDiscovered(status === 200 && Array.isArray(value?.targets) ? value.targets : []);
    } catch {
      renderDiscovered([]);
    } finally {
      scanning = false;
      if (rescanButton && !document.querySelector("main").inert) rescanButton.disabled = false;
    }
  }

  picker?.addEventListener("toggle", () => {
    if (picker.open) void scanTargets();
  });
  rescanButton?.addEventListener("click", () => {
    void scanTargets();
  });

  targetForm.addEventListener("change", (event) => {
    if (event.target.name !== "target") return;
    const selected = targetForm.elements.target.value;
    for (const [kind, input] of [
      ["robot", "target-input"],
      ["simulation", "target-port"],
    ]) {
      const active = selected === kind;
      element(`target-${kind}`).hidden = !active;
      element(input).disabled = !active;
      element(input).required = active;
    }
    element("target-switch").disabled = !selected;
    element("target-message").textContent = "";
  });

  targetForm.addEventListener("submit", async (event) => {
    event.preventDefault();
    if (element("target-switch").disabled) return;
    const selected = targetForm.elements.target.value;
    try {
      const address =
        selected === "robot"
          ? parseRobotTarget(element("target-input").value)
          : `http://127.0.0.1:${element("target-port").valueAsNumber}`;
      await switchToOrigin(address);
    } catch (error) {
      element("target-message").textContent = error.message;
    }
  });

  window.addEventListener("pageshow", (event) => {
    if (event.persisted) location.reload();
  });
}
