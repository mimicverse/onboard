/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

import { BROWSER_READ_TIMEOUT_MS, consoleFetch, element } from "./api.js";
import { services } from "./bus.js";

function robotTarget(input) {
  const host = !input.startsWith("[") && input.split(":").length > 2 ? `[${input}]` : input;
  const address = new URL(`https://${host}`);
  if (!/^\d+\.\d+\.\d+\.\d+$|^\[/.test(address.hostname) || /[\\/\s?#@]/.test(input)) {
    throw Error("Enter the robot’s IP address.");
  }
  return address.origin;
}

export function initTargetPicker() {
  element("target-address").textContent = location.host;
  const targetForm = element("target-form");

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
    const main = document.querySelector("main");
    const submit = element("target-switch");
    if (main.inert || submit.disabled) return;
    const message = element("target-message");
    try {
      const selected = targetForm.elements.target.value;
      const address =
        selected === "robot"
          ? robotTarget(element("target-input").value.trim())
          : `http://127.0.0.1:${element("target-port").valueAsNumber}`;
      if (new URL(address).origin === location.origin) {
        throw Error("This is the current Console.");
      }
      const voiceBlocker = services.voiceSwitchBlocker();
      if (voiceBlocker) throw Error(voiceBlocker);
      if (services.controlInUse()) {
        throw Error(
          element("control-scope")?.value === "joint"
            ? "Use Release control to finish the motor session before switching."
            : "Finish the control request, release the grant and close the session first.",
        );
      }
      if (element("recording-start")?.disabled) {
        throw Error("Wait for the Recorder response before switching.");
      }
      main.inert = true;
      targetForm.querySelector("fieldset").disabled = true;
      submit.disabled = true;
      message.textContent = "Checking the current target…";
      await services.checkMotionBeforeSwitch();
      if (element("control")) {
        const result = await consoleFetch("/api/control/session/settle", {
          method: "POST",
          signal: AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS),
        });
        if (!result.ok) {
          throw Error(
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
      submit.disabled = false;
      message.textContent =
        error instanceof TypeError ? "Check the Console address and connection." : error.message;
    }
  });

  window.addEventListener("pageshow", (event) => {
    if (event.persisted) location.reload();
  });
}
