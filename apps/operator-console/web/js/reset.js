/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

import {
  BROWSER_READ_TIMEOUT_MS,
  call,
  decimalId,
  element,
  isConsoleChanged,
  nextOperation,
  readOriginalRecord,
} from "./api.js";
import { services } from "./bus.js";

function selectedResetTarget() {
  const option = element("skill-select")?.selectedOptions[0];
  return option?.dataset.resetPose
    ? {
        skill: option.value,
        mode: option.dataset.controlMode,
        pose_sha256: option.dataset.resetPose,
      }
    : undefined;
}

export function initResetPanel() {
  const resetPanel = element("simulation-reset-panel");
  if (!resetPanel) return;

  const button = element("simulation-reset");
  const message = element("simulation-reset-status");
  const binding = resetPanel.dataset.binding;
  const key = "onboard-simulation-reset";

  let pending;
  let idleResetBusy = false;
  let unreadableResetRecord = false;
  let supported = false;
  let skillOwnsReset = false;
  let canResetOwner = false;

  try {
    if (binding) {
      pending = readOriginalRecord(
        key,
        (ticket) =>
          typeof ticket.binding === "string" &&
          decimalId(ticket.number) &&
          typeof ticket.until?.boot === "string" &&
          decimalId(ticket.until.ns),
      );
    }
  } catch {
    unreadableResetRecord = true;
    message.textContent =
      "Cannot read the original reset request. Restore access to this tab’s record and reload to check its receipt.";
  }

  const library =
    element("skill-panel")?.dataset.motionConfigured !== "false" ? element("skill-select") : null;
  const render = () => {
    resetPanel.hidden =
      (!binding && !pending) || (!library && !pending && !supported && !message.textContent);
    const available =
      binding && (skillOwnsReset ? canResetOwner && (supported || !selectedResetTarget()) : supported);
    button.disabled =
      unreadableResetRecord ||
      idleResetBusy ||
      isConsoleChanged() ||
      (!pending &&
        (services.hasUnreadableSkillRecord() ||
          !available ||
          services.controlInUse() ||
          (library && library.selectedOptions[0]?.dataset.canReset !== "true")));
    button.textContent = pending ? "Check reset" : library ? "Reset" : "Reset to start pose";
    button.title = pending
      ? "Check the original reset request"
      : selectedResetTarget()
        ? "Restore the selected skill’s initial pose"
        : "Restore the simulation’s starting pose";
  };

  services.hasResetPanel = () => Boolean(binding || pending);
  services.isIdleResetBusy = () => idleResetBusy;
  services.resetBlocksStart = () =>
    unreadableResetRecord || idleResetBusy || Boolean(pending && pending.binding === binding);
  services.updateIdleReset = (owned, canReset = false) => {
    skillOwnsReset = owned;
    canResetOwner = canReset;
    render();
    return supported;
  };

  const exchange = async (ticket, write = false) => {
    const headers = { "X-Simulation-Binding": ticket.binding };
    if (write) {
      headers["X-Reset-Boot"] = ticket.until.boot;
      headers["X-Reset-Until"] = ticket.until.ns;
    }
    const { status, value } = await call(`/api/control/simulation-reset/${ticket.number}`, {
      method: write ? "POST" : "GET",
      headers,
      signal: AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS),
      ...(write && ticket.target
        ? { body: JSON.stringify({ skill: ticket.target.skill }) }
        : {}),
    });
    if (status !== 200 || value.binding !== ticket.binding || value.number !== ticket.number) {
      throw Error("Reset response unavailable. Check the original request.");
    }
    return value;
  };

  async function readResult(ticket, reply) {
    const end = performance.now() + BROWSER_READ_TIMEOUT_MS;
    while (reply.outcome === "Pending" && performance.now() < end && !document.hidden) {
      await new Promise((resolve) => setTimeout(resolve, 80));
      if (performance.now() >= end || document.hidden) break;
      reply = await exchange(ticket);
    }
    const result = reply.outcome;
    const previous = ticket.binding !== binding ? "Previous simulation: " : "";
    if (
      (result === "Verified" || result?.Denied || result?.Unconfirmed) &&
      (reply.target?.mode !== ticket.target?.mode ||
        reply.target?.pose_sha256 !== ticket.target?.pose_sha256)
    ) {
      message.textContent = previous + "The reset receipt identifies a different pose.";
      return;
    }
    if (result === "Verified") {
      if (ticket.binding === binding) services.finishWorldReset(ticket);
      message.textContent =
        previous +
        (ticket.target
          ? `Robot Control confirmed the initial pose for ${ticket.label ?? ticket.target.mode}.`
          : "Robot Control confirmed the start pose.");
    } else if (result === "Conflict") {
      message.textContent = previous + "This request number belongs to a different reset.";
    } else if (result?.Denied) {
      message.textContent = previous + "Reset declined: " + result.Denied.reason;
    } else if (result?.Unconfirmed) {
      message.textContent = previous + "Reset unconfirmed: " + result.Unconfirmed.reason;
    } else if (
      result === "NotFound" &&
      (reply.until.boot !== ticket.until.boot || BigInt(reply.now_ns) >= BigInt(ticket.until.ns))
    ) {
      message.textContent = previous + "No reset was recorded before the original deadline.";
    } else {
      message.textContent = "Reset unconfirmed. Check the original request.";
      return;
    }
    sessionStorage.removeItem(key);
    pending = undefined;
  }

  async function runReset(canContinue = () => true, target, run) {
    if (
      unreadableResetRecord ||
      idleResetBusy ||
      isConsoleChanged() ||
      (!pending &&
        (services.hasUnreadableSkillRecord() || (skillOwnsReset && !run) || services.controlInUse()))
    ) {
      return;
    }
    idleResetBusy = true;
    services.updateSkillActions();
    render();
    try {
      if (pending) {
        await readResult(pending, await exchange(pending));
      } else {
        const label = Array.from(element("skill-select")?.options ?? []).find(
          (option) => option.value === target?.skill,
        )?.text;
        const ticket = { binding, number: nextOperation(), target, label, run };
        const probe = await exchange(ticket);
        if (probe.outcome !== "NotFound" || !probe.until) {
          throw Error("The reset request could not be prepared.");
        }
        if (document.hidden || isConsoleChanged() || (skillOwnsReset && !run) || services.controlInUse()) {
          return;
        }
        if (!canContinue()) {
          message.textContent = `The reset request expired. Select ${library ? "Reset" : "Reset to start pose"} to try again.`;
          return;
        }
        ticket.until = probe.until;
        sessionStorage.setItem(key, JSON.stringify(ticket));
        pending = ticket;
        message.textContent = "Resetting to the start pose…";
        await readResult(ticket, await exchange(ticket, true));
      }
    } catch (error) {
      message.textContent = error.message;
    } finally {
      idleResetBusy = false;
      services.updateSkillActions();
      render();
    }
  }

  button.addEventListener("click", () => {
    if (button.disabled) return;
    const target = selectedResetTarget();
    if (skillOwnsReset && !pending) void services.resetOwnedSkill(target);
    else void runReset(undefined, target);
  });

  async function discoverReset() {
    try {
      supported = (await exchange({ binding, number: nextOperation() })).outcome === "NotFound";
    } catch {
      supported = false;
    }
    services.resetIdleSimulation = supported ? runReset : null;
    services.updateSkillActions();
    render();
    if (pending) await runReset();
  }

  render();
  if (binding) void discoverReset();
}
