/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

import {
  BROWSER_READ_TIMEOUT_MS,
  call,
  consoleInstance,
  decimalId,
  element,
  isConsoleChanged,
} from "../api.js";
import { getRuntimeFailure, skillServiceAvailable } from "../runtime.js";

export const SKILL_STORAGE = "onboard-skill-original";
export const HANDBACK_REQUIRED =
  "Cancel the current skill and confirm device release in Run details before continuing.";
export const VOICE_STOP_NOT_SENT =
  "Voice Stop could not be prepared. Use Stop in Skills.";

export function validSkillRecord(record) {
  const originalId = (id) =>
    Array.isArray(id) &&
    id.length > 0 &&
    id.every((byte) => Number.isInteger(byte) && byte >= 0 && byte <= 255);
  const validTurn = (turn) => typeof turn === "string" && /^[0-9a-f]{32}$/.test(turn);
  if (record.cancelTurn !== undefined && !validTurn(record.cancelTurn)) return false;
  if (
    record.previousCancellations !== undefined &&
    !(
      Array.isArray(record.previousCancellations) &&
      record.previousCancellations.every((row) => row && originalId(row.original))
    )
  ) {
    return false;
  }
  if (["prepare", "cancel_prepare"].includes(record.action)) return validTurn(record.turn);
  return ["submit", "withdraw", "cancel"].includes(record.action) && originalId(record.original);
}

export const settledOriginal = (saved) => saved?.settled === true && !saved.pending;

export const restoreReleasedRun = (saved) =>
  settledOriginal(saved) &&
  !saved.worldReset &&
  saved.manual &&
  saved.instance === consoleInstance &&
  (["submit", "withdraw"].includes(saved.action) || saved.cancelDeclined);

export const runEnded = (state) => ["Succeeded", "Interrupted", "TimedOut"].includes(state);

export const executionEnded = (state) =>
  ["Finished", "Failed", "Interrupted", "Cancelled", "TimedOut"].includes(state);

export const withdrawalRequested = (saved) =>
  saved?.action === "cancel" || saved?.action === "withdraw";

export const pendingVoiceCancellation = (saved) =>
  saved?.action === "submit" && Boolean(saved.cancelTurn);

export const isAcceptedCancellation = (cancel) =>
  cancel?.accepted === true &&
  cancel.state === "pending" &&
  decimalId(cancel.number) &&
  cancel.number !== "0";

export const pendingStart = (saved) => (saved?.manualStart?.pending ? saved.manualStart : undefined);

export const closedCancellation = (receipt) =>
  ["confirmed", "unconfirmed"].includes(receipt?.state) &&
  decimalId(receipt.number) &&
  receipt.number !== "0";

export const taskServiceBusy = (result) =>
  (result?.status === 422 && result.value?.disposition === "CapacityUnavailable") ||
  (result?.status === 429 && result.value?.disposition === "NotDispatched");

export const originalCancelExecution = (task, executions) => {
  const owner = task.executions?.[0];
  return owner == null
    ? undefined
    : executions?.find((item) => item.execution_id === owner && item.grant_owner === owner);
};

export function ordinaryHandbackConfirmed(row) {
  return (
    row?.acquisition?.handed_back === true ||
    row?.recovery?.handed_back === true ||
    (row?.release_recorded === true && row.status === "Handback confirmed")
  );
}

export function collectSkillDom() {
  const panel = element("skill-panel");
  const speed = element("walk-speed");
  const speedAxes = [
    ["forward_m_per_s", "forward_mm_per_s", "forward"],
    ["lateral_m_per_s", "lateral_mm_per_s", "lateral"],
    ["yaw_rad_per_s", "yaw_mrad_per_s", "yaw"],
  ].map(([field, targetField, id]) => ({
    field,
    targetField,
    input: element(`walk-speed-${id}`),
    output: speed.querySelector(`output[for="walk-speed-${id}"]`),
  }));

  return {
    panel,
    simulation: panel.dataset.simulation === "true",
    uprightHold:
      panel.dataset.uprightHold !== undefined
        ? panel.dataset.uprightHold === "true"
        : panel.dataset.simulation !== "true",
    select: element("skill-select"),
    warning: element("skill-experimental-note"),
    start: element("skill-start"),
    cancel: element("skill-cancel"),
    commandForm: element("skill-text"),
    command: element("skill-command"),
    sendCommand: element("skill-command-submit"),
    recover: element("skill-recover"),
    retry: element("skill-retry"),
    taskState: element("skill-task-state"),
    taskReason: element("skill-task-reason"),
    status: element("skill-status"),
    diagnostic: element("skill-diagnostic"),
    handback: element("skill-handback"),
    checkHandback: element("skill-check-handback"),
    retryRelease: element("skill-recover-release"),
    stageStatus: element("skill-stage"),
    stageHistory: element("skill-stage-history"),
    previousCancellations: element("skill-previous-cancellations"),
    speed,
    zeroSpeed: element("walk-speed-zero"),
    adoptedSpeed: element("walk-speed-adopted"),
    speedStatus: element("walk-speed-status"),
    speedAxes,
  };
}

export class SkillStore {
  constructor(dom, savedOriginal) {
    this.dom = dom;
    this.original = savedOriginal;
    this.restoringRun = true;
    this.checked = !savedOriginal || settledOriginal(savedOriginal);
    this.task = undefined;
    this.taskReadEpoch = undefined;
    this.submissionReceipt = undefined;
    this.busy = false;
    this.withdrawing = false;
    this.preparing = undefined;
    this.refreshTimer = undefined;
    this.taskRefreshRequest = undefined;
    this.motionHandbackRequest = undefined;
    this.pendingCancelRefresh = undefined;
    this.previousWorld = undefined;
    this.catalog = new Map();
    this.manualActions = new Set();
    this.switchFeedback = new Set();
    this.lease = undefined;
    this.zeroConfirmationRequired = false;
    this.support = undefined;
    this.deviceFeedback = undefined;
    this.completing = false;
    this.switching = undefined;
    this.message = "";
    this.voiceFeedback = undefined;
    this.handbackState = "";
    this.returnedToInitialPose = false;
  }

  setHandbackState(state = "", returnedToInitialPose = false) {
    this.handbackState = state;
    this.returnedToInitialPose = Boolean(returnedToInitialPose);
    const el = this.dom?.handback;
    if (el?.dataset) {
      if (state) el.dataset.state = state;
      else delete el.dataset.state;
      if (this.returnedToInitialPose) el.dataset.returnedToInitialPose = "true";
      else delete el.dataset.returnedToInitialPose;
    }
  }

  skillName(id) {
    return this.catalog.get(id)?.name ?? id;
  }

  controlMode(id) {
    return this.catalog.get(id)?.control_mode;
  }

  supports(id, operation) {
    return this.catalog.get(id)?.operations.includes(operation) === true;
  }

  hasRetainedSwitch() {
    return Boolean(
      !this.lease &&
        !this.switching &&
        this.original?.successor?.next?.original &&
        this.original.instance === consoleInstance,
    );
  }

  isTaskStateUnconfirmed() {
    return (
      this.task?.state === "Active" &&
      (this.taskReadEpoch !== getRuntimeFailure() || !skillServiceAvailable())
    );
  }

  isStopPending() {
    return Boolean(withdrawalRequested(this.original) && this.original.pending);
  }

  isManualCancellationPending() {
    return Boolean(
      this.original?.manual && this.original.action === "cancel" && this.original.pending,
    );
  }

  previousWorldRun() {
    return this.previousWorld?.original === this.original?.original
      ? this.previousWorld
      : undefined;
  }

  canStartAfterCancellation() {
    const previous = this.previousWorldRun();
    return previous?.canStart === true && previous.runtimeFailure === getRuntimeFailure();
  }

  isAcceptedCancellationPending() {
    return Boolean(
      this.isManualCancellationPending() &&
        this.isLinkedRun(this.task) &&
        isAcceptedCancellation(this.task.cancel),
    );
  }

  isLinkedRun(task) {
    return Boolean(
      !isConsoleChanged() &&
        this.submissionReceipt &&
        task &&
        this.submissionReceipt.id === this.original?.original &&
        this.submissionReceipt.taskId === task.task_id,
    );
  }

  linkSubmission(task) {
    if (!this.isLinkedRun(task)) {
      this.submissionReceipt = { id: this.original.original, taskId: task.task_id };
    }
  }

  // One locomotion execution holds a single grant in a single device generation.
  matchesDeviceOwner(execution) {
    const owner = this.submissionReceipt.owner;
    const transfer = execution?.transfer;
    if (
      transfer &&
      (!decimalId(transfer.grant) ||
        !decimalId(transfer.device_generation) ||
        !decimalId(transfer.successor_grant) ||
        !decimalId(transfer.successor_generation) ||
        (execution.grant != null && execution.grant !== transfer.grant) ||
        (execution.device_generation != null &&
          execution.device_generation !== transfer.device_generation))
    ) {
      return false;
    }
    const grant = transfer?.grant ?? execution?.grant;
    const generation = transfer?.device_generation ?? execution?.device_generation;
    if (owner) {
      return (
        execution?.execution_id === owner.execution &&
        grant === owner.grant &&
        generation === owner.generation
      );
    }
    if (grant == null && generation == null) return true;
    if (!decimalId(grant) || !decimalId(generation)) return false;
    this.submissionReceipt.owner = { execution: execution.execution_id, grant, generation };
    return true;
  }

  matchesManualHandback(task, readback, owner) {
    const rows = readback.executions;
    if (
      !Array.isArray(task.executions) ||
      !Array.isArray(rows) ||
      rows.length !== task.executions.length ||
      !rows.every(
        (row, index) =>
          row.execution_id === task.executions[index] &&
          (row.grant_owner == null || row.grant_owner === task.executions[0]),
      )
    ) {
      return false;
    }
    if (!this.matchesDeviceOwner(owner)) return false;
    if (!readback.settled) return true;
    if (owner?.transfer) return true;
    if (owner?.grant != null) {
      return (
        ordinaryHandbackConfirmed(owner) ||
        owner.cancel?.state === "confirmed" ||
        owner.cancel_retry?.state === "confirmed"
      );
    }
    // A task can end before acquiring a device. It cannot confirm handback without a grant.
    return rows.every(
      (row) =>
        (row.status === "No device operation recorded" || row.status === "Acquisition denied") &&
        row.grant == null &&
        row.device_generation == null &&
        !row.release_recorded &&
        !row.acquisition &&
        !row.recovery &&
        !row.transfer &&
        !row.cancel &&
        !row.cancel_retry,
    );
  }

  canSwitchTo(targetSkill, hasActiveSpeedScope) {
    const hasConfirmedActiveRun =
      this.task?.state === "Active" &&
      Boolean(this.lease) &&
      this.original?.action === "submit" &&
      !this.isTaskStateUnconfirmed() &&
      this.isLinkedRun(this.task);
    const hasAdoptedSupport =
      Boolean(this.support?.last_adoption) &&
      this.support.mode === this.controlMode(this.original.skill) &&
      (!this.support.walk_control || hasActiveSpeedScope);
    const idleForSwitch = !pendingStart(this.original) && !this.preparing && !this.completing;
    const validTarget =
      this.switchFeedback.has(this.original?.skill) &&
      this.switchFeedback.has(targetSkill) &&
      this.manualActions.has(targetSkill) &&
      targetSkill !== this.original?.skill;
    return hasConfirmedActiveRun && hasAdoptedSupport && idleForSwitch && validTarget;
  }

  motionRequest(path, body, type = "application/octet-stream", predecessor, voiceTurn) {
    return call(`/api/motion/${path}`, {
      method: "POST",
      body,
      headers: {
        "Content-Type": type,
        "X-Motion-Session": this.lease?.token ?? "",
        ...(predecessor ? { "X-Motion-Predecessor": predecessor } : {}),
        ...(voiceTurn ? { "X-Voice-Turn": voiceTurn } : {}),
      },
      signal: AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS),
    });
  }

  post(path, body, contentType, signal, headers = {}) {
    return call(path, {
      method: "POST",
      body,
      headers: { "Content-Type": contentType, ...headers },
      signal,
    });
  }

  postOriginalId(path, id, headers) {
    return this.post(
      path,
      Uint8Array.from(id),
      "application/octet-stream",
      AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS),
      headers,
    );
  }

  lookupOriginal(id) {
    return this.postOriginalId("/api/original/submission", id);
  }
}
