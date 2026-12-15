/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

import {
  BROWSER_READ_TIMEOUT_MS,
  STARTUP_READ_RETRY_MS,
  call,
  element,
  formatMeasurement,
  isConsoleChanged,
  taskConfigured,
} from "./api.js";
import { services } from "./bus.js";

export const initialPoseConfirmed = "Returned to the starting posture.";

const connection = element("connection");
const mode = element("lookup-mode");
const taskInput = element("task-id");
const originalInput = element("original-id");

let runtimeIdentity;
let checkingRuntime = false;
let runtimeFailure = 0;
let runtimeRetry;
let handbackSelection;
let currentLookup;
const pendingHandbacks = new Map();
const pendingCancelReceipts = new Map();

export const skillServiceAvailable = () =>
  (element("connection") ?? connection)?.dataset?.state === "available";
export const getRuntimeIdentity = () => runtimeIdentity;
export const getRuntimeFailure = () => runtimeFailure;
export const getCurrentLookup = () => currentLookup;
export const getHandbackSelection = () => handbackSelection;
export const setTaskInputValue = (value) => {
  const input = element("task-id") ?? taskInput;
  if (input) input.value = value;
};

function setConnection(state, text) {
  if (isConsoleChanged()) {
    state = "unavailable";
    text = "Reload required";
  }
  const conn = element("connection") ?? connection;
  if (conn) {
    conn.dataset.state = state;
    conn.textContent = text;
  }
  services.updateSkillActions();
  scheduleRuntimeRetry();
}

services.setConnection = setConnection;

function scheduleRuntimeRetry() {
  clearTimeout(runtimeRetry);
  if (
    taskConfigured &&
    connection.dataset.state === "unavailable" &&
    !isConsoleChanged() &&
    !document.hidden
  ) {
    runtimeRetry = setTimeout(checkRuntime, STARTUP_READ_RETRY_MS);
  }
}

function markStale() {
  currentLookup = undefined;
  if (!element("result").hidden) {
    const status = element("result-status");
    status.dataset.state = "stale";
    status.textContent = "Stale · previous lookup";
    selectHandback();
    showChoices(element("pending-choices"));
  }
}

export function reportRuntimeUnavailable(text = "Unavailable") {
  runtimeFailure += 1;
  if (connection.dataset.state !== "unavailable") markStale();
  setConnection("unavailable", text);
}

export async function checkRuntime() {
  if (checkingRuntime || isConsoleChanged() || document.hidden) return;
  checkingRuntime = true;
  const failure = runtimeFailure;
  const { status, value } = await call("/api/preflight", {
    signal: AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS),
  }).catch(() => ({}));
  checkingRuntime = false;
  if (failure !== runtimeFailure) {
    scheduleRuntimeRetry();
    return;
  }
  if (status !== 200) {
    reportRuntimeUnavailable(status === 422 ? "Preflight rejected" : "Unavailable");
    return;
  }
  const identity = JSON.stringify([value.principal, value.clock_epoch, value.generation]);
  if (runtimeIdentity !== undefined && runtimeIdentity !== identity) markStale();
  runtimeIdentity = identity;
  setConnection("available", "Available");
}

function formatScalar(value, type) {
  if (value == null) return null;
  if (typeof value === "object") {
    return [
      `Forward ${formatMeasurement(value.forward_mm_per_s, " mm/s")}`,
      `Lateral ${formatMeasurement(value.lateral_mm_per_s, " mm/s")}`,
      `Yaw ${formatMeasurement(value.yaw_mrad_per_s, " mrad/s")}`,
      type?.reference_frame,
    ]
      .filter(Boolean)
      .join(" · ");
  }
  return [value, type?.unit].filter((part) => part != null && part !== "").join(" ");
}

export function showChoices(panel, task) {
  const choices = task?.choices ?? [];
  const cards = choices.map((choice) => {
    const { contract, observation } = choice;
    const card = document.createElement("article");
    card.className = "choice";
    const prompt = document.createElement("h4");
    prompt.textContent = contract?.prompt || `Choice ${choice.id}`;
    card.append(prompt);
    if (contract?.options.length) {
      const optionGroup = document.createElement("div");
      optionGroup.className = "choice-options";
      const caption = document.createElement("p");
      caption.textContent = "Allowed options";
      const options = document.createElement("ul");
      options.setAttribute("aria-label", caption.textContent);
      for (const value of contract.options) {
        const option = document.createElement("li");
        option.textContent = formatScalar(value) ?? "—";
        options.append(option);
      }
      optionGroup.append(caption, options);
      card.append(optionGroup);
    }
    const facts = [
      ["Choice ID", choice.id],
      ["Execution ID", choice.execution_id],
      ["Execution revision", choice.revision],
      ["Responder", choice.responder],
      ["Authority", contract?.authority ?? contract?.authority_code],
      ["Deadline (provider ms)", choice.deadline_ms],
    ];
    if (observation) {
      const reading = formatScalar(observation.value, observation.value_type);
      facts.push(
        ["Observation", reading],
        ["Evidence ID", observation.reference?.id],
        ["Sample time (provider ms)", observation.reference?.sampled_at_ms],
      );
    }
    const details = document.createElement("dl");
    for (const [label, value] of facts) {
      if (value == null) continue;
      const field = document.createElement("div");
      const term = document.createElement("dt");
      const description = document.createElement("dd");
      term.textContent = label;
      description.textContent = value;
      field.append(term, description);
      details.append(field);
    }
    card.append(details);
    return card;
  });
  panel.querySelector("div").replaceChildren(...cards);
  panel.querySelector("h2, h3").textContent = choices.length
    ? `Run ${task.task_id} · Pending choices`
    : "Pending choices";
  panel.hidden = choices.length === 0;
}

export function showTask(value, kind) {
  element("goal").textContent = value.goal;
  element("result-id").textContent = value.task_id;
  element("revision").textContent = value.revision;
  element("task-state").textContent = value.state ?? `Code ${value.state_code}`;
  element("executions").textContent = value.executions?.join(", ") || "—";
  element("execution-field").hidden = !value.executions;
  element("reason").textContent = value.reason ?? "";
  element("task-diagnostic").hidden = !value.reason;
  showChoices(element("pending-choices"), value);
  selectHandback(value);
  element("lookup-result").hidden = false;
  element("result").hidden = false;
  const status = element("result-status");
  status.hidden = false;
  status.dataset.state = "record";
  status.textContent = kind === "amendment" ? "Amendment receipt" : "Run record";
}

function selectHandback(task) {
  if (
    task &&
    handbackSelection?.task_id === task.task_id &&
    handbackSelection.revision === task.revision &&
    handbackSelection.state === task.state
  ) {
    return;
  }
  handbackSelection = task;
  element("check-handback").disabled = !task;
  element("handback-status").hidden = true;
  element("handback-receipts").hidden = true;
  element("handback-receipts").replaceChildren();
}

export function recoveryText(receipt) {
  const state =
    receipt.handed_back === true
      ? "confirmed"
      : receipt.handed_back === false
        ? "unconfirmed"
        : "pending";
  return [`Recovery release ${receipt.number} · ${state}`, receipt.evidence]
    .filter(Boolean)
    .join(" · ");
}

export function transferText(transfer) {
  return `Grant ${transfer.grant} (generation ${transfer.device_generation}) transferred to grant ${transfer.successor_grant} (generation ${transfer.successor_generation}).`;
}

export function returnedToInitialPose(receipt) {
  return receipt?.state === "confirmed" && receipt.returned_to_initial_pose === true;
}

export function cancellationText(receipt, label = "Explicit cancellation") {
  return [
    `${label} ${receipt.number} · ${receipt.state}`,
    returnedToInitialPose(receipt) && initialPoseConfirmed,
    receipt.evidence,
  ]
    .filter(Boolean)
    .join(" · ");
}

async function earlierCancellationReceipts(task, execution) {
  const first = execution?.cancel?.number;
  const latest = execution?.cancel_retry?.number;
  const receipts = [];
  if (!/^\d+$/.test(first) || !/^\d+$/.test(latest)) return { receipts };
  const path = `/api/task-handbacks/${encodeURIComponent(task)}/cancel-release/${encodeURIComponent(execution.execution_id)}`;
  const deadline = performance.now() + BROWSER_READ_TIMEOUT_MS;
  const end = BigInt(latest);
  for (let number = BigInt(first) + 1n; number < end; number++) {
    const remaining = Math.ceil(deadline - performance.now());
    if (remaining <= 0) return { receipts, incomplete: true };
    const url = `${path}/${number}`;
    if (!pendingCancelReceipts.has(url)) {
      const request = call(url, { signal: AbortSignal.timeout(remaining) })
        .catch(() => undefined)
        .finally(() => pendingCancelReceipts.delete(url));
      pendingCancelReceipts.set(url, request);
    }
    const result = await pendingCancelReceipts.get(url);
    if (result?.status !== 200 || result.value?.number !== number.toString()) {
      return { receipts, incomplete: true };
    }
    receipts.push(result.value);
  }
  return { receipts };
}

export function cancellationRetryRow(receipt) {
  const row = document.createElement("div");
  row.textContent = cancellationText(receipt, "Cancellation retry");
  return row;
}

export function showEarlierCancellationReceipts(task, execution, latest) {
  void earlierCancellationReceipts(task, execution).then(({ receipts, incomplete }) => {
    if (!latest.isConnected) return;
    latest.before(...receipts.map(cancellationRetryRow));
    if (incomplete) {
      const notice = document.createElement("div");
      notice.textContent = "Some earlier cancellation receipts could not be read.";
      latest.after(notice);
    }
  });
}

export function recoveryStatusText(execution) {
  switch (execution.handback_recovery_status) {
    case "waiting_for_settlement":
      return "Waiting for the original execution to settle.";
    case "waiting_for_control":
      return "Waiting for Robot Control to confirm the original acquisition outcome.";
    case "ready":
      return execution.recover_execution
        ? "Device release can be retried."
        : "Check the original device release.";
    case "unavailable":
      return "Device release recovery is unavailable for this execution.";
    default:
      return execution.release_recorded &&
        execution.status === "Handback unconfirmed" &&
        !execution.acquisition?.handed_back &&
        !execution.recovery
        ? "Device release recovery status is unavailable."
        : "";
  }
}

export function readHandback(id, fresh = false, deadline = 0) {
  if (deadline && performance.now() >= deadline) {
    return Promise.reject(new Error("The device release check timed out."));
  }
  const key = id;
  const pending = pendingHandbacks.get(key);
  if (fresh && pending) {
    return pending.catch(() => undefined).then(() => readHandback(id, true, deadline));
  }
  if (!pendingHandbacks.has(key)) {
    const timeoutMs = deadline
      ? Math.max(1, Math.min(BROWSER_READ_TIMEOUT_MS, Math.ceil(deadline - performance.now())))
      : BROWSER_READ_TIMEOUT_MS;
    const request = call(`/api/task-handbacks/${encodeURIComponent(id)}`, {
      signal: AbortSignal.timeout(timeoutMs),
    }).finally(() => pendingHandbacks.delete(key));
    pendingHandbacks.set(key, request);
  }
  return pendingHandbacks.get(key);
}

function updateFields() {
  const byTask = mode.value === "task";
  element("task-field").hidden = !byTask;
  element("original-field").hidden = byTask;
  taskInput.disabled = !byTask;
  originalInput.disabled = byTask;
  originalInput.required = !byTask;
  if (!byTask) element("original-lookup").open = true;
}

function showError(value) {
  const notice = element("lookup-error");
  const summary = value.disposition ? `${value.disposition} (${value.code}). ` : "";
  notice.textContent = summary + value.detail;
  notice.hidden = false;
  markStale();
}

async function lookup() {
  element("lookup-error").hidden = true;
  const request = Symbol();
  currentLookup = request;
  const kind = mode.value;
  try {
    const reply =
      kind === "task"
        ? await call(`/api/tasks/${encodeURIComponent(taskInput.value)}`, {
            signal: AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS),
          })
        : await call(`/api/original/${kind}`, {
            method: "POST",
            headers: { "Content-Type": "application/octet-stream" },
            body: originalInput.files[0],
            signal: AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS),
          });
    if (currentLookup !== request) return;
    if (reply.status === 200) {
      showTask(reply.value, kind);
      void checkRuntime();
    } else {
      if (reply.status === 503) reportRuntimeUnavailable();
      showError(reply.value);
    }
  } catch {
    if (currentLookup !== request) return;
    reportRuntimeUnavailable();
    showError({ detail: "Could not reach the console service." });
  }
}

export function initRuntimeSupport() {
  element("original-lookup").addEventListener("toggle", (event) => {
    if (!event.currentTarget.open && mode.value !== "task") {
      mode.value = "task";
      updateFields();
    }
  });

  element("check-handback").addEventListener("click", async () => {
    const selected = handbackSelection;
    if (!selected) return;
    const button = element("check-handback");
    const notice = element("handback-status");
    const list = element("handback-receipts");
    button.disabled = true;
    list.hidden = true;
    notice.hidden = false;
    notice.textContent = "Checking device handback…";
    try {
      const { status, value } = await readHandback(selected.task_id);
      if (handbackSelection !== selected) return;
      if (status !== 200) {
        notice.textContent = value.detail ?? "Device handback is unavailable.";
        return;
      }
      if (value.task_id !== selected.task_id || value.revision !== selected.revision) {
        notice.textContent = "The run changed. Look up the task again.";
        return;
      }
      if (!value.executions.length) {
        notice.textContent = "No execution recorded for this run.";
        return;
      }
      list.replaceChildren(
        ...value.executions.map((execution) => {
          const row = document.createElement("li");
          const original =
            execution.operation == null ? "" : ` · Control operation ${execution.operation}`;
          const stateText = execution.release_recorded
            ? `Original Release · ${execution.status}`
            : execution.status;
          row.textContent = [
            `Execution ${execution.execution_id}${original} · ${stateText}`,
            execution.preparation_denied && `Enable denied · ${execution.preparation_denied}`,
            execution.transfer && transferText(execution.transfer),
            execution.evidence,
            !value.settled && recoveryStatusText(execution),
          ]
            .filter(Boolean)
            .join(" · ");
          if (execution.acquisition) {
            const acquire = document.createElement("div");
            const reported = execution.acquisition.handed_back ? "true" : "false";
            acquire.textContent = `Acquire readback · reported handback ${reported} · ${execution.acquisition.evidence}`;
            row.append(acquire);
          }
          if (execution.recovery) {
            const receipt = document.createElement("div");
            receipt.textContent = recoveryText(execution.recovery);
            row.append(receipt);
          }
          if (execution.cancel) {
            const receipt = document.createElement("div");
            receipt.textContent = cancellationText(execution.cancel);
            row.append(receipt);
          }
          if (execution.cancel_retry) {
            const latest = cancellationRetryRow(execution.cancel_retry);
            row.append(latest);
            showEarlierCancellationReceipts(selected.task_id, execution, latest);
          }
          return row;
        }),
      );
      list.hidden = false;
      notice.hidden = true;
    } catch {
      if (handbackSelection === selected) {
        notice.textContent = "Device handback is unavailable.";
      }
    } finally {
      if (handbackSelection === selected) button.disabled = false;
    }
  });

  const lookupChanged = () => {
    element("lookup-error").hidden = true;
    markStale();
  };
  mode.addEventListener("change", () => {
    updateFields();
    lookupChanged();
  });
  taskInput.addEventListener("input", lookupChanged);
  originalInput.addEventListener("change", lookupChanged);
  element("lookup").addEventListener("submit", async (event) => {
    event.preventDefault();
    const find = element("find");
    if (find.disabled) return;
    find.disabled = true;
    try {
      await lookup();
    } finally {
      find.disabled = false;
    }
  });

  updateFields();
  if (taskConfigured) {
    void checkRuntime();
    document.addEventListener("visibilitychange", checkRuntime);
  } else if (connection) {
    connection.dataset.state = "idle";
    connection.textContent = "Not configured";
  }
}
