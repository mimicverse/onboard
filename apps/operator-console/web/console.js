/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

const BROWSER_READ_TIMEOUT_MS = 5000;
const FEEDBACK_REFRESH_MS = 250;
const STARTUP_READ_RETRY_MS = 1000;
const ACTIVE_TASK_REFRESH_MS = 1000;

const measurementFormat = new Intl.NumberFormat("en-US", {
  useGrouping: false, minimumFractionDigits: 3, maximumFractionDigits: 3, signDisplay: "negative",
});
const formatMeasurement = (value, unit = "") =>
  Number.isFinite(value) ? `${measurementFormat.format(value)}${unit}` : "—";

const element = (id) => document.getElementById(id);
const mode = element("lookup-mode");
const taskInput = element("task-id");
const originalInput = element("original-id");
const connection = element("connection");
const skillServiceAvailable = () => connection.dataset.state === "available";
let runtimeIdentity;
let checkingRuntime = false;
let runtimeFailure = 0;
let runtimeRetry;
let walkReady = Promise.resolve();
let updateWalkActions;
let runVoiceSkill;
let voiceMotionContext;
let runVoiceMotion;
let showVoiceExecution;
let voiceBody;
let handbackSelection;
let currentLookup;
const pendingHandbacks = new Map();
const pendingCancelReceipts = new Map();
let checkMotionBeforeSwitch;
let voiceSwitchBlocker;
let controlInUse;
let stopMainCamera;
let sampleRobotCamera;
const consoleInstance = document.querySelector('meta[name="console-instance"]').content;
const mediaOrigin = document.querySelector('meta[name="media-origin"]').content;
let consoleChanged = false;

element("target-address").textContent = location.host;
const targetForm = element("target-form");
targetForm.addEventListener("change", (event) => {
  if (event.target.name !== "target") return;
  const selected = targetForm.elements.target.value;
  for (const [kind, input] of [["robot", "target-input"], ["simulation", "target-port"]]) {
    const active = selected === kind;
    element(`target-${kind}`).hidden = !active;
    element(input).disabled = !active;
    element(input).required = active;
  }
  element("target-switch").disabled = !selected;
  element("target-message").textContent = "";
});

function robotTarget(input) {
  const host = !input.startsWith("[") && input.split(":").length > 2 ? `[${input}]` : input;
  const address = new URL(`https://${host}`);
  if (!/^\d+\.\d+\.\d+\.\d+$|^\[/.test(address.hostname) || /[\\/\s?#@]/.test(input)) {
    throw Error("Enter the robot’s IP address.");
  }
  return address.origin;
}

targetForm.addEventListener("submit", async (event) => {
  event.preventDefault();
  const main = document.querySelector("main");
  const submit = element("target-switch");
  if (main.inert || submit.disabled) return;
  const message = element("target-message");
  try {
    const selected = targetForm.elements.target.value;
    const address = selected === "robot"
      ? robotTarget(element("target-input").value.trim())
      : `http://127.0.0.1:${element("target-port").valueAsNumber}`;
    if (new URL(address).origin === location.origin) throw Error("This is the current Console.");
    const voiceBlocker = voiceSwitchBlocker?.();
    if (voiceBlocker) throw Error(voiceBlocker);
    if (controlInUse?.()) {
      throw Error(element("control-scope")?.value === "joint"
        ? "Use Release control to finish the motor session before switching."
        : "Finish the control request, release the grant and close the session first.");
    }
    if (element("recording-start")?.disabled) throw Error("Wait for the Recorder response before switching.");
    main.inert = true;
    targetForm.querySelector("fieldset").disabled = true;
    submit.disabled = true;
    message.textContent = "Checking the current target…";
    await checkMotionBeforeSwitch?.();
    if (element("control")) {
      const result = await consoleFetch("/api/control/session/settle", {
        method: "POST", signal: AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS),
      });
      if (!result.ok) throw Error("Control handback is unconfirmed. Check the original operation on this target.");
    }
    // Navigate with an origin only. Each destination supplies its own authority.
    stopMainCamera?.();
    location.assign(address);
  } catch (error) {
    main.inert = false;
    targetForm.querySelector("fieldset").disabled = false;
    submit.disabled = false;
    message.textContent = error instanceof TypeError ? "Check the Console address and connection." : error.message;
  }
});
window.addEventListener("pageshow", (event) => {
  if (event.persisted) location.reload();
});

function updateFields() {
  const byTask = mode.value === "task";
  element("task-field").hidden = !byTask;
  element("original-field").hidden = byTask;
  taskInput.disabled = !byTask;
  originalInput.disabled = byTask;
  originalInput.required = !byTask;
  if (!byTask) element("original-lookup").open = true;
}

element("original-lookup").addEventListener("toggle", (event) => {
  if (!event.currentTarget.open && mode.value !== "task") {
    mode.value = "task";
    updateFields();
  }
});

function showConsoleRestart() {
  consoleChanged = true;
  stopMainCamera?.("Reload this tab to view the camera.", "unavailable");
  element("console-reload").hidden = false;
  setConnection("unavailable", "Reload required");
}

async function consoleFetch(path, options = {}) {
  if (consoleChanged) throw Error("The Console restarted. Reload this tab to continue.");
  const headers = new Headers(options.headers);
  headers.set("X-Console-Instance", consoleInstance);
  const response = await fetch(path, { ...options, headers });
  if (response.headers.get("X-Console-Changed") === "true") showConsoleRestart();
  if (consoleChanged) throw Error("The Console restarted. Reload this tab to continue.");
  return response;
}

async function call(path, options = {}) {
  const response = await consoleFetch(path, options);
  const value = JSON.parse(await response.text(), (_, item, context) => {
    if (typeof item === "number" && Number.isInteger(item) && !Number.isSafeInteger(item)) {
      return context.source;
    }
    return item;
  });
  if (consoleChanged) throw Error("The Console restarted. Reload this tab to continue.");
  return { status: response.status, headers: response.headers, value };
}

function setConnection(state, text) {
  if (consoleChanged) {
    state = "unavailable";
    text = "Reload required";
  }
  connection.dataset.state = state;
  connection.textContent = text;
  updateWalkActions?.();
  scheduleRuntimeRetry();
}

function scheduleRuntimeRetry() {
  clearTimeout(runtimeRetry);
  if (updateWalkActions && connection.dataset.state === "unavailable" && !consoleChanged && !document.hidden) {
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

function reportRuntimeUnavailable(text = "Unavailable") {
  runtimeFailure += 1;
  if (connection.dataset.state !== "unavailable") markStale();
  setConnection("unavailable", text);
}

async function checkRuntime() {
  if (checkingRuntime || consoleChanged || document.hidden) return;
  checkingRuntime = true;
  const failure = runtimeFailure;
  const { status, value } = await call("/api/preflight", { signal: AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS) })
    .catch(() => ({}));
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
    ].filter(Boolean).join(" · ");
  }
  return [value, type?.unit].filter((part) => part != null && part !== "").join(" ");
}

function showChoices(panel, task) {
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
      facts.push(["Observation", reading], ["Evidence ID", observation.reference?.id],
        ["Sample time (provider ms)", observation.reference?.sampled_at_ms]);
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
  panel.querySelector("h2, h3").textContent = choices.length ? `Run ${task.task_id} · Pending choices` : "Pending choices";
  panel.hidden = choices.length === 0;
}

function showTask(value, kind) {
  element("goal").textContent = value.goal;
  element("result-id").textContent = value.task_id;
  element("revision").textContent = value.revision;
  element("task-state").textContent = value.state ?? `Code ${value.state_code}`;
  element("executions").textContent = value.executions?.join(", ") || "—";
  element("execution-field").hidden = !value.executions;
  element("reason").textContent = value.reason ?? "";
  element("reason").hidden = !value.reason;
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
  if (task && handbackSelection?.task_id === task.task_id
      && handbackSelection.revision === task.revision && handbackSelection.state === task.state) return;
  handbackSelection = task;
  element("check-handback").disabled = !task;
  element("handback-status").hidden = true;
  element("handback-receipts").hidden = true;
  element("handback-receipts").replaceChildren();
}

function recoveryText(receipt) {
  const state = receipt.handed_back === true ? "confirmed" : receipt.handed_back === false ? "unconfirmed" : "pending";
  return [`Recovery release ${receipt.number} · ${state}`, receipt.evidence].filter(Boolean).join(" · ");
}

function cancellationText(receipt, label = "Explicit cancellation") {
  return [`${label} ${receipt.number} · ${receipt.state}`, receipt.evidence].filter(Boolean).join(" · ");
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
        .catch(() => undefined).finally(() => pendingCancelReceipts.delete(url));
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

function cancellationRetryRow(receipt) {
  const row = document.createElement("div");
  row.textContent = cancellationText(receipt, "Cancellation retry");
  return row;
}

function showEarlierCancellationReceipts(task, execution, latest) {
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

function recoveryStatusText(execution) {
  switch (execution.handback_recovery_status) {
    case "waiting_for_settlement": return "Waiting for the original execution to settle.";
    case "waiting_for_control": return "Waiting for Robot Control to confirm the original acquisition outcome.";
    case "ready": return execution.recover_execution
      ? "Device release can be retried." : "Check the original device release.";
    case "unavailable": return "Device release recovery is unavailable for this execution.";
    default: return execution.release_recorded && execution.status === "Handback unconfirmed"
      && !execution.acquisition?.handed_back && !execution.recovery ? "Device release recovery status is unavailable." : "";
  }
}

function readHandback(id, fresh = false) {
  const key = id;
  const pending = pendingHandbacks.get(key);
  if (fresh && pending) return pending.catch(() => undefined).then(() => readHandback(id, true));
  if (!pendingHandbacks.has(key)) {
    const request = call(`/api/task-handbacks/${encodeURIComponent(id)}`, {
      signal: AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS),
    }).finally(() => pendingHandbacks.delete(key));
    pendingHandbacks.set(key, request);
  }
  return pendingHandbacks.get(key);
}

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
    if (!value.executions.length) {
      notice.textContent = "No execution recorded for this run.";
      return;
    }
    list.replaceChildren(...value.executions.map((execution) => {
      const row = document.createElement("li");
      const original = execution.operation == null ? "" : ` · Control operation ${execution.operation}`;
      const status = execution.release_recorded ? `Original Release · ${execution.status}` : execution.status;
      row.textContent = [
        `Execution ${execution.execution_id}${original} · ${status}`,
        execution.evidence,
        !value.settled && recoveryStatusText(execution),
      ].filter(Boolean).join(" · ");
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
    }));
    list.hidden = false;
    notice.hidden = true;
  } catch {
    if (handbackSelection === selected) notice.textContent = "Device handback is unavailable.";
  } finally {
    if (handbackSelection === selected) button.disabled = false;
  }
});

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
    const reply = kind === "task"
      ? await call(`/api/tasks/${encodeURIComponent(taskInput.value)}`)
      : await call(`/api/original/${kind}`, {
        method: "POST",
        headers: { "Content-Type": "application/octet-stream" },
        body: originalInput.files[0],
      });
    if (currentLookup !== request) return;
    if (reply.status === 200) {
      showTask(reply.value, kind);
      if (updateWalkActions) void checkRuntime();
      else setConnection("available", "Available");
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

if (element("walk-actions")) {
  const action = element("walk-action");
  const start = element("walk-start");
  const command = element("walk-command");
  const sendCommand = element("walk-command-submit");
  const stop = element("walk-stop");
  const recover = element("walk-recover");
  const retry = element("walk-retry");
  const taskState = element("walk-task-state");
  const status = element("walk-status");
  const diagnostic = element("walk-diagnostic");
  const handback = element("walk-handback");
  const checkHandback = element("walk-check-handback");
  const retryRelease = element("walk-recover-release");
  const storage = "onboard-walk-original";
  let original = JSON.parse(sessionStorage.getItem(storage));
  const settledOriginal = (saved) => saved?.settled === true && !saved.pending;
  const restoreReleasedRun = (saved) => settledOriginal(saved) && saved.manual && saved.instance === consoleInstance
    && ["submit", "withdraw"].includes(saved.action);
  let checked = !original || settledOriginal(original);
  let walkTask;
  let submissionReceipt;
  let busy = false;
  let withdrawing = false;
  let preparing;
  let refresh;
  let taskRefreshRequest;
  let motionHandbackRequest;
  let pendingCancelRefresh;
  let previousWorld;
  let manualActions = new Set();
  let lease;
  let support;
  let deviceFeedback;
  let completing = false;
  let message = "";
  let voiceFeedback;
  const handbackRequired = "Cancel the current skill and confirm device release in Run details before continuing.";
  const stageStatus = element("walk-stage");
  const skillName = (id) => [...action.options].find(option => option.value === id)?.text ?? id;
  const runEnded = (state) => ["Succeeded", "Interrupted", "TimedOut"].includes(state);
  const executionEnded = (state) => ["Finished", "Failed", "Interrupted", "Cancelled", "TimedOut"].includes(state);
  const withdrawalRequested = (saved) => saved?.action === "cancel" || saved?.action === "withdraw";
  const stopPending = () => withdrawalRequested(original) && original.pending;
  const manualCancellationPending = () => original?.manual && original.action === "cancel" && original.pending;
  const previousWorldRun = () => previousWorld?.original === original?.original ? previousWorld : undefined;
  const canStartAfterCancellation = () => {
    const previous = previousWorldRun();
    return previous?.canStart === true && previous.runtimeFailure === runtimeFailure;
  };
  const isAcceptedCancellation = (cancel) => cancel?.accepted === true && cancel.state === "pending"
    && decimalId(cancel.number) && cancel.number !== "0";
  const acceptedCancellationPending = () => manualCancellationPending() && linkedRun(walkTask)
    && isAcceptedCancellation(walkTask.cancel);
  const pendingStart = (saved) => saved?.manualStart?.pending ? saved.manualStart : undefined;
  const motionRequest = (path, body, type = "application/octet-stream") => call(`/api/motion/${path}`, {
    method: "POST", body, headers: { "Content-Type": type, "X-Motion-Session": lease?.token ?? "" },
    signal: AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS),
  });

  const speed = element("walk-speed");
  const zeroSpeed = element("walk-speed-zero");
  const adoptedSpeed = element("walk-speed-adopted");
  const speedStatus = element("walk-speed-status");
  const speedAxes = [
    ["forward_m_per_s", "forward_mm_per_s", "forward"], ["lateral_m_per_s", "lateral_mm_per_s", "lateral"],
    ["yaw_rad_per_s", "yaw_mrad_per_s", "yaw"],
  ].map(([field, targetField, id]) => ({
    field, targetField, input: element(`walk-speed-${id}`), output: speed.querySelector(`output[for="walk-speed-${id}"]`),
  }));
  const speedKeys = {
    ArrowUp: ["forward_m_per_s", 0.1], ArrowDown: ["forward_m_per_s", -0.1],
    ArrowLeft: ["yaw_rad_per_s", 0.1], ArrowRight: ["yaw_rad_per_s", -0.1],
  };
  let speedScope;
  let queuedZero;
  let queuedSpeed;
  let preparingSpeed;
  let sendingSpeed = false;
  let focusSpeedFor;

  const decimalId = (value) => typeof value === "string" && /^(0|[1-9]\d{0,19})$/.test(value);
  function activeSpeedScope() {
    const limits = support?.walk_control;
    const adoption = support?.last_adoption;
    const adopted = adoption?.commanded_velocity;
    if (consoleChanged || !lease || !original?.manual || !original.original || original.pending || original.action !== "submit"
        || (original.manualStart?.pending && !original.manualStart.velocity)
        || walkTask?.state !== "Active" || !support?.mode || !decimalId(support.grant)
        || !decimalId(support.device_generation) || !["Walking", "Supporting"].includes(support.phase)
        || !decimalId(adoption?.number) || !decimalId(adoption.transaction?.request)
        || adoption.transaction.generation !== support.device_generation
        || !speedAxes.every(({ field }) => {
          const range = limits?.[field];
          return Array.isArray(range) && range.length === 2 && range.every(Number.isFinite)
            && range[0] <= 0 && range[1] >= 0 && Number.isFinite(adopted?.[field]);
        })) return;
    if (speedScope?.lease === lease && speedScope.original === original.original && speedScope.mode === support.mode
        && speedScope.grant === support.grant && speedScope.generation === support.device_generation) return speedScope;
    return { lease, original: original.original, mode: support.mode, grant: support.grant,
      generation: support.device_generation, target: { ...adopted } };
  }

  const canAdjustSpeed = () => !busy && !withdrawing && !preparing && !completing && !document.hidden
    && (sendingSpeed || !original?.manualStart?.pending);
  const clampSpeed = (field, value) => {
    const [minimum, maximum] = support.walk_control[field];
    return Math.max(Math.ceil(minimum * 1000), Math.min(Math.floor(maximum * 1000), Math.round(value * 1000))) / 1000;
  };
  const displayedSpeed = (scope) => [queuedSpeed, queuedZero, preparingSpeed]
    .find(intent => intent?.scope === scope)?.target ?? scope.target;

  function renderSpeed() {
    const scope = activeSpeedScope();
    if (scope !== speedScope) {
      speedScope = scope;
      queuedZero = queuedSpeed = undefined;
      speedStatus.textContent = "";
    }
    const enabled = Boolean(scope) && canAdjustSpeed();
    speed.hidden = zeroSpeed.hidden = !scope;
    zeroSpeed.disabled = !enabled;
    stop.classList.toggle("stop-primary", !scope && start.disabled && !stop.disabled);
    if (!scope) return;
    const target = displayedSpeed(scope);
    for (const { field, input, output } of speedAxes) {
      const [minimum, maximum] = support.walk_control[field];
      input.min = minimum;
      input.max = maximum;
      input.value = target[field];
      input.disabled = !enabled || minimum === maximum;
      output.value = formatMeasurement(input.valueAsNumber);
    }
    const { forward_m_per_s, lateral_m_per_s, yaw_rad_per_s } = support.last_adoption.commanded_velocity;
    adoptedSpeed.textContent = [
      "Adopted", `Forward ${formatMeasurement(forward_m_per_s, " m/s")}`,
      `Lateral ${formatMeasurement(lateral_m_per_s, " m/s")}`, `Turn ${formatMeasurement(yaw_rad_per_s, " rad/s")}`,
    ].join(" · ");
    if (enabled && focusSpeedFor?.mode === scope.mode && focusSpeedFor.lease === scope.lease) {
      focusSpeedFor = undefined;
      if (document.hasFocus() && [start, document.body].includes(document.activeElement)) speed.focus();
    }
  }

  function adjustSpeed(field, value, relative = false) {
    const scope = activeSpeedScope();
    if (!scope || scope !== speedScope || !canAdjustSpeed() || !document.hasFocus()) return;
    const target = { ...displayedSpeed(scope) };
    if (field) {
      const next = relative ? Number((target[field] + value).toFixed(6)) : value;
      if (!Number.isFinite(next)) return;
      const limited = clampSpeed(field, next);
      if (limited === target[field] && !speedStatus.textContent) return;
      target[field] = limited;
    } else {
      for (const axis of speedAxes) target[axis.field] = 0;
    }
    void enqueueSpeed(scope, target, !field);
  }

  function enqueueSpeed(scope, target, zero) {
    if (zero) {
      queuedZero = { scope, target, zero: true };
      queuedSpeed = undefined;
    } else {
      queuedSpeed = { scope, target };
    }
    speedStatus.textContent = "";
    renderSpeed();
    return sendSpeed();
  }

  async function waitForManualStart() {
    const saved = original;
    const stage = saved.manualStart;
    if (!stage?.execution || stage.state) return true;
    const owned = lease;
    const waiting = () => original === saved && saved.action === "submit" && owned && lease === owned
      && (stage.zero || queuedZero || queuedSpeed) && canAdjustSpeed();
    if (stage.zero && waiting()) speedStatus.textContent = "Waiting for zero speed to be adopted…";
    const until = performance.now() + BROWSER_READ_TIMEOUT_MS;
    while (waiting() && performance.now() < until) {
      const result = await motionRequest("start/original", Uint8Array.from(stage.original)).catch(() => undefined);
      if (!waiting()) return false;
      if (result?.status === 200 && result.value.execution_id === stage.execution && executionEnded(result.value.state)) {
        settleStage(saved, stage.execution, result.value.state);
        return true;
      }
      await new Promise(resolve => setTimeout(resolve, 100));
    }
    if (waiting()) {
      speedStatus.textContent = stage.zero ? "Zero speed is unconfirmed. Check the original request in Run details."
        : "Waiting for the previous speed request. Check the original request in Run details.";
    }
    return false;
  }

  async function sendSpeed() {
    if (sendingSpeed || pendingStart(original) || !(queuedZero || queuedSpeed)) return;
    sendingSpeed = true;
    updateWalkActions();
    try {
      // Coalesce speed changes, keeping an explicit zero ahead of newer speed changes.
      while (queuedZero || queuedSpeed) {
        await taskRefreshRequest?.catch(() => {});
        if (!(queuedZero || queuedSpeed) || pendingStart(original)) break;
        if (!await waitForManualStart() || !(queuedZero || queuedSpeed)) break;
        const intent = queuedZero ?? queuedSpeed;
        const { scope, target, zero } = intent;
        if (zero) queuedZero = undefined;
        else queuedSpeed = undefined;
        const saved = original;
        const current = () => original === saved && scope === activeSpeedScope() && canAdjustSpeed()
          && document.hasFocus();
        if (!current()) continue;
        preparingSpeed = intent;
        const values = Object.fromEntries(speedAxes.map(({ field, targetField }) =>
          [targetField, Math.round(clampSpeed(field, target[field]) * 1000)]));
        const result = await motionRequest("start/prepare", JSON.stringify({ mode: scope.mode, grant: scope.grant,
          device_generation: scope.generation, target: values }), "application/json").catch(() => undefined);
        const retained = preparingSpeed === intent;
        preparingSpeed = undefined;
        if (!retained || !current() || (!zero && queuedZero)) continue;
        if (result?.status !== 200 || !Array.isArray(result.value?.original) || !Array.isArray(result.value?.request)) {
          speedStatus.textContent = result?.value?.detail || "Speed update could not be prepared.";
          if (zero) queuedSpeed = undefined;
          continue;
        }
        const previousTarget = scope.target;
        scope.target = Object.fromEntries(speedAxes.map(({ field, targetField }) => [field, values[targetField] / 1000]));
        const stage = { ...result.value, skill: scope.mode, velocity: true, zero: Boolean(zero), pending: true };
        retain({ ...saved, manualStart: stage });
        if (await sendStage(undefined, true) === "NotDispatched") scope.target = previousTarget;
        if (pendingStart(original)) break;
        const sameZero = zero && original?.manualStart?.original === stage.original;
        if (sameZero && !await waitForManualStart()) break;
      }
    } finally {
      sendingSpeed = false;
      updateWalkActions();
    }
  }

  function discardSpeedInput(discardZero = false) {
    queuedSpeed = undefined;
    if (discardZero) queuedZero = undefined;
    if (discardZero || !preparingSpeed?.zero) preparingSpeed = undefined;
    renderSpeed();
  }

  for (const { field, input } of speedAxes) {
    input.addEventListener("input", () => adjustSpeed(field, input.valueAsNumber));
  }
  zeroSpeed.addEventListener("click", () => {
    speed.focus();
    adjustSpeed();
  });
  speed.addEventListener("keydown", (event) => {
    if (!canAdjustSpeed() || event.altKey || event.ctrlKey || event.metaKey || event.isComposing) return;
    const panelFocused = event.target === speed;
    const key = panelFocused ? speedKeys[event.key] : undefined;
    const stopRequested = event.key.toLowerCase() === "x"
      && (panelFocused || speedAxes.some(({ input }) => input === event.target));
    if (!key && !stopRequested) return;
    event.preventDefault();
    if (key) adjustSpeed(key[0], key[1], true);
    else if (!event.repeat) adjustSpeed();
  });
  speed.addEventListener("focusout", (event) => {
    // Moving within the page abandons speed input while preserving an explicit Stop.
    if (!speed.contains(event.relatedTarget)) discardSpeedInput();
  });
  window.addEventListener("blur", () => {
    focusSpeedFor = undefined;
    discardSpeedInput(true);
  });

  function dropLease() {
    if (lease) clearTimeout(lease.timer);
    lease = undefined;
    support = undefined;
    deviceFeedback = undefined;
    focusSpeedFor = undefined;
    updateWalkActions();
  }

  function startHeartbeats(response) {
    const owned = { token: response.session };
    lease = owned;
    const beat = async () => {
      if (lease !== owned) return;
      try {
        const result = await motionRequest("pulse", "");
        if (result.status !== 200) throw Error();
      } catch {
        if (lease === owned) {
          dropLease();
          display("Connection lost. Check the original request and confirm device release in Run details.");
        }
        return;
      }
      if (lease === owned) owned.timer = setTimeout(beat, response.heartbeat_ms);
    };
    owned.timer = setTimeout(beat, response.heartbeat_ms);
  }

  function leaveMotion() {
    if (preparing) preparing.cancelled = true;
    if (original?.action === "prepare" && original.turn && !original.original) {
      retain({ ...original, action: "cancel_prepare" });
    }
    if (!lease || !original?.original) return;
    // Keepalive is best effort. The Console also withdraws this exact ID on idle.
    void consoleFetch("/api/motion/withdraw", {
      method: "POST", keepalive: true, headers: { "Content-Type": "application/octet-stream" },
      body: Uint8Array.from(original.original),
    }).catch(() => {});
    dropLease();
  }
  window.addEventListener("pagehide", leaveMotion);
  document.addEventListener("visibilitychange", () => {
    if (document.hidden) leaveMotion();
    else if (pendingCancelRefresh) scheduleRefresh();
    else if (manualCancellationPending() && !withdrawing && !busy && !consoleChanged) void run(findOriginal);
  });

  async function readSupport(selected) {
    if (!original?.manual || selected.state !== "Active" || !selected.executions?.length) return;
    const owned = lease;
    const execution = selected.executions[0];
    let action;
    try {
      const result = await readHandback(selected.task_id);
      if (result.status === 200 && result.value.task_id === selected.task_id) {
        action = result.value.executions.find(item => item.execution_id === execution && item.grant_owner === execution);
      }
    } catch {
      // Unavailable feedback is neither support nor a device denial.
    }
    if (walkTask !== selected || owned !== lease) return;
    deviceFeedback = action;
    support = action?.release_recorded ? undefined : action?.locomotion;
    if (action?.status === "Acquisition denied" || action?.release_recorded) {
      stageStatus.textContent = [action.status, action.evidence].filter(Boolean).join(" · ");
    } else if (support) {
      stageStatus.textContent = `${skillName(support.mode)} · ${support.phase}`;
    } else {
      stageStatus.textContent = "Current device support is unconfirmed.";
    }
    stageStatus.hidden = false;
    updateWalkActions();
  }

  const showRunDetail = (detail) => {
    diagnostic.textContent = detail;
    diagnostic.hidden = !detail;
  };
  const display = (text, detail = "") => {
    message = text;
    showRunDetail(detail);
    updateWalkActions();
  };

  function runSummary() {
    if (withdrawing) return "Cancelling skill…";
    if (acceptedCancellationPending()) return "Cancellation in progress.";
    const unconfirmedStop = stopPending() && runEnded(walkTask?.state);
    if (message && !unconfirmedStop) return message;
    if (busy) return "Checking the run…";
    if (walkTask?.state === "Active") {
      if (deviceFeedback?.status === "Acquisition denied") return "Robot Control denied the skill's start. See Run details.";
      if (deviceFeedback?.release_recorded) {
        switch (deviceFeedback.status) {
          case "Handback confirmed": return "Device released. Waiting for the run to finish.";
          case "Handback unconfirmed": return "Device release is unconfirmed. See Run details.";
          default: return "Waiting for device release…";
        }
      }
      if (support) {
        const current = skillName(support.mode);
        if (support.phase === "AwaitingMotion") return `Waiting for ${current} to start.`;
        if (support.phase === "Supporting") {
          const velocity = support.last_adoption?.commanded_velocity;
          return speedAxes.every(({ field }) => velocity?.[field] === 0)
            ? "Zero velocity applied." : "Support control active.";
        }
        return `Running ${current}.`;
      }
      return original?.manual ? "Waiting for device feedback. Cancel the skill if needed." : "Run in progress.";
    }
    if (!walkTask) return "";
    const cancelled = original?.action === "cancel" && !stopPending();
    if (!unconfirmedStop && !cancelled && handback.dataset.state === "denied") {
      return "The skill could not start. See Run details for the device response.";
    }
    const result = {
      Succeeded: "Run complete.",
      Interrupted: cancelled ? "Skill cancelled." : "Run interrupted.",
      TimedOut: "Run timed out.",
    }[walkTask.state];
    if (!result) return "";
    if (unconfirmedStop && original.manual && original.action === "cancel") {
      const next = retryRelease.hidden ? "Check the original request in Run details." : "Retry device release in Run details.";
      return `${result} Cancellation is unconfirmed. ${next}`;
    }
    const release = handback.dataset.state === "confirmed"
      ? (checkHandback.hidden || unconfirmedStop ? "Device released." : "Device released. Check the original request in Run details.")
      : !retryRelease.hidden ? "Device release is unconfirmed. Retry device release in Run details."
        : checkHandback.hidden ? "" : "Check device release in Run details.";
    const request = unconfirmedStop
      ? (handback.dataset.state === "confirmed" && !retryRelease.hidden
        ? "Cancellation is unconfirmed. Retry device release in Run details."
        : "Cancellation is unconfirmed. Check the original request in Run details.") : "";
    return [result, release, request].filter(Boolean).join(" ");
  }

  updateWalkActions = () => {
    const previous = previousWorldRun();
    const pending = previous ? !canStartAfterCancellation() : original?.pending;
    const active = walkTask?.state === "Active";
    const canCancelReleased = original?.manual && ["submit", "withdraw"].includes(original.action)
      && linkedRun(walkTask) && runEnded(walkTask.state);
    action.disabled = busy || sendingSpeed || withdrawing || !checked || Boolean(pending) || active || !action.options.length;
    start.disabled = action.disabled || Boolean(lease) || !skillServiceAvailable();
    command.disabled = sendCommand.disabled = busy || withdrawing || !checked || Boolean(pending) || active
      || Boolean(lease) || !action.options.length || !skillServiceAvailable();
    stop.disabled = (Boolean(previous) && !preparing) || withdrawing || acceptedCancellationPending() || (preparing ? preparing.cancelled
      : !original || (checked && !active && !pending && !canCancelReleased));
    stop.hidden = !active && !pending && !preparing && !withdrawing && stop.disabled;
    checkHandback.disabled = busy || withdrawing;
    retryRelease.disabled = busy || withdrawing || !original?.original;
    taskState.hidden = !walkTask;
    if (!walkTask) handback.hidden = checkHandback.hidden = retryRelease.hidden = true;
    taskState.textContent = walkTask ? [`Task ${walkTask.task_id} · ${walkTask.state}`, walkTask.reason].filter(Boolean).join(" · ") : "";
    const summary = runSummary();
    if (status.textContent !== summary) status.textContent = summary;
    status.hidden = !summary;
    const voiceTicket = voiceFeedback && voiceFeedback.original === original?.original ? voiceFeedback.ticket : original?.turn;
    if (voiceTicket) showVoiceExecution?.(voiceTicket, taskState.textContent, summary);
    recover.disabled = busy || sendingSpeed || withdrawing || !original;
    retry.disabled = Boolean(previous) || busy || sendingSpeed || withdrawing || acceptedCancellationPending()
      || (original?.manual && !lease && !withdrawalRequested(original));
    if (previous) retry.hidden = true;
    renderSpeed();
  };

  const storeOriginal = (value) => {
    const history = original?.previousCancellations;
    sessionStorage.setItem(storage, JSON.stringify(value));
    original = value;
    if (value.previousCancellations !== history) showPreviousCancellations();
    showStageHistory();
  };

  const retain = (value) => {
    const history = original?.previousCancellations ?? [];
    const previous = previousWorldRun();
    if (previous && value.original !== previous.original) {
      const { original, taskId, revision, execution, cancel, cancelRetry } = previous;
      value.previousCancellations = [...history, { original, taskId, revision, execution, cancel, cancelRetry }];
    } else if (history.length) value.previousCancellations = history;
    if (!value.instance && value.original && value.original !== original?.original) value.instance = consoleInstance;
    storeOriginal(value);
  };

  function showPreviousCancellations() {
    const list = element("walk-previous-cancellations");
    list.replaceChildren(...(original?.previousCancellations ?? []).map((saved) => {
      const { taskId, revision, execution, cancel, cancelRetry } = saved;
      const row = document.createElement("li");
      row.textContent = `Previous simulation · Task ${taskId} · Execution ${execution}`;
      for (const [receipt, label] of [[cancel, "Explicit cancellation"], [cancelRetry, "Cancellation retry"]]) {
        if (!receipt) continue;
        const outcome = document.createElement("div");
        outcome.textContent = cancellationText(receipt, label);
        const check = document.createElement("button");
        check.type = "button";
        check.className = "secondary";
        check.textContent = `Check cancellation ${receipt.number}`;
        check.addEventListener("click", async () => {
          check.disabled = true;
          try {
            const original = await lookupOriginal(saved.original);
            if (original.status !== 200 || original.value.task_id !== taskId || original.value.revision !== revision
                || !original.value.executions?.includes(execution)) throw Error();
            const path = [taskId, "cancel-release", execution, receipt.number].map(encodeURIComponent).join("/");
            const result = await call(`/api/task-handbacks/${path}`, {
              signal: AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS),
            });
            if (result.status !== 200 || result.value?.number !== receipt.number) throw Error();
            outcome.textContent = cancellationText(result.value, label);
          } catch {
            outcome.textContent = `${cancellationText(receipt, label)} · Current readback unavailable.`;
          } finally {
            check.disabled = false;
          }
        });
        row.append(outcome, check);
      }
      return row;
    }));
    list.hidden = !list.childElementCount;
  }

  function settleStage(saved, execution, state) {
    const stage = saved.manualStart;
    retain({ ...saved, manualStart: { ...stage, pending: false, execution, state } });
    if (!stage.zero || !executionEnded(state)) return;
    if (state !== "Finished") queuedSpeed = undefined;
    speedStatus.textContent = state === "Finished" ? ""
      : "The zero-speed update was not adopted. Check the original request.";
  }

  const stageHistory = element("walk-stage-history");
  function showStageHistory() {
    const starts = [];
    if (original?.manualStart) starts.push(original.manualStart);
    stageHistory.replaceChildren(...starts.map(stage => {
      const row = document.createElement("li");
      const button = document.createElement("button");
      button.type = "button";
      button.className = "secondary";
      button.textContent = stage.velocity ? "Check latest speed update" : `Check ${skillName(stage.skill)}`;
      const outcome = document.createElement("span");
      outcome.textContent = stage.disposition === "NotDispatched" ? "Request not sent to Skills"
        : stage.execution == null ? "Awaiting the original receipt"
        : stage.state ? `Execution ${stage.execution} · ${stage.state}` : `Execution ${stage.execution}`;
      button.addEventListener("click", async () => {
        const saved = original;
        button.disabled = true;
        try {
          const result = await motionRequest("start/original", Uint8Array.from(stage.original));
          outcome.textContent = result.status === 200 ? `Execution ${result.value.execution_id} · ${result.value.state}` : result.value.detail;
          if (result.status === 200 && !sendingSpeed && stage.zero && !stage.pending
              && original === saved && saved?.manualStart === stage && result.value.execution_id === stage.execution
              && stage.state !== result.value.state && executionEnded(result.value.state)) {
            settleStage(saved, stage.execution, result.value.state);
          }
        } catch {
          outcome.textContent = "The original skill start is unavailable.";
        } finally {
          button.disabled = false;
        }
      });
      row.append(button, " ", outcome);
      return row;
    }));
  }

  const post = (path, body, contentType, signal, headers = {}) => call(path, {
    method: "POST",
    body,
    headers: { "Content-Type": contentType, ...headers },
    signal,
  });

  const postOriginalId = (path, id, headers) => post(path, Uint8Array.from(id), "application/octet-stream",
    AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS), headers);

  const lookupOriginal = (id) => postOriginalId("/api/original/submission", id);

  const linkedRun = (task) => !consoleChanged && submissionReceipt && task
    && submissionReceipt.id === original?.original && submissionReceipt.taskId === task.task_id;

  const originalCancelExecution = (task, executions) => {
    const owner = task.executions?.[0];
    return owner == null ? undefined
      : executions?.find(item => item.execution_id === owner && item.grant_owner === owner);
  };

  const closedCancellation = (receipt) => ["confirmed", "unconfirmed"].includes(receipt?.state)
    && decimalId(receipt.number) && receipt.number !== "0";

  const showMotionHandback = (task, refreshing = false, fresh = false) => {
    if (!runEnded(task.state) || !linkedRun(task)) {
      handback.hidden = checkHandback.hidden = retryRelease.hidden = true;
      delete handback.dataset.state;
      return;
    }
    const matches = (other) => other?.task_id === task.task_id && other.revision === task.revision && other.state === task.state;
    const saved = original;
    const failure = runtimeFailure;
    if (!fresh && matches(motionHandbackRequest?.task) && motionHandbackRequest.saved === saved) {
      return motionHandbackRequest.request;
    }
    const stillCurrent = () => matches(walkTask) && linkedRun(walkTask)
      && original?.original === saved?.original
      && original?.action === saved?.action
      && motionHandbackRequest?.request === request;
    const explicitCancel = saved?.manual && saved.action === "cancel";
    const cancellationPending = explicitCancel && saved.pending;
    if (previousWorldRun()) {
      previousWorld.canStart = false;
      updateWalkActions();
    }
    handback.hidden = checkHandback.hidden = false;
    retryRelease.hidden = true;
    if (!refreshing && !handback.dataset.state) {
      handback.textContent = cancellationPending ? "Checking cancellation…" : "Checking device release…";
    }
    const request = (async () => {
      let readFailure;
      try {
        const result = await readHandback(task.task_id, fresh);
        if (!stillCurrent()) return;
        if (result.status !== 200) readFailure = result.value?.detail;
        if (result.status !== 200 || result.value?.task_id !== task.task_id) throw Error();
        const { settled, executions } = result.value;
        const needsOriginal = settled && saved?.original && !saved.pending && !settledOriginal(saved);
        const originalExecution = originalCancelExecution(task, executions);
        const observedCancel = originalExecution?.cancel;
        const knownCancel = walkTask.cancel;
        const wrongNumber = knownCancel?.number && observedCancel?.number && knownCancel.number !== observedCancel.number;
        const cancellation = wrongNumber ? undefined : observedCancel;
        const cancelRetry = wrongNumber ? undefined : originalExecution?.cancel_retry;
        const displayedCancellation = cancellation ?? knownCancel;
        if (original === saved && explicitCancel) {
          if (result.value.revision === task.revision && typeof result.value.previous_world?.can_start === "boolean"
              && closedCancellation(cancellation)
              && (!cancelRetry || (closedCancellation(cancelRetry) && BigInt(cancelRetry.number) > BigInt(cancellation.number)))) {
            previousWorld = {
              original: saved.original, taskId: task.task_id, revision: task.revision, execution: originalExecution.execution_id,
              cancel: cancellation, cancelRetry, canStart: result.value.previous_world.can_start, runtimeFailure: failure,
            };
          } else if (previousWorldRun()) {
            previousWorld.canStart = false;
          }
        }
        const historical = previousWorldRun();
        if (explicitCancel && displayedCancellation?.number) {
          walkTask.cancel = displayedCancellation;
          if (isAcceptedCancellation(displayedCancellation)) retry.hidden = true;
          else if (isAcceptedCancellation(knownCancel)
              && ["pending", "unconfirmed"].includes(displayedCancellation.state)) retry.hidden = false;
        }
        const cancellationConfirmed = cancellation?.state === "confirmed" || cancelRetry?.state === "confirmed";
        const latestCancellation = cancelRetry ?? displayedCancellation;
        const awaitingRegistration = !cancelRetry && cancellation?.state === "unconfirmed"
          && originalExecution?.handback_recovery_status === "ready";
        if (cancellationPending && !historical && original === saved && latestCancellation?.number
            && (latestCancellation.state === "pending" || awaitingRegistration)) {
          if (pendingCancelRefresh?.saved !== saved || !matches(pendingCancelRefresh.task)
              || pendingCancelRefresh.number !== latestCancellation.number
              || (pendingCancelRefresh.registrationUntil !== undefined) !== awaitingRegistration) {
            pendingCancelRefresh = { task, saved, number: latestCancellation.number,
              registrationUntil: awaitingRegistration ? performance.now() + BROWSER_READ_TIMEOUT_MS : undefined };
          }
        } else if (pendingCancelRefresh?.saved === saved) {
          pendingCancelRefresh = undefined;
        }
        const needsRecovery = !settled || (cancellationPending && !cancellationConfirmed);
        const confirmed = cancellationConfirmed || (!explicitCancel && executions.some(item =>
          item.status === "Handback confirmed" || item.acquisition?.handed_back || item.recovery?.handed_back));
        const denied = executions.find(item => item.status === "Acquisition denied");
        if (settled && confirmed) {
          handback.textContent = explicitCancel ? "Cancellation confirmed." : "Device release confirmed.";
        } else if (cancellationPending) {
          handback.textContent = acceptedCancellationPending() ? "Cancellation in progress." : "Cancellation is unconfirmed.";
        } else {
          handback.textContent = settled ? denied?.evidence || "No device operation recorded." : "Device release is unconfirmed.";
        }
        const followup = executions.find(item => item.recovery);
        if (followup) handback.append(document.createElement("br"), recoveryText(followup.recovery));
        if (displayedCancellation?.number) {
          handback.append(document.createElement("br"), cancellationText(displayedCancellation));
        }
        if (cancelRetry) {
          const latest = cancellationRetryRow(cancelRetry);
          handback.append(latest);
          showEarlierCancellationReceipts(task.task_id, originalExecution, latest);
        }
        if (settled === true && cancellationConfirmed && original === saved && cancellationPending) {
          // The original execution can confirm explicit cancellation after the Submit lookup expires.
          retain({ ...saved, pending: false, settled: true });
          message = "";
          retry.hidden = true;
        }
        const recoveryExecutions = cancellationPending ? [wrongNumber ? undefined : originalExecution].filter(Boolean) : executions;
        const eligible = recoveryExecutions.find(item => item.handback_recovery_status === "ready"
          && typeof item.recover_execution === "string"
          && (!cancellationPending || typeof item.after_cancel_release === "string"));
        if (needsRecovery && !eligible) {
          const readiness = recoveryExecutions.map(recoveryStatusText).find(Boolean);
          if (readiness) handback.append(document.createElement("br"), readiness);
        }
        retryRelease.hidden = Boolean(historical) || !needsRecovery || !eligible || !saved?.original;
        retryRelease.onclick = retryRelease.hidden ? null : () => {
          if (!busy && !withdrawing && !consoleChanged && original === saved && matches(walkTask)) {
            void run(() => recoverRelease(task, saved, eligible));
          }
        };
        if (settled && (!cancellationPending || cancellationConfirmed)) {
          handback.dataset.state = confirmed ? "confirmed" : denied ? "denied" : "settled";
          if (message === handbackRequired) message = "";
        } else {
          delete handback.dataset.state;
        }
        checkHandback.hidden = !needsRecovery;
        updateWalkActions();
        if (needsOriginal && original === saved) {
          const verified = await lookupOriginal(saved.original).catch(() => undefined);
          if (!stillCurrent()) return;
          // The original linked this run before expiry. Its state may have advanced through Task refresh.
          const recordedBeforeExpiry = verified?.status === 422 && verified.value.disposition === "Expired"
            && linkedRun(task);
          if (original === saved && ((verified?.status === 200 && matches(verified.value)) || recordedBeforeExpiry)) {
            retain({ ...saved, settled: true });
          }
        }
        checkHandback.hidden = !needsRecovery && (!needsOriginal || settledOriginal(original));
        return result;
      } catch {
        if (stillCurrent()) {
          if (previousWorldRun()) previousWorld.canStart = false;
          delete handback.dataset.state;
          handback.textContent = "Device release could not be checked.";
          if (typeof readFailure === "string" && readFailure) handback.append(document.createElement("br"), readFailure);
          if (walkTask.cancel?.number) {
            handback.append(document.createElement("br"), cancellationText(walkTask.cancel));
          }
          retryRelease.hidden = true;
        }
      } finally {
        if (stillCurrent()) {
          updateWalkActions();
          scheduleRefresh();
        }
      }
    })().finally(() => {
      if (motionHandbackRequest?.request === request) motionHandbackRequest = undefined;
    });
    motionHandbackRequest = { task, saved, request };
    return request;
  };
  async function recoverRelease(task, saved, { recover_execution, after_cancel_release }) {
    const current = () => !consoleChanged && original?.original === saved.original
      && walkTask?.task_id === task.task_id && walkTask.revision === task.revision;
    await motionHandbackRequest?.request;
    if (!current() || retryRelease.hidden) return;
    // The provider allocates and retains the follow-up Release under this execution.
    const headers = after_cancel_release ? { "X-After-Cancel-Release": after_cancel_release } : undefined;
    const result = await postOriginalId(`/api/motion/recover-handback/${recover_execution}`, saved.original, headers)
      .catch(() => undefined);
    if (!current()) return;
    const readback = await showMotionHandback(walkTask);
    const recovered = saved.manual && saved.action === "cancel"
      ? settledOriginal(original) : readback?.value?.settled === true;
    if (current() && result?.status !== 200 && !recovered) {
      showRunDetail(result?.value.detail ?? "Recovery reply unavailable. Check device release.");
    }
  }

  checkHandback.addEventListener("click", () => {
    if (walkTask) void showMotionHandback(walkTask);
  });

  const requireTaskHandback = async (starting = false) => {
    const task = walkTask;
    if (!task) return;
    if (!linkedRun(task)) throw Error("Check the original request on this target before continuing.");
    const result = await (runEnded(task.state) ? showMotionHandback(task, false, starting) : readHandback(task.task_id, starting));
    if (previousWorldRun()) {
      if (!linkedRun(task) || result?.value?.previous_world?.can_start !== true || !canStartAfterCancellation()) {
        throw Error("The new simulation cannot start a skill yet.");
      }
      return;
    }
    if (!linkedRun(task) || result?.status !== 200 || result.value.task_id !== task.task_id || !result.value.settled) {
      throw Error(handbackRequired);
    }
  };

  checkMotionBeforeSwitch = async () => {
    if (busy || sendingSpeed || withdrawing || preparing || !checked || original?.pending
        || (pendingStart(original) && !settledOriginal(original))) {
      throw Error("Check the original request in Run details or cancel the skill before switching.");
    }
    await requireTaskHandback();
  };

  const scheduleRefresh = () => {
    clearTimeout(refresh);
    const selected = walkTask;
    const readPendingCancel = () => pendingCancelRefresh && pendingCancelRefresh.saved === original
      && runEnded(selected?.state) && linkedRun(selected) && !document.hidden
      && pendingCancelRefresh.task.task_id === selected.task_id
      && pendingCancelRefresh.task.revision === selected.revision
      && pendingCancelRefresh.task.state === selected.state
      && pendingCancelRefresh.task.executions[0] === selected.executions?.[0]
      && (pendingCancelRefresh.registrationUntil === undefined
        || performance.now() < pendingCancelRefresh.registrationUntil);
    const waitingForNewWorld = () => !document.hidden && linkedRun(selected)
      && runEnded(selected.state) && previousWorldRun() && !canStartAfterCancellation();
    if (selected?.state !== "Active" && !readPendingCancel() && !waitingForNewWorld()) return;
    refresh = setTimeout(async () => {
      if (walkTask !== selected) return;
      if (selected.state !== "Active") {
        if (!readPendingCancel() && !waitingForNewWorld()) return;
        if (!busy && !withdrawing && checked) await showMotionHandback(selected, true);
        else scheduleRefresh();
        return;
      }
      if (!busy && !sendingSpeed && !withdrawing && checked && linkedRun(selected) && !taskRefreshRequest) {
        taskRefreshRequest = call(`/api/tasks/${encodeURIComponent(selected.task_id)}`, {
          signal: AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS),
        });
        try {
          const { status, value } = await taskRefreshRequest;
          if (status === 200 && value.task_id === selected.task_id
              && !busy && !withdrawing && checked && walkTask === selected && linkedRun(selected)) {
            setWalkTask(value, "task");
            return;
          }
        } catch {
          // The original request stays available for recovery.
        } finally {
          taskRefreshRequest = undefined;
        }
      }
      if (walkTask === selected) {
        if (!busy && !sendingSpeed && original?.manual) {
          support = undefined;
          deviceFeedback = undefined;
          stageStatus.textContent = "Device support is unconfirmed.";
          updateWalkActions();
        }
        scheduleRefresh();
      }
    }, ACTIVE_TASK_REFRESH_MS);
  };

  const setWalkTask = (value, kind, select = false) => {
    const previous = walkTask;
    if (!value.cancel && previous?.cancel && linkedRun(previous)
        && previous.task_id === value.task_id && previous.revision === value.revision
        && previous.executions?.[0] === value.executions?.[0]) {
      value = { ...value, cancel: previous.cancel };
    }
    if (kind === "submission") submissionReceipt = { id: original.original, taskId: value.task_id };
    walkTask = value;
    if (previous?.task_id === value.task_id && previous.state === "Active" && runEnded(value.state) && !stopPending()) {
      message = "";
    }
    if (original?.manual && value.state === "Active") {
      void readSupport(value);
    } else {
      deviceFeedback = undefined;
      stageStatus.hidden = true;
      if (lease) dropLease();
    }
    showChoices(element("motion-choices"), value);
    if (previous?.task_id !== value.task_id || previous.state !== value.state || previous.revision !== value.revision
        || (runEnded(value.state) && !original?.pending && !settledOriginal(original))) {
      void showMotionHandback(value);
    }
    checked = true;
    if (!currentLookup && (select || handbackSelection?.task_id === value.task_id)) {
      showTask(value, kind);
    }
    if (select && !currentLookup) taskInput.value = value.task_id;
    updateWalkActions();
    scheduleRefresh();
  };

  const settleNoTask = (message, detail, settled = false) => {
    retain({ ...original, pending: false, settled });
    walkTask = undefined;
    stageStatus.hidden = true;
    if (lease) dropLease();
    handback.hidden = checkHandback.hidden = retryRelease.hidden = true;
    showChoices(element("motion-choices"));
    checked = true;
    display(message, detail);
  };

  const settleClosedOriginal = ({ status, value }) => {
    if (status !== 422) return false;
    if (value.disposition === "Expired") {
      checked = Boolean(linkedRun(walkTask));
      const status = stopPending() ? "Cancellation is unconfirmed. The original request can no longer be checked."
        : checked ? "" : "The original request expired. Its run outcome is unconfirmed.";
      display(status, value.detail);
      if (checked && runEnded(walkTask.state)) void showMotionHandback(walkTask);
      return true;
    }
    if (original?.action === "cancel" && original.manual && (linkedRun(walkTask) || original.manualStart?.execution)) return false;
    if (value.disposition === "Cancelled") {
      settleNoTask("Skill cancelled before it started.", undefined, true);
      return true;
    }
    if (["NotAdmitted", "CapacityUnavailable", "InvalidRequest", "ReleaseMismatch"].includes(value.disposition)) {
      settleNoTask("The skill could not start. See Run details for the reason.", value.detail);
      return true;
    }
    return false;
  };

  const showUncertain = (saved, detail) => {
    if (original !== saved) return;
    retry.hidden = Boolean(previousWorldRun()) || acceptedCancellationPending();
    if (previousWorldRun()) {
      display("", detail);
      return;
    }
    if (retry.hidden) {
      display("Cancellation in progress.");
      return;
    }
    display(withdrawalRequested(saved)
      ? "Cancellation was not confirmed. Check the original request in Run details."
      : saved.manualStart?.pending && saved.manualStart.velocity ? "The speed update is unconfirmed. Check the original request in Run details."
        : "The run result is uncertain. Check the original request in Run details.", detail);
  };

  const settleTask = (record, select) => {
    retain({ ...original, pending: false });
    message = "";
    setWalkTask(record, "submission", select);
  };

  const recoverVoicePrepare = (saved) => post("/api/motion/prepare",
    JSON.stringify({ turn: saved.turn, recovery_only: true }), "application/json",
    AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS));

  const findOriginal = async () => {
    const inFlight = motionHandbackRequest;
    if (inFlight && inFlight.saved === original) {
      await inFlight.request;
      const sameOriginal = original === inFlight.saved
        || (settledOriginal(original) && original.original === inFlight.saved?.original);
      if (!sameOriginal || consoleChanged) return;
    }
    const saved = original;
    if (settledOriginal(saved) && saved.original && !restoreReleasedRun(saved)) {
      const result = await lookupOriginal(saved.original).catch(() => undefined);
      if (original !== saved) return;
      if (result?.status === 200) {
        showTask(result.value, "submission");
        element("task-support").open = true;
      } else {
        showRunDetail(result?.value.detail ?? "The original request is unavailable at this target.");
      }
      return;
    }
    if (!saved.original && saved.turn) {
      const result = await recoverVoicePrepare(saved);
      if (original !== saved) return;
      if (result.status === 200) {
        const withdrawal = saved.action === "cancel_prepare";
        retain({ ...result.value, turn: saved.turn, action: withdrawal ? "withdraw" : "submit", pending: true,
          checkPreviousWorld: saved.checkPreviousWorld });
        if (!withdrawal && result.value.manual && result.value.session && !lease) startHeartbeats(result.value);
        if (withdrawal) await sendOriginal();
        else await findOriginal();
        return;
      }
      if (result.status === 404) {
        if (saved.checkPreviousWorld) await restorePreviousCancellation(saved);
        else settleNoTask("This voice request did not start a run.");
      } else {
        display("The voice request is unconfirmed. Check the original request in Run details.", result.value.detail);
      }
      return;
    }
    let stageMessage;
    const stage = pendingStart(saved);
    if (saved.manual && stage && !withdrawalRequested(saved)) {
      const query = await motionRequest("start/original", Uint8Array.from(stage.original)).catch(() => undefined);
      if (original !== saved) return;
      if (query?.status === 200) {
        const state = executionEnded(query.value.state) ? query.value.state : undefined;
        settleStage(saved, query.value.execution_id, state);
        return findOriginal();
      }
      stageMessage = query?.value.detail ?? "The original skill start could not be checked.";
    }
    checked = Boolean(linkedRun(walkTask));
    updateWalkActions();
    let result;
    try {
      result = await lookupOriginal(saved.original);
    } catch {
      showUncertain(saved);
      return;
    }
    if (original !== saved || consoleChanged) return;
    if (result.status === 200) {
      if (saved.action === "cancel" && saved.manual && result.value.executions.length) {
        const selected = result.value;
        setWalkTask(selected, "submission", element("result").hidden);
        const readback = await showMotionHandback(selected);
        if (original !== saved || consoleChanged) return;
        const execution = originalCancelExecution(selected, readback?.value?.executions);
        showUncertain(saved, execution?.cancel_retry?.evidence ?? execution?.cancel?.evidence);
      } else if (withdrawalRequested(saved) && result.value.state === "Active") {
        setWalkTask(result.value, "submission", element("result").hidden);
        showUncertain(saved);
      } else {
        settleTask(result.value, saved.action === "submit" || element("result").hidden);
        if (stageMessage && result.value.state === "Active") {
          display(stage.velocity
            ? "The speed update is unconfirmed. Check the original request in Run details."
            : "The skill start is unconfirmed. Check the original request in Run details.", stageMessage);
          retry.hidden = !lease;
        }
      }
    } else if (saved.checkPreviousWorld && result.status === 422 && result.value.disposition === "NotAdmitted") {
      await restorePreviousCancellation(saved);
    } else if (!settleClosedOriginal(result)) {
      showUncertain(saved);
    }
  };

  async function restorePreviousCancellation(saved) {
    const history = saved.previousCancellations ?? [];
    const previous = history.at(-1);
    if (!previous || original !== saved || consoleChanged) return;
    if (lease) dropLease();
    checked = false;
    storeOriginal({ original: previous.original, action: "cancel", manual: true, pending: true,
      previousCancellations: history.slice(0, -1) });
    await findOriginal();
  }

  async function recheckPreviousWorld(saved) {
    const previous = saved.previousCancellations?.at(-1);
    if (!previous) return false;
    const result = await readHandback(previous.taskId, true).catch(() => undefined);
    if (original !== saved || consoleChanged) return false;
    const value = result?.value;
    const execution = value?.executions?.find(item => item.execution_id === previous.execution
      && item.grant_owner === previous.execution);
    return result?.status === 200 && value.task_id === previous.taskId && value.revision === previous.revision
      && value.previous_world?.can_start === true && closedCancellation(execution?.cancel)
      && execution.cancel.number === previous.cancel.number && execution.cancel_retry?.number === previous.cancelRetry?.number;
  }

  const sendOriginal = async (allowed = () => true) => {
    let saved = original;
    const withdrawal = withdrawalRequested(saved);
    const startingAfterCancellation = !withdrawal && saved.checkPreviousWorld;
    if (startingAfterCancellation) {
      const authorized = await recheckPreviousWorld(saved);
      if (original !== saved || consoleChanged) return;
      if (!authorized || document.hidden || !allowed()) {
        await restorePreviousCancellation(saved);
        display("The new simulation cannot start a skill yet.");
        return;
      }
      // After sending, recovery must follow the original request even if the
      // adopted skill has already taken Control out of Standby.
      retain({ ...saved, checkPreviousWorld: false });
      saved = original;
    }
    const body = withdrawal ? saved.original : saved.request;
    const manualCancel = saved.action === "cancel" && saved.manual;
    const until = performance.now() + BROWSER_READ_TIMEOUT_MS;
    let result;
    try {
      do {
        result = saved.manual && !withdrawal
          ? await motionRequest("submit", Uint8Array.from(body))
          : await postOriginalId(`/api/motion/${saved.action}`, body);
        const { cancel, disposition } = result.value;
        // A successful acknowledgement is followed by readback. Only an explicit unsettled rejection may be retried here.
        if (!manualCancel || cancel?.number || result.status !== 422 || disposition !== "PendingReconciliation") break;
        await new Promise(resolve => setTimeout(resolve, 150));
      } while (original === saved && !consoleChanged && !document.hidden && performance.now() < until);
    } catch {
      if (manualCancel && original === saved && !consoleChanged && !document.hidden) await findOriginal();
      else showUncertain(saved);
      return;
    }
    if (original !== saved || consoleChanged) return;
    if (!withdrawal && result.status === 409 && result.value.disposition === "NotDispatched") {
      if (startingAfterCancellation) {
        await restorePreviousCancellation(saved);
        display(result.value.detail);
      } else {
        settleNoTask(result.value.detail, undefined, true);
      }
      return;
    }
    if (result.status === 200) {
      if (!withdrawal) {
        await findOriginal();
      } else if (result.value.disposition === "PreventedAdmission") {
        settleNoTask("Skill cancelled before it started.", undefined, true);
      } else if (manualCancel && result.value.executions.length
          && (!["confirmed", "no_device"].includes(result.value.cancel?.state) || !runEnded(result.value.state))) {
        setWalkTask(result.value, "submission", element("result").hidden);
        showUncertain(saved, result.value.cancel?.evidence);
      } else {
        settleTask(result.value, element("result").hidden);
      }
      // An explicit cancellation can add a device receipt without changing the terminal Task.
      if (manualCancel && runEnded(walkTask?.state)) void showMotionHandback(walkTask);
      return;
    }
    if (settleClosedOriginal(result)) return;
    if (!withdrawal && result.status === 422 && result.value.disposition === "Conflict") {
      await findOriginal();
      return;
    }
    showUncertain(saved, result.value.detail);
  };

  const sendStage = async (focusMode, initialSpeedAttempt = false) => {
    const saved = original;
    const stage = pendingStart(saved);
    if (!lease || saved.action !== "submit" || !stage) return;
    let result;
    try {
      result = await motionRequest("start/submit", Uint8Array.from(stage.request));
    } catch {
      if (original === saved) showUncertain(saved);
      return;
    }
    if (original !== saved) return;
    if (!stage.velocity && result.status === 409 && result.value.disposition === "NotDispatched") {
      retry.hidden = !lease;
      display(result.value.detail);
      return;
    }
    if (initialSpeedAttempt && stage.velocity && !stage.zero && result.status === 429
        && result.value?.disposition === "NotDispatched") {
      retain({ ...saved, manualStart: { ...stage, pending: false, disposition: "NotDispatched" } });
      speedStatus.textContent = result.value.detail;
      return "NotDispatched";
    }
    if (result.status === 200) {
      if (support?.walk_control && support.mode !== stage.skill) support = undefined;
      if (focusMode) focusSpeedFor = { mode: focusMode, lease };
      settleStage(saved, result.value.execution_id);
      if (stage.velocity && walkTask?.state === "Active") void readSupport(walkTask);
      else await findOriginal();
    } else {
      display(stage.velocity ? "The speed update is unconfirmed. Check the original request in Run details."
        : "The skill start is unconfirmed. Check the original request in Run details.", result.value.detail);
      await findOriginal();
    }
  };

  const prepareStage = async (skill, allowed = () => true) => {
    const saved = original;
    if (!lease || !saved?.manual || saved.action !== "submit" || saved.pending || saved.manualStart
        || walkTask?.state !== "Active" || walkTask.next_step !== 0 || completing) return;
    completing = true;
    try {
      const result = await motionRequest("start/prepare", skill, "text/plain");
      if (saved !== original || !lease || saved.action !== "submit") return;
      if (!allowed()) {
        await withdraw("withdraw");
        return;
      }
      if (result.status !== 200) {
        display("The skill could not start. See Run details for the reason.", result.value.detail);
        return;
      }
      retain({ ...saved, manualStart: { ...result.value, skill, pending: true } });
      await sendStage(skill);
    } finally {
      completing = false;
    }
  };

  const prepare = async (skill, manual = false) => {
    preparing = { cancelled: false };
    updateWalkActions();
    const result = await motionRequest("prepare", skill, "text/plain");
    // The plain Prepare reaches the same Task service as the preflight.
    if (result.status === 503) reportRuntimeUnavailable();
    const cancelled = preparing.cancelled;
    preparing = undefined;
    if (cancelled) return;
    if (result.status !== 200 || (manual && result.value.manual !== true)) {
      display("The skill could not start. See Run details for the reason.", result.value.detail);
      return;
    }
    const { original: id, request, manual: owned } = result.value;
    retain({ original:id, request, action:"submit", pending:true,
      ...(previousWorldRun() ? { checkPreviousWorld: true } : {}), ...(owned ? { manual: true, skill } : {}) });
    if (owned) startHeartbeats(result.value);
    walkTask = undefined;
    updateWalkActions();
    await sendOriginal();
    if (owned) await prepareStage(skill);
  };

  let cancelVoiceRelay;
  const withdraw = async (kind = "cancel") => {
    if (preparing) {
      preparing.cancelled = true;
      display("Skill cancelled before it started.");
      updateWalkActions();
      return;
    }
    if (!original?.original && original?.turn) {
      if (withdrawing) return;
      withdrawing = true;
      retain({ ...original, action: "cancel_prepare" });
      updateWalkActions();
      try {
        await cancelVoiceRelay?.().catch(() => {});
        if (!busy) await findOriginal();
      } finally {
        withdrawing = false;
        updateWalkActions();
      }
      return;
    }
    if (!original || withdrawing || previousWorldRun()) return;
    withdrawing = true;
    if (lease) dropLease();
    retry.hidden = true;
    if (kind === "cancel" && original.manual && original.action !== "cancel" && !handback.hidden) {
      delete handback.dataset.state;
      handback.textContent = "Checking cancellation…";
    }
    if (original.action !== kind || !original.pending) retain({ ...original, action: kind, pending: true });
    updateWalkActions();
    try {
      await sendOriginal();
    } finally {
      withdrawing = false;
      updateWalkActions();
    }
  };

  const run = async (operation) => {
    busy = true;
    retry.hidden = true;
    display("");
    try {
      await operation();
    } catch {
      if (!preparing?.cancelled) display("Could not start or check the skill run.");
    } finally {
      preparing = undefined;
      busy = false;
      updateWalkActions();
      if (!pendingStart(original)) void sendSpeed();
    }
  };

  const startMotion = (operation) => run(async () => {
    if (walkTask) {
      preparing = { cancelled: false };
      updateWalkActions();
      try {
        await requireTaskHandback(true);
      } catch (error) {
        if (!preparing.cancelled) display(error.message);
        return;
      }
      if (preparing.cancelled) return;
      preparing = undefined;
    }
    if (!document.hidden && skillServiceAvailable()) await operation();
  });

  runVoiceSkill = (turn, current, cancel) => {
    const available = () => current() && !consoleChanged && !controlInUse?.();
    if (sendCommand.disabled || !available()) return;
    return startMotion(async () => {
      if (!available()) return;
      cancelVoiceRelay = cancel;
      retain({ turn, action: "prepare", pending: true, ...(previousWorldRun() ? { checkPreviousWorld: true } : {}) });
      walkTask = undefined;
      updateWalkActions();
      const intended = original;
      const result = await post("/api/motion/prepare", JSON.stringify({ turn }), "application/json",
        AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS)).catch(() => undefined);
      if (consoleChanged) return;
      if (original !== intended) {
        if (original?.turn === turn) await findOriginal();
        return;
      }
      if (!available()) {
        retain({ ...intended, action: "cancel_prepare" });
        await findOriginal();
        return;
      }
      if (result?.status !== 200) {
        if (result?.status === 503) void checkRuntime();
        display("The voice request is unconfirmed. Check the original request in Run details.", result?.value.detail);
        return;
      }
      retain({ ...result.value, turn, action: "submit", pending: true, checkPreviousWorld: intended.checkPreviousWorld });
      if (result.value.manual) startHeartbeats(result.value);
      await sendOriginal(available);
      if (result.value.manual && original?.turn === turn && original.action === "submit") {
        if (available()) await prepareStage(result.value.skill, available);
        else await withdraw("withdraw");
      }
    });
  };

  voiceMotionContext = () => {
    const startAvailable = !sendCommand.disabled && !controlInUse?.();
    if (walkTask?.state !== "Active" || !linkedRun(walkTask) || !lease || original.action !== "submit") {
      return { startAvailable };
    }
    const scope = activeSpeedScope();
    const walk = scope ? Object.fromEntries(speedAxes.map(({ field, targetField }) => {
      const [min, max] = support.walk_control[field];
      return [targetField, [Math.ceil(min * 1000), Math.floor(max * 1000)]];
    })) : undefined;
    if (walk) {
      walk.adopted = Object.fromEntries(speedAxes.map(({ field, targetField }) =>
        [targetField, Math.round(support.last_adoption.commanded_velocity[field] * 1000)]));
    }
    return {
      startAvailable: false, lease, original: original.original, scope,
      run: { skill_id: original.skill, phase: support?.phase, walk },
    };
  };

  runVoiceMotion = (turn, motion, context, current, cancel) => {
    if (motion.kind === "start") {
      return context?.startAvailable ? runVoiceSkill(turn, current, cancel) : undefined;
    }
    if (!current() || consoleChanged || !context?.run || context.lease !== lease
        || !linkedRun(walkTask) || walkTask.state !== "Active" || original.original !== context.original
        || original.action !== "submit") return;
    if (motion.kind === "status") {
      voiceFeedback = { ticket: turn, original: original.original };
      return readSupport(walkTask);
    }
    if (motion.kind === "cancel" && !stop.disabled) {
      voiceFeedback = { ticket: turn, original: original.original };
      return withdraw();
    }
    const scope = activeSpeedScope();
    if (!scope || scope !== context.scope || !canAdjustSpeed() || !document.hasFocus()) return;
    const zero = motion.kind === "stop";
    if (!zero && motion.kind !== "set_velocity") return;
    const target = {};
    for (const { field, targetField } of speedAxes) {
      const raw = zero ? 0 : motion.target?.[targetField];
      if (!Number.isSafeInteger(raw) || Math.round(clampSpeed(field, raw / 1000) * 1000) !== raw) return;
      target[field] = raw / 1000;
    }
    voiceFeedback = { ticket: turn, original: original.original };
    return enqueueSpeed(scope, target, zero);
  };

  action.addEventListener("change", updateWalkActions);
  start.addEventListener("click", () => {
    if (start.disabled) return;
    focusSpeedFor = undefined;
    const skill = action.value;
    void startMotion(() => prepare(skill, manualActions.has(skill)));
  });
  element("walk-text").addEventListener("submit", (event) => {
    event.preventDefault();
    if (sendCommand.disabled) return;
    const text = command.value.trim();
    const options = [...action.options];
    const names = options.filter((option) => option.text.toLowerCase() === text.toLowerCase());
    const skill = options.find((option) => option.value === text) ?? (names.length === 1 ? names[0] : undefined);
    if (!skill) {
      display("Enter the name or ID of a configured skill.");
      return;
    }
    action.value = skill.value;
    const manual = manualActions.has(skill.value);
    if (!sendCommand.disabled) void startMotion(() => prepare(skill.value, manual));
  });
  stop.addEventListener("click", () => void withdraw());
  recover.addEventListener("click", () => void run(findOriginal));
  retry.addEventListener("click", () => void (withdrawalRequested(original) ? withdraw(original.action) : run(async () => {
    if (pendingStart(original)) await sendStage();
    else {
      await sendOriginal();
      if (original?.manual) await prepareStage(original.skill);
    }
  })));
  if (original?.pending || pendingStart(original)) display("Check the original request in Run details.");
  showPreviousCancellations();
  updateWalkActions();
  const unavailableSkills = "Skills are unavailable. Check the connection.";
  const loadActions = async () => {
    let result;
    let retryLoad;
    try {
      result = await call("/api/motion/actions", { signal: AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS) });
      retryLoad = result.status === 503;
    } catch (error) {
      retryLoad = error instanceof TypeError || error.name === "TimeoutError" || error.name === "AbortError";
    }
    if (result?.status === 200 && Array.isArray(result.value.actions)) {
      const names = new Map(result.value.actions.map(({ id, name }) => [id, name]));
      manualActions = new Set(Array.isArray(result.value.manual_actions)
        ? result.value.manual_actions.filter(id => names.has(id)) : []);
      const selected = action.value;
      action.replaceChildren(...Array.from(names, ([id, name]) => new Option(name, id)));
      if (names.has(selected)) action.value = selected;
      showStageHistory();
      if (message === unavailableSkills) display("");
    } else {
      if (!original?.pending) {
        display(unavailableSkills);
      }
      if (retryLoad) setTimeout(loadActions, STARTUP_READ_RETRY_MS);
    }
    updateWalkActions();
  };
  walkReady = (async () => {
    await loadActions();
    if (restoreReleasedRun(original) || manualCancellationPending()
        || (original && !settledOriginal(original) && (!original.pending || original.turn || original.checkPreviousWorld))) {
      await run(findOriginal);
    }
  })();
}

let controlSession;
let jointMode;
let operationNumber = crypto.getRandomValues(new BigUint64Array(1))[0] >> 1n;
const nextOperation = () => (++operationNumber).toString();
const canControl = () => !document.hidden && document.hasFocus();
const headAxes = element("head-axes");
const headJoints = headAxes ? JSON.parse(headAxes.dataset.joints) ?? [] : [];
const gimbalAxes = ["Yaw", "Pitch", "Roll"];
let showGimbalMeasurements = () => {};
const headButtons = headAxes ? [...headAxes.querySelectorAll("button")] : [];
const releaseForm = element("control-release");
if (releaseForm) {
  const connect = element("control-connect");
  const send = element("control-send");
  const status = element("control-status");
  const scope = element("control-scope");
  const controlAccess = scope.closest(".control-access");
  const controlSupport = element("control-support");
  const jogJoint = element("jog-joint");
  const jogPosition = element("jog-position");
  const jogTarget = element("jog-target");
  const gimbalYaw = element("gimbal-yaw");
  const gimbalPitch = element("gimbal-pitch");
  const teachingAcquire = element("teaching-acquire");
  const gimbalActions = ["calibrate", "home", "relative", "stop"];
  const gimbalAcquire = element("gimbal-acquire");
  let gimbalReading;
  let headAxis = "Yaw";
  let busy = false;
  let opening = false;
  let loadingJointMode = false;
  let selectedJoint;
  let jointChange;
  let sliderRun;
  let sliderEpoch = 0;
  let nextPosition;
  let sliderPaused = false;
  controlInUse = () => Boolean(controlSession || busy || opening || jointChange || sliderRun);
  const jointLimit = (mode, joint = selectedJoint) => mode?.joint_limits?.find((limit) => limit.joint === joint);

  const sessionHeaders = (current) => ({
    "X-Control-Scope": current.scope, "X-Control-Session": current.session,
  });
  const gimbalRange = (current, axis) => current?.gimbal_control?.[`${axis.toLowerCase()}_deg`];
  const matchingGimbal = (current) => current?.grant && !current.closing && gimbalReading && gimbalReading.binding === current.binding
    && String(gimbalReading.frame.grant) === current.grant
    && String(gimbalReading.frame.device_generation) === current.gimbalGeneration ? gimbalReading.frame : undefined;
  const boundGimbal = (current) => {
    const frame = matchingGimbal(current);
    return current?.gimbalBound && frame?.body_joints && gimbalReading.expires > performance.now() ? frame : undefined;
  };
  const gimbalAngle = (frame, axis) => axis === "Roll" ? frame?.body_joints?.roll_deg
    : frame?.estimate?.[`${axis.toLowerCase()}_deg`];
  const canBindGimbal = (current) => current?.gimbal_control?.roll_deg
    && current.gimbalEnabled && matchingGimbal(current)?.body_joints_supported === true;
  const redrawControl = () => {
    const identity = element("control-mode-identity");
    identity.hidden = !controlSession;
    identity.textContent = controlSession
      ? [controlSession.mode, controlSession.model_sha256 && `Model SHA-256 ${controlSession.model_sha256}`].filter(Boolean).join(" · ")
      : "";
    element("teaching-control").hidden = !controlSession?.teaching;
    teachingAcquire.disabled = busy || Boolean(controlSession?.grant);
    const playbackEnable = element("playback-enable");
    playbackEnable.hidden = controlSession?.teaching !== "Playback";
    playbackEnable.disabled = busy || !controlSession?.grant || controlSession?.playbackEnabled;
    const play = element("recording-playback");
    if (play) play.hidden = !controlSession?.playbackEnabled;
    if (controlSession?.teaching) {
      element("teaching-heading").textContent = controlSession.teaching === "Capture" ? "Teaching capture" : "Playback";
    }
    connect.textContent = controlSession ? "Close control session" : "Open control session";
    const jointScope = scope.value === "joint";
    if (jointScope && connect.parentElement !== controlSupport) controlSupport.insertBefore(connect, identity);
    if (!jointScope && connect.parentElement !== controlAccess) controlAccess.append(connect);
    connect.disabled = opening || busy || Boolean(jointChange) || !scope.value;
    scope.disabled = busy || opening || Boolean(controlSession) || !scope.options.length;
    send.disabled = busy || !controlSession;
    element("release-current").hidden = !controlSession?.grant && !sliderRun
      && !(jointScope && controlSession);
    element("release-current").disabled = busy || Boolean(jointChange);
    const jointBlocked = busy || Boolean(jointChange || controlSession?.closing) || !jointScope;
    jogJoint.disabled = jointBlocked || opening || !jointMode?.joint_limits?.length;
    const gimbalMode = scope.value === "gimbal";
    const bodyMode = gimbalMode && Boolean(controlSession?.gimbal_control?.roll_deg);
    const bodyFrame = boundGimbal(controlSession);
    if (headAxes) headAxes.hidden = !(bodyMode || (jointScope && headJoints.length));
    headButtons.forEach((button, axis) => {
      if (bodyMode) {
        button.disabled = busy || !bodyFrame || !gimbalRange(controlSession, gimbalAxes[axis]);
        button.setAttribute("aria-pressed", gimbalAxes[axis] === headAxis);
        return;
      }
      const joint = headJoints[axis];
      const available = Boolean(jointLimit(jointMode, joint));
      button.disabled = jogJoint.disabled || !available;
      button.setAttribute("aria-pressed", Boolean(available && jogJoint.value === joint));
    });
    jogPosition.disabled = bodyMode
      ? busy || Boolean(controlSession?.closing) || !Number.isFinite(gimbalAngle(bodyFrame, headAxis)) || !gimbalRange(controlSession, headAxis)
      : jointBlocked || !jointLimit(jointMode);
    element("joint-control").hidden = !jointScope && !bodyMode;
    element("jog-joint-selection").hidden = bodyMode;
    element("jog-heading").textContent = bodyMode ? headAxis : "Single motor";
    element("jog-target-label").textContent = bodyMode ? "Target (°)" : "Target (rad)";
    element("gimbal-control").hidden = !controlSession?.gimbal_control;
    if (element("robot-canvas")) window.dispatchEvent(new Event("onboard-motor-selection"));
    const gimbalEnabled = controlSession?.gimbalEnabled === true;
    const canBind = canBindGimbal(controlSession);
    gimbalAcquire.textContent = gimbalEnabled && bodyMode ? "Enable head axes" : "Acquire gimbal";
    gimbalAcquire.hidden = Boolean(bodyMode && bodyFrame);
    gimbalAcquire.disabled = busy || Boolean(sliderRun) || (gimbalEnabled && !canBind);
    gimbalYaw.disabled = gimbalPitch.disabled = busy || !gimbalEnabled || Boolean(sliderRun);
    for (const action of gimbalActions) element(`gimbal-${action}`).disabled = busy || !gimbalEnabled || Boolean(sliderRun);
  };
  const forgetControl = (current) => {
    clearTimeout(current.timer);
    clearGrant(current);
    controlSession = undefined;
    redrawControl();
  };
  function clearGrant(current) {
    if (["joint", "gimbal"].includes(current.scope)) cancelSlider();
    const grantInput = element("control-grant");
    if (grantInput.value === current.grant) grantInput.value = "";
    current.grant = undefined;
    current.releaseNumber = undefined;
    current.jointEnabled = false;
    current.gimbalEnabled = false;
    current.gimbalBound = false;
    current.gimbalGeneration = undefined;
    current.playbackEnabled = false;
  }
  function cancelSlider() {
    ++sliderEpoch;
    nextPosition = undefined;
  }
  function updateGrant(current, grant, headers) {
    if (grant && controlSession === current && current.grant === grant
        && headers.get("X-Control-Grant-Active") === "false") {
      clearGrant(current);
      if (current.scope === "joint") sliderPaused = true;
      redrawControl();
      return true;
    }
    return false;
  }
  const closeControl = async (current, confirm = false) => {
    if (!confirm && current.closing) return;
    if (confirm) {
      current.closing = true;
      clearTimeout(current.timer);
    } else {
      forgetControl(current);
    }
    const signal = AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS);
    let reply = await consoleFetch("/api/control/session", {
      method: "DELETE", headers: sessionHeaders(current), keepalive: !confirm, signal,
    });
    if (!confirm) return;
    if (reply.status === 403) {
      // A previously accepted DELETE may have lost its reply.
      reply = await consoleFetch("/api/control/session/settle", { method: "POST", signal });
    }
    if (reply.status !== 204) throw Error("Control session close is unconfirmed.");
    if (current === controlSession) forgetControl(current);
  };
  const pulseControl = async (current) => {
    if (current.writing) await current.writing.catch(() => {});
    if (controlSession !== current || current.closing) return;
    if (!canControl()) {
      closeControl(current).catch(() => {});
      return;
    }
    try {
      const grant = current.grant;
      const nextPulse = performance.now() + current.heartbeat_ms;
      current.pulse = consoleFetch("/api/control/session/pulse", {
        method: "POST", headers: sessionHeaders(current),
      });
      const reply = await current.pulse;
      if (!reply.ok && reply.status !== 429) throw new Error("Control session expired");
      if (controlSession === current && !current.closing) {
        if (reply.ok && updateGrant(current, grant, reply.headers)) {
          if (!busy) status.textContent = "Control grant ended. Look up the original operation for its disposition.";
        }
        current.timer = setTimeout(() => pulseControl(current), Math.max(0, nextPulse - performance.now()));
      }
    } catch {
      if (controlSession !== current || current.closing) return;
      forgetControl(current);
      if (!busy && !status.textContent) status.textContent = "Control session ended.";
    } finally {
      current.pulse = undefined;
    }
  };
  const afterPulse = async (current) => {
    await current?.pulse?.catch(() => {});
    return current === controlSession;
  };
  async function openControl(name) {
    if (opening || busy || controlSession || !canControl()) return;
    opening = true;
    redrawControl();
    try {
      const reply = await consoleFetch("/api/control/session", {
        method: "POST", headers: { "X-Control-Scope": name }, signal: AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS),
      });
      const value = await reply.json();
      if (!reply.ok) {
        status.textContent = value.detail;
        return;
      }
      controlSession = value;
      if (!canControl()) {
        await closeControl(value);
        return;
      }
      if (value.gimbal_control) {
        const scope = value.gimbal_control;
        element("gimbal-resource").textContent = scope.resource;
        element("gimbal-settings").open = !scope.roll_deg;
        [gimbalYaw.min, gimbalYaw.max] = scope.yaw_deg;
        [gimbalPitch.min, gimbalPitch.max] = scope.pitch_deg;
        gimbalYaw.value = gimbalPitch.value = "";
        updateJogRange();
      }
      status.textContent = "";
      value.timer = setTimeout(() => pulseControl(value), value.heartbeat_ms);
      return value;
    } catch {
      status.textContent = "Could not reach the console service.";
    } finally {
      opening = false;
      redrawControl();
    }
  }
  connect.addEventListener("click", async () => {
    try {
      if (controlSession) {
        await closeControl(controlSession);
        updateJogRange();
      } else {
        const current = await openControl(scope.value);
        if (current?.scope === "joint") showJointMode(current);
      }
    } catch {
      status.textContent = "Control session close is unconfirmed. Check the original operation.";
    }
  });
  scope.addEventListener("change", () => {
    if (scope.value !== "joint") jointMode = undefined;
    updateJogRange();
    redrawControl();
    if (scope.value === "joint") void loadJointMode();
  });
  const stopControl = () => {
    cancelSlider();
    const current = controlSession;
    if (current) closeControl(current).catch(() => {});
  };
  window.addEventListener("blur", stopControl);
  window.addEventListener("pagehide", stopControl);
  element("control").addEventListener("pointercancel", stopControl);
  document.addEventListener("visibilitychange", () => {
    if (document.hidden) stopControl();
  });

  function updateJogRange() {
    const range = gimbalRange(controlSession, headAxis);
    if (controlSession?.gimbal_control?.roll_deg && range) {
      [jogPosition.min, jogPosition.max] = range;
      element("jog-range").textContent = `${formatMeasurement(range[0])} … ${formatMeasurement(range[1], "°")}`;
      element("jog-measured").textContent = jogTarget.textContent = "—";
      delete jogPosition.dataset.measuredStart;
      readGimbalPosition();
      return;
    }
    const limit = jointLimit(jointMode);
    element("jog-measured").textContent = limit ? "Waiting for feedback" : "—";
    element("jog-range").textContent = limit
      ? `${formatMeasurement(limit.min_rad)} … ${formatMeasurement(limit.max_rad, " rad")}` : "—";
    jogTarget.textContent = "—";
    delete jogPosition.dataset.measuredStart;
    if (limit) {
      jogPosition.min = limit.min_rad;
      jogPosition.max = limit.max_rad;
      jogPosition.value = (limit.min_rad + limit.max_rad) / 2;
    }
  }
  function showJointMode({ binding, mode, model_sha256, joint_limits }, keepTarget = false) {
    jointMode = { binding, mode, model_sha256, joint_limits };
    jogJoint.replaceChildren(...(joint_limits ?? []).map(({ joint }) => new Option(joint, joint)));
    if (jointLimit(jointMode)) jogJoint.value = selectedJoint;
    selectedJoint = jogJoint.value;
    if (!selectedJoint) jogJoint.replaceChildren(new Option("No motors available", ""));
    if (!keepTarget) updateJogRange();
    redrawControl();
  }
  async function loadJointMode() {
    if (scope.value !== "joint" || jointMode || loadingJointMode || consoleChanged) return;
    loadingJointMode = true;
    if (jogJoint.value) jogJoint.replaceChildren(new Option("Loading motors…", ""));
    let retryLoad = true;
    try {
      const { status: code, value } = await call("/api/control/jog/mode", {
        signal: AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS),
      });
      if (scope.value !== "joint" || controlSession) return;
      retryLoad = code === 408 || code === 429 || code >= 500;
      if (code !== 200 || !Array.isArray(value.joint_limits)) throw Error("Motor list unavailable");
      showJointMode(value);
    } catch {
      if (scope.value !== "joint" || controlSession) return;
      jogJoint.replaceChildren(new Option("Motor list unavailable", ""));
      if (!consoleChanged && retryLoad) setTimeout(loadJointMode, STARTUP_READ_RETRY_MS);
    } finally {
      loadingJointMode = false;
    }
  }
  async function selectJoint(joint) {
    jogJoint.value = selectedJoint;
    if (jointChange || joint === selectedJoint || !jointLimit(jointMode, joint)) return;
    const current = controlSession;
    if (!current) {
      jogJoint.value = selectedJoint = joint;
      updateJogRange();
      redrawControl();
      return;
    }
    cancelSlider();
    jointChange = joint;
    redrawControl();
    try {
      await sliderRun;
      if (current !== controlSession) return;
      if (current.grant && !await releaseCurrent(current)) return;
      jogJoint.value = selectedJoint = joint;
      updateJogRange();
    } catch {
      status.textContent = "Control session close is unconfirmed. Check the original operation.";
    } finally {
      jointChange = undefined;
      redrawControl();
    }
  }
  jogJoint.addEventListener("change", () => void selectJoint(jogJoint.value));
  function readGimbalPosition() {
    const frame = boundGimbal(controlSession);
    const measuredFrame = headAxis === "Roll" ? frame : matchingGimbal(controlSession);
    const axis = headAxis.toLowerCase();
    const angle = gimbalAngle(measuredFrame, headAxis);
    const target = frame?.body_joints[`${axis}_target_deg`];
    const measured = Number.isFinite(angle);
    const reference = headAxis === "Pitch" ? gimbalPitchReference(measuredFrame?.estimate) : undefined;
    element("jog-measured").textContent = measured
      ? `${formatMeasurement(angle, "°")}${reference ? ` (${reference})` : ""}` : "—";
    if (!frame || !measured) delete jogPosition.dataset.measuredStart;
    if (!frame || (!sliderRun && !jogPosition.matches(":active"))) {
      jogTarget.textContent = formatMeasurement(target);
      if (frame && measured) {
        jogPosition.value = angle;
        jogPosition.dataset.measuredStart = "true";
      }
    }
  }
  showGimbalMeasurements = (binding, frame, expires) => {
    const previousBody = controlSession?.gimbalBound && matchingGimbal(controlSession)?.body_joints;
    const expired = previousBody && gimbalReading.expires <= performance.now();
    gimbalReading = frame && { binding, frame, expires };
    if (!controlSession?.gimbal_control?.roll_deg) return;
    const bound = boundGimbal(controlSession);
    if (expired || (!bound && (previousBody || sliderRun))) {
      cancelSlider();
      sliderPaused = true;
    }
    readGimbalPosition();
    redrawControl();
  };
  headButtons.forEach((button, axis) => button.addEventListener("click", () => {
    if (controlSession?.scope === "gimbal") {
      if (headAxis === gimbalAxes[axis]) return;
      cancelSlider();
      headAxis = gimbalAxes[axis];
      updateJogRange();
      redrawControl();
    } else {
      void selectJoint(headJoints[axis]);
    }
  }));
  jogPosition.addEventListener("pointerdown", () => { sliderPaused = false; });
  jogPosition.addEventListener("keydown", (event) => {
    const adjustsPosition = ["ArrowLeft", "ArrowRight", "ArrowUp", "ArrowDown", "PageUp", "PageDown"].includes(event.key);
    if (adjustsPosition && jogTarget.textContent === "—" && !jogPosition.dataset.measuredStart) {
      event.preventDefault();
      return;
    }
    if (!event.repeat) sliderPaused = false;
  });
  jogPosition.addEventListener("input", () => {
    const current = controlSession;
    const gimbal = current?.scope === "gimbal";
    const joint = gimbal ? headAxis : selectedJoint;
    const value = jogPosition.valueAsNumber;
    if (!joint || sliderPaused || jogPosition.disabled || !canControl() || !Number.isFinite(value)
        || (gimbal && !boundGimbal(current))) return;
    const limit = gimbal ? undefined : jointLimit(jointMode, joint);
    const range = gimbal ? gimbalRange(current, joint) : limit && [limit.min_rad, limit.max_rad];
    if (!range) return;
    const [min, max] = range;
    // The native range widget can round its value beyond an exact provider endpoint.
    const angle = Math.min(max, Math.max(min, value));
    jogTarget.textContent = formatMeasurement(angle);
    nextPosition = { current, joint, angle, gimbal, epoch: sliderEpoch };
    sliderRun ??= moveSlider().finally(() => {
      sliderRun = undefined;
      if (controlSession?.scope === "gimbal") readGimbalPosition();
      redrawControl();
    });
    redrawControl();
  });

  async function jog(action, value, current, scope = "jog", intended = () => true) {
    const grant = current.grant;
    if (!await afterPulse(current) || !canControl() || current.grant !== grant || !intended()) return {};
    const body = typeof value === "function" ? value() : value;
    const number = nextOperation();
    element("jog-operation").value = scope === "jog" ? (action === "acquire" ? "acquire" : "position")
      : action === "acquire" ? `${scope}/acquire` : scope === "gimbal" ? "gimbal/home" : "playback/submit";
    element("jog-number").value = number;
    const headers = sessionHeaders(current);
    if (body !== undefined) headers["Content-Type"] = "application/json";
    status.textContent = `Requesting ${action} · ${number}`;
    current.writing = call(`/api/control/${scope}/${action}/${number}`, {
      method: "POST", headers, body: JSON.stringify(body), signal: AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS),
    });
    try {
      const response = await current.writing;
      if (controlSession === current) {
        if (intended()) showJogOutcome(response, number);
        if (action !== "acquire" && response.status === 503) clearGrant(current);
      }
      return response.value;
    } finally {
      current.writing = undefined;
    }
  }

  function showJogOutcome(response, number) {
    const outcome = element("control-outcome");
    outcome.hidden = false;
    outcome.textContent = JSON.stringify(response.value, null, 2);
    const disposition = typeof response.value === "string"
      ? response.value : Object.keys(response.value)[0];
    status.textContent = `${response.value.detail ?? disposition} · ${number}`;
  }

  async function withJog(action) {
    const current = controlSession;
    if (!current || busy || !canControl()) return;
    busy = true;
    redrawControl();
    try {
      await action(current);
    } catch {
      status.textContent = "Control operation outcome unknown. Look up the original number.";
    } finally {
      busy = false;
      redrawControl();
    }
  }
  async function moveSlider() {
    let current;
    try {
      while (nextPosition) {
        const intent = nextPosition;
        nextPosition = undefined;
        const { joint, gimbal, epoch } = intent;
        current = intent.current ?? controlSession;
        if (!current) {
          const displayedMode = jointMode;
          const shown = jointLimit(displayedMode, joint);
          current = await openControl("joint");
          if (!current) {
            cancelSlider();
            return;
          }
          const confirmed = jointLimit(current, joint);
          const sameAxis = shown && confirmed && displayedMode.binding === current.binding
            && displayedMode.mode === current.mode && displayedMode.model_sha256 === current.model_sha256
            && shown.min_rad === confirmed.min_rad && shown.max_rad === confirmed.max_rad;
          const stillIntended = epoch === sliderEpoch && canControl();
          if (scope.value === "joint") showJointMode(current, sameAxis && stillIntended);
          if (!sameAxis || !stillIntended) {
            cancelSlider();
            if (controlSession === current) await closeControl(current);
            if (!sameAxis && scope.value === "joint") {
              status.textContent = "Motor range changed. Check the range and adjust again.";
            }
            return;
          }
        }
        const intended = () => controlSession === current && sliderEpoch === epoch
          && (gimbal ? headAxis === joint && Boolean(boundGimbal(current)) : selectedJoint === joint);
        if (!intended() || !canControl()) return;
        const takeAngle = () => {
          const latest = nextPosition ?? intent;
          nextPosition = undefined;
          return latest.angle;
        };
        if (gimbal) {
          const moved = await jog("body-joint", () => ({ [joint]: takeAngle() }), current, "gimbal", intended);
          if (!intended()) continue;
          if (!["Adopted", "AlreadySatisfied"].includes(moved.GimbalSubmitted?.adoption)) {
            sliderPaused = true;
            cancelSlider();
            return;
          }
          continue;
        }
        if (!current.jointEnabled) {
          if (!current.grant) {
            const acquired = await jog("acquire", joint, current, "jog", intended);
            if (!acquired.Granted || controlSession !== current) {
              sliderPaused = true;
              cancelSlider();
              return;
            }
            current.grant = String(acquired.Granted.grant);
            element("control-grant").value = current.grant;
          }
          const grant = current.grant;
          const held = await jog("hold", undefined, current, "jog", intended);
          if (!intended() || current.grant !== grant) return;
          const axis = held.Submitted?.axes[0];
          current.jointEnabled = axis?.joint === joint && ["Adopted", "AlreadySatisfied"].includes(axis?.adoption);
          if (!current.jointEnabled) {
            sliderPaused = true;
            cancelSlider();
            return;
          }
        }
        const moved = await jog("position", takeAngle, current, "jog", intended);
        const axis = moved.Submitted?.axes[0];
        if (axis?.joint !== joint || !["Adopted", "AlreadySatisfied"].includes(axis.adoption)) {
          if (axis && intended()) status.textContent = "The position was not adopted. Check the original operation.";
          sliderPaused = true;
          cancelSlider();
          return;
        }
      }
    } catch {
      cancelSlider();
      sliderPaused = true;
      status.textContent = "Control operation outcome unknown. Look up the original number.";
      if (current && controlSession === current) await closeControl(current).catch(() => {});
    }
  }
  gimbalAcquire.addEventListener("click", () => withJog(async (current) => {
    if (!current.grant) {
      const acquire = await jog("acquire", undefined, current, "gimbal");
      if (!acquire.Granted || controlSession !== current || !canControl()) return;
      current.grant = String(acquire.Granted.grant);
      current.gimbalGeneration = String(acquire.Granted.device_generation);
      element("control-grant").value = current.grant;
      current.gimbalEnabled = true;
    }
    const canBind = () => controlSession === current && canBindGimbal(current);
    if (canBind()) {
      current.gimbalBound = false;
      const bound = await jog("bind-body", undefined, current, "gimbal", canBind);
      if (canBind()) current.gimbalBound = bound.GimbalSubmitted?.adoption === "Adopted";
    }
  }));
  for (const action of gimbalActions) {
    element(`gimbal-${action}`).addEventListener("click", () => withJog(async (current) => {
      if (!current.gimbalEnabled) return;
      cancelSlider();
      current.gimbalBound = false;
      let value;
      if (action === "relative") {
        if (!gimbalYaw.reportValidity() || !gimbalPitch.reportValidity()) return;
        value = { yaw_deg: gimbalYaw.valueAsNumber, pitch_deg: gimbalPitch.valueAsNumber };
      }
      await jog(action, value, current, "gimbal");
    }));
  }
  teachingAcquire.addEventListener("click", () => withJog(async (current) => {
    if (!current.teaching) return;
    const acquire = await jog("acquire", undefined, current, current.scope);
    if (!acquire.Granted || controlSession !== current || !canControl()) return;
    current.grant = String(acquire.Granted.grant);
    element("control-grant").value = current.grant;
  }));
  element("playback-enable").addEventListener("click", () => withJog(async (current) => {
    const grant = current.grant;
    const held = await jog("hold", undefined, current, "playback");
    if (controlSession !== current || current.grant !== grant || !canControl()) return;
    const axes = held.Submitted?.axes;
    current.playbackEnabled = Boolean(axes?.length && axes.every((axis) =>
      ["Adopted", "AlreadySatisfied"].includes(axis.adoption)));
  }));
  element("jog-query").addEventListener("submit", async (event) => {
    event.preventDefault();
    const action = element("jog-operation").value;
    const number = element("jog-number").value;
    const current = controlSession;
    const grant = current?.grant;
    const matchesQuery = () => action === element("jog-operation").value
      && number === element("jog-number").value;
    try {
      const stillActive = await afterPulse(current);
      const route = action.split("/", 1)[0];
      const path = action.includes("/") ? action : `jog/${action}`;
      const lookupScope = action.includes("/") ? route : "joint";
      const response = await call(`/api/control/${path}/${number}`, {
        headers: stillActive && current?.scope === lookupScope
          ? sessionHeaders(current) : { "X-Control-Scope": lookupScope },
      });
      if (!matchesQuery()) return;
      updateGrant(current, grant, response.headers);
      showJogOutcome(response, number);
    } catch {
      if (matchesQuery()) status.textContent = "Could not look up the original control operation.";
    }
  });

  async function releaseCurrent(current) {
    current.releaseNumber ??= nextOperation();
    element("control-number").value = current.releaseNumber;
    element("control-grant").value = current.grant;
    const settled = await readRelease(true);
    if (!settled && current === controlSession && current.scope === "joint") await closeControl(current);
    return settled;
  }
  element("release-current").addEventListener("click", async () => {
    const current = controlSession;
    if (busy || jointChange || (!current && !sliderRun)) return;
    sliderPaused = true;
    cancelSlider();
    if (!current) return;
    jointChange = true;
    redrawControl();
    try {
      await sliderRun;
      if (current !== controlSession) return;
      const settled = !current.grant || await releaseCurrent(current);
      if (settled && current === controlSession && current.scope === "joint") {
        await closeControl(current, true);
      }
    } catch {
      if (current === controlSession && current.closing) {
        status.textContent = "Control session close is unconfirmed. Select Release control to check again.";
      }
    } finally {
      jointChange = undefined;
      updateJogRange();
      redrawControl();
    }
  });
  releaseForm.addEventListener("submit", async (event) => {
    event.preventDefault();
    const releasing = event.submitter === send;
    if (!releasing || !sliderRun) {
      await readRelease(releasing);
      return;
    }
    sliderPaused = true;
    jointChange = true;
    redrawControl();
    try {
      cancelSlider();
      await sliderRun;
      await readRelease(true);
    } finally {
      jointChange = undefined;
      redrawControl();
    }
  });
  async function readRelease(releasing) {
    const query = element("control-query");
    const number = element("control-number");
    const grant = element("control-grant");
    const outcome = element("control-outcome");
    const current = controlSession;
    const activeGrant = current?.grant;
    const requestedGrant = grant.value;
    const requestedNumber = number.value;
    const requestedScope = current?.scope ?? scope.value;
    const matchesQuery = () => scope.value === requestedScope && number.value === requestedNumber;
    if (releasing && !current) return;
    if (releasing && !requestedGrant) {
      status.textContent = "Enter the grant ID to release.";
      return;
    }
    const path = `/api/control/releases/${requestedNumber}`;
    busy = true;
    query.disabled = number.disabled = grant.disabled = true;
    redrawControl();
    outcome.hidden = true;
    status.textContent = releasing ? "Requesting grant release…" : "Looking up the original release…";
    try {
      const stillActive = await afterPulse(current);
      if (releasing && !stillActive) return;
      const pending = releasing
        ? consoleFetch(`${path}/${requestedGrant}`, {
            method: "POST", headers: sessionHeaders(current), signal: AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS),
          })
        : consoleFetch(path, { headers: stillActive && current
          ? sessionHeaders(current) : { "X-Control-Scope": requestedScope } });
      if (releasing) current.writing = pending;
      const reply = await pending;
      const original = await reply.text();
      if (!releasing && !matchesQuery()) return;
      if (reply.ok) {
        const closed = JSON.parse(original).Closed;
        let disposition = "Robot Control response";
        if (closed) disposition = closed.handed_back === true ? "Handback confirmed" : "Handback unconfirmed";
        outcome.textContent = original;
        outcome.hidden = false;
        status.textContent = `${disposition} · release ${requestedNumber}`;
        if (releasing && closed && activeGrant === requestedGrant && controlSession === current) {
          if (current?.teaching === "Capture" && closed.handed_back === true) {
            const recordingRelease = element("recording-release-number");
            if (recordingRelease) {
              recordingRelease.value = requestedNumber;
              recordingRelease.dispatchEvent(new Event("input"));
            }
          }
          if (current.scope === "joint" && closed.handed_back === true) {
            clearGrant(current);
          } else {
            await closeControl(current);
          }
          return closed.handed_back === true;
        } else {
          updateGrant(current, activeGrant, reply.headers);
        }
      } else {
        status.textContent = JSON.parse(original).detail;
      }
    } catch {
      if (releasing || matchesQuery()) {
        status.textContent = releasing
          ? "Release outcome unknown. Look up the original release number."
          : "Could not reach the console service.";
      }
    } finally {
      if (releasing) current.writing = undefined;
      busy = false;
      query.disabled = number.disabled = grant.disabled = false;
      redrawControl();
    }
    return false;
  }
  const descriptions = { joint: "Single motor", gimbal: "Gimbal", teaching: "Teaching capture", playback: "Playback" };
  const scopeLoadError = "Could not read configured control scopes.";
  async function loadControlScopes() {
    let retryLoad = true;
    try {
      const { status: code, value } = await call("/api/control/scopes", {
        signal: AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS),
      });
      retryLoad = code === 408 || code === 429 || code >= 500;
      if (code !== 200 || !Array.isArray(value)) throw Error(scopeLoadError);
      const selected = scope.value;
      scope.replaceChildren(...value.map((name) => new Option(descriptions[name], name)));
      if (value.includes(selected)) scope.value = selected;
      const recordingTeaching = element("recording-teaching");
      if (recordingTeaching) recordingTeaching.hidden = !value.includes("teaching");
      if (status.textContent === scopeLoadError) status.textContent = "";
      element("control").hidden = value.length === 0;
      redrawControl();
      if (scope.value === "joint") void loadJointMode();
    } catch {
      status.textContent = scopeLoadError;
      if (!consoleChanged && retryLoad) setTimeout(loadControlScopes, STARTUP_READ_RETRY_MS);
    }
  }
  void loadControlScopes();
}

const recorderForm = element("recorder-form");
if (recorderForm) {
  const recorderOrigin = document.querySelector('meta[name="recorder-origin"]').content;
  const id = element("recording-id");
  const state = element("recording-state");
  const summary = element("recording-summary");
  const receipt = element("recording-release-receipt");
  const releaseNumber = element("recording-release-number");
  let revision = 0;
  const clearRecording = () => {
    state.textContent = "";
    summary.hidden = receipt.hidden = true;
  };
  for (const input of [id, releaseNumber]) {
    input.addEventListener("input", () => {
      revision += 1;
      clearRecording();
    });
  }
  recorderForm.addEventListener("submit", async (event) => {
    event.preventDefault();
    const action = event.submitter?.id;
    const playback = action === "recording-playback";
    const teaching = playback || ["recording-teaching-save", "recording-playback-check"].includes(action);
    const method = {
      "recording-start": "POST", "recording-stop": "DELETE", "recording-inspect": "GET",
      "recording-teaching-save": "POST", "recording-playback-check": "GET", "recording-playback": "POST",
    }[action];
    if (!method) return;
    if (action === "recording-start" && !id.value) {
      id.value = (1n + (crypto.getRandomValues(new BigUint64Array(1))[0] >> 1n)).toString();
    }
    if (!id.value) {
      state.textContent = "Enter a recording ID.";
      return;
    }
    if (teaching && !releaseNumber.value) {
      state.textContent = "Enter the original teaching release number.";
      return;
    }
    const control = controlSession;
    if (playback && (!canControl() || control?.scope !== "playback" || !control.playbackEnabled)) return;
    const buttons = [...recorderForm.querySelectorAll("button")];
    buttons.forEach((button) => { button.disabled = true; });
    clearRecording();
    const request = ++revision;
    const requestedID = id.value;
    const requestedRelease = releaseNumber.value;
    const isCurrent = () => revision === request
      && id.value === requestedID && releaseNumber.value === requestedRelease
      && (!playback || control === controlSession);
    const operation = playback ? nextOperation() : undefined;
    if (playback) {
      element("jog-operation").value = "playback/submit";
      element("jog-number").value = operation;
      state.textContent = `Requesting Playback · ${operation}`;
    }
    try {
      const path = `${recorderOrigin}/api/recorder/${requestedID}`
        + (teaching ? `/teaching/${requestedRelease}` : "")
        + (playback ? `/playback/${operation}` : "");
      const headers = playback ? { "X-Control-Session": control.session } : undefined;
      const { status, value } = await call(path, { method, headers });
      if (!isCurrent()) return;
      if (status !== 200) {
        state.textContent = playback ? `${value.detail} · ${operation}` : value.detail;
        return;
      }
      if (playback && !Object.hasOwn(value, "recording")) {
        const disposition = typeof value === "string" ? value : Object.keys(value)[0];
        state.textContent = `Playback ${disposition} · ${operation}`;
        summary.textContent = JSON.stringify(value, null, 2);
        summary.hidden = false;
        return;
      }
      const recording = teaching ? value.recording : value;
      if (teaching) {
        receipt.textContent = JSON.stringify(value.release, null, 2);
        receipt.hidden = false;
        if (recording === null) {
          state.textContent = value.release?.Closed ? "Handback unconfirmed"
            : value.release === "Pending" ? "Waiting for handback"
            : "Original release does not confirm handback";
          return;
        }
      }
      if (recording.Archived) {
        state.textContent = "Recording saved";
        summary.textContent = JSON.stringify(recording.Archived, null, 2);
        summary.hidden = false;
      } else if (recording.PlaybackReady) {
        state.textContent = `Playback input verified · ${recording.PlaybackReady} waypoints`;
      } else {
        const labels = {
          Recording: "Recording", Stopping: "Saving recording", Absent: "Recording not found",
          Failed: "Recording has no sealed archive", Busy: "Another recording is active",
          AwaitingTeachingEnd: "Waiting for the provider teaching end",
        };
        state.textContent = recording.Rejected ?? labels[recording] ?? "Recorder response unavailable";
      }
    } catch {
      if (isCurrent()) state.textContent = playback
        ? `Playback outcome unknown. Look up operation ${operation}.`
        : "Could not contact the Recorder. Keep this recording ID.";
    } finally {
      buttons.forEach((button) => { button.disabled = false; });
    }
  });
}

function observationStatus(state, text) {
  const status = element("observation-status");
  status.dataset.state = state;
  if (status.textContent !== text) status.textContent = text;
}

function showMotorMeasurements(binding, position, ageUnknown = false) {
  const angleFor = (name, expected) => binding && binding === expected ? position(name) : undefined;
  const measured = (angle) => Number.isFinite(angle)
    ? `${formatMeasurement(angle, " rad")}${ageUnknown ? " · source age unknown" : ""}` : "—";
  if (jointMode?.joint_limits?.length) {
    const joint = element("jog-joint").value;
    const target = element("jog-position");
    const angle = angleFor(joint, jointMode.binding);
    const unset = element("jog-target").textContent === "—";
    const available = Number.isFinite(angle);
    element("jog-measured").textContent = unset && joint && !available
      ? "Waiting for feedback" : measured(angle);
    if (unset) {
      if (!available) {
        delete target.dataset.measuredStart;
      } else if (!target.matches(":active")) {
        target.value = angle;
        target.dataset.measuredStart = "true";
      }
    }
  }
}

function gimbalPitchReference(estimate) {
  if (!estimate) return undefined;
  // The original status layout omits the calibration reference.
  return {
    CalibrationAlignment: "calibration alignment",
    CommandCenter: "command center",
  }[estimate.pitch_reference ?? "CalibrationAlignment"];
}

let gimbalBodyExpiry;
function showGimbalPose(binding, frame, expires) {
  clearTimeout(gimbalBodyExpiry);
  const remaining = expires - performance.now();
  const body = remaining > 0 ? frame?.body_joints : undefined;
  if (body) gimbalBodyExpiry = setTimeout(() => showGimbalPose(binding, frame, expires), Math.ceil(remaining));
  const estimate = frame?.estimate;
  const pitchReference = gimbalPitchReference(estimate);
  const pitch = estimate && `Pitch ${formatMeasurement(estimate.pitch_deg, "°")}${pitchReference ? ` (${pitchReference})` : ""}`;
  element("observation-gimbal-pose").textContent = [
    estimate && `Yaw ${formatMeasurement(estimate.yaw_deg, "°")}`, pitch,
    body && `Roll ${formatMeasurement(body.roll_deg, "°")} · Roll rate ${formatMeasurement(body.roll_rate_deg_per_s, "°/s")}`,
    estimate && `Yaw rate ${formatMeasurement(estimate.yaw_rate_deg_per_s, "°/s")}`,
  ].filter(Boolean).join(" · ") || "Pose unavailable";
  showGimbalMeasurements(binding, !body && frame?.body_joints ? { ...frame, body_joints: undefined } : frame, expires);
}

function showObservations(value, requestedAt) {
  if (element("robot-canvas")?.dataset.pose !== "world") {
    const valid = value.connected && (value.feedback_fresh ?? value.feedback_recently_received);
    showMotorMeasurements(valid ? value.started?.binding : undefined,
      (joint) => value.feedback?.samples?.find(([, name]) => name === joint)?.[2]?.Measured?.position_rad,
      value.feedback_fresh !== true);
  }
  if (element("robot-canvas")) window.dispatchEvent(new CustomEvent("onboard-observations", { detail: value }));
  const inertialSource = element("body-inertial-source");
  if (inertialSource) {
    const sample = value.body_feedback;
    const vector = (values) => values?.map(part => formatMeasurement(part)).join(", ") ?? "—";
    element("body-motion-angular-velocity").textContent = vector(sample?.angular_velocity_rad_per_s);
    element("body-motion-gravity").textContent = vector(sample?.projected_gravity);
    inertialSource.textContent = sample
      ? `Robot Control · ${value.started.binding} · sample ${sample.last_observed_at.ns} source ns`
      : `Robot Control · ${value.connected ? "No current body feedback" : "Disconnected"}`;
  }
  const gimbalPanel = element("observation-gimbal");
  const dedicated = gimbalPanel.dataset.configured === "true";
  const gimbalSource = dedicated ? value.gimbal_observation : value;
  const gimbal = gimbalSource?.gimbal;
  gimbalPanel.hidden = !dedicated && !gimbal;
  const badge = element("gimbal-feed-status");
  badge.textContent = gimbal
    ? (gimbalSource.gimbal_recently_received ? "Recently received" : "Previous sample")
    : (gimbalSource?.connected ? "Waiting for feedback" : "Disconnected");
  badge.dataset.state = gimbal && gimbalSource.gimbal_recently_received && !gimbal.fault ? "available"
    : gimbal || !gimbalSource?.connected ? "stale" : "checking";
  element("observation-gimbal-state").textContent = gimbal
    ? `${badge.textContent} · State ${gimbal.state} · Calibration mask ${gimbal.calibrated_mask} · Fault ${gimbal.fault} · Active axis ${gimbal.active_axis}`
    : "";
  const validGimbal = gimbalSource?.gimbal_recently_received && !gimbal?.fault && gimbal;
  const expires = requestedAt + (validGimbal?.body_joints_valid_for_ms ?? 0);
  showGimbalPose(gimbalSource?.started?.binding, validGimbal, expires);
  element("observation-gimbal-source").textContent = gimbal
    ? `${gimbalSource.started.binding} · Frame ${gimbal.device_frame_sequence} · ${gimbal.observed_at.boot} · ${gimbal.observed_at.ns} source ns`
    : "";
  if (!value.connected) {
    observationStatus("stale", "Disconnected · coverage unknown");
    element("observation-count").textContent = "";
    element("observation-details").hidden = true;
    element("observation-joints").replaceChildren();
    element("observation-receipt-field").hidden = true;
    element("observation-receipt").textContent = "";
    return;
  }
  const { started, feedback, receipt, last_gap } = value;
  if (value.feedback_fresh === true) observationStatus("available", "Live");
  else if (value.feedback_fresh === false) observationStatus("stale", "Stale · previous sample");
  else if (feedback && !value.feedback_recently_received) observationStatus("stale", "Previous sample · source age unavailable");
  else observationStatus("checking", feedback ? "Connected · sample age unavailable" : "Connected · waiting for feedback");
  element("observation-binding").textContent = started.binding;
  element("observation-boot").textContent = started.started_at.boot;
  element("observation-generation").textContent = feedback?.transaction?.generation ?? "—";
  element("observation-time").textContent = feedback?.finished_at.ns ?? "—";
  element("observation-gap-field").hidden = !last_gap;
  element("observation-gap").textContent = last_gap?.join("–") ?? "";
  element("observation-details").hidden = false;
  const samples = feedback?.samples ?? [];
  const measuredCount = samples.filter(([, , reading]) => reading.Measured).length;
  const unsampled = samples.filter(([, , reading]) => reading.Fault?.kind === "NotSampled").length;
  const alarms = samples.filter(([, , reading]) => reading.Measured?.alarm).length;
  element("observation-count").textContent = feedback
    ? [`${measuredCount} measured`, unsampled && `${unsampled} not sampled`,
      samples.length > measuredCount + unsampled && `${samples.length - measuredCount - unsampled} faults`,
      alarms && `${alarms} alarms`].filter(Boolean).join(" · ") : "";
  const joints = samples.map(([axis, joint, reading]) => {
    const row = document.createElement("li");
    const measured = reading.Measured;
    const facts = measured ? [
      measured.position_rad == null ? "Position unavailable" : formatMeasurement(measured.position_rad, " rad"),
      measured.velocity_rad_per_s == null ? "Velocity unavailable" : formatMeasurement(measured.velocity_rad_per_s, " rad/s"),
      measured.torque_enabled ? "Torque on" : "Torque off",
      measured.alarm ? "Alarm active" : "No alarm",
    ] : [reading.Fault.kind, reading.Fault.detail];
    row.textContent = [joint ?? axis, ...facts].join(" · ");
    return row;
  });
  element("observation-joints").replaceChildren(...joints);
  element("observation-receipt-field").hidden = !receipt;
  element("observation-receipt").textContent = receipt ? JSON.stringify(receipt, null, 2) : "";
}

async function checkObservations() {
  const requestedAt = performance.now();
  try {
    const { status, value } = await call("/api/control/observations", { signal: AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS) });
    showObservations(status === 200 ? value : {}, requestedAt);
  } catch {
    showObservations({}, requestedAt);
  } finally {
    setTimeout(checkObservations, FEEDBACK_REFRESH_MS);
  }
}

function lookupChanged() {
  element("lookup-error").hidden = true;
  markStale();
}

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
if (document.body.dataset.taskConfigured === "true") {
  void walkReady.then(checkRuntime);
  if (updateWalkActions) document.addEventListener("visibilitychange", checkRuntime);
}
if (element("observations")) void checkObservations();

function showPreviewState(status, text, state) {
  status.dataset.state = state;
  if (status.textContent !== text) status.textContent = text;
  status.hidden = !text;
}

for (const source of document.querySelectorAll("[data-preview-origin]")) {
  const panel = source.dataset.previewPanel ? element(source.dataset.previewPanel) : source;
  const mirroredStatus = panel !== source ? element("camera-source-status") : undefined;
  let worker;
  const cameraToggle = panel.querySelector("button");
  const status = panel.querySelector('[role="status"]');
  const sample = source.querySelector('[id$="-sample"]');
  const origin = source.dataset.previewOrigin;
  function showEnabled(enabled) {
    if (mirroredStatus) cameraToggle.setAttribute("aria-pressed", String(enabled));
    else cameraToggle.textContent = enabled ? "Stop preview" : "Start preview";
  }
  function showState(text, state) {
    showPreviewState(status, text, state);
    const sourceStatus = text || "Stopped";
    if (mirroredStatus && mirroredStatus.textContent !== sourceStatus) mirroredStatus.textContent = sourceStatus;
  }
  function stopPreview(text = mirroredStatus ? "" : "Stopped", state = "checking") {
    if (worker) {
      worker.terminate();
      worker = undefined;
      const canvas = panel.querySelector("canvas");
      const next = canvas.cloneNode(false);
      next.hidden = true;
      canvas.replaceWith(next);
    }
    if (sample) {
      sample.hidden = true;
      sample.textContent = "";
    }
    showState(text, state);
    showEnabled(false);
  }
  if (mirroredStatus) {
    stopMainCamera = stopPreview;
    sampleRobotCamera = (previousFrame, signal) => {
      if (!worker || panel.querySelector("canvas").hidden || signal.aborted) return;
      return new Promise(resolve => {
        const { port1, port2 } = new MessageChannel();
        const finish = (image) => {
          signal.removeEventListener("abort", abort);
          port1.close();
          resolve(image);
        };
        const abort = () => finish();
        signal.addEventListener("abort", abort, { once: true });
        port1.onmessage = ({ data }) => finish(data);
        worker.postMessage({ previousFrame, reply: port2 }, [port2]);
      });
    };
  }
  cameraToggle.addEventListener("click", () => {
    if (consoleChanged) {
      stopPreview("Reload this tab to view the camera.", "unavailable");
      return;
    }
    if (worker) {
      stopPreview();
      return;
    }
    const canvas = panel.querySelector("canvas");
    try {
      worker = new Worker("/camera-worker.js");
      const current = worker;
      worker.onerror = () => {
        if (worker === current) stopPreview("Camera display is unavailable.", "unavailable");
      };
      const surface = canvas.transferControlToOffscreen();
      worker.onmessage = ({ data }) => {
        if (worker !== current) return;
        if (data.consoleChanged) {
          stopPreview("Reload this tab to view the camera.", "unavailable");
          showConsoleRestart();
          return;
        }
        canvas.hidden = data.sequence == null;
        showState(canvas.hidden ? "No current frame" : "Live", canvas.hidden ? "stale" : "available");
        if (sample) {
          sample.hidden = canvas.hidden;
          sample.textContent = canvas.hidden ? "" : `Frame ${data.sequence} · received ${data.received} ns · ${data.width} × ${data.height} · binding ${data.binding}`;
        }
      };
      worker.postMessage({ canvas: surface, consoleInstance, mediaOrigin: origin }, [surface]);
      showState("Connecting", "checking");
      showEnabled(true);
    } catch {
      stopPreview("Camera display is unavailable.", "unavailable");
    }
  });
}

const localCamera = element("camera-local");
if (localCamera) {
  const permissionTimeoutMs = 15_000;
  const toggle = element("laptop-camera-toggle");
  const status = element("laptop-camera-status");
  let preview;
  stopMainCamera = (text = "", state = "checking") => {
    const previous = preview;
    preview = undefined;
    clearTimeout(previous?.timer);
    localCamera.srcObject = null;
    localCamera.hidden = true;
    previous?.stream?.getTracks().forEach(track => track.stop());
    toggle.setAttribute("aria-pressed", "false");
    showPreviewState(status, text, state);
  };
  toggle.addEventListener("click", async () => {
    if (preview || consoleChanged) {
      if (consoleChanged) stopMainCamera("Reload this tab to view the camera.", "unavailable");
      else stopMainCamera();
      return;
    }
    if (!navigator.mediaDevices?.getUserMedia) {
      stopMainCamera("Camera access is unavailable in this browser.", "unavailable");
      return;
    }
    const current = {};
    preview = current;
    toggle.setAttribute("aria-pressed", "true");
    showPreviewState(status, "Allow camera access in your browser…", "checking");
    current.timer = setTimeout(() => {
      if (preview === current) stopMainCamera("Camera permission timed out. Check your browser settings and try again.", "unavailable");
    }, permissionTimeoutMs);
    try {
      const stream = await navigator.mediaDevices.getUserMedia({ video: true, audio: false });
      if (preview !== current) {
        stream.getTracks().forEach(track => track.stop());
        return;
      }
      clearTimeout(current.timer);
      current.stream = stream;
      const [track] = stream.getVideoTracks();
      if (track?.readyState !== "live") throw Error("No usable video track");
      track.addEventListener("ended", () => {
        if (preview === current) stopMainCamera("This computer’s camera disconnected.", "unavailable");
      }, { once: true });
      localCamera.srcObject = stream;
      showPreviewState(status, "Starting camera video…", "checking");
      current.timer = setTimeout(() => {
        if (preview === current) stopMainCamera("Camera video did not start. Try starting the preview again.", "unavailable");
      }, BROWSER_READ_TIMEOUT_MS);
      await localCamera.play();
      if (preview !== current) return;
      clearTimeout(current.timer);
      localCamera.hidden = false;
      showPreviewState(status, "Live", "available");
    } catch (error) {
      if (preview !== current) return;
      const text = error.name === "NotAllowedError" ? "Camera access was denied." : "This computer’s camera is unavailable.";
      stopMainCamera(text, "unavailable");
    }
  });
}
window.addEventListener("pagehide", () => stopMainCamera?.());

for (const panel of document.querySelectorAll("[data-tactile-origin]")) {
  const status = panel.querySelector('[role="status"]');
  const source = panel.querySelector(".tactile-source");
  const reading = panel.querySelector(".tactile-reading");
  const samples = panel.querySelector("ul");
  const sampleDetails = panel.querySelector(".sensor-sample");
  const address = panel.dataset.tactileOrigin;
  const displayPoints = new Map(Object.entries(JSON.parse(panel.dataset.tactilePoints))
    .map(([index, point]) => [Number(index), point]));
  const mask = (value) => `0x${value.toString(16).padStart(4, "0")}`;
  const refresh = async () => {
    try {
      const { status: code, value } = await call(`${address}/api/tactile`, { signal: AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS) });
      if (code !== 200) throw new Error("No current tactile reading");
      const { source: identity, sample } = value;
      let rows;
      if (identity.kind === "pressure") {
        const revision = identity.configuration.calibration_revision;
        const voltage = formatMeasurement(sample.mv, " mV");
        const force = sample.newtons == null ? undefined : formatMeasurement(sample.newtons, " N");
        reading.textContent = force ?? voltage;
        rows = [
          `Raw ${sample.raw} counts · Scale ${formatMeasurement(sample.mv_per_count, " mV / count")}`,
          voltage,
          force ?? "Force unavailable",
          revision == null ? "Calibration unavailable" : `Calibration ${revision}`,
          `Read ${sample.read_start_ns}–${sample.read_end_ns} source ns`,
        ];
      } else {
        const state = sample.pressed_mask == null ? "Contact state unknown" : `Contact mask ${mask(sample.pressed_mask)}`;
        reading.textContent = state;
        const strength = sample.strength;
        const keyCodes = identity.configuration.key_codes;
        const electrodes = displayPoints.size ? displayPoints
          : new Map(keyCodes.map((_, index) => [index, `Electrode ${index}`]));
        rows = [
          state,
          sample.lost_events ? "Contact events lost" : "Contact events available",
          `Observed at ${sample.observed_ns} source ns`,
          ...Array.from(electrodes, ([index, point]) => {
            const contact = sample.pressed_mask == null ? "unknown" : (sample.pressed_mask & (1 << index) ? "pressed" : "released");
            const force = strength.state === "present" ? ` · Strength ${strength.raw[index]} raw` : "";
            return `${point} · Index ${index} · Key ${keyCodes[index]} · ${contact}${force}`;
          }),
          ...sample.changes.filter((change) => electrodes.has(change.electrode)).map((change) =>
            `${electrodes.get(change.electrode)} ${change.pressed ? "pressed" : "released"} · evdev ${change.raw_evdev_ns} ns`),
        ];
        if (strength.state === "present") {
          rows.push(`Strength sample at ${strength.observed_ns} source ns`);
          rows.push(`Status ${mask(strength.touch_mask)} · Out of range ${mask(strength.out_of_range_mask)} · Over-current ${strength.over_current ? "reported" : "clear"}`);
        } else {
          rows.push(strength.state === "read_failed" ? "Strength read failed" : "Strength unavailable");
        }
      }
      source.textContent = `${identity.stream} · I²C ${identity.bus}:${mask(identity.address)} · ${identity.binding}`;
      source.hidden = false;
      reading.hidden = false;
      sampleDetails.hidden = false;
      samples.replaceChildren(...rows.map((text) => {
        const item = document.createElement("li");
        item.textContent = text;
        return item;
      }));
      const degraded = identity.kind === "touch" && (sample.lost_events || sample.pressed_mask == null
        || sample.strength.state === "read_failed" || sample.strength.over_current || sample.strength.out_of_range_mask);
      status.dataset.state = degraded ? "stale" : "available";
      status.textContent = degraded ? "Partial reading" : "Current";
    } catch {
      status.dataset.state = "stale";
      status.textContent = "Unavailable";
      source.hidden = true;
      reading.hidden = true;
      sampleDetails.hidden = true;
      samples.replaceChildren();
    } finally {
      setTimeout(refresh, FEEDBACK_REFRESH_MS);
    }
  };
  void refresh();
}
