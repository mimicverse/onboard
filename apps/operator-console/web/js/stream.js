/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

import {
  BROWSER_READ_TIMEOUT_MS,
  consumeNdjsonStream,
  isConsoleChanged,
  onConsoleRestart,
} from "./api.js";

/**
 * Compute a client-clock expiry timestamp anchored to the causal server monotonic clock
 * when available, so delayed frames never gain extra TTL.
 */
export function anchoredExpiryMs(validForMs, serverMonotonicMs, clockOffset, anchorAt) {
  if (!Number.isFinite(validForMs) || validForMs <= 0) return -Infinity;
  const relativeExpiry = anchorAt + validForMs;
  if (Number.isFinite(serverMonotonicMs) && Number.isFinite(clockOffset)) {
    return Math.min(clockOffset + serverMonotonicMs + validForMs, relativeExpiry);
  }
  return relativeExpiry;
}

/**
 * Resolve an absolute server monotonic validity deadline (`validUntilMs`) into a client
 * `performance.now()` deadline strictly requiring a causal clock offset.
 */
export function resolveClientDeadlineMs({
  validUntilMs,
  clockOffset,
  receivedAt,
  maxHorizonMs = 5000,
}) {
  if (Number.isFinite(validUntilMs) && Number.isFinite(clockOffset)) {
    const absDeadline = clockOffset + validUntilMs;
    return Number.isFinite(receivedAt)
      ? Math.min(absDeadline, receivedAt + maxHorizonMs)
      : absDeadline;
  }
  return null;
}

/**
 * Shared `/api/control/observations/stream` NDJSON connection driver with visibility-aware
 * suspension, abortable reconnect backoff, and saturated-stream fallback hooks.
 */
export function createObservationStream({
  url = "/api/control/observations/stream",
  timeoutMs = BROWSER_READ_TIMEOUT_MS,
  backoffMinMs = 250,
  backoffMaxMs = 3000,
  onFrame,
  onSaturated,
  onEof,
  onError,
  onUnavailable,
  onConsoleChanged,
}) {
  let controller;
  let stopped = false;
  let running = false;
  let connectionId = 0;
  let unsubscribeRestart;
  let notifiedConsoleChange = false;

  const waitRetry = (ms) => new Promise((resolve) => setTimeout(resolve, ms));

  function notifyConsoleChanged() {
    if (stopped || notifiedConsoleChange) return;
    notifiedConsoleChange = true;
    onConsoleChanged?.();
  }

  function abortCurrent() {
    if (!controller) return;
    const active = controller;
    controller = undefined;
    active.abort();
  }

  async function run() {
    if (running || stopped) return;
    running = true;
    let backoffMs = backoffMinMs;
    try {
      while (!stopped && !isConsoleChanged()) {
        if (document.hidden) {
          await new Promise((resolve) => {
            document.addEventListener("visibilitychange", resolve, { once: true });
          });
          continue;
        }
        const active = new AbortController();
        controller = active;
        const id = ++connectionId;
        try {
          const outcome = await consumeNdjsonStream(url, {
            controller: active,
            timeoutMs,
            onFrame: (frame, receivedAt, meta) => {
              if (stopped || document.hidden || isConsoleChanged() || id !== connectionId) return;
              backoffMs = backoffMinMs;
              onFrame(frame, receivedAt, meta, id);
            },
          });
          if (stopped || isConsoleChanged()) break;
          if (outcome === "unavailable") {
            onUnavailable?.(id);
            return;
          }
          if (outcome === "saturated") {
            backoffMs = backoffMinMs;
            const delay = await onSaturated?.(id);
            if (!stopped && !document.hidden && !isConsoleChanged()) {
              await waitRetry(Number.isFinite(delay) ? delay : backoffMinMs);
            }
            continue;
          }
          if (!document.hidden && id === connectionId) {
            onEof?.(id);
          }
          if (!stopped && !document.hidden && !isConsoleChanged()) {
            await waitRetry(backoffMs);
            backoffMs = Math.min(backoffMaxMs, backoffMs * 2);
          }
        } catch {
          if (!stopped && !document.hidden && id === connectionId) {
            onError?.(id);
          }
          if (!stopped && !document.hidden && !isConsoleChanged()) {
            await waitRetry(backoffMs);
            backoffMs = Math.min(backoffMaxMs, backoffMs * 2);
          }
        } finally {
          if (controller === active) controller = undefined;
        }
      }
      if (isConsoleChanged() && !stopped) {
        notifyConsoleChanged();
      }
    } finally {
      running = false;
    }
  }

  return {
    start() {
      stopped = false;
      notifiedConsoleChange = false;
      unsubscribeRestart ??= onConsoleRestart(() => {
        ++connectionId;
        abortCurrent();
        notifyConsoleChanged();
      });
      if (isConsoleChanged()) {
        notifyConsoleChanged();
        return;
      }
      void run();
    },
    suspend() {
      ++connectionId;
      abortCurrent();
    },
    stop() {
      stopped = true;
      unsubscribeRestart?.();
      unsubscribeRestart = undefined;
      ++connectionId;
      abortCurrent();
    },
    currentConnectionId: () => connectionId,
  };
}
