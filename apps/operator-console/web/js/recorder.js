/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

import {
  BROWSER_READ_TIMEOUT_MS,
  call,
  canControl,
  element,
  nextOperation,
} from "./api.js";
import { services } from "./bus.js";

const RECORDING_LABELS = {
  Recording: "Recording",
  Stopping: "Saving recording",
  Absent: "Recording not found",
  Failed: "Recording has no sealed archive",
  Busy: "Another recording is active",
  AwaitingTeachingEnd: "Waiting for the provider teaching end",
};

const ACTION_METHODS = {
  "recording-start": "POST",
  "recording-stop": "DELETE",
  "recording-inspect": "GET",
  "recording-teaching-save": "POST",
  "recording-playback-check": "GET",
  "recording-playback": "POST",
};

export function initRecorder() {
  const recorderForm = element("recorder-form");
  if (!recorderForm) return;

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
    const teaching =
      playback || ["recording-teaching-save", "recording-playback-check"].includes(action);
    const method = ACTION_METHODS[action];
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
    const control = services.getControlSession();
    if (
      playback &&
      (!canControl() ||
        control?.scope !== "playback" ||
        !control.playbackEnabled ||
        control.closing ||
        control.settlementPending)
    ) {
      return;
    }
    const buttons = [...recorderForm.querySelectorAll("button")];
    buttons.forEach((button) => {
      button.disabled = true;
    });
    clearRecording();
    const request = ++revision;
    const requestedID = id.value;
    const requestedRelease = releaseNumber.value;
    const isCurrent = () =>
      revision === request &&
      id.value === requestedID &&
      releaseNumber.value === requestedRelease &&
      (!playback || control === services.getControlSession());
    const operation = playback ? nextOperation() : undefined;
    if (playback) {
      element("jog-operation").value = "playback/submit";
      element("jog-number").value = operation;
      state.textContent = `Requesting Playback · ${operation}`;
    }
    try {
      const path =
        `/api/recorder/${requestedID}` +
        (teaching ? `/teaching/${requestedRelease}` : "") +
        (playback ? `/playback/${operation}` : "");
      const headers = playback ? { "X-Control-Session": control.session } : undefined;
      const { status, value } = await call(path, {
        method,
        headers,
        signal: AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS),
      });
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
          state.textContent = value.release?.Closed
            ? "Handback unconfirmed"
            : value.release === "Pending"
              ? "Waiting for handback"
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
        state.textContent =
          recording.Rejected ?? RECORDING_LABELS[recording] ?? "Recorder response unavailable";
      }
    } catch {
      if (isCurrent()) {
        state.textContent = playback
          ? `Playback outcome unknown. Look up operation ${operation}.`
          : "Could not contact the Recorder. Keep this recording ID.";
      }
    } finally {
      buttons.forEach((button) => {
        button.disabled = false;
      });
    }
  });
}
