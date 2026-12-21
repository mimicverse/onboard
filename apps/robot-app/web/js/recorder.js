/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

/**
 * In-process non-blocking `v0.6.0` MCAP Recorder & Offline-Validated Playback UI.
 */

import { API_ROUTES, postJson, startPlayback } from "./api.js";
import { element, formatApiError, getSnapshotPermissions, setStatusBanner, setText } from "./dom.js";
import { isMediaPatchPending, patchMediaStream } from "./media.js";
import { onStateSnapshot } from "./stream.js";

function collectRecorderDom() {
  return {
    startBtn: element("recording-start"),
    stopBtn: element("recording-stop"),
    inspectBtn: element("recording-inspect"),
    prepareBtn: element("recording-playback-check"),
    playBtn: element("recording-playback"),
    releaseBtn: element("recording-release"),
    idInput: element("recording-id"),
    schemaEl: element("recorder-schema"),
    tracksSummaryEl: element("recorder-tracks-summary"),
    tracksListEl: element("recorder-tracks-list"),
    stateEl: element("recording-state"),
    summaryEl: element("recording-summary"),
  };
}

function buildTrackOptionRow(track, state, updateTracksSummary, setRecState) {
  if (track.required || track.enabled) state.selectedTracks.add(track.id);
  const label = document.createElement("label");
  label.className = "track-option";
  const cb = document.createElement("input");
  cb.type = "checkbox";
  cb.dataset.trackId = track.id;
  cb.checked = track.required || state.selectedTracks.has(track.id);
  cb.disabled = Boolean(track.required) || !track.available || state.recActive;
  cb.addEventListener("change", async () => {
    if (cb.checked) state.selectedTracks.add(track.id);
    else state.selectedTracks.delete(track.id);
    updateTracksSummary();
    if (track.stream_toggle === "recorder") {
      const res = await patchMediaStream({ recorder: cb.checked });
      if (!res.ok) {
        cb.checked = !cb.checked;
        if (cb.checked) state.selectedTracks.add(track.id);
        else state.selectedTracks.delete(track.id);
        updateTracksSummary();
        setRecState(formatApiError(res.data, "Could not change camera track"), "error");
      }
    }
  });
  const copy = document.createElement("span");
  copy.className = "track-option-copy";
  const strong = document.createElement("strong");
  strong.textContent = track.required ? `${track.label} (required)` : track.label;
  const small = document.createElement("small");
  small.textContent = !track.available ? "Unavailable on current host" : track.detail || track.topic;
  copy.append(strong, small);
  label.append(cb, copy);
  return label;
}

function syncTracksChecklistDom(dom, state, tracks, updateTracksSummary, setRecState) {
  if (!dom.tracksListEl) return;
  const nextKey = tracks.map((t) => `${t.id}:${t.required}:${t.available}`).join("|");
  if (nextKey !== state.tracksKey) {
    state.tracksKey = nextKey;
    dom.tracksListEl.innerHTML = "";
    for (const track of tracks) {
      dom.tracksListEl.appendChild(buildTrackOptionRow(track, state, updateTracksSummary, setRecState));
    }
  } else {
    for (const track of tracks) {
      const cb = dom.tracksListEl.querySelector(`input[data-track-id="${track.id}"]`);
      if (!cb) continue;
      if (track.required) {
        cb.checked = true;
        cb.disabled = true;
      } else {
        if (track.stream_toggle === "recorder" && !isMediaPatchPending()) {
          cb.checked = Boolean(track.enabled);
          if (cb.checked) state.selectedTracks.add(track.id);
          else state.selectedTracks.delete(track.id);
        }
        cb.disabled = !track.available || state.recActive;
      }
    }
  }
  updateTracksSummary();
}

function bindRecorderActionEvents(dom, state, setRecState, clearPreparedPlayback) {
  dom.idInput?.addEventListener("input", clearPreparedPlayback);
  dom.idInput?.addEventListener("change", clearPreparedPlayback);

  dom.startBtn?.addEventListener("click", async (e) => {
    e.preventDefault();
    clearPreparedPlayback();
    const tracks = state.lastTracksSpec
      .filter((t) => t.required || (t.available && state.selectedTracks.has(t.id)))
      .map((t) => t.id);
    const payload = { session_id: dom.idInput?.value?.trim() || null };
    if (tracks.length > 0) payload.tracks = tracks;
    const res = await postJson(API_ROUTES.RECORDER_START, payload);
    if (res.ok && res.data?.session_id) {
      if (dom.idInput) {
        dom.idInput.value = String(res.data.session_id);
        // P0-07: Overwriting the recording input invalidates any prepared playback handle.
        clearPreparedPlayback();
      }
      state.activeSessionId = String(res.data.session_id);
      state.activeSessionTorqueOffAtStart =
        typeof res.data.torque_off_at_start === "boolean" ? res.data.torque_off_at_start : null;
    }
    const sidSuffix = res.data?.session_id ? ` ${res.data.session_id}` : "";
    if (res.ok && res.data?.torque_off_at_start === false) {
      setRecState(
        `Recording${sidSuffix} · Torque active (no playback proof)`,
        "warn",
      );
    } else {
      setRecState(
        res.ok ? `Recording${sidSuffix}` : formatApiError(res.data, "Recorder start rejected"),
        res.ok ? "info" : "error",
      );
    }
  });

  dom.stopBtn?.addEventListener("click", async (e) => {
    e.preventDefault();
    clearPreparedPlayback();
    const res = await postJson(API_ROUTES.RECORDER_STOP, {});
    if (res.ok) {
      state.activeSessionId = null;
      state.activeSessionTorqueOffAtStart = null;
    }
    setRecState(
      res.ok ? "Recording saved" : formatApiError(res.data, "Recorder stop failed"),
      res.ok ? "info" : "error",
    );
    if (dom.summaryEl && res.data) {
      dom.summaryEl.hidden = false;
      setText(dom.summaryEl, JSON.stringify(res.data, null, 2));
    }
  });

  dom.inspectBtn?.addEventListener("click", async (e) => {
    e.preventDefault();
    const res = await postJson(API_ROUTES.RECORDER_INSPECT, { session_id: dom.idInput?.value?.trim() || "" });
    if (dom.summaryEl) {
      dom.summaryEl.hidden = false;
      setText(dom.summaryEl, JSON.stringify(res.data, null, 2));
    }
    setRecState(
      res.ok ? "MCAP archive valid" : formatApiError(res.data, "MCAP archive invalid"),
      res.ok ? "info" : "error",
    );
  });

  dom.prepareBtn?.addEventListener("click", async (e) => {
    e.preventDefault();
    const requestedId = dom.idInput?.value?.trim() || "";
    const mySeq = ++state.prepareSeq;
    const res = await postJson(API_ROUTES.RECORDER_PREPARE_PLAYBACK, { session_id: requestedId });
    const currentId = dom.idInput?.value?.trim() || "";
    // P0-07: Discard late PreparePlayback responses if selection changed or state invalidated.
    if (mySeq !== state.prepareSeq || currentId !== requestedId) {
      return;
    }
    const handleId = res.data?.handle_id;
    const bootId = typeof res.data?.boot_id === "string" ? res.data.boot_id : "";
    const trajectoryDigest = typeof res.data?.trajectory_digest === "string" ? res.data.trajectory_digest : "";
    if (state.lastBootId && bootId && bootId !== state.lastBootId) {
      clearPreparedPlayback();
      return;
    }
    if (res.ok && handleId && bootId && trajectoryDigest) {
      state.preparedPlayback = { handleId, bootId, trajectoryDigest, sessionId: requestedId };
      if (dom.playBtn) {
        dom.playBtn.hidden = false;
        dom.playBtn.disabled = state.readOnly;
      }
      setRecState(`Playback ready (${handleId})`, "info");
    } else {
      clearPreparedPlayback();
      setRecState(formatApiError(res.data, "Preflight failed"), "error");
    }
  });

  dom.playBtn?.addEventListener("click", async (e) => {
    e.preventDefault();
    const prepared = state.preparedPlayback;
    if (!prepared || state.readOnly) return;
    const currentId = dom.idInput?.value?.trim() || "";
    // P0-07: Re-verify the prepared playback session still matches the selected input right before Play.
    if (prepared.sessionId !== currentId) {
      clearPreparedPlayback();
      setRecState("Recording selection changed · Prepare playback again", "warn");
      return;
    }
    const res = await startPlayback(prepared);
    if (!res.ok) {
      if (res.status === 409) clearPreparedPlayback();
      setRecState(formatApiError(res.data, "Playback rejected"), "error");
      return;
    }
    setRecState(`Playback started (${prepared.handleId})`, "info");
  });

  dom.releaseBtn?.addEventListener("click", async () => {
    const res = await postJson(API_ROUTES.CONTROL_RELEASE, {});
    if (!res.ok) {
      setRecState(formatApiError(res.data, "Release torque failed"), "error");
      return;
    }
    const confirmed = res.data?.stop_confirmed === true || res.data?.status === "stopped";
    setRecState(
      confirmed ? "Playback stopped · Torque released" : "Release requested · Waiting for torque off",
      confirmed ? "info" : "warn",
    );
  });
}

export function initRecorderPanel() {
  const dom = collectRecorderDom();
  const state = {
    preparedPlayback: null,
    prepareSeq: 0,
    readOnly: false,
    lastBootId: null,
    activeSessionId: null,
    activeSessionTorqueOffAtStart: null,
    lastTracksSpec: [],
    tracksKey: "",
    selectedTracks: new Set(),
    recActive: false,
  };

  const setRecState = (msg, tone = "info") => setStatusBanner(dom.stateEl, msg, tone);

  function clearPreparedPlayback() {
    state.prepareSeq += 1;
    state.preparedPlayback = null;
    if (dom.playBtn) {
      dom.playBtn.hidden = true;
      dom.playBtn.disabled = state.readOnly;
    }
  }

  function updateTracksSummary() {
    if (!dom.tracksSummaryEl) return;
    const total = state.lastTracksSpec.length;
    if (!total) {
      setText(dom.tracksSummaryEl, "Tracks ▾");
      return;
    }
    let count = 0;
    for (const track of state.lastTracksSpec) {
      if (track.required || state.selectedTracks.has(track.id)) count += 1;
    }
    setText(dom.tracksSummaryEl, `Tracks (${count}/${total}) ▾`);
  }

  bindRecorderActionEvents(dom, state, setRecState, clearPreparedPlayback);

  onStateSnapshot((snap) => {
    const perms = getSnapshotPermissions(snap);
    state.readOnly = Boolean(perms.readOnly);
    if (dom.playBtn) {
      dom.playBtn.disabled = state.readOnly;
    }
    const disconnected = snap.sse_disconnected === true || snap.core_connected === false;
    const liveBootId = typeof snap.boot_id === "string" && snap.boot_id ? snap.boot_id : null;
    if (
      disconnected ||
      (liveBootId && state.lastBootId && liveBootId !== state.lastBootId) ||
      (liveBootId && state.preparedPlayback && state.preparedPlayback.bootId !== liveBootId)
    ) {
      clearPreparedPlayback();
    }
    if (liveBootId) state.lastBootId = liveBootId;

    if (dom.releaseBtn) dom.releaseBtn.hidden = snap.motion_mode !== "playback";
    const rec = snap.recorder;
    if (!rec) return;
    state.recActive = Boolean(rec.active);
    if (dom.schemaEl && rec.schema_version) setText(dom.schemaEl, String(rec.schema_version));
    if (Array.isArray(rec.tracks)) {
      state.lastTracksSpec = rec.tracks;
      syncTracksChecklistDom(dom, state, rec.tracks, updateTracksSummary, setRecState);
    }
    if (rec.active) {
      if (rec.session_id && state.activeSessionId !== rec.session_id) {
        state.activeSessionId = String(rec.session_id);
        state.activeSessionTorqueOffAtStart =
          typeof rec.torque_off_at_start === "boolean" ? rec.torque_off_at_start : null;
      } else if (rec.torque_off_at_start === false) {
        state.activeSessionTorqueOffAtStart = false;
      }
      const droppedTele = Number(rec.dropped_telemetry ?? 0);
      const droppedMedia = Number(rec.dropped_media ?? 0);
      const droppedTelePart = droppedTele > 0 ? ` (${droppedTele} dropped)` : "";
      const droppedMediaPart = droppedMedia > 0 ? ` (${droppedMedia} dropped)` : "";
      const camSelected =
        state.selectedTracks.has("camera_video") ||
        Number(rec.media_frames ?? 0) > 0 ||
        droppedMedia > 0;
      const camPart = camSelected
        ? Number(rec.media_frames ?? 0) > 0 || Number(rec.last_media_at_ns ?? 0) > 0
          ? ` · ${rec.media_frames ?? 0} camera${droppedMediaPart}`
          : " · Waiting for camera…"
        : "";
      const torqueWarn =
        rec.torque_off_at_start === false ||
        rec.torque_off_so_far === false ||
        (state.activeSessionTorqueOffAtStart === false && state.activeSessionId === rec.session_id);
      const proofPart = torqueWarn ? " · Torque active (no playback proof)" : "";
      setRecState(
        `Recording ${rec.session_id} · ${rec.telemetry_frames ?? 0} frames${droppedTelePart}${camPart}${proofPart}`,
        torqueWarn ? "warn" : "info",
      );
    } else {
      state.activeSessionId = null;
      state.activeSessionTorqueOffAtStart = null;
      if (rec.error) {
        setRecState(`Recorder failed: ${rec.error}`, "error");
      }
    }
  });
}
