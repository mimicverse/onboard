/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

import {
  BROWSER_READ_TIMEOUT_MS,
  FEEDBACK_REFRESH_MS,
  call,
  consoleInstance,
  element,
  formatMeasurement,
  isConsoleChanged,
  showConsoleRestart,
} from "./api.js";
import { services } from "./bus.js";

function showPreviewState(status, text, state) {
  status.dataset.state = state;
  if (status.textContent !== text) status.textContent = text;
  status.hidden = !text;
}

function initRemoteCameras(cameraStoppers) {
  for (const source of document.querySelectorAll("[data-preview-origin]")) {
    const panel = source.dataset.previewPanel ? element(source.dataset.previewPanel) : source;
    const mirroredStatus = panel !== source ? element("camera-source-status") : undefined;
    let worker;
    const pendingSamples = new Set();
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
      if (mirroredStatus && mirroredStatus.textContent !== sourceStatus) {
        mirroredStatus.textContent = sourceStatus;
      }
    }

    function stopPreview(text = mirroredStatus ? "" : "Stopped", state = "checking") {
      for (const finish of [...pendingSamples]) finish(undefined);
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
    cameraStoppers.push(stopPreview);

    if (mirroredStatus) {
      services.sampleRobotCamera = (previousFrame, signal) => {
        if (!worker || panel.querySelector("canvas").hidden || signal.aborted) return undefined;
        return new Promise((resolve) => {
          const { port1, port2 } = new MessageChannel();
          const finish = (image) => {
            if (!pendingSamples.delete(finish)) return;
            signal.removeEventListener("abort", abort);
            port1.close();
            resolve(image);
          };
          const abort = () => finish(undefined);
          pendingSamples.add(finish);
          signal.addEventListener("abort", abort, { once: true });
          port1.onmessage = ({ data }) => finish(data);
          worker.postMessage({ previousFrame, reply: port2 }, [port2]);
        });
      };
    }

    cameraToggle.addEventListener("click", () => {
      if (isConsoleChanged()) {
        stopPreview("Reload this tab to view the camera.", "unavailable");
        return;
      }
      if (worker) {
        stopPreview();
        return;
      }
      const canvas = panel.querySelector("canvas");
      try {
        worker = new Worker("/camera-worker.js", { type: "module" });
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
          showState(
            canvas.hidden ? "No current frame" : "Live",
            canvas.hidden ? "stale" : "available",
          );
          if (sample) {
            sample.hidden = canvas.hidden;
            sample.textContent = canvas.hidden
              ? ""
              : `Frame ${data.sequence} · received ${data.received} ns · ${data.width} × ${data.height} · binding ${data.binding}`;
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
}

function initLocalCamera(cameraStoppers) {
  const localCamera = element("camera-local");
  if (!localCamera) return;

  const permissionTimeoutMs = 15_000;
  const toggle = element("laptop-camera-toggle");
  const status = element("laptop-camera-status");
  let preview;

  const stopLocal = (text = "", state = "checking") => {
    const previous = preview;
    preview = undefined;
    clearTimeout(previous?.timer);
    localCamera.srcObject = null;
    localCamera.hidden = true;
    previous?.stream?.getTracks().forEach((track) => track.stop());
    toggle.setAttribute("aria-pressed", "false");
    showPreviewState(status, text, state);
  };
  cameraStoppers.push(stopLocal);

  toggle.addEventListener("click", async () => {
    if (preview || isConsoleChanged()) {
      if (isConsoleChanged()) stopLocal("Reload this tab to view the camera.", "unavailable");
      else stopLocal();
      return;
    }
    if (!window.isSecureContext) {
      stopLocal(
        "Open the Web Console on localhost or over HTTPS to use this computer’s camera.",
        "unavailable",
      );
      return;
    }
    if (!navigator.mediaDevices?.getUserMedia) {
      stopLocal(
        "Camera access is unavailable in this browser. Try using another browser.",
        "unavailable",
      );
      return;
    }
    const current = {};
    preview = current;
    toggle.setAttribute("aria-pressed", "true");
    showPreviewState(status, "Allow camera access in your browser…", "checking");
    current.timer = setTimeout(() => {
      if (preview === current) {
        stopLocal(
          "Camera permission timed out. Check your browser settings and try again.",
          "unavailable",
        );
      }
    }, permissionTimeoutMs);
    try {
      const stream = await navigator.mediaDevices.getUserMedia({ video: true, audio: false });
      if (preview !== current) {
        stream.getTracks().forEach((track) => track.stop());
        return;
      }
      clearTimeout(current.timer);
      current.stream = stream;
      const [track] = stream.getVideoTracks();
      if (track?.readyState !== "live") throw Error("No usable video track");
      track.addEventListener(
        "ended",
        () => {
          if (preview === current) stopLocal("This computer’s camera disconnected.", "unavailable");
        },
        { once: true },
      );
      localCamera.srcObject = stream;
      showPreviewState(status, "Starting camera video…", "checking");
      current.timer = setTimeout(() => {
        if (preview === current) {
          stopLocal(
            "Camera video did not start. Try starting the preview again.",
            "unavailable",
          );
        }
      }, BROWSER_READ_TIMEOUT_MS);
      await localCamera.play();
      if (preview !== current) return;
      clearTimeout(current.timer);
      localCamera.hidden = false;
      showPreviewState(status, "Preview on", "available");
    } catch (error) {
      if (preview !== current) return;
      const text =
        error.name === "NotAllowedError"
          ? "Camera access was denied. Allow camera access in your browser and select Camera again."
          : "This computer’s camera is unavailable. Check the connection and select Camera again.";
      stopLocal(text, "unavailable");
    }
  });
}

function initTactilePanels() {
  for (const panel of document.querySelectorAll("[data-tactile-origin]")) {
    const status = panel.querySelector('[role="status"]');
    const source = panel.querySelector(".tactile-source");
    const reading = panel.querySelector(".tactile-reading");
    const samples = panel.querySelector("ul");
    const sampleDetails = panel.querySelector(".sensor-sample");
    const address = panel.dataset.tactileOrigin;
    const displayPoints = new Map(
      Object.entries(JSON.parse(panel.dataset.tactilePoints)).map(([index, point]) => [
        Number(index),
        point,
      ]),
    );
    const mask = (value) => `0x${value.toString(16).padStart(4, "0")}`;

    const refresh = async () => {
      try {
        const { status: code, value } = await call(`${address}/api/tactile`, {
          signal: AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS),
        });
        if (code !== 200) throw new Error("No current tactile reading");
        const { source: identity, sample } = value;
        let rows;
        if (identity.kind === "pressure") {
          const revision = identity.configuration.calibration_revision;
          const voltage = formatMeasurement(sample.mv, " mV");
          const force =
            sample.newtons == null ? undefined : formatMeasurement(sample.newtons, " N");
          reading.textContent = force ?? voltage;
          rows = [
            `Raw ${sample.raw} counts · Scale ${formatMeasurement(sample.mv_per_count, " mV / count")}`,
            voltage,
            force ?? "Force unavailable",
            revision == null ? "Calibration unavailable" : `Calibration ${revision}`,
            `Read ${sample.read_start_ns}–${sample.read_end_ns} source ns`,
          ];
        } else {
          const stateText =
            sample.pressed_mask == null
              ? "Contact state unknown"
              : `Contact mask ${mask(sample.pressed_mask)}`;
          reading.textContent = stateText;
          const strength = sample.strength;
          const keyCodes = identity.configuration.key_codes;
          const electrodes = displayPoints.size
            ? displayPoints
            : new Map(keyCodes.map((_, index) => [index, `Electrode ${index}`]));
          rows = [
            stateText,
            sample.lost_events ? "Contact events lost" : "Contact events available",
            `Observed at ${sample.observed_ns} source ns`,
            ...Array.from(electrodes, ([index, point]) => {
              const contact =
                sample.pressed_mask == null
                  ? "unknown"
                  : sample.pressed_mask & (1 << index)
                    ? "pressed"
                    : "released";
              const force =
                strength.state === "present" ? ` · Strength ${strength.raw[index]} raw` : "";
              return `${point} · Index ${index} · Key ${keyCodes[index]} · ${contact}${force}`;
            }),
            ...sample.changes
              .filter((change) => electrodes.has(change.electrode))
              .map(
                (change) =>
                  `${electrodes.get(change.electrode)} ${change.pressed ? "pressed" : "released"} · evdev ${change.raw_evdev_ns} ns`,
              ),
          ];
          if (strength.state === "present") {
            rows.push(`Strength sample at ${strength.observed_ns} source ns`);
            rows.push(
              `Status ${mask(strength.touch_mask)} · Out of range ${mask(strength.out_of_range_mask)} · Over-current ${strength.over_current ? "reported" : "clear"}`,
            );
          } else {
            rows.push(
              strength.state === "read_failed" ? "Strength read failed" : "Strength unavailable",
            );
          }
        }
        source.textContent = `${identity.stream} · I²C ${identity.bus}:${mask(identity.address)} · ${identity.binding}`;
        source.hidden = false;
        reading.hidden = false;
        sampleDetails.hidden = false;
        samples.replaceChildren(
          ...rows.map((text) => {
            const item = document.createElement("li");
            item.textContent = text;
            return item;
          }),
        );
        const degraded =
          identity.kind === "touch" &&
          (sample.lost_events ||
            sample.pressed_mask == null ||
            sample.strength.state === "read_failed" ||
            sample.strength.over_current ||
            sample.strength.out_of_range_mask);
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
        if (!isConsoleChanged()) setTimeout(refresh, FEEDBACK_REFRESH_MS);
      }
    };
    void refresh();
  }
}

export function initMedia() {
  const cameraStoppers = [];
  initRemoteCameras(cameraStoppers);
  initLocalCamera(cameraStoppers);
  services.stopMainCamera = (text, state) => {
    for (const stop of cameraStoppers) stop(text, state);
  };
  window.addEventListener("pagehide", () => services.stopMainCamera());
  initTactilePanels();
}
