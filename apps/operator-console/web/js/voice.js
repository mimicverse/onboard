/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

import {
  BROWSER_READ_TIMEOUT_MS,
  consoleInstance,
  element,
  getMotionCatalogRevision,
  isConsoleChanged,
} from "./api.js";
import { services } from "./bus.js";
import { JPEG_QUALITY, scaledFrameSize } from "./frame.js";

const WS_MAX_BUFFERED_BYTES = 64 * 1024;
const CONTEXT_SYNC_MS = 400;
const SKILL_TOOL_TIMEOUT_MS = 12_000;

export function formatVoiceAction(name, motion) {
  if (!motion || typeof motion !== "object") return name || "";
  switch (motion.kind) {
    case "start":
      return motion.skill_id || "Start skill";
    case "set_velocity":
      return `Walk velocity (${motion.target?.forward_mm_per_s ?? 0}, ${motion.target?.lateral_mm_per_s ?? 0} mm/s, ${motion.target?.yaw_mrad_per_s ?? 0} mrad/s)`;
    case "stop":
      return "Stop walk";
    case "status":
      return "Skill status";
    case "cancel":
      return "Cancel skill";
    case "emergency_stop":
      return "Emergency stop";
    case "motor_jog":
      return `Jog ${motion.joint ?? "motor"} to ${Number(motion.position_rad ?? 0).toFixed(3)} rad`;
    case "motor_release":
      return "Release motor control";
    case "gimbal_point":
      return `Gimbal (${motion.yaw_deg ?? 0}°, ${motion.pitch_deg ?? 0}°)`;
    case "gimbal_home":
      return "Gimbal home";
    case "gimbal_calibrate":
      return "Gimbal calibrate";
    case "camera_snapshot":
      return "Camera snapshot";
    case "read_tactile":
      return "Read tactile sensors";
    case "read_system_status":
      return "Read system status";
    default:
      return name || motion.kind || "";
  }
}

const STATUS_LABELS = {
  rejected: "Rejected",
  pending: "Pending confirmation",
  dispatched: "Dispatched",
  adopted: "Adopted",
  completed: "Completed",
  released: "Released",
  unknown: "Unconfirmed",
  failed: "Failed",
  unavailable: "Unavailable",
  busy: "Busy",
  emergency_stop_latched: "Blocked (E-Stop)",
  unauthorized: "Unauthorized",
};

export function formatToolOutcome(raw) {
  if (!raw) return "";
  let parsed = raw;
  if (typeof raw === "string") {
    try {
      parsed = JSON.parse(raw);
    } catch {
      return raw.length > 120 ? `${raw.slice(0, 120)}…` : raw;
    }
  }
  if (parsed && typeof parsed === "object") {
    const statusKey = typeof parsed.status === "string" ? parsed.status : "";
    const prefix =
      STATUS_LABELS[statusKey] ||
      (statusKey ? statusKey : parsed.ok === false ? "Failed" : "Unconfirmed");
    const msg =
      (typeof parsed.message === "string" && parsed.message) ||
      (typeof parsed.summary === "string" && parsed.summary) ||
      "";
    if (msg) {
      return statusKey && parsed.ok === false ? `${prefix}: ${msg}` : msg;
    }
    return parsed.ok === false && statusKey && !(statusKey in STATUS_LABELS)
      ? `Failed (${statusKey})`
      : prefix;
  }
  return "";
}

export function isVisibleVideoReady(video) {
  if (!video || video.hidden || video.paused) return false;
  if (video.readyState < HTMLMediaElement.HAVE_CURRENT_DATA) return false;
  if (video.srcObject) {
    return video.srcObject
      .getVideoTracks()
      .some((track) => track.readyState === "live" && !track.muted);
  }
  return Boolean(video.src) && video.videoWidth > 0 && video.videoHeight > 0;
}

export function summarizeVoiceBody(voiceBody, now = performance.now()) {
  if (!voiceBody || now - voiceBody.observedAt > BROWSER_READ_TIMEOUT_MS || !voiceBody.value) {
    return null;
  }
  const round = (vec, scale = 10) =>
    Array.isArray(vec)
      ? vec.map((n) => (Number.isFinite(n) ? Math.round(n * scale) / scale + 0 : null))
      : null;
  return {
    p: round(voiceBody.value.position_m, 20),
    g: round(voiceBody.value.projected_gravity),
    q: round(voiceBody.value.orientation_wxyz),
  };
}

export function initVoice() {
  const voice = element("voice-open");
  if (!voice || voice.disabled) return;

  const status = element("voice-status");
  const you = element("voice-you");
  const assistant = element("voice-assistant");
  const monitor = element("voice-monitor");
  const monitorStatus = element("voice-monitor-status");
  const action = element("voice-action");
  const execution = element("voice-execution");
  const share = element("voice-camera-sharing");
  const cameraPanel = element("main-camera");
  const textForm = element("voice-text-form");
  const textInput = element("voice-text-input");
  const textSend = element("voice-text-send");
  const imageLimit = Number(share?.dataset?.imageLimit) || 256 * 1024;
  const contextLimit = Number(voice.dataset.contextLimit) || 16 * 1024;
  const frameCanvas = document.createElement("canvas");
  const textEncoder = new TextEncoder();
  const playbackLead = 0.06;

  // Voice lifecycle: "off" -> "starting" -> "open" -> "ready".
  let phase = "off";
  let generation = 0;
  let ws;
  let microphone;
  let capture;
  let capturePort;
  let player;
  let monitorMutedByUser = false;
  const playbackSources = new Set();
  let playbackEnd = 0;
  let assistantBuffer = "";
  let previousTurn;
  let captionTicket;
  let contextTimer;
  let contextKeyLast;
  let contextRevision = 0;
  const contexts = new Map();
  let cameraShared = false;
  let sharingSource;
  let pendingImage;
  let lastFrame;
  let lastSample = -Infinity;

  const isOpen = () => phase === "open" || phase === "ready";

  services.voiceSwitchBlocker = () =>
    phase !== "off" ? "Turn off Voice before switching targets." : undefined;

  const display = (message) => {
    if (status && status.textContent !== message) status.textContent = message;
    if (status) status.hidden = false;
  };

  const showDetail = (field, text) => {
    if (!field) return;
    if (field.textContent !== text) field.textContent = text;
    if (field.parentElement) field.parentElement.hidden = !text;
  };

  services.showVoiceExecution = (ticket, task, summary) => {
    if (ticket && ticket === captionTicket) {
      showDetail(execution, [task, summary].filter(Boolean).join(" · "));
    }
  };

  function sendJson(payload) {
    if (!ws || ws.readyState !== WebSocket.OPEN) return false;
    try {
      ws.send(JSON.stringify(payload));
      return true;
    } catch {
      return false;
    }
  }

  function stopPlayback() {
    for (const source of playbackSources) {
      try {
        source.disconnect();
        source.stop();
      } catch {
        // Already stopped.
      }
    }
    playbackSources.clear();
    playbackEnd = 0;
  }

  function stopMonitor() {
    const context = player;
    player = undefined;
    stopPlayback();
    monitor?.setAttribute("aria-pressed", "false");
    if (context) void context.close().catch(() => {});
  }

  function monitorUnavailable() {
    stopMonitor();
    if (monitorStatus) {
      monitorStatus.textContent =
        "Audio playback is unavailable. Check your output device or read the Assistant reply.";
      monitorStatus.hidden = false;
    }
  }

  async function ensureMonitorStarted() {
    if (monitorMutedByUser || player) return;
    let context;
    try {
      if (monitorStatus) monitorStatus.hidden = true;
      context = new AudioContext();
      player = context;
      context.addEventListener("statechange", () => {
        if (player === context && context.state !== "running") stopPlayback();
      });
      monitor?.setAttribute("aria-pressed", "true");
      await context.resume();
    } catch {
      if (player === context) monitorUnavailable();
    }
  }

  function playPcmBytes(pcm) {
    if (!pcm || pcm.length < 2 || player?.state !== "running") return;
    const view = new DataView(pcm.buffer, pcm.byteOffset, pcm.byteLength);
    const sampleCount = Math.floor(pcm.length / 2);
    const audio = player.createBuffer(1, sampleCount, 24000);
    const samples = audio.getChannelData(0);
    for (let index = 0; index < sampleCount; index++) {
      samples[index] = view.getInt16(index * 2, true) / 32768;
    }
    const source = player.createBufferSource();
    source.buffer = audio;
    source.connect(player.destination);
    if (playbackEnd <= player.currentTime) playbackEnd = player.currentTime + playbackLead;
    source.start(playbackEnd);
    playbackSources.add(source);
    source.addEventListener("ended", () => playbackSources.delete(source), { once: true });
    playbackEnd += audio.duration;
  }

  function visibleCamera() {
    if (phase === "off" || document.hidden || isConsoleChanged()) return undefined;
    const videos =
      typeof cameraPanel?.querySelectorAll === "function"
        ? cameraPanel.querySelectorAll("video:not([hidden])")
        : [cameraPanel?.querySelector?.("video:not([hidden])")].filter(Boolean);
    for (const video of videos) {
      if (isVisibleVideoReady(video)) return video;
    }
    if (services.sampleRobotCamera) {
      return cameraPanel?.querySelector("canvas:not([hidden])") ?? undefined;
    }
    return undefined;
  }

  function currentCamera() {
    return phase === "ready" ? visibleCamera() : undefined;
  }

  function syncSharing() {
    const cam = visibleCamera();
    const source = phase === "ready" ? cam : undefined;
    if (share) share.hidden = !source;
    const active = Boolean(cam);
    if (isOpen() && cameraShared && !active) {
      cameraShared = false;
      sendJson({ type: "image", jpeg: null });
    }
    if (sharingSource !== source) {
      sharingSource = source;
      lastFrame = undefined;
      lastSample = -Infinity;
      pendingImage?.abort();
    }
    refreshContext();
  }

  if (cameraPanel) {
    new MutationObserver(syncSharing).observe(cameraPanel, {
      subtree: true,
      childList: true,
      attributes: true,
      attributeFilter: ["hidden"],
    });
    document.addEventListener("visibilitychange", syncSharing);
  }

  async function sampleVideoFrame(video) {
    const key = video.currentTime;
    if (key === lastFrame || !video.videoWidth || !video.videoHeight) return undefined;
    const { width, height } = scaledFrameSize(video.videoWidth, video.videoHeight);
    frameCanvas.width = width;
    frameCanvas.height = height;
    frameCanvas.getContext("2d", { alpha: false }).drawImage(video, 0, 0, width, height);
    const jpeg = await new Promise((resolve) =>
      frameCanvas.toBlob(resolve, "image/jpeg", JPEG_QUALITY),
    );
    return { key, jpeg };
  }

  async function sendCamera(marker, source, signal) {
    const current = () => !signal.aborted && marker === generation && currentCamera() === source;
    if (!current()) return;
    const frame =
      source instanceof HTMLVideoElement
        ? await sampleVideoFrame(source)
        : await services.sampleRobotCamera?.(lastFrame, signal);
    if (!current() || frame?.jpeg?.type !== "image/jpeg" || frame.jpeg.size > (imageLimit / 4) * 3) {
      return;
    }
    lastFrame = frame.key;
    const encoded = await new Promise((resolve, reject) => {
      const reader = new FileReader();
      reader.onload = () => resolve(reader.result);
      reader.onerror = reject;
      reader.readAsDataURL(frame.jpeg);
    });
    const prefix = "data:image/jpeg;base64,";
    if (!current() || !encoded.startsWith(prefix) || encoded.length - prefix.length > imageLimit) {
      return;
    }
    sendJson({ type: "image", jpeg: encoded.slice(prefix.length) });
  }

  function scheduleCamera(marker) {
    syncSharing();
    if (!sharingSource || pendingImage || performance.now() - lastSample < 1000) return;
    const source = sharingSource;
    const job = new AbortController();
    pendingImage = job;
    lastSample = performance.now();
    setTimeout(() => {
      const signal = AbortSignal.any([job.signal, AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS)]);
      void sendCamera(marker, source, signal)
        .catch(() => {})
        .finally(() => {
          if (pendingImage === job) pendingImage = undefined;
        });
    }, 0);
  }

  function buildContextEnvelope(type, context, extra = {}) {
    const voiceBody = services.voiceBody;
    const body =
      voiceBody && performance.now() - voiceBody.observedAt <= BROWSER_READ_TIMEOUT_MS
        ? voiceBody.value
        : undefined;
    const nested = {
      start_available: context?.startAvailable === true,
      camera_sharing: Boolean(visibleCamera()),
      catalog_sha256: getMotionCatalogRevision() ?? null,
      motion_session: context?.lease?.token ?? null,
      run: context?.run ?? null,
      run_original: context?.original ?? null,
      body: body ?? null,
      previous: previousTurn ?? null,
    };
    const payload = { type, ...extra, context: nested };
    for (const field of ["previous", "body"]) {
      if (textEncoder.encode(JSON.stringify(payload)).length <= contextLimit) break;
      nested[field] = null;
    }
    return payload;
  }

  function contextKey(context, camOn) {
    return JSON.stringify([
      context?.startAvailable,
      camOn,
      getMotionCatalogRevision(),
      context?.lease?.token,
      context?.scope?.grant,
      context?.scope?.generation,
      context?.original,
      context?.run,
      summarizeVoiceBody(services.voiceBody),
    ]);
  }

  function refreshContext() {
    if (!isOpen() || !ws || ws.readyState !== WebSocket.OPEN) return;
    const context = services.voiceMotionContext();
    const camOn = Boolean(visibleCamera());
    const key = contextKey(context, camOn);
    if (key === contextKeyLast) return;
    const revision = ++contextRevision;
    contextKeyLast = key;
    cameraShared = camOn;
    contexts.set(revision, context);
    if (contexts.size > 16) contexts.delete(contexts.keys().next().value);
    sendJson(buildContextEnvelope("update_context", context, { revision }));
  }

  function setTextEnabled(on) {
    if (textInput) textInput.disabled = !on;
    if (textSend) textSend.disabled = !on;
  }

  function stopLocal() {
    clearInterval(contextTimer);
    contextTimer = undefined;
    capturePort?.postMessage(false);
    capturePort = undefined;
    microphone?.getTracks().forEach((track) => track.stop());
    microphone = undefined;
    if (capture) void capture.close().catch(() => {});
    capture = undefined;
    stopPlayback();
    setTextEnabled(false);
    pendingImage?.abort();
    pendingImage = undefined;
    cameraShared = false;
    sharingSource = undefined;
    if (share) share.hidden = true;
  }

  function closeSocket() {
    const active = ws;
    ws = undefined;
    cameraShared = false;
    assistantBuffer = "";
    if (active) {
      try {
        if (active.readyState === WebSocket.OPEN) {
          active.send(JSON.stringify({ type: "close" }));
        }
        active.close();
      } catch {
        // Already closed.
      }
    }
  }

  function off(message) {
    ++generation;
    phase = "off";
    closeSocket();
    stopLocal();
    voice.setAttribute("aria-pressed", "false");
    if (message) display(message);
  }

  async function dispatchSkillTool(msg, marker) {
    const finishTool = (resultObj) => {
      showDetail(execution, formatToolOutcome(resultObj));
      if (marker === generation) {
        sendJson({ type: "tool_result", call_id: msg.call_id, result: resultObj });
      }
    };
    const current = () =>
      marker === generation && phase !== "off" && !document.hidden && !isConsoleChanged();
    const ctx = contexts.get(msg.context_revision) ?? services.voiceMotionContext();
    captionTicket = msg.turn;
    showDetail(execution, "Running…");
    let runPromise;
    try {
      runPromise = services.runVoiceMotion?.(msg.turn, msg.motion, ctx, current);
    } catch (error) {
      finishTool({
        ok: false,
        status: "failed",
        message: error?.message || "Skill execution failed.",
        active_run: null,
      });
      return;
    }
    if (!runPromise) {
      finishTool({
        ok: false,
        status: "rejected",
        message: "The voice skill command could not start in the current state.",
        active_run: null,
      });
      return;
    }
    let timedOut = false;
    let outcome;
    try {
      outcome = await Promise.race([
        Promise.resolve(runPromise),
        new Promise((resolve) =>
          setTimeout(() => {
            timedOut = true;
            resolve(undefined);
          }, SKILL_TOOL_TIMEOUT_MS),
        ),
      ]);
    } catch (error) {
      finishTool({
        ok: false,
        status: "failed",
        message: error?.message || "Skill dispatch encountered an error.",
        active_run: null,
      });
      return;
    }
    if (marker !== generation) return;
    const activeRun = services.voiceMotionContext()?.run ?? null;
    if (timedOut) {
      finishTool({
        ok: false,
        status: "pending",
        message: "Skill command is still pending confirmation.",
        active_run: activeRun,
      });
    } else if (
      outcome &&
      typeof outcome === "object" &&
      typeof outcome.ok === "boolean" &&
      typeof outcome.status === "string" &&
      outcome.status in STATUS_LABELS
    ) {
      finishTool({
        ok: outcome.ok,
        status: outcome.status,
        message: typeof outcome.message === "string" ? outcome.message : "",
        active_run: activeRun,
      });
    } else {
      // Never infer success from a resolved Promise or DOM text.
      finishTool({
        ok: false,
        status: "unknown",
        message: "Skill command did not return a confirmed business outcome.",
        active_run: activeRun,
      });
    }
  }

  function openStream(marker) {
    const proto = location.protocol === "https:" ? "wss:" : "ws:";
    const url = `${proto}//${location.host}/api/realtime/ws?instance=${encodeURIComponent(consoleInstance)}`;
    const socket = new WebSocket(url);
    socket.binaryType = "arraybuffer";
    ws = socket;
    cameraShared = false;
    assistantBuffer = "";
    display("Connecting voice…");

    socket.addEventListener("open", () => {
      if (marker !== generation || ws !== socket) return;
      const context = services.voiceMotionContext();
      const envelope = buildContextEnvelope("open", context);
      phase = "open";
      cameraShared = envelope.context.camera_sharing;
      contextRevision = 0;
      contextKeyLast = contextKey(context, cameraShared);
      contexts.clear();
      contexts.set(0, context);
      sendJson(envelope);
    });

    socket.addEventListener("message", (event) => {
      if (marker !== generation || ws !== socket) return;
      if (event.data instanceof ArrayBuffer) {
        try {
          playPcmBytes(new Uint8Array(event.data));
        } catch {
          monitorUnavailable();
        }
        return;
      }
      let msg;
      try {
        msg = JSON.parse(event.data);
      } catch {
        return;
      }
      if (msg.type === "ready") {
        phase = "ready";
        capturePort?.postMessage(true);
        setTextEnabled(true);
        syncSharing();
        clearInterval(contextTimer);
        contextTimer = setInterval(refreshContext, CONTEXT_SYNC_MS);
        display("Listening.");
      } else if (msg.type === "speech_started") {
        stopPlayback();
        display("Listening…");
      } else if (msg.type === "speech_stopped") {
        display("Waiting for a reply…");
      } else if (msg.type === "input_transcript") {
        if (you && you.textContent !== msg.text) you.textContent = msg.text;
      } else if (msg.type === "assistant_text_delta") {
        assistantBuffer += msg.delta;
        if (assistant) assistant.textContent = assistantBuffer;
        display("Assistant is replying.");
      } else if (msg.type === "assistant_text_done") {
        assistantBuffer = "";
        if (assistant) assistant.textContent = msg.text;
        previousTurn = { input: you?.textContent ?? "", reply: msg.text ?? "" };
      } else if (msg.type === "tool_call") {
        showDetail(action, formatVoiceAction(msg.name, msg.motion));
        if (msg.turn) {
          void dispatchSkillTool(msg, marker);
        } else {
          showDetail(execution, "Executing…");
        }
      } else if (msg.type === "tool_result") {
        showDetail(execution, formatToolOutcome(msg.result));
      } else if (msg.type === "turn_done") {
        display("Listening.");
      } else if (msg.type === "error") {
        display(msg.message || "Voice stream error.");
      }
    });

    socket.addEventListener("error", () => {
      if (marker === generation && ws === socket) {
        off("Could not connect to Voice. Check the relay and provider configuration.");
      }
    });

    socket.addEventListener("close", () => {
      if (marker === generation && ws === socket) {
        off("Voice disconnected.");
      }
    });
  }

  async function enable() {
    if (phase !== "off") return;
    if (!window.isSecureContext) {
      display("Open the Web Console on localhost or over HTTPS to use the microphone.");
      return;
    }
    if (!navigator.mediaDevices?.getUserMedia) {
      display("Microphone access is unavailable in this browser. Try using another browser.");
      return;
    }
    phase = "starting";
    const marker = ++generation;
    voice.setAttribute("aria-pressed", "true");
    display("Allow microphone access in your browser…");
    try {
      const stream = await navigator.mediaDevices.getUserMedia({
        audio: { channelCount: 1 },
        video: false,
      });
      if (marker !== generation) {
        stream.getTracks().forEach((track) => track.stop());
        return;
      }
      microphone = stream;
      stream.getAudioTracks()[0]?.addEventListener(
        "ended",
        () => {
          if (marker === generation) {
            off("The microphone disconnected. Reconnect it and select Voice again.");
          }
        },
        { once: true },
      );
      display("Connecting microphone…");
      capture = new AudioContext({ sampleRate: 16000 });
      if (capture.sampleRate !== 16000) throw Error("Microphone cannot provide 16 kHz audio.");
      await capture.audioWorklet.addModule("/voice-capture.js");
      if (marker !== generation) return;
      const worklet = new AudioWorkletNode(capture, "onboard-voice-capture", {
        numberOfOutputs: 0,
      });
      capturePort = worklet.port;
      capturePort.onmessage = ({ data }) => {
        if (marker !== generation || phase !== "ready" || !ws || ws.readyState !== WebSocket.OPEN) {
          return;
        }
        if (ws.bufferedAmount > WS_MAX_BUFFERED_BYTES) return;
        refreshContext();
        ws.send(data);
        scheduleCamera(marker);
      };
      capture.createMediaStreamSource(stream).connect(worklet);
      await capture.resume();
    } catch (error) {
      if (marker === generation) {
        off(
          error.name === "NotAllowedError"
            ? "Microphone access was denied. Allow microphone access in your browser and select Voice again."
            : "Could not start the microphone. Check your audio input and select Voice again.",
        );
      }
      return;
    }
    if (marker !== generation) return;
    await ensureMonitorStarted();
    if (marker !== generation) return;
    openStream(marker);
  }

  voice.addEventListener("click", () => {
    if (phase !== "off") off("Voice off.");
    else void enable();
  });

  monitor?.addEventListener("click", async () => {
    if (monitorStatus) monitorStatus.hidden = true;
    if (player) {
      monitorMutedByUser = true;
      stopMonitor();
      return;
    }
    monitorMutedByUser = false;
    await ensureMonitorStarted();
  });

  textForm?.addEventListener("submit", (event) => {
    event.preventDefault();
    const text = textInput?.value.trim();
    if (!text || !ws || ws.readyState !== WebSocket.OPEN || phase !== "ready") return;
    stopPlayback();
    assistantBuffer = "";
    if (you) you.textContent = text;
    sendJson({ type: "text_turn", text });
    textInput.value = "";
    display("Waiting for a reply…");
  });

  addEventListener("pagehide", () => {
    ++generation;
    phase = "off";
    closeSocket();
    stopLocal();
    stopMonitor();
  });
}
