/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

import {
  BROWSER_READ_TIMEOUT_MS,
  call,
  consoleFetch,
  element,
  isConsoleChanged,
} from "./api.js";
import { services } from "./bus.js";
import { JPEG_QUALITY, scaledFrameSize } from "./frame.js";

class VoiceContextError extends Error {}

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
  const imageLimit = Number(share.dataset.imageLimit);
  const frameCanvas = document.createElement("canvas");
  const playbackLead = 0.12;
  const playbackLookahead = 0.24;

  let turn;
  let enabled = false;
  let generation = 0;
  let microphone;
  let capture;
  let capturePort;
  let capturing = false;
  let player;
  const playbackSources = new Set();
  let playbackEnd = 0;
  let captionTurn;
  let previousTurn;
  let timer;
  let exchange = Promise.resolve();
  let queued = 0;
  let sharingSource;
  let imageTurn;
  let pendingImage;
  let lastFrame;
  let lastSample = -Infinity;

  services.voiceSwitchBlocker = () =>
    enabled ? "Turn off Voice before switching targets." : undefined;

  function currentCamera() {
    if (!enabled || !capturing || document.hidden || isConsoleChanged()) return undefined;
    const video = cameraPanel?.querySelector("video:not([hidden])");
    if (
      video?.srcObject?.getVideoTracks().some((track) => track.readyState === "live" && !track.muted) &&
      !video.paused &&
      video.readyState >= HTMLMediaElement.HAVE_CURRENT_DATA
    ) {
      return video;
    }
    if (services.sampleRobotCamera) {
      return cameraPanel?.querySelector("canvas:not([hidden])") ?? undefined;
    }
    return undefined;
  }

  function imageRequest(round, jpeg, signal, keepalive = false) {
    return consoleFetch("/api/realtime/image", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ turn: round.ticket, sequence: ++round.imageSequence, jpeg }),
      signal,
      keepalive,
    });
  }

  const syncSharing = () => {
    const source = currentCamera();
    share.hidden = !source;
    if (sharingSource === source) return;
    sharingSource = source;
    lastFrame = undefined;
    lastSample = -Infinity;
    pendingImage?.abort();
    if (imageTurn) {
      const previous = imageTurn;
      imageTurn = undefined;
      void imageRequest(previous, null, AbortSignal.timeout(1000), true).catch(() => {});
    }
  };
  if (cameraPanel) {
    new MutationObserver(syncSharing).observe(cameraPanel, {
      subtree: true,
      childList: true,
      attributes: true,
      attributeFilter: ["hidden"],
    });
    document.addEventListener("visibilitychange", syncSharing);
  }

  async function sampleLaptopCamera(video) {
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

  async function sendCamera(round, source, signal) {
    const current = () => !signal.aborted && turn === round && currentCamera() === source;
    if (!current()) return;
    const frame =
      source instanceof HTMLVideoElement
        ? await sampleLaptopCamera(source)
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
    imageTurn = round;
    await imageRequest(round, encoded.slice(prefix.length), signal);
  }

  function scheduleCamera(round) {
    syncSharing();
    if (!sharingSource || pendingImage || performance.now() - lastSample < 1000) return;
    const source = sharingSource;
    const job = new AbortController();
    pendingImage = job;
    lastSample = performance.now();
    setTimeout(() => {
      const signal = AbortSignal.any([job.signal, AbortSignal.timeout(1000)]);
      void sendCamera(round, source, signal)
        .catch(() => {})
        .finally(() => {
          if (pendingImage === job) pendingImage = undefined;
        });
    }, 0);
  }

  const display = (message) => {
    if (status.textContent !== message) status.textContent = message;
    status.hidden = false;
  };

  const rpc = async (operation, fields = {}, unload = false, session) => {
    const request = { operation, ...fields };
    let body = JSON.stringify(request);
    if (operation === "open" || operation === "update") {
      const limit = Number(voice.dataset.contextLimit);
      const encoder = new TextEncoder();
      for (const field of ["previous", "body"]) {
        if (encoder.encode(body).length <= limit) break;
        delete request[field];
        body = JSON.stringify(request);
      }
      if (encoder.encode(body).length > limit) {
        throw new VoiceContextError(
          "The active run context exceeds the Voice limit. Use the Skill panel for this run.",
        );
      }
    }
    const result = await call("/api/realtime", {
      method: "POST",
      headers: {
        "Content-Type": "application/json",
        ...(session ? { "X-Motion-Session": session } : {}),
      },
      body,
      keepalive: unload,
      signal: AbortSignal.timeout(4000),
    });
    if (result.status === 413 && (operation === "open" || operation === "update")) {
      throw new VoiceContextError(result.value.detail);
    }
    if (result.status !== 200) throw Error(result.value.detail);
    return result.value;
  };

  const send = (operation, fields, allowed = () => true, session) => {
    const next = exchange.then(() => (allowed() ? rpc(operation, fields, false, session) : undefined));
    exchange = next.catch(() => {});
    return next;
  };

  const setCapture = (active) => {
    if (capturing === active) return;
    capturing = active;
    capturePort?.postMessage(active);
    syncSharing();
  };

  function stopPlayback() {
    for (const source of playbackSources) {
      source.disconnect();
      source.stop();
    }
    playbackSources.clear();
    playbackEnd = 0;
  }

  function stopMonitor() {
    const context = player;
    const waiting = context && playbackEnd > context.currentTime;
    player = undefined;
    stopPlayback();
    monitor.setAttribute("aria-pressed", "false");
    if (context) void context.close().catch(() => {});
    if (waiting && timer !== undefined && turn) schedulePoll(turn, generation, 0);
  }

  function monitorUnavailable() {
    stopMonitor();
    monitorStatus.textContent =
      "Audio playback is unavailable. Check your output device or read the Assistant reply.";
    monitorStatus.hidden = false;
  }

  const stopLocal = () => {
    clearTimeout(timer);
    timer = undefined;
    setCapture(false);
    capturePort = undefined;
    microphone?.getTracks().forEach((track) => track.stop());
    microphone = undefined;
    if (capture) void capture.close().catch(() => {});
    capture = undefined;
    stopPlayback();
    previousTurn = undefined;
  };

  const off = (message) => {
    const old = turn;
    ++generation;
    enabled = false;
    turn = undefined;
    stopLocal();
    voice.setAttribute("aria-pressed", "false");
    display(message);
    if (old) void send("cancel", { turn: old.ticket }).catch(() => {});
  };

  const play = (encoded) => {
    if (!encoded || player?.state !== "running") return;
    const pcm = Uint8Array.from(atob(encoded), (byte) => byte.charCodeAt(0));
    if (pcm.length < 2) return;
    const view = new DataView(pcm.buffer);
    const audio = player.createBuffer(1, Math.floor(pcm.length / 2), 24000);
    const samples = audio.getChannelData(0);
    for (let index = 0; index < samples.length; index++) {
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
  };

  const showDetail = (field, text) => {
    if (field.textContent !== text) field.textContent = text;
    field.parentElement.hidden = !text;
  };

  services.showVoiceExecution = (ticket, task, summary) => {
    if (ticket === captionTurn) showDetail(execution, [task, summary].filter(Boolean).join(" · "));
  };

  const showText = (round, value) => {
    if (value.state !== "finishing" && value.state !== "complete") return;
    if (captionTurn !== round.ticket) {
      captionTurn = round.ticket;
      showDetail(action, "");
      showDetail(execution, "");
    }
    const input = value.input_transcript ?? "";
    const reply = value.assistant_text ?? "";
    if (you.textContent !== input) you.textContent = input;
    if (assistant.textContent !== reply) assistant.textContent = reply;
    if (value.motion) {
      showDetail(
        action,
        value.motion.kind === "start" ? value.motion.skill_id : JSON.stringify(value.motion),
      );
    }
  };
  const previousCaptions = () => you.textContent || assistant.textContent;

  function contextRequest(context) {
    const voiceBody = services.voiceBody;
    const body =
      voiceBody && performance.now() - voiceBody.observedAt <= BROWSER_READ_TIMEOUT_MS
        ? voiceBody.value
        : undefined;
    return {
      start_available: context?.startAvailable === true,
      run: context?.run,
      run_original: context?.original,
      body,
      previous: previousTurn,
    };
  }

  function contextKey(context) {
    return JSON.stringify([
      context?.startAvailable,
      context?.lease?.token,
      context?.scope?.grant,
      context?.scope?.generation,
      context?.original,
      context?.run,
    ]);
  }

  function refreshContext(round, current) {
    if (round.contextFrozen) return;
    const context = services.voiceMotionContext();
    const key = contextKey(context);
    if (key === round.contextKey) return;
    const revision = round.contextRevision + 1;
    const update = { turn: round.ticket, revision, ...contextRequest(context) };
    round.contextKey = key;
    round.contextRevision = revision;
    round.contexts.set(revision, context);
    if (round.contexts.size > 16) round.contexts.delete(round.contexts.keys().next().value);
    void send("update", update, current, context?.lease?.token).catch((error) => {
      if (!current() || round.contextRevision !== revision) return;
      if (error instanceof VoiceContextError) off(error.message);
      else round.contextKey = undefined;
    });
  }

  async function nextTurn(marker) {
    if (!enabled || marker !== generation) return;
    stopPlayback();
    display(
      previousCaptions()
        ? "Opening the next turn. Showing the previous captions."
        : "Connecting voice…",
    );
    const context = services.voiceMotionContext();
    const opened = await send(
      "open",
      contextRequest(context),
      () => enabled && marker === generation,
      context?.lease?.token,
    );
    if (!opened) return;
    if (marker !== generation) {
      void send("cancel", { turn: opened.turn }).catch(() => {});
      return;
    }
    turn = {
      ticket: opened.turn,
      state: "connecting",
      imageSequence: 0,
      contextKey: contextKey(context),
      contextRevision: 0,
      contexts: new Map([[0, context]]),
    };
    void poll(turn, marker);
  }

  function schedulePoll(round, marker, delay) {
    clearTimeout(timer);
    timer = setTimeout(() => {
      timer = undefined;
      void poll(round, marker);
    }, delay);
  }

  async function poll(round, marker) {
    const current = () => turn === round && marker === generation;
    if (!current()) return;
    const ticket = { turn: round.ticket };
    try {
      const previous = round.state;
      const value = await send("status", ticket, current);
      if (!value || !current()) return;
      if (["closed", "unavailable"].includes(value.state)) {
        setCapture(false);
        if (
          enabled &&
          value.state === "closed" &&
          (previous === "listening" || previous === "complete")
        ) {
          turn = undefined;
          await nextTurn(marker);
        } else {
          off("The Realtime voice turn closed.");
        }
        return;
      }
      try {
        play(value.audio);
      } catch {
        monitorUnavailable();
      }
      showText(round, value);
      round.state = value.state;
      round.contextFrozen = value.context_frozen === true;
      setCapture(enabled && value.state === "listening");
      if (value.state === "listening") refreshContext(round, current);
      const listeningToReply = player?.state === "running";
      const playbackRemaining = listeningToReply ? (playbackEnd - player.currentTime) * 1000 : 0;
      if (value.state === "listening" && previous !== "listening") {
        display(
          previousCaptions()
            ? "Listening for the next turn. Showing the previous captions."
            : "Listening.",
        );
      } else if (value.state === "finishing") {
        display(value.assistant_text ? "Assistant is replying." : "Waiting for a reply…");
      } else if (value.state === "complete") {
        if (value.motion && round.run === undefined) {
          const context = round.contexts.get(value.context_revision);
          round.run =
            services.runVoiceMotion(
              round.ticket,
              value.motion,
              context,
              () => current() && enabled && !document.hidden,
              () => send("cancel", ticket),
            ) ?? null;
          if (round.run === null) showDetail(execution, "The voice command could not start.");
        }
        const playing = listeningToReply && (value.audio_pending || playbackRemaining > 0);
        display(
          round.run === null
            ? "Voice command could not start. Check Skills."
            : playing
              ? "Playing reply."
              : value.transcript_pending
                ? "Waiting for your transcription."
                : round.run
                  ? "See Skills for the run result."
                  : "Voice turn complete.",
        );
        if ((!listeningToReply || !value.audio_pending) && !value.transcript_pending) {
          if (playbackRemaining > 0) {
            schedulePoll(round, marker, playbackRemaining);
          } else {
            await Promise.resolve(round.run).catch(() => {});
            if (!current()) return;
            previousTurn = { input: you.textContent, reply: assistant.textContent };
            turn = undefined;
            await send("cancel", ticket);
            await nextTurn(marker);
          }
          return;
        }
      }
      const interval = value.state === "listening" ? 180 : 60;
      schedulePoll(round, marker, Math.max(interval, playbackRemaining - playbackLookahead * 1000));
    } catch (error) {
      if (marker === generation) {
        off(
          error instanceof VoiceContextError
            ? error.message
            : "The voice service could not be reached.",
        );
      }
    }
  }

  const enable = async () => {
    if (enabled) return;
    if (!window.isSecureContext) {
      display("Open the Web Console on localhost or over HTTPS to use the microphone.");
      return;
    }
    if (!navigator.mediaDevices?.getUserMedia) {
      display("Microphone access is unavailable in this browser. Try using another browser.");
      return;
    }
    clearTimeout(timer);
    enabled = true;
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
      queued = 0;
      capturePort.onmessage = ({ data }) => {
        if (marker !== generation || !capturing || turn?.state !== "listening") return;
        if (queued >= 8) {
          off("The microphone stream was interrupted.");
          return;
        }
        const round = turn;
        const current = () => marker === generation && capturing && turn === round;
        refreshContext(round, current);
        const pcm = btoa(String.fromCharCode(...new Uint8Array(data)));
        queued++;
        void send("audio", { turn: round.ticket, pcm }, current)
          .then((value) => {
            if (!value || !current()) return;
            if (value.state === "listening") scheduleCamera(round);
            else setCapture(false);
          })
          .catch(() => {
            if (current()) off("The microphone stream was interrupted.");
          })
          .finally(() => {
            if (marker === generation) queued--;
          });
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
    try {
      await nextTurn(marker);
    } catch (error) {
      if (marker === generation) {
        off(
          error instanceof VoiceContextError
            ? error.message
            : "Could not connect to Voice. Check the relay and provider configuration.",
        );
      }
    }
  };

  voice.addEventListener("click", () => {
    if (enabled) off("Voice off.");
    else void enable();
  });

  monitor.addEventListener("click", async () => {
    monitorStatus.hidden = true;
    if (player) {
      stopMonitor();
      return;
    }
    let context;
    try {
      context = new AudioContext();
      player = context;
      monitor.setAttribute("aria-pressed", "true");
      await context.resume();
    } catch {
      if (player === context) monitorUnavailable();
    }
  });

  addEventListener("pagehide", () => {
    ++generation;
    enabled = false;
    stopLocal();
    stopMonitor();
    if (turn) void rpc("cancel", { turn: turn.ticket }, true).catch(() => {});
  });
}
