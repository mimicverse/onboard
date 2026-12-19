/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

/**
 * Multimodal embodied voice UI bound to `robot-app` (`/api/voice/ws`).
 * - Scrollable conversation timeline (`voice-timeline.js`).
 * - Playback epoch + barge-in audio suppression dropping late PCM frames until `assistant_turn_start`.
 * - Monotonic `captureEpoch` mic capture lifecycle preventing leaked MediaStreams across async races.
 */

import { consoleInstance, createCatalogLoader, postJson } from "./api.js";
import { element, formatApiError, setStatusBanner, setText } from "./dom.js";
import { onAudioFlush } from "./media.js";
import { onAgentReply, onAgentStatus, onStateSnapshot } from "./stream.js";
import {
  MAX_HISTORY_ENTRIES,
  createAgentReplyDeduplicator,
  createVoiceTimeline,
  formatToolOutcomeText,
  formatVoiceAction,
} from "./voice-timeline.js";

export {
  MAX_HISTORY_ENTRIES,
  createAgentReplyDeduplicator,
  createVoiceTimeline,
  formatToolOutcomeText,
  formatVoiceAction,
};

const PCM16_BYTES_PER_SAMPLE = 2;

function normalizeAudioConfig(audio) {
  if (!audio || typeof audio !== "object") return null;
  const inputSampleRate = Number(audio.input_sample_rate);
  const outputSampleRate = Number(audio.output_sample_rate);
  const channels = Number(audio.channels);
  const inputChunkBytes = Number(audio.input_chunk_bytes);
  if (
    !Number.isInteger(inputSampleRate) ||
    inputSampleRate <= 0 ||
    !Number.isInteger(outputSampleRate) ||
    outputSampleRate <= 0 ||
    !Number.isInteger(channels) ||
    channels < 1 ||
    !Number.isInteger(inputChunkBytes) ||
    inputChunkBytes <= 0 ||
    audio.encoding !== "pcm" ||
    audio.sample_format !== "s16le"
  ) {
    return null;
  }
  const inputRoute = audio.input_route === "onboard" ? "onboard" : "browser";
  const outputRoute = audio.output_route === "onboard" ? "onboard" : "browser";
  return { inputSampleRate, outputSampleRate, channels, inputChunkBytes, inputRoute, outputRoute };
}

function collectVoiceDom() {
  return {
    toggleBtn: element("voice-open"),
    statePill: element("agent-state-pill"),
    statusEl: element("voice-status"),
    historyEl: element("voice-history"),
    clearHistoryBtn: element("voice-clear-history"),
    sessionBox: element("voice-session-box"),
    textForm: element("voice-text-form"),
    textInput: element("voice-text-input"),
    textSend: element("voice-text-send"),
    releaseOperatorBtn: element("agent-release-operator"),
  };
}

export function createVoiceAudioPlayer(state) {
  let playCtx = null;
  let nextPlayTime = 0;
  const activeSources = new Set();

  function clear() {
    for (const src of activeSources) {
      try {
        src.stop();
      } catch (err) {
        if (err?.name !== "InvalidStateError") {
          console.warn("Unexpected error stopping voice audio source:", err);
        }
      }
      src.disconnect();
    }
    activeSources.clear();
    nextPlayTime = 0;
    if (playCtx) {
      const closing = playCtx;
      playCtx = null;
      void closing.close().catch((err) => {
        console.warn("Failed to close voice playback AudioContext:", err);
      });
    }
  }

  function enqueuePcm16(buf, expectedEpoch = state.localAudioEpoch ?? 0) {
    const audio = state.negotiatedAudio;
    if (
      state.dropAudioUntilNextTurn ||
      expectedEpoch !== (state.localAudioEpoch ?? 0) ||
      !audio ||
      audio.outputRoute === "onboard" ||
      !state.speakerConsent ||
      typeof AudioContext === "undefined"
    ) {
      return false;
    }
    const frameBytes = audio.channels * PCM16_BYTES_PER_SAMPLE;
    if (!buf || buf.byteLength < frameBytes) return false;
    const frameCount = Math.floor(buf.byteLength / frameBytes);
    if (frameCount === 0) return false;
    try {
      if (!playCtx) {
        playCtx = new AudioContext({ sampleRate: audio.outputSampleRate });
        nextPlayTime = playCtx.currentTime;
      }
      if (playCtx.state === "suspended") {
        void playCtx.resume().catch((err) => {
          console.warn("Voice playback AudioContext resume blocked:", err);
        });
      }
      const pcm = new Int16Array(buf, 0, frameCount * audio.channels);
      const audioBuf = playCtx.createBuffer(audio.channels, frameCount, audio.outputSampleRate);
      for (let ch = 0; ch < audio.channels; ch++) {
        const channel = audioBuf.getChannelData(ch);
        for (let i = 0; i < frameCount; i++) {
          channel[i] = pcm[i * audio.channels + ch] / 32768;
        }
      }
      const src = playCtx.createBufferSource();
      src.buffer = audioBuf;
      src.connect(playCtx.destination);
      const startAt = Math.max(playCtx.currentTime, nextPlayTime);
      nextPlayTime = startAt + audioBuf.duration;
      activeSources.add(src);
      src.onended = () => {
        activeSources.delete(src);
        src.disconnect();
      };
      src.start(startAt);
      return true;
    } catch (err) {
      console.warn("Voice PCM16 playback failed; resetting AudioContext:", err);
      clear();
      return false;
    }
  }

  return { clear, enqueuePcm16 };
}

export function createVoiceMicCapturer(state, setVoiceStatus, deps = {}) {
  const getUserMedia =
    deps.getUserMedia || ((constraints) => navigator.mediaDevices?.getUserMedia(constraints));
  const AudioCtxCtor = deps.AudioContext || (typeof AudioContext !== "undefined" ? AudioContext : null);
  const WorkletCtor = deps.AudioWorkletNode || (typeof AudioWorkletNode !== "undefined" ? AudioWorkletNode : null);
  const openReadyState = deps.wsOpenState ?? (typeof WebSocket !== "undefined" ? WebSocket.OPEN : 1);

  let captureEpoch = 0;
  let activeAudioCtx = null;
  let activeMicStream = null;
  let activeCaptureNode = null;

  function releaseResources(stream, ctx, node) {
    if (node) {
      try {
        node.port?.postMessage(false);
        node.disconnect?.();
      } catch (err) {
        console.warn("Voice capture node cleanup warning:", err);
      }
    }
    if (stream) {
      for (const track of stream.getTracks()) track.stop();
    }
    if (ctx) {
      void Promise.resolve(ctx.close?.()).catch((err) => {
        console.warn("Failed to close voice capture AudioContext:", err);
      });
    }
  }

  function stop() {
    captureEpoch += 1;
    const node = activeCaptureNode;
    const stream = activeMicStream;
    const ctx = activeAudioCtx;
    activeCaptureNode = null;
    activeMicStream = null;
    activeAudioCtx = null;
    releaseResources(stream, ctx, node);
  }

  function isSessionStillValid(epoch, targetWs) {
    return (
      epoch === captureEpoch &&
      Boolean(state.micConsent) &&
      state.ws === targetWs &&
      targetWs?.readyState === openReadyState &&
      state.phase === "live"
    );
  }

  async function start() {
    const audio = state.negotiatedAudio;
    const targetWs = state.ws;
    if (audio?.inputRoute === "onboard") {
      stop();
      return;
    }
    if (
      !audio ||
      !state.micConsent ||
      !targetWs ||
      targetWs.readyState !== openReadyState ||
      state.phase !== "live" ||
      activeCaptureNode ||
      !getUserMedia ||
      !AudioCtxCtor ||
      !WorkletCtor
    ) {
      return;
    }
    captureEpoch += 1;
    const myEpoch = captureEpoch;
    let localStream = null;
    let localCtx = null;
    let localNode = null;
    try {
      localStream = await getUserMedia({
        audio: {
          echoCancellation: true,
          noiseSuppression: true,
          autoGainControl: true,
          channelCount: 1,
        },
      });
      if (!isSessionStillValid(myEpoch, targetWs)) {
        releaseResources(localStream, null, null);
        return;
      }
      localCtx = new AudioCtxCtor({ sampleRate: audio.inputSampleRate });
      await localCtx.audioWorklet.addModule("/voice-capture.js");
      if (!isSessionStillValid(myEpoch, targetWs)) {
        releaseResources(localStream, localCtx, null);
        return;
      }
      const source = localCtx.createMediaStreamSource(localStream);
      localNode = new WorkletCtor(localCtx, "onboard-voice-capture", {
        processorOptions: { chunkBytes: audio.inputChunkBytes },
      });
      localNode.port.onmessage = ({ data }) => {
        if (isSessionStillValid(myEpoch, targetWs) && data instanceof ArrayBuffer) {
          targetWs.send(data);
        }
      };
      source.connect(localNode);
      localNode.port.postMessage(true);
      activeMicStream = localStream;
      activeAudioCtx = localCtx;
      activeCaptureNode = localNode;
    } catch (err) {
      releaseResources(localStream, localCtx, localNode);
      if (myEpoch === captureEpoch) {
        console.warn("Microphone capture failed:", err);
        stop();
        setVoiceStatus("Microphone capture unavailable", "warn");
      }
    }
  }

  return {
    start,
    stop,
    isActive: () => Boolean(activeCaptureNode),
  };
}

function normalizeStatusTone(rawTone, fallback = "info") {
  return rawTone === "info" || rawTone === "warn" || rawTone === "error" ? rawTone : fallback;
}

export function applyVoiceStatusMessage(msg, ctx) {
  const { state, audioPlayer, micCapturer, setPhase, setVoiceStatus, onErrorNotice } = ctx;
  if (msg.audio !== undefined) {
    const parsed = normalizeAudioConfig(msg.audio);
    if (!parsed) {
      const errMsg = "Invalid audio configuration from server";
      state.negotiatedAudio = null;
      micCapturer.stop();
      audioPlayer.clear();
      onErrorNotice(errMsg, "error");
      setPhase("offline");
      setVoiceStatus(errMsg, "error");
      state.ws?.close?.();
      return;
    }
    if (
      state.negotiatedAudio &&
      (parsed.outputSampleRate !== state.negotiatedAudio.outputSampleRate ||
        parsed.channels !== state.negotiatedAudio.channels ||
        parsed.outputRoute !== state.negotiatedAudio.outputRoute)
    ) {
      audioPlayer.clear();
    }
    if (
      state.negotiatedAudio &&
      (parsed.inputSampleRate !== state.negotiatedAudio.inputSampleRate ||
        parsed.inputChunkBytes !== state.negotiatedAudio.inputChunkBytes ||
        parsed.inputRoute !== state.negotiatedAudio.inputRoute)
    ) {
      micCapturer.stop();
    }
    state.negotiatedAudio = parsed;
  }
  const text = String(msg.message || "");
  if (msg.state === "live") {
    if (!state.negotiatedAudio) {
      const errMsg = "Missing audio configuration from server";
      micCapturer.stop();
      audioPlayer.clear();
      onErrorNotice(errMsg, "error");
      setPhase("offline");
      setVoiceStatus(errMsg, "error");
      state.ws?.close?.();
      return;
    }
    setPhase("live");
    setVoiceStatus("");
    if (state.micConsent) void micCapturer.start();
  } else if (msg.state === "offline") {
    const tone = normalizeStatusTone(msg.tone, "warn");
    onErrorNotice(text, tone);
    micCapturer.stop();
    audioPlayer.clear();
    setPhase("offline");
    setVoiceStatus(text, tone);
  } else if (msg.state === "connecting") {
    setPhase("connecting");
    setVoiceStatus("");
  } else if (text) {
    const tone = normalizeStatusTone(msg.tone, "info");
    if (tone === "warn" || tone === "error") onErrorNotice(text, tone);
    setVoiceStatus(text, tone);
  }
}

export function createVoiceMessageHandlers(dom, ctx) {
  const { state, audioPlayer, replyDeduper = null } = ctx;
  const timeline = ctx.timeline || (dom.historyEl ? createVoiceTimeline(dom.historyEl) : null);

  function acceptAssistantTranscript(msg) {
    if (state.dropAudioUntilNextTurn) return false;
    if (
      typeof msg?.playback_epoch === "number" &&
      msg.playback_epoch !== (state.serverPlaybackEpoch ?? 0)
    ) {
      return false;
    }
    const msgRid = typeof msg?.response_id === "string" ? msg.response_id.trim() : "";
    const activeRid = typeof state.activeResponseId === "string" ? state.activeResponseId.trim() : "";
    return !activeRid || msgRid === activeRid;
  }

  return {
    barge_in_stop_audio(msg) {
      state.localAudioEpoch = (state.localAudioEpoch || 0) + 1;
      if (msg?.playback_epoch !== undefined && Number.isFinite(Number(msg.playback_epoch))) {
        state.serverPlaybackEpoch = Number(msg.playback_epoch);
      }
      state.dropAudioUntilNextTurn = true;
      state.activeResponseId = "";
      audioPlayer.clear();
    },
    transcript_user(msg) {
      timeline?.appendUser(msg.text || "", { source: "server" });
    },
    assistant_turn_start(msg) {
      if (msg?.playback_epoch !== undefined && Number.isFinite(Number(msg.playback_epoch))) {
        state.serverPlaybackEpoch = Number(msg.playback_epoch);
      }
      state.dropAudioUntilNextTurn = false;
      state.activeResponseId = typeof msg?.response_id === "string" ? msg.response_id.trim() : "";
      timeline?.startAssistantTurn(state.activeResponseId);
    },
    transcript_assistant_delta(msg) {
      if (!acceptAssistantTranscript(msg)) return;
      if (typeof msg.delta === "string" && msg.delta.length > 0) {
        if (
          replyDeduper &&
          !replyDeduper.accept({
            source: "ws",
            replySeq: msg.reply_seq,
            turnId: msg.response_id || "",
            kind: msg.kind || "",
            text: msg.delta,
            done: false,
          })
        ) {
          return;
        }
        timeline?.appendAssistantDelta(msg.delta, msg.response_id || "");
      }
    },
    transcript_assistant(msg) {
      if (!acceptAssistantTranscript(msg)) return;
      if (typeof msg.text === "string" && msg.text.length > 0) {
        if (
          replyDeduper &&
          !replyDeduper.accept({
            source: "ws",
            replySeq: msg.reply_seq,
            turnId: msg.response_id || "",
            kind: msg.kind || "",
            text: msg.text,
            done: true,
          })
        ) {
          return;
        }
        timeline?.finishAssistant(msg.text, msg.response_id || "");
      }
    },
    tool_action(msg) {
      const label = formatVoiceAction(msg.name, msg.motion, state.catalog);
      timeline?.recordToolAction({
        callId: msg.call_id,
        responseId: msg.response_id || "",
        name: msg.name || "",
        label,
      });
    },
    tool_outcome(msg) {
      timeline?.recordToolOutcome({
        callId: msg.call_id,
        responseId: msg.response_id || "",
        name: msg.name || "",
        status: msg.status || "unknown",
        message: msg.message || "",
        result: msg.result || null,
      });
    },
    status(msg) {
      applyVoiceStatusMessage(msg, ctx);
    },
  };
}

export function initVoicePanel(opts = {}) {
  const dom = collectVoiceDom();
  if (!dom.toggleBtn || dom.toggleBtn.disabled) return;

  const state = {
    ws: null,
    micConsent: false,
    speakerConsent: false,
    activeResponseId: "",
    phase: "offline",
    negotiatedAudio: null,
    catalog: [],
    localAudioEpoch: 0,
    serverPlaybackEpoch: 0,
    dropAudioUntilNextTurn: false,
    agentConnected: false,
  };

  const timeline = createVoiceTimeline(dom.historyEl);
  const replyDeduper = createAgentReplyDeduplicator();
  const ownsCatalogLoader = !opts?.catalogLoader;
  const catalogLoader = opts?.catalogLoader ?? createCatalogLoader();
  const unsubCatalog = catalogLoader.subscribe((skills) => {
    state.catalog = skills;
  });

  const setVoiceStatus = (msg, tone = "warn") => setStatusBanner(dom.statusEl, msg, tone);

  function setPhase(nextPhase) {
    state.phase = nextPhase;
    const isLive = state.phase === "live";
    const isConnecting = state.phase === "connecting";
    const textReady = isLive || state.agentConnected;
    dom.toggleBtn.setAttribute("aria-pressed", String(isLive || isConnecting));
    setText(dom.toggleBtn, isLive ? "Disconnect" : isConnecting ? "Connecting…" : "Connect");
    if (dom.statePill) {
      dom.statePill.dataset.state = textReady ? "available" : isConnecting ? "stale" : "idle";
      setText(
        dom.statePill,
        isLive ? "Live" : isConnecting ? "Connecting" : state.agentConnected ? "Ready" : "Offline",
      );
    }
    if (dom.sessionBox) dom.sessionBox.hidden = !textReady;
    if (dom.textInput) dom.textInput.disabled = !textReady;
    if (dom.textSend) dom.textSend.disabled = !textReady;
  }

  function applyAgentReply(reply) {
    if (!reply || typeof reply !== "object") return;
    const text = typeof reply.text === "string" ? reply.text : "";
    if (!text) return;
    const rid = String(reply.turn_id || "").trim();
    const done = Boolean(reply.done);
    if (
      !replyDeduper.accept({
        source: "sse",
        replySeq: reply.reply_seq,
        turnId: rid,
        kind: reply.kind || "",
        text,
        done,
      })
    ) {
      return;
    }
    if (!done) {
      timeline.appendAssistantDelta(text, rid);
    } else {
      timeline.finishAssistant(text, rid);
    }
  }

  const audioPlayer = createVoiceAudioPlayer(state);
  const micCapturer = createVoiceMicCapturer(state, setVoiceStatus);

  function disconnect(clearNotice = true) {
    micCapturer.stop();
    audioPlayer.clear();
    state.localAudioEpoch += 1;
    state.serverPlaybackEpoch = 0;
    state.activeResponseId = "";
    state.negotiatedAudio = null;
    state.dropAudioUntilNextTurn = false;
    if (state.ws) {
      const closing = state.ws;
      state.ws = null;
      closing.onclose = null;
      closing.onmessage = null;
      closing.close();
    }
    setPhase("offline");
    if (clearNotice) setVoiceStatus("");
  }

  function connect() {
    if (state.catalog.length === 0 && !catalogLoader.isLoaded()) {
      void catalogLoader.load({ force: false });
    }
    disconnect(true);
    state.localAudioEpoch += 1;
    state.serverPlaybackEpoch = 0;
    setPhase("connecting");
    const proto = window.location.protocol === "https:" ? "wss:" : "ws:";
    const sock = new WebSocket(
      `${proto}//${window.location.host}/api/voice/ws?instance=${encodeURIComponent(consoleInstance())}`,
    );
    sock.binaryType = "arraybuffer";
    state.ws = sock;
    let lastErrorNotice = "";
    let lastErrorTone = "warn";

    const handlers = createVoiceMessageHandlers(dom, {
      state,
      audioPlayer,
      micCapturer,
      timeline,
      replyDeduper,
      setPhase,
      setVoiceStatus,
      onErrorNotice: (msg, tone = "warn") => {
        lastErrorNotice = msg;
        lastErrorTone = normalizeStatusTone(tone, "warn");
      },
    });

    sock.onmessage = (ev) => {
      if (state.ws !== sock) return;
      if (ev.data instanceof ArrayBuffer) {
        audioPlayer.enqueuePcm16(ev.data, state.localAudioEpoch);
        return;
      }
      if (typeof ev.data !== "string") return;
      let msg;
      try {
        msg = JSON.parse(ev.data);
      } catch (err) {
        console.warn("Ignoring malformed JSON voice message:", err);
        return;
      }
      const handler = msg && typeof msg.type === "string" ? handlers[msg.type] : null;
      if (handler) handler(msg);
    };

    sock.onerror = () => {
      if (state.ws !== sock) return;
      lastErrorNotice = "Could not connect to agent";
      lastErrorTone = "warn";
    };
    sock.onclose = () => {
      if (state.ws === sock) {
        state.ws = null;
        state.localAudioEpoch += 1;
        state.serverPlaybackEpoch = 0;
        state.negotiatedAudio = null;
        state.dropAudioUntilNextTurn = false;
        micCapturer.stop();
        audioPlayer.clear();
        setPhase("offline");
        setVoiceStatus(lastErrorNotice || "", lastErrorNotice ? lastErrorTone : "warn");
      }
    };
  }

  dom.toggleBtn.addEventListener("click", () => {
    if (state.ws) disconnect(true);
    else connect();
  });

  dom.clearHistoryBtn?.addEventListener("click", () => timeline.clear());
  const unsubAudioFlush = onAudioFlush(() => {
    state.localAudioEpoch += 1;
    audioPlayer.clear();
  });
  dom.releaseOperatorBtn?.addEventListener("click", async () => {
    const res = await postJson("/api/agent/release-operator", {});
    if (res.ok) {
      dom.releaseOperatorBtn.hidden = true;
      setVoiceStatus("Control returned to agent", "info");
    } else {
      setVoiceStatus(formatApiError(res.data, "Could not return control to agent"), "warn");
    }
  });

  dom.textForm?.addEventListener("submit", async (e) => {
    e.preventDefault();
    const text = dom.textInput?.value?.trim();
    if (!text) return;
    if (state.ws && state.ws.readyState === WebSocket.OPEN) {
      timeline.appendUser(text, { source: "local" });
      state.ws.send(JSON.stringify({ type: "text_turn", text }));
      dom.textInput.value = "";
      return;
    }
    if (!state.agentConnected) return;
    timeline.appendUser(text, { source: "local" });
    dom.textInput.value = "";
    const res = await postJson("/api/agent/turn", { text });
    if (!res.ok) {
      setVoiceStatus(formatApiError(res.data, "Could not send message"), "warn");
    }
  });

  const unsubSnap = onStateSnapshot((snap) => {
    if (ownsCatalogLoader) catalogLoader.onSnapshot(snap);
    if (dom.releaseOperatorBtn) {
      dom.releaseOperatorBtn.hidden = snap.authority?.owner !== "operator";
    }
    const nextAgent = Boolean(snap.authority?.agent_connected);
    if (nextAgent !== state.agentConnected) {
      state.agentConnected = nextAgent;
      setPhase(state.phase);
    }
    if (!snap.media_streams) return;
    const nextMic = Boolean(snap.media_streams.mic_enabled);
    if (nextMic !== state.micConsent) {
      state.micConsent = nextMic;
      if (state.micConsent && state.ws && state.ws.readyState === WebSocket.OPEN && state.phase === "live") {
        void micCapturer.start();
      } else if (!state.micConsent) {
        micCapturer.stop();
      }
    }
    const nextSpeaker = Boolean(snap.media_streams.speaker_enabled);
    if (nextSpeaker !== state.speakerConsent) {
      state.speakerConsent = nextSpeaker;
      if (!state.speakerConsent) audioPlayer.clear();
    }
  });

  const unsubAgentReply = onAgentReply((reply) => applyAgentReply(reply));
  const unsubAgentStatus = onAgentStatus((status) => {
    if (Array.isArray(status?.recent_replies)) {
      for (const reply of status.recent_replies) applyAgentReply(reply);
    }
  });

  if (ownsCatalogLoader) void catalogLoader.load();

  return {
    stop() {
      disconnect(false);
      unsubAudioFlush();
      unsubSnap();
      unsubAgentReply();
      unsubAgentStatus();
      unsubCatalog();
      if (ownsCatalogLoader) catalogLoader.stop();
    },
  };
}
