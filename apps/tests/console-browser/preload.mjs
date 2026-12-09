/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

import assert from "node:assert/strict";

export async function installScenarioPreloads(session, { scenario, parameters, startupUrl, flags }) {
  const { send } = session;
  await send("Page.enable");

  if (flags.checksCancelRecovery) {
    const origin = new URL(startupUrl).origin;
    const response = await fetch(startupUrl);
    const instance = (await response.text()).match(/<meta name="console-instance" content="([0-9a-f]{32})">/)[1];
    await send("Page.addScriptToEvaluateOnNewDocument", { source: `
      if (location.origin === ${JSON.stringify(origin)}) {
        const fetchConsole = window.fetch.bind(window);
        const original = [41, 56];
        const run = { task_id: 101, revision: 1, goal: "Walk", state: "Interrupted", choices: [], executions: [1, 2] };
        const testReply = ${JSON.stringify(parameters[0])};
        const firstPending = testReply.startsWith("auto-first-");
        const confirmed = testReply === "confirmed" || testReply === "lost-reply";
        const first = { number: "4", state: "unconfirmed", evidence: "First cancellation did not confirm handback." };
        const pending = testReply === "pending";
        const repeated = testReply === "repeated" || testReply === "busy-history";
        const retry = { number: "5", state: confirmed ? "confirmed" : pending || testReply === "mismatched" ? "pending" : "unconfirmed" };
        const finalRetry = { number: "6", state: "confirmed" };
        sessionStorage.setItem("onboard-skill-original", JSON.stringify({
          original, instance: ${JSON.stringify(instance)}, action: "submit", manual: true, pending: false, settled: true,
        }));
        window.cancelWrites = [];
        window.cancelReads = [];
        window.cancelReadStatus = 503;
        window.cancelAutoReads = [];
        window.cancelOriginalBusyReplies = 0;
        window.cancelAutoReleased = firstPending;
        window.cancelAutoPhase = ["auto-unconfirmed", "auto-no-continuation"].includes(testReply)
          ? "awaiting-registration" : testReply === "auto-first-hidden" ? "older-read" : "pending";
        if (testReply === "auto-first-undispatched") window.cancelAutoPhase = "not-dispatched";
        if (testReply === "auto-first-wrong-number") window.cancelAutoPhase = "wrong-number";
        let cancelled = false;
        const retries = [];
        let holdHistory = repeated;
        const reply = body => new Response(JSON.stringify(body), { headers: { "Content-Type": "application/json" } });
        window.fetch = async (input, options) => {
          const path = new URL(input, location.href).pathname;
          if (path === "/api/preflight") return reply({ principal: "fixture", generation: 1 });
          if (path === "/api/original/submission") {
            if (!window.cancelOriginalBusy) return reply(run);
            window.cancelOriginalBusyReplies++;
            return new Response(JSON.stringify({ detail: "Original request lookup is busy." }), { status: 429 });
          }
          if (path === "/api/task-handbacks/101") {
            if (testReply.startsWith("auto-") && cancelled) {
              const phase = window.cancelAutoPhase;
              window.cancelAutoReads.push(phase);
              if (phase === "busy") return new Response(
                JSON.stringify({ detail: "Another task request is in progress." }), { status: 429 });
              if (phase === "awaiting-registration" && testReply !== "auto-no-continuation") {
                window.cancelAutoPhase = "pending";
              } else if (phase === "older-read") {
                window.cancelAutoPhase = "pending";
              }
              const cancellationSettled = phase === "confirmed";
              const released = window.cancelAutoReleased;
              const recovery = released ? { number: firstPending ? "2" : "3", handed_back: true } : null;
              const state = phase === "not-dispatched" ? "pending" : phase;
              const canRecover = !firstPending && !cancellationSettled;
              return reply({ task_id: 101, revision: 1, settled: released || cancellationSettled, executions: [
                { execution_id: 1, grant_owner: 1, grant: "1", device_generation: "1",
                  status: released ? "Handback confirmed" : "Handback unconfirmed",
                  release_recorded: true, recovery,
                  acquisition: released ? { handed_back: true } : null,
                  cancel: phase === "wrong-number" ? { number: "9", state: "confirmed" }
                    : phase === "older-read" ? null : firstPending
                    ? { number: "4", state, accepted: phase === "pending",
                        returned_to_starting_stand: phase === "confirmed" && testReply === "auto-first-ack-lost" } : first,
                  cancel_retry: firstPending || phase === "awaiting-registration" ? null : { number: "5", state },
                  handback_recovery_status: canRecover ? "ready" : null, recover_execution: canRecover ? "1" : null,
                  after_cancel_release: canRecover ? phase === "unconfirmed" ? "5" : "4" : null },
                { execution_id: 2, grant_owner: 1, status: "See handback for execution 1" },
              ] });
            }
            if (testReply === "read-failure" && cancelled) {
              const status = window.cancelReadStatus;
              if (status !== 200) return new Response(JSON.stringify({
                detail: status === 429 ? "Another task request is in progress." : "Task Runtime is unavailable.",
              }), { status });
              return reply({ task_id: 101, revision: 1, settled: false, executions: [
                { execution_id: 1, grant_owner: 1, grant: "1", device_generation: "1",
                  status: "Handback unconfirmed", release_recorded: true,
                  cancel: first, cancel_retry: retry, handback_recovery_status: "waiting_for_control" },
                { execution_id: 2, grant_owner: 1, status: "See handback for execution 1" },
              ] });
            }
            const resuming = pending && retries.at(-1)?.state === "pending";
            const previous = resuming ? first : retries.at(-1) ?? first;
            const ready = cancelled && (!retries.length || resuming || (repeated && retries.length === 1));
            return reply({ task_id: 101, revision: 1, settled: true, executions: [
              { execution_id: 1, grant_owner: 1, grant: "1", device_generation: "1",
                status: "Handback unconfirmed", release_recorded: true,
                recovery: { number: "3", handed_back: true }, cancel: cancelled ? first : null,
                cancel_retry: retries.at(-1) ?? null, handback_recovery_status: ready ? "ready" : "unavailable",
                after_cancel_release: ready ? previous.number : null, recover_execution: ready ? "1" : null },
              { execution_id: 2, grant_owner: 1, status: "See handback for execution 1",
                handback_recovery_status: "ready", recover_execution: "2" },
            ] });
          }
          if (path.startsWith("/api/task-handbacks/101/cancel-release/1/")) {
            cancelReads.push(path);
            if (holdHistory) {
              holdHistory = false;
              await new Promise(resolve => { window.finishHistory = resolve; });
              if (testReply === "busy-history") return new Response(JSON.stringify({ detail: "Another read is in progress." }), { status: 429 });
            }
            const receipt = retries.find(attempt => attempt.number === path.split("/").at(-1));
            return receipt ? reply(receipt) : new Response(null, { status: 404 });
          }
          if (path === "/api/motion/cancel" || path.startsWith("/api/motion/recover-handback/")) {
            const after = new Headers(options.headers).get("X-After-Cancel-Release");
            cancelWrites.push({ path, original: Array.from(options.body), after });
            if (path === "/api/motion/cancel") {
              cancelled = true;
              if (firstPending) {
                if (testReply === "auto-first-ack-lost") throw new TypeError("The cancellation reply was lost.");
                if (testReply === "auto-first-hidden-ack-lost") {
                  await new Promise(resolve => { window.dropCancelReply = resolve; });
                  throw new TypeError("The cancellation reply was lost while the page was hidden.");
                }
                if (testReply === "auto-first-no-number") return reply({ ...run, cancel: { state: "pending" } });
                if (testReply === "auto-first-retryable" && cancelWrites.length === 1) {
                  return new Response(JSON.stringify({ disposition: "PendingReconciliation" }), { status: 422 });
                }
                if (testReply === "auto-first-undispatched" && cancelWrites.length > 1) {
                  window.cancelAutoPhase = "confirmed";
                  throw new TypeError("The original cancellation retry reply was lost.");
                }
                return reply({ ...run, cancel: { number: "4", state: "pending", accepted: testReply !== "auto-first-undispatched" } });
              }
              return reply({ ...run, cancel: first });
            }
            if (!path.endsWith("/1")) return new Response(null, { status: 409 });
            if (after === "4" && !retries.length) {
              retries.push(retry);
              if (pending) throw new TypeError("Reply lost while the numbered attempt was pending.");
            } else if (after === "4" && pending && retries[0]?.state === "pending") {
              retries[0] = { ...retry, state: "confirmed" };
            } else if (after === "5" && repeated && retries.length === 1) retries.push(finalRetry);
            else return new Response(null, { status: 409 });
            if (testReply === "lost-reply" || retries.length === 2) throw new TypeError("The reply was lost after dispatch.");
            return reply({});
          }
          return fetchConsole(input, options);
        };
      }
    ` });
  }

  if (flags.checksHandbackRecovery) {
    const launch = new URL(startupUrl);
    assert.equal(launch.protocol, "http:");
    assert.equal(launch.hostname, "127.0.0.1");
    await send("Page.addScriptToEvaluateOnNewDocument", { source: `
      if (location.origin === ${JSON.stringify(launch.origin)}) {
        const fetchConsole = window.fetch.bind(window);
        const original = [41, 56];
        const execution = "18446744073709551615";
        const run = { task_id: 101, revision: 1, goal: "Walk", state: "Interrupted", choices: [], executions: [Number(execution)] };
        sessionStorage.setItem("onboard-skill-original", JSON.stringify({ original, action: "withdraw", pending: false }));
        window.handbackReplay = { status: null, original, posts: [] };
        const reply = body => new Response(JSON.stringify(body), { headers: { "Content-Type": "application/json" } });
        window.fetch = async (input, options) => {
          const path = new URL(input, location.href).pathname;
          if (path === "/api/preflight") return reply({ principal: "fixture", generation: 1 });
          if (path === "/api/original/submission") return reply(run);
          if (path === "/api/task-handbacks/101") {
            const settled = handbackReplay.posts.length > 0;
            return reply({ task_id: run.task_id, revision: run.revision, settled, executions: [{
              execution_id: run.executions[0], status: "Handback unconfirmed", release_recorded: true,
              handback_recovery_status: settled ? undefined : handbackReplay.status ?? undefined,
              recover_execution: !settled && handbackReplay.status === "ready" ? execution : null,
              recovery: settled ? { number: "2", handed_back: true } : null,
            }] });
          }
          if (path.startsWith("/api/motion/recover-handback/")) {
            handbackReplay.posts.push({ execution: path.split("/").at(-1), original: Array.from(options.body) });
            return reply({});
          }
          return fetchConsole(input, options);
        };
      }
    ` });
  }

  if (scenario === "preview") {
    await send("Page.addScriptToEvaluateOnNewDocument", { source: `
      window.previewCameraRequests = [];
      window.previewAssistantRequests = [];
      if (navigator.mediaDevices) {
        navigator.mediaDevices.getUserMedia = (constraints) => {
          window.previewCameraRequests.push(constraints);
          throw new DOMException("Unexpected capture request during preview", "NotAllowedError");
        };
      }
      const fetchConsole = window.fetch;
      window.fetch = function (path, options) {
        if (typeof path === "string" && path.startsWith("/api/realtime") && options?.method === "POST") {
          window.previewAssistantRequests.push(path);
        }
        return fetchConsole.apply(this, arguments);
      };
    ` });
  }

  if (scenario === "skill-availability") {
    await send("Page.addScriptToEvaluateOnNewDocument", { source: `
      const fetchConsole = window.fetch.bind(window);
      window.skillServiceReplay = { online: false, statuses: [], writes: [], prepareStatuses: [], taskStatuses: [] };
      const task = { task_id: 101, revision: 1, goal: "Walk", state: "Active", choices: [], executions: [1], next_step: 1 };
      const reply = body => new Response(JSON.stringify(body), { headers: { "Content-Type": "application/json" } });
      let skill;
      window.fetch = async (input, options) => {
        const path = new URL(input, location.href).pathname;
        if (path === "/api/preflight") {
          const response = skillServiceReplay.online
            ? reply({ principal: "fixture", generation: 1 }) : await fetchConsole(input, options);
          if (skillServiceReplay.holdPreflight) {
            skillServiceReplay.holdPreflight = false;
            await new Promise(resolve => { skillServiceReplay.releasePreflight = resolve; });
          }
          skillServiceReplay.statuses.push(response.status);
          return response;
        }
        if (path.startsWith("/api/motion/") && options?.method === "POST") skillServiceReplay.writes.push(path);
        if (path === "/api/motion/prepare") {
          if (!skillServiceReplay.online) {
            const response = await fetchConsole(input, options);
            skillServiceReplay.prepareStatuses.push(response.status);
            return response;
          }
          skillServiceReplay.prepareStatuses.push(200);
          skill = options.body;
          return reply({ original: [41, 56], request: [61, 63], manual: true, session: "fixture", heartbeat_ms: 60000 });
        }
        if (path === "/api/tasks/101") {
          const response = !skillServiceReplay.online ? await fetchConsole(input, options)
            : skillServiceReplay.taskBusy ? new Response("{}", { status: 429 }) : reply(task);
          if (skillServiceReplay.holdTask) {
            skillServiceReplay.holdTask = false;
            await new Promise(resolve => { skillServiceReplay.releaseTask = resolve; });
          }
          skillServiceReplay.taskStatuses.push(response.status);
          return response;
        }
        if (path === "/api/motion/submit" || path === "/api/original/submission") {
          return reply(task);
        }
        if (path === "/api/motion/start/prepare" && skillServiceReplay.holdSpeedPrepare) {
          skillServiceReplay.holdSpeedPrepare = false;
          await new Promise(resolve => { skillServiceReplay.releaseSpeedPrepare = resolve; });
          return reply({ original: [141, 156], request: [161, 163] });
        }
        if (path === "/api/task-handbacks/101") {
          const axes = ["forward_m_per_s", "lateral_m_per_s", "yaw_rad_per_s"];
          return reply({ task_id: 101, revision: 1, settled: false, executions: [{ execution_id: 1, grant_owner: 1, locomotion: {
            mode: skill, grant: "1", device_generation: "2", phase: "Walking",
            walk_control: Object.fromEntries(axes.map(axis => [axis, [-0.4, 0.4]])),
            last_adoption: { number: "3", transaction: { request: "3", generation: "2" },
              commanded_velocity: { forward_m_per_s: 0.1, lateral_m_per_s: 0, yaw_rad_per_s: 0 } },
          } }] });
        }
        return fetchConsole(input, options);
      };
    ` });
  }

  if (flags.checksVoiceMonitor) {
    await send("Page.addScriptToEvaluateOnNewDocument", { source: `
      const fetchConsole = window.fetch.bind(window);
      const getMedia = navigator.mediaDevices.getUserMedia.bind(navigator.mediaDevices);
      const start = AudioBufferSourceNode.prototype.start;
      const stop = AudioBufferSourceNode.prototype.stop;
      const Audio = window.AudioContext;
      const replay = window.voiceMonitorReplay = { opens: 0, inputs: [], complete: 0, playbacks: 0, stopped: 0, writes: [], images: [] };
      navigator.mediaDevices.getUserMedia = async (options) => {
        if (options.audio && replay.deny) throw new DOMException("Permission denied", "NotAllowedError");
        const stream = await getMedia(options);
        if (options.audio) replay.track = stream.getAudioTracks()[0];
        return stream;
      };
      window.AudioContext = class extends Audio {
        constructor(options) {
          super(options);
          if (!options) replay.output = this;
        }
      };
      AudioBufferSourceNode.prototype.start = function (...args) {
        replay.playbacks++;
        return start.apply(this, args);
      };
      AudioBufferSourceNode.prototype.stop = function (...args) {
        replay.stopped++;
        return stop.apply(this, args);
      };
      const sentAudio = new Set();
      const samples = Int16Array.from({ length: 4800 }, (_, i) => 400 * Math.sin(i * Math.PI / 12));
      const audio = btoa(String.fromCharCode(...new Uint8Array(samples.buffer)));
      const reply = body => new Response(JSON.stringify(body), { headers: { "Content-Type": "application/json" } });
      const task = { task_id: 101, revision: 1, goal: "Walk", state: "Active", choices: [], executions: [], next_step: 1 };
      window.fetch = async (input, options) => {
        const path = new URL(input, location.href).pathname;
        if (path === "/api/preflight") return reply({ principal: "fixture", generation: 1 });
        if (path === "/api/realtime/image") {
          const { turn, jpeg } = JSON.parse(options.body);
          replay.images.push({ turn, picture: jpeg !== null });
          return reply({});
        }
        if (path === "/api/realtime") {
          const { operation, turn } = JSON.parse(options.body);
          if (operation === "open") return reply({ state: "connecting", turn: String(++replay.opens) });
          if (operation === "update") return reply({});
          const number = Number(turn);
          if (operation === "cancel") return reply({ state: "closed" });
          if (operation === "audio") {
            replay.inputs.push(number);
            return reply({ state: "listening" });
          }
          if (number > replay.complete) return reply({ state: "listening" });
          const playback = sentAudio.has(number) ? undefined : audio;
          sentAudio.add(number);
          return reply({ state: "complete",
            motion: number === 2 ? { kind: "start", skill_id: "bipedal_walk" } : undefined,
            context_revision: number === 2 ? 0 : undefined,
            input_transcript: "Input " + number, assistant_text: "Output " + number,
            audio: playback, audio_pending: true, transcript_pending: false });
        }
        if (path.startsWith("/api/motion/") && options?.method === "POST") replay.writes.push(path);
        if (path === "/api/motion/prepare") return reply({ original: [41, 56], request: [61, 63] });
        if (path === "/api/motion/submit" || path === "/api/original/submission" || path === "/api/tasks/101") return reply(task);
        return fetchConsole(input, options);
      };
    ` });
  }

  if (scenario === "local-camera") {
    await send("Page.addScriptToEvaluateOnNewDocument", { source: `
      const getCamera = navigator.mediaDevices.getUserMedia.bind(navigator.mediaDevices);
      window.cameraRequests = [];
      window.cameraStreams = [];
      window.cameraAssistantWrites = [];
      const fetchConsole = window.fetch;
      window.fetch = function (path, options) {
        if (path === "/api/realtime/image" && options?.method === "POST") cameraAssistantWrites.push(path);
        return fetchConsole.apply(this, arguments);
      };
      navigator.mediaDevices.getUserMedia = async (constraints) => {
        window.cameraRequests.push(constraints);
        if (window.denyCamera) throw new DOMException("Permission denied", "NotAllowedError");
        const stream = await getCamera(constraints);
        window.cameraStreams.push(stream);
        if (window.deferCamera) await new Promise(resolve => { window.deliverCamera = resolve; });
        return stream;
      };
      const playCamera = HTMLMediaElement.prototype.play;
      HTMLMediaElement.prototype.play = function () {
        if (this.id === "camera-local" && window.deferCameraPlayback) {
          return new Promise(resolve => { window.deliverCameraPlayback = resolve; });
        }
        return playCamera.call(this);
      };
    ` });
  }

  if (flags.checksManualMotion) {
    await send("Page.addScriptToEvaluateOnNewDocument", { source: `
      const fetchConsole = window.fetch.bind(window);
      window.manualMotionReplay = { submits: [], starts: [], cancels: [] };
      const expiredCancel = ${flags.simulateExpiredCancel};
      const jsonResponse = (body, status = 200) => new Response(JSON.stringify(body), {
        status, headers: { "Content-Type": "application/json" },
      });
      window.fetch = async (input, options) => {
        const path = new URL(input, location.href).pathname;
        const voice = manualMotionReplay.voiceLeave;
        if (voice && path === "/api/motion/prepare") {
          const request = JSON.parse(options.body);
          voice.prepares.push(request);
          if (!request.recovery_only) await new Promise(resolve => { voice.releasePrepare = resolve; });
          return jsonResponse({ original: voice.original, request: [61, 63], skill: "fixture-walk", manual: true,
            session: "fixture-voice-session", heartbeat_ms: 60000 });
        }
        if (voice && path === "/api/motion/submit") {
          voice.submits.push(Array.from(options.body));
          return jsonResponse({ detail: "The fixture blocked an unexpected voice Submit after leaving." }, 409);
        }
        if (voice && path === "/api/motion/withdraw") {
          voice.withdrawals.push(Array.from(options.body));
          return jsonResponse({ disposition: "PreventedAdmission" });
        }
        if (path === "/api/motion/prepare" && manualMotionReplay.preparesAfterHandback !== undefined) {
          manualMotionReplay.preparesAfterHandback++;
          return jsonResponse({ detail: "The fixture blocked an unexpected Prepare after leaving." }, 409);
        }
        if (path === "/api/motion/submit") manualMotionReplay.submits.push(Array.from(options.body));
        if (path === "/api/motion/start/submit") manualMotionReplay.starts.push(Array.from(options.body));
        if (path === "/api/motion/cancel") manualMotionReplay.cancels.push(Array.from(options.body));
        const response = await fetchConsole(input, options);
        if (manualMotionReplay.holdSpeedPrepare && path === "/api/motion/start/prepare"
            && options.headers.get("Content-Type") === "application/json") {
          manualMotionReplay.holdSpeedPrepare = false;
          await new Promise(resolve => { manualMotionReplay.releaseSpeedPrepare = resolve; });
        }
        if (expiredCancel && response.ok && path === "/api/motion/cancel"
            && (await response.clone().json()).cancel?.state === "confirmed") {
          manualMotionReplay.cancelReplyLost = true;
          throw new TypeError("The fixture dropped the acknowledged Cancel response.");
        }
        if (expiredCancel && path === "/api/original/submission" && manualMotionReplay.expireLookup) {
          manualMotionReplay.expireLookup = false;
          manualMotionReplay.expired = true;
          return jsonResponse({ disposition: "Expired", detail: "The fixture expired the original Submit lookup." }, 422);
        }
        if (!response.ok || !path.startsWith("/api/task-handbacks/")) return response;
        if (manualMotionReplay.holdHandback) {
          manualMotionReplay.holdHandback = false;
          await new Promise(resolve => { manualMotionReplay.releaseHandback = resolve; });
        }
        const captured = response.clone().json();
        if (expiredCancel && manualMotionReplay.cancelReplyLost && !manualMotionReplay.expired) {
          const handback = await captured;
          const owner = handback.executions.find(item => item.cancel?.state === "confirmed");
          if (owner) {
            owner.grant_owner = null;
            manualMotionReplay.wrongOwner = true;
            manualMotionReplay.handback = handback;
            return jsonResponse(handback);
          }
        }
        void captured.then(value => { manualMotionReplay.handback = value; }).catch(() => {});
        return response;
      };
    ` });
  }
}
