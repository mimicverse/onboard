// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

/**
 * `@mimicverse/dsh-plugin-onboard` — embodied-agent Cordis plugin for
 * DeepSeek Harness 0.2.2-rc.5 + Cordis 4.1.0 over `robot-app` UDS HTTP/1.1 + SSE.
 */

import { randomUUID } from 'node:crypto'
import { createUserMessage, LlmError } from '@deepseek-ai/dsh-llm'
import { SessionId } from '@deepseek-ai/dsh-session'
import {
  AGENT_ENDPOINTS,
  AGENT_SSE_EVENTS,
  OnboardUdsClient,
  SESSION_HEADERS,
  abortableSleep,
} from './uds-client.mjs'
import {
  buildResetAuthority,
  buildSystemPrompt,
  capturePreStepVision,
  compactLiveState,
  computeAuthorityUpdate,
  computeCapabilityTransition,
  createInitialServerState,
  evaluatePreToolDecision,
  extractFinalTurnText,
  hasAuthorityInstanceChanged,
  isOperatorOwner,
  offloadRetainedImages,
  registerDynamicCapabilityTools,
  registerLocalHostTools,
  toSpeechText,
} from './plugin-helpers.mjs'

export { buildSystemPrompt, offloadRetainedImages }

export const name = '@mimicverse/dsh-plugin-onboard'
export const inject = ['agents', 'agentLoop', 'sessions', 'tools', 'systemPrompt', 'llm', 'attachments']

const DEFAULT_STARTUP_TIMEOUT_MS = 15_000
const DEFAULT_STARTUP_RETRY_MS = 100

/**
 * Apply `@mimicverse/dsh-plugin-onboard` to a Cordis context.
 */
export async function apply(ctx, config) {
  if (!config?.provider || !config?.model) {
    throw new TypeError('@mimicverse/dsh-plugin-onboard requires config.provider and config.model')
  }
  const logger = config.logger ?? console
  const client = config.client ?? new OnboardUdsClient({
    socketPath: config.socketPath ?? process.env.ONBOARD_AGENT_SOCK ?? '/run/onboard-app/agent.sock',
    logger,
  })
  const ownsClient = !config.client
  const pluginAbort = new AbortController()

  // Single monotonic server state driven by SSE + hard instance-mismatch checks on HTTP.
  const serverState = createInitialServerState()

  // Collapsed turn & tool-call state: ONE `turns` Map<turn, TurnState> + ONE `callSteps` Map<callId, StepSnapshot>.
  /** @type {Map<number, { binding: Readonly<any>, activeStep: Readonly<any> | null, accumulatedText: string }>} */
  const turns = new Map()
  /** @type {{ msgId: string, binding: Readonly<any> } | null} */
  let queuedTurn = null
  /** @type {Map<string, Readonly<any>>} */
  const callSteps = new Map()
  /** @type {Map<string, number>} */
  const allowedImageAttachments = new Map()
  /** @type {Map<string, { turn: number, step: number }>} */
  const streamAttempts = new Map()
  const dynamicToolMeta = new Map()
  let dynamicToolDisposers = []
  let localToolDisposers = []
  let replyQueue = Promise.resolve()
  let agentHandle = null
  let sseHandle = null
  let capabilityRefreshChain = Promise.resolve()
  let disposed = false

  function isBindingStale(binding) {
    return !binding
      || binding.instanceGen !== serverState.authority.instanceGen
      || binding.controlEpoch < serverState.authority.controlEpoch
  }

  function activeStepSnapshot() {
    let latest = null
    for (const entry of turns.values()) {
      if (entry.activeStep) latest = entry.activeStep
    }
    return latest
  }

  function cancelActiveTurns(reason) {
    queuedTurn = null
    try { agentHandle?.agent?.cancel({ kind: 'hook', reason }) } catch {}
  }

  function resetServerInstance(payload, reason) {
    const res = buildResetAuthority(serverState.authority, payload)
    serverState.authority = res.authority
    serverState.latestExecution = null
    client.resetPool?.()
    cancelActiveTurns(reason)
    return res.bootChanged
  }

  function applyAuthority(payload, { cancelOnEpochAdvance = false, ownerOverride = undefined } = {}) {
    if (hasAuthorityInstanceChanged(serverState.authority, payload)) {
      const bootChanged = resetServerInstance(payload, 'instance_restarted')
      return { accepted: false, instanceChanged: true, bootChanged, epochAdvanced: false }
    }
    const res = computeAuthorityUpdate(serverState.authority, payload, { ownerOverride })
    if (!res.accepted) return { ...res, bootChanged: false }
    serverState.authority = res.authority
    if (cancelOnEpochAdvance && res.epochAdvanced) {
      cancelActiveTurns('authority_revoked')
    }
    return { ...res, bootChanged: false }
  }

  function enqueueReply(payload, turnSeq, bindingInstanceGen) {
    replyQueue = replyQueue.then(async () => {
      if (disposed || pluginAbort.signal.aborted) return
      if (bindingInstanceGen !== undefined && bindingInstanceGen !== serverState.authority.instanceGen) return
      if (payload.control_epoch < serverState.authority.controlEpoch) return
      if (turnSeq !== undefined && turnSeq !== serverState.latestTurnSeq) return
      try {
        await client.postReply(payload, { signal: pluginAbort.signal })
      } catch (err) {
        if (!disposed && !pluginAbort.signal.aborted) {
          logger?.warn?.(`[onboard-plugin] POST ${AGENT_ENDPOINTS.REPLY} failed:`, err?.message ?? err)
        }
      }
    })
    return replyQueue
  }

  function isAttachmentVisionAuthorized(attachmentId) {
    if (!serverState.capability.aiVisionAllowed) return false
    const gen = allowedImageAttachments.get(attachmentId)
    return gen !== undefined && gen === serverState.visionAuthGen
  }

  function redactUnauthorizedSessionImages() {
    const agent = agentHandle?.agent
    if (!agent) return false
    return offloadRetainedImages(agent.session, isAttachmentVisionAuthorized)
  }

  function commitCapabilityOrVision({
    revision,
    aiVisionAllowed: nextAllowed,
    aiVisionGen: nextVisionGen,
    cameraGen: nextCameraGen,
    capabilities: nextCaps,
    bumpSchema = false,
    bumpVision = false,
  }) {
    const nextSchemaSeq = bumpSchema ? serverState.capability.schemaSeq + 1 : serverState.capability.schemaSeq
    const nextVisionSeq = bumpVision ? serverState.capability.visionSeq + 1 : serverState.capability.visionSeq
    const nextSeq = (bumpSchema || bumpVision) ? serverState.capability.seq + 1 : serverState.capability.seq
    const tr = computeCapabilityTransition(serverState.capability, {
      seq: nextSeq,
      schemaSeq: nextSchemaSeq,
      visionSeq: nextVisionSeq,
      instanceGen: serverState.authority.instanceGen,
      revision,
      aiVisionAllowed: nextAllowed,
      aiVisionGen: nextVisionGen,
      cameraGen: nextCameraGen,
      capabilities: nextCaps,
    })
    serverState.capability = tr.snapshot

    if (tr.shouldCancel) {
      serverState.visionAuthGen += 1
      allowedImageAttachments.clear()
      const agent = agentHandle?.agent
      if (agent) {
        const reason = tr.revoked ? 'vision_revoked' : 'vision_gen_changed'
        try { agent.cancel({ kind: 'hook', reason }) } catch {}
        try { redactUnauthorizedSessionImages() } catch {}
        void agent.whenIdle().then(() => {
          if (!disposed) { try { redactUnauthorizedSessionImages() } catch {} }
        }, () => {})
      }
    } else {
      if (tr.visionGenChanged) serverState.visionAuthGen += 1
      if (!serverState.capability.aiVisionAllowed) {
        allowedImageAttachments.clear()
        try { redactUnauthorizedSessionImages() } catch {}
      }
    }
    if (nextCaps !== undefined && nextCaps !== null) syncDynamicTools(nextCaps)
  }

  function disposeDynamicTools() {
    const disposers = dynamicToolDisposers
    dynamicToolDisposers = []
    dynamicToolMeta.clear()
    for (const dispose of disposers) {
      try { dispose() } catch {}
    }
  }

  const toolHooks = {
    client,
    callStepBindings: callSteps,
    getLatestExecution: (stateObj) => {
      if (!serverState.latestExecution) return null
      if (stateObj && hasAuthorityInstanceChanged(serverState.authority, stateObj)) return null
      return serverState.latestExecution
    },
    isVisionStillAuthorized: (expectedGen) =>
      serverState.capability.aiVisionAllowed && serverState.visionAuthGen === expectedGen,
    allowAttachment: (id, gen) => allowedImageAttachments.set(id, gen),
  }

  function syncDynamicTools(caps) {
    disposeDynamicTools()
    const { disposers, metaMap } = registerDynamicCapabilityTools(ctx, caps, toolHooks)
    dynamicToolDisposers.push(...disposers)
    for (const [k, v] of metaMap) dynamicToolMeta.set(k, v)
  }

  /** Fetch `GET /agent/capabilities` and atomically apply if `(instanceGen, schemaSeq)` is still current,
   *  preserving any newer SSE vision state if `visionSeq` advanced during the in-flight GET. */
  function refreshCapabilities() {
    const run = async () => {
      if (disposed || pluginAbort.signal.aborted) return serverState.capability.capabilities
      const capturedInstanceGen = serverState.authority.instanceGen
      const capturedSchemaSeq = serverState.capability.schemaSeq
      const capturedVisionSeq = serverState.capability.visionSeq
      const nextCaps = await client.getCapabilities({ signal: pluginAbort.signal })
      if (disposed || pluginAbort.signal.aborted) return serverState.capability.capabilities
      if (serverState.authority.instanceGen !== capturedInstanceGen || serverState.capability.schemaSeq !== capturedSchemaSeq) {
        return serverState.capability.capabilities
      }

      applyAuthority(nextCaps)

      const visionAdvanced = serverState.capability.visionSeq !== capturedVisionSeq
      const hdrVisionGen = nextCaps?.[SESSION_HEADERS]?.visionGen
      const fetchedVisionGen = typeof nextCaps?.ai_vision_gen === 'number'
        ? nextCaps.ai_vision_gen
        : (typeof hdrVisionGen === 'number' ? hdrVisionGen : undefined)

      commitCapabilityOrVision({
        revision: String(nextCaps?.capability_revision ?? ''),
        aiVisionAllowed: visionAdvanced ? serverState.capability.aiVisionAllowed : Boolean(nextCaps?.ai_vision_allowed),
        aiVisionGen: visionAdvanced ? serverState.capability.aiVisionGen : fetchedVisionGen,
        cameraGen: visionAdvanced ? serverState.capability.cameraGen : nextCaps?.camera_gen,
        capabilities: nextCaps,
      })
      return nextCaps
    }
    const result = capabilityRefreshChain.then(run, run)
    capabilityRefreshChain = result.then(() => undefined, () => undefined)
    return result
  }

  function triggerCapabilityRefresh(label) {
    void refreshCapabilities().catch((err) => {
      if (!disposed) logger?.warn?.(`[onboard-plugin] capability refresh ${label} failed:`, err)
    })
  }

  async function loadInitialCapabilities() {
    const deadlineMs = Date.now() + (config.startupTimeoutMs ?? DEFAULT_STARTUP_TIMEOUT_MS)
    let lastError
    while (!disposed && !pluginAbort.signal.aborted) {
      try {
        await refreshCapabilities()
        try {
          const initialState = await client.getState({ signal: pluginAbort.signal })
          applyAuthority(initialState)
        } catch {
          // Non-fatal at startup; SSE `connected` and `agent/pre-step` will populate state.
        }
        return
      } catch (err) {
        lastError = err
        if (Date.now() >= deadlineMs || pluginAbort.signal.aborted) break
        try { await abortableSleep(DEFAULT_STARTUP_RETRY_MS, pluginAbort.signal) } catch { break }
      }
    }
    throw lastError ?? new Error(`Failed to load initial ${AGENT_ENDPOINTS.CAPABILITIES}`)
  }

  // 1. Register zero-hardcode dynamic system prompt section.
  const disposePromptSection = ctx.systemPrompt.section({
    name: 'onboard:embodiment',
    order: 100,
    interpolate: false,
    text: () => buildSystemPrompt(serverState.capability.capabilities, {
      owner: serverState.authority.owner,
      controlEpoch: serverState.authority.controlEpoch,
      capabilityRevision: serverState.capability.revision,
      aiVisionAllowed: serverState.capability.aiVisionAllowed,
    }),
  })

  // 2. Register Host-local tools (`wait`, `read_state`, `capture_camera`).
  localToolDisposers.push(...registerLocalHostTools(ctx, toolHooks))

  // 3. Monotonic `llm/stream` privacy gate keyed off `visionAuthGen` (`aiVisionGen` + `aiVisionAllowed`).
  const disposeLlmGate = ctx.on('llm/stream', (options, next) => {
    for (const message of options.messages) {
      for (const block of message.content) {
        if (block.type === 'image' && block.offloaded !== true) {
          const attachmentId = String(block.attachment.attachmentId)
          if (!isAttachmentVisionAuthorized(attachmentId)) {
            throw new LlmError(
              'Blocked outgoing LLM request containing unauthorized image block (ai_vision_allowed is false or vision generation revoked).',
              'UNSUPPORTED_CONTENT',
            )
          }
        }
      }
    }
    return next()
  })

  // 4. Fetch initial capabilities & register dynamic tools BEFORE creating the agent.
  if (config.autoConnect !== false) {
    await loadInitialCapabilities()
  }

  // 5. Create the single embodied Agent via `ctx.agents.create`.
  const sessionId = SessionId(config.sessionId ?? `onboard-${randomUUID()}`)
  const agentOptions = {
    provider: config.provider,
    model: config.model,
    ...(config.reasoningEffort !== undefined ? { reasoningEffort: config.reasoningEffort } : {}),
    ...(config.maxTokens !== undefined ? { maxTokens: config.maxTokens } : {}),
  }

  function resolveTurnState(turn, messages) {
    const existing = turns.get(turn)
    if (existing) return existing
    let binding = null
    if (queuedTurn) {
      for (const msg of messages) {
        if (String(msg.id) === queuedTurn.msgId) {
          binding = queuedTurn.binding
          queuedTurn = null
          break
        }
      }
    }
    if (!binding) {
      const seq = ++serverState.latestTurnSeq
      binding = Object.freeze({
        turnSeq: seq,
        turnId: `local-turn-${turn}`,
        instanceGen: serverState.authority.instanceGen,
        controlEpoch: serverState.authority.controlEpoch,
        ownerMode: isOperatorOwner(serverState.authority.owner) ? 'read_only_operator_active' : 'agent_motion',
        source: 'local',
        preferSpeech: false,
        includeVision: undefined,
      })
    }
    const entry = { binding, activeStep: null, accumulatedText: '' }
    turns.set(turn, entry)
    return entry
  }

  agentHandle = await ctx.agents.create({
    sessionId,
    agentOptions,
    setup(agentCtx, agent) {
      // A. `agent/pre-step`: fence stale authority, offload revoked images, inject fresh live state.
      agentCtx.on('agent/pre-step', async ({ messages, turn, step, signal }, next) => {
        const turnState = resolveTurnState(turn, messages)
        const turnBinding = turnState.binding

        if (isBindingStale(turnBinding)) return { kind: 'reject' }
        redactUnauthorizedSessionImages()

        let liveState
        try {
          liveState = await client.getState({ signal })
        } catch (err) {
          if (signal.aborted) throw err
          liveState = {
            error: err instanceof Error ? err.message : String(err),
            owner: serverState.authority.owner,
            control_epoch: serverState.authority.controlEpoch,
          }
        }
        signal.throwIfAborted()

        const authUpd = applyAuthority(liveState)
        if (authUpd.instanceChanged) {
          if (authUpd.bootChanged) triggerCapabilityRefresh('after boot change')
          return { kind: 'reject' }
        }
        if (isBindingStale(turnBinding)) return { kind: 'reject' }

        const effectiveOwnerMode =
          turnBinding.ownerMode === 'read_only_operator_active' || isOperatorOwner(serverState.authority.owner)
            ? 'read_only_operator_active'
            : 'agent_motion'

        const capSnap = serverState.capability
        const frozenStep = Object.freeze({
          agentTurn: turn,
          agentStep: step,
          turnId: turnBinding.turnId,
          instanceGen: turnBinding.instanceGen,
          controlEpoch: turnBinding.controlEpoch,
          capabilityRevision: capSnap.revision,
          ownerMode: effectiveOwnerMode,
          visionAuthGen: serverState.visionAuthGen,
          aiVisionAllowed: capSnap.aiVisionAllowed,
          aiVisionGen: capSnap.aiVisionGen,
          cameraGen: capSnap.cameraGen,
        })
        turnState.activeStep = frozenStep

        const stateSnapshot = {
          turn_id: frozenStep.turnId,
          step,
          control_epoch: frozenStep.controlEpoch,
          capability_revision: frozenStep.capabilityRevision,
          owner_mode: frozenStep.ownerMode,
          ai_vision_allowed: frozenStep.aiVisionAllowed,
          state: compactLiveState(liveState, toolHooks.getLatestExecution(liveState)),
        }

        /** @type {Array<any>} */
        const stateBlocks = []
        await capturePreStepVision({
          client,
          attachments: ctx.attachments,
          signal,
          frozenStep,
          turnBinding,
          liveState,
          autoVisionOnTurn: config.autoVisionOnTurn,
          isVisionStillAuthorized: toolHooks.isVisionStillAuthorized,
          allowAttachment: toolHooks.allowAttachment,
          stateSnapshot,
          stateBlocks,
        })

        stateBlocks.unshift({ type: 'text', text: `[onboard_live_state]\n${JSON.stringify(stateSnapshot)}` })
        const stateMessage = createUserMessage({
          content: stateBlocks,
          source: { kind: 'onboard-state' },
        })

        const decision = await next()
        if (decision.kind === 'reject') return decision
        return {
          ...decision,
          messages: [...decision.messages, stateMessage],
        }
      })

      // B. `tools/pre-execute`: standard PreToolDecision (`allow | deny | cancel`).
      agentCtx.on('tools/pre-execute', async (exec, next) => {
        if (exec.signal.aborted) return { kind: 'cancel' }
        const stepBinding = activeStepSnapshot()
        if (!stepBinding) return { kind: 'cancel' }
        const decision = evaluatePreToolDecision(exec.name, stepBinding, serverState, dynamicToolMeta, isBindingStale)
        if (decision) return decision
        callSteps.set(String(exec.callId), stepBinding)
        return next()
      })

      // C. Clean up per-call snapshot once tool result settles.
      agentCtx.on('tools/result', (exec) => {
        callSteps.delete(String(exec.callId))
      })

      // D. Stream live assistant text deltas back via `POST /agent/reply`.
      agentCtx.on('agent/assistant-stream', ({ frame }) => {
        if (frame.type === 'start') {
          streamAttempts.set(String(frame.attemptId), { turn: frame.turn, step: frame.step })
          return
        }
        if (frame.type === 'chunk') {
          if (frame.chunk.type !== 'text-delta' || !frame.chunk.text) return
          const meta = streamAttempts.get(String(frame.attemptId))
          if (!meta) return
          const turnState = turns.get(meta.turn)
          const binding = turnState?.binding
          if (isBindingStale(binding) || binding.turnSeq !== serverState.latestTurnSeq) return
          turnState.accumulatedText += frame.chunk.text
          void enqueueReply({
            turn_id: binding.turnId,
            control_epoch: binding.controlEpoch,
            kind: 'delta',
            text: frame.chunk.text,
            done: false,
          }, binding.turnSeq, binding.instanceGen)
          return
        }
        if (frame.type === 'end') {
          streamAttempts.delete(String(frame.attemptId))
        }
      })

      // E. Clean up turn state on `step/end` and `turn/end` and send final reply.
      agentCtx.on('session/event', (session, event) => {
        if (session !== agent.session) return
        if (event.type === 'step/end') {
          const turnState = turns.get(event.data?.turn)
          if (turnState?.activeStep?.agentStep === event.data?.step) {
            turnState.activeStep = null
          }
          return
        }
        if (event.type === 'turn/end') {
          const turn = event.data?.turn
          const reason = event.data?.reason
          const turnState = turns.get(turn)
          turns.delete(turn)
          const binding = turnState?.binding
          const accumulated = turnState?.accumulatedText ?? ''
          if (isBindingStale(binding) || binding.turnSeq !== serverState.latestTurnSeq) return

          if (reason?.kind === 'completed' || reason?.kind === 'max-tokens') {
            const finalText = extractFinalTurnText(session, turn) || accumulated
            /** @type {{ turn_id: string, control_epoch: number, kind: 'final', text: string, speech_text?: string, done: boolean }} */
            const replyPayload = {
              turn_id: binding.turnId,
              control_epoch: binding.controlEpoch,
              kind: 'final',
              text: finalText,
              done: true,
            }
            if (binding.preferSpeech && finalText.length > 0) {
              replyPayload.speech_text = toSpeechText(finalText)
            }
            void enqueueReply(replyPayload, binding.turnSeq, binding.instanceGen)
          } else if (reason?.kind === 'error') {
            void enqueueReply({
              turn_id: binding.turnId,
              control_epoch: binding.controlEpoch,
              kind: 'status',
              text: `Turn failed: ${reason.error?.message ?? 'unknown turn error'}`,
              done: true,
            }, binding.turnSeq, binding.instanceGen)
          }
        }
      })
    },
  })

  const agent = agentHandle.agent

  // 6. Single SSE-driven monotonic server state updater.
  function handleSseEvent({ event, data }) {
    if (disposed || !data || typeof data !== 'object') return

    switch (event) {
      case AGENT_SSE_EVENTS.CONNECTED: {
        const nextEpoch = typeof data.control_epoch === 'number' ? data.control_epoch : null
        const isReconnect = serverState.sseDisconnectedSinceConnect || serverState.authority.hostSessionId !== null
        const instanceChanged = hasAuthorityInstanceChanged(serverState.authority, data)
          || (isReconnect && nextEpoch !== null && nextEpoch < serverState.authority.controlEpoch)
        serverState.sseDisconnectedSinceConnect = false
        let bootChanged = false
        if (instanceChanged || isReconnect) {
          bootChanged = resetServerInstance(data, instanceChanged ? 'instance_restarted' : 'session_reconnected')
        } else {
          applyAuthority(data)
        }
        const incomingRev = typeof data.capability_revision === 'string' ? data.capability_revision : ''
        const revChanged = Boolean(incomingRev && incomingRev !== serverState.capability.revision)
        const nextVisionGen = typeof data.ai_vision_gen === 'number' ? data.ai_vision_gen : undefined
        const visionChanged = Boolean(data.ai_vision_allowed) !== serverState.capability.aiVisionAllowed
          || (nextVisionGen !== undefined && nextVisionGen !== serverState.capability.aiVisionGen)
        commitCapabilityOrVision({
          revision: incomingRev || serverState.capability.revision,
          aiVisionAllowed: Boolean(data.ai_vision_allowed),
          aiVisionGen: nextVisionGen,
          cameraGen: data.camera_gen,
          bumpSchema: bootChanged || revChanged,
          bumpVision: visionChanged,
        })
        if (bootChanged || revChanged) {
          triggerCapabilityRefresh('on connected')
        }
        break
      }

      case AGENT_SSE_EVENTS.USER_TURN: {
        const ownerMode = data.owner_mode === 'read_only_operator_active' ? 'read_only_operator_active' : 'agent_motion'
        const upd = applyAuthority(data, {
          ownerOverride: ownerMode === 'read_only_operator_active' ? 'operator' : undefined,
        })
        if (upd.instanceChanged) {
          if (upd.bootChanged) triggerCapabilityRefresh('on user_turn')
        } else if (!upd.accepted) {
          return
        }
        const turnEpoch = serverState.authority.controlEpoch
        const turnId = typeof data.turn_id === 'string' && data.turn_id.length > 0 ? data.turn_id : `turn-${randomUUID()}`
        const text = typeof data.text === 'string' ? data.text : ''

        // CRITICAL INVARIANT: ALWAYS cancel any in-flight/queued turn BEFORE enqueuing the new turn!
        agent.cancel({ kind: 'hook', reason: 'authority_revoked' })
        const userMsg = createUserMessage({ content: [{ type: 'text', text }], source: { kind: 'user' } })
        const turnSeq = ++serverState.latestTurnSeq
        queuedTurn = {
          msgId: String(userMsg.id),
          binding: Object.freeze({
            turnSeq,
            turnId,
            instanceGen: serverState.authority.instanceGen,
            controlEpoch: turnEpoch,
            ownerMode,
            source: typeof data.source === 'string' ? data.source : 'text',
            preferSpeech: Boolean(data.prefer_speech),
            includeVision: typeof data.include_vision === 'boolean' ? data.include_vision : undefined,
          }),
        }
        agent.followup(userMsg)
        break
      }

      case AGENT_SSE_EVENTS.CONTROL_EPOCH_CHANGED: {
        const upd = applyAuthority(data, { cancelOnEpochAdvance: true })
        if (upd.instanceChanged && upd.bootChanged) {
          triggerCapabilityRefresh('on epoch change')
        }
        break
      }

      case AGENT_SSE_EVENTS.VISION_CHANGED: {
        const nextAllowed = typeof data.ai_vision_allowed === 'boolean'
          ? data.ai_vision_allowed
          : serverState.capability.aiVisionAllowed
        const nextVisionGen = typeof data.ai_vision_gen === 'number' ? data.ai_vision_gen : undefined
        commitCapabilityOrVision({
          aiVisionAllowed: nextAllowed,
          aiVisionGen: nextVisionGen,
          cameraGen: data.camera_gen,
          bumpVision: true,
        })
        break
      }

      case AGENT_SSE_EVENTS.CAPABILITIES_CHANGED: {
        const nextRev = typeof data.capability_revision === 'string' ? data.capability_revision : ''
        const nextAllowed = typeof data.ai_vision_allowed === 'boolean'
          ? data.ai_vision_allowed
          : serverState.capability.aiVisionAllowed
        const nextVisionGen = typeof data.ai_vision_gen === 'number' ? data.ai_vision_gen : undefined
        const revChanged = Boolean(nextRev && nextRev !== serverState.capability.revision) || !serverState.capability.capabilities
        commitCapabilityOrVision({
          revision: nextRev || serverState.capability.revision,
          aiVisionAllowed: nextAllowed,
          aiVisionGen: nextVisionGen,
          cameraGen: data.camera_gen,
          bumpSchema: true,
          bumpVision: true,
        })
        if (revChanged) {
          triggerCapabilityRefresh('on capabilities_changed')
        }
        break
      }

      case AGENT_SSE_EVENTS.EXECUTION_UPDATED: {
        if (
          hasAuthorityInstanceChanged(serverState.authority, data)
          || hasAuthorityInstanceChanged(serverState.authority, data.live_state)
        ) {
          break
        }
        const evEpoch = typeof data.control_epoch === 'number'
          ? data.control_epoch
          : (typeof data.live_state?.control_epoch === 'number' ? data.live_state.control_epoch : null)
        if (evEpoch !== null && evEpoch < serverState.authority.controlEpoch) break
        if (evEpoch !== null && data.live_state && typeof data.live_state === 'object') {
          const upd = applyAuthority({ ...data.live_state, control_epoch: evEpoch })
          if (!upd.accepted) break
        }
        serverState.latestExecution = {
          execution_id: data.execution_id ?? null,
          request_id: data.request_id ?? null,
          status: data.status ?? 'unknown',
          live_state: data.live_state ?? null,
        }
        break
      }

      case AGENT_SSE_EVENTS.ESTOP_CONFIRMED: {
        serverState.lastEstopConfirmed = data
        agent.cancel({ kind: 'hook', reason: 'estop_confirmed' })
        break
      }

      default:
        break
    }
  }

  // 7. Start SSE event stream subscription (outbound UDS).
  const sseConnected = Promise.withResolvers()
  if (config.autoConnect !== false) {
    sseHandle = client.subscribeEvents({
      onConnect() {
        sseConnected.resolve()
      },
      onEvent: handleSseEvent,
      onDisconnect(err) {
        if (disposed) return
        serverState.sseDisconnectedSinceConnect = true
        client.resetPool?.()
        resetServerInstance(null, 'sse_disconnected')
        if (err) logger?.warn?.('[onboard-plugin] UDS SSE disconnected, reconnecting:', err.message)
      },
    }, { signal: pluginAbort.signal })
  } else {
    sseConnected.resolve()
  }

  // 8. Expose clean runtime handle on ctx for `start.mjs` and tests.
  const controller = {
    agent,
    client,
    ready: sseConnected.promise,
    refreshCapabilities: () => refreshCapabilities(),
    flushReplies: () => replyQueue,
    getState() {
      return {
        bootId: serverState.authority.bootId,
        appInstanceId: serverState.authority.appInstanceId,
        hostSessionId: serverState.authority.hostSessionId,
        instanceGen: serverState.authority.instanceGen,
        capabilitySeq: serverState.capability.seq,
        capabilityRevision: serverState.capability.revision,
        controlEpoch: serverState.authority.controlEpoch,
        owner: serverState.authority.owner,
        aiVisionAllowed: serverState.capability.aiVisionAllowed,
        aiVisionGen: serverState.capability.aiVisionGen,
        cameraGen: serverState.capability.cameraGen,
        visionAuthGen: serverState.visionAuthGen,
        latestExecution: serverState.latestExecution,
        lastEstopConfirmed: serverState.lastEstopConfirmed,
        registeredTools: ctx.tools.schemas(agent).map(t => t.name),
      }
    },
  }
  ctx.provide('onboard', controller)

  // 9. Clean async teardown on Cordis disposal (zero dangling handles!).
  ctx.effect(() => async () => {
    disposed = true
    pluginAbort.abort(new Error('onboard plugin disposed'))
    if (sseHandle) { await sseHandle.stop().catch(() => {}); sseHandle = null }
    disposeDynamicTools()
    for (const dispose of localToolDisposers) { try { dispose() } catch {} }
    localToolDisposers = []
    try { disposePromptSection() } catch {}
    try { disposeLlmGate() } catch {}
    if (agentHandle) { const h = agentHandle; agentHandle = null; await h.dispose().catch(() => {}) }
    if (ownsClient) client.close()
    await replyQueue.catch(() => {})
  }, 'onboard plugin resources')
}
