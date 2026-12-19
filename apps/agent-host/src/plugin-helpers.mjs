// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

/**
 * Pure projection, monotonic state transition, redaction, and Cordis tool-registration
 * helpers for `@mimicverse/dsh-plugin-onboard`. Zero hardcoded skills, joints, or limits.
 */

import { randomUUID } from 'node:crypto'
import { SESSION_HEADERS, UdsHttpError, abortableSleep } from './uds-client.mjs'

export const HOST_TOOL_NAMES = new Set(['wait', 'read_state', 'capture_camera'])
export const ESTOP_TOOL_NAMES = new Set(['emergency_stop', 'estop'])

export function isOperatorOwner(owner) {
  return owner === 'operator' || owner === 'operator_pending' || owner === 'operator_takeover_pending'
}
export const WAIT_DURATION_MS_POLICY = Object.freeze({
  min: 1,
  max: 30_000,
  defaultMs: 100,
})

export function buildSystemPrompt(capabilities, runtimeMeta = {}) {
  const lines = [
    'You are the embodied agent controlling a physical robot.',
    'Interact with the robot exclusively through the declared tools.',
    '',
    'Operational and Safety Invariants:',
    '- Never invent or assume skill names, joint names, or physical limits outside the projected robot specification below.',
    '- Every step provides a fresh live robot state snapshot; verify outcomes from observed state rather than assuming prior commands succeeded.',
    '- When owner_mode is "read_only_operator_active" (or owner is "operator" or "operator_takeover_pending"), a human operator holds physical control: answer read-only and do not call ordinary motion tools (emergency_stop remains unconditionally available).',
    '- If an action returns status "unknown", stop sending further motion commands in that domain until explicitly stopped or cleared.',
    '- When ai_vision_allowed is false, camera access is disabled; never fabricate visual observations.',
    '- Keep replies concise, factual, and grounded in observed sensor and robot state.',
  ]

  if (!capabilities) {
    lines.push('', 'Robot Capabilities: awaiting initial specification from the robot.')
    return lines.join('\n')
  }

  const effectiveRev = runtimeMeta.capabilityRevision ?? capabilities.capability_revision ?? 'unknown'
  const effectiveVision = runtimeMeta.aiVisionAllowed !== undefined
    ? Boolean(runtimeMeta.aiVisionAllowed)
    : Boolean(capabilities.ai_vision_allowed)
  lines.push(
    '',
    'Robot Specification:',
    `- capability_revision: ${String(effectiveRev)}`,
    `- boot_id: ${String(capabilities.boot_id ?? 'unknown')}`,
    `- hal_boot_id: ${String(capabilities.hal_boot_id ?? 'unknown')}`,
    `- urdf_sha256: ${String(capabilities.urdf_sha256 ?? 'unknown')}`,
    `- ai_vision_allowed: ${effectiveVision}`,
  )
  if (runtimeMeta.owner !== undefined) {
    lines.push(`- current_owner: ${String(runtimeMeta.owner)}`)
  }
  if (capabilities.kinematics !== undefined) {
    lines.push('', 'Kinematics (URDF):', JSON.stringify(capabilities.kinematics, null, 2))
  }
  if (capabilities.camera_mount !== undefined) {
    lines.push('', 'Camera Mount:', JSON.stringify(capabilities.camera_mount, null, 2))
  }
  if (capabilities.tactile_mounts !== undefined) {
    lines.push('', 'Tactile & Pressure Mounts:', JSON.stringify(capabilities.tactile_mounts, null, 2))
  }
  if (Array.isArray(capabilities.skills) && capabilities.skills.length > 0) {
    lines.push('', 'Approved Skills:', JSON.stringify(capabilities.skills, null, 2))
  } else {
    lines.push('', 'Approved Skills: []')
  }
  if (Array.isArray(capabilities.tools) && capabilities.tools.length > 0) {
    const projectedNames = capabilities.tools.map(t => t?.name).filter(Boolean)
    lines.push('', `Projected Hardware Tools: ${projectedNames.join(', ')}`)
  }
  return lines.join('\n')
}

export function createInitialServerState() {
  return {
    authority: Object.freeze({
      instanceGen: 1,
      bootId: null,
      appInstanceId: null,
      hostSessionId: null,
      controlEpoch: 0,
      owner: 'idle',
    }),
    capability: Object.freeze({
      seq: 0,
      schemaSeq: 0,
      visionSeq: 0,
      instanceGen: 1,
      revision: '',
      aiVisionAllowed: false,
      aiVisionGen: null,
      cameraGen: null,
      capabilities: null,
    }),
    visionAuthGen: 1,
    latestTurnSeq: 0,
    sseDisconnectedSinceConnect: false,
    latestExecution: null,
    lastEstopConfirmed: null,
  }
}

export function evaluatePreToolDecision(toolName, stepBinding, serverState, dynamicToolMeta, isBindingStale) {
  if (isBindingStale(stepBinding)) return { kind: 'cancel' }

  if (toolName === 'capture_camera') {
    if (
      !serverState.capability.aiVisionAllowed
      || !stepBinding.aiVisionAllowed
      || stepBinding.visionAuthGen !== serverState.visionAuthGen
    ) {
      return {
        kind: 'deny',
        reason: 'Camera capture denied: ai_vision_allowed is false or vision authorization changed.',
        info: { name: 'VisionRevokedError', code: 'VISION_DISABLED' },
      }
    }
    return null
  }

  if (toolName === 'wait' || toolName === 'read_state') return null

  const meta = dynamicToolMeta.get(toolName)
  if (meta?.estop === true) return null

  if (
    stepBinding.capabilityRevision !== serverState.capability.revision
    || (meta && meta.capabilityRevision !== stepBinding.capabilityRevision)
  ) {
    return {
      kind: 'deny',
      reason: `Stale capability_revision: step bound to "${stepBinding.capabilityRevision}", current revision is "${serverState.capability.revision}". Re-observe updated capabilities before acting.`,
      info: { name: 'StaleCapabilityError', code: 'STALE_CAPABILITY_REVISION' },
    }
  }

  const readOnly = meta?.readOnly === true
  if (!readOnly && (stepBinding.ownerMode === 'read_only_operator_active' || isOperatorOwner(serverState.authority.owner))) {
    return {
      kind: 'deny',
      reason: 'Motion tool blocked: a human operator currently holds control (read_only_operator_active). Respond read-only without moving hardware.',
      info: { name: 'OperatorActiveError', code: 'READ_ONLY_OPERATOR_ACTIVE' },
    }
  }

  return null
}

export function readInstanceTag(val) {
  if (val === null || val === undefined) return null
  const text = String(val).trim()
  return text.length > 0 ? text : null
}

export function extractInstanceTags(payload) {
  if (!payload || typeof payload !== 'object') {
    return { bootId: null, appInstanceId: null, hostSessionId: null }
  }
  const hdrs = payload[SESSION_HEADERS]
  return {
    bootId: readInstanceTag(payload.boot_id ?? hdrs?.bootId),
    appInstanceId: readInstanceTag(payload.instance_id ?? hdrs?.appInstanceId),
    hostSessionId: readInstanceTag(payload.host_session_id),
  }
}

export function hasAuthorityInstanceChanged(authority, payload) {
  const tags = extractInstanceTags(payload)
  return (tags.bootId !== null && authority.bootId !== null && tags.bootId !== authority.bootId)
    || (tags.appInstanceId !== null && authority.appInstanceId !== null && tags.appInstanceId !== authority.appInstanceId)
    || (tags.hostSessionId !== null && authority.hostSessionId !== null && tags.hostSessionId !== authority.hostSessionId)
}

export function buildResetAuthority(authority, payload) {
  const tags = extractInstanceTags(payload)
  const hdrEpoch = payload?.[SESSION_HEADERS]?.controlEpoch
  const incomingEpoch = typeof payload?.control_epoch === 'number'
    ? payload.control_epoch
    : (typeof hdrEpoch === 'number' ? hdrEpoch : null)
  const next = Object.freeze({
    instanceGen: authority.instanceGen + 1,
    bootId: tags.bootId ?? authority.bootId,
    appInstanceId: tags.appInstanceId ?? authority.appInstanceId,
    hostSessionId: tags.hostSessionId ?? authority.hostSessionId,
    controlEpoch: incomingEpoch !== null ? incomingEpoch : authority.controlEpoch,
    owner: typeof payload?.owner === 'string' ? payload.owner : (payload ? 'idle' : authority.owner),
  })
  const bootChanged = authority.bootId !== null && next.bootId !== null && next.bootId !== authority.bootId
  return { authority: next, bootChanged }
}

export function computeAuthorityUpdate(authority, payload, { ownerOverride = undefined } = {}) {
  if (!payload || typeof payload !== 'object') {
    return { accepted: false, stale: false, instanceChanged: false, epochAdvanced: false, authority }
  }
  if (hasAuthorityInstanceChanged(authority, payload)) {
    return { accepted: false, stale: false, instanceChanged: true, epochAdvanced: false, authority }
  }
  const hdrEpoch = payload[SESSION_HEADERS]?.controlEpoch
  const incomingEpoch = typeof payload.control_epoch === 'number'
    ? payload.control_epoch
    : (typeof hdrEpoch === 'number' ? hdrEpoch : null)
  if (incomingEpoch !== null && incomingEpoch < authority.controlEpoch) {
    return { accepted: false, stale: true, instanceChanged: false, epochAdvanced: false, authority }
  }
  const tags = extractInstanceTags(payload)
  const nextEpoch = incomingEpoch !== null ? incomingEpoch : authority.controlEpoch
  const epochAdvanced = nextEpoch > authority.controlEpoch
  const nextOwner = typeof ownerOverride === 'string'
    ? ownerOverride
    : (typeof payload.owner === 'string' ? payload.owner : authority.owner)
  const next = Object.freeze({
    instanceGen: authority.instanceGen,
    bootId: tags.bootId ?? authority.bootId,
    appInstanceId: tags.appInstanceId ?? authority.appInstanceId,
    hostSessionId: tags.hostSessionId ?? authority.hostSessionId,
    controlEpoch: nextEpoch,
    owner: nextOwner,
  })
  return { accepted: true, stale: false, instanceChanged: false, epochAdvanced, authority: next }
}

export function computeCapabilityTransition(prevSnap, {
  seq,
  schemaSeq,
  visionSeq,
  instanceGen,
  revision,
  aiVisionAllowed,
  aiVisionGen,
  cameraGen,
  capabilities,
}) {
  const prevAllowed = prevSnap.aiVisionAllowed
  const prevVisionGen = prevSnap.aiVisionGen ?? null
  const prevCamGen = prevSnap.cameraGen ?? null
  const resolvedAllowed = aiVisionAllowed !== undefined ? Boolean(aiVisionAllowed) : prevAllowed
  const visionGenProvided = aiVisionGen !== undefined && aiVisionGen !== null
  const resolvedVisionGen = visionGenProvided ? aiVisionGen : prevVisionGen
  const camGenProvided = cameraGen !== undefined && cameraGen !== null
  const resolvedCamGen = camGenProvided ? cameraGen : prevCamGen

  // Key privacy revocation strictly off `aiVisionAllowed` + `aiVisionGen`
  // (so `web_preview` / `recorder` `camera_gen` bumps never cancel turns).
  const revoked = prevAllowed && !resolvedAllowed
  const visionGenChanged = visionGenProvided
    && prevVisionGen !== null
    && resolvedVisionGen !== prevVisionGen

  const snapshot = Object.freeze({
    seq,
    schemaSeq: schemaSeq ?? prevSnap.schemaSeq ?? 0,
    visionSeq: visionSeq ?? prevSnap.visionSeq ?? 0,
    instanceGen,
    revision: revision !== undefined ? String(revision) : prevSnap.revision,
    aiVisionAllowed: resolvedAllowed,
    aiVisionGen: resolvedVisionGen,
    cameraGen: resolvedCamGen,
    capabilities: capabilities !== undefined ? capabilities : prevSnap.capabilities,
  })
  return {
    snapshot,
    revoked,
    visionGenChanged,
    shouldCancel: revoked || (visionGenChanged && (prevAllowed || resolvedAllowed)),
  }
}

/**
 * Shallow-project server-authoritative live robot state without duplicating server-side
 * staleness computation, optionally attaching the latest async execution summary.
 */
export function compactLiveState(state, latestExecution) {
  /** @type {Record<string, any>} */
  const out = {}
  if (state && typeof state === 'object') {
    for (const [key, val] of Object.entries(state)) {
      if (val !== undefined) out[key] = val
    }
  }
  if (latestExecution) {
    out.latest_execution = latestExecution
  }
  return out
}

export function isFrameVisionAuthorized(frozenStep, frame, isVisionStillAuthorized) {
  if (!isVisionStillAuthorized(frozenStep.visionAuthGen)) return false
  if (frozenStep.aiVisionGen !== null && frame.visionGen !== null && frame.visionGen !== undefined) {
    return frame.visionGen === frozenStep.aiVisionGen
  }
  return true
}

/**
 * Single authoritative camera capture + attachment authorization pipeline enforcing both
 * pre-fetch and post-save TOCTOU privacy barriers (shared by `capturePreStepVision` and
 * `capture_camera.execute`).
 */
export async function captureAuthorizedCameraFrame({
  client,
  attachments,
  signal,
  binding,
  isVisionStillAuthorized,
  allowAttachment,
  buildName,
  throwOnRevoked = false,
}) {
  if (!binding || !binding.aiVisionAllowed) {
    if (throwOnRevoked) {
      throw new Error('Camera capture denied: ai_vision_allowed is false for this step.')
    }
    return null
  }
  if (!isVisionStillAuthorized(binding.visionAuthGen)) {
    if (throwOnRevoked) {
      throw new Error('Camera capture aborted: vision authorization was revoked.')
    }
    return null
  }
  const frame = await client.getCameraJpeg({ signal })
  signal.throwIfAborted()
  if (!isFrameVisionAuthorized(binding, frame, isVisionStillAuthorized)) {
    if (throwOnRevoked) {
      throw new Error('Camera capture rejected: frame belongs to a superseded vision generation.')
    }
    return null
  }
  const ref = await attachments.saveImage({
    data: frame.bytes,
    mediaType: 'image/jpeg',
    name: buildName(frame),
  })
  signal.throwIfAborted()
  if (!isVisionStillAuthorized(binding.visionAuthGen)) {
    if (throwOnRevoked) {
      throw new Error('Camera capture aborted: vision authorization was revoked after save.')
    }
    return null
  }
  allowAttachment(String(ref.attachmentId), binding.visionAuthGen)
  return {
    ref,
    meta: {
      boot_id: frame.bootId,
      camera_gen: frame.cameraGen,
      frame_seq: frame.frameSeq,
      frame_ts_ns: frame.frameTsNs,
      body_sample_ns: frame.bodySampleNs,
      skew_ms: frame.skewMs,
    },
  }
}

export async function capturePreStepVision({
  client,
  attachments,
  signal,
  frozenStep,
  turnBinding,
  liveState,
  autoVisionOnTurn,
  isVisionStillAuthorized,
  allowAttachment,
  stateSnapshot,
  stateBlocks,
}) {
  const shouldCapture =
    frozenStep.aiVisionAllowed
    && isVisionStillAuthorized(frozenStep.visionAuthGen)
    && (
      turnBinding.includeVision === true
      || (
        frozenStep.agentStep === 1
        && turnBinding.includeVision !== false
        && autoVisionOnTurn !== false
        && liveState?.vision?.fresh !== false
        && liveState?.vision?.ready !== false
      )
    )
  if (!shouldCapture) return
  try {
    const captured = await captureAuthorizedCameraFrame({
      client,
      attachments,
      signal,
      binding: frozenStep,
      isVisionStillAuthorized,
      allowAttachment,
      buildName: (frame) => `step-${frozenStep.agentTurn}-${frozenStep.agentStep}-frame-${frame.frameSeq ?? 0}.jpg`,
      throwOnRevoked: false,
    })
    if (!captured) return
    stateSnapshot.camera_frame = captured.meta
    stateBlocks.push({ type: 'image', attachment: captured.ref })
  } catch (err) {
    if (signal.aborted) throw err
    stateSnapshot.camera_frame = err instanceof UdsHttpError
      ? { unavailable: true, status: err.status }
      : { unavailable: true, error: err instanceof Error ? err.message : String(err) }
  }
}

export function normalizeParameterSchema(raw) {
  if (!raw || typeof raw !== 'object' || Array.isArray(raw)) {
    return { type: 'object', properties: {}, additionalProperties: false }
  }
  const cloned = structuredClone(raw)
  if (cloned.type !== 'object') cloned.type = 'object'
  if (!cloned.properties || typeof cloned.properties !== 'object' || Array.isArray(cloned.properties)) {
    cloned.properties = {}
  }
  return cloned
}

export function offloadRetainedImages(session, shouldKeep = () => false) {
  const targets = []
  for (const seq of session.surface.nodes) {
    const event = session.eventAt(seq)
    if (!event || (event.type !== 'user/message' && event.type !== 'tool/result')) continue
    const message = session.deriveEventMessage(event)
    if (!message) continue
    const imageIndexes = []
    let imageIndex = 0
    for (const block of message.content) {
      if (block.type === 'image') {
        if (block.offloaded !== true && !shouldKeep(String(block.attachment.attachmentId))) {
          imageIndexes.push(imageIndex)
        }
        imageIndex += 1
      }
    }
    if (imageIndexes.length > 0) {
      targets.push({ seq, imageIndexes })
    }
  }
  if (targets.length === 0) return false
  session.append('image/offload', { targets })
  return true
}

export function toSpeechText(text) {
  return text
    .replace(/```[\s\S]*?```/g, ' ')
    .replace(/[`*_#>]+/g, '')
    .replace(/\s+/g, ' ')
    .trim()
}

export function extractFinalTurnText(session, turn) {
  const nodes = session.surface.nodes
  for (let i = nodes.length - 1; i >= 0; i -= 1) {
    const event = session.eventAt(nodes[i])
    if (!event || event.type !== 'assistant/message') continue
    if (event.data?.turn !== turn) continue
    const blocks = event.data?.message?.content ?? []
    const text = blocks
      .filter(block => block.type === 'text' && typeof block.text === 'string')
      .map(block => block.text)
      .join('')
      .trim()
    if (text.length > 0) return text
  }
  return ''
}

export function isEstopToolSpec(toolSpec) {
  if (!toolSpec || typeof toolSpec !== 'object') return false
  const hasExplicitKind = typeof toolSpec.kind === 'string' && toolSpec.kind.trim().length > 0
  const hasExplicitEstop = typeof toolSpec.estop === 'boolean'
  if (hasExplicitKind || hasExplicitEstop) {
    if (toolSpec.estop === false) return false
    return toolSpec.kind === 'estop' || toolSpec.estop === true
  }
  return ESTOP_TOOL_NAMES.has(String(toolSpec.name ?? ''))
}

export function isReadOnlyToolSpec(toolSpec) {
  return toolSpec?.mutating === false || toolSpec?.read_only === true
}

export function registerLocalHostTools(ctx, hooks) {
  const disposers = []
  const { min: waitMinMs, max: waitMaxMs, defaultMs: waitDefaultMs } = WAIT_DURATION_MS_POLICY

  disposers.push(ctx.tools.register({
    name: 'wait',
    description: `Sleep locally on the agent host for a bounded duration (${waitMinMs}-${waitMaxMs} ms) without calling hardware. Immediately abortable if control authority changes.`,
    parameters: {
      type: 'object',
      properties: {
        ms: {
          type: 'number',
          minimum: waitMinMs,
          maximum: waitMaxMs,
          description: `Duration to wait in milliseconds (${waitMinMs}..${waitMaxMs}; defaults to ${waitDefaultMs} ms).`,
        },
      },
      required: ['ms'],
      additionalProperties: false,
    },
    output: {
      schema: {
        type: 'object',
        properties: { ok: { type: 'boolean' }, waited_ms: { type: 'number' } },
        required: ['ok', 'waited_ms'],
        additionalProperties: false,
      },
      render(_args, value) {
        return [{ type: 'text', text: JSON.stringify(value) }]
      },
    },
    async execute(args, exec) {
      const callKey = String(exec.callId)
      try {
        const rawMs = typeof args === 'object' && args !== null ? Number(args.ms) : NaN
        const clampedMs = Number.isFinite(rawMs)
          ? Math.max(waitMinMs, Math.min(waitMaxMs, Math.round(rawMs)))
          : waitDefaultMs
        const started = Date.now()
        await abortableSleep(clampedMs, exec.signal)
        return { ok: true, waited_ms: Date.now() - started }
      } finally {
        hooks?.callStepBindings?.delete(callKey)
      }
    },
  }))

  disposers.push(ctx.tools.register({
    name: 'read_state',
    description: 'Fetch the current live robot state snapshot. Read-only and safe during operator control.',
    parameters: { type: 'object', properties: {}, additionalProperties: false },
    output: {
      schema: {
        type: 'object',
        properties: {
          ok: { type: 'boolean' },
          state: { type: 'object', additionalProperties: true },
        },
        required: ['ok', 'state'],
        additionalProperties: false,
      },
      render(_args, value) {
        return [{ type: 'text', text: JSON.stringify(value) }]
      },
    },
    async execute(_args, exec) {
      const callKey = String(exec.callId)
      try {
        const state = await hooks.client.getState({ signal: exec.signal })
        return { ok: true, state: compactLiveState(state, hooks.getLatestExecution(state)) }
      } finally {
        hooks?.callStepBindings?.delete(callKey)
      }
    },
  }))

  disposers.push(ctx.tools.register({
    name: 'capture_camera',
    description: 'Capture the latest live JPEG camera frame when ai_vision_allowed is true.',
    parameters: { type: 'object', properties: {}, additionalProperties: false },
    output: {
      schema: {
        type: 'object',
        properties: {
          ok: { type: 'boolean' },
          boot_id: { oneOf: [{ type: 'string' }, { type: 'null' }] },
          camera_gen: { oneOf: [{ type: 'number' }, { type: 'null' }] },
          frame_seq: { oneOf: [{ type: 'number' }, { type: 'null' }] },
          frame_ts_ns: { oneOf: [{ type: 'string' }, { type: 'null' }] },
          body_sample_ns: { oneOf: [{ type: 'string' }, { type: 'null' }] },
          skew_ms: { oneOf: [{ type: 'number' }, { type: 'null' }] },
          attachment: { type: 'object', additionalProperties: true },
        },
        required: ['ok', 'attachment'],
        additionalProperties: true,
      },
      render(_args, value) {
        const rec = /** @type {Record<string, any>} */ (value)
        const meta = {
          ok: rec.ok,
          boot_id: rec.boot_id ?? null,
          camera_gen: rec.camera_gen ?? null,
          frame_seq: rec.frame_seq ?? null,
          frame_ts_ns: rec.frame_ts_ns ?? null,
          body_sample_ns: rec.body_sample_ns ?? null,
          skew_ms: rec.skew_ms ?? null,
        }
        const blocks = [{ type: 'text', text: JSON.stringify(meta) }]
        if (rec.attachment && typeof rec.attachment === 'object') {
          blocks.push({ type: 'image', attachment: rec.attachment })
        }
        return blocks
      },
    },
    async execute(_args, exec) {
      const callKey = String(exec.callId)
      try {
        const binding = hooks.callStepBindings.get(callKey)
        const captured = await captureAuthorizedCameraFrame({
          client: hooks.client,
          attachments: ctx.attachments,
          signal: exec.signal,
          binding,
          isVisionStillAuthorized: hooks.isVisionStillAuthorized,
          allowAttachment: hooks.allowAttachment,
          buildName: (frame) => `camera-seq-${frame.frameSeq ?? 'live'}.jpg`,
          throwOnRevoked: true,
        })
        return {
          ok: true,
          ...captured.meta,
          attachment: captured.ref,
        }
      } finally {
        hooks?.callStepBindings?.delete(callKey)
      }
    },
  }))

  return disposers
}

export function registerDynamicCapabilityTools(ctx, caps, hooks) {
  const registeredCapRev = String(caps?.capability_revision ?? '')
  const projectedTools = Array.isArray(caps?.tools) ? caps.tools : []
  const disposers = []
  const metaMap = new Map()

  for (const spec of projectedTools) {
    if (!spec || typeof spec.name !== 'string' || spec.name.length === 0) continue
    if (HOST_TOOL_NAMES.has(spec.name)) continue

    const estop = isEstopToolSpec(spec)
    const readOnly = isReadOnlyToolSpec(spec)
    const toolName = spec.name
    const description = typeof spec.description === 'string' && spec.description.length > 0
      ? spec.description
      : `Invoke projected robot tool "${toolName}".`
    const parameters = normalizeParameterSchema(spec.parameters)

    metaMap.set(toolName, { readOnly, estop, capabilityRevision: registeredCapRev })

    const disposer = ctx.tools.register({
      name: toolName,
      description,
      parameters,
      output: {
        schema: {
          type: 'object',
          properties: { ok: { type: 'boolean' }, status: { type: 'string' } },
          required: ['ok', 'status'],
          additionalProperties: true,
        },
        render(_args, value) {
          return [{ type: 'text', text: JSON.stringify(value) }]
        },
      },
      async execute(args, exec) {
        const callKey = String(exec.callId)
        try {
          const binding = hooks.callStepBindings.get(callKey)
          if (!binding) {
            throw new Error(`No step binding captured for tool "${toolName}".`)
          }
          const callArgs = args && typeof args === 'object' && !Array.isArray(args) ? args : {}

          if (estop) {
            const reason = typeof callArgs.reason === 'string' && callArgs.reason.length > 0
              ? callArgs.reason
              : `agent_estop:${binding.turnId}`
            const res = await hooks.client.postEstop(reason, { signal: exec.signal })
            return { ok: true, status: String(res?.status ?? 'estop_dispatched'), ...res }
          }

          if (binding.capabilityRevision !== registeredCapRev) {
            throw new Error(
              `Stale capability_revision for tool "${toolName}": step="${binding.capabilityRevision}", registered="${registeredCapRev}".`,
            )
          }

          const formatActionResult = (actionResp, httpStatus = null) => ({
            ok: Boolean(actionResp?.ok),
            status: String(
              actionResp?.status ??
                (actionResp?.ok ? 'completed' : httpStatus === 504 ? 'unknown' : 'rejected'),
            ),
            ...(httpStatus !== null ? { http_status: httpStatus } : {}),
            ...(actionResp?.execution_id !== undefined ? { execution_id: actionResp.execution_id } : {}),
            ...(actionResp?.code !== undefined ? { code: actionResp.code } : {}),
            ...(actionResp?.generation !== undefined ? { generation: actionResp.generation } : {}),
            ...(actionResp?.details !== undefined ? { details: actionResp.details } : {}),
            ...(actionResp?.live_state !== undefined ? { live_state: actionResp.live_state } : {}),
            ...(actionResp?.contract !== undefined ? { contract: actionResp.contract } : {}),
            ...(actionResp?.error !== undefined ? { error: actionResp.error } : {}),
          })

          try {
            const actionResp = await hooks.client.postAction({
              request_id: randomUUID(),
              turn_id: binding.turnId,
              expected_control_epoch: binding.controlEpoch,
              expected_capability_revision: registeredCapRev,
              tool: toolName,
              args: callArgs,
            }, { signal: exec.signal })
            return formatActionResult(actionResp)
          } catch (err) {
            // P1-23: Preserve structured 409/504 compensation/rejection payloads from /agent/actions
            // as honest tool results instead of losing details in a generic exception string.
            if (
              err?.name === 'UdsHttpError' &&
              (err.status === 409 || err.status === 504) &&
              err.body &&
              typeof err.body === 'object'
            ) {
              return formatActionResult(
                {
                  ...err.body,
                  ok: false,
                  ...(err.body.error === undefined ? { error: err.message } : {}),
                },
                err.status,
              )
            }
            throw err
          }
        } finally {
          hooks.callStepBindings.delete(callKey)
        }
      },
    })
    disposers.push(disposer)
  }

  return { disposers, metaMap }
}
