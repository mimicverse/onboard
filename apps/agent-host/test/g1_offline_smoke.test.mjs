// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

/**
 * Offline G1 + G2 verification suite for `onboard/apps/agent-host`.
 *
 * Runs 100% offline with ZERO internet access against:
 * - Local mock `robot-app` UDS HTTP/1.1 + SSE server (`<tmp>/agent.sock`)
 * - Local mock DeepSeek Anthropic Messages-compatible HTTP + SSE server (`127.0.0.1:0`)
 * - Real `@deepseek-ai/cordis@4.1.0` + locked `@deepseek-ai/dsh-*@0.2.2-rc.5` plugins
 * - Real `sharp` JPEG encoding/decoding through `@deepseek-ai/dsh-attachment-local`
 */

import test from 'node:test'
import assert from 'node:assert/strict'
import http from 'node:http'
import { mkdtempSync, rmSync, writeFileSync, existsSync } from 'node:fs'
import { tmpdir } from 'node:os'
import { join } from 'node:path'
import { spawn } from 'node:child_process'
import sharp from 'sharp'

import { createUserMessage, LlmError } from '@deepseek-ai/dsh-llm'
import { startAgentHost } from '../src/start.mjs'
import { compactLiveState } from '../src/plugin-helpers.mjs'

/** Forbidden high-risk tool names that must NEVER appear in resolved tools. */
const FORBIDDEN_TOOL_PATTERNS = [
  /bash/i,
  /shell/i,
  /pwsh/i,
  /terminal/i,
  /pty/i,
  /sandbox/i,
  /browser/i,
  /computer/i,
  /run_code/i,
  /web_search/i,
  /web_fetch/i,
  /^read$/i,
  /^write$/i,
  /^edit$/i,
  /^glob$/i,
  /^grep$/i,
]

/** Generate a real small JPEG buffer using sharp (no mocks). */
async function makeTestJpeg(color = { r: 220, g: 60, b: 40 }) {
  return sharp({
    create: { width: 32, height: 32, channels: 3, background: color },
  }).jpeg({ quality: 85 }).toBuffer()
}

/** Poll until predicate returns truthy or timeout expires. */
async function waitFor(predicate, timeoutMs = 5_000, label = 'condition') {
  const deadline = Date.now() + timeoutMs
  while (Date.now() < deadline) {
    const val = await predicate()
    if (val) return val
    await new Promise(r => setTimeout(r, 15))
  }
  throw new Error(`Timed out after ${timeoutMs}ms waiting for ${label}`)
}

/** Read full HTTP request body as Buffer. */
function readBody(req) {
  return new Promise((resolve, reject) => {
    const chunks = []
    req.on('data', c => chunks.push(Buffer.isBuffer(c) ? c : Buffer.from(c)))
    req.on('end', () => resolve(Buffer.concat(chunks)))
    req.on('error', reject)
  })
}

/**
 * Create a local mock `robot-app` HTTP/1.1 + SSE server over Unix Domain Socket.
 */
async function createMockRobotAppUds(socketPath, jpegBytes) {
  let capabilities = {
    capability_revision: 'rev-1',
    boot_id: 'boot-test-001',
    hal_boot_id: 'hal-test-001',
    urdf_sha256: 'abc123urdfhash',
    kinematics: {
      joints: [
        { name: 'hip_pitch_l', parent_link: 'pelvis', child_link: 'thigh_l', axis: [0, 1, 0], limits_deg: [-45, 45] },
      ],
    },
    camera_mount: {
      source: 'urdf',
      optical_frame: '+Z_forward_+X_right_+Y_down',
      mount_link: 'head_link',
    },
    tactile_mounts: [
      { mount_link: 'chest_link', mount_face: 'front', bit_offset: 0, layout: '2x2' },
    ],
    skills: [
      { id: 'skill_alpha', description: 'Dynamic test skill alpha', deadman_ttl_ms: 800 },
    ],
    tools: [
      {
        name: 'run_projected_skill',
        description: 'Start a dynamically projected robot skill',
        parameters: {
          type: 'object',
          properties: {
            target: { type: 'string', description: 'Target skill parameter' },
          },
          required: ['target'],
          additionalProperties: false,
        },
      },
      {
        name: 'move_gimbal',
        description: 'Move head gimbal within limits',
        parameters: {
          type: 'object',
          properties: {
            yaw_deg: { type: 'number' },
            pitch_deg: { type: 'number' },
          },
          required: ['yaw_deg', 'pitch_deg'],
          additionalProperties: false,
        },
      },
      {
        name: 'emergency_stop',
        kind: 'estop',
        description: 'Immediate unconditional hardware E-Stop',
        parameters: {
          type: 'object',
          properties: {
            reason: { type: 'string' },
          },
          additionalProperties: false,
        },
      },
    ],
    ai_vision_allowed: true,
    camera_gen: 1,
  }

  let state = {
    boot_id: 'boot-test-001',
    control_epoch: 1,
    authority_epoch: 1,
    owner: 'agent',
    mode: 'standby',
    phase: 'idle',
    active_skill: null,
    safety_gate: { motion_allowed: true, estop_latched: false },
    fall_reflex: { reflex_active: false, reflex_trigger_seq: 0 },
    imu: { tilt_deg: 0.4 },
    joints: [{ name: 'hip_pitch_l', position_rad: 0.0, velocity_rad_per_s: 0.0, fault: false }],
    gimbal: { mode: 'measured', yaw_rad: 0.0, pitch_rad: 0.0 },
    pressure: [],
    touch: [],
    host_health: { cpu_temp_c: 42.0 },
    vision: { ready: true, fresh: true },
  }

  /** @type {Set<http.ServerResponse>} */
  const sseClients = new Set()
  const actions = []
  const replies = []
  const estops = []
  let cameraFetchCount = 0
  let capabilitiesFetchCount = 0
  let failNextCapabilitiesCount = 0
  let nextHostSessionId = 'host-sess-1'
  let frameSeq = 100

  function emitSse(eventName, payload) {
    const frame = `event: ${eventName}\ndata: ${JSON.stringify(payload)}\n\n`
    for (const res of sseClients) {
      res.write(frame)
    }
  }

  const server = http.createServer(async (req, res) => {
    const url = req.url ?? '/'
    if (req.method === 'GET' && url === '/agent/capabilities') {
      capabilitiesFetchCount += 1
      if (failNextCapabilitiesCount > 0) {
        failNextCapabilitiesCount -= 1
        res.writeHead(503, { 'content-type': 'application/json' })
        res.end(JSON.stringify({ error: 'transient capabilities error' }))
        return
      }
      res.writeHead(200, { 'content-type': 'application/json' })
      res.end(JSON.stringify(capabilities))
      return
    }
    if (req.method === 'GET' && url === '/agent/state') {
      res.writeHead(200, { 'content-type': 'application/json' })
      res.end(JSON.stringify(state))
      return
    }
    if (req.method === 'GET' && url === '/agent/camera.jpg') {
      cameraFetchCount += 1
      if (!capabilities.ai_vision_allowed) {
        res.writeHead(403, { 'content-type': 'application/json' })
        res.end(JSON.stringify({ error: 'ai_vision_allowed is false' }))
        return
      }
      frameSeq += 1
      res.writeHead(200, {
        'content-type': 'image/jpeg',
        'content-length': String(jpegBytes.byteLength),
        'x-boot-id': capabilities.boot_id,
        'x-camera-gen': String(capabilities.camera_gen),
        'x-frame-seq': String(frameSeq),
        'x-frame-ts-ns': '1000000000',
        'x-body-sample-ns': '1000002000',
        'x-skew-ms': '2.0',
      })
      res.end(jpegBytes)
      return
    }
    if (req.method === 'POST' && url === '/agent/actions') {
      const body = JSON.parse((await readBody(req)).toString('utf8'))
      actions.push(body)
      const ok = body.expected_control_epoch === state.control_epoch
        && body.expected_capability_revision === capabilities.capability_revision
      res.writeHead(200, { 'content-type': 'application/json' })
      res.end(JSON.stringify({
        execution_id: `exec-${actions.length}`,
        status: ok ? 'completed' : 'rejected',
        ok,
        live_state: state,
      }))
      return
    }
    if (req.method === 'POST' && url === '/agent/estop') {
      const body = JSON.parse((await readBody(req)).toString('utf8'))
      estops.push(body)
      res.writeHead(200, { 'content-type': 'application/json' })
      res.end(JSON.stringify({ ok: true, status: 'estop_latched', trip_id: `trip-${estops.length}` }))
      return
    }
    if (req.method === 'POST' && url === '/agent/reply') {
      const body = JSON.parse((await readBody(req)).toString('utf8'))
      replies.push(body)
      res.writeHead(200, { 'content-type': 'application/json' })
      res.end(JSON.stringify({ ok: true }))
      return
    }
    if (req.method === 'GET' && url === '/agent/events') {
      res.writeHead(200, {
        'content-type': 'text/event-stream',
        'cache-control': 'no-cache',
        connection: 'keep-alive',
      })
      sseClients.add(res)
      res.write(`event: connected\ndata: ${JSON.stringify({
        host_session_id: nextHostSessionId,
        boot_id: capabilities.boot_id,
        control_epoch: state.control_epoch,
        capability_revision: capabilities.capability_revision,
        owner: state.owner,
        ai_vision_allowed: capabilities.ai_vision_allowed,
        camera_gen: capabilities.camera_gen,
      })}\n\n`)
      req.on('close', () => {
        sseClients.delete(res)
      })
      return
    }
    res.writeHead(404, { 'content-type': 'application/json' })
    res.end(JSON.stringify({ error: 'not found' }))
  })

  await new Promise((resolve, reject) => {
    server.once('error', reject)
    server.listen(socketPath, resolve)
  })

  return {
    server,
    actions,
    replies,
    estops,
    get sseClientCount() { return sseClients.size },
    get cameraFetchCount() { return cameraFetchCount },
    get capabilitiesFetchCount() { return capabilitiesFetchCount },
    failNextCapabilities(count) { failNextCapabilitiesCount = count },
    setHostSessionId(id) { nextHostSessionId = id },
    dropSseClients() {
      for (const res of sseClients) res.end()
      sseClients.clear()
    },
    get capabilities() { return capabilities },
    setCapabilities(next) { capabilities = next },
    get state() { return state },
    setState(next) { state = next },
    emitSse,
    async close() {
      for (const res of sseClients) res.end()
      sseClients.clear()
      server.closeAllConnections?.()
      await new Promise(resolve => server.close(resolve))
    },
  }
}

/** Write Anthropic Messages SSE stream events. */
function writeAnthropicTextSse(res, chunks, usage = { input_tokens: 40, output_tokens: 12 }) {
  res.writeHead(200, {
    'content-type': 'text/event-stream',
    'cache-control': 'no-cache',
    connection: 'keep-alive',
  })
  res.write(`event: message_start\ndata: ${JSON.stringify({
    type: 'message_start',
    message: { id: 'msg_test', type: 'message', role: 'assistant', usage: { input_tokens: usage.input_tokens, output_tokens: 0 } },
  })}\n\n`)
  res.write(`event: content_block_start\ndata: ${JSON.stringify({
    type: 'content_block_start',
    index: 0,
    content_block: { type: 'text', text: '' },
  })}\n\n`)
  for (const text of chunks) {
    res.write(`event: content_block_delta\ndata: ${JSON.stringify({
      type: 'content_block_delta',
      index: 0,
      delta: { type: 'text_delta', text },
    })}\n\n`)
  }
  res.write(`event: content_block_stop\ndata: ${JSON.stringify({
    type: 'content_block_stop',
    index: 0,
  })}\n\n`)
  res.write(`event: message_delta\ndata: ${JSON.stringify({
    type: 'message_delta',
    delta: { stop_reason: 'end_turn', stop_sequence: null },
    usage: { output_tokens: usage.output_tokens },
  })}\n\n`)
  res.write(`event: message_stop\ndata: ${JSON.stringify({ type: 'message_stop' })}\n\n`)
  res.end()
}

/** Write Anthropic Messages SSE stream emitting a single tool_use block. */
function writeAnthropicToolUseSse(res, { id, name, input }) {
  res.writeHead(200, {
    'content-type': 'text/event-stream',
    'cache-control': 'no-cache',
    connection: 'keep-alive',
  })
  res.write(`event: message_start\ndata: ${JSON.stringify({
    type: 'message_start',
    message: { id: 'msg_tool', type: 'message', role: 'assistant', usage: { input_tokens: 55, output_tokens: 0 } },
  })}\n\n`)
  res.write(`event: content_block_start\ndata: ${JSON.stringify({
    type: 'content_block_start',
    index: 0,
    content_block: { type: 'tool_use', id, name, input: {} },
  })}\n\n`)
  res.write(`event: content_block_delta\ndata: ${JSON.stringify({
    type: 'content_block_delta',
    index: 0,
    delta: { type: 'input_json_delta', partial_json: JSON.stringify(input) },
  })}\n\n`)
  res.write(`event: content_block_stop\ndata: ${JSON.stringify({
    type: 'content_block_stop',
    index: 0,
  })}\n\n`)
  res.write(`event: message_delta\ndata: ${JSON.stringify({
    type: 'message_delta',
    delta: { stop_reason: 'tool_use', stop_sequence: null },
    usage: { output_tokens: 18 },
  })}\n\n`)
  res.write(`event: message_stop\ndata: ${JSON.stringify({ type: 'message_stop' })}\n\n`)
  res.end()
}

/** Recursively count wire image blocks or file_id references inside a Messages request body. */
function countWireImages(body) {
  let count = 0
  const walk = (node) => {
    if (!node || typeof node !== 'object') return
    if (Array.isArray(node)) {
      for (const item of node) walk(item)
      return
    }
    if (node.type === 'image') count += 1
    if (node.source && typeof node.source === 'object' && (node.source.file_id || node.source.type === 'file')) {
      count += 1
    }
    for (const val of Object.values(node)) walk(val)
  }
  walk(body?.messages)
  return count
}

/**
 * Create a local mock DeepSeek Anthropic-compatible SSE HTTP server (`127.0.0.1:0`).
 */
async function createMockDeepSeekServer() {
  const messageRequests = []
  const fileUploads = []
  /** @type {Array<(ctx: { req: http.IncomingMessage, res: http.ServerResponse, body: any, headers: http.IncomingHttpHeaders }) => void | Promise<void>>} */
  const handlers = []
  /** @type {Set<http.ServerResponse>} */
  const openResponses = new Set()

  const server = http.createServer(async (req, res) => {
    openResponses.add(res)
    res.on('close', () => openResponses.delete(res))

    const url = req.url ?? '/'
    if (req.method === 'POST' && url.endsWith('/files')) {
      const buf = await readBody(req)
      const fileId = `file_mock_${fileUploads.length + 1}`
      fileUploads.push({
        id: fileId,
        bytes: buf.byteLength,
        headers: req.headers,
      })
      res.writeHead(200, { 'content-type': 'application/json' })
      res.end(JSON.stringify({
        id: fileId,
        type: 'file',
        mime_type: 'image/jpeg',
        size_bytes: buf.byteLength,
        created_at: new Date().toISOString(),
        filename: `upload-${fileUploads.length}.jpg`,
      }))
      return
    }
    if (req.method === 'POST' && url.endsWith('/messages')) {
      const raw = (await readBody(req)).toString('utf8')
      const body = JSON.parse(raw)
      messageRequests.push({
        headers: req.headers,
        body,
        wireImageCount: countWireImages(body),
      })
      const handler = handlers.shift()
      if (!handler) {
        writeAnthropicTextSse(res, ['Default mock reply'])
        return
      }
      await handler({ req, res, body, headers: req.headers })
      return
    }
    res.writeHead(404, { 'content-type': 'application/json' })
    res.end(JSON.stringify({ error: { type: 'not_found_error', message: `unknown path ${url}` } }))
  })

  await new Promise((resolve, reject) => {
    server.once('error', reject)
    server.listen(0, '127.0.0.1', resolve)
  })
  const addr = server.address()
  const baseURL = `http://127.0.0.1:${addr.port}/anthropic`

  return {
    server,
    baseURL,
    messageRequests,
    fileUploads,
    enqueue(fn) { handlers.push(fn) },
    async close() {
      for (const res of openResponses) {
        if (!res.writableEnded) res.destroy()
      }
      openResponses.clear()
      server.closeAllConnections?.()
      await new Promise(resolve => server.close(resolve))
    },
  }
}

test('G1/G2 offline smoke: boot, allowlist tools, multi-step tool call, hot-swap fencing, epoch cancel, and vision privacy revocation', async () => {
  const workDir = mkdtempSync(join(tmpdir(), 'onboard-agent-host-g1-'))
  const socketPath = join(workDir, 'agent.sock')
  const stateDir = join(workDir, 'state')
  const credDir = join(workDir, 'creds')
  const configPath = join(workDir, 'agent-config.json')
  const jpegBytes = await makeTestJpeg()

  // Simulate systemd LoadCredential directory with 0600 token file.
  const { mkdirSync } = await import('node:fs')
  mkdirSync(credDir, { recursive: true })
  writeFileSync(join(credDir, 'llm-api-token'), 'sk-offline-test-secret-token\n', { encoding: 'utf8', mode: 0o600 })

  const robotApp = await createMockRobotAppUds(socketPath, jpegBytes)
  const mockLlm = await createMockDeepSeekServer()

  // Write production-style agent-config.json pointing strictly to local loopback mock LLM.
  writeFileSync(configPath, JSON.stringify({
    socketPath,
    stateDir,
    providerBackend: 'deepseek-api-key',
    provider: 'deepseek-official',
    model: 'deepseek-flash',
    reasoningEffort: 'off',
    baseURL: mockLlm.baseURL,
    autoVisionOnTurn: false,
  }), 'utf8')

  const prevApiKey = process.env.DEEPSEEK_API_KEY
  delete process.env.DEEPSEEK_API_KEY

  let host
  try {
    host = await startAgentHost({
      configPath,
      credentialsDirectory: credDir,
      logger: { info() {}, warn() {}, error() {} },
    })
    await host.onboard.ready

    const { ctx, onboard } = host
    const agent = onboard.agent

    // =========================================================================
    // 1. G1 Allowlist Assertion: visible resolved tools strictly == onboard subset
    // =========================================================================
    const resolvedSet = await ctx.tools.resolve({
      agent,
      modelSelection: { provider: 'deepseek-official', model: 'deepseek-flash' },
      signal: new AbortController().signal,
    })
    const visibleToolNames = [...resolvedSet.view(agent).keys()].sort()
    resolvedSet.dispose()

    assert.deepEqual(visibleToolNames, [
      'capture_camera',
      'emergency_stop',
      'move_gimbal',
      'read_state',
      'run_projected_skill',
      'wait',
    ])
    for (const name of visibleToolNames) {
      for (const pattern of FORBIDDEN_TOOL_PATTERNS) {
        assert.equal(pattern.test(name), false, `Forbidden tool exposed: ${name}`)
      }
    }

    // Verify provider & model resolved offline.
    const providers = ctx.llm.listProviders().map(p => p.id)
    assert.deepEqual(providers, ['deepseek-official'])

    // =========================================================================
    // 2. Multi-step tool call (`POST /agent/actions`) -> assistant reply (`POST /agent/reply`)
    // =========================================================================
    mockLlm.enqueue(({ res, body, headers }) => {
      // Verify systemd credential was injected into x-api-key header.
      assert.equal(headers['x-api-key'], 'sk-offline-test-secret-token')
      // Verify zero-hardcode system prompt projects URDF kinematics, camera_mount, tactile_mounts, and skills.
      assert.match(body.system, /hip_pitch_l/)
      assert.match(body.system, /head_link/)
      assert.match(body.system, /chest_link/)
      assert.match(body.system, /skill_alpha/)
      // Verify wire tools strictly match onboard's projected tool set.
      const wireToolNames = body.tools.map(t => t.name).sort()
      assert.deepEqual(wireToolNames, visibleToolNames)
      // Verify live state was injected in agent/pre-step.
      const allText = JSON.stringify(body.messages)
      assert.match(allText, /\[onboard_live_state\]/)
      assert.match(allText, /boot-test-001/)

      writeAnthropicToolUseSse(res, {
        id: 'toolu_step1',
        name: 'run_projected_skill',
        input: { target: 'alpha' },
      })
    })
    mockLlm.enqueue(({ res, body }) => {
      // Step 2 must carry tool_result from POST /agent/actions.
      const serialized = JSON.stringify(body.messages)
      assert.match(serialized, /toolu_step1/)
      assert.match(serialized, /exec-1/)
      writeAnthropicTextSse(res, ['Skill alpha ', 'completed safely.'])
    })

    robotApp.emitSse('user_turn', {
      turn_id: 'turn-1',
      control_epoch: 1,
      owner_mode: 'agent_motion',
      source: 'text',
      text: 'Please run skill alpha',
      prefer_speech: true,
    })

    await waitFor(
      () => robotApp.replies.some(r => r.turn_id === 'turn-1' && r.kind === 'final' && r.done === true),
      5_000,
      'turn-1 final reply',
    )
    await agent.whenIdle()
    await onboard.flushReplies()

    assert.equal(robotApp.actions.length, 1)
    assert.equal(robotApp.actions[0].turn_id, 'turn-1')
    assert.equal(robotApp.actions[0].expected_control_epoch, 1)
    assert.equal(robotApp.actions[0].expected_capability_revision, 'rev-1')
    assert.equal(robotApp.actions[0].tool, 'run_projected_skill')
    assert.deepEqual(robotApp.actions[0].args, { target: 'alpha' })

    const turn1Replies = robotApp.replies.filter(r => r.turn_id === 'turn-1')
    const turn1Deltas = turn1Replies.filter(r => r.kind === 'delta')
    const turn1Final = turn1Replies.find(r => r.kind === 'final')
    assert.ok(turn1Deltas.length >= 1, 'expected streamed delta replies')
    assert.equal(turn1Final.text, 'Skill alpha completed safely.')
    assert.equal(turn1Final.speech_text, 'Skill alpha completed safely.')
    assert.equal(turn1Final.control_epoch, 1)
    assert.equal(turn1Final.done, true)

    // =========================================================================
    // 3. Operator precedence (`read_only_operator_active`) blocks ordinary motion tools
    //    while still permitting `read_state` and unconditional `emergency_stop` (`POST /agent/estop`)
    // =========================================================================
    const actionsBeforeReadOnly = robotApp.actions.length
    mockLlm.enqueue(({ res }) => {
      writeAnthropicToolUseSse(res, {
        id: 'toolu_blocked_op',
        name: 'move_gimbal',
        input: { yaw_deg: 15, pitch_deg: 0 },
      })
    })
    mockLlm.enqueue(({ res, body }) => {
      const serialized = JSON.stringify(body.messages)
      assert.match(serialized, /read_only_operator_active/)
      writeAnthropicToolUseSse(res, {
        id: 'toolu_read_state_ok',
        name: 'read_state',
        input: {},
      })
    })
    mockLlm.enqueue(({ res, body }) => {
      assert.match(JSON.stringify(body.messages), /toolu_read_state_ok/)
      writeAnthropicToolUseSse(res, {
        id: 'toolu_estop_ok',
        name: 'emergency_stop',
        input: { reason: 'operator_safety_test' },
      })
    })
    mockLlm.enqueue(({ res }) => {
      writeAnthropicTextSse(res, ['Operator holds control; motion blocked, state read and estop dispatched.'])
    })

    robotApp.setState({ ...robotApp.state, control_epoch: 2, owner: 'operator' })
    robotApp.emitSse('user_turn', {
      turn_id: 'turn-readonly',
      control_epoch: 2,
      owner_mode: 'read_only_operator_active',
      source: 'text',
      text: 'Look left or estop if needed',
      prefer_speech: false,
    })

    await waitFor(
      () => robotApp.replies.some(r => r.turn_id === 'turn-readonly' && r.kind === 'final'),
      5_000,
      'turn-readonly final reply',
    )
    await agent.whenIdle()
    assert.equal(robotApp.actions.length, actionsBeforeReadOnly, 'motion tool must NOT hit /agent/actions in read_only_operator_active')
    assert.equal(robotApp.estops.length, 1, 'emergency_stop must still pass through POST /agent/estop unconditionally')
    assert.equal(robotApp.estops[0].reason, 'operator_safety_test')

    // Return control to agent at epoch 3.
    robotApp.setState({ ...robotApp.state, control_epoch: 3, owner: 'agent' })

    // =========================================================================
    // 4. Live `capabilities_changed` hot-swap + stale-step fencing
    // =========================================================================
    const actionsBeforeFence = robotApp.actions.length
    const capSwapGate = Promise.withResolvers()
    const llmStartedRev1 = Promise.withResolvers()

    mockLlm.enqueue(async ({ res }) => {
      llmStartedRev1.resolve()
      // Hold mid-step until capabilities_changed bumps to rev-2!
      await capSwapGate.promise
      writeAnthropicToolUseSse(res, {
        id: 'toolu_stale_rev1',
        name: 'run_projected_skill',
        input: { target: 'stale' },
      })
    })
    mockLlm.enqueue(({ res, body }) => {
      // Tool call under stale rev-1 must have been denied/fenced before hardware dispatch!
      const serialized = JSON.stringify(body.messages)
      assert.match(serialized, /toolu_stale_rev1/)
      // And new tools list on step 2 must reflect rev-2 hot-swap!
      const wireToolNames = body.tools.map(t => t.name).sort()
      assert.equal(wireToolNames.includes('run_projected_skill'), false)
      assert.equal(wireToolNames.includes('new_projected_skill'), true)
      writeAnthropicToolUseSse(res, {
        id: 'toolu_fresh_rev2',
        name: 'new_projected_skill',
        input: { speed: 0.25 },
      })
    })
    mockLlm.enqueue(({ res }) => {
      writeAnthropicTextSse(res, ['Recovered cleanly on rev-2.'])
    })

    robotApp.emitSse('user_turn', {
      turn_id: 'turn-hotswap',
      control_epoch: 3,
      owner_mode: 'agent_motion',
      source: 'text',
      text: 'Execute skill',
      prefer_speech: false,
    })

    await llmStartedRev1.promise

    // Hot-swap capabilities while step 1 (bound to rev-1) is in flight!
    robotApp.setCapabilities({
      ...robotApp.capabilities,
      capability_revision: 'rev-2',
      skills: [{ id: 'skill_beta', description: 'Hot-swapped skill beta', deadman_ttl_ms: 600 }],
      tools: [
        {
          name: 'new_projected_skill',
          description: 'Replacement skill after hot-swap',
          parameters: {
            type: 'object',
            properties: { speed: { type: 'number' } },
            required: ['speed'],
            additionalProperties: false,
          },
        },
        {
          name: 'emergency_stop',
          kind: 'estop',
          description: 'Immediate unconditional hardware E-Stop',
          parameters: { type: 'object', properties: { reason: { type: 'string' } }, additionalProperties: false },
        },
      ],
    })
    robotApp.emitSse('capabilities_changed', {
      capability_revision: 'rev-2',
      ai_vision_allowed: true,
      camera_gen: 1,
      reason: 'catalog_reload',
    })
    await waitFor(() => onboard.getState().registeredTools.includes('new_projected_skill'), 3_000, 'hot-swap registration')
    capSwapGate.resolve()

    await waitFor(
      () => robotApp.replies.some(r => r.turn_id === 'turn-hotswap' && r.kind === 'final'),
      5_000,
      'turn-hotswap final reply',
    )
    await agent.whenIdle()

    const hotswapActions = robotApp.actions.slice(actionsBeforeFence)
    assert.equal(hotswapActions.length, 1, 'stale rev-1 tool call must be fenced; only fresh rev-2 action may run')
    assert.equal(hotswapActions[0].tool, 'new_projected_skill')
    assert.equal(hotswapActions[0].expected_capability_revision, 'rev-2')

    // =========================================================================
    // 5a. `control_epoch_changed` immediate cancellation (aborting active `wait` tool)
    // =========================================================================
    const waitInvoked = Promise.withResolvers()
    const origWaitStarted = Date.now()
    mockLlm.enqueue(({ res }) => {
      waitInvoked.resolve()
      writeAnthropicToolUseSse(res, {
        id: 'toolu_long_wait',
        name: 'wait',
        input: { ms: 10_000 },
      })
    })

    robotApp.setState({ ...robotApp.state, control_epoch: 4, owner: 'agent' })
    robotApp.emitSse('user_turn', {
      turn_id: 'turn-epoch-cancel',
      control_epoch: 4,
      owner_mode: 'agent_motion',
      source: 'text',
      text: 'Wait ten seconds',
      prefer_speech: false,
    })

    await waitInvoked.promise
    await new Promise(r => setTimeout(r, 80))

    const cancelTriggeredAt = Date.now()
    robotApp.setState({ ...robotApp.state, control_epoch: 5, owner: 'operator' })
    robotApp.emitSse('control_epoch_changed', {
      control_epoch: 5,
      cause: 'operator_takeover',
      owner: 'operator',
    })

    await agent.whenIdle()
    const cancelElapsedMs = Date.now() - cancelTriggeredAt
    assert.ok(cancelElapsedMs < 1_500, `control_epoch_changed cancellation took too long: ${cancelElapsedMs}ms (started at ${origWaitStarted})`)
    assert.equal(
      robotApp.replies.some(r => r.turn_id === 'turn-epoch-cancel' && r.kind === 'final'),
      false,
      'cancelled turn must NOT post a final reply',
    )

    // =========================================================================
    // 5b. Cancel-before-enqueue on new `user_turn`
    // =========================================================================
    let slowStreamAborted = false
    const slowStreamStarted = Promise.withResolvers()
    mockLlm.enqueue(({ res }) => {
      slowStreamStarted.resolve()
      res.writeHead(200, { 'content-type': 'text/event-stream' })
      res.write(`event: message_start\ndata: ${JSON.stringify({
        type: 'message_start',
        message: { id: 'msg_slow', type: 'message', role: 'assistant', usage: { input_tokens: 10, output_tokens: 0 } },
      })}\n\n`)
      res.on('close', () => {
        if (!res.writableEnded) slowStreamAborted = true
      })
      // Deliberately hold stream open until aborted by the incoming user_turn!
    })
    mockLlm.enqueue(({ res }) => {
      writeAnthropicTextSse(res, ['Fast superseding turn answered.'])
    })

    robotApp.setState({ ...robotApp.state, control_epoch: 6, owner: 'agent' })
    robotApp.emitSse('user_turn', {
      turn_id: 'turn-slow',
      control_epoch: 6,
      owner_mode: 'agent_motion',
      source: 'text',
      text: 'Slow question',
      prefer_speech: false,
    })

    await slowStreamStarted.promise

    robotApp.setState({ ...robotApp.state, control_epoch: 7, owner: 'agent' })
    robotApp.emitSse('user_turn', {
      turn_id: 'turn-fast',
      control_epoch: 7,
      owner_mode: 'agent_motion',
      source: 'text',
      text: 'Superseding urgent question',
      prefer_speech: false,
    })

    await waitFor(
      () => robotApp.replies.some(r => r.turn_id === 'turn-fast' && r.kind === 'final'),
      5_000,
      'turn-fast final reply',
    )
    await agent.whenIdle()
    assert.equal(slowStreamAborted, true, 'old in-flight turn stream must be aborted before new user_turn executes')
    assert.equal(
      robotApp.replies.some(r => r.turn_id === 'turn-slow' && r.kind === 'final'),
      false,
      'superseded turn-slow must NOT emit a final reply',
    )

    // =========================================================================
    // 6. G2 Vision Privacy Revocation (`ai_vision_allowed=false`):
    //    - Capture real JPEG when allowed -> LLM receives image
    //    - Revoke ai_vision_allowed=false -> durable `image/offload` written
    //    - Subsequent turns & retries send ZERO image blocks and ZERO file uploads!
    //    - Monotonic `llm/stream` gate rejects any un-offloaded image synchronously!
    // =========================================================================
    const msgCountBeforeVision = mockLlm.messageRequests.length
    const uploadsBeforeVision = mockLlm.fileUploads.length

    mockLlm.enqueue(({ res }) => {
      writeAnthropicToolUseSse(res, {
        id: 'toolu_cam_capture_ok',
        name: 'capture_camera',
        input: {},
      })
    })
    mockLlm.enqueue(({ res }) => {
      writeAnthropicTextSse(res, ['I can see the red camera frame from both pre-step and capture_camera.'])
    })

    robotApp.setState({ ...robotApp.state, control_epoch: 8, owner: 'agent' })
    robotApp.emitSse('user_turn', {
      turn_id: 'turn-vis-allowed',
      control_epoch: 8,
      owner_mode: 'agent_motion',
      source: 'text',
      text: 'What do you see?',
      prefer_speech: false,
      include_vision: true,
    })

    await waitFor(
      () => robotApp.replies.some(r => r.turn_id === 'turn-vis-allowed' && r.kind === 'final'),
      5_000,
      'turn-vis-allowed final reply',
    )
    await agent.whenIdle()

    assert.ok(robotApp.cameraFetchCount >= 2, 'expected GET /agent/camera.jpg from pre-step and capture_camera while ai_vision_allowed=true')
    const visionReq1 = mockLlm.messageRequests[msgCountBeforeVision]
    const visionReq2 = mockLlm.messageRequests[msgCountBeforeVision + 1]
    assert.ok(visionReq1 && visionReq2, 'expected 2 LLM requests for vision turn')
    assert.ok(visionReq1.wireImageCount >= 1, 'expected pre-step image to reach LLM while ai_vision_allowed=true')
    assert.ok(visionReq2.wireImageCount >= 2, 'expected capture_camera tool_result image to reach LLM while ai_vision_allowed=true')
    assert.ok(mockLlm.fileUploads.length > uploadsBeforeVision)

    // Now REVOKE vision privacy!
    robotApp.setCapabilities({
      ...robotApp.capabilities,
      capability_revision: 'rev-privacy-off',
      ai_vision_allowed: false,
      camera_gen: 2,
    })
    robotApp.emitSse('capabilities_changed', {
      capability_revision: 'rev-privacy-off',
      ai_vision_allowed: false,
      camera_gen: 2,
      reason: 'operator_disabled_ai_vision',
    })
    await waitFor(() => onboard.getState().aiVisionAllowed === false, 3_000, 'vision revoked state')

    // Verify durable `image/offload` event was written to the session log.
    const sawOffloadEvent = agent.session.snapshotEvents().some(event => event.type === 'image/offload')
    assert.equal(sawOffloadEvent, true, 'expected durable image/offload event in session log')

    const msgCountAfterRevoke = mockLlm.messageRequests.length
    const uploadsAfterRevoke = mockLlm.fileUploads.length
    const camFetchesAfterRevoke = robotApp.cameraFetchCount

    // Next turn asks model to capture camera again; model tries `capture_camera` -> denied;
    // AND historical image from turn-vis-allowed MUST NOT leak in either step!
    mockLlm.enqueue(({ res }) => {
      writeAnthropicToolUseSse(res, {
        id: 'toolu_cam_denied',
        name: 'capture_camera',
        input: {},
      })
    })
    mockLlm.enqueue(({ res }) => {
      writeAnthropicTextSse(res, ['Camera is disabled for privacy.'])
    })

    robotApp.setState({ ...robotApp.state, control_epoch: 9, owner: 'agent' })
    robotApp.emitSse('user_turn', {
      turn_id: 'turn-vis-revoked',
      control_epoch: 9,
      owner_mode: 'agent_motion',
      source: 'text',
      text: 'Look again please',
      prefer_speech: false,
      include_vision: true,
    })

    await waitFor(
      () => robotApp.replies.some(r => r.turn_id === 'turn-vis-revoked' && r.kind === 'final'),
      5_000,
      'turn-vis-revoked final reply',
    )
    await agent.whenIdle()

    // ZERO camera fetches, ZERO /v1/files uploads, ZERO wire image blocks or file_ids after revocation!
    assert.equal(robotApp.cameraFetchCount, camFetchesAfterRevoke, 'must NOT fetch /agent/camera.jpg after ai_vision_allowed=false')
    assert.equal(mockLlm.fileUploads.length, uploadsAfterRevoke, 'must NOT upload any /v1/files after ai_vision_allowed=false')
    const postRevokeRequests = mockLlm.messageRequests.slice(msgCountAfterRevoke)
    assert.ok(postRevokeRequests.length >= 2, 'expected 2 LLM steps in post-revocation turn')
    for (const [idx, req] of postRevokeRequests.entries()) {
      assert.equal(req.wireImageCount, 0, `post-revocation LLM request #${idx} leaked an image/file_id!`)
      assert.equal(JSON.stringify(req.body.messages).includes('file_mock_'), false, 'historical file_id must NOT appear after revocation')
    }

    // Directly test the monotonic `llm/stream` waterfall gate against a synthetic un-offloaded image block.
    const savedRef = await ctx.attachments.saveImage({
      data: jpegBytes,
      mediaType: 'image/jpeg',
      name: 'synthetic-leak-probe.jpg',
    })
    const requestsBeforeGateProbe = mockLlm.messageRequests.length
    let gateError
    try {
      const stream = ctx.llm.stream({
        provider: 'deepseek-official',
        model: 'deepseek-flash',
        messages: [
          createUserMessage({
            content: [
              { type: 'text', text: 'probe' },
              { type: 'image', attachment: savedRef },
            ],
            source: { kind: 'user' },
          }),
        ],
      })
      for await (const _chunk of stream) {
        // should never yield
      }
    } catch (err) {
      gateError = err
    }
    assert.ok(gateError instanceof LlmError, 'expected llm/stream gate to throw LlmError')
    assert.equal(gateError.code, 'UNSUPPORTED_CONTENT')
    assert.equal(mockLlm.messageRequests.length, requestsBeforeGateProbe, 'blocked image request must never hit HTTP transport')

    // Clean stop.
    await host.stop()
    host = null
  } finally {
    if (host) await host.stop().catch(() => {})
    await robotApp.close()
    await mockLlm.close()
    if (prevApiKey === undefined) delete process.env.DEEPSEEK_API_KEY
    else process.env.DEEPSEEK_API_KEY = prevApiKey
    rmSync(workDir, { recursive: true, force: true })
  }
})

test('Provider route switching to @deepseek-ai/dsh-llm-pi-ai via config without plugin changes', async () => {
  const workDir = mkdtempSync(join(tmpdir(), 'onboard-agent-host-piai-'))
  const socketPath = join(workDir, 'agent.sock')
  const stateDir = join(workDir, 'state')
  const configPath = join(workDir, 'agent-config.json')
  const jpegBytes = await makeTestJpeg({ r: 40, g: 120, b: 220 })
  const robotApp = await createMockRobotAppUds(socketPath, jpegBytes)

  writeFileSync(configPath, JSON.stringify({
    socketPath,
    stateDir,
    providerBackend: 'pi-ai',
    provider: 'qwen-local',
    model: 'qwen2.5-vl-72b',
    piAi: {
      providers: {
        'qwen-local': {
          api: 'openai-completions',
          baseURL: 'http://127.0.0.1:1/v1',
          apiKeyEnv: 'QWEN_API_KEY',
          defaultInput: ['text', 'image'],
          models: [{ id: 'qwen2.5-vl-72b', input: ['text', 'image'] }],
        },
      },
    },
  }), 'utf8')

  let host
  try {
    host = await startAgentHost({
      configPath,
      logger: { info() {}, warn() {}, error() {} },
    })
    await host.onboard.ready
    assert.deepEqual(host.ctx.llm.listProviders().map(p => p.id), ['qwen-local'])
    assert.equal(host.onboard.agent.model.current()?.provider, 'qwen-local')
    assert.equal(host.onboard.agent.model.current()?.model, 'qwen2.5-vl-72b')
    await host.stop()
    host = null
  } finally {
    if (host) await host.stop().catch(() => {})
    await robotApp.close()
    rmSync(workDir, { recursive: true, force: true })
  }
})

test('Standalone src/start.mjs handles SIGTERM and exits 0 with zero dangling handles', async () => {
  const workDir = mkdtempSync(join(tmpdir(), 'onboard-agent-host-sigterm-'))
  const socketPath = join(workDir, 'agent.sock')
  const stateDir = join(workDir, 'state')
  const credDir = join(workDir, 'creds')
  const configPath = join(workDir, 'agent-config.json')
  const jpegBytes = await makeTestJpeg({ r: 30, g: 180, b: 90 })
  const { mkdirSync } = await import('node:fs')
  mkdirSync(credDir, { recursive: true })
  writeFileSync(join(credDir, 'llm-api-token'), 'sk-sigterm-test\n', { encoding: 'utf8', mode: 0o600 })

  const robotApp = await createMockRobotAppUds(socketPath, jpegBytes)
  const mockLlm = await createMockDeepSeekServer()

  writeFileSync(configPath, JSON.stringify({
    socketPath,
    stateDir,
    providerBackend: 'deepseek-api-key',
    provider: 'deepseek-official',
    model: 'deepseek-flash',
    baseURL: mockLlm.baseURL,
  }), 'utf8')

  let child
  try {
    const startEntry = new URL('../src/start.mjs', import.meta.url).pathname
    child = spawn(process.execPath, [startEntry], {
      env: {
        ...process.env,
        ONBOARD_AGENT_CONFIG: configPath,
        CREDENTIALS_DIRECTORY: credDir,
      },
      stdio: ['ignore', 'pipe', 'pipe'],
    })

    let stderr = ''
    child.stderr.on('data', (chunk) => { stderr += chunk.toString('utf8') })

    // Wait until the standalone daemon's SSE /agent/events stream is live.
    await waitFor(() => robotApp.sseClientCount >= 1, 5_000, 'child SSE subscription')

    // Send SIGTERM and assert natural clean exit with code 0 (no force kill, no dangling handles!).
    child.kill('SIGTERM')
    const exitResult = await new Promise((resolve, reject) => {
      const timer = setTimeout(() => {
        child.kill('SIGKILL')
        reject(new Error(`Child did not exit cleanly on SIGTERM (dangling handle?); stderr=${stderr}`))
      }, 4_000)
      child.once('exit', (code, signal) => {
        clearTimeout(timer)
        resolve({ code, signal })
      })
    })

    assert.equal(exitResult.code, 0, `expected exit code 0, got ${JSON.stringify(exitResult)}; stderr=${stderr}`)
    assert.equal(exitResult.signal, null)
    assert.equal(existsSync(join(stateDir, 'sessions')), true)
  } finally {
    if (child && child.exitCode === null) child.kill('SIGKILL')
    await robotApp.close()
    await mockLlm.close()
    rmSync(workDir, { recursive: true, force: true })
  }
})

test('P1-06: refreshCapabilities transient error rejects only that caller and subsequent retry succeeds', async () => {
  const workDir = mkdtempSync(join(tmpdir(), 'onboard-agent-host-p106-'))
  const socketPath = join(workDir, 'agent.sock')
  const stateDir = join(workDir, 'state')
  const configPath = join(workDir, 'agent-config.json')
  const jpegBytes = await makeTestJpeg({ r: 60, g: 140, b: 200 })
  const robotApp = await createMockRobotAppUds(socketPath, jpegBytes)

  // Fail the very first boot capabilities fetch to verify loadInitialCapabilities retry also works!
  robotApp.failNextCapabilities(1)

  writeFileSync(configPath, JSON.stringify({
    socketPath,
    stateDir,
    providerBackend: 'deepseek-api-key',
    provider: 'deepseek-official',
    model: 'deepseek-flash',
    autoVisionOnTurn: false,
    startupTimeoutMs: 5_000,
  }), 'utf8')

  let host
  try {
    host = await startAgentHost({
      configPath,
      logger: { info() {}, warn() {}, error() {} },
    })
    await host.onboard.ready
    assert.ok(robotApp.capabilitiesFetchCount >= 2, 'boot retry must re-call GET /agent/capabilities after transient error')

    // Now trigger a runtime transient error followed by a retry (and concurrent queued retry).
    const fetchesBefore = robotApp.capabilitiesFetchCount
    robotApp.failNextCapabilities(1)
    robotApp.setCapabilities({
      ...robotApp.capabilities,
      capability_revision: 'rev-recovered',
      tools: [
        ...robotApp.capabilities.tools,
        {
          name: 'recovered_skill',
          description: 'Added after transient capability refresh error',
          parameters: { type: 'object', properties: {}, additionalProperties: false },
        },
      ],
    })

    const failingCall = host.onboard.refreshCapabilities()
    const succeedingRetry = host.onboard.refreshCapabilities()

    await assert.rejects(failingCall, /503|transient capabilities error/i)
    const recoveredCaps = await succeedingRetry
    assert.equal(recoveredCaps.capability_revision, 'rev-recovered')
    assert.equal(robotApp.capabilitiesFetchCount, fetchesBefore + 2, 'each queued call must invoke getCapabilities without chain poisoning')
    assert.equal(host.onboard.getState().capabilityRevision, 'rev-recovered')
    assert.equal(host.onboard.getState().registeredTools.includes('recovered_skill'), true)

    await host.stop()
    host = null
  } finally {
    if (host) await host.stop().catch(() => {})
    await robotApp.close()
    rmSync(workDir, { recursive: true, force: true })
  }
})

test('P1-05: restart with new boot_id and lower control_epoch resets epoch and cancels stale turns cleanly', async () => {
  const workDir = mkdtempSync(join(tmpdir(), 'onboard-agent-host-p105-'))
  const socketPath = join(workDir, 'agent.sock')
  const stateDir = join(workDir, 'state')
  const credDir = join(workDir, 'creds')
  const configPath = join(workDir, 'agent-config.json')
  const jpegBytes = await makeTestJpeg({ r: 100, g: 100, b: 220 })
  const { mkdirSync } = await import('node:fs')
  mkdirSync(credDir, { recursive: true })
  writeFileSync(join(credDir, 'llm-api-token'), 'sk-p105-test\n', { encoding: 'utf8', mode: 0o600 })

  const robotApp = await createMockRobotAppUds(socketPath, jpegBytes)
  const mockLlm = await createMockDeepSeekServer()

  // Start at a high control_epoch on boot-old-001.
  robotApp.setCapabilities({ ...robotApp.capabilities, boot_id: 'boot-old-001' })
  robotApp.setState({ ...robotApp.state, boot_id: 'boot-old-001', control_epoch: 10, owner: 'agent' })

  writeFileSync(configPath, JSON.stringify({
    socketPath,
    stateDir,
    providerBackend: 'deepseek-api-key',
    provider: 'deepseek-official',
    model: 'deepseek-flash',
    reasoningEffort: 'off',
    baseURL: mockLlm.baseURL,
    autoVisionOnTurn: false,
  }), 'utf8')

  const prevApiKey = process.env.DEEPSEEK_API_KEY
  delete process.env.DEEPSEEK_API_KEY

  let host
  try {
    host = await startAgentHost({
      configPath,
      credentialsDirectory: credDir,
      logger: { info() {}, warn() {}, error() {} },
    })
    await host.onboard.ready
    assert.equal(host.onboard.getState().controlEpoch, 10)
    assert.equal(host.onboard.getState().bootId, 'boot-old-001')

    // Start a long wait turn on old epoch 10.
    const oldTurnStarted = Promise.withResolvers()
    mockLlm.enqueue(({ res }) => {
      oldTurnStarted.resolve()
      writeAnthropicToolUseSse(res, { id: 'toolu_old_wait', name: 'wait', input: { ms: 10_000 } })
    })
    robotApp.emitSse('user_turn', {
      turn_id: 'turn-old-10',
      boot_id: 'boot-old-001',
      control_epoch: 10,
      owner_mode: 'agent_motion',
      source: 'text',
      text: 'Wait before restart',
      prefer_speech: false,
    })
    await oldTurnStarted.promise
    await new Promise(r => setTimeout(r, 60))

    // Simulate robot-core / robot-app restart with NEW boot_id and LOWER control_epoch=1!
    robotApp.setCapabilities({ ...robotApp.capabilities, boot_id: 'boot-new-002', capability_revision: 'rev-boot2' })
    robotApp.setState({ ...robotApp.state, boot_id: 'boot-new-002', control_epoch: 1, owner: 'agent' })
    robotApp.setHostSessionId('host-sess-restarted')
    robotApp.dropSseClients()

    await waitFor(
      () => host.onboard.getState().bootId === 'boot-new-002' && host.onboard.getState().controlEpoch === 1,
      4_000,
      'epoch reset after restart',
    )
    await host.onboard.agent.whenIdle()
    assert.equal(
      robotApp.replies.some(r => r.turn_id === 'turn-old-10' && r.kind === 'final'),
      false,
      'stale turn from pre-restart epoch 10 must be cancelled without emitting final reply',
    )

    // New turn at lower control_epoch=1 on restarted instance MUST be accepted and execute cleanly!
    mockLlm.enqueue(({ res }) => {
      writeAnthropicToolUseSse(res, {
        id: 'toolu_post_restart',
        name: 'run_projected_skill',
        input: { target: 'post-restart' },
      })
    })
    mockLlm.enqueue(({ res }) => {
      writeAnthropicTextSse(res, ['Restarted instance handled epoch 1 cleanly.'])
    })

    robotApp.emitSse('user_turn', {
      turn_id: 'turn-new-1',
      boot_id: 'boot-new-002',
      control_epoch: 1,
      owner_mode: 'agent_motion',
      source: 'text',
      text: 'Run after restart',
      prefer_speech: false,
    })
    await waitFor(
      () => robotApp.replies.some(r => r.turn_id === 'turn-new-1' && r.kind === 'final'),
      5_000,
      'post-restart epoch 1 final reply',
    )
    await host.onboard.agent.whenIdle()

    assert.equal(robotApp.actions.length, 1)
    assert.equal(robotApp.actions[0].turn_id, 'turn-new-1')
    assert.equal(robotApp.actions[0].expected_control_epoch, 1)
    assert.equal(robotApp.actions[0].expected_capability_revision, 'rev-boot2')

    await host.stop()
    host = null
  } finally {
    if (host) await host.stop().catch(() => {})
    await robotApp.close()
    await mockLlm.close()
    if (prevApiKey === undefined) delete process.env.DEEPSEEK_API_KEY
    else process.env.DEEPSEEK_API_KEY = prevApiKey
    rmSync(workDir, { recursive: true, force: true })
  }
})

test('P1-04: compactLiveState preserves connection, staleness, freeze, timestamp, and honest quality fields', () => {
  const freshState = {
    core_connected: true,
    boot_id: 'boot-a',
    hal_boot_id: 'hal-a',
    control_epoch: 3,
    authority_epoch: 2,
    generation: 7,
    gimbal_generation: 4,
    sampled_at_ns: 1234567890,
    stale: false,
    body_stale: false,
    gimbal_stale: false,
    domain_frozen: { body: true, gimbal: false },
    joints: [{ name: 'j0', position_rad: 0.1, valid: true, quality: 'valid' }],
    gimbal: {
      state_quality: 'measured',
      quality: 'valid',
      stale: false,
      axes: [{ name: 'head_yaw', role: 'yaw', position_deg: 5.0, measured: true, quality: 'valid' }],
    },
  }
  const projectedFresh = compactLiveState(freshState, { execution_id: 'e1', status: 'completed' })
  assert.equal(projectedFresh.core_connected, true)
  assert.equal(projectedFresh.hal_boot_id, 'hal-a')
  assert.equal(projectedFresh.sampled_at_ns, 1234567890)
  assert.equal(projectedFresh.generation, 7)
  assert.equal(projectedFresh.gimbal_generation, 4)
  assert.deepEqual(projectedFresh.domain_frozen, { body: true, gimbal: false })
  assert.equal(projectedFresh.stale, false)
  assert.equal(projectedFresh.body_stale, false)
  assert.equal(projectedFresh.gimbal_stale, false)
  assert.equal(projectedFresh.joints[0].valid, true)
  assert.equal(projectedFresh.gimbal.state_quality, 'measured')
  assert.equal(projectedFresh.gimbal.axes[0].quality, 'valid')
  assert.equal(projectedFresh.latest_execution.execution_id, 'e1')

  // Server-authoritative stale & disconnected flags are passed through faithfully without client recomputation.
  const staleState = {
    ...freshState,
    body_stale: true,
    gimbal_stale: true,
    joints: [{ name: 'j0', position_rad: null, valid: false, quality: 'stale' }],
    gimbal: {
      state_quality: 'stale',
      quality: 'stale',
      stale: true,
      axes: [{ name: 'head_yaw', role: 'yaw', position_deg: null, measured: false, quality: 'stale' }],
    },
  }
  const projectedStale = compactLiveState(staleState, null)
  assert.equal(projectedStale.body_stale, true)
  assert.equal(projectedStale.gimbal_stale, true)
  assert.equal(projectedStale.joints[0].valid, false)
  assert.equal(projectedStale.joints[0].quality, 'stale')
  assert.equal(projectedStale.gimbal.stale, true)
  assert.equal(projectedStale.gimbal.state_quality, 'stale')
  assert.equal(projectedStale.gimbal.axes[0].measured, false)
  assert.equal(projectedStale.gimbal.axes[0].quality, 'stale')
  assert.equal(projectedStale.latest_execution, undefined)

  const disconnected = compactLiveState({
    ...freshState,
    core_connected: false,
    joints: [{ name: 'j0', position_rad: null, valid: false, quality: 'unknown' }],
    gimbal: {
      state_quality: 'unknown',
      quality: 'unknown',
      stale: true,
      axes: [{ name: 'head_yaw', role: 'yaw', position_deg: null, measured: false, quality: 'unknown' }],
    },
  }, null)
  assert.equal(disconnected.core_connected, false)
  assert.equal(disconnected.joints[0].valid, false)
  assert.equal(disconnected.joints[0].quality, 'unknown')
  assert.equal(disconnected.gimbal.state_quality, 'unknown')
  assert.equal(disconnected.gimbal.axes[0].quality, 'unknown')
})
