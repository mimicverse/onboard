// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

/**
 * Round 2 SSOT enforcement regression tests for Agent Host (`R2-20`, `R2-21`).
 *
 * Verifies:
 * 1. `AGENT_ENDPOINTS` & `AGENT_SSE_EVENTS` are exported from `uds-client.mjs` (`R2-21`).
 * 2. Repeated `ai_vision_allowed: false` via SSE `capabilities_changed` does NOT spuriously
 *    cancel an active text-only turn, while a true `true -> false` revocation immediately
 *    cancels the active turn (`R2-20`).
 */

import test from 'node:test'
import assert from 'node:assert/strict'
import http from 'node:http'
import { mkdirSync, mkdtempSync, rmSync, writeFileSync } from 'node:fs'
import { tmpdir } from 'node:os'
import { join } from 'node:path'

import { startAgentHost } from '../src/start.mjs'
import { AGENT_ENDPOINTS, AGENT_SSE_EVENTS } from '../src/uds-client.mjs'

async function waitFor(predicate, timeoutMs = 5_000, label = 'condition') {
  const deadline = Date.now() + timeoutMs
  while (Date.now() < deadline) {
    const val = await predicate()
    if (val) return val
    await new Promise(r => setTimeout(r, 15))
  }
  throw new Error(`Timed out after ${timeoutMs}ms waiting for ${label}`)
}

function readBody(req) {
  return new Promise((resolve, reject) => {
    const chunks = []
    req.on('data', c => chunks.push(Buffer.isBuffer(c) ? c : Buffer.from(c)))
    req.on('end', () => resolve(Buffer.concat(chunks)))
    req.on('error', reject)
  })
}

function writeSseEvent(res, event, data) {
  res.write(`event: ${event}\ndata: ${JSON.stringify(data)}\n\n`)
}

function writeAnthropicTextSse(res, text) {
  res.writeHead(200, { 'content-type': 'text/event-stream; charset=utf-8', 'cache-control': 'no-cache' })
  writeSseEvent(res, 'message_start', {
    type: 'message_start',
    message: {
      id: 'msg_r2',
      type: 'message',
      role: 'assistant',
      model: 'deepseek-flash',
      content: [],
      stop_reason: null,
      usage: { input_tokens: 10, output_tokens: 1 },
    },
  })
  writeSseEvent(res, 'content_block_start', { type: 'content_block_start', index: 0, content_block: { type: 'text', text: '' } })
  writeSseEvent(res, 'content_block_delta', { type: 'content_block_delta', index: 0, delta: { type: 'text_delta', text } })
  writeSseEvent(res, 'content_block_stop', { type: 'content_block_stop', index: 0 })
  writeSseEvent(res, 'message_delta', { type: 'message_delta', delta: { stop_reason: 'end_turn' }, usage: { output_tokens: 5 } })
  writeSseEvent(res, 'message_stop', { type: 'message_stop' })
  res.end()
}

test('R2-21: uds-client exports canonical AGENT_ENDPOINTS and AGENT_SSE_EVENTS', () => {
  assert.equal(AGENT_ENDPOINTS.CAPABILITIES, '/agent/capabilities')
  assert.equal(AGENT_ENDPOINTS.STATE, '/agent/state')
  assert.equal(AGENT_ENDPOINTS.CAMERA_JPEG, '/agent/camera.jpg')
  assert.equal(AGENT_ENDPOINTS.ACTIONS, '/agent/actions')
  assert.equal(AGENT_ENDPOINTS.ESTOP, '/agent/estop')
  assert.equal(AGENT_ENDPOINTS.EVENTS, '/agent/events')
  assert.equal(AGENT_ENDPOINTS.REPLY, '/agent/reply')

  assert.equal(AGENT_SSE_EVENTS.CONNECTED, 'connected')
  assert.equal(AGENT_SSE_EVENTS.USER_TURN, 'user_turn')
  assert.equal(AGENT_SSE_EVENTS.CONTROL_EPOCH_CHANGED, 'control_epoch_changed')
  assert.equal(AGENT_SSE_EVENTS.CAPABILITIES_CHANGED, 'capabilities_changed')
  assert.equal(AGENT_SSE_EVENTS.VISION_CHANGED, 'vision_changed')
  assert.equal(AGENT_SSE_EVENTS.EXECUTION_UPDATED, 'execution_updated')
  assert.equal(AGENT_SSE_EVENTS.ESTOP_CONFIRMED, 'estop_confirmed')
})

test('R2-20: repeated ai_vision_allowed=false does NOT cancel active text-only turn, while true->false revokes & cancels', async () => {
  const tmpDir = mkdtempSync(join(tmpdir(), 'r2-vision-ssot-'))
  const socketPath = join(tmpDir, 'agent.sock')
  const stateDir = join(tmpDir, 'state')
  const credDir = join(tmpDir, 'creds')
  const configPath = join(tmpDir, 'agent-config.json')
  mkdirSync(credDir, { recursive: true })
  writeFileSync(join(credDir, 'llm-api-token'), 'test-r2-key\n', { encoding: 'utf8', mode: 0o600 })

  let capabilities = {
    capability_revision: 'rev-1',
    boot_id: 'boot-r2',
    hal_boot_id: 'hal-r2',
    urdf_sha256: 'urdf-r2',
    skills: [],
    tools: [],
    ai_vision_allowed: false,
    camera_gen: 1,
  }
  const replies = []
  /** @type {Set<http.ServerResponse>} */
  const sseClients = new Set()
  /** @type {Set<http.ServerResponse>} */
  const openLlmResponses = new Set()

  const udsServer = http.createServer(async (req, res) => {
    const url = req.url ?? '/'
    if (req.method === 'GET' && url === AGENT_ENDPOINTS.CAPABILITIES) {
      res.writeHead(200, { 'content-type': 'application/json' })
      res.end(JSON.stringify(capabilities))
      return
    }
    if (req.method === 'GET' && url === AGENT_ENDPOINTS.STATE) {
      res.writeHead(200, { 'content-type': 'application/json' })
      res.end(JSON.stringify({ boot_id: 'boot-r2', control_epoch: 1, owner: 'agent' }))
      return
    }
    if (req.method === 'POST' && url === AGENT_ENDPOINTS.REPLY) {
      const raw = (await readBody(req)).toString('utf8')
      replies.push(JSON.parse(raw))
      res.writeHead(200, { 'content-type': 'application/json' })
      res.end(JSON.stringify({ ok: true }))
      return
    }
    if (req.method === 'GET' && url === AGENT_ENDPOINTS.EVENTS) {
      res.writeHead(200, { 'content-type': 'text/event-stream; charset=utf-8', 'cache-control': 'no-cache' })
      sseClients.add(res)
      req.on('close', () => sseClients.delete(res))
      writeSseEvent(res, AGENT_SSE_EVENTS.CONNECTED, {
        boot_id: 'boot-r2',
        host_session_id: 'sess-r2',
        control_epoch: 1,
        owner: 'agent',
        capability_revision: capabilities.capability_revision,
        ai_vision_allowed: capabilities.ai_vision_allowed,
        camera_gen: capabilities.camera_gen,
      })
      return
    }
    res.writeHead(404)
    res.end()
  })

  let llmCallIdx = 0
  let releaseTurn1
  let turn1Started = false
  const turn1ReleasePromise = new Promise(r => { releaseTurn1 = r })
  let turn2Started = false
  let turn2Aborted = false

  const llmServer = http.createServer(async (req, res) => {
    openLlmResponses.add(res)
    res.on('close', () => openLlmResponses.delete(res))
    await readBody(req)
    llmCallIdx += 1
    if (llmCallIdx === 1) {
      turn1Started = true
      await turn1ReleasePromise
      if (!res.destroyed && !res.writableEnded) {
        writeAnthropicTextSse(res, 'Text-only turn survived repeated vision=false')
      }
      return
    }
    if (llmCallIdx === 2) {
      res.on('close', () => {
        if (!res.writableEnded) turn2Aborted = true
      })
      turn2Started = true
      // Keep stream open until aborted by true->false revocation.
      res.writeHead(200, { 'content-type': 'text/event-stream; charset=utf-8', 'cache-control': 'no-cache' })
      res.flushHeaders?.()
      return
    }
    writeAnthropicTextSse(res, 'fallback')
  })

  await new Promise((resolve, reject) => {
    udsServer.once('error', reject)
    udsServer.listen(socketPath, resolve)
  })
  await new Promise((resolve, reject) => {
    llmServer.once('error', reject)
    llmServer.listen(0, '127.0.0.1', resolve)
  })
  const llmAddr = llmServer.address()

  writeFileSync(configPath, JSON.stringify({
    socketPath,
    stateDir,
    providerBackend: 'deepseek-api-key',
    provider: 'deepseek-official',
    model: 'deepseek-flash',
    reasoningEffort: 'off',
    baseURL: `http://127.0.0.1:${llmAddr.port}/anthropic`,
    autoVisionOnTurn: false,
  }), 'utf8')

  const prevApiKey = process.env.DEEPSEEK_API_KEY
  delete process.env.DEEPSEEK_API_KEY

  let host
  try {
    host = await startAgentHost({
      configPath,
      credentialsDirectory: credDir,
      logger: { warn() {}, debug() {}, info() {}, error() {} },
    })
    await host.onboard.ready
    await waitFor(() => host.onboard.getState().hostSessionId === 'sess-r2', 3_000, 'SSE connected')

    // 1. Start text-only turn while ai_vision_allowed === false.
    for (const c of sseClients) {
      writeSseEvent(c, AGENT_SSE_EVENTS.USER_TURN, {
        turn_id: 'turn-text-only',
        control_epoch: 1,
        text: 'What is your status?',
      })
    }
    await waitFor(() => turn1Started, 3_000, 'turn 1 LLM request started')

    // 2. Emit repeated capabilities_changed with ai_vision_allowed STILL false!
    capabilities = { ...capabilities, capability_revision: 'rev-2', ai_vision_allowed: false, camera_gen: 1 }
    for (const c of sseClients) {
      writeSseEvent(c, AGENT_SSE_EVENTS.CAPABILITIES_CHANGED, {
        capability_revision: 'rev-2',
        ai_vision_allowed: false,
        camera_gen: 1,
      })
    }
    await waitFor(() => host.onboard.getState().capabilityRevision === 'rev-2', 3_000, 'rev-2 applied')

    // Release LLM stream: text-only turn MUST complete without being cancelled!
    releaseTurn1()
    const finalReply = await waitFor(
      () => replies.find(r => r.turn_id === 'turn-text-only' && r.kind === 'final'),
      3_000,
      'text-only final reply',
    )
    assert.match(finalReply.text, /survived repeated vision=false/)

    // 3. Now enable vision (false -> true), start turn 2, then revoke (true -> false) mid-turn!
    capabilities = { ...capabilities, capability_revision: 'rev-3', ai_vision_allowed: true, camera_gen: 1 }
    for (const c of sseClients) {
      writeSseEvent(c, AGENT_SSE_EVENTS.CAPABILITIES_CHANGED, {
        capability_revision: 'rev-3',
        ai_vision_allowed: true,
        camera_gen: 1,
      })
    }
    await waitFor(() => host.onboard.getState().aiVisionAllowed === true, 3_000, 'vision enabled')

    for (const c of sseClients) {
      writeSseEvent(c, AGENT_SSE_EVENTS.USER_TURN, {
        turn_id: 'turn-revoked',
        control_epoch: 1,
        text: 'Describe camera view',
      })
    }
    await waitFor(() => turn2Started, 3_000, 'turn 2 LLM request started')

    const genBeforeRevoke = host.onboard.getState().visionAuthGen
    capabilities = { ...capabilities, capability_revision: 'rev-4', ai_vision_allowed: false, camera_gen: 2 }
    for (const c of sseClients) {
      writeSseEvent(c, AGENT_SSE_EVENTS.CAPABILITIES_CHANGED, {
        capability_revision: 'rev-4',
        ai_vision_allowed: false,
        camera_gen: 2,
      })
    }
    await waitFor(() => turn2Aborted, 3_000, 'true->false revocation must cancel active turn')
    assert.equal(host.onboard.getState().aiVisionAllowed, false)
    assert.ok(host.onboard.getState().visionAuthGen > genBeforeRevoke)
  } finally {
    releaseTurn1?.()
    if (host) await host.stop()
    for (const r of openLlmResponses) {
      if (!r.writableEnded) r.destroy()
    }
    openLlmResponses.clear()
    for (const c of sseClients) c.destroy()
    udsServer.closeAllConnections?.()
    await new Promise(resolve => udsServer.close(resolve))
    llmServer.closeAllConnections?.()
    await new Promise(resolve => llmServer.close(resolve))
    if (prevApiKey !== undefined) process.env.DEEPSEEK_API_KEY = prevApiKey
    rmSync(tmpDir, { recursive: true, force: true })
  }
})

test('Pillar 4: vision_changed updates aiVisionGen without refetching capabilities; camera_gen bump with unchanged ai_vision_gen does NOT cancel', async () => {
  const { computeCapabilityTransition } = await import('../src/plugin-helpers.mjs')
  const base = Object.freeze({
    seq: 1,
    instanceGen: 1,
    revision: 'rev-1',
    aiVisionAllowed: true,
    aiVisionGen: 2,
    cameraGen: 5,
    capabilities: null,
  })
  // Toggling web_preview bumps camera_gen (5 -> 6) while ai_vision_gen stays 2 -> must NOT cancel!
  const webPreviewToggle = computeCapabilityTransition(base, {
    seq: 2,
    instanceGen: 1,
    aiVisionAllowed: true,
    aiVisionGen: 2,
    cameraGen: 6,
  })
  assert.equal(webPreviewToggle.shouldCancel, false)
  assert.equal(webPreviewToggle.visionGenChanged, false)
  assert.equal(webPreviewToggle.snapshot.aiVisionGen, 2)
  assert.equal(webPreviewToggle.snapshot.cameraGen, 6)

  // Toggling ai_vision bumps ai_vision_gen (2 -> 3) -> MUST cancel and revoke!
  const aiVisionRestart = computeCapabilityTransition(webPreviewToggle.snapshot, {
    seq: 3,
    instanceGen: 1,
    aiVisionAllowed: true,
    aiVisionGen: 3,
    cameraGen: 7,
  })
  assert.equal(aiVisionRestart.shouldCancel, true)
  assert.equal(aiVisionRestart.visionGenChanged, true)
  assert.equal(aiVisionRestart.snapshot.aiVisionGen, 3)
})
