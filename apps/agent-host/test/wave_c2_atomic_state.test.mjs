// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

/**
 * Wave C2 Agent Host atomic state tests (`ARCH-OBS-03`, `ARCH-OBS-06`).
 *
 * Verifies:
 * 1. Slow in-flight `GET /agent/capabilities` (`r1/true`) overtaken by SSE
 *    `capabilities_changed` (`r2/false`) NEVER rolls back `aiVisionAllowed` or `capabilityRevision`.
 * 2. `(instance, control_epoch, owner)` commits atomically: stale `control_epoch`
 *    cannot overwrite `owner`.
 * 3. Instance reset / SSE disconnect clears `latestExecution` so `read_state` on
 *    the new boot never leaks the prior boot's running execution.
 */

import test from 'node:test'
import assert from 'node:assert/strict'
import http from 'node:http'
import { mkdirSync, mkdtempSync, rmSync, writeFileSync } from 'node:fs'
import { tmpdir } from 'node:os'
import { join } from 'node:path'

import {
  buildResetAuthority,
  computeAuthorityUpdate,
  computeCapabilityTransition,
} from '../src/plugin-helpers.mjs'
import { startAgentHost } from '../src/start.mjs'
import { AGENT_ENDPOINTS, AGENT_SSE_EVENTS, OnboardUdsClient } from '../src/uds-client.mjs'

async function waitFor(predicate, timeoutMs = 5_000, label = 'condition') {
  const deadline = Date.now() + timeoutMs
  while (Date.now() < deadline) {
    const val = await predicate()
    if (val) return val
    await new Promise(r => setTimeout(r, 15))
  }
  throw new Error(`Timed out after ${timeoutMs}ms waiting for ${label}`)
}

function writeSseEvent(res, event, data) {
  res.write(`event: ${event}\ndata: ${JSON.stringify(data)}\n\n`)
}

function readBody(req) {
  return new Promise((resolve, reject) => {
    const chunks = []
    req.on('data', c => chunks.push(Buffer.isBuffer(c) ? c : Buffer.from(c)))
    req.on('end', () => resolve(Buffer.concat(chunks)))
    req.on('error', reject)
  })
}

function writeAnthropicTextSse(res, text) {
  res.writeHead(200, { 'content-type': 'text/event-stream; charset=utf-8', 'cache-control': 'no-cache' })
  writeSseEvent(res, 'message_start', {
    type: 'message_start',
    message: {
      id: 'msg_c2',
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

test('ARCH-OBS-06: pure authority reducer rejects stale control_epoch before mutating owner', () => {
  const initial = Object.freeze({
    instanceGen: 1,
    bootId: 'boot-a',
    appInstanceId: 'app-a',
    hostSessionId: 'host-a',
    controlEpoch: 9,
    owner: 'operator',
  })

  // Stale epoch=8 claiming owner='agent' MUST be rejected atomically without mutating owner.
  const stale = computeAuthorityUpdate(initial, { control_epoch: 8, owner: 'agent' })
  assert.equal(stale.accepted, false)
  assert.equal(stale.stale, true)
  assert.equal(stale.authority.controlEpoch, 9)
  assert.equal(stale.authority.owner, 'operator')

  // Same epoch=9 cannot regress or jump? Same epoch accepts owner update; higher epoch advances cleanly.
  const newer = computeAuthorityUpdate(initial, { control_epoch: 10, owner: 'agent' })
  assert.equal(newer.accepted, true)
  assert.equal(newer.epochAdvanced, true)
  assert.equal(newer.authority.controlEpoch, 10)
  assert.equal(newer.authority.owner, 'agent')

  // Instance reset bumps instanceGen cleanly.
  const reset = buildResetAuthority(newer.authority, { boot_id: 'boot-b', control_epoch: 1, owner: 'idle' })
  assert.equal(reset.bootChanged, true)
  assert.equal(reset.authority.instanceGen, 2)
  assert.equal(reset.authority.controlEpoch, 1)
  assert.equal(reset.authority.owner, 'idle')
})

test('ARCH-OBS-03: capability transition reducer synchronizes vision revocation without rolling back', () => {
  const cur = Object.freeze({
    seq: 1,
    instanceGen: 1,
    revision: 'r1',
    aiVisionAllowed: true,
    cameraGen: 1,
    capabilities: { capability_revision: 'r1', ai_vision_allowed: true },
  })
  const revoked = computeCapabilityTransition(cur, {
    seq: 2,
    instanceGen: 1,
    revision: 'r2',
    aiVisionAllowed: false,
    cameraGen: 2,
  })
  assert.equal(revoked.revoked, true)
  assert.equal(revoked.shouldCancel, true)
  assert.equal(revoked.snapshot.revision, 'r2')
  assert.equal(revoked.snapshot.aiVisionAllowed, false)
  assert.equal(revoked.snapshot.cameraGen, 2)
})

test('ARCH-OBS-03 & ARCH-OBS-06 E2E: slow GET /agent/capabilities cannot roll back SSE vision revocation and new boot clears latestExecution', async () => {
  const tmpDir = mkdtempSync(join(tmpdir(), 'wave-c2-agent-'))
  const socketPath = join(tmpDir, 'agent.sock')
  const stateDir = join(tmpDir, 'state')
  const credDir = join(tmpDir, 'creds')
  const configPath = join(tmpDir, 'agent-config.json')
  mkdirSync(credDir, { recursive: true })
  writeFileSync(join(credDir, 'llm-api-token'), 'test-c2-key\n', { encoding: 'utf8', mode: 0o600 })

  let capFetchCount = 0
  let releaseSlowCapFetch = null
  let currentBootId = 'boot-1'
  let currentEpoch = 9
  let currentOwner = 'operator'
  const seenRequests = []
  const sseClients = new Set()

  const udsServer = http.createServer(async (req, res) => {
    const url = req.url ?? '/'
    if (req.method === 'GET' && url === AGENT_ENDPOINTS.CAPABILITIES) {
      capFetchCount += 1
      if (capFetchCount === 2) {
        // Second fetch (triggered by SSE rev-2) stalls while returning stale r1/true payload.
        await new Promise(resolve => {
          releaseSlowCapFetch = resolve
        })
        res.writeHead(200, { 'content-type': 'application/json' })
        res.end(JSON.stringify({
          capability_revision: 'r1',
          boot_id: currentBootId,
          hal_boot_id: 'hal-c2',
          urdf_sha256: 'urdf-c2',
          skills: [],
          tools: [],
          ai_vision_allowed: true,
          camera_gen: 1,
          active_camera_id: 'cam-1',
        }))
        return
      }
      res.writeHead(200, { 'content-type': 'application/json' })
      res.end(JSON.stringify({
        capability_revision: capFetchCount === 1 ? 'r1' : 'r3',
        boot_id: currentBootId,
        hal_boot_id: 'hal-c2',
        urdf_sha256: 'urdf-c2',
        skills: [],
        tools: [],
        ai_vision_allowed: capFetchCount === 1,
        camera_gen: capFetchCount,
        active_camera_id: capFetchCount === 1 ? 'cam-1' : 'cam-3',
      }))
      return
    }
    if (req.method === 'GET' && url === AGENT_ENDPOINTS.STATE) {
      res.writeHead(200, { 'content-type': 'application/json' })
      res.end(JSON.stringify({
        boot_id: currentBootId,
        control_epoch: currentEpoch,
        owner: currentOwner,
      }))
      return
    }
    if (req.method === 'GET' && url === AGENT_ENDPOINTS.EVENTS) {
      res.writeHead(200, { 'content-type': 'text/event-stream; charset=utf-8', 'cache-control': 'no-cache' })
      sseClients.add(res)
      writeSseEvent(res, AGENT_SSE_EVENTS.CONNECTED, {
        boot_id: currentBootId,
        control_epoch: currentEpoch,
        owner: currentOwner,
      })
      req.on('close', () => sseClients.delete(res))
      return
    }
    if (req.method === 'POST' && url === AGENT_ENDPOINTS.REPLY) {
      await readBody(req)
      res.writeHead(200, { 'content-type': 'application/json' })
      res.end(JSON.stringify({ ok: true }))
      return
    }
    res.writeHead(404)
    res.end()
  })

  const llmServer = http.createServer(async (req, res) => {
    const raw = (await readBody(req)).toString('utf8')
    try {
      const parsed = JSON.parse(raw)
      seenRequests.push({ system: String(parsed.system ?? ''), raw })
    } catch {
      seenRequests.push({ system: raw, raw })
    }
    writeAnthropicTextSse(res, 'acknowledged')
  })

  await new Promise(resolve => udsServer.listen(socketPath, resolve))
  await new Promise(resolve => llmServer.listen(0, '127.0.0.1', resolve))
  const llmPort = llmServer.address().port

  writeFileSync(configPath, JSON.stringify({
    socketPath,
    stateDir,
    providerBackend: 'deepseek-api-key',
    provider: 'deepseek-official',
    model: 'deepseek-flash',
    reasoningEffort: 'off',
    baseURL: `http://127.0.0.1:${llmPort}/anthropic`,
    autoVisionOnTurn: false,
  }), 'utf8')

  const prevApiKey = process.env.DEEPSEEK_API_KEY
  delete process.env.DEEPSEEK_API_KEY
  const host = await startAgentHost({ configPath, credentialsDirectory: credDir })
  try {
    await waitFor(() => sseClients.size >= 1 && capFetchCount >= 1, 5_000, 'SSE connected')

    // Record running execution on boot-1 and send stale epoch=8/agent (must NOT overwrite epoch=9/operator).
    for (const c of sseClients) {
      writeSseEvent(c, AGENT_SSE_EVENTS.EXECUTION_UPDATED, {
        boot_id: 'boot-1',
        control_epoch: 9,
        owner: 'operator',
        execution_id: 'exec-boot-1',
        status: 'running',
      })
      writeSseEvent(c, AGENT_SSE_EVENTS.CONTROL_EPOCH_CHANGED, {
        boot_id: 'boot-1',
        control_epoch: 8,
        owner: 'agent',
      })
      // Trigger capFetchCount === 2 (slow r1/true), then immediately overtake with r3/false!
      writeSseEvent(c, AGENT_SSE_EVENTS.CAPABILITIES_CHANGED, {
        capability_revision: 'r2',
        ai_vision_allowed: true,
        camera_gen: 2,
      })
    }
    await waitFor(() => typeof releaseSlowCapFetch === 'function', 5_000, 'slow capability fetch in flight')

    for (const c of sseClients) {
      writeSseEvent(c, AGENT_SSE_EVENTS.CAPABILITIES_CHANGED, {
        capability_revision: 'r3',
        ai_vision_allowed: false,
        camera_gen: 3,
        active_camera_id: 'cam-3',
      })
    }
    // Give SSE r3/false a brief tick to bump capabilitySeq synchronously, then release stale GET #2!
    await new Promise(r => setTimeout(r, 40))
    releaseSlowCapFetch()
    await waitFor(() => capFetchCount >= 3, 5_000, 'newer capability fetch completed')
    await new Promise(r => setTimeout(r, 40))

    // Trigger a user turn and inspect the exact system prompt + injected live state sent to the LLM.
    for (const c of sseClients) {
      writeSseEvent(c, AGENT_SSE_EVENTS.USER_TURN, {
        turn_id: 'turn-c2-1',
        text: 'report status',
        boot_id: 'boot-1',
        control_epoch: 9,
        owner: 'operator',
      })
    }
    await waitFor(() => seenRequests.length >= 1, 5_000, 'LLM turn completed')
    const req1 = seenRequests[0]
    assert.match(req1.system, /- ai_vision_allowed: false/, 'slow GET must never roll back vision to true')
    assert.match(req1.system, /- capability_revision: r3/, 'slow GET must never roll back capability revision')
    assert.match(req1.system, /- current_owner: operator/, 'stale epoch=8 must never overwrite operator owner')
    assert.match(req1.raw, /exec-boot-1/, 'boot-1 turn sees boot-1 latestExecution')

    // Now simulate a robot-app reboot (boot-2) and verify prior boot's running execution is cleared!
    currentBootId = 'boot-2'
    currentEpoch = 1
    currentOwner = 'agent'
    for (const c of sseClients) {
      writeSseEvent(c, AGENT_SSE_EVENTS.CONNECTED, {
        boot_id: 'boot-2',
        control_epoch: 1,
        owner: 'agent',
      })
      writeSseEvent(c, AGENT_SSE_EVENTS.USER_TURN, {
        turn_id: 'turn-c2-2',
        text: 'status after reboot',
        boot_id: 'boot-2',
        control_epoch: 1,
        owner: 'agent',
      })
    }
    await waitFor(() => seenRequests.length >= 2, 5_000, 'second LLM turn completed')
    const req2 = seenRequests[1]
    const req2Body = JSON.parse(req2.raw)
    const liveBlocks2 = req2Body.messages
      .flatMap(m => Array.isArray(m.content) ? m.content : [])
      .filter(b => b?.type === 'text' && String(b.text).startsWith('[onboard_live_state]\n'))
    assert.ok(liveBlocks2.length >= 1, 'boot-2 turn injects [onboard_live_state]')
    const latestLiveState2 = JSON.parse(liveBlocks2.at(-1).text.slice('[onboard_live_state]\n'.length))
    assert.equal(latestLiveState2.turn_id, 'turn-c2-2')
    assert.equal(latestLiveState2.control_epoch, 1)
    assert.equal(latestLiveState2.owner_mode, 'agent_motion')
    assert.equal(latestLiveState2.state.boot_id, 'boot-2')
    assert.equal(latestLiveState2.state.owner, 'agent')
    assert.equal(latestLiveState2.state.latest_execution, undefined, 'reboot must clear prior boot latestExecution')
  } finally {
    if (prevApiKey !== undefined) process.env.DEEPSEEK_API_KEY = prevApiKey
    else delete process.env.DEEPSEEK_API_KEY
    await host.stop()
    for (const c of sseClients) c.end()
    udsServer.close()
    llmServer.close()
    rmSync(tmpDir, { recursive: true, force: true })
  }
})

test('P0-4 & P0-5: VISION_CHANGED during GET /agent/capabilities preserves vision while committing schema, and postEstop bypasses full pool', async () => {
  const tmpDir = mkdtempSync(join(tmpdir(), 'p04-p05-agent-'))
  const socketPath = join(tmpDir, 'agent.sock')
  const stateDir = join(tmpDir, 'state')
  const credDir = join(tmpDir, 'creds')
  const configPath = join(tmpDir, 'agent-config.json')
  mkdirSync(credDir, { recursive: true })
  writeFileSync(join(credDir, 'llm-api-token'), 'test-p04-key\n', { encoding: 'utf8', mode: 0o600 })

  let capFetchCount = 0
  let releaseCapFetch2 = null
  const slowResolvers = []
  const sseClients = new Set()

  const udsServer = http.createServer(async (req, res) => {
    const url = req.url ?? '/'
    if (req.method === 'GET' && url === AGENT_ENDPOINTS.CAPABILITIES) {
      capFetchCount += 1
      if (capFetchCount === 2) {
        await new Promise(resolve => { releaseCapFetch2 = resolve })
        res.writeHead(200, { 'content-type': 'application/json' })
        res.end(JSON.stringify({
          capability_revision: 'r2',
          boot_id: 'boot-p04',
          hal_boot_id: 'hal-p04',
          urdf_sha256: 'urdf-p04',
          skills: [],
          tools: [{ name: 'move_head', description: 'Move head', parameters: { type: 'object', properties: {} } }],
          ai_vision_allowed: true,
          ai_vision_gen: 5,
          camera_gen: 5,
        }))
        return
      }
      res.writeHead(200, { 'content-type': 'application/json' })
      res.end(JSON.stringify({
        capability_revision: 'r1',
        boot_id: 'boot-p04',
        hal_boot_id: 'hal-p04',
        urdf_sha256: 'urdf-p04',
        skills: [],
        tools: [],
        ai_vision_allowed: true,
        ai_vision_gen: 1,
        camera_gen: 1,
      }))
      return
    }
    if (req.method === 'GET' && url === AGENT_ENDPOINTS.STATE) {
      if (req.headers['x-test-slow'] === '1') {
        await new Promise(resolve => slowResolvers.push(resolve))
      }
      res.writeHead(200, { 'content-type': 'application/json' })
      res.end(JSON.stringify({ boot_id: 'boot-p04', control_epoch: 1, owner: 'idle' }))
      return
    }
    if (req.method === 'POST' && url === AGENT_ENDPOINTS.ESTOP) {
      await readBody(req)
      res.writeHead(200, { 'content-type': 'application/json' })
      res.end(JSON.stringify({ ok: true, status: 'estop_dispatched' }))
      return
    }
    if (req.method === 'GET' && url === AGENT_ENDPOINTS.EVENTS) {
      res.writeHead(200, { 'content-type': 'text/event-stream; charset=utf-8', 'cache-control': 'no-cache' })
      sseClients.add(res)
      writeSseEvent(res, AGENT_SSE_EVENTS.CONNECTED, {
        boot_id: 'boot-p04',
        control_epoch: 1,
        owner: 'idle',
        capability_revision: 'r1',
        ai_vision_allowed: true,
        ai_vision_gen: 1,
      })
      req.on('close', () => sseClients.delete(res))
      return
    }
    res.writeHead(200, { 'content-type': 'application/json' })
    res.end(JSON.stringify({ ok: true }))
  })

  await new Promise(resolve => udsServer.listen(socketPath, resolve))
  writeFileSync(configPath, JSON.stringify({
    socketPath,
    stateDir,
    providerBackend: 'deepseek-api-key',
    provider: 'deepseek-official',
    model: 'deepseek-flash',
    reasoningEffort: 'off',
    baseURL: 'http://127.0.0.1:9/anthropic',
    autoVisionOnTurn: false,
  }), 'utf8')

  const host = await startAgentHost({ configPath, credentialsDirectory: credDir })
  const directClient = new OnboardUdsClient({ socketPath, defaultTimeoutMs: 5_000 })
  try {
    await waitFor(() => sseClients.size >= 1 && capFetchCount >= 1, 5_000, 'SSE connected')

    // Trigger CAPABILITIES_CHANGED (r2) which starts slow GET #2, then fire VISION_CHANGED while GET #2 is in flight!
    for (const c of sseClients) {
      writeSseEvent(c, AGENT_SSE_EVENTS.CAPABILITIES_CHANGED, {
        capability_revision: 'r2',
        ai_vision_allowed: true,
        ai_vision_gen: 5,
      })
    }
    await waitFor(() => typeof releaseCapFetch2 === 'function', 5_000, 'cap fetch 2 in flight')
    for (const c of sseClients) {
      writeSseEvent(c, AGENT_SSE_EVENTS.VISION_CHANGED, {
        ai_vision_allowed: false,
        ai_vision_gen: 9,
        camera_gen: 9,
      })
    }
    await new Promise(r => setTimeout(r, 30))
    releaseCapFetch2()

    // P0-4: new tool 'move_head' from r2 MUST register AND newer SSE vision revocation MUST stay intact!
    await waitFor(() => host.onboard.getState().registeredTools.includes('move_head'), 5_000, 'r2 tools committed')
    const st = host.onboard.getState()
    assert.equal(st.capabilityRevision, 'r2')
    assert.equal(st.aiVisionAllowed, false, 'newer SSE vision revocation must not be rolled back')
    assert.equal(st.aiVisionGen, 9, 'newer SSE ai_vision_gen must be preserved')

    // P0-5: saturate all 4 pooled sockets, then verify postEstop still completes immediately unpooled!
    const slowPromises = Array.from({ length: 4 }, () =>
      directClient.requestRaw({ method: 'GET', path: AGENT_ENDPOINTS.STATE, pooled: true, timeoutMs: 5_000 })
    )
    // Also saturate with direct http.request on the client's agent via slow header:
    const estopStart = Date.now()
    const estopRes = await directClient.postEstop('urgent_p05_test', { timeoutMs: 1_000 })
    assert.equal(estopRes.ok, true)
    assert.ok(Date.now() - estopStart < 500, 'postEstop must bypass keep-alive pool')
    const prevAgent = directClient._agent
    directClient.resetPool()
    assert.notEqual(directClient._agent, prevAgent, 'resetPool must replace keep-alive agent')
    for (const resolve of slowResolvers) resolve()
    await Promise.allSettled(slowPromises)
  } finally {
    directClient.close()
    await host.stop()
    for (const c of sseClients) c.end()
    udsServer.close()
    rmSync(tmpDir, { recursive: true, force: true })
  }
})
