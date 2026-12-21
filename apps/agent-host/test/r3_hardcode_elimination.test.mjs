// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

/**
 * Round 3 hardcode elimination regression tests for Agent Host (R3-01, R3-02, R3-03).
 */

import test from 'node:test'
import assert from 'node:assert/strict'
import { chmodSync, mkdirSync, mkdtempSync, rmSync, symlinkSync, writeFileSync } from 'node:fs'
import { tmpdir } from 'node:os'
import { join } from 'node:path'

import { loadSystemdCredential, resolveHostConfig, startAgentHost } from '../src/start.mjs'
import { UdsHttpError } from '../src/uds-client.mjs'
import {
  WAIT_DURATION_MS_POLICY,
  isEstopToolSpec,
  registerDynamicCapabilityTools,
  registerLocalHostTools,
} from '../src/plugin-helpers.mjs'

test('R3-01: DeepSeek defaults apply only to deepseek-api-key backend; pi-ai requires explicit model & credential', async () => {
  const dsCfg = resolveHostConfig({ skipConfigFile: true }, {})
  assert.equal(dsCfg.providerBackend, 'deepseek-api-key')
  assert.equal(dsCfg.provider, 'deepseek-official')
  assert.equal(dsCfg.model, 'deepseek-flash')
  assert.equal(dsCfg.apiKeyEnv, 'DEEPSEEK_API_KEY')

  // pi-ai with non-DeepSeek provider must NOT silently inherit deepseek-flash or DEEPSEEK_API_KEY.
  const piMissing = resolveHostConfig({
    skipConfigFile: true,
    providerBackend: 'pi-ai',
    piAi: {
      providers: {
        'qwen-local': {
          api: 'openai-completions',
          baseURL: 'http://127.0.0.1:1/v1',
        },
      },
    },
  }, {})
  assert.equal(piMissing.providerBackend, 'pi-ai')
  assert.equal(piMissing.provider, 'qwen-local')
  assert.equal(piMissing.model, undefined)
  assert.equal(piMissing.apiKeyEnv, undefined)

  // pi-ai resolves defaultModel and apiKeyEnv from declared provider profile.
  const piProfiled = resolveHostConfig({
    skipConfigFile: true,
    providerBackend: 'pi-ai',
    piAi: {
      providers: {
        'qwen-local': {
          api: 'openai-completions',
          baseURL: 'http://127.0.0.1:1/v1',
          defaultModel: 'qwen2.5-vl-72b',
          apiKeyEnv: 'QWEN_API_KEY',
        },
      },
    },
  }, {})
  assert.equal(piProfiled.model, 'qwen2.5-vl-72b')
  assert.equal(piProfiled.apiKeyEnv, 'QWEN_API_KEY')

  // startAgentHost rejects non-DeepSeek pi-ai missing model or credential config.
  const workDir = mkdtempSync(join(tmpdir(), 'r3-agent-host-piai-'))
  try {
    await assert.rejects(
      startAgentHost({
        skipConfigFile: true,
        stateDir: join(workDir, 'state1'),
        providerBackend: 'pi-ai',
        piAi: {
          providers: {
            'qwen-local': {
              api: 'openai-completions',
              baseURL: 'http://127.0.0.1:1/v1',
              apiKeyEnv: 'QWEN_API_KEY',
            },
          },
        },
      }),
      /explicit model/i,
    )

    await assert.rejects(
      startAgentHost({
        skipConfigFile: true,
        stateDir: join(workDir, 'state2'),
        providerBackend: 'pi-ai',
        model: 'qwen2.5-vl-72b',
        piAi: {
          providers: {
            'qwen-local': {
              api: 'openai-completions',
              baseURL: 'http://127.0.0.1:1/v1',
            },
          },
        },
      }),
      /explicit credential/i,
    )

    const credDir = join(workDir, 'creds')
    mkdirSync(credDir, { recursive: true })
    writeFileSync(join(credDir, 'llm-api-token'), 'secret-token\n', { encoding: 'utf8', mode: 0o600 })
    assert.throws(
      () => loadSystemdCredential({ credentialsDirectory: credDir, apiKeyEnv: undefined }, {}),
      /apiKeyEnv/i,
    )
  } finally {
    rmSync(workDir, { recursive: true, force: true })
  }
})

test('R3-02: isEstopToolSpec honors authoritative capability metadata over bare tool names', async () => {
  assert.equal(isEstopToolSpec({ name: 'estop', kind: 'ordinary', estop: false }), false)
  assert.equal(isEstopToolSpec({ name: 'estop', kind: 'ordinary' }), false)
  assert.equal(isEstopToolSpec({ name: 'emergency_stop', estop: false }), false)
  assert.equal(isEstopToolSpec({ name: 'emergency_stop', kind: 'estop', estop: false }), false)
  assert.equal(isEstopToolSpec({ name: 'custom_halt', kind: 'estop' }), true)
  assert.equal(isEstopToolSpec({ name: 'custom_halt', estop: true }), true)
  // Legacy mock fixtures omitting both `kind` and `estop` retain fallback recognition.
  assert.equal(isEstopToolSpec({ name: 'estop' }), true)
  assert.equal(isEstopToolSpec({ name: 'emergency_stop' }), true)
  assert.equal(isEstopToolSpec({ name: 'walk_skill' }), false)

  // Verify dynamic registration routes `{name: 'estop', kind: 'ordinary', estop: false}` via postAction, not postEstop.
  const registered = new Map()
  const mockCtx = {
    tools: {
      register(def) {
        registered.set(def.name, def)
        return () => registered.delete(def.name)
      },
    },
  }
  const calls = { action: [], estop: [] }
  const callStepBindings = new Map([
    ['call-1', { turnId: 't-1', controlEpoch: 1, capabilityRevision: 'rev-1' }],
    ['call-2', { turnId: 't-1', controlEpoch: 1, capabilityRevision: 'rev-1' }],
  ])
  const hooks = {
    callStepBindings,
    client: {
      async postAction(payload) {
        calls.action.push(payload)
        return { ok: true, status: 'completed' }
      },
      async postEstop(reason) {
        calls.estop.push(reason)
        return { ok: true, status: 'estop_latched' }
      },
    },
  }
  const { metaMap } = registerDynamicCapabilityTools(mockCtx, {
    capability_revision: 'rev-1',
    tools: [
      { name: 'estop', kind: 'ordinary', estop: false, parameters: { type: 'object', properties: {} } },
      { name: 'halt_now', kind: 'estop', parameters: { type: 'object', properties: {} } },
    ],
  }, hooks)

  assert.equal(metaMap.get('estop')?.estop, false)
  assert.equal(metaMap.get('halt_now')?.estop, true)

  const ac = new AbortController()
  await registered.get('estop').execute({}, { callId: 'call-1', signal: ac.signal })
  assert.equal(calls.action.length, 1)
  assert.equal(calls.estop.length, 0)

  await registered.get('halt_now').execute({ reason: 'test_halt' }, { callId: 'call-2', signal: ac.signal })
  assert.equal(calls.estop.length, 1)
  assert.equal(calls.estop[0], 'test_halt')
})

test('R3-03: wait tool schema bounds, descriptions, and clamping derive from WAIT_DURATION_MS_POLICY', async () => {
  const registered = new Map()
  const mockCtx = {
    tools: {
      register(def) {
        registered.set(def.name, def)
        return () => registered.delete(def.name)
      },
    },
  }
  registerLocalHostTools(mockCtx, {})
  const waitTool = registered.get('wait')
  assert.ok(waitTool)
  assert.equal(waitTool.parameters.properties.ms.minimum, WAIT_DURATION_MS_POLICY.min)
  assert.equal(waitTool.parameters.properties.ms.maximum, WAIT_DURATION_MS_POLICY.max)
  assert.ok(waitTool.description.includes(`${WAIT_DURATION_MS_POLICY.min}-${WAIT_DURATION_MS_POLICY.max}`))
  assert.ok(
    waitTool.parameters.properties.ms.description.includes(
      `${WAIT_DURATION_MS_POLICY.min}..${WAIT_DURATION_MS_POLICY.max}`,
    ),
  )

  const ac = new AbortController()
  const res = await waitTool.execute({ ms: 0 }, { signal: ac.signal })
  assert.equal(res.ok, true)
  assert.ok(res.waited_ms >= 0)
})

test('P2-25: loadSystemdCredential enforces lstat/O_NOFOLLOW regular-file, mode, path, and size bounds', () => {
  const workDir = mkdtempSync(join(tmpdir(), 'onboard-agent-p225-'))
  try {
    const credDir = join(workDir, 'creds')
    mkdirSync(credDir, { recursive: true })
    const secretFile = join(workDir, 'outside-secret')
    writeFileSync(secretFile, 'leaked-token\n', 'utf8')

    // 1. Reject symlinked credential file.
    symlinkSync(secretFile, join(credDir, 'symlink-token'))
    assert.throws(
      () => loadSystemdCredential({
        credentialsDirectory: credDir,
        credentialFileName: 'symlink-token',
        apiKeyEnv: 'TEST_KEY',
      }, {}),
      /symlink|non-regular/i,
    )

    // 2. Reject symlinked credentialsDirectory.
    const symlinkDir = join(workDir, 'creds-link')
    symlinkSync(credDir, symlinkDir)
    assert.throws(
      () => loadSystemdCredential({
        credentialsDirectory: symlinkDir,
        credentialFileName: 'llm-api-token',
        apiKeyEnv: 'TEST_KEY',
      }, {}),
      /real directory/i,
    )

    // 3. Reject traversal filename.
    assert.throws(
      () => loadSystemdCredential({
        credentialsDirectory: credDir,
        credentialFileName: '../outside-secret',
        apiKeyEnv: 'TEST_KEY',
      }, {}),
      /unsafe credentialFileName/i,
    )

    // 4. Reject world-writable (0o666) AND group-writable (0o620) credential files.
    const wwPath = join(credDir, 'ww-token')
    writeFileSync(wwPath, 'token\n', 'utf8')
    chmodSync(wwPath, 0o666)
    assert.throws(
      () => loadSystemdCredential({
        credentialsDirectory: credDir,
        credentialFileName: 'ww-token',
        apiKeyEnv: 'TEST_KEY',
      }, {}),
      /group- or world-writable/i,
    )
    const gwPath = join(credDir, 'gw-token')
    writeFileSync(gwPath, 'token\n', 'utf8')
    chmodSync(gwPath, 0o620)
    assert.throws(
      () => loadSystemdCredential({
        credentialsDirectory: credDir,
        credentialFileName: 'gw-token',
        apiKeyEnv: 'TEST_KEY',
      }, {}),
      /group- or world-writable/i,
    )

    // 5. Reject oversized (> 4096 bytes) credential file.
    const bigPath = join(credDir, 'big-token')
    writeFileSync(bigPath, 'a'.repeat(5000), 'utf8')
    chmodSync(bigPath, 0o600)
    assert.throws(
      () => loadSystemdCredential({
        credentialsDirectory: credDir,
        credentialFileName: 'big-token',
        apiKeyEnv: 'TEST_KEY',
      }, {}),
      /oversized/i,
    )

    // 6. Accept regular 0o600 file within size limit.
    const okPath = join(credDir, 'good-token')
    writeFileSync(okPath, 'sk-valid-token\n', 'utf8')
    chmodSync(okPath, 0o600)
    const targetEnv = {}
    assert.equal(
      loadSystemdCredential({
        credentialsDirectory: credDir,
        credentialFileName: 'good-token',
        apiKeyEnv: 'TEST_KEY',
      }, targetEnv),
      true,
    )
    assert.equal(targetEnv.TEST_KEY, 'sk-valid-token')
  } finally {
    rmSync(workDir, { recursive: true, force: true })
  }
})

test('P1-23: registerDynamicCapabilityTools maps structured 409/504 UdsHttpError compensation payloads into honest tool results', async () => {
  const registered = new Map()
  const mockCtx = {
    tools: {
      register(def) {
        registered.set(def.name, def)
        return () => registered.delete(def.name)
      },
    },
  }
  const callStepBindings = new Map()
  let nextErr = null
  const hooks = {
    callStepBindings,
    client: {
      async postAction() {
        throw nextErr
      },
    },
  }

  registerDynamicCapabilityTools(mockCtx, {
    capability_revision: 'rev-p123',
    tools: [
      {
        name: 'start_skill',
        kind: 'ordinary',
        estop: false,
        description: 'Start skill',
        parameters: { type: 'object', properties: { skill_id: { type: 'string' } } },
      },
    ],
  }, hooks)
  const tool = registered.get('start_skill')
  assert.ok(tool)

  // Case 1: 409 superseded_during_launch with structured compensating release details.
  nextErr = new UdsHttpError('UDS POST /agent/actions failed (409): superseded', {
    status: 409,
    method: 'POST',
    path: '/agent/actions',
    code: 'superseded_during_launch',
    details: {
      superseded_after_accept: true,
      compensated_release_sent: true,
      compensation_status: 'accepted',
    },
    body: {
      ok: false,
      status: 'rejected',
      code: 'superseded_during_launch',
      generation: 12,
      error: 'motion start was superseded before arming completed',
      details: {
        superseded_after_accept: true,
        compensated_release_sent: true,
        compensation_status: 'accepted',
      },
    },
  })
  callStepBindings.set('call-409', { turnId: 'turn-1', controlEpoch: 5, capabilityRevision: 'rev-p123' })
  const res409 = await tool.execute({ skill_id: 'walk' }, { callId: 'call-409', signal: new AbortController().signal })
  assert.equal(res409.ok, false)
  assert.equal(res409.http_status, 409)
  assert.equal(res409.status, 'rejected')
  assert.equal(res409.code, 'superseded_during_launch')
  assert.equal(res409.generation, 12)
  assert.equal(res409.details.superseded_after_accept, true)
  assert.equal(res409.details.compensated_release_sent, true)

  // Case 2: 504 indeterminate compensating release -> status: "unknown" preserved honestly!
  nextErr = new UdsHttpError('UDS POST /agent/actions failed (504): indeterminate', {
    status: 504,
    method: 'POST',
    path: '/agent/actions',
    code: 'superseded_compensation_indeterminate',
    body: {
      ok: false,
      status: 'unknown',
      code: 'superseded_compensation_indeterminate',
      generation: 13,
      error: 'compensating release outcome indeterminate',
      details: {
        superseded_after_accept: true,
        compensated_release_sent: false,
        compensation_status: 'indeterminate',
      },
    },
  })
  callStepBindings.set('call-504', { turnId: 'turn-1', controlEpoch: 5, capabilityRevision: 'rev-p123' })
  const res504 = await tool.execute({ skill_id: 'walk' }, { callId: 'call-504', signal: new AbortController().signal })
  assert.equal(res504.ok, false)
  assert.equal(res504.http_status, 504)
  assert.equal(res504.status, 'unknown')
  assert.equal(res504.code, 'superseded_compensation_indeterminate')
  assert.equal(res504.details.compensation_status, 'indeterminate')
})
