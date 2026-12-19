#!/usr/bin/env node
// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

/**
 * Minimal production entrypoint for `onboard-agent-host`.
 *
 * - Reads `/etc/onboard/agent-config.json` (or `ONBOARD_AGENT_CONFIG`).
 * - Loads systemd `$CREDENTIALS_DIRECTORY/llm-api-token` into process memory
 *   (never exposed via CLI args, web API, or logs).
 * - Boots Cordis 4.1.0 strictly with the allowlisted safe upstream
 *   `@deepseek-ai/dsh-*@0.2.2-rc.5` plugins (ZERO shell/fs-local/pty/terminal/
 *   sandbox-local/browser/computer-use/ptc plugins!) + `@mimicverse/dsh-plugin-onboard`.
 * - Supports switching between `@deepseek-ai/dsh-llm-deepseek-api-key` and
 *   `@deepseek-ai/dsh-llm-pi-ai` purely through config without changing plugin code.
 * - Handles `SIGTERM` and `SIGINT` cleanly with zero dangling handles.
 */

import {
  closeSync,
  constants as fsConstants,
  existsSync,
  fstatSync,
  lstatSync,
  mkdirSync,
  openSync,
  readFileSync,
  readSync,
} from 'node:fs'
import { isAbsolute, join, resolve } from 'node:path'
import { pathToFileURL } from 'node:url'

import { Context } from '@deepseek-ai/cordis'
import TimerService from '@deepseek-ai/cordis-plugin-timer'
import LlmRuntime from '@deepseek-ai/dsh-llm'
import * as llmRetry from '@deepseek-ai/dsh-llm-retry'
import SessionStore from '@deepseek-ai/dsh-session'
import SessionProjectionRegistry from '@deepseek-ai/dsh-session-projection'
import * as sessionCheckpointPolicy from '@deepseek-ai/dsh-session-checkpoint-policy'
import * as sessionPersistenceJsonl from '@deepseek-ai/dsh-session-persistence-jsonl'
import SystemPrompt from '@deepseek-ai/dsh-system-prompt'
import ToolsService from '@deepseek-ai/dsh-tools'
import * as nativeToolExecutor from '@deepseek-ai/dsh-tool-executor-native'
import AgentRegistry from '@deepseek-ai/dsh-agent'
import AgentLoop from '@deepseek-ai/dsh-agent-loop'
import TokenMeter from '@deepseek-ai/dsh-token-meter'
import LocalAttachmentStore from '@deepseek-ai/dsh-attachment-local'
import BasicCompactionEngine from '@deepseek-ai/dsh-compaction-basic'
import * as compactionImageOffload from '@deepseek-ai/dsh-compaction-image-offload'
import * as llmDeepSeekApiKey from '@deepseek-ai/dsh-llm-deepseek-api-key'
import * as llmPiAi from '@deepseek-ai/dsh-llm-pi-ai'

import * as onboardPlugin from './onboard-plugin.mjs'

const DEFAULT_CONFIG_PATH = '/etc/onboard/agent-config.json'
const DEFAULT_SOCKET_PATH = '/run/onboard-app/agent.sock'
const DEFAULT_STATE_DIR = '/var/lib/onboard/agent-state'
const DEFAULT_DEEPSEEK_PROVIDER = 'deepseek-official'
const DEFAULT_DEEPSEEK_MODEL = 'deepseek-flash'
const DEFAULT_API_KEY_ENV = 'DEEPSEEK_API_KEY'
const MAX_SYSTEMD_CREDENTIAL_BYTES = 4096

/** Strict memory-bounded attachment limits for embedded deployments. */
export const DEFAULT_ATTACHMENT_LIMITS = Object.freeze({
  maxImageBytes: 2_097_152,
  maxImagesPerMessage: 4,
  maxMessageImageBytes: 8_388_608,
  maxImagePixels: 2_073_600,
  maxImageDimension: 1_920,
  normalizedImageMaxPixels: 921_600,
  normalizedImageMaxDimension: 1_280,
  normalizedImageMaxBytes: 524_288,
  imageCompressionConcurrency: 1,
})

/** Strict DeepSeek API-key image/file offload budgets for embedded deployments. */
export const DEFAULT_DEEPSEEK_BUDGETS = Object.freeze({
  maxImagesPerRequest: 4,
  maxInlineRequestImageBytes: 2_097_152,
  maxRequestFilesBytes: 4_194_304,
  imageOffloadCountQuantum: 1,
  imageOffloadByteQuantum: 524_288,
  inlineImageOffloadByteQuantum: 524_288,
  fileUploadConcurrency: 1,
  fileUploadMaxRetries: 0,
})

/** Strict pi-ai image budgets for embedded deployments. */
export const DEFAULT_PI_AI_BUDGETS = Object.freeze({
  maxRequestImages: 4,
  maxRequestImageBytes: 2_097_152,
  imageOffloadCountQuantum: 1,
})

/**
 * Load optional JSON configuration file from disk.
 * @param {string} configPath
 * @returns {Record<string, any>}
 */
export function readConfigFile(configPath) {
  if (!configPath || !existsSync(configPath)) return {}
  const raw = readFileSync(configPath, 'utf8')
  const parsed = JSON.parse(raw)
  if (!parsed || typeof parsed !== 'object' || Array.isArray(parsed)) {
    throw new TypeError(`Invalid agent-config JSON object in ${configPath}`)
  }
  return parsed
}

/**
 * Resolve complete host configuration from config file, environment variables,
 * and programmatic overrides (highest precedence).
 *
 * @param {Record<string, any>} [overrides]
 * @param {NodeJS.ProcessEnv} [env]
 */
export function resolveHostConfig(overrides = {}, env = process.env) {
  const configPath = overrides.configPath ?? env.ONBOARD_AGENT_CONFIG ?? DEFAULT_CONFIG_PATH
  const fileCfg = overrides.skipConfigFile ? {} : readConfigFile(configPath)

  const stateDir = resolve(
    overrides.stateDir
      ?? env.ONBOARD_AGENT_STATE_DIR
      ?? fileCfg.stateDir
      ?? DEFAULT_STATE_DIR,
  )
  const sessionsDir = resolve(
    overrides.sessionsDir
      ?? fileCfg.sessionsDir
      ?? join(stateDir, 'sessions'),
  )
  const dshHome = resolve(
    overrides.dshHome
      ?? fileCfg.dshHome
      ?? join(stateDir, 'dsh'),
  )

  const socketPath =
    overrides.socketPath
    ?? env.ONBOARD_AGENT_SOCK
    ?? fileCfg.socketPath
    ?? DEFAULT_SOCKET_PATH

  // Provider backend selector: 'deepseek-api-key' (default) | 'pi-ai'
  const rawBackend =
    overrides.providerBackend
    ?? env.ONBOARD_LLM_BACKEND
    ?? fileCfg.providerBackend
    ?? (fileCfg.piAi?.providers || overrides.piAi?.providers ? 'pi-ai' : 'deepseek-api-key')

  const providerBackend = rawBackend === 'pi-ai' ? 'pi-ai' : 'deepseek-api-key'
  const isDeepSeekBackend = providerBackend === 'deepseek-api-key'

  const piAiProviders = overrides.piAi?.providers ?? fileCfg.piAi?.providers ?? undefined
  const defaultPiAiProvider = piAiProviders ? Object.keys(piAiProviders)[0] : undefined

  const provider =
    overrides.provider
    ?? env.ONBOARD_LLM_PROVIDER
    ?? fileCfg.provider
    ?? (isDeepSeekBackend ? DEFAULT_DEEPSEEK_PROVIDER : defaultPiAiProvider)

  const piAiProfile = !isDeepSeekBackend && provider && piAiProviders
    ? piAiProviders[provider]
    : undefined

  const model =
    overrides.model
    ?? env.ONBOARD_LLM_MODEL
    ?? fileCfg.model
    ?? (isDeepSeekBackend ? DEFAULT_DEEPSEEK_MODEL : piAiProfile?.defaultModel)

  const apiKeyEnv =
    overrides.apiKeyEnv
    ?? env.ONBOARD_LLM_API_KEY_ENV
    ?? fileCfg.apiKeyEnv
    ?? (isDeepSeekBackend
      ? (fileCfg.deepseek?.apiKeyEnv ?? DEFAULT_API_KEY_ENV)
      : piAiProfile?.apiKeyEnv)

  const deepseekBaseURL =
    overrides.baseURL
    ?? overrides.deepseek?.baseURL
    ?? env.ONBOARD_LLM_BASE_URL
    ?? fileCfg.baseURL
    ?? fileCfg.deepseek?.baseURL
    ?? undefined

  const deepseekModels =
    overrides.deepseek?.models
    ?? fileCfg.deepseek?.models
    ?? undefined

  const reasoningEffort =
    overrides.reasoningEffort
    ?? env.ONBOARD_LLM_REASONING_EFFORT
    ?? fileCfg.reasoningEffort
    ?? undefined

  const maxTokens =
    overrides.maxTokens
    ?? fileCfg.maxTokens
    ?? undefined

  return {
    configPath,
    socketPath,
    stateDir,
    sessionsDir,
    dshHome,
    providerBackend,
    provider,
    model,
    apiKeyEnv,
    reasoningEffort,
    maxTokens,
    sessionId: overrides.sessionId ?? fileCfg.sessionId,
    autoConnect: overrides.autoConnect ?? true,
    autoVisionOnTurn: overrides.autoVisionOnTurn ?? fileCfg.autoVisionOnTurn ?? true,
    startupTimeoutMs: overrides.startupTimeoutMs ?? fileCfg.startupTimeoutMs,
    deepseek: {
      ...DEFAULT_DEEPSEEK_BUDGETS,
      ...(fileCfg.deepseek ?? {}),
      ...(overrides.deepseek ?? {}),
      ...(apiKeyEnv !== undefined ? { apiKeyEnv } : {}),
      ...(deepseekBaseURL !== undefined ? { baseURL: deepseekBaseURL } : {}),
      ...(deepseekModels !== undefined ? { models: deepseekModels } : {}),
    },
    piAi: {
      providers: piAiProviders,
    },
    attachments: {
      ...DEFAULT_ATTACHMENT_LIMITS,
      ...(fileCfg.attachments ?? {}),
      ...(overrides.attachments ?? {}),
      dshHome,
    },
    credentialsDirectory:
      overrides.credentialsDirectory
      ?? env.CREDENTIALS_DIRECTORY
      ?? undefined,
    credentialFileName:
      overrides.credentialFileName
      ?? fileCfg.credentialFileName
      ?? 'llm-api-token',
    logger: overrides.logger ?? console,
    client: overrides.client,
  }
}

/**
 * Load systemd `$CREDENTIALS_DIRECTORY/llm-api-token` into process memory
 * under `targetEnvVar` when present. Enforces strict `lstat` + `O_NOFOLLOW`
 * regular-file checks and a bounded read size (P2-25). Never logs the secret.
 *
 * @param {{ credentialsDirectory?: string, credentialFileName?: string, apiKeyEnv: string }} cfg
 * @param {NodeJS.ProcessEnv} [env]
 * @returns {boolean} true if a credential file was loaded
 */
export function loadSystemdCredential(cfg, env = process.env) {
  if (!cfg.credentialsDirectory) return false
  const dir = String(cfg.credentialsDirectory)
  if (!isAbsolute(dir) || dir.includes('\0')) {
    throw new Error('Refusing non-absolute or invalid credentialsDirectory')
  }
  const fileName = String(cfg.credentialFileName ?? 'llm-api-token')
  if (
    !fileName
    || fileName === '.'
    || fileName === '..'
    || fileName.includes('/')
    || fileName.includes('\\')
    || fileName.includes('\0')
  ) {
    throw new Error(`Refusing unsafe credentialFileName "${fileName}"`)
  }

  let dirStat
  try {
    dirStat = lstatSync(dir)
  } catch (err) {
    if (err && err.code === 'ENOENT') return false
    throw err
  }
  if (dirStat.isSymbolicLink() || !dirStat.isDirectory()) {
    throw new Error('Refusing credentialsDirectory that is not a real directory')
  }

  const credPath = join(dir, fileName)
  let preStat
  try {
    preStat = lstatSync(credPath)
  } catch (err) {
    if (err && err.code === 'ENOENT') return false
    throw err
  }
  if (preStat.isSymbolicLink() || !preStat.isFile()) {
    throw new Error('Refusing systemd credential that is a symlink or non-regular file')
  }
  const currentUid = typeof process.getuid === 'function' ? process.getuid() : null
  const assertTrustedCredentialStat = (st) => {
    if ((st.mode & 0o022) !== 0) {
      throw new Error('Refusing group- or world-writable systemd credential file')
    }
    if (currentUid !== null && st.uid !== 0 && st.uid !== currentUid) {
      throw new Error('Refusing systemd credential file not owned by root or current user')
    }
    if (st.size > MAX_SYSTEMD_CREDENTIAL_BYTES) {
      throw new Error(`Refusing oversized systemd credential file (> ${MAX_SYSTEMD_CREDENTIAL_BYTES} bytes)`)
    }
  }
  assertTrustedCredentialStat(preStat)

  const openFlags = fsConstants.O_RDONLY | (fsConstants.O_NOFOLLOW ?? 0)
  const fd = openSync(credPath, openFlags)
  let token = ''
  try {
    const fdStat = fstatSync(fd)
    if (!fdStat.isFile() || fdStat.dev !== preStat.dev || fdStat.ino !== preStat.ino) {
      throw new Error('Refusing systemd credential modified during open')
    }
    assertTrustedCredentialStat(fdStat)
    const buf = Buffer.allocUnsafe(MAX_SYSTEMD_CREDENTIAL_BYTES + 1)
    let total = 0
    while (total < buf.length) {
      const n = readSync(fd, buf, total, buf.length - total, null)
      if (n <= 0) break
      total += n
      if (total > MAX_SYSTEMD_CREDENTIAL_BYTES) {
        throw new Error(`Refusing oversized systemd credential file (> ${MAX_SYSTEMD_CREDENTIAL_BYTES} bytes)`)
      }
    }
    token = buf.subarray(0, total).toString('utf8').trim()
  } finally {
    closeSync(fd)
  }
  if (token.length === 0) return false
  if (!cfg.apiKeyEnv) {
    throw new Error('Cannot inject systemd credential without an explicit apiKeyEnv for the configured provider')
  }
  env[cfg.apiKeyEnv] = token
  return true
}

/**
 * Boot the complete Cordis 4.1.0 + DeepSeek Harness 0.2.2-rc.5 embodied host
 * using ONLY the allowlisted safe upstream plugins + `@mimicverse/dsh-plugin-onboard`.
 *
 * @param {Record<string, any>} [overrides]
 */
export async function startAgentHost(overrides = {}) {
  const cfg = resolveHostConfig(overrides)
  if (!cfg.provider) {
    throw new Error('agent-host configuration requires a provider route')
  }
  if (!cfg.model) {
    throw new Error(`agent-host configuration requires an explicit model for provider "${cfg.provider}"`)
  }
  if (cfg.providerBackend === 'pi-ai') {
    const profile = cfg.piAi?.providers?.[cfg.provider]
    if (!profile || typeof profile !== 'object') {
      throw new Error(`providerBackend "pi-ai" requires piAi.providers["${cfg.provider}"] configuration`)
    }
    if (!cfg.apiKeyEnv && !profile.apiKey && !profile.apiKeyEnv) {
      throw new Error(
        `providerBackend "pi-ai" provider "${cfg.provider}" requires explicit credential configuration (apiKeyEnv or apiKey)`,
      )
    }
  }

  // Ensure writable state directories exist.
  mkdirSync(cfg.sessionsDir, { recursive: true })
  mkdirSync(cfg.dshHome, { recursive: true })

  // Inject systemd credential into process memory BEFORE mounting LLM plugins.
  loadSystemdCredential(cfg, process.env)

  const ctx = new Context()

  try {
    // Strictly allowlisted upstream plugins ONLY (zero shell/fs-local/pty/terminal/sandbox-local/browser/computer-use/ptc!):
    await ctx.plugin(TimerService)
    await ctx.plugin(LlmRuntime)
    await ctx.plugin(SessionStore)
    await ctx.plugin(SessionProjectionRegistry)
    await ctx.plugin(sessionPersistenceJsonl, {
      root: cfg.sessionsDir,
      compression: 'none',
    })
    await ctx.plugin(SystemPrompt, {
      includeHarnessIdentity: false,
      includeRuntimeContext: false,
    })
    await ctx.plugin(ToolsService)
    await ctx.plugin(nativeToolExecutor)
    await ctx.plugin(sessionCheckpointPolicy)
    await ctx.plugin(AgentRegistry)
    await ctx.plugin(AgentLoop, { agents: [] })
    await ctx.plugin(llmRetry)
    await ctx.plugin(TokenMeter)
    await ctx.plugin(LocalAttachmentStore, cfg.attachments)
    await ctx.plugin(BasicCompactionEngine)
    await ctx.plugin(compactionImageOffload)

    // Switchable model provider route without changing plugin code:
    if (cfg.providerBackend === 'pi-ai') {
      const rawProviders = cfg.piAi?.providers
      if (!rawProviders || typeof rawProviders !== 'object' || Object.keys(rawProviders).length === 0) {
        throw new Error('providerBackend "pi-ai" requires piAi.providers configuration')
      }
      /** @type {Record<string, any>} */
      const normalizedProviders = {}
      for (const [routeKey, profile] of Object.entries(rawProviders)) {
        normalizedProviders[routeKey] = {
          ...DEFAULT_PI_AI_BUDGETS,
          ...profile,
        }
      }
      await ctx.plugin(llmPiAi, { providers: normalizedProviders })
    } else {
      await ctx.plugin(llmDeepSeekApiKey, cfg.deepseek)
    }

    // Mount our single thin embodied plugin.
    await ctx.plugin(onboardPlugin, {
      socketPath: cfg.socketPath,
      client: cfg.client,
      provider: cfg.provider,
      model: cfg.model,
      reasoningEffort: cfg.reasoningEffort,
      maxTokens: cfg.maxTokens,
      sessionId: cfg.sessionId,
      autoConnect: cfg.autoConnect,
      autoVisionOnTurn: cfg.autoVisionOnTurn,
      startupTimeoutMs: cfg.startupTimeoutMs,
      logger: cfg.logger,
    })
  } catch (err) {
    await ctx.fiber.dispose().catch(() => {})
    throw err
  }

  let stopped = false
  return {
    ctx,
    config: cfg,
    onboard: ctx.get('onboard'),
    async stop() {
      if (stopped) return
      stopped = true
      await ctx.fiber.dispose()
    },
  }
}

/** Run as standalone daemon when invoked directly. */
async function main() {
  let shuttingDown = false
  /** @type {Awaited<ReturnType<typeof startAgentHost>> | null} */
  let host = null
  const shutdownDone = Promise.withResolvers()

  const shutdown = async (signalName) => {
    if (shuttingDown) return
    shuttingDown = true
    process.off('SIGTERM', onSigTerm)
    process.off('SIGINT', onSigInt)
    try {
      if (host) {
        await host.stop()
      }
    } catch (err) {
      console.error(`[onboard-agent-host] error during ${signalName} shutdown:`, err)
      process.exitCode = 1
    } finally {
      shutdownDone.resolve()
    }
  }

  const onSigTerm = () => { void shutdown('SIGTERM') }
  const onSigInt = () => { void shutdown('SIGINT') }

  // Register signal handlers BEFORE startup I/O so SIGTERM mid-boot shuts down cleanly.
  process.on('SIGTERM', onSigTerm)
  process.on('SIGINT', onSigInt)

  host = await startAgentHost()
  if (shuttingDown) {
    await host.stop()
    await shutdownDone.promise
    return
  }

  await host.onboard.ready
}

const isDirectRun = process.argv[1] && import.meta.url === pathToFileURL(resolve(process.argv[1])).href
if (isDirectRun) {
  main().catch((err) => {
    console.error('[onboard-agent-host] fatal startup error:', err)
    process.exit(1)
  })
}
