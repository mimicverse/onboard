// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

/**
 * Outbound-only HTTP/1.1 + SSE client over Unix Domain Socket (`agent.sock`).
 *
 * Strictly uses Node's built-in `node:http` (`socketPath`) with zero inbound
 * listening ports and zero custom binary framing.
 */

import http from 'node:http'

const DEFAULT_TIMEOUT_MS = 15_000
const DEFAULT_INITIAL_BACKOFF_MS = 100
const DEFAULT_MAX_BACKOFF_MS = 3_000

/** Authoritative UDS HTTP/1.1 + SSE endpoints exposed by `robot-app`. */
export const AGENT_ENDPOINTS = Object.freeze({
  CAPABILITIES: '/agent/capabilities',
  STATE: '/agent/state',
  CAMERA_JPEG: '/agent/camera.jpg',
  ACTIONS: '/agent/actions',
  ESTOP: '/agent/estop',
  EVENTS: '/agent/events',
  REPLY: '/agent/reply',
})

/** Symbol attached non-enumerably to JSON responses carrying uniform `/agent/*` session headers. */
export const SESSION_HEADERS = Symbol('onboard.sessionHeaders')

/** Authoritative SSE event names emitted on `GET /agent/events`. */
export const AGENT_SSE_EVENTS = Object.freeze({
  CONNECTED: 'connected',
  USER_TURN: 'user_turn',
  CONTROL_EPOCH_CHANGED: 'control_epoch_changed',
  CAPABILITIES_CHANGED: 'capabilities_changed',
  VISION_CHANGED: 'vision_changed',
  EXECUTION_UPDATED: 'execution_updated',
  ESTOP_CONFIRMED: 'estop_confirmed',
})

/** Structured error raised for non-2xx HTTP responses from `robot-app`. */
export class UdsHttpError extends Error {
  /**
   * @param {string} message
   * @param {{
   *   status: number,
   *   method: string,
   *   path: string,
   *   body?: unknown,
   *   rawBody?: string,
   *   code?: string,
   *   details?: unknown,
   *   headers?: Record<string, string | string[] | undefined>,
   * }} details
   */
  constructor(message, details) {
    super(message)
    this.name = 'UdsHttpError'
    this.status = details.status
    this.method = details.method
    this.path = details.path
    this.body = details.body
    this.rawBody = details.rawBody
    this.code = details.code
    this.details = details.details
    this.headers = details.headers
  }
}

/**
 * Parse an optional integer header value cleanly.
 * @param {string | string[] | undefined} raw
 * @returns {number | null}
 */
function parseOptionalInt(raw) {
  const value = Array.isArray(raw) ? raw[0] : raw
  if (typeof value !== 'string' || value.trim() === '') return null
  const num = Number(value)
  return Number.isSafeInteger(num) ? num : null
}

/**
 * Parse an optional finite float header value cleanly.
 * @param {string | string[] | undefined} raw
 * @returns {number | null}
 */
function parseOptionalNumber(raw) {
  const value = Array.isArray(raw) ? raw[0] : raw
  if (typeof value !== 'string' || value.trim() === '') return null
  const num = Number(value)
  return Number.isFinite(num) ? num : null
}

/**
 * Parse an optional string header cleanly.
 * @param {string | string[] | undefined} raw
 * @returns {string | null}
 */
function parseOptionalString(raw) {
  const value = Array.isArray(raw) ? raw[0] : raw
  return typeof value === 'string' && value.length > 0 ? value : null
}

/**
 * Extract uniform `/agent/*` session headers from any HTTP response.
 * @param {http.IncomingHttpHeaders} headers
 */
export function parseSessionHeaders(headers) {
  return Object.freeze({
    appInstanceId: parseOptionalString(headers['x-app-instance']),
    bootId: parseOptionalString(headers['x-boot-id']),
    controlEpoch: parseOptionalInt(headers['x-control-epoch']),
    visionGen: parseOptionalInt(headers['x-vision-gen']),
  })
}

/**
 * Abortable sleep that clears its timer immediately on abort so no handles leak.
 * @param {number} ms
 * @param {AbortSignal} [signal]
 * @returns {Promise<void>}
 */
export function abortableSleep(ms, signal) {
  if (signal?.aborted) {
    return Promise.reject(signal.reason instanceof Error ? signal.reason : new Error('Aborted'))
  }
  return new Promise((resolve, reject) => {
    const onAbort = () => {
      clearTimeout(timer)
      reject(signal.reason instanceof Error ? signal.reason : new Error('Aborted'))
    }
    const timer = setTimeout(() => {
      signal?.removeEventListener('abort', onAbort)
      resolve()
    }, ms)
    signal?.addEventListener('abort', onAbort, { once: true })
  })
}

/**
 * Incremental WHATWG Server-Sent Events line parser.
 * Handles `\r\n`, `\n`, and `\r` across arbitrary UTF-8 chunk boundaries.
 */
export class SseLineParser {
  /**
   * @param {(frame: { event: string, id: string | null, data: string, retry: number | null }) => void} onFrame
   */
  constructor(onFrame) {
    this._onFrame = onFrame
    this._decoder = new TextDecoder('utf-8')
    this._buffer = ''
    this._skipLeadingLf = false
    this._event = 'message'
    this._data = []
    this._id = null
    this._retry = null
  }

  /**
   * Feed raw bytes from the HTTP response stream.
   * @param {Uint8Array} chunk
   */
  feed(chunk) {
    const text = this._decoder.decode(chunk, { stream: true })
    this._processText(text)
  }

  /** Flush decoder tail at stream end. */
  end() {
    const tail = this._decoder.decode()
    if (tail.length > 0) this._processText(tail)
    if (this._buffer.length > 0) {
      this._processLine(this._buffer)
      this._buffer = ''
    }
    // Per WHATWG SSE spec, an unterminated trailing event without blank line is discarded.
    this._resetEvent()
  }

  /** @param {string} text */
  _processText(text) {
    let input = text
    if (this._skipLeadingLf) {
      this._skipLeadingLf = false
      if (input.startsWith('\n')) input = input.slice(1)
    }
    let start = 0
    for (let i = 0; i < input.length; i += 1) {
      const ch = input.charCodeAt(i)
      if (ch === 10 || ch === 13) {
        const line = this._buffer + input.slice(start, i)
        this._buffer = ''
        if (ch === 13) {
          if (i + 1 < input.length && input.charCodeAt(i + 1) === 10) {
            i += 1
          } else if (i + 1 === input.length) {
            this._skipLeadingLf = true
          }
        }
        this._processLine(line)
        start = i + 1
      }
    }
    if (start < input.length) {
      this._buffer += input.slice(start)
    }
  }

  /** @param {string} line */
  _processLine(line) {
    if (line === '') {
      this._dispatch()
      return
    }
    if (line.startsWith(':')) return
    const colon = line.indexOf(':')
    let field
    let value
    if (colon === -1) {
      field = line
      value = ''
    } else {
      field = line.slice(0, colon)
      value = line.slice(colon + 1)
      if (value.startsWith(' ')) value = value.slice(1)
    }
    switch (field) {
      case 'event':
        this._event = value || 'message'
        break
      case 'data':
        this._data.push(value)
        break
      case 'id':
        if (!value.includes('\0')) this._id = value
        break
      case 'retry':
        if (/^\d+$/.test(value)) this._retry = Number(value)
        break
      default:
        break
    }
  }

  _dispatch() {
    if (this._data.length === 0) {
      this._resetEvent()
      return
    }
    const frame = {
      event: this._event,
      id: this._id,
      data: this._data.join('\n'),
      retry: this._retry,
    }
    this._resetEvent()
    this._onFrame(frame)
  }

  _resetEvent() {
    this._event = 'message'
    this._data = []
    this._retry = null
  }
}

/**
 * Outbound-only UDS client for `robot-app`'s 7 `/agent/*` endpoints.
 */
export class OnboardUdsClient {
  /**
   * @param {{
   *   socketPath: string,
   *   defaultTimeoutMs?: number,
   *   initialBackoffMs?: number,
   *   maxBackoffMs?: number,
   *   logger?: { warn?: (...args: unknown[]) => void, debug?: (...args: unknown[]) => void },
   * }} options
   */
  constructor(options) {
    if (!options || typeof options.socketPath !== 'string' || options.socketPath.length === 0) {
      throw new TypeError('OnboardUdsClient requires a non-empty socketPath')
    }
    this.socketPath = options.socketPath
    this.defaultTimeoutMs = options.defaultTimeoutMs ?? DEFAULT_TIMEOUT_MS
    this.initialBackoffMs = options.initialBackoffMs ?? DEFAULT_INITIAL_BACKOFF_MS
    this.maxBackoffMs = options.maxBackoffMs ?? DEFAULT_MAX_BACKOFF_MS
    this.logger = options.logger ?? console
    /** @type {Set<http.ClientRequest>} */
    this._activeRequests = new Set()
    this._agent = new http.Agent({ keepAlive: true, maxSockets: 4 })
    this._closed = false
  }

  /**
   * Build and throw a structured `UdsHttpError` for non-2xx responses (shared by JSON and JPEG paths).
   * @param {{ status: number, buffer: Buffer }} res
   * @param {string} method
   * @param {string} path
   * @returns {never}
   */
  _throwHttpError(res, method, path) {
    const rawText = res.buffer.toString('utf8')
    let parsed
    if (rawText.length > 0) {
      try {
        parsed = JSON.parse(rawText)
      } catch (_err) {
        parsed = undefined
      }
    }
    const detail = typeof parsed?.error === 'string'
      ? parsed.error
      : typeof parsed?.message === 'string'
        ? parsed.message
        : rawText.slice(0, 200) || `HTTP ${res.status}`
    throw new UdsHttpError(`UDS ${method} ${path} failed (${res.status}): ${detail}`, {
      status: res.status,
      method,
      path,
      body: parsed,
      rawBody: rawText,
      code: typeof parsed?.code === 'string' ? parsed.code : undefined,
      details: parsed?.details,
      headers: res.headers,
    })
  }

  /**
   * Low-level HTTP/1.1 request over UDS.
   * @param {{
   *   method: 'GET' | 'POST',
   *   path: string,
   *   body?: unknown,
   *   accept?: string,
   *   signal?: AbortSignal,
   *   timeoutMs?: number,
   *   binary?: boolean,
   *   pooled?: boolean,
   * }} reqOptions
   * @returns {Promise<{ status: number, headers: http.IncomingHttpHeaders, buffer: Buffer }>}
   */
  requestRaw(reqOptions) {
    if (this._closed) {
      return Promise.reject(new Error('OnboardUdsClient is closed'))
    }
    const {
      method,
      path,
      body,
      accept = 'application/json',
      signal,
      timeoutMs = this.defaultTimeoutMs,
      pooled = true,
    } = reqOptions

    if (signal?.aborted) {
      return Promise.reject(signal.reason instanceof Error ? signal.reason : new Error('Request aborted'))
    }

    const payload = body === undefined ? null : Buffer.from(JSON.stringify(body), 'utf8')
    /** @type {Record<string, string | number>} */
    const headers = {
      host: 'localhost',
      accept,
    }
    if (payload !== null) {
      headers['content-type'] = 'application/json'
      headers['content-length'] = payload.byteLength
    }

    return new Promise((resolve, reject) => {
      let settled = false
      const finish = (err, value) => {
        if (settled) return
        settled = true
        clearTimeout(timeoutTimer)
        signal?.removeEventListener('abort', onAbort)
        this._activeRequests.delete(req)
        if (err) reject(err)
        else resolve(value)
      }

      const req = http.request({
        socketPath: this.socketPath,
        method,
        path,
        headers,
        agent: pooled ? this._agent : false,
      }, (res) => {
        /** @type {Buffer[]} */
        const chunks = []
        res.on('data', (chunk) => {
          chunks.push(Buffer.isBuffer(chunk) ? chunk : Buffer.from(chunk))
        })
        res.on('error', (err) => finish(err))
        res.on('end', () => {
          finish(null, {
            status: res.statusCode ?? 0,
            headers: res.headers,
            buffer: Buffer.concat(chunks),
          })
        })
      })

      this._activeRequests.add(req)

      const onAbort = () => {
        const err = signal.reason instanceof Error ? signal.reason : new Error('Request aborted')
        req.destroy(err)
        finish(err)
      }
      signal?.addEventListener('abort', onAbort, { once: true })

      const timeoutTimer = setTimeout(() => {
        const err = new Error(`UDS ${method} ${path} timed out after ${timeoutMs}ms`)
        req.destroy(err)
        finish(err)
      }, timeoutMs)

      req.on('error', (err) => finish(err))

      if (payload !== null) {
        req.write(payload)
      }
      req.end()
    })
  }

  /**
   * Perform a JSON HTTP request over UDS.
   * @param {'GET' | 'POST'} method
   * @param {string} path
   * @param {unknown} [body]
   * @param {{ signal?: AbortSignal, timeoutMs?: number, pooled?: boolean }} [opts]
   * @returns {Promise<any>}
   */
  async requestJson(method, path, body, opts = {}) {
    const res = await this.requestRaw({
      method,
      path,
      body,
      accept: 'application/json',
      signal: opts.signal,
      timeoutMs: opts.timeoutMs,
      pooled: opts.pooled,
    })
    if (res.status < 200 || res.status >= 300) {
      this._throwHttpError(res, method, path)
    }
    const text = res.buffer.toString('utf8')
    let parsed
    if (text.length > 0) {
      try {
        parsed = JSON.parse(text)
      } catch (_err) {
        parsed = undefined
      }
    }
    const result = parsed ?? {}
    if (result && typeof result === 'object') {
      Object.defineProperty(result, SESSION_HEADERS, {
        value: parseSessionHeaders(res.headers),
        enumerable: false,
      })
    }
    return result
  }

  /** 1. GET /agent/capabilities */
  getCapabilities(opts) {
    return this.requestJson('GET', AGENT_ENDPOINTS.CAPABILITIES, undefined, opts)
  }

  /** 2. GET /agent/state */
  getState(opts) {
    return this.requestJson('GET', AGENT_ENDPOINTS.STATE, undefined, opts)
  }

  /**
   * 3. GET /agent/camera.jpg — returns raw binary JPEG + provenance headers.
   * Zero Base64 encoding on the wire.
   * @param {{ signal?: AbortSignal, timeoutMs?: number }} [opts]
   */
  async getCameraJpeg(opts = {}) {
    const res = await this.requestRaw({
      method: 'GET',
      path: AGENT_ENDPOINTS.CAMERA_JPEG,
      accept: 'image/jpeg',
      signal: opts.signal,
      timeoutMs: opts.timeoutMs,
      binary: true,
    })
    if (res.status < 200 || res.status >= 300) {
      this._throwHttpError(res, 'GET', AGENT_ENDPOINTS.CAMERA_JPEG)
    }
    const contentType = parseOptionalString(res.headers['content-type']) ?? 'image/jpeg'
    if (!contentType.toLowerCase().startsWith('image/jpeg')) {
      throw new UdsHttpError(`Unexpected content-type for ${AGENT_ENDPOINTS.CAMERA_JPEG}: ${contentType}`, {
        status: res.status,
        method: 'GET',
        path: AGENT_ENDPOINTS.CAMERA_JPEG,
      })
    }
    const sessionHeaders = parseSessionHeaders(res.headers)
    return {
      bytes: res.buffer,
      contentType: 'image/jpeg',
      appInstanceId: sessionHeaders.appInstanceId,
      bootId: sessionHeaders.bootId,
      controlEpoch: sessionHeaders.controlEpoch,
      visionGen: sessionHeaders.visionGen,
      cameraGen: parseOptionalInt(res.headers['x-camera-gen']),
      frameSeq: parseOptionalInt(res.headers['x-frame-seq']),
      frameTsNs: parseOptionalString(res.headers['x-frame-ts-ns']),
      bodySampleNs: parseOptionalString(res.headers['x-body-sample-ns']),
      skewMs: parseOptionalNumber(res.headers['x-skew-ms']),
    }
  }

  /**
   * 4. POST /agent/actions
   * @param {{
   *   request_id: string,
   *   turn_id: string,
   *   expected_control_epoch: number,
   *   expected_capability_revision: string,
   *   tool: string,
   *   args: Record<string, unknown>,
   * }} payload
   * @param {{ signal?: AbortSignal, timeoutMs?: number }} [opts]
   */
  postAction(payload, opts) {
    return this.requestJson('POST', AGENT_ENDPOINTS.ACTIONS, payload, opts)
  }

  /**
   * 5. POST /agent/estop — immediate hardware E-Stop (bypasses keep-alive pool so it never
   * queues behind slow non-safety requests).
   * @param {string} reason
   * @param {{ signal?: AbortSignal, timeoutMs?: number }} [opts]
   */
  postEstop(reason, opts) {
    return this.requestJson('POST', AGENT_ENDPOINTS.ESTOP, { reason }, { ...opts, pooled: false })
  }

  /**
   * 7. POST /agent/reply — stream assistant deltas/status/final replies back.
   * @param {{
   *   turn_id: string,
   *   control_epoch: number,
   *   kind: 'delta' | 'final' | 'status',
   *   text: string,
   *   speech_text?: string,
   *   done: boolean,
   * }} payload
   * @param {{ signal?: AbortSignal, timeoutMs?: number }} [opts]
   */
  postReply(payload, opts) {
    return this.requestJson('POST', AGENT_ENDPOINTS.REPLY, payload, opts)
  }

  /**
   * 6. GET /agent/events — persistent SSE stream with exponential reconnect backoff.
   * Returns a handle `{ stop(): Promise<void>, done: Promise<void> }`.
   *
   * @param {{
   *   onEvent: (event: { event: string, id: string | null, data: any, raw: string }) => void,
   *   onConnect?: () => void,
   *   onDisconnect?: (err?: Error) => void,
   * }} handlers
   * @param {{ signal?: AbortSignal, initialBackoffMs?: number, maxBackoffMs?: number }} [opts]
   */
  subscribeEvents(handlers, opts = {}) {
    const controller = new AbortController()
    const externalSignal = opts.signal
    const onExternalAbort = () => controller.abort(externalSignal?.reason ?? new Error('SSE stopped'))
    if (externalSignal) {
      if (externalSignal.aborted) {
        controller.abort(externalSignal.reason ?? new Error('SSE stopped'))
      } else {
        externalSignal.addEventListener('abort', onExternalAbort, { once: true })
      }
    }

    const initialBackoffMs = opts.initialBackoffMs ?? this.initialBackoffMs
    const maxBackoffMs = opts.maxBackoffMs ?? this.maxBackoffMs
    let backoffMs = initialBackoffMs

    const runOnce = () => new Promise((resolve, reject) => {
      const signal = controller.signal
      if (signal.aborted || this._closed) {
        resolve()
        return
      }
      let settled = false
      const done = (err) => {
        if (settled) return
        settled = true
        signal.removeEventListener('abort', onAbort)
        this._activeRequests.delete(req)
        if (err) reject(err)
        else resolve()
      }

      /** @type {Record<string, string>} */
      const headers = {
        host: 'localhost',
        accept: 'text/event-stream',
        'cache-control': 'no-cache',
        connection: 'keep-alive',
      }

      const req = http.request({
        socketPath: this.socketPath,
        method: 'GET',
        path: AGENT_ENDPOINTS.EVENTS,
        headers,
        agent: false,
      }, (res) => {
        const status = res.statusCode ?? 0
        if (status < 200 || status >= 300) {
          res.resume()
          done(new UdsHttpError(`UDS SSE ${AGENT_ENDPOINTS.EVENTS} rejected with HTTP ${status}`, {
            status,
            method: 'GET',
            path: AGENT_ENDPOINTS.EVENTS,
          }))
          return
        }
        backoffMs = initialBackoffMs
        handlers.onConnect?.()

        const parser = new SseLineParser((frame) => {
          if (frame.retry !== null && frame.retry > 0) {
            backoffMs = Math.min(frame.retry, maxBackoffMs)
          }
          let parsedData = frame.data
          if (frame.data.length > 0) {
            try {
              parsedData = JSON.parse(frame.data)
            } catch (_err) {
              parsedData = frame.data
            }
          }
          try {
            handlers.onEvent({
              event: frame.event,
              id: frame.id,
              data: parsedData,
              raw: frame.data,
            })
          } catch (cbErr) {
            this.logger?.warn?.('[onboard-uds] SSE event handler threw:', cbErr)
          }
        })

        res.on('data', (chunk) => {
          if (signal.aborted) return
          parser.feed(chunk)
        })
        res.on('error', (err) => done(err))
        res.on('end', () => {
          parser.end()
          done(null)
        })
      })

      this._activeRequests.add(req)

      const onAbort = () => {
        req.destroy()
        done(null)
      }
      signal.addEventListener('abort', onAbort, { once: true })

      req.on('error', (err) => {
        if (signal.aborted) done(null)
        else done(err)
      })
      req.end()
    })

    const donePromise = (async () => {
      try {
        while (!controller.signal.aborted && !this._closed) {
          let disconnectErr
          try {
            await runOnce()
          } catch (err) {
            disconnectErr = err instanceof Error ? err : new Error(String(err))
          }
          if (controller.signal.aborted || this._closed) break
          handlers.onDisconnect?.(disconnectErr)
          const delay = backoffMs
          backoffMs = Math.min(Math.round(backoffMs * 2), maxBackoffMs)
          try {
            await abortableSleep(delay, controller.signal)
          } catch (_aborted) {
            break
          }
        }
      } finally {
        externalSignal?.removeEventListener('abort', onExternalAbort)
      }
    })()

    return {
      done: donePromise,
      async stop() {
        controller.abort(new Error('SSE subscription stopped'))
        await donePromise
      },
    }
  }

  /** Destroy stale keep-alive sockets and recreate a clean pool (called on SSE disconnect / instance reset). */
  resetPool() {
    if (this._closed) return
    const prev = this._agent
    this._agent = new http.Agent({ keepAlive: true, maxSockets: 4 })
    prev.destroy()
  }

  /** Abort all in-flight UDS requests and destroy keep-alive sockets so shutdown leaves zero open handles. */
  close() {
    this._closed = true
    for (const req of this._activeRequests) {
      req.destroy()
    }
    this._activeRequests.clear()
    this._agent.destroy()
  }
}
