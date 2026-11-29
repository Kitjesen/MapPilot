import { writeCloudHeightColor } from '../services/cloudHeightColor.ts'
/**
 * useBinaryCloud opens the live point-cloud stream and exposes typed arrays
 * for Scene3D. WebSocket is the primary path; HTTP polling is a fallback for
 * dev proxies or deployments where /ws/cloud is unavailable.
 */
import { useEffect, useRef, useState } from 'react'

import CloudDecoderWorker from '../workers/cloudDecoder.ts?worker'
import {
  parseHttpCloudMetadata,
  validateCloudFrameContract,
  type CloudEndpointKind,
  type CloudFrameMetadata,
  type CloudSequenceCursor,
  type CloudStreamKind,
} from '../workers/cloudDecoderCore.ts'

export interface BinaryCloud extends CloudFrameMetadata {
  positions: Float32Array
  colors: Float32Array
  count: number
  seq: number
  connected: boolean
  transport: 'none' | 'ws' | 'http'
  lastFrameAt: number | null
  error: string | null
  mappingSummary?: { state: string; loops: number; optimizations: number; droppedFrames: number; registrationRejections: number }
}

const EMPTY: BinaryCloud = {
  positions: new Float32Array(0),
  colors: new Float32Array(0),
  count: 0,
  seq: 0,
  protocolVersion: null,
  frameId: null,
  epoch: null,
  stampS: null,
  sequence: null,
  streamKind: null,
  connected: false,
  transport: 'none',
  lastFrameAt: null,
  error: null,
}

function mappingSummary(raw: unknown): BinaryCloud['mappingSummary'] {
  if (!raw || typeof raw !== 'object') return undefined
  const mapping = raw as Record<string, unknown>
  return {
    registrationRejections: typeof mapping.rejected_keyframes === 'number' ? mapping.rejected_keyframes : 0,
    state: typeof mapping.state === 'string' ? mapping.state : '',
    loops: typeof mapping.loops === 'number' ? mapping.loops : 0,
    optimizations: typeof mapping.optimizations === 'number' ? mapping.optimizations : 0,
    droppedFrames: typeof mapping.dropped_frames === 'number' ? mapping.dropped_frames : 0,
  }
}


function httpCloud(
  positions: Float32Array,
  colors: Float32Array,
  count: number,
  seq: number,
  metadata: CloudFrameMetadata,
): BinaryCloud {
  return {
    positions,
    colors,
    count,
    seq,
    ...metadata,
    connected: true,
    transport: 'http',
    lastFrameAt: Date.now(),
    error: null,
  }
}

function decodeHttpPoints(
  raw: unknown,
  seq: number,
  metadata: CloudFrameMetadata,
): BinaryCloud | null {
  if (!Array.isArray(raw)) return null
  if (raw.length === 0) {
    return httpCloud(new Float32Array(0), new Float32Array(0), 0, seq, metadata)
  }

  const first = raw[0]
  const isRowArray = Array.isArray(first)
  const capacity = isRowArray ? raw.length : Math.floor(raw.length / 3)
  if (capacity === 0) {
    return httpCloud(new Float32Array(0), new Float32Array(0), 0, seq, metadata)
  }

  // Write directly into typed arrays in one pass to avoid 60k temporary tuple allocations.
  const positions = new Float32Array(capacity * 3)
  const colors = new Float32Array(capacity * 3)
  let count = 0
  if (isRowArray) {
    for (let i = 0; i < raw.length; i++) {
      const row = raw[i]
      if (!Array.isArray(row)) continue
      const x = row[0], y = row[1], z = row[2]
      if (typeof x !== 'number' || typeof y !== 'number' || typeof z !== 'number') continue
      if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) continue
      const off = count * 3
      positions[off] = x
      positions[off + 1] = z
      positions[off + 2] = 0 - y
      writeCloudHeightColor(z, colors, off)
      count++
    }
  } else {
    for (let i = 0; i + 2 < raw.length; i += 3) {
      const x = raw[i], y = raw[i + 1], z = raw[i + 2]
      if (typeof x !== 'number' || typeof y !== 'number' || typeof z !== 'number') continue
      if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) continue
      const off = count * 3
      positions[off] = x
      positions[off + 1] = z
      positions[off + 2] = 0 - y
      writeCloudHeightColor(z, colors, off)
      count++
    }
  }

  if (count === 0) {
    return httpCloud(new Float32Array(0), new Float32Array(0), 0, seq, metadata)
  }
  const finalPositions = count === capacity ? positions : positions.subarray(0, count * 3)
  const finalColors = count === capacity ? colors : colors.subarray(0, count * 3)
  return httpCloud(finalPositions, finalColors, count, seq, metadata)
}

export interface BinaryCloudOptions {
  /** Direct callback for every decoded frame, allowing high-rate WebGL updates without React re-renders. */
  onFrame?: (cloud: BinaryCloud) => void
  /** Minimum interval (ms) between React setState syncs when onFrame is supplied. */
  stateSyncMs?: number
}

interface EarlyBootCloudHandle {
  cloudWs?: WebSocket | null
  cloudPath?: string
  cloudState?: string
  frames?: ArrayBuffer[]
  adopted?: boolean
  timer?: ReturnType<typeof setTimeout> | number
}

function isQuotedEtag(value: string | null): value is string {
  return value !== null && /^(?:W\/)?"[^"]+"$/.test(value.trim())
}

export function useBinaryCloud(
  path: string | null = '/ws/cloud',
  fallbackUrl: string | null = '/api/v1/map/points?max_points=60000',
  maxHz?: number,
  options?: BinaryCloudOptions,
): BinaryCloud {
  const [cloud, setCloud] = useState<BinaryCloud>(EMPTY)
  const wsRef = useRef<WebSocket | null>(null)
  const workerRef = useRef<Worker | null>(null)
  const reconnectTimer = useRef<ReturnType<typeof setTimeout> | null>(null)
  const fallbackTimer = useRef<ReturnType<typeof setTimeout> | null>(null)
  const noFrameTimer = useRef<ReturnType<typeof setTimeout> | null>(null)
  const onFrameRef = useRef(options?.onFrame)
  onFrameRef.current = options?.onFrame
  const stateSyncMs = options?.stateSyncMs ?? 0

  useEffect(() => {
    let cancelled = false
    if (path == null && fallbackUrl == null) {
      setCloud(prev => {
        const next = { ...EMPTY, seq: prev.seq + 1 }
        onFrameRef.current?.(next)
        return next
      })
      return () => {
        cancelled = true
      }
    }

    const worker = new CloudDecoderWorker()
    workerRef.current = worker
    const endpoint: CloudEndpointKind = path?.includes('/scan') ? 'scan' : 'cloud'
    const effectiveMaxHz = maxHz ?? (path?.includes('/scan') ? 10 : 2)
    const minFrameMs = effectiveMaxHz > 0 ? 1000 / effectiveMaxHz : 0
    let fallbackSeq = 0
    let httpFallbackActive = false
    let httpRequestGeneration = 0
    let httpAbortController: AbortController | null = null
    let decodeBusy = false
    let pendingWsFrame: {
      frame: ArrayBuffer
      connectionGeneration: number
      httpRequestGeneration?: number
      globalMapping?: Record<string, unknown>
    } | null = null
    let decodeTimer: ReturnType<typeof setTimeout> | null = null
    let lastDecodeStartedAt = 0
    let bypassNextRateLimit = false
    let connectionGeneration = 0
    let activeConnectionGeneration = 0
    let acceptedCursor: CloudSequenceCursor = { epoch: null, sequence: null }
    let sawDecodedFrame = false
    let lastRevision: {
      frameId: string | null
      epoch: number | null
      sequence: number | null
      count: number
      mappingJson: string
    } | null = null
    let lastEtag: string | null = null
    let unchangedHttpPolls = 0
    let lastStateSyncAt = 0
    let lastSyncedMeta: { connected: boolean; count: number; frameId: string | null; epoch: number | null; error: string | null } = {
      connected: false,
      count: 0,
      frameId: null,
      epoch: null,
      error: null,
    }

    const publishCloud = (next: BinaryCloud, forceState = false) => {
      onFrameRef.current?.(next)
      if (!forceState && onFrameRef.current && stateSyncMs > 0) {
        const now = Date.now()
        const transitioned = next.connected !== lastSyncedMeta.connected
          || (next.count > 0) !== (lastSyncedMeta.count > 0)
          || next.frameId !== lastSyncedMeta.frameId
          || next.epoch !== lastSyncedMeta.epoch
          || next.error !== lastSyncedMeta.error
        if (!transitioned && now - lastStateSyncAt < stateSyncMs) return
        lastStateSyncAt = now
      }
      lastSyncedMeta = {
        connected: next.connected,
        count: next.count,
        frameId: next.frameId,
        epoch: next.epoch,
        error: next.error,
      }
      setCloud(next)
    }

    const matchesLastRevision = (
      frameId: string | null,
      epoch: number | null,
      sequence: number | null,
      count: number,
      mappingJson: string,
      allowHigherExistingCount = false,
    ): boolean => (
      lastRevision !== null
      && epoch !== null
      && sequence !== null
      && lastRevision.frameId === frameId
      && lastRevision.epoch === epoch
      && lastRevision.sequence === sequence
      && (allowHigherExistingCount
        ? (count > 0 && lastRevision.count >= count)
        : lastRevision.count === count)
      && lastRevision.mappingJson === mappingJson
    )

    const markHttpConnectedUnchanged = () => {
      unchangedHttpPolls++
      setCloud(prev => {
        if (prev.connected && prev.transport === 'http' && prev.error === null) return prev
        const next: BinaryCloud = { ...prev, connected: true, transport: 'http', lastFrameAt: Date.now(), error: null }
        onFrameRef.current?.(next)
        return next
      })
    }

    const resetCloudState = (overrides: {
      connected?: boolean
      transport?: BinaryCloud['transport']
      error?: string | null
    } = {}) => {
      if (cancelled) return
      lastRevision = null
      lastEtag = null
      unchangedHttpPolls = 0
      setCloud(prev => {
        const next: BinaryCloud = {
          ...EMPTY,
          connected: overrides.connected ?? prev.connected,
          transport: overrides.transport ?? prev.transport,
          seq: prev.seq + 1,
          error: overrides.error ?? null,
        }
        onFrameRef.current?.(next)
        lastSyncedMeta = {
          connected: next.connected,
          count: 0,
          frameId: null,
          epoch: null,
          error: next.error,
        }
        return next
      })
    }

    const isActiveGeneration = (generation: number): boolean => (
      !cancelled && generation === activeConnectionGeneration
    )

    const clearDecodeTimer = () => {
      if (decodeTimer) {
        clearTimeout(decodeTimer)
        decodeTimer = null
      }
    }

    const flushPendingWsFrame = () => {
      decodeTimer = null
      if (cancelled || decodeBusy || !pendingWsFrame) return
      const now = Date.now()
      const waitMs = bypassNextRateLimit ? 0 : Math.max(0, minFrameMs - (now - lastDecodeStartedAt))
      if (waitMs > 1) {
        decodeTimer = setTimeout(flushPendingWsFrame, waitMs)
        return
      }
      bypassNextRateLimit = false
      const pending = pendingWsFrame
      pendingWsFrame = null
      decodeBusy = true
      lastDecodeStartedAt = now
      worker.postMessage(
        {
          buffer: pending.frame,
          connectionGeneration: pending.connectionGeneration,
          httpRequestGeneration: pending.httpRequestGeneration,
          globalMapping: pending.globalMapping,
        },
        [pending.frame],
      )
    }

    const enqueueWsFrame = (frame: ArrayBuffer, generation: number) => {
      pendingWsFrame = { frame, connectionGeneration: generation }
      flushPendingWsFrame()
    }

    const stopHttpFallback = () => {
      httpFallbackActive = false
      unchangedHttpPolls = 0
      httpRequestGeneration++
      httpAbortController?.abort()
      httpAbortController = null
      if (fallbackTimer.current) {
        clearTimeout(fallbackTimer.current)
        fallbackTimer.current = null
      }
    }

    async function pollHttpPoints() {
      if (cancelled || !httpFallbackActive || fallbackUrl == null) return
      const requestGeneration = httpRequestGeneration
      const controller = new AbortController()
      httpAbortController = controller
      const requestTimeout = setTimeout(() => controller.abort(), 10000)
      try {
        const init: RequestInit = lastEtag
          ? { cache: 'no-store', signal: controller.signal, headers: { 'If-None-Match': lastEtag } }
          : { cache: 'no-store', signal: controller.signal }
        const res = await fetch(fallbackUrl, init)
        if (res.status === 304) {
          if (
            !cancelled
            && httpFallbackActive
            && requestGeneration === httpRequestGeneration
          ) {
            markHttpConnectedUnchanged()
          }
          return
        }
        if (!res.ok) throw new Error(`HTTP ${res.status}`)
        const responseEtag = res.headers.get('etag')
        if (isQuotedEtag(responseEtag)) lastEtag = responseEtag
        if (res.headers.get('content-type')?.startsWith('application/octet-stream')) {
          const frame = await res.arrayBuffer()
          if (
            cancelled || !httpFallbackActive
            || requestGeneration !== httpRequestGeneration
          ) return
          const summary = res.headers.get('x-lingtu-global-mapping')
          pendingWsFrame = {
            frame,
            connectionGeneration: activeConnectionGeneration,
            httpRequestGeneration: requestGeneration,
            globalMapping: summary ? JSON.parse(summary) as Record<string, unknown> : undefined,
          }
          flushPendingWsFrame()
          return
        }
        const payload = await res.json() as Record<string, unknown>
        if (
          cancelled
          || !httpFallbackActive
          || requestGeneration !== httpRequestGeneration
        ) return
        const metadata = parseHttpCloudMetadata(payload)
        const declaredCount = typeof payload.count === 'number'
          && Number.isInteger(payload.count)
          && payload.count >= 0
          ? payload.count
          : null
        const mappingJson = payload.global_mapping ? JSON.stringify(payload.global_mapping) : ''
        // Skip expensive 60k-point array decode & GPU re-upload when HTTP returns the identical revision
        // (or a downsampled HTTP fallback of a denser WS binary frame with the same epoch & sequence).
        if (
          declaredCount !== null
          && matchesLastRevision(
            metadata.frameId,
            metadata.epoch,
            metadata.sequence,
            declaredCount,
            mappingJson,
            path != null,
          )
        ) {
          validateCloudFrameContract(
            { ...metadata, count: declaredCount },
            'cloud',
            { epoch: null, sequence: null },
          )
          markHttpConnectedUnchanged()
          return
        }
        const decoded = decodeHttpPoints(
          payload.points,
          ++fallbackSeq,
          metadata,
        )
        if (
          decoded
          && !cancelled
          && httpFallbackActive
          && requestGeneration === httpRequestGeneration
        ) {
          const checkedCount = declaredCount ?? decoded.count
          validateCloudFrameContract(
            decoded,
            'cloud',
            { epoch: null, sequence: null },
          )
          validateCloudFrameContract(
            { ...decoded, count: checkedCount },
            'cloud',
            { epoch: null, sequence: null },
          )
          decoded.mappingSummary = mappingSummary(payload.global_mapping)
          lastRevision = {
            frameId: decoded.frameId,
            epoch: decoded.epoch,
            sequence: decoded.sequence,
            count: decoded.count,
            mappingJson,
          }
          unchangedHttpPolls = 0
          publishCloud(decoded, true)
        }
      } catch (error) {
        if (
          !cancelled
          && httpFallbackActive
          && requestGeneration === httpRequestGeneration
        ) {
          unchangedHttpPolls = 0
          resetCloudState({
            connected: false,
            transport: 'http',
            error: controller.signal.aborted
              ? 'http_cloud_timeout'
              : error instanceof Error ? error.message : 'http_cloud_failed',
          })
        }
      } finally {
        clearTimeout(requestTimeout)
        if (httpAbortController === controller) httpAbortController = null
        if (!cancelled && httpFallbackActive && requestGeneration === httpRequestGeneration) {
          // Back off unchanged WS-recovery polls (1s -> 6s); keep 1s cadence for HTTP-only global preview.
          const nextDelayMs = path != null && unchangedHttpPolls > 0
            ? Math.min(6000, 1000 * (1 << Math.min(3, unchangedHttpPolls)))
            : 1000
          fallbackTimer.current = setTimeout(pollHttpPoints, nextDelayMs)
        }
      }
    }

    function startHttpFallback(reason: string) {
      if (cancelled) return
      if (httpFallbackActive) return
      if (fallbackUrl == null) {
        resetCloudState({ connected: false, transport: 'none', error: reason })
        return
      }
      httpFallbackActive = true
      unchangedHttpPolls = 0
      httpRequestGeneration++
      setCloud(prev => ({
        ...prev,
        connected: false,
        transport: 'http',
        error: reason,
      }))
      void pollHttpPoints()
    }

    const handleInvalidFrame = (reason: string, generation: number) => {
      if (!isActiveGeneration(generation)) return
      resetCloudState({
        connected: wsRef.current?.readyState === WebSocket.OPEN,
        transport: 'ws',
        error: `cloud_decode_failed: ${reason}`,
      })
      if (fallbackUrl != null) {
        startHttpFallback(`cloud_decode_failed: ${reason}`)
        return
      }
      pendingWsFrame = null
      const ws = wsRef.current
      if (ws && ws.readyState < WebSocket.CLOSING) {
        ws.close(1002, 'invalid point-cloud frame')
      }
    }

    const armFrameTimeout = (generation: number) => {
      if (noFrameTimer.current) clearTimeout(noFrameTimer.current)
      noFrameTimer.current = setTimeout(() => {
        noFrameTimer.current = null
        if (isActiveGeneration(generation)) {
          startHttpFallback(sawDecodedFrame ? 'cloud_ws_stream_stalled' : 'cloud_ws_no_valid_frame')
        }
      }, 2500)
    }

    worker.onmessage = (e: MessageEvent) => {
      const m = e.data as ({
        type: 'cloud'
        positions: Float32Array
        colors: Float32Array
        count: number
        seq: number
        protocolVersion: 1 | 2
        frameId: string | null
        epoch: number | null
        stampS: number | null
        sequence: number | null
        streamKind: CloudStreamKind | null
        isProgressivePreview?: boolean
        isStaticCloud?: boolean
        connectionGeneration: number
      } | {
        type: 'error'
        error: string
        connectionGeneration: number
      }) & { httpRequestGeneration?: number; globalMapping?: Record<string, unknown> }
      decodeBusy = false
      const fromHttp = m.httpRequestGeneration !== undefined
      if (cancelled
        || (fromHttp
          ? (!httpFallbackActive || m.httpRequestGeneration !== httpRequestGeneration)
          : !isActiveGeneration(m.connectionGeneration))) {
        flushPendingWsFrame()
        return
      }
      if (m.type === 'error') {
        if (fromHttp) resetCloudState({ connected: false, transport: 'http', error: m.error })
        else handleInvalidFrame(m.error, m.connectionGeneration)
        flushPendingWsFrame()
        return
      }
      try {
        const cursor = validateCloudFrameContract(m, endpoint, fromHttp ? { epoch: null, sequence: null } : acceptedCursor)
        if (!fromHttp) acceptedCursor = cursor
      } catch (error) {
        const reason = error instanceof Error ? error.message : 'invalid point-cloud contract'
        if (fromHttp) resetCloudState({ connected: false, transport: 'http', error: reason })
        else handleInvalidFrame(reason, m.connectionGeneration)
        flushPendingWsFrame()
        return
      }
      const mappingJson = m.globalMapping ? JSON.stringify(m.globalMapping) : ''
      if (fromHttp && matchesLastRevision(m.frameId, m.epoch, m.sequence, m.count, mappingJson)) {
        markHttpConnectedUnchanged()
        flushPendingWsFrame()
        return
      }
      if (!fromHttp) {
        sawDecodedFrame = true
        stopHttpFallback()
        // Suppress HTTP JSON fallback once WS has delivered a complete static map cloud.
        const completeStaticMap = endpoint === 'cloud'
          && m.count > 0
          && Boolean(m.isStaticCloud)
          && !m.isProgressivePreview
        if (completeStaticMap) {
          if (noFrameTimer.current) {
            clearTimeout(noFrameTimer.current)
            noFrameTimer.current = null
          }
        } else {
          armFrameTimeout(m.connectionGeneration)
        }
        if (m.isProgressivePreview) {
          bypassNextRateLimit = true
        }
      }
      lastRevision = {
        frameId: m.frameId,
        epoch: m.epoch,
        sequence: m.sequence,
        count: m.count,
        mappingJson,
      }
      unchangedHttpPolls = 0
      publishCloud({
        positions: m.positions,
        colors: m.colors,
        count: m.count,
        seq: m.seq,
        protocolVersion: m.protocolVersion,
        frameId: m.frameId,
        epoch: m.epoch,
        stampS: m.stampS,
        sequence: m.sequence,
        streamKind: m.streamKind,
        connected: fromHttp || wsRef.current?.readyState === WebSocket.OPEN,
        transport: fromHttp ? 'http' : 'ws',
        lastFrameAt: Date.now(),
        error: null,
        mappingSummary: mappingSummary(m.globalMapping),
      })
      flushPendingWsFrame()
    }
    worker.onerror = (event) => {
      decodeBusy = false
      handleInvalidFrame(
        `cloud_decoder_worker_failed: ${event.message || 'unknown worker error'}`,
        activeConnectionGeneration,
      )
      flushPendingWsFrame()
    }

    const clearCloud = () => {
      stopHttpFallback()
      clearDecodeTimer()
      if (reconnectTimer.current) clearTimeout(reconnectTimer.current)
      if (noFrameTimer.current) clearTimeout(noFrameTimer.current)
      // Retire both queued and in-flight data from before the reset.
      activeConnectionGeneration = ++connectionGeneration
      wsRef.current?.close()
      wsRef.current = null
      connect()
    }
    window.addEventListener('lingtu:cloud-reset', clearCloud)

    function connect(allowEarlyAdopt = false) {
      if (cancelled) return
      reconnectTimer.current = null
      const generation = ++connectionGeneration
      activeConnectionGeneration = generation
      acceptedCursor = { epoch: null, sequence: null }
      sawDecodedFrame = false
      bypassNextRateLimit = false
      if (pendingWsFrame?.httpRequestGeneration === undefined) pendingWsFrame = null
      // Preserve active HTTP fallback cloud while attempting background WS reconnect.
      const preserveHttpCloud = !allowEarlyAdopt && httpFallbackActive
      if (!preserveHttpCloud) {
        resetCloudState({ connected: false, transport: 'none' })
      }
      if (path == null) {
        startHttpFallback('')
        return
      }
      if (typeof WebSocket !== 'function') {
        startHttpFallback('websocket_unavailable')
        return
      }

      let ws: WebSocket | null = null
      let bufferedFrames: ArrayBuffer[] = []
      if (allowEarlyAdopt && typeof window !== 'undefined') {
        const early = (window as Window & { __lingtuEarlyBoot?: EarlyBootCloudHandle }).__lingtuEarlyBoot
        if (early && !early.adopted && early.cloudPath === path) {
          early.adopted = true
          if (early.timer) {
            clearTimeout(early.timer as ReturnType<typeof setTimeout>)
            early.timer = 0
          }
          const candidate = early.cloudWs
          early.cloudWs = null
          const queued = Array.isArray(early.frames) ? early.frames.splice(0) : []
          if (candidate && candidate.readyState < WebSocket.CLOSING) {
            ws = candidate
            bufferedFrames = queued
          }
        }
      }
      if (!ws) {
        const proto = window.location.protocol === 'https:' ? 'wss:' : 'ws:'
        ws = new WebSocket(`${proto}//${window.location.host}${path}`)
        ws.binaryType = 'arraybuffer'
      }
      wsRef.current = ws

      ws.onopen = () => {
        if (!isActiveGeneration(generation) || wsRef.current !== ws) return
        if (!httpFallbackActive) {
          resetCloudState({ connected: true, transport: 'ws' })
        }
        armFrameTimeout(generation)
      }

      ws.onmessage = (e: MessageEvent) => {
        if (!isActiveGeneration(generation) || wsRef.current !== ws) return
        if (!(e.data instanceof ArrayBuffer)) return
        enqueueWsFrame(e.data, generation)
      }

      const reopen = () => {
        if (!isActiveGeneration(generation) || wsRef.current !== ws) return
        activeConnectionGeneration = ++connectionGeneration
        wsRef.current = null
        if (pendingWsFrame?.httpRequestGeneration === undefined) pendingWsFrame = null
        acceptedCursor = { epoch: null, sequence: null }
        if (noFrameTimer.current) {
          clearTimeout(noFrameTimer.current)
          noFrameTimer.current = null
        }
        if (!httpFallbackActive) {
          if (fallbackUrl == null) {
            resetCloudState({ connected: false, transport: 'none', error: 'cloud_ws_closed' })
          } else {
            startHttpFallback(sawDecodedFrame ? 'cloud_ws_closed' : 'cloud_ws_unavailable')
          }
        }
        reconnectTimer.current = setTimeout(() => connect(false), 3000)
      }
      ws.onclose = reopen
      ws.onerror = () => ws.close()

      if (ws.readyState === WebSocket.OPEN) {
        if (!httpFallbackActive) {
          resetCloudState({ connected: true, transport: 'ws' })
        }
        armFrameTimeout(generation)
      }
      for (const frame of bufferedFrames) {
        enqueueWsFrame(frame, generation)
      }
    }
    connect(true)

    return () => {
      cancelled = true
      activeConnectionGeneration = ++connectionGeneration
      if (reconnectTimer.current) clearTimeout(reconnectTimer.current)
      clearDecodeTimer()
      stopHttpFallback()
      if (noFrameTimer.current) clearTimeout(noFrameTimer.current)
      if (wsRef.current) {
        wsRef.current.close()
        wsRef.current = null
      }
      window.removeEventListener('lingtu:cloud-reset', clearCloud)
      worker.terminate()
      workerRef.current = null
    }
  }, [path, fallbackUrl, maxHz, stateSyncMs])

  return cloud
}
