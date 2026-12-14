import { useEffect, useState } from 'react'
import {
  decodePcdBuffer,
  fetchMapChunks,
  fetchMapPreview,
  shouldRefreshMapChunks,
  type MapChunkFocus,
  type MapPcdLod,
} from '../services/mapPreview.ts'
import type { PcdCloud } from '../services/pcdPreview.ts'

export interface SavedCloudOptions {
  lod?: MapPcdLod
  focus?: MapChunkFocus | null
  chunkRadius?: number
  maxPoints?: number
  streamChunks?: boolean
  refreshToken?: number
}

type LoadedCloud = {
  cloud: PcdCloud
  frameId: string
  chunked?: boolean
  chunkCenter?: MapChunkFocus
  chunkSizeM?: number
}
type State = { status: 'loading' | 'idle' } | { status: 'error'; message: string }
  | ({ status: 'ready' } & LoadedCloud)

export function useSavedCloud(
  name: string | undefined,
  epoch: number | null | undefined,
  enabled: boolean,
  lodOrOptions: MapPcdLod | SavedCloudOptions = 'full',
): State {
  const [cache, setCache] = useState(() => new Map<string, LoadedCloud>())
  const [result, setResult] = useState<{ key: string; state: State }>()
  const [chunkRequest, setChunkRequest] = useState<{ key: string; focus: MapChunkFocus }>()
  const options = typeof lodOrOptions === 'string' ? { lod: lodOrOptions } : lodOrOptions
  const lod: MapPcdLod = options.lod ?? 'full'
  const focus = options.focus
  const focusX = focus && Number.isFinite(focus.x) ? focus.x : null
  const focusY = focus && Number.isFinite(focus.y) ? focus.y : null
  const chunkRadius = options.chunkRadius
  const maxPoints = options.maxPoints
  const useChunks = options.streamChunks ?? (focus !== undefined || lod === 'preview')
  const refreshSuffix = options.refreshToken ? `:r${options.refreshToken}` : ''
  const key = lod === 'full' ? `${name}:${epoch ?? ''}${refreshSuffix}` : `${name}:${epoch ?? ''}:${lod}${refreshSuffix}`
  const cached = cache.get(key)
  let requestedFocus = chunkRequest?.key === key ? chunkRequest.focus : null
  const referenceFocus = requestedFocus ?? cached?.chunkCenter ?? null
  // Quantize moving focus to half-chunk crossings so pose ticks never abort in-flight requests.
  if (
    enabled
    && name
    && useChunks
    && cached?.chunked !== false
    && focusX !== null
    && focusY !== null
    && shouldRefreshMapChunks(referenceFocus, { x: focusX, y: focusY }, cached?.chunkSizeM)
  ) {
    requestedFocus = { x: focusX, y: focusY }
    setChunkRequest({ key, focus: requestedFocus })
  }
  const requestedX = requestedFocus?.x ?? null
  const requestedY = requestedFocus?.y ?? null
  const needsChunkRefresh = Boolean(
    useChunks
    && cached?.chunked
    && requestedFocus !== null
    && shouldRefreshMapChunks(cached.chunkCenter, requestedFocus, cached.chunkSizeM),
  )

  useEffect(() => {
    if (!enabled || !name) return
    if (cached && !needsChunkRefresh) return
    const abort = new AbortController()
    let worker: Worker | undefined
    const update = (state: State) => {
      if (!abort.signal.aborted) setResult({ key, state })
    }
    const store = (loaded: LoadedCloud) => {
      setCache(current => {
        const next = new Map(current)
        if (!next.has(key) && next.size === 2) next.delete(next.keys().next().value!)
        next.set(key, loaded)
        return next
      })
      update({ status: 'ready', ...loaded })
    }
    const loadPcdFallback = () => {
      const request = lod === 'full'
        ? fetchMapPreview(name, epoch, abort.signal)
        : fetchMapPreview(name, epoch, abort.signal, lod)
      void request.then(preview => {
        if (abort.signal.aborted) return
        if (typeof Worker !== 'function') {
          void decodePcdBuffer(preview.buffer, abort.signal).then(
            cloud => {
              if (!abort.signal.aborted) store({ cloud, frameId: preview.frameId, chunked: false })
            },
            error => update({ status: 'error', message: error instanceof Error ? error.message : '点云解析失败' }),
          )
          return
        }
        worker = new Worker(new URL('../workers/pcd.worker.ts', import.meta.url), { type: 'module' })
        worker.onmessage = (event: MessageEvent<{ cloud?: PcdCloud; error?: string }>) => {
          if (abort.signal.aborted) return
          const { cloud, error } = event.data
          if (cloud) {
            const loaded = { cloud, frameId: preview.frameId, chunked: false }
            // Two full clouds cover back-and-forth selection without retaining the whole library.
            setCache(current => {
              const next = new Map(current)
              if (!next.has(key) && next.size === 2) next.delete(next.keys().next().value!)
              next.set(key, loaded)
              return next
            })
            update({ status: 'ready', ...loaded })
          } else update({ status: 'error', message: error || '点云解析失败' })
          worker?.terminate()
        }
        worker.onerror = () => { update({ status: 'error', message: '点云解析失败' }); worker?.terminate() }
        worker.postMessage(preview.buffer, [preview.buffer])
      }).catch(error => update({ status: 'error', message: error instanceof Error ? error.message : String(error) }))
    }

    // Hovering across rows should not download a full cloud for every crossed row;
    // chunk recentering refreshes immediately once the focus crosses half a chunk.
    const delayMs = needsChunkRefresh ? 0 : 160
    const timer = setTimeout(() => {
      if (!cached) update({ status: 'loading' })
      if (!useChunks) {
        loadPcdFallback()
        return
      }
      const queryFocus = requestedX !== null && requestedY !== null ? { x: requestedX, y: requestedY } : null
      void fetchMapChunks(name, {
        focus: queryFocus,
        radius: chunkRadius,
        maxPoints,
        signal: abort.signal,
      }).then(chunked => {
        if (abort.signal.aborted) return
        if (chunked) {
          store({
            cloud: chunked.cloud,
            frameId: chunked.frameId,
            chunked: true,
            chunkCenter: chunked.meta.center,
            chunkSizeM: chunked.meta.chunk_size_m,
          })
          return
        }
        loadPcdFallback()
      }).catch(error => update({ status: 'error', message: error instanceof Error ? error.message : String(error) }))
    }, delayMs)
    return () => { clearTimeout(timer); abort.abort(); worker?.terminate() }
  }, [name, epoch, enabled, lod, key, cached, useChunks, needsChunkRefresh, requestedX, requestedY, chunkRadius, maxPoints])
  if (!enabled || !name) return { status: 'idle' }
  if (cached) return { status: 'ready', ...cached }
  return result?.key === key ? result.state : { status: 'loading' }
}
