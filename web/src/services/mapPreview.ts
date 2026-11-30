import { cloudColorRange } from './cloudHeightColor.ts'
import { parsePcd, pcdPointCount, type PcdCloud } from './pcdPreview.ts'

export type MapPcdLod = 'preview' | 'full'

export const CHUNK_POINT_FLOATS = 4
export const CHUNK_POINT_BYTES = 16
export const DEFAULT_CHUNK_RADIUS_M = 30
export const DEFAULT_CHUNK_MAX_POINTS = 60000
export const DEFAULT_CHUNK_SIZE_M = 20

const IS_LITTLE_ENDIAN = new Uint8Array(new Uint16Array([1]).buffer)[0] === 1

export interface MapChunkFocus {
  x: number
  y: number
}

export interface MapChunkMeta {
  name: string
  chunked: boolean
  center: MapChunkFocus
  radius_m: number
  chunk_size_m: number
  total_map_points: number
  bounds?: { min: [number, number, number]; max: [number, number, number] }
  tiles_loaded: number
  count: number
  stride: number
}

export interface MapChunkOptions {
  focus?: MapChunkFocus | null
  radius?: number
  maxPoints?: number
  signal?: AbortSignal
}

export interface MapChunkPreview {
  cloud: PcdCloud
  meta: MapChunkMeta
  frameId: string
}

export interface MapPreview {
  buffer: ArrayBuffer
  mapId: string
  contentEpoch: number
  frameId: string
}

function validBoundsTuple(value: unknown): value is [number, number, number] {
  return Array.isArray(value) && value.length === 3 && value.every(v => typeof v === 'number' && Number.isFinite(v))
}

export function shouldRefreshMapChunks(
  loadedCenter: MapChunkFocus | null | undefined,
  focus: MapChunkFocus | null | undefined,
  chunkSizeM = DEFAULT_CHUNK_SIZE_M,
): boolean {
  if (!focus || !Number.isFinite(focus.x) || !Number.isFinite(focus.y)) return false
  if (!loadedCenter || !Number.isFinite(loadedCenter.x) || !Number.isFinite(loadedCenter.y)) return true
  const effectiveSize = Number.isFinite(chunkSizeM) && chunkSizeM > 0 ? chunkSizeM : DEFAULT_CHUNK_SIZE_M
  return Math.hypot(focus.x - loadedCenter.x, focus.y - loadedCenter.y) > effectiveSize * 0.5
}

/** Decode tightly packed little-endian <4f [x, y, z, intensity] chunk points directly into Float32Array xyz. */
export function decodeBinaryMapChunks(
  buffer: ArrayBuffer,
  meta?: Partial<MapChunkMeta>,
): PcdCloud {
  const available = Math.floor(buffer.byteLength / CHUNK_POINT_BYTES)
  const total = typeof meta?.count === 'number' && Number.isInteger(meta.count) && meta.count >= 0
    ? Math.min(available, meta.count)
    : available
  const metaBounds = meta?.bounds && validBoundsTuple(meta.bounds.min) && validBoundsTuple(meta.bounds.max)
    ? { min: [...meta.bounds.min] as [number, number, number], max: [...meta.bounds.max] as [number, number, number] }
    : null
  const positions = new Float32Array(total * 3)
  let out = 0
  let minX = Infinity, minY = Infinity, minZ = Infinity
  let maxX = -Infinity, maxY = -Infinity, maxZ = -Infinity

  if (total > 0) {
    if (IS_LITTLE_ENDIAN) {
      const src = new Float32Array(buffer, 0, total * CHUNK_POINT_FLOATS)
      const srcLen = src.length
      if (metaBounds) {
        for (let i = 0; i < srcLen; i += CHUNK_POINT_FLOATS) {
          const x = src[i]
          const y = src[i + 1]
          const z = src[i + 2]
          // Float32 sum cannot overflow float64 (3 * 3.4e38 << 1.8e308), so one check rejects NaN/Inf.
          if (!Number.isFinite(x + y + z)) continue
          positions[out] = x
          positions[out + 1] = y
          positions[out + 2] = z
          out += 3
        }
      } else {
        for (let i = 0; i < srcLen; i += CHUNK_POINT_FLOATS) {
          const x = src[i]
          const y = src[i + 1]
          const z = src[i + 2]
          if (!Number.isFinite(x + y + z)) continue
          positions[out] = x
          positions[out + 1] = y
          positions[out + 2] = z
          out += 3
          if (x < minX) minX = x
          if (x > maxX) maxX = x
          if (y < minY) minY = y
          if (y > maxY) maxY = y
          if (z < minZ) minZ = z
          if (z > maxZ) maxZ = z
        }
      }
    } else {
      const view = new DataView(buffer)
      for (let i = 0; i < total; i++) {
        const offset = i * CHUNK_POINT_BYTES
        const x = view.getFloat32(offset, true)
        const y = view.getFloat32(offset + 4, true)
        const z = view.getFloat32(offset + 8, true)
        if (!Number.isFinite(x + y + z)) continue
        positions[out] = x
        positions[out + 1] = y
        positions[out + 2] = z
        out += 3
        if (!metaBounds) {
          if (x < minX) minX = x
          if (x > maxX) maxX = x
          if (y < minY) minY = y
          if (y > maxY) maxY = y
          if (z < minZ) minZ = z
          if (z > maxZ) maxZ = z
        }
      }
    }
  }

  const packed = out === positions.length ? positions : positions.subarray(0, out)
  const bounds = metaBounds ?? (out > 0
    ? { min: [minX, minY, minZ] as [number, number, number], max: [maxX, maxY, maxZ] as [number, number, number] }
    : { min: [0, 0, 0] as [number, number, number], max: [0, 0, 0] as [number, number, number] })
  const colorRange = cloudColorRange(packed)
    ?? (Number.isFinite(minZ) ? { min: minZ, max: maxZ } : { min: bounds.min[2], max: bounds.max[2] })
  const sourceCount = typeof meta?.total_map_points === 'number' && Number.isFinite(meta.total_map_points)
    ? meta.total_map_points
    : Math.floor(out / 3)
  return { positions: packed, bounds, colorRange, sourceCount }
}

async function requestMapChunks(
  mapName: string,
  x: number,
  y: number,
  radius: number,
  maxPoints: number,
  signal?: AbortSignal,
): Promise<MapChunkPreview | null> {
  const params = new URLSearchParams({
    x: String(x),
    y: String(y),
    radius: String(radius),
    max_points: String(maxPoints),
    format: 'binary',
  })
  const url = `/api/v1/maps/${encodeURIComponent(mapName)}/chunks?${params}`
  const response = await fetch(url, { cache: 'no-store', signal })
  if (response.status === 404) {
    let reasonCode: string | undefined
    try {
      const body = await response.json() as { reason_code?: unknown; detail?: { reason_code?: unknown } }
      const raw = body?.detail?.reason_code ?? body?.reason_code
      if (typeof raw === 'string') reasonCode = raw
    } catch {
      // Plain 404 falls back to the full PCD preview path.
    }
    if (!reasonCode || reasonCode === 'chunks_not_available') return null
    throw new Error(`地图分块点云不可用（${reasonCode}）`)
  }
  if (!response.ok) throw new Error(`地图分块点云读取失败（HTTP ${response.status}）`)

  const header = requiredHeader(response, 'X-Lingtu-Map-Chunks')
  let meta: MapChunkMeta
  try {
    meta = JSON.parse(header) as MapChunkMeta
  } catch {
    throw new Error('地图分块响应头格式无效')
  }
  if (meta.name && meta.name !== mapName) throw new Error('地图预览已切换，请刷新后重试')

  const buffer = await response.arrayBuffer()
  const cloud = decodeBinaryMapChunks(buffer, meta)
  const frameId = response.headers.get('X-Lingtu-Frame-Id')?.trim().replace(/^\/+/, '') || 'map'
  return { cloud, meta, frameId }
}

/** Stream local binary float32 chunks around focus; returns null on HTTP 404 (chunks_not_available). */
export async function fetchMapChunks(
  mapName: string,
  options: MapChunkOptions = {},
): Promise<MapChunkPreview | null> {
  const hasExplicitFocus = options.focus != null
    && Number.isFinite(options.focus.x)
    && Number.isFinite(options.focus.y)
  const x = hasExplicitFocus ? options.focus!.x : 0
  const y = hasExplicitFocus ? options.focus!.y : 0
  const radius = options.radius ?? DEFAULT_CHUNK_RADIUS_M
  const maxPoints = options.maxPoints ?? DEFAULT_CHUNK_MAX_POINTS
  const initial = await requestMapChunks(mapName, x, y, radius, maxPoints, options.signal)
  if (!initial) return null

  // When unlocalized views query (0, 0) on a map offset from origin, recenter once on manifest bounds.
  if (
    !hasExplicitFocus
    && initial.cloud.positions.length === 0
    && initial.meta.total_map_points > 0
    && initial.meta.bounds
    && validBoundsTuple(initial.meta.bounds.min)
    && validBoundsTuple(initial.meta.bounds.max)
  ) {
    const cx = (initial.meta.bounds.min[0] + initial.meta.bounds.max[0]) * 0.5
    const cy = (initial.meta.bounds.min[1] + initial.meta.bounds.max[1]) * 0.5
    if (Number.isFinite(cx) && Number.isFinite(cy) && (Math.abs(cx - x) > 1e-3 || Math.abs(cy - y) > 1e-3)) {
      const recentered = await requestMapChunks(mapName, cx, cy, radius, maxPoints, options.signal)
      if (recentered) return recentered
    }
  }
  return initial
}

function requiredHeader(response: Response, name: string): string {
  const value = response.headers.get(name)?.trim()
  if (!value) throw new Error(`地图预览响应缺少 ${name}`)
  return value
}

export class MapPreviewError extends Error {
  readonly status?: number
  readonly code?: 'epoch_mismatch' | 'http_error'

  constructor(message: string, options: { status?: number; code?: 'epoch_mismatch' | 'http_error' } = {}) {
    super(message)
    this.name = 'MapPreviewError'
    this.status = options.status
    this.code = options.code
  }
}

export async function fetchMapPreview(
  mapName: string,
  expectedContentEpoch?: number | null,
  signal?: AbortSignal,
  lod: MapPcdLod = 'full',
): Promise<MapPreview> {
  const hasEpoch = expectedContentEpoch != null
    && Number.isSafeInteger(expectedContentEpoch)
    && expectedContentEpoch > 0
  const params = new URLSearchParams()
  if (lod === 'preview') params.set('lod', 'preview')
  else if (hasEpoch) params.set('lod', 'full')
  if (hasEpoch) params.set('epoch', String(expectedContentEpoch))
  const query = params.toString()
  const url = `/api/v1/maps/${encodeURIComponent(mapName)}/pcd${query ? `?${query}` : ''}`
  // Epoch-keyed requests rely on the server's immutable Cache-Control header.
  const response = await fetch(url, hasEpoch ? { signal } : { cache: 'no-store', signal })
  if (!response.ok) {
    throw new MapPreviewError(`地图点云读取失败（HTTP ${response.status}）`, {
      status: response.status,
      code: 'http_error',
    })
  }

  const mapId = requiredHeader(response, 'X-Lingtu-Map-Id')
  const epochText = requiredHeader(response, 'X-Lingtu-Content-Epoch')
  const frameId = requiredHeader(response, 'X-Lingtu-Frame-Id')
  const contentEpoch = Number(epochText)
  if (mapId !== mapName) throw new Error('地图预览已切换，请刷新后重试')
  if (!Number.isSafeInteger(contentEpoch) || contentEpoch <= 0) {
    throw new Error('地图预览响应缺少有效的地图内容')
  }
  if (expectedContentEpoch != null && contentEpoch !== expectedContentEpoch) {
    throw new MapPreviewError('地图内容已更新，请刷新地图库后重试', { code: 'epoch_mismatch' })
  }

  return { buffer: await response.arrayBuffer(), mapId, contentEpoch, frameId }
}

export function decodePcdBuffer(buffer: ArrayBuffer, signal?: AbortSignal): Promise<PcdCloud> {
  if (signal?.aborted) {
    return Promise.reject(new DOMException('Point cloud decode aborted', 'AbortError'))
  }
  if (typeof Worker !== 'function') {
    const points = parsePcd(buffer)
    if (!points || points.length < 3) {
      return Promise.reject(new Error('地图点云为空或格式不支持'))
    }
    let minX = Infinity, minY = Infinity, minZ = Infinity
    let maxX = -Infinity, maxY = -Infinity, maxZ = -Infinity
    for (let i = 0; i + 2 < points.length; i += 3) {
      const x = points[i], y = points[i + 1], z = points[i + 2]
      if (x < minX) minX = x
      if (x > maxX) maxX = x
      if (y < minY) minY = y
      if (y > maxY) maxY = y
      if (z < minZ) minZ = z
      if (z > maxZ) maxZ = z
    }
    return Promise.resolve({
      positions: points,
      bounds: { min: [minX, minY, minZ], max: [maxX, maxY, maxZ] },
      colorRange: cloudColorRange(points) ?? { min: minZ, max: maxZ },
      sourceCount: pcdPointCount(buffer),
    })
  }
  return new Promise<PcdCloud>((resolve, reject) => {
    const worker = new Worker(new URL('../workers/pcd.worker.ts', import.meta.url), { type: 'module' })
    const cleanup = () => {
      signal?.removeEventListener('abort', onAbort)
      worker.terminate()
    }
    const onAbort = () => {
      cleanup()
      reject(new DOMException('Point cloud decode aborted', 'AbortError'))
    }
    signal?.addEventListener('abort', onAbort, { once: true })
    worker.onmessage = (event: MessageEvent<{ cloud?: PcdCloud; error?: string }>) => {
      const { cloud, error } = event.data
      cleanup()
      if (cloud && cloud.positions.length >= 3) resolve(cloud)
      else reject(new Error(error || '地图点云为空或格式不支持'))
    }
    worker.onerror = () => {
      cleanup()
      reject(new Error('点云解析失败'))
    }
    worker.postMessage(buffer, [buffer])
  })
}
