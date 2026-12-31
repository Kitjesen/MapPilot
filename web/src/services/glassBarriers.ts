import { invalidateCoalesced } from './api.ts'
import { dashboardFetch } from './observationMode.ts'

export type GlassBarrierKind = 'wall' | 'door'

export interface GlassBarrier {
  id: string
  kind: GlassBarrierKind
  p0: [number, number]
  p1: [number, number]
  z_min: number
  z_max: number
  source?: string
}

export interface GlassBarrierMap {
  map_id: string
  content_epoch: number
  frame_id: string
  barriers: GlassBarrier[]
}

function endpoint(name: string) {
  return `/api/v1/maps/${encodeURIComponent(name)}/glass`
}

async function responseData(response: Response) {
  const data = await response.json()
  if (!response.ok || data.success === false) {
    throw new Error(data.message || data.detail?.message || data.reason_code || `操作失败（HTTP ${response.status}）`)
  }
  return data
}

function isPoint2(value: unknown): value is [number, number] {
  return Array.isArray(value) && value.length === 2 && value.every(Number.isFinite)
}

function isBarrier(value: unknown): value is GlassBarrier {
  if (!value || typeof value !== 'object') return false
  const item = value as GlassBarrier
  return typeof item.id === 'string' && item.id.length > 0
    && (item.kind === 'wall' || item.kind === 'door')
    && isPoint2(item.p0) && isPoint2(item.p1)
    && Number.isFinite(item.z_min) && Number.isFinite(item.z_max) && item.z_min < item.z_max
}

export async function fetchGlassBarriers(name: string, signal?: AbortSignal): Promise<GlassBarrierMap> {
  const response = await dashboardFetch(endpoint(name), { signal, cache: 'no-store' })
  if (response.status === 404) {
    return { map_id: name, content_epoch: 0, frame_id: 'map', barriers: [] }
  }
  const data = await responseData(response)
  if (data.map_id !== name || !Number.isSafeInteger(data.content_epoch) || data.content_epoch <= 0
    || typeof data.frame_id !== 'string' || !data.frame_id || !Array.isArray(data.barriers)
    || !data.barriers.every(isBarrier)) {
    throw new Error('玻璃隔断数据异常，请刷新地图。')
  }
  return data
}

export async function putGlassBarrier(name: string, epoch: number, barrier: GlassBarrier): Promise<GlassBarrierMap> {
  invalidateCoalesced('mapList')
  try {
    return await responseData(await dashboardFetch(endpoint(name), {
      method: 'PUT',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ expected_content_epoch: epoch, barrier }),
    }))
  } finally {
    invalidateCoalesced('mapList')
  }
}

export async function deleteGlassBarrier(name: string, epoch: number, id: string): Promise<GlassBarrierMap> {
  invalidateCoalesced('mapList')
  try {
    return await responseData(await dashboardFetch(
      `${endpoint(name)}/${encodeURIComponent(id)}?expected_content_epoch=${epoch}`,
      { method: 'DELETE' },
    ))
  } finally {
    invalidateCoalesced('mapList')
  }
}
