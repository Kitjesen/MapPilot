import { dashboardFetch } from './observationMode.ts'

export type SceneCoordinateFrame = 'gltf_yup' | 'lingtu_zup'

export interface MapSceneAssets {
  schema_version: number
  ok: boolean
  name: string
  has_mesh: boolean
  has_splat: boolean
  has_pcd: boolean
  mesh_url: string | null
  splat_url: string | null
  mesh_size_bytes: number
  splat_size_bytes: number
  coordinate_frame: SceneCoordinateFrame
  manifest: Record<string, unknown> | null
}

function isObject(value: unknown): value is Record<string, unknown> {
  return typeof value === 'object' && value !== null && !Array.isArray(value)
}

export function parseMapSceneAssets(raw: unknown): MapSceneAssets | null {
  if (!isObject(raw)) return null
  if (raw.ok !== true || typeof raw.name !== 'string' || !raw.name) return null
  const frame: SceneCoordinateFrame = raw.coordinate_frame === 'lingtu_zup' ? 'lingtu_zup' : 'gltf_yup'
  return {
    schema_version: typeof raw.schema_version === 'number' ? raw.schema_version : 1,
    ok: true,
    name: raw.name,
    has_mesh: raw.has_mesh === true,
    has_splat: raw.has_splat === true,
    has_pcd: raw.has_pcd === true,
    mesh_url: typeof raw.mesh_url === 'string' && raw.mesh_url ? raw.mesh_url : null,
    splat_url: typeof raw.splat_url === 'string' && raw.splat_url ? raw.splat_url : null,
    mesh_size_bytes: typeof raw.mesh_size_bytes === 'number' ? raw.mesh_size_bytes : 0,
    splat_size_bytes: typeof raw.splat_size_bytes === 'number' ? raw.splat_size_bytes : 0,
    coordinate_frame: frame,
    manifest: isObject(raw.manifest) ? raw.manifest : null,
  }
}

let sceneAssetsRouteUnavailable = false

export async function fetchMapSceneAssets(
  mapName: string,
  signal?: AbortSignal,
): Promise<MapSceneAssets | null> {
  if (sceneAssetsRouteUnavailable) return null
  const res = await dashboardFetch(
    `/api/v1/maps/${encodeURIComponent(mapName)}/scene-assets`,
    { signal },
  )
  if (!res.ok) {
    if (res.status === 404) {
      const text = await res.text().catch(() => '')
      if (/route not found/i.test(text)) sceneAssetsRouteUnavailable = true
    }
    return null
  }
  return parseMapSceneAssets(await res.json())
}

export async function buildMapSceneStructure(mapName: string): Promise<MapSceneAssets> {
  const res = await dashboardFetch(
    `/api/v1/maps/${encodeURIComponent(mapName)}/scene/build-structure`,
    { method: 'POST' },
  )
  const payload = await res.json().catch(() => null)
  if (!res.ok) {
    const detail = isObject(payload) && isObject(payload.detail) ? payload.detail.message : null
    throw new Error(typeof detail === 'string' && detail ? detail : `HTTP ${res.status}`)
  }
  const parsed = parseMapSceneAssets(payload)
  if (!parsed) throw new Error('Invalid scene assets payload')
  return parsed
}
