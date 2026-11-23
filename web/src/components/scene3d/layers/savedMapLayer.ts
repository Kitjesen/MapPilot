import * as THREE from 'three'
import type { MapSceneEvent, MapSceneLayer } from '../../../types'
import { DEFAULT_POINT_SIZE, pointSizeToWorld } from './liveCloudLayer.ts'
import { cloudColorRange, writeCloudHeightColor } from '../../../services/cloudHeightColor.ts'
import { CHUNK_POINT_BYTES } from '../../../services/mapPreview.ts'

export const SAVED_MAP_Z_FLOOR = Number.NEGATIVE_INFINITY
export const SAVED_MAP_Z_CEIL = Number.POSITIVE_INFINITY

function parseHexColor(value: unknown): [number, number, number] | null {
  if (typeof value !== 'string') return null
  const raw = value.startsWith('#') ? value.slice(1) : value
  if (!/^[0-9a-fA-F]{6}$/.test(raw)) return null
  return [
    Number.parseInt(raw.slice(0, 2), 16) / 255,
    Number.parseInt(raw.slice(2, 4), 16) / 255,
    Number.parseInt(raw.slice(4, 6), 16) / 255,
  ]
}

function fallbackLabelColor(label: number): [number, number, number] {
  const hue = ((label * 47) % 360) / 360
  const x = (1 - Math.abs((hue * 6) % 2 - 1)) * 0.75
  if (hue < 1 / 6) return [0.75, x, 0.18]
  if (hue < 2 / 6) return [x, 0.75, 0.18]
  if (hue < 3 / 6) return [0.18, 0.75, x]
  if (hue < 4 / 6) return [0.18, x, 0.75]
  if (hue < 5 / 6) return [x, 0.18, 0.75]
  return [0.75, 0.18, x]
}

function semanticPointLayer(mapScene: MapSceneEvent | null | undefined, pointCount: number): MapSceneLayer | null {
  const layers = mapScene?.layers ?? []
  for (const layer of layers) {
    const layerType = String(layer.type ?? layer.layer_type ?? '')
    if (layerType !== 'pointcloud') continue
    if (!Array.isArray(layer.labels) || layer.labels.length !== pointCount) continue
    return layer
  }
  return null
}

interface SavedMapBuffers {
  positions: Float32Array
  colors: Float32Array | null
}

function buildSavedMapBuffers(
  savedMapFlat: ArrayLike<number> | undefined,
  zFloor: number,
  zCeil: number,
  mapScene?: MapSceneEvent | null,
  colorMode: 'height' | 'semantic' = 'height',
): SavedMapBuffers | null {
  if (!savedMapFlat || savedMapFlat.length < 3) return null

  const totalTriples = Math.floor(savedMapFlat.length / 3)
  const semantic = colorMode === 'semantic' ? semanticPointLayer(mapScene, totalTriples) : null
  const positions = new Float32Array(totalTriples * 3)
  const colors = new Float32Array(totalTriples * 3)
  const heightRange = cloudColorRange(savedMapFlat)
  let length = 0

  for (let i = 0; i + 2 < savedMapFlat.length; i += 3) {
    const wx = savedMapFlat[i]
    const wy = savedMapFlat[i + 1]
    const wz = savedMapFlat[i + 2]
    if (!Number.isFinite(wx) || !Number.isFinite(wy) || !Number.isFinite(wz)) continue
    if (wz < zFloor || wz > zCeil) continue
    // Inline LingTu (x, y, z) -> Three.js (x, z, -y) to avoid per-point tuple allocation.
    positions[length] = wx
    positions[length + 1] = wz
    positions[length + 2] = wy === 0 ? 0 : -wy
    if (semantic?.labels) {
      const label = semantic.labels[Math.floor(i / 3)] ?? 0
      const paletteColor = parseHexColor(semantic.palette?.[String(label)]?.color)
      colors.set(paletteColor ?? fallbackLabelColor(label), length)
    } else if (heightRange) {
      writeCloudHeightColor(wz, colors, length, heightRange.min, heightRange.max)
    }
    length += 3
  }
  if (length === 0) return null
  const vertexColors = Boolean(semantic || heightRange)
  return {
    positions: length === positions.length ? positions : positions.subarray(0, length),
    colors: vertexColors ? (length === colors.length ? colors : colors.subarray(0, length)) : null,
  }
}

function createPointsFromBuffers(buffers: SavedMapBuffers, pointSize: number): THREE.Points {
  const vertexColors = buffers.colors !== null
  const geo = new THREE.BufferGeometry()
  geo.setAttribute('position', new THREE.BufferAttribute(buffers.positions, 3))
  if (buffers.colors) geo.setAttribute('color', new THREE.BufferAttribute(buffers.colors, 3))
  const mat = new THREE.PointsMaterial({
    size: pointSizeToWorld(pointSize) * 2,
    color: vertexColors ? 0xffffff : 0x7896af,
    vertexColors,
    sizeAttenuation: true,
    opacity: 0.95,
    transparent: true,
    depthWrite: false,
    toneMapped: false,
  })
  return new THREE.Points(geo, mat)
}

export function createSavedMapLayer(
  savedMapFlat: ArrayLike<number> | undefined,
  zFloor: number,
  zCeil: number,
  mapScene?: MapSceneEvent | null,
  pointSize = DEFAULT_POINT_SIZE,
  colorMode: 'height' | 'semantic' = 'height',
): THREE.Points | null {
  const buffers = buildSavedMapBuffers(savedMapFlat, zFloor, zCeil, mapScene, colorMode)
  return buffers ? createPointsFromBuffers(buffers, pointSize) : null
}

function heightRangeFromZValues(zValues: Float32Array, count: number): { min: number; max: number } | null {
  if (count <= 0) return null
  const step = Math.max(1, Math.ceil(count / 65536))
  const heights: number[] = []
  for (let i = 0; i < count; i += step) {
    heights.push(zValues[i])
  }
  heights.sort((a, b) => a - b)
  return {
    min: heights[Math.floor((heights.length - 1) * 0.02)],
    max: heights[Math.ceil((heights.length - 1) * 0.98)],
  }
}

/** Build a Three.js Points layer directly from packed little-endian <4f [x, y, z, intensity] chunk bytes. */
export function createSavedMapLayerFromChunks(
  buffer: ArrayBuffer,
  zFloor = SAVED_MAP_Z_FLOOR,
  zCeil = SAVED_MAP_Z_CEIL,
  pointSize = DEFAULT_POINT_SIZE,
): THREE.Points | null {
  const total = Math.floor(buffer.byteLength / CHUNK_POINT_BYTES)
  if (total <= 0) return null

  const view = new DataView(buffer)
  const positions = new Float32Array(total * 3)
  const zValues = new Float32Array(total)
  let count = 0
  for (let i = 0; i < total; i++) {
    const offset = i * CHUNK_POINT_BYTES
    const wx = view.getFloat32(offset, true)
    const wy = view.getFloat32(offset + 4, true)
    const wz = view.getFloat32(offset + 8, true)
    if (!Number.isFinite(wx) || !Number.isFinite(wy) || !Number.isFinite(wz)) continue
    if (wz < zFloor || wz > zCeil) continue
    const idx = count * 3
    positions[idx] = wx
    positions[idx + 1] = wz
    positions[idx + 2] = wy === 0 ? 0 : -wy
    zValues[count++] = wz
  }
  if (count === 0) return null

  const packedPositions = count === total ? positions : positions.subarray(0, count * 3)
  const heightRange = heightRangeFromZValues(zValues, count)
  let packedColors: Float32Array | null = null
  if (heightRange) {
    const colors = new Float32Array(count * 3)
    for (let i = 0; i < count; i++) {
      writeCloudHeightColor(zValues[i], colors, i * 3, heightRange.min, heightRange.max)
    }
    packedColors = colors
  }
  return createPointsFromBuffers({ positions: packedPositions, colors: packedColors }, pointSize)
}

/** Update an existing saved-map Points layer in place so streamed chunk refreshes preserve GPU material state. */
export function updateSavedMapLayer(
  points: THREE.Points,
  savedMapFlat: ArrayLike<number> | undefined,
  zFloor = SAVED_MAP_Z_FLOOR,
  zCeil = SAVED_MAP_Z_CEIL,
  mapScene?: MapSceneEvent | null,
  colorMode: 'height' | 'semantic' = 'height',
): boolean {
  const buffers = buildSavedMapBuffers(savedMapFlat, zFloor, zCeil, mapScene, colorMode)
  if (!buffers) return false

  const geo = points.geometry
  geo.setAttribute('position', new THREE.BufferAttribute(buffers.positions, 3))
  if (buffers.colors) geo.setAttribute('color', new THREE.BufferAttribute(buffers.colors, 3))
  else geo.deleteAttribute('color')
  geo.boundingBox = null
  geo.boundingSphere = null
  return true
}

export function updateSavedMapPointSize(points: THREE.Points | null, pointSize: number): void {
  if (!points || Array.isArray(points.material)) return
  const material = points.material as THREE.PointsMaterial
  material.size = pointSizeToWorld(pointSize) * 2
}
