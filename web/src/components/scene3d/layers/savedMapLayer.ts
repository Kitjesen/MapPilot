import * as THREE from 'three'
import type { MapSceneEvent, MapSceneLayer } from '../../../types'
import { DEFAULT_POINT_SIZE, pointSizeToWorld } from './liveCloudLayer.ts'
import { cloudColorRange, cloudColorRangeAt, writeCloudHeightColor } from '../../../services/cloudHeightColor.ts'
import { CHUNK_POINT_BYTES, CHUNK_POINT_FLOATS } from '../../../services/mapPreview.ts'

export const SAVED_MAP_Z_FLOOR = Number.NEGATIVE_INFINITY
export const SAVED_MAP_Z_CEIL = Number.POSITIVE_INFINITY

const IS_LITTLE_ENDIAN = new Uint8Array(new Uint16Array([1]).buffer)[0] === 1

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
  const semanticLabels = semantic?.labels ?? null
  const heightRange = semanticLabels ? null : cloudColorRange(savedMapFlat)
  const positions = new Float32Array(totalTriples * 3)
  const colors = (semanticLabels || heightRange) ? new Float32Array(totalTriples * 3) : null
  const len = savedMapFlat.length
  const isFloat32 = savedMapFlat instanceof Float32Array
  let length = 0

  if (semanticLabels && colors) {
    const palette = semantic?.palette
    const labelColorCache = new Map<number, readonly [number, number, number]>()
    for (let i = 0; i + 2 < len; i += 3) {
      const wx = savedMapFlat[i]
      const wy = savedMapFlat[i + 1]
      const wz = savedMapFlat[i + 2]
      if (isFloat32 ? !Number.isFinite(wx + wy + wz) : (!Number.isFinite(wx) || !Number.isFinite(wy) || !Number.isFinite(wz))) continue
      if (wz < zFloor || wz > zCeil) continue
      positions[length] = wx
      positions[length + 1] = wz
      positions[length + 2] = 0 - wy
      const label = semanticLabels[i / 3] ?? 0
      let rgb = labelColorCache.get(label)
      if (!rgb) {
        rgb = parseHexColor(palette?.[String(label)]?.color) ?? fallbackLabelColor(label)
        labelColorCache.set(label, rgb)
      }
      colors[length] = rgb[0]
      colors[length + 1] = rgb[1]
      colors[length + 2] = rgb[2]
      length += 3
    }
  } else if (heightRange && colors) {
    const hMin = heightRange.min
    const hMax = heightRange.max
    if (isFloat32) {
      const src = savedMapFlat
      for (let i = 0; i + 2 < len; i += 3) {
        const wx = src[i]
        const wy = src[i + 1]
        const wz = src[i + 2]
        if (!Number.isFinite(wx + wy + wz)) continue
        if (wz < zFloor || wz > zCeil) continue
        // Inline LingTu (x, y, z) -> Three.js (x, z, -y) without tuple allocations.
        positions[length] = wx
        positions[length + 1] = wz
        positions[length + 2] = 0 - wy
        writeCloudHeightColor(wz, colors, length, hMin, hMax)
        length += 3
      }
    } else {
      for (let i = 0; i + 2 < len; i += 3) {
        const wx = savedMapFlat[i]
        const wy = savedMapFlat[i + 1]
        const wz = savedMapFlat[i + 2]
        if (!Number.isFinite(wx) || !Number.isFinite(wy) || !Number.isFinite(wz)) continue
        if (wz < zFloor || wz > zCeil) continue
        positions[length] = wx
        positions[length + 1] = wz
        positions[length + 2] = 0 - wy
        writeCloudHeightColor(wz, colors, length, hMin, hMax)
        length += 3
      }
    }
  } else {
    for (let i = 0; i + 2 < len; i += 3) {
      const wx = savedMapFlat[i]
      const wy = savedMapFlat[i + 1]
      const wz = savedMapFlat[i + 2]
      if (isFloat32 ? !Number.isFinite(wx + wy + wz) : (!Number.isFinite(wx) || !Number.isFinite(wy) || !Number.isFinite(wz))) continue
      if (wz < zFloor || wz > zCeil) continue
      positions[length] = wx
      positions[length + 1] = wz
      positions[length + 2] = 0 - wy
      length += 3
    }
  }

  if (length === 0) return null
  return {
    positions: length === positions.length ? positions : positions.subarray(0, length),
    colors: colors ? (length === colors.length ? colors : colors.subarray(0, length)) : null,
  }
}

function createPointsFromBuffers(buffers: SavedMapBuffers, pointSize: number): THREE.Points {
  const vertexColors = buffers.colors !== null
  const geo = new THREE.BufferGeometry()
  geo.setAttribute('position', new THREE.BufferAttribute(buffers.positions, 3))
  if (buffers.colors) geo.setAttribute('color', new THREE.BufferAttribute(buffers.colors, 3))
  const mat = new THREE.PointsMaterial({
    size: pointSizeToWorld(pointSize) * 1.5,
    color: vertexColors ? 0xffffff : 0x7896af,
    vertexColors,
    sizeAttenuation: true,
    opacity: 0.96,
    transparent: false,
    depthWrite: true,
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

/** Build a Three.js Points layer directly from packed little-endian <4f [x, y, z, intensity] chunk bytes. */
export function createSavedMapLayerFromChunks(
  buffer: ArrayBuffer,
  zFloor = SAVED_MAP_Z_FLOOR,
  zCeil = SAVED_MAP_Z_CEIL,
  pointSize = DEFAULT_POINT_SIZE,
): THREE.Points | null {
  const total = Math.floor(buffer.byteLength / CHUNK_POINT_BYTES)
  if (total <= 0) return null

  const positions = new Float32Array(total * 3)
  let out = 0

  if (IS_LITTLE_ENDIAN) {
    const src = new Float32Array(buffer, 0, total * CHUNK_POINT_FLOATS)
    const srcLen = src.length
    for (let i = 0; i < srcLen; i += CHUNK_POINT_FLOATS) {
      const wx = src[i]
      const wy = src[i + 1]
      const wz = src[i + 2]
      if (!Number.isFinite(wx + wy + wz)) continue
      if (wz < zFloor || wz > zCeil) continue
      positions[out] = wx
      positions[out + 1] = wz
      positions[out + 2] = 0 - wy
      out += 3
    }
  } else {
    const view = new DataView(buffer)
    for (let i = 0; i < total; i++) {
      const offset = i * CHUNK_POINT_BYTES
      const wx = view.getFloat32(offset, true)
      const wy = view.getFloat32(offset + 4, true)
      const wz = view.getFloat32(offset + 8, true)
      if (!Number.isFinite(wx + wy + wz)) continue
      if (wz < zFloor || wz > zCeil) continue
      positions[out] = wx
      positions[out + 1] = wz
      positions[out + 2] = 0 - wy
      out += 3
    }
  }
  if (out === 0) return null

  const packedPositions = out === positions.length ? positions : positions.subarray(0, out)
  // Three.js Y (offset +1) stores the original map Z height.
  const heightRange = cloudColorRangeAt(packedPositions, 3, 1)
  let packedColors: Float32Array | null = null
  if (heightRange) {
    const colors = new Float32Array(out)
    const hMin = heightRange.min
    const hMax = heightRange.max
    for (let off = 0; off < out; off += 3) {
      writeCloudHeightColor(positions[off + 1], colors, off, hMin, hMax)
    }
    packedColors = colors
  }
  return createPointsFromBuffers({ positions: packedPositions, colors: packedColors }, pointSize)
}

/** Update an existing saved-map Points layer by swapping BufferGeometry so WebGL deletes retired VBOs. */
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

  const nextGeo = new THREE.BufferGeometry()
  nextGeo.setAttribute('position', new THREE.BufferAttribute(buffers.positions, 3))
  if (buffers.colors) nextGeo.setAttribute('color', new THREE.BufferAttribute(buffers.colors, 3))
  const oldGeo = points.geometry
  points.geometry = nextGeo
  oldGeo.dispose()
  const vertexColors = buffers.colors !== null
  if (!Array.isArray(points.material)) {
    const mat = points.material as THREE.PointsMaterial
    if (mat.vertexColors !== vertexColors) {
      mat.vertexColors = vertexColors
      mat.color.setHex(vertexColors ? 0xffffff : 0x7896af)
      mat.needsUpdate = true
    }
  }
  return true
}

export function updateSavedMapPointSize(points: THREE.Points | null, pointSize: number): void {
  if (!points || Array.isArray(points.material)) return
  const material = points.material as THREE.PointsMaterial
  material.size = pointSizeToWorld(pointSize) * 1.5
}
