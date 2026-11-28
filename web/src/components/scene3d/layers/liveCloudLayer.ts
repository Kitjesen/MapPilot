import * as THREE from 'three'

import type { BinaryCloud } from '../../../hooks/useBinaryCloud'
import { writeCloudHeightColor } from '../../../services/cloudHeightColor.ts'

const MIN_CONTROL_POINT_SIZE = 0.02
const MAX_CONTROL_POINT_SIZE = 0.4
const MIN_WORLD_POINT_SIZE = 0.004
const MAX_WORLD_POINT_SIZE = 0.05
export const DEFAULT_POINT_SIZE = 0.32

export interface LiveCloudLayerOptions {
  color?: number
  opacity?: number
  pointSizeScale?: number
  renderOrder?: number
  vertexColors?: boolean
  heightColors?: boolean
}

function updateHeightColors(geometry: THREE.BufferGeometry, count: number): void {
  const positions = geometry.getAttribute('position')
  const posArr = positions.array as Float32Array
  let colors = geometry.getAttribute('color') as THREE.BufferAttribute | undefined
  if (!colors || colors.name !== 'map-height' || colors.count < count) {
    colors = new THREE.BufferAttribute(new Float32Array(positions.count * 3), 3)
    colors.name = 'map-height'
    geometry.setAttribute('color', colors)
  }
  // Three Y is map Z. Reuse the display buffer; preserve incoming sensor RGB.
  const out = colors.array as Float32Array
  for (let i = 0; i < count; i++) {
    const off = i * 3
    writeCloudHeightColor(posArr[off + 1], out, off)
  }
  if (typeof colors.clearUpdateRanges === 'function') {
    colors.clearUpdateRanges()
    colors.addUpdateRange(0, count * 3)
  }
  colors.needsUpdate = true
}

export function pointSizeToWorld(pointSize: number): number {
  const safePointSize = Number.isFinite(pointSize) ? pointSize : DEFAULT_POINT_SIZE
  const clamped = Math.max(MIN_CONTROL_POINT_SIZE, Math.min(MAX_CONTROL_POINT_SIZE, safePointSize))
  const normalized = (clamped - MIN_CONTROL_POINT_SIZE) / (MAX_CONTROL_POINT_SIZE - MIN_CONTROL_POINT_SIZE)
  return MIN_WORLD_POINT_SIZE + normalized * (MAX_WORLD_POINT_SIZE - MIN_WORLD_POINT_SIZE)
}

export function createLiveCloudLayer(
  cloud: BinaryCloud,
  pointSize: number,
  options: LiveCloudLayerOptions = {},
): THREE.Points | null {
  const count = Math.min(cloud.count, Math.floor(cloud.positions.length / 3))
  if (count <= 0) return null

  const positionData = cloud.positions.length === count * 3
    ? cloud.positions
    : cloud.positions.subarray(0, count * 3)
  const colorData = cloud.colors.length >= count * 3
    ? cloud.colors.subarray(0, count * 3)
    : null
  const useVertexColors = options.heightColors || (options.vertexColors ?? Boolean(colorData))

  const geometry = new THREE.BufferGeometry()
  geometry.setAttribute('position', new THREE.BufferAttribute(positionData, 3))
  if (options.heightColors) updateHeightColors(geometry, count)
  else if (colorData && useVertexColors) geometry.setAttribute('color', new THREE.BufferAttribute(colorData, 3))

  const material = new THREE.PointsMaterial({
    size: pointSizeToWorld(pointSize) * (options.pointSizeScale ?? 1),
    sizeAttenuation: true,
    vertexColors: useVertexColors,
    color: options.color ?? 0x54f4ff,
    transparent: false,
    opacity: options.opacity ?? 0.96,
    depthWrite: true,
  })
  material.onBeforeCompile = shader => {
    // Keep distant points visible while keeping zoomed-in surfaces crisp.
    shader.vertexShader = shader.vertexShader.replace(
      '#include <logdepthbuf_vertex>',
      'gl_PointSize = clamp(gl_PointSize, 2.2, 8.0);\n#include <logdepthbuf_vertex>',
    )
    shader.fragmentShader = shader.fragmentShader.replace(
      '#include <clipping_planes_fragment>',
      '#include <clipping_planes_fragment>\nif (distance(gl_PointCoord, vec2(0.5)) > 0.5) discard;',
    )
  }

  const points = new THREE.Points(geometry, material)
  points.frustumCulled = false
  points.renderOrder = options.renderOrder ?? 8
  return points
}

function updateBufferAttribute(
  geometry: THREE.BufferGeometry,
  name: string,
  data: Float32Array,
): void {
  const required = data.length
  const current = geometry.getAttribute(name) as THREE.BufferAttribute | undefined
  if (current && current.array instanceof Float32Array && current.array.length >= required) {
    current.array.set(data, 0)
    if (typeof current.clearUpdateRanges === 'function') {
      current.clearUpdateRanges()
      current.addUpdateRange(0, required)
    }
    current.needsUpdate = true
    return
  }
  const vertices = Math.ceil(required / 3)
  let capacityVertices = 4096
  while (capacityVertices < vertices) capacityVertices = Math.ceil(capacityVertices * 1.5)
  const next = new Float32Array(capacityVertices * 3)
  next.set(data, 0)
  const attr = new THREE.BufferAttribute(next, 3)
  if (typeof attr.clearUpdateRanges === 'function') {
    attr.clearUpdateRanges()
    attr.addUpdateRange(0, required)
  }
  geometry.setAttribute(name, attr)
}

export function upsertLiveCloudLayer(
  scene: THREE.Scene,
  current: THREE.Points | null,
  cloud: BinaryCloud,
  pointSize: number,
  options: LiveCloudLayerOptions = {},
): THREE.Points | null {
  const count = Math.min(cloud.count, Math.floor(cloud.positions.length / 3))
  if (count <= 0) {
    if (current) current.visible = false
    return current
  }

  const positionData = cloud.positions.length === count * 3
    ? cloud.positions
    : cloud.positions.subarray(0, count * 3)
  const colorData = cloud.colors.length >= count * 3
    ? cloud.colors.subarray(0, count * 3)
    : null
  const useVertexColors = options.heightColors || (options.vertexColors ?? Boolean(colorData))

  if (!current) {
    const created = createLiveCloudLayer(cloud, pointSize, options)
    if (created) {
      if (cloud.seq > 0) {
        created.userData._liveCloudCache = {
          seq: cloud.seq,
          positions: cloud.positions,
          colors: cloud.colors,
          count,
          heightColors: Boolean(options.heightColors),
          useVertexColors,
        }
      }
      scene.add(created)
    }
    return created
  }

  current.visible = true
  current.renderOrder = options.renderOrder ?? current.renderOrder
  const cache = current.userData._liveCloudCache as {
    seq: number
    positions: Float32Array
    colors: Float32Array
    count: number
    heightColors: boolean
    useVertexColors: boolean
  } | undefined
  // Skip copying 140k+ vertices and recomputing height colors when only material props (e.g. pointSize) changed.
  const sameGeometry = Boolean(
    cache
    && cloud.seq > 0
    && cache.seq === cloud.seq
    && cache.positions === cloud.positions
    && cache.colors === cloud.colors
    && cache.count === count
    && cache.heightColors === Boolean(options.heightColors)
    && cache.useVertexColors === useVertexColors,
  )
  if (!sameGeometry) {
    updateBufferAttribute(current.geometry, 'position', positionData)
    current.geometry.boundingSphere = null
    if (options.heightColors) updateHeightColors(current.geometry, count)
    else if (colorData && useVertexColors) updateBufferAttribute(current.geometry, 'color', colorData)
    else current.geometry.deleteAttribute('color')
    current.geometry.setDrawRange(0, count)
    current.userData._liveCloudCache = cloud.seq > 0
      ? {
          seq: cloud.seq,
          positions: cloud.positions,
          colors: cloud.colors,
          count,
          heightColors: Boolean(options.heightColors),
          useVertexColors,
        }
      : undefined
  }

  const material = current.material
  const size = pointSizeToWorld(pointSize) * (options.pointSizeScale ?? 1)
  if (!Array.isArray(material)) {
    const pointsMaterial = material as THREE.PointsMaterial
    if (pointsMaterial.size !== size) pointsMaterial.size = size
    const opacity = options.opacity ?? pointsMaterial.opacity
    if (pointsMaterial.opacity !== opacity) pointsMaterial.opacity = opacity
    if (options.color !== undefined && pointsMaterial.color.getHex() !== options.color) {
      pointsMaterial.color.set(options.color)
    }
    if (pointsMaterial.vertexColors !== useVertexColors) {
      pointsMaterial.vertexColors = useVertexColors
      pointsMaterial.needsUpdate = true
    }
  }
  return current
}

export function disposeLiveCloudLayer(scene: THREE.Scene, points: THREE.Points | null) {
  if (!points) return
  scene.remove(points)
  points.geometry.dispose()
  const material = points.material
  if (Array.isArray(material)) material.forEach(m => m.dispose())
  else material.dispose()
}
