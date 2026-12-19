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
  transparent?: boolean
  depthWrite?: boolean
}

function writeHeightColorArray(posArr: Float32Array, out: Float32Array, count: number): void {
  // Three Y is map Z. Reuse the display buffer; preserve incoming sensor RGB.
  for (let i = 0; i < count; i++) {
    const off = i * 3
    writeCloudHeightColor(posArr[off + 1], out, off)
  }
}

function nextVertexCapacity(vertices: number): number {
  let capacity = 4096
  while (capacity < vertices) capacity = Math.ceil(capacity * 1.5)
  return capacity
}

function updateAttributeInPlace(attr: THREE.BufferAttribute, data: Float32Array): void {
  ;(attr.array as Float32Array).set(data, 0)
  if (typeof attr.clearUpdateRanges === 'function') {
    attr.clearUpdateRanges()
    attr.addUpdateRange(0, data.length)
  }
  attr.needsUpdate = true
}

function buildLiveCloudGeometry(
  positionData: Float32Array,
  colorData: Float32Array | null,
  count: number,
  heightColors: boolean,
  useVertexColors: boolean,
  growCapacity: boolean,
): THREE.BufferGeometry {
  const geometry = new THREE.BufferGeometry()
  const capacity = growCapacity ? nextVertexCapacity(count) : count
  const posBuffer = growCapacity ? new Float32Array(capacity * 3) : positionData
  if (growCapacity) posBuffer.set(positionData, 0)
  const posAttr = new THREE.BufferAttribute(posBuffer, 3)
  if (growCapacity && typeof posAttr.clearUpdateRanges === 'function') {
    posAttr.clearUpdateRanges()
    posAttr.addUpdateRange(0, positionData.length)
  }
  geometry.setAttribute('position', posAttr)

  if (heightColors) {
    const colorBuffer = new Float32Array(capacity * 3)
    writeHeightColorArray(posBuffer, colorBuffer, count)
    const colorAttr = new THREE.BufferAttribute(colorBuffer, 3)
    colorAttr.name = 'map-height'
    if (growCapacity && typeof colorAttr.clearUpdateRanges === 'function') {
      colorAttr.clearUpdateRanges()
      colorAttr.addUpdateRange(0, count * 3)
    }
    geometry.setAttribute('color', colorAttr)
  } else if (colorData && useVertexColors) {
    const colorBuffer = growCapacity ? new Float32Array(capacity * 3) : colorData
    if (growCapacity) colorBuffer.set(colorData, 0)
    const colorAttr = new THREE.BufferAttribute(colorBuffer, 3)
    if (growCapacity && typeof colorAttr.clearUpdateRanges === 'function') {
      colorAttr.clearUpdateRanges()
      colorAttr.addUpdateRange(0, colorData.length)
    }
    geometry.setAttribute('color', colorAttr)
  }
  geometry.setDrawRange(0, count)
  return geometry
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

  const geometry = buildLiveCloudGeometry(
    positionData,
    colorData,
    count,
    Boolean(options.heightColors),
    useVertexColors,
    false,
  )

  const transparent = options.transparent ?? false
  const material = new THREE.PointsMaterial({
    size: pointSizeToWorld(pointSize) * (options.pointSizeScale ?? 1),
    sizeAttenuation: true,
    vertexColors: useVertexColors,
    color: options.color ?? 0x54f4ff,
    transparent,
    opacity: options.opacity ?? 0.96,
    depthWrite: options.depthWrite ?? !transparent,
  })
  material.customProgramCacheKey = () => 'live-cloud-disc-v1'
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

function canReuseLiveCloudGeometry(
  geometry: THREE.BufferGeometry,
  requiredFloats: number,
  count: number,
  heightColors: boolean,
  hasVertexColors: boolean,
): boolean {
  const pos = geometry.getAttribute('position') as THREE.BufferAttribute | undefined
  if (!pos || !(pos.array instanceof Float32Array) || pos.array.length < requiredFloats) return false
  const color = geometry.getAttribute('color') as THREE.BufferAttribute | undefined
  if (heightColors) {
    return Boolean(color && color.name === 'map-height' && color.array instanceof Float32Array && color.count >= count)
  }
  if (hasVertexColors) {
    return Boolean(color && color.name !== 'map-height' && color.array instanceof Float32Array && color.array.length >= requiredFloats)
  }
  return !color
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
    const heightColors = Boolean(options.heightColors)
    const hasVertexColors = Boolean(colorData && useVertexColors)
    if (canReuseLiveCloudGeometry(current.geometry, positionData.length, count, heightColors, hasVertexColors)) {
      const posAttr = current.geometry.getAttribute('position') as THREE.BufferAttribute
      updateAttributeInPlace(posAttr, positionData)
      current.geometry.boundingSphere = null
      if (heightColors) {
        const colorAttr = current.geometry.getAttribute('color') as THREE.BufferAttribute
        writeHeightColorArray(posAttr.array as Float32Array, colorAttr.array as Float32Array, count)
        if (typeof colorAttr.clearUpdateRanges === 'function') {
          colorAttr.clearUpdateRanges()
          colorAttr.addUpdateRange(0, count * 3)
        }
        colorAttr.needsUpdate = true
      } else if (hasVertexColors && colorData) {
        updateAttributeInPlace(current.geometry.getAttribute('color') as THREE.BufferAttribute, colorData)
      }
      current.geometry.setDrawRange(0, count)
    } else {
      // Swap to a fresh BufferGeometry and dispose the old one so WebGL deletes retired VBOs.
      const existingPos = current.geometry.getAttribute('position') as THREE.BufferAttribute | undefined
      const needsGrow = !existingPos || !(existingPos.array instanceof Float32Array) || existingPos.array.length < positionData.length
      const nextGeometry = buildLiveCloudGeometry(positionData, colorData, count, heightColors, useVertexColors, needsGrow)
      const oldGeometry = current.geometry
      current.geometry = nextGeometry
      oldGeometry.dispose()
    }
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
    if (options.transparent !== undefined && pointsMaterial.transparent !== options.transparent) {
      pointsMaterial.transparent = options.transparent
      pointsMaterial.needsUpdate = true
    }
    if (options.depthWrite !== undefined && pointsMaterial.depthWrite !== options.depthWrite) {
      pointsMaterial.depthWrite = options.depthWrite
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
