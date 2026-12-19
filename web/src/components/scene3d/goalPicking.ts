import * as THREE from 'three'
import { cloudPointIsVisible } from './layers/layerUtils.ts'
import { computeFloorExplodeOffset } from './layers/floorExplode.ts'

export type GoalPickMode = 'plane' | 'surface'

export interface MapFloorLevel {
  index: number
  label: string
  z: number
  minZ: number
  maxZ: number
}

export interface PickNavigationOptions {
  camera?: THREE.Camera | null
  viewportHeight?: number
  structuralMeshes?: readonly THREE.Object3D[]
  mapFloors?: readonly MapFloorLevel[]
  explodeGap?: number
  outSurfaceNormal?: THREE.Vector3
  allowVerticalFallback?: boolean
}

const SPATIAL_INDEX_MIN_POINTS = 128
const SPATIAL_CELL_SIZE = 0.6
const MAX_FLOOR_BINS = 2048
const MAX_QUANTILE_SAMPLES = 60_000

interface SpatialCell {
  minY: number
  maxY: number
  indices: number[]
}

interface SpatialCloudIndex {
  version: number
  drawStart: number
  drawCount: number
  cellSize: number
  minX: number
  maxX: number
  minY: number
  maxY: number
  minZ: number
  maxZ: number
  cells: Map<number, SpatialCell>
}

const spatialIndexCache = new WeakMap<THREE.BufferGeometry, SpatialCloudIndex>()

function cellHash(ix: number, iz: number): number {
  return (ix + 32768) * 65536 + (iz + 32768)
}

function getSpatialIndex(points: THREE.Points): SpatialCloudIndex | null {
  const posAttr = points.geometry.getAttribute('position') as THREE.BufferAttribute | undefined
  if (!posAttr) return null
  const { start, count } = points.geometry.drawRange
  const end = Math.min(posAttr.count, start + count)
  const effectiveCount = end - start
  if (effectiveCount < SPATIAL_INDEX_MIN_POINTS) return null

  const cached = spatialIndexCache.get(points.geometry)
  if (
    cached
    && cached.version === posAttr.version
    && cached.drawStart === start
    && cached.drawCount === effectiveCount
  ) {
    return cached
  }

  const cells = new Map<number, SpatialCell>()
  let minX = Infinity, maxX = -Infinity
  let minY = Infinity, maxY = -Infinity
  let minZ = Infinity, maxZ = -Infinity
  const invCell = 1 / SPATIAL_CELL_SIZE
  const arr = posAttr.array as Float32Array | number[]

  for (let idx = start; idx < end; idx++) {
    const off = idx * 3
    const x = arr[off]
    const y = arr[off + 1]
    const z = arr[off + 2]
    if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) continue
    if (x < minX) minX = x
    if (x > maxX) maxX = x
    if (y < minY) minY = y
    if (y > maxY) maxY = y
    if (z < minZ) minZ = z
    if (z > maxZ) maxZ = z
    const key = cellHash(Math.floor(x * invCell), Math.floor(z * invCell))
    let cell = cells.get(key)
    if (!cell) {
      cell = { minY: y, maxY: y, indices: [idx] }
      cells.set(key, cell)
    } else {
      if (y < cell.minY) cell.minY = y
      if (y > cell.maxY) cell.maxY = y
      cell.indices.push(idx)
    }
  }

  const index: SpatialCloudIndex = {
    version: posAttr.version,
    drawStart: start,
    drawCount: effectiveCount,
    cellSize: SPATIAL_CELL_SIZE,
    minX, maxX, minY, maxY, minZ, maxZ,
    cells,
  }
  spatialIndexCache.set(points.geometry, index)
  return index
}

/** Query local walkable ground height (Three Y = LingTu Z) directly beneath a world (x, y) point. */
export function queryLocalGroundZ(
  points: THREE.Points | null | undefined,
  worldX: number,
  worldY: number,
  nearZ: number,
  radius = 0.5,
): number | null {
  if (!points?.visible) return null
  const index = getSpatialIndex(points)
  if (!index) return null
  const posAttr = points.geometry.getAttribute('position') as THREE.BufferAttribute
  const arr = posAttr.array as Float32Array | number[]
  const invMat = new THREE.Matrix4().copy(points.matrixWorld).invert()
  const localProbe = new THREE.Vector3(worldX, nearZ, -worldY).applyMatrix4(invMat)
  const invCell = 1 / index.cellSize
  const cx = Math.floor(localProbe.x * invCell)
  const cz = Math.floor(localProbe.z * invCell)
  const cellRadius = Math.max(1, Math.ceil(Math.max(radius, 0.65) * invCell))
  const nearRadius = Math.max(radius, 0.65)
  const nearRSq = nearRadius * nearRadius
  const belowRSq = radius * radius
  const worldVec = new THREE.Vector3()
  const nearYs: number[] = []
  const belowYs: number[] = []

  for (let dx = -cellRadius; dx <= cellRadius; dx++) {
    for (let dz = -cellRadius; dz <= cellRadius; dz++) {
      const cell = index.cells.get(cellHash(cx + dx, cz + dz))
      if (!cell) continue
      for (let i = 0; i < cell.indices.length; i++) {
        const off = cell.indices[i] * 3
        const lx = arr[off] - localProbe.x
        const lz = arr[off + 2] - localProbe.z
        const distSq = lx * lx + lz * lz
        if (distSq > nearRSq) continue
        worldVec.set(arr[off], arr[off + 1], arr[off + 2]).applyMatrix4(points.matrixWorld)
        if (worldVec.y > nearZ + 0.30 || worldVec.y < nearZ - 1.2) continue
        if (!cloudPointIsVisible(points, worldVec)) continue
        if (worldVec.y >= nearZ - 0.45) nearYs.push(worldVec.y)
        else if (distSq <= belowRSq) belowYs.push(worldVec.y)
      }
    }
  }
  // Stay locked to the current floor slab first; only drop to a lower layer over a true void.
  if (nearYs.length >= 3) {
    nearYs.sort((a, b) => a - b)
    return nearYs[Math.floor(nearYs.length * 0.25)]
  }
  if (nearYs.length > 0) {
    nearYs.sort((a, b) => a - b)
    return nearYs[0]
  }
  if (belowYs.length < 3) return null
  belowYs.sort((a, b) => a - b)
  return belowYs[Math.floor(belowYs.length * 0.25)]
}

export interface DetectFloorsOptions {
  robotSurfaceZ?: number | null
  zOffset?: 1 | 2
  pointCount?: number
}

function hasConnectingSlope(
  points: Float32Array | number[],
  pointTotal: number,
  zOffset: 1 | 2,
  lowerZ: number,
  upperZ: number,
): boolean {
  const floorSpan = upperZ - lowerZ
  const bandLo = lowerZ + 0.25
  const bandHi = upperZ - 0.25
  if (floorSpan < 1.0 || bandHi - bandLo < 0.6) return false
  const h2Offset = zOffset === 2 ? 1 : 2
  const stride = Math.max(1, Math.floor(pointTotal / MAX_QUANTILE_SAMPLES))
  const invCell = 1 / 0.60
  const cells = new Map<number, { ix: number; iy: number; minZ: number; maxZ: number; sumZ: number; count: number }>()
  for (let p = 0; p < pointTotal; p += stride) {
    const off = p * 3
    const z = points[off + zOffset]
    if (!Number.isFinite(z) || z < bandLo || z > bandHi) continue
    const hx = points[off]
    const hy = points[off + h2Offset]
    if (!Number.isFinite(hx) || !Number.isFinite(hy)) continue
    const ix = Math.floor(hx * invCell)
    const iy = Math.floor(hy * invCell)
    const key = cellHash(ix, iy)
    let cell = cells.get(key)
    if (!cell) {
      cell = { ix, iy, minZ: z, maxZ: z, sumZ: z, count: 1 }
      cells.set(key, cell)
    } else {
      if (z < cell.minZ) cell.minZ = z
      if (z > cell.maxZ) cell.maxZ = z
      cell.sumZ += z
      cell.count += 1
    }
  }
  // Vertical walls span a tall column at one XY; keep only shallow horizontal/sloped cells.
  const shallow = new Map<number, { ix: number; iy: number; minZ: number; maxZ: number; meanZ: number; count: number }>()
  for (const [key, cell] of cells) {
    if (cell.maxZ - cell.minZ > 0.50) continue
    shallow.set(key, {
      ix: cell.ix,
      iy: cell.iy,
      minZ: cell.minZ,
      maxZ: cell.maxZ,
      meanZ: cell.sumZ / cell.count,
      count: cell.count,
    })
  }
  const minRise = Math.max(0.45, floorSpan * 0.55)
  const visited = new Set<number>()
  for (const [startKey, startCell] of shallow) {
    if (visited.has(startKey)) continue
    visited.add(startKey)
    const queue = [startCell]
    const zBins = new Set<number>()
    let compPoints = 0
    let compMinZ = Infinity
    let compMaxZ = -Infinity
    for (let head = 0; head < queue.length; head++) {
      const cur = queue[head]
      compPoints += cur.count
      if (cur.minZ < compMinZ) compMinZ = cur.minZ
      if (cur.maxZ > compMaxZ) compMaxZ = cur.maxZ
      zBins.add(Math.floor((cur.meanZ - bandLo) / 0.20))
      for (let dx = -1; dx <= 1; dx++) {
        for (let dy = -1; dy <= 1; dy++) {
          if (dx === 0 && dy === 0) continue
          const nKey = cellHash(cur.ix + dx, cur.iy + dy)
          if (visited.has(nKey)) continue
          const nb = shallow.get(nKey)
          if (!nb || Math.abs(nb.meanZ - cur.meanZ) > 0.45) continue
          visited.add(nKey)
          queue.push(nb)
        }
      }
    }
    if (
      zBins.size >= 3
      && compPoints >= 12
      && (compMaxZ - compMinZ) >= minRise
      && compMinZ <= lowerZ + floorSpan * 0.35
      && compMaxZ >= upperZ - floorSpan * 0.35
    ) {
      return true
    }
  }
  return false
}

/** Detect distinct walkable horizontal floors from a flat XYZ point cloud (outlier-safe). */
export function detectMapFloors(
  points: Float32Array | number[] | undefined,
  options?: DetectFloorsOptions,
): MapFloorLevel[] {
  if (!points) return []
  const zOffset = options?.zOffset ?? 2
  const pointTotal = Math.min(options?.pointCount ?? Infinity, Math.floor(points.length / 3))
  if (pointTotal < 200) return []
  const sampleStride = Math.max(1, Math.floor(pointTotal / MAX_QUANTILE_SAMPLES))
  const samples: number[] = []
  for (let p = 0; p < pointTotal; p += sampleStride) {
    const z = points[p * 3 + zOffset]
    if (Number.isFinite(z)) samples.push(z)
  }
  if (samples.length < 200) return []
  samples.sort((a, b) => a - b)

  // Clip 0.5% tails so single LiDAR outliers (e.g. z=1e6) never cause OOM or collapse bins.
  const qLo = samples[Math.floor((samples.length - 1) * 0.005)]
  const qHi = samples[Math.floor((samples.length - 1) * 0.995)]
  const minZ = qLo - 0.1
  const maxZ = qHi + 0.1
  if (maxZ - minZ < 1.2) return []

  const binSize = Math.max(0.15, (maxZ - minZ) / (MAX_FLOOR_BINS - 1))
  const binCount = Math.min(MAX_FLOOR_BINS, Math.floor((maxZ - minZ) / binSize) + 1)
  const counts = new Uint32Array(binCount)
  const zSums = new Float64Array(binCount)
  let total = 0
  for (let p = 0; p < pointTotal; p++) {
    const z = points[p * 3 + zOffset]
    if (!Number.isFinite(z) || z < minZ || z > maxZ) continue
    const idx = Math.min(binCount - 1, Math.max(0, Math.floor((z - minZ) / binSize)))
    counts[idx] += 1
    zSums[idx] += z
    total += 1
  }
  if (total < 200) return []

  // 3-bin triangular smoothing keeps slightly sloped or drifted SLAM floors unified into one peak.
  const smoothed = new Float64Array(binCount)
  let maxSmoothed = 0
  for (let i = 0; i < binCount; i++) {
    const prev = i > 0 ? counts[i - 1] : 0
    const next = i + 1 < binCount ? counts[i + 1] : 0
    const val = prev * 0.25 + counts[i] * 0.5 + next * 0.25
    smoothed[i] = val
    if (val > maxSmoothed) maxSmoothed = val
  }

  // Lower relative threshold supports 5+ story buildings and smaller mezzanines without catching noise.
  const minPeakCount = Math.max(35, total * 0.02, maxSmoothed * 0.10)
  const order = Array.from({ length: binCount }, (_, i) => i)
    .filter(i => {
      if (smoothed[i] < minPeakCount) return false
      const left = i > 0 ? smoothed[i - 1] : 0
      const right = i + 1 < binCount ? smoothed[i + 1] : 0
      return smoothed[i] >= left && smoothed[i] >= right
    })
    .sort((a, b) => smoothed[b] - smoothed[a])

  const suppressBins = Math.max(1, Math.round(1.25 / binSize))
  const suppressed = new Uint8Array(binCount)
  const rawPeaks: Array<{ z: number; peakCount: number; bin: number }> = []
  for (const bin of order) {
    if (suppressed[bin]) continue
    let sumC = 0
    let sumZ = 0
    const lo = Math.max(0, bin - 1)
    const hi = Math.min(binCount - 1, bin + 1)
    for (let j = lo; j <= hi; j++) {
      sumC += counts[j]
      sumZ += zSums[j]
    }
    if (sumC <= 0) continue
    rawPeaks.push({ z: sumZ / sumC, peakCount: sumC, bin })
    const sLo = Math.max(0, bin - suppressBins)
    const sHi = Math.min(binCount - 1, bin + suppressBins)
    for (let j = sLo; j <= sHi; j++) suppressed[j] = 1
  }
  if (rawPeaks.length < 2) return []

  rawPeaks.sort((a, b) => a.z - b.z)
  const robotSurfaceZ = options?.robotSurfaceZ
  // Reject top ceilings/roofs while keeping open upper slabs with railings, robot pose, or stairs.
  const floorPeaks = [rawPeaks[0]]
  for (let idx = 1; idx < rawPeaks.length; idx++) {
    const peak = rawPeaks[idx]
    const prev = floorPeaks[floorPeaks.length - 1]
    const aboveLo = Math.max(0, Math.floor((peak.z + 0.20 - minZ) / binSize))
    let aboveCount = 0
    if (aboveLo < binCount) {
      const aboveHi = Math.min(binCount - 1, Math.floor((peak.z + 1.80 - minZ) / binSize))
      for (let j = aboveLo; j <= aboveHi; j++) aboveCount += counts[j]
    }
    const hasStructureAbove = aboveCount >= Math.max(12, peak.peakCount * 0.02)
    const hasRobotOnSlab = typeof robotSurfaceZ === 'number'
      && Number.isFinite(robotSurfaceZ)
      && Math.abs(robotSurfaceZ - peak.z) <= 0.55
    if (hasStructureAbove || hasRobotOnSlab || hasConnectingSlope(points, pointTotal, zOffset, prev.z, peak.z)) {
      floorPeaks.push(peak)
    }
  }
  if (floorPeaks.length < 2) return []

  const hasBasement = floorPeaks.some(p => p.z < -0.8) && floorPeaks.some(p => p.z >= -0.5)
  const firstGroundIdx = hasBasement ? floorPeaks.findIndex(p => p.z >= -0.8) : 0

  return floorPeaks.map((peak, index) => {
    const next = floorPeaks[index + 1]
    // Share the upper boundary (next.z - 0.35) with the next floor's minZ so no stair tread falls into a blind gap.
    const bandMin = peak.z - 0.35
    const bandMax = next ? next.z - 0.35 : peak.z + 2.4
    const label = hasBasement
      ? (index < firstGroundIdx ? `B${firstGroundIdx - index}` : `${index - firstGroundIdx + 1}F`)
      : `${index + 1}F`
    return {
      index,
      label,
      z: peak.z,
      minZ: bandMin,
      maxZ: Math.max(bandMin + 0.6, bandMax),
    }
  })
}

export function matchFloorLabel(
  z: number | null | undefined,
  floors: readonly MapFloorLevel[],
  supportOffset = 0,
): string | null {
  if (typeof z !== 'number' || !Number.isFinite(z) || floors.length < 2) return null
  const surfaceZ = z - supportOffset
  let best: MapFloorLevel | null = null
  let bestDiff = 0.55
  for (const floor of floors) {
    const diff = Math.abs(surfaceZ - floor.z)
    if (diff < bestDiff) {
      bestDiff = diff
      best = floor
    }
  }
  return best?.label ?? null
}

interface CandidateHit {
  vertex: THREE.Vector3
  rayDist: number
  distToRay: number
  points: THREE.Points
  spatial: SpatialCloudIndex | null
}

function rayRadiusAtDistance(
  distance: number,
  camera: THREE.Camera | null | undefined,
  viewportHeight: number | undefined,
  fallbackRadius: number,
): number {
  if (camera instanceof THREE.PerspectiveCamera && viewportHeight && viewportHeight > 0) {
    const pxWorld = (2 * Math.tan(THREE.MathUtils.degToRad(camera.fov * 0.5)) * Math.max(0.5, distance)) / viewportHeight
    // Respect the wide sparse-cloud fallback pass instead of clamping both passes to the same tiny cone.
    const wide = fallbackRadius > 0.40
    const minRadius = wide ? 0.38 : 0.14
    const pxFactor = wide ? 28 : 16
    return Math.min(fallbackRadius, Math.max(minRadius, pxWorld * pxFactor))
  }
  return fallbackRadius
}

/** Check if a hit point sits on a vertical wall or overhead ceiling using its local spatial neighborhood. */
function isVerticalOrCeilingPatch(hit: CandidateHit): boolean {
  const index = hit.spatial
  if (!index) return false
  const posAttr = hit.points.geometry.getAttribute('position') as THREE.BufferAttribute
  const arr = posAttr.array as Float32Array | number[]
  const invMat = new THREE.Matrix4().copy(hit.points.matrixWorld).invert()
  const localHit = hit.vertex.clone().applyMatrix4(invMat)
  const invCell = 1 / index.cellSize
  const cx = Math.floor(localHit.x * invCell)
  const cz = Math.floor(localHit.z * invCell)
  const rSq = 0.35 * 0.35

  let count = 0
  let sumX = 0, sumY = 0, sumZ = 0

  for (let dx = -1; dx <= 1; dx++) {
    for (let dz = -1; dz <= 1; dz++) {
      const cell = index.cells.get(cellHash(cx + dx, cz + dz))
      if (!cell) continue
      for (let i = 0; i < cell.indices.length; i++) {
        const off = cell.indices[i] * 3
        const x = arr[off], y = arr[off + 1], z = arr[off + 2]
        const ex = x - localHit.x, ey = y - localHit.y, ez = z - localHit.z
        if (ex * ex + ey * ey + ez * ez > rSq) continue
        count += 1
        sumX += x; sumY += y; sumZ += z
      }
    }
  }
  if (count < 6) return false
  const meanX = sumX / count, meanY = sumY / count, meanZ = sumZ / count
  let cxx = 0, czz = 0, cxz = 0, cyy = 0
  for (let dx = -1; dx <= 1; dx++) {
    for (let dz = -1; dz <= 1; dz++) {
      const cell = index.cells.get(cellHash(cx + dx, cz + dz))
      if (!cell) continue
      for (let i = 0; i < cell.indices.length; i++) {
        const off = cell.indices[i] * 3
        const x = arr[off], y = arr[off + 1], z = arr[off + 2]
        const ex = x - localHit.x, ey = y - localHit.y, ez = z - localHit.z
        if (ex * ex + ey * ey + ez * ez > rSq) continue
        const ux = x - meanX, uy = y - meanY, uz = z - meanZ
        cxx += ux * ux
        czz += uz * uz
        cxz += ux * uz
        cyy += uy * uy
      }
    }
  }
  const invN = 1 / count
  cxx *= invN; czz *= invN; cxz *= invN; cyy *= invN
  // Closed-form horizontal eigenvalues: vertical walls, posts, and thin handrail rims have
  // near-zero thickness perpendicular to the wall, whereas floors and stairs span both X and Z.
  const disc = Math.hypot(cxx - czz, 2 * cxz)
  const lambdaMinH = 0.5 * ((cxx + czz) - disc)
  const lambdaMaxH = 0.5 * ((cxx + czz) + disc)
  return (cyy > 0.008 && lambdaMinH < cyy * 0.25)
    || (lambdaMaxH > 0.015 && lambdaMinH < 0.0025)
}

function bestHitInBucket(bucket: readonly CandidateHit[]): CandidateHit {
  let best = bucket[0]
  for (let i = 1; i < bucket.length; i++) {
    if (bucket[i].distToRay < best.distToRay) best = bucket[i]
  }
  return best
}

/** Reject top ceiling/roof slabs that occlude a walkable floor directly beneath the ray. */
function isOverheadCeiling(
  hit: CandidateHit,
  lowerBuckets: readonly CandidateHit[][],
  mapFloors?: readonly MapFloorLevel[],
): boolean {
  const index = hit.spatial
  if (!index) return false
  if (mapFloors && mapFloors.length >= 2 && mapFloors.some(f => Math.abs(hit.vertex.y - f.z) <= 0.65)) {
    return false
  }
  const hasLowerBucketFloor = lowerBuckets.some(bucket => {
    const best = bestHitInBucket(bucket)
    return hit.vertex.y - best.vertex.y >= 1.2 && !isVerticalOrCeilingPatch(best)
  })
  const invMat = new THREE.Matrix4().copy(hit.points.matrixWorld).invert()
  const localHit = hit.vertex.clone().applyMatrix4(invMat)

  const posAttr = hit.points.geometry.getAttribute('position') as THREE.BufferAttribute
  const arr = posAttr.array as Float32Array | number[]
  const invCell = 1 / index.cellSize
  const cx = Math.floor(localHit.x * invCell)
  const cz = Math.floor(localHit.z * invCell)
  let aboveCount = 0
  let aboveMaxY = -Infinity
  let hasLowerIndexedFloor = false
  for (let dx = -1; dx <= 1; dx++) {
    for (let dz = -1; dz <= 1; dz++) {
      const cell = index.cells.get(cellHash(cx + dx, cz + dz))
      if (!cell) continue
      if (cell.minY <= localHit.y - 1.2) hasLowerIndexedFloor = true
      if (cell.maxY <= localHit.y + 0.25) continue
      for (let i = 0; i < cell.indices.length; i++) {
        const off = cell.indices[i] * 3
        const py = arr[off + 1]
        if (py > localHit.y + 0.25) {
          aboveCount += 1
          if (py > aboveMaxY) aboveMaxY = py
        }
      }
    }
  }
  if (aboveCount >= 6 && aboveMaxY - localHit.y > 0.35) return false
  if (hasLowerBucketFloor) return true
  // On single-floor maps, skip ceiling hits even when Pass 1 missed a sparse floor below.
  return mapFloors !== undefined && mapFloors.length < 2 && hasLowerIndexedFloor
}

function collectIndexedHits(
  raycaster: THREE.Raycaster,
  points: THREE.Points,
  index: SpatialCloudIndex,
  maxRadius: number,
  options: PickNavigationOptions | undefined,
  out: CandidateHit[],
): void {
  const camera = options?.camera
  const viewportHeight = options?.viewportHeight
  const floors = options?.mapFloors
  const explodeGap = options?.explodeGap ?? 0
  const maxExplode = floors && floors.length >= 2 && explodeGap > 1e-4
    ? (Math.min(8, floors.length) - 1) * explodeGap
    : 0
  const invMat = new THREE.Matrix4().copy(points.matrixWorld).invert()
  const localRay = new THREE.Ray().copy(raycaster.ray).applyMatrix4(invMat)
  const pad = maxRadius + 0.05
  const box = new THREE.Box3(
    new THREE.Vector3(index.minX - pad, index.minY - pad, index.minZ - pad),
    new THREE.Vector3(index.maxX + pad, index.maxY + maxExplode + pad, index.maxZ + pad),
  )

  const entryPoint = new THREE.Vector3()
  if (!box.containsPoint(localRay.origin) && !localRay.intersectBox(box, entryPoint)) return
  const tStart = box.containsPoint(localRay.origin) ? 0 : Math.max(0, localRay.origin.distanceTo(entryPoint) - pad)
  const diag = box.min.distanceTo(box.max) + pad * 2
  const tEnd = tStart + diag

  // Walk traversed horizontal cells along the ray via 2D DDA + 1-cell padding.
  const visited = new Set<number>()
  const invCell = 1 / index.cellSize
  const p0x = localRay.origin.x + localRay.direction.x * tStart
  const p0z = localRay.origin.z + localRay.direction.z * tStart
  const p1x = localRay.origin.x + localRay.direction.x * tEnd
  const p1z = localRay.origin.z + localRay.direction.z * tEnd
  const dx = p1x - p0x
  const dz = p1z - p0z
  const steps = Math.max(1, Math.min(2000, Math.ceil(Math.hypot(dx, dz) * invCell * 1.5)))
  const posAttr = points.geometry.getAttribute('position') as THREE.BufferAttribute
  const arr = posAttr.array as Float32Array | number[]
  const ro = raycaster.ray.origin
  const rd = raycaster.ray.direction
  const worldVec = new THREE.Vector3()

  for (let s = 0; s <= steps; s++) {
    const frac = s / steps
    const sx = p0x + dx * frac
    const sz = p0z + dz * frac
    const ix = Math.floor(sx * invCell)
    const iz = Math.floor(sz * invCell)
    for (let ox = -1; ox <= 1; ox++) {
      for (let oz = -1; oz <= 1; oz++) {
        const key = cellHash(ix + ox, iz + oz)
        if (visited.has(key)) continue
        visited.add(key)
        const cell = index.cells.get(key)
        if (!cell) continue
        // Quick Y-interval rejection for oblique rays; near-vertical rays (e.g. Top View) touch only
        // a handful of columns and span the full building height, so never cull their cells by single-point Y.
        const horizDir = Math.hypot(localRay.direction.x, localRay.direction.z)
        if (horizDir > 0.35) {
          const approxT = tStart + (tEnd - tStart) * frac
          const rayYAtCell = localRay.origin.y + localRay.direction.y * approxT
          const yMargin = (Math.abs(localRay.direction.y) / horizDir) * index.cellSize * 2.5 + maxRadius + 0.45
          if (cell.maxY + maxExplode < rayYAtCell - yMargin || cell.minY > rayYAtCell + yMargin) continue
        }

        for (let i = 0; i < cell.indices.length; i++) {
          const off = cell.indices[i] * 3
          worldVec.set(arr[off], arr[off + 1], arr[off + 2]).applyMatrix4(points.matrixWorld)
          const visualY = maxExplode > 0
            ? worldVec.y + computeFloorExplodeOffset(worldVec.y, floors, explodeGap)
            : worldVec.y
          const vx = worldVec.x - ro.x
          const vy = visualY - ro.y
          const vz = worldVec.z - ro.z
          const t = vx * rd.x + vy * rd.y + vz * rd.z
          if (t < 0) continue
          const px = vx - rd.x * t
          const py = vy - rd.y * t
          const pz = vz - rd.z * t
          const distToRay = Math.hypot(px, py, pz)
          const limit = rayRadiusAtDistance(t, camera, viewportHeight, maxRadius)
          if (distToRay > limit) continue
          if (!cloudPointIsVisible(points, worldVec)) continue
          out.push({
            vertex: worldVec.clone(),
            rayDist: t,
            distToRay,
            points,
            spatial: index,
          })
        }
      }
    }
  }
}

/** Fit local plane y = a*x + b*z + c around anchor to align hover reticle to ramps & staircases. */
function estimateSurfaceNormal(anchor: CandidateHit, outNormal: THREE.Vector3): void {
  outNormal.set(0, 1, 0)
  const index = anchor.spatial
  if (!index) return
  const posAttr = anchor.points.geometry.getAttribute('position') as THREE.BufferAttribute
  const arr = posAttr.array as Float32Array | number[]
  const invMat = new THREE.Matrix4().copy(anchor.points.matrixWorld).invert()
  const localHit = anchor.vertex.clone().applyMatrix4(invMat)
  const invCell = 1 / index.cellSize
  const cx = Math.floor(localHit.x * invCell)
  const cz = Math.floor(localHit.z * invCell)
  const rSq = 0.42 * 0.42
  let sxx = 0, szz = 0, sxz = 0, sxy = 0, szy = 0, count = 0

  for (let dx = -1; dx <= 1; dx++) {
    for (let dz = -1; dz <= 1; dz++) {
      const cell = index.cells.get(cellHash(cx + dx, cz + dz))
      if (!cell) continue
      for (let i = 0; i < cell.indices.length; i++) {
        const off = cell.indices[i] * 3
        const ex = arr[off] - localHit.x
        const ey = arr[off + 1] - localHit.y
        const ez = arr[off + 2] - localHit.z
        if (ex * ex + ey * ey + ez * ez > rSq) continue
        sxx += ex * ex
        szz += ez * ez
        sxz += ex * ez
        sxy += ex * ey
        szy += ez * ey
        count++
      }
    }
  }
  if (count < 6) return
  const det = sxx * szz - sxz * sxz
  if (Math.abs(det) < 1e-5) return
  const a = (szz * sxy - sxz * szy) / det
  const b = (sxx * szy - sxz * sxy) / det
  // Ignore near-vertical wall fits and clamp max visual tilt to 45 deg for clean stair hugging.
  const slopeMag = Math.hypot(a, b)
  if (!Number.isFinite(slopeMag) || slopeMag > 1.25) return
  const scale = slopeMag > 1.0 ? 1.0 / slopeMag : 1.0
  outNormal.set(-a * scale, 1, -b * scale).normalize()
}

interface SurfacePickResult {
  point: THREE.Vector3
  rayDist: number
  anchor: CandidateHit
}

function pickSurfaceHit(
  raycaster: THREE.Raycaster,
  clouds: THREE.Points[],
  threshold: number,
  options?: PickNavigationOptions,
): SurfacePickResult | null {
  const candidates: CandidateHit[] = []

  for (const points of clouds) {
    if (!points.visible) continue
    const spatial = getSpatialIndex(points)
    if (spatial) {
      collectIndexedHits(raycaster, points, spatial, threshold, options, candidates)
      continue
    }
    // Small clouds (< 128 pts, including unit-test fixtures) use exact Three.js Points raycast.
    raycaster.params.Points = { threshold }
    const hits = raycaster.intersectObject(points, false)
    for (const hit of hits) {
      if (hit.index === undefined) continue
      const vertex = new THREE.Vector3()
        .fromBufferAttribute(points.geometry.getAttribute('position'), hit.index)
        .applyMatrix4(points.matrixWorld)
      if (!cloudPointIsVisible(points, vertex)) continue
      candidates.push({
        vertex,
        rayDist: hit.distance,
        distToRay: hit.distanceToRay ?? 0,
        points,
        spatial: null,
      })
    }
  }

  if (candidates.length === 0) return null
  candidates.sort((a, b) => a.rayDist - b.rayDist)

  // Group hits along the ray into depth buckets (gap > 0.35 m separates front wall/ceiling from floor behind).
  const buckets: CandidateHit[][] = []
  let current: CandidateHit[] = [candidates[0]]
  for (let i = 1; i < candidates.length; i++) {
    if (candidates[i].rayDist - current[0].rayDist > 0.35) {
      buckets.push(current)
      current = [candidates[i]]
      if (buckets.length >= 16) break
    } else {
      current.push(candidates[i])
    }
  }
  if (buckets.length < 16) buckets.push(current)

  // Prefer the first walkable horizontal surface bucket; skip walls, railings, and overhead ceilings.
  let chosenBucket: CandidateHit[] | null = null
  for (let bi = 0; bi < buckets.length; bi++) {
    const bucket = buckets[bi]
    const bestInBucket = bestHitInBucket(bucket)
    if (
      !isVerticalOrCeilingPatch(bestInBucket)
      && !isOverheadCeiling(bestInBucket, buckets.slice(bi + 1), options?.mapFloors)
    ) {
      chosenBucket = bucket
      break
    }
  }
  if (!chosenBucket) {
    if (!options?.allowVerticalFallback) return null
    chosenBucket = buckets[0]
  }

  // Pick closest-to-ray vertex in the chosen bucket; on dense clouds smooth Z with a tight 10 cm median
  // so handrail spikes are ignored without pulling stair clicks down 1-3 treads.
  let anchor = chosenBucket[0]
  for (let i = 1; i < chosenBucket.length; i++) {
    if (chosenBucket[i].distToRay < anchor.distToRay) anchor = chosenBucket[i]
  }
  if (!anchor.spatial || chosenBucket.length < 3) {
    return { point: anchor.vertex, rayDist: anchor.rayDist, anchor }
  }
  const tightYs: number[] = []
  for (const hit of chosenBucket) {
    const dh = Math.hypot(hit.vertex.x - anchor.vertex.x, hit.vertex.z - anchor.vertex.z)
    if (dh <= 0.10) tightYs.push(hit.vertex.y)
  }
  const floorY = tightYs.length >= 3
    ? tightYs.sort((a, b) => a - b)[Math.floor(tightYs.length / 2)]
    : anchor.vertex.y
  return {
    point: new THREE.Vector3(anchor.vertex.x, floorY, anchor.vertex.z),
    rayDist: anchor.rayDist,
    anchor,
  }
}

function pickStructuralMeshHit(
  raycaster: THREE.Raycaster,
  meshes: readonly THREE.Object3D[] | undefined,
): THREE.Vector3 | null {
  if (!meshes || meshes.length === 0) return null
  const visibleRoots = meshes.filter(m => m.visible)
  if (visibleRoots.length === 0) return null
  const hits = raycaster.intersectObjects(visibleRoots, true)
  const worldNormal = new THREE.Vector3()
  let fallback: THREE.Vector3 | null = null
  for (const hit of hits) {
    const mesh = hit.object as THREE.Mesh
    const mat = Array.isArray(mesh.material) ? mesh.material[0] : mesh.material
    if (mat?.clippingPlanes?.some(plane => plane.distanceToPoint(hit.point) < 0)) continue
    if (!fallback) fallback = hit.point
    if (hit.face) {
      worldNormal.copy(hit.face.normal).transformDirection(mesh.matrixWorld)
      if (Math.abs(worldNormal.y) >= 0.5) return hit.point
    }
  }
  return fallback
}

export function pickGoalHeading(raycaster: THREE.Raycaster, goal: { x: number; y: number; z?: number }): number | null {
  if (!Number.isFinite(goal.z)) return null
  const point = raycaster.ray.intersectPlane(
    new THREE.Plane(new THREE.Vector3(0, 1, 0), -goal.z!), new THREE.Vector3(),
  )
  if (!point || Math.hypot(point.x - goal.x, -point.z - goal.y) < 1e-5) return null
  return Math.atan2(-point.z - goal.y, point.x - goal.x)
}

/** Picking only proposes a target; the native planner still evaluates the route. */
export function pickNavigationPoint(
  raycaster: THREE.Raycaster,
  clouds: THREE.Points[],
  referenceHeight: number,
  mode: GoalPickMode = 'plane',
  options?: PickNavigationOptions,
): THREE.Vector3 | null {
  if (mode === 'surface') {
    const tightHit = pickSurfaceHit(raycaster, clouds, 0.36, options)
    const wideHit = pickSurfaceHit(raycaster, clouds, 0.55, options)
    // Prefer wideHit when pass 1's tight cone slipped between sparse dots on a nearer upper slab,
    // while keeping tightHit on the same slab to preserve stair-tread and oblique-click precision.
    const chosen = !tightHit
      ? wideHit
      : (wideHit && wideHit.rayDist + 0.50 < tightHit.rayDist && Math.abs(wideHit.point.y - tightHit.point.y) >= 0.35)
        ? wideHit
        : tightHit
    if (chosen) {
      if (options?.outSurfaceNormal) estimateSurfaceNormal(chosen.anchor, options.outSurfaceNormal)
      return chosen.point
    }
    return pickStructuralMeshHit(raycaster, options?.structuralMeshes)
  }
  if (options?.outSurfaceNormal) options.outSurfaceNormal.set(0, 1, 0)
  const explodeOffset = computeFloorExplodeOffset(referenceHeight, options?.mapFloors, options?.explodeGap ?? 0)
  const hit = raycaster.ray.intersectPlane(
    new THREE.Plane(new THREE.Vector3(0, 1, 0), -(referenceHeight + explodeOffset)),
    new THREE.Vector3(),
  )
  if (hit && explodeOffset > 0) hit.y = referenceHeight
  return hit
}
