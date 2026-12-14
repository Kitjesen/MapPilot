import * as THREE from 'three'
import { cloudPointIsVisible } from './layers/layerUtils.ts'

export type GoalPickMode = 'plane' | 'surface'

export interface MapFloorLevel {
  index: number
  label: string
  z: number
  minZ: number
  maxZ: number
}

/** Detect distinct walkable horizontal floors from a flat XYZ point cloud. */
export function detectMapFloors(points: Float32Array | number[] | undefined): MapFloorLevel[] {
  if (!points || points.length < 600) return []
  let minZ = Infinity
  let maxZ = -Infinity
  let total = 0
  for (let i = 2; i < points.length; i += 3) {
    const z = points[i]
    if (!Number.isFinite(z)) continue
    if (z < minZ) minZ = z
    if (z > maxZ) maxZ = z
    total += 1
  }
  if (total < 200 || maxZ - minZ < 1.2) return []

  const binSize = 0.15
  const binCount = Math.floor((maxZ - minZ) / binSize) + 1
  const counts = new Uint32Array(binCount)
  const zSums = new Float64Array(binCount)
  for (let i = 2; i < points.length; i += 3) {
    const z = points[i]
    if (!Number.isFinite(z)) continue
    const idx = Math.min(binCount - 1, Math.max(0, Math.floor((z - minZ) / binSize)))
    counts[idx] += 1
    zSums[idx] += z
  }

  let maxBinCount = 0
  for (let i = 0; i < binCount; i++) {
    if (counts[i] > maxBinCount) maxBinCount = counts[i]
  }
  const minPeakCount = Math.max(40, total * 0.06, maxBinCount * 0.30)
  const order = Array.from({ length: binCount }, (_, i) => i)
    .filter(i => counts[i] >= minPeakCount)
    .sort((a, b) => counts[b] - counts[a])

  const suppressBins = Math.round(1.25 / binSize)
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
    rawPeaks.push({ z: sumZ / sumC, peakCount: sumC, bin })
    const sLo = Math.max(0, bin - suppressBins)
    const sHi = Math.min(binCount - 1, bin + suppressBins)
    for (let j = sLo; j <= sHi; j++) suppressed[j] = 1
  }
  if (rawPeaks.length < 2) return []

  rawPeaks.sort((a, b) => a.z - b.z)
  // Reject top ceilings/roofs: a real upper floor has walls/obstacles above its slab.
  const floorPeaks = rawPeaks.filter((peak, idx) => {
    if (idx === 0) return true
    const aboveLo = Math.max(0, Math.floor((peak.z + 0.25 - minZ) / binSize))
    if (aboveLo >= binCount) return false
    const aboveHi = Math.min(binCount - 1, Math.floor((peak.z + 1.15 - minZ) / binSize))
    let aboveCount = 0
    for (let j = aboveLo; j <= aboveHi; j++) aboveCount += counts[j]
    return aboveCount >= peak.peakCount * 0.12
  })
  if (floorPeaks.length < 2) return []

  return floorPeaks.map((peak, index) => {
    const next = floorPeaks[index + 1]
    const bandMin = peak.z - 0.25
    const bandMax = next ? Math.min(peak.z + 1.35, (peak.z + next.z) * 0.5 + 0.25) : peak.z + 1.45
    return {
      index,
      label: `${index + 1}F`,
      z: peak.z,
      minZ: bandMin,
      maxZ: bandMax,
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

function pickSurfaceHit(
  raycaster: THREE.Raycaster,
  clouds: THREE.Points[],
  threshold: number,
  preferRayRadius: number,
): THREE.Vector3 | null {
  raycaster.params.Points = { threshold }
  const hits = raycaster.intersectObjects(clouds, false)
  let frontDist: number | null = null
  let best: { vertex: THREE.Vector3; distToRay: number } | null = null
  for (const hit of hits) {
    if (hit.index === undefined) continue
    const points = hit.object as THREE.Points
    // Points raycasting reports the closest point on the ray. Use the actual
    // observed vertex so explicit 3D selection retains its measured height.
    const vertex = new THREE.Vector3()
      .fromBufferAttribute(points.geometry.getAttribute('position'), hit.index)
      .applyMatrix4(points.matrixWorld)
    if (!cloudPointIsVisible(points, vertex)) continue
    if (frontDist === null) {
      frontDist = hit.distance
    } else if (hit.distance > frontDist + 0.65) {
      break
    }
    const distToRay = hit.distanceToRay ?? 0
    // Within the frontmost floor bucket, prefer floor vertices over handrail spikes
    // while still respecting ray alignment.
    if (
      !best
      || (distToRay <= preferRayRadius && best.distToRay > preferRayRadius)
      || (distToRay <= preferRayRadius && best.distToRay <= preferRayRadius && vertex.y < best.vertex.y - 0.08)
      || (Math.abs(vertex.y - best.vertex.y) <= 0.08 && distToRay < best.distToRay)
    ) {
      best = { vertex, distToRay }
    }
  }
  return best ? best.vertex : null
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
): THREE.Vector3 | null {
  if (mode === 'surface') {
    return pickSurfaceHit(raycaster, clouds, 0.36, 0.24)
      ?? pickSurfaceHit(raycaster, clouds, 0.55, 0.36)
  }
  return raycaster.ray.intersectPlane(
    new THREE.Plane(new THREE.Vector3(0, 1, 0), -referenceHeight),
    new THREE.Vector3(),
  )
}
