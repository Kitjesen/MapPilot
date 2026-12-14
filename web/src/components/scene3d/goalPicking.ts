import * as THREE from 'three'
import { cloudPointIsVisible } from './layers/layerUtils.ts'

export type GoalPickMode = 'plane' | 'surface'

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
    raycaster.params.Points = { threshold: 0.22 }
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
        || (distToRay <= 0.14 && best.distToRay > 0.14)
        || (distToRay <= 0.14 && best.distToRay <= 0.14 && vertex.y < best.vertex.y - 0.08)
        || (Math.abs(vertex.y - best.vertex.y) <= 0.08 && distToRay < best.distToRay)
      ) {
        best = { vertex, distToRay }
      }
    }
    return best ? best.vertex : null
  }
  return raycaster.ray.intersectPlane(
    new THREE.Plane(new THREE.Vector3(0, 1, 0), -referenceHeight),
    new THREE.Vector3(),
  )
}
