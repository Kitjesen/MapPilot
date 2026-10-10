import * as THREE from 'three'

export type GoalPickMode = 'plane' | 'surface'

/** Picking only proposes a target; the native planner still evaluates the route. */
export function pickNavigationPoint(
  raycaster: THREE.Raycaster,
  clouds: THREE.Points[],
  referenceHeight: number,
  mode: GoalPickMode = 'plane',
): THREE.Vector3 | null {
  if (mode === 'surface') {
    raycaster.params.Points = { threshold: 0.1 }
    const hit = raycaster.intersectObjects(clouds, false)[0]
    if (hit?.index !== undefined) {
      const points = hit.object as THREE.Points
      // Points raycasting reports the closest point on the ray. Use the actual
      // observed vertex so explicit 3D selection retains its measured height.
      return new THREE.Vector3()
        .fromBufferAttribute(points.geometry.getAttribute('position'), hit.index)
        .applyMatrix4(points.matrixWorld)
    }
  }
  return raycaster.ray.intersectPlane(
    new THREE.Plane(new THREE.Vector3(0, 1, 0), -referenceHeight),
    new THREE.Vector3(),
  )
}
