import * as THREE from 'three'
import { lingtuToThree } from '../../../services/coordinateFrame.ts'

export const PATH_COLORS = { global: 0x2563eb, local: 0x047857, trail: 0x64748b } as const

export interface DisplayPathPoint {
  x: number
  y: number
  z?: number | null
}

const UP = new THREE.Vector3(0, 1, 0)
const SCRATCH_START = new THREE.Vector3()
const SCRATCH_END = new THREE.Vector3()
const SCRATCH_DIR = new THREE.Vector3()
const SCRATCH_OBJ = new THREE.Object3D()
const SCRATCH_MATRIX = new THREE.Matrix4()

function pathStyle(kind: 'global' | 'local') {
  return {
    zOffset: kind === 'local' ? 0.025 : 0.02,
    radius: kind === 'local' ? 0.028 : 0.022,
    renderOrder: kind === 'local' ? 46 : 44,
    opacity: kind === 'local' ? 0.98 : 0.9,
  }
}

function createPathMaterial(kind: 'global' | 'local'): THREE.MeshBasicMaterial {
  const { opacity } = pathStyle(kind)
  return new THREE.MeshBasicMaterial({
    color: PATH_COLORS[kind],
    transparent: true,
    opacity,
    depthTest: false,
    depthWrite: false,
  })
}

function pathFingerprint(points: readonly DisplayPathPoint[]): string {
  const len = points.length
  if (len === 0) return '0'
  const mid = points[len >> 1]
  const first = points[0]
  const last = points[len - 1]
  let checksum = 0
  const stride = Math.max(1, Math.floor(len / 16))
  for (let i = 0; i < len; i += stride) {
    const p = points[i]
    checksum += (p.x * 13.37 + p.y * 7.19 + (p.z ?? 0) * 3.11)
  }
  return `${len}:${first.x.toFixed(3)},${first.y.toFixed(3)},${(first.z ?? 0).toFixed(3)}|${mid.x.toFixed(3)},${mid.y.toFixed(3)}|${last.x.toFixed(3)},${last.y.toFixed(3)},${(last.z ?? 0).toFixed(3)}|${checksum.toFixed(3)}`
}

/** Reusable GPU instanced polyline pool that avoids per-tick Geometry/Material churn. */
export class PathDisplayPool {
  readonly group: THREE.Group
  private readonly kind: 'global' | 'local'
  private readonly cylinderGeo: THREE.CylinderGeometry
  private readonly joinGeo: THREE.SphereGeometry
  private readonly material: THREE.MeshBasicMaterial
  private cylinders: THREE.InstancedMesh
  private joins: THREE.InstancedMesh
  private capacity: number
  private lastSignature = ''

  constructor(kind: 'global' | 'local', initialCapacity = 64) {
    this.kind = kind
    this.capacity = Math.max(16, initialCapacity)
    const { radius, renderOrder } = pathStyle(kind)
    this.group = new THREE.Group()
    this.group.name = `path-pool-${kind}`
    this.group.visible = false
    this.cylinderGeo = new THREE.CylinderGeometry(radius, radius, 1, 6)
    this.joinGeo = new THREE.SphereGeometry(radius, 6, 4)
    this.material = createPathMaterial(kind)
    this.cylinders = new THREE.InstancedMesh(this.cylinderGeo, this.material, this.capacity)
    this.cylinders.renderOrder = renderOrder
    this.cylinders.frustumCulled = false
    this.cylinders.count = 0
    this.joins = new THREE.InstancedMesh(this.joinGeo, this.material, this.capacity + 1)
    this.joins.renderOrder = renderOrder
    this.joins.frustumCulled = false
    this.joins.count = 0
    this.group.add(this.cylinders, this.joins)
  }

  private ensureCapacity(requiredVertices: number) {
    if (requiredVertices <= this.capacity) return
    let nextCapacity = this.capacity
    while (nextCapacity < requiredVertices) nextCapacity *= 2
    const { renderOrder } = pathStyle(this.kind)
    this.group.remove(this.cylinders, this.joins)
    this.cylinders.dispose()
    this.joins.dispose()
    this.capacity = nextCapacity
    this.cylinders = new THREE.InstancedMesh(this.cylinderGeo, this.material, this.capacity)
    this.cylinders.renderOrder = renderOrder
    this.cylinders.frustumCulled = false
    this.joins = new THREE.InstancedMesh(this.joinGeo, this.material, this.capacity + 1)
    this.joins.renderOrder = renderOrder
    this.joins.frustumCulled = false
    this.group.add(this.cylinders, this.joins)
  }

  /** Returns true when GPU instance buffers were updated. */
  update(points: readonly DisplayPathPoint[], visible: boolean): boolean {
    if (!visible || points.length < 2) {
      const changed = this.group.visible || this.lastSignature !== ''
      this.group.visible = false
      this.cylinders.count = 0
      this.joins.count = 0
      this.lastSignature = ''
      return changed
    }
    for (let i = 0; i < points.length; i++) {
      const p = points[i]
      if (!Number.isFinite(p.x) || !Number.isFinite(p.y) || !Number.isFinite(p.z ?? 0)) {
        const changed = this.group.visible || this.lastSignature !== ''
        this.group.visible = false
        this.cylinders.count = 0
        this.joins.count = 0
        this.lastSignature = ''
        return changed
      }
    }
    const signature = pathFingerprint(points)
    if (signature === this.lastSignature && this.group.visible) return false

    this.ensureCapacity(points.length)
    const { zOffset } = pathStyle(this.kind)
    let segCount = 0
    let joinCount = 0

    for (let i = 0; i < points.length; i++) {
      const p = points[i]
      const [tx, ty, tz] = lingtuToThree([p.x, p.y, (p.z ?? 0) + zOffset])
      this.joins.setMatrixAt(joinCount++, SCRATCH_MATRIX.makeTranslation(tx, ty, tz))
      if (i > 0) {
        SCRATCH_END.set(tx, ty, tz)
        const distSq = SCRATCH_START.distanceToSquared(SCRATCH_END)
        if (distSq > 1e-10) {
          const dist = Math.sqrt(distSq)
          SCRATCH_OBJ.position.copy(SCRATCH_START).add(SCRATCH_END).multiplyScalar(0.5)
          SCRATCH_DIR.copy(SCRATCH_END).sub(SCRATCH_START).multiplyScalar(1 / dist)
          SCRATCH_OBJ.quaternion.setFromUnitVectors(UP, SCRATCH_DIR)
          SCRATCH_OBJ.scale.set(1, dist, 1)
          SCRATCH_OBJ.updateMatrix()
          this.cylinders.setMatrixAt(segCount++, SCRATCH_OBJ.matrix)
        }
      }
      SCRATCH_START.set(tx, ty, tz)
    }

    if (segCount === 0) {
      this.group.visible = false
      this.cylinders.count = 0
      this.joins.count = 0
      this.lastSignature = ''
      return true
    }

    this.cylinders.count = segCount
    this.joins.count = joinCount
    this.cylinders.instanceMatrix.needsUpdate = true
    this.joins.instanceMatrix.needsUpdate = true
    this.group.visible = true
    this.lastSignature = signature
    return true
  }

  dispose() {
    this.cylinders.dispose()
    this.joins.dispose()
    this.cylinderGeo.dispose()
    this.joinGeo.dispose()
    this.material.dispose()
  }
}

/** Render the supplied polyline without fitting another spline through it. */
export function createPathDisplay(points: Array<{ x: number; y: number; z?: number | null }>,
  kind: 'global' | 'local'): THREE.Group | null {
  if (!points.every(p => [p.x, p.y, p.z ?? 0].every(Number.isFinite))) return null
  const { zOffset, radius, renderOrder } = pathStyle(kind)
  const vertices = points
    .map(p => new THREE.Vector3(...lingtuToThree([p.x, p.y, (p.z ?? 0) + zOffset])))
  const segments = vertices.slice(1).map((end, index) => ({ start: vertices[index], end }))
    .filter(segment => segment.start.distanceToSquared(segment.end) > 1e-10)
  if (segments.length === 0) return null
  const group = new THREE.Group()
  const material = createPathMaterial(kind)
  const cylinders = new THREE.InstancedMesh(new THREE.CylinderGeometry(radius, radius, 1, 6), material, segments.length)
  cylinders.renderOrder = renderOrder
  const transform = new THREE.Object3D()
  for (let index = 0; index < segments.length; index++) {
    const { start, end } = segments[index]
    transform.position.copy(start).add(end).multiplyScalar(0.5)
    transform.quaternion.setFromUnitVectors(UP, end.clone().sub(start).normalize())
    transform.scale.set(1, start.distanceTo(end), 1)
    transform.updateMatrix()
    cylinders.setMatrixAt(index, transform.matrix)
  }
  cylinders.instanceMatrix.needsUpdate = true
  cylinders.computeBoundingSphere()
  group.add(cylinders)
  const joins = new THREE.InstancedMesh(new THREE.SphereGeometry(radius, 6, 4), material, vertices.length)
  joins.renderOrder = renderOrder
  const matrix = new THREE.Matrix4()
  vertices.forEach((point, index) => joins.setMatrixAt(index, matrix.makeTranslation(point.x, point.y, point.z)))
  joins.instanceMatrix.needsUpdate = true
  joins.computeBoundingSphere()
  group.add(joins)
  return group
}
