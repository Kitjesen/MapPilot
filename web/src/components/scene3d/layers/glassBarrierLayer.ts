import * as THREE from 'three'
import type { GlassBarrier } from '../../../services/glassBarriers.ts'

const WALL_COLOR = 0x38bdf8
const DOOR_COLOR = 0x10b981
const PANEL_THICKNESS_M = 0.08

export function createGlassBarrierLayer(barriers: readonly GlassBarrier[]): THREE.Group {
  const group = new THREE.Group()
  group.name = 'glass-barriers'
  for (const barrier of barriers) {
    const dx = barrier.p1[0] - barrier.p0[0]
    const dy = barrier.p1[1] - barrier.p0[1]
    const span = Math.hypot(dx, dy)
    const height = barrier.z_max - barrier.z_min
    if (!Number.isFinite(span) || span < 0.05 || !Number.isFinite(height) || height <= 0) continue

    const isDoor = barrier.kind === 'door'
    const color = isDoor ? DOOR_COLOR : WALL_COLOR
    const cx = 0.5 * (barrier.p0[0] + barrier.p1[0])
    const cy = 0.5 * (barrier.p0[1] + barrier.p1[1])
    const cz = 0.5 * (barrier.z_min + barrier.z_max)

    const geometry = new THREE.BoxGeometry(span, height, PANEL_THICKNESS_M)
    const mesh = new THREE.Mesh(
      geometry,
      new THREE.MeshBasicMaterial({
        color,
        opacity: isDoor ? 0.22 : 0.26,
        transparent: true,
        depthWrite: false,
        side: THREE.DoubleSide,
      }),
    )
    mesh.name = `${barrier.kind}:${barrier.id}`
    mesh.position.set(cx, cz, -cy)
    // LingTu (x, y, z) -> Three (x, z, -y); rotating local +X by atan2(dy, dx) aligns with p0 -> p1.
    mesh.rotation.y = Math.atan2(dy, dx)

    const edges = new THREE.EdgesGeometry(geometry)
    const outline = isDoor
      ? new THREE.LineSegments(
          edges,
          new THREE.LineDashedMaterial({
            color,
            dashSize: 0.14,
            gapSize: 0.08,
            transparent: true,
            opacity: 0.95,
          }),
        )
      : new THREE.LineSegments(
          edges,
          new THREE.LineBasicMaterial({
            color,
            transparent: true,
            opacity: 0.92,
          }),
        )
    if (isDoor) outline.computeLineDistances()
    mesh.add(outline)

    // Cross-diagonal accent makes openable glass doors distinguishable from fixed walls at any angle.
    if (isDoor) {
      const hx = 0.5 * span
      const hy = 0.5 * height
      const diagGeom = new THREE.BufferGeometry().setFromPoints([
        new THREE.Vector3(-hx, -hy, 0),
        new THREE.Vector3(hx, hy, 0),
        new THREE.Vector3(-hx, hy, 0),
        new THREE.Vector3(hx, -hy, 0),
      ])
      const diag = new THREE.LineSegments(
        diagGeom,
        new THREE.LineBasicMaterial({ color, transparent: true, opacity: 0.65 }),
      )
      mesh.add(diag)
    }

    group.add(mesh)
  }
  return group
}
