import assert from 'node:assert/strict'
import test from 'node:test'
import * as THREE from 'three'
import { DEFAULT_GO2_WIDTH_M, resolveRobotCorridorWidth, smoothTrajectoryPoints, TrajectoryRibbonPool } from '../src/components/scene3d/layers/trajectoryRibbon.ts'

test('smoothTrajectoryPoints stays faithful to planned geometry without corner cutting or overshooting', () => {
  // 90-degree corner in LingTu XY: (0,0) -> (2,0) -> (2,2), mapped to Three XZ: (0,0) -> (2,0) -> (2,-2)
  const samples = smoothTrajectoryPoints([
    { x: 0, y: 0, z: 0.3 },
    { x: 1, y: 0, z: 0.3 }, // strictly collinear redundant vertex
    { x: 2, y: 0, z: 0.3 },
    { x: 2, y: 2, z: 0.8 },
  ], -0.28)
  assert.ok(samples.length > 12)
  assert.equal(samples[0].progress, 0)
  assert.ok(Math.abs(samples[samples.length - 1].progress - 1) < 1e-6)
  // Every point stays inside [0, 2] x [-2, 0] (zero wall-cutting overshoot) and preserves 3D Z slope.
  let minCornerDist = Infinity
  for (const s of samples) {
    assert.ok(s.x >= -1e-6 && s.x <= 2 + 1e-6, `x out of convex hull: ${s.x}`)
    assert.ok(s.z <= 1e-6 && s.z >= -2 - 1e-6, `z out of convex hull: ${s.z}`)
    assert.ok(s.y >= 0.01 && s.y <= 0.53, `elevation out of range: ${s.y}`)
    minCornerDist = Math.min(minCornerDist, Math.hypot(s.x - 2, s.z - 0))
  }
  // Micro-fillet stays within 3 cm of the real planned corner vertex (no synthetic corner cutting).
  assert.ok(minCornerDist <= 0.03, `centerline deviated too far from planned corner: ${minCornerDist}`)
  assert.ok(samples.some(s => s.turn > 0.25), 'corner should produce nonzero curvature intensity')
})

test('local planner ribbon uses a distinct color from global path and avoids inner-corner folding', () => {
  const globalPool = new TrajectoryRibbonPool('global', 32)
  const localPool = new TrajectoryRibbonPool('local', 32)
  for (const dark of [true, false]) {
    globalPool.setTheme(dark)
    localPool.setTheme(dark)
    const gColor = (globalPool.mesh.material as THREE.ShaderMaterial).uniforms.uColorCore.value as THREE.Color
    const lColor = (localPool.mesh.material as THREE.ShaderMaterial).uniforms.uColorCore.value as THREE.Color
    assert.ok(gColor.b > gColor.g, `global should be blue-dominant (dark=${dark})`)
    assert.ok(lColor.g > lColor.b, `local should be emerald/green-dominant (dark=${dark})`)
  }

  // Wide Go2 ribbon turning 90 degrees must never fold its inner edge backward.
  const pts = [{ x: 0, y: 0, z: 0 }, { x: 1.5, y: 0, z: 0 }, { x: 1.5, y: 1.5, z: 0 }]
  assert.equal(localPool.update(pts, true, 0, DEFAULT_GO2_WIDTH_M), true)
  const pos = localPool.mesh.geometry.getAttribute('position') as THREE.BufferAttribute
  const samples = localPool.mesh.geometry.drawRange.count / 6 + 1
  for (let i = 1; i < samples; i++) {
    const cx0 = 0.5 * (pos.getX((i - 1) * 2) + pos.getX((i - 1) * 2 + 1))
    const cz0 = 0.5 * (pos.getZ((i - 1) * 2) + pos.getZ((i - 1) * 2 + 1))
    const cx1 = 0.5 * (pos.getX(i * 2) + pos.getX(i * 2 + 1))
    const cz1 = 0.5 * (pos.getZ(i * 2) + pos.getZ(i * 2 + 1))
    const dx = cx1 - cx0, dz = cz1 - cz0
    const len = Math.hypot(dx, dz)
    if (len < 1e-5) continue
    const ux = dx / len, uz = dz / len
    const lFwd = (pos.getX(i * 2) - pos.getX((i - 1) * 2)) * ux + (pos.getZ(i * 2) - pos.getZ((i - 1) * 2)) * uz
    const rFwd = (pos.getX(i * 2 + 1) - pos.getX((i - 1) * 2 + 1)) * ux + (pos.getZ(i * 2 + 1) - pos.getZ((i - 1) * 2 + 1)) * uz
    assert.ok(lFwd >= -1e-5 && rFwd >= -1e-5, `inner edge folded backward at sample ${i}: l=${lFwd}, r=${rFwd}`)
  }

  globalPool.dispose()
  localPool.dispose()
})

test('TrajectoryRibbonPool reuses GPU buffers, skips unchanged paths, grows on demand, and ticks phase smoothly', () => {
  const pool = new TrajectoryRibbonPool('preview', 32)
  const mat = pool.mesh.material as THREE.ShaderMaterial
  const pts = [{ x: 0, y: 0, z: 0 }, { x: 1.5, y: 0, z: 0 }, { x: 2.5, y: 1.2, z: 0.1 }]

  assert.equal(pool.update(pts, true), true)
  assert.equal(pool.group.visible, true)
  assert.ok(pool.getLength() > 2.5)
  const initialPosAttr = pool.mesh.geometry.getAttribute('position')

  // Identical coordinates skip GPU buffer writes.
  assert.equal(pool.update(pts.map(p => ({ ...p })), true), false)
  assert.equal(pool.mesh.geometry.getAttribute('position'), initialPosAttr)

  // Long path grows capacity seamlessly.
  const longPts = Array.from({ length: 40 }, (_, i) => ({ x: i * 0.4, y: Math.sin(i * 0.25), z: 0 }))
  assert.equal(pool.update(longPts, true), true)
  assert.ok(pool.mesh.geometry.drawRange.count > 100)

  // Theme & tone switch update uniforms without rebuilding geometry.
  const grownPosAttr = pool.mesh.geometry.getAttribute('position')
  pool.setTheme(false)
  pool.setTone('blocked')
  assert.equal(pool.mesh.geometry.getAttribute('position'), grownPosAttr)

  // Phase advances smoothly with speed coupling.
  const p0 = mat.uniforms.uPhase.value as number
  pool.tick(1000, 0)
  pool.tick(1040, 1.0)
  const p1 = mat.uniforms.uPhase.value as number
  assert.ok(p1 > p0)

  // Invalid or hidden path cleanly hides without throwing.
  assert.equal(pool.update([{ x: 0, y: 0 }, { x: Number.NaN, y: 1 }], true), true)
  assert.equal(pool.group.visible, false)
  assert.equal(pool.update([], false), false)

  pool.dispose()
})

test('trajectory corridor width matches active robot footprint and safety envelope', () => {
  const go2Width = resolveRobotCorridorWidth('go2', null)
  assert.ok(go2Width >= 0.34 && go2Width <= 0.38, `unexpected go2 width: ${go2Width}`)
  assert.equal(go2Width, DEFAULT_GO2_WIDTH_M)

  const thunderWidth = resolveRobotCorridorWidth('thunder_v4', null)
  assert.ok(thunderWidth > go2Width, 'thunder_v4 corridor should be wider than go2')

  const envWidth = resolveRobotCorridorWidth('go2', { radius: 0.24, offset: 0.15, above: 0.3, below: 0.3 })
  assert.equal(envWidth, 0.48)

  // Updating with a different robot width re-extrudes the ribbon to match.
  const pool = new TrajectoryRibbonPool('global', 32)
  const pts = [{ x: 0, y: 0, z: 0 }, { x: 2, y: 0, z: 0 }]
  assert.equal(pool.update(pts, true, 0, go2Width), true)
  const pos = pool.mesh.geometry.getAttribute('position') as THREE.BufferAttribute
  const spanGo2 = Math.abs(pos.getZ(1) - pos.getZ(0))
  assert.equal(pool.update(pts, true, 0, 0.5), true)
  const spanWide = Math.abs(pos.getZ(1) - pos.getZ(0))
  assert.ok(spanWide > spanGo2 * 1.25)
  pool.dispose()
})
