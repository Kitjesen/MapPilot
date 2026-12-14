import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'
import test from 'node:test'
import * as THREE from 'three'
import { detectMapFloors, matchFloorLabel, pickNavigationPoint, pickGoalHeading } from '../src/components/scene3d/goalPicking.ts'
import { updateCloudHeightRange } from '../src/components/scene3d/layers/layerUtils.ts'

function cloud(...positions: number[]) {
  const geometry = new THREE.BufferGeometry()
  geometry.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3))
  const points = new THREE.Points(geometry, new THREE.PointsMaterial())
  points.updateMatrixWorld()
  return points
}

function ray() {
  return new THREE.Raycaster(new THREE.Vector3(0, 5, 5), new THREE.Vector3(0, -1, -1).normalize())
}

test('ordinary clicks ignore the nearer ceiling/wall return and keep continuous body height', () => {
  const points = cloud(0, 3, 3, 0, .4, .4)
  assert.ok(ray().intersectObject(points)[0].point.y > 2.9, 'reproduce the old first-hit selection')
  for (const height of [.42, .0184659, -.12]) {
    const picked = pickNavigationPoint(ray(), [points], height)
    assert.ok(picked)
    assert.ok(Math.abs(picked.y - height) < 1e-12)
    assert.ok(Math.abs(picked.z - height) < 1e-12)
  }
})

test('explicit 3D selection preserves an observed raised surface', () => {
  const picked = pickNavigationPoint(ray(), [cloud(0, 1.25, 1.25)], .42, 'surface')
  assert.ok(picked)
  assert.deepEqual(picked.toArray(), [0, 1.25, 1.25])
})

test('3D selection returns the transformed vertex rather than a nearby point on the ray', () => {
  const points = cloud(0, 1.25, 1.25)
  points.position.x = .08
  points.updateMatrixWorld()
  const picked = pickNavigationPoint(ray(), [points], .42, 'surface')
  assert.ok(picked)
  assert.ok(Math.abs(picked.x - .08) < 1e-12)
  assert.equal(picked.y, 1.25)
})

test('surface picking skips a clipped ceiling and can select the visible floor behind it', () => {
  const points = cloud(0, 3, 3, 0, 1, 1)
  updateCloudHeightRange(points, null, 1)
  assert.deepEqual(pickNavigationPoint(ray(), [points], .42, 'surface')?.toArray(), [0, 1, 1])

  updateCloudHeightRange(points, null, null)
  assert.deepEqual(pickNavigationPoint(ray(), [points], .42, 'surface')?.toArray(), [0, 3, 3])
})

test('surface clipping uses the observed world vertex rather than ray height or local height', () => {
  const points = cloud(0, .5, .5)
  points.position.set(0, .56, .5)
  points.updateMatrixWorld()
  // The closest point on the diagonal ray is below 1.04, but the vertex is above it.
  updateCloudHeightRange(points, null, 1.04)
  assert.equal(pickNavigationPoint(ray(), [points], .42, 'surface'), null)
})

test('surface picking excludes the lower floor as the displayed height band moves upstairs', () => {
  const points = cloud(0, 0, 0, 0, 2, 2, 0, 4, 4)
  const fromBelow = new THREE.Raycaster(new THREE.Vector3(0, -5, -5), new THREE.Vector3(0, 1, 1).normalize())
  updateCloudHeightRange(points, 1, 3)
  assert.deepEqual(pickNavigationPoint(fromBelow, [points], .42, 'surface')?.toArray(), [0, 2, 2])
  updateCloudHeightRange(points, 3, 5)
  assert.deepEqual(pickNavigationPoint(fromBelow, [points], .42, 'surface')?.toArray(), [0, 4, 4])
  updateCloudHeightRange(points, null, null)
  assert.deepEqual(pickNavigationPoint(fromBelow, [points], .42, 'surface')?.toArray(), [0, 0, 0])
})

test('surface picking skips fully faded context and keeps the visible transition until fixed clipping', () => {
  const points = cloud(0, 3, 3, 0, 1.5, 1.5, 0, 1, 1)
  updateCloudHeightRange(points, 0, 1, 'fade')
  assert.deepEqual(pickNavigationPoint(ray(), [points], .42, 'surface')?.toArray(), [0, 1.5, 1.5])
  updateCloudHeightRange(points, 0, 1, 'clip')
  assert.deepEqual(pickNavigationPoint(ray(), [points], .42, 'surface')?.toArray(), [0, 1, 1])
  updateCloudHeightRange(points, null, null, 'fade')
  assert.deepEqual(pickNavigationPoint(ray(), [points], .42, 'surface')?.toArray(), [0, 3, 3])
})

test('an entirely clipped cloud allows plane picking and proposes no surface target', () => {
  const points = cloud(0, 3, 3)
  updateCloudHeightRange(points, null, -.5)
  const picked = pickNavigationPoint(ray(), [points], .42, 'plane')
  assert.ok(picked)
  assert.ok(Math.abs(picked.y - .42) < 1e-12)
  assert.equal(pickNavigationPoint(ray(), [points], .42, 'surface'), null)
})

test('surface misses propose no target while plane picking retains the current body height', () => {
  assert.equal(pickNavigationPoint(ray(), [], .42, 'surface'), null)
  assert.equal(pickNavigationPoint(ray(), [cloud(1, 1, 1)], .42, 'surface'), null)
  const picked = pickNavigationPoint(ray(), [], .42, 'plane')
  assert.ok(picked)
  assert.ok(Math.abs(picked.y - .42) < 1e-12)
  const upward = new THREE.Raycaster(new THREE.Vector3(0, 5, 5), new THREE.Vector3(0, 1, 0))
  assert.equal(pickNavigationPoint(upward, [], .42), null)
  assert.equal(pickNavigationPoint(upward, [], .42, 'surface'), null)
})

test('scene uses explicit surface mode, keeps mapping/Shift semantics, and forwards all three coordinates', () => {
  const sceneSource = readFileSync(new URL('../src/components/Scene3D.tsx', import.meta.url), 'utf8')
  const pointerSource = readFileSync(new URL('../src/components/scene3d/useScenePointers.ts', import.meta.url), 'utf8')
  assert.match(sceneSource, /goalPickMode = 'plane'/)
  assert.match(pointerSource, /mappingObservationVisible \? observationDisplayZ \?\? robotZ : fallbackZ/)
  assert.match(pointerSource, /savedMapRef\.current\?\.visible \? \[savedMapRef\.current\]/)
  assert.match(pointerSource, /shiftDown \|\| down\.alt \|\| e\.altKey \? 'surface' : goalPickMode/)
  assert.match(pointerSource, /pickNavigationPoint\(raycaster\.current, pickableClouds, pickingZ, mode,/)
  assert.match(pointerSource, /onRelocalize\(wx, wy, wz, mode\)/)
  assert.match(pointerSource, /onPendingGoal\?\.\(wx, wy, wz, mode\)/)
})

test('detectMapFloors finds multi-floor slabs while ignoring railings and top ceilings', () => {
  const multifloor: number[] = []
  for (const z of [0.0, 1.8, 3.6]) {
    for (let i = 0; i < 400; i++) multifloor.push(i * 0.02, 0, z)
    // Railings/walls 0.4–0.95 m above each slab.
    for (let i = 0; i < 120; i++) multifloor.push(i * 0.05, 1, z + 0.55)
    for (let i = 0; i < 120; i++) multifloor.push(i * 0.05, 2, z + 0.95)
  }
  const floors = detectMapFloors(new Float32Array(multifloor))
  assert.equal(floors.length, 3)
  assert.deepEqual(floors.map(f => f.label), ['1F', '2F', '3F'])
  assert.ok(Math.abs(floors[0].z - 0.0) < 0.08)
  assert.ok(Math.abs(floors[1].z - 1.8) < 0.08)
  assert.ok(Math.abs(floors[2].z - 3.6) < 0.08)
  assert.ok(floors[0].maxZ < 1.5, '1F slice must clip out 2F slab')
  assert.ok(floors[1].minZ > 1.0 && floors[1].maxZ < 3.3, '2F slice must isolate 2F')
  assert.equal(matchFloorLabel(0.48, floors, 0.48), '1F')
  assert.equal(matchFloorLabel(2.28, floors, 0.48), '2F')
  assert.equal(matchFloorLabel(4.08, floors, 0.48), '3F')
  assert.equal(matchFloorLabel(2.95, floors, 0.48), null)

  // Single-floor room with a dense ceiling at 2.8 m (nothing above ceiling) is NOT multi-floor.
  const singleFloorWithCeiling: number[] = []
  for (let i = 0; i < 400; i++) singleFloorWithCeiling.push(i * 0.02, 0, 0.0)
  for (let i = 0; i < 150; i++) singleFloorWithCeiling.push(i * 0.02, 1, 1.0)
  for (let i = 0; i < 400; i++) singleFloorWithCeiling.push(i * 0.02, 0, 2.8)
  assert.deepEqual(detectMapFloors(new Float32Array(singleFloorWithCeiling)), [])

  // Extreme LiDAR z outlier must not OOM or disrupt multi-floor detection.
  const withOutlier = [...multifloor, 0, 0, 1e6, 0, 0, -1e6]
  const outlierFloors = detectMapFloors(new Float32Array(withOutlier))
  assert.equal(outlierFloors.length, 3)

  // Basement + ground + upper floor labels B1 / 1F / 2F cleanly.
  const basementCloud: number[] = []
  for (const z of [-2.4, 0.0, 2.6]) {
    for (let i = 0; i < 400; i++) basementCloud.push(i * 0.02, 0, z)
    for (let i = 0; i < 120; i++) basementCloud.push(i * 0.05, 1, z + 0.65)
  }
  const basementFloors = detectMapFloors(new Float32Array(basementCloud))
  assert.deepEqual(basementFloors.map(f => f.label), ['B1', '1F', '2F'])
})

test('spatial-indexed dense picking skips vertical wall in front of walkable floor', () => {
  const pts: number[] = []
  // Vertical wall at z = 3.0 (Three Z), y in [0.2, 2.0], x in [-1, 1]
  for (let yi = 0; yi < 18; yi++) {
    for (let xi = 0; xi < 14; xi++) {
      pts.push(-0.7 + xi * 0.1, 0.2 + yi * 0.1, 3.0)
    }
  }
  // Walkable floor slab at y = 0.0 behind the wall, z in [-2, 2], x in [-1, 1]
  for (let zi = 0; zi < 25; zi++) {
    for (let xi = 0; xi < 14; xi++) {
      pts.push(-0.7 + xi * 0.1, 0.0, -1.0 + zi * 0.12)
    }
  }
  const dense = cloud(...pts)
  // Oblique ray passing through vertical wall at (0, 1.0, 3.0) onto floor at (0, 0.0, 0.0)
  const dir = new THREE.Vector3(0, -1, -3).normalize()
  const obliqueRay = new THREE.Raycaster(new THREE.Vector3(0, 2.0, 6.0), dir)
  const hit = pickNavigationPoint(obliqueRay, [dense], 0.4, 'surface')
  assert.ok(hit)
  assert.ok(Math.abs(hit.y - 0.0) < 0.08, `expected walkable floor hit y≈0, got y=${hit.y}`)
})


test('heading picking stays on the goal height and uses map XY yaw', () => {
  const goal = { x: 2, y: 3, z: 1.8 }
  for (const [dx, dy, expected] of [[1, 0, 0], [0, 1, Math.PI / 2], [-1, 0, Math.PI], [0, -1, -Math.PI / 2]]) {
    const r = new THREE.Raycaster(new THREE.Vector3(goal.x + dx, 10, -goal.y - dy), new THREE.Vector3(0, -1, 0))
    assert.ok(Math.abs(pickGoalHeading(r, goal)! - expected) < 1e-9)
  }
  assert.equal(pickGoalHeading(new THREE.Raycaster(new THREE.Vector3(2.01, 10, -3), new THREE.Vector3(0, -1, 0)), goal), 0)
  assert.equal(pickGoalHeading(new THREE.Raycaster(new THREE.Vector3(2, 10, -3), new THREE.Vector3(0, -1, 0)), goal), null)
  assert.equal(pickGoalHeading(new THREE.Raycaster(new THREE.Vector3(2, 10, -3), new THREE.Vector3(1, 0, 0)), goal), null)
  assert.equal(pickGoalHeading(ray(), { x: 0, y: 0 }), null)
})
