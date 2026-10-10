import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'
import test from 'node:test'
import * as THREE from 'three'
import { pickNavigationPoint } from '../src/components/scene3d/goalPicking.ts'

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

test('a surface miss falls back to the same height while a sky-facing ray picks no target', () => {
  const picked = pickNavigationPoint(ray(), [], .42, 'surface')
  assert.ok(picked)
  assert.ok(Math.abs(picked.y - .42) < 1e-12)
  const upward = new THREE.Raycaster(new THREE.Vector3(0, 5, 5), new THREE.Vector3(0, 1, 0))
  assert.equal(pickNavigationPoint(upward, [], .42), null)
})

test('scene uses explicit surface mode, keeps mapping/Shift semantics, and forwards all three coordinates', () => {
  const source = readFileSync(new URL('../src/components/Scene3D.tsx', import.meta.url), 'utf8')
  assert.match(source, /goalPickMode = 'plane'/)
  assert.match(source, /mappingObservationVisible \? observationDisplayZ \?\? robotZ : robotZ/)
  assert.match(source, /shiftDown \|\| down\.alt \|\| e\.altKey \? 'surface' : goalPickMode/)
  assert.match(source, /pickNavigationPoint\(raycaster\.current, pickableClouds, pickingZ, mode\)/)
  assert.match(source, /onRelocalize\(wx, wy\)/)
  assert.match(source, /onPendingGoal\?\.\(wx, wy, wz\)/)
})
