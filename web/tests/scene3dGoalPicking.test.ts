import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'
import test from 'node:test'
import * as THREE from 'three'
import { detectMapFloors, matchFloorLabel, pickNavigationPoint, pickGoalHeading, queryLocalGroundZ } from '../src/components/scene3d/goalPicking.ts'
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

test('surface pick preserves exact floor and stair tread coordinates without silent drift', () => {
  const pts: number[] = []
  // 16-step multifloor_stack_3 staircase: tread depth 0.30 m, step rise 0.1125 m, width 1.8 m.
  for (let s = 0; s < 16; s++) {
    const x0 = s * 0.30
    const y = (s + 1) * 0.1125
    for (let xi = 0; xi <= 6; xi++) {
      for (let zi = -6; zi <= 6; zi++) {
        pts.push(x0 + xi * 0.05, y, zi * 0.12)
      }
    }
  }
  const stairCloud = cloud(...pts)
  // Click front edge of tread #3 (x = 0.85, y = 0.3375): must preserve exact picked tread without nudging back.
  const stairRay = new THREE.Raycaster(new THREE.Vector3(0.85, 5.0, 0.0), new THREE.Vector3(0, -1, 0))
  const hit = pickNavigationPoint(stairRay, [stairCloud], 0.34, 'surface')
  assert.ok(hit)
  assert.ok(Math.abs(hit.x - 0.85) < 0.06, `stair click must stay exact, got x=${hit.x}`)
  assert.ok(Math.abs(hit.y - 0.3375) < 0.05, `stair click must stay on tread #3, got y=${hit.y}`)

  // Every tread height in [0, 3.6] must be visible in at least one single-floor slice (no blind gap at tread #13 = 1.4625 m).
  const multi: number[] = []
  for (const z of [0.0, 1.8, 3.6]) {
    for (let i = 0; i < 400; i++) multi.push(i * 0.02, 0, z)
    for (let i = 0; i < 120; i++) multi.push(i * 0.05, 1, z + 0.65)
  }
  const floors = detectMapFloors(new Float32Array(multi))
  assert.equal(floors.length, 3)
  for (let step = 1; step <= 32; step++) {
    const tz = step * 0.1125
    assert.ok(floors.some(f => tz >= f.minZ && tz <= f.maxZ), `tread z=${tz} fell into floor slice gap`)
  }
})

// Sparse-railing 2F deck must be detected as 2F while top ceilings still reject and stay skippable.
test('open deck floors, ceiling skip, sparse grid pick, and local ground lock', () => {
  // 1. Open 2F deck with sparse low guardrails (~4% of floor points) detects 1F/2F.
  const openDeck: number[] = []
  for (let i = 0; i < 600; i++) openDeck.push(i * 0.015, 0, 0.0)
  for (let i = 0; i < 600; i++) openDeck.push(i * 0.015, 0, 1.8)
  for (let i = 0; i < 24; i++) openDeck.push(i * 0.2, 1, 2.25)
  const deckFloors = detectMapFloors(new Float32Array(openDeck))
  assert.deepEqual(deckFloors.map(f => f.label), ['1F', '2F'])

  // 2. Overhead ceiling slab (y=2.6, nothing above) is skipped in favor of floor (y=0.0) underneath.
  const roomPts: number[] = []
  for (let xi = -10; xi <= 10; xi++) {
    for (let zi = -10; zi <= 10; zi++) {
      roomPts.push(xi * 0.25, 0.0, zi * 0.25)
      roomPts.push(xi * 0.25, 2.6, zi * 0.25)
    }
  }
  const roomCloud = cloud(...roomPts)
  const cam = new THREE.PerspectiveCamera(50, 16 / 9, 0.1, 100)
  const downRay = new THREE.Raycaster(new THREE.Vector3(0, 6.0, 3.0), new THREE.Vector3(0, -2.0, -1.0).normalize())
  const floorHit = pickNavigationPoint(downRay, [roomCloud], 0.4, 'surface', {
    camera: cam,
    viewportHeight: 900,
    mapFloors: [],
  })
  assert.ok(floorHit)
  assert.ok(Math.abs(floorHit.y - 0.0) < 0.08, `expected floor hit y≈0 below ceiling, got y=${floorHit.y}`)

  // 3. Same geometry with detected [1F, 2F] keeps picking 2F cleanly instead of skipping it.
  const upperHit = pickNavigationPoint(downRay, [roomCloud], 0.4, 'surface', {
    camera: cam,
    viewportHeight: 900,
    mapFloors: [
      { index: 0, label: '1F', z: 0.0, minZ: -0.35, maxZ: 2.25 },
      { index: 1, label: '2F', z: 2.6, minZ: 2.25, maxZ: 5.0 },
    ],
  })
  assert.ok(upperHit)
  assert.ok(Math.abs(upperHit.y - 2.6) < 0.08, `expected 2F hit y≈2.6, got y=${upperHit.y}`)

  // 4. Sparse 0.35 m upper floor grid hit between dots at close/medium orbit zoom via wide pass.
  const sparsePts: number[] = []
  for (let xi = 0; xi <= 14; xi++) {
    for (let zi = 0; zi <= 14; zi++) {
      sparsePts.push(xi * 0.35, 1.8, -zi * 0.35)
    }
  }
  const sparseCloud = cloud(...sparsePts)
  const gapRay = new THREE.Raycaster(new THREE.Vector3(2.275, 7.8, -2.275), new THREE.Vector3(0, -1, 0))
  const sparseHit = pickNavigationPoint(gapRay, [sparseCloud], 0.4, 'surface', {
    camera: cam,
    viewportHeight: 900,
  })
  assert.ok(sparseHit, 'sparse grid gap click should still hit floor slab')
  assert.ok(Math.abs(sparseHit.y - 1.8) < 0.05)

  // 5. queryLocalGroundZ stays locked to 2F (y=1.1) even when 1F (y=0.0) is within 1.2 m below,
  //    and drops down to 1F over an empty stairwell opening.
  const stackedPts: number[] = []
  for (let xi = 0; xi <= 12; xi++) {
    for (let zi = 0; zi <= 12; zi++) {
      stackedPts.push(xi * 0.25, 0.0, -zi * 0.25)
      if (xi >= 6) stackedPts.push(xi * 0.25, 1.1, -zi * 0.25)
    }
  }
  const stacked = cloud(...stackedPts)
  const on2f = queryLocalGroundZ(stacked, 2.25, 1.5, 1.12)
  assert.ok(on2f !== null && Math.abs(on2f - 1.1) < 0.05, `expected 2F lock ~1.1, got ${on2f}`)
  const overVoid = queryLocalGroundZ(stacked, 0.5, 1.5, 1.12)
  assert.ok(overVoid !== null && Math.abs(overVoid - 0.0) < 0.05, `expected drop to 1F ~0.0, got ${overVoid}`)
})

// Rejecting Pass-1 wall/ceiling hits lets Pass-2 or fallback plane land on sparse floors;
// smaller 2F mezzanines stay detectable alongside large 1F halls.
test('wall and ceiling reject fallthrough and asymmetric mezzanine floors', () => {
  // 1. Dense vertical wall in front of sparse floor (0.45 m spacing): Pass-1 only hits wall,
  //    must reject it so Pass-2 wide pass lands on the walkable floor behind it.
  const wallAndSparseFloor: number[] = []
  for (let yi = 0; yi < 16; yi++) {
    for (let xi = 0; xi < 12; xi++) {
      wallAndSparseFloor.push(-0.6 + xi * 0.1, 0.2 + yi * 0.1, 3.0)
    }
  }
  for (let zi = -4; zi <= 4; zi++) {
    for (let xi = -4; xi <= 4; xi++) {
      wallAndSparseFloor.push(xi * 0.45, 0.0, zi * 0.45)
    }
  }
  const mixedCloud = cloud(...wallAndSparseFloor)
  const cam = new THREE.PerspectiveCamera(50, 16 / 9, 0.1, 100)
  // Ray crosses the wall at (0.22, 1.0, 3.0) and passes through the center of a 0.45 m floor cell at (0.225, 0, 0.225).
  const dir = new THREE.Vector3(0.225 - 0.22, -1.0, 0.225 - 3.0).normalize()
  const throughWall = new THREE.Raycaster(new THREE.Vector3(0.22, 2.0, 5.775), dir)
  const landed = pickNavigationPoint(throughWall, [mixedCloud], 0.4, 'surface', {
    camera: cam,
    viewportHeight: 900,
  })
  assert.ok(landed, 'wide pass should recover sparse floor after rejecting vertical wall')
  assert.ok(Math.abs(landed.y - 0.0) < 0.08, `expected floor y≈0, got y=${landed.y}`)

  // Pure vertical wall with no floor returns null for navigation, but stays pickable for ruler mode.
  const wallOnly: number[] = []
  for (let yi = 0; yi < 16; yi++) {
    for (let xi = 0; xi < 12; xi++) {
      wallOnly.push(-0.6 + xi * 0.1, 0.2 + yi * 0.1, 3.0)
    }
  }
  const wallCloud = cloud(...wallOnly)
  assert.equal(
    pickNavigationPoint(throughWall, [wallCloud], 0.4, 'surface', { camera: cam, viewportHeight: 900 }),
    null,
  )
  const rulerWall = pickNavigationPoint(throughWall, [wallCloud], 0.4, 'surface', {
    camera: cam,
    viewportHeight: 900,
    allowVerticalFallback: true,
  })
  assert.ok(rulerWall && rulerWall.y > 0.2, 'ruler mode should still snap to vertical walls')

  // 2. Dense single-floor ceiling (y=2.6) above sparse 0.45 m floor (y=0.0): Pass-1 only hits ceiling,
  //    must reject it so Pass-2 lands on the sparse floor below.
  const sparseRoom: number[] = []
  for (let xi = -10; xi <= 10; xi++) {
    for (let zi = -10; zi <= 10; zi++) {
      sparseRoom.push(xi * 0.15, 2.6, zi * 0.15)
    }
  }
  for (let xi = -5; xi <= 5; xi++) {
    for (let zi = -5; zi <= 5; zi++) {
      sparseRoom.push(xi * 0.45, 0.0, zi * 0.45)
    }
  }
  const sparseRoomCloud = cloud(...sparseRoom)
  const ceilingGapRay = new THREE.Raycaster(new THREE.Vector3(0.225, 6.0, 0.225), new THREE.Vector3(0, -1, 0))
  const roomFloorHit = pickNavigationPoint(ceilingGapRay, [sparseRoomCloud], 0.4, 'surface', {
    camera: cam,
    viewportHeight: 900,
    mapFloors: [],
  })
  assert.ok(roomFloorHit, 'wide pass should recover sparse floor beneath dense ceiling')
  assert.ok(Math.abs(roomFloorHit.y - 0.0) < 0.08, `expected floor y≈0, got y=${roomFloorHit.y}`)

  // 3. Asymmetric hall: large 1F (2000 pts) + smaller 2F mezzanine (240 pts, 12%) with guardrail detects 1F/2F.
  const mezzanine: number[] = []
  for (let i = 0; i < 2000; i++) mezzanine.push((i % 50) * 0.1, Math.floor(i / 50) * 0.1, 0.0)
  for (let i = 0; i < 240; i++) mezzanine.push((i % 20) * 0.1, Math.floor(i / 20) * 0.1, 2.4)
  for (let i = 0; i < 30; i++) mezzanine.push(i * 0.15, 1.0, 2.95)
  const mezFloors = detectMapFloors(new Float32Array(mezzanine))
  assert.deepEqual(mezFloors.map(f => f.label), ['1F', '2F'])
})

// Open 2F deck without railings is detected via robot pose or stairs; outlier maxY still skips ceilings;
// sparse 2F ground queries stay locked to 2F instead of dropping to 1F.
test('open 2F deck and ceiling outlier', () => {
  // 1. Bare 2F deck (zero railings) detected when robot stands on 2F, still rejected without hint/stairs.
  const bareDeck: number[] = []
  for (let i = 0; i < 500; i++) bareDeck.push((i % 25) * 0.2, Math.floor(i / 25) * 0.2, 0.0)
  for (let i = 0; i < 500; i++) bareDeck.push((i % 25) * 0.2, Math.floor(i / 25) * 0.2, 2.0)
  assert.deepEqual(detectMapFloors(new Float32Array(bareDeck)), [])
  const withRobotOn2f = detectMapFloors(new Float32Array(bareDeck), { robotSurfaceZ: 1.95 })
  assert.deepEqual(withRobotOn2f.map(f => f.label), ['1F', '2F'])

  // 2. Bare 2F deck connected by a staircase (zero railings above 2F) detects 1F/2F.
  const deckWithStairs = [...bareDeck]
  for (let step = 1; step <= 10; step++) {
    const sx = 6.0 + step * 0.32
    const sz = step * 0.18
    for (let yi = 0; yi < 6; yi++) deckWithStairs.push(sx, yi * 0.2, sz)
  }
  assert.deepEqual(detectMapFloors(new Float32Array(deckWithStairs)).map(f => f.label), ['1F', '2F'])

  // 3. Closed single-floor room with full-height vertical walls + ceiling stays single-floor ([]).
  const walledRoom = [...bareDeck]
  for (let zi = 1; zi <= 9; zi++) {
    for (let i = 0; i < 20; i++) walledRoom.push(i * 0.25, 0.0, zi * 0.2)
  }
  assert.deepEqual(detectMapFloors(new Float32Array(walledRoom)), [])

  // 4. Live Three.js cloud layout (zOffset=1) detects 1F/2F without copying buffers.
  const liveThree: number[] = []
  for (let i = 0; i < deckWithStairs.length; i += 3) {
    liveThree.push(deckWithStairs[i], deckWithStairs[i + 2], -deckWithStairs[i + 1])
  }
  const liveFloors = detectMapFloors(new Float32Array(liveThree), { zOffset: 1, pointCount: liveThree.length / 3 })
  assert.deepEqual(liveFloors.map(f => f.label), ['1F', '2F'])

  // 5. High outlier inflating index.maxY must not disable single-floor ceiling skipping.
  const roomWithOutlier: number[] = []
  for (let xi = -8; xi <= 8; xi++) {
    for (let zi = -8; zi <= 8; zi++) {
      roomWithOutlier.push(xi * 0.25, 0.0, zi * 0.25)
      roomWithOutlier.push(xi * 0.25, 2.6, zi * 0.25)
    }
  }
  roomWithOutlier.push(10.0, 28.0, 10.0)
  const outlierCloud = cloud(...roomWithOutlier)
  const cam = new THREE.PerspectiveCamera(50, 16 / 9, 0.1, 100)
  const downRay = new THREE.Raycaster(new THREE.Vector3(0, 6.0, 3.0), new THREE.Vector3(0, -2.0, -1.0).normalize())
  const floorHit = pickNavigationPoint(downRay, [outlierCloud], 0.4, 'surface', {
    camera: cam,
    viewportHeight: 900,
    mapFloors: [],
  })
  assert.ok(floorHit)
  assert.ok(Math.abs(floorHit.y - 0.0) < 0.08, `expected floor hit y≈0 despite outlier maxY, got y=${floorHit.y}`)

  // 6. queryLocalGroundZ stays locked to sparse 2F (0.58 m to nearest 2F vertex) over dense 1F below.
  const sparse2f: number[] = []
  for (let xi = 0; xi <= 12; xi++) {
    for (let zi = 0; zi <= 12; zi++) {
      sparse2f.push(xi * 0.2, 0.0, -zi * 0.2)
    }
  }
  // Place sparse 2F slab points at r ≈ 0.58 m around (1.2, 1.2) while dense 1F is directly beneath.
  for (const [x, y] of [[0.62, 1.2], [1.78, 1.2], [1.2, 0.62], [1.2, 1.78]]) {
    sparse2f.push(x, 1.0, -y)
  }
  const sparse2fCloud = cloud(...sparse2f)
  const locked = queryLocalGroundZ(sparse2fCloud, 1.2, 1.2, 1.02)
  assert.ok(locked !== null && Math.abs(locked - 1.0) < 0.05, `expected sparse 2F lock ~1.0, got ${locked}`)
})

// P1-A: Dense 1F (0.15 m, y=0) + sparse 2F (0.45 m, y=2.0) with robot on 2F;
// top-down click at (0.225, 0.225) must hit 2F instead of piercing through to 1F,
// while oblique clicks on a flat floor keep tight-pass accuracy.
test('sparse 2F blocks 1F pierce', () => {
  const pts: number[] = []
  for (let xi = -10; xi <= 10; xi++) {
    for (let zi = -10; zi <= 10; zi++) {
      pts.push(xi * 0.15, 0.0, zi * 0.15)
    }
  }
  for (let xi = -4; xi <= 4; xi++) {
    for (let zi = -4; zi <= 4; zi++) {
      pts.push(xi * 0.45, 2.0, zi * 0.45)
    }
  }
  const stackedCloud = cloud(...pts)
  const floors = detectMapFloors(new Float32Array(pts), { zOffset: 1, robotSurfaceZ: 2.0 })
  assert.deepEqual(floors.map(f => f.label), ['1F', '2F'])

  const cam = new THREE.PerspectiveCamera(50, 16 / 9, 0.1, 100)
  const topDownRay = new THREE.Raycaster(new THREE.Vector3(0.225, 6.0, 0.225), new THREE.Vector3(0, -1, 0))
  const hit2f = pickNavigationPoint(topDownRay, [stackedCloud], 0.4, 'surface', {
    camera: cam,
    viewportHeight: 900,
    mapFloors: floors,
  })
  assert.ok(hit2f, 'expected sparse 2F click to return a hit')
  assert.ok(Math.abs(hit2f.y - 2.0) < 0.08, `expected sparse 2F y≈2.0, got y=${hit2f.y}`)

  // Oblique click on a flat single floor must keep tightHit rather than pulling toward the camera.
  const flatPts: number[] = []
  for (let xi = -10; xi <= 10; xi++) {
    for (let zi = -10; zi <= 10; zi++) {
      flatPts.push(xi * 0.20, 0.0, zi * 0.20)
    }
  }
  const flatCloud = cloud(...flatPts)
  const obliqueDir = new THREE.Vector3(0, -3.2, -12.0).normalize()
  const obliqueRay = new THREE.Raycaster(new THREE.Vector3(0, 3.2, 12.0), obliqueDir)
  const flatHit = pickNavigationPoint(obliqueRay, [flatCloud], 0.4, 'surface', {
    camera: cam,
    viewportHeight: 900,
    mapFloors: [],
  })
  assert.ok(flatHit)
  assert.ok(Math.abs(flatHit.z) < 0.55, `oblique flat click should stay near z=0, got z=${flatHit.z}`)
})

// P1-B: Closed room (floor z=0, 4 full walls, ceiling z=2.6) plus 3 spatially disconnected
// furniture surfaces (0.45, 0.80, 1.55) must stay single-floor and skip ceiling on top-down pick.
test('furniture rejects fake 2F', () => {
  const roomThree: number[] = []
  // Floor z=0 and ceiling z=2.6 over [-3, 3] x [-3, 3].
  for (let xi = -12; xi <= 12; xi++) {
    for (let zi = -12; zi <= 12; zi++) {
      roomThree.push(xi * 0.25, 0.0, zi * 0.25)
      roomThree.push(xi * 0.25, 2.6, zi * 0.25)
    }
  }
  // 4 full-height walls around the perimeter.
  for (let yi = 1; yi <= 12; yi++) {
    const h = yi * 0.20
    for (let i = -12; i <= 12; i++) {
      const s = i * 0.25
      roomThree.push(s, h, -3.0, s, h, 3.0, -3.0, h, s, 3.0, h, s)
    }
  }
  // 3 spatially disconnected horizontal surfaces: chair (0.45), table (0.80), shelf (1.55).
  const furniture: Array<[number, number, number]> = [
    [-1.8, -1.8, 0.45],
    [0.0, 0.0, 0.80],
    [1.8, 1.8, 1.55],
  ]
  for (const [cx, cz, h] of furniture) {
    for (let dx = -2; dx <= 2; dx++) {
      for (let dz = -2; dz <= 2; dz++) {
        roomThree.push(cx + dx * 0.12, h, cz + dz * 0.12)
      }
    }
  }

  const floors = detectMapFloors(new Float32Array(roomThree), { zOffset: 1 })
  assert.deepEqual(floors, [], 'disconnected furniture must not classify ceiling as 2F')

  const roomCloud = cloud(...roomThree)
  const cam = new THREE.PerspectiveCamera(50, 16 / 9, 0.1, 100)
  const topDownRay = new THREE.Raycaster(new THREE.Vector3(-0.75, 6.0, 0.75), new THREE.Vector3(0, -1, 0))
  const hit = pickNavigationPoint(topDownRay, [roomCloud], 0.4, 'surface', {
    camera: cam,
    viewportHeight: 900,
    mapFloors: floors,
  })
  assert.ok(hit, 'top-down click in closed room should land on floor')
  assert.ok(Math.abs(hit.y - 0.0) < 0.08, `expected floor y≈0 below ceiling, got y=${hit.y}`)
})
