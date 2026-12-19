import assert from 'node:assert/strict'
import test from 'node:test'
import * as THREE from 'three'
import {
  computeFloorExplodeOffset,
  MAX_EXPLODE_FLOORS,
  packFloorElevations,
  unexplodeWorldZ,
} from '../src/components/scene3d/layers/floorExplode.ts'
import { setCloudFloorExplode, setHeightColorRange } from '../src/components/scene3d/layers/heightColor.ts'
import { updateCloudHeightRange } from '../src/components/scene3d/layers/layerUtils.ts'
import { createEdlPostPass } from '../src/components/scene3d/layers/edlPass.ts'
import { computeSpatialRulerMetrics } from '../src/components/scene3d/layers/spatialRuler.ts'
import {
  createCameraFlyState,
  createChaseCamState,
  startCameraFly,
  stepCameraFly,
  stepChaseCamera,
} from '../src/components/scene3d/cameraRig.ts'
import { pickNavigationPoint, type MapFloorLevel } from '../src/components/scene3d/goalPicking.ts'

const THREE_FLOORS: MapFloorLevel[] = [
  { index: 0, label: '1F', z: 0.0, minZ: -0.35, maxZ: 2.4 },
  { index: 1, label: '2F', z: 3.6, minZ: 3.25, maxZ: 6.0 },
  { index: 2, label: '3F', z: 7.2, minZ: 6.85, maxZ: 9.6 },
]

test('floorExplode maps stories cleanly and unexplodeWorldZ inverts with sub-millimeter precision', () => {
  assert.equal(computeFloorExplodeOffset(0.0, THREE_FLOORS, 3.4), 0)
  assert.equal(computeFloorExplodeOffset(3.6, THREE_FLOORS, 3.4), 3.4)
  assert.equal(computeFloorExplodeOffset(7.2, THREE_FLOORS, 3.4), 6.8)
  assert.equal(computeFloorExplodeOffset(7.2, THREE_FLOORS, 0), 0)

  // Stair transition between 1F and 2F must be strictly monotone and invertible.
  for (const worldZ of [0, 1.5, 3.2, 3.4, 3.6, 5.1, 6.9, 7.2, 8.5]) {
    const visualZ = worldZ + computeFloorExplodeOffset(worldZ, THREE_FLOORS, 3.4)
    const recovered = unexplodeWorldZ(visualZ, THREE_FLOORS, 3.4)
    assert.ok(Math.abs(recovered - worldZ) < 1e-3, `roundtrip failed for z=${worldZ}: got ${recovered}`)
  }

  const packed = new Float32Array(MAX_EXPLODE_FLOORS)
  assert.equal(packFloorElevations(THREE_FLOORS, packed), 3)
  assert.deepEqual(Array.from(packed.subarray(0, 3)).map(v => Math.round(v * 10) / 10), [0, 3.6, 7.2])
})

test('pickNavigationPoint un-explodes dense multi-floor hits and estimates ramp normals', () => {
  const verts: number[] = []
  // 1F slab at y=0, 2F slab at y=3.6, plus a 30-degree ramp at x in [6..10].
  for (let gx = -2; gx <= 2; gx += 0.25) {
    for (let gz = -2; gz <= 2; gz += 0.25) {
      verts.push(gx, 0.0, gz)
      verts.push(gx, 3.6, gz)
    }
  }
  const slope = Math.tan(Math.PI / 6)
  for (let gx = 6; gx <= 10; gx += 0.2) {
    for (let gz = -1; gz <= 1; gz += 0.2) {
      verts.push(gx, (gx - 6) * slope, gz)
    }
  }
  const geo = new THREE.BufferGeometry()
  geo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(verts), 3))
  const points = new THREE.Points(geo, new THREE.PointsMaterial())

  // With explodeGap = 3.4, visual 2F sits at y = 7.0; aim a horizontal ray at y = 7.0 -> recovers true y = 3.6!
  const rayExploded = new THREE.Raycaster(
    new THREE.Vector3(-4, 7.0, 0),
    new THREE.Vector3(1, 0, 0).normalize(),
  )
  const explodedHit = pickNavigationPoint(rayExploded, [points], 0, 'surface', {
    mapFloors: THREE_FLOORS,
    explodeGap: 3.4,
  })
  assert.ok(explodedHit, 'exploded 2F slab must be pickable')
  assert.ok(Math.abs(explodedHit.y - 3.6) < 0.05, `expected physical 2F z=3.6, got ${explodedHit.y}`)

  // Aim downward onto the 30-degree ramp at x=8 -> normal tilts along (-sin30, cos30, 0).
  const normal = new THREE.Vector3()
  const rayRamp = new THREE.Raycaster(
    new THREE.Vector3(8, 6, 0),
    new THREE.Vector3(0, -1, 0),
  )
  const rampHit = pickNavigationPoint(rayRamp, [points], 0, 'surface', {
    outSurfaceNormal: normal,
  })
  assert.ok(rampHit, 'ramp must be pickable')
  assert.ok(normal.y > 0.7 && normal.y < 0.92, `expected ~30deg tilted normal, got (${normal.toArray().join(',')})`)
  assert.ok(normal.x < -0.35, `expected negative X normal on +X incline, got ${normal.x}`)

  geo.dispose()
  ;(points.material as THREE.Material).dispose()
})

test('spatial ruler calculates exact 3D distance, deltaZ, and slope angle', () => {
  const m = computeSpatialRulerMetrics({ x: 0, y: 0, z: 0 }, { x: 3, y: 4, z: 5 })
  assert.ok(Math.abs(m.horizontalDistanceM - 5) < 1e-9)
  assert.ok(Math.abs(m.deltaZM - 5) < 1e-9)
  assert.ok(Math.abs(m.directDistanceM - Math.hypot(5, 5)) < 1e-9)
  assert.ok(Math.abs(m.slopeDeg - 45) < 1e-9)
})

test('cameraRig smoothly completes fly-to and chase camera tracks behind heading', () => {
  const camera = new THREE.PerspectiveCamera(48, 1.6, 0.05, 200)
  camera.position.set(0, 5, 5)
  const target = new THREE.Vector3(0, 0, 0)

  const fly = createCameraFlyState()
  const moving = startCameraFly(fly, camera, target, new THREE.Vector3(10, 8, 10), new THREE.Vector3(4, 2, 4), 100, 300, false)
  assert.equal(moving, true)
  assert.equal(stepCameraFly(fly, camera, target, 250), true)
  assert.ok(camera.position.x > 5 && camera.position.x < 10)
  assert.equal(stepCameraFly(fly, camera, target, 450), false)
  assert.ok(camera.position.distanceTo(new THREE.Vector3(10, 8, 10)) < 1e-6)
  assert.ok(target.distanceTo(new THREE.Vector3(4, 2, 4)) < 1e-6)

  // Reduced motion snaps immediately.
  const snapped = startCameraFly(fly, camera, target, new THREE.Vector3(1, 2, 3), new THREE.Vector3(0, 0, 0), 500, 300, true)
  assert.equal(snapped, false)
  assert.equal(camera.position.x, 1)

  // FSD chase cam positioned behind yaw=0 (+X forward) -> camera behind at -X, looking ahead at +X.
  const chase = createChaseCamState()
  for (let i = 0; i < 40; i++) {
    stepChaseCamera(chase, camera, target, new THREE.Vector3(5, 1.2, 0), 0, 0.03)
  }
  assert.ok(camera.position.x < 3.0, `chase cam should sit behind robot (+X), got x=${camera.position.x}`)
  assert.ok(target.x > 6.5, `chase cam should look ahead of robot (+X), got target.x=${target.x}`)
  assert.ok(camera.position.y > 2.2, `chase cam should sit above robot elevation, got y=${camera.position.y}`)
})

test('heightColor explode/LOD uniforms update in-place without recompiling and coexist with fade clipping', () => {
  const geo = new THREE.BufferGeometry()
  geo.setAttribute('position', new THREE.BufferAttribute(new Float32Array([0, 0, 0, 1, 3.6, 0]), 3))
  const mat = new THREE.PointsMaterial({ transparent: false, depthWrite: true })
  const pts = new THREE.Points(geo, mat)

  setHeightColorRange(mat, 0, 7.2, true, 'structure', true)
  setCloudFloorExplode(mat, THREE_FLOORS, 3.4, 2)
  updateCloudHeightRange(pts, -1, 2, 'fade')

  const shader = {
    uniforms: {} as Record<string, { value: unknown }>,
    vertexShader: THREE.ShaderLib.points.vertexShader,
    fragmentShader: THREE.ShaderLib.points.fragmentShader,
  } as Parameters<THREE.PointsMaterial['onBeforeCompile']>[0]
  mat.onBeforeCompile(shader, {} as THREE.WebGLRenderer)

  const uExplode = shader.uniforms.uFloorExplode.value as THREE.Vector4
  assert.equal(uExplode.x, 3.4)
  assert.equal(uExplode.y, 3)
  assert.equal(uExplode.z, 2)
  assert.match(shader.vertexShader, /computeFloorExplodeOffset/)
  assert.match(shader.fragmentShader, /cloudStructureColor/)
  assert.match(shader.fragmentShader, /diffuseColor\.a \*= 1\.0 - smoothstep/)

  const versionBefore = mat.version
  const keyBefore = mat.customProgramCacheKey()
  setCloudFloorExplode(mat, THREE_FLOORS, 0, 1)
  assert.equal(uExplode.x, 0)
  assert.equal(uExplode.z, 1)
  assert.equal(mat.version, versionBefore)
  assert.equal(mat.customProgramCacheKey(), keyBefore)

  geo.dispose()
  mat.dispose()
})

test('createEdlPostPass falls back cleanly to direct rendering when WebGL2 is unavailable', () => {
  let directCalls = 0
  const fakeRenderer = {
    capabilities: { isWebGL2: false },
    render() { directCalls++ },
  } as unknown as THREE.WebGLRenderer
  const pass = createEdlPostPass(fakeRenderer, 800, 600, 1)
  assert.equal(pass.isSupported(), false)
  pass.render(fakeRenderer, new THREE.Scene(), new THREE.PerspectiveCamera())
  assert.equal(directCalls, 1)
  pass.dispose()
})

test('avatar wheel travel and mesh fallback', async () => {
  const { createQuadrupedAvatar } = await import('../src/components/scene3d/robot/quadrupedAvatar.ts')
  const { createThunderV4Model } = await import('../src/components/scene3d/robot/thunderV4Model.ts')

  const avatar = createQuadrupedAvatar()
  const wheels: THREE.Object3D[] = []
  avatar.traverse(obj => {
    if (obj.children.length === 3 && obj.position.y < -0.25) wheels.push(obj)
  })
  assert.equal(wheels.length, 4)
  const before = wheels[0].rotation.z
  avatar.spinWheels(0.72)
  assert.ok(Math.abs(wheels[0].rotation.z - (before - 10)) < 1e-6)

  // Verify single HEAD probe rejects text/html SPA fallback without firing 21 STL GETs.
  const calls: Array<{ url: string; method: string }> = []
  const origFetch = globalThis.fetch
  globalThis.fetch = (async (input: RequestInfo | URL, init?: RequestInit) => {
    calls.push({ url: String(input), method: init?.method ?? 'GET' })
    return new Response('<html></html>', {
      status: 200,
      headers: { 'content-type': 'text/html; charset=utf-8' },
    })
  }) as typeof fetch
  try {
    const model = createThunderV4Model({ loadMeshes: true })
    await new Promise(resolve => setTimeout(resolve, 15))
    assert.equal(calls.length, 1)
    assert.equal(calls[0].method, 'HEAD')
    assert.match(calls[0].url, /base_link\.STL$/)
    model.cancelLoading()
  } finally {
    globalThis.fetch = origFetch
  }
})

test('EDL color, floor initialization, and double-click direct-go', async () => {
  const { readFileSync } = await import('node:fs')
  const edlSrc = readFileSync(new URL('../src/components/scene3d/layers/edlPass.ts', import.meta.url), 'utf8')
  const sceneSrc = readFileSync(new URL('../src/components/Scene3D.tsx', import.meta.url), 'utf8')
  const pointersSrc = readFileSync(new URL('../src/components/scene3d/useScenePointers.ts', import.meta.url), 'utf8')
  const sceneViewSrc = readFileSync(new URL('../src/components/SceneView.tsx', import.meta.url), 'utf8')

  assert.match(edlSrc, /#include <colorspace_fragment>/)
  const createMapIdx = sceneSrc.indexOf('createSavedMapLayer(displayMapFlat')
  const explodeEffectIdx = sceneSrc.lastIndexOf('setCloudFloorExplode(pts.material')
  assert.ok(createMapIdx > 0 && explodeEffectIdx > createMapIdx, 'setCloudFloorExplode effect must run after createSavedMapLayer')
  assert.match(sceneSrc, /spinFallbackWheels\?\.\(forwardDelta\)/)
  assert.match(pointersSrc, /directGo\?\.\(wx, wy, wz, mode\)/)
  assert.equal((sceneViewSrc.match(/<CommandPalette\b/g) ?? []).length, 1, 'CommandPalette must be mounted only once')
})

// P2-D: Robot explode shift must use foot surface height (pose.z - footOffset) so stair step #11 stays grounded.
test('stair robot keeps foot explode', async () => {
  const { readFileSync } = await import('node:fs')
  const floors: MapFloorLevel[] = [
    { index: 0, label: '1F', z: 0.0, minZ: -0.35, maxZ: 1.45 },
    { index: 1, label: '2F', z: 1.8, minZ: 1.45, maxZ: 4.2 },
  ]
  const surfaceZ = 1.2375
  const bodyZ = 1.6775
  const footOffset = bodyZ - surfaceZ
  assert.equal(computeFloorExplodeOffset(bodyZ - footOffset, floors, 3.4), 0)
  assert.ok(computeFloorExplodeOffset(bodyZ, floors, 3.4) > 3.0, 'using bodyZ would detach robot on step #11')

  const sceneSrc = readFileSync(new URL('../src/components/Scene3D.tsx', import.meta.url), 'utf8')
  const poseIdx = sceneSrc.indexOf('if (pose) {')
  const poseSlice = sceneSrc.slice(poseIdx, poseIdx + 400)
  const footIdx = poseSlice.indexOf('const footOffset =')
  const shiftIdx = poseSlice.indexOf('computeFloorExplodeOffset(pose.z - footOffset,')
  assert.ok(footIdx > 0 && shiftIdx > footIdx, 'Scene3D must compute footOffset before pose explode shift')
})
