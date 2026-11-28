import assert from 'node:assert/strict'
import test from 'node:test'

import { parseMapSceneAssets } from '../src/services/sceneAssets.ts'
import {
  parseSplatBuffer,
  sortSplatIndices,
  SPLAT_RECORD_BYTES,
} from '../src/components/scene3d/layers/gaussianSplatLayer.ts'
import {
  CLOUD_STRUCTURE_GLSL,
  CLOUD_STRUCTURE_GRADIENT,
  STRUCTURE_HEIGHT_COLORS,
} from '../src/services/cloudHeightColor.ts'

function packSplatRecord(
  pos: [number, number, number],
  scale: [number, number, number],
  rgba: [number, number, number, number],
  rotWxyz: [number, number, number, number],
): Uint8Array {
  const buf = new ArrayBuffer(SPLAT_RECORD_BYTES)
  const f32 = new Float32Array(buf, 0, 6)
  f32.set([...pos, ...scale])
  const u8 = new Uint8Array(buf, 24, 8)
  u8.set(rgba, 0)
  for (let i = 0; i < 4; i++) {
    u8[4 + i] = Math.max(0, Math.min(255, Math.round(rotWxyz[i] * 128 + 128)))
  }
  return new Uint8Array(buf)
}

test('parseMapSceneAssets validates payload shape and defaults coordinate frame', () => {
  assert.equal(parseMapSceneAssets(null), null)
  assert.equal(parseMapSceneAssets({ ok: false, name: 'office' }), null)

  const parsed = parseMapSceneAssets({
    ok: true,
    name: 'office',
    has_mesh: true,
    has_splat: true,
    has_pcd: true,
    mesh_url: '/api/v1/maps/office/scene.glb?v=1',
    splat_url: '/api/v1/maps/office/scene.splat?v=2',
    mesh_size_bytes: 2048,
    splat_size_bytes: 4096,
    coordinate_frame: 'gltf_yup',
    manifest: { schema_version: 1 },
  })
  assert.ok(parsed)
  assert.equal(parsed.has_mesh, true)
  assert.equal(parsed.has_splat, true)
  assert.equal(parsed.coordinate_frame, 'gltf_yup')
  assert.equal(parsed.mesh_url, '/api/v1/maps/office/scene.glb?v=1')
})

test('parseSplatBuffer decodes positions, colors, and rotated 3D covariance', () => {
  // Identity rotation with scales (0.2, 0.3, 0.4) -> diagonal covariance (0.04, 0.09, 0.16).
  const rec0 = packSplatRecord([1, 2, -3], [0.2, 0.3, 0.4], [255, 128, 64, 230], [1, 0, 0, 0])
  // 90 deg rotation around Z swaps X and Y variance: (0.09, 0.04, 0.16).
  const s = Math.SQRT1_2
  const rec1 = packSplatRecord([4, 5, 6], [0.2, 0.3, 0.4], [10, 20, 30, 255], [s, 0, 0, s])

  const merged = new Uint8Array(SPLAT_RECORD_BYTES * 2)
  merged.set(rec0, 0)
  merged.set(rec1, SPLAT_RECORD_BYTES)

  const parsed = parseSplatBuffer(merged.buffer)
  assert.equal(parsed.count, 2)
  assert.deepEqual(Array.from(parsed.positions.slice(0, 3)), [1, 2, -3])
  assert.deepEqual(Array.from(parsed.rgba.slice(0, 4)), [255, 128, 64, 230])

  assert.ok(Math.abs(parsed.covA[0] - 0.04) < 1e-4)
  assert.ok(Math.abs(parsed.covA[3] - 0.09) < 1e-4)
  assert.ok(Math.abs(parsed.covB[1] - 0.16) < 1e-4)

  // Rotated splat swapped X/Y diagonal entries.
  assert.ok(Math.abs(parsed.covA[4] - 0.09) < 2e-3)
  assert.ok(Math.abs(parsed.covA[7] - 0.04) < 2e-3)
  assert.ok(Math.abs(parsed.covB[5] - 0.16) < 2e-3)

  assert.throws(() => parseSplatBuffer(new ArrayBuffer(17)))
})

test('sortSplatIndices orders farthest splats first along camera forward axis', () => {
  const positions = new Float32Array([
    0, 0, -2,   // idx 0: depth along (0,0,-1) = +2
    0, 0, -10,  // idx 1: depth = +10 (farthest -> drawn first)
    0, 0, -5,   // idx 2: depth = +5
    0, 0, -1,   // idx 3: depth = +1 (nearest -> drawn last)
  ])
  const out = new Float32Array(4)
  sortSplatIndices(positions, 4, 0, 0, -1, out)
  assert.deepEqual(Array.from(out), [1, 2, 0, 3])
})

test('structural height color GLSL and gradient are well-formed', () => {
  assert.equal(STRUCTURE_HEIGHT_COLORS.length, 5)
  assert.ok(CLOUD_STRUCTURE_GRADIENT.startsWith('linear-gradient(to right,'))
  assert.ok(CLOUD_STRUCTURE_GLSL.includes('vec3 cloudStructureColor(float ratio)'))
})
