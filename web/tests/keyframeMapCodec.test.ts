import assert from 'node:assert/strict'
import test from 'node:test'
import * as THREE from 'three'

import {
  KFC1_HEADER_BYTES,
  KFC1_MAGIC,
  PGT1_ENTRY_BYTES,
  PGT1_HEADER_BYTES,
  PGT1_MAGIC,
  decodeKeyframeMapFrame,
  rosPoseToThree,
  type Pose7,
} from '../src/workers/keyframeMapCodec.ts'
import { KeyframeMapLayer } from '../src/components/scene3d/layers/keyframeMapLayer.ts'
import { lingtuToThree } from '../src/services/coordinateFrame.ts'

function encodeKfc1(
  epoch: number,
  kfId: number,
  scaleM: number,
  pose: Pose7,
  ptsI16: Array<[number, number, number]>,
): ArrayBuffer {
  const buf = new ArrayBuffer(KFC1_HEADER_BYTES + ptsI16.length * 6)
  const v = new DataView(buf)
  v.setUint32(0, KFC1_MAGIC, true)
  v.setUint32(4, epoch >>> 0, true)
  v.setUint32(8, Math.floor(epoch / 4294967296), true)
  v.setUint32(12, kfId, true)
  v.setUint32(16, ptsI16.length, true)
  v.setFloat32(20, scaleM, true)
  v.setFloat32(24, pose.x, true)
  v.setFloat32(28, pose.y, true)
  v.setFloat32(32, pose.z, true)
  v.setFloat32(36, pose.qx, true)
  v.setFloat32(40, pose.qy, true)
  v.setFloat32(44, pose.qz, true)
  v.setFloat32(48, pose.qw, true)
  const out = new Int16Array(buf, KFC1_HEADER_BYTES, ptsI16.length * 3)
  ptsI16.forEach(([x, y, z], i) => {
    out[i * 3] = x
    out[i * 3 + 1] = y
    out[i * 3 + 2] = z
  })
  return buf
}

function encodePgt1(
  epoch: number,
  rev: number,
  loops: number,
  entries: Array<Pose7 & { kfId: number }>,
): ArrayBuffer {
  const buf = new ArrayBuffer(PGT1_HEADER_BYTES + entries.length * PGT1_ENTRY_BYTES)
  const v = new DataView(buf)
  v.setUint32(0, PGT1_MAGIC, true)
  v.setUint32(4, epoch >>> 0, true)
  v.setUint32(8, Math.floor(epoch / 4294967296), true)
  v.setUint32(12, rev >>> 0, true)
  v.setUint32(16, Math.floor(rev / 4294967296), true)
  v.setUint32(20, loops, true)
  v.setUint32(24, loops, true)
  v.setUint32(28, entries.length, true)
  entries.forEach((e, i) => {
    const o = PGT1_HEADER_BYTES + i * PGT1_ENTRY_BYTES
    v.setUint32(o, e.kfId, true)
    v.setFloat32(o + 4, e.x, true)
    v.setFloat32(o + 8, e.y, true)
    v.setFloat32(o + 12, e.z, true)
    v.setFloat32(o + 16, e.qx, true)
    v.setFloat32(o + 20, e.qy, true)
    v.setFloat32(o + 24, e.qz, true)
    v.setFloat32(o + 28, e.qw, true)
  })
  return buf
}

test('rosPoseToThree matches exact 6-DoF ROS-to-Three rigid transform', () => {
  const qRos = new THREE.Quaternion().setFromEuler(new THREE.Euler(0.25, -0.35, 1.15, 'XYZ'))
  const pose: Pose7 = {
    x: 4.5,
    y: -2.25,
    z: 1.75,
    qx: qRos.x,
    qy: qRos.y,
    qz: qRos.z,
    qw: qRos.w,
  }
  const pBodyRos = new THREE.Vector3(2.0, -1.5, 0.75)
  const pWorldRos = pBodyRos.clone().applyQuaternion(qRos).add(new THREE.Vector3(pose.x, pose.y, pose.z))
  const expectedThree = lingtuToThree([pWorldRos.x, pWorldRos.y, pWorldRos.z])

  const localThree = new THREE.Vector3(...lingtuToThree([pBodyRos.x, pBodyRos.y, pBodyRos.z]))
  const tf = rosPoseToThree(pose)
  const mat = new THREE.Matrix4().compose(
    new THREE.Vector3(...tf.position),
    new THREE.Quaternion(...tf.quaternion),
    new THREE.Vector3(1, 1, 1),
  )
  const actualThree = localThree.applyMatrix4(mat)
  assert.ok(Math.abs(actualThree.x - expectedThree[0]) < 1e-5)
  assert.ok(Math.abs(actualThree.y - expectedThree[1]) < 1e-5)
  assert.ok(Math.abs(actualThree.z - expectedThree[2]) < 1e-5)
})

test('KeyframeMapLayer deforms 500 keyframes on loop closure with zero VBO reallocs', () => {
  const layer = new KeyframeMapLayer(0.32)
  const identity: Pose7 = { x: 0, y: 0, z: 0, qx: 0, qy: 0, qz: 0, qw: 1 }

  const N = 500
  for (let i = 0; i < N; i++) {
    const frame = decodeKeyframeMapFrame(
      encodeKfc1(1, i, 0.0025, { ...identity, x: i * 0.5 }, [[400, -200, 100], [800, 200, 300]]),
    )
    assert.equal(frame?.kind, 'chunk')
    if (frame?.kind === 'chunk') layer.upsertChunk(frame)
  }
  assert.equal(layer.chunkCount, N)
  assert.equal(layer.pointCount, N * 2)
  assert.equal(layer.geometryCreateCount, N)

  const entries = Array.from({ length: N }, (_, i) => ({
    kfId: i,
    x: i * 0.48,
    y: 0.3,
    z: 0.1,
    qx: 0,
    qy: 0,
    qz: 0,
    qw: 1,
  }))
  const t0 = performance.now()
  const table = decodeKeyframeMapFrame(encodePgt1(1, 12, 3, entries))
  assert.equal(table?.kind, 'pose_table')
  if (table?.kind === 'pose_table') layer.applyPoseTable(table)
  const dtMs = performance.now() - t0
  console.log(`[bench] webgl 500-keyframe PGT1 GPU matrix deformation: ${dtMs.toFixed(3)} ms (0 VBO reallocs)`)

  assert.equal(layer.geometryCreateCount, N)
  assert.equal(layer.chunkCount, N)

  const resetTable = decodeKeyframeMapFrame(encodePgt1(2, 0, 0, []))
  if (resetTable?.kind === 'pose_table') layer.applyPoseTable(resetTable)
  assert.equal(layer.chunkCount, 0)
  layer.dispose()
})
