import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'
import test from 'node:test'
import * as THREE from 'three'
import { createMotionTelemetryStream } from '../src/services/motionTelemetryStream.ts'
import { PathDisplayPool } from '../src/components/scene3d/layers/pathDisplay.ts'

test('motionTelemetryStream publishes high-rate odometry and paths outside React state', () => {
  const stream = createMotionTelemetryStream()
  let notifications = 0
  const unsub = stream.subscribe(() => { notifications++ })

  assert.equal(stream.getSnapshot().connected, false)
  stream.setConnected(true)
  stream.setConnected(true) // idempotent
  assert.equal(notifications, 1)

  stream.ingestOdometry({
    type: 'odometry', x: 1.5, y: -2.0, z: 0.35, yaw: 0.4, vx: 0.5, wz: 0.1,
    frame_id: 'map', ts: 100.2,
  }, 1000)
  assert.equal(stream.getSnapshot().odometrySeq, 1)
  assert.equal(stream.getSnapshot().odometry?.x, 1.5)
  assert.equal(stream.getSnapshot().odometryReceivedAtMs, 1000)

  stream.ingestLocalPath({
    type: 'local_path',
    points: [{ x: 0, y: 0, z: 0.35 }, { x: 1, y: 0, z: 0.35 }],
    frame_id: 'map',
    stamp_s: 100.2,
  })
  assert.equal(stream.getSnapshot().localPathSeq, 1)
  assert.equal(stream.getSnapshot().localPath?.points.length, 2)

  unsub()
  stream.ingestGlobalPath({
    type: 'global_path',
    points: [{ x: 0, y: 0, z: 0.35 }, { x: 5, y: 0, z: 0.35 }],
    frame_id: 'map',
  })
  assert.equal(stream.getSnapshot().globalPathSeq, 1)
  assert.equal(notifications, 3)
})

test('PathDisplayPool reuses GPU buffers, skips identical paths, and grows on demand', () => {
  const pool = new PathDisplayPool('local', 16)
  const initialCylinders = pool.group.children[0] as THREE.InstancedMesh
  const initialGeo = initialCylinders.geometry
  const initialMat = initialCylinders.material

  const pts = [{ x: 0, y: 0, z: 0.4 }, { x: 1, y: 0, z: 0.4 }, { x: 2, y: 1, z: 0.5 }]
  assert.equal(pool.update(pts, true), true)
  assert.equal(pool.group.visible, true)
  assert.equal((pool.group.children[0] as THREE.InstancedMesh).count, 2)
  assert.equal((pool.group.children[1] as THREE.InstancedMesh).count, 3)

  // Identical path with a fresh array reference skips GPU matrix writes.
  assert.equal(pool.update(pts.map(p => ({ ...p })), true), false)
  assert.equal(pool.group.children[0], initialCylinders)

  // New path within capacity reuses the exact same InstancedMesh, geometry, and material.
  assert.equal(pool.update([{ x: 0, y: 0, z: 0.4 }, { x: 3, y: 0, z: 0.4 }], true), true)
  assert.equal(pool.group.children[0], initialCylinders)
  assert.equal((pool.group.children[0] as THREE.InstancedMesh).geometry, initialGeo)
  assert.equal((pool.group.children[0] as THREE.InstancedMesh).material, initialMat)
  assert.equal((pool.group.children[0] as THREE.InstancedMesh).count, 1)

  // Growing beyond initial capacity reallocates InstancedMesh while keeping shared geometry/material.
  const longPts = Array.from({ length: 40 }, (_, i) => ({ x: i * 0.2, y: 0, z: 0.4 }))
  assert.equal(pool.update(longPts, true), true)
  const grown = pool.group.children[0] as THREE.InstancedMesh
  assert.equal(grown.count, 39)
  assert.equal(grown.geometry, initialGeo)
  assert.equal(grown.material, initialMat)

  // Invalid or hidden path hides without tearing down pool.
  assert.equal(pool.update([{ x: 0, y: 0 }, { x: Number.NaN, y: 0 }], true), true)
  assert.equal(pool.group.visible, false)
  assert.equal(pool.update([], false), false)

  pool.dispose()
})

test('GoalConfirmCard supports Enter confirm / Escape cancel and AgentConversation hides idle offline banner', () => {
  const goalCard = readFileSync(new URL('../src/components/scene/GoalConfirmCard.tsx', import.meta.url), 'utf8')
  assert.match(goalCard, /event\.key === 'Escape'[\s\S]*?onDismiss\(\)/)
  assert.match(goalCard, /event\.key === 'Enter'[\s\S]*?canConfirm[\s\S]*?onConfirm\(\)/)

  const hud = readFileSync(new URL('../src/components/scene/SceneHud.tsx', import.meta.url), 'utf8')
  assert.doesNotMatch(hud, />信号<\/span>/)
  assert.match(hud, /TELEMETRY_HZ_INTERVAL_MS = 200/)

  const chat = readFileSync(new URL('../src/components/AgentConversation.tsx', import.meta.url), 'utf8')
  assert.match(chat, /conversation\.open \|\| Boolean\(conversation\.options\)/)
})
