import * as THREE from 'three'
import assert from 'node:assert/strict'
import test from 'node:test'

import { createThunderV4Model } from '../src/components/scene3d/robot/thunderV4Model.ts'
import {
  THUNDER_V4_DISPLAY_SCALE,
  THUNDER_V4_MESH_FILES,
  THUNDER_V4_PHYSICAL_SIZE_M,
} from '../src/components/scene3d/robot/thunderV4ModelSpec.ts'
import {
  THUNDER_V4_JOINT_NAMES,
  parseRobotJointState,
  parseThunderV4JointState,
} from '../src/services/robotJointState.ts'
import { createJointTelemetryStream } from '../src/services/jointTelemetryStream.ts'

test('Thunder V4 viewer uses the real mesh set at the requested smaller display scale', () => {
  assert.equal(THUNDER_V4_DISPLAY_SCALE, 0.75)
  assert.deepEqual(THUNDER_V4_PHYSICAL_SIZE_M, {
    length: 0.86,
    width: 0.58,
    standingHeight: 0.68,
  })
  assert.equal(THUNDER_V4_MESH_FILES[0], 'base_link.STL')
  assert.equal(THUNDER_V4_MESH_FILES.length, 21)
  assert.equal(new Set(THUNDER_V4_MESH_FILES).size, THUNDER_V4_MESH_FILES.length)
})

test('Thunder V4 16-joint telemetry parses, articulates all joints, and anchors at body origin', () => {
  const groundedEvent = {
    type: 'joint_state',
    stamp: 100.5,
    source_age_s: 0.02,
    robot_model: 'thunder_v4',
    names: [...THUNDER_V4_JOINT_NAMES],
    position: [
      0, 0, 0,
      0, 0, 0,
      0, 0, 0,
      0, 0, 0,
      -0.65, 0.42, -2.99, 1.39,
    ],
    velocity: Array(16).fill(0),
    effort: Array(16).fill(0),
  }

  const parsed = parseThunderV4JointState(groundedEvent, 1000)
  assert.ok(parsed)
  assert.equal(parsed.robotModel, 'thunder_v4')
  assert.equal(parsed.jointCount, 16)
  assert.equal(parsed.positions.RL_foot_joint, 1.39)

  const stream = createJointTelemetryStream()
  assert.equal(stream.ingest(groundedEvent, 1000), true)
  assert.equal(stream.getSnapshot().sample?.robotModel, 'thunder_v4')
  assert.equal(parseRobotJointState(groundedEvent, 1000)?.jointCount, 16)

  const model = createThunderV4Model({ loadMeshes: false })
  const base = model.getObjectByName('thunder_v4:base')!
  assert.equal(model.userData.anchor, 'body')
  assert.equal(base.position.z, 0, 'base_link stays anchored at SLAM body origin')

  const wheel = model.getObjectByName('thunder_v4:joint:RL_foot_joint')!
  const wheelWorld = new THREE.Vector3()

  assert.equal(model.ingestJointState(parsed, 1000), true)
  assert.equal(model.jointStateStatus(1000), 'live')
  assert.equal(base.position.z, 0)
  assert.equal(wheel.userData.jointAngle, 1.39)
  model.updateMatrixWorld(true)
  wheel.getWorldPosition(wheelWorld)
  const groundedWheelY = wheelWorld.y

  // Standing pose extends wheels downward below base_link without lifting base_link itself.
  const standingSample = parseThunderV4JointState({
    ...groundedEvent,
    stamp: 101.0,
    position: [
      -0.1, -1.2, 2.7,
      0.1, 1.2, -2.7,
      0.1, 1.2, -2.7,
      -0.1, -1.2, 2.7,
      0, 0, 0, 0,
    ],
  }, 1500)!
  assert.equal(model.ingestJointState(standingSample, 1500), true)
  assert.equal(model.updateJointPose(1700), true)
  assert.equal(base.position.z, 0)
  model.updateMatrixWorld(true)
  wheel.getWorldPosition(wheelWorld)
  assert.ok(wheelWorld.y < groundedWheelY - 0.2, `standing pose lowers wheels below base, got ${wheelWorld.y} vs ${groundedWheelY}`)
})
