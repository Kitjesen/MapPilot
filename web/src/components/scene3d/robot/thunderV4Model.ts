import * as THREE from 'three'
import { STLLoader } from 'three/examples/jsm/loaders/STLLoader.js'

import {
  THUNDER_V4_JOINT_NAMES,
  THUNDER_V4_JOINT_SOURCE_MAX_AGE_S,
  go2JointSampleStatus,
  type Go2JointSampleStatus,
  type RobotJointSample,
  type ThunderV4JointName,
} from '../../../services/robotJointState.ts'
import { THUNDER_V4_DISPLAY_SCALE } from './thunderV4ModelSpec.ts'
import { createQuadrupedAvatar, type QuadrupedAvatar } from './quadrupedAvatar.ts'

type Vec3 = readonly [number, number, number]

interface LegSpec {
  prefix: 'fr' | 'fl' | 'rr' | 'rl'
  hipFile: string
  hipPosition: Vec3
  hipAxis: Vec3
  hipAngle: number
  thighPosition: Vec3
  thighAxis: Vec3
  thighAngle: number
  calfPosition: Vec3
  calfAxis: Vec3
  calfAngle: number
  footPosition: Vec3
  footAxis: Vec3
}

const LEGS: readonly LegSpec[] = [
  { prefix: 'fr', hipFile: 'fr_hip_link.STL', hipPosition: [0.249499, -0.0649956, 0.08105], hipAxis: [-1, 0, 0], hipAngle: -0.1, thighPosition: [0.078, -0.0795, 0], thighAxis: [0, 1, 0], thighAngle: -1.2, calfPosition: [-0.249452, -0.0695, -0.01655], calfAxis: [0, 1, 0], calfAngle: 2.7, footPosition: [0.240758, -0.0729, 0.0305], footAxis: [0, 1, 0] },
  { prefix: 'fl', hipFile: 'fl_hip_Link.STL', hipPosition: [0.249499, 0.0650044, 0.08105], hipAxis: [-1, 0, 0], hipAngle: 0.1, thighPosition: [0.078, 0.0795, 0], thighAxis: [0, -1, 0], thighAngle: 1.2, calfPosition: [-0.249478, 0.0695, -0.01615], calfAxis: [0, -1, 0], calfAngle: -2.7, footPosition: [0.240809, 0.0729, 0.0301], footAxis: [0, -1, 0] },
  { prefix: 'rr', hipFile: 'rr_hip_Link.STL', hipPosition: [-0.249501, -0.0649956, 0.08105], hipAxis: [1, 0, 0], hipAngle: 0.1, thighPosition: [-0.078, -0.0795, 0], thighAxis: [0, 1, 0], thighAngle: 1.2, calfPosition: [0.249452, -0.0695, -0.01655], calfAxis: [0, 1, 0], calfAngle: -2.7, footPosition: [-0.240758, -0.0729, 0.0305], footAxis: [0, 1, 0] },
  { prefix: 'rl', hipFile: 'rl_hip_Link.STL', hipPosition: [-0.249501, 0.0650044, 0.08105], hipAxis: [1, 0, 0], hipAngle: -0.1, thighPosition: [-0.078, 0.0795, 0], thighAxis: [0, -1, 0], thighAngle: -1.2, calfPosition: [0.249452, 0.0695, -0.01655], calfAxis: [0, -1, 0], calfAngle: 2.7, footPosition: [-0.240758, 0.0729, 0.0305], footAxis: [0, -1, 0] },
]

const SENSOR_LINKS = [
  { file: 'lidar1_Link.STL', position: [0.4028760749, 0, 0.0582019451] as Vec3, quaternion: [1.492568566e-15, -0.9238795325, -6.182421429e-16, -0.3826834324] as const },
  { file: 'camera1_Link.STL', position: [0.4233588004, -0.000496203, 0.1137071496] as Vec3, quaternion: [0.405579788, -0.5792279659, 0.5792279648, -0.4055797873] as const },
  { file: 'lidar2_Link.STL', position: [-0.3063799256, 0, 0.1941716889] as Vec3, quaternion: [1.615544574e-15, 0, 0, -1] as const },
  { file: 'camera2_Link.STL', position: [-0.4259093184, 0, 0.0790135977] as Vec3, quaternion: [0.7070918521, -0.00459746036, -0.7070918352, -0.004594863066] as const },
] as const

const THUNDER_HEADING_OFFSET_M = 0.24
const JOINT_INTERP_MIN_MS = 16
const JOINT_INTERP_MAX_MS = 120
const JOINT_INTERP_DEFAULT_MS = 67

export type ThunderV4Model = THREE.Group & {
  cancelLoading: () => void
  ingestJointState: (sample: RobotJointSample, nowMs: number) => boolean
  updateJointPose: (nowMs: number) => boolean
  jointStateStatus: (nowMs: number) => Go2JointSampleStatus
  spinFallbackWheels?: (distanceDeltaM: number) => void
}

interface JointFrame {
  frame: THREE.Group
  axis: THREE.Vector3
}

function joint(parent: THREE.Object3D, position: Vec3, axis?: Vec3, angle = 0): THREE.Group {
  const group = new THREE.Group()
  group.position.set(...position)
  if (axis && angle !== 0) group.quaternion.setFromAxisAngle(new THREE.Vector3(...axis).normalize(), angle)
  parent.add(group)
  return group
}

function loadMesh(
  loader: STLLoader,
  parent: THREE.Object3D,
  filename: string,
  material: THREE.Material,
  isCancelled: () => boolean,
  onLoaded?: () => void,
): void {
  loader.load(
    `/robot/meshes/${encodeURIComponent(filename)}`,
    geometry => {
      if (isCancelled()) {
        geometry.dispose()
        return
      }
      geometry.computeVertexNormals()
      const mesh = new THREE.Mesh(geometry, material)
      mesh.name = `thunder-v4:${filename}`
      parent.add(mesh)
      onLoaded?.()
    },
    undefined,
    error => {
      if (!isCancelled()) console.warn(`Thunder V4 mesh unavailable: ${filename}`, error)
    },
  )
}

/** Build the Thunder V4 URDF tree anchored at the published body/base origin with 16-joint articulation. */
export function createThunderV4Model(
  options?: { loadMeshes?: boolean; onMeshLoaded?: () => void },
): ThunderV4Model {
  const shouldLoadMeshes = options?.loadMeshes ?? typeof window !== 'undefined'
  const onMeshLoaded = options?.onMeshLoaded
  const displayRoot = new THREE.Group() as ThunderV4Model
  displayRoot.name = 'thunder-v4-urdf-model'
  displayRoot.scale.setScalar(THUNDER_V4_DISPLAY_SCALE)
  displayRoot.userData.anchor = 'body'
  displayRoot.userData.loadState = 'ready'
  displayRoot.userData.jointTelemetry = false
  displayRoot.userData.jointPose = 'nominal-standing'

  // URDF/STL is X-forward, Y-left, Z-up. Scene3D is X-forward, Y-up, Z-right.
  const urdfRoot = new THREE.Group()
  urdfRoot.rotation.x = -Math.PI / 2
  displayRoot.add(urdfRoot)

  // Anchor base_link at [0, 0, 0] to match SLAM's body/base_link pose without double-lifting.
  const base = joint(urdfRoot, [0, 0, 0])
  base.name = 'thunder_v4:base'
  const loader = shouldLoadMeshes ? new STLLoader() : null
  const bodyMaterial = new THREE.MeshStandardMaterial({ color: 0xdbe7f5, roughness: 0.58, metalness: 0.18 })
  const wheelMaterial = new THREE.MeshStandardMaterial({ color: 0x202735, roughness: 0.9 })
  const sensorMaterial = new THREE.MeshStandardMaterial({ color: 0x38bdf8, emissive: 0x082f49, roughness: 0.5 })

  let cancelled = false
  const isCancelled = () => cancelled
  displayRoot.cancelLoading = () => {
    cancelled = true
  }

  const fallback: QuadrupedAvatar = createQuadrupedAvatar()
  // Align procedural fallback (+X forward, +Y up) into URDF base frame (+X forward, +Z up).
  fallback.rotation.x = Math.PI / 2
  fallback.scale.setScalar(1 / THUNDER_V4_DISPLAY_SCALE)
  base.add(fallback)
  displayRoot.spinFallbackWheels = (distanceDeltaM: number) => {
    if (fallback.visible) fallback.spinWheels(distanceDeltaM)
  }

  const pendingMeshLoads: Array<() => void> = []
  const queueMeshLoad = (
    parent: THREE.Object3D,
    filename: string,
    material: THREE.Material,
    onLoaded?: () => void,
  ) => {
    if (!loader) return
    pendingMeshLoads.push(() => loadMesh(loader, parent, filename, material, isCancelled, onLoaded))
  }

  queueMeshLoad(base, 'base_link.STL', bodyMaterial, () => {
    fallback.visible = false
    onMeshLoaded?.()
  })

  const measuredJoints = new Map<ThunderV4JointName, JointFrame>()
  const nominalAngles = {} as Record<ThunderV4JointName, number>

  const registerJoint = (name: ThunderV4JointName, frame: THREE.Group, rawAxis: Vec3, initialAngle: number) => {
    const axis = new THREE.Vector3(...rawAxis).normalize()
    frame.name = `thunder_v4:joint:${name}`
    frame.userData.jointAngle = initialAngle
    measuredJoints.set(name, { frame, axis })
    nominalAngles[name] = initialAngle
  }

  for (const leg of LEGS) {
    const prefix = leg.prefix.toUpperCase() as 'FR' | 'FL' | 'RR' | 'RL'
    const hip = joint(base, leg.hipPosition, leg.hipAxis, leg.hipAngle)
    registerJoint(`${prefix}_hip_joint`, hip, leg.hipAxis, leg.hipAngle)
    queueMeshLoad(hip, leg.hipFile, bodyMaterial, onMeshLoaded)

    const thigh = joint(hip, leg.thighPosition, leg.thighAxis, leg.thighAngle)
    registerJoint(`${prefix}_thigh_joint`, thigh, leg.thighAxis, leg.thighAngle)
    queueMeshLoad(thigh, `${leg.prefix}_thigh_Link.STL`, bodyMaterial, onMeshLoaded)

    const calf = joint(thigh, leg.calfPosition, leg.calfAxis, leg.calfAngle)
    registerJoint(`${prefix}_calf_joint`, calf, leg.calfAxis, leg.calfAngle)
    queueMeshLoad(calf, `${leg.prefix}_calf_Link.STL`, bodyMaterial, onMeshLoaded)

    const foot = joint(calf, leg.footPosition, leg.footAxis, 0)
    registerJoint(`${prefix}_foot_joint`, foot, leg.footAxis, 0)
    queueMeshLoad(foot, `${leg.prefix}_foot_Link.STL`, wheelMaterial, onMeshLoaded)
  }

  for (const sensor of SENSOR_LINKS) {
    const link = joint(base, sensor.position)
    const [w, x, y, z] = sensor.quaternion
    link.quaternion.set(x, y, z, w)
    queueMeshLoad(link, sensor.file, sensorMaterial, onMeshLoaded)
  }

  // Probe once before firing 21 STL fetches so gateways without /robot/meshes produce zero 404/HTML parse noise.
  if (loader && typeof fetch === 'function') {
    void fetch('/robot/meshes/base_link.STL', { method: 'HEAD' })
      .then(resp => {
        if (isCancelled() || !resp.ok) return
        const contentType = resp.headers.get('content-type')?.toLowerCase() ?? ''
        if (contentType.includes('text/html')) return
        for (const run of pendingMeshLoads) run()
      })
      .catch(() => { /* Keep sculpted procedural avatar silently when mesh endpoint is absent. */ })
  }

  const heading = new THREE.ArrowHelper(
    new THREE.Vector3(1, 0, 0),
    new THREE.Vector3(0.22, THUNDER_HEADING_OFFSET_M, 0),
    0.42,
    0xffffff,
    0.12,
    0.07,
  )
  displayRoot.add(heading)

  let lastStampS: number | null = null
  let receivedAtMs: number | null = null
  let sourceAgeS = 0
  let transitionStartMs = 0
  let transitionDurationMs = JOINT_INTERP_DEFAULT_MS
  let hasMeasuredPose = false
  const current = { ...nominalAngles }
  const start = { ...nominalAngles }
  const target = { ...nominalAngles }

  const applyAngle = (name: ThunderV4JointName, angle: number) => {
    const entry = measuredJoints.get(name)!
    entry.frame.quaternion.setFromAxisAngle(entry.axis, angle)
    entry.frame.userData.jointAngle = angle
  }

  displayRoot.jointStateStatus = nowMs => {
    if (receivedAtMs === null) return 'fallback'
    return go2JointSampleStatus(
      { sourceAgeS, receivedAtMs },
      nowMs,
      THUNDER_V4_JOINT_SOURCE_MAX_AGE_S,
    )
  }

  displayRoot.updateJointPose = nowMs => {
    if (!Number.isFinite(nowMs) || receivedAtMs === null
      || displayRoot.jointStateStatus(nowMs) === 'stale') return false
    const progress = Math.max(0, Math.min(1, (nowMs - transitionStartMs) / transitionDurationMs))
    for (const name of THUNDER_V4_JOINT_NAMES) {
      current[name] = start[name] + (target[name] - start[name]) * progress
      applyAngle(name, current[name])
    }
    return true
  }

  displayRoot.ingestJointState = (sample, nowMs) => {
    if (sample.robotModel !== 'thunder_v4') return false
    if (!Number.isFinite(nowMs) || !Number.isFinite(sample.stamp)
      || !Number.isFinite(sample.receivedAtMs)
      || go2JointSampleStatus(sample, nowMs, THUNDER_V4_JOINT_SOURCE_MAX_AGE_S) === 'stale'
      || (lastStampS !== null && sample.stamp <= lastStampS)) return false
    for (const name of THUNDER_V4_JOINT_NAMES) {
      if (!Number.isFinite(sample.positions[name])) return false
    }
    if (hasMeasuredPose) displayRoot.updateJointPose(nowMs)
    const previousReceipt = receivedAtMs
    for (const name of THUNDER_V4_JOINT_NAMES) {
      start[name] = current[name]
      target[name] = sample.positions[name]
    }
    lastStampS = sample.stamp
    receivedAtMs = sample.receivedAtMs
    sourceAgeS = sample.sourceAgeS
    transitionStartMs = nowMs
    transitionDurationMs = previousReceipt === null
      ? JOINT_INTERP_DEFAULT_MS
      : Math.max(JOINT_INTERP_MIN_MS, Math.min(
          JOINT_INTERP_MAX_MS, sample.receivedAtMs - previousReceipt,
        ))
    if (!hasMeasuredPose) {
      for (const name of THUNDER_V4_JOINT_NAMES) {
        current[name] = target[name]
        start[name] = target[name]
        applyAngle(name, current[name])
      }
      hasMeasuredPose = true
    }
    displayRoot.userData.jointTelemetry = true
    displayRoot.userData.jointPose = 'measured'
    return true
  }

  return displayRoot
}
