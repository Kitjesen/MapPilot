import * as THREE from 'three'

export type CameraViewMode = 'orbit' | 'chase' | 'top'

export interface CameraFlyState {
  active: boolean
  startedAt: number
  durationMs: number
  fromPos: THREE.Vector3
  toPos: THREE.Vector3
  fromTarget: THREE.Vector3
  toTarget: THREE.Vector3
}

export function createCameraFlyState(): CameraFlyState {
  return {
    active: false,
    startedAt: 0,
    durationMs: 320,
    fromPos: new THREE.Vector3(),
    toPos: new THREE.Vector3(),
    fromTarget: new THREE.Vector3(),
    toTarget: new THREE.Vector3(),
  }
}

export function startCameraFly(
  state: CameraFlyState,
  camera: THREE.Camera,
  currentTarget: THREE.Vector3,
  nextPos: THREE.Vector3,
  nextTarget: THREE.Vector3,
  nowMs: number,
  durationMs = 320,
  reducedMotion = false,
): boolean {
  if (reducedMotion || durationMs <= 16) {
    camera.position.copy(nextPos)
    currentTarget.copy(nextTarget)
    state.active = false
    return false
  }
  state.fromPos.copy(camera.position)
  state.toPos.copy(nextPos)
  state.fromTarget.copy(currentTarget)
  state.toTarget.copy(nextTarget)
  state.startedAt = nowMs
  state.durationMs = durationMs
  state.active = true
  return true
}

/** Advance cubic-out camera fly-to. Returns true while still animating. */
export function stepCameraFly(
  state: CameraFlyState,
  camera: THREE.Camera,
  controlsTarget: THREE.Vector3,
  nowMs: number,
): boolean {
  if (!state.active) return false
  const rawT = Math.min(1, Math.max(0, (nowMs - state.startedAt) / Math.max(1, state.durationMs)))
  // Cubic ease-out: responsive takeoff with buttery damped landing.
  const ease = 1 - Math.pow(1 - rawT, 3)
  camera.position.lerpVectors(state.fromPos, state.toPos, ease)
  controlsTarget.lerpVectors(state.fromTarget, state.toTarget, ease)
  if (rawT >= 1) {
    state.active = false
    return false
  }
  return true
}

export interface ChaseCamState {
  initialized: boolean
  smoothedYaw: number
  smoothedPos: THREE.Vector3
}

export function createChaseCamState(): ChaseCamState {
  return {
    initialized: false,
    smoothedYaw: 0,
    smoothedPos: new THREE.Vector3(),
  }
}

function wrapAngleDelta(delta: number): number {
  let d = (delta + Math.PI) % (Math.PI * 2)
  if (d < 0) d += Math.PI * 2
  return d - Math.PI
}

const _desiredCamPos = new THREE.Vector3()
const _desiredTarget = new THREE.Vector3()

/**
 * Spring-damped third-person FSD Chase Camera following behind the quadruped's heading
 * and looking ahead along its travel direction (including vertical stair climbs).
 */
export function stepChaseCamera(
  state: ChaseCamState,
  camera: THREE.Camera,
  controlsTarget: THREE.Vector3,
  robotThreePos: THREE.Vector3,
  robotLingtuYaw: number,
  dtSec: number,
): boolean {
  const dt = Math.min(0.08, Math.max(0.004, dtSec))
  if (!state.initialized) {
    state.initialized = true
    state.smoothedYaw = robotLingtuYaw
    state.smoothedPos.copy(robotThreePos)
  } else {
    const yawAlpha = 1 - Math.exp(-dt * 4.2)
    const posAlpha = 1 - Math.exp(-dt * 9.0)
    const zAlpha = 1 - Math.exp(-dt * 5.0)
    state.smoothedYaw += wrapAngleDelta(robotLingtuYaw - state.smoothedYaw) * yawAlpha
    state.smoothedPos.x += (robotThreePos.x - state.smoothedPos.x) * posAlpha
    state.smoothedPos.z += (robotThreePos.z - state.smoothedPos.z) * posAlpha
    state.smoothedPos.y += (robotThreePos.y - state.smoothedPos.y) * zAlpha
  }

  // Forward unit vector in Three.js XZ from LingTu yaw: (cos(yaw), 0, -sin(yaw)).
  const fwdX = Math.cos(state.smoothedYaw)
  const fwdZ = -Math.sin(state.smoothedYaw)

  const backDist = 2.65
  const heightOffset = 1.55
  const lookAhead = 2.15
  const lookHeight = 0.32

  _desiredCamPos.set(
    state.smoothedPos.x - fwdX * backDist,
    state.smoothedPos.y + heightOffset,
    state.smoothedPos.z - fwdZ * backDist,
  )
  _desiredTarget.set(
    state.smoothedPos.x + fwdX * lookAhead,
    state.smoothedPos.y + lookHeight,
    state.smoothedPos.z + fwdZ * lookAhead,
  )

  const camAlpha = 1 - Math.exp(-dt * 6.5)
  camera.position.lerp(_desiredCamPos, camAlpha)
  controlsTarget.lerp(_desiredTarget, camAlpha)

  return (
    camera.position.distanceToSquared(_desiredCamPos) > 1e-5
    || controlsTarget.distanceToSquared(_desiredTarget) > 1e-5
  )
}
