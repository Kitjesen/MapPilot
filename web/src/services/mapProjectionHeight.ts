import { GO2_URDF } from '../components/scene3d/robot/go2UrdfSpec.ts'
import { GO2_STANDING_JOINTS } from '../components/scene3d/robot/go2Model.ts'

const MAP_PROJECTION_SURFACE_OFFSET_M = 0.012

function jointOriginZ(name: string): number {
  return Math.abs(GO2_URDF.joints.find(joint => joint.name === name)!.origin.xyz[2])
}

const GO2_THIGH_LENGTH_M = jointOriginZ('FL_calf_joint')
const GO2_CALF_LENGTH_M = jointOriginZ('FL_foot_joint')

/** Nominal body-origin-to-foot-center distance; a display reference, not measured ground. */
export const NOMINAL_GO2_FOOT_OFFSET_M =
  GO2_THIGH_LENGTH_M * Math.cos(GO2_STANDING_JOINTS.thigh)
  + GO2_CALF_LENGTH_M * Math.cos(GO2_STANDING_JOINTS.thigh + GO2_STANDING_JOINTS.calf)

/** Thunder V4 nominal standing body-origin-to-ground offset (matches field floor measurement). */
export const NOMINAL_THUNDER_V4_FOOT_OFFSET_M = 0.39

export function nominalFootOffsetM(
  robotModel: 'go2' | 'thunder_v4' | undefined,
): number | null {
  if (robotModel === 'go2') return NOMINAL_GO2_FOOT_OFFSET_M
  if (robotModel === 'thunder_v4') return NOMINAL_THUNDER_V4_FOOT_OFFSET_M
  return null
}

/**
 * Place the non-physical 2D observation projection beneath a valid robot pose.
 * This changes display depth only; the source grid origin remains authoritative.
 */
export function mapProjectionDisplayZ(
  originZ: number,
  robotZ: number,
  robotModel: 'go2' | 'thunder_v4' | undefined,
  robotValid: boolean,
): number {
  const sourceDisplayZ = originZ + MAP_PROJECTION_SURFACE_OFFSET_M
  const footOffset = nominalFootOffsetM(robotModel)
  if (footOffset === null || !robotValid || !Number.isFinite(robotZ)) return sourceDisplayZ
  return Math.min(
    sourceDisplayZ,
    robotZ - footOffset + MAP_PROJECTION_SURFACE_OFFSET_M,
  )
}

/**
 * Shift body-height paths down to floor display height by comparing the path point
 * nearest to (robotX, robotY) against robotZ, so climbing ramps/stairs keeps the shift stable.
 */
export function trajectoryZShift(
  points: ReadonlyArray<{ x: number; y: number; z?: number | null }>,
  robotModel: 'go2' | 'thunder_v4' | undefined,
  robotValid: boolean,
  robotX: number,
  robotY: number,
  robotZ: number,
): number {
  const footOffset = nominalFootOffsetM(robotModel)
  if (footOffset === null || !robotValid || !Number.isFinite(robotZ) || points.length === 0) return 0
  let refZ: number | null | undefined = points[0].z
  if (Number.isFinite(robotX) && Number.isFinite(robotY)) {
    let bestDistSq = Infinity
    for (let i = 0; i < points.length; i++) {
      const p = points[i]
      if (!Number.isFinite(p.x) || !Number.isFinite(p.y) || typeof p.z !== 'number' || !Number.isFinite(p.z)) continue
      const dx = p.x - robotX
      const dy = p.y - robotY
      const distSq = dx * dx + dy * dy
      if (
        distSq < bestDistSq - 1e-4
        || (Math.abs(distSq - bestDistSq) <= 1e-4 && Math.abs(p.z - robotZ) < Math.abs((refZ ?? Infinity) - robotZ))
      ) {
        bestDistSq = distSq
        refZ = p.z
      }
    }
  }
  if (typeof refZ === 'number' && Number.isFinite(refZ) && Math.abs(refZ - robotZ) < 0.25) {
    return -footOffset
  }
  return 0
}

/** A risk overlay shares the displayed base plane; its query height is unchanged. */
export function riskProjectionDisplayZ(
  originZ: number, robotZ: number, robotModel: 'go2' | 'thunder_v4' | undefined,
  robotValid: boolean, underlayZ?: number,
): number {
  return (underlayZ ?? mapProjectionDisplayZ(originZ, robotZ, robotModel, robotValid)) + 0.006
}
