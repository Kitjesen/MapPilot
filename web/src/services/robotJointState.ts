export const GO2_JOINT_NAMES = [
  'FR_hip_joint', 'FR_thigh_joint', 'FR_calf_joint',
  'FL_hip_joint', 'FL_thigh_joint', 'FL_calf_joint',
  'RR_hip_joint', 'RR_thigh_joint', 'RR_calf_joint',
  'RL_hip_joint', 'RL_thigh_joint', 'RL_calf_joint',
] as const

export const THUNDER_V4_JOINT_NAMES = [
  'FR_hip_joint', 'FR_thigh_joint', 'FR_calf_joint',
  'FL_hip_joint', 'FL_thigh_joint', 'FL_calf_joint',
  'RR_hip_joint', 'RR_thigh_joint', 'RR_calf_joint',
  'RL_hip_joint', 'RL_thigh_joint', 'RL_calf_joint',
  'FR_foot_joint', 'FL_foot_joint', 'RR_foot_joint', 'RL_foot_joint',
] as const

export type Go2JointName = typeof GO2_JOINT_NAMES[number]
export type ThunderV4JointName = typeof THUNDER_V4_JOINT_NAMES[number]
export type RobotJointModel = 'go2' | 'thunder_v4'

export interface Go2JointStateEvent {
  type: 'joint_state'
  stamp: number
  source_age_s: number
  robot_model: 'go2'
  names: string[]
  position: number[]
  velocity: number[]
  effort: number[]
}

export interface Go2JointSample {
  stamp: number
  sourceAgeS: number
  receivedAtMs: number
  positions: Readonly<Record<Go2JointName, number>>
}

export interface RobotJointSample {
  robotModel: RobotJointModel
  jointCount: number
  stamp: number
  sourceAgeS: number
  receivedAtMs: number
  positions: Readonly<Record<string, number>>
}

export const GO2_JOINT_SOURCE_MAX_AGE_S = 0.5
export const THUNDER_V4_JOINT_SOURCE_MAX_AGE_S = 1.0

export type Go2JointSampleStatus = 'fallback' | 'live' | 'stale'

export function go2JointSampleStatus(
  sample: Go2JointSample | Pick<RobotJointSample, 'sourceAgeS' | 'receivedAtMs'> | null | undefined,
  nowMs: number,
  maxSourceAgeS = GO2_JOINT_SOURCE_MAX_AGE_S,
): Go2JointSampleStatus {
  if (!sample) return 'fallback'
  if (!Number.isFinite(nowMs) || !Number.isFinite(sample.receivedAtMs)
    || !Number.isFinite(sample.sourceAgeS)) return 'stale'
  const elapsedS = Math.max(0, nowMs - sample.receivedAtMs) / 1000
  return sample.sourceAgeS + elapsedS > maxSourceAgeS ? 'stale' : 'live'
}

export function robotJointSampleMaxAgeS(robotModel: RobotJointModel | undefined): number {
  return robotModel === 'thunder_v4' ? THUNDER_V4_JOINT_SOURCE_MAX_AGE_S : GO2_JOINT_SOURCE_MAX_AGE_S
}

export function robotJointSampleStatus(
  sample: RobotJointSample | null | undefined,
  nowMs: number,
): Go2JointSampleStatus {
  if (!sample) return 'fallback'
  return go2JointSampleStatus(sample, nowMs, robotJointSampleMaxAgeS(sample.robotModel))
}

const EXPECTED_GO2_NAMES = new Set<string>(GO2_JOINT_NAMES)
const EXPECTED_THUNDER_V4_NAMES = new Set<string>(THUNDER_V4_JOINT_NAMES)

function record(value: unknown): Record<string, unknown> | null {
  return value !== null && typeof value === 'object' ? value as Record<string, unknown> : null
}

function normalizeJointRobotModel(raw: unknown): RobotJointModel | null {
  if (typeof raw !== 'string') return null
  const normalized = raw.trim().toLowerCase()
  if (normalized === 'go2' || normalized === 'unitree/go2') return 'go2'
  if (normalized.includes('thunder')) return 'thunder_v4'
  return null
}

function parseJointSnapshot<TName extends string>(
  value: unknown,
  receivedAtMs: number,
  expectedModel: RobotJointModel,
  expectedNames: ReadonlySet<string>,
  maxSourceAgeS: number,
): { stamp: number; sourceAgeS: number; receivedAtMs: number; positions: Record<TName, number> } | null {
  const event = record(value)
  if (!event || event.type !== 'joint_state' || normalizeJointRobotModel(event.robot_model) !== expectedModel) return null
  if (!Number.isFinite(receivedAtMs)) return null
  if (typeof event.stamp !== 'number' || !Number.isFinite(event.stamp) || event.stamp <= 0) return null
  if (typeof event.source_age_s !== 'number' || !Number.isFinite(event.source_age_s)
    || event.source_age_s < 0 || event.source_age_s > maxSourceAgeS) return null
  if (!Array.isArray(event.names) || !Array.isArray(event.position)
    || !Array.isArray(event.velocity) || !Array.isArray(event.effort)
    || event.names.length !== expectedNames.size
    || event.position.length !== expectedNames.size) return null

  const names = event.names as unknown[]
  const positions = event.position as unknown[]
  const seen = new Set<string>()
  const mapped = {} as Record<TName, number>
  for (let index = 0; index < names.length; index++) {
    const name = names[index]
    const position = positions[index]
    if (typeof name !== 'string' || !expectedNames.has(name) || seen.has(name)
      || typeof position !== 'number' || !Number.isFinite(position)) return null
    seen.add(name)
    mapped[name as TName] = position
  }
  if (seen.size !== expectedNames.size) return null
  return {
    stamp: event.stamp,
    sourceAgeS: event.source_age_s,
    receivedAtMs,
    positions: mapped,
  }
}

/**
 * Validate one complete Go2 joint snapshot. Source freshness comes from the
 * backend-provided age so browser and robot wall clocks are never compared.
 */
export function parseGo2JointState(
  value: unknown,
  receivedAtMs: number,
  maxSourceAgeS = GO2_JOINT_SOURCE_MAX_AGE_S,
): Go2JointSample | null {
  return parseJointSnapshot<Go2JointName>(value, receivedAtMs, 'go2', EXPECTED_GO2_NAMES, maxSourceAgeS)
}

/** Validate one complete 16-joint Thunder V4 snapshot. */
export function parseThunderV4JointState(
  value: unknown,
  receivedAtMs: number,
  maxSourceAgeS = THUNDER_V4_JOINT_SOURCE_MAX_AGE_S,
): RobotJointSample | null {
  const parsed = parseJointSnapshot<ThunderV4JointName>(
    value, receivedAtMs, 'thunder_v4', EXPECTED_THUNDER_V4_NAMES, maxSourceAgeS,
  )
  if (!parsed) return null
  return {
    ...parsed,
    robotModel: 'thunder_v4',
    jointCount: THUNDER_V4_JOINT_NAMES.length,
  }
}

/** Parse a supported robot joint snapshot (Go2 12-DOF or Thunder V4 16-DOF). */
export function parseRobotJointState(
  value: unknown,
  receivedAtMs: number,
): RobotJointSample | null {
  const go2 = parseGo2JointState(value, receivedAtMs)
  if (go2) {
    return {
      ...go2,
      robotModel: 'go2',
      jointCount: GO2_JOINT_NAMES.length,
    }
  }
  return parseThunderV4JointState(value, receivedAtMs)
}
