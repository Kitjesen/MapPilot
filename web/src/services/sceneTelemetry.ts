import type { OdometryEvent, PathPoint } from '../types/index.ts'

type RecordValue = Record<string, unknown>

/** The coordinate era comes from the published session and SLAM reset identity. */
export function scenePoseEpoch(sessionId: unknown, localization: RecordValue | null | undefined): string | null {
  const session = typeof sessionId === 'string' && sessionId ? sessionId : null
  const runtime = typeof localization?.runtime_instance_id === 'string' && localization.runtime_instance_id
    ? localization.runtime_instance_id : null
  const jump = localization?.map_frame_jump_sequence
  const jumpSequence = typeof jump === 'number' && Number.isInteger(jump) && jump >= 0 ? jump : null
  const src = localization?.source_epoch
  const sourceEpoch = typeof src === 'number' && Number.isInteger(src) && src >= 0 ? src : null
  return session !== null || runtime !== null || jumpSequence !== null || sourceEpoch !== null
    ? JSON.stringify([session, runtime, jumpSequence, sourceEpoch]) : null
}

export function sceneTrailStorageKey(map: unknown, poseEpoch: string | null): string | null {
  return poseEpoch === null ? null : `lingtu.trail.${JSON.stringify([typeof map === 'string' ? map : null, poseEpoch])}`
}

export function freshSource(stamp: unknown, nowS: number, maxAgeS = 3): boolean {
  return typeof stamp === 'number' && Number.isFinite(stamp)
    && stamp > 0 && nowS - stamp <= maxAgeS && nowS - stamp >= -5
}

/** Compare poses in wall time when synced, or in source time when sim/pre-NTP hardware clock is confirmed fresh. */
export function freshScenePose(stamp: unknown, nowS: number, env: unknown,
  localization: RecordValue | null | undefined): boolean {
  if (env !== 'sim') {
    if (freshSource(stamp, nowS)) return true
    if (localization?.pose_fresh !== true) return false
  }
  const sourceStamp = localization?.ts
  const receivedStamp = localization?.diag_received_ts
  const raw = localization?.raw as RecordValue | null | undefined
  const sourceAge = raw?.source_data_age_s
  if (typeof sourceStamp !== 'number' || !Number.isFinite(sourceStamp) || sourceStamp <= 0
    || typeof receivedStamp !== 'number' || !Number.isFinite(receivedStamp) || receivedStamp <= 0
    || typeof sourceAge !== 'number' || !Number.isFinite(sourceAge) || sourceAge < 0) return false
  return freshSource(stamp, sourceStamp + sourceAge + Math.max(0, nowS - receivedStamp))
}

/** Compare robot telemetry in the Gateway clock, continuing to age after disconnect. */
export function estimateSceneTime(localNowS: number, snapshotStamp: unknown, receivedAtMs: number | null | undefined): number {
  if (typeof snapshotStamp !== 'number' || !Number.isFinite(snapshotStamp) || snapshotStamp <= 0
    || typeof receivedAtMs !== 'number' || !Number.isFinite(receivedAtMs) || receivedAtMs <= 0) return localNowS
  return snapshotStamp + Math.max(0, localNowS - receivedAtMs / 1000)
}

/** Native SLAM publishes map poses; the viewer never resolves runtime TF. */
export function projectScenePose(odom: OdometryEvent | null): OdometryEvent | null {
  return odom?.frame_id === 'map' && [odom.x, odom.y, odom.z ?? 0, odom.yaw].every(Number.isFinite) ? odom : null
}

/** A clicked map point uses its picked 3D height when provided, falling back to the map pose height. */
export function sceneRelocalizationSeed(
  x: number,
  y: number,
  mapPose: OdometryEvent | null,
  pickedZ?: number,
): { x: number; y: number; z: number; yaw: number } | null {
  if (!mapPose || mapPose.frame_id !== 'map' || !Number.isFinite(mapPose.yaw)) return null
  const z = typeof pickedZ === 'number' && Number.isFinite(pickedZ) ? pickedZ : mapPose.z
  if (typeof z !== 'number' || ![x, y, z].every(Number.isFinite)) return null
  return { x, y, z, yaw: mapPose.yaw }
}

/** Automatic matching targets the active runtime mode or session, not a manual selection. */
export function activeMapRelocalizationTarget(
  session: { active_map?: unknown } | null | undefined,
  mode?: { active_map?: unknown } | null,
): string | null {
  const source = mode !== undefined && mode !== null ? mode : session
  return typeof source?.active_map === 'string' && source.active_map ? source.active_map : null
}

export function projectScenePath(points: PathPoint[], frameId: unknown): PathPoint[] {
  return frameId === 'map' ? points : []
}

export function currentNativeLocalPath(native: RecordValue | null | undefined,
  connected: boolean, nowS: number): PathPoint[] {
  if (!connected || !native || !freshSource(native.stamp_s, nowS)) return []
  const local = native.last_local as RecordValue | undefined
  const tracking = local?.tracking as RecordValue | undefined
  if (tracking?.active !== true || !Array.isArray(native.local_path)) return []
  const points = native.local_path
    .map(p => Array.isArray(p) ? { x: p[0], y: p[1], z: p[2] ?? 0 } : p)
    .filter((p): p is PathPoint => p != null && Number.isFinite(p.x) && Number.isFinite(p.y))
  return projectScenePath(points, native.planning_frame_id)
}

function hasNonZeroTwist(value: unknown, threshold = 0.001): boolean {
  if (!value || typeof value !== 'object') return false
  const rec = value as RecordValue
  const linear = rec.linear as RecordValue | undefined
  const angular = rec.angular as RecordValue | undefined
  const nums = [rec.vx, rec.vy, rec.wz, linear?.x, linear?.y, angular?.z]
  return nums.some(v => typeof v === 'number' && Number.isFinite(v) && Math.abs(v) > threshold)
}

/** Detect active operator teleop/avoidance motion across Rust navd and Gateway snapshots. */
export function hasRequestedTeleopMotion(params: {
  connected: boolean
  nativeFresh: boolean
  nativeStatus: RecordValue | null | undefined
  cmdVel?: { active_source?: string; operator_motion?: RecordValue | null } | null
  avoidModeActive: boolean
  localPath: { points?: readonly unknown[]; stamp_s?: number | null } | null | undefined
  nowS: number
}): boolean {
  if (!params.connected) return false
  if (params.nativeFresh && params.nativeStatus) {
    const legacyTeleop = params.nativeStatus.teleop as RecordValue | undefined
    if (hasNonZeroTwist(legacyTeleop?.request)) return true
    if (params.nativeStatus.active_cmd_source === 'teleop') return true
    const opMotion = (params.cmdVel?.operator_motion ?? params.nativeStatus.operator_motion) as RecordValue | undefined
    const opStatus = opMotion?.status as RecordValue | undefined
    if (opStatus?.has_active_sample === true) return true
    if (hasNonZeroTwist(opMotion?.teleop_output)) return true
    const mode = params.nativeStatus.control_mode
    if ((mode === 'teleop_avoid' || mode === 'teleop') && hasNonZeroTwist(params.nativeStatus.final_cmd_vel)) {
      return true
    }
  }
  if (
    params.avoidModeActive
    && Array.isArray(params.localPath?.points)
    && params.localPath.points.length > 0
    && freshSource(params.localPath.stamp_s, params.nowS)
  ) {
    return true
  }
  return false
}

export function scanCanStandAlone(scan: { count: number; frameId: string | null; epoch: number | null },
  map: { count: number; frameId: string | null; epoch: number | null }): boolean {
  return map.count === 0 && scan.count > 0 && scan.frameId === 'map' && scan.epoch !== null
    && (map.epoch === null || (map.epoch === scan.epoch && (map.frameId === null || map.frameId === 'map')))
}
