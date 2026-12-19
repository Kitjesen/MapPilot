import { useEffect, useRef, useState, useCallback } from 'react'
import * as api from '../services/api'
import { observeAuthoritativeTruth } from '../services/authoritativeTruth'
import { latestNavigationStatus } from '../services/navigationStatus'
import type {
  AgentStreamEvent,
  AppBootstrapResponse,
  AppCapabilitiesResponse,
  ExploringEvent,
  GlobalPathEvent,
  LocalPathEvent,
  LocationsResponse,
  MapSceneEvent,
  OdometryEvent,
  SafetyStateEvent,
  SceneGraphEvent,
  NativeTraversabilityEvent,
  SSEState,
  SSEEvent,
  StateResponse,
} from '../types'
import { mergeMapSceneElevation } from '../services/mapSceneState.ts'
import { createJointTelemetryStream } from '../services/jointTelemetryStream.ts'
import { createMotionTelemetryStream } from '../services/motionTelemetryStream.ts'

// Re-export types for backward compatibility
export type {
  OdometryEvent,
  SafetyStateEvent,
  SceneGraphEvent,
  PingEvent,
  SnapshotEvent,
  SafetyEvent,
  NavigationStatusEvent,
  LeaseEvent,
  CommandAckEvent,
  EvalEvent,
  DialogueEvent,
  GnssFusionEvent,
  SlamDiagnosticEvent,
  SlamDriftEvent,
  ExploringEvent,
  SlamStatusEvent,
  RobotStatusEvent,
  GlobalPathEvent,
  MapCloudEvent,
  MapSceneEvent,
  NativeTraversabilityEvent,
  AgentMessageEvent,
  AgentTurnEvent,
  AgentApprovalEvent,
  AgentStreamEvent,
  PathPoint,
  SSEEvent,
  SSEState,
} from '../types'

const INITIAL_STATE: SSEState = {
  odometry: null,
  safetyState: null,
  sceneGraph: null,
  slamStatus: null,
  robotStatus: null,
  globalPath: null,
  localPath: null,
  mapCloud: null,
  mapScene: null,
  session: null,
  mode: null,
  navigationStatus: null,
  waypointMission: null,
  inspectionTaskEvent: null,
  lease: null,
  commandAck: null,
  locations: null,
  stateSnapshot: null,
  stateSnapshotReceivedAt: null,
  traffic: null,
  nativeTraversability: null,
  agentMessage: null,
  visualServoStatus: null,
  gnssFusion: null,
  slamDiag: null,
  slamDrift: null,
  exploring: null,
  evalEvent: null,
  dialogue: null,
  lastHeartbeat: null,
  lastEventId: null,
  missedEvents: 0,
  reconnects: 0,
  lastError: null,
  lastRefreshAt: null,
  lastRefreshReason: null,
  refreshError: null,
  authoritativeStateSeen: false,
  lastTruthAt: null,
  truthError: null,
  connected: false,
  events: [],
}

const TRAFFIC_REFRESH_MS = 5000
const AUTHORITATIVE_TRUTH_REFRESH_MS = 3000
const PERIODIC_MOVING_SYNC_MS = 1000
const PERIODIC_IDLE_SYNC_MS = 1000
const PERIODIC_COALESCE_WINDOW_MS = 50
type SnapshotRefreshMode = 'full' | 'auxiliary' | 'truth'
const REFRESH_MODE_PRIORITY: Record<SnapshotRefreshMode, number> = {
  truth: 0,
  auxiliary: 1,
  full: 2,
}

function mergeRefreshMode(a: SnapshotRefreshMode, b: SnapshotRefreshMode): SnapshotRefreshMode {
  return REFRESH_MODE_PRIORITY[b] > REFRESH_MODE_PRIORITY[a] ? b : a
}

interface PendingPeriodicPatch {
  hasOdometry: boolean
  odometry: OdometryEvent | null
  odometryEvent?: SSEEvent
  slamStatus?: SSEState['slamStatus']
  slamDiag?: SSEState['slamDiag']
  navigationStatus?: SSEState['navigationStatus']
  navigationStatusEvent?: SSEEvent
  lastEventId: number | null
}

function odometryMoved(prev: OdometryEvent | null, next: OdometryEvent | null): boolean {
  if (!prev || !next) return prev !== next
  if (Math.abs(next.vx ?? 0) > 0.02 || Math.abs(next.wz ?? 0) > 0.05) return true
  return Math.abs(next.x - prev.x) > 0.01
    || Math.abs(next.y - prev.y) > 0.01
    || Math.abs((next.z ?? 0) - (prev.z ?? 0)) > 0.01
    || Math.abs(next.yaw - prev.yaw) > 0.02
}

function appendBoundedEvents(existing: SSEEvent[], added: SSEEvent[]): SSEEvent[] {
  if (added.length === 0) return existing
  return existing.length + added.length <= 100
    ? [...existing, ...added]
    : [...existing.slice(-(100 - added.length)), ...added]
}

function isNewerOdometry(prev: OdometryEvent | null, next: OdometryEvent | null): boolean {
  if (!next) return true
  if (!prev) return true
  if (typeof prev.ts === 'number' && typeof next.ts === 'number' && prev.frame_id === next.frame_id) {
    // Tolerate backward clock jumps (> 2s from NTP step or sim/SLAM restart) so poses never freeze.
    if (prev.ts - next.ts > 2.0) return true
    return next.ts >= prev.ts
  }
  return true
}

function isStaleSnapshotTs(prevTs: number | null, nextTs: number): boolean {
  if (prevTs === null) return false
  // Backward jump > 2s indicates NTP correction or server restart, not an out-of-order stale frame.
  if (prevTs - nextTs > 2.0) return false
  return nextTs < prevTs
}

function navStatusMateriallyChanged(
  prev: SSEState['navigationStatus'],
  next: SSEState['navigationStatus'],
): boolean {
  if (!prev || !next) return prev !== next
  return prev.task?.state !== next.task?.state
    || prev.task?.task_id !== next.task?.task_id
    || prev.task?.reason !== next.task?.reason
    || prev.goal_admission?.state !== next.goal_admission?.state
    || prev.control?.authority !== next.control?.authority
    || prev.control?.resume_required !== next.control?.resume_required
    || prev.motion?.permission !== next.motion?.permission
    || prev.motion?.observation !== next.motion?.observation
    || prev.motion?.stop_confirmation !== next.motion?.stop_confirmation
    || prev.motion?.reason !== next.motion?.reason
}

const TERMINAL_OR_IDLE_NAV_STATES = new Set(['IDLE', 'SUCCESS', 'FAILED', 'CANCELLED'])

function navTaskState(nav: SSEState['navigationStatus']): string {
  return typeof nav?.task?.state === 'string' ? nav.task.state.trim().toUpperCase() : ''
}

function navClearsGlobalPath(
  prev: SSEState['navigationStatus'],
  next: SSEState['navigationStatus'],
): boolean {
  if (!next) return false
  const nextState = navTaskState(next)
  if (TERMINAL_OR_IDLE_NAV_STATES.has(nextState)) return true
  const prevTaskId = prev?.task?.task_id ?? null
  const nextTaskId = next.task?.task_id ?? null
  if (prevTaskId && nextTaskId && prevTaskId !== nextTaskId) return true
  if (nextState === 'PLANNING' && prevTaskId !== nextTaskId) return true
  return false
}

function modeKeyFrom(
  mode: SSEState['mode'] | null | undefined,
  session?: { active_map?: unknown; runtime_mode?: unknown; product?: unknown } | null,
): { mode: string; activeMap: string | null } | null {
  if (mode && typeof mode.mode === 'string') {
    return { mode: mode.mode, activeMap: mode.active_map ?? null }
  }
  if (!session) return null
  const m = typeof session.runtime_mode === 'string' && session.runtime_mode
    ? session.runtime_mode
    : typeof session.product === 'string' && session.product
      ? session.product
      : null
  const activeMap = typeof session.active_map === 'string' && session.active_map ? session.active_map : null
  if (m === null && activeMap === null) return null
  return { mode: m ?? '', activeMap }
}

function modeOrMapChanged(
  prev: { mode: string; activeMap: string | null } | null,
  next: { mode: string; activeMap: string | null } | null,
): boolean {
  if (!prev || !next) return false
  const modeDiff = prev.mode !== '' && next.mode !== '' && prev.mode !== next.mode
  return modeDiff || prev.activeMap !== next.activeMap
}

function slamDiagChangeKey(data: Record<string, unknown> | undefined): string {
  const rp = isRecord(data?.relocalization_progress) ? data.relocalization_progress : null
  const rpPct = typeof rp?.progress === 'number' && Number.isFinite(rp.progress)
    ? Math.round(Math.max(0, Math.min(1, rp.progress)) * 100)
    : ''
  return `${String(data?.state ?? '')}|${String(data?.localizer_health ?? '')}|${String(rp?.active ?? '')}|${String(rp?.phase ?? '')}|${String(rp?.attempt ?? '')}|${rpPct}`
}

function isRecord(value: unknown): value is Record<string, unknown> {
  return typeof value === 'object' && value !== null
}

function snapshotModeFrom(payload: unknown): SSEState['mode'] {
  if (!isRecord(payload)) return null
  const raw = isRecord(payload.mode) ? payload.mode : null
  if (!raw || typeof raw.mode !== 'string') return null
  return raw as unknown as NonNullable<SSEState['mode']>
}

function latestModeSnapshot(
  prev: SSEState['mode'],
  next: SSEState['mode'],
): SSEState['mode'] {
  if (!next) return prev
  if (!prev) return next
  if (
    typeof prev.updated_at === 'number'
    && Number.isFinite(prev.updated_at)
    && typeof next.updated_at === 'number'
    && Number.isFinite(next.updated_at)
    && next.updated_at < prev.updated_at
    && prev.updated_at - next.updated_at <= 60
  ) {
    return prev
  }
  return next
}

function finiteNumber(value: unknown, fallback = 0): number {
  return typeof value === 'number' && Number.isFinite(value) ? value : fallback
}

function optionalString(value: unknown): string | null {
  return typeof value === 'string' && value.length > 0 ? value : null
}

function sameOriginHttpPath(value: unknown): string | null {
  if (typeof value !== 'string' || value.length === 0) return null
  const origin = typeof window !== 'undefined' && window.location?.origin
    ? window.location.origin
    : 'http://localhost'
  try {
    const parsed = new URL(value, origin)
    if (parsed.origin !== origin) return null
    return `${parsed.pathname}${parsed.search}`
  } catch {
    return null
  }
}

function endpointPath(
  capabilities: AppCapabilitiesResponse | null,
  group: string,
  name: string,
): string | null {
  return sameOriginHttpPath(capabilities?.endpoints?.[group]?.[name]?.path)
}

function trafficEndpointFrom(
  bootstrap: AppBootstrapResponse | null,
  capabilities: AppCapabilitiesResponse | null,
): string | null {
  return (
    sameOriginHttpPath(bootstrap?.links?.traffic)
    ?? sameOriginHttpPath(bootstrap?.traffic?.client_policy?.traffic_endpoint)
    ?? sameOriginHttpPath(capabilities?.links?.traffic)
    ?? endpointPath(capabilities, 'app', 'traffic')
  )
}

function snapshotOdometry(snapshot: StateResponse): OdometryEvent | null {
  const raw = isRecord(snapshot.localization) ? snapshot.localization.odometry : null
  if (!isRecord(raw)) return null
  if (typeof raw.x !== 'number' || typeof raw.y !== 'number') return null
  return {
    type: 'odometry',
    x: raw.x,
    y: raw.y,
    z: finiteNumber(raw.z),
    yaw: finiteNumber(raw.yaw),
    orientation: Array.isArray(raw.orientation) && raw.orientation.length === 4
      && raw.orientation.every(v => typeof v === 'number' && Number.isFinite(v))
      ? raw.orientation as [number, number, number, number] : null,
    vx: finiteNumber(raw.vx),
    wz: finiteNumber(raw.wz),
    session_distance_m: finiteNumber(raw.session_distance_m),
    session_distance_source: typeof raw.session_distance_source === 'string'
      ? raw.session_distance_source
      : null,
    frame_id: optionalString(raw.frame_id),
    child_frame_id: optionalString(raw.child_frame_id),
    ts: finiteNumber(raw.ts ?? raw.stamp_s),
  }
}

function snapshotSafety(snapshot: StateResponse): SafetyStateEvent | null {
  const raw = snapshot.safety
  const navEstop = snapshot.navigation?.motion?.permission === 'ESTOPPED'
  if (!isRecord(raw)) {
    return navEstop ? { type: 'safety_state', estop: true, level: '2' } : null
  }
  const level = raw.level
  const estop = Boolean(raw.estop || raw.stop_active || level === 2 || level === '2' || navEstop)
  return {
    type: 'safety_state',
    estop,
    level: typeof level === 'string' ? level : String(level ?? 'unknown'),
  }
}

function syncSafetyFromNavigation(
  current: SafetyStateEvent | null,
  nav: SSEState['navigationStatus'],
): SafetyStateEvent | null {
  const permission = nav?.motion?.permission
  if (permission === 'ESTOPPED') {
    return current?.estop ? current : { type: 'safety_state', estop: true, level: '2' }
  }
  if ((permission === 'CLEAR' || permission === 'HELD') && current?.estop) {
    return { type: 'safety_state', estop: false, level: '0' }
  }
  return current
}

function snapshotExploring(raw: unknown): ExploringEvent | null {
  if (!isRecord(raw)) return null
  const state = optionalString(raw.state)
  const route = optionalString(raw.route)
  const mapId = optionalString(raw.map_id)
  const runId = optionalString(raw.run_id) ?? optionalString(raw.exploration_run_id)
  const reason = optionalString(raw.reason)
  const active = typeof raw.active === 'boolean'
    ? raw.active
    : typeof raw.exploring === 'boolean'
      ? raw.exploring
      : state !== null
        ? ['admitted', 'running', 'pausing', 'planning', 'executing', 'recovering'].includes(state.toLowerCase())
        : undefined
  if (active === undefined && state === null && route === null && runId === null) return null
  return { type: 'exploring', active, state, route, map_id: mapId, run_id: runId, reason }
}

function snapshotSceneGraph(scene: Awaited<ReturnType<typeof api.fetchSceneGraph>>): SceneGraphEvent {
  return {
    type: 'scene_graph',
    frame_id: scene.frame_id ?? null,
    stamp_s: scene.ts ?? null,
    objects: scene.objects
      .filter(obj => typeof obj.x === 'number' && typeof obj.y === 'number')
      .map(obj => ({
        id: obj.id ?? obj.label,
        label: obj.label,
        x: obj.x as number,
        y: obj.y as number,
        z: typeof obj.z === 'number' ? obj.z : undefined,
        confidence: typeof obj.confidence === 'number' ? obj.confidence : 0.5,
      })),
  }
}

export function useSSE(url: string = '/api/v1/events', enabled = true) {
  const [jointTelemetry] = useState(createJointTelemetryStream)
  const [motionTelemetry] = useState(createMotionTelemetryStream)
  const [state, setState] = useState<SSEState>(() => ({ ...INITIAL_STATE, jointTelemetry, motionTelemetry }))
  const poseRef = useRef<OdometryEvent | null>(null)
  const poseListenersRef = useRef<Set<(odom: OdometryEvent | null) => void> | null>(null)
  const lastSyncedOdomRef = useRef<OdometryEvent | null>(null)
  const lastPeriodicSyncRef = useRef(-Infinity)
  const periodicDeadlineRef = useRef(Infinity)
  const periodicFlushTimer = useRef<ReturnType<typeof setTimeout> | null>(null)
  const pendingPeriodicRef = useRef<PendingPeriodicPatch | null>(null)
  const lastSlamStatusModeRef = useRef<string | null>(null)
  const lastSlamDiagKeyRef = useRef<string>('')
  const lastNavStatusRef = useRef<SSEState['navigationStatus']>(null)
  const lastModeRef = useRef<{ mode: string; activeMap: string | null } | null>(null)
  const lastSnapshotTsRef = useRef<number | null>(null)
  const lastSyncedLocalPathStampRef = useRef<number | null>(null)
  const pendingRefreshRef = useRef<{ reason: string; mode: SnapshotRefreshMode } | null>(null)
  const inFlightRefreshModeRef = useRef<SnapshotRefreshMode | null>(null)
  const queuedRefreshRef = useRef<{ reason: string; mode: SnapshotRefreshMode } | null>(null)
  const esRef = useRef<EventSource | null>(null)
  const reconnectTimer = useRef<ReturnType<typeof setTimeout> | null>(null)
  const refreshTimer = useRef<ReturnType<typeof setTimeout> | null>(null)
  const initialSnapshotFallbackTimer = useRef<ReturnType<typeof setTimeout> | null>(null)
  const trafficTimer = useRef<ReturnType<typeof setInterval> | null>(null)
  const truthTimer = useRef<ReturnType<typeof setInterval> | null>(null)
  const refreshInFlight = useRef<Promise<string | null> | null>(null)
  const trafficInFlight = useRef(false)
  const trafficDiscoveryInFlight = useRef(false)
  const trafficEndpointRef = useRef<string | null>(null)
  const mountedRef = useRef(true)
  // Responses from a stopped connection must not update a restarted session.
  const connectionEpoch = useRef(0)
  const everConnectedRef = useRef(false)
  const initialSnapshotSeenRef = useRef(false)
  const lastEventIdRef = useRef<number | null>(null)
  const lastReliableSeqRef = useRef<number | null>(null)
  const connectRef = useRef<() => void>(() => { })
  const refreshRef = useRef<(reason: string, mode?: SnapshotRefreshMode) => void>(() => { })
  const agentListenersRef = useRef<Set<(event: AgentStreamEvent) => void> | null>(null)

  const emitPose = useCallback((nextOdom: OdometryEvent | null, receivedAtMs: number) => {
    poseRef.current = nextOdom
    motionTelemetry.ingestOdometry(nextOdom, receivedAtMs)
    const listeners = poseListenersRef.current
    if (listeners && listeners.size > 0) {
      for (const listener of [...listeners]) {
        try {
          listener(nextOdom)
        } catch {
          // Isolate subscriber failures so SSE ingestion continues.
        }
      }
    }
  }, [motionTelemetry])

  const subscribePose = useCallback((listener: (odom: OdometryEvent | null) => void) => {
    const listeners = poseListenersRef.current ?? (poseListenersRef.current = new Set())
    listeners.add(listener)
    return () => {
      listeners.delete(listener)
    }
  }, [])

  const clearPeriodicFlush = useCallback(() => {
    if (periodicFlushTimer.current) {
      clearTimeout(periodicFlushTimer.current)
      periodicFlushTimer.current = null
    }
    periodicDeadlineRef.current = Infinity
    pendingPeriodicRef.current = null
  }, [])

  const takePendingPeriodic = useCallback((): PendingPeriodicPatch | null => {
    if (periodicFlushTimer.current) {
      clearTimeout(periodicFlushTimer.current)
      periodicFlushTimer.current = null
    }
    periodicDeadlineRef.current = Infinity
    const pending = pendingPeriodicRef.current
    pendingPeriodicRef.current = null
    return pending
  }, [])

  const applyPeriodicPatch = useCallback((
    base: SSEState,
    pending: PendingPeriodicPatch,
  ): { patch: Partial<SSEState>; events: SSEEvent[]; lastEventId: number | null } => {
    const patch: Partial<SSEState> = {}
    const events: SSEEvent[] = []
    if (pending.hasOdometry && isNewerOdometry(base.odometry, pending.odometry)) {
      patch.odometry = pending.odometry
      lastSyncedOdomRef.current = pending.odometry
      if (pending.odometryEvent) events.push(pending.odometryEvent)
    }
    if (pending.slamStatus) {
      patch.slamStatus = pending.slamStatus
      events.push(pending.slamStatus)
    }
    if (pending.slamDiag) {
      patch.slamDiag = pending.slamDiag
      events.push(pending.slamDiag)
    }
    if (pending.navigationStatus) {
      const prevNav = base.navigationStatus
      const nextNav = latestNavigationStatus(prevNav, pending.navigationStatus)
      patch.navigationStatus = nextNav
      if (nextNav && 'waypoint_mission' in nextNav) {
        patch.waypointMission = nextNav.waypoint_mission ?? null
      }
      if (navClearsGlobalPath(prevNav, nextNav)) {
        patch.globalPath = null
      }
      const nextSafety = syncSafetyFromNavigation(base.safetyState, nextNav)
      if (nextSafety !== base.safetyState) patch.safetyState = nextSafety
      lastNavStatusRef.current = nextNav
      if (pending.navigationStatusEvent) events.push(pending.navigationStatusEvent)
    }
    return { patch, events, lastEventId: pending.lastEventId }
  }, [])

  const flushPeriodicState = useCallback(() => {
    periodicFlushTimer.current = null
    periodicDeadlineRef.current = Infinity
    const pending = pendingPeriodicRef.current
    pendingPeriodicRef.current = null
    if (!pending || !mountedRef.current) return
    lastPeriodicSyncRef.current = performance.now()
    setState(prev => {
      const { patch, events, lastEventId } = applyPeriodicPatch(prev, pending)
      if (Object.keys(patch).length === 0 && lastEventId === null) return prev
      return {
        ...prev,
        ...patch,
        lastEventId: lastEventId ?? prev.lastEventId,
        events: appendBoundedEvents(prev.events, events),
      }
    })
  }, [applyPeriodicPatch])

  const schedulePeriodicFlush = useCallback((intervalMs: number, nowMs: number) => {
    const elapsed = nowMs - lastPeriodicSyncRef.current
    const delayMs = elapsed >= intervalMs ? PERIODIC_COALESCE_WINDOW_MS : intervalMs - elapsed
    const targetDeadline = nowMs + delayMs
    if (periodicFlushTimer.current && periodicDeadlineRef.current <= targetDeadline + 10) return
    if (periodicFlushTimer.current) clearTimeout(periodicFlushTimer.current)
    periodicDeadlineRef.current = targetDeadline
    periodicFlushTimer.current = setTimeout(flushPeriodicState, delayMs)
  }, [flushPeriodicState])

  const subscribeAgentEvents = useCallback((listener: (event: AgentStreamEvent) => void) => {
    const listeners = agentListenersRef.current ?? (agentListenersRef.current = new Set())
    listeners.add(listener)
    return () => {
      listeners.delete(listener)
    }
  }, [])

  const refreshSnapshot = useCallback((
    reason: string,
    mode: SnapshotRefreshMode = 'full',
  ) => {
    if (!enabled || !mountedRef.current) return Promise.resolve(null)
    if (refreshInFlight.current) {
      const runningMode = inFlightRefreshModeRef.current
      if (!runningMode || REFRESH_MODE_PRIORITY[mode] > REFRESH_MODE_PRIORITY[runningMode]) {
        const queued = pendingRefreshRef.current
        pendingRefreshRef.current = queued
          ? { reason: REFRESH_MODE_PRIORITY[mode] >= REFRESH_MODE_PRIORITY[queued.mode] ? reason : queued.reason, mode: mergeRefreshMode(queued.mode, mode) }
          : { reason, mode }
      }
      return refreshInFlight.current
    }
    const epoch = connectionEpoch.current
    inFlightRefreshModeRef.current = mode
    refreshInFlight.current = (async () => {
      try {
        const includeState = mode !== 'auxiliary'
        const includeAuxiliary = mode !== 'truth'
        let stateReceivedAt: number | null = null
        const statePromise: Promise<StateResponse | null> = includeState
          ? api.fetchState().then(snapshot => {
            stateReceivedAt = Date.now()
            return snapshot
          })
          : Promise.resolve(null)
        const [stateResult, pathResult, sceneResult, locationsResult] = await Promise.allSettled([
          statePromise,
          includeAuxiliary ? api.fetchPath() : Promise.resolve(null),
          includeAuxiliary ? api.fetchSceneGraph() : Promise.resolve(null),
          includeAuxiliary ? api.fetchLocations() : Promise.resolve(null),
        ])
        if (!mountedRef.current || epoch !== connectionEpoch.current) return null

        const statePayload = stateResult.status === 'fulfilled' ? stateResult.value : null
        const pathPayload = pathResult.status === 'fulfilled' ? pathResult.value : null
        const scenePayload = sceneResult.status === 'fulfilled' ? sceneResult.value : null
        const locationsPayload: LocationsResponse | null =
          locationsResult.status === 'fulfilled' ? locationsResult.value : null

        const failures = [stateResult, pathResult, sceneResult, locationsResult]
          .filter(result => result.status === 'rejected').length
        const odometry = statePayload ? snapshotOdometry(statePayload) : null
        const safety = statePayload ? snapshotSafety(statePayload) : null
        const snapshotGlobalPath: GlobalPathEvent | null = pathPayload
          ? {
            type: 'global_path',
            points: pathPayload.path,
            frame_id: pathPayload.frame_id ?? null,
            stamp_s: pathPayload.ts ?? null,
          }
          : null

        const refreshedAt = Date.now()
        const isStaleSnapshot = Boolean(
          statePayload && isStaleSnapshotTs(lastSnapshotTsRef.current, statePayload.ts),
        )
        const nextSnapMode = snapshotModeFrom(statePayload)
        const nextSnapSession = statePayload?.session as SSEState['session'] | undefined
        const nextSnapModeKey = modeKeyFrom(nextSnapMode, nextSnapSession)
        const snapModeChanged = !isStaleSnapshot && modeOrMapChanged(lastModeRef.current, nextSnapModeKey)
        const nextNavCandidate = !isStaleSnapshot && statePayload?.navigation
          ? latestNavigationStatus(lastNavStatusRef.current, statePayload.navigation)
          : null
        const navTerminalOrIdle = Boolean(
          nextNavCandidate && TERMINAL_OR_IDLE_NAV_STATES.has(navTaskState(nextNavCandidate)),
        )
        const navTaskChanged = Boolean(
          nextNavCandidate && navClearsGlobalPath(lastNavStatusRef.current, nextNavCandidate),
        )
        if (!isStaleSnapshot) {
          if (snapModeChanged) {
            lastSlamDiagKeyRef.current = ''
            emitPose(null, performance.now())
            motionTelemetry.ingestGlobalPath(null)
            motionTelemetry.ingestLocalPath(null)
          } else {
            if (statePayload && isNewerOdometry(poseRef.current, odometry)) {
              emitPose(odometry, performance.now())
            }
            if (navTerminalOrIdle) {
              motionTelemetry.ingestGlobalPath(null)
            } else if (snapshotGlobalPath) {
              motionTelemetry.ingestGlobalPath(snapshotGlobalPath)
            } else if (navTaskChanged) {
              motionTelemetry.ingestGlobalPath(null)
            }
          }
        }
        const periodic = takePendingPeriodic()
        if (snapModeChanged && periodic) {
          periodic.hasOdometry = false
          periodic.odometry = null
          periodic.odometryEvent = undefined
          periodic.slamDiag = undefined
        }
        lastPeriodicSyncRef.current = performance.now()
        setState(prev => {
          const folded = periodic ? applyPeriodicPatch(prev, periodic) : null
          const base = folded && (Object.keys(folded.patch).length > 0 || folded.lastEventId !== null)
            ? {
              ...prev,
              ...folded.patch,
              lastEventId: folded.lastEventId ?? prev.lastEventId,
              events: appendBoundedEvents(prev.events, folded.events),
            }
            : prev
          if (statePayload && base.stateSnapshot && isStaleSnapshotTs(base.stateSnapshot.ts, statePayload.ts)) return base
          if (statePayload) lastSnapshotTsRef.current = statePayload.ts
          const truth = !includeState
            ? {
              authoritativeStateSeen: base.authoritativeStateSeen,
              lastTruthAt: base.lastTruthAt,
              truthError: base.truthError,
            }
            : observeAuthoritativeTruth(
              base,
              statePayload
                ? { ok: true }
                : {
                  ok: false,
                  error: stateResult.status === 'rejected'
                    ? stateResult.reason
                    : 'authoritative_state_missing',
                },
              refreshedAt,
            )
          const prevNav = base.navigationStatus
          const nextNav = latestNavigationStatus(prevNav, statePayload?.navigation)
          lastNavStatusRef.current = nextNav
          const prevModeKey = modeKeyFrom(base.mode, base.session)
          const nextMode = latestModeSnapshot(base.mode, nextSnapMode)
          const nextSession = nextSnapSession ?? base.session
          const nextModeKey = modeKeyFrom(nextMode, nextSession)
          const modeChanged = modeOrMapChanged(prevModeKey, nextModeKey)
          if (nextModeKey) {
            lastModeRef.current = nextModeKey
          }
          if (modeChanged) {
            lastSlamDiagKeyRef.current = ''
          }
          const clearPathForNav = Boolean(
            statePayload?.navigation
            && (TERMINAL_OR_IDLE_NAV_STATES.has(navTaskState(nextNav))
              || (!snapshotGlobalPath && navClearsGlobalPath(prevNav, nextNav))),
          )
          const nextOdom = modeChanged
            ? null
            : statePayload && isNewerOdometry(base.odometry, odometry) ? odometry : base.odometry
          lastSyncedOdomRef.current = nextOdom
          return {
            ...base,
            ...truth,
            odometry: nextOdom,
            safetyState: safety ?? base.safetyState,
            session: nextSession,
            mode: nextMode,
            navigationStatus: nextNav,
            exploring: modeChanged ? null : snapshotExploring(statePayload?.exploration) ?? base.exploring,
            waypointMission: modeChanged
              ? null
              : nextNav && 'waypoint_mission' in nextNav
                ? (nextNav.waypoint_mission ?? null)
                : base.waypointMission,
            visualServoStatus: statePayload?.visual_servo ?? base.visualServoStatus,
            robotStatus: statePayload?.robot_status ?? base.robotStatus,
            robotModel: typeof statePayload?.robot_model === 'string' && statePayload.robot_model.trim()
              ? statePayload.robot_model
              : base.robotModel,
            lease: statePayload?.lease ?? base.lease,
            stateSnapshot: statePayload ?? base.stateSnapshot,
            stateSnapshotReceivedAt: statePayload ? stateReceivedAt : base.stateSnapshotReceivedAt,
            globalPath: modeChanged || clearPathForNav ? null : snapshotGlobalPath ?? base.globalPath,
            localPath: modeChanged ? null : base.localPath,
            slamDiag: modeChanged ? null : base.slamDiag,
            sceneGraph: scenePayload ? snapshotSceneGraph(scenePayload) : base.sceneGraph,
            locations: locationsPayload ?? base.locations,
            lastRefreshAt: refreshedAt,
            lastRefreshReason: reason,
            refreshError: failures > 0 ? `${failures}_snapshot_fetch_failed` : null,
          }
        })
        return stateResult.status === 'rejected'
          ? stateResult.reason instanceof Error ? stateResult.reason.message : String(stateResult.reason)
          : failures > 0 ? `${failures}_snapshot_fetch_failed` : null
      } catch (err) {
        if (!mountedRef.current || epoch !== connectionEpoch.current) return null
        setState(prev => ({
          ...prev,
          refreshError: err instanceof Error ? err.message : String(err),
          lastRefreshReason: reason,
        }))
        return err instanceof Error ? err.message : String(err)
      } finally {
        if (epoch === connectionEpoch.current) {
          refreshInFlight.current = null
          inFlightRefreshModeRef.current = null
          const followUp = pendingRefreshRef.current
          pendingRefreshRef.current = null
          if (followUp && mountedRef.current) {
            queueMicrotask(() => {
              if (mountedRef.current && epoch === connectionEpoch.current) {
                refreshRef.current(followUp.reason, followUp.mode)
              }
            })
          }
        }
      }
    })()
    return refreshInFlight.current
  }, [applyPeriodicPatch, emitPose, enabled, motionTelemetry, takePendingPeriodic])

  const refresh = useCallback(async () => {
    await refreshInFlight.current
    const error = await refreshSnapshot('manual_status_refresh', 'truth')
    if (error) throw new Error(error)
  }, [refreshSnapshot])

  const queueRefresh = useCallback((reason: string, mode: SnapshotRefreshMode = 'full') => {
    const existing = queuedRefreshRef.current
    queuedRefreshRef.current = existing
      ? { reason: REFRESH_MODE_PRIORITY[mode] >= REFRESH_MODE_PRIORITY[existing.mode] ? reason : existing.reason, mode: mergeRefreshMode(existing.mode, mode) }
      : { reason, mode }
    if (refreshTimer.current) return
    refreshTimer.current = setTimeout(() => {
      refreshTimer.current = null
      const next = queuedRefreshRef.current
      queuedRefreshRef.current = null
      if (next) refreshRef.current(next.reason, next.mode)
    }, 250)
  }, [])

  const clearInitialSnapshotFallback = useCallback(() => {
    if (!initialSnapshotFallbackTimer.current) return
    clearTimeout(initialSnapshotFallbackTimer.current)
    initialSnapshotFallbackTimer.current = null
  }, [])

  const discoverTrafficEndpoint = useCallback(async (): Promise<string | null> => {
    if (trafficDiscoveryInFlight.current) return trafficEndpointRef.current
    trafficDiscoveryInFlight.current = true
    const epoch = connectionEpoch.current
    try {
      let bootstrap: AppBootstrapResponse | null = null
      try {
        bootstrap = await api.fetchAppBootstrap()
      } catch {
        bootstrap = null
      }
      if (!mountedRef.current || epoch !== connectionEpoch.current) return null
      if (mountedRef.current) {
        const nextModel = typeof bootstrap?.robot?.model === 'string' ? bootstrap.robot.model : null
        setState(prev => (prev.robotModel === nextModel ? prev : { ...prev, robotModel: nextModel }))
      }
      let endpoint = trafficEndpointFrom(bootstrap, null)
      // Avoid fetching the 40 KB capabilities manifest on startup when bootstrap already provided the link.
      if (!endpoint) {
        let capabilities: AppCapabilitiesResponse | null = null
        try {
          capabilities = await api.fetchAppCapabilities()
        } catch {
          capabilities = null
        }
        if (!mountedRef.current || epoch !== connectionEpoch.current) return null
        endpoint = trafficEndpointFrom(bootstrap, capabilities)
      }
      trafficEndpointRef.current = endpoint
      if (!endpoint && mountedRef.current) {
        setState(prev => (prev.traffic === null ? prev : { ...prev, traffic: null }))
      }
      return endpoint
    } finally {
      if (epoch === connectionEpoch.current) trafficDiscoveryInFlight.current = false
    }
  }, [])

  const refreshTraffic = useCallback(async () => {
    const endpoint = trafficEndpointRef.current
    if (!endpoint) return
    if (trafficInFlight.current) return
    trafficInFlight.current = true
    const epoch = connectionEpoch.current
    try {
      const traffic = await api.fetchAppTraffic(endpoint)
      if (!mountedRef.current || epoch !== connectionEpoch.current) return
      setState(prev => ({ ...prev, traffic }))
    } catch (err) {
      if (!mountedRef.current || epoch !== connectionEpoch.current) return
      const message = err instanceof Error ? err.message : String(err)
      if (message.includes('HTTP 404') || message.includes('HTTP 405')) {
        trafficEndpointRef.current = null
        if (trafficTimer.current) {
          clearInterval(trafficTimer.current)
          trafficTimer.current = null
        }
        if (mountedRef.current) {
          setState(prev => ({ ...prev, traffic: null }))
        }
      }
      // Traffic is diagnostic; keep the main realtime path alive if it is unavailable.
    } finally {
      if (epoch === connectionEpoch.current) trafficInFlight.current = false
    }
  }, [])

  const connect = useCallback(() => {
    if (!mountedRef.current) return
    if (reconnectTimer.current) {
      clearTimeout(reconnectTimer.current)
      reconnectTimer.current = null
    }
    if (esRef.current) {
      esRef.current.close()
      esRef.current = null
    }

    const es = new EventSource(url)
    esRef.current = es

    es.onopen = () => {
      if (!mountedRef.current || esRef.current !== es) return
      lastReliableSeqRef.current = null
      lastSlamDiagKeyRef.current = ''
      lastSyncedLocalPathStampRef.current = null
      jointTelemetry.setConnected(true)
      motionTelemetry.ingestLocalPath(null)
      motionTelemetry.setConnected(true)
      setState(prev => ({ ...prev, connected: true, localPath: null, slamDiag: null, lastError: null }))
      if (everConnectedRef.current) {
        queueRefresh('event_stream_reconnected')
      } else {
        initialSnapshotSeenRef.current = false
        clearInitialSnapshotFallback()
        initialSnapshotFallbackTimer.current = setTimeout(() => {
          initialSnapshotFallbackTimer.current = null
          if (!mountedRef.current || initialSnapshotSeenRef.current) return
          queueRefresh('event_stream_initial_snapshot_timeout')
        }, 1000)
      }
      everConnectedRef.current = true
    }

    es.onmessage = (e: MessageEvent) => {
      if (!mountedRef.current || esRef.current !== es) return
      // Handle NDJSON: each line is a JSON object; coalesce into one React setState per batch.
      const lines = (e.data as string).split('\n').filter(l => l.trim())
      const pendingEvents: Array<{ event: SSEEvent; eventId: number | null; missedByEvent: number; receivedAtMs: number }> = []
      let skippedMissed = 0
      let skippedLastEventId: number | null = null

      for (const line of lines) {
        try {
          const event = JSON.parse(line) as SSEEvent
          const receivedAtMs = performance.now()
          const eventId = typeof event.event_id === 'number' && Number.isFinite(event.event_id)
            ? event.event_id
            : null
          const reliableSeq = typeof event.reliable_seq === 'number' && Number.isFinite(event.reliable_seq)
            ? event.reliable_seq
            : null
          const prevReliableSeq = lastReliableSeqRef.current
          const missedByEvent = reliableSeq !== null && prevReliableSeq !== null && reliableSeq > prevReliableSeq + 1
            ? reliableSeq - prevReliableSeq - 1
            : 0
          if (reliableSeq !== null) {
            lastReliableSeqRef.current = prevReliableSeq === null ? reliableSeq : Math.max(prevReliableSeq, reliableSeq)
          }
          if (eventId !== null) lastEventIdRef.current = eventId
          if (missedByEvent > 0) queueRefresh('event_id_gap')
          if (event.type === 'joint_state') {
            jointTelemetry.ingest(event, receivedAtMs)
            if (missedByEvent > 0) {
              skippedMissed += missedByEvent
              if (eventId !== null) skippedLastEventId = eventId
            }
            continue
          }
          if (event.type === 'odometry') {
            const evt = event as unknown as { reset?: boolean; data?: Record<string, unknown> | null;[k: string]: unknown }
            const nextOdom: OdometryEvent | null = evt.reset === true || evt.data === null
              ? null
              : ({ type: 'odometry', ...(evt.data as object || evt) } as OdometryEvent)
            const prevOdom = poseRef.current
            emitPose(nextOdom, receivedAtMs)
            const transition = (prevOdom === null) !== (nextOdom === null) || prevOdom?.frame_id !== nextOdom?.frame_id
            if (missedByEvent === 0 && !transition) {
              const pending = pendingPeriodicRef.current ?? (pendingPeriodicRef.current = {
                hasOdometry: false, odometry: null, lastEventId: null,
              })
              pending.hasOdometry = true
              pending.odometry = nextOdom
              pending.odometryEvent = event
              if (eventId !== null) pending.lastEventId = eventId
              const interval = odometryMoved(lastSyncedOdomRef.current, nextOdom)
                ? PERIODIC_MOVING_SYNC_MS
                : PERIODIC_IDLE_SYNC_MS
              schedulePeriodicFlush(interval, receivedAtMs)
              continue
            }
          }
          if (event.type === 'local_path') {
            const prevLocal = motionTelemetry.getSnapshot().localPath
            const nextLocal = event as LocalPathEvent
            motionTelemetry.ingestLocalPath(nextLocal)
            const prevNonEmpty = (prevLocal?.points?.length ?? 0) > 0
            const nextNonEmpty = (nextLocal?.points?.length ?? 0) > 0
            const lastSyncedStamp = lastSyncedLocalPathStampRef.current
            const stampAged = typeof nextLocal.stamp_s === 'number'
              && (lastSyncedStamp === null || nextLocal.stamp_s - lastSyncedStamp >= 1.5 || lastSyncedStamp - nextLocal.stamp_s > 2.0)
            // Scene3D consumes high-rate local_path directly via motionTelemetry; refresh React on
            // empty/non-empty transitions or every 1.5s since the last React sync so freshness TTL holds.
            if (missedByEvent === 0 && prevNonEmpty === nextNonEmpty && (!nextNonEmpty || !stampAged)) {
              continue
            }
            lastSyncedLocalPathStampRef.current = nextNonEmpty && typeof nextLocal.stamp_s === 'number'
              ? nextLocal.stamp_s
              : null
          }
          if (event.type === 'global_path') {
            motionTelemetry.ingestGlobalPath(event as GlobalPathEvent)
          }
          if (event.type === 'mode') {
            const raw = (event.data ?? event) as unknown as { mode?: unknown; active_map?: unknown }
            const nextMode = typeof raw.mode === 'string' ? raw.mode : null
            const nextMap = typeof raw.active_map === 'string' && raw.active_map ? raw.active_map : null
            const prevMode = lastModeRef.current
            if (nextMode !== null) {
              const changed = modeOrMapChanged(prevMode, { mode: nextMode, activeMap: nextMap })
              lastModeRef.current = { mode: nextMode, activeMap: nextMap }
              if (changed) {
                if (pendingPeriodicRef.current) {
                  pendingPeriodicRef.current.hasOdometry = false
                  pendingPeriodicRef.current.odometry = null
                  pendingPeriodicRef.current.odometryEvent = undefined
                  pendingPeriodicRef.current.slamDiag = undefined
                }
                lastSlamDiagKeyRef.current = ''
                emitPose(null, receivedAtMs)
                motionTelemetry.ingestGlobalPath(null)
                motionTelemetry.ingestLocalPath(null)
              }
            }
          }
          if (event.type === 'slam_status') {
            const mode = typeof (event as { mode?: unknown }).mode === 'string' ? (event as { mode: string }).mode : null
            const changed = mode !== lastSlamStatusModeRef.current
            lastSlamStatusModeRef.current = mode
            if (missedByEvent === 0 && !changed) {
              const pending = pendingPeriodicRef.current ?? (pendingPeriodicRef.current = {
                hasOdometry: false, odometry: null, lastEventId: null,
              })
              pending.slamStatus = event as SSEState['slamStatus']
              if (eventId !== null) pending.lastEventId = eventId
              schedulePeriodicFlush(PERIODIC_IDLE_SYNC_MS, receivedAtMs)
              continue
            }
          }
          if (event.type === 'slam_diag') {
            const d = (event as { data?: Record<string, unknown> }).data
            const key = slamDiagChangeKey(d)
            const changed = key !== lastSlamDiagKeyRef.current
            lastSlamDiagKeyRef.current = key
            if (missedByEvent === 0 && !changed) {
              const pending = pendingPeriodicRef.current ?? (pendingPeriodicRef.current = {
                hasOdometry: false, odometry: null, lastEventId: null,
              })
              pending.slamDiag = event as SSEState['slamDiag']
              if (eventId !== null) pending.lastEventId = eventId
              schedulePeriodicFlush(PERIODIC_IDLE_SYNC_MS, receivedAtMs)
              continue
            }
          }
          if (event.type === 'navigation_status') {
            const rawNav = ((event as { data?: unknown }).data ?? event) as SSEState['navigationStatus']
            const prevNav = lastNavStatusRef.current
            const candidate = latestNavigationStatus(prevNav, rawNav)
            const changed = navStatusMateriallyChanged(prevNav, candidate)
            if (navClearsGlobalPath(prevNav, candidate)) {
              motionTelemetry.ingestGlobalPath(null)
            }
            lastNavStatusRef.current = candidate
            if (missedByEvent === 0 && !changed) {
              const pending = pendingPeriodicRef.current ?? (pendingPeriodicRef.current = {
                hasOdometry: false, odometry: null, lastEventId: null,
              })
              pending.navigationStatus = candidate
              pending.navigationStatusEvent = event
              if (eventId !== null) pending.lastEventId = eventId
              schedulePeriodicFlush(PERIODIC_IDLE_SYNC_MS, receivedAtMs)
              continue
            }
          }
          if (event.type === 'agent_message' || event.type === 'agent_turn' || event.type === 'agent_approval' || event.type === 'agent_thought') {
            const listeners = agentListenersRef.current
            if (listeners && listeners.size > 0) {
              for (const listener of [...listeners]) {
                try {
                  listener(event as AgentStreamEvent)
                } catch {
                  // Isolate subscriber failures so SSE ingestion continues.
                }
              }
            }
            if (event.type === 'agent_turn' || event.type === 'agent_approval' || event.type === 'agent_thought') {
              if (missedByEvent > 0) {
                skippedMissed += missedByEvent
                if (eventId !== null) skippedLastEventId = eventId
              }
              continue
            }
          }
          pendingEvents.push({ event, eventId, missedByEvent, receivedAtMs })
        } catch {
          // malformed line — ignore
        }
      }

      if (pendingEvents.length === 0) {
        if (skippedMissed > 0) {
          setState(prev => ({
            ...prev,
            missedEvents: prev.missedEvents + skippedMissed,
            lastEventId: skippedLastEventId ?? prev.lastEventId,
          }))
        }
        return
      }

      // Push snapshot odometry and mode/nav resets to the direct channel outside React's state updater.
      let sawInitialSnap = initialSnapshotSeenRef.current
      for (const { event, receivedAtMs } of pendingEvents) {
        if (event.type !== 'snapshot') continue
        const snapshot = ((event as { data?: Record<string, unknown> }).data || {}) as unknown as StateResponse
        if (sawInitialSnap && isStaleSnapshotTs(lastSnapshotTsRef.current, snapshot.ts)) continue
        const snapMode = snapshotModeFrom(snapshot)
        const nextModeKey = modeKeyFrom(snapMode, snapshot.session as SSEState['session'] | undefined)
        const modeChanged = sawInitialSnap && modeOrMapChanged(lastModeRef.current, nextModeKey)
        if (modeChanged) {
          if (pendingPeriodicRef.current) {
            pendingPeriodicRef.current.hasOdometry = false
            pendingPeriodicRef.current.odometry = null
            pendingPeriodicRef.current.odometryEvent = undefined
            pendingPeriodicRef.current.slamDiag = undefined
          }
          lastSlamDiagKeyRef.current = ''
          emitPose(null, receivedAtMs)
          motionTelemetry.ingestGlobalPath(null)
          motionTelemetry.ingestLocalPath(null)
        } else {
          const snapOdom = snapshotOdometry(snapshot)
          if (!sawInitialSnap || isNewerOdometry(poseRef.current, snapOdom)) {
            emitPose(snapOdom, receivedAtMs)
          }
          if (snapshot.navigation) {
            const candidate = !sawInitialSnap
              ? snapshot.navigation
              : latestNavigationStatus(lastNavStatusRef.current, snapshot.navigation)
            if (navClearsGlobalPath(lastNavStatusRef.current, candidate)) {
              motionTelemetry.ingestGlobalPath(null)
            }
          }
        }
        sawInitialSnap = true
      }

      const periodic = takePendingPeriodic()
      lastPeriodicSyncRef.current = performance.now()

      setState(prev => {
        let next = prev
        if (skippedMissed > 0) {
          next = {
            ...next,
            missedEvents: next.missedEvents + skippedMissed,
            lastEventId: skippedLastEventId ?? next.lastEventId,
          }
        }
        const folded = periodic ? applyPeriodicPatch(next, periodic) : null
        const appendedEvents: SSEEvent[] = folded ? [...folded.events] : []
        let totalMissed = next.missedEvents
        let latestId = folded?.lastEventId ?? next.lastEventId
        const patch: Partial<SSEState> = folded ? { ...folded.patch } : {}

        for (const { event, eventId, missedByEvent } of pendingEvents) {
          totalMissed += missedByEvent
          if (eventId !== null) latestId = eventId
          appendedEvents.push(event)
          const evt = event as { type: string; data?: Record<string, unknown>;[k: string]: unknown }
          const curState = { ...next, ...patch }
          switch (evt.type) {
            case 'snapshot': {
              // Backend sends nested {type: snapshot, data: {odometry, safety, mission, ...}}
              const isInitialSnapshot = !initialSnapshotSeenRef.current
              initialSnapshotSeenRef.current = true
              clearInitialSnapshotFallback()
              if (isInitialSnapshot) {
                queueRefresh('event_stream_initial_snapshot_auxiliary', 'auxiliary')
              }
              const d = evt.data || {}
              const snapshot = d as unknown as StateResponse
              if (!isInitialSnapshot && curState.stateSnapshot && isStaleSnapshotTs(curState.stateSnapshot.ts, snapshot.ts)) break
              lastSnapshotTsRef.current = snapshot.ts
              patch.stateSnapshot = snapshot
              patch.stateSnapshotReceivedAt = Date.now()
              const prevModeKey = modeKeyFrom(curState.mode, curState.session)
              const nextSession = (d.session as SSEState['session'] | undefined) ?? curState.session
              if (d.session) patch.session = d.session as never
              if (typeof d.robot_model === 'string' && d.robot_model.trim() && !curState.robotModel) {
                patch.robotModel = d.robot_model
              }
              const snapMode = snapshotModeFrom(d)
              const nextMode = snapMode
                ? (isInitialSnapshot ? snapMode : latestModeSnapshot(curState.mode, snapMode))
                : curState.mode
              if (snapMode) patch.mode = nextMode
              const nextModeKey = modeKeyFrom(nextMode, nextSession)
              const modeChanged = !isInitialSnapshot && modeOrMapChanged(prevModeKey, nextModeKey)
              if (nextModeKey) {
                lastModeRef.current = nextModeKey
              }
              if (modeChanged) {
                patch.odometry = null
                lastSyncedOdomRef.current = null
                patch.globalPath = null
                patch.localPath = null
                lastSyncedLocalPathStampRef.current = null
                patch.slamDiag = null
                lastSlamDiagKeyRef.current = ''
                patch.exploring = null
              } else {
                const snapOdom = snapshotOdometry(snapshot)
                if (isInitialSnapshot || isNewerOdometry(curState.odometry, snapOdom)) {
                  patch.odometry = snapOdom
                  lastSyncedOdomRef.current = snapOdom
                }
              }
              const safety = snapshotSafety(snapshot)
              if (safety) patch.safetyState = safety
              if (snapshot.navigation) {
                const prevNav = curState.navigationStatus
                const nextNav = isInitialSnapshot
                  ? snapshot.navigation
                  : latestNavigationStatus(prevNav, snapshot.navigation)
                patch.navigationStatus = nextNav
                if (nextNav && 'waypoint_mission' in nextNav) {
                  patch.waypointMission = nextNav.waypoint_mission ?? null
                }
                if (navClearsGlobalPath(prevNav, nextNav)) {
                  patch.globalPath = null
                }
                lastNavStatusRef.current = nextNav
              }
              if (d.exploration) {
                const exp = snapshotExploring(d.exploration)
                if (exp) patch.exploring = exp
              }
              if (d.visual_servo) patch.visualServoStatus = d.visual_servo as never
              if (d.robot_status) patch.robotStatus = d.robot_status as never
              if (d.lease) patch.lease = d.lease as never
              Object.assign(patch, observeAuthoritativeTruth(curState, { ok: true }))
              break
            }
            case 'odometry':
              if (evt.reset === true || evt.data === null) {
                patch.odometry = null
                lastSyncedOdomRef.current = null
              } else {
                const nextOdom = { type: 'odometry', ...(evt.data as object || evt) } as OdometryEvent
                patch.odometry = nextOdom
                lastSyncedOdomRef.current = nextOdom
              }
              break
            case 'safety':
            case 'safety_state':
              patch.safetyState = { type: 'safety_state', ...(evt.data as object || evt) } as never
              break
            case 'navigation_status': {
              const prevNav = curState.navigationStatus
              const nextNav = latestNavigationStatus(prevNav, (evt.data ?? evt) as never)
              patch.navigationStatus = nextNav
              if (nextNav && 'waypoint_mission' in nextNav) {
                patch.waypointMission = nextNav.waypoint_mission ?? null
              }
              if (navClearsGlobalPath(prevNav, nextNav)) {
                patch.globalPath = null
              }
              const nextSafety = syncSafetyFromNavigation(curState.safetyState, nextNav)
              if (nextSafety !== curState.safetyState) patch.safetyState = nextSafety
              lastNavStatusRef.current = nextNav
              break
            }
            case 'waypoint_mission':
              patch.waypointMission = (evt.data ?? evt) as never
              break
            case 'inspection_task_event':
              patch.inspectionTaskEvent = (isRecord(evt.data) ? { ...event, ...evt.data } : event) as never
              break
            case 'lease':
              patch.lease = (evt.data ?? evt) as never
              break
            case 'locations':
              patch.locations = (evt.data ?? evt) as never
              break
            case 'location': {
              const data = evt.data as { locations?: unknown } | undefined
              if (data?.locations) patch.locations = data.locations as never
              break
            }
            case 'command_ack':
              patch.commandAck = (evt.data ?? evt) as never
              break
            case 'scene_graph':
              patch.sceneGraph = event as never
              break
            case 'slam_status':
              patch.slamStatus = event as never
              break
            case 'gnss_fusion':
              patch.gnssFusion = event as never
              break
            case 'slam_diag':
              patch.slamDiag = event as never
              break
            case 'slam_drift':
              patch.slamDrift = event as never
              break
            case 'exploring':
            case 'exploration':
            case 'exploration_run_event': {
              const exp = snapshotExploring(evt.data ?? evt)
              if (exp) patch.exploring = exp
              break
            }
            case 'eval':
              patch.evalEvent = event as never
              break
            case 'dialogue':
              patch.dialogue = event as never
              break
            case 'robot_status':
              patch.robotStatus = (isRecord(evt.data) ? { ...event, ...evt.data } : event) as never
              break
            case 'global_path':
              patch.globalPath = event as never
              break
            case 'local_path':
              patch.localPath = event as never
              break
            case 'map_cloud':
              patch.mapCloud = event as never
              break
            case 'map_scene': {
              const mapScene = event as MapSceneEvent
              if (Array.isArray(mapScene.layers)) {
                patch.mapScene = mergeMapSceneElevation(curState.mapScene, mapScene)
              } else {
                patch.mapScene = mapScene
              }
              break
            }
            case 'session':
              patch.session = (evt.data ?? evt) as never
              break
            case 'mode': {
              const rawMode = (evt.data ?? evt) as unknown as SSEState['mode']
              const prevMode = curState.mode
              const nextMode = latestModeSnapshot(prevMode, rawMode) ?? rawMode
              if (
                prevMode
                && nextMode
                && (prevMode.mode !== nextMode.mode || (prevMode.active_map ?? null) !== (nextMode.active_map ?? null))
              ) {
                patch.odometry = null
                lastSyncedOdomRef.current = null
                patch.globalPath = null
                patch.localPath = null
                lastSyncedLocalPathStampRef.current = null
                patch.slamDiag = null
                lastSlamDiagKeyRef.current = ''
                patch.exploring = null
              }
              patch.mode = nextMode
              break
            }
            case 'native_traversability':
              patch.nativeTraversability = event as NativeTraversabilityEvent
              break
            case 'agent_message':
              patch.agentMessage = event as never
              break
            case 'visual_servo_status':
              patch.visualServoStatus = (evt.data ?? evt) as never
              break
            case 'ping':
              patch.lastHeartbeat = Date.now()
              break
          }
        }

        return {
          ...next,
          ...patch,
          events: appendBoundedEvents(next.events, appendedEvents),
          lastEventId: latestId,
          missedEvents: totalMissed,
        }
      })
    }

    es.onerror = () => {
      if (!mountedRef.current || esRef.current !== es) return
      clearPeriodicFlush()
      lastSlamDiagKeyRef.current = ''
      lastSyncedLocalPathStampRef.current = null
      jointTelemetry.setConnected(false)
      motionTelemetry.ingestLocalPath(null)
      motionTelemetry.setConnected(false)
      clearInitialSnapshotFallback()
      es.close()
      esRef.current = null
      setState(prev => ({
        ...prev,
        connected: false,
        localPath: null,
        slamDiag: null,
        reconnects: prev.reconnects + 1,
        lastError: 'event_stream_disconnected',
      }))
      queueRefresh('event_stream_disconnected', 'truth')
      if (reconnectTimer.current) clearTimeout(reconnectTimer.current)
      reconnectTimer.current = setTimeout(() => {
        reconnectTimer.current = null
        if (mountedRef.current) connectRef.current()
      }, 3000)
    }
  }, [
    applyPeriodicPatch, clearInitialSnapshotFallback, clearPeriodicFlush, emitPose,
    jointTelemetry, motionTelemetry, queueRefresh, schedulePeriodicFlush,
    takePendingPeriodic, url,
  ])

  useEffect(() => {
    connectRef.current = connect
  }, [connect])

  useEffect(() => {
    refreshRef.current = refreshSnapshot
  }, [refreshSnapshot])

  useEffect(() => {
    if (!enabled) return
    const epoch = connectionEpoch.current
    mountedRef.current = true
    connect()
    return () => {
      mountedRef.current = false
      connectionEpoch.current = epoch + 1
      refreshInFlight.current = null
      inFlightRefreshModeRef.current = null
      pendingRefreshRef.current = null
      queuedRefreshRef.current = null
      initialSnapshotSeenRef.current = false
      trafficInFlight.current = false
      trafficDiscoveryInFlight.current = false
      clearPeriodicFlush()
      poseRef.current = null
      lastSyncedOdomRef.current = null
      lastSyncedLocalPathStampRef.current = null
      lastPeriodicSyncRef.current = -Infinity
      lastSlamStatusModeRef.current = null
      lastSlamDiagKeyRef.current = ''
      lastNavStatusRef.current = null
      lastModeRef.current = null
      lastSnapshotTsRef.current = null
      jointTelemetry.setConnected(false)
      motionTelemetry.ingestLocalPath(null)
      motionTelemetry.setConnected(false)
      if (refreshTimer.current) clearTimeout(refreshTimer.current)
      refreshTimer.current = null
      clearInitialSnapshotFallback()
      if (reconnectTimer.current) clearTimeout(reconnectTimer.current)
      reconnectTimer.current = null
      if (esRef.current) {
        esRef.current.close()
        esRef.current = null
      }
      setState(prev => ({ ...prev, connected: false, authoritativeStateSeen: false, lastTruthAt: null }))
    }
  }, [clearInitialSnapshotFallback, clearPeriodicFlush, connect, jointTelemetry, motionTelemetry, enabled])

  useEffect(() => {
    if (!enabled) return
    let cancelled = false
    const startTrafficPolling = async () => {
      const endpoint = await discoverTrafficEndpoint()
      if (cancelled || !mountedRef.current || !endpoint) return
      await refreshTraffic()
      if (cancelled || !mountedRef.current || !trafficEndpointRef.current) return
      trafficTimer.current = setInterval(refreshTraffic, TRAFFIC_REFRESH_MS)
    }
    startTrafficPolling()
    return () => {
      cancelled = true
      if (trafficTimer.current) {
        clearInterval(trafficTimer.current)
        trafficTimer.current = null
      }
    }
  }, [discoverTrafficEndpoint, refreshTraffic, enabled])

  useEffect(() => {
    if (!enabled) return
    truthTimer.current = setInterval(() => {
      refreshRef.current('authoritative_truth_poll', 'truth')
    }, AUTHORITATIVE_TRUTH_REFRESH_MS)
    return () => {
      if (truthTimer.current) {
        clearInterval(truthTimer.current)
        truthTimer.current = null
      }
    }
  }, [enabled])

  return {
    ...(enabled ? state : INITIAL_STATE),
    jointTelemetry,
    motionTelemetry,
    poseRef,
    subscribePose,
    refresh,
    subscribeAgentEvents,
  }
}
