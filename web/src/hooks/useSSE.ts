import { useEffect, useRef, useState, useCallback } from 'react'
import * as api from '../services/api'
import { observeAuthoritativeTruth } from '../services/authoritativeTruth'
import { latestNavigationStatus } from '../services/navigationStatus'
import type {
  AgentStreamEvent,
  AppBootstrapResponse,
  AppCapabilitiesResponse,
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
  TareStatsEvent,
  ExplorationSupervisorEvent,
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
  tareStats: null,
  explorationSupervisor: null,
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
const HIGH_RATE_STATE_SYNC_MS = 500
type SnapshotRefreshMode = 'full' | 'auxiliary' | 'truth'

function isRecord(value: unknown): value is Record<string, unknown> {
  return typeof value === 'object' && value !== null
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
    ts: finiteNumber(raw.ts),
  }
}

function snapshotSafety(snapshot: StateResponse): SafetyStateEvent | null {
  const raw = snapshot.safety
  if (!isRecord(raw)) return null
  const level = raw.level
  return {
    type: 'safety_state',
    estop: Boolean(raw.estop),
    level: typeof level === 'string' ? level : String(level ?? 'unknown'),
  }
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
  const lastOdomStateSyncRef = useRef(-Infinity)
  const lastLocalPathStateSyncRef = useRef(-Infinity)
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
    if (refreshInFlight.current) return refreshInFlight.current
    const epoch = connectionEpoch.current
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
        if (statePayload) motionTelemetry.ingestOdometry(odometry, performance.now())
        if (snapshotGlobalPath) motionTelemetry.ingestGlobalPath(snapshotGlobalPath)
        setState(prev => {
          if (statePayload && prev.stateSnapshot && statePayload.ts < prev.stateSnapshot.ts) return prev
          const truth = !includeState
            ? {
              authoritativeStateSeen: prev.authoritativeStateSeen,
              lastTruthAt: prev.lastTruthAt,
              truthError: prev.truthError,
            }
            : observeAuthoritativeTruth(
              prev,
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
          return {
            ...prev,
            ...truth,
            odometry: statePayload ? odometry : prev.odometry,
            safetyState: safety ?? prev.safetyState,
            session: (statePayload?.session as SSEState['session'] | undefined) ?? prev.session,
            navigationStatus: latestNavigationStatus(prev.navigationStatus, statePayload?.navigation),
            visualServoStatus: statePayload?.visual_servo ?? prev.visualServoStatus,
            lease: statePayload?.lease ?? prev.lease,
            stateSnapshot: statePayload ?? prev.stateSnapshot,
            stateSnapshotReceivedAt: statePayload ? stateReceivedAt : prev.stateSnapshotReceivedAt,
            globalPath: snapshotGlobalPath ?? prev.globalPath,
            sceneGraph: scenePayload ? snapshotSceneGraph(scenePayload) : prev.sceneGraph,
            locations: locationsPayload ?? prev.locations,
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
        if (epoch === connectionEpoch.current) refreshInFlight.current = null
      }
    })()
    return refreshInFlight.current
  }, [enabled, motionTelemetry])

  const refresh = useCallback(async () => {
    await refreshInFlight.current
    const error = await refreshSnapshot('manual_status_refresh', 'truth')
    if (error) throw new Error(error)
  }, [refreshSnapshot])

  const queueRefresh = useCallback((reason: string, mode: SnapshotRefreshMode = 'full') => {
    if (refreshTimer.current) return
    refreshTimer.current = setTimeout(() => {
      refreshTimer.current = null
      refreshRef.current(reason, mode)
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
      const [bootstrapResult, capabilitiesResult] = await Promise.allSettled([
        api.fetchAppBootstrap(),
        api.fetchAppCapabilities(),
      ])
      if (!mountedRef.current || epoch !== connectionEpoch.current) return null
      const bootstrap = bootstrapResult.status === 'fulfilled' ? bootstrapResult.value : null
      const capabilities = capabilitiesResult.status === 'fulfilled' ? capabilitiesResult.value : null
      if (mountedRef.current) {
        setState(prev => ({ ...prev, robotModel: typeof bootstrap?.robot.model === 'string' ? bootstrap.robot.model : null }))
      }
      const endpoint = trafficEndpointFrom(bootstrap, capabilities)
      trafficEndpointRef.current = endpoint
      if (!endpoint && mountedRef.current) {
        setState(prev => ({ ...prev, traffic: null }))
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
    if (esRef.current) {
      esRef.current.close()
      esRef.current = null
    }

    const es = new EventSource(url)
    esRef.current = es

    es.onopen = () => {
      if (!mountedRef.current || esRef.current !== es) return
      lastReliableSeqRef.current = null
      jointTelemetry.setConnected(true)
      motionTelemetry.setConnected(true)
      setState(prev => ({ ...prev, connected: true, lastError: null }))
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
      // Handle NDJSON: each line is a JSON object
      const lines = (e.data as string).split('\n').filter(l => l.trim())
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
          if (reliableSeq !== null) lastReliableSeqRef.current = reliableSeq
          if (eventId !== null) lastEventIdRef.current = eventId
          if (missedByEvent > 0) queueRefresh('event_id_gap')
          if (event.type === 'joint_state') {
            jointTelemetry.ingest(event, receivedAtMs)
            if (missedByEvent > 0) setState(prev => ({
              ...prev,
              missedEvents: prev.missedEvents + missedByEvent, lastEventId: eventId ?? prev.lastEventId
            }))
            continue
          }
          if (event.type === 'odometry') {
            const evt = event as unknown as { reset?: boolean; data?: Record<string, unknown> | null;[k: string]: unknown }
            const nextOdom: OdometryEvent | null = evt.reset === true || evt.data === null
              ? null
              : ({ type: 'odometry', ...(evt.data as object || evt) } as OdometryEvent)
            const prevOdom = motionTelemetry.getSnapshot().odometry
            motionTelemetry.ingestOdometry(nextOdom, receivedAtMs)
            const transition = (prevOdom === null) !== (nextOdom === null)
            if (missedByEvent === 0 && !transition && receivedAtMs - lastOdomStateSyncRef.current < HIGH_RATE_STATE_SYNC_MS) {
              continue
            }
            lastOdomStateSyncRef.current = receivedAtMs
          }
          if (event.type === 'local_path') {
            const prevLocal = motionTelemetry.getSnapshot().localPath
            const nextLocal = event as LocalPathEvent
            motionTelemetry.ingestLocalPath(nextLocal)
            const prevNonEmpty = (prevLocal?.points?.length ?? 0) > 0
            const nextNonEmpty = (nextLocal?.points?.length ?? 0) > 0
            if (missedByEvent === 0 && prevNonEmpty === nextNonEmpty
              && receivedAtMs - lastLocalPathStateSyncRef.current < HIGH_RATE_STATE_SYNC_MS) {
              continue
            }
            lastLocalPathStateSyncRef.current = receivedAtMs
          }
          if (event.type === 'global_path') {
            motionTelemetry.ingestGlobalPath(event as GlobalPathEvent)
          }
          if (event.type === 'agent_message' || event.type === 'agent_turn' || event.type === 'agent_approval') {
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
          }
          setState(prev => {
            const missedEvents = prev.missedEvents + missedByEvent
            const next = {
              ...prev,
              events: [...prev.events.slice(-99), event],
              lastEventId: eventId ?? prev.lastEventId,
              missedEvents,
            }
            const evt = event as { type: string; data?: Record<string, unknown>;[k: string]: unknown }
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
                if (!isInitialSnapshot && prev.stateSnapshot && snapshot.ts < prev.stateSnapshot.ts) break
                next.stateSnapshot = snapshot
                next.stateSnapshotReceivedAt = Date.now()
                const snapOdom = snapshotOdometry(snapshot)
                next.odometry = snapOdom
                motionTelemetry.ingestOdometry(snapOdom, receivedAtMs)
                const safety = snapshotSafety(snapshot)
                if (safety) next.safetyState = safety
                if (d.session) next.session = d.session as never
                if (snapshot.navigation) next.navigationStatus = isInitialSnapshot ? snapshot.navigation : latestNavigationStatus(prev.navigationStatus, snapshot.navigation)
                if (d.visual_servo) next.visualServoStatus = d.visual_servo as never
                if (d.lease) next.lease = d.lease as never
                Object.assign(next, observeAuthoritativeTruth(prev, { ok: true }))
                break
              }
              case 'odometry':
                if (evt.reset === true || evt.data === null) {
                  next.odometry = null
                } else {
                  next.odometry = { type: 'odometry', ...(evt.data as object || evt) } as never
                }
                break
              case 'safety':
              case 'safety_state':
                next.safetyState = { type: 'safety_state', ...(evt.data as object || evt) } as never
                break
              case 'navigation_status':
                next.navigationStatus = latestNavigationStatus(prev.navigationStatus, (evt.data ?? evt) as never)
                break
              case 'inspection_task_event':
                next.inspectionTaskEvent = event as never
                break
              case 'lease':
                next.lease = (evt.data ?? evt) as never
                break
              case 'locations':
                next.locations = (evt.data ?? evt) as never
                break
              case 'location': {
                const data = evt.data as { locations?: unknown } | undefined
                if (data?.locations) next.locations = data.locations as never
                break
              }
              case 'command_ack':
                next.commandAck = (evt.data ?? evt) as never
                break
              case 'scene_graph':
                next.sceneGraph = event as never
                break
              case 'slam_status':
                next.slamStatus = event as never
                break
              case 'gnss_fusion':
                next.gnssFusion = event as never
                break
              case 'slam_diag':
                next.slamDiag = event as never
                break
              case 'slam_drift':
                next.slamDrift = event as never
                break
              case 'tare_stats':
                next.tareStats = event as never
                break
              case 'exploration_supervisor':
                next.explorationSupervisor = event as never
                break
              case 'exploring':
                next.exploring = event as never
                break
              case 'eval':
                next.evalEvent = event as never
                break
              case 'dialogue':
                next.dialogue = event as never
                break
              case 'robot_status':
                next.robotStatus = event as never
                break
              case 'global_path':
                next.globalPath = event as never
                break
              case 'local_path':
                next.localPath = event as never
                break
              case 'map_cloud':
                next.mapCloud = event as never
                break
              case 'map_scene': {
                const mapScene = event as MapSceneEvent
                if (Array.isArray(mapScene.layers)) {
                  next.mapScene = mergeMapSceneElevation(prev.mapScene, mapScene)
                } else {
                  next.mapScene = mapScene
                }
                break
              }
              case 'session':
                next.session = (evt.data ?? evt) as never
                break
              case 'mode':
                next.mode = (evt.data ?? evt) as never
                break
              case 'native_traversability':
                next.nativeTraversability = event as NativeTraversabilityEvent
                break
              case 'agent_message':
                next.agentMessage = event as never
                break
              case 'agent_turn':
              case 'agent_approval':
                break
              case 'visual_servo_status':
                next.visualServoStatus = (evt.data ?? evt) as never
                break
              case 'ping':
                next.lastHeartbeat = Date.now()
                break
            }
            return next
          })
        } catch {
          // malformed line — ignore
        }
      }
    }

    es.onerror = () => {
      if (!mountedRef.current || esRef.current !== es) return
      jointTelemetry.setConnected(false)
      motionTelemetry.setConnected(false)
      clearInitialSnapshotFallback()
      es.close()
      esRef.current = null
      setState(prev => ({
        ...prev,
        connected: false,
        reconnects: prev.reconnects + 1,
        lastError: 'event_stream_disconnected',
      }))
      queueRefresh('event_stream_disconnected')
      reconnectTimer.current = setTimeout(() => {
        if (mountedRef.current) connectRef.current()
      }, 3000)
    }
  }, [clearInitialSnapshotFallback, queueRefresh, url, jointTelemetry, motionTelemetry])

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
      trafficInFlight.current = false
      trafficDiscoveryInFlight.current = false
      jointTelemetry.setConnected(false)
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
  }, [clearInitialSnapshotFallback, connect, jointTelemetry, motionTelemetry, enabled])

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

  return { ...(enabled ? state : INITIAL_STATE), jointTelemetry, motionTelemetry, refresh, subscribeAgentEvents }
}
