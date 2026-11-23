import { lazy, memo, Suspense, useCallback, useEffect, useMemo, useRef, useState, type PointerEvent as ReactPointerEvent } from 'react'
import { createPortal } from 'react-dom'
import { LocateFixed, MapPinned, Maximize2, Pencil, Route, Save, Target, X } from 'lucide-react'
import type { Locale } from '../i18n'
import type {
  AgentTaskStatusResponse,
  CameraMediaStatus,
  InspectionRoute,
  InspectionRouteRequest,
  InspectionTaskStatusResponse,
  LocationEntry,
  MapInfo,
  NavigationDdsSnapshotResponse,
  PathPoint,
  RecordingStatusResponse,
  SSEState,
  ToastKind,
} from '../types'
import * as api from '../services/api'
import { isObservationMode } from '../services/observationMode.ts'
import { navigationSupportHeightFromRunPlan, sceneGoalHeight } from '../services/navigationPreview.ts'
import { mappingObservationPointAt, resolveMappingObservation } from '../services/mappingObservation.ts'
import {
  activeMapRelocalizationTarget,
  currentNativeLocalPath,
  estimateSceneTime,
  freshScenePose,
  freshSource,
  projectScenePath,
  projectScenePose,
  scanCanStandAlone,
  scenePoseEpoch,
  sceneRelocalizationSeed,
  sceneTrailStorageKey,
} from '../services/sceneTelemetry.ts'
import { shouldRefreshMapChunks, type MapChunkFocus } from '../services/mapPreview.ts'
import {
  archivedMapStatus,
  failedMapSaveStatus,
  formatMapSaveProgress,
  mapSaveElapsedMs,
  mapSaveProgressValue,
  mappingCapacityNotice,
  mappingFailureNotice,
  pendingMapSaveStatus,
  savedMapStatus,
  type MapSaveStatus,
} from '../services/mapSavePresentation.ts'
import { mapSaveBlockedReason } from '../services/mapReadiness'
import { liveNavigationStatus, operatorReasonMessage, presentNavigationStatus } from '../services/navigationStatus'
import { useBinaryCloud } from '../hooks/useBinaryCloud'
import { cloudColorRange } from '../services/cloudHeightColor.ts'
import { cloudFramesShareCoordinateEpoch, savedMapNeedsSceneRebind } from '../workers/cloudDecoderCore.ts'
import { useMapSaves } from '../hooks/useMapSaves.ts'
import { useGoalPreview } from '../hooks/useGoalPreview.ts'
import { supportsWebTeleop } from '../services/teleopControl.ts'
import { mapLocalizationLabel, mapLocalizationState } from '../services/mapLabel.ts'
import { LOCAL_PLANNER_DIAGNOSTICS_POLL_MS, localPlannerSampleWarning } from '../services/localPlannerDiagnostics'
import { RECORDING_STATUS_POLL_MS, recordingNeedsRecovery, recordingStatusIsActive } from '../services/recordingStatus'
import { resolveElevationLayer, type ElevationLayerState } from './scene3d/layers/elevationLayer.ts'
import { resolveNativeTraversabilityLayer, type NativeTraversabilityLayerState } from './scene3d/layers/traversabilityLayer.ts'
import { safetyEnvelopeFromRunPlan, type SafetyEnvelope } from './scene3d/layers/safetyEnvelope.ts'
import {
  appendRouteDraftPoint,
  buildInspectionRouteRequest,
  EMPTY_ROUTE_DRAFT,
  ensureRouteStartIntent,
  resolveRouteDraftIdentity,
  routeDraftFromSaved,
  routeDraftSignature,
  sameRouteDraftIdentity,
  saveAndStartRouteDraft,
  selectUniqueOpenRouteTask,
  type RouteDraft,
  type RouteDraftIdentity,
  type RouteStartIntent,
} from '../services/routeDraft.ts'
import type { GoalPickMode } from './scene3d/goalPicking.ts'
import type { MapEditScene, MapEditView } from '../types/mapEdit.ts'
import type { StairScene } from '../types/stairs'
import type { MapEditorHandle } from './MapEditor'
import type { StairEditorHandle } from './StairEditor'
import { ConfirmModal, PromptModal } from './Modal'
import { Scene3D, type Scene3DHandle, type Scene3DLayers } from './Scene3D'
import { SceneHud } from './scene/SceneHud.tsx'
import { GoalConfirmCard } from './scene/GoalConfirmCard.tsx'
import { RouteDraftCard } from './scene/RouteDraftCard.tsx'
import { SceneInspector } from './scene/SceneInspector.tsx'
import type { CameraPipState } from './scene/CameraPip.tsx'
import {
  formatTelemetryValue,
  numericMetric,
  shouldShowSavedMapForProduct,
  showSceneDebugTools,
  TRAIL_MAX,
  type NavigationSelectionMode,
  type SceneLayers,
} from './scene/sceneFormat.ts'
import styles from './SceneView.module.css'

const MapEditor = lazy(() => import('./MapEditor').then(m => ({ default: m.MapEditor })))
const TeleopPanel = lazy(() => import('./TeleopPanel').then(m => ({ default: m.TeleopPanel })))
const CameraPip = lazy(() => import('./scene/CameraPip.tsx'))
const SceneToolsDrawer = lazy(() => import('./scene/SceneToolsDrawer.tsx'))

interface SceneViewProps {
  workspace?: 'mapping' | 'navigation'
  onResetEstop?: () => void
  resetEstopReason?: string
  instructionStatus?: AgentTaskStatusResponse | null
  onTaskPanelMount?: (node: HTMLDivElement | null) => void
  sseState: SSEState
  showToast: (msg: string, kind?: ToastKind) => void
  locale: Locale
  motionStartAllowed: boolean
  motionStartBlockedReason: string
  instructionActive: boolean
  onElevationSubscriptionChange?: (enabled: boolean) => void
  onOpenSavedMap: (name: string | null) => void
  initialRoute?: InspectionRoute | null
  onRouteSaved?: (route: InspectionRoute) => void
  onStartMapping: () => void
  productSwitchAllowed: boolean
  productSwitchReason: string
  onMapEditorExitGuardChange?: (guard: ((proceed: () => void) => void) | null) => void
}

function SceneViewComponent(props: SceneViewProps) {
  const {
    workspace = 'navigation', onResetEstop, resetEstopReason, instructionStatus,
    onTaskPanelMount, sseState, showToast, locale, motionStartAllowed,
    motionStartBlockedReason, instructionActive, onElevationSubscriptionChange,
    onOpenSavedMap, initialRoute, onRouteSaved, onStartMapping, productSwitchAllowed,
    productSwitchReason, onMapEditorExitGuardChange,
  } = props

  const isMappingWorkspace = workspace === 'mapping'
  const observe = isObservationMode()
  const sceneDebugTools = showSceneDebugTools()
  const robotModel = sseState.robotModel === 'unitree/go2' ? 'go2'
    : sseState.robotModel === 'doso/thunder_v4' ? 'thunder_v4' : undefined

  const scene3DRef = useRef<Scene3DHandle>(null)
  const hoverCoordsRef = useRef<HTMLSpanElement>(null)
  const workspaceRef = useRef<HTMLDivElement>(null)
  const navigationPanelsRef = useRef<HTMLDivElement>(null)
  const savePreviewSession = useRef<string | null>(null)
  const recordingStatusPollInFlight = useRef(false)
  const layerTriggerRef = useRef<HTMLButtonElement>(null)
  const inspectorPanelRef = useRef<HTMLElement>(null)
  const layerDismissTimer = useRef<ReturnType<typeof setTimeout> | undefined>(undefined)
  const dismissOnlyCanvasClick = useRef(false)
  const cameraToggleRef = useRef<HTMLButtonElement>(null)
  const mapEditorRef = useRef<MapEditorHandle>(null)
  const stairEditorRef = useRef<StairEditorHandle>(null)
  const mapListRequestInFlight = useRef(false)
  const saveStartedAt = useRef(0)
  const trailSaveThrottleRef = useRef(0)
  const initialMappingView = useRef<string | null>(null)

  const [trailState, setTrailState] = useState<{ key: string | null; points: Array<[number, number, number]> }>({ key: null, points: [] })
  const [drawerOpen, setDrawerOpen] = useState(false)
  const [inspectorOpen, setInspectorOpen] = useState(false)
  const [selectedWorkspaceTool, setWorkspaceTool] = useState<'maps' | 'locations' | 'localization'>('maps')
  const workspaceTool = isMappingWorkspace ? 'maps' : selectedWorkspaceTool
  const [inspectorTab, setInspectorTab] = useState<'status' | 'layers' | 'tools'>('status')
  const [followRobot, setFollowRobot] = useState(true)
  const [cameraPreference, setCameraPreference] = useState(true)
  const [cameraExpanded, setCameraExpanded] = useState(false)
  const [cameraStatus, setCameraStatus] = useState<CameraMediaStatus | null>(null)
  const [cameraPipState, setCameraPipState] = useState<CameraPipState>({ hasFrame: false, lastFrameAt: null })
  const [saveModalOpen, setSaveModalOpen] = useState(false)
  const [autoProcess, setAutoProcess] = useState(true)
  const [recordingView, setRecordingView] = useState<'record' | 'history' | null>(null)
  const [sensorDiagnosticsVisible, setSensorDiagnosticsVisible] = useState(false)
  const [sceneDockTarget, setSceneDockTarget] = useState<HTMLElement | null>(null)
  const [teleopMode, setTeleopMode] = useState(false)
  const [resumePending, setResumePending] = useState(false)
  const [resumeError, setResumeError] = useState<string | null>(null)
  const [liveScanPreference, setLiveScanPreference] = useState<boolean | null>(null)
  const [mappingView, setMappingView] = useState<'coverage' | 'points' | 'global'>('global')
  const [mappingProbe, setMappingProbe] = useState<{ x: number; y: number; epoch: string | null } | null>(null)
  const [recordingStatus, setRecordingStatus] = useState<RecordingStatusResponse | null>(null)
  const [recordingStatusError, setRecordingStatusError] = useState<string | null>(null)
  const [layers, setLayers] = useState<SceneLayers>({
    grid: true, cloud: true, trail: false, path: true, goal: true, robot: true,
    elevation: false, nativeTraversability: false, localPlanner: false,
  })
  const [localNowS, setLocalNowS] = useState(() => Date.now() / 1000)
  const [localPlannerSnapshot, setLocalPlannerSnapshot] = useState<NavigationDdsSnapshotResponse | null>(null)
  const [safetyView, setSafetyView] = useState<'slice' | 'volume'>('slice')
  const [envelopeConfig, setEnvelopeConfig] = useState<{ session: string; shape: SafetyEnvelope | null; supportHeight: number | null } | null>(null)
  const [maps, setMaps] = useState<MapInfo[]>([])
  const [mapListStatus, setMapListStatus] = useState<'loading' | 'ready' | 'error'>('loading')
  const [pointSize, setPointSize] = useState(0.18)
  const [cloudColorMode, setCloudColorMode] = useState<'height' | 'neutral'>('height')
  const [cloudHeightModePreference, setCloudHeightModePreference] = useState<'all' | 'follow' | 'fixed' | null>(null)
  const [cloudHeightAboveBase, setCloudHeightAboveBase] = useState(1)
  const [cloudHeightBelowBase, setCloudHeightBelowBase] = useState(1)
  const [cloudHeightBase, setCloudHeightBase] = useState<{ epoch: string | null; z: number } | null>(null)
  const [fixedCloudHeight, setFixedCloudHeight] = useState<{ epoch: string; z: number; input: string; below?: number; above?: number } | null>(null)
  const [savedMapCloud, setSavedMapCloud] = useState<api.SavedMapPointCloud | undefined>()
  const [savedMapChunkFocus, setSavedMapChunkFocus] = useState<MapChunkFocus | null>(null)
  const [stairEditorOpen, setStairEditorOpen] = useState(false)
  const [mapEditorKey, setMapEditorKey] = useState<string | null>(null)
  const [mapEditState, setMapEditState] = useState<{ key: string; scene: MapEditScene } | null>(null)
  const [mapEditAnchor, setMapEditAnchor] = useState<{ x: number; y: number } | null>(null)
  const [mapEditFooter, setMapEditFooter] = useState<HTMLDivElement | null>(null)
  const [stairScene, setStairScene] = useState<{ key: string; value: StairScene } | null>(null)
  const [savedMapLoadError, setSavedMapLoadError] = useState<string | null>(null)
  const [saveStatus, setSaveStatus] = useState<MapSaveStatus | null>(null)
  const [saveTiming, setSaveTiming] = useState({ elapsedMs: 0, observedAt: 0 })
  const [saveProgress, setSaveProgress] = useState<number | undefined>()
  const [saveClock, setSaveClock] = useState(0)
  const [navigationSelectionMode, setNavigationSelectionMode] = useState<NavigationSelectionMode>(initialRoute ? 'route' : 'single')
  const [goalPickMode, setGoalPickMode] = useState<GoalPickMode>('plane')
  const [routeDraft, setRouteDraft] = useState<RouteDraft>(() => initialRoute ? routeDraftFromSaved(initialRoute) : EMPTY_ROUTE_DRAFT)
  const [routeName, setRouteName] = useState(initialRoute?.name || '连续点路线')
  const [savedDraftRoute, setSavedDraftRoute] = useState<{ signature: string; id: string; revision: number } | null>(() => initialRoute ? {
    signature: routeDraftSignature(routeDraftFromSaved(initialRoute), 0.45, initialRoute.name || '连续点路线'),
    id: initialRoute.id, revision: initialRoute.revision ?? 1,
  } : null)
  const [routeStartIntent, setRouteStartIntent] = useState<RouteStartIntent | null>(null)
  const [routeTaskId, setRouteTaskId] = useState<string | null>(null)
  const [routeTaskStatus, setRouteTaskStatus] = useState<InspectionTaskStatusResponse | null>(null)
  const [routeTaskError, setRouteTaskError] = useState<string | null>(null)
  const [routeActionPending, setRouteActionPending] = useState<'save' | 'start' | 'pause' | 'resume' | 'cancel' | null>(null)
  const [locationDeleteTarget, setLocationDeleteTarget] = useState<LocationEntry | null>(null)
  const [locationsOverride, setLocationsOverride] = useState<LocationEntry[] | null>(null)
  const [deleteTarget, setDeleteTarget] = useState<string | null>(null)
  const [renameTarget, setRenameTarget] = useState<string | null>(null)

  useEffect(() => {
    const ws = workspaceRef.current, panels = navigationPanelsRef.current
    if (!ws || !panels) return
    const reserve = () => {
      const inset = Math.max(0, ws.getBoundingClientRect().bottom - panels.getBoundingClientRect().top) + 12
      ws.style.setProperty('--scene-task-inset', `${inset}px`)
    }
    const observer = new ResizeObserver(reserve)
    observer.observe(ws); observer.observe(panels); reserve()
    return () => { observer.disconnect(); ws.style.removeProperty('--scene-task-inset') }
  }, [])

  useEffect(() => {
    savePreviewSession.current = sseState.session?.product_session_id ?? ''
    return () => { savePreviewSession.current = null }
  }, [sseState.session?.product_session_id])

  useEffect(() => { setSceneDockTarget(document.getElementById('scene-actions-slot')) }, [])

  const saveActive = saveStatus?.state === 'saving' || saveStatus?.state === 'pending'
  useEffect(() => {
    if (!saveActive) return
    const timer = window.setInterval(() => setSaveClock(Date.now()), 1000)
    return () => window.clearInterval(timer)
  }, [saveActive])

  const cancelLayerDismiss = useCallback(() => {
    clearTimeout(layerDismissTimer.current)
    layerDismissTimer.current = undefined
  }, [])
  useEffect(() => cancelLayerDismiss, [inspectorOpen, inspectorTab, cancelLayerDismiss])

  const leaveLayers = useCallback((event: ReactPointerEvent) => {
    if (event.pointerType !== 'mouse' || inspectorTab !== 'layers') return
    cancelLayerDismiss()
    const next = event.relatedTarget instanceof Node ? event.relatedTarget : null
    if (next && (layerTriggerRef.current?.contains(next) || inspectorPanelRef.current?.contains(next))) return
    layerDismissTimer.current = setTimeout(() => setInspectorOpen(false), 220)
  }, [cancelLayerDismiss, inspectorTab])

  const openWorkspaceTool = useCallback((tool: 'maps' | 'locations' | 'localization') => {
    setWorkspaceTool(tool)
    setTeleopMode(false)
    setDrawerOpen(true)
  }, [])

  const refreshRecordingStatus = useCallback(async () => {
    if (recordingStatusPollInFlight.current) return
    recordingStatusPollInFlight.current = true
    try {
      setRecordingStatus(await api.fetchRecordingStatus())
      setRecordingStatusError(null)
    } catch (cause: unknown) {
      setRecordingStatusError(cause instanceof Error ? cause.message : String(cause))
    } finally {
      recordingStatusPollInFlight.current = false
    }
  }, [])

  useEffect(() => {
    if (observe) return
    void refreshRecordingStatus()
    const timer = window.setInterval(() => void refreshRecordingStatus(), RECORDING_STATUS_POLL_MS)
    return () => window.clearInterval(timer)
  }, [refreshRecordingStatus, observe])

  useEffect(() => {
    setLocalNowS(Date.now() / 1000)
    const timer = window.setInterval(() => setLocalNowS(Date.now() / 1000), 1000)
    return () => window.clearInterval(timer)
  }, [])

  // Poll camera status; hide camera toggle and skip mounting WebRTC/WS when not loaded.
  useEffect(() => {
    if (!sseState.connected) return
    let disposed = false
    let timer: ReturnType<typeof setTimeout>
    const poll = async () => {
      try {
        const status = await api.fetchCameraStatus()
        if (!disposed) setCameraStatus(status)
      } catch {
        if (!disposed) setCameraStatus(null)
      } finally {
        if (!disposed) timer = setTimeout(poll, 3000)
      }
    }
    void poll()
    return () => { disposed = true; clearTimeout(timer) }
  }, [sseState.connected])

  const cameraAvailable = cameraPipState.hasFrame || cameraPipState.lastFrameAt !== null
    || (cameraStatus !== null && cameraStatus.status !== 'not_loaded')
  const cameraVisible = cameraPreference && cameraAvailable
  const cameraPipLabel = cameraPipState.hasFrame ? '实时画面'
    : cameraPipState.lastFrameAt ? '画面已暂停' : '等待画面'

  const rasterNowS = estimateSceneTime(localNowS, sseState.stateSnapshot?.ts, sseState.stateSnapshotReceivedAt)
  const scanOverlayEnabled = useMemo(() => {
    if (typeof window === 'undefined') return false
    const params = new URLSearchParams(window.location.search)
    const flag = params.get('scan') ?? params.get('debug_scan')
    return flag == null || !['0', 'false', 'off'].includes(flag.toLowerCase())
  }, [])
  const localCloud = useBinaryCloud('/ws/cloud', '/api/v1/map/points?max_points=60000', 4)
  const showGlobalMapping = sseState.session?.product === 'map' && mappingView === 'global'
  const globalCloud = useBinaryCloud(null,
    showGlobalMapping ? '/api/v1/map/global/points?max_points=120000&format=binary' : null, 1)
  const cloud = showGlobalMapping ? globalCloud : localCloud
  const scanCloud = useBinaryCloud(scanOverlayEnabled ? '/ws/scan' : null, null, 10)
  const alignedScanCloud = scanOverlayEnabled
    && freshSource(scanCloud.stampS, rasterNowS)
    && (cloudFramesShareCoordinateEpoch(cloud, scanCloud) || scanCanStandAlone(scanCloud, cloud))
    ? scanCloud : null

  // Poll native navigation diagnostics snapshot.
  useEffect(() => {
    let disposed = false
    let inFlight = false
    const refresh = async () => {
      if (inFlight) return
      inFlight = true
      try {
        const snapshot = await api.fetchNavigationDdsSnapshot()
        if (!disposed) setLocalPlannerSnapshot(snapshot)
      } catch {
        if (!disposed) setLocalPlannerSnapshot(null)
      } finally { inFlight = false }
    }
    void refresh()
    const timer = window.setInterval(refresh, LOCAL_PLANNER_DIAGNOSTICS_POLL_MS)
    return () => { disposed = true; window.clearInterval(timer) }
  }, [])

  const localization = sseState.stateSnapshot?.localization
  const poseEpoch = scenePoseEpoch(sseState.session?.product_session_id, sseState.slamDiag?.data ?? localization)
  const odom = sseState.odometry
  const telemetryFresh = sseState.connected && freshScenePose(odom?.ts, rasterNowS, sseState.session?.env, localization)
  const mapOdom = telemetryFresh ? projectScenePose(odom) : null
  const poseAvailable = mapOdom !== null
  const robotX = mapOdom?.x ?? 0
  const robotY = mapOdom?.y ?? 0
  const robotZ = mapOdom?.z ?? 0
  const yaw = mapOdom?.yaw ?? 0
  const displayRobotX = poseAvailable ? formatTelemetryValue(robotX, 2) : '--'
  const displayRobotY = poseAvailable ? formatTelemetryValue(robotY, 2) : '--'
  const displayRobotZ = poseAvailable ? formatTelemetryValue(mapOdom.z ?? 0, 2) : '--'
  const displayYawDeg = poseAvailable ? `${formatTelemetryValue((yaw * 180) / Math.PI, 0)}°` : '--'

  const nativeStatus = localPlannerSnapshot?.nav_endpoint
  const nativeFresh = sseState.connected && freshSource(nativeStatus?.stamp_s, rasterNowS)
  const nativeProduct = nativeStatus?.native_product as { product_session_id?: string; session_id?: string } | undefined
  const nativeSession = nativeProduct?.product_session_id ?? nativeProduct?.session_id ?? ''
  const safetyEnvelope = nativeFresh && envelopeConfig?.session === nativeSession ? envelopeConfig.shape : null
  const navigationSupportHeight = envelopeConfig?.session === nativeSession ? envelopeConfig.supportHeight : null

  useEffect(() => {
    if (!sseState.connected || !nativeSession) return
    let disposed = false
    void api.fetchRuntimeDataflow().then(data => {
      if (disposed) return
      if (data.runtime_boundary.product_session_id !== nativeSession) { setEnvelopeConfig(null); return }
      setEnvelopeConfig({
        session: nativeSession,
        shape: safetyEnvelopeFromRunPlan(data.run_plan),
        supportHeight: navigationSupportHeightFromRunPlan(data.run_plan),
      })
    }).catch(() => { if (!disposed) setEnvelopeConfig(null) })
    return () => { disposed = true }
  }, [nativeSession, sseState.connected])

  const sseGlobalPath = useMemo<PathPoint[]>(() => (
    sseState.connected ? projectScenePath(sseState.globalPath?.points ?? [], sseState.globalPath?.frame_id) : []
  ), [sseState.connected, sseState.globalPath])
  const sseLocalPath = useMemo<PathPoint[]>(() => (
    sseState.connected && freshSource(sseState.localPath?.stamp_s, rasterNowS)
      ? projectScenePath(sseState.localPath?.points ?? [], sseState.localPath?.frame_id) : []
  ), [sseState.connected, sseState.localPath, rasterNowS])
  const nativeGlobalPath = useMemo<PathPoint[]>(() => {
    const value = nativeStatus?.global_path
    if (!nativeFresh || !Array.isArray(value)) return []
    const pts = value.map(p => Array.isArray(p) ? { x: p[0], y: p[1], z: p[2] ?? 0 } : p)
      .filter((p): p is PathPoint => p != null && Number.isFinite(p.x) && Number.isFinite(p.y))
    return projectScenePath(pts, nativeStatus?.planning_frame_id)
  }, [nativeFresh, nativeStatus?.global_path, nativeStatus?.planning_frame_id])
  const nativeLocalPath = useMemo<PathPoint[]>(() => (
    currentNativeLocalPath(nativeStatus, sseState.connected, rasterNowS)
  ), [nativeStatus, sseState.connected, rasterNowS])

  const nativeLocalPathActive = nativeFresh && nativeLocalPath.length > 0
  const path = nativeFresh && nativeGlobalPath.length > 0 ? nativeGlobalPath : sseGlobalPath
  const localPathPts = nativeLocalPathActive ? nativeLocalPath : sseLocalPath
  const mapSceneGraph = sseState.sceneGraph?.frame_id === 'map' ? sseState.sceneGraph : null

  const lastLocal = nativeStatus?.last_local as Record<string, unknown> | undefined
  const tracking = lastLocal?.tracking as Record<string, unknown> | undefined
  const teleop = nativeStatus?.teleop as Record<string, unknown> | undefined
  const request = teleop?.request as Record<string, unknown> | undefined
  const requestedMotion = Boolean(request && [request.vx, request.vy, request.wz].some(v => typeof v === 'number' && Math.abs(v) > 0.001))
  const finalCommand = nativeStatus?.final_cmd_vel as Record<string, unknown> | undefined
  const commandValues = (value: Record<string, unknown> | undefined) =>
    [value?.vx, value?.vy, value?.wz].map(v => typeof v === 'number' && Number.isFinite(v) ? formatTelemetryValue(v, 2) : '—')
  const poseLabel = mapLocalizationLabel(mapLocalizationState(sseState, localNowS), locale)

  const navigationStatus = liveNavigationStatus(sseState, localNowS)
  const navigationFresh = navigationStatus !== null
  const navigationView = presentNavigationStatus(navigationStatus, locale)
  useEffect(() => {
    if (!resumePending) return
    const confirmed = navigationFresh && !navigationView.control.resumeRequired
    const timer = setTimeout(() => {
      setResumePending(false)
      setResumeError(confirmed ? null : '未收到恢复确认，请重试')
    }, confirmed ? 0 : 8000)
    return () => clearTimeout(timer)
  }, [resumePending, navigationFresh, navigationView.control.resumeRequired])

  const missionState = navigationView.task.state
  const missionStateLabel = navigationView.task.label
  const waitingForRoute = ['EXECUTING', 'RECOVERING'].includes(missionState) && navigationStatus?.task.reason === 'replan_waiting'
  const hasGoal = ['PLANNING', 'EXECUTING', 'RECOVERING', 'PAUSED'].includes(missionState)
  const plannerLabel = !nativeFresh ? '规划未更新'
    : localPathPts.length > 1 && tracking?.active === true
      ? tracking.execution_frozen === true ? '轨迹已暂停' : '跟踪轨迹中'
      : requestedMotion || hasGoal ? '等待路径' : '空闲'
  const currentPlannerIssue = nativeFresh && (requestedMotion || hasGoal || missionState === 'FAILED')
    && localPathPts.length < 2 && typeof lastLocal?.reason === 'string'
    && !['superseded_by_new_goal', 'local_plan_pending'].includes(lastLocal.reason)
    && lastLocal.path_found === false ? lastLocal.reason : null
  const plannerIssueLabel = currentPlannerIssue ? operatorReasonMessage(currentPlannerIssue, locale) : null
  const motionHeld = navigationView.motion.permission.state === 'HELD' || navigationView.motion.permission.state === 'ESTOPPED'
  const motionHoldMessage = navigationView.motion.message
    || (waitingForRoute && navigationView.motion.permission.state === 'HELD' ? missionStateLabel : '')
    || navigationView.motion.permission.label
  const plannerAttention = waitingForRoute ? missionStateLabel : missionState === 'FAILED' ? plannerIssueLabel : null
  const operatorAttention = navigationView.control.resumeRequired || navigationView.motion.permission.state === 'ESTOPPED' || !!plannerAttention

  const slamHz = sseState.slamStatus?.slam_hz ?? 0
  const slamDiag = sseState.slamDiag?.data ?? {}
  const capacityNotice = mappingCapacityNotice(sseState.session?.product, slamDiag)
  const mappingNotice = (sseState.connected ? mappingFailureNotice(sseState.session?.product, slamDiag) : null) ?? capacityNotice
  const processedScanHz = numericMetric(slamDiag, 'processed_scan_hz') ?? slamHz
  const lidarInputHz = numericMetric(slamDiag, 'lidar_input_hz')
  const displayedMapPoints = numericMetric(slamDiag, 'map_points') ?? sseState.slamStatus?.map_points

  const session = sseState.session
  const saveBlockedReason = mapSaveBlockedReason(session)
  const localizationBackend = session?.localization_backend ?? session?.slam_profile ?? sseState.slamStatus?.mode ?? 'unknown'
  const activeMap = session?.active_map
  const activeMapName = activeMap ?? null
  const trailKey = sceneTrailStorageKey(activeMap, poseEpoch)
  const trail = trailState.key === trailKey ? trailState.points : []
  const savedMapRelocalizeSupported = session?.saved_map_relocalization_supported ?? session?.relocalization_supported ?? false
  const recoveryMethod = session?.recovery_method ?? '--'
  const relocalizeUnavailableMessage = `当前定位不支持保存地图重定位（${localizationBackend} · ${recoveryMethod}）`
  const canAcceptGoal = navigationView.goalAdmission.state === 'ACCEPTING'
  const currentProduct = session?.product
  const isExplorationSession = currentProduct === 'explore'
  const isMappingSession = currentProduct === 'map'
  const activeMapContentEpoch = maps.find(map => map.name === activeMapName)?.content_epoch ?? null
  const showSavedMapInScene = Boolean(activeMapName && shouldShowSavedMapForProduct(currentProduct))
  const liveScanVisible = liveScanPreference ?? (!isMappingSession && !showSavedMapInScene)
  const savedMapForScene = showSavedMapInScene && savedMapCloud?.mapName === activeMapName ? savedMapCloud : undefined
  const savedMapFlat = savedMapCloud?.points
  const stairMapKey = `${savedMapForScene?.mapName}:${savedMapForScene?.contentEpoch}`
  const mapSourceKey = `${stairMapKey}:${savedMapForScene?.frameId}`
  const mapEditing = mapEditorKey === mapSourceKey && !!savedMapForScene && !observe && !isMappingWorkspace && !isMappingSession
  const stairEditing = stairEditorOpen && !!savedMapForScene && !observe && !isMappingWorkspace && !isMappingSession
  const requiredSavedMapLod = mapEditing || stairEditing ? 'full' : 'preview'
  const shownMapEdit = mapEditing && mapEditState?.key === mapSourceKey ? mapEditState.scene : null
  const shownStairs = stairEditing && stairScene?.key === stairMapKey ? stairScene.value : null

  const onMapEditSceneChange = useCallback((scene: MapEditScene) => setMapEditState({ key: mapSourceKey, scene }), [mapSourceKey])
  const onMapEditView = useCallback((view: MapEditView) => { scene3DRef.current?.mapEditView(view) }, [])
  const closeMapEditor = useCallback(() => {
    setMapEditorKey(null)
    requestAnimationFrame(() => document.querySelector<HTMLElement>('[aria-label="视图设置"]')?.focus())
  }, [])
  const openMapEditor = useCallback(() => {
    setMapEditorKey(mapSourceKey); setStairEditorOpen(false); setInspectorOpen(false); setDrawerOpen(false)
    setTeleopMode(false); setFollowRobot(false); setLayers(value => ({ ...value, cloud: true }))
  }, [mapSourceKey])
  useEffect(() => {
    if (mapEditorKey && mapEditorKey !== mapSourceKey) showToast('地图来源已变化，旧草稿未应用', 'error')
  }, [mapEditorKey, mapSourceKey, showToast])
  const onStairSceneChange = useCallback((value: StairScene) => setStairScene({ key: stairMapKey, value }), [stairMapKey])

  const mapColorHeightRange = useMemo(() => cloudColorRange(savedMapForScene?.points ?? []), [savedMapForScene?.points])
  const cloudHeightKey = `${activeMap ?? ''}:${poseEpoch ?? ''}`
  const cloudHeightMode = cloudHeightModePreference ?? 'all'
  const lastCloudHeight = cloudHeightBase?.epoch === cloudHeightKey ? cloudHeightBase.z : null
  const followedCloudHeight = poseAvailable ? robotZ : lastCloudHeight
  const currentFixedHeight = fixedCloudHeight?.epoch === cloudHeightKey ? fixedCloudHeight : null
  const fixedHeightBase = followedCloudHeight ?? (mapColorHeightRange ? (mapColorHeightRange.min + mapColorHeightRange.max) / 2 : null)
  const displayHeight = cloudHeightMode === 'fixed' ? currentFixedHeight?.z ?? fixedHeightBase ?? 0 : followedCloudHeight
  const cloudMinZ = cloudHeightMode !== 'all' && displayHeight !== null ? displayHeight - (cloudHeightMode === 'fixed' ? currentFixedHeight?.below ?? 1 : cloudHeightBelowBase) : null
  const cloudMaxZ = cloudHeightMode !== 'all' && displayHeight !== null ? displayHeight + (cloudHeightMode === 'fixed' ? currentFixedHeight?.above ?? 1 : cloudHeightAboveBase) : null
  useEffect(() => {
    if (!poseAvailable) return
    setCloudHeightBase(current => current?.epoch === cloudHeightKey && current.z === robotZ ? current : { epoch: cloudHeightKey, z: robotZ })
  }, [poseAvailable, cloudHeightKey, robotZ])
  useEffect(() => {
    if (cloudHeightMode !== 'fixed' || fixedHeightBase === null) return
    setFixedCloudHeight(current => current?.epoch === cloudHeightKey ? current : { epoch: cloudHeightKey, z: fixedHeightBase, input: fixedHeightBase.toFixed(2) })
  }, [cloudHeightMode, cloudHeightKey, fixedHeightBase])
  const colorHeightRange = useMemo(() => cloudMinZ !== null && cloudMaxZ !== null ? { min: cloudMinZ, max: cloudMaxZ } : mapColorHeightRange, [cloudMinZ, cloudMaxZ, mapColorHeightRange])
  const cloudHeightDomain = useMemo(() => {
    let min = -3, max = 3
    const points = savedMapForScene?.points ?? []
    for (let i = 2; i < points.length; i += 3) {
      if (Number.isFinite(points[i])) { min = Math.min(min, points[i] - 0.5); max = Math.max(max, points[i] + 0.5) }
    }
    return { min, max }
  }, [savedMapForScene?.points])

  const routeDraftIdentity = useMemo<RouteDraftIdentity | null>(() => {
    const activeRecord = maps.find(map => map.name === activeMapName && map.is_active)
    return resolveRouteDraftIdentity(activeMapName, activeRecord?.content_epoch, savedMapForScene?.contentEpoch)
  }, [activeMapName, maps, savedMapForScene?.contentEpoch])
  const routeTaskOpen = Boolean(routeTaskId && !routeTaskStatus?.terminal)
  const routeDraftLocked = routeTaskOpen || routeActionPending !== null
  const normalizedRouteName = routeName.trim() || '连续点路线'

  const routeDisabledReason = observe ? '只读监控'
    : navigationView.control.resumeRequired ? '请解除控制暂停'
      : !motionStartAllowed ? motionStartBlockedReason
        : canAcceptGoal ? '' : '导航未就绪'
  const goalDisabledReason = observe ? '只读监控' : instructionActive ? '请先结束当前指令任务' : ''
  const canSendGoal = goalDisabledReason === ''
  const canStartRoute = routeDisabledReason === ''
  const robotStatusMessage = !sseState.connected ? '等待连接'
    : navigationView.control.resumeRequired ? '控制已暂停'
      : motionHeld ? motionHoldMessage
        : operatorAttention ? plannerAttention
          : !observe && !isMappingSession && !canStartRoute ? routeDisabledReason : null
  const previewDisabledReason = !sseState.connected ? '连接断开'
    : !odom ? '等待位姿'
      : !telemetryFresh ? '定位已过期'
        : !poseAvailable ? '等待地图位姿' : ''

  const disableFollowRobot = useCallback(() => setFollowRobot(false), [])
  const goal = useGoalPreview({
    mapOdom, poseAvailable, robotX, robotY, robotZ, hasGoal, observe,
    isMappingWorkspace, isMappingSession, isExplorationSession, navigationSelectionMode,
    navigationSupportHeight, previewDisabledReason, canSendGoal, goalDisabledReason,
    motionStartAllowed, motionStartBlockedReason,
    sessionResetKey: `${activeMapName ?? ''}:${showSavedMapInScene}:${session?.product_session_id ?? ''}`,
    connectionResetKey: `${activeMapName ?? ''}:${showSavedMapInScene}:${session?.product_session_id ?? ''}:${sseState.connected}`,
    locale, showToast, onSelectFollowOff: disableFollowRobot,
  })

  const currentRouteSignature = routeDraftSignature(routeDraft, goal.goalAcceptanceRadius, normalizedRouteName)
  const routeDraftSaved = savedDraftRoute?.signature === currentRouteSignature
  const runningRouteMatchesDraft = Boolean(
    routeTaskOpen && savedDraftRoute
    && routeTaskStatus?.identity.route_id === savedDraftRoute.id
    && routeTaskStatus.identity.route_revision === savedDraftRoute.revision
    && routeTaskStatus.identity.map_id === routeDraft.identity?.mapId
    && routeTaskStatus.identity.map_content_epoch === routeDraft.identity?.contentEpoch,
  )
  const showRouteDraft = !routeTaskOpen || runningRouteMatchesDraft
  const routeTaskPointCount = routeTaskStatus?.found && routeTaskStatus.progress.point_count > 0 ? routeTaskStatus.progress.point_count : null
  const routePointCountLabel = routeTaskOpen ? (routeTaskPointCount === null ? '读取中' : `${routeTaskPointCount} 点`) : `${routeDraft.points.length} 点`
  const routeStartHint = routeTaskOpen ? ''
    : routeActionPending === 'start' ? '提交启动中…'
      : routeDraft.points.length === 1 ? '再加 1 点可开始'
        : routeDraft.points.length === 0 ? '点击地图添加点位'
          : !sseState.connected ? '连接中断'
            : !routeDraftIdentity ? '读取地图中…'
              : !canStartRoute ? routeDisabledReason : '确认点位后可开始'

  const mappingObservation = useMemo(() => resolveMappingObservation(
    sseState.connected && isMappingSession ? sseState.mapScene : null, { nowS: rasterNowS },
  ), [sseState.connected, isMappingSession, sseState.mapScene, rasterNowS])
  const showMappingObservation = isMappingSession && mappingView === 'coverage'
  const canProbeMapping = sceneDebugTools && showMappingObservation && mappingObservation.status === 'ready'
  const currentMappingProbe = canProbeMapping && mappingProbe?.epoch === poseEpoch ? mappingProbe : null
  const mappingProbeCell = currentMappingProbe ? mappingObservationPointAt(mappingObservation, currentMappingProbe.x, currentMappingProbe.y) : null
  const mappingProbeLabel = mappingProbeCell?.label ?? '窗口外'

  useEffect(() => {
    const key = `${session?.product_session_id}:${poseEpoch}:${mappingView}`
    if (!isMappingSession || !poseAvailable || initialMappingView.current === key) return
    initialMappingView.current = key
    if (mappingView === 'coverage') scene3DRef.current?.topView(6)
    else scene3DRef.current?.resetCamera()
  }, [isMappingSession, session?.product_session_id, poseEpoch, poseAvailable, mappingView])

  const elevationState = useMemo<ElevationLayerState>(() => (
    layers.elevation
      ? resolveElevationLayer(sseState.mapScene, { nowS: rasterNowS, savedMapFrameId: savedMapForScene?.frameId })
      : { status: 'unavailable', message: '未启用' }
  ), [layers.elevation, rasterNowS, savedMapForScene?.frameId, sseState.mapScene])
  const nativeTraversabilityState = useMemo<NativeTraversabilityLayerState>(() => (
    layers.nativeTraversability
      ? resolveNativeTraversabilityLayer(sseState.nativeTraversability, {
        nowS: rasterNowS, allowedFrameIds: [sseState.mapScene?.frame_id, savedMapForScene?.frameId],
      })
      : { status: 'unavailable', message: '未启用' }
  ), [layers.nativeTraversability, rasterNowS, savedMapForScene?.frameId, sseState.nativeTraversability, sseState.mapScene?.frame_id])
  const localPlannerSampleWarningText = localPlannerSampleWarning(localPlannerSnapshot)
  const savedLocations = locationsOverride ?? sseState.locations?.locations ?? []

  const recordingRecoveryRequired = recordingNeedsRecovery(recordingStatus)
  const recordingActive = recordingStatusIsActive(recordingStatus)
  const recordingToolbarState = recordingStatusError || recordingStatus === null ? '未知'
    : recordingRecoveryRequired ? '需恢复'
      : recordingStatus.state === 'preparing' ? '准备中'
        : recordingStatus.state === 'recording' ? '录制中'
          : recordingStatus.state === 'stopping' ? '停止中'
            : recordingStatus.state === 'failed' ? '失败'
              : recordingActive ? '进行中'
                : recordingStatus.healthy === false ? '异常'
                  : recordingStatus.available === false ? '不可用'
                    : recordingStatus.state === 'completed' ? '已完成'
                      : recordingStatus.state === 'idle' ? '空闲' : null
  const recordingToolbarTitle = recordingRecoveryRequired ? '录制状态异常，请停止恢复'
    : recordingStatusError ? `录制状态异常：${recordingStatusError}` : '数据录制'

  const loadMaps = useCallback(async () => {
    if (mapListRequestInFlight.current) return
    mapListRequestInFlight.current = true
    setMapListStatus('loading')
    try { setMaps(await api.fetchMaps()); setMapListStatus('ready') }
    catch { setMapListStatus('error') }
    finally { mapListRequestInFlight.current = false }
  }, [])

  useEffect(() => { if (!observe) void loadMaps() }, [activeMapName, loadMaps, observe, session?.product_session_id, sseState.connected])
  useEffect(() => { setLocationsOverride(null) }, [sseState.locations?.count, sseState.locations?.ts])
  useEffect(() => {
    if (!routeDraft.identity) return
    const changed = !activeMapName || routeDraft.identity.mapId !== activeMapName
      || Boolean(routeDraftIdentity && !sameRouteDraftIdentity(routeDraft.identity, routeDraftIdentity))
    if (!changed) return
    setRouteDraft(EMPTY_ROUTE_DRAFT); setSavedDraftRoute(null); setRouteStartIntent(null); setRouteName('连续点路线')
  }, [activeMapName, routeDraft.identity, routeDraftIdentity])
  useEffect(() => { setRouteStartIntent(null) }, [goal.goalAcceptanceRadius])

  useEffect(() => {
    if (!routeTaskId || !sseState.connected) return
    let cancelled = false
    const refresh = async () => {
      try {
        const status = await api.fetchInspectionTask(routeTaskId)
        if (!cancelled) { setRouteTaskStatus(status); setRouteTaskError(null) }
      } catch (error: unknown) {
        if (!cancelled) setRouteTaskError(error instanceof Error ? error.message : String(error))
      }
    }
    void refresh()
    if (routeTaskStatus?.terminal) return () => { cancelled = true }
    const timer = window.setInterval(() => void refresh(), 1500)
    return () => { cancelled = true; window.clearInterval(timer) }
  }, [routeTaskId, routeTaskStatus?.terminal, sseState.connected])

  useEffect(() => {
    if (navigationSelectionMode !== 'route' || !sseState.connected || !activeMapName || routeTaskId) return
    let cancelled = false
    api.fetchInspectionTasks({ mapId: activeMapName, includeTerminal: false, limit: 2 })
      .then(result => {
        if (cancelled) return
        const selection = selectUniqueOpenRouteTask(result.tasks)
        if (selection.kind === 'one') {
          setRouteTaskId(selection.task.task_id); setRouteTaskStatus(selection.task); setRouteTaskError(null)
        } else if (selection.kind === 'ambiguous') {
          setRouteTaskError('存在多个进行中任务')
        }
      })
      .catch(error => { if (!cancelled) setRouteTaskError(error instanceof Error ? error.message : String(error)) })
    return () => { cancelled = true }
  }, [activeMapName, navigationSelectionMode, routeTaskId, sseState.connected, sseState.inspectionTaskEvent?.event_id])

  // Trail history
  useEffect(() => {
    let points: Array<[number, number, number]> = []
    try {
      const raw = trailKey ? sessionStorage.getItem(trailKey) : null
      const parsed: unknown = raw ? JSON.parse(raw) : null
      if (Array.isArray(parsed)) {
        points = parsed.filter((p): p is [number, number, number] =>
          Array.isArray(p) && p.length === 3 && p.every(Number.isFinite) && Math.abs(p[0]) < 100 && Math.abs(p[1]) < 100,
        ).slice(-TRAIL_MAX)
      }
    } catch { /* ignore */ }
    setTrailState({ key: trailKey, points })
  }, [trailKey])

  useEffect(() => {
    if (!poseAvailable || trailKey === null) return
    setTrailState(previous => {
      const points = previous.key === trailKey ? previous.points : []
      const last = points.at(-1)
      if (last && Math.hypot(robotX - last[0], robotY - last[1], robotZ - last[2]) <= 0.05) return previous
      return { key: trailKey, points: [...points, [robotX, robotY, robotZ] as [number, number, number]].slice(-TRAIL_MAX) }
    })
  }, [poseAvailable, robotX, robotY, robotZ, trailKey])

  useEffect(() => {
    if (!trailKey || trailState.key !== trailKey) return
    const now = Date.now()
    if (now - trailSaveThrottleRef.current < 1000) return
    trailSaveThrottleRef.current = now
    try { sessionStorage.setItem(trailKey, JSON.stringify(trailState.points)) } catch { /* ignore */ }
  }, [trailState, trailKey])

  useEffect(() => {
    setSavedMapCloud(undefined); setSavedMapLoadError(null); setSavedMapChunkFocus(null)
  }, [activeMapName, showSavedMapInScene, session?.product_session_id, sseState.connected])

  useEffect(() => {
    if (!showSavedMapInScene || !poseAvailable || requiredSavedMapLod === 'full' || savedMapCloud?.chunked === false) return
    const liveFocus = { x: robotX, y: robotY }
    const reference = savedMapChunkFocus ?? savedMapCloud?.chunkCenter
    if (shouldRefreshMapChunks(reference, liveFocus, savedMapCloud?.chunkSizeM ?? undefined)) setSavedMapChunkFocus(liveFocus)
  }, [poseAvailable, requiredSavedMapLod, robotX, robotY, savedMapChunkFocus, savedMapCloud?.chunkCenter, savedMapCloud?.chunkSizeM, savedMapCloud?.chunked, showSavedMapInScene])

  useEffect(() => {
    if (!showSavedMapInScene || !activeMapName || !sseState.connected) return
    if (!observe && mapListStatus === 'loading' && activeMapContentEpoch == null) return
    const savedMapNeedsEpochRebind = savedMapCloud !== undefined && savedMapNeedsSceneRebind(
      { frameId: cloud.frameId, epoch: cloud.epoch }, { frameId: savedMapCloud.frameId, epoch: savedMapCloud.epoch },
    )
    const contentEpochChanged = activeMapContentEpoch != null && savedMapCloud?.contentEpoch != null && savedMapCloud.contentEpoch !== activeMapContentEpoch
    const needsLodUpgrade = requiredSavedMapLod === 'full' && savedMapCloud?.lod !== 'full'
    const needsChunkRefresh = requiredSavedMapLod !== 'full' && savedMapCloud?.chunked === true
      && shouldRefreshMapChunks(savedMapCloud.chunkCenter, savedMapChunkFocus, savedMapCloud.chunkSizeM ?? undefined)
    if (savedMapFlat !== undefined && !savedMapNeedsEpochRebind && !contentEpochChanged && !needsLodUpgrade && !needsChunkRefresh) return

    let cancelled = false
    let retryTimer: ReturnType<typeof setTimeout> | null = null
    let activeAbort: AbortController | null = null
    const targetContentEpoch = activeMapContentEpoch ?? savedMapCloud?.contentEpoch ?? null
    const loadSavedMap = () => {
      activeAbort?.abort()
      const abort = new AbortController()
      activeAbort = abort
      api.fetchSavedMapPointCloud(activeMapName, {
        lod: requiredSavedMapLod, contentEpoch: targetContentEpoch,
        streamChunks: requiredSavedMapLod !== 'full', focus: savedMapChunkFocus, signal: abort.signal,
      })
        .then(savedMap => { if (!cancelled) { setSavedMapCloud(savedMap); setSavedMapLoadError(null) } })
        .catch((error: unknown) => {
          if (!cancelled && !abort.signal.aborted) {
            setSavedMapLoadError(error instanceof Error ? error.message : String(error))
            retryTimer = setTimeout(loadSavedMap, 1500)
          }
        })
    }
    loadSavedMap()
    return () => { cancelled = true; activeAbort?.abort(); if (retryTimer !== null) clearTimeout(retryTimer) }
  }, [activeMapContentEpoch, activeMapName, cloud.epoch, cloud.frameId, mapListStatus, observe, requiredSavedMapLod, savedMapChunkFocus, savedMapCloud, savedMapFlat, showSavedMapInScene, session?.product_session_id, sseState.connected])

  const selectNavigationMode = useCallback((mode: NavigationSelectionMode) => {
    if (routeDraftLocked) return
    setNavigationSelectionMode(mode)
    if (mode === 'route') goal.clearPendingGoal()
  }, [goal.clearPendingGoal, routeDraftLocked])

  const handleRouteDraftPoint = useCallback((x: number, y: number, selectedZ?: number, mode: GoalPickMode = 'plane') => {
    if (routeDraftLocked) return
    if (!routeDraftIdentity) { showToast('等待活动地图加载', 'error'); return }
    const z = sceneGoalHeight(undefined, selectedZ, mode, navigationSupportHeight)
    if (z === null) { showToast(mode === 'surface' ? '等待支撑高度' : '等待定位高度', 'error'); return }
    setRouteDraft(current => appendRouteDraftPoint(current, routeDraftIdentity, { x, y, z }))
    setSavedDraftRoute(null); setRouteStartIntent(null); setRouteTaskError(null); setFollowRobot(false)
  }, [routeDraftIdentity, routeDraftLocked, showToast, navigationSupportHeight])

  const editRouteDraft = useCallback((edit: (draft: RouteDraft) => RouteDraft) => {
    if (routeDraftLocked) return
    setRouteDraft(edit); setSavedDraftRoute(null); setRouteStartIntent(null); setRouteTaskError(null)
  }, [routeDraftLocked])

  const saveRouteRequest = useCallback(async (requestPayload: InspectionRouteRequest) => {
    const saved = await api.saveInspectionRoute(requestPayload)
    const savedDraft = routeDraftFromSaved(saved.route)
    const signature = routeDraftSignature(savedDraft, goal.goalAcceptanceRadius, normalizedRouteName)
    setRouteDraft(savedDraft)
    setSavedDraftRoute({ signature, id: saved.route.id, revision: saved.route.revision ?? 1 })
    setRouteStartIntent(current => current?.signature === currentRouteSignature ? { ...current, signature } : current)
    onRouteSaved?.(saved.route)
    return saved
  }, [goal.goalAcceptanceRadius, normalizedRouteName, currentRouteSignature, onRouteSaved])

  const saveRouteDraft = useCallback(async () => {
    if (routeDraftLocked || routeDraftSaved || !routeDraft.identity || routeDraft.points.length < 2) return
    const intent = ensureRouteStartIntent(routeStartIntent, currentRouteSignature,
      () => api.makeRequestId('inspection_start'), () => `scene-${Date.now().toString(36)}`)
    setRouteStartIntent(intent); setRouteActionPending('save'); setRouteTaskError(null)
    try {
      await saveRouteRequest(buildInspectionRouteRequest(routeDraft, {
        id: intent.routeId, name: normalizedRouteName, tolerance: goal.goalAcceptanceRadius,
      }))
      showToast('路线已保存', 'success')
    } catch (error: unknown) { setRouteTaskError(api.formatCommandError(error, '保存路线失败')) }
    finally { setRouteActionPending(null) }
  }, [routeDraftLocked, routeDraftSaved, routeDraft, routeStartIntent, currentRouteSignature, saveRouteRequest, normalizedRouteName, goal.goalAcceptanceRadius, showToast])

  const startRouteDraft = useCallback(async () => {
    if (routeActionPending || routeTaskOpen) return
    if (!routeDraft.identity || routeDraft.points.length < 2) { setRouteTaskError('至少需要两个点位'); return }
    if (!routeDraftIdentity || !sameRouteDraftIdentity(routeDraft.identity, routeDraftIdentity)) { setRouteTaskError('地图已变化，请重选'); return }
    const intent = ensureRouteStartIntent(routeStartIntent, currentRouteSignature,
      () => api.makeRequestId('inspection_start'), () => `scene-${Date.now().toString(36)}`)
    setRouteStartIntent(intent); setRouteActionPending('start'); setRouteTaskError(null)
    try {
      const saved = savedDraftRoute
      const receipt = !saved || saved.signature !== currentRouteSignature
        ? await saveAndStartRouteDraft(
          buildInspectionRouteRequest(routeDraft, { id: intent.routeId, name: normalizedRouteName, tolerance: goal.goalAcceptanceRadius }),
          intent.requestId, { save: saveRouteRequest, start: api.startInspectionTask },
        )
        : await api.startInspectionTask(saved.id, { map_id: routeDraft.identity.mapId, revision: saved.revision, request_id: intent.requestId })
      if (!receipt.accepted || !receipt.task_id) throw new Error('任务未被接受')
      setRouteStartIntent(null); setRouteTaskId(receipt.task_id); setRouteTaskStatus(null)
      showToast('路线任务已提交', 'success')
    } catch (error: unknown) { setRouteTaskError(api.formatCommandError(error, '开始路线失败')) }
    finally { setRouteActionPending(null) }
  }, [goal.goalAcceptanceRadius, routeActionPending, routeDraft, routeDraftIdentity, routeStartIntent, routeTaskOpen, savedDraftRoute, currentRouteSignature, normalizedRouteName, saveRouteRequest, showToast])

  const runRouteTaskAction = useCallback(async (action: 'pause' | 'resume' | 'cancel') => {
    if (!routeTaskId || routeActionPending || !sseState.connected) return
    setRouteActionPending(action); setRouteTaskError(null)
    try {
      const receipt = action === 'pause' ? await api.pauseInspectionTask(routeTaskId)
        : action === 'resume' ? await api.resumeInspectionTask(routeTaskId) : await api.cancelInspectionTask(routeTaskId)
      if (!receipt.accepted) throw new Error('操作未被接受')
      setRouteTaskStatus(await api.fetchInspectionTask(routeTaskId))
      showToast('路线命令已提交', 'success')
    } catch (error: unknown) { setRouteTaskError(api.formatCommandError(error, '路线操作失败')) }
    finally { setRouteActionPending(null) }
  }, [routeActionPending, routeTaskId, showToast, sseState.connected])

  const handleResumeControl = useCallback(async () => {
    setResumePending(true); setResumeError(null)
    try {
      const response = await api.resumeNavigation()
      if (!response.ok) throw new Error(response.status || '恢复被拒绝')
      showToast('解除控制暂停已受理', 'info')
    } catch (error: unknown) {
      setResumeError(api.formatCommandError(error, '解除暂停失败'))
      setResumePending(false)
    }
  }, [showToast])

  const handleSceneRelocalize = useCallback(async (x: number, y: number) => {
    if (!savedMapRelocalizeSupported) { showToast(relocalizeUnavailableMessage, 'error'); return }
    const mapName = activeMapRelocalizationTarget(session)
    if (!mapName) { showToast('请先加载地图', 'error'); return }
    const seed = sceneRelocalizationSeed(x, y, mapOdom)
    if (!seed) { showToast('无有效地图定位', 'error'); return }
    showToast(`重定位中… (${x.toFixed(2)}, ${y.toFixed(2)})`, 'info')
    try {
      await api.relocalize(mapName, seed.x, seed.y, seed.yaw, seed.z)
      showToast('重定位成功', 'success')
    } catch (e: unknown) { showToast(`重定位: ${e instanceof Error ? e.message : String(e)}`, 'error') }
  }, [savedMapRelocalizeSupported, relocalizeUnavailableMessage, session, mapOdom, showToast])

  const handleClearTrail = useCallback(() => {
    setTrailState({ key: trailKey, points: [] })
    try { if (trailKey) sessionStorage.removeItem(trailKey) } catch { /* ignore */ }
  }, [trailKey])

  const handleClearCloud = useCallback(async () => {
    try { await api.resetMapCloud(); showToast('已清除点云缓存', 'success') }
    catch (e) { showToast(`清除失败: ${e instanceof Error ? e.message : String(e)}`, 'error') }
  }, [showToast])

  const confirmSaveMap = async (name: string, existing?: api.SaveMapResult & { operation_id: string }) => {
    const initiatingSession = savePreviewSession.current
    setSaveModalOpen(false)
    if (!existing && saveBlockedReason) { showToast(saveBlockedReason, 'error'); return }
    openWorkspaceTool('maps')
    if (!existing) saveStartedAt.current = Date.now()
    const updateProgress = (result?: api.SaveMapResult) => {
      const now = Date.now()
      setSaveTiming({ elapsedMs: mapSaveElapsedMs(result, now - saveStartedAt.current), observedAt: now })
      setSaveClock(now); setSaveProgress(mapSaveProgressValue(result))
    }
    updateProgress(existing)
    setSaveStatus({ name, state: 'saving', detail: existing ? formatMapSaveProgress(existing) : '提交保存…' })
    try {
      const admission = existing ?? await api.saveMap(name, autoProcess)
      const outcome = await api.waitForMapSaveOperation(admission, {
        until: 'source',
        onProgress: progress => { updateProgress(progress); setSaveStatus({ name, state: 'saving', detail: formatMapSaveProgress(progress) }) },
      })
      if (outcome.state === 'pending') { setSaveStatus(pendingMapSaveStatus(outcome.result, outcome.reason)); return }
      if (outcome.state === 'source_saved') {
        updateProgress(outcome.result); setSaveStatus(archivedMapStatus(outcome.result))
        showToast(`PCD 已保存 ${outcome.result.name}`, 'success'); return
      }
      updateProgress(outcome.result); setSaveStatus(savedMapStatus(outcome.result))
      showToast(`已保存: ${outcome.result.name}`, 'success')
      if (outcome.result.warnings?.length) showToast(outcome.result.warnings.join('；'), 'info')
      if (initiatingSession !== null && savePreviewSession.current === initiatingSession) void loadMaps()
    } catch (e: unknown) {
      updateProgress(); setSaveStatus(failedMapSaveStatus(name, e))
      showToast(`保存失败：${e instanceof Error ? e.message : String(e)}`, 'error')
    }
  }

  const mapSaves = useMapSaves({
    refreshKey: `${session?.product_session_id ?? ''}:${saveStatus?.state ?? ''}`,
    currentOperationId: saveStatus && 'operation' in saveStatus ? saveStatus.operation?.operation_id : undefined,
    onContinue: result => void confirmSaveMap(result.name, result),
    onComplete: result => void confirmSaveMap(result.name, result),
  })

  const handleDeleteMap = async () => {
    if (!deleteTarget) return
    const name = deleteTarget; setDeleteTarget(null)
    try {
      await api.deleteMap(name); showToast(`已删除: ${name}`, 'success'); void loadMaps()
      if (savedMapFlat !== undefined) setSavedMapCloud(undefined)
    } catch (e: unknown) { showToast(`删除失败: ${e instanceof Error ? e.message : String(e)}`, 'error') }
  }

  const confirmRenameMap = async (newName: string) => {
    if (!renameTarget) return
    const oldName = renameTarget; setRenameTarget(null)
    try { await api.renameMap(oldName, newName); showToast(`已重命名: ${oldName} → ${newName}`, 'success'); void loadMaps() }
    catch (e: unknown) { showToast(`重命名失败: ${e instanceof Error ? e.message : String(e)}`, 'error') }
  }

  const handleDeleteLocation = async () => {
    if (!locationDeleteTarget) return
    const loc = locationDeleteTarget; setLocationDeleteTarget(null)
    try {
      const res = await api.deleteLocation(loc.name)
      if (!res.ok) throw new Error(res.message || res.error || res.status)
      setLocationsOverride(res.locations.locations); showToast(`已删除 ${loc.name}`, 'success')
    } catch (e: unknown) { showToast(`删除失败: ${e instanceof Error ? e.message : String(e)}`, 'error') }
  }

  const toggleLayer = useCallback((key: keyof SceneLayers) => {
    setLayers(prev => {
      const enabled = !prev[key]
      if (key === 'elevation') onElevationSubscriptionChange?.(enabled)
      return { ...prev, [key]: enabled }
    })
  }, [onElevationSubscriptionChange])

  // Stable layers object so React.memo(Scene3D) skips redundant reconciliations.
  const scene3DLayers = useMemo<Scene3DLayers>(() => ({
    ...layers,
    ...(mapEditing ? { trail: false, path: false, goal: false, robot: false, elevation: false, nativeTraversability: false, localPlanner: false } : {}),
    cloud: layers.cloud && !savedMapForScene && !showMappingObservation,
  }), [layers, mapEditing, savedMapForScene, showMappingObservation])

  const handleMapEditBounds = useCallback((bounds: import('../types/stairs').Bounds) => {
    mapEditorRef.current?.setBounds(bounds)
  }, [])
  const handleStairBounds = useCallback((bounds: import('../types/stairs').Bounds) => {
    stairEditorRef.current?.setBounds(bounds)
  }, [])
  const handleStairPoint = useCallback((point: import('../types/stairs').XYZ) => {
    stairEditorRef.current?.setPoint(point)
  }, [])
  const handleGoalHeadingComplete = useCallback(() => goal.setGoalHeadingEditing(false), [goal.setGoalHeadingEditing])
  const handleFocusPendingGoal = useCallback(() => {
    if (!goal.pendingGoal) return
    setFollowRobot(false)
    scene3DRef.current?.focusPoint(goal.pendingGoal.x, goal.pendingGoal.y, goal.pendingGoal.z ?? 0)
  }, [goal.pendingGoal])
  const handleToggleTeleop = useCallback(() => { setDrawerOpen(false); setTeleopMode(v => !v) }, [])
  const handleToggleCamera = useCallback(() => { setCameraExpanded(false); setCameraPreference(v => !v) }, [])
  const handleToggleLayers = useCallback(() => {
    if (inspectorOpen && !drawerOpen) setInspectorOpen(false)
    else { setInspectorTab('layers'); setInspectorOpen(true); setDrawerOpen(false) }
  }, [drawerOpen, inspectorOpen])
  const handleToggleCameraExpand = useCallback(() => {
    setCameraExpanded(prev => { if (!prev) setInspectorOpen(false); return !prev })
  }, [])
  const handleCollapseCameraExpand = useCallback(() => setCameraExpanded(false), [])
  const handleSafetyViewChange = useCallback((view: 'slice' | 'volume') => {
    setSafetyView(view)
    if (view === 'slice') scene3DRef.current?.topView()
  }, [])

  const sceneDockControls = (
    <>
      {!isMappingWorkspace && (
        <>
          <button className={styles.toolbarBtnPrimary} onClick={() => onOpenSavedMap(null)} title="选择地图">
            <MapPinned size={15} /><span>选地图</span>
          </button>
          {!observe && (
            <button className={styles.toolbarBtn} disabled={isMappingSession} onClick={() => openWorkspaceTool('localization')}>
              <LocateFixed size={15} /><span>定位</span>
            </button>
          )}
        </>
      )}
      {!isMappingWorkspace && !observe && !isMappingSession && (
        <details className={styles.mappingDisplayMenu} name="lingtu-menu" data-hover-menu>
          <summary aria-label="目标选择"><Target size={15} /><span>目标</span></summary>
          <div className={styles.mappingDisplayOptions} onClick={event => {
            if ((event.target as HTMLElement).closest('button')) event.currentTarget.parentElement?.removeAttribute('open')
          }}>
            {!stairEditing && !mapEditing && !(workspaceTool === 'localization' && drawerOpen) && (
              <div className={styles.navigationModeSwitch} role="tablist" aria-label="目标选择模式" onPointerDown={e => e.stopPropagation()}>
                <button type="button" role="tab" aria-selected={navigationSelectionMode === 'browse'}
                  className={navigationSelectionMode === 'browse' ? styles.navigationModeActive : ''}
                  disabled={routeDraftLocked} onClick={() => selectNavigationMode('browse')}>
                  <Maximize2 size={14} />浏览
                </button>
                <button type="button" role="tab" aria-selected={navigationSelectionMode === 'single'}
                  className={navigationSelectionMode === 'single' ? styles.navigationModeActive : ''}
                  disabled={routeDraftLocked} onClick={() => selectNavigationMode('single')}>
                  <Target size={14} />选目标
                </button>
                <button type="button" role="tab" aria-selected={navigationSelectionMode === 'route'}
                  className={navigationSelectionMode === 'route' ? styles.navigationModeActive : ''}
                  disabled={routeDraftLocked && navigationSelectionMode !== 'route'} onClick={() => selectNavigationMode('route')}>
                  <Route size={14} />连续点{routeDraft.points.length > 0 ? ` ${routeDraft.points.length}` : ''}
                </button>
              </div>
            )}
            <button type="button" className={goalPickMode === 'plane' ? styles.toolbarBtnSelected : styles.toolbarBtn}
              aria-pressed={goalPickMode === 'plane'} onClick={() => setGoalPickMode('plane')}>同层</button>
            <button type="button" className={goalPickMode === 'surface' ? styles.toolbarBtnSelected : styles.toolbarBtn}
              aria-pressed={goalPickMode === 'surface'} onClick={() => setGoalPickMode('surface')}>三维表面</button>
          </div>
        </details>
      )}
      {isMappingWorkspace && !observe && !isMappingSession && (
        <button className={styles.toolbarBtnPrimary} disabled={!productSwitchAllowed} title={productSwitchReason || '开始建图'} onClick={onStartMapping}>
          <MapPinned size={15} /><span>开始建图</span>
        </button>
      )}
      {isMappingWorkspace && isMappingSession && !observe && (
        <button className={styles.toolbarBtnPrimary} onClick={() => { setAutoProcess(true); setTeleopMode(false); setSaveModalOpen(true) }}
          disabled={Boolean(saveBlockedReason) || saveStatus?.state === 'saving' || saveStatus?.state === 'pending'}>
          <Save size={15} /><span>{saveStatus?.state === 'saving' ? '保存中…' : '保存地图'}</span>
        </button>
      )}
      {isMappingWorkspace && (
        <button className={styles.toolbarBtn} onClick={() => onOpenSavedMap(null)} aria-label="已存地图">
          <MapPinned size={15} /><span>已存地图</span>
        </button>
      )}
    </>
  )

  return (
    <div className={`${styles.sceneView} ${isMappingWorkspace ? styles.mappingScene : ''}`}>
      {sceneDockTarget ? createPortal(sceneDockControls, sceneDockTarget) : null}

      <div ref={workspaceRef} data-inspector-open={inspectorOpen} className={[
        styles.workspace,
        drawerOpen && !observe ? styles.toolsWorkspace : '',
        !inspectorOpen && !(drawerOpen && !observe) ? styles.inspectorCollapsed : '',
      ].filter(Boolean).join(' ')}>
        {!observe && drawerOpen && (
          <Suspense fallback={<div className={styles.drawer}><p className={styles.statusLine}>加载工具…</p></div>}>
            <SceneToolsDrawer
              observe={observe}
              isMappingWorkspace={isMappingWorkspace}
              isMappingSession={isMappingSession}
              inspectorOpen={inspectorOpen}
              sceneDebugTools={sceneDebugTools}
              workspaceTool={workspaceTool}
              maps={maps}
              mapListStatus={mapListStatus}
              mapSaves={mapSaves}
              showSavedMapInScene={showSavedMapInScene}
              activeMapName={activeMapName}
              savedMapLoaded={savedMapFlat !== undefined}
              saveBlockedReason={saveBlockedReason}
              saveStatus={saveStatus}
              saveActive={saveActive}
              saveTiming={saveTiming}
              saveClock={saveClock}
              saveProgress={saveProgress}
              savedLocations={savedLocations}
              pendingGoal={goal.pendingGoal}
              poseAvailable={poseAvailable}
              odom={odom}
              robotX={robotX}
              robotY={robotY}
              robotZ={robotZ}
              yaw={yaw}
              poseLabel={poseLabel}
              canSendGoal={canSendGoal}
              goalDisabledReason={goalDisabledReason}
              goalAcceptanceRadius={goal.goalAcceptanceRadius}
              goalMaxSpeed={goal.goalMaxSpeed}
              savedMapRelocalizeSupported={savedMapRelocalizeSupported}
              relocalizeUnavailableMessage={relocalizeUnavailableMessage}
              requiredSavedMapLod={requiredSavedMapLod}
              savedMapChunkFocus={savedMapChunkFocus}
              locale={locale}
              showToast={showToast}
              onClose={() => setDrawerOpen(false)}
              onClearSavedMap={() => setSavedMapCloud(undefined)}
              onSelectTool={tool => setWorkspaceTool(tool)}
              onLoadMaps={loadMaps}
              onContinueSave={(name, existing) => void confirmSaveMap(name, existing)}
              onOpenSavedMap={onOpenSavedMap}
              onRenameMap={setRenameTarget}
              onDeleteMap={setDeleteTarget}
              onLocationsOverride={setLocationsOverride}
              onRequestDeleteLocation={setLocationDeleteTarget}
              onSavedMapLoaded={savedMap => { setSavedMapCloud(savedMap); setSavedMapChunkFocus(savedMap.chunkCenter ?? null) }}
            />
          </Suspense>
        )}

        <div className={`${styles.canvasArea} ${isMappingWorkspace ? styles.mappingCanvasArea : ''}`}>
          <div className={styles.canvasWrap}
            onPointerDownCapture={event => {
              const openMenus = [...document.querySelectorAll<HTMLDetailsElement>('details[name="lingtu-menu"][open]')]
                .filter(menu => !menu.contains(event.target as Node))
              dismissOnlyCanvasClick.current = openMenus.length > 0
              openMenus.forEach(menu => { menu.open = false })
              if (openMenus.length > 0) { event.preventDefault(); event.stopPropagation() }
            }}
            onMouseUpCapture={event => {
              if (!dismissOnlyCanvasClick.current) return
              dismissOnlyCanvasClick.current = false
              event.preventDefault(); event.stopPropagation()
            }}>

            {!observe && supportsWebTeleop(currentProduct) && teleopMode && !drawerOpen && (
              <div className={styles.canvasTeleopDock}>
                <Suspense fallback={null}>
                  <TeleopPanel key={currentProduct} sseState={sseState} showToast={showToast} onExit={() => setTeleopMode(false)} />
                </Suspense>
              </div>
            )}

            <SceneHud
              observe={observe}
              isMappingWorkspace={isMappingWorkspace}
              isMappingSession={isMappingSession}
              mapEditing={mapEditing}
              stairEditing={stairEditing}
              drawerOpen={drawerOpen}
              inspectorOpen={inspectorOpen}
              teleopMode={teleopMode}
              currentProduct={currentProduct}
              productSwitchAllowed={productSwitchAllowed}
              productSwitchReason={productSwitchReason}
              mappingNotice={mappingNotice}
              layers={layers}
              elevationState={elevationState}
              nativeTraversabilityState={nativeTraversabilityState}
              safetyView={safetyView}
              safetyEnvelope={safetyEnvelope}
              localPlannerSampleWarningText={localPlannerSampleWarningText}
              cameraVisible={cameraVisible}
              cameraAvailable={cameraAvailable}
              cameraHasFrame={cameraPipState.hasFrame}
              cameraLastFrameAt={cameraPipState.lastFrameAt}
              cameraStatus={cameraStatus}
              cameraPipLabel={cameraPipLabel}
              cameraToggleRef={cameraToggleRef}
              layerTriggerRef={layerTriggerRef}
              hoverCoordsRef={hoverCoordsRef}
              connected={sseState.connected}
              env={sseState.session?.env}
              localization={localization}
              rasterNowS={rasterNowS}
              fallbackOdom={odom}
              motionTelemetry={sseState.motionTelemetry}
              onStartMapping={onStartMapping}
              onToggleTeleop={handleToggleTeleop}
              onToggleCamera={handleToggleCamera}
              onToggleLayers={handleToggleLayers}
              onCancelLayerDismiss={cancelLayerDismiss}
              onLeaveLayers={leaveLayers}
            />

            {cameraVisible && (
              <Suspense fallback={null}>
                <CameraPip
                  visible={cameraVisible}
                  connected={sseState.connected}
                  expanded={cameraExpanded}
                  hasPendingGoal={Boolean(goal.pendingGoal)}
                  instructionStatus={instructionStatus}
                  sseState={sseState}
                  localNowS={localNowS}
                  toggleRef={cameraToggleRef}
                  onToggleExpand={handleToggleCameraExpand}
                  onCollapseExpand={handleCollapseCameraExpand}
                  onStateChange={setCameraPipState}
                />
              </Suspense>
            )}

            <Scene3D
              ref={scene3DRef}
              cloud={cloud}
              scanCloud={alignedScanCloud}
              scanVisible={liveScanVisible && !mapEditing}
              savedMapFlat={savedMapForScene?.points}
              savedMapFrameId={savedMapForScene?.frameId}
              savedMapEpoch={savedMapForScene?.epoch ?? (
                savedMapForScene && cloud.frameId != null
                  && cloud.frameId.replace(/^\/+/, '') === savedMapForScene.frameId.replace(/^\/+/, '')
                  ? cloud.epoch : null
              )}
              savedMapVisible={layers.cloud}
              cloudColorRange={colorHeightRange}
              mapEdit={mapEditing ? shownMapEdit ?? { selecting: false, selection: null, view: 'draft', operations: [], showDeleted: false } : null}
              onMapEditBounds={handleMapEditBounds}
              onMapEditAnchor={setMapEditAnchor}
              stairAnnotations={shownStairs?.annotations}
              stairDraft={shownStairs?.draft}
              stairTool={inspectorTab === 'tools' ? shownStairs?.tool : null}
              onStairBounds={handleStairBounds}
              onStairPoint={handleStairPoint}
              cloudMaxZ={cloudMaxZ}
              cloudMinZ={cloudMinZ}
              cloudHeightStyle={cloudHeightMode === 'follow' ? 'fade' : 'clip'}
              mappingObservation={mappingObservation}
              mappingObservationVisible={showMappingObservation}
              elevationState={elevationState}
              nativeTraversabilityState={nativeTraversabilityState}
              sceneGraph={mapEditing ? null : mapSceneGraph}
              robotX={robotX}
              robotY={robotY}
              robotZ={robotZ}
              orientation={mapOdom?.orientation}
              robotModel={robotModel}
              jointTelemetry={sseState.jointTelemetry}
              motionTelemetry={sseState.motionTelemetry}
              nativeLocalPathActive={nativeLocalPathActive}
              showLocalPath={hasGoal || requestedMotion}
              poseStampS={odom?.ts ?? null}
              poseEpoch={poseEpoch}
              followRobot={followRobot && !stairEditing && !mapEditing}
              robotValid={poseAvailable}
              yaw={yaw}
              trail={trail}
              path={hasGoal ? path : []}
              localPath={hasGoal || requestedMotion ? localPathPts : []}
              localPlannerSnapshot={nativeFresh ? localPlannerSnapshot : null}
              safetyEnvelope={safetyEnvelope}
              safetyView={safetyView}
              layers={scene3DLayers}
              pointSize={pointSize}
              cloudColorMode={cloudColorMode}
              onPendingGoal={isMappingWorkspace
                ? canProbeMapping ? (x, y) => setMappingProbe({ x, y, epoch: poseEpoch }) : undefined
                : isMappingSession || observe || stairEditing || mapEditing || goal.goalSendPending || routeDraftLocked || navigationSelectionMode === 'browse' ? undefined
                  : navigationSelectionMode === 'route' ? handleRouteDraftPoint : goal.selectPendingGoal}
              goalPickMode={goalPickMode}
              onRelocalize={!isMappingWorkspace && !isMappingSession && !observe && !stairEditing && !mapEditing && workspaceTool === 'localization' && drawerOpen ? handleSceneRelocalize : undefined}
              pendingGoal={stairEditing || mapEditing || (!isMappingWorkspace && isMappingSession) ? null
                : isMappingSession ? currentMappingProbe && { ...currentMappingProbe, z: mappingObservation.status === 'ready' ? mappingObservation.layer.origin[2] : 0 }
                  : !isMappingWorkspace && navigationSelectionMode === 'single' ? goal.pendingGoal : null}
              pendingGoalYaw={isMappingSession ? undefined : goal.goalYaw}
              pendingGoalStatus={isMappingSession ? 'pending' : goal.pendingGoalStatus}
              pendingGoalRadius={goal.goalAcceptanceRadius}
              hoverCoordsRef={hoverCoordsRef}
              pendingGoalLabel={isMappingSession ? '观测检查' : '点击目标'}
              plannedGoal={!isMappingWorkspace && !isMappingSession && !mapEditing && !stairEditing && !goal.goalHeadingEditing && navigationSelectionMode === 'single' ? goal.plannedGoal : null}
              goalHeadingEditing={!observe && !isMappingWorkspace && !isMappingSession && !mapEditing && !stairEditing && navigationSelectionMode === 'single' && goal.goalHeadingEditing}
              onGoalHeadingChange={goal.goalHeadingEditing && !observe && !isMappingWorkspace && !isMappingSession && !mapEditing && !stairEditing && !goal.goalSendPending && !routeDraftLocked && navigationSelectionMode === 'single' ? goal.handleGoalHeadingChange : undefined}
              onGoalHeadingComplete={handleGoalHeadingComplete}
              previewPath={!stairEditing && !mapEditing && !isMappingWorkspace && !isMappingSession && goal.previewCurrent ? goal.pendingGoalPreview?.path : undefined}
              routeDraftPoints={!stairEditing && !mapEditing && !isMappingWorkspace && !isMappingSession && navigationSelectionMode === 'route' && showRouteDraft ? routeDraft.points : undefined}
            />

            {mapEditing && savedMapForScene && savedMapForScene.contentEpoch != null && savedMapForScene.lod === 'full' && (
              <Suspense fallback={null}>
                <MapEditor
                  key={mapSourceKey} ref={mapEditorRef}
                  source={{ name: savedMapForScene.mapName, contentEpoch: savedMapForScene.contentEpoch, frameId: savedMapForScene.frameId || 'map' }}
                  points={savedMapForScene.points} anchor={mapEditAnchor} footerTarget={mapEditFooter}
                  cameraExpanded={cameraExpanded} onExitGuardChange={onMapEditorExitGuardChange}
                  onSceneChange={onMapEditSceneChange} onView={onMapEditView} onClose={closeMapEditor}
                  onOpenMap={onOpenSavedMap} onMapsChanged={() => void loadMaps()}
                />
              </Suspense>
            )}

            {!isMappingWorkspace && !isMappingSession && !observe && workspaceTool === 'localization' && drawerOpen && (
              <div className={styles.canvasOverlayTop}>
                <span className={styles.scaleLabel}>Shift + 点击设置初始位置</span>
              </div>
            )}

            {currentMappingProbe && (
              <div className={`${styles.goalConfirmPanel} ${styles.mappingProbe}`} aria-label="观测位置检查" onPointerDown={e => e.stopPropagation()}>
                <div className={styles.goalConfirmHeader}>
                  <strong>{mappingObservation.status !== 'ready' ? '观测未就绪' : mappingProbeLabel}</strong>
                  <span className={styles.goalConfirmCoords}>({currentMappingProbe.x.toFixed(2)}, {currentMappingProbe.y.toFixed(2)})</span>
                  <button className={styles.goalCancelBtn} onClick={() => setMappingProbe(null)} aria-label="关闭"><X size={16} /></button>
                </div>
              </div>
            )}

            {!isMappingWorkspace && !isMappingSession && !observe && !stairEditing && !mapEditing && navigationSelectionMode === 'single' && goal.pendingGoal && (
              <GoalConfirmCard
                pendingGoal={goal.pendingGoal}
                plannedGoal={goal.plannedGoal}
                pendingGoalPreview={goal.pendingGoalPreview}
                pendingGoalStatus={goal.pendingGoalStatus}
                robotZ={robotZ}
                selectedGoalDistance={goal.selectedGoalDistance}
                previewDistance={goal.previewDistance}
                previewCurrent={goal.previewCurrent}
                previewDisabledReason={previewDisabledReason}
                goalPreviewPending={goal.goalPreviewPending}
                goalPreviewError={goal.goalPreviewError}
                goalPreviewMessage={goal.goalPreviewMessage}
                goalSendPending={goal.goalSendPending}
                goalHeadingEditing={goal.goalHeadingEditing}
                goalYaw={goal.goalYaw}
                goalMaxSpeed={goal.goalMaxSpeed}
                goalAcceptanceRadius={goal.goalAcceptanceRadius}
                canSendGoal={canSendGoal}
                goalDisabledReason={goalDisabledReason}
                hasGoal={hasGoal}
                isExplorationSession={isExplorationSession}
                directedExplorationBusy={goal.directedExplorationBusy}
                explorationStatusLoading={goal.explorationStatusLoading}
                explorationStatus={goal.explorationStatus}
                motionStartAllowed={motionStartAllowed}
                motionStartBlockedReason={motionStartBlockedReason}
                onFocusGoal={handleFocusPendingGoal}
                onDismiss={goal.clearPendingGoal}
                onConfirm={() => void goal.handleConfirmGoal()}
                onRetry={() => { if (goal.pendingGoal) void goal.handlePendingGoal(goal.pendingGoal.x, goal.pendingGoal.y, goal.pendingGoal.z) }}
                onGoalChange={goal.setPendingGoal}
                onGoalHeightError={goal.setGoalPreviewError}
                onInvalidatePreview={goal.invalidatePendingGoalPreview}
                onHeadingChange={goal.handleGoalHeadingChange}
                onHeadingEditingChange={goal.setGoalHeadingEditing}
                onMaxSpeedChange={goal.setGoalMaxSpeed}
                onAcceptanceRadiusChange={goal.setGoalAcceptanceRadius}
                onResetDefaults={() => {
                  goal.invalidatePendingGoalPreview(); goal.setGoalMaxSpeed(null)
                  goal.setGoalAcceptanceRadius(0.45); goal.setGoalYaw(undefined); goal.setGoalHeadingEditing(false)
                }}
                onDirectedExploration={() => void goal.handleDirectedExploration()}
              />
            )}

            <div ref={navigationPanelsRef} data-chat-container="scene" className={styles.navigationPanels}
              data-selection-mode={navigationSelectionMode} data-map-editing={mapEditing}>
              {mapEditing && <div ref={setMapEditFooter} />}
              {!isMappingWorkspace && !isMappingSession && !observe && !stairEditing && !mapEditing && navigationSelectionMode === 'route' && (
                <RouteDraftCard
                  locale={locale}
                  connected={sseState.connected}
                  routeDraft={routeDraft}
                  routeDraftIdentity={routeDraftIdentity}
                  routeDraftLocked={routeDraftLocked}
                  routeDraftSaved={routeDraftSaved}
                  routeName={routeName}
                  routePointCountLabel={routePointCountLabel}
                  showRouteDraft={showRouteDraft}
                  routeTaskOpen={routeTaskOpen}
                  routeTaskId={routeTaskId}
                  routeTaskStatus={routeTaskStatus}
                  routeTaskError={routeTaskError}
                  routeActionPending={routeActionPending}
                  canStartRoute={canStartRoute}
                  routeDisabledReason={routeDisabledReason}
                  routeStartHint={routeStartHint}
                  onRouteNameChange={name => { setRouteName(name); setRouteStartIntent(null) }}
                  onFocusPoint={(x, y, z) => { setFollowRobot(false); scene3DRef.current?.focusPoint(x, y, z) }}
                  onEditDraft={editRouteDraft}
                  onSaveDraft={() => void saveRouteDraft()}
                  onStartDraft={() => void startRouteDraft()}
                  onTaskAction={action => void runRouteTaskAction(action)}
                />
              )}
              <div ref={onTaskPanelMount} data-chat-slot="scene" className={styles.taskPanelSlot} onPointerDown={e => e.stopPropagation()} />
            </div>
          </div>
        </div>

        <SceneInspector
          inspectorPanelRef={inspectorPanelRef}
          layerTriggerRef={layerTriggerRef}
          stairEditorRef={stairEditorRef}
          observe={observe}
          drawerOpen={drawerOpen}
          inspectorOpen={inspectorOpen}
          inspectorTab={inspectorTab}
          isMappingWorkspace={isMappingWorkspace}
          isMappingSession={isMappingSession}
          showGlobalMapping={showGlobalMapping}
          showMappingObservation={showMappingObservation}
          mappingView={mappingView}
          mappingObservation={mappingObservation}
          sceneDebugTools={sceneDebugTools}
          navigationSelectionMode={navigationSelectionMode}
          sseState={sseState}
          locale={locale}
          robotModel={robotModel}
          robotStatusMessage={robotStatusMessage}
          navigationView={navigationView}
          resumePending={resumePending}
          resumeError={resumeError}
          resetEstopReason={resetEstopReason}
          displayRobotX={displayRobotX}
          displayRobotY={displayRobotY}
          displayRobotZ={displayRobotZ}
          displayYawDeg={displayYawDeg}
          missionStateLabel={missionStateLabel}
          plannerLabel={plannerLabel}
          canSendGoal={canSendGoal}
          goalDisabledReason={goalDisabledReason}
          nativeFresh={nativeFresh}
          requestValues={commandValues(nativeFresh ? request : undefined)}
          finalCommandValues={commandValues(nativeFresh ? finalCommand : undefined)}
          lastLocalReason={typeof lastLocal?.reason === 'string' ? lastLocal.reason : undefined}
          sensorDiagnosticsVisible={sensorDiagnosticsVisible}
          alignedScanCloud={alignedScanCloud}
          scanCloud={scanCloud}
          cloud={cloud}
          telemetryFresh={telemetryFresh}
          processedScanHz={processedScanHz}
          lidarInputHz={lidarInputHz}
          slamDiag={slamDiag}
          displayedMapPoints={displayedMapPoints}
          savedMapForScene={savedMapForScene}
          savedMapLoadError={savedMapLoadError}
          layers={layers}
          liveScanVisible={liveScanVisible}
          cloudColorMode={cloudColorMode}
          colorHeightRange={colorHeightRange}
          mapColorHeightRange={mapColorHeightRange}
          pointSize={pointSize}
          cloudHeightMode={cloudHeightMode}
          cloudMinZ={cloudMinZ}
          cloudMaxZ={cloudMaxZ}
          cloudHeightDomain={cloudHeightDomain}
          cloudHeightAboveBase={cloudHeightAboveBase}
          cloudHeightBelowBase={cloudHeightBelowBase}
          poseAvailable={poseAvailable}
          robotZ={robotZ}
          pendingGoalZ={goal.pendingGoal?.z}
          safetyView={safetyView}
          stairEditing={stairEditing}
          stairMapKey={stairMapKey}
          recordingView={recordingView}
          recordingStatus={recordingStatus}
          recordingStatusError={recordingStatusError}
          recordingToolbarState={recordingToolbarState}
          recordingToolbarTitle={recordingToolbarTitle}
          onCancelLayerDismiss={cancelLayerDismiss}
          onLeaveLayers={leaveLayers}
          onClose={() => setInspectorOpen(false)}
          onSelectTab={setInspectorTab}
          onResumeControl={() => void handleResumeControl()}
          onResetEstop={onResetEstop}
          onToggleLayer={toggleLayer}
          onToggleMappingView={() => { setMappingView(v => v === 'points' ? 'coverage' : 'points'); setLayers(v => ({ ...v, cloud: true })) }}
          onToggleLiveScan={() => setLiveScanPreference(!liveScanVisible)}
          onCloudColorModeChange={setCloudColorMode}
          onPointSizeChange={setPointSize}
          onCloudHeightModeChange={setCloudHeightModePreference}
          onFixedCloudHeightChange={(min, max) => {
            const z = (min + max) / 2
            setFixedCloudHeight({ epoch: cloudHeightKey, z, input: z.toFixed(2), below: z - min, above: max - z })
          }}
          onCloudHeightAboveChange={setCloudHeightAboveBase}
          onCloudHeightBelowChange={setCloudHeightBelowBase}
          onToggleSensorDiagnostics={() => setSensorDiagnosticsVisible(v => !v)}
          onSafetyViewChange={handleSafetyViewChange}
          onClearTrail={handleClearTrail}
          onClearCloud={() => void handleClearCloud()}
          onStairSceneChange={onStairSceneChange}
          onCloseStairEditor={() => setStairEditorOpen(false)}
          onOpenStairEditor={() => { setStairEditorOpen(true); setTeleopMode(false); setFollowRobot(false); setLayers(v => ({ ...v, cloud: true })) }}
          onOpenMapEditor={openMapEditor}
          onOpenWorkspaceTool={openWorkspaceTool}
          onRecordingViewChange={setRecordingView}
          onRefreshRecordingStatus={refreshRecordingStatus}
          showToast={showToast}
        />
      </div>

      <ConfirmModal
        open={deleteTarget !== null}
        title="删除地图"
        message={`确认删除「${deleteTarget ?? ''}」？此操作不可恢复。`}
        confirmLabel="删除"
        danger
        onConfirm={() => void handleDeleteMap()}
        onCancel={() => setDeleteTarget(null)}
      />

      <ConfirmModal
        open={locationDeleteTarget !== null}
        title="删除位置"
        message={`确认删除位置「${locationDeleteTarget?.name ?? ''}」？`}
        confirmLabel="删除"
        danger
        onConfirm={() => void handleDeleteLocation()}
        onCancel={() => setLocationDeleteTarget(null)}
      />

      <PromptModal
        open={renameTarget !== null}
        title="重命名地图"
        message={`当前名称: ${renameTarget ?? ''}`}
        placeholder="新名称"
        initialValue={renameTarget ?? ''}
        confirmLabel="重命名"
        icon={<Pencil size={18} />}
        validate={v => {
          if (!/^[a-zA-Z0-9_-]+$/.test(v)) return '仅支持字母、数字、下划线和横线'
          if (v === renameTarget) return '名称未变'
          return null
        }}
        onConfirm={name => void confirmRenameMap(name)}
        onCancel={() => setRenameTarget(null)}
      />

      <PromptModal
        open={saveModalOpen}
        title="保存地图"
        message={`${capacityNotice ? `${capacityNotice} ` : ''}保存当前建图点云存档。同名会覆盖原地图。`}
        placeholder="例如 building_2f"
        confirmLabel="保存"
        icon={<Save size={18} />}
        validate={v => {
          if (!/^[a-zA-Z0-9_-]+$/.test(v)) return '仅支持字母、数字、下划线和横线'
          if (v.length > 32) return '名称过长 (最多 32 字符)'
          return null
        }}
        onConfirm={name => void confirmSaveMap(name)}
        onCancel={() => setSaveModalOpen(false)}
      >
        <label style={{ display: 'flex', gap: 8, marginTop: 14, alignItems: 'flex-start' }}>
          <input type="checkbox" checked={autoProcess} onChange={event => setAutoProcess(event.target.checked)} />
          <span>保存后自动处理地图</span>
        </label>
      </PromptModal>
    </div>
  )
}

export const SceneView = memo(SceneViewComponent)
