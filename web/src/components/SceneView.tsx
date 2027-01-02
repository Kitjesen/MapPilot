import { lazy, memo, Suspense, useCallback, useEffect, useMemo, useRef, useState, type PointerEvent as ReactPointerEvent, type ReactNode } from 'react'
import { createPortal } from 'react-dom'
import { Crosshair, Layers, LocateFixed, MapPinned, Navigation, Pencil, Route, Ruler, Save, Video, X } from 'lucide-react'
import type { Locale } from '../i18n'
import type {
  AgentTaskStatusResponse,
  CameraMediaStatus,
  InspectionRoute,
  InspectionRouteRequest,
  InspectionTaskStatusResponse,
  LocationEntry,
  MapInfo,
  MultiPlanPreviewResponse,
  NavigationDdsSnapshotResponse,
  PathPoint,
  SSEState,
  ToastKind,
  WaypointFailurePolicy,
  WaypointLoopMode,
  WaypointMissionStatus,
} from '../types'
import * as api from '../services/api'
import { isObservationMode } from '../services/observationMode.ts'
import { navigationSupportHeightFromRunPlan, resolveSupportHeightM, sceneGoalHeight } from '../services/navigationPreview.ts'
import { mappingObservationPointAt, resolveMappingObservation } from '../services/mappingObservation.ts'
import {
  activeMapRelocalizationTarget,
  currentNativeLocalPath,
  estimateSceneTime,
  freshScenePose,
  freshSource,
  hasRequestedTeleopMotion,
  projectScenePath,
  projectScenePose,
  scanCanStandAlone,
  scenePoseEpoch,
  sceneRelocalizationSeed,
  sceneTrailStorageKey,
} from '../services/sceneTelemetry.ts'
import { MapPreviewError, shouldRefreshMapChunks, type MapChunkFocus } from '../services/mapPreview.ts'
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
import { liveNavigationStatus, presentNavigationStatus } from '../services/navigationStatus'
import { useBinaryCloud, type BinaryCloud } from '../hooks/useBinaryCloud'
import { useKeyframeMap } from '../hooks/useKeyframeMap.ts'
import { cloudColorRange } from '../services/cloudHeightColor.ts'
import { fetchMapSceneAssets, type MapSceneAssets } from '../services/sceneAssets.ts'
import { cloudFramesShareCoordinateEpoch, savedMapNeedsSceneRebind } from '../workers/cloudDecoderCore.ts'
import { useMapSaves } from '../hooks/useMapSaves.ts'
import { useNoGo } from '../hooks/useNoGo.ts'
import { useGlassBarriers } from '../hooks/useGlassBarriers.ts'
import { useGoalPreview } from '../hooks/useGoalPreview.ts'
import { supportsWebTeleop } from '../services/teleopControl.ts'
import type { ModeSnapshot } from '../services/modeControl.ts'
import { deriveModeCapabilities } from '../services/modeCapabilities.ts'
import { formatRelocalizationShortLabel, mapLocalizationLabel, mapLocalizationState, readRelocalizationProgress } from '../services/mapLabel.ts'
import { LOCAL_PLANNER_DIAGNOSTICS_POLL_MS, localPlannerSampleWarning } from '../services/localPlannerDiagnostics'
import { resolveElevationLayer, type ElevationLayerState } from './scene3d/layers/elevationLayer.ts'
import { resolveNativeTraversabilityLayer, type NativeTraversabilityLayerState } from './scene3d/layers/traversabilityLayer.ts'
import { safetyEnvelopeFromRunPlan, type SafetyEnvelope } from './scene3d/layers/safetyEnvelope.ts'
import {
  appendAdhocRouteDraftPoint,
  buildInspectionRouteRequest,
  buildWaypointMissionItems,
  EMPTY_ROUTE_DRAFT,
  ensureRouteStartIntent,
  normalizeRouteLoopCount,
  normalizeRouteLoopMode,
  optimizeRouteDraftOrder,
  resolveRouteDraftIdentity,
  routeDraftFromSaved,
  routeDraftSignature,
  sameRouteDraftIdentity,
  selectUniqueOpenRouteTask,
  type RouteDraft,
  type RouteDraftIdentity,
  type RouteStartIntent,
} from '../services/routeDraft.ts'
import { detectMapFloors, matchFloorLabel, type GoalPickMode, type MapFloorLevel } from './scene3d/goalPicking.ts'
import { trajectoryZShift } from '../services/mapProjectionHeight.ts'
import type { AgentGoalPreview } from '../services/agentTargetPreview.ts'
import type { AgentRecipeSpatialMarker } from '../services/agentRecipe.ts'
import { ConfirmModal, PromptModal } from './Modal'
import { Scene3D, type BinaryCloudStream, type EgoCausalStatus, type Scene3DHandle, type Scene3DLayers } from './Scene3D'
import type { SceneContextMenuHit } from './scene3d/useScenePointers.ts'
import { SceneHud } from './scene/SceneHud.tsx'
import { CommandPalette, type PaletteCommand } from './scene/CommandPalette.tsx'
import { GoalConfirmCard } from './scene/GoalConfirmCard.tsx'
import { RouteDraftCard } from './scene/RouteDraftCard.tsx'
import { SceneInspector } from './scene/SceneInspector.tsx'
import type { CameraPipState } from './scene/CameraPip.tsx'
import type { CameraViewMode } from './scene3d/cameraRig.ts'
import { computeSpatialRulerMetrics, type RulerPoint3D } from './scene3d/layers/spatialRuler.ts'
import {
  shouldShowSavedMapForProduct,
  showSceneDebugTools,
  TRAIL_MAX,
  type NavigationSelectionMode,
  type SceneLayers,
} from './scene/sceneFormat.ts'
import styles from './SceneView.module.css'

const TeleopPanel = lazy(() => import('./TeleopPanel').then(m => ({ default: m.TeleopPanel })))
const CameraPip = lazy(() => import('./scene/CameraPip.tsx'))
const SceneToolsDrawer = lazy(() => import('./scene/SceneToolsDrawer.tsx'))

const EMPTY_PATH: PathPoint[] = []
const UNAVAILABLE_RASTER = { status: 'unavailable' as const, message: '未启用' }
const EGO_CAUSAL_ESTOP: EgoCausalStatus = { label: '急停已锁', tone: 'danger' }
const EGO_CAUSAL_PAUSED: EgoCausalStatus = { label: '任务暂停', tone: 'neutral' }
const EGO_CAUSAL_RECOVERING: EgoCausalStatus = { label: '脱困避让', tone: 'amber' }
const EGO_CAUSAL_REPLANNING: EgoCausalStatus = { label: '重新规划', tone: 'amber' }
const EGO_CAUSAL_TURNING: EgoCausalStatus = { label: '正在转向', tone: 'amber' }
const EGO_CAUSAL_SLOWING: EgoCausalStatus = { label: '避让减速', tone: 'amber' }

function createBinaryCloudStream(): BinaryCloudStream & { emit: (cloud: BinaryCloud) => void } {
  let latest: BinaryCloud | null = null
  const listeners = new Set<(cloud: BinaryCloud) => void>()
  return {
    getLatest: () => latest,
    subscribe(listener) {
      listeners.add(listener)
      return () => { listeners.delete(listener) }
    },
    emit(cloud) {
      latest = cloud
      listeners.forEach(listener => listener(cloud))
    },
  }
}

function sameCameraStatus(a: CameraMediaStatus | null, b: CameraMediaStatus | null): boolean {
  if (a === b) return true
  if (!a || !b) return false
  return a.status === b.status
    && a.available === b.available
    && a.color?.fps === b.color?.fps
    && a.depth?.fps === b.depth?.fps
}

function sameDdsSnapshot(
  a: NavigationDdsSnapshotResponse | null,
  b: NavigationDdsSnapshotResponse | null,
): boolean {
  if (a === b) return true
  if (!a || !b) return false
  const na = a.nav_endpoint
  const nb = b.nav_endpoint
  if (!na && !nb) {
    return a.local_path?.count === b.local_path?.count
      && a.global_path?.count === b.global_path?.count
  }
  if (!na || !nb) return false
  return na.stamp_s === nb.stamp_s
    && a.local_path?.count === b.local_path?.count
    && a.global_path?.count === b.global_path?.count
    && na.local_candidates?.timestamp_s === nb.local_candidates?.timestamp_s
    && na.local_map?.collision?.stamp_s === nb.local_map?.collision?.stamp_s
}

interface SceneViewProps {
  workspace?: 'mapping' | 'navigation'
  onResetEstop?: () => void
  resetEstopReason?: string
  instructionStatus?: AgentTaskStatusResponse | null
  onTaskPanelMount?: (node: HTMLDivElement | null) => void
  onMissionPanelMount?: (node: HTMLDivElement | null) => void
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
  onNavigateMap?: (name: string) => void
  productSwitchAllowed: boolean
  productSwitchReason: string
  modeSnapshot?: ModeSnapshot | null
  onMapEditorExitGuardChange?: (guard: ((proceed: () => void) => void) | null) => void
  agentGoalPreview?: AgentGoalPreview | null
  agentRecipePoints?: readonly AgentRecipeSpatialMarker[]
  focusRequest?: { x: number; y: number; z: number; nonce: number } | null
  onAlertTarget?: (node: HTMLDivElement | null) => void
  notificationBell?: ReactNode
  canFollow?: boolean
  followActive?: boolean
  followBusy?: boolean
  onToggleFollow?: () => void
  onStopExploration?: () => void
}

function SceneViewComponent(props: SceneViewProps) {
  const {
    workspace = 'navigation', instructionStatus,
    onTaskPanelMount, onMissionPanelMount, sseState, showToast, locale, motionStartAllowed,
    motionStartBlockedReason, instructionActive, onElevationSubscriptionChange,
    onOpenSavedMap, initialRoute, onRouteSaved, onStartMapping, onNavigateMap, productSwitchAllowed,
    productSwitchReason, modeSnapshot = null, agentGoalPreview = null, agentRecipePoints, focusRequest = null, notificationBell = null,
    canFollow = false, followActive = false, followBusy = false, onToggleFollow, onStopExploration, onAlertTarget,
  } = props

  const isMappingWorkspace = workspace === 'mapping'
  const observe = isObservationMode()
  const sceneDebugTools = showSceneDebugTools()
  const normalizedRobotId = sseState.robotModel?.trim().toLowerCase() ?? ''
  const robotModel = normalizedRobotId === 'unitree/go2' || normalizedRobotId === 'go2' ? 'go2'
    : normalizedRobotId.includes('thunder') ? 'thunder_v4' : undefined

  const scene3DRef = useRef<Scene3DHandle>(null)
  const hoverCoordsRef = useRef<HTMLSpanElement>(null)
  const workspaceRef = useRef<HTMLDivElement>(null)
  const navigationPanelsRef = useRef<HTMLDivElement>(null)
  const savePreviewSession = useRef<string | null>(null)
  const layerTriggerRef = useRef<HTMLButtonElement>(null)
  const inspectorPanelRef = useRef<HTMLElement>(null)
  const layerDismissTimer = useRef<ReturnType<typeof setTimeout> | undefined>(undefined)
  const dismissOnlyCanvasClick = useRef(false)
  const contextMenuRef = useRef<HTMLDivElement>(null)
  const cameraToggleRef = useRef<HTMLButtonElement>(null)
  const mapListRequestInFlight = useRef(false)
  const mapListRefreshPending = useRef(false)
  const saveStartedAt = useRef(0)
  const saveWaitAbortRef = useRef<AbortController | null>(null)
  const activeSaveOpRef = useRef<string | null>(null)
  const handledSaveOpsRef = useRef<Set<string>>(new Set())
  const saveSubmittingRef = useRef(false)
  const trailSaveThrottleRef = useRef(0)
  const trailBufferRef = useRef<{ key: string | null; points: Array<[number, number, number]> }>({ key: null, points: [] })
  const initialMappingView = useRef<string | null>(null)

  const [trailState, setTrailState] = useState<{ key: string | null; points: Array<[number, number, number]> }>({ key: null, points: [] })
  const [drawerOpen, setDrawerOpen] = useState(false)
  const [inspectorOpen, setInspectorOpen] = useState(false)
  const [selectedWorkspaceTool, setWorkspaceTool] = useState<'maps' | 'locations' | 'localization'>('maps')
  const workspaceTool = isMappingWorkspace ? 'maps' : selectedWorkspaceTool
  const [followRobot, setFollowRobot] = useState(true)
  const [cameraPreference, setCameraPreference] = useState(true)
  const [cameraExpanded, setCameraExpanded] = useState(false)
  const [cameraStatus, setCameraStatus] = useState<CameraMediaStatus | null>(null)
  const [cameraPipState, setCameraPipState] = useState<CameraPipState>({ hasFrame: false, lastFrameAt: null })
  const [cameraEverLive, setCameraEverLive] = useState(false)
  const handleCameraPipStateChange = useCallback((next: CameraPipState) => {
    if (next.hasFrame || next.lastFrameAt !== null) setCameraEverLive(true)
    setCameraPipState(next)
  }, [])
  const [saveModalOpen, setSaveModalOpen] = useState(false)
  const [autoProcess, setAutoProcess] = useState(true)
  const [sceneDockTarget, setSceneDockTarget] = useState<HTMLElement | null>(null)
  const [teleopMode, setTeleopMode] = useState(false)
  const [liveScanPreference, setLiveScanPreference] = useState<boolean | null>(null)
  const [mappingView, setMappingView] = useState<'coverage' | 'points' | 'global'>('global')
  const [mappingProbe, setMappingProbe] = useState<{ x: number; y: number; epoch: string | null } | null>(null)
  const [layers, setLayers] = useState<SceneLayers>({
    grid: false, cloud: true, structuralMesh: false, splatScene: false, trail: false, path: true, goal: true, robot: true,
    elevation: false, nativeTraversability: false, localPlanner: false, semanticObjects: false,
  })
  const [sceneAssets, setSceneAssets] = useState<MapSceneAssets | null>(null)
  const sceneAssetsInitMapRef = useRef<string | null>(null)
  const fittedSavedMapRef = useRef<string | null>(null)
  const savedMapEpochRefreshRef = useRef<string | null>(null)
  const [localNowS, setLocalNowS] = useState(() => Date.now() / 1000)
  const [localPlannerSnapshot, setLocalPlannerSnapshot] = useState<NavigationDdsSnapshotResponse | null>(null)
  const [safetyView, setSafetyView] = useState<'slice' | 'volume'>('slice')
  const [envelopeConfig, setEnvelopeConfig] = useState<{ session: string; shape: SafetyEnvelope | null; supportHeight: number | null } | null>(null)
  const [maps, setMaps] = useState<MapInfo[]>([])
  const [mapListStatus, setMapListStatus] = useState<'loading' | 'ready' | 'error'>('loading')
  const [pointSize, setPointSize] = useState(0.18)
  const [cloudColorMode, setCloudColorMode] = useState<'structure' | 'height' | 'neutral'>('structure')
  const [edlEnabled, setEdlEnabled] = useState(true)
  const [explodedView, setExplodedView] = useState(false)
  const [cameraViewMode, setCameraViewMode] = useState<CameraViewMode>('orbit')
  const [rulerMode, setRulerMode] = useState(false)
  const [rulerPoints, setRulerPoints] = useState<RulerPoint3D[]>([])
  const [commandPaletteOpen, setCommandPaletteOpen] = useState(false)
  const [cloudHeightModePreference, setCloudHeightModePreference] = useState<'all' | 'follow' | 'fixed' | null>(null)
  const [cloudHeightAboveBase, setCloudHeightAboveBase] = useState(1)
  const [cloudHeightBelowBase, setCloudHeightBelowBase] = useState(1)
  const [cloudHeightBase, setCloudHeightBase] = useState<{ epoch: string | null; z: number } | null>(null)
  const [fixedCloudHeight, setFixedCloudHeight] = useState<{ epoch: string; z: number; input: string; below?: number; above?: number } | null>(null)
  const [savedMapCloud, setSavedMapCloud] = useState<api.SavedMapPointCloud | undefined>()
  const [savedMapChunkFocus, setSavedMapChunkFocus] = useState<MapChunkFocus | null>(null)
  const [savedMapLoadError, setSavedMapLoadError] = useState<string | null>(null)
  const [saveStatus, setSaveStatus] = useState<MapSaveStatus | null>(null)
  const [saveTiming, setSaveTiming] = useState({ elapsedMs: 0, observedAt: 0 })
  const [saveProgress, setSaveProgress] = useState<number | undefined>()
  const [saveClock, setSaveClock] = useState(0)
  const [navigationSelectionMode, setNavigationSelectionMode] = useState<NavigationSelectionMode>(initialRoute ? 'route' : 'single')
  const [goalPickMode] = useState<GoalPickMode>('surface')
  const [routeDraft, setRouteDraft] = useState<RouteDraft>(() => initialRoute ? routeDraftFromSaved(initialRoute) : EMPTY_ROUTE_DRAFT)
  const [routeName, setRouteName] = useState(initialRoute?.name || '连续点路线')
  const [routeLoopMode, setRouteLoopMode] = useState<WaypointLoopMode>(() => normalizeRouteLoopMode(initialRoute?.loop_mode, initialRoute?.loop_count))
  const [routeLoopCount, setRouteLoopCount] = useState<number>(() => {
    const mode = normalizeRouteLoopMode(initialRoute?.loop_mode, initialRoute?.loop_count)
    return normalizeRouteLoopCount(initialRoute?.loop_count, mode)
  })
  const [routeFailurePolicy, setRouteFailurePolicy] = useState<WaypointFailurePolicy>(() => (
    initialRoute?.failure_policy === 'skip' || initialRoute?.failure_policy === 'retry'
      ? initialRoute.failure_policy
      : 'stop'
  ))
  const [multiPlanPreview, setMultiPlanPreview] = useState<MultiPlanPreviewResponse | null>(null)
  const [multiPlanLoading, setMultiPlanLoading] = useState(false)
  const [waypointMissionOverride, setWaypointMissionOverride] = useState<WaypointMissionStatus | null>(null)
  const [savedRoutes, setSavedRoutes] = useState<InspectionRoute[]>([])
  const [quickRelocPick, setQuickRelocPick] = useState(false)
  const [quickRelocPending, setQuickRelocPending] = useState(false)
  const [pickedRelocPoint, setPickedRelocPoint] = useState<{ x: number; y: number; z?: number; nonce: number } | null>(null)
  const clearPickedRelocPoint = useCallback(() => setPickedRelocPoint(null), [])
  const [isTopView, setIsTopView] = useState(false)
  const [contextMenu, setContextMenu] = useState<SceneContextMenuHit | null>(null)
  const [agentPreviewPath, setAgentPreviewPath] = useState<PathPoint[] | undefined>(undefined)
  const [savedDraftRoute, setSavedDraftRoute] = useState<{ signature: string; id: string; revision: number } | null>(() => {
    if (!initialRoute) return null
    const mode = normalizeRouteLoopMode(initialRoute.loop_mode, initialRoute.loop_count)
    const count = normalizeRouteLoopCount(initialRoute.loop_count, mode)
    const policy: WaypointFailurePolicy = initialRoute.failure_policy === 'skip' || initialRoute.failure_policy === 'retry'
      ? initialRoute.failure_policy
      : 'stop'
    return {
      signature: routeDraftSignature(routeDraftFromSaved(initialRoute), 0.45, initialRoute.name || '连续点路线', count, mode, policy),
      id: initialRoute.id, revision: initialRoute.revision ?? 1,
    }
  })
  const [routeStartIntent, setRouteStartIntent] = useState<RouteStartIntent | null>(null)
  const [routeTaskId, setRouteTaskId] = useState<string | null>(null)
  const [routeTaskStatus, setRouteTaskStatus] = useState<InspectionTaskStatusResponse | null>(null)
  const [routeTaskError, setRouteTaskError] = useState<string | null>(null)
  const [routeActionPending, setRouteActionPending] = useState<'save' | 'start' | 'pause' | 'resume' | 'cancel' | 'skip' | 'append' | null>(null)
  const [locationDeleteTarget, setLocationDeleteTarget] = useState<LocationEntry | null>(null)
  const [locationsOverride, setLocationsOverride] = useState<LocationEntry[] | null>(null)
  const [deleteTarget, setDeleteTarget] = useState<string | null>(null)
  const [renameTarget, setRenameTarget] = useState<string | null>(null)

  useEffect(() => {
    const ws = workspaceRef.current, panels = navigationPanelsRef.current
    if (!ws || !panels) return
    const hud = ws.querySelector<HTMLElement>(`.${styles.hudLayout}`)
    const reserve = () => {
      const inset = Math.max(0, ws.getBoundingClientRect().bottom - panels.getBoundingClientRect().top) + 12
      ws.style.setProperty('--scene-task-inset', `${inset}px`)
      if (hud) ws.style.setProperty('--scene-hud-height', `${hud.offsetHeight}px`)
    }
    const observer = new ResizeObserver(reserve)
    observer.observe(ws)
    observer.observe(panels)
    if (hud) observer.observe(hud)
    reserve()
    return () => {
      observer.disconnect()
      ws.style.removeProperty('--scene-task-inset')
      ws.style.removeProperty('--scene-hud-height')
    }
  }, [])

  useEffect(() => {
    savePreviewSession.current = sseState.session?.product_session_id ?? ''
    return () => {
      savePreviewSession.current = null
      saveWaitAbortRef.current?.abort()
    }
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
  useEffect(() => cancelLayerDismiss, [inspectorOpen, cancelLayerDismiss])

  // Keep SceneInspector open until explicitly dismissed via button, Escape, or canvas click.
  const leaveLayers = useCallback((_event: ReactPointerEvent) => { void _event }, [])

  const openWorkspaceTool = useCallback((tool: 'maps' | 'locations' | 'localization') => {
    setWorkspaceTool(tool)
    setTeleopMode(false)
    setDrawerOpen(true)
  }, [])

  useEffect(() => {
    setLocalNowS(Date.now() / 1000)
    const timer = window.setInterval(() => setLocalNowS(Date.now() / 1000), 2000)
    return () => window.clearInterval(timer)
  }, [])

  // Poll camera status; hide camera toggle and skip mounting WebRTC/WS when not loaded.
  useEffect(() => {
    if (!sseState.connected) return
    let disposed = false
    let timer: ReturnType<typeof setTimeout>
    const poll = async () => {
      let nextDelay = 3000
      try {
        const status = await api.fetchCameraStatus()
        if (status.status === 'not_loaded' && !status.available) nextDelay = 15_000
        if (!disposed) setCameraStatus(prev => (sameCameraStatus(prev, status) ? prev : status))
      } catch {
        nextDelay = 10_000
        if (!disposed) setCameraStatus(prev => (prev === null ? prev : null))
      } finally {
        if (!disposed) timer = setTimeout(poll, nextDelay)
      }
    }
    void poll()
    return () => { disposed = true; clearTimeout(timer) }
  }, [sseState.connected])

  const cameraAvailable = cameraPipState.hasFrame || cameraPipState.lastFrameAt !== null
    || (cameraEverLive && sseState.connected && cameraStatus?.status !== 'not_loaded')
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
  const [scanCloudStream] = useState(createBinaryCloudStream)
  const scanCloudOptions = useMemo(() => ({
    onFrame: scanCloudStream.emit,
    stateSyncMs: 2500,
  }), [scanCloudStream])
  const resolvedMode = modeSnapshot ?? sseState.mode
  const earlyProduct = resolvedMode?.mode ?? sseState.session?.runtime_mode ?? sseState.session?.product
  const liveMappingActive = earlyProduct === 'map' || sseState.session?.mode === 'mapping'
  const showGlobalMapping = liveMappingActive && mappingView === 'global'
  const earlyActiveMap = liveMappingActive
    ? sseState.session?.active_map
    : (resolvedMode ? resolvedMode.active_map : sseState.session?.active_map)
  const savedMapReadyForScene = Boolean(
    earlyActiveMap
    && shouldShowSavedMapForProduct(earlyProduct)
    && savedMapCloud?.mapName === earlyActiveMap
    && savedMapCloud.points.length >= 3,
  )
  const localCloudActive = !showGlobalMapping && !savedMapReadyForScene
  const localCloud = useBinaryCloud(
    localCloudActive ? '/ws/cloud' : null,
    localCloudActive ? '/api/v1/map/points?max_points=60000' : null,
    4,
  )
  const globalCloud = useBinaryCloud(
    showGlobalMapping ? '/ws/cloud' : null,
    showGlobalMapping ? '/api/v1/map/global/points?max_points=120000&format=binary' : null,
    4,
  )
  const keyframeMap = useKeyframeMap(showGlobalMapping)
  const cloud = showGlobalMapping ? globalCloud : localCloud
  const scanCloud = useBinaryCloud(scanOverlayEnabled ? '/ws/scan' : null, null, 10, scanCloudOptions)

  // Poll native navigation diagnostics snapshot; back off when native nav_endpoint is absent.
  const localPlannerLayerEnabledRef = useRef(layers.localPlanner)
  localPlannerLayerEnabledRef.current = layers.localPlanner
  useEffect(() => {
    let disposed = false
    let inFlight = false
    let timer: ReturnType<typeof setTimeout> | undefined
    const refresh = async () => {
      if (inFlight) return
      inFlight = true
      let hasNative = false
      try {
        const snapshot = await api.fetchNavigationDdsSnapshot()
        hasNative = snapshot?.nav_endpoint != null
        if (!disposed) setLocalPlannerSnapshot(prev => (sameDdsSnapshot(prev, snapshot) ? prev : snapshot))
      } catch {
        if (!disposed) setLocalPlannerSnapshot(prev => (prev === null ? prev : null))
      } finally {
        inFlight = false
        if (!disposed) {
          const fast = hasNative || localPlannerLayerEnabledRef.current || sceneDebugTools
          timer = setTimeout(() => { void refresh() }, fast ? LOCAL_PLANNER_DIAGNOSTICS_POLL_MS : 3000)
        }
      }
    }
    void refresh()
    return () => { disposed = true; clearTimeout(timer) }
  }, [layers.localPlanner, sceneDebugTools])

  const localization = sseState.stateSnapshot?.localization
  const poseEpoch = scenePoseEpoch(sseState.session?.product_session_id, sseState.slamDiag?.data ?? localization)
  const streamOdom = sseState.motionTelemetry?.getSnapshot().odometry ?? null
  const odom = streamOdom && (!sseState.odometry || (streamOdom.ts ?? 0) >= (sseState.odometry.ts ?? 0))
    ? streamOdom
    : sseState.odometry
  const telemetryFresh = sseState.connected && freshScenePose(odom?.ts, rasterNowS, sseState.session?.env, localization)
  const mapOdom = telemetryFresh ? projectScenePose(odom) : null
  const poseAvailable = mapOdom !== null
  const robotX = mapOdom?.x ?? 0
  const robotY = mapOdom?.y ?? 0
  const robotZ = mapOdom?.z ?? 0
  const yaw = mapOdom?.yaw ?? 0

  const nativeStatus = localPlannerSnapshot?.nav_endpoint
  const nativeFresh = sseState.connected && freshSource(nativeStatus?.stamp_s, rasterNowS)
  const nativeProduct = nativeStatus?.native_product as { product_session_id?: string; session_id?: string } | undefined
  const nativeSession = nativeProduct?.product_session_id ?? nativeProduct?.session_id ?? ''
  const safetyEnvelope = nativeFresh && envelopeConfig?.session === nativeSession ? envelopeConfig.shape : null
  const rawSupportHeight = envelopeConfig?.session === nativeSession ? envelopeConfig.supportHeight : null
  const navigationSupportHeight = resolveSupportHeightM(rawSupportHeight, robotModel)

  useEffect(() => {
    if (!sseState.connected || !nativeSession) return
    let disposed = false
    let retryTimer: ReturnType<typeof setTimeout> | null = null
    let attempts = 0
    const loadDataflow = () => {
      void api.fetchRuntimeDataflow().then(data => {
        if (disposed) return
        if (data.runtime_boundary.product_session_id !== nativeSession) {
          setEnvelopeConfig(null)
          if (attempts < 4 && typeof setTimeout === 'function') {
            attempts += 1
            retryTimer = setTimeout(loadDataflow, 600)
          }
          return
        }
        setEnvelopeConfig({
          session: nativeSession,
          shape: safetyEnvelopeFromRunPlan(data.run_plan),
          supportHeight: navigationSupportHeightFromRunPlan(data.run_plan),
        })
      }).catch(() => {
        if (disposed) return
        setEnvelopeConfig(null)
        if (attempts < 4 && typeof setTimeout === 'function') {
          attempts += 1
          retryTimer = setTimeout(loadDataflow, 600)
        }
      })
    }
    loadDataflow()
    return () => {
      disposed = true
      if (retryTimer !== null && typeof clearTimeout === 'function') clearTimeout(retryTimer)
    }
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

  const locState = mapLocalizationState(sseState, localNowS)
  const relocProgress = readRelocalizationProgress(sseState, localNowS)
  const poseLabel = locState === 'relocalizing' || Boolean(relocProgress?.active)
    ? formatRelocalizationShortLabel(relocProgress, locale)
    : mapLocalizationLabel(locState, locale)

  const navigationStatus = liveNavigationStatus(sseState, localNowS)
  const navigationView = presentNavigationStatus(navigationStatus, locale)
  const missionState = navigationView.task.state
  const waitingForRoute = ['EXECUTING', 'RECOVERING'].includes(missionState) && navigationStatus?.task.reason === 'replan_waiting'
  const hasGoal = ['PLANNING', 'EXECUTING', 'RECOVERING', 'PAUSED'].includes(missionState)

  const slamDiag = sseState.slamDiag?.data ?? {}
  const session = sseState.session
  const saveBlockedReason = mapSaveBlockedReason(session)
  const currentProduct = resolvedMode?.mode ?? session?.runtime_mode ?? session?.product
  const avoidModeActive = currentProduct === 'teleop_avoid'
    || (currentProduct === 'map' && (resolvedMode?.teleop_avoid ?? session?.teleop_avoid) !== false)
  const latestLocalPath = sseState.motionTelemetry?.getSnapshot().localPath ?? sseState.localPath
  const requestedMotion = hasRequestedTeleopMotion({
    connected: sseState.connected,
    nativeFresh,
    nativeStatus,
    cmdVel: localPlannerSnapshot?.cmd_vel,
    avoidModeActive,
    localPath: latestLocalPath,
    nowS: rasterNowS,
  })
  const capacityNotice = mappingCapacityNotice(currentProduct, slamDiag)
  const mappingNotice = (sseState.connected ? mappingFailureNotice(currentProduct, slamDiag) : null) ?? capacityNotice
  const activeMap = currentProduct === 'map'
    ? session?.active_map
    : (resolvedMode ? resolvedMode.active_map : session?.active_map)
  const activeMapName = activeMap ?? null
  const trailKey = sceneTrailStorageKey(activeMap, poseEpoch)
  const trail = trailState.key === trailKey ? trailState.points : []
  const savedMapRelocalizeSupported = session?.saved_map_relocalization_supported ?? session?.relocalization_supported ?? false
  const relocalizeUnavailableMessage = '当前模式不支持地图重定位'
  const canAcceptGoal = navigationView.goalAdmission.state === 'ACCEPTING'
  const rawExploreRoute = resolvedMode?.explore_route ?? session?.explore_route ?? sseState.exploring?.route ?? null
  const exploreRoute: 'live' | 'map' | null = rawExploreRoute === 'map' || rawExploreRoute === 'map_backed'
    ? 'map'
    : (rawExploreRoute === 'live' || rawExploreRoute === 'free' ? 'live' : null)
  const isExplorationSession = currentProduct === 'explore' || session?.runtime_mode === 'explore' || sseState.mode?.mode === 'explore'
  const isMappingSession = currentProduct === 'map' || session?.runtime_mode === 'map' || session?.mode === 'mapping' || sseState.mode?.mode === 'map'
  const modeCaps = useMemo(() => deriveModeCapabilities({
    mode: currentProduct,
    activeMap: activeMapName,
    exploreRoute,
    savedMapRelocalizeSupported,
    hasVisualServo: canFollow,
    followActive,
  }), [activeMapName, canFollow, currentProduct, exploreRoute, followActive, savedMapRelocalizeSupported])
  const canSaveLiveMap = modeCaps.canSaveLiveMap
  const activeMapContentEpoch = maps.find(map => map.name === activeMapName)?.content_epoch ?? null
  const showSavedMapInScene = Boolean(activeMapName && shouldShowSavedMapForProduct(currentProduct))
  const liveScanVisible = liveScanPreference ?? !isMappingSession
  const savedMapForScene = showSavedMapInScene && savedMapCloud?.mapName === activeMapName ? savedMapCloud : undefined
  const alignedScanCloud = scanOverlayEnabled
    && freshScenePose(scanCloud.stampS, rasterNowS, sseState.session?.env, localization)
    && (showSavedMapInScene && savedMapForScene
      ? scanCloud.frameId != null && scanCloud.frameId.replace(/^\/+/, '') === savedMapForScene.frameId.replace(/^\/+/, '')
      : (cloudFramesShareCoordinateEpoch(cloud, scanCloud) || scanCanStandAlone(scanCloud, cloud)))
    ? scanCloud : null
  const savedMapFlat = savedMapCloud?.points
  const requiredSavedMapLod = 'preview' as 'preview' | 'full'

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
    setCloudHeightBase(current => {
      if (current?.epoch === cloudHeightKey) {
        const threshold = cloudHeightMode === 'all' ? 0.08 : 0.02
        if (Math.abs(current.z - robotZ) < threshold) return current
      }
      return { epoch: cloudHeightKey, z: robotZ }
    })
  }, [poseAvailable, cloudHeightKey, cloudHeightMode, robotZ])
  useEffect(() => {
    if (cloudHeightMode !== 'fixed' || fixedHeightBase === null) return
    setFixedCloudHeight(current => current?.epoch === cloudHeightKey ? current : { epoch: cloudHeightKey, z: fixedHeightBase, input: fixedHeightBase.toFixed(2) })
  }, [cloudHeightMode, cloudHeightKey, fixedHeightBase])
  const prevMapContextRef = useRef<string | null>(null)
  useEffect(() => {
    const contextKey = `${activeMapName ?? ''}|${currentProduct ?? ''}`
    if (prevMapContextRef.current === null) {
      prevMapContextRef.current = contextKey
      return
    }
    if (prevMapContextRef.current === contextKey) return
    prevMapContextRef.current = contextKey
    setCloudHeightModePreference(null)
    setFixedCloudHeight(null)
    setExplodedView(false)
    setCameraViewMode('orbit')
    setRulerMode(false)
    setRulerPoints([])
    setSavedRoutes([])
    setLocationsOverride(null)
    setSaveStatus(null)
    setFollowRobot(true)
  }, [activeMapName, currentProduct])
  const colorHeightRange = useMemo(() => cloudMinZ !== null && cloudMaxZ !== null ? { min: cloudMinZ, max: cloudMaxZ } : mapColorHeightRange, [cloudMinZ, cloudMaxZ, mapColorHeightRange])
  const cloudHeightDomain = useMemo(() => {
    let min = -3, max = 3
    const points = savedMapForScene?.points ?? []
    for (let i = 2; i < points.length; i += 3) {
      if (Number.isFinite(points[i])) { min = Math.min(min, points[i] - 0.5); max = Math.max(max, points[i] + 0.5) }
    }
    return { min, max }
  }, [savedMapForScene?.points])

  const robotSurfaceZHint = poseAvailable && Number.isFinite(robotZ)
    ? Math.round((robotZ - navigationSupportHeight) * 4) / 4
    : null
  const mapFloors = useMemo(() => {
    if (savedMapForScene?.points && savedMapForScene.points.length >= 600) {
      return detectMapFloors(savedMapForScene.points, { robotSurfaceZ: robotSurfaceZHint })
    }
    if (cloud.count >= 200 && cloud.positions.length >= cloud.count * 3) {
      return detectMapFloors(cloud.positions, {
        robotSurfaceZ: robotSurfaceZHint,
        zOffset: 1,
        pointCount: cloud.count,
      })
    }
    return []
  }, [cloud.count, cloud.positions, robotSurfaceZHint, savedMapForScene?.points])
  const robotFloorLabel = useMemo(
    () => (poseAvailable ? matchFloorLabel(robotZ, mapFloors, navigationSupportHeight) : null),
    [mapFloors, navigationSupportHeight, poseAvailable, robotZ],
  )
  const robotFloorIndex = useMemo(() => {
    if (!robotFloorLabel) return null
    return mapFloors.find(floor => floor.label === robotFloorLabel)?.index ?? null
  }, [mapFloors, robotFloorLabel])
  const activeFloorIndex = useMemo(() => {
    if (cloudHeightMode !== 'fixed' || cloudMinZ === null || cloudMaxZ === null || mapFloors.length < 2) return null
    const matching = mapFloors.filter(floor => floor.z >= cloudMinZ - 0.1 && floor.z <= cloudMaxZ + 0.1)
    return matching.length === 1 ? matching[0].index : null
  }, [cloudHeightMode, cloudMinZ, cloudMaxZ, mapFloors])
  const handleSelectFloor = useCallback((floor: MapFloorLevel | null) => {
    setExplodedView(false)
    if (!floor) {
      setCloudHeightModePreference('all')
      if (explodedView) scene3DRef.current?.fitMap(false)
      return
    }
    const mid = (floor.minZ + floor.maxZ) / 2
    setFollowRobot(false)
    setCameraViewMode('orbit')
    setCloudHeightModePreference('fixed')
    setFixedCloudHeight({
      epoch: cloudHeightKey,
      z: mid,
      input: mid.toFixed(2),
      below: mid - floor.minZ,
      above: floor.maxZ - mid,
    })
    scene3DRef.current?.focusFloor(floor.z)
  }, [cloudHeightKey, explodedView])

  const handleToggleExplodedView = useCallback(() => {
    if (mapFloors.length < 2) return
    const next = !explodedView
    setExplodedView(next)
    if (next) {
      setCloudHeightModePreference('all')
      setFollowRobot(false)
      setCameraViewMode('orbit')
      setIsTopView(false)
    }
    scene3DRef.current?.fitMap(next)
  }, [explodedView, mapFloors.length])

  const handleToggleChaseCam = useCallback(() => {
    setCameraViewMode(prev => {
      const next: CameraViewMode = prev === 'chase' ? 'orbit' : 'chase'
      if (next === 'chase') {
        setFollowRobot(true)
        setIsTopView(false)
      }
      return next
    })
  }, [])

  const handleToggleRuler = useCallback(() => {
    setRulerMode(prev => {
      const next = !prev
      if (!next) setRulerPoints([])
      return next
    })
  }, [])

  const handleClearRuler = useCallback(() => { setRulerPoints([]) }, [])

  const handleRulerPoint = useCallback((x: number, y: number, z: number) => {
    setRulerPoints(prev => (prev.length >= 2 ? [{ x, y, z }] : [...prev, { x, y, z }]))
  }, [])

  const rulerMetrics = useMemo(
    () => (rulerPoints.length === 2 ? computeSpatialRulerMetrics(rulerPoints[0], rulerPoints[1]) : null),
    [rulerPoints],
  )
  const pickingPlaneZ = useMemo(() => {
    const support = navigationSupportHeight
    if (cloudHeightMode === 'fixed' && activeFloorIndex !== null && mapFloors[activeFloorIndex]) {
      return mapFloors[activeFloorIndex].z + support
    }
    if (cloudHeightMode === 'fixed' && cloudMinZ !== null) {
      return cloudMinZ + 0.25 + support
    }
    return null
  }, [activeFloorIndex, cloudHeightMode, cloudMinZ, mapFloors, navigationSupportHeight])

  const routeDraftIdentity = useMemo<RouteDraftIdentity | null>(() => {
    const activeRecord = maps.find(map => map.name === activeMapName && map.is_active)
    return resolveRouteDraftIdentity(activeMapName, activeRecord?.content_epoch, savedMapForScene?.contentEpoch)
  }, [activeMapName, maps, savedMapForScene?.contentEpoch])
  const sseWaypointMission = sseState.waypointMission ?? sseState.navigationStatus?.waypoint_mission ?? null
  const waypointMission = useMemo<WaypointMissionStatus | null>(() => {
    if (!sseWaypointMission) return waypointMissionOverride
    if (!waypointMissionOverride) return sseWaypointMission
    return sseWaypointMission.updated_at >= waypointMissionOverride.updated_at
      ? sseWaypointMission
      : waypointMissionOverride
  }, [sseWaypointMission, waypointMissionOverride])
  const waypointMissionActive = Boolean(waypointMission?.active)
  const routeTaskOpen = Boolean(routeTaskId && !routeTaskStatus?.terminal)
  const routeMissionOpen = waypointMissionActive || routeTaskOpen
  const routeDraftLocked = routeMissionOpen || routeActionPending !== null
  const normalizedRouteName = routeName.trim() || '连续点路线'

  const routeDisabledReason = observe ? '只读监控'
    : navigationView.control.resumeRequired ? '请解除控制暂停'
      : !motionStartAllowed ? motionStartBlockedReason
        : canAcceptGoal ? '' : '导航未就绪'
  const goalDisabledReason = observe ? '只读监控' : instructionActive ? '请先结束当前指令任务' : ''
  const canSendGoal = goalDisabledReason === ''
  const canStartRoute = routeDisabledReason === ''
  const previewDisabledReason = !sseState.connected ? '连接断开'
    : !odom ? '等待位姿'
      : !telemetryFresh ? '定位已过期'
        : !poseAvailable ? '等待地图位姿' : ''

  const disableFollowRobot = useCallback(() => {
    setFollowRobot(false)
    setCameraViewMode(prev => (prev === 'chase' ? 'orbit' : prev))
  }, [])
  const handleGoalConfirmed = useCallback(() => {
    if (!explodedView) setFollowRobot(true)
    if (
      cloudHeightMode === 'fixed'
      && poseAvailable
      && (
        (cloudMinZ !== null && robotZ < cloudMinZ)
        || (cloudMaxZ !== null && robotZ > cloudMaxZ)
      )
    ) {
      setCloudHeightModePreference('all')
    }
  }, [cloudHeightMode, cloudMaxZ, cloudMinZ, explodedView, poseAvailable, robotZ])
  const goal = useGoalPreview({
    mapOdom, poseAvailable, robotX, robotY, robotZ, hasGoal, observe,
    isMappingWorkspace, isMappingSession, isExplorationSession, navigationSelectionMode,
    navigationSupportHeight, previewDisabledReason, canSendGoal, goalDisabledReason,
    motionStartAllowed, motionStartBlockedReason,
    sessionResetKey: `${activeMapName ?? ''}:${showSavedMapInScene}:${session?.product_session_id ?? ''}`,
    connectionResetKey: `${activeMapName ?? ''}:${showSavedMapInScene}:${session?.product_session_id ?? ''}:${sseState.connected}`,
    locale, showToast, onSelectFollowOff: disableFollowRobot, onGoalConfirmed: handleGoalConfirmed,
  })
  const { clearPendingGoal, setGoalHeadingEditing } = goal

  // Auto-open teleop on manual-control modes (teleop/teleop_avoid/map) and collapse on autonomy modes.
  const lastSyncedModeRef = useRef<string | null>(null)
  useEffect(() => {
    if (observe || !currentProduct) return
    if (lastSyncedModeRef.current === currentProduct) return
    lastSyncedModeRef.current = currentProduct
    setTeleopMode(modeCaps.autoOpenTeleop)
    setDrawerOpen(false)
    setCameraExpanded(false)
  }, [currentProduct, modeCaps.autoOpenTeleop, observe])

  useEffect(() => {
    if (!currentProduct) return
    if (!modeCaps.canUseRoutes && navigationSelectionMode === 'route') {
      setNavigationSelectionMode('single')
    }
    if (!modeCaps.canPickSingleGoal && !modeCaps.canDirectExplore) {
      clearPendingGoal()
    }
    if (!modeCaps.canRelocalize && quickRelocPick) {
      setQuickRelocPick(false)
    }
  }, [
    clearPendingGoal,
    currentProduct,
    modeCaps.canDirectExplore,
    modeCaps.canPickSingleGoal,
    modeCaps.canRelocalize,
    modeCaps.canUseRoutes,
    navigationSelectionMode,
    quickRelocPick,
  ])

  const currentRouteSignature = routeDraftSignature(routeDraft, goal.goalAcceptanceRadius, normalizedRouteName, routeLoopCount, routeLoopMode, routeFailurePolicy)
  const routeDraftSaved = savedDraftRoute?.signature === currentRouteSignature
  const runningRouteMatchesDraft = Boolean(
    routeTaskOpen && savedDraftRoute
    && routeTaskStatus?.identity.route_id === savedDraftRoute.id
    && routeTaskStatus.identity.route_revision === savedDraftRoute.revision
    && routeTaskStatus.identity.map_id === routeDraft.identity?.mapId
    && routeTaskStatus.identity.map_content_epoch === routeDraft.identity?.contentEpoch,
  )
  const displayedRouteDraft = useMemo<RouteDraft>(() => {
    if (waypointMissionActive && routeDraft.points.length === 0 && (waypointMission?.waypoints?.length ?? 0) > 0) {
      return {
        identity: routeDraftIdentity,
        points: waypointMission!.waypoints!.map((wp, idx) => ({
          id: wp.id ?? `wp_${idx + 1}`,
          label: wp.label,
          x: wp.x,
          y: wp.y,
          z: wp.z ?? 0,
          yaw: wp.yaw ?? undefined,
          acceptance_radius_m: wp.acceptance_radius_m ?? undefined,
          max_speed_mps: wp.max_speed_mps ?? null,
          dwell_s: wp.dwell_s,
          pass_through: wp.pass_through,
        })),
      }
    }
    return routeDraft
  }, [routeDraft, routeDraftIdentity, waypointMission, waypointMissionActive])
  const showRouteDraft = waypointMissionActive ? displayedRouteDraft.points.length > 0 : (!routeTaskOpen || runningRouteMatchesDraft)
  const routeTaskPointCount = routeTaskStatus?.found && routeTaskStatus.progress.point_count > 0 ? routeTaskStatus.progress.point_count : null
  const routePointCountLabel = waypointMissionActive && waypointMission
    ? `${waypointMission.waypoint_count} 点`
    : routeTaskOpen
      ? (routeTaskPointCount === null ? '读取中' : `${routeTaskPointCount} 点`)
      : `${routeDraft.points.length} 点`
  const routeStartHint = routeMissionOpen ? ''
    : routeActionPending === 'start' ? '提交启动中…'
      : routeDraft.points.length === 0 ? '点击地图添加点位'
        : !sseState.connected ? '连接中断'
          : !canStartRoute ? routeDisabledReason : '确认点位后可开始'

  const mappingObservation = useMemo(() => resolveMappingObservation(
    sseState.connected && isMappingSession ? sseState.mapScene : null, { nowS: rasterNowS },
  ), [sseState.connected, isMappingSession, sseState.mapScene, rasterNowS])
  const showMappingObservation = isMappingSession && mappingView === 'coverage'
  const canProbeMapping = sceneDebugTools && showMappingObservation && mappingObservation.status === 'ready'
  const currentMappingProbe = canProbeMapping && mappingProbe?.epoch === poseEpoch ? mappingProbe : null
  const mappingProbeCell = currentMappingProbe ? mappingObservationPointAt(mappingObservation, currentMappingProbe.x, currentMappingProbe.y) : null
  const mappingProbeLabel = mappingProbeCell?.label ?? '窗口外'

  // Do not key on `poseEpoch`: online loop-closure jumps bump `map_frame_jump_sequence`
  // and must update the cloud in place without resetting the operator's 3D camera.
  useEffect(() => {
    const key = `${session?.product_session_id}:${mappingView}`
    if (!isMappingSession || !poseAvailable || initialMappingView.current === key) return
    initialMappingView.current = key
    if (mappingView === 'coverage') scene3DRef.current?.topView(6)
    else scene3DRef.current?.resetCamera()
  }, [isMappingSession, session?.product_session_id, poseAvailable, mappingView])

  const elevationState = useMemo<ElevationLayerState>(() => (
    layers.elevation
      ? resolveElevationLayer(sseState.mapScene, { nowS: rasterNowS, savedMapFrameId: savedMapForScene?.frameId })
      : UNAVAILABLE_RASTER
  ), [layers.elevation, rasterNowS, savedMapForScene?.frameId, sseState.mapScene])
  const nativeTraversabilityState = useMemo<NativeTraversabilityLayerState>(() => (
    layers.nativeTraversability
      ? resolveNativeTraversabilityLayer(sseState.nativeTraversability, {
        nowS: rasterNowS, allowedFrameIds: [sseState.mapScene?.frame_id, savedMapForScene?.frameId],
      })
      : UNAVAILABLE_RASTER
  ), [layers.nativeTraversability, rasterNowS, savedMapForScene?.frameId, sseState.nativeTraversability, sseState.mapScene?.frame_id])
  const localPlannerSampleWarningText = localPlannerSampleWarning(localPlannerSnapshot)
  const savedLocations = useMemo(() => {
    const raw = locationsOverride ?? sseState.locations?.locations ?? []
    return activeMapName
      ? raw.filter(loc => !loc.map_id || loc.map_id === activeMapName)
      : raw
  }, [activeMapName, locationsOverride, sseState.locations?.locations])
  const noGoState = useNoGo(showSavedMapInScene ? (activeMapName ?? undefined) : undefined, activeMapContentEpoch)
  const glassState = useGlassBarriers(showSavedMapInScene ? (activeMapName ?? undefined) : undefined, activeMapContentEpoch)

  const loadMaps = useCallback(async () => {
    if (mapListRequestInFlight.current) {
      mapListRefreshPending.current = true
      return
    }
    mapListRequestInFlight.current = true
    setMapListStatus('loading')
    try { setMaps(await api.fetchMaps()); setMapListStatus('ready') }
    catch { setMapListStatus('error') }
    finally {
      mapListRequestInFlight.current = false
      if (mapListRefreshPending.current) {
        mapListRefreshPending.current = false
        void loadMaps()
      }
    }
  }, [])

  useEffect(() => { if (!observe) void loadMaps() }, [activeMapName, loadMaps, observe, session?.product_session_id, sseState.connected])
  useEffect(() => { setLocationsOverride(null) }, [sseState.locations?.count, sseState.locations?.ts])
  useEffect(() => {
    if (!routeDraft.identity) return
    const changed = !activeMapName || routeDraft.identity.mapId !== activeMapName
      || Boolean(routeDraftIdentity && !sameRouteDraftIdentity(routeDraft.identity, routeDraftIdentity))
    if (!changed) return
    setRouteDraft(EMPTY_ROUTE_DRAFT); setSavedDraftRoute(null); setRouteStartIntent(null); setRouteName('连续点路线'); setRouteLoopCount(1)
  }, [activeMapName, routeDraft.identity, routeDraftIdentity])
  useEffect(() => { setRouteStartIntent(null) }, [goal.goalAcceptanceRadius, routeLoopCount, routeLoopMode, routeFailurePolicy])

  useEffect(() => {
    if (navigationSelectionMode !== 'route' || !sseState.connected || !activeMapName || observe) return
    let cancelled = false
    api.fetchInspectionRoutes(activeMapName)
      .then(result => { if (!cancelled) setSavedRoutes(result.routes ?? []) })
      .catch(() => { if (!cancelled) setSavedRoutes([]) })
    return () => { cancelled = true }
  }, [navigationSelectionMode, activeMapName, sseState.connected, observe, savedDraftRoute?.id, savedDraftRoute?.revision])

  useEffect(() => {
    if (!focusRequest) return
    setFollowRobot(false)
    scene3DRef.current?.focusPoint(focusRequest.x, focusRequest.y, focusRequest.z)
  }, [focusRequest])

  useEffect(() => {
    if (!agentGoalPreview || observe || isMappingWorkspace || isMappingSession || !poseAvailable || !sseState.connected) {
      setAgentPreviewPath(undefined)
      return
    }
    let cancelled = false
    const z = agentGoalPreview.z ?? robotZ
    api.constructGoalCandidate({
      x: agentGoalPreview.x,
      y: agentGoalPreview.y,
      z,
      yaw: agentGoalPreview.yaw,
      source: 'map_click',
      target_type: 'map_point',
      label: 'agent_preview',
      acceptance_radius_m: goal.goalAcceptanceRadius,
    }).then(result => {
      if (cancelled) return
      const pts = result.preview?.feasible && Array.isArray(result.preview.path) ? result.preview.path : undefined
      setAgentPreviewPath(pts)
    }).catch(() => {
      if (!cancelled) setAgentPreviewPath(undefined)
    })
    return () => { cancelled = true }
  }, [agentGoalPreview, observe, isMappingWorkspace, isMappingSession, poseAvailable, sseState.connected, robotZ, goal.goalAcceptanceRadius])

  useEffect(() => {
    setRouteTaskId(null)
    setRouteTaskStatus(null)
    setRouteTaskError(null)
    setWaypointMissionOverride(null)
    setMultiPlanPreview(null)
    setPickedRelocPoint(null)
  }, [activeMapName, session?.product_session_id])

  useEffect(() => {
    if (navigationSelectionMode !== 'route' || !sseState.connected || observe) return
    let cancelled = false
    api.fetchWaypointMission()
      .then(result => {
        if (!cancelled && result.ok && result.mission) {
          setWaypointMissionOverride(result.mission)
        }
      })
      .catch(() => { /* fallback to SSE snapshot */ })
    return () => { cancelled = true }
  }, [navigationSelectionMode, sseState.connected, observe])

  useEffect(() => {
    if (
      navigationSelectionMode !== 'route'
      || routeMissionOpen
      || observe
      || !sseState.connected
      || !poseAvailable
      || routeDraft.points.length === 0
    ) {
      setMultiPlanPreview(null)
      setMultiPlanLoading(false)
      return
    }
    let cancelled = false
    setMultiPlanLoading(true)
    const timer = window.setTimeout(() => {
      const items = buildWaypointMissionItems(routeDraft.points, goal.goalAcceptanceRadius)
      if (items.length === 0) {
        setMultiPlanPreview(null)
        setMultiPlanLoading(false)
        return
      }
      api.previewMultiNavigationPlan({
        waypoints: items,
        optimize_order: false,
        closed_loop: routeLoopMode === 'loop' || routeLoopMode === 'return_home',
        acceptance_radius_m: goal.goalAcceptanceRadius,
      })
        .then(result => { if (!cancelled) setMultiPlanPreview(result) })
        .catch(() => { if (!cancelled) setMultiPlanPreview(null) })
        .finally(() => { if (!cancelled) setMultiPlanLoading(false) })
    }, 180)
    return () => { cancelled = true; window.clearTimeout(timer) }
  }, [
    navigationSelectionMode,
    routeMissionOpen,
    observe,
    sseState.connected,
    poseAvailable,
    routeDraft.points,
    routeLoopMode,
    goal.goalAcceptanceRadius,
  ])

  useEffect(() => {
    if (!routeTaskId || !sseState.connected) return
    let cancelled = false
    const refresh = async () => {
      try {
        const status = await api.fetchInspectionTask(routeTaskId)
        if (cancelled) return
        if (status.found === false) {
          setRouteTaskId(null); setRouteTaskStatus(null); setRouteTaskError(null)
          return
        }
        setRouteTaskStatus(status); setRouteTaskError(null)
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
    if (navigationSelectionMode !== 'route' || !sseState.connected || !activeMapName || routeTaskOpen) return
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
  }, [activeMapName, navigationSelectionMode, routeTaskOpen, sseState.connected, sseState.inspectionTaskEvent?.event_id])

  // Trail history: accumulate in a ref while layers.trail is off to avoid re-rendering SceneView/Scene3D on every step.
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
    trailBufferRef.current = { key: trailKey, points }
    setTrailState(previous => (previous.key === trailKey && previous.points.length === 0 ? previous : { key: trailKey, points: [] }))
  }, [trailKey])

  useEffect(() => {
    if (!layers.trail) return
    setTrailState(trailBufferRef.current)
  }, [layers.trail, trailKey])

  useEffect(() => {
    if (!poseAvailable || trailKey === null) return
    const previous = trailBufferRef.current
    const points = previous.key === trailKey ? previous.points : []
    const last = points.at(-1)
    if (last && Math.hypot(robotX - last[0], robotY - last[1], robotZ - last[2]) <= 0.05) return
    const next = { key: trailKey, points: [...points, [robotX, robotY, robotZ] as [number, number, number]].slice(-TRAIL_MAX) }
    trailBufferRef.current = next
    const now = Date.now()
    if (now - trailSaveThrottleRef.current >= 1000) {
      trailSaveThrottleRef.current = now
      try { sessionStorage.setItem(trailKey, JSON.stringify(next.points)) } catch { /* ignore */ }
    }
    if (layers.trail) setTrailState(next)
  }, [poseAvailable, robotX, robotY, robotZ, trailKey, layers.trail])

  useEffect(() => {
    setSavedMapCloud(undefined); setSavedMapLoadError(null); setSavedMapChunkFocus(null)
    setSceneAssets(null); sceneAssetsInitMapRef.current = null; fittedSavedMapRef.current = null
    savedMapEpochRefreshRef.current = null
    setLayers(prev => (prev.cloud && !prev.splatScene && !prev.structuralMesh)
      ? prev
      : { ...prev, cloud: true, splatScene: false, structuralMesh: false })
  }, [activeMapName, showSavedMapInScene, session?.product_session_id])

  useEffect(() => {
    if (!showSavedMapInScene || !savedMapForScene || savedMapForScene.points.length < 3) return
    const fitKey = `${savedMapForScene.mapName}:${savedMapForScene.contentEpoch ?? ''}`
    if (fittedSavedMapRef.current === fitKey) return
    fittedSavedMapRef.current = fitKey
    if (!poseAvailable || mapFloors.length >= 2) {
      if (mapFloors.length >= 2 && !hasGoal) setFollowRobot(false)
      const raf = requestAnimationFrame(() => scene3DRef.current?.fitMap())
      return () => cancelAnimationFrame(raf)
    }
  }, [showSavedMapInScene, savedMapForScene, poseAvailable, mapFloors.length, hasGoal])

  useEffect(() => {
    if (!showSavedMapInScene || !activeMapName || !sseState.connected) return
    if (!observe && mapListStatus === 'loading' && activeMapContentEpoch == null) return
    let cancelled = false
    const abort = new AbortController()
    void fetchMapSceneAssets(activeMapName, abort.signal)
      .then(assets => {
        if (cancelled) return
        setSceneAssets(assets)
        const mapKey = `${activeMapName}:${activeMapContentEpoch ?? ''}`
        if (sceneAssetsInitMapRef.current === mapKey) return
        sceneAssetsInitMapRef.current = mapKey
        setLayers(prev => ({ ...prev, splatScene: false, structuralMesh: false, cloud: true }))
      })
      .catch(() => { if (!cancelled) setSceneAssets(null) })
    return () => { cancelled = true; abort.abort() }
  }, [activeMapName, activeMapContentEpoch, mapListStatus, observe, showSavedMapInScene, sseState.connected])

  useEffect(() => {
    // Only track chunk focus when chunk streaming is actually active; avoids restarting full-PCD loads on robot motion.
    if (!showSavedMapInScene || !poseAvailable || requiredSavedMapLod === 'full' || savedMapCloud?.chunked !== true) return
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
    const chunkFocus = savedMapCloud?.chunked === true ? savedMapChunkFocus : null
    const needsChunkRefresh = requiredSavedMapLod !== 'full' && savedMapCloud?.chunked === true
      && shouldRefreshMapChunks(savedMapCloud.chunkCenter, chunkFocus, savedMapCloud.chunkSizeM ?? undefined)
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
        streamChunks: false, focus: chunkFocus, signal: abort.signal,
      })
        .then(savedMap => {
          if (!cancelled) {
            savedMapEpochRefreshRef.current = null
            setSavedMapCloud(savedMap)
            setSavedMapLoadError(null)
          }
        })
        .catch((error: unknown) => {
          if (!cancelled && !abort.signal.aborted) {
            setSavedMapLoadError(error instanceof Error ? error.message : String(error))
            if (error instanceof MapPreviewError && error.code === 'epoch_mismatch') {
              const epochKey = `${activeMapName}:${targetContentEpoch ?? ''}`
              if (!observe && savedMapEpochRefreshRef.current !== epochKey) {
                savedMapEpochRefreshRef.current = epochKey
                api.invalidateCoalesced('mapList')
                void loadMaps()
              }
              return
            }
            if (
              error instanceof MapPreviewError
              && error.status != null
              && error.status >= 400
              && error.status < 500
              && error.status !== 408
              && error.status !== 429
            ) {
              return
            }
            retryTimer = setTimeout(loadSavedMap, 1500)
          }
        })
    }
    loadSavedMap()
    return () => { cancelled = true; activeAbort?.abort(); if (retryTimer !== null) clearTimeout(retryTimer) }
  }, [activeMapContentEpoch, activeMapName, cloud.epoch, cloud.frameId, loadMaps, mapListStatus, observe, requiredSavedMapLod, savedMapChunkFocus, savedMapCloud, savedMapFlat, showSavedMapInScene, session?.product_session_id, sseState.connected])

  const handleRouteDraftPoint = useCallback((x: number, y: number, selectedZ?: number, mode: GoalPickMode = 'plane') => {
    const z = sceneGoalHeight(undefined, selectedZ, mode, navigationSupportHeight)
    if (z === null) { showToast(mode === 'surface' ? '等待支撑高度' : '等待定位高度', 'error'); return }
    if (waypointMissionActive) {
      if (routeActionPending || !sseState.connected) return
      setRouteActionPending('append')
      setRouteTaskError(null)
      void api.appendWaypointMission([{
        x, y, z,
        acceptance_radius_m: goal.goalAcceptanceRadius,
        pass_through: false,
      }])
        .then(res => {
          if (!res.accepted) throw new Error(res.reason || '追点未受理')
          if (res.mission) setWaypointMissionOverride(res.mission)
          setRouteDraft(current => appendAdhocRouteDraftPoint(current, routeDraftIdentity, { x, y, z }))
          showToast('已追加目标点', 'success')
        })
        .catch((error: unknown) => {
          const msg = api.formatCommandError(error, '追点失败')
          setRouteTaskError(msg)
          showToast(msg, 'error')
        })
        .finally(() => setRouteActionPending(null))
      return
    }
    if (routeDraftLocked) return
    setRouteDraft(current => appendAdhocRouteDraftPoint(current, routeDraftIdentity, { x, y, z }))
    setSavedDraftRoute(null); setRouteStartIntent(null); setRouteTaskError(null); setFollowRobot(false)
  }, [
    waypointMissionActive,
    routeActionPending,
    sseState.connected,
    goal.goalAcceptanceRadius,
    routeDraftLocked,
    routeDraftIdentity,
    showToast,
    navigationSupportHeight,
  ])

  const handleOptimizeRouteOrder = useCallback(() => {
    if (routeDraftLocked || routeDraft.points.length < 3) return
    const closedLoop = routeLoopMode === 'loop' || routeLoopMode === 'return_home'
    setRouteDraft(current => optimizeRouteDraftOrder(
      current,
      poseAvailable ? { x: robotX, y: robotY, z: robotZ } : null,
      closedLoop,
    ))
    setSavedDraftRoute(null)
    setRouteStartIntent(null)
    setRouteTaskError(null)
  }, [routeDraftLocked, routeDraft.points.length, routeLoopMode, poseAvailable, robotX, robotY, robotZ])

  const editRouteDraft = useCallback((edit: (draft: RouteDraft) => RouteDraft) => {
    if (routeDraftLocked) return
    setRouteDraft(edit); setSavedDraftRoute(null); setRouteStartIntent(null); setRouteTaskError(null)
  }, [routeDraftLocked])

  const saveRouteRequest = useCallback(async (requestPayload: InspectionRouteRequest) => {
    const saved = await api.saveInspectionRoute(requestPayload)
    const savedDraft = routeDraftFromSaved(saved.route)
    const savedMode = normalizeRouteLoopMode(saved.route.loop_mode ?? routeLoopMode, saved.route.loop_count ?? routeLoopCount)
    const savedLoop = normalizeRouteLoopCount(saved.route.loop_count ?? routeLoopCount, savedMode)
    const savedPolicy: WaypointFailurePolicy = saved.route.failure_policy === 'skip' || saved.route.failure_policy === 'retry'
      ? saved.route.failure_policy
      : routeFailurePolicy
    const signature = routeDraftSignature(savedDraft, goal.goalAcceptanceRadius, normalizedRouteName, savedLoop, savedMode, savedPolicy)
    setRouteDraft(savedDraft)
    setRouteLoopMode(savedMode)
    setRouteLoopCount(savedLoop)
    setRouteFailurePolicy(savedPolicy)
    setSavedDraftRoute({ signature, id: saved.route.id, revision: saved.route.revision ?? 1 })
    setRouteStartIntent(current => current?.signature === currentRouteSignature ? { ...current, signature } : current)
    onRouteSaved?.(saved.route)
    return saved
  }, [goal.goalAcceptanceRadius, normalizedRouteName, routeLoopMode, routeLoopCount, routeFailurePolicy, currentRouteSignature, onRouteSaved])

  const saveRouteDraft = useCallback(async () => {
    if (routeDraftLocked || routeDraftSaved || !routeDraft.identity || routeDraft.points.length < 2) return
    const intent = ensureRouteStartIntent(routeStartIntent, currentRouteSignature,
      () => api.makeRequestId('inspection_start'), () => `scene-${Date.now().toString(36)}`)
    setRouteStartIntent(intent); setRouteActionPending('save'); setRouteTaskError(null)
    try {
      await saveRouteRequest(buildInspectionRouteRequest(routeDraft, {
        id: intent.routeId,
        name: normalizedRouteName,
        tolerance: goal.goalAcceptanceRadius,
        loopMode: routeLoopMode,
        loopCount: routeLoopCount,
        failurePolicy: routeFailurePolicy,
      }))
      showToast('路线已保存', 'success')
    } catch (error: unknown) { setRouteTaskError(api.formatCommandError(error, '保存路线失败')) }
    finally { setRouteActionPending(null) }
  }, [routeDraftLocked, routeDraftSaved, routeDraft, routeStartIntent, currentRouteSignature, saveRouteRequest, normalizedRouteName, goal.goalAcceptanceRadius, routeLoopMode, routeLoopCount, routeFailurePolicy, showToast])

  const startRouteDraft = useCallback(async () => {
    if (routeActionPending || routeMissionOpen) return
    const items = buildWaypointMissionItems(routeDraft.points, goal.goalAcceptanceRadius)
    if (items.length === 0) { setRouteTaskError('至少需要一个点位'); return }
    setRouteActionPending('start'); setRouteTaskError(null)
    try {
      const receipt = await api.startWaypointMission({
        waypoints: items,
        loop_mode: routeLoopMode,
        loop_count: routeLoopMode === 'loop' || routeLoopMode === 'ping_pong' ? routeLoopCount : 1,
        failure_policy: routeFailurePolicy,
        max_retries: routeFailurePolicy === 'retry' ? 2 : 0,
      })
      if (!receipt.accepted) throw new Error(receipt.reason || '任务未被接受')
      if (receipt.mission) setWaypointMissionOverride(receipt.mission)
      setRouteStartIntent(null)
      setFollowRobot(true)
      showToast('多点导航已开始', 'success')
    } catch (error: unknown) { setRouteTaskError(api.formatCommandError(error, '开始导航失败')) }
    finally { setRouteActionPending(null) }
  }, [
    goal.goalAcceptanceRadius,
    routeActionPending,
    routeDraft.points,
    routeMissionOpen,
    routeLoopMode,
    routeLoopCount,
    routeFailurePolicy,
    showToast,
  ])

  const runWaypointMissionAction = useCallback(async (action: 'pause' | 'resume' | 'cancel' | 'skip') => {
    if (!waypointMissionActive || routeActionPending || !sseState.connected) return
    setRouteActionPending(action); setRouteTaskError(null)
    try {
      const receipt = action === 'pause' ? await api.pauseWaypointMission()
        : action === 'resume' ? await api.resumeWaypointMission()
          : action === 'skip' ? await api.skipWaypointMission()
            : await api.cancelWaypointMission()
      if (!receipt.accepted) throw new Error(receipt.reason || '操作未被接受')
      if (receipt.mission) setWaypointMissionOverride(receipt.mission)
      const label = action === 'pause' ? '已暂停'
        : action === 'resume' ? '已恢复'
          : action === 'skip' ? '已跳过当前点' : '已取消导航'
      showToast(label, 'success')
    } catch (error: unknown) { setRouteTaskError(api.formatCommandError(error, '操作失败')) }
    finally { setRouteActionPending(null) }
  }, [waypointMissionActive, routeActionPending, sseState.connected, showToast])

  const handleJumpWaypoint = useCallback(async (index: number) => {
    if (!waypointMissionActive || routeActionPending || !sseState.connected) return
    setRouteActionPending('skip'); setRouteTaskError(null)
    try {
      const receipt = await api.jumpWaypointMission(index)
      if (!receipt.accepted) throw new Error(receipt.reason || '切换未被接受')
      if (receipt.mission) setWaypointMissionOverride(receipt.mission)
      showToast(`前往第 ${index + 1} 点`, 'success')
    } catch (error: unknown) { setRouteTaskError(api.formatCommandError(error, '切换点位失败')) }
    finally { setRouteActionPending(null) }
  }, [waypointMissionActive, routeActionPending, sseState.connected, showToast])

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

  const handleSceneRelocalize = useCallback(async (x: number, y: number, z?: number, mode: GoalPickMode = 'plane') => {
    if (quickRelocPending) return
    if (!savedMapRelocalizeSupported) { showToast(relocalizeUnavailableMessage, 'error'); return }
    const mapName = activeMapRelocalizationTarget(session, sseState.mode)
    if (!mapName) { showToast('请先加载地图', 'error'); return }
    const pickedBodyZ = typeof z === 'number' && Number.isFinite(z)
      ? (mode === 'surface' ? z + navigationSupportHeight : z)
      : undefined
    // When manual localization drawer is open (without quick-reloc mode), populate the form instead of firing silently.
    if (workspaceTool === 'localization' && drawerOpen && !quickRelocPick) {
      setPickedRelocPoint({ x, y, z: pickedBodyZ, nonce: Date.now() })
      showToast(`已填入重定位点 (${x.toFixed(2)}, ${y.toFixed(2)})`, 'info')
      return
    }
    const seed = sceneRelocalizationSeed(x, y, mapOdom, pickedBodyZ)
    if (!seed) {
      setPickedRelocPoint({ x, y, z: pickedBodyZ, nonce: Date.now() })
      setWorkspaceTool('localization')
      setDrawerOpen(true)
      setQuickRelocPick(false)
      showToast('请确认航向', 'info')
      return
    }
    setQuickRelocPending(true)
    showToast(`重定位中… (${x.toFixed(2)}, ${y.toFixed(2)})`, 'info')
    try {
      const res = await api.relocalize(mapName, seed.x, seed.y, seed.yaw, seed.z)
      setQuickRelocPick(false)
      showToast(res.message || '重定位已受理', 'success')
    } catch (e: unknown) { showToast(`重定位: ${e instanceof Error ? e.message : String(e)}`, 'error') }
    finally { setQuickRelocPending(false) }
  }, [drawerOpen, mapOdom, navigationSupportHeight, quickRelocPending, quickRelocPick, relocalizeUnavailableMessage, savedMapRelocalizeSupported, session, showToast, sseState.mode, workspaceTool])

  const handleQuickGlobalRelocalize = useCallback(async () => {
    if (quickRelocPending) return
    if (!savedMapRelocalizeSupported) { showToast(relocalizeUnavailableMessage, 'error'); return }
    const mapName = activeMapRelocalizationTarget(session, sseState.mode)
    if (!mapName) { showToast('请先加载地图', 'error'); return }
    setQuickRelocPending(true)
    try {
      const res = await api.globalRelocalize(mapName)
      showToast(res.message || (res.ok ? '自动重定位已受理' : '重定位被拒绝'), res.ok ? 'success' : 'error')
    } catch (e: unknown) {
      showToast(`重定位失败：${e instanceof Error ? e.message : String(e)}`, 'error')
    } finally { setQuickRelocPending(false) }
  }, [quickRelocPending, savedMapRelocalizeSupported, relocalizeUnavailableMessage, session, sseState.mode, showToast])

  const handleToggleRouteMode = useCallback(() => {
    setNavigationSelectionMode(current => {
      if (current === 'route') return 'single'
      clearPendingGoal()
      setQuickRelocPick(false)
      return 'route'
    })
  }, [clearPendingGoal])

  const handleLoadSavedRoute = useCallback((route: InspectionRoute) => {
    const loaded = routeDraftFromSaved(route)
    const mode = normalizeRouteLoopMode(route.loop_mode, route.loop_count)
    const loop = normalizeRouteLoopCount(route.loop_count, mode)
    const policy: WaypointFailurePolicy = route.failure_policy === 'skip' || route.failure_policy === 'retry'
      ? route.failure_policy
      : 'stop'
    const name = route.name || '连续点路线'
    const sameMap = Boolean(routeDraftIdentity && (!route.map_id || route.map_id === routeDraftIdentity.mapId))
    const epochMismatch = Boolean(sameMap && routeDraftIdentity && !sameRouteDraftIdentity(loaded.identity, routeDraftIdentity))
    const draft = epochMismatch && routeDraftIdentity
      ? { ...loaded, identity: routeDraftIdentity }
      : loaded
    setRouteDraft(draft)
    setRouteName(name)
    setRouteLoopMode(mode)
    setRouteLoopCount(loop)
    setRouteFailurePolicy(policy)
    setSavedDraftRoute(epochMismatch ? null : {
      signature: routeDraftSignature(draft, goal.goalAcceptanceRadius, name, loop, mode, policy),
      id: route.id,
      revision: route.revision ?? 1,
    })
    setRouteStartIntent(null)
    setRouteTaskError(null)
    if (epochMismatch) showToast('地图已更新，请核对点位', 'info')
  }, [goal.goalAcceptanceRadius, routeDraftIdentity, showToast])

  const handleRecenterRobot = useCallback(() => {
    setFollowRobot(true)
    setCameraViewMode('orbit')
    setIsTopView(false)
    scene3DRef.current?.resetCamera()
  }, [])

  const handleToggleTopView = useCallback(() => {
    setCameraViewMode('orbit')
    setIsTopView(prev => {
      const next = !prev
      if (next) scene3DRef.current?.topView()
      else scene3DRef.current?.resetCamera()
      return next
    })
  }, [])

  const handleFitMap = useCallback(() => {
    setFollowRobot(false)
    setCameraViewMode('orbit')
    setIsTopView(false)
    scene3DRef.current?.fitMap()
  }, [])

  const handleStopActiveGoal = useCallback(() => {
    void api.cancelNavigation('hud_stop').then(
      res => showToast(api.formatCommandAck(res, '停止导航请求'), res.ok ? 'info' : 'error'),
      (err: unknown) => showToast(api.formatCommandError(err, '停止失败'), 'error'),
    )
  }, [showToast])

  const activeGoalFloorLabel = useMemo(() => {
    if (!hasGoal || path.length === 0 || mapFloors.length < 2) return null
    const endPt = path[path.length - 1]
    if (typeof endPt.z !== 'number' || !Number.isFinite(endPt.z)) return null
    const shift = trajectoryZShift(path, robotModel, poseAvailable, robotX, robotY, robotZ)
    return matchFloorLabel(endPt.z + shift, mapFloors, 0)
  }, [hasGoal, mapFloors, path, poseAvailable, robotModel, robotX, robotY, robotZ])

  const explorationStatusLabel = useMemo(() => {
    if (!isExplorationSession) return null
    const state = sseState.exploring?.state?.trim().toLowerCase() ?? ''
    if (state === 'completed') return '探索完成'
    if (state === 'failed') return '探索失败'
    if (state === 'cancelled') return '探索已停'
    if (state === 'paused') return '探索暂停'
    if (state === 'admitted') return '启动探索'
    const mapBased = exploreRoute === 'map' || Boolean(activeMapName)
    if (state === 'running' || sseState.exploring?.active) return mapBased ? '地图探索中' : '自主探索中'
    return mapBased ? '地图探索' : '自主探索'
  }, [activeMapName, exploreRoute, isExplorationSession, sseState.exploring?.active, sseState.exploring?.state])

  const handleZoomIn = useCallback(() => { scene3DRef.current?.zoomIn() }, [])
  const handleZoomOut = useCallback(() => { scene3DRef.current?.zoomOut() }, [])

  const handleDeleteSavedRoute = useCallback(async (route: InspectionRoute) => {
    try {
      await api.deleteInspectionRoute(route.id, route.map_id ?? activeMapName)
      setSavedRoutes(prev => prev.filter(item => item.id !== route.id))
      if (routeDraft.source?.id === route.id) {
        setRouteDraft(EMPTY_ROUTE_DRAFT)
        setSavedDraftRoute(null)
        setRouteStartIntent(null)
        setRouteName('连续点路线')
      }
      showToast(`已删除路线「${route.name || route.id}」`, 'success')
    } catch (error: unknown) {
      showToast(api.formatCommandError(error, '删除路线失败'), 'error')
    }
  }, [activeMapName, routeDraft.source?.id, showToast])

  const handleFocusRoutePoint = useCallback((x: number, y: number, z: number) => {
    setFollowRobot(false)
    if (cloudHeightMode === 'fixed' && (
      (cloudMinZ !== null && z - navigationSupportHeight < cloudMinZ)
      || (cloudMaxZ !== null && z - navigationSupportHeight > cloudMaxZ)
    )) {
      const targetFloor = mapFloors.find(floor => {
        const surfaceZ = z - navigationSupportHeight
        return Math.abs(surfaceZ - floor.z) < 0.65
      })
      handleSelectFloor(targetFloor ?? null)
    }
    scene3DRef.current?.focusPoint(x, y, z - navigationSupportHeight)
  }, [cloudHeightMode, cloudMaxZ, cloudMinZ, handleSelectFloor, mapFloors, navigationSupportHeight])

  useEffect(() => {
    const onKeyDown = (event: KeyboardEvent) => {
      if (event.defaultPrevented) return
      const key = event.key.toLowerCase()
      if ((event.ctrlKey || event.metaKey) && !event.altKey && key === 'k') {
        event.preventDefault()
        setCommandPaletteOpen(open => !open)
        return
      }
      if (event.ctrlKey || event.metaKey || event.altKey) return
      const target = event.target as HTMLElement | null
      if (target && (['INPUT', 'TEXTAREA', 'SELECT'].includes(target.tagName) || target.isContentEditable)) return
      if (document.querySelector('dialog[open], [role="dialog"][aria-modal="true"]')) return
      if (key === 'escape' && rulerMode) {
        event.preventDefault()
        setRulerMode(false)
        setRulerPoints([])
      } else if (key === 'r') {
        event.preventDefault()
        handleRecenterRobot()
      } else if (key === 't') {
        event.preventDefault()
        handleToggleTopView()
      } else if (key === 'f') {
        event.preventDefault()
        handleFitMap()
      } else if (key === 'v') {
        event.preventDefault()
        handleToggleChaseCam()
      } else if (key === 'e' && mapFloors.length >= 2) {
        event.preventDefault()
        handleToggleExplodedView()
      } else if (key === 'm') {
        event.preventDefault()
        handleToggleRuler()
      }
    }
    window.addEventListener('keydown', onKeyDown)
    return () => window.removeEventListener('keydown', onKeyDown)
  }, [handleRecenterRobot, handleToggleTopView, handleFitMap, handleToggleChaseCam, handleToggleExplodedView, handleToggleRuler, mapFloors.length, rulerMode])

  const paletteCommands = useMemo<PaletteCommand[]>(() => {
    const cmds: PaletteCommand[] = []
    if (mapFloors.length >= 2) {
      cmds.push({
        id: 'explode-floors',
        group: '楼层',
        label: explodedView ? '合拢楼层' : '建筑分层展开',
        keywords: 'explode floor 3d 展开 合拢',
        shortcut: 'E',
        active: explodedView,
        icon: <Layers size={14} />,
        onSelect: handleToggleExplodedView,
      })
      cmds.push({
        id: 'floor-all',
        group: '楼层',
        label: '显示全部楼层',
        keywords: 'all floors 全层',
        active: activeFloorIndex === null && !explodedView,
        onSelect: () => handleSelectFloor(null),
      })
      for (const floor of [...mapFloors].reverse()) {
        cmds.push({
          id: `floor-${floor.index}`,
          group: '楼层',
          label: `切换到 ${floor.label}`,
          keywords: `${floor.label} floor 楼层`,
          active: activeFloorIndex === floor.index && !explodedView,
          onSelect: () => handleSelectFloor(floor),
        })
      }
    }
    cmds.push(
      {
        id: 'cam-chase',
        group: '视角',
        label: cameraViewMode === 'chase' ? '退出跟随视角' : '开启跟随视角',
        keywords: 'chase fsd follow 追尾 跟随',
        shortcut: 'V',
        active: cameraViewMode === 'chase',
        icon: <Video size={14} />,
        onSelect: handleToggleChaseCam,
      },
      {
        id: 'cam-recenter',
        group: '视角',
        label: '居中跟随机器人',
        keywords: 'recenter robot 居中 跟随',
        shortcut: 'R',
        active: followRobot && cameraViewMode !== 'chase',
        icon: <Crosshair size={14} />,
        onSelect: handleRecenterRobot,
      },
      {
        id: 'cam-top',
        group: '视角',
        label: isTopView ? '恢复透视视角' : '切换俯视视角',
        keywords: 'top view 俯视',
        shortcut: 'T',
        active: isTopView,
        onSelect: handleToggleTopView,
      },
      {
        id: 'cam-fit',
        group: '视角',
        label: '缩放查看全图',
        keywords: 'fit map 全图',
        shortcut: 'F',
        onSelect: handleFitMap,
      },
      {
        id: 'tool-ruler',
        group: '工具',
        label: rulerMode ? '结束三维测距' : '开启三维测距',
        keywords: 'ruler measure distance slope 测距 坡度',
        shortcut: 'M',
        active: rulerMode,
        icon: <Ruler size={14} />,
        onSelect: handleToggleRuler,
      },
      {
        id: 'visual-edl',
        group: '渲染',
        label: edlEnabled ? '关闭立体轮廓增强' : '开启立体轮廓增强',
        keywords: 'edl shading outline 轮廓 立体',
        active: edlEnabled,
        onSelect: () => setEdlEnabled(v => !v),
      },
      {
        id: 'color-structure',
        group: '渲染',
        label: '切换建筑结构配色',
        keywords: 'structure palette 结构 建筑',
        active: cloudColorMode === 'structure',
        onSelect: () => setCloudColorMode('structure'),
      },
      {
        id: 'color-height',
        group: '渲染',
        label: '切换高度色阶配色',
        keywords: 'height rainbow 高度',
        active: cloudColorMode === 'height',
        onSelect: () => setCloudColorMode('height'),
      },
      {
        id: 'open-layers',
        group: '面板',
        label: '打开图层设置',
        keywords: 'layers 图层',
        onSelect: () => { setDrawerOpen(false); setInspectorOpen(true) },
      },
      {
        id: 'open-maps',
        group: '面板',
        label: '打开地图管理',
        keywords: 'maps 地图',
        onSelect: () => openWorkspaceTool('maps'),
      },
      {
        id: 'open-locations',
        group: '面板',
        label: '打开常用位置',
        keywords: 'locations 位置',
        onSelect: () => openWorkspaceTool('locations'),
      },
    )
    if (modeCaps.canRelocalize && !observe) {
      cmds.push({
        id: 'open-reloc',
        group: '定位',
        label: '打开手动重定位',
        keywords: 'relocalize 定位 重定位',
        onSelect: () => openWorkspaceTool('localization'),
      })
    }
    return cmds
  }, [
    activeFloorIndex, cameraViewMode, cloudColorMode, edlEnabled, explodedView, followRobot,
    handleFitMap, handleRecenterRobot, handleSelectFloor, handleToggleChaseCam,
    handleToggleExplodedView, handleToggleRuler, handleToggleTopView, isTopView, mapFloors,
    modeCaps.canRelocalize, observe, openWorkspaceTool, rulerMode,
  ])

  const handleClearTrail = useCallback(() => {
    trailBufferRef.current = { key: trailKey, points: [] }
    setTrailState({ key: trailKey, points: [] })
    try { if (trailKey) sessionStorage.removeItem(trailKey) } catch { /* ignore */ }
  }, [trailKey])

  const confirmSaveMap = async (name: string, existing?: api.SaveMapResult & { operation_id: string }) => {
    if (!existing && saveSubmittingRef.current) return
    const initiatingSession = savePreviewSession.current
    setSaveModalOpen(false)
    if (!existing && saveBlockedReason) { showToast(saveBlockedReason, 'error'); return }
    saveWaitAbortRef.current?.abort()
    const waitAbort = new AbortController()
    saveWaitAbortRef.current = waitAbort
    if (!existing) saveSubmittingRef.current = true
    openWorkspaceTool('maps')
    const createdMs = existing?.operation?.created_at_ns ? existing.operation.created_at_ns / 1e6 : 0
    saveStartedAt.current = createdMs > 0 ? createdMs : Date.now()
    const updateProgress = (result?: api.SaveMapResult) => {
      const now = Date.now()
      setSaveTiming({ elapsedMs: mapSaveElapsedMs(result, now - saveStartedAt.current), observedAt: now })
      setSaveClock(now); setSaveProgress(mapSaveProgressValue(result))
    }
    updateProgress(existing)
    setSaveStatus({
      name,
      state: 'saving',
      phase: existing?.operation?.phase ?? undefined,
      detail: existing ? formatMapSaveProgress(existing) : '提交保存…',
    })
    try {
      const admission = existing ?? await api.saveMap(name, autoProcess)
      saveSubmittingRef.current = false
      const opId = admission.operation_id ?? admission.operation?.operation_id ?? null
      activeSaveOpRef.current = opId
      const outcome = await api.waitForMapSaveOperation(admission, {
        until: !existing && !autoProcess ? 'source' : 'ready',
        pollIntervalMs: 400,
        signal: waitAbort.signal,
        onProgress: progress => {
          updateProgress(progress)
          setSaveStatus({
            name,
            state: 'saving',
            phase: progress.operation?.phase ?? undefined,
            detail: formatMapSaveProgress(progress),
          })
        },
      })
      if (waitAbort.signal.aborted) return
      if (outcome.state === 'pending') { setSaveStatus(pendingMapSaveStatus(outcome.result, outcome.reason)); return }
      if (opId) handledSaveOpsRef.current.add(opId)
      if (outcome.state === 'source_saved') {
        updateProgress(outcome.result); setSaveStatus(archivedMapStatus(outcome.result))
        showToast(`点云已保存 ${outcome.result.name}`, 'success'); return
      }
      updateProgress(outcome.result); setSaveStatus(savedMapStatus(outcome.result))
      showToast(`已保存: ${outcome.result.name}`, 'success')
      if (outcome.result.warnings?.length) showToast(outcome.result.warnings.join('；'), 'info')
      if (initiatingSession !== null && savePreviewSession.current === initiatingSession) void loadMaps()
    } catch (e: unknown) {
      if (waitAbort.signal.aborted || (e instanceof DOMException && e.name === 'AbortError')) return
      updateProgress(e instanceof api.MapSaveError ? e.result : undefined)
      setSaveStatus(failedMapSaveStatus(name, e))
      showToast(`保存失败：${e instanceof Error ? e.message : String(e)}`, 'error')
    } finally {
      saveSubmittingRef.current = false
      if (saveWaitAbortRef.current === waitAbort) {
        saveWaitAbortRef.current = null
        activeSaveOpRef.current = null
      }
    }
  }

  const mapSaves = useMapSaves({
    refreshKey: `${session?.product_session_id ?? ''}:${saveStatus?.state ?? ''}`,
    currentOperationId: saveStatus && 'operation' in saveStatus ? saveStatus.operation?.operation_id : undefined,
    onContinue: result => void confirmSaveMap(result.name, result),
    onComplete: result => {
      if (handledSaveOpsRef.current.has(result.operation_id) || activeSaveOpRef.current === result.operation_id) return
      handledSaveOpsRef.current.add(result.operation_id)
      setSaveStatus(savedMapStatus(result))
      showToast(`已保存: ${result.name}`, 'success')
      void loadMaps()
    },
  })

  const handleDeleteMap = async () => {
    if (!deleteTarget) return
    const name = deleteTarget; setDeleteTarget(null)
    try {
      await api.deleteMap(name); showToast(`已删除: ${name}`, 'success'); void loadMaps()
      if (savedMapFlat !== undefined && (name === activeMapName || name === savedMapCloud?.mapName)) {
        setSavedMapCloud(undefined)
      }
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
    setLayers(prev => ({ ...prev, [key]: !prev[key] }))
  }, [])

  useEffect(() => {
    onElevationSubscriptionChange?.(layers.elevation)
  }, [layers.elevation, onElevationSubscriptionChange])

  useEffect(() => () => {
    onElevationSubscriptionChange?.(false)
  }, [onElevationSubscriptionChange])

  // Stable layers object so React.memo(Scene3D) skips redundant reconciliations.
  const scene3DLayers = useMemo<Scene3DLayers>(() => ({
    ...layers,
    cloud: layers.cloud && !showSavedMapInScene && !showMappingObservation,
  }), [layers, showSavedMapInScene, showMappingObservation])

  const handleGoalHeadingComplete = useCallback(() => setGoalHeadingEditing(false), [setGoalHeadingEditing])
  const handleFocusPendingGoal = useCallback(() => {
    if (!goal.pendingGoal) return
    setFollowRobot(false)
    const focusZ = typeof goal.pendingGoal.z === 'number' && Number.isFinite(goal.pendingGoal.z)
      ? goal.pendingGoal.z - navigationSupportHeight
      : 0
    scene3DRef.current?.focusPoint(goal.pendingGoal.x, goal.pendingGoal.y, focusZ)
  }, [goal.pendingGoal, navigationSupportHeight])
  const handleToggleTeleop = useCallback(() => { setDrawerOpen(false); setTeleopMode(v => !v) }, [])
  const handleToggleCamera = useCallback(() => { setCameraExpanded(false); setCameraPreference(v => !v) }, [])
  const handleToggleLayers = useCallback(() => {
    if (inspectorOpen && !drawerOpen) setInspectorOpen(false)
    else { setInspectorOpen(true); setDrawerOpen(false); setCameraExpanded(false) }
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

  useEffect(() => {
    if (!contextMenu) return
    const close = () => setContextMenu(null)
    const onPointerDown = (event: PointerEvent) => {
      if (contextMenuRef.current?.contains(event.target as Node)) return
      close()
    }
    const onKey = (event: KeyboardEvent) => {
      if (event.key !== 'Escape') return
      event.preventDefault()
      event.stopPropagation()
      close()
    }
    window.addEventListener('pointerdown', onPointerDown, true)
    window.addEventListener('keydown', onKey, true)
    return () => {
      window.removeEventListener('pointerdown', onPointerDown, true)
      window.removeEventListener('keydown', onKey, true)
    }
  }, [contextMenu])

  const handleHudOpenSavedMap = useCallback(() => onOpenSavedMap(null), [onOpenSavedMap])
  const handleHudOpenSaveModal = useCallback(() => {
    setAutoProcess(true)
    setTeleopMode(false)
    setSaveModalOpen(true)
  }, [])
  const handleHudGlobalRelocalize = useCallback(() => { void handleQuickGlobalRelocalize() }, [handleQuickGlobalRelocalize])
  const handleHudToggleQuickReloc = useCallback(() => {
    setQuickRelocPick(value => {
      if (!value) setNavigationSelectionMode('single')
      return !value
    })
  }, [])
  const handleHudOpenLocalizationDrawer = useCallback(() => openWorkspaceTool('localization'), [openWorkspaceTool])
  const handleHudOpenLocationsDrawer = useCallback(() => openWorkspaceTool('locations'), [openWorkspaceTool])
  const handleToggleSavedMapVisibility = useCallback(() => {
    setLayers(prev => ({ ...prev, cloud: !prev.cloud }))
  }, [])

  const egoCausalStatus = useMemo<EgoCausalStatus | null>(() => {
    if (sseState.safetyState?.estop) return EGO_CAUSAL_ESTOP
    if (missionState === 'PAUSED') return EGO_CAUSAL_PAUSED
    if (missionState === 'RECOVERING') return EGO_CAUSAL_RECOVERING
    if (waitingForRoute) return EGO_CAUSAL_REPLANNING
    if (hasGoal && mapOdom) {
      const linear = Math.abs(mapOdom.vx ?? 0)
      const angular = Math.abs(typeof odom?.wz === 'number' ? odom.wz : 0)
      if (angular > 0.45 && linear < 0.12) return EGO_CAUSAL_TURNING
      if (linear > 0.03 && linear < 0.45) return EGO_CAUSAL_SLOWING
    }
    return null
  }, [sseState.safetyState?.estop, missionState, waitingForRoute, hasGoal, mapOdom, odom?.wz])

  const canScenePick = (modeCaps.canPickSingleGoal || modeCaps.canDirectExplore) && !quickRelocPick && !goal.directedExplorationBusy
  const canContextNavigate = (modeCaps.canPickSingleGoal || modeCaps.canDirectExplore) && !observe && !goal.goalSendPending && !goal.directedExplorationBusy
  const canContextAddRoute = modeCaps.canUseRoutes && !observe && (!routeDraftLocked || waypointMissionActive)
  const canContextRelocalize = modeCaps.canRelocalize && !observe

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
              pickedRelocPoint={pickedRelocPoint}
              onPickedRelocPointConsumed={clearPickedRelocPoint}
              requiredSavedMapLod={requiredSavedMapLod}
              savedMapChunkFocus={savedMapChunkFocus}
              locale={locale}
              showToast={showToast}
              onClose={() => setDrawerOpen(false)}
              onClearSavedMap={handleToggleSavedMapVisibility}
              onSelectTool={tool => setWorkspaceTool(tool)}
              onLoadMaps={loadMaps}
              onContinueSave={(name, existing) => void confirmSaveMap(name, existing)}
              onDismissSaveStatus={() => setSaveStatus(null)}
              onNavigateMap={onNavigateMap}
              productSwitchAllowed={productSwitchAllowed}
              productSwitchReason={productSwitchReason}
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
              const target = event.target as Node
              const openMenus = [...document.querySelectorAll<HTMLDetailsElement>('details[name="lingtu-menu"][open]')]
                .filter(menu => !menu.contains(target))
              const overlay = typeof document.querySelector === 'function'
                ? document.querySelector('[data-loc-popover="true"], [role="menu"][aria-label="场景快捷操作"]')
                : null
              const dismissOverlay = openMenus.length > 0 || Boolean(overlay && !overlay.contains(target))
              dismissOnlyCanvasClick.current = dismissOverlay
              openMenus.forEach(menu => { menu.open = false })
              if (dismissOverlay) { event.preventDefault(); event.stopPropagation() }
            }}
            onMouseUpCapture={event => {
              if (!dismissOnlyCanvasClick.current) return
              dismissOnlyCanvasClick.current = false
              event.preventDefault(); event.stopPropagation()
            }}>

            <SceneHud
              teleopDock={!observe && supportsWebTeleop(currentProduct) && teleopMode && !drawerOpen ? (
                <div className={styles.canvasTeleopDock}>
                  <Suspense fallback={null}>
                    <TeleopPanel key={currentProduct} sseState={sseState} showToast={showToast} onExit={() => setTeleopMode(false)} />
                  </Suspense>
                </div>
              ) : null}
              observe={observe}
              isMappingWorkspace={isMappingWorkspace}
              isMappingSession={isMappingSession}
              mapEditing={false}
              stairEditing={false}
              drawerOpen={drawerOpen}
              inspectorOpen={inspectorOpen}
              teleopMode={teleopMode}
              routeMode={navigationSelectionMode === 'route'}
              followRobot={followRobot}
              isTopView={isTopView}
              quickRelocPick={quickRelocPick}
              quickRelocPending={quickRelocPending}
              savedMapRelocalizeSupported={savedMapRelocalizeSupported}
              currentProduct={currentProduct}
              productSwitchAllowed={productSwitchAllowed}
              productSwitchReason={productSwitchReason}
              mappingNotice={mappingNotice}
              activeMapName={activeMapName}
              poseLabel={poseLabel}
              robotStatus={sseState.robotStatus}
              selectedGoalDistance={goal.selectedGoalDistance}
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
              fallbackOdom={sseState.motionTelemetry ? null : odom}
              motionTelemetry={sseState.motionTelemetry}
              onStartMapping={onStartMapping}
              onToggleTeleop={handleToggleTeleop}
              onToggleRouteMode={handleToggleRouteMode}
              onToggleCamera={handleToggleCamera}
              onToggleLayers={handleToggleLayers}
              onCancelLayerDismiss={cancelLayerDismiss}
              onLeaveLayers={leaveLayers}
              canSaveLiveMap={canSaveLiveMap}
              canUseRoutes={modeCaps.canUseRoutes}
              canRelocalize={modeCaps.canRelocalize}
              teleopIsTakeover={modeCaps.teleopIsTakeover}
              canFollow={modeCaps.canFollow}
              followActive={followActive}
              followBusy={followBusy}
              onToggleFollow={onToggleFollow}
              saveActive={saveActive}
              saveBlockedReason={saveBlockedReason}
              onOpenSaveModal={handleHudOpenSaveModal}
              onOpenSavedMap={handleHudOpenSavedMap}
              onGlobalRelocalize={handleHudGlobalRelocalize}
              onToggleQuickReloc={handleHudToggleQuickReloc}
              onOpenLocalizationDrawer={handleHudOpenLocalizationDrawer}
              onOpenLocationsDrawer={handleHudOpenLocationsDrawer}
              onRecenterRobot={handleRecenterRobot}
              onToggleTopView={handleToggleTopView}
              onFitMap={handleFitMap}
              onZoomIn={handleZoomIn}
              onZoomOut={handleZoomOut}
              mapFloors={mapFloors}
              activeFloorIndex={activeFloorIndex}
              robotFloorIndex={robotFloorIndex}
              onSelectFloor={handleSelectFloor}
              explodedView={explodedView}
              onToggleExplodedView={handleToggleExplodedView}
              cameraViewMode={cameraViewMode}
              onToggleChaseCam={handleToggleChaseCam}
              rulerMode={rulerMode}
              rulerMetrics={rulerMetrics}
              rulerPointCount={rulerPoints.length}
              onToggleRuler={handleToggleRuler}
              onClearRuler={handleClearRuler}
              onOpenCommandPalette={() => setCommandPaletteOpen(true)}
              activeTask={hasGoal ? navigationView.task : undefined}
              activeGoalFloorLabel={activeGoalFloorLabel}
              onStopActiveGoal={handleStopActiveGoal}
              explorationStatusLabel={explorationStatusLabel}
              onStopExploration={onStopExploration}
              onAlertTarget={onAlertTarget}
              notificationBell={notificationBell}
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
                  onStateChange={handleCameraPipStateChange}
                />
              </Suspense>
            )}

            <Scene3D
              ref={scene3DRef}
              cloud={cloud}
              keyframeMapStream={keyframeMap.stream}
              keyframeMapActive={keyframeMap.active}
              scanCloud={alignedScanCloud}
              scanCloudStream={scanOverlayEnabled ? scanCloudStream : undefined}
              scanVisible={liveScanVisible}
              savedMapFlat={savedMapForScene?.points}
              savedMapFrameId={savedMapForScene?.frameId}
              savedMapEpoch={savedMapForScene?.epoch ?? (
                savedMapForScene && cloud.frameId != null
                  && cloud.frameId.replace(/^\/+/, '') === savedMapForScene.frameId.replace(/^\/+/, '')
                  ? cloud.epoch : null
              )}
              savedMapVisible={layers.cloud}
              sceneAssets={showSavedMapInScene ? sceneAssets : null}
              noGoRegions={showSavedMapInScene ? noGoState.map?.regions : undefined}
              glassBarriers={showSavedMapInScene ? glassState.map?.barriers : undefined}
              cloudColorRange={colorHeightRange}
              mapEdit={null}
              cloudMaxZ={cloudMaxZ}
              cloudMinZ={cloudMinZ}
              cloudHeightStyle={cloudHeightMode === 'follow' ? 'fade' : 'clip'}
              mappingObservation={mappingObservation}
              mappingObservationVisible={showMappingObservation}
              elevationState={elevationState}
              nativeTraversabilityState={nativeTraversabilityState}
              sceneGraph={mapSceneGraph}
              robotX={robotX}
              robotY={robotY}
              robotZ={robotZ}
              orientation={mapOdom?.orientation}
              robotModel={robotModel}
              jointTelemetry={sseState.jointTelemetry}
              motionTelemetry={sseState.motionTelemetry}
              snapshotStampS={sseState.stateSnapshot?.ts ?? null}
              snapshotReceivedAtMs={sseState.stateSnapshotReceivedAt ?? null}
              nativeLocalPathActive={nativeLocalPathActive}
              showLocalPath={hasGoal || requestedMotion}
              poseStampS={odom?.ts ?? null}
              poseEpoch={poseEpoch}
              followRobot={followRobot}
              robotValid={poseAvailable}
              yaw={yaw}
              trail={trail}
              path={hasGoal ? path : EMPTY_PATH}
              localPath={hasGoal || requestedMotion ? localPathPts : EMPTY_PATH}
              localPlannerSnapshot={nativeFresh ? localPlannerSnapshot : null}
              safetyEnvelope={safetyEnvelope}
              safetyView={safetyView}
              layers={scene3DLayers}
              pointSize={pointSize}
              cloudColorMode={cloudColorMode}
              onPendingGoal={isMappingWorkspace
                ? canProbeMapping ? (x, y) => setMappingProbe({ x, y, epoch: poseEpoch }) : undefined
                : observe || goal.goalSendPending || navigationSelectionMode === 'browse' ? undefined
                  : navigationSelectionMode === 'route'
                    ? (modeCaps.canUseRoutes && (!routeDraftLocked || waypointMissionActive) ? handleRouteDraftPoint : undefined)
                    : (canScenePick ? goal.selectPendingGoal : undefined)}
              onDirectGoal={!isMappingWorkspace && !isMappingSession && !isExplorationSession
                && !observe && !goal.goalSendPending && navigationSelectionMode === 'single' && canScenePick
                ? (x, y, z, mode) => { void goal.directGoToPoint(x, y, z, mode) }
                : undefined}
              goalPickMode={goalPickMode}
              supportHeightM={navigationSupportHeight}
              activeFloorZ={activeFloorIndex !== null && mapFloors[activeFloorIndex] ? mapFloors[activeFloorIndex].z : null}
              pickingPlaneZ={pickingPlaneZ}
              mapFloors={mapFloors}
              onRelocalize={modeCaps.canRelocalize && !observe && ((workspaceTool === 'localization' && drawerOpen) || quickRelocPick) ? handleSceneRelocalize : undefined}
              onUserOrbitStart={disableFollowRobot}
              onTopViewChange={setIsTopView}
              pendingGoal={!isMappingWorkspace && isMappingSession ? null
                : isMappingSession ? currentMappingProbe && { ...currentMappingProbe, z: mappingObservation.status === 'ready' ? mappingObservation.layer.origin[2] : 0 }
                  : canScenePick && navigationSelectionMode === 'single' ? goal.pendingGoal : null}
              pendingGoalYaw={isMappingSession ? undefined : goal.goalYaw}
              pendingGoalStatus={isMappingSession ? 'pending' : goal.pendingGoalStatus}
              pendingGoalRadius={goal.goalAcceptanceRadius}
              hoverCoordsRef={hoverCoordsRef}
              pendingGoalLabel={isMappingSession ? '观测检查' : isExplorationSession ? '探索引导点' : '点击目标'}
              plannedGoal={modeCaps.canPickSingleGoal && !goal.goalHeadingEditing && navigationSelectionMode === 'single' ? goal.plannedGoal : null}
              goalHeadingEditing={!observe && modeCaps.canPickSingleGoal && navigationSelectionMode === 'single' && goal.goalHeadingEditing}
              onGoalHeadingChange={goal.goalHeadingEditing && !observe && modeCaps.canPickSingleGoal && !goal.goalSendPending && !routeDraftLocked && navigationSelectionMode === 'single' ? goal.handleGoalHeadingChange : undefined}
              onGoalHeadingComplete={handleGoalHeadingComplete}
              previewPath={navigationSelectionMode === 'route' && !routeMissionOpen && multiPlanPreview?.path?.length
                ? multiPlanPreview.path
                : (modeCaps.canPickSingleGoal && goal.previewCurrent ? goal.pendingGoalPreview?.path : undefined)}
              agentGoal={!isMappingWorkspace && !isMappingSession ? agentGoalPreview : null}
              agentRecipePoints={!isMappingWorkspace && !isMappingSession ? agentRecipePoints : undefined}
              agentPreviewPath={!isMappingWorkspace && !isMappingSession && !goal.pendingGoal ? agentPreviewPath : undefined}
              routeDraftPoints={modeCaps.canUseRoutes && (navigationSelectionMode === 'route' || waypointMissionActive) && showRouteDraft ? displayedRouteDraft.points : undefined}
              onCanvasContextMenu={setContextMenu}
              egoCausalStatus={egoCausalStatus}
              edlEnabled={edlEnabled}
              explodedView={explodedView}
              cameraViewMode={cameraViewMode}
              activeFloorIndex={activeFloorIndex}
              robotFloorIndex={robotFloorIndex}
              rulerMode={rulerMode}
              rulerPoints={rulerPoints}
              onRulerPoint={handleRulerPoint}
            />

            {contextMenu && (
              <div
                ref={contextMenuRef}
                className={styles.canvasContextMenu}
                role="menu"
                aria-label="场景快捷操作"
                style={{
                  left: Math.min(contextMenu.screenX, Math.max(12, window.innerWidth - 172)),
                  top: Math.min(contextMenu.screenY, Math.max(12, window.innerHeight - 196)),
                }}
                onPointerDown={event => event.stopPropagation()}
                onContextMenu={event => event.preventDefault()}
              >
                {canContextNavigate && (
                  <button type="button" role="menuitem" onClick={() => {
                    setNavigationSelectionMode('single')
                    goal.selectPendingGoal(contextMenu.worldX, contextMenu.worldY, contextMenu.worldZ, contextMenu.mode)
                    setContextMenu(null)
                  }}>
                    <Navigation size={14} aria-hidden="true" /><span>{isExplorationSession ? '引导探索' : '前往此处'}</span>
                  </button>
                )}
                {canContextAddRoute && (
                  <button type="button" role="menuitem" onClick={() => {
                    goal.clearPendingGoal()
                    setQuickRelocPick(false)
                    setNavigationSelectionMode('route')
                    handleRouteDraftPoint(contextMenu.worldX, contextMenu.worldY, contextMenu.worldZ, contextMenu.mode)
                    setContextMenu(null)
                  }}>
                    <Route size={14} aria-hidden="true" /><span>加入路线</span>
                  </button>
                )}
                {canContextRelocalize && (
                  <button type="button" role="menuitem" onClick={() => {
                    void handleSceneRelocalize(contextMenu.worldX, contextMenu.worldY, contextMenu.worldZ, contextMenu.mode)
                    setContextMenu(null)
                  }}>
                    <LocateFixed size={14} aria-hidden="true" /><span>重定位</span>
                  </button>
                )}
                <button type="button" role="menuitem" onClick={() => {
                  setRulerMode(true)
                  setRulerPoints([{ x: contextMenu.worldX, y: contextMenu.worldY, z: contextMenu.worldZ }])
                  setContextMenu(null)
                }}>
                  <Ruler size={14} aria-hidden="true" /><span>三维测距</span>
                </button>
                {mapFloors.length >= 2 && (
                  <button type="button" role="menuitem" onClick={() => {
                    handleToggleExplodedView()
                    setContextMenu(null)
                  }}>
                    <Layers size={14} aria-hidden="true" /><span>{explodedView ? '合拢楼层' : '分层展开'}</span>
                  </button>
                )}
                <button type="button" role="menuitem" onClick={() => {
                  handleRecenterRobot()
                  setContextMenu(null)
                }}>
                  <Crosshair size={14} aria-hidden="true" /><span>居中跟随</span>
                </button>
              </div>
            )}

            {modeCaps.canRelocalize && !observe && ((workspaceTool === 'localization' && drawerOpen) || quickRelocPick) && (
              <div className={styles.canvasOverlayTop}>
                {quickRelocPick ? (
                  <div className={styles.quickRelocBanner} onPointerDown={event => event.stopPropagation()}>
                    <span>点击地图设位姿</span>
                    <button type="button" onClick={() => setQuickRelocPick(false)}>退出</button>
                  </div>
                ) : (
                  <span className={styles.scaleLabel}>Shift + 点击设置初始位置</span>
                )}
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

            <div className={styles.missionDock} onPointerDown={e => e.stopPropagation()}>
              {canScenePick && !observe && navigationSelectionMode === 'single' && goal.pendingGoal && (
                <GoalConfirmCard
                  pendingGoal={goal.pendingGoal}
                  plannedGoal={goal.plannedGoal}
                  pendingGoalPreview={goal.pendingGoalPreview}
                  pendingGoalStatus={goal.pendingGoalStatus}
                  robotZ={robotZ}
                  robotFloorLabel={robotFloorLabel}
                  floorLabel={matchFloorLabel(goal.pendingGoal.z, mapFloors, navigationSupportHeight)}
                  showGoalZ={mapFloors.length >= 2}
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
              {modeCaps.canUseRoutes && !observe && navigationSelectionMode === 'route' && (
                <RouteDraftCard
                  locale={locale}
                  connected={sseState.connected}
                  routeDraft={displayedRouteDraft}
                  routeDraftIdentity={routeDraftIdentity}
                  routeDraftLocked={routeDraftLocked}
                  routeDraftSaved={routeDraftSaved}
                  routeName={routeName}
                  routeLoopMode={routeLoopMode}
                  routeLoopCount={routeLoopCount}
                  routeFailurePolicy={routeFailurePolicy}
                  multiPlanPreview={multiPlanPreview}
                  multiPlanLoading={multiPlanLoading}
                  waypointMission={waypointMission}
                  savedRoutes={savedRoutes}
                  mapFloors={mapFloors}
                  supportHeightM={navigationSupportHeight}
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
                  onLoopModeChange={mode => { setRouteLoopMode(mode); setRouteStartIntent(null) }}
                  onLoopCountChange={count => { setRouteLoopCount(count); setRouteStartIntent(null) }}
                  onFailurePolicyChange={policy => { setRouteFailurePolicy(policy); setRouteStartIntent(null) }}
                  onOptimizeOrder={handleOptimizeRouteOrder}
                  onLoadSavedRoute={handleLoadSavedRoute}
                  onDeleteSavedRoute={route => void handleDeleteSavedRoute(route)}
                  onExitRouteMode={() => setNavigationSelectionMode('single')}
                  onFocusPoint={handleFocusRoutePoint}
                  onEditDraft={editRouteDraft}
                  onSaveDraft={() => void saveRouteDraft()}
                  onStartDraft={() => void startRouteDraft()}
                  onTaskAction={action => void runRouteTaskAction(action)}
                  onWaypointAction={action => void runWaypointMissionAction(action)}
                  onJumpWaypoint={index => void handleJumpWaypoint(index)}
                />
              )}
              <div ref={onMissionPanelMount} data-mission-slot="scene" className={styles.missionPanelSlot} />
            </div>

            <div ref={navigationPanelsRef} data-chat-container="scene" className={styles.navigationPanels}
              data-selection-mode={navigationSelectionMode}>
              <div ref={onTaskPanelMount} data-chat-slot="scene" className={styles.taskPanelSlot} onPointerDown={e => e.stopPropagation()} />
            </div>
          </div>
        </div>

        {inspectorOpen && !(drawerOpen && !observe) && (
          <SceneInspector
            inspectorPanelRef={inspectorPanelRef}
            layerTriggerRef={layerTriggerRef}
            observe={observe}
            drawerOpen={drawerOpen}
            inspectorOpen={inspectorOpen}
            isMappingSession={isMappingSession}
            showSavedMapInScene={showSavedMapInScene}
            showGlobalMapping={showGlobalMapping}
            mappingView={mappingView}
            cloud={cloud}
            savedMapForScene={savedMapForScene}
            savedMapLoadError={savedMapLoadError}
            sceneAssets={showSavedMapInScene ? sceneAssets : null}
            layers={layers}
            liveScanVisible={liveScanVisible}
            edlEnabled={edlEnabled}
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
            onCancelLayerDismiss={cancelLayerDismiss}
            onLeaveLayers={leaveLayers}
            onClose={() => setInspectorOpen(false)}
            onToggleLayer={toggleLayer}
            onToggleMappingView={() => { setMappingView(v => v === 'coverage' ? 'global' : 'coverage'); setLayers(v => ({ ...v, cloud: true })) }}
            onToggleLiveScan={() => setLiveScanPreference(!liveScanVisible)}
            onToggleEdl={() => setEdlEnabled(v => !v)}
            onCloudColorModeChange={setCloudColorMode}
            onPointSizeChange={setPointSize}
            onCloudHeightModeChange={setCloudHeightModePreference}
            onFixedCloudHeightChange={(min, max) => {
              const z = (min + max) / 2
              setFixedCloudHeight({ epoch: cloudHeightKey, z, input: z.toFixed(2), below: z - min, above: max - z })
            }}
            onCloudHeightAboveChange={setCloudHeightAboveBase}
            onCloudHeightBelowChange={setCloudHeightBelowBase}
            onSafetyViewChange={handleSafetyViewChange}
            onClearTrail={handleClearTrail}
          />
        )}
      </div>

      <CommandPalette
        open={commandPaletteOpen}
        commands={paletteCommands}
        onClose={() => setCommandPaletteOpen(false)}
      />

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
        nonBlocking
        title="保存地图"
        message={`${capacityNotice ? `${capacityNotice} ` : ''}保存当前建图点云存档。同名会覆盖原地图。`}
        placeholder="例如 building_2f"
        confirmLabel="保存"
        icon={<Save size={18} />}
        validate={v => {
          if (!/^[a-zA-Z0-9_-]+$/.test(v)) return '仅支持字母、数字、下划线和横线'
          if (v.length > 32) return '最多 32 字符'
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
