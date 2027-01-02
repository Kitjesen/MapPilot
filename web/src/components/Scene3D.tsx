/**
 * Scene3D — Three.js 3D map visualization
 *
 * Coordinate mapping:
 *   World (LingTu): X forward, Y left, Z up
 *   Three.js:       X right, Y up,      Z toward camera
 *   → Three.js pos = (worldX, worldZ_height, -worldY)
 */
import { useRef, useEffect, useMemo, useState, forwardRef, useImperativeHandle, memo } from 'react'
import * as THREE from 'three'
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js'
import { createSupportLayer } from './scene3d/layers/supportLayer.ts'
import type { SurfaceMap } from '../services/surfaceMap.ts'
import { estimateSceneTime, freshSource, projectScenePath, projectScenePose, scanCanStandAlone } from '../services/sceneTelemetry.ts'
import { mapProjectionDisplayZ, nominalFootOffsetM, riskProjectionDisplayZ, trajectoryZShift } from '../services/mapProjectionHeight.ts'
import type { MappingObservationState } from '../services/mappingObservation.ts'
import { createMappingObservationLayer } from './scene3d/layers/mappingObservationLayer.ts'
import { setCloudFloorExplode, setHeightColorRange } from './scene3d/layers/heightColor.ts'
import { createEdlPostPass, type EdlPostPass } from './scene3d/layers/edlPass.ts'
import { createInfiniteGridLayer, type InfiniteGridLayer } from './scene3d/layers/infiniteGrid.ts'
import { computeFloorExplodeOffset, DEFAULT_EXPLODE_GAP_M } from './scene3d/layers/floorExplode.ts'
import { createRobotGroundFx, type RobotGroundFx } from './scene3d/layers/robotFxLayer.ts'
import { createSpatialRulerLayer, type RulerPoint3D } from './scene3d/layers/spatialRuler.ts'
import {
  createCameraFlyState,
  createChaseCamState,
  startCameraFly,
  stepCameraFly,
  stepChaseCamera,
  type CameraViewMode,
} from './scene3d/cameraRig.ts'
import { loadStructuralMeshLayer, type StructuralMeshLayer } from './scene3d/layers/structuralMeshLayer.ts'
import { loadGaussianSplatLayer, type GaussianSplatLayer } from './scene3d/layers/gaussianSplatLayer.ts'
import type { MapSceneAssets } from '../services/sceneAssets.ts'
import type { AgentRecipeSpatialMarker } from '../services/agentRecipe.ts'
import { createNoGoLayer } from './scene3d/layers/noGoLayer.ts'
import type { NoGoRegion } from '../services/noGo.ts'
import { createGlassBarrierLayer } from './scene3d/layers/glassBarrierLayer.ts'
import type { GlassBarrier } from '../services/glassBarriers.ts'
import { CLOUD_HEIGHT_MIN, CLOUD_HEIGHT_MAX, cloudColorRangeAt } from '../services/cloudHeightColor.ts'
import { pcdCameraDistance } from '../services/pcdPreview.ts'
import { queryLocalGroundZ, type GoalPickMode, type MapFloorLevel } from './scene3d/goalPicking.ts'
import {
  attachOrbitGoalMarker,
  createActiveGoalMarker,
  createHoverGoalReticle,
  updateGoalBeaconVisuals,
  type GoalBeaconVisual,
  type GoalMarkerStatus,
  type HoverGoalReticle,
} from './scene3d/goalMarker.ts'
import type { Bounds, StairAnnotation, StairDraft, StairTool, XYZ } from '../types/stairs.ts'
import type { MapEditScene, MapEditView } from '../types/mapEdit.ts'
import { applyMapEditOperations, isMapCrop, mapEditCloudBounds, mapEditKeepsPoint, pointInMapEditBounds } from '../services/mapEdit.ts'
import { alignMapEditTopView, createMapEditBox, frameMapEditView, mapEditSelectionAnchor } from './scene3d/mapEditing.ts'
import type { PathPoint, SceneGraphEvent, NavigationDdsSnapshotResponse } from '../types'
import type { BinaryCloud } from '../hooks/useBinaryCloud'
import type { KeyframeMapStream } from '../hooks/useKeyframeMap'
import { cloudFrameSharesSavedMapFrame, cloudFramesShareCoordinateEpoch } from '../workers/cloudDecoderCore.ts'
import { createNativeTraversabilityLayer, type NativeTraversabilityLayerState } from './scene3d/layers/traversabilityLayer.ts'
import { createElevationLayer, type ElevationLayerState } from './scene3d/layers/elevationLayer.ts'
import { KeyframeMapLayer } from './scene3d/layers/keyframeMapLayer.ts'
import { disposeLiveCloudLayer, upsertLiveCloudLayer } from './scene3d/layers/liveCloudLayer'
import {
  createSavedMapLayer,
  SAVED_MAP_Z_CEIL,
  SAVED_MAP_Z_FLOOR,
  updateSavedMapLayer,
  updateSavedMapPointSize,
} from './scene3d/layers/savedMapLayer'
import {
  disposeGroupedMesh,
  interpolateCloudHeightRange,
  updateCloudHeightRange,
  visibleCloudBounds,
  type CloudHeightRange,
  type CloudHeightStyle,
  type GroupedMesh,
} from './scene3d/layers/layerUtils'
import { lingtuToThree } from '../services/coordinateFrame.ts'
import { createThunderV4Model, type ThunderV4Model } from './scene3d/robot/thunderV4Model'
import { createGo2Model, loadGo2Glb, type Go2Model } from './scene3d/robot/go2Model.ts'
import type { JointTelemetryStream } from '../services/jointTelemetryStream.ts'
import type { MotionTelemetryStream } from '../services/motionTelemetryStream.ts'
import { createSafetyEnvelope, type SafetyEnvelope } from './scene3d/layers/safetyEnvelope.ts'
import { PoseInterpolation } from './scene3d/robot/poseInterpolation.ts'
import { PATH_COLORS } from './scene3d/layers/pathDisplay.ts'
import { resolveRobotCorridorWidth, TrajectoryRibbonPool } from './scene3d/layers/trajectoryRibbon.ts'
import {
  createLocalPlannerDiagnosticLayer,
  disposeLocalPlannerDiagnosticLayer,
} from './scene3d/layers/localPlannerLayer'
import {
  createPoseMarker,
  createRouteDraftLayer,
  createSemanticSceneGraphLayer,
  createStairAnnotationsLayer,
  elevationTransformKey,
  gridTransformKey,
  makeGoalLabel,
  removeFrom,
} from './scene3d/sceneLayers.ts'
import {
  useScenePointers,
  type GoalHeadingPointerState,
  type SceneContextMenuHit,
  type ScenePointerDragState,
} from './scene3d/useScenePointers.ts'

export interface BinaryCloudStream {
  getLatest: () => BinaryCloud | null
  subscribe: (listener: (cloud: BinaryCloud) => void) => () => void
}

const IDLE_AFTER_MS = 1200
const BEACON_IDLE_INTERVAL_MS = 50
const IDLE_SPEED_THRESHOLD_MPS = 0.01

function scanMatchesSavedMapFrame(
  scan: Pick<BinaryCloud, 'frameId' | 'epoch'> | null | undefined,
  savedMapFrameId: string | null | undefined,
  savedMapEpoch: number | null | undefined,
): boolean {
  if (!scan?.frameId || !savedMapFrameId) return false
  if (scan.frameId.trim().replace(/^\/+/, '') !== savedMapFrameId.trim().replace(/^\/+/, '')) return false
  if (savedMapEpoch != null && scan.epoch != null && scan.epoch !== savedMapEpoch) return false
  return true
}

function scanCloudSignature(scan: BinaryCloud): string {
  const n = scan.count
  if (n <= 0) return '0'
  const p = scan.positions
  const mid = (n >> 1) * 3
  const last = Math.max(0, (n - 1) * 3)
  return `${n}:${p[0]?.toFixed(2)},${p[1]?.toFixed(2)},${p[2]?.toFixed(2)}:${p[mid]?.toFixed(2)},${p[mid + 1]?.toFixed(2)}:${p[last]?.toFixed(2)},${p[last + 1]?.toFixed(2)}`
}

export interface EgoCausalStatus {
  label: string
  tone: 'amber' | 'danger' | 'neutral'
}

export interface Scene3DHandle {
  focusPoint(x: number, y: number, z: number): void
  focusFloor(z: number): void
  zoomIn(): void
  zoomOut(): void
  resetCamera(): void
  topView(height?: number): void
  fitMap(expanded?: boolean): void
  mapEditView(view: MapEditView): void
}

export interface Scene3DLayers {
  grid: boolean
  cloud: boolean
  structuralMesh: boolean
  splatScene: boolean
  trail: boolean
  path: boolean
  goal: boolean
  robot: boolean
  elevation: boolean
  nativeTraversability: boolean
  localPlanner: boolean
  semanticObjects?: boolean
}

export interface Scene3DProps {
  cloud: BinaryCloud
  keyframeMapStream?: KeyframeMapStream | null
  keyframeMapActive?: boolean
  scanCloud?: BinaryCloud | null
  scanCloudStream?: BinaryCloudStream
  savedMapFlat?: Float32Array | number[]
  savedMapFrameId?: string | null
  savedMapEpoch?: number | null
  savedMapVisible?: boolean
  sceneAssets?: MapSceneAssets | null
  noGoRegions?: readonly NoGoRegion[]
  glassBarriers?: readonly GlassBarrier[]
  supportMap?: SurfaceMap
  voxelScale?: number
  cloudColorRange?: { min: number; max: number } | null
  mappingObservation?: MappingObservationState
  mappingObservationVisible?: boolean
  scanVisible?: boolean
  elevationState: ElevationLayerState
  nativeTraversabilityState: NativeTraversabilityLayerState
  sceneGraph: SceneGraphEvent | null
  robotX: number
  robotY: number
  robotZ?: number
  orientation?: [number, number, number, number] | null
  poseStampS?: number | null
  poseEpoch?: string | number | null
  robotModel?: 'go2' | 'thunder_v4'
  jointTelemetry?: JointTelemetryStream
  motionTelemetry?: MotionTelemetryStream
  snapshotStampS?: number | null
  snapshotReceivedAtMs?: number | null
  nativeLocalPathActive?: boolean
  showLocalPath?: boolean
  followRobot?: boolean
  robotValid: boolean
  yaw: number
  trail: Array<[number, number, number?]>
  path: PathPoint[]
  localPath: PathPoint[]
  localPlannerSnapshot?: NavigationDdsSnapshotResponse | null
  safetyEnvelope?: SafetyEnvelope | null
  safetyView?: 'slice' | 'volume'
  layers: Scene3DLayers
  cloudColorMode?: 'structure' | 'height' | 'neutral'
  cloudMinZ?: number | null
  cloudMaxZ?: number | null
  cloudHeightStyle?: CloudHeightStyle
  pointSize: number
  onPendingGoal?: (x: number, y: number, z?: number, mode?: GoalPickMode) => { x: number; y: number; z?: number } | void
  onDirectGoal?: (x: number, y: number, z?: number, mode?: GoalPickMode) => void
  goalPickMode?: GoalPickMode
  supportHeightM?: number
  activeFloorZ?: number | null
  pickingPlaneZ?: number | null
  mapFloors?: readonly MapFloorLevel[]
  onRelocalize?: (x: number, y: number, z?: number, mode?: GoalPickMode) => void
  onUserOrbitStart?: () => void
  onTopViewChange?: (isTop: boolean) => void
  pendingGoal?: { x: number; y: number; z?: number } | null
  pendingGoalYaw?: number
  pendingGoalStatus?: GoalMarkerStatus
  pendingGoalRadius?: number
  hoverCoordsRef?: React.RefObject<HTMLSpanElement | null>
  plannedGoal?: { x: number; y: number; z: number } | null
  goalHeadingEditing?: boolean
  onGoalHeadingChange?: (yaw: number | undefined) => void
  onGoalHeadingComplete?: () => void
  pendingGoalLabel?: string
  previewPath?: PathPoint[]
  agentGoal?: { x: number; y: number; z?: number; label?: string } | null
  agentRecipePoints?: readonly AgentRecipeSpatialMarker[]
  agentPreviewPath?: PathPoint[]
  routeDraftPoints?: Array<{ x: number; y: number; z: number }>
  stairAnnotations?: StairAnnotation[]
  stairDraft?: StairDraft | null
  stairTool?: StairTool
  onStairBounds?: (bounds: Bounds) => void
  onStairPoint?: (point: XYZ) => void
  mapEdit?: MapEditScene | null
  onMapEditBounds?: (bounds: Bounds) => void
  onMapEditAnchor?: (anchor: { x: number; y: number } | null) => void
  onCanvasContextMenu?: (hit: SceneContextMenuHit) => void
  egoCausalStatus?: EgoCausalStatus | null
  edlEnabled?: boolean
  explodedView?: boolean
  cameraViewMode?: CameraViewMode
  activeFloorIndex?: number | null
  robotFloorIndex?: number | null
  rulerMode?: boolean
  rulerPoints?: readonly RulerPoint3D[]
  onRulerPoint?: (x: number, y: number, z: number) => void
}

const LIVE_SCAN_COLOR_DARK = 0x22d3ee
const LIVE_SCAN_COLOR_LIGHT = 0x2563eb

export const Scene3D = memo(forwardRef<Scene3DHandle, Scene3DProps>(function Scene3D(
  {
    cloud, keyframeMapStream = null, keyframeMapActive = false, scanCloud, scanCloudStream, savedMapFlat, savedMapFrameId, savedMapEpoch, savedMapVisible = true, sceneAssets = null,
    noGoRegions, glassBarriers, supportMap, cloudColorRange, mappingObservation, mappingObservationVisible = false,
    scanVisible = true, elevationState, nativeTraversabilityState, sceneGraph,
    robotX, robotY, robotZ = 0, orientation, poseStampS, poseEpoch, robotModel,
    jointTelemetry, motionTelemetry, snapshotStampS = null, snapshotReceivedAtMs = null, nativeLocalPathActive = false, showLocalPath = false,
    followRobot = false, robotValid, yaw, trail, path, localPath, localPlannerSnapshot,
    safetyEnvelope, safetyView = 'slice', layers, pointSize, cloudColorMode = 'height',
    cloudMinZ, cloudMaxZ, cloudHeightStyle = 'clip', onPendingGoal, onDirectGoal, goalPickMode = 'plane', supportHeightM, activeFloorZ = null, pickingPlaneZ = null, mapFloors,
    onRelocalize, onUserOrbitStart, onTopViewChange, pendingGoal, pendingGoalYaw, pendingGoalStatus = 'pending',
    pendingGoalRadius = 0.45, hoverCoordsRef, plannedGoal = null, goalHeadingEditing = false,
    onGoalHeadingChange, onGoalHeadingComplete, pendingGoalLabel = '待确认目标',
    previewPath, agentGoal = null, agentRecipePoints, agentPreviewPath, routeDraftPoints = [], stairAnnotations = [], stairDraft, stairTool = null,
    onStairBounds, onStairPoint, mapEdit = null, onMapEditBounds, onMapEditAnchor,
    onCanvasContextMenu, egoCausalStatus = null,
    edlEnabled = true, explodedView = false, cameraViewMode = 'orbit',
    activeFloorIndex = null, robotFloorIndex = null,
    rulerMode = false, rulerPoints, onRulerPoint,
  },
  ref,
) {
  const mountRef = useRef<HTMLDivElement>(null)
  const [darkTheme, setDarkTheme] = useState(() =>
    typeof document !== 'undefined' ? document.documentElement.dataset.theme === 'dark' : true,
  )
  const sceneRef = useRef<THREE.Scene | null>(null)
  const cameraRef = useRef<THREE.PerspectiveCamera | null>(null)
  const rendererRef = useRef<THREE.WebGLRenderer | null>(null)
  const noGoRef = useRef<THREE.Group | null>(null)
  const glassRef = useRef<THREE.Group | null>(null)
  const controlsRef = useRef<OrbitControls | null>(null)
  const rafRef = useRef(0)
  const stairToolRef = useRef(stairTool)
  const stairSelectionRef = useRef<HTMLDivElement>(null)
  const mapEditRef = useRef(mapEdit)
  const mapEditAnchorCallbackRef = useRef(onMapEditAnchor)
  const mapEditAnchorRef = useRef<{ x: number; y: number } | null>(null)
  const mapEditSourceBounds = useMemo(() => mapEditCloudBounds(savedMapFlat ?? []), [savedMapFlat])
  const mapEditBoundsRef = useRef(mapEditSourceBounds)
  const editingMap = mapEdit != null
  const editSelection = mapEdit?.selection
  const editOperations = mapEdit?.operations
  const editView = mapEdit?.view
  const editShowDeleted = mapEdit?.showDeleted
  const editPreview = mapEdit?.preview
  const draftOperations = editView === 'draft' ? editOperations : undefined
  const displayMapFlat = useMemo(() => {
    if (!draftOperations?.length || !savedMapFlat) return savedMapFlat
    if (draftOperations.some(edit => !isMapCrop(edit))) return editPreview?.preview_points ?? []
    return applyMapEditOperations(savedMapFlat, draftOperations)
  }, [savedMapFlat, draftOperations, editPreview])

  const scanFrameAligned = scanCloud != null
    && (cloudFramesShareCoordinateEpoch(cloud, scanCloud) || scanCanStandAlone(scanCloud, cloud))
  const savedMapFrameAligned = cloudFrameSharesSavedMapFrame(cloud, savedMapFrameId, savedMapEpoch)
  const hasSavedMap = savedMapFlat !== undefined && savedMapFlat.length >= 3
  const liveCloudFrameAllowed = !hasSavedMap || savedMapFrameAligned
  const keyframeMapRef = useRef<KeyframeMapLayer | null>(null)

  // Persistent GPU pools & scene object refs
  const trailLineRef = useRef<THREE.Line | null>(null)
  const globalPathPoolRef = useRef<TrajectoryRibbonPool | null>(null)
  const localPathPoolRef = useRef<TrajectoryRibbonPool | null>(null)
  const previewRibbonRef = useRef<TrajectoryRibbonPool | null>(null)
  const agentRibbonRef = useRef<TrajectoryRibbonPool | null>(null)
  const robotModelRef = useRef(robotModel)
  const robotCorridorWidth = resolveRobotCorridorWidth(robotModel, safetyEnvelope)
  const robotCorridorWidthRef = useRef(robotCorridorWidth)
  const robotRef = useRef<THREE.Group | null>(null)
  const go2Ref = useRef<Go2Model | null>(null)
  const articulatedRobotRef = useRef<Go2Model | ThunderV4Model | null>(null)
  const jointTelemetryRef = useRef(jointTelemetry)
  const motionTelemetryRef = useRef(motionTelemetry)
  const snapshotClockRef = useRef({ stampS: snapshotStampS, receivedAtMs: snapshotReceivedAtMs })
  snapshotClockRef.current = { stampS: snapshotStampS, receivedAtMs: snapshotReceivedAtMs }
  const lastMotionOdomSeqRef = useRef(-1)
  const lastMotionLocalPathSeqRef = useRef(-1)
  const lastPoseStampRef = useRef<{ epoch: string | number | null | undefined; stampS: number | null }>({ epoch: undefined, stampS: null })
  const scanCloudMetaRef = useRef({
    cloud,
    scanVisible,
    hasSavedMap,
    savedMapFrameId,
    savedMapEpoch,
    darkTheme,
  })
  scanCloudMetaRef.current = { cloud, scanVisible, hasSavedMap, savedMapFrameId, savedMapEpoch, darkTheme }
  const poseEpochRef = useRef(poseEpoch)
  const robotValidRef = useRef(robotValid)
  const layersPathRef = useRef(layers.path)
  const showLocalPathRef = useRef(showLocalPath)
  const nativeLocalPathActiveRef = useRef(nativeLocalPathActive)
  const goalRef = useRef<THREE.Group | null>(null)
  const activeGoalVisualRef = useRef<GoalBeaconVisual | null>(null)
  const activeGoalSpecRef = useRef<{ x: number; y: number; z: number; radius: number } | null>(null)
  const pendingGoalVisualRef = useRef<GoalBeaconVisual | null>(null)
  const hoverGoalRef = useRef<HoverGoalReticle | null>(null)
  const pendingGoalRadiusRef = useRef(pendingGoalRadius)
  const pendingGoalArrowRef = useRef<THREE.ArrowHelper | null>(null)
  const elevationMeshRef = useRef<GroupedMesh | null>(null)
  const mappingObservationRef = useRef<GroupedMesh | null>(null)
  const nativeTraversabilityMeshRef = useRef<GroupedMesh | null>(null)
  const localPlannerRef = useRef<THREE.Group | null>(null)
  const gridRef = useRef<THREE.Object3D | null>(null)
  const infiniteGridRef = useRef<InfiniteGridLayer | null>(null)
  const edlPassRef = useRef<EdlPostPass | null>(null)
  const robotFxRef = useRef<RobotGroundFx | null>(null)
  const cameraFlyRef = useRef(createCameraFlyState())
  const chaseCamRef = useRef(createChaseCamState())
  const flyCameraRef = useRef<((nextPos: THREE.Vector3, nextTarget: THREE.Vector3, durationMs?: number) => void) | null>(null)
  const cameraViewModeRef = useRef<CameraViewMode>(cameraViewMode)
  cameraViewModeRef.current = cameraViewMode
  const edlEnabledRef = useRef(edlEnabled)
  edlEnabledRef.current = edlEnabled
  const mapFloorsRef = useRef<readonly MapFloorLevel[] | undefined>(mapFloors)
  mapFloorsRef.current = mapFloors
  const activeFloorIndexRef = useRef<number | null>(activeFloorIndex)
  activeFloorIndexRef.current = activeFloorIndex
  const robotFloorIndexRef = useRef<number | null>(robotFloorIndex)
  robotFloorIndexRef.current = robotFloorIndex
  const supportHeightRef = useRef<number | undefined>(supportHeightM)
  supportHeightRef.current = supportHeightM
  const explodeGapRef = useRef(0)
  const explodeAnimRef = useRef({ current: 0, from: 0, target: 0, startedAt: 0, moving: false })
  const lastDragAtRef = useRef(0)
  const lodStrideRef = useRef(1)
  const floorRef = useRef<THREE.Mesh | null>(null)
  const liveCloudRef = useRef<THREE.Points | null>(null)
  const scanCloudRef = useRef<THREE.Points | null>(null)
  const savedMapRef = useRef<THREE.Points | null>(null)
  const structuralMeshRef = useRef<StructuralMeshLayer | null>(null)
  const structuralMeshRootRef = useRef<THREE.Object3D | null>(null)
  const splatLayerRef = useRef<GaussianSplatLayer | null>(null)
  const onUserOrbitStartRef = useRef(onUserOrbitStart)
  onUserOrbitStartRef.current = onUserOrbitStart
  const onTopViewChangeRef = useRef(onTopViewChange)
  onTopViewChangeRef.current = onTopViewChange
  const cloudHeightRef = useRef({
    current: { minZ: null, maxZ: null } as CloudHeightRange,
    from: { minZ: null, maxZ: null } as CloudHeightRange,
    target: { minZ: null, maxZ: null } as CloudHeightRange,
    startedAt: 0,
    moving: false,
    poseEpoch,
    savedMapEpoch,
    style: cloudHeightStyle,
  })
  const pointSizeRef = useRef(pointSize)
  const sgGroupRef = useRef<THREE.Group | null>(null)
  const sgTexturesRef = useRef<THREE.CanvasTexture[]>([])
  const robotPosRef = useRef({ x: 0, y: 0, z: 0, yaw: 0 })
  const poseInterpolationRef = useRef(new PoseInterpolation())
  const followRef = useRef(followRobot)
  const followAnchorRef = useRef<THREE.Vector3 | null>(null)
  const robotVisibleRef = useRef(false)
  const robotLoadStatusRef = useRef<HTMLDivElement>(null)
  const egoPillRef = useRef<HTMLDivElement>(null)
  const egoCausalStatusRef = useRef(egoCausalStatus)
  const lastActivityAtRef = useRef(0)
  const lastScanSigRef = useRef('')
  const markActivity = () => { lastActivityAtRef.current = performance.now() }

  const observationDisplayZ = mappingObservation?.status === 'ready'
    ? mapProjectionDisplayZ(mappingObservation.layer.origin[2], robotZ, robotModel, robotValid) : undefined
  const underlayDisplayZ = mappingObservationVisible ? observationDisplayZ : undefined
  const riskDisplayZ = nativeTraversabilityState.status === 'ready'
    ? riskProjectionDisplayZ(nativeTraversabilityState.event.origin[2], robotZ, robotModel, robotValid, underlayDisplayZ)
    : undefined

  const mapEditPointerRef = useRef<ScenePointerDragState | null>(null)
  const goalHeadingPointerRef = useRef<GoalHeadingPointerState | null>(null)
  const pointers = useScenePointers({
    cameraRef, rendererRef, controlsRef, gridRef, savedMapRef, liveCloudRef, scanCloudRef,
    structuralMeshRef: structuralMeshRootRef, explodeGapRef,
    hoverGoalRef, hoverCoordsRef, stairSelectionRef, mapEditPointerRef, goalHeadingPointerRef,
    pendingGoalRadiusRef, savedMapFlat,
    mapEdit, mapEditSourceBounds, stairTool, goalPickMode, mappingObservationVisible,
    observationDisplayZ, robotZ, robotValid, supportHeightM, pickingPlaneZ, mapFloors, pendingGoal, pendingGoalYaw, goalHeadingEditing,
    rulerMode, onRulerPoint, onPendingGoal, onDirectGoal, onRelocalize, onGoalHeadingChange, onGoalHeadingComplete,
    onMapEditBounds, onStairBounds, onStairPoint, onCanvasContextMenu,
  })

  useImperativeHandle(ref, () => ({
    mapEditView(view) {
      const camera = cameraRef.current, controls = controlsRef.current
      const bounds = mapEditRef.current?.selection ?? mapEditBoundsRef.current
      if (!camera || !controls || !bounds) return
      frameMapEditView(camera, controls.target, bounds, view)
      controls.update()
      markActivity()
    },
    focusPoint(x, y, z) {
      const camera = cameraRef.current, controls = controlsRef.current
      if (!camera || !controls) return
      const shift = computeFloorExplodeOffset(z, mapFloorsRef.current, explodeGapRef.current)
      const target = new THREE.Vector3(...lingtuToThree([x, y, z + shift]))
      const nextPos = camera.position.clone().add(target.clone().sub(controls.target))
      if (typeof flyCameraRef !== 'undefined' && flyCameraRef.current) {
        flyCameraRef.current(nextPos, target, 300)
      } else {
        camera.position.copy(nextPos)
        controls.target.copy(target)
        controls.update()
      }
      markActivity()
    },
    focusFloor(z) {
      const camera = cameraRef.current, controls = controlsRef.current
      if (!camera || !controls || !Number.isFinite(z)) return
      // Floor selection collapses exploded view; target unexploded elevation directly.
      const targetY = z + 0.35
      const dy = targetY - controls.target.y
      const nextTarget = controls.target.clone()
      nextTarget.y = targetY
      const nextPos = camera.position.clone()
      nextPos.y += dy
      if (typeof flyCameraRef !== 'undefined' && flyCameraRef.current) {
        flyCameraRef.current(nextPos, nextTarget, 280)
      } else {
        controls.target.copy(nextTarget)
        camera.position.copy(nextPos)
        controls.update()
      }
      markActivity()
    },
    zoomIn() {
      const camera = cameraRef.current, controls = controlsRef.current
      if (!camera || !controls) return
      const offset = camera.position.clone().sub(controls.target)
      const nextDist = Math.max(controls.minDistance, offset.length() * 0.78)
      offset.setLength(nextDist)
      const nextPos = controls.target.clone().add(offset)
      if (typeof flyCameraRef !== 'undefined' && flyCameraRef.current) {
        flyCameraRef.current(nextPos, controls.target.clone(), 180)
      } else {
        camera.position.copy(nextPos)
        controls.update()
      }
      markActivity()
    },
    zoomOut() {
      const camera = cameraRef.current, controls = controlsRef.current
      if (!camera || !controls) return
      const offset = camera.position.clone().sub(controls.target)
      const nextDist = Math.min(controls.maxDistance, offset.length() * 1.28)
      offset.setLength(nextDist)
      const nextPos = controls.target.clone().add(offset)
      if (typeof flyCameraRef !== 'undefined' && flyCameraRef.current) {
        flyCameraRef.current(nextPos, controls.target.clone(), 180)
      } else {
        camera.position.copy(nextPos)
        controls.update()
      }
      markActivity()
    },
    fitMap(expanded) {
      const camera = cameraRef.current, controls = controlsRef.current
      const raster = mappingObservationRef.current
      const points = raster ? raster._group ?? raster
        : (savedMapRef.current?.visible ? savedMapRef.current
          : structuralMeshRef.current?.root.visible ? structuralMeshRef.current.root
            : liveCloudRef.current)
      if (!camera || !controls || !points) return
      // A floor change can still be animating. Frame the destination, not the last rendered slice.
      const spread = points === savedMapRef.current && points instanceof THREE.Points
        && (expanded ?? explodeAnimRef.current.target > 0)
      const bounds = points instanceof THREE.Points && !spread
        ? visibleCloudBounds(points) : new THREE.Box3().setFromObject(points)
      if (bounds.isEmpty()) return
      if (spread) {
        const floors = mapFloorsRef.current
        bounds.min.y += computeFloorExplodeOffset(bounds.min.y, floors, DEFAULT_EXPLODE_GAP_M)
        bounds.max.y += computeFloorExplodeOffset(bounds.max.y, floors, DEFAULT_EXPLODE_GAP_M)
      }
      const center = bounds.getCenter(new THREE.Vector3())
      const radius = bounds.getSize(new THREE.Vector3()).length() / 2
      // Portrait views need room beside the map for the floor rail and robot label.
      const fitAspect = camera.aspect < 1 ? camera.aspect * 0.82 : camera.aspect
      const fit = pcdCameraDistance(radius, fitAspect)
      const distance = Math.max(controls.minDistance, spread ? fit * 1.12 : fit)
      controls.maxDistance = Math.max(controls.maxDistance, distance * 1.4)
      camera.far = Math.max(camera.far, distance + radius * 2.5)
      camera.updateProjectionMatrix()
      // Oblique 3/4 view preserves multi-floor elevation separation instead of flattening floors.
      const direction = spread
        ? new THREE.Vector3(-0.58, 0.42, 0.7)
        : new THREE.Vector3(-0.45, 0.72, 0.56)
      const nextPos = direction.setLength(distance).add(center)
      if (typeof flyCameraRef !== 'undefined' && flyCameraRef.current) {
        flyCameraRef.current(nextPos, center, 340)
      } else {
        camera.position.copy(nextPos)
        controls.target.copy(center)
        controls.update()
      }
      markActivity()
    },
    topView(height) {
      const { x, y, z } = robotPosRef.current
      const footOffset = supportHeightRef.current ?? nominalFootOffsetM(robotModelRef.current) ?? 0.39
      const shift = computeFloorExplodeOffset(z - footOffset, mapFloorsRef.current, explodeGapRef.current)
      const [tx, ty, tz] = lingtuToThree([x, y, z + shift])
      let h = height
      if (h === undefined) {
        const points = savedMapRef.current?.visible ? savedMapRef.current : liveCloudRef.current
        if (points) {
          const bounds = visibleCloudBounds(points)
          if (!bounds.isEmpty()) {
            const size = bounds.getSize(new THREE.Vector3())
            h = Math.max(10, Math.min(80, Math.max(size.x, size.z) * 0.65))
          }
        }
        h = h ?? 10
      }
      const nextPos = new THREE.Vector3(tx, ty + h, tz + 0.001)
      const nextTarget = new THREE.Vector3(tx, ty, tz)
      if (typeof flyCameraRef !== 'undefined' && flyCameraRef.current) {
        flyCameraRef.current(nextPos, nextTarget, 300)
      } else {
        cameraRef.current?.position.copy(nextPos)
        if (controlsRef.current) {
          controlsRef.current.target.copy(nextTarget)
          controlsRef.current.update()
        }
      }
      markActivity()
    },
    resetCamera() {
      const { x, y, z } = robotPosRef.current
      const footOffset = supportHeightRef.current ?? nominalFootOffsetM(robotModelRef.current) ?? 0.39
      const shift = computeFloorExplodeOffset(z - footOffset, mapFloorsRef.current, explodeGapRef.current)
      const [tx, ty, tz] = lingtuToThree([x, y, z + shift])
      const nextPos = new THREE.Vector3(tx - 2.8, ty + 2.3, tz + 3.4)
      const nextTarget = new THREE.Vector3(tx, ty, tz)
      if (typeof flyCameraRef !== 'undefined' && flyCameraRef.current) {
        flyCameraRef.current(nextPos, nextTarget, 300)
      } else {
        cameraRef.current?.position.copy(nextPos)
        if (controlsRef.current) {
          controlsRef.current.target.copy(nextTarget)
          controlsRef.current.update()
        }
      }
      markActivity()
    },
  }), [])

  // ── Init Three.js engine once ────────────────────────────────────
  useEffect(() => {
    const mount = mountRef.current!
    let w = Math.max(1, mount.clientWidth), h = Math.max(1, mount.clientHeight)

    const scene = new THREE.Scene()
    sceneRef.current = scene

    const camera = new THREE.PerspectiveCamera(48, w / h, 0.02, 500)
    camera.position.set(-3.8, 3.2, 4.8)
    camera.lookAt(0, 0, 0)
    cameraRef.current = camera

    const renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' })
    renderer.localClippingEnabled = true
    const pixelRatio = Math.min(window.devicePixelRatio, 2)
    renderer.setPixelRatio(pixelRatio)
    renderer.setSize(w, h)
    renderer.toneMapping = THREE.ACESFilmicToneMapping
    renderer.toneMappingExposure = 1.0
    mount.appendChild(renderer.domElement)
    rendererRef.current = renderer

    const edlPass = createEdlPostPass(renderer, w, h, pixelRatio)
    edlPassRef.current = edlPass

    const controls = new OrbitControls(camera, renderer.domElement)
    // Left drag rotates, right/middle drag pans along the floor plane; short clicks pick or open menu.
    controls.mouseButtons.LEFT = THREE.MOUSE.ROTATE
    controls.mouseButtons.RIGHT = THREE.MOUSE.PAN
    controls.mouseButtons.MIDDLE = THREE.MOUSE.PAN
    controls.screenSpacePanning = false
    controls.enableDamping = true
    controls.dampingFactor = 0.1
    controls.minDistance = 0.75
    controls.maxDistance = 160
    controls.maxPolarAngle = Math.PI * 0.62
    controlsRef.current = controls

    flyCameraRef.current = (nextPos, nextTarget, durationMs = 320) => {
      const reduced = typeof window !== 'undefined'
        && typeof window.matchMedia === 'function'
        && window.matchMedia('(prefers-reduced-motion: reduce)').matches
      const animating = startCameraFly(
        cameraFlyRef.current,
        camera,
        controls.target,
        nextPos,
        nextTarget,
        performance.now(),
        durationMs,
        reduced,
      )
      if (!animating) controls.update()
      lastActivityAtRef.current = performance.now()
    }

    scene.add(new THREE.HemisphereLight(0xffffff, 0x888888, 2.1))
    const dir = new THREE.DirectionalLight(0xffffff, 2.0)
    dir.position.set(4, 7, 5)
    scene.add(dir)
    const rim = new THREE.DirectionalLight(0xffffff, 1.4)
    rim.position.set(-4, 2, -5)
    scene.add(rim)

    const initialDark = document.documentElement.dataset.theme === 'dark'
    const infiniteGrid = createInfiniteGridLayer(initialDark)
    infiniteGrid.mesh.visible = false
    scene.add(infiniteGrid.mesh)
    infiniteGridRef.current = infiniteGrid
    gridRef.current = infiniteGrid.mesh

    const robotFx = createRobotGroundFx(initialDark)
    scene.add(robotFx.root)
    robotFxRef.current = robotFx

    const syncSceneTheme = () => {
      const bg = new THREE.Color(getComputedStyle(mount).getPropertyValue('--bg-layer-1').trim())
      scene.background = bg
      scene.fog = new THREE.FogExp2(bg, 0.011)
      const dark = document.documentElement.dataset.theme === 'dark'
      infiniteGrid.setTheme(dark)
      robotFx.setTheme(dark)
      edlPass.setOptions({ darkTheme: dark, enabled: edlEnabledRef.current })
    }
    const applySceneTheme = () => {
      syncSceneTheme()
      markActivity()
      setDarkTheme(document.documentElement.dataset.theme === 'dark')
    }
    applySceneTheme()
    const themeObserver = new MutationObserver(applySceneTheme)
    themeObserver.observe(document.documentElement, { attributes: true, attributeFilter: ['data-theme'] })

    const floor = new THREE.Mesh(
      new THREE.PlaneGeometry(600, 600),
      new THREE.MeshBasicMaterial({ visible: false, side: THREE.DoubleSide }),
    )
    floor.rotation.x = -Math.PI / 2
    scene.add(floor)
    floorRef.current = floor

    const hoverGoal = createHoverGoalReticle()
    scene.add(hoverGoal.root)
    hoverGoalRef.current = hoverGoal

    const globalPool = new TrajectoryRibbonPool('global', 128)
    const localPool = new TrajectoryRibbonPool('local', 64)
    const previewPool = new TrajectoryRibbonPool('preview', 96)
    const agentPool = new TrajectoryRibbonPool('agent', 96)
    for (const ribbon of [globalPool, localPool, previewPool, agentPool]) ribbon.setTheme(initialDark)
    scene.add(globalPool.group, localPool.group, previewPool.group, agentPool.group)
    globalPathPoolRef.current = globalPool
    localPathPoolRef.current = localPool
    previewRibbonRef.current = previewPool
    agentRibbonRef.current = agentPool

    const posePosition = new THREE.Vector3()
    const followDelta = new THREE.Vector3()
    const egoAnchor = new THREE.Vector3()
    let lastPillVisible = false
    let lastPillX = Number.NaN
    let lastPillY = Number.NaN
    let lastRenderAtMs = 0
    let lastFrameWallMs = performance.now()
    let emaFrameMs = 12
    let lastJointPositions: Record<string, number> | null = null
    let lastWheelPose: { x: number; y: number } | null = null
    lastActivityAtRef.current = performance.now()

    let lastTopState = false
    const onUserActivity = () => {
      const now = performance.now()
      lastActivityAtRef.current = now
      const polar = controls.getPolarAngle()
      const nextTop = polar < 0.08
      if (nextTop !== lastTopState) {
        lastTopState = nextTop
        onTopViewChangeRef.current?.(nextTop)
      }
    }
    const onOrbitStart = () => {
      const now = performance.now()
      lastActivityAtRef.current = now
      lastDragAtRef.current = now
      cameraFlyRef.current.active = false
      if (followRef.current || cameraViewModeRef.current === 'chase') onUserOrbitStartRef.current?.()
    }
    const onControlsChange = () => {
      lastDragAtRef.current = performance.now()
      onUserActivity()
    }
    const mountEvents = ['pointerdown', 'pointermove', 'pointerup', 'wheel', 'touchstart', 'touchmove', 'contextmenu'] as const
    for (const evt of mountEvents) mount.addEventListener(evt, onUserActivity, { passive: true })
    window.addEventListener('keydown', onUserActivity, { passive: true })
    window.addEventListener('keyup', onUserActivity, { passive: true })
    controls.addEventListener('change', onControlsChange)
    controls.addEventListener('start', onOrbitStart)

    const syncGpuExplodeAndLod = (gap: number, stride: number) => {
      const floors = mapFloorsRef.current
      for (const pts of [savedMapRef.current, liveCloudRef.current]) {
        if (pts) setCloudFloorExplode(pts.material as THREE.Material, floors, gap, stride)
      }
      if (keyframeMapRef.current) {
        setCloudFloorExplode(keyframeMapRef.current.material, floors, gap, stride)
      }
      if (scanCloudRef.current) setCloudFloorExplode(scanCloudRef.current.material as THREE.Material, floors, gap, 1)
      for (const ribbon of [globalPathPoolRef.current, localPathPoolRef.current, previewRibbonRef.current, agentRibbonRef.current]) {
        ribbon?.setFloorExplode(floors, gap)
      }
    }

    const animate = () => {
      rafRef.current = requestAnimationFrame(animate)
      const frameNowMs = performance.now()
      const dtSec = Math.min(0.1, Math.max(0.001, (frameNowMs - lastFrameWallMs) * 0.001))
      lastFrameWallMs = frameNowMs
      const height = cloudHeightRef.current
      if (height.moving) {
        lastActivityAtRef.current = frameNowMs
        const progress = (frameNowMs - height.startedAt) / 200
        height.current = interpolateCloudHeightRange(height.from, height.target, progress)
        height.moving = progress < 1
        for (const points of [savedMapRef.current, liveCloudRef.current, scanCloudRef.current]) {
          updateCloudHeightRange(points, height.current.minZ, height.current.maxZ, height.style)
        }
      }
      // Smoothly animate GPU Exploded Multi-Floor view without copying vertex buffers.
      const explodeAnim = explodeAnimRef.current
      if (explodeAnim.moving) {
        lastActivityAtRef.current = frameNowMs
        const rawT = Math.min(1, Math.max(0, (frameNowMs - explodeAnim.startedAt) / 280))
        const ease = 1 - Math.pow(1 - rawT, 3)
        explodeAnim.current = explodeAnim.from + (explodeAnim.target - explodeAnim.from) * ease
        explodeGapRef.current = explodeAnim.current
        explodeAnim.moving = rawT < 1
        syncGpuExplodeAndLod(explodeAnim.current, lodStrideRef.current)
      }
      // Adaptive GPU LOD governor: engages only during rapid orbit drags on massive (>150k pt) clouds.
      const savedPtsCount = (savedMapRef.current?.geometry.getAttribute('position') as THREE.BufferAttribute | undefined)?.count ?? 0
      const draggingNow = (frameNowMs - lastDragAtRef.current) < 95
      const desiredStride = draggingNow && savedPtsCount > 150_000
        ? (emaFrameMs > 30 ? 4 : emaFrameMs > 19 ? 2 : 1)
        : 1
      if (desiredStride !== lodStrideRef.current) {
        lodStrideRef.current = desiredStride
        syncGpuExplodeAndLod(explodeGapRef.current, desiredStride)
        lastActivityAtRef.current = frameNowMs
      }
      const joints = jointTelemetryRef.current?.getSnapshot()
      const articulatedRobot = articulatedRobotRef.current
      if (joints?.connected && joints.sample && articulatedRobot && articulatedRobot.userData.loadState === 'ready') {
        if (articulatedRobot.ingestJointState(joints.sample, frameNowMs)) {
          const nextPos = joints.sample.positions
          let maxDelta = lastJointPositions === null ? 1 : 0
          if (lastJointPositions !== null) {
            for (const key in nextPos) {
              const d = Math.abs(nextPos[key as keyof typeof nextPos] - (lastJointPositions[key] ?? 0))
              if (d > maxDelta) maxDelta = d
            }
          }
          // Ignore stationary breathing micro-oscillation (~0.056 rad p2p); real gait moves 0.34-0.48 rad.
          if (maxDelta > 0.075) {
            lastActivityAtRef.current = frameNowMs
            lastJointPositions = { ...nextPos }
          }
        }
        articulatedRobot.updateJointPose(frameNowMs)
      }
      // Consume high-rate odometry & local path directly from external stream (zero React re-renders).
      const motion = motionTelemetryRef.current?.getSnapshot()
      if (motion?.connected) {
        if (motion.odometrySeq !== lastMotionOdomSeqRef.current) {
          lastMotionOdomSeqRef.current = motion.odometrySeq
          if (robotValidRef.current && motion.odometry) {
            const projected = projectScenePose(motion.odometry)
            if (projected) {
              const sampleStamp = motion.odometry.ts ?? null
              const prevStamp = lastPoseStampRef.current
              const stale = prevStamp.epoch === poseEpochRef.current
                && sampleStamp !== null && prevStamp.stampS !== null && sampleStamp < prevStamp.stampS
              if (!stale) {
                const sample = {
                  x: projected.x,
                  y: projected.y,
                  z: projected.z ?? 0,
                  yaw: projected.yaw ?? 0,
                  orientation: projected.orientation,
                  stampS: sampleStamp,
                  epoch: poseEpochRef.current,
                }
                const prevPos = robotPosRef.current
                if (
                  Math.abs(sample.x - prevPos.x) > 1e-4
                  || Math.abs(sample.y - prevPos.y) > 1e-4
                  || Math.abs(sample.z - prevPos.z) > 1e-4
                  || Math.abs(sample.yaw - prevPos.yaw) > 1e-4
                  || Math.abs(motion.odometry.vx ?? 0) >= IDLE_SPEED_THRESHOLD_MPS
                  || Math.abs(motion.odometry.wz ?? 0) >= IDLE_SPEED_THRESHOLD_MPS
                ) {
                  lastActivityAtRef.current = frameNowMs
                }
                lastPoseStampRef.current = { epoch: sample.epoch, stampS: sampleStamp }
                poseInterpolationRef.current.update(sample, motion.odometryReceivedAtMs || frameNowMs)
                robotPosRef.current = sample
              }
            }
          }
        }
        const sceneNowS = estimateSceneTime(
          Date.now() / 1000,
          snapshotClockRef.current.stampS,
          snapshotClockRef.current.receivedAtMs,
        )
        const motionLocalFresh = Boolean(
          motion.localPath && freshSource(motion.localPath.stamp_s, sceneNowS),
        )
        if (motion.localPathSeq !== lastMotionLocalPathSeqRef.current) {
          lastMotionLocalPathSeqRef.current = motion.localPathSeq
          if (!nativeLocalPathActiveRef.current) {
            let changed = false
            if (layersPathRef.current && showLocalPathRef.current && motionLocalFresh) {
              const pts = projectScenePath(motion.localPath!.points ?? [], motion.localPath!.frame_id)
              const shift = trajectoryZShift(
                pts,
                robotModelRef.current,
                robotValidRef.current,
                robotPosRef.current.x,
                robotPosRef.current.y,
                robotPosRef.current.z,
              )
              changed = localPathPoolRef.current?.update(pts, true, shift, robotCorridorWidthRef.current) ?? false
            } else {
              changed = localPathPoolRef.current?.update([], false) ?? false
            }
            if (changed) lastActivityAtRef.current = frameNowMs
            globalPathPoolRef.current?.setOpacityScale(localPathPoolRef.current?.group.visible ? 0.82 : 1)
          }
        } else if (
          !nativeLocalPathActiveRef.current
          && localPathPoolRef.current?.group.visible
          && motion.localPath
          && !motionLocalFresh
        ) {
          if (localPathPoolRef.current.update([], false)) lastActivityAtRef.current = frameNowMs
          globalPathPoolRef.current?.setOpacityScale(1)
        }
      }

      const pose = poseInterpolationRef.current.sample(frameNowMs)
      const robot = robotRef.current
      const robotVisibleNow = Boolean(robotVisibleRef.current && pose !== null)
      if (robot) {
        if (robot.visible !== robotVisibleNow) {
          robot.visible = robotVisibleNow
          lastActivityAtRef.current = frameNowMs
        }
      }
      let robotPulseActive = false
      let chaseMoving = false
      const flyMoving = stepCameraFly(cameraFlyRef.current, camera, controls.target, frameNowMs)
      if (flyMoving) lastActivityAtRef.current = frameNowMs

      if (pose) {
        const footOffset = supportHeightRef.current ?? nominalFootOffsetM(robotModelRef.current) ?? 0.39
        const explodeShift = computeFloorExplodeOffset(pose.z - footOffset, mapFloorsRef.current, explodeGapRef.current)
        // Inline LingTu (x, y, z) -> Three.js (x, z, -y) to avoid per-frame array allocations.
        const position = posePosition.set(pose.x, pose.z + explodeShift, -pose.y)
        if (robot) {
          robot.position.copy(position)
          const ori = pose.orientation
          if (ori) robot.quaternion.set(ori[0], ori[2], -ori[1], ori[3]).normalize()
          else robot.rotation.set(0, pose.yaw, 0)
          if (lastWheelPose) {
            const dx = pose.x - lastWheelPose.x
            const dy = pose.y - lastWheelPose.y
            const forwardDelta = dx * Math.cos(pose.yaw) + dy * Math.sin(pose.yaw)
            if (Math.abs(forwardDelta) > 1e-4 && Math.abs(forwardDelta) < 1.5) {
              ;(robot as THREE.Group & { spinFallbackWheels?: (d: number) => void }).spinFallbackWheels?.(forwardDelta)
            }
          }
          lastWheelPose = { x: pose.x, y: pose.y }
        }
        robotPulseActive = robotFx.update(position.x, position.y - footOffset, position.z, robotVisibleNow, frameNowMs, pose.yaw)
        if (cameraViewModeRef.current === 'chase' && !flyMoving && !stairToolRef.current && !mapEditRef.current && !goalHeadingPointerRef.current) {
          chaseMoving = stepChaseCamera(chaseCamRef.current, camera, controls.target, position, pose.yaw, dtSec)
          followAnchorRef.current = position.clone()
          if (chaseMoving) lastActivityAtRef.current = frameNowMs
        } else {
          chaseCamRef.current.initialized = false
          if (followRef.current && !flyMoving && !stairToolRef.current && !mapEditRef.current && !goalHeadingPointerRef.current) {
            const previous = followAnchorRef.current
            if (previous) {
              // Follow horizontal motion directly while damping quadruped gait vertical bobbing.
              const rawDy = position.y - previous.y
              const yAlpha = Math.abs(rawDy) < 0.045 ? 0.08 : 0.18
              const nextY = previous.y + rawDy * yAlpha
              followDelta.set(position.x - previous.x, nextY - previous.y, position.z - previous.z)
              camera.position.add(followDelta)
              controls.target.add(followDelta)
              previous.set(position.x, nextY, position.z)
            } else {
              const delta = followDelta.copy(position).sub(controls.target)
              camera.position.add(delta)
              controls.target.add(delta)
              followAnchorRef.current = position.clone()
            }
          }
        }
      } else {
        lastWheelPose = null
        followAnchorRef.current = null
        chaseCamRef.current.initialized = false
        robotFx.update(0, 0, 0, false, frameNowMs)
      }
      if ((!stairToolRef.current || mapEditRef.current) && !mapEditPointerRef.current && !goalHeadingPointerRef.current) controls.update()
      infiniteGrid.setFadeCenter(controls.target.x, controls.target.z)
      const liveSpeed = motion?.odometry ? Math.abs(motion.odometry.vx ?? 0) : 0
      const liveAngular = motion?.odometry ? Math.abs(motion.odometry.wz ?? 0) : 0
      const hasFlowingVisuals = Boolean(
        height.moving
        || explodeAnim.moving
        || flyMoving
        || chaseMoving
        || robotPulseActive
        || globalPathPoolRef.current?.group.visible
        || localPathPoolRef.current?.group.visible
        || previewRibbonRef.current?.group.visible
        || agentRibbonRef.current?.group.visible
        || (go2Ref.current && go2Ref.current.userData.loadState === 'loading'),
      )
      const hasBeaconVisuals = Boolean(
        activeGoalVisualRef.current?.root.visible
        || pendingGoalVisualRef.current?.root.visible,
      )
      const isMotionIdle = (frameNowMs - lastActivityAtRef.current) > IDLE_AFTER_MS
        && liveSpeed < IDLE_SPEED_THRESHOLD_MPS
        && liveAngular < IDLE_SPEED_THRESHOLD_MPS
      // True zero-GPU idle when settled and static; gentle 20 Hz for pulsing beacons; native FPS for active motion.
      if (isMotionIdle && !hasFlowingVisuals) {
        if (!hasBeaconVisuals) {
          if (lastRenderAtMs >= lastActivityAtRef.current) return
        } else if ((frameNowMs - lastRenderAtMs) < BEACON_IDLE_INTERVAL_MS) {
          return
        }
      }
      lastRenderAtMs = frameNowMs

      const selection = mapEditRef.current?.selection
      const onAnchor = mapEditAnchorCallbackRef.current
      if (onAnchor) {
        const anchor = selection ? mapEditSelectionAnchor(camera, { width: w, height: h }, selection) : null
        const previous = mapEditAnchorRef.current
        if (anchor ? !previous || Math.abs(anchor.x - previous.x) > 2 || Math.abs(anchor.y - previous.y) > 2 : previous) {
          mapEditAnchorRef.current = anchor
          onAnchor(anchor)
        }
      }
      globalPathPoolRef.current?.tick(frameNowMs, liveSpeed)
      localPathPoolRef.current?.tick(frameNowMs, liveSpeed)
      previewRibbonRef.current?.tick(frameNowMs, 0)
      agentRibbonRef.current?.tick(frameNowMs, 0)
      updateGoalBeaconVisuals(pendingGoalVisualRef.current, camera, frameNowMs)
      updateGoalBeaconVisuals(activeGoalVisualRef.current, camera, frameNowMs)
      const pill = egoPillRef.current
      if (pill) {
        const onFloor = activeFloorIndexRef.current === null || activeFloorIndexRef.current === robotFloorIndexRef.current
        const pixelsPerMetre = h * camera.projectionMatrix.elements[5] / (2 * camera.position.distanceTo(posePosition))
        const overview = pixelsPerMetre < 52
        if (robotVisibleNow && (egoCausalStatusRef.current || (overview && onFloor && !mapEditRef.current))) {
          egoAnchor.copy(posePosition)
          egoAnchor.y += 0.62
          egoAnchor.project(camera)
          if (Math.abs(egoAnchor.x) < 1 && Math.abs(egoAnchor.y) < 1 && Math.abs(egoAnchor.z) < 1) {
            const px = (egoAnchor.x * 0.5 + 0.5) * w
            const py = (-egoAnchor.y * 0.5 + 0.5) * h
            if (!lastPillVisible) {
              pill.style.opacity = '1'
              lastPillVisible = true
            }
            if (!Number.isFinite(lastPillX) || Math.abs(px - lastPillX) > 0.25 || Math.abs(py - lastPillY) > 0.25) {
              lastPillX = px
              lastPillY = py
              pill.style.transform = `translate3d(${px.toFixed(1)}px, ${py.toFixed(1)}px, 0) translate(-50%, -100%)`
            }
          } else if (lastPillVisible) {
            pill.style.opacity = '0'
            lastPillVisible = false
          }
        } else if (lastPillVisible) {
          pill.style.opacity = '0'
          lastPillVisible = false
        }
      }
      // Adaptive fog keeps near indoor scenes crisp without obscuring >100 m outdoor maps.
      if (scene.fog instanceof THREE.FogExp2) {
        const camDist = camera.position.distanceTo(controls.target)
        const targetDensity = camDist > 85 ? 0 : Math.min(0.011, 0.16 / Math.max(14, camDist))
        if (Math.abs(scene.fog.density - targetDensity) > 0.0005) {
          scene.fog.density = targetDensity
        }
      }
      splatLayerRef.current?.update(camera, w, h)
      const renderStartMs = performance.now()
      edlPass.render(renderer, scene, camera)
      const renderElapsedMs = performance.now() - renderStartMs
      emaFrameMs = emaFrameMs * 0.85 + Math.max(renderElapsedMs, dtSec * 1000) * 0.15
    }
    animate()

    const ro = new ResizeObserver(() => {
      const nw = mount.clientWidth, nh = mount.clientHeight
      if (nw <= 0 || nh <= 0) return
      w = nw; h = nh
      camera.aspect = nw / nh
      camera.updateProjectionMatrix()
      const nextDpr = Math.min(window.devicePixelRatio, 2)
      renderer.setPixelRatio(nextDpr)
      renderer.setSize(nw, nh)
      edlPass.setSize(nw, nh, nextDpr)
      markActivity()
    })
    ro.observe(mount)

    // Pre-compile trajectory ribbon and reticle shaders after initial paint so first goal submit never stalls WebGL.
    const shaderWarmupTimer = window.setTimeout(() => {
      const prevVis = [globalPool.group.visible, localPool.group.visible, hoverGoal.root.visible]
      globalPool.group.visible = true
      localPool.group.visible = true
      hoverGoal.root.visible = true
      try {
        renderer.compile(scene, camera)
      } catch {
        // Fallback to lazy compilation on first render if WebGL context is unavailable.
      } finally {
        globalPool.group.visible = prevVis[0]
        localPool.group.visible = prevVis[1]
        hoverGoal.root.visible = prevVis[2]
      }
    }, 650)

    return () => {
      window.clearTimeout(shaderWarmupTimer)
      cancelAnimationFrame(rafRef.current)
      for (const evt of mountEvents) mount.removeEventListener(evt, onUserActivity)
      window.removeEventListener('keydown', onUserActivity)
      window.removeEventListener('keyup', onUserActivity)
      controls.removeEventListener('change', onControlsChange)
      controls.removeEventListener('start', onOrbitStart)
      flyCameraRef.current = null
      themeObserver.disconnect()
      ro.disconnect()
      controls.dispose()
      edlPass.dispose()
      edlPassRef.current = null
      infiniteGrid.dispose()
      infiniteGridRef.current = null
      robotFx.dispose()
      robotFxRef.current = null
      globalPool.dispose()
      localPool.dispose()
      previewPool.dispose()
      agentPool.dispose()
      globalPathPoolRef.current = null
      localPathPoolRef.current = null
      previewRibbonRef.current = null
      agentRibbonRef.current = null
      hoverGoalRef.current = null
      pendingGoalVisualRef.current = null
      activeGoalVisualRef.current = null
      activeGoalSpecRef.current = null
      structuralMeshRef.current?.dispose(scene)
      structuralMeshRef.current = null
      structuralMeshRootRef.current = null
      splatLayerRef.current?.dispose(scene)
      splatLayerRef.current = null
      disposeGroupedMesh(scene, mappingObservationRef.current)
      mappingObservationRef.current = null
      disposeGroupedMesh(scene, elevationMeshRef.current)
      elevationMeshRef.current = null
      disposeGroupedMesh(scene, nativeTraversabilityMeshRef.current)
      nativeTraversabilityMeshRef.current = null
      sgTexturesRef.current.forEach(t => t.dispose())
      sgTexturesRef.current = []
      sgGroupRef.current = null
      for (const child of [...scene.children]) removeFrom(scene, child)
      keyframeMapRef.current?.dispose(scene)
      keyframeMapRef.current = null
      savedMapRef.current = null
      liveCloudRef.current = null
      scanCloudRef.current = null
      trailLineRef.current = null
      goalRef.current = null
      noGoRef.current = null
      glassRef.current = null
      robotRef.current = null
      floorRef.current = null
      gridRef.current = null
      pendingGoalArrowRef.current = null
      renderer.dispose()
      if (mount.contains(renderer.domElement)) mount.removeChild(renderer.domElement)
    }
  }, [])

  // Sync ref mirrors for rAF loop
  useEffect(() => { jointTelemetryRef.current = jointTelemetry }, [jointTelemetry])
  useEffect(() => { motionTelemetryRef.current = motionTelemetry }, [motionTelemetry])
  useEffect(() => { poseEpochRef.current = poseEpoch }, [poseEpoch])
  useEffect(() => { robotValidRef.current = robotValid }, [robotValid])
  useEffect(() => { robotModelRef.current = robotModel }, [robotModel])
  useEffect(() => { robotCorridorWidthRef.current = robotCorridorWidth }, [robotCorridorWidth])
  useEffect(() => {
    egoCausalStatusRef.current = egoCausalStatus
    markActivity()
  }, [egoCausalStatus])
  useEffect(() => {
    for (const ribbon of [globalPathPoolRef.current, localPathPoolRef.current, previewRibbonRef.current, agentRibbonRef.current]) {
      ribbon?.setTheme(darkTheme)
    }
    edlPassRef.current?.setOptions({ enabled: edlEnabled, darkTheme })
    markActivity()
  }, [edlEnabled, darkTheme])

  useEffect(() => {
    if (cameraViewMode === 'chase') {
      cameraFlyRef.current.active = false
      chaseCamRef.current.initialized = false
      markActivity()
    }
  }, [cameraViewMode])

  // 3D spatial distance & slope ruler overlay.
  useEffect(() => {
    const scene = sceneRef.current
    if (!scene || !rulerPoints || rulerPoints.length === 0) return
    const layer = createSpatialRulerLayer(rulerPoints, {
      floors: mapFloors,
      explodeGap: explodedView && !editingMap && (mapFloors?.length ?? 0) >= 2 ? DEFAULT_EXPLODE_GAP_M : 0,
      darkTheme,
    })
    if (!layer) return
    scene.add(layer.group)
    markActivity()
    return () => {
      removeFrom(scene, layer.group)
      layer.textures.forEach(t => t.dispose())
      markActivity()
    }
  }, [rulerPoints, mapFloors, explodedView, editingMap, darkTheme])
  useEffect(() => { layersPathRef.current = layers.path }, [layers.path])
  useEffect(() => { showLocalPathRef.current = showLocalPath }, [showLocalPath])
  useEffect(() => { nativeLocalPathActiveRef.current = nativeLocalPathActive }, [nativeLocalPathActive])
  useEffect(() => { followRef.current = followRobot; followAnchorRef.current = null }, [followRobot])
  useEffect(() => { pendingGoalRadiusRef.current = pendingGoalRadius }, [pendingGoalRadius])

  useEffect(() => {
    stairToolRef.current = stairTool
    if (controlsRef.current) controlsRef.current.enabled = !stairTool
  }, [stairTool])

  useEffect(() => {
    mapEditRef.current = mapEdit
    mapEditBoundsRef.current = mapEditSourceBounds
    mapEditAnchorCallbackRef.current = onMapEditAnchor
  }, [mapEdit, mapEditSourceBounds, onMapEditAnchor])

  useEffect(() => {
    const controls = controlsRef.current
    if (!controls) return
    controls.maxPolarAngle = editingMap ? Math.PI / 2 : Math.PI * 0.62
    controls.enabled = editingMap || !stairTool
    controls.enableRotate = !mapEdit?.selecting
    controls.enablePan = !mapEdit?.selecting
    controls.enableDamping = !mapEdit?.selecting
  }, [editingMap, mapEdit?.selecting, stairTool])

  useEffect(() => {
    const edit = mapEditRef.current
    if (!edit?.selecting) return
    const camera = cameraRef.current, controls = controlsRef.current
    if (camera && controls) {
      const target = controls.target.clone()
      const distance = camera.position.distanceTo(target)
      controls.update()
      controls.target.copy(target)
      alignMapEditTopView(camera, controls.target, distance)
      controls.update()
    }
  }, [mapEdit?.selecting])

  useEffect(() => {
    if (gridRef.current) gridRef.current.visible = layers.grid
    markActivity()
  }, [layers.grid])

  useEffect(() => {
    const scene = sceneRef.current
    if (!scene) return
    if (!layers.cloud || !liveCloudFrameAllowed || keyframeMapActive) {
      if (liveCloudRef.current) {
        disposeLiveCloudLayer(scene, liveCloudRef.current)
        liveCloudRef.current = null
        markActivity()
      }
      return
    }
    liveCloudRef.current = upsertLiveCloudLayer(scene, liveCloudRef.current, cloud, pointSize, {
      color: 0xffffff, opacity: 0.98, pointSizeScale: 1.5, renderOrder: 6, vertexColors: true, heightColors: true,
    })
    if (liveCloudRef.current) (liveCloudRef.current.material as THREE.PointsMaterial).toneMapped = false
    markActivity()
  }, [cloud, layers.cloud, liveCloudFrameAllowed, keyframeMapActive, pointSize])

  // Zero-VBO-reupload GPU keyframe chunk + pose-table layer for live global mapping.
  useEffect(() => {
    const scene = sceneRef.current
    if (!scene) return
    if (!keyframeMapStream || !layers.cloud || !liveCloudFrameAllowed) {
      if (keyframeMapRef.current) {
        keyframeMapRef.current.dispose(scene)
        keyframeMapRef.current = null
        markActivity()
      }
      return
    }
    let layer = keyframeMapRef.current
    if (!layer) {
      layer = new KeyframeMapLayer(pointSizeRef.current)
      scene.add(layer.group)
      keyframeMapRef.current = layer
    }
    const snap = keyframeMapStream.getSnapshot()
    for (const chunk of snap.chunks) layer.upsertChunk(chunk)
    if (snap.poseTable) layer.applyPoseTable(snap.poseTable)
    layer.setVisible(layer.chunkCount > 0)
    markActivity()

    return keyframeMapStream.subscribe(frame => {
      const current = keyframeMapRef.current
      if (!current) return
      if (frame.kind === 'chunk') current.upsertChunk(frame)
      else current.applyPoseTable(frame)
      current.setVisible(current.chunkCount > 0)
      markActivity()
    })
  }, [keyframeMapStream, layers.cloud, liveCloudFrameAllowed])

  useEffect(() => {
    const scene = sceneRef.current
    if (!scene) return
    const activeScan = scanCloud === null ? null : (scanCloudStream?.getLatest() ?? scanCloud)
    const aligned = activeScan != null && (
      hasSavedMap
        ? scanMatchesSavedMapFrame(activeScan, savedMapFrameId, savedMapEpoch)
        : (cloudFramesShareCoordinateEpoch(cloud, activeScan) || scanCanStandAlone(activeScan, cloud))
    )
    if (!scanVisible || !activeScan || !aligned) {
      if (scanCloudRef.current?.visible) {
        scanCloudRef.current.visible = false
        markActivity()
      }
      return
    }
    const prevLayer = scanCloudRef.current
    const wasHidden = prevLayer ? !prevLayer.visible : true
    scanCloudRef.current = upsertLiveCloudLayer(scene, prevLayer, activeScan, pointSize, {
      color: darkTheme ? LIVE_SCAN_COLOR_DARK : LIVE_SCAN_COLOR_LIGHT,
      opacity: darkTheme ? 0.72 : 0.74,
      pointSizeScale: 0.72,
      renderOrder: 10,
      vertexColors: false,
      transparent: true,
      depthWrite: false,
    })
    if (scanCloudRef.current) (scanCloudRef.current.material as THREE.PointsMaterial).toneMapped = false
    const sig = `${scanCloudSignature(activeScan)}|${pointSize}|${darkTheme ? 1 : 0}`
    if (wasHidden || sig !== lastScanSigRef.current) {
      lastScanSigRef.current = sig
      robotFxRef.current?.triggerScanPulse(performance.now())
      markActivity()
    }
  }, [scanCloud, scanCloudStream, scanFrameAligned, scanVisible, hasSavedMap, savedMapFrameId, savedMapEpoch, pointSize, darkTheme, cloud])

  // Direct external subscription for high-rate /ws/scan frames (bypasses React reconciliation).
  useEffect(() => {
    if (!scanCloudStream) return
    return scanCloudStream.subscribe(nextScan => {
      const scene = sceneRef.current
      if (!scene) return
      const meta = scanCloudMetaRef.current
      const aligned = nextScan.count > 0 && (
        meta.hasSavedMap
          ? scanMatchesSavedMapFrame(nextScan, meta.savedMapFrameId, meta.savedMapEpoch)
          : (cloudFramesShareCoordinateEpoch(meta.cloud, nextScan) || scanCanStandAlone(nextScan, meta.cloud))
      )
      if (!meta.scanVisible || !aligned) {
        if (scanCloudRef.current?.visible) {
          scanCloudRef.current.visible = false
          markActivity()
        }
        return
      }
      const prevLayer = scanCloudRef.current
      const wasHidden = prevLayer ? !prevLayer.visible : true
      scanCloudRef.current = upsertLiveCloudLayer(scene, prevLayer, nextScan, pointSizeRef.current, {
        color: meta.darkTheme ? LIVE_SCAN_COLOR_DARK : LIVE_SCAN_COLOR_LIGHT,
        opacity: meta.darkTheme ? 0.72 : 0.74,
        pointSizeScale: 0.72,
        renderOrder: 10,
        vertexColors: false,
        transparent: true,
        depthWrite: false,
      })
      if (scanCloudRef.current) (scanCloudRef.current.material as THREE.PointsMaterial).toneMapped = false
      if (scanCloudRef.current && scanCloudRef.current !== prevLayer) {
        const height = cloudHeightRef.current
        updateCloudHeightRange(scanCloudRef.current, height.current.minZ, height.current.maxZ, height.style)
        setCloudFloorExplode(scanCloudRef.current.material as THREE.Material, mapFloorsRef.current, explodeGapRef.current, 1)
      }
      const sig = `${scanCloudSignature(nextScan)}|${pointSizeRef.current}|${meta.darkTheme ? 1 : 0}`
      if (wasHidden || sig !== lastScanSigRef.current) {
        lastScanSigRef.current = sig
        robotFxRef.current?.triggerScanPulse(performance.now())
        markActivity()
      }
    })
  }, [scanCloudStream])

  useEffect(() => {
    const scene = sceneRef.current
    if (!scene) return
    if (!layers.trail || trail.length < 2) {
      if (trailLineRef.current?.visible) {
        trailLineRef.current.visible = false
        markActivity()
      }
      return
    }
    const maxVerts = Math.max(2048, trail.length)
    let line = trailLineRef.current
    if (!line || ((line.geometry.getAttribute('position') as THREE.BufferAttribute | undefined)?.count ?? 0) < trail.length) {
      if (line) removeFrom(scene, line)
      const geometry = new THREE.BufferGeometry()
      geometry.setAttribute('position', new THREE.BufferAttribute(new Float32Array(maxVerts * 3), 3))
      line = new THREE.Line(
        geometry,
        new THREE.LineBasicMaterial({ color: PATH_COLORS.trail, transparent: true, opacity: 0.78 }),
      )
      line.frustumCulled = false
      scene.add(line)
      trailLineRef.current = line
    }
    const posAttr = line.geometry.getAttribute('position') as THREE.BufferAttribute
    const arr = posAttr.array as Float32Array
    for (let i = 0; i < trail.length; i++) {
      const [x, y, z] = trail[i]
      const [tx, ty, tz] = lingtuToThree([x, y, (z ?? 0) + 0.02])
      const off = i * 3
      arr[off] = tx
      arr[off + 1] = ty
      arr[off + 2] = tz
    }
    if (typeof posAttr.clearUpdateRanges === 'function') {
      posAttr.clearUpdateRanges()
      posAttr.addUpdateRange(0, trail.length * 3)
    }
    posAttr.needsUpdate = true
    line.geometry.setDrawRange(0, trail.length)
    line.visible = true
    markActivity()
  }, [trail, layers.trail])

  // Pooled GPU frameless volumetric trajectory ribbons (fingerprint skips unchanged paths).
  useEffect(() => {
    const shift = trajectoryZShift(path, robotModel, robotValid, robotX, robotY, robotZ)
    if (globalPathPoolRef.current?.update(path, layers.path, shift, robotCorridorWidth)) markActivity()
    globalPathPoolRef.current?.setOpacityScale(localPathPoolRef.current?.group.visible ? 0.82 : 1)
  }, [path, layers.path, robotModel, robotValid, robotX, robotY, robotZ, robotCorridorWidth])

  useEffect(() => {
    if (!layers.path || !showLocalPath) {
      if (localPathPoolRef.current?.update([], false)) markActivity()
      globalPathPoolRef.current?.setOpacityScale(1)
      return
    }
    // Prefer latest high-rate motionTelemetry local path so 500ms-old React props never snap the ribbon back.
    const motion = motionTelemetryRef.current?.getSnapshot()
    const nowS = estimateSceneTime(Date.now() / 1000, snapshotStampS, snapshotReceivedAtMs)
    const motionLocalFresh = Boolean(
      motion?.connected
      && motion.localPathSeq > 0
      && motion.localPath
      && freshSource(motion.localPath.stamp_s, nowS),
    )
    const sourcePts = !nativeLocalPathActive && motionLocalFresh
      ? projectScenePath(motion!.localPath!.points ?? [], motion!.localPath!.frame_id)
      : localPath
    const shift = trajectoryZShift(
      sourcePts,
      robotModel,
      robotValid,
      robotPosRef.current.x,
      robotPosRef.current.y,
      robotPosRef.current.z,
    )
    if (localPathPoolRef.current?.update(sourcePts, true, shift, robotCorridorWidth)) markActivity()
    globalPathPoolRef.current?.setOpacityScale(localPathPoolRef.current?.group.visible ? 0.82 : 1)
  }, [localPath, layers.path, showLocalPath, nativeLocalPathActive, robotModel, robotValid, robotCorridorWidth, snapshotStampS, snapshotReceivedAtMs])

  // Robot model selection
  useEffect(() => {
    const scene = sceneRef.current
    if (!scene) return
    const go2 = robotModel === 'go2' ? createGo2Model(loadGo2Glb) : null
    const thunder = robotModel === 'thunder_v4' ? createThunderV4Model({ onMeshLoaded: markActivity }) : null
    go2Ref.current = go2
    articulatedRobotRef.current = go2 ?? thunder
    const robot = go2 ?? thunder ?? createPoseMarker()
    // Show an immediate lightweight pose indicator while Go2 GLB meshes stream/parse in the background.
    let placeholder: THREE.Group | null = null
    if (go2) {
      placeholder = createPoseMarker()
      placeholder.name = 'go2:loading-placeholder'
      go2.add(placeholder)
    }
    const status = robotLoadStatusRef.current
    if (status) status.textContent = go2 ? '正在加载 Go2 模型…' : ''
    let disposed = false
    if (go2) void go2.ready.then(() => {
      if (disposed) return
      const failed = go2.userData.loadState === 'error'
      if (placeholder && !failed) {
        go2.remove(placeholder)
        placeholder.traverse(child => {
          const mesh = child as THREE.Mesh
          mesh.geometry?.dispose()
          if (mesh.material) (Array.isArray(mesh.material) ? mesh.material : [mesh.material]).forEach(m => m.dispose())
        })
        placeholder = null
      }
      if (status) status.textContent = failed ? 'Go2 模型加载失败' : ''
      markActivity()
    })
    robot.visible = false
    scene.add(robot)
    robotRef.current = robot
    markActivity()
    return () => {
      disposed = true
      go2?.cancelLoading()
      thunder?.cancelLoading()
      if (status) status.textContent = ''
      removeFrom(scene, robot)
      if (robotRef.current === robot) robotRef.current = null
      if (go2Ref.current === go2) go2Ref.current = null
      if (articulatedRobotRef.current === (go2 ?? thunder)) articulatedRobotRef.current = null
    }
  }, [robotModel])

  useEffect(() => {
    let z: number
    if (mappingObservationVisible && observationDisplayZ !== undefined) {
      z = observationDisplayZ
    } else if (typeof activeFloorZ === 'number' && Number.isFinite(activeFloorZ)) {
      z = activeFloorZ
    } else if (robotValid && Number.isFinite(robotZ)) {
      const footOffset = supportHeightM ?? nominalFootOffsetM(robotModel) ?? 0.39
      z = robotZ - footOffset
    } else {
      z = mapProjectionDisplayZ(0, robotZ, robotModel, robotValid)
    }
    if (gridRef.current) gridRef.current.position.y = z - .012
    if (floorRef.current) floorRef.current.position.y = z - .012
    markActivity()
  }, [activeFloorZ, mappingObservationVisible, observationDisplayZ, robotZ, robotModel, robotValid, supportHeightM])

  useEffect(() => {
    const robot = robotRef.current
    if (!robot || !safetyEnvelope || !layers.localPlanner) return
    const envelope = createSafetyEnvelope(safetyEnvelope)
    robot.add(envelope)
    markActivity()
    return () => {
      robot.remove(envelope)
      if (sceneRef.current) removeFrom(sceneRef.current, envelope)
      markActivity()
    }
  }, [robotModel, safetyEnvelope, layers.localPlanner])

  useEffect(() => {
    const prevVisible = robotVisibleRef.current
    robotVisibleRef.current = layers.robot && robotValid
    if (prevVisible !== robotVisibleRef.current) markActivity()
    if (!robotValid) {
      lastPoseStampRef.current = { epoch: poseEpoch, stampS: null }
      poseInterpolationRef.current.update(null, performance.now())
      if (robotRef.current) robotRef.current.visible = false
      return
    }
    const prevStamp = lastPoseStampRef.current
    // Never let a throttled React prop rewind a newer 25 Hz pose already consumed by the rAF loop.
    if (
      prevStamp.epoch === poseEpoch
      && poseStampS != null
      && prevStamp.stampS != null
      && poseStampS <= prevStamp.stampS
    ) {
      if (robotRef.current && !robotVisibleRef.current) robotRef.current.visible = false
      return
    }
    const prevPos = robotPosRef.current
    if (
      Math.abs(robotX - prevPos.x) > 1e-4
      || Math.abs(robotY - prevPos.y) > 1e-4
      || Math.abs(robotZ - prevPos.z) > 1e-4
      || Math.abs(yaw - prevPos.yaw) > 1e-4
    ) {
      markActivity()
    }
    const pose = { x: robotX, y: robotY, z: robotZ, yaw, orientation, stampS: poseStampS, epoch: poseEpoch }
    lastPoseStampRef.current = { epoch: poseEpoch, stampS: poseStampS ?? null }
    poseInterpolationRef.current.update(pose, performance.now())
    if (robotRef.current && !robotVisibleRef.current) robotRef.current.visible = false
    robotPosRef.current = pose
  }, [robotX, robotY, robotZ, robotValid, yaw, orientation, poseStampS, poseEpoch, layers.robot])

  // Active goal marker: reuse existing geometry/material when endpoint & radius stay constant.
  useEffect(() => {
    const scene = sceneRef.current
    if (!scene) return
    if (!layers.goal || path.length === 0) {
      if (goalRef.current) {
        removeFrom(scene, goalRef.current)
        goalRef.current = null
        activeGoalVisualRef.current = null
        activeGoalSpecRef.current = null
        markActivity()
      }
      return
    }
    const last = path[path.length - 1]
    const shift = trajectoryZShift(path, robotModel, robotValid, robotX, robotY, robotZ)
    const nextZ = (last.z ?? 0) + shift + 0.05
    const displayZ = nextZ + computeFloorExplodeOffset(nextZ, mapFloors, explodedView ? DEFAULT_EXPLODE_GAP_M : 0)
    const prev = activeGoalSpecRef.current
    if (goalRef.current && prev && prev.radius === pendingGoalRadius) {
      if (Math.abs(prev.x - last.x) > 1e-4 || Math.abs(prev.y - last.y) > 1e-4 || Math.abs(prev.z - displayZ) > 1e-4) {
        goalRef.current.position.set(...lingtuToThree([last.x, last.y, displayZ]))
        activeGoalSpecRef.current = { x: last.x, y: last.y, z: displayZ, radius: pendingGoalRadius }
        markActivity()
      }
      return
    }
    if (goalRef.current) {
      removeFrom(scene, goalRef.current)
      goalRef.current = null
      activeGoalVisualRef.current = null
    }
    const visual = createActiveGoalMarker(pendingGoalRadius)
    visual.root.position.set(...lingtuToThree([last.x, last.y, displayZ]))
    scene.add(visual.root)
    goalRef.current = visual.root
    activeGoalVisualRef.current = visual
    activeGoalSpecRef.current = { x: last.x, y: last.y, z: displayZ, radius: pendingGoalRadius }
    markActivity()
  }, [path, layers.goal, pendingGoalRadius, robotModel, robotValid, robotX, robotY, robotZ, mapFloors, explodedView])

  // Pending goal marker (anchored on surfaceZ when supportHeightM is known, matching hover reticle & ribbon)
  useEffect(() => {
    const scene = sceneRef.current
    if (!scene || !pendingGoal) return
    const marker = new THREE.Group()
    const supportOffset = typeof supportHeightM === 'number' && Number.isFinite(supportHeightM) ? supportHeightM : 0
    const displayZ = pendingGoal.z !== undefined
      ? (supportOffset > 0 ? pendingGoal.z - supportOffset + 0.02 : pendingGoal.z + 0.05)
      : underlayDisplayZ !== undefined ? underlayDisplayZ + 0.012 : 0.05
    const explodeGap = typeof explodedView !== 'undefined' && explodedView ? DEFAULT_EXPLODE_GAP_M : 0
    const explodeShift = typeof computeFloorExplodeOffset === 'function' && typeof mapFloors !== 'undefined'
      ? computeFloorExplodeOffset(displayZ, mapFloors, explodeGap)
      : 0
    marker.position.set(...lingtuToThree([pendingGoal.x, pendingGoal.y, displayZ + explodeShift]))
    const activeCloud = (typeof savedMapRef !== 'undefined' && savedMapRef.current?.visible)
      ? savedMapRef.current
      : (typeof liveCloudRef !== 'undefined' ? liveCloudRef.current : null)
    const localGround = typeof queryLocalGroundZ === 'function' && activeCloud
      ? queryLocalGroundZ(activeCloud, pendingGoal.x, pendingGoal.y, displayZ)
      : null
    let fallbackFloorZ: number | null = null
    if (localGround === null && typeof mapFloors !== 'undefined' && Array.isArray(mapFloors)) {
      for (const floor of mapFloors) {
        if (floor.z <= displayZ + 0.15 && (fallbackFloorZ === null || floor.z > fallbackFloorZ)) {
          fallbackFloorZ = floor.z
        }
      }
    }
    const gridY = gridRef.current?.position.y
    const referenceGroundZ = localGround
      ?? fallbackFloorZ
      ?? (typeof gridY === 'number' && Number.isFinite(gridY) ? gridY : displayZ)
    const groundExplode = typeof computeFloorExplodeOffset === 'function' && typeof mapFloors !== 'undefined'
      ? computeFloorExplodeOffset(referenceGroundZ, mapFloors, explodeGap)
      : 0
    const referenceFloorY = referenceGroundZ + groundExplode
    const { arrow, visual } = attachOrbitGoalMarker(marker, {
      status: pendingGoalStatus,
      toleranceRadius: pendingGoalRadius,
      elevationDelta: marker.position.y - referenceFloorY,
    })
    pendingGoalArrowRef.current = arrow
    pendingGoalVisualRef.current = visual
    const textures: THREE.CanvasTexture[] = []
    const endpointOffset = plannedGoal && typeof pendingGoal.z === 'number'
      ? new THREE.Vector3(plannedGoal.x - pendingGoal.x, plannedGoal.z - pendingGoal.z, pendingGoal.y - plannedGoal.y) : null
    const offsetDistance = endpointOffset ? endpointOffset.length() : 0
    if (endpointOffset && offsetDistance >= 0.03) {
      const endpoint = new THREE.Group()
      endpoint.position.copy(endpointOffset)
      const snapRing = new THREE.Mesh(new THREE.RingGeometry(.075, .105, 24),
        new THREE.MeshBasicMaterial({ color: 0x0ea5e9, opacity: 0.72, transparent: true, side: THREE.DoubleSide, depthTest: false, depthWrite: false }))
      snapRing.rotation.x = -Math.PI / 2; snapRing.position.y = .004; snapRing.renderOrder = 52; endpoint.add(snapRing)
      const dot = new THREE.Mesh(new THREE.SphereGeometry(.045, 12, 8),
        new THREE.MeshBasicMaterial({ color: 0x0ea5e9, depthTest: false, depthWrite: false }))
      dot.renderOrder = 53; endpoint.add(dot)
      if (offsetDistance >= 0.15) {
        const endpointLabel = makeGoalLabel('规划终点', '#67d9df', textures)
        if (endpointLabel) {
          endpointLabel.position.y = 0.24
          endpointLabel.scale.set(1.05, 0.175, 1)
          endpointLabel.center.set(0.5, 0)
          endpoint.add(endpointLabel)
        }
      }
      marker.add(endpoint)
      const connector = new THREE.Line(new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(0, .015, 0), endpointOffset]),
        new THREE.LineDashedMaterial({ color: 0x0ea5e9, dashSize: .06, gapSize: .035, depthTest: false, depthWrite: false }))
      connector.computeLineDistances(); connector.renderOrder = 52; marker.add(connector)
    }
    scene.add(marker)
    markActivity()
    return () => {
      pendingGoalArrowRef.current = null
      pendingGoalVisualRef.current = null
      removeFrom(scene, marker)
      textures.forEach(texture => texture.dispose())
      markActivity()
    }
  }, [pendingGoal, pendingGoalLabel, plannedGoal, underlayDisplayZ, pendingGoalStatus, pendingGoalRadius, supportHeightM, mapFloors, explodedView])

  useEffect(() => {
    const arrow = pendingGoalArrowRef.current
    if (!arrow) return
    arrow.visible = pendingGoalYaw !== undefined
    if (pendingGoalYaw !== undefined) arrow.setDirection(new THREE.Vector3(Math.cos(pendingGoalYaw), 0, -Math.sin(pendingGoalYaw)))
    markActivity()
  }, [pendingGoalYaw, pendingGoal, pendingGoalLabel, plannedGoal, underlayDisplayZ, pendingGoalStatus, pendingGoalRadius, supportHeightM, mapFloors, explodedView])

  useEffect(() => {
    const scene = sceneRef.current
    if (!scene || routeDraftPoints.length === 0) return
    const { group, textures } = createRouteDraftLayer(routeDraftPoints, {
      supportHeightM,
      cloudMinZ,
      cloudMaxZ,
      mapFloors,
      explodeGap: explodedView && !editingMap && (mapFloors?.length ?? 0) >= 2 ? DEFAULT_EXPLODE_GAP_M : 0,
      groundAt: (x, y, nearZ) => queryLocalGroundZ(savedMapRef.current?.visible ? savedMapRef.current : liveCloudRef.current, x, y, nearZ),
    })
    scene.add(group)
    markActivity()
    return () => { removeFrom(scene, group); textures.forEach(texture => texture.dispose()); markActivity() }
  }, [routeDraftPoints, supportHeightM, cloudMinZ, cloudMaxZ, mapFloors, explodedView, editingMap])

  useEffect(() => {
    const ribbon = previewRibbonRef.current
    if (!ribbon) return
    ribbon.setTone(pendingGoalStatus)
    if (!previewPath || previewPath.length < 2) {
      if (ribbon.update([], false)) markActivity()
      return
    }
    const shift = trajectoryZShift(previewPath, robotModel, robotValid, robotX, robotY, robotZ)
    if (ribbon.update(previewPath, true, shift, robotCorridorWidth)) markActivity()
  }, [previewPath, pendingGoalStatus, robotModel, robotValid, robotX, robotY, robotZ, robotCorridorWidth])

  // Bot-proposed navigation target beacon, multi-step Recipe markers, and frameless preview ribbon
  useEffect(() => {
    const scene = sceneRef.current
    const agentRibbon = agentRibbonRef.current
    const recipeList = agentRecipePoints ?? []
    if (!scene || (!agentGoal && recipeList.length === 0)) {
      agentRibbon?.update([], false)
      return
    }
    const group = new THREE.Group()
    const textures: THREE.CanvasTexture[] = []

    const stateColors: Record<string, { hex: number; label: string }> = {
      awaiting: { hex: 0xf59e0b, label: '#fcd34d' },
      running: { hex: 0x38bdf8, label: '#7dd3fc' },
      done: { hex: 0x10b981, label: '#6ee7b7' },
      failed: { hex: 0xef4444, label: '#fca5a5' },
      denied: { hex: 0xef4444, label: '#fca5a5' },
      cancelled: { hex: 0x94a3b8, label: '#cbd5e1' },
      pending: { hex: 0x94a3b8, label: '#cbd5e1' },
    }

    const recipePositions: THREE.Vector3[] = []
    for (const marker of recipeList) {
      const palette = stateColors[marker.state] ?? stateColors.running
      const [mx, my, mz] = lingtuToThree([marker.x, marker.y, (marker.z ?? robotPosRef.current.z) + 0.06])
      const pos = new THREE.Vector3(mx, my, mz)
      recipePositions.push(pos)

      const nodeGroup = new THREE.Group()
      nodeGroup.position.copy(pos)
      const outerRadius = marker.state === 'awaiting' ? 0.30 : 0.24
      const innerRadius = marker.state === 'awaiting' ? 0.22 : 0.17
      const ring = new THREE.Mesh(
        new THREE.RingGeometry(innerRadius, outerRadius, 36),
        new THREE.MeshBasicMaterial({ color: palette.hex, transparent: true, opacity: 0.92, side: THREE.DoubleSide, depthTest: false, depthWrite: false }),
      )
      ring.rotation.x = -Math.PI / 2
      ring.renderOrder = 51
      nodeGroup.add(ring)

      const dot = new THREE.Mesh(
        new THREE.SphereGeometry(0.068, 16, 12),
        new THREE.MeshBasicMaterial({ color: palette.hex, depthTest: false, depthWrite: false }),
      )
      dot.renderOrder = 52
      nodeGroup.add(dot)

      const prefix = marker.state === 'awaiting' ? `#${marker.stepIndex} 待确认 · ` : `#${marker.stepIndex} `
      const label = makeGoalLabel(`${prefix}${marker.title}`.slice(0, 18), palette.label, textures)
      if (label) {
        label.position.y = 0.36
        label.scale.set(1.38, 0.22, 1)
        label.center.set(0.5, 0)
        nodeGroup.add(label)
      }
      group.add(nodeGroup)
    }

    if (recipePositions.length >= 2) {
      const lineGeo = new THREE.BufferGeometry().setFromPoints(recipePositions)
      const lineMat = new THREE.LineDashedMaterial({
        color: 0x38bdf8,
        dashSize: 0.14,
        gapSize: 0.08,
        transparent: true,
        opacity: 0.85,
        depthTest: false,
        depthWrite: false,
      })
      const line = new THREE.Line(lineGeo, lineMat)
      line.computeLineDistances()
      line.renderOrder = 50
      group.add(line)
    }

    const coveredByRecipe = Boolean(
      agentGoal && recipeList.some(m => Math.hypot(m.x - agentGoal.x, m.y - agentGoal.y) < 0.1),
    )
    if (agentGoal && !coveredByRecipe) {
      const [tx, ty, tz] = lingtuToThree([agentGoal.x, agentGoal.y, (agentGoal.z ?? robotPosRef.current.z) + 0.06])
      const single = new THREE.Group()
      single.position.set(tx, ty, tz)
      const ring = new THREE.Mesh(
        new THREE.RingGeometry(0.22, 0.29, 36),
        new THREE.MeshBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.9, side: THREE.DoubleSide, depthTest: false, depthWrite: false }),
      )
      ring.rotation.x = -Math.PI / 2
      ring.renderOrder = 51
      single.add(ring)
      const dot = new THREE.Mesh(
        new THREE.SphereGeometry(0.065, 16, 12),
        new THREE.MeshBasicMaterial({ color: 0x7dd3fc, depthTest: false, depthWrite: false }),
      )
      dot.renderOrder = 52
      single.add(dot)
      const label = makeGoalLabel(agentGoal.label || 'Bot 目标', '#7dd3fc', textures)
      if (label) {
        label.position.y = 0.34
        label.scale.set(1.2, 0.2, 1)
        label.center.set(0.5, 0)
        single.add(label)
      }
      group.add(single)
    }

    scene.add(group)
    markActivity()
    return () => {
      removeFrom(scene, group)
      textures.forEach(texture => texture.dispose())
      markActivity()
    }
  }, [agentGoal, agentRecipePoints])

  useEffect(() => {
    const agentRibbon = agentRibbonRef.current
    if (!agentRibbon) return
    if (agentPreviewPath && agentPreviewPath.length >= 2 && (agentGoal || (agentRecipePoints?.length ?? 0) > 0)) {
      const shift = trajectoryZShift(agentPreviewPath, robotModel, robotValid, robotX, robotY, robotZ)
      if (agentRibbon.update(agentPreviewPath, true, shift, robotCorridorWidth)) markActivity()
    } else if (agentRibbon.update([], false)) {
      markActivity()
    }
  }, [agentGoal, agentRecipePoints, agentPreviewPath, robotModel, robotValid, robotX, robotY, robotZ, robotCorridorWidth])

  useEffect(() => {
    const scene = sceneRef.current
    if (!scene) return
    if (mappingObservationVisible && mappingObservation?.status === 'ready') {
      const { layer } = mappingObservation
      const transform = `${gridTransformKey(layer)}:${layer.origin[2]}:${layer.producer_boot_id}:${layer.reset_epoch}`
      if (mappingObservationRef.current?.userData.gridB64 === layer.grid_b64
        && mappingObservationRef.current.userData.transform === transform) return
      disposeGroupedMesh(scene, mappingObservationRef.current)
      const mesh = createMappingObservationLayer(mappingObservation)
      mappingObservationRef.current = mesh
      if (mesh) {
        mesh.userData.gridB64 = layer.grid_b64
        mesh.userData.transform = transform
        scene.add(mesh._group ?? mesh)
      }
      markActivity()
    } else {
      if (mappingObservationRef.current) markActivity()
      disposeGroupedMesh(scene, mappingObservationRef.current)
      mappingObservationRef.current = null
    }
  }, [mappingObservation, mappingObservationVisible])

  useEffect(() => {
    const mesh = mappingObservationRef.current
    if (mesh && observationDisplayZ !== undefined) {
      (mesh._group ?? mesh).position.y = observationDisplayZ
      markActivity()
    }
  }, [observationDisplayZ, mappingObservation, mappingObservationVisible])

  useEffect(() => {
    const scene = sceneRef.current
    if (!scene) return
    if (layers.elevation && elevationState.status === 'ready') {
      const { layer } = elevationState
      const transform = elevationTransformKey(layer, elevationState.minZ, elevationState.maxZ)
      if (elevationMeshRef.current?.userData.gridB64 === layer.grid_b64
        && elevationMeshRef.current.userData.transform === transform) return
    }
    if (elevationMeshRef.current) markActivity()
    disposeGroupedMesh(scene, elevationMeshRef.current)
    elevationMeshRef.current = null
    if (!layers.elevation || elevationState.status !== 'ready') return
    const mesh = createElevationLayer(elevationState)
    if (!mesh) return
    const { layer } = elevationState
    mesh.userData.gridB64 = layer.grid_b64
    mesh.userData.transform = elevationTransformKey(layer, elevationState.minZ, elevationState.maxZ)
    scene.add(mesh._group ?? mesh)
    elevationMeshRef.current = mesh
    markActivity()
  }, [elevationState, layers.elevation])

  useEffect(() => {
    const scene = sceneRef.current
    if (!scene) return
    if (layers.nativeTraversability && nativeTraversabilityState.status === 'ready') {
      const { event } = nativeTraversabilityState
      const transform = `${event.grid_b64}:${event.reset_epoch}:${event.sequence}`
      if (nativeTraversabilityMeshRef.current?.userData.transform === transform) return
    }
    if (nativeTraversabilityMeshRef.current) markActivity()
    disposeGroupedMesh(scene, nativeTraversabilityMeshRef.current)
    nativeTraversabilityMeshRef.current = null
    if (!layers.nativeTraversability || nativeTraversabilityState.status !== 'ready') return
    const mesh = createNativeTraversabilityLayer(nativeTraversabilityState)
    if (!mesh) return
    const { event } = nativeTraversabilityState
    mesh.userData.transform = `${event.grid_b64}:${event.reset_epoch}:${event.sequence}`
    scene.add(mesh._group ?? mesh)
    nativeTraversabilityMeshRef.current = mesh
    markActivity()
  }, [nativeTraversabilityState, layers.nativeTraversability])

  useEffect(() => {
    const mesh = nativeTraversabilityMeshRef.current
    if (mesh && riskDisplayZ !== undefined) {
      (mesh._group ?? mesh).position.y = riskDisplayZ
      markActivity()
    }
  }, [riskDisplayZ, nativeTraversabilityState, layers.nativeTraversability])

  useEffect(() => {
    const scene = sceneRef.current
    if (!scene) return
    if (localPlannerRef.current) markActivity()
    disposeLocalPlannerDiagnosticLayer(scene, localPlannerRef.current)
    localPlannerRef.current = null
    if (!layers.localPlanner || (safetyView === 'slice' && !robotValid)) return
    const group = createLocalPlannerDiagnosticLayer(localPlannerSnapshot, safetyView === 'slice' ? robotPosRef.current.z : undefined)
    if (!group) return
    scene.add(group)
    localPlannerRef.current = group
    markActivity()
    return () => {
      if (localPlannerRef.current === group) {
        disposeLocalPlannerDiagnosticLayer(scene, group)
        localPlannerRef.current = null
        markActivity()
      }
    }
  }, [localPlannerSnapshot, layers.localPlanner, safetyView, robotValid])

  useEffect(() => {
    const scene = sceneRef.current
    if (!scene) return
    if (savedMapRef.current) {
      if (displayMapFlat && updateSavedMapLayer(savedMapRef.current, displayMapFlat, SAVED_MAP_Z_FLOOR, SAVED_MAP_Z_CEIL)) {
        markActivity()
        return
      }
      scene.remove(savedMapRef.current)
      savedMapRef.current.geometry.dispose()
        ; (savedMapRef.current.material as THREE.Material).dispose()
      savedMapRef.current = null
    }
    const points = createSavedMapLayer(displayMapFlat, SAVED_MAP_Z_FLOOR, SAVED_MAP_Z_CEIL, undefined, pointSizeRef.current)
    if (!points) return
    scene.add(points)
    savedMapRef.current = points
    markActivity()
  }, [displayMapFlat])

  useEffect(() => {
    if (savedMapRef.current) {
      savedMapRef.current.visible = savedMapVisible
      markActivity()
    }
  }, [savedMapVisible, displayMapFlat])

  // Structural / textured glTF 2.0 scene layer (cached across visibility toggles).
  useEffect(() => {
    const scene = sceneRef.current
    if (!scene) return
    const meshUrl = sceneAssets?.has_mesh ? sceneAssets.mesh_url : null
    const coordFrame = sceneAssets?.coordinate_frame ?? 'gltf_yup'
    const visible = Boolean(meshUrl && layers.structuralMesh && !editingMap)

    if (!meshUrl) {
      if (structuralMeshRef.current) {
        structuralMeshRef.current.dispose(scene)
        structuralMeshRef.current = null
        structuralMeshRootRef.current = null
      }
      return
    }
    if (structuralMeshRef.current && structuralMeshRef.current.url === meshUrl) {
      structuralMeshRef.current.setVisible(visible)
      structuralMeshRootRef.current = structuralMeshRef.current.root
      markActivity()
      return
    }
    if (structuralMeshRef.current) {
      structuralMeshRef.current.dispose(scene)
      structuralMeshRef.current = null
      structuralMeshRootRef.current = null
      markActivity()
    }
    if (!visible) return

    let disposed = false
    const abort = new AbortController()
    void loadStructuralMeshLayer(meshUrl, coordFrame, abort.signal)
      .then(layer => {
        if (disposed || sceneRef.current !== scene) {
          layer.dispose(scene)
          return
        }
        layer.setVisible(true)
        scene.add(layer.root)
        structuralMeshRef.current = layer
        structuralMeshRootRef.current = layer.root
        markActivity()
      })
      .catch(() => { /* Keep point cloud usable if optional mesh fails to load. */ })
    return () => {
      disposed = true
      abort.abort()
    }
  }, [sceneAssets?.has_mesh, sceneAssets?.mesh_url, sceneAssets?.coordinate_frame, layers.structuralMesh, editingMap])

  // 3D Gaussian Splatting scene layer (cached across visibility toggles).
  useEffect(() => {
    const scene = sceneRef.current
    if (!scene) return
    const splatUrl = sceneAssets?.has_splat ? sceneAssets.splat_url : null
    const coordFrame = sceneAssets?.coordinate_frame ?? 'gltf_yup'
    const visible = Boolean(splatUrl && layers.splatScene && !editingMap)

    if (!splatUrl) {
      if (splatLayerRef.current) {
        splatLayerRef.current.dispose(scene)
        splatLayerRef.current = null
      }
      return
    }
    if (splatLayerRef.current && splatLayerRef.current.url === splatUrl) {
      splatLayerRef.current.setVisible(visible)
      markActivity()
      return
    }
    if (splatLayerRef.current) {
      splatLayerRef.current.dispose(scene)
      splatLayerRef.current = null
      markActivity()
    }
    if (!visible) return

    let disposed = false
    const abort = new AbortController()
    void loadGaussianSplatLayer(splatUrl, coordFrame, abort.signal)
      .then(layer => {
        if (disposed || sceneRef.current !== scene) {
          layer.dispose(scene)
          return
        }
        layer.setVisible(true)
        scene.add(layer.mesh)
        splatLayerRef.current = layer
        markActivity()
      })
      .catch(() => { /* Keep point cloud usable if optional splat fails to load. */ })
    return () => {
      disposed = true
      abort.abort()
    }
  }, [sceneAssets?.has_splat, sceneAssets?.splat_url, sceneAssets?.coordinate_frame, layers.splatScene, editingMap])

  useEffect(() => {
    const scene = sceneRef.current
    if (!scene) return
    removeFrom(scene, noGoRef.current)
    noGoRef.current = noGoRegions?.length ? createNoGoLayer(noGoRegions) : null
    if (noGoRef.current) scene.add(noGoRef.current)
    markActivity()
    return () => { removeFrom(scene, noGoRef.current); noGoRef.current = null; markActivity() }
  }, [noGoRegions])

  useEffect(() => {
    const scene = sceneRef.current
    if (!scene) return
    removeFrom(scene, glassRef.current)
    glassRef.current = glassBarriers?.length ? createGlassBarrierLayer(glassBarriers) : null
    if (glassRef.current) scene.add(glassRef.current)
    markActivity()
    return () => { removeFrom(scene, glassRef.current); glassRef.current = null; markActivity() }
  }, [glassBarriers])

  useEffect(() => {
    const scene = sceneRef.current
    if (!scene || !supportMap) return
    const layer = createSupportLayer(supportMap)
    scene.add(layer)
    markActivity()
    return () => { removeFrom(scene, layer); markActivity() }
  }, [supportMap])

  useEffect(() => {
    const height = cloudHeightRef.current
    const target = {
      minZ: !editingMap && cloudMinZ != null && Number.isFinite(cloudMinZ) ? cloudMinZ : null,
      maxZ: !editingMap && cloudMaxZ != null && Number.isFinite(cloudMaxZ) ? cloudMaxZ : null,
    }
    const epochChanged = height.poseEpoch !== poseEpoch || height.savedMapEpoch !== savedMapEpoch
    const styleChanged = height.style !== cloudHeightStyle
    if (epochChanged || styleChanged || target.minZ !== height.target.minZ || target.maxZ !== height.target.maxZ) {
      const snap = epochChanged || styleChanged || (target.minZ == null) !== (height.current.minZ == null)
        || (target.maxZ == null) !== (height.current.maxZ == null)
        || window.matchMedia('(prefers-reduced-motion: reduce)').matches
      height.from = height.current
      height.target = target
      height.startedAt = performance.now()
      height.moving = !snap
      if (snap) height.current = target
      height.poseEpoch = poseEpoch
      height.savedMapEpoch = savedMapEpoch
      height.style = cloudHeightStyle
      markActivity()
    }
    for (const points of [savedMapRef.current, liveCloudRef.current, scanCloudRef.current]) {
      updateCloudHeightRange(points, height.current.minZ, height.current.maxZ, height.style)
    }
    if (keyframeMapRef.current) {
      const kfPlanes: THREE.Plane[] = []
      if (height.current.minZ != null) kfPlanes.push(new THREE.Plane(new THREE.Vector3(0, 1, 0), -height.current.minZ))
      if (height.current.maxZ != null) kfPlanes.push(new THREE.Plane(new THREE.Vector3(0, -1, 0), height.current.maxZ))
      keyframeMapRef.current.material.clippingPlanes = kfPlanes.length ? kfPlanes : null
    }
    // Keep structural mesh sliced in lockstep with the point-cloud elevation window.
    const meshRoot = structuralMeshRef.current?.root
    if (meshRoot) {
      const planes: THREE.Plane[] = []
      if (height.current.minZ != null) planes.push(new THREE.Plane(new THREE.Vector3(0, 1, 0), -height.current.minZ))
      if (height.current.maxZ != null) planes.push(new THREE.Plane(new THREE.Vector3(0, -1, 0), height.current.maxZ))
      meshRoot.traverse(node => {
        const mesh = node as THREE.Mesh
        if (!mesh.material) return
        const mats = Array.isArray(mesh.material) ? mesh.material : [mesh.material]
        for (const mat of mats) {
          mat.clippingPlanes = planes.length ? planes : null
        }
      })
    }
  }, [cloudMinZ, cloudMaxZ, cloudHeightStyle, poseEpoch, savedMapEpoch, displayMapFlat, cloud, scanCloud, layers.cloud, layers.structuralMesh, scanVisible, liveCloudFrameAllowed, scanFrameAligned, pointSize, editingMap])

  useEffect(() => {
    pointSizeRef.current = pointSize
    updateSavedMapPointSize(savedMapRef.current, pointSize)
    keyframeMapRef.current?.setPointSize(pointSize)
    markActivity()
  }, [pointSize])

  useEffect(() => {
    const heightCoded = cloudColorMode !== 'neutral'
    const nextHex = heightCoded ? 0xffffff : 0xc3c6c9
    for (const points of [savedMapRef.current, liveCloudRef.current]) {
      if (!points) continue
      const material = points.material as THREE.PointsMaterial
      if (material.color.getHex() !== nextHex) material.color.setHex(nextHex)
      if (material.vertexColors !== heightCoded) {
        material.vertexColors = heightCoded
        material.needsUpdate = true
      }
    }
    markActivity()
  }, [cloudColorMode, displayMapFlat, cloud, layers.cloud, liveCloudFrameAllowed, pointSize])

  const liveCloudHeightRange = useMemo(() => {
    const count = Math.min(cloud.count, Math.floor(cloud.positions.length / 3))
    if (count < 8) return null
    const range = cloudColorRangeAt(cloud.positions.subarray(0, count * 3), 3, 1)
    return range && range.max > range.min + 0.05 ? range : null
  }, [cloud.count, cloud.positions])

  useEffect(() => {
    const heightCoded = cloudColorMode !== 'neutral'
    const palette = cloudColorMode === 'structure' ? 'structure' : 'height'
    const range = cloudColorRange ?? liveCloudHeightRange
    for (const object of [savedMapRef.current, liveCloudRef.current]) {
      if (!object) continue
      setHeightColorRange(object.material as THREE.Material,
        range?.min ?? CLOUD_HEIGHT_MIN, range?.max ?? CLOUD_HEIGHT_MAX,
        heightCoded, palette, darkTheme)
    }
    if (keyframeMapRef.current) {
      setHeightColorRange(keyframeMapRef.current.material,
        range?.min ?? CLOUD_HEIGHT_MIN, range?.max ?? CLOUD_HEIGHT_MAX,
        heightCoded, palette, darkTheme)
    }
    markActivity()
  }, [cloudColorRange, liveCloudHeightRange, cloudColorMode, darkTheme, displayMapFlat, cloud, layers.cloud, liveCloudFrameAllowed, keyframeMapActive, pointSize])

  // Sync GPU floor elevations & explode offset AFTER createSavedMapLayer mounts savedMapRef so per-floor coloring works on initial load.
  useEffect(() => {
    const canExplode = Boolean(explodedView && !editingMap && (mapFloors?.length ?? 0) >= 2)
    const targetGap = canExplode ? DEFAULT_EXPLODE_GAP_M : 0
    const anim = explodeAnimRef.current
    if (Math.abs(targetGap - anim.target) > 1e-4) {
      const reduced = typeof window !== 'undefined'
        && typeof window.matchMedia === 'function'
        && window.matchMedia('(prefers-reduced-motion: reduce)').matches
      anim.from = anim.current
      anim.target = targetGap
      anim.startedAt = performance.now()
      anim.moving = !reduced
      if (reduced) {
        anim.current = targetGap
        explodeGapRef.current = targetGap
      }
      markActivity()
    }
    const gap = explodeAnimRef.current.current
    for (const pts of [savedMapRef.current, liveCloudRef.current]) {
      if (pts) setCloudFloorExplode(pts.material as THREE.Material, mapFloors, gap, lodStrideRef.current)
    }
    if (keyframeMapRef.current) {
      setCloudFloorExplode(keyframeMapRef.current.material, mapFloors, gap, lodStrideRef.current)
    }
    if (scanCloudRef.current) setCloudFloorExplode(scanCloudRef.current.material as THREE.Material, mapFloors, gap, 1)
    for (const ribbon of [globalPathPoolRef.current, localPathPoolRef.current, previewRibbonRef.current, agentRibbonRef.current]) {
      ribbon?.setFloorExplode(mapFloors, gap)
    }
    markActivity()
  }, [explodedView, editingMap, mapFloors, displayMapFlat, cloud, scanCloud, layers.cloud, scanVisible])

  useEffect(() => {
    const scene = sceneRef.current
    if (!scene || !editingMap || !savedMapVisible) return
    const group = new THREE.Group()
    const selection = editSelection
    if (selection) group.add(createMapEditBox(selection))
    const displayed = savedMapRef.current?.geometry.getAttribute('position')
    if (selection && displayed) {
      const selected: number[] = []
      for (let i = 0; i < displayed.count; i++) {
        const x = displayed.getX(i), z = displayed.getY(i), y = -displayed.getZ(i)
        if (pointInMapEditBounds(x, y, z, selection)) selected.push(x, y, z)
      }
      const highlight = createSavedMapLayer(selected, SAVED_MAP_Z_FLOOR, SAVED_MAP_Z_CEIL, undefined, pointSize * 1.15)
      if (highlight) {
        const material = highlight.material as THREE.PointsMaterial
        material.vertexColors = false
        material.color.setHex(0xe6b96d)
        material.depthTest = false
        highlight.renderOrder = 54
        group.add(highlight)
      }
    }
    if (editView === 'draft' && editShowDeleted && editOperations?.length && savedMapFlat) {
      const removed: number[] = editPreview ? [...editPreview.preview_removed] : []
      if (editOperations.every(isMapCrop)) for (let i = 0; i + 2 < savedMapFlat.length; i += 3) {
        if (!mapEditKeepsPoint(savedMapFlat[i], savedMapFlat[i + 1], savedMapFlat[i + 2], editOperations)) {
          removed.push(savedMapFlat[i], savedMapFlat[i + 1], savedMapFlat[i + 2])
        }
      }
      const deleted = createSavedMapLayer(removed, SAVED_MAP_Z_FLOOR, SAVED_MAP_Z_CEIL, undefined, pointSize)
      if (deleted) {
        const material = deleted.material as THREE.PointsMaterial
        material.vertexColors = false
        material.color.setHex(0xd79883)
        material.opacity = 0.25
        group.add(deleted)
      }
    }
    scene.add(group)
    markActivity()
    return () => { removeFrom(scene, group); markActivity() }
  }, [editingMap, editSelection, editOperations, editView, editShowDeleted, editPreview, displayMapFlat, savedMapFlat, savedMapVisible, pointSize])

  useEffect(() => {
    const scene = sceneRef.current
    if (!scene) return
    if (sgGroupRef.current) {
      removeFrom(scene, sgGroupRef.current)
      sgTexturesRef.current.forEach(t => t.dispose())
      sgGroupRef.current = null
      sgTexturesRef.current = []
      markActivity()
    }
    if (!layers.semanticObjects || !sceneGraph?.objects?.length) return
    const { group, textures } = createSemanticSceneGraphLayer(sceneGraph)
    scene.add(group)
    sgGroupRef.current = group
    sgTexturesRef.current = textures
    markActivity()
  }, [sceneGraph, layers.semanticObjects])

  useEffect(() => {
    const scene = sceneRef.current
    if (!scene) return
    const { group, textures } = createStairAnnotationsLayer(stairAnnotations, stairDraft)
    scene.add(group)
    markActivity()
    return () => { removeFrom(scene, group); textures.forEach(texture => texture.dispose()); markActivity() }
  }, [stairAnnotations, stairDraft])

  return (
    <div
      ref={mountRef}
      {...pointers.handlers}
      style={{
        width: '100%', height: '100%', position: 'relative',
        cursor: rulerMode || stairTool || mapEdit?.selecting || (!mapEdit && onPendingGoal) ? 'crosshair' : 'grab',
        touchAction: stairTool || mapEdit?.selecting || pointers.goalGestureEnabled ? 'none' : undefined,
      }}
    >
      <div ref={stairSelectionRef} aria-hidden="true" style={{
        display: 'none', position: 'absolute', pointerEvents: 'none',
        border: '1px solid #78b8df', background: 'rgba(120,184,223,0.12)', zIndex: 3,
      }} />
      <div
        ref={egoPillRef}
        role="status"
        aria-live="polite"
        aria-hidden={!egoCausalStatus}
        data-ego-causal={egoCausalStatus?.tone ?? 'position'}
        style={{
          position: 'absolute', left: 0, top: 0, zIndex: 14, pointerEvents: 'none',
          opacity: 0, willChange: 'transform, opacity',
          display: robotValid && layers.robot ? 'inline-flex' : 'none', alignItems: 'center', gap: 6,
          padding: '4px 10px', borderRadius: 999,
          background: 'var(--hud-surface-elevated)',
          backdropFilter: 'blur(var(--hud-blur)) saturate(120%)',
          WebkitBackdropFilter: 'blur(var(--hud-blur)) saturate(120%)',
          boxShadow: 'var(--hud-shadow)', color: 'var(--hud-fg)',
          fontSize: 12, fontWeight: 600, letterSpacing: '0.01em', whiteSpace: 'nowrap',
          transition: 'opacity 140ms ease',
        }}
      >
        <span
          aria-hidden="true"
          style={{
            width: 6, height: 6, borderRadius: '50%', flexShrink: 0,
            background: egoCausalStatus?.tone === 'danger' ? 'var(--hud-danger)'
              : egoCausalStatus?.tone === 'amber' ? 'var(--hud-warn)' : 'var(--hud-ok)',
          }}
        />
        <span>{egoCausalStatus?.label ?? ['机器人', mapFloors?.find(floor => floor.index === robotFloorIndex)?.label].filter(Boolean).join(' ')}</span>
      </div>
      <div ref={robotLoadStatusRef} role="status"
        style={{
          position: 'absolute', bottom: 12, left: 12, zIndex: 2, pointerEvents: 'none',
          color: 'var(--text)', background: 'var(--bg-layer-1)', borderRadius: 6, fontSize: 12,
        }} />
    </div>
  )
}))
