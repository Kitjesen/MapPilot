/**
 * Scene3D — Three.js 3D map visualization
 *
 * Coordinate mapping:
 *   World (LingTu): X forward, Y left, Z up
 *   Three.js:       X right, Y up,      Z toward camera
 *   → Three.js pos = (worldX, worldZ_height, -worldY)
 */
import { useRef, useEffect, useMemo, forwardRef, useImperativeHandle, memo } from 'react'
import * as THREE from 'three'
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js'
import { createSupportLayer } from './scene3d/layers/supportLayer.ts'
import type { SurfaceMap } from '../services/surfaceMap.ts'
import { projectScenePath, projectScenePose, scanCanStandAlone } from '../services/sceneTelemetry.ts'
import { mapProjectionDisplayZ, riskProjectionDisplayZ } from '../services/mapProjectionHeight.ts'
import type { MappingObservationState } from '../services/mappingObservation.ts'
import { createMappingObservationLayer } from './scene3d/layers/mappingObservationLayer.ts'
import { setHeightColorRange } from './scene3d/layers/heightColor.ts'
import { createNoGoLayer } from './scene3d/layers/noGoLayer.ts'
import type { NoGoRegion } from '../services/noGo.ts'
import { CLOUD_HEIGHT_MIN, CLOUD_HEIGHT_MAX } from '../services/cloudHeightColor.ts'
import { pcdCameraDistance } from '../services/pcdPreview.ts'
import type { GoalPickMode } from './scene3d/goalPicking.ts'
import {
  attachOrbitGoalMarker,
  createActiveGoalMarker,
  createHoverGoalReticle,
  GOAL_MARKER_COLORS,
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
import { cloudFrameSharesSavedMapFrame, cloudFramesShareCoordinateEpoch } from '../workers/cloudDecoderCore.ts'
import { createNativeTraversabilityLayer, type NativeTraversabilityLayerState } from './scene3d/layers/traversabilityLayer.ts'
import { createElevationLayer, type ElevationLayerState } from './scene3d/layers/elevationLayer.ts'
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
import { lingtuToThree, lingtuQuaternionToThree } from '../services/coordinateFrame.ts'
import { createThunderV4Model } from './scene3d/robot/thunderV4Model'
import { createGo2Model, type Go2Model } from './scene3d/robot/go2Model.ts'
import type { JointTelemetryStream } from '../services/jointTelemetryStream.ts'
import type { MotionTelemetryStream } from '../services/motionTelemetryStream.ts'
import { createSafetyEnvelope, type SafetyEnvelope } from './scene3d/layers/safetyEnvelope.ts'
import { PoseInterpolation } from './scene3d/robot/poseInterpolation.ts'
import { PATH_COLORS, PathDisplayPool } from './scene3d/layers/pathDisplay.ts'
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
import { useScenePointers } from './scene3d/useScenePointers.ts'

export interface Scene3DHandle {
  focusPoint(x: number, y: number, z: number): void
  resetCamera(): void
  topView(height?: number): void
  fitMap(): void
  mapEditView(view: MapEditView): void
}

export interface Scene3DLayers {
  grid: boolean
  cloud: boolean
  trail: boolean
  path: boolean
  goal: boolean
  robot: boolean
  elevation: boolean
  nativeTraversability: boolean
  localPlanner: boolean
}

export interface Scene3DProps {
  cloud: BinaryCloud
  scanCloud?: BinaryCloud | null
  savedMapFlat?: Float32Array | number[]
  savedMapFrameId?: string | null
  savedMapEpoch?: number | null
  savedMapVisible?: boolean
  noGoRegions?: readonly NoGoRegion[]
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
  cloudColorMode?: 'height' | 'neutral'
  cloudMinZ?: number | null
  cloudMaxZ?: number | null
  cloudHeightStyle?: CloudHeightStyle
  pointSize: number
  onPendingGoal?: (x: number, y: number, z?: number, mode?: GoalPickMode) => { x: number; y: number; z?: number } | void
  goalPickMode?: GoalPickMode
  onRelocalize?: (x: number, y: number) => void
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
  routeDraftPoints?: Array<{ x: number; y: number; z: number }>
  stairAnnotations?: StairAnnotation[]
  stairDraft?: StairDraft | null
  stairTool?: StairTool
  onStairBounds?: (bounds: Bounds) => void
  onStairPoint?: (point: XYZ) => void
  mapEdit?: MapEditScene | null
  onMapEditBounds?: (bounds: Bounds) => void
  onMapEditAnchor?: (anchor: { x: number; y: number } | null) => void
}

const LIVE_SCAN_COLOR = 0xf1f5f9

export const Scene3D = memo(forwardRef<Scene3DHandle, Scene3DProps>(function Scene3D(
  {
    cloud, scanCloud, savedMapFlat, savedMapFrameId, savedMapEpoch, savedMapVisible = true,
    noGoRegions, supportMap, cloudColorRange, mappingObservation, mappingObservationVisible = false,
    scanVisible = true, elevationState, nativeTraversabilityState, sceneGraph,
    robotX, robotY, robotZ = 0, orientation, poseStampS, poseEpoch, robotModel,
    jointTelemetry, motionTelemetry, nativeLocalPathActive = false, showLocalPath = false,
    followRobot = false, robotValid, yaw, trail, path, localPath, localPlannerSnapshot,
    safetyEnvelope, safetyView = 'slice', layers, pointSize, cloudColorMode = 'height',
    cloudMinZ, cloudMaxZ, cloudHeightStyle = 'clip', onPendingGoal, goalPickMode = 'plane',
    onRelocalize, pendingGoal, pendingGoalYaw, pendingGoalStatus = 'pending',
    pendingGoalRadius = 0.45, hoverCoordsRef, plannedGoal = null, goalHeadingEditing = false,
    onGoalHeadingChange, onGoalHeadingComplete, pendingGoalLabel = '待确认目标',
    previewPath, routeDraftPoints = [], stairAnnotations = [], stairDraft, stairTool = null,
    onStairBounds, onStairPoint, mapEdit = null, onMapEditBounds, onMapEditAnchor,
  },
  ref,
) {
  const mountRef = useRef<HTMLDivElement>(null)
  const sceneRef = useRef<THREE.Scene | null>(null)
  const cameraRef = useRef<THREE.PerspectiveCamera | null>(null)
  const rendererRef = useRef<THREE.WebGLRenderer | null>(null)
  const noGoRef = useRef<THREE.Group | null>(null)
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

  // Persistent GPU pools & scene object refs
  const trailLineRef = useRef<THREE.Line | null>(null)
  const globalPathPoolRef = useRef<PathDisplayPool | null>(null)
  const localPathPoolRef = useRef<PathDisplayPool | null>(null)
  const robotRef = useRef<THREE.Group | null>(null)
  const go2Ref = useRef<Go2Model | null>(null)
  const jointTelemetryRef = useRef(jointTelemetry)
  const motionTelemetryRef = useRef(motionTelemetry)
  const lastMotionOdomSeqRef = useRef(-1)
  const lastMotionLocalPathSeqRef = useRef(-1)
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
  const gridRef = useRef<THREE.GridHelper | null>(null)
  const floorRef = useRef<THREE.Mesh | null>(null)
  const liveCloudRef = useRef<THREE.Points | null>(null)
  const scanCloudRef = useRef<THREE.Points | null>(null)
  const savedMapRef = useRef<THREE.Points | null>(null)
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
  const robotPosRef = useRef({ x: 0, y: 0, z: 0 })
  const poseInterpolationRef = useRef(new PoseInterpolation())
  const followRef = useRef(followRobot)
  const followAnchorRef = useRef<THREE.Vector3 | null>(null)
  const robotVisibleRef = useRef(false)
  const robotLoadStatusRef = useRef<HTMLDivElement>(null)

  const observationDisplayZ = mappingObservation?.status === 'ready'
    ? mapProjectionDisplayZ(mappingObservation.layer.origin[2], robotZ, robotModel, robotValid) : undefined
  const underlayDisplayZ = mappingObservationVisible ? observationDisplayZ : undefined
  const riskDisplayZ = nativeTraversabilityState.status === 'ready'
    ? riskProjectionDisplayZ(nativeTraversabilityState.event.origin[2], robotZ, robotModel, robotValid, underlayDisplayZ)
    : undefined

  const pointers = useScenePointers({
    cameraRef, rendererRef, controlsRef, gridRef, savedMapRef, liveCloudRef, scanCloudRef,
    hoverGoalRef, hoverCoordsRef, stairSelectionRef, pendingGoalRadiusRef, savedMapFlat,
    mapEdit, mapEditSourceBounds, stairTool, goalPickMode, mappingObservationVisible,
    observationDisplayZ, robotZ, pendingGoal, pendingGoalYaw, goalHeadingEditing,
    onPendingGoal, onRelocalize, onGoalHeadingChange, onGoalHeadingComplete,
    onMapEditBounds, onStairBounds, onStairPoint,
  })
  const mapEditPointerRef = pointers.mapEditPointerRef
  const goalHeadingPointerRef = pointers.goalHeadingPointerRef

  useImperativeHandle(ref, () => ({
    mapEditView(view) {
      const camera = cameraRef.current, controls = controlsRef.current
      const bounds = mapEditRef.current?.selection ?? mapEditBoundsRef.current
      if (!camera || !controls || !bounds) return
      frameMapEditView(camera, controls.target, bounds, view)
      controls.update()
    },
    focusPoint(x, y, z) {
      const camera = cameraRef.current, controls = controlsRef.current
      if (!camera || !controls) return
      const target = new THREE.Vector3(...lingtuToThree([x, y, z]))
      camera.position.add(target.clone().sub(controls.target))
      controls.target.copy(target)
      controls.update()
    },
    fitMap() {
      const camera = cameraRef.current, controls = controlsRef.current
      const raster = mappingObservationRef.current
      const points = raster ? raster._group ?? raster
        : (savedMapRef.current?.visible ? savedMapRef.current : liveCloudRef.current)
      if (!camera || !controls || !points) return
      const bounds = points instanceof THREE.Points
        ? visibleCloudBounds(points) : new THREE.Box3().setFromObject(points)
      if (bounds.isEmpty()) return
      const center = bounds.getCenter(new THREE.Vector3())
      const size = bounds.getSize(new THREE.Vector3())
      const radius = size.length() / 2
      const distance = Math.max(controls.minDistance, pcdCameraDistance(radius, camera.aspect))
      controls.maxDistance = Math.max(controls.maxDistance, distance * 1.2)
      camera.far = Math.max(camera.far, distance + radius * 2)
      camera.updateProjectionMatrix()
      camera.position.set(center.x, center.y + distance, center.z + 0.001)
      controls.target.copy(center)
      controls.update()
    },
    topView(height = 3.5) {
      const { x, y, z } = robotPosRef.current
      const [tx, ty, tz] = lingtuToThree([x, y, z])
      cameraRef.current?.position.set(tx, ty + height, tz + 0.001)
      if (controlsRef.current) {
        controlsRef.current.target.set(tx, ty, tz)
        controlsRef.current.update()
      }
    },
    resetCamera() {
      const { x, y, z } = robotPosRef.current
      const [tx, ty, tz] = lingtuToThree([x, y, z])
      cameraRef.current?.position.set(tx - 2.8, ty + 2.3, tz + 3.4)
      if (controlsRef.current) {
        controlsRef.current.target.set(tx, ty, tz)
        controlsRef.current.update()
      }
    },
  }), [])

  // ── Init Three.js engine once ────────────────────────────────────
  useEffect(() => {
    const mount = mountRef.current!
    let w = mount.clientWidth, h = mount.clientHeight

    const scene = new THREE.Scene()
    sceneRef.current = scene

    const camera = new THREE.PerspectiveCamera(48, w / h, 0.02, 500)
    camera.position.set(-3.8, 3.2, 4.8)
    camera.lookAt(0, 0, 0)
    cameraRef.current = camera

    const renderer = new THREE.WebGLRenderer({ antialias: true })
    renderer.localClippingEnabled = true
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2))
    renderer.setSize(w, h)
    renderer.toneMapping = THREE.ACESFilmicToneMapping
    renderer.toneMappingExposure = 1.15
    mount.appendChild(renderer.domElement)
    rendererRef.current = renderer

    const controls = new OrbitControls(camera, renderer.domElement)
    // Left drag selects a navigation goal; camera gestures must remain available.
    controls.mouseButtons.RIGHT = THREE.MOUSE.ROTATE
    controls.mouseButtons.MIDDLE = THREE.MOUSE.PAN
    controls.enableDamping = true
    controls.dampingFactor = 0.1
    controls.minDistance = 0.75
    controls.maxDistance = 120
    controls.maxPolarAngle = Math.PI * 0.475
    controlsRef.current = controls

    scene.add(new THREE.HemisphereLight(0xffffff, 0x888888, 2.1))
    const dir = new THREE.DirectionalLight(0xffffff, 2.0)
    dir.position.set(4, 7, 5)
    scene.add(dir)
    const rim = new THREE.DirectionalLight(0xffffff, 1.4)
    rim.position.set(-4, 2, -5)
    scene.add(rim)

    const grid = new THREE.GridHelper(100, 100, 0xb8c0cc, 0xe2e6ec)
    grid.position.y = -0.02
    scene.add(grid)
    gridRef.current = grid

    const majorGrid = new THREE.GridHelper(100, 20, 0x94a3b8, 0xcbd2dc)
    majorGrid.position.y = 0.001
    grid.add(majorGrid)

    grid.material.transparent = true
    majorGrid.material.transparent = true
    const syncSceneTheme = () => {
      scene.background = new THREE.Color(getComputedStyle(mount).getPropertyValue('--bg-layer-1').trim())
      const dark = document.documentElement.dataset.theme === 'dark'
      grid.material.opacity = dark ? 0.18 : 0.55
      majorGrid.material.opacity = dark ? 0.28 : 0.72
    }
    syncSceneTheme()
    const themeObserver = new MutationObserver(syncSceneTheme)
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

    const globalPool = new PathDisplayPool('global', 128)
    const localPool = new PathDisplayPool('local', 64)
    scene.add(globalPool.group, localPool.group)
    globalPathPoolRef.current = globalPool
    localPathPoolRef.current = localPool

    const posePosition = new THREE.Vector3()
    const followDelta = new THREE.Vector3()
    const animate = () => {
      rafRef.current = requestAnimationFrame(animate)
      const frameNowMs = performance.now()
      const height = cloudHeightRef.current
      if (height.moving) {
        const progress = (frameNowMs - height.startedAt) / 200
        height.current = interpolateCloudHeightRange(height.from, height.target, progress)
        height.moving = progress < 1
        for (const points of [savedMapRef.current, liveCloudRef.current, scanCloudRef.current]) {
          updateCloudHeightRange(points, height.current.minZ, height.current.maxZ, height.style)
        }
      }
      const joints = jointTelemetryRef.current?.getSnapshot()
      if (joints?.connected && joints.sample && go2Ref.current) {
        go2Ref.current.ingestJointState(joints.sample, frameNowMs)
        go2Ref.current.updateJointPose(frameNowMs)
      }
      // Consume high-rate odometry & local path directly from external stream (zero React re-renders).
      const motion = motionTelemetryRef.current?.getSnapshot()
      if (motion?.connected) {
        if (motion.odometrySeq !== lastMotionOdomSeqRef.current) {
          lastMotionOdomSeqRef.current = motion.odometrySeq
          if (robotValidRef.current && motion.odometry) {
            const projected = projectScenePose(motion.odometry)
            if (projected) {
              const sample = {
                x: projected.x,
                y: projected.y,
                z: projected.z ?? 0,
                yaw: projected.yaw ?? 0,
                orientation: projected.orientation,
                stampS: motion.odometry.ts ?? null,
                epoch: poseEpochRef.current,
              }
              poseInterpolationRef.current.update(sample, motion.odometryReceivedAtMs || frameNowMs)
              robotPosRef.current = sample
            }
          }
        }
        if (motion.localPathSeq !== lastMotionLocalPathSeqRef.current) {
          lastMotionLocalPathSeqRef.current = motion.localPathSeq
          if (!nativeLocalPathActiveRef.current && layersPathRef.current && showLocalPathRef.current && motion.localPath) {
            const pts = projectScenePath(motion.localPath.points ?? [], motion.localPath.frame_id)
            localPathPoolRef.current?.update(pts, true)
          }
        }
      }

      const pose = poseInterpolationRef.current.sample(frameNowMs)
      const robot = robotRef.current
      if (robot) robot.visible = robotVisibleRef.current && pose !== null
      if (pose) {
        const position = posePosition.set(...lingtuToThree([pose.x, pose.y, pose.z]))
        if (robot) {
          robot.position.copy(position)
          if (pose.orientation) robot.quaternion.fromArray(lingtuQuaternionToThree(pose.orientation)).normalize()
          else robot.rotation.set(0, pose.yaw, 0)
        }
        if (followRef.current && !stairToolRef.current && !mapEditRef.current && !goalHeadingPointerRef.current) {
          const previous = followAnchorRef.current
          const delta = followDelta.copy(position).sub(previous ?? controls.target)
          camera.position.add(delta)
          controls.target.add(delta)
          if (previous) previous.copy(position)
          else followAnchorRef.current = position.clone()
        }
      } else {
        followAnchorRef.current = null
      }
      if ((!stairToolRef.current || mapEditRef.current) && !mapEditPointerRef.current && !goalHeadingPointerRef.current) controls.update()
      const selection = mapEditRef.current?.selection
      const onAnchor = mapEditAnchorCallbackRef.current
      if (onAnchor) {
        const anchor = selection ? mapEditSelectionAnchor(camera,
          { width: mount.clientWidth, height: mount.clientHeight }, selection) : null
        const previous = mapEditAnchorRef.current
        if (anchor ? !previous || Math.abs(anchor.x - previous.x) > 2 || Math.abs(anchor.y - previous.y) > 2 : previous) {
          mapEditAnchorRef.current = anchor
          onAnchor(anchor)
        }
      }
      updateGoalBeaconVisuals(pendingGoalVisualRef.current, camera, frameNowMs)
      updateGoalBeaconVisuals(activeGoalVisualRef.current, camera, frameNowMs)
      renderer.render(scene, camera)
    }
    animate()

    const ro = new ResizeObserver(() => {
      const nw = mount.clientWidth, nh = mount.clientHeight
      w = nw; h = nh
      camera.aspect = nw / nh
      camera.updateProjectionMatrix()
      renderer.setSize(nw, nh)
    })
    ro.observe(mount)

    return () => {
      cancelAnimationFrame(rafRef.current)
      themeObserver.disconnect()
      ro.disconnect()
      controls.dispose()
      globalPool.dispose()
      localPool.dispose()
      globalPathPoolRef.current = null
      localPathPoolRef.current = null
      hoverGoalRef.current = null
      pendingGoalVisualRef.current = null
      activeGoalVisualRef.current = null
      activeGoalSpecRef.current = null
      for (const child of [...scene.children]) removeFrom(scene, child)
      renderer.dispose()
      if (mount.contains(renderer.domElement)) mount.removeChild(renderer.domElement)
    }
  }, [])

  // Sync ref mirrors for rAF loop
  useEffect(() => { jointTelemetryRef.current = jointTelemetry }, [jointTelemetry])
  useEffect(() => { motionTelemetryRef.current = motionTelemetry }, [motionTelemetry])
  useEffect(() => { poseEpochRef.current = poseEpoch }, [poseEpoch])
  useEffect(() => { robotValidRef.current = robotValid }, [robotValid])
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
    controls.maxPolarAngle = editingMap ? Math.PI / 2 : Math.PI * 0.475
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

  useEffect(() => { if (gridRef.current) gridRef.current.visible = layers.grid }, [layers.grid])

  useEffect(() => {
    const scene = sceneRef.current
    if (!scene) return
    if (!layers.cloud || !liveCloudFrameAllowed) {
      if (liveCloudRef.current) {
        disposeLiveCloudLayer(scene, liveCloudRef.current)
        liveCloudRef.current = null
      }
      return
    }
    liveCloudRef.current = upsertLiveCloudLayer(scene, liveCloudRef.current, cloud, pointSize, {
      color: 0xffffff, opacity: 0.98, pointSizeScale: 1.5, renderOrder: 6, vertexColors: true, heightColors: true,
    })
    if (liveCloudRef.current) (liveCloudRef.current.material as THREE.PointsMaterial).toneMapped = false
  }, [cloud, layers.cloud, liveCloudFrameAllowed, pointSize])

  useEffect(() => {
    const scene = sceneRef.current
    if (!scene) return
    if (!scanVisible || !liveCloudFrameAllowed || !scanCloud || !scanFrameAligned) {
      if (scanCloudRef.current) scanCloudRef.current.visible = false
      return
    }
    scanCloudRef.current = upsertLiveCloudLayer(scene, scanCloudRef.current, scanCloud, pointSize, {
      color: LIVE_SCAN_COLOR, opacity: 0.92, pointSizeScale: 1.05, renderOrder: 12, vertexColors: false,
    })
  }, [scanCloud, scanFrameAligned, scanVisible, liveCloudFrameAllowed, pointSize])

  useEffect(() => {
    const scene = sceneRef.current
    if (!scene) return
    if (trailLineRef.current) { removeFrom(scene, trailLineRef.current); trailLineRef.current = null }
    if (!layers.trail || trail.length < 2) return
    const pts = trail.map(([x, y, z]) => new THREE.Vector3(...lingtuToThree([x, y, (z ?? 0) + 0.02])))
    const line = new THREE.Line(
      new THREE.BufferGeometry().setFromPoints(pts),
      new THREE.LineBasicMaterial({ color: PATH_COLORS.trail, transparent: true, opacity: 0.78 }),
    )
    scene.add(line)
    trailLineRef.current = line
  }, [trail, layers.trail])

  // Pooled GPU path updates (fingerprint skips unchanged arrays, zero alloc/dispose).
  useEffect(() => {
    globalPathPoolRef.current?.update(path, layers.path)
  }, [path, layers.path])

  useEffect(() => {
    localPathPoolRef.current?.update(localPath, layers.path)
  }, [localPath, layers.path])

  // Robot model selection
  useEffect(() => {
    const scene = sceneRef.current
    if (!scene) return
    const go2 = robotModel === 'go2' ? createGo2Model() : null
    go2Ref.current = go2
    const robot = go2 ?? (robotModel === 'thunder_v4' ? createThunderV4Model() : createPoseMarker())
    const status = robotLoadStatusRef.current
    if (status) status.textContent = go2 ? '正在加载 Go2 模型…' : ''
    let disposed = false
    if (go2) void go2.ready.then(() => {
      if (disposed || !status) return
      status.textContent = go2.userData.loadState === 'error' ? 'Go2 模型加载失败' : ''
    })
    robot.visible = false
    scene.add(robot)
    robotRef.current = robot
    return () => {
      disposed = true
      go2?.cancelLoading()
      if (status) status.textContent = ''
      removeFrom(scene, robot)
      if (robotRef.current === robot) robotRef.current = null
      if (go2Ref.current === go2) go2Ref.current = null
    }
  }, [robotModel])

  useEffect(() => {
    const z = mappingObservationVisible && observationDisplayZ !== undefined ? observationDisplayZ
      : mapProjectionDisplayZ(0, robotZ, robotModel, robotValid)
    if (gridRef.current) gridRef.current.position.y = z - .012
    if (floorRef.current) floorRef.current.position.y = z - .012
  }, [mappingObservationVisible, observationDisplayZ, robotZ, robotModel, robotValid])

  useEffect(() => {
    const robot = robotRef.current
    if (!robot || !safetyEnvelope || !layers.localPlanner) return
    const envelope = createSafetyEnvelope(safetyEnvelope)
    robot.add(envelope)
    return () => {
      robot.remove(envelope)
      if (sceneRef.current) removeFrom(sceneRef.current, envelope)
    }
  }, [robotModel, safetyEnvelope, layers.localPlanner])

  useEffect(() => {
    robotVisibleRef.current = layers.robot && robotValid
    const pose = robotValid
      ? { x: robotX, y: robotY, z: robotZ, yaw, orientation, stampS: poseStampS, epoch: poseEpoch } : null
    poseInterpolationRef.current.update(pose, performance.now())
    if (robotRef.current && !robotVisibleRef.current) robotRef.current.visible = false
    if (pose) robotPosRef.current = pose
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
      }
      return
    }
    const last = path[path.length - 1]
    const nextZ = (last.z ?? 0) + 0.05
    const prev = activeGoalSpecRef.current
    if (goalRef.current && prev && prev.radius === pendingGoalRadius) {
      if (Math.abs(prev.x - last.x) > 1e-4 || Math.abs(prev.y - last.y) > 1e-4 || Math.abs(prev.z - nextZ) > 1e-4) {
        goalRef.current.position.set(...lingtuToThree([last.x, last.y, nextZ]))
        activeGoalSpecRef.current = { x: last.x, y: last.y, z: nextZ, radius: pendingGoalRadius }
      }
      return
    }
    if (goalRef.current) {
      removeFrom(scene, goalRef.current)
      goalRef.current = null
      activeGoalVisualRef.current = null
    }
    const visual = createActiveGoalMarker(pendingGoalRadius)
    visual.root.position.set(...lingtuToThree([last.x, last.y, nextZ]))
    scene.add(visual.root)
    goalRef.current = visual.root
    activeGoalVisualRef.current = visual
    activeGoalSpecRef.current = { x: last.x, y: last.y, z: nextZ, radius: pendingGoalRadius }
  }, [path, layers.goal, pendingGoalRadius])

  // Pending goal marker
  useEffect(() => {
    const scene = sceneRef.current
    if (!scene || !pendingGoal) return
    const marker = new THREE.Group()
    marker.position.set(...lingtuToThree([pendingGoal.x, pendingGoal.y,
      underlayDisplayZ !== undefined ? underlayDisplayZ + 0.012 : (pendingGoal.z ?? 0) + 0.05]))
    const referenceFloorY = gridRef.current?.position.y ?? 0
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
    return () => {
      pendingGoalArrowRef.current = null
      pendingGoalVisualRef.current = null
      removeFrom(scene, marker)
      textures.forEach(texture => texture.dispose())
    }
  }, [pendingGoal, pendingGoalLabel, plannedGoal, underlayDisplayZ, pendingGoalStatus, pendingGoalRadius])

  useEffect(() => {
    const arrow = pendingGoalArrowRef.current
    if (!arrow) return
    arrow.visible = pendingGoalYaw !== undefined
    if (pendingGoalYaw !== undefined) arrow.setDirection(new THREE.Vector3(Math.cos(pendingGoalYaw), 0, -Math.sin(pendingGoalYaw)))
  }, [pendingGoalYaw, pendingGoal, pendingGoalLabel, plannedGoal, underlayDisplayZ])

  useEffect(() => {
    const scene = sceneRef.current
    if (!scene || routeDraftPoints.length === 0) return
    const { group, textures } = createRouteDraftLayer(routeDraftPoints)
    scene.add(group)
    return () => { removeFrom(scene, group); textures.forEach(texture => texture.dispose()) }
  }, [routeDraftPoints])

  useEffect(() => {
    const scene = sceneRef.current
    if (!scene || !previewPath || previewPath.length < 2) return
    const geometry = new THREE.BufferGeometry().setFromPoints(previewPath.map(point =>
      new THREE.Vector3(...lingtuToThree([point.x, point.y, (point.z ?? 0) + 0.06]))))
    const line = new THREE.Line(geometry, new THREE.LineDashedMaterial({
      color: GOAL_MARKER_COLORS[pendingGoalStatus], dashSize: 0.14, gapSize: 0.08, depthTest: false,
    }))
    line.computeLineDistances(); line.renderOrder = 49
    scene.add(line)
    return () => removeFrom(scene, line)
  }, [previewPath, pendingGoalStatus])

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
    } else {
      disposeGroupedMesh(scene, mappingObservationRef.current)
      mappingObservationRef.current = null
    }
  }, [mappingObservation, mappingObservationVisible])

  useEffect(() => {
    const mesh = mappingObservationRef.current
    if (mesh && observationDisplayZ !== undefined) (mesh._group ?? mesh).position.y = observationDisplayZ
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
  }, [elevationState, layers.elevation])

  useEffect(() => {
    const scene = sceneRef.current
    if (!scene) return
    if (layers.nativeTraversability && nativeTraversabilityState.status === 'ready') {
      const { event } = nativeTraversabilityState
      const transform = `${event.grid_b64}:${event.reset_epoch}:${event.sequence}`
      if (nativeTraversabilityMeshRef.current?.userData.transform === transform) return
    }
    disposeGroupedMesh(scene, nativeTraversabilityMeshRef.current)
    nativeTraversabilityMeshRef.current = null
    if (!layers.nativeTraversability || nativeTraversabilityState.status !== 'ready') return
    const mesh = createNativeTraversabilityLayer(nativeTraversabilityState)
    if (!mesh) return
    const { event } = nativeTraversabilityState
    mesh.userData.transform = `${event.grid_b64}:${event.reset_epoch}:${event.sequence}`
    scene.add(mesh._group ?? mesh)
    nativeTraversabilityMeshRef.current = mesh
  }, [nativeTraversabilityState, layers.nativeTraversability])

  useEffect(() => {
    const mesh = nativeTraversabilityMeshRef.current
    if (mesh && riskDisplayZ !== undefined) (mesh._group ?? mesh).position.y = riskDisplayZ
  }, [riskDisplayZ, nativeTraversabilityState, layers.nativeTraversability])

  useEffect(() => {
    const scene = sceneRef.current
    if (!scene) return
    disposeLocalPlannerDiagnosticLayer(scene, localPlannerRef.current)
    localPlannerRef.current = null
    if (!layers.localPlanner || (safetyView === 'slice' && !robotValid)) return
    const group = createLocalPlannerDiagnosticLayer(localPlannerSnapshot, safetyView === 'slice' ? robotPosRef.current.z : undefined)
    if (!group) return
    scene.add(group)
    localPlannerRef.current = group
    return () => {
      if (localPlannerRef.current === group) {
        disposeLocalPlannerDiagnosticLayer(scene, group)
        localPlannerRef.current = null
      }
    }
  }, [localPlannerSnapshot, layers.localPlanner, safetyView, robotValid])

  useEffect(() => {
    const scene = sceneRef.current
    if (!scene) return
    if (savedMapRef.current) {
      if (displayMapFlat && updateSavedMapLayer(savedMapRef.current, displayMapFlat, SAVED_MAP_Z_FLOOR, SAVED_MAP_Z_CEIL)) return
      scene.remove(savedMapRef.current)
      savedMapRef.current.geometry.dispose()
      ;(savedMapRef.current.material as THREE.Material).dispose()
      savedMapRef.current = null
    }
    const points = createSavedMapLayer(displayMapFlat, SAVED_MAP_Z_FLOOR, SAVED_MAP_Z_CEIL, undefined, pointSizeRef.current)
    if (!points) return
    scene.add(points)
    savedMapRef.current = points
  }, [displayMapFlat])

  useEffect(() => {
    if (savedMapRef.current) savedMapRef.current.visible = savedMapVisible
  }, [savedMapVisible, displayMapFlat])

  useEffect(() => {
    const scene = sceneRef.current
    if (!scene) return
    removeFrom(scene, noGoRef.current)
    noGoRef.current = noGoRegions?.length ? createNoGoLayer(noGoRegions) : null
    if (noGoRef.current) scene.add(noGoRef.current)
    return () => { removeFrom(scene, noGoRef.current); noGoRef.current = null }
  }, [noGoRegions])

  useEffect(() => {
    const scene = sceneRef.current
    if (!scene || !supportMap) return
    const layer = createSupportLayer(supportMap)
    scene.add(layer)
    return () => removeFrom(scene, layer)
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
    }
    for (const points of [savedMapRef.current, liveCloudRef.current, scanCloudRef.current]) {
      updateCloudHeightRange(points, height.current.minZ, height.current.maxZ, height.style)
    }
  }, [cloudMinZ, cloudMaxZ, cloudHeightStyle, poseEpoch, savedMapEpoch, displayMapFlat, cloud, scanCloud, layers.cloud, scanVisible, liveCloudFrameAllowed, scanFrameAligned, pointSize, editingMap])

  useEffect(() => {
    pointSizeRef.current = pointSize
    updateSavedMapPointSize(savedMapRef.current, pointSize)
  }, [pointSize])

  useEffect(() => {
    for (const points of [savedMapRef.current, liveCloudRef.current]) {
      if (!points) continue
      const material = points.material as THREE.PointsMaterial
      material.vertexColors = cloudColorMode === 'height'
      material.color.setHex(cloudColorMode === 'height' ? 0xffffff : 0xc3c6c9)
      material.needsUpdate = true
    }
  }, [cloudColorMode, displayMapFlat, cloud, layers.cloud, liveCloudFrameAllowed, pointSize])

  useEffect(() => {
    for (const object of [savedMapRef.current, liveCloudRef.current]) {
      if (!object) continue
      setHeightColorRange(object.material as THREE.Material,
        cloudColorRange?.min ?? CLOUD_HEIGHT_MIN, cloudColorRange?.max ?? CLOUD_HEIGHT_MAX,
        cloudColorMode === 'height')
    }
  }, [cloudColorRange, cloudColorMode, displayMapFlat, cloud, layers.cloud, liveCloudFrameAllowed, pointSize])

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
    return () => removeFrom(scene, group)
  }, [editingMap, editSelection, editOperations, editView, editShowDeleted, editPreview, displayMapFlat, savedMapFlat, savedMapVisible, pointSize])

  useEffect(() => {
    const scene = sceneRef.current
    if (!scene) return
    if (sgGroupRef.current) {
      removeFrom(scene, sgGroupRef.current)
      sgTexturesRef.current.forEach(t => t.dispose())
      sgGroupRef.current = null
      sgTexturesRef.current = []
    }
    if (!sceneGraph?.objects?.length) return
    const { group, textures } = createSemanticSceneGraphLayer(sceneGraph)
    scene.add(group)
    sgGroupRef.current = group
    sgTexturesRef.current = textures
  }, [sceneGraph])

  useEffect(() => {
    const scene = sceneRef.current
    if (!scene) return
    const { group, textures } = createStairAnnotationsLayer(stairAnnotations, stairDraft)
    scene.add(group)
    return () => { removeFrom(scene, group); textures.forEach(texture => texture.dispose()) }
  }, [stairAnnotations, stairDraft])

  return (
    <div
      ref={mountRef}
      {...pointers.handlers}
      style={{
        width: '100%', height: '100%', position: 'relative',
        cursor: stairTool || mapEdit?.selecting || (!mapEdit && onPendingGoal) ? 'crosshair' : 'grab',
        touchAction: stairTool || mapEdit?.selecting || pointers.goalGestureEnabled ? 'none' : undefined,
      }}
    >
      <div ref={stairSelectionRef} aria-hidden="true" style={{
        display: 'none', position: 'absolute', pointerEvents: 'none',
        border: '1px solid #78b8df', background: 'rgba(120,184,223,0.12)', zIndex: 3,
      }} />
      <div ref={robotLoadStatusRef} role="status"
        style={{
          position: 'absolute', bottom: 12, left: 12, zIndex: 2, pointerEvents: 'none',
          color: 'var(--text)', background: 'var(--bg-layer-1)', borderRadius: 6, fontSize: 12,
        }} />
    </div>
  )
}))
