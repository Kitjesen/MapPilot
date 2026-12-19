import { useCallback, useEffect, useRef, type MouseEvent as ReactMouseEvent, type PointerEvent as ReactPointerEvent, type RefObject } from 'react'
import * as THREE from 'three'
import type { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js'
import { threeToLingtu } from '../../services/coordinateFrame.ts'
import type { MapEditScene } from '../../types/mapEdit.ts'
import type { Bounds, StairTool, XYZ } from '../../types/stairs.ts'
import { matchFloorLabel, pickGoalHeading, pickNavigationPoint, queryLocalGroundZ, type GoalPickMode, type MapFloorLevel } from './goalPicking.ts'
import { computeFloorExplodeOffset } from './layers/floorExplode.ts'
import { updateHoverGoalReticle, type HoverGoalReticle } from './goalMarker.ts'
import { alignMapEditTopView, mapEditDragBounds } from './mapEditing.ts'
import { selectSavedMapBounds, type ScreenRectangle } from './stairAnnotations.ts'

export interface SceneContextMenuHit {
  screenX: number
  screenY: number
  worldX: number
  worldY: number
  worldZ: number
  mode: GoalPickMode
}

export interface ScenePointerDragState {
  pointerId: number
  rectangle: ScreenRectangle
}

export interface GoalHeadingPointerState {
  pointerId: number
  adjusting: boolean
  yaw: number | undefined
  heading: number | undefined
  goal: { x: number; y: number; z?: number }
  x: number
  y: number
  element: HTMLDivElement
  controlsEnabled: boolean
}

export interface UseScenePointersOptions {
  cameraRef: RefObject<THREE.PerspectiveCamera | null>
  rendererRef: RefObject<THREE.WebGLRenderer | null>
  controlsRef: RefObject<OrbitControls | null>
  gridRef: RefObject<THREE.Object3D | null>
  savedMapRef: RefObject<THREE.Points | null>
  liveCloudRef: RefObject<THREE.Points | null>
  scanCloudRef: RefObject<THREE.Points | null>
  structuralMeshRef?: RefObject<THREE.Object3D | null>
  explodeGapRef?: RefObject<number>
  hoverGoalRef: RefObject<HoverGoalReticle | null>
  hoverCoordsRef?: RefObject<HTMLSpanElement | null>
  stairSelectionRef: RefObject<HTMLDivElement | null>
  mapEditPointerRef: RefObject<ScenePointerDragState | null>
  goalHeadingPointerRef: RefObject<GoalHeadingPointerState | null>
  pendingGoalRadiusRef: RefObject<number>
  savedMapFlat?: Float32Array | number[]
  mapEdit: MapEditScene | null
  mapEditSourceBounds: Bounds | null
  stairTool: StairTool
  goalPickMode: GoalPickMode
  mappingObservationVisible: boolean
  observationDisplayZ?: number
  robotZ: number
  robotValid?: boolean
  supportHeightM?: number
  pickingPlaneZ?: number | null
  mapFloors?: readonly MapFloorLevel[]
  pendingGoal?: { x: number; y: number; z?: number } | null
  pendingGoalYaw?: number
  goalHeadingEditing: boolean
  rulerMode?: boolean
  onRulerPoint?: (x: number, y: number, z: number) => void
  onPendingGoal?: (x: number, y: number, z?: number, mode?: GoalPickMode) => { x: number; y: number; z?: number } | void
  onDirectGoal?: (x: number, y: number, z?: number, mode?: GoalPickMode) => void
  onRelocalize?: (x: number, y: number, z?: number, mode?: GoalPickMode) => void
  onGoalHeadingChange?: (yaw: number | undefined) => void
  onGoalHeadingComplete?: () => void
  onMapEditBounds?: (bounds: Bounds) => void
  onStairBounds?: (bounds: Bounds) => void
  onStairPoint?: (point: XYZ) => void
  onCanvasContextMenu?: (hit: SceneContextMenuHit) => void
}

export function useScenePointers(options: UseScenePointersOptions) {
  const {
    cameraRef, rendererRef, controlsRef, gridRef, savedMapRef, liveCloudRef, scanCloudRef, structuralMeshRef, explodeGapRef,
    hoverGoalRef, hoverCoordsRef, stairSelectionRef, mapEditPointerRef, goalHeadingPointerRef,
    pendingGoalRadiusRef, savedMapFlat,
    mapEdit, mapEditSourceBounds, stairTool, goalPickMode, mappingObservationVisible,
    observationDisplayZ, robotZ, robotValid, supportHeightM, pickingPlaneZ, mapFloors, pendingGoal, pendingGoalYaw, goalHeadingEditing,
    rulerMode, onRulerPoint, onPendingGoal, onDirectGoal, onRelocalize, onGoalHeadingChange, onGoalHeadingComplete,
    onMapEditBounds, onStairBounds, onStairPoint, onCanvasContextMenu,
  } = options

  const raycaster = useRef(new THREE.Raycaster())
  const surfaceNormalRef = useRef(new THREE.Vector3(0, 1, 0))
  const hoverVisualPointRef = useRef(new THREE.Vector3())
  const stairPointerRef = useRef<{ pointerId: number; tool: 'bounds' | 'lower' | 'upper'; rectangle: ScreenRectangle } | null>(null)
  const mouseDownPos = useRef<{ x: number; y: number; shift: boolean; alt: boolean } | null>(null)
  const rightDownPos = useRef<{ x: number; y: number; dragged: boolean } | null>(null)
  const lastDirectClickRef = useRef<{ timeMs: number; x: number; y: number } | null>(null)
  const cachedRectRef = useRef<DOMRect | null>(null)
  const hoverRafRef = useRef<number>(0)
  const pendingHoverRef = useRef<{ clientX: number; clientY: number; altKey: boolean } | null>(null)

  useEffect(() => {
    const el = rendererRef.current?.domElement
    if (!el || typeof ResizeObserver === 'undefined') return
    const syncRect = () => { cachedRectRef.current = el.getBoundingClientRect() }
    syncRect()
    const observer = new ResizeObserver(syncRect)
    observer.observe(el)
    window.addEventListener('resize', syncRect, { passive: true })
    window.addEventListener('scroll', syncRect, { passive: true, capture: true })
    return () => {
      observer.disconnect()
      window.removeEventListener('resize', syncRect)
      window.removeEventListener('scroll', syncRect, true)
      cachedRectRef.current = null
    }
  }, [rendererRef])

  const clearGoalHeadingPointer = useCallback(() => {
    const pointer = goalHeadingPointerRef.current
    goalHeadingPointerRef.current = null
    if (!pointer) return
    if (pointer.element.hasPointerCapture(pointer.pointerId)) pointer.element.releasePointerCapture(pointer.pointerId)
    if (controlsRef.current) controlsRef.current.enabled = pointer.controlsEnabled
  }, [controlsRef, goalHeadingPointerRef])

  const goalGestureEnabled = !rulerMode && !!onPendingGoal && !!onGoalHeadingChange && !mapEdit && !stairTool
  useEffect(() => clearGoalHeadingPointer, [clearGoalHeadingPointer, goalGestureEnabled])
  useEffect(() => {
    const pointer = goalHeadingPointerRef.current
    if (pointer && pointer.goal !== pendingGoal) clearGoalHeadingPointer()
  }, [pendingGoal, clearGoalHeadingPointer, goalHeadingPointerRef])

  useEffect(() => {
    stairPointerRef.current = null
    if (stairSelectionRef.current) stairSelectionRef.current.style.display = 'none'
  }, [stairTool, stairSelectionRef])

  useEffect(() => {
    mapEditPointerRef.current = null
    if (stairSelectionRef.current) stairSelectionRef.current.style.display = 'none'
  }, [mapEdit?.selecting, stairTool, stairSelectionRef, mapEditPointerRef])

  const navigationPointAt = useCallback((
    clientX: number,
    clientY: number,
    mode: GoalPickMode,
    planeZOverride?: number,
    outSurfaceNormal?: THREE.Vector3,
  ) => {
    const camera = cameraRef.current, renderer = rendererRef.current
    if (!camera || !renderer) return null
    const cached = typeof cachedRectRef !== 'undefined' ? cachedRectRef.current : null
    const rect = cached && cached.width > 0 && cached.height > 0 ? cached : renderer.domElement.getBoundingClientRect()
    if (rect.width <= 0 || rect.height <= 0) return null
    raycaster.current.setFromCamera(new THREE.Vector2(
      (clientX - rect.left) / rect.width * 2 - 1, 1 - (clientY - rect.top) / rect.height * 2,
    ), camera)
    const fallbackZ = typeof planeZOverride === 'number' && Number.isFinite(planeZOverride)
      ? planeZOverride
      : typeof pickingPlaneZ === 'number' && Number.isFinite(pickingPlaneZ) ? pickingPlaneZ : robotZ
    const pickingZ = mappingObservationVisible ? observationDisplayZ ?? robotZ : fallbackZ
    // Prefer the saved map for surface picking so live LiDAR wall/railing points do not hijack floor clicks.
    const pickableClouds = mappingObservationVisible ? []
      : savedMapRef.current?.visible ? [savedMapRef.current]
        : [liveCloudRef.current, scanCloudRef.current].filter((object): object is THREE.Points => Boolean(object?.visible))
    const meshRoot = typeof structuralMeshRef !== 'undefined' ? structuralMeshRef?.current : null
    const explodeGap = typeof explodeGapRef !== 'undefined' ? (explodeGapRef?.current ?? 0) : 0
    return pickNavigationPoint(raycaster.current, pickableClouds, pickingZ, mode, {
      camera,
      viewportHeight: rect.height,
      structuralMeshes: !mappingObservationVisible && meshRoot?.visible ? [meshRoot] : undefined,
      mapFloors: typeof mapFloors !== 'undefined' ? mapFloors : undefined,
      explodeGap,
      outSurfaceNormal,
      allowVerticalFallback: typeof rulerMode !== 'undefined' && Boolean(rulerMode),
    })
  }, [cameraRef, rendererRef, mappingObservationVisible, observationDisplayZ, robotZ, pickingPlaneZ, savedMapRef, liveCloudRef, scanCloudRef, structuralMeshRef, explodeGapRef, mapFloors, rulerMode])

  const clearHoverGoal = useCallback(() => {
    pendingHoverRef.current = null
    if (hoverRafRef.current) {
      cancelAnimationFrame(hoverRafRef.current)
      hoverRafRef.current = 0
    }
    if (hoverGoalRef.current) hoverGoalRef.current.root.visible = false
    if (hoverCoordsRef?.current && hoverCoordsRef.current.textContent) {
      hoverCoordsRef.current.textContent = ''
    }
  }, [hoverGoalRef, hoverCoordsRef])

  useEffect(() => {
    if ((!onPendingGoal && !(rulerMode && onRulerPoint)) || mapEdit || stairTool || goalHeadingEditing) clearHoverGoal()
  }, [onPendingGoal, rulerMode, onRulerPoint, mapEdit, stairTool, goalHeadingEditing, clearHoverGoal])

  useEffect(() => clearHoverGoal, [clearHoverGoal])

  const clearMapEditPointer = (event: ReactPointerEvent<HTMLDivElement>) => {
    mapEditPointerRef.current = null
    mouseDownPos.current = null
    if (stairSelectionRef.current) stairSelectionRef.current.style.display = 'none'
    if (event.currentTarget.hasPointerCapture(event.pointerId)) event.currentTarget.releasePointerCapture(event.pointerId)
    if (controlsRef.current) controlsRef.current.enabled = mapEdit != null || !stairTool
  }

  const handleMapEditPointerDown = (event: ReactPointerEvent<HTMLDivElement>) => {
    if (!mapEdit?.selecting) return
    event.stopPropagation()
    event.preventDefault()
    if (event.button !== 0 || mapEditPointerRef.current) return
    const renderer = rendererRef.current, camera = cameraRef.current, controls = controlsRef.current
    if (!renderer || !camera || !controls || !mapEditSourceBounds) return
    alignMapEditTopView(camera, controls.target)
    controls.enabled = false
    const rect = renderer.domElement.getBoundingClientRect()
    const x = event.clientX - rect.left, y = event.clientY - rect.top
    mapEditPointerRef.current = { pointerId: event.pointerId, rectangle: { x0: x, y0: y, x1: x, y1: y } }
    event.currentTarget.setPointerCapture(event.pointerId)
    if (stairSelectionRef.current) Object.assign(stairSelectionRef.current.style,
      { display: 'block', left: `${x}px`, top: `${y}px`, width: '0px', height: '0px' })
  }

  const handleMapEditPointerMove = (event: ReactPointerEvent<HTMLDivElement>) => {
    const pointer = mapEditPointerRef.current, renderer = rendererRef.current
    if (!pointer || pointer.pointerId !== event.pointerId || !renderer) return
    event.stopPropagation()
    const rect = renderer.domElement.getBoundingClientRect()
    const selection = pointer.rectangle
    selection.x1 = Math.max(0, Math.min(rect.width, event.clientX - rect.left))
    selection.y1 = Math.max(0, Math.min(rect.height, event.clientY - rect.top))
    if (stairSelectionRef.current) Object.assign(stairSelectionRef.current.style, {
      left: `${Math.min(selection.x0, selection.x1)}px`, top: `${Math.min(selection.y0, selection.y1)}px`,
      width: `${Math.abs(selection.x1 - selection.x0)}px`, height: `${Math.abs(selection.y1 - selection.y0)}px`,
    })
  }

  const handleMapEditPointerUp = (event: ReactPointerEvent<HTMLDivElement>) => {
    const pointer = mapEditPointerRef.current
    if (!pointer || pointer.pointerId !== event.pointerId) return
    event.stopPropagation(); event.preventDefault()
    handleMapEditPointerMove(event)
    clearMapEditPointer(event)
    const renderer = rendererRef.current, camera = cameraRef.current
    if (!mapEdit?.selecting || !renderer || !camera || !mapEditSourceBounds) return
    const bounds = mapEditDragBounds(camera, renderer.domElement.getBoundingClientRect(), pointer.rectangle, mapEditSourceBounds)
    if (bounds) onMapEditBounds?.(bounds)
  }

  const handleStairPointerDown = (event: ReactPointerEvent<HTMLDivElement>) => {
    if (!stairTool) return
    event.stopPropagation(); event.preventDefault()
    if (controlsRef.current) controlsRef.current.enabled = false
    if (event.button !== 0) return
    const renderer = rendererRef.current
    if (!renderer || !savedMapFlat || !savedMapRef.current?.visible) return
    const rect = renderer.domElement.getBoundingClientRect()
    const x = event.clientX - rect.left, y = event.clientY - rect.top
    stairPointerRef.current = { pointerId: event.pointerId, tool: stairTool, rectangle: { x0: x, y0: y, x1: x, y1: y } }
    event.currentTarget.setPointerCapture(event.pointerId)
    if (stairTool === 'bounds' && stairSelectionRef.current) {
      Object.assign(stairSelectionRef.current.style, { display: 'block', left: `${x}px`, top: `${y}px`, width: '0px', height: '0px' })
    }
  }

  const handleStairPointerMove = (event: ReactPointerEvent<HTMLDivElement>) => {
    const pointer = stairPointerRef.current, renderer = rendererRef.current
    if (!pointer || pointer.pointerId !== event.pointerId || !renderer) return
    event.stopPropagation()
    const rect = renderer.domElement.getBoundingClientRect()
    const selection = pointer.rectangle
    selection.x1 = Math.max(0, Math.min(rect.width, event.clientX - rect.left))
    selection.y1 = Math.max(0, Math.min(rect.height, event.clientY - rect.top))
    if (pointer.tool === 'bounds' && stairSelectionRef.current) {
      Object.assign(stairSelectionRef.current.style, {
        left: `${Math.min(selection.x0, selection.x1)}px`, top: `${Math.min(selection.y0, selection.y1)}px`,
        width: `${Math.abs(selection.x1 - selection.x0)}px`, height: `${Math.abs(selection.y1 - selection.y0)}px`,
      })
    }
  }

  const clearStairPointer = (event: ReactPointerEvent<HTMLDivElement>) => {
    stairPointerRef.current = null
    if (stairSelectionRef.current) stairSelectionRef.current.style.display = 'none'
    if (event.currentTarget.hasPointerCapture(event.pointerId)) event.currentTarget.releasePointerCapture(event.pointerId)
  }

  const handleStairPointerUp = (event: ReactPointerEvent<HTMLDivElement>) => {
    if (!stairTool) return
    event.stopPropagation(); event.preventDefault()
    const pointer = stairPointerRef.current
    const renderer = rendererRef.current, camera = cameraRef.current, points = savedMapRef.current
    clearStairPointer(event)
    if (!pointer || pointer.pointerId !== event.pointerId || pointer.tool !== stairTool || !renderer || !camera || !points?.visible || !savedMapFlat) return
    const rect = renderer.domElement.getBoundingClientRect()
    const selection = pointer.rectangle
    selection.x1 = Math.max(0, Math.min(rect.width, event.clientX - rect.left))
    selection.y1 = Math.max(0, Math.min(rect.height, event.clientY - rect.top))
    if (pointer.tool === 'bounds') {
      if (Math.abs(selection.x1 - selection.x0) < 5 || Math.abs(selection.y1 - selection.y0) < 5) return
      const bounds = selectSavedMapBounds(savedMapFlat, points, camera, rect, selection)
      if (bounds) onStairBounds?.(bounds)
      return
    }
    if (Math.hypot(selection.x1 - selection.x0, selection.y1 - selection.y0) >= 5) return
    raycaster.current.setFromCamera(new THREE.Vector2(selection.x1 / rect.width * 2 - 1, 1 - selection.y1 / rect.height * 2), camera)
    const point = pickNavigationPoint(raycaster.current, [points], robotZ, 'surface')
    if (point) {
      const [x, y, z] = threeToLingtu([point.x, point.y, point.z])
      onStairPoint?.({ x, y, z })
    }
  }

  const handleGoalHeadingPointerMove = (event: ReactPointerEvent<HTMLDivElement>) => {
    const pointer = goalHeadingPointerRef.current
    const camera = cameraRef.current, renderer = rendererRef.current
    if (!pointer || pointer.pointerId !== event.pointerId || !camera || !renderer) return
    event.preventDefault(); event.stopPropagation()
    if (!pointer.adjusting && Math.hypot(event.clientX - pointer.x, event.clientY - pointer.y) < 6) return
    const rect = renderer.domElement.getBoundingClientRect()
    raycaster.current.setFromCamera(new THREE.Vector2(
      (event.clientX - rect.left) / rect.width * 2 - 1, 1 - (event.clientY - rect.top) / rect.height * 2,
    ), camera)
    const support = typeof supportHeightM === 'number' && Number.isFinite(supportHeightM) ? supportHeightM : 0
    const displayZ = typeof pointer.goal.z === 'number' && support > 0
      ? pointer.goal.z - support + 0.02
      : pointer.goal.z
    const explodeGap = typeof explodeGapRef !== 'undefined' ? (explodeGapRef?.current ?? 0) : 0
    const visualZ = typeof displayZ === 'number' && explodeGap > 1e-4 && typeof computeFloorExplodeOffset === 'function'
      ? displayZ + computeFloorExplodeOffset(displayZ, typeof mapFloors !== 'undefined' ? mapFloors : undefined, explodeGap)
      : displayZ
    const heading = pickGoalHeading(raycaster.current, { ...pointer.goal, z: visualZ })
    if (heading !== null) { pointer.heading = heading; onGoalHeadingChange?.(heading) }
  }

  const activeGroundCloud = useCallback(
    () => (savedMapRef.current?.visible ? savedMapRef.current : (liveCloudRef.current?.visible ? liveCloudRef.current : null)),
    [liveCloudRef, savedMapRef],
  )

  const pickFallbackPlane = useCallback((
    clientX: number,
    clientY: number,
    alignSurface: boolean,
  ): { point: THREE.Vector3; mode: GoalPickMode } | null => {
    const support = typeof supportHeightM === 'number' && Number.isFinite(supportHeightM) ? supportHeightM : 0.39
    const defaultSurfaceZ = robotValid !== false
      ? robotZ - support
      : (mapFloors?.[0]?.z ?? (gridRef.current?.position.y ?? 0))
    const planeZ = alignSurface
      ? (typeof pickingPlaneZ === 'number' && Number.isFinite(pickingPlaneZ) ? pickingPlaneZ - support : defaultSurfaceZ)
      : undefined
    const hit = navigationPointAt(clientX, clientY, 'plane', planeZ)
    if (!hit) return null
    if (!alignSurface) return { point: hit, mode: 'plane' }
    const groundY = queryLocalGroundZ(activeGroundCloud(), hit.x, -hit.z, hit.y, 0.65)
    return { point: groundY !== null ? new THREE.Vector3(hit.x, groundY, hit.z) : hit, mode: 'surface' }
  }, [activeGroundCloud, gridRef, mapFloors, navigationPointAt, pickingPlaneZ, robotValid, robotZ, supportHeightM])

  const handleGoalHeadingPointerDown = (event: ReactPointerEvent<HTMLDivElement>) => {
    if (!goalGestureEnabled || event.button !== 0 || event.shiftKey || event.altKey || goalHeadingPointerRef.current) return
    event.preventDefault(); event.stopPropagation(); mouseDownPos.current = null
    const adjusting = Boolean(goalHeadingEditing && pendingGoal)
    let goal = adjusting ? pendingGoal! : null

    if (!goal) {
      const pickMode: GoalPickMode = mappingObservationVisible ? 'plane' : goalPickMode
      const surfacePoint = pickMode === 'surface' ? navigationPointAt(event.clientX, event.clientY, 'surface') : null
      const fallback = !surfacePoint
        ? pickFallbackPlane(event.clientX, event.clientY, Boolean(activeGroundCloud()) && !mappingObservationVisible)
        : null
      const resolvedMode: GoalPickMode = surfacePoint ? 'surface' : (fallback?.mode ?? 'plane')
      const point = surfacePoint ?? fallback?.point ?? null
      if (!point) return
      const [x, y, z] = threeToLingtu([point.x, point.y, point.z])
      goal = onPendingGoal?.(x, y, z, resolvedMode) || null
    }
    if (!goal || !Number.isFinite(goal.z)) return
    goalHeadingPointerRef.current = {
      pointerId: event.pointerId, adjusting, yaw: adjusting ? pendingGoalYaw : undefined,
      heading: undefined, goal, x: event.clientX, y: event.clientY,
      element: event.currentTarget, controlsEnabled: controlsRef.current?.enabled ?? true,
    }
    event.currentTarget.setPointerCapture(event.pointerId)
    if (controlsRef.current) controlsRef.current.enabled = false
  }

  const finishGoalHeading = (event: ReactPointerEvent<HTMLDivElement>, cancelled: boolean) => {
    const pointer = goalHeadingPointerRef.current
    if (!pointer || pointer.pointerId !== event.pointerId) return
    event.preventDefault(); event.stopPropagation()
    if (!cancelled) handleGoalHeadingPointerMove(event)
    else onGoalHeadingChange?.(pointer.yaw)
    mouseDownPos.current = null
    clearGoalHeadingPointer()
    if ((cancelled ? pointer.yaw : pointer.heading) !== undefined || (cancelled && pointer.adjusting)) {
      onGoalHeadingComplete?.()
    }
  }

  // Coalesce raw mousemove events to at most one raycast per animation frame.
  const flushHoverRaycast = useCallback(() => {
    hoverRafRef.current = 0
    const pending = pendingHoverRef.current
    const reticle = hoverGoalRef.current
    if (!pending || !reticle) return
    const mode: GoalPickMode = mappingObservationVisible ? 'plane' : pending.altKey ? 'surface' : goalPickMode
    const normalOut = surfaceNormalRef.current
    normalOut.set(0, 1, 0)
    const surfacePoint = navigationPointAt(pending.clientX, pending.clientY, mode, undefined, normalOut)
    const groundCloud = activeGroundCloud()
    const fallback = !surfacePoint && mode === 'surface' && !pending.altKey
      ? pickFallbackPlane(pending.clientX, pending.clientY, Boolean(groundCloud))
      : null
    const point = surfacePoint ?? fallback?.point ?? null
    const localGround = point
      ? (surfacePoint
        ? point.y
        : (queryLocalGroundZ(groundCloud, point.x, -point.z, point.y, 0.65) ?? point.y))
      : (gridRef.current?.position.y ?? 0)
    const explodeGap = typeof explodeGapRef !== 'undefined' ? (explodeGapRef?.current ?? 0) : 0
    const visualPoint = point
      ? hoverVisualPointRef.current.set(
        point.x,
        point.y + computeFloorExplodeOffset(point.y, mapFloors, explodeGap),
        point.z,
      )
      : null
    const visualGround = localGround + computeFloorExplodeOffset(localGround, mapFloors, explodeGap)
    updateHoverGoalReticle(reticle, visualPoint, visualGround, pendingGoalRadiusRef.current, surfacePoint ? normalOut : null)
    if (hoverCoordsRef?.current) {
      if (!point) {
        hoverCoordsRef.current.textContent = ''
      } else {
        const [wx, wy, wz] = threeToLingtu([point.x, point.y, point.z])
        const floors = mapFloors ?? []
        const floorTag = floors.length >= 2
          ? matchFloorLabel(wz, floors, 0)
          : null
        const showZ = floors.length >= 2 || Math.abs(point.y - (gridRef.current?.position.y ?? 0)) > 0.12
        const coords = showZ
          ? `X ${wx.toFixed(2)} · Y ${wy.toFixed(2)} · Z ${wz.toFixed(2)}`
          : `X ${wx.toFixed(2)} · Y ${wy.toFixed(2)}`
        hoverCoordsRef.current.textContent = floorTag ? `${floorTag} · ${coords}` : coords
      }
    }
  }, [activeGroundCloud, explodeGapRef, goalPickMode, gridRef, hoverCoordsRef, hoverGoalRef, mapFloors, mappingObservationVisible, navigationPointAt, pendingGoalRadiusRef, pickFallbackPlane])

  const handleMouseMove = (e: ReactMouseEvent<HTMLDivElement>) => {
    if (rightDownPos.current && Math.hypot(e.clientX - rightDownPos.current.x, e.clientY - rightDownPos.current.y) >= 5) {
      rightDownPos.current.dragged = true
    }
    if (!hoverGoalRef.current) return
    const hoverEnabled = Boolean(onPendingGoal || (rulerMode && onRulerPoint))
    if (!hoverEnabled || mapEdit || stairTool || goalHeadingEditing || goalHeadingPointerRef.current || mouseDownPos.current || e.buttons !== 0) {
      clearHoverGoal()
      return
    }
    pendingHoverRef.current = { clientX: e.clientX, clientY: e.clientY, altKey: e.altKey }
    if (!hoverRafRef.current) {
      hoverRafRef.current = requestAnimationFrame(flushHoverRaycast)
    }
  }

  const handleMouseDown = (e: ReactMouseEvent<HTMLDivElement>) => {
    if (e.button === 2) {
      rightDownPos.current = { x: e.clientX, y: e.clientY, dragged: false }
      return
    }
    if (stairTool || mapEdit || e.button !== 0 || (goalGestureEnabled && !e.shiftKey && !e.altKey)) return
    mouseDownPos.current = { x: e.clientX, y: e.clientY, shift: e.shiftKey, alt: e.altKey }
  }

  const handleContextMenu = (e: ReactMouseEvent<HTMLDivElement>) => {
    e.preventDefault()
    const down = rightDownPos.current
    rightDownPos.current = null
    if (!onCanvasContextMenu || stairTool || mapEdit) return
    if (down && (down.dragged || Math.hypot(e.clientX - down.x, e.clientY - down.y) >= 5)) return
    const requestedMode: GoalPickMode = mappingObservationVisible ? 'plane' : e.altKey ? 'surface' : goalPickMode
    const surfacePoint = requestedMode === 'surface' ? navigationPointAt(e.clientX, e.clientY, 'surface') : null
    const fallback = !surfacePoint
      ? pickFallbackPlane(e.clientX, e.clientY, Boolean(activeGroundCloud()) && !mappingObservationVisible)
      : null
    const resolvedMode: GoalPickMode = surfacePoint ? 'surface' : (fallback?.mode ?? 'plane')
    const point = surfacePoint ?? fallback?.point ?? null
    if (!point) return
    const [wx, wy, wz] = threeToLingtu([point.x, point.y, point.z])
    onCanvasContextMenu({ screenX: e.clientX, screenY: e.clientY, worldX: wx, worldY: wy, worldZ: wz, mode: resolvedMode })
  }

  const handleMouseUp = (e: ReactMouseEvent<HTMLDivElement>) => {
    if (e.button === 2 && typeof rightDownPos !== 'undefined' && rightDownPos.current) {
      if (Math.hypot(e.clientX - rightDownPos.current.x, e.clientY - rightDownPos.current.y) >= 5) {
        rightDownPos.current.dragged = true
      }
      return
    }
    if (stairTool || mapEdit) return
    if (!onPendingGoal && !onRelocalize && !(typeof rulerMode !== 'undefined' && rulerMode && typeof onRulerPoint === 'function')) return
    const down = mouseDownPos.current
    mouseDownPos.current = null
    if (!down) return
    if (Math.hypot(e.clientX - down.x, e.clientY - down.y) >= 5) return
    const shiftDown = down.shift || e.shiftKey
    const rulerClick = Boolean(typeof rulerMode !== 'undefined' && rulerMode && typeof onRulerPoint === 'function')
    const relocClick = !rulerClick && Boolean(onRelocalize) && (shiftDown || !onPendingGoal)
    const requestedMode = mappingObservationVisible ? 'plane'
      : rulerClick ? 'surface'
        : shiftDown || down.alt || e.altKey ? 'surface' : goalPickMode
    const surfacePoint = requestedMode === 'surface' ? navigationPointAt(e.clientX, e.clientY, 'surface') : null
    const fallback = !surfacePoint && (relocClick || rulerClick || (!down.alt && !e.altKey))
      ? pickFallbackPlane(e.clientX, e.clientY, Boolean(activeGroundCloud()) && !relocClick && !mappingObservationVisible)
      : null
    const mode: GoalPickMode = surfacePoint ? 'surface' : (fallback?.mode ?? 'plane')
    const p = surfacePoint ?? fallback?.point ?? null
    if (!p) return
    const [wx, wy, wz] = threeToLingtu([p.x, p.y, p.z])
    const clickRef = typeof lastDirectClickRef !== 'undefined' ? lastDirectClickRef : null
    if (rulerClick && onRulerPoint) {
      if (clickRef) clickRef.current = null
      onRulerPoint(wx, wy, wz)
    } else if (relocClick && onRelocalize) {
      if (clickRef) clickRef.current = null
      onRelocalize(wx, wy, wz, mode)
    } else {
      const directGo = typeof onDirectGoal === 'function' ? onDirectGoal : undefined
      const nowMs = Date.now()
      const prev = clickRef?.current ?? null
      const isDoubleClick = Boolean(
        directGo
        && !goalHeadingEditing
        && prev
        && (nowMs - prev.timeMs) <= 320
        && Math.hypot(e.clientX - prev.x, e.clientY - prev.y) < 10,
      )
      if (isDoubleClick) {
        if (clickRef) clickRef.current = null
        directGo?.(wx, wy, wz, mode)
      } else {
        if (clickRef) clickRef.current = { timeMs: nowMs, x: e.clientX, y: e.clientY }
        onPendingGoal?.(wx, wy, wz, mode)
      }
    }
  }

  return {
    goalGestureEnabled,
    handlers: {
      onPointerDownCapture: (event: ReactPointerEvent<HTMLDivElement>) => {
        clearHoverGoal()
        const handlePointer = mapEdit ? handleMapEditPointerDown : stairTool ? handleStairPointerDown : handleGoalHeadingPointerDown
        handlePointer(event)
      },
      onPointerMoveCapture: mapEdit ? handleMapEditPointerMove : stairTool ? handleStairPointerMove : handleGoalHeadingPointerMove,
      onPointerUpCapture: mapEdit ? handleMapEditPointerUp : stairTool ? handleStairPointerUp : (event: ReactPointerEvent<HTMLDivElement>) => finishGoalHeading(event, false),
      onPointerCancel: mapEdit ? clearMapEditPointer : stairTool ? clearStairPointer : (event: ReactPointerEvent<HTMLDivElement>) => finishGoalHeading(event, true),
      onMouseDown: (event: ReactMouseEvent<HTMLDivElement>) => { clearHoverGoal(); handleMouseDown(event) },
      onMouseMove: handleMouseMove,
      onMouseUp: handleMouseUp,
      onContextMenu: handleContextMenu,
      onMouseLeave: clearHoverGoal,
    },
  }
}
