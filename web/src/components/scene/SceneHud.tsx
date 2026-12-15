import { memo, useCallback, useEffect, useRef, useState, type PointerEvent as ReactPointerEvent, type ReactNode, type RefObject } from 'react'
import { Camera, ChevronDown, Command, Compass, Crosshair, Gamepad2, Info, Layers, Layers2, LocateFixed, Map as MapIcon, MapPin, MapPinned, Maximize2, Minus, Plus, RefreshCw, Route, Ruler, Save, Square, UserCheck, Video } from 'lucide-react'
import type { CameraMediaStatus, OdometryEvent, ProductName, RobotStatusEvent } from '../../types'
import type { NavigationStatusPresentation } from '../../services/navigationStatus.ts'
import type { MotionTelemetryStream } from '../../services/motionTelemetryStream.ts'
import { freshScenePose, projectScenePose } from '../../services/sceneTelemetry.ts'
import { supportsWebTeleop } from '../../services/teleopControl.ts'
import { shortMapLabel } from '../../services/mapLabel.ts'
import { formatRobotFsm, formatRobotStatusTitle } from '../../services/robotBodyStatus.ts'
import type { ElevationLayerState } from '../scene3d/layers/elevationLayer.ts'
import type { MapFloorLevel } from '../scene3d/goalPicking.ts'
import type { NativeTraversabilityLayerState } from '../scene3d/layers/traversabilityLayer.ts'
import type { SafetyEnvelope } from '../scene3d/layers/safetyEnvelope.ts'
import type { CameraViewMode } from '../scene3d/cameraRig.ts'
import type { SpatialRulerMetrics } from '../scene3d/layers/spatialRuler.ts'
import { formatTelemetryValue, type SceneLayers } from './sceneFormat.ts'
import styles from '../SceneView.module.css'

const TELEMETRY_HZ_INTERVAL_MS = 200

function isDebugMode(): boolean {
  return typeof window !== 'undefined' && new URLSearchParams(window.location.search).get('debug') === '1'
}

interface HudTelemetryDisplay {
  fresh: boolean
  speedInt: string
  speedDec: string | null
  posX: string
  posY: string
  heightZ: string
  yawDeg: string
  distance: string
}

function formatHudTelemetry(
  odom: OdometryEvent | null,
  connected: boolean,
  env: string | undefined,
  localization: Record<string, unknown> | null | undefined,
  rasterNowS: number,
): HudTelemetryDisplay {
  const fresh = connected && freshScenePose(odom?.ts, rasterNowS, env, localization)
  const mapOdom = fresh ? projectScenePose(odom) : null
  const speedStr = mapOdom ? formatTelemetryValue(Math.abs(mapOdom.vx), 2) : null
  const [speedInt, speedDec] = speedStr ? speedStr.split('.') : ['--', null]
  const distance = mapOdom && typeof odom?.session_distance_m === 'number'
    ? formatTelemetryValue(odom.session_distance_m, 1)
    : '—'
  const posX = mapOdom ? formatTelemetryValue(mapOdom.x, 2) : '--'
  const posY = mapOdom ? formatTelemetryValue(mapOdom.y, 2) : '--'
  const yawDeg = mapOdom ? `${formatTelemetryValue((mapOdom.yaw * 180) / Math.PI, 0)}°` : '--'
  const heightZ = mapOdom && typeof mapOdom.z === 'number' && Number.isFinite(mapOdom.z)
    ? formatTelemetryValue(mapOdom.z, 2)
    : '--'
  return { fresh, speedInt, speedDec, posX, posY, heightZ, yawDeg, distance }
}

function writeText(el: HTMLElement | null, value: string): void {
  if (!el) return
  const first = el.firstChild
  if (first && first.nodeType === 3 && el.childNodes.length === 1) {
    if (first.nodeValue !== value) first.nodeValue = value
    return
  }
  if (el.textContent !== value) el.textContent = value
}

export interface SceneHudProps {
  observe: boolean
  isMappingWorkspace: boolean
  isMappingSession: boolean
  mapEditing: boolean
  stairEditing: boolean
  drawerOpen: boolean
  inspectorOpen: boolean
  teleopMode: boolean
  routeMode?: boolean
  followRobot?: boolean
  isTopView?: boolean
  quickRelocPick?: boolean
  quickRelocPending?: boolean
  savedMapRelocalizeSupported?: boolean
  currentProduct?: ProductName | null
  productSwitchAllowed: boolean
  productSwitchReason: string
  mappingNotice: string | null
  activeMapName?: string | null
  poseLabel?: string
  robotStatus?: RobotStatusEvent | null
  selectedGoalDistance?: number | null
  layers: SceneLayers
  elevationState: ElevationLayerState
  nativeTraversabilityState: NativeTraversabilityLayerState
  safetyView: 'slice' | 'volume'
  safetyEnvelope: SafetyEnvelope | null
  localPlannerSampleWarningText: string | null
  cameraVisible: boolean
  cameraAvailable: boolean
  cameraHasFrame: boolean
  cameraLastFrameAt: number | null
  cameraStatus: CameraMediaStatus | null
  cameraPipLabel: string
  cameraToggleRef: RefObject<HTMLButtonElement | null>
  layerTriggerRef: RefObject<HTMLButtonElement | null>
  hoverCoordsRef: RefObject<HTMLSpanElement | null>
  connected: boolean
  env?: string
  localization?: Record<string, unknown> | null
  rasterNowS: number
  fallbackOdom: OdometryEvent | null
  motionTelemetry?: MotionTelemetryStream
  onStartMapping: () => void
  onToggleTeleop: () => void
  onToggleRouteMode?: () => void
  onToggleCamera: () => void
  onToggleLayers: () => void
  onCancelLayerDismiss: () => void
  onLeaveLayers: (event: ReactPointerEvent) => void
  canSaveLiveMap?: boolean
  canUseRoutes?: boolean
  canRelocalize?: boolean
  teleopIsTakeover?: boolean
  canFollow?: boolean
  followActive?: boolean
  followBusy?: boolean
  onToggleFollow?: () => void
  saveActive?: boolean
  saveBlockedReason?: string
  onOpenSaveModal?: () => void
  onOpenSavedMap?: () => void
  onGlobalRelocalize?: () => void
  onToggleQuickReloc?: () => void
  onOpenLocalizationDrawer?: () => void
  onOpenLocationsDrawer?: () => void
  onRecenterRobot?: () => void
  onToggleTopView?: () => void
  onFitMap?: () => void
  onZoomIn?: () => void
  onZoomOut?: () => void
  mapFloors?: readonly MapFloorLevel[]
  activeFloorIndex?: number | null
  robotFloorIndex?: number | null
  onSelectFloor?: (floor: MapFloorLevel | null) => void
  explodedView?: boolean
  onToggleExplodedView?: () => void
  cameraViewMode?: CameraViewMode
  onToggleChaseCam?: () => void
  rulerMode?: boolean
  rulerMetrics?: SpatialRulerMetrics | null
  rulerPointCount?: number
  onToggleRuler?: () => void
  onClearRuler?: () => void
  onOpenCommandPalette?: () => void
  activeTask?: NavigationStatusPresentation['task']
  activeGoalFloorLabel?: string | null
  onStopActiveGoal?: () => void
  onAlertTarget?: (node: HTMLDivElement | null) => void
  notificationBell?: ReactNode
  teleopDock?: ReactNode
}

function sceneLayerLegendClass(
  status: ElevationLayerState['status'] | NativeTraversabilityLayerState['status'],
  warn = false,
): string {
  const classNames = [styles.sceneLayerLegend]
  if (status === 'error') classNames.push(styles.sceneLayerLegendError)
  else if (status === 'stale' || warn) classNames.push(styles.sceneLayerLegendStale)
  return classNames.join(' ')
}

/** Direct DOM ref spatial telemetry driven by external motion stream (zero React rerenders on pose ticks). */
const CenterTelemetryBar = memo(function CenterTelemetryBar({
  observe,
  isMappingWorkspace,
  isMappingSession,
  connected,
  env,
  localization,
  rasterNowS,
  fallbackOdom,
  motionTelemetry,
  activeMapName,
  poseLabel,
  robotStatus,
  selectedGoalDistance,
  canRelocalize = false,
  savedMapRelocalizeSupported = false,
  quickRelocPick = false,
  quickRelocPending = false,
  onOpenSavedMap,
  onGlobalRelocalize,
  onToggleQuickReloc,
  onOpenLocalizationDrawer,
  onOpenLocationsDrawer,
}: {
  observe: boolean
  isMappingWorkspace: boolean
  isMappingSession: boolean
  connected: boolean
  env?: string
  localization?: Record<string, unknown> | null
  rasterNowS: number
  fallbackOdom: OdometryEvent | null
  motionTelemetry?: MotionTelemetryStream
  activeMapName?: string | null
  poseLabel?: string
  robotStatus?: RobotStatusEvent | null
  selectedGoalDistance?: number | null
  canRelocalize?: boolean
  savedMapRelocalizeSupported?: boolean
  quickRelocPick?: boolean
  quickRelocPending?: boolean
  onOpenSavedMap?: () => void
  onGlobalRelocalize?: () => void
  onToggleQuickReloc?: () => void
  onOpenLocalizationDrawer?: () => void
  onOpenLocationsDrawer?: () => void
}) {
  const [metricsOpen, setMetricsOpen] = useState(false)
  const [locPopoverOpen, setLocPopoverOpen] = useState(false)
  const locPopoverRef = useRef<HTMLDivElement>(null)
  const speedIntRef = useRef<HTMLSpanElement>(null)
  const speedDecRef = useRef<HTMLSpanElement>(null)
  const liveDotRef = useRef<HTMLSpanElement>(null)
  const poseRowRef = useRef<HTMLDivElement>(null)
  const distanceWrapRef = useRef<HTMLSpanElement>(null)
  const poseValueNodesRef = useRef<readonly [HTMLElement | null, HTMLElement | null, HTMLElement | null, HTMLElement | null, HTMLElement | null]>([
    null, null, null, null, null,
  ])

  const [initialDisplay] = useState<HudTelemetryDisplay>(() => {
    const initialOdom = (motionTelemetry ? motionTelemetry.getSnapshot().odometry : null) ?? fallbackOdom
    return formatHudTelemetry(initialOdom, connected, env, localization, rasterNowS)
  })
  const lastDisplayRef = useRef<HudTelemetryDisplay>(initialDisplay)
  const contextRef = useRef({ connected, env, localization, rasterNowS, fallbackOdom, motionTelemetry })

  const applyDisplay = useCallback((force = false) => {
    const ctx = contextRef.current
    const liveOdom = ctx.motionTelemetry ? ctx.motionTelemetry.getSnapshot().odometry : null
    const next = formatHudTelemetry(liveOdom ?? ctx.fallbackOdom, ctx.connected, ctx.env, ctx.localization, ctx.rasterNowS)
    const prev = lastDisplayRef.current
    const [xEl, yEl, zEl, yawEl, distEl] = poseValueNodesRef.current

    if (force || next.speedInt !== prev.speedInt) writeText(speedIntRef.current, next.speedInt)
    if (force || next.speedDec !== prev.speedDec) {
      const decEl = speedDecRef.current
      if (decEl) {
        const shouldHide = next.speedDec === null
        if (force || decEl.hidden !== shouldHide) decEl.hidden = shouldHide
        writeText(decEl, next.speedDec !== null ? `.${next.speedDec}` : '')
      }
    }
    if (force || next.fresh !== prev.fresh) {
      const dotEl = liveDotRef.current
      if (dotEl) {
        if (next.fresh) {
          if (dotEl.getAttribute('data-live') !== 'true') dotEl.setAttribute('data-live', 'true')
        } else if (dotEl.hasAttribute('data-live')) {
          dotEl.removeAttribute('data-live')
        }
      }
    }
    if (force || next.posX !== prev.posX) writeText(xEl, next.posX)
    if (force || next.posY !== prev.posY) writeText(yEl, next.posY)
    if (force || next.heightZ !== prev.heightZ) writeText(zEl, next.heightZ)
    if (force || next.yawDeg !== prev.yawDeg) writeText(yawEl, next.yawDeg)
    if (force || next.distance !== prev.distance) writeText(distEl, next.distance)
    lastDisplayRef.current = next
  }, [])

  useEffect(() => {
    const strongs = poseRowRef.current?.querySelectorAll('strong')
    poseValueNodesRef.current = [
      strongs?.[0] ?? null,
      strongs?.[1] ?? null,
      strongs?.[2] ?? null,
      strongs?.[3] ?? null,
      distanceWrapRef.current?.querySelector('strong') ?? null,
    ]
    applyDisplay(true)
  }, [applyDisplay])

  useEffect(() => {
    if (!locPopoverOpen) return
    const handlePointerDown = (event: PointerEvent) => {
      if (locPopoverRef.current && !locPopoverRef.current.contains(event.target as Node)) {
        setLocPopoverOpen(false)
      }
    }
    const handleKey = (event: KeyboardEvent) => {
      if (event.key !== 'Escape') return
      event.preventDefault()
      event.stopPropagation()
      setLocPopoverOpen(false)
    }
    window.addEventListener('pointerdown', handlePointerDown, true)
    document.addEventListener('keydown', handleKey, true)
    return () => {
      window.removeEventListener('pointerdown', handlePointerDown, true)
      document.removeEventListener('keydown', handleKey, true)
    }
  }, [locPopoverOpen])

  useEffect(() => {
    if (!motionTelemetry) return
    let timer: ReturnType<typeof setTimeout> | null = null
    let rafId: number | null = null
    let lastFlush = -Infinity
    const initialSnap = motionTelemetry.getSnapshot()
    let lastOdomSeq = initialSnap.odometrySeq
    let lastConnected = initialSnap.connected

    const commit = () => {
      rafId = null
      lastFlush = performance.now()
      applyDisplay(false)
    }
    const scheduleFrame = () => {
      if (rafId !== null) return
      if (typeof requestAnimationFrame === 'function') {
        rafId = requestAnimationFrame(commit)
      } else {
        commit()
      }
    }
    const unsubscribe = motionTelemetry.subscribe(() => {
      const snap = motionTelemetry.getSnapshot()
      if (snap.odometrySeq === lastOdomSeq && snap.connected === lastConnected) return
      lastOdomSeq = snap.odometrySeq
      lastConnected = snap.connected
      const elapsed = performance.now() - lastFlush
      if (snap.odometry === null || elapsed >= TELEMETRY_HZ_INTERVAL_MS) {
        if (timer !== null) { clearTimeout(timer); timer = null }
        scheduleFrame()
      } else if (timer === null) {
        timer = setTimeout(() => {
          timer = null
          scheduleFrame()
        }, TELEMETRY_HZ_INTERVAL_MS - elapsed)
      }
    })
    return () => {
      unsubscribe()
      if (timer !== null) clearTimeout(timer)
      if (rafId !== null) cancelAnimationFrame(rafId)
    }
  }, [applyDisplay, motionTelemetry])

  const battery = typeof robotStatus?.battery === 'number' && Number.isFinite(robotStatus.battery)
    ? Math.round(robotStatus.battery)
    : null
  const temperature = typeof robotStatus?.temperature === 'number' && Number.isFinite(robotStatus.temperature)
    ? Math.round(robotStatus.temperature)
    : null
  const fsmLabel = formatRobotFsm(robotStatus?.fsm, 'zh')
  const robotStatusTitle = formatRobotStatusTitle(robotStatus, 'zh')
  const mapShort = shortMapLabel(activeMapName ?? null)
  const hasLocAnchor = Boolean(mapShort || poseLabel)
  const canOpenLocPopover = !observe && canRelocalize && !isMappingWorkspace && !isMappingSession

  useEffect(() => {
    contextRef.current = { connected, env, localization, rasterNowS, fallbackOdom, motionTelemetry }
    applyDisplay(false)
  }, [applyDisplay, connected, env, localization, rasterNowS, fallbackOdom, motionTelemetry])

  const { fresh, speedInt, speedDec, posX, posY, heightZ, yawDeg, distance } = initialDisplay

  return (
    <div className={styles.centerTelemetry} aria-label="运行数据" data-expanded={metricsOpen || undefined}>
      <div className={styles.speedHero} title="实时前进速度">
        <span ref={liveDotRef} className={styles.telemetryDot} data-live={fresh || undefined} aria-hidden="true" />
        <span className={styles.speedValue}>
          <span ref={speedIntRef} className={styles.speedInt}>{speedInt}</span>
          <span ref={speedDecRef} className={styles.speedDec} hidden={speedDec === null}>{speedDec !== null ? `.${speedDec}` : ''}</span>
        </span>
        <span className={styles.speedUnit}>m/s</span>
        {typeof selectedGoalDistance === 'number' && Number.isFinite(selectedGoalDistance) && (
          <span className={styles.targetVector} title="距目标距离">
            → {selectedGoalDistance.toFixed(1)}<small>m</small>
          </span>
        )}
      </div>
      <button type="button" className={styles.telemetryToggle} aria-expanded={metricsOpen}
        aria-label={metricsOpen ? '收起运行数据' : '展开运行数据'}
        onClick={() => { setMetricsOpen(open => !open); setLocPopoverOpen(false) }}>
        <ChevronDown size={15} aria-hidden="true" />
      </button>
      <span ref={distanceWrapRef} className={styles.tripDistance} title="本次累计里程">
        <span>里程</span><strong>{distance}</strong><small>m</small>
      </span>
      {hasLocAnchor && canOpenLocPopover && (
        <div ref={locPopoverRef} className={styles.telemetryLocAnchor} onPointerDown={event => event.stopPropagation()}>
          <button type="button" className={styles.telemetryLocTrigger}
            aria-expanded={locPopoverOpen} aria-label="定位与重定位操作"
            title={[mapShort, poseLabel].filter(Boolean).join(' · ')}
            onClick={() => setLocPopoverOpen(open => !open)}>
            <LocateFixed size={15} aria-hidden="true" />定位
            <ChevronDown size={13} className={styles.telemetryLocChevron} data-open={locPopoverOpen || undefined} aria-hidden="true" />
          </button>
          {locPopoverOpen && (
            <div className={styles.locPopover} data-loc-popover="true" role="dialog" aria-label="快捷重定位">
              <div className={styles.locPopoverHead}>
                <span className={styles.locPopoverMap}>{mapShort || '未加载地图'}</span>
                {onOpenSavedMap && (
                  <button type="button" className={styles.locPopoverLink}
                    onClick={() => { setLocPopoverOpen(false); onOpenSavedMap() }}>
                    <MapIcon size={12} aria-hidden="true" />切换地图
                  </button>
                )}
              </div>
              {savedMapRelocalizeSupported && activeMapName ? (
                <div className={styles.locPopoverActions}>
                  {onGlobalRelocalize && (
                    <button type="button" className={styles.locPopoverBtn} disabled={quickRelocPending || !connected}
                      onClick={() => { setLocPopoverOpen(false); onGlobalRelocalize() }}>
                      <RefreshCw size={13} aria-hidden="true" />{quickRelocPending ? '匹配中…' : '自动重定位'}
                    </button>
                  )}
                  {onToggleQuickReloc && (
                    <button type="button" className={styles.locPopoverBtn} data-active={quickRelocPick || undefined}
                      disabled={!connected}
                      onClick={() => { setLocPopoverOpen(false); onToggleQuickReloc() }}>
                      <LocateFixed size={13} aria-hidden="true" />{quickRelocPick ? '退出点选' : '点选位姿'}
                    </button>
                  )}
                </div>
              ) : (
                <div className={styles.locPopoverNote}>
                  {activeMapName ? '当前模式不支持重定位' : '先加载地图再重定位'}
                </div>
              )}
              {(onOpenLocalizationDrawer || onOpenLocationsDrawer) && (
                <div className={styles.locPopoverFooterRow}>
                  {onOpenLocalizationDrawer && (
                    <button type="button" className={styles.locPopoverMore}
                      onClick={() => { setLocPopoverOpen(false); onOpenLocalizationDrawer() }}>
                      手动输入位姿
                    </button>
                  )}
                  {onOpenLocationsDrawer && (
                    <button type="button" className={styles.locPopoverMore}
                      onClick={() => { setLocPopoverOpen(false); onOpenLocationsDrawer() }}>
                      <MapPin size={12} aria-hidden="true" />常用位置
                    </button>
                  )}
                </div>
              )}
            </div>
          )}
        </div>
      )}
      <div ref={poseRowRef} className={styles.telemetryRow} aria-label="定位位姿">
        <span><span>X</span><strong>{posX}</strong></span>
        <span><span>Y</span><strong>{posY}</strong></span>
        <span><span>Z</span><strong>{heightZ}</strong><small>m</small></span>
        <span><span>航向</span><strong>{yawDeg}</strong></span>
      </div>
      <div className={styles.telemetryRow}>
        {fsmLabel && (
          <span title={robotStatusTitle || fsmLabel}><span>机身</span><strong>{fsmLabel}</strong></span>
        )}
        {battery !== null && (
          <span title={robotStatusTitle || undefined}><span>电量</span><strong>{battery}</strong><small>%</small></span>
        )}
        {temperature !== null && (
          <span title={robotStatusTitle || undefined}><span>温度</span><strong>{temperature}</strong><small>°C</small></span>
        )}
      </div>
    </div>
  )
})

export const SceneHud = memo(function SceneHud(props: SceneHudProps) {
  const {
    observe, isMappingWorkspace, isMappingSession, mapEditing, stairEditing,
    drawerOpen, inspectorOpen, teleopMode, routeMode = false,
    followRobot = false, isTopView = false,
    quickRelocPick = false, quickRelocPending = false,
    savedMapRelocalizeSupported = false, currentProduct, productSwitchAllowed,
    productSwitchReason, mappingNotice, activeMapName, poseLabel, robotStatus,
    selectedGoalDistance, layers, elevationState, nativeTraversabilityState,
    safetyView, safetyEnvelope, localPlannerSampleWarningText, cameraVisible, cameraAvailable,
    cameraHasFrame, cameraLastFrameAt, cameraStatus, cameraPipLabel, cameraToggleRef,
    layerTriggerRef, hoverCoordsRef, connected, env, localization, rasterNowS,
    fallbackOdom, motionTelemetry, onStartMapping, onToggleTeleop, onToggleRouteMode,
    onToggleCamera, onToggleLayers, onCancelLayerDismiss, onLeaveLayers,
    canSaveLiveMap, canUseRoutes = false, canRelocalize = false, teleopIsTakeover = false,
    canFollow = false, followActive = false, followBusy = false, onToggleFollow,
    saveActive, saveBlockedReason, onOpenSaveModal,
    onOpenSavedMap, onGlobalRelocalize, onToggleQuickReloc, onOpenLocalizationDrawer, onOpenLocationsDrawer,
    onRecenterRobot, onToggleTopView, onFitMap, onZoomIn, onZoomOut,
    mapFloors = [], activeFloorIndex = null, robotFloorIndex = null, onSelectFloor,
    explodedView = false, onToggleExplodedView,
    cameraViewMode = 'orbit', onToggleChaseCam,
    rulerMode = false, rulerMetrics = null, rulerPointCount = 0, onToggleRuler, onClearRuler,
    onOpenCommandPalette,
    activeTask, activeGoalFloorLabel = null, onStopActiveGoal,
    notificationBell, teleopDock, onAlertTarget,
  } = props

  const showSpatialRail = !mapEditing && !stairEditing && !inspectorOpen && !(drawerOpen && !observe)
  const orderedFloors = mapFloors.length >= 2 ? [...mapFloors].reverse() : []
  const showViewStatus = !mapEditing && !stairEditing && (rulerMode || explodedView || cameraViewMode === 'chase')

  return (
    <>
      <div className={styles.canvasControls}>
        {teleopDock}
        {!isMappingWorkspace && isMappingSession && (
          <div className={styles.sceneAlert} role="status">
            <MapPinned size={16} /><span>建图中，请先保存地图再导航</span>
          </div>
        )}
        {isMappingWorkspace && !isMappingSession && (
          <div className={styles.sceneAlert} role="status">
            <MapPinned size={16} /><span>尚未开始建图</span>
            {!observe && (
              <button type="button" className={`${styles.toolbarBtnPrimary} ${styles.sceneAlertAction}`}
                disabled={!productSwitchAllowed} title={productSwitchReason || '开始建图'}
                onClick={onStartMapping}>开始建图</button>
            )}
          </div>
        )}
        {mappingNotice && (
          <div className={styles.sceneAlert} role="status">
            <Info size={16} aria-hidden="true" />
            <span className={styles.capacityNotice}>{mappingNotice}</span>
          </div>
        )}
        {(layers.elevation || layers.nativeTraversability || layers.localPlanner) && (
          <div className={styles.sceneLegendStack}>
            {layers.elevation && (
              <div className={sceneLayerLegendClass(elevationState.status)} aria-label="高程图例">
                <strong>观测高程</strong>
                {elevationState.status === 'ready' && (
                  <>
                    <span className={styles.elevationRamp} />
                    <span className={styles.legendRange}>
                      <b>{elevationState.minZ.toFixed(2)} m</b>
                      <b>{elevationState.maxZ.toFixed(2)} m</b>
                    </span>
                  </>
                )}
                {elevationState.status !== 'ready' && <small>{elevationState.message}</small>}
              </div>
            )}
            {layers.nativeTraversability && (
              <div className={sceneLayerLegendClass(nativeTraversabilityState.status)} aria-label="实时风险图例">
                <strong>实时风险</strong>
                <div className={styles.costLegendItems}>
                  <span><i className={styles.costSoft} />低</span>
                  <span><i className={styles.costLethal} />高</span>
                </div>
                {nativeTraversabilityState.status !== 'ready' && <small>{nativeTraversabilityState.message}</small>}
              </div>
            )}
            {layers.localPlanner && (
              <div className={styles.localPlannerLegend} aria-label="安全诊断图例">
                <strong>{safetyView === 'slice' ? '高度切片' : '三维诊断'}</strong>
                <span><i className={styles.legendLine} style={{ background: '#59bfff' }} />机身包络</span>
                <span><i className={styles.legendMark} style={{ background: '#fff' }} />查询点</span>
                <span><i className={styles.legendMark} style={{ background: '#ff6b57' }} />占据格</span>
                {safetyEnvelope && (
                  <small>半径 {(safetyEnvelope.radius * 100).toFixed(0)} cm · 偏移 ±{(safetyEnvelope.offset * 100).toFixed(0)} cm</small>
                )}
                {safetyView === 'volume' && (
                  <>
                    <span><i className={`${styles.legendMark} ${styles.legendObstacle}`} />障碍点</span>
                    <span><i className={`${styles.legendMark} ${styles.legendTerrain}`} />坡度风险</span>
                    <span><i className={`${styles.legendLine} ${styles.legendCandidate}`} />候选轨迹</span>
                    <span><i className={`${styles.legendLine} ${styles.legendSelected}`} />选中轨迹</span>
                    {localPlannerSampleWarningText && <small>{localPlannerSampleWarningText}</small>}
                  </>
                )}
              </div>
            )}
          </div>
        )}
      </div>

      {!observe && supportsWebTeleop(currentProduct) && (
        <button type="button" className={styles.teleopDockBtn}
          aria-label={teleopMode ? (teleopIsTakeover ? '退出接管' : '退出遥控') : (teleopIsTakeover ? '人工接管' : '遥控')}
          title={teleopMode ? (teleopIsTakeover ? '退出接管' : '退出遥控') : (teleopIsTakeover ? '人工接管' : '遥控')}
          aria-pressed={teleopMode}
          onPointerDown={event => event.stopPropagation()}
          onClick={onToggleTeleop}>
          <Gamepad2 size={18} aria-hidden="true" />
          <span>{teleopMode ? (teleopIsTakeover ? '退出接管' : '退出遥控') : (teleopIsTakeover ? '人工接管' : '遥控')}</span>
        </button>
      )}

      <div className={styles.hudLayout}>
        <div className={styles.mapTools} onPointerDown={event => event.stopPropagation()}>
          <div className={styles.sceneToolGroup} role="group" aria-label="场景工具">
            {!observe && !mapEditing && !stairEditing && (isMappingWorkspace || canSaveLiveMap) && onOpenSaveModal && (
              <>
                <button type="button" className={styles.sceneSaveBtn}
                  disabled={Boolean(saveBlockedReason) || Boolean(saveActive)}
                  aria-label={saveActive ? '保存中' : '保存地图'}
                  title={saveBlockedReason || '保存地图'}
                  onClick={onOpenSaveModal}>
                  <Save size={16} aria-hidden="true" /><span>{saveActive ? '保存中…' : '保存地图'}</span>
                </button>
                <span className={styles.toolHairline} aria-hidden="true" />
              </>
            )}
            {!observe && !mapEditing && !stairEditing && onOpenSavedMap && (
              <>
                <button type="button" className={styles.cameraToggle}
                  aria-label="地图库" title="地图库"
                  onClick={onOpenSavedMap}>
                  <MapIcon size={16} aria-hidden="true" /><span>地图库</span>
                </button>
                <span className={styles.toolHairline} aria-hidden="true" />
              </>
            )}
            {!observe && !mapEditing && !stairEditing && canFollow && onToggleFollow && (
              <>
                <button type="button" className={styles.cameraToggle}
                  data-active={followActive || undefined}
                  aria-label={followActive ? '停止跟人' : '跟人'}
                  aria-pressed={followActive}
                  disabled={followBusy}
                  title={followActive ? '停止跟人' : '目标跟随'}
                  onClick={onToggleFollow}>
                  <UserCheck size={16} aria-hidden="true" /><span>{followActive ? '停止跟人' : '跟人'}</span>
                </button>
                <span className={styles.toolHairline} aria-hidden="true" />
              </>
            )}
            {!observe && canUseRoutes && !mapEditing && !stairEditing && onToggleRouteMode && (
              <>
                <button type="button" className={styles.cameraToggle}
                  data-active={routeMode || undefined}
                  aria-label={routeMode ? '退出多点路线' : '多点巡检路线'}
                  aria-pressed={routeMode}
                  title={routeMode ? '返回单点导航' : '多点巡检路线'}
                  onClick={onToggleRouteMode}>
                  <Route size={16} aria-hidden="true" /><span>路线</span>
                </button>
                <span className={styles.toolHairline} aria-hidden="true" />
              </>
            )}
            {cameraAvailable && (
              <>
                <button ref={cameraToggleRef} type="button" id="scene-camera-toggle" className={`${styles.cameraToggle} ${styles.cameraEntry}`}
                  aria-label={cameraVisible ? '收起相机' : '显示相机'} aria-pressed={cameraVisible}
                  title={cameraVisible ? cameraPipLabel : '显示相机'}
                  onClick={onToggleCamera}>
                  <Camera size={17} aria-hidden="true" /><span>相机</span>
                  {cameraVisible && (
                    <small className={styles.cameraState} role="status" aria-label={cameraPipLabel}
                      title={isDebugMode() && cameraStatus?.available
                        ? `${cameraPipLabel} · 彩色 ${cameraStatus.color.fps.toFixed(0)} fps · 深度 ${cameraStatus.depth.fps.toFixed(0)} fps`
                        : cameraPipLabel}>
                      {cameraHasFrame ? '实时' : cameraLastFrameAt ? '中断' : '等待'}
                    </small>
                  )}
                </button>
                <span className={styles.toolHairline} aria-hidden="true" />
              </>
            )}
            <button ref={layerTriggerRef} type="button" className={styles.cameraToggle} aria-label="图层" title="图层"
              onPointerEnter={onCancelLayerDismiss} onPointerLeave={onLeaveLayers}
              aria-expanded={inspectorOpen && !drawerOpen} aria-controls="scene-inspector"
              onClick={onToggleLayers}>
              <Layers2 size={17} aria-hidden="true" /><span>图层</span>
            </button>
            {notificationBell && (
              <>
                <span className={styles.toolHairline} aria-hidden="true" />
                {notificationBell}
              </>
            )}
          </div>
        </div>
        {!mapEditing && !stairEditing && (
          <CenterTelemetryBar
            observe={observe}
            isMappingWorkspace={isMappingWorkspace}
            isMappingSession={isMappingSession}
            connected={connected}
            env={env}
            localization={localization}
            rasterNowS={rasterNowS}
            fallbackOdom={fallbackOdom}
            motionTelemetry={motionTelemetry}
            activeMapName={activeMapName}
            poseLabel={poseLabel}
            robotStatus={robotStatus}
            selectedGoalDistance={selectedGoalDistance}
            canRelocalize={canRelocalize}
            savedMapRelocalizeSupported={savedMapRelocalizeSupported}
            quickRelocPick={quickRelocPick}
            quickRelocPending={quickRelocPending}
            onOpenSavedMap={onOpenSavedMap}
            onGlobalRelocalize={onGlobalRelocalize}
            onToggleQuickReloc={onToggleQuickReloc}
            onOpenLocalizationDrawer={onOpenLocalizationDrawer}
            onOpenLocationsDrawer={onOpenLocationsDrawer}
          />
        )}
        <div className={styles.hudNotices}>
          <div className={styles.alertSlot} ref={onAlertTarget} />
          {activeTask && !observe && (
            <div className={styles.statusIsland} role="status" data-task={activeTask.state}
              onPointerDown={event => event.stopPropagation()}>
              <Route size={16} aria-hidden="true" />
              <span className={styles.islandText}>{activeTask.label}</span>
              {activeGoalFloorLabel && <span className={styles.destination}>{activeGoalFloorLabel}</span>}
              {onStopActiveGoal && (
                <button type="button" className={styles.islandBtnDanger} onClick={onStopActiveGoal}>
                  <Square size={11} aria-hidden="true" /><span>停止导航</span>
                </button>
              )}
            </div>
          )}
          {showViewStatus && (
            <div className={styles.statusIsland} role="status" aria-live="polite" onPointerDown={event => event.stopPropagation()}>
              {rulerMode ? (
                <>
                  <Ruler size={15} aria-hidden="true" />
                  <span className={styles.islandText}>
                    {rulerMetrics
                      ? `${rulerMetrics.directDistanceM.toFixed(2)}m · ΔZ ${rulerMetrics.deltaZM >= 0 ? '+' : ''}${rulerMetrics.deltaZM.toFixed(2)}m · ${rulerMetrics.slopeDeg.toFixed(1)}°`
                      : rulerPointCount === 1 ? '点选第二点' : '点选两点测距'}
                  </span>
                  {rulerPointCount > 0 && onClearRuler && (
                    <button type="button" className={styles.islandBtn} onClick={onClearRuler}>清空</button>
                  )}
                  {onToggleRuler && (
                    <button type="button" className={styles.islandBtnPrimary} onClick={onToggleRuler}>完成</button>
                  )}
                </>
              ) : explodedView ? (
                <>
                  <Layers size={15} aria-hidden="true" />
                  <span className={styles.islandText}>分层展开</span>
                  {onToggleExplodedView && (
                    <button type="button" className={styles.islandBtnPrimary} onClick={onToggleExplodedView}>合拢</button>
                  )}
                </>
              ) : (
                <>
                  <Video size={15} aria-hidden="true" />
                  <span className={styles.islandText}>跟随视角</span>
                  {onToggleChaseCam && (
                    <button type="button" className={styles.islandBtn} onClick={onToggleChaseCam}>退出</button>
                  )}
                </>
              )}
            </div>
          )}
        </div>
      </div>

      {showSpatialRail && (
        <aside className={styles.spatialRail} aria-label="视角与楼层控制" onPointerDown={event => event.stopPropagation()}>
          {orderedFloors.length >= 2 && onSelectFloor && (
            <div className={styles.railGroup} role="group" aria-label="楼层视图">
              <button
                type="button"
                className={styles.railFloorBtn}
                aria-pressed={activeFloorIndex === null && !explodedView}
                title="显示全部楼层"
                onClick={() => onSelectFloor(null)}
              >
                全层
              </button>
              {orderedFloors.map(floor => {
                const storyColor = floor.index === 0 ? '#3b82f6'
                  : floor.index === 1 ? '#14b8a6'
                    : floor.index === 2 ? '#f59e0b'
                      : '#818cf8'
                return (
                  <button
                    key={floor.index}
                    type="button"
                    className={styles.railFloorBtn}
                    aria-pressed={activeFloorIndex === floor.index && !explodedView}
                    title={`${floor.label} (Z ${floor.z.toFixed(1)}m)`}
                    onClick={() => onSelectFloor(floor)}
                  >
                    <i className={styles.railFloorSwatch} style={{ background: storyColor }} aria-hidden="true" />
                    <span>{floor.label}</span>
                    {robotFloorIndex === floor.index && (
                      <i className={styles.railRobotDot} aria-label="机器人所在楼层" />
                    )}
                  </button>
                )
              })}
              {onToggleExplodedView && (
                <>
                  <span className={styles.railDivider} aria-hidden="true" />
                  <button
                    type="button"
                    className={styles.railBtn}
                    aria-pressed={explodedView}
                    aria-label={explodedView ? '合拢楼层' : '分层展开'}
                    title={explodedView ? '合拢楼层 (E)' : '分层展开 (E)'}
                    onClick={onToggleExplodedView}
                  >
                    <Layers size={16} aria-hidden="true" />
                  </button>
                </>
              )}
            </div>
          )}
          {(onRecenterRobot || onToggleChaseCam || onToggleTopView || onFitMap || onZoomIn || onZoomOut) && (
            <div className={`${styles.railGroup} ${styles.viewRail}`} role="group" aria-label="视角控制">
              {onToggleChaseCam && (
                <button
                  type="button"
                  className={styles.railBtn}
                  aria-pressed={cameraViewMode === 'chase'}
                  aria-label="跟随视角"
                  title="跟随视角 (V)"
                  onClick={onToggleChaseCam}
                >
                  <Video size={16} aria-hidden="true" />
                </button>
              )}
              {onRecenterRobot && (
                <button
                  type="button"
                  className={styles.railBtn}
                  aria-pressed={followRobot && cameraViewMode !== 'chase'}
                  aria-label="居中跟随"
                  title="居中跟随 (R)"
                  onClick={onRecenterRobot}
                >
                  <Crosshair size={16} aria-hidden="true" />
                </button>
              )}
              {onToggleTopView && (
                <button
                  type="button"
                  className={styles.railBtn}
                  aria-pressed={isTopView}
                  aria-label="俯视视角"
                  title="俯视切换 (T)"
                  onClick={onToggleTopView}
                >
                  <Compass size={16} aria-hidden="true" />
                </button>
              )}
              {onFitMap && (
                <button
                  type="button"
                  className={styles.railBtn}
                  aria-label="缩放全图"
                  title="查看全图 (F)"
                  onClick={onFitMap}
                >
                  <Maximize2 size={16} aria-hidden="true" />
                </button>
              )}
              {(onZoomIn || onZoomOut) && <span className={styles.railDivider} aria-hidden="true" />}
              {onZoomIn && (
                <button
                  type="button"
                  className={styles.railBtn}
                  aria-label="放大视角"
                  title="放大"
                  onClick={onZoomIn}
                >
                  <Plus size={16} aria-hidden="true" />
                </button>
              )}
              {onZoomOut && (
                <button
                  type="button"
                  className={styles.railBtn}
                  aria-label="缩小视角"
                  title="缩小"
                  onClick={onZoomOut}
                >
                  <Minus size={16} aria-hidden="true" />
                </button>
              )}
            </div>
          )}
          {(onToggleRuler || onOpenCommandPalette) && (
            <div className={styles.railGroup} role="group" aria-label="空间工具">
              {onToggleRuler && (
                <button
                  type="button"
                  className={styles.railBtn}
                  aria-pressed={rulerMode}
                  aria-label="三维测距"
                  title="三维测距 (M)"
                  onClick={onToggleRuler}
                >
                  <Ruler size={16} aria-hidden="true" />
                </button>
              )}
              {onOpenCommandPalette && (
                <button
                  type="button"
                  className={styles.railBtn}
                  aria-label="快捷命令"
                  title="快捷命令 (Ctrl+K)"
                  onClick={onOpenCommandPalette}
                >
                  <Command size={15} aria-hidden="true" />
                </button>
              )}
            </div>
          )}
        </aside>
      )}

      {!mapEditing && (
        <div className={styles.bottomRightHud}>
          <span ref={hoverCoordsRef} className={styles.hoverCoordsBadge} aria-hidden="true" />
          {layers.grid && (
            <div className={styles.gridScaleBadge} aria-label="参考网格尺寸">
              <span className={styles.scaleBarTicks} aria-hidden="true" />
              <span>小格 <strong>1 m</strong> · 大格 <strong>5 m</strong></span>
            </div>
          )}
        </div>
      )}
    </>
  )
})
