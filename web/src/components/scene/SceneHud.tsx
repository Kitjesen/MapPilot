import { memo, useEffect, useState, type PointerEvent as ReactPointerEvent, type RefObject } from 'react'
import { Camera, Gamepad2, Grid3x3, Info, Layers2, MapPinned } from 'lucide-react'
import type { CameraMediaStatus, OdometryEvent, ProductName } from '../../types'
import type { MotionTelemetryStream } from '../../services/motionTelemetryStream.ts'
import { freshScenePose, projectScenePose } from '../../services/sceneTelemetry.ts'
import { supportsWebTeleop } from '../../services/teleopControl.ts'
import type { ElevationLayerState } from '../scene3d/layers/elevationLayer.ts'
import type { NativeTraversabilityLayerState } from '../scene3d/layers/traversabilityLayer.ts'
import type { SafetyEnvelope } from '../scene3d/layers/safetyEnvelope.ts'
import { formatTelemetryValue, type SceneLayers } from './sceneFormat.ts'
import styles from '../SceneView.module.css'

const TELEMETRY_HZ_INTERVAL_MS = 200

export interface SceneHudProps {
  observe: boolean
  isMappingWorkspace: boolean
  isMappingSession: boolean
  mapEditing: boolean
  stairEditing: boolean
  drawerOpen: boolean
  inspectorOpen: boolean
  teleopMode: boolean
  currentProduct?: ProductName | null
  productSwitchAllowed: boolean
  productSwitchReason: string
  mappingNotice: string | null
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
  onToggleCamera: () => void
  onToggleLayers: () => void
  onCancelLayerDismiss: () => void
  onLeaveLayers: (event: ReactPointerEvent) => void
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

/** 5 Hz isolated telemetry bar driven by external motion stream (zero SceneView rerenders). */
const CenterTelemetryBar = memo(function CenterTelemetryBar({
  connected,
  env,
  localization,
  rasterNowS,
  fallbackOdom,
  motionTelemetry,
}: {
  connected: boolean
  env?: string
  localization?: Record<string, unknown> | null
  rasterNowS: number
  fallbackOdom: OdometryEvent | null
  motionTelemetry?: MotionTelemetryStream
}) {
  const [liveOdom, setLiveOdom] = useState<OdometryEvent | null>(() => motionTelemetry?.getSnapshot().odometry ?? fallbackOdom)

  useEffect(() => {
    if (!motionTelemetry) {
      setLiveOdom(fallbackOdom)
      return
    }
    setLiveOdom(motionTelemetry.getSnapshot().odometry ?? fallbackOdom)
    let timer: ReturnType<typeof setTimeout> | null = null
    let lastFlush = performance.now()
    const flush = () => {
      timer = null
      lastFlush = performance.now()
      setLiveOdom(motionTelemetry.getSnapshot().odometry)
    }
    const unsubscribe = motionTelemetry.subscribe(() => {
      const next = motionTelemetry.getSnapshot().odometry
      const elapsed = performance.now() - lastFlush
      if (next === null || elapsed >= TELEMETRY_HZ_INTERVAL_MS) {
        if (timer !== null) { clearTimeout(timer); timer = null }
        flush()
      } else if (timer === null) {
        timer = setTimeout(flush, TELEMETRY_HZ_INTERVAL_MS - elapsed)
      }
    })
    return () => {
      unsubscribe()
      if (timer !== null) clearTimeout(timer)
    }
  }, [motionTelemetry, fallbackOdom])

  const odom = liveOdom ?? fallbackOdom
  const fresh = connected && freshScenePose(odom?.ts, rasterNowS, env, localization)
  const mapOdom = fresh ? projectScenePose(odom) : null
  const speed = mapOdom ? formatTelemetryValue(mapOdom.vx, 2) : '--'
  const distance = mapOdom && typeof odom?.session_distance_m === 'number'
    ? formatTelemetryValue(odom.session_distance_m, 1)
    : '—'
  const yawDeg = mapOdom ? `${formatTelemetryValue((mapOdom.yaw * 180) / Math.PI, 0)}°` : '--'

  return (
    <div className={styles.centerTelemetry} aria-label="运行数据">
      <span title="实时前进速度"><span>速度</span><strong>{speed}</strong><small>m/s</small></span>
      <span title="本次累计里程"><span>里程</span><strong>{distance}</strong><small>m</small></span>
      <span><span>朝向</span><strong>{yawDeg}</strong></span>
    </div>
  )
})

export const SceneHud = memo(function SceneHud(props: SceneHudProps) {
  const {
    observe, isMappingWorkspace, isMappingSession, mapEditing, stairEditing,
    drawerOpen, inspectorOpen, teleopMode, currentProduct, productSwitchAllowed,
    productSwitchReason, mappingNotice, layers, elevationState, nativeTraversabilityState,
    safetyView, safetyEnvelope, localPlannerSampleWarningText, cameraVisible, cameraAvailable,
    cameraHasFrame, cameraLastFrameAt, cameraStatus, cameraPipLabel, cameraToggleRef,
    layerTriggerRef, hoverCoordsRef, connected, env, localization, rasterNowS,
    fallbackOdom, motionTelemetry, onStartMapping, onToggleTeleop, onToggleCamera,
    onToggleLayers, onCancelLayerDismiss, onLeaveLayers,
  } = props

  return (
    <>
      <div className={styles.canvasControls}>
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

      <div className={styles.mapTools} onPointerDown={event => event.stopPropagation()}>
        {!observe && supportsWebTeleop(currentProduct) && (
          <button type="button" className={`${styles.cameraToggle} ${styles.teleopToggle}`}
            aria-label={teleopMode ? '退出遥控' : currentProduct === 'nav' ? '人工接管' : '遥控'}
            title={teleopMode ? '退出遥控' : currentProduct === 'nav' ? '人工接管' : '遥控'}
            aria-pressed={teleopMode} onClick={onToggleTeleop}>
            <Gamepad2 size={19} aria-hidden="true" />
            <span>{teleopMode ? '退出遥控' : currentProduct === 'nav' ? '人工接管' : '遥控'}</span>
          </button>
        )}
        <div className={styles.sceneToolGroup} role="group" aria-label="场景工具">
          {cameraAvailable && (
            <button ref={cameraToggleRef} type="button" id="scene-camera-toggle" className={`${styles.cameraToggle} ${styles.cameraEntry}`}
              aria-label={cameraVisible ? '收起相机' : '显示相机'} aria-pressed={cameraVisible}
              title={cameraVisible ? cameraPipLabel : '显示相机'}
              onClick={onToggleCamera}>
              <Camera size={18} aria-hidden="true" /><span>相机</span>
              {cameraVisible && (
                <small className={styles.cameraState} role="status" aria-label={cameraPipLabel}
                  title={cameraStatus?.available
                    ? `${cameraPipLabel} · 彩色 ${cameraStatus.color.fps.toFixed(0)} fps · 深度 ${cameraStatus.depth.fps.toFixed(0)} fps`
                    : cameraPipLabel}>
                  {cameraHasFrame ? '实时' : cameraLastFrameAt ? '中断' : '等待'}
                </small>
              )}
            </button>
          )}
          <button ref={layerTriggerRef} type="button" className={styles.cameraToggle} aria-label="图层" title="图层"
            onPointerEnter={onCancelLayerDismiss} onPointerLeave={onLeaveLayers}
            aria-expanded={inspectorOpen && !drawerOpen} aria-controls="scene-inspector"
            onClick={onToggleLayers}>
            <Layers2 size={18} aria-hidden="true" /><span>图层</span>
          </button>
        </div>
      </div>

      {!mapEditing && !stairEditing && (
        <CenterTelemetryBar
          connected={connected}
          env={env}
          localization={localization}
          rasterNowS={rasterNowS}
          fallbackOdom={fallbackOdom}
          motionTelemetry={motionTelemetry}
        />
      )}

      {!mapEditing && (
        <div className={styles.bottomRightHud}>
          <span ref={hoverCoordsRef} className={styles.hoverCoordsBadge} aria-hidden="true" />
          {layers.grid && (
            <div className={styles.gridScaleBadge} aria-label="参考网格尺寸">
              <Grid3x3 size={13} aria-hidden="true" />
              <span>小格 <strong>1 m</strong> · 大格 <strong>5 m</strong></span>
            </div>
          )}
        </div>
      )}
    </>
  )
})
