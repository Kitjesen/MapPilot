import { lazy, memo, Suspense, type PointerEvent as ReactPointerEvent, type ReactNode, type RefObject } from 'react'
import {
  Activity, Bot, CircleDot, Cloud, Grid3x3, Layers2, LocateFixed,
  MapPinned, Navigation, Pencil, Play, Radio, Route, SlidersHorizontal, Target, Trash2, X,
} from 'lucide-react'
import type { Locale } from '../../i18n'
import type { RecordingStatusResponse, SSEState, ToastKind } from '../../types'
import type { BinaryCloud } from '../../hooks/useBinaryCloud'
import type { MappingObservationState } from '../../services/mappingObservation.ts'
import type { NavigationStatusPresentation } from '../../services/navigationStatus'
import type { StairScene } from '../../types/stairs'
import { CLOUD_HEIGHT_GRADIENT, CLOUD_HEIGHT_MAX, CLOUD_HEIGHT_MIN } from '../../services/cloudHeightColor.ts'
import { HeightRangeControl } from '../HeightRangeControl'
import { RobotJointStatus } from '../RobotJointStatus.tsx'
import type { StairEditorHandle } from '../StairEditor'
import { formatCount, formatHz, numericMetric, type NavigationSelectionMode, type SceneLayers } from './sceneFormat.ts'
import styles from '../SceneView.module.css'

const StairEditor = lazy(() => import('../StairEditor').then(m => ({ default: m.StairEditor })))
const RecordingPanel = lazy(() => import('../RecordingPanel').then(m => ({ default: m.RecordingPanel })))

function LayerButton({ active, icon, label, onClick }: {
  active: boolean
  icon: ReactNode
  label: string
  onClick: () => void
}) {
  return (
    <button
      type="button"
      className={active ? styles.layerBtnActive : styles.layerBtn}
      onClick={onClick}
      aria-pressed={active}
    >
      {icon}
      <span>{label}</span>
    </button>
  )
}

export interface SceneInspectorProps {
  inspectorPanelRef: RefObject<HTMLElement | null>
  layerTriggerRef: RefObject<HTMLButtonElement | null>
  stairEditorRef: RefObject<StairEditorHandle | null>
  observe: boolean
  drawerOpen: boolean
  inspectorOpen: boolean
  inspectorTab: 'status' | 'layers' | 'tools'
  isMappingWorkspace: boolean
  isMappingSession: boolean
  showGlobalMapping: boolean
  showMappingObservation: boolean
  mappingView: 'coverage' | 'points' | 'global'
  mappingObservation: MappingObservationState
  sceneDebugTools: boolean
  navigationSelectionMode: NavigationSelectionMode
  sseState: SSEState
  locale: Locale
  robotModel?: 'go2' | 'thunder_v4'
  robotStatusMessage: string | null
  navigationView: NavigationStatusPresentation
  resumePending: boolean
  resumeError: string | null
  resetEstopReason?: string
  displayRobotX: string
  displayRobotY: string
  displayRobotZ: string
  displayYawDeg: string
  missionStateLabel: string
  plannerLabel: string
  canSendGoal: boolean
  goalDisabledReason: string
  nativeFresh: boolean
  requestValues: string[]
  finalCommandValues: string[]
  lastLocalReason?: string
  sensorDiagnosticsVisible: boolean
  alignedScanCloud: BinaryCloud | null
  scanCloud: BinaryCloud
  cloud: BinaryCloud
  telemetryFresh: boolean
  processedScanHz: number
  lidarInputHz?: number
  slamDiag: Record<string, unknown>
  displayedMapPoints?: number
  savedMapForScene?: { mapName: string; contentEpoch?: number | null; frameId: string; points: Float32Array | number[] }
  savedMapLoadError: string | null
  layers: SceneLayers
  liveScanVisible: boolean
  cloudColorMode: 'height' | 'neutral'
  colorHeightRange: { min: number; max: number } | null
  mapColorHeightRange: { min: number; max: number } | null
  pointSize: number
  cloudHeightMode: 'all' | 'follow' | 'fixed'
  cloudMinZ: number | null
  cloudMaxZ: number | null
  cloudHeightDomain: { min: number; max: number }
  cloudHeightAboveBase: number
  cloudHeightBelowBase: number
  poseAvailable: boolean
  robotZ: number
  pendingGoalZ?: number
  safetyView: 'slice' | 'volume'
  stairEditing: boolean
  stairMapKey: string
  recordingView: 'record' | 'history' | null
  recordingStatus: RecordingStatusResponse | null
  recordingStatusError: string | null
  recordingToolbarState: string | null
  recordingToolbarTitle: string
  onCancelLayerDismiss: () => void
  onLeaveLayers: (event: ReactPointerEvent) => void
  onClose: () => void
  onSelectTab: (tab: 'status' | 'layers' | 'tools') => void
  onResumeControl: () => void
  onResetEstop?: () => void
  onToggleLayer: (key: keyof SceneLayers) => void
  onToggleMappingView: () => void
  onToggleLiveScan: () => void
  onCloudColorModeChange: (mode: 'height' | 'neutral') => void
  onPointSizeChange: (size: number) => void
  onCloudHeightModeChange: (mode: 'all' | 'follow' | 'fixed') => void
  onFixedCloudHeightChange: (min: number, max: number) => void
  onCloudHeightAboveChange: (value: number) => void
  onCloudHeightBelowChange: (value: number) => void
  onToggleSensorDiagnostics: () => void
  onSafetyViewChange: (view: 'slice' | 'volume') => void
  onClearTrail: () => void
  onClearCloud: () => void
  onStairSceneChange: (scene: StairScene) => void
  onCloseStairEditor: () => void
  onOpenStairEditor: () => void
  onOpenMapEditor: () => void
  onOpenWorkspaceTool: (tool: 'maps' | 'locations' | 'localization') => void
  onRecordingViewChange: (view: 'record' | 'history' | null) => void
  onRefreshRecordingStatus: () => Promise<void>
  showToast: (msg: string, kind?: ToastKind) => void
}

export const SceneInspector = memo(function SceneInspector(props: SceneInspectorProps) {
  const {
    inspectorPanelRef, layerTriggerRef, stairEditorRef, observe, drawerOpen, inspectorOpen,
    inspectorTab, isMappingWorkspace, isMappingSession, showGlobalMapping, showMappingObservation,
    mappingView, mappingObservation, sceneDebugTools, navigationSelectionMode, sseState, locale,
    robotModel, robotStatusMessage, navigationView, resumePending, resumeError, resetEstopReason,
    displayRobotX, displayRobotY, displayRobotZ, displayYawDeg, missionStateLabel, plannerLabel,
    canSendGoal, goalDisabledReason, nativeFresh, requestValues, finalCommandValues, lastLocalReason,
    sensorDiagnosticsVisible, alignedScanCloud, scanCloud, cloud, telemetryFresh, processedScanHz,
    lidarInputHz, slamDiag, displayedMapPoints, savedMapForScene, savedMapLoadError, layers,
    liveScanVisible, cloudColorMode, colorHeightRange, mapColorHeightRange, pointSize,
    cloudHeightMode, cloudMinZ, cloudMaxZ, cloudHeightDomain, cloudHeightAboveBase,
    cloudHeightBelowBase, poseAvailable, robotZ, pendingGoalZ, safetyView, stairEditing,
    stairMapKey, recordingView, recordingStatus, recordingStatusError, recordingToolbarState,
    recordingToolbarTitle, onCancelLayerDismiss, onLeaveLayers, onClose, onSelectTab,
    onResumeControl, onResetEstop, onToggleLayer, onToggleMappingView, onToggleLiveScan,
    onCloudColorModeChange, onPointSizeChange, onCloudHeightModeChange, onFixedCloudHeightChange,
    onCloudHeightAboveChange, onCloudHeightBelowChange, onToggleSensorDiagnostics,
    onSafetyViewChange, onClearTrail, onClearCloud, onStairSceneChange, onCloseStairEditor,
    onOpenStairEditor, onOpenMapEditor, onOpenWorkspaceTool, onRecordingViewChange,
    onRefreshRecordingStatus, showToast,
  } = props

  const inspectorTabs = [
    { key: 'status', label: '诊断', icon: Activity },
    { key: 'layers', label: '图层', icon: Layers2 },
    ...(!observe ? [{ key: 'tools' as const, label: '操作', icon: SlidersHorizontal }] : []),
  ] as const

  const LayerBtn = ({ k, icon, label }: { k: keyof SceneLayers; icon: ReactNode; label: string }) => (
    <LayerButton active={layers[k]} icon={icon} label={label} onClick={() => onToggleLayer(k)} />
  )

  return (
    <aside
      ref={inspectorPanelRef}
      className={styles.sidePanel}
      id="scene-inspector"
      aria-label="现场面板"
      onPointerEnter={onCancelLayerDismiss}
      onPointerLeave={onLeaveLayers}
      onKeyDown={event => {
        if (event.key === 'Escape' && inspectorTab === 'layers') {
          event.stopPropagation()
          onCancelLayerDismiss()
          onClose()
          layerTriggerRef.current?.focus()
        }
      }}
      hidden={(drawerOpen && !observe) || !inspectorOpen}
    >
      <div className={styles.inspectorHeader}>
        <div
          className={styles.inspectorTabs}
          role="tablist"
          aria-label="现场面板内容"
          onKeyDown={event => {
            if (!['ArrowLeft', 'ArrowRight', 'Home', 'End'].includes(event.key)) return
            event.preventDefault()
            const tabs = [...event.currentTarget.querySelectorAll<HTMLButtonElement>('[role="tab"]')]
            const index = tabs.indexOf(document.activeElement as HTMLButtonElement)
            const next = event.key === 'Home' ? 0 : event.key === 'End' ? tabs.length - 1
              : (index + (event.key === 'ArrowRight' ? 1 : -1) + tabs.length) % tabs.length
            tabs[next]?.click()
            tabs[next]?.focus()
          }}
        >
          {inspectorTabs.map(item => (
            <button key={item.key} role="tab" id={`scene-tab-${item.key}`}
              aria-selected={inspectorTab === item.key} aria-controls={`scene-panel-${item.key}`}
              tabIndex={inspectorTab === item.key ? 0 : -1} onClick={() => onSelectTab(item.key)}>
              <item.icon size={16} />{item.label}
            </button>
          ))}
        </div>
        <button type="button" className={styles.inspectorClose} aria-label="关闭现场面板" title="关闭"
          onClick={() => { onCancelLayerDismiss(); onClose() }}>
          <X size={15} aria-hidden="true" />
        </button>
      </div>

      {/* Status / diagnostics tab */}
      <div className={styles.inspectorBody} role="tabpanel" id="scene-panel-status"
        aria-labelledby="scene-tab-status" hidden={inspectorTab !== 'status'} tabIndex={0}>
        <details className={styles.statusDetails} aria-label="机器人诊断" open>
          <summary>控制与定位</summary>
          {robotStatusMessage && (
            <div className={styles.robotNotice} role="status">
              <p className={styles.statusLine}>{robotStatusMessage}</p>
              {resumePending && <p className={styles.sourceNote}>等待恢复确认</p>}
              {navigationView.control.resumeRequired && resumeError && <p className={styles.issueLine}>{resumeError}</p>}
              {!observe && navigationView.control.resumeRequired && (
                <button className={styles.toolbarBtn} disabled={resumePending || !sseState.connected} onClick={onResumeControl}>
                  {resumePending ? '等待确认…' : '解除控制暂停'}
                </button>
              )}
            </div>
          )}
          {!observe && navigationView.motion.permission.state === 'ESTOPPED' && onResetEstop && (
            <button className={styles.toolbarBtn} disabled={Boolean(resetEstopReason)} title={resetEstopReason || '解除急停'}
              onClick={onResetEstop}>解除急停</button>
          )}
          {robotModel === 'go2' && <RobotJointStatus stream={sseState.jointTelemetry} />}
          <div className={styles.poseGrid}>
            <div className={styles.statItem}><span className={styles.statLabel}>X · m</span><span className={`${styles.statValue} ${styles.robotPositionValue}`}>{displayRobotX}</span></div>
            <div className={styles.statItem}><span className={styles.statLabel}>Y · m</span><span className={`${styles.statValue} ${styles.robotPositionValue}`}>{displayRobotY}</span></div>
            <div className={styles.statItem}><span className={styles.statLabel}>Z · m</span><span className={styles.statValue}>{displayRobotZ}</span></div>
          </div>
          <div className={styles.metricRow}><span>朝向</span><strong className={styles.robotYawValue}>{displayYawDeg}</strong></div>
          <div className={styles.metricRow}><span>任务</span><strong>{sseState.connected ? missionStateLabel : '未连接'}</strong></div>
          {sseState.connected && <p className={styles.statusLine}>{plannerLabel}</p>}
          {!observe && sseState.connected && !canSendGoal && <p className={styles.statusLine}>{goalDisabledReason}</p>}
          {!sseState.connected ? (
            <div className={styles.statusWaiting} role="status">
              <span className={styles.statusSignal} aria-hidden="true" />
              <span><strong>等待连接</strong></span>
            </div>
          ) : (
            <>
              <table className={styles.commandTable} aria-label="请求与输出速度">
                <thead><tr><th></th><th>前后</th><th>左右</th><th>转向</th></tr></thead>
                <tbody>
                  <tr><th scope="row">请求</th>{requestValues.map((v, i) => <td key={i}>{v}</td>)}</tr>
                  <tr><th scope="row">输出</th>{finalCommandValues.map((v, i) => <td key={i}>{v}</td>)}</tr>
                </tbody>
              </table>
              <p className={styles.units}>m/s · rad/s</p>
              <div className={styles.metricRow}><span>运动</span><strong className={styles.statusValue} data-state={navigationView.motion.observation.state}>{navigationView.motion.observation.label}</strong></div>
              <div className={styles.metricRow}><span>导航</span><strong className={styles.statusValue} data-state={navigationView.goalAdmission.state}>{navigationView.goalAdmission.label}</strong></div>
              <details className={styles.metricDetails}>
                <summary>安全状态</summary>
                <div className={styles.metricRow}><span>控制权</span><strong className={styles.statusValue} data-state={navigationView.control.state}>{navigationView.control.label}</strong></div>
                <div className={styles.metricRow}><span>运动许可</span><strong className={styles.statusValue} data-state={navigationView.motion.permission.state}>{navigationView.motion.permission.label}</strong></div>
                <div className={styles.metricRow}><span>停止确认</span><strong className={styles.statusValue} data-state={navigationView.motion.stopConfirmation.state}>{navigationView.motion.stopConfirmation.label}</strong></div>
              </details>
              {sceneDebugTools && nativeFresh && <p className={styles.units}>{lastLocalReason ?? '—'}</p>}
            </>
          )}
        </details>

        {sensorDiagnosticsVisible && (
          <section className={styles.statCard} aria-label="雷达与定位">
            <div className={styles.statCardTitle}>雷达<span>{alignedScanCloud ? `${scanCloud.count.toLocaleString()} 点` : '未更新'}</span></div>
            <details className={styles.statusDetails} open>
              <summary>传感器频率</summary>
              <div className={styles.metricRow}><span>定位</span><strong>{telemetryFresh ? formatHz(processedScanHz) : '—'}</strong></div>
              <div className={styles.metricRow}><span>雷达</span><strong>{telemetryFresh ? formatHz(lidarInputHz) : '—'}</strong></div>
              <div className={styles.metricRow}><span>IMU</span><strong>{telemetryFresh ? formatHz(numericMetric(slamDiag, 'imu_input_hz')) : '—'}</strong></div>
              <div className={styles.metricRow}><span>局部点云</span><strong>{cloud.count > 0 ? `${cloud.count.toLocaleString()} 点` : '—'}</strong></div>
              {sceneDebugTools && <div className={styles.metricRow}><span>地图总点</span><strong>{formatCount(displayedMapPoints)}</strong></div>}
            </details>
          </section>
        )}
      </div>

      {/* Layers tab */}
      <div className={`${styles.inspectorBody} ${styles.layerSettings}`} role="tabpanel" id="scene-panel-layers"
        aria-labelledby="scene-tab-layers" hidden={inspectorTab !== 'layers'} tabIndex={0}>
        {isMappingSession && showGlobalMapping && (cloud.mappingSummary?.droppedFrames ?? 0) > 0
          ? <p className={styles.issueLine}>建图帧缺失</p>
          : isMappingSession && showGlobalMapping && (cloud.mappingSummary?.registrationRejections ?? 0) > 0
            ? <p className={styles.sourceNote}>部分区域待校正</p>
            : null}

        <section className={styles.layerSection} aria-labelledby="scene-layer-title">
          <div className={styles.compactLayerHeader}>
            <strong id="scene-layer-title">显示内容</strong>
            <span title={savedMapLoadError ?? undefined}>
              {isMappingSession
                ? cloud.count > 0 ? `${cloud.count.toLocaleString()} 点` : '等待点云'
                : savedMapForScene ? `${Math.floor(savedMapForScene.points.length / 3).toLocaleString()} 点`
                  : savedMapLoadError ? '加载失败' : '加载中…'}
            </span>
          </div>
          <div className={styles.layerTileGrid}>
            {isMappingSession ? (
              <LayerButton active={mappingView === 'points'} icon={<Cloud size={13} />} label="空间点云" onClick={onToggleMappingView} />
            ) : (
              <LayerBtn k="cloud" icon={<Cloud size={13} />} label="地图点云" />
            )}
            <LayerButton active={liveScanVisible} icon={<Radio size={13} />} label="实时雷达" onClick={onToggleLiveScan} />
            <LayerBtn k="path" icon={<Navigation size={13} />} label="规划路径" />
            <LayerBtn k="goal" icon={<Target size={13} />} label="目标点" />
          </div>
        </section>

        <section className={styles.layerSection} aria-label="地图外观">
          <div className={styles.cloudAppearance}>
            <div className={styles.cloudColorRow}>
              <span>颜色</span>
              <div className={styles.colorModeSwitch} role="group" aria-label="点云颜色">
                <button type="button" aria-pressed={cloudColorMode === 'height'} onClick={() => onCloudColorModeChange('height')}>高度</button>
                <button type="button" aria-pressed={cloudColorMode === 'neutral'} onClick={() => onCloudColorModeChange('neutral')}>单色</button>
              </div>
            </div>
            {cloudColorMode === 'height' && (
              <div className={styles.cloudHeightLegend} aria-label="高度色阶">
                <span>≤ {(colorHeightRange?.min ?? CLOUD_HEIGHT_MIN).toFixed(2)} m</span>
                <i style={{ background: CLOUD_HEIGHT_GRADIENT }} aria-hidden="true" />
                <span>≥ {(colorHeightRange?.max ?? CLOUD_HEIGHT_MAX).toFixed(2)} m</span>
                <small>{cloudMinZ !== null ? '切片范围' : mapColorHeightRange ? '2–98% 高度' : '固定色阶'}</small>
              </div>
            )}
            <label className={styles.pointSizeRow}>
              <span>大小</span>
              <output>{pointSize.toFixed(2)}</output>
              <input type="range" min={0.02} max={0.2} step={0.005} value={pointSize}
                onChange={e => onPointSizeChange(parseFloat(e.target.value))} className={styles.pointSlider} aria-label="点云大小" />
            </label>
            <div className={styles.cloudColorRow}>
              <span>高度视图</span>
              <div className={`${styles.colorModeSwitch} ${styles.heightModeSwitch}`} role="group" aria-label="点云高度范围">
                <button type="button" aria-pressed={cloudHeightMode === 'all'} onClick={() => onCloudHeightModeChange('all')}>全图</button>
                <button type="button" aria-pressed={cloudHeightMode === 'follow'} onClick={() => onCloudHeightModeChange('follow')}>跟随</button>
                <button type="button" aria-pressed={cloudHeightMode === 'fixed'} onClick={() => onCloudHeightModeChange('fixed')}>固定</button>
              </div>
            </div>
            {cloudHeightMode !== 'all' && (
              <div className={styles.cloudHeightSettings}>
                {cloudHeightMode === 'fixed' && cloudMinZ !== null && cloudMaxZ !== null && (
                  <HeightRangeControl
                    min={cloudMinZ} max={cloudMaxZ} domainMin={cloudHeightDomain.min} domainMax={cloudHeightDomain.max}
                    robotZ={poseAvailable ? robotZ : null} goalZ={pendingGoalZ}
                    onChange={onFixedCloudHeightChange}
                  />
                )}
                {cloudHeightMode === 'follow' && (
                  <>
                    <label className={styles.pointSizeRow}>
                      <span>机身上方</span>
                      <output>{cloudHeightAboveBase.toFixed(1)} m</output>
                      <input type="range" min={0.3} max={3} step={0.1} value={cloudHeightAboveBase}
                        onChange={e => onCloudHeightAboveChange(Number(e.target.value))} className={styles.pointSlider} aria-label="上方显示高度" />
                    </label>
                    <label className={styles.pointSizeRow}>
                      <span>机身下方</span>
                      <output>{cloudHeightBelowBase.toFixed(1)} m</output>
                      <input type="range" min={0.3} max={3} step={0.1} value={cloudHeightBelowBase}
                        onChange={e => onCloudHeightBelowChange(Number(e.target.value))} className={styles.pointSlider} aria-label="下方显示高度" />
                    </label>
                  </>
                )}
                <span className={styles.sourceNote}>
                  {cloudMaxZ === null || cloudMinZ === null ? '等待定位' : `Z ${cloudMinZ.toFixed(2)} ~ ${cloudMaxZ.toFixed(2)} m`}
                </span>
              </div>
            )}
          </div>
        </section>

        <details className={styles.advancedTools}>
          <summary>更多选项</summary>
          <div className={styles.extraLayerChoices}>
            <LayerBtn k="trail" icon={<Route size={13} />} label="行走轨迹" />
            <LayerBtn k="robot" icon={<Bot size={13} />} label="机器人" />
            <LayerBtn k="grid" icon={<Grid3x3 size={13} />} label="参考网格" />
          </div>
          <details className={styles.layerDisclosure}>
            <summary>图例与操作</summary>
            <div className={styles.layerHelp}>
              {!isMappingWorkspace && !isMappingSession && (
                <div className={styles.layerPathLegend} aria-label="轨迹图例">
                  <span><i className={styles.routeKey} />局部路径</span>
                  <span><i className={styles.globalKey} />全局路径</span>
                  <span><i className={styles.trailKey} />已走轨迹</span>
                </div>
              )}
              <p className={styles.sourceNote}>
                {navigationSelectionMode === 'single' ? '单击选目标 · Enter 确认 · Esc 取消 · Alt+点击选三维面'
                  : '左键/右键旋转 · 中键平移 · 滚轮缩放'}
              </p>
              {isMappingSession && showMappingObservation && mappingObservation.status === 'ready' && (
                <div className={styles.observationArea}>
                  <span>已观测 {((mappingObservation.freeCount + mappingObservation.occupiedCount) * mappingObservation.layer.resolution ** 2).toFixed(1)} m²</span>
                  <span>未确认 {(mappingObservation.unknownCount * mappingObservation.layer.resolution ** 2).toFixed(1)} m²</span>
                </div>
              )}
            </div>
          </details>
          <details className={styles.layerDisclosure}>
            <summary>诊断与清理</summary>
            <div className={styles.extraLayerChoices}>
              <LayerButton active={sensorDiagnosticsVisible} icon={<Radio size={13} />} label="雷达诊断" onClick={onToggleSensorDiagnostics} />
              <LayerBtn k="elevation" icon={<MapPinned size={13} />} label="观测高程" />
              {sceneDebugTools && (
                <>
                  <LayerBtn k="nativeTraversability" icon={<Activity size={13} />} label="风险投影" />
                  <LayerBtn k="localPlanner" icon={<Radio size={13} />} label="安全范围" />
                </>
              )}
            </div>
            {sceneDebugTools && layers.localPlanner && (
              <div className={styles.extraLayerChoices}>
                <LayerButton active={safetyView === 'slice'} icon={<Grid3x3 size={13} />} label="高度切片" onClick={() => onSafetyViewChange('slice')} />
                <LayerButton active={safetyView === 'volume'} icon={<Layers2 size={13} />} label="三维诊断" onClick={() => onSafetyViewChange('volume')} />
              </div>
            )}
            {!observe && (
              <div className={styles.layerCleanup}>
                <button onClick={onClearTrail} aria-label="清除显示轨迹"><Trash2 size={14} /> 清除轨迹</button>
                <button onClick={onClearCloud} aria-label="清除显示点云"><Cloud size={14} /> 清除点云</button>
              </div>
            )}
          </details>
        </details>
      </div>

      {/* Tools tab */}
      {!observe && (
        <div className={`${styles.inspectorBody} ${styles.operationSettings}`} role="tabpanel" id="scene-panel-tools"
          aria-labelledby="scene-tab-tools" hidden={inspectorTab !== 'tools'} tabIndex={0}>
          {stairEditing && savedMapForScene?.contentEpoch != null ? (
            <Suspense fallback={<p className={styles.statusLine}>加载标注工具…</p>}>
              <StairEditor
                key={stairMapKey}
                ref={stairEditorRef}
                map={savedMapForScene.mapName}
                epoch={savedMapForScene.contentEpoch}
                frame={savedMapForScene.frameId}
                onSceneChange={onStairSceneChange}
                onClose={onCloseStairEditor}
              />
            </Suspense>
          ) : (
            <>
              {recordingView !== null && inspectorTab === 'tools' && (
                <div id="scene-recording">
                  <Suspense fallback={<p className={styles.statusLine}>加载录制面板…</p>}>
                    <RecordingPanel
                      view={recordingView}
                      onViewChange={onRecordingViewChange}
                      embedded
                      showToast={showToast}
                      locale={locale}
                      status={recordingStatus}
                      statusError={recordingStatusError}
                      refreshStatus={onRefreshRecordingStatus}
                      onClose={() => onRecordingViewChange(null)}
                    />
                  </Suspense>
                </div>
              )}
              <div className={styles.toolGroup}>
                <button onClick={() => onOpenWorkspaceTool('maps')}><MapPinned size={14} /> 地图</button>
                <button disabled={isMappingWorkspace || !savedMapForScene?.points.length || !savedMapForScene.contentEpoch || isMappingSession}
                  onClick={onOpenMapEditor}><Pencil size={14} />点云整理</button>
                {!isMappingWorkspace && <button onClick={() => onOpenWorkspaceTool('locations')}><Target size={14} /> 常用位置</button>}
                {!isMappingWorkspace && <button disabled={isMappingSession} onClick={() => onOpenWorkspaceTool('localization')}><LocateFixed size={14} /> 定位</button>}
                <button disabled={isMappingWorkspace || !savedMapForScene?.points.length || savedMapForScene.contentEpoch == null || isMappingSession}
                  onClick={onOpenStairEditor}><Pencil size={14} /> 楼梯标注</button>
              </div>
              <div className={styles.toolGroup}>
                <span className={styles.menuLabel}>记录</span>
                <button onClick={() => onRecordingViewChange(recordingView === 'record' ? null : 'record')}
                  aria-expanded={recordingView === 'record'} aria-controls="scene-recording" title={recordingToolbarTitle}>
                  <CircleDot size={12} /> 录制
                  {recordingToolbarState && <span className={styles.menuMeta}> · {recordingToolbarState}</span>}
                </button>
                <button onClick={() => onRecordingViewChange(recordingView === 'history' ? null : 'history')}
                  aria-expanded={recordingView === 'history'} aria-controls="scene-recording">
                  <Play size={12} /> 回看
                </button>
              </div>
            </>
          )}
        </div>
      )}
    </aside>
  )
})
