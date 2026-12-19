import { memo, type PointerEvent as ReactPointerEvent, type ReactNode, type RefObject } from 'react'
import {
  Activity, Bot, Box, Cloud, Grid3x3, Layers2, MapPinned, Navigation, Radio, Route, Sparkles, Tag, Target, Trash2, X,
} from 'lucide-react'
import type { BinaryCloud } from '../../hooks/useBinaryCloud'
import type { MapSceneAssets } from '../../services/sceneAssets.ts'
import {
  CLOUD_HEIGHT_GRADIENT,
  CLOUD_HEIGHT_MAX,
  CLOUD_HEIGHT_MIN,
  CLOUD_STRUCTURE_GRADIENT,
} from '../../services/cloudHeightColor.ts'
import { HeightRangeControl } from '../HeightRangeControl'
import type { SceneLayers } from './sceneFormat.ts'
import styles from '../SceneView.module.css'

function isDebugOverlayEnabled(): boolean {
  if (typeof window === 'undefined') return false
  try {
    return new URLSearchParams(window.location.search).get('debug') === '1'
  } catch {
    return false
  }
}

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
  observe: boolean
  drawerOpen: boolean
  inspectorOpen: boolean
  isMappingSession: boolean
  showSavedMapInScene?: boolean
  showGlobalMapping: boolean
  mappingView: 'coverage' | 'points' | 'global'
  cloud: BinaryCloud
  savedMapForScene?: { mapName: string; contentEpoch?: number | null; frameId: string; points: Float32Array | number[] }
  savedMapLoadError: string | null
  sceneAssets?: MapSceneAssets | null
  layers: SceneLayers
  liveScanVisible: boolean
  edlEnabled?: boolean
  cloudColorMode: 'structure' | 'height' | 'neutral'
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
  onCancelLayerDismiss: () => void
  onLeaveLayers: (event: ReactPointerEvent) => void
  onClose: () => void
  onToggleLayer: (key: keyof SceneLayers) => void
  onToggleMappingView: () => void
  onToggleLiveScan: () => void
  onToggleEdl?: () => void
  onCloudColorModeChange: (mode: 'structure' | 'height' | 'neutral') => void
  onPointSizeChange: (size: number) => void
  onCloudHeightModeChange: (mode: 'all' | 'follow' | 'fixed') => void
  onFixedCloudHeightChange: (min: number, max: number) => void
  onCloudHeightAboveChange: (value: number) => void
  onCloudHeightBelowChange: (value: number) => void
  onSafetyViewChange: (view: 'slice' | 'volume') => void
  onClearTrail: () => void
}

export const SceneInspector = memo(function SceneInspector(props: SceneInspectorProps) {
  const {
    inspectorPanelRef, layerTriggerRef, observe, drawerOpen, inspectorOpen,
    isMappingSession, showSavedMapInScene, showGlobalMapping, mappingView, cloud,
    savedMapForScene, savedMapLoadError, sceneAssets, layers,
    liveScanVisible, edlEnabled = true, cloudColorMode, colorHeightRange, mapColorHeightRange, pointSize,
    cloudHeightMode, cloudMinZ, cloudMaxZ, cloudHeightDomain, cloudHeightAboveBase,
    cloudHeightBelowBase, poseAvailable, robotZ, pendingGoalZ, safetyView,
    onCancelLayerDismiss, onLeaveLayers, onClose, onToggleLayer, onToggleMappingView,
    onToggleLiveScan, onToggleEdl, onCloudColorModeChange, onPointSizeChange, onCloudHeightModeChange,
    onFixedCloudHeightChange, onCloudHeightAboveChange, onCloudHeightBelowChange,
    onSafetyViewChange, onClearTrail,
  } = props

  const debugOverlays = isDebugOverlayEnabled()
  const expectingSavedMap = showSavedMapInScene ?? Boolean(savedMapForScene)

  return (
    <aside
      ref={inspectorPanelRef}
      className={styles.sidePanel}
      id="scene-inspector"
      aria-label="图层"
      onPointerEnter={onCancelLayerDismiss}
      onPointerLeave={onLeaveLayers}
      onKeyDown={event => {
        if (event.key === 'Escape') {
          event.stopPropagation()
          onCancelLayerDismiss()
          onClose()
          layerTriggerRef.current?.focus()
        }
      }}
      hidden={(drawerOpen && !observe) || !inspectorOpen}
    >
      <div className={styles.inspectorHeader}>
        <div className={styles.compactLayerHeader} style={{ flex: 1, paddingLeft: 4 }}>
          <strong style={{ display: 'inline-flex', alignItems: 'center', gap: 6 }}>
            <Layers2 size={15} aria-hidden="true" />图层
          </strong>
        </div>
        <button type="button" className={styles.inspectorClose} aria-label="关闭图层" title="关闭"
          onClick={() => { onCancelLayerDismiss(); onClose() }}>
          <X size={15} aria-hidden="true" />
        </button>
      </div>

      <div className={`${styles.inspectorBody} ${styles.layerSettings}`} id="scene-panel-layers" tabIndex={0}>
        {isMappingSession && showGlobalMapping && (cloud.mappingSummary?.droppedFrames ?? 0) > 0
          ? <p className={styles.issueLine}>建图帧缺失</p>
          : isMappingSession && showGlobalMapping && (cloud.mappingSummary?.registrationRejections ?? 0) > 0
            ? <p className={styles.sourceNote}>部分区域待校正</p>
            : null}

        <section className={styles.layerSection} aria-labelledby="scene-layer-title">
          <div className={styles.compactLayerHeader}>
            <strong id="scene-layer-title">显示内容</strong>
            <span title={savedMapLoadError ?? undefined}>
              {expectingSavedMap
                ? savedMapForScene ? `${Math.floor(savedMapForScene.points.length / 3).toLocaleString()} 点`
                  : savedMapLoadError ? '加载失败' : '加载中…'
                : cloud.count > 0 ? `${cloud.count.toLocaleString()} 点` : '等待点云'}
            </span>
          </div>
          <div className={styles.layerTileGrid}>
            {!isMappingSession && sceneAssets?.has_splat && (
              <LayerButton active={layers.splatScene} icon={<Sparkles size={13} />} label="实景模型" onClick={() => onToggleLayer('splatScene')} />
            )}
            {!isMappingSession && sceneAssets?.has_mesh && (
              <LayerButton active={layers.structuralMesh} icon={<Box size={13} />} label="结构模型" onClick={() => onToggleLayer('structuralMesh')} />
            )}
            {isMappingSession ? (
              <LayerButton active={mappingView !== 'coverage'} icon={<Cloud size={13} />} label="空间点云" onClick={onToggleMappingView} />
            ) : (
              <LayerButton active={layers.cloud} icon={<Cloud size={13} />} label={expectingSavedMap ? '地图点云' : '空间点云'} onClick={() => onToggleLayer('cloud')} />
            )}
            <LayerButton active={liveScanVisible} icon={<Radio size={13} />} label="实时雷达" onClick={onToggleLiveScan} />
            <LayerButton active={layers.path} icon={<Navigation size={13} />} label="规划路径" onClick={() => onToggleLayer('path')} />
            <LayerButton active={layers.goal} icon={<Target size={13} />} label="目标点" onClick={() => onToggleLayer('goal')} />
          </div>
        </section>

        <section className={styles.layerSection} aria-label="点云外观">
          <div className={styles.compactLayerHeader}>
            <strong>点云外观</strong>
          </div>
          <div className={styles.cloudAppearance}>
            <div className={styles.cloudColorRow}>
              <span>着色</span>
              <div className={`${styles.colorModeSwitch} ${styles.heightModeSwitch}`} role="group" aria-label="点云着色">
                <button type="button" aria-pressed={cloudColorMode === 'structure'} onClick={() => onCloudColorModeChange('structure')}>结构</button>
                <button type="button" aria-pressed={cloudColorMode === 'height'} onClick={() => onCloudColorModeChange('height')}>高度</button>
                <button type="button" aria-pressed={cloudColorMode === 'neutral'} onClick={() => onCloudColorModeChange('neutral')}>单色</button>
              </div>
            </div>
            {onToggleEdl && (
              <div className={styles.cloudColorRow}>
                <span>立体轮廓</span>
                <div className={styles.colorModeSwitch} role="group" aria-label="立体轮廓增强">
                  <button type="button" aria-pressed={edlEnabled} onClick={() => { if (!edlEnabled) onToggleEdl() }}>开启</button>
                  <button type="button" aria-pressed={!edlEnabled} onClick={() => { if (edlEnabled) onToggleEdl() }}>关闭</button>
                </div>
              </div>
            )}
            {cloudColorMode !== 'neutral' && (
              <div className={styles.cloudHeightLegend} aria-label="高度色阶">
                <span>≤ {(colorHeightRange?.min ?? CLOUD_HEIGHT_MIN).toFixed(2)} m</span>
                <i style={{ background: cloudColorMode === 'structure' ? CLOUD_STRUCTURE_GRADIENT : CLOUD_HEIGHT_GRADIENT }} aria-hidden="true" />
                <span>≥ {(colorHeightRange?.max ?? CLOUD_HEIGHT_MAX).toFixed(2)} m</span>
                <small>{cloudMinZ !== null ? '切片范围' : mapColorHeightRange ? '自动范围' : '固定范围'}</small>
              </div>
            )}
            <label className={styles.pointSizeRow}>
              <span>点大小</span>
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
          <summary>更多图层</summary>
          <div className={styles.extraLayerChoices}>
            <LayerButton active={layers.trail} icon={<Route size={13} />} label="行走轨迹" onClick={() => onToggleLayer('trail')} />
            <LayerButton active={layers.robot} icon={<Bot size={13} />} label="机器人" onClick={() => onToggleLayer('robot')} />
            <LayerButton active={layers.grid} icon={<Grid3x3 size={13} />} label="参考网格" onClick={() => onToggleLayer('grid')} />
            <LayerButton active={layers.semanticObjects} icon={<Tag size={13} />} label="物体标注" onClick={() => onToggleLayer('semanticObjects')} />
            {debugOverlays && (
              <>
                <LayerButton active={layers.elevation} icon={<MapPinned size={13} />} label="观测高程" onClick={() => onToggleLayer('elevation')} />
                <LayerButton active={layers.nativeTraversability} icon={<Activity size={13} />} label="风险投影" onClick={() => onToggleLayer('nativeTraversability')} />
                <LayerButton active={layers.localPlanner} icon={<Radio size={13} />} label="安全范围" onClick={() => onToggleLayer('localPlanner')} />
              </>
            )}
          </div>
          {debugOverlays && layers.localPlanner && (
            <div className={styles.extraLayerChoices}>
              <LayerButton active={safetyView === 'slice'} icon={<Grid3x3 size={13} />} label="高度切片" onClick={() => onSafetyViewChange('slice')} />
              <LayerButton active={safetyView === 'volume'} icon={<Layers2 size={13} />} label="三维诊断" onClick={() => onSafetyViewChange('volume')} />
            </div>
          )}
          {!observe && (
            <div className={styles.layerCleanup}>
              <button type="button" onClick={onClearTrail} aria-label="清除显示轨迹"><Trash2 size={14} /> 清除轨迹</button>
            </div>
          )}
        </details>
      </div>
    </aside>
  )
})
