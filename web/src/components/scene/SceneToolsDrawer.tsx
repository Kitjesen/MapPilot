import { memo, useCallback, useEffect, useRef, useState } from 'react'
import { Activity, Check, CircleAlert, CircleCheck, EyeOff, LoaderCircle, LocateFixed, MapPinned, Navigation, Pencil, RefreshCw, Save, Trash2, X } from 'lucide-react'
import { text, type Locale } from '../../i18n'
import type {
  LocationEntry,
  MapInfo,
  MapLifecycleResponse,
  OdometryEvent,
  PlanPreviewResponse,
  ToastKind,
} from '../../types'
import * as api from '../../services/api'
import { parseInitialPose } from '../../services/localizationInitialPose.ts'
import { navigationGoalErrorMessage } from '../../services/navigationPreview.ts'
import { formatMapSaveElapsed, mapLibraryEntries, mapSavePipelineSteps, type MapSaveStatus } from '../../services/mapSavePresentation.ts'
import { MapLibrary } from '../MapLibrary.tsx'
import type { useMapSaves } from '../../hooks/useMapSaves.ts'
import {
  formatMapLifecycleSummary,
  formatPlanPreviewFailure,
  formatPlanSummary,
  parseWorkbenchBounds,
  type WorkbenchZoneState,
} from './sceneFormat.ts'
import styles from '../SceneView.module.css'

export interface SceneToolsDrawerProps {
  observe: boolean
  isMappingWorkspace: boolean
  isMappingSession: boolean
  inspectorOpen: boolean
  sceneDebugTools: boolean
  workspaceTool: 'maps' | 'locations' | 'localization'
  maps: MapInfo[]
  mapListStatus: 'loading' | 'ready' | 'error'
  mapSaves: ReturnType<typeof useMapSaves>
  showSavedMapInScene: boolean
  activeMapName: string | null
  savedMapLoaded: boolean
  saveBlockedReason: string | null
  saveStatus: MapSaveStatus | null
  saveActive: boolean
  saveTiming: { elapsedMs: number; observedAt: number }
  saveClock: number
  saveProgress?: number
  savedLocations: LocationEntry[]
  pendingGoal: { x: number; y: number; z?: number } | null
  poseAvailable: boolean
  odom: OdometryEvent | null
  robotX: number
  robotY: number
  robotZ: number
  yaw: number
  poseLabel: string
  canSendGoal: boolean
  goalDisabledReason: string
  goalAcceptanceRadius: number
  goalMaxSpeed: number | null
  savedMapRelocalizeSupported: boolean
  relocalizeUnavailableMessage: string
  pickedRelocPoint?: { x: number; y: number; z?: number; nonce: number } | null
  onPickedRelocPointConsumed?: () => void
  requiredSavedMapLod: 'preview' | 'full'
  savedMapChunkFocus: { x: number; y: number } | null
  locale: Locale
  showToast: (msg: string, kind?: ToastKind) => void
  onClose: () => void
  onClearSavedMap: () => void
  onSelectTool: (tool: 'maps' | 'locations' | 'localization') => void
  onLoadMaps: () => Promise<void>
  onContinueSave: (name: string, existing: api.SaveMapResult & { operation_id: string }) => void
  onDismissSaveStatus?: () => void
  onNavigateMap?: (name: string) => void
  productSwitchAllowed?: boolean
  productSwitchReason?: string
  onOpenSavedMap: (name: string | null) => void
  onRenameMap: (name: string) => void
  onDeleteMap: (name: string) => void
  onLocationsOverride: (locations: LocationEntry[]) => void
  onRequestDeleteLocation: (loc: LocationEntry) => void
  onSavedMapLoaded: (cloud: api.SavedMapPointCloud) => void
}

export const SceneToolsDrawer = memo(function SceneToolsDrawer(props: SceneToolsDrawerProps) {
  const {
    observe, isMappingWorkspace, inspectorOpen, sceneDebugTools,
    workspaceTool, maps, mapListStatus, mapSaves, showSavedMapInScene, activeMapName,
    savedMapLoaded, saveBlockedReason, saveStatus, saveActive, saveTiming, saveClock,
    saveProgress, savedLocations, pendingGoal, poseAvailable, odom, robotX, robotY, robotZ,
    yaw, poseLabel, canSendGoal, goalDisabledReason, goalAcceptanceRadius, goalMaxSpeed,
    savedMapRelocalizeSupported, relocalizeUnavailableMessage, pickedRelocPoint, onPickedRelocPointConsumed, requiredSavedMapLod,
    savedMapChunkFocus, locale, showToast, onClose, onClearSavedMap, onSelectTool,
    onLoadMaps, onContinueSave, onDismissSaveStatus, onNavigateMap, productSwitchAllowed = true, productSwitchReason = '', onOpenSavedMap, onRenameMap, onDeleteMap,
    onLocationsOverride, onRequestDeleteLocation, onSavedMapLoaded,
  } = props

  const [locationName, setLocationName] = useState('')
  const [locationBusy, setLocationBusy] = useState<string | null>(null)
  const [relocDropOpen, setRelocDropOpen] = useState(false)
  const [relocMap, setRelocMap] = useState(activeMapName ?? '')
  const prevActiveMapRef = useRef<string | null>(activeMapName)
  const relocDropRef = useRef<HTMLDivElement>(null)
  const manualRelocDetailsRef = useRef<HTMLDetailsElement>(null)
  const [relocX, setRelocX] = useState('0')
  const [relocY, setRelocY] = useState('0')
  const [relocZ, setRelocZ] = useState('0')
  const [relocYaw, setRelocYaw] = useState('0')
  const [relocDirty, setRelocDirty] = useState(false)
  const [relocPending, setRelocPending] = useState(false)

  // Debug-only map artifact workbench state (?debug=1)
  const [workbenchMapName, setWorkbenchMapName] = useState('')
  const [workbenchImportPath, setWorkbenchImportPath] = useState('')
  const [workbenchVoxelSize, setWorkbenchVoxelSize] = useState('0.10')
  const [workbenchBoundsJson, setWorkbenchBoundsJson] = useState('{"min_x":-5,"max_x":5,"min_y":-5,"max_y":5,"min_z":-1,"max_z":2}')
  const [workbenchZoneState, setWorkbenchZoneState] = useState<WorkbenchZoneState>('occupied')
  const [workbenchZoneRadius, setWorkbenchZoneRadius] = useState('0.5')
  const [workbenchBusy, setWorkbenchBusy] = useState<string | null>(null)
  const [workbenchSummary, setWorkbenchSummary] = useState<string | null>(null)

  const mapEntries = mapLibraryEntries(maps, mapSaves.history.operations)
  const normalizedLocationName = locationName.trim()
  const workbenchTargetMapName = workbenchMapName.trim() || (showSavedMapInScene ? activeMapName : '') || ''

  useEffect(() => {
    if (activeMapName && (prevActiveMapRef.current !== activeMapName || !relocMap)) {
      const switched = prevActiveMapRef.current !== null && prevActiveMapRef.current !== activeMapName
      setRelocMap(activeMapName)
      setRelocDirty(false)
      if (switched && !poseAvailable) {
        setRelocX('0')
        setRelocY('0')
        setRelocZ('0')
        setRelocYaw('0')
      }
    }
    prevActiveMapRef.current = activeMapName
  }, [activeMapName, poseAvailable, relocMap])

  useEffect(() => {
    if (!pickedRelocPoint) return
    setRelocX(pickedRelocPoint.x.toFixed(2))
    setRelocY(pickedRelocPoint.y.toFixed(2))
    if (typeof pickedRelocPoint.z === 'number' && Number.isFinite(pickedRelocPoint.z)) {
      setRelocZ(pickedRelocPoint.z.toFixed(2))
    }
    if (prevActiveMapRef.current) setRelocMap(prevActiveMapRef.current)
    setRelocDirty(true)
    if (manualRelocDetailsRef.current) manualRelocDetailsRef.current.open = true
    onPickedRelocPointConsumed?.()
  }, [pickedRelocPoint, onPickedRelocPointConsumed])

  useEffect(() => {
    if (relocDirty || !odom || !poseAvailable) return
    setRelocX(robotX.toFixed(2))
    setRelocY(robotY.toFixed(2))
    setRelocZ(robotZ.toFixed(2))
    setRelocYaw(((yaw * 180) / Math.PI).toFixed(1))
  }, [odom, poseAvailable, robotX, robotY, robotZ, yaw, relocDirty])

  useEffect(() => {
    if (!relocDropOpen) return
    const handler = (e: MouseEvent) => {
      if (relocDropRef.current && !relocDropRef.current.contains(e.target as Node)) {
        setRelocDropOpen(false)
      }
    }
    document.addEventListener('mousedown', handler)
    return () => document.removeEventListener('mousedown', handler)
  }, [relocDropOpen])

  const publishWorkbenchResult = useCallback((r: MapLifecycleResponse) => {
    const summary = formatMapLifecycleSummary(r)
    setWorkbenchSummary(summary)
    showToast(summary, r.ok || r.success ? 'success' : 'error')
  }, [showToast])

  const handleWorkbenchImportPcd = async () => {
    const name = workbenchMapName.trim(), sourcePath = workbenchImportPath.trim()
    if (!name) { showToast('请输入地图名称', 'error'); return }
    if (!sourcePath) { showToast('请填写点云路径', 'error'); return }
    setWorkbenchBusy('import')
    try {
      publishWorkbenchResult(await api.importPcdMap(name, sourcePath, Number(workbenchVoxelSize) || 0))
      void onLoadMaps()
    } catch (e: unknown) {
      showToast(`导入失败：${e instanceof Error ? e.message : String(e)}`, 'error')
    } finally { setWorkbenchBusy(null) }
  }

  const handleWorkbenchCrop = async () => {
    if (!workbenchTargetMapName) { showToast('请选择地图', 'error'); return }
    setWorkbenchBusy('crop')
    try {
      publishWorkbenchResult(await api.cropMap(workbenchTargetMapName, parseWorkbenchBounds(workbenchBoundsJson)))
      void onLoadMaps()
    } catch (e: unknown) {
      showToast(`裁剪失败：${e instanceof Error ? e.message : String(e)}`, 'error')
    } finally { setWorkbenchBusy(null) }
  }

  const handleWorkbenchMarkZone = async () => {
    if (!workbenchTargetMapName) { showToast('请选择地图', 'error'); return }
    if (!pendingGoal) { showToast('请先在场景选点', 'error'); return }
    setWorkbenchBusy('mark')
    try {
      publishWorkbenchResult(await api.markMapZone(workbenchTargetMapName, {
        state: workbenchZoneState,
        shape: 'sphere',
        center: { x: pendingGoal.x, y: pendingGoal.y, z: pendingGoal.z ?? 0 },
        radius: Number(workbenchZoneRadius) || 0.5,
      }))
      void onLoadMaps()
    } catch (e: unknown) {
      showToast(`标记失败：${e instanceof Error ? e.message : String(e)}`, 'error')
    } finally { setWorkbenchBusy(null) }
  }

  const handleWorkbenchValidatePlan = async () => {
    if (!workbenchTargetMapName) { showToast('请选择地图', 'error'); return }
    if (!pendingGoal) { showToast('请先选目标点', 'error'); return }
    setWorkbenchBusy('preview')
    try {
      const preview = (await api.validateMapPlan(workbenchTargetMapName, pendingGoal.x, pendingGoal.y, 0)) as unknown as PlanPreviewResponse
      const summary = [preview.ok ? 'plan ok' : 'plan blocked', preview.planner ?? '', formatPlanSummary(preview)].filter(Boolean).join(' | ')
      setWorkbenchSummary(summary)
      showToast(summary, preview.ok ? 'success' : 'error')
    } catch (e: unknown) {
      showToast(`路径预览失败：${e instanceof Error ? e.message : String(e)}`, 'error')
    } finally { setWorkbenchBusy(null) }
  }

  const handleSaveCurrentLocation = async () => {
    if (!poseAvailable) { showToast('无有效定位', 'error'); return }
    if (!normalizedLocationName) { showToast('请输入位置名称', 'error'); return }
    setLocationBusy('save')
    try {
      const res = await api.saveLocation({
        name: normalizedLocationName, use_current_pose: true, tags: ['web'], source: 'web',
      })
      if (!res.ok) throw new Error(res.message || res.error || res.status)
      onLocationsOverride(res.locations.locations)
      setLocationName('')
      showToast(`已保存位置：${normalizedLocationName}`, 'success')
    } catch (e: unknown) {
      showToast(`保存位置失败：${e instanceof Error ? e.message : String(e)}`, 'error')
    } finally { setLocationBusy(null) }
  }

  const handleNavigateLocation = async (loc: LocationEntry) => {
    if (!canSendGoal) { showToast(`无法导航：${goalDisabledReason}`, 'error'); return }
    setLocationBusy(`nav:${loc.name}`)
    try {
      const candidate = await api.constructGoalCandidate({
        x: loc.x, y: loc.y, z: loc.z, yaw: loc.yaw ?? undefined,
        source: 'saved_location', target_type: 'saved_location', label: loc.name,
        location_name: loc.name, acceptance_radius_m: goalAcceptanceRadius,
        max_speed_mps: goalMaxSpeed ?? undefined,
      })
      if (!candidate.ok || candidate.preview?.feasible === false) {
        throw new Error(formatPlanPreviewFailure(candidate.preview, candidate.reasons, candidate.error))
      }
      const target = candidate.target
      const res = await api.sendGoal(target?.x ?? loc.x, target?.y ?? loc.y, {
        z: target?.z ?? loc.z, yaw: target?.yaw ?? loc.yaw ?? 0,
        source: 'saved_location', target_type: 'saved_location', label: loc.name,
        acceptance_radius_m: goalAcceptanceRadius, max_speed_mps: goalMaxSpeed ?? undefined,
        metadata: { location_name: loc.name },
      })
      showToast(api.formatCommandAck(res, `目标 ${loc.name}`), 'success')
    } catch (e: unknown) {
      showToast(navigationGoalErrorMessage(e, locale), 'error')
    } finally { setLocationBusy(null) }
  }

  const handleUpdateLocationToCurrent = async (loc: LocationEntry) => {
    if (!poseAvailable) { showToast('无有效定位', 'error'); return }
    setLocationBusy(`update:${loc.name}`)
    try {
      const res = await api.updateLocation(loc.name, {
        name: loc.name, use_current_pose: true, tags: loc.tags, source: 'web',
        metadata: { ...(loc.metadata ?? {}), updated_from: 'web_current_pose' },
      })
      if (!res.ok) throw new Error(res.message || res.error || res.status)
      onLocationsOverride(res.locations.locations)
      showToast(`已更新位置 ${loc.name}`, 'success')
    } catch (e: unknown) {
      showToast(`更新失败：${e instanceof Error ? e.message : String(e)}`, 'error')
    } finally { setLocationBusy(null) }
  }

  const reloadSavedMapAfterReloc = async (mapName: string, focus: { x: number; y: number } | null) => {
    if (!activeMapName || mapName !== activeMapName) return
    try {
      const savedMap = await api.fetchSavedMapPointCloud(mapName, {
        lod: requiredSavedMapLod,
        contentEpoch: maps.find(m => m.name === mapName)?.content_epoch ?? null,
        streamChunks: false,
        focus,
      })
      onSavedMapLoaded(savedMap)
    } catch { /* ignore unavailable cloud */ }
  }

  const handleRelocalize = async () => {
    if (!savedMapRelocalizeSupported) { showToast(relocalizeUnavailableMessage, 'error'); return }
    if (!relocMap) { showToast('请先选择地图', 'error'); return }
    setRelocPending(true)
    try {
      const yawDeg = Number(relocYaw)
      const yawRad = relocYaw.trim() && Number.isFinite(yawDeg) ? String((yawDeg * Math.PI) / 180) : relocYaw
      const seed = parseInitialPose({ x: relocX, y: relocY, z: relocZ, yaw: yawRad })
      await api.relocalize(relocMap, seed.x, seed.y, seed.yaw, seed.z)
      setRelocDirty(false)
      showToast(`重定位完成：${relocMap}`, 'success')
      await reloadSavedMapAfterReloc(relocMap, { x: seed.x, y: seed.y })
    } catch (e: unknown) {
      showToast(`重定位失败：${e instanceof Error ? e.message : String(e)}`, 'error')
    } finally { setRelocPending(false) }
  }

  const handleGlobalRelocalize = async () => {
    if (!savedMapRelocalizeSupported) { showToast(relocalizeUnavailableMessage, 'error'); return }
    if (!activeMapName) { showToast('请先激活地图', 'error'); return }
    setRelocPending(true)
    try {
      const res = await api.globalRelocalize(activeMapName)
      const message = res.message || res.status || (res.ok ? '已受理' : '被拒绝')
      showToast(res.ok ? `自动重定位：${message}` : `重定位失败：${message}`, res.ok ? 'success' : 'error')
      if (res.ok) await reloadSavedMapAfterReloc(activeMapName, poseAvailable ? { x: robotX, y: robotY } : savedMapChunkFocus)
    } catch (e: unknown) {
      showToast(`自动重定位失败：${e instanceof Error ? e.message : String(e)}`, 'error')
    } finally { setRelocPending(false) }
  }

  const closeDrawer = () => {
    onClose()
    requestAnimationFrame(() => (isMappingWorkspace && !inspectorOpen
      ? document.querySelector<HTMLElement>('summary[aria-label="显示设置"]')
      : document.querySelector<HTMLElement>('[aria-controls="scene-inspector"]'))?.focus())
  }
  const saveElapsedMs = saveTiming.elapsedMs + (saveActive ? Math.max(0, saveClock - saveTiming.observedAt) : 0)
  const savePercent = saveStatus?.state === 'saved'
    ? 100
    : saveProgress !== undefined ? Math.round(saveProgress * 100) : undefined
  const pipelineSteps = saveStatus ? mapSavePipelineSteps(saveStatus) : []

  return (
    <div className={styles.drawer}>
      <div className={styles.drawerHeader}>
        {isMappingWorkspace ? (
          <div className={styles.drawerTitle}>
            <span>地图库</span>
            {mapEntries.length > 0 && <span className={styles.drawerCount}>{mapEntries.length}</span>}
          </div>
        ) : (
          <div className={styles.workspaceTabs} role="tablist" aria-label="场景工具">
            <button role="tab" aria-selected={workspaceTool === 'maps'} onClick={() => onSelectTool('maps')}>地图</button>
            <button role="tab" aria-selected={workspaceTool === 'locations'} onClick={() => onSelectTool('locations')}>位置</button>
            <button role="tab" aria-selected={workspaceTool === 'localization'} onClick={() => onSelectTool('localization')}>定位</button>
          </div>
        )}
        <div className={styles.drawerHeaderActions}>
          {workspaceTool === 'maps' && (
            <button
              type="button"
              className={styles.drawerIconBtn}
              onClick={() => { void onLoadMaps(); void mapSaves.load() }}
              disabled={mapListStatus === 'loading'}
              aria-label="刷新地图库"
              title="刷新地图库"
            >
              <RefreshCw size={15} className={mapListStatus === 'loading' ? styles.spinIcon : undefined} />
            </button>
          )}
          {savedMapLoaded && (
            <button
              type="button"
              className={styles.drawerIconBtn}
              onClick={onClearSavedMap}
              aria-label="清除已加载地图"
              title="隐藏已加载地图"
            >
              <EyeOff size={15} />
            </button>
          )}
          <button
            type="button"
            className={styles.drawerIconBtn}
            onClick={closeDrawer}
            aria-label="关闭工具"
            title="关闭"
          >
            <X size={16} />
          </button>
        </div>
      </div>

      <div className={styles.drawerBody}>
        {workspaceTool === 'maps' && (
          <>
            {saveBlockedReason && <p className={styles.saveBlockedHint} role="status">{saveBlockedReason}</p>}
            {saveStatus && saveStatus.state !== 'archived' && (
              <div
                className={[
                  styles.saveStatusCard,
                  saveStatus.state === 'saving' ? styles.saveStatusBusy : '',
                  saveStatus.state === 'saved' ? styles.saveStatusSaved : '',
                  saveStatus.state === 'failed' ? styles.saveStatusError : '',
                ].filter(Boolean).join(' ')}
                title={saveStatus.summary ?? saveStatus.detail}
              >
                <div className={styles.saveStatusHeader}>
                  <div className={styles.saveStatusTitle}>
                    {saveStatus.state === 'saving' ? (
                      <LoaderCircle size={14} className={`${styles.saveStateIcon} ${styles.spinIcon}`} data-state="saving" aria-hidden="true" />
                    ) : saveStatus.state === 'saved' ? (
                      <CircleCheck size={14} className={styles.saveStateIcon} data-state="saved" aria-hidden="true" />
                    ) : (
                      <CircleAlert size={14} className={styles.saveStateIcon} data-state={saveStatus.state} aria-hidden="true" />
                    )}
                    <span className={styles.saveStatusName}>{saveStatus.name}</span>
                  </div>
                  <div className={styles.saveStatusMeta}>
                    {savePercent !== undefined && saveStatus.state === 'saving' && (
                      <span className={styles.savePercent}>{savePercent}%</span>
                    )}
                    <span>{formatMapSaveElapsed(saveElapsedMs)}</span>
                    {(saveStatus.state === 'saved' || saveStatus.state === 'failed' || saveStatus.state === 'pending') && onDismissSaveStatus && (
                      <button
                        type="button"
                        className={styles.saveDismissBtn}
                        onClick={onDismissSaveStatus}
                        aria-label="关闭保存状态"
                        title="关闭"
                      >
                        <X size={13} />
                      </button>
                    )}
                  </div>
                </div>

                <div
                  className={styles.saveProgressTrack}
                  role="progressbar"
                  aria-label="地图保存进度"
                  aria-valuemin={0}
                  aria-valuemax={100}
                  aria-valuenow={savePercent}
                >
                  <div
                    className={[
                      styles.saveProgressFill,
                      saveStatus.state === 'saving' && savePercent === undefined ? styles.saveProgressIndeterminate : '',
                      saveStatus.state === 'saved' ? styles.saveProgressFillDone : '',
                      saveStatus.state === 'failed' ? styles.saveProgressFillError : '',
                    ].filter(Boolean).join(' ')}
                    style={savePercent !== undefined ? { width: `${savePercent}%` } : undefined}
                  />
                </div>

                <ol className={styles.saveSteps}>
                  {pipelineSteps.map(step => (
                    <li key={step.id} className={styles.saveStep} data-step-status={step.status}>
                      <span className={styles.saveStepIcon} aria-hidden="true">
                        {step.status === 'done' ? <Check size={12} strokeWidth={2.5} />
                          : step.status === 'active' ? <LoaderCircle size={12} className={styles.spinIcon} />
                          : step.status === 'failed' ? <X size={12} strokeWidth={2.5} />
                          : <span className={styles.saveStepDot} />}
                      </span>
                      <span className={styles.saveStepLabel}>{step.label}</span>
                      {(step.status === 'active' || step.note) && (
                        <span className={styles.saveStepNote}>
                          {step.note ?? (saveStatus.state === 'pending' ? '待确认' : '进行中')}
                        </span>
                      )}
                    </li>
                  ))}
                </ol>

                {saveStatus.state === 'saved' && !observe && onNavigateMap && (
                  <button
                    type="button"
                    className={styles.saveContinueBtn}
                    data-primary="true"
                    disabled={!productSwitchAllowed}
                    title={productSwitchReason || text(locale, 'Navigate on saved map', '立即使用此图导航')}
                    onClick={() => onNavigateMap(saveStatus.name)}
                  >
                    <Navigation size={13} aria-hidden="true" />
                    {text(locale, 'Navigate now', '立即导航')}
                  </button>
                )}
                {saveStatus.state === 'pending' && saveStatus.operation && (
                  <button className={styles.saveContinueBtn} onClick={() => onContinueSave(saveStatus.name, saveStatus.operation!)}>
                    <RefreshCw size={13} />继续查询
                  </button>
                )}
                {saveStatus.state === 'failed' && (
                  <div className={styles.saveStatusErrorLine}>{saveStatus.summary ?? saveStatus.detail}</div>
                )}
              </div>
            )}

            {sceneDebugTools && (
              <details className={styles.mapWorkbench}>
                <summary>地图产物工具</summary>
                <div className={styles.mapWorkbenchBody}>
                  <div className={styles.workbenchHeader}>
                    <span>编辑地图产物</span>
                    <span className={styles.workbenchActiveMap}>{workbenchTargetMapName || '未选择地图'}</span>
                  </div>
                  <input className={styles.workbenchInput} value={workbenchMapName} onChange={e => setWorkbenchMapName(e.target.value)}
                    placeholder={showSavedMapInScene && activeMapName ? `当前：${activeMapName}` : '地图名称'} />
                  <input className={styles.workbenchInput} value={workbenchImportPath} onChange={e => setWorkbenchImportPath(e.target.value)}
                    placeholder="点云路径" />
                  <div className={styles.workbenchRow}>
                    <input className={styles.workbenchInput} value={workbenchVoxelSize} onChange={e => setWorkbenchVoxelSize(e.target.value)}
                      placeholder="体素 m" inputMode="decimal" />
                    <button type="button" className={styles.workbenchButton} disabled={workbenchBusy != null} onClick={() => void handleWorkbenchImportPcd()}>导入</button>
                  </div>
                  <textarea className={styles.workbenchTextarea} value={workbenchBoundsJson} onChange={e => setWorkbenchBoundsJson(e.target.value)} spellCheck={false} />
                  <div className={styles.workbenchRow}>
                    <button type="button" className={styles.workbenchButton} disabled={workbenchBusy != null} onClick={() => void handleWorkbenchCrop()}>裁剪</button>
                  </div>
                  <div className={styles.workbenchRow}>
                    <select className={styles.workbenchInput} value={workbenchZoneState} onChange={e => setWorkbenchZoneState(e.target.value as WorkbenchZoneState)}>
                      <option value="occupied">添加占据</option>
                      <option value="free">设为空闲</option>
                    </select>
                    <input className={styles.workbenchInput} value={workbenchZoneRadius} onChange={e => setWorkbenchZoneRadius(e.target.value)} placeholder="半径 m" inputMode="decimal" />
                  </div>
                  <div className={styles.workbenchRow}>
                    <button type="button" className={styles.workbenchButton} disabled={workbenchBusy != null || !pendingGoal} onClick={() => void handleWorkbenchMarkZone()}>标记区域</button>
                    <button type="button" className={styles.workbenchButton} disabled={workbenchBusy != null || !pendingGoal} onClick={() => void handleWorkbenchValidatePlan()}>预览路径</button>
                  </div>
                  {!observe && pendingGoal && <div className={styles.workbenchHint}>点位 {pendingGoal.x.toFixed(2)}, {pendingGoal.y.toFixed(2)}</div>}
                  {workbenchSummary && <div className={styles.workbenchHint} title={workbenchSummary}>{workbenchSummary}</div>}
                </div>
              </details>
            )}

            {mapListStatus === 'loading' && <p className={styles.statusLine} role="status">加载地图列表…</p>}
            {mapListStatus === 'error' && (
              <div className={styles.statusLine} role="alert">
                <p>地图列表读取失败</p>
                <button className={styles.toolbarBtn} onClick={() => void onLoadMaps()}><RefreshCw size={13} /> 重试</button>
              </div>
            )}
            {mapListStatus === 'ready' && !mapSaves.loading && !mapSaves.error && mapEntries.length === 0 && (
              <div className={styles.emptyState}>
                <MapPinned size={32} className={styles.emptyIcon} strokeWidth={1.4} />
                <div className={styles.emptyTitle}>暂无地图</div>
              </div>
            )}
            <MapLibrary
              entries={mapEntries}
              saves={mapSaves}
              selectedMap={showSavedMapInScene ? activeMapName ?? null : null}
              readOnly={observe}
              onPreview={onOpenSavedMap}
              onRename={onRenameMap}
              onDelete={onDeleteMap}
            />
          </>
        )}

        {workspaceTool === 'locations' && (
          <div className={styles.statCard}>
            <div className={styles.statCardTitle}>
              <MapPinned size={11} style={{ marginRight: 4, verticalAlign: 'middle' }} />常用位置
            </div>
            <div className={styles.locationSaveRow}>
              <input className={styles.locationNameInput} value={locationName} onChange={e => setLocationName(e.target.value)}
                placeholder="为当前位置命名" maxLength={48} />
              <button type="button" className={styles.locationSaveBtn} onClick={() => void handleSaveCurrentLocation()}
                disabled={!poseAvailable || !normalizedLocationName || locationBusy !== null}
                title={poseAvailable ? '保存当前位置' : '无有效定位'}>
                <Save size={12} />
              </button>
            </div>
            <div className={styles.locationList}>
              {savedLocations.length === 0 && <div className={styles.locationEmpty}>暂无保存位置</div>}
              {savedLocations.map(loc => {
                const navBusy = locationBusy === `nav:${loc.name}`
                const updateBusy = locationBusy === `update:${loc.name}`
                const deleteBusy = locationBusy === `delete:${loc.name}`
                const disabled = locationBusy !== null
                return (
                  <div className={styles.locationItem} key={loc.name}>
                    <button type="button" className={styles.locationMain} onClick={() => void handleNavigateLocation(loc)}
                      disabled={!canSendGoal || disabled} title={canSendGoal ? `前往 ${loc.name}` : goalDisabledReason}>
                      <span className={styles.locationName}>{loc.name}</span>
                      <span className={styles.locationCoords}>{loc.x.toFixed(2)}, {loc.y.toFixed(2)}</span>
                      {loc.tags.length > 0 && <span className={styles.locationTags}>{loc.tags.slice(0, 2).join(' / ')}</span>}
                    </button>
                    <div className={styles.locationActions}>
                      <button type="button" className={styles.locationIconBtn} onClick={() => void handleUpdateLocationToCurrent(loc)}
                        disabled={!poseAvailable || disabled} title="更新为当前位置">
                        {updateBusy ? <Activity size={12} /> : <Pencil size={12} />}
                      </button>
                      <button type="button" className={`${styles.locationIconBtn} ${styles.locationDangerBtn}`}
                        onClick={() => onRequestDeleteLocation(loc)} disabled={disabled} title="删除位置">
                        {deleteBusy ? <Activity size={12} /> : <Trash2 size={12} />}
                      </button>
                    </div>
                    {navBusy && <span className={styles.locationBusyLine} />}
                  </div>
                )
              })}
            </div>
          </div>
        )}

        {workspaceTool === 'localization' && (
          <div className={styles.relocPanel}>
            <div className={styles.statCardTitle}>定位</div>
            <p className={styles.statusLine} role="status">{poseLabel}</p>
            <p className={styles.statusLine}>{activeMapName ? `当前地图：${activeMapName}` : '未激活地图'}</p>
            <div className={styles.localizationActions} style={{ gridTemplateColumns: '1fr' }}>
              <button className={styles.toolbarBtn} onClick={() => void handleGlobalRelocalize()}
                disabled={relocPending || !activeMapName || !savedMapRelocalizeSupported}>
                <LocateFixed size={14} /> {relocPending ? '重定位中…' : '自动重定位'}
              </button>
            </div>
            {!savedMapRelocalizeSupported && <p className={styles.statusLine}>{relocalizeUnavailableMessage}</p>}
            <details ref={manualRelocDetailsRef} className={styles.statusDetails}>
              <summary>手动初始位姿</summary>
              <div className={styles.customSelect} ref={relocDropRef}>
                <button type="button" className={styles.customSelectTrigger} onClick={() => setRelocDropOpen(v => !v)}>
                  <span className={relocMap ? styles.customSelectValue : styles.customSelectPlaceholder}>{relocMap || '选择地图'}</span>
                  <svg width="10" height="6" viewBox="0 0 10 6" fill="none" className={relocDropOpen ? styles.customSelectArrowOpen : styles.customSelectArrow}>
                    <path d="M1 1L5 5L9 1" stroke="currentColor" strokeWidth="1.5" strokeLinecap="round" strokeLinejoin="round" />
                  </svg>
                </button>
                {relocDropOpen && (
                  <div className={styles.customSelectList}>
                    {mapListStatus === 'loading' && <div className={styles.customSelectEmpty} role="status">加载中…</div>}
                    {mapListStatus === 'error' && (
                      <div className={styles.customSelectEmpty} role="alert">
                        <p>读取失败</p>
                        <button className={styles.toolbarBtn} onClick={() => void onLoadMaps()}><RefreshCw size={13} /> 重试</button>
                      </div>
                    )}
                    {mapListStatus === 'ready' && maps.length === 0 && <div className={styles.customSelectEmpty}>暂无地图</div>}
                    {maps.map(m => (
                      <button key={m.name} type="button"
                        className={m.name === relocMap ? styles.customSelectItemActive : styles.customSelectItem}
                        onClick={() => { setRelocMap(m.name); setRelocDropOpen(false) }}>
                        {m.name}
                      </button>
                    ))}
                  </div>
                )}
              </div>
              <div className={styles.relocInputRow}>
                <label>X</label>
                <input className={styles.relocInput} type="number" step="0.1" value={relocX} onChange={e => { setRelocDirty(true); setRelocX(e.target.value) }} />
                <label>Y</label>
                <input className={styles.relocInput} type="number" step="0.1" value={relocY} onChange={e => { setRelocDirty(true); setRelocY(e.target.value) }} />
                <label>Z</label>
                <input className={styles.relocInput} type="number" step="0.1" aria-label="初始位姿 Z（米）" value={relocZ} onChange={e => { setRelocDirty(true); setRelocZ(e.target.value) }} />
                <label>航向(°)</label>
                <input className={styles.relocInput} type="number" step="5" aria-label="初始位姿 航向（度）" value={relocYaw} onChange={e => { setRelocDirty(true); setRelocYaw(e.target.value) }} />
              </div>
              <button className={styles.relocConfirmBtn} onClick={() => void handleRelocalize()}
                disabled={relocPending || !relocMap || !savedMapRelocalizeSupported}>
                {relocPending ? '定位中…' : '确认重定位'}
              </button>
            </details>
          </div>
        )}
      </div>
    </div>
  )
})

export default SceneToolsDrawer
