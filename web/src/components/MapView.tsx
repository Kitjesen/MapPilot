import { useState, useEffect, useCallback, useRef, type ReactNode } from 'react'
import { ArrowLeft, Ban, BoxSelect, BrushCleaning, Compass, Layers, MapPin, Navigation, Pencil, PlusCircle, RefreshCw, Save, X } from 'lucide-react'
import { useMapSettings } from '../hooks/useMapSettings.ts'
import type { MapInfo, SessionEvent, ToastKind } from '../types'
import * as api from '../services/api'
import { formatMapSaveProgress, pendingMapSaveStatus, savedMapStatus, archivedMapStatus, failedMapSaveStatus, mapSaveProgressValue, mapSaveElapsedMs, formatMapSaveElapsed, mappingCapacityNotice, type MapSaveStatus } from '../services/mapSavePresentation.ts'
import { mapIsActivationReady, mapSaveBlockedReason, mapUseStatus, navigationGoalQueueReady } from '../services/mapReadiness'
import type { MapEditorTool } from './MapEditor.tsx'
import { PromptModal, ConfirmModal } from './Modal'
import { MapStatusIcon } from './MapLibrary.tsx'
import { MapGallery } from './MapGallery.tsx'
import { useMapSaves } from '../hooks/useMapSaves.ts'
import { mapBlockerLabel, mapLibraryEntries, mapLibraryStatus } from '../services/mapSavePresentation.ts'
import type { Locale } from '../i18n'
import { isObservationMode } from '../services/observationMode.ts'
import { parseInitialPose, type InitialPoseInput, type LocalizationInitialPose } from '../services/localizationInitialPose.ts'
import styles from './MapView.module.css'

interface MapViewProps {
  initialSelectedMap: string | null
  onUseMap: (name: string, initialPose?: LocalizationInitialPose) => void
  onResumeMap?: (name: string, initialPose?: LocalizationInitialPose) => void
  onExploreMap?: (name: string, initialPose?: LocalizationInitialPose) => void
  productSwitchAllowed: boolean
  productSwitchReason: string
  onReturnLive: () => void
  returnLabel?: string
  onMapEditorExitGuardChange?: (guard: ((proceed: () => void) => void) | null) => void
  session: SessionEvent['data'] | null
  slamDiag: Record<string, unknown> | null
  showToast: (msg: string, kind?: ToastKind) => void
  locale: Locale
  notificationBell?: ReactNode
}
// ── Main ───────────────────────────────────────────────────────
export function MapView({
  initialSelectedMap,
  onUseMap,
  onResumeMap,
  onExploreMap,
  productSwitchAllowed,
  productSwitchReason,
  onReturnLive,
  returnLabel = '导航',
  onMapEditorExitGuardChange,
  session,
  slamDiag,
  showToast,
  notificationBell = null,
}: MapViewProps) {
  const observe = isObservationMode()
  const mapSettings = useMapSettings()
  const saveBlockedReason = mapSaveBlockedReason(session)
  const capacityNotice = mappingCapacityNotice(session?.product, slamDiag)
  const [maps,        setMaps       ] = useState<MapInfo[]>([])
  const [loading,     setLoading    ] = useState(true)
  const [error,       setError      ] = useState('')
  const [selectedMap, setSelectedMap] = useState<string | null>(initialSelectedMap)
  const selectedInfo = maps.find(map => map.name === selectedMap)
  const [previewRefresh, setPreviewRefresh] = useState(0)
  const [editTool, setEditTool] = useState<MapEditorTool | null>(null)
  const editing = editTool !== null
  const [managementAvailable, setManagementAvailable] = useState(false)
  const registerEditGuard = useCallback((guard: ((proceed: () => void) => void) | null) => {
    onMapEditorExitGuardChange?.(guard)
  }, [onMapEditorExitGuardChange])
  useEffect(() => {
    let active = true
    void api.fetchAppCapabilities().then(result => {
      if (active) setManagementAvailable(result.features.map_management === true)
    }, () => { if (active) setManagementAvailable(false) })
    return () => { active = false }
  }, [session?.product_session_id])

  // Modal state
  const [saveOpen,   setSaveOpen  ] = useState(false)
  const [autoProcess, setAutoProcess] = useState(true)
  const [useMapTarget, setUseMapTarget] = useState<{ name: string; action: 'nav' | 'map' | 'explore' } | null>(null)
  const [useInitialPose, setUseInitialPose] = useState(false)
  const [initialPose, setInitialPose] = useState<InitialPoseInput>({ x: '0', y: '0', z: '0', yaw: '0' })
  useEffect(() => {
    setUseInitialPose(false)
    setInitialPose({ x: '0', y: '0', z: '0', yaw: '0' })
  }, [selectedMap])
  const [renameFrom, setRenameFrom] = useState<string | null>(null)
  const [deleteFrom, setDeleteFrom] = useState<string | null>(null)
  const [saveStatus, setSaveStatus] = useState<MapSaveStatus | null>(null)
  const [saveTiming, setSaveTiming] = useState({ elapsedMs: 0, observedAt: 0 })
  const [saveProgress, setSaveProgress] = useState<number | undefined>()
  const [saveClock, setSaveClock] = useState(0)
  const saveStartedAt = useRef(0)
  const saveWaitAbortRef = useRef<AbortController | null>(null)
  const activeSaveOpRef = useRef<string | null>(null)
  const handledSaveOpsRef = useRef<Set<string>>(new Set())
  const saveSubmittingRef = useRef(false)
  useEffect(() => () => { saveWaitAbortRef.current?.abort() }, [])
  const saveActive = saveStatus?.state === 'saving' || saveStatus?.state === 'pending'
  useEffect(() => {
    if (!saveActive) return
    const timer = window.setInterval(() => setSaveClock(Date.now()), 1000)
    return () => window.clearInterval(timer)
  }, [saveActive])

  const hasAutoSelected = useRef(initialSelectedMap !== null)
  const listRequest = useRef(0)

  // Data
  const loadMaps = useCallback(async () => {
    const request = ++listRequest.current
    setLoading(true); setError('')
    try {
      const data = await api.fetchMaps()
      if (request !== listRequest.current) return null
      setMaps(data)
      setSelectedMap(current => {
        if (current && data.some(map => map.name === current)) return current
        if (!hasAutoSelected.current) {
          const active = data.find(map => map.is_active)
          if (active) { hasAutoSelected.current = true; return active.name }
        }
        return null
      })
      return data
    }
    catch (e: unknown) {
      if (request !== listRequest.current) return null
      const raw = e instanceof Error ? e.message : String(e)
      const friendly = /Failed to fetch|Load failed|NetworkError/i.test(raw)
        ? '服务暂未响应'
        : /AbortError|TimeoutError|timed out/i.test(raw)
          ? '请求超时'
          : raw
      setError(`无法获取地图列表：${friendly}`)
      return null
    } finally { if (request === listRequest.current) setLoading(false) }
  }, [])

  useEffect(() => {
    void loadMaps()
    return () => { listRequest.current += 1 }
  }, [loadMaps, session?.product_session_id])

  const handleDelete = (name: string) => setDeleteFrom(name)
  const handleRename = (name: string) => setRenameFrom(name)
  const handleSave = () => { setAutoProcess(true); setSaveOpen(true) }

  const confirmDelete = async () => {
    const name = deleteFrom
    setDeleteFrom(null)
    if (!name) return
    try {
      await api.deleteMap(name); showToast(`已删除: ${name}`, 'success')
      setSelectedMap(current => (current === name ? null : current))
      void loadMaps()
    } catch (cause) { showToast(`删除失败: ${cause instanceof Error ? cause.message : name}`, 'error') }
  }
  const confirmRename = async (newName: string) => {
    const oldName = renameFrom
    setRenameFrom(null)
    if (!oldName || newName === oldName) return
    try {
      await api.renameMap(oldName, newName); showToast(`已重命名: ${newName}`, 'success')
      setSelectedMap(current => (current === oldName ? newName : current)); void loadMaps()
    } catch (cause) { showToast(cause instanceof Error ? cause.message : '重命名失败', 'error') }
  }
  const confirmSave = async (name: string, existing?: api.SaveMapResult & { operation_id: string }) => {
    if (!existing && saveSubmittingRef.current) return
    setSaveOpen(false)
    const blocked = mapSaveBlockedReason(session)
    if (!existing && blocked) {
      showToast(blocked, 'error')
      return
    }
    saveWaitAbortRef.current?.abort()
    const waitAbort = new AbortController()
    saveWaitAbortRef.current = waitAbort
    if (!existing) saveSubmittingRef.current = true
    const createdMs = existing?.operation?.created_at_ns ? existing.operation.created_at_ns / 1e6 : 0
    saveStartedAt.current = createdMs > 0 ? createdMs : Date.now()
    const updateProgress = (result?: api.SaveMapResult) => {
      const now = Date.now()
      setSaveTiming({ elapsedMs: mapSaveElapsedMs(result, now - saveStartedAt.current), observedAt: now })
      setSaveClock(now)
      setSaveProgress(mapSaveProgressValue(result))
    }
    updateProgress(existing)
    setSaveStatus({
      name,
      state: 'saving',
      phase: existing?.operation?.phase ?? undefined,
      detail: existing ? formatMapSaveProgress(existing) : '正在提交保存请求',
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
      if (outcome.state === 'pending') {
        setSaveStatus(pendingMapSaveStatus(outcome.result, outcome.reason))
        return
      }
      if (opId) handledSaveOpsRef.current.add(opId)
      if (outcome.state === 'source_saved') {
        updateProgress(outcome.result)
        setSaveStatus(archivedMapStatus(outcome.result))
        showToast(`点云已保存 ${outcome.result.name}`, 'success')
        return
      }
      const r = outcome.result
      updateProgress(r)
      const savedName = r.name
      setSaveStatus(savedMapStatus(r))
      hasAutoSelected.current = true
      setSelectedMap(savedName)
      showToast(`已保存 ${savedName}`, 'success')
      if (r.warnings?.length) showToast(r.warnings.join('；'), 'info')
      await loadMaps()
      if (!editTool) setPreviewRefresh(value => value + 1)
    }
    catch (e: unknown) {
      if (waitAbort.signal.aborted || (e instanceof DOMException && e.name === 'AbortError')) return
      updateProgress(e instanceof api.MapSaveError ? e.result : undefined)
      const message = e instanceof Error ? e.message : String(e)
      setSaveStatus(failedMapSaveStatus(name, e))
      showToast(`保存失败：${message}`, 'error')
    } finally {
      saveSubmittingRef.current = false
      if (saveWaitAbortRef.current === waitAbort) {
        saveWaitAbortRef.current = null
        activeSaveOpRef.current = null
      }
    }
  }

  const nameValidator = (v: string) => {
    if (!/^[a-zA-Z0-9_-]+$/.test(v)) return '仅支持字母、数字、下划线和横线'
    if (v.length > 32) return '名称过长 (最多 32 字符)'
    return null
  }

  const selectMap = useCallback((name: string) => {
    hasAutoSelected.current = true
    setSelectedMap(name)
  }, [])

  const refreshMapsAndPreview = async () => {
    if (await loadMaps()) setPreviewRefresh(value => value + 1)
  }

  const saves = useMapSaves({
    refreshKey: `${session?.product_session_id ?? ''}:${saveStatus?.state ?? ''}`,
    currentOperationId: saveStatus && 'operation' in saveStatus ? saveStatus.operation?.operation_id : undefined,
    onContinue: result => void confirmSave(result.name, result),
    onComplete: result => {
      if (handledSaveOpsRef.current.has(result.operation_id) || activeSaveOpRef.current === result.operation_id) return
      handledSaveOpsRef.current.add(result.operation_id)
      setSaveStatus(savedMapStatus(result))
      showToast(`已保存 ${result.name}`, 'success')
      void loadMaps()
      if (!editTool) setPreviewRefresh(value => value + 1)
    },
  })
  const entries = mapLibraryEntries(maps, saves.history.operations)
  const settingsRefresh = useCallback(() => {
    void loadMaps()
    if (!editTool) setPreviewRefresh(value => value + 1)
  }, [editTool, loadMaps])
  const setSettingsMap = mapSettings?.setMap
  useEffect(() => {
    setSettingsMap?.(selectedInfo?.content_epoch ? { name: selectedInfo.name,
      contentEpoch: selectedInfo.content_epoch, active: selectedInfo.is_active === true,
      readOnly: observe || !managementAvailable, onChanged: settingsRefresh } : null)
    return () => setSettingsMap?.(null)
  }, [selectedInfo?.name, selectedInfo?.content_epoch, selectedInfo?.is_active,
    observe, managementAvailable, settingsRefresh, setSettingsMap])
  const selectedNavigationMap = selectedMap !== null && session !== null
    && navigationGoalQueueReady(session, selectedMap)
  const selectedStatus = mapUseStatus(selectedInfo, selectedNavigationMap)
  const selectedIcon = mapLibraryStatus(selectedInfo, entries.find(entry => entry.name === selectedMap)?.operations[0], Boolean(saves.error))
  const editAvailable = Boolean(managementAvailable && selectedInfo?.has_pcd && selectedInfo.content_epoch)

  return (
    <section className={styles.mapTab} data-gallery-open="true" aria-label="已保存地图">
      {!editing && <div className={styles.toolsBar} role="group" aria-label="地图工具">
        {!observe && <>
          <button type="button" aria-label="裁剪点云" data-tool="crop" disabled={!editAvailable}
            title={managementAvailable ? '框选裁剪点云' : '编辑服务未连接'}
            onClick={() => setEditTool('crop')}><BoxSelect size={16} /><span>裁剪</span></button>
          <button type="button" aria-label="清洗点云" data-tool="clean" disabled={!editAvailable}
            title={managementAvailable ? '点云降采样与滤波' : '编辑服务未连接'}
            onClick={() => setEditTool('clean')}><BrushCleaning size={16} /><span>清洗</span></button>
          <span className={styles.toolDivider} aria-hidden="true" />
        </>}
        <button type="button" aria-label="设置禁行区" data-tool="no-go" disabled={observe || !editAvailable || selectedInfo?.is_active}
          title={selectedInfo?.is_active ? '退出当前地图导航后修改' : '框选并管理禁行区'} onClick={() => setEditTool('region')}>
          <Ban size={16} /><span>禁区</span></button>
        <button type="button" disabled={observe || !editAvailable} aria-label="人工补面" data-tool="surface"
          title="框选并补充地面或墙面" onClick={() => setEditTool('surface')}>
          <Layers size={16} /><span>补面</span></button>
        <button type="button" disabled={observe || !editAvailable} aria-label="编辑巡检点" data-tool="point"
          title="设置巡检点位" onClick={() => setEditTool('point')}>
          <MapPin size={16} /><span>巡检点</span></button>
      </div>}
      <header className={styles.mapHeader}>
        <div className={styles.mapToolGroup} role="group" aria-label="地图操作">
          <button type="button" className={styles.groupButton} onClick={onReturnLive}>
            <ArrowLeft size={16} aria-hidden="true" /><span>{returnLabel}</span>
          </button>
          <span className={styles.toolDivider} aria-hidden="true" />
          <button type="button" className={styles.groupIconButton} disabled={editing} onClick={() => void refreshMapsAndPreview()}
            aria-label="刷新地图" title="重新读取地图"><RefreshCw size={16} aria-hidden="true" /></button>
          {!observe && !editing && (session?.product === 'map' || session?.runtime_mode === 'map' || ((session?.product === 'explore' || session?.runtime_mode === 'explore') && session?.explore_route === 'live')) && <>
            <span className={styles.toolDivider} aria-hidden="true" />
            <button type="button" className={styles.groupPrimaryButton}
              onClick={handleSave} disabled={Boolean(saveBlockedReason) || saveStatus?.state === 'saving' || saveStatus?.state === 'pending'}
              title={saveBlockedReason || '保存当前建图并查看整图'}>
              <Save size={15} aria-hidden="true" /><span>{saveStatus?.state === 'saving' ? '保存中…' : '保存地图'}</span>
            </button>
          </>}
          {notificationBell && <>
            <span className={styles.toolDivider} aria-hidden="true" />
            {notificationBell}
          </>}
        </div>
      </header>
      {capacityNotice && <div className={styles.saveNotice} role="status">{capacityNotice}</div>}
      <ConfirmModal open={useMapTarget !== null}
        title={useMapTarget?.action === 'map' ? '基于此图续建图' : useMapTarget?.action === 'explore' ? '基于此图探索' : '使用此地图导航'}
        message={<>
          <p>{useMapTarget?.action === 'map'
            ? '加载所选地图并继续建图，完成后可另存或覆盖。'
            : useMapTarget?.action === 'explore'
            ? '加载所选地图并继续自主探索未知区域。'
            : session?.product === 'map'
            ? '将结束本次建图并加载所选地图，随后在导航页选择目标并预览路线。'
            : '将停止当前任务并加载所选地图，随后在导航页选择目标并预览路线。'}</p>
          <label className={styles.poseOption}>
            <input type="checkbox" checked={useInitialPose} onChange={event => setUseInitialPose(event.target.checked)} />
            指定初始位姿
          </label>
          {useInitialPose ? <>
            <p>填写机身在所选地图中的位置与航向。</p>
            <div className={styles.poseFields}>
              {(['x', 'y', 'z', 'yaw'] as const).map(key => <label key={key}>
                {key === 'yaw' ? '航向（°）' : `${key.toUpperCase()}（m）`}
                <input type="number" step={key === 'yaw' ? '5' : '0.1'} value={initialPose[key]}
                  onChange={event => setInitialPose(value => ({ ...value, [key]: event.target.value }))} />
              </label>)}
            </div>
          </> : <p>优先尝试此地图的上次定位；匹配失败后自动全局搜索。已知当前位置时可指定初值。</p>}
        </>}
        confirmLabel={useMapTarget?.action === 'map' ? '开始续建图' : useMapTarget?.action === 'explore' ? '开始探索' : '切换导航'}
        onCancel={() => setUseMapTarget(null)}
        onConfirm={() => {
          try {
            const yawDeg = Number(initialPose.yaw)
            const yawRad = initialPose.yaw.trim() && Number.isFinite(yawDeg)
              ? String((yawDeg * Math.PI) / 180)
              : initialPose.yaw
            const pose = useInitialPose ? parseInitialPose({ ...initialPose, yaw: yawRad }) : undefined
            const target = useMapTarget
            if (target) {
              if (target.action === 'map') onResumeMap?.(target.name, pose)
              else if (target.action === 'explore') onExploreMap?.(target.name, pose)
              else onUseMap(target.name, pose)
            }
            setUseMapTarget(null)
          } catch (cause) { showToast(cause instanceof Error ? cause.message : String(cause), 'error') }
        }} />
      {saveStatus && !['archived', 'saved'].includes(saveStatus.state) && <div
        className={`${styles.saveNotice} ${saveStatus.state === 'failed' ? styles.saveError : ''}`} role="status">
        <span>{saveStatus.name}：{saveStatus.state === 'failed' ? saveStatus.operation?.operation?.source_saved ? '处理失败：' : '保存失败：' : ''}{saveStatus.detail}</span>
        <span className={styles.saveTiming}>
          {saveActive ? '已等待' : '耗时'} {formatMapSaveElapsed(saveTiming.elapsedMs + (saveActive ? Math.max(0, saveClock - saveTiming.observedAt) : 0))}
          {saveActive && <>
            <progress aria-label="地图保存阶段进度" max={1} value={saveProgress} />
            <small>{saveStatus.state === 'pending' ? '状态待确认' : '处理中'}</small>
          </>}
        </span>
        {saveStatus.summary && <span>{saveStatus.summary}</span>}
        {saveStatus.state === 'pending' && <button className={styles.quietButton}
          onClick={() => void confirmSave(saveStatus.name, saveStatus.operation)}><RefreshCw size={16} />继续查询</button>}
        {(saveStatus.state === 'failed' || saveStatus.state === 'saved' || saveStatus.state === 'archived' || saveStatus.state === 'pending') && <button className={styles.iconButton}
          onClick={() => setSaveStatus(null)} aria-label="关闭保存提示"><X size={16} /></button>}
      </div>}
      <div className={styles.mapWorkspace}>
        <aside id="saved-map-library" className={styles.library} aria-label="地图库">
          <MapGallery key={previewRefresh} open entries={entries} selectedMap={selectedMap} saves={saves}
            loading={loading} error={error} readOnly={observe} onSelect={selectMap}
            onRename={handleRename} onDelete={handleDelete}
            onRefresh={() => { void refreshMapsAndPreview(); void saves.load() }}
            editing={editTool && !observe && managementAvailable ? {
              tool: editTool, onClose: () => setEditTool(null),
              onOpenMap: name => { setEditTool(null); selectMap(name); void loadMaps() },
              onMapsChanged: () => void loadMaps(), onExitGuardChange: registerEditGuard,
            } : null}
            inlineActions={!observe && !editing && selectedMap ? <>
              {selectedInfo && mapIsActivationReady(selectedInfo) && !selectedNavigationMap && (
                <button type="button" className={styles.directNavButton} disabled={!productSwitchAllowed}
                  title={productSwitchReason || '直接加载并开始导航'} onClick={() => onUseMap(selectedMap)}>
                  <Navigation size={15} />开始导航
                </button>
              )}
              {selectedNavigationMap && (
                <button type="button" className={styles.directNavButton} onClick={onReturnLive}>
                  <Navigation size={15} />返回{returnLabel}
                </button>
              )}
              {selectedInfo && mapIsActivationReady(selectedInfo) && !selectedNavigationMap && (
                <button type="button" className={styles.inlineSubButton} disabled={!productSwitchAllowed}
                  title={productSwitchReason || '指定初始位姿后导航'}
                  onClick={() => { setUseInitialPose(true); setUseMapTarget({ name: selectedMap, action: 'nav' }) }}>
                  指定位姿
                </button>
              )}
              {selectedInfo?.has_pcd && onResumeMap && (
                <button type="button" className={styles.inlineSubButton} disabled={!productSwitchAllowed}
                  title={productSwitchReason || '基于此图续建图'}
                  onClick={() => { setUseInitialPose(false); setUseMapTarget({ name: selectedMap, action: 'map' }) }}>
                  <PlusCircle size={14} />续建图
                </button>
              )}
              {selectedInfo && mapIsActivationReady(selectedInfo) && onExploreMap && (
                <button type="button" className={styles.inlineSubButton} disabled={!productSwitchAllowed}
                  title={productSwitchReason || '基于此图探索'}
                  onClick={() => { setUseInitialPose(false); setUseMapTarget({ name: selectedMap, action: 'explore' }) }}>
                  <Compass size={14} />探索
                </button>
              )}
            </> : undefined}
            actions={<>
                {selectedMap && <details className={styles.mapDetailsToggle} key={selectedMap} data-hover-menu>
                  <summary aria-label={`地图状态：${selectedIcon.label}`} title={selectedIcon.label} data-status={selectedIcon.kind}><MapStatusIcon kind={selectedIcon.kind} /></summary>
                  <div className={styles.mapDetailsBody}>
                    <strong>{selectedIcon.label}</strong>
                    <p>{selectedIcon.detail}</p>
                    {selectedNavigationMap && <p>{selectedStatus.detail}</p>}
                    {selectedInfo && <dl className={styles.snapshotArtifacts}>
                      <div><dt>保存点云</dt><dd>{selectedInfo.has_pcd ? '已保存' : '缺失'}</dd></div>
                    </dl>}
                    {!!selectedInfo?.activation_blockers?.length && <details>
                      <summary>未就绪原因</summary>
                      {selectedInfo.activation_blockers.map(blocker => <p key={blocker}>{mapBlockerLabel(blocker, typeof window !== 'undefined' && new URLSearchParams(window.location.search).get('debug') === '1')}</p>)}
                    </details>}
                    {saveStatus?.state === 'saved' && saveStatus.name === selectedMap && <details>
                      <summary>保存详情</summary>
                      <p>{saveStatus.detail}</p><p>{saveStatus.location}</p><p>{saveStatus.summary}</p>
                    </details>}
                  </div>
                </details>}
                {!observe && !editing && selectedMap && selectedInfo && mapIsActivationReady(selectedInfo) && !selectedNavigationMap && (
                  <button className={styles.primaryButton} disabled={!productSwitchAllowed}
                    title={productSwitchReason || '加载这张地图并切换导航'} onClick={() => onUseMap(selectedMap)}>
                    <Navigation size={16} />开始导航
                  </button>
                )}
                {!observe && !editing && selectedMap && selectedInfo?.has_pcd && onResumeMap && (
                  <button className={styles.quietButton} disabled={!productSwitchAllowed}
                    title={productSwitchReason || '基于此图继续建图补扫'} onClick={() => { setUseInitialPose(false); setUseMapTarget({ name: selectedMap, action: 'map' }) }}>
                    <PlusCircle size={16} />续建图
                  </button>
                )}
                {!observe && !editing && selectedMap && selectedInfo && mapIsActivationReady(selectedInfo) && onExploreMap && (
                  <button className={styles.quietButton} disabled={!productSwitchAllowed}
                    title={productSwitchReason || '加载此图并进入自主探索'} onClick={() => { setUseInitialPose(false); setUseMapTarget({ name: selectedMap, action: 'explore' }) }}>
                    <Compass size={16} />基于此图探索
                  </button>
                )}
                {!observe && !editing && selectedNavigationMap && <button className={styles.primaryButton}
                  onClick={onReturnLive}><Navigation size={16} />返回{returnLabel}</button>}
            </>} />
        </aside>
      </div>

      <PromptModal
        open={saveOpen}
        nonBlocking
        title="保存地图"
        message={`${capacityNotice ? `${capacityNotice} ` : ''}保存当前建图存档；同名会覆盖原地图。`}
        placeholder="例如 building_2f"
        confirmLabel="保存"
        icon={<Save size={18} />}
        validate={nameValidator}
        onConfirm={confirmSave}
        onCancel={() => setSaveOpen(false)}
      >
        <label style={{ display: 'flex', gap: 8, marginTop: 14, alignItems: 'flex-start' }}>
          <input type="checkbox" checked={autoProcess} onChange={event => setAutoProcess(event.target.checked)} />
          <span>保存后自动处理地图</span>
        </label>
      </PromptModal>

      <PromptModal
        open={renameFrom != null}
        title="重命名地图"
        message={renameFrom ? `将 "${renameFrom}" 重命名为：` : ''}
        placeholder="新地图名称"
        initialValue={renameFrom ?? ''}
        confirmLabel="重命名"
        icon={<Pencil size={18} />}
        validate={nameValidator}
        onConfirm={confirmRename}
        onCancel={() => setRenameFrom(null)}
      />

      <ConfirmModal
        open={deleteFrom != null}
        title="删除地图"
        message={`确定要删除地图 "${deleteFrom}" 吗？此操作无法撤销。`}
        confirmLabel="删除"
        danger
        onConfirm={confirmDelete}
        onCancel={() => setDeleteFrom(null)}
      />
    </section>
  )
}
