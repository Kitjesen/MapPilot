import { useCallback, useEffect, useRef, useState } from 'react'
import {
  AlertTriangle,
  Camera,
  ChevronDown,
  Download,
  Play,
  RefreshCw,
  Save,
  Settings2,
  Square,
  Trash2,
  X,
} from 'lucide-react'
import type {
  BlackboxStatusResponse,
  RecordingDetailResponse,
  RecordingCatalogResponse,
  RecordingListResponse,
  RecordingStatusResponse,
  RecordingTopic,
  RecordingSummaryResponse,
  RecordingValidationResponse,
  ToastKind,
} from '../types'
import * as api from '../services/api'
import { RecordingHistory } from './RecordingHistory'
import { text, type Locale } from '../i18n'
import {
  recordingArtifactDownloadBlocked,
  recordingNeedsRecovery,
  recordingStatusIsActive,
  recordingStatusCanStart,
  formatRecordingDuration as formatDuration,
  recordingStopHasIncompleteData,
} from '../services/recordingStatus'
import styles from './RecordingPanel.module.css'
import { RecordingStreams } from './RecordingStreams'
import { readRecordingPreferences, writeRecordingPreferences } from '../services/recordingPreferences'
import { eventLabel, formatRetained, incidentKind } from '../services/recordingEvents'

interface RecordingPanelProps {
  showToast: (message: string, kind?: ToastKind) => void
  locale: Locale
  status: RecordingStatusResponse | null
  statusError: string | null
  refreshStatus: () => Promise<void>
  embedded?: boolean
  showDiagnostics?: boolean
  onClose?: () => void
  view: 'record' | 'history'
  onViewChange: (view: 'record' | 'history') => void
}

function isDebugMode(): boolean {
  return typeof window !== 'undefined' && new URLSearchParams(window.location.search).get('debug') === '1'
}

function formatBytes(value: number | undefined): string {
  if (value === undefined || !Number.isFinite(value) || value < 0) return '—'
  const units = ['B', 'KiB', 'MiB', 'GiB', 'TiB']
  let current = value
  let unit = 0
  while (current >= 1024 && unit < units.length - 1) {
    current /= 1024
    unit += 1
  }
  return `${current.toFixed(unit === 0 ? 0 : 1)} ${units[unit]}`
}

function stateLabel(state: string | undefined, locale: Locale): string {
  const labels: Record<string, [string, string]> = {
    idle: ['Idle', '空闲'],
    preparing: ['Preparing', '准备中'],
    recording: ['Recording', '录制中'],
    stopping: ['Stopping', '停止中'],
    completed: ['Completed', '已完成'],
    failed: ['Failed', '失败'],
  }
  const label = labels[state || '']
  return label ? text(locale, label[0], label[1]) : state || text(locale, 'Unknown', '未知')
}

const RECORDING_PREFIX_RE = /^[A-Za-z0-9_-]{1,40}$/

function recordingErrorMessage(message: string, locale: Locale, debug = false): string {
  if (/invalid_recording_prefix/i.test(message)) {
    return text(locale, 'Invalid name', '名称格式无效')
  }
  if (/recording_not_terminal/i.test(message)) {
    return text(locale, 'Recording active', '录制尚未结束')
  }
  if (/native_recorder_unavailable|recorder_unavailable|HTTP 404|HTTP 502|HTTP 503|Failed to fetch|NetworkError/i.test(message)) {
    return text(locale, 'Recording unavailable', '未接入录制服务')
  }
  if (!debug && (/^[a-z0-9_.:-]+$/i.test(message.trim()) || /\b(HTTP\s*\d+|Error:|TypeError:|SyntaxError:|JSON)\b/i.test(message))) {
    return text(locale, 'Recording error', '录制异常')
  }
  return message
}

function artifactBaseLabel(path: string, locale: Locale): string {
  const name = path.split('/').pop() || path
  if (/\.mcap(\.tmp)?$/i.test(name)) return text(locale, 'Sensor data', '数据文件')
  if (/\.(mkv|mp4|avi|mov)$/i.test(name)) return text(locale, 'Video file', '视频文件')
  if (/\.json$/i.test(name)) return text(locale, 'Session info', '记录信息')
  return name
}

function formatArtifactLabels(paths: string[], locale: Locale, debug: boolean): string[] {
  if (debug) return paths
  const bases = paths.map(path => artifactBaseLabel(path, locale))
  const totals = new Map<string, number>()
  for (const label of bases) totals.set(label, (totals.get(label) ?? 0) + 1)
  const seen = new Map<string, number>()
  return bases.map(label => {
    if ((totals.get(label) ?? 0) <= 1) return label
    const next = (seen.get(label) ?? 0) + 1
    seen.set(label, next)
    return `${label} ${next}`
  })
}

const TOPIC_GROUP_LABELS: Record<string, [string, string]> = {
  sensors: ['Sensors', '传感器'],
  localization: ['Localization', '定位与建图'],
  robot: ['Robot', '机器人状态'],
  navigation: ['Navigation', '导航与控制'],
  inspection: ['Inspection', '巡检'],
}

export function RecordingTopicPicker({ topics, selected, disabled, locale, onChange }: {
  topics: RecordingTopic[]
  selected: string[]
  disabled: boolean
  locale: Locale
  onChange: (topics: string[]) => void
}) {
  const debugMode = isDebugMode()
  const groups = [...new Set(topics.map(topic => topic.group))]
  const toggle = (names: string[], enable: boolean) => {
    const next = new Set(selected)
    for (const name of names) {
      if (enable) next.add(name)
      else next.delete(name)
    }
    onChange(topics.filter(topic => next.has(topic.topic)).map(topic => topic.topic))
  }
  return (
    <div className={styles.topicPicker}>
      <div className={styles.selectionHeader}>
        <span>{text(locale, 'Data streams', '录制内容')} <small>{selected.length} / {topics.length}</small></span>
        <div>
          <button type="button" disabled={disabled} onClick={() => onChange(topics.filter(topic => topic.default_selected).map(topic => topic.topic))}>{text(locale, 'Default', '默认')}</button>
          <button type="button" disabled={disabled} onClick={() => onChange(topics.map(topic => topic.topic))}>{text(locale, 'All', '全选')}</button>
          <button type="button" disabled={disabled} onClick={() => onChange([])}>{text(locale, 'Clear', '清空')}</button>
        </div>
      </div>
      {groups.map(group => {
        const items = topics.filter(topic => topic.group === group)
        const count = items.filter(topic => selected.includes(topic.topic)).length
        const label = TOPIC_GROUP_LABELS[group]
        return (
          <details key={group} className={styles.topicGroup} open={group === 'sensors' || group === 'robot'}>
            <summary><span>{label ? text(locale, label[0], label[1]) : group}</span><small>{count} / {items.length}</small><ChevronDown size={14} /></summary>
            <div className={styles.topicGroupAction}>
              <button type="button" disabled={disabled} onClick={() => toggle(items.map(topic => topic.topic), count !== items.length)}>{count === items.length ? text(locale, 'Deselect group', '取消本组') : text(locale, 'Select group', '选择本组')}</button>
            </div>
            {items.map(topic => (
              <label key={topic.topic} className={styles.topicOption}>
                <input type="checkbox" checked={selected.includes(topic.topic)} disabled={disabled} onChange={event => toggle([topic.topic], event.target.checked)} />
                <span><strong>{topic.label}</strong>{debugMode && <code>{topic.topic}</code>}</span>
                {!topic.replayable && <small>{text(locale, 'Analysis only', '仅分析')}</small>}
              </label>
            ))}
          </details>
        )
      })}
    </div>
  )
}

export function RecordingReceivedStreams({ summary, topics, locale }: {
  summary: RecordingSummaryResponse['summary']
  topics: RecordingTopic[]
  locale: Locale
}) {
  const debugMode = isDebugMode()
  return <>
    {summary.topics.map(topic => <div key={topic.topic} className={styles.streamCount}>
      <span title={debugMode ? topic.dds_topic : undefined}>{topics.find(item => item.topic === topic.topic)?.label ?? topic.topic}</span>
      <strong>{topic.message_count.toLocaleString()}</strong>
    </div>)}
    {summary.missing_topics.map(topic => <div key={topic} className={styles.missingStream}><span>{topics.find(item => item.topic === topic)?.label ?? topic}</span><span>{text(locale, 'No samples', '未收到')}</span></div>)}
  </>
}

export function RecordingPanel({
  showToast,
  locale,
  status,
  statusError,
  refreshStatus,
  embedded = false,
  showDiagnostics = true,
  onClose,
  view,
  onViewChange,
}: RecordingPanelProps) {
  const debugMode = isDebugMode()
  const headingRef = useRef<HTMLHeadingElement>(null)
  useEffect(() => { headingRef.current?.focus() }, [view])
  const [diagnosticsOpen, setDiagnosticsOpen] = useState(false)
  const [catalog, setCatalog] = useState<RecordingListResponse | null>(null)
  const [topicCatalog, setTopicCatalog] = useState<RecordingCatalogResponse | null>(null)
  const [topicCatalogError, setTopicCatalogError] = useState<string | null>(null)
  const [selectedTopics, setSelectedTopics] = useState<string[] | null>(() => readRecordingPreferences()?.topics ?? null)
  const [detail, setDetail] = useState<RecordingDetailResponse | null>(null)
  const [summaryState, setSummaryState] = useState<{ sessionId: string; data: RecordingSummaryResponse } | null>(null)
  const [summaryErrorState, setSummaryErrorState] = useState<{ sessionId: string; message: string } | null>(null)
  const [validationState, setValidationState] = useState<{ sessionId: string; data: RecordingValidationResponse } | null>(null)
  const [selectedId, setSelectedId] = useState<string | null>(null)
  const [duration, setDuration] = useState('600')
  const [prefix, setPrefix] = useState('web')
  const [camera, setCamera] = useState(() => readRecordingPreferences()?.camera ?? false)
  const [minimumFreeGiB, setMinimumFreeGiB] = useState('5')
  const [busy, setBusy] = useState<string | null>(null)
  const [catalogError, setCatalogError] = useState<string | null>(null)
  const selectedIdRef = useRef<string | null>(null)
  const detailRef = useRef<RecordingDetailResponse | null>(null)
  const detailLoadingForRef = useRef<string | null>(null)
  const catalogRequestIdRef = useRef(0)
  const detailRequestIdRef = useRef(0)
  const statusSessionId = status?.session_id ?? null
  const active = recordingStatusIsActive(status)
  const setDetailState = useCallback((next: RecordingDetailResponse | null) => {
    detailRef.current = next
    setDetail(next)
  }, [])
  const updateSelectedTopics = (topics: string[]) => {
    setSelectedTopics(topics)
    writeRecordingPreferences({ topics, camera })
  }

  const refreshTopicCatalog = useCallback(async () => {
    try {
      const next = await api.fetchRecordingCatalog()
      setTopicCatalog(next)
      setTopicCatalogError(null)
      setSelectedTopics(current => current === null
        ? next.topics.filter(topic => topic.default_selected).map(topic => topic.topic)
        : current.filter(name => next.topics.some(topic => topic.topic === name)))
    } catch (cause: unknown) {
      setTopicCatalogError(cause instanceof Error ? cause.message : String(cause))
    }
  }, [])

  useEffect(() => { void refreshTopicCatalog() }, [refreshTopicCatalog])

  const refreshCatalog = useCallback(async (forceDetail = false) => {
    const catalogRequestId = ++catalogRequestIdRef.current
    try {
      const nextCatalog = await api.fetchRecordingList()
      if (catalogRequestId !== catalogRequestIdRef.current) return
      setCatalog(nextCatalog)
      setCatalogError(null)
      const currentSelectedId = selectedIdRef.current
      const currentStatusId = statusSessionId
        && nextCatalog.sessions.some(item => item.session_id === statusSessionId)
        ? statusSessionId
        : null
      const nextSelected = currentSelectedId
        && nextCatalog.sessions.some(item => item.session_id === currentSelectedId)
        ? currentSelectedId
        : currentStatusId || nextCatalog.sessions[0]?.session_id || null
      selectedIdRef.current = nextSelected
      setSelectedId(nextSelected)
      if (!nextSelected) {
        detailRequestIdRef.current += 1
        detailLoadingForRef.current = null
        setDetailState(null)
        return
      }
      const nextSession = nextCatalog.sessions.find(item => item.session_id === nextSelected)
      const currentDetail = detailRef.current
      const alreadyLoaded = currentDetail?.session.session_id === nextSelected
      const immutableLoaded = alreadyLoaded
        && !recordingArtifactDownloadBlocked(currentDetail.session.state)
        && currentDetail.session.state === nextSession?.state
      const inFlightForSame = detailLoadingForRef.current === nextSelected
      if (!forceDetail && (immutableLoaded || inFlightForSame)) return
      const requestId = ++detailRequestIdRef.current
      detailLoadingForRef.current = nextSelected
      try {
        const nextDetail = await api.fetchRecordingDetail(nextSelected)
        if (
          requestId === detailRequestIdRef.current
          && selectedIdRef.current === nextSelected
        ) {
          setDetailState(nextDetail)
        }
      } catch {
        if (
          requestId === detailRequestIdRef.current
          && selectedIdRef.current === nextSelected
        ) {
          setDetailState(null)
        }
      } finally {
        if (requestId === detailRequestIdRef.current) detailLoadingForRef.current = null
      }
    } catch (cause: unknown) {
      if (catalogRequestId !== catalogRequestIdRef.current) return
      const message = cause instanceof Error ? cause.message : String(cause)
      setCatalogError(message)
    }
  }, [setDetailState, statusSessionId])

  const shouldPollCatalog = view === 'history' || active
  useEffect(() => {
    if (!shouldPollCatalog) return
    let cancelled = false
    let timer: number | undefined
    const loop = async () => {
      await refreshCatalog()
      if (!cancelled) timer = window.setTimeout(() => void loop(), 2500)
    }
    void loop()
    return () => {
      cancelled = true
      if (timer !== undefined) window.clearTimeout(timer)
    }
  }, [shouldPollCatalog, refreshCatalog])

  const [blackbox, setBlackbox] = useState<BlackboxStatusResponse | null>(null)
  const refreshBlackbox = useCallback(async () => {
    try { setBlackbox(await api.fetchBlackboxStatus()) } catch { setBlackbox(null) }
  }, [])
  useEffect(() => {
    void refreshBlackbox()
    const timer = window.setInterval(() => void refreshBlackbox(), 5000)
    return () => window.clearInterval(timer)
  }, [refreshBlackbox])
  const blackboxRecording = blackbox?.state === 'recording'

  const saveRecent = async () => {
    setBusy('blackbox')
    try {
      await api.saveBlackbox()
      showToast(text(locale, 'Saving', '正在保存'), 'success')
    } catch (cause: unknown) {
      showToast(api.formatCommandError(cause, text(locale, 'Save failed', '保存失败')), 'error')
    } finally {
      setBusy(null)
    }
  }

  const startBlackbox = async () => {
    setBusy('blackbox')
    try {
      setBlackbox(await api.startBlackbox())
    } catch (cause: unknown) {
      showToast(api.formatCommandError(cause, text(locale, 'Start failed', '启动失败')), 'error')
    } finally {
      setBusy(null)
    }
  }

  const recoveryRequired = recordingNeedsRecovery(status)
  const recorderReady = statusError === null
    && recordingStatusCanStart(status)
  const controlsDisabled = busy !== null || active || !recorderReady
  const includeCamera = camera && topicCatalog?.camera?.supported !== false
  const startDisabled = controlsDisabled || topicCatalog === null || (!selectedTopics?.length && !includeCamera)
  const diskLabel = status?.disk_total
    ? `${formatBytes(status.disk_free)} / ${formatBytes(status.disk_total)}`
    : formatBytes(status?.disk_free)
  const visibleState = statusError
    ? text(locale, 'Status unavailable', '状态读取失败')
    : recoveryRequired
      ? text(locale, 'Recovery required', '需要恢复')
      : status?.state === 'failed'
        ? stateLabel(status.state, locale)
        : status?.healthy === false
          ? text(locale, 'Recorder unhealthy', '录制异常')
          : stateLabel(status?.state, locale)
  const visibleError = statusError ?? catalogError
  const detailDownloadsBlocked = recordingArtifactDownloadBlocked(detail?.session.state)
  const detailSessionId = detail?.session.session_id
  const detailSessionState = detail?.session.state
  const detailHasDds = detail?.session.children.some(child => child.name === 'dds') ?? false
  const summary = detailSessionId && summaryState?.sessionId === detailSessionId ? summaryState.data : null
  const summaryError = detailSessionId && summaryErrorState?.sessionId === detailSessionId ? summaryErrorState.message : null
  const validation = detailSessionId && validationState?.sessionId === detailSessionId ? validationState.data : null
  const artifactDownloadExplanation = text(
    locale,
    'Available after stop',
    '停止后可下载',
  )

  useEffect(() => {
    if (!detailSessionId || !detailHasDds || recordingArtifactDownloadBlocked(detailSessionState)) return
    let current = true
    void api.fetchRecordingSummary(detailSessionId).then(next => {
      if (current) {
        setSummaryState({ sessionId: detailSessionId, data: next })
        setSummaryErrorState(prev => (prev?.sessionId === detailSessionId ? null : prev))
      }
    }).catch((cause: unknown) => {
      if (current) {
        setSummaryErrorState({ sessionId: detailSessionId, message: cause instanceof Error ? cause.message : String(cause) })
      }
    })
    return () => { current = false }
  }, [detailSessionId, detailSessionState, detailHasDds])

  const refreshAll = async () => {
    await Promise.all([refreshStatus(), refreshCatalog(true), refreshTopicCatalog()])
  }

  const start = async () => {
    if (!recorderReady) {
      showToast(text(locale, 'Recorder not ready', '录制服务未就绪'), 'error')
      return
    }
    if (!topicCatalog || (!selectedTopics?.length && !includeCamera)) {
      showToast(text(locale, 'Select streams or video', '请选择数据流或视频'), 'error')
      return
    }
    const seconds = Number(duration)
    if (!Number.isInteger(seconds) || seconds < 1 || seconds > 86400) {
      showToast(text(locale, 'Duration must be 1–86400 seconds', '时长需为 1–86400 秒'), 'error')
      return
    }
    const minimumFree = Number(minimumFreeGiB)
    if (!Number.isInteger(minimumFree) || minimumFree < 1 || minimumFree > 100) {
      showToast(text(locale, 'Minimum free space must be 1–100 GiB', '最小空间需为 1–100 GiB'), 'error')
      return
    }
    const trimmedPrefix = prefix.trim() || 'web'
    if (!RECORDING_PREFIX_RE.test(trimmedPrefix)) {
      showToast(text(locale, 'Name allows letters, digits, _ and -', '名称仅限字母、数字、_、-'), 'error')
      return
    }
    setBusy('start')
    try {
      await api.startRecording({
        duration: seconds,
        prefix: trimmedPrefix,
        capture_profile: 'sensors',
        camera: includeCamera,
        minimum_free_gib: minimumFree,
        topics: selectedTopics ?? [],
      })
      showToast(text(locale, 'Recording started', '录制已开始'), 'success')
      await refreshAll()
    } catch (cause: unknown) {
      showToast(api.formatCommandError(cause, text(locale, 'Start recording failed', '开始录制失败')), 'error')
    } finally {
      setBusy(null)
    }
  }

  const stop = async () => {
    setBusy('stop')
    try {
      await api.stopRecording()
      showToast(text(locale, 'Recording stopped', '录制已停止'), 'success')
      await refreshAll()
    } catch (cause: unknown) {
      if (api.isGatewayApiError(cause) && recordingStopHasIncompleteData(cause.errorCode, cause.detail)) {
        showToast(text(locale, 'Recording stopped with incomplete data', '录制已停止，部分数据缺失'), 'info')
      } else {
        showToast(api.formatCommandError(cause, text(locale, 'Stop recording failed', '停止录制失败')), 'error')
      }
      await refreshAll()
    } finally {
      setBusy(null)
    }
  }

  const selectSession = async (id: string) => {
    selectedIdRef.current = id
    setSelectedId(id)
    const requestId = ++detailRequestIdRef.current
    detailLoadingForRef.current = id
    try {
      const nextDetail = await api.fetchRecordingDetail(id)
      if (requestId === detailRequestIdRef.current && selectedIdRef.current === id) {
        setDetailState(nextDetail)
      }
    } catch (cause: unknown) {
      if (requestId !== detailRequestIdRef.current || selectedIdRef.current !== id) return
      showToast(api.formatCommandError(cause, text(locale, 'Load session failed', '读取会话失败')), 'error')
      setDetailState(null)
    } finally {
      if (requestId === detailRequestIdRef.current) detailLoadingForRef.current = null
    }
  }

  const remove = async () => {
    const sessionId = detail?.session.session_id
    if (!sessionId || !window.confirm(text(locale, 'Delete this recording session?', '删除此条录制记录？'))) return
    setBusy('delete')
    try {
      await api.deleteRecording(sessionId)
      showToast(text(locale, 'Recording deleted', '录制已删除'), 'success')
      catalogRequestIdRef.current += 1
      detailRequestIdRef.current += 1
      detailLoadingForRef.current = null
      selectedIdRef.current = null
      setDetailState(null)
      setSelectedId(null)
      await refreshCatalog(true)
    } catch (cause: unknown) {
      showToast(api.formatCommandError(cause, text(locale, 'Delete recording failed', '删除录制失败')), 'error')
    } finally {
      setBusy(null)
    }
  }

  const validate = async () => {
    const sessionId = detail?.session.session_id
    if (!sessionId) return
    setBusy('validate')
    try {
      const result = await api.validateRecording(sessionId)
      if (selectedIdRef.current === sessionId) setValidationState({ sessionId, data: result })
      showToast(text(locale, 'Validation completed', '数据校验完成'), 'success')
    } catch (cause: unknown) {
      showToast(api.formatCommandError(cause, text(locale, 'Validation failed', '数据校验失败')), 'error')
    } finally {
      setBusy(null)
    }
  }

  const labelForTopic = (topicName: string) =>
    topicCatalog?.topics.find(item => item.topic === topicName)?.label ?? topicName
  const artifactLabels = formatArtifactLabels(
    (detail?.session.artifacts ?? []).map(item => item.path),
    locale,
    debugMode,
  )

  return (
    <div
      className={[styles.panel, embedded ? styles.panelEmbedded : ''].filter(Boolean).join(' ')}
      data-view={view}
      role="region"
      aria-label={text(locale, 'Recording controls', '录制控制')}
    >
      <header className={styles.header}>
        <div>
          <h1 ref={headingRef} tabIndex={-1}>{view === 'record' ? text(locale, 'Recording', '录制') : text(locale, 'History', '历史回看')}</h1>
        </div>
        <div className={styles.headerActions}>
          {view === 'history' && <button type="button" className={styles.headerLink} onClick={() => onViewChange('record')}>{text(locale, 'Record', '录制')}</button>}
          {view === 'record' && <button type="button" className={styles.headerLink} onClick={() => onViewChange('history')}>{text(locale, 'History', '回看')}</button>}
          {(active || recoveryRequired) && <span className={styles.headerState}><i className={recoveryRequired ? styles.dotRecovery : styles.dotActive} />{visibleState}</span>}
          {active && view === 'history' && <button type="button" className={styles.danger} onClick={() => void stop()} disabled={busy !== null || !active}><Square size={12} />{text(locale, 'Stop recording', '停止录制')}</button>}
          <button type="button" className={styles.iconButton} onClick={() => void refreshAll()} disabled={busy !== null} title={text(locale, 'Refresh', '刷新')}>
            <RefreshCw size={16} />
          </button>
          {onClose && (
            <button type="button" className={styles.iconButton} onClick={onClose} title={text(locale, 'Close', '关闭')}>
              <X size={16} />
            </button>
          )}
        </div>
      </header>

      {view === 'record' && blackbox?.available && <section className={[styles.card, styles.blackbox].join(' ')} aria-label={text(locale, 'Blackbox', '黑匣子')}>
        <span className={blackboxRecording ? styles.dotActive : styles.dot} />
        <strong>{text(locale, 'Blackbox', '黑匣子')}</strong>
        <span className={styles.blackboxMeta}>{blackboxRecording ? `${formatRetained(blackbox.retained_s, locale)} · ${formatBytes(blackbox.bytes)}` : text(locale, 'Off', '未运行')}</span>
        {blackboxRecording
          ? <button type="button" className={styles.primary} onClick={() => void saveRecent()} disabled={busy !== null}><Save size={14} />{text(locale, 'Save last 2 min', '保存刚才')}</button>
          : <button type="button" className={styles.primary} onClick={() => void startBlackbox()} disabled={busy !== null}><Play size={14} />{text(locale, 'Start', '启动')}</button>}
        {blackboxRecording && blackbox.events.some(event => event.level !== 'info') && <div className={styles.blackboxEvents}>
          {blackbox.events.filter(event => event.level !== 'info').slice(-4).reverse().map(event => (
            <span key={`${event.t_ns}-${event.kind}`} data-level={event.level} title={event.detail || undefined}>
              {eventLabel(event.kind, locale)} · {new Date(event.t_ns / 1e6).toLocaleTimeString()}
            </span>
          ))}
        </div>}
      </section>}

      {view === 'record' && <section id="data-panel-capture" className={styles.card} aria-label={text(locale, 'Recorder controls', '录制控制')}>
        <div className={styles.statusRow}>
          <span className={recoveryRequired ? styles.dotRecovery : active ? styles.dotActive : styles.dot} />
          <strong>{status?.available === false ? text(locale, 'Offline', '录制未连接') : visibleState}</strong>
          {status?.session_id && <code>{status.session_id}</code>}
        </div>
        {status?.available === false ? null : (
          <>
            {recoveryRequired && (
              <div className={styles.recoveryNotice} role="alert">
                <AlertTriangle size={15} />
                <span>
                  {text(locale, 'Recording unhealthy, stop first', '录制异常，请先停止')}
                  {status?.error && <small>{recordingErrorMessage(status.error, locale, debugMode)}</small>}
                </span>
              </div>
            )}
            <div className={styles.metrics}>
              <div><span>{text(locale, 'Duration', '时长')}</span><strong>{formatDuration(status?.duration_s)}</strong></div>
              <div><span>{text(locale, 'Size', '大小')}</span><strong>{formatBytes(status?.size_bytes)}</strong></div>
              <div><span>{text(locale, 'Storage', '可用空间')}</span><strong>{diskLabel}</strong></div>
            </div>
            <div className={styles.formRow}>
              <label>{text(locale, 'Duration (s)', '时长（秒）')}<input value={duration} onChange={event => setDuration(event.target.value)} inputMode="numeric" disabled={controlsDisabled} /></label>
              <label>{text(locale, 'Name', '名称')}<input value={prefix} onChange={event => setPrefix(event.target.value)} maxLength={40} placeholder="web" pattern="[A-Za-z0-9_-]{1,40}" disabled={controlsDisabled} /></label>
            </div>
            <div className={styles.captureActions}>
              <label className={styles.cameraOption}>
                <input type="checkbox" checked={includeCamera} onChange={event => { setCamera(event.target.checked); writeRecordingPreferences({ topics: selectedTopics ?? [], camera: event.target.checked }) }} disabled={controlsDisabled || !topicCatalog || topicCatalog.camera?.supported === false} />
                <Camera size={14} />
                <span>{text(locale, 'Include video', '包含视频')}</span>
              </label>
              <button type="button" className={styles.primary} onClick={() => void start()} disabled={startDisabled}><Play size={15} /> {text(locale, 'Start', '开始录制')}</button>
              <button type="button" className={styles.danger} onClick={() => void stop()} disabled={busy !== null || !active}><Square size={14} /> {text(locale, 'Stop', '停止')}</button>
            </div>
            {topicCatalog ? (
              <RecordingTopicPicker topics={topicCatalog.topics} selected={selectedTopics ?? []} disabled={controlsDisabled} locale={locale} onChange={updateSelectedTopics} />
            ) : <div className={styles.empty}>{text(locale, 'Loading streams…', '正在加载录制项…')}</div>}
            {topicCatalogError && <div className={styles.error} role="alert">{recordingErrorMessage(topicCatalogError, locale, debugMode)}</div>}
            <details className={styles.config}>
              <summary>
                <Settings2 size={14} />
                {text(locale, 'Capture configuration', '采集配置')}
                <ChevronDown size={14} className={styles.configChevron} />
              </summary>
              <div className={styles.configGrid}>
                <label>
                  <span>{text(locale, 'Minimum free space', '最小可用空间')}</span>
                  <input value={minimumFreeGiB} onChange={event => setMinimumFreeGiB(event.target.value)} inputMode="numeric" disabled={controlsDisabled} />
                  <small>GiB</small>
                </label>
              </div>
            </details>
            {showDiagnostics && (
              <details className={styles.disclosure} aria-label={text(locale, 'Data diagnostics', '数据诊断')} open={diagnosticsOpen} onToggle={event => setDiagnosticsOpen(event.currentTarget.open)}>
                <summary>{text(locale, 'Stream monitor', '数据监测')}<ChevronDown size={15} /></summary>
                {diagnosticsOpen && <RecordingStreams topics={topicCatalog?.topics ?? []} selected={selectedTopics ?? []} disabled={controlsDisabled} locale={locale} onChange={updateSelectedTopics} />}
              </details>
            )}
          </>
        )}
      </section>}

      {view === 'history' && <section id="data-panel-sessions" className={styles.card} aria-label={text(locale, 'Recording files', '录制文件')}>
        <div className={styles.sectionHeader}>
          <h2>{text(locale, 'Saved sessions', '已保存记录')}</h2>
          <span>{catalog?.truncated ? text(locale, 'More exist', '更多') : `${catalog?.sessions.length ?? 0}`}</span>
        </div>
        {visibleError && <div className={styles.error} role="alert">{recordingErrorMessage(visibleError, locale, debugMode)}</div>}
        <div className={styles.sessionGrid}>
          <div className={styles.sessionList}>
            {!catalog?.sessions.length && <div className={styles.empty}>{text(locale, 'No recordings', '暂无录制记录')}</div>}
            {catalog?.sessions.map(item => {
              const kind = incidentKind(item.session_id)
              return (
                <button type="button" key={item.session_id} className={item.session_id === selectedId ? styles.sessionActive : styles.session} onClick={() => void selectSession(item.session_id)}>
                  <span>{item.session_id}</span>
                  {kind ? <small className={styles.incidentTag}>{eventLabel(kind, locale)}</small> : <small>{stateLabel(item.state, locale)}</small>}
                </button>
              )
            })}
          </div>
          <div className={styles.detail}>
            {detail?.session ? (
              <>
                <div className={styles.detailHeader}><div><strong>{detail.session.session_id}</strong><small>{stateLabel(detail.session.state, locale)}</small></div><button type="button" className={styles.deleteButton} onClick={() => void remove()} disabled={busy !== null || detailDownloadsBlocked}><Trash2 size={14} /> {text(locale, 'Delete', '删除')}</button></div>
                {detail.session.incident && <p className={styles.incidentNote}><AlertTriangle size={14} />{eventLabel(detail.session.incident.kind, locale)}{detail.session.incident.detail ? ` · ${detail.session.incident.detail}` : ''}</p>}
                <a className={[styles.archiveButton, detailDownloadsBlocked ? styles.artifactDisabled : ''].filter(Boolean).join(' ')} href={detailDownloadsBlocked ? undefined : api.recordingArchiveUrl(detail.session.session_id)} aria-disabled={detailDownloadsBlocked} title={detailDownloadsBlocked ? artifactDownloadExplanation : undefined}>
                  <Download size={15} /> {text(locale, 'Download session', '下载完整记录')}
                </a>
                <details className={styles.sessionDetails}>
                  <summary>{text(locale, 'Details', '记录详情')}</summary>
                  <details className={styles.recordedTopics}>
                    <summary>{text(locale, 'Selected streams', '已选数据项')} · {detail.session.children.reduce((count, child) => count + child.selected_topics.length, 0)}</summary>
                    {detail.session.children.flatMap(child => child.selected_topics).map(topic => <code key={topic}>{debugMode ? topic : labelForTopic(topic)}</code>)}
                  </details>
                  {!detailHasDds && <p className={styles.streamNote}>{text(locale, 'Video-only session.', '仅包含视频录制。')}</p>}
                  {summary && <div className={styles.streamSummary}>
                    <div className={styles.sectionHeader}><h3>{text(locale, 'Received data', '已记录数据')}</h3><span>{summary.summary.message_count.toLocaleString()} {text(locale, 'messages', '条')}</span></div>
                    <div className={styles.streamSummaryDuration}>{text(locale, 'Time span', '时长')} · {formatDuration(summary.summary.duration_ns / 1e9)}</div>
                    <RecordingReceivedStreams summary={summary.summary} topics={topicCatalog?.topics ?? []} locale={locale} />
                    <button type="button" className={styles.validateButton} onClick={() => void validate()} disabled={busy !== null || detailDownloadsBlocked}><Play size={13} /> {busy === 'validate' ? text(locale, 'Validating…', '校验中…') : text(locale, 'Validate data', '校验数据')}</button>
                    {debugMode && (
                      <div className={styles.playCommand}>
                        <code>ltplay {detail.session.state === 'completed' ? detail.session.session_id : `${detail.session.session_id}/${detail.session.children.find(child => child.name === 'dds')?.artifacts.find(path => path.endsWith('.mcap') || path.endsWith('.mcap.tmp')) ?? 'dds/sensors.mcap.tmp'}`}</code>
                      </div>
                    )}
                    {validation && <p className={styles.validationResult}>{text(locale, 'Validated', '已校验')} {validation.validation.validated_messages.toLocaleString()}</p>}
                  </div>}
                  {summaryError && <p className={styles.streamNote}>{debugMode ? `${text(locale, 'Summary failed', '统计读取失败')} · ${summaryError}` : recordingErrorMessage(summaryError, locale, false)}</p>}
                  <div className={styles.artifacts}>
                    {detail.session.artifacts.map((artifact, index) => detailDownloadsBlocked ? (
                      <span
                        key={artifact.path}
                        className={[styles.artifact, styles.artifactDisabled].join(' ')}
                        aria-disabled="true"
                        title={artifactDownloadExplanation}
                      >
                        <span>{artifactLabels[index]}</span><Download size={14} />
                      </span>
                    ) : (
                      <a key={artifact.path} href={api.recordingArtifactUrl(detail.session.session_id, artifact.path)} target="_blank" rel="noreferrer" className={styles.artifact}>
                        <span>{artifactLabels[index]}</span><Download size={14} />
                      </a>
                    ))}
                    {detailDownloadsBlocked && (
                      <div className={styles.artifactNotice} role="note">
                        <AlertTriangle size={14} /> {artifactDownloadExplanation}
                      </div>
                    )}
                    {!detail.session.artifacts.length && <div className={styles.empty}>{text(locale, 'No files', '暂无文件')}</div>}
                  </div>
                </details>
              </>
            ) : <div className={styles.empty}>{text(locale, 'Select a session', '选择记录查看文件')}</div>}
          </div>
        </div>
        {detail?.session && !detailDownloadsBlocked && <RecordingHistory key={detail.session.session_id} sessionId={detail.session.session_id} sessions={catalog?.sessions ?? []} summary={summary?.summary} topics={topicCatalog?.topics ?? []} locale={locale} />}
      </section>}
    </div>
  )
}
