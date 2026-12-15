import { lazy, Suspense, useCallback, useEffect, useId, useRef, useState } from 'react'
import { createPortal } from 'react-dom'
import {
  Activity,
  ArrowLeft,
  Bot as BotIcon,
  Check,
  CheckCircle2,
  ChevronDown,
  ChevronRight,
  CircleAlert,
  Cpu,
  Download,
  Languages,
  Network,
  PanelsTopLeft,
  Palette,
  Pencil,
  RefreshCw,
  SlidersHorizontal,
  Trash2,
  X,
} from 'lucide-react'
import { ModelConnections } from './agentConversation/ModelConnections'
import { Bot } from './agentConversation/Bot'
import { BotStudio } from './agentConversation/BotStudio'
import {
  CONVERSATION_PERMISSION_MODES,
  isConversationPermission,
  type ConversationOptions,
  type ConversationPermission,
} from '../services/agentConversation.ts'
import {
  fetchBotRosterFromServer,
  readBotRoster,
  readCurrentBotId,
  saveBotProfile,
  saveBotProfileToServer,
  setCurrentBotId,
  type BotProfile,
} from '../services/botProfile.ts'
import type { HealthResponse, RecordingStatusResponse, SSEState, ToastKind } from '../types'
import * as api from '../services/api'
import { RECORDING_STATUS_POLL_MS } from '../services/recordingStatus'
import { resetAllLayouts } from './floatingWidgetLayout'
import type { ResolvedTheme, Theme } from './useTheme'
import { text, type Locale } from '../i18n'
import styles from './SettingsMenu.module.css'

const SlamStatusPanel = lazy(() => import('./SlamStatusPanel').then(module => ({ default: module.SlamStatusPanel })))
const RuntimeDataflowView = lazy(() => import('./RuntimeDataflowView').then(module => ({ default: module.RuntimeDataflowView })))
const PlannerTuning = lazy(() => import('./PlannerTuning').then(module => ({ default: module.PlannerTuning })))
const LocalizationCard = lazy(() => import('./LocalizationCard').then(module => ({ default: module.LocalizationCard })))
const SensorSettings = lazy(() => import('./SensorSettings').then(module => ({ default: module.SensorSettings })))
const RecordingPanel = lazy(() => import('./RecordingPanel').then(module => ({ default: module.RecordingPanel })))

export type SettingsSection = 'general' | 'assistant' | 'devices' | 'system'
type DebugTool = 'dataflow' | 'planner'

interface SettingsMenuProps {
  open: boolean
  onClose: () => void
  theme: Theme
  resolvedTheme: ResolvedTheme
  onThemeChange: (theme: Theme) => void
  locale: Locale
  onLocaleChange: (locale: Locale) => void
  sseState: SSEState
  localNowS: number
  showToast: (message: string, kind?: ToastKind) => void
  agentOptions?: ConversationOptions | null
  onAgentOptionsChanged?: () => void
  initialSection?: SettingsSection
  initialLogsOpen?: boolean
  openNonce?: number
}

function isDebugMode(): boolean {
  return typeof window !== 'undefined'
    && typeof URLSearchParams !== 'undefined'
    && new URLSearchParams(window.location?.search ?? '').get('debug') === '1'
}

const THEMES: { value: Theme; en: string; zh: string }[] = [
  { value: 'system', en: 'System', zh: '跟随系统' },
  { value: 'light', en: 'Light', zh: '浅色' },
  { value: 'dark', en: 'Dark', zh: '深色' },
]

const PERMISSIONS: { value: ConversationPermission; en: string; zh: string }[] = [
  { value: 'read_only', en: 'Read only', zh: '只读' },
  { value: 'default', en: 'Confirm', zh: '执行前确认' },
  { value: 'full_access', en: 'Auto', zh: '自动执行' },
]

const DEBUG_TOOLS = [
  { value: 'dataflow' as const, icon: Network, en: 'Dataflow', zh: '数据链路' },
  { value: 'planner' as const, icon: SlidersHorizontal, en: 'Planner tuning', zh: '规划调参' },
]

const MODULE_LABELS: Record<string, [string, string]> = {
  'nav.commands': ['Nav control', '导航控制'],
  'nav.goals': ['Goal dispatch', '目标调度'],
  agentplannermodule: ['Task planner', '任务规划'],
  gatewaymodule: ['Console service', '控制服务'],
  driver: ['Chassis driver', '底盘驱动'],
  chassis: ['Chassis', '底盘控制'],
  lidar: ['LiDAR', '激光雷达'],
  slam: ['Localization', '定位服务'],
  slamd: ['Localization', '定位服务'],
  localization: ['Localization', '定位服务'],
  map: ['Map service', '地图服务'],
  mapd: ['Map service', '地图服务'],
  nav: ['Navigation', '自主导航'],
  navd: ['Navigation', '自主导航'],
  planner: ['Path planning', '路径规划'],
  perception: ['Perception', '环境感知'],
  camera: ['Camera', '相机图传'],
  media: ['Video stream', '视频服务'],
  safety: ['Safety', '安全保护'],
  gateway: ['Console service', '控制服务'],
  agent: ['Assistant', '智能助手'],
  recorder: ['Recorder', '数据记录'],
  explore: ['Exploration', '自主探索'],
  telemetry: ['Telemetry', '状态遥测'],
  gnss: ['Satellite', '卫星定位'],
  imu: ['IMU', '惯导'],
  terrain: ['Terrain', '地形分析'],
}

const MODULE_GROUPS: Array<{ id: string; en: string; zh: string; match: (key: string) => boolean }> = [
  { id: 'localization', en: 'Localization', zh: '定位服务', match: k => k.includes('slam') || k.includes('localiz') },
  { id: 'camera', en: 'Camera', zh: '相机图传', match: k => k.includes('camera') || k.includes('media') || k.includes('video') },
  { id: 'perception', en: 'Perception', zh: '环境感知', match: k => k.includes('perception') || k.includes('visualservo') || k.includes('terrain') },
  { id: 'maps', en: 'Map service', zh: '地图服务', match: k => k.includes('map') || k.includes('memory') || k.includes('taggedlocations') },
  { id: 'navigation', en: 'Navigation', zh: '自主导航', match: k => k.startsWith('nav') || k.includes('explore') || k.includes('inspection') },
  { id: 'assistant', en: 'Assistant', zh: '智能助手', match: k => k.includes('llm') || k.includes('planner') || k.includes('agent') || k.includes('mcp') },
  { id: 'control', en: 'System control', zh: '系统控制', match: k => k.includes('gateway') || k.includes('host.bus') || k.includes('driver') || k.includes('chassis') || k.includes('safety') },
  { id: 'recorder', en: 'Recorder', zh: '数据记录', match: k => k.includes('record') },
  { id: 'gnss', en: 'Satellite', zh: '卫星定位', match: k => k.includes('gnss') },
  { id: 'imu', en: 'IMU', zh: '惯导', match: k => k.includes('imu') },
]

function summarizeModules(
  entries: Array<[string, string]>,
  locale: Locale,
  debug: boolean,
): Array<{ id: string; label: string; status: string }> {
  if (debug) {
    return entries.map(([name, status]) => ({
      id: name,
      label: formatModuleName(name, locale, true),
      status,
    }))
  }
  const grouped = new Map<string, { id: string; label: string; ok: boolean }>()
  for (const [name, status] of entries) {
    const key = name.toLowerCase().replace(/^lingtu[_-]/, '')
    const group = MODULE_GROUPS.find(item => item.match(key))
    const id = group?.id ?? 'control'
    const label = group ? text(locale, group.en, group.zh) : text(locale, 'System control', '系统控制')
    const current = grouped.get(id)
    if (current) {
      current.ok = current.ok && status === 'ok'
    } else {
      grouped.set(id, { id, label, ok: status === 'ok' })
    }
  }
  return [...grouped.values()].map(item => ({
    id: item.id,
    label: item.label,
    status: item.ok ? 'ok' : 'issue',
  }))
}

function formatModuleName(name: string, locale: Locale, debug: boolean): string {
  const key = name.toLowerCase().replace(/^lingtu[_-]/, '')
  const matched = MODULE_LABELS[key] ?? Object.entries(MODULE_LABELS).find(([k]) => key.includes(k))?.[1]
  if (matched) return debug ? `${text(locale, matched[0], matched[1])} (${name})` : text(locale, matched[0], matched[1])
  return debug ? name : text(locale, 'System service', '系统模块')
}

function permissionStorageKey(botId: string): string {
  const origin = typeof location !== 'undefined' ? location.origin : ''
  return botId === 'lingtu-default'
    ? `lingtu.agent.conversation:${origin}`
    : `lingtu.agent.conversation:${origin}:${botId}`
}

function readStoredPermission(botId: string, fallback: ConversationPermission): ConversationPermission {
  if (typeof localStorage === 'undefined') return fallback
  try {
    const stored = JSON.parse(localStorage.getItem(permissionStorageKey(botId)) ?? 'null')
    if (stored && isConversationPermission(stored.permissionMode)) return stored.permissionMode
  } catch { /* ignore storage errors */ }
  return fallback
}

function writeStoredPermission(botId: string, permissionMode: ConversationPermission): void {
  if (typeof localStorage === 'undefined') return
  try {
    const key = permissionStorageKey(botId)
    const raw = JSON.parse(localStorage.getItem(key) ?? 'null')
    const base = raw && typeof raw === 'object' ? raw : {
      conversation_id: '', draft: '', replyTo: '', replyQuote: '', pending: null,
      model: '', reasoning: '', attachments: [], includeMapContext: true, includeSelection: true, workspaceId: '',
    }
    localStorage.setItem(key, JSON.stringify({ ...base, permissionMode }))
  } catch { /* ignore storage errors */ }
}

function ThemePreview({ theme }: { theme: Theme }) {
  const id = useId()
  const walls = 'M22 62 106 22 174 54 90 94Z M54 47 84 61 66 70 M106 22l28 13-31 15 M122 78 97 66l16-8 M141 47l15 7-21 10'
  const canvas = (dark: boolean) => {
    const panel = dark ? '#203349' : '#fff'
    const line = dark ? '#6db9fd' : '#3479b9'
    const route = dark ? '#72e6c3' : '#007968'
    return <g>
      <rect width="200" height="118" fill={dark ? '#0c1726' : '#e9f0f9'} />
      <rect width="200" height="118" fill={`url(#${id}-grid)`} />
      <path d={walls} fill={dark ? '#18304a' : '#c9e2f4'} stroke={line} strokeWidth="1.2" />
      <g fill="none" stroke={line} strokeWidth="1.6" strokeLinecap="round" strokeDasharray="0.4 3.2">
        <path d={walls} transform="translate(0 -4)" opacity=".65" />
        <path d={walls} transform="translate(0 -8)" />
      </g>
      <path d="M77 77 55 66 96 46 115 55 143 42" fill="none" stroke={route} strokeWidth="2.4" strokeLinejoin="round" />
      <circle cx="143" cy="42" r="4.5" fill={panel} stroke={route} strokeWidth="2.5" />
      <g transform="translate(77 77) rotate(-58)">
        <circle r="8.5" fill={route} />
        <path d="M0-5 4 4 0 2-4 4Z" fill={dark ? '#123745' : '#fff'} />
      </g>
      <g fill={panel} stroke={line} strokeOpacity=".35">
        <rect x="6" y="6" width="43" height="12" rx="4" />
        <rect x="72" y="6" width="56" height="12" rx="4" />
        <rect x="182" y="36" width="12" height="45" rx="4" />
      </g>
      <g fill={line}>
        <circle cx="13" cy="12" r="2.5" />
        <rect x="19" y="10.5" width="23" height="3" rx="1.5" />
        <rect x="94" y="9" width="15" height="6" rx="2" />
        <path d="M185 42h6v3h-6zm0 9h6v3h-6zm0 9h6v3h-6zm0 9h6v3h-6z" />
      </g>
      <rect x="6" y="101" width="22" height="10" rx="3" fill="#bd2336" />
    </g>
  }
  return <svg className={styles.themePreview} viewBox="0 0 200 118" aria-hidden="true">
    <defs>
      <pattern id={`${id}-grid`} width="32" height="16" patternUnits="userSpaceOnUse">
        <path d="M0 0 32 16M32 0 0 16" stroke="#7193b4" opacity=".28" strokeWidth=".7" />
      </pattern>
      {theme === 'system' && <clipPath id={id}><path d="M116 0H200V118H84Z" /></clipPath>}
    </defs>
    {canvas(theme === 'dark')}
    {theme === 'system' && <g clipPath={`url(#${id})`}>{canvas(true)}</g>}
  </svg>
}

function AssistantSettings({ locale, agentOptions, onClose, onAgentOptionsChanged }: {
  locale: Locale
  agentOptions?: ConversationOptions | null
  onClose: () => void
  onAgentOptionsChanged?: () => void
}) {
  const [roster, setRoster] = useState<BotProfile[]>(() => readBotRoster())
  const [activeId, setActiveId] = useState<string>(() => readCurrentBotId())
  const [editing, setEditing] = useState(false)
  const fallbackPermission: ConversationPermission = agentOptions?.default_permission_mode ?? 'default'
  const [permission, setPermission] = useState<ConversationPermission>(() => readStoredPermission(activeId, fallbackPermission))

  useEffect(() => {
    let active = true
    if (typeof fetchBotRosterFromServer === 'function') {
      void fetchBotRosterFromServer().then(next => {
        if (active && next.length > 0) setRoster(next)
      }).catch(() => undefined)
    }
    return () => { active = false }
  }, [])

  const currentBot = roster.find(item => item.id === activeId) ?? roster[0]
  const availablePermissions = agentOptions?.permission_modes?.length
    ? PERMISSIONS.filter(item => agentOptions.permission_modes.includes(item.value))
    : PERMISSIONS.filter(item => CONVERSATION_PERMISSION_MODES.includes(item.value))

  function selectBot(bot: BotProfile) {
    try { setCurrentBotId(bot.id) } catch { /* ignore */ }
    setActiveId(bot.id)
    setPermission(readStoredPermission(bot.id, fallbackPermission))
    setEditing(false)
    onAgentOptionsChanged?.()
  }

  function updatePermission(next: ConversationPermission) {
    setPermission(next)
    writeStoredPermission(activeId, next)
    onAgentOptionsChanged?.()
  }

  return (
    <div className={styles.stack}>
      {currentBot && (
        <section className={styles.group} aria-label={text(locale, 'Assistant profile', '助手档案')}>
          <div className={styles.groupHeader}>
            <h3>{text(locale, 'Assistant profile', '助手档案')}</h3>
            <button type="button" className={styles.ghostButton} onClick={() => setEditing(value => !value)}>
              <Pencil size={13} />{editing ? text(locale, 'Done', '收起') : text(locale, 'Edit', '编辑')}
            </button>
          </div>
          <div className={styles.botList} role="group" aria-label={text(locale, 'Switch assistant', '切换助手')}>
            {roster.map(bot => (
              <button
                key={bot.id}
                type="button"
                className={styles.botChip}
                aria-pressed={bot.id === currentBot.id}
                onClick={() => selectBot(bot)}
              >
                <span className={styles.botAvatar}>
                  <Bot state="idle" shape={bot.shape} color={bot.color} size={32} animated={false} />
                </span>
                <span className={styles.botMeta}>
                  <strong>{bot.name}</strong>
                  {bot.role && <small>{bot.role}</small>}
                </span>
              </button>
            ))}
          </div>
          {editing && (
            <BotStudio
              key={currentBot.id}
              embedded
              profile={currentBot}
              state="idle"
              permission={permission}
              onClose={() => setEditing(false)}
              onSave={next => {
                const saved = saveBotProfile(next)
                setRoster(readBotRoster())
                setActiveId(saved.id)
                if (typeof saveBotProfileToServer === 'function') {
                  void saveBotProfileToServer(saved).catch(() => undefined)
                }
                return true
              }}
            />
          )}
        </section>
      )}

      <section className={styles.rowSection} aria-label={text(locale, 'Default permission', '默认权限')}>
        <h3>{text(locale, 'Default permission', '默认权限')}</h3>
        <div className={styles.segmented} role="group" aria-label={text(locale, 'Default permission', '默认权限')}>
          {availablePermissions.map(option => (
            <button
              key={option.value}
              type="button"
              aria-pressed={permission === option.value}
              onClick={() => updatePermission(option.value)}
            >
              {text(locale, option.en, option.zh)}
            </button>
          ))}
        </div>
      </section>

      <section className={styles.group} aria-label={text(locale, 'Model accounts', '模型账号')}>
        <div className={styles.groupHeader}>
          <h3>{text(locale, 'Model accounts', '模型账号')}</h3>
        </div>
        <ModelConnections embedded options={agentOptions} onClose={onClose} onChanged={() => onAgentOptionsChanged?.()} />
      </section>
    </div>
  )
}

function SystemRecordingSection({ locale, showToast, debug }: {
  locale: Locale
  showToast: (message: string, kind?: ToastKind) => void
  debug: boolean
}) {
  const [view, setView] = useState<'record' | 'history'>('record')
  const [status, setStatus] = useState<RecordingStatusResponse | null>(null)
  const [statusError, setStatusError] = useState<string | null>(null)

  const refreshStatus = useCallback(async () => {
    try {
      const next = await api.fetchRecordingStatus()
      setStatus(next)
      setStatusError(null)
    } catch (cause: unknown) {
      setStatusError(cause instanceof Error ? cause.message : String(cause))
    }
  }, [])

  useEffect(() => {
    let active = true
    let timer: ReturnType<typeof setTimeout> | undefined
    const poll = async () => {
      await refreshStatus()
      if (active) timer = setTimeout(() => void poll(), RECORDING_STATUS_POLL_MS)
    }
    void poll()
    return () => { active = false; if (timer) clearTimeout(timer) }
  }, [refreshStatus])

  return (
    <Suspense fallback={<p className={styles.help} role="status">{text(locale, 'Loading…', '加载中…')}</p>}>
      <RecordingPanel
        embedded
        showDiagnostics={debug}
        locale={locale}
        status={status}
        statusError={statusError}
        refreshStatus={refreshStatus}
        showToast={showToast}
        view={view}
        onViewChange={setView}
      />
    </Suspense>
  )
}

type LogFilter = 'all' | 'alert' | 'task' | 'nav'

function formatLogClock(tsSec: number): string {
  const date = new Date(tsSec * 1000)
  const hh = String(date.getHours()).padStart(2, '0')
  const mm = String(date.getMinutes()).padStart(2, '0')
  const ss = String(date.getSeconds()).padStart(2, '0')
  return `${hh}:${mm}:${ss}`
}

function logCategoryLabel(category: api.RuntimeLogCategory, locale: Locale): string {
  if (category === 'nav') return text(locale, 'Nav', '导航')
  if (category === 'task') return text(locale, 'Task', '任务')
  if (category === 'mode') return text(locale, 'Mode', '模式')
  if (category === 'safety') return text(locale, 'Safety', '安全')
  if (category === 'asset') return text(locale, 'Map', '地图')
  return text(locale, 'System', '系统')
}

function RuntimeLogSection({ locale, showToast }: {
  locale: Locale
  showToast: (message: string, kind?: ToastKind) => void
}) {
  const [entries, setEntries] = useState<api.RuntimeLogEntry[]>([])
  const [filter, setFilter] = useState<LogFilter>('all')
  const [loading, setLoading] = useState(true)
  const [error, setError] = useState<string | null>(null)

  const refresh = useCallback(async () => {
    setLoading(true)
    try {
      const res = await api.fetchRuntimeLogs({ limit: 150 })
      setEntries(res.entries)
      setError(null)
    } catch (cause: unknown) {
      setError(cause instanceof Error ? cause.message : String(cause))
    } finally {
      setLoading(false)
    }
  }, [])

  useEffect(() => {
    void refresh()
  }, [refresh])

  const filtered = entries.filter(item => {
    if (filter === 'alert') return item.level === 'error' || item.level === 'warn'
    if (filter === 'task') return item.category === 'task'
    if (filter === 'nav') return item.category === 'nav' || item.category === 'mode'
    return true
  })

  const handleClear = async () => {
    try {
      await api.clearRuntimeLogs()
      setEntries([])
      showToast(text(locale, 'Logs cleared', '日志已清空'), 'info')
    } catch {
      showToast(text(locale, 'Failed to clear logs', '清空日志失败'), 'error')
    }
  }

  return (
    <div className={styles.logSection}>
      <div className={styles.logToolbar}>
        <div className={styles.logFilters} role="tablist" aria-label={text(locale, 'Log filter', '日志筛选')}>
          {([
            { id: 'all', zh: '全部', en: 'All' },
            { id: 'alert', zh: '异常', en: 'Alerts' },
            { id: 'task', zh: '任务', en: 'Tasks' },
            { id: 'nav', zh: '导航', en: 'Nav' },
          ] as const).map(item => (
            <button
              key={item.id}
              type="button"
              role="tab"
              aria-selected={filter === item.id}
              className={styles.logFilterBtn}
              onClick={() => setFilter(item.id)}
            >
              {text(locale, item.en, item.zh)}
            </button>
          ))}
        </div>
        <div className={styles.logActions}>
          <button
            type="button"
            className={styles.ghostButton}
            disabled={loading}
            aria-label={text(locale, 'Refresh logs', '刷新日志')}
            onClick={() => void refresh()}
          >
            <RefreshCw size={13} className={loading ? styles.spin : undefined} />
          </button>
          <a className={styles.ghostButton} href={api.runtimeLogsExportUrl()} download>
            <Download size={13} />{text(locale, 'Export', '导出')}
          </a>
          <button
            type="button"
            className={styles.ghostButton}
            disabled={entries.length === 0}
            onClick={() => void handleClear()}
          >
            <Trash2 size={13} />{text(locale, 'Clear', '清空')}
          </button>
        </div>
      </div>

      {error && <p className={styles.error} role="alert">{text(locale, 'Failed to load logs', '日志读取失败')}</p>}

      {filtered.length > 0 ? (
        <ul className={styles.logList} aria-label={text(locale, 'Runtime logs', '运行日志列表')}>
          {filtered.map(item => (
            <li key={item.id} className={styles.logRow} data-level={item.level}>
              <span className={styles.logDot} data-level={item.level} aria-hidden="true" />
              <time className={styles.logTime}>{formatLogClock(item.ts)}</time>
              <span className={styles.logTag}>{logCategoryLabel(item.category, locale)}</span>
              <span className={styles.logMsg}>{item.message}</span>
            </li>
          ))}
        </ul>
      ) : (
        <p className={styles.help} role="status">
          {loading ? text(locale, 'Loading…', '加载中…') : text(locale, 'No logs', '暂无日志')}
        </p>
      )}
    </div>
  )
}

function SystemSettings({ locale, sseState, localNowS, showToast, debug, onOpenDebugTool, initialLogsOpen = false, openNonce = 0 }: {
  locale: Locale
  sseState: SSEState
  localNowS: number
  showToast: (message: string, kind?: ToastKind) => void
  debug: boolean
  onOpenDebugTool: (tool: DebugTool) => void
  initialLogsOpen?: boolean
  openNonce?: number
}) {
  const [snapshot, setSnapshot] = useState<{ data: HealthResponse; receivedAt: Date } | null>(null)
  const [error, setError] = useState<string | null>(null)
  const [loading, setLoading] = useState(true)
  const [revision, setRevision] = useState(0)
  const [recordingOpen, setRecordingOpen] = useState(false)
  const logsKey = `${openNonce ?? 0}:${initialLogsOpen}`
  const [logsOverride, setLogsOverride] = useState<{ key: string; open: boolean } | null>(null)
  const logsOpen = logsOverride?.key === logsKey ? logsOverride.open : initialLogsOpen
  const logsDetailsRef = useRef<HTMLDetailsElement>(null)

  useEffect(() => {
    if (initialLogsOpen) {
      requestAnimationFrame(() => logsDetailsRef.current?.scrollIntoView({ behavior: 'smooth', block: 'nearest' }))
    }
  }, [initialLogsOpen, openNonce])

  useEffect(() => {
    let active = true
    api.fetchHealth().then(data => {
      if (active) setSnapshot({ data, receivedAt: new Date() })
    }).catch((reason: unknown) => {
      if (active) setError(reason instanceof Error ? reason.message : String(reason))
    }).finally(() => {
      if (active) setLoading(false)
    })
    return () => { active = false }
  }, [revision])

  const rawModules = Object.entries(snapshot?.data.modules ?? {})
  const modules = summarizeModules(rawModules, locale, debug)
  const okCount = modules.filter(item => item.status === 'ok').length
  const issues = snapshot?.data.issues?.filter(issue => issue.active) ?? []
  const advisories = snapshot?.data.advisories?.filter(advisory => advisory.active) ?? []

  return <div className={styles.stack}>
    <section className={styles.group}>
      <div className={styles.sectionHeading}>
        <h3>{text(locale, 'Status', '运行状态')}</h3>
        <button type="button" className={styles.iconButton} disabled={loading}
          aria-label={text(locale, 'Refresh status', '刷新状态')} onClick={() => {
            setError(null); setLoading(true); setRevision(value => value + 1)
          }}><RefreshCw size={15} className={loading ? styles.spin : undefined} /></button>
      </div>
      {error && <p className={styles.error} role="alert">{text(locale, 'Status unavailable', '状态读取失败')}{debug ? `：${error}` : ''}</p>}
      {snapshot ? <>
        <div className={styles.healthSummary}>
          <span><strong>{okCount}</strong>{text(locale, ' healthy', ' 正常')}</span>
          <span><strong>{issues.length}</strong>{text(locale, ' issues', ' 异常')}</span>
          <span><strong>{advisories.length}</strong>{text(locale, ' notices', ' 提示')}</span>
          <span className={styles.timestamp}>
            {snapshot.receivedAt.toLocaleTimeString(locale === 'zh' ? 'zh-CN' : 'en-US', { hour12: false })}
          </span>
        </div>
        {modules.length > 0 ? <ul className={styles.moduleList} aria-label={text(locale, 'Module status', '模块状态')}>
          {modules.map(item => <li key={item.id}>
            <span className={styles.moduleName}>{item.label}</span>
            <span className={item.status === 'ok' ? styles.moduleOk : styles.moduleIssue}>
              {item.status === 'ok' ? <CheckCircle2 size={14} /> : <CircleAlert size={14} />}
              {item.status === 'ok' ? text(locale, 'Healthy', '正常') : text(locale, 'Attention', '异常')}
            </span>
          </li>)}
        </ul> : <p className={styles.help}>{text(locale, 'No module status reported.', '暂无模块状态。')}</p>}
        {issues.length > 0 && <ul className={styles.moduleList} aria-label={text(locale, 'Active issues', '活动异常')}>
          {issues.map(issue => <li key={`${issue.code}-${issue.source}`}>
            <span className={styles.moduleName}>
              {debug && <code>{issue.code}</code>}
              <span>{issue.message || text(locale, 'System issue', '运行异常')}</span>
            </span>
            <span className={issue.impact === 'motion_blocking' || issue.impact === 'motion_hold' || issue.impact === 'motion_degrading' ? styles.moduleIssue : styles.moduleOk}>
              {issue.impact === 'motion_blocking' ? text(locale, 'Motion blocked', '运动受限')
                : issue.impact === 'motion_hold' ? text(locale, 'Motion held', '保持停止')
                  : issue.impact === 'motion_degrading' ? text(locale, 'Degraded', '性能下降')
                    : text(locale, 'Notice', '提示')}
            </span>
          </li>)}
        </ul>}
        {advisories.length > 0 && <ul className={styles.moduleList} aria-label={text(locale, 'Notices', '系统提示')}>
          {advisories.map(advisory => <li key={`${advisory.code}-${advisory.source}`}>
            <span className={styles.moduleName}>
              {debug && <code>{advisory.code}</code>}
              <span>{advisory.message || text(locale, 'System notice', '状态提示')}</span>
            </span>
            <span className={styles.moduleOk}>{text(locale, 'Notice', '提示')}</span>
          </li>)}
        </ul>}
      </> : loading && <p className={styles.help} role="status">{text(locale, 'Reading status…', '读取状态中…')}</p>}
    </section>

    <details ref={logsDetailsRef} className={styles.systemDisclosure} open={logsOpen} onToggle={event => setLogsOverride({ key: logsKey, open: event.currentTarget.open })}>
      <summary>
        <span>{text(locale, 'Runtime logs', '运行日志')}</span>
        <ChevronDown size={15} />
      </summary>
      <div className={styles.disclosureBody}>
        {logsOpen && <RuntimeLogSection locale={locale} showToast={showToast} />}
      </div>
    </details>

    <div className={styles.downloadRow}>
      <h3>{text(locale, 'Diagnostic pack', '诊断资料')}</h3>
      <a className={styles.actionButton} href="/api/v1/diagnostic_pack" download>
        <Download size={15} />{text(locale, 'Download', '下载诊断包')}
      </a>
    </div>

    <details className={styles.systemDisclosure} open={recordingOpen} onToggle={event => setRecordingOpen(event.currentTarget.open)}>
      <summary>
        <span>{text(locale, 'Data recording', '数据记录')}</span>
        <ChevronDown size={15} />
      </summary>
      <div className={styles.disclosureBody}>
        {recordingOpen && <SystemRecordingSection locale={locale} showToast={showToast} debug={debug} />}
      </div>
    </details>

    <details className={styles.systemDisclosure}>
      <summary>
        <span>{text(locale, 'Advanced diagnostics', '高级诊断')}</span>
        <ChevronDown size={15} />
      </summary>
      <div className={styles.disclosureBody}>
        <section className={styles.localizationDiagnostics} aria-label={text(locale, 'Localization details', '定位详情')}>
          <Suspense fallback={<p className={styles.help} role="status">{text(locale, 'Loading…', '加载中…')}</p>}>
            <SlamStatusPanel sseState={sseState} showToast={showToast} locale={locale} debug={debug} />
            <LocalizationCard sseState={sseState} localNowS={localNowS} locale={locale} embedded debug={debug} />
          </Suspense>
        </section>
        {debug && (
          <section className={styles.debugTools} aria-label={text(locale, 'Engineering tools', '工程工具')}>
            <h4>{text(locale, 'Engineering tools', '工程工具')}</h4>
            <div className={styles.diagnosticList}>
              {DEBUG_TOOLS.map(({ value, icon: Icon, en, zh }) => (
                <button key={value} type="button" onClick={() => onOpenDebugTool(value)}>
                  <Icon size={17} />
                  <span><strong>{text(locale, en, zh)}</strong></span>
                  <ChevronRight size={15} />
                </button>
              ))}
            </div>
          </section>
        )}
      </div>
    </details>
  </div>
}

export function SettingsMenu({
  open,
  onClose,
  theme,
  resolvedTheme,
  onThemeChange,
  locale,
  onLocaleChange,
  sseState,
  localNowS,
  showToast,
  agentOptions,
  onAgentOptionsChanged,
  initialSection = 'general',
  initialLogsOpen = false,
  openNonce = 0,
}: SettingsMenuProps) {
  const panel = useRef<HTMLElement>(null)
  const pointerDownOnBackdropRef = useRef(false)
  const openKey = `${open}:${openNonce}:${initialSection}`
  const [sectionOverride, setSectionOverride] = useState<{ key: string; value: SettingsSection } | null>(null)
  const [debugToolOverride, setDebugToolOverride] = useState<{ key: string; value: DebugTool | null } | null>(null)
  const section = sectionOverride?.key === openKey ? sectionOverride.value : initialSection
  const debugTool = debugToolOverride?.key === openKey ? debugToolOverride.value : null
  const debugMode = isDebugMode()

  useEffect(() => {
    if (!open) return
    pointerDownOnBackdropRef.current = false
    const previousFocus = document.activeElement as HTMLElement | null
    panel.current?.focus({ preventScroll: true })
    const onKey = (event: KeyboardEvent) => {
      if (event.key === 'Escape') {
        if (event.defaultPrevented || event.isComposing) return
        event.preventDefault()
        onClose()
        return
      }
      if (event.key !== 'Tab') return
      const controls = [...(panel.current?.querySelectorAll<HTMLElement>('button:not(:disabled), a[href], input:not(:disabled), select:not(:disabled), textarea:not(:disabled), summary') ?? [])]
        .filter(control => control.getClientRects().length > 0
          && !control.matches('details:not([open]) > :not(summary), details:not([open]) > :not(summary) *'))
      if (!controls.length) return
      const firstControl = controls[0], lastControl = controls[controls.length - 1]
      if (event.shiftKey && (document.activeElement === firstControl || document.activeElement === panel.current)) {
        event.preventDefault(); lastControl.focus()
      } else if (!event.shiftKey && document.activeElement === lastControl) {
        event.preventDefault(); firstControl.focus()
      }
    }
    document.addEventListener('keydown', onKey)
    return () => { document.removeEventListener('keydown', onKey); previousFocus?.focus() }
  }, [open, onClose])

  useEffect(() => {
    if (open && section === 'system' && debugTool) {
      panel.current?.querySelector<HTMLButtonElement>('[data-diagnostic-focus]')?.focus()
    }
  }, [open, section, debugTool])

  if (!open) return null

  const activeDebugTool = debugMode && section === 'system' ? DEBUG_TOOLS.find(item => item.value === debugTool) ?? null : null
  const categories = [
    { value: 'general' as const, icon: Palette, en: 'General', zh: '通用' },
    { value: 'assistant' as const, icon: BotIcon, en: 'Assistant', zh: '助手' },
    { value: 'devices' as const, icon: Cpu, en: 'Devices', zh: '设备' },
    { value: 'system' as const, icon: Activity, en: 'System', zh: '系统' },
  ]

  return createPortal(<div
    className={styles.backdrop}
    onPointerDown={event => {
      pointerDownOnBackdropRef.current = event.target === event.currentTarget
    }}
    onClick={event => {
      const startedOnBackdrop = pointerDownOnBackdropRef.current
      pointerDownOnBackdropRef.current = false
      if (startedOnBackdrop && event.target === event.currentTarget) onClose()
    }}
  >
    <aside ref={panel} tabIndex={-1} className={`${styles.panel} ${activeDebugTool ? styles.expandedPanel : ''}`} role="dialog" aria-modal="true"
      aria-label={text(locale, 'Settings', '设置')} onClick={event => event.stopPropagation()}>
      <header className={styles.header}>
        <h2>{text(locale, 'Settings', '设置')}</h2>
        <nav className={styles.categories} aria-label={text(locale, 'Settings categories', '设置分类')}>
          {categories.map(({ value, icon: Icon, en, zh }) => (
            <button key={value} type="button"
              aria-current={section === value ? 'page' : undefined}
              onClick={() => {
                setSectionOverride({ key: openKey, value })
                setDebugToolOverride({ key: openKey, value: null })
              }}>
              <Icon size={16} />{text(locale, en, zh)}
            </button>
          ))}
        </nav>
        <button type="button" className={styles.iconButton} aria-label={text(locale, 'Close settings', '关闭设置')} onClick={onClose}><X size={18} /></button>
      </header>
      <div className={styles.body}>
        <div className={`${styles.content} ${activeDebugTool ? styles.diagnosticContent : ''}`}>
          {section === 'general' && <>
            <div className={styles.sectionHeading}>
              <h3>{text(locale, 'Theme', '主题')}</h3>
              {theme === 'system' && (
                <span className={styles.currentTheme}>
                  {resolvedTheme === 'dark' ? text(locale, 'Using dark', '当前为深色') : text(locale, 'Using light', '当前为浅色')}
                </span>
              )}
            </div>
            <div className={styles.themeOptions} role="group" aria-label={text(locale, 'Theme', '主题')}>{THEMES.map(option => (
              <button key={option.value} type="button"
                className={styles.themeOption} aria-pressed={theme === option.value}
                onClick={() => onThemeChange(option.value)}>
                <ThemePreview theme={option.value} />
                <span className={styles.themeLabel}>
                  {text(locale, option.en, option.zh)}
                  <span className={styles.selectedMark} aria-hidden="true"><Check size={12} strokeWidth={2.5} /></span>
                </span>
              </button>
            ))}</div>
            <section className={styles.languageSection}>
              <h3><Languages size={17} aria-hidden="true" />{text(locale, 'Language', '语言')}</h3>
              <div className={styles.segmented} role="group" aria-label={text(locale, 'Language', '语言')}>
                <button type="button" aria-pressed={locale === 'zh'} onClick={() => onLocaleChange('zh')}>中文</button>
                <button type="button" aria-pressed={locale === 'en'} onClick={() => onLocaleChange('en')}>English</button>
              </div>
            </section>
            <div className={styles.resetRow}>
              <div>
                <h3><PanelsTopLeft size={17} aria-hidden="true" />{text(locale, 'Layout', '界面布局')}</h3>
                <p>{text(locale, 'Reset floating panels to their original size and position, then reload.', '恢复浮窗的默认大小和位置，页面将刷新。')}</p>
              </div>
              <button type="button" className={styles.actionButton} onClick={resetAllLayouts}>
                <RefreshCw size={14} />{text(locale, 'Reset', '恢复默认')}
              </button>
            </div>
          </>}

          {section === 'assistant' && (
            <AssistantSettings
              locale={locale}
              agentOptions={agentOptions}
              onClose={onClose}
              onAgentOptionsChanged={onAgentOptionsChanged}
            />
          )}

          {section === 'devices' && (
            <Suspense fallback={<p className={styles.help} role="status">{text(locale, 'Loading…', '加载中…')}</p>}>
              <SensorSettings locale={locale} onOpen={onClose} />
            </Suspense>
          )}

          {section === 'system' && (activeDebugTool ? <>
            <div className={styles.diagnosticToolbar}>
              <button type="button" className={styles.actionButton} data-diagnostic-focus onClick={() => setDebugToolOverride({ key: openKey, value: null })}>
                <ArrowLeft size={15} />{text(locale, 'Back', '返回')}
              </button>
              <h3>{text(locale, activeDebugTool.en, activeDebugTool.zh)}</h3>
            </div>
            <div className={styles.diagnosticView}>
              <Suspense fallback={<p className={styles.help} role="status">{text(locale, 'Loading…', '加载中…')}</p>}>
                {activeDebugTool.value === 'dataflow' && <RuntimeDataflowView sseState={sseState} />}
                {activeDebugTool.value === 'planner' && <PlannerTuning showToast={showToast} />}
              </Suspense>
            </div>
          </> : (
            <SystemSettings
              locale={locale}
              sseState={sseState}
              localNowS={localNowS}
              showToast={showToast}
              debug={debugMode}
              onOpenDebugTool={tool => setDebugToolOverride({ key: openKey, value: tool })}
              initialLogsOpen={initialLogsOpen}
              openNonce={openNonce}
            />
          ))}
        </div>
      </div>
    </aside>
  </div>, document.body)
}
