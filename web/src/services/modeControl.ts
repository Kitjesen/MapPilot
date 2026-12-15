import { dashboardFetch } from './observationMode.ts'
import { invalidateCoalesced } from './api.ts'
import type { LocalizationInitialPose } from './localizationInitialPose.ts'
import { text, type Locale } from '../i18n.ts'
import type { ControlOwnerKind, ControlStateSnapshot, SSEState } from '../types/index.ts'

export type RuntimeMode = 'teleop' | 'teleop_avoid' | 'map' | 'nav' | 'explore'

export const RUNTIME_MODES: readonly RuntimeMode[] = [
  'teleop',
  'teleop_avoid',
  'map',
  'nav',
  'explore',
]

export interface ModeMapIdentity {
  map_id: string
  content_epoch: number
  frame_id: string
}

export interface ModeSnapshot {
  available?: boolean
  mode: RuntimeMode
  session_mode: 'idle' | 'mapping' | 'navigating' | 'exploring'
  control_mode: 'teleop' | 'teleop_avoid' | 'autonomy'
  slam_mode: string
  profile: string
  env: 'real' | 'sim'
  active_map: string | null
  map_name: string | null
  map_identity?: ModeMapIdentity | null
  teleop_avoid: boolean
  explore_route: 'live' | 'map' | null
  map_save_allowed: boolean
  session_id: string
  switching: boolean
  target_mode: RuntimeMode | null
  relocalization_pending?: boolean
  last_error: string | null
  updated_at: number
  available_modes: RuntimeMode[]
  control_state?: ControlStateSnapshot | null
}

export function modeDisplayLabel(mode: RuntimeMode, locale: Locale): string {
  switch (mode) {
    case 'teleop':
      return text(locale, 'Teleop', '纯遥控')
    case 'teleop_avoid':
      return text(locale, 'Avoid', '避障遥控')
    case 'map':
      return text(locale, 'Map', '建图')
    case 'nav':
      return text(locale, 'Nav', '导航')
    case 'explore':
      return text(locale, 'Explore', '探索')
  }
}

export interface ResolvedControlState {
  owner: ControlOwnerKind
  delegated: boolean | null
  awaitCenterUnlock: boolean
  delegationDegraded: boolean
  yunzhuoAvailable: boolean | null
  mode: string | null
}

export interface ControlOwnerBadge {
  owner: Exclude<ControlOwnerKind, 'idle'>
  label: string
}

const VALID_CONTROL_OWNERS = new Set<ControlOwnerKind>([
  'estop',
  'yunzhuo_direct',
  'yunzhuo_avoid',
  'web_teleop',
  'autonomy',
  'idle',
])

export function parseControlState(raw: ControlStateSnapshot | null | undefined): ResolvedControlState | null {
  if (!raw || typeof raw !== 'object') return null
  const rawOwner = raw.owner ?? raw.effective_owner
  const owner: ControlOwnerKind = typeof rawOwner === 'string' && VALID_CONTROL_OWNERS.has(rawOwner as ControlOwnerKind)
    ? rawOwner as ControlOwnerKind
    : 'idle'
  const yz = raw.yunzhuo && typeof raw.yunzhuo === 'object' ? raw.yunzhuo : null
  const delegated = typeof yz?.delegated === 'boolean'
    ? yz.delegated
    : typeof raw.delegated === 'boolean'
      ? raw.delegated
      : null
  const awaitCenterUnlock = raw.await_center_unlock === true || yz?.await_center_unlock === true
  const yunzhuoAvailable = typeof yz?.available === 'boolean' ? yz.available : null
  const delegationDegraded = raw.delegation_degraded === true
  const mode = typeof raw.mode === 'string' && raw.mode.trim() ? raw.mode.trim().toLowerCase() : null
  return { owner, delegated, awaitCenterUnlock, delegationDegraded, yunzhuoAvailable, mode }
}

/** Pick the freshest control_state across live robot_status and /api/v1/mode snapshots. */
export function resolveControlState(
  sseState: Pick<SSEState, 'robotStatus' | 'mode' | 'stateSnapshot'>,
  modeSnapshot?: ModeSnapshot | null,
): ResolvedControlState | null {
  const candidates: Array<{ state: ControlStateSnapshot; ts: number | null }> = []
  const push = (state: ControlStateSnapshot | null | undefined, ts?: number | null) => {
    if (!state || typeof state !== 'object') return
    candidates.push({ state, ts: typeof ts === 'number' && Number.isFinite(ts) ? ts : null })
  }
  push(sseState.robotStatus?.control_state, sseState.robotStatus?.ts)
  push(modeSnapshot?.control_state, modeSnapshot?.updated_at)
  push(sseState.mode?.control_state, sseState.mode?.updated_at)
  const snapRaw = (sseState.stateSnapshot as { control_state?: ControlStateSnapshot | null } | null)?.control_state
  push(snapRaw, sseState.stateSnapshot?.ts)

  let chosen: { state: ControlStateSnapshot; ts: number | null } | null = null
  for (const candidate of candidates) {
    if (!chosen) {
      chosen = candidate
    } else if (chosen.ts !== null && candidate.ts !== null && candidate.ts > chosen.ts) {
      chosen = candidate
    }
  }
  return parseControlState(chosen?.state)
}

export function controlOwnerBadge(owner: ControlOwnerKind | null | undefined, locale: Locale): ControlOwnerBadge | null {
  switch (owner) {
    case 'estop':
      return { owner, label: text(locale, 'E-Stop', '急停锁定') }
    case 'yunzhuo_direct':
      return { owner, label: text(locale, 'RC Direct', '遥控直控') }
    case 'yunzhuo_avoid':
      return { owner, label: text(locale, 'RC Avoid', '遥控避障') }
    case 'web_teleop':
      return { owner, label: text(locale, 'Web Teleop', '网页手控') }
    case 'autonomy':
      return { owner, label: text(locale, 'Autonomy', '自主运行') }
    default:
      return null
  }
}

export interface ModeSwitchRequest {
  mode: RuntimeMode
  map_name?: string | null
  initial_pose?: LocalizationInitialPose | number[] | null
  teleop_avoid?: boolean
  reset_map?: boolean
  allow_mapless?: boolean
  reason?: string
}

export class ModeControlError extends Error {
  readonly status: number
  readonly code: string
  constructor(message: string, status: number, code = 'mode_switch_failed') {
    super(message)
    this.status = status
    this.code = code
  }
}

const WEB_OPERATOR_ID = 'web-dashboard'

const MODE_ERROR_LABELS: Record<string, string> = {
  nav_commands_unavailable: '控制未连接',
  mode_switch_in_progress: '模式切换中',
  control_lease: '控制权被占用',
  estop_latched: '急停已触发',
  map_name_required: '请先选择地图',
  map_name_not_allowed: '参数无效',
  invalid_mode: '模式无效',
  mode_required: '模式无效',
  invalid_json: '请求无效',
  invalid_body: '请求无效',
  invalid_initial_pose: '初始位姿无效',
  initial_pose_requires_map: '请先选择地图',
  invalid_teleop_avoid: '参数无效',
  conflicting_teleop_avoid: '参数冲突',
  map_save_in_progress: '正在保存地图',
  map_save_status_unavailable: '状态检查失败',
  recording_in_progress: '正在录制数据',
  recording_status_invalid: '状态检查失败',
  recording_status_unavailable: '状态检查失败',
  motion_stop_failed: '停车未确认',
  map_stage_mismatch: '地图加载失败',
  invalid_map_artifact: '地图文件无效',
  nav_configure_mode_failed: '导航切换失败',
  nav_configure_mode_rejected: '导航拒绝切换',
  explore_configure_route_failed: '探索切换失败',
  explore_configure_route_rejected: '探索拒绝切换',
  relocalization_timeout: '定位超时',
  relocalization_failed: '定位失败',
  relocalization_ambiguous: '定位不唯一',
  relocalization_cancelled: '定位已取消',
  relocalization_hold_release_failed: '定位待确认',
  relocalization_hold_release_rejected: '定位待确认',
  mode_switch_failed: '切换失败',
}

export function formatModeControlError(code?: string | null, rawMessage?: string | null): string {
  const key = (code ?? '').trim()
  if (key && key in MODE_ERROR_LABELS) return MODE_ERROR_LABELS[key]
  if (key.startsWith('mapctl_')) return '地图加载失败'
  if (key.startsWith('slamctl_')) return '定位切换失败'
  const raw = (rawMessage ?? '').trim()
  if (raw) {
    if (raw in MODE_ERROR_LABELS) return MODE_ERROR_LABELS[raw]
    const prefix = raw.split(':', 1)[0]?.trim() ?? ''
    if (prefix && prefix in MODE_ERROR_LABELS) return MODE_ERROR_LABELS[prefix]
    if (/native navigation command client/i.test(raw)) return '控制未连接'
    if (/savemap/i.test(raw)) return '正在保存地图'
    if (/recording/i.test(raw)) return '正在录制数据'
    if (/zero-speed stop/i.test(raw)) return '停车未确认'
    if (/\bmapd\b/i.test(raw)) return '地图加载失败'
    if (/\bslamd\b/i.test(raw)) return '定位切换失败'
    if (/\bnavd\b/i.test(raw)) return '导航切换失败'
    if (/explore/i.test(raw)) return '探索切换失败'
  }
  return '切换失败'
}

async function modeFetch<T>(path: string, body?: object): Promise<T> {
  const response = await dashboardFetch(`/api/v1/mode${path}`, {
    method: body ? 'POST' : 'GET',
    headers: body ? { 'Content-Type': 'application/json', 'X-Operator-Id': WEB_OPERATOR_ID } : undefined,
    body: body ? JSON.stringify(body) : undefined,
    signal: AbortSignal.timeout(body ? 95_000 : 15_000),
  })
  let result: Record<string, unknown> = {}
  try {
    result = await response.json() as Record<string, unknown>
  } catch {
    // Non-JSON error bodies still produce a typed ModeControlError below.
  }
  if (!response.ok) {
    const code = typeof result.error === 'string' && result.error
      ? result.error
      : 'mode_switch_failed'
    const rawMessage = typeof result.message === 'string' ? result.message : ''
    throw new ModeControlError(formatModeControlError(code, rawMessage), response.status, code)
  }
  return result as T
}

export const fetchModeStatus = () => modeFetch<ModeSnapshot>('')

export const submitModeSwitch = async (request: ModeSwitchRequest) => {
  invalidateCoalesced('mapList', 'bootstrap')
  try {
    return await modeFetch<ModeSnapshot & { ok: boolean }>('/switch', request)
  } finally {
    invalidateCoalesced('mapList', 'bootstrap')
  }
}

export const submitModeStop = async (reason = 'operator_stop') => {
  invalidateCoalesced('mapList', 'bootstrap')
  try {
    return await modeFetch<ModeSnapshot & { ok: boolean }>('/stop', { reason })
  } finally {
    invalidateCoalesced('mapList', 'bootstrap')
  }
}
