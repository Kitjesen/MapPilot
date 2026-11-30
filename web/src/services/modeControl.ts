import { dashboardFetch } from './observationMode.ts'
import type { LocalizationInitialPose } from './localizationInitialPose.ts'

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
  last_error: string | null
  updated_at: number
  available_modes: RuntimeMode[]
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
    signal: AbortSignal.timeout(body ? 65_000 : 15_000),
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

export const submitModeSwitch = (request: ModeSwitchRequest) =>
  modeFetch<ModeSnapshot & { ok: boolean }>('/switch', request)

export const submitModeStop = (reason = 'operator_stop') =>
  modeFetch<ModeSnapshot & { ok: boolean }>('/stop', { reason })
