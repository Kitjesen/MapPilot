import type {
  InspectionTaskStatusResponse,
  MapLifecycleResponse,
  PlanPreviewResponse,
} from '../../types'
import { operatorReasonMessage } from '../../services/navigationStatus.ts'

export interface SceneLayers {
  grid: boolean
  cloud: boolean
  structuralMesh: boolean
  splatScene: boolean
  trail: boolean
  path: boolean
  goal: boolean
  robot: boolean
  elevation: boolean
  nativeTraversability: boolean
  localPlanner: boolean
  semanticObjects: boolean
}

export const TRAIL_MAX = 300
export const GOAL_SPEED_OPTIONS = [0.2, 0.25, 0.4, 0.5, 0.6, 0.8, 1.0]
export const GOAL_SPEED_PRESETS = [
  { id: 'gentle', label: '稳健', speed: 0.4 },
  { id: 'standard', label: '标准', speed: null },
  { id: 'fast', label: '快速', speed: 1.0 },
] as const
export const GOAL_RADIUS_OPTIONS = [0.25, 0.45, 0.8]

export type NavigationSelectionMode = 'browse' | 'single' | 'route'
export type WorkbenchZoneState = 'occupied' | 'free'

export function routeTaskStateLabel(status: InspectionTaskStatusResponse | null): string {
  if (!status) return '等待任务状态'
  const labels: Record<string, string> = {
    ACCEPTED: '等待执行确认',
    PLANNING: '路线规划中',
    EXECUTING: '路线执行中',
    RUNNING: '路线执行中',
    SETTLING: '到位稳定中',
    DWELLING: '点位停留中',
    ACTION_PENDING: '点位动作中',
    WAITING_NEXT_LOOP: '等待下一轮',
    RECOVERING: '路线恢复中',
    PAUSED: '路线已暂停',
    SUCCESS: '路线已完成',
    SUCCEEDED: '路线已完成',
    COMPLETED: '路线已完成',
    FAILED: '路线执行失败',
    CANCELLED: '路线已取消',
  }
  return labels[status.current_state] ?? (status.current_state || '状态未知')
}

export function formatPlanSummary(preview: PlanPreviewResponse | null | undefined): string {
  if (!preview) return ''
  return [
    preview.planner ? `规划器=${preview.planner}` : null,
    `路径点=${preview.count}`,
  ].filter((v): v is string => Boolean(v)).join(' | ')
}

export function formatMapLifecycleSummary(r: MapLifecycleResponse): string {
  const status = r.ok || r.success ? '成功' : '失败'
  const name = r.name ?? r.map_id ?? r.active ?? ''
  const message = typeof r.message === 'string' && r.message.trim() ? r.message.trim() : ''
  const ready = r.activation_ready === true ? '可激活' : r.activation_ready === false ? '产物未就绪' : ''
  return [status, name, ready, message].filter(Boolean).join(' | ')
}

export function parseWorkbenchBounds(text: string): Record<string, unknown> {
  const raw = text.trim()
  if (!raw) throw new Error('边界 JSON 为空')
  const value = JSON.parse(raw) as unknown
  if (!value || typeof value !== 'object' || Array.isArray(value)) {
    throw new Error('边界必须是 JSON 对象')
  }
  return value as Record<string, unknown>
}

export function numericMetric(data: Record<string, unknown>, key: string): number | undefined {
  const value = data[key]
  if (typeof value === 'number' && Number.isFinite(value)) return value
  if (typeof value === 'string') {
    const parsed = Number(value)
    return Number.isFinite(parsed) ? parsed : undefined
  }
  return undefined
}

export function formatHz(value: number | undefined): string {
  return typeof value === 'number' && Number.isFinite(value) ? `${value.toFixed(1)} Hz` : '—'
}

export function formatCount(value: number | undefined): string {
  return typeof value === 'number' && Number.isFinite(value) ? Math.round(value).toLocaleString() : '—'
}

export function normalizeDisplayZero(value: number, digits: number): number {
  const threshold = 0.5 * 10 ** -digits
  return Math.abs(value) < threshold ? 0 : value
}

export function formatTelemetryValue(value: number, digits: number): string {
  return normalizeDisplayZero(value, digits).toFixed(digits)
}

export function normalizeGoalHeight(value: number | null | undefined): number | null {
  if (typeof value !== 'number' || !Number.isFinite(value)) return null
  return normalizeDisplayZero(value, 2)
}

export function shouldShowSavedMapForProduct(product: string | null | undefined): boolean {
  return product === 'nav'
    || product === 'tracking'
    || product === 'inspection'
    || product === 'explore'
}

export function formatPlanPreviewFailure(
  preview: PlanPreviewResponse | null | undefined,
  reasons: string[] = [],
  error?: string | null,
): string {
  const safety = formatPlanSummary(preview)
  const reason = reasons.slice(0, 3).map(item => operatorReasonMessage(item, 'zh')).join(' / ')
    || operatorReasonMessage(error || preview?.error || 'plan preview rejected', 'zh')
  return safety ? `${reason} (${safety})` : reason
}

export function showSceneDebugTools(): boolean {
  try {
    const params = new URLSearchParams(window.location.search)
    return params.has('debug_nav') || params.get('debug') === '1'
  } catch {
    return false
  }
}
