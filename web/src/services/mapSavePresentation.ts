import { MapSaveError, type MapSaveOperationStatus, type MapSaveProcessingStep, type SaveMapResult } from './api.ts'
import type { MapInfo } from '../types/index.ts'
import { mapIsActivationReady } from './mapReadiness.ts'

export interface MapLibraryEntry {
  name: string
  map?: MapInfo
  operations: MapSaveOperationStatus[]
}

export function mapLibraryEntries(maps: MapInfo[], operations: MapSaveOperationStatus[]): MapLibraryEntry[] {
  const entries = new Map<string, MapLibraryEntry>(maps.map(map => [map.name, { name: map.name, map, operations: [] }]))
  for (const operation of [...operations].sort((a, b) => (b.created_at_ns ?? 0) - (a.created_at_ns ?? 0))) {
    const name = operation.map_id || operation.name || '未命名地图'
    const entry = entries.get(name) ?? { name, operations: [] }
    entry.operations.push(operation)
    entries.set(name, entry)
  }
  return [...entries.values()]
}

export function mapLibraryStatus(map?: MapInfo, operation?: MapSaveOperationStatus, unavailable = false) {
  if (unavailable) return { kind: 'attention', label: '保存状态待确认', detail: '暂时无法更新保存记录，请刷新后确认。' } as const
  if (operation && mapSaveStateLabel(operation.state) === '进行中') return {
    kind: 'busy', label: operation.cancel_requested ? '取消待确认'
      : operation.state === 'QUEUED' ? '等待处理'
      : operation.phase ? mapSavePhaseLabel(operation.phase) : '正在保存',
    detail: operation.source_saved ? '原始点云已保存，导航地图仍在处理。' : '正在保存建图数据。',
  } as const
  if (operation && operation.state !== 'SUCCEEDED') return {
    kind: 'attention', label: mapSaveStateLabel(operation.state),
    detail: map && mapIsActivationReady(map) ? '本次更新尚未完成，已有导航地图仍保留。'
      : operation.source_saved ? '原始点云已保存，导航地图尚未就绪。' : '地图尚未保存完成。',
  } as const
  if (map && mapIsActivationReady(map)) return {
    kind: 'ready', label: '地图就绪', detail: '导航数据齐全，使用前仍需完成定位。',
  } as const
  return {
    kind: 'attention', label: map ? '地图未就绪' : '仅有保存记录',
    detail: map ? '地图信息不完整，暂不能用于导航。' : '当前地图库中没有这张地图，可在记录中查看存档。',
  } as const
}

interface MapSaveStatusDetails {
  name: string
  detail: string
  phase?: string
  processing?: MapSaveOperationStatus['processing']
  location?: string
  summary?: string
}
export type MapSaveStatus = MapSaveStatusDetails & (
  | { state: 'saving' | 'saved' }
  | { state: 'failed'; operation?: SaveMapResult & { operation_id: string } }
  | { state: 'archived'; operation: SaveMapResult & { operation_id: string } }
  | { state: 'pending'; operation: SaveMapResult & { operation_id: string } }
)

export interface MapSavePipelineStep {
  id: 'capture' | 'optimize' | 'cleanup' | 'artifacts' | 'commit'
  label: string
  status: 'pending' | 'active' | 'done' | 'failed'
  note?: string
}

const SAVE_PIPELINE_DEFS: ReadonlyArray<Pick<MapSavePipelineStep, 'id' | 'label'>> = [
  { id: 'capture', label: '保存点云' },
  { id: 'optimize', label: '轨迹优化' },
  { id: 'cleanup', label: '清理动态点' },
  { id: 'artifacts', label: '生成导航图' },
  { id: 'commit', label: '校验落盘' },
]

function phaseStepIndex(phase?: string | null): number {
  switch (phase?.toUpperCase()) {
    case 'CAPTURE':
    case 'VALIDATE':
      return 0
    case 'OPTIMIZE_SOURCE':
      return 1
    case 'PROCESS_SOURCE':
      return 2
    case 'BUILD_ARTIFACTS':
      return 3
    case 'VERIFY':
    case 'COMMIT':
      return 4
    case 'DONE':
      return SAVE_PIPELINE_DEFS.length
    default:
      return 0
  }
}

export function mapSavePipelineSteps(status: MapSaveStatus): MapSavePipelineStep[] {
  const activeIndex = status.state === 'saved'
    ? SAVE_PIPELINE_DEFS.length
    : phaseStepIndex(status.phase)
  const { optimization, cleanup } = status.processing ?? {}
  return SAVE_PIPELINE_DEFS.map((def, index) => {
    let stepStatus: MapSavePipelineStep['status'] = 'pending'
    if (status.state === 'saved' || index < activeIndex) {
      stepStatus = 'done'
    } else if (index === activeIndex) {
      stepStatus = status.state === 'failed' ? 'failed' : 'active'
    }
    let note: string | undefined
    if (status.state === 'saved' && def.id === 'optimize' && optimization) {
      note = optimization.performed && optimization.success
        ? '已优化'
        : optimization.reason_code === 'no_verified_loops' ? '无回环' : '已跳过'
    } else if (status.state === 'saved' && def.id === 'cleanup' && cleanup) {
      note = cleanup.performed && cleanup.success ? '已清理' : cleanup.performed === false ? '已跳过' : undefined
    }
    return { ...def, status: stepStatus, note }
  })
}

const PHASES: Record<string, string> = {
  CAPTURE: '保存点云', VALIDATE: '检查建图数据', OPTIMIZE_SOURCE: '优化建图轨迹',
  PROCESS_SOURCE: '清理动态点', BUILD_ARTIFACTS: '生成导航地图', VERIFY: '检查地图产物',
  COMMIT: '写入机载地图', DONE: '处理完成',
}
const REASONS: Record<string, string> = {
  sequential_chain_incomplete: '连续轨迹约束不完整',
  insufficient_keyframes: '关键帧不足',
  no_verified_loops: '没有已验证的回环',
  optimization_disabled: '未启用优化',
  disabled: '未启用',
  optimized: '优化完成',
  snapshot_failed: '地图快照生成失败',
  artifact_failed: '导航地图生成失败',
  source_failed: '地图源数据处理失败',
  dynamic_filter_failed: '动态点清理失败',
  snapshot_session_expired: '原建图会话已结束，请重新保存地图。',
  source_not_saved: '点云尚未存档，请先完成保存。',
  saved_source_missing: '点云存档文件不可用，请核对保存记录。',
  job_not_ready: '请等待当前保存任务结束后再重新优化。',
  patch_bundle_incomplete: '缺少完整的分帧扫描或位姿，无法重新优化。',
  active_map_conflict: '该地图正在使用，暂时不能重新处理。',
  pgo_timeout: '几何优化超时，原始点云仍保留。',
  cancelled: '已取消',
  canceled: '已取消',
}

export function mapSaveStateLabel(state?: string | null): string {
  if (state === 'CAPTURED') return '等待处理'
  if (state === 'SUCCEEDED') return '成功'
  if (state === 'FAILED') return '失败'
  if (state === 'CANCELLED' || state === 'CANCELED') return '已取消'
  if (state === 'WAITING_SNAPSHOT' || state === 'QUEUED' || state === 'RUNNING') return '进行中'
  return state || '状态待确认'
}

export function mapSavePhaseLabel(phase?: string | null): string {
  return phase ? PHASES[phase.toUpperCase()] ?? phase : '阶段未提供'
}

export function mapBlockerLabel(blocker: string, debug = false): string {
  const raw = blocker.trim()
  if (!raw) return '地图未就绪'
  if (debug) return raw
  const lower = raw.toLowerCase()
  if (lower === 'map_is_retired') return '地图已停用'
  if (lower === 'map_record_failed') return '地图记录异常'
  if (lower.includes('map.pcd') && lower.includes('missing')) return '缺少点云'
  if (lower.includes('map.pcd')) return '点云损坏'
  if (lower.includes('metadata') && lower.includes('missing')) return '缺少地图信息'
  if (lower.includes('metadata') && (lower.includes('data_source') || lower.includes('source_profile'))) return '数据来源不匹配'
  if (lower.includes('metadata') && lower.includes('frame_id')) return '坐标系不支持'
  if (lower.includes('frame mismatch')) return '坐标系不匹配'
  if (lower.includes('octomap') && lower.includes('missing')) return '缺少导航图'
  if (lower.includes('octomap')) return '导航图损坏'
  if (lower.includes('occupancy') && lower.includes('missing')) return '缺少栅格图'
  if (lower.includes('occupancy')) return '栅格图损坏'
  if (lower.includes('no saved rays') || lower.includes('saved_rays')) return '缺少射线数据'
  if (lower.includes('write in progress')) return '正在写入'
  if (lower.includes('map not found')) return '地图不存在'
  if (lower.includes('invalid map id')) return '地图名无效'
  return /[\u4e00-\u9fff]/.test(raw) ? raw : '地图信息不完整'
}

export function mapSaveReason(operation: MapSaveOperationStatus, debug = false): string {
  const code = operation.reason_code
  if (code) {
    if (REASONS[code]) return debug ? `${REASONS[code]}（${code}）` : REASONS[code]
    return debug ? code : '处理失败'
  }
  return operation.message || '未提供原因'
}

export function failedMapSaveStatus(name: string, error: unknown): MapSaveStatus {
  const result = error instanceof MapSaveError ? error.result : undefined
  const id = result?.operation_id ?? result?.operation?.operation_id
  const operation = result && id ? { ...result, name: result.name || name, operation_id: id } : undefined
  return {
    name, state: 'failed', operation,
    phase: result?.operation?.phase ?? undefined,
    detail: `${result?.operation?.source_saved ? '原始点云已保存，处理失败。' : ''}${error instanceof Error ? error.message : String(error)}`,
    summary: result?.operation
      ? `${mapSavePhaseLabel(result.operation.phase)} · ${mapSaveReason(result.operation)}` : undefined,
  }
}

export function archivedMapStatus(result: SaveMapResult & { operation_id: string }): MapSaveStatus {
  const operation = result.operation
  if (operation?.state === 'FAILED') return failedMapSaveStatus(
    result.name, new MapSaveError('查看地图状态了解失败原因', result),
  )
  return {
    name: result.name, state: 'archived', operation: result,
    detail: operation?.state === 'CAPTURED' ? '点云已保存，等待处理' : '点云已保存，正在处理',
    summary: '点云已存档，导航地图处理中。',
  }
}

export function mappingCapacityNotice(
  product: string | null | undefined,
  diagnostics: Record<string, unknown> | null | undefined,
): string | null {
  const mapping = diagnostics?.global_mapping
  return product === 'map' && typeof mapping === 'object' && mapping !== null
    && 'state' in mapping && mapping.state === 'mapping_keyframe_capacity_reached'
    ? '建图容量已满，已停止记录新区域；定位仍会处理新数据。保存仅包含满额前的记录。'
    : null
}

export function mappingFailureNotice(
  product: string | null | undefined,
  diagnostics: Record<string, unknown> | null | undefined,
): string | null {
  const mapping = diagnostics?.global_mapping
  if (product !== 'map' || typeof mapping !== 'object' || mapping === null
    || !('state' in mapping) || typeof mapping.state !== 'string'
    || !mapping.state.startsWith('online_mapping_failed:')) return null
  return 'points' in mapping && typeof mapping.points === 'number' && mapping.points > 0
    ? '在线建图处理失败；保留上次生成的地图预览。'
    : '在线建图处理失败；还没有可用的地图预览。'
}

export function mapSaveProgressValue(result?: SaveMapResult): number | undefined {
  const value = result?.operation?.progress
  return typeof value === 'number' && Number.isFinite(value)
    ? Math.max(0, Math.min(1, value)) : undefined
}

export function mapSaveElapsedMs(result: SaveMapResult | undefined, fallbackMs: number): number {
  const start = result?.operation?.created_at_ns
  const end = result?.operation?.completed_at_ns
  const serverNow = result?.ts
  if (typeof start === 'number' && start > 0) {
    const endMs = typeof end === 'number' && end > 0 ? end / 1e6
      : typeof serverNow === 'number' && serverNow > 0 ? serverNow * 1000 : undefined
    if (endMs !== undefined) return Math.max(0, endMs - start / 1e6)
  }
  return Math.max(0, fallbackMs)
}

export function formatMapSaveElapsed(ms: number): string {
  const seconds = Math.floor(Math.max(0, ms) / 1000)
  return seconds < 60 ? `${seconds} 秒` : `${Math.floor(seconds / 60)} 分 ${seconds % 60} 秒`
}

function processingReason(step?: MapSaveProcessingStep, debug = false): string {
  const code = step?.reason_code
  if (!code) return ''
  if (REASONS[code]) return `（${REASONS[code]}）`
  return debug ? `（处理原因：${code}）` : ''
}

export function formatMapSaveProgress(result: SaveMapResult): string {
  const operation = result.operation
  const phase = operation?.phase === 'OPTIMIZE_SOURCE' && operation.source_operation_id
    ? '重新对齐扫描' : operation?.phase ? PHASES[operation.phase.toUpperCase()] : undefined
  const label = operation?.state === 'QUEUED'
    ? operation.source_operation_id ? '排队等待重新优化' : '排队等待保存' : phase ?? '等待保存结果'
  const progress = operation?.progress
  return typeof progress === 'number' && Number.isFinite(progress)
    ? `${label} · ${Math.round(Math.max(0, Math.min(1, progress)) * 100)}%`
    : label
}

export function pendingMapSaveStatus(
  result: SaveMapResult & { operation_id: string },
  reason: 'timeout' | 'status_unavailable',
): MapSaveStatus {
  return {
    name: result.name, state: 'pending', operation: result,
    phase: result.operation?.phase ?? undefined,
    detail: `${reason === 'timeout' ? '本次等待已结束，尚未确认保存完成' : '暂时无法查询保存状态'}。机载任务可能仍在继续，请继续查询同一次保存。`,
    summary: `最近进度：${formatMapSaveProgress(result)}`,
  }
}

export function savedMapStatus(result: SaveMapResult): MapSaveStatus {
  const { optimization, cleanup } = result.operation?.processing ?? {}
  const optimized = optimization?.performed === true && optimization.success === true
  const cleaned = cleanup?.success === true && cleanup.performed !== false
  const summary = [
    optimized ? '优化已完成' : `优化未完成${processingReason(optimization) || '（未收到完成确认）'}`,
    cleaned ? '动态点清理完成' : `动态点清理未确认${processingReason(cleanup)}`,
  ].join('；')
  return {
    name: result.name, state: 'saved', phase: 'DONE',
    processing: result.operation?.processing ?? undefined,
    location: `机载地图 / ${result.name}`,
    detail: '地图已保存',
    summary,
  }
}
