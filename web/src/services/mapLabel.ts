import { text, type Locale } from '../i18n.ts'
import type { SSEState } from '../types/index.ts'
import { estimateSceneTime, freshSource } from './sceneTelemetry.ts'

/** Keep the real map identity readable without inventing a place name. */
export function shortMapLabel(mapId: string | null | undefined): string | null {
  const name = mapId?.trim().split(/[\\/]/).at(-1)?.replace(/\.pcd$/i, '')
  if (!name) return null
  return name.replace(/_+/g, ' · ')
}

export type MapLocalizationState = 'disconnected' | 'waiting' | 'stale' | 'tracking'
  | 'initializing' | 'relocalizing' | 'degraded' | 'lost' | 'no_odometry' | 'unknown'

/** The connection and the latest localization evidence remain separate facts. */
export function mapLocalizationState(
  state: Pick<SSEState, 'connected' | 'stateSnapshot' | 'stateSnapshotReceivedAt'>,
  localNowS: number,
): MapLocalizationState {
  if (!state.connected) return 'disconnected'
  const snapshot = state.stateSnapshot
  if (!snapshot?.localization) return 'waiting'
  const nowS = estimateSceneTime(localNowS, snapshot.ts, state.stateSnapshotReceivedAt)
  if (!freshSource(snapshot.ts, nowS, 7)) return 'stale'
  const localization = snapshot.localization.state
  if (localization === 'relocalizing') return 'relocalizing'
  if (snapshot.localization.pose_fresh === false) return 'stale'
  if (localization === 'ready' || localization === 'tracking') {
    return snapshot.localization.pose_fresh === true ? 'tracking' : 'unknown'
  }
  switch (localization) {
    case 'initializing':
    case 'degraded':
    case 'lost':
    case 'no_odometry': return localization
    default: return 'unknown'
  }
}

export interface RelocalizationProgress {
  active: boolean
  phase: string
  progress: number
  attempt: number
  elapsed_s: number
}

const RELOC_PROGRESS_MAX_AGE_S = 7

function finiteTs(value: unknown): number | null {
  return typeof value === 'number' && Number.isFinite(value) && value > 0 ? value : null
}

export function readRelocalizationProgress(
  state: Pick<SSEState, 'connected' | 'slamDiag' | 'stateSnapshot' | 'stateSnapshotReceivedAt'>,
  localNowS?: number,
): RelocalizationProgress | null {
  if (!state.connected) return null
  const snapshot = state.stateSnapshot
  const snapLoc = snapshot?.localization as Record<string, unknown> | null | undefined
  const snapTs = finiteTs(snapshot?.ts)
  const snapDiagReceivedTs = finiteTs(snapLoc?.diag_received_ts)
  const snapSourceTs = finiteTs(snapLoc?.ts)
  const nowS = typeof localNowS === 'number' && Number.isFinite(localNowS)
    ? estimateSceneTime(localNowS, snapTs, state.stateSnapshotReceivedAt)
    : null

  const diagData = state.slamDiag?.data as Record<string, unknown> | undefined
  const diagRaw = diagData?.relocalization_progress
  const snapRaw = snapLoc?.relocalization_progress

  const diagReceivedTs = finiteTs(diagData?._gateway_received_ts)
    ?? finiteTs((state.slamDiag as Record<string, unknown> | null | undefined)?.ts)
  const diagSourceTs = finiteTs(diagData?.ts)

  const snapClockFresh = (nowS === null || snapTs === null || freshSource(snapTs, nowS, RELOC_PROGRESS_MAX_AGE_S))
    && (nowS === null || snapDiagReceivedTs === null || freshSource(snapDiagReceivedTs, nowS, RELOC_PROGRESS_MAX_AGE_S))
    && (snapTs === null || snapDiagReceivedTs === null || snapTs - snapDiagReceivedTs <= RELOC_PROGRESS_MAX_AGE_S)

  const diagSupersededBySnapshot = (
    diagReceivedTs !== null && snapDiagReceivedTs !== null && diagReceivedTs < snapDiagReceivedTs
  ) || (
    diagSourceTs !== null && snapSourceTs !== null && diagSourceTs < snapSourceTs
  )
  const diagExpiredAgainstSnapshot = diagReceivedTs !== null && snapTs !== null
    && snapTs - diagReceivedTs > RELOC_PROGRESS_MAX_AGE_S
  const diagExpiredAgainstClock = nowS !== null && (
    diagReceivedTs !== null
      ? !freshSource(diagReceivedTs, nowS, RELOC_PROGRESS_MAX_AGE_S)
      : diagSourceTs !== null && snapSourceTs === null
        ? !freshSource(diagSourceTs, nowS, RELOC_PROGRESS_MAX_AGE_S)
        : !snapClockFresh
  )
  const diagUsable = Boolean(
    diagRaw
    && typeof diagRaw === 'object'
    && !diagSupersededBySnapshot
    && !diagExpiredAgainstSnapshot
    && !diagExpiredAgainstClock,
  )
  const snapUsable = Boolean(snapRaw && typeof snapRaw === 'object' && snapClockFresh)
  const raw = (diagUsable ? diagRaw : snapUsable ? snapRaw : null) as Record<string, unknown> | null
  if (!raw || typeof raw !== 'object' || raw.active !== true) return null
  const progress = typeof raw.progress === 'number' && Number.isFinite(raw.progress)
    ? Math.max(0, Math.min(1, raw.progress))
    : 0
  const phase = typeof raw.phase === 'string' ? raw.phase : ''
  const attempt = typeof raw.attempt === 'number' && Number.isFinite(raw.attempt) && raw.attempt >= 1
    ? Math.floor(raw.attempt)
    : 1
  const elapsed_s = typeof raw.elapsed_s === 'number' && Number.isFinite(raw.elapsed_s) && raw.elapsed_s >= 0
    ? raw.elapsed_s
    : 0
  return { active: true, phase, progress, attempt, elapsed_s }
}

export function relocalizationPhaseLabel(phase: string, locale: Locale): string | null {
  switch (phase) {
    case 'loading_map': return text(locale, 'Loading map', '加载地图')
    case 'waiting_scan': return text(locale, 'Waiting scan', '等待雷达')
    case 'saved_pose': return text(locale, 'Checking poses', '匹配点位')
    case 'global_search': return text(locale, 'Global search', '全局搜索')
    case 'icp_refine': return text(locale, 'Refining', '精配准')
    case 'aligning': return text(locale, 'Aligning', '坐标对齐')
    case 'retrying': return text(locale, 'Retrying', '重新匹配')
    default: return null
  }
}

export function formatRelocalizationLabel(progress: RelocalizationProgress | null, locale: Locale): string {
  if (!progress) return text(locale, 'Relocalizing', '重定位中')
  const pct = Math.max(0, Math.min(100, Math.round(progress.progress * 100)))
  const phase = relocalizationPhaseLabel(progress.phase, locale)
  const retry = progress.attempt > 1 ? text(locale, ` #${progress.attempt}`, ` 第${progress.attempt}次`) : ''
  return phase
    ? `${text(locale, 'Relocalizing', '重定位')}${retry} · ${phase} ${pct}%`
    : `${text(locale, 'Relocalizing', '重定位')}${retry} ${pct}%`
}

export function formatRelocalizationShortLabel(progress: RelocalizationProgress | null, locale: Locale): string {
  if (!progress) return text(locale, 'Relocalizing', '重定位中')
  const pct = Math.max(0, Math.min(100, Math.round(progress.progress * 100)))
  return text(locale, `Relocalizing ${pct}%`, `重定位 ${pct}%`)
}

export function mapLocalizationLabel(state: MapLocalizationState, locale: Locale): string {
  return {
    disconnected: text(locale, 'Disconnected', '连接断开'),
    waiting: text(locale, 'Waiting for data', '等待数据'),
    stale: text(locale, 'Data stale', '数据已过期'),
    tracking: text(locale, 'Tracking', '定位跟踪中'),
    initializing: text(locale, 'Initializing', '初始化中'),
    relocalizing: text(locale, 'Relocalizing', '重定位中'),
    degraded: text(locale, 'Degraded', '定位退化'),
    lost: text(locale, 'Lost', '定位丢失'),
    no_odometry: text(locale, 'Waiting for odometry', '等待里程计'),
    unknown: text(locale, 'Unknown', '未知'),
  }[state]
}
