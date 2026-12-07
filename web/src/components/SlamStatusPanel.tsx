import { useCallback, useState } from 'react'
import { Activity, LocateFixed, Map as MapIcon, RefreshCw } from 'lucide-react'
import { text, type Locale } from '../i18n'
import * as api from '../services/api'
import type { SSEState, ToastKind } from '../types'
import styles from './SlamStatusPanel.module.css'

interface SlamStatusPanelProps {
  sseState: SSEState
  showToast: (message: string, kind?: ToastKind) => void
  locale: Locale
  debug?: boolean
}

function isDebugMode(): boolean {
  return typeof window !== 'undefined' && new URLSearchParams(window.location.search).get('debug') === '1'
}

function metric(data: Record<string, unknown> | undefined, key: string): number | null {
  const value = data?.[key]
  const parsed = typeof value === 'number' ? value : Number(value)
  return Number.isFinite(parsed) ? parsed : null
}

function modeLabel(mode: string | undefined, locale: Locale): string {
  const labels: Record<string, [string, string]> = {
    idle: ['Idle', '待机'],
    mapping: ['Mapping', '建图'],
    navigating: ['Navigation', '导航'],
    exploring: ['Exploration', '探索'],
  }
  const pair = labels[mode ?? 'idle']
  return pair ? text(locale, pair[0], pair[1]) : mode ?? text(locale, 'Idle', '待机')
}

function isConfidenceHealthSource(source: string | null | undefined): boolean {
  const value = (source ?? '').trim().toLowerCase()
  return value === 'slam_runtime'
    || value === 'cpp_slam_status_snapshot'
    || value === 'cpp_slam_status_json'
}

function matchQualityLabel(
  quality: number | null | undefined,
  locale: Locale,
  healthSource?: string | null,
): string {
  if (typeof quality !== 'number' || !Number.isFinite(quality) || quality <= 0) return '—'
  // Native C++ SLAM reports a [0, 1] confidence score (higher is better),
  // whereas legacy ICP fitness reports a residual error (lower is better).
  if (isConfidenceHealthSource(healthSource)) {
    if (quality >= 0.75) return text(locale, 'Good', '良好')
    if (quality >= 0.5) return text(locale, 'Fair', '正常')
    return text(locale, 'Low', '偏低')
  }
  if (quality < 0.15) return text(locale, 'Good', '良好')
  if (quality < 0.3) return text(locale, 'Fair', '正常')
  return text(locale, 'Low', '偏低')
}

export function SlamStatusPanel({ sseState, showToast, locale, debug }: SlamStatusPanelProps) {
  const debugMode = debug ?? isDebugMode()
  const [refreshedSession, setRefreshedSession] = useState<typeof sseState.session>(null)
  const [refreshing, setRefreshing] = useState(false)
  const [relocalizing, setRelocalizing] = useState(false)
  const session = sseState.session ?? refreshedSession

  const refresh = useCallback(async () => {
    setRefreshing(true)
    try {
      setRefreshedSession(await api.fetchSession())
    } catch (error) {
      showToast(
        `${text(locale, 'Localization status refresh failed', '定位状态刷新失败')}: ${error instanceof Error ? error.message : String(error)}`,
        'error',
      )
    } finally {
      setRefreshing(false)
    }
  }, [locale, showToast])

  const activeMap = session?.active_map ?? null
  const relocalizationSupported = Boolean(
    activeMap
      && (session?.global_relocalization_supported
        ?? session?.saved_map_relocalization_supported
        ?? session?.relocalization_supported),
  )

  const relocalize = useCallback(async () => {
    if (!activeMap) return
    setRelocalizing(true)
    try {
      const result = await api.globalRelocalize(activeMap)
      showToast(
        result.ok
          ? text(locale, 'Relocalization started', '已触发重定位')
          : result.message || text(locale, 'Relocalization rejected', '重定位未接受'),
        result.ok ? 'success' : 'error',
      )
      await refresh()
    } catch (error) {
      showToast(
        `${text(locale, 'Relocalization failed', '重定位失败')}: ${error instanceof Error ? error.message : String(error)}`,
        'error',
      )
    } finally {
      setRelocalizing(false)
    }
  }, [activeMap, locale, refresh, showToast])

  const diagnostics = sseState.slamDiag?.data
  const slamHz = metric(diagnostics, 'processed_scan_hz') ?? sseState.slamStatus?.slam_hz ?? null
  const mapPoints = metric(diagnostics, 'map_points') ?? sseState.slamStatus?.map_points ?? null
  const backend = session?.localization_backend ?? session?.slam_profile ?? sseState.slamStatus?.mode ?? '—'
  const ltlioDegeneracy = diagnostics?.ltlio_degeneracy as Record<string, unknown> | undefined
  const degeneracyAvailable = ltlioDegeneracy?.available
  const categories = Array.isArray(ltlioDegeneracy?.categories) ? ltlioDegeneracy.categories : []
  const principalDirections = Array.isArray(ltlioDegeneracy?.principal_directions)
    ? ltlioDegeneracy.principal_directions
    : []
  const weakModes = categories
    .map((category, index) => ({ category: String(category), index }))
    .filter(({ category }) => category === 'PARTIAL' || category === 'UNOBSERVABLE')
    .map(({ category, index }) => {
      const row = Array.isArray(principalDirections[index]) ? principalDirections[index] : []
      const values = row.slice(0, 6).map((value) => typeof value === 'number' && Number.isFinite(value) ? value : null)
      return { category, index, values }
    })
  const guidance = ltlioDegeneracy?.guidance
  const guidanceText = guidance === 'turn_or_retrace_for_features'
    ? text(locale, 'Turn or retrace for features', '转向或回退以获取特征')
    : guidance === 'awaiting_lidar_geometry'
      ? text(locale, 'Waiting for environment features', '等待环境特征')
      : text(locale, 'Environment normal', '环境特征正常')
  const mitigationStatus = ltlioDegeneracy?.update_applied === true
    ? text(locale, 'Auto-mitigation active', '已启用自动修正')
    : text(locale, 'Observation only', '仅监测')

  return (
    <section className={styles.panel} id="panel-localization">
      <header className={styles.header}>
        <h4>{text(locale, 'Localization status', '定位状态')}</h4>
        <button type="button" onClick={() => void refresh()} disabled={refreshing} aria-label={text(locale, 'Refresh', '刷新')} title={text(locale, 'Refresh', '刷新')}>
          <RefreshCw size={15} className={refreshing ? styles.spin : undefined} />
        </button>
      </header>

      <div className={styles.cards}>
        <div><Activity size={14} /><span>{text(locale, 'Mode', '模式')}</span><strong>{modeLabel(session?.mode, locale)}</strong></div>
        <div><MapIcon size={14} /><span>{text(locale, 'Active map', '当前地图')}</span><strong>{activeMap ?? '—'}</strong></div>
        <div><span>{text(locale, 'Match quality', '匹配质量')}</span><strong>{matchQualityLabel(session?.icp_quality, locale, session?.health_source)}</strong></div>
        <div><span>{text(locale, 'Map points', '地图点数')}</span><strong>{mapPoints === null ? '—' : Math.round(mapPoints).toLocaleString()}</strong></div>
        {debugMode && <>
          <div><span>{text(locale, 'Engine', '引擎')}</span><strong>{backend}</strong></div>
          <div><span>{text(locale, 'Update rate', '更新频率')}</span><strong>{slamHz === null ? '—' : `${slamHz.toFixed(1)} Hz`}</strong></div>
        </>}
      </div>

      {activeMap && (
        <button
          type="button"
          className={styles.action}
          onClick={() => void relocalize()}
          disabled={!relocalizationSupported || relocalizing}
        >
          <LocateFixed size={15} />
          {relocalizing
            ? text(locale, 'Relocalizing…', '重定位中…')
            : text(locale, 'Relocalize', '重新定位')}
        </button>
      )}

      {degeneracyAvailable === false && (
        <p className={styles.hint}>{text(locale, 'Feature check unavailable', '特征检测未就绪')} · {guidanceText}</p>
      )}
      {degeneracyAvailable === true && (
        <div className={styles.hint}>
          {weakModes.length === 0
            ? <div>{text(locale, 'Environment features sufficient', '环境特征充足')}</div>
            : <>
              <div>{text(locale, 'Weak environment features detected', '部分方向特征较弱')} · {guidanceText} · {mitigationStatus}</div>
              {debugMode && weakModes.map(({ category, index, values }) => (
                <div key={`${category}-${index}`} className={styles.debugVector}>
                  {category} · [{values.slice(0, 3).map((value) => value === null ? '--' : value.toFixed(2)).join(' ')}]
                  {' '}[{values.slice(3).map((value) => value === null ? '--' : value.toFixed(2)).join(' ')}]
                  <small> Rx Ry Rz / Tx Ty Tz</small>
                </div>
              ))}
            </>}
        </div>
      )}
    </section>
  )
}
