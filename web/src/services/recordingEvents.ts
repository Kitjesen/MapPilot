import { text, type Locale } from '../i18n'
import type { RecordingEvent } from '../types'

const EVENT_LABELS: Record<string, [string, string]> = {
  nav_failure: ['Navigation failed', '导航失败'],
  goal_failed: ['Goal failed', '目标失败'],
  recovery_failed: ['Recovery failed', '恢复失败'],
  estop: ['E-stop', '急停'],
  driver_fault: ['Driver fault', '驱动故障'],
  driver_lost: ['Driver lost', '驱动断连'],
  slam_drift: ['Localization drift', '定位漂移'],
  manual: ['Saved', '手动保存'],
  nav_hold: ['Held', '暂停'],
  nav_blocked: ['Blocked', '受阻'],
  nav_recovery: ['Recovering', '恢复中'],
  goal_reached: ['Reached', '到达'],
  goal_cancelled: ['Cancelled', '取消'],
}

export function eventLabel(kind: string, locale: Locale): string {
  const label = EVENT_LABELS[kind]
  return label ? text(locale, label[0], label[1]) : kind
}

/** Incident sessions are named `incident_<UTC stamp>_<kind>` by the native recorder. */
export function incidentKind(sessionId: string): string | null {
  const match = /^incident_\d{8}T\d{6}Z_([a-z0-9_]+)$/.exec(sessionId)
  return match ? match[1] : null
}

/** Events placed on a recording's own elapsed-time axis. */
export function eventTimeline(events: RecordingEvent[], startNs: number | undefined): Array<RecordingEvent & { t: number }> {
  if (!startNs) return []
  return events.map(event => ({ ...event, t: (event.t_ns - startNs) / 1e9 })).filter(event => event.t >= 0)
}

export function formatRetained(seconds: number | undefined, locale: Locale): string {
  if (!seconds || seconds < 1) return text(locale, 'Starting', '启动中')
  const minutes = Math.floor(seconds / 60)
  if (minutes < 1) return text(locale, `${Math.round(seconds)} s`, `${Math.round(seconds)} 秒`)
  if (minutes < 120) return text(locale, `Last ${minutes} min`, `近 ${minutes} 分钟`)
  return text(locale, `Last ${(minutes / 60).toFixed(1)} h`, `近 ${(minutes / 60).toFixed(1)} 小时`)
}
