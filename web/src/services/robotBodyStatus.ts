import { text, type Locale } from '../i18n.ts'
import type { RobotStatusEvent } from '../types'

const FSM_LABELS: Record<string, readonly [string, string]> = {
  grounded: ['Grounded', '趴地'],
  sit: ['Seated', '坐下'],
  lying: ['Lying', '趴地'],
  lie_down: ['Lying', '趴地'],
  standing: ['Standing', '站立'],
  stand: ['Standing', '站立'],
  idle: ['Standby', '待机'],
  ready: ['Ready', '就绪'],
  standing_up: ['Rising', '起身中'],
  sitting_down: ['Lowering', '趴下中'],
  walking: ['Moving', '行进'],
  moving: ['Moving', '行进'],
  locomotion: ['Moving', '行进'],
  trot: ['Moving', '行进'],
  damping: ['Damped', '阻尼'],
  damp: ['Damped', '阻尼'],
  fault: ['Fault', '故障'],
  error: ['Fault', '故障'],
  estop: ['E-Stop', '急停'],
  initializing: ['Init', '初始化'],
  init: ['Init', '初始化'],
}

export function formatRobotFsm(fsm?: string | null, locale: Locale = 'zh'): string | null {
  const key = (fsm ?? '').trim().toLowerCase()
  if (!key) return null
  const pair = FSM_LABELS[key]
  if (pair) return text(locale, pair[0], pair[1])
  return fsm!.trim()
}

export function formatRobotStatusTitle(
  status: RobotStatusEvent | null | undefined,
  locale: Locale = 'zh',
): string {
  if (!status) return ''
  const parts: string[] = []
  const fsm = formatRobotFsm(status.fsm, locale)
  if (fsm) parts.push(fsm)
  if (typeof status.motors_enabled === 'boolean') {
    parts.push(status.motors_enabled
      ? text(locale, 'Motors on', '已使能')
      : text(locale, 'Motors off', '未使能'))
  }
  if (typeof status.voltage_v === 'number' && Number.isFinite(status.voltage_v)) {
    parts.push(`${status.voltage_v.toFixed(1)} V`)
  }
  if (typeof status.motors_online === 'number' && typeof status.motors_total === 'number') {
    parts.push(`${text(locale, 'Motors', '电机')} ${status.motors_online}/${status.motors_total}`)
  }
  if (typeof status.temperature === 'number' && Number.isFinite(status.temperature)) {
    parts.push(`${status.temperature.toFixed(1)}°C`)
  }
  return parts.join(' · ')
}
