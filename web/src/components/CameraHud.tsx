import { useEffect, useState } from 'react'
import type { SSEState } from '../types'
import { formatRobotFsm, formatRobotStatusTitle } from '../services/robotBodyStatus.ts'
import styles from './CameraHud.module.css'

interface CameraHudProps {
  sseState: SSEState
  videoFps?: number | null
}

function fmt(v: number | undefined, dec: number, unit: string, fallback = '--') {
  return typeof v === 'number' ? `${v.toFixed(dec)} ${unit}` : fallback
}

function numericMetric(data: Record<string, unknown> | undefined, key: string): number | undefined {
  const value = data?.[key]
  if (typeof value === 'number' && Number.isFinite(value)) return value
  if (typeof value === 'string') {
    const parsed = Number(value)
    return Number.isFinite(parsed) ? parsed : undefined
  }
  return undefined
}

export function CameraHud({ sseState, videoFps = null }: CameraHudProps) {
  const slam = sseState.slamStatus
  const slamDiag = sseState.slamDiag?.data
  const robot = sseState.robotStatus
  const odom = sseState.odometry
  const [now, setNow] = useState(0)

  useEffect(() => {
    const t = setInterval(() => setNow(Date.now()), 1000)
    return () => clearInterval(t)
  }, [])

  const heartbeatAgeMs = sseState.lastHeartbeat && now > 0
    ? Math.max(0, now - sseState.lastHeartbeat)
    : null

  const displayScanHz = numericMetric(slamDiag, 'processed_scan_hz') ?? slam?.slam_hz
  const scanHz = typeof displayScanHz === 'number' ? `${displayScanHz.toFixed(0)} Hz` : '--'
  const battery = typeof robot?.battery === 'number'
    ? (typeof robot.voltage_v === 'number' && Number.isFinite(robot.voltage_v)
      ? `${robot.battery.toFixed(0)}% · ${robot.voltage_v.toFixed(1)}V`
      : `${robot.battery.toFixed(0)}%`)
    : '--'
  const fsmLabel = formatRobotFsm(robot?.fsm, 'zh')
  const robotTitle = formatRobotStatusTitle(robot, 'zh')
  const temp = fmt(robot?.temperature, 1, '°C')
  const heartbeatAge = heartbeatAgeMs != null ? `${heartbeatAgeMs} ms` : '--'
  const speed = fmt(odom?.vx, 2, 'm/s')

  const batteryLow = typeof robot?.battery === 'number' && robot.battery < 20
  const tempHigh = typeof robot?.temperature === 'number' && robot.temperature > 60

  return (
    <div className={styles.hud}>
      <div className={styles.row}>
        <span className={styles.key}>定位</span>
        <span className={styles.val}>{scanHz}</span>
      </div>
      <div className={styles.row}>
        <span className={styles.key}>速度</span>
        <span className={styles.val}>{speed}</span>
      </div>
      {fsmLabel && (
        <div className={styles.row} title={robotTitle || undefined}>
          <span className={styles.key}>机身</span>
          <span className={robot?.fault ? styles.valWarn : styles.val}>{fsmLabel}</span>
        </div>
      )}
      <div className={styles.row} title={robotTitle || undefined}>
        <span className={styles.key}>电量</span>
        <span className={batteryLow ? styles.valWarn : styles.val}>{battery}</span>
      </div>
      <div className={styles.row}>
        <span className={styles.key}>温度</span>
        <span className={tempHigh ? styles.valWarn : styles.val}>{temp}</span>
      </div>
      <div className={styles.row}>
        <span className={styles.key}>心跳距今</span>
        <span className={styles.val}>{heartbeatAge}</span>
      </div>
      {videoFps !== null && Number.isFinite(videoFps) && (
        <div className={styles.row}>
          <span className={styles.key}>解码</span>
          <span className={styles.val}>{videoFps.toFixed(1)} fps</span>
        </div>
      )}
    </div>
  )
}
