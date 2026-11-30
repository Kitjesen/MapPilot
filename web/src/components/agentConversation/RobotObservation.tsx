import { useEffect, useState } from 'react'
import { fetchState } from '../../services/api'
import { liveNavigationStatus, presentNavigationStatus, operatorReasonMessage } from '../../services/navigationStatus'
import type { StateResponse } from '../../types'
import styles from './LiveCameraCard.module.css'

const RUNTIME_MODE_LABELS: Record<string, string> = {
  teleop: '纯遥控',
  teleop_avoid: '避障遥控',
  map: '建图',
  nav: '导航',
  explore: '自主探索',
}

function isDebugMode(): boolean {
  if (typeof window === 'undefined') return false
  const search = window.location?.search ?? ''
  if (!search) return false
  try {
    return typeof URLSearchParams === 'function'
      ? new URLSearchParams(search).get('debug') === '1'
      : /(?:^\?|&)debug=1(?:&|$)/.test(search)
  } catch {
    return false
  }
}

function runtimeModeLabel(snapshot: StateResponse | null): string {
  const modeRecord = (snapshot as { mode?: { mode?: unknown } } | null)?.mode
  const raw = typeof modeRecord?.mode === 'string' && modeRecord.mode
    ? modeRecord.mode
    : typeof snapshot?.session?.product === 'string' ? snapshot.session.product : ''
  return RUNTIME_MODE_LABELS[raw] ?? '未知'
}

export default function RobotObservation({ navigation }: { navigation: boolean }) {
  const [snapshot, setSnapshot] = useState<StateResponse | null>(null)
  const [received, setReceived] = useState(0)
  const [error, setError] = useState('')
  const [now, setNow] = useState(Date.now)
  useEffect(() => { const timer = setInterval(() => setNow(Date.now()), 1000); return () => clearInterval(timer) }, [])
  useEffect(() => {
    let active = true
    let timer: ReturnType<typeof setTimeout>
    async function poll() {
      try {
        const next = await fetchState()
        if (active) { setSnapshot(next); setReceived(Date.now()); setError('') }
      } catch (cause) { if (active) { setSnapshot(null); setError(String(cause)) } }
      finally { if (active) timer = setTimeout(() => void poll(), 2000) }
    }
    void poll()
    return () => { active = false; clearTimeout(timer) }
  }, [])
  const connected = !!snapshot && !error && now - received < 7000
  const status = liveNavigationStatus({ connected, navigationStatus: snapshot?.navigation ?? null, stateSnapshot: snapshot, stateSnapshotReceivedAt: received }, now / 1000)
  const shown = presentNavigationStatus(status, 'zh')
  return <>
    <dl className={styles.facts}>
      {!navigation && <><div><dt>连接</dt><dd>{error ? '断开' : connected ? '已收到状态' : snapshot ? '数据过期' : '等待'}</dd></div><div><dt>运行模式</dt><dd>{runtimeModeLabel(snapshot)}</dd></div></>}
      <div><dt>任务</dt><dd>{shown.task.label}</dd></div>
      <div><dt>运动</dt><dd>{shown.motion.observation.label}</dd></div>
      <div><dt>控制权</dt><dd>{shown.control.label}</dd></div>
      <div><dt>停止确认</dt><dd>{shown.motion.stopConfirmation.label}</dd></div>
    </dl>
    {status?.task.reason && <p role="status">{operatorReasonMessage(status.task.reason, 'zh')}</p>}
    {(shown.motion.message || shown.goalAdmission.message) && <p role="status">{shown.motion.message || shown.goalAdmission.message}</p>}
    {error && <p role="status">读取失败</p>}
    {isDebugMode() && <details><summary>调试详情</summary><pre className={styles.raw}>{error || JSON.stringify(snapshot, null, 2)}</pre></details>}
  </>
}
