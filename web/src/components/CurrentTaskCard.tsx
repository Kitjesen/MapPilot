import { Ban, Clock3, Navigation2, Pause, Play, X } from 'lucide-react'
import { useEffect, useState } from 'react'
import { createPortal } from 'react-dom'
import { useCurrentNavigationTask } from '../hooks/useCurrentNavigationTask'
import { text, type Locale } from '../i18n'
import * as api from '../services/api'
import {
  describeNavigationTask,
  isTaskControlAwaitingConfirmation,
  type NavigationTaskControlRequest,
} from '../services/navigationTaskLifecycle'
import { navigationTaskLabel, navigationTaskReasonMessage, operatorReasonMessage } from '../services/navigationStatus'
import type { ToastKind } from '../types'
import styles from './CurrentTaskCard.module.css'

interface CurrentTaskCardProps {
  container?: HTMLElement | null
  locale: Locale
  showToast: (message: string, kind?: ToastKind) => void
  resumeAllowed?: boolean
  resumeBlockedReason?: string
}

type StateTone = 'active' | 'success' | 'danger' | 'muted' | 'waiting'

const STATE_LABELS: Record<string, { tone: StateTone }> = {
  IDLE: { tone: 'muted' },
  PLANNING: { tone: 'active' },
  EXECUTING: { tone: 'active' },
  PAUSED: { tone: 'waiting' },
  RECOVERING: { tone: 'waiting' },
  SUCCESS: { tone: 'success' },
  FAILED: { tone: 'danger' },
  CANCELLED: { tone: 'muted' },
  UNKNOWN: { tone: 'muted' },
}

function cleanText(value: unknown): string {
  return typeof value === 'string' ? value.trim() : ''
}

function formatAge(timestamp: number, now: number, locale: Locale): string {
  if (!Number.isFinite(timestamp) || timestamp <= 0) return text(locale, 'unknown', '未知')
  const seconds = Math.max(0, Math.floor(now - timestamp))
  if (seconds < 5) return text(locale, 'just now', '刚刚')
  if (seconds < 60) return text(locale, `${seconds}s ago`, `${seconds} 秒前`)
  const minutes = Math.floor(seconds / 60)
  if (minutes < 60) return text(locale, `${minutes}m ago`, `${minutes} 分钟前`)
  const hours = Math.floor(minutes / 60)
  return text(locale, `${hours}h ago`, `${hours} 小时前`)
}

export function CurrentTaskCard({
  container,
  locale,
  showToast,
  resumeAllowed = true,
  resumeBlockedReason = '',
}: CurrentTaskCardProps) {
  const { identity, snapshot, loading, stale, error, dismiss } = useCurrentNavigationTask()
  const [now, setNow] = useState(() => Date.now() / 1000)
  const [controlRequest, setControlRequest] = useState<NavigationTaskControlRequest | null>(null)
  const [cancelRequest, setCancelRequest] = useState<{
    taskId: string
    state: 'requesting' | 'requested'
  } | null>(null)
  const status = snapshot?.found ? snapshot.status ?? null : null
  const reportedStateName = cleanText(status?.state_name).toUpperCase()
  const task = describeNavigationTask({
    lifecycle_state_name: status?.lifecycle_state_name,
    state_name: reportedStateName || undefined,
    state: status?.state,
    terminal: status?.terminal,
  })
  const currentTaskId = identity?.task_id ?? ''
  const controlAwaiting = controlRequest !== null
    && isTaskControlAwaitingConfirmation(controlRequest, currentTaskId, task)
  const pendingAction = controlAwaiting ? controlRequest.action : null
  const pendingState = controlAwaiting ? controlRequest.state : 'idle'
  const cancelState = identity && cancelRequest?.taskId === identity.task_id
    ? cancelRequest.state
    : 'idle'
  useEffect(() => {
    if (!identity) return undefined
    const timer = window.setInterval(() => setNow(Date.now() / 1000), 1_000)
    return () => window.clearInterval(timer)
  }, [identity])

  useEffect(() => {
    if (!controlRequest || controlAwaiting) return undefined
    const timer = window.setTimeout(() => {
      setControlRequest(current => current === controlRequest ? null : current)
    }, 0)
    return () => window.clearTimeout(timer)
  }, [controlAwaiting, controlRequest])

  useEffect(() => {
    if (stale || !task.terminal || !['SUCCESS', 'CANCELLED'].includes(task.state)) return
    const timer = window.setTimeout(dismiss, 8000)
    return () => window.clearTimeout(timer)
  }, [currentTaskId, dismiss, stale, task.state, task.terminal])

  if (!identity) return null
  const knownState = STATE_LABELS[task.state]

  const terminal = task.terminal
  const rawReason = cleanText(status?.reason)
    || cleanText(snapshot?.reason)
    || (loading ? text(locale, 'Awaiting the first lifecycle update', '等待首个生命周期更新') : '-')
  const waitingForRoute = !terminal && ['EXECUTING', 'RECOVERING'].includes(task.state)
    && rawReason === 'replan_waiting'
  const state = !snapshot && stale
    ? { label: text(locale, 'Status unavailable', '状态不可用'), tone: 'danger' as StateTone }
    : !snapshot
      ? { label: text(locale, 'Submitted', '已提交'), tone: 'waiting' as StateTone }
      : !snapshot.found || !status
        ? { label: text(locale, 'Waiting for native status', '等待原生状态'), tone: 'waiting' as StateTone }
        : knownState
          ? { label: navigationTaskLabel(task.state, locale, rawReason), tone: waitingForRoute ? 'waiting' as StateTone : knownState.tone }
          : { label: text(locale, 'Unknown', '未知'), tone: 'muted' as StateTone }
  const reason = operatorReasonMessage(navigationTaskReasonMessage(rawReason), locale)
  const showReason = !waitingForRoute && reason !== '-' && Boolean(reason) && (
    stale || !snapshot?.found || ['PAUSED', 'RECOVERING', 'FAILED', 'UNKNOWN'].includes(task.state)
  )
  const updatedAt = Number(status?.ts ?? snapshot?.ts ?? identity.submitted_at)
  const freshness = formatAge(updatedAt, now, locale)

  const requestPause = async () => {
    if (!task.canPause || pendingAction !== null || cancelState !== 'idle') return

    setControlRequest({
      taskId: identity.task_id,
      action: 'pause',
      state: 'requesting',
    })
    try {
      const response = await api.pauseNavigationTask(identity.task_id)
      if (!response.ok || response.status !== 'pause_requested') {
        setControlRequest(null)
        showToast(api.formatCommandAck(response, text(locale, 'Task pause', '暂停任务')), 'error')
        return
      }
      setControlRequest({
        taskId: identity.task_id,
        action: 'pause',
        state: 'requested',
      })
      showToast(
        text(
          locale,
          'Pause requested; waiting for the robot to confirm it has stopped',
          '暂停请求已受理，等待机器人确认停稳',
        ),
        'info',
      )
    } catch (pauseError: unknown) {
      setControlRequest(null)
      showToast(
        api.formatCommandError(pauseError, text(locale, 'Task pause failed', '暂停任务失败')),
        'error',
      )
    }
  }
  const requestResume = async () => {
    if (!task.canResume || pendingAction !== null || cancelState !== 'idle') return
    if (!resumeAllowed) {
      showToast(
        resumeBlockedReason || text(locale, 'Robot state cannot safely resume motion', '当前状态不能安全恢复运动'),
        'error',
      )
      return
    }
    if (!window.confirm(text(
      locale,
      'Resume this paused task? The robot may begin moving after native validation succeeds.',
      '恢复这个已暂停任务？原生校验通过后，机器人可能开始移动。',
    ))) return

    setControlRequest({
      taskId: identity.task_id,
      action: 'resume',
      state: 'requesting',
    })
    try {
      const response = await api.resumeNavigationTask(identity.task_id)
      if (!response.ok || response.status !== 'resume_requested') {
        setControlRequest(null)
        showToast(api.formatCommandAck(response, text(locale, 'Task resume', '恢复任务')), 'error')
        return
      }
      setControlRequest({
        taskId: identity.task_id,
        action: 'resume',
        state: 'requested',
      })
      showToast(
        text(
          locale,
          'Resume accepted; rechecking localization, map, and safety',
          '恢复请求已受理，正在重新检查定位、地图和安全状态',
        ),
        'info',
      )
    } catch (resumeError: unknown) {
      setControlRequest(null)
      showToast(
        api.formatCommandError(resumeError, text(locale, 'Task resume failed', '恢复任务失败')),
        'error',
      )
    }
  }
  const requestCancel = async () => {
    if (terminal || cancelState !== 'idle') return
    if (!window.confirm(text(
      locale,
      'Request cancellation of this task? The task is not cancelled until the robot confirms it has stopped.',
      '请求取消这个任务？只有机器人确认停车后，任务才会变为“已取消”。',
    ))) return

    setCancelRequest({ taskId: identity.task_id, state: 'requesting' })
    try {
      const response = await api.cancelNavigationTask(identity.task_id)
      if (!response.ok || response.status !== 'cancel_requested') {
        setCancelRequest(null)
        showToast(api.formatCommandAck(response, text(locale, 'Task cancel', '取消任务')), 'error')
        return
      }
      setCancelRequest({ taskId: identity.task_id, state: 'requested' })
      showToast(
        text(
          locale,
          'Cancel requested; waiting for stop confirmation',
          '已请求取消，正在等待停车确认',
        ),
        'info',
      )
    } catch (cancelError: unknown) {
      setCancelRequest(null)
      showToast(
        api.formatCommandError(cancelError, text(locale, 'Task cancel failed', '取消任务失败')),
        'error',
      )
    }
  }

  const card = (
    <aside
      className={`${styles.card} ${container ? styles.embedded : styles.floating} ${stale ? styles.cardStale : ''}`}
      aria-label={text(locale, 'Current navigation task', '当前导航任务')}
    >
      <header className={styles.header}>
        <div className={styles.heading}>
          <span className={styles.icon} aria-hidden="true">
            <Navigation2 size={15} strokeWidth={2} />
          </span>
          <span>{text(locale, 'Current navigation task', '当前导航任务')}</span>
        </div>
        {terminal && (
          <button
            type="button"
            className={styles.dismiss}
            onClick={dismiss}
            aria-label={text(locale, 'Dismiss completed task', '关闭已结束任务')}
            title={text(locale, 'Dismiss', '关闭')}
          >
            <X size={15} />
          </button>
        )}
      </header>

      <div className={styles.stateRow} aria-live="polite">
        <span className={`${styles.stateDot} ${styles[state.tone]}`} aria-hidden="true" />
        <span className={styles.stateLabel}>{state.label}</span>
        {stale && (
          <span
            className={styles.staleBadge}
            title={error || text(locale, 'The latest refresh failed', '最近一次刷新失败')}
          >
            {text(locale, 'STALE', '已过期')}
          </span>
        )}
      </div>

      {showReason && (
        <div className={styles.reasonRow}>
          <span className={styles.label}>{text(locale, 'Reason', '原因')}</span>
          <span className={styles.reason}>{reason}</span>
        </div>
      )}

      {!terminal && task.canResume && !resumeAllowed && (
        <div className={styles.reasonRow} role="status">
          <span className={styles.label}>{text(locale, 'Resume blocked', '暂不能恢复')}</span>
          <span className={styles.reason}>
            {resumeBlockedReason || text(locale, 'Resume is blocked by robot state', '机器人状态阻止恢复')}
          </span>
        </div>
      )}

      {!terminal && (
        <div className={styles.actions}>
          {task.canPause && (
            <button
              type="button"
              className={styles.pauseButton}
              onClick={() => void requestPause()}
              disabled={pendingAction !== null || cancelState !== 'idle'}
              title={text(locale, 'Request a confirmed stop while keeping this task resumable', '请求确认停车，并保留任务以便恢复')}
            >
              <Pause size={13} aria-hidden="true" />
              {pendingAction !== 'pause'
                ? text(locale, 'Pause', '暂停')
                : pendingState === 'requested'
                  ? text(locale, 'Waiting for stop confirmation...', '等待停稳确认...')
                  : text(locale, 'Requesting pause...', '正在请求暂停...')}
            </button>
          )}
          {task.canResume && (
            <button
              type="button"
              className={styles.resumeButton}
              onClick={() => void requestResume()}
              disabled={pendingAction !== null || cancelState !== 'idle' || !resumeAllowed}
              title={resumeAllowed
                ? text(locale, 'Resume the same task after native validation', '通过原生校验后恢复同一任务')
                : resumeBlockedReason || text(locale, 'Resume is blocked by robot state', '机器人状态阻止恢复')}
            >
              <Play size={13} aria-hidden="true" />
              {pendingAction !== 'resume'
                ? text(locale, 'Resume', '恢复')
                : pendingState === 'requested'
                  ? text(locale, 'Rechecking safety...', '正在重新检查安全状态...')
                  : text(locale, 'Requesting resume...', '正在请求恢复...')}
            </button>
          )}
          <button
            type="button"
            className={styles.cancelButton}
            onClick={() => void requestCancel()}
            disabled={cancelState !== 'idle'}
          >
            <Ban size={13} aria-hidden="true" />
            {cancelState === 'requested'
              ? text(locale, 'Waiting for stop...', '等待停车确认...')
              : cancelState === 'requesting'
                ? text(locale, 'Requesting...', '请求中...')
                : text(locale, 'Cancel task', '取消任务')}
          </button>
        </div>
      )}

      <details className={styles.details}>
        <summary>{text(locale, 'Technical details', '技术详情')}</summary>
        <div className={styles.meta}>
          <span>{text(locale, 'Task ID', '任务 ID')} <code>{identity.task_id}</code></span>
          <span className={styles.freshness}>
            <Clock3 size={11} aria-hidden="true" />
            {text(locale, 'Updated', '更新于')} {freshness}
          </span>
          <span>{text(locale, 'Raw reason', '原始原因')} <code>{rawReason}</code></span>
        </div>
      </details>
    </aside>
  )
  return createPortal(card, container ?? document.body)
}
