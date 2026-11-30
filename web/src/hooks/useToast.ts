import { useState, useCallback, useRef, useEffect, useMemo } from 'react'
import type { AppNotification, NotificationKind, Toast, ToastKind } from '../types'
import { operatorReasonMessage } from '../services/navigationStatus.ts'
import {
  loadNotifications,
  markAllNotificationsRead,
  markNotificationRead,
  recordNotification,
  removeNotification as dropNotification,
  saveNotifications,
  shouldRecordNotification,
} from '../services/notificationStore.ts'

// Re-export types for backward compatibility
export type { ToastKind, Toast, AppNotification, NotificationKind } from '../types'

const EXIT_ANIMATION_MS = 170
const MAX_VISIBLE_TOASTS = 3

let _id = 0

function toastDurationMs(kind: ToastKind): number {
  if (kind === 'error') return 5_200
  if (kind === 'success') return 2_800
  return 3_400
}

function inferLogCategory(message: string, source: 'action' | 'alert'): string {
  if (source === 'alert' || /急停|定位|电量|雷达|连接/.test(message)) return 'safety'
  if (/路线|巡检|任务/.test(message)) return 'task'
  if (/地图|保存|删除|重命名/.test(message)) return 'asset'
  if (/模式/.test(message)) return 'mode'
  if (/目标|导航|重定位/.test(message)) return 'nav'
  return 'system'
}

function emitBackendLog(message: string, kind: NotificationKind, source: 'action' | 'alert'): void {
  if (typeof fetch !== 'function') return
  const level = kind === 'success' ? 'ok' : kind
  void fetch('/api/v1/logs', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({
      message,
      level,
      category: inferLogCategory(message, source),
      source: source === 'alert' ? 'alert' : 'web',
    }),
  }).catch(() => undefined)
}

export function operatorToastMessage(message: string): string {
  const locale = /[\u3400-\u9fff]/.test(message) ? 'zh' : 'en'
  const clean = message
    .replace(/\b(local_no_path|local_blocked|local_near_field_stop|execution_stalled|empty_path)(?::[^\s，。；;)]*)?/g, code => {
      const base = code.split(':', 1)[0]
      return operatorReasonMessage(base, locale)
    })
    .replace(/\b(native_recorder_unavailable|recorder_unavailable)\b/gi, locale === 'zh' ? '未接入录制服务' : 'Recording unavailable')
    .replace(/\b(Failed to fetch|Load failed|NetworkError[^\s，。；;]*)\b/gi, locale === 'zh' ? '服务暂未响应' : 'Service unreachable')
    .replace(/\bHTTP\s*(502|503|504)\b[^，。；;）)]*/gi, locale === 'zh' ? '服务暂未响应' : 'Service unavailable')
    .replace(/\b(AbortError|TimeoutError|timed out)\b/gi, locale === 'zh' ? '请求超时' : 'Request timed out')
    // Request IDs and planner counters help developers, but do not help an operator recover.
    .replace(/\s*[（(]\s*#?[a-f0-9]{6,}\s*[）)]\s*$/i, '')
    .replace(/\s*[（(]planner=[^）)]*points=[^）)]*[）)]\s*$/i, '')
    .replace(/[:：]\s*(服务暂未响应|请求超时)\s*$/g, '，$1')
    .replace(/\s{2,}/g, ' ')
    .trim()
  return clean
}

interface TimerEntry {
  timer: ReturnType<typeof setTimeout> | null
  startedAt: number
  remainingMs: number
}

export function useToast() {
  const [toasts, setToasts] = useState<Toast[]>([])
  const [notifications, setNotifications] = useState<AppNotification[]>(() => loadNotifications())
  const toastsRef = useRef<Toast[]>([])
  const timers = useRef<Map<number, TimerEntry>>(new Map())
  const exitTimers = useRef<Map<number, ReturnType<typeof setTimeout>>>(new Map())
  const pausedRef = useRef(false)

  const commitNotifications = useCallback((updater: (prev: AppNotification[]) => AppNotification[]) => {
    setNotifications(prev => {
      const next = updater(prev)
      saveNotifications(next)
      return next
    })
  }, [])

  const removeNow = useCallback((id: number) => {
    const entry = timers.current.get(id)
    if (entry?.timer) clearTimeout(entry.timer)
    timers.current.delete(id)
    const exitTimer = exitTimers.current.get(id)
    if (exitTimer) clearTimeout(exitTimer)
    exitTimers.current.delete(id)
    setToasts(prev => {
      const next = prev.filter(t => t.id !== id)
      toastsRef.current = next
      if (next.length === 0) pausedRef.current = false
      return next
    })
  }, [])

  const dismiss = useCallback((id: number) => {
    const entry = timers.current.get(id)
    if (entry?.timer) clearTimeout(entry.timer)
    timers.current.delete(id)
    if (exitTimers.current.has(id)) return
    setToasts(prev => {
      const next = prev.map(t => (t.id === id ? { ...t, exiting: true } : t))
      toastsRef.current = next
      return next
    })
    exitTimers.current.set(id, setTimeout(() => removeNow(id), EXIT_ANIMATION_MS))
  }, [removeNow])

  const scheduleDismiss = useCallback((id: number, delayMs: number) => {
    const existing = timers.current.get(id)
    if (existing?.timer) clearTimeout(existing.timer)
    if (pausedRef.current) {
      timers.current.set(id, { timer: null, startedAt: Date.now(), remainingMs: delayMs })
      return
    }
    const timer = setTimeout(() => dismiss(id), delayMs)
    timers.current.set(id, { timer, startedAt: Date.now(), remainingMs: delayMs })
  }, [dismiss])

  const pauseAll = useCallback(() => {
    if (pausedRef.current) return
    pausedRef.current = true
    const now = Date.now()
    timers.current.forEach((entry, id) => {
      if (entry.timer) {
        clearTimeout(entry.timer)
        const elapsed = Math.max(0, now - entry.startedAt)
        timers.current.set(id, {
          timer: null,
          startedAt: now,
          remainingMs: Math.max(400, entry.remainingMs - elapsed),
        })
      }
    })
  }, [])

  const resumeAll = useCallback(() => {
    if (!pausedRef.current) return
    pausedRef.current = false
    const now = Date.now()
    timers.current.forEach((entry, id) => {
      if (!entry.timer && !exitTimers.current.has(id)) {
        const timer = setTimeout(() => dismiss(id), entry.remainingMs)
        timers.current.set(id, { timer, startedAt: now, remainingMs: entry.remainingMs })
      }
    })
  }, [dismiss])

  const recordAlert = useCallback((message: string, kind: NotificationKind = 'warn') => {
    const cleanMessage = operatorToastMessage(message)
    if (!cleanMessage) return
    emitBackendLog(cleanMessage, kind, 'alert')
    commitNotifications(prev => recordNotification(prev, { message: cleanMessage, kind, source: 'alert' }))
  }, [commitNotifications])

  const show = useCallback((message: string, kind: ToastKind = 'info') => {
    const cleanMessage = operatorToastMessage(message)
    if (!cleanMessage) return
    const durationMs = toastDurationMs(kind)

    emitBackendLog(cleanMessage, kind, 'action')
    if (shouldRecordNotification(kind)) {
      commitNotifications(prev => recordNotification(prev, { message: cleanMessage, kind, source: 'action' }))
    }

    // Deduplicate active identical toast by bumping its badge count and refreshing its timer.
    const existing = toastsRef.current.find(t => !t.exiting && t.message === cleanMessage && t.kind === kind)
    if (existing) {
      setToasts(prev => {
        const next = prev.map(t => (
          t.id === existing.id ? { ...t, count: (t.count ?? 1) + 1, durationMs } : t
        ))
        toastsRef.current = next
        return next
      })
      scheduleDismiss(existing.id, durationMs)
      return
    }

    const id = ++_id
    setToasts(prev => {
      const next = [...prev, { id, message: cleanMessage, kind, count: 1, durationMs }]
      const trimmed = next.slice(-MAX_VISIBLE_TOASTS)
      if (next.length > MAX_VISIBLE_TOASTS) {
        for (const dropped of next.slice(0, next.length - MAX_VISIBLE_TOASTS)) {
          const entry = timers.current.get(dropped.id)
          if (entry?.timer) clearTimeout(entry.timer)
          timers.current.delete(dropped.id)
          const ex = exitTimers.current.get(dropped.id)
          if (ex) clearTimeout(ex)
          exitTimers.current.delete(dropped.id)
        }
      }
      toastsRef.current = trimmed
      return trimmed
    })
    scheduleDismiss(id, durationMs)
  }, [commitNotifications, scheduleDismiss])

  const markAllRead = useCallback(() => {
    commitNotifications(markAllNotificationsRead)
  }, [commitNotifications])

  const markRead = useCallback((id: string) => {
    commitNotifications(prev => markNotificationRead(prev, id))
  }, [commitNotifications])

  const removeNotification = useCallback((id: string) => {
    commitNotifications(prev => dropNotification(prev, id))
  }, [commitNotifications])

  const clearNotifications = useCallback(() => {
    commitNotifications(() => [])
  }, [commitNotifications])

  const unreadCount = useMemo(
    () => notifications.reduce((acc, item) => (item.read ? acc : acc + 1), 0),
    [notifications],
  )

  useEffect(() => () => {
    timers.current.forEach(entry => { if (entry.timer) clearTimeout(entry.timer) })
    exitTimers.current.forEach(t => clearTimeout(t))
  }, [])

  return {
    toasts,
    show,
    dismiss,
    pauseAll,
    resumeAll,
    notifications,
    unreadCount,
    recordAlert,
    markAllRead,
    markRead,
    removeNotification,
    clearNotifications,
  }
}
