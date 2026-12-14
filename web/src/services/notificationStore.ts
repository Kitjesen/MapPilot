import type { Locale } from '../i18n.ts'
import type { AppNotification, NotificationKind } from '../types'

export const NOTIFICATION_STORAGE_KEY = 'lingtu.notifications.v1'
export const MAX_NOTIFICATIONS = 30
export const NOTIFICATION_DEDUP_MS = 15_000

const VALID_KINDS = new Set<NotificationKind>(['success', 'error', 'info', 'warn'])

/** Only high-signal events (alerts, errors, completed results) enter the Bell inbox; transient info toasts go to logs only. */
export function shouldRecordNotification(kind: NotificationKind): boolean {
  return kind !== 'info'
}

function isValidNotification(value: unknown): value is AppNotification {
  if (!value || typeof value !== 'object') return false
  const item = value as Record<string, unknown>
  return typeof item.id === 'string'
    && item.id.length > 0
    && typeof item.message === 'string'
    && item.message.length > 0
    && typeof item.kind === 'string'
    && VALID_KINDS.has(item.kind as NotificationKind)
    && typeof item.createdAt === 'number'
    && Number.isFinite(item.createdAt)
    && typeof item.updatedAt === 'number'
    && Number.isFinite(item.updatedAt)
    && typeof item.count === 'number'
    && Number.isFinite(item.count)
    && item.count >= 1
    && typeof item.read === 'boolean'
    && (item.source === 'action' || item.source === 'alert')
}

export function loadNotifications(storage?: Pick<Storage, 'getItem'> | null): AppNotification[] {
  const target = storage ?? (typeof window !== 'undefined' ? window.localStorage : null)
  if (!target) return []
  try {
    const raw = target.getItem(NOTIFICATION_STORAGE_KEY)
    if (!raw) return []
    const parsed: unknown = JSON.parse(raw)
    if (!Array.isArray(parsed)) return []
    return parsed.filter(isValidNotification).slice(0, MAX_NOTIFICATIONS)
  } catch {
    return []
  }
}

export function saveNotifications(
  items: readonly AppNotification[],
  storage?: Pick<Storage, 'setItem'> | null,
): void {
  const target = storage ?? (typeof window !== 'undefined' ? window.localStorage : null)
  if (!target) return
  try {
    target.setItem(NOTIFICATION_STORAGE_KEY, JSON.stringify(items.slice(0, MAX_NOTIFICATIONS)))
  } catch {
    // Ignore storage quota / private-mode write errors.
  }
}

export function recordNotification(
  current: readonly AppNotification[],
  entry: {
    message: string
    kind: NotificationKind
    source?: 'action' | 'alert'
    now?: number
  },
): AppNotification[] {
  const message = entry.message.trim()
  if (!message) return [...current]
  const now = entry.now ?? Date.now()
  const source = entry.source ?? 'action'
  const dupIndex = current.findIndex(
    item => item.message === message
      && item.kind === entry.kind
      && now - item.updatedAt <= NOTIFICATION_DEDUP_MS,
  )
  if (dupIndex >= 0) {
    const matched = current[dupIndex]
    const updated: AppNotification = { ...matched, count: matched.count + 1, updatedAt: now, read: false }
    return [updated, ...current.slice(0, dupIndex), ...current.slice(dupIndex + 1)]
  }
  const id = `n-${now.toString(36)}-${Math.random().toString(36).slice(2, 7)}`
  const created: AppNotification = {
    id,
    message,
    kind: entry.kind,
    createdAt: now,
    updatedAt: now,
    count: 1,
    read: false,
    source,
  }
  return [created, ...current].slice(0, MAX_NOTIFICATIONS)
}

export function markAllNotificationsRead(items: readonly AppNotification[]): AppNotification[] {
  let changed = false
  const next = items.map(item => {
    if (item.read) return item
    changed = true
    return { ...item, read: true }
  })
  return changed ? next : [...items]
}

export function markNotificationRead(items: readonly AppNotification[], id: string): AppNotification[] {
  let changed = false
  const next = items.map(item => {
    if (item.id !== id || item.read) return item
    changed = true
    return { ...item, read: true }
  })
  return changed ? next : [...items]
}

export function removeNotification(items: readonly AppNotification[], id: string): AppNotification[] {
  return items.filter(item => item.id !== id)
}

function pad2(n: number): string {
  return n < 10 ? `0${n}` : String(n)
}

export function formatNotificationTime(ts: number, now: number, locale: Locale): string {
  const diffSec = Math.max(0, Math.floor((now - ts) / 1000))
  if (diffSec < 60) return locale === 'zh' ? '刚刚' : 'Just now'
  const diffMin = Math.floor(diffSec / 60)
  if (diffMin < 60) return locale === 'zh' ? `${diffMin} 分钟前` : `${diffMin}m ago`
  const date = new Date(ts)
  const today = new Date(now)
  const hhmm = `${pad2(date.getHours())}:${pad2(date.getMinutes())}`
  if (
    date.getFullYear() === today.getFullYear()
    && date.getMonth() === today.getMonth()
    && date.getDate() === today.getDate()
  ) {
    return hhmm
  }
  return `${pad2(date.getMonth() + 1)}-${pad2(date.getDate())} ${hhmm}`
}
