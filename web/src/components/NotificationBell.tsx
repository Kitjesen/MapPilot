import { memo, useEffect, useRef, useState } from 'react'
import { createPortal } from 'react-dom'
import { AlertCircle, AlertTriangle, ArrowRight, Bell, Check, FileText, X } from 'lucide-react'
import { text, type Locale } from '../i18n'
import type { AppNotification, NotificationKind } from '../types'
import { formatNotificationTime } from '../services/notificationStore.ts'
import styles from './NotificationBell.module.css'

export interface NotificationBellProps {
  notifications: readonly AppNotification[]
  unreadCount: number
  locale: Locale
  nowMs: number
  variant?: 'inline' | 'standalone'
  onMarkAllRead: () => void
  onMarkRead: (id: string) => void
  onRemove: (id: string) => void
  onClearAll: () => void
  onOpenLogs?: () => void
}

function kindIcon(kind: NotificationKind) {
  if (kind === 'success') return <Check size={14} strokeWidth={2.4} aria-hidden="true" />
  if (kind === 'error') return <AlertTriangle size={14} strokeWidth={2.1} aria-hidden="true" />
  if (kind === 'warn') return <AlertCircle size={14} strokeWidth={2.1} aria-hidden="true" />
  return <Bell size={13} strokeWidth={2} aria-hidden="true" />
}

export const NotificationBell = memo(function NotificationBell({
  notifications,
  unreadCount,
  locale,
  nowMs,
  variant = 'inline',
  onMarkAllRead,
  onMarkRead,
  onRemove,
  onClearAll,
  onOpenLogs,
}: NotificationBellProps) {
  const [open, setOpen] = useState(false)
  const triggerRef = useRef<HTMLButtonElement>(null)
  const stackRef = useRef<HTMLElement>(null)

  useEffect(() => {
    if (!open) return
    const handlePointerDown = (event: PointerEvent) => {
      const target = event.target as Node
      if (triggerRef.current?.contains(target) || stackRef.current?.contains(target)) return
      setOpen(false)
    }
    const handleKeyDown = (event: KeyboardEvent) => {
      if (event.key !== 'Escape' || event.defaultPrevented) return
      event.preventDefault()
      event.stopPropagation()
      setOpen(false)
      triggerRef.current?.focus()
    }
    window.addEventListener('pointerdown', handlePointerDown, true)
    window.addEventListener('keydown', handleKeyDown)
    return () => {
      window.removeEventListener('pointerdown', handlePointerDown, true)
      window.removeEventListener('keydown', handleKeyDown)
    }
  }, [open])

  const handleOpenLogs = () => {
    setOpen(false)
    if (onOpenLogs) onOpenLogs()
    else window.dispatchEvent(new CustomEvent('lingtu:open-logs'))
  }

  return (
    <span className={styles.anchor}>
      <button
        ref={triggerRef}
        type="button"
        className={variant === 'standalone' ? styles.triggerStandalone : styles.triggerInline}
        data-open={open || undefined}
        data-has-unread={unreadCount > 0 || undefined}
        aria-label={unreadCount > 0
          ? text(locale, `Notifications (${unreadCount} unread)`, `通知中心（${unreadCount} 条未读）`)
          : text(locale, 'Notifications', '通知中心')}
        aria-expanded={open}
        aria-haspopup="dialog"
        title={text(locale, 'Notifications', '通知中心')}
        onClick={() => setOpen(v => !v)}
      >
        <Bell size={17} strokeWidth={1.85} aria-hidden="true" />
        {unreadCount > 0 && (
          <span className={styles.dot} aria-hidden="true" />
        )}
      </button>

      {open && createPortal(
        <section
          ref={stackRef}
          className={styles.stack}
          role="dialog"
          aria-label={text(locale, 'Notification center', '通知中心')}
          onPointerDown={event => event.stopPropagation()}
        >
          <div className={styles.stackBar}>
            <span className={styles.stackTitle}>
              {text(locale, 'Notifications', '通知')}
              {unreadCount > 0 && <span className={styles.unreadCount}>{unreadCount}</span>}
            </span>
            <div className={styles.stackActions}>
              {unreadCount > 0 && (
                <button type="button" className={styles.barPill} onClick={onMarkAllRead}>
                  {text(locale, 'Read all', '已读')}
                </button>
              )}
              {notifications.length > 0 && (
                <button type="button" className={styles.barPill} onClick={onClearAll}>
                  {text(locale, 'Clear', '清空')}
                </button>
              )}
            </div>
          </div>

          {notifications.length > 0 ? (
            <ul className={styles.list} aria-label={text(locale, 'Saved notifications', '通知列表')}>
              {notifications.map(item => (
                <li
                  key={item.id}
                  className={styles.card}
                  data-kind={item.kind}
                  data-unread={!item.read || undefined}
                  onClick={() => { if (!item.read) onMarkRead(item.id) }}
                >
                  <span className={styles.cardIcon} data-kind={item.kind}>{kindIcon(item.kind)}</span>
                  <div className={styles.cardMain}>
                    <p className={styles.cardBody}>{item.message}</p>
                    <div className={styles.cardMeta}>
                      <time className={styles.cardTime} dateTime={new Date(item.updatedAt).toISOString()}>
                        {formatNotificationTime(item.updatedAt, nowMs, locale)}
                      </time>
                      {item.count > 1 && <span className={styles.cardCount}>×{item.count}</span>}
                      {!item.read && <span className={styles.unreadDot} data-kind={item.kind} aria-label={text(locale, 'Unread', '未读')} />}
                    </div>
                  </div>
                  <button
                    type="button"
                    className={styles.cardDismiss}
                    aria-label={text(locale, 'Remove notification', '删除通知')}
                    onClick={event => {
                      event.stopPropagation()
                      onRemove(item.id)
                    }}
                  >
                    <X size={13} aria-hidden="true" />
                  </button>
                </li>
              ))}
            </ul>
          ) : (
            <div className={styles.empty}>
              <Bell size={16} strokeWidth={1.6} aria-hidden="true" />
              <span>{text(locale, 'No notifications', '暂无通知')}</span>
            </div>
          )}

          <button type="button" className={styles.logPill} onClick={handleOpenLogs}>
            <FileText size={13} aria-hidden="true" />
            <span>{text(locale, 'Runtime logs', '运行日志')}</span>
            <ArrowRight size={13} aria-hidden="true" />
          </button>
        </section>,
        document.body,
      )}
    </span>
  )
})
