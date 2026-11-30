import { memo, useEffect, useMemo, useRef, useState } from 'react'
import { X } from 'lucide-react'
import { text, type Locale } from '../i18n'
import type { NavigationStatusResponse, SSEState } from '../types'
import { deriveSystemAlerts, pruneDismissedAlerts, type SystemAlert } from '../services/systemAlerts.ts'
import styles from './SystemAlertStrip.module.css'

export interface SystemAlertStripProps {
  sseState: SSEState
  liveNavigation: NavigationStatusResponse | null
  localNowS: number
  locale: Locale
  observe: boolean
  hidden?: boolean
  canResetEstop: boolean
  onResetEstop: () => void
  onAlertsActivated?: (alerts: SystemAlert[]) => void
}

export const SystemAlertStrip = memo(function SystemAlertStrip({
  sseState,
  liveNavigation,
  localNowS,
  locale,
  observe,
  hidden = false,
  canResetEstop,
  onResetEstop,
  onAlertsActivated,
}: SystemAlertStripProps) {
  const [dismissed, setDismissed] = useState<Record<string, true>>({})
  const seenAlertIdsRef = useRef<Set<string>>(new Set())
  const alerts = useMemo(
    () => deriveSystemAlerts(sseState, liveNavigation, localNowS, locale),
    [sseState, liveNavigation, localNowS, locale],
  )
  const activeAlertKey = alerts.map(alert => alert.id).join('\0')
  const [prevAlertKey, setPrevAlertKey] = useState(activeAlertKey)
  if (prevAlertKey !== activeAlertKey) {
    setPrevAlertKey(activeAlertKey)
    setDismissed(prev => pruneDismissedAlerts(prev, alerts.map(alert => alert.id)))
  }
  useEffect(() => {
    const currentIds = new Set(alerts.map(alert => alert.id))
    const newlyActive = alerts.filter(alert => !seenAlertIdsRef.current.has(alert.id))
    seenAlertIdsRef.current = currentIds
    if (newlyActive.length > 0) onAlertsActivated?.(newlyActive)
  }, [alerts, onAlertsActivated])
  const visible = alerts.filter(alert => !alert.dismissible || !dismissed[alert.id])
  if (hidden || visible.length === 0) return null

  return (
    <div
      className={styles.strip}
      data-system-alerts="true"
      role="status"
      aria-live="polite"
      aria-label={text(locale, 'System alerts', '状态告警')}
    >
      {visible.map(alert => (
        <div key={alert.id} className={styles.item} data-severity={alert.severity}>
          <span className={styles.dot} aria-hidden="true" />
          <span className={styles.label}>{alert.label}</span>
          {alert.action === 'reset_estop' && !observe && canResetEstop && (
            <button type="button" className={styles.actionBtn} onClick={onResetEstop}>
              {text(locale, 'Release', '解除急停')}
            </button>
          )}
          {alert.dismissible && (
            <button type="button" className={styles.dismissBtn}
              aria-label={text(locale, 'Dismiss alert', '忽略告警')}
              onClick={() => setDismissed(prev => ({ ...prev, [alert.id]: true }))}>
              <X size={12} aria-hidden="true" />
            </button>
          )}
        </div>
      ))}
    </div>
  )
})
