import { useRef, useState, type CSSProperties, type PointerEvent as ReactPointerEvent } from 'react'
import { AlertTriangle, Check, Info, X } from 'lucide-react'
import { createPortal } from 'react-dom'
import type { Toast, ToastKind } from '../types'
import styles from './Toast.module.css'

const SWIPE_DISMISS_PX = 64
const SWIPE_VELOCITY_PX_MS = 0.45

interface ToastContainerProps {
  toasts: Toast[]
  dismiss: (id: number) => void
  onPause?: () => void
  onResume?: () => void
}

function kindClass(kind: ToastKind) {
  if (kind === 'success') return styles.toastSuccess
  if (kind === 'error') return styles.toastError
  return styles.toastInfo
}

function kindIcon(kind: ToastKind) {
  if (kind === 'success') return <Check size={13} strokeWidth={2.5} aria-hidden="true" />
  if (kind === 'error') return <AlertTriangle size={13} strokeWidth={2.2} aria-hidden="true" />
  return <Info size={13} strokeWidth={2.2} aria-hidden="true" />
}

function ToastItem({
  toast,
  depth,
  expanded,
  paused,
  dismiss,
}: {
  toast: Toast
  depth: number
  expanded: boolean
  paused: boolean
  dismiss: (id: number) => void
}) {
  const itemRef = useRef<HTMLDivElement>(null)
  const dragRef = useRef<{ pointerId: number; startX: number; lastX: number; lastMs: number; vx: number } | null>(null)
  const [swiping, setSwiping] = useState(false)

  const handlePointerDown = (event: ReactPointerEvent<HTMLDivElement>) => {
    if (event.button !== 0 || (event.target as HTMLElement | null)?.closest('button')) return
    dragRef.current = {
      pointerId: event.pointerId,
      startX: event.clientX,
      lastX: event.clientX,
      lastMs: performance.now(),
      vx: 0,
    }
    setSwiping(true)
    event.currentTarget.setPointerCapture(event.pointerId)
  }

  const handlePointerMove = (event: ReactPointerEvent<HTMLDivElement>) => {
    const drag = dragRef.current
    if (!drag || drag.pointerId !== event.pointerId || !itemRef.current) return
    const now = performance.now()
    const dt = Math.max(1, now - drag.lastMs)
    drag.vx = (event.clientX - drag.lastX) / dt
    drag.lastX = event.clientX
    drag.lastMs = now
    const dx = Math.max(-18, event.clientX - drag.startX)
    itemRef.current.style.setProperty('--swipe-x', `${dx}px`)
    itemRef.current.style.opacity = `${Math.max(0.25, 1 - Math.max(0, dx) / 180)}`
  }

  const handlePointerCancel = (event: ReactPointerEvent<HTMLDivElement>) => {
    const drag = dragRef.current
    if (!drag || drag.pointerId !== event.pointerId) return
    if (event.currentTarget.hasPointerCapture(event.pointerId)) {
      event.currentTarget.releasePointerCapture(event.pointerId)
    }
    dragRef.current = null
    setSwiping(false)
    if (itemRef.current) {
      itemRef.current.style.removeProperty('--swipe-x')
      itemRef.current.style.removeProperty('opacity')
    }
  }

  const handlePointerUp = (event: ReactPointerEvent<HTMLDivElement>) => {
    const drag = dragRef.current
    if (!drag || drag.pointerId !== event.pointerId) return
    if (event.currentTarget.hasPointerCapture(event.pointerId)) {
      event.currentTarget.releasePointerCapture(event.pointerId)
    }
    const dx = event.clientX - drag.startX
    dragRef.current = null
    setSwiping(false)
    if (dx >= SWIPE_DISMISS_PX || drag.vx >= SWIPE_VELOCITY_PX_MS) {
      dismiss(toast.id)
      return
    }
    if (itemRef.current) {
      itemRef.current.style.removeProperty('--swipe-x')
      itemRef.current.style.removeProperty('opacity')
    }
  }

  const stackDepth = Math.min(depth, 3)
  const durationMs = toast.durationMs ?? (toast.kind === 'error' ? 5_200 : 3_200)
  const repeatCount = toast.count ?? 1

  return (
    <div
      ref={itemRef}
      className={kindClass(toast.kind)}
      role={toast.kind === 'error' ? 'alert' : 'status'}
      data-depth={expanded ? '0' : String(stackDepth)}
      data-swiping={swiping || undefined}
      data-exiting={toast.exiting || undefined}
      onPointerDown={handlePointerDown}
      onPointerMove={handlePointerMove}
      onPointerUp={handlePointerUp}
      onPointerCancel={handlePointerCancel}
    >
      <span className={styles.icon}>{kindIcon(toast.kind)}</span>
      <span className={styles.msg}>{toast.message}</span>
      {repeatCount > 1 && (
        <span className={styles.count} aria-label={`重复 ${repeatCount} 次`}>×{repeatCount}</span>
      )}
      <button
        type="button"
        className={styles.close}
        onClick={() => dismiss(toast.id)}
        aria-label="关闭提示"
      >
        <X size={12} />
      </button>
      <span
        key={`${toast.id}-${repeatCount}`}
        className={styles.progress}
        data-paused={paused || undefined}
        style={{ '--toast-duration': `${durationMs}ms` } as CSSProperties}
        aria-hidden="true"
      />
    </div>
  )
}

export function ToastContainer({ toasts, dismiss, onPause, onResume }: ToastContainerProps) {
  const [expanded, setExpanded] = useState(false)
  if (toasts.length === 0) {
    if (expanded) setExpanded(false)
    return null
  }

  // Newest toast renders at the front of the 3-layer stack.
  const ordered = [...toasts].reverse()
  const isStacked = ordered.length > 1 && !expanded

  const handleEnter = () => {
    setExpanded(true)
    onPause?.()
  }

  const handleLeave = () => {
    setExpanded(false)
    onResume?.()
  }

  const handlePointerEnter = (event: ReactPointerEvent<HTMLDivElement>) => {
    if (event.pointerType !== 'mouse') return
    handleEnter()
  }

  const handlePointerLeave = (event: ReactPointerEvent<HTMLDivElement>) => {
    if (event.pointerType !== 'mouse') return
    handleLeave()
  }

  const content = (
    <div
      className={styles.container}
      data-stacked={isStacked || undefined}
      data-expanded={expanded || undefined}
      aria-live="polite"
      aria-atomic="false"
      onPointerEnter={handlePointerEnter}
      onPointerLeave={handlePointerLeave}
      onFocus={handleEnter}
      onBlur={event => {
        if (!event.currentTarget.contains(event.relatedTarget as Node | null)) handleLeave()
      }}
    >
      {ordered.map((toast, depth) => (
        <ToastItem
          key={toast.id}
          toast={toast}
          depth={depth}
          expanded={expanded}
          paused={expanded}
          dismiss={dismiss}
        />
      ))}
    </div>
  )

  return createPortal(content, document.body)
}
