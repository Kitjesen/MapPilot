import { useEffect, useRef, useState, type KeyboardEvent as ReactKeyboardEvent, type PointerEvent as ReactPointerEvent } from 'react'
import { ChevronRight, ShieldAlert } from 'lucide-react'
import { text, type Locale } from '../i18n'
import styles from './SlideReleaseModal.module.css'

const RELEASE_THRESHOLD = 0.88
const THUMB_SIZE_PX = 42
const TRACK_PADDING_PX = 4

export interface SlideReleaseModalProps {
  open: boolean
  locale: Locale
  disabled?: boolean
  disabledReason?: string
  onConfirm: () => void
  onCancel: () => void
}

export function SlideReleaseModal({
  open,
  locale,
  disabled = false,
  disabledReason = '',
  onConfirm,
  onCancel,
}: SlideReleaseModalProps) {
  const dialogRef = useRef<HTMLDialogElement>(null)
  const cancelBtnRef = useRef<HTMLButtonElement>(null)
  const backdropDownRef = useRef(false)
  const trackRef = useRef<HTMLDivElement>(null)
  const thumbRef = useRef<HTMLDivElement>(null)
  const fillRef = useRef<HTMLDivElement>(null)
  const labelRef = useRef<HTMLSpanElement>(null)
  const dragRef = useRef<{ pointerId: number; startX: number; maxX: number; currentX: number } | null>(null)
  const [dragging, setDragging] = useState(false)
  const [released, setReleased] = useState(false)
  const [prevOpen, setPrevOpen] = useState(open)
  if (open !== prevOpen) {
    setPrevOpen(open)
    if (open) {
      setDragging(false)
      setReleased(false)
    }
  }

  const applyProgress = (offsetPx: number, maxX: number) => {
    const ratio = maxX > 0 ? Math.max(0, Math.min(1, offsetPx / maxX)) : 0
    if (thumbRef.current) thumbRef.current.style.transform = `translate3d(${offsetPx}px, 0, 0)`
    if (fillRef.current) fillRef.current.style.transform = `scaleX(${Math.max(0.001, ratio)})`
    if (labelRef.current) labelRef.current.style.opacity = `${Math.max(0, 1 - ratio * 1.65)}`
  }

  useEffect(() => {
    const dialog = dialogRef.current
    if (!dialog) return
    if (open && !dialog.open) {
      const previousFocus = document.activeElement instanceof HTMLElement ? document.activeElement : null
      dragRef.current = null
      applyProgress(0, 1)
      dialog.showModal()
      cancelBtnRef.current?.focus()
      return () => {
        if (dialog.open) dialog.close()
        if (previousFocus?.isConnected) previousFocus.focus()
      }
    } else if (!open && dialog.open) {
      dialog.close()
    }
    return undefined
  }, [open])

  if (!open) return null

  const triggerRelease = (maxX: number) => {
    dragRef.current = null
    setDragging(false)
    setReleased(true)
    applyProgress(maxX, maxX)
    onConfirm()
  }

  const handlePointerDown = (event: ReactPointerEvent<HTMLDivElement>) => {
    if (disabled || released || event.button !== 0) return
    const track = trackRef.current
    if (!track) return
    const maxX = Math.max(1, track.clientWidth - THUMB_SIZE_PX - TRACK_PADDING_PX * 2)
    dragRef.current = { pointerId: event.pointerId, startX: event.clientX, maxX, currentX: 0 }
    setDragging(true)
    event.currentTarget.setPointerCapture(event.pointerId)
  }

  const handlePointerMove = (event: ReactPointerEvent<HTMLDivElement>) => {
    const drag = dragRef.current
    if (!drag || drag.pointerId !== event.pointerId) return
    const nextX = Math.max(0, Math.min(drag.maxX, event.clientX - drag.startX))
    drag.currentX = nextX
    applyProgress(nextX, drag.maxX)
    if (nextX / drag.maxX >= RELEASE_THRESHOLD) {
      if (event.currentTarget.hasPointerCapture(event.pointerId)) {
        event.currentTarget.releasePointerCapture(event.pointerId)
      }
      triggerRelease(drag.maxX)
    }
  }

  const handlePointerUp = (event: ReactPointerEvent<HTMLDivElement>) => {
    const drag = dragRef.current
    if (!drag || drag.pointerId !== event.pointerId) return
    if (event.currentTarget.hasPointerCapture(event.pointerId)) {
      event.currentTarget.releasePointerCapture(event.pointerId)
    }
    if (drag.currentX / drag.maxX >= RELEASE_THRESHOLD) {
      triggerRelease(drag.maxX)
    } else {
      dragRef.current = null
      setDragging(false)
      applyProgress(0, drag.maxX)
    }
  }

  const handleTrackKeyDown = (event: ReactKeyboardEvent<HTMLDivElement>) => {
    if (event.key === ' ') {
      event.preventDefault()
      onCancel()
      return
    }
    if (disabled || released) return
    if (event.key === 'End') {
      event.preventDefault()
      const track = trackRef.current
      const maxX = Math.max(1, (track?.clientWidth ?? 260) - THUMB_SIZE_PX - TRACK_PADDING_PX * 2)
      triggerRelease(maxX)
    }
  }

  const isOutsideDialog = (dialog: HTMLDialogElement, clientX: number, clientY: number) => {
    const bounds = dialog.getBoundingClientRect()
    return clientX < bounds.left || clientX > bounds.right
      || clientY < bounds.top || clientY > bounds.bottom
  }

  return (
    <dialog
      ref={dialogRef}
      className={styles.dialog}
      data-slide-release="true"
      aria-modal="true"
      aria-labelledby="slide-release-title"
      onCancel={event => { event.preventDefault(); onCancel() }}
      onPointerDown={event => {
        backdropDownRef.current = event.target === dialogRef.current
          && isOutsideDialog(event.currentTarget, event.clientX, event.clientY)
      }}
      onClick={event => {
        const startedOnBackdrop = backdropDownRef.current
        backdropDownRef.current = false
        if (!startedOnBackdrop || event.target !== dialogRef.current) return
        if (isOutsideDialog(event.currentTarget, event.clientX, event.clientY)) onCancel()
      }}
    >
      <div className={styles.header}>
        <span className={styles.iconWrap} aria-hidden="true">
          <ShieldAlert size={17} />
        </span>
        <h3 id="slide-release-title" className={styles.title}>
          {text(locale, 'Release E-Stop', '解除急停')}
        </h3>
      </div>

      <p className={styles.body}>
        {text(
          locale,
          'Robot remains stationary after release. Prior tasks do not auto-resume.',
          '解除后机器人保持静止，旧任务不会自动恢复。',
        )}
      </p>

      {disabledReason && <p className={styles.blocked} role="status">{disabledReason}</p>}

      <div
        ref={trackRef}
        className={styles.track}
        data-dragging={dragging || undefined}
        data-released={released || undefined}
        data-disabled={disabled || undefined}
        role="slider"
        tabIndex={disabled ? -1 : 0}
        aria-label={text(locale, 'Slide right to release emergency stop', '向右滑动解除急停')}
        aria-valuemin={0}
        aria-valuemax={100}
        aria-valuenow={released ? 100 : 0}
        aria-disabled={disabled}
        onKeyDown={handleTrackKeyDown}
      >
        <div ref={fillRef} className={styles.fill} aria-hidden="true" />
        <span ref={labelRef} className={styles.trackLabel}>
          {released
            ? text(locale, 'Released', '已提交解除')
            : text(locale, 'Slide right to release', '向右滑动解除')}
        </span>
        <div
          ref={thumbRef}
          className={styles.thumb}
          onPointerDown={handlePointerDown}
          onPointerMove={handlePointerMove}
          onPointerUp={handlePointerUp}
          onPointerCancel={handlePointerUp}
        >
          <ChevronRight size={18} aria-hidden="true" />
        </div>
      </div>

      <div className={styles.actions}>
        <button ref={cancelBtnRef} type="button" className={styles.cancelBtn} onClick={onCancel}>
          {text(locale, 'Cancel', '取消')}
        </button>
      </div>
    </dialog>
  )
}
