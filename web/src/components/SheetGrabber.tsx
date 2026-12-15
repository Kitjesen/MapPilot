import { useRef, type PointerEvent } from 'react'

export function SheetGrabber({ onDismiss }: { onDismiss: () => void }) {
  const drag = useRef<{ id: number; y: number; time: number } | null>(null)

  function release(event: PointerEvent<HTMLDivElement>) {
    const start = drag.current
    if (!start || start.id !== event.pointerId) return
    drag.current = null
    const sheet = event.currentTarget.parentElement!
    const offset = Math.max(0, event.clientY - start.y)
    const flick = offset > 32 && event.timeStamp - start.time < 180
    const dismiss = event.type === 'pointerup' && (offset > Math.min(96, sheet.clientHeight / 4) || flick)
    const from = sheet.style.translate
    sheet.style.removeProperty('translate')
    if (!from || window.matchMedia('(prefers-reduced-motion: reduce)').matches) {
      if (dismiss) onDismiss()
      return
    }
    const motion = sheet.animate(
      [{ translate: from }, { translate: dismiss ? '0 calc(100% + 100px)' : '0 0' }],
      { duration: dismiss ? 180 : 260, easing: dismiss ? 'ease-out' : 'cubic-bezier(.2,.9,.24,1.09)' },
    )
    if (dismiss) motion.onfinish = onDismiss
  }

  return <div className="sheet-grabber" aria-hidden="true"
    onPointerDown={event => {
      if (!event.isPrimary || event.button !== 0) return
      drag.current = { id: event.pointerId, y: event.clientY, time: event.timeStamp }
      event.currentTarget.setPointerCapture(event.pointerId)
    }}
    onPointerMove={event => {
      const start = drag.current
      if (!start || start.id !== event.pointerId) return
      const dy = event.clientY - start.y
      event.currentTarget.parentElement!.style.translate = '0 ' + (dy < 0 ? dy * .1 : dy) + 'px'
    }}
    onPointerUp={release} onPointerCancel={release} onLostPointerCapture={release}
  />
}
