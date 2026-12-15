import { useRef, type KeyboardEvent, type PointerEvent, type ReactNode } from 'react'

interface Props {
  'aria-label': string
  className: string
  children: ReactNode
}

export function SegmentedControl({ 'aria-label': label, className, children }: Props) {
  const drag = useRef<{ id: number; x: number; y: number; index?: number } | null>(null)

  function move(event: PointerEvent<HTMLDivElement>) {
    const start = drag.current
    if (!start || event.pointerId !== start.id) return
    const track = event.currentTarget
    if (start.index === undefined) {
      const dx = Math.abs(event.clientX - start.x)
      if (dx < 6 || dx < Math.abs(event.clientY - start.y)) return
      // Leave taps to the native button. Capture only after a horizontal drag begins.
      track.setPointerCapture(start.id)
      track.dataset.sliding = ''
    }
    const { left, width } = track.getBoundingClientRect()
    const count = track.childElementCount
    const index = (event.clientX - left) * count / width - 0.5
    start.index = Math.max(0, Math.min(count - 1, index))
    track.style.setProperty('--index', String(start.index))
  }

  function release(event: PointerEvent<HTMLDivElement>) {
    const start = drag.current
    if (!start || event.pointerId !== start.id) return
    drag.current = null
    if (start.index === undefined) return
    const track = event.currentTarget
    delete track.dataset.sliding
    track.style.removeProperty('--index')
    if (event.type !== 'pointerup') return
    const button = track.children[Math.round(start.index)] as HTMLButtonElement
    button.focus({ preventScroll: true })
    button.click()
  }

  function select(event: KeyboardEvent<HTMLDivElement>) {
    const buttons = [...event.currentTarget.querySelectorAll('button')]
    const index = buttons.indexOf(event.target as HTMLButtonElement)
    let next: number
    switch (event.key) {
      case 'ArrowLeft': next = Math.max(0, index - 1); break
      case 'ArrowRight': next = Math.min(buttons.length - 1, index + 1); break
      case 'Home': next = 0; break
      case 'End': next = buttons.length - 1; break
      default: return
    }
    event.preventDefault()
    event.stopPropagation()
    buttons[next].focus({ preventScroll: true })
    buttons[next].click()
  }

  return (
    <div className={className} role="group" aria-label={label}
      onKeyDown={select}
      onPointerDown={event => {
        if (event.isPrimary && event.button === 0) {
          drag.current = { id: event.pointerId, x: event.clientX, y: event.clientY }
        }
      }}
      onPointerLeave={event => {
        if (!event.currentTarget.hasPointerCapture(event.pointerId)) release(event)
      }}
      onPointerMove={move} onPointerUp={release} onPointerCancel={release}>
      {children}
    </div>
  )
}
