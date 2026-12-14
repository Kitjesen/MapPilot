import { memo, useEffect, useMemo, useRef, useState, type ReactNode } from 'react'
import { Search } from 'lucide-react'
import styles from '../SceneView.module.css'

export interface PaletteCommand {
  id: string
  group: string
  label: string
  keywords?: string
  shortcut?: string
  active?: boolean
  icon?: ReactNode
  onSelect: () => void
}

interface CommandPaletteProps {
  open: boolean
  commands: readonly PaletteCommand[]
  onClose: () => void
}

function CommandPaletteDialog({
  commands,
  onClose,
}: {
  commands: readonly PaletteCommand[]
  onClose: () => void
}) {
  const [query, setQuery] = useState('')
  const [selectedIndex, setSelectedIndex] = useState(0)
  const inputRef = useRef<HTMLInputElement>(null)

  const filtered = useMemo(() => {
    const q = query.trim().toLowerCase()
    if (!q) return commands
    return commands.filter(cmd => (
      cmd.label.toLowerCase().includes(q)
      || cmd.group.toLowerCase().includes(q)
      || (cmd.keywords?.toLowerCase().includes(q) ?? false)
      || (cmd.shortcut?.toLowerCase().includes(q) ?? false)
    ))
  }, [commands, query])

  const activeIndex = filtered.length === 0 ? 0 : Math.min(selectedIndex, filtered.length - 1)

  useEffect(() => {
    const frame = requestAnimationFrame(() => inputRef.current?.focus())
    return () => cancelAnimationFrame(frame)
  }, [])

  const runCommand = (cmd: PaletteCommand | undefined) => {
    if (!cmd) return
    onClose()
    cmd.onSelect()
  }

  return (
    <div
      className={styles.paletteBackdrop}
      role="dialog"
      aria-modal="true"
      aria-label="快捷命令"
      onPointerDown={event => {
        if (event.target === event.currentTarget) onClose()
      }}
    >
      <div
        className={styles.paletteSheet}
        onKeyDown={event => {
          if (event.key === 'Escape') {
            event.preventDefault()
            event.stopPropagation()
            onClose()
          } else if (event.key === 'ArrowDown') {
            event.preventDefault()
            setSelectedIndex(() => (filtered.length ? (activeIndex + 1) % filtered.length : 0))
          } else if (event.key === 'ArrowUp') {
            event.preventDefault()
            setSelectedIndex(() => (filtered.length ? (activeIndex - 1 + filtered.length) % filtered.length : 0))
          } else if (event.key === 'Enter') {
            event.preventDefault()
            runCommand(filtered[activeIndex])
          }
        }}
      >
        <div className={styles.paletteSearchRow}>
          <Search size={15} aria-hidden="true" />
          <input
            ref={inputRef}
            type="text"
            className={styles.paletteInput}
            placeholder="搜索楼层、视角或工具…"
            value={query}
            onChange={event => {
              setQuery(event.target.value)
              setSelectedIndex(0)
            }}
          />
          <kbd className={styles.paletteKbd}>ESC</kbd>
        </div>
        <div className={styles.paletteList} role="listbox" aria-label="命令列表">
          {filtered.length === 0 ? (
            <div className={styles.paletteEmpty}>无匹配命令</div>
          ) : (
            filtered.map((cmd, idx) => (
              <button
                key={cmd.id}
                type="button"
                role="option"
                aria-selected={idx === activeIndex}
                className={styles.paletteItem}
                data-selected={idx === activeIndex || undefined}
                data-active={cmd.active || undefined}
                onMouseEnter={() => setSelectedIndex(idx)}
                onClick={() => runCommand(cmd)}
              >
                <span className={styles.paletteItemMain}>
                  {cmd.icon && <span className={styles.paletteItemIcon} aria-hidden="true">{cmd.icon}</span>}
                  <span>{cmd.label}</span>
                  <small className={styles.paletteItemGroup}>{cmd.group}</small>
                </span>
                <span className={styles.paletteItemMeta}>
                  {cmd.active && <i className={styles.paletteActiveDot} aria-hidden="true" />}
                  {cmd.shortcut && <kbd className={styles.paletteKbd}>{cmd.shortcut}</kbd>}
                </span>
              </button>
            ))
          )}
        </div>
      </div>
    </div>
  )
}

export const CommandPalette = memo(function CommandPalette({
  open,
  commands,
  onClose,
}: CommandPaletteProps) {
  if (!open) return null
  return <CommandPaletteDialog commands={commands} onClose={onClose} />
})
