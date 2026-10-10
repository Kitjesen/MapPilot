import { createPortal } from 'react-dom'
import { useCallback, useEffect, useRef, useState, type PointerEvent as ReactPointerEvent } from 'react'
import { Activity, Box, Check, ChevronDown, ChevronUp, Gamepad2, GripVertical, ListChecks, Map, Navigation, Settings, SlidersHorizontal, Square, Workflow } from 'lucide-react'
import type { SSEState, Tab } from '../types'
import { isObservationMode } from '../services/observationMode.ts'
import { SettingsMenu } from './SettingsMenu'
import { loadLayouts, saveLayouts } from './floatingWidgetLayout'
import type { ResolvedTheme, Theme } from './useTheme'
import { text, type Locale } from '../i18n'
import styles from './Topbar.module.css'

const WORKSPACE_PAGES = [
  { key: 'scene', en: 'Scene', zh: '现场', icon: Box },
  { key: 'console', en: 'Control', zh: '控制台', icon: Gamepad2 },
  { key: 'map', en: 'Maps', zh: '地图', icon: Map },
  { key: 'inspection', en: 'Tasks', zh: '巡检任务', icon: ListChecks },
  { key: 'slam', en: 'Localization', zh: '定位诊断', icon: Activity },
  { key: 'dataflow', en: 'Data', zh: '数据诊断', icon: Workflow },
  { key: 'planner', en: 'Planning', zh: '规划参数', icon: SlidersHorizontal },
] as const
interface TopbarProps {
  sseState: SSEState
  activeTab: Tab
  onTabChange: (tab: Tab) => void
  theme: Theme
  resolvedTheme: ResolvedTheme
  onThemeChange: (theme: Theme) => void
  locale: Locale
  onLocaleChange: (locale: Locale) => void
  onStop: () => void
}
export function Topbar(props: TopbarProps) {
  const { sseState, activeTab, onTabChange, locale } = props
  const [settingsOpen, setSettingsOpen] = useState(false)
  // Keep the scene uncluttered on entry; hover or click the circle to reveal controls.
  const [collapsed, setCollapsed] = useState(true)
  const [hoverPreview, setHoverPreview] = useState(false)
  const [dragging, setDragging] = useState(false)
  const [position, setPosition] = useState(() => {
    const layout = loadLayouts().operatorDock
    return { x: layout?.x ?? 16, y: layout?.y ?? 14 }
  })
  const dragRef = useRef<{ startX: number; startY: number; originX: number; originY: number; moved: boolean } | null>(null)
  const suppressClickRef = useRef(false)
  const workspaceMenu = useRef<HTMLDetailsElement>(null)
  const closeSettings = useCallback(() => setSettingsOpen(false), [])
  const observe = isObservationMode()
  const currentPage = WORKSPACE_PAGES.find(page => page.key === activeTab) ?? WORKSPACE_PAGES[0]
  const dockOpen = !collapsed || hoverPreview

  const clampPosition = useCallback((x: number, y: number) => {
    const width = dockOpen ? 920 : 54
    return {
      x: Math.max(8, Math.min(Math.max(8, window.innerWidth - width), x)),
      y: Math.max(8, Math.min(Math.max(8, window.innerHeight - 92), y)),
    }
  }, [dockOpen])

  const beginDrag = useCallback((event: ReactPointerEvent<HTMLElement>) => {
    const target = event.target as HTMLElement
    if (event.button !== 0 || !target.closest('[data-dock-drag]')) return
    dragRef.current = {
      startX: event.clientX,
      startY: event.clientY,
      originX: position.x,
      originY: position.y,
      moved: false,
    }
    event.currentTarget.setPointerCapture?.(event.pointerId)
    setDragging(true)
  }, [position.x, position.y])

  const moveDrag = useCallback((event: ReactPointerEvent<HTMLElement>) => {
    const drag = dragRef.current
    if (!drag) return
    const dx = event.clientX - drag.startX
    const dy = event.clientY - drag.startY
    if (Math.hypot(dx, dy) > 3) drag.moved = true
    if (drag.moved) setPosition(clampPosition(drag.originX + dx, drag.originY + dy))
  }, [clampPosition])

  const endDrag = useCallback(() => {
    const drag = dragRef.current
    if (drag?.moved) suppressClickRef.current = true
    else if (collapsed) setCollapsed(false)
    dragRef.current = null
    setDragging(false)
  }, [collapsed])

  useEffect(() => {
    const layouts = loadLayouts()
    saveLayouts({
      ...layouts,
      operatorDock: { x: position.x, y: position.y, w: collapsed ? 54 : 920, h: collapsed ? 54 : 52, z: 20 },
    })
  }, [collapsed, position])

  useEffect(() => {
    const onResize = () => setPosition(value => clampPosition(value.x, value.y))
    window.addEventListener('resize', onResize)
    return () => window.removeEventListener('resize', onResize)
  }, [clampPosition])

  useEffect(() => {
    const dismissOutside = (event: PointerEvent) => {
      const menu = workspaceMenu.current
      if (menu?.open && !menu.contains(event.target as Node)) menu.open = false
    }
    const dismissEscape = (event: KeyboardEvent) => {
      const menu = workspaceMenu.current
      if (event.key === 'Escape' && menu?.open) {
        menu.open = false
        menu.querySelector('summary')?.focus()
      }
    }
    document.addEventListener('pointerdown', dismissOutside)
    document.addEventListener('keydown', dismissEscape)
    return () => {
      document.removeEventListener('pointerdown', dismissOutside)
      document.removeEventListener('keydown', dismissEscape)
    }
  }, [])

  const dockPosition = clampPosition(position.x, position.y)
  const dockStyle = { left: dockPosition.x, top: dockPosition.y }

  return (
    <>
    <header className={`${styles.topbar} ${!dockOpen ? styles.collapsed : ''} ${hoverPreview ? styles.hoverPreview : ''} ${dragging ? styles.dragging : ''}`} style={dockStyle}
      onPointerDown={beginDrag} onPointerMove={moveDrag} onPointerUp={endDrag} onPointerCancel={endDrag}
      onPointerEnter={() => { if (collapsed) setHoverPreview(true) }}
      onPointerLeave={() => { if (collapsed) setHoverPreview(false) }}
      onFocus={() => { if (collapsed) setHoverPreview(true) }}
      onBlur={event => {
        if (collapsed && !event.currentTarget.contains(event.relatedTarget as Node | null)) setHoverPreview(false)
      }}>
      <button className={styles.collapseButton} data-dock-drag
        aria-label={text(locale, 'Expand controls', '展开操作坞')}
        title={text(locale, 'Expand controls', '展开操作坞')}
        onClick={() => {
          if (suppressClickRef.current) {
            suppressClickRef.current = false
            return
          }
          setCollapsed(false)
          setHoverPreview(false)
        }}>
        <Navigation size={21} strokeWidth={1.8} aria-hidden="true" />
      </button>
      <div className={styles.dockContent}>
        <span className={styles.dragHandle} data-dock-drag title={text(locale, 'Drag controls', '拖动操作坞')} aria-hidden="true">
          <GripVertical size={13} />
        </span>
        <button className={styles.logo} onClick={() => {
          if (activeTab === 'scene') setCollapsed(true)
          else onTabChange('scene')
        }}
          aria-label={text(locale, activeTab === 'scene' ? 'LingTu — collapse controls' : 'LingTu — return to scene', activeTab === 'scene' ? 'LingTu · 收起操作坞' : 'LingTu · 返回现场')}
          title={text(locale, activeTab === 'scene' ? 'Collapse controls' : 'Return to scene', activeTab === 'scene' ? '收起操作坞' : '返回现场')}>
          <Navigation size={24} strokeWidth={1.8} aria-hidden="true" />
        </button>
        <nav className={styles.workspace} aria-label={text(locale, 'Workspace', '工作区')}>
        {observe ? <span className={styles.viewLabel}>{text(locale, 'Scene', '现场')}</span> : (<>
          <details ref={workspaceMenu} className={styles.workspaceMenu} name="lingtu-menu"
            onBlur={event => {
              if (event.relatedTarget && !event.currentTarget.contains(event.relatedTarget)) event.currentTarget.open = false
            }}
            onKeyDown={event => {
              const menu = event.currentTarget
              const buttons = [...menu.querySelectorAll<HTMLButtonElement>('[role="menuitem"]')]
              const index = buttons.indexOf(document.activeElement as HTMLButtonElement)
              if (['ArrowDown', 'ArrowUp', 'Home', 'End'].includes(event.key)) {
                event.preventDefault()
                menu.open = true
                const next = event.key === 'Home' ? 0 : event.key === 'End' ? buttons.length - 1
                  : index < 0 ? event.key === 'ArrowDown' ? 0 : buttons.length - 1
                    : (index + (event.key === 'ArrowDown' ? 1 : -1) + buttons.length) % buttons.length
                buttons[next]?.focus()
              }
            }}>
            <summary className={styles.workspaceTrigger} aria-haspopup="menu"
              aria-label={text(locale, `Switch workspace: ${currentPage.en}`, `切换工作区：${currentPage.zh}`)}>
              <currentPage.icon size={15} strokeWidth={1.7} />
              <span>{text(locale, currentPage.en, currentPage.zh)}</span>
              <ChevronDown size={13} />
            </summary>
            <div className={styles.workspacePanel} role="menu" aria-label={text(locale, 'Choose workspace', '选择工作区')}>
              {WORKSPACE_PAGES.map((page, index) => <div key={page.key}>
                {index === 4 && <div className={styles.groupLabel}>{text(locale, 'Diagnostics', '诊断与调试')}</div>}
                <button role="menuitem" aria-current={activeTab === page.key ? 'page' : undefined}
                  onClick={() => {
                    onTabChange(page.key)
                    if (workspaceMenu.current) {
                      workspaceMenu.current.open = false
                      workspaceMenu.current.querySelector('summary')?.focus()
                    }
                  }}>
                  <page.icon size={16} strokeWidth={1.6} />
                  <span>{text(locale, page.en, page.zh)}</span>
                  {activeTab === page.key && <Check size={14} />}
                </button>
              </div>)}
            </div>
          </details>
        </>)}
        </nav>
        <div className={styles.right}>
        <span className={sseState.connected ? styles.online : styles.offline} role="status"
          title={text(locale, 'Realtime connection', '实时连接状态')}>
          {sseState.connected ? text(locale, 'Connected', '已连接') : text(locale, 'Disconnected', '未连接')}
        </span>
        {observe ? <a className={styles.pageButton} href="/" title={text(locale, 'Open goal selection; no motion until you confirm a goal', '打开选点工作区，确认目标后才会运动')}>
          <Navigation size={16} />{text(locale, 'Navigate', '进入导航')}
        </a> : (
          <button className={styles.stop} onClick={props.onStop} title={text(locale, 'Emergency stop', '紧急停止机器人')}>
            <Square size={11} fill="currentColor" />{text(locale, 'Stop', '停止')}
          </button>
        )}
        {sseState.safetyState?.estop && <span className={styles.estop}>{text(locale, 'E-stop active', '急停中')}</span>}
        <button className={styles.iconButton} aria-label={text(locale, 'Settings', '设置')}
          aria-expanded={settingsOpen} onClick={() => setSettingsOpen(value => !value)}><Settings size={18} strokeWidth={1.7} /></button>
        <button className={styles.iconButton} aria-label={text(locale, 'Collapse controls', '收起操作坞')}
          title={text(locale, 'Collapse controls', '收起操作坞')}
          onClick={() => setCollapsed(true)}><ChevronUp size={18} strokeWidth={1.7} /></button>
        </div>
        <SettingsMenu open={settingsOpen} onClose={closeSettings}
          theme={props.theme} resolvedTheme={props.resolvedTheme} onThemeChange={props.onThemeChange}
          locale={locale} onLocaleChange={props.onLocaleChange} />
      </div>
      <div id="scene-actions-slot" className={styles.sceneActionsSlot}
        aria-label={text(locale, 'Scene actions', '现场操作')} />
    </header>
      {!observe && createPortal(<button className={styles.collapsedStop} onClick={props.onStop}
        aria-label={text(locale, 'Emergency stop', '紧急停止机器人')}
        title={text(locale, 'Emergency stop', '紧急停止机器人')}>
        <Square size={16} fill="currentColor" aria-hidden="true" />{text(locale, 'Stop', '停止')}
      </button>, document.body)}
    </>
  )
}
