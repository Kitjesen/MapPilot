import { createPortal } from 'react-dom'
import { lazy, Suspense, useCallback, useEffect, useRef, useState, type PointerEvent as ReactPointerEvent } from 'react'
import { Calendar, ChevronDown, ChevronUp, Globe2, GripVertical, Map, Navigation, Settings, Square, X } from 'lucide-react'
import type { SSEState, Tab, ToastKind } from '../types'
import type { ConversationOptions } from '../services/agentConversation.ts'
import { controlOwnerBadge, resolveControlState, type ModeSnapshot } from '../services/modeControl.ts'
import { isObservationMode } from '../services/observationMode.ts'
import { formatRelocalizationShortLabel, mapLocalizationLabel, mapLocalizationState, readRelocalizationProgress, shortMapLabel } from '../services/mapLabel.ts'
import { LingTuMark } from './LingTuMark'
import { loadLayouts, saveLayouts } from './floatingWidgetLayout'
import type { ResolvedTheme, Theme } from './useTheme'
import { text, type Locale } from '../i18n'
import styles from './Topbar.module.css'

const SettingsMenu = lazy(() => import('./SettingsMenu').then(m => ({ default: m.SettingsMenu })))
const GeographicPlannerButton = lazy(() => import('./GeographicPlanner').then(m => ({ default: m.GeographicPlannerButton })))
const InspectionPlansButton = lazy(() => import('./GeographicPlanner').then(m => ({ default: m.InspectionPlansButton })))

const INITIAL_DOCK_WIDTH = 380

interface TopbarProps {
  sseState: SSEState
  modeSnapshot?: ModeSnapshot | null
  standby?: boolean
  localNowS: number
  activeTab: Tab
  onTabChange: (tab: Tab) => void
  theme: Theme
  resolvedTheme: ResolvedTheme
  onThemeChange: (theme: Theme) => void
  locale: Locale
  onLocaleChange: (locale: Locale) => void
  onStop: () => void
  showToast: (message: string, kind?: ToastKind) => void
  agentOptions?: ConversationOptions | null
  onAgentOptionsChanged?: () => void
}
export function Topbar(props: TopbarProps) {
  const { sseState, onTabChange, locale, standby = false } = props
  const [settingsState, setSettingsState] = useState({ open: false, mounted: false })
  const settingsOpen = settingsState.open
  const settingsMounted = settingsState.mounted
  const setSettingsOpen = useCallback((open: boolean) => {
    setSettingsState(prev => ({ open, mounted: prev.mounted || open }))
  }, [])
  const [settingsTarget, setSettingsTarget] = useState<{ section: 'general' | 'system'; logsOpen: boolean; nonce: number }>({
    section: 'general',
    logsOpen: false,
    nonce: 0,
  })
  // Mouse hover reveals the dock; touch and keyboard retain the explicit toggle.
  const [collapsed, setCollapsed] = useState(true)
  const [dockMounted, setDockMounted] = useState(false)
  useEffect(() => {
    if (collapsed || dockMounted) return
    const frame = requestAnimationFrame(() => setDockMounted(true))
    return () => cancelAnimationFrame(frame)
  }, [collapsed, dockMounted])
  useEffect(() => {
    const onOpenLogs = () => {
      setSettingsTarget(prev => ({ section: 'system', logsOpen: true, nonce: prev.nonce + 1 }))
      setSettingsOpen(true)
    }
    window.addEventListener('lingtu:open-logs', onOpenLogs)
    return () => window.removeEventListener('lingtu:open-logs', onOpenLogs)
  }, [setSettingsOpen])
  const [dragging, setDragging] = useState(false)
  const [dockWidth, setDockWidth] = useState(INITIAL_DOCK_WIDTH)
  const dockRef = useRef<HTMLElement>(null)
  const collapseButtonRef = useRef<HTMLButtonElement>(null)
  const [position, setPosition] = useState(() => {
    const layout = loadLayouts().operatorDock
    return { x: layout?.x ?? 16, y: layout?.y ?? 14 }
  })
  const dragRef = useRef<{ startX: number; startY: number; originX: number; originY: number; moved: boolean; fromCollapseButton: boolean } | null>(null)
  const suppressClickRef = useRef(false)
  const suppressClickTimerRef = useRef<ReturnType<typeof setTimeout> | null>(null)
  const mapInfoMenu = useRef<HTMLDetailsElement>(null)
  const closeSettings = useCallback(() => { setSettingsOpen(false) }, [setSettingsOpen])
  const observe = isObservationMode()
  const activeMap = (props.modeSnapshot?.active_map ?? sseState.mode?.active_map ?? sseState.session?.active_map)?.trim() || null
  const mapLabel = shortMapLabel(activeMap) ?? text(locale, 'No active map', '未激活地图')
  const localizationState = mapLocalizationState(sseState, props.localNowS)
  const relocProgress = readRelocalizationProgress(sseState, props.localNowS)
  const relocalizing = localizationState === 'relocalizing' || Boolean(relocProgress?.active)
  const localizationLabel = relocalizing
    ? formatRelocalizationShortLabel(relocProgress, locale)
    : mapLocalizationLabel(localizationState, locale)
  const compactTitle = observe
    ? text(locale, 'Observation', '只读监控')
    : activeMap
      ? mapLabel
      : localizationLabel
  const controlState = sseState.connected ? resolveControlState(sseState, props.modeSnapshot) : null
  const controlBadge = controlOwnerBadge(
    sseState.safetyState?.estop ? 'estop' : controlState?.owner,
    locale,
  )
  const compactContext = [compactTitle, activeMap ? localizationLabel : null, controlBadge?.label ?? null].filter(Boolean).join(', ')
  const connectionLabel = standby ? text(locale, 'Standby', '待机')
    : sseState.connected ? text(locale, 'Connected', '已连接')
      : text(locale, 'Disconnected', '未连接')
  const connectionNotice = standby || sseState.connected ? '' : sseState.lastTruthAt
    ? text(locale, 'Reconnecting', '正在重连')
    : text(locale, 'Waiting for data', '等待连接')

  useEffect(() => {
    suppressClickRef.current = false
    if (suppressClickTimerRef.current !== null) {
      clearTimeout(suppressClickTimerRef.current)
      suppressClickTimerRef.current = null
    }
    const element = dockRef.current
    if (!element) return
    if (collapsed) for (const menu of element.querySelectorAll<HTMLDetailsElement>('details[data-hover-menu]')) menu.open = false
    const observer = new ResizeObserver(() => setDockWidth(element.getBoundingClientRect().width))
    observer.observe(element)
    return () => observer.disconnect()
  }, [collapsed])

  useEffect(() => () => {
    if (suppressClickTimerRef.current !== null) clearTimeout(suppressClickTimerRef.current)
  }, [])

  const dockHeight = useCallback((isCollapsed: boolean) => {
    if (isCollapsed) return 56
    return window.innerWidth <= 700 ? 370 : 320
  }, [])

  const clampPosition = useCallback((x: number, y: number) => {
    const width = Math.min(dockWidth, Math.max(0, window.innerWidth - 16))
    const height = dockHeight(collapsed)
    return {
      x: Math.max(8, Math.min(Math.max(8, window.innerWidth - width - 8), x)),
      y: Math.max(8, Math.min(Math.max(8, window.innerHeight - height - 8), y)),
    }
  }, [collapsed, dockHeight, dockWidth])

  const beginDrag = useCallback((event: ReactPointerEvent<HTMLElement>) => {
    const target = event.target as HTMLElement
    const handle = target.closest<HTMLElement>('[data-dock-drag]')
    if (event.button !== 0 || !handle) return
    dragRef.current = {
      startX: event.clientX,
      startY: event.clientY,
      originX: position.x,
      originY: position.y,
      moved: false,
      fromCollapseButton: handle === collapseButtonRef.current,
    }
    handle.setPointerCapture?.(event.pointerId)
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
    if (!drag) return
    if (drag.moved && drag.fromCollapseButton) {
      suppressClickRef.current = true
      if (suppressClickTimerRef.current !== null) clearTimeout(suppressClickTimerRef.current)
      suppressClickTimerRef.current = setTimeout(() => {
        suppressClickRef.current = false
        suppressClickTimerRef.current = null
      }, 0)
    }
    dragRef.current = null
    setDragging(false)
  }, [])

  useEffect(() => {
    const layouts = loadLayouts()
    const savedPosition = clampPosition(position.x, position.y)
    saveLayouts({
      ...layouts,
      operatorDock: {
        x: savedPosition.x,
        y: savedPosition.y,
        w: dockWidth,
        h: dockHeight(collapsed),
        z: 20,
      },
    })
  }, [clampPosition, collapsed, dockHeight, dockWidth, position])

  useEffect(() => {
    const onResize = () => setPosition(value => clampPosition(value.x, value.y))
    window.addEventListener('resize', onResize)
    return () => window.removeEventListener('resize', onResize)
  }, [clampPosition])

  const dockPosition = clampPosition(position.x, position.y)
  const dockStyle = { left: dockPosition.x, top: dockPosition.y }
  const settingsButton = (
    <button type="button" data-settings className={styles.iconButton}
      aria-label={text(locale, 'Settings', '设置')} title={text(locale, 'Settings', '设置')}
      aria-haspopup="dialog" aria-expanded={settingsOpen}
      onClick={() => {
        setSettingsTarget(prev => ({ section: 'general', logsOpen: false, nonce: prev.nonce + 1 }))
        setSettingsOpen(true)
      }}>
      <Settings size={19} strokeWidth={1.8} aria-hidden="true" />
    </button>
  )

  useEffect(() => {
    const dock = dockRef.current
    if (!dock) return
    let opening: ReturnType<typeof setTimeout>
    let closing: ReturnType<typeof setTimeout>
    const clear = () => { clearTimeout(opening); clearTimeout(closing) }
    const enter = (event: PointerEvent) => {
      if (event.pointerType !== 'mouse') return
      clear()
      opening = setTimeout(() => {
        if (!dragRef.current && !dock.querySelector('[data-settings]:hover')) setCollapsed(false)
      }, 220)
    }
    const leave = (event: PointerEvent) => {
      if (event.pointerType !== 'mouse') return
      clear()
      closing = setTimeout(() => {
        if (dragRef.current || (dock.contains(document.activeElement) && document.activeElement?.matches(':focus-visible'))) return
        setCollapsed(true)
      }, 180)
    }
    const key = (event: KeyboardEvent) => {
      if (event.key !== 'Escape' || event.defaultPrevented || dock.querySelector('details[open]')) return
      clear()
      setCollapsed(true)
      requestAnimationFrame(() => dock.querySelector<HTMLButtonElement>('button[data-dock-drag]')?.focus())
    }
    dock.addEventListener('pointerenter', enter)
    dock.addEventListener('pointerleave', leave)
    dock.addEventListener('pointerdown', clear)
    dock.addEventListener('keydown', key)
    return () => {
      clear()
      dock.removeEventListener('pointerenter', enter)
      dock.removeEventListener('pointerleave', leave)
      dock.removeEventListener('pointerdown', clear)
      dock.removeEventListener('keydown', key)
    }
  }, [setCollapsed])

  return (
    <>
      <header ref={dockRef} className={`${styles.topbar} ${collapsed ? styles.collapsed : ''} ${dragging ? styles.dragging : ''}`} data-dock-open={!collapsed || undefined} style={dockStyle}
        onPointerDown={beginDrag} onPointerMove={moveDrag} onPointerUp={endDrag} onPointerCancel={endDrag}>
        <button ref={collapseButtonRef} className={styles.collapseButton} data-dock-drag
          aria-label={`${text(locale, 'Expand controls', '展开操作坞')}${compactContext ? ` · ${compactContext}` : ''}`}
          aria-describedby={connectionNotice ? 'operator-connection-notice' : undefined}
          title={`${text(locale, 'Expand controls', '展开操作坞')}${compactContext ? ` · ${compactContext}` : ''}`}
          onClick={() => {
            if (suppressClickRef.current) {
              suppressClickRef.current = false
              if (suppressClickTimerRef.current !== null) {
                clearTimeout(suppressClickTimerRef.current)
                suppressClickTimerRef.current = null
              }
              return
            }
            setCollapsed(false)
          }}>
          <LingTuMark className={styles.compactMark} size={24} />
          <span className={styles.compactIdentity}>
            <span className={styles.compactMapName} aria-hidden="true">{compactTitle}</span>
            <span className={styles.compactTitleRow}>
              <span className={styles.compactLocDot} data-state={sseState.connected ? (relocalizing ? 'relocalizing' : localizationState) : 'offline'} />
              {connectionNotice
                ? <span id="operator-connection-notice" className={styles.compactConnection} role="status">{connectionNotice}</span>
                : <span className={styles.compactLocMeta}>{!observe && activeMap ? localizationLabel : connectionLabel}</span>}
            </span>
          </span>
          {controlBadge && (
            <span className={styles.controlBadge} data-owner={controlBadge.owner}>{controlBadge.label}</span>
          )}
          <ChevronDown className={styles.compactChevron} size={15} aria-hidden="true" />
        </button>
        {collapsed && settingsButton}
        <div className={styles.dockContent}>
          <span className={styles.dragHandle} data-dock-drag title={text(locale, 'Drag controls', '拖动操作坞')} aria-hidden="true">
            <GripVertical size={13} />
          </span>
          <button className={styles.logo} onClick={() => setCollapsed(value => !value)}
            aria-label={collapsed ? text(locale, 'Expand controls', '展开操作坞') : text(locale, 'Collapse controls', '收起操作坞')}
            title={collapsed ? text(locale, 'Expand controls', '展开操作坞') : text(locale, 'Collapse controls', '收起操作坞')}>
            <LingTuMark size={25} />
          </button>
          <nav className={styles.workspace} aria-label={text(locale, 'Workspace', '工作区')}>
            {observe && <span className={styles.viewLabel}>{text(locale, 'Observation', '只读监控')}</span>}
            {!observe && (!collapsed || dockMounted) && (
              <>
                <Suspense fallback={<button type="button" className={styles.pageButton}><Calendar size={15} />{text(locale, 'Plans', '巡检计划')}</button>}>
                  <InspectionPlansButton locale={locale} className={styles.pageButton} />
                </Suspense>
                <Suspense fallback={<button type="button" className={styles.pageButton}><Globe2 size={15} />{text(locale, 'City map', '城市地图')}</button>}>
                  <GeographicPlannerButton locale={locale} className={styles.pageButton} />
                </Suspense>
              </>
            )}
          </nav>
          <div className={styles.right}>
            <details ref={mapInfoMenu} className={styles.mapInfoMenu} name="lingtu-menu"
              data-hover-menu
              onBlur={event => {
                if (event.relatedTarget && !event.currentTarget.contains(event.relatedTarget)) event.currentTarget.open = false
              }}>
              <summary className={styles.connectionTrigger} aria-label={text(locale, 'Map and connection info', '地图与连接')}
                title={text(locale, 'Map and connection info', '地图与连接')}>
                <span className={standby || sseState.connected ? styles.online : styles.offline} role="status">
                  {standby || !sseState.connected ? connectionLabel : mapLabel}
                </span>
                <ChevronDown size={12} aria-hidden="true" />
              </summary>
              <section className={styles.mapContext} aria-label={text(locale, 'Current map', '当前地图')}>
                <div className={styles.contextHeading}>
                  <span className={styles.contextBrand}><LingTuMark size={17} />{'LingTu'}</span>
                  <span className={styles.contextLabel}>{connectionLabel}</span>
                  <button className={styles.iconButton} aria-label={text(locale, 'Close map info', '关闭地图信息')}
                    onClick={() => {
                      if (mapInfoMenu.current) {
                        mapInfoMenu.current.open = false
                        mapInfoMenu.current.querySelector('summary')?.focus()
                      }
                    }}><X size={17} aria-hidden="true" /></button>
                </div>
                <strong className={styles.mapName} title={activeMap ?? undefined}>{mapLabel}</strong>
                {!observe && <button className={styles.mapAction} onClick={() => {
                  onTabChange('map')
                  setCollapsed(true)
                }}>
                  <Map size={17} strokeWidth={1.7} aria-hidden="true" />
                  {text(locale, 'Open maps', '打开地图库')}<ChevronDown size={14} aria-hidden="true" />
                </button>}
              </section>
            </details>
            {observe ? <a className={styles.pageButton} href="/" title={text(locale, 'Navigate', '进入导航')}>
              <Navigation size={16} />{text(locale, 'Navigate', '进入导航')}
            </a> : null}
            {controlBadge && (
              <span className={styles.controlBadge} data-owner={controlBadge.owner} role="status">
                {controlBadge.label}
              </span>
            )}
            {!collapsed && settingsButton}
            <button className={styles.iconButton} aria-label={text(locale, 'Collapse controls', '收起操作坞')}
              title={text(locale, 'Collapse controls', '收起操作坞')}
              onClick={() => setCollapsed(true)}><ChevronUp size={18} strokeWidth={1.7} /></button>
          </div>
          {(settingsOpen || settingsMounted) && (
            <Suspense fallback={null}>
              <SettingsMenu open={settingsOpen} onClose={closeSettings} sseState={sseState} localNowS={props.localNowS} showToast={props.showToast}
                theme={props.theme} resolvedTheme={props.resolvedTheme} onThemeChange={props.onThemeChange}
                locale={locale} onLocaleChange={props.onLocaleChange}
                agentOptions={props.agentOptions} onAgentOptionsChanged={props.onAgentOptionsChanged}
                initialSection={settingsTarget.section} initialLogsOpen={settingsTarget.logsOpen} openNonce={settingsTarget.nonce} />
            </Suspense>
          )}
        </div>
        <div id="scene-actions-slot" className={styles.sceneActionsSlot}
          aria-label={text(locale, 'Workspace actions', '当前业务操作')} />
      </header>
      {!observe && createPortal(<button className={styles.emergencyStop} onClick={props.onStop}
        aria-label={text(locale, 'Emergency stop', '紧急停止机器人')}
        title={text(locale, 'Emergency stop', '紧急停止机器人')}>
        <Square size={16} fill="currentColor" aria-hidden="true" />{text(locale, 'E-Stop', '急停')}
      </button>, document.body)}
    </>
  )
}
