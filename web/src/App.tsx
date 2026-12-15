import { isObservationMode } from './services/observationMode.ts'
import { initialMapEntry } from './services/mapEntry.ts'
import { lazy, Suspense, useState, useEffect, useCallback, useMemo, useRef, useSyncExternalStore } from 'react'
import { createPortal } from 'react-dom'
import { ChevronDown } from 'lucide-react'
import { useSSE } from './hooks/useSSE'
import { useToast } from './hooks/useToast'
import { useModeControl } from './hooks/useModeControl'
import type { RuntimeMode } from './services/modeControl.ts'
import { deriveModeCapabilities } from './services/modeCapabilities.ts'
import { Topbar } from './components/Topbar'
import { SystemAlertStrip } from './components/SystemAlertStrip'
import { useMenuDismiss } from './components/menuEvents.ts'
import { MapSettingsProvider } from './components/MapSettings.tsx'
const MapView = lazy(() => import('./components/MapView').then(m => ({ default: m.MapView })))
import { SceneView } from './components/SceneView'
import { CurrentTaskCard } from './components/CurrentTaskCard'
import { InstructionTaskBar } from './components/InstructionTaskBar'
import { AgentConversation } from './components/AgentConversation'
import { SensorMonitorProvider } from './components/SensorMonitor'
const SharedConversation = lazy(() => import('./components/SharedConversation').then(m => ({ default: m.SharedConversation })))
import { useInstructionTask } from './hooks/useInstructionTask'
import { useAgentConversation } from './hooks/useAgentConversation'
import { instructionTaskCanDismiss } from './services/instructionTask'
import { extractAgentGoalPreview } from './services/agentTargetPreview.ts'
import { extractAgentRecipe, type AgentRecipe } from './services/agentRecipe.ts'
import { AgentRecipeOverlay } from './components/AgentRecipeOverlay'
import { activeMapRelocalizationTarget, freshScenePose, projectScenePose } from './services/sceneTelemetry.ts'
import { shortMapLabel } from './services/mapLabel.ts'
import { useTheme } from './components/useTheme'
import { readStoredLocale, text, writeStoredLocale, type Locale } from './i18n'
import { readCurrentBotId, setCurrentBotId } from './services/botProfile.ts'

import { ToastContainer } from './components/Toast'
import { NotificationBell } from './components/NotificationBell'
import type { SystemAlert } from './services/systemAlerts.ts'
const SlideReleaseModal = lazy(() => import('./components/SlideReleaseModal').then(m => ({ default: m.SlideReleaseModal })))
import * as api from './services/api'
import { currentNavigationTaskStore } from './services/currentNavigationTask'
import { liveNavigationStatus, operatorReasonMessage } from './services/navigationStatus'
import {
  MotionAction,
  MotionGateReason,
  evaluateMotionAction,
} from './services/motionTruth'
import type { FollowTaskRef, MapInfo, Tab } from './types'
import './App.css'
const AIAnswerShowcase = lazy(() => import('./components/AIAnswer').then(m => ({ default: m.AIAnswerShowcase })))

const MOTION_TRUTH_MAX_AGE_MS = 7_000
const LAST_NAV_MAP_KEY = 'lingtu:last-nav-map'

function readStoredNavMap(): string | null {
  try {
    const raw = window.localStorage.getItem(LAST_NAV_MAP_KEY)?.trim()
    return raw || null
  } catch {
    return null
  }
}

function writeStoredNavMap(name: string | null): void {
  try {
    if (name) window.localStorage.setItem(LAST_NAV_MAP_KEY, name)
    else window.localStorage.removeItem(LAST_NAV_MAP_KEY)
  } catch {
    // Ignore storage quota or private-mode errors.
  }
}

function motionBlockedMessage(reason: string, locale: Locale): string {
  switch (reason) {
    case MotionGateReason.DISCONNECTED:
      return text(locale, 'Connection offline', '实时连接已断开')
    case MotionGateReason.INITIAL_SNAPSHOT_MISSING:
      return text(locale, 'Waiting for robot state', '等待机器人状态')
    case MotionGateReason.REFRESH_ERROR:
      return text(locale, 'State refresh failed', '机器人状态刷新失败')
    case MotionGateReason.STALE_TIMESTAMP:
      return text(locale, 'Robot state stale', '机器人状态已过期')
    case MotionGateReason.INVALID_TIMESTAMP:
      return text(locale, 'Invalid state time', '状态时间异常')
    case MotionGateReason.SNAPSHOT_NOT_AUTHORITATIVE:
      return text(locale, 'Waiting for state sync', '等待状态确认')
    case MotionGateReason.EMERGENCY_STOP_NOT_ACTIVE:
      return text(locale, 'Emergency stop inactive', '当前未急停')
    case MotionGateReason.EMERGENCY_STOP_ACTIVE:
      return text(locale, 'Emergency stop active', '急停已激活')
    default:
      return text(locale, 'Motion not ready', '运动尚未就绪')
  }
}

function Dashboard() {
  const appRef = useRef<HTMLDivElement>(null)
  useMenuDismiss(appRef)
  const [mapEntry] = useState(() => initialMapEntry(window.location.search))
  const [taskPanelTarget, setTaskPanelTarget] = useState<HTMLDivElement | null>(null)
  const [missionPanelTarget, setMissionPanelTarget] = useState<HTMLDivElement | null>(null)
  const [sceneAlertTarget, setSceneAlertTarget] = useState<HTMLDivElement | null>(null)
  const [globalTaskPanelTarget, setGlobalTaskPanelTarget] = useState<HTMLDivElement | null>(null)
  const [elevationSubscription, setElevationSubscription] = useState(false)
  const {
    toasts,
    show: showToast,
    dismiss,
    pauseAll: pauseToasts,
    resumeAll: resumeToasts,
    notifications,
    unreadCount,
    recordAlert,
    markAllRead,
    markRead,
    removeNotification,
    clearNotifications,
  } = useToast()
  const { theme, resolvedTheme, setTheme } = useTheme()
  const [locale, setLocale] = useState<Locale>(() => readStoredLocale())
  const [nowMs, setNowMs] = useState(() => Date.now())
  const [activeTab, setActiveTab] = useState<Tab>(mapEntry.tab)
  const [mapReturnTab, setMapReturnTab] = useState<'scene' | 'mapping'>('scene')
  const sceneWorkspace = activeTab === 'scene' || activeTab === 'mapping'
  const currentTaskPanelTarget = sceneWorkspace ? taskPanelTarget : globalTaskPanelTarget
  const currentMissionPanelTarget = sceneWorkspace ? missionPanelTarget : globalTaskPanelTarget
  const [selectedSavedMap, setSelectedSavedMap] = useState<string | null>(mapEntry.map)
  const mapEditorExitGuard = useRef<((proceed: () => void) => void) | null>(null)
  const handleMapEditorExitGuardChange = useCallback((guard: ((proceed: () => void) => void) | null) => {
    mapEditorExitGuard.current = guard
  }, [])
  const leaveMapEditor = useCallback((proceed: () => void) => {
    if (mapEditorExitGuard.current) mapEditorExitGuard.current(proceed)
    else proceed()
  }, [])
  const handleModeChanged = useCallback((mode: RuntimeMode, restoring: boolean) => {
    const targetTab = mode === 'map' ? 'mapping' : 'scene'
    const apply = () => {
      setActiveTab(current => {
        if (restoring && current !== 'scene') return current
        return targetTab
      })
    }
    if (restoring || typeof leaveMapEditor !== 'function') apply()
    else leaveMapEditor(apply)
  }, [leaveMapEditor])
  const sseState = useSSE(
    sceneWorkspace && elevationSubscription ? '/api/v1/events?include_elevation=1' : '/api/v1/events',
    true,
  )
  const modeControl = useModeControl(sseState.mode, handleModeChanged, sseState.connected)
  const standby = false
  const liveNavigation = liveNavigationStatus(sseState, nowMs / 1000)
  const activeTaskId = liveNavigation?.task.task_id
  const handleOpenSavedMap = useCallback((name: string | null) => {
    leaveMapEditor(() => {
      setMapReturnTab(activeTab === 'mapping' ? 'mapping' : 'scene')
      setSelectedSavedMap(name)
      setActiveTab('map')
    })
  }, [activeTab, leaveMapEditor])
  const handleTabChange = useCallback((tab: Tab) => {
    const proceed = () => {
      if (tab === 'map' && activeTab !== 'map') setMapReturnTab(activeTab === 'mapping' ? 'mapping' : 'scene')
      setSelectedSavedMap(null)
      setActiveTab(tab)
    }
    if (tab === activeTab) proceed()
    else leaveMapEditor(proceed)
  }, [activeTab, leaveMapEditor])
  const [estopResetIssuedAt, setEstopResetIssuedAt] = useState<number | null>(null)
  const [estopReleaseDialogOpen, setEstopReleaseDialogOpen] = useState(false)
  const estop = sseState.safetyState?.estop ?? false
  const [prevEstop, setPrevEstop] = useState(estop)
  if (estop !== prevEstop) {
    setPrevEstop(estop)
    if (!estop && estopReleaseDialogOpen) setEstopReleaseDialogOpen(false)
  }
  const motionTruth = {
    connected: sseState.connected,
    refreshError: sseState.truthError,
    snapshot: sseState.lastTruthAt === null
      ? null
      : {
        authoritative: sseState.authoritativeStateSeen,
        timestampMs: sseState.lastTruthAt,
        emergencyStopActive: estop,
      },
  }
  // Both values are browser receipt times; a new receipt may precede the next
  // UI timer tick. Use the latest observed local clock, not the older tick.
  const freshness = { nowMs: Math.max(nowMs, sseState.lastTruthAt ?? 0), maxAgeMs: MOTION_TRUTH_MAX_AGE_MS }
  const motionStartGate = evaluateMotionAction(MotionAction.START, motionTruth, freshness)
  const estopResetGate = evaluateMotionAction(
    MotionAction.RESET_EMERGENCY_STOP,
    motionTruth,
    freshness,
  )
  const motionResumeGate = evaluateMotionAction(MotionAction.RESUME, motionTruth, freshness)
  const motionStartBlockedReason = motionStartGate.allowed
    ? ''
    : motionBlockedMessage(motionStartGate.reason, locale)
  const motionResumeBlockedReason = motionResumeGate.allowed
    ? ''
    : motionBlockedMessage(motionResumeGate.reason, locale)
  const estopResetBlockedReason = estopResetGate.allowed
    ? ''
    : motionBlockedMessage(estopResetGate.reason, locale)
  const estopResetBusy = estopResetIssuedAt !== null && estop
  const instructionTask = useInstructionTask({
    enabled: !standby,
    motionStartAllowed: motionStartGate.allowed,
    motionStartBlockedReason,
  })
  const [activeBotId, setActiveBotId] = useState(readCurrentBotId)
  const agentConversation = useAgentConversation(
    instructionTask.adopt,
    !standby,
    sseState.agentMessage,
    activeBotId,
    sseState.subscribeAgentEvents,
    sseState.connected,
  )
  const handleBotChange = useCallback((botId: string) => {
    try { setActiveBotId(setCurrentBotId(botId).id) }
    catch { /* The roster can change in another tab; keep the current Bot. */ }
  }, [])
  const [sceneFocusRequest, setSceneFocusRequest] = useState<{ x: number; y: number; z: number; nonce: number } | null>(null)
  const handleFocusScenePoint = useCallback((x: number, y: number, z: number) => {
    leaveMapEditor(() => {
      setActiveTab('scene')
      setSceneFocusRequest({ x, y, z, nonce: Date.now() })
    })
  }, [leaveMapEditor])
  const agentGoalPreview = useMemo(
    () => extractAgentGoalPreview(agentConversation.snapshot),
    [agentConversation.snapshot],
  )
  const [dismissedRecipeTurnId, setDismissedRecipeTurnId] = useState<string | null>(null)
  const agentRecipe = useMemo(
    () => extractAgentRecipe(agentConversation.snapshot, locale),
    [agentConversation.snapshot, locale],
  )
  const visibleAgentRecipe = useMemo(() => {
    if (!agentRecipe) return null
    const isActive = agentRecipe.state === 'running' || agentRecipe.state === 'awaiting'
    if (!isActive && dismissedRecipeTurnId === agentRecipe.turnId) return null
    return agentRecipe
  }, [agentRecipe, dismissedRecipeTurnId])
  const effectiveAgentGoal = useMemo(() => {
    if (agentGoalPreview) return agentGoalPreview
    const latestSpatial = visibleAgentRecipe?.spatialPoints.at(-1)
    if (!latestSpatial) return null
    return {
      key: `recipe:${visibleAgentRecipe!.turnId}:${latestSpatial.stepIndex}`,
      x: latestSpatial.x,
      y: latestSpatial.y,
      z: latestSpatial.z,
      yaw: latestSpatial.yaw,
      label: latestSpatial.title,
      pendingApproval: latestSpatial.state === 'awaiting',
    }
  }, [agentGoalPreview, visibleAgentRecipe])
  const handleExecuteRecipePlan = useCallback((recipe: AgentRecipe) => {
    if (!recipe.planMessageId) return
    setDismissedRecipeTurnId(null)
    void agentConversation.answerQuestion(
      recipe.planMessageId,
      text(
        locale,
        'Execute this plan step by step and wait for my confirmation before motion.',
        '按上述方案逐步执行，关键动作执行前请等待确认。',
      ),
    )
  }, [agentConversation, locale])
  const robotPose = useMemo(() => {
    const odom = sseState.odometry
    const loc = sseState.stateSnapshot?.localization
    if (!sseState.connected || !freshScenePose(odom?.ts, nowMs / 1000, sseState.session?.env, loc)) return null
    const mapOdom = projectScenePose(odom)
    if (!mapOdom) return null
    return {
      x: mapOdom.x,
      y: mapOdom.y,
      z: mapOdom.z ?? 0,
      yawDeg: (mapOdom.yaw * 180) / Math.PI,
      mapName: sseState.session?.active_map ?? null,
    }
  }, [sseState.connected, sseState.odometry, sseState.stateSnapshot?.localization, sseState.session?.env, sseState.session?.active_map, nowMs])
  const [quickFollowTask, setQuickFollowTask] = useState<FollowTaskRef | null>(null)
  const [quickFollowBusy, setQuickFollowBusy] = useState(false)
  const visualServo = sseState.visualServoStatus
  const activeFollowRef = useMemo<FollowTaskRef | null>(() => {
    if (
      visualServo?.mode === 'follow'
      && visualServo.follow_task_id
      && visualServo.product_session_id
      && visualServo.task_terminal !== true
    ) {
      return {
        follow_task_id: visualServo.follow_task_id,
        product_session_id: visualServo.product_session_id,
      }
    }
    return quickFollowTask
  }, [
    quickFollowTask,
    visualServo?.follow_task_id,
    visualServo?.mode,
    visualServo?.product_session_id,
    visualServo?.task_terminal,
  ])

  useEffect(() => {
    if (!quickFollowTask || !visualServo) return
    const sameTask = visualServo.follow_task_id === quickFollowTask.follow_task_id
    if (sameTask && visualServo.task_terminal === true) {
      setQuickFollowTask(null)
    } else if (visualServo.mode === 'idle' && (!visualServo.follow_task_id || sameTask)) {
      setQuickFollowTask(null)
    }
  }, [quickFollowTask, visualServo])

  const handleQuickFollow = useCallback(async () => {
    if (quickFollowBusy) return
    if (activeFollowRef) {
      setQuickFollowBusy(true)
      try {
        const res = await api.cancelFollowTask(activeFollowRef, 'web_operator_cancel')
        if (res.ok) {
          setQuickFollowTask(null)
          showToast(text(locale, 'Follow stopped', '已停止跟人'), 'info')
        } else {
          showToast(api.formatCommandAck(res, text(locale, 'Stop follow failed', '停止跟人失败')), 'error')
        }
      } catch (error: unknown) {
        showToast(api.formatCommandError(error, text(locale, 'Stop follow failed', '停止跟人失败')), 'error')
      } finally {
        setQuickFollowBusy(false)
      }
      return
    }
    if (!motionStartGate.allowed) {
      showToast(motionStartBlockedReason, 'error')
      return
    }
    setQuickFollowBusy(true)
    try {
      const res = await api.sendVisualServo('follow', 'person', null, null, true)
      if (
        res.ok
        && 'follow_task_id' in res
        && typeof res.follow_task_id === 'string'
        && typeof res.product_session_id === 'string'
      ) {
        setQuickFollowTask({
          follow_task_id: res.follow_task_id,
          product_session_id: res.product_session_id,
        })
        agentConversation.setOpen(true)
        showToast(text(locale, 'Select a person in chat', '请在对话中选人'), 'info')
      } else {
        showToast(api.formatCommandAck(res, text(locale, 'Follow unavailable', '无法开启跟人')), 'error')
      }
    } catch (error: unknown) {
      const message = api.isGatewayApiError(error) && error.errorCode && !error.body?.message
        ? operatorReasonMessage(error.errorCode, locale)
        : api.formatCommandError(error, text(locale, 'Follow unavailable', '无法开启跟人'))
      showToast(message, 'error')
    } finally {
      setQuickFollowBusy(false)
    }
  }, [
    activeFollowRef,
    agentConversation,
    locale,
    motionStartBlockedReason,
    motionStartGate.allowed,
    quickFollowBusy,
    showToast,
  ])

  const modeCapabilities = useMemo(() => deriveModeCapabilities({
    mode: modeControl.mode,
    activeMap: modeControl.activeMap ?? sseState.session?.active_map ?? null,
    exploreRoute: modeControl.exploreRoute ?? sseState.session?.explore_route ?? null,
    savedMapRelocalizeSupported: sseState.session?.saved_map_relocalization_supported ?? sseState.session?.relocalization_supported,
    hasVisualServo: visualServo !== null && visualServo.detector_ready !== false,
    followActive: Boolean(activeFollowRef),
  }), [
    activeFollowRef,
    modeControl.activeMap,
    modeControl.exploreRoute,
    modeControl.mode,
    sseState.session?.active_map,
    sseState.session?.explore_route,
    sseState.session?.relocalization_supported,
    sseState.session?.saved_map_relocalization_supported,
    visualServo,
  ])

  const [lastNavMap, setLastNavMap] = useState<string | null>(() => readStoredNavMap())
  const [navMapPickerOpen, setNavMapPickerOpen] = useState(false)
  const [navMapList, setNavMapList] = useState<MapInfo[]>([])
  const [navMapListLoading, setNavMapListLoading] = useState(false)
  const navMapPickerRef = useRef<HTMLDivElement>(null)

  const rememberNavMap = useCallback((name: string | null | undefined) => {
    const clean = name?.trim() || null
    if (!clean) return
    setLastNavMap(prev => (prev === clean ? prev : clean))
    writeStoredNavMap(clean)
  }, [])

  useEffect(() => {
    rememberNavMap(modeControl.activeMap || sseState.session?.active_map || sseState.session?.saved_active_map)
  }, [modeControl.activeMap, rememberNavMap, sseState.session?.active_map, sseState.session?.saved_active_map])

  const openNavMapPicker = useCallback(() => {
    setNavMapPickerOpen(true)
    setNavMapListLoading(true)
    void api.fetchMaps()
      .then(items => {
        const sorted = [...items].sort((a, b) => Number(b.is_active) - Number(a.is_active) || Number(b.can_activate) - Number(a.can_activate) || a.name.localeCompare(b.name))
        setNavMapList(sorted)
      })
      .catch(() => {
        setNavMapList([])
      })
      .finally(() => {
        setNavMapListLoading(false)
      })
  }, [])

  useEffect(() => {
    if (!navMapPickerOpen) return
    const onPointerDown = (event: PointerEvent) => {
      if (navMapPickerRef.current && !navMapPickerRef.current.contains(event.target as Node)) {
        setNavMapPickerOpen(false)
      }
    }
    const onKey = (event: KeyboardEvent) => {
      if (event.key === 'Escape') setNavMapPickerOpen(false)
    }
    window.addEventListener('pointerdown', onPointerDown)
    window.addEventListener('keydown', onKey)
    return () => {
      window.removeEventListener('pointerdown', onPointerDown)
      window.removeEventListener('keydown', onKey)
    }
  }, [navMapPickerOpen])

  const handleNavigateSavedMap = useCallback((name: string) => {
    setNavMapPickerOpen(false)
    setActiveTab('scene')
    if (modeControl.mode === 'nav' && modeControl.activeMap === name) return
    void modeControl.switchMode('nav', { mapName: name }).then(next => {
      if (next) rememberNavMap(name)
    })
  }, [modeControl, rememberNavMap])

  const [relocPending, setRelocPending] = useState(false)
  const handleGlobalRelocalize = useCallback(async () => {
    if (relocPending) return
    const mapName = activeMapRelocalizationTarget(sseState.session, modeControl.snapshot ?? sseState.mode)
    if (!mapName) { showToast(text(locale, 'No active map', '未激活地图'), 'error'); return }
    setRelocPending(true)
    try {
      const res = await api.globalRelocalize(mapName)
      showToast(
        res.message || text(locale, res.ok ? 'Relocalizing' : 'Relocalize rejected', res.ok ? '已发起重定位' : '重定位被拒绝'),
        res.ok ? 'success' : 'error',
      )
    } catch (e: unknown) {
      showToast(api.formatCommandError(e, text(locale, 'Relocalize failed', '重定位失败')), 'error')
    } finally {
      setRelocPending(false)
    }
  }, [locale, modeControl.snapshot, relocPending, showToast, sseState.mode, sseState.session])

  const triggerRuntimeMode = useCallback((mode: RuntimeMode) => {
    if (mode === 'nav') {
      if (modeControl.mode === 'nav') {
        if (navMapPickerOpen) setNavMapPickerOpen(false)
        else openNavMapPicker()
        return
      }
      const mapCandidate = modeControl.activeMap
        || sseState.session?.active_map
        || sseState.session?.saved_active_map
        || lastNavMap
        || null
      if (mapCandidate) {
        setNavMapPickerOpen(false)
        void modeControl.switchMode('nav', { mapName: mapCandidate }).then(next => {
          if (!next && mapCandidate === lastNavMap && !modeControl.activeMap) {
            setLastNavMap(null)
            writeStoredNavMap(null)
            openNavMapPicker()
          }
        })
      } else {
        openNavMapPicker()
      }
      return
    }
    setNavMapPickerOpen(false)
    if (modeControl.mode === mode) return
    void modeControl.switchMode(mode)
  }, [
    lastNavMap,
    modeControl,
    navMapPickerOpen,
    openNavMapPicker,
    sseState.session?.active_map,
    sseState.session?.saved_active_map,
  ])
  const nativeTaskIdentity = useSyncExternalStore(
    currentNavigationTaskStore.subscribe,
    currentNavigationTaskStore.getSnapshot,
  )
  const ownedNavigation = instructionTask.task?.status.navigation
  const instructionOwnsNativeTask = ownedNavigation?.owned === true
    && Boolean(nativeTaskIdentity?.task_id)
    && ownedNavigation.task_id === nativeTaskIdentity?.task_id
  const instructionActive = Boolean(instructionTask.task && !instructionTaskCanDismiss(instructionTask.task))

  useEffect(() => {
    const t = setInterval(() => {
      setNowMs(Date.now())
    }, 1000)
    return () => clearInterval(t)
  }, [])

  const cancelAgentForEstop = agentConversation.cancelForEstop
  const prevEstopCancelRef = useRef(estop)
  useEffect(() => {
    const wasEstop = prevEstopCancelRef.current
    prevEstopCancelRef.current = estop
    if (!wasEstop && estop) {
      setQuickFollowTask(null)
      void cancelAgentForEstop(false)
    }
  }, [cancelAgentForEstop, estop])

  const handleStop = useCallback(async () => {
    setEstopReleaseDialogOpen(false)
    setEstopResetIssuedAt(null)
    setQuickFollowTask(null)
    void cancelAgentForEstop(true)
    try {
      const response = await api.sendStop()
      showToast(
        text(
          locale,
          response.ok ? 'Emergency stop submitted' : 'Emergency stop was not accepted',
          api.formatCommandAck(response, '紧急停止'),
        ),
        response.ok ? 'info' : 'error',
      )
    } catch (error: unknown) {
      showToast(
        api.formatCommandError(error, text(locale, 'Emergency stop failed', '紧急停止失败')),
        'error',
      )
    }
  }, [cancelAgentForEstop, locale, showToast])

  const executeResetEstop = useCallback(async () => {
    setEstopReleaseDialogOpen(false)
    if (!estopResetGate.allowed) {
      showToast(estopResetBlockedReason, 'error')
      return
    }
    setEstopResetIssuedAt(Date.now())
    try {
      const response = await api.resetEstop()
      if (!response.ok) {
        setEstopResetIssuedAt(null)
        showToast(api.formatCommandAck(response, text(locale, 'E-stop reset', '解除急停')), 'error')
        return
      }
      showToast(
        text(locale, 'Reset submitted', '解除请求已提交'),
        'info',
      )
    } catch (error: unknown) {
      setEstopResetIssuedAt(null)
      showToast(
        api.formatCommandError(error, text(locale, 'E-stop reset failed', '解除急停失败')),
        'error',
      )
    }
  }, [estopResetBlockedReason, estopResetGate.allowed, locale, showToast])

  const handleResetEstop = useCallback(() => {
    if (!estopResetGate.allowed) {
      showToast(estopResetBlockedReason, 'error')
      return
    }
    setEstopReleaseDialogOpen(true)
  }, [estopResetBlockedReason, estopResetGate.allowed, showToast])

  const handleLocaleChange = useCallback((nextLocale: Locale) => {
    setLocale(nextLocale)
    writeStoredLocale(nextLocale)
    document.documentElement.lang = nextLocale === 'zh' ? 'zh-CN' : 'en'
  }, [])

  useEffect(() => {
    document.documentElement.lang = locale === 'zh' ? 'zh-CN' : 'en'
  }, [locale])

  useEffect(() => {
    currentNavigationTaskStore.adoptAuthoritative({
      task_id: activeTaskId,
    })
  }, [activeTaskId])

  useEffect(() => {
    if (estopResetIssuedAt === null || estop || !motionStartGate.allowed) return undefined
    const confirmationTimer = window.setTimeout(() => {
      setEstopResetIssuedAt(null)
      showToast(
        text(locale, 'Emergency stop released', '急停已解除，机器人保持停止'),
        'success',
      )
    }, 0)
    return () => window.clearTimeout(confirmationTimer)
  }, [estop, estopResetIssuedAt, locale, motionStartGate.allowed, showToast])

  useEffect(() => {
    if (estopResetIssuedAt === null || !estop) return undefined
    const timeoutTimer = window.setTimeout(() => {
      setEstopResetIssuedAt(null)
      showToast(text(locale, 'E-stop still active', '急停仍生效'), 'error')
    }, 8_000)
    return () => window.clearTimeout(timeoutTimer)
  }, [estop, estopResetIssuedAt, locale, showToast])

  useEffect(() => {
    if (isObservationMode()) return
    const modes: readonly RuntimeMode[] = ['teleop', 'teleop_avoid', 'map', 'nav', 'explore']
    const onKeyDown = (event: KeyboardEvent) => {
      if (event.defaultPrevented || event.ctrlKey || event.metaKey) return
      const target = event.target as HTMLElement | null
      if (target && (['INPUT', 'TEXTAREA', 'SELECT'].includes(target.tagName) || target.isContentEditable)) return
      if (!event.altKey && event.code === 'Space') {
        if (target && ['BUTTON', 'A', 'SUMMARY'].includes(target.tagName)) return
        // Never intercept Space inside the E-stop release dialog or during active teleop soft-hold.
        if (document.querySelector('dialog[data-slide-release="true"][open]')) return
        if (document.querySelector('[aria-label="遥控模式"] [data-soft-hold="true"]')) return
        event.preventDefault()
        void handleStop()
        return
      }
      if (!event.altKey) return
      if (document.querySelector('dialog[open]:not([data-non-blocking]), [role="dialog"][aria-modal="true"]')) return
      if (document.querySelector('[aria-label="遥控模式"]')) return
      const digit = Number(event.key)
      if (sceneWorkspace && event.altKey && digit >= 1 && digit <= 5 && modeControl.allowed) {
        if (target && ['BUTTON', 'A', 'SUMMARY'].includes(target.tagName)) return
        event.preventDefault()
        triggerRuntimeMode(modes[digit - 1])
      }
    }
    window.addEventListener('keydown', onKeyDown)
    return () => window.removeEventListener('keydown', onKeyDown)
  }, [handleStop, modeControl.allowed, sceneWorkspace, triggerRuntimeMode])

  const handleAlertsActivated = useCallback((alerts: SystemAlert[]) => {
    for (const alert of alerts) {
      if (alert.severity === 'info') continue
      recordAlert(alert.label, alert.severity === 'danger' ? 'error' : 'warn')
    }
  }, [recordAlert])

  const handleAgentOptionsChanged = useCallback(() => {
    setActiveBotId(readCurrentBotId())
    void agentConversation.reconnect()
  }, [agentConversation])

  const handleStartMapping = useCallback(() => {
    void modeControl.switchMode('map')
  }, [modeControl])

  const handleToggleFollow = useCallback(() => {
    void handleQuickFollow()
  }, [handleQuickFollow])

  const handleAlertResetEstop = useCallback(() => {
    void handleResetEstop()
  }, [handleResetEstop])

  const handleAlertRelocalize = useCallback(() => {
    void handleGlobalRelocalize()
  }, [handleGlobalRelocalize])

  const inlineNotificationBell = useMemo(() => (
    <NotificationBell
      notifications={notifications}
      unreadCount={unreadCount}
      locale={locale}
      nowMs={nowMs}
      variant="inline"
      onMarkAllRead={markAllRead}
      onMarkRead={markRead}
      onRemove={removeNotification}
      onClearAll={clearNotifications}
    />
  ), [clearNotifications, locale, markAllRead, markRead, notifications, nowMs, removeNotification, unreadCount])

  const showAgentConversation = agentConversation.open
    || Boolean(agentConversation.options)
    || Boolean(agentConversation.active)
    || Boolean(quickFollowTask)
    || (agentConversation.snapshot?.messages?.length ?? 0) > 0

  const renderNotificationBell = (variant: 'inline' | 'standalone') => (
    variant === 'inline' ? inlineNotificationBell : (
      <NotificationBell
        notifications={notifications}
        unreadCount={unreadCount}
        locale={locale}
        nowMs={nowMs}
        variant={variant}
        onMarkAllRead={markAllRead}
        onMarkRead={markRead}
        onRemove={removeNotification}
        onClearAll={clearNotifications}
      />
    )
  )

  return (
    <SensorMonitorProvider sseState={sseState} localNowS={nowMs / 1000} locale={locale} onAnalyze={(id, start, end) => {
      const prompt = `请读取惯导记录 ${id} 中 ${start.toFixed(3)} 到 ${end.toFixed(3)} 秒的观测并分析角速度和加速度。`
      agentConversation.setDraft(agentConversation.draft.trim() ? `${agentConversation.draft}\n\n${prompt}` : prompt)
      agentConversation.setOpen(true)
    }}>
      <div ref={appRef} className="app">
        <Topbar
          sseState={sseState}
          modeSnapshot={modeControl.snapshot}
          standby={standby}
          localNowS={nowMs / 1000}
          activeTab={activeTab === 'map' ? mapReturnTab : activeTab}
          onTabChange={handleTabChange}
          theme={theme}
          resolvedTheme={resolvedTheme}
          onThemeChange={setTheme}
          locale={locale}
          onLocaleChange={handleLocaleChange}
          onStop={handleStop}
          showToast={showToast}
          agentOptions={agentConversation.options}
          onAgentOptionsChanged={handleAgentOptionsChanged}
        />
        <SystemAlertStrip
          target={sceneWorkspace ? sceneAlertTarget : null}
          sseState={sseState}
          modeSnapshot={modeControl.snapshot}
          liveNavigation={liveNavigation}
          localNowS={nowMs / 1000}
          locale={locale}
          observe={isObservationMode()}
          hidden={!sceneWorkspace && !estop}
          canResetEstop={estopResetGate.allowed && !estopResetBusy}
          onResetEstop={handleAlertResetEstop}
          canRelocalize={modeCapabilities.canRelocalize && !relocPending}
          onRelocalize={handleAlertRelocalize}
          onAlertsActivated={handleAlertsActivated}
        />

        <main className="main-content" data-scene={sceneWorkspace} key={sceneWorkspace ? 'scene-workspace' : activeTab}>
          {!isObservationMode() && sceneWorkspace && (
            <div className="mode-switcher-bar" role="toolbar" aria-label={text(locale, 'Runtime mode', '运行模式')}>
              {([
                { id: 'teleop', zh: '纯遥控', en: 'Teleop', key: '1' },
                { id: 'teleop_avoid', zh: '避障遥控', en: 'Avoid', key: '2' },
                { id: 'map', zh: '建图', en: 'Map', key: '3' },
                { id: 'nav', zh: '导航', en: 'Nav', key: '4' },
                { id: 'explore', zh: '探索', en: 'Explore', key: '5' },
              ] as const).map(item => (
                item.id === 'nav' ? (
                  <div key={item.id} ref={navMapPickerRef} className="mode-pill-group">
                    <button
                      type="button"
                      className={modeControl.mode === item.id ? 'mode-pill mode-pill-active' : 'mode-pill'}
                      data-pending={modeControl.targetMode === item.id || undefined}
                      aria-pressed={modeControl.mode === item.id}
                      disabled={!modeControl.allowed}
                      title={modeControl.reason || (
                        (modeControl.activeMap || lastNavMap)
                          ? text(locale, `Nav (${modeControl.activeMap || lastNavMap}) (Alt+${item.key})`, `导航 · ${shortMapLabel(modeControl.activeMap || lastNavMap)} (Alt+${item.key})`)
                          : text(locale, `Switch to ${item.en} (Alt+${item.key})`, `切换到${item.zh} (Alt+${item.key})`)
                      )}
                      onClick={() => triggerRuntimeMode(item.id)}
                    >
                      {text(locale, item.en, item.zh)}
                    </button>
                    <button
                      type="button"
                      className="mode-pill-caret"
                      aria-label={text(locale, 'Choose navigation map', '选择导航地图')}
                      aria-expanded={navMapPickerOpen}
                      disabled={!modeControl.allowed}
                      title={text(locale, 'Choose map', '切换地图')}
                      onClick={() => {
                        if (navMapPickerOpen) setNavMapPickerOpen(false)
                        else openNavMapPicker()
                      }}
                    >
                      <ChevronDown size={14} aria-hidden="true" />
                    </button>
                    {navMapPickerOpen && (
                      <div className="mode-map-popover" role="menu" aria-label={text(locale, 'Navigation maps', '选择导航地图')}>
                        {navMapListLoading ? (
                          <div className="mode-map-empty">{text(locale, 'Loading…', '加载中…')}</div>
                        ) : navMapList.filter(m => m.can_activate).length === 0 ? (
                          <div className="mode-map-empty">{text(locale, 'No ready map', '暂无可用地图')}</div>
                        ) : (
                          <div className="mode-map-list">
                            {navMapList.filter(m => m.can_activate).map(m => {
                              const isCurrent = modeControl.mode === 'nav' && modeControl.activeMap === m.name
                              return (
                                <button
                                  key={m.name}
                                  type="button"
                                  role="menuitem"
                                  className={isCurrent ? 'mode-map-item mode-map-item-active' : 'mode-map-item'}
                                  onClick={() => handleNavigateSavedMap(m.name)}
                                >
                                  <span className="mode-map-item-name" title={m.name}>{shortMapLabel(m.name) ?? m.name}</span>
                                  {isCurrent && <span className="mode-map-item-tag">{text(locale, 'Active', '当前')}</span>}
                                </button>
                              )
                            })}
                          </div>
                        )}
                        <button
                          type="button"
                          className="mode-map-manage"
                          onClick={() => {
                            setNavMapPickerOpen(false)
                            handleOpenSavedMap(null)
                          }}
                        >
                          {text(locale, 'Map library', '打开地图库')}
                        </button>
                      </div>
                    )}
                  </div>
                ) : (
                  <button
                    key={item.id}
                    type="button"
                    className={modeControl.mode === item.id ? 'mode-pill mode-pill-active' : 'mode-pill'}
                    data-pending={modeControl.targetMode === item.id || undefined}
                    aria-pressed={modeControl.mode === item.id}
                    disabled={!modeControl.allowed}
                    title={modeControl.reason || text(locale, `Switch to ${item.en} (Alt+${item.key})`, `切换到${item.zh} (Alt+${item.key})`)}
                    onClick={() => triggerRuntimeMode(item.id)}
                  >
                    {text(locale, item.en, item.zh)}
                  </button>
                )
              ))}
              {modeControl.mode === 'map' && (
                <button
                  type="button"
                  className={modeControl.teleopAvoid ? 'mode-pill mode-pill-avoid-on' : 'mode-pill'}
                  aria-pressed={modeControl.teleopAvoid}
                  disabled={!modeControl.allowed}
                  title={text(locale, 'Toggle obstacle avoidance while mapping', '切换建图避障遥控')}
                  onClick={() => void modeControl.toggleMapTeleopAvoid()}
                >
                  {text(
                    locale,
                    modeControl.teleopAvoid ? 'Avoid: ON' : 'Avoid: OFF',
                    modeControl.teleopAvoid ? '避障: 开' : '避障: 关',
                  )}
                </button>
              )}
              {modeCapabilities.canStopTask && (
                <button
                  type="button"
                  className="mode-pill mode-pill-stop"
                  disabled={!modeControl.allowed}
                  title={modeControl.reason || text(locale, 'Stop active task and return to obstacle-avoiding standby', '停止当前任务并返回避障待机')}
                  onClick={() => void modeControl.stopToStandby()}
                >
                  {text(locale, 'Stop Task', '停止任务')}
                </button>
              )}
            </div>
          )}
          {modeControl.message && <div className="product-transition" data-busy={modeControl.busy || modeControl.relocalizationPending || undefined} role="status">
            {(modeControl.busy || modeControl.relocalizationPending) && <span className="product-transition-dot" aria-hidden="true" />}
            <span>{modeControl.message}</span>
            {!modeControl.busy && modeControl.error && <button type="button" onClick={modeControl.dismiss} aria-label={text(locale, 'Dismiss mode notice', '关闭模式切换提示')}>{text(locale, 'Close', '关闭')}</button>}
          </div>}
          {!sceneWorkspace && activeTab !== 'map' && (
            <div className="global-notification-slot">{renderNotificationBell('standalone')}</div>
          )}
          <Suspense fallback={<div className="view-loading" role="status">{text(locale, 'Loading view…', '正在打开视图…')}</div>}>
            {sceneWorkspace && (
              <>
                <SceneView
                  workspace={activeTab === 'mapping' ? 'mapping' : 'navigation'}
                  instructionStatus={instructionTask.task?.status ?? null}
                  onResetEstop={handleResetEstop}
                  resetEstopReason={estopResetBusy ? text(locale, 'Waiting for confirmation', '等待解除确认') : estopResetBlockedReason}
                  onTaskPanelMount={setTaskPanelTarget}
                  onMissionPanelMount={setMissionPanelTarget}
                  sseState={sseState}
                  showToast={showToast}
                  locale={locale}
                  instructionActive={instructionActive}
                  motionStartAllowed={motionStartGate.allowed && !instructionActive}
                  motionStartBlockedReason={instructionActive
                    ? text(locale, 'End the current instruction before starting a map goal', '请先结束当前指令任务，再开始地图导航')
                    : motionStartBlockedReason}
                  onElevationSubscriptionChange={setElevationSubscription}
                  onOpenSavedMap={handleOpenSavedMap}
                  onMapEditorExitGuardChange={handleMapEditorExitGuardChange}
                  onStartMapping={handleStartMapping}
                  onNavigateMap={handleNavigateSavedMap}
                  productSwitchAllowed={modeControl.allowed}
                  productSwitchReason={modeControl.reason}
                  modeSnapshot={modeControl.snapshot}
                  agentGoalPreview={effectiveAgentGoal}
                  agentRecipePoints={visibleAgentRecipe?.spatialPoints}
                  focusRequest={sceneFocusRequest}
                  onAlertTarget={setSceneAlertTarget}
                  notificationBell={inlineNotificationBell}
                  canFollow={modeCapabilities.canFollow}
                  followActive={Boolean(activeFollowRef)}
                  followBusy={quickFollowBusy || (!activeFollowRef && modeControl.busy)}
                  onToggleFollow={handleToggleFollow}
                />
                {!standby && !isObservationMode() && visibleAgentRecipe && (
                  <AgentRecipeOverlay
                    recipe={visibleAgentRecipe}
                    locale={locale}
                    approvalBusyId={agentConversation.approvalBusy}
                    cancelling={agentConversation.cancelling}
                    sessionBusy={Boolean(agentConversation.sessionBusy)}
                    motionBlocked={estop || !motionStartGate.allowed || modeControl.busy}
                    canExecutePlan={
                      !agentConversation.active
                      && !agentConversation.sending
                      && !agentConversation.pending
                      && !agentConversation.uploading
                      && !agentConversation.sessionBusy
                      && !agentConversation.snapshot?.metadata?.archived
                      && !agentConversation.draft.trim()
                      && agentConversation.attachments.length === 0
                      && !agentConversation.replyTo
                      && Boolean(agentConversation.options)
                    }
                    onApprove={(approvalId, approved) => { void agentConversation.decideApproval(approvalId, approved) }}
                    onFocusPoint={handleFocusScenePoint}
                    onCancelTurn={() => { void agentConversation.cancelTurn() }}
                    onExecutePlan={handleExecuteRecipePlan}
                    onDismiss={() => setDismissedRecipeTurnId(visibleAgentRecipe.turnId)}
                  />
                )}
              </>
            )}
            {activeTab === 'map' && (
              <MapView
                initialSelectedMap={selectedSavedMap}
                onMapEditorExitGuardChange={handleMapEditorExitGuardChange}
                onUseMap={(name, pose) => {
                  rememberNavMap(name)
                  setActiveTab('scene')
                  void modeControl.switchMode('nav', { mapName: name, initialPose: pose })
                }}
                onResumeMap={(name, pose) => {
                  setActiveTab('mapping')
                  void modeControl.switchMode('map', { mapName: name, initialPose: pose })
                }}
                onExploreMap={(name, pose) => {
                  setActiveTab('scene')
                  void modeControl.switchMode('explore', { mapName: name, initialPose: pose })
                }}
                productSwitchAllowed={modeControl.allowed}
                productSwitchReason={modeControl.reason}
                onReturnLive={() => handleTabChange(mapReturnTab)}
                returnLabel={mapReturnTab === 'mapping' ? text(locale, 'Mapping', '建图') : text(locale, 'Navigation', '导航')}
                session={sseState.session}
                slamDiag={sseState.slamDiag?.data ?? null}
                showToast={showToast}
                locale={locale}
                notificationBell={renderNotificationBell('inline')}
              />
            )}
          </Suspense>
        </main>

        <div data-chat-slot="global" className="global-task-slot" ref={setGlobalTaskPanelTarget} />
        {!standby && !isObservationMode() && currentTaskPanelTarget && createPortal(
          <>
            <InstructionTaskBar
              controller={instructionTask}
              showComposer={false}
              locale={locale}
              motionStartAllowed={motionStartGate.allowed}
              motionStartBlockedReason={sseState.connected ? motionStartBlockedReason : ''}
              hasNativeTask={Boolean(nativeTaskIdentity) && !instructionOwnsNativeTask}
            />
            {showAgentConversation && (
              <AgentConversation
                locale={locale}
                controller={agentConversation}
                onBotChange={handleBotChange}
                robotPose={robotPose}
                onFocusScenePoint={handleFocusScenePoint}
                recipeOverlayActive={Boolean(sceneWorkspace && visibleAgentRecipe)}
                activeFollowSelection={quickFollowTask}
                motionBlocked={estop || !motionStartGate.allowed || modeControl.busy}
              />
            )}
          </>,
          currentTaskPanelTarget,
        )}
        {!standby && !isObservationMode() && !instructionOwnsNativeTask && <CurrentTaskCard
          container={currentMissionPanelTarget}
          locale={locale}
          showToast={showToast}
          resumeAllowed={motionResumeGate.allowed}
          resumeBlockedReason={motionResumeBlockedReason}
        />
        }
        {estopReleaseDialogOpen && estop && (
          <Suspense fallback={null}>
            <SlideReleaseModal
              open
              locale={locale}
              disabled={!estopResetGate.allowed || estopResetBusy}
              disabledReason={!estopResetGate.allowed ? estopResetBlockedReason : ''}
              onConfirm={() => void executeResetEstop()}
              onCancel={() => setEstopReleaseDialogOpen(false)}
            />
          </Suspense>
        )}
        <ToastContainer toasts={toasts} dismiss={dismiss} onPause={pauseToasts} onResume={resumeToasts} />
      </div>
    </SensorMonitorProvider>
  )
}

function App() {
  if (window.location.pathname === '/ai-answer' || window.location.pathname === '/components/ai-answer') {
    return <Suspense fallback={null}><AIAnswerShowcase /></Suspense>
  }
  const shareToken = new URLSearchParams(window.location.search).get('conversation-share')
  if (shareToken) return <Suspense fallback={null}><SharedConversation token={shareToken} locale={readStoredLocale()} /></Suspense>
  return <MapSettingsProvider><Dashboard /></MapSettingsProvider>
}

export default App
