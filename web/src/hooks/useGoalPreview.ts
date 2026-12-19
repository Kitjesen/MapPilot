import { useCallback, useEffect, useMemo, useRef, useState } from 'react'
import type { Locale } from '../i18n'
import type { ExplorationStatusResponse, OdometryEvent, PlanPreviewResponse, ToastKind } from '../types'
import * as api from '../services/api'
import type { GoalPickMode } from '../components/scene3d/goalPicking.ts'
import type { GoalMarkerStatus } from '../components/scene3d/goalMarker.ts'
import {
  navigationGoalErrorMessage,
  navigationPlanEndpoint,
  navigationPreviewErrorMessage,
  navigationPreviewIsCurrent,
  sceneGoalHeight,
} from '../services/navigationPreview.ts'
import { operatorReasonMessage } from '../services/navigationStatus.ts'
import { normalizeGoalHeight, type NavigationSelectionMode } from '../components/scene/sceneFormat.ts'

export interface UseGoalPreviewOptions {
  mapOdom: OdometryEvent | null
  poseAvailable: boolean
  robotX: number
  robotY: number
  robotZ: number
  hasGoal: boolean
  observe: boolean
  isMappingWorkspace: boolean
  isMappingSession: boolean
  isExplorationSession: boolean
  navigationSelectionMode: NavigationSelectionMode
  navigationSupportHeight: number | null
  previewDisabledReason: string
  canSendGoal: boolean
  goalDisabledReason: string
  motionStartAllowed: boolean
  motionStartBlockedReason: string
  sessionResetKey: string
  connectionResetKey: string
  locale: Locale
  showToast: (msg: string, kind?: ToastKind) => void
  onSelectFollowOff: () => void
  onGoalConfirmed?: () => void
}

export function useGoalPreview(options: UseGoalPreviewOptions) {
  const {
    mapOdom, poseAvailable, robotX, robotY, robotZ, hasGoal, observe,
    isMappingWorkspace, isMappingSession, isExplorationSession, navigationSelectionMode,
    navigationSupportHeight, previewDisabledReason, canSendGoal, goalDisabledReason,
    motionStartAllowed, motionStartBlockedReason, sessionResetKey, connectionResetKey,
    locale, showToast, onSelectFollowOff, onGoalConfirmed,
  } = options

  const [pendingGoal, setPendingGoal] = useState<{ x: number; y: number; z?: number } | null>(null)
  const [pendingGoalPreview, setPendingGoalPreview] = useState<PlanPreviewResponse | null>(null)
  const [goalPreviewPending, setGoalPreviewPending] = useState(false)
  const [goalSendPending, setGoalSendPending] = useState(false)
  const [goalPreviewError, setGoalPreviewError] = useState<string | null>(null)
  const [goalMaxSpeed, setGoalMaxSpeed] = useState<number | null>(null)
  const [goalYaw, setGoalYaw] = useState<number | undefined>(undefined)
  const [goalHeadingEditing, setGoalHeadingEditing] = useState(false)
  const [goalAcceptanceRadius, setGoalAcceptanceRadius] = useState(0.45)
  const [explorationStatus, setExplorationStatus] = useState<ExplorationStatusResponse | null>(null)
  const [explorationStatusLoading, setExplorationStatusLoading] = useState(false)
  const [directedExplorationBusy, setDirectedExplorationBusy] = useState(false)
  const goalPreviewRequest = useRef(0)

  const invalidatePendingGoalPreview = useCallback(() => {
    ++goalPreviewRequest.current
    setPendingGoalPreview(null)
    setGoalPreviewPending(false)
    setGoalPreviewError(null)
  }, [])

  const clearPendingGoal = useCallback(() => {
    invalidatePendingGoalPreview()
    setPendingGoal(null)
    setGoalYaw(undefined)
    setGoalHeadingEditing(false)
  }, [invalidatePendingGoalPreview])

  useEffect(() => {
    setPendingGoal(null)
    setGoalHeadingEditing(false)
  }, [sessionResetKey])

  useEffect(() => {
    ++goalPreviewRequest.current
    setPendingGoalPreview(null)
    setGoalPreviewPending(false)
    setGoalPreviewError(null)
  }, [connectionResetKey])

  const robotMoving = hasGoal || Math.abs(mapOdom?.vx ?? 0) > 0.05 || Math.abs(mapOdom?.wz ?? 0) > 0.15
  const previewCurrent = navigationPreviewIsCurrent(pendingGoalPreview, mapOdom, robotMoving ? 2.0 : 0.25)
  const previewNeedsRefresh = robotMoving && Boolean(pendingGoalPreview?.feasible)
    && !navigationPreviewIsCurrent(pendingGoalPreview, mapOdom, 0.8)
  const plannedGoal = useMemo(
    () => (previewCurrent ? navigationPlanEndpoint(pendingGoalPreview, pendingGoal) : null),
    [previewCurrent, pendingGoalPreview, pendingGoal],
  )
  const goalPreviewMessage = goalPreviewError ? navigationPreviewErrorMessage(goalPreviewError) : null
  const previewDistance = previewCurrent && typeof pendingGoalPreview?.distance_m === 'number'
    && Number.isFinite(pendingGoalPreview.distance_m) ? pendingGoalPreview.distance_m : null
  const selectedGoalDistance = previewDistance ?? (pendingGoal && poseAvailable && typeof pendingGoal.z === 'number'
    ? Math.hypot(pendingGoal.x - robotX, pendingGoal.y - robotY, pendingGoal.z - robotZ) : null)

  const selectPendingGoal = useCallback((x: number, y: number, selectedZ?: number, mode: GoalPickMode = 'plane') => {
    invalidatePendingGoalPreview()
    const z = normalizeGoalHeight(sceneGoalHeight(mapOdom?.z, selectedZ, mode, navigationSupportHeight))
    const target = { x, y, z: z ?? undefined }
    setPendingGoal(target)
    setGoalYaw(undefined)
    setGoalHeadingEditing(false)
    setGoalPreviewError(z === null
      ? mode === 'surface' ? '等待高度数据' : '等待定位高度' : null)
    onSelectFollowOff()
    return target
  }, [invalidatePendingGoalPreview, mapOdom?.z, navigationSupportHeight, onSelectFollowOff])

  const handlePendingGoal = useCallback(async (x: number, y: number, selectedZ?: number, silent = false) => {
    if (goalHeadingEditing) return
    const request = ++goalPreviewRequest.current
    const z = normalizeGoalHeight(selectedZ)
    if (!silent) {
      setPendingGoalPreview(null)
      setGoalPreviewError(null)
      setGoalPreviewPending(false)
    }
    if (previewDisabledReason) {
      if (!silent) setGoalPreviewError(previewDisabledReason)
      return
    }
    if (z === null) {
      if (!silent) setGoalPreviewError('等待定位高度')
      return
    }
    if (!silent) setGoalPreviewPending(true)
    try {
      const candidate = await api.constructGoalCandidate({
        x, y, z, yaw: goalYaw,
        source: 'map_click', target_type: 'map_point', label: 'scene_click',
        acceptance_radius_m: goalAcceptanceRadius,
        max_speed_mps: goalMaxSpeed ?? undefined,
      })
      if (request !== goalPreviewRequest.current) return
      if (!candidate.ok || candidate.preview?.feasible === false) {
        const reasons = candidate.reasons.length ? candidate.reasons : candidate.preview?.reasons ?? []
        const rawReason = [...new Set(reasons)].join('；') || candidate.error || '路线不可达'
        setPendingGoalPreview(null)
        setGoalPreviewError(rawReason === 'empty_path' ? '无可用路线' : `无法生成路线：${rawReason}`)
        return
      }
      if (!navigationPlanEndpoint(candidate.preview ?? null, { x, y, z })) {
        setPendingGoalPreview(null)
        setGoalPreviewError('规划失败：preview_result_invalid')
        return
      }
      setGoalPreviewError(null)
      setPendingGoalPreview(candidate.preview!)
    } catch (e: unknown) {
      if (request !== goalPreviewRequest.current) return
      if (!silent) setGoalPreviewError(`规划失败：${e instanceof Error ? e.message : String(e)}`)
    } finally {
      if (request === goalPreviewRequest.current) setGoalPreviewPending(false)
    }
  }, [previewDisabledReason, goalAcceptanceRadius, goalHeadingEditing, goalMaxSpeed, goalYaw])

  // Debounced auto-preview when a pending goal is selected, edited, or returns already stale.
  useEffect(() => {
    if (!pendingGoal || previewCurrent || goalPreviewPending || goalSendPending || goalPreviewError || isMappingWorkspace || isMappingSession || isExplorationSession || observe
      || goalHeadingEditing || navigationSelectionMode !== 'single') return
    if (typeof pendingGoal.z !== 'number' || !Number.isFinite(pendingGoal.z)) return
    const timer = window.setTimeout(() => {
      void handlePendingGoal(pendingGoal.x, pendingGoal.y, pendingGoal.z)
    }, 220)
    return () => window.clearTimeout(timer)
  }, [
    goalAcceptanceRadius, goalMaxSpeed, goalHeadingEditing, goalPreviewError, goalPreviewPending, goalYaw, goalSendPending,
    handlePendingGoal, isExplorationSession, isMappingSession, isMappingWorkspace, navigationSelectionMode,
    observe, pendingGoal, pendingGoalPreview, previewCurrent,
  ])

  // Silent background refresh while moving so the confirmation card never flickers.
  useEffect(() => {
    if (!pendingGoal || !previewCurrent || !previewNeedsRefresh || goalSendPending || isMappingWorkspace
      || isMappingSession || isExplorationSession || observe || goalHeadingEditing || navigationSelectionMode !== 'single') return
    if (typeof pendingGoal.z !== 'number' || !Number.isFinite(pendingGoal.z)) return
    const timer = window.setTimeout(() => {
      void handlePendingGoal(pendingGoal.x, pendingGoal.y, pendingGoal.z, true)
    }, 250)
    return () => window.clearTimeout(timer)
  }, [
    goalHeadingEditing, goalSendPending, handlePendingGoal, isExplorationSession, isMappingSession,
    isMappingWorkspace, navigationSelectionMode, observe, pendingGoal,
    previewCurrent, previewNeedsRefresh,
  ])

  const handleGoalHeadingChange = useCallback((heading: number | undefined) => {
    if ((heading !== undefined && !Number.isFinite(heading)) || goalSendPending) return
    invalidatePendingGoalPreview()
    setGoalYaw(heading)
  }, [goalSendPending, invalidatePendingGoalPreview])

  const handleConfirmGoal = useCallback(async () => {
    if (!pendingGoal || goalSendPending) return
    if (goalHeadingEditing || goalPreviewPending || !previewCurrent || !plannedGoal) return
    if (!canSendGoal) {
      showToast(goalDisabledReason || '无法下发目标', 'error')
      return
    }
    const { x, y } = pendingGoal
    setGoalSendPending(true)
    try {
      const res = await api.sendGoal(x, y, {
        z: pendingGoal.z, yaw: goalYaw,
        source: 'map_click', target_type: 'map_point', label: 'scene_click',
        acceptance_radius_m: goalAcceptanceRadius,
        max_speed_mps: goalMaxSpeed ?? undefined,
      })
      if (!res.ok) throw new Error(api.formatCommandAck(res, '导航请求'))
      setPendingGoal(current => (current && current.x === x && current.y === y ? null : current))
      setPendingGoalPreview(null)
      if (typeof onGoalConfirmed === 'function') onGoalConfirmed()
      showToast(api.formatCommandAck(res, `目标 (${x.toFixed(2)}, ${y.toFixed(2)})`), 'info')
    } catch (e: unknown) {
      const message = navigationGoalErrorMessage(e, locale)
      setPendingGoalPreview(null)
      setGoalPreviewError(message)
      showToast(message, 'error')
    } finally {
      setGoalSendPending(false)
    }
  }, [
    canSendGoal, goalAcceptanceRadius, goalDisabledReason, goalHeadingEditing,
    goalMaxSpeed, goalYaw, locale, onGoalConfirmed, pendingGoal, plannedGoal, previewCurrent,
    goalPreviewPending, goalSendPending, showToast,
  ])

  const directGoToPoint = useCallback(async (x: number, y: number, selectedZ?: number, mode: GoalPickMode = 'plane') => {
    if (goalSendPending || goalHeadingEditing || observe || isMappingWorkspace || isMappingSession || isExplorationSession) return
    const target = selectPendingGoal(x, y, selectedZ, mode)
    const z = target.z
    if (previewDisabledReason) {
      setGoalPreviewError(previewDisabledReason)
      showToast(previewDisabledReason, 'error')
      return
    }
    if (!canSendGoal) {
      showToast(goalDisabledReason || '无法下发目标', 'error')
      return
    }
    if (!motionStartAllowed) {
      showToast(motionStartBlockedReason || '当前禁止移动', 'error')
      return
    }
    if (typeof z !== 'number' || !Number.isFinite(z)) return
    const request = ++goalPreviewRequest.current
    setGoalPreviewPending(true)
    setGoalSendPending(true)
    try {
      const candidate = await api.constructGoalCandidate({
        x, y, z, yaw: undefined,
        source: 'map_click', target_type: 'map_point', label: 'scene_dblclick',
        acceptance_radius_m: goalAcceptanceRadius,
        max_speed_mps: goalMaxSpeed ?? undefined,
      })
      if (request !== goalPreviewRequest.current) return
      if (!candidate.ok || candidate.preview?.feasible === false || !navigationPlanEndpoint(candidate.preview ?? null, { x, y, z })) {
        const reasons = candidate.reasons.length ? candidate.reasons : candidate.preview?.reasons ?? []
        const rawReason = [...new Set(reasons)].join('；') || candidate.error || '路线不可达'
        const errText = rawReason === 'empty_path' ? '无可用路线' : `无法生成路线：${rawReason}`
        setPendingGoalPreview(null)
        setGoalPreviewError(errText)
        showToast(navigationPreviewErrorMessage(errText), 'error')
        return
      }
      const res = await api.sendGoal(x, y, {
        z, yaw: undefined,
        source: 'map_click', target_type: 'map_point', label: 'scene_dblclick',
        acceptance_radius_m: goalAcceptanceRadius,
        max_speed_mps: goalMaxSpeed ?? undefined,
      })
      if (!res.ok) throw new Error(api.formatCommandAck(res, '导航请求'))
      setPendingGoal(current => (current && current.x === x && current.y === y ? null : current))
      setPendingGoalPreview(null)
      setGoalPreviewError(null)
      if (typeof onGoalConfirmed === 'function') onGoalConfirmed()
      showToast(`已出发 (${x.toFixed(1)}, ${y.toFixed(1)})`, 'info')
    } catch (e: unknown) {
      if (request !== goalPreviewRequest.current) return
      const message = navigationGoalErrorMessage(e, locale)
      setPendingGoalPreview(null)
      setGoalPreviewError(message)
      showToast(message, 'error')
    } finally {
      if (request === goalPreviewRequest.current) setGoalPreviewPending(false)
      setGoalSendPending(false)
    }
  }, [
    canSendGoal, goalAcceptanceRadius, goalDisabledReason, goalHeadingEditing, goalMaxSpeed,
    goalSendPending, isExplorationSession, isMappingSession, isMappingWorkspace, locale,
    motionStartAllowed, motionStartBlockedReason, observe, onGoalConfirmed, previewDisabledReason,
    selectPendingGoal, showToast,
  ])

  const handleDirectedExploration = useCallback(async () => {
    if (!pendingGoal || !isExplorationSession || directedExplorationBusy) return
    if (!motionStartAllowed) {
      showToast(motionStartBlockedReason || '无法引导探索', 'error')
      return
    }
    const { x, y, z } = pendingGoal
    setDirectedExplorationBusy(true)
    setExplorationStatusLoading(true)
    try {
      const status = await api.fetchExplorationStatus()
      setExplorationStatus(status)
      const nativeTareActive = status.tare?.runtime === 'native_dds'
      if (!status.available || status.backend !== 'tare' || !status.exploring || !nativeTareActive) {
        showToast(status.reason ? operatorReasonMessage(status.reason, locale) : '探索未就绪', 'error')
        return
      }
      await api.setDirectedExplorationTarget(x, y, {
        z: typeof z === 'number' && Number.isFinite(z) ? z : undefined,
        ttl_s: api.DIRECTED_EXPLORATION_TTL_S,
        reason: 'web_scene_selected_point',
      })
      setPendingGoal(current => (current && current.x === x && current.y === y ? null : current))
      setPendingGoalPreview(null)
      showToast(`已引导 (${x.toFixed(1)}, ${y.toFixed(1)})`, 'success')
    } catch (e: unknown) {
      showToast(api.formatCommandError(e, '引导探索失败'), 'error')
    } finally {
      setExplorationStatusLoading(false)
      setDirectedExplorationBusy(false)
    }
  }, [directedExplorationBusy, isExplorationSession, locale, motionStartAllowed, motionStartBlockedReason, pendingGoal, showToast])

  const pendingGoalStatus: GoalMarkerStatus = goalPreviewPending
    ? 'pending'
    : previewCurrent
      ? (goalDisabledReason ? 'blocked' : 'ready')
      : !goalPreviewError
        ? 'pending'
        : (previewDisabledReason || goalPreviewError.startsWith('等待'))
          ? 'blocked'
          : 'error'

  return {
    pendingGoal, setPendingGoal,
    pendingGoalPreview,
    goalPreviewPending,
    goalSendPending,
    goalPreviewError, setGoalPreviewError,
    goalPreviewMessage,
    goalMaxSpeed, setGoalMaxSpeed,
    goalYaw, setGoalYaw,
    goalHeadingEditing, setGoalHeadingEditing,
    goalAcceptanceRadius, setGoalAcceptanceRadius,
    explorationStatus, explorationStatusLoading, directedExplorationBusy,
    previewCurrent, plannedGoal, previewDistance, selectedGoalDistance, pendingGoalStatus,
    invalidatePendingGoalPreview, clearPendingGoal, selectPendingGoal, directGoToPoint,
    handlePendingGoal, handleGoalHeadingChange, handleConfirmGoal, handleDirectedExploration,
  }
}
