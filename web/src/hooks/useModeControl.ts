import { useCallback, useEffect, useRef, useState } from 'react'
import {
  fetchModeStatus,
  formatModeControlError,
  submitModeStop,
  submitModeSwitch,
  ModeControlError,
  type ModeSnapshot,
  type ModeSwitchRequest,
  type RuntimeMode,
} from '../services/modeControl.ts'
import { isObservationMode } from '../services/observationMode.ts'
import type { LocalizationInitialPose } from '../services/localizationInitialPose.ts'

export interface SwitchModeOptions {
  mapName?: string | null
  initialPose?: LocalizationInitialPose
  teleopAvoid?: boolean
  resetMap?: boolean
  allowMapless?: boolean
  reason?: string
}

export function useModeControl(
  sseMode: ModeSnapshot | null | undefined,
  onModeChanged: (mode: RuntimeMode, restoring: boolean) => void,
  sseConnected?: boolean,
) {
  const observe = isObservationMode()
  const [snapshot, setSnapshot] = useState<ModeSnapshot | null>(null)
  const [available, setAvailable] = useState(false)
  const [submitting, setSubmitting] = useState(false)
  const [error, setError] = useState('')
  const [notice, setNotice] = useState('')
  const availableRef = useRef(false)
  const initialFetchDoneRef = useRef(false)
  const prevConnectedRef = useRef<boolean | undefined>(sseConnected)
  const submittingRef = useRef(false)
  const lastModeRef = useRef<RuntimeMode | null>(null)
  const lastMapRef = useRef<string | null>(null)
  const lastUpdatedAtRef = useRef<number | null>(null)
  const localErrorRef = useRef(false)

  const applySnapshot = useCallback((next: ModeSnapshot, fromCommand = false) => {
    if (
      typeof next.updated_at === 'number'
      && Number.isFinite(next.updated_at)
      && lastUpdatedAtRef.current !== null
      && next.updated_at < lastUpdatedAtRef.current
    ) {
      return
    }
    if (typeof next.updated_at === 'number' && Number.isFinite(next.updated_at)) {
      lastUpdatedAtRef.current = next.updated_at
    }
    const wasAvailable = availableRef.current
    const nextAvailable = next.available !== false
    const nextMap = next.active_map ?? next.map_name ?? null
    const transitioned = next.switching !== true
      && (next.mode !== lastModeRef.current || nextMap !== lastMapRef.current)
    availableRef.current = nextAvailable
    setSnapshot(next)
    setAvailable(nextAvailable)
    if (next.last_error) {
      localErrorRef.current = false
      setError(formatModeControlError(undefined, next.last_error))
    } else if (fromCommand || transitioned || !localErrorRef.current || (!wasAvailable && nextAvailable)) {
      localErrorRef.current = false
      setError('')
    }
    if (next.switching === true) return
    if (transitioned) {
      const restoring = lastModeRef.current === null
      lastModeRef.current = next.mode
      lastMapRef.current = nextMap
      onModeChanged(next.mode, restoring)
    }
  }, [onModeChanged])

  useEffect(() => {
    const wasConnected = prevConnectedRef.current
    prevConnectedRef.current = sseConnected
    if (observe) return
    if (initialFetchDoneRef.current && !(sseConnected === true && wasConnected === false)) return
    initialFetchDoneRef.current = true
    let disposed = false
    fetchModeStatus()
      .then(next => {
        if (!disposed) applySnapshot(next)
      })
      .catch(() => {
        if (!disposed) {
          availableRef.current = false
          setAvailable(false)
          localErrorRef.current = true
          setError('模式服务未连接')
        }
      })
    return () => { disposed = true }
  }, [applySnapshot, observe, sseConnected])

  useEffect(() => {
    if (!sseMode) return
    applySnapshot(sseMode)
  }, [applySnapshot, sseMode])

  const busy = submitting || snapshot?.switching === true

  const switchMode = useCallback(async (mode: RuntimeMode, options: SwitchModeOptions = {}) => {
    if (observe || submittingRef.current || busy) return null
    submittingRef.current = true
    setSubmitting(true)
    localErrorRef.current = false
    setError('')
    setNotice('')
    const request: ModeSwitchRequest = {
      mode,
      ...(options.mapName !== undefined ? { map_name: options.mapName } : {}),
      ...(options.initialPose ? { initial_pose: options.initialPose } : {}),
      ...(options.teleopAvoid !== undefined ? { teleop_avoid: options.teleopAvoid } : {}),
      ...(options.resetMap ? { reset_map: true } : {}),
      ...(options.allowMapless ? { allow_mapless: true } : {}),
      ...(options.reason ? { reason: options.reason } : {}),
    }
    try {
      const next = await submitModeSwitch(request)
      applySnapshot(next, true)
      return next
    } catch (cause) {
      const message = cause instanceof ModeControlError
        ? formatModeControlError(cause.code, cause.message)
        : '切换失败'
      localErrorRef.current = true
      setError(message)
      return null
    } finally {
      submittingRef.current = false
      setSubmitting(false)
    }
  }, [applySnapshot, busy, observe])

  const stopToStandby = useCallback(async (reason = 'operator_stop') => {
    if (observe || submittingRef.current || busy) return null
    submittingRef.current = true
    setSubmitting(true)
    localErrorRef.current = false
    setError('')
    setNotice('')
    try {
      const next = await submitModeStop(reason)
      applySnapshot(next, true)
      return next
    } catch (cause) {
      const message = cause instanceof ModeControlError
        ? formatModeControlError(cause.code, cause.message)
        : '切换失败'
      localErrorRef.current = true
      setError(message)
      return null
    } finally {
      submittingRef.current = false
      setSubmitting(false)
    }
  }, [applySnapshot, busy, observe])

  const toggleMapTeleopAvoid = useCallback(async () => {
    if (!snapshot || snapshot.mode !== 'map') return null
    return switchMode('map', {
      mapName: snapshot.map_name,
      teleopAvoid: !snapshot.teleop_avoid,
      reason: 'operator_toggle_avoid',
    })
  }, [snapshot, switchMode])

  return {
    snapshot,
    mode: snapshot?.mode ?? 'teleop_avoid',
    teleopAvoid: snapshot?.teleop_avoid ?? true,
    activeMap: snapshot?.active_map ?? null,
    exploreRoute: snapshot?.explore_route ?? null,
    available,
    busy,
    error,
    notice,
    message: error || notice || (busy ? '正在切换模式…' : ''),
    allowed: available && !busy && !observe,
    reason: observe
      ? '只读监控'
      : busy
        ? '模式正在切换'
        : available
          ? ''
          : snapshot?.available === false
            ? '控制未连接'
            : error || '正在连接模式服务',
    switchMode,
    stopToStandby,
    toggleMapTeleopAvoid,
    dismiss: () => { if (!busy) { localErrorRef.current = false; setError(''); setNotice('') } },
  }
}
