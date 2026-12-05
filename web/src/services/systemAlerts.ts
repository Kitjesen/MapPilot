import { text, type Locale } from '../i18n.ts'
import type { NavigationStatusResponse, SSEState } from '../types'
import { formatRelocalizationLabel, mapLocalizationState, readRelocalizationProgress } from './mapLabel.ts'
import { resolveControlState, type ModeSnapshot } from './modeControl.ts'
import { operatorReasonMessage } from './navigationStatus.ts'

export interface SystemAlert {
  id: string
  severity: 'danger' | 'warn' | 'info'
  label: string
  progress?: number | null
  dismissible: boolean
  action?: 'reset_estop' | 'relocalize'
}

function numericField(data: Record<string, unknown> | undefined, key: string): number | null {
  const value = data?.[key]
  if (typeof value === 'number' && Number.isFinite(value)) return value
  return null
}

/** Derive concise abnormal-only alerts from live authoritative telemetry. */
export function deriveSystemAlerts(
  sseState: SSEState,
  liveNavigation: NavigationStatusResponse | null,
  localNowS: number,
  locale: Locale,
  modeSnapshot?: ModeSnapshot | null,
): SystemAlert[] {
  const alerts: SystemAlert[] = []

  if (!sseState.connected && sseState.lastTruthAt !== null) {
    alerts.push({
      id: 'disconnected',
      severity: 'danger',
      label: text(locale, 'Connection lost', '连接中断'),
      dismissible: false,
    })
  }

  if (sseState.safetyState?.estop) {
    alerts.push({
      id: 'estop',
      severity: 'danger',
      label: text(locale, 'E-stop active', '急停生效中'),
      dismissible: false,
      action: 'reset_estop',
    })
  }

  const product = modeSnapshot?.mode ?? sseState.mode?.mode ?? sseState.session?.runtime_mode ?? sseState.session?.product
  const controlState = sseState.connected ? resolveControlState(sseState, modeSnapshot) : null
  if (controlState?.awaitCenterUnlock) {
    alerts.push({
      id: 'rc-center-unlock',
      severity: 'warn',
      label: text(locale, 'Center sticks to unlock', '摇杆回中解锁'),
      dismissible: false,
    })
  }
  const effectiveMode = controlState?.mode ?? product
  const activeTeleopAvoid = modeSnapshot?.teleop_avoid ?? sseState.mode?.teleop_avoid
  const expectsAvoidance = effectiveMode === 'teleop_avoid'
    || (effectiveMode === 'map' && activeTeleopAvoid === true)
  const avoidBypassed = Boolean(
    controlState && (
      (expectsAvoidance && (
        controlState.delegationDegraded
        || controlState.yunzhuoAvailable === false
        || controlState.delegated === false
        || controlState.owner === 'yunzhuo_direct'
      ))
      || ((effectiveMode === 'nav' || effectiveMode === 'explore') && (
        controlState.delegationDegraded
        || controlState.owner === 'yunzhuo_direct'
      ))
    ),
  )
  if (avoidBypassed) {
    alerts.push({
      id: 'avoid-degraded',
      severity: 'warn',
      label: text(locale, 'Avoidance bypassed', '避障未接管'),
      dismissible: false,
    })
  }

  const robot = sseState.robotStatus
  const battery = robot?.battery
  if (sseState.connected && typeof battery === 'number' && Number.isFinite(battery)) {
    const pct = Math.round(battery)
    if (pct <= 15) {
      alerts.push({
        id: 'battery-critical',
        severity: 'danger',
        label: text(locale, `Critical battery ${pct}%`, `电量不足 ${pct}%`),
        dismissible: false,
      })
    } else if (pct <= 25) {
      alerts.push({
        id: 'battery-low',
        severity: 'warn',
        label: text(locale, `Low battery ${pct}%`, `电量偏低 ${pct}%`),
        dismissible: true,
      })
    }
  }

  if (sseState.connected && robot) {
    if (robot.fault === true) {
      alerts.push({
        id: 'body-fault',
        severity: 'danger',
        label: text(locale, 'Body fault', '机身故障'),
        dismissible: false,
      })
    } else if (robot.connected === false) {
      alerts.push({
        id: 'body-offline',
        severity: 'warn',
        label: text(locale, 'Chassis offline', '底盘离线'),
        dismissible: true,
      })
    }
    if (
      typeof robot.motors_online === 'number'
      && typeof robot.motors_total === 'number'
      && robot.motors_total > 0
      && robot.motors_online < robot.motors_total
    ) {
      alerts.push({
        id: 'motors-offline',
        severity: 'warn',
        label: text(
          locale,
          `Motors ${robot.motors_online}/${robot.motors_total}`,
          `电机离线 ${robot.motors_online}/${robot.motors_total}`,
        ),
        dismissible: true,
      })
    }
    if (typeof robot.temperature === 'number' && Number.isFinite(robot.temperature) && robot.temperature > 65) {
      alerts.push({
        id: 'motor-overtemp',
        severity: 'warn',
        label: text(
          locale,
          `Motor temp ${Math.round(robot.temperature)}°C`,
          `电机过温 ${Math.round(robot.temperature)}°C`,
        ),
        dismissible: true,
      })
    }
  }

  const isNonLocMode = product === 'map' || product === 'teleop' || product === 'teleop_avoid'
  const relocProgress = sseState.connected && !isNonLocMode ? readRelocalizationProgress(sseState, localNowS) : null
  let relocalizingActive = false
  if (sseState.connected && !isNonLocMode) {
    const locState = mapLocalizationState(sseState, localNowS)
    const rawConf = sseState.stateSnapshot?.localization?.confidence
    const confRatio = typeof rawConf === 'number' && Number.isFinite(rawConf)
      ? (rawConf <= 1 ? rawConf : rawConf / 100)
      : null
    if (locState === 'relocalizing' || relocProgress?.active) {
      relocalizingActive = Boolean(relocProgress?.active)
      if (relocProgress?.active) {
        alerts.push({
          id: 'loc-relocalizing',
          severity: 'info',
          label: formatRelocalizationLabel(relocProgress, locale),
          progress: relocProgress.progress,
          dismissible: false,
        })
      }
    } else if (locState === 'lost') {
      alerts.push({
        id: 'loc-lost',
        severity: 'danger',
        label: text(locale, 'Localization lost', '定位丢失'),
        dismissible: false,
        action: 'relocalize',
      })
    } else if (locState === 'degraded') {
      alerts.push({
        id: 'loc-degraded',
        severity: 'warn',
        label: text(locale, 'Localization degraded', '定位质量下降'),
        dismissible: true,
        action: 'relocalize',
      })
    } else if (locState === 'stale') {
      alerts.push({
        id: 'loc-stale',
        severity: 'warn',
        label: text(locale, 'Localization stale', '定位更新超时'),
        dismissible: true,
        action: 'relocalize',
      })
    } else if (locState === 'tracking' && confRatio !== null && confRatio < 0.35) {
      alerts.push({
        id: 'loc-low-conf',
        severity: 'warn',
        label: text(locale, 'Weak localization', '定位偏弱'),
        dismissible: true,
        action: 'relocalize',
      })
    }
  }

  const lidarHz = numericField(sseState.slamDiag?.data, 'lidar_input_hz')
  if (sseState.connected && (product === 'map' || product === 'nav' || product === 'explore') && lidarHz === 0) {
    alerts.push({
      id: 'lidar-lost',
      severity: 'warn',
      label: text(locale, 'No LiDAR input', '雷达无输入'),
      dismissible: true,
    })
  }

  if (sseState.connected && liveNavigation && !sseState.safetyState?.estop) {
    const perm = liveNavigation.motion.permission
    const reason = liveNavigation.motion.reason || liveNavigation.task.reason
    if (perm === 'HELD') {
      const nonAutonomyMode = product === 'map' || product === 'teleop' || product === 'teleop_avoid'
      const expectedInNonAutonomy = nonAutonomyMode
        && (reason === 'navigation_session_inactive' || reason === 'native_resume_required')
      const nonFaultReason = reason === 'goal_reached'
        || reason === 'reached'
        || reason === 'stop_confirmed'
        || reason === 'motion_clear'
        || (relocalizingActive && reason === 'tf_missing')
      if (!expectedInNonAutonomy && !nonFaultReason) {
        const msg = reason ? operatorReasonMessage(reason, locale) : text(locale, 'Motion held', '避障或控制暂停')
        alerts.push({
          id: `motion-held:${reason || 'held'}`,
          severity: 'warn',
          label: msg,
          dismissible: true,
        })
      }
    }
  }

  return alerts.slice(0, 3)
}

/** Drop dismissed alert IDs once cleared so a later recurrence surfaces again. */
export function pruneDismissedAlerts(
  dismissed: Record<string, true>,
  activeIds: Iterable<string>,
): Record<string, true> {
  const active = new Set(activeIds)
  let changed = false
  const next: Record<string, true> = {}
  for (const id of Object.keys(dismissed)) {
    if (active.has(id)) next[id] = true
    else changed = true
  }
  return changed ? next : dismissed
}
