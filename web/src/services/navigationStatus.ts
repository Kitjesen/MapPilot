import type { Locale } from '../i18n'
import type {
  NavigationControlAuthority,
  NavigationGoalAdmission,
  NavigationMotionObservation,
  NavigationMotionPermission,
  NavigationStopConfirmation,
  NavigationTaskState,
  NavigationStatusResponse,
  SSEState,
} from '../types/index.ts'
import { estimateSceneTime, freshSource } from './sceneTelemetry.ts'

/** Older navigation status is presented as unknown, never as the last good state. */
export const NAVIGATION_STATUS_MAX_AGE_S = 7

/** Return navigation status only while the stream is connected and the status is fresh. */
export function liveNavigationStatus(
  sseState: Pick<SSEState, 'connected' | 'navigationStatus' | 'stateSnapshot' | 'stateSnapshotReceivedAt'>,
  localNowS: number,
): NavigationStatusResponse | null {
  const status = sseState.navigationStatus
  const nowS = estimateSceneTime(localNowS, sseState.stateSnapshot?.ts, sseState.stateSnapshotReceivedAt)
  return sseState.connected && freshSource(status?.ts, nowS, NAVIGATION_STATUS_MAX_AGE_S) ? status : null
}

interface LabeledState<T extends string> {
  state: T
  label: string
}

export interface NavigationStatusPresentation {
  task: {
    state: NavigationTaskState
    label: string
  }
  goalAdmission: LabeledState<NavigationGoalAdmission> & {
    reason: string
    message: string
  }
  control: LabeledState<NavigationControlAuthority> & {
    resumeRequired: boolean
  }
  motion: {
    permission: LabeledState<NavigationMotionPermission>
    observation: LabeledState<NavigationMotionObservation>
    stopConfirmation: LabeledState<NavigationStopConfirmation>
    reason: string
    message: string
  }
}

const TASK_LABELS: Record<NavigationTaskState, { en: string; zh: string }> = {
  IDLE: { en: 'Idle', zh: '空闲' },
  PLANNING: { en: 'Planning', zh: '规划中' },
  EXECUTING: { en: 'Executing', zh: '执行中' },
  RECOVERING: { en: 'Recovering', zh: '恢复中' },
  PAUSED: { en: 'Paused', zh: '已暂停' },
  SUCCESS: { en: 'Reached', zh: '已到达' },
  FAILED: { en: 'Failed', zh: '失败' },
  CANCELLED: { en: 'Cancelled', zh: '已取消' },
  UNKNOWN: { en: 'Unknown', zh: '未知' },
}

const MOTION_PERMISSION_LABELS: Partial<Record<NavigationMotionPermission, { en: string; zh: string }>> = {
  CLEAR: { en: 'Motion clear', zh: '允许运动' },
  HELD: { en: 'Motion held', zh: '运动保持' },
  ESTOPPED: { en: 'Emergency stop held', zh: '急停保持' },
  UNKNOWN: { en: 'Motion permission unknown', zh: '运动权限未知' },
}

const MOTION_OBSERVATION_LABELS: Partial<Record<NavigationMotionObservation, { en: string; zh: string }>> = {
  MOVING: { en: 'Moving', zh: '运动中' },
  QUIET: { en: 'Observed quiet', zh: '静止观测' },
  UNKNOWN: { en: 'Motion state unknown', zh: '运动状态未知' },
}

const STOP_CONFIRMATION_LABELS: Partial<Record<NavigationStopConfirmation, { en: string; zh: string }>> = {
  NOT_REQUESTED: { en: 'Stop not requested', zh: '未请求停稳' },
  PENDING: { en: 'Awaiting stop confirmation', zh: '等待停稳确认' },
  CONFIRMED: { en: 'Stop confirmed', zh: '已确认停稳' },
  FAILED: { en: 'Stop confirmation failed', zh: '停稳确认失败' },
  UNKNOWN: { en: 'Stop confirmation unknown', zh: '停稳状态未知' },
}

const GOAL_ADMISSION_LABELS: Partial<Record<NavigationGoalAdmission, { en: string; zh: string }>> = {
  ACCEPTING: { en: 'Accepting goals', zh: '可接收目标' },
  BLOCKED: { en: 'Goal blocked', zh: '目标受阻' },
  UNKNOWN: { en: 'Goal admission unknown', zh: '目标准入未知' },
}

const CONTROL_AUTHORITY_LABELS: Partial<Record<NavigationControlAuthority, { en: string; zh: string }>> = {
  AUTONOMY: { en: 'Autonomy control', zh: '自主控制' },
  OPERATOR: { en: 'Operator control', zh: '操作者控制' },
  NONE: { en: 'No controller', zh: '无控制者' },
  UNKNOWN: { en: 'Control authority unknown', zh: '控制权未知' },
}

function labelState<T extends string>(
  state: T,
  labels: Partial<Record<T, { en: string; zh: string }>>,
  locale: Locale,
): LabeledState<T> {
  const label = labels[state]
  return { state, label: label ? label[locale] : state }
}

function normalizeTaskState(value: unknown): NavigationTaskState {
  if (typeof value !== 'string' || !value.trim()) return 'UNKNOWN'
  const candidate = value.trim().toUpperCase()
  return candidate in TASK_LABELS ? candidate as NavigationTaskState : 'UNKNOWN'
}

function localizationRecoveryMessage(
  reason: string,
  stopConfirmation: NavigationStopConfirmation,
  locale: Locale,
): string {
  if (!reason.startsWith('localization_')) return ''
  if (stopConfirmation === 'CONFIRMED') {
    return locale === 'zh'
      ? '定位恢复中，已确认机器人停稳'
      : 'Localization recovery in progress; robot stop is confirmed'
  }
  if (stopConfirmation === 'PENDING') {
    return locale === 'zh'
      ? '定位恢复中，正在等待停稳确认'
      : 'Localization recovery in progress; awaiting stop confirmation'
  }
  if (stopConfirmation === 'FAILED') {
    return locale === 'zh'
      ? '定位恢复中，停稳确认失败'
      : 'Localization recovery in progress; stop confirmation failed'
  }
  return locale === 'zh'
    ? '定位恢复中，运动指令已保持'
    : 'Localization recovery in progress; motion commands are held'
}

export function navigationTaskLabel(
  state: NavigationTaskState,
  locale: Locale,
  reason = '',
): string {
  if (['EXECUTING', 'RECOVERING'].includes(state) && reason === 'replan_waiting') {
    return operatorReasonMessage(reason, locale)
  }
  return TASK_LABELS[state][locale]
}

export function navigationTaskReasonMessage(reason: string): string {
  // Localization gaps are a motion hold, not a terminal timeout.  Keep the
  // native reason available to the generic operator copy instead of reviving
  // the old timeout message for stale status records.
  return reason
}

/**
 * Convert native reason codes into the short message an operator needs.
 * The native value remains available in the technical details drawer; it is
 * deliberately not allowed to become the primary operator copy.
 */
export function operatorReasonMessage(reason: string, locale: Locale): string {
  const value = reason.trim()
  if (!value) return ''

  const messages: Array<[string, string, string]> = [
    ['replan_waiting', '等待通路，自动继续', 'Waiting for a clear route; navigation will continue automatically'],
    ['replan_budget_consumed', '自动重试机会已用完。', 'Automatic retry attempts have been exhausted.'],
    ['replan_failed_budget_consumed', '重规划失败，自动重试机会已用完。', 'Replanning failed; automatic retry attempts have been exhausted.'],
    ['local_no_path', '暂未生成局部路线。', 'No local route is available yet.'],
    ['local_blocked', '局部路线受阻。', 'The local route is blocked.'],
    ['local_near_field_stop', '检测到近场障碍，已请求停车。', 'A near-field obstacle was detected; a stop was requested.'],
    ['execution_stalled', '运动进展不足，请查看当前任务状态。', 'Motion progress is insufficient. Check the current task state.'],
    ['local_recovery_exhausted', '当前路线无法脱困，请重新预览。', 'The current route could not recover. Preview it again.'],
    ['empty_path', '没有生成可执行路线，请换一个目标。', 'No executable route was generated. Choose another goal.'],
  ]
  const match = messages.find(([code]) => value === code || value.startsWith(`${code}:`))
  if (match) return locale === 'zh' ? match[1] : match[2]

  // Bare snake-case values are implementation details, not operator copy.
  if (/^[a-z][a-z0-9_:-]*$/i.test(value)) {
    return locale === 'zh' ? '当前导航条件未满足，请检查现场后重新预览。' : 'The navigation conditions are not met. Check the scene and preview again.'
  }
  return value
}

export function presentNavigationStatus(
  status: NavigationStatusResponse | null | undefined,
  locale: Locale,
): NavigationStatusPresentation {
  const state = normalizeTaskState(status?.task?.state)
  const motion = status?.motion
  const goalAdmission = status?.goal_admission
  const control = status?.control
  const motionReason = motion?.reason ?? ''
  const stopConfirmation = motion?.stop_confirmation ?? 'UNKNOWN'
  const localizationRecovery = localizationRecoveryMessage(motionReason, stopConfirmation, locale)
  const goalAdmissionReason = goalAdmission?.reason ?? ''

  return {
    task: { state, label: navigationTaskLabel(state, locale, status?.task?.reason) },
    goalAdmission: {
      ...labelState(goalAdmission?.state ?? 'UNKNOWN', GOAL_ADMISSION_LABELS, locale),
      reason: goalAdmissionReason,
      message: goalAdmissionReason.startsWith('localization_')
        ? locale === 'zh'
          ? '定位恢复中，新目标会排队等待输入恢复'
          : 'Localization recovery in progress; new goals stay queued until inputs recover'
        : '',
    },
    control: {
      ...labelState(control?.authority ?? 'UNKNOWN', CONTROL_AUTHORITY_LABELS, locale),
      resumeRequired: control?.resume_required === true,
    },
    motion: {
      permission: labelState(motion?.permission ?? 'UNKNOWN', MOTION_PERMISSION_LABELS, locale),
      observation: labelState(motion?.observation ?? 'UNKNOWN', MOTION_OBSERVATION_LABELS, locale),
      stopConfirmation: labelState(stopConfirmation, STOP_CONFIRMATION_LABELS, locale),
      reason: motionReason,
      message: localizationRecovery,
    },
  }
}
