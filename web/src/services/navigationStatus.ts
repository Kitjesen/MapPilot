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

/** HTTP snapshots and SSE share Gateway timestamps; delayed replies must not rewind them. */
export function latestNavigationStatus(current: NavigationStatusResponse | null, incoming: NavigationStatusResponse | null | undefined): NavigationStatusResponse | null {
  if (!incoming || !Number.isFinite(incoming.ts)) return current
  return current && current.ts > incoming.ts ? current : incoming
}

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
  NOT_REQUESTED: { en: 'Stop not requested', zh: '未请求停止确认' },
  PENDING: { en: 'Awaiting stop confirmation', zh: '等待停止确认' },
  CONFIRMED: { en: 'Stop command confirmed', zh: '停止命令已确认' },
  FAILED: { en: 'Stop confirmation failed', zh: '停止确认失败' },
  UNKNOWN: { en: 'Stop confirmation unknown', zh: '停止确认状态未知' },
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
      ? '定位恢复中，停止已确认'
      : 'Recovering; stop confirmed'
  }
  if (stopConfirmation === 'PENDING') {
    return locale === 'zh'
      ? '定位恢复中，等待停止'
      : 'Recovering; stop pending'
  }
  if (stopConfirmation === 'FAILED') {
    return locale === 'zh'
      ? '定位恢复中，停止确认失败'
      : 'Recovering; stop failed'
  }
  return locale === 'zh'
    ? '定位恢复中'
    : 'Recovering localization'
}

export function navigationTaskLabel(
  state: NavigationTaskState,
  locale: Locale,
  reason = '',
): string {
  if (state === 'PLANNING' && reason === 'planning_waiting') {
    return operatorReasonMessage(reason, locale)
  }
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

function isDebugMode(): boolean {
  return typeof window !== 'undefined'
    && typeof URLSearchParams !== 'undefined'
    && new URLSearchParams(window.location?.search ?? '').get('debug') === '1'
}

/**
 * Convert native reason codes into the short message an operator needs.
 * Known reasons explain the affected step; unknown codes stay hidden unless debug=1.
 */
export function operatorReasonMessage(reason: string, locale: Locale, debug = isDebugMode()): string {
  const value = reason.trim()
  if (!value) return ''

  const messages: Array<[string, string, string]> = [
    ['navigation_session_inactive', '导航未启动', 'Navigation inactive'],
    ['preview_result_invalid', '预览无效', 'Invalid preview'],
    ['goal_outside_static_map', '目标超界', 'Goal out of map'],
    ['goal_snap_exhausted', '重新选点', 'Pick another goal'],
    ['start_occupied', '起点受阻', 'Start blocked'],
    ['start_unsupported', '起点无支撑', 'No start support'],
    ['start_temporary_obstacle', '起点受阻', 'Start blocked'],
    ['start_outside_static_map', '起点超界', 'Start out of map'],
    ['start_snap_exhausted', '起点无效', 'Invalid start'],
    ['goal_not_reached', '终点超差', 'Goal out of tolerance'],
    ['search_iteration_limit', '规划超限', 'Route search limit'],
    ['preview_timeout', '预览超时', 'Preview timed out'],
    ['preview_cancelled', '预览已取消', 'Preview cancelled'],
    ['planner_error', '规划异常', 'Planner error'],
    ['planner_busy', '规划忙碌', 'Planner busy'],
    ['navigation_busy', '导航忙碌', 'Navigation busy'],
    ['odometry_not_ready', '定位未就绪', 'Pose not ready'],
    ['map_odom_tf_not_ready', '坐标未对齐', 'Frames unaligned'],
    ['active_octomap_not_configured', '地图未就绪', 'Map not ready'],
    ['planner_map_identity_missing', '地图未核实', 'Map unverified'],
    ['active_map_changed_during_planning', '地图已变更', 'Map changed'],
    ['frame_epoch_changed', '坐标已变更', 'Frame changed'],
    ['operator_pause', '已暂停', 'Paused'],
    ['support_disconnected', '地形不连通', 'Ground disconnected'],
    ['start_body_occupied', '起点受阻', 'Start blocked'],
    ['goal_body_occupied', '目标受阻', 'Goal blocked'],
    ['collision_stale', '雷达图过期', 'LiDAR map stale'],
    ['local_collision_missing', '无实时雷达图', 'No live LiDAR map'],
    ['odom_missing', '无位姿数据', 'No pose data'],
    ['odom_stale', '位姿已过期', 'Pose stale'],
    ['tf_missing', '坐标未对齐', 'Frames unaligned'],
    ['tf_stale', '坐标已过期', 'Transform stale'],
    ['driver_control_missing', '驱动未连接', 'Driver offline'],
    ['driver_control_stale', '驱动连接超时', 'Driver stale'],
    ['driver_control_not_ready', '驱动未就绪', 'Driver not ready'],
    ['driver_control_rejected', '驱动拒收指令', 'Driver rejected'],
    ['takeover_active', '人工接管中', 'Manual takeover'],
    // Recorded status retains the earlier takeover reason.
    ['operator_takeover_resume_required', '人工接管中', 'Manual takeover'],
    ['loop_hold', '控制暂挂', 'Control held'],
    ['control_hold', '运动暂挂', 'Motion held'],
    ['brake_blocked', '制动受阻', 'Brake blocked'],
    ['cmd_blocked', '无制动空间', 'No brake space'],
    ['cmd_limited', '已限速', 'Speed limited'],
    ['estop_latched', '急停锁定', 'E-stop latched'],
    ['zero_barrier_pending', '等待控制切换', 'Awaiting handoff'],
    ['authority_busy', '控制被占用', 'Control busy'],
    ['authority_lease_expired', '遥控已过期', 'Teleop expired'],
    ['sample_stamp_stale', '遥控超时', 'Teleop stale'],
    ['no_active_authority', '无控制权', 'No control'],
    ['stair_approach', '接近楼梯入口', 'Approaching stairs'],
    ['stair_aligning', '对齐楼梯朝向', 'Aligning to stairs'],
    ['stair_switching', '切换楼梯模式', 'Switching stair mode'],
    ['stair_ascending', '正在上楼', 'Ascending stairs'],
    ['stair_descending', '正在下楼', 'Descending stairs'],
    ['stair_settling', '等待恢复行走', 'Settling before walk'],
    ['stair_restoring', '恢复行走模式', 'Restoring walk mode'],
    ['stair_profile_wait', '等待楼梯模式', 'Awaiting stair mode'],
    ['stair_profile_unsupported', '不支持楼梯模式', 'Stair mode unsupported'],
    ['stair_landing_space', '入口空间不足', 'Landing too small'],
    ['stair_entry_required', '需先到楼梯口', 'Reach stair entry'],
    ['stair_hold_on_flight', '保持楼梯模式', 'Holding stair mode'],
    ['stair_route_wait', '等待楼梯路线', 'Waiting stair route'],
    ['stair_exit_target', '等待出口空间', 'Waiting exit space'],
    ['profile_transition', '切换行走模式', 'Switching walk mode'],
    ['driver_control_profile_transition', '切换行走模式', 'Switching walk mode'],
    ['input_gate_driver_control_profile_transition', '切换行走模式', 'Switching walk mode'],
    ['planning_waiting', '等待通路', 'Waiting for route'],
    ['replan_waiting', '等待绕行', 'Waiting to resume'],
    ['replan_budget_consumed', '重试次数已满', 'Retries exhausted'],
    ['replan_failed_budget_consumed', '重规划失败', 'Replan failed'],
    ['local_no_path', '无局部路线', 'No local path'],
    ['local_blocked', '局部受阻', 'Local path blocked'],
    ['local_near_field_stop', '近场遇障', 'Obstacle ahead'],
    ['execution_stalled', '行进停滞', 'Motion stalled'],
    ['empty_path', '无可用路线', 'No route found'],
    ['localization_not_tracking', '定位未跟踪', 'Not tracking'],
    ['collision_at_trajectory_start', '起点碰撞', 'Start collision'],
    ['visual_servo_target_lost', '跟人目标丢失', 'Target lost'],
    ['visual_servo_perception_stale', '视觉数据过期', 'Vision stale'],
    ['detector_unavailable', '视觉未就绪', 'Vision unavailable'],
    ['follow_blocked_in_teleop_mode', '纯遥控不支持跟人', 'No follow in teleop'],
    ['follow_blocked_in_map_mode', '建图不支持跟人', 'No follow in mapping'],
    ['follow_blocked_in_explore_mode', '探索不支持跟人', 'No follow in explore'],
    ['waiting_for_odometry', '等待定位', 'Waiting for pose'],
    ['odometry_unavailable', '无定位数据', 'No pose data'],
    ['odometry_stale', '定位过期', 'Pose stale'],
    ['goal_reached', '已到达', 'Goal reached'],
    ['reached', '已到达', 'Goal reached'],
    ['native_control_mode_mismatch', '模式同步中', 'Syncing mode'],
    ['native_endpoint_status_missing_or_stale', '状态同步中', 'Status unavailable'],
    ['native_input_gate_not_ready', '等待定位就绪', 'Waiting for inputs'],
    ['native_planner_map_missing', '未加载地图', 'Map not loaded'],
    ['native_resume_required', '需恢复导航', 'Resume navigation'],
    ['native_estop_latched', '急停生效中', 'E-stop active'],
    ['native_navigation_not_ready', '导航未就绪', 'Navigation not ready'],
    ['native_navigation_ready_unavailable', '状态同步中', 'Status unavailable'],
    ['turn_blocked', '原地转向受阻', 'Turn blocked'],
    ['local_planning_blocked', '前方受阻', 'Path blocked'],
    ['local_stuck', '尝试脱困', 'Recovering'],
    ['inside_geofence', '处于禁行区', 'In restricted area'],
    ['geofence', '处于禁行区', 'In restricted area'],
    ['localization_unhealthy', '定位异常', 'Localization fault'],
    ['localization_recovery_active', '定位恢复中', 'Recovering'],
    ['stop_confirmed', '已确认停稳', 'Stop confirmed'],
    ['no_control_authority', '无控制权', 'No control'],
    ['control_state_unknown', '状态同步中', 'State unknown'],
  ]
  const nativeReason = value.startsWith('input_gate_') ? value.slice('input_gate_'.length) : value
  if (nativeReason.startsWith('stop_confirmation_timeout_')) {
    return locale === 'zh' ? '停车确认超时' : 'Stop confirmation timed out'
  }
  if (nativeReason.includes('stop_timeout:') || nativeReason.includes('rpc_timeout:')) {
    return locale === 'zh' ? '运动响应超时' : 'Motion API timed out'
  }
  const match = messages.find(([code]) => nativeReason === code || nativeReason.startsWith(`${code}:`))
  if (match) return locale === 'zh' ? match[1] : match[2]

  if (/^[a-z][a-z0-9_:-]*$/i.test(value)) {
    if (debug) return locale === 'zh' ? `导航状态：${value}` : `Navigation status: ${value}`
    return locale === 'zh' ? '导航受限' : 'Navigation limited'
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
          ? '定位恢复中，目标排队'
          : 'Recovering; goal queued'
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
