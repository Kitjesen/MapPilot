import assert from 'node:assert/strict'
import test from 'node:test'

import { liveNavigationStatus, navigationTaskReasonMessage, operatorReasonMessage, presentNavigationStatus } from '../src/services/navigationStatus.ts'
import type { NavigationStatusResponse } from '../src/types/index.ts'

type StatusInput = {
  task?: NavigationStatusResponse['task']['state']
  admission?: NavigationStatusResponse['goal_admission']['state']
  authority?: NavigationStatusResponse['control']['authority']
  permission?: NavigationStatusResponse['motion']['permission']
  observation?: NavigationStatusResponse['motion']['observation']
  stop?: NavigationStatusResponse['motion']['stop_confirmation']
  taskReason?: string
  admissionReason?: string
  motionReason?: string
}

function status(input: StatusInput = {}): NavigationStatusResponse {
  return {
    schema_version: 3,
    task: { state: input.task ?? 'IDLE', task_id: 'task-1', reason: input.taskReason ?? '' },
    goal_admission: { state: input.admission ?? 'ACCEPTING', reason: input.admissionReason ?? '' },
    control: { authority: input.authority ?? 'AUTONOMY', resume_required: false, reason: '' },
    motion: {
      permission: input.permission ?? 'CLEAR',
      observation: input.observation ?? 'QUIET',
      stop_confirmation: input.stop ?? 'NOT_REQUESTED',
      reason: input.motionReason ?? '',
    },
    ts: 1,
  }
}

test('v3 navigation status uses the complete task vocabulary', () => {
  const labels = new Map([
    ['IDLE', '空闲'],
    ['PLANNING', '规划中'],
    ['EXECUTING', '执行中'],
    ['RECOVERING', '恢复中'],
    ['PAUSED', '已暂停'],
    ['SUCCESS', '已到达'],
    ['FAILED', '失败'],
    ['CANCELLED', '已取消'],
    ['UNKNOWN', '未知'],
  ] as const)

  for (const [state, expected] of labels) {
    assert.equal(presentNavigationStatus(status({ task: state }), 'zh').task.label, expected)
  }
})

test('motion hold does not rewrite the task lifecycle', () => {
  const view = presentNavigationStatus(status({
    task: 'EXECUTING',
    admission: 'BLOCKED',
    authority: 'OPERATOR',
    permission: 'HELD',
  }), 'zh')

  assert.equal(view.task.label, '执行中')
  assert.equal(view.goalAdmission.label, '目标受阻')
  assert.equal(view.control.label, '操作者控制')
  assert.equal(view.motion.permission.label, '运动保持')
})

test('automatic route waiting is visible on an executing task without claiming stop confirmation', () => {
  for (const task of ['EXECUTING', 'RECOVERING'] as const) {
    const sample = status({
      task,
      taskReason: 'replan_waiting',
      observation: 'MOVING',
      stop: 'PENDING',
    })
    const view = presentNavigationStatus(sample, 'zh')

    assert.equal(view.task.state, task)
    assert.equal(view.task.label, '等待绕行')
    assert.equal(view.motion.observation.state, 'MOVING')
    assert.equal(view.motion.stopConfirmation.state, 'PENDING')
    assert.equal(view.motion.permission.state, 'CLEAR')
    assert.equal(
      presentNavigationStatus(sample, 'en').task.label,
      'Waiting to resume',
    )
  }
})

test('legacy exhausted retries remain failed and explain why automatic retry ended', () => {
  for (const reason of ['replan_budget_consumed', 'replan_failed_budget_consumed']) {
    const view = presentNavigationStatus(status({ task: 'FAILED', taskReason: reason }), 'zh')

    assert.equal(view.task.state, 'FAILED')
    assert.equal(view.task.label, '失败')
    assert.match(operatorReasonMessage(reason, 'zh'), /重试次数已满|重规划失败/)
    assert.match(operatorReasonMessage(reason, 'en'), /Retries exhausted|Replan failed/)
    assert.doesNotMatch(operatorReasonMessage(reason, 'zh'), /自动继续|停稳|已暂停/)
  }
})

test('initial route retry remains planning and does not imply an active path or confirmed stop', () => {
  const sample = status({ task: 'PLANNING', taskReason: 'planning_waiting', stop: 'NOT_REQUESTED' })
  const view = presentNavigationStatus(sample, 'zh')
  assert.equal(view.task.state, 'PLANNING')
  assert.equal(view.task.label, '等待通路')
  assert.equal(view.motion.stopConfirmation.state, 'NOT_REQUESTED')
  assert.equal(presentNavigationStatus(sample, 'en').task.label, 'Waiting for route')
})

test('localization hold explains recovery without claiming an unconfirmed physical stop', () => {
  const view = presentNavigationStatus(status({
    task: 'EXECUTING',
    admission: 'BLOCKED',
    permission: 'HELD',
    stop: 'NOT_REQUESTED',
    admissionReason: 'localization_not_tracking',
    motionReason: 'localization_not_tracking',
  }), 'zh')

  assert.equal(view.task.state, 'EXECUTING')
  assert.equal(view.motion.reason, 'localization_not_tracking')
  assert.equal(view.motion.message, '定位恢复中')
  assert.doesNotMatch(view.motion.message, /机器人已停止|机器人停稳/)
  assert.equal(view.goalAdmission.message, '定位恢复中，目标排队')
})

test('localization hold reports stop command confirmation separately from motion', () => {
  const view = presentNavigationStatus(status({
    permission: 'HELD',
    stop: 'CONFIRMED',
    motionReason: 'localization_not_tracking',
  }), 'zh')

  assert.equal(view.motion.message, '定位恢复中，停止已确认')
})

test('legacy localization timeout stays a generic native reason', () => {
  assert.equal(
    navigationTaskReasonMessage('localization_recovery_timeout:localization_not_tracking'),
    'localization_recovery_timeout:localization_not_tracking',
  )
  assert.equal(
    navigationTaskReasonMessage('localization_recovery_timeout:localization_health_stale'),
    'localization_recovery_timeout:localization_health_stale',
  )
  assert.equal(navigationTaskReasonMessage('local_recovery_exhausted'), 'local_recovery_exhausted')
})

test('operator reason copy distinguishes blockers and preserves an unknown reason', () => {
  assert.equal(
    operatorReasonMessage('local_near_field_stop', 'zh'),
    '近场遇障',
  )
  assert.equal(
    operatorReasonMessage('start_body_occupied:voxel_17', 'en'),
    'Start blocked',
  )
  assert.equal(
    operatorReasonMessage('planner_internal_code', 'zh'),
    '导航受限',
  )
  assert.equal(
    operatorReasonMessage('planner_internal_code', 'zh', true),
    '导航状态：planner_internal_code',
  )
  assert.equal(operatorReasonMessage('support_disconnected', 'zh'), '地形不连通')
  assert.equal(operatorReasonMessage('input_gate_collision_stale', 'zh'), '雷达图过期')
  assert.equal(operatorReasonMessage('driver_control_stale', 'zh'), '驱动连接超时')
  assert.equal(operatorReasonMessage('takeover_active', 'zh'), '人工接管中')
  assert.equal(operatorReasonMessage('operator_takeover_resume_required', 'zh'), '人工接管中')
  assert.equal(operatorReasonMessage('control_hold', 'zh'), '运动暂挂')
})

test('short motion reasons', () => {
  const reasons = [
    ['brake_blocked', '制动受阻', 'Brake blocked'],
    ['cmd_blocked', '无制动空间', 'No brake space'],
    ['cmd_limited', '已限速', 'Speed limited'],
    ['loop_hold', '控制暂挂', 'Control held'],
    ['takeover_active', '人工接管中', 'Manual takeover'],
  ] as const
  for (const [reason, zh, en] of reasons) {
    assert.equal(operatorReasonMessage(reason, 'zh'), zh)
    assert.equal(operatorReasonMessage(reason, 'en'), en)
    assert.equal(operatorReasonMessage(`input_gate_${reason}:detail`, 'zh'), zh)
  }
})

test('follow admission failures have truthful operator copy without claiming a stop', () => {
  assert.equal(
    operatorReasonMessage('localization_not_tracking', 'zh'),
    '定位未跟踪',
  )
  assert.equal(
    operatorReasonMessage('collision_at_trajectory_start', 'en'),
    'Start collision',
  )
  assert.doesNotMatch(operatorReasonMessage('localization_not_tracking', 'zh'), /已停止|已停稳/)
})

const stairReasons = [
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
] as const

test('stair phases and profile handoff have operator copy in both languages', () => {
  for (const [reason, zh, en] of stairReasons) {
    assert.equal(operatorReasonMessage(reason, 'zh'), zh)
    assert.equal(operatorReasonMessage(reason, 'en'), en)
    assert.equal(operatorReasonMessage(`${reason}:native_detail`, 'zh'), zh)
    assert.equal(operatorReasonMessage(`${reason}:native_detail`, 'en'), en)
  }
})

test('stair reasons do not infer a paused task or a confirmed physical stop', () => {
  for (const [reason] of stairReasons) {
    for (const task of ['EXECUTING', 'RECOVERING'] as const) {
      const view = presentNavigationStatus(status({
        task, taskReason: reason, motionReason: reason,
        permission: 'HELD', observation: 'MOVING', stop: 'PENDING',
      }), 'zh')
      assert.equal(view.task.state, task)
      assert.equal(view.task.label, task === 'EXECUTING' ? '执行中' : '恢复中')
      assert.equal(view.motion.permission.state, 'HELD')
      assert.equal(view.motion.observation.state, 'MOVING')
      assert.equal(view.motion.stopConfirmation.state, 'PENDING')
      assert.doesNotMatch(operatorReasonMessage(reason, 'zh'), /已停车|已停止|已停稳|已暂停/)
      assert.doesNotMatch(operatorReasonMessage(reason, 'en'), /has stopped|stop confirmed|paused/i)
    }
  }
})

test('ordinary driver faults are not presented as a planned profile transition', () => {
  for (const reason of ['driver_control_stale', 'driver_control_motor_fault', 'input_gate_driver_control_rejected']) {
    assert.doesNotMatch(operatorReasonMessage(reason, 'zh'), /切换行走模式/)
    assert.doesNotMatch(operatorReasonMessage(reason, 'en'), /profile is changing/)
  }
})

test('stop and SDK timeouts do not claim takeover or a confirmed stop', () => {
  for (const reason of [
    'stop_confirmation_timeout_stop_remains_latched',
    'driver_control_transport_error:stop_unconfirmed:stop_timeout:code=3104',
    'input_gate_driver_control_rpc_timeout:code=3104',
  ]) {
    assert.match(operatorReasonMessage(reason, 'zh'), /超时/)
    assert.match(operatorReasonMessage(reason, 'en'), /timed out/)
    assert.doesNotMatch(operatorReasonMessage(reason, 'zh'), /人工接管|已停稳|已停车|拒绝/)
  }
})

test('quiet observation is distinct from stop confirmation', () => {
  const pending = presentNavigationStatus(status({ stop: 'PENDING' }), 'zh')
  const confirmed = presentNavigationStatus(status({ stop: 'CONFIRMED' }), 'zh')
  const failed = presentNavigationStatus(status({ stop: 'FAILED' }), 'zh')

  assert.equal(pending.motion.observation.label, '静止观测')
  assert.equal(pending.motion.stopConfirmation.label, '等待停止确认')
  assert.equal(confirmed.motion.stopConfirmation.label, '停止命令已确认')
  assert.equal(failed.motion.stopConfirmation.label, '停止确认失败')
  const stillMoving = presentNavigationStatus(status({ stop: 'CONFIRMED', observation: 'MOVING' }), 'zh')
  assert.equal(stillMoving.motion.observation.label, '运动中')
  assert.doesNotMatch(stillMoving.motion.stopConfirmation.label, /停稳/)
})

test('obstacle and stalled reasons do not assert a stopped or paused robot', () => {
  for (const reason of ['local_near_field_stop', 'execution_stalled']) {
    const sample = status({
      task: 'RECOVERING', permission: 'HELD', stop: 'PENDING',
      observation: 'MOVING', motionReason: reason,
    })
    sample.task.reason = reason
    const view = presentNavigationStatus(sample, 'zh')
    assert.equal(view.task.state, 'RECOVERING')
    assert.equal(view.motion.stopConfirmation.state, 'PENDING')
    assert.equal(view.motion.observation.state, 'MOVING')
    assert.doesNotMatch(operatorReasonMessage(reason, 'zh'), /已停车|已停稳|已暂停/)
    assert.doesNotMatch(operatorReasonMessage(reason, 'en'), /has stopped|paused/i)
  }
})

test('missing status reports every axis as unknown', () => {
  const view = presentNavigationStatus(null, 'zh')

  assert.equal(view.task.state, 'UNKNOWN')
  assert.equal(view.goalAdmission.state, 'UNKNOWN')
  assert.equal(view.control.state, 'UNKNOWN')
  assert.equal(view.motion.permission.label, '运动权限未知')
  assert.equal(view.motion.observation.label, '运动状态未知')
  assert.equal(view.motion.stopConfirmation.label, '停止确认状态未知')
})

test('nominal and emergency axes have stable labels', () => {
  const nominal = presentNavigationStatus(status({ observation: 'MOVING' }), 'zh')
  assert.equal(nominal.goalAdmission.label, '可接收目标')
  assert.equal(nominal.control.label, '自主控制')
  assert.equal(nominal.motion.permission.label, '允许运动')
  assert.equal(nominal.motion.observation.label, '运动中')

  const emergency = presentNavigationStatus(status({
    admission: 'UNKNOWN',
    authority: 'NONE',
    permission: 'ESTOPPED',
    observation: 'UNKNOWN',
    stop: 'UNKNOWN',
  }), 'zh')
  assert.equal(emergency.control.label, '无控制者')
  assert.equal(emergency.motion.permission.label, '急停保持')
})

test('stale or disconnected status is never presented as motion clear', () => {
  const fresh = { ...status(), ts: 100 }
  const stream = { connected: true, navigationStatus: fresh, stateSnapshot: null, stateSnapshotReceivedAt: null }

  assert.equal(liveNavigationStatus(stream, 103), fresh)
  assert.equal(liveNavigationStatus(stream, 108), null)
  assert.equal(liveNavigationStatus({ ...stream, connected: false }, 103), null)
  assert.equal(presentNavigationStatus(liveNavigationStatus(stream, 108), 'zh').motion.permission.state, 'UNKNOWN')
})
