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
    assert.equal(view.task.label, '等待通路，自动继续')
    assert.equal(view.motion.observation.state, 'MOVING')
    assert.equal(view.motion.stopConfirmation.state, 'PENDING')
    assert.equal(view.motion.permission.state, 'CLEAR')
    assert.equal(
      presentNavigationStatus(sample, 'en').task.label,
      'Waiting for a clear route; navigation will continue automatically',
    )
  }
})

test('legacy exhausted retries remain failed and explain why automatic retry ended', () => {
  for (const reason of ['replan_budget_consumed', 'replan_failed_budget_consumed']) {
    const view = presentNavigationStatus(status({ task: 'FAILED', taskReason: reason }), 'zh')

    assert.equal(view.task.state, 'FAILED')
    assert.equal(view.task.label, '失败')
    assert.match(operatorReasonMessage(reason, 'zh'), /自动重试机会已用完/)
    assert.match(operatorReasonMessage(reason, 'en'), /retry attempts have been exhausted/)
    assert.doesNotMatch(operatorReasonMessage(reason, 'zh'), /自动继续|停稳|已暂停/)
  }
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
  assert.equal(view.motion.message, '定位恢复中，运动指令已保持')
  assert.doesNotMatch(view.motion.message, /机器人已停止|机器人停稳/)
  assert.equal(view.goalAdmission.message, '定位恢复中，新目标会排队等待输入恢复')
})

test('localization hold reports a stopped robot only after stop confirmation', () => {
  const view = presentNavigationStatus(status({
    permission: 'HELD',
    stop: 'CONFIRMED',
    motionReason: 'localization_not_tracking',
  }), 'zh')

  assert.equal(view.motion.message, '定位恢复中，已确认机器人停稳')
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

test('operator reason copy hides native planner codes', () => {
  assert.equal(
    operatorReasonMessage('local_near_field_stop', 'zh'),
    '检测到近场障碍，已请求停车。',
  )
  assert.equal(
    operatorReasonMessage('start_body_occupied:voxel_17', 'en'),
    'The navigation conditions are not met. Check the scene and preview again.',
  )
  assert.equal(
    operatorReasonMessage('planner_internal_code', 'zh'),
    '当前导航条件未满足，请检查现场后重新预览。',
  )
})

test('quiet observation is distinct from stop confirmation', () => {
  const pending = presentNavigationStatus(status({ stop: 'PENDING' }), 'zh')
  const confirmed = presentNavigationStatus(status({ stop: 'CONFIRMED' }), 'zh')
  const failed = presentNavigationStatus(status({ stop: 'FAILED' }), 'zh')

  assert.equal(pending.motion.observation.label, '静止观测')
  assert.equal(pending.motion.stopConfirmation.label, '等待停稳确认')
  assert.equal(confirmed.motion.stopConfirmation.label, '已确认停稳')
  assert.equal(failed.motion.stopConfirmation.label, '停稳确认失败')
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
  assert.equal(view.motion.stopConfirmation.label, '停稳状态未知')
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
