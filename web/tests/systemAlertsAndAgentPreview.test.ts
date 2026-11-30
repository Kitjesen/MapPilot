import assert from 'node:assert/strict'
import test from 'node:test'
import { deriveSystemAlerts, pruneDismissedAlerts } from '../src/services/systemAlerts.ts'
import { extractAgentGoalPreview } from '../src/services/agentTargetPreview.ts'
import { buildInspectionRouteRequest, routeDraftDistanceM } from '../src/services/routeDraft.ts'
import type { SSEState } from '../src/types'

function baseSseState(overrides: Partial<SSEState> = {}): SSEState {
  return {
    connected: true,
    lastTruthAt: 1000,
    authoritativeStateSeen: true,
    truthError: null,
    events: [],
    odometry: { x: 1, y: 2, z: 0.3, yaw: 0, vx: 0, vy: 0, wz: 0, ts: 100, frame_id: 'map' },
    robotStatus: { battery: 82 },
    safetyState: { estop: false },
    session: { product: 'nav', mode: 'navigating', active_map: 'office' },
    stateSnapshot: {
      ts: 100,
      localization: { state: 'tracking', pose_fresh: true, confidence: 0.92 },
    },
    stateSnapshotReceivedAt: 100_000,
    slamDiag: { data: { lidar_input_hz: 10 } },
    ...overrides,
  } as unknown as SSEState
}

test('deriveSystemAlerts stays empty when telemetry is healthy', () => {
  const alerts = deriveSystemAlerts(baseSseState(), null, 100, 'zh')
  assert.deepEqual(alerts, [])
})

test('deriveSystemAlerts surfaces critical estop, low battery, and localization loss', () => {
  const state = baseSseState({
    safetyState: { estop: true },
    robotStatus: { battery: 12 },
    stateSnapshot: {
      ts: 100,
      localization: { state: 'lost', pose_fresh: true, confidence: 0.1 },
    },
  } as Partial<SSEState>)
  const alerts = deriveSystemAlerts(state, null, 100, 'zh')
  assert.equal(alerts.length, 3)
  assert.equal(alerts[0].id, 'estop')
  assert.equal(alerts[0].action, 'reset_estop')
  assert.equal(alerts[1].id, 'battery-critical')
  assert.equal(alerts[2].id, 'loc-lost')
})

test('deriveSystemAlerts translates native waiting_for_odometry and ignores stale goal_reached hold', () => {
  const waitingAlerts = deriveSystemAlerts(
    baseSseState(),
    {
      schema_version: 3,
      task: { state: 'IDLE', task_id: '', reason: '' },
      goal_admission: { state: 'BLOCKED', reason: 'waiting_for_odometry' },
      control: { authority: 'NONE', resume_required: false, reason: 'no_control_authority' },
      motion: { permission: 'HELD', observation: 'QUIET', stop_confirmation: 'CONFIRMED', reason: 'waiting_for_odometry' },
      ts: 100,
    },
    100,
    'zh',
  )
  assert.equal(waitingAlerts.length, 1)
  assert.equal(waitingAlerts[0].label, '等待定位数据')

  const staleGoalAlerts = deriveSystemAlerts(
    baseSseState({ session: { product: 'map', mode: 'mapping', active_map: null } } as Partial<SSEState>),
    {
      schema_version: 3,
      task: { state: 'SUCCESS', task_id: 't1', reason: 'goal_reached' },
      goal_admission: { state: 'BLOCKED', reason: 'navigation_session_inactive' },
      control: { authority: 'NONE', resume_required: false, reason: 'no_control_authority' },
      motion: { permission: 'HELD', observation: 'QUIET', stop_confirmation: 'CONFIRMED', reason: 'navigation_session_inactive' },
      ts: 100,
    },
    100,
    'zh',
  )
  assert.deepEqual(staleGoalAlerts, [])
})

test('extractAgentGoalPreview prioritizes pending navigation approval over running tool messages', () => {
  const preview = extractAgentGoalPreview({
    conversation_id: 'conv-1',
    messages: [
      { id: 'm1', turn_id: 't1', seq: 1, role: 'tool', kind: 'navigate_to', text: JSON.stringify({ x: 1, y: 2, z: 0.3 }) },
    ],
    turns: [{ turn_id: 't1', state: 'running' }],
    approvals: [
      {
        approval_id: 'a1',
        turn_id: 't1',
        tool_name: 'start_navigation',
        arguments: { x: 4.5, y: -1.2, z: 0.4, yaw: 1.57 },
        state: 'pending',
      },
    ],
  } as never)
  assert.deepEqual(preview, {
    key: 'approval:a1',
    x: 4.5,
    y: -1.2,
    z: 0.4,
    yaw: 1.57,
    label: 'Bot 待确认目标',
    pendingApproval: true,
  })
})

test('routeDraftDistanceM and loopCount work cleanly on multi-point inspection routes', () => {
  const points = [
    { x: 0, y: 0, z: 0 },
    { x: 3, y: 4, z: 0 },
    { x: 3, y: 4, z: 12 },
  ]
  assert.equal(routeDraftDistanceM(points), 17)
  const req = buildInspectionRouteRequest(
    { identity: { mapId: 'hall', contentEpoch: 2 }, points },
    { id: 'r1', name: '夜巡', tolerance: 0.45, loopCount: 3 },
  )
  assert.equal(req.loop_count, 3)
  assert.equal(req.points.length, 3)
})

// Relocalizing, initializing, and teleop modes must not emit false weak-localization alerts.
test('suppresses non-tracking low-conf', () => {
  const relocState = baseSseState({
    mode: { mode: 'nav', active_map: 'office' } as SSEState['mode'],
    stateSnapshot: {
      ts: 100,
      localization: { state: 'relocalizing', pose_fresh: false, confidence: 0 },
    },
  } as Partial<SSEState>)
  assert.deepEqual(deriveSystemAlerts(relocState, null, 100, 'zh'), [])

  const initState = baseSseState({
    mode: { mode: 'nav', active_map: 'office' } as SSEState['mode'],
    stateSnapshot: {
      ts: 100,
      localization: { state: 'initializing', pose_fresh: true, confidence: 0 },
    },
  } as Partial<SSEState>)
  assert.deepEqual(deriveSystemAlerts(initState, null, 100, 'zh'), [])

  const teleopState = baseSseState({
    mode: { mode: 'teleop_avoid', active_map: null } as SSEState['mode'],
    session: { product: 'nav', mode: 'navigating', active_map: 'office' } as SSEState['session'],
    stateSnapshot: {
      ts: 100,
      localization: { state: 'tracking', pose_fresh: true, confidence: 0.1 },
    },
  } as Partial<SSEState>)
  assert.deepEqual(deriveSystemAlerts(teleopState, null, 100, 'zh'), [])

  const weakTracking = baseSseState({
    mode: { mode: 'nav', active_map: 'office' } as SSEState['mode'],
    stateSnapshot: {
      ts: 100,
      localization: { state: 'tracking', pose_fresh: true, confidence: 0.2 },
    },
  } as Partial<SSEState>)
  assert.deepEqual(deriveSystemAlerts(weakTracking, null, 100, 'zh').map(a => a.id), ['loc-low-conf'])
})

// Clearing an alert removes its dismissed flag so a later recurrence surfaces again.
test('prunes cleared dismissed alerts', () => {
  const initial: Record<string, true> = { 'lidar-lost': true, 'loc-degraded': true }
  const unchanged = pruneDismissedAlerts(initial, ['lidar-lost', 'loc-degraded'])
  assert.equal(unchanged, initial)

  const pruned = pruneDismissedAlerts(initial, ['loc-degraded'])
  assert.deepEqual(pruned, { 'loc-degraded': true })

  const empty = pruneDismissedAlerts(pruned, [])
  assert.deepEqual(empty, {})
})
