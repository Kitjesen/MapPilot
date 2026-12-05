import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'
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
  assert.equal(waitingAlerts[0].label, '等待定位')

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

// Active relocalization progress replaces static tf_missing hold with live phase and percentage.
test('surfaces relocalization progress and suppresses duplicate tf_missing', () => {
  const sse = baseSseState({
    mode: { mode: 'nav', active_map: 'office' } as SSEState['mode'],
    slamDiag: {
      type: 'slam_diag',
      data: {
        state: 'LOCALIZING',
        relocalization_progress: {
          active: true,
          phase: 'global_search',
          progress: 0.54,
          attempt: 2,
          elapsed_s: 6.2,
        },
      },
    } as SSEState['slamDiag'],
    stateSnapshot: {
      ts: 100,
      localization: { state: 'relocalizing', pose_fresh: false, confidence: 0 },
    },
  } as Partial<SSEState>)
  const nav = {
    motion: { permission: 'HELD', reason: 'tf_missing' },
    task: { state: 'IDLE', reason: 'tf_missing' },
  } as unknown as NavigationStatusResponse

  assert.deepEqual(deriveSystemAlerts(sse, nav, 100, 'zh'), [
    {
      id: 'loc-relocalizing',
      severity: 'info',
      label: '重定位 第2次 · 全局搜索 54%',
      progress: 0.54,
      dismissible: false,
    },
  ])
})

// Surfaces center-unlock, avoidance degradation, and one-click relocalize alerts.
test('control authority alerts', () => {
  const centerUnlock = baseSseState({
    mode: {
      mode: 'teleop_avoid',
      active_map: null,
      control_state: {
        owner: 'yunzhuo_avoid',
        yunzhuo: { delegated: true, await_center_unlock: true, available: true },
      },
    } as SSEState['mode'],
  })
  assert.deepEqual(
    deriveSystemAlerts(centerUnlock, null, 100, 'zh').map(a => [a.id, a.label]),
    [['rc-center-unlock', '摇杆回中解锁']],
  )

  const degraded = baseSseState({
    mode: {
      mode: 'teleop_avoid',
      active_map: null,
      control_state: {
        owner: 'idle',
        delegation_degraded: true,
        yunzhuo: { delegated: false, await_center_unlock: false, available: false },
      },
    } as SSEState['mode'],
  })
  assert.deepEqual(
    deriveSystemAlerts(degraded, null, 100, 'zh').map(a => [a.id, a.label]),
    [['avoid-degraded', '避障未接管']],
  )

  const rawTeleop = baseSseState({
    mode: {
      mode: 'teleop',
      active_map: null,
      control_state: {
        effective_owner: 'yunzhuo_direct',
        delegated: false,
        mode: 'teleop',
      },
    } as SSEState['mode'],
  })
  assert.deepEqual(deriveSystemAlerts(rawTeleop, null, 100, 'zh'), [])

  const degradedLoc = baseSseState({
    mode: { mode: 'nav', active_map: 'office' } as SSEState['mode'],
    stateSnapshot: {
      ts: 100,
      localization: { state: 'degraded', pose_fresh: true, confidence: 0.5 },
    },
  } as Partial<SSEState>)
  const locAlerts = deriveSystemAlerts(degradedLoc, null, 100, 'zh')
  assert.equal(locAlerts[0]?.id, 'loc-degraded')
  assert.equal(locAlerts[0]?.action, 'relocalize')

  const stripSource = readFileSync(new URL('../src/components/SystemAlertStrip.tsx', import.meta.url), 'utf8')
  assert.match(stripSource, /alert\.action === 'relocalize'/)
  assert.match(stripSource, /自动重定位/)
})
