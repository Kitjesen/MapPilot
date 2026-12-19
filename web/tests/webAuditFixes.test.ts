import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'
import { runInNewContext } from 'node:vm'
import test from 'node:test'
import ts from 'typescript'
import * as truth from '../src/services/authoritativeTruth.ts'
import * as mapScene from '../src/services/mapSceneState.ts'
import * as telemetry from '../src/services/jointTelemetryStream.ts'
import * as motionTelemetry from '../src/services/motionTelemetryStream.ts'
import * as navigation from '../src/services/navigationStatus.ts'
import { readRelocalizationProgress } from '../src/services/mapLabel.ts'
import { deriveSystemAlerts } from '../src/services/systemAlerts.ts'
import { hasRequestedTeleopMotion } from '../src/services/sceneTelemetry.ts'
import { NOMINAL_GO2_FOOT_OFFSET_M, NOMINAL_THUNDER_V4_FOOT_OFFSET_M, trajectoryZShift } from '../src/services/mapProjectionHeight.ts'
import type { NavigationStatusResponse, SSEState, StateResponse } from '../src/types/index.ts'

function readSrc(relPath: string): string {
  return readFileSync(new URL(`../src/${relPath}`, import.meta.url), 'utf8')
}

function mountUseSSE(fetchState: () => Promise<StateResponse>, fetchPath: () => Promise<unknown> = async () => null) {
  const code = ts.transpileModule(readSrc('hooks/useSSE.ts'), {
    compilerOptions: { module: ts.ModuleKind.CommonJS, target: ts.ScriptTarget.ES2022 },
  }).outputText
  let now = 1_000_000
  let cursor = 0
  let timerId = 0
  const timers = new Map<number, () => void>()
  const slots: Array<{ value?: unknown; deps?: unknown[]; cleanup?: () => void }> = []
  let effects: Array<() => void> = []
  const sockets: FakeSource[] = []

  class FakeSource {
    onopen: (() => void) | null = null
    onmessage: ((event: { data: string }) => void) | null = null
    onerror: (() => void) | null = null
    closed = false
    constructor() { sockets.push(this) }
    close() { this.closed = true }
    emit(payload: object) { this.onmessage?.({ data: JSON.stringify(payload) }) }
  }

  const exports: Partial<typeof import('../src/hooks/useSSE.ts')> = {}
  runInNewContext(code, {
    exports,
    require: (name: string) => {
      if (name === 'react') return {
        useState(initial: unknown) {
          const slot = cursor++
          slots[slot] ??= { value: typeof initial === 'function' ? initial() : initial }
          return [slots[slot].value, (update: unknown) => {
            slots[slot].value = typeof update === 'function' ? update(slots[slot].value) : update
          }]
        },
        useRef(value: unknown) {
          const slot = cursor++
          slots[slot] ??= { value: { current: value } }
          return slots[slot].value
        },
        useCallback(callback: unknown, deps: unknown[]) {
          const slot = cursor++
          const previous = slots[slot]
          if (!previous?.deps || deps.some((v, i) => !Object.is(v, previous.deps?.[i]))) {
            slots[slot] = { value: callback, deps }
          }
          return slots[slot].value
        },
        useEffect(effect: () => void | (() => void), deps: unknown[]) {
          const slot = cursor++
          const previous = slots[slot]
          if (!previous?.deps || deps.some((v, i) => !Object.is(v, previous.deps?.[i]))) {
            effects.push(() => {
              previous?.cleanup?.()
              slots[slot] = { deps, cleanup: effect() || undefined }
            })
          }
        },
      }
      if (name.endsWith('/api')) return {
        fetchState,
        fetchPath,
        fetchSceneGraph: async () => null,
        fetchLocations: async () => null,
        fetchAppBootstrap: async () => null,
        fetchAppCapabilities: async () => null,
      }
      if (name.endsWith('/authoritativeTruth')) return truth
      if (name.endsWith('/navigationStatus')) return navigation
      if (name.endsWith('/mapSceneState.ts')) return mapScene
      if (name.endsWith('/jointTelemetryStream.ts')) return telemetry
      if (name.endsWith('/motionTelemetryStream.ts')) return motionTelemetry
      throw new Error(name)
    },
    EventSource: FakeSource,
    Date: { now: () => now },
    performance: { now: () => now },
    Error,
    setTimeout: (cb: () => void) => { timers.set(++timerId, cb); return timerId },
    clearTimeout: (id: number) => { timers.delete(id) },
    setInterval: () => ++timerId,
    clearInterval: () => { },
  })

  const runHook = exports.useSSE!
  const render = () => {
    cursor = 0
    effects = []
    const result = runHook(undefined, true)
    effects.forEach(effect => effect())
    return result
  }
  render()
  return {
    state: () => render(),
    refresh: () => render().refresh(),
    get socket() { return sockets[sockets.length - 1] },
    advance: (ms: number) => { now += ms },
    runTimers: () => {
      const pending = [...timers.values()]
      timers.clear()
      pending.forEach(cb => cb())
    },
    cleanup: () => slots.forEach(slot => slot.cleanup?.()),
  }
}

function makeNavStatus(ts: number, state: NavigationStatusResponse['task']['state'], taskId: string | null): NavigationStatusResponse {
  return {
    schema_version: 3,
    ts,
    task: { state, task_id: taskId, reason: '' },
    goal_admission: { state: 'ACCEPTING', reason: '' },
    control: { authority: 'AUTONOMY', resume_required: false, reason: '' },
    motion: { permission: 'CLEAR', observation: 'MOVING', stop_confirmation: 'NOT_REQUESTED', reason: '' },
  }
}

// #14: Auto-preview does not wipe /api/v1/goal rejection errors, and failures toast immediately.
test('#14 goal rejection preserves error card and surfaces toast without auto-preview wipe', async () => {
  const hookSrc = readSrc('hooks/useGoalPreview.ts')
  const ast = ts.createSourceFile('useGoalPreview.ts', hookSrc, ts.ScriptTarget.Latest, true, ts.ScriptKind.TS)
  const findCall = (match: (call: ts.CallExpression) => boolean) => {
    let found: ts.CallExpression | undefined
    const visit = (node: ts.Node) => {
      if (!found && ts.isCallExpression(node) && match(node)) found = node
      ts.forEachChild(node, visit)
    }
    visit(ast)
    assert.ok(found)
    return found
  }

  const autoPreview = findCall(
    c => c.expression.getText(ast) === 'useEffect'
      && c.arguments[0]?.getText(ast).includes('void handlePendingGoal(pendingGoal.x, pendingGoal.y, pendingGoal.z)'),
  )
  let scheduled = 0
  const evalFn = (expr: ts.Expression, ctx: Record<string, unknown>) => runInNewContext(
    ts.transpileModule(`(${expr.getText(ast)})`, {
      compilerOptions: { target: ts.ScriptTarget.ES2022, module: ts.ModuleKind.CommonJS },
    }).outputText,
    ctx,
  )
  const runAutoPreview = (goalPreviewError: string | null) => {
    scheduled = 0
    const fn = evalFn(autoPreview.arguments[0], {
      pendingGoal: { x: 2, y: 3, z: 0.4 },
      previewCurrent: false,
      goalPreviewPending: false,
      goalSendPending: false,
      goalPreviewError,
      isMappingWorkspace: false,
      isMappingSession: false,
      isExplorationSession: false,
      observe: false,
      goalHeadingEditing: false,
      navigationSelectionMode: 'single',
      window: { setTimeout: () => { scheduled += 1; return 1 }, clearTimeout() { } },
      handlePendingGoal() { },
    }) as () => void
    fn()
  }

  runAutoPreview('目标未接受：急停锁定')
  assert.equal(scheduled, 0, 'existing goalPreviewError must suppress auto-preview timer')
  runAutoPreview(null)
  assert.equal(scheduled, 1, 'clearing error allows auto-preview to run')

  const confirmCall = findCall(
    c => c.expression.getText(ast) === 'useCallback'
      && c.arguments[0]?.getText(ast).includes('api.sendGoal'),
  )
  let preview: unknown = { feasible: true }
  let error: string | null = null
  const toasts: Array<[string, string]> = []
  const confirm = evalFn(confirmCall.arguments[0], {
    pendingGoal: { x: 2, y: 3, z: 0.4 },
    goalSendPending: false,
    goalHeadingEditing: false,
    goalPreviewPending: false,
    previewCurrent: true,
    plannedGoal: { x: 2, y: 3, z: 0.4, offset: 0 },
    canSendGoal: true,
    goalDisabledReason: '',
    goalYaw: undefined,
    goalAcceptanceRadius: 0.45,
    goalMaxSpeed: null,
    locale: 'zh',
    api: {
      sendGoal: async () => { throw new Error('estop_latched') },
      formatCommandAck: () => 'rejected',
    },
    navigationGoalErrorMessage: (e: unknown) => `目标未接受：${e instanceof Error ? e.message : String(e)}`,
    setGoalSendPending() { },
    setPendingGoal() { },
    setPendingGoalPreview: (v: unknown) => { preview = v },
    setGoalPreviewError: (v: string | null) => { error = v },
    showToast: (msg: string, kind: string) => toasts.push([msg, kind]),
  }) as () => Promise<void>

  await confirm()
  assert.equal(preview, null)
  assert.equal(error, '目标未接受：estop_latched')
  assert.deepEqual(toasts, [['目标未接受：estop_latched', 'error']])
})

// #15-web & #22: Clear paths/pose/slamDiag on terminal/new-task, disconnect/reconnect, and mode/map changes.
test('#15 #22 useSSE clears stale paths, pose, and slamDiag across task end, reconnect, and mode switch', async () => {
  const httpState: StateResponse = {
    schema_version: 4,
    ts: 200,
    mode: { mode: 'nav', active_map: 'map_b', updated_at: 2 },
    session: { active_map: 'map_b' },
    localization: { state: 'relocalizing', pose_fresh: false, odometry: { x: 9, y: 9, z: 0.4, yaw: 0, frame_id: 'map', ts: 200 } },
  } as unknown as StateResponse

  const h = mountUseSSE(async () => httpState)
  try {
    h.socket.onopen?.()
    h.socket.emit({
      type: 'snapshot',
      data: {
        schema_version: 4,
        ts: 100,
        mode: { mode: 'nav', active_map: 'map_a', updated_at: 1 },
        session: { active_map: 'map_a' },
        localization: { state: 'tracking', pose_fresh: true, odometry: { x: 1, y: 2, z: 0.4, yaw: 0, frame_id: 'map', ts: 100 } },
        navigation: makeNavStatus(100, 'EXECUTING', 'task-1'),
      },
    })
    h.socket.emit({ type: 'global_path', points: [{ x: 1, y: 2, z: 0.4 }, { x: 4, y: 2, z: 0.4 }], frame_id: 'map', stamp_s: 100 })
    h.socket.emit({ type: 'local_path', points: [{ x: 1, y: 2, z: 0.4 }, { x: 2, y: 2, z: 0.4 }], frame_id: 'map', stamp_s: 100 })
    assert.equal(h.state().globalPath?.points.length, 2)
    assert.equal(h.state().motionTelemetry.getSnapshot().globalPath?.points.length, 2)
    assert.equal(h.state().localPath?.points.length, 2)
    assert.equal(h.state().motionTelemetry.getSnapshot().localPath?.points.length, 2)

    // Task completion (SUCCESS) clears stale globalPath immediately.
    h.socket.emit({ type: 'navigation_status', data: makeNavStatus(101, 'SUCCESS', 'task-1') })
    assert.equal(h.state().globalPath, null)
    assert.equal(h.state().motionTelemetry.getSnapshot().globalPath, null)

    // Preempting Goal A with Goal B (task_id change) clears Goal A's path before Goal B plans.
    h.socket.emit({ type: 'navigation_status', data: makeNavStatus(102, 'EXECUTING', 'task-2') })
    h.socket.emit({ type: 'global_path', points: [{ x: 1, y: 2, z: 0.4 }, { x: 5, y: 2, z: 0.4 }], frame_id: 'map', stamp_s: 102 })
    assert.equal(h.state().globalPath?.points.length, 2)
    h.socket.emit({ type: 'navigation_status', data: makeNavStatus(103, 'PLANNING', 'task-3') })
    assert.equal(h.state().globalPath, null)
    assert.equal(h.state().motionTelemetry.getSnapshot().globalPath, null)

    // Same task_id entering EXECUTING keeps its newly planned path.
    h.socket.emit({ type: 'global_path', points: [{ x: 1, y: 2, z: 0.4 }, { x: 6, y: 3, z: 0.4 }], frame_id: 'map', stamp_s: 104 })
    h.socket.emit({ type: 'navigation_status', data: makeNavStatus(105, 'EXECUTING', 'task-3') })
    assert.equal(h.state().globalPath?.points.length, 2)

    // Relocalization progress updates under steady state bypass the 2s periodic throttle immediately.
    h.socket.emit({
      type: 'slam_diag',
      data: {
        state: 'TRACKING',
        localizer_health: 'LOCKED',
        relocalization_progress: { active: true, phase: 'global_search', progress: 0.25, attempt: 1, elapsed_s: 1.0 },
      },
    })
    assert.equal((h.state().slamDiag?.data?.relocalization_progress as { progress: number }).progress, 0.25)
    h.socket.emit({
      type: 'slam_diag',
      data: {
        state: 'TRACKING',
        localizer_health: 'LOCKED',
        relocalization_progress: { active: true, phase: 'icp_refine', progress: 0.72, attempt: 1, elapsed_s: 2.1 },
      },
    })
    assert.equal((h.state().slamDiag?.data?.relocalization_progress as { phase: string }).phase, 'icp_refine')
    assert.equal((h.state().slamDiag?.data?.relocalization_progress as { progress: number }).progress, 0.72)

    // Disconnect clears localPath (React + motionTelemetry) and slamDiag.
    h.socket.onerror?.()
    assert.equal(h.state().localPath, null)
    assert.equal(h.state().motionTelemetry.getSnapshot().localPath, null)
    assert.equal(h.state().slamDiag, null)

    // Reconnect snapshot reporting a map change while disconnected clears pose, paths, and slamDiag.
    h.runTimers()
    h.socket.onopen?.()
    h.socket.emit({
      type: 'slam_diag',
      data: { state: 'LOCALIZING', relocalization_progress: { active: true, phase: 'saved_pose', progress: 0.4, attempt: 1, elapsed_s: 1 } },
    })
    h.socket.emit({ type: 'local_path', points: [{ x: 1, y: 1, z: 0.4 }], frame_id: 'map', stamp_s: 106 })
    assert.ok(h.state().slamDiag)
    assert.ok(h.state().localPath)
    await h.refresh()
    assert.equal(h.state().mode?.active_map, 'map_b')
    assert.equal(h.state().odometry, null)
    assert.equal(h.state().motionTelemetry.getSnapshot().odometry, null)
    assert.equal(h.state().globalPath, null)
    assert.equal(h.state().localPath, null)
    assert.equal(h.state().motionTelemetry.getSnapshot().localPath, null)
    assert.equal(h.state().slamDiag, null)
  } finally {
    h.cleanup()
  }
})

// #15-web: Scene3D checks freshSource on motion.localPath in both rAF and effect paths.
test('#15 Scene3D guards motion.localPath freshness so stale ribbons never resurrect', () => {
  const scene3d = readSrc('components/Scene3D.tsx')
  assert.match(scene3d, /freshSource\(motion\.localPath\.stamp_s,\s*sceneNowS\)/)
  assert.match(scene3d, /freshSource\(motion\.localPath\.stamp_s,\s*nowS\)/)
  const sceneView = readSrc('components/SceneView.tsx')
  assert.match(sceneView, /snapshotStampS=\{sseState\.stateSnapshot\?\.ts \?\? null\}/)
  assert.match(sceneView, /snapshotReceivedAtMs=\{sseState\.stateSnapshotReceivedAt \?\? null\}/)
})

// #16: teleop_avoid / map avoidance detour local_path renders from Rust navd schema or live avoid path.
test('#16 hasRequestedTeleopMotion activates for navd active_cmd_source, operator_motion, and live avoid paths', () => {
  const freshLocal = { points: [{ x: 0, y: 0, z: 0.4 }, { x: 1, y: 0.2, z: 0.4 }], stamp_s: 100 }
  assert.equal(hasRequestedTeleopMotion({
    connected: true,
    nativeFresh: true,
    nativeStatus: { active_cmd_source: 'teleop', control_mode: 'teleop_avoid' },
    cmdVel: null,
    avoidModeActive: false,
    localPath: null,
    nowS: 100.5,
  }), true)

  assert.equal(hasRequestedTeleopMotion({
    connected: true,
    nativeFresh: true,
    nativeStatus: { active_cmd_source: 'none', control_mode: 'teleop_avoid' },
    cmdVel: { operator_motion: { status: { has_active_sample: true } } },
    avoidModeActive: false,
    localPath: null,
    nowS: 100.5,
  }), true)

  assert.equal(hasRequestedTeleopMotion({
    connected: true,
    nativeFresh: false,
    nativeStatus: null,
    cmdVel: null,
    avoidModeActive: true,
    localPath: freshLocal,
    nowS: 101.0,
  }), true)

  // Stale path or nav-mode idle path must not enable local path rendering.
  assert.equal(hasRequestedTeleopMotion({
    connected: true,
    nativeFresh: false,
    nativeStatus: null,
    cmdVel: null,
    avoidModeActive: true,
    localPath: freshLocal,
    nowS: 110.0,
  }), false)
  assert.equal(hasRequestedTeleopMotion({
    connected: true,
    nativeFresh: false,
    nativeStatus: null,
    cmdVel: null,
    avoidModeActive: false,
    localPath: freshLocal,
    nowS: 100.5,
  }), false)
  assert.equal(hasRequestedTeleopMotion({
    connected: false,
    nativeFresh: true,
    nativeStatus: { active_cmd_source: 'teleop' },
    cmdVel: null,
    avoidModeActive: true,
    localPath: freshLocal,
    nowS: 100.5,
  }), false)
})

// #17: trajectoryZShift follows nearest path point on ramps/stairs and activeGoalMarker shares the shift.
test('#17 trajectoryZShift stays grounded on ramps/stairs and activeGoalMarker applies the same shift', () => {
  const rampPath = [
    { x: 0, y: 0, z: 0.39 },
    { x: 2, y: 0, z: 0.89 },
    { x: 4, y: 0, z: 1.39 },
  ]
  // Robot at top of ramp (z=1.39, +1.0 m above points[0].z=0.39) must still receive -0.39 shift.
  assert.equal(trajectoryZShift(rampPath, 'thunder_v4', true, 4, 0, 1.39), -NOMINAL_THUNDER_V4_FOOT_OFFSET_M)
  assert.equal(trajectoryZShift(rampPath, 'go2', true, 2, 0, 0.89), -NOMINAL_GO2_FOOT_OFFSET_M)

  // Already floor-height path (0.0 -> 1.0 while body is at 1.39) must not be shifted again.
  const floorPath = [
    { x: 0, y: 0, z: 0.0 },
    { x: 2, y: 0, z: 0.5 },
    { x: 4, y: 0, z: 1.0 },
  ]
  assert.equal(trajectoryZShift(floorPath, 'thunder_v4', true, 4, 0, 1.39), 0)

  // Multi-level switchback at same XY picks the level closest to robotZ.
  const switchback = [
    { x: 0, y: 0, z: 0.39 },
    { x: 2, y: 0, z: 1.89 },
    { x: 0, y: 0, z: 3.39 },
  ]
  assert.equal(trajectoryZShift(switchback, 'thunder_v4', true, 0, 0, 3.39), -NOMINAL_THUNDER_V4_FOOT_OFFSET_M)

  const scene3d = readSrc('components/Scene3D.tsx')
  assert.match(scene3d, /const shift = trajectoryZShift\(path, robotModel, robotValid, robotX, robotY, robotZ\)\s+const nextZ = \(last\.z \?\? 0\) \+ shift \+ 0\.05/)
})

// #22: Stale slamDiag cannot mask loc-lost/loc-stale alerts, and Topbar/SceneView gate on relocProgress.active.
test('#22 stale slamDiag relocalization progress expires and Topbar/SceneView honor active progress', () => {
  const staleState = {
    connected: true,
    lastTruthAt: 1000,
    authoritativeStateSeen: true,
    truthError: null,
    events: [],
    mode: { mode: 'nav', active_map: 'office' },
    session: { product: 'nav', mode: 'navigating', active_map: 'office' },
    slamDiag: {
      type: 'slam_diag',
      data: {
        _gateway_received_ts: 100,
        relocalization_progress: { active: true, phase: 'global_search', progress: 0.5, attempt: 1, elapsed_s: 3 },
      },
    },
    stateSnapshot: {
      ts: 112,
      localization: {
        state: 'lost',
        pose_fresh: false,
        diag_received_ts: 112,
        relocalization_progress: { active: false },
      },
    },
    stateSnapshotReceivedAt: 112_000,
  } as unknown as SSEState

  assert.equal(readRelocalizationProgress(staleState, 112), null)
  assert.deepEqual(deriveSystemAlerts(staleState, null, 112, 'zh').map(a => a.id), ['loc-stale'])

  const lostState = {
    ...staleState,
    stateSnapshot: {
      ts: 112,
      localization: {
        state: 'lost',
        pose_fresh: true,
        diag_received_ts: 112,
        relocalization_progress: { active: false },
      },
    },
  } as unknown as SSEState
  assert.equal(readRelocalizationProgress(lostState, 112), null)
  assert.deepEqual(deriveSystemAlerts(lostState, null, 112, 'zh').map(a => a.id), ['loc-lost'])

  // Frozen slamd where both slamDiag and snapshot diag_received_ts are >7s behind snapshot.ts also expires.
  const frozenSlam = {
    ...staleState,
    stateSnapshot: {
      ts: 112,
      localization: {
        state: 'lost',
        pose_fresh: false,
        diag_received_ts: 100,
        relocalization_progress: { active: true, phase: 'global_search', progress: 0.5, attempt: 1, elapsed_s: 3 },
      },
    },
  } as unknown as SSEState
  assert.equal(readRelocalizationProgress(frozenSlam, 112), null)

  // Fresh active relocalization during TRACKING/LOST still surfaces in Topbar and SceneView.
  const freshManual = {
    ...staleState,
    slamDiag: {
      type: 'slam_diag',
      data: {
        _gateway_received_ts: 112,
        relocalization_progress: { active: true, phase: 'icp_refine', progress: 0.8, attempt: 1, elapsed_s: 2 },
      },
    },
  } as unknown as SSEState
  assert.equal(readRelocalizationProgress(freshManual, 112)?.progress, 0.8)

  const topbar = readSrc('components/Topbar.tsx')
  const sceneView = readSrc('components/SceneView.tsx')
  assert.match(topbar, /localizationState === 'relocalizing' \|\| Boolean\(relocProgress\?\.active\)/)
  assert.match(sceneView, /locState === 'relocalizing' \|\| Boolean\(relocProgress\?\.active\)/)
})

// #23: HUD layout rules stack canvasOverlayTop below SystemAlertStrip and prevent 761-1199px collisions.
test('#23 HUD CSS prevents SystemAlertStrip, mode-switcher-bar, cameraPip, centerTelemetry, and bottomRightHud overlaps', () => {
  const sceneCss = readSrc('components/SceneView.module.css')

  // (a) .canvasOverlayTop shifts below SystemAlertStrip on desktop and <=1199px when alerts are present.
  assert.match(sceneCss, /:global\(body:has\(\[data-system-alerts='true'\]\)\)\s+\.canvasOverlayTop\s*\{\s*top:\s*124px;/)
  assert.match(sceneCss, /@media \(max-width: 1199px\)\s*\{[\s\S]*?:global\(body:has\(\[data-system-alerts='true'\]\)\)\s+\.canvasOverlayTop\s*\{\s*top:\s*158px;/)

  // (b) The status row moves below the mode selector when it wraps to the second row.
  assert.match(sceneCss, /@media \(max-width: 1199px\)\s*\{[\s\S]*?--scene-panel-top:\s*calc\(var\(--camera-empty-top\) \+ 96px[\s\S]*?\.cameraPip\s*\{\s*top:\s*calc\(var\(--camera-empty-top\) \+ 96px/)
  assert.match(readSrc('App.css'), /@media \(max-width: 959px\)\s*\{\s*\.mode-switcher-bar\s*\{\s*top:\s*66px;/)
  assert.match(sceneCss, /@media \(max-width: 959px\)\s*\{\s*\.sceneStatus\s*\{\s*top:\s*112px;/)

  // (c) At <=1199px, .bottomRightHud stays right-aligned below cameraPip and hides when drawer/sidePanel is open.
  assert.match(sceneCss, /@media \(max-width: 1199px\)\s*\{[\s\S]*?\.bottomRightHud\s*\{\s*top:\s*var\(--scene-panel-top\);\s*right:\s*var\(--scene-tools-inset\);/)
  assert.match(sceneCss, /@media \(max-width: 1199px\)\s*\{[\s\S]*?\.workspace:has\(> \.drawer\)[\s\S]*?\.bottomRightHud[\s\S]*?\.workspace:has\(> \.sidePanel\)[\s\S]*?\.bottomRightHud\s*\{\s*display:\s*none;/)
})

// Explore state ingests gateway snapshot.exploration and SSE exploration events, and clears on mode switch.
test('useSSE tracks exploration snapshot, SSE updates, and mode-switch reset', async () => {
  const httpState: StateResponse = {
    schema_version: 4,
    ts: 300,
    mode: { mode: 'teleop_avoid', active_map: null, updated_at: 3 },
    session: { active_map: null },
    localization: { state: 'tracking', pose_fresh: true },
  } as unknown as StateResponse

  const h = mountUseSSE(async () => httpState)
  try {
    h.socket.onopen?.()
    h.socket.emit({
      type: 'snapshot',
      data: {
        schema_version: 4,
        ts: 100,
        mode: { mode: 'explore', active_map: null, updated_at: 1 },
        session: { active_map: null },
        exploration: { active: true, state: 'exploring', route: 'free', run_id: 'run-1', map_id: null },
      },
    })
    assert.equal(h.state().exploring?.active, true)
    assert.equal(h.state().exploring?.state, 'exploring')
    assert.equal(h.state().exploring?.route, 'free')

    h.socket.emit({
      type: 'exploration',
      data: { active: false, state: 'completed', route: 'free', run_id: 'run-1' },
    })
    assert.equal(h.state().exploring?.active, false)
    assert.equal(h.state().exploring?.state, 'completed')

    await h.refresh()
    assert.equal(h.state().mode?.mode, 'teleop_avoid')
    assert.equal(h.state().exploring, null)
  } finally {
    h.cleanup()
  }
})
