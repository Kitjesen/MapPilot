import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'
import { createRequire } from 'node:module'
import { runInNewContext } from 'node:vm'
import test from 'node:test'
import * as THREE from 'three'
import ts from 'typescript'
import { teleopInputBlocked } from '../src/services/teleopControl.ts'
import { TeleopWsClient } from '../src/services/teleopWsClient.ts'
import { extractAgentRecipe } from '../src/services/agentRecipe.ts'
import { fetchMapPreview, MapPreviewError } from '../src/services/mapPreview.ts'
import { putNoGo, deleteNoGo } from '../src/services/noGo.ts'
import * as api from '../src/services/api.ts'
import { upsertLiveCloudLayer } from '../src/components/scene3d/layers/liveCloudLayer.ts'
import { createSavedMapLayer, updateSavedMapLayer } from '../src/components/scene3d/layers/savedMapLayer.ts'
import { TrajectoryRibbonPool } from '../src/components/scene3d/layers/trajectoryRibbon.ts'
import { removeFrom } from '../src/components/scene3d/sceneLayers.ts'
import * as decoder from '../src/workers/cloudDecoderCore.ts'
import * as heightColor from '../src/services/cloudHeightColor.ts'
import type { BinaryCloud } from '../src/hooks/useBinaryCloud.ts'
import type { NavigationStatusResponse, SSEState, StateResponse } from '../src/types/index.ts'
import type { ConversationSnapshot } from '../src/services/agentConversation.ts'
import * as truth from '../src/services/authoritativeTruth.ts'
import * as mapScene from '../src/services/mapSceneState.ts'
import * as telemetry from '../src/services/jointTelemetryStream.ts'
import * as motionTelemetry from '../src/services/motionTelemetryStream.ts'
import * as navigation from '../src/services/navigationStatus.ts'

const require = createRequire(import.meta.url)

function readSrc(relPath: string): string {
  return readFileSync(new URL(`../src/${relPath}`, import.meta.url), 'utf8')
}

function makeNav(overrides: Partial<NavigationStatusResponse> = {}): NavigationStatusResponse {
  return {
    schema_version: 3,
    ts: 100,
    task: { state: 'IDLE', task_id: null, reason: '' },
    goal_admission: { state: 'ACCEPTING', reason: '' },
    control: { authority: 'NONE', resume_required: false, reason: '' },
    motion: { permission: 'CLEAR', observation: 'QUIET', stop_confirmation: 'CONFIRMED', reason: '' },
    ...overrides,
  }
}

// Bug #11: all five omitted motion tools must be gated by MOTION_APPROVAL_TOOLS in both approval UIs.
test('gates all motion approval tools', () => {
  const requiredTools = [
    'navigate_to_object',
    'navigate_to_deg',
    'find_object',
    'resume_navigation',
    'set_navigation_speed',
  ]
  for (const file of ['components/AgentConversation.tsx', 'components/AgentRecipeOverlay.tsx']) {
    const src = readSrc(file)
    const block = src.match(/const MOTION_APPROVAL_TOOLS = new Set\(\[[\s\S]*?\]\)/)?.[0] ?? ''
    assert.ok(block, `missing MOTION_APPROVAL_TOOLS in ${file}`)
    for (const tool of requiredTools) {
      assert.match(block, new RegExp(`'${tool}'`), `${file} missing ${tool}`)
    }
  }
})

// Bug #26: nav/explore allows teleop takeover & M escape across autonomy/localization/obstacle holds while blocking hard safety holds.
test('allows non-hard-safety teleop holds', () => {
  const softHolds = [
    'localization_unhealthy',
    'localization_not_tracking',
    'tf_missing',
    'turn_blocked',
    'odometry_stale',
    'input_gate_blocked',
    'obstacle_blocked',
  ]
  for (const product of ['nav', 'explore'] as const) {
    for (const reason of softHolds) {
      const preTakeover = makeNav({
        control: { authority: 'AUTONOMY', resume_required: false, reason },
        motion: { permission: 'HELD', observation: 'QUIET', stop_confirmation: 'NOT_REQUESTED', reason },
      })
      assert.equal(teleopInputBlocked(product, preTakeover), false, `${product} pre-takeover ${reason}`)

      const midTakeover = makeNav({
        control: { authority: 'OPERATOR', resume_required: true, reason },
        motion: { permission: 'HELD', observation: 'MOVING', stop_confirmation: 'NOT_REQUESTED', reason },
      })
      assert.equal(teleopInputBlocked(product, midTakeover), false, `${product} mid-takeover ${reason}`)
    }

    for (const hardReason of ['geofence:zone_a', 'estop_latched', 'native_control_loop_unhealthy', 'driver_not_ready']) {
      const hardHold = makeNav({
        control: { authority: 'OPERATOR', resume_required: true, reason: 'operator_takeover' },
        motion: { permission: 'HELD', observation: 'QUIET', stop_confirmation: 'CONFIRMED', reason: hardReason },
      })
      assert.equal(teleopInputBlocked(product, hardHold), true, `${product} hard hold ${hardReason}`)
    }
  }
})

// Bug #39: late socket.onerror on a retired socket must not emit error state or rejection acks.
test('ignores stale teleop socket error', () => {
  type FakeWs = {
    readyState: number
    onopen: ((event: Event) => void) | null
    onmessage: ((event: MessageEvent) => void) | null
    onclose: ((event: CloseEvent) => void) | null
    onerror: ((event: Event) => void) | null
    send: (data: string) => void
    close: () => void
  }
  const sockets: FakeWs[] = []
  const states: string[] = []
  const acks: Array<{ error?: string }> = []
  const client = new TeleopWsClient({
    url: '/ws/teleop',
    reconnectDelayMs: 60_000,
    onState: s => states.push(s),
    onAck: a => acks.push(a),
    socketFactory: () => {
      const ws: FakeWs = {
        readyState: 1,
        onopen: null,
        onmessage: null,
        onclose: null,
        onerror: null,
        send() {},
        close() { this.readyState = 3 },
      }
      sockets.push(ws)
      return ws
    },
  })
  client.connect()
  const first = sockets[0]
  first.onopen?.({ type: 'open' } as Event)
  client.disconnect()
  const statesAfterDisconnect = states.length
  const acksAfterDisconnect = acks.length
  first.onerror?.({ type: 'error' } as Event)
  assert.equal(states.length, statesAfterDisconnect)
  assert.equal(acks.length, acksAfterDisconnect)
})

// Bug #48: putNoGo and deleteNoGo invalidate api.ts mapList coalesce cache so follow-up fetchMaps sees the new epoch.
test('invalidates mapList on no-go writes', async () => {
  const originalFetch = globalThis.fetch
  let listCalls = 0
  let currentEpoch = 1
  globalThis.fetch = (async (input: RequestInfo | URL, init?: RequestInit) => {
    const url = typeof input === 'string' ? input : input.toString()
    if (url.includes('/no_go')) {
      currentEpoch += 1
      return new Response(JSON.stringify({ success: true, content_epoch: currentEpoch }), {
        status: 200,
        headers: { 'Content-Type': 'application/json' },
      })
    }
    if (url.includes('/maps')) {
      listCalls += 1
      return new Response(JSON.stringify({
        schema_version: 1,
        maps: [{ name: 'site', content_epoch: currentEpoch, has_pcd: true, can_activate: true, is_active: true }],
        count: 1,
        active: 'site',
        map_dir: '/maps',
        ts: Date.now() / 1000,
      }), { status: 200, headers: { 'Content-Type': 'application/json' } })
    }
    throw new Error(`Unexpected fetch ${url} ${init?.method ?? 'GET'}`)
  }) as typeof fetch

  try {
    api.invalidateCoalesced('mapList')
    const before = await api.fetchMaps()
    assert.equal(before[0].content_epoch, 1)
    assert.equal(listCalls, 1)

    await putNoGo('site', 1, { id: 'ng-1', min: [0, 0, 0], max: [1, 1, 1] })
    const afterPut = await api.fetchMaps()
    assert.equal(listCalls, 2)
    assert.equal(afterPut[0].content_epoch, 2)

    await deleteNoGo('site', 2, 'ng-1')
    const afterDelete = await api.fetchMaps()
    assert.equal(listCalls, 3)
    assert.equal(afterDelete[0].content_epoch, 3)
  } finally {
    api.invalidateCoalesced('mapList')
    globalThis.fetch = originalFetch
  }
})

// Bug #53 and #57: globalRelocalize uses 95s timeout and validateMapPlan omits forbidden client_id.
test('checks relocalize timeout and plan body', async () => {
  const apiSrc = readSrc('services/api.ts')
  assert.match(apiSrc, /const GLOBAL_RELOCALIZE_TIMEOUT_MS = 95_000/)
  assert.match(apiSrc, /export async function globalRelocalize[\s\S]*?AbortSignal\.timeout\(GLOBAL_RELOCALIZE_TIMEOUT_MS\)/)

  const originalFetch = globalThis.fetch
  let capturedBody: Record<string, unknown> | null = null
  globalThis.fetch = (async (_input: RequestInfo | URL, init?: RequestInit) => {
    capturedBody = JSON.parse(String(init?.body ?? '{}')) as Record<string, unknown>
    return new Response(JSON.stringify({ ok: true, feasible: true }), {
      status: 200,
      headers: { 'Content-Type': 'application/json' },
    })
  }) as typeof fetch
  try {
    await api.validateMapPlan('site', 1.5, 2.5, 0.2)
    assert.deepEqual(capturedBody, { x: 1.5, y: 2.5, z: 0.2 })
    assert.equal('client_id' in (capturedBody ?? {}), false)
  } finally {
    globalThis.fetch = originalFetch
  }
})

// Bug #54: extractAgentRecipe matches pending approvals by tool_call_id instead of attaching to an earlier failed call.
test('matches approvals by tool_call_id', () => {
  const snapshot: ConversationSnapshot = {
    conversation_id: 'c1',
    turns: [{ turn_id: 't1', state: 'running', text: '去目标点' }],
    messages: [
      { id: 'u1', turn_id: 't1', seq: 1, role: 'user', text: '去目标点' },
      {
        id: 'm1',
        turn_id: 't1',
        seq: 2,
        role: 'tool',
        kind: 'navigate_to',
        text: JSON.stringify({ ok: false, error: 'invalid_coords' }),
        metadata: { tool_call_id: 'call_1', status: 'failed', arguments: { x: 0, y: 0 } },
      },
      {
        id: 'm2',
        turn_id: 't1',
        seq: 3,
        role: 'tool',
        kind: 'navigate_to',
        text: '{}',
        metadata: { tool_call_id: 'call_2', status: 'running', arguments: { x: 4, y: 5 } },
      },
    ],
    approvals: [
      {
        approval_id: 'approval-random-uuid',
        turn_id: 't1',
        tool_call_id: 'call_2',
        tool_name: 'navigate_to',
        arguments: { x: 4, y: 5 },
        state: 'pending',
      } as ConversationSnapshot['approvals'] extends Array<infer T> ? T & { tool_call_id: string } : never,
    ],
  }
  const recipe = extractAgentRecipe(snapshot, 'zh')
  assert.ok(recipe)
  assert.equal(recipe.steps.length, 2)
  assert.equal(recipe.steps[0].state, 'failed')
  assert.equal(recipe.steps[0].approval, undefined)
  assert.equal(recipe.steps[1].state, 'awaiting')
  assert.equal(recipe.steps[1].approval?.approval_id, 'approval-random-uuid')
  assert.equal(recipe.steps[1].point?.x, 4)
})

// Bug #27: useSSE hydrates mode from SSE snapshot and /api/v1/state, and useModeControl recovers on SSE reconnect.
test('hydrates mode and recovers on reconnect', async () => {
  const sseCode = ts.transpileModule(readSrc('hooks/useSSE.ts'), {
    compilerOptions: { module: ts.ModuleKind.CommonJS, target: ts.ScriptTarget.ES2022 },
  }).outputText
  let cursor = 0
  const slots: Array<{ value?: unknown; deps?: unknown[]; cleanup?: () => void }> = []
  let effects: Array<() => void> = []
  const sockets: Array<{ onopen: (() => void) | null; onmessage: ((e: { data: string }) => void) | null; close: () => void }> = []
  class FakeSource {
    onopen: (() => void) | null = null
    onmessage: ((e: { data: string }) => void) | null = null
    onerror: (() => void) | null = null
    constructor() { sockets.push(this) }
    close() {}
  }
  const sseExports: Partial<typeof import('../src/hooks/useSSE.ts')> = {}
  runInNewContext(sseCode, {
    exports: sseExports,
    require: (name: string) => {
      if (name === 'react') return {
        useState(initial: unknown) {
          const slot = cursor++
          slots[slot] ??= { value: typeof initial === 'function' ? initial() : initial }
          return [slots[slot].value, (u: unknown) => { slots[slot].value = typeof u === 'function' ? u(slots[slot].value) : u }]
        },
        useRef(value: unknown) { const slot = cursor++; slots[slot] ??= { value: { current: value } }; return slots[slot].value },
        useCallback(cb: unknown, deps: unknown[]) {
          const slot = cursor++
          const prev = slots[slot]
          if (!prev?.deps || deps.some((v, i) => !Object.is(v, prev.deps?.[i]))) slots[slot] = { value: cb, deps }
          return slots[slot].value
        },
        useEffect(fn: () => void | (() => void), deps: unknown[]) {
          const slot = cursor++
          const prev = slots[slot]
          if (!prev?.deps || deps.some((v, i) => !Object.is(v, prev.deps?.[i]))) {
            effects.push(() => { prev?.cleanup?.(); slots[slot] = { deps, cleanup: fn() || undefined } })
          }
        },
      }
      if (name.endsWith('/api')) return {
        fetchState: async () => ({ schema_version: 4, ts: 200, mode: { mode: 'nav', active_map: 'site_a', teleop_avoid: true, updated_at: 200 } }),
        fetchPath: async () => null,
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
    Date: { now: () => 1_000_000 },
    performance: { now: () => 1_000_000 },
    Error,
    setTimeout: () => 1,
    clearTimeout: () => {},
    setInterval: () => 1,
    clearInterval: () => {},
  })
  const renderSSE = () => {
    cursor = 0
    effects = []
    const res = sseExports.useSSE!('/api/v1/events', true)
    effects.forEach(fn => fn())
    return res
  }
  renderSSE()
  sockets[0].onopen?.()
  sockets[0].onmessage?.({
    data: JSON.stringify({
      type: 'snapshot',
      data: { schema_version: 4, ts: 150, mode: { mode: 'map', active_map: null, teleop_avoid: true, updated_at: 150 } } as unknown as StateResponse,
    }),
  })
  assert.equal(renderSSE().mode?.mode, 'map')
  await renderSSE().refresh()
  assert.equal(renderSSE().mode?.mode, 'nav')
  assert.equal(renderSSE().mode?.active_map, 'site_a')

  // Verify useModeControl recovers after initial offline failure when sseConnected turns true.
  const modeCode = ts.transpileModule(readSrc('hooks/useModeControl.ts'), {
    compilerOptions: { module: ts.ModuleKind.CommonJS, target: ts.ScriptTarget.ES2022 },
  }).outputText
  let modeCursor = 0
  const modeSlots: Array<{ value?: unknown; deps?: unknown[]; cleanup?: () => void }> = []
  let modeEffects: Array<() => void> = []
  let fetchCount = 0
  const modeExports: Partial<typeof import('../src/hooks/useModeControl.ts')> = {}
  runInNewContext(modeCode, {
    exports: modeExports,
    require: (name: string) => {
      if (name === 'react') return {
        useState(initial: unknown) {
          const slot = modeCursor++
          modeSlots[slot] ??= { value: typeof initial === 'function' ? initial() : initial }
          return [modeSlots[slot].value, (u: unknown) => { modeSlots[slot].value = typeof u === 'function' ? u(modeSlots[slot].value) : u }]
        },
        useRef(value: unknown) { const slot = modeCursor++; modeSlots[slot] ??= { value: { current: value } }; return modeSlots[slot].value },
        useCallback(cb: unknown, deps: unknown[]) {
          const slot = modeCursor++
          const prev = modeSlots[slot]
          if (!prev?.deps || deps.some((v, i) => !Object.is(v, prev.deps?.[i]))) modeSlots[slot] = { value: cb, deps }
          return modeSlots[slot].value
        },
        useEffect(fn: () => void | (() => void), deps: unknown[]) {
          const slot = modeCursor++
          const prev = modeSlots[slot]
          if (!prev?.deps || deps.some((v, i) => !Object.is(v, prev.deps?.[i]))) {
            modeEffects.push(() => { prev?.cleanup?.(); modeSlots[slot] = { deps, cleanup: fn() || undefined } })
          }
        },
      }
      if (name.endsWith('/modeControl.ts')) return {
        fetchModeStatus: async () => {
          fetchCount += 1
          if (fetchCount === 1) throw new Error('offline')
          return { mode: 'nav', active_map: 'site_a', teleop_avoid: true, available: true, switching: false, updated_at: 200 }
        },
        formatModeControlError: (_c: unknown, m: string) => m,
        submitModeStop: async () => null,
        submitModeSwitch: async () => null,
        ModeControlError: class extends Error {},
      }
      if (name.endsWith('/observationMode.ts')) return { isObservationMode: () => false }
      throw new Error(name)
    },
  })
  const onModeChanged = () => {}
  const renderMode = (connected: boolean) => {
    modeCursor = 0
    modeEffects = []
    const res = modeExports.useModeControl!(null, onModeChanged, connected)
    modeEffects.forEach(fn => fn())
    return res
  }
  renderMode(false)
  await new Promise(resolve => setImmediate(resolve))
  assert.equal(renderMode(false).available, false)
  assert.equal(renderMode(false).error, '模式服务未连接')

  renderMode(true)
  await new Promise(resolve => setImmediate(resolve))
  const recovered = renderMode(true)
  assert.equal(fetchCount, 2)
  assert.equal(recovered.available, true)
  assert.equal(recovered.mode, 'nav')
  assert.equal(recovered.error, '')
})

// Bug #35: HTTP fallback cloud stays visible across 3s WS reconnect attempts and does not drop in-flight HTTP responses.
test('keeps HTTP cloud during WS reconnect', async () => {
  const code = ts.transpileModule(readSrc('hooks/useBinaryCloud.ts'), {
    compilerOptions: { module: ts.ModuleKind.CommonJS, target: ts.ScriptTarget.ES2022, esModuleInterop: true },
  }).outputText
  let state!: BinaryCloud
  let cleanup: () => void = () => {}
  let now = 10_000
  let nextTimer = 1
  let httpFetches = 0
  let resolveSlowHttp: ((res: unknown) => void) | null = null
  const timers = new Map<number, { at: number; fn: () => void }>()
  const sockets: Array<{ readyState: number; onopen: (() => void) | null; onclose: (() => void) | null; onerror: (() => void) | null; close: () => void }> = []
  class FakeSocket {
    static OPEN = 1
    static CLOSING = 2
    readyState = 0
    onopen: (() => void) | null = null
    onclose: (() => void) | null = null
    onmessage: ((e: { data: unknown }) => void) | null = null
    onerror: (() => void) | null = null
    constructor() { sockets.push(this) }
    close() { this.readyState = 3; this.onclose?.() }
  }
  class FakeWorker {
    onmessage: ((e: { data: unknown }) => void) | null = null
    onerror: ((e: unknown) => void) | null = null
    postMessage() {}
    terminate() {}
  }
  const exports: Partial<typeof import('../src/hooks/useBinaryCloud.ts')> = {}
  runInNewContext(code, {
    exports,
    require: (name: string) => {
      if (name === 'react') return {
        useState: (value: BinaryCloud) => {
          state = value
          return [state, (u: BinaryCloud | ((p: BinaryCloud) => BinaryCloud)) => { state = typeof u === 'function' ? u(state) : u }]
        },
        useRef: (current: unknown) => ({ current }),
        useEffect: (effect: () => () => void) => { cleanup = effect() },
      }
      if (name.includes('?worker')) return FakeWorker
      if (name.includes('cloudDecoderCore')) return decoder
      if (name.includes('cloudHeightColor')) return heightColor
      throw new Error(name)
    },
    window: { location: { protocol: 'http:', host: 'robot' }, addEventListener() {}, removeEventListener() {} },
    WebSocket: FakeSocket,
    Date: { now: () => now },
    setTimeout: (fn: () => void, delay: number) => { const id = nextTimer++; timers.set(id, { at: now + delay, fn }); return id },
    clearTimeout: (id: number) => timers.delete(id),
    fetch: () => {
      httpFetches += 1
      if (httpFetches === 1) {
        return new Promise(resolve => { resolveSlowHttp = resolve })
      }
      return Promise.resolve({ status: 304, ok: false, headers: { get: () => null } })
    },
    Float32Array, ArrayBuffer, AbortController, Error, console,
  })
  exports.useBinaryCloud!('/ws/cloud', '/api/v1/map/points', 4)
  const advance = (ms: number) => {
    const end = now + ms
    while (true) {
      const due = [...timers].filter(([, t]) => t.at <= end).sort((a, b) => a[1].at - b[1].at)[0]
      if (!due) break
      now = due[1].at
      timers.delete(due[0])
      due[1].fn()
    }
    now = end
  }
  // Initial WS fails -> enters HTTP fallback and starts fetch #1.
  sockets[0].close()
  assert.equal(httpFetches, 1)

  // Background WS reconnect fires at 3s while HTTP fetch #1 is still in flight.
  advance(3000)
  assert.equal(sockets.length, 2)

  // In-flight HTTP fetch #1 resolves AFTER WS generation advanced -> must NOT be dropped.
  resolveSlowHttp!({
    status: 200,
    ok: true,
    headers: { get: (k: string) => k === 'etag' ? '"v1"' : 'application/json' },
    json: async () => ({
      points: [[1, 2, 3], [4, 5, 6]],
      count: 2,
      layout: 'xyz_rows',
      frame_id: 'map',
      epoch: 1,
      sequence: 1,
      stamp_s: 10,
      stream_kind: 'map',
    }),
  })
  await new Promise(resolve => setImmediate(resolve))
  assert.equal(state.count, 2)
  assert.equal(state.transport, 'http')
  assert.equal(state.connected, true)

  // Background WS attempt #2 closes and #3 starts 3s later -> HTTP cloud must NOT wipe to 0.
  sockets[1].close()
  assert.equal(state.count, 2)
  advance(3000)
  assert.equal(sockets.length, 3)
  assert.equal(state.count, 2, 'background WS reconnect must keep HTTP cloud visible')
  cleanup()
})

// Bug #36: liveCloudLayer, savedMapLayer, and TrajectoryRibbonPool swap BufferGeometry and dispose old VBOs on resize/replace.
test('disposes old BufferGeometry on resize', () => {
  const scene = new THREE.Scene()
  const cloud1: BinaryCloud = {
    positions: new Float32Array([0, 0, 0, 1, 0, 0]),
    colors: new Float32Array([1, 1, 1, 1, 1, 1]),
    count: 2,
    seq: 1,
    protocolVersion: 2,
    frameId: 'map',
    epoch: 1,
    stampS: 1,
    sequence: 1,
    streamKind: 'map',
    connected: true,
    transport: 'ws',
    lastFrameAt: 1,
    error: null,
  }
  const pts = upsertLiveCloudLayer(scene, null, cloud1, 0.2)!
  let liveDisposed = 0
  const firstLiveGeo = pts.geometry
  const origLiveDispose = firstLiveGeo.dispose.bind(firstLiveGeo)
  firstLiveGeo.dispose = () => { liveDisposed += 1; origLiveDispose() }

  // Growing beyond initial 2-vertex buffer must swap geometry and dispose the old one.
  const bigPositions = new Float32Array(30)
  const bigColors = new Float32Array(30)
  upsertLiveCloudLayer(scene, pts, { ...cloud1, positions: bigPositions, colors: bigColors, count: 10, seq: 2 }, 0.2)
  assert.equal(liveDisposed, 1)
  assert.notEqual(pts.geometry, firstLiveGeo)

  // Updating within the grown capacity reuses the existing geometry in place without reallocating.
  const grownGeo = pts.geometry
  upsertLiveCloudLayer(scene, pts, { ...cloud1, positions: new Float32Array(18), colors: new Float32Array(18), count: 6, seq: 3 }, 0.2)
  assert.equal(pts.geometry, grownGeo)

  // Switching to no vertex colors swaps geometry and disposes the old one instead of calling deleteAttribute in place.
  let grownDisposed = 0
  const origGrownDispose = grownGeo.dispose.bind(grownGeo)
  grownGeo.dispose = () => { grownDisposed += 1; origGrownDispose() }
  upsertLiveCloudLayer(scene, pts, { ...cloud1, positions: new Float32Array(18), colors: new Float32Array(0), count: 6, seq: 4 }, 0.2, { vertexColors: false })
  assert.equal(grownDisposed, 1)
  assert.notEqual(pts.geometry, grownGeo)

  // Saved map update swaps BufferGeometry and disposes the old one.
  const saved = createSavedMapLayer(new Float32Array([0, 0, 0, 1, 1, 1]), -10, 10)!
  const firstSavedGeo = saved.geometry
  let savedDisposed = 0
  const origSavedDispose = firstSavedGeo.dispose.bind(firstSavedGeo)
  firstSavedGeo.dispose = () => { savedDisposed += 1; origSavedDispose() }
  assert.equal(updateSavedMapLayer(saved, new Float32Array([0, 0, 0, 2, 2, 2, 3, 3, 3]), -10, 10), true)
  assert.equal(savedDisposed, 1)
  assert.notEqual(saved.geometry, firstSavedGeo)

  // TrajectoryRibbonPool resize swaps mesh.geometry and disposes the old geometry.
  const ribbon = new TrajectoryRibbonPool('global', 32)
  const firstRibbonGeo = ribbon.mesh.geometry
  let ribbonDisposed = 0
  const origRibbonDispose = firstRibbonGeo.dispose.bind(firstRibbonGeo)
  firstRibbonGeo.dispose = () => { ribbonDisposed += 1; origRibbonDispose() }
  const longPath = Array.from({ length: 120 }, (_, i) => ({ x: i * 0.4, y: Math.sin(i * 0.2), z: 0 }))
  assert.equal(ribbon.update(longPath, true), true)
  assert.equal(ribbonDisposed, 1)
  assert.notEqual(ribbon.mesh.geometry, firstRibbonGeo)
  ribbon.dispose()
})

// Bug #37: removeFrom disposes material.map textures and Scene3D disposes stale glTF/splat assets before !visible return.
test('disposes textures and hidden stale assets', () => {
  const scene = new THREE.Scene()
  const tex = new THREE.DataTexture(new Uint8Array([255, 0, 0, 255]), 1, 1)
  let texDisposed = 0
  const origTexDispose = tex.dispose.bind(tex)
  tex.dispose = () => { texDisposed += 1; origTexDispose() }
  const mesh = new THREE.Mesh(new THREE.PlaneGeometry(1, 1), new THREE.MeshBasicMaterial({ map: tex }))
  scene.add(mesh)
  removeFrom(scene, mesh)
  assert.equal(texDisposed, 1)

  const scene3dSrc = readSrc('components/Scene3D.tsx')
  assert.match(scene3dSrc, /disposeGroupedMesh\(scene, mappingObservationRef\.current\)/)
  assert.match(scene3dSrc, /disposeGroupedMesh\(scene, nativeTraversabilityMeshRef\.current\)/)
  assert.match(scene3dSrc, /sgTexturesRef\.current\.forEach\(t => t\.dispose\(\)\)/)
  assert.match(scene3dSrc, /if \(structuralMeshRef\.current\) \{\s*structuralMeshRef\.current\.dispose\(scene\)\s*structuralMeshRef\.current = null[\s\S]*?\}\s*if \(!visible\) return/)
  assert.match(scene3dSrc, /if \(splatLayerRef\.current\) \{\s*splatLayerRef\.current\.dispose\(scene\)\s*splatLayerRef\.current = null[\s\S]*?\}\s*if \(!visible\) return/)
})

// Bug #38: fetchMapPreview classifies epoch_mismatch and HTTP status, and SceneView stops retry loops & chunk focus aborts.
test('classifies map preview errors cleanly', async () => {
  const originalFetch = globalThis.fetch
  globalThis.fetch = (async () => new Response(new ArrayBuffer(8), {
    status: 200,
    headers: {
      'X-Lingtu-Map-Id': 'site',
      'X-Lingtu-Content-Epoch': '5',
      'X-Lingtu-Frame-Id': 'map',
    },
  })) as typeof fetch
  try {
    await assert.rejects(
      fetchMapPreview('site', 4),
      (err: unknown) => err instanceof MapPreviewError && err.code === 'epoch_mismatch',
    )
    globalThis.fetch = (async () => new Response('missing', { status: 404 })) as typeof fetch
    await assert.rejects(
      fetchMapPreview('site', 5),
      (err: unknown) => err instanceof MapPreviewError && err.code === 'http_error' && err.status === 404,
    )
  } finally {
    globalThis.fetch = originalFetch
  }

  const sceneViewSrc = readSrc('components/SceneView.tsx')
  assert.match(sceneViewSrc, /savedMapCloud\?\.chunked !== true/)
  assert.match(sceneViewSrc, /error instanceof MapPreviewError && error\.code === 'epoch_mismatch'/)
  assert.match(sceneViewSrc, /api\.invalidateCoalesced\('mapList'\)/)
  assert.match(sceneViewSrc, /error\.status >= 400[\s\S]*?error\.status < 500/)
})

// Bug #40: CameraPip forwards WebRTC lastFrameAt and resets hasFrame on unmount.
test('forwards WebRTC timestamp and resets pip', () => {
  const pipSrc = readSrc('components/scene/CameraPip.tsx')
  assert.match(pipSrc, /useWebRTCCamera \? cameraVideoFrame\.lastFrameAt : lastFrameAt/)
  assert.match(pipSrc, /useEffect\(\(\) => \(\) => \{\s*onStateChange\(\{ hasFrame: false, lastFrameAt: null \}\)\s*\}, \[onStateChange\]\)/)
})

// Bug #12 & #34: useAgentConversation guards Bot switch during send/upload and cancels queued turns & approvals on E-stop.
test('guards bot switch and estop cancels all', async () => {
  const hookCode = ts.transpileModule(readSrc('hooks/useAgentConversation.ts'), {
    compilerOptions: { module: ts.ModuleKind.CommonJS, target: ts.ScriptTarget.ES2022 },
  }).outputText
  const storage = new Map<string, string>()
  const localStorageMock = {
    getItem: (k: string) => storage.get(k) ?? null,
    setItem: (k: string, v: string) => { storage.set(k, v) },
    removeItem: (k: string) => { storage.delete(k) },
  }
  storage.set('lingtu.agent.conversation:http://localhost', JSON.stringify({
    conversation_id: 'conv-a',
    draft: 'bot A draft',
    replyTo: '',
    replyQuote: '',
    pending: null,
    model: 'm1',
    reasoning: 'default',
    permissionMode: 'default',
    attachments: [],
    includeMapContext: true,
    includeSelection: true,
    workspaceId: '',
  }))
  storage.set('lingtu.agent.conversation:http://localhost:bot-b', JSON.stringify({
    conversation_id: 'conv-b',
    draft: 'bot B precious draft',
    replyTo: '',
    replyQuote: '',
    pending: null,
    model: 'm1',
    reasoning: 'default',
    permissionMode: 'default',
    attachments: [],
    includeMapContext: true,
    includeSelection: true,
    workspaceId: '',
  }))

  let resolveSend!: (turn: unknown) => void
  let resolveUpload!: (att: unknown) => void
  let estopClearedOnServer = false
  const deletedQueued: string[] = []
  const cancelledRunning: string[] = []
  let cursor = 0
  const slots: Array<{ value?: unknown; deps?: unknown[]; cleanup?: () => void }> = []
  let effects: Array<() => void> = []
  const hookExports: Partial<typeof import('../src/hooks/useAgentConversation.ts')> = {}
  runInNewContext(hookCode, {
    exports: hookExports,
    location: { origin: 'http://localhost' },
    localStorage: localStorageMock,
    require: (name: string) => {
      if (name === 'react') return {
        useState(initial: unknown) {
          const slot = cursor++
          slots[slot] ??= { value: typeof initial === 'function' ? initial() : initial }
          return [slots[slot].value, (u: unknown) => { slots[slot].value = typeof u === 'function' ? u(slots[slot].value) : u }]
        },
        useRef(value: unknown) { const slot = cursor++; slots[slot] ??= { value: { current: value } }; return slots[slot].value },
        useMemo(fn: () => unknown) { const slot = cursor++; slots[slot] = { value: fn() }; return slots[slot].value },
        useCallback(cb: unknown, deps: unknown[]) {
          const slot = cursor++
          const prev = slots[slot]
          if (!prev?.deps || deps.some((v, i) => !Object.is(v, prev.deps?.[i]))) slots[slot] = { value: cb, deps }
          return slots[slot].value
        },
        useEffect(fn: () => void | (() => void), deps: unknown[]) {
          const slot = cursor++
          const prev = slots[slot]
          if (!prev?.deps || deps.some((v, i) => !Object.is(v, prev.deps?.[i]))) {
            effects.push(() => { prev?.cleanup?.(); slots[slot] = { deps, cleanup: fn() || undefined } })
          }
        },
      }
      if (name.endsWith('/useMapSettings.ts')) return { useMapSettings: () => null }
      if (name.endsWith('/api')) return { makeRequestId: (p: string) => `${p}-1` }
      if (name.endsWith('/botProfile.ts')) return { readBotProfile: () => ({ id: 'lingtu-default' }), botPersona: () => '' }
      if (name.endsWith('/agentConversation')) return {
        ConversationError: class extends Error { status = 400 },
        fetchConversationOptions: async () => ({
          available: true,
          provider: 'openai',
          default_model: 'm1',
          default_reasoning: 'default',
          default_permission_mode: 'default',
          permission_modes: ['read_only', 'default', 'full_access'],
          models: [{ id: 'm1', label: 'M1', reasoning: [{ id: 'default', label: '默认' }], image_input: true }],
          attachments: { accept: '.txt', max_files: 4, max_file_bytes: 1000 },
        }),
        fetchConversation: async (id: string) => ({
          conversation_id: id,
          messages: [],
          turns: id === 'conv-b'
            ? [
              { turn_id: 'run-1', state: estopClearedOnServer ? 'cancelled' : 'running' },
              { turn_id: 'q-2', state: estopClearedOnServer ? 'cancelled' : 'queued' },
            ]
            : [],
          approvals: id === 'conv-b'
            ? [{ approval_id: 'ap-1', turn_id: 'run-1', tool_name: 'navigate_to', arguments: {}, state: estopClearedOnServer ? 'cancelled' : 'pending' }]
            : [],
          active_run: id === 'conv-b' && !estopClearedOnServer ? { run_id: 'r1', instruction: 'go' } : null,
        }),
        createConversation: async () => 'conv-new',
        sendConversationMessage: () => new Promise(resolve => { resolveSend = resolve }),
        uploadConversationAttachment: () => new Promise(resolve => { resolveUpload = resolve }),
        cancelConversationTurn: async (_id: string, tid: string) => {
          estopClearedOnServer = true
          cancelledRunning.push(tid)
          return { turn_id: tid, state: 'cancelled' }
        },
        editQueuedMessage: async (_id: string, tid: string) => { deletedQueued.push(tid) },
        promoteQueuedMessage: async () => {},
        resolveConversationApproval: async () => ({}),
        listConversations: async () => [],
        searchConversations: async () => [],
        updateConversation: async () => ({}),
        createConversationShare: async () => ({}),
        deleteConversationShare: async () => {},
        forkConversation: async () => ({}),
        isConversationAttachment: () => true,
        isConversationPermission: (v: string) => ['read_only', 'default', 'full_access'].includes(v),
        parseConversationApprovalEvent: () => null,
        parseConversationMessageEvent: () => null,
        parseConversationTurnEvent: () => null,
        mergeConversationMessages: (_a: unknown[], b: unknown[]) => b,
      }
      throw new Error(name)
    },
  })

  const render = (botId: string) => {
    cursor = 0
    effects = []
    const res = hookExports.useAgentConversation!(undefined, true, null, botId, null, true)
    effects.forEach(fn => fn())
    return res
  }
  render('lingtu-default')
  await new Promise(resolve => setImmediate(resolve))

  // Start send on Bot A, then switch to Bot B before it resolves.
  const sendPromise = render('lingtu-default').send()
  await new Promise(resolve => setImmediate(resolve))
  render('bot-b')
  await new Promise(resolve => setImmediate(resolve))
  resolveSend({ turn_id: 'turn-a-1', state: 'running' })
  await sendPromise

  const botBState = render('bot-b')
  assert.equal(botBState.draft, 'bot B precious draft', 'Bot B draft must not be wiped by Bot A send')
  assert.equal(botBState.snapshot?.turns.some(t => t.turn_id === 'turn-a-1'), false, 'Bot A turn must not leak into Bot B')
  const botAStored = JSON.parse(storage.get('lingtu.agent.conversation:http://localhost') ?? '{}')
  assert.equal(botAStored.pending, null, 'Bot A storage pending must clear once accepted')

  // Start attachment upload on Bot B, switch back to Bot A before upload resolves.
  const uploadPromise = render('bot-b').addAttachments([{ name: 'a.txt', size: 10, type: 'text/plain' } as File])
  await new Promise(resolve => setImmediate(resolve))
  render('lingtu-default')
  await new Promise(resolve => setImmediate(resolve))
  resolveUpload({ id: 'att-b', name: 'a.txt', mime_type: 'text/plain', size: 10 })
  await uploadPromise
  assert.equal(render('lingtu-default').attachments.length, 0, 'Bot B attachment must not leak into Bot A')

  // Switch to Bot B (running + queued turns + pending approval) and invoke cancelForEstop.
  render('bot-b')
  await new Promise(resolve => setImmediate(resolve))
  await render('bot-b').cancelForEstop(true)
  assert.deepEqual(deletedQueued, ['q-2'])
  assert.deepEqual(cancelledRunning, ['run-1'])
  const afterEstop = render('bot-b')
  assert.equal(afterEstop.snapshot?.turns.every(t => t.state === 'cancelled'), true)
  assert.equal(afterEstop.snapshot?.approvals?.every(a => a.state === 'cancelled'), true)
  assert.equal(afterEstop.snapshot?.active_run, null)

  // Verify AgentConversation disables botSwitcher while in flight and App.tsx calls cancelForEstop.
  const convSrc = readSrc('components/AgentConversation.tsx')
  assert.match(convSrc, /const botSwitchDisabled = Boolean\(/)
  assert.match(convSrc, /aria-disabled=\{botSwitchDisabled \|\| undefined\}/)
  const appSrc = readSrc('App.tsx')
  assert.match(appSrc, /cancelAgentForEstop\(true\)/)
  assert.match(appSrc, /cancelAgentForEstop\(false\)/)
})

// Bug #56: switching conversations or prepending history must not fire historical monitor/map-edit side effects.
test('reseeds tool side-effect trackers', () => {
  const convSrc = readSrc('components/AgentConversation.tsx')
  assert.match(convSrc, /monitorSeen\.current\.convId !== convId/)
  assert.match(convSrc, /if \(prevMinSeq > 0 && message\.seq < prevMinSeq\) continue/)
  assert.match(convSrc, /seenToolResults\.current\.convId !== convId/)
})

// Bug #59: LocalizationCard FusionPanel reads sseState.gnssFusion directly instead of searching 100-event ring buffer.
test('reads gnssFusion directly in FusionPanel', () => {
  const locRequire = createRequire(new URL('../src/components/LocalizationCard.tsx', import.meta.url))
  const locCode = ts.transpileModule(readSrc('components/LocalizationCard.tsx'), {
    compilerOptions: { module: ts.ModuleKind.CommonJS, target: ts.ScriptTarget.ES2022, jsx: ts.JsxEmit.ReactJSX },
  }).outputText
  const locExports: Record<string, unknown> = {}
  runInNewContext(locCode, {
    exports: locExports,
    require: (name: string) => {
      if (name === 'react') return require('react')
      if (name === 'react/jsx-runtime') return require('react/jsx-runtime')
      if (name.endsWith('.css')) return { default: new Proxy({}, { get: (_t, k) => String(k) }) }
      if (name.endsWith('/api')) return { fetchGeographyLocation: async () => null }
      if (name.endsWith('/navigationStatus')) return { liveNavigationStatus: () => null }
      if (name.endsWith('/mapLabel.ts')) return { mapLocalizationState: () => 'tracking', mapLocalizationSummary: () => ({ label: '正常' }) }
      if (name.endsWith('/sensors.ts')) return { gnssAgeSeconds: () => null, gnssReady: () => false, gnssStateLabels: {} }
      return locRequire(name)
    },
  })
  const Card = locExports.LocalizationCard as (props: unknown) => unknown
  const sseState = {
    connected: true,
    events: [],
    gnssFusion: { type: 'gnss_fusion', data: { aligned: true, fused_count: 12, alpha: 0.35, residual_m: 0.042, last_fuse_age_s: 0.4, rtk_available: true } },
    slamStatus: null,
    slamDiag: null,
    slamDrift: null,
    odometry: null,
    session: null,
    stateSnapshot: null,
  } as unknown as SSEState
  const html = require('react-dom/server').renderToStaticMarkup(
    require('react').createElement(Card, { sseState, localNowS: 100, locale: 'zh', initialTab: 'fusion' }),
  ) as string
  assert.match(html, /已对齐/)
  assert.match(html, /12/)
  assert.doesNotMatch(html, /未开启卫星融合/)
})

// Bug #60: SceneView syncs elevationSubscription via useEffect with unmount cleanup and App gates on sceneWorkspace.
test('syncs elevation subscription cleanly', () => {
  const sceneViewSrc = readSrc('components/SceneView.tsx')
  assert.doesNotMatch(sceneViewSrc, /setLayers\(prev => \{[\s\S]*?onElevationSubscriptionChange/)
  assert.match(sceneViewSrc, /useEffect\(\(\) => \{\s*onElevationSubscriptionChange\?\.\(layers\.elevation\)\s*\}, \[layers\.elevation, onElevationSubscriptionChange\]\)/)
  assert.match(sceneViewSrc, /useEffect\(\(\) => \(\) => \{\s*onElevationSubscriptionChange\?\.\(false\)\s*\}, \[onElevationSubscriptionChange\]\)/)
  const appSrc = readSrc('App.tsx')
  assert.match(appSrc, /sceneWorkspace && elevationSubscription \? '\/api\/v1\/events\?include_elevation=1' : '\/api\/v1\/events'/)
})

// Bug #65: useCamera clears socket error on pause/reconnect and CameraCard renders localized Chinese copy without "socket".
test('clears and localizes camera socket error', () => {
  const camHookCode = ts.transpileModule(readSrc('hooks/useCamera.ts'), {
    compilerOptions: { module: ts.ModuleKind.CommonJS, target: ts.ScriptTarget.ES2022 },
  }).outputText
  let cursor = 0
  const slots: Array<{ value?: unknown; deps?: unknown[]; cleanup?: () => void }> = []
  let effects: Array<() => void> = []
  const timers: Array<() => void> = []
  const sockets: Array<{ onopen: (() => void) | null; onerror: (() => void) | null; onclose: (() => void) | null; close: () => void }> = []
  class FakeSocket {
    binaryType = ''
    onopen: (() => void) | null = null
    onmessage: (() => void) | null = null
    onclose: (() => void) | null = null
    onerror: (() => void) | null = null
    constructor() { sockets.push(this) }
    close() { this.onclose?.() }
  }
  const camExports: Partial<typeof import('../src/hooks/useCamera.ts')> = {}
  runInNewContext(camHookCode, {
    exports: camExports,
    require: (name: string) => {
      if (name === 'react') return {
        useState(initial: unknown) {
          const slot = cursor++
          slots[slot] ??= { value: typeof initial === 'function' ? initial() : initial }
          return [slots[slot].value, (u: unknown) => { slots[slot].value = typeof u === 'function' ? u(slots[slot].value) : u }]
        },
        useRef(value: unknown) { const slot = cursor++; slots[slot] ??= { value: { current: value } }; return slots[slot].value },
        useCallback(cb: unknown, deps: unknown[]) {
          const slot = cursor++
          const prev = slots[slot]
          if (!prev?.deps || deps.some((v, i) => !Object.is(v, prev.deps?.[i]))) slots[slot] = { value: cb, deps }
          return slots[slot].value
        },
        useEffect(fn: () => void | (() => void), deps: unknown[]) {
          const slot = cursor++
          const prev = slots[slot]
          if (!prev?.deps || deps.some((v, i) => !Object.is(v, prev.deps?.[i]))) {
            effects.push(() => { prev?.cleanup?.(); slots[slot] = { deps, cleanup: fn() || undefined } })
          }
        },
      }
      throw new Error(name)
    },
    window: { location: { protocol: 'http:', host: 'robot' } },
    WebSocket: FakeSocket,
    URL: { createObjectURL: () => '', revokeObjectURL: () => {} },
    setTimeout: (fn: () => void) => { timers.push(fn); return timers.length },
    clearTimeout: () => {},
    setInterval: () => 1,
    clearInterval: () => {},
  })
  const renderCam = (url: string) => {
    cursor = 0
    effects = []
    const res = camExports.useCamera!(url)
    effects.forEach(fn => fn())
    return res
  }
  renderCam('/ws/camera')
  timers.shift()?.()
  sockets[0].onerror?.()
  assert.equal(renderCam('/ws/camera').error, 'socket')

  // Pausing (url = '') clears the error.
  renderCam('')
  timers.pop()?.()
  assert.equal(renderCam('').error, null)

  // Re-triggering error and calling reconnect() clears the error immediately.
  renderCam('/ws/camera')
  timers.pop()?.()
  sockets.at(-1)!.onerror?.()
  assert.equal(renderCam('/ws/camera').error, 'socket')
  renderCam('/ws/camera').reconnect()
  assert.equal(renderCam('/ws/camera').error, null)

  // CameraCard localizes "socket" to concise Chinese copy.
  const cardCode = ts.transpileModule(readSrc('components/sensors/CameraCard.tsx'), {
    compilerOptions: { module: ts.ModuleKind.CommonJS, target: ts.ScriptTarget.ES2022, jsx: ts.JsxEmit.ReactJSX },
  }).outputText
  const cardExports: Record<string, unknown> = {}
  runInNewContext(cardCode, {
    exports: cardExports,
    require: (name: string) => {
      if (name === 'react') return require('react')
      if (name === 'react/jsx-runtime') return require('react/jsx-runtime')
      if (name === 'lucide-react') return { Pause: () => null, Play: () => null }
      if (name.endsWith('/SensorMark.tsx')) return { SensorMark: () => null }
      if (name.endsWith('/useCamera.ts')) return {
        useCamera: () => ({ imgSrc: null, connected: false, lastFrameAt: null, frameCount: 0, error: 'socket', reconnect() {} }),
      }
      if (name.endsWith('.css')) return { default: new Proxy({}, { get: (_t, k) => String(k) }) }
      return require(name)
    },
  })
  const Card = cardExports.CameraCard as () => unknown
  const cardHtml = require('react-dom/server').renderToStaticMarkup(require('react').createElement(Card)) as string
  assert.match(cardHtml, /连接失败/)
  assert.doesNotMatch(cardHtml, /\bsocket\b/i)
})
