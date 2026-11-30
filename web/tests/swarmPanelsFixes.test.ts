import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'
import { createRequire } from 'node:module'
import test from 'node:test'
import { fileURLToPath } from 'node:url'
import { runInNewContext } from 'node:vm'
import * as jsx from 'react/jsx-runtime'
import ts from 'typescript'
import { AMAP_CONVERT_BATCH_SIZE, amapPositions, type AMapAPI } from '../src/services/amap.ts'
import {
  archivedMapStatus,
  failedMapSaveStatus,
  mapBlockerLabel,
  mapSaveReason,
  savedMapStatus,
} from '../src/services/mapSavePresentation.ts'
import { MapSaveError } from '../src/services/api.ts'
import * as agentTask from '../src/services/agentTask.ts'
import * as instructionTask from '../src/services/instructionTask.ts'
import * as navigationStatus from '../src/services/navigationStatus.ts'
import * as navigationTaskLifecycle from '../src/services/navigationTaskLifecycle.ts'
import * as recordingScene from '../src/services/recordingScene.ts'
import * as recordingSeries from '../src/services/recordingSeries.ts'
import * as recordingStatus from '../src/services/recordingStatus.ts'
import * as schedules from '../src/services/inspectionSchedules.ts'
import * as sensors from '../src/services/sensors.ts'
import * as measurements from '../src/services/measurements.ts'

const recordingEventsStub = {
  eventLabel: (k: string) => k,
  formatRetained: () => '0s',
  incidentKind: () => undefined,
  eventTimeline: () => [],
}

const require = createRequire(import.meta.url)

type VNode = { type: unknown; props: Record<string, unknown> & { children?: unknown } }

function transpile(relPath: string, suffix = ''): string {
  const src = readFileSync(new URL(relPath, import.meta.url), 'utf8')
  return ts.transpileModule(src + suffix, {
    compilerOptions: {
      target: ts.ScriptTarget.ES2022,
      module: ts.ModuleKind.CommonJS,
      jsx: ts.JsxEmit.ReactJSX,
    },
  }).outputText
}

function walk(node: unknown): VNode[] {
  if (Array.isArray(node)) return node.flatMap(walk)
  if (!node || typeof node !== 'object' || !('props' in node)) return []
  const el = node as VNode
  return [el, ...walk(el.props.children)]
}

function visibleText(node: unknown): string {
  if (typeof node === 'string' || typeof node === 'number') return String(node)
  if (Array.isArray(node)) return node.map(visibleText).join(' ')
  if (!node || typeof node !== 'object' || !('props' in node)) return ''
  return visibleText((node as VNode).props.children)
}

function flushMicrotasks(n = 8): Promise<void> {
  return Array.from({ length: n }).reduce<Promise<void>>(
    chain => chain.then(() => new Promise(resolve => setImmediate(resolve))),
    Promise.resolve(),
  )
}

function createHookRunner() {
  const slots: unknown[] = []
  const effectSlots: Array<{ deps?: unknown[]; cleanup?: () => void }> = []
  let stateCursor = 0
  let effectCursor = 0
  let pendingEffects: Array<() => void> = []

  const reactMock = {
    useState<T>(initial: T | (() => T)): [T, (next: T | ((prev: T) => T)) => void] {
      const idx = stateCursor++
      if (!(idx in slots)) {
        slots[idx] = typeof initial === 'function' ? (initial as () => T)() : initial
      }
      const setState = (next: T | ((prev: T) => T)) => {
        slots[idx] = typeof next === 'function' ? (next as (prev: T) => T)(slots[idx] as T) : next
      }
      return [slots[idx] as T, setState]
    },
    useReducer<S, A>(reducer: (state: S, action: A) => S, initial: S): [S, (action: A) => void] {
      const idx = stateCursor++
      if (!(idx in slots)) slots[idx] = initial
      return [slots[idx] as S, (action: A) => { slots[idx] = reducer(slots[idx] as S, action) }]
    },
    useRef<T>(initial: T): { current: T } {
      const idx = stateCursor++
      if (!(idx in slots)) slots[idx] = { current: initial }
      return slots[idx] as { current: T }
    },
    useCallback<T>(fn: T, deps: unknown[]): T {
      const idx = stateCursor++
      const prev = slots[idx] as { fn: T; deps?: unknown[] } | undefined
      if (!prev?.deps || deps.some((d, i) => !Object.is(d, prev.deps?.[i]))) {
        slots[idx] = { fn, deps }
      }
      return (slots[idx] as { fn: T }).fn
    },
    useMemo<T>(factory: () => T, deps: unknown[]): T {
      const idx = stateCursor++
      const prev = slots[idx] as { value: T; deps?: unknown[] } | undefined
      if (!prev?.deps || deps.some((d, i) => !Object.is(d, prev.deps?.[i]))) {
        slots[idx] = { value: factory(), deps }
      }
      return (slots[idx] as { value: T }).value
    },
    useEffect(effect: () => (() => void) | void, deps?: unknown[]) {
      const idx = effectCursor++
      const prev = effectSlots[idx]
      if (!deps || !prev?.deps || deps.some((d, i) => !Object.is(d, prev.deps?.[i]))) {
        pendingEffects.push(() => {
          prev?.cleanup?.()
          const cleanup = effect()
          effectSlots[idx] = { deps, cleanup: typeof cleanup === 'function' ? cleanup : undefined }
        })
      }
    },
    useSyncExternalStore<T>(_sub: () => () => void, getSnap: () => T): T {
      return getSnap()
    },
  }

  function resetCursors() {
    stateCursor = 0
    effectCursor = 0
    pendingEffects = []
  }

  function runEffects() {
    const queue = pendingEffects
    pendingEffects = []
    for (const run of queue) run()
  }

  function cleanup() {
    for (const slot of effectSlots) slot?.cleanup?.()
  }

  return { reactMock, resetCursors, runEffects, cleanup }
}

// #41: Lookahead prefetch failure must not wipe out the already-loaded current 3D scene window.
test('#41 useRecordingSceneWindow preserves loaded scene when prefetch fails', async () => {
  const runner = createHookRunner()
  const scene0 = { version: 1, ok: true, mode: 'scene', start_time_ns: '0', duration_s: 12, window: { start_s: 0, end_s: 5 }, topics: [] }
  const calls: Array<{ start: number; end: number }> = []
  const exports: Record<string, unknown> = {}
  runInNewContext(transpile('../src/hooks/useRecordingScene.ts'), {
    exports,
    AbortController,
    Error,
    Map,
    JSON,
    require: (name: string) => {
      if (name === 'react') return runner.reactMock
      if (name.endsWith('/api')) {
        return {
          fetchRecordingSceneInfo: async () => ({ ok: true }),
          fetchRecordingScene: async (_id: string, query: { start: number; end: number }) => {
            calls.push({ start: query.start, end: query.end })
            if (query.start === 0) return { ok: true, scene: scene0 }
            throw new Error('prefetch_503')
          },
        }
      }
      if (name.endsWith('/recordingScene')) return recordingScene
      return require(name)
    },
  })
  const useWindow = exports.useRecordingSceneWindow as (
    id: string, time: number, info: unknown, sel: object,
  ) => { scene?: unknown; error?: string }
  const info = { scene: { duration_s: 12, topics: [{ topic: '/cloud', kind: 'cloud' }] } }
  runner.resetCursors()
  useWindow('sess-1', 1, info, {})
  runner.runEffects()
  await flushMicrotasks()
  runner.resetCursors()
  const current = useWindow('sess-1', 1, info, {})
  assert.equal(calls.length, 2)
  assert.deepEqual(current.scene, scene0)
  assert.equal(current.error, undefined)
  runner.cleanup()
})

// #42, #61, #64: RecordingPanel polling serialization, delete detail load, keyed summary, prefix validation.
test('#42 #61 #64 RecordingPanel guards catalog races, keys summary, validates prefix', async () => {
  const runner = createHookRunner()
  const toasts: Array<[string, string | undefined]> = []
  let listCalls = 0
  let startCalls = 0
  let releaseFirstList!: (value: unknown) => void
  let sessions = [
    { session_id: 'rec-1', state: 'completed' },
    { session_id: 'rec-2', state: 'completed' },
  ]
  const details: Record<string, unknown> = {
    'rec-1': { session: { session_id: 'rec-1', state: 'completed', children: [{ name: 'dds', selected_topics: ['/imu/raw'], artifacts: [] }], artifacts: [{ path: 'dds/sensors.mcap' }] } },
    'rec-2': { session: { session_id: 'rec-2', state: 'completed', children: [], artifacts: [{ path: 'camera/cam.mkv' }] } },
  }
  const detailCalls: string[] = []
  const timers = new Map<number, () => void>()
  let timerSeq = 0
  const exports: Record<string, unknown> = {}
  const fakeWindow = {
    location: { search: '' },
    confirm: () => true,
    setTimeout: (fn: () => void) => { timers.set(++timerSeq, fn); return timerSeq },
    clearTimeout: (id: number) => { timers.delete(id) },
    setInterval: () => 999,
    clearInterval: () => {},
  }
  const RecordingHistoryStub = () => null
  const apiMock = {
    fetchRecordingCatalog: async () => ({ topics: [{ topic: '/imu/raw', type_name: 'Imu', group: 'sensors', label: 'IMU', replayable: true, default_selected: true }], camera: { supported: true } }),
    fetchRecordingList: async () => {
      listCalls += 1
      if (listCalls === 1) return new Promise(resolve => { releaseFirstList = resolve })
      return { sessions: [...sessions], truncated: false }
    },
    fetchRecordingDetail: async (id: string) => {
      detailCalls.push(id)
      return details[id]
    },
    fetchRecordingSummary: async (id: string) => ({ summary: { duration_ns: 1e9, message_count: 5, topics: [{ topic: '/imu/raw', dds_topic: 'rt/imu/raw', message_count: 5 }], missing_topics: [] }, session_id: id }),
    fetchBlackboxStatus: async () => ({ available: false }),
    deleteRecording: async (id: string) => {
      sessions = sessions.filter(item => item.session_id !== id)
      return { ok: true, session_id: id }
    },
    startRecording: async () => { startCalls += 1; return { ok: true } },
    recordingArchiveUrl: (id: string) => `/api/v1/recordings/${id}/archive`,
    recordingArtifactUrl: (id: string, p: string) => `/api/v1/recordings/${id}/files/${p}`,
    formatCommandError: (err: unknown, fb: string) => `${fb}: ${err instanceof Error ? err.message : String(err)}`,
    isGatewayApiError: () => false,
  }
  runInNewContext(transpile('../src/components/RecordingPanel.tsx'), {
    exports,
    window: fakeWindow,
    Error,
    Map,
    Set,
    Number,
    Promise,
    URLSearchParams,
    require: (name: string) => {
      if (name === 'react') return runner.reactMock
      if (name === 'react/jsx-runtime') return jsx
      if (name.endsWith('/api')) return apiMock
      if (name.endsWith('/RecordingHistory')) return { RecordingHistory: RecordingHistoryStub }
      if (name.endsWith('/RecordingStreams')) return { RecordingStreams: () => null }
      if (name.endsWith('/recordingStatus')) return recordingStatus
      if (name.endsWith('/recordingEvents')) return recordingEventsStub
      if (name.endsWith('/recordingPreferences')) return { readRecordingPreferences: () => null, writeRecordingPreferences: () => {} }
      if (name.endsWith('/i18n')) return { text: (_l: string, _en: string, zh: string) => zh }
      if (name.endsWith('.css')) return { default: {} }
      if (name === 'lucide-react') return new Proxy({}, { get: () => () => null })
      return require(name)
    },
  })
  const Panel = exports.RecordingPanel as (props: Record<string, unknown>) => VNode
  const render = (view: 'record' | 'history') => {
    runner.resetCursors()
    const tree = Panel({
      view,
      onViewChange: () => {},
      locale: 'zh',
      status: { available: true, state: 'idle', recording: false, healthy: true },
      statusError: null,
      refreshStatus: async () => {},
      showToast: (msg: string, kind?: string) => toasts.push([msg, kind]),
    })
    runner.runEffects()
    return walk(tree)
  }

  // #64: Invalid Chinese/space/dot prefixes rejected client-side without hitting API.
  let nodes = render('record')
  await flushMicrotasks()
  nodes = render('record')
  const nameInput = nodes.find(n => n.type === 'input' && n.props.maxLength === 40)!
  const startBtn = () => render('record').find(n => n.type === 'button' && (JSON.stringify(n.props.children) ?? '').includes('开始录制'))!
  for (const bad of ['走廊建图', 'bad name', 'dot.name']) {
    ;(nameInput.props.onChange as (e: { target: { value: string } }) => void)({ target: { value: bad } })
    await (startBtn().props.onClick as () => Promise<void>)()
    assert.equal(startCalls, 0)
  }
  assert.ok(toasts.some(([m]) => m.includes('名称仅限')))
  ;(nameInput.props.onChange as (e: { target: { value: string } }) => void)({ target: { value: 'valid_name-1' } })
  await (startBtn().props.onClick as () => Promise<void>)()
  assert.equal(startCalls, 1)

  // #42 & #61: History poll, selectSession, delete loads next detail, and stale poll cannot resurrect deleted session.
  render('history')
  // First list request is still pending (releaseFirstList). Trigger second list via refresh button.
  const refreshBtn = render('history').find(n => n.type === 'button' && n.props.title === '刷新')!
  const refreshPromise = (refreshBtn.props.onClick as () => Promise<void>)()
  await flushMicrotasks()
  await refreshPromise
  // Resolve stale first list AFTER second list succeeded: must be ignored.
  releaseFirstList({ sessions: [{ session_id: 'ghost-deleted', state: 'completed' }], truncated: false })
  await flushMicrotasks()
  nodes = render('history')
  assert.ok(!nodes.some(n => (JSON.stringify(n.props.children) ?? '').includes('ghost-deleted')))
  // rec-1 detail and summary loaded; verify non-debug hides raw artifact path dds/sensors.mcap (#69).
  const panelText = visibleText(nodes[0])
  assert.ok(!panelText.includes('dds/sensors.mcap'))
  assert.ok(panelText.includes('数据文件'))

  // Delete rec-1: must immediately load rec-2 detail (not leave detail blank) and pass undefined summary for rec-2 (#61).
  const deleteBtn = nodes.find(n => n.type === 'button' && (JSON.stringify(n.props.children) ?? '').includes('删除'))!
  await (deleteBtn.props.onClick as () => Promise<void>)()
  await flushMicrotasks()
  const afterDeleteNodes = render('history')
  assert.ok(detailCalls.includes('rec-2'))
  const rec2History = afterDeleteNodes.find(n => n.type === RecordingHistoryStub)?.props
  assert.ok(rec2History)
  assert.equal(rec2History.sessionId, 'rec-2')
  assert.equal(rec2History.summary, undefined, 'rec-1 summary must never leak into rec-2')
  runner.cleanup()
})

// #43: useCurrentNavigationTask confirms unknown/stale tasks and stops infinite unknown polling.
test('#43 useCurrentNavigationTask confirms unknown/stale and stops unknown polling', async () => {
  const runner = createHookRunner()
  const timers = new Map<number, () => void>()
  let timerSeq = 0
  let mode: 'unknown' | 'error' = 'unknown'
  let identity: { task_id: string; request_id: string; submitted_at: number } | null = {
    task_id: 'task-fresh',
    request_id: 'req-1',
    submitted_at: Date.now() / 1000,
  }
  const exports: Record<string, unknown> = {}
  runInNewContext(transpile('../src/hooks/useCurrentNavigationTask.ts'), {
    exports,
    Date,
    Number,
    Error,
    window: {
      setTimeout: (fn: () => void) => { timers.set(++timerSeq, fn); return timerSeq },
      clearTimeout: (id: number) => { timers.delete(id) },
    },
    require: (name: string) => {
      if (name === 'react') return runner.reactMock
      if (name.endsWith('/api')) {
        return {
          fetchNavigationTaskStatus: async () => {
            if (mode === 'error') throw new Error('offline')
            return { found: false, status: null, reason: 'task_status_unknown', ts: Date.now() / 1000 }
          },
        }
      }
      if (name.endsWith('/currentNavigationTask')) {
        return {
          currentNavigationTaskStore: {
            subscribe: () => () => {},
            getSnapshot: () => identity,
            clear: () => { identity = null },
          },
        }
      }
      return require(name)
    },
  })
  const runTaskHook = exports.useCurrentNavigationTask as () => {
    unknownConfirmed: boolean; staleConfirmed: boolean; stale: boolean
  }
  const read = () => {
    runner.resetCursors()
    const res = runTaskHook()
    runner.runEffects()
    return res
  }
  const fireNextTimer = async () => {
    const entry = timers.entries().next().value
    assert.ok(entry, 'expected scheduled poll timer')
    timers.delete(entry[0])
    entry[1]()
    await flushMicrotasks()
  }

  // Fresh task: requires 3 consecutive unknown responses before confirming unknown and stopping polls.
  read()
  await flushMicrotasks()
  assert.equal(read().unknownConfirmed, false)
  await fireNextTimer()
  assert.equal(read().unknownConfirmed, false)
  await fireNextTimer()
  assert.equal(read().unknownConfirmed, true)
  assert.equal(timers.size, 0, 'must stop polling once unknown is confirmed')

  // Persisted old task (>15s old): confirms unknown on first response and stops immediately.
  identity = { task_id: 'task-old', request_id: 'req-2', submitted_at: Date.now() / 1000 - 120 }
  read()
  await flushMicrotasks()
  assert.equal(read().unknownConfirmed, true)
  assert.equal(timers.size, 0)

  // Prolonged stale (3 consecutive errors): sets staleConfirmed while still retrying.
  mode = 'error'
  identity = { task_id: 'task-stale', request_id: 'req-3', submitted_at: Date.now() / 1000 }
  read()
  await flushMicrotasks()
  assert.equal(read().staleConfirmed, false)
  await fireNextTimer()
  assert.equal(read().staleConfirmed, false)
  await fireNextTimer()
  assert.equal(read().staleConfirmed, true)
  assert.equal(timers.size, 1, 'stale tasks keep reconnecting')
  runner.cleanup()
})

// #44 & #45: SensorSettings & SensorMonitor show GNSS via capabilities.gnss or fallbacks, ignore 503 measurement_unavailable.
test('#44 #45 SensorSettings hides 503 measurement_unavailable and shows GNSS via capability/fallback', async () => {
  for (const scenario of ['cap_gnss', 'geo_fallback'] as const) {
    const runner = createHookRunner()
    const exports: Record<string, unknown> = {}
    runInNewContext(transpile('../src/components/SensorSettings.tsx'), {
      exports,
      AbortController,
      Error,
      Promise,
      Set,
      require: (name: string) => {
        if (name === 'react') return runner.reactMock
        if (name === 'react/jsx-runtime') return jsx
        if (name.endsWith('/useSensorMonitor.ts')) return { useSensorMonitor: () => () => {} }
        if (name.endsWith('/SensorMark.tsx')) return { SensorMark: () => null }
        if (name.endsWith('/i18n')) return { text: (_l: string, _en: string, zh: string) => zh }
        if (name.endsWith('.css')) return { default: {} }
        if (name === 'lucide-react') return new Proxy({}, { get: () => () => null })
        if (name.endsWith('/sensors.ts')) {
          return {
            ...sensors,
            readDisplay: () => ({ interval: 1000, window: 60, pointSize: 2 }),
            sensorRequest: async (path: string) => {
              if (path === '/api/v1/robot/capabilities') {
                return scenario === 'cap_gnss'
                  ? { sensors: { imu: { configured: true } }, gnss: { configured: true } }
                  : { sensors: { imu: { configured: true } } }
              }
              return { state: scenario === 'geo_fallback' ? 'ready' : 'unavailable' }
            },
          }
        }
        if (name.endsWith('/measurements.ts')) {
          return {
            ...measurements,
            listMeasurements: async () => {
              throw new measurements.MeasurementApiError(503, 'measurement_unavailable')
            },
          }
        }
        return require(name)
      },
    })
    const Comp = exports.SensorSettings as (props: { locale: 'zh' }) => VNode
    runner.resetCursors()
    Comp({ locale: 'zh' })
    runner.runEffects()
    await flushMicrotasks()
    runner.resetCursors()
    const tree = walk(Comp({ locale: 'zh' }))
    const serialized = JSON.stringify(tree)
    assert.ok(serialized.includes('卫星定位'), `GNSS should be visible in ${scenario}`)
    assert.ok(!serialized.includes('measurement_unavailable'), '503 measurement_unavailable must not show as error')
    assert.equal(tree.filter(n => n.props.role === 'status').length, 0)
    runner.cleanup()
  }
})

// #44 SensorMonitor SSE GNSS fallback.
test('#44 SensorMonitor preserves GNSS when capabilities omit gnss but SSE gnssFusion exists', async () => {
  const runner = createHookRunner()
  const exports: Record<string, unknown> = {}
  runInNewContext(transpile('../src/components/SensorMonitor.tsx', '\nexport { isAvailableSensor }'), {
    exports,
    require: (name: string) => {
      if (name === 'react') return { ...runner.reactMock, lazy: () => () => null, Suspense: () => null }
      if (name === 'react/jsx-runtime') return jsx
      if (name.endsWith('/sensors.ts')) return sensors
      if (name.endsWith('/measurements.ts')) return measurements
      if (name.endsWith('.css')) return { default: {} }
      if (name === 'lucide-react') return new Proxy({}, { get: () => () => null })
      return { default: {}, ImuPanel: () => null, ImuMonitorContext: { Provider: () => null }, SensorMonitorContext: { Provider: () => null }, SensorFrame: () => null, NumericCard: () => null, CameraCard: () => null, LidarCard: () => null, SensorMark: () => null }
    },
  })
  const isAvailable = exports.isAvailableSensor as (
    id: string, caps: Record<string, unknown> | null, mods: ReadonlySet<string>, gnssFallback?: boolean,
  ) => boolean
  assert.equal(isAvailable('gnss', { gnss: { configured: true } }, new Set(), false), true)
  assert.equal(isAvailable('gnss', { sensors: {} }, new Set(), true), true)
  assert.equal(isAvailable('gnss', { sensors: {} }, new Set(), false), false)
})

// #46 & #58: ModelConnections close never traps on failed cancelCodexLogin; DefaultModelControl catches rejection.
test('#46 #58 ModelConnections closes on cancel failure and DefaultModelControl catches errors', async () => {
  const componentUrl = new URL('../src/components/agentConversation/ModelConnections.tsx', import.meta.url)
  const compiled = transpile('../src/components/agentConversation/ModelConnections.tsx', '\nexport { DefaultModelControl }')

  // #46: cancelCodexLogin throws -> onClose still executes.
  let closed = false
  const login = { id: 'l-1', state: 'pending', user_code: 'CODE', expires_at: 9999, interval: 5, verification_url: 'https://example.test' }
  const runner46 = createHookRunner()
  const exports46: Record<string, unknown> = {}
  runInNewContext(compiled, {
    exports: exports46,
    Error,
    require: (name: string) => {
      if (name === 'react') {
        let slot = 0
        const init = [{ connected: false }, login]
        return {
          useState: (initial: unknown) => [init[slot++] ?? initial, () => {}],
          useEffect: () => {},
          useRef: (v: unknown) => ({ current: v }),
        }
      }
      if (name === 'react/jsx-runtime') return jsx
      if (name.endsWith('/Modal')) return { ModalShell: (props: Record<string, unknown>) => jsx.jsx('dialog', props) }
      if (name.endsWith('modelConnections.ts')) {
        return { cancelCodexLogin: async () => { throw new Error('HTTP 503') } }
      }
      if (name.endsWith('.css')) return { default: {} }
      return require(name.startsWith('.') ? fileURLToPath(new URL(name, componentUrl)) : name)
    },
  })
  const tree = (exports46.ModelConnections as (p: object) => VNode)({ onClose: () => { closed = true }, onChanged: () => {} })
  ;(tree.props.onClose as () => void)()
  await flushMicrotasks()
  assert.equal(closed, true, 'modal must close even when cancelCodexLogin rejects')
  runner46.cleanup()

  // #58: DefaultModelControl catches setDefaultModel failure and shows concise error.
  const runner58 = createHookRunner()
  const exports58: Record<string, unknown> = {}
  runInNewContext(compiled, {
    exports: exports58,
    Error,
    require: (name: string) => {
      if (name === 'react') return runner58.reactMock
      if (name === 'react/jsx-runtime') return jsx
      if (name.endsWith('/Modal')) return { ModalShell: (props: Record<string, unknown>) => jsx.jsx('dialog', props) }
      if (name.endsWith('modelConnections.ts')) {
        return { setDefaultModel: async () => { throw new Error('agent_unavailable') } }
      }
      if (name.endsWith('.css')) return { default: {} }
      return require(name.startsWith('.') ? fileURLToPath(new URL(name, componentUrl)) : name)
    },
  })
  const Control = exports58.DefaultModelControl as (p: object) => VNode
  runner58.resetCursors()
  const firstNodes = walk(Control({ modelId: 'gpt', isDefault: false, onSaved: () => {} }))
  const btn = firstNodes.find(n => n.type === 'button')!
  await (btn.props.onClick as () => Promise<void>)()
  runner58.resetCursors()
  const afterNodes = walk(Control({ modelId: 'gpt', isDefault: false, onSaved: () => {} }))
  const alert = afterNodes.find(n => n.props.role === 'alert')
  assert.ok(alert, 'DefaultModelControl must surface concise error on rejection')
  assert.equal(alert.props.children, '服务未连接')
})

// #47: useInstructionTask accepts pause/resume controls and InstructionTaskBar example aligns with backend vocabulary.
test('#47 useInstructionTask accepts pause/resume and chip matches backend query vocabulary', async () => {
  const runner = createHookRunner()
  const exports: Record<string, unknown> = {}
  let nextReply: Record<string, unknown> = { ok: true, accepted: true, operation: 'start', run_id: 'run-1' }
  runInNewContext(transpile('../src/hooks/useInstructionTask.ts'), {
    exports,
    setTimeout: () => 1,
    clearTimeout: () => {},
    Error,
    require: (name: string) => {
      if (name === 'react') return runner.reactMock
      if (name.endsWith('/api')) {
        return {
          sendInstruction: async () => nextReply,
          getAgentTask: async () => ({ found: true, run_id: 'run-1', state: 'running' }),
          cancelAgentTask: async () => ({ ok: true, cancel_requested: true }),
          formatCommandAck: () => 'rejected',
          formatCommandError: (e: unknown) => e instanceof Error ? e.message : String(e),
          isGatewayApiError: () => false,
        }
      }
      if (name.endsWith('/agentTask')) return agentTask
      return instructionTask
    },
  })
  const runInstructionHook = exports.useInstructionTask as (o: object) => {
    task: { status: { summary?: string } } | null; submit: (t: string) => Promise<void>
  }
  const render = () => {
    runner.resetCursors()
    const ctrl = runInstructionHook({ motionStartAllowed: true, motionStartBlockedReason: '', enabled: false })
    runner.runEffects()
    return ctrl
  }
  await render().submit('去客厅')
  nextReply = {
    ok: true, accepted: true, operation: 'pause', run_id: 'run-1',
    task_status: { found: true, run_id: 'run-1', state: 'running', summary: '已暂停' },
  }
  await render().submit('暂停')
  assert.equal(render().task?.status.summary, '已暂停')
  nextReply = {
    ok: true, accepted: true, operation: 'resume', run_id: 'run-1',
    task_status: { found: true, run_id: 'run-1', state: 'running', summary: '已继续' },
  }
  await render().submit('继续')
  assert.equal(render().task?.status.summary, '已继续')

  // Verify InstructionTaskBar example chip fills backend-recognized query phrases.
  const barExports: Record<string, unknown> = {}
  const setInputs: string[] = []
  let barSlot = 0
  runInNewContext(transpile('../src/components/InstructionTaskBar.tsx'), {
    exports: barExports,
    require: (name: string) => {
      if (name === 'react') {
        return {
          useRef: () => ({ current: null }),
          useState: (initial: unknown) => {
            const idx = barSlot++
            return [initial, (v: unknown) => { if (idx === 0) setInputs.push(String(v)) }]
          },
        }
      }
      if (name === 'react/jsx-runtime') return jsx
      if (name.endsWith('/instructionTask')) return instructionTask
      if (name.endsWith('/navigationStatus')) return navigationStatus
      if (name.endsWith('.css')) return { default: {} }
      if (name === 'lucide-react') return new Proxy({}, { get: () => () => null })
      return require(name)
    },
  })
  const Bar = barExports.InstructionTaskBar as (p: object) => VNode
  const idleCtrl = { task: null, receipt: null, sending: false, error: '', submit: async () => {}, adopt: () => {}, cancel: async () => {}, dismiss: () => {} }
  for (const [locale, expected] of [['zh', '当前任务'], ['en', 'Task status']] as const) {
    setInputs.length = 0
    barSlot = 0
    const nodes = walk(Bar({ controller: idleCtrl, locale, motionStartAllowed: false, motionStartBlockedReason: '', hasNativeTask: false }))
    const chip = nodes.find(n => n.type === 'button' && (n.props.children === '当前任务' || n.props.children === 'Current task'))!
    ;(chip.props.onClick as () => void)()
    assert.equal(setInputs[0], expected)
  }
  runner.cleanup()
})

// #49 & #50: GeographicPlanner edits non-selected map schedules, re-fetches same taskId, splits routeError/taskError.
test('#49 #50 GeographicPlanner edits cross-map schedules and splits route/task errors', async () => {
  const runner = createHookRunner()
  const routeRequests: string[] = []
  const taskRequests: string[] = []
  let failTask = false
  let calendarProps: Record<string, unknown> = {}
  const CalendarStub = () => null
  const exports: Record<string, unknown> = {}
  runInNewContext(transpile('../src/components/GeographicPlanner.tsx', '\nexport { InspectionPlans }'), {
    exports,
    Error,
    Promise,
    require: (name: string) => {
      if (name === 'react') return runner.reactMock
      if (name === 'react/jsx-runtime') return jsx
      if (name.endsWith('/InspectionCalendar')) return { InspectionCalendar: CalendarStub }
      if (name.endsWith('/Modal')) return { ModalShell: (p: Record<string, unknown>) => jsx.jsx('div', p) }
      if (name.endsWith('/api')) {
        return {
          fetchMaps: async () => [{ name: 'map-a', is_active: true }, { name: 'map-b', is_active: false }],
          fetchInspectionRoutes: async (mapId: string) => {
            routeRequests.push(mapId)
            return { routes: [{ id: `route-${mapId}`, map_id: mapId, revision: 1, name: `Route ${mapId}` }] }
          },
          fetchInspectionTask: async (taskId: string) => {
            taskRequests.push(taskId)
            if (failTask) throw new Error('task_500')
            return { current_state: 'EXECUTING', execution_confirmed: true, reason: '' }
          },
        }
      }
      if (name.endsWith('/navigationStatus')) return navigationStatus
      if (name.endsWith('/i18n')) return { text: (_l: string, _en: string, zh: string) => zh }
      if (name.endsWith('.css')) return { default: {} }
      if (name === 'lucide-react') return new Proxy({}, { get: () => () => null })
      return {}
    },
  })
  const Plans = exports.InspectionPlans as (p: { locale: 'zh' }) => VNode
  const render = () => {
    runner.resetCursors()
    const tree = Plans({ locale: 'zh' })
    runner.runEffects()
    const nodes = walk(tree)
    const cal = nodes.find(n => n.type === CalendarStub)
    if (cal) calendarProps = cal.props
    return nodes
  }

  render()
  await flushMicrotasks()
  render()
  await flushMicrotasks()
  assert.deepEqual(routeRequests, ['map-a'])

  // #49: Editing a schedule from map-b triggers onSelectMap('map-b') and loads map-b routes without remounting.
  const gpSrc = readFileSync(new URL('../src/components/GeographicPlanner.tsx', import.meta.url), 'utf8')
  assert.doesNotMatch(gpSrc, /<InspectionCalendar\s+key=\{mapId\}/)
  ;(calendarProps.onSelectMap as (id: string) => void)('map-b')
  render()
  await flushMicrotasks()
  assert.deepEqual(routeRequests, ['map-a', 'map-b'])

  // #50: Repeated onOpenTask with the SAME id re-fetches, and task failure does not poison routeUnavailable.
  ;(calendarProps.onOpenTask as (id: string) => void)('task-99')
  render()
  await flushMicrotasks()
  assert.equal(taskRequests.length, 1)
  failTask = true
  ;(calendarProps.onOpenTask as (id: string) => void)('task-99')
  render()
  await flushMicrotasks()
  const nodes = render()
  assert.equal(taskRequests.length, 2, 'repeated click on same taskId must re-fetch')
  assert.equal(calendarProps.routeUnavailable, false, 'task error must not mark routes unavailable')
  assert.ok(JSON.stringify(nodes).includes('回执读取失败'))
  runner.cleanup()
})

// #49 InspectionCalendar edit() calls onSelectMap with schedule.map_id.
test('#49 InspectionCalendar edit invokes onSelectMap for cross-map schedules', () => {
  const runner = createHookRunner()
  const selectedMaps: string[] = []
  const exports: Record<string, unknown> = {}
  runInNewContext(transpile('../src/components/InspectionCalendar.tsx'), {
    exports,
    Date,
    Intl,
    Error,
    setInterval: () => 1,
    clearInterval: () => {},
    require: (name: string) => {
      if (name === 'react') {
        let s = 0
        return {
          ...runner.reactMock,
          useState: (initial: unknown) => {
            const idx = s++
            if (idx === 0) return ['2026-11-10', () => {}]
            if (idx === 6) {
              return [{
                timezone: 'Asia/Shanghai',
                scheduler_running: true,
                schedules: [{
                  id: 's-b', name: 'B计划', route_id: 'r-b', map_id: 'map-b', revision: 2,
                  start_date: '2026-11-10', end_date: '2026-11-10', local_time: '09:00',
                  frequency: 'once', weekdays: [], timezone: 'Asia/Shanghai', enabled: true,
                  next_run_at: null, created_at: 1, updated_at: 1,
                }],
                occurrences: [],
              }, () => {}]
            }
            return [typeof initial === 'function' ? (initial as () => unknown)() : initial, () => {}]
          },
        }
      }
      if (name === 'react/jsx-runtime') return jsx
      if (name.endsWith('/services/inspectionSchedules')) return schedules
      if (name.endsWith('/services/observationMode')) return { isObservationMode: () => false }
      if (name.endsWith('/i18n')) return { text: (_l: string, _en: string, zh: string) => zh }
      if (name.endsWith('.css')) return { default: {} }
      if (name === 'lucide-react') return new Proxy({}, { get: () => () => null })
      return require(name)
    },
  })
  const Calendar = exports.InspectionCalendar as (p: object) => VNode
  const nodes = walk(Calendar({
    routes: [{ id: 'r-a', map_id: 'map-a', revision: 1 }],
    locale: 'zh',
    onOpenTask: () => {},
    onSelectMap: (id: string) => selectedMaps.push(id),
  }))
  const editBtn = nodes.find(n => n.type === 'button' && n.props['aria-label'] === '编辑 B计划')!
  ;(editBtn.props.onClick as () => void)()
  assert.deepEqual(selectedMaps, ['map-b'])
})

// #51: amapPositions batches WGS84 points to <= 40 per AMap.convertFrom call and preserves order.
test('#51 amapPositions chunks >40 WGS84 coordinates into <=40 batches preserving order', async () => {
  assert.equal(AMAP_CONVERT_BATCH_SIZE, 40)
  const batchSizes: number[] = []
  const mockApi: AMapAPI = {
    Map: class {} as unknown as AMapAPI['Map'],
    Marker: class {} as unknown as AMapAPI['Marker'],
    convertFrom(pts, source, cb) {
      assert.equal(source, 'gps')
      assert.ok(pts.length <= 40, `batch size ${pts.length} exceeded AMap 40-point cap`)
      batchSizes.push(pts.length)
      cb('complete', {
        locations: pts.map(([lng, lat]) => ({ getLng: () => lng + 0.001, getLat: () => lat + 0.002 })),
      })
    },
  }
  const points = Array.from({ length: 100 }, (_, i) => ({
    longitude: 116 + i * 0.0001,
    latitude: 39 + i * 0.0001,
    datum: i % 20 === 0 ? 'GCJ02' : 'WGS84',
  }))
  const result = await amapPositions(mockApi, points)
  assert.deepEqual(batchSizes, [40, 40, 15])
  assert.equal(result.length, 100)
  // Index 0 is GCJ02 (unchanged); index 1 is WGS84 (converted); index 99 is WGS84 (last batch).
  assert.deepEqual(result[0], [116, 39])
  assert.ok(Math.abs(result[1][0] - (116.0001 + 0.001)) < 1e-12)
  assert.ok(Math.abs(result[99][1] - (39 + 99 * 0.0001 + 0.002)) < 1e-12)
})

// #62 & #63: RecordingHistory filters active Compare B sessions and keeps seek draft uncommitted while typing.
test('#62 #63 RecordingHistory filters active compare B sessions and keeps seek draft on edit', () => {
  const runner = createHookRunner()
  const exports: Record<string, unknown> = {}
  runInNewContext(transpile('../src/components/RecordingHistory.tsx'), {
    exports,
    Number,
    Math,
    JSON,
    URLSearchParams,
    ResizeObserver: class { observe() {} disconnect() {} },
    require: (name: string) => {
      if (name === 'react') return runner.reactMock
      if (name === 'react/jsx-runtime') return jsx
      if (name.endsWith('/i18n')) return { text: (_l: string, _en: string, zh: string) => zh }
      if (name.endsWith('/api')) return { fetchRecordingEvents: async () => ({ events: [] }), fetchRecordingSeries: async () => ({ series: {} }) }
      if (name.endsWith('/recordingSeries')) return recordingSeries
      if (name.endsWith('/recordingStatus')) return recordingStatus
      if (name.endsWith('/recordingEvents')) return recordingEventsStub
      if (name.endsWith('/recordingScene')) return recordingScene
      if (name.endsWith('/useRecordingScene')) return { useRecordingSceneInfo: () => ({ id: 'A' }) }
      if (name.endsWith('/RecordingPlot')) return { RecordingPlot: () => null }
      if (name.endsWith('/RecordingVisuals')) return { RecordingVisualSource: () => null }
      if (name.endsWith('.css')) return { default: {} }
      if (name === 'lucide-react') return new Proxy({}, { get: () => () => null })
      return require(name)
    },
  })
  const History = exports.RecordingHistory as (p: object) => VNode
  const props = {
    sessionId: 'A',
    sessions: [
      { session_id: 'A', state: 'completed' },
      { session_id: 'active-rec', state: 'recording' },
      { session_id: 'prep-rec', state: 'preparing' },
      { session_id: 'stop-rec', state: 'stopping' },
      { session_id: 'B-done', state: 'completed' },
      { session_id: 'C-fail', state: 'failed' },
    ],
    summary: { duration_ns: 30e9, topics: [{ topic: '/imu/raw', message_count: 10 }] },
    topics: [{ topic: '/imu/raw', label: '原始 IMU' }],
    locale: 'zh',
  }
  const render = () => {
    runner.resetCursors()
    return walk(History(props))
  }

  let nodes = render()
  const compareSelect = nodes.find(n => n.type === 'select' && n.props['aria-label'] === '对比记录 B')!
  const compareValues = walk(compareSelect).filter(n => n.type === 'option').map(n => n.props.value)
  assert.deepEqual(compareValues, ['', 'B-done', 'C-fail'], 'active recordings must be excluded from Compare B')

  // #63: Seek to 15, zoom in so start > 0 (range [7.5, 22.5]), then type '1' then '18' without premature clamp.
  const scrubber = () => render().find(n => n.type === 'input' && n.props['aria-label'] === '历史播放位置秒数')!
  ;(scrubber().props.onChange as (e: { target: { value: string } }) => void)({ target: { value: '15' } })
  const zoomIn = render().find(n => n.type === 'button' && n.props['aria-label'] === '放大时间窗')!
  ;(zoomIn.props.onClick as () => void)()
  nodes = render()
  const seekInput = () => render().find(n => n.type === 'input' && n.props['aria-label'] === '跳转到秒')!
  assert.ok(Number(seekInput().props.min) > 0, 'expected zoomed start > 0')
  ;(seekInput().props.onChange as (e: { target: { value: string } }) => void)({ target: { value: '1' } })
  assert.equal(seekInput().props.value, '1', 'typing partial digit must NOT clamp immediately to window start')
  ;(seekInput().props.onChange as (e: { target: { value: string } }) => void)({ target: { value: '18' } })
  assert.equal(seekInput().props.value, '18')
  ;(seekInput().props.onBlur as () => void)()
  assert.equal(seekInput().props.value, '18')
  assert.equal(scrubber().props.value, 18)

  // #69: Stream option must not append raw '/imu/raw' and footer must not mention DDS/Unix ns/frame_id.
  const markup = JSON.stringify(nodes)
  assert.ok(!markup.includes('原始 IMU · /imu/raw'))
  assert.ok(!markup.includes('DDS'))
  assert.ok(!markup.includes('Unix ns'))
  assert.ok(!markup.includes('frame_id'))
  runner.cleanup()
})

// #66: MeasurementInspector transient preview 409/503 clears only preview without marking panel offline.
test('#66 MeasurementInspector keeps panel online on transient preview 409/503', async () => {
  const runner = createHookRunner()
  let previewStatus = 409
  const sensor = {
    sensor_id: 'thermal-1', status: 'live', fresh: true, stale: false,
    receipt_age_s: 0.1, stale_timeout_s: 5, modality: 'thermal', controls: null,
    raw_url: '/raw', source_identity: { product_session_id: 'p1', session_id: 's1', model_generation: 1, reset_generation: 1 },
  }
  const exports: Record<string, unknown> = {}
  runInNewContext(transpile('../src/components/MeasurementInspector.tsx', '\nexport { OpenInspector }'), {
    exports,
    AbortController,
    Error,
    Number,
    Math,
    setTimeout: () => 1,
    clearTimeout: () => {},
    require: (name: string) => {
      if (name === 'react') return runner.reactMock
      if (name === 'react/jsx-runtime') return jsx
      if (name.endsWith('/i18n')) return { text: (_l: string, _en: string, zh: string) => zh }
      if (name.endsWith('/observationMode.ts')) return { isObservationMode: () => false }
      if (name.endsWith('/measurements.ts')) {
        return {
          ...measurements,
          listMeasurements: async () => ({ sensors: [sensor] }),
          getMeasurementPreview: async () => {
            throw new measurements.MeasurementApiError(previewStatus, 'stale')
          },
          pollMeasurements: (read: (sig: AbortSignal) => Promise<void>, onErr: (e: unknown) => void) => {
            const c = new AbortController()
            void read(c.signal).catch(onErr)
            return () => c.abort()
          },
        }
      }
      if (name.endsWith('.css')) return { default: {} }
      return require(name)
    },
  })
  const Inspector = exports.OpenInspector as (p: { locale: 'zh'; modality: string }) => VNode
  for (const code of [409, 503]) {
    previewStatus = code
    runner.resetCursors()
    Inspector({ locale: 'zh', modality: 'thermal' })
    runner.runEffects()
    await flushMicrotasks()
    runner.resetCursors()
    const nodes = walk(Inspector({ locale: 'zh', modality: 'thermal' }))
    const textDump = JSON.stringify(nodes)
    assert.ok(textDump.includes('已收到观测'), `panel must stay online on preview HTTP ${code}`)
    assert.ok(!textDump.includes('离线'), `panel must not go offline on preview HTTP ${code}`)
    assert.ok(!textDump.includes('measurement_unavailable') && !textDump.includes('No source session binding'))
  }
  runner.cleanup()
})

// #67: RuntimeDataflowView guards out-of-order async detail responses and clears streamError on reconnect.
test('#67 RuntimeDataflowView drops stale topic details and clears streamError on SSE open/event', async () => {
  const runner = createHookRunner()
  const detailResolvers: Record<string, (v: unknown) => void> = {}
  const eventSources: Array<{ onopen?: () => void; onerror?: () => void; onmessage?: (e: { data: string }) => void; addEventListener: () => void; close: () => void }> = []
  const exports: Record<string, unknown> = {}
  runInNewContext(transpile('../src/components/RuntimeDataflowView.tsx'), {
    exports,
    Date,
    Error,
    Promise,
    JSON,
    window: { setTimeout: () => 1, clearTimeout: () => {} },
    EventSource: class {
      onopen?: () => void
      onerror?: () => void
      onmessage?: (e: { data: string }) => void
      addEventListener() {}
      close() {}
      constructor() { eventSources.push(this) }
    },
    require: (name: string) => {
      if (name === 'react') return runner.reactMock
      if (name === 'react/jsx-runtime') return jsx
      if (name.endsWith('/api')) {
        return {
          fetchRuntimeDataflow: async () => ({
            runtime_contract: 'v1',
            topics: [
              { topic: '/a', inspection: { live: true, observable: true }, communication: { allowed: false } },
              { topic: '/b', inspection: { live: true, observable: true }, communication: { allowed: false } },
            ],
            stage_evidence: [],
          }),
          runProductFieldCheck: async () => ({ ok: true, blockers: [] }),
          fetchRuntimeDataflowTopic: (topic: string) => new Promise(resolve => { detailResolvers[topic] = resolve }),
          subscribeRuntimeDataflow: async () => ({ ok: true, stream_url: '/sse', event_types: [], blockers: [] }),
        }
      }
      if (name.endsWith('.css')) return { default: {} }
      if (name === 'lucide-react') return new Proxy({}, { get: () => () => null })
      return require(name)
    },
  })
  const View = exports.RuntimeDataflowView as (p: { sseState: object }) => VNode
  const sseState = { connected: true, lastEventId: '1', missedEvents: 0, reconnects: 0, traffic: null }
  const render = () => {
    runner.resetCursors()
    const nodes = walk(View({ sseState }))
    runner.runEffects()
    return nodes
  }

  render()
  await flushMicrotasks()
  let nodes = render()
  await flushMicrotasks()
  // Click /b while /a detail is still pending.
  const rowB = nodes.find(n => n.type === 'button' && JSON.stringify(n.props.children).includes('/b'))!
  ;(rowB.props.onClick as () => void)()
  render()
  await flushMicrotasks()
  // Resolve /b first, then resolve stale /a afterwards.
  detailResolvers['/b']({ ok: true, topic: { topic: '/b', inspection: {} }, inspection: { latest_payload: { winner: 'b' } } })
  await flushMicrotasks()
  detailResolvers['/a']({ ok: true, topic: { topic: '/a', inspection: {} }, inspection: { latest_payload: { winner: 'stale-a' } } })
  await flushMicrotasks()
  nodes = render()
  assert.ok(JSON.stringify(nodes).includes('winner'))
  assert.ok(!JSON.stringify(nodes).includes('stale-a'), 'stale /a response must not overwrite /b detail')

  // Trigger SSE error then onopen / message -> streamError must clear.
  const es = eventSources.at(-1)!
  es.onerror?.()
  assert.ok(JSON.stringify(render()).includes('stream disconnected or unavailable'))
  es.onopen?.()
  assert.ok(!JSON.stringify(render()).includes('stream disconnected or unavailable'))
  es.onerror?.()
  assert.ok(JSON.stringify(render()).includes('stream disconnected or unavailable'))
  es.onmessage?.({ data: '{"ok":true}' })
  assert.ok(!JSON.stringify(render()).includes('stream disconnected or unavailable'))
  runner.cleanup()
})

// #68: PlannerTuning product preset description matches robot_radius and narrowStairs lowers it.
test('#68 PlannerTuning presets align robot_radius with descriptions', () => {
  const src = readFileSync(new URL('../src/components/PlannerTuning.tsx', import.meta.url), 'utf8')
  const start = src.indexOf('const PRODUCT_DEFAULTS')
  const end = src.indexOf('const NUMERIC_PARAMS')
  const snippet = `${src.slice(start, end)}\nexports.PRODUCT_DEFAULTS = PRODUCT_DEFAULTS; exports.PRESETS = PRESETS;`
  const exports: Record<string, unknown> = {}
  runInNewContext(ts.transpileModule(snippet, {
    compilerOptions: { target: ts.ScriptTarget.ES2022, module: ts.ModuleKind.CommonJS },
  }).outputText, { exports })
  const defaults = exports.PRODUCT_DEFAULTS as { robot_radius: number }
  const presets = exports.PRESETS as Record<string, { description: string; values: { robot_radius: number } }>
  assert.equal(defaults.robot_radius, 0.4)
  assert.match(presets.product.description, /0\.40 m/)
  assert.doesNotMatch(presets.product.description, /0\.60 m/)
  assert.ok(presets.narrowStairs.values.robot_radius < presets.product.values.robot_radius)
  assert.match(presets.narrowStairs.description, /0\.32 m/)
})

// #69: Non-debug UI surfaces avoid raw codes, internal jargon, and preachy disclaimers.
test('#69 non-debug UI surfaces omit jargon, raw codes, and preachy disclaimers', () => {
  // mapSavePresentation
  assert.equal(mapSaveReason({ reason_code: 'pgo_timeout' }), '几何优化超时，原始点云仍保留。')
  assert.doesNotMatch(mapSaveReason({ reason_code: 'pgo_timeout' }), /pgo_timeout/)
  assert.match(mapSaveReason({ reason_code: 'pgo_timeout' }, true), /pgo_timeout/)
  assert.equal(savedMapStatus({ schema_version: 1, ok: true, success: true, name: 'm1', ts: 1 }).detail, '地图已保存')
  assert.doesNotMatch(archivedMapStatus({ schema_version: 1, ok: true, success: null, name: 'm1', operation_id: 'op1', ts: 1, operation: { state: 'CAPTURED' } }).detail, /PCD/)
  assert.doesNotMatch(failedMapSaveStatus('m1', new MapSaveError('失败', { schema_version: 1, ok: false, success: false, name: 'm1', operation_id: 'op1', ts: 1, operation: { source_saved: true } })).detail, /PCD/)
  assert.equal(mapBlockerLabel('map.pcd is missing'), '缺少点云')
  assert.equal(mapBlockerLabel('map_is_retired'), '地图已停用')
  assert.equal(mapBlockerLabel('unknown_internal_code'), '地图信息不完整')
  assert.equal(mapBlockerLabel('unknown_internal_code', true), 'unknown_internal_code')

  // PointCloudViewer
  const pcvSrc = readFileSync(new URL('../src/components/PointCloudViewer.tsx', import.meta.url), 'utf8')
  assert.doesNotMatch(pcvSrc, /PCD 为空/)
  assert.match(pcvSrc, /点云为空或格式不支持/)

  // CurrentTaskCard non-debug hides Task ID, Request ID, Status source, Evidence, Raw reason.
  const cardExports: Record<string, unknown> = {}
  runInNewContext(transpile('../src/components/CurrentTaskCard.tsx'), {
    exports: cardExports,
    Date,
    Number,
    require: (name: string) => {
      if (name === 'react') return { useState: (i: unknown) => [typeof i === 'function' ? (i as () => unknown)() : i, () => {}], useEffect: () => {} }
      if (name === 'react-dom') return { createPortal: (node: unknown) => node }
      if (name === 'react/jsx-runtime') return jsx
      if (name.endsWith('/useCurrentNavigationTask')) {
        return {
          useCurrentNavigationTask: () => ({
            identity: { task_id: 'nav-id-1', request_id: 'req-id-1', submitted_at: 100 },
            snapshot: { found: true, source: 'live_gateway_cache', evidence_status: 'live', status: { state_name: 'EXECUTING', reason: 'local_blocked', terminal: false } },
            loading: false, stale: false, error: null, unknownConfirmed: false, staleConfirmed: false, dismiss: () => {},
          }),
        }
      }
      if (name.endsWith('/i18n')) return { text: (_l: string, _en: string, zh: string) => zh }
      if (name.endsWith('/navigationTaskLifecycle')) return navigationTaskLifecycle
      if (name.endsWith('/navigationStatus')) return navigationStatus
      if (name.endsWith('/Modal')) return { ConfirmModal: () => null }
      if (name.endsWith('.css')) return { default: {} }
      if (name === 'lucide-react') return new Proxy({}, { get: () => () => null })
      return {}
    },
  })
  const cardTree = (cardExports.CurrentTaskCard as (p: object) => unknown)({ container: {}, locale: 'zh', showToast: () => {} })
  const cardText = visibleText(cardTree)
  assert.ok(!cardText.includes('live_gateway_cache'))
  assert.ok(!cardText.includes('nav-id-1'))
  assert.ok(!cardText.includes('req-id-1'))
  assert.ok(!cardText.includes('原始原因'))

  // ImuMonitor non-debug hides raw provider driver name 'brainstem'.
  const imuExports: Record<string, unknown> = {}
  runInNewContext(transpile('../src/components/ImuMonitor.tsx'), {
    exports: imuExports,
    Math,
    Object,
    require: (name: string) => {
      if (name === 'react') {
        let s = 0
        return {
          useState: (i: unknown) => {
            const idx = s++
            if (idx === 0) return [{ provider: 'brainstem', robot: 'Go2', state: 'live', samples: [] }, () => {}]
            return [typeof i === 'function' ? (i as () => unknown)() : i, () => {}]
          },
          useEffect: () => {},
          useMemo: (f: () => unknown) => f(),
          useRef: (v: unknown) => ({ current: v }),
        }
      }
      if (name === 'react/jsx-runtime') return jsx
      if (name.endsWith('/sensors.ts')) return { readDisplay: () => ({ interval: 1000, window: 60, pointSize: 2 }) }
      if (name.endsWith('/sensorChart.ts')) return { traceEnd: () => 0 }
      if (name.endsWith('/TraceChart.tsx')) return { TraceChart: () => null }
      if (name.endsWith('/imu.ts')) return {}
      if (name.endsWith('.css')) return { default: {} }
      if (name === 'lucide-react') return new Proxy({}, { get: () => () => null })
      return {}
    },
  })
  const imuDump = JSON.stringify((imuExports.ImuPanel as (p: object) => unknown)({}))
  assert.ok(!imuDump.includes('brainstem'))
  assert.ok(imuDump.includes('Go2'))

  // RecordingLiveCamera non-debug omits 'WebRTC' / 'JPEG' tooltip and raw statusError details.
  const liveCamExports: Record<string, unknown> = {}
  runInNewContext(transpile('../src/components/RecordingLiveCamera.tsx'), {
    exports: liveCamExports,
    Date,
    require: (name: string) => {
      if (name === 'react') {
        let s = 0
        return {
          useState: (i: unknown) => {
            const idx = s++
            if (idx === 0) return [{ status: 'streaming' }, () => {}]
            if (idx === 1) return ['raw_camera_status_err', () => {}]
            if (idx === 3) return [5000, () => {}]
            return [typeof i === 'function' ? (i as () => unknown)() : i, () => {}]
          },
          useEffect: () => {},
          useRef: (v: unknown) => ({ current: v }),
        }
      }
      if (name === 'react/jsx-runtime') return jsx
      if (name.endsWith('/i18n')) return { text: (_l: string, _en: string, zh: string) => zh }
      if (name.endsWith('/recordingLiveCamera')) return { recordingLiveCameraState: () => 'live' }
      if (name.endsWith('/useWHEP')) return { useWHEP: () => ({ stream: {}, connected: true, rotationDegrees: 0, reconnect: () => {} }) }
      if (name.endsWith('/useCamera')) return { useCamera: () => ({ connected: false, imgSrc: null, lastFrameAt: null, reconnect: () => {} }) }
      if (name.endsWith('/useVideoFrame')) return { useVideoFrame: () => ({ hasFrame: true, lastFrameAt: 4900, stalled: false }) }
      if (name.endsWith('/useRotatedVideoLayout')) return { useRotatedVideoLayout: () => ({ ready: true, style: {} }) }
      if (name.endsWith('/api')) return { fetchCameraStatus: async () => ({ status: 'streaming' }) }
      if (name.endsWith('.css')) return { default: {} }
      if (name === 'lucide-react') return new Proxy({}, { get: () => () => null })
      return {}
    },
  })
  const liveCamDump = JSON.stringify((liveCamExports.RecordingLiveCamera as (p: object) => unknown)({ locale: 'zh' }))
  assert.ok(!liveCamDump.includes('WebRTC'))
  assert.ok(!liveCamDump.includes('JPEG'))
  assert.ok(!liveCamDump.includes('raw_camera_status_err'))

  // RecordingVisuals non-debug hides raw error codes, PTS/Unix ns, and sampling caps.
  const visExports: Record<string, unknown> = {}
  runInNewContext(transpile('../src/components/RecordingVisuals.tsx', '\nexport { RecordedScene }'), {
    exports: visExports,
    require: (name: string) => {
      if (name === 'react') return { useState: (i: unknown) => [typeof i === 'function' ? (i as () => unknown)() : i, () => {}], useEffect: () => {}, useRef: (v: unknown) => ({ current: v }) }
      if (name === 'react/jsx-runtime') return jsx
      if (name.endsWith('/i18n')) return { text: (_l: string, _en: string, zh: string) => zh }
      if (name.endsWith('/recordingScene')) return recordingScene
      if (name.endsWith('/recordingCamera')) return { createRecordingCameraLoader: () => ({ update() {}, retry() {}, dispose() {} }), recordingCameraCoverage: () => ({ kind: 'unrecorded' }), recordingCameraTarget: () => null }
      if (name.endsWith('/useRecordingScene')) return { useRecordingSceneWindow: () => ({ key: '', error: 'recording_not_terminal' }) }
      if (name.endsWith('/PointCloudViewer')) return { PointCloudViewer: () => null }
      if (name.endsWith('.css')) return { default: {} }
      if (name === 'lucide-react') return new Proxy({}, { get: () => () => null })
      return {}
    },
  })
  const visInfo = { duration_s: 5, camera: { available: false, segments: [] }, scene: { duration_s: 5, topics: [{ topic: '/lidar/a', kind: 'cloud' }, { topic: '/lidar/b', kind: 'cloud' }] } }
  const visSourceText = visibleText((visExports.RecordingVisualSource as (p: object) => unknown)({
    label: 'A', sessionId: 's1', time: 1, cameraTime: 1, playing: false, locale: 'zh',
    error: 'recording_not_terminal', info: visInfo,
  }))
  const visSceneText = visibleText((visExports.RecordedScene as (p: object) => unknown)({
    sessionId: 's1', time: 1, info: visInfo, locale: 'zh', debugMode: false,
  }))
  assert.ok(!visSourceText.includes('recording_not_terminal'))
  assert.ok(visSourceText.includes('录制未结束'))
  assert.ok(!visSceneText.includes('recording_not_terminal'))
  assert.ok(!visSceneText.includes('每窗 ≤32'))
  assert.ok(!visSceneText.includes('/lidar/a'))
  assert.ok(visSceneText.includes('点云 1'))

  // MapInspectionPoints omits preachy multi-clause disclaimers.
  const mipSrc = readFileSync(new URL('../src/components/MapInspectionPoints.tsx', import.meta.url), 'utf8')
  assert.doesNotMatch(mipSrc, /可在巡检页面加入路线|采集动作执行时需要相机|已经保存的巡检路线保持原有点位快照/)
})
