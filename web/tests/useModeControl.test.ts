import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'
import test from 'node:test'
import { runInNewContext } from 'node:vm'
import ts from 'typescript'
import {
  formatModeControlError,
  ModeControlError,
  RUNTIME_MODES,
  type ModeSnapshot,
  type ModeSwitchRequest,
} from '../src/services/modeControl.ts'

const code = ts.transpileModule(readFileSync(new URL('../src/hooks/useModeControl.ts', import.meta.url), 'utf8'), {
  compilerOptions: { module: ts.ModuleKind.CommonJS, target: ts.ScriptTarget.ES2022 },
}).outputText
const settle = () => new Promise<void>(resolve => setImmediate(resolve))

function makeSnapshot(overrides: Partial<ModeSnapshot> = {}): ModeSnapshot {
  return {
    available: true,
    mode: 'teleop_avoid',
    session_mode: 'idle',
    control_mode: 'teleop_avoid',
    slam_mode: 'odometry',
    profile: 'standard',
    env: 'real',
    active_map: null,
    map_name: null,
    teleop_avoid: true,
    explore_route: null,
    map_save_allowed: false,
    session_id: 'persistent',
    switching: false,
    target_mode: null,
    last_error: null,
    updated_at: 1,
    available_modes: [...RUNTIME_MODES],
    ...overrides,
  }
}

function mount(
  fetchState: () => Promise<ModeSnapshot>,
  onSwitch: (req: ModeSwitchRequest) => Promise<ModeSnapshot & { ok: boolean }>,
  sseMode: ModeSnapshot | null = null,
  onStop?: (reason?: string) => Promise<ModeSnapshot & { ok: boolean }>,
) {
  const changed: Array<[string, boolean]> = []
  const effects: Array<() => void | (() => void)> = []
  let stateSlot = 0
  let refSlot = 0
  const states: unknown[] = []
  const refs: Array<{ current: unknown }> = []
  const exports: Partial<typeof import('../src/hooks/useModeControl.ts')> = {}
  runInNewContext(code, {
    exports,
    require: (name: string) => {
      if (name === 'react') return {
        useState: (initial: unknown) => {
          const slot = stateSlot++
          if (slot === states.length) states.push(typeof initial === 'function' ? initial() : initial)
          return [states[slot], (update: unknown) => {
            states[slot] = typeof update === 'function' ? update(states[slot]) : update
          }]
        },
        useRef: (current: unknown) => {
          const slot = refSlot++
          if (slot === refs.length) refs.push({ current })
          return refs[slot]
        },
        useCallback: (callback: unknown) => callback,
        useEffect: (effect: () => void | (() => void)) => effects.push(effect),
      }
      if (name.endsWith('/observationMode.ts')) return { isObservationMode: () => false }
      if (name.endsWith('/modeControl.ts')) return {
        formatModeControlError,
        ModeControlError,
        fetchModeStatus: fetchState,
        submitModeSwitch: onSwitch,
        submitModeStop: onStop ?? (async () => ({ ok: true, ...makeSnapshot({ mode: 'teleop_avoid' }) })),
      }
      throw new Error(`Unexpected import ${name}`)
    },
  })
  assert.ok(exports.useModeControl)
  const runHook = exports.useModeControl
  const read = (nextSse: ModeSnapshot | null = sseMode) => {
    stateSlot = 0
    refSlot = 0
    effects.length = 0
    const result = runHook(nextSse, (mode, restoring) => changed.push([mode, restoring]))
    return result
  }
  read()
  const cleanups = effects.map(effect => effect())
  return {
    changed,
    read,
    pushSse: (nextSse: ModeSnapshot) => {
      sseMode = nextSse
      read(nextSse)
      // Run the second useEffect (the sseMode sync effect).
      effects[1]?.()
    },
    close: () => cleanups.forEach(c => c?.()),
  }
}

test('useModeControl loads initial mode, switches directly online, and toggles map obstacle avoidance', async () => {
  const requests: ModeSwitchRequest[] = []
  const h = mount(
    async () => makeSnapshot({ mode: 'teleop_avoid' }),
    async req => {
      requests.push(req)
      return {
        ok: true,
        ...makeSnapshot({
          mode: req.mode,
          map_name: req.map_name ?? null,
          active_map: req.map_name ?? null,
          teleop_avoid: req.teleop_avoid ?? (req.mode !== 'teleop'),
        }),
      }
    },
  )
  try {
    await settle()
    assert.deepEqual(h.changed, [['teleop_avoid', true]])
    assert.equal(h.read().mode, 'teleop_avoid')
    assert.equal(h.read().allowed, true)

    await h.read().switchMode('map', { teleopAvoid: true })
    assert.equal(h.read().mode, 'map')
    assert.equal(h.read().teleopAvoid, true)
    assert.deepEqual(h.changed, [['teleop_avoid', true], ['map', false]])

    await h.read().toggleMapTeleopAvoid()
    assert.equal(h.read().mode, 'map')
    assert.equal(h.read().teleopAvoid, false)
    assert.equal(requests.at(-1)?.teleop_avoid, false)
  } finally {
    h.close()
  }
})

test('useModeControl surfaces ModeSwitchError without leaving localStorage pending state', async () => {
  const h = mount(
    async () => makeSnapshot({ mode: 'teleop_avoid' }),
    async () => { throw new ModeControlError('SaveMap in progress', 409, 'map_save_in_progress') },
  )
  try {
    await settle()
    const res = await h.read().switchMode('nav', { mapName: 'hall' })
    assert.equal(res, null)
    assert.equal(h.read().error, '正在保存地图')
    assert.equal(h.read().busy, false)
    h.read().dismiss()
    assert.equal(h.read().error, '')
  } finally {
    h.close()
  }
})

test('useModeControl disables switching cleanly when backend reports available=false', async () => {
  const h = mount(
    async () => makeSnapshot({ available: false, mode: 'teleop_avoid' }),
    async () => { throw new Error('should not be called') },
  )
  try {
    await settle()
    assert.equal(h.read().available, false)
    assert.equal(h.read().allowed, false)
    assert.equal(h.read().reason, '控制未连接')
    assert.equal(h.read().error, '')
  } finally {
    h.close()
  }
})

test('useModeControl supports stopToStandby, same-mode map switches, and ignores stale or mid-switch SSE events', async () => {
  const stopReasons: Array<string | undefined> = []
  const h = mount(
    async () => makeSnapshot({ mode: 'nav', active_map: 'map_a', map_name: 'map_a', updated_at: 10 }),
    async req => ({
      ok: true,
      ...makeSnapshot({
        mode: req.mode,
        active_map: req.map_name ?? null,
        map_name: req.map_name ?? null,
        updated_at: 20,
      }),
    }),
    null,
    async reason => {
      stopReasons.push(reason)
      return { ok: true, ...makeSnapshot({ mode: 'teleop_avoid', updated_at: 30 }) }
    },
  )
  try {
    await settle()
    assert.deepEqual(h.changed, [['nav', true]])

    // Switching from map_a to map_b in nav fires onModeChanged so MapView returns to SceneView.
    await h.read().switchMode('nav', { mapName: 'map_b' })
    assert.equal(h.read().activeMap, 'map_b')
    assert.deepEqual(h.changed, [['nav', true], ['nav', false]])

    // Stale SSE event (older updated_at) must not rewind active map/mode.
    h.pushSse(makeSnapshot({ mode: 'teleop', active_map: null, map_name: null, updated_at: 5 }))
    assert.equal(h.read().mode, 'nav')
    assert.equal(h.read().activeMap, 'map_b')

    // Mid-switch SSE event marks busy without prematurely firing onModeChanged.
    h.pushSse(makeSnapshot({ mode: 'nav', active_map: 'map_b', map_name: 'map_b', switching: true, target_mode: 'explore', updated_at: 25 }))
    assert.equal(h.read().busy, true)
    assert.deepEqual(h.changed, [['nav', true], ['nav', false]])

    // Clear switching via newer SSE before calling stopToStandby.
    h.pushSse(makeSnapshot({ mode: 'explore', active_map: null, map_name: null, switching: false, updated_at: 28 }))
    assert.equal(h.read().mode, 'explore')
    assert.deepEqual(h.changed, [['nav', true], ['nav', false], ['explore', false]])

    // stopToStandby transitions cleanly back to teleop_avoid.
    await h.read().stopToStandby('operator_stop')
    assert.deepEqual(stopReasons, ['operator_stop'])
    assert.equal(h.read().mode, 'teleop_avoid')

    const appSource = readFileSync(new URL('../src/App.tsx', import.meta.url), 'utf8')
    assert.match(appSource, /modeControl\.toggleMapTeleopAvoid\(\)/)
    assert.match(appSource, /modeControl\.stopToStandby\(\)/)
    assert.match(
      appSource,
      /onResumeMap=\{\(name, pose\) => \{\s*setActiveTab\('mapping'\)\s*void modeControl\.switchMode\('map', \{ mapName: name, initialPose: pose \}\)\s*\}\}/,
    )
    assert.match(appSource, /if \(sceneWorkspace && event\.altKey && digit >= 1 && digit <= 5 && modeControl\.allowed\)/)

    const sceneSource = readFileSync(new URL('../src/components/SceneView.tsx', import.meta.url), 'utf8')
    assert.match(sceneSource, /activeMapRelocalizationTarget\(session, sseState\.mode\)/)
    assert.match(sceneSource, /setMappingView\(v => v === 'coverage' \? 'global' : 'coverage'\)/)

    const inspectorSource = readFileSync(new URL('../src/components/scene/SceneInspector.tsx', import.meta.url), 'utf8')
    assert.match(inspectorSource, /active=\{mappingView !== 'coverage'\}/)
  } finally {
    h.close()
  }
})

// Client-side rejection errors must survive same-mode SSE snapshots until dismissed or mode changes.
test('keeps local error across SSE', async () => {
  const h = mount(
    async () => makeSnapshot({ mode: 'teleop_avoid', updated_at: 10 }),
    async () => { throw new ModeControlError('SaveMap in progress', 409, 'map_save_in_progress') },
  )
  try {
    await settle()
    const res = await h.read().switchMode('nav', { mapName: 'hall' })
    assert.equal(res, null)
    assert.equal(h.read().error, '正在保存地图')

    // Same-mode SSE snapshot with last_error=null must not wipe the client rejection banner.
    h.pushSse(makeSnapshot({ mode: 'teleop_avoid', last_error: null, updated_at: 11 }))
    assert.equal(h.read().error, '正在保存地图')

    // Genuine transition to another mode clears the stale rejection banner.
    h.pushSse(makeSnapshot({ mode: 'map', last_error: null, updated_at: 12 }))
    assert.equal(h.read().error, '')
  } finally {
    h.close()
  }
})
