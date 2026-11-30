import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'
import test from 'node:test'
import { runInNewContext } from 'node:vm'
import ts from 'typescript'
import { MapPreviewError, shouldRefreshMapChunks } from '../src/services/mapPreview.ts'

const source = readFileSync(new URL('../src/components/SceneView.tsx', import.meta.url), 'utf8')
const ast = ts.createSourceFile('SceneView.tsx', source, ts.ScriptTarget.Latest, true, ts.ScriptKind.TSX)
let effect: ts.CallExpression | undefined
function find(node: ts.Node) {
  if (ts.isCallExpression(node) && node.expression.getText(ast) === 'useEffect'
    && node.arguments[0]?.getText(ast).includes('api.fetchSavedMapPointCloud(activeMapName,')) effect = node
  ts.forEachChild(node, find)
}
find(ast)
assert.ok(effect)
const code = ts.transpileModule(`(${effect.arguments[0].getText(ast)})()`, {
  compilerOptions: { target: ts.ScriptTarget.ES2022, module: ts.ModuleKind.CommonJS },
}).outputText
const flush = async () => { await Promise.resolve(); await Promise.resolve(); await Promise.resolve() }

function harness(
  fetch: (name: string, options: { lod?: string; contentEpoch?: number | null; streamChunks?: boolean; focus?: { x: number; y: number } | null; signal?: AbortSignal }) => Promise<unknown>,
  overrides: Record<string, unknown> = {},
) {
  const timers = new Map<number, () => void>()
  const loaded: unknown[] = []
  let sequence = 0
  const cleanup = runInNewContext(code, {
    showSavedMapInScene: true, activeMapName: '903room_v4', savedMapCloud: undefined,
    savedMapFlat: undefined, cloud: { frameId: 'map', epoch: 2 }, sseState: { connected: true },
    observe: false, mapListStatus: 'ready', activeMapContentEpoch: 17, requiredSavedMapLod: 'preview',
    savedMapChunkFocus: null, shouldRefreshMapChunks, MapPreviewError,
    savedMapEpochRefreshRef: { current: null as string | null },
    loadMaps: () => { },
    savedMapNeedsSceneRebind: () => false, AbortController,
    setSavedMapLoadError: () => { },
    api: { fetchSavedMapPointCloud: fetch, invalidateCoalesced: () => { } },
    setSavedMapCloud: (value: unknown) => loaded.push(value),
    setTimeout: (callback: () => void) => { timers.set(++sequence, callback); return sequence },
    clearTimeout: (id: number) => timers.delete(id),
    ...overrides,
  }) as (() => void) | undefined
  return { timers, loaded, cleanup: cleanup ?? (() => { }) }
}

test('a transient saved-map failure retries and displays the successful preview response', async () => {
  let attempts = 0
  const calls: Array<{ name: string; options: { lod?: string; contentEpoch?: number | null; signal?: AbortSignal } }> = []
  const map = { mapName: '903room_v4', points: new Float32Array([1, 2, 3]), epoch: null, contentEpoch: 17, lod: 'preview' }
  const h = harness(async (name, options) => {
    calls.push({ name, options })
    if (++attempts === 1) throw new Error('scene not bound')
    return map
  })
  await flush()
  assert.equal(h.timers.size, 1)
  assert.equal(calls[0].options.lod, 'preview')
  assert.equal(calls[0].options.contentEpoch, 17)
  const retry = [...h.timers.values()][0]; h.timers.clear(); retry()
  await flush()
  assert.equal(attempts, 2)
  assert.equal(h.loaded[0], map)
  h.cleanup()
})

test('entering map edit mode upgrades a loaded preview cloud to full LOD', async () => {
  const calls: Array<{ name: string; options: { lod?: string; contentEpoch?: number | null } }> = []
  const preview = { mapName: '903room_v4', points: new Float32Array([1, 2, 3]), frameId: 'map', epoch: null, contentEpoch: 17, lod: 'preview' }
  const full = { ...preview, lod: 'full' }
  const h = harness(async (name, options) => {
    calls.push({ name, options })
    return full
  }, { savedMapCloud: preview, savedMapFlat: preview.points, requiredSavedMapLod: 'full' })
  await flush()
  assert.equal(calls.length, 1)
  assert.equal(calls[0].options.lod, 'full')
  assert.equal(calls[0].options.contentEpoch, 17)
  assert.equal(h.loaded[0], full)
  h.cleanup()
})

test('leaving a scene cancels retry, aborts in-flight fetch, and ignores a delayed old response', async () => {
  const failed = harness(async () => { throw new Error('offline') })
  await flush(); failed.cleanup()
  assert.equal(failed.timers.size, 0)
  let resolve!: (value: unknown) => void
  let signal: AbortSignal | undefined
  const delayed = harness((_name, options) => {
    signal = options.signal
    return new Promise(done => { resolve = done })
  })
  delayed.cleanup()
  assert.equal(signal?.aborted, true)
  resolve({ mapName: 'old' }); await flush()
  assert.equal(delayed.loaded.length, 0)
})

test('chunked saved maps refresh when focus moves past half chunk size and skip when non-chunked', async () => {
  const calls: Array<{ name: string; options: { streamChunks?: boolean; focus?: { x: number; y: number } | null } }> = []
  const loadedChunked = {
    mapName: '903room_v4', points: new Float32Array([1, 2, 3]), frameId: 'map', epoch: null,
    contentEpoch: 17, lod: 'preview', chunked: true, chunkCenter: { x: 0, y: 0 }, chunkSizeM: 20,
  }
  const hNear = harness(async (name, options) => {
    calls.push({ name, options })
    return loadedChunked
  }, { savedMapCloud: loadedChunked, savedMapFlat: loadedChunked.points, savedMapChunkFocus: { x: 9, y: 0 } })
  await flush()
  assert.equal(calls.length, 0)
  hNear.cleanup()

  const hFar = harness(async (name, options) => {
    calls.push({ name, options })
    return { ...loadedChunked, chunkCenter: { x: 12, y: 0 } }
  }, { savedMapCloud: loadedChunked, savedMapFlat: loadedChunked.points, savedMapChunkFocus: { x: 12, y: 0 } })
  await flush()
  assert.equal(calls.length, 1)
  assert.equal(calls[0].options.streamChunks, false)
  assert.deepEqual(calls[0].options.focus, { x: 12, y: 0 })
  hFar.cleanup()
})

test('consecutive pose ticks while a chunk refresh is in flight do not re-trigger or abort the fetch', () => {
  let focusEffect: ts.CallExpression | undefined
  function findFocusEffect(node: ts.Node) {
    if (ts.isCallExpression(node) && node.expression.getText(ast) === 'useEffect'
      && node.arguments[0]?.getText(ast).includes('setSavedMapChunkFocus(liveFocus)')) focusEffect = node
    ts.forEachChild(node, findFocusEffect)
  }
  findFocusEffect(ast)
  assert.ok(focusEffect)
  const focusCode = ts.transpileModule(`(${focusEffect.arguments[0].getText(ast)})()`, {
    compilerOptions: { target: ts.ScriptTarget.ES2022, module: ts.ModuleKind.CommonJS },
  }).outputText

  let savedMapChunkFocus: { x: number; y: number } | null = null
  const updates: Array<{ x: number; y: number }> = []
  const savedMapCloud = { chunked: true, chunkCenter: { x: 0, y: 0 }, chunkSizeM: 20 }
  const runTick = (robotX: number, robotY: number) => {
    runInNewContext(focusCode, {
      showSavedMapInScene: true, poseAvailable: true, requiredSavedMapLod: 'preview',
      savedMapCloud, savedMapChunkFocus, robotX, robotY, shouldRefreshMapChunks,
      setSavedMapChunkFocus: (next: { x: number; y: number }) => {
        savedMapChunkFocus = { x: next.x, y: next.y }
        updates.push(savedMapChunkFocus)
      },
    })
  }
  // Cross half chunk (11m > 10m): triggers one refresh anchor at (11, 0).
  runTick(11, 0)
  // Subsequent odometry ticks arrive while savedMapCloud.chunkCenter is still (0, 0).
  runTick(11.1, 0)
  runTick(12.5, 0)
  assert.deepEqual(updates, [{ x: 11, y: 0 }])

  // Relocalization refreshes must preserve chunk streaming and sync chunk center via shared handler.
  const drawerSource = readFileSync(new URL('../src/components/scene/SceneToolsDrawer.tsx', import.meta.url), 'utf8')
  assert.match(source, /onSavedMapLoaded=\{savedMap => \{ setSavedMapCloud\(savedMap\); setSavedMapChunkFocus\(savedMap\.chunkCenter \?\? null\) \}\}/)
  assert.equal((drawerSource.match(/await reloadSavedMapAfterReloc\(/g) ?? []).length, 2)
})

test('connection and product session changes restart saved-map loading', () => {
  const dependencies = effect!.arguments[1].getText(ast)
  assert.match(dependencies, /sseState\.connected/)
  assert.match(dependencies, /session\?\.product_session_id/)
  assert.match(dependencies, /requiredSavedMapLod/)
  assert.match(dependencies, /savedMapChunkFocus/)
})

// Bug #38: epoch mismatch refreshes map list once, 4xx stops retrying, and unchunked initial fetch ignores pose motion.
test('stops retry loops on epoch mismatch and 4xx', async () => {
  let loadMapCalls = 0
  let invalidated = 0
  const epochRef = { current: null as string | null }
  const hEpoch = harness(async () => {
    throw new MapPreviewError('地图内容已更新，请刷新地图库后重试', { code: 'epoch_mismatch' })
  }, {
    savedMapEpochRefreshRef: epochRef,
    loadMaps: () => { loadMapCalls += 1 },
    api: {
      fetchSavedMapPointCloud: async () => {
        throw new MapPreviewError('地图内容已更新，请刷新地图库后重试', { code: 'epoch_mismatch' })
      },
      invalidateCoalesced: () => { invalidated += 1 },
    },
  })
  await flush()
  assert.equal(hEpoch.timers.size, 0, 'epoch mismatch must not retry in a 1.5s loop')
  assert.equal(loadMapCalls, 1)
  assert.equal(invalidated, 1)
  hEpoch.cleanup()

  const h404 = harness(async () => {
    throw new MapPreviewError('地图点云读取失败（HTTP 404）', { status: 404, code: 'http_error' })
  })
  await flush()
  assert.equal(h404.timers.size, 0, 'non-transient 4xx must not retry forever')
  h404.cleanup()
})
