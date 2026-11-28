import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'
import test from 'node:test'
import { runInNewContext } from 'node:vm'
import ts from 'typescript'
import * as THREE from 'three'
import {
  CHUNK_POINT_BYTES,
  decodeBinaryMapChunks,
  fetchMapChunks,
  shouldRefreshMapChunks,
  type MapChunkFocus,
  type MapChunkMeta,
} from '../src/services/mapPreview.ts'
import * as mapPreview from '../src/services/mapPreview.ts'
import { fetchSavedMapPointCloud } from '../src/services/api.ts'
import {
  createSavedMapLayer,
  createSavedMapLayerFromChunks,
  SAVED_MAP_Z_CEIL,
  SAVED_MAP_Z_FLOOR,
  updateSavedMapLayer,
} from '../src/components/scene3d/layers/savedMapLayer.ts'

const originalFetch = globalThis.fetch

test.afterEach(() => {
  globalThis.fetch = originalFetch
})

function packChunkPoints(points: Array<[number, number, number, number]>): ArrayBuffer {
  const buffer = new ArrayBuffer(points.length * CHUNK_POINT_BYTES)
  const view = new DataView(buffer)
  points.forEach(([x, y, z, intensity], index) => {
    const offset = index * CHUNK_POINT_BYTES
    view.setFloat32(offset, x, true)
    view.setFloat32(offset + 4, y, true)
    view.setFloat32(offset + 8, z, true)
    view.setFloat32(offset + 12, intensity, true)
  })
  return buffer
}

function makeChunkResponse(
  points: Array<[number, number, number, number]>,
  metaOverrides: Partial<MapChunkMeta> = {},
): Response {
  const meta: MapChunkMeta = {
    name: 'campus',
    chunked: true,
    center: { x: 0, y: 0 },
    radius_m: 30,
    chunk_size_m: 20,
    total_map_points: 180_000,
    bounds: { min: [-50, -40, -1], max: [50, 40, 6] },
    tiles_loaded: 4,
    count: points.length,
    stride: 1,
    ...metaOverrides,
  }
  return new Response(packChunkPoints(points), {
    status: 200,
    headers: {
      'Content-Type': 'application/octet-stream',
      'X-Lingtu-Map-Chunks': JSON.stringify(meta),
    },
  })
}

function makeSmallPcdResponse(mapId = 'small_room', epoch = 5): Response {
  const text = 'VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nPOINTS 2\nDATA ascii\n1 2 0.5\n3 4 1.5\n'
  return new Response(text, {
    status: 200,
    headers: {
      'X-Lingtu-Map-Id': mapId,
      'X-Lingtu-Content-Epoch': String(epoch),
      'X-Lingtu-Frame-Id': 'map',
    },
  })
}

test('decodeBinaryMapChunks unpacks little-endian <4f [x, y, z, intensity] directly into Float32Array', () => {
  const buffer = packChunkPoints([
    [1.5, -2.25, 0.5, 42],
    [Number.NaN, 0, 1, 0],
    [4.0, 3.0, 2.5, 99],
  ])
  const cloud = decodeBinaryMapChunks(buffer, {
    total_map_points: 200_000,
    bounds: { min: [-10, -20, -1], max: [30, 40, 5] },
    count: 3,
  })
  assert.ok(cloud.positions instanceof Float32Array)
  assert.deepEqual(Array.from(cloud.positions), [1.5, -2.25, 0.5, 4.0, 3.0, 2.5])
  assert.deepEqual(cloud.bounds, { min: [-10, -20, -1], max: [30, 40, 5] })
  assert.equal(cloud.sourceCount, 200_000)
  assert.deepEqual(cloud.colorRange, { min: 0.5, max: 2.5 })
})

test('createSavedMapLayerFromChunks and updateSavedMapLayer build Three.js Float32Array positions without PCD parsing', () => {
  const buffer = packChunkPoints([
    [2, 3, 1.25, 10],
    [4, -5, 2.75, 20],
  ])
  const layer = createSavedMapLayerFromChunks(buffer, SAVED_MAP_Z_FLOOR, SAVED_MAP_Z_CEIL, 0.2)
  assert.ok(layer)
  const positions = layer.geometry.getAttribute('position') as THREE.BufferAttribute
  assert.equal(positions.count, 2)
  // LingTu (x, y, z) -> Three.js (x, z, -y)
  assert.deepEqual(Array.from(positions.array), [2, 1.25, -3, 4, 2.75, 5])
  const colors = layer.geometry.getAttribute('color') as THREE.BufferAttribute
  assert.equal(colors.count, 2)
  assert.notDeepEqual(Array.from(colors.array.slice(0, 3)), Array.from(colors.array.slice(3, 6)))

  const materialBefore = layer.material
  const updated = updateSavedMapLayer(layer, new Float32Array([10, 0, 3]), SAVED_MAP_Z_FLOOR, SAVED_MAP_Z_CEIL)
  assert.equal(updated, true)
  assert.equal(layer.material, materialBefore, 'chunk refresh keeps existing GPU material')
  assert.deepEqual(Array.from(layer.geometry.getAttribute('position').array), [10, 3, 0])

  const created = createSavedMapLayer(new Float32Array([10, 0, 3]), SAVED_MAP_Z_FLOOR, SAVED_MAP_Z_CEIL)
  assert.ok(created)
  assert.deepEqual(Array.from(created.geometry.getAttribute('position').array), [10, 3, 0])

  layer.geometry.dispose()
  ;(layer.material as THREE.Material).dispose()
  created.geometry.dispose()
  ;(created.material as THREE.Material).dispose()
})

test('shouldRefreshMapChunks triggers only when focus moves strictly beyond half chunk size', () => {
  const origin: MapChunkFocus = { x: 10, y: 20 }
  assert.equal(shouldRefreshMapChunks(null, origin, 20), true)
  assert.equal(shouldRefreshMapChunks(origin, null, 20), false)
  assert.equal(shouldRefreshMapChunks(origin, { x: 19.9, y: 20 }, 20), false)
  assert.equal(shouldRefreshMapChunks(origin, { x: 20.0, y: 20 }, 20), false)
  assert.equal(shouldRefreshMapChunks(origin, { x: 16, y: 28 }, 20), false, 'exact 10m diagonal stays within threshold')
  assert.equal(shouldRefreshMapChunks(origin, { x: 20.05, y: 20 }, 20), true)
  assert.equal(shouldRefreshMapChunks(origin, { x: 18, y: 27 }, 20), true)
  assert.equal(shouldRefreshMapChunks(origin, { x: 18.1, y: 20 }, 16), true, 'respects custom chunk_size_m')
})

test('fetchMapChunks decodes binary chunks, recenters offset maps, and returns null on 404 chunks_not_available', async () => {
  const urls: string[] = []
  globalThis.fetch = async (input: string | URL | Request) => {
    const url = String(input)
    urls.push(url)
    if (url.includes('x=0&y=0')) {
      return makeChunkResponse([], {
        name: 'offset_campus',
        center: { x: 0, y: 0 },
        bounds: { min: [80, 40, 0], max: [120, 60, 4] },
        count: 0,
      })
    }
    return makeChunkResponse([[100, 50, 1.5, 5]], {
      name: 'offset_campus',
      center: { x: 100, y: 50 },
      bounds: { min: [80, 40, 0], max: [120, 60, 4] },
    })
  }

  const chunked = await fetchMapChunks('offset_campus')
  assert.ok(chunked)
  assert.deepEqual(urls, [
    '/api/v1/maps/offset_campus/chunks?x=0&y=0&radius=30&max_points=60000&format=binary',
    '/api/v1/maps/offset_campus/chunks?x=100&y=50&radius=30&max_points=60000&format=binary',
  ])
  assert.deepEqual(Array.from(chunked.cloud.positions), [100, 50, 1.5])
  assert.deepEqual(chunked.meta.center, { x: 100, y: 50 })

  globalThis.fetch = async () => new Response(
    JSON.stringify({ detail: { reason_code: 'chunks_not_available', message: 'Spatial chunks are not built yet.' } }),
    { status: 404, headers: { 'Content-Type': 'application/json' } },
  )
  assert.equal(await fetchMapChunks('small_room', { focus: { x: 1, y: 2 } }), null)
})

test('fetchSavedMapPointCloud falls back cleanly to PCD on HTTP 404 chunks_not_available', async () => {
  const urls: string[] = []
  globalThis.fetch = async (input: string | URL | Request) => {
    const url = String(input)
    urls.push(url)
    if (url.includes('/chunks?')) {
      return new Response(
        JSON.stringify({ detail: { reason_code: 'chunks_not_available' } }),
        { status: 404, headers: { 'Content-Type': 'application/json' } },
      )
    }
    return makeSmallPcdResponse('small_room', 5)
  }

  const cloud = await fetchSavedMapPointCloud('small_room', {
    lod: 'preview',
    contentEpoch: 5,
    streamChunks: true,
    focus: { x: 1, y: 2 },
  })
  assert.deepEqual(urls, [
    '/api/v1/maps/small_room/chunks?x=1&y=2&radius=30&max_points=60000&format=binary',
    '/api/v1/maps/small_room/pcd?lod=preview&epoch=5',
  ])
  assert.equal(cloud.chunked, false)
  assert.deepEqual(Array.from(cloud.points), [1, 2, 0.5, 3, 4, 1.5])
})

function mountSavedCloudHook() {
  const source = readFileSync(new URL('../src/hooks/useSavedCloud.ts', import.meta.url), 'utf8')
  const transpiled = ts.transpileModule(
    source.replaceAll('import.meta.url', JSON.stringify('https://local.test/useSavedCloud.ts')),
    { compilerOptions: { module: ts.ModuleKind.CommonJS, target: ts.ScriptTarget.ES2022 } },
  ).outputText
  const states: unknown[] = []
  const effects: Array<{ deps: unknown[]; cleanup?: () => void }> = []
  let stateCursor = 0
  let effectCursor = 0
  let pendingEffects: Array<() => void> = []
  const timers = new Map<number, () => void>()
  let timerSeq = 0
  const sameDeps = (a: unknown[], b: unknown[]) => a.length === b.length && a.every((v, i) => Object.is(v, b[i]))
  const exports: Partial<typeof import('../src/hooks/useSavedCloud.ts')> = {}
  runInNewContext(transpiled, {
    exports,
    AbortController,
    Map,
    URL,
    setTimeout: (cb: () => void) => { timers.set(++timerSeq, cb); return timerSeq },
    clearTimeout: (id: number) => timers.delete(id),
    require: (name: string) => {
      if (name === 'react') {
        return {
          useState: (initial: unknown) => {
            const slot = stateCursor++
            if (!(slot in states)) states[slot] = typeof initial === 'function' ? initial() : initial
            return [states[slot], (update: unknown) => {
              states[slot] = typeof update === 'function' ? update(states[slot]) : update
            }]
          },
          useEffect: (effect: () => void | (() => void), deps: unknown[]) => {
            const slot = effectCursor++
            const prev = effects[slot]
            if (prev && sameDeps(prev.deps, deps)) return
            pendingEffects.push(() => {
              prev?.cleanup?.()
              effects[slot] = { deps, cleanup: effect() || undefined }
            })
          },
        }
      }
      if (name.endsWith('/mapPreview.ts')) return mapPreview
      throw new Error(`Unexpected import: ${name}`)
    },
  })
  assert.ok(exports.useSavedCloud)
  const hook = exports.useSavedCloud
  const render = (
    name: string | undefined,
    epoch: number | null | undefined,
    enabled: boolean,
    options?: Parameters<typeof hook>[3],
  ) => {
    let value!: ReturnType<typeof hook>
    for (let pass = 0; pass < 4; pass++) {
      stateCursor = 0
      effectCursor = 0
      pendingEffects = []
      value = hook(name, epoch, enabled, options)
      if (pendingEffects.length === 0) break
      const toRun = pendingEffects
      pendingEffects = []
      toRun.forEach(run => run())
    }
    return value
  }
  return {
    render,
    flushTimers: async () => {
      const pending = [...timers.values()]
      timers.clear()
      pending.forEach(cb => cb())
      for (let i = 0; i < 6; i++) await new Promise<void>(resolve => setImmediate(resolve))
    },
    cleanup: () => effects.forEach(effect => effect.cleanup?.()),
  }
}

test('useSavedCloud streams binary chunks, preserves in-flight refresh across moving focus ticks, and falls back on 404', async () => {
  const urls: string[] = []
  const signals: AbortSignal[] = []
  let releaseRefresh: ((value: Response) => void) | null = null
  globalThis.fetch = async (input: string | URL | Request, init?: RequestInit) => {
    const url = String(input)
    urls.push(url)
    if (init?.signal) signals.push(init.signal)
    if (url.includes('/maps/big_park/chunks?')) {
      const parsed = new URL(url, 'http://localhost')
      const cx = Number(parsed.searchParams.get('x'))
      const cy = Number(parsed.searchParams.get('y'))
      if (cx === 11) {
        return new Promise<Response>(resolve => {
          releaseRefresh = resolve
        })
      }
      return makeChunkResponse([[cx, cy, 1.0, 5]], {
        name: 'big_park',
        center: { x: cx, y: cy },
        chunk_size_m: 20,
      })
    }
    if (url.includes('/maps/small_room/chunks?')) {
      return new Response(
        JSON.stringify({ detail: { reason_code: 'chunks_not_available' } }),
        { status: 404, headers: { 'Content-Type': 'application/json' } },
      )
    }
    return makeSmallPcdResponse('small_room', 5)
  }

  const h = mountSavedCloudHook()
  try {
    h.render('big_park', 1, true, { focus: { x: 0, y: 0 }, lod: 'preview' })
    // Moving slightly before the 160ms debounce fires must not cancel/re-trigger the initial fetch.
    h.render('big_park', 1, true, { focus: { x: 0.4, y: 0 }, lod: 'preview' })
    await h.flushTimers()
    let state = h.render('big_park', 1, true, { focus: { x: 0.4, y: 0 }, lod: 'preview' })
    assert.equal(state.status, 'ready')
    assert.equal(state.chunked, true)
    assert.deepEqual(Array.from(state.cloud.positions), [0, 0, 1])
    assert.equal(urls.length, 1)

    // Focus move <= 10m (half of 20m chunk) must not trigger a refetch.
    h.render('big_park', 1, true, { focus: { x: 9.5, y: 0 }, lod: 'preview' })
    await h.flushTimers()
    assert.equal(urls.length, 1)

    // Focus move > 10m triggers one chunk refresh; consecutive ticks while in flight must NOT abort it.
    h.render('big_park', 1, true, { focus: { x: 11, y: 0 }, lod: 'preview' })
    await h.flushTimers()
    assert.equal(urls.length, 2)
    assert.match(urls[1], /x=11&y=0/)
    assert.equal(signals[1]?.aborted, false)

    h.render('big_park', 1, true, { focus: { x: 11.2, y: 0 }, lod: 'preview' })
    h.render('big_park', 1, true, { focus: { x: 12.5, y: 0 }, lod: 'preview' })
    assert.equal(urls.length, 2)
    assert.equal(signals[1]?.aborted, false, 'consecutive pose ticks must not abort in-flight chunk refresh')

    releaseRefresh!(makeChunkResponse([[11, 0, 1.0, 5]], {
      name: 'big_park',
      center: { x: 11, y: 0 },
      chunk_size_m: 20,
    }))
    await h.flushTimers()
    state = h.render('big_park', 1, true, { focus: { x: 12.5, y: 0 }, lod: 'preview' })
    assert.equal(state.status, 'ready')
    assert.deepEqual(Array.from(state.cloud.positions), [11, 0, 1])

    // Small map 404 falls back to PCD and never re-requests chunks on subsequent movement.
    urls.length = 0
    h.render('small_room', 5, true, { focus: { x: 0, y: 0 }, lod: 'preview' })
    await h.flushTimers()
    state = h.render('small_room', 5, true, { focus: { x: 0, y: 0 }, lod: 'preview' })
    assert.equal(state.status, 'ready')
    assert.equal(state.chunked, false)
    assert.deepEqual(urls, [
      '/api/v1/maps/small_room/chunks?x=0&y=0&radius=30&max_points=60000&format=binary',
      '/api/v1/maps/small_room/pcd?lod=preview&epoch=5',
    ])
    h.render('small_room', 5, true, { focus: { x: 25, y: 0 }, lod: 'preview' })
    await h.flushTimers()
    assert.equal(urls.length, 2)
  } finally {
    h.cleanup()
  }
})
