import assert from 'node:assert/strict'
import test from 'node:test'

import { decodePcdBuffer, fetchMapPreview } from '../src/services/mapPreview.ts'

const originalFetch = globalThis.fetch

test.afterEach(() => {
  globalThis.fetch = originalFetch
})

function response(headers: Record<string, string>) {
  return new Response(new Uint8Array([1, 2, 3]), { headers })
}

test('saved-map preview keys HTTP cache by epoch and drops no-store when epoch is supplied', async () => {
  const calls: Array<{ url: string; init?: RequestInit }> = []
  globalThis.fetch = async (input, init) => {
    calls.push({ url: String(input), init })
    return response({
      'X-Lingtu-Map-Id': 'office',
      'X-Lingtu-Content-Epoch': '7',
      'X-Lingtu-Frame-Id': 'map',
    })
  }

  const full = await fetchMapPreview('office', 7)
  assert.equal(full.mapId, 'office')
  assert.equal(full.contentEpoch, 7)
  assert.equal(full.frameId, 'map')
  assert.equal(calls[0].url, '/api/v1/maps/office/pcd?lod=full&epoch=7')
  assert.equal(calls[0].init?.cache, undefined)

  await fetchMapPreview('office', 7, undefined, 'preview')
  assert.equal(calls[1].url, '/api/v1/maps/office/pcd?lod=preview&epoch=7')
  assert.equal(calls[1].init?.cache, undefined)
})

test('saved-map preview keeps cache no-store when no epoch is supplied', async () => {
  const calls: Array<{ url: string; init?: RequestInit }> = []
  globalThis.fetch = async (input, init) => {
    calls.push({ url: String(input), init })
    return response({
      'X-Lingtu-Map-Id': 'office',
      'X-Lingtu-Content-Epoch': '11',
      'X-Lingtu-Frame-Id': 'map',
    })
  }

  const preview = await fetchMapPreview('office')
  assert.equal(preview.contentEpoch, 11)
  assert.equal(calls[0].url, '/api/v1/maps/office/pcd')
  assert.equal(calls[0].init?.cache, 'no-store')

  await fetchMapPreview('office', null, undefined, 'preview')
  assert.equal(calls[1].url, '/api/v1/maps/office/pcd?lod=preview')
  assert.equal(calls[1].init?.cache, 'no-store')
})

test('saved-map preview rejects another map or content version before exposing bytes', async () => {
  globalThis.fetch = async () => response({
    'X-Lingtu-Map-Id': 'other',
    'X-Lingtu-Content-Epoch': '7',
    'X-Lingtu-Frame-Id': 'map',
  })
  await assert.rejects(fetchMapPreview('office', 7), /已切换/)

  globalThis.fetch = async () => response({
    'X-Lingtu-Map-Id': 'office',
    'X-Lingtu-Content-Epoch': '8',
    'X-Lingtu-Frame-Id': 'map',
  })
  await assert.rejects(fetchMapPreview('office', 7), /已更新/)
})

test('saved-map preview rejects responses without identity headers', async () => {
  globalThis.fetch = async () => response({})
  await assert.rejects(fetchMapPreview('office'), /缺少 X-Lingtu-Map-Id/)
})

test('saved-map preview rejects zero and invalid native content versions', async () => {
  for (const epoch of ['0', '-1', 'NaN', '1.5']) {
    globalThis.fetch = async () => response({
      'X-Lingtu-Map-Id': 'office',
      'X-Lingtu-Content-Epoch': epoch,
      'X-Lingtu-Frame-Id': 'map',
    })
    await assert.rejects(fetchMapPreview('office'), /缺少有效的地图内容/)
  }
})

test('decodePcdBuffer returns a Float32Array cloud with bounds and source count', async () => {
  const text = 'VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nPOINTS 2\nDATA ascii\n1 2 3\n4 5 6\n'
  const buffer = new TextEncoder().encode(text).buffer
  const cloud = await decodePcdBuffer(buffer)
  assert.ok(cloud.positions instanceof Float32Array)
  assert.deepEqual(Array.from(cloud.positions), [1, 2, 3, 4, 5, 6])
  assert.deepEqual(cloud.bounds, { min: [1, 2, 3], max: [4, 5, 6] })
  assert.equal(cloud.sourceCount, 2)
})
