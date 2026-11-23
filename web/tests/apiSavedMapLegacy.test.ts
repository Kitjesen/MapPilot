import assert from 'node:assert/strict'
import test from 'node:test'

import { fetchSavedMapPointCloud } from '../src/services/api.ts'

const originalFetch = globalThis.fetch

test.afterEach(() => {
  globalThis.fetch = originalFetch
})

function pcdResponse() {
  return new Response('VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nPOINTS 3\nDATA ascii\n0 1 2\n3 4 5\n6 7 8\n', {
    headers: {
      'X-Lingtu-Map-Id': 'field-map',
      'X-Lingtu-Content-Epoch': '7',
      'X-Lingtu-Frame-Id': '/map',
    },
  })
}

test('saved-map scene fetches preview PCD directly as Float32Array without calling /points', async () => {
  const calls: Array<{ url: string; init?: RequestInit }> = []
  globalThis.fetch = async (input: string | URL | Request, init?: RequestInit) => {
    calls.push({ url: String(input), init })
    return pcdResponse()
  }

  const cloud = await fetchSavedMapPointCloud('field-map', { contentEpoch: 7 })

  assert.ok(cloud.points instanceof Float32Array)
  assert.deepEqual(Array.from(cloud.points), [0, 1, 2, 3, 4, 5, 6, 7, 8])
  assert.equal(cloud.frameId, 'map')
  assert.equal(cloud.epoch, null)
  assert.equal(cloud.contentEpoch, 7)
  assert.equal(cloud.lod, 'preview')
  assert.deepEqual(calls.map(c => c.url), ['/api/v1/maps/field-map/pcd?lod=preview&epoch=7'])
  assert.equal(calls[0].init?.cache, undefined)
})

test('saved-map fetch supports explicit full LOD and keeps no-store when epoch is omitted', async () => {
  const calls: Array<{ url: string; init?: RequestInit }> = []
  globalThis.fetch = async (input: string | URL | Request, init?: RequestInit) => {
    calls.push({ url: String(input), init })
    return pcdResponse()
  }

  const unversioned = await fetchSavedMapPointCloud('field-map')
  assert.equal(calls[0].url, '/api/v1/maps/field-map/pcd?lod=preview')
  assert.equal(calls[0].init?.cache, 'no-store')
  assert.equal(unversioned.lod, 'preview')

  const full = await fetchSavedMapPointCloud('field-map', { lod: 'full', contentEpoch: 7 })
  assert.equal(calls[1].url, '/api/v1/maps/field-map/pcd?lod=full&epoch=7')
  assert.equal(calls[1].init?.cache, undefined)
  assert.equal(full.lod, 'full')
  assert.ok(full.points instanceof Float32Array)
})

test('saved-map fetch refuses a PCD from another content version', async () => {
  globalThis.fetch = async () => pcdResponse()
  await assert.rejects(fetchSavedMapPointCloud('field-map', { contentEpoch: 8 }), /地图内容已更新/)
})
