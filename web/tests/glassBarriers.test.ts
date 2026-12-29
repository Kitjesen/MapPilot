import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'
import { createRequire } from 'node:module'
import test from 'node:test'
import { runInNewContext } from 'node:vm'
import * as React from 'react'
import { renderToStaticMarkup } from 'react-dom/server'
import * as THREE from 'three'
import ts from 'typescript'
import {
  deleteGlassBarrier,
  fetchGlassBarriers,
  putGlassBarrier,
  type GlassBarrier,
} from '../src/services/glassBarriers.ts'
import { createGlassBarrierLayer } from '../src/components/scene3d/layers/glassBarrierLayer.ts'

const require = createRequire(import.meta.url)

const wall: GlassBarrier = {
  id: 'glass_w1',
  kind: 'wall',
  p0: [1, 2],
  p1: [4, 6],
  z_min: 0.1,
  z_max: 2.3,
  source: 'lidar_auto',
}

const door: GlassBarrier = {
  id: 'glass_d1',
  kind: 'door',
  p0: [4, 6],
  p1: [5.2, 6],
  z_min: 0,
  z_max: 2.2,
  source: 'camera_door',
}

const saved = {
  map_id: 'office',
  content_epoch: 18,
  frame_id: 'map',
  barriers: [wall, door],
}

test('glass barrier API supports fetch, wall-to-door toggle PUT, DELETE, and 404 fallback', async () => {
  const previous = globalThis.fetch
  const calls: Array<{ path: string; init?: RequestInit }> = []
  try {
    globalThis.fetch = async (input, init) => {
      calls.push({ path: String(input), init })
      return new Response(JSON.stringify(saved))
    }
    assert.deepEqual(await fetchGlassBarriers('office'), saved)

    const toggled: GlassBarrier = { ...wall, kind: 'door' }
    await putGlassBarrier('office', 18, toggled)
    await deleteGlassBarrier('office', 19, 'glass_d1')

    assert.equal(calls[0].path, '/api/v1/maps/office/glass')
    assert.equal(calls[1].path, '/api/v1/maps/office/glass')
    assert.equal(calls[1].init?.method, 'PUT')
    assert.deepEqual(JSON.parse(String(calls[1].init?.body)), {
      expected_content_epoch: 18,
      barrier: toggled,
    })
    assert.equal(calls[2].path, '/api/v1/maps/office/glass/glass_d1?expected_content_epoch=19')
    assert.equal(calls[2].init?.method, 'DELETE')

    globalThis.fetch = async () => new Response('not found', { status: 404 })
    assert.deepEqual(await fetchGlassBarriers('legacy_map'), {
      map_id: 'legacy_map',
      content_epoch: 0,
      frame_id: 'map',
      barriers: [],
    })
  } finally {
    globalThis.fetch = previous
  }
})

test('glass barrier fetch rejects mismatched map identity and invalid geometry', async () => {
  const previous = globalThis.fetch
  try {
    for (const invalid of [
      { ...saved, map_id: 'other' },
      { ...saved, content_epoch: 0 },
      { ...saved, barriers: [{ ...wall, kind: 'window' }] },
      { ...saved, barriers: [{ ...wall, z_min: 2.5, z_max: 2.0 }] },
    ]) {
      globalThis.fetch = async () => new Response(JSON.stringify(invalid))
      await assert.rejects(fetchGlassBarriers('office'), /玻璃隔断数据异常/)
    }
    globalThis.fetch = async () => new Response(
      JSON.stringify({ success: false, message: '版本已过期' }),
      { status: 409 },
    )
    await assert.rejects(putGlassBarrier('office', 18, wall), /版本已过期/)
  } finally {
    globalThis.fetch = previous
  }
})

test('glass barrier 3D layer maps coordinates, rotates wall/door panels, and distinguishes doors', () => {
  const degenerate: GlassBarrier = { id: 'tiny', kind: 'wall', p0: [0, 0], p1: [0.01, 0], z_min: 0, z_max: 2 }
  const layer = createGlassBarrierLayer([wall, door, degenerate])
  assert.equal(layer.name, 'glass-barriers')
  assert.equal(layer.children.length, 2)

  const wallMesh = layer.children[0] as THREE.Mesh<THREE.BoxGeometry, THREE.MeshBasicMaterial>
  assert.equal(wallMesh.name, 'wall:glass_w1')
  assert.deepEqual(wallMesh.position.toArray(), [2.5, 1.2, -4])
  assert.ok(Math.abs(wallMesh.rotation.y - Math.atan2(4, 3)) < 1e-9)
  assert.ok(Math.abs(wallMesh.geometry.parameters.width - 5) < 1e-9)
  assert.ok(Math.abs(wallMesh.geometry.parameters.height - 2.2) < 1e-9)
  assert.equal(wallMesh.material.color.getHex(), 0x38bdf8)
  assert.equal(wallMesh.children.length, 1) // Solid outline only

  const doorMesh = layer.children[1] as THREE.Mesh<THREE.BoxGeometry, THREE.MeshBasicMaterial>
  assert.equal(doorMesh.name, 'door:glass_d1')
  assert.equal(doorMesh.material.color.getHex(), 0x10b981)
  assert.equal(doorMesh.children.length, 2) // Dashed outline + cross-diagonal
  const doorOutline = doorMesh.children[0] as THREE.LineSegments
  assert.ok(doorOutline.material instanceof THREE.LineDashedMaterial)

  layer.traverse(object => {
    const drawable = object as THREE.Mesh
    drawable.geometry?.dispose()
    if (drawable.material) {
      for (const material of Array.isArray(drawable.material) ? drawable.material : [drawable.material]) {
        material.dispose()
      }
    }
  })
})

test('GlassBarrierSettings renders wall/door counts, toggle buttons, and hides mutations in readOnly mode', () => {
  const source = readFileSync(new URL('../src/components/GlassBarrierSettings.tsx', import.meta.url), 'utf8')
  const exports: Record<string, unknown> = {}
  runInNewContext(ts.transpileModule(source, { compilerOptions: {
    target: ts.ScriptTarget.ES2022,
    module: ts.ModuleKind.CommonJS,
    jsx: ts.JsxEmit.ReactJSX,
  } }).outputText, {
    exports,
    require: (name: string) => {
      if (name === '../hooks/useGlassBarriers.ts') {
        return { useGlassBarriers: () => ({ map: saved, refresh() {} }) }
      }
      if (name === '../services/glassBarriers.ts') return {}
      if (name === '../services/api.ts') return { makeRequestId: (prefix: string) => `${prefix}-test` }
      if (name === './MapProgress.tsx') return { MapProgress: () => null }
      if (name.endsWith('.css')) return { default: {} }
      return require(name)
    },
  })
  const Component = exports.GlassBarrierSettings as React.ComponentType<Record<string, unknown>>

  const editableHtml = renderToStaticMarkup(React.createElement(Component, {
    map: { name: 'office', contentEpoch: 18, active: true, readOnly: false, onChanged() {} },
    editing: false,
    defaultOpen: true,
  }))
  assert.match(editableHtml, /玻璃隔断/)
  assert.match(editableHtml, /1 墙 · 1 门/)
  assert.match(editableHtml, /玻璃墙/)
  assert.match(editableHtml, /玻璃门/)
  assert.match(editableHtml, /转为玻璃门/)
  assert.match(editableHtml, /转为玻璃墙/)
  assert.match(editableHtml, /新增玻璃/)
  assert.doesNotMatch(editableHtml, /glass\.json|content_epoch|RPC|SegFormer/i)
  assert.doesNotMatch(editableHtml, /<button[^>]*disabled[^>]*>转为玻璃门/)

  const readOnlyHtml = renderToStaticMarkup(React.createElement(Component, {
    map: { name: 'office', contentEpoch: 18, active: false, readOnly: true, onChanged() {} },
    editing: false,
    defaultOpen: true,
  }))
  assert.match(readOnlyHtml, /1 墙 · 1 门/)
  assert.doesNotMatch(readOnlyHtml, /转为玻璃门|新增玻璃/)
})
