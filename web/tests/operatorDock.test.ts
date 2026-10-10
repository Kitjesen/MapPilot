import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'
import test from 'node:test'

const source = readFileSync(new URL('../src/components/Topbar.tsx', import.meta.url), 'utf8')
const css = readFileSync(new URL('../src/components/Topbar.module.css', import.meta.url), 'utf8')

test('operator dock can move, collapse to a circle, and retain a visible stop control', () => {
  assert.match(source, /data-dock-drag/)
  assert.match(source, /onPointerMove=\{moveDrag\}/)
  assert.match(source, /setCollapsed\(true\)/)
  assert.match(source, /const \[collapsed, setCollapsed\] = useState\(true\)/)
  assert.match(source, /className=\{styles\.collapsedStop\}/)
  assert.match(source, /loadLayouts\(\)/)
  assert.match(source, /saveLayouts\(/)
  assert.match(source, /else if \(collapsed\) setCollapsed\(false\)/)
  assert.match(source, /onPointerEnter=\{\(\) => \{ if \(collapsed\) setHoverPreview\(true\) \}\}/)
  assert.match(source, /id="scene-actions-slot"/)
  assert.match(css, /\.collapsed \{[^}]*border-radius: 50%/)
  assert.match(css, /backdrop-filter: blur\(20px\)/)
})

test('operator dock keeps the LingTu mark and gives the logo a visible scene action', () => {
  assert.match(source, /<Navigation size=\{21\} strokeWidth=\{1\.8\} aria-hidden="true" \/>/)
  assert.match(source, /if \(activeTab === 'scene'\) setCollapsed\(true\)/)
})
