import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'
import test from 'node:test'
import { resetAllLayouts } from '../src/components/floatingWidgetLayout.ts'

const settings = readFileSync(new URL('../src/components/SettingsMenu.tsx', import.meta.url), 'utf8')

test('global settings uses 4 clean tabs without map hijack or top-level diagnostics', () => {
  const topbar = readFileSync(new URL('../src/components/Topbar.tsx', import.meta.url), 'utf8')
  const app = readFileSync(new URL('../src/App.tsx', import.meta.url), 'utf8')
  assert.match(topbar, /const observe = isObservationMode\(\)/)
  assert.match(topbar, /name="lingtu-menu"/)
  assert.doesNotMatch(topbar, /WORKSPACE_PAGES|workspaceMenu|workspaceTrigger/)
  for (const tab of ['map', 'slam', 'dataflow', 'planner']) assert.doesNotMatch(topbar, new RegExp(`key: '${tab}'`))
  assert.match(app, /className="mode-switcher-bar"/)
  for (const section of ['general', 'assistant', 'devices', 'system']) {
    assert.match(settings, new RegExp(`value: '${section}'`))
  }
  assert.doesNotMatch(settings, /value: 'map'|value: 'diagnostics'|value: 'sensors'|SurfaceSettings|NoGoSettings/)
  assert.doesNotMatch(topbar, /debug_nav|role="tablist"|>LingTu</)
  assert.doesNotMatch(settings, /WORKSPACE_PAGES|onNavigateTab|authLogin|authCheck|Sign Out|OtaModal|alert\(|localStorage\.clear\(/)
})

test('system settings read real health, gate engineering tools behind debug=1 and offer diagnostic pack download', () => {
  assert.match(settings, /api\.fetchHealth\(\)/)
  assert.match(settings, /error && <p[^>]+role="alert"/)
  assert.match(settings, /snapshot\?\.data\.modules/)
  assert.match(settings, /snapshot\?\.data\.issues/)
  assert.match(settings, /snapshot\?\.data\.advisories/)
  assert.match(settings, /Motion blocked/)
  assert.match(settings, /snapshot\.receivedAt\.toLocaleTimeString/)
  assert.match(settings, /<a[^>]+href="\/api\/v1\/diagnostic_pack" download>/)
  assert.match(settings, /<RecordingPanel/)
  assert.match(settings, /get\('debug'\) === '1'/)
  assert.match(settings, /debug && <code>\{issue\.code\}<\/code>/)
  assert.match(settings, /'nav\.commands': \['Nav control', '导航控制'\]/)
  assert.match(settings, /'nav\.goals': \['Goal dispatch', '目标调度'\]/)
  assert.doesNotMatch(settings, /setInterval|Already up to date|currentVersion|currentCommit/)
})

test('keyboard focus stays inside settings including the download link', () => {
  assert.match(settings, /button:not\(:disabled\), a\[href\]/)
  assert.match(settings, /previousFocus\?\.focus\(\)/)
  assert.match(settings, /document\.removeEventListener\('keydown', onKey\)/)
})

test('reset layout refreshes the page without erasing theme or language preferences', () => {
  const previousStorage = Object.getOwnPropertyDescriptor(globalThis, 'localStorage')
  const previousWindow = Object.getOwnPropertyDescriptor(globalThis, 'window')
  const saved = new Map([
    ['lingtu-widget-layouts-v4', '{}'], ['lingtu-widget-layouts-v3', '{}'],
    ['lingtu-theme', 'dark'], ['lingtu-locale', 'zh'],
  ])
  let reloads = 0
  Object.defineProperty(globalThis, 'localStorage', { configurable: true, value: {
    removeItem: (key: string) => saved.delete(key),
  } })
  Object.defineProperty(globalThis, 'window', { configurable: true, value: {
    location: { reload: () => { reloads += 1 } },
  } })
  try {
    resetAllLayouts()
    assert.deepEqual([...saved], [['lingtu-theme', 'dark'], ['lingtu-locale', 'zh']])
    assert.equal(reloads, 1)
  } finally {
    if (previousStorage) Object.defineProperty(globalThis, 'localStorage', previousStorage)
    else Reflect.deleteProperty(globalThis, 'localStorage')
    if (previousWindow) Object.defineProperty(globalThis, 'window', previousWindow)
    else Reflect.deleteProperty(globalThis, 'window')
  }
})
