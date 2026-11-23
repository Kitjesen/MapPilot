import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'
import test from 'node:test'

const html = readFileSync(new URL('../index.html', import.meta.url), 'utf8')
const sceneSource = readFileSync(new URL('../src/components/SceneView.tsx', import.meta.url), 'utf8')
const inspectorSource = readFileSync(new URL('../src/components/scene/SceneInspector.tsx', import.meta.url), 'utf8')
const goalCardSource = readFileSync(new URL('../src/components/scene/GoalConfirmCard.tsx', import.meta.url), 'utf8')
const topbarSource = readFileSync(new URL('../src/components/Topbar.tsx', import.meta.url), 'utf8')

test('operator page uses the short LingTu title', () => {
  assert.match(html, /<title>LingTu<\/title>/)
})

test('technical control values stay available without crowding the main status view', () => {
  assert.match(inspectorSource, /<div className=\{styles\.metricRow\}><span>导航<\/span>/)
  assert.match(inspectorSource, /<summary>安全状态<\/summary>/)
  assert.match(inspectorSource, /!sseState\.connected \? \(\s*<div className=\{styles\.statusWaiting\}/)
  assert.match(inspectorSource, /sseState\.connected \? missionStateLabel : '未连接'/)
  assert.match(inspectorSource, /className=\{styles\.statusValue\} data-state=\{navigationView\.motion\.observation\.state\}/)
  assert.match(inspectorSource, /navigationView\.control\.label/)
  assert.match(inspectorSource, /navigationView\.motion\.permission\.label/)
  assert.match(inspectorSource, /navigationView\.motion\.stopConfirmation\.label/)
  assert.match(inspectorSource, /sensorDiagnosticsVisible && \(\s*<section className=\{styles\.statCard\} aria-label="雷达与定位">/)
  assert.match(inspectorSource, /label="雷达诊断"/)
  assert.doesNotMatch(inspectorSource, /styles\.controlSummary/)
})

test('scene actions live in the floating dock instead of duplicating in the canvas header', () => {
  assert.match(sceneSource, /const sceneDockControls = \(/)
  assert.match(sceneSource, /createPortal\(sceneDockControls, sceneDockTarget\)/)
  assert.match(topbarSource, /id="scene-actions-slot"/)
  assert.equal([...sceneSource.matchAll(/<span>开始建图<\/span>/g)].length, 1)
  assert.match(goalCardSource, /pendingGoal\.z\.toFixed\(2\)/)
})

test('canvas header does not show generic scene and environment labels', () => {
  assert.doesNotMatch(sceneSource, /现场地图/)
  assert.doesNotMatch(sceneSource, /当前环境/)
})

test('layers use a grouped settings surface with explicit point-size feedback', () => {
  assert.match(inspectorSource, /className=\{styles\.layerSection\}/)
  assert.match(inspectorSource, /<output>\{pointSize\.toFixed\(2\)\}<\/output>/)
  assert.match(inspectorSource, /aria-label="点云大小"/)
})
