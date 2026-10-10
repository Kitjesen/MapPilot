import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'
import test from 'node:test'
import { runInNewContext } from 'node:vm'
import ts from 'typescript'

import { navigationGoalQueueReady } from '../src/services/mapReadiness.ts'

function source(relativePath: string): string {
  return readFileSync(new URL(`../src/${relativePath}`, import.meta.url), 'utf8')
}

const mapViewSource = source('components/MapView.tsx')
const mapViewAst = ts.createSourceFile(
  'MapView.tsx', mapViewSource, ts.ScriptTarget.Latest, true, ts.ScriptKind.TSX,
)

function extractEnsureNavigationSession():
  (mapName: string, api: { fetchSession: () => Promise<unknown>; fetchNavigationStatus: () => Promise<unknown> }) => Promise<void> {
  let declaration: ts.VariableDeclaration | undefined
  function find(node: ts.Node) {
    if (ts.isVariableDeclaration(node) && ts.isIdentifier(node.name)
      && node.name.text === 'ensureNavigationSession') declaration = node
    ts.forEachChild(node, find)
  }
  find(mapViewAst)
  assert.ok(declaration?.initializer && ts.isArrowFunction(declaration.initializer))
  const code = ts.transpileModule(
    `const ensureNavigationSession = ${declaration.initializer.getText(mapViewAst)}; ensureNavigationSession;`,
    { compilerOptions: { target: ts.ScriptTarget.ES2022, module: ts.ModuleKind.CommonJS } },
  ).outputText
  return (mapName, api) => runInNewContext(code, { api, navigationGoalQueueReady })(mapName)
}

test('dashboard derives start and estop-reset permissions from one motion truth gate', () => {
  const app = source('App.tsx')
  assert.match(app, /evaluateMotionAction\(\s*MotionAction\.START/)
  assert.match(app, /evaluateMotionAction\(\s*MotionAction\.RESET_EMERGENCY_STOP/)
})

test('all web motion-start surfaces consume their current motion gate', () => {
  const scene = source('components/SceneView.tsx')
  const map = mapViewSource
  const chat = source('components/ChatPanel.tsx')

  assert.match(scene, /motionStartAllowed/)
  assert.match(scene, /disabled=\{[^}]*!motionStartAllowed/)
  // Map selection is a navigation-session operation. It refreshes the
  // session/status pair and checks the active map plus native admission before
  // enabling goal picking; it does not dispatch motion itself.
  assert.match(map, /api\.fetchSession\(\)/)
  assert.match(map, /api\.fetchNavigationStatus\(\)/)
  assert.match(map, /navigationGoalQueueReady\(session, mapName\)/)
  assert.match(map, /navigation\.goal_admission\.state !== 'ACCEPTING'/)
  assert.doesNotMatch(map, /if \(!motionStartAllowed\)/)
  assert.ok(chat.indexOf('if (!motionStartAllowed)') < chat.indexOf('api.sendInstruction(text)'))
})

test('map navigation admission blocks wrong maps and non-accepting runtimes before dispatch', async () => {
  const ensureNavigationSession = extractEnsureNavigationSession()
  const cases = [
    {
      name: 'wrong active map',
      session: { mode: 'navigating', env: 'real', product: 'nav', active_map: 'other', map_has_pcd: true, map_has_octomap: true },
      navigation: { goal_admission: { state: 'ACCEPTING' } },
      allowed: false,
    },
    {
      name: 'admission held',
      session: { mode: 'navigating', env: 'real', product: 'nav', active_map: 'demo', map_has_pcd: true, map_has_octomap: true },
      navigation: { goal_admission: { state: 'BLOCKED' } },
      allowed: false,
    },
    {
      name: 'active and accepting',
      session: { mode: 'navigating', env: 'real', product: 'nav', active_map: 'demo', map_has_pcd: true, map_has_octomap: true },
      navigation: { goal_admission: { state: 'ACCEPTING' } },
      allowed: true,
    },
  ]

  for (const scenario of cases) {
    let navigateCalls = 0
    const api = {
      fetchSession: async () => scenario.session,
      fetchNavigationStatus: async () => scenario.navigation,
    }
    let admitted = false
    try {
      await ensureNavigationSession('demo', api)
      admitted = true
    } catch {
      // The production callback catches this rejection and does not dispatch.
    }
    if (admitted) navigateCalls += 1
    assert.equal(admitted, scenario.allowed, scenario.name)
    assert.equal(navigateCalls, scenario.allowed ? 1 : 0, `${scenario.name}: no goal dispatch on rejection`)
  }
})

test('estop reset UI warns that an old task never resumes implicitly', () => {
  const camera = source('components/CameraFeed.tsx')
  const app = source('App.tsx')
  assert.match(camera, /onClick=\{onResetEstop\}/)
  assert.match(camera, /disabled=\{resetBusy \|\| !resetAllowed\}/)
  assert.match(camera, /estop && <div className=\{styles\.estopOverlay\}/)
  assert.match(camera, /旧任务不会自动恢复/)
  assert.match(app, /<Topbar[^>]*onStop=\{handleStop\}/)
  assert.doesNotMatch(camera, /onStop|btnStop/)
  assert.match(app, /if \(!estopResetGate\.allowed\)/)
  assert.ok(app.indexOf('if (!confirmed) return') < app.indexOf('await api.resetEstop()'))
})

test('dashboard compares received state with the current render clock, not the preceding UI tick', () => {
  const app = source('App.tsx')
  assert.match(app, /nowMs:\s*Math\.max\(nowMs, sseState\.lastTruthAt \?\? 0\)/)
  assert.doesNotMatch(app, /freshness = \{ nowMs, /)
})

test('scene preview is read-only while dispatch retains the shared motion gate', () => {
  const scene = source('components/SceneView.tsx')
  const preview = scene.slice(scene.indexOf('const handlePendingGoal ='), scene.indexOf('const handleSceneRelocalize ='))
  assert.match(preview, /if \(previewDisabledReason\)/)
  assert.doesNotMatch(preview, /canSendGoal|api\.sendGoal|showToast/)
  assert.match(preview, /window\.setTimeout\(\(\) => \{\s*void handlePendingGoal\(pendingGoal\.x, pendingGoal\.y, pendingGoal\.z\)\s*\}, 220\)/)
  assert.match(preview, /rawReason === 'empty_path'[\s\S]*?'未找到可行路线'/)
  assert.match(scene, /event\.defaultPrevented \|\| goalSendPending\) return/)
  assert.doesNotMatch(scene, /event\.defaultPrevented \|\| goalSendPending \|\| goalPreviewPending/)
  const dispatch = scene.slice(scene.indexOf('const handleConfirmGoal ='), scene.indexOf('const handleDirectedExploration ='))
  assert.ok(dispatch.indexOf('if (!canSendGoal)') < dispatch.indexOf('api.sendGoal'))
  assert.match(dispatch, /if \(!res\.ok\)/)
  assert.match(scene, /onClick=\{handleConfirmGoal\}[\s\S]*?<Navigation size=\{16\} \/> \{goalSendPending \? '提交中…' : '开始导航'\}/)
  assert.doesNotMatch(scene, />重新预览<|>预览路径</)
})
