import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'
import { createRequire } from 'node:module'
import test from 'node:test'
import { runInNewContext } from 'node:vm'
import { createElement, type ComponentType } from 'react'
import { renderToStaticMarkup } from 'react-dom/server'
import ts from 'typescript'

const sceneSource = readFileSync(
  new URL('../src/components/SceneView.tsx', import.meta.url),
  'utf8',
)
const hudSource = readFileSync(
  new URL('../src/components/scene/SceneHud.tsx', import.meta.url),
  'utf8',
)
const inspectorSource = readFileSync(
  new URL('../src/components/scene/SceneInspector.tsx', import.meta.url),
  'utf8',
)
const drawerSource = readFileSync(
  new URL('../src/components/scene/SceneToolsDrawer.tsx', import.meta.url),
  'utf8',
)
const formatSource = readFileSync(
  new URL('../src/components/scene/sceneFormat.ts', import.meta.url),
  'utf8',
)
const sceneStyles = readFileSync(
  new URL('../src/components/SceneView.module.css', import.meta.url),
  'utf8',
)

test('robot status normalizes negative zero before rendering telemetry', () => {
  assert.match(formatSource, /normalizeDisplayZero/)
  assert.doesNotMatch(sceneSource, /displayRobot[XY]\s*=.*?\.toFixed\(2\)/)
})

test('robot status presents session mileage as secondary telemetry without placeholder signal', () => {
  assert.match(hudSource, /session_distance_m/)
  assert.match(hudSource, />里程<\/span><strong>\{distance\}/)
  assert.doesNotMatch(hudSource, />信号<\/span>/)
})

test('scene uses live navigation status without legacy mission summaries', () => {
  assert.match(sceneSource, /navigationStatus = liveNavigationStatus\(sseState, localNowS\)/)
  assert.match(sceneSource, /presentNavigationStatus\(navigationStatus, locale\)/)
  assert.doesNotMatch(sceneSource, /navigationView\.summary/)
  assert.doesNotMatch(sceneSource, /missionStatus/)
  assert.doesNotMatch(sceneSource, /navigationStatus\?\.target/)
})

test('scene inspector is a pure 3D layers popover without diagnostics or tools tabs', () => {
  assert.match(inspectorSource, /aria-label="图层"/)
  assert.match(inspectorSource, /显示内容/)
  assert.match(inspectorSource, /点云外观/)
  assert.match(inspectorSource, /<summary>更多图层<\/summary>/)
  assert.equal((inspectorSource.match(/<details\b/g) ?? []).length, 1)
  assert.doesNotMatch(inspectorSource, /role="tablist"|scene-tab-status|scene-tab-tools|雷达诊断|图例与操作|传感器频率|formatHz/)
  assert.match(inspectorSource, /new URLSearchParams\(window\.location\.search\)\.get\('debug'\) === '1'/)
  assert.match(sceneStyles, /\.sceneView \[hidden\] \{\s*display: none !important;\s*\}/)
})

test('the canvas click that dismisses a menu cannot select a goal, while the next click can', () => {
  const downBody = sceneSource.match(/onPointerDownCapture=\{event => \{([\s\S]*?)\}\}/)?.[1]
  const upBody = sceneSource.match(/onMouseUpCapture=\{event => \{([\s\S]*?)\}\}/)?.[1]
  assert.ok(downBody)
  assert.ok(upBody)
  const down = new Function('document', 'dismissOnlyCanvasClick', 'event', downBody.replace('<HTMLDetailsElement>', '').replace(' as Node', ''))
  const up = new Function('event', 'dismissOnlyCanvasClick', upBody)
  const ref = { current: false }
  const insideMenu = {}
  const menu = { open: true, contains: (target: unknown) => target === insideMenu }
  const document = { querySelectorAll: (selector: string) => {
    assert.equal(selector, 'details[name="lingtu-menu"][open]')
    return menu.open ? [menu] : []
  } }
  const stopped = { down: 0, up: 0 }
  const event = { target: {}, shiftKey: true, preventDefault() {} }
  const downEvent = { ...event, stopPropagation() { stopped.down++ } }
  const upEvent = { ...event, stopPropagation() { stopped.up++ } }
  down(document, ref, downEvent)
  assert.equal(menu.open, false, 'canvas pointerdown must close the open menu')
  up(upEvent, ref)
  assert.deepEqual(stopped, { down: 1, up: 1 }, 'dismissal consumes both the gesture start and goal-selecting mouseup')
  down(document, ref, downEvent)
  up(upEvent, ref)
  assert.deepEqual(stopped, { down: 1, up: 1 }, 'the next ordinary or Shift click must propagate normally')
  menu.open = true
  down(document, ref, downEvent)
  assert.equal(menu.open, false)
  up(upEvent, ref)
  assert.deepEqual(stopped, { down: 2, up: 2 }, 'touch-generated compatibility mouseup follows the same pointerdown guard')
  menu.open = true
  down(document, ref, { ...downEvent, target: insideMenu })
  assert.equal(menu.open, true, 'controls inside the open view menu must remain clickable')
  up(upEvent, ref)
  assert.deepEqual(stopped, { down: 2, up: 2 }, 'a click inside the menu is not a canvas dismissal')
})

test('scene retains operational controls and single relocalization action without backend jargon', () => {
  assert.match(sceneSource, /setSaveModalOpen\(true\)/)
  assert.doesNotMatch(drawerSource, /handleRestartLocalization/)
  assert.match(drawerSource, /handleGlobalRelocalize/)
  assert.match(drawerSource, /handleRelocalize/)
  assert.match(drawerSource, /自动重定位/)
  assert.doesNotMatch(drawerSource, /PCD 路径/)
  assert.doesNotMatch(sceneSource, /localizationBackend|recoveryMethod/)
  assert.doesNotMatch(sceneSource, /handleCancelNavigation|cancelNavigation\('web_cancel'\)/)
  assert.doesNotMatch(sceneSource, /onClick=\{handleStop\}/)
  assert.match(hudSource, /styles\.sceneAlert\}/)
  const wrapStart = sceneSource.indexOf('styles.canvasWrap')
  assert.ok(sceneSource.indexOf('<SceneHud', wrapStart) > wrapStart)
  assert.ok(sceneSource.indexOf('<SceneHud', wrapStart) < sceneSource.indexOf('<Scene3D', wrapStart))
  assert.doesNotMatch(sceneSource, /styles\.canvasHeader|styles\.sceneFooter/)
  assert.doesNotMatch(sceneSource, /styles\.canvasIdentity/, 'map identity belongs to the compact global capsule')
  assert.doesNotMatch(sceneSource, /styles\.sceneHeading/)
})

test('mapping opens on the cumulative map and keeps the local projection explicitly non-traversable', () => {
  assert.match(sceneSource, /useState<'coverage' \| 'points' \| 'global'>\('global'\)/)
  assert.match(sceneSource, /mappingView === 'coverage'\) scene3DRef\.current\?\.topView\(6\)/)
  assert.doesNotMatch(inspectorSource, /地面相对高度|支撑候选|12–80 cm|局部表面拟合高度/)
  assert.doesNotMatch(sceneSource, /topView\(10\)/)
})

test('keyboard mode stays beside the scene and outside the inspector', () => {
  const mode = sceneSource.indexOf('<TeleopPanel')
  const inspector = sceneSource.indexOf('<SceneInspector')
  assert.ok(mode >= 0 && inspector > mode)
  assert.match(sceneSource, /teleopMode && !drawerOpen/)
  assert.match(hudSource, /aria-pressed=\{teleopMode\}/)
  assert.doesNotMatch(sceneSource, /teleopPanelOpen|<FloatingWidget/)
})

test('measurement keeps paused navigation visible', () => {
  const load = createRequire(new URL('../src/components/scene/SceneHud.tsx', import.meta.url))
  const exports: { SceneHud?: ComponentType<Record<string, unknown>> } = {}
  const { outputText } = ts.transpileModule(hudSource, {
    compilerOptions: { target: ts.ScriptTarget.ES2022, module: ts.ModuleKind.CommonJS, jsx: ts.JsxEmit.ReactJSX },
  })
  runInNewContext(outputText, {
    exports,
    require: (id: string) => id.endsWith('.css') ? { default: {} } : load(id),
  })
  const render = (observe: boolean) => renderToStaticMarkup(createElement(exports.SceneHud!, {
    activeTask: { state: 'PAUSED', label: '已暂停' },
    selectedGoalDistance: 91.2,
    activeGoalFloorLabel: '2F',
    onStopActiveGoal() {},
    rulerMode: true, rulerPointCount: 1, observe,
    layers: {}, connected: false, fallbackOdom: null,
  }))
  const active = render(false)
  assert.match(active, /点选第二点/)
  assert.match(active, /data-task="PAUSED"[^>]*>.*已暂停.*2F.*停止导航/)
  // A pending map selection is not the robot's active destination.
  assert.doesNotMatch(active.match(/data-task="PAUSED".*?<\/div>/)?.[0] ?? '', /91\.2/)
  assert.doesNotMatch(render(true), /停止导航/)
})
