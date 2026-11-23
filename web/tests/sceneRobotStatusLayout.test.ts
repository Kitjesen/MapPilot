import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'
import test from 'node:test'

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

test('robot status value slots reserve stable widths', () => {
  assert.match(inspectorSource, /styles\.robotPositionValue/)
  assert.match(inspectorSource, /styles\.robotYawValue/)
  assert.match(inspectorSource, /styles\.commandTable/)
  assert.match(sceneStyles, /\.robotPositionValue[\s\S]*?inline-size:/)
  assert.match(sceneStyles, /\.robotYawValue[\s\S]*?inline-size:/)
  assert.match(sceneStyles, /\.commandTable[^}]*font-variant-numeric: tabular-nums/)
})

test('robot status presents session mileage as secondary telemetry without placeholder signal', () => {
  assert.match(hudSource, /session_distance_m/)
  assert.match(hudSource, />里程<\/span><strong>\{distance\}/)
  assert.doesNotMatch(hudSource, />信号<\/span>/)
})

test('navigation details render all operator axes from navigation status', () => {
  assert.match(sceneSource, /navigationStatus = liveNavigationStatus\(sseState, localNowS\)/)
  assert.match(sceneSource, /presentNavigationStatus\(navigationStatus, locale\)/)
  assert.match(sceneSource, /navigationView\.task\.label/)
  assert.match(inspectorSource, /navigationView\.goalAdmission\.label/)
  assert.match(inspectorSource, /navigationView\.control\.label/)
  assert.match(inspectorSource, /navigationView\.motion\.permission\.label/)
  assert.match(sceneSource, /navigationView\.motion\.message/)
  assert.match(inspectorSource, /navigationView\.motion\.stopConfirmation\.label/)
  assert.doesNotMatch(sceneSource, /navigationView\.summary/)
  assert.doesNotMatch(sceneSource, /missionStatus/)
  assert.doesNotMatch(sceneSource, /navigationStatus\?\.target/)
})

test('scene inspector provides one selected keyboard tab and hides inactive panels', () => {
  assert.match(inspectorSource, /role="tablist"/)
  assert.match(inspectorSource, /aria-label="现场面板内容"/)
  assert.match(inspectorSource, /\['ArrowLeft', 'ArrowRight', 'Home', 'End'\]/)
  assert.match(inspectorSource, /tabIndex=\{inspectorTab === item\.key \? 0 : -1\}/)
  assert.match(inspectorSource, /tabs\[next\]\?\.focus\(\)/)
  for (const tab of ['status', 'layers', 'tools']) {
    assert.ok(inspectorSource.includes(`hidden={inspectorTab !== '${tab}'}`))
  }
  assert.match(sceneStyles, /\.sceneView \[hidden\] \{ display: none !important; \}/)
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

test('scene retains operational controls while showing failures outside collapsed details', () => {
  assert.match(sceneSource, /setSaveModalOpen\(true\)/)
  assert.match(drawerSource, /handleRestartLocalization/)
  assert.match(drawerSource, /handleGlobalRelocalize/)
  assert.match(drawerSource, /handleRelocalize/)
  assert.doesNotMatch(sceneSource, /handleCancelNavigation|cancelNavigation\('web_cancel'\)/)
  assert.doesNotMatch(sceneSource, /onClick=\{handleStop\}/)
  assert.match(hudSource, /styles\.sceneAlert\}/)
  const wrapStart = sceneSource.indexOf('styles.canvasWrap')
  assert.ok(sceneSource.indexOf('<SceneHud', wrapStart) > wrapStart)
  assert.ok(sceneSource.indexOf('<SceneHud', wrapStart) < sceneSource.indexOf('<Scene3D', wrapStart))
  assert.doesNotMatch(sceneSource, /styles\.canvasHeader|styles\.sceneFooter/)
  assert.doesNotMatch(sceneSource, /styles\.canvasIdentity/, 'map identity belongs to the compact global capsule')
  assert.match(inspectorSource, /aria-label="机器人诊断"/)
  assert.doesNotMatch(sceneSource, /styles\.sceneHeading/)
  assert.match(inspectorSource, /robotStatusMessage && \(\s*<div[^>]*role="status"/)
  assert.match(inspectorSource, /<summary>控制与定位<\/summary>/)
  assert.match(inspectorSource, /<summary>传感器频率<\/summary>/)
})

test('mapping opens on the cumulative map and keeps the local projection explicitly non-traversable', () => {
  assert.match(sceneSource, /useState<'coverage' \| 'points' \| 'global'>\('global'\)/)
  assert.match(sceneSource, /mappingView === 'coverage'\) scene3DRef\.current\?\.topView\(6\)/)
  assert.match(inspectorSource, /<summary>图例与操作<\/summary>/)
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
