import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'
import { createRequire } from 'node:module'
import test from 'node:test'
import { runInNewContext } from 'node:vm'
import * as jsx from 'react/jsx-runtime'
import * as THREE from 'three'
import ts from 'typescript'
import { selectSavedMapBounds, projectBoundsOnPlane } from '../src/components/scene3d/stairAnnotations.ts'
import { pickGoalHeading, pickNavigationPoint } from '../src/components/scene3d/goalPicking.ts'
import { threeToLingtu } from '../src/services/coordinateFrame.ts'
import * as routeDraft from '../src/services/routeDraft.ts'
import * as mapEdit from '../src/services/mapEdit.ts'
import * as coordinateFrame from '../src/services/coordinateFrame.ts'
import * as schedules from '../src/services/inspectionSchedules.ts'
import * as api from '../src/services/api.ts'
import * as presentation from '../src/services/mapSavePresentation.ts'
import type { PcdCloud } from '../src/services/pcdPreview.ts'
import type { MapEditOperation, MapEditPreview } from '../src/types/mapEdit.ts'

const require = createRequire(import.meta.url)

function readSrc(relPath: string): string {
  return readFileSync(new URL(`../src/${relPath}`, import.meta.url), 'utf8')
}

function transpile(relPath: string, suffix = ''): string {
  return ts.transpileModule(readSrc(relPath) + suffix, {
    compilerOptions: {
      target: ts.ScriptTarget.ES2022,
      module: ts.ModuleKind.CommonJS,
      jsx: ts.JsxEmit.ReactJSX,
    },
  }).outputText
}

type VNode = { type: unknown; props: Record<string, unknown> & { children?: unknown } }
function walk(node: unknown): VNode[] {
  if (Array.isArray(node)) return node.flatMap(walk)
  if (!node || typeof node !== 'object' || !('props' in node)) return []
  const el = node as VNode
  return [el, ...walk(el.props.children)]
}

function visibleText(node: unknown): string {
  if (typeof node === 'string' || typeof node === 'number') return String(node)
  if (Array.isArray(node)) return node.map(visibleText).join(' ')
  if (!node || typeof node !== 'object' || !('props' in node)) return ''
  return visibleText((node as VNode).props.children)
}

function findVarInitializer(ast: ts.SourceFile, name: string): ts.Expression {
  let found: ts.Expression | undefined
  const visit = (node: ts.Node) => {
    if (!found && ts.isVariableDeclaration(node) && node.name.getText(ast) === name && node.initializer) {
      found = node.initializer
    }
    ts.forEachChild(node, visit)
  }
  visit(ast)
  assert.ok(found, `missing variable ${name}`)
  return found
}

function findEffectContaining(ast: ts.SourceFile, needle: string): ts.Expression {
  let found: ts.Expression | undefined
  const visit = (node: ts.Node) => {
    if (!found && ts.isCallExpression(node) && node.expression.getText(ast) === 'useEffect'
      && node.arguments[0]?.getText(ast).includes(needle)) {
      found = node.arguments[0]
    }
    ts.forEachChild(node, visit)
  }
  visit(ast)
  assert.ok(found, `missing useEffect containing ${needle}`)
  return found
}

function evalExpr(expr: ts.Expression, ast: ts.SourceFile, context: Record<string, unknown>) {
  const code = ts.transpileModule(`(${expr.getText(ast)})`, {
    compilerOptions: { target: ts.ScriptTarget.ES2022, module: ts.ModuleKind.CommonJS },
  }).outputText
  return runInNewContext(code, context)
}

// P0 #2: 3D right-click context menu keeps open on inside pointerdown so menu items fire onClick.
test('#2 context menu ignores inside pointerdown and closes on outside click or Esc', () => {
  const src = readSrc('components/SceneView.tsx')
  assert.match(src, /ref=\{contextMenuRef\}\s+className=\{styles\.canvasContextMenu\}/)
  const ast = ts.createSourceFile('SceneView.tsx', src, ts.ScriptTarget.Latest, true, ts.ScriptKind.TSX)
  const effect = findEffectContaining(ast, 'contextMenuRef.current?.contains')

  const listeners = new Map<string, (event: unknown) => void>()
  let closed = 0
  const insideNode = {}
  const outsideNode = {}
  const cleanup = (evalExpr(effect, ast, {
    contextMenu: { screenX: 10, screenY: 10, worldX: 1, worldY: 2, worldZ: 0 },
    contextMenuRef: { current: { contains: (target: unknown) => target === insideNode } },
    setContextMenu: (v: unknown) => { if (v === null) closed += 1 },
    window: {
      addEventListener: (type: string, fn: (event: unknown) => void) => listeners.set(type, fn),
      removeEventListener: (type: string) => listeners.delete(type),
    },
  }) as () => () => void)()

  listeners.get('pointerdown')!({ target: insideNode })
  assert.equal(closed, 0, 'pointerdown inside menu must not unmount menu before click')

  listeners.get('pointerdown')!({ target: outsideNode })
  assert.equal(closed, 1, 'pointerdown outside menu must close it')

  let prevented = false
  listeners.get('keydown')!({ key: 'Escape', preventDefault: () => { prevented = true }, stopPropagation() {} })
  assert.equal(prevented, true)
  assert.equal(closed, 2)
  cleanup()
})

// P0 #3, P1 #13, P1 #14, P1 #24: MapEditor attribute, locPopover z-index, HUD lanes, side-docked chat.
test('#3 #13 #14 #24 enforce map-editor, locPopover, HUD breakpoints, and side-docked contracts', () => {
  const editorSrc = readSrc('components/MapEditor.tsx')
  const pointsSrc = readSrc('components/MapInspectionPoints.tsx')
  const sceneCss = readSrc('components/SceneView.module.css')
  const hudSrc = readSrc('components/scene/SceneHud.tsx')

  assert.match(editorSrc, /data-map-editor="true"/)
  assert.match(pointsSrc, /data-map-editor="true"/)

  assert.match(hudSrc, /data-loc-popover="true"/)
  assert.match(sceneCss, /\.centerTelemetry:has\(\[data-loc-popover='true'\]\)\s*\{\s*z-index:\s*24;/)

  assert.match(sceneCss, /\.cameraToggle > span, \.cameraState\s*\{[^}]*clip-path: inset\(50%\)/)
  assert.match(hudSrc, /id="scene-camera-toggle"[^>]*aria-label=\{cameraVisible[^>]*title=\{cameraVisible/)
  assert.match(hudSrc, /className=\{styles\.cameraState\} role="status" aria-label=\{cameraPipLabel\}/)
  assert.match(sceneCss, /@media \(min-width: 961px\) and \(max-width: 1280px\)[\s\S]*?\.navigationPanels:not\(:has\(\[data-side-docked='true'\]\)\)/)
  assert.match(sceneCss, /@media \(min-width: 761px\) and \(max-width: 960px\)[\s\S]*?\.missionDock/)
  assert.match(sceneCss, /@media \(max-width: 1199px\)\s*\{\s*\.canvasOverlayTop\s*\{[\s\S]*?top:\s*114px;/)
  assert.match(sceneCss, /\.workspace:has\(\.cameraPip:not\(\.cameraDockEmpty\)\)[\s\S]*?\.bottomRightHud/)
  assert.match(sceneCss, /\.workspace:has\(> \.drawer\)[\s\S]*?\.bottomRightHud/)
  assert.match(sceneCss, /\.workspace:has\(> \.sidePanel\)[\s\S]*?\.bottomRightHud/)

  assert.match(
    sceneCss,
    /\.navigationPanels:has\(\[data-side-docked='true'\]\)\s*\{[\s\S]*?right:\s*20px;[\s\S]*?left:\s*auto;[\s\S]*?bottom:\s*84px;[\s\S]*?width:\s*min\(368px,\s*calc\(100vw - 40px\)\);[\s\S]*?transform:\s*none;/,
  )
})

// P1 #15: MapEditor box-selection falls back to horizontal reference plane over empty space.
test('#15 selectSavedMapBounds falls back to reference plane when drag covers empty space', () => {
  const camera = new THREE.PerspectiveCamera(45, 1, 0.1, 100)
  camera.position.set(0, 10, 0)
  camera.up.set(0, 0, -1)
  camera.lookAt(0, 0, 0)
  camera.updateMatrixWorld()
  const points = new THREE.Points(new THREE.BufferGeometry(), new THREE.PointsMaterial())
  const viewport = { width: 200, height: 200 }
  const rect = { x0: 80, y0: 80, x1: 120, y1: 120 }
  const farPoints = [25, 25, 0]

  assert.equal(selectSavedMapBounds(farPoints, points, camera, viewport, rect), null)

  const projected = selectSavedMapBounds(farPoints, points, camera, viewport, rect, {
    planeZ: 0, minZ: 0, maxZ: 2.4,
  })
  assert.ok(projected, 'empty hole drag should project onto horizontal floor plane')
  assert.ok(projected.min.x < 0 && projected.max.x > 0)
  assert.ok(projected.min.y < 0 && projected.max.y > 0)
  assert.equal(projected.min.z, 0)
  assert.equal(projected.max.z, 2.4)

  const direct = projectBoundsOnPlane(camera, viewport, rect, { planeZ: 1.5, minZ: 0, maxZ: 2.4 })
  assert.ok(direct)
  assert.equal(direct.min.z, 0)
  assert.equal(direct.max.z, 2.4)
  assert.ok((direct.max.x - direct.min.x) < (projected.max.x - projected.min.x), 'closer plane projects narrower span')
})

// P1 #16: Loading a saved route with older map_content_epoch rebinds to current identity, marks dirty, and toasts.
test('#16 handleLoadSavedRoute rebinds stale epoch instead of wiping loaded route', () => {
  const src = readSrc('components/SceneView.tsx')
  const ast = ts.createSourceFile('SceneView.tsx', src, ts.ScriptTarget.Latest, true, ts.ScriptKind.TSX)
  const cbCall = findVarInitializer(ast, 'handleLoadSavedRoute') as ts.CallExpression
  const cbExpr = cbCall.arguments[0]

  let draft: routeDraft.RouteDraft = routeDraft.EMPTY_ROUTE_DRAFT
  let savedMarker: unknown = 'unchanged'
  const toasts: Array<[string, string]> = []
  let loadedLoopMode = 'once'
  let loadedLoopCount = 1
  const run = evalExpr(cbExpr, ast, {
    ...routeDraft,
    routeDraftIdentity: { mapId: 'hall', contentEpoch: 5 },
    goal: { goalAcceptanceRadius: 0.45 },
    setRouteDraft: (next: routeDraft.RouteDraft) => { draft = next },
    setRouteName() {},
    setRouteLoopMode: (mode: string) => { loadedLoopMode = mode },
    setRouteLoopCount: (count: number) => { loadedLoopCount = count },
    setRouteFailurePolicy() {},
    setSavedDraftRoute: (next: unknown) => { savedMarker = next },
    setRouteStartIntent() {},
    setRouteTaskError() {},
    showToast: (msg: string, kind: string) => toasts.push([msg, kind]),
  }) as (route: unknown) => void

  // Epoch mismatch: rebinds to epoch 5, marks dirty (null), toasts, and preserves infinite loop mode/count.
  run({
    id: 'r-1', name: '走廊路线', map_id: 'hall', map_content_epoch: 3, revision: 2, loop_mode: 'ping_pong', loop_count: 0,
    points: [{ x: 1, y: 2, z: 0.4 }, { x: 3, y: 4, z: 0.4 }],
  })
  assert.deepEqual(draft.identity, { mapId: 'hall', contentEpoch: 5 })
  assert.equal(draft.points.length, 2)
  assert.equal(loadedLoopMode, 'ping_pong')
  assert.equal(loadedLoopCount, 0)
  assert.equal(savedMarker, null)
  assert.deepEqual(toasts, [['地图已更新，请核对点位', 'info']])

  // Matching epoch: keeps saved marker and no toast.
  toasts.length = 0
  run({
    id: 'r-2', name: '新路线', map_id: 'hall', map_content_epoch: 5, revision: 4, loop_count: 1,
    points: [{ x: 1, y: 2, z: 0.4 }, { x: 3, y: 4, z: 0.4 }],
  })
  assert.deepEqual(draft.identity, { mapId: 'hall', contentEpoch: 5 })
  assert.ok(savedMarker && (savedMarker as { id: string }).id === 'r-2')
  assert.equal(toasts.length, 0)
})

// P1 #17: Esc in region mode cancels box-selection first and never collapses NoGoSettings.
test('#17 MapEditor Esc cancels active selecting before disclosures and skips data-map-section', () => {
  const src = readSrc('components/MapEditor.tsx')
  const ast = ts.createSourceFile('MapEditor.tsx', src, ts.ScriptTarget.Latest, true, ts.ScriptKind.TSX)
  const effect = findEffectContaining(ast, 'details[open]:not([data-map-section])')

  const runEsc = (state: { selecting: boolean; selection: object | null; transientOpen: boolean }) => {
    let keyHandler: ((event: unknown) => void) | undefined
    const transient = { open: state.transientOpen, querySelector: () => ({ focus() {} }) }
    const calls: string[] = []
    const cleanup = (evalExpr(effect, ast, {
      dialog: null,
      cameraExpanded: false,
      selecting: state.selecting,
      selection: state.selection,
      footerTarget: null,
      rootRef: {
        current: {
          querySelector: (sel: string) => {
            assert.equal(sel, 'details[open]:not([data-map-section])')
            return transient.open ? transient : null
          },
        },
      },
      selectRef: { current: { focus: () => calls.push('focus-select') } },
      setSelecting: (v: boolean) => calls.push(`selecting:${v}`),
      setSelection: (v: unknown) => calls.push(`selection:${String(v)}`),
      requestClose: () => calls.push('close'),
      redo() {},
      undo() {},
      HTMLElement: class {},
      document: { fullscreenElement: null, querySelector: () => null },
      window: {
        addEventListener: (_t: string, fn: (event: unknown) => void) => { keyHandler = fn },
        removeEventListener() {},
      },
    }) as () => () => void)()
    keyHandler!({ key: 'Escape', defaultPrevented: false, preventDefault() {}, stopImmediatePropagation() {} })
    cleanup()
    return { calls, transientOpen: transient.open }
  }

  const duringSelect = runEsc({ selecting: true, selection: null, transientOpen: true })
  assert.deepEqual(duringSelect.calls, ['selecting:false', 'focus-select'])
  assert.equal(duringSelect.transientOpen, true, 'active selecting cancels before disclosures')

  const duringSelectionNoMenu = runEsc({ selecting: false, selection: { min: {}, max: {} }, transientOpen: false })
  assert.deepEqual(duringSelectionNoMenu.calls, ['selection:null', 'focus-select'])

  const duringTransientMenu = runEsc({ selecting: false, selection: { min: {}, max: {} }, transientOpen: true })
  assert.equal(duringTransientMenu.transientOpen, false)
  assert.deepEqual(duringTransientMenu.calls, [])
})

// P1 #19: GoalConfirmCard Esc isolation + inline heading controls + single-click heading completion.
test('#19 GoalConfirmCard Esc respects details/heading-edit and tap completes heading pick', () => {
  const cardSrc = readSrc('components/scene/GoalConfirmCard.tsx')
  assert.match(cardSrc, /if \(event\.key === 'Escape' && event\.currentTarget\.open\)\s*\{\s*event\.preventDefault\(\)/)
  assert.match(cardSrc, /退出设朝向/)
  assert.match(cardSrc, /不限朝向/)

  const cardAst = ts.createSourceFile('GoalConfirmCard.tsx', cardSrc, ts.ScriptTarget.Latest, true, ts.ScriptKind.TSX)
  const effect = findEffectContaining(cardAst, 'onHeadingEditingChange(false)')

  const dispatchEsc = (goalHeadingEditing: boolean, defaultPrevented = false) => {
    let keyHandler: ((event: unknown) => void) | undefined
    const events: string[] = []
    const cleanup = (evalExpr(effect, cardAst, {
      canConfirm: true,
      directedExplorationBusy: false,
      goalHeadingEditing,
      goalSendPending: false,
      onConfirm: () => events.push('confirm'),
      onDismiss: () => events.push('dismiss'),
      onHeadingEditingChange: (v: boolean) => events.push(`headingEditing:${v}`),
      document: { fullscreenElement: null, querySelector: () => null },
      window: {
        addEventListener: (_t: string, fn: (event: unknown) => void) => { keyHandler = fn },
        removeEventListener() {},
      },
    }) as () => () => void)()
    keyHandler!({ key: 'Escape', defaultPrevented, target: null, preventDefault() {} })
    cleanup()
    return events
  }

  assert.deepEqual(dispatchEsc(false, true), [], 'defaultPrevented Esc from details must not dismiss goal')
  assert.deepEqual(dispatchEsc(true, false), ['headingEditing:false'], 'Esc in heading edit exits heading mode only')
  assert.deepEqual(dispatchEsc(false, false), ['dismiss'])

  // Single-click (0px drag) during goalHeadingEditing sets heading and completes without wedging.
  const ptrSrc = readSrc('components/scene3d/useScenePointers.ts')
  const ptrAst = ts.createSourceFile('useScenePointers.ts', ptrSrc, ts.ScriptTarget.Latest, true, ts.ScriptKind.TS)
  const camera = new THREE.PerspectiveCamera(45, 1, 0.1, 100)
  camera.position.set(0, 10, 0)
  camera.up.set(0, 0, -1)
  camera.lookAt(0, 0, 0)
  camera.updateMatrixWorld()

  const headings: Array<number | undefined> = []
  let completed = 0
  const ptrContext: Record<string, unknown> = {
    THREE,
    pickGoalHeading,
    pickNavigationPoint,
    threeToLingtu,
    goalGestureEnabled: true,
    goalHeadingEditing: true,
    pendingGoal: { x: 0, y: 0, z: 0 },
    pendingGoalYaw: undefined,
    goalPickMode: 'plane',
    cameraRef: { current: camera },
    rendererRef: { current: { domElement: { getBoundingClientRect: () => ({ left: 0, top: 0, width: 200, height: 200 }) } } },
    controlsRef: { current: { enabled: true } },
    goalHeadingPointerRef: { current: null },
    mouseDownPos: { current: null },
    raycaster: { current: new THREE.Raycaster() },
    navigationPointAt: () => null,
    onPendingGoal: () => undefined,
    onGoalHeadingChange: (yaw: number | undefined) => headings.push(yaw),
    onGoalHeadingComplete: () => { completed += 1 },
    clearGoalHeadingPointer: () => { ptrContext.goalHeadingPointerRef = { current: null } },
  }
  const handleMove = evalExpr(findVarInitializer(ptrAst, 'handleGoalHeadingPointerMove'), ptrAst, ptrContext) as (e: unknown) => void
  ptrContext.handleGoalHeadingPointerMove = handleMove
  const handleDown = evalExpr(findVarInitializer(ptrAst, 'handleGoalHeadingPointerDown'), ptrAst, ptrContext) as (e: unknown) => void
  const finish = evalExpr(findVarInitializer(ptrAst, 'finishGoalHeading'), ptrAst, ptrContext) as (e: unknown, c: boolean) => void

  const clickEvent = {
    pointerId: 1, button: 0, shiftKey: false, altKey: false,
    clientX: 160, clientY: 100,
    preventDefault() {}, stopPropagation() {},
    currentTarget: { setPointerCapture() {}, hasPointerCapture: () => false, releasePointerCapture() {} },
  }
  handleDown(clickEvent)
  finish(clickEvent, false)
  assert.equal(headings.length, 1)
  assert.ok(typeof headings[0] === 'number' && Math.abs(headings[0]!) < 0.05, 'east click points heading to 0 rad')
  assert.equal(completed, 1, 'single tap must complete heading edit instead of wedging')
})

// P2 #38: MapEditor clean preview retains cloud instead of blanking to empty Float32Array.
test('#38 editedCloud retains source cloud when native preview is pending or failed', () => {
  const exports = {} as {
    editedCloud: (cloud: PcdCloud, view?: string, operations?: readonly MapEditOperation[], preview?: MapEditPreview | null) => PcdCloud
  }
  runInNewContext(transpile('components/MapGalleryScene.tsx', '\nexport { editedCloud }'), {
    exports,
    require: (name: string) => {
      if (name === 'three') return THREE
      if (name.includes('coordinateFrame')) return coordinateFrame
      if (name.includes('/services/mapEdit')) return mapEdit
      return {}
    },
  })
  const cloud: PcdCloud = {
    positions: new Float32Array([0, 0, 0, 1, 2, 3]),
    bounds: { min: [0, 0, 0], max: [1, 2, 3] },
    colorRange: { min: 0, max: 3 },
    sourceCount: 2,
  }
  const ops: MapEditOperation[] = [{ operation: 'voxel', voxel_size: 0.1 }]
  assert.equal(exports.editedCloud(cloud, 'draft', ops, null), cloud)
  assert.equal(exports.editedCloud(cloud, 'draft', ops, undefined), cloud)
  const emptyValid: MapEditPreview = { preview_points: [], preview_removed: [], preview_sample: false, point_count: 0, removed_points: 2 }
  assert.equal(exports.editedCloud(cloud, 'draft', ops, emptyValid).positions.length, 0)
})

// P2 #39 & #41: InspectionCalendar resets stale revision across maps and hides raw route_id / preachy copy.
test('#39 #41 InspectionCalendar resets stale revision across maps and displays route names', async () => {
  const react = require('react')
  const slots: unknown[] = []
  let cursor = 0
  let effects: Array<() => void> = []
  const savedInputs: schedules.InspectionScheduleInput[] = []
  const exports: Record<string, unknown> = {}
  const existingSchedule = {
    id: 'plan-1', name: '早班巡检', route_id: 'scene-raw-id-99', map_id: 'map-b', revision: 1,
    start_date: '2026-11-10', end_date: '2026-11-10', local_time: '09:00', frequency: 'once' as const,
    weekdays: [], timezone: 'Asia/Shanghai', enabled: true, next_run_at: null, created_at: 1, updated_at: 1,
  }
  const service = {
    ...schedules,
    saveInspectionSchedule: async (input: schedules.InspectionScheduleInput) => {
      savedInputs.push(input)
      return { ...existingSchedule, ...input }
    },
    fetchInspectionSchedules: async () => ({
      timezone: 'Asia/Shanghai', scheduler_running: true, schedules: [existingSchedule], occurrences: [],
    }),
  }
  runInNewContext(transpile('components/InspectionCalendar.tsx'), {
    exports, Date, Intl, Error, setInterval: () => 1, clearInterval() {},
    require: (name: string) => {
      if (name === 'react') return {
        ...react,
        useState(initial: unknown) {
          const slot = cursor++
          if (!(slot in slots)) {
            slots[slot] = slot === 0 ? '2026-11-10'
              : slot === 6 ? { timezone: 'Asia/Shanghai', scheduler_running: true, schedules: [existingSchedule], occurrences: [] }
                : typeof initial === 'function' ? (initial as () => unknown)() : initial
          }
          return [slots[slot], (next: unknown) => {
            slots[slot] = typeof next === 'function' ? (next as (p: unknown) => unknown)(slots[slot]) : next
          }]
        },
        useMemo: (factory: () => unknown) => factory(),
        useCallback: (cb: unknown) => cb,
        useRef: (v: unknown) => ({ current: v }),
        useEffect: (fn: () => void) => { effects.push(fn) },
      }
      if (name === 'react/jsx-runtime') return jsx
      if (name.endsWith('/services/inspectionSchedules')) return service
      if (name.endsWith('/services/observationMode')) return { isObservationMode: () => false }
      if (name.endsWith('/i18n')) return { text: (_l: string, _en: string, zh: string) => zh }
      if (name.endsWith('.css')) return { default: {} }
      if (name === 'lucide-react') return new Proxy({}, { get: () => () => null })
      return require(name)
    },
  })
  const Calendar = exports.InspectionCalendar as (props: object) => VNode
  const render = (routes: unknown[], routeUnavailable = false) => {
    cursor = 0
    effects = []
    const tree = Calendar({ routes, locale: 'zh', routeUnavailable, onOpenTask() {} })
    // Run only sync fallback effect (skip polling effect).
    effects.forEach(fn => { if (!fn.toString().includes('setInterval')) fn() })
    return walk(tree)
  }

  // Step 1: Select Map A route (v5).
  let nodes = render([{ id: 'r-a', name: '东区路线', map_id: 'map-a', revision: 5, points: [] }])
  const select = nodes.find(n => n.type === 'select' && n.props['aria-label'] === '计划使用的路线')!
  ;(select.props.onChange as (e: { target: { value: string } }) => void)({ target: { value: 'map-a/r-a' } })

  // Step 2: Switch to Map B route (v1) while creating new plan (!editingId).
  nodes = render([{ id: 'scene-raw-id-99', name: '南区主干线', map_id: 'map-b', revision: 1, points: [] }])
  const submitBtn = nodes.find(n => n.type === 'button' && n.props.type === 'submit')!
  assert.equal(submitBtn.props.disabled, false, 'switching map must not lock Save plan with stale revision')
  const agendaText = visibleText(nodes[0])
  assert.ok(agendaText.includes('南区主干线'), 'agenda must display route display name')
  assert.ok(!agendaText.includes('scene-raw-id-99'), 'agenda must not leak raw route_id')

  // Submitting uses Map B's route and revision 1.
  await (nodes.find(n => n.type === 'form')!.props.onSubmit as (e: object) => Promise<void>)({ preventDefault() {} })
  assert.equal(savedInputs[0]?.map_id, 'map-b')
  assert.equal(savedInputs[0]?.revision, 1)

  // Unavailable route copy uses 路线已失效 instead of 路线暂不可用.
  const unavailableText = visibleText(render([], true)[0])
  assert.ok(unavailableText.includes('路线已失效'))
  assert.ok(!unavailableText.includes('路线暂不可用'))
})

// P2 #40 & #41: MapView removes duplicate inlineActions; MapProgress/MapSaveHistory/PointCloudViewer/SceneHud clean copy.
test('#40 #41 remove MapView duplicate inlineActions and gate internal telemetry behind debug mode', () => {
  const mapViewSrc = readSrc('components/MapView.tsx')
  assert.doesNotMatch(mapViewSrc, /inlineActions=/)
  assert.match(mapViewSrc, /指定位姿/)

  const progressSrc = readSrc('components/MapProgress.tsx')
  assert.match(progressSrc, /处理中…/)
  assert.doesNotMatch(progressSrc, /暂未提供完成百分比/)

  const pcvSrc = readSrc('components/PointCloudViewer.tsx')
  assert.match(pcvSrc, /isDebugMode\(\) && <div><dt>地图坐标系<\/dt><dd>\{info\.frameId\}<\/dd><\/div>/)
  assert.match(pcvSrc, /isDebugMode\(\) && <p>网格位于点云最低高度，仅作坐标参考。<\/p>/)

  const hudSrc = readSrc('components/scene/SceneHud.tsx')
  assert.match(hudSrc, /isDebugMode\(\) && cameraStatus\?\.available/)

  // Verify MapSaveHistory non-debug hides 任务 {id} and renames download link to 下载点云.
  const renderHistory = (search: string) => {
    const exports: Record<string, unknown> = {}
    runInNewContext(transpile('components/MapSaveHistory.tsx'), {
      exports, Date, URLSearchParams,
      window: { location: { search } },
      require: (name: string) => {
        if (name === 'react/jsx-runtime') return jsx
        if (name.endsWith('api.ts')) return api
        if (name.endsWith('mapSavePresentation.ts')) return presentation
        if (name.endsWith('.css')) return { __esModule: true, default: {} }
        throw new Error(name)
      },
    })
    const Comp = exports.MapSaveHistory as (props: object) => VNode
    return visibleText(Comp({
      operations: [{ operation_id: 'op-secret-7', map_id: 'hall', state: 'SUCCEEDED', phase: 'DONE', source_saved: true }],
      saves: { history: { operations: [], ts: 1 }, busy: null, error: '', feedback: null, act: async () => {}, onContinue() {} },
      readOnly: false,
    }))
  }
  const normal = renderHistory('')
  assert.ok(!normal.includes('op-secret-7'))
  assert.ok(normal.includes('下载点云'))
  assert.ok(!normal.includes('下载存档 PCD'))
  assert.ok(renderHistory('?debug=1').includes('op-secret-7'))
})
