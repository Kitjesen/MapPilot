import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'
import test from 'node:test'
import { runInNewContext } from 'node:vm'
import ts from 'typescript'
import * as THREE from 'three'
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js'
import { pickGoalHeading, pickNavigationPoint, queryLocalGroundZ } from '../src/components/scene3d/goalPicking.ts'
import { computeFloorExplodeOffset, DEFAULT_EXPLODE_GAP_M } from '../src/components/scene3d/layers/floorExplode.ts'
import {
  attachOrbitGoalMarker,
  createActiveGoalMarker,
  createHoverGoalReticle,
  GOAL_MARKER_COLORS,
  updateGoalBeaconVisuals,
  updateHoverGoalReticle,
} from '../src/components/scene3d/goalMarker.ts'
import { lingtuToThree, threeToLingtu } from '../src/services/coordinateFrame.ts'

const source = readFileSync(new URL('../src/components/Scene3D.tsx', import.meta.url), 'utf8')
const file = ts.createSourceFile('Scene3D.tsx', source, ts.ScriptTarget.Latest, true, ts.ScriptKind.TSX)
const pointerSource = readFileSync(new URL('../src/components/scene3d/useScenePointers.ts', import.meta.url), 'utf8')
const pointerFile = ts.createSourceFile('useScenePointers.ts', pointerSource, ts.ScriptTarget.Latest, true, ts.ScriptKind.TS)
function expressionIn(ast: ts.SourceFile, predicate: (node: ts.Node, ast: ts.SourceFile) => ts.Node | undefined, context: Record<string, unknown>) {
  let found: ts.Node | undefined
  const visit = (node: ts.Node) => { found ??= predicate(node, ast); ts.forEachChild(node, visit) }
  visit(ast)
  assert.ok(found)
  return runInNewContext(ts.transpileModule(`(${found.getText(ast)})`, {
    compilerOptions: { target: ts.ScriptTarget.ES2022, module: ts.ModuleKind.CommonJS },
  }).outputText, context)
}
function expression(predicate: (node: ts.Node, ast: ts.SourceFile) => ts.Node | undefined, context: Record<string, unknown>) {
  for (const ast of [pointerFile, file]) {
    let found: ts.Node | undefined
    const visit = (node: ts.Node) => { found ??= predicate(node, ast); ts.forEachChild(node, visit) }
    visit(ast)
    if (found) return expressionIn(ast, predicate, context)
  }
  assert.fail('expression not found in Scene3D.tsx or useScenePointers.ts')
}
function handler(name: string, context: Record<string, unknown>) {
  return expression((node, ast) => {
    if (!ts.isVariableDeclaration(node) || node.name.getText(ast) !== name) return
    return node.initializer && ts.isCallExpression(node.initializer) && node.initializer.expression.getText(ast) === 'useCallback'
      ? node.initializer.arguments[0] : node.initializer
  }, context)
}

test('navigation keeps rotation and pan available while left drag selects a goal', () => {
  const start = source.indexOf('const controls = new OrbitControls(')
  const end = source.indexOf('controlsRef.current = controls', start)
  const controlsRef = { current: null as OrbitControls | null }
  runInNewContext(source.slice(start, end) + 'controlsRef.current = controls', {
    THREE, OrbitControls, controlsRef, camera: new THREE.PerspectiveCamera(), renderer: { domElement: null },
  })
  assert.equal(controlsRef.current!.mouseButtons.LEFT, THREE.MOUSE.ROTATE)
  assert.equal(controlsRef.current!.mouseButtons.RIGHT, THREE.MOUSE.PAN)
  assert.equal(controlsRef.current!.mouseButtons.MIDDLE, THREE.MOUSE.PAN)
  assert.equal(controlsRef.current!.screenSpacePanning, false)
  assert.equal(controlsRef.current!.enableZoom, true)
  for (const button of [1, 2]) {
    const { context, event, captured } = interaction()
    handler('handleGoalHeadingPointerDown', context)({ ...event(), button })
    assert.equal(captured(), false)
    assert.equal(context.controlsRef.current.enabled, true)
  }
})
function interaction() {
  const camera = new THREE.PerspectiveCamera(48, 1, .1, 100)
  camera.position.set(0, 10, 0)
  camera.up.set(0, 0, -1)
  camera.lookAt(0, 0, 0)
  camera.updateMatrixWorld()
  const headings: Array<number | undefined> = []
  const selected: Array<{ x: number; y: number; z?: number }> = []
  let captured = false, completed = 0
  const context = {
    THREE, pickGoalHeading, pickNavigationPoint, queryLocalGroundZ, threeToLingtu, goalGestureEnabled: true, goalHeadingEditing: true,
    pendingGoal: { x: 0, y: 0, z: .4 } as { x: number; y: number; z?: number } | null, pendingGoalYaw: .7 as number | undefined,
    goalPickMode: 'plane', mappingObservationVisible: false, rulerMode: false, robotZ: .4, robotValid: true, supportHeightM: 0.39, pickingPlaneZ: null, mapFloors: [],
    gridRef: { current: { position: { y: 0 } } },
    savedMapRef: { current: null }, liveCloudRef: { current: null }, scanCloudRef: { current: null },
    mapEdit: null as unknown, stairTool: null as unknown,
    goalHeadingPointerRef: { current: null }, mouseDownPos: { current: null },
    raycaster: { current: new THREE.Raycaster() }, cameraRef: { current: camera },
    rendererRef: { current: { domElement: { getBoundingClientRect: () => ({ left: 0, top: 0, width: 100, height: 100 }) } } },
    controlsRef: { current: { enabled: true } },
    onGoalHeadingChange: (yaw: number | undefined) => headings.push(yaw),
    onGoalHeadingComplete: () => completed++,
    onPendingGoal: (x: number, y: number, z?: number) => ({ x, y, z }),
    onRelocalize: () => assert.fail('heading must not relocalize'),
    handleGoalHeadingPointerMove: (_event: unknown) => { void _event },
    clearGoalHeadingPointer() { }, navigationPointAt: () => null as THREE.Vector3 | null,
    activeGroundCloud: () => null as THREE.Points | null,
    pickFallbackPlane: () => null as { point: THREE.Vector3; mode: 'plane' | 'surface' } | null,
  }
  context.onPendingGoal = (x, y, z) => { const goal = { x, y, z }; selected.push(goal); context.pendingGoal = goal; return goal }
  context.handleGoalHeadingPointerMove = handler('handleGoalHeadingPointerMove', context)
  context.clearGoalHeadingPointer = handler('clearGoalHeadingPointer', context)
  context.navigationPointAt = handler('navigationPointAt', context)
  context.activeGroundCloud = handler('activeGroundCloud', context)
  context.pickFallbackPlane = handler('pickFallbackPlane', context)
  const element = {
    setPointerCapture() { captured = true }, hasPointerCapture() { return captured },
    releasePointerCapture() { captured = false },
  }
  const event = (x = 75, y = 50) => ({
    clientX: x, clientY: y, pointerId: 1, button: 0,
    shiftKey: false, altKey: false, currentTarget: element, preventDefault() { }, stopPropagation() { }
  })
  return { context, event, headings, selected, captured: () => captured, completed: () => completed }
}

test('ordinary point clicks select the clicked position without capturing a heading gesture', () => {
  const { context, event, captured, headings, selected } = interaction()
  context.goalGestureEnabled = false
  context.goalHeadingEditing = false
  context.pendingGoal = null
  context.pendingGoalYaw = undefined
  handler('handleGoalHeadingPointerDown', context)(event(50, 50))
  assert.equal(captured(), false)
  handler('handleMouseDown', context)(event(50, 50))
  handler('handleMouseUp', context)(event(50, 50))
  assert.equal(selected.length, 1)
  assert.ok(Math.hypot(selected[0].x, selected[0].y, selected[0].z! - .4) < 1e-10)
  assert.equal(headings.length, 0)
  handler('handleMouseDown', context)(event(50, 50))
  handler('handleMouseUp', context)(event(75, 50))
  assert.equal(selected.length, 1, 'camera dragging must not create another goal')
})

test('an optional first heading edit keeps the existing point even before a yaw exists', () => {
  const { context, event, selected, headings, completed } = interaction()
  context.pendingGoalYaw = undefined
  const original = context.pendingGoal
  handler('handleGoalHeadingPointerDown', context)(event(75, 50))
  handler('finishGoalHeading', context)(event(50, 25), false)
  assert.equal(selected.length, 0)
  assert.equal(context.pendingGoal, original)
  assert.ok(Math.abs(headings.at(-1)! - Math.PI / 2) < 1e-6)
  assert.equal(completed(), 1)
})

test('heading drag updates yaw only; release commits direction and restores map controls', () => {
  const { context, event, headings, selected, captured, completed } = interaction()
  const original = { ...context.pendingGoal }
  handler('handleGoalHeadingPointerDown', context)(event())
  assert.equal(captured(), true)
  assert.equal(context.controlsRef.current.enabled, false)
  assert.equal(headings.length, 0, 'press does not invent a direction')
  context.handleGoalHeadingPointerMove(event(50, 25))
  assert.ok(Math.abs(headings.at(-1)! - Math.PI / 2) < 1e-6)
  handler('finishGoalHeading', context)(event(50, 25), false)
  assert.equal(captured(), false)
  assert.equal(context.controlsRef.current.enabled, true)
  assert.equal(completed(), 1)
  assert.deepEqual(context.pendingGoal, original)
  assert.equal(selected.length, 0)
  handler('handleMouseUp', context)(event())
})

test('cancel restores the original yaw and the pre-drag orbit state', () => {
  for (const enabled of [true, false]) {
    const { context, event, headings, captured, completed } = interaction()
    context.controlsRef.current.enabled = enabled
    handler('handleGoalHeadingPointerDown', context)(event())
    handler('finishGoalHeading', context)(event(50, 25), true)
    assert.equal(headings.at(-1), .7)
    assert.equal(captured(), false)
    assert.equal(context.controlsRef.current.enabled, enabled)
    assert.equal(completed(), 1)
  }
})

test('browse/readonly and modifier gestures do not enter heading drag', () => {
  const passive = interaction()
  passive.context.goalGestureEnabled = false
  handler('handleGoalHeadingPointerDown', passive.context)(passive.event())
  assert.equal(passive.captured(), false)
  for (const patch of [{ shiftKey: true }, { altKey: true }, { button: 2 }]) {
    const { context, event, captured } = interaction()
    handler('handleGoalHeadingPointerDown', context)({ ...event(), ...patch })
    assert.equal(captured(), false)
  }
})

test('another pointer cannot overwrite or end the active drag', () => {
  const { context, event, headings, captured, completed } = interaction()
  handler('handleGoalHeadingPointerDown', context)(event())
  const before = headings.length
  const second = { ...event(50, 25), pointerId: 2 }
  handler('handleGoalHeadingPointerDown', context)(second)
  context.handleGoalHeadingPointerMove(second)
  handler('finishGoalHeading', context)(second, false)
  assert.equal(headings.length, before)
  assert.equal(captured(), true)
  assert.equal(completed(), 0)
})

test('mode/target changes and unmount release an unfinished drag', () => {
  const { context, event, captured } = interaction()
  const effect = expression((node, ast) => ts.isCallExpression(node) && node.expression.getText(ast) === 'useEffect'
    && node.arguments[0]?.getText(ast) === '() => clearGoalHeadingPointer' ? node.arguments[0] : undefined, context)
  const cleanup = effect()
  handler('handleGoalHeadingPointerDown', context)(event())
  cleanup()
  assert.equal(captured(), false)
  assert.equal(context.controlsRef.current.enabled, true)
  assert.equal(context.goalHeadingPointerRef.current, null)
})

test('a single press-drag-release selects the position and heading without a second press', () => {
  const { context, event, headings, selected, captured, completed } = interaction()
  context.pendingGoal = null; context.pendingGoalYaw = undefined; context.goalHeadingEditing = false
  handler('handleGoalHeadingPointerDown', context)(event(50, 50))
  assert.equal(selected.length, 1)
  assert.equal(headings.length, 0)
  assert.equal(captured(), true)
  const echoEffect = expression((node, ast) => ts.isCallExpression(node) && node.expression.getText(ast) === 'useEffect'
    && node.arguments[0]?.getText(ast).includes('pointer.goal !== pendingGoal') ? node.arguments[0] : undefined, context)
  context.goalHeadingEditing = true
  echoEffect()
  assert.equal(captured(), true, 'new target echo must not cancel its own drag')
  context.handleGoalHeadingPointerMove(event(75, 50))
  handler('finishGoalHeading', context)(event(75, 50), false)
  assert.equal(completed(), 1)
  assert.equal(captured(), false)
  assert.ok(Math.abs(headings.at(-1)!) < 1e-6)
  assert.equal(selected.length, 1)
  assert.ok(Math.hypot(selected[0].x, selected[0].y, selected[0].z! - .4) < 1e-10)
})

test('tap and cancelled first drag leave no fabricated direction or ready preview', () => {
  for (const cancelled of [false, true]) {
    const { context, event, headings, completed } = interaction()
    context.pendingGoal = null; context.pendingGoalYaw = undefined; context.goalHeadingEditing = false
    handler('handleGoalHeadingPointerDown', context)(event(50, 50))
    if (cancelled) context.handleGoalHeadingPointerMove(event(75, 50))
    handler('finishGoalHeading', context)(event(50, 50), cancelled)
    assert.equal(headings.at(-1), undefined)
    assert.equal(completed(), 0)
  }
})

test('a goal renders as an Orbit-style target beacon with tolerance ring and no default heading arrow', () => {
  const scene = new THREE.Scene()
  const pendingGoalArrowRef = { current: null as THREE.ArrowHelper | null }
  const pendingGoalVisualRef = { current: null as unknown }
  const cleanup = expression((node, ast) => ts.isCallExpression(node) && node.expression.getText(ast) === 'useEffect'
    && node.arguments[0]?.getText(ast).includes('const marker = new THREE.Group()') ? node.arguments[0] : undefined, {
    THREE, lingtuToThree, attachOrbitGoalMarker, markActivity: () => {}, sceneRef: { current: scene }, gridRef: { current: { position: { y: 0 } } },
    pendingGoal: { x: 2, y: 3, z: .4 }, pendingGoalStatus: 'ready', pendingGoalRadius: 0.45,
    underlayDisplayZ: undefined, plannedGoal: null, goalGestureEnabled: false, pendingGoalLabel: '点击目标',
    pendingGoalArrowRef, pendingGoalVisualRef, makeGoalLabel: () => assert.fail('an ordinary point needs no oversized label'),
    removeFrom: (parent: THREE.Scene, object: THREE.Object3D) => parent.remove(object),
  })()
  const marker = scene.children[0]
  assert.deepEqual(marker.position.toArray(), lingtuToThree([2, 3, .45]))
  const meshes: THREE.Mesh[] = []
  marker.traverse(child => { if (child instanceof THREE.Mesh) meshes.push(child) })
  assert.ok(meshes.some(mesh => mesh.name === 'goal-tolerance-fill' && mesh.geometry instanceof THREE.CircleGeometry && mesh.geometry.parameters.radius === 0.45))
  assert.ok(meshes.some(mesh => mesh.name === 'goal-pulse-ring'))
  assert.ok(meshes.some(mesh => mesh.geometry instanceof THREE.SphereGeometry))
  assert.ok(marker.getObjectByName('goal-drop-line'), 'elevated target renders a ground drop line')
  assert.equal(pendingGoalArrowRef.current!.visible, false)
  cleanup()
  assert.equal(pendingGoalVisualRef.current, null)
})

test('Orbit goal marker encodes status color, pulse gating, drop line, and distance-scaled beacon', () => {
  const readyRoot = new THREE.Group()
  const ready = attachOrbitGoalMarker(readyRoot, { status: 'ready', toleranceRadius: 0.6, elevationDelta: 0.05 })
  assert.ok(ready.visual.pulseRing, 'ready goal pulses')
  assert.equal(readyRoot.getObjectByName('goal-drop-line'), undefined, 'flat ground goal omits drop line')
  const readyMat = (readyRoot.getObjectByName('goal-tolerance-fill') as THREE.Mesh).material as THREE.MeshBasicMaterial
  assert.equal(readyMat.color.getHex(), GOAL_MARKER_COLORS.ready)

  const blockedRoot = new THREE.Group()
  const blocked = attachOrbitGoalMarker(blockedRoot, { status: 'blocked', toleranceRadius: 0.45, elevationDelta: 1.2 })
  assert.equal(blocked.visual.pulseRing, null, 'blocked goal does not pulse')
  assert.ok(blockedRoot.getObjectByName('goal-drop-line'), 'elevated goal shows drop line')
  assert.ok(blockedRoot.getObjectByName('goal-ground-projection'), 'elevated goal shows ground projection cross')

  const errorRoot = new THREE.Group()
  const errored = attachOrbitGoalMarker(errorRoot, { status: 'error' })
  assert.equal(errored.visual.pulseRing, null, 'error goal does not pulse')
  const errorMat = (errorRoot.getObjectByName('goal-tolerance-fill') as THREE.Mesh).material as THREE.MeshBasicMaterial
  assert.equal(errorMat.color.getHex(), GOAL_MARKER_COLORS.error)

  const camera = new THREE.PerspectiveCamera(48, 1, 0.1, 200)
  camera.position.set(0, 3, 0)
  updateGoalBeaconVisuals(ready.visual, camera, 300)
  const nearScale = ready.visual.beacon.scale.x
  camera.position.set(0, 40, 0)
  updateGoalBeaconVisuals(ready.visual, camera, 900)
  const farScale = ready.visual.beacon.scale.x
  assert.ok(farScale > nearScale && farScale <= 2.6, 'core beacon scales up with camera distance')
  assert.equal(readyRoot.getObjectByName('goal-tolerance-fill')!.scale.x, 1, 'physical tolerance footprint stays true scale')

  const active = createActiveGoalMarker(0.5)
  assert.ok(active.pulseRing, 'active navigation goal renders a pulsing beacon')

  const reticle = createHoverGoalReticle()
  assert.equal(reticle.root.visible, false)
  updateHoverGoalReticle(reticle, new THREE.Vector3(2, 0, -1), 0, 0.6)
  assert.equal(reticle.root.visible, true)
  assert.equal(reticle.toleranceRing.scale.x, 0.6)
  assert.equal(reticle.dropLine.visible, false)
  updateHoverGoalReticle(reticle, new THREE.Vector3(2, 1.5, -1), 0, 0.6)
  assert.equal(reticle.dropLine.visible, true)
  assert.equal(reticle.groundCross.visible, true)
  updateHoverGoalReticle(reticle, null, 0, 0.6)
  assert.equal(reticle.root.visible, false)
})

test('direction updates reuse the marker and update the existing arrow', () => {
  let marker: ts.CallExpression | undefined, direction: ts.CallExpression | undefined
  const visit = (node: ts.Node) => {
    if (ts.isCallExpression(node) && node.expression.getText(file) === 'useEffect') {
      if (node.arguments[0].getText(file).includes('const marker = new THREE.Group()')) marker = node
      if (node.arguments[0].getText(file).includes('arrow.setDirection')) direction = node
    }
    ts.forEachChild(node, visit)
  }
  visit(file)
  assert.ok(marker && direction)
  assert.doesNotMatch(marker.arguments[1].getText(file), /pendingGoalYaw/)
  const arrow = new THREE.ArrowHelper()
  expression(node => node === direction ? direction.arguments[0] : undefined, {
    THREE, markActivity: () => {}, pendingGoalArrowRef: { current: arrow }, pendingGoalYaw: undefined,
  })()
  assert.equal(arrow.visible, false)
  expression(node => node === direction ? direction.arguments[0] : undefined, {
    THREE, markActivity: () => {}, pendingGoalArrowRef: { current: arrow }, pendingGoalYaw: Math.PI / 2,
  })()
  assert.equal(arrow.visible, true)
  assert.ok(new THREE.Vector3(0, 1, 0).applyQuaternion(arrow.quaternion).distanceTo(new THREE.Vector3(0, 0, -1)) < 1e-6)
  arrow.dispose()
})

// P2-E: Manual elevated goal (> 1.2 m above floor) keeps vertical drop-line via floor/grid fallback,
// while normal surface picks on 1F or 2F omit the drop-line.
test('elevated goal keeps drop line', () => {
  const flatPts: number[] = []
  for (let xi = -10; xi <= 10; xi++) {
    for (let zi = -10; zi <= 10; zi++) {
      flatPts.push(xi * 0.25, 0.0, zi * 0.25)
    }
  }
  const flatGeo = new THREE.BufferGeometry()
  flatGeo.setAttribute('position', new THREE.Float32BufferAttribute(flatPts, 3))
  const flatCloud = new THREE.Points(flatGeo, new THREE.PointsMaterial())
  flatCloud.updateMatrixWorld()

  const twoFloorPts = [...flatPts]
  for (let xi = -10; xi <= 10; xi++) {
    for (let zi = -10; zi <= 10; zi++) {
      twoFloorPts.push(xi * 0.25, 2.0, zi * 0.25)
    }
  }
  const twoFloorGeo = new THREE.BufferGeometry()
  twoFloorGeo.setAttribute('position', new THREE.Float32BufferAttribute(twoFloorPts, 3))
  const twoFloorCloud = new THREE.Points(twoFloorGeo, new THREE.PointsMaterial())
  twoFloorCloud.updateMatrixWorld()

  const runGoalEffect = (opts: {
    pendingGoal: { x: number; y: number; z: number }
    cloud: THREE.Points
    mapFloors: Array<{ index: number; label: string; z: number; minZ: number; maxZ: number }>
    gridY?: number
  }) => {
    const scene = new THREE.Scene()
    const cleanup = expression((node, ast) => ts.isCallExpression(node) && node.expression.getText(ast) === 'useEffect'
      && node.arguments[0]?.getText(ast).includes('const marker = new THREE.Group()') ? node.arguments[0] : undefined, {
      THREE, lingtuToThree, attachOrbitGoalMarker, queryLocalGroundZ, computeFloorExplodeOffset, DEFAULT_EXPLODE_GAP_M,
      markActivity: () => {}, sceneRef: { current: scene },
      gridRef: { current: opts.gridY !== undefined ? { position: { y: opts.gridY } } : null },
      savedMapRef: { current: opts.cloud }, liveCloudRef: { current: null },
      pendingGoal: opts.pendingGoal, pendingGoalStatus: 'ready', pendingGoalRadius: 0.45,
      supportHeightM: 0.39, mapFloors: opts.mapFloors, explodedView: false,
      underlayDisplayZ: undefined, plannedGoal: null, pendingGoalLabel: '点击目标',
      pendingGoalArrowRef: { current: null }, pendingGoalVisualRef: { current: null },
      makeGoalLabel: () => undefined,
      removeFrom: (parent: THREE.Scene, object: THREE.Object3D) => parent.remove(object),
    })()
    const marker = scene.children[0]
    const drop = marker.getObjectByName('goal-drop-line')
    const cross = marker.getObjectByName('goal-ground-projection')
    const result = { hasDrop: Boolean(drop), crossY: cross?.position.y ?? 0 }
    cleanup()
    return result
  }

  // Manual displayZ = 1.89 - 0.39 + 0.02 = 1.52 over flat z=0 cloud retains ~1.52 m drop-line.
  const manual1f = runGoalEffect({ pendingGoal: { x: 0, y: 0, z: 1.89 }, cloud: flatCloud, mapFloors: [], gridY: 0 })
  assert.equal(manual1f.hasDrop, true, 'manual elevated goal must keep drop-line')
  assert.ok(Math.abs(manual1f.crossY - (-1.52 + 0.004)) < 0.02, `expected drop ≈ -1.52, got ${manual1f.crossY}`)

  // Manual elevated goal over 2F drops onto nearest lower detected floor (2F = 2.0), not 1F grid.
  const floors = [
    { index: 0, label: '1F', z: 0.0, minZ: -0.35, maxZ: 1.65 },
    { index: 1, label: '2F', z: 2.0, minZ: 1.65, maxZ: 4.4 },
  ]
  const manual2f = runGoalEffect({ pendingGoal: { x: 0, y: 0, z: 3.89 }, cloud: twoFloorCloud, mapFloors: floors, gridY: 0 })
  assert.equal(manual2f.hasDrop, true, 'manual goal above 2F must keep drop-line')
  assert.ok(Math.abs(manual2f.crossY - (-1.52 + 0.004)) < 0.02, `expected drop to 2F ≈ -1.52, got ${manual2f.crossY}`)

  // Normal surface picks on 1F (displayZ=0.02) and 2F (displayZ=2.02) have ~0 elevation delta and no drop-line.
  const surf1f = runGoalEffect({ pendingGoal: { x: 0, y: 0, z: 0.39 }, cloud: flatCloud, mapFloors: [], gridY: 0 })
  assert.equal(surf1f.hasDrop, false, 'normal 1F surface pick must not show drop-line')
  const surf2f = runGoalEffect({ pendingGoal: { x: 0, y: 0, z: 2.39 }, cloud: twoFloorCloud, mapFloors: floors, gridY: 0 })
  assert.equal(surf2f.hasDrop, false, 'normal 2F surface pick must not show drop-line')

  flatGeo.dispose(); (flatCloud.material as THREE.Material).dispose()
  twoFloorGeo.dispose(); (twoFloorCloud.material as THREE.Material).dispose()
})
