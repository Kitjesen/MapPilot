import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'
import test from 'node:test'
import { runInNewContext } from 'node:vm'
import ts from 'typescript'
import { sceneGoalHeight, navigationSupportHeightFromRunPlan, navigationPlanEndpoint } from '../src/services/navigationPreview.ts'
import { appendAdhocRouteDraftPoint, EMPTY_ROUTE_DRAFT } from '../src/services/routeDraft.ts'

const source = readFileSync(new URL('../src/components/SceneView.tsx', import.meta.url), 'utf8')
const goalHookSource = readFileSync(new URL('../src/hooks/useGoalPreview.ts', import.meta.url), 'utf8')
const goalCardSource = readFileSync(new URL('../src/components/scene/GoalConfirmCard.tsx', import.meta.url), 'utf8')
const file = ts.createSourceFile('SceneView.tsx', source, ts.ScriptTarget.Latest, true, ts.ScriptKind.TSX)
const goalHookFile = ts.createSourceFile('useGoalPreview.ts', goalHookSource, ts.ScriptTarget.Latest, true, ts.ScriptKind.TS)
const goalCardFile = ts.createSourceFile('GoalConfirmCard.tsx', goalCardSource, ts.ScriptTarget.Latest, true, ts.ScriptKind.TSX)
const ALL_FILES = [file, goalHookFile, goalCardFile] as const

function findNodeWithFile(predicate: (node: ts.Node, ast: ts.SourceFile) => boolean): { node: ts.Node; ast: ts.SourceFile } {
  for (const ast of ALL_FILES) {
    let found: ts.Node | undefined
    const visit = (node: ts.Node) => {
      if (!found && predicate(node, ast)) found = node
      ts.forEachChild(node, visit)
    }
    visit(ast)
    if (found) return { node: found, ast }
  }
  assert.fail('node not found in SceneView / useGoalPreview / GoalConfirmCard')
}

function findNode(predicate: (node: ts.Node, ast: ts.SourceFile) => boolean): ts.Node {
  return findNodeWithFile(predicate).node
}

function callbackWithFile(name: string): { expr: ts.Expression; ast: ts.SourceFile } {
  const { node, ast } = findNodeWithFile((n, a) => ts.isVariableDeclaration(n) && n.name.getText(a) === name)
  const declaration = node as ts.VariableDeclaration
  assert.ok(declaration.initializer && ts.isCallExpression(declaration.initializer))
  return { expr: declaration.initializer.arguments[0], ast }
}

function evaluateIn(expression: ts.Expression, ast: ts.SourceFile, context: Record<string, unknown>) {
  const code = ts.transpileModule(`(${expression.getText(ast)})`, {
    compilerOptions: { target: ts.ScriptTarget.ES2022, module: ts.ModuleKind.CommonJS, jsx: ts.JsxEmit.React, jsxFactory: 'jsx', jsxFragmentFactory: 'Fragment' },
  }).outputText
  if (!('isMappingWorkspace' in context)) context.isMappingWorkspace = false
  return runInNewContext(code, context)
}

function evaluate(expression: ts.Expression, context: Record<string, unknown>, ast: ts.SourceFile = file) {
  return evaluateIn(expression, ast, context)
}

function hasAttribute(node: ts.Node, ast: ts.SourceFile, name: string, value: string): node is ts.JsxOpeningElement | ts.JsxSelfClosingElement {
  return (ts.isJsxOpeningElement(node) || ts.isJsxSelfClosingElement(node))
    && node.attributes.properties.some(attribute => ts.isJsxAttribute(attribute)
      && attribute.name.getText(ast) === name && attribute.initializer?.getText(ast) === value)
}

test('fixed cloud slicing works without localization and remains fixed when the pose changes', () => {
  const context: Record<string, unknown> = {
    activeMap: '903', poseEpoch: null, cloudHeightModePreference: 'fixed',
    cloudHeightBase: null, fixedCloudHeight: null, poseAvailable: false, robotZ: 0,
    cloudHeightBelowBase: 1, cloudHeightAboveBase: 1, mapColorHeightRange: { min: 8, max: 12 },
  }
  const render = () => {
    for (const name of ['cloudHeightKey', 'cloudHeightMode', 'lastCloudHeight', 'followedCloudHeight',
      'currentFixedHeight', 'fixedHeightBase', 'displayHeight', 'cloudMinZ', 'cloudMaxZ']) {
      const declaration = findNode(node => ts.isVariableDeclaration(node) && node.name.getText(file) === name) as ts.VariableDeclaration
      context[name] = evaluate(declaration.initializer!, context)
    }
  }
  const effect = findNode(node => ts.isCallExpression(node) && node.expression.getText(file) === 'useEffect'
    && node.arguments[0]?.getText(file).includes('setFixedCloudHeight')) as ts.CallExpression
  context.setFixedCloudHeight = (update: (current: unknown) => unknown) => {
    context.fixedCloudHeight = update(context.fixedCloudHeight)
  }
  render()
  assert.equal(context.cloudMinZ, 9)
  assert.equal(context.cloudMaxZ, 11)
  evaluate(effect.arguments[0], context)()
  context.poseAvailable = true
  context.robotZ = 8.4
  render()
  evaluate(effect.arguments[0], context)()
  assert.equal(context.displayHeight, 10, 'new localization must not move a fixed slice')
  context.activeMap = 'second-map'
  context.poseAvailable = false
  context.mapColorHeightRange = { min: -2, max: 0 }
  render()
  assert.equal(context.displayHeight, -1, 'another map must not reuse the old slice')
  context.cloudHeightModePreference = 'follow'
  render()
  assert.equal(context.cloudMinZ, null, 'map heights are not a substitute for a robot pose')
  context.cloudHeightModePreference = 'all'
  render()
  assert.equal(context.cloudMaxZ, null)
  // Default (null preference) shows all floors so multi-floor 3D maps stay visible and pickable.
  context.cloudHeightModePreference = null
  context.poseAvailable = true
  context.robotZ = -0.1
  render()
  assert.equal(context.cloudHeightMode, 'all')
  assert.equal(context.cloudMaxZ, null)
})

test('preview explains missing, stale and non-map poses without weakening its pose gate', () => {
  const { node, ast } = findNodeWithFile((n, a) => ts.isVariableDeclaration(n) && n.name.getText(a) === 'previewDisabledReason')
  const declaration = node as ts.VariableDeclaration
  for (const [connected, odom, telemetryFresh, poseAvailable, expected] of [
    [false, null, false, false, '连接断开'],
    [true, null, false, false, '等待位姿'],
    [true, { ts: 1 }, false, false, '定位已过期'],
    [true, { frame_id: 'odom' }, true, false, '等待地图位姿'],
    [true, { frame_id: 'map' }, true, true, ''],
  ]) {
    assert.equal(evaluate(declaration.initializer!, { sseState: { connected }, odom, telemetryFresh, poseAvailable }, ast), expected)
  }
})

test('one surface-default picking mode reaches the shared single and route scene', () => {
  const state = findNode((node, ast) => ts.isVariableDeclaration(node) && /^\[goalPickMode(?:,\s*setGoalPickMode)?\]$/.test(node.name.getText(ast))) as ts.VariableDeclaration
  assert.ok(state.initializer && ts.isCallExpression(state.initializer))
  assert.equal(state.initializer.arguments[0].getText(file), "'surface'")
  const scene = findNode((node, ast) => ts.isJsxSelfClosingElement(node) && node.tagName.getText(ast) === 'Scene3D') as ts.JsxSelfClosingElement
  assert.match(scene.getText(file), /goalPickMode=\{goalPickMode\}/)
  assert.match(
    scene.getText(file),
    /navigationSelectionMode === 'route'\s*\?\s*\(modeCaps\.canUseRoutes && \(!routeDraftLocked \|\| waypointMissionActive\) \? handleRouteDraftPoint : undefined\)\s*:\s*\(canScenePick \? goal\.selectPendingGoal : undefined\)/,
  )
})

test('navigation workspace keeps scene dock free of legacy target and map pills', () => {
  const dock = findNode(node => ts.isVariableDeclaration(node) && node.name.getText(file) === 'sceneDockControls') as ts.VariableDeclaration
  assert.ok(dock.initializer)
  assert.doesNotMatch(dock.initializer.getText(file), /aria-label="目标选择"|aria-label="目标选择模式"|选地图/)
})

test('single and route callbacks preserve the same selected three-dimensional position', () => {
  const selectCb = callbackWithFile('selectPendingGoal')
  const routeCb = callbackWithFile('handleRouteDraftPoint')
  for (const height of [0.42, 1.8, 0]) {
    let selected: { x: number; y: number; z?: number } | undefined
    let heading: number | undefined = 1, editing = true
    const select = evaluate(selectCb.expr, {
      invalidatePendingGoalPreview() { },
      normalizeGoalHeight: (value: number | null) => value,
      sceneGoalHeight,
      navigationSupportHeight: .435,
      mapOdom: { z: 0.42 },
      setPendingGoal: (point: typeof selected) => { selected = point },
      setGoalPreviewError() { }, setGoalHeadingEditing(value: boolean) { editing = value }, setGoalYaw(value: number | undefined) { heading = value },
      onSelectFollowOff() { },
    }, selectCb.ast) as (x: number, y: number, z: number) => typeof selected
    const returned = select(1, 2, height)
    assert.equal(returned, selected, 'pointer heading must use the same normalized target stored by React')
    assert.equal(heading, undefined, 'a new point has no implied arrival direction')
    assert.equal(editing, false, 'a normal click must not enter heading editing')
    let route = EMPTY_ROUTE_DRAFT
    const add = evaluate(routeCb.expr, {
      waypointMissionActive: false,
      routeDraftLocked: false,
      mapOdom: { z: .42 },
      sceneGoalHeight,
      navigationSupportHeight: .435,
      routeDraftIdentity: { mapId: 'hall', contentEpoch: 1 },
      appendAdhocRouteDraftPoint,
      setRouteDraft: (update: (draft: typeof route) => typeof route) => { route = update(route) },
      setSavedDraftRoute() { },
      setRouteStartIntent() { },
      setRouteTaskError() { },
      setFollowRobot() { },
      showToast: () => assert.fail('a finite selected height should not produce a warning'),
    }, routeCb.ast) as (x: number, y: number, z: number) => void
    add(1, 2, height)
    assert.deepEqual(JSON.parse(JSON.stringify(selected)), { x: 1, y: 2, z: height })
    assert.deepEqual(route.points.map(point => ({ x: point.x, y: point.y, z: point.z })), [{ x: 1, y: 2, z: height }])
  }
})

test('single and route surface clicks convert to body height once and keep manual edits explicit', () => {
  const selectCb = callbackWithFile('selectPendingGoal')
  const routeCb = callbackWithFile('handleRouteDraftPoint')
  for (const support of [.435, .32, null]) {
    let selected: { x: number; y: number; z?: number } | undefined
    let warning: string | null = null
    const select = evaluate(selectCb.expr, {
      invalidatePendingGoalPreview() { }, normalizeGoalHeight: (value: number | null) => value,
      sceneGoalHeight, mapOdom: { z: .42 }, navigationSupportHeight: support,
      setPendingGoal: (point: typeof selected) => { selected = point },
      setGoalPreviewError: (message: string | null) => { warning = message }, setGoalHeadingEditing() { }, setGoalYaw() { },
      onSelectFollowOff() { },
    }, selectCb.ast) as (x: number, y: number, z: number, mode: string) => void
    select(1, 2, 3.6, 'surface')
    let route = EMPTY_ROUTE_DRAFT
    const add = evaluate(routeCb.expr, {
      waypointMissionActive: false,
      routeDraftLocked: false, routeDraftIdentity: { mapId: 'hall', contentEpoch: 1 },
      sceneGoalHeight, mapOdom: { z: .42 }, navigationSupportHeight: support,
      appendAdhocRouteDraftPoint,
      setRouteDraft: (update: (draft: typeof route) => typeof route) => { route = update(route) },
      setSavedDraftRoute() { }, setRouteStartIntent() { }, setRouteTaskError() { }, setFollowRobot() { },
      showToast: (message: string) => { warning = message },
    }, routeCb.ast) as (x: number, y: number, z: number, mode: string) => void
    add(1, 2, 3.6, 'surface')
    if (support === null) {
      assert.equal(selected?.z, undefined)
      assert.equal(route.points.length, 0)
      assert.match(warning!, /支撑高度/)
    } else {
      assert.equal(selected?.z, 3.6 + support)
      assert.equal(route.points[0].z, selected?.z)
      assert.equal(warning, null)
    }
  }
})

test('surface height configuration is bound to the active native Product session', async () => {
  const effect = findNode(node => ts.isCallExpression(node) && node.expression.getText(file) === 'useEffect'
    && node.arguments[0]?.getText(file).includes('api.fetchRuntimeDataflow()')) as ts.CallExpression
  for (const responseSession of ['current', 'previous']) {
    let saved: { session: string; supportHeight: number | null } | null = null
    const run = evaluate(effect.arguments[0], {
      sseState: { connected: true }, nativeSession: 'current',
      api: {
        fetchRuntimeDataflow: async () => ({
          runtime_boundary: { product_session_id: responseSession },
          run_plan: { host: { config: { octoplanner3d_support_height_m: .32 } } },
        })
      },
      safetyEnvelopeFromRunPlan: () => null, navigationSupportHeightFromRunPlan,
      setEnvelopeConfig: (value: typeof saved) => { saved = value },
    }) as () => () => void
    run()
    await Promise.resolve()
    if (responseSession === 'current') {
      assert.equal(saved?.supportHeight, .32)
      assert.equal(saved?.session, 'current')
    } else assert.equal(saved, null)
  }
  let resolve: (value: unknown) => void = () => { }
  let writes = 0
  const run = evaluate(effect.arguments[0], {
    sseState: { connected: true }, nativeSession: 'previous',
    api: { fetchRuntimeDataflow: () => new Promise(value => { resolve = value }) },
    safetyEnvelopeFromRunPlan: () => null, navigationSupportHeightFromRunPlan,
    setEnvelopeConfig: () => { writes++ },
  }) as () => () => void
  const cleanup = run()
  cleanup()
  resolve({ runtime_boundary: { product_session_id: 'previous' }, run_plan: {} })
  await Promise.resolve()
  assert.equal(writes, 0, 'a response from the old session must be discarded after rebind')
})

test('route selection cannot replace a missing picked height with the robot height', () => {
  let warnings = 0
  const routeCb = callbackWithFile('handleRouteDraftPoint')
  const add = evaluate(routeCb.expr, {
    waypointMissionActive: false,
    routeDraftLocked: false, routeDraftIdentity: { mapId: 'hall', contentEpoch: 1 },
    sceneGoalHeight, mapOdom: { z: .42 }, navigationSupportHeight: .435,
    appendAdhocRouteDraftPoint,
    setRouteDraft: () => assert.fail('a missing picked height cannot add a route point'),
    showToast: () => { warnings++ },
  }, routeCb.ast) as (x: number, y: number, z?: number) => void
  add(1, 2)
  add(1, 2, NaN)
  assert.equal(warnings, 2)
})

test('clearing target height invalidates preview without inventing zero; explicit zero remains valid', () => {
  const { node, ast } = findNodeWithFile((n, a) => hasAttribute(n, a, 'aria-label', '"目标高度（米）"'))
  const input = node as ts.JsxSelfClosingElement
  const change = input.attributes.properties.find(attribute => ts.isJsxAttribute(attribute) && attribute.name.getText(ast) === 'onChange') as ts.JsxAttribute
  assert.ok(change.initializer && ts.isJsxExpression(change.initializer) && change.initializer.expression)
  for (const value of ['', '  ', '0', '1.25']) {
    let selected: { x: number; y: number; z?: number } = { x: 1, y: 2, z: 0.42 }
    let error: string | null = null
    let invalidations = 0
    const update = evaluate(change.initializer.expression, {
      pendingGoal: selected,
      onInvalidatePreview: () => { invalidations++; error = null },
      onGoalChange: (point: typeof selected) => { selected = point },
      onGoalHeightError: (message: string) => { error = message },
    }, ast) as (event: { target: { value: string } }) => void
    update({ target: { value } })
    assert.equal(invalidations, 1)
    assert.equal(selected.z, value.trim() ? Number(value) : undefined)
    assert.equal(error, value.trim() ? null : '请输入目标高度')
    assert.equal(selected.x, 1)
    assert.equal(selected.y, 2)
  }
})

test('missing height or unfinished heading does not schedule an automatic preview request', () => {
  const { node, ast } = findNodeWithFile((n, a) => ts.isCallExpression(n) && n.expression.getText(a) === 'useEffect'
    && n.arguments[0]?.getText(a).includes('void handlePendingGoal(pendingGoal.x, pendingGoal.y, pendingGoal.z)'))
  const effect = node as ts.CallExpression
  for (const goalHeadingEditing of [false, true]) for (const goalYaw of [undefined, 0, Math.PI / 2]) for (const height of [undefined, 0, 1.25]) {
    let scheduled = 0
    const run = evaluate(effect.arguments[0], {
      pendingGoal: { x: 1, y: 2, z: height },
      previewCurrent: false,
      goalPreviewPending: false,
      goalSendPending: false,
      goalPreviewError: null,
      goalHeadingEditing,
      goalYaw,
      isMappingWorkspace: false,
      isMappingSession: false,
      isExplorationSession: false,
      observe: false,
      navigationSelectionMode: 'single',
      window: {
        setTimeout: () => { scheduled++; return 1 },
        clearTimeout() { },
      },
    }, ast) as () => unknown
    run()
    assert.equal(scheduled, height === undefined || goalHeadingEditing ? 0 : 1)
  }
})

test('the compact target card shows distance without a body-height metric', () => {
  const { node: panel } = findNodeWithFile((n, a) => hasAttribute(n, a, 'aria-label', '"导航目标"'))
  assert.ok(panel.parent && ts.isJsxElement(panel.parent))
  const { node: metricsNode, ast } = findNodeWithFile((n, a) => hasAttribute(n, a, 'className', '{styles.goalMetrics}'))
  const metrics = metricsNode.parent as ts.JsxElement
  assert.ok(metrics)
  assert.doesNotMatch(metrics.getText(ast), /机身高度|pendingGoal\.z/)
  assert.match(metrics.getText(ast), /selectedGoalDistance/)
  assert.doesNotMatch(metrics.getText(ast), /<details/)
})

test('optional heading can be set graphically, typed or cleared without an extra finish action', () => {
  const { node: inputNode, ast } = findNodeWithFile((n, a) => hasAttribute(n, a, 'aria-label', '"到达朝向（度）"'))
  const { node: buttonNode } = findNodeWithFile((n, a) => hasAttribute(n, a, 'aria-pressed', '{goalHeadingEditing}'))
  const input = inputNode as ts.JsxSelfClosingElement
  const button = buttonNode as ts.JsxOpeningElement
  let editing = false, yaw: number | undefined, invalidations = 0
  const context = {
    goalYaw: 0,
    onHeadingEditingChange(value: boolean) { editing = value },
    onHeadingChange(value: number | undefined) { yaw = value },
    onInvalidatePreview() { invalidations++ },
  }
  const eventHandler = (node: typeof input | typeof button, name: string) => {
    const attr = node.attributes.properties.find(item => ts.isJsxAttribute(item) && item.name.getText(ast) === name) as ts.JsxAttribute
    assert.ok(attr.initializer && ts.isJsxExpression(attr.initializer) && attr.initializer.expression)
    return evaluate(attr.initializer.expression, context, ast)
  }
  eventHandler(button, 'onClick')()
  assert.equal(editing, true)
  eventHandler(input, 'onBlur')({ currentTarget: { value: '90', valueAsNumber: 90 } })
  assert.equal(editing, false)
  assert.equal(yaw, Math.PI / 2)
  assert.equal(invalidations, 1)
  eventHandler(input, 'onBlur')({ currentTarget: { value: '', valueAsNumber: NaN } })
  assert.equal(yaw, undefined)
  assert.equal(editing, false)
})

test('changing the arrival radius invalidates the old preview without dispatching motion', () => {
  const { node, ast } = findNodeWithFile((n, a) => hasAttribute(n, a, 'value', '{goalAcceptanceRadius}'))
  const input = node as ts.JsxOpeningElement
  const change = input.attributes.properties.find(attribute => ts.isJsxAttribute(attribute) && attribute.name.getText(ast) === 'onChange') as ts.JsxAttribute
  assert.ok(change.initializer && ts.isJsxExpression(change.initializer) && change.initializer.expression)
  const calls: Array<string | number> = []
  const update = evaluate(change.initializer.expression, {
    onInvalidatePreview: () => calls.push('invalidate'),
    onAcceptanceRadiusChange: (radius: number) => calls.push(radius),
  }, ast) as (event: { target: { value: string } }) => void
  update({ target: { value: '0.8' } })
  assert.deepEqual(calls, ['invalidate', 0.8])
})

test('preview and submission preserve arrival tolerance while Scene3D visualizes the footprint', async () => {
  const scene = findNode((n, a) => ts.isJsxSelfClosingElement(n) && n.tagName.getText(a) === 'Scene3D')
  assert.match(scene.getText(file), /pendingGoalRadius=\{goal\.goalAcceptanceRadius\}/)
  const pendingGoal = { x: 2, y: 3, z: 1.25 }
  const requests: Array<Record<string, unknown>> = []
  const api = {
    constructGoalCandidate: async (request: Record<string, unknown>) => {
      requests.push(request)
      return { ok: true, target: pendingGoal, preview: { ok: true, feasible: true, frame_id: 'map', goal: pendingGoal, path: [pendingGoal] } }
    },
    sendGoal: async (x: number, y: number, options: Record<string, unknown>) => {
      requests.push({ x, y, ...options })
      return { ok: true }
    },
    formatCommandAck: () => 'accepted',
  }
  const context = {
    api, pendingGoal, navigationPlanEndpoint, goalHeadingEditing: false, plannedGoal: pendingGoal, goalAcceptanceRadius: 0.8, goalMaxSpeed: 0.4 as number | null, goalYaw: Math.PI / 2,
    goalPreviewRequest: { current: 0 }, normalizeGoalHeight: (z: number) => z,
    previewDisabledReason: '', goalSendPending: false, goalPreviewPending: false,
    previewCurrent: true, canSendGoal: true,
    setPendingGoalPreview() { }, setGoalPreviewError() { }, setGoalHeadingEditing() { }, setGoalPreviewPending() { },
    setPendingGoal() { }, setGoalSendPending() { }, showToast() { },
  }
  const previewCb = callbackWithFile('handlePendingGoal')
  const confirmCb = callbackWithFile('handleConfirmGoal')
  const preview = evaluate(previewCb.expr, context, previewCb.ast) as (x: number, y: number, z: number) => Promise<void>
  await preview(pendingGoal.x, pendingGoal.y, pendingGoal.z)
  assert.equal(requests.length, 1, 'preview must not submit a motion goal')
  const submit = evaluate(confirmCb.expr, context, confirmCb.ast) as () => Promise<void>
  await submit()
  assert.equal(requests.length, 2)
  for (const request of requests) {
    assert.equal(request.acceptance_radius_m, 0.8)
    assert.equal(request.z, 1.25)
    assert.equal(request.yaw, Math.PI / 2, 'preview and dispatch must use the displayed target heading')
    assert.equal(request.max_speed_mps, 0.4)
  }
  context.goalMaxSpeed = null
  await preview(pendingGoal.x, pendingGoal.y, pendingGoal.z)
  await submit()
  for (const request of requests.slice(2)) {
    assert.equal('max_speed_mps' in JSON.parse(JSON.stringify(request)), false,
      'default speed must leave the limit to the active navigation configuration')
  }
  context.goalMaxSpeed = 1.0
  await preview(pendingGoal.x, pendingGoal.y, pendingGoal.z)
  await submit()
  for (const request of requests.slice(4)) assert.equal(request.max_speed_mps, 1.0)
})

test('goal speed starts and resets to the active navigation configuration', () => {
  const { node, ast } = findNodeWithFile((n, a) => ts.isVariableDeclaration(n)
    && n.name.getText(a) === '[goalMaxSpeed, setGoalMaxSpeed]')
  const state = node as ts.VariableDeclaration
  assert.ok(state.initializer && ts.isCallExpression(state.initializer))
  assert.equal(state.initializer.arguments[0].getText(ast), 'null')
  assert.match(source, /goal\.setGoalMaxSpeed\(null\)\s+goal\.setGoalAcceptanceRadius\(0\.45\)/)
})

test('reconnection invalidates preview while map or product changes also clear the target', () => {
  const target = { x: 2, y: 3, z: 1.25 }
  let pending: typeof target | null = target
  let preview: object | null = { feasible: true }
  const request = { current: 4 }
  const { node: connNode, ast: connAst } = findNodeWithFile((n, a) => ts.isCallExpression(n)
    && n.expression.getText(a) === 'useEffect'
    && n.arguments[1]?.getText(a).includes('connectionResetKey'))
  const { node: sessNode, ast: sessAst } = findNodeWithFile((n, a) => ts.isCallExpression(n)
    && n.expression.getText(a) === 'useEffect'
    && n.arguments[1]?.getText(a).includes('sessionResetKey'))
  const connectionEffect = connNode as ts.CallExpression
  const identityEffect = sessNode as ts.CallExpression
  assert.match(source, /connectionResetKey:.*sseState\.connected/)
  assert.doesNotMatch(source.match(/sessionResetKey:[^\n]+/)?.[0] ?? '', /sseState\.connected/)
  assert.match(source, /sessionResetKey:.*session\?\.product_session_id/)
  const context = {
    setPendingGoal: (value: typeof pending) => { pending = value },
    setPendingGoalPreview: (value: null) => { preview = value },
    goalPreviewRequest: request,
    setGoalPreviewPending() { }, setGoalPreviewError() { }, setGoalHeadingEditing() { },
  }
    ; (evaluate(connectionEffect.arguments[0], context, connAst) as () => void)()
  assert.equal(pending, target)
  assert.equal(preview, null)
  assert.equal(request.current, 5, 'an in-flight preview from before disconnect must be ignored')
    ; (evaluate(identityEffect.arguments[0], context, sessAst) as () => void)()
  assert.equal(pending, null)
})


test('heading changes and clearing invalidate only the preview and preserve selected coordinates', () => {
  let invalidated = 0, heading: number | undefined = 0
  const target = { x: 1, y: 2, z: .435 }
  const headingCb = callbackWithFile('handleGoalHeadingChange')
  const change = evaluate(headingCb.expr, {
    goalSendPending: false, pendingGoal: target,
    invalidatePendingGoalPreview: () => { invalidated++ }, setGoalYaw: (value: number | undefined) => { heading = value },
    api: { sendGoal: () => assert.fail('heading must not dispatch movement') },
  }, headingCb.ast) as (yaw: number | undefined) => void
  change(Math.PI / 3)
  assert.equal(heading, Math.PI / 3); assert.equal(invalidated, 1)
  assert.deepEqual(target, { x: 1, y: 2, z: .435 })
  change(NaN); assert.equal(invalidated, 1)
  change(undefined)
  assert.equal(heading, undefined)
  assert.equal(invalidated, 2)
})

test('a candidate response does not replace the user-selected target', async () => {
  const selected = { x: 2, y: 3, z: .435 }
  let preview: unknown = null
  const previewCb = callbackWithFile('handlePendingGoal')
  const run = evaluate(previewCb.expr, {
    goalPreviewRequest: { current: 0 }, normalizeGoalHeight: (z: number) => z,
    navigationPlanEndpoint, previewDisabledReason: '', goalYaw: 0, goalHeadingEditing: false, goalAcceptanceRadius: .45, goalMaxSpeed: null,
    setPendingGoalPreview: (value: unknown) => { preview = value }, setGoalPreviewError() { }, setGoalPreviewPending() { },
    setPendingGoal: () => assert.fail('server normalization must not overwrite the selected point'),
    api: {
      constructGoalCandidate: async () => ({
        ok: true, target: { ...selected, x: 2.1 },
        preview: { ok: true, feasible: true, frame_id: 'map', goal: selected, path: [{ ...selected, x: 2.1 }] }
      })
    },
  }, previewCb.ast) as (x: number, y: number, z: number) => Promise<void>
  await run(selected.x, selected.y, selected.z)
  assert.ok(preview)
})

test('a late preview cannot restore an old heading and invalid endpoints cannot be confirmed', async () => {
  const target = { x: 2, y: 3, z: .435 }
  let resolve: (result: unknown) => void = () => { }
  let preview: unknown = null, error: string | null = null, sent = 0
  const context = {
    pendingGoal: target, goalPreviewRequest: { current: 0 }, normalizeGoalHeight: (z: number) => z,
    navigationPlanEndpoint, previewDisabledReason: '', goalYaw: 0, goalAcceptanceRadius: .45, goalMaxSpeed: null,
    setPendingGoalPreview: (value: unknown) => { preview = value },
    setGoalPreviewError: (value: string | null) => { error = value }, setGoalPreviewPending() { },
    goalSendPending: false, canSendGoal: true, goalHeadingEditing: false, goalPreviewPending: false,
    previewCurrent: true, plannedGoal: null,
    api: {
      constructGoalCandidate: () => new Promise(result => { resolve = result }),
      sendGoal: () => { sent++; return { ok: true } },
    },
  }
  const previewCb = callbackWithFile('handlePendingGoal')
  const invalidateCb = callbackWithFile('invalidatePendingGoalPreview')
  const confirmCb = callbackWithFile('handleConfirmGoal')
  const request = evaluate(previewCb.expr, context, previewCb.ast)
  const pending = request(target.x, target.y, target.z)
  evaluate(invalidateCb.expr, context, invalidateCb.ast)()
  resolve({ ok: true, preview: { ok: true, feasible: true, frame_id: 'map', goal: target, path: [target] } })
  await pending
  assert.equal(preview, null)
  const invalid = request(target.x, target.y, target.z)
  resolve({ ok: true, preview: { ok: true, feasible: true, frame_id: 'map', goal: target, path: [] } })
  await invalid
  assert.match(error!, /preview_result_invalid/)
  await evaluate(confirmCb.expr, context, confirmCb.ast)()
  assert.equal(sent, 0)
})

test('position-only goals preview and dispatch without inventing a heading', async () => {
  const pendingGoal = { x: 1, y: 2, z: .435 }
  const requests: Array<Record<string, unknown>> = []
  const context = {
    pendingGoal, goalSendPending: false, goalYaw: undefined,
    goalHeadingEditing: false, goalPreviewPending: false, previewCurrent: true, plannedGoal: pendingGoal,
    goalPreviewRequest: { current: 0 }, previewDisabledReason: '', goalAcceptanceRadius: .45, goalMaxSpeed: null,
    normalizeGoalHeight: (z: number) => z, navigationPlanEndpoint, canSendGoal: true,
    setPendingGoalPreview() { }, setGoalPreviewError() { }, setGoalPreviewPending() { }, setGoalSendPending() { },
    setPendingGoal() { }, setGoalHeadingEditing() { }, showToast() { },
    api: {
      constructGoalCandidate: async (request: Record<string, unknown>) => {
        requests.push(request)
        return { ok: true, preview: { ok: true, feasible: true, frame_id: 'map', goal: pendingGoal, path: [pendingGoal] } }
      },
      sendGoal: async (x: number, y: number, options: Record<string, unknown>) => {
        requests.push({ x, y, ...options }); return { ok: true }
      },
      formatCommandAck: () => 'accepted',
    },
  }
  const previewCb = callbackWithFile('handlePendingGoal')
  const confirmCb = callbackWithFile('handleConfirmGoal')
  const preview = evaluate(previewCb.expr, context, previewCb.ast)
  const submit = evaluate(confirmCb.expr, context, confirmCb.ast)
  await preview(1, 2, .435)
  assert.equal(requests.length, 1, 'clicking only previews; movement needs the start action')
  await submit()
  assert.equal(requests.length, 2)
  for (const request of requests) {
    const wire = JSON.parse(JSON.stringify(request))
    assert.equal('yaw' in wire, false)
    assert.equal(wire.x, 1); assert.equal(wire.y, 2); assert.equal(wire.z, .435)
    assert.equal(wire.acceptance_radius_m, .45)
  }
  context.goalHeadingEditing = true
  await preview(1, 2, .435)
  await submit()
  assert.equal(requests.length, 2, 'an explicitly started heading edit must finish or be cleared')
})

test('heading gestures require explicit editing and never capture ordinary point selection', () => {
  const scene = findNode((n, a) => ts.isJsxSelfClosingElement(n) && n.tagName.getText(a) === 'Scene3D') as ts.JsxSelfClosingElement
  const prop = (name: string) => {
    const attribute = scene.attributes.properties.find(item => ts.isJsxAttribute(item) && item.name.getText(file) === name) as ts.JsxAttribute
    assert.ok(attribute.initializer && ts.isJsxExpression(attribute.initializer) && attribute.initializer.expression)
    return attribute.initializer.expression
  }
  for (const navigationSelectionMode of ['browse', 'single', 'route']) for (const observe of [false, true]) for (const goalSendPending of [false, true]) for (const goalHeadingEditing of [false, true]) {
    const context = {
      navigationSelectionMode, observe, isMappingSession: false, stairEditing: false, mapEditing: false,
      routeDraftLocked: false, handleRouteDraftPoint() { },
      modeCaps: { canPickSingleGoal: true, canUseRoutes: true }, canScenePick: true,
      goal: { goalSendPending, goalHeadingEditing, selectPendingGoal() { }, handleGoalHeadingChange() { } },
    }
    const target = evaluate(prop('onPendingGoal'), context)
    const heading = evaluate(prop('onGoalHeadingChange'), context)
    const canSelect = !observe && !goalSendPending && navigationSelectionMode !== 'browse'
    assert.equal(typeof target === 'function', canSelect)
    assert.equal(typeof heading === 'function', canSelect && navigationSelectionMode === 'single' && goalHeadingEditing)
  }
})

test('target coordinates stay in collapsed details and heading starts blank', () => {
  const { node: input, ast } = findNodeWithFile((n, a) => hasAttribute(n, a, 'aria-label', '"到达朝向（度）"'))
  assert.match(input.getText(ast), /defaultValue=\{goalYaw === undefined \? ''/)
  assert.match(input.getText(ast), /placeholder="不限"/)
  let headingDetails: ts.Node | undefined = input.parent
  while (headingDetails && !(ts.isJsxElement(headingDetails) && headingDetails.openingElement.tagName.getText(ast) === 'details')) headingDetails = headingDetails.parent
  assert.ok(headingDetails, 'optional heading belongs in collapsed settings')
  const { node: endpoints } = findNodeWithFile((n, a) => hasAttribute(n, a, 'aria-label', '"目标位置对照"'))
  let container: ts.Node | undefined = endpoints.parent
  while (container && !(ts.isJsxElement(container) && container.openingElement.tagName.getText(ast) === 'details')) container = container.parent
  assert.ok(container, 'coordinates and optional settings stay inside collapsed details')
  const details = container as ts.JsxElement
  assert.equal(details.openingElement.tagName.getText(ast), 'details')
  assert.equal(details.openingElement.attributes.properties.some(attribute => ts.isJsxAttribute(attribute) && attribute.name.getText(ast) === 'open'), false)
  assert.match(details.getText(ast), /点击目标/)
  assert.match(details.getText(ast), /规划终点/)
  assert.match(details.getText(ast), /端点偏移/)
})


test('business workspaces expose distinct actions without starting a Product during render', () => {
  const dock = findNode((n, a) => ts.isVariableDeclaration(n) && n.name.getText(a) === 'sceneDockControls') as ts.VariableDeclaration
  assert.ok(dock.initializer)
  type Element = { type: string; props: Record<string, unknown> | null; children: unknown[] }
  const elements = (value: unknown): Element[] => {
    if (!value || typeof value !== 'object' || !('children' in value)) return []
    const element = value as Element
    return [element, ...element.children.flatMap(elements)]
  }
  for (const isMappingWorkspace of [false, true]) for (const isMappingSession of [false, true]) {
    let starts = 0, saves = 0
    const opened: Array<string | null> = []
    const rendered = evaluate(dock.initializer, {
      jsx: (type: string, props: Element['props'], ...children: unknown[]) => ({ type, props, children }),
      Fragment: 'fragment', styles: {}, MapPinned: 'map-icon', LocateFixed: 'location-icon', Target: 'target-icon',
      Maximize2: 'view-icon', Route: 'route-icon', Save: 'save-icon',
      isMappingWorkspace, isMappingSession, observe: false, productSwitchAllowed: true, productSwitchReason: '',
      stairEditing: false, mapEditing: false, workspaceTool: 'maps', drawerOpen: false,
      routeDraftLocked: false, routeDraft: { points: [] }, navigationSelectionMode: 'single', goalPickMode: 'plane',
      saveStatus: null, saveBlockedReason: '',
      onStartMapping: () => { starts++ }, setAutoProcess() { }, setTeleopMode() { }, setSaveModalOpen: () => { saves++ },
      onOpenSavedMap: (name: string | null) => opened.push(name),
      openWorkspaceTool() { }, selectNavigationMode() { }, setGoalPickMode() { },
    })
    assert.equal(starts, 0)
    assert.equal(saves, 0)
    assert.deepEqual(opened, [])
    const nodes = elements(rendered)
    const start = nodes.find(node => node.type === 'button' && elements(node).some(child => child.children.includes('开始建图')))
    const save = nodes.find(node => node.type === 'button' && elements(node).some(child => child.children.includes('保存地图')))
    const target = nodes.find(node => node.type === 'summary' && node.props?.['aria-label'] === '目标选择')
    assert.equal(Boolean(start), isMappingWorkspace && !isMappingSession)
    assert.equal(Boolean(save), isMappingWorkspace && isMappingSession)
    assert.equal(Boolean(target), false)
    if (start) {
      ; (start.props?.onClick as () => void)()
      assert.equal(starts, 1, 'only the explicit start action requests mapping')
    }
    const map = nodes.find(node => node.type === 'button' && elements(node).some(child => child.children.includes('已存地图')))
    assert.equal(Boolean(map), isMappingWorkspace)
    if (map) {
      ; (map.props?.onClick as () => void)()
      assert.deepEqual(opened, [null])
    }
  }
})

test('mapping workspace cannot select navigation targets or plan navigation previews', () => {
  const scene = findNode((n, a) => ts.isJsxSelfClosingElement(n) && n.tagName.getText(a) === 'Scene3D') as ts.JsxSelfClosingElement
  const prop = (name: string) => {
    const attribute = scene.attributes.properties.find(item => ts.isJsxAttribute(item) && item.name.getText(file) === name) as ts.JsxAttribute
    assert.ok(attribute.initializer && ts.isJsxExpression(attribute.initializer) && attribute.initializer.expression)
    return attribute.initializer.expression
  }
  for (const isMappingWorkspace of [false, true]) for (const isMappingSession of [false, true]) {
    const canNav = !isMappingWorkspace && !isMappingSession
    const context = {
      isMappingWorkspace, isMappingSession, observe: false, canProbeMapping: false,
      stairEditing: false, mapEditing: false, routeDraftLocked: false,
      navigationSelectionMode: 'single', workspaceTool: 'localization', drawerOpen: true,
      modeCaps: { canPickSingleGoal: canNav, canUseRoutes: canNav, canRelocalize: canNav }, canScenePick: canNav,
      handleRouteDraftPoint() { }, handleSceneRelocalize() { },
      goal: { goalSendPending: false, goalHeadingEditing: true, selectPendingGoal() { }, handleGoalHeadingChange() { } },
    }
    for (const name of ['onPendingGoal', 'onGoalHeadingChange', 'onRelocalize']) {
      assert.equal(typeof evaluate(prop(name), context) === 'function', !isMappingWorkspace && !isMappingSession, name)
    }
  }
  const { node: effectNode, ast: effectAst } = findNodeWithFile((n, a) => ts.isCallExpression(n) && n.expression.getText(a) === 'useEffect'
    && n.arguments[0]?.getText(a).includes('void handlePendingGoal(pendingGoal.x, pendingGoal.y, pendingGoal.z)'))
  const effect = effectNode as ts.CallExpression
  const run = evaluate(effect.arguments[0], {
    isMappingWorkspace: true, isMappingSession: false, isExplorationSession: false, observe: false,
    pendingGoal: { x: 1, y: 2, z: .435 }, previewCurrent: false, goalPreviewPending: false, goalSendPending: false, goalPreviewError: null,
    goalHeadingEditing: false, goalYaw: 0, navigationSelectionMode: 'single',
    window: { setTimeout: () => assert.fail('mapping workspace cannot schedule navigation preview') },
    handlePendingGoal: () => assert.fail('mapping workspace cannot preview a goal'),
  }, effectAst) as () => void
  run()
  const tool = findNode((n, a) => ts.isVariableDeclaration(n) && n.name.getText(a) === 'workspaceTool') as ts.VariableDeclaration
  assert.ok(tool.initializer)
  assert.equal(evaluate(tool.initializer, { isMappingWorkspace: true, selectedWorkspaceTool: 'localization' }), 'maps',
    'switching from navigation keeps its open localization drawer out of mapping')
  assert.equal(evaluate(tool.initializer, { isMappingWorkspace: false, selectedWorkspaceTool: 'localization' }), 'localization')
  const mappingSession = findNode((n, a) => ts.isVariableDeclaration(n) && n.name.getText(a) === 'isMappingSession') as ts.VariableDeclaration
  assert.ok(mappingSession.initializer)
  for (const currentProduct of ['map', 'nav', undefined]) {
    assert.equal(evaluate(mappingSession.initializer, { currentProduct, session: null, sseState: { mode: null }, workspace: 'mapping' }), currentProduct === 'map')
  }
})
