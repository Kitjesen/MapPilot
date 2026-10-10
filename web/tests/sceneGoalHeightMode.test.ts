import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'
import test from 'node:test'
import { runInNewContext } from 'node:vm'
import ts from 'typescript'
import { sceneGoalHeight } from '../src/services/navigationPreview.ts'
import { appendRouteDraftPoint, EMPTY_ROUTE_DRAFT } from '../src/services/routeDraft.ts'

const source = readFileSync(new URL('../src/components/SceneView.tsx', import.meta.url), 'utf8')
const file = ts.createSourceFile('SceneView.tsx', source, ts.ScriptTarget.Latest, true, ts.ScriptKind.TSX)

function findNode(predicate: (node: ts.Node) => boolean): ts.Node {
  let found: ts.Node | undefined
  const visit = (node: ts.Node) => {
    if (!found && predicate(node)) found = node
    ts.forEachChild(node, visit)
  }
  visit(file)
  assert.ok(found)
  return found
}

function callback(name: string): ts.Expression {
  const declaration = findNode(node => ts.isVariableDeclaration(node) && node.name.getText(file) === name) as ts.VariableDeclaration
  assert.ok(declaration.initializer && ts.isCallExpression(declaration.initializer))
  return declaration.initializer.arguments[0]
}

function evaluate(expression: ts.Expression, context: Record<string, unknown>) {
  const code = ts.transpileModule(`(${expression.getText(file)})`, {
    compilerOptions: { target: ts.ScriptTarget.ES2022, module: ts.ModuleKind.CommonJS },
  }).outputText
  return runInNewContext(code, context)
}

function hasAttribute(node: ts.Node, name: string, value: string): node is ts.JsxOpeningElement | ts.JsxSelfClosingElement {
  return (ts.isJsxOpeningElement(node) || ts.isJsxSelfClosingElement(node))
    && node.attributes.properties.some(attribute => ts.isJsxAttribute(attribute)
      && attribute.name.getText(file) === name && attribute.initializer?.getText(file) === value)
}

test('one plane-default picking mode reaches the shared single and route scene', () => {
  const state = findNode(node => ts.isVariableDeclaration(node) && node.name.getText(file) === '[goalPickMode, setGoalPickMode]') as ts.VariableDeclaration
  assert.ok(state.initializer && ts.isCallExpression(state.initializer))
  assert.equal(state.initializer.arguments[0].getText(file), "'plane'")
  const scene = findNode(node => ts.isJsxSelfClosingElement(node) && node.tagName.getText(file) === 'Scene3D') as ts.JsxSelfClosingElement
  assert.match(scene.getText(file), /goalPickMode=\{goalPickMode\}/)
  assert.match(scene.getText(file), /navigationSelectionMode === 'route' \? handleRouteDraftPoint : selectPendingGoal/)
})

test('the existing dock offers touch-accessible height choices independently of route selection', () => {
  const dock = findNode(node => ts.isVariableDeclaration(node) && node.name.getText(file) === 'sceneDockControls') as ts.VariableDeclaration
  assert.ok(dock.initializer)
  assert.match(dock.initializer.getText(file), /aria-label="选点方式"/)
  assert.match(dock.initializer.getText(file), /aria-pressed=\{goalPickMode === 'plane'\}/)
  assert.match(dock.initializer.getText(file), /aria-pressed=\{goalPickMode === 'surface'\}/)
  assert.match(dock.initializer.getText(file), /setGoalPickMode\('plane'\)/)
  assert.match(dock.initializer.getText(file), /setGoalPickMode\('surface'\)/)
  assert.doesNotMatch(dock.initializer.getText(file), /setNavigationSelectionMode/)
  const identity = findNode(node => hasAttribute(node, 'aria-label', '"当前地图与环境"'))
  assert.ok(identity.parent && ts.isJsxElement(identity.parent))
  assert.match(identity.parent.getText(file), /goalPickMode === 'surface' && <span>三维表面选点<\/span>/)
})

test('single and route callbacks preserve the same selected three-dimensional position', () => {
  for (const height of [0.42, 1.8, 0]) {
    let selected: { x: number; y: number; z?: number } | undefined
    const select = evaluate(callback('selectPendingGoal'), {
      invalidatePendingGoalPreview() {},
      normalizeGoalHeight: (value: number | null) => value,
      sceneGoalHeight,
      mapOdom: { z: 0.42 },
      setPendingGoal: (point: typeof selected) => { selected = point },
      setGoalPreviewError() {},
      setFollowRobot() {},
    }) as (x: number, y: number, z: number) => void
    select(1, 2, height)
    let route = EMPTY_ROUTE_DRAFT
    const add = evaluate(callback('handleRouteDraftPoint'), {
      routeDraftLocked: false,
      routeDraftIdentity: { mapId: 'hall', contentEpoch: 1 },
      appendRouteDraftPoint,
      setRouteDraft: (update: (draft: typeof route) => typeof route) => { route = update(route) },
      setSavedDraftRoute() {},
      setRouteStartIntent() {},
      setRouteTaskError() {},
      setFollowRobot() {},
      showToast: () => assert.fail('a finite selected height should not produce a warning'),
    }) as (x: number, y: number, z: number) => void
    add(1, 2, height)
    assert.deepEqual(JSON.parse(JSON.stringify(selected)), { x: 1, y: 2, z: height })
    assert.deepEqual(route.points.map(point => ({ x: point.x, y: point.y, z: point.z })), [{ x: 1, y: 2, z: height }])
  }
})

test('clearing target height invalidates preview without inventing zero; explicit zero remains valid', () => {
  const input = findNode(node => hasAttribute(node, 'aria-label', '"目标高度（米）"')) as ts.JsxSelfClosingElement
  const change = input.attributes.properties.find(attribute => ts.isJsxAttribute(attribute) && attribute.name.getText(file) === 'onChange') as ts.JsxAttribute
  assert.ok(change.initializer && ts.isJsxExpression(change.initializer) && change.initializer.expression)
  for (const value of ['', '  ', '0', '1.25']) {
    let selected: { x: number; y: number; z?: number } = { x: 1, y: 2, z: 0.42 }
    let error: string | null = null
    let invalidations = 0
    const update = evaluate(change.initializer.expression, {
      pendingGoal: selected,
      invalidatePendingGoalPreview: () => { invalidations++; error = null },
      setPendingGoal: (point: typeof selected) => { selected = point },
      setGoalPreviewError: (message: string) => { error = message },
    }) as (event: { target: { value: string } }) => void
    update({ target: { value } })
    assert.equal(invalidations, 1)
    assert.equal(selected.z, value.trim() ? Number(value) : undefined)
    assert.equal(error, value.trim() ? null : '请输入目标高度')
    assert.equal(selected.x, 1)
    assert.equal(selected.y, 2)
  }
})

test('a missing height does not schedule an automatic preview request', () => {
  const effect = findNode(node => ts.isCallExpression(node) && node.expression.getText(file) === 'useEffect'
    && node.arguments[0]?.getText(file).includes('void handlePendingGoal(pendingGoal.x, pendingGoal.y, pendingGoal.z)')) as ts.CallExpression
  for (const height of [undefined, 0, 1.25]) {
    let scheduled = 0
    const run = evaluate(effect.arguments[0], {
      pendingGoal: { x: 1, y: 2, z: height },
      previewCurrent: false,
      goalSendPending: false,
      isMappingSession: false,
      observe: false,
      navigationSelectionMode: 'single',
      window: {
        setTimeout: () => { scheduled++; return 1 },
        clearTimeout() {},
      },
    }) as () => unknown
    run()
    assert.equal(scheduled, height === undefined ? 0 : 1)
  }
})

test('the compact target card shows height even while settings are closed', () => {
  const panel = findNode(node => hasAttribute(node, 'aria-label', '"导航目标"'))
  assert.ok(panel.parent && ts.isJsxElement(panel.parent))
  const header = panel.parent.children.find(child => ts.isJsxElement(child)
    && child.openingElement.attributes.properties.some(attribute => ts.isJsxAttribute(attribute)
      && attribute.name.getText(file) === 'className'
      && attribute.initializer?.getText(file) === '{styles.goalConfirmHeader}')) as ts.JsxElement
  assert.ok(header)
  assert.match(header.getText(file), /pendingGoal\.z\.toFixed\(2\)/)
  assert.match(header.getText(file), /请输入目标高度/)
  assert.doesNotMatch(header.getText(file), /<details/)
})
