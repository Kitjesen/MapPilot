import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'
import { createRequire } from 'node:module'
import test from 'node:test'
import { runInNewContext } from 'node:vm'
import ts from 'typescript'

const source = readFileSync(new URL('../src/components/SheetGrabber.tsx', import.meta.url), 'utf8')
const script = ts.transpileModule(source, { compilerOptions: {
  target: ts.ScriptTarget.ES2022, jsx: ts.JsxEmit.ReactJSX, module: ts.ModuleKind.CommonJS,
} }).outputText

function drag(distance: number, ms: number, end = 'pointerup', reduce = false) {
  const require = createRequire(import.meta.url)
  const exports: Record<string, (props: object) => { props: Record<string, (event: object) => void> }> = {}
  const style = { translate: '', removeProperty() { this.translate = '' } }
  let closed = false
  let animated = false
  const motion = { onfinish: null as (() => void) | null }
  const panel = { clientHeight: 400, style, animate() { animated = true; return motion } }
  const handle = { parentElement: panel, setPointerCapture() {} }
  runInNewContext(script, {
    exports, window: { matchMedia: () => ({ matches: reduce }) },
    require: (id: string) => id === 'react' ? { useRef: () => ({ current: null }) } : require(id),
  })
  const { props } = exports.SheetGrabber({ onDismiss: () => { closed = true } })
  const start = { currentTarget: handle, isPrimary: true, button: 0, pointerId: 2, timeStamp: 0, clientY: 100 }
  const finish = { ...start, type: end, timeStamp: ms, clientY: 100 + distance }
  props.onPointerDown(start)
  props.onPointerMove(finish)
  assert.ok(style.translate)
  const release = end === 'pointerup' ? props.onPointerUp : props.onPointerCancel
  release(finish)
  props.onLostPointerCapture({ ...finish, type: 'lostpointercapture' })
  assert.equal(style.translate, '')
  assert.equal(animated, !reduce)
  if (!reduce) assert.equal(closed, false)
  motion.onfinish?.()
  return closed
}

test('short, upward and cancelled pulls return to the sheet', () => {
  assert.equal(drag(45, 480), false)
  assert.equal(drag(-100, 130), false)
  assert.equal(drag(160, 500, 'pointercancel'), false)
})

test('drag and flick dismiss with and without motion', () => {
  assert.equal(drag(125, 480), true)
  assert.equal(drag(45, 110), true)
  assert.equal(drag(125, 480, 'pointerup', true), true)
  assert.equal(drag(10, 50, 'pointerup', true), false)
})
