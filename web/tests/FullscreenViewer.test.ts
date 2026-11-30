import assert from 'node:assert/strict'
import { createRequire } from 'node:module'
import { readFileSync } from 'node:fs'
import { runInNewContext } from 'node:vm'
import test from 'node:test'
import ts from 'typescript'

const require = createRequire(import.meta.url)
const source = ts.transpileModule(readFileSync(new URL('../src/components/agentConversation/FullscreenViewer.tsx', import.meta.url), 'utf8'), {
  compilerOptions: { target: ts.ScriptTarget.ES2022, module: ts.ModuleKind.CommonJS, jsx: ts.JsxEmit.ReactJSX },
}).outputText

function render(props: Record<string, unknown>) {
  const exports: Record<string, unknown> = {}
  runInNewContext(source, { exports, document: {}, require: (name: string) => {
    if (name === 'react') return require('react')
    if (name === 'lucide-react') return { Maximize2: () => null, X: () => null }
    if (name.endsWith('.css')) return { default: new Proxy({}, { get: (_target, key) => key }) }
    return require(name)
  } })
  const react = require('react')
  return require('react-dom/server').renderToStaticMarkup(react.createElement(exports.FullscreenViewer, props)) as string
}

test('renders every viewer kind with accessible title and content', () => {
  const image = render({ open: true, title: '现场照片', kind: 'image', src: '/photo.jpg', onClose() {} })
  assert.match(image, /role="dialog"/)
  assert.match(image, /aria-label="现场照片"/)
  assert.match(image, /src="\/photo.jpg"/)

  const video = render({ open: true, title: '巡检录像', kind: 'video', src: '/clip.mp4', onClose() {} })
  assert.match(video, /<video[^>]*src="\/clip.mp4"/)
  assert.match(video, /controls=""/)

  const table = render({ open: true, title: '测量结果', kind: 'table', table: { columns: ['点位', '数值'], rows: [['A-01', 12.4], ['A-02', null]] }, onClose() {} })
  assert.match(table, /<th[^>]*>点位<\/th>/)
  assert.match(table, /12\.4/)
  assert.match(table, /—/)

  const map = render({ open: true, title: '地图预览', kind: 'map', children: 'MAP_SCENE', onClose() {} })
  assert.match(map, /MAP_SCENE/)
})

test('closed viewer renders no overlay', () => {
  assert.equal(render({ open: false, title: '隐藏', kind: 'image', src: '/x', onClose() {} }), '')
})

test('updating onClose while open does not re-run focus lifecycle and Escape calls latest handler', () => {
  let effectRuns = 0
  let cleanupRuns = 0
  let focusCount = 0
  const listeners = new Map<string, (event: unknown) => void>()
  const fakeBody = { style: { overflow: '' } }
  const fakeDocument = {
    activeElement: null,
    body: fakeBody,
    addEventListener(type: string, fn: (event: unknown) => void) { listeners.set(type, fn) },
    removeEventListener(type: string) { listeners.delete(type) },
  }
  const slots: Array<{ value?: unknown; deps?: unknown[]; cleanup?: () => void }> = []
  let cursor = 0
  let pendingEffects: Array<() => void> = []
  const fakeReact = {
    ...require('react'),
    useRef(initial: unknown) {
      const slot = cursor++
      if (!(slot in slots)) slots[slot] = { value: { current: slot === 0 ? { focus() { focusCount++ } } : initial } }
      return slots[slot].value
    },
    useEffect(fn: () => void | (() => void), deps: unknown[]) {
      const slot = cursor++
      const prev = slots[slot]
      if (!prev?.deps || deps.some((v, i) => !Object.is(v, prev.deps?.[i]))) {
        pendingEffects.push(() => {
          if (prev?.cleanup) {
            if (slot === 3) cleanupRuns++
            prev.cleanup()
          }
          if (slot === 3) effectRuns++
          slots[slot] = { deps, cleanup: fn() || undefined }
        })
      }
    },
  }
  const exports: Record<string, unknown> = {}
  runInNewContext(source, {
    exports,
    document: fakeDocument,
    HTMLElement: class {},
    require: (name: string) => {
      if (name === 'react') return fakeReact
      if (name === 'react-dom') return { createPortal: (node: unknown) => node }
      if (name === 'lucide-react') return { Maximize2: () => null, X: () => null }
      if (name.endsWith('.css')) return { default: new Proxy({}, { get: (_target, key) => key }) }
      return require(name)
    },
  })
  const Viewer = exports.FullscreenViewer as (props: Record<string, unknown>) => unknown
  const runRender = (onClose: () => void) => {
    cursor = 0
    pendingEffects = []
    Viewer({ open: true, title: '图片', kind: 'image', src: '/a.jpg', onClose })
    pendingEffects.forEach(fn => fn())
  }
  const calls: string[] = []
  runRender(() => calls.push('first'))
  assert.equal(effectRuns, 1)
  assert.equal(focusCount, 1)

  runRender(() => calls.push('second'))
  assert.equal(effectRuns, 1, 're-render with new onClose must not re-run open lifecycle')
  assert.equal(cleanupRuns, 0)
  assert.equal(focusCount, 1, 'focus must not reset on parent re-render')

  const keydown = listeners.get('keydown')
  assert.ok(keydown)
  keydown({ key: 'Escape', preventDefault() {}, stopPropagation() {} })
  assert.deepEqual(calls, ['second'])
})
