import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'
import { createRequire } from 'node:module'
import test from 'node:test'
import { runInNewContext } from 'node:vm'
import ts from 'typescript'

const require = createRequire(import.meta.url)

interface View {
  type: unknown
  props: {
    [key: string]: unknown
    children?: unknown
    className?: string
    onClick?: () => void
  }
}

function descendants(view: unknown): View[] {
  if (Array.isArray(view)) return view.flatMap(descendants)
  if (!view || typeof view !== 'object' || !('props' in view)) return []
  const node = view as View
  return [node, ...descendants(node.props.children)]
}

function label(view: unknown): string {
  if (Array.isArray(view)) return view.map(label).join('')
  if (typeof view === 'string') return view
  return view && typeof view === 'object' && 'props' in view ? label((view as View).props.children) : ''
}

function settings(search = '') {
  const states: unknown[] = []
  const refs: Array<{ current: unknown }> = []
  const effects: Array<() => void | (() => void)> = []
  const handlers = new Map<string, (event: Record<string, unknown>) => void>()
  let stateIndex = 0, refIndex = 0, lazyIndex = 0, restored = 0
  const document = {
    body: {},
    activeElement: { focus() { restored++ } },
    addEventListener: (name: string, handler: (event: Record<string, unknown>) => void) => handlers.set(name, handler),
    removeEventListener: (name: string) => handlers.delete(name),
  }
  const window = { location: { search } }
  const source = readFileSync(new URL('../src/components/SettingsMenu.tsx', import.meta.url), 'utf8')
  const exports: { SettingsMenu?: (props: Record<string, unknown>) => View | null } = {}
  const lazyNames = ['SlamStatusPanel', 'RuntimeDataflowView', 'PlannerTuning', 'LocalizationCard', 'SensorSettings', 'RecordingPanel']
  runInNewContext(ts.transpileModule(source, {
    compilerOptions: {
      target: ts.ScriptTarget.ES2022,
      module: ts.ModuleKind.CommonJS,
      jsx: ts.JsxEmit.ReactJSX,
    },
  }).outputText, {
    exports,
    document,
    window,
    URLSearchParams,
    require: (name: string) => {
      if (name === 'react') return {
        lazy: () => lazyNames[lazyIndex++],
        Suspense: 'Suspense',
        useCallback: (fn: unknown) => fn,
        useEffect: (effect: () => void) => effects.push(effect),
        useRef: (current: unknown) => refs[refIndex++] ?? (refs[refIndex - 1] = { current }),
        useState: (initial: unknown) => {
          const index = stateIndex++
          if (!(index in states)) states[index] = typeof initial === 'function' ? (initial as () => unknown)() : initial
          return [states[index], (next: unknown) => {
            states[index] = typeof next === 'function' ? (next as (prev: unknown) => unknown)(states[index]) : next
          }]
        },
      }
      if (name === 'react-dom') return { createPortal: (view: unknown) => view }
      if (name === './SheetGrabber') return { SheetGrabber: () => null }
      if (name === './SegmentedControl') return { SegmentedControl: 'div' }
      if (name === './agentConversation/ModelConnections') return { ModelConnections: () => null }
      if (name === './agentConversation/Bot') return { Bot: () => null }
      if (name === './agentConversation/BotStudio') return { BotStudio: () => null }
      if (name === '../services/agentConversation.ts') return {
        CONVERSATION_PERMISSION_MODES: ['read_only', 'default', 'full_access'],
        isConversationPermission: (v: unknown) => ['read_only', 'default', 'full_access'].includes(String(v)),
      }
      if (name === '../services/botProfile.ts') return {
        fetchBotRosterFromServer: async () => [],
        readBotRoster: () => [],
        readCurrentBotId: () => 'lingtu-default',
        saveBotProfile: (v: unknown) => v,
        saveBotProfileToServer: async (v: unknown) => v,
        setCurrentBotId: () => ({}),
      }
      if (name === '../services/recordingStatus') return { RECORDING_STATUS_POLL_MS: 3000 }
      if (name === '../i18n') return { text: (_locale: string, _en: string, zh: string) => zh }
      if (name === '../services/api') return { fetchHealth: () => new Promise(() => {}), fetchRecordingStatus: () => new Promise(() => {}) }
      if (name === './floatingWidgetLayout') return { resetAllLayouts: () => {} }
      if (name.endsWith('.css')) return { expandedPanel: 'expanded' }
      return require(name)
    },
  })
  const sseState = { session: null, slamDiag: null }
  const showToast = () => {}
  let closes = 0
  let theme = 'light'
  return {
    refs,
    effects,
    handlers,
    document,
    sseState,
    showToast,
    restored: () => restored,
    closes: () => closes,
    theme: () => theme,
    render(open = true) {
      stateIndex = 0; refIndex = 0; effects.length = 0
      return exports.SettingsMenu!({
        open,
        onClose: () => { closes++ },
        theme,
        resolvedTheme: theme === 'dark' ? 'dark' : 'light',
        onThemeChange(next: string) { theme = next },
        locale: 'zh',
        onLocaleChange() {},
        sseState,
        localNowS: 123,
        showToast,
      })
    },
  }
}

function expandSubcomponents(view: unknown): View[] {
  const result: View[] = []
  const visit = (node: unknown) => {
    if (Array.isArray(node)) { node.forEach(visit); return }
    if (!node || typeof node !== 'object' || !('props' in node)) return
    const v = node as View
    result.push(v)
    if (typeof v.type === 'function') {
      visit((v.type as (props: Record<string, unknown>) => unknown)(v.props))
      return
    }
    visit(v.props.children)
  }
  visit(view)
  return result
}

function click(view: View | null, name: string) {
  const button = expandSubcomponents(view).find(node => node.type === 'button' && label(node) === name)
  assert.ok(button, `missing button ${name}`)
  button.props.onClick?.()
}

test('selecting Black activates the dark theme', () => {
  const ui = settings()
  const root = ui.render()
  const group = descendants(root).find(node => node.props['aria-label'] === '主题')
  const buttons = descendants(group).filter(node => node.type === 'button')
  assert.deepEqual(buttons.map(label), ['跟随系统', '浅色', '黑色'])
  assert.deepEqual(buttons.map(node => node.props['aria-pressed']), [false, true, false])
  click(root, '黑色')
  assert.equal(ui.theme(), 'dark')
  const black = descendants(ui.render()).find(node => node.type === 'button' && label(node) === '黑色')
  assert.equal(black?.props['aria-pressed'], true)
})

test('settings renders exactly 4 clean tabs and hides engineering tools without ?debug=1', () => {
  const ui = settings('')
  const root = ui.render()
  const nav = descendants(root).find(node => node.type === 'nav')!
  const tabLabels = descendants(nav).filter(node => node.type === 'button').map(label)
  assert.deepEqual(tabLabels, ['通用', '助手', '设备', '系统'])

  click(root, '系统')
  const nodes = expandSubcomponents(ui.render())
  const details = nodes.filter(node => node.type === 'details')
  const summaries = details.map(node => label(descendants(node).find(child => child.type === 'summary')))
  assert.deepEqual(summaries, ['运行日志', '数据记录', '高级诊断'])
  const advanced = details[2]
  assert.equal(advanced.props.open, undefined)
  const slam = descendants(advanced).find(node => node.type === 'SlamStatusPanel')!
  assert.equal(slam.props.sseState, ui.sseState)
  assert.equal(slam.props.showToast, ui.showToast)
  assert.equal(slam.props.locale, 'zh')
  assert.equal(slam.props.debug, false)
  const card = descendants(advanced).find(node => node.type === 'LocalizationCard')!
  assert.equal(card.props.sseState, ui.sseState)
  assert.equal(card.props.localNowS, 123)
  assert.equal(card.props.locale, 'zh')
  assert.equal(card.props.debug, false)
  assert.equal(nodes.some(node => node.type === 'button' && (label(node) === '数据链路' || label(node) === '规划调参')), false)
  assert.equal(ui.closes(), 0)
  assert.equal(ui.render(false), null)
})

test('engineering tools open inside system settings only when ?debug=1 is set and return cleanly', () => {
  const ui = settings('?debug=1')
  click(ui.render(), '系统')
  for (const [title, component] of [['数据链路', 'RuntimeDataflowView'], ['规划调参', 'PlannerTuning']]) {
    click(ui.render(), title)
    const nodes = expandSubcomponents(ui.render())
    const embedded = nodes.find(node => node.type === component)
    assert.ok(embedded, `missing ${component}`)
    assert.ok(nodes.some(node => node.props.role === 'dialog' && String(node.props.className).includes('expanded')))
    if (component === 'RuntimeDataflowView') assert.equal(embedded.props.sseState, ui.sseState)
    if (component === 'PlannerTuning') assert.equal(embedded.props.showToast, ui.showToast)
    click(ui.render(), '返回')
    assert.equal(expandSubcomponents(ui.render()).some(node => node.type === component), false)
  }
})

test('settings keeps keyboard focus trapped, Escape dismissal and opener restoration', () => {
  const ui = settings('?debug=1')
  click(ui.render(), '系统')
  click(ui.render(), '数据链路')
  ui.render()
  let focused = 0, wrapped = 0, prevented = 0
  const first = { focus() { focused++ }, getClientRects: () => [1], matches: () => false }
  const last = { focus() { wrapped++ }, getClientRects: () => [1], matches: () => false }
  ui.refs[0].current = { focus() { focused++ }, querySelector: () => first, querySelectorAll: () => [first, last] }
  const cleanup = ui.effects[0]()
  ui.effects[1]()
  assert.equal(focused, 2)
  ui.document.activeElement = first
  ui.handlers.get('keydown')!({ key: 'Tab', shiftKey: true, preventDefault() { prevented++ } })
  assert.equal(wrapped, 1)
  ui.document.activeElement = last
  ui.handlers.get('keydown')!({ key: 'Tab', shiftKey: false, preventDefault() { prevented++ } })
  assert.equal(focused, 3)
  ui.handlers.get('keydown')!({ key: 'Escape', preventDefault() { prevented++ } })
  assert.equal(ui.closes(), 1)
  assert.equal(prevented, 3)
  if (cleanup) cleanup()
  assert.equal(ui.handlers.has('keydown'), false)
  assert.equal(ui.restored(), 1)
})
