import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'
import { createRequire } from 'node:module'
import test, { type TestContext } from 'node:test'
import { runInNewContext } from 'node:vm'
import ts from 'typescript'
import { operatorToastMessage } from '../src/hooks/useToast.ts'
import { formatCommandError, GatewayApiError } from '../src/services/api.ts'
import { operatorReasonMessage } from '../src/services/navigationStatus.ts'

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

function createHookRunner() {
  const states: unknown[] = []
  const refs: Array<{ current: unknown }> = []
  const effects: Array<{ fn: () => void | (() => void); deps?: unknown[]; cleanup?: void | (() => void) }> = []
  let sIdx = 0
  let rIdx = 0
  let eIdx = 0
  const sameDeps = (a?: unknown[], b?: unknown[]) =>
    Boolean(a && b && a.length === b.length && a.every((v, i) => Object.is(v, b[i])))

  return {
    refs,
    effects,
    reset() { sIdx = 0; rIdx = 0; eIdx = 0 },
    reactMock: {
      memo: <T>(c: T) => c,
      lazy: () => () => null,
      Suspense: 'Suspense',
      useId: () => 'test-id',
      useCallback: <T>(fn: T) => fn,
      useMemo: <T>(fn: () => T) => fn(),
      useRef: (initial: unknown) => {
        const idx = rIdx++
        if (!(idx in refs)) refs[idx] = { current: initial }
        return refs[idx]
      },
      useState: (initial: unknown) => {
        const idx = sIdx++
        if (!(idx in states)) states[idx] = typeof initial === 'function' ? (initial as () => unknown)() : initial
        return [states[idx], (next: unknown) => {
          states[idx] = typeof next === 'function' ? (next as (prev: unknown) => unknown)(states[idx]) : next
        }]
      },
      useEffect: (fn: () => void | (() => void), deps?: unknown[]) => {
        const idx = eIdx++
        const prev = effects[idx]
        if (!prev || !sameDeps(prev.deps, deps)) {
          effects[idx] = { fn, deps, cleanup: prev?.cleanup }
        }
      },
    },
    flushEffects() {
      for (const entry of effects) {
        if (!entry) continue
        if (typeof entry.cleanup === 'function') entry.cleanup()
        entry.cleanup = entry.fn()
      }
    },
    runChangedEffects(prevEntries: Array<(() => void | (() => void)) | undefined>) {
      for (let i = 0; i < effects.length; i++) {
        if (effects[i].fn !== prevEntries[i]) {
          if (typeof effects[i].cleanup === 'function') effects[i].cleanup()
          effects[i].cleanup = effects[i].fn()
        }
      }
    },
    snapshotFns() {
      return effects.map(e => e?.fn)
    },
    cleanup() {
      for (const entry of effects) {
        if (typeof entry?.cleanup === 'function') entry.cleanup()
      }
    },
  }
}

function cssZIndex(css: string, selector: RegExp): number {
  const match = css.match(selector)
  assert.ok(match, `missing CSS rule ${selector}`)
  const z = match[0].match(/z-index:\s*(\d+)/)
  assert.ok(z, `missing z-index in ${selector}`)
  return Number(z[1])
}

// #1: ModalShell keeps dialog open and preserves focus across parent re-renders with fresh callbacks.
test('ModalShell does not reopen on new onClose/initialFocus refs and invokes latest onClose', () => {
  const runner = createHookRunner()
  const windowHandlers = new Map<string, (e: Record<string, unknown>) => void>()
  class MockElement {
    isConnected = true
    focused = 0
    focus() { this.focused += 1 }
  }
  const opener = new MockElement()
  const input = new MockElement()
  const exports: Record<string, (props: Record<string, unknown>) => { props: Record<string, unknown> }> = {}
  runInNewContext(transpile('components/Modal.tsx'), {
    exports,
    HTMLElement: MockElement,
    document: { body: {}, activeElement: opener },
    window: {
      addEventListener: (k: string, h: (e: Record<string, unknown>) => void) => windowHandlers.set(k, h),
      removeEventListener: (k: string) => windowHandlers.delete(k),
    },
    require: (name: string) => {
      if (name === 'react') return runner.reactMock
      if (name === 'react-dom') return { createPortal: (node: unknown) => node }
      if (name.endsWith('.css')) return { default: {} }
      return require(name)
    },
  })

  let opens = 0
  let closes = 0
  let closeVersion = 0
  const dialogEl = {
    open: false,
    show() { this.open = true; opens += 1 },
    showModal() { this.open = true; opens += 1 },
    close() { this.open = false; closes += 1 },
    querySelector: () => null,
  }

  runner.reset()
  const view1 = exports.ModalShell({
    open: true,
    nonBlocking: true,
    title: '保存地图',
    initialFocus: { current: input },
    onClose: () => { closeVersion = 1 },
  })
  ;(view1.props.ref as { current: unknown }).current = dialogEl
  const snap1 = runner.snapshotFns()
  runner.flushEffects()
  assert.equal(opens, 1)
  assert.equal(closes, 0)
  assert.equal(input.focused, 1)

  // Parent re-renders with new inline onClose & initialFocus object.
  runner.reset()
  exports.ModalShell({
    open: true,
    nonBlocking: true,
    title: '保存地图',
    initialFocus: { current: input },
    onClose: () => { closeVersion = 2 },
  })
  runner.runChangedEffects(snap1)
  assert.equal(opens, 1, 're-render must not reopen dialog')
  assert.equal(closes, 0, 're-render must not close dialog')
  assert.equal(input.focused, 1, 're-render must not steal focus')

  // Escape uses the updated onClose callback via ref.
  let prevented = false
  let stopped = false
  windowHandlers.get('keydown')!({
    key: 'Escape',
    defaultPrevented: false,
    preventDefault() { prevented = true },
    stopPropagation() { stopped = true },
  })
  assert.equal(prevented, true)
  assert.equal(stopped, true)
  assert.equal(closeVersion, 2)
  runner.cleanup()
})

// #5: SensorMonitor workspace sits below nonBlocking modal and NotificationBell, both below SettingsMenu and emergencyStop.
test('z-index layering keeps Save Map and NotificationBell above SensorMonitor and below Settings/E-stop', () => {
  const sensorCss = readSrc('components/SensorMonitor.module.css')
  const modalCss = readSrc('components/Modal.module.css')
  const bellCss = readSrc('components/NotificationBell.module.css')
  const settingsCss = readSrc('components/SettingsMenu.module.css')
  const topbarCss = readSrc('components/Topbar.module.css')
  const appCss = readSrc('App.css')

  const modeBarZ = cssZIndex(appCss, /\.mode-switcher-bar\s*\{[^}]*\}/)
  const topbarExpandedZ = cssZIndex(topbarCss, /\.topbar:not\(\.collapsed\)\s*\{[^}]*\}/)
  const sensorZ = cssZIndex(sensorCss, /\.workspace\s*\{[^}]*\}/)
  const nonBlockingZ = cssZIndex(modalCss, /\.dialog\.nonBlocking\s*\{[^}]*\}/)
  const bellZ = cssZIndex(bellCss, /\.stack\s*\{[^}]*\}/)
  const settingsZ = cssZIndex(settingsCss, /\.backdrop\s*\{[^}]*\}/)
  const estopZ = cssZIndex(topbarCss, /\.emergencyStop\s*\{[^}]*\}/)

  assert.ok(topbarExpandedZ > modeBarZ, `expanded topbar (${topbarExpandedZ}) must sit above mode bar (${modeBarZ})`)
  assert.ok(sensorZ < nonBlockingZ, `sensor workspace (${sensorZ}) must sit below nonBlocking modal (${nonBlockingZ})`)
  assert.ok(sensorZ < bellZ, `sensor workspace (${sensorZ}) must sit below NotificationBell (${bellZ})`)
  assert.ok(nonBlockingZ < settingsZ && bellZ < settingsZ, 'popovers stay below SettingsMenu')
  assert.ok(settingsZ < estopZ, 'SettingsMenu stays below emergencyStop')
})

// #3, #6, #7, #8, #23, #24: Cross-subagent CSS/DOM contracts and shell layout rules.
test('shell layout rules cover MapEditor slot hiding, sideDocked chat, E-stop strip, Topbar wrap, Toast offset, and canExecutePlan', () => {
  const appCss = readSrc('App.css')
  const appTsx = readSrc('App.tsx')
  const topbarCss = readSrc('components/Topbar.module.css')
  const toastCss = readSrc('components/Toast.module.css')

  // #3: Hide .global-task-slot while MapEditor is active.
  assert.match(appCss, /\.app:has\(\[data-map-editor="true"\]\)\s+\.global-task-slot\s*\{\s*display:\s*none;\s*\}/)

  // #24: Side-docked conversation clears translateX(-50%) on .global-task-slot.
  assert.match(appCss, /\.global-task-slot:has\(\[data-side-docked="true"\]\)\s*\{[^}]*left:\s*auto;[^}]*right:\s*20px;[^}]*bottom:\s*84px;[^}]*width:\s*min\(368px,\s*calc\(100vw - 40px\)\);[^}]*transform:\s*none;/s)
  assert.match(appCss, /@media \(max-width: 760px\)\s*\{[\s\S]*\.global-task-slot:has\(\[data-side-docked="true"\]\)\s*\{[^}]*left:\s*12px;[^}]*right:\s*12px;[^}]*width:\s*auto;[^}]*bottom:\s*76px;/s)

  // #23: canExecutePlan matches send() preconditions.
  assert.match(appTsx, /canExecutePlan=\{[\s\S]*!agentConversation\.active[\s\S]*!agentConversation\.sending[\s\S]*!agentConversation\.pending[\s\S]*!agentConversation\.uploading[\s\S]*!agentConversation\.sessionBusy[\s\S]*!agentConversation\.snapshot\?\.metadata\?\.archived[\s\S]*!agentConversation\.draft\.trim\(\)[\s\S]*agentConversation\.attachments\.length === 0[\s\S]*!agentConversation\.replyTo[\s\S]*Boolean\(agentConversation\.options\)/)

  // #6: E-stop keeps SystemAlertStrip visible on Maps tab.
  assert.match(appTsx, /hidden=\{!sceneWorkspace && !estop\}/)

  // #7: 50vw clamp scoped to >=1200px; 701-1199px uses full width and wraps .dockContent.
  assert.doesNotMatch(topbarCss, /@media \(max-width: 1480px\) and \(min-width: 701px\)/)
  assert.match(topbarCss, /@media \(min-width: 1200px\) and \(max-width: 1720px\)[\s\S]*50vw/)
  assert.match(topbarCss, /@media \(max-width: 1199px\) and \(min-width: 701px\)[\s\S]*max-width:\s*calc\(100vw - 32px\)[\s\S]*flex-wrap:\s*wrap/)

  // #8: ToastContainer offsets below mode bar and alerts on 641-1199px before 640px override.
  const idx1199 = toastCss.indexOf('@media (max-width: 1199px)')
  const idx640 = toastCss.indexOf('@media (max-width: 640px)')
  assert.ok(idx1199 > 0 && idx640 > idx1199)
  assert.match(toastCss, /@media \(max-width: 1199px\)\s*\{[\s\S]*top:\s*114px;[\s\S]*top:\s*156px;/)
})

// #9: SettingsMenu backdrop drag guard, Esc guards, Shift+Tab from panel root; RecordingHistory seek Esc.
test('SettingsMenu guards backdrop drag, honors defaultPrevented/IME Esc, and wraps Shift+Tab from panel', () => {
  const runner = createHookRunner()
  const docHandlers = new Map<string, (e: Record<string, unknown>) => void>()
  const doc = {
    body: {},
    activeElement: { focus() {} } as unknown,
    addEventListener: (k: string, h: (e: Record<string, unknown>) => void) => docHandlers.set(k, h),
    removeEventListener: (k: string) => docHandlers.delete(k),
  }
  const exports: Record<string, (props: Record<string, unknown>) => { props: Record<string, unknown> } | null> = {}
  runInNewContext(transpile('components/SettingsMenu.tsx'), {
    exports,
    document: doc,
    window: { location: { search: '' } },
    URLSearchParams,
    require: (name: string) => {
      if (name === 'react') return runner.reactMock
      if (name === 'react-dom') return { createPortal: (node: unknown) => node }
      if (name === './SheetGrabber') return { SheetGrabber: () => null }
      if (name === './SegmentedControl') return { SegmentedControl: 'div' }
      if (name.endsWith('.css')) return { default: {} }
      if (name.includes('services/agentConversation')) {
        return { CONVERSATION_PERMISSION_MODES: ['read_only', 'default', 'full_access'], isConversationPermission: () => true }
      }
      if (name.includes('agentConversation/') || name.includes('botProfile') || name.includes('api') || name.includes('floatingWidgetLayout')) {
        return new Proxy({}, { get: () => () => null })
      }
      if (name.endsWith('/i18n')) return { text: (_l: string, _en: string, zh: string) => zh }
      if (name.includes('recordingStatus')) return { RECORDING_STATUS_POLL_MS: 3000 }
      return require(name)
    },
  })

  let closes = 0
  runner.reset()
  const portal = exports.SettingsMenu({
    open: true,
    onClose: () => { closes += 1 },
    theme: 'light',
    resolvedTheme: 'light',
    onThemeChange() {},
    locale: 'zh',
    onLocaleChange() {},
    sseState: { session: null, slamDiag: null },
    localNowS: 100,
    showToast() {},
  })!

  let lastFocused = 0
  const first = { focus() {}, getClientRects: () => [1], matches: () => false }
  const last = { focus() { lastFocused += 1 }, getClientRects: () => [1], matches: () => false }
  const panelEl = { focus() {}, querySelector: () => first, querySelectorAll: () => [first, last] }
  runner.refs[0].current = panelEl
  runner.flushEffects()

  // Backdrop click after drag originating inside panel must NOT close.
  const backdropTarget = {}
  const innerTarget = {}
  ;(portal.props.onPointerDown as (e: unknown) => void)({ target: innerTarget, currentTarget: backdropTarget })
  ;(portal.props.onClick as (e: unknown) => void)({ target: backdropTarget, currentTarget: backdropTarget })
  assert.equal(closes, 0)

  // Backdrop click originating on backdrop closes.
  ;(portal.props.onPointerDown as (e: unknown) => void)({ target: backdropTarget, currentTarget: backdropTarget })
  ;(portal.props.onClick as (e: unknown) => void)({ target: backdropTarget, currentTarget: backdropTarget })
  assert.equal(closes, 1)

  // Esc when defaultPrevented or isComposing must NOT close.
  const onKey = docHandlers.get('keydown')!
  onKey({ key: 'Escape', defaultPrevented: true, isComposing: false, preventDefault() {} })
  onKey({ key: 'Escape', defaultPrevented: false, isComposing: true, preventDefault() {} })
  assert.equal(closes, 1)

  // Shift+Tab when focus is on panel itself wraps to lastControl.
  doc.activeElement = panelEl
  let prevented = false
  onKey({ key: 'Tab', shiftKey: true, preventDefault() { prevented = true } })
  assert.equal(prevented, true)
  assert.equal(lastFocused, 1)

  // RecordingHistory seek input stops Esc propagation & prevents default.
  const historySrc = readSrc('components/RecordingHistory.tsx')
  assert.match(historySrc, /else if \(event\.key === 'Escape'\)\s*\{\s*event\.preventDefault\(\)\s*event\.stopPropagation\(\)/)
  runner.cleanup()
})

// #10: TeleopPanel respects defaultPrevented on Esc and reveals precision/connecting states.
test('TeleopPanel ignores defaultPrevented Escape and surfaces precision/connecting in data-attention', () => {
  const teleopSrc = readSrc('components/TeleopPanel.tsx')
  assert.match(teleopSrc, /const onKeyDown = \(event: KeyboardEvent\) => \{\s*if \(event\.defaultPrevented\) return/)
  assert.match(teleopSrc, /data-attention=\{precisionMode \|\| !enabled \|\| openState === 'connecting'/)
  assert.match(readSrc('components/TeleopPanel.module.css'), /\.connection\[data-attention="true"\]\[data-precision="true"\]/)
})

// #11: SensorFrame default heights and container queries do not hide channels/details.
test('SensorFrame raises joints/acoustic default heights and CSS stops hiding details/channels', () => {
  const frameSrc = readSrc('components/sensors/SensorFrame.tsx')
  const sensorCss = readSrc('components/SensorMonitor.module.css')
  const inspectorCss = readSrc('components/MeasurementInspector.module.css')

  assert.match(frameSrc, /joints:\s*520/)
  assert.match(frameSrc, /acoustic:\s*420/)
  assert.doesNotMatch(sensorCss, /@container sensor-card \(max-height: 440px\)[\s\S]*\.channels[\s\S]*display:\s*none/)
  assert.doesNotMatch(inspectorCss, /\.body\s*>\s*details\s*\{\s*display:\s*none/)
})

// #12: Touch pointer enter/leave do not pause toasts; pointercancel snaps back without dismissing.
test('Toast ignores non-mouse hover pause and snaps back on pointercancel without dismissing', () => {
  const runner = createHookRunner()
  const exports: Record<string, (props: Record<string, unknown>) => { props: Record<string, unknown> } | null> = {}
  runInNewContext(transpile('components/Toast.tsx'), {
    exports,
    document: { body: {} },
    performance: { now: () => 100 },
    require: (name: string) => {
      if (name === 'react') return runner.reactMock
      if (name === 'react-dom') return { createPortal: (node: unknown) => node }
      if (name.endsWith('.css')) return { default: {} }
      return require(name)
    },
  })

  let paused = 0
  let resumed = 0
  let dismissed = 0
  runner.reset()
  const container = exports.ToastContainer({
    toasts: [{ id: 1, message: '测试', kind: 'info' }],
    dismiss: () => { dismissed += 1 },
    onPause: () => { paused += 1 },
    onResume: () => { resumed += 1 },
  })!

  ;(container.props.onPointerEnter as (e: unknown) => void)({ pointerType: 'touch' })
  ;(container.props.onPointerLeave as (e: unknown) => void)({ pointerType: 'touch' })
  assert.equal(paused, 0)
  assert.equal(resumed, 0)

  ;(container.props.onPointerEnter as (e: unknown) => void)({ pointerType: 'mouse' })
  ;(container.props.onPointerLeave as (e: unknown) => void)({ pointerType: 'mouse' })
  assert.equal(paused, 1)
  assert.equal(resumed, 1)

  // Swipe past threshold then pointercancel -> must snap back, never dismiss.
  const toastNode = (container.props.children as Array<{ type: (p: Record<string, unknown>) => { props: Record<string, unknown> }; props: Record<string, unknown> }>)[0]
  const toastEl = toastNode.type(toastNode.props)
  const removedProps: string[] = []
  ;(toastEl.props.ref as { current: unknown }).current = {
    style: {
      setProperty() {},
      removeProperty(prop: string) { removedProps.push(prop) },
      opacity: '0.4',
    },
  }
  const currentTarget = {
    setPointerCapture() {},
    hasPointerCapture: () => true,
    releasePointerCapture() {},
  }
  ;(toastEl.props.onPointerDown as (e: unknown) => void)({ button: 0, pointerId: 7, clientX: 10, target: { closest: () => null }, currentTarget })
  ;(toastEl.props.onPointerMove as (e: unknown) => void)({ pointerId: 7, clientX: 140 })
  ;(toastEl.props.onPointerCancel as (e: unknown) => void)({ pointerId: 7, clientX: 140, currentTarget })
  assert.equal(dismissed, 0)
  assert.ok(removedProps.includes('--swipe-x'))
  assert.ok(removedProps.includes('opacity'))
})

// #18 & #35: menuEvents keeps hover menu open while activeElement is inside, prevents default on Esc;
// CurrentTaskCard uses name="lingtu-menu"; NotificationBell restores focus & touch dismiss opacity.
test('menuEvents respects focus inside hover menu and calls preventDefault on Esc', (t: TestContext) => {
  t.mock.timers.enable({ apis: ['setTimeout'] })
  const rootHandlers = new Map<string, (e: Record<string, unknown>) => void>()
  const docHandlers = new Map<string, (e: Record<string, unknown>) => void>()
  const selectControl = {}
  const summary = { contains: () => false, focus() {} }
  const menu = {
    open: true,
    hasAttribute: () => true,
    contains: (node: unknown) => node === menu || node === selectControl,
    querySelector: () => summary,
  }
  const doc = {
    activeElement: selectControl as unknown,
    addEventListener: (k: string, h: (e: Record<string, unknown>) => void) => docHandlers.set(k, h),
    removeEventListener: (k: string) => docHandlers.delete(k),
  }
  const exports: { useMenuDismiss?: (root: object, enabled?: boolean) => void } = {}
  let cleanup: (() => void) | undefined
  runInNewContext(transpile('components/menuEvents.ts'), {
    exports,
    document: doc,
    setTimeout,
    clearTimeout,
    require: () => ({ useEffect: (fn: () => (() => void) | undefined) => { cleanup = fn() } }),
  })
  exports.useMenuDismiss!({
    current: {
      querySelectorAll: () => [menu],
      addEventListener: (k: string, h: (e: Record<string, unknown>) => void) => rootHandlers.set(k, h),
      removeEventListener: (k: string) => rootHandlers.delete(k),
    },
  }, true)
  t.after(() => cleanup?.())

  // Leaving while focus stays inside (<select> popup open) keeps menu open.
  rootHandlers.get('pointerout')!({ type: 'pointerout', pointerType: 'mouse', target: selectControl, relatedTarget: null })
  t.mock.timers.tick(250)
  assert.equal(menu.open, true)

  // Esc closes menu and calls preventDefault().
  let prevented = false
  docHandlers.get('keydown')!({ key: 'Escape', defaultPrevented: false, preventDefault() { prevented = true } })
  assert.equal(menu.open, false)
  assert.equal(prevented, true)

  // Esc when nothing is open does not preventDefault().
  prevented = false
  docHandlers.get('keydown')!({ key: 'Escape', defaultPrevented: false, preventDefault() { prevented = true } })
  assert.equal(prevented, false)

  assert.match(readSrc('components/CurrentTaskCard.tsx'), /<details key=\{identity\.task_id\} name="lingtu-menu"/)
  const bellSrc = readSrc('components/NotificationBell.tsx')
  assert.match(bellSrc, /event\.preventDefault\(\)\s*event\.stopPropagation\(\)\s*setOpen\(false\)\s*triggerRef\.current\?\.focus\(\)/)
  assert.match(readSrc('components/NotificationBell.module.css'), /@media \(hover: none\)\s*\{\s*\.cardDismiss\s*\{\s*opacity:\s*0\.72;/)
})

// #34: Topbar only suppresses click when drag starts on collapseButton.
test('Topbar drag handle does not swallow the next collapsed-button click', () => {
  const topbarSrc = readSrc('components/Topbar.tsx')
  assert.match(topbarSrc, /fromCollapseButton:\s*handle === collapseButtonRef\.current/)
  assert.match(topbarSrc, /if \(drag\.moved && drag\.fromCollapseButton\)/)
  assert.match(topbarSrc, /suppressClickRef\.current = false/)
})

// #36: SensorSettings broadcasts display updates to live NumericCard and ImuMonitor cards.
test('SensorSettings dispatches sensor-display-change and NumericCard/ImuMonitor listen', () => {
  const settingsSrc = readSrc('components/SensorSettings.tsx')
  const numericSrc = readSrc('components/sensors/NumericCard.tsx')
  const imuSrc = readSrc('components/ImuMonitor.tsx')

  assert.match(settingsSrc, /dispatchEvent\(new CustomEvent\('lingtu:sensor-display-change'/)
  assert.match(numericSrc, /addEventListener\('lingtu:sensor-display-change'/)
  assert.match(imuSrc, /addEventListener\('lingtu:sensor-display-change'/)
})

// #37: useVideoDecodeRate does not write or clear video.srcObject; useVideoFrame guards assignment.
test('useVideoDecodeRate leaves video.srcObject untouched and useVideoFrame guards reassignment', () => {
  const decodeExports: Record<string, unknown> = {}
  let effect: (() => (() => void) | undefined) | undefined
  runInNewContext(transpile('hooks/useVideoDecodeRate.ts'), {
    exports: decodeExports,
    performance: { now: () => 0 },
    require: () => ({
      useState: () => [null, () => {}],
      useEffect: (fn: typeof effect) => { effect = fn },
    }),
  })
  const stream = { id: 'live-stream' }
  let writes = 0
  let currentSrc: unknown = stream
  const video = {
    get srcObject() { return currentSrc },
    set srcObject(value: unknown) { writes += 1; currentSrc = value },
    requestVideoFrameCallback: () => 1,
    cancelVideoFrameCallback() {},
  }
  ;(decodeExports.useVideoDecodeRate as (ref: object, s: object, e: boolean) => number | null)({ current: video }, stream, true)
  const cleanup = effect?.()
  cleanup?.()
  assert.equal(writes, 0, 'useVideoDecodeRate must never write video.srcObject')
  assert.equal(currentSrc, stream, 'existing video.srcObject must remain intact')
  assert.match(readSrc('hooks/useVideoFrame.ts'), /if \(video\.srcObject !== stream\) video\.srcObject = stream/)
})

// #41: Toast 502/503/504 regex preserves closing parens; non-debug surfaces hide raw errors/codes/FPS.
test('operator copy preserves balanced parens on 502/503/504 and hides raw errors/codes/FPS in non-debug mode', () => {
  for (const status of [502, 503, 504]) {
    const formatted = formatCommandError(new GatewayApiError(status), '保存失败')
    const toast = operatorToastMessage(formatted)
    assert.ok(toast.includes('（服务未响应）'), `closing paren lost in: ${toast}`)
    assert.ok(!toast.includes(`HTTP ${status}`))
  }
  assert.equal(operatorToastMessage('failed (HTTP 503)'), 'failed (Service unavailable)')
  assert.equal(operatorReasonMessage('unknown_internal_code', 'zh', false), '导航受限')
  assert.equal(operatorReasonMessage('unknown_internal_code', 'en', false), 'Navigation limited')
  assert.equal(operatorReasonMessage('unknown_internal_code', 'zh', true), '导航状态：unknown_internal_code')

  assert.match(readSrc('components/scene/CameraPip.tsx'), /debugMode && useWebRTCCamera && cameraVideoFps !== null/)
  assert.match(readSrc('components/SettingsMenu.tsx'), /\{debug \? `：\$\{error\}` : ''\}/)
  assert.match(readSrc('components/LocalizationCard.tsx'), /debug \? error : \(locale === 'en' \? 'Satellite data unavailable' : '卫星数据读取失败'\)/)
  assert.match(readSrc('components/sensors/NumericCard.tsx'), /\{debugMode \? error : '数据读取失败'\}/)
  assert.match(readSrc('components/sensors/LidarCard.tsx'), /debugMode && cloud\?\.frameId/)
  assert.match(readSrc('components/sensors/LidarCard.tsx'), /\{debugMode \? scan\.error : '点云连接中断'\}/)
  assert.match(readSrc('components/TeleopPanel.tsx'), /showToast\(isDebugMode\(\) \? `恢复控制失败：\$\{reason\}` : '恢复控制失败', 'error'\)/)
  assert.doesNotMatch(readSrc('components/RecordingPanel.tsx'), /样本统计暂不可用/)
  assert.match(readSrc('App.tsx'), /text\(locale, 'Close', '关闭'\)/)
})
