import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'
import { createRequire } from 'node:module'
import test from 'node:test'
import { runInNewContext } from 'node:vm'
import ts from 'typescript'
import { extractHeadings, renderMarkdown } from '../src/guide/markdown.ts'
import { conversationToolNames, knownConversationModels, type ConversationOptions, type ConversationSnapshot, type ConversationSubmission } from '../src/services/agentConversation.ts'
import { extractAgentRecipe } from '../src/services/agentRecipe.ts'
import { addModelMarks } from '../src/components/agentConversation/modelMentions.ts'
import { conversationDependency } from './agentConversationFixtures.ts'
import type { useAgentConversation } from '../src/hooks/useAgentConversation.ts'
import type { FollowSelection } from '../src/services/api.ts'
import type { AgentRecipe } from '../src/services/agentRecipe.ts'

const require = createRequire(import.meta.url)

function readSrc(relPath: string): string {
  return readFileSync(new URL(`../src/${relPath}`, import.meta.url), 'utf8')
}

function compileTs(relPath: string): string {
  return ts.transpileModule(readSrc(relPath), {
    compilerOptions: { target: ts.ScriptTarget.ES2022, module: ts.ModuleKind.CommonJS, jsx: ts.JsxEmit.ReactJSX },
  }).outputText
}

type TreeNode = { type?: unknown; props?: Record<string, unknown> }
function walkTree(node: unknown): TreeNode[] {
  if (Array.isArray(node)) return node.flatMap(walkTree)
  if (!node || typeof node !== 'object') return []
  const el = node as TreeNode
  return [el, ...walkTree(el.props?.children)]
}

function createHookHarness(cfg: {
  options?: ConversationOptions
  storage?: Map<string, string>
  failSend?: boolean
  failUpload?: boolean
  sessionsByBot?: Record<string, Array<{ conversation_id: string; title: string; created_at: number; updated_at: number; archived: boolean; bot_id?: string }>>
} = {}) {
  const storage = cfg.storage ?? new Map<string, string>()
  const opts: ConversationOptions = cfg.options ?? {
    available: true,
    provider: 'openai',
    default_model: 'model-a',
    default_reasoning: 'default',
    default_permission_mode: 'default',
    permission_modes: ['read_only', 'default', 'full_access'],
    models: [
      { id: 'model-a', label: 'Model A', configured: true, reasoning: [{ id: 'default', label: '默认' }, { id: 'high', label: '高' }], image_input: true },
      { id: 'model-b', label: 'Model B', configured: true, reasoning: [{ id: 'default', label: '默认' }], image_input: true },
      { id: 'model-unconfigured', label: 'No Key', provider: 'openai', configured: false, key_env: 'OPENAI_API_KEY', reasoning: [{ id: 'default', label: '默认' }], image_input: true },
    ],
    attachments: { accept: '.txt,image/*', max_files: 4, max_file_bytes: 10 * 1024 * 1024 },
  }
  const slots: Array<{ value?: unknown; deps?: unknown[]; cleanup?: () => void }> = []
  let cursor = 0
  let dirty = false
  let effects: Array<() => void> = []
  let currentBotId = 'lingtu-default'
  let nextId = 0
  let timerId = 0
  const timers = new Map<number, () => void>()
  const sends: Array<{ id: string; message: ConversationSubmission }> = []
  const listCalls: Array<{ archived: boolean; botId?: string }> = []
  const searchCalls: Array<{ query: string; archived: boolean; botId?: string }> = []
  const snapshots = new Map<string, ConversationSnapshot>([
    ['conv-1', { conversation_id: 'conv-1', messages: [], turns: [] }],
    ['conv-2', { conversation_id: 'conv-2', messages: [], turns: [] }],
  ])

  const react = {
    useState(initial: unknown) {
      const slot = cursor++
      slots[slot] ??= { value: typeof initial === 'function' ? initial() : initial }
      return [slots[slot].value, (value: unknown) => {
        slots[slot].value = typeof value === 'function' ? (value as (prev: unknown) => unknown)(slots[slot].value) : value
        dirty = true
      }]
    },
    useRef(initial: unknown) {
      const slot = cursor++
      slots[slot] ??= { value: { current: initial } }
      return slots[slot].value
    },
    useCallback(cb: unknown, deps: unknown[]) {
      const slot = cursor++
      const prev = slots[slot]
      if (!prev?.deps || deps.some((v, i) => !Object.is(v, prev.deps?.[i]))) slots[slot] = { value: cb, deps }
      return slots[slot].value
    },
    useMemo(factory: () => unknown, deps: unknown[]) {
      const slot = cursor++
      const prev = slots[slot]
      if (!prev?.deps || deps.some((v, i) => !Object.is(v, prev.deps?.[i]))) slots[slot] = { value: factory(), deps }
      return slots[slot].value
    },
    useEffect(effect: () => void | (() => void), deps: unknown[]) {
      const slot = cursor++
      const prev = slots[slot]
      if (!prev?.deps || deps.some((v, i) => !Object.is(v, prev.deps?.[i]))) {
        effects.push(() => { prev?.cleanup?.(); slots[slot] = { deps, cleanup: effect() || undefined } })
      }
    },
  }

  class MockConvError extends Error {
    status: number
    constructor(message: string, status: number) { super(message); this.status = status }
  }

  const exports: Record<string, unknown> = {}
  runInNewContext(compileTs('hooks/useAgentConversation.ts'), {
    exports,
    localStorage: {
      getItem: (k: string) => storage.get(k) ?? null,
      setItem: (k: string, v: string) => { storage.set(k, v) },
    },
    location: { origin: 'http://robot.test' },
    Error, Set, Map, JSON,
    setTimeout: (fn: () => void) => { timers.set(++timerId, fn); return timerId },
    clearTimeout: (id: number) => { timers.delete(id) },
    require: (name: string) => {
      if (name === 'react') return react
      if (name.endsWith('/useMapSettings.ts')) return { useMapSettings: () => null }
      if (name.endsWith('/api')) return { makeRequestId: (p: string) => `${p}-${++nextId}` }
      if (name.endsWith('/botProfile.ts')) return { readBotProfile: (id: string) => ({ id }), botPersona: () => '' }
      if (name.endsWith('/agentConversation')) return {
        ConversationError: MockConvError,
        isConversationAttachment: () => true,
        isConversationPermission: (v: string) => ['read_only', 'default', 'full_access'].includes(v),
        fetchConversationOptions: async () => opts,
        createConversation: async () => {
          const id = `conv-new-${++nextId}`
          snapshots.set(id, { conversation_id: id, messages: [], turns: [] })
          return id
        },
        fetchConversation: async (id: string) => snapshots.get(id) ?? { conversation_id: id, messages: [], turns: [] },
        sendConversationMessage: async (id: string, pending: ConversationSubmission) => {
          sends.push({ id, message: { ...pending } })
          if (cfg.failSend) throw new MockConvError('Gateway timeout', 504)
          return { turn_id: `turn-${pending.message_id}`, state: 'running' }
        },
        uploadConversationAttachment: async (_id: string, file: File, attId: string) => {
          if (cfg.failUpload) throw new Error('upload failed')
          return { id: attId, name: file.name, mime_type: file.type, size: file.size }
        },
        listConversations: async (archived: boolean, botId?: string) => {
          listCalls.push({ archived, botId })
          return cfg.sessionsByBot?.[botId ?? 'lingtu-default'] ?? []
        },
        searchConversations: async (query: string, archived: boolean, botId?: string) => {
          searchCalls.push({ query, archived, botId })
          return [{ conversation_id: `${botId ?? 'lingtu-default'}-c1`, title: 'Hit', message_id: 'm1', seq: 1, role: 'assistant', snippet: query }]
        },
        mergeConversationMessages: (_a: unknown[], b: unknown[]) => b,
        parseConversationMessageEvent: () => null,
        parseConversationTurnEvent: () => null,
        parseConversationApprovalEvent: () => null,
        cancelConversationTurn: async () => ({ turn_id: 't', state: 'cancelled' }),
        resolveConversationApproval: async () => ({}),
        editQueuedMessage: async () => {},
        promoteQueuedMessage: async () => {},
        updateConversation: async () => ({}),
        createConversationShare: async () => ({}),
        deleteConversationShare: async () => {},
        forkConversation: async () => ({}),
      }
      throw new Error(`Unexpected require: ${name}`)
    },
  })

  const hook = exports.useAgentConversation as typeof useAgentConversation
  const render = (botId = currentBotId) => {
    currentBotId = botId
    cursor = 0
    effects = []
    const res = hook(undefined, true, null, botId, null, true)
    effects.forEach(fn => fn())
    return res
  }
  const flush = async () => {
    for (let i = 0; i < 20; i++) {
      await Promise.resolve()
      if (dirty) { dirty = false; render(currentBotId) }
    }
  }
  const runTimers = async () => {
    const fns = [...timers.values()]
    timers.clear()
    for (const fn of fns) fn()
    await flush()
  }
  return { render, flush, runTimers, sends, listCalls, searchCalls, storage }
}

// P0 #4 & P2 #33: markdown fence info strings, inline triple backticks, h4-h6 headings, and protected inline emphasis.
test('renders markdown fences and inline code', () => {
  const opts = { pageId: 'agent', resolveDocumentLink: () => undefined, renderImages: true }

  const withInfo = '```python demo.py\n# comment\n```\n\n## 真实标题\n\n#### 四级标题\n\n###### 六级标题'
  const html = renderMarkdown(withInfo, opts)
  assert.match(html, /<div class="code-block">[\s\S]*?<span>python<\/span>/)
  assert.match(html, /<h2 id="真实标题"/)
  assert.match(html, /<h4 id="四级标题"/)
  assert.match(html, /<h6 id="六级标题"/)
  assert.deepEqual(extractHeadings(withInfo).map(h => h.text), ['真实标题'])

  const withInlineFence = '```inline``` text\n\n## 后文标题'
  const inlineFenceHtml = renderMarkdown(withInlineFence, opts)
  assert.match(inlineFenceHtml, /<h2 id="后文标题"/)

  const inlineProtected = '看 `a * b * c` 和 `**code**` 以及 [文档](https://example.com/a*b*c) 与 ![图](https://example.com/x*y*z.png) 和 *斜体* **加粗**'
  const protectedHtml = renderMarkdown(inlineProtected, opts)
  assert.match(protectedHtml, /<code>a \* b \* c<\/code>/)
  assert.match(protectedHtml, /<code>\*\*code\*\*<\/code>/)
  assert.match(protectedHtml, /href="https:\/\/example\.com\/a\*b\*c"/)
  assert.match(protectedHtml, /src="https:\/\/example\.com\/x\*y\*z\.png"/)
  assert.match(protectedHtml, /<em>斜体<\/em>/)
  assert.match(protectedHtml, /<strong>加粗<\/strong>/)
})

// P2 #33: AIAnswer continues streaming from revealed prefix without restarting and tokenizes CJK incrementally.
test('streams AIAnswer without restart', () => {
  const slots: Array<{ value?: unknown; deps?: unknown[]; cleanup?: () => void }> = []
  let cursor = 0
  let pendingEffects: Array<() => void> = []
  let intervalId = 0
  const intervals = new Map<number, () => void>()
  const fakeReact = {
    ...require('react'),
    useState(initial: unknown) {
      const slot = cursor++
      slots[slot] ??= { value: typeof initial === 'function' ? initial() : initial }
      return [slots[slot].value, (v: unknown) => {
        slots[slot].value = typeof v === 'function' ? (v as (p: unknown) => unknown)(slots[slot].value) : v
      }]
    },
    useRef(initial: unknown) {
      const slot = cursor++
      slots[slot] ??= { value: { current: initial } }
      return slots[slot].value
    },
    useMemo(factory: () => unknown, deps: unknown[]) {
      const slot = cursor++
      const prev = slots[slot]
      if (!prev?.deps || deps.some((v, i) => !Object.is(v, prev.deps?.[i]))) slots[slot] = { value: factory(), deps }
      return slots[slot].value
    },
    useEffect(fn: () => void | (() => void), deps: unknown[]) {
      const slot = cursor++
      const prev = slots[slot]
      if (!prev?.deps || deps.some((v, i) => !Object.is(v, prev.deps?.[i]))) {
        pendingEffects.push(() => { prev?.cleanup?.(); slots[slot] = { deps, cleanup: fn() || undefined } })
      }
    },
  }
  const exports: Record<string, unknown> = {}
  runInNewContext(compileTs('components/AIAnswer.tsx'), {
    exports,
    window: {
      setInterval: (fn: () => void) => { const id = ++intervalId; intervals.set(id, fn); return id },
      clearInterval: (id: number) => { intervals.delete(id) },
      addEventListener() {},
      removeEventListener() {},
    },
    require: (name: string) => {
      if (name === 'react') return fakeReact
      if (name === 'lucide-react') return new Proxy({}, { get: () => () => null })
      if (name.endsWith('./aiAnswerModel')) return require('../src/components/aiAnswerModel.ts')
      if (name.endsWith('.css')) return { default: new Proxy({}, { get: (_t, k) => String(k) }) }
      return require(name)
    },
  })
  const AIAnswer = exports.AIAnswer as (props: Record<string, unknown>) => unknown
  const renderAnswer = (answer: string) => {
    cursor = 0
    pendingEffects = []
    const tree = AIAnswer({ question: 'Q', sources: [], answer, streaming: true, animate: true, speed: 50 })
    pendingEffects.forEach(fn => fn())
    const answerText = walkTree(tree).find(n => typeof n.type === 'function' && (n.type as { name?: string }).name === 'AnswerText')
    return String(answerText?.props?.answer ?? '')
  }
  const tick = () => { [...intervals.values()].forEach(fn => fn()) }

  renderAnswer('你好')
  tick()
  assert.equal(renderAnswer('你好'), '你', 'CJK text reveals character by character instead of one giant token')
  tick()
  assert.equal(renderAnswer('你好'), '你好')

  // Appending streamed chunk preserves already-revealed prefix and continues seamlessly.
  assert.equal(renderAnswer('你好世界'), '你好')
  tick()
  assert.equal(renderAnswer('你好世界'), '你好世')
  tick()
  assert.equal(renderAnswer('你好世界'), '你好世界')
})

// P1 #21: 5xx/timeout failure provides discardPending (restoring text even when draft is empty) and allows switching models.
test('discards failed pending and switches model', async () => {
  const h = createHookHarness({ failSend: true })
  h.render().setOpen(true)
  await h.flush()
  await h.render().answerQuestion('q-1', '地面')
  await h.flush()
  assert.ok(h.render().pending)
  assert.equal(h.render().editable, false)
  assert.equal(h.render().draft, '')
  assert.doesNotMatch(h.render().error, /请求 ID/)

  h.render().discardPending()
  await h.flush()
  assert.equal(h.render().pending, null)
  assert.equal(h.render().editable, true)
  assert.equal(h.render().draft, '地面')
  assert.equal(h.render().error, '')

  // Failing again and switching model unlocks and switches immediately.
  await h.render().send()
  await h.flush()
  assert.ok(h.render().pending)
  assert.equal(h.render().editable, false)
  h.render().setModel('model-b')
  await h.flush()
  assert.equal(h.render().model, 'model-b')
  assert.equal(h.render().pending, null)
  assert.equal(h.render().editable, true)
  assert.equal(h.render().error, '')
})

// P1 #22: switching to an unused Bot hydrates default model/reasoning, clears stale error, and reloads open History/Search.
test('hydrates model and history on bot switch', async () => {
  const h = createHookHarness({
    failSend: true,
    sessionsByBot: {
      'lingtu-default': [{ conversation_id: 'a1', title: 'Default Chat', created_at: 1, updated_at: 1, archived: false, bot_id: 'lingtu-default' }],
      navigation: [{ conversation_id: 'n1', title: 'Nav Chat', created_at: 2, updated_at: 2, archived: false, bot_id: 'navigation' }],
    },
  })
  h.render('lingtu-default').setOpen(true)
  await h.flush()
  h.render('lingtu-default').setSessionListOpen(true)
  await h.flush()
  assert.equal(h.render('lingtu-default').conversations[0]?.conversation_id, 'a1')

  h.render('lingtu-default').setDraft('fail me')
  await h.render('lingtu-default').send()
  await h.flush()
  assert.ok(h.render('lingtu-default').error)
  h.render('lingtu-default').setSearchQuery('地图')
  await h.flush()
  await h.runTimers()
  assert.equal(h.searchCalls.at(-1)?.botId, 'lingtu-default')

  // Switch to unused preset bot 'navigation'.
  h.render('navigation')
  await h.flush()
  await h.runTimers()
  const nav = h.render('navigation')
  assert.equal(nav.model, 'model-a')
  assert.equal(nav.reasoning, 'default')
  assert.equal(nav.error, '')
  assert.equal(nav.conversations[0]?.conversation_id, 'n1')
  assert.equal(h.listCalls.at(-1)?.botId, 'navigation')
  assert.equal(h.searchCalls.at(-1)?.botId, 'navigation')
})

// P1 #23 & P2 #27: plan recipe survives read-only tools; overlay hides collapse toggle on pending approvals and hints when disabled.
test('keeps plan recipe and guards collapse', () => {
  const snapshot: ConversationSnapshot = {
    conversation_id: 'c-plan',
    turns: [{ turn_id: 't1', state: 'completed' }],
    messages: [
      { id: 'u1', seq: 1, role: 'user', turn_id: 't1', text: '制定巡检方案' },
      { id: 'tl1', seq: 2, role: 'tool', kind: 'list_saved_maps', turn_id: 't1', text: '{"maps":[]}', metadata: { status: 'completed' } },
      { id: 'tl2', seq: 3, role: 'tool', kind: 'get_runtime_mode', turn_id: 't1', text: '{"mode":"nav"}', metadata: { status: 'completed' } },
      {
        id: 'a1', seq: 4, role: 'assistant', kind: 'plan', turn_id: 't1', text: '方案草稿',
        metadata: { plan: { title: '机房巡检', steps: [{ title: '检查地图' }, { title: '启动巡检' }] } },
      },
    ],
    approvals: [],
  }
  const planRecipe = extractAgentRecipe(snapshot, 'zh')
  assert.ok(planRecipe)
  assert.equal(planRecipe.isDraftPlan, true)
  assert.equal(planRecipe.title, '机房巡检')

  // Mutating tool before plan should NOT fall back to draft plan.
  const mutated: ConversationSnapshot = {
    ...snapshot,
    messages: [
      ...snapshot.messages.slice(0, 2),
      { id: 'tl3', seq: 3, role: 'tool', kind: 'start_navigation', turn_id: 't1', text: '{"accepted":true}', metadata: { status: 'completed' } },
      snapshot.messages[3],
    ],
  }
  const execRecipe = extractAgentRecipe(mutated, 'zh')
  assert.ok(execRecipe)
  assert.equal(execRecipe.isDraftPlan, false)

  // AgentRecipeOverlay behavior: disabled plan hint + collapse clearing on pending approval.
  let collapsedSlot: unknown = null
  const fakeReact = {
    ...require('react'),
    memo: (fn: unknown) => fn,
    useState(initial: unknown) {
      if (collapsedSlot === null) collapsedSlot = initial
      return [collapsedSlot, (v: unknown) => {
        collapsedSlot = typeof v === 'function' ? (v as (p: unknown) => unknown)(collapsedSlot) : v
      }]
    },
  }
  const overlayExports: Record<string, unknown> = {}
  runInNewContext(compileTs('components/AgentRecipeOverlay.tsx'), {
    exports: overlayExports,
    require: (name: string) => {
      if (name === 'react') return fakeReact
      if (name === 'lucide-react') return new Proxy({}, { get: () => () => null })
      if (name.endsWith('/i18n')) return require('../src/i18n.ts')
      if (name.endsWith('.css')) return { __esModule: true, default: new Proxy({}, { get: (_t, k) => String(k) }) }
      return require(name)
    },
  })
  const Overlay = overlayExports.AgentRecipeOverlay as (props: Record<string, unknown>) => unknown
  const disabledPlanTree = Overlay({
    recipe: planRecipe,
    locale: 'zh',
    canExecutePlan: false,
    onApprove() {},
    onExecutePlan() {},
    onDismiss() {},
  })
  const disabledNodes = walkTree(disabledPlanTree)
  const runBtn = disabledNodes.find(n => n.type === 'button' && n.props?.className === 'executePlanBtn')
  assert.equal(runBtn?.props?.disabled, true)
  assert.ok(disabledNodes.some(n => n.props?.role === 'status' && n.props?.children === '需空闲且清空草稿'))

  // Collapse turn while running, then pending approval appears -> toggle hides and collapsed state clears.
  const runningRecipe: AgentRecipe = {
    id: 'r-1', turnId: 't-run', title: '导航任务', instruction: 'go', state: 'running', isDraftPlan: false,
    steps: [{ id: 's1', index: 1, title: '步骤1', state: 'running', summary: '执行中' }],
    completedCount: 0, pendingApprovalsCount: 0, spatialPoints: [],
  }
  const runningTree = Overlay({ recipe: runningRecipe, locale: 'zh', onApprove() {}, onDismiss() {} })
  const collapseBtn = walkTree(runningTree).find(n => n.props?.['aria-label'] === '收起步骤')
  assert.ok(collapseBtn)
  ;(collapseBtn.props!.onClick as () => void)()
  assert.equal(collapsedSlot, 't-run')

  const awaitingRecipe: AgentRecipe = { ...runningRecipe, state: 'awaiting', pendingApprovalsCount: 1 }
  const awaitingTree = Overlay({ recipe: awaitingRecipe, locale: 'zh', onApprove() {}, onDismiss() {} })
  assert.equal(walkTree(awaitingTree).find(n => n.props?.['aria-label'] === '收起步骤' || n.props?.['aria-label'] === '展开步骤'), undefined)
  assert.equal(collapsedSlot, null, 'pending approval must clear collapsedTurnId so overlay stays open afterwards')
})

// P1 #25 & P2 #26: addAttachments returns boolean, setDraft functional update works, and unconfigured models are blocked.
test('guards attachments and unconfigured model', async () => {
  const failing = createHookHarness({ failUpload: true })
  failing.render().setOpen(true)
  await failing.flush()
  const okFail = await failing.render().addAttachments([{ name: 'cam.jpg', type: 'image/jpeg', size: 12 } as File])
  assert.equal(okFail, false)

  const okHarness = createHookHarness()
  okHarness.render().setOpen(true)
  await okHarness.flush()
  const okPass = await okHarness.render().addAttachments([{ name: 'cam.jpg', type: 'image/jpeg', size: 12 } as File])
  assert.equal(okPass, true)
  okHarness.render().setDraft('用户输入')
  okHarness.render().setDraft(prev => `${prev}\n附加提示`)
  assert.equal(okHarness.render().draft, '用户输入\n附加提示')

  // Unconfigured model stored in session draft must NOT be restored on switch, and send() must block it.
  const unconfiguredStorage = new Map<string, string>([
    ['lingtu.agent.draft:http://robot.test:conv-2', JSON.stringify({
      conversation_id: 'conv-2', draft: 'hello', replyTo: '', replyQuote: '', pending: null,
      model: 'model-unconfigured', reasoning: 'default', permissionMode: 'default',
      attachments: [], includeMapContext: true, includeSelection: true, workspaceId: '',
    })],
  ])
  const guarded = createHookHarness({ storage: unconfiguredStorage })
  guarded.render().setOpen(true)
  await guarded.flush()
  await guarded.render().switchConversation('conv-2')
  await guarded.flush()
  assert.equal(guarded.render().model, 'model-a', 'selectSession must filter out configured === false model')

  // When default_model itself is unconfigured, send() still blocks Enter/submit cleanly.
  const noKey = createHookHarness({
    options: {
      available: true, provider: 'openai', default_model: 'model-unconfigured', default_reasoning: 'default',
      default_permission_mode: 'default', permission_modes: ['read_only', 'default', 'full_access'],
      models: [{ id: 'model-unconfigured', label: 'No Key', configured: false, reasoning: [{ id: 'default', label: '默认' }], image_input: true }],
      attachments: { accept: '.txt', max_files: 4, max_file_bytes: 1000 },
    },
  })
  noKey.render().setOpen(true)
  await noKey.flush()
  noKey.render().setDraft('尝试发送')
  await noKey.render().send()
  await noKey.flush()
  assert.equal(noKey.sends.length, 0)
  assert.match(noKey.render().error, /未配置/)
})

// P2 #28: FollowSelectionCard clears poll error on recovery and guides exit from original comparison mode.
test('clears follow error and guides comparison', async () => {
  const states: unknown[] = []
  let cursor = 0
  let effectFn: (() => void) | null = null
  let pollAttempt = 0
  const readyView: FollowSelection = {
    found: true, confirmation_required: true, state: 'running', review_state: 'ready',
    image: '/frame.jpg', width: 100, height: 100, observation_sequence: 1,
    candidates: [
      { target_id: 'p1', bbox: [10, 10, 30, 50], kind: 'non_person', reason: '海报' },
      { target_id: 'p2', bbox: [40, 10, 70, 80], kind: 'person' },
    ],
  }
  const timers: Array<() => void> = []
  const exports: Record<string, (props: unknown) => unknown> = {}
  runInNewContext(compileTs('components/agentConversation/FollowSelectionCard.tsx'), {
    exports,
    Error,
    setTimeout: (fn: () => void) => { timers.push(fn); return timers.length },
    clearTimeout() {},
    require: (name: string) => {
      if (name === 'react') return {
        ...require('react'),
        useRef: (init: unknown) => ({ current: init }),
        useEffect(fn: () => void) { if (!effectFn) effectFn = fn },
        useState(initial: unknown) {
          const slot = cursor++
          if (!(slot in states)) states[slot] = initial
          return [states[slot], (v: unknown) => { states[slot] = typeof v === 'function' ? (v as (p: unknown) => unknown)(states[slot]) : v }]
        },
      }
      if (name.endsWith('/services/api')) return {
        getFollowSelection: async () => {
          pollAttempt++
          if (pollAttempt === 1) throw new Error('temporary network drop')
          return readyView
        },
        getFollowTask: async () => readyView,
      }
      if (name.endsWith('.css')) return { default: new Proxy({}, { get: (_t, k) => String(k) }) }
      return require(name)
    },
  })
  const renderCard = () => { cursor = 0; return walkTree(exports.FollowSelectionCard({ task: { follow_task_id: 'f1', product_session_id: 's1' } })) }

  renderCard()
  effectFn!()
  await new Promise(resolve => setImmediate(resolve))
  let nodes = renderCard()
  assert.ok(nodes.some(n => n.props?.role === 'status' && n.props?.children === 'temporary network drop'))

  // Next poll succeeds -> stale error clears.
  timers.shift()?.()
  await new Promise(resolve => setImmediate(resolve))
  nodes = renderCard()
  assert.equal(nodes.some(n => n.props?.children === 'temporary network drop'), false)

  // Switch to 'original' mode -> concise cue + '返回过滤结果' button restores 'filtered'.
  const origBtn = nodes.find(n => n.type === 'button' && Array.isArray(n.props?.children) && n.props.children[0] === '原始候选 ')!
  ;(origBtn.props!.onClick as () => void)()
  nodes = renderCard()
  assert.ok(nodes.some(n => n.props?.role === 'status' && n.props?.children === '请切回过滤结果确认'))
  const backBtn = nodes.find(n => n.type === 'button' && n.props?.children === '返回过滤结果')!
  assert.ok(backBtn)
  ;(backBtn.props!.onClick as () => void)()
  nodes = renderCard()
  assert.equal(nodes.some(n => n.props?.children === '请切回过滤结果确认'), false)
})

// P2 #29: CloudPreview closes viewer on "收起三维" even when snapshot() throws.
test('closes CloudPreview when snapshot throws', () => {
  const states: unknown[] = [
    { source: { name: 'map', frameId: 'map', contentEpoch: 1 }, operations: [], preview: { preview_points: [[0, 0, 0]], point_count: 1 } },
    true, // open = true
    false, '', '',
  ]
  let cursor = 0
  const sceneRef = { current: { snapshot() { throw new Error('webgl lost') }, resetView() {} } }
  let refIdx = 0
  const exports: Record<string, (props: unknown) => unknown> = {}
  runInNewContext(compileTs('components/agentConversation/CloudPreview.tsx'), {
    exports,
    require: (name: string) => {
      if (name === 'react') return {
        ...require('react'),
        useCallback: (fn: unknown) => fn,
        useEffect() {},
        useRef: (init: unknown) => (refIdx++ === 0 ? sceneRef : { current: init }),
        useState(initial: unknown) {
          const slot = cursor++
          if (!(slot in states)) states[slot] = initial
          return [states[slot], (v: unknown) => { states[slot] = typeof v === 'function' ? (v as (p: unknown) => unknown)(states[slot]) : v }]
        },
      }
      if (name.endsWith('/useMapSettings.ts')) return { useMapSettings: () => null }
      if (name.endsWith('/api.ts') || name.endsWith('/mapEdit.ts')) return {}
      if (name.endsWith('.css')) return { default: new Proxy({}, { get: (_t, k) => String(k) }) }
      return require(name)
    },
  })
  const nodes = walkTree(exports.CloudPreview({ result: { point_count: 1 } }))
  const collapse = nodes.find(n => n.type === 'button' && Array.isArray(n.props?.children) && n.props.children.includes('收起三维'))!
  assert.ok(collapse)
  ;(collapse.props!.onClick as () => void)()
  assert.equal(states[1], false, 'open must become false even if snapshot throws')
  assert.match(String(states[3]), /截图失败/)
})

// P2 #30, #31, #24, #20, #28, #32, #41: ToolActivity single model control & provider forwarding, RobotObservation modes/debug, CSS contracts, compactBar on optionsError, and copy cleanup.
test('verifies cards, CSS contracts, and copy', () => {
  const { renderToStaticMarkup } = require('react-dom/server')
  const React = require('react')

  // ToolActivity #30 & #41
  const openedProviders: Array<string | undefined> = []
  const { ToolActivity } = conversationDependency('/agentConversation/ToolActivity.tsx') as { ToolActivity: (props: unknown) => unknown }
  const connMsg = {
    id: 'm-conn', seq: 1, turn_id: 't1', role: 'tool', kind: 'get_model_connections',
    text: JSON.stringify({
      models: [
        { id: 'kimi-1', label: 'Kimi', provider: 'moonshot', configured: true },
        { id: 'gpt-1', label: 'GPT', provider: 'openai', configured: false, key_env: 'OPENAI_API_KEY' },
      ],
    }),
    metadata: { status: 'completed' },
  }
  const connHtml = renderToStaticMarkup(React.createElement(ToolActivity, {
    message: connMsg,
    onSelectModel() {},
    onOpenConnections: (provider?: string) => { openedProviders.push(provider) },
  }))
  assert.doesNotMatch(connHtml, /<button[^>]*>选择模型<\/button>/, 'no duplicate 选择模型 button')
  assert.equal((connHtml.match(/<summary>选择模型<\/summary>/g) ?? []).length, 1)
  assert.doesNotMatch(connHtml, /OPENAI_API_KEY/)
  const webHtml = renderToStaticMarkup(React.createElement(ToolActivity, {
    message: { id: 'm-web', seq: 2, turn_id: 't1', role: 'tool', kind: 'web_search', text: JSON.stringify({ sources: [{ title: 'A', url: 'https://a.test', content: 'body' }] }) },
  }))
  assert.doesNotMatch(webHtml, /Tavily/)

  // Verify clicking "连接" forwards provider ('openai').
  const toolExports: Record<string, (props: unknown) => unknown> = {}
  runInNewContext(compileTs('components/agentConversation/ToolActivity.tsx'), {
    exports: toolExports,
    require: (name: string) => {
      if (name === 'react') return { ...React, useState: (i: unknown) => [i, () => {}], useEffect() {}, useRef: () => ({ current: null }) }
      if (name.endsWith('.css')) return { __esModule: true, default: new Proxy({}, { get: (_t, k) => String(k) }) }
      if (name.endsWith('/IconGlyph.tsx')) return { IconGlyph: () => null }
      if (name.endsWith('/Modal')) return { ModalShell: () => null }
      const dep = conversationDependency(name)
      if (dep) return dep
      if (name.startsWith('./') || name.startsWith('../')) return new Proxy({}, { get: () => () => null })
      return require(name)
    },
  })
  const toolTree = toolExports.ToolActivity({
    message: connMsg,
    onSelectModel() {},
    onOpenConnections: (provider?: string) => { openedProviders.push(provider) },
  })
  const connectBtn = walkTree(toolTree).find(n => n.type === 'button' && n.props?.children === '连接')!
  ;(connectBtn.props!.onClick as () => void)()
  assert.deepEqual(openedProviders, ['openai'])

  // RobotObservation #41: all 5 modes mapped & raw JSON hidden without ?debug=1.
  const renderObs = (mode: string, search = '') => {
    const obsExports: Record<string, unknown> = {}
    let stateIdx = 0
    const snap = { schema_version: 4, ts: 1, session: { product: mode }, navigation: null }
    const initStates = [snap, Date.now(), '', Date.now()]
    runInNewContext(compileTs('components/agentConversation/RobotObservation.tsx'), {
      exports: obsExports,
      window: { location: { search } },
      URLSearchParams,
      require: (name: string) => {
        if (name === 'react') return {
          ...React,
          useEffect() {},
          useState: () => [initStates[stateIdx++], () => {}],
        }
        if (name.endsWith('/api')) return { fetchState: async () => snap }
        if (name.endsWith('/navigationStatus')) return {
          liveNavigationStatus: () => null,
          presentNavigationStatus: () => ({
            task: { label: '空闲' },
            motion: { observation: { label: '静止' }, stopConfirmation: { label: '已确认' }, message: '' },
            control: { label: '无' },
            goalAdmission: { message: '' },
          }),
          operatorReasonMessage: () => '',
        }
        if (name.endsWith('.css')) return { default: new Proxy({}, { get: (_t, k) => String(k) }) }
        return require(name)
      },
    })
    return renderToStaticMarkup(React.createElement(obsExports.default, { navigation: false })) as string
  }
  for (const [mode, label] of [
    ['teleop', '纯遥控'],
    ['teleop_avoid', '避障遥控'],
    ['map', '建图'],
    ['nav', '导航'],
    ['explore', '自主探索'],
  ] as const) {
    const nonDebug = renderObs(mode, '')
    assert.match(nonDebug, new RegExp(`<dd>${label}</dd>`))
    assert.doesNotMatch(nonDebug, /<details>/)
  }
  assert.match(renderObs('nav', '?debug=1'), /<details>/)

  // agentConversation.ts & modelMentions.ts #41: no ACP/MCP protocol jargon or preachy titles.
  for (const m of knownConversationModels) {
    assert.doesNotMatch(m.label, /\bACP\b/)
  }
  for (const label of Object.values(conversationToolNames)) {
    assert.doesNotMatch(label, /\bMCP\b/)
  }
  assert.doesNotMatch(addModelMarks('<p>DeepSeek</p>'), /仅用于识别名称/)

  // CSS contracts (#24 sideDocked, #30 awaiting, #31 <=440px grid)
  const css = readSrc('components/AgentConversation.module.css')
  assert.match(css, /\.toolActivity\[data-state='awaiting'\] \.stepMark/)
  assert.doesNotMatch(css, /\.toolActivity\[data-state='waiting'\] \.stepMark/)
  assert.match(css, /\.conversation\.sideDocked\s*\{[^}]*position:\s*relative;/)
  assert.match(css, /@media \(max-width: 440px\)\s*\{[\s\S]*?grid-template-columns:\s*44px minmax\(0, 1fr\) auto auto 36px;[\s\S]*?\.toolbar > \.sendButton\s*\{[^}]*grid-column:\s*5;/)

  // AgentConversation #28 follow dedupe by kind & #32 compactBar disabled on optionsError.
  const convExports: Record<string, unknown> = {}
  runInNewContext(compileTs('components/AgentConversation.tsx'), {
    exports: convExports,
    window: { matchMedia: () => ({ matches: false }), location: { search: '' } },
    document: { addEventListener() {}, removeEventListener() {} },
    require: (name: string) => {
      const dep = conversationDependency(name)
      if (dep) return dep
      if (name.endsWith('/guide/markdown')) return { renderMarkdown }
      if (name.endsWith('/menuEvents')) return { useMenuDismiss() {} }
      if (name.endsWith('/agentConversation/EffortGlyph')) return { EffortGlyph: () => null }
      if (name.endsWith('/ConversationShareCard')) return { ConversationShareCard: () => null }
      if (name.endsWith('.css')) return { default: new Proxy({}, { get: (_t, k) => String(k) }) }
      return require(name)
    },
  })
  const AgentConversation = convExports.AgentConversation as (props: unknown) => unknown
  const baseCtrl = {
    open: false, draft: '', replyTo: '', setReplyTo() {}, editable: true, attachments: [], model: '', reasoning: 'default',
    permissionMode: 'default', approvalBusy: null, options: null, optionsError: 'Agent 未启用', snapshot: null,
  }
  const erroredCompact = renderToStaticMarkup(React.createElement(AgentConversation, { locale: 'zh', controller: baseCtrl })) as string
  assert.doesNotMatch(erroredCompact, /data-compact="true"/)
  assert.match(erroredCompact, /模型未连接/)
  assert.match(erroredCompact, /刷新模型连接/)

  const dedupedFollow = renderToStaticMarkup(React.createElement(AgentConversation, {
    locale: 'zh',
    activeFollowSelection: { follow_task_id: 'ft-1', product_session_id: 'ps-1' },
    controller: {
      ...baseCtrl,
      open: true,
      optionsError: '',
      options: { models: [{ id: 'm1', label: 'M1', reasoning: [{ id: 'default', label: '默认' }] }], attachments: { accept: '.txt', max_files: 4, max_file_bytes: 1000 } },
      model: 'm1',
      snapshot: {
        conversation_id: 'c-f',
        turns: [],
        approvals: [],
        messages: [{ id: 'fmsg', seq: 1, role: 'tool', kind: 'follow_person', turn_id: 't1', text: JSON.stringify({ accepted: true, confirmation_required: true, follow_task_id: 'ft-1', product_session_id: 'ps-1' }) }],
      },
    },
  })) as string
  // External follow wrapper must not render when follow_person tool message with matching follow_task_id exists.
  assert.doesNotMatch(dedupedFollow, /padding:0 10px 8px/)
})

// P1 #20 & #24 & #25: wheel/scroll disengages follow, smooth jump suppresses re-follow, sideDocked sets attribute, snapshotError clears.
test('handles scroll follow, dock, and snapshot', async () => {
  const React = require('react')
  const stateSlots: unknown[] = []
  let stateCursor = 0
  const refSlots: Array<{ current: unknown }> = []
  let refCursor = 0
  let layoutEffects: Array<() => void> = []
  const fakeReact = {
    ...React,
    useState(initial: unknown) {
      const idx = stateCursor++
      if (!(idx in stateSlots)) stateSlots[idx] = typeof initial === 'function' ? initial() : initial
      return [stateSlots[idx], (v: unknown) => {
        stateSlots[idx] = typeof v === 'function' ? (v as (p: unknown) => unknown)(stateSlots[idx]) : v
      }]
    },
    useRef(initial: unknown) {
      const idx = refCursor++
      if (!(idx in refSlots)) refSlots[idx] = { current: initial }
      return refSlots[idx]
    },
    useLayoutEffect(fn: () => void | (() => void)) { layoutEffects.push(() => { fn() }) },
    useEffect() {},
  }
  const observedEls: unknown[] = []
  class FakeResizeObserver {
    observe(el: unknown) { observedEls.push(el) }
    disconnect() {}
  }
  const convExports: Record<string, (props: unknown) => unknown> = {}
  runInNewContext(compileTs('components/AgentConversation.tsx'), {
    exports: convExports,
    window: { matchMedia: () => ({ matches: false }), location: { search: '' }, getSelection: () => null },
    document: { addEventListener() {}, removeEventListener() {} },
    requestAnimationFrame: (fn: () => void) => { fn(); return 1 },
    cancelAnimationFrame() {},
    setTimeout,
    clearTimeout,
    ResizeObserver: FakeResizeObserver,
    AbortSignal: { timeout: () => undefined },
    File: class MockFile {
      name: string; type: string; size: number
      constructor(parts: Blob[], name: string, opts?: { type?: string }) {
        this.name = name; this.type = opts?.type ?? ''; this.size = parts[0]?.size ?? 1
      }
    },
    require: (name: string) => {
      if (name === 'react') return fakeReact
      if (name.endsWith('/services/observationMode.ts')) return {
        dashboardFetch: async () => ({ ok: true, blob: async () => ({ size: 10, type: 'image/jpeg' }) }),
      }
      const dep = conversationDependency(name)
      if (dep) return dep
      if (name.endsWith('/guide/markdown')) return { renderMarkdown }
      if (name.endsWith('/menuEvents')) return { useMenuDismiss() {} }
      if (name.endsWith('/agentConversation/EffortGlyph')) return { EffortGlyph: () => null }
      if (name.endsWith('/ConversationShareCard')) return { ConversationShareCard: () => null }
      if (name.endsWith('.css')) return { __esModule: true, default: new Proxy({}, { get: (_t, k) => String(k) }) }
      return require(name)
    },
  })
  const drafts: string[] = []
  let addReturn = false
  const renderConv = (overrides: Record<string, unknown> = {}) => {
    stateCursor = 0; refCursor = 0; layoutEffects = []
    return convExports.AgentConversation({
      locale: 'zh',
      onFocusScenePoint() {},
      controller: {
        botId: 'lingtu-default', open: true, draft: 'typing', setDraft: (v: string | ((p: string) => string)) => {
          drafts.push(typeof v === 'function' ? v('latest-typing') : v)
        },
        replyTo: '', setReplyTo() {}, editable: true, attachments: [], model: 'm1', reasoning: 'default',
        permissionMode: 'default', approvalBusy: null, sending: false, uploading: false, error: '', optionsError: '',
        setOpen() {}, send() {},
        addAttachments: async () => addReturn,
        options: { models: [{ id: 'm1', label: 'M1', reasoning: [{ id: 'default', label: '默认' }] }], attachments: { accept: 'image/*', max_files: 4, max_file_bytes: 1000 } },
        snapshot: {
          conversation_id: 'c1',
          turns: [{ turn_id: 't1', state: 'running' }],
          approvals: [{ approval_id: 'ap1', turn_id: 't1', tool_name: 'start_navigation', arguments: { x: 1, y: 2 }, state: 'pending' }],
          messages: [
            { id: 'u1', seq: 1, role: 'user', turn_id: 't1', text: '去门口' },
            { id: 'u2', seq: 2, role: 'user', turn_id: 't2', text: '再查一下' },
          ],
        },
        ...overrides,
      },
    })
  }

  let tree = renderConv()
  const nodes = walkTree(tree)
  const logDiv = nodes.find(n => n.props?.role === 'log')!
  assert.ok(logDiv)
  const viewport = { scrollHeight: 500, scrollTop: 400, clientHeight: 100, children: [] }
  refSlots[7].current = viewport
  refSlots[10].current = { tag: 'historyContent' }
  layoutEffects.forEach(fn => fn())
  assert.equal(viewport.scrollTop, 500, 'initial follow scrolls to bottom')
  assert.equal(observedEls[0], refSlots[10].current, 'ResizeObserver watches content wrapper')

  // Upward wheel immediately disengages followLatest even when still within 48px of bottom.
  ;(logDiv.props!.onWheel as (e: unknown) => void)({ deltaY: -10, currentTarget: viewport })
  assert.equal(refSlots[6].current, false)
  ;(logDiv.props!.onScroll as (e: unknown) => void)({ currentTarget: { scrollHeight: 500, scrollTop: 480, clientHeight: 100 } })
  assert.equal(refSlots[6].current, false, 'upward scroll delta must keep followLatest false even within 48px')

  // Clicking "在地图查看" sets sideDocked -> data-side-docked="true" on root section.
  const viewMapBtn = nodes.find(n => n.type === 'button' && n.props?.children === '在地图查看')!
  assert.ok(viewMapBtn)
  ;(viewMapBtn.props!.onClick as () => void)()
  tree = renderConv()
  assert.equal((tree as TreeNode).props?.['data-side-docked'], true)

  // Snapshot upload failure must NOT inject camera prompt into draft; success appends onto latest draft.
  const addComp = walkTree(tree).find(n => typeof n.type === 'function' && (n.type as { name?: string }).name === 'ComposerAdd')!
  addReturn = false
  ;(addComp.props!.onCaptureSnapshot as () => void)()
  await new Promise(resolve => setImmediate(resolve))
  assert.equal(drafts.length, 0)
  addReturn = true
  ;(addComp.props!.onCaptureSnapshot as () => void)()
  await new Promise(resolve => setImmediate(resolve))
  assert.equal(drafts.length, 1)
  assert.match(drafts[0], /^latest-typing\n结合当前相机画面/)
})
