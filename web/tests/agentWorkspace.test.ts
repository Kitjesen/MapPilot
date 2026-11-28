import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'
import { createRequire } from 'node:module'
import test from 'node:test'
import { fileURLToPath } from 'node:url'
import { runInNewContext } from 'node:vm'
import ts from 'typescript'
import { conversationDependency } from './agentConversationFixtures.ts'
import type {
  AgentWorkspace,
  AgentWorkspaceCheckpoint,
  AgentWorkspaceCreateInput,
  AgentWorkspaceError as AgentWorkspaceErrorType,
  AgentWorkspaceListResult,
} from '../src/services/agentWorkspace.ts'
import type { ConversationOptions, ConversationSubmission } from '../src/services/agentConversation.ts'
import type { useAgentConversation } from '../src/hooks/useAgentConversation.ts'

const require = createRequire(import.meta.url)

function transpile(relativePath: string) {
  return ts.transpileModule(readFileSync(new URL(relativePath, import.meta.url), 'utf8'), {
    compilerOptions: { target: ts.ScriptTarget.ES2022, module: ts.ModuleKind.CommonJS, jsx: ts.JsxEmit.ReactJSX },
  }).outputText
}

const serviceSource = transpile('../src/services/agentWorkspace.ts')
const hookSource = transpile('../src/hooks/useAgentConversation.ts')
const drawerUrl = new URL('../src/components/agentConversation/WorkspaceDrawer.tsx', import.meta.url)
const drawerSource = transpile('../src/components/agentConversation/WorkspaceDrawer.tsx')
const conversationSource = transpile('../src/components/AgentConversation.tsx')

function loadWorkspaceService(fetchImpl: (url: string, init?: RequestInit) => Promise<{ ok: boolean; status: number; json(): Promise<unknown> }>) {
  const exports: Record<string, unknown> = {}
  runInNewContext(serviceSource, {
    exports,
    require: () => ({ dashboardFetch: fetchImpl }),
    AbortSignal,
    Error,
    Number,
    Array,
    encodeURIComponent,
  })
  return exports as {
    AgentWorkspaceError: typeof AgentWorkspaceErrorType
    listAgentWorkspaces(): Promise<AgentWorkspaceListResult>
    createAgentWorkspace(input: AgentWorkspaceCreateInput): Promise<AgentWorkspace>
    deleteAgentWorkspace(workspaceId: string, force?: boolean): Promise<{ workspace_id: string; deleted: boolean }>
    listAgentCheckpoints(workspaceId: string): Promise<AgentWorkspaceCheckpoint[]>
    createAgentCheckpoint(workspaceId: string, label: string, message?: string): Promise<AgentWorkspaceCheckpoint>
    restoreAgentCheckpoint(workspaceId: string, checkpointId: string, force?: boolean): Promise<{
      workspace_id: string
      checkpoint_id: string
      restored: boolean
      commit: string
      untracked_files_removed: boolean
    }>
  }
}

const sampleCheckpoint: AgentWorkspaceCheckpoint = {
  checkpoint_id: 'cp-1',
  label: '建图前',
  commit: 'abcdef1234567890',
  created_at: 1700000100,
  committed_changes: true,
}

const sampleWorkspace: AgentWorkspace = {
  workspace_id: 'ws-1',
  name: '导航调试',
  branch: 'lingtu/ws-1',
  base_revision: '1234567890abcdef',
  created_at: 1700000000,
  path: '/secret/internal/.lingtu/workspaces/ws-1',
  path_exists: true,
  checkpoint_count: 1,
  checkpoints: [sampleCheckpoint],
}

type View = { type: unknown; props: Record<string, unknown> }
function walk(node: unknown): View[] {
  if (Array.isArray(node)) return node.flatMap(walk)
  if (!node || typeof node !== 'object' || !('props' in node)) return []
  const view = node as View
  return [view, ...walk(view.props.children)]
}

function textContent(node: unknown): string {
  if (typeof node === 'string' || typeof node === 'number') return String(node)
  if (Array.isArray(node)) return node.map(textContent).join('')
  if (!node || typeof node !== 'object' || !('props' in node)) return ''
  return textContent((node as View).props.children)
}

async function flushMicrotasks(turns = 6) {
  for (let index = 0; index < turns; index++) {
    await new Promise(resolve => setImmediate(resolve))
  }
}

function createStatefulRenderer() {
  const slots: Array<{ value: unknown; deps?: unknown[]; cleanup?: () => void }> = []
  let cursor = 0
  let pendingEffects: Array<() => void> = []
  const react = {
    ...require('react'),
    useState(initial: unknown) {
      const slot = cursor++
      if (!(slot in slots)) slots[slot] = { value: typeof initial === 'function' ? (initial as () => unknown)() : initial }
      const setState = (next: unknown) => {
        slots[slot].value = typeof next === 'function' ? (next as (prev: unknown) => unknown)(slots[slot].value) : next
      }
      return [slots[slot].value, setState]
    },
    useRef(initial: unknown) {
      const slot = cursor++
      if (!(slot in slots)) slots[slot] = { value: { current: initial } }
      return slots[slot].value
    },
    useCallback(fn: unknown) { return fn },
    useMemo(factory: () => unknown) { return factory() },
    useEffect(fn: () => void | (() => void), deps?: unknown[]) {
      const slot = cursor++
      const prev = slots[slot]?.deps
      const changed = !prev || !deps || deps.length !== prev.length || deps.some((item, index) => !Object.is(item, prev[index]))
      if (changed) {
        pendingEffects.push(() => {
          slots[slot]?.cleanup?.()
          const cleanup = fn()
          slots[slot] = { value: undefined, deps, cleanup: typeof cleanup === 'function' ? cleanup : undefined }
        })
      }
    },
    useLayoutEffect() {},
  }
  function render<T>(fn: () => T): T {
    cursor = 0
    pendingEffects = []
    const output = fn()
    const effects = pendingEffects
    pendingEffects = []
    for (const effect of effects) effect()
    return output
  }
  return { react, render }
}

// ── Service client tests ─────────────────────────────────────────

test('listAgentWorkspaces returns unavailable on 503 and never calls /environments', async () => {
  const requested: string[] = []
  const service = loadWorkspaceService(async url => {
    requested.push(url)
    return {
      ok: false,
      status: 503,
      json: async () => ({ detail: { reason: 'repository_not_found' } }),
    }
  })

  const result = await service.listAgentWorkspaces()
  assert.equal(result.available, false)
  assert.equal(result.workspaces.length, 0)
  assert.deepEqual(requested, ['/api/v1/agent/workspaces'])
  assert.ok(requested.every(url => !url.includes('/environments')))
})

test('listAgentWorkspaces returns unavailable on network error', async () => {
  const service = loadWorkspaceService(async () => {
    throw new Error('network down')
  })
  const result = await service.listAgentWorkspaces()
  assert.equal(result.available, false)
  assert.equal(result.workspaces.length, 0)
})

test('workspace service handles list, create, checkpoint, dirty restore retry, and force delete', async () => {
  const calls: Array<{ url: string; method: string; body?: unknown }> = []
  const service = loadWorkspaceService(async (url, init) => {
    const method = init?.method ?? 'GET'
    const body = typeof init?.body === 'string' ? JSON.parse(init.body) : undefined
    calls.push({ url, method, body })

    if (url === '/api/v1/agent/workspaces' && method === 'GET') {
      return { ok: true, status: 200, json: async () => ({ workspaces: [sampleWorkspace] }) }
    }
    if (url === '/api/v1/agent/workspaces' && method === 'POST') {
      return { ok: true, status: 201, json: async () => ({ ...sampleWorkspace, workspace_id: 'ws-2', name: body.name, branch: body.branch ?? 'lingtu/ws-2' }) }
    }
    if (url === '/api/v1/agent/workspaces/ws-1/checkpoints' && method === 'GET') {
      return { ok: true, status: 200, json: async () => ({ workspace_id: 'ws-1', checkpoints: [sampleCheckpoint] }) }
    }
    if (url === '/api/v1/agent/workspaces/ws-1/checkpoints' && method === 'POST') {
      return { ok: true, status: 201, json: async () => ({ ...sampleCheckpoint, checkpoint_id: 'cp-2', label: body.label }) }
    }
    if (url === '/api/v1/agent/workspaces/ws-1/checkpoints/cp-1/restore' && method === 'POST') {
      return { ok: false, status: 409, json: async () => ({ detail: { reason: 'workspace_dirty' } }) }
    }
    if (url === '/api/v1/agent/workspaces/ws-1/checkpoints/cp-1/restore?force=true' && method === 'POST') {
      return { ok: true, status: 200, json: async () => ({ workspace_id: 'ws-1', checkpoint_id: 'cp-1', restored: true, commit: 'abcdef1', untracked_files_removed: true }) }
    }
    if (url === '/api/v1/agent/workspaces/ws-1' && method === 'DELETE') {
      return { ok: false, status: 409, json: async () => ({ detail: { reason: 'worktree_remove_failed' } }) }
    }
    if (url === '/api/v1/agent/workspaces/ws-1?force=true' && method === 'DELETE') {
      return { ok: true, status: 200, json: async () => ({ workspace_id: 'ws-1', deleted: true }) }
    }
    throw new Error(`Unexpected request: ${method} ${url}`)
  })

  const listed = await service.listAgentWorkspaces()
  assert.equal(listed.available, true)
  assert.equal(listed.workspaces.length, 1)

  const created = await service.createAgentWorkspace({ name: '  实验区  ', branch: 'feat/nav', conversation_id: 'conv-1' })
  assert.equal(created.workspace_id, 'ws-2')
  assert.deepEqual(calls[1].body, { name: '实验区', branch: 'feat/nav', conversation_id: 'conv-1' })

  const cps = await service.listAgentCheckpoints('ws-1')
  assert.equal(cps.length, 1)

  const savedCp = await service.createAgentCheckpoint('ws-1', '改参后')
  assert.equal(savedCp.checkpoint_id, 'cp-2')

  await assert.rejects(
    () => service.restoreAgentCheckpoint('ws-1', 'cp-1', false),
    (error: unknown) => error instanceof service.AgentWorkspaceError
      && error.status === 409
      && error.reason === 'workspace_dirty'
      && error.message === '存在未提交修改',
  )
  const restored = await service.restoreAgentCheckpoint('ws-1', 'cp-1', true)
  assert.equal(restored.restored, true)

  await assert.rejects(
    () => service.deleteAgentWorkspace('ws-1', false),
    (error: unknown) => error instanceof service.AgentWorkspaceError && error.reason === 'worktree_remove_failed',
  )
  const deleted = await service.deleteAgentWorkspace('ws-1', true)
  assert.equal(deleted.deleted, true)
  assert.ok(calls.every(call => !call.url.includes('/environments')))
})

// ── useAgentConversation workspace_id propagation tests ──────────

test('useAgentConversation persists workspaceId and sends workspace_id only when selected', async () => {
  const storage = new Map<string, string>()
  const submissions: ConversationSubmission[] = []
  const options: ConversationOptions = {
    available: true,
    provider: 'configured',
    default_model: 'model-a',
    default_reasoning: 'default',
    default_permission_mode: 'default',
    permission_modes: ['read_only', 'default', 'full_access'],
    models: [{ id: 'model-a', label: 'Model A', reasoning: [{ id: 'default', label: '默认' }] }],
    attachments: { accept: '.txt', max_files: 4, max_file_bytes: 1000 },
  }
  const snapshot = { conversation_id: 'conv-1', messages: [], turns: [] }

  function mountHook() {
    const renderer = createStatefulRenderer()
    const exports: Record<string, unknown> = {}
    const localStorage = {
      getItem: (key: string) => storage.get(key) ?? null,
      setItem: (key: string, value: string) => { storage.set(key, value) },
    }
    const serviceStub = {
      ConversationError: class extends Error { status: number; constructor(msg: string, status: number) { super(msg); this.status = status } },
      isConversationAttachment: () => true,
      isConversationPermission: (value: unknown) => value === 'read_only' || value === 'default' || value === 'full_access',
      cancelConversationTurn: async () => ({ turn_id: 't-1', state: 'cancelled' }),
      createConversation: async () => 'conv-1',
      createConversationShare: async () => ({ token: 'tok', created_at: 1, message_count: 0 }),
      deleteConversationShare: async () => {},
      editQueuedMessage: async () => snapshot,
      fetchConversation: async () => snapshot,
      fetchConversationOptions: async () => options,
      forkConversation: async () => ({ conversation_id: 'fork-1', title: 'fork', created_at: 1, updated_at: 1, archived: false }),
      listConversations: async () => [],
      mergeConversationMessages: (_prev: unknown[], incoming: unknown[]) => incoming,
      parseConversationApprovalEvent: () => null,
      parseConversationMessageEvent: () => null,
      parseConversationTurnEvent: () => null,
      promoteQueuedMessage: async () => snapshot,
      resolveConversationApproval: async () => snapshot,
      searchConversations: async () => [],
      sendConversationMessage: async (_id: string, submission: ConversationSubmission) => {
        submissions.push(submission)
        return snapshot
      },
      updateConversation: async () => ({ conversation_id: 'conv-1', title: 'conv', created_at: 1, updated_at: 1, archived: false }),
      uploadConversationAttachment: async () => ({ id: 'att-1', name: 'a.txt', mime_type: 'text/plain', size: 1 }),
    }
    let reqCounter = 0
    runInNewContext(hookSource, {
      exports,
      localStorage,
      location: { origin: 'http://localhost' },
      setTimeout: () => 1,
      clearTimeout() {},
      require: (name: string) => {
        if (name === 'react') return renderer.react
        if (name.endsWith('/useMapSettings.ts')) return { useMapSettings: () => null }
        if (name.endsWith('/services/api')) return { makeRequestId: () => `req-${++reqCounter}` }
        if (name.endsWith('/services/botProfile.ts')) return { readBotProfile: () => ({ id: 'lingtu-default', name: 'LingTu' }), botPersona: () => '' }
        return serviceStub
      },
    })
    const hook = exports.useAgentConversation as typeof useAgentConversation
    let current = renderer.render(() => hook(undefined, true, null, 'lingtu-default'))
    return {
      get current() { return current },
      rerender() { current = renderer.render(() => hook(undefined, true, null, 'lingtu-default')); return current },
    }
  }

  const mounted = mountHook()
  await flushMicrotasks()
  mounted.rerender()

  // Empty workspaceId omits workspace_id in submission.
  mounted.current.setDraft('检查状态')
  mounted.rerender()
  await mounted.current.send()
  mounted.rerender()
  assert.equal(submissions.length, 1)
  assert.equal('workspace_id' in submissions[0], false)

  // Selecting workspaceId persists it and attaches workspace_id to sent messages.
  mounted.current.setWorkspaceId('ws-1')
  mounted.rerender()
  assert.equal(mounted.current.workspaceId, 'ws-1')
  assert.equal(JSON.parse(storage.get('lingtu.agent.conversation:http://localhost')!).workspaceId, 'ws-1')

  mounted.current.setDraft('在此工作区执行')
  mounted.rerender()
  await mounted.current.send()
  mounted.rerender()
  assert.equal(submissions.length, 2)
  assert.equal(submissions[1].workspace_id, 'ws-1')

  // Reloading reads persisted workspaceId.
  const reloaded = mountHook()
  assert.equal(reloaded.current.workspaceId, 'ws-1')
})

// ── AgentConversation visibility tests ───────────────────────────

function renderConversation(
  listWorkspacesImpl: () => Promise<AgentWorkspaceListResult>,
  controllerOverrides: Record<string, unknown> = {},
  search = '',
) {
  const renderer = createStatefulRenderer()
  const exports: Record<string, unknown> = {}
  const MockWorkspaceDrawer = (props: Record<string, unknown>) => require('react').createElement('div', { 'data-workspace-drawer': 'true', ...props })
  runInNewContext(conversationSource, {
    exports,
    URLSearchParams,
    window: { location: { search }, matchMedia: () => ({ matches: false }) },
    document: { addEventListener() {}, removeEventListener() {} },
    require: (name: string) => {
      if (name === 'react') return renderer.react
      if (name.endsWith('/services/agentWorkspace.ts')) return { listAgentWorkspaces: listWorkspacesImpl }
      if (name.endsWith('/agentConversation/WorkspaceDrawer')) return { WorkspaceDrawer: MockWorkspaceDrawer }
      const dependency = conversationDependency(name)
      if (dependency) return dependency
      if (name.endsWith('/services/agentConversation.ts')) return { conversationToolNames: {} }
      if (name.endsWith('/useMapSettings.ts')) return { useMapSettings: () => null }
      if (name.endsWith('/agentConversation/ToolActivity.tsx')) return { toolNames: {}, ToolActivityGroup: () => null }
      if (name.endsWith('/guide/markdown')) return { renderMarkdown: (text: string) => text }
      if (name.endsWith('/agentConversation/markdownStreamBlocks.ts')) return { replyMarkdownBlocks: (text: string) => [text] }
      if (name.endsWith('/menuEvents')) return { useMenuDismiss() {} }
      if (name.endsWith('/agentConversation/EffortGlyph')) return { EffortGlyph: () => null }
      if (name.endsWith('/ConversationShareCard')) return { ConversationShareCard: () => null }
      if (name.endsWith('.css')) return { default: new Proxy({}, { get: (_target, key) => String(key) }) }
      return require(name)
    },
  })
  const AgentConversation = exports.AgentConversation as (props: unknown) => unknown
  const controller = {
    open: true,
    draft: '',
    replyTo: '',
    setReplyTo() {},
    editable: true,
    attachments: [],
    model: 'test',
    reasoning: 'default',
    permissionMode: 'default',
    approvalBusy: null,
    workspaceId: '',
    setWorkspaceId() {},
    options: {
      models: [{ id: 'test', label: 'Test', reasoning: [{ id: 'default', label: '默认' }] }],
      attachments: { accept: '.txt', max_files: 4, max_file_bytes: 1000 },
    },
    snapshot: { conversation_id: 'conv-1', messages: [], turns: [], approvals: [] },
    ...controllerOverrides,
  }
  return {
    MockWorkspaceDrawer,
    render: () => renderer.render(() => AgentConversation({ locale: 'zh', controller })),
  }
}

test('AgentConversation hides workspace UI for everyday operators without ?debug=1', async () => {
  let called = 0
  const view = renderConversation(
    async () => { called++; return { available: true, workspaces: [sampleWorkspace] } },
    { workspaceId: 'ws-1' },
    '',
  )
  view.render()
  await flushMicrotasks()
  const tree = view.render()
  const nodes = walk(tree)
  assert.equal(called, 0)
  assert.equal(nodes.some(node => 'data-workspace-trigger' in node.props), false)
  assert.equal(nodes.some(node => 'data-workspace-chip' in node.props), false)
  assert.equal(nodes.some(node => node.type === view.MockWorkspaceDrawer), false)
})

test('AgentConversation hides all workspace UI when backend reports unavailable (503)', async () => {
  const view = renderConversation(async () => ({ available: false, workspaces: [] }), { workspaceId: 'ws-1' }, '?debug=1')
  view.render()
  await flushMicrotasks()
  const tree = view.render()
  const nodes = walk(tree)
  assert.equal(nodes.some(node => 'data-workspace-trigger' in node.props), false)
  assert.equal(nodes.some(node => 'data-workspace-chip' in node.props), false)
  assert.equal(nodes.some(node => node.type === view.MockWorkspaceDrawer), false)
})

test('AgentConversation displays workspace trigger and active workspace chip in ?debug=1 when available', async () => {
  const selected: string[] = []
  const view = renderConversation(
    async () => ({ available: true, workspaces: [sampleWorkspace] }),
    { workspaceId: 'ws-1', setWorkspaceId: (id: string) => selected.push(id) },
    '?debug=1',
  )
  view.render()
  await flushMicrotasks()
  let tree = view.render()
  let nodes = walk(tree)

  const trigger = nodes.find(node => 'data-workspace-trigger' in node.props)
  assert.ok(trigger)
  assert.equal(trigger.props['aria-label'], '工作区')

  const chip = nodes.find(node => 'data-workspace-chip' in node.props)
  assert.ok(chip)
  assert.match(textContent(chip), /导航调试/)

  // Clear chip switches back to default repo.
  const clearBtn = nodes.find(node => node.props['aria-label'] === '退出工作区')
  assert.ok(clearBtn)
  ;(clearBtn.props.onClick as () => void)()
  assert.deepEqual(selected, [''])

  // Trigger opens WorkspaceDrawer.
  ;(trigger.props.onClick as () => void)()
  tree = view.render()
  nodes = walk(tree)
  const drawerNode = nodes.find(node => node.type === view.MockWorkspaceDrawer)
  assert.ok(drawerNode)
  assert.equal(drawerNode.props.activeWorkspaceId, 'ws-1')
})

// ── WorkspaceDrawer interaction tests ────────────────────────────

class MockWorkspaceError extends Error {
  readonly status: number
  readonly reason: string
  constructor(message: string, status: number, reason: string) {
    super(message)
    this.status = status
    this.reason = reason
  }
}

function mountDrawer(
  apiOverrides: Record<string, unknown>,
  initialProps: {
    workspaces?: AgentWorkspace[]
    activeWorkspaceId?: string
    onSelect?: (id: string) => void
    onWorkspacesChange?: (next: AgentWorkspace[]) => void
    onClose?: () => void
  } = {},
) {
  const renderer = createStatefulRenderer()
  const exports: Record<string, unknown> = {}
  const api = {
    AgentWorkspaceError: MockWorkspaceError,
    listAgentWorkspaces: async () => ({ available: true, workspaces: initialProps.workspaces ?? [sampleWorkspace] }),
    createAgentWorkspace: async () => sampleWorkspace,
    deleteAgentWorkspace: async (workspace_id: string) => ({ workspace_id, deleted: true }),
    listAgentCheckpoints: async () => [sampleCheckpoint],
    createAgentCheckpoint: async (_wsId: string, label: string) => ({ ...sampleCheckpoint, checkpoint_id: 'cp-2', label }),
    restoreAgentCheckpoint: async (workspace_id: string, checkpoint_id: string) => ({
      workspace_id, checkpoint_id, restored: true, commit: 'abcdef1', untracked_files_removed: false,
    }),
    ...apiOverrides,
  }
  runInNewContext(drawerSource, {
    exports,
    require: (name: string) => {
      if (name === 'react') return renderer.react
      if (name.endsWith('/Modal')) {
        return {
          ModalShell: (props: Record<string, unknown>) => require('react').createElement('dialog', { open: true }, props.headerAction, props.children),
        }
      }
      if (name.endsWith('agentWorkspace.ts')) return api
      if (name.endsWith('.css')) return { default: new Proxy({}, { get: (_target, key) => String(key) }) }
      return require(name.startsWith('.') ? fileURLToPath(new URL(name, drawerUrl)) : name)
    },
  })
  const WorkspaceDrawer = exports.WorkspaceDrawer as (props: Record<string, unknown>) => View
  let workspaces = initialProps.workspaces ?? [sampleWorkspace]
  let activeWorkspaceId = initialProps.activeWorkspaceId ?? ''
  const selected: string[] = []

  const props = () => ({
    workspaces,
    activeWorkspaceId,
    conversationId: 'conv-1',
    onSelect: (id: string) => {
      selected.push(id)
      activeWorkspaceId = id
      initialProps.onSelect?.(id)
    },
    onWorkspacesChange: (next: AgentWorkspace[]) => {
      workspaces = next
      initialProps.onWorkspacesChange?.(next)
    },
    onClose: initialProps.onClose ?? (() => {}),
  })

  return {
    render: () => renderer.render(() => WorkspaceDrawer(props())),
    get workspaces() { return workspaces },
    get activeWorkspaceId() { return activeWorkspaceId },
    selected,
  }
}

test('WorkspaceDrawer creates workspace, saves checkpoint, handles dirty restore force retry, and hides internal paths', async () => {
  const restoreCalls: Array<{ wsId: string; cpId: string; force: boolean }> = []
  const drawer = mountDrawer({
    createAgentWorkspace: async (input: AgentWorkspaceCreateInput) => ({
      ...sampleWorkspace,
      workspace_id: 'ws-new',
      name: input.name,
      branch: input.branch ?? 'lingtu/ws-new',
      checkpoint_count: 0,
      checkpoints: [],
    }),
    createAgentCheckpoint: async (_wsId: string, label: string) => ({
      checkpoint_id: 'cp-new',
      label,
      commit: '9876543210fedcba',
      created_at: 1700000200,
    }),
    restoreAgentCheckpoint: async (wsId: string, cpId: string, force = false) => {
      restoreCalls.push({ wsId, cpId, force })
      if (!force) throw new MockWorkspaceError('存在未提交修改', 409, 'workspace_dirty')
      return { workspace_id: wsId, checkpoint_id: cpId, restored: true, commit: 'abcdef1', untracked_files_removed: true }
    },
  }, { workspaces: [sampleWorkspace], activeWorkspaceId: 'ws-1' })

  let tree = drawer.render()
  await flushMicrotasks()
  tree = drawer.render()

  // Never leaks internal filesystem paths or parenthetical disclaimers.
  const fullText = textContent(tree)
  assert.doesNotMatch(fullText, /\/secret\/internal|\.lingtu|worktree|http|（|）/i)
  assert.match(fullText, /默认仓库/)
  assert.match(fullText, /导航调试/)
  assert.match(fullText, /建图前/)

  // 1. Restore dirty checkpoint -> inline prompt -> force retry.
  let nodes = walk(tree)
  const restoreBtn = nodes.find(node => node.type === 'button' && textContent(node) === '恢复')
  assert.ok(restoreBtn)
  ;(restoreBtn.props.onClick as () => void)()
  await flushMicrotasks()
  tree = drawer.render()
  nodes = walk(tree)

  const dirtyBar = nodes.find(node => 'data-dirty-restore' in node.props)
  assert.ok(dirtyBar)
  assert.match(textContent(dirtyBar), /存在未提交修改/)
  const forceRestoreBtn = nodes.find(node => node.type === 'button' && textContent(node) === '强制恢复')
  assert.ok(forceRestoreBtn)
  ;(forceRestoreBtn.props.onClick as () => void)()
  await flushMicrotasks()
  tree = drawer.render()

  assert.deepEqual(restoreCalls, [
    { wsId: 'ws-1', cpId: 'cp-1', force: false },
    { wsId: 'ws-1', cpId: 'cp-1', force: true },
  ])
  assert.match(textContent(tree), /已恢复/)

  // 2. Save checkpoint.
  nodes = walk(tree)
  const cpInput = nodes.find(node => node.props['aria-label'] === '检查点名称')
  assert.ok(cpInput)
  ;(cpInput.props.onChange as (event: { target: { value: string } }) => void)({ target: { value: '调参后' } })
  tree = drawer.render()
  nodes = walk(tree)
  const cpForm = nodes.find(node => node.type === 'form' && walk(node).some(child => child.props['aria-label'] === '检查点名称'))
  assert.ok(cpForm)
  ;(cpForm.props.onSubmit as (event: { preventDefault(): void }) => void)({ preventDefault() {} })
  await flushMicrotasks()
  tree = drawer.render()
  assert.match(textContent(tree), /已保存/)
  assert.match(textContent(tree), /调参后/)
  assert.equal(drawer.workspaces[0].checkpoint_count, 2)

  // 3. Create new workspace.
  nodes = walk(tree)
  const nameInput = nodes.find(node => node.props['aria-label'] === '工作区名称')
  assert.ok(nameInput)
  ;(nameInput.props.onChange as (event: { target: { value: string } }) => void)({ target: { value: '新实验' } })
  tree = drawer.render()
  nodes = walk(tree)
  const createForm = nodes.find(node => node.type === 'form' && walk(node).some(child => child.props['aria-label'] === '工作区名称'))
  assert.ok(createForm)
  ;(createForm.props.onSubmit as (event: { preventDefault(): void }) => void)({ preventDefault() {} })
  await flushMicrotasks()
  tree = drawer.render()
  assert.equal(drawer.workspaces.length, 2)
  assert.equal(drawer.activeWorkspaceId, 'ws-new')
  assert.match(textContent(tree), /已创建/)
})

test('WorkspaceDrawer handles dirty delete with explicit force retry and falls back to default repo', async () => {
  const deleteCalls: Array<{ wsId: string; force: boolean }> = []
  const drawer = mountDrawer({
    deleteAgentWorkspace: async (wsId: string, force = false) => {
      deleteCalls.push({ wsId, force })
      if (!force) throw new MockWorkspaceError('存在未提交修改', 409, 'worktree_remove_failed')
      return { workspace_id: wsId, deleted: true }
    },
  }, { workspaces: [sampleWorkspace], activeWorkspaceId: 'ws-1' })

  let tree = drawer.render()
  await flushMicrotasks()
  tree = drawer.render()

  let nodes = walk(tree)
  const deleteBtn = nodes.find(node => node.props['aria-label'] === '删除 导航调试')
  assert.ok(deleteBtn)
  ;(deleteBtn.props.onClick as () => void)()
  await flushMicrotasks()
  tree = drawer.render()
  nodes = walk(tree)

  const dirtyBar = nodes.find(node => 'data-dirty-delete' in node.props)
  assert.ok(dirtyBar)
  const forceDeleteBtn = nodes.find(node => node.type === 'button' && textContent(node) === '强制删除')
  assert.ok(forceDeleteBtn)
  ;(forceDeleteBtn.props.onClick as () => void)()
  await flushMicrotasks()
  tree = drawer.render()

  assert.deepEqual(deleteCalls, [
    { wsId: 'ws-1', force: false },
    { wsId: 'ws-1', force: true },
  ])
  assert.equal(drawer.workspaces.length, 0)
  assert.equal(drawer.activeWorkspaceId, '')
  assert.match(textContent(tree), /已删除/)
})
