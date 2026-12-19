import { useCallback, useEffect, useMemo, useRef, useState } from 'react'
import { useMapSettings } from './useMapSettings.ts'
import { makeRequestId } from '../services/api'
import { readBotProfile, botPersona } from '../services/botProfile.ts'
import type { AgentMessageEvent, AgentStreamEvent } from '../types'
import {
  ConversationError, cancelConversationTurn, createConversation, createConversationShare, deleteConversationShare, fetchConversation, fetchConversationOptions,
  isConversationAttachment, isConversationPermission, listConversations, searchConversations, parseConversationApprovalEvent, parseConversationMessageEvent, parseConversationTurnEvent, mergeConversationMessages, resolveConversationApproval, editQueuedMessage, promoteQueuedMessage,
  sendConversationMessage, updateConversation, uploadConversationAttachment, forkConversation as createConversationFork,
  type ConversationApproval, type ConversationAttachment, type ConversationMapContext, type ConversationMetadata, type ConversationOptions, type ConversationPermission, type ConversationSearchResult, type ConversationSnapshot, type ConversationSubmission, type ConversationTurn,
} from '../services/agentConversation'

function turnStateRank(state: ConversationTurn['state']): number {
  if (state === 'queued') return 0
  if (state === 'running') return 1
  return 2
}

function mergeConversationTurns(previous: ConversationTurn[], incoming: ConversationTurn[]): ConversationTurn[] {
  const byId = new Map(previous.map(turn => [turn.turn_id, turn]))
  return incoming.map(turn => {
    const current = byId.get(turn.turn_id)
    return current && turnStateRank(current.state) > turnStateRank(turn.state) ? current : turn
  })
}

function mergeConversationApprovals(
  previous: ConversationApproval[] | undefined,
  incoming: ConversationApproval[] | undefined,
): ConversationApproval[] | undefined {
  if (!incoming || !previous?.length) return incoming
  const byId = new Map(previous.map(item => [item.approval_id, item]))
  return incoming.map(item => {
    const current = byId.get(item.approval_id)
    return current && current.state !== 'pending' && item.state === 'pending' ? current : item
  })
}

interface StoredConversation {
  conversation_id: string
  draft: string
  replyTo: string
  replyQuote: string
  pending: ConversationSubmission | null
  editable?: boolean
  model: string
  reasoning: string
  permissionMode: ConversationPermission
  attachments: ConversationAttachment[]
  queuedEdit?: { id: string; text: string } | null
  includeMapContext: boolean
  includeSelection: boolean
  workspaceId: string
}

function conversationStorageKey(botId: string): string {
  return botId === 'lingtu-default'
    ? `lingtu.agent.conversation:${location.origin}`
    : `lingtu.agent.conversation:${location.origin}:${botId}`
}

function readStoredConversation(key = `lingtu.agent.conversation:${location.origin}`): StoredConversation {
  try {
    const stored = JSON.parse(localStorage.getItem(key) ?? 'null')
    if (stored && typeof stored.conversation_id === 'string' && typeof stored.draft === 'string') {
      const pending = stored.pending
      return { conversation_id: stored.conversation_id, draft: stored.draft, replyTo: typeof stored.replyTo === 'string' ? stored.replyTo : '', editable: stored.editable === true,
        includeMapContext: stored.includeMapContext !== false, includeSelection: stored.includeSelection !== false,
        workspaceId: typeof stored.workspaceId === 'string' ? stored.workspaceId : '',
        queuedEdit: stored.queuedEdit && typeof stored.queuedEdit.id === 'string' && typeof stored.queuedEdit.text === 'string'
          ? stored.queuedEdit : null,
        replyQuote: typeof stored.replyQuote === 'string' ? stored.replyQuote : '',
        model: typeof stored.model === 'string' ? stored.model : '', reasoning: typeof stored.reasoning === 'string' ? stored.reasoning : '',
        permissionMode: isConversationPermission(stored.permissionMode) ? stored.permissionMode : 'default',
        attachments: Array.isArray(stored.attachments) ? stored.attachments.filter(isConversationAttachment) : [],
        pending: pending && typeof pending.message_id === 'string' && typeof pending.text === 'string'
          && ['model', 'reasoning', 'reply_to_message_id', 'reply_quote', 'workspace_id'].every(key => pending[key] == null || typeof pending[key] === 'string')
          && (pending.persona == null || typeof pending.persona === 'string' && pending.persona.length <= 2000)
          && (pending.attachment_ids == null || (Array.isArray(pending.attachment_ids)
            && pending.attachment_ids.every((id: unknown) => typeof id === 'string')))
          ? { message_id: pending.message_id, text: pending.text, model: pending.model, reasoning: pending.reasoning, enqueue: pending.enqueue === true,
            ...(pending.persona ? { persona: pending.persona } : {}),
            ...(pending.workspace_id ? { workspace_id: pending.workspace_id } : {}),
            reply_to_message_id: pending.reply_to_message_id, attachment_ids: pending.attachment_ids, map_context: pending.map_context,
            ...(pending.reply_quote ? { reply_quote: pending.reply_quote } : {}),
            permission_mode: isConversationPermission(pending.permission_mode) ? pending.permission_mode : 'default' } : null }
    }
  } catch { /* Storage can be unavailable in a browser privacy session. */ }
  return { conversation_id: '', draft: '', replyTo: '', replyQuote: '', pending: null, model: '', reasoning: '', permissionMode: 'default', attachments: [], includeMapContext: true, includeSelection: true, workspaceId: '' }
}

function persistStoredConversation(targetBotId: string, next: StoredConversation): boolean {
  try {
    const serialized = JSON.stringify(next)
    localStorage.setItem(conversationStorageKey(targetBotId), serialized)
    if (next.conversation_id) localStorage.setItem(`lingtu.agent.draft:${location.origin}:${next.conversation_id}`, serialized)
    return true
  } catch {
    return false
  }
}

function resolveModelSelection(
  options: ConversationOptions | null,
  preferredModel: string,
  preferredReasoning: string,
  fallbackModel = '',
): { model: string; reasoning: string } {
  if (!options) return { model: preferredModel, reasoning: preferredReasoning }
  const model = options.models.find(item => item.id === preferredModel && item.configured !== false)
    ?? (fallbackModel ? options.models.find(item => item.id === fallbackModel && item.configured !== false) : undefined)
    ?? options.models.find(item => item.id === options.default_model && item.configured !== false)
    ?? options.models.find(item => item.configured !== false)
    ?? options.models.find(item => item.id === options.default_model)
  if (!model) return { model: preferredModel, reasoning: preferredReasoning }
  const reasoning = model.reasoning.find(item => item.id === preferredReasoning)?.id
    ?? model.reasoning.find(item => item.id === options.default_reasoning)?.id
    ?? model.reasoning[0]?.id ?? ''
  return { model: model.id, reasoning }
}

export function useAgentConversation(
  onRunObserved?: (runId: string, instruction: string) => void,
  enabled = true,
  liveMessage?: AgentMessageEvent | null,
  botId = 'lingtu-default',
  subscribeAgentEvents?: ((listener: (event: AgentStreamEvent) => void) => () => void) | null,
  sseConnected?: boolean,
) {
  const mapSettings = useMapSettings()
  const mapContext = useRef<ConversationSubmission['map_context']>(null)
  const [stored, setStored] = useState(() => readStoredConversation(conversationStorageKey(botId)))
  const botIdRef = useRef(botId)
  const map = mapSettings?.map
  const selection = mapSettings?.selection
  const context = useMemo<ConversationMapContext | null>(() => map ? { map_id: map.name, content_epoch: map.contentEpoch,
    selection: selection ? { min: [selection.min.x, selection.min.y, selection.min.z],
      max: [selection.max.x, selection.max.y, selection.max.z] } : null } : null, [map, selection])
  useEffect(() => {
    mapContext.current = context && stored.includeMapContext
      ? { ...context, selection: stored.includeSelection ? context.selection : null } : null
  }, [context, stored.includeMapContext, stored.includeSelection])
  const storedRef = useRef(stored)
  const [snapshot, setSnapshot] = useState<ConversationSnapshot | null>(null)
  const snapshotRef = useRef<ConversationSnapshot | null>(null)
  const [liveThoughts, setLiveThoughts] = useState<Record<string, { text: string; stage: string; done: boolean; startedAt?: number; durationMs?: number }>>({})
  const [open, setOpen] = useState(false)
  const [sessionListOpen, setSessionListOpen] = useState(false)
  const [conversations, setConversations] = useState<ConversationMetadata[]>([])
  const [searchQuery, setSearchQuery] = useState('')
  const [searchResults, setSearchResults] = useState<ConversationSearchResult[]>([])
  const [searchBusy, setSearchBusy] = useState(false)
  const [searchError, setSearchError] = useState('')
  const [searchTarget, setSearchTarget] = useState<{ conversationId: string; messageId: string; query: string } | null>(null)
  const [archivedView, setArchivedView] = useState(false)
  const [sessionsLoading, setSessionsLoading] = useState(false)
  const [sessionBusy, setSessionBusy] = useState<string | null>(null)
  const sessionBusyRef = useRef<string | null>(null)
  const sessionsRequest = useRef(0)
  const sessionEpoch = useRef(0)
  const mutationEpoch = useRef(0)
  const [historyLoading, setHistoryLoading] = useState(false)
  const historyRequest = useRef<Promise<boolean> | null>(null)
  const expandedHistory = useRef<string | null>(null)
  const [shareBusy, setShareBusy] = useState(false)
  const shareBusyRef = useRef(false)
  const [sending, setSending] = useState(false)
  const [loading, setLoading] = useState(false)
  const [error, setError] = useState('')
  const [refreshError, setRefreshError] = useState('')
  const [notice, setNotice] = useState('')
  const [options, setOptions] = useState<ConversationOptions | null>(null)
  const optionsRef = useRef<ConversationOptions | null>(null)
  const [optionsError, setOptionsError] = useState('')
  const [optionsUnavailable, setOptionsUnavailable] = useState(false)
  const [optionsLoading, setOptionsLoading] = useState(false)
  const optionsRequest = useRef<Promise<void> | null>(null)
  const optionsAttempted = useRef(false)
  const [uploading, setUploading] = useState(false)
  const [approvalBusy, setApprovalBusy] = useState<string | null>(null)
  const approvalBusyRef = useRef<string | null>(null)
  const [cancelling, setCancelling] = useState(false)
  const cancellingRef = useRef(false)
  const uploadingRef = useRef(false)
  const mounted = useRef(true)
  const sendingRef = useRef(false)
  const refreshRef = useRef<Promise<void> | null>(null)
  const observedRuns = useRef(new Set<string>())
  const runObserver = useRef(onRunObserved)

  useEffect(() => { runObserver.current = onRunObserved }, [onRunObserved])
  useEffect(() => {
    mounted.current = true
    return () => { mounted.current = false }
  }, [])

  const save = useCallback((next: StoredConversation) => {
    storedRef.current = next
    if (mounted.current) setStored(next)
    if (!persistStoredConversation(botIdRef.current, next) && mounted.current) {
      setNotice('浏览器无法保存会话，刷新后可能无法自动恢复。')
    }
  }, [])

  useEffect(() => {
    if (botIdRef.current === botId) return
    botIdRef.current = botId
    sessionEpoch.current++
    refreshRef.current = null
    snapshotRef.current = null
    expandedHistory.current = null
    historyRequest.current = null
    setHistoryLoading(false)
    setSnapshot(null)
    setLiveThoughts({})
    setConversations([])
    setSearchResults([])
    setSearchTarget(null)
    setError('')
    setRefreshError('')
    setNotice('')
    const raw = readStoredConversation(conversationStorageKey(botId))
    const resolved = resolveModelSelection(optionsRef.current, raw.model, raw.reasoning)
    const next: StoredConversation = { ...raw, model: resolved.model, reasoning: resolved.reasoning }
    storedRef.current = next
    setStored(next)
  }, [botId])

  const loadOptions = useCallback(async () => {
    if (optionsRequest.current) return optionsRequest.current
    optionsAttempted.current = true
    const operation = async () => {
      if (mounted.current) setOptionsLoading(true)
      try {
        const next = await fetchConversationOptions()
        if (!mounted.current) return
        if (!next) {
          optionsRef.current = null
          setOptions(null)
          setOptionsError('')
          setOptionsUnavailable(true)
          return
        }
        optionsRef.current = next
        setOptions(next)
        setOptionsError('')
        setOptionsUnavailable(false)
        const current = storedRef.current
        const persisted = readStoredConversation(conversationStorageKey(botId))
        const permissionMode = next.permission_modes.includes(persisted.permissionMode)
          ? persisted.permissionMode
          : current.permissionMode
        const { model, reasoning } = resolveModelSelection(next, current.model, current.reasoning)
        save({ ...current, permissionMode, model, reasoning })
      } catch (failure) {
        optionsRef.current = null
        if (mounted.current) {
          setOptions(null)
          setOptionsUnavailable(false)
          setOptionsError(failure instanceof Error ? failure.message : String(failure))
        }
      } finally { if (mounted.current) setOptionsLoading(false) }
    }
    optionsRequest.current = operation()
    try { await optionsRequest.current } finally { optionsRequest.current = null }
  }, [botId, save])

  // Defer /api/v1/agent/options off first paint in browsers until chat opens, composer is focused, or idle.
  const deferOptionsOnBoot = typeof window !== 'undefined' && typeof document !== 'undefined'
  useEffect(() => {
    if (!enabled || optionsRef.current || optionsRequest.current || optionsAttempted.current) return
    if (!deferOptionsOnBoot || open || sessionListOpen) {
      void loadOptions()
      return
    }
    let fired = false
    const cleanup = () => {
      clearTimeout(timer)
      document.removeEventListener('focusin', onInteract, true)
      document.removeEventListener('pointerdown', onInteract, true)
    }
    const trigger = () => {
      if (fired || !mounted.current) return
      fired = true
      cleanup()
      void loadOptions()
    }
    const onInteract = (event: Event) => {
      const target = event.target
      if (target instanceof Element && target.closest('[data-agent-conversation]')) {
        trigger()
      }
    }
    const timer = setTimeout(trigger, 2500)
    document.addEventListener('focusin', onInteract, true)
    document.addEventListener('pointerdown', onInteract, true)
    return cleanup
  }, [enabled, open, sessionListOpen, loadOptions, deferOptionsOnBoot])
  useEffect(() => {
    if (enabled && sseConnected === true && optionsAttempted.current && !optionsRef.current && !optionsRequest.current) {
      void loadOptions()
    }
  }, [enabled, sseConnected, loadOptions])

  const refresh = useCallback(async () => {
    if (refreshRef.current) return refreshRef.current
    const epoch = sessionEpoch.current
    const mutation = mutationEpoch.current
    const operation = async () => {
      if (mounted.current && !snapshotRef.current) setLoading(true)
      try {
        let id = storedRef.current.conversation_id
        if (!id) {
          id = await createConversation(botIdRef.current)
          if (!mounted.current || epoch !== sessionEpoch.current) return
          save({ ...storedRef.current, conversation_id: id })
        }
        let next: ConversationSnapshot
        try { next = await fetchConversation(id) }
        catch (failure) {
          if (!mounted.current || epoch !== sessionEpoch.current) return
          if (!(failure instanceof ConversationError) || failure.status !== 404) throw failure
          id = await createConversation(botIdRef.current)
          if (!mounted.current || epoch !== sessionEpoch.current) return
          save({ ...storedRef.current, conversation_id: id, pending: null, attachments: [], replyTo: '', replyQuote: '' })
          snapshotRef.current = null
          if (mounted.current) {
            setSnapshot(null)
            setNotice('原会话已不存在，历史未恢复。已建立新会话，保留的草稿需重新发送，附件需重新添加。')
          }
          next = await fetchConversation(id)
        }
        if (!mounted.current || epoch !== sessionEpoch.current || mutation !== mutationEpoch.current) return
        const sameConversation = snapshotRef.current?.conversation_id === id
        next = {
          ...next,
          messages: mergeConversationMessages(sameConversation ? snapshotRef.current?.messages ?? [] : [], next.messages),
          turns: sameConversation ? mergeConversationTurns(snapshotRef.current?.turns ?? [], next.turns) : next.turns,
          approvals: sameConversation ? mergeConversationApprovals(snapshotRef.current?.approvals, next.approvals) : next.approvals,
          history_cursor: expandedHistory.current === id ? snapshotRef.current?.history_cursor : next.history_cursor,
        }
        snapshotRef.current = next
        setSnapshot(next)
        const pending = storedRef.current.pending
        setRefreshError('')
        if (pending && next.messages.some(message => message.id === pending.message_id)) {
          save({ ...storedRef.current, pending: null, draft: '', replyTo: '', replyQuote: '', attachments: [] })
          setError('')
        }
        const runMessage = next.messages.findLast(message => Boolean(message.run_id))
        const runId = next.active_run?.run_id || runMessage?.run_id
          || next.turns.findLast(turn => Boolean(turn.run_id))?.run_id
        if (runId && !observedRuns.current.has(runId)) {
          observedRuns.current.add(runId)
          const turnId = runMessage?.turn_id
          const instruction = next.active_run?.instruction
            || next.messages.find(message => message.role === 'user' && message.turn_id === turnId)?.text || '当前任务'
          runObserver.current?.(runId, instruction)
        }
      } catch (failure) {
        if (mounted.current && epoch === sessionEpoch.current) setRefreshError(failure instanceof Error ? failure.message : String(failure))
      } finally { if (mounted.current && epoch === sessionEpoch.current) setLoading(false) }
    }
    const pendingRefresh = operation()
    refreshRef.current = pendingRefresh
    try { await pendingRefresh } finally { if (refreshRef.current === pendingRefresh) refreshRef.current = null }
  }, [save])

  const loadHistory = useCallback(async () => {
    if (historyRequest.current) return historyRequest.current
    const current = snapshotRef.current
    const cursor = current?.history_cursor
    if (!current || cursor == null) return false
    const epoch = sessionEpoch.current
    setHistoryLoading(true)
    const operation = (async () => {
      try {
        const page = await fetchConversation(current.conversation_id, cursor)
        if (!mounted.current || epoch !== sessionEpoch.current) return false
        const latest = snapshotRef.current!
        expandedHistory.current = current.conversation_id
        snapshotRef.current = { ...latest, messages: mergeConversationMessages(latest.messages, page.messages), history_cursor: page.history_cursor }
        setSnapshot(snapshotRef.current)
        return true
      } catch (failure) {
        if (mounted.current && epoch === sessionEpoch.current) setError(failure instanceof Error ? failure.message : String(failure))
        return false
      } finally { if (mounted.current && epoch === sessionEpoch.current) setHistoryLoading(false) }
    })()
    historyRequest.current = operation
    try { return await operation }
    finally {
      if (historyRequest.current === operation) historyRequest.current = null
    }
  }, [])

  const applyAgentEvent = useCallback((rawEvent: AgentStreamEvent | null | undefined) => {
    if (!rawEvent) return
    const activeConversationId = storedRef.current.conversation_id
    if (!activeConversationId) return

    if (rawEvent.type === 'agent_message') {
      const event = parseConversationMessageEvent(rawEvent)
      if (!event || event.conversation_id !== activeConversationId) return
      const current = snapshotRef.current ?? { conversation_id: event.conversation_id, messages: [], turns: [] }
      const previous = current.messages.find(message => message.id === event.id)
      if (previous && (previous.revision ?? 0) >= (event.revision ?? 0)) return
      const turn = current.turns.find(item => item.turn_id === event.turn_id)
      if (event.metadata?.status === 'streaming' && turn && turn.state !== 'running') return
      snapshotRef.current = { ...current, messages: mergeConversationMessages(current.messages, [event]) }
      setSnapshot(snapshotRef.current)
      return
    }

    if (rawEvent.type === 'agent_turn') {
      const event = parseConversationTurnEvent(rawEvent)
      if (!event || event.conversation_id !== activeConversationId) return
      const current = snapshotRef.current ?? { conversation_id: event.conversation_id, messages: [], turns: [] }
      const existingIndex = current.turns.findIndex(item => item.turn_id === event.turn.turn_id)
      const existing = existingIndex >= 0 ? current.turns[existingIndex] : undefined
      if (existing && turnStateRank(existing.state) > turnStateRank(event.turn.state)) return
      const nextTurns = existingIndex >= 0
        ? current.turns.map((item, idx) => idx === existingIndex ? event.turn : item)
        : [...current.turns, event.turn]
      const nextSnapshot: ConversationSnapshot = {
        ...current,
        turns: nextTurns,
        ...(typeof event.ts === 'number' ? { server_time: Math.max(current.server_time ?? 0, event.ts) } : {}),
      }
      snapshotRef.current = nextSnapshot
      setSnapshot(nextSnapshot)
      const runId = event.turn.run_id
      if (runId && !observedRuns.current.has(runId)) {
        observedRuns.current.add(runId)
        const instruction = nextSnapshot.active_run?.instruction
          || nextSnapshot.messages.find(message => message.role === 'user' && message.turn_id === event.turn.turn_id)?.text
          || '当前任务'
        runObserver.current?.(runId, instruction)
      }
      return
    }

    if (rawEvent.type === 'agent_approval') {
      const event = parseConversationApprovalEvent(rawEvent)
      if (!event || event.conversation_id !== activeConversationId) return
      const current = snapshotRef.current ?? { conversation_id: event.conversation_id, messages: [], turns: [] }
      const existingApprovals = current.approvals ?? []
      const existingIndex = existingApprovals.findIndex(item => item.approval_id === event.approval.approval_id)
      const existing = existingIndex >= 0 ? existingApprovals[existingIndex] : undefined
      if (existing && existing.state !== 'pending' && event.approval.state === 'pending') return
      const nextApprovals = existingIndex >= 0
        ? existingApprovals.map((item, idx) => idx === existingIndex ? event.approval : item)
        : [...existingApprovals, event.approval]
      snapshotRef.current = { ...current, approvals: nextApprovals }
      setSnapshot(snapshotRef.current)
      return
    }

    if (rawEvent.type === 'agent_thought') {
      const thought = rawEvent as { conversation_id?: string; turn_id?: string; text?: string; stage?: string; done?: boolean; started_at?: number; duration_ms?: number; ts?: number }
      if (thought.conversation_id !== activeConversationId || !thought.turn_id) return
      const turnId = thought.turn_id
      setLiveThoughts(prev => ({
        ...prev,
        [turnId]: {
          text: typeof thought.text === 'string' ? thought.text : (prev[turnId]?.text ?? ''),
          stage: typeof thought.stage === 'string' ? thought.stage : (prev[turnId]?.stage ?? ''),
          done: Boolean(thought.done),
          startedAt: typeof thought.started_at === 'number' ? thought.started_at : prev[turnId]?.startedAt,
          durationMs: typeof thought.duration_ms === 'number' ? thought.duration_ms : prev[turnId]?.durationMs,
        },
      }))
      if (typeof thought.ts === 'number' && snapshotRef.current && snapshotRef.current.conversation_id === activeConversationId) {
        snapshotRef.current = {
          ...snapshotRef.current,
          server_time: Math.max(snapshotRef.current.server_time ?? 0, thought.ts),
        }
      }
    }
  }, [])

  useEffect(() => {
    if (!enabled || !subscribeAgentEvents) return
    return subscribeAgentEvents(applyAgentEvent)
  }, [enabled, subscribeAgentEvents, applyAgentEvent])

  useEffect(() => {
    if (!enabled || subscribeAgentEvents) return
    applyAgentEvent(liveMessage)
  }, [enabled, subscribeAgentEvents, liveMessage, applyAgentEvent])

  const streamDriven = Boolean(subscribeAgentEvents) || typeof sseConnected === 'boolean'
  const active = snapshot?.turns.some(turn => turn.state === 'running') ?? false
  const hasPendingTurn = snapshot?.turns.some(turn => turn.state === 'running' || turn.state === 'queued') ?? false

  // Legacy polling fallback when the caller does not wire SSE event delivery or connection status.
  useEffect(() => {
    if (streamDriven) return
    if (!enabled || !options) return
    if (!open && !storedRef.current.conversation_id && !active) return
    let disposed = false
    let timer: ReturnType<typeof setTimeout> | undefined
    const poll = async () => {
      await refresh()
      if (!disposed && (open || snapshotRef.current?.turns.some(turn => turn.state === 'running' || turn.state === 'queued'))) {
        timer = setTimeout(poll, 1_000)
      }
    }
    void poll()
    return () => { disposed = true; if (timer) clearTimeout(timer) }
  }, [streamDriven, open, active, snapshot?.conversation_id, refresh, enabled, options])

  // Stream-driven initial load, drawer reopen, standby resume, and Bot switch fetch.
  const prevStreamFetchState = useRef<{ enabled: boolean; open: boolean; botId: string }>({ enabled: false, open: false, botId })
  useEffect(() => {
    const prev = prevStreamFetchState.current
    prevStreamFetchState.current = { enabled, open, botId }
    if (!streamDriven || !enabled || !options) return
    const shouldFetch = !snapshotRef.current
      || (open && !prev.open)
      || (enabled && !prev.enabled)
      || botId !== prev.botId
    if (!shouldFetch) return
    if (!open && !storedRef.current.conversation_id) return
    void refresh()
  }, [streamDriven, enabled, options, open, botId, refresh])

  // Reconcile missed events once SSE transitions from disconnected back to connected.
  const prevSseConnected = useRef<boolean | undefined>(sseConnected)
  useEffect(() => {
    const wasConnected = prevSseConnected.current
    prevSseConnected.current = sseConnected
    if (!streamDriven || !enabled || !options) return
    if (wasConnected === false && sseConnected === true) {
      if (open || storedRef.current.conversation_id || snapshotRef.current?.turns.some(turn => turn.state === 'running' || turn.state === 'queued')) {
        void refresh()
      }
    }
  }, [streamDriven, sseConnected, enabled, options, open, refresh])

  // Slow 5s safety poll only when SSE is disconnected AND a turn is actively running or queued.
  useEffect(() => {
    if (!streamDriven || !enabled || !options) return
    if (sseConnected !== false || !hasPendingTurn) return
    let disposed = false
    let timer: ReturnType<typeof setTimeout> | undefined
    const schedule = () => {
      timer = setTimeout(async () => {
        await refresh()
        if (!disposed && snapshotRef.current?.turns.some(turn => turn.state === 'running' || turn.state === 'queued')) {
          schedule()
        }
      }, 5_000)
    }
    schedule()
    return () => { disposed = true; if (timer) clearTimeout(timer) }
  }, [streamDriven, enabled, options, sseConnected, hasPendingTurn, refresh])

  const loadSessions = useCallback(async (archived = archivedView, targetBotId = botId) => {
    const requestId = ++sessionsRequest.current
    setSessionsLoading(true)
    try {
      const items = await listConversations(archived, targetBotId)
      const scoped = items.filter(item => (item.bot_id ?? 'lingtu-default') === targetBotId)
      if (mounted.current && requestId === sessionsRequest.current && botIdRef.current === targetBotId) setConversations(scoped)
    } catch (failure) {
      if (mounted.current && requestId === sessionsRequest.current && botIdRef.current === targetBotId) setError(failure instanceof Error ? failure.message : String(failure))
    } finally { if (mounted.current && requestId === sessionsRequest.current) setSessionsLoading(false) }
  }, [archivedView, botId])

  useEffect(() => { if (enabled && options && sessionListOpen) void loadSessions() }, [sessionListOpen, loadSessions, enabled, options])

  useEffect(() => {
    let disposed = false
    const query = searchQuery.trim()
    setSearchResults([])
    setSearchError('')
    setSearchBusy(Boolean(enabled && options && sessionListOpen && query))
    if (!enabled || !options || !sessionListOpen || !query) return
    const timer = setTimeout(async () => {
      try {
        const results = await searchConversations(query, archivedView, botId)
        if (!disposed) setSearchResults(results)
      } catch (failure) {
        if (!disposed) setSearchError(failure instanceof Error ? failure.message : String(failure))
      } finally { if (!disposed) setSearchBusy(false) }
    }, 250)
    return () => { disposed = true; clearTimeout(timer) }
  }, [searchQuery, archivedView, sessionListOpen, enabled, options, botId])

  const withSessionAction = useCallback(async (key: string, action: () => Promise<void>) => {
    if (sessionBusyRef.current || sendingRef.current || uploadingRef.current || approvalBusyRef.current || shareBusyRef.current || cancellingRef.current) {
      const busy = new Error('请等待当前操作完成。')
      setError(busy.message)
      throw busy
    }
    sessionBusyRef.current = key
    setSessionBusy(key)
    setError('')
    try { await action() }
    catch (failure) {
      if (mounted.current) setError(failure instanceof Error ? failure.message : String(failure))
      throw failure
    } finally {
      sessionBusyRef.current = null
      if (mounted.current) setSessionBusy(null)
    }
  }, [])

  const selectSession = useCallback(async (id: string, fresh = false, initialSnapshot?: ConversationSnapshot) => {
    expandedHistory.current = null
    historyRequest.current = null
    setHistoryLoading(false)
    setSearchTarget(null)
    const current = storedRef.current
    const draft = readStoredConversation(`lingtu.agent.draft:${location.origin}:${id}`)
    const options = optionsRef.current
    const { model, reasoning } = resolveModelSelection(options, draft.model || current.model, draft.reasoning || current.reasoning, current.model)
    sessionEpoch.current++
    refreshRef.current = null
    snapshotRef.current = null
    setSnapshot(null)
    setLiveThoughts({})
    setRefreshError('')
    setNotice('')
    save({ ...draft, conversation_id: id, model, reasoning,
      ...(fresh && !current.conversation_id ? { draft: current.draft, attachments: current.attachments,
        includeMapContext: current.includeMapContext, includeSelection: current.includeSelection,
        workspaceId: current.workspaceId } : {}) })
    setOpen(true)
    if (initialSnapshot) {
      snapshotRef.current = initialSnapshot
      setSnapshot(initialSnapshot)
    } else await refresh()
  }, [refresh, save])

  const switchConversation = useCallback(async (id: string) => {
    await withSessionAction(id, async () => {
      if (id !== storedRef.current.conversation_id) {
        if (!storedRef.current.conversation_id && storedRef.current.draft.trim()) await refresh()
        await selectSession(id)
      }
      setOpen(true)
      setSessionListOpen(false)
    })
  }, [refresh, selectSession, withSessionAction])

  const openSearchResult = useCallback(async (result: ConversationSearchResult) => {
    const query = searchQuery.trim()
    setSearchTarget(null)
    await switchConversation(result.conversation_id)
    await withSessionAction('search', async () => {
      const epoch = sessionEpoch.current
      while (mounted.current && epoch === sessionEpoch.current && snapshotRef.current?.conversation_id === result.conversation_id) {
        if (snapshotRef.current.messages.some(message => message.id === result.message_id)) {
          setSearchTarget({ conversationId: result.conversation_id, messageId: result.message_id, query })
          return
        }
        if (snapshotRef.current.history_cursor == null) {
          setError('这条搜索结果已不存在，请重新搜索。')
          return
        }
        if (!await loadHistory()) return
      }
    })
  }, [switchConversation, loadHistory, searchQuery, withSessionAction])

  const createNewConversation = useCallback(async () => {
    await withSessionAction('create', async () => {
      if (refreshRef.current) await refreshRef.current
      const id = await createConversation(botIdRef.current)
      await selectSession(id, true)
      setSessionListOpen(false)
      await loadSessions()
    })
  }, [selectSession, loadSessions, withSessionAction])

  const forkConversation = useCallback(async (messageId: string) => {
    const current = storedRef.current
    const snapshot = snapshotRef.current
    const target = snapshot?.messages.find(message => message.id === messageId)
    const turn = snapshot?.turns.find(item => item.turn_id === target?.turn_id)
    if (current.pending) { setError('请先处理待重试消息，再创建会话分支。'); return }
    if (!current.conversation_id || !target || target.role !== 'assistant' || !turn
      || !['completed', 'failed', 'cancelled', 'interrupted'].includes(turn.state)
      || target.metadata?.status === 'streaming'
      || snapshot?.messages.some(message => message.turn_id === target.turn_id && message.role === 'assistant' && message.seq > target.seq)) {
      setError('只能从已结束轮次的最后一条回复创建分支。')
      return
    }
    await withSessionAction('fork', async () => {
      const metadata = await createConversationFork(current.conversation_id, messageId)
      let branch: ConversationSnapshot
      try { branch = await fetchConversation(metadata.conversation_id) }
      catch {
        throw new Error('分支已创建，但暂时无法读取。原会话已保留，请从历史会话打开分支，避免重复创建。')
      }
      if (!mounted.current) return
      setError('')
      await selectSession(metadata.conversation_id, false, { ...branch, metadata: branch.metadata ?? metadata })
      setSessionListOpen(false)
      setArchivedView(false)
      await loadSessions(false)
    })
  }, [selectSession, loadSessions, withSessionAction])

  const changeConversation = useCallback(async (id: string, changes: { title?: string; archived?: boolean }) => {
    await withSessionAction(id, async () => {
      const metadata = await updateConversation(id, changes)
      if (snapshotRef.current?.conversation_id === id) {
        sessionEpoch.current++
        refreshRef.current = null
        snapshotRef.current = { ...snapshotRef.current, metadata }
        setSnapshot(snapshotRef.current)
      }
      await loadSessions()
    })
  }, [loadSessions, withSessionAction])

  const renameConversation = useCallback((id: string, title: string) => changeConversation(id, { title }), [changeConversation])
  const archiveConversation = useCallback((id: string, archived: boolean) => changeConversation(id, { archived }), [changeConversation])

  const changeShare = useCallback(async (revoke: boolean): Promise<string | void> => {
    if (shareBusyRef.current || sessionBusyRef.current) return
    shareBusyRef.current = true
    setShareBusy(true)
    setError('')
    try {
      if (!storedRef.current.conversation_id) await refresh()
      const id = storedRef.current.conversation_id
      if (!id) throw new Error('会话尚未连接，请重试。')
      if (revoke) await deleteConversationShare(id)
      else await createConversationShare(id)
      if (refreshRef.current) await refreshRef.current
      await refresh()
      if (!revoke) {
        const share = snapshotRef.current?.share
        if (share) return `${location.origin}/?conversation-share=${encodeURIComponent(share.token)}`
      }
    } catch (failure) {
      if (mounted.current) setError(failure instanceof Error ? failure.message : String(failure))
      throw failure
    } finally {
      shareBusyRef.current = false
      if (mounted.current) setShareBusy(false)
    }
  }, [refresh])

  const shareCurrentConversation = useCallback(() => changeShare(false), [changeShare])
  const revokeShare = useCallback(async () => { await changeShare(true) }, [changeShare])
  const shareUrl = snapshot?.share ? `${location.origin}/?conversation-share=${encodeURIComponent(snapshot.share.token)}` : ''

  const setDraft = useCallback((nextDraft: string | ((current: string) => string)) => {
    if (enabled && !optionsRef.current && !optionsRequest.current && !optionsAttempted.current) {
      void loadOptions()
    }
    const current = storedRef.current
    const draft = typeof nextDraft === 'function' ? nextDraft(current.draft) : nextDraft
    if (!current.pending || current.editable) save({ ...current, draft,
      pending: draft !== current.draft ? null : current.pending })
  }, [enabled, loadOptions, save])

  const discardPending = useCallback(() => {
    const current = storedRef.current
    if (!current.pending || sendingRef.current || uploadingRef.current || sessionBusyRef.current) return
    const restoredDraft = current.draft || current.pending.text
    save({ ...current, pending: null, editable: true, draft: restoredDraft })
    setError('')
  }, [save])

  const setIncludeMapContext = useCallback((includeMapContext: boolean) => {
    const current = storedRef.current
    if (current.pending || sendingRef.current || sessionBusyRef.current) return
    save({ ...current, includeMapContext })
  }, [save])

  const setIncludeSelection = useCallback((includeSelection: boolean) => {
    const current = storedRef.current
    if (current.pending || sendingRef.current || sessionBusyRef.current) return
    save({ ...current, includeSelection })
  }, [save])

  const setWorkspaceId = useCallback((workspaceId: string) => {
    const current = storedRef.current
    if (sendingRef.current || sessionBusyRef.current || (current.pending && !current.editable)) return
    save({ ...current, workspaceId: workspaceId.trim(), pending: null })
  }, [save])

  const setQueuedEdit = useCallback((queuedEdit: StoredConversation['queuedEdit']) => {
    if (storedRef.current.conversation_id !== stored.conversation_id) return
    save({ ...storedRef.current, queuedEdit })
  }, [save, stored.conversation_id])

  const setReplyTo = useCallback((replyTo: string, replyQuote = '') => {
    const current = storedRef.current
    if (!current.pending || current.editable) save({ ...current, replyTo, replyQuote: replyTo ? replyQuote : '', pending: null })
  }, [save])

  const setModel = useCallback((id: string) => {
    const current = storedRef.current
    const model = optionsRef.current?.models.find(item => item.id === id)
    if (!model || model.configured === false || sendingRef.current || uploadingRef.current || sessionBusyRef.current) return
    const restoredDraft = current.pending ? (current.draft || current.pending.text) : current.draft
    save({ ...current, model: id,
      reasoning: model.reasoning.find(item => item.id === optionsRef.current?.default_reasoning)?.id ?? model.reasoning[0].id,
      pending: null, editable: true, draft: restoredDraft })
    if (current.pending) setError('')
  }, [save])

  const setReasoning = useCallback((reasoning: string) => {
    const current = storedRef.current
    if (sendingRef.current || uploadingRef.current || (current.pending && !current.editable)
      || !optionsRef.current?.models.find(model => model.id === current.model)?.reasoning.some(item => item.id === reasoning)) return
    save({ ...current, reasoning, pending: null })
  }, [save])

  const setPermissionMode = useCallback((permissionMode: ConversationPermission) => {
    const current = storedRef.current
    if (!optionsRef.current?.permission_modes.includes(permissionMode) || sendingRef.current || uploadingRef.current
      || (current.pending && !current.editable)) return
    save({ ...current, permissionMode, pending: null })
  }, [save])

  const decideApproval = useCallback(async (approvalId: string, approved: boolean) => {
    const id = storedRef.current.conversation_id
    if (!id || approvalBusyRef.current || cancellingRef.current || sessionBusyRef.current
      || !snapshotRef.current?.approvals?.some(item => item.approval_id === approvalId && item.state === 'pending')) return
    const epoch = sessionEpoch.current
    approvalBusyRef.current = approvalId
    setApprovalBusy(approvalId)
    setError('')
    try {
      const resolved = await resolveConversationApproval(id, approvalId, approved)
      mutationEpoch.current++
      if (mounted.current && epoch === sessionEpoch.current) {
        const latest = snapshotRef.current
        if (latest && latest.conversation_id === id && latest.approvals) {
          const nextApprovals = latest.approvals.map(item =>
            item.approval_id === approvalId
              ? { ...item, ...resolved, state: resolved?.state ?? (approved ? 'approved' : 'rejected') }
              : item,
          )
          const nextSnapshot: ConversationSnapshot = { ...latest, approvals: nextApprovals }
          snapshotRef.current = nextSnapshot
          setSnapshot(nextSnapshot)
        }
      }
    } catch (failure) {
      if (mounted.current && epoch === sessionEpoch.current) {
        setError(failure instanceof Error ? failure.message : String(failure))
      }
    } finally {
      if (refreshRef.current) await refreshRef.current
      await refresh()
      approvalBusyRef.current = null
      if (mounted.current) setApprovalBusy(null)
    }
  }, [refresh])

  const changeQueuedMessage = useCallback(async (turnId: string, text: string | null, promote = false) => {
    const id = storedRef.current.conversation_id
    try {
      if (promote) await promoteQueuedMessage(id, turnId)
      else await editQueuedMessage(id, turnId, text)
      mutationEpoch.current++
    } finally {
      if (refreshRef.current) await refreshRef.current
      await refresh()
    }
  }, [refresh])

  const addAttachments = useCallback(async (files: File[]): Promise<boolean> => {
    const current = storedRef.current
    const baseLimits = optionsRef.current?.attachments
    const model = optionsRef.current?.models.find(item => item.id === storedRef.current.model)
    const limits = baseLimits ? { ...baseLimits, accept: model?.attachment_accept ?? baseLimits.accept } : undefined
    if (!files.length || !limits || uploadingRef.current || sendingRef.current || sessionBusyRef.current || (current.pending && !current.editable)) return false
    const epoch = sessionEpoch.current
    const targetBotId = botIdRef.current
    setOpen(true)
    setError('')
    if (current.attachments.length + files.length > limits.max_files) {
      setError(`每条消息最多添加 ${limits.max_files} 个附件。`)
      return false
    }
    uploadingRef.current = true
    setUploading(true)
    let added = false
    try {
      if (!storedRef.current.conversation_id) await refresh()
      if (!mounted.current || epoch !== sessionEpoch.current || botIdRef.current !== targetBotId) return false
      const id = storedRef.current.conversation_id
      const targetModel = storedRef.current.model
      if (!id) throw new Error('会话尚未连接，请刷新后重试。')
      for (const file of files) {
        if (!mounted.current || epoch !== sessionEpoch.current || botIdRef.current !== targetBotId
          || storedRef.current.conversation_id !== id) return false
        const attachment = await uploadConversationAttachment(id, file, makeRequestId('attachment'), limits, targetModel)
        if (!mounted.current || epoch !== sessionEpoch.current || botIdRef.current !== targetBotId
          || storedRef.current.conversation_id !== id) return false
        save({ ...storedRef.current, attachments: [...storedRef.current.attachments, attachment], pending: null })
        added = true
      }
      return added
    } catch (failure) {
      if (mounted.current && epoch === sessionEpoch.current && botIdRef.current === targetBotId) {
        setError(failure instanceof Error ? failure.message : String(failure))
      }
      return false
    } finally {
      uploadingRef.current = false
      if (mounted.current) setUploading(false)
    }
  }, [refresh, save])

  const removeAttachment = useCallback((id: string) => {
    const current = storedRef.current
    if (sendingRef.current || uploadingRef.current || (current.pending && !current.editable)) return
    save({ ...current, attachments: current.attachments.filter(item => item.id !== id), pending: null })
  }, [save])

  const send = useCallback(async (regenerateMessageId?: string, reply?: { text: string; messageId: string }) => {
    if (reply && (storedRef.current.pending || storedRef.current.draft.trim() || storedRef.current.replyTo || storedRef.current.attachments.length)) return
    const snapshot = snapshotRef.current
    const latestReply = snapshot?.messages.filter(message => message.role === 'assistant').at(-1)
    if (regenerateMessageId && (latestReply?.id !== regenerateMessageId || storedRef.current.pending
      || storedRef.current.draft.trim() || storedRef.current.replyTo || storedRef.current.attachments.length
      || snapshot?.turns.some(turn => turn.state === 'running') || snapshot?.active_run
      || snapshot?.approvals?.some(approval => approval.state === 'pending'))) return
    const startEpoch = sessionEpoch.current
    const startBotId = botIdRef.current
    if (!optionsRef.current && enabled && !optionsAttempted.current) {
      await loadOptions()
    }
    if (!mounted.current || startEpoch !== sessionEpoch.current || startBotId !== botIdRef.current) return
    if (sendingRef.current || uploadingRef.current || sessionBusyRef.current || !optionsRef.current
      || (!regenerateMessageId && !reply && !storedRef.current.draft.trim() && !storedRef.current.attachments.length && !storedRef.current.pending)) return
    if (snapshotRef.current?.metadata?.archived) { setError('此会话已归档，恢复后可以继续对话。'); return }
    const current = storedRef.current
    const targetModelId = current.pending?.model || current.model
    const selected = optionsRef.current.models.find(item => item.id === targetModelId)
    if (selected?.configured === false) {
      setOpen(true)
      setError('当前模型未配置，请先切换或配置模型连接。')
      return
    }
    if (!current.pending && selected && !selected.image_input
      && current.attachments.some(attachment => attachment.mime_type.startsWith('image/'))) {
      setOpen(true)
      setError('当前模型不支持图片，请切换支持图片的模型或移除图片附件。')
      return
    }
    const epoch = sessionEpoch.current
    const targetBotId = botIdRef.current
    let targetConversationId = current.conversation_id
    let sentStored: StoredConversation | null = null
    sendingRef.current = true
    setSending(true)
    setError('')
    setOpen(true)
    try {
      if (!storedRef.current.conversation_id) await refresh()
      if (!mounted.current || epoch !== sessionEpoch.current || botIdRef.current !== targetBotId) return
      const current = storedRef.current
      if (!current.conversation_id) return
      targetConversationId = current.conversation_id
      const persona = botPersona(readBotProfile(targetBotId))
      const replyId = regenerateMessageId ?? reply?.messageId ?? current.replyTo
      // Regeneration is a new read-only turn; retrying its receipt keeps the same request ID.
      const pending = current.pending ?? { enqueue: true, message_id: makeRequestId('message'), text: regenerateMessageId
        ? '请基于当前对话重新生成上一条回答。仅重新组织回答；如需补充，只查询信息，不重复执行任何动作。' : reply?.text ?? current.draft.trim(),
        ...(replyId ? { reply_to_message_id: replyId } : {}),
        ...(!regenerateMessageId && !reply && current.replyQuote ? { reply_quote: current.replyQuote } : {}),
        ...(persona ? { persona } : {}),
        ...(current.workspaceId ? { workspace_id: current.workspaceId } : {}),
        model: current.model, reasoning: current.reasoning, permission_mode: regenerateMessageId ? 'read_only' as const : current.permissionMode, map_context: mapContext.current,
        attachment_ids: current.attachments.map(item => item.id) }
      sentStored = { ...current, pending, editable: false }
      save(sentStored)
      const turn = await sendConversationMessage(targetConversationId, pending)
      mutationEpoch.current++
      const stillSameSession = mounted.current
        && epoch === sessionEpoch.current
        && botIdRef.current === targetBotId
        && storedRef.current.conversation_id === targetConversationId
      if (!stillSameSession) {
        persistStoredConversation(targetBotId, {
          ...sentStored,
          pending: null,
          draft: '',
          replyTo: '',
          replyQuote: '',
          attachments: [],
        })
        return
      }
      const next = snapshotRef.current?.conversation_id === targetConversationId
        ? snapshotRef.current
        : { conversation_id: targetConversationId, messages: [], turns: [] }
      snapshotRef.current = { ...next, turns: [...next.turns.filter(item => item.turn_id !== turn.turn_id), turn] }
      setSnapshot(snapshotRef.current)
      save({ ...storedRef.current, pending: null, draft: '', replyTo: '', replyQuote: '', attachments: [] })
      if (refreshRef.current) await refreshRef.current
      if (mounted.current && epoch === sessionEpoch.current && botIdRef.current === targetBotId) {
        await refresh()
      }
    } catch (failure) {
      const stillSameSession = mounted.current
        && epoch === sessionEpoch.current
        && botIdRef.current === targetBotId
        && (!targetConversationId || storedRef.current.conversation_id === targetConversationId)
      if (failure instanceof ConversationError && failure.status >= 400 && failure.status < 500) {
        if (stillSameSession) {
          save({ ...storedRef.current, editable: true })
        } else if (sentStored) {
          persistStoredConversation(targetBotId, { ...sentStored, editable: true })
        }
      }
      if (stillSameSession) {
        const base = failure instanceof Error ? failure.message : String(failure)
        setError(`${base}${/[。！？.!?]$/.test(base) ? '' : '。'}可重试或取消。`)
      }
    } finally {
      sendingRef.current = false
      if (mounted.current) setSending(false)
    }
  }, [enabled, loadOptions, refresh, save])

  const cancelTurn = useCallback(async () => {
    const id = storedRef.current.conversation_id
    const current = snapshotRef.current
    const runningTurn = current?.turns.find(turn => turn.state === 'running')
    if (!id || !runningTurn || cancellingRef.current || approvalBusyRef.current) return
    const epoch = sessionEpoch.current
    cancellingRef.current = true
    setCancelling(true)
    setError('')
    try {
      const cancelled = await cancelConversationTurn(id, runningTurn.turn_id)
      mutationEpoch.current++
      if (!mounted.current || epoch !== sessionEpoch.current) return
      const latest = snapshotRef.current
      if (latest && latest.conversation_id === id) {
        const nextTurns = latest.turns.some(turn => turn.turn_id === cancelled.turn_id)
          ? latest.turns.map(turn => turn.turn_id === cancelled.turn_id ? cancelled : turn)
          : [...latest.turns, cancelled]
        const nextApprovals = latest.approvals?.map(approval =>
          approval.turn_id === cancelled.turn_id && approval.state === 'pending'
            ? { ...approval, state: 'cancelled' as const }
            : approval,
        )
        const nextSnapshot: ConversationSnapshot = {
          ...latest,
          turns: nextTurns,
          ...(nextApprovals ? { approvals: nextApprovals } : {}),
          ...(latest.active_run?.run_id && cancelled.run_id && latest.active_run.run_id === cancelled.run_id
            ? { active_run: null }
            : {}),
        }
        snapshotRef.current = nextSnapshot
        setSnapshot(nextSnapshot)
      }
    } catch (failure) {
      if (mounted.current && epoch === sessionEpoch.current) {
        setError(failure instanceof Error ? failure.message : String(failure))
      }
    } finally {
      cancellingRef.current = false
      if (mounted.current) setCancelling(false)
    }
  }, [])

  const cancelForEstop = useCallback(async (triggerRemote = true) => {
    const id = storedRef.current.conversation_id
    const latest = snapshotRef.current
    const epoch = sessionEpoch.current
    const targetBotId = botIdRef.current
    const activeTurns = latest?.turns.filter(turn => turn.state === 'running' || turn.state === 'queued') ?? []
    const pendingApprovals = latest?.approvals?.filter(approval => approval.state === 'pending') ?? []
    if (latest && (activeTurns.length > 0 || pendingApprovals.length > 0 || latest.active_run)) {
      const nextSnapshot: ConversationSnapshot = {
        ...latest,
        turns: latest.turns.map(turn =>
          turn.state === 'running' || turn.state === 'queued'
            ? { ...turn, state: 'cancelled' as const }
            : turn,
        ),
        ...(latest.approvals
          ? {
            approvals: latest.approvals.map(approval =>
              approval.state === 'pending'
                ? { ...approval, state: 'cancelled' as const }
                : approval,
            ),
          }
          : {}),
        active_run: null,
      }
      snapshotRef.current = nextSnapshot
      if (mounted.current) {
        setSnapshot(nextSnapshot)
        setLiveThoughts({})
      }
    } else if (mounted.current) {
      setLiveThoughts({})
    }
    if (storedRef.current.queuedEdit) {
      save({ ...storedRef.current, queuedEdit: null })
    }
    if (!id) return
    if (triggerRemote && activeTurns.length > 0) {
      // Remove queued turns before cancelling the running turn so no queued turn can auto-start.
      const queuedTurns = activeTurns.filter(turn => turn.state === 'queued')
      const runningTurns = activeTurns.filter(turn => turn.state === 'running')
      await Promise.allSettled(queuedTurns.map(turn => editQueuedMessage(id, turn.turn_id, null)))
      await Promise.allSettled(runningTurns.map(turn => cancelConversationTurn(id, turn.turn_id)))
      mutationEpoch.current++
    }
    if (mounted.current && epoch === sessionEpoch.current && botIdRef.current === targetBotId) {
      if (refreshRef.current) await refreshRef.current
      if (mounted.current && epoch === sessionEpoch.current && botIdRef.current === targetBotId) {
        await refresh()
      }
    }
  }, [refresh, save])

  const reconnect = useCallback(async () => {
    await loadOptions()
    if (optionsRef.current) await refresh()
  }, [loadOptions, refresh])

  return { botId, open, setOpen, draft: stored.draft, setDraft, discardPending, replyTo: stored.replyTo, replyQuote: stored.replyQuote, setReplyTo, pending: stored.pending, editable: !stored.pending || Boolean(stored.editable), snapshot,
    sessionListOpen, setSessionListOpen, conversations, archivedView, setArchivedView, sessionsLoading, sessionBusy,
    searchQuery, setSearchQuery, searchResults, searchBusy, searchError, openSearchResult, searchTarget,
    context, includeMapContext: stored.includeMapContext, includeSelection: stored.includeSelection, setIncludeMapContext, setIncludeSelection,
    workspaceId: stored.workspaceId, setWorkspaceId,
    createNewConversation, switchConversation, renameConversation, archiveConversation, forkConversation,
    shareUrl, shareBusy, shareCurrentConversation, revokeShare,
    model: stored.model, reasoning: stored.reasoning, setModel, setReasoning, attachments: stored.attachments,
    permissionMode: stored.permissionMode, setPermissionMode, decideApproval, approvalBusy,
    addAttachments, removeAttachment, uploading, options, optionsLoading, optionsError, optionsUnavailable,
    answerQuestion: (messageId: string, text: string) => send(undefined, { messageId, text }),
    queuedEdit: stored.queuedEdit ?? null, setQueuedEdit, loadHistory, historyLoading,
    changeQueuedMessage, sending, loading, active, cancelTurn, cancelForEstop, cancelling, error: error || refreshError, notice, send, refresh, reconnect, liveThoughts }
}
