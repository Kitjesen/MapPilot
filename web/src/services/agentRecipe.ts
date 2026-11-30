import { text, type Locale } from '../i18n.ts'
import type {
  ConversationApproval,
  ConversationMessage,
  ConversationPlan,
  ConversationSnapshot,
  ConversationTurn,
} from './agentConversation.ts'

export type RecipeStepState =
  | 'done'
  | 'running'
  | 'awaiting'
  | 'pending'
  | 'denied'
  | 'failed'
  | 'cancelled'

export interface RecipeSpatialPoint {
  x: number
  y: number
  z?: number
  yaw?: number
  label?: string
}

export interface AgentRecipeStep {
  id: string
  index: number
  title: string
  state: RecipeStepState
  summary: string
  toolName?: string
  durationMs?: number
  point?: RecipeSpatialPoint
  approval?: ConversationApproval
}

export interface AgentRecipeSpatialMarker extends RecipeSpatialPoint {
  stepIndex: number
  state: RecipeStepState
  title: string
}

export interface AgentRecipe {
  id: string
  turnId: string
  title: string
  instruction: string
  state: 'draft' | 'running' | 'awaiting' | 'completed' | 'failed' | 'cancelled'
  isDraftPlan: boolean
  planMessageId?: string
  steps: AgentRecipeStep[]
  completedCount: number
  pendingApprovalsCount: number
  spatialPoints: AgentRecipeSpatialMarker[]
  planSummary?: string
}

const TOOL_TITLES: Record<string, [string, string]> = {
  get_runtime_mode: ['Check mode', '读取运行模式'],
  switch_runtime_mode: ['Switch mode', '切换运行模式'],
  list_saved_maps: ['List maps', '查看地图库'],
  inspect_saved_map: ['Inspect map', '读取地图信息'],
  view_saved_map: ['Show map', '展示地图'],
  preview_navigation: ['Preview route', '路径可行性预演'],
  start_navigation: ['Navigate to target', '导航前往目标'],
  navigate_to: ['Navigate to target', '导航前往目标'],
  navigate_to_object: ['Go to object', '前往目标物体'],
  navigate_to_deg: ['Turn to heading', '调整朝向'],
  get_navigation_status: ['Check progress', '检查导航进度'],
  pause_navigation: ['Pause nav', '暂停导航'],
  resume_navigation: ['Resume nav', '恢复导航'],
  cancel_navigation: ['Cancel nav', '取消导航'],
  set_navigation_speed: ['Set speed', '调整巡航速度'],
  list_inspection_routes: ['List routes', '读取巡检路线'],
  find_inspection_points: ['Find points', '查找巡检点'],
  start_inspection_route: ['Run route', '执行巡检路线'],
  get_inspection_status: ['Check route', '检查巡检进度'],
  save_inspection_point: ['Save point', '保存巡检点'],
  set_navigation_region: ['Update region', '更新导航区域'],
  capture_camera: ['Capture camera', '获取现场画面'],
  view_live_camera: ['Live camera', '查看实时画面'],
  view_robot_card: ['Robot status', '查看运行状态'],
  get_robot_capabilities: ['Check devices', '读取设备能力'],
  read_robot_sensor: ['Read sensor', '读取传感器'],
  inspect_lidar: ['Check scan', '检测周围环境'],
  inspect_navigation: ['Check nav', '诊断导航状态'],
  follow_person: ['Follow person', '跟随目标人员'],
  find_object: ['Find object', '查找目标物体'],
  detect_object: ['Detect object', '识别目标物体'],
  save_map_copy: ['Save map copy', '另存地图副本'],
  preview_map_edits: ['Preview edits', '预演地图编辑'],
  run_python: ['Run analysis', '运行数据分析'],
  start_imu_recording: ['Start recording', '开始数据记录'],
  stop_imu_recording: ['Stop recording', '停止数据记录'],
  web_search: ['Web search', '联网查询'],
  web_extract: ['Read page', '读取参考内容'],
  get_agent_status: ['Check task', '读取任务状态'],
  cancel_agent_task: ['Cancel task', '取消当前任务'],
}

const MODE_LABELS: Record<string, [string, string]> = {
  teleop: ['Teleop', '纯遥控'],
  teleop_avoid: ['Avoid teleop', '避障遥控'],
  map: ['Mapping', '建图'],
  nav: ['Navigation', '导航'],
  explore: ['Explore', '探索'],
}

const INTERNAL_TOOLS = new Set([
  'context_compaction',
  'codex_event',
  'get_model_connections',
  'read_assistant_memory',
  'read_robot_memory',
  'read_bot_memory',
  'skills_list',
  'skill_view',
])

const READ_ONLY_PLAN_TOOLS = new Set([
  'get_runtime_mode',
  'list_saved_maps',
  'inspect_saved_map',
  'view_saved_map',
  'preview_navigation',
  'get_navigation_status',
  'list_inspection_routes',
  'find_inspection_points',
  'get_inspection_status',
  'capture_camera',
  'view_live_camera',
  'view_robot_card',
  'get_robot_capabilities',
  'read_robot_sensor',
  'inspect_lidar',
  'inspect_navigation',
  'detect_object',
  'preview_map_edits',
  'web_search',
  'web_extract',
  'get_agent_status',
  'list_imu_records',
  'read_imu_record',
  'query_memory',
  'search_conversation_history',
  'read_conversation_turn',
  'list_mcp_connections',
  'list_mcp_resources',
  'read_mcp_resource',
  'list_mcp_prompts',
  'get_mcp_prompt',
])

function finiteNumber(value: unknown): number | undefined {
  return typeof value === 'number' && Number.isFinite(value) ? value : undefined
}

function asRecord(value: unknown): Record<string, unknown> {
  if (value && typeof value === 'object' && !Array.isArray(value)) {
    return value as Record<string, unknown>
  }
  return {}
}

function parseJsonObject(raw: string): Record<string, unknown> {
  if (!raw || raw[0] !== '{') return {}
  try {
    return asRecord(JSON.parse(raw))
  } catch {
    return {}
  }
}

function formatCoord(value: number): string {
  return Number(value.toFixed(2)).toString()
}

function shortMap(raw: unknown): string {
  if (typeof raw !== 'string') return ''
  const trimmed = raw.trim()
  if (!trimmed) return ''
  const parts = trimmed.split('_')
  return parts[0] || trimmed
}

function toolTitle(toolName: string, locale: Locale, fallbackDisplay?: string): string {
  const known = TOOL_TITLES[toolName]
  if (known) return text(locale, known[0], known[1])
  if (fallbackDisplay && fallbackDisplay.trim()) return fallbackDisplay.trim()
  return text(locale, 'Execute action', '执行动作')
}

function extractPointFromObject(obj: Record<string, unknown>): RecipeSpatialPoint | null {
  const directX = finiteNumber(obj.x)
  const directY = finiteNumber(obj.y)
  if (directX !== undefined && directY !== undefined) {
    return {
      x: directX,
      y: directY,
      z: finiteNumber(obj.z),
      yaw: finiteNumber(obj.yaw),
      label: typeof obj.name === 'string' && obj.name.trim()
        ? obj.name.trim()
        : typeof obj.label === 'string' && obj.label.trim()
          ? obj.label.trim()
          : undefined,
    }
  }
  for (const nestedKey of ['planned_goal', 'target', 'goal', 'point', 'request']) {
    const nested = asRecord(obj[nestedKey])
    const nx = finiteNumber(nested.x)
    const ny = finiteNumber(nested.y)
    if (nx !== undefined && ny !== undefined) {
      return {
        x: nx,
        y: ny,
        z: finiteNumber(nested.z),
        yaw: finiteNumber(nested.yaw),
        label: typeof nested.name === 'string' && nested.name.trim() ? nested.name.trim() : undefined,
      }
    }
  }
  return null
}

function pathDistanceM(path: unknown): number | null {
  if (!Array.isArray(path) || path.length < 2) return null
  let total = 0
  let prev: [number, number] | null = null
  for (const item of path) {
    let x: number | undefined
    let y: number | undefined
    if (Array.isArray(item) && item.length >= 2) {
      x = finiteNumber(item[0])
      y = finiteNumber(item[1])
    } else if (item && typeof item === 'object') {
      const rec = item as Record<string, unknown>
      x = finiteNumber(rec.x)
      y = finiteNumber(rec.y)
    }
    if (x === undefined || y === undefined) continue
    if (prev) total += Math.hypot(x - prev[0], y - prev[1])
    prev = [x, y]
  }
  return total > 0 ? total : null
}

function summarizeStep(
  toolName: string,
  args: Record<string, unknown>,
  result: Record<string, unknown>,
  state: RecipeStepState,
  point: RecipeSpatialPoint | null,
  locale: Locale,
): string {
  if (state === 'denied') return text(locale, 'Rejected by operator', '已拒绝执行')
  if (state === 'cancelled') return text(locale, 'Cancelled', '已取消')

  const coordText = point ? `X ${formatCoord(point.x)} · Y ${formatCoord(point.y)}` : ''

  if (state === 'awaiting') {
    if (toolName === 'switch_runtime_mode') {
      const modeKey = String(args.mode ?? '')
      const modeLabel = MODE_LABELS[modeKey] ? text(locale, MODE_LABELS[modeKey][0], MODE_LABELS[modeKey][1]) : modeKey
      return modeLabel
        ? text(locale, `Target: ${modeLabel}`, `目标：${modeLabel}`)
        : text(locale, 'Waiting for confirmation', '待确认')
    }
    if (coordText) return text(locale, `${coordText} · Confirm`, `${coordText} · 待确认`)
    if (typeof args.route_id === 'string' && args.route_id.trim()) {
      return text(locale, `Route ${args.route_id.trim()}`, `路线 ${args.route_id.trim()}`)
    }
    return text(locale, 'Waiting for confirmation', '等待确认')
  }

  if (state === 'running') {
    return coordText || text(locale, 'Running…', '执行中…')
  }

  if (state === 'failed') {
    const err = typeof result.error === 'string' ? result.error : typeof result.reason === 'string' ? result.reason : ''
    if (err.includes('approval_denied')) return text(locale, 'Rejected', '已拒绝')
    if (err.includes('obstacle') || err.includes('collision')) return text(locale, 'Path blocked', '目标存在障碍')
    return text(locale, 'Did not complete', '未完成')
  }

  if (toolName === 'get_runtime_mode') {
    const modeKey = String(result.mode ?? '')
    const modeLabel = MODE_LABELS[modeKey] ? text(locale, MODE_LABELS[modeKey][0], MODE_LABELS[modeKey][1]) : modeKey
    const map = shortMap(result.active_map)
    if (modeLabel && map) return `${modeLabel} · ${map}`
    if (modeLabel) return modeLabel
  }

  if (toolName === 'switch_runtime_mode') {
    const modeKey = String(result.mode ?? args.mode ?? '')
    const modeLabel = MODE_LABELS[modeKey] ? text(locale, MODE_LABELS[modeKey][0], MODE_LABELS[modeKey][1]) : modeKey
    if (modeLabel) return text(locale, `Switched to ${modeLabel}`, `已切至${modeLabel}`)
  }

  if (toolName === 'list_saved_maps') {
    const maps = Array.isArray(result.maps) ? result.maps : []
    const active = shortMap(result.active)
    if (maps.length > 0) {
      return active
        ? text(locale, `${maps.length} maps · ${active}`, `可用 ${maps.length} 张 · ${active}`)
        : text(locale, `${maps.length} maps available`, `可用地图 ${maps.length} 张`)
    }
  }

  if (toolName === 'preview_navigation') {
    const preview = asRecord(result.preview)
    const feasible = preview.feasible ?? result.feasible
    const dist = finiteNumber(preview.path_length_m)
      ?? finiteNumber(result.path_length_m)
      ?? pathDistanceM(preview.path ?? result.path)
    if (feasible === true) {
      return dist !== null
        ? text(locale, `Feasible · ${dist.toFixed(1)} m`, `路径可行 · ${dist.toFixed(1)} m`)
        : text(locale, 'Route feasible', '路径可行')
    }
    if (feasible === false) {
      return text(locale, 'Target unreachable', '目标不可达')
    }
  }

  if (toolName === 'start_navigation' || toolName === 'navigate_to') {
    if (result.accepted === true || result.ok === true) {
      return coordText
        ? text(locale, `Dispatched · ${coordText}`, `已出发 · ${coordText}`)
        : text(locale, 'Navigation started', '导航已启动')
    }
  }

  if (toolName === 'start_inspection_route') {
    if (result.accepted === true || result.ok === true) {
      return text(locale, 'Route started', '路线已启动')
    }
  }

  if (toolName === 'list_inspection_routes') {
    const routes = Array.isArray(result.routes) ? result.routes : []
    return text(locale, `${routes.length} routes`, `共 ${routes.length} 条路线`)
  }

  if (toolName === 'find_inspection_points') {
    const items = Array.isArray(result.locations) ? result.locations : Array.isArray(result.points) ? result.points : []
    return text(locale, `${items.length} matches`, `匹配 ${items.length} 个点位`)
  }

  if (toolName === 'capture_camera' || toolName === 'view_live_camera') {
    return text(locale, 'Frame ready', '画面已就绪')
  }

  if (coordText) return coordText
  return text(locale, 'Done', '已完成')
}

function mapToolState(
  message: ConversationMessage,
  result: Record<string, unknown>,
  turnRunning: boolean,
  approval?: ConversationApproval,
): RecipeStepState {
  if (approval?.state === 'pending') return 'awaiting'
  if (approval?.state === 'denied') return 'denied'
  if (approval?.state === 'cancelled') return 'cancelled'
  const activity = message.metadata?.activity_state
  const status = message.metadata?.status
  const exitCode = finiteNumber(result.exit_code)
  const resultFailed = Boolean(result.error)
    || result.success === false
    || result.ok === false
    || result.accepted === false
    || (exitCode !== undefined && exitCode !== 0)
  if (activity === 'cancelled' || status === 'cancelled') return 'cancelled'
  if (activity === 'failed' || status === 'failed' || resultFailed) return 'failed'
  if (activity === 'awaiting') return 'awaiting'
  if (activity === 'running' || activity === 'started' || status === 'running' || message.kind === 'tool_start') {
    return turnRunning ? 'running' : 'done'
  }
  return 'done'
}

function dedupeSpatialPoints(steps: AgentRecipeStep[]): AgentRecipeSpatialMarker[] {
  const markers: AgentRecipeSpatialMarker[] = []
  for (const step of steps) {
    if (!step.point) continue
    const existingIdx = markers.findIndex(
      m => Math.hypot(m.x - step.point!.x, m.y - step.point!.y) < 0.08,
    )
    const nextMarker: AgentRecipeSpatialMarker = {
      ...step.point,
      stepIndex: step.index,
      state: step.state,
      title: step.point.label || step.title,
    }
    if (existingIdx >= 0) {
      markers[existingIdx] = nextMarker
    } else {
      markers.push(nextMarker)
    }
  }
  return markers
}

function deriveRecipeTitle(
  steps: AgentRecipeStep[],
  instruction: string,
  locale: Locale,
): string {
  const names = new Set(steps.map(s => s.toolName ?? ''))
  if (names.has('start_inspection_route') || names.has('list_inspection_routes')) {
    return text(locale, 'Inspection flow', '巡检任务')
  }
  if (names.has('start_navigation') || names.has('navigate_to') || names.has('navigate_to_object') || names.has('preview_navigation')) {
    return text(locale, 'Navigation task', '导航任务')
  }
  if (names.has('switch_runtime_mode')) {
    return text(locale, 'Mode switch', '模式切换')
  }
  if (names.has('save_map_copy') || names.has('set_navigation_region') || names.has('save_inspection_point')) {
    return text(locale, 'Map update', '地图配置')
  }
  const clean = instruction.replace(/\s+/g, ' ').trim()
  if (clean && clean.length <= 14 && !/[a-z]+_[a-z]+/i.test(clean)) {
    return clean
  }
  return text(locale, 'Task steps', '执行步骤')
}

function buildPlanRecipe(
  turn: ConversationTurn,
  instruction: string,
  plan: ConversationPlan,
  planMessageId: string,
  locale: Locale,
): AgentRecipe {
  const steps: AgentRecipeStep[] = plan.steps.map((step, idx) => ({
    id: `plan-${turn.turn_id}-${idx}`,
    index: idx + 1,
    title: step.title.trim(),
    state: 'pending',
    summary: step.detail?.trim() ? step.detail.trim().slice(0, 72) : text(locale, 'Ready to run', '待执行'),
  }))
  return {
    id: `recipe-plan-${turn.turn_id}`,
    turnId: turn.turn_id,
    title: plan.title.trim() || instruction.slice(0, 28),
    instruction,
    state: 'draft',
    isDraftPlan: true,
    planMessageId,
    steps,
    completedCount: 0,
    pendingApprovalsCount: 0,
    spatialPoints: [],
    planSummary: plan.summary?.trim(),
  }
}

/**
 * Derive a Flowith-style spatial execution Recipe from the active or latest
 * conversation turn. Returns null for plain conversational Q&A turns.
 */
export function extractAgentRecipe(
  snapshot: ConversationSnapshot | null | undefined,
  locale: Locale = 'zh',
): AgentRecipe | null {
  if (!snapshot || !snapshot.turns.length) return null

  const approvalsAll = snapshot.approvals ?? []
  const pendingApprovalTurnId = [...approvalsAll].reverse().find(a => a.state === 'pending')?.turn_id
  const targetTurn = (pendingApprovalTurnId
    ? snapshot.turns.find(t => t.turn_id === pendingApprovalTurnId)
    : undefined)
    ?? [...snapshot.turns].reverse().find(t => t.state === 'running')
    ?? snapshot.turns[snapshot.turns.length - 1]

  if (!targetTurn) return null

  const turnMessages = snapshot.messages.filter(m => m.turn_id === targetTurn.turn_id)
  const userMsg = turnMessages.find(m => m.role === 'user')
  const instruction = (userMsg?.text || targetTurn.text || '').trim()

  // Check for an explicit read-only ConversationPlan draft first.
  const planMessage = [...turnMessages]
    .reverse()
    .find(m => m.role === 'assistant' && m.metadata?.plan)
  const turnApprovals = approvalsAll.filter(a => a.turn_id === targetTurn.turn_id)

  const rawToolMessages = turnMessages.filter(m => {
    if (m.role !== 'tool') return false
    const kind = m.kind ?? ''
    if (INTERNAL_TOOLS.has(kind)) return false
    return true
  })

  // Collapse legacy tool_start pairs if the next message is the completed result for the same tool.
  const toolMessages = rawToolMessages.filter((msg, idx) => {
    if (msg.kind !== 'tool_start') return true
    const parsed = parseJsonObject(msg.text)
    const next = rawToolMessages[idx + 1]
    return !(next && typeof parsed.tool === 'string' && next.kind === parsed.tool)
  })

  const hasMutatingTool = toolMessages.some(msg => {
    const parsed = parseJsonObject(msg.text)
    const toolName = msg.kind === 'tool_start' && typeof parsed.tool === 'string'
      ? parsed.tool
      : msg.kind || ''
    return !READ_ONLY_PLAN_TOOLS.has(toolName)
  })

  if (planMessage?.metadata?.plan && turnApprovals.length === 0 && !hasMutatingTool) {
    return buildPlanRecipe(targetTurn, instruction, planMessage.metadata.plan, planMessage.id, locale)
  }

  if (toolMessages.length === 0 && turnApprovals.length === 0) {
    return null
  }

  const turnRunning = targetTurn.state === 'running'
  const matchedApprovalIds = new Set<string>()
  const steps: AgentRecipeStep[] = []

  for (const msg of toolMessages) {
    const result = parseJsonObject(msg.text)
    const toolName = msg.kind === 'tool_start' && typeof result.tool === 'string'
      ? result.tool
      : msg.kind || 'tool'
    const args = asRecord(msg.metadata?.arguments)
    const toolCallId = msg.metadata?.tool_call_id
    const approvalCallIdOf = (item: ConversationApproval) => {
      const raw = (item as ConversationApproval & { tool_call_id?: unknown }).tool_call_id
      return typeof raw === 'string' && raw.length > 0 ? raw : undefined
    }
    const msgIdx = toolMessages.indexOf(msg)
    const msgTerminal = msg.kind !== 'tool_start'
      && msg.metadata?.status !== 'running'
      && msg.metadata?.activity_state !== 'running'
      && msg.metadata?.activity_state !== 'awaiting'
      && (Boolean(result.error)
        || result.success === false
        || result.ok === false
        || result.accepted === false
        || msg.metadata?.status === 'failed'
        || msg.metadata?.status === 'completed')

    const approval = (toolCallId
      ? turnApprovals.find(item => {
        if (matchedApprovalIds.has(item.approval_id)) return false
        const approvalCallId = approvalCallIdOf(item)
        return approvalCallId === toolCallId || item.approval_id.includes(toolCallId)
      })
      : undefined)
      ?? turnApprovals.find(item => {
        if (matchedApprovalIds.has(item.approval_id)) return false
        if (item.tool_name !== toolName) return false
        const approvalCallId = approvalCallIdOf(item)
        if (approvalCallId) {
          if (toolCallId && approvalCallId !== toolCallId) return false
          if (!toolCallId && toolMessages.some(other => other !== msg && other.metadata?.tool_call_id === approvalCallId)) {
            return false
          }
        } else if (item.state === 'pending' && msgTerminal) {
          const hasLaterLiveCall = toolMessages.slice(msgIdx + 1).some(other => {
            const otherResult = parseJsonObject(other.text)
            const otherName = other.kind === 'tool_start' && typeof otherResult.tool === 'string'
              ? otherResult.tool
              : other.kind || 'tool'
            return otherName === toolName && (
              other.kind === 'tool_start'
              || other.metadata?.status === 'running'
              || other.metadata?.activity_state === 'running'
              || other.metadata?.activity_state === 'awaiting'
            )
          })
          if (hasLaterLiveCall) return false
        }
        return true
      })
    if (approval) matchedApprovalIds.add(approval.approval_id)

    const mergedArgs = approval ? { ...args, ...approval.arguments } : args
    const point = extractPointFromObject(mergedArgs) ?? extractPointFromObject(result)
    const state = mapToolState(msg, result, turnRunning, approval)
    const title = toolTitle(toolName, locale, msg.metadata?.display_name)
    const summary = summarizeStep(toolName, mergedArgs, result, state, point, locale)

    steps.push({
      id: msg.id,
      index: steps.length + 1,
      title,
      state,
      summary,
      toolName,
      durationMs: finiteNumber(msg.metadata?.duration_ms),
      point: point ?? undefined,
      approval,
    })
  }

  // Append any approvals that do not yet have a corresponding tool message.
  for (const approval of turnApprovals) {
    if (matchedApprovalIds.has(approval.approval_id)) continue
    const point = extractPointFromObject(approval.arguments)
    const state: RecipeStepState = approval.state === 'pending'
      ? 'awaiting'
      : approval.state === 'approved'
        ? (turnRunning ? 'running' : 'done')
        : approval.state === 'denied'
          ? 'denied'
          : 'cancelled'
    const title = toolTitle(approval.tool_name, locale)
    const summary = summarizeStep(approval.tool_name, approval.arguments, {}, state, point, locale)
    steps.push({
      id: `approval-${approval.approval_id}`,
      index: steps.length + 1,
      title,
      state,
      summary,
      toolName: approval.tool_name,
      point: point ?? undefined,
      approval,
    })
  }

  // Keep single read-only lookups quietly inside chat; only surface the
  // canvas Recipe stream for multi-step workflows or approval-gated actions.
  if (steps.length < 2 && turnApprovals.length === 0) {
    return null
  }

  const pendingApprovalsCount = steps.filter(s => s.state === 'awaiting').length
  const completedCount = steps.filter(s => s.state === 'done').length
  const hasFailed = steps.some(s => s.state === 'failed' || s.state === 'denied')
  const recipeState: AgentRecipe['state'] = pendingApprovalsCount > 0
    ? 'awaiting'
    : turnRunning
      ? 'running'
      : targetTurn.state === 'cancelled' || targetTurn.state === 'interrupted'
        ? 'cancelled'
        : targetTurn.state === 'failed' || hasFailed
          ? 'failed'
          : 'completed'

  const shortTitle = deriveRecipeTitle(steps, instruction, locale)

  return {
    id: `recipe-${targetTurn.turn_id}`,
    turnId: targetTurn.turn_id,
    title: shortTitle,
    instruction,
    state: recipeState,
    isDraftPlan: false,
    steps,
    completedCount,
    pendingApprovalsCount,
    spatialPoints: dedupeSpatialPoints(steps),
  }
}
