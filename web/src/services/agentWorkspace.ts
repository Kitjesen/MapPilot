import { dashboardFetch } from './observationMode.ts'

export interface AgentWorkspaceCheckpoint {
  checkpoint_id: string
  label: string
  message?: string | null
  commit: string
  created_at: number
  committed_changes?: boolean
}

export interface AgentWorkspace {
  workspace_id: string
  name: string
  branch: string
  base_revision: string
  created_at: number
  owner_conversation_id?: string | null
  path?: string
  path_exists?: boolean
  checkpoint_count: number
  checkpoints?: AgentWorkspaceCheckpoint[]
}

export interface AgentWorkspaceListResult {
  available: boolean
  workspaces: AgentWorkspace[]
}

export interface AgentWorkspaceCreateInput {
  name: string
  branch?: string
  base_revision?: string
  conversation_id?: string
}

export interface AgentWorkspaceDeleteResult {
  workspace_id: string
  deleted: boolean
}

export interface AgentWorkspaceRestoreResult {
  workspace_id: string
  checkpoint_id: string
  restored: boolean
  commit: string
  untracked_files_removed: boolean
}

export class AgentWorkspaceError extends Error {
  readonly status: number
  readonly reason: string
  constructor(message: string, status: number, reason: string) {
    super(message)
    this.status = status
    this.reason = reason
  }
}

const WORKSPACES_PATH = '/api/v1/agent/workspaces'

const REASON_LABELS: Record<string, string> = {
  workspace_dirty: '存在未提交修改',
  workspace_not_found: '工作区不存在',
  checkpoint_not_found: '检查点不存在',
  workspace_branch_exists: '分支名已存在',
  invalid_branch: '分支名无效',
  worktree_create_failed: '创建失败',
  worktree_remove_failed: '存在未提交修改',
  main_worktree_protected: '默认仓库不可删',
}

function isAgentWorkspaceCheckpoint(value: unknown): value is AgentWorkspaceCheckpoint {
  if (!value || typeof value !== 'object') return false
  const item = value as AgentWorkspaceCheckpoint
  return typeof item.checkpoint_id === 'string' && Boolean(item.checkpoint_id)
    && typeof item.label === 'string'
    && typeof item.commit === 'string' && Boolean(item.commit)
    && Number.isFinite(item.created_at)
    && (item.message == null || typeof item.message === 'string')
    && (item.committed_changes == null || typeof item.committed_changes === 'boolean')
}

function isAgentWorkspace(value: unknown): value is AgentWorkspace {
  if (!value || typeof value !== 'object') return false
  const item = value as AgentWorkspace
  return typeof item.workspace_id === 'string' && Boolean(item.workspace_id)
    && typeof item.name === 'string' && Boolean(item.name)
    && typeof item.branch === 'string' && Boolean(item.branch)
    && typeof item.base_revision === 'string'
    && Number.isFinite(item.created_at)
    && Number.isInteger(item.checkpoint_count) && item.checkpoint_count >= 0
    && (item.owner_conversation_id == null || typeof item.owner_conversation_id === 'string')
    && (item.path == null || typeof item.path === 'string')
    && (item.path_exists == null || typeof item.path_exists === 'boolean')
    && (item.checkpoints == null || (Array.isArray(item.checkpoints) && item.checkpoints.every(isAgentWorkspaceCheckpoint)))
}

async function request(url: string, method = 'GET', body?: object): Promise<Record<string, unknown>> {
  const response = await dashboardFetch(url, {
    method,
    headers: body ? { 'Content-Type': 'application/json' } : undefined,
    body: body ? JSON.stringify(body) : undefined,
    signal: AbortSignal.timeout(20_000),
  })
  const data = await response.json().catch(() => null)
  if (!response.ok) {
    const rawReason = data?.detail?.reason ?? data?.reason ?? data?.error
    const reason = typeof rawReason === 'string' && rawReason ? rawReason : `http_${response.status}`
    throw new AgentWorkspaceError(REASON_LABELS[reason] ?? '操作失败', response.status, reason)
  }
  if (!data || typeof data !== 'object') {
    throw new AgentWorkspaceError('返回数据无效', response.status, 'invalid_payload')
  }
  return data as Record<string, unknown>
}

export async function listAgentWorkspaces(): Promise<AgentWorkspaceListResult> {
  try {
    const response = await dashboardFetch(WORKSPACES_PATH, {
      method: 'GET',
      signal: AbortSignal.timeout(15_000),
    })
    if (response.status === 503 || response.status === 404 || !response.ok) {
      return { available: false, workspaces: [] }
    }
    const data = await response.json().catch(() => null)
    if (!data || typeof data !== 'object' || !Array.isArray((data as { workspaces?: unknown }).workspaces)) {
      return { available: false, workspaces: [] }
    }
    const workspaces = (data as { workspaces: unknown[] }).workspaces.filter(isAgentWorkspace)
    return { available: true, workspaces }
  } catch {
    return { available: false, workspaces: [] }
  }
}

export async function createAgentWorkspace(input: AgentWorkspaceCreateInput): Promise<AgentWorkspace> {
  const name = input.name.trim()
  if (!name) throw new AgentWorkspaceError('请输入名称', 400, 'invalid_name')
  const payload: Record<string, string> = { name }
  const branch = input.branch?.trim()
  const baseRevision = input.base_revision?.trim()
  const conversationId = input.conversation_id?.trim()
  if (branch) payload.branch = branch
  if (baseRevision) payload.base_revision = baseRevision
  if (conversationId) payload.conversation_id = conversationId
  const data = await request(WORKSPACES_PATH, 'POST', payload)
  if (!isAgentWorkspace(data)) throw new AgentWorkspaceError('创建结果无效', 500, 'invalid_payload')
  return data
}

export async function deleteAgentWorkspace(workspaceId: string, force = false): Promise<AgentWorkspaceDeleteResult> {
  const query = force ? '?force=true' : ''
  const data = await request(`${WORKSPACES_PATH}/${encodeURIComponent(workspaceId)}${query}`, 'DELETE')
  if (data.workspace_id !== workspaceId || data.deleted !== true) {
    throw new AgentWorkspaceError('删除未确认', 500, 'invalid_payload')
  }
  return { workspace_id: workspaceId, deleted: true }
}

export async function listAgentCheckpoints(workspaceId: string): Promise<AgentWorkspaceCheckpoint[]> {
  const data = await request(`${WORKSPACES_PATH}/${encodeURIComponent(workspaceId)}/checkpoints`, 'GET')
  if (!Array.isArray(data.checkpoints) || !data.checkpoints.every(isAgentWorkspaceCheckpoint)) {
    throw new AgentWorkspaceError('检查点列表无效', 500, 'invalid_payload')
  }
  return data.checkpoints
}

export async function createAgentCheckpoint(
  workspaceId: string,
  label: string,
  message?: string,
): Promise<AgentWorkspaceCheckpoint> {
  const trimmedLabel = label.trim()
  if (!trimmedLabel) throw new AgentWorkspaceError('请输入名称', 400, 'invalid_label')
  const payload: Record<string, string> = { label: trimmedLabel }
  const trimmedMessage = message?.trim()
  if (trimmedMessage) payload.message = trimmedMessage
  const data = await request(`${WORKSPACES_PATH}/${encodeURIComponent(workspaceId)}/checkpoints`, 'POST', payload)
  if (!isAgentWorkspaceCheckpoint(data)) throw new AgentWorkspaceError('保存未确认', 500, 'invalid_payload')
  return data
}

export async function restoreAgentCheckpoint(
  workspaceId: string,
  checkpointId: string,
  force = false,
): Promise<AgentWorkspaceRestoreResult> {
  const query = force ? '?force=true' : ''
  const data = await request(
    `${WORKSPACES_PATH}/${encodeURIComponent(workspaceId)}/checkpoints/${encodeURIComponent(checkpointId)}/restore${query}`,
    'POST',
  )
  if (data.workspace_id !== workspaceId || data.checkpoint_id !== checkpointId || data.restored !== true
    || typeof data.commit !== 'string' || typeof data.untracked_files_removed !== 'boolean') {
    throw new AgentWorkspaceError('恢复未确认', 500, 'invalid_payload')
  }
  return data as unknown as AgentWorkspaceRestoreResult
}
