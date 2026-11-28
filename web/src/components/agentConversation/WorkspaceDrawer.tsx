import { useEffect, useState } from 'react'
import { BookmarkPlus, FolderGit2, GitBranch, Plus, RotateCcw, RotateCw, Trash2, X } from 'lucide-react'
import { ModalShell } from '../Modal'
import {
  AgentWorkspaceError,
  createAgentCheckpoint,
  createAgentWorkspace,
  deleteAgentWorkspace,
  listAgentCheckpoints,
  listAgentWorkspaces,
  restoreAgentCheckpoint,
  type AgentWorkspace,
  type AgentWorkspaceCheckpoint,
} from '../../services/agentWorkspace.ts'
import styles from './WorkspaceDrawer.module.css'

export interface WorkspaceDrawerProps {
  workspaces: AgentWorkspace[]
  activeWorkspaceId: string
  conversationId?: string
  disabled?: boolean
  onSelect: (workspaceId: string) => void
  onWorkspacesChange: (workspaces: AgentWorkspace[]) => void
  onUnavailable?: () => void
  onClose: () => void
}

function errorReason(error: unknown): string {
  if (error instanceof AgentWorkspaceError) return error.reason
  if (error && typeof error === 'object' && 'reason' in error && typeof error.reason === 'string') return error.reason
  return ''
}

function errorMessage(error: unknown): string {
  if (error instanceof Error && error.message) return error.message
  return '操作失败'
}

function formatTime(timestamp: number): string {
  const date = new Date(timestamp * 1000)
  return date.toLocaleTimeString('zh-CN', { hour: '2-digit', minute: '2-digit', hour12: false })
}

export function WorkspaceDrawer({
  workspaces,
  activeWorkspaceId,
  conversationId,
  disabled = false,
  onSelect,
  onWorkspacesChange,
  onUnavailable,
  onClose,
}: WorkspaceDrawerProps) {
  const [focusedId, setFocusedId] = useState(() => activeWorkspaceId || workspaces[0]?.workspace_id || '')
  const [checkpoints, setCheckpoints] = useState<AgentWorkspaceCheckpoint[]>(() => {
    const initial = workspaces.find(item => item.workspace_id === (activeWorkspaceId || workspaces[0]?.workspace_id))
    return initial?.checkpoints ?? []
  })
  const [checkpointsLoading, setCheckpointsLoading] = useState(false)
  const [createName, setCreateName] = useState('')
  const [createBranch, setCreateBranch] = useState('')
  const [checkpointLabel, setCheckpointLabel] = useState('')
  const [busy, setBusy] = useState(false)
  const [status, setStatus] = useState('')
  const [error, setError] = useState('')
  const [dirtyRestore, setDirtyRestore] = useState<{ workspaceId: string; checkpointId: string } | null>(null)
  const [dirtyDelete, setDirtyDelete] = useState<string | null>(null)

  const focusedWorkspace = workspaces.find(item => item.workspace_id === focusedId)
    ?? workspaces.find(item => item.workspace_id === activeWorkspaceId)
    ?? workspaces[0]
  const currentFocusedId = focusedWorkspace?.workspace_id ?? ''

  useEffect(() => {
    if (!currentFocusedId) {
      setCheckpoints([])
      setCheckpointsLoading(false)
      return
    }
    let active = true
    setCheckpointsLoading(true)
    listAgentCheckpoints(currentFocusedId)
      .then(items => {
        if (!active) return
        setCheckpoints(items)
        setCheckpointsLoading(false)
      })
      .catch(reason => {
        if (!active) return
        setCheckpointsLoading(false)
        setError(errorMessage(reason))
      })
    return () => { active = false }
  }, [currentFocusedId])

  async function refreshAll() {
    if (busy) return
    setBusy(true)
    setError('')
    setStatus('')
    setDirtyRestore(null)
    setDirtyDelete(null)
    try {
      const result = await listAgentWorkspaces()
      if (!result.available) {
        onUnavailable?.()
        return
      }
      onWorkspacesChange(result.workspaces)
      const targetId = result.workspaces.find(item => item.workspace_id === currentFocusedId)?.workspace_id
        ?? result.workspaces.find(item => item.workspace_id === activeWorkspaceId)?.workspace_id
        ?? result.workspaces[0]?.workspace_id
        ?? ''
      setFocusedId(targetId)
      if (targetId) setCheckpoints(await listAgentCheckpoints(targetId))
      else setCheckpoints([])
    } catch (reason) {
      setError(errorMessage(reason))
    } finally {
      setBusy(false)
    }
  }

  async function handleCreateWorkspace(event: React.FormEvent) {
    event.preventDefault()
    if (busy || !createName.trim()) return
    setBusy(true)
    setError('')
    setStatus('')
    setDirtyDelete(null)
    setDirtyRestore(null)
    try {
      const created = await createAgentWorkspace({
        name: createName.trim(),
        branch: createBranch.trim() || undefined,
        conversation_id: conversationId,
      })
      onWorkspacesChange([...workspaces, created])
      if (!disabled) onSelect(created.workspace_id)
      setFocusedId(created.workspace_id)
      setCheckpoints(created.checkpoints ?? [])
      setCreateName('')
      setCreateBranch('')
      setStatus('已创建')
    } catch (reason) {
      setError(errorMessage(reason))
    } finally {
      setBusy(false)
    }
  }

  async function handleDeleteWorkspace(workspaceId: string, force: boolean) {
    if (busy) return
    setBusy(true)
    setError('')
    setStatus('')
    setDirtyRestore(null)
    try {
      await deleteAgentWorkspace(workspaceId, force)
      const next = workspaces.filter(item => item.workspace_id !== workspaceId)
      onWorkspacesChange(next)
      if (workspaceId === activeWorkspaceId) onSelect('')
      if (workspaceId === currentFocusedId) {
        setFocusedId(next[0]?.workspace_id ?? '')
        setCheckpoints([])
      }
      setDirtyDelete(null)
      setStatus('已删除')
    } catch (reason) {
      const code = errorReason(reason)
      if (!force && (code === 'worktree_remove_failed' || code === 'workspace_dirty')) {
        setDirtyDelete(workspaceId)
      } else {
        setDirtyDelete(null)
        setError(errorMessage(reason))
      }
    } finally {
      setBusy(false)
    }
  }

  async function handleCreateCheckpoint(event: React.FormEvent) {
    event.preventDefault()
    if (busy || !currentFocusedId || !checkpointLabel.trim()) return
    setBusy(true)
    setError('')
    setStatus('')
    setDirtyRestore(null)
    try {
      const created = await createAgentCheckpoint(currentFocusedId, checkpointLabel.trim())
      const nextCheckpoints = [...checkpoints, created]
      setCheckpoints(nextCheckpoints)
      onWorkspacesChange(workspaces.map(item => item.workspace_id === currentFocusedId
        ? { ...item, checkpoint_count: nextCheckpoints.length, checkpoints: nextCheckpoints }
        : item))
      setCheckpointLabel('')
      setStatus('已保存')
    } catch (reason) {
      setError(errorMessage(reason))
    } finally {
      setBusy(false)
    }
  }

  async function handleRestoreCheckpoint(workspaceId: string, checkpointId: string, force: boolean) {
    if (busy) return
    setBusy(true)
    setError('')
    setStatus('')
    setDirtyDelete(null)
    try {
      await restoreAgentCheckpoint(workspaceId, checkpointId, force)
      setDirtyRestore(null)
      setStatus('已恢复')
    } catch (reason) {
      if (!force && errorReason(reason) === 'workspace_dirty') {
        setDirtyRestore({ workspaceId, checkpointId })
      } else {
        setDirtyRestore(null)
        setError(errorMessage(reason))
      }
    } finally {
      setBusy(false)
    }
  }

  const orderedCheckpoints = [...checkpoints].reverse()

  return (
    <ModalShell
      open
      title="工作区"
      onClose={onClose}
      className={styles.dialog}
      headerAction={
        <div className={styles.headerActions}>
          <button type="button" className={styles.iconBtn} disabled={busy} aria-label="刷新" title="刷新"
            onClick={() => { void refreshAll() }}>
            <RotateCw size={15} aria-hidden="true" />
          </button>
          <button type="button" data-modal-cancel className={styles.iconBtn} disabled={busy} aria-label="关闭"
            onClick={onClose}>
            <X size={17} aria-hidden="true" />
          </button>
        </div>
      }
    >
      <section className={styles.section} aria-label="工作区列表">
        <div className={styles.list}>
          <div className={styles.row} data-workspace-id="" data-active={!activeWorkspaceId}>
            <div className={styles.rowMain}>
              <div className={styles.rowTitle}>
                <FolderGit2 size={14} aria-hidden="true" />
                <span>默认仓库</span>
              </div>
            </div>
            <div className={styles.rowActions}>
              <button type="button" className={!activeWorkspaceId ? styles.primaryBtn : styles.actionBtn}
                disabled={disabled || busy || !activeWorkspaceId}
                onClick={() => onSelect('')}>
                {!activeWorkspaceId ? '当前' : '切换'}
              </button>
            </div>
          </div>

          {workspaces.map(workspace => {
            const isActive = workspace.workspace_id === activeWorkspaceId
            const isFocused = workspace.workspace_id === currentFocusedId
            return (
              <div key={workspace.workspace_id} className={styles.row}
                data-workspace-id={workspace.workspace_id} data-active={isActive} data-focused={isFocused}>
                <button type="button" className={styles.rowMain} onClick={() => {
                  setFocusedId(workspace.workspace_id)
                  setDirtyRestore(null)
                  setError('')
                }}>
                  <div className={styles.rowTitle}>
                    <FolderGit2 size={14} aria-hidden="true" />
                    <span>{workspace.name}</span>
                    {workspace.checkpoint_count > 0 && <span className={styles.badge}>{workspace.checkpoint_count} 检查点</span>}
                  </div>
                  <div className={styles.rowMeta}>
                    <GitBranch size={11} aria-hidden="true" />
                    <code>{workspace.branch}</code>
                  </div>
                </button>
                <div className={styles.rowActions}>
                  <button type="button" className={isActive ? styles.primaryBtn : styles.actionBtn}
                    disabled={disabled || busy || isActive}
                    onClick={() => { onSelect(workspace.workspace_id); setFocusedId(workspace.workspace_id) }}>
                    {isActive ? '当前' : '切换'}
                  </button>
                  <button type="button" className={styles.dangerBtn} disabled={busy}
                    aria-label={`删除 ${workspace.name}`}
                    onClick={() => { void handleDeleteWorkspace(workspace.workspace_id, false) }}>
                    <Trash2 size={13} aria-hidden="true" />
                    <span>删除</span>
                  </button>
                </div>
              </div>
            )
          })}
        </div>

        {dirtyDelete && (
          <div className={styles.confirmBar} role="alert" data-dirty-delete={dirtyDelete}>
            <span>存在未提交修改</span>
            <button type="button" className={styles.actionBtn} disabled={busy}
              onClick={() => setDirtyDelete(null)}>取消</button>
            <button type="button" className={styles.dangerBtn} disabled={busy}
              onClick={() => { void handleDeleteWorkspace(dirtyDelete, true) }}>强制删除</button>
          </div>
        )}
      </section>

      <section className={styles.section} aria-label="新建工作区">
        <div className={styles.sectionHead}>
          <strong>新建工作区</strong>
        </div>
        <form className={styles.form} onSubmit={event => { void handleCreateWorkspace(event) }}>
          <div className={styles.createFields}>
            <input type="text" name="workspace-name" className={styles.input} value={createName} maxLength={80}
              aria-label="工作区名称" placeholder="工作区名称" disabled={busy}
              onChange={event => setCreateName(event.target.value)} />
            <input type="text" name="workspace-branch" className={styles.input} value={createBranch} maxLength={160}
              aria-label="分支名" placeholder="分支名" disabled={busy}
              onChange={event => setCreateBranch(event.target.value)} />
          </div>
          <div className={styles.createActions}>
            <button type="submit" className={styles.primaryBtn} disabled={busy || !createName.trim()}>
              <Plus size={13} aria-hidden="true" />
              <span>新建工作区</span>
            </button>
          </div>
        </form>
      </section>

      {focusedWorkspace && (
        <section className={styles.section} aria-label="检查点">
          <div className={styles.sectionHead}>
            <strong>检查点</strong>
            <span className={styles.badge}>{focusedWorkspace.name}</span>
          </div>

          <form className={styles.inlineForm} onSubmit={event => { void handleCreateCheckpoint(event) }}>
            <input type="text" name="checkpoint-label" className={styles.input} value={checkpointLabel} maxLength={120}
              aria-label="检查点名称" placeholder="检查点名称" disabled={busy}
              onChange={event => setCheckpointLabel(event.target.value)} />
            <button type="submit" className={styles.actionBtn} disabled={busy || !checkpointLabel.trim()}>
              <BookmarkPlus size={13} aria-hidden="true" />
              <span>保存检查点</span>
            </button>
          </form>

          {dirtyRestore && dirtyRestore.workspaceId === focusedWorkspace.workspace_id && (
            <div className={styles.confirmBar} role="alert" data-dirty-restore={dirtyRestore.checkpointId}>
              <span>存在未提交修改</span>
              <button type="button" className={styles.actionBtn} disabled={busy}
                onClick={() => setDirtyRestore(null)}>取消</button>
              <button type="button" className={styles.dangerBtn} disabled={busy}
                onClick={() => { void handleRestoreCheckpoint(dirtyRestore.workspaceId, dirtyRestore.checkpointId, true) }}>
                强制恢复
              </button>
            </div>
          )}

          {checkpointsLoading ? (
            <p className={styles.empty}>读取中…</p>
          ) : orderedCheckpoints.length === 0 ? (
            <p className={styles.empty}>暂无检查点</p>
          ) : (
            <div className={styles.list}>
              {orderedCheckpoints.map(checkpoint => (
                <div key={checkpoint.checkpoint_id} className={styles.row} data-checkpoint-id={checkpoint.checkpoint_id}>
                  <div className={styles.rowMain}>
                    <div className={styles.rowTitle}>
                      <span>{checkpoint.label}</span>
                    </div>
                    <div className={styles.rowMeta}>
                      <code>{checkpoint.commit.slice(0, 7)}</code>
                      <span>{formatTime(checkpoint.created_at)}</span>
                    </div>
                  </div>
                  <div className={styles.rowActions}>
                    <button type="button" className={styles.actionBtn} disabled={busy}
                      onClick={() => { void handleRestoreCheckpoint(focusedWorkspace.workspace_id, checkpoint.checkpoint_id, false) }}>
                      <RotateCcw size={13} aria-hidden="true" />
                      <span>恢复</span>
                    </button>
                  </div>
                </div>
              ))}
            </div>
          )}
        </section>
      )}

      {status && <p className={styles.status} role="status">{status}</p>}
      {error && <p className={styles.error} role="alert">{error}</p>}
    </ModalShell>
  )
}
