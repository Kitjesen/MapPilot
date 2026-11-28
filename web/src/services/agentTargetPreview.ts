import type { ConversationSnapshot } from './agentConversation.ts'

export interface AgentGoalPreview {
  key: string
  x: number
  y: number
  z?: number
  yaw?: number
  label: string
  pendingApproval: boolean
}

const NAV_TARGET_TOOLS = new Set(['start_navigation', 'navigate_to'])

function finiteNumber(value: unknown): number | undefined {
  return typeof value === 'number' && Number.isFinite(value) ? value : undefined
}

function parseTargetArgs(args: Record<string, unknown> | undefined): { x: number; y: number; z?: number; yaw?: number } | null {
  if (!args) return null
  const x = finiteNumber(args.x)
  const y = finiteNumber(args.y)
  if (x === undefined || y === undefined) return null
  return { x, y, z: finiteNumber(args.z), yaw: finiteNumber(args.yaw) }
}

/** Extract the latest pending or running Bot navigation target for 3D scene preview. */
export function extractAgentGoalPreview(snapshot: ConversationSnapshot | null | undefined): AgentGoalPreview | null {
  if (!snapshot) return null
  const pendingApproval = [...(snapshot.approvals ?? [])]
    .reverse()
    .find(item => item.state === 'pending' && NAV_TARGET_TOOLS.has(item.tool_name))
  if (pendingApproval) {
    const coords = parseTargetArgs(pendingApproval.arguments)
    if (coords) {
      return {
        key: `approval:${pendingApproval.approval_id}`,
        ...coords,
        label: 'Bot 待确认目标',
        pendingApproval: true,
      }
    }
  }
  const activeTurnIds = new Set(snapshot.turns.filter(turn => turn.state === 'running').map(turn => turn.turn_id))
  if (activeTurnIds.size === 0) return null
  for (let i = snapshot.messages.length - 1; i >= 0; i -= 1) {
    const message = snapshot.messages[i]
    if (message.role !== 'tool' || !activeTurnIds.has(message.turn_id)) continue
    try {
      const parsed = JSON.parse(message.text) as Record<string, unknown>
      const toolName = typeof parsed.tool === 'string' ? parsed.tool : message.kind ?? ''
      if (!NAV_TARGET_TOOLS.has(toolName)) continue
      const args = (parsed.arguments && typeof parsed.arguments === 'object'
        ? parsed.arguments : parsed) as Record<string, unknown>
      const coords = parseTargetArgs(args)
      if (coords) {
        return {
          key: `tool:${message.id}`,
          ...coords,
          label: 'Bot 导航目标',
          pendingApproval: false,
        }
      }
    } catch {
      /* Ignore plain-text tool outputs. */
    }
  }
  return null
}
