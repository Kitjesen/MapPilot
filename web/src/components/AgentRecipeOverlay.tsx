import { memo, useState } from 'react'
import {
  AlertTriangle,
  Check,
  ChevronDown,
  Crosshair,
  LoaderCircle,
  Play,
  ShieldCheck,
  Square,
  X,
} from 'lucide-react'
import { text, type Locale } from '../i18n'
import type { AgentRecipe, AgentRecipeStep } from '../services/agentRecipe.ts'
import styles from './AgentRecipeOverlay.module.css'

export interface AgentRecipeOverlayProps {
  recipe: AgentRecipe
  locale: Locale
  approvalBusyId?: string | null
  cancelling?: boolean
  sessionBusy?: boolean
  motionBlocked?: boolean
  canExecutePlan?: boolean
  onApprove: (approvalId: string, approved: boolean) => void
  onFocusPoint?: (x: number, y: number, z: number) => void
  onCancelTurn?: () => void
  onExecutePlan?: (recipe: AgentRecipe) => void
  onDismiss: () => void
}

const MOTION_APPROVAL_TOOLS = new Set([
  'start_navigation',
  'navigate_to',
  'navigate_to_object',
  'navigate_to_deg',
  'find_object',
  'resume_navigation',
  'set_navigation_speed',
  'start_inspection_route',
  'follow_person',
  'switch_runtime_mode',
])

function formatDuration(ms: number | undefined, locale: Locale): string {
  if (ms === undefined || !Number.isFinite(ms) || ms <= 0) return ''
  if (ms < 1000) return `${Math.round(ms)}ms`
  return `${(ms / 1000).toFixed(1)}${locale === 'zh' ? 's' : 's'}`
}

function statusBadgeLabel(recipe: AgentRecipe, locale: Locale): string {
  if (recipe.state === 'awaiting') return text(locale, 'Confirm', '待确认')
  if (recipe.state === 'running') return text(locale, 'Running', '执行中')
  if (recipe.state === 'draft') return text(locale, 'Plan', '方案')
  if (recipe.state === 'failed') return text(locale, 'Stopped', '未完成')
  if (recipe.state === 'cancelled') return text(locale, 'Cancelled', '已取消')
  return text(locale, 'Done', '已完成')
}

function StepNode({ step }: { step: AgentRecipeStep }) {
  if (step.state === 'done') {
    return (
      <span className={styles.node} data-state="done" aria-hidden="true">
        <Check size={13} strokeWidth={2.5} />
      </span>
    )
  }
  if (step.state === 'running') {
    return (
      <span className={styles.node} data-state="running" aria-hidden="true">
        <LoaderCircle size={13} className={styles.spin} />
      </span>
    )
  }
  if (step.state === 'awaiting') {
    return (
      <span className={styles.node} data-state="awaiting" aria-hidden="true">
        <ShieldCheck size={13} strokeWidth={2.2} />
      </span>
    )
  }
  if (step.state === 'failed' || step.state === 'denied') {
    return (
      <span className={styles.node} data-state="failed" aria-hidden="true">
        <AlertTriangle size={12} strokeWidth={2.2} />
      </span>
    )
  }
  return (
    <span className={styles.node} data-state={step.state} aria-hidden="true">
      {step.index}
    </span>
  )
}

export const AgentRecipeOverlay = memo(function AgentRecipeOverlay({
  recipe,
  locale,
  approvalBusyId = null,
  cancelling = false,
  sessionBusy = false,
  motionBlocked = false,
  canExecutePlan = true,
  onApprove,
  onFocusPoint,
  onCancelTurn,
  onExecutePlan,
  onDismiss,
}: AgentRecipeOverlayProps) {
  const [collapsedTurnId, setCollapsedTurnId] = useState<string | null>(null)
  const hasPendingApprovals = recipe.pendingApprovalsCount > 0
  if (hasPendingApprovals && collapsedTurnId === recipe.turnId) {
    setCollapsedTurnId(null)
  }
  const collapsed = !hasPendingApprovals && collapsedTurnId === recipe.turnId

  const active = recipe.state === 'running' || recipe.state === 'awaiting'
  const progressText = recipe.isDraftPlan
    ? text(locale, `${recipe.steps.length} steps`, `${recipe.steps.length} 步`)
    : `${recipe.completedCount}/${recipe.steps.length}`

  return (
    <aside
      className={styles.overlay}
      data-recipe-state={recipe.state}
      aria-label={text(locale, 'Task steps', '任务步骤流')}
      onPointerDown={event => event.stopPropagation()}
    >
      <header className={styles.headerCard}>
        <span className={styles.statusDot} data-state={recipe.state} aria-hidden="true" />
        <div className={styles.headerText}>
          <strong className={styles.title} title={recipe.instruction || recipe.title}>
            {recipe.title}
          </strong>
          <span className={styles.metaRow}>
            <span className={styles.stateLabel} data-state={recipe.state}>
              {statusBadgeLabel(recipe, locale)}
            </span>
            <span className={styles.progressCount}>{progressText}</span>
          </span>
        </div>
        <div className={styles.headerActions}>
          {active && onCancelTurn && (
            <button
              type="button"
              className={styles.stopPill}
              disabled={cancelling || Boolean(approvalBusyId)}
              aria-label={text(locale, 'Stop task', '停止当前流程')}
              onClick={onCancelTurn}
            >
              <Square size={10} fill="currentColor" aria-hidden="true" />
              <span>{text(locale, 'Stop', '停止')}</span>
            </button>
          )}
          {!hasPendingApprovals && (
            <button
              type="button"
              className={styles.iconBtn}
              aria-expanded={!collapsed}
              aria-label={collapsed ? text(locale, 'Expand steps', '展开步骤') : text(locale, 'Collapse steps', '收起步骤')}
              onClick={() => setCollapsedTurnId(prev => (prev === recipe.turnId ? null : recipe.turnId))}
            >
              <ChevronDown size={14} className={collapsed ? styles.chevronCollapsed : undefined} aria-hidden="true" />
            </button>
          )}
          {!active && (
            <button
              type="button"
              className={styles.iconBtn}
              aria-label={text(locale, 'Dismiss steps', '关闭步骤流')}
              onClick={onDismiss}
            >
              <X size={14} aria-hidden="true" />
            </button>
          )}
        </div>
      </header>

      {!collapsed && (
        <ol className={styles.stepList} aria-label={text(locale, 'Execution steps', '执行步骤')}>
          {recipe.steps.map((step, idx) => {
            const isLast = idx === recipe.steps.length - 1
            const duration = formatDuration(step.durationMs, locale)
            const awaitingApproval = step.state === 'awaiting' && step.approval?.state === 'pending'
              ? step.approval
              : null
            const busy = Boolean(approvalBusyId) || cancelling || sessionBusy
            const approveDisabled = busy || Boolean(motionBlocked && awaitingApproval && MOTION_APPROVAL_TOOLS.has(awaitingApproval.tool_name))

            return (
              <li
                key={step.id}
                className={styles.stepItem}
                data-state={step.state}
                data-last={isLast || undefined}
              >
                <div className={styles.railCol}>
                  <StepNode step={step} />
                  {!isLast && <span className={styles.railLine} data-done={step.state === 'done' || undefined} aria-hidden="true" />}
                </div>

                <div className={styles.stepCard} data-state={step.state}>
                  <div className={styles.stepTop}>
                    <strong className={styles.stepTitle}>{step.title}</strong>
                    <div className={styles.stepTopRight}>
                      {duration && <span className={styles.duration}>{duration}</span>}
                      {step.point && onFocusPoint && (
                        <button
                          type="button"
                          className={styles.locateBtn}
                          title={text(locale, 'Focus on map', '在地图定位')}
                          aria-label={text(locale, `Focus step ${step.index}`, `定位第 ${step.index} 步`)}
                          onClick={() => onFocusPoint(step.point!.x, step.point!.y, step.point!.z ?? 0)}
                        >
                          <Crosshair size={13} aria-hidden="true" />
                        </button>
                      )}
                    </div>
                  </div>

                  {step.summary && (
                    <p className={styles.stepSummary}>{step.summary}</p>
                  )}

                  {awaitingApproval && (
                    <div className={styles.gateActions} role="group" aria-label={text(locale, 'Step confirmation', '人工确认')}>
                      <button
                        type="button"
                        className={styles.approveBtn}
                        disabled={approveDisabled}
                        aria-busy={Boolean(awaitingApproval && approvalBusyId === awaitingApproval.approval_id)}
                        onClick={() => onApprove(awaitingApproval.approval_id, true)}
                      >
                        <Check size={13} strokeWidth={2.4} aria-hidden="true" />
                        <span>{text(locale, 'Allow', '允许执行')}</span>
                      </button>
                      <button
                        type="button"
                        className={styles.rejectBtn}
                        disabled={busy}
                        onClick={() => onApprove(awaitingApproval.approval_id, false)}
                      >
                        <span>{text(locale, 'Reject', '拒绝')}</span>
                      </button>
                      {step.point && onFocusPoint && (
                        <button
                          type="button"
                          className={styles.focusLink}
                          onClick={() => onFocusPoint(step.point!.x, step.point!.y, step.point!.z ?? 0)}
                        >
                          {text(locale, 'Locate', '查看位置')}
                        </button>
                      )}
                    </div>
                  )}
                </div>
              </li>
            )
          })}
        </ol>
      )}

      {!collapsed && recipe.isDraftPlan && onExecutePlan && (
        <div className={styles.planFooter} style={!canExecutePlan ? { alignItems: 'center', gap: 8 } : undefined}>
          {!canExecutePlan && (
            <span className={styles.metaRow} role="status">
              {text(locale, 'Wait or clear draft', '需空闲且清空草稿')}
            </span>
          )}
          <button
            type="button"
            className={styles.executePlanBtn}
            disabled={!canExecutePlan}
            title={!canExecutePlan ? text(locale, 'Wait for idle and clear draft', '需空闲且清空草稿') : undefined}
            onClick={() => onExecutePlan(recipe)}
          >
            <Play size={13} fill="currentColor" aria-hidden="true" />
            <span>{text(locale, 'Run plan', '按方案执行')}</span>
          </button>
        </div>
      )}
    </aside>
  )
})
