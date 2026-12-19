import { memo, useEffect } from 'react'
import { ChevronDown, Navigation, RefreshCw, Route, Target, X } from 'lucide-react'
import type { ExplorationStatusResponse, PlanPreviewResponse } from '../../types'
import type { GoalMarkerStatus } from '../scene3d/goalMarker.ts'
import { GOAL_RADIUS_OPTIONS, GOAL_SPEED_OPTIONS, GOAL_SPEED_PRESETS } from './sceneFormat.ts'
import styles from '../SceneView.module.css'

export interface GoalConfirmCardProps {
  pendingGoal: { x: number; y: number; z?: number }
  plannedGoal: { x: number; y: number; z: number; offset: number } | null
  pendingGoalPreview: PlanPreviewResponse | null
  pendingGoalStatus: GoalMarkerStatus
  robotZ: number
  robotFloorLabel?: string | null
  floorLabel?: string | null
  showGoalZ?: boolean
  selectedGoalDistance: number | null
  previewDistance: number | null
  previewCurrent: boolean
  previewDisabledReason: string
  goalPreviewPending: boolean
  goalPreviewError: string | null
  goalPreviewMessage: string | null
  goalSendPending: boolean
  goalHeadingEditing: boolean
  goalYaw: number | undefined
  goalMaxSpeed: number | null
  goalAcceptanceRadius: number
  canSendGoal: boolean
  goalDisabledReason: string
  hasGoal: boolean
  isExplorationSession: boolean
  directedExplorationBusy: boolean
  explorationStatusLoading: boolean
  explorationStatus: ExplorationStatusResponse | null
  motionStartAllowed: boolean
  motionStartBlockedReason: string
  onFocusGoal: () => void
  onDismiss: () => void
  onConfirm: () => void
  onRetry: () => void
  onGoalChange: (next: { x: number; y: number; z?: number }) => void
  onGoalHeightError: (message: string) => void
  onInvalidatePreview: () => void
  onHeadingChange: (yaw: number | undefined) => void
  onHeadingEditingChange: (editing: boolean) => void
  onMaxSpeedChange: (speed: number | null) => void
  onAcceptanceRadiusChange: (radius: number) => void
  onResetDefaults: () => void
  onDirectedExploration: () => void
}

export const GoalConfirmCard = memo(function GoalConfirmCard(props: GoalConfirmCardProps) {
  const {
    pendingGoal, plannedGoal, pendingGoalPreview, pendingGoalStatus, robotZ, robotFloorLabel = null, floorLabel = null, showGoalZ = false,
    selectedGoalDistance, previewDistance, previewCurrent, previewDisabledReason,
    goalPreviewPending, goalPreviewError, goalPreviewMessage, goalSendPending,
    goalHeadingEditing, goalYaw, goalMaxSpeed, goalAcceptanceRadius, canSendGoal,
    goalDisabledReason, hasGoal, isExplorationSession, directedExplorationBusy,
    explorationStatusLoading, motionStartAllowed, motionStartBlockedReason,
    onFocusGoal, onDismiss, onConfirm, onRetry, onGoalChange, onGoalHeightError,
    onInvalidatePreview, onHeadingChange, onHeadingEditingChange, onMaxSpeedChange,
    onAcceptanceRadiusChange, onResetDefaults, onDirectedExploration,
  } = props

  const canConfirm = !goalSendPending && !goalHeadingEditing && !goalPreviewPending
    && previewCurrent && Boolean(plannedGoal) && canSendGoal

  // Keyboard shortcuts: Enter confirms ready target, Escape dismisses target.
  useEffect(() => {
    const handleKeyDown = (event: KeyboardEvent) => {
      if (event.defaultPrevented || goalSendPending || document.fullscreenElement) return
      if (directedExplorationBusy) return
      if (document.querySelector('dialog[open]:not([data-non-blocking]), [role="dialog"][aria-modal="true"]')) return
      const target = event.target as HTMLElement | null
      if (target?.closest('input, select, textarea, [contenteditable="true"]')) return
      if (event.key === 'Escape') {
        event.preventDefault()
        if (goalHeadingEditing) onHeadingEditingChange(false)
        else onDismiss()
      } else if (
        event.key === 'Enter'
        && !event.repeat
        && !event.shiftKey
        && !event.ctrlKey
        && !event.metaKey
        && !event.altKey
        && canConfirm
        && !target?.closest('button, a, summary, [role="button"], [role="menuitem"]')
      ) {
        event.preventDefault()
        onConfirm()
      }
    }
    window.addEventListener('keydown', handleKeyDown)
    return () => window.removeEventListener('keydown', handleKeyDown)
  }, [canConfirm, directedExplorationBusy, goalHeadingEditing, goalSendPending, onConfirm, onDismiss, onHeadingEditingChange])

  return (
    <section
      className={`${styles.goalConfirmPanel} ${styles.singleGoalPanel}`}
      data-state={pendingGoalStatus}
      aria-label="导航目标"
      onPointerDown={event => event.stopPropagation()}
    >
      <div className={styles.goalConfirmHeader}>
        <button type="button" className={`${styles.goalConfirmLabel} ${styles.goalFocusButton}`}
          aria-label="查看所选目标" title="将视角移到所选目标" onClick={onFocusGoal}>
          <Target size={15} className={styles.goalFocusIcon} aria-hidden="true" />
          <span>{isExplorationSession ? '探索引导' : '新目标'}</span>
        </button>
        {selectedGoalDistance !== null && (
          <div className={styles.goalMetrics}>
            <div>
              <span>{previewDistance !== null ? '路程' : '直线距离'}</span>
              <strong>{selectedGoalDistance.toFixed(1)}<small>m</small></strong>
            </div>
          </div>
        )}
        <button type="button" className={styles.goalDismissBtn} aria-label="清除目标"
          disabled={goalSendPending} onClick={onDismiss}><X size={16} aria-hidden="true" /></button>
        <button type="button" className={styles.goalCoordRow} title="将视角移到所选目标" onClick={onFocusGoal}>
          <span className={styles.goalCoordChip}>
            {floorLabel && robotFloorLabel && robotFloorLabel !== floorLabel
              ? `${robotFloorLabel} → ${floorLabel} · `
              : floorLabel ? `${floorLabel} · ` : ''}
            X {pendingGoal.x.toFixed(2)} · Y {pendingGoal.y.toFixed(2)}
            {typeof pendingGoal.z === 'number' && (showGoalZ || Math.abs(pendingGoal.z - robotZ) > 0.15 || pendingGoalStatus === 'error')
              ? ` · Z ${pendingGoal.z.toFixed(2)}${Math.abs(pendingGoal.z - robotZ) >= 0.4 ? ` (Δ${pendingGoal.z - robotZ >= 0 ? '+' : ''}${(pendingGoal.z - robotZ).toFixed(1)}m)` : ''}`
              : ''}
          </span>
        </button>
      </div>

      {!isExplorationSession && plannedGoal && plannedGoal.offset >= 0.001 && (
        <p className={styles.goalOffsetNotice} role="status">规划终点偏移 {(plannedGoal.offset * 100).toFixed(1)} cm</p>
      )}

      {!isExplorationSession && (
      <div className={styles.goalSpeedPresets} role="group" aria-label="行驶风格">
        {GOAL_SPEED_PRESETS.map(preset => {
          const active = preset.speed === null
            ? goalMaxSpeed === null
            : goalMaxSpeed !== null && Math.abs(goalMaxSpeed - preset.speed) < 0.01
          return (
            <button
              key={preset.id}
              type="button"
              className={styles.goalSpeedPresetBtn}
              aria-pressed={active}
              disabled={goalSendPending}
              onClick={() => {
                if (active) return
                onInvalidatePreview()
                onMaxSpeedChange(preset.speed)
              }}
            >
              {preset.label}
            </button>
          )
        })}
      </div>
      )}

      {!isExplorationSession && goalHeadingEditing && (
        <div className={styles.goalHeadingBar} role="group" aria-label="朝向设置操作">
          <button type="button" className={styles.goalHeadingActionBtn} disabled={goalSendPending}
            onClick={() => onHeadingEditingChange(false)}>退出设朝向</button>
          <button type="button" className={styles.goalHeadingActionBtn} disabled={goalSendPending}
            onClick={() => { onHeadingChange(undefined); onHeadingEditingChange(false) }}>不限朝向</button>
        </div>
      )}

      {!isExplorationSession && (
      <div className={styles.goalFooter}>
        <span className={styles.goalPlanSummary} role="status" aria-live="polite" aria-atomic="true"
          data-state={pendingGoalStatus}>
          {goalHeadingEditing ? '点击或拖动地图设朝向'
            : goalSendPending ? '正在提交导航…'
              : goalPreviewPending ? '正在规划路线…'
                : goalPreviewMessage || (previewCurrent ? goalDisabledReason || '路线已就绪' : '')
                  || (pendingGoalPreview?.feasible && !previewCurrent ? '起点已变化，正在更新路线…' : '')
                  || '准备规划路线…'}
        </span>

        <details className={styles.goalSettings} name="lingtu-menu"
          onKeyDown={event => {
            if (event.key === 'Escape' && event.currentTarget.open) {
              event.preventDefault()
              event.currentTarget.open = false
              event.currentTarget.querySelector('summary')?.focus()
              event.stopPropagation()
            }
          }}>
          <summary>
            <span>详情</span>
            <ChevronDown className={styles.goalSettingsChevron} size={14} aria-hidden="true" />
          </summary>
          <div className={styles.goalSettingsBody}>
            <dl className={styles.goalEndpoints} aria-label="目标位置对照">
              <div><dt>点击目标</dt><dd>{pendingGoal.x.toFixed(2)}, {pendingGoal.y.toFixed(2)}, {pendingGoal.z?.toFixed(2) ?? '—'} m</dd></div>
              <div data-kind="planned"><dt>规划终点</dt><dd>{plannedGoal ? `${plannedGoal.x.toFixed(2)}, ${plannedGoal.y.toFixed(2)}, ${plannedGoal.z.toFixed(2)} m` : '等待预览'}</dd></div>
              <div><dt>端点偏移</dt><dd>{plannedGoal ? plannedGoal.offset < 0.001 ? '重合' : `${(plannedGoal.offset * 100).toFixed(1)} cm` : '—'}<span> · 到达范围 {goalAcceptanceRadius.toFixed(2)} m</span></dd></div>
            </dl>
            {goalPreviewMessage && <p className={styles.goalPreviewReason}>{goalPreviewMessage}</p>}
            <div className={styles.goalHeadingRow}>
              <label>终点朝向<input key={goalYaw} type="number" step="1" aria-label="到达朝向（度）"
                defaultValue={goalYaw === undefined ? '' : (goalYaw * 180 / Math.PI).toFixed(1)} placeholder="不限" disabled={goalSendPending}
                onKeyDown={event => { if (event.key === 'Enter') event.currentTarget.blur() }}
                onBlur={event => {
                  const degrees = event.currentTarget.valueAsNumber
                  if (!event.currentTarget.value.trim()) { onHeadingChange(undefined); onHeadingEditingChange(false); return }
                  if (!Number.isFinite(degrees)) { event.currentTarget.value = goalYaw === undefined ? '' : (goalYaw * 180 / Math.PI).toFixed(1); return }
                  onHeadingChange(Math.atan2(Math.sin(degrees * Math.PI / 180), Math.cos(degrees * Math.PI / 180)))
                  onHeadingEditingChange(false)
                }} /><span>°</span></label>
              <button type="button" aria-pressed={goalHeadingEditing} disabled={goalSendPending || typeof pendingGoal.z !== 'number'}
                onClick={event => {
                  const details = event?.currentTarget?.closest?.('details')
                  if (details) details.open = false
                  onInvalidatePreview()
                  onHeadingEditingChange(true)
                }}>
                <Navigation size={15} />图上设置</button>
              <button type="button" disabled={goalSendPending}
                onClick={() => { onHeadingChange(undefined); onHeadingEditingChange(false) }}>不限朝向</button>
            </div>
            <div className={styles.goalControlGroup}>
              {(['x', 'y'] as const).map(axis => (
                <label className={styles.goalControl} key={axis}>
                  <span>位置 {axis.toUpperCase()}</span>
                  <input key={`${axis}:${pendingGoal[axis]}`} type="number" step="0.1" className={styles.goalSelect}
                    defaultValue={pendingGoal[axis].toFixed(2)} disabled={goalSendPending}
                    aria-label={`目标 ${axis.toUpperCase()}（米）`}
                    onKeyDown={event => { if (event.key === 'Enter') event.currentTarget.blur() }}
                    onBlur={event => {
                      const value = event.currentTarget.valueAsNumber
                      if (!Number.isFinite(value)) { event.currentTarget.value = pendingGoal[axis].toFixed(2); return }
                      if (value === pendingGoal[axis]) return
                      onInvalidatePreview()
                      onGoalChange({ ...pendingGoal, [axis]: value })
                    }} />
                </label>
              ))}
              <label className={styles.goalControl}>
                <span>速度上限</span>
                <select className={styles.goalSelect} value={goalMaxSpeed ?? ''} disabled={goalSendPending}
                  onChange={event => { onInvalidatePreview(); onMaxSpeedChange(event.target.value === '' ? null : Number(event.target.value)) }}>
                  <option value="">默认</option>
                  {GOAL_SPEED_OPTIONS.map(speed => <option key={speed} value={speed}>{speed} m/s</option>)}
                </select>
              </label>
              <label className={styles.goalControl}>
                <span>到达范围</span>
                <select className={styles.goalSelect} value={goalAcceptanceRadius} disabled={goalSendPending}
                  onChange={event => { onInvalidatePreview(); onAcceptanceRadiusChange(Number(event.target.value)) }}>
                  {GOAL_RADIUS_OPTIONS.map(radius => <option key={radius} value={radius}>{radius.toFixed(2)} m</option>)}
                </select>
              </label>
              <label className={styles.goalControl}>
                <span>机身高度</span>
                <input key={`z:${pendingGoal.x}:${pendingGoal.y}`} className={styles.goalSelect} type="number" step="0.05"
                  defaultValue={typeof pendingGoal.z === 'number' ? pendingGoal.z.toFixed(2) : ''}
                  disabled={goalSendPending} aria-label="目标高度（米）" placeholder="目标高度"
                  onKeyDown={event => { if (event.key === 'Enter') event.currentTarget.blur() }}
                  onBlur={event => {
                    if (typeof pendingGoal.z === 'number' && Number.isFinite(pendingGoal.z)) {
                      event.currentTarget.value = pendingGoal.z.toFixed(2)
                    }
                  }}
                  onChange={event => {
                    if (!event.target.value.trim()) {
                      onInvalidatePreview()
                      onGoalChange({ ...pendingGoal, z: undefined })
                      onGoalHeightError('请输入目标高度')
                      return
                    }
                    const z = Number(event.target.value)
                    if (!Number.isFinite(z)) return
                    onInvalidatePreview()
                    onGoalChange({ ...pendingGoal, z })
                  }} />
              </label>
            </div>
            <div className={styles.goalSettingsFooter}>
              <button type="button" disabled={goalSendPending} onClick={onResetDefaults}>恢复默认</button>
            </div>
          </div>
        </details>

        {goalPreviewError && !goalPreviewPending && !goalSendPending ? (
          <button className={styles.goalRetryBtn} type="button"
            disabled={!!previewDisabledReason || typeof pendingGoal.z !== 'number' || goalHeadingEditing}
            title={previewDisabledReason || (typeof pendingGoal.z !== 'number' ? '请输入目标高度' : '重新预览路线')}
            onClick={onRetry}>
            <RefreshCw size={14} aria-hidden="true" />重试
          </button>
        ) : (
          <button
            className={styles.goalConfirmBtn}
            onClick={onConfirm}
            disabled={!canConfirm}
            title={goalHeadingEditing ? '请完成朝向设置' : goalDisabledReason || (!previewCurrent ? '规划中' : hasGoal ? '切换到此目标 (Enter)' : '开始导航 (Enter)')}
          >
            <Navigation size={15} aria-hidden="true" />
            {goalHeadingEditing ? '设置朝向中' : goalSendPending ? '提交中…'
              : goalPreviewPending || !previewCurrent ? '规划中…' : hasGoal ? '切换到此目标' : '开始导航'}
          </button>
        )}
      </div>
      )}

      {isExplorationSession && (
        <button
          className={styles.goalSecondaryAction}
          onClick={onDirectedExploration}
          disabled={directedExplorationBusy || explorationStatusLoading || !motionStartAllowed}
          title={!motionStartAllowed ? motionStartBlockedReason : '引导探索'}
        >
          <Route size={12} /> {directedExplorationBusy ? '引导中…' : '引导探索'}
        </button>
      )}
    </section>
  )
})
