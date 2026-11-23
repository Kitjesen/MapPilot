import { memo } from 'react'
import { ChevronDown, ChevronUp, Pause, Play, X } from 'lucide-react'
import type { Locale } from '../../i18n'
import type { InspectionTaskStatusResponse } from '../../types'
import { operatorReasonMessage } from '../../services/navigationStatus'
import {
  EMPTY_ROUTE_DRAFT,
  moveRouteDraftPoint,
  removeRouteDraftPoint,
  type RouteDraft,
  type RouteDraftIdentity,
} from '../../services/routeDraft.ts'
import { routeTaskStateLabel } from './sceneFormat.ts'
import styles from '../SceneView.module.css'

export interface RouteDraftCardProps {
  locale: Locale
  connected: boolean
  routeDraft: RouteDraft
  routeDraftIdentity: RouteDraftIdentity | null
  routeDraftLocked: boolean
  routeDraftSaved: boolean
  routeName: string
  routePointCountLabel: string
  showRouteDraft: boolean
  routeTaskOpen: boolean
  routeTaskId: string | null
  routeTaskStatus: InspectionTaskStatusResponse | null
  routeTaskError: string | null
  routeActionPending: 'save' | 'start' | 'pause' | 'resume' | 'cancel' | null
  canStartRoute: boolean
  routeDisabledReason: string
  routeStartHint: string
  onRouteNameChange: (name: string) => void
  onFocusPoint: (x: number, y: number, z: number) => void
  onEditDraft: (edit: (draft: RouteDraft) => RouteDraft) => void
  onSaveDraft: () => void
  onStartDraft: () => void
  onTaskAction: (action: 'pause' | 'resume' | 'cancel') => void
}

export const RouteDraftCard = memo(function RouteDraftCard(props: RouteDraftCardProps) {
  const {
    locale, connected, routeDraft, routeDraftIdentity, routeDraftLocked, routeDraftSaved,
    routeName, routePointCountLabel, showRouteDraft, routeTaskOpen, routeTaskId,
    routeTaskStatus, routeTaskError, routeActionPending, canStartRoute, routeDisabledReason,
    routeStartHint, onRouteNameChange, onFocusPoint, onEditDraft, onSaveDraft,
    onStartDraft, onTaskAction,
  } = props

  return (
    <div className={`${styles.goalConfirmPanel} ${styles.routeDraftPanel}`} aria-label="连续点路线"
      onPointerDown={event => event.stopPropagation()}>
      <div className={styles.goalConfirmHeader}>
        <span className={styles.goalConfirmLabel}>连续点路线 · {routePointCountLabel}</span>
      </div>
      {!routeTaskOpen && (
        <input className={styles.routeNameInput} aria-label="路线名称" value={routeName}
          maxLength={80} disabled={routeDraftLocked} placeholder="路线名称"
          onChange={event => onRouteNameChange(event.target.value)} />
      )}
      {showRouteDraft && routeDraft.points.length > 0 ? (
        <ol className={styles.routeDraftList}>
          {routeDraft.points.map((point, index) => (
            <li key={`${index}:${point.x}:${point.y}:${point.z}`}>
              <button type="button" className={styles.routePointNumber} aria-label={`查看第 ${index + 1} 个点`}
                onClick={() => onFocusPoint(point.x, point.y, point.z)}>{index + 1}</button>
              <span className={styles.routePointCoords}>
                {routeTaskOpen && point.id && routeTaskStatus?.progress.current_point_id === point.id ? '当前 · ' : ''}
                {point.enabled === false ? '停用 · ' : ''}高度 {point.z.toFixed(2)} m
              </span>
              <span className={styles.routePointActions}>
                <button type="button" disabled={routeDraftLocked || index === 0}
                  title={`上移第 ${index + 1} 个点`} aria-label={`上移第 ${index + 1} 个点`}
                  onClick={() => onEditDraft(draft => moveRouteDraftPoint(draft, index, -1))}>
                  <ChevronUp size={15} />
                </button>
                <button type="button" disabled={routeDraftLocked || index === routeDraft.points.length - 1}
                  title={`下移第 ${index + 1} 个点`} aria-label={`下移第 ${index + 1} 个点`}
                  onClick={() => onEditDraft(draft => moveRouteDraftPoint(draft, index, 1))}>
                  <ChevronDown size={15} />
                </button>
                <button type="button" disabled={routeDraftLocked}
                  title={`删除第 ${index + 1} 个点`} aria-label={`删除第 ${index + 1} 个点`}
                  onClick={() => onEditDraft(draft => removeRouteDraftPoint(draft, index))}>
                  <X size={15} />
                </button>
              </span>
            </li>
          ))}
        </ol>
      ) : routeTaskOpen ? (
        <div className={styles.routeDraftEmpty}>可在巡检任务页查看完整路线</div>
      ) : (
        <div className={styles.routeDraftEmpty}>点击地图添加三维点位</div>
      )}
      {(routeTaskId || routeTaskError) && (
        <div className={styles.routeTaskStatus} role="status">
          <strong>{routeTaskError || routeTaskStateLabel(routeTaskStatus)}</strong>
          {routeTaskStatus?.found && routeTaskStatus.progress.known && (
            <span>
              已完成 {routeTaskStatus.progress.completed_points} / {routeTaskStatus.progress.point_count} 点
              {(routeTaskStatus.progress.current_point_number ?? 0) > 0 ? ` · 第 ${routeTaskStatus.progress.current_point_number} 点` : ''}
              {routeTaskStatus.reason ? ` · ${operatorReasonMessage(routeTaskStatus.reason, locale)}` : ''}
            </span>
          )}
          {!connected && routeTaskId && <span>连接中断，恢复后继续同步</span>}
          {routeActionPending && routeActionPending !== 'start' && routeActionPending !== 'save' && (
            <span>{routeActionPending === 'pause' ? '暂停中…' : routeActionPending === 'resume' ? '恢复中…' : '取消中…'}</span>
          )}
        </div>
      )}
      <div className={styles.routeDraftActions}>
        {!routeTaskOpen && (
          <>
            <button type="button" className={styles.goalCancelBtn}
              disabled={routeDraftLocked || routeDraft.points.length === 0}
              onClick={() => onEditDraft(() => EMPTY_ROUTE_DRAFT)}>清空</button>
            <button type="button" className={styles.goalCancelBtn}
              disabled={routeDraftLocked || routeDraftSaved || routeDraft.points.length < 2 || !routeDraftIdentity || !connected}
              onClick={onSaveDraft}>
              {routeActionPending === 'save' ? '保存中…' : routeDraftSaved ? '已保存' : '保存路线'}
            </button>
            <button type="button" className={styles.goalConfirmBtn}
              disabled={routeActionPending !== null || routeDraft.points.length < 2
                || !routeDraftIdentity || !connected || !canStartRoute}
              title={!routeDraftIdentity ? '等待活动地图' : !canStartRoute ? routeDisabledReason : '开始路线'}
              onClick={onStartDraft}>
              <Play size={16} />{routeActionPending === 'start' ? '提交中…' : '开始路线'}
            </button>
          </>
        )}
        {routeTaskOpen && routeTaskStatus?.can_pause && (
          <button type="button" className={styles.goalConfirmBtn}
            disabled={routeActionPending !== null || !connected}
            onClick={() => onTaskAction('pause')}>
            <Pause size={16} />{routeActionPending === 'pause' ? '暂停中…' : '暂停'}
          </button>
        )}
        {routeTaskOpen && routeTaskStatus?.can_resume && (
          <button type="button" className={styles.goalConfirmBtn}
            disabled={routeActionPending !== null || !connected}
            onClick={() => onTaskAction('resume')}>
            <Play size={16} />{routeActionPending === 'resume' ? '恢复中…' : '恢复'}
          </button>
        )}
        {routeTaskOpen && routeTaskStatus?.can_cancel && (
          <button type="button" className={styles.goalCancelBtn}
            disabled={routeActionPending !== null || !connected}
            onClick={() => onTaskAction('cancel')}>
            {routeActionPending === 'cancel' ? '取消中…' : '取消路线'}
          </button>
        )}
      </div>
      {!routeTaskOpen && <div className={styles.routeActionHint} role="status">{routeStartHint}</div>}
    </div>
  )
})
