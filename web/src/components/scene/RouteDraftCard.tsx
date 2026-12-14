import { memo, useState } from 'react'
import {
  ChevronDown,
  ChevronUp,
  FolderOpen,
  MapPin,
  Pause,
  Pencil,
  Play,
  Repeat,
  Route,
  Save,
  Trash2,
  X,
} from 'lucide-react'
import type { Locale } from '../../i18n'
import type { InspectionRoute, InspectionTaskStatusResponse } from '../../types'
import { operatorReasonMessage } from '../../services/navigationStatus'
import {
  EMPTY_ROUTE_DRAFT,
  moveRouteDraftPoint,
  removeRouteDraftPoint,
  routeDraftDistanceM,
  updateRouteDraftPoint,
  type RouteDraft,
  type RouteDraftIdentity,
} from '../../services/routeDraft.ts'
import { matchFloorLabel, type MapFloorLevel } from '../scene3d/goalPicking.ts'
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
  routeLoopCount?: number
  savedRoutes?: InspectionRoute[]
  mapFloors?: readonly MapFloorLevel[]
  supportHeightM?: number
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
  onLoopCountChange?: (count: number) => void
  onLoadSavedRoute?: (route: InspectionRoute) => void
  onDeleteSavedRoute?: (route: InspectionRoute) => void
  onExitRouteMode?: () => void
  onFocusPoint: (x: number, y: number, z: number) => void
  onEditDraft: (edit: (draft: RouteDraft) => RouteDraft) => void
  onSaveDraft: () => void
  onStartDraft: () => void
  onTaskAction: (action: 'pause' | 'resume' | 'cancel') => void
}

export const RouteDraftCard = memo(function RouteDraftCard(props: RouteDraftCardProps) {
  const {
    locale, connected, routeDraft, routeDraftIdentity, routeDraftLocked, routeDraftSaved,
    routeName, routeLoopCount = 1, savedRoutes = [], mapFloors = [], supportHeightM = 0.39,
    routePointCountLabel, showRouteDraft,
    routeTaskOpen, routeTaskId, routeTaskStatus, routeTaskError, routeActionPending,
    canStartRoute, routeDisabledReason, routeStartHint, onRouteNameChange, onLoopCountChange,
    onLoadSavedRoute, onDeleteSavedRoute, onExitRouteMode, onFocusPoint, onEditDraft, onSaveDraft,
    onStartDraft, onTaskAction,
  } = props
  const [editingIndex, setEditingIndex] = useState<number | null>(null)
  const totalDistanceM = routeDraft.points.length >= 2 ? routeDraftDistanceM(routeDraft.points) : 0
  const progressKnown = Boolean(routeTaskStatus?.found && routeTaskStatus.progress.known && routeTaskStatus.progress.point_count > 0)
  const progressPct = progressKnown && routeTaskStatus
    ? Math.min(100, Math.round((routeTaskStatus.progress.completed_points / routeTaskStatus.progress.point_count) * 100))
    : 0
  const curTaskState = routeTaskStatus?.current_state
  const taskTone = routeTaskError || curTaskState === 'FAILED'
    ? 'error'
    : curTaskState === 'RUNNING'
      || curTaskState === 'PLANNING'
      || curTaskState === 'EXECUTING'
      || curTaskState === 'SETTLING'
      || curTaskState === 'DWELLING'
      || curTaskState === 'ACTION_PENDING'
      || curTaskState === 'WAITING_NEXT_LOOP'
      || curTaskState === 'RECOVERING'
      ? 'running'
      : curTaskState === 'PAUSED'
        ? 'paused'
        : curTaskState === 'SUCCESS' || curTaskState === 'SUCCEEDED' || curTaskState === 'COMPLETED'
          ? 'done'
          : 'idle'
  const showFooterHint = !routeTaskOpen
    && Boolean(routeStartHint)
    && !(routeDraft.points.length === 0 && routeStartHint === '点击地图添加点位')
    && routeStartHint !== '确认点位后可开始'

  return (
    <div
      className={`${styles.goalConfirmPanel} ${styles.routeDraftPanel}`}
      aria-label="连续点路线"
      onPointerDown={event => event.stopPropagation()}
    >
      <div className={styles.routeHeader}>
        <div className={styles.routeTitleGroup}>
          <Route size={15} className={styles.routeTitleIcon} aria-hidden="true" />
          <span className={styles.routeTitle}>连续点路线</span>
          <span className={styles.routeMetaChip}>
            {routePointCountLabel}
            {totalDistanceM > 0 ? ` · ${totalDistanceM.toFixed(1)} m` : ''}
          </span>
        </div>
        {onExitRouteMode && (
          <button
            type="button"
            className={styles.goalDismissBtn}
            aria-label="退出路线模式"
            title="返回单点导航"
            onClick={onExitRouteMode}
          >
            <X size={15} />
          </button>
        )}
      </div>

      {!routeTaskOpen && (
        <div className={styles.routeMetaRow}>
          <input
            className={styles.routeNameInput}
            aria-label="路线名称"
            value={routeName}
            maxLength={80}
            disabled={routeDraftLocked}
            placeholder="路线名称"
            onChange={event => onRouteNameChange(event.target.value)}
          />
          {onLoopCountChange && (
            <label className={styles.routeLoopField} title="循环次数">
              <Repeat size={13} className={styles.routeLoopIcon} aria-hidden="true" />
              <select
                className={styles.routeLoopSelect}
                aria-label="循环次数"
                value={routeLoopCount}
                disabled={routeDraftLocked}
                onChange={event => onLoopCountChange(Math.max(1, Number(event.target.value) || 1))}
              >
                {[1, 2, 3, 5, 10].map(count => (
                  <option key={count} value={count}>{count} 次</option>
                ))}
              </select>
              <ChevronDown size={13} className={styles.routeSelectChevron} aria-hidden="true" />
            </label>
          )}
        </div>
      )}

      {!routeTaskOpen && savedRoutes.length > 0 && onLoadSavedRoute && (
        <div className={styles.routeSavedWrap}>
          <FolderOpen size={13} className={styles.routeLoopIcon} aria-hidden="true" />
          <select
            className={styles.routeSavedSelect}
            aria-label="载入已保存路线"
            value=""
            disabled={routeDraftLocked}
            onChange={event => {
              const picked = savedRoutes.find(item => item.id === event.target.value)
              if (picked) onLoadSavedRoute(picked)
            }}
          >
            <option value="">载入已存路线 ({savedRoutes.length})</option>
            {savedRoutes.map(item => (
              <option key={item.id} value={item.id}>
                {item.name || item.id} · {item.points.length} 点
              </option>
            ))}
          </select>
          <ChevronDown size={13} className={styles.routeSelectChevron} aria-hidden="true" />
          {routeDraft.source && onDeleteSavedRoute && (
            <button
              type="button"
              className={styles.routeSavedDeleteBtn}
              disabled={routeDraftLocked}
              title={`删除路线「${routeDraft.source.name || routeDraft.source.id}」`}
              aria-label="删除当前已存路线"
              onClick={() => onDeleteSavedRoute(routeDraft.source!)}
            >
              <Trash2 size={13} aria-hidden="true" />
            </button>
          )}
        </div>
      )}

      {showRouteDraft && routeDraft.points.length > 0 ? (
        <ol className={styles.routeDraftList}>
          {routeDraft.points.map((point, index) => {
            const isCurrent = Boolean(
              routeTaskOpen && point.id && routeTaskStatus?.progress.current_point_id === point.id,
            )
            const floorTag = matchFloorLabel(point.z, mapFloors, supportHeightM)
            const isEditing = !routeDraftLocked && editingIndex === index
            return (
              <li key={`${index}:${point.id ?? ''}`} data-active={isCurrent || undefined} data-editing={isEditing || undefined}>
                <button
                  type="button"
                  className={styles.routePointNumber}
                  data-active={isCurrent || undefined}
                  aria-label={`查看第 ${index + 1} 个点`}
                  onClick={() => onFocusPoint(point.x, point.y, point.z)}
                >
                  {index + 1}
                </button>
                <button
                  type="button"
                  className={styles.routePointInfo}
                  onClick={() => onFocusPoint(point.x, point.y, point.z)}
                >
                  <span className={styles.routePointXY}>
                    {floorTag ? `${floorTag} · ` : ''}X {point.x.toFixed(2)} · Y {point.y.toFixed(2)}
                  </span>
                  <span className={styles.routePointSub}>
                    {isCurrent ? '当前 · ' : ''}
                    {point.enabled === false ? '停用 · ' : ''}
                    Z {point.z.toFixed(2)} m
                  </span>
                </button>
                <span className={styles.routePointActions}>
                  <button
                    type="button"
                    disabled={routeDraftLocked}
                    aria-pressed={isEditing}
                    title={`编辑第 ${index + 1} 个点坐标`}
                    aria-label={`编辑第 ${index + 1} 个点`}
                    onClick={() => setEditingIndex(cur => cur === index ? null : index)}
                  >
                    <Pencil size={13} />
                  </button>
                  <button
                    type="button"
                    disabled={routeDraftLocked || index === 0}
                    title={`上移第 ${index + 1} 个点`}
                    aria-label={`上移第 ${index + 1} 个点`}
                    onClick={() => { setEditingIndex(null); onEditDraft(draft => moveRouteDraftPoint(draft, index, -1)) }}
                  >
                    <ChevronUp size={14} />
                  </button>
                  <button
                    type="button"
                    disabled={routeDraftLocked || index === routeDraft.points.length - 1}
                    title={`下移第 ${index + 1} 个点`}
                    aria-label={`下移第 ${index + 1} 个点`}
                    onClick={() => { setEditingIndex(null); onEditDraft(draft => moveRouteDraftPoint(draft, index, 1)) }}
                  >
                    <ChevronDown size={14} />
                  </button>
                  <button
                    type="button"
                    className={styles.routePointDelete}
                    disabled={routeDraftLocked}
                    title={`删除第 ${index + 1} 个点`}
                    aria-label={`删除第 ${index + 1} 个点`}
                    onClick={() => { setEditingIndex(null); onEditDraft(draft => removeRouteDraftPoint(draft, index)) }}
                  >
                    <X size={14} />
                  </button>
                </span>
                {isEditing && (
                  <div className={styles.routePointEditor}>
                    {(['x', 'y', 'z'] as const).map(axis => (
                      <label key={axis} className={styles.routePointCoordField}>
                        <span>{axis.toUpperCase()}</span>
                        <input
                          type="number"
                          step="0.1"
                          aria-label={`第 ${index + 1} 点 ${axis.toUpperCase()}`}
                          defaultValue={point[axis].toFixed(2)}
                          onKeyDown={event => { if (event.key === 'Enter') event.currentTarget.blur() }}
                          onBlur={event => {
                            const val = event.currentTarget.valueAsNumber
                            if (!Number.isFinite(val)) {
                              event.currentTarget.value = point[axis].toFixed(2)
                              return
                            }
                            onEditDraft(draft => updateRouteDraftPoint(draft, index, { [axis]: val }))
                          }}
                        />
                      </label>
                    ))}
                    {mapFloors.length >= 2 && (
                      <div className={styles.routePointFloorRow} role="group" aria-label="快捷切层">
                        {mapFloors.map(floor => (
                          <button
                            key={floor.index}
                            type="button"
                            className={styles.routePointFloorChip}
                            aria-pressed={floorTag === floor.label}
                            onClick={() => onEditDraft(draft => updateRouteDraftPoint(draft, index, { z: floor.z + supportHeightM }))}
                          >
                            {floor.label}
                          </button>
                        ))}
                      </div>
                    )}
                  </div>
                )}
              </li>
            )
          })}
        </ol>
      ) : routeTaskOpen ? (
        <div className={styles.routeDraftEmpty}>
          <Route size={14} aria-hidden="true" />
          <span>路线执行中</span>
        </div>
      ) : (
        <div className={styles.routeDraftEmpty}>
          <MapPin size={14} aria-hidden="true" />
          <span>点击地图添加点位</span>
        </div>
      )}

      {(routeTaskId || routeTaskError) && (
        <div className={styles.routeTaskStatus} data-state={taskTone} role="status">
          <div className={styles.routeTaskHead}>
            <span className={styles.routeTaskDot} data-state={taskTone} aria-hidden="true" />
            <strong>{routeTaskError || routeTaskStateLabel(routeTaskStatus)}</strong>
            {progressKnown && routeTaskStatus && (
              <span className={styles.routeTaskRatio}>
                {routeTaskStatus.progress.completed_points} / {routeTaskStatus.progress.point_count}
              </span>
            )}
          </div>
          {progressKnown && routeTaskStatus && (
            <>
              <div className={styles.routeProgressTrack} aria-hidden="true">
                <span className={styles.routeProgressFill} style={{ width: `${progressPct}%` }} />
              </div>
              <span className={styles.routeTaskDetail}>
                {(routeTaskStatus.progress.current_point_number ?? 0) > 0
                  ? `第 ${routeTaskStatus.progress.current_point_number} 点`
                  : '等待执行'}
                {(routeTaskStatus.progress.loop_number ?? 0) > 1
                  ? ` · 第 ${routeTaskStatus.progress.loop_number} 轮`
                  : ''}
                {routeTaskStatus.reason ? ` · ${operatorReasonMessage(routeTaskStatus.reason, locale)}` : ''}
              </span>
            </>
          )}
          {!connected && routeTaskId && <span className={styles.routeTaskDetail}>连接中断</span>}
          {routeActionPending && routeActionPending !== 'start' && routeActionPending !== 'save' && (
            <span className={styles.routeTaskDetail}>
              {routeActionPending === 'pause' ? '暂停中…' : routeActionPending === 'resume' ? '恢复中…' : '取消中…'}
            </span>
          )}
        </div>
      )}

      <div className={styles.routeFooter}>
        {!routeTaskOpen && (
          <>
            <button
              type="button"
              className={styles.routeGhostBtn}
              disabled={routeDraftLocked || routeDraft.points.length === 0}
              onClick={() => onEditDraft(() => EMPTY_ROUTE_DRAFT)}
            >
              清空
            </button>
            <div className={styles.routePrimaryGroup}>
              <button
                type="button"
                className={styles.routeSecondaryBtn}
                disabled={routeDraftLocked || routeDraftSaved || routeDraft.points.length < 2 || !routeDraftIdentity || !connected}
                onClick={onSaveDraft}
              >
                <Save size={13} aria-hidden="true" />
                <span>{routeActionPending === 'save' ? '保存中…' : routeDraftSaved ? '已保存' : '保存'}</span>
              </button>
              <button
                type="button"
                className={styles.routePrimaryBtn}
                disabled={routeActionPending !== null || routeDraft.points.length < 2
                  || !routeDraftIdentity || !connected || !canStartRoute}
                title={!routeDraftIdentity ? '等待活动地图' : !canStartRoute ? routeDisabledReason : '开始路线'}
                onClick={onStartDraft}
              >
                <Play size={14} fill="currentColor" aria-hidden="true" />
                <span>{routeActionPending === 'start' ? '提交中…' : '开始路线'}</span>
              </button>
            </div>
          </>
        )}
        {routeTaskOpen && (
          <div className={styles.routePrimaryGroup}>
            {routeTaskStatus?.can_cancel && (
              <button
                type="button"
                className={styles.routeSecondaryBtn}
                disabled={routeActionPending !== null || !connected}
                onClick={() => onTaskAction('cancel')}
              >
                {routeActionPending === 'cancel' ? '取消中…' : '取消路线'}
              </button>
            )}
            {routeTaskStatus?.can_pause && (
              <button
                type="button"
                className={styles.routePrimaryBtn}
                disabled={routeActionPending !== null || !connected}
                onClick={() => onTaskAction('pause')}
              >
                <Pause size={14} aria-hidden="true" />
                <span>{routeActionPending === 'pause' ? '暂停中…' : '暂停'}</span>
              </button>
            )}
            {routeTaskStatus?.can_resume && (
              <button
                type="button"
                className={styles.routePrimaryBtn}
                disabled={routeActionPending !== null || !connected}
                onClick={() => onTaskAction('resume')}
              >
                <Play size={14} fill="currentColor" aria-hidden="true" />
                <span>{routeActionPending === 'resume' ? '恢复中…' : '恢复'}</span>
              </button>
            )}
          </div>
        )}
      </div>

      {showFooterHint && (
        <div className={styles.routeActionHint} role="status">{routeStartHint}</div>
      )}
    </div>
  )
})
