import { memo, useState } from 'react'
import {
  ArrowDownUp,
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
  SkipForward,
  Trash2,
  X,
} from 'lucide-react'
import type { Locale } from '../../i18n'
import type {
  InspectionRoute,
  InspectionTaskStatusResponse,
  MultiPlanPreviewResponse,
  WaypointFailurePolicy,
  WaypointLoopMode,
  WaypointMissionStatus,
} from '../../types'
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
  routeLoopMode?: WaypointLoopMode
  routeLoopCount?: number
  routeFailurePolicy?: WaypointFailurePolicy
  multiPlanPreview?: MultiPlanPreviewResponse | null
  multiPlanLoading?: boolean
  waypointMission?: WaypointMissionStatus | null
  savedRoutes?: InspectionRoute[]
  mapFloors?: readonly MapFloorLevel[]
  supportHeightM?: number
  routePointCountLabel: string
  showRouteDraft: boolean
  routeTaskOpen: boolean
  routeTaskId: string | null
  routeTaskStatus: InspectionTaskStatusResponse | null
  routeTaskError: string | null
  routeActionPending: 'save' | 'start' | 'pause' | 'resume' | 'cancel' | 'skip' | 'append' | null
  canStartRoute: boolean
  routeDisabledReason: string
  routeStartHint: string
  onRouteNameChange: (name: string) => void
  onLoopModeChange?: (mode: WaypointLoopMode) => void
  onLoopCountChange?: (count: number) => void
  onFailurePolicyChange?: (policy: WaypointFailurePolicy) => void
  onOptimizeOrder?: () => void
  onLoadSavedRoute?: (route: InspectionRoute) => void
  onDeleteSavedRoute?: (route: InspectionRoute) => void
  onExitRouteMode?: () => void
  onFocusPoint: (x: number, y: number, z: number) => void
  onEditDraft: (edit: (draft: RouteDraft) => RouteDraft) => void
  onSaveDraft: () => void
  onStartDraft: () => void
  onTaskAction: (action: 'pause' | 'resume' | 'cancel') => void
  onWaypointAction?: (action: 'pause' | 'resume' | 'cancel' | 'skip') => void
  onJumpWaypoint?: (index: number) => void
}

function waypointMissionStateLabel(mission: WaypointMissionStatus): string {
  switch (mission.state.toUpperCase()) {
    case 'PLANNING': return '规划中'
    case 'RUNNING':
    case 'EXECUTING': return '导航中'
    case 'DWELLING': return '停留中'
    case 'RECOVERING': return '避障恢复'
    case 'PAUSED': return '已暂停'
    case 'SUCCEEDED':
    case 'COMPLETED': return '已完成'
    case 'FAILED': return '执行失败'
    case 'CANCELLED': return '已取消'
    default: return mission.state || '状态未知'
  }
}

export const RouteDraftCard = memo(function RouteDraftCard(props: RouteDraftCardProps) {
  const {
    locale, connected, routeDraft, routeDraftIdentity, routeDraftLocked, routeDraftSaved,
    routeName, routeLoopMode = 'once', routeLoopCount = 1, routeFailurePolicy = 'stop',
    multiPlanPreview = null, multiPlanLoading = false, waypointMission = null,
    savedRoutes = [], mapFloors = [], supportHeightM = 0.39,
    routePointCountLabel, showRouteDraft,
    routeTaskOpen, routeTaskId, routeTaskStatus, routeTaskError, routeActionPending,
    canStartRoute, routeDisabledReason, routeStartHint, onRouteNameChange, onLoopModeChange,
    onLoopCountChange, onFailurePolicyChange, onOptimizeOrder,
    onLoadSavedRoute, onDeleteSavedRoute, onExitRouteMode, onFocusPoint, onEditDraft, onSaveDraft,
    onStartDraft, onTaskAction, onWaypointAction, onJumpWaypoint,
  } = props
  const [editingIndex, setEditingIndex] = useState<number | null>(null)
  const waypointActive = Boolean(waypointMission?.active)
  const missionOpen = waypointActive || routeTaskOpen
  const draftDistanceM = routeDraft.points.length >= 2 ? routeDraftDistanceM(routeDraft.points) : 0
  const totalDistanceM = multiPlanPreview?.feasible && multiPlanPreview.total_distance_m > 0
    ? multiPlanPreview.total_distance_m
    : draftDistanceM
  const blockedLegIndices = new Set(
    (multiPlanPreview?.legs ?? []).filter(leg => !leg.feasible).map(leg => leg.leg_index),
  )
  const progressKnown = waypointActive && waypointMission
    ? waypointMission.waypoint_count > 0
    : Boolean(routeTaskStatus?.found && routeTaskStatus.progress.known && routeTaskStatus.progress.point_count > 0)
  const progressPct = waypointActive && waypointMission
    ? (waypointMission.waypoint_count > 0
      ? Math.min(100, Math.round((waypointMission.completed_waypoints / waypointMission.waypoint_count) * 100))
      : 0)
    : (progressKnown && routeTaskStatus
      ? Math.min(100, Math.round((routeTaskStatus.progress.completed_points / routeTaskStatus.progress.point_count) * 100))
      : 0)
  const curTaskState = waypointActive ? waypointMission?.state.toUpperCase() : routeTaskStatus?.current_state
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
  const showFooterHint = !missionOpen
    && Boolean(routeStartHint)
    && !(routeDraft.points.length === 0 && routeStartHint === '点击地图添加点位')
    && routeStartHint !== '确认点位后可开始'
  const showLoopCount = routeLoopMode === 'loop' || routeLoopMode === 'ping_pong'
  const showStatusCard = Boolean(waypointMission && (waypointMission.active || waypointMission.state !== 'IDLE'))
    || Boolean(routeTaskId || routeTaskError)

  return (
    <div
      className={`${styles.goalConfirmPanel} ${styles.routeDraftPanel}`}
      aria-label="连续点路线"
      onPointerDown={event => event.stopPropagation()}
    >
      <div className={styles.routeHeader}>
        <div className={styles.routeTitleGroup}>
          <Route size={15} className={styles.routeTitleIcon} aria-hidden="true" />
          <span className={styles.routeTitle}>多点导航</span>
          <span className={styles.routeMetaChip}>
            {routePointCountLabel}
            {totalDistanceM > 0 ? ` · ${totalDistanceM.toFixed(1)} m` : ''}
            {multiPlanLoading ? ' · 预演中' : ''}
          </span>
          {!missionOpen && multiPlanPreview && !multiPlanPreview.feasible && (
            <span className={styles.routeMetaWarnChip}>部分不可达</span>
          )}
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

      {!missionOpen && (
        <div className={styles.routePolicyRow}>
          {onLoopModeChange && (
            <label className={styles.routePolicySelectWrap} title="巡航模式">
              <select
                className={styles.routePolicySelect}
                aria-label="巡航模式"
                value={routeLoopMode}
                disabled={routeDraftLocked}
                onChange={event => onLoopModeChange(event.target.value as WaypointLoopMode)}
              >
                <option value="once">单次</option>
                <option value="loop">循环</option>
                <option value="ping_pong">往返</option>
                <option value="return_home">返航</option>
              </select>
              <ChevronDown size={12} className={styles.routeSelectChevron} aria-hidden="true" />
            </label>
          )}
          {showLoopCount && onLoopCountChange && (
            <label className={styles.routePolicySelectWrap} title="循环次数">
              <Repeat size={12} className={styles.routeLoopIcon} aria-hidden="true" />
              <select
                className={styles.routePolicySelect}
                aria-label="循环次数"
                value={routeLoopCount}
                disabled={routeDraftLocked}
                onChange={event => {
                  const val = Number(event.target.value)
                  onLoopCountChange(Number.isFinite(val) ? Math.max(0, Math.trunc(val)) : 1)
                }}
              >
                {[1, 2, 3, 5, 0].map(count => (
                  <option key={count} value={count}>{count === 0 ? '无限' : `${count} 次`}</option>
                ))}
              </select>
              <ChevronDown size={12} className={styles.routeSelectChevron} aria-hidden="true" />
            </label>
          )}
          {onFailurePolicyChange && (
            <label className={styles.routePolicySelectWrap} title="遇阻策略">
              <select
                className={styles.routePolicySelect}
                aria-label="遇阻策略"
                value={routeFailurePolicy}
                disabled={routeDraftLocked}
                onChange={event => onFailurePolicyChange(event.target.value as WaypointFailurePolicy)}
              >
                <option value="stop">遇阻停</option>
                <option value="skip">遇阻跳过</option>
                <option value="retry">遇阻重试</option>
              </select>
              <ChevronDown size={12} className={styles.routeSelectChevron} aria-hidden="true" />
            </label>
          )}
          {onOptimizeOrder && (
            <button
              type="button"
              className={styles.routeOptimizeBtn}
              disabled={routeDraftLocked || routeDraft.points.length < 3}
              title="最短路径排序"
              onClick={onOptimizeOrder}
            >
              <ArrowDownUp size={12} aria-hidden="true" />
              <span>最短排序</span>
            </button>
          )}
        </div>
      )}

      {!missionOpen && routeDraftIdentity && (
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
        </div>
      )}

      {!missionOpen && savedRoutes.length > 0 && onLoadSavedRoute && (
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
            const isCurrent = waypointActive && waypointMission
              ? waypointMission.current_index === index
              : Boolean(
                routeTaskOpen && point.id && routeTaskStatus?.progress.current_point_id === point.id,
              )
            const isLast = index === routeDraft.points.length - 1
            const dwellS = Math.max(0, Number(point.dwell ?? 0) || 0)
            const passThrough = point.pass_through !== undefined
              ? point.pass_through
              : (!isLast && dwellS <= 0 && point.yaw == null)
            const isBlocked = !missionOpen && blockedLegIndices.has(index)
            const floorTag = matchFloorLabel(point.z, mapFloors, supportHeightM)
            const isEditing = !routeDraftLocked && editingIndex === index
            return (
              <li
                key={`${index}:${point.id ?? ''}`}
                data-active={isCurrent || undefined}
                data-editing={isEditing || undefined}
                data-blocked={isBlocked || undefined}
              >
                <button
                  type="button"
                  className={styles.routePointNumber}
                  data-active={isCurrent || undefined}
                  aria-label={waypointActive && onJumpWaypoint ? `跳至第 ${index + 1} 个点` : `查看第 ${index + 1} 个点`}
                  title={waypointActive && onJumpWaypoint ? '点击跳至此点' : undefined}
                  onClick={() => {
                    if (waypointActive && onJumpWaypoint) {
                      onJumpWaypoint(index)
                    } else {
                      onFocusPoint(point.x, point.y, point.z)
                    }
                  }}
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
                    {isBlocked ? '不可达 · ' : ''}
                    {point.enabled === false ? '停用 · ' : ''}
                    {!passThrough && dwellS > 0 ? `停 ${dwellS.toFixed(0)}s · ` : ''}
                    Z {point.z.toFixed(2)} m
                  </span>
                </button>
                <span className={styles.routePointActions}>
                  {!isLast && !missionOpen && (
                    <button
                      type="button"
                      className={styles.routeModeChip}
                      data-stop={!passThrough || undefined}
                      disabled={routeDraftLocked}
                      title={passThrough ? '切为停靠点' : '切为途经点'}
                      onClick={() => onEditDraft(draft => updateRouteDraftPoint(draft, index, {
                        pass_through: !passThrough,
                        dwell: !passThrough ? 0 : (dwellS > 0 ? dwellS : 2),
                      }))}
                    >
                      {passThrough ? '途经' : '停靠'}
                    </button>
                  )}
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
                    <label className={styles.routePointCoordField}>
                      <span>停留s</span>
                      <input
                        type="number"
                        min="0"
                        step="1"
                        aria-label={`第 ${index + 1} 点停留秒数`}
                        defaultValue={dwellS.toFixed(0)}
                        onKeyDown={event => { if (event.key === 'Enter') event.currentTarget.blur() }}
                        onBlur={event => {
                          const val = event.currentTarget.valueAsNumber
                          if (!Number.isFinite(val) || val < 0) {
                            event.currentTarget.value = dwellS.toFixed(0)
                            return
                          }
                          onEditDraft(draft => updateRouteDraftPoint(draft, index, {
                            dwell: val,
                            pass_through: val > 0 ? false : passThrough,
                          }))
                        }}
                      />
                    </label>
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
      ) : missionOpen ? (
        <div className={styles.routeDraftEmpty}>
          <Route size={14} aria-hidden="true" />
          <span>{waypointActive ? '点击地图可追点' : '路线执行中'}</span>
        </div>
      ) : (
        <div className={styles.routeDraftEmpty}>
          <MapPin size={14} aria-hidden="true" />
          <span>点击地图添加点位</span>
        </div>
      )}

      {showStatusCard && (
        <div className={styles.routeTaskStatus} data-state={taskTone} role="status">
          <div className={styles.routeTaskHead}>
            <span className={styles.routeTaskDot} data-state={taskTone} aria-hidden="true" />
            <strong>
              {routeTaskError
                || (waypointMission && (waypointMission.active || !routeTaskId)
                  ? waypointMissionStateLabel(waypointMission)
                  : routeTaskStateLabel(routeTaskStatus))}
            </strong>
            {waypointActive && waypointMission && progressKnown ? (
              <span className={styles.routeTaskRatio}>
                {waypointMission.completed_waypoints} / {waypointMission.waypoint_count}
              </span>
            ) : progressKnown && routeTaskStatus ? (
              <span className={styles.routeTaskRatio}>
                {routeTaskStatus.progress.completed_points} / {routeTaskStatus.progress.point_count}
              </span>
            ) : null}
          </div>
          {waypointActive && waypointMission && progressKnown && (
            <>
              <div className={styles.routeProgressTrack} aria-hidden="true">
                <span className={styles.routeProgressFill} style={{ width: `${progressPct}%` }} />
              </div>
              <span className={styles.routeTaskDetail}>
                第 {waypointMission.current_index + 1} 点
                {waypointMission.current_loop > 0 ? ` · 第 ${waypointMission.current_loop + 1} 轮` : ''}
                {waypointMission.returning_home ? ' · 返航中' : ''}
                {waypointMission.remaining_distance_m > 0.1
                  ? ` · 剩 ${waypointMission.remaining_distance_m.toFixed(1)} m`
                  : ''}
                {waypointMission.dwell_remaining_s > 0.1
                  ? ` · 停留 ${waypointMission.dwell_remaining_s.toFixed(0)}s`
                  : ''}
                {waypointMission.skipped_waypoints > 0
                  ? ` · 跳过 ${waypointMission.skipped_waypoints}`
                  : ''}
                {waypointMission.reason ? ` · ${operatorReasonMessage(waypointMission.reason, locale)}` : ''}
                {' · 点击地图可追点'}
              </span>
            </>
          )}
          {!waypointActive && progressKnown && routeTaskStatus && (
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
          {!connected && (waypointActive || routeTaskId) && <span className={styles.routeTaskDetail}>连接中断</span>}
          {routeActionPending && routeActionPending !== 'start' && routeActionPending !== 'save' && (
            <span className={styles.routeTaskDetail}>
              {routeActionPending === 'pause' ? '暂停中…'
                : routeActionPending === 'resume' ? '恢复中…'
                  : routeActionPending === 'skip' ? '跳过中…'
                    : routeActionPending === 'append' ? '追点中…' : '取消中…'}
            </span>
          )}
        </div>
      )}

      <div className={styles.routeFooter}>
        {!missionOpen && (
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
              {routeDraftIdentity && (
                <button
                  type="button"
                  className={styles.routeSecondaryBtn}
                  disabled={routeDraftLocked || routeDraftSaved || routeDraft.points.length < 2 || !connected}
                  onClick={onSaveDraft}
                >
                  <Save size={13} aria-hidden="true" />
                  <span>{routeActionPending === 'save' ? '保存中…' : routeDraftSaved ? '已保存' : '保存'}</span>
                </button>
              )}
              <button
                type="button"
                className={styles.routePrimaryBtn}
                disabled={routeActionPending !== null || routeDraft.points.length < 1
                  || !connected || !canStartRoute}
                title={!canStartRoute ? routeDisabledReason : '开始导航'}
                onClick={onStartDraft}
              >
                <Play size={14} fill="currentColor" aria-hidden="true" />
                <span>{routeActionPending === 'start' ? '提交中…' : '开始导航'}</span>
              </button>
            </div>
          </>
        )}
        {waypointActive && waypointMission && onWaypointAction && (
          <div className={styles.routePrimaryGroup}>
            <button
              type="button"
              className={styles.routeSecondaryBtn}
              disabled={routeActionPending !== null || !connected}
              onClick={() => onWaypointAction('cancel')}
            >
              {routeActionPending === 'cancel' ? '取消中…' : '取消'}
            </button>
            <button
              type="button"
              className={styles.routeSecondaryBtn}
              disabled={routeActionPending !== null || !connected}
              onClick={() => onWaypointAction('skip')}
            >
              <SkipForward size={13} aria-hidden="true" />
              <span>跳过点</span>
            </button>
            {waypointMission.state.toUpperCase() === 'PAUSED' ? (
              <button
                type="button"
                className={styles.routePrimaryBtn}
                disabled={routeActionPending !== null || !connected}
                onClick={() => onWaypointAction('resume')}
              >
                <Play size={14} fill="currentColor" aria-hidden="true" />
                <span>恢复</span>
              </button>
            ) : (
              <button
                type="button"
                className={styles.routePrimaryBtn}
                disabled={routeActionPending !== null || !connected}
                onClick={() => onWaypointAction('pause')}
              >
                <Pause size={14} aria-hidden="true" />
                <span>暂停</span>
              </button>
            )}
          </div>
        )}
        {!waypointActive && routeTaskOpen && (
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
