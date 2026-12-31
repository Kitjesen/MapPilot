import { useState } from 'react'
import { ChevronDown } from 'lucide-react'
import { useGlassBarriers } from '../hooks/useGlassBarriers.ts'
import type { SettingsMap } from '../hooks/useMapSettings.ts'
import { makeRequestId } from '../services/api.ts'
import {
  deleteGlassBarrier,
  putGlassBarrier,
  type GlassBarrier,
  type GlassBarrierKind,
} from '../services/glassBarriers.ts'
import { MapProgress } from './MapProgress.tsx'
import styles from './GlassBarrierSettings.module.css'

interface DraftBarrier {
  kind: GlassBarrierKind
  x0: number
  y0: number
  x1: number
  y1: number
  z_min: number
  z_max: number
}

const DEFAULT_DRAFT: DraftBarrier = {
  kind: 'wall',
  x0: 0,
  y0: 0,
  x1: 1,
  y1: 0,
  z_min: 0,
  z_max: 2.2,
}

export interface GlassBarrierSettingsProps {
  map: SettingsMap
  editing: boolean
  defaultOpen?: boolean
  barriersState?: ReturnType<typeof useGlassBarriers>
}

export function GlassBarrierSettings({
  map,
  editing,
  defaultOpen = false,
  barriersState,
}: GlassBarrierSettingsProps) {
  const ownState = useGlassBarriers(barriersState ? undefined : map.name, map.contentEpoch)
  const state = barriersState ?? ownState
  const [adding, setAdding] = useState(false)
  const [draft, setDraft] = useState<DraftBarrier>(DEFAULT_DRAFT)
  const [busy, setBusy] = useState(false)
  const [error, setError] = useState('')

  const barriers = state.map?.barriers ?? []
  const wallCount = barriers.filter(item => item.kind === 'wall').length
  const doorCount = barriers.filter(item => item.kind === 'door').length
  const epochReady = Boolean(state.map && state.map.content_epoch > 0)
  const blocked = editing || map.readOnly
  const canMutate = !blocked && !busy && epochReady

  const draftSpan = Math.hypot(draft.x1 - draft.x0, draft.y1 - draft.y0)
  const draftValid = Number.isFinite(draftSpan) && draftSpan >= 0.05
    && Number.isFinite(draft.z_min) && Number.isFinite(draft.z_max) && draft.z_min < draft.z_max

  const runMutation = async (task: () => Promise<unknown>) => {
    if (!canMutate) return
    setBusy(true)
    setError('')
    try {
      await task()
      map.onChanged()
    } catch (cause) {
      setError(cause instanceof Error ? cause.message : String(cause))
    } finally {
      setBusy(false)
    }
  }

  const toggleKind = (item: GlassBarrier) => {
    const epoch = state.map?.content_epoch
    if (!epoch) return
    const nextKind: GlassBarrierKind = item.kind === 'wall' ? 'door' : 'wall'
    void runMutation(() => putGlassBarrier(map.name, epoch, { ...item, kind: nextKind }))
  }

  const remove = (id: string) => {
    const epoch = state.map?.content_epoch
    if (!epoch) return
    void runMutation(() => deleteGlassBarrier(map.name, epoch, id))
  }

  const create = () => {
    const epoch = state.map?.content_epoch
    if (!epoch || !draftValid) return
    const barrier: GlassBarrier = {
      id: makeRequestId('glass'),
      kind: draft.kind,
      p0: [draft.x0, draft.y0],
      p1: [draft.x1, draft.y1],
      z_min: draft.z_min,
      z_max: draft.z_max,
      source: 'manual',
    }
    void runMutation(async () => {
      await putGlassBarrier(map.name, epoch, barrier)
      setDraft(DEFAULT_DRAFT)
      setAdding(false)
    })
  }

  return (
    <details
      className={styles.section}
      aria-label="玻璃隔断设置"
      data-map-section="glass"
      open={defaultOpen || undefined}
    >
      <summary className={styles.toggle}>
        <span className={styles.toggleTitle}>
          <span>玻璃隔断</span>
          {barriers.length > 0 && <span className={styles.count}>{wallCount} 墙 · {doorCount} 门</span>}
        </span>
        <ChevronDown size={16} aria-hidden="true" />
      </summary>

      {(error || state.error) && <p role="alert" className={styles.error}>{error || state.error}</p>}

      {state.map && barriers.length === 0 && <p className={styles.note}>暂无玻璃隔断</p>}

      {barriers.length > 0 && (
        <ul className={styles.list}>
          {barriers.map(item => {
            const span = Math.hypot(item.p1[0] - item.p0[0], item.p1[1] - item.p0[1])
            return (
              <li key={item.id} className={styles.item}>
                <div className={styles.itemHead}>
                  <span className={styles.badge} data-kind={item.kind}>
                    {item.kind === 'door' ? '玻璃门' : '玻璃墙'}
                  </span>
                  <span className={styles.meta}>
                    {span.toFixed(1)} m · Z {item.z_min.toFixed(1)}–{item.z_max.toFixed(1)} m
                  </span>
                </div>
                {!map.readOnly && (
                  <div className={styles.itemActions}>
                    <button
                      type="button"
                      className={styles.switchButton}
                      disabled={!canMutate}
                      onClick={() => toggleKind(item)}
                    >
                      {item.kind === 'wall' ? '转为玻璃门' : '转为玻璃墙'}
                    </button>
                    <button
                      type="button"
                      className={styles.deleteButton}
                      disabled={!canMutate}
                      onClick={() => remove(item.id)}
                    >
                      删除
                    </button>
                  </div>
                )}
              </li>
            )
          })}
        </ul>
      )}

      {!map.readOnly && (
        <button
          type="button"
          className={styles.actionButton}
          disabled={!canMutate}
          onClick={() => setAdding(value => !value)}
        >
          {adding ? '收起' : '新增玻璃'}
        </button>
      )}

      {!map.readOnly && adding && (
        <form
          className={styles.form}
          onSubmit={event => {
            event.preventDefault()
            create()
          }}
        >
          <label className={styles.field}>
            类型
            <select
              aria-label="玻璃类型"
              value={draft.kind}
              onChange={event => setDraft({ ...draft, kind: event.currentTarget.value as GlassBarrierKind })}
            >
              <option value="wall">玻璃墙</option>
              <option value="door">玻璃门</option>
            </select>
          </label>
          <div className={styles.coords}>
            {([
              ['x0', '起点 X m'],
              ['y0', '起点 Y m'],
              ['x1', '终点 X m'],
              ['y1', '终点 Y m'],
              ['z_min', 'Z 下限 m'],
              ['z_max', 'Z 上限 m'],
            ] as const).map(([field, label]) => (
              <label key={field} className={styles.field}>
                {label}
                <input
                  type="number"
                  required
                  step="0.05"
                  value={Number.isFinite(draft[field]) ? draft[field] : ''}
                  onChange={event => setDraft({ ...draft, [field]: event.currentTarget.valueAsNumber })}
                />
              </label>
            ))}
          </div>
          <button type="submit" className={styles.actionButton} disabled={!canMutate || !draftValid}>
            保存
          </button>
        </form>
      )}

      {busy && <MapProgress stage="更新玻璃隔断" />}
    </details>
  )
}
