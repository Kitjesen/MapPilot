import { useEffect, useRef, useState } from 'react'
import { Check, RotateCw } from 'lucide-react'
import { cancelFollowTask, confirmFollowTarget, getFollowSelection, getFollowTask, type FollowSelection } from '../../services/api'
import type { FollowTaskRef } from '../../types'
import styles from './FollowSelectionCard.module.css'

const reasons: Record<string, string> = {
  waiting_selection_image: '等待新的相机画面', target_not_visible: '人员已离开画面，请刷新重选',
  selection_stale: '画面已失效，请刷新重选', selection_target_invalid: '请选择画面中的人员',
  person_not_verified: '该目标尚未通过真人核验', follow_task_not_active: '这次跟随已结束',
  product_session_mismatch: '机器人会话已变化', follow_task_not_found: '找不到这次跟随任务',
  follow_blocked_in_map_mode: '请先退出建图模式', follow_blocked_in_explore_mode: '请先停止探索任务',
  mode_switch_in_progress: '模式切换中', map_save_in_progress: '正在保存地图',
  recording_in_progress: '正在录制数据',
}

export function FollowSelectionCard({ task }: { task: FollowTaskRef }) {
  const [view, setView] = useState<FollowSelection | null>(null)
  const [selected, setSelected] = useState('')
  const [busy, setBusy] = useState(false)
  const [error, setError] = useState('')
  const [revision, setRevision] = useState(0)
  const [comparison, setComparison] = useState<'original' | 'filtered'>('filtered')
  const [inspected, setInspected] = useState('')
  const latest = useRef<FollowSelection | null>(null)
  const root = useRef<HTMLElement>(null)
  const { follow_task_id, product_session_id } = task
  useEffect(() => {
    let live = true
    let timer: ReturnType<typeof setTimeout>
    latest.current = null
    const poll = async () => {
      try {
        const ref = { follow_task_id, product_session_id }
        const previous = latest.current
        const next: FollowSelection = previous?.review_state === 'ready' || previous?.review_state === 'unavailable'
          ? { ...previous, ...await getFollowTask(ref) }
          : await getFollowSelection(ref, previous === null && revision > 0)
        if (!live) return
        latest.current = next
        setError('')
        setView(next)
        setSelected(value => value || (next.candidates?.some(candidate => candidate.target_id === next.suggested_target_id
          && (next.review_state === 'unavailable' ? candidate.kind !== 'non_person' : candidate.kind === 'person'))
          ? next.suggested_target_id! : ''))
        if (!next.found || next.terminal || next.confirmation_required === false) return
      } catch (failure) {
        if (!live) return
        setError(failure instanceof Error ? failure.message : String(failure))
      }
      timer = setTimeout(poll, 1500)
    }
    void poll()
    return () => { live = false; clearTimeout(timer) }
  }, [follow_task_id, product_session_id, revision])

  const pending = view?.found && !view.terminal && view.state !== 'cancelling' && view.confirmation_required === true
  const reviewed = view?.review_state === 'ready'
  const unreviewed = view?.review_state === 'unavailable'
  const selectable = reviewed || unreviewed
  useEffect(() => {
    if (pending && selectable && view?.image) root.current?.scrollIntoView({ block: 'nearest' })
  }, [pending, selectable, view?.image])
  const candidates = (view?.candidates ?? []).map((item, index) => ({ ...item, number: index + 1 }))
  const excluded = selectable ? candidates.filter(item => item.kind === 'non_person') : []
  const retained = selectable ? candidates.filter(item => item.kind !== 'non_person') : []
  const visible = comparison === 'original' ? candidates : retained
  const chosen = view?.confirmed_target_id || selected
  const canConfirmSelection = (item: { target_id: string; kind?: string }) =>
    item.target_id === selected && (unreviewed ? item.kind !== 'non_person' : item.kind === 'person')
  const act = async (cancel: boolean) => {
    if (busy || !pending) return
    setBusy(true); setError('')
    try {
      const receipt = cancel ? await cancelFollowTask(task) : await confirmFollowTarget(task, selected, view!.observation_sequence!)
      if (receipt.accepted !== true) throw new Error(reasons[receipt.reason ?? ''] ?? receipt.reason ?? '请求未接受')
      const actual = await getFollowTask(task)
      setView(previous => previous ? { ...previous, ...actual } : actual)
    } catch (failure) { setError(failure instanceof Error ? failure.message : String(failure)) }
    finally { setBusy(false) }
  }
  const title = view?.terminal ? '选人已结束' : view?.state === 'cancelling' ? '正在取消'
    : view?.confirmation_required === false ? '已确认跟踪人员'
    : view?.review_state === 'reviewing' ? '正在核验候选' : '确认跟踪对象'
  return <section ref={root} className={styles.card} data-follow-review aria-label="选人确认卡片">
    <header><strong>{title}</strong><span>{chosen ? `人员 ${candidates.find(item => item.target_id === chosen)?.number ?? '—'}` : '选中后确认'}</span></header>
    {view?.image && <div className={styles.comparison} role="group" aria-label="筛选前后对比">
      <button type="button" aria-pressed={comparison === 'original'} onClick={() => { setComparison('original'); setInspected('') }}>
        原始候选 <span>{candidates.length}</span></button>
      <button type="button" aria-pressed={comparison === 'filtered'} disabled={!selectable}
        onClick={() => { setComparison('filtered'); setInspected('') }}>过滤结果 <span>{selectable ? retained.length : '…'}</span></button>
      <span className={styles.reviewCount}>{reviewed ? `已排除 ${excluded.length}` : unreviewed ? '手动确认' : '正在核验'}</span>
    </div>}
    {view?.image && view.width && view.height ? <div className={styles.frame} style={{ aspectRatio: `${view.width} / ${view.height}` }}>
      <img src={view.image} alt="机器人相机中的候选人员" width={view.width} height={view.height} />
      {visible.map(candidate => <button key={candidate.target_id} type="button"
        className={styles.box} data-selected={comparison === 'filtered' && chosen === candidate.target_id}
        data-uncertain={comparison === 'filtered' && reviewed && candidate.kind !== 'person'} data-inspected={inspected === candidate.target_id}
        data-edge={candidate.bbox[2] / view.width! > .95 ? 'right' : undefined}
        disabled={comparison === 'original' || !pending || busy || !selectable || (reviewed && candidate.kind !== 'person')} aria-pressed={comparison === 'filtered' && chosen === candidate.target_id}
        aria-label={comparison === 'original' ? `原始候选 ${candidate.number}` : `选择人员 ${candidate.number}`}
        onClick={() => { setSelected(candidate.target_id); setError('') }}
        style={{ left: `${candidate.bbox[0] / view.width! * 100}%`, top: `${candidate.bbox[1] / view.height! * 100}%`,
          width: `${(candidate.bbox[2] - candidate.bbox[0]) / view.width! * 100}%`,
          height: `${(candidate.bbox[3] - candidate.bbox[1]) / view.height! * 100}%` }}>
        <span>{comparison === 'filtered' && chosen === candidate.target_id && <Check size={12} />}
          {comparison === 'original' ? `候选 ${candidate.number}` : (candidate.kind === 'person' || unreviewed) ? `人员 ${candidate.number}` : `待核实 ${candidate.number}`}</span>
      </button>)}
    </div> : view?.terminal || view?.confirmation_required === false ? null
      : <div className={styles.waiting}>{reasons[view?.reason ?? ''] ?? (view?.found === false ? '无法读取这次跟随' : '等待候选画面')}</div>}
    {excluded.length > 0 && <details className={styles.exclusions}>
      <summary>查看排除原因 <span>{excluded.length}</span></summary>
      <ul>{excluded.map(candidate => <li key={candidate.target_id}>
        <button type="button" aria-pressed={inspected === candidate.target_id} onClick={() => {
          setComparison('original'); setInspected(candidate.target_id)
        }}>候选 {candidate.number}<span>已排除</span></button>
        <span>{candidate.reason || '核验结果：非行人'}</span>
      </li>)}</ul>
    </details>}
    {pending && <footer>
      <button type="button" className={styles.confirm} disabled={comparison === 'original' || busy || !selectable || !retained.some(canConfirmSelection)}
        onClick={() => { void act(false) }}>{busy ? '正在提交…' : '确认跟踪'}</button>
      {comparison === 'original' && selectable && (
        <button type="button" disabled={busy} onClick={() => { setComparison('filtered'); setInspected('') }}>返回过滤结果</button>
      )}
      <button type="button" disabled={busy} onClick={() => { void act(true) }}>取消</button>
      <button type="button" className={styles.refresh} disabled={busy} onClick={() => {
        setSelected(''); setView(null); setError(''); setComparison('filtered'); setInspected(''); setRevision(value => value + 1)
      }}><RotateCw size={13} />刷新画面</button>
    </footer>}
    {(error || (pending && selectable && comparison === 'original') || (pending && unreviewed) || (reviewed && !retained.some(item => item.kind === 'person'))) &&
      <p role="status">{error || (pending && selectable && comparison === 'original' ? '请切回过滤结果确认' : unreviewed ? '请手动确认人员' : '暂未确认可跟随的人员')}</p>}
  </section>
}
