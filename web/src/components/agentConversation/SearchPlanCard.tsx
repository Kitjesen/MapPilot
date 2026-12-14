import { useState } from 'react'
import { History } from 'lucide-react'
import type { MemoryQuery, SightingPair } from '../../services/agentConversation.ts'
import { MemoryTimeline, PhotoReference } from './MemoryTimeline'
import styles from './MemoryTimeline.module.css'

type Subject = { snapshot_id: string; site: string }
type Location = Subject & {
  label: string; state: string; visits: number; detections: number; sessions: number
  has_region: boolean; review_snapshot_id?: string
  support?: { label: string; visits: number; examples: string[] }
}
type Receipt = { state: string; reason?: string; verdict?: string; snapshot_id?: string; purpose?: string }
type Plan = {
  target: string
  decision: { action: string; reason: string; arguments: Partial<Subject> & { question?: string; after?: string }; requires_authorization: boolean }
  candidates?: (Subject & { image_score: number })[]
  viewpoint?: Subject & { separation_deg: number; blocked_by: string; complement?: Subject & { separation_deg: number } }
  locations: Location[]
  sightings?: Subject[]
  multi_view?: { references: Subject[]; candidates: { site: string; snapshot_ids: string[]; scores: number[] }[] }
  feedback?: { id: string; relation: 'same' | 'different' }[]
  attempts: { attempt_id: string; instruction: string; events: Receipt[] }[]
}

const titles: Record<string, string> = {
  review_photo: '先看这次目击', review_change: '回看原位置的变化', review_history: '回看以前的照片',
  verify_on_site: '建议到现场复核', inspect_alternate_view: '建议换个视角复核', ask_user: '还需要你区分',
  compare_photos: '核对相似照片', show_co_visible_frame: '两个目标曾经同框',
}
const reasons: Record<string, string> = {
  multi_view_candidate: '按你认出的几张旧照查找，新候选的身份仍待核对。',
  previous_mismatch: '上次视觉复核与要求不符，建议改查另一条记录。',
  repeat_support: '这类物品经常出现在同一张桌子或架子上。', additional_candidates: '这页没有合适的候选，建议查看下一页。',
  repeat_visits: '多次经过时都看见过，建议先核对这条记录。', last_seen: '这是最近一次保留的目击。',
  previous_view_failed: '上次没能到达这个观察点。', site_changed: '原位置后来有变化。', no_labelled_sighting: '未找到带这个标签的直接目击。',
  historical_only: '历史照片无法确定此刻的位置。', more_recent_sighting: '同一位置有更新的照片。',
  visual_candidate: '按局部照片的相似度选出，身份仍待核对。', blocked: '原视线受阻。', partial: '之前只看见一部分。',
  unknown: '深度信息不足。', operator_same: '你曾指出两张照片里是同一件物品。', operator_different: '你曾指出它们是不同物品。',
  simultaneous_sightings: '这两个框来自同一次拍摄。', indexing: '请在索引完成后再看候选。',
}
const states: Record<string, string> = {
  requested: '收到任务', dispatched: '发出目标', accepted: '目标已受理', reached: '到达观察点', reviewed: '看图复核',
  confirmed: '当时已确认', preview_rejected: '路线预览未通过', rejected: '请求被拒', failed: '执行失败',
  mismatch: '目标不符', match: '外观相符', uncertain: '无法判定', unavailable: '无法复核', timeout: '复核超时',
  cancel_requested: '已申请取消', cancelled: '任务已取消', no_path: '未找到可行路线', no_reachable_view: '没有可达的观察点',
  superseded: '新指令已接手', interrupted: '查找中断', semantic_instruction_replaced: '原指令已被替换',
  semantic_planner_stopped: '语义规划器关闭', semantic_navigation_context_changed: '导航环境已切换',
  perception_context_changed: '感知来源已变化',
  seen: '见过', blocked: '视线受阻', partial: '部分可见', surface: '表面相符', unknown: '深度不足',
  clear: '原位置已空出', appearance_changed: '外观有变化',
}

export function SearchPlanCard({ result, lookup, onReference, onCompare }: {
  result: Record<string, unknown>
  lookup: (query: MemoryQuery) => Promise<Record<string, unknown>>
  onReference?: (text: string, quote?: string) => void
  onCompare?: (pair: SightingPair) => void
}) {
  const { target, decision, locations, sightings = [], attempts, viewpoint, multi_view: multi,
    feedback = [], candidates = [] } = result as Plan
  const [page, setPage] = useState<Record<string, unknown>>()
  const [preview, setPreview] = useState<{ subject: Subject; image?: string; ts?: number; error?: boolean }>()
  const [a, b] = sightings
  const lead = decision.arguments
  const selected = lead.snapshot_id ?? viewpoint?.snapshot_id
  const match = multi?.candidates.find(p => p.site === lead.site)
  const photos = [...sightings, ...(multi?.references ?? []),
    ...(match ? match.snapshot_ids.map(snapshot_id => ({ site: match.site, snapshot_id })) : []),
    ...(viewpoint ? [viewpoint] : []), ...(viewpoint?.complement ? [viewpoint.complement] : []),
    ...locations.filter(p => p.has_region)]
  if (lead.snapshot_id && lead.site) photos.unshift({ snapshot_id: lead.snapshot_id, site: lead.site })
  const unique = photos.filter((item, i) =>
    photos.findIndex(p => p.site === item.site && p.snapshot_id === item.snapshot_id) === i)
  const inspect = async (subject: Subject) => {
    setPreview({ subject })
    try {
      const reply = await lookup({ snapshot_id: subject.snapshot_id, site: subject.site, relative: '', detail: true })
      if (typeof reply.image_data_url !== 'string') throw new Error()
      const view = (reply.views as { ts: number }[])?.[0]
      setPreview({ subject, image: reply.image_data_url, ts: view?.ts })
    } catch {
      setPreview({ subject, error: true })
    }
  }
  const browse = async () => {
    setPage({ loading: true })
    try {
      setPage(await lookup({ snapshot_id: a.snapshot_id, site: a.site, relative: 'after', similar: true, after: lead.after }))
    } catch {
      setPage({ error: true })
    }
  }
  const draft = (same: boolean) => {
    onReference?.(`请记住我对这两次目击的判断。它们是${same ? '同一件物品' : '不同的两件物品'}。\n① snapshot_id=${a.snapshot_id}，site=${a.site}\n② other_snapshot_id=${b.snapshot_id}，other_site=${b.site}`)
  }
  return <section className={styles.timeline} aria-label="查找建议">
    <header><History size={16} /><strong>查找建议 · {target}</strong>
      <small>{decision.requires_authorization ? '移动需要授权 · 尚未执行' : '只读分析'}</small></header>
    <div className={styles.heading}><strong>{titles[decision.action] ?? '继续核对'}</strong>
      {selected && <span>{selected}</span>}</div>
    <p className={styles.note}>{decision.arguments.question ?? reasons[decision.reason]}
      {viewpoint && ` 相对 ${viewpoint.blocked_by} 的视线偏转约 ${viewpoint.separation_deg}°。`}
      {viewpoint?.complement && ` 可再对照 ${viewpoint.complement.snapshot_id}，两次视线相差约 ${viewpoint.complement.separation_deg}°。`}</p>
    {match && multi && <p className={styles.note}>
      {multi.references.length === 2 ? '两' : '三'}张参照图分别匹配到以下照片。
      {multi.references.map((ref, i) =>
        `${ref.snapshot_id} 与 ${match.snapshot_ids[i]} 的相似度为 ${match.scores[i].toFixed(3)}`).join('，')}。
    </p>}
    {candidates.length >= 2 && !lead.after && <p className={styles.note}>
      单图前两名的相似度相差 {(candidates[0].image_score - candidates[1].image_score).toFixed(5)}。可核对两张局部照片中的细节。
    </p>}
    {locations.length > 0 && <div className={styles.citations}>
      {locations.slice(0, 3).map(item => <div key={item.site} title={item.site}>
        <b>{item.snapshot_id} · {states[item.state] ?? item.state}</b>
        <small>{item.visits} 次到访 · {item.detections} 次检测</small>
        {item.support && <small title={item.support.examples.join('、')}>同一{item.support.label === 'desk' ? '张桌子' : '个支撑面'}上见过 {item.support.visits} 次</small>}
        {item.review_snapshot_id && <small>复看于 {item.review_snapshot_id}</small>}
      </div>)}
    </div>}
    {unique.length > 0 && <div className={styles.planButtons}>
      {unique.slice(0, multi ? multi.references.length * 2 : 4).map((p, i) => <button key={p.snapshot_id + p.site} type="button"
        className={styles.compare} disabled={!!preview && !preview.image && !preview.error}
        onClick={() => void inspect(p)}>{unique.some(q => q !== p && q.snapshot_id === p.snapshot_id)
          ? `看区域 ${i + 1} · ${p.snapshot_id}` : `查看 ${p.snapshot_id}`}</button>)}
    </div>}
    {a && !b && (candidates.length > 0 || decision.reason === 'indexing') && <div>
      <button type="button" className={styles.compare} disabled={!!page?.loading}
        onClick={() => page && !page.error ? setPage(undefined) : void browse()}>
        {page?.loading ? '正在读取候选…' : page && !page.error ? '收起候选' : lead.after ? '查看下一页候选' : '对照原图和候选'}
      </button>
      {page?.error === true && <p role="alert" className={styles.note}>当前无法读取这些候选。</p>}
      {page?.source === 'visual_history' && <MemoryTimeline result={page} lookup={lookup}
        onReference={onReference} onCompare={onCompare} />}
    </div>}
    {preview && <figure className={styles.detail} aria-live="polite">
      {preview.image && <img alt="选中的历史局部照片" src={preview.image} />}
      <figcaption>{preview.error ? '当前地图中无法读取这张照片' : preview.image ? preview.subject.snapshot_id : '正在读取照片…'}</figcaption>
      {onReference && preview.ts != null && <PhotoReference label={target}
        photo={{ snapshot_id: preview.subject.snapshot_id, ts: preview.ts }} site={preview.subject.site}
        onReference={onReference}>用它作参照</PhotoReference>}
      <button type="button" onClick={() => setPreview(undefined)}>收起</button>
    </figure>}
    {feedback.length > 0 && <p className={styles.note}>操作者说明 · {feedback.map(f => f.relation === 'same' ? '同一件' : '不同件').join('、')}</p>}
    {a && b && onReference && <div className={styles.planButtons}>
      <span>把判断写入草稿</span>
      <button type="button" className={styles.compare} onClick={() => draft(true)}>同一件</button>
      <button type="button" className={styles.compare} onClick={() => draft(false)}>不同件</button>
    </div>}
    {attempts.map(attempt => <details key={attempt.attempt_id} className={styles.pastAttempt}>
      <summary>{attempt.instruction} · {states[attempt.events.at(-1)!.state] ?? '上次经过'}</summary>
      <ol>{attempt.events.map((event, i) => <li key={i}>
        {states[event.state] ?? event.state}
        {event.snapshot_id && ` · ${event.snapshot_id}`}
        {event.verdict && ` · ${states[event.verdict] ?? event.verdict}`}
        {event.reason && ` · ${states[event.reason] ?? event.reason}`}
      </li>)}</ol>
    </details>)}
  </section>
}
