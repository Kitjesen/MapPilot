import { useEffect, useId, useRef, useState } from 'react'
import type { MemoryQuery, SightingPair } from '../../services/agentConversation.ts'
import { ChevronLeft, ChevronRight, Columns2, History, Maximize2, X } from 'lucide-react'
import styles from './MemoryTimeline.module.css'

type Rect = [number, number, number, number]
type Evidence = {
  site: string
  label: string
  colour?: string
  state: string
  first_snapshot_id?: string
  snapshot_id?: string
  review_snapshot_id?: string
  retained?: { detections: number; reviews: number; key_frames: number }
  last_occlusion?: { from_snapshot: string; blocked_snapshot: string; to_snapshot: string }
  object_position?: number[]
  change_window?: {
    after_ts: number
    by_ts: number
    support: string
    from_snapshot: string
    to_snapshot: string
  }
}
type Observation = Pick<Evidence, 'site' | 'state' | 'label' | 'colour'> & { box?: Rect | null }
type Photo = {
  ts: number
  sequence: number
  snapshot_id: string
  frame_size?: [number, number]
  image_rect: Rect
  events: Observation[]
  subjects?: Omit<Observation, 'state'>[]
  reviews?: { site: string; samples: Record<string, number> }[]
  archived: boolean
}
type Step = { photo: Photo; event: Observation }
type Detail = { label: string; colour: string; site: string; source: 'capture' | 'thumbnail'; size: [number, number] }
type Anchor = { photo: Pick<Photo, 'snapshot_id' | 'ts' | 'subjects'>; event: Observation }
type Focus = (step: Anchor) => void
type Relative = MemoryQuery['relative']
type Options = Omit<MemoryQuery, 'snapshot_id' | 'site' | 'relative'>
type Review = {
  anchor: Anchor
  relative: Relative
  options: Options
  cursors: string[]
  page?: Record<string, unknown>
  error?: string
}
type MemoryProps = {
  result: Record<string, unknown>
  lookup?: (query: MemoryQuery) => Promise<Record<string, unknown>>
  onReference?: (text: string, quote?: string) => void
  onCompare?: (pair: SightingPair) => void
  renderHistory?: (photo?: React.ReactNode) => React.ReactNode
}

const ranges: [Relative, string][] = [['before', '在此之前'], ['through', '截至这张'], ['after', '在此之后'], ['', '该处全部']]

const states: Record<string, string> = {
  seen: '检测到目标', surface: '表面相符', blocked: '视线受阻', partial: '仅部分可见',
  unknown: '深度缺失', unresolved: '变化待确认', clear: '原位置已空出', appearance_changed: '外观已改变',
}
const names: Record<string, string> = { cup: '杯子', mug: '马克杯', box: '箱子' }
const colours: Record<string, string> = { red: '红色', green: '绿色', blue: '蓝色' }

function timestamp(ts: number) {
  if (ts < 1_000_000_000) return `${ts.toFixed(3)} s`
  return new Date(Math.round(ts * 1000)).toLocaleString('zh-CN', {
    year: 'numeric', month: '2-digit', day: '2-digit', hourCycle: 'h23',
    hour: '2-digit', minute: '2-digit', second: '2-digit', fractionalSecondDigits: 3,
  })
}

function interval(seconds: number) {
  if (seconds < 60) return `${Number(seconds.toFixed(3))} 秒`
  if (seconds < 3600) return `${Number((seconds / 60).toFixed(1))} 分钟`
  if (seconds < 86400) return `${Number((seconds / 3600).toFixed(1))} 小时`
  return `${Number((seconds / 86400).toFixed(1))} 天`
}

function focusLabel({ photo, event }: Anchor) {
  const name = (colours[event.colour ?? ''] ?? '') + (names[event.label] ?? event.label)
  if (event.state !== 'seen') return `${name}原位置`
  if (photo.subjects?.length === 2) {
    const [a, b] = photo.subjects
    if (a.box && b.box && (a.box[2] <= b.box[0] || b.box[2] <= a.box[0])) {
      const left = a.box[0] < b.box[0] ? a : b
      return (left.site === event.site ? '画面左侧' : '画面右侧') + name
    }
  }
  return name
}

export function PhotoReference({ label, photo, site, onReference, children }: {
  label: string; photo: Pick<Photo, 'snapshot_id' | 'ts'>; site: string
  onReference: NonNullable<MemoryProps['onReference']>; children: string
}) {
  const quote = `${label} · ${timestamp(photo.ts)}\nsnapshot_id=${photo.snapshot_id}，site=${site}，ts=${photo.ts}`
  return <button type="button" className={styles.compare} title="引用这件物品，保留当前输入"
    onClick={() => onReference('我说的是这只。', quote)}>{children}</button>
}

function memoryReference(anchor: Anchor) {
  const { photo, event } = anchor
  const source = `${timestamp(photo.ts)}，snapshot_id=${photo.snapshot_id}，site=${event.site}`
  return `我选中的是${focusLabel(anchor)}（${source}）。`
}

function sightingPair(a: Anchor, b: Anchor): SightingPair {
  return {
    target: a.event.label, snapshot_id: a.photo.snapshot_id, site: a.event.site,
    other_snapshot_id: b.photo.snapshot_id, other_site: b.event.site,
  }
}

function pairReference(first: Anchor, second: Anchor) {
  return `我选中了两次目击。\n① ${focusLabel(first)}（${timestamp(first.photo.ts)}，snapshot_id=${first.photo.snapshot_id}，site=${first.event.site}）` +
    `\n② ${focusLabel(second)}（${timestamp(second.photo.ts)}，other_snapshot_id=${second.photo.snapshot_id}，other_site=${second.event.site}）`
}

export type OperatorNote = {
  id: string
  content: string
  updated_at: number
  visual_refs: {
    map_id: string
    map_content_epoch: number
    identity_relation?: 'same' | 'different'
    views: (Pick<Photo, 'snapshot_id' | 'ts'> & { site: string; label: string; box: Rect })[]
  }
}

export function SightingNote({ note, onReference }: { note: OperatorNote; onReference?: MemoryProps['onReference'] }) {
  const { views, map_id, map_content_epoch } = note.visual_refs
  const cite = () => {
    const selected = views.map(v => ({ photo: v, event: { site: v.site, state: 'seen', label: v.label } }))
    const refs = selected.length === 2 ? pairReference(selected[0], selected[1]) : memoryReference(selected[0])
    onReference?.(`我想核对这条历史说明（memory_id=${note.id}）。\n${refs}`)
  }
  return <section className={styles.timeline} aria-label="操作者对照片的说明">
    <header><History size={16} /><strong>操作者说明</strong><small>记录于 {timestamp(note.updated_at)}</small></header>
    {note.visual_refs.identity_relation && <strong>{note.visual_refs.identity_relation === 'same' ? '同一件物品' : '不同的两件物品'}</strong>}
    <p className={styles.statement}>{note.content}</p>
    <div className={styles.citations}>
      {views.map((v, i) => <div key={i} title={v.site}>
        <b>{names[v.label] ?? v.label} · {v.snapshot_id}</b> <time>{timestamp(v.ts)}</time>
        <small>原图区域 ({v.box[0]}, {v.box[1]}) 至 ({v.box[2]}, {v.box[3]})</small>
      </div>)}
    </div>
    <p className={styles.note}>{map_id && `地图 ${map_id} · 版本 ${map_content_epoch}。`}仅适用于所引目击。此消息保留当时的说明，后续更正请重新查询。</p>
    {onReference && <button type="button" className={styles.compare} onClick={cite}>引用这条说明</button>}
  </section>
}

function caption({ photo, event }: Step, evidence: Evidence) {
  if (event.state === 'seen' && evidence.first_snapshot_id !== evidence.snapshot_id) {
    if (photo.snapshot_id === evidence.first_snapshot_id) return '首次检测'
    if (photo.snapshot_id === evidence.snapshot_id) return '最后检测'
  }
  return states[event.state] ?? '记录画面'
}

function depthCaption({ photo, event }: Step) {
  const samples = photo.reviews?.find(review => review.site === event.site)?.samples
  if (!samples) return ''
  const labels: Record<string, string> = {
    surface: '相符', blocked: '受阻', through: '看穿原表面', unknown: '深度无效', outside: '在画面外',
  }
  return Object.entries(samples).map(([key, count]) => `${count} 点${labels[key]}`).join('，')
}

function distanceNote(result: Record<string, unknown>) {
  const comparison = result.comparison as { kind: string; distance_m: number } | undefined
  if (!comparison) return ''
  const distance = comparison.distance_m
  const span = distance < 0.01 ? '测得的位置很接近' : `两处观测相距约 ${Number(distance.toFixed(2))} 米`
  if (comparison.kind === 'co_visible') return `同一画面中有两个目标，${span}。`
  return `原位置空出后又检测到同类，${span}。无法确定是同一件物品。`
}

function explanation(evidence: Evidence) {
  const window = evidence.change_window
  if (window) {
    const span = interval(window.by_ts - window.after_ts)
    if (evidence.state === 'appearance_changed') return `两次检测相隔 ${span}，外观发生变化。仅凭颜色无法判断是否更换了物体。`
    if (window.support === 'surface') return `从表面相符到确认空位，相隔 ${span}。深度只能说明当时有相符表面，无法确认物体身份。`
    return `从最后检测到确认空位，相隔 ${span}。无法确定具体移走时间或去向。`
  }
  if (evidence.state === 'seen' && evidence.last_occlusion) {
    const gap = evidence.last_occlusion
    return `${gap.blocked_snapshot} 中视线受阻。${gap.from_snapshot} 和 ${gap.to_snapshot} 在同一位置都有检测，无法确定遮挡前后是同一件物品。`
  }
  if (evidence.state === 'seen') return '检测结果仅代表拍摄时的画面。'
  if (evidence.state === 'surface') return '深度与原位置的表面相符，尚未重新识别到物体。'
  if (evidence.state === 'clear' || evidence.state === 'appearance_changed') return '这段记录缺少变化前的证据，无法确定变化区间。'
  return '这次复查没有看清原位置，无法判断物体是否已离开。'
}

function Picture({ step, imageId, mark = true }: { step: Step; imageId: string; mark?: boolean }) {
  const { photo, event } = step
  const [x, y, width, height] = photo.image_rect
  const [w, h] = photo.frame_size ?? [width, height]
  const box = mark && photo.frame_size && event.box
  return (
    <svg aria-hidden="true" className={styles.picture} viewBox={photo.image_rect.join(' ')}
      preserveAspectRatio="none" style={{ aspectRatio: `${w} / ${h}` }}>
      <use href={`#${imageId}`} />
      {box && <rect className={styles.outline} data-detection={event.state === 'seen'}
        x={x + box[0] * width / w} y={y + box[1] * height / h}
        width={(box[2] - box[0]) * width / w} height={(box[3] - box[1]) * height / h} />}
    </svg>
  )
}

function Targets({ photo, pick, sheet, selected }: {
  photo: Photo; pick: Focus; sheet?: [number, number]; selected?: string
}) {
  if (!photo.frame_size || !photo.subjects?.length) return null
  const [w, h] = photo.frame_size
  const [x, y, width, height] = sheet ? photo.image_rect : [0, 0, w, h]
  const [sw, sh] = sheet ?? [w, h]
  return photo.subjects.map((item, i) => {
    const box = item.box
    if (!box) return null
    const title = `追问 ${photo.snapshot_id} 中的${colours[item.colour ?? ''] ?? ''}${names[item.label] ?? item.label} · 框 ${i + 1}`
    return <button key={item.site} type="button" className={styles.target} data-selected={selected === item.site}
      title={title} aria-label={title} style={{
        left: `${100 * (x + box[0] * width / w) / sw}%`,
        top: `${100 * (y + box[1] * height / h) / sh}%`,
        width: `${100 * (box[2] - box[0]) * width / w / sw}%`,
        height: `${100 * (box[3] - box[1]) * height / h / sh}%`,
      }} onClick={() => pick({ photo, event: { ...item, state: 'seen' } })} />
  })
}

function Episode({ steps, evidence, imageId, pick, onReference, onCompare }: {
  steps: Step[]; evidence: Evidence; imageId: string; pick?: Focus
  onReference?: MemoryProps['onReference']
  onCompare?: MemoryProps['onCompare']
}) {
  const window = evidence.change_window ?? (evidence.state === 'seen' ? evidence.last_occlusion : undefined)
  const before = steps.findIndex(step => step.photo.snapshot_id === window?.from_snapshot)
  const after = steps.findIndex(step => step.photo.snapshot_id === window?.to_snapshot)
  const pair = before >= 0 && after >= 0
  const [compare, setCompare] = useState(pair)
  const [index, setIndex] = useState(steps.length - 1)
  const dialog = useRef<HTMLDialogElement>(null)
  const current = steps[index]
  const earlier = !compare && current.photo.snapshot_id !== (evidence.review_snapshot_id ?? evidence.snapshot_id)
  const shown = earlier ? { ...evidence, state: current.event.state, change_window: undefined, last_occlusion: undefined } : evidence
  const stepName = (step: Step) => `第 ${step.photo.sequence} 帧 · ${caption(step, evidence)}`
  const move = (offset: number) => {
    setIndex(i => Math.max(0, Math.min(steps.length - 1, i + offset)))
    setCompare(false)
  }
  return (
    <div onKeyDown={event => {
      if (event.key === 'ArrowLeft' || event.key === 'ArrowRight') {
        event.preventDefault()
        move(event.key === 'ArrowLeft' ? -1 : 1)
      }
    }}>
      <div className={styles.heading}>
        <strong>{earlier && '当时 · '}{states[shown.state]}</strong>
        {pair && <button type="button" className={styles.compare} aria-pressed={compare}
          onClick={() => setCompare(!compare)}><Columns2 size={14} />{evidence.change_window ? '前后对照' : '遮挡前后'}</button>}
      </div>
      <p className={styles.note}>{explanation(shown)}</p>
      <div className={styles.photos} data-compare={compare} aria-live="polite">
        {(compare ? [before, after] : [index]).map(i => {
          const step = steps[i]
          return <figure key={step.photo.snapshot_id}>
            <div className={styles.canvas}>
              <button type="button" aria-label={`放大${stepName(step)}`} className={styles.zoom} onClick={() => {
                setIndex(i)
                dialog.current?.showModal()
              }}>
                <Picture step={step} imageId={imageId} />
                <Maximize2 size={14} />
              </button>
              {pick && <Targets photo={step.photo} pick={pick} selected={evidence.site} />}
            </div>
            <figcaption>
              {pick && <button type="button" className={styles.pick} aria-label={`按 ${step.photo.snapshot_id} 追问这处位置`}
                onClick={() => pick(step)}>按图追问</button>}
              <b>{caption(step, evidence)}</b> · {step.photo.snapshot_id}{step.photo.archived && ' · 存档'}
              <time>{timestamp(step.photo.ts)}</time>
              {depthCaption(step)}
            </figcaption>
          </figure>
        })}
      </div>
      {steps.length > 1 && <div className={styles.strip} role="group" aria-label="按拍摄时间查看"
        style={{ '--count': steps.length, '--compact': steps.length === 4 ? 2 : Math.min(steps.length, 3) } as React.CSSProperties}>
        {steps.map((step, i) => <button type="button" key={step.photo.snapshot_id} aria-label={stepName(step)}
          aria-pressed={compare ? i === before || i === after : i === index} onClick={() => { setCompare(false); setIndex(i) }}>
          <Picture step={step} imageId={imageId} mark={false} />
          <span>{caption(step, evidence)}</span>
        </button>)}
      </div>}
      {compare && (onReference || onCompare) && steps[before].event.state === 'seen' && steps[after].event.state === 'seen' &&
        steps[before].event.box && steps[after].event.box && <div className={styles.planButtons}>
          {onCompare && <button type="button" className={styles.compare}
            onClick={() => onCompare(sightingPair(steps[before], steps[after]))}>核对这两次目击</button>}
          {onReference && <button type="button" className={styles.compare}
            title="把这两次目击一起放入追问草稿" onClick={() => onReference(pairReference(steps[before], steps[after]))}>
            引用前后两张</button>}
        </div>}
      <div className={styles.legend}>
        {steps.some(s => s.event.box && s.photo.frame_size && s.event.state === 'seen') && <span>检测框</span>}
        {steps.some(s => s.event.box && s.photo.frame_size && s.event.state !== 'seen') && <span data-review>旧址采样区</span>}
        {evidence.object_position && <small>地图坐标 ({evidence.object_position.map(v => v.toFixed(2)).join(', ')}) m</small>}
      </div>
      <dialog className={styles.viewer} ref={dialog} aria-label="放大历史画面">
        <div className={styles.heading}>
          <strong>{stepName(current)}</strong>
          <button type="button" aria-label="关闭大图" onClick={() => dialog.current?.close()}><X size={20} /></button>
        </div>
        <Picture step={current} imageId={imageId} />
        <div className={styles.controls}>
          <button type="button" aria-label="上一张" disabled={index === 0} onClick={() => move(-1)}><ChevronLeft size={18} /></button>
          <span>{timestamp(current.photo.ts)} · {current.photo.snapshot_id}
            {current.event.state !== 'seen' && <small>{depthCaption(current)}</small>}
          </span>
          <button type="button" aria-label="下一张" disabled={index === steps.length - 1} onClick={() => move(1)}><ChevronRight size={18} /></button>
        </div>
      </dialog>
    </div>
  )
}

type Match = Pick<Photo, 'ts' | 'snapshot_id'> & {
  match: Detail & { box: Rect }
  image_score: number
  distance_m?: number
  site_status?: { state: string; snapshot_id: string; ts: number }
}
type Candidates = {
  reference: Match & { co_visible: string[]; relative: Relative }
  views: Match[]
  exclude_sites: string[]
  image_data_urls: string[]
  total_sites: number
  next_after?: string
  since?: number
  as_of?: number
}

function CandidateList({ page, refine, open, onReference, onCompare }: {
  page: Candidates
  onReference?: MemoryProps['onReference']
  onCompare?: MemoryProps['onCompare']
  refine?: (anchor: Anchor, relative: Relative, options: Options) => void
  open?: (anchor: Anchor) => void
}) {
  const { reference, views, image_data_urls: images, exclude_sites: skipped } = page
  const anchor = (item: Match): Anchor => ({ photo: item, event: { ...item.match, state: 'seen' } })
  const search = (relative: Relative, exclude = skipped, after?: string) => {
    refine?.(anchor(reference), relative, { similar: true, exclude_sites: exclude, after })
  }
  const whole = page.since != null || page.as_of != null ? '时段内全部' : '全部时间'
  const choices: [Relative, string][] = [['before', '更早的记录'], ['', whole], ['after', '更晚的记录']]
  return <div className={styles.candidates}>
    {refine && <div role="group" className={styles.ranges} aria-label="筛选相似记录" data-search>
      {choices.map(([value, title]) => <button type="button" key={value} aria-pressed={reference.relative === value}
        onClick={() => search(value)}>{title}</button>)}
    </div>}
    <p className={styles.note}>相似度只用于排列候选，无法确认是同一件物品。
      {reference.co_visible.length > 0 && `已排除与参照物同框的 ${reference.co_visible.length} 条记录。`}</p>
    <div className={styles.examples}>
      {[reference, ...views].map((item, i) => (
        <figure key={item.match.site} data-reference={i === 0}>
          <img src={images[i]} alt={(i === 0 ? '参照物' : `候选 ${i}`) + '局部照片'} />
          <figcaption>
            <strong>{i ? `候选 ${i} · ${item.image_score.toFixed(3)}` : '参照物'}</strong>
            <span>{focusLabel(anchor(item))} · {item.snapshot_id}</span>
            <time>{timestamp(item.ts)}</time>
            <span>{item.match.source === 'capture' ? '采集时裁切' : '从缩略图裁切'} · {item.match.size.join(' × ')}</span>
            {item.distance_m != null && <span>{item.distance_m < 0.01 ? '与参照位置很接近'
              : `与参照位置相距约 ${Number(item.distance_m.toFixed(2))} 米`}</span>}
            {item.site_status && <span>范围内最后记录 · {states[item.site_status.state]} · {item.site_status.snapshot_id}</span>}
          </figcaption>
          {open && <button type="button" className={styles.compare}
            onClick={() => open(anchor(item))}>{i ? '查这条记录' : '查原位置'}</button>}
          {i > 0 && onCompare && <button type="button" className={styles.compare}
            aria-label={`核对参照物和候选 ${i}`} onClick={() => onCompare(sightingPair(anchor(reference), anchor(item)))}>
            核对身份</button>}
          {i > 0 && onReference && <button type="button" className={styles.compare}
            aria-label={`引用参照物和候选 ${i}`} title="把参照物和这条候选一起放入追问草稿"
            onClick={() => onReference(pairReference(anchor(reference), anchor(item)))}>引用这两张</button>}
          {i > 0 && refine && <button type="button" className={styles.reject}
            aria-label={`排除候选 ${i}`} onClick={() => search(reference.relative, [...skipped, item.match.site])}>排除这条</button>}
        </figure>
      ))}
    </div>
    {!views.length && <p className={styles.note}>这个范围里没有其他可比的记录，无法由此判断物体的去向。</p>}
    {refine && <div className={styles.controls}>
      {skipped.length > 0 && <button type="button" className={styles.compare}
        onClick={() => search(reference.relative, [])}>恢复已排除的 {skipped.length} 条</button>}
      {page.next_after && <button type="button" className={styles.compare}
        onClick={() => search(reference.relative, skipped, page.next_after)}>下一组候选</button>}
    </div>}
  </div>
}

export function MemoryTimeline({ result, lookup, onReference, onCompare, renderHistory }: MemoryProps) {
  const imageId = useId()
  const [site, setSite] = useState('')
  const [review, setReview] = useState<Review | null>(null)
  const [previous, setPrevious] = useState<Review | null>(null)
  const since = typeof result.since === 'number' ? result.since : undefined
  const asOf = typeof result.as_of === 'number' ? result.as_of : undefined
  const period = [since != null && `从 ${timestamp(since)}`, asOf != null && `截至 ${timestamp(asOf)}`].filter(Boolean).join('，')
  const request = (anchor: Anchor, relative: Relative, options: Options = {}, cursors: string[] = []) => {
    setReview({ anchor, relative, cursors, options: { ...options, since: options.detail ? undefined : since, as_of: asOf } })
  }
  useEffect(() => {
    if (!lookup || !review || review.error || (review.page && !review.page.indexing)) return
    const { anchor, relative, options } = review
    let active = true
    const timer = setTimeout(async () => {
      try {
        const page = await lookup({ snapshot_id: anchor.photo.snapshot_id, site: anchor.event.site, relative, ...options })
        if (active) setReview({ ...review, page })
      } catch (error) {
        if (active) setReview({ ...review, error: error instanceof Error ? error.message : '无法读取这处记录。' })
      }
    }, review.page?.indexing ? 1000 : 0)
    return () => { active = false; clearTimeout(timer) }
  }, [lookup, review])
  const pick: Focus | undefined = lookup ? step => { void request(step, 'through') } : undefined
  const page = review ? review.page : result
  const indexing = page?.indexing as { ready: number; total: number } | undefined
  const busy = Boolean(review && (!review.page || indexing) && !review.error)
  const photos = (page?.views ?? []) as Photo[]
  const records = (page?.evidence ?? []) as Evidence[]
  const url = typeof page?.image_data_url === 'string' && page.image_data_url.startsWith('data:image/jpeg;base64,') ? page.image_data_url : ''
  const [width, height] = (page?.sheet_size ?? []) as number[]
  const detail = page?.detail as Detail | undefined
  const candidates = page?.candidates === true ? page as unknown as Candidates : null
  if (!review && !result.timeline && !detail && !candidates && !indexing && renderHistory) {
    if (!pick || !url || !photos.some(v => v.frame_size && v.subjects?.some(subject => subject.box))) return renderHistory()
    const [w, h] = photos.length === 1 && photos[0].frame_size ? photos[0].frame_size : [width, height]
    return renderHistory(<>
      <div className={styles.sheet} style={{ maxWidth: `${280 * w / h}px` }}>
        <img src={url} alt="机器人历史画面" style={{ aspectRatio: `${w} / ${h}` }} />
        {photos.map(photo => <Targets key={photo.snapshot_id} photo={photo} pick={pick} sheet={[width, height]} />)}
      </div>
      <p className={styles.hint}>{period && `原回答时段为${period}。`}点选框内物体，查看这处位置的前后记录。</p>
    </>)
  }
  const sites = [...new Set(photos.flatMap(photo => photo.events?.map(event => event.site) ?? []))]
  const episodes = sites.map(id => records.find(row => row.site === id)).filter(row => row !== undefined)
  const selected = episodes.find(e => e.site === site) ?? episodes.find(e => e.change_window) ?? episodes[0]
  const labels = new Map<string, string>()
  if (episodes.length === 2) {
    const pair = photos.find(p => p.events.length === 2 && p.events.every(e => e.state === 'seen' && e.box))
    if (pair) {
      const [left, right] = [...pair.events].sort((a, b) => a.box![0] - b.box![0])
      if (left.box![2] <= right.box![0]) {
        labels.set(left.site, '同框左侧')
        labels.set(right.site, '同框右侧')
      }
    } else if (episodes[0].colour !== episodes[1].colour) {
      for (const e of episodes) if (e.colour) labels.set(e.site, colours[e.colour])
    }
  }
  const cite = onReference && ((text: string) => {
    const pivot = candidates?.reference.snapshot_id ?? review?.anchor.photo.snapshot_id
    const relative = candidates?.reference.relative ?? review?.relative
    const when = relative === 'before' ? `${pivot} 之前（不含该张）` : relative === 'after'
      ? `${pivot} 之后（不含该张）` : relative === 'through' ? `截至 ${pivot}（含该张）` : ''
    const scope = [period, when].filter(Boolean).join('，')
    const rejected = candidates?.exclude_sites
    onReference(text + (scope ? `\n本次查看的范围为${scope}。` : '') +
      (rejected?.length ? `\n本次找相似记录时，排除 ${rejected.join('、')}。` : ''))
  })
  const referenceButton = (anchor: Anchor) => onReference && (anchor.event.state === 'seen'
    ? <PhotoReference label={focusLabel(anchor)} photo={anchor.photo} site={anchor.event.site}
      onReference={onReference}>带入追问</PhotoReference>
    : <button type="button" onClick={() => cite?.(memoryReference(anchor))}>带入追问</button>)
  const retained = selected?.retained
  const expanded = page?.all_frames === true
  const spatial = page && distanceNote(page)
  const steps = photos.flatMap(photo => photo.events?.filter(e => e.site === selected?.site).map(event => ({ event, photo })) ?? [])
  return (
    <section className={styles.timeline} aria-label={candidates ? '相似记录候选' : detail ? '物体局部照片' : '历史画面时间线'}>
      <header>
        <History size={16} /><strong>{candidates || indexing ? '相似记录' : detail ? '物体细节' : '画面时间线'}</strong>
        {selected && <span>{colours[selected.colour ?? '']}{names[selected.label] ?? selected.label}</span>}
        {candidates && <small>共 {candidates.total_sites} 条候选</small>}
        {page && !detail && !candidates && !indexing && <small>本页 {steps.length} 张{Number(page.total_frames) > steps.length && ` / 本次查询共 ${page.total_frames} 张`}</small>}
      </header>
      {period && <p className={styles.note}>原回答时段为{period}。追问沿用这个时段。</p>}
      {review && <div className={styles.reference} aria-busy={busy}>
        <div className={styles.heading}>
          <span><b>{focusLabel(review.anchor)}</b> · {review.anchor.photo.snapshot_id}<br />{timestamp(review.anchor.photo.ts)}</span>
          {review.anchor.event.state === 'seen' && review.anchor.event.box && <>
            <button type="button" disabled={busy} aria-pressed={Boolean(review.options.detail)}
              onClick={() => void request(review.anchor, '', { detail: true })}>看物体细节</button>
            {!candidates && (result.region_search === true || result.candidates === true || page?.region_search === true) &&
              <button type="button" disabled={busy} onClick={() => {
                setPrevious(null)
                void request(review.anchor, '', { similar: true })
              }}>找相似记录</button>}
          </>}
          {page && !indexing && referenceButton(review.anchor)}
          {previous && <button type="button" disabled={busy} onClick={() => { setReview(previous); setPrevious(null) }}>回到候选</button>}
          <button type="button" onClick={() => { setReview(null); setPrevious(null) }}>回原回答</button>
        </div>
        {!candidates && <div className={styles.ranges} role="group" aria-label="选择参照照片前后的时间范围">
          {ranges.map(([value, label]) => <button type="button" disabled={busy} key={value}
            aria-pressed={!review.options.detail && !review.options.similar && value === review.relative}
            onClick={() => void request(review.anchor, value, { all_frames: expanded })}>{period && !value ? '时段内全部' : label}</button>)}
        </div>}
      </div>}
      {indexing ? <div role="status" className={styles.note}>
        {review ? '正在准备局部照片' : '原回答生成时仍在准备局部照片'} · {indexing.ready} / {indexing.total} 张
        {!review && lookup && <button type="button" className={styles.compare} onClick={() => {
          const ref = result.reference as Candidates['reference']
          request({ photo: ref, event: { ...ref.match, state: 'seen' } }, ref.relative, {
            similar: true, exclude_sites: result.exclude_sites as string[], after: result.after as string,
          })
        }}>查看最新结果</button>}
      </div> : busy ? <p role="status" className={styles.note}>正在查询这处位置的记录…</p>
        : review?.error ? <p role="alert" className={styles.note}>{review.error}</p>
        : candidates ? <CandidateList page={candidates} refine={lookup && request} onReference={cite} onCompare={onCompare}
          open={lookup && (anchor => { setPrevious(review); void request(anchor, '') })} />
        : detail ? <figure className={styles.detail}>
          <img src={url} alt={`${names[detail.label] ?? detail.label}局部照片`} />
          <figcaption>
            <strong>{colours[detail.colour]}{names[detail.label] ?? detail.label}</strong>
            <span>{detail.source === 'capture' ? '采集时裁切' : '从历史缩略图裁切'} · {detail.size.join(' × ')} 像素</span>
            <span>{photos[0].snapshot_id} · {timestamp(photos[0].ts)}</span>
            {!review && referenceButton({ photo: photos[0], event: { ...detail, state: 'seen' } })}
          </figcaption>
        </figure>
        : !selected ? <p className={styles.note}>{review
          ? '所选时段没有这处位置的留存记录，无法由此判断物体是否在场。'
          : '这段时间没有可核对的位置记录。可以按画面内容搜图。'}</p> : <>
        {spatial && <p className={styles.note}>{spatial}</p>}
        {episodes.length > 1 && <div className={styles.tabs} role="group" aria-label="选择记录">
          {episodes.map((e, i) => <button type="button" key={e.site} aria-pressed={e === selected}
            onClick={() => setSite(e.site)}>{labels.get(e.site) ?? `记录 ${i + 1}`} · {states[e.state]}</button>)}
        </div>}
        {retained && <div className={styles.coverage}>
          <span>此处留存 {retained.detections} 次检测、{retained.reviews} 次复查</span>
          {lookup && (expanded || retained.key_frames < retained.detections + retained.reviews) &&
            <button type="button" className={styles.compare} aria-pressed={expanded} onClick={() => {
              const origin = result.reference as { snapshot_id: string; ts: number; relative: Relative } | undefined
              const anchor = review?.anchor ?? (origin?.relative ? {
                photo: origin, event: { site: selected.site, state: 'reference', label: selected.label, colour: selected.colour },
              } : steps[0])
              request(anchor, review?.relative ?? origin?.relative ?? '', { all_frames: !expanded })
            }}>{expanded ? '只看关键帧' : '展开全部留图'}</button>}
        </div>}
        {url ? <>
          <svg width="0" height="0" aria-hidden="true" className={styles.source}>
            <defs><image id={imageId} href={url} width={width} height={height} /></defs>
          </svg>
          <Episode key={selected.site + steps.map(step => step.photo.snapshot_id).join('/')}
            evidence={selected} imageId={imageId} steps={steps} pick={pick} onReference={cite} onCompare={onCompare} />
        </> : <p className={styles.note}>{explanation(selected)} 暂无可显示的照片。</p>}
        {review && (review.cursors.length > 0 || typeof page?.next_after === 'string') ? <div className={styles.controls}>
          {review.cursors.length > 0 && <button className={styles.compare} type="button"
            onClick={() => request(review.anchor, review.relative, { ...review.options, after: review.cursors.at(-1) },
              review.cursors.slice(0, -1))}>上一页照片</button>}
          {typeof page?.next_after === 'string' && <button className={styles.compare} type="button"
            onClick={() => request(review.anchor, review.relative, { ...review.options, after: String(page.next_after) },
              [...review.cursors, review.options.after ?? ''])}>下一页照片</button>}
        </div> : !review && typeof page?.next_after === 'string' && <p className={styles.more}>还有后续照片，可以继续询问下一页。</p>}
      </>}
    </section>
  )
}
