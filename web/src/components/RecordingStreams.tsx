import { useEffect, useState, type CSSProperties, type ReactNode } from 'react'
import { Activity, ArrowDownToLine, ChevronRight, Radio, Search } from 'lucide-react'
import { text, type Locale } from '../i18n'
import { fetchRecordingStreams } from '../services/api'
import type { RecordingLiveTopic, RecordingStreamsResponse, RecordingTopic } from '../types'
import styles from './RecordingStreams.module.css'
import { filterRecordingTopics, formatSampleAge, formatStreamBytes, formatStreamRate, streamFields, summarizeStreamUsage } from '../services/recordingStreams'
import { appendLiveTrace, liveFieldSamples, numericValues, preferredNumericField, type LiveNumericTrace } from '../services/recordingSeries'
import { RecordingPlot } from './RecordingPlot'

const GROUP_LABELS: Record<string, [string, string]> = {
  robot: ['Robot', '机器人'], sensors: ['Sensors', '传感器'],
  localization: ['Localization', '定位'], navigation: ['Navigation', '导航'], inspection: ['Inspection', '巡检'],
}
const GROUP_COLORS: Record<string, string> = {
  robot: '#3564e5', sensors: '#9abaff', localization: '#7586bf', navigation: '#80b5b1', inspection: '#bdc4d6',
}

function isDebugMode(): boolean {
  return typeof window !== 'undefined' && new URLSearchParams(window.location.search).get('debug') === '1'
}

export function RecordingStreamInspector({ topic, observation, rates, stale, locale, trace }: {
  topic: RecordingTopic
  observation: RecordingLiveTopic | undefined
  rates: number[]
  stale: boolean
  locale: Locale
  trace?: LiveNumericTrace
}) {
  const debugMode = isDebugMode()
  const [chosenField, setChosenField] = useState('')
  const fields = observation?.preview ? streamFields(observation.preview) : []
  const numeric = Object.keys(numericValues(observation?.preview))
  const field = numeric.includes(chosenField) ? chosenField : preferredNumericField(numeric)
  const samples = liveFieldSamples(trace, field)
  const traceEnd = samples.at(-1)?.t ?? 0
  const sampleStale = stale || observation?.last_sample_age_ms === null || (observation?.last_sample_age_ms ?? 0) > 3000
  const maximum = Math.max(1, ...rates)
  const points = rates.map((value, index) => `${(index / Math.max(1, rates.length - 1)) * 280},${42 - (value / maximum) * 34}`).join(' ')
  return <section className={styles.inspector} aria-label={text(locale, 'Stream fields', '数据流字段')}>
    <header className={styles.inspectorHeading}>
      <div><strong>{topic.label}</strong>{debugMode && <code>{topic.topic}</code>}</div>
      <span className={styles.liveLabel}><i data-live={!stale && !!observation?.rate_hz} />{stale ? text(locale, 'Unavailable', '未更新') : text(locale, 'Read only', '只读')}</span>
    </header>
    <dl className={styles.facts}>
      <div><dt>{text(locale, 'Rate', '接收频率')}</dt><dd>{stale ? '—' : formatStreamRate(observation?.rate_hz)}</dd></div>
      <div><dt>{text(locale, 'Throughput', '数据流量')}</dt><dd>{stale ? '—' : formatStreamBytes(observation?.bytes_per_second)}</dd></div>
      <div><dt>{text(locale, 'Samples', '累计样本')}</dt><dd>{observation?.message_count.toLocaleString() ?? '—'}</dd></div>
      <div><dt>{text(locale, 'Latest sample', '最近更新')}</dt><dd>{stale ? '—' : formatSampleAge(observation?.last_sample_age_ms, locale)}</dd></div>
    </dl>
    {!!numeric.length && <div className={styles.numericCurve}>
      <label>{text(locale, 'Numeric field', '数值字段')}<select aria-label={text(locale, 'Live numeric field', '实时数值字段')} value={field} onChange={event => setChosenField(event.target.value)}>{numeric.map(path => <option key={path} value={path}>{path}</option>)}</select></label>
      <RecordingPlot traces={[{ label: field, samples }]} start={Math.max(0, traceEnd - 120)} end={Math.max(1, traceEnd)} locale={locale} unavailable={sampleStale} />
    </div>}
    {!numeric.length && rates.length > 1 && <figure className={styles.sparkline}>
      <svg viewBox="0 0 280 48" role="img" aria-label={text(locale, 'Recent observed reception rate', '最近观测频率')}>
        <line x1="0" x2="280" y1="43" y2="43" />
        <polyline points={points} />
      </svg>
      <figcaption>{text(locale, 'Reception rate', '接收频率')}</figcaption>
    </figure>}
    <details className={styles.sampleDetails}><summary className={styles.fieldHeading}><span>{text(locale, 'Latest sample', '最近消息')}</span>{debugMode && <small>{topic.type_name}</small>}</summary>
      {fields.length ? <dl className={styles.fields}>{fields.map(([key, value]) => <div key={key}><dt>{key}</dt><dd>{value}</dd></div>)}</dl>
        : <div className={styles.noSample}><Radio size={22} strokeWidth={1.4} /><span>{text(locale, 'Waiting for a sample', '等待这条数据流')}</span></div>}
      <p className={styles.caption}>{text(locale, 'Summary view; recording keeps full messages.', '此处为摘要，录制保留完整消息。')}</p>
    </details>
  </section>
}

export function RecordingStreams({ topics, selected, disabled, locale, onChange, children }: {
  topics: RecordingTopic[]
  selected: string[]
  disabled: boolean
  locale: Locale
  onChange: (topics: string[]) => void
  children?: ReactNode
}) {
  const debugMode = isDebugMode()
  const [snapshot, setSnapshot] = useState<RecordingStreamsResponse | null>(null)
  const [error, setError] = useState<string | null>(null)
  const [query, setQuery] = useState('')
  const [group, setGroup] = useState('all')
  const [focused, setFocused] = useState('')
  const [hoveredGroup, setHoveredGroup] = useState<string | null>(null)
  const [focusGroup, setFocusGroup] = useState<string | null>(null)
  const [history, setHistory] = useState<Record<string, number[]>>({})
  const [traces, setTraces] = useState<Record<string, LiveNumericTrace | undefined>>({})
  useEffect(() => {
    let current = true
    let timer: ReturnType<typeof setTimeout>
    const poll = async () => {
      try {
        const next = await fetchRecordingStreams()
        if (!current) return
        setSnapshot(next)
        setError(null)
        if (next.available && next.state === 'observing') {
          const liveTopics = Array.isArray(next.topics) ? next.topics : []
          setTraces(previous => {
            const updated = { ...previous }
            for (const item of liveTopics) updated[item.topic] = appendLiveTrace(previous[item.topic], item, next)
            return updated
          })
          setHistory(previous => {
            const updated = { ...previous }
            for (const item of liveTopics) {
              if (item.message_count > 0) updated[item.topic] = [...(previous[item.topic] ?? []), item.rate_hz].slice(-30)
            }
            return updated
          })
        }
      } catch (cause: unknown) {
        if (current) setError(cause instanceof Error ? cause.message : String(cause))
      } finally {
        if (current) timer = setTimeout(() => void poll(), 1000)
      }
    }
    void poll()
    return () => { current = false; clearTimeout(timer) }
  }, [])
  const stale = !!error || !snapshot?.available || snapshot.state !== 'observing'
    || (snapshot.snapshot_age_ms !== null && snapshot.snapshot_age_ms > 3000)
  const filtered = filterRecordingTopics(topics, query, group)
  const focusedTopic = filtered.find(topic => topic.topic === focused) ?? filtered[0]
  const liveTopics = Array.isArray(snapshot?.topics) ? snapshot.topics : []
  const activeCount = stale ? null : liveTopics.filter(item => item.rate_hz > 0).length
  const groups = [...new Set(topics.map(topic => topic.group))]
  const usage = summarizeStreamUsage(topics, stale ? [] : liveTopics)
  const activeGroup = hoveredGroup ?? focusGroup ?? (group !== 'all' ? group : focused === focusedTopic?.topic ? focusedTopic.group : undefined)
  const highlighted = usage.groups.find(item => item.group === activeGroup)
  const [totalValue, totalUnit] = formatStreamBytes(usage.bytesPerSecond ?? undefined).split(' ')
  const groupLabel = (value: string) => GROUP_LABELS[value] ? text(locale, ...GROUP_LABELS[value]) : value
  const selectGroup = (value: string) => { setGroup(current => current === value ? 'all' : value); setFocused('') }
  const toggle = (name: string, checked: boolean) => {
    const next = new Set(selected)
    if (checked) next.add(name)
    else next.delete(name)
    onChange(topics.filter(topic => next.has(topic.topic)).map(topic => topic.topic))
  }
  return <div className={styles.workspace}>
    <div className={styles.streamsColumn}>
      {debugMode && <section className={styles.usageCard} aria-label={text(locale, 'Stream bandwidth analysis', '数据流量分析')}>
        <div className={styles.usageSurface}>
          <header className={styles.usageHeading}><h2>{text(locale, 'Bandwidth', '数据流量')}</h2>
            <div className={styles.usageTotal}><strong>{totalValue}</strong><span>{totalUnit}</span></div>
          </header>
          <div className={styles.usageBar} role="group" aria-label={text(locale, 'Bandwidth by category', '分类带宽占比')}>
            {usage.groups.filter(item => item.bytesPerSecond !== null && item.bytesPerSecond > 0).map(item => {
              const share = (item.bytesPerSecond! / usage.bytesPerSecond! * 100).toFixed(1)
              return <button key={item.group} type="button" className={styles.usageSegment}
                style={{ flexGrow: item.bytesPerSecond!, '--usage-color': GROUP_COLORS[item.group] ?? '#8b96a8' } as CSSProperties}
                data-dimmed={!!activeGroup && activeGroup !== item.group} data-active={activeGroup === item.group}
                aria-label={`${groupLabel(item.group)} · ${formatStreamBytes(item.bytesPerSecond!)} · ${share}%`} aria-pressed={group === item.group}
                onMouseEnter={() => setHoveredGroup(item.group)} onMouseLeave={() => setHoveredGroup(null)}
                onFocus={() => setFocusGroup(item.group)} onBlur={() => setFocusGroup(null)}
                onClick={() => selectGroup(item.group)} />
            })}
            {!usage.bytesPerSecond && <div className={styles.usageEmpty}>{usage.bytesPerSecond === 0 ? text(locale, 'No traffic', '当前无流量') : text(locale, 'Waiting for live data', '等待实时数据')}</div>}
          </div>
          <div className={styles.usageCategories} role="group" aria-label={text(locale, 'Bandwidth categories', '流量分类')}>
            {usage.groups.map(item => <button key={item.group} type="button" className={styles.usageCategory}
              style={{ '--usage-color': GROUP_COLORS[item.group] ?? '#8b96a8' } as CSSProperties}
              data-dimmed={!!activeGroup && activeGroup !== item.group} data-active={activeGroup === item.group} aria-pressed={group === item.group}
              onMouseEnter={() => setHoveredGroup(item.group)} onMouseLeave={() => setHoveredGroup(null)}
              onFocus={() => setFocusGroup(item.group)} onBlur={() => setFocusGroup(null)}
              onClick={() => selectGroup(item.group)}>
              <span><i />{groupLabel(item.group)}</span><strong>{formatStreamBytes(item.bytesPerSecond ?? undefined)}</strong>
            </button>)}
          </div>
        </div>
        <footer className={styles.usageFooter}>
          {highlighted ? <div className={styles.usageFocus} style={{ '--usage-color': GROUP_COLORS[highlighted.group] ?? '#8b96a8' } as CSSProperties}>
            <span><i />{groupLabel(highlighted.group)}</span>
            <strong>{formatStreamBytes(highlighted.bytesPerSecond ?? undefined)}{usage.bytesPerSecond && highlighted.bytesPerSecond !== null ? ` · ${(highlighted.bytesPerSecond / usage.bytesPerSecond * 100).toFixed(1)}%` : ''}</strong>
          </div> : <span>{usage.topicCount ? <>{text(locale, 'Observed', '已观测')} <strong>{usage.observedCount}</strong> / {usage.topicCount} {text(locale, 'streams', '路')}</> : text(locale, 'No catalog', '无目录')}</span>}
          <button type="button" disabled={group === 'all' && !focused} onClick={() => { setGroup('all'); setFocused(''); setHoveredGroup(null); setFocusGroup(null) }}>{text(locale, 'View all', '查看全部')}</button>
        </footer>
      </section>}
      <div className={styles.toolbar}>
        <label className={styles.search}><Search size={15} /><input aria-label={text(locale, 'Search data streams', '搜索数据流')} value={query} onChange={event => setQuery(event.target.value)} placeholder={text(locale, 'Search…', '搜索…')} /></label>
        <select aria-label={text(locale, 'Stream category', '数据流分类')} value={group} onChange={event => setGroup(event.target.value)}>
          <option value="all">{text(locale, 'All categories', '全部分类')}</option>
          {groups.map(value => <option key={value} value={value}>{GROUP_LABELS[value] ? text(locale, ...GROUP_LABELS[value]) : value}</option>)}
        </select>
      </div>
      <div className={styles.observerStatus} role="status">
        <span><Activity size={13} />{error || snapshot?.state === 'unavailable' ? text(locale, 'Offline', '未连接') : stale ? text(locale, 'Connecting…', '连接中…') : `${activeCount} ${text(locale, 'active', '路接收中')}`}</span>
        <span><ArrowDownToLine size={12} />{selected.length} {text(locale, 'selected', '项已选')}</span>
      </div>
      <div className={styles.streamList} role="list" aria-label={text(locale, 'Live data streams', '实时数据流')}>
        <div className={styles.listHeading}><span>{text(locale, 'Stream', '数据项')}</span><span>{debugMode ? 'Hz' : text(locale, 'Rate', '速率')}</span><span>{text(locale, 'Traffic', '流量')}</span></div>
        {filtered.map(topic => {
          const observation = liveTopics.find(item => item.topic === topic.topic)
          const displayLabel = topic.label || topic.topic
          return <div key={topic.topic} className={styles.streamRow} data-selected={focusedTopic?.topic === topic.topic}
            data-usage-active={activeGroup === topic.group} data-dimmed={!!activeGroup && activeGroup !== topic.group} role="listitem"
            onMouseEnter={() => setHoveredGroup(topic.group)} onMouseLeave={() => setHoveredGroup(null)}
            onFocusCapture={() => setFocusGroup(topic.group)} onBlurCapture={event => { if (!event.currentTarget.contains(event.relatedTarget)) setFocusGroup(null) }}>
            <input type="checkbox" aria-label={`${text(locale, 'Record', '录制')} ${displayLabel}`} checked={selected.includes(topic.topic)} disabled={disabled} onChange={event => toggle(topic.topic, event.target.checked)} />
            <button type="button" onClick={() => setFocused(topic.topic)} aria-pressed={focusedTopic?.topic === topic.topic}>
              <span className={styles.streamName}><strong><i data-live={!stale && !!observation?.rate_hz} />{displayLabel}</strong>{debugMode && <code>{topic.topic}</code>}</span>
              <span className={styles.rate}>{stale || !observation ? '—' : observation.rate_hz.toFixed(observation.rate_hz < 10 ? 1 : 0)}</span>
              <span className={styles.throughput}>{stale ? '—' : formatStreamBytes(observation?.bytes_per_second)}</span>
              <ChevronRight size={13} />
            </button>
          </div>
        })}
        {!filtered.length && <p className={styles.empty}>{!topics.length ? text(locale, 'Waiting for catalog', '等待目录') : text(locale, 'No matches', '无匹配项')}</p>}
      </div>
    </div>
    <div className={styles.detailsColumn}>
      {children}
      {focusedTopic && <RecordingStreamInspector key={focusedTopic.topic} topic={focusedTopic} observation={liveTopics.find(item => item.topic === focusedTopic.topic)} rates={history[focusedTopic.topic] ?? []} trace={traces[focusedTopic.topic]} stale={stale} locale={locale} />}
    </div>
  </div>
}
