import { useEffect, useMemo, useRef, useState } from 'react'
import { Download, Pause, Play } from 'lucide-react'
import { appendTrace, numericFields, readDisplay, sensorRequest, traceCsv, type DisplaySettings, type NumericSensor, type SensorTrace } from '../../services/sensors.ts'
import { numericChannels } from '../../services/sensorChart.ts'
import { TraceChart } from './TraceChart.tsx'
import { JointLimbDashboard, type JointMetricKey, SensorResult } from '../agentConversation/SensorResult.tsx'
import { formatJointLabel } from '../agentConversation/sensorLabels.ts'
import styles from '../SensorMonitor.module.css'

const METRIC_GROUP: Record<JointMetricKey, string> = {
  position_rad: '位置',
  torque_nm: '力矩',
  velocity_rad_s: '速度',
}

const isDebugMode = () => typeof window !== 'undefined' && new URLSearchParams(window.location.search).get('debug') === '1'

export function NumericCard({ sensor }: { sensor: NumericSensor }) {
  const debugMode = isDebugMode()
  const [settings, setSettings] = useState(readDisplay)
  const [snapshot, setSnapshot] = useState<Record<string, unknown> | null>(null)
  const [rows, setRows] = useState<SensorTrace[]>([])
  const [error, setError] = useState('')
  const [paused, setPaused] = useState(false)
  const [jointMetric, setJointMetric] = useState<JointMetricKey>('position_rad')
  const [selected, setSelected] = useState<string[] | null>(null)
  const [windowS, setWindow] = useState(settings.window)
  const [viewEnd, setViewEnd] = useState<number | null>(null)
  const origin = useRef(performance.now())
  useEffect(() => {
    const onDisplayChange = (event: Event) => {
      const detail = (event as CustomEvent<DisplaySettings>).detail
      const next = detail && typeof detail.interval === 'number' && typeof detail.window === 'number'
        ? detail
        : readDisplay()
      setSettings(next)
      setWindow(next.window)
    }
    window.addEventListener('lingtu:sensor-display-change', onDisplayChange)
    return () => window.removeEventListener('lingtu:sensor-display-change', onDisplayChange)
  }, [])
  useEffect(() => {
    if (paused) return
    const abort = new AbortController()
    let timer: ReturnType<typeof setTimeout>
    function append(values: Record<string, number>, source?: unknown) {
      const row = { t: (performance.now() - origin.current) / 1000, receivedAt: Date.now() / 1000, source, values }
      setRows(previous => appendTrace(previous, row))
    }
    async function poll() {
      try {
        const next = await sensorRequest(`/api/v1/robot/sensors/${sensor}`, abort.signal)
        if (abort.signal.aborted) return
        setSnapshot(next); setError('')
        const source = next.source_stamp_s ?? (next.values as Record<string, unknown>)?.source_elapsed
        append(next.fresh === false ? {} : numericFields(next), source)
      } catch (cause) {
        if (abort.signal.aborted) return
        setError(cause instanceof Error ? cause.message : String(cause)); setSnapshot(null); append({})
      } finally { if (!abort.signal.aborted) timer = setTimeout(() => void poll(), settings.interval) }
    }
    void poll()
    return () => { abort.abort(); clearTimeout(timer) }
  }, [sensor, paused, settings.interval])

  const channels = useMemo(() => numericChannels([...new Set(rows.flatMap(row => Object.keys(row.values)))]).map(channel => ({
    ...channel,
    label: sensor === 'motors'
      ? `M${channel.label.padStart(2, '0')}`
      : sensor === 'voltages'
        ? channel.label.replace('通道 ', 'CH ')
        : sensor === 'joints'
          ? formatJointLabel(channel.label)
          : channel.label,
  })), [rows, sensor])

  const defaultChannels = useMemo(() => {
    if (sensor === 'joints') {
      const targetGroup = METRIC_GROUP[jointMetric]
      return channels.filter(channel => channel.group === targetGroup).slice(0, 3).map(channel => channel.id)
    }
    return channels.filter(channel => channel.group === channels[0]?.group && channel.unit === channels[0]?.unit).slice(0, 3).map(channel => channel.id)
  }, [channels, jointMetric, sensor])

  const chosen = selected === null ? defaultChannels : selected.filter(id => channels.some(channel => channel.id === id))
  const channelColors = useMemo(() => Object.fromEntries(channels.map(c => [c.id, c.color])), [channels])
  const chartRows = useMemo(() => rows.map((row, index) => ({ ...row, gap_before: index > 0 && row.t - rows[index - 1].t > settings.interval / 1000 * 2.5 })), [rows, settings.interval])

  function toggleChannel(label: string) {
    const channel = channels.find(channel => channel.label === label)
    if (channel) setSelected(chosen.includes(channel.id) ? chosen.filter(id => id !== channel.id) : [...chosen, channel.id])
  }

  function handleJointMetricChange(nextMetric: JointMetricKey) {
    setJointMetric(nextMetric)
    if (selected !== null) {
      const suffix = nextMetric === 'position_rad' ? '位置 (rad)' : nextMetric === 'torque_nm' ? '力矩 (N·m)' : '速度 (rad/s)'
      const remapped = chosen
        .map(id => `${id.split(' · ')[0]} · ${suffix}`)
        .filter(id => channels.some(c => c.id === id))
      setSelected(remapped.length ? remapped : null)
    }
  }

  function toggleJointTrace(jointKey: string, metric: JointMetricKey) {
    const suffix = metric === 'position_rad' ? '位置 (rad)' : metric === 'torque_nm' ? '力矩 (N·m)' : '速度 (rad/s)'
    const id = `${jointKey} · ${suffix}`
    setSelected(chosen.includes(id) ? chosen.filter(item => item !== id) : [...chosen, id])
  }

  const data = snapshot?.values as { motors?: Array<{ id: number; online?: boolean; temperature_c?: number; errors?: unknown[] }>; volts?: number[]; joints?: Record<string, unknown>[] } | undefined
  const count = data?.motors?.length ?? data?.volts?.length ?? data?.joints?.length
  const offline = data?.motors?.filter(row => row.online === false).length ?? 0
  const withErrors = data?.motors?.filter(row => Array.isArray(row.errors) && row.errors.length > 0).length ?? 0

  function download() {
    const url = URL.createObjectURL(new Blob(['\ufeff', traceCsv(rows)], { type: 'text/csv;charset=utf-8' }))
    const link = document.createElement('a'); link.href = url; link.download = `${sensor}-display-${Date.now()}.csv`; link.click()
    setTimeout(() => URL.revokeObjectURL(url), 1000)
  }

  return <>
    <div className={styles.numericStatus}>
      <span className={styles.status} data-live={!paused && !error && !!snapshot && snapshot.fresh !== false}>
        {paused ? '已暂停' : error ? '连接中断' : snapshot?.fresh === false ? '数据过期' : snapshot ? '实时更新' : '连接中'}
      </span>
      <span className={offline || withErrors ? styles.error : undefined}>
        {offline || withErrors ? `${offline} 离线 · ${withErrors} 异常` : count === undefined ? '' : `${count} ${sensor === 'joints' ? '关节' : sensor === 'motors' ? '电机' : '通道'}`}
      </span>
      <div className={styles.quickActions}>
        <button type="button" onClick={() => setPaused(value => !value)} aria-label={paused ? '继续' : '暂停'} title={paused ? '继续刷新' : '暂停刷新'}>
          {paused ? <Play size={13} /> : <Pause size={13} />}
        </button>
        <button type="button" disabled={!channels.length} onClick={download} title="导出 CSV">
          <Download size={13} />CSV
        </button>
      </div>
    </div>

    {sensor === 'joints' && data?.joints && (
      <JointLimbDashboard
        rows={data.joints}
        metric={jointMetric}
        onMetricChange={handleJointMetricChange}
        activeChannelIds={chosen}
        channelColors={channelColors}
        onToggleJoint={toggleJointTrace}
      />
    )}

    {sensor === 'motors' && data?.motors && (
      <div className={styles.channels} aria-label="电机温度">
        {data.motors.map(row => (
          <button type="button" key={row.id} onClick={() => toggleChannel(`M${String(row.id).padStart(2, '0')}`)} aria-pressed={channels.some(channel => channel.label === `M${String(row.id).padStart(2, '0')}` && chosen.includes(channel.id))}>
            <small>M{String(row.id).padStart(2, '0')}<span data-online={row.online}>{row.online === undefined ? '—' : row.online ? '在线' : '离线'}</span></small>
            <b>{Number.isFinite(row.temperature_c) ? row.temperature_c!.toFixed(1) : '—'} <i>°C</i></b>
          </button>
        ))}
      </div>
    )}

    {sensor === 'voltages' && data?.volts && (
      <div className={styles.channels} aria-label="通道电压">
        {data.volts.map((value, index) => (
          <button type="button" key={index} onClick={() => toggleChannel(`CH ${index}`)} aria-pressed={channels.some(channel => channel.label === `CH ${index}` && chosen.includes(channel.id))}>
            <small>CH {String(index).padStart(2, '0')}</small>
            <b>{Number.isFinite(value) ? value.toFixed(2) : '—'} <i>V</i></b>
          </button>
        ))}
      </div>
    )}

    {error && <p role="status" className={styles.error}>{debugMode ? error : '数据读取失败'}</p>}

    <details className={styles.details} open={sensor !== 'joints'}>
      <summary>趋势曲线</summary>
      <TraceChart
        rows={chartRows}
        channels={channels}
        selected={chosen}
        onSelect={setSelected}
        seconds={windowS}
        onSeconds={setWindow}
        end={viewEnd}
        onSeek={setViewEnd}
      />
    </details>

    {snapshot && sensor !== 'joints' && (
      <details className={styles.details}>
        <summary>状态详情</summary>
        <SensorResult result={snapshot} monitorLink={false} showHeader={false} />
      </details>
    )}
  </>
}
