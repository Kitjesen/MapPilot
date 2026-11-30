import { useEffect, useReducer, useRef, useState } from 'react'
import { text, type Locale } from '../i18n'
import { isObservationMode } from '../services/observationMode.ts'
import {
  acousticBin, bindingKey, controlMeasurement, getMeasurementPreview,
  hasFreshMeasurement, listMeasurements, MeasurementApiError, measurementControlReducer, measurementNoise,
  pollMeasurements, semanticValue, thermalValue,
  type AcousticDisplay, type ControlAck, type ControlOperation, type MeasurementPreview,
  type MeasurementStatus, type SemanticDisplay, type ThermalDisplay,
} from '../services/measurements.ts'
import styles from './MeasurementInspector.module.css'

function measurementStatusLabel(status: string, locale: Locale): string {
  const labels: Record<string, [string, string]> = {
    live: ['Receiving', '已收到观测'],
    stale: ['Stale', '数据过期'],
    disabled: ['Disabled', '已停用'],
    no_sample: ['No data', '暂无数据'],
    invalid_clock: ['Clock error', '时间异常'],
  }
  return labels[status] ? text(locale, ...labels[status]) : text(locale, 'Abnormal', '状态异常')
}

function measurementErrorText(error: string, locale: Locale, debug: boolean): string {
  if (debug) return `${text(locale, 'Measurement unavailable', '测量不可用')}: ${error}`
  if (/measurement_unavailable|disabled/i.test(error)) return text(locale, 'Not connected', '未接入设备')
  return text(locale, 'Measurement unavailable', '测量不可用')
}

function isDebugMode(): boolean {
  if (typeof window === 'undefined') return false
  const search = window.location?.search ?? ''
  if (!search) return false
  try {
    return typeof URLSearchParams === 'function'
      ? new URLSearchParams(search).get('debug') === '1'
      : /(?:^\?|&)debug=1(?:&|$)/.test(search)
  } catch {
    return false
  }
}

function ImagePreview({ display, locale }: { display: ThermalDisplay | SemanticDisplay; locale: Locale }) {
  const canvas = useRef<HTMLCanvasElement>(null)
  const [unit, setUnit] = useState<'K' | 'C'>('C')
  const [row, setRow] = useState(0)
  const [column, setColumn] = useState(0)
  const values = display.kind === 'thermal'
    ? display.temperature_k.flatMap((line, r) => line.flatMap((_, c) => {
      const value = thermalValue(display, r, c, unit)
      return value === null ? [] : [value]
    })) : []
  const low = values.length ? Math.min(...values) : 0
  const high = values.length ? Math.max(...values) : 0
  useEffect(() => {
    const context = canvas.current?.getContext('2d')
    if (!context) return
    const pixels = context.createImageData(display.width, display.height)
    for (let r = 0; r < display.height; r++) for (let c = 0; c < display.width; c++) {
      let color: number[] = (r + c) % 2 ? [175, 175, 175] : [75, 75, 75]
      if (display.kind === 'thermal') {
        const value = thermalValue(display, r, c, unit)
        if (value !== null) {
          const level = high > low ? (value - low) / (high - low) : .5
          color = [Math.round(255 * level), Math.round(210 * level), Math.round(210 * (1 - level))]
        }
      } else {
        const value = semanticValue(display, r, c)
        if (value) {
          const hue = (value.classId * 67) % 255
          color = [hue, (hue + 89) % 255, (hue + 173) % 255]
        }
      }
      pixels.data.set([...color, 255], (r * display.width + c) * 4)
    }
    context.putImageData(pixels, 0, 0)
  }, [display, unit, low, high])
  const r = Math.min(row, display.height - 1)
  const c = Math.min(column, display.width - 1)
  const temperature = display.kind === 'thermal' ? thermalValue(display, r, c, unit) : null
  const semantic = display.kind === 'semantic' ? semanticValue(display, r, c) : null
  return <figure className={styles.visual}>
    <figcaption>{display.kind === 'thermal' ? text(locale, 'Temperature', '温度分布') : text(locale, 'Semantic map', '语义标注')}
      <span>{display.kind === 'thermal' ? `${values.length ? low.toFixed(1) + ' – ' + high.toFixed(1) : '—'} ${unit === 'C' ? '°C' : 'K'}` : text(locale, 'Classes / instances', '类别 / 实例')}</span></figcaption>
    <canvas ref={canvas} width={display.width} height={display.height}
      aria-label={text(locale, 'Measurement image', '测量图')} />
    <details><summary>{text(locale, 'Inspect pixels', '像素读数')}</summary><div className={styles.fields}>
      {display.kind === 'thermal' && <label>{text(locale, 'Scale', '温标')}<select value={unit} onChange={e => setUnit(e.target.value as 'K' | 'C')}>
        <option value="C">°C</option><option value="K">K</option>
      </select></label>}
      <label>{text(locale, 'Row', '行')}<input type="number" min={0} max={display.height - 1} value={r}
        onChange={e => setRow(Math.max(0, Math.floor(Number(e.target.value))))} /></label>
      <label>{text(locale, 'Column', '列')}<input type="number" min={0} max={display.width - 1} value={c}
        onChange={e => setColumn(Math.max(0, Math.floor(Number(e.target.value))))} /></label>
    </div>
    <p className={styles.note}>({display.row_indices[r]}, {display.column_indices[c]}) · {display.kind === 'thermal'
      ? temperature === null ? text(locale, 'Invalid', '无效') : `${temperature.toFixed(3)} ${unit === 'C' ? '°C' : 'K'}`
      : semantic ? `${semantic.classId} / ${semantic.instanceId}` : text(locale, 'Invalid', '无效')}
      {display.kind === 'thermal' && ` · ${values.length ? `${low.toFixed(2)} – ${high.toFixed(2)} ${unit === 'C' ? '°C' : 'K'}` : '—'}`}</p></details>
  </figure>
}

function Waveform({ display, locale, debugMode }: { display: AcousticDisplay; locale: Locale; debugMode: boolean }) {
  return <figure className={styles.visual}>
    <figcaption>{text(locale, 'Pressure envelope', '声压包络')}<span>{debugMode ? `${display.sample_rate_hz} Hz · ` : ''}{display.source_sample_count} {text(locale, 'samples', '样本')}</span></figcaption>
    {display.pressure_min_pa.map((bins, channel) => {
      const samples = bins.map((_, bin) => acousticBin(display, channel, bin))
      const peak = Math.max(...samples.flatMap(bin => bin ? [Math.abs(bin.min), Math.abs(bin.max)] : []), 1e-12)
      const duration = display.source_sample_count / display.sample_rate_hz
      return <div key={channel}>
        <p className={styles.note}>{text(locale, 'Channel', '通道')} {channel} · ±{peak.toPrecision(4)} Pa</p>
        <svg className={styles.wave} viewBox="0 0 600 130" role="img" aria-label={`${text(locale, 'Channel pressure envelope', '通道声压包络')} ${channel}, Pa / s`}>
          <line className={styles.axis} x1="45" y1="55" x2="585" y2="55" />
          <text x="0" y="15">Pa</text><text x="0" y="58">0</text>
          {samples.map((bin, i) => bin && <line key={i} x1={45 + 540 * bin.start / duration} x2={45 + 540 * bin.start / duration}
            y1={55 - 45 * bin.max / peak} y2={55 - 45 * bin.min / peak} strokeLinecap="round" opacity={bin.fraction < 1 ? .45 : 1}>
            <title>{`[${bin.start}, ${bin.end}) s: ${bin.min} … ${bin.max} Pa; valid ${bin.fraction}`}</title>
          </line>)}
          <text x="45" y="120">0 s</text><text x="500" y="120">{duration.toPrecision(4)} s</text>
        </svg>
      </div>
    })}
  </figure>
}

function SensorControls({ status, online, locale, onConfirmed }: {
  status: MeasurementStatus; online: boolean; locale: Locale; onConfirmed: (ack: ControlAck) => void
}) {
  const [busy, setBusy] = useState(false)
  const [message, setMessage] = useState('')
  const command = useRef<AbortController | null>(null)
  useEffect(() => () => command.current?.abort(), [])
  const settings = status.controls
  const reason = isObservationMode()
    ? text(locale, 'Read-only mode', '只读模式')
    : !online
      ? text(locale, 'Offline', '已离线')
      : !status.source_identity?.product_session_id
        ? text(locale, 'Device unbound', '设备未绑定')
        : ''
  const send = async (operation: ControlOperation, params: Record<string, unknown>) => {
    if (command.current || reason) return
    const controller = new AbortController()
    command.current = controller
    setBusy(true)
    setMessage('')
    try {
      const result = await controlMeasurement(status, operation, params, controller.signal)
      if (controller.signal.aborted) return
      if (result.applied) {
        onConfirmed(result)
      }
      setMessage(result.applied ? text(locale, 'Settings updated', '设置已生效') : text(locale, 'Not applied', '未应用'))
    } catch {
      if (!controller.signal.aborted) setMessage(text(locale, 'Request failed', '请求未确认'))
    } finally {
      command.current = null
      if (!controller.signal.aborted) setBusy(false)
    }
  }
  const debugMode = isDebugMode()
  const noise = measurementNoise(settings)
  const noiseEnabled = settings?.noise_enabled ?? noise?.enabled
  const gimbal = settings?.measurement_settings?.camera?.gimbal
  const toggleOperations = debugMode ? (['enabled', 'noise_enabled', 'recording'] as const) : (['enabled', 'recording'] as const)
  return <section>
    {reason && <p className={styles.note}>{reason}</p>}
    <fieldset disabled={!!reason || busy}>
      <legend>{text(locale, 'Sensor controls', '传感器控制')}</legend>
      <div className={styles.controls}>
        <button type="button" onClick={() => void send('query', {})}>{busy ? text(locale, 'Syncing…', '同步中…') : text(locale, 'Read settings', '读取设置')}</button>
        {toggleOperations.map(operation => {
          const enabled = operation === 'noise_enabled' ? noiseEnabled : settings?.[operation]
          return typeof enabled === 'boolean' && <label key={operation}>
          <input type="checkbox" checked={enabled} onChange={e => void send(operation, { enabled: e.target.checked })} />
          {operation === 'enabled' ? text(locale, 'Enabled', '启用') : operation === 'recording' ? text(locale, 'Recording', '录制') : text(locale, 'Noise', '噪声开关')}
        </label>})}
      </div>
      {debugMode && typeof settings?.rate_hz === 'number' && <form className={styles.fields} key={`rate:${settings.rate_hz}`} onSubmit={e => {
        e.preventDefault(); const data = new FormData(e.currentTarget); void send('rate', { rate_hz: Number(data.get('rate')) })
      }}><label>{text(locale, 'Rate Hz', '频率 Hz')}<input name="rate" type="number" required min="0.000001" step="any" defaultValue={settings.rate_hz} /></label><button>{text(locale, 'Apply', '应用')}</button></form>}
      {debugMode && noise && <form className={styles.fields} key={`noise:${JSON.stringify(noise)}`} onSubmit={e => {
        e.preventDefault(); const data = new FormData(e.currentTarget)
        void send('noise', { enabled: noise.enabled, unit: noise.unit, stddev: Number(data.get('stddev')), seed: Number(data.get('seed')) })
      }}><label>{text(locale, 'Noise σ', '噪声 σ')} {noise.unit}<input name="stddev" type="number" required min="0" step="any" defaultValue={noise.stddev} /></label>
        <label>{text(locale, 'Seed', '种子')}<input name="seed" type="number" required min="0" max={Number.MAX_SAFE_INTEGER} step="1" defaultValue={Number.isSafeInteger(noise.seed) ? noise.seed : ''} /></label>
        <button>{text(locale, 'Apply', '应用')}</button></form>}
      {gimbal && <form className={styles.fields} key={`gimbal:${JSON.stringify(gimbal)}`} onSubmit={e => {
        e.preventDefault(); const data = new FormData(e.currentTarget); void send('gimbal', { pan_deg: Number(data.get('pan')), tilt_deg: Number(data.get('tilt')) })
      }}>{(['pan', 'tilt'] as const).map(axis => <label key={axis}>{axis === 'pan' ? text(locale, 'Pan °', '水平 °') : text(locale, 'Tilt °', '俯仰 °')}<input name={axis} type="number" step="any" required defaultValue={gimbal[`${axis}_deg`]} /></label>)}<button>{text(locale, 'Set gimbal', '设置云台')}</button></form>}
    </fieldset>
    {message && <p role="status" className={styles.note}>{message}</p>}
    {debugMode && settings && <details><summary>{text(locale, 'Confirmed settings', '当前设置')}</summary><pre className={styles.confirmed}>{JSON.stringify(settings, null, 2)}</pre></details>}
  </section>
}

function OpenInspector({ locale, modality }: { locale: Locale; modality?: string }) {
  const debugMode = isDebugMode()
  const [{ sensors }, updateControls] = useReducer(measurementControlReducer, { sensors: [], controlRevision: 0 })
  const controlRevision = useRef(0)
  const [selected, setSelected] = useState('')
  const [preview, setPreview] = useState<MeasurementPreview | null>(null)
  const [online, setOnline] = useState(false)
  const [error, setError] = useState('')
  useEffect(() => {
    let expiry: ReturnType<typeof setTimeout> | undefined
    const stop = pollMeasurements(async signal => {
      const startedAtRevision = controlRevision.current
      const result = await listMeasurements(signal)
      if (modality) result.sensors = result.sensors.filter(sensor => sensor.modality === modality)
      if (signal.aborted || startedAtRevision !== controlRevision.current) return
      updateControls({ type: 'list', sensors: result.sensors, startedAtRevision })
      setOnline(true)
      setError('')
      const current = selected ? result.sensors.find(sensor => sensor.sensor_id === selected) : modality ? result.sensors[0] : undefined
      if (!current || !hasFreshMeasurement(current)) { clearTimeout(expiry); setPreview(null); return }
      let next: MeasurementPreview
      try {
        next = await getMeasurementPreview(current.sensor_id, signal)
      } catch (previewError) {
        if (signal.aborted) return
        if (previewError instanceof MeasurementApiError && [404, 409, 503].includes(previewError.status)) {
          clearTimeout(expiry)
          setPreview(null)
          return
        }
        throw previewError
      }
      if (signal.aborted || startedAtRevision !== controlRevision.current) return
      clearTimeout(expiry)
      if (!hasFreshMeasurement(next.measurement) || bindingKey(current) !== bindingKey(next.measurement)) { setPreview(null); return }
      setPreview(next)
      expiry = setTimeout(() => setPreview(null), Math.max(0,
        (next.measurement.stale_timeout_s - next.measurement.receipt_age_s!) * 1000))
    }, failure => {
      clearTimeout(expiry)
      setPreview(null)
      setOnline(false)
      setError(failure instanceof Error ? failure.message : String(failure))
    })
    return () => { stop(); clearTimeout(expiry) }
  }, [selected, modality])
  const sensor = selected ? sensors.find(item => item.sensor_id === selected) : modality ? sensors[0] : undefined
  return <div className={styles.body}>
    <div className={styles.toolbar}><label>{text(locale, 'Sensor', '传感器')}<select aria-label={text(locale, 'Measurement sensor', '测量传感器')} value={sensor?.sensor_id ?? ''} onChange={e => { setPreview(null); setSelected(e.target.value) }}>
      <option value="">{text(locale, 'Select a sensor', '选择传感器')}</option>
      {sensors.map(item => <option key={item.sensor_id} value={item.sensor_id}>{item.sensor_id}</option>)}
    </select></label>{sensor && <span>{online ? measurementStatusLabel(sensor.status, locale) : text(locale, 'Offline', '离线')} · {sensor.receipt_age_s?.toFixed(1) ?? '—'} s</span>}</div>
    {error && <p role="status" className={styles.error}>{measurementErrorText(error, locale, debugMode)}</p>}
    {online && sensors.length === 0 && <p className={styles.note}>{text(locale, 'No sensors available', '暂无可用传感器')}</p>}
    {preview ? <>
      {preview.display.kind === 'acoustic' ? <Waveform display={preview.display} locale={locale} debugMode={debugMode} /> : <ImagePreview display={preview.display} locale={locale} />}
      <a href={preview.measurement.raw_url}>{text(locale, 'Download data', '下载原始数据')}</a>
    </> : sensor && <p className={styles.note}>{text(locale, 'No live data', '暂无实时数据')}</p>}
    {sensor && <details><summary>{text(locale, 'Device settings', '设备设置')}</summary><SensorControls key={bindingKey(sensor)} status={sensor} online={online} locale={locale} onConfirmed={ack => {
      controlRevision.current++
      updateControls({ type: 'ack', ack })
      if (ack.settings.enabled === false) setPreview(null)
    }} /></details>}
  </div>
}

export default function MeasurementInspector({ locale, embedded = false, modality }: { locale: Locale; embedded?: boolean; modality?: string }) {
  const [open, setOpen] = useState(false)
  if (embedded) return <OpenInspector locale={locale} modality={modality} />
  return <details className={styles.panel} onToggle={e => setOpen(e.currentTarget.open)}>
    <summary>{text(locale, 'Sensors', '测量监测')}</summary>
    {open && <OpenInspector locale={locale} />}
  </details>
}
