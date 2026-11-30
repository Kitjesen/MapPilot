import { useEffect, useState } from 'react'
import { ChevronRight, RefreshCw } from 'lucide-react'
import { SensorMark } from './sensors/SensorMark.tsx'
import { useSensorMonitor } from '../hooks/useSensorMonitor.ts'
import { readDisplay, sensorCards, sensorRequest, type DisplaySettings, type SensorId } from '../services/sensors.ts'
import { listMeasurements, MeasurementApiError, type MeasurementStatus } from '../services/measurements.ts'
import { text, type Locale } from '../i18n'
import styles from './SensorSettings.module.css'

function isMeasurementDisabledError(reason: unknown): boolean {
  if (reason instanceof MeasurementApiError) {
    return reason.status === 503 && /measurement_unavailable|disabled/i.test(reason.message)
  }
  const message = reason instanceof Error ? reason.message : String(reason)
  return /measurement_unavailable/i.test(message)
}

function isGnssLocationAvailable(body: Record<string, unknown> | null | undefined): boolean {
  if (!body) return false
  const state = typeof body.state === 'string' ? body.state : ''
  return Boolean(state && state !== 'unavailable')
}

const CORE_SENSORS: ReadonlySet<SensorId> = new Set(['imu', 'joints', 'motors', 'voltages', 'camera', 'lidar', 'gnss'])
const EXTRA_SENSORS: ReadonlySet<SensorId> = new Set(['thermal', 'acoustic'])
const ENGLISH_NAMES: Record<Exclude<SensorId, 'semantic'>, string> = {
  imu: 'IMU',
  joints: 'Joints',
  motors: 'Motors',
  voltages: 'Power',
  camera: 'Camera',
  lidar: 'LiDAR',
  gnss: 'GNSS',
  thermal: 'Thermal',
  acoustic: 'Acoustic',
}

type HardwareCard = Exclude<(typeof sensorCards)[number], { id: 'semantic' }>
const HARDWARE_CARDS = sensorCards.filter((item): item is HardwareCard => item.id !== 'semantic')

function sensorSource(capabilities: Record<string, unknown> | null, id: HardwareCard['id']): Record<string, unknown> | undefined {
  if (!capabilities) return undefined
  if (id === 'imu' || id === 'joints' || id === 'motors' || id === 'voltages') {
    return (capabilities.sensors as Record<string, Record<string, unknown>> | undefined)?.[id]
  }
  return capabilities[id] as Record<string, unknown> | undefined
}

export function SensorSettings({ locale, onOpen }: { locale: Locale; onOpen?: () => void }) {
  const open = useSensorMonitor()
  const [capabilities, setCapabilities] = useState<Record<string, unknown> | null>(null)
  const [measurements, setMeasurements] = useState<MeasurementStatus[] | null>(null)
  const [geoGnssAvailable, setGeoGnssAvailable] = useState(false)
  const [errors, setErrors] = useState<string[]>([])
  const [revision, setRevision] = useState(0)
  const [display, setDisplay] = useState(readDisplay)

  useEffect(() => {
    const abort = new AbortController()
    void Promise.allSettled([
      sensorRequest('/api/v1/robot/capabilities', abort.signal),
      listMeasurements(abort.signal),
      sensorRequest('/api/v1/geography/location', abort.signal),
    ]).then(([robot, extra, geo]) => {
      if (abort.signal.aborted) return
      setCapabilities(robot.status === 'fulfilled' ? robot.value : null)
      const nextErrors: string[] = []
      if (robot.status === 'rejected') {
        nextErrors.push(text(locale, 'Failed to read hardware status', '硬件状态读取失败'))
      }
      if (extra.status === 'fulfilled') {
        setMeasurements(extra.value.sensors)
      } else if (isMeasurementDisabledError(extra.reason)) {
        setMeasurements([])
      } else {
        setMeasurements(null)
        nextErrors.push(text(locale, 'Failed to read sensor status', '测量设备读取失败'))
      }
      setGeoGnssAvailable(geo.status === 'fulfilled' && isGnssLocationAvailable(geo.value))
      setErrors(nextErrors)
    })
    return () => abort.abort()
  }, [revision, locale])

  function configure(next: DisplaySettings) {
    setDisplay(next)
    try {
      localStorage.setItem('lingtu.sensor-display', JSON.stringify(next))
      if (typeof window !== 'undefined' && typeof window.dispatchEvent === 'function' && typeof CustomEvent === 'function') {
        window.dispatchEvent(new CustomEvent('lingtu:sensor-display-change', { detail: next }))
      }
    }
    catch { setErrors(previous => [...previous, text(locale, 'Failed to save preferences.', '偏好保存失败。')]) }
  }

  const entries = HARDWARE_CARDS.map(item => {
    const source = sensorSource(capabilities, item.id)
    const isExtra = EXTRA_SENSORS.has(item.id)
    const declared = measurements?.filter(sensor => sensor.modality === item.id) ?? []
    let ready = false
    let status = '—'
    if (isExtra) {
      ready = declared.length > 0
      status = ready ? `${declared.length} ${text(locale, 'ready', '路')}` : text(locale, 'Not connected', '未接入')
    } else if (capabilities) {
      if (source && typeof source.configured === 'boolean') {
        ready = source.configured
      } else if (source && typeof source.available === 'boolean') {
        ready = source.available
      } else {
        ready = false
      }
      if (item.id === 'gnss' && !ready && geoGnssAvailable) {
        ready = true
      }
      status = ready ? text(locale, 'Connected', '已接入') : text(locale, 'Not connected', '未接入')
    } else {
      ready = CORE_SENSORS.has(item.id)
      status = '—'
    }
    return { item, ready, status }
  })

  const connectedEntries = entries.filter(entry => entry.ready)
  const primaryEntries = capabilities ? connectedEntries : entries.filter(entry => CORE_SENSORS.has(entry.item.id))

  const renderRow = ({ item, ready, status }: (typeof entries)[number]) => (
    <button type="button" key={item.id} className={styles.sensorRow} disabled={!open} onClick={() => { open?.(item.id); onOpen?.() }}>
      <span className={styles.logo} style={{ color: item.color }}><SensorMark sensor={item.id} size={24} /></span>
      <span>
        <strong>{locale === 'en' ? ENGLISH_NAMES[item.id] : item.name}</strong>
        <small>{locale === 'en' ? item.en : item.detail}</small>
      </span>
      <em data-ready={ready && capabilities !== null ? 'true' : undefined}>{status}</em>
      <ChevronRight size={14} />
    </button>
  )

  return <div className={styles.settings}>
    <div className={styles.intro}>
      <h3>{text(locale, 'Hardware', '硬件状态')}</h3>
      <button type="button" className={styles.refreshButton} onClick={() => setRevision(value => value + 1)}>
        <RefreshCw size={13} />{text(locale, 'Refresh', '刷新')}
      </button>
    </div>
    {primaryEntries.length > 0
      ? <div className={styles.catalog}>{primaryEntries.map(renderRow)}</div>
      : <p className={styles.empty}>{text(locale, 'No sensors connected', '暂无已接入设备')}</p>}
    <fieldset className={styles.preferences}>
      <legend>{text(locale, 'Chart preferences', '曲线偏好')}</legend>
      <div className={styles.prefRow}>
        <span>{text(locale, 'Refresh interval', '刷新间隔')}</span>
        <div className={styles.segmented} role="group" aria-label={text(locale, 'Refresh interval', '刷新间隔')}>
          {[500, 1000, 2000].map(value => (
            <button key={value} type="button" aria-pressed={display.interval === value}
              onClick={() => configure({ ...display, interval: value })}>{value / 1000}s</button>
          ))}
        </div>
      </div>
      <div className={styles.prefRow}>
        <span>{text(locale, 'Time window', '显示时长')}</span>
        <div className={styles.segmented} role="group" aria-label={text(locale, 'Time window', '显示时长')}>
          {[15, 60, 300].map(value => (
            <button key={value} type="button" aria-pressed={display.window === value}
              onClick={() => configure({ ...display, window: value })}>{value}s</button>
          ))}
        </div>
      </div>
    </fieldset>
    {errors.map((error, index) => <p className={styles.error} role="status" key={index}>{error}</p>)}
  </div>
}
