/**
 * LocalizationCard — compact pose / satellite / fusion status card.
 */
import { useEffect, useState } from 'react'
import { ChevronDown } from 'lucide-react'
import { sensorRequest } from '../services/sensors.ts'
import type { Locale } from '../i18n'
import { mapLocalizationLabel, mapLocalizationState } from '../services/mapLabel.ts'
import type { SSEState } from '../types'
import styles from './LocalizationCard.module.css'

type TabKey = 'slam' | 'gnss' | 'fusion'

interface LocalizationCardProps {
  embedded?: boolean
  initialTab?: TabKey
  sseState: SSEState
  localNowS: number
  locale: Locale
  debug?: boolean
}

function isDebugMode(): boolean {
  return typeof window !== 'undefined' && new URLSearchParams(window.location.search).get('debug') === '1'
}

function fmtInt(n: number | undefined): string {
  return typeof n === 'number' && Number.isFinite(n) ? Math.round(n).toLocaleString() : '—'
}

function num(data: Record<string, unknown>, key: string): number | undefined {
  const value = data[key]
  if (typeof value === 'number' && Number.isFinite(value)) return value
  if (typeof value === 'string') {
    const parsed = Number(value)
    return Number.isFinite(parsed) ? parsed : undefined
  }
  return undefined
}

function readText(data: Record<string, unknown>, key: string): string | undefined {
  const value = data[key]
  return typeof value === 'string' && value.length > 0 ? value : undefined
}

function bool(data: Record<string, unknown>, key: string): boolean | undefined {
  const value = data[key]
  if (typeof value === 'boolean') return value
  if (typeof value === 'number') return value !== 0
  if (typeof value === 'string') {
    if (value === 'true' || value === '1') return true
    if (value === 'false' || value === '0') return false
  }
  return undefined
}

function object(data: Record<string, unknown>, key: string): Record<string, unknown> {
  const value = data[key]
  return value != null && typeof value === 'object' && !Array.isArray(value)
    ? value as Record<string, unknown>
    : {}
}

export function LocalizationCard({ sseState, localNowS, locale, initialTab = 'slam', embedded = false, debug }: LocalizationCardProps) {
  const [tab, setTab] = useState<TabKey>(initialTab)
  const debugMode = debug ?? isDebugMode()

  return (
    <div className={embedded ? styles.embedded : styles.card}>
      <div className={styles.tabs} role="tablist">
        {(['slam', 'gnss', 'fusion'] as TabKey[]).map((t) => (
          <button
            key={t}
            type="button"
            role="tab"
            aria-selected={tab === t}
            className={tab === t ? styles.tabActive : styles.tab}
            onClick={() => setTab(t)}
          >
            {labelFor(t, locale)}
          </button>
        ))}
      </div>
      <div className={styles.body}>
        {tab === 'slam' && <PosePanel sseState={sseState} localNowS={localNowS} locale={locale} debug={debugMode} />}
        {tab === 'gnss' && <GnssPanel localNowS={localNowS} locale={locale} debug={debugMode} />}
        {tab === 'fusion' && <FusionPanel sseState={sseState} locale={locale} />}
      </div>
    </div>
  )
}

function labelFor(t: TabKey, locale: Locale): string {
  if (locale === 'en') {
    switch (t) {
      case 'slam': return 'Pose'
      case 'gnss': return 'Satellite'
      case 'fusion': return 'Fusion'
    }
  }
  switch (t) {
    case 'slam': return '位姿'
    case 'gnss': return '卫星'
    case 'fusion': return '融合'
  }
}

/* ─── Pose panel ───────────────────────────────────────────────── */

function PosePanel({ sseState, localNowS, locale, debug }: {
  sseState: SSEState
  localNowS: number
  locale: Locale
  debug: boolean
}) {
  const odom = sseState.odometry
  const slam = sseState.slamStatus
  const diag = sseState.slamDiag?.data ?? {}
  const connected = sseState.connected

  const posX = fmt(odom?.x, 2)
  const posY = fmt(odom?.y, 2)
  const yawDeg =
    typeof odom?.yaw === 'number' ? ((odom.yaw * 180) / Math.PI).toFixed(1) : '—'
  const vx = fmt(odom?.vx, 2)
  const hasOdometry = connected && odom != null
  const localizationState = mapLocalizationState(sseState, localNowS)
  const poseFresh = sseState.stateSnapshot?.localization?.pose_fresh
  const odometryStatus = mapLocalizationLabel(localizationState, locale)
  const stale = localizationState === 'stale'

  const processedHz = num(diag, 'processed_scan_hz') ?? slam?.slam_hz
  const lidarHz = num(diag, 'lidar_input_hz')
  const imuHz = num(diag, 'imu_input_hz')
  const registeredPoints = num(diag, 'registered_points')
  const mapPoints = num(diag, 'map_points') ?? slam?.map_points
  const imuBuffer = num(diag, 'imu_buffer')
  const lidarBuffer = num(diag, 'lidar_buffer')
  const droppedLidar = num(diag, 'dropped_lidar_frames')
  const droppedImu = num(diag, 'dropped_imu_frames')
  const mapLoaded = bool(diag, 'map_loaded')
  const mapFrameJump = bool(diag, 'map_frame_jump')
  const tf = object(diag, 'map_odom_tf')
  const hasTf = bool(diag, 'has_map_odom_tf') ?? bool(tf, 'valid') ?? false
  const sceneMode = readText(diag, 'scene_mode') ?? '—'

  return (
    <>
      <Header title={locale === 'en' ? 'Live pose' : '实时位姿'} live={localizationState === 'tracking'} status={odometryStatus} />

      <div className={styles.grid}>
        <Field label={locale === 'en' ? 'Position' : '坐标'} value={`${posX}, ${posY}`} unit="m" />
        <Field label={locale === 'en' ? 'Heading' : '朝向'} value={yawDeg} unit="°" />
        <Field label={locale === 'en' ? 'Speed' : '速度'} value={vx} unit="m/s" />
        <Field
          label={locale === 'en' ? 'Freshness' : '数据时效'}
          value={!connected ? (locale === 'en' ? 'Offline' : '未连接')
            : !hasOdometry ? (locale === 'en' ? 'No data' : '未收到')
              : stale ? (locale === 'en' ? 'Stale' : '已过期')
                : poseFresh === true ? (locale === 'en' ? 'Fresh' : '最新')
                  : '—'}
          dim={poseFresh !== true || !connected || stale}
        />
      </div>

      {debug && (
        <details className={styles.details}>
          <summary>{locale === 'en' ? 'Internal telemetry' : '底层遥测'}<ChevronDown size={14} /></summary>
          <div className={styles.grid}>
            <Field label="处理频率" value={fmt(processedHz, 1)} unit="Hz" />
            <Field label="雷达输入" value={fmt(lidarHz, 1)} unit="Hz" />
            <Field label="惯导输入" value={fmt(imuHz, 1)} unit="Hz" />
            <Field label="地图变换" value={hasTf ? '正常' : '缺失'} dim={!hasTf} />
            <Field label="匹配点数" value={fmtInt(registeredPoints)} />
            <Field label="地图点数" value={fmtInt(mapPoints)} />
            <Field label="队列" value={`${fmtInt(imuBuffer)} / ${fmtInt(lidarBuffer)}`} dim />
            <Field label="丢帧" value={`${fmtInt(droppedImu)} / ${fmtInt(droppedLidar)}`} dim />
            <Field label="场景" value={sceneMode} dim />
            <Field label="地图加载" value={mapLoaded ? '是' : '否'} dim={!mapLoaded} />
            <Field label="坐标跳变" value={mapFrameJump ? '是' : '否'} dim={!mapFrameJump} />
          </div>
        </details>
      )}
    </>
  )
}

/* ─── Satellite panel ──────────────────────────────────────────── */

function fixTypeLabel(code: number | undefined, locale: Locale): string {
  const zh: Record<number, string> = { 1: '单点', 2: '差分', 4: '高精度固定', 5: '高精度浮点' }
  const en: Record<number, string> = { 1: 'Single', 2: 'Differential', 4: 'Fixed', 5: 'Float' }
  if (code === undefined) return '—'
  return (locale === 'en' ? en[code] : zh[code]) ?? String(code)
}

function GnssPanel({ localNowS, locale, debug }: { localNowS: number; locale: Locale; debug: boolean }) {
  const [snapshot, setSnapshot] = useState<{ data: Record<string, unknown>; receivedAt: number } | null>(null)
  const [error, setError] = useState('')
  useEffect(() => {
    const abort = new AbortController()
    let timer: ReturnType<typeof setTimeout>
    async function poll() {
      try {
        const started = Date.now() / 1000
        const data = await sensorRequest('/api/v1/geography/location', abort.signal)
        if (abort.signal.aborted) return
        setSnapshot({ data, receivedAt: started }); setError('')
      } catch (cause) {
        if (abort.signal.aborted) return
        setSnapshot(null); setError(cause instanceof Error ? cause.message : String(cause))
      } finally { if (!abort.signal.aborted) timer = setTimeout(() => void poll(), 1000) }
    }
    void poll()
    return () => { abort.abort(); clearTimeout(timer) }
  }, [])
  const data = snapshot?.data
  const age = typeof data?.age_s === 'number' ? data.age_s + Math.max(0, localNowS - snapshot!.receivedAt) : undefined
  const ready = data?.state === 'ready' && age !== undefined && age <= 3
  const location = ready ? object(data!, 'location') : {}
  const states: Record<string, string> = locale === 'en'
    ? { unavailable: 'Disconnected', invalid: 'Invalid data', no_fix: 'No fix', stale: 'Stale' }
    : { unavailable: '未接入', invalid: '数据无效', no_fix: '搜索信号', stale: '已过期' }
  return <>
    <Header
      title={locale === 'en' ? 'Satellite positioning' : '卫星定位'}
      live={ready}
      status={ready ? (locale === 'en' ? 'Active' : '已定位')
        : error ? (locale === 'en' ? 'Unavailable' : '读取失败')
          : data?.state === 'ready' ? (locale === 'en' ? 'Stale' : '已过期')
            : states[String(data?.state)] ?? (locale === 'en' ? 'Loading' : '读取中')}
    />
    {ready ? <div className={styles.grid}>
      <Field label={locale === 'en' ? 'Latitude' : '纬度'} value={fmt(num(location, 'latitude'), 7)} unit="°" />
      <Field label={locale === 'en' ? 'Longitude' : '经度'} value={fmt(num(location, 'longitude'), 7)} unit="°" />
      <Field label={locale === 'en' ? 'Accuracy' : '精度'} value={fmt(num(location, 'accuracy_m'), 3)} unit="m" />
      <Field label={locale === 'en' ? 'Fix quality' : '定位级别'} value={fixTypeLabel(num(location, 'fix_type'), locale)} />
      <Field label={locale === 'en' ? 'Age' : '更新间隔'} value={fmt(age, 1)} unit="s" />
    </div> : <Empty text={error ? (debug ? error : (locale === 'en' ? 'Satellite data unavailable' : '卫星数据读取失败')) : (locale === 'en' ? 'No satellite fix' : '暂无卫星定位')} />}
  </>
}

/* ─── Fusion panel ─────────────────────────────────────────────── */

interface FusionStatusData {
  aligned?: boolean
  fused_count?: number
  residual_m?: number
  alpha?: number
  rtk_available?: boolean
  last_fuse_age_s?: number
}

function FusionPanel({ sseState, locale }: { sseState: SSEState; locale: Locale }) {
  const d = sseState.gnssFusion?.data as FusionStatusData | undefined
  const hasData = d != null
  const aligned = d?.aligned ?? false

  if (!hasData) {
    return (
      <>
        <Header title={locale === 'en' ? 'Satellite fusion' : '卫星融合'} live={false} status={locale === 'en' ? 'Off' : '未开启'} />
        <Empty text={locale === 'en' ? 'Fusion inactive' : '未开启卫星融合'} />
      </>
    )
  }

  return (
    <>
      <Header
        title={locale === 'en' ? 'Satellite fusion' : '卫星融合'}
        live={aligned}
        status={aligned ? (locale === 'en' ? 'Aligned' : '已对齐') : (locale === 'en' ? 'Aligning' : '对齐中')}
      />

      <div className={styles.grid}>
        <Field label={locale === 'en' ? 'Updates' : '融合次数'} value={String(d!.fused_count ?? 0)} />
        <Field label={locale === 'en' ? 'Weight' : '融合权重'} value={fmt(d!.alpha, 2)} />
        <Field label={locale === 'en' ? 'Offset' : '偏差'} value={fmt(d!.residual_m, 3)} unit="m" />
        <Field label={locale === 'en' ? 'Age' : '更新间隔'} value={fmt(d!.last_fuse_age_s, 1)} unit="s" dim />
        <Field label={locale === 'en' ? 'High precision' : '高精度差分'} value={d!.rtk_available ? (locale === 'en' ? 'Available' : '可用') : (locale === 'en' ? 'Unavailable' : '不可用')} dim />
      </div>
    </>
  )
}

/* ─── Shared atoms ─────────────────────────────────────────────── */

function Header({ title, live, status }: {
  title: string
  live: boolean
  status: string
}) {
  return (
    <div className={styles.header}>
      <span className={styles.title}>
        <span className={live ? styles.dotLive : styles.dot} />
        {title}
      </span>
      <span className={styles.status}>{status}</span>
    </div>
  )
}

function Field({
  label, value, unit, dim, title,
}: {
  label: string
  value: string
  unit?: string
  dim?: boolean
  title?: string
}) {
  return (
    <div className={styles.field} title={title}>
      <span className={styles.fieldLabel}>{label}</span>
      <span className={dim ? styles.fieldValueDim : styles.fieldValue}>
        {value}
        {unit && <span className={styles.fieldUnit}> {unit}</span>}
      </span>
    </div>
  )
}

function Empty({ text }: { text: string }) {
  return (
    <div className={styles.empty}>
      <div className={styles.emptyText}>{text}</div>
    </div>
  )
}

function fmt(n: number | undefined, digits = 2): string {
  return typeof n === 'number' && Number.isFinite(n) ? n.toFixed(digits) : '—'
}
