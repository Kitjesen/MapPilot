import { useEffect, useRef, useState } from 'react'
import { ArrowDown, ArrowUp, Calendar, Download, Globe2, KeyRound, LocateFixed, MapPin, Navigation, Plus, Route, Search, Square, Trash2, Upload, X } from 'lucide-react'
import { ModalShell } from './Modal'
import { InspectionCalendar } from './InspectionCalendar'
import * as api from '../services/api'
import type { InspectionRoute, InspectionTaskStatusResponse, MapInfo } from '../types'
import { text, type Locale } from '../i18n'
import { dashboardFetch } from '../services/observationMode'
import { GEOGRAPHIC_DRAFT_KEY, MAX_GEOGRAPHIC_POINTS, geographicPoint, parseGeographicPoints,
  serializeGeographicPoints, type GeographicDatum, type GeographicPoint } from '../services/geographicPoints'
import { operatorReasonMessage } from '../services/navigationStatus'
import styles from './GeographicPlanner.module.css'

const TILE_SIZE = 256
const MIN_ZOOM = 4
const MAX_ZOOM = 18

function wgs84ToGcj02(lng: number, lat: number): [number, number] {
  if (lng < 72.004 || lng > 137.8347 || lat < 0.8293 || lat > 55.8271) return [lng, lat]
  const a = 6378245.0
  const ee = 0.00669342162296594323
  const x = lng - 105.0
  const y = lat - 35.0
  let dlat = -100 + 2 * x + 3 * y + 0.2 * y * y + 0.1 * x * y + 0.2 * Math.sqrt(Math.abs(x))
    + (20 * Math.sin(6 * x * Math.PI) + 20 * Math.sin(2 * x * Math.PI)) * 2 / 3
    + (20 * Math.sin(y * Math.PI) + 40 * Math.sin(y / 3 * Math.PI)) * 2 / 3
    + (160 * Math.sin(y / 12 * Math.PI) + 320 * Math.sin(y * Math.PI / 30)) * 2 / 3
  let dlng = 300 + x + 2 * y + 0.1 * x * x + 0.1 * x * y + 0.1 * Math.sqrt(Math.abs(x))
    + (20 * Math.sin(6 * x * Math.PI) + 20 * Math.sin(2 * x * Math.PI)) * 2 / 3
    + (20 * Math.sin(x * Math.PI) + 40 * Math.sin(x / 3 * Math.PI)) * 2 / 3
    + (150 * Math.sin(x / 12 * Math.PI) + 300 * Math.sin(x / 30 * Math.PI)) * 2 / 3
  const rad = (lat * Math.PI) / 180
  const magic = 1 - ee * Math.sin(rad) ** 2
  const sqrtM = Math.sqrt(magic)
  dlat = (dlat * 180) / (((a * (1 - ee)) / (magic * sqrtM)) * Math.PI)
  dlng = (dlng * 180) / ((a / sqrtM) * Math.cos(rad) * Math.PI)
  return [lng + dlng, lat + dlat]
}

function toGcj02(pt: { longitude: number; latitude: number; datum: string }): [number, number] {
  return pt.datum === 'WGS84' ? wgs84ToGcj02(pt.longitude, pt.latitude) : [pt.longitude, pt.latitude]
}

function lngLatToWorld(lng: number, lat: number, zoom: number): [number, number] {
  const scale = TILE_SIZE * Math.pow(2, zoom)
  const x = ((lng + 180) / 360) * scale
  const clamped = Math.max(-85.05112878, Math.min(85.05112878, lat))
  const sin = Math.sin((clamped * Math.PI) / 180)
  const y = (0.5 - Math.log((1 + sin) / (1 - sin)) / (4 * Math.PI)) * scale
  return [x, y]
}

function worldToLngLat(x: number, y: number, zoom: number): [number, number] {
  const scale = TILE_SIZE * Math.pow(2, zoom)
  const lng = (x / scale) * 360 - 180
  const n = Math.PI - (2 * Math.PI * y) / scale
  const lat = (180 / Math.PI) * Math.atan(0.5 * (Math.exp(n) - Math.exp(-n)))
  return [lng, lat]
}

function tileUrl(mode: 'street' | 'satellite' | 'sat-labels', x: number, y: number, z: number): string {
  const s = ((x + y) & 3) + 1
  if (mode === 'street') {
    return `https://webrd0${s}.is.autonavi.com/appmaptile?lang=zh_cn&size=1&scale=2&style=8&x=${x}&y=${y}&z=${z}`
  }
  if (mode === 'satellite') {
    return `https://webst0${s}.is.autonavi.com/appmaptile?style=6&x=${x}&y=${y}&z=${z}`
  }
  return `https://webst0${s}.is.autonavi.com/appmaptile?style=8&x=${x}&y=${y}&z=${z}`
}

function isDebugMode(): boolean {
  return typeof window !== 'undefined' && new URLSearchParams(window.location.search).get('debug') === '1'
}

function inspectionTaskStateLabel(state: string | null | undefined, locale: Locale, debug: boolean): string {
  const raw = (state ?? '').trim()
  if (!raw) return text(locale, 'Unknown', '未知状态')
  const normalized = raw.toUpperCase()
  const labels: Record<string, [string, string]> = {
    IDLE: ['Idle', '空闲'],
    PENDING: ['Pending', '等待中'],
    ACCEPTED: ['Accepted', '已受理'],
    PLANNING: ['Planning', '规划中'],
    EXECUTING: ['Running', '执行中'],
    RUNNING: ['Running', '执行中'],
    PAUSED: ['Paused', '已暂停'],
    RECOVERING: ['Recovering', '恢复中'],
    SUCCESS: ['Completed', '已完成'],
    DONE: ['Completed', '已完成'],
    REACHED: ['Completed', '已完成'],
    FAILED: ['Failed', '已失败'],
    CANCELLED: ['Cancelled', '已取消'],
    UNKNOWN: ['Unknown', '未知状态'],
  }
  if (labels[normalized]) return text(locale, ...labels[normalized])
  return debug ? raw : text(locale, 'Unknown', '未知状态')
}

function inspectionTaskReasonLabel(reason: string | null | undefined, locale: Locale, debug: boolean): string {
  const raw = (reason ?? '').trim()
  if (!raw) return ''
  if (debug) return raw
  const mapped = operatorReasonMessage(raw, locale)
  if (mapped && mapped !== raw) return mapped
  return /^[a-z0-9_.:-]+$/i.test(raw) ? '' : raw
}

function InspectionPlans({ locale }: { locale: Locale }) {
  const debugMode = isDebugMode()
  const [maps, setMaps] = useState<MapInfo[]>([])
  const [mapId, setMapId] = useState('')
  const [routes, setRoutes] = useState<InspectionRoute[]>([])
  const [routeError, setRouteError] = useState('')
  const [taskId, setTaskId] = useState('')
  const [taskSeq, setTaskSeq] = useState(0)
  const [task, setTask] = useState<InspectionTaskStatusResponse | null>(null)
  const [taskError, setTaskError] = useState('')
  useEffect(() => {
    let active = true
    void api.fetchMaps().then(result => {
      if (active) {
        setMaps(result)
        setMapId(current => current || result.find(map => map.is_active)?.name || result[0]?.name || '')
      }
    })
      .catch(reason => { if (active) setRouteError(String(reason.message)) })
    return () => { active = false }
  }, [])
  useEffect(() => {
    if (!mapId) return
    let active = true
    void api.fetchInspectionRoutes(mapId).then(result => {
      if (active) { setRoutes(result.routes); setRouteError('') }
    })
      .catch(reason => { if (active) setRouteError(reason.message === 'inspection service is unavailable' ? '巡检路线服务未连接' : String(reason.message)) })
    return () => { active = false }
  }, [mapId])
  useEffect(() => {
    if (!taskId) return
    let active = true
    void api.fetchInspectionTask(taskId).then(result => {
      if (active) { setTask(result); setTaskError('') }
    })
      .catch(reason => { if (active) setTaskError(String(reason.message)) })
    return () => { active = false }
  }, [taskId, taskSeq])
  const taskReason = inspectionTaskReasonLabel(task?.reason, locale, debugMode)
  return <>
    <InspectionCalendar locale={locale} routes={routes} routeUnavailable={Boolean(routeError)}
      onSelectMap={nextMapId => {
        if (!nextMapId || nextMapId === mapId) return
        setMapId(nextMapId)
        setRoutes([])
        setRouteError('')
      }}
      routeSettings={<details className={styles.routeSource}><summary>路线来源</summary>
        <label className={styles.mapChoice}><span>地图</span><select aria-label="巡检计划本地地图" value={mapId} onChange={event => {
          setMapId(event.target.value); setRoutes([]); setRouteError('')
        }}>{!maps.length && !mapId && <option value="">暂无已保存地图</option>}{mapId && !maps.some(map => map.name === mapId) && <option value={mapId}>{mapId}</option>}{maps.map(map => <option key={map.name} value={map.name}>{map.name}</option>)}</select></label>
        {routeError && <p className={styles.error} role="status">{routeError}</p>}
      </details>} onOpenTask={id => { setTask(null); setTaskError(''); setTaskId(id); setTaskSeq(seq => seq + 1) }} />
    {taskId && <section className={styles.taskSnapshot} aria-label="计划任务回执"><strong>任务回执</strong>
      {debugMode && <span>{taskId}</span>}
      <span>{task ? inspectionTaskStateLabel(task.current_state, locale, debugMode) : taskError ? (debugMode ? `回执读取失败：${taskError}` : '回执读取失败') : '正在读取…'}</span>
      {task && <span>{task.execution_confirmed ? '执行已确认' : '执行待确认'}{taskReason ? ` · ${taskReason}` : ''}</span>}
      <button onClick={() => { setTaskId(''); setTask(null); setTaskError('') }}>收起</button></section>}
  </>
}

function CityMap({
  points,
  pois,
  routePolyline,
  robotPosition,
  onBoundsChange,
  onPick,
}: {
  points: GeographicPoint[]
  pois: api.GeographicPoiItem[]
  routePolyline: [number, number][]
  robotPosition: { longitude: number; latitude: number; datum: string } | null
  onBoundsChange: (bounds: [number, number, number, number]) => void
  onPick: (longitude: number, latitude: number) => void
}) {
  const stageRef = useRef<HTMLDivElement>(null)
  const [size, setSize] = useState({ width: 520, height: 320 })
  const [view, setView] = useState({ lng: 121.5092, lat: 31.3025, zoom: 15 })
  const [layer, setLayer] = useState<'street' | 'satellite'>('street')
  const lastFitKey = useRef('')
  const dragRef = useRef<{ active: boolean; moved: boolean; sx: number; sy: number; wx: number; wy: number }>({
    active: false, moved: false, sx: 0, sy: 0, wx: 0, wy: 0,
  })

  useEffect(() => {
    const el = stageRef.current
    if (!el) return
    const updateSize = () => setSize({ width: el.clientWidth || 520, height: el.clientHeight || 320 })
    updateSize()
    const obs = new ResizeObserver(updateSize)
    obs.observe(el)
    return () => obs.disconnect()
  }, [])

  useEffect(() => {
    const [cx, cy] = lngLatToWorld(view.lng, view.lat, view.zoom)
    const [minLng, maxLat] = worldToLngLat(cx - size.width / 2, cy - size.height / 2, view.zoom)
    const [maxLng, minLat] = worldToLngLat(cx + size.width / 2, cy + size.height / 2, view.zoom)
    onBoundsChange([minLng, minLat, maxLng, maxLat])
  }, [view, size, onBoundsChange])

  useEffect(() => {
    const fitTargets: [number, number][] = [
      ...routePolyline,
      ...points.map(toGcj02),
      ...pois.map(p => [p.longitude, p.latitude] as [number, number]),
      ...(robotPosition ? [toGcj02(robotPosition)] : []),
    ]
    if (!fitTargets.length) return
    const fitKey = `${points.map(p => `${p.longitude.toFixed(5)},${p.latitude.toFixed(5)}`).join(';')}|${routePolyline.length}|${pois.length}|${robotPosition ? 'r' : ''}`
    if (fitKey === lastFitKey.current) return
    lastFitKey.current = fitKey
    if (fitTargets.length === 1) {
      setView(prev => ({ lng: fitTargets[0][0], lat: fitTargets[0][1], zoom: Math.max(prev.zoom, 16) }))
      return
    }
    let minLng = Infinity, maxLng = -Infinity, minLat = Infinity, maxLat = -Infinity
    for (const [lng, lat] of fitTargets) {
      if (lng < minLng) minLng = lng
      if (lng > maxLng) maxLng = lng
      if (lat < minLat) minLat = lat
      if (lat > maxLat) maxLat = lat
    }
    const w = Math.max(180, size.width - 96)
    const h = Math.max(160, size.height - 96)
    let chosen = MIN_ZOOM
    for (let z = MAX_ZOOM; z >= MIN_ZOOM; z--) {
      const [x0, y0] = lngLatToWorld(minLng, maxLat, z)
      const [x1, y1] = lngLatToWorld(maxLng, minLat, z)
      if (Math.abs(x1 - x0) <= w && Math.abs(y1 - y0) <= h) { chosen = z; break }
    }
    setView({ lng: (minLng + maxLng) / 2, lat: (minLat + maxLat) / 2, zoom: chosen })
  }, [points, pois, routePolyline, robotPosition, size.width, size.height])

  const [cx, cy] = lngLatToWorld(view.lng, view.lat, view.zoom)
  const left = cx - size.width / 2
  const top = cy - size.height / 2
  const maxIndex = Math.pow(2, view.zoom)
  const minTX = Math.floor(left / TILE_SIZE) - 1
  const maxTX = Math.floor((left + size.width) / TILE_SIZE) + 1
  const minTY = Math.max(0, Math.floor(top / TILE_SIZE) - 1)
  const maxTY = Math.min(maxIndex - 1, Math.floor((top + size.height) / TILE_SIZE) + 1)

  const tiles: { key: string; url: string; labelUrl?: string; x: number; y: number }[] = []
  for (let tx = minTX; tx <= maxTX; tx++) {
    const wrappedX = ((tx % maxIndex) + maxIndex) % maxIndex
    for (let ty = minTY; ty <= maxTY; ty++) {
      tiles.push({
        key: `${layer}:${view.zoom}:${tx}:${ty}`,
        url: tileUrl(layer, wrappedX, ty, view.zoom),
        labelUrl: layer === 'satellite' ? tileUrl('sat-labels', wrappedX, ty, view.zoom) : undefined,
        x: Math.round(tx * TILE_SIZE - left),
        y: Math.round(ty * TILE_SIZE - top),
      })
    }
  }

  const project = (lng: number, lat: number): [number, number] => {
    const [px, py] = lngLatToWorld(lng, lat, view.zoom)
    return [size.width / 2 + (px - cx), size.height / 2 + (py - cy)]
  }

  const routeSvgPoints = routePolyline.length >= 2
    ? routePolyline.map(([lng, lat]) => {
        const [sx, sy] = project(lng, lat)
        return `${sx.toFixed(1)},${sy.toFixed(1)}`
      }).join(' ')
    : ''

  return <div className={styles.mapPanel}>
    <div
      ref={stageRef}
      className={styles.tileStage}
      onPointerDown={event => {
        if (event.button !== 0) return
        const [wx, wy] = lngLatToWorld(view.lng, view.lat, view.zoom)
        dragRef.current = { active: true, moved: false, sx: event.clientX, sy: event.clientY, wx, wy }
        event.currentTarget.setPointerCapture(event.pointerId)
      }}
      onPointerMove={event => {
        if (!dragRef.current.active) return
        const dx = event.clientX - dragRef.current.sx
        const dy = event.clientY - dragRef.current.sy
        if (Math.hypot(dx, dy) > 4) dragRef.current.moved = true
        if (!dragRef.current.moved) return
        const [lng, lat] = worldToLngLat(dragRef.current.wx - dx, dragRef.current.wy - dy, view.zoom)
        setView(prev => ({ ...prev, lng, lat }))
      }}
      onPointerUp={event => {
        if (!dragRef.current.active) return
        const moved = dragRef.current.moved
        dragRef.current.active = false
        if (!moved) {
          const rect = event.currentTarget.getBoundingClientRect()
          const [lng, lat] = worldToLngLat(
            cx + (event.clientX - rect.left - size.width / 2),
            cy + (event.clientY - rect.top - size.height / 2),
            view.zoom,
          )
          onPick(lng, lat)
        }
      }}
      onWheel={event => {
        event.preventDefault()
        const delta = event.deltaY < 0 ? 1 : -1
        const nextZoom = Math.max(MIN_ZOOM, Math.min(MAX_ZOOM, view.zoom + delta))
        if (nextZoom === view.zoom) return
        const rect = event.currentTarget.getBoundingClientRect()
        const sx = event.clientX - rect.left
        const sy = event.clientY - rect.top
        const [anchorLng, anchorLat] = worldToLngLat(cx + (sx - size.width / 2), cy + (sy - size.height / 2), view.zoom)
        const [ax, ay] = lngLatToWorld(anchorLng, anchorLat, nextZoom)
        const [newLng, newLat] = worldToLngLat(ax - (sx - size.width / 2), ay - (sy - size.height / 2), nextZoom)
        setView({ lng: newLng, lat: newLat, zoom: nextZoom })
      }}
    >
      <div className={styles.tileLayer}>
        {tiles.map(t => <img key={t.key} className={styles.tileImg} src={t.url} alt="" referrerPolicy="no-referrer" style={{ transform: `translate3d(${t.x}px, ${t.y}px, 0)` }} />)}
        {layer === 'satellite' && tiles.map(t => t.labelUrl && <img key={`${t.key}:lbl`} className={styles.tileImg} src={t.labelUrl} alt="" referrerPolicy="no-referrer" style={{ transform: `translate3d(${t.x}px, ${t.y}px, 0)` }} />)}
      </div>
      <svg className={styles.vectorLayer} viewBox={`0 0 ${size.width} ${size.height}`}>
        {routeSvgPoints && <>
          <polyline points={routeSvgPoints} fill="none" stroke="rgba(255,255,255,0.92)" strokeWidth={9} strokeLinecap="round" strokeLinejoin="round" />
          <polyline points={routeSvgPoints} fill="none" stroke="#2563eb" strokeWidth={5} strokeLinecap="round" strokeLinejoin="round" />
        </>}
      </svg>
      <div className={styles.markerLayer}>
        {pois.map((p, idx) => {
          const [sx, sy] = project(p.longitude, p.latitude)
          return <div key={`poi-${p.poi_id || idx}`} className={styles.pin} style={{ left: `${sx}px`, top: `${sy}px` }}>
            <span className={`${styles.pinTag} ${styles.pinTagPoi}`}>{p.name}</span>
            <span className={styles.pinDot} />
          </div>
        })}
        {points.map((pt, idx) => {
          const [glng, glat] = toGcj02(pt)
          const [sx, sy] = project(glng, glat)
          const isEnd = idx === points.length - 1
          return <div key={`pt-${idx}`} className={styles.pin} style={{ left: `${sx}px`, top: `${sy}px` }}>
            <span className={styles.pinTag}>{idx + 1}. {pt.name}</span>
            <span className={`${styles.pinDot} ${isEnd ? styles.pinDotEnd : ''}`} />
          </div>
        })}
        {robotPosition && (() => {
          const [glng, glat] = toGcj02(robotPosition)
          const [sx, sy] = project(glng, glat)
          return <div className={`${styles.pin} ${styles.pinRobot}`} style={{ left: `${sx}px`, top: `${sy}px` }}>
            <span className={`${styles.pinTag} ${styles.pinTagRobot}`}>机器人</span>
            <span className={`${styles.pinDot} ${styles.pinDotRobot}`} />
          </div>
        })()}
      </div>
    </div>
    <div className={styles.mapControls}>
      <button type="button" data-active={layer === 'street'} onClick={() => setLayer('street')}>街道图</button>
      <button type="button" data-active={layer === 'satellite'} onClick={() => setLayer('satellite')}>卫星图</button>
    </div>
    <div className={styles.zoomControls}>
      <button type="button" aria-label="放大" onClick={() => setView(v => ({ ...v, zoom: Math.min(MAX_ZOOM, v.zoom + 1) }))}>+</button>
      <button type="button" aria-label="缩小" onClick={() => setView(v => ({ ...v, zoom: Math.max(MIN_ZOOM, v.zoom - 1) }))}>−</button>
    </div>
    <span className={styles.mapMessage}>点击地图选点</span>
  </div>
}

function GeographicPlanner({ locale, onClose }: { locale: Locale; onClose: () => void }) {
  const [initial] = useState(() => {
    try {
      const stored = localStorage.getItem(GEOGRAPHIC_DRAFT_KEY)
      return { points: stored ? parseGeographicPoints(stored) : [], error: '' }
    } catch { return { points: [], error: '草稿读取失败' } }
  })
  const [points, setPoints] = useState<GeographicPoint[]>(initial.points)
  const [error, setError] = useState(initial.error)
  const [notice, setNotice] = useState('')
  const [name, setName] = useState('')
  const [longitude, setLongitude] = useState('')
  const [latitude, setLatitude] = useState('')
  const [datum, setDatum] = useState<GeographicDatum>('WGS84')
  const [locating, setLocating] = useState(false)
  const [robotPos, setRobotPos] = useState<{ longitude: number; latitude: number; datum: string } | null>(null)
  const [routePolyline, setRoutePolyline] = useState<[number, number][]>([])
  const [routeSummary, setRouteSummary] = useState('')
  const [routing, setRouting] = useState(false)
  const [navRunning, setNavRunning] = useState(false)
  const [settingsOpen, setSettingsOpen] = useState(false)
  const [searchCity, setSearchCity] = useState('上海')
  const [searchQuery, setSearchQuery] = useState('')
  const [searching, setSearching] = useState(false)
  const [pois, setPois] = useState<api.GeographicPoiItem[]>([])
  const mapBoundsRef = useRef<[number, number, number, number] | undefined>(undefined)
  const [amapKey, setAmapKey] = useState('')
  const [amapScode, setAmapScode] = useState('')
  const [amapWebKey, setAmapWebKey] = useState('')
  const [savingKeys, setSavingKeys] = useState(false)
  const fileInput = useRef<HTMLInputElement>(null)
  const locationRequest = useRef<AbortController | null>(null)
  useEffect(() => () => locationRequest.current?.abort(), [])
  useEffect(() => {
    let active = true
    const poll = () => {
      void dashboardFetch('/api/v1/geography/location', { cache: 'no-store' })
        .then(r => (r.ok ? r.json() : null))
        .then(data => {
          if (!active || !data || data.state !== 'ready' || !data.location) return
          setRobotPos({
            longitude: Number(data.location.longitude),
            latitude: Number(data.location.latitude),
            datum: 'WGS84',
          })
        })
        .catch(() => {})
    }
    poll()
    const timer = window.setInterval(poll, 1000)
    return () => { active = false; window.clearInterval(timer) }
  }, [])

  async function planRoute() {
    const dest = points[points.length - 1]
    if (!dest) { setError('请先添加终点'); return }
    const origin = robotPos ?? (points.length >= 2 ? points[0] : undefined)
    setRouting(true)
    setError('')
    try {
      const res = await api.planGeographicRoute({
        ...(origin ? { origin } : {}),
        destination: { longitude: dest.longitude, latitude: dest.latitude, datum: dest.datum },
      })
      if (!res.ok || !res.polyline_gcj02?.length) throw new Error(res.error || '路线规划失败')
      setRoutePolyline(res.polyline_gcj02)
      const dist = Math.round(res.distance_m ?? 0)
      const mins = Math.max(1, Math.round((res.duration_s ?? 0) / 60))
      setRouteSummary(`${dist} m · ${mins} 分钟`)
      setNotice('路线已就绪')
    } catch (reason) {
      setError(reason instanceof Error ? reason.message : '路线规划失败')
    } finally {
      setRouting(false)
    }
  }

  async function toggleOpenXNav() {
    setError('')
    if (navRunning) {
      try {
        await api.stopOpenXNav()
        setNavRunning(false)
        setNotice('已停止')
      } catch (reason) {
        setError(reason instanceof Error ? reason.message : '停止失败')
      }
      return
    }
    const dest = points[points.length - 1]
    if (!dest) { setError('请先添加终点'); return }
    try {
      await api.startOpenXNav({
        destination: { name: dest.name, longitude: dest.longitude, latitude: dest.latitude, datum: dest.datum },
        ...(routePolyline.length ? { polyline_gcj02: routePolyline } : {}),
      })
      setNavRunning(true)
      setNotice('已开始导航')
    } catch (reason) {
      setError(reason instanceof Error ? reason.message : '启动失败')
    }
  }

  async function searchPlaces(event: React.FormEvent) {
    event.preventDefault()
    if (!searchQuery.trim()) return
    setSearching(true)
    setError('')
    try {
      const res = await api.searchGeographicPois({
        keywords: searchQuery.trim(),
        city: searchCity.trim(),
        bounds_gcj02: mapBoundsRef.current,
        limit: 6,
      })
      if (!res.ok) throw new Error(res.error || '搜索失败')
      setPois(res.pois)
      if (!res.pois.length) setNotice('未找到地点')
    } catch (reason) {
      setError(reason instanceof Error ? reason.message : '搜索失败')
    } finally {
      setSearching(false)
    }
  }

  async function saveMapKeys(event: React.FormEvent) {
    event.preventDefault()
    if (!amapKey.trim() && !amapScode.trim() && !amapWebKey.trim()) {
      setError('请填入密钥')
      return
    }
    setSavingKeys(true)
    setError('')
    try {
      const cfg = await api.saveAMapConfig({
        key: amapKey.trim() || null,
        security_code: amapScode.trim() || null,
        web_key: amapWebKey.trim() || null,
      })
      setAmapKey(''); setAmapScode(''); setAmapWebKey('')
      if (cfg.has_web_key) {
        const check = await api.verifyAMapWebKey()
        if (!check.ok) throw new Error(check.error || '算路校验失败')
      }
      setSettingsOpen(false)
      setNotice('密钥已生效')
    } catch (reason) {
      setError(reason instanceof Error ? reason.message : '保存失败')
    } finally {
      setSavingKeys(false)
    }
  }

  function update(next: GeographicPoint[]) {
    if (next.length > MAX_GEOGRAPHIC_POINTS) throw new Error('最多保存 500 个点位')
    localStorage.setItem(GEOGRAPHIC_DRAFT_KEY, serializeGeographicPoints(next))
    setPoints(next)
    setError('')
    setNotice('已保存')
  }
  function change(next: GeographicPoint[]) {
    try { update(next) } catch (reason) { setError(reason instanceof Error ? reason.message : '保存失败') }
  }
  async function importFile(file: File) {
    try {
      if (file.size > 1_000_000) throw new Error('文件不能超过 1 MB')
      const imported = parseGeographicPoints(await file.text())
      if (!imported.length) throw new Error('文件中没有点位')
      update([...points, ...imported])
      setNotice(`已导入 ${imported.length} 个点位`)
    } catch (reason) { setError(reason instanceof Error ? reason.message : '导入失败') }
  }
  async function locate() {
    setLocating(true)
    setError('')
    const controller = new AbortController()
    locationRequest.current = controller
    const timeout = window.setTimeout(() => controller.abort(), 6000)
    try {
      const response = await dashboardFetch('/api/v1/geography/location', { signal: controller.signal, cache: 'no-store' })
      if (!response.ok) throw new Error('定位服务未连接')
      const result = await response.json()
      if (result.state !== 'ready' || !result.location) {
        const reasons: Record<string, string> = { unavailable: '未接入卫星定位', no_fix: '卫星定位未就绪',
          stale: '卫星定位已过期', invalid: '卫星定位异常' }
        throw new Error(reasons[result.state] ?? '无法读取机器人位置')
      }
      const point = geographicPoint({ ...result.location, name: '机器人位置', datum: 'WGS84' })
      setLongitude(String(point.longitude)); setLatitude(String(point.latitude)); setDatum(point.datum)
      setName(point.name); setNotice('已填入机器人位置')
    } catch (reason) { if (!controller.signal.aborted) setError(reason instanceof Error ? reason.message : '定位读取失败')
      else setError('定位读取超时') }
    finally { window.clearTimeout(timeout); setLocating(false) }
  }
  function exportDraft() {
    const url = URL.createObjectURL(new Blob([serializeGeographicPoints(points)], { type: 'application/json' }))
    const anchor = document.createElement('a'); anchor.href = url; anchor.download = 'lingtu-geographic-points.json'; anchor.click()
    window.setTimeout(() => URL.revokeObjectURL(url), 1000)
  }
  return <ModalShell open title={text(locale, 'City map', '城市地图')} onClose={onClose} className={styles.dialog}
    headerAction={<button className={styles.close} data-modal-cancel onClick={onClose} aria-label="关闭城市地图"><X size={18} /></button>}>
    <div className={styles.toolbar}>
      <span>园区／街区 <b>{points.length} 个点位</b>{routeSummary ? ` · ${routeSummary}` : ''}</span>
      <div>
        <button type="button" onClick={() => setSettingsOpen(open => !open)}><KeyRound size={15} />地图密钥</button>
        <button type="button" disabled={!points.length || routing} onClick={() => void planRoute()}><Route size={15} />{routing ? '规划中' : '规划路线'}</button>
        <button type="button" disabled={!points.length && !navRunning} onClick={() => void toggleOpenXNav()}>{navRunning ? <><Square size={14} />停止导航</> : <><Navigation size={15} />开始导航</>}</button>
        <button onClick={() => fileInput.current?.click()}><Upload size={15} />导入点位</button>
        <button onClick={exportDraft} disabled={!points.length} aria-label="导出点位"><Download size={15} /></button>
      </div>
      <input ref={fileInput} type="file" hidden accept=".json,.geojson,application/json,application/geo+json" onChange={event => {
        const file = event.target.files?.[0]; if (file) void importFile(file); event.target.value = ''
      }} />
    </div>
    {settingsOpen && <form className={styles.entry} onSubmit={event => void saveMapKeys(event)}>
      <label><span>地图 Key</span><input type="password" autoComplete="off" placeholder="选填" value={amapKey} onChange={e => setAmapKey(e.target.value)} /></label>
      <label><span>安全密钥</span><input type="password" autoComplete="off" placeholder="选填" value={amapScode} onChange={e => setAmapScode(e.target.value)} /></label>
      <label><span>算路 Key</span><input type="password" autoComplete="off" placeholder="Web服务" value={amapWebKey} onChange={e => setAmapWebKey(e.target.value)} /></label>
      <button type="submit" disabled={savingKeys} className={styles.add}>{savingKeys ? '校验中' : '保存并测试'}</button>
    </form>}
    <form className={styles.searchBar} onSubmit={event => void searchPlaces(event)}>
      <input aria-label="城市" placeholder="城市" value={searchCity} onChange={e => setSearchCity(e.target.value)} />
      <input aria-label="搜索地点" placeholder="搜店铺、建筑或地标" value={searchQuery} onChange={e => setSearchQuery(e.target.value)} />
      <button type="submit" disabled={searching}><Search size={14} />{searching ? '搜索中' : '搜索'}</button>
    </form>
    {pois.length > 0 && <ul className={styles.poiResults}>
      {pois.map((poi, idx) => <li key={poi.poi_id || idx}>
        <div className={styles.poiMeta}><strong>{poi.name}</strong><span>{poi.address || `${poi.cityname} ${poi.adname}`.trim()}</span></div>
        <button type="button" onClick={() => {
          change([...points, geographicPoint({ name: poi.name, longitude: poi.longitude, latitude: poi.latitude, datum: 'GCJ02' })])
          setPois([])
        }}><Plus size={13} />加入路线</button>
      </li>)}
    </ul>}
    <div className={styles.layout}>
      <CityMap
        points={points}
        pois={pois}
        routePolyline={routePolyline}
        robotPosition={robotPos}
        onBoundsChange={bounds => { mapBoundsRef.current = bounds }}
        onPick={(lng, lat) => { setLongitude(lng.toFixed(7)); setLatitude(lat.toFixed(7)); setDatum('GCJ02'); setNotice('已填入地图选点') }}
      />
      <section className={styles.points} aria-label="巡检地理点草稿">
        <header><strong>巡检点位</strong><span>{points.length}</span></header>
        <ol>{points.map((point, index) => <li key={index}>
          <span className={styles.number}>{index + 1}</span><div className={styles.pointText}><strong>{point.name}</strong>
            <span>{point.longitude.toFixed(6)}, {point.latitude.toFixed(6)}</span></div>
          <div className={styles.pointActions}>
            <button aria-label={`上移 ${point.name}`} disabled={index === 0} onClick={() => { const next = [...points]; [next[index - 1], next[index]] = [next[index], next[index - 1]]; change(next) }}><ArrowUp size={13} /></button>
            <button aria-label={`下移 ${point.name}`} disabled={index === points.length - 1} onClick={() => { const next = [...points]; [next[index + 1], next[index]] = [next[index], next[index + 1]]; change(next) }}><ArrowDown size={13} /></button>
            <button aria-label={`删除 ${point.name}`} onClick={() => change(points.filter((_, i) => i !== index))}><Trash2 size={13} /></button>
          </div>
        </li>)}</ol>
        {!points.length && <div className={styles.empty}><MapPin size={22} /><span>添加第一个巡检点</span></div>}
      </section>
    </div>
    <form className={styles.entry} onSubmit={event => {
      event.preventDefault()
      try {
        if (!longitude.trim() || !latitude.trim()) throw new Error('请填写经度和纬度')
        update([...points, geographicPoint({ name: name || `点位 ${points.length + 1}`, longitude: Number(longitude), latitude: Number(latitude), datum })])
        setName(''); setLongitude(''); setLatitude('')
      } catch (reason) { setError(reason instanceof Error ? reason.message : '点位保存失败') }
    }}>
      <label><span>名称</span><input aria-label="点位名称" maxLength={80} placeholder="巡检点" value={name} onChange={e => setName(e.target.value)} /></label>
      <label><span>经度</span><input aria-label="经度" inputMode="decimal" required value={longitude} onChange={e => setLongitude(e.target.value)} /></label>
      <label><span>纬度</span><input aria-label="纬度" inputMode="decimal" required value={latitude} onChange={e => setLatitude(e.target.value)} /></label>
      <label><span>坐标来源</span><select aria-label="坐标来源" value={datum} onChange={e => setDatum(e.target.value as GeographicDatum)}><option value="WGS84">卫星定位</option><option value="GCJ02">地图选点</option></select></label>
      <button type="submit" className={styles.add}><Plus size={15} />添加</button>
      <button type="button" disabled={locating} onClick={() => void locate()} aria-label="读取机器人当前位置"><LocateFixed size={16} />{locating ? '读取中' : '机器人位置'}</button>
    </form>
    {error && <div className={styles.error} role="alert">{error}</div>}
    {!error && notice && <div className={styles.notice} role="status">{notice}</div>}
  </ModalShell>
}

export function GeographicPlannerButton({ locale, className }: { locale: Locale; className?: string }) {
  const [open, setOpen] = useState(false)
  return <><button type="button" className={className} onClick={() => setOpen(true)}><Globe2 size={15} />{text(locale, 'City map', '城市地图')}</button>
    {open && <GeographicPlanner locale={locale} onClose={() => setOpen(false)} />}</>
}

export function InspectionPlansButton({ locale, className }: { locale: Locale; className?: string }) {
  const [open, setOpen] = useState(false)
  return <>
    <button type="button" className={className} onClick={() => setOpen(true)}>
      <Calendar size={15} />{text(locale, 'Plans', '巡检计划')}
    </button>
    {open && (
      <ModalShell open title={text(locale, 'Inspection plans', '巡检计划')} onClose={() => setOpen(false)} className={styles.dialog}
        headerAction={<button className={styles.close} data-modal-cancel onClick={() => setOpen(false)} aria-label="关闭巡检计划"><X size={18} /></button>}>
        <InspectionPlans locale={locale} />
      </ModalShell>
    )}
  </>
}
