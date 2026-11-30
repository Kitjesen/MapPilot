import { lazy, useEffect, useMemo, useState } from 'react'
import { Pause, Play } from 'lucide-react'
import { SensorMark } from './SensorMark.tsx'
import { useBinaryCloud } from '../../hooks/useBinaryCloud.ts'
import { readDisplay } from '../../services/sensors.ts'
import styles from '../SensorMonitor.module.css'
const Scene = lazy(() => import('../MapGalleryScene.tsx').then(module => ({ default: module.MapGalleryScene })))

const isDebugMode = () => typeof window !== 'undefined' && new URLSearchParams(window.location.search).get('debug') === '1'

export function LidarCard() {
  const debugMode = isDebugMode()
  const [now, setNow] = useState(Date.now)
  useEffect(() => { const timer = setInterval(() => setNow(Date.now()), 1000); return () => clearInterval(timer) }, [])
  const [paused, setPaused] = useState(false)
  const [settings] = useState(readDisplay)
  const scan = useBinaryCloud(paused ? null : '/ws/scan', null, 2)
  const [frozen, setFrozen] = useState<typeof scan | null>(null)
  const cloud = paused ? frozen : scan
  const points = useMemo(() => cloud ? Array.from(cloud.positions) : [], [cloud])
  return <>
    <div className={styles.toolbar}><span className={styles.status} data-live={!paused && !!scan.lastFrameAt && now - scan.lastFrameAt < 3000}>{paused ? '已暂停' : scan.lastFrameAt && now - scan.lastFrameAt < 3000 ? '已连接' : scan.connected ? '等待扫描' : '未连接'}</span><button type="button" onClick={() => { if (!paused) setFrozen(scan); setPaused(!paused) }}>{paused ? <Play size={14} /> : <Pause size={14} />}{paused ? '继续' : '暂停'}</button></div>
    {cloud && cloud.count > 0 ? <div className={styles.viewer}><Scene name="实时激光扫描" points={points} voxelScale={1} pointSize={settings.pointSize} opacity={1} ceiling={null} grid gridStep={1} /></div> : <div className={styles.media}><div className={styles.mediaEmpty}><SensorMark sensor="lidar" size={36} /><p>等待三维扫描</p></div></div>}
    <p className={styles.note}>{cloud?.count ?? '—'} 点{debugMode && cloud?.frameId ? ` · ${cloud.frameId}` : ''}</p>
    {scan.error && <p role="status" className={styles.error}>{debugMode ? scan.error : '点云连接中断'}</p>}
  </>
}

