import { useRef, useState } from 'react'
import { Pause, Play } from 'lucide-react'
import { SensorMark } from './SensorMark.tsx'
import { useCamera } from '../../hooks/useCamera.ts'
import styles from '../SensorMonitor.module.css'

function cameraErrorLabel(error: string): string {
  if (error === 'socket') return '连接失败'
  return '画面异常'
}

export function CameraCard() {
  const [paused, setPaused] = useState(false)
  const camera = useCamera(paused ? '' : '/ws/camera')
  const [last, setLast] = useState<{ url: string; received: number | null } | null>(null)
  // Freeze a data URL because useCamera releases its blob URL when paused.
  const image = useRef<HTMLImageElement>(null)
  return <>
    <div className={styles.toolbar}><span className={styles.status} data-live={!paused && !!camera.imgSrc}>{paused ? '已暂停' : camera.imgSrc ? '实时画面' : camera.connected ? '等待画面' : '未连接'}</span><button type="button" onClick={() => {
      if (!paused && image.current?.naturalWidth) {
        const canvas = document.createElement('canvas')
        canvas.width = image.current.naturalWidth; canvas.height = image.current.naturalHeight
        canvas.getContext('2d')?.drawImage(image.current, 0, 0)
        setLast({ url: canvas.toDataURL('image/jpeg'), received: camera.lastFrameAt })
      }
      setPaused(value => !value)
    }}>{paused ? <Play size={14} /> : <Pause size={14} />}{paused ? '继续' : '暂停'}</button></div>
    <div className={styles.media}>{paused ? last && <img className={styles.camera} src={last.url} alt="暂停的相机画面" /> : camera.imgSrc && <img ref={image} className={styles.camera} src={camera.imgSrc} alt="实时相机" />}{!(paused ? last : camera.imgSrc) && <div className={styles.mediaEmpty}><SensorMark sensor="camera" size={36} /><p>等待相机画面</p></div>}</div>
    {(paused ? last?.received : camera.lastFrameAt) && <p className={styles.note}>更新时间：{new Date((paused ? last!.received : camera.lastFrameAt)!).toLocaleTimeString()}</p>}
    {!paused && camera.error && <p role="status" className={styles.error}>{cameraErrorLabel(camera.error)}</p>}
  </>
}

